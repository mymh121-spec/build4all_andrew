"""물류센터 통로 순회, 작업대 도킹, 트레이 이송 또는 구 운반을 실행한다. stdout은 JSON Lines다."""
import argparse
import json
import math
import sys
import time
from contextlib import nullcontext
from pathlib import Path

import mujoco
import numpy as np

from arm_target import solve_position
from aisle_layout import CARGO_LAYOUTS, MAX_RACK_HEIGHT_M, RackHeightError
from cargo_model import CargoModelError
import patrol_replay
from mission_view import MissionView
from build_scene import TRACK_Y, WHEEL_R, WHEEL_X, build
from simulation import check_state, duration, step_budget
import tray_transfer
import sphere_carry
import aisle_patrol
import pallet_order


# 작업대 앞면 x=0.75 m. 정차 중심은 상자의 위치와 왼팔의 도달 거리에 맞춘다.
PARK_X, PARK_Y = 0.23, 0.0
PARK_RADIUS = 0.03
PARK_HEADING_TOL = math.radians(3)
PARK_ANGULAR_SPEED = math.radians(2)
HIGH = 0.18
HOLD_SECONDS = 0.5
# 기본 상자 배치에서 검지를 앞면으로 뻗는 고정 자세 [rad].
TOUCH_ANGLES = {"shoulder_pitch": -0.82, "shoulder_roll": 0.18, "elbow": 0.68, "wrist_roll": -1.9}
RAISED_PHASES = ("raise", "touch", "retract")


class BoxTouch:
    """왼쪽 검지의 상자 접촉과 팔 복귀를 확인한다."""

    def __init__(self, model, adaptive=False):
        self.model = model
        self.contact_since = None
        joints = list(TOUCH_ANGLES)
        if adaptive:
            joints.extend(["shoulder_yaw", "wrist_pitch", "wrist_yaw"])
        self.arm = [model.actuator(f"g1_left_{joint}_joint").id for joint in joints]
        self.arm_qpos = model.jnt_qposadr[model.actuator_trnid[self.arm, 0]]
        self.angles = np.array([TOUCH_ANGLES.get(joint, 0.0) for joint in joints])
        self.adaptive = adaptive
        self.ik_error = None
        self.extension = 0.0
        self.pair = tuple(int(model.body(body).geomadr[0]) for body in ("obj_box", "g1_lh_index_d"))

    def command(self, data, phase, period):
        if self.adaptive and self.ik_error is None and phase == "touch":
            box = self.model.body("obj_box").geomadr[0]
            half_x, _, half_z = self.model.geom_size[box]
            # 닿기 전 상자 자세를 한 번 읽는다. 밀려나는 상자를 계속 쫓지 않는다.
            local = np.array([-half_x + 0.009, 0, 0.75 * half_z])
            target = data.geom_xpos[box] + data.geom_xmat[box].reshape(3, 3) @ local
            self.angles, self.ik_error = solve_position(
                self.model, data, self.model.site("g1_lh_index_tip").id, self.arm, self.angles, target)
        direction = 1 if phase == "touch" else -1
        self.extension = float(np.clip(self.extension + direction * period / 3.2, 0, 1))
        data.ctrl[self.arm] = self.angles * self.extension

    def measure(self, data, row):
        normal_force = tray_transfer.normal_force(self.model, data, *self.pair)
        touching = bool(normal_force > 0)
        if not touching:
            self.contact_since = None
        elif self.contact_since is None:
            self.contact_since = data.time
        held = data.time - self.contact_since if touching else 0.0
        row.update(index_box_contact=touching, index_box_force_n=float(normal_force),
                   index_box_contact_s=float(held))
        if self.ik_error is not None:
            row["ik_error_m"] = self.ik_error

    def retracted(self, data):
        return self.extension == 0 and np.max(np.abs(data.qpos[self.arm_qpos])) < 0.05


def approach(data):
    x, y = data.sensor("base_pos").data[:2]
    dx, dy = PARK_X - x, PARK_Y - y
    fx, fy = data.body("base").xmat.reshape(3, 3)[:2, 0]
    yaw = math.atan2(fy, fx)  # 작업대 정면은 월드 +x.
    clearing_table = x > PARK_X - 0.16 and abs(yaw) > math.radians(20)
    if clearing_table:
        # 작업대 옆에서 큰 각도로 회전하면 바퀴 모서리가 닿는다. 먼저 -x로 빠져나온다.
        speed = 0.22 if fx < 0 else -0.22
        angle = math.atan2(fy, -fx) if fx < 0 else -yaw
    elif abs(dy) < 0.024:
        angle = -yaw
        speed = 0.0
        if abs(dx) > 0.012 and abs(yaw) < math.radians(20):
            speed = np.clip(1.6 * dx, -0.22, 0.22)
    else:
        along = dx * fx + dy * fy
        angle = math.atan2(dy * fx - dx * fy, along)
        speed = np.clip(1.6 * along, 0.0, 0.22)
    turn = 0.0
    if abs(angle) > math.radians(1):
        # 8개 로드휠의 횡마찰을 이길 수 있는 각속도 지령을 사용한다.
        max_turn = 1.0 if clearing_table else 2.2
        turn = math.copysign(np.clip(2.5 * abs(angle), 0.38, max_turn), angle)
    return (speed - turn * TRACK_Y) / WHEEL_R, (speed + turn * TRACK_Y) / WHEEL_R


class DockingApproach:
    """작업대 바로 앞에 옆으로 선 경우 열린 통로(+y)를 거쳐 중심선에 다시 진입한다."""

    def __init__(self, data):
        forward = data.body("base").xmat.reshape(3, 3)[:2, 0]
        sideways = abs(forward[0]) < math.cos(math.radians(45))
        near_table = data.sensor("base_pos").data[0] > PARK_X - 0.16
        self.stage = "clear" if sideways and near_table else "final"
        self.clear_direction = 1 if forward[1] > 0 else -1

    def command(self, data):
        if self.stage == "final":
            return approach(data)
        x, y = data.sensor("base_pos").data[:2]
        fx, fy = data.body("base").xmat.reshape(3, 3)[:2, 0]
        yaw = math.atan2(fy, fx)
        if self.stage == "clear":
            speed = 0.19 * self.clear_direction
            error = math.atan2(fy, -fx) if self.clear_direction > 0 else -yaw
            if x < -0.08:
                self.stage = "centerline"
        elif self.stage == "centerline":
            # 중심선 위 작업대 0.5 m 전방에서 회전할 여유를 확보한다.
            dx, dy = PARK_X - 0.50 - x, PARK_Y - y
            along, lateral = dx * fx + dy * fy, dy * fx - dx * fy
            direction = 1 if along >= 0 else -1
            error = math.atan2(direction * lateral, direction * along)
            distance = math.hypot(dx, dy)
            speed = direction * min(0.18, 1.1 * distance) * max(0, 1 - abs(error))
            if distance < 0.012:
                self.stage = "align"
        else:
            speed, error = 0.0, -yaw
            if abs(error) < math.radians(2):
                self.stage = "final"
        turn = 0.0
        if abs(error) >= math.radians(1):
            turn = math.copysign(np.clip(2.4 * abs(error), 0.38, 1.2), error)
        return (speed - turn * TRACK_Y) / WHEEL_R, (speed + turn * TRACK_Y) / WHEEL_R


def sample(data, phase, touch=None):
    x, y = data.sensor("base_pos").data[:2]
    vx, vy = data.sensor("base_vel").data[:2]
    fx, fy = data.body("base").xmat.reshape(3, 3)[:2, 0]
    row = {
        "t_s": float(data.time), "phase": phase,
        "base_x_m": float(x), "base_y_m": float(y),
        "park_error_m": math.hypot(PARK_X - x, PARK_Y - y),
        "base_speed_m_s": math.hypot(vx, vy),
        "heading_error_rad": -math.atan2(fy, fx),
        "base_angular_speed_rad_s": float(np.linalg.norm(data.sensor("base_gyro").data)),
        "lift_m": float(data.sensor("lift_height").data[0]),
        "lift_target_m": HIGH if phase in RAISED_PHASES else 0.0,
    }
    if touch is not None and phase in ("touch", "retract"):
        touch.measure(data, row)
    return row


def emit(row):
    print(json.dumps({k: round(v, 5) if isinstance(v, float) else v for k, v in row.items()},
                     allow_nan=False), flush=True)


def docking_errors(row):
    checks = (("position", row["park_error_m"] > PARK_RADIUS),
              ("translation_speed", row["base_speed_m_s"] >= 0.02),
              ("heading", abs(row["heading_error_rad"]) > PARK_HEADING_TOL),
              ("rotation_speed", row["base_angular_speed_rad_s"] >= PARK_ANGULAR_SPEED))
    return [name for name, failed in checks if failed]


def valid_state(data, phase, write):
    try:
        check_state(data)
    except FloatingPointError as error:
        write({"phase": phase, "result": "simulation_error", "reason": str(error),
               "warnings": data.warning.number.tolist()})
        return False
    return True


def run(model, data, timeout, viewer=None, touch_box=False, *, adaptive=False, to_tray=False,
        on_log=None, on_frame=None):
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be finite and positive")
    phases = ["settle", "approach", "raise"]
    if to_tray:
        phases.extend(["touch", *tray_transfer.PHASES])
    else:
        if touch_box or adaptive:
            phases.extend(["touch", "retract"])
        phases.append("lower")
    phases = iter(phases)
    wheels = [[model.actuator(f"drive_{side}{i}").id for i in range(len(WHEEL_X))]
              for side in ("L", "R")]
    lift = model.actuator("lift").id
    phase = next(phases)
    touch = BoxTouch(model, adaptive) if touch_box or adaptive or to_tray else None
    transfer = None
    furniture = tray_transfer.furniture_collision_tags(model) if to_tray else None
    write = emit if on_log is None else on_log
    view = None
    if viewer is not None:
        box_x = model.jnt_qposadr[model.body("obj_box").jntadr[0]]
        offset_cm = 100 * (data.qpos[box_x] - model.qpos0[box_x])
        mode = ("Adaptive" if adaptive else "Fixed pose") if touch else "Parking"
        if to_tray:
            mode = "Shelf tray | Spring-assisted transfer"
        view = MissionView(viewer, data, mode, offset_cm, HOLD_SECONDS)

    def fail(row):
        write(row)
        if transfer:
            transfer.clear_assist()
        if view and row["result"] != "simulation_error":
            view.finish(row)
        return False
    stable_since = None
    target = 0.0
    completed_steps = 0
    next_log = 0.0
    steps_left = step_budget(timeout, model.opt.timestep)
    if not valid_state(data, phase, fail):
        return False
    mujoco.mj_forward(model, data)
    if not valid_state(data, phase, fail):
        return False
    docking = None
    while steps_left:
        steps = min(5, steps_left)
        period = steps * model.opt.timestep
        start = time.monotonic()
        if viewer is not None and not viewer.is_running():
            return fail({**sample(data, phase, touch), "result": "cancelled"})
        left, right = 0.0, 0.0
        if phase == "approach":
            if docking is None:
                docking = DockingApproach(data)
            left, right = docking.command(data)
        target = HIGH if phase in RAISED_PHASES else 0.0
        if transfer:
            left, right, target = transfer.command(phase, period)
            if phase != "release" and not transfer.active:
                return fail({**sample(data, phase), "result": "lost_assisted_grip",
                             "assist_active": False, "assist_force_n": transfer.force_n,
                             "spring_error_m": transfer.separation})
        data.ctrl[wheels[0]], data.ctrl[wheels[1]] = left, right
        if phase in ("touch", "retract") or (phase == "release" and data.sensor("lift_height").data[0] > 0.14):
            touch.command(data, phase, period)
        # 0.12 m/s 기준으로 위치 지령을 바꿔 급격한 승강을 피한다.
        data.ctrl[lift] += np.clip(target - data.ctrl[lift], -0.12 * period, 0.12 * period)
        try:
            mujoco.mj_step(model, data, nstep=steps)
            mujoco.mj_forward(model, data)  # 센서와 접촉을 적분이 끝난 현재 시각에 맞춘다.
        finally:
            if transfer:
                transfer.remove_forces()
        steps_left -= steps
        completed_steps += steps
        if not valid_state(data, phase, fail):
            return False
        row = sample(data, phase, touch)
        row["lift_target_m"] = target
        if phase == "approach":
            row["approach_waypoint"] = docking.stage
        if to_tray:
            collision = tray_transfer.furniture_contact(model, data, furniture)
            if collision:
                return fail({**row, "result": "furniture_contact", "bodies": collision})
        errors = docking_errors(row)
        parked = not errors
        if phase in ("raise", "touch", "retract", "lower") and not parked:
            return fail({**row, "result": "lost_parking_position", "unmet_conditions": errors})
        # 제동 직후의 흔들림까지 가라앉은 뒤 승강한다.
        ready = (parked and left == right == 0.0) if phase == "approach" else abs(row["lift_m"] - target) <= 0.02
        if phase == "settle":
            ready = row["t_s"] >= 0.5 and np.linalg.norm(data.sensor("base_vel").data) < 0.02
        elif phase == "touch":
            ready = ready and row["index_box_contact"]
        elif phase == "retract":
            ready = ready and not row["index_box_contact"] and touch.retracted(data)
        elif transfer:
            ready = transfer.measure(phase, row)
            if phase == "release":
                ready = ready and touch.retracted(data)
        if not ready:
            stable_since = None
        elif stable_since is None:
            stable_since = completed_steps
        hold = tray_transfer.HOLD_SECONDS if phase in ("lift_box", "release") else HOLD_SECONDS
        advance = stable_since is not None and completed_steps - stable_since >= math.ceil(hold / model.opt.timestep)
        if advance:
            row["held_s"] = (completed_steps - stable_since) * model.opt.timestep
        row["result"] = "passed" if advance else "running"
        if on_frame is not None:
            on_frame(data, row)
        if row["t_s"] >= next_log or advance:
            write(row)
            next_log = row["t_s"] + 0.5
        if viewer is not None:
            view.show(row)
            viewer.sync()
            time.sleep(max(0.0, period - (time.monotonic() - start)))
        if advance:
            if to_tray and phase == "touch":
                transfer = tray_transfer.TrayTransfer(model, data)
            phase = next(phases, None)
            if phase is None:
                if view:
                    view.finish(row)
                return True
            stable_since = None
    row = sample(data, phase, touch)
    row["lift_target_m"] = target
    if transfer:
        transfer.measure(phase, row, explain=True)
        if phase == "release" and not touch.retracted(data):
            row["unmet_conditions"].append("arm_retraction")
        if not row["unmet_conditions"]:
            row["unmet_conditions"].append("hold_time")
    if phase == "approach":
        row["unmet_conditions"] = docking_errors(row) or ["hold_time"]
    if phase == "touch":
        row["unmet_conditions"] = []
        if not row["index_box_contact"]:
            row["unmet_conditions"].append("contact")
        elif row["index_box_contact_s"] < HOLD_SECONDS:
            row["unmet_conditions"].append("contact_hold_time")
        if abs(row["lift_m"] - HIGH) > 0.02:
            row["unmet_conditions"].append("lift_height")
        if not row["unmet_conditions"]:
            row["unmet_conditions"].append("hold_time")
    return fail({**row, "result": "timeout"})


def trial(model, args, offset_cm, adaptive, touch, on_log):
    data = mujoco.MjData(model)
    address = model.jnt_qposadr[model.body("obj_box").jntadr[0]]
    data.qpos[address] += offset_cm / 100
    if args.to_tray:
        tray_transfer.place_tray_on_shelf(model, data)
    context = nullcontext()
    if args.viewer:
        from mujoco import viewer
        context = viewer.launch_passive(model, data)
    with context as window:
        if args.carry_sphere:
            return sphere_carry.run(model, data, args.timeout, viewer=window, on_log=on_log)
        return run(model, data, args.timeout, window, touch, adaptive=adaptive, to_tray=args.to_tray, on_log=on_log)


def compare(model, args):
    summaries = []
    for adaptive in (False, True):
        mode = "adaptive" if adaptive else "fixed"
        for offset_cm in (0, 1, 2):
            last, contact = {}, {}

            def observe(row):
                nonlocal last, contact
                last = row
                if row["phase"] == "touch":
                    contact = row

            trial(model, args, offset_cm, adaptive, True, observe)
            summary = {"event": "trial_result", "mode": mode, "offset_cm": offset_cm,
                       "result": last["result"], "phase": last["phase"], "t_s": last.get("t_s"),
                       "contact_s": contact.get("index_box_contact_s"),
                       "contact_force_n": contact.get("index_box_force_n")}
            if "unmet_conditions" in last:
                summary["unmet_conditions"] = last["unmet_conditions"]
            if "ik_error_m" in contact:
                summary["ik_error_m"] = contact["ik_error_m"]
            emit(summary)
            summaries.append(summary)
            if last["result"] == "cancelled":
                return 1
    print("Mode       Offset     Result       Phase       Time       Force", file=sys.stderr)
    for row in summaries:
        force = row["contact_force_n"]
        value = "  --" if force is None else f"{force:.2f} N"
        elapsed = "--" if row["t_s"] is None else f"{row['t_s']:.2f} s"
        print(f"{row['mode']:9}  +{row['offset_cm']} cm      {row['result']:10}   "
              f"{row['phase']:9}   {elapsed:>7}    {value}", file=sys.stderr)
    def expected(row):
        if row["result"] == "passed":
            return True
        return (row["mode"], row["offset_cm"], row["phase"], row["result"]) == ("fixed", 2, "touch", "timeout")
    return int(not all(expected(row) for row in summaries))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--show-reach", nargs="?", const="both", choices=("R1", "R2", "both"),
                        help="두 로봇 출고 뷰어에 팔과 승강축의 이동 범위를 점선으로 표시 (기본 두 대)")
    parser.add_argument("--touch-box", action="store_true", help="승강 후 왼손 검지와 상자의 접촉 검사")
    parser.add_argument("--box-offset-cm", type=int, choices=(0, 1, 2), help="상자를 작업대 안쪽으로 이동하고 접촉 검사")
    parser.add_argument("--adaptive", action="store_true", help="상자의 시뮬레이터 좌표로 손끝 목표 보정")
    parser.add_argument("--compare", action="store_true", help="세 위치에서 고정 자세와 위치 보정 비교")
    parser.add_argument("--to-tray", action="store_true", help="상자를 보조 파지해 선반의 빵 트레이로 이송")
    parser.add_argument("--carry-sphere", action="store_true", help="바닥의 구를 양손으로 들어 궤도로 1 m 운반")
    parser.add_argument("--four-aisles", action="store_true", help="각 10 m인 통로 네 개를 주행하며 중앙에서 승강")
    parser.add_argument("--pick-orders", type=Path, help="날짜별 출고 품목·수량을 지정한 JSON")
    parser.add_argument("--ship-date", help="출고일 (YYYY-MM-DD). 재고 DB에서 날짜를 생략하면 신규 주문 후 후순위 주문을 실행")
    parser.add_argument("--stock-db", type=Path, help="두 로봇 비전 출고에 쓸 섹터 재고 SQLite 파일")
    parser.add_argument("--robot-config", type=Path, help="R1·R2의 배터리와 상체 설정 JSON")
    parser.add_argument("--controller", choices=("baseline", "pid"), default="pid")
    parser.add_argument("--vision-report", type=Path, help="카메라 판독 및 변형 영상 재생 HTML")
    parser.add_argument("--dispatch-policy", choices=("queue", "nearest", "joint"), default="queue",
                        help="작업 순서, 로봇별 가까운 선반, 두 대의 합산 거리를 고려한 공동 배차")
    parser.add_argument("--cart-limit", type=int, default=32, help="실습용 카트당 수량 상한(1~32), 실제 배치 공간도 적용")
    parser.add_argument("--max-load-kg", type=float, help="카트 또는 팔레트 한 대당 화물 질량 상한(kg)")
    parser.add_argument("--dock-cart", choices=("A", "B"), help="오배송 검증용으로 지정한 실물 카트를 반입")
    parser.add_argument("--battery-start", type=float, nargs=2, metavar=("R1", "R2"),
                        help="첫 출고 시뮬레이션의 로봇별 시작 잔량(0~100%%). 생략하면 DB 잔량 사용")
    parser.add_argument("--swap-units", nargs=2, type=int, metavar=("A", "B"),
                        help="오배치 실습용으로 시뮬레이션에서만 두 상자의 위치를 맞바꿈")
    parser.add_argument("--rack-height-m", type=float, help=f"통로 바닥에서 선반 꼭대기까지의 높이(m, 최대 {MAX_RACK_HEIGHT_M:g})")
    parser.add_argument("--cargo-layout", choices=CARGO_LAYOUTS, help="4통로의 상자 초기 배치")
    parser.add_argument("--cargo-model", type=Path, help="4통로 선반이나 바닥에 놓을 화물 MJCF (.xml)")
    parser.add_argument("--replay-html", type=Path, help="4통로 순회 로그를 재생할 오프라인 HTML 경로")
    parser.add_argument("--aisle-heights-cm", type=int, nargs=4, metavar=("H1", "H2", "H3", "H4"),
                        help="네 통로의 리프트 목표 변위(cm, 0~25, 기본 10 15 20 25)")
    parser.add_argument("--timeout", type=duration, help="제한 시뮬레이션 시간(기본 18초, 구 35초, 트레이 50초, 4통로 200초, 두 로봇 출고 900초부터 수량별 가산)")
    args = parser.parse_args()
    if args.show_reach and not (args.viewer and args.stock_db and args.pick_orders):
        parser.error("--show-reach requires --viewer, --stock-db and --pick-orders")
    if args.dispatch_policy != "queue" and not args.stock_db:
        parser.error("--dispatch-policy nearest 또는 joint는 --stock-db가 필요합니다.")
    if args.vision_report and (not args.stock_db or args.vision_report.suffix.lower() != ".html"
                               or args.vision_report.resolve() == args.stock_db.resolve()):
        parser.error("--vision-report는 재고 DB와 다른 .html 파일로 지정하세요.")
    if args.max_load_kg is not None and not args.pick_orders:
        parser.error("--max-load-kg requires --pick-orders")
    if not 1 <= args.cart_limit <= 32 or (args.cart_limit != 32 and not args.stock_db):
        parser.error("--cart-limit requires --stock-db and a number from 1 to 32")
    if args.dock_cart and not args.stock_db:
        parser.error("--dock-cart requires --stock-db")
    if args.robot_config and not args.stock_db:
        parser.error("--robot-config는 --stock-db가 필요합니다.")
    if args.battery_start is not None and (
        not args.stock_db or not all(0 <= p <= 100 for p in args.battery_start)
    ):
        parser.error("--battery-start requires --stock-db and two percentages from 0 to 100")
    if args.swap_units and not args.stock_db:
        parser.error("--swap-units requires --stock-db")
    if args.pick_orders is not None or args.ship_date is not None or args.stock_db is not None:
        if not args.pick_orders or (not args.ship_date and not args.stock_db):
            parser.error("--pick-orders requires --ship-date or --stock-db")
        if (args.touch_box or args.to_tray or args.compare or args.carry_sphere or args.adaptive
                or args.cargo_layout or args.cargo_model or args.aisle_heights_cm or args.replay_html
                or args.box_offset_cm is not None):
            parser.error("date-based pallet picking runs its own warehouse mission")
        if args.timeout == 0:
            parser.error("--timeout must be positive")
        try:
            if args.stock_db is not None:
                import sqlite3
                from contextlib import closing
                from fleet import dispatch_timeout, run as run_fleet
                from fleet_reach import configure_camera
                from fleet_scene import build_fleet
                from sector_stock import battery_levels, connect, dispatch_record, parked_cart_snapshot, product_catalog, run_orders

                initial_batteries = args.battery_start
                profiles = {}
                if args.robot_config:
                    from robot_config import load_profiles
                    profiles = load_profiles(args.robot_config)
                recorder = None
                if args.vision_report:
                    from vision_lab import Replay
                    recorder = Replay()

                def simulate(day, destination, number, order, stock, tasks):
                    nonlocal initial_batteries
                    levels = initial_batteries if initial_batteries is not None else battery_levels(db, profiles)
                    initial_batteries = None
                    selected = args.dock_cart or destination
                    saved = dispatch_record(db, day, destination, number)
                    model = build_fleet(stock, args.rack_height_m if args.rack_height_m is not None else 2.5,
                                        swap_units=args.swap_units if tasks else None,
                                        cart_station=saved.get("cart", {}).get("station"),
                                        cart_destination=selected, parked_cart=parked_cart_snapshot(db, day, selected),
                                        order=order, catalog=catalog, cart_no=number, profiles=profiles)
                    data = mujoco.MjData(model)
                    context = nullcontext()
                    if args.viewer:
                        from mujoco import viewer
                        context = viewer.launch_passive(model, data)
                    with context as window:
                        if window:
                            with window.lock():
                                configure_camera(window.cam, model, args.show_reach)
                        if recorder:
                            recorder.run_id = f"{day} {destination}-{number}"
                        return run_fleet(model, data, tasks, args.timeout or dispatch_timeout(len(tasks)),
                                         controller=args.controller, on_read=recorder, profiles=profiles,
                                         on_log=emit, viewer=window, stock=stock, order=order,
                                         battery_percent=levels, destination=destination, catalog=catalog, cart_no=number,
                                         dispatch_policy=args.dispatch_policy, max_load_kg=saved.get("max_load_kg"),
                                         show_reach=args.show_reach)

                try:
                    with closing(connect(args.stock_db)) as db:
                        if profiles:
                            battery_levels(db, profiles)
                        catalog = product_catalog(db)
                        orders, max_load_kg = pallet_order.load_order_sheet(
                            args.pick_orders, ship_date=args.ship_date, by_destination=True,
                            products=catalog, max_load_kg=args.max_load_kg)
                        complete = run_orders(db, orders, simulate,
                            lambda day, report: emit(dict(ship_date=day, pallet="P-01", **report)),
                            include_deferred=args.ship_date is None, by_destination=True, numbered=True,
                            cart_limit=args.cart_limit, max_load_kg=max_load_kg)
                except sqlite3.Error as error:
                    parser.error(str(error))
                if recorder and recorder.frames:
                    recorder.write(args.vision_report)
                return 0 if complete else 1
            orders, max_load_kg = pallet_order.load_order_sheet(
                args.pick_orders, ship_date=args.ship_date, demo_stock=True, max_load_kg=args.max_load_kg)
            order = orders[args.ship_date]
            model = pallet_order.build_cell(args.rack_height_m)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        data = mujoco.MjData(model)
        context = nullcontext()
        if args.viewer:
            from mujoco import viewer
            context = viewer.launch_passive(model, data)
        with context as window:
            passed = pallet_order.run(model, data, order, args.ship_date, args.timeout or max(200.0, 50 * sum(order.values())),
                                      on_log=emit, viewer=window, max_load_kg=max_load_kg)
        return 0 if passed else 1
    if (args.cargo_layout or args.replay_html) and not args.four_aisles:
        parser.error("--cargo-layout and --replay-html require --four-aisles")
    if args.replay_html and (args.replay_html.suffix.lower() != ".html" or
                             args.replay_html.resolve() == patrol_replay.TEMPLATE.resolve()):
        parser.error("--replay-html requires an output .html file")
    if args.timeout is None:
        args.timeout = 200.0 if args.four_aisles else 35.0 if args.carry_sphere else 50.0 if args.to_tray else 18.0
    if args.carry_sphere and (args.touch_box or args.to_tray or args.compare or args.adaptive or args.box_offset_cm is not None):
        parser.error("--carry-sphere runs a separate mission from the box modes")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    if args.compare and (args.box_offset_cm is not None or args.adaptive or args.to_tray):
        parser.error("--compare runs all offsets and both controllers")
    if args.four_aisles and (args.carry_sphere or args.touch_box or args.to_tray or args.compare
                            or args.adaptive or args.box_offset_cm is not None):
        parser.error("--four-aisles runs a separate warehouse layout")
    heights = aisle_patrol.LIFT_HEIGHTS
    if args.aisle_heights_cm is not None:
        if not args.four_aisles or any(h < 0 or h > 25 for h in args.aisle_heights_cm):
            parser.error("--aisle-heights-cm requires --four-aisles and four values from 0 to 25 cm")
        heights = tuple(h / 100 for h in args.aisle_heights_cm)
    try:
        model, _ = build(four_aisles=args.four_aisles, rack_height_m=args.rack_height_m,
                         cargo_layout=args.cargo_layout or "centered", cargo_model=args.cargo_model)
    except (RackHeightError, CargoModelError) as error:
        parser.error(str(error))
    if args.four_aisles:
        data = mujoco.MjData(model)
        context = nullcontext()
        if args.viewer:
            from mujoco import viewer
            context = viewer.launch_passive(model, data)
        rows = []
        def log_patrol(row):
            emit(row)
            if args.replay_html:
                rows.append(row)

        with context as window:
            complete = aisle_patrol.run(model, data, args.timeout, viewer=window, on_log=log_patrol, heights=heights)
        if args.replay_html:
            try:
                patrol_replay.write_replay(args.replay_html, model, rows)
            except OSError as error:
                parser.exit(2, f"Replay export failed: {error}\n")
        return 0 if complete else 1
    if args.compare:
        return compare(model, args)
    touch = args.touch_box or args.box_offset_cm is not None or args.adaptive
    return 0 if trial(model, args, args.box_offset_cm or 0, args.adaptive, touch, emit) else 1


if __name__ == "__main__":
    raise SystemExit(main())
