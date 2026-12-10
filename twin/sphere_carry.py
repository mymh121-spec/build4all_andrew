"""양손 접촉으로 바닥의 구를 잡고, 들어 올린 상태에서 궤도로 1 m 주행한다."""
import math
import time

import mujoco
import numpy as np

from arm_target import solve_position
from build_scene import TRACK_Y, WHEEL_R, WHEEL_X
from mission_view import MissionView
from simulation import check_state, step_budget
from tray_transfer import furniture_collision_tags, furniture_contact


CARRY_DISTANCE = 1.0
LOADED_TURN = math.radians(25)
BRAKE_MARGIN = 0.01  # 정지 후 서스펜션이 복원되어도 최종 이송 거리 1 m를 확보한다.
MIN_CLEARANCE = 0.10
MAX_STRETCH = 0.035
FORCE_LIMIT = 18.0  # 손 하나의 가상 파지 보조력 상한 [N]
PHASES = ("sphere_align", "sphere_approach", "sphere_grasp", "sphere_lift", "sphere_turn", "sphere_drive", "sphere_stop")
ARM_JOINTS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")


class TwoHandGrip:
    """구와 각 손의 접촉점을 로컬 좌표에 기록하고 두 점 사이에 힘을 가한다."""

    def __init__(self, model, data, sphere, contacts):
        self.model, self.data, self.sphere = model, data, sphere
        self.anchors = []
        for body_id, point in contacts:
            hand = data.body(body_id)
            hand_point = hand.xmat.reshape(3, 3).T @ (point - hand.xpos)
            ball_point = sphere.xmat.reshape(3, 3).T @ (point - sphere.xpos)
            self.anchors.append((hand, hand_point, ball_point))
        self.previous = np.zeros((2, 3))
        self.applied = np.zeros(model.nv)
        self.zero_torque = np.zeros(3)
        self.stretch = 0.0
        self.peak_force = 0.0

    def apply(self, dt):
        self.applied.fill(0)
        self.stretch = 0.0
        self.peak_force = 0.0
        for index, (hand, hand_point, ball_point) in enumerate(self.anchors):
            a = hand.xpos + hand.xmat.reshape(3, 3) @ hand_point
            b = self.sphere.xpos + self.sphere.xmat.reshape(3, 3) @ ball_point
            delta = a - b
            self.stretch = max(self.stretch, float(np.linalg.norm(delta)))
            if self.stretch >= MAX_STRETCH:
                return False
            force = 850 * delta + 20 * (delta - self.previous[index]) / dt
            self.previous[index] = delta
            force *= min(1.0, FORCE_LIMIT / max(float(np.linalg.norm(force)), 1e-9))
            self.peak_force = max(self.peak_force, float(np.linalg.norm(force)))
            mujoco.mj_applyFT(self.model, self.data, force, self.zero_torque, b, self.sphere.id, self.applied)
            mujoco.mj_applyFT(self.model, self.data, -force, self.zero_torque, a, hand.id, self.applied)
        self.data.qfrc_applied[:] += self.applied
        return True


class SphereCarry:
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.ball = model.geom("cargo_sphere").id
        self.sphere = data.body("obj_sphere")
        self.base = data.body("base")
        self.floor = model.geom("floor").id
        self.hand_side = np.full(model.ngeom, -1)
        self.fingertips = set()
        for geom, body in enumerate(model.geom_bodyid):
            name = model.body(body).name
            if name.startswith("g1_lh_") or name == "g1_left_wrist_yaw_link":
                self.hand_side[geom] = 0
            elif name.startswith("g1_rh_") or name == "g1_right_wrist_yaw_link":
                self.hand_side[geom] = 1
            if self.hand_side[geom] >= 0 and name.endswith("_d"):
                self.fingertips.add(geom)
        self.arms = [[model.actuator(f"g1_{side}_{joint}_joint").id for joint in ARM_JOINTS]
                     for side in ("left", "right")]
        self.wheels = [[model.actuator(f"drive_{side}{i}").id for i in range(len(WHEEL_X))] for side in "LR"]
        self.furniture = furniture_collision_tags(model)
        self.grip = None
        self.targets = []
        self.drive_origin = None
        self.pickup_yaw = None
        self.min_clearance = None

    def arm_targets(self, closing):
        # 먼저 구 양쪽으로 손을 벌리고, 그다음 상반구의 양옆으로 모은다.
        axes = self.base.xmat.reshape(3, 3)
        for i, (side, sign) in enumerate((("l", 1), ("r", -1))):
            ids = self.arms[i]
            target = self.base.xpos + axes @ [0.615 if closing else 0.61, sign * (0.14 if closing else 0.30), 0]
            target[2] = self.sphere.xpos[2] + (0.125 if closing else 0.17)
            seed = self.data.ctrl[ids] if closing else [-1.32, sign * 0.35, sign * 0.5, 1.36, -sign * 0.2, 0.1, 0]
            angles, _ = solve_position(self.model, self.data, self.model.site(f"g1_{side}h_middle_tip").id,
                                       ids, seed, target)
            self.targets.append(angles)

    def contacts(self):
        contacts = self.data.contact
        touching = np.flatnonzero(np.any(contacts.geom == self.ball, axis=1) & (contacts.efc_address >= 0))
        forces, points = [0.0, 0.0], [None, None]
        supports = []
        wrench = np.empty(6)
        for k in touching:
            c = contacts[k]
            other = c.geom2 if c.geom1 == self.ball else c.geom1
            side = self.hand_side[other]
            mujoco.mj_contactForce(self.model, self.data, k, wrench)
            if side < 0:
                supports.append("floor" if other == self.floor else self.model.body(self.model.geom_bodyid[other]).name)
            elif other in self.fingertips and wrench[0] > forces[side]:
                forces[side] = float(wrench[0])
                points[side] = (self.model.geom_bodyid[other], c.pos.copy())
        return forces, points, supports

    def geometry(self):
        offset = self.sphere.xpos[:2] - self.base.xpos[:2]
        yaw = math.atan2(self.base.xmat[3], self.base.xmat[0])
        bearing = math.atan2(offset[1], offset[0])
        return float(np.linalg.norm(offset)), math.remainder(bearing - yaw, 2 * math.pi), yaw

    def start_drive(self):
        _, _, self.drive_yaw = self.geometry()
        self.forward = np.array([math.cos(self.drive_yaw), math.sin(self.drive_yaw)])
        self.drive_origin = self.base.xpos[:2].copy(), self.sphere.xpos[:2].copy()

    def loaded_turn(self, yaw):
        return 0.0 if self.pickup_yaw is None else math.remainder(yaw - self.pickup_yaw, 2 * math.pi)

    def distances(self):
        if self.drive_origin is None:
            return 0.0, 0.0
        return (float((self.base.xpos[:2] - self.drive_origin[0]) @ self.forward),
                float((self.sphere.xpos[:2] - self.drive_origin[1]) @ self.forward))

    def command(self, phase, dt):
        distance, heading, yaw = self.geometry()
        speed = turn = 0.0
        if phase == "sphere_align":
            turn = np.clip(3 * heading, -1.5, 1.5)
            if abs(heading) > 0.012 and abs(turn) < 0.40:
                turn = math.copysign(0.40, heading)
        elif phase == "sphere_approach":
            speed = np.clip(2.5 * (distance - 0.66), 0, 0.22)
            turn = np.clip(3 * heading, -0.8, 0.8)
        elif phase == "sphere_turn":
            error = LOADED_TURN - self.loaded_turn(yaw)
            if abs(error) > 0.012:
                turn = math.copysign(np.clip(2.5 * abs(error), 0.38, 0.85), error)
        elif phase == "sphere_drive":
            remaining = CARRY_DISTANCE + BRAKE_MARGIN - min(self.distances())
            speed = np.clip(1.8 * remaining, 0.045, 0.22)
            turn = np.clip(3 * math.remainder(self.drive_yaw - yaw, 2 * math.pi), -0.5, 0.5)
        self.data.ctrl[self.wheels[0]] = (speed - turn * TRACK_Y) / WHEEL_R
        self.data.ctrl[self.wheels[1]] = (speed + turn * TRACK_Y) / WHEEL_R
        waist = self.data.actuator("g1_waist_pitch_joint").ctrl
        waist[:] += np.clip(0.51 - waist, -0.32 * dt, 0.32 * dt)
        for ids, angles in zip(self.arms, self.targets):
            rate = 0.40 if phase == "sphere_grasp" else 1.4
            self.data.ctrl[ids] += np.clip(angles - self.data.ctrl[ids], -rate * dt, rate * dt)
        if self.grip:
            lift = self.data.actuator("lift").ctrl
            lift[:] += np.clip(0.22 - lift, -0.12 * dt, 0.12 * dt)

    def sample(self, phase, forces, supports):
        base_dist, ball_dist = self.distances()
        clearance = float(self.sphere.xpos[2] - self.model.geom_size[self.ball, 0] - self.data.geom_xpos[self.floor, 2])
        if self.pickup_yaw is not None:
            self.min_clearance = clearance if self.min_clearance is None else min(self.min_clearance, clearance)
        return {"phase": phase, "t_s": float(self.data.time), "sphere_clearance_m": clearance,
                "base_travel_m": base_dist, "sphere_travel_m": ball_dist,
                "loaded_turn_deg": math.degrees(self.loaded_turn(math.atan2(self.base.xmat[3], self.base.xmat[0]))),
                "min_carry_clearance_m": self.min_clearance, "other_contacts": supports,
                "left_contact_n": forces[0], "right_contact_n": forces[1], "assist_active": self.grip is not None,
                "max_hand_assist_n": self.grip.peak_force if self.grip else 0.0,
                "base_speed_m_s": float(np.linalg.norm(self.data.sensor("base_vel").data[:2])),
                "sphere_speed_m_s": float(np.linalg.norm(self.data.joint(self.model.body("obj_sphere").jntadr[0]).qvel[:3]))}


def run(model, data, timeout, *, on_log, viewer=None, on_frame=None):
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be finite and positive")
    mission = SphereCarry(model, data)
    view = MissionView(viewer, data, "Sphere | Two-hand spring assist", None, 1.0) if viewer else None
    phase_index = 0
    phase = PHASES[phase_index]
    row = {"phase": phase, "t_s": float(data.time)}

    def finish(result):
        for wheels in mission.wheels:
            data.ctrl[wheels] = 0.0
        row["result"] = result
        row["phase"] = phase
        on_log(row.copy())
        if view and result != "simulation_error":
            view.finish(row)
        return False

    dt = model.opt.timestep
    held = 0
    next_log = data.time
    start_sim, start_wall = data.time, time.monotonic()
    try:
        check_state(data)
        mujoco.mj_forward(model, data)
        check_state(data)
        for tick in range(step_budget(timeout, dt)):
            if view and not viewer.is_running():
                return finish("cancelled")
            mission.command(phase, dt)
            grip = mission.grip
            if grip and not grip.apply(dt):
                row["spring_error_m"] = grip.stretch
                return finish("lost_assisted_grip")
            try:
                mujoco.mj_step(model, data)
                mujoco.mj_forward(model, data)
            finally:
                if grip:
                    data.qfrc_applied[:] -= grip.applied
            check_state(data)
            forces, points, supports = mission.contacts()
            row = mission.sample(phase, forces, supports)
            collision = furniture_contact(model, data, mission.furniture)
            if collision:
                row["bodies"] = collision
                return finish("furniture_contact")
            if mission.pickup_yaw is not None and (supports or row["sphere_clearance_m"] < MIN_CLEARANCE):
                return finish("lost_clearance")
            if mission.pickup_yaw is not None and min(forces) <= 0.1:
                return finish("lost_hand_contact")
            distance, heading, yaw = mission.geometry()
            hold = 0.25
            if phase == "sphere_align":
                ready = abs(heading) < 0.025 and data.time >= 2.0
            elif phase == "sphere_approach":
                ready = abs(distance - 0.66) < 0.012 and abs(heading) < 0.04 and row["base_speed_m_s"] < 0.02
            elif phase == "sphere_grasp":
                ready, hold = min(forces) > 0.1 and "floor" in supports, 0.004
            elif phase == "sphere_lift":
                ready, hold = row["sphere_clearance_m"] >= MIN_CLEARANCE and not supports and min(forces) > 0.1, 1.0
            elif phase == "sphere_turn":
                ready = (abs(LOADED_TURN - mission.loaded_turn(yaw)) < math.radians(1.5)
                         and np.linalg.norm(data.sensor("base_gyro").data) < 0.04)
            elif phase == "sphere_drive":
                ready, hold = min(mission.distances()) >= CARRY_DISTANCE + BRAKE_MARGIN, 0
            else:
                ready = (min(mission.distances()) >= CARRY_DISTANCE and row["base_speed_m_s"] < 0.02
                         and row["sphere_speed_m_s"] < 0.03 and np.linalg.norm(data.sensor("base_gyro").data) < 0.04)
                hold = 1.0
            held = held + 1 if ready else 0
            passed = ready and (held - 1) * dt >= hold
            row["result"] = "passed" if passed else "running"
            if passed:
                row["held_s"] = (held - 1) * dt
            if passed or data.time >= next_log:
                on_log(row.copy())
                next_log = data.time + 0.5
            if on_frame and (passed or tick % 5 == 0):
                on_frame(data, row)
            if view and (passed or tick % 5 == 0):
                view.show(row)
                viewer.sync()
                time.sleep(max(0, (data.time - start_sim) - (time.monotonic() - start_wall)))
            if passed:
                if phase == "sphere_stop":
                    if view:
                        view.finish(row)
                    return True
                if phase in ("sphere_align", "sphere_approach"):
                    mission.targets = []
                    mission.arm_targets(closing=phase == "sphere_approach")
                elif phase == "sphere_grasp":
                    mission.targets = []
                    mission.grip = TwoHandGrip(model, data, mission.sphere, points)
                elif phase == "sphere_lift":
                    mission.pickup_yaw = yaw
                elif phase == "sphere_turn":
                    mission.start_drive()
                phase_index += 1
                phase = PHASES[phase_index]
                held = 0
    except FloatingPointError as error:
        row = {"phase": phase, "reason": str(error)}
        return finish("simulation_error")
    return finish("timeout")
