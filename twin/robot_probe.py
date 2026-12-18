"""로봇 한 대의 상자 집기부터 P-01 적재 확인까지 측정한다. 창고 DB는 사용하지 않는다."""

import argparse
import json
import math
from contextlib import nullcontext
from dataclasses import replace

import mujoco
import numpy as np
from fleet import run
from fleet_cargo import PRODUCTS
from fleet_reach import configure_camera
from fleet_scene import build_fleet
from sector_stock import SECTORS


class _Placed(Exception):
    """End this measurement before cart towing starts."""


def measure(robot, sector, mass_kg, *, battery=100.0, timeout=270.0, viewer=False,
            controller="pid", sku="PARTS", friction=1., com_mm=0., recorder=None, previous=None):
    if robot not in ("R1", "R2") or sector not in SECTORS:
        raise ValueError("로봇 번호와 선반 주소를 확인하세요.")
    if not math.isfinite(mass_kg) or mass_kg <= 0:
        raise ValueError("시험 질량은 0보다 큰 유한한 kg 값이어야 합니다.")
    if not 0 <= battery <= 100 or not 0 < timeout < math.inf:
        raise ValueError("배터리는 0~100%, 시간 제한은 0보다 큰 유한한 값이어야 합니다.")

    if sku not in PRODUCTS or (sku == "ROLL_TRAY" and mass_kg <= .11):
        raise ValueError("시험 품목 또는 트레이 질량을 확인하세요.")
    if not .25 <= friction <= 2. or not -15 <= com_mm <= 15:
        raise ValueError("마찰 배율은 0.25~2, 무게중심 이동은 ±15 mm 범위입니다.")
    catalog = {**PRODUCTS, sku: replace(PRODUCTS[sku], mass=mass_kg)}
    order = {sku: 1}
    stock = [{"id": 1, "sector": sector, "slot": 1, "sku": sku}]
    model = build_fleet(stock, order=order, cart_station="P-01", catalog=catalog, variable_inertia=bool(com_mm))
    data = mujoco.MjData(model)
    cargo = model.geom("unit1")
    cargo.friction[0] *= friction
    if com_mm:
        model.body(int(cargo.bodyid[0])).ipos[0] += com_mm / 1000
        mujoco.mj_setConst(model, data)
        mujoco.mj_resetData(model, data)
    index = 0 if robot == "R1" else 1
    levels = [100.0, 100.0]
    levels[index] = battery
    result = {
        "robot": robot,
        "sector": sector,
        "mass_kg": mass_kg,
        "controller": controller, "sku": sku, "friction": friction, "com_mm": com_mm,
        "handling": catalog[sku].handling, "slot": 1, "timeout": timeout,
        "start_pct": battery,
        "outside_registration_range": not 0.08 <= mass_kg <= 0.30,
        "lifted_at_s": None,
        "at_cart_s": None,
    }

    def record(event):
        if event.get("robot") != robot or event.get("unit") != 1:
            return
        # These transitions happen after lifting clear and after reading the cart QR.
        if event["phase"] == "clear_shelf":
            result["lifted_at_s"] = event["t_s"]
        elif event["phase"] == "lower":
            result["at_cart_s"] = event["t_s"]

    def observe(state, carriers):
        carrier = carriers[index]
        if carrier.unit and carrier.phase in ("approach_cart", "face_cart", "realign_pallet"):
            result["pose"] = carrier.pose()
            result["approach_error_mm"] = ((carrier.cart_approach - carrier.base.xpos[:2]) * 1000).round(2).tolist()
            result["mast_m"] = round(float(carrier.height[0]), 4)
        if carrier.phase == "withdraw" and carrier.receipt:
            if "jaw_contact_n" in carrier.receipt:
                result["jaw_contact_n"] = carrier.receipt["jaw_contact_n"]
            offset = np.linalg.norm(state.geom_xpos[carrier.g, :2] - carrier.target)
            result.update(result="placed", phase=carrier.phase, offset_mm=round(float(offset) * 1000, 2),
                          battery=carrier.battery.report())
            raise _Placed

    context = nullcontext()
    if viewer:
        from mujoco import viewer as gui
        context = gui.launch_passive(model, data)
    with context as window:
        if window:
            with window.lock():
                configure_camera(window.cam, model, robot, side=SECTORS[sector].side)
        try:
            final, _ = run(model, data, stock, timeout, stock=stock, order=order, catalog=catalog,
                           battery_percent=levels, pick_robot=robot, on_log=record,
                           on_frame=observe, viewer=window, show_reach=robot, controller=controller, on_read=recorder,
                           reach_history=previous)
        except _Placed:
            pass
        else:
            result.update(result=final["result"], phase=final["states"][robot], battery=final["batteries"][robot])
    return {
        **result,
        "t_s": round(data.time, 2),
        "base_xy_m": data.body(robot + "_base").xpos[:2].round(3).tolist(),
        "tool_z_m": round(float(data.site(robot + "_tool_face").xpos[2]), 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=("R1", "R2", "both"), default="both")
    parser.add_argument("--controller", choices=("baseline", "pid"), default="pid")
    parser.add_argument("--sku", choices=PRODUCTS, default="PARTS")
    parser.add_argument("--friction", type=float, default=1.)
    parser.add_argument("--com-mm", type=float, default=0.)
    parser.add_argument("--sector", default="1-R-2-3", help="선반 주소. 첫 번째 칸에서 집습니다.")
    parser.add_argument("--mass-kg", nargs="+", type=float, default=[0.30],
                        help="시험 상자 질량(kg). 등록 범위 0.08~0.30 kg 밖의 값은 모의 부하 시험 전용")
    parser.add_argument("--battery", type=float, default=100.0, help="시작 잔량(%%)")
    parser.add_argument("--timeout", type=float, default=270.0, help="한 번의 시험에 허용할 모의 초")
    parser.add_argument("--viewer", action="store_true", help="시험 중 선택한 로봇의 구동 범위 표시")
    args = parser.parse_args()
    robots = ("R1", "R2") if args.robot == "both" else (args.robot,)
    success = True
    for mass in args.mass_kg:
        for robot in robots:
            try:
                row = measure(robot, args.sector, mass, battery=args.battery,
                              timeout=args.timeout, viewer=args.viewer, controller=args.controller,
                              sku=args.sku, friction=args.friction, com_mm=args.com_mm)
            except ValueError as error:
                parser.error(str(error))
            print(json.dumps(row, ensure_ascii=False, allow_nan=False), flush=True)
            if row["result"] == "cancelled":
                return 1
            success &= row["result"] == "placed"
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
