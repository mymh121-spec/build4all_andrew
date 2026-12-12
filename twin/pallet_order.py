"""출고일별 주문을 4번 통로의 보관 위치에서 고정 팔레트 P-01로 운반한다."""

import json
import math
import time
from collections import Counter
from dataclasses import dataclass
from datetime import date
from pathlib import Path

import mujoco
import numpy as np
from aisle_layout import AISLE_Y
from build_scene import LIFT_TRAVEL, TRACK_Y, WHEEL_R, WHEEL_X, build
from fleet_cargo import PRODUCTS, check_load_limit, payload_kg
from packing import BOX_HALF, CAGE_CAPACITY, PALLET_CAPACITY, load_plan, packed_load_fits
from simulation import above_load_limit, check_state, step_budget, supported_kg
from tray_transfer import normal_force


@dataclass(frozen=True)
class Product:
    location: str
    x: float
    height: float
    mass: float
    color: tuple
    stock: int = 3


CATALOG = {
    "PARTS": Product("A4-01", 0.90, 0.060, 0.24, (0.18, 0.57, 0.72, 1)),
    "SUPPLIES": Product("A4-02", 2.65, 0.050, 0.16, (0.90, 0.55, 0.23, 1)),
}
PICK_Y = AISLE_Y[-1] + 0.45
DECK = 0.18
PALLET_X = 5.20


class OrderFormatError(ValueError):
    """출고 주문표를 읽을 수 없는 형식이다."""


def load_order_sheet(path, *, ship_date=None, demo_stock=False, by_destination=False, products=PRODUCTS, max_load_kg=None):
    def iso(value):
        if not isinstance(value, str) or date.fromisoformat(value).isoformat() != value:
            raise ValueError("ship_date must be YYYY-MM-DD")
        return value

    if ship_date is not None:
        iso(ship_date)
    orders = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(orders, dict) or not isinstance(orders.get("orders"), list):
        raise OrderFormatError("orders must be an array")
    if max_load_kg is not None:
        check_load_limit(max_load_kg)
    if "max_load_kg" in orders:
        sheet_limit = check_load_limit(orders["max_load_kg"])
        max_load_kg = sheet_limit if max_load_kg is None else min(sheet_limit, max_load_kg)
    daily = {}
    catalog = products if by_destination else CATALOG
    for order in orders["orders"]:
        if not isinstance(order, dict):
            raise OrderFormatError("each order must have ship_date and items")
        day = iso(order.get("ship_date"))
        destination = order.get("destination", "A")
        if destination not in ("A", "B"):
            raise OrderFormatError(f"{day}: destination must be A or B")
        if ship_date is not None and day != ship_date:
            continue
        if not by_destination and "destination" in order:
            raise OrderFormatError(f"{day}: {destination}행 카트 주문은 --stock-db warehouse.sqlite3 옵션으로 실행하세요.")
        items = order.get("items")
        if not isinstance(items, dict) or not items:
            raise ValueError(f"{day}: items must be a non-empty SKU to quantity mapping")
        for sku, n in items.items():
            if sku not in catalog or type(n) is not int or n <= 0:
                raise ValueError(f"{day}: invalid SKU or quantity: {sku} {n}")
        key = (day, destination) if by_destination else day
        daily.setdefault(key, Counter()).update(items)
    if ship_date is not None and not daily:
        raise ValueError(f"no order for {ship_date}")
    manifests = {}
    for day, quantities in daily.items():
        for sku, n in quantities.items():
            if demo_stock and not by_destination and n > CATALOG[sku].stock:
                raise ValueError(f"{sku}: requested {n}, in stock {CATALOG[sku].stock}")
        capacity = PALLET_CAPACITY if demo_stock and not by_destination else CAGE_CAPACITY
        if not by_destination and quantities.total() > capacity:
            raise ValueError(f"P-01 capacity is {capacity} packages")
        if not by_destination and max_load_kg is not None and payload_kg(quantities, catalog) > max_load_kg:
            raise OrderFormatError(f"{day} 화물 {payload_kg(quantities, catalog):g} kg이 팔레트 허용 하중 {max_load_kg:g} kg을 초과합니다.")
        manifests[day] = dict(sorted(quantities.items(), key=lambda item: -catalog[item[0]].mass))
    return manifests, max_load_kg


def load_orders(path, *, ship_date=None, demo_stock=False, by_destination=False, products=PRODUCTS):
    return load_order_sheet(path, ship_date=ship_date, demo_stock=demo_stock,
                            by_destination=by_destination, products=products)[0]


def load_order(path, ship_date, *, demo_stock=True):
    if ship_date is None:
        raise ValueError("ship_date must be YYYY-MM-DD")
    return load_orders(path, ship_date=ship_date, demo_stock=demo_stock)[ship_date]


def build_cell(rack_height_m=None):
    _, spec = build(four_aisles=True, rack_height_m=rack_height_m, cargo_layout="empty")
    spec.body("base").pos[:2] = [0, AISLE_Y[-1]]
    world = spec.worldbody
    wood = (0.64, 0.43, 0.26, 1)
    box = mujoco.mjtGeom.mjGEOM_BOX
    deck = world.add_body(name="P-01", pos=[PALLET_X, PICK_Y + 0.28, 0])
    for x in (-0.40, 0, 0.40):
        deck.add_geom(type=box, pos=[x, 0, 0.0675], size=[0.055, 0.40, 0.0675], rgba=wood)
    deck.add_geom(name="pallet_deck", type=box, pos=[0, 0, 0.1575], size=[0.50, 0.40, 0.0225], rgba=wood)
    add_pick_tool(spec.body("g1_left_wrist_yaw_link"))
    for sku, item in CATALOG.items():
        rack = world.add_body(name=item.location, pos=[item.x + 0.24, PICK_Y, 0])
        rack.add_geom(
            name=item.location + "_deck", type=box, pos=[0, 0, DECK / 2],
            size=[0.36, 0.095, DECK / 2], rgba=[0.32, 0.41, 0.44, 1],
        )
        for n in range(item.stock):
            unit = f"{sku}_{n + 1}"
            body = world.add_body(name=unit, pos=[item.x + 0.24 * n, PICK_Y, DECK + item.height / 2])
            body.add_freejoint()
            body.add_geom(name=unit, type=box, size=[*BOX_HALF, item.height / 2], mass=item.mass, rgba=item.color)
            body.add_site(name=unit + "_top", pos=[0, 0, item.height / 2], size=[0.002, 0, 0])
            add_grip(spec, unit, "tool_face", unit + "_grip")
    return spec.compile()


def add_pick_tool(wrist):
    tip = [0.09, 0.30, -0.12]
    wrist.add_geom(
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.05, 0.02, 0, *tip],
        size=[0.009, 0, 0],
        mass=0.04,
        contype=0,
        conaffinity=0,
        rgba=[0.52, 0.64, 0.63, 1],
    )
    wrist.add_geom(
        name="pick_pad",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        pos=tip,
        size=[0.026, 0.008, 0],
        mass=0.025,
        rgba=[0.12, 0.25, 0.24, 1],
    )
    wrist.add_site(name="tool_face", pos=[tip[0], tip[1], tip[2] - 0.008], size=[0.002, 0, 0])

def add_grip(spec, unit, tool, name):
    spec.add_equality(name=name, type=mujoco.mjtEq.mjEQ_WELD, active=0,
                      objtype=mujoco.mjtObj.mjOBJ_SITE, name1=tool, name2=unit+"_top")


def run(model, data, order, ship_date, timeout, *, on_log, viewer=None, on_frame=None, max_load_kg=None):
    """실제 접촉을 확인해 흡착을 켜고, 해제 후 지지 상태가 안정되어야 한 개를 집계한다."""
    planned_kg = payload_kg(order, CATALOG)
    if max_load_kg is not None and planned_kg > check_load_limit(max_load_kg):
        raise ValueError(f"화물 {planned_kg:g} kg이 팔레트 허용 하중 {max_load_kg:g} kg을 초과합니다.")
    wheels = [[model.actuator(f"drive_{side}{i}").id for i in range(len(WHEEL_X))] for side in ("L", "R")]
    pad = model.geom("pick_pad").id
    face = data.site("tool_face")
    lift = data.actuator("lift").ctrl
    deck = model.geom("pallet_deck").id
    queue = [(sku, f"{sku}_{i + 1}") for sku, qty in order.items() for i in range(qty)]
    plan = load_plan(len(queue), cage=False)
    delivered = Counter()
    placements = []
    step = model.opt.timestep
    remaining = step_budget(timeout, step)
    phase, held = "to_source", 0.0
    speed = 0.0
    mujoco.mj_forward(model, data)

    def stable(g, support, target):
        geom = data.geom(g)
        vel = data.joint(model.body(model.geom_bodyid[g]).jntadr[0]).qvel
        bottom = geom.xpos[2] - abs(geom.xmat.reshape(3, 3)[2]) @ model.geom_size[g]
        top = data.geom_xpos[support, 2] + abs(data.geom_xmat[support].reshape(3, 3)[2]) @ model.geom_size[support]
        return (
            np.linalg.norm(geom.xpos[:2] - target) < 0.018
            and abs(bottom - top) < 0.003
            and geom.xmat[8] > 0.995
            and np.linalg.norm(vel[:3]) < 0.012
            and np.linalg.norm(vel[3:]) < 0.06
            and normal_force(model, data, g, support) > 0.3
        )

    def emit(event, **extra):
        on_log(
            dict(
                ship_date=ship_date,
                pallet="P-01",
                phase=phase,
                result=event,
                t_s=round(data.time, 3) if math.isfinite(data.time) else None,
                requested=order,
                planned_load_kg=planned_kg,
                max_load_kg=max_load_kg,
                loaded={k: delivered[k] for k in order},
                **extra,
            )
        )

    def stop(reason):
        data.ctrl[wheels[0]] = data.ctrl[wheels[1]] = 0
        emit(
            reason,
            unit=unit,
            location=item.location,
            layer=layer + 1,
            column=col + 1,
            attached=bool(data.eq_active[grip]),
        )
        return False

    emit("started")
    for number, (sku, unit) in enumerate(queue):
        item = CATALOG[sku]
        slot = plan[number]
        layer, col = slot.layer, slot.column
        support = placements[slot.below][0] if slot.below is not None else deck
        g, grip = model.geom(unit).id, model.equality(unit + "_grip").id
        target = data.geom_xpos[support, :2].copy() if layer else data.geom_xpos[deck, :2] + (slot.x, slot.y)
        phase, held = "to_source", 0.0
        emit("picking", unit=unit, sku=sku, location=item.location, column=col + 1, layer=layer + 1)
        while remaining:
            wall = time.monotonic()
            if viewer and not viewer.is_running():
                return stop("cancelled")
            steps = min(5, remaining)
            dt = steps * step
            pos = data.geom_xpos[g]
            cargo_top = data.site(unit + "_top").xpos
            drive, turn, lift_target = 0.0, 0.0, LIFT_TRAVEL
            if phase in ("to_source", "to_pallet") and data.sensor("lift_height").data[0] > 0.235:
                delta = pos[:2] - face.xpos[:2] if phase == "to_source" else target - pos[:2]
                drive = float(np.clip(2.1 * delta[0], -0.48, 0.48))
                base = data.body("base")
                yaw = math.atan2(base.xmat[3], base.xmat[0])
                steer = (
                    np.clip(math.copysign(1, drive) * delta[1] * 2.5, -0.13, 0.13) if abs(delta[0]) > 0.04 else 0
                )
                turn = float(np.clip(3 * (steer - yaw), -0.8, 0.8))
            if phase == "engage":
                lift_target = lift[0] + cargo_top[2] - 0.003 - face.xpos[2]
            elif phase == "lower":
                bottom = pos[2] - abs(data.geom_xmat[g].reshape(3, 3)[2]) @ model.geom_size[g]
                top = (
                    data.geom_xpos[support, 2]
                    + abs(data.geom_xmat[support].reshape(3, 3)[2]) @ model.geom_size[support]
                )
                lift_target = lift[0] + top - 0.002 - bottom
            speed += float(np.clip(drive - speed, -dt * 0.7, dt * 0.7))
            data.ctrl[wheels[0]] = (speed - turn * TRACK_Y) / WHEEL_R
            data.ctrl[wheels[1]] = (speed + turn * TRACK_Y) / WHEEL_R
            lift[:] = np.clip(lift + np.clip(lift_target - lift, -dt * 0.10, dt * 0.10), 0, LIFT_TRAVEL)
            mujoco.mj_step(model, data, nstep=steps)
            mujoco.mj_forward(model, data)
            remaining -= steps
            try:
                check_state(data)
            except FloatingPointError:
                return stop("simulation_error")
            stopped = np.linalg.norm(data.sensor("base_vel").data[:2]) < 0.018
            pad_error = np.linalg.norm(face.xpos[:2] - cargo_top[:2])
            if data.eq_active[grip] and np.linalg.norm(face.xpos - cargo_top) > 0.035:
                return stop("lost_grip")
            if phase == "to_source":
                ready = pad_error < 0.012 and stopped and lift[0] > 0.24
                next_phase = "engage"
            elif phase == "engage":
                ready = pad_error < 0.018 and normal_force(model, data, pad, g) > 0.12
                next_phase = "lift"
            elif phase == "lift":
                ready = pos[2] - item.height / 2 > DECK + 0.12 and data.sensor("lift_height").data[0] > 0.238
                next_phase = "to_pallet"
            elif phase == "to_pallet":
                ready = np.linalg.norm(target - pos[:2]) < 0.005 and stopped
                next_phase = "lower"
            elif phase == "lower":
                ready = np.linalg.norm(target - pos[:2]) < 0.018 and normal_force(model, data, g, support) > 0.25
                next_phase = "release"
            else:
                ready = (
                    not data.eq_active[grip] and face.xpos[2] - cargo_top[2] > 0.035 and stable(g, support, target)
                )
                next_phase = "verified"
            held = held + dt if ready else 0.0
            if on_frame:
                on_frame(data, phase, unit, number)
            if viewer:
                with viewer.lock():
                    viewer.cam.lookat[:] = [data.body("base").xpos[0] + 0.22, PICK_Y, 0.36]
                    viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.05, 135, -24
                viewer.set_texts(
                    (
                        mujoco.mjtFont.mjFONT_SHADOW,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        f"{ship_date}  |  {item.location} -> P-01   Plan {planned_kg:g} kg\n{unit}   {phase}   {number}/{len(queue)}",
                        "",
                    )
                )
                viewer.sync()
                time.sleep(max(0, dt - (time.monotonic() - wall)))
            if held >= (0.5 if phase == "release" else 0.07):
                if phase == "engage":
                    data.eq_active[grip] = 1
                elif phase == "lower":
                    data.eq_active[grip] = 0
                phase, held = next_phase, 0.0
                if phase == "verified":
                    delivered[sku] += 1
                    placements.append((g, support, target))
                emit(
                    phase,
                    unit=unit,
                    sku=sku,
                    location=item.location,
                    column=col + 1,
                    layer=layer + 1,
                    support=model.geom(support).name,
                    cargo_m=pos.tolist(),
                )
                if phase == "verified":
                    break
        if phase != "verified":
            return stop("timeout")
    # 상단의 상자도 그 아래 상자가 팔레트에 남아 있을 때만 출고 수량으로 인정한다.
    supported = {deck}
    delivered.clear()
    for (sku, _), (g, support, target) in zip(queue, placements):
        if support in supported and stable(g, support, target):
            supported.add(g)
            delivered[sku] += 1
    load = sum(normal_force(model, data, g, deck) for g, s, _ in placements if s == deck)
    weight = planned_kg * abs(model.opt.gravity[2])
    actual_kg = supported_kg(load, model.opt.gravity[2])
    overloaded = above_load_limit(actual_kg, max_load_kg)
    in_stock = {
        sku: sum(
            bool(
                normal_force(model, data, model.geom(f"{sku}_{i + 1}").id, model.geom(item.location + "_deck").id)
                > 0.3
            )
            for i in range(item.stock)
        )
        for sku, item in CATALOG.items()
    }
    passed = (
        delivered == order
        and not overloaded
        and packed_load_fits(model, data, deck, ((s.layer, g) for s, (g, _, _) in zip(plan, placements)),
                             model.geom_size[deck, :2])
        and abs(load - weight) < 0.10 * weight
        and all(in_stock[k] == v.stock - delivered[k] for k, v in CATALOG.items())
    )
    phase = "pallet_check"
    emit(
        "passed" if passed else "unstable_load",
        pallet_load_kg=actual_kg,
        load_limit_exceeded=overloaded,
        expected_load_kg=planned_kg,
        pallet_load_n=round(float(load), 3),
        expected_load_n=round(weight, 3),
        remaining_stock=in_stock,
    )
    return passed
