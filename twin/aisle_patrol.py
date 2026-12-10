"""네 통로를 한 번에 주행하며 중앙 작업 위치에서 리프트를 왕복한다."""
import math
import time
from typing import NamedTuple

import mujoco
import numpy as np
from cargo_model import projected_offsets

from aisle_layout import AISLE_Y, LENGTH, LIFT_HEIGHTS, TURN_X
from build_scene import FRONT_RAYS, LIFT_TRAVEL, TRACK_Y, WHEEL_R, WHEEL_X
from rack_inspection import RackInspection
from simulation import check_state, step_budget


class Leg(NamedTuple):
    lane: int
    phase: str
    x: float
    y: float
    yaw: float
    lift: float = 0.0


def route(heights):
    for i, (y, lift) in enumerate(zip(AISLE_Y, heights)):
        direction = (-1) ** i
        yaw = 0.0 if direction > 0 else math.pi
        x = direction * TURN_X
        yield Leg(i, "face_aisle", -x, y, yaw)
        yield Leg(i, "drive_to_lift", 0, y, yaw)
        yield Leg(i, "raise", 0, y, yaw, lift)
        yield Leg(i, "lower", 0, y, yaw)
        yield Leg(i, "drive_to_exit", x, y, yaw)
        if i + 1 < len(AISLE_Y):
            yield Leg(i, "face_crossing", x, y, math.pi / 2)
            yield Leg(i, "change_aisle", x, AISLE_Y[i + 1], math.pi / 2)


def camera_pose(lane, phase):
    if phase in ("raise", "lower"):
        return (0.0, AISLE_Y[lane - 1], 0.48), 1.85, (165 if lane % 2 else -15), -13
    return (0.0, 0.0, 0.12), 13.8, 90, -66


def run(model, data, timeout, *, on_log, viewer=None, on_frame=None, heights=LIFT_HEIGHTS):
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("timeout must be finite and positive")
    if len(heights) != len(AISLE_Y) or not all(0 <= h <= LIFT_TRAVEL for h in heights):
        raise ValueError("four lift heights in the range 0 to 0.25 m are required")
    wheels = [[model.actuator(f"drive_{s}{i}").id for i in range(len(WHEEL_X))] for s in ("L", "R")]
    lift = data.actuator("lift").ctrl
    base = data.body("base")
    rack_ids = [model.body(f"rack_{i}").id for i in range(len(AISLE_Y) + 1)]
    rack_geom = np.isin(model.geom_bodyid, rack_ids)
    geom_roots = model.body_rootid[model.geom_bodyid]
    robot_geom = geom_roots == base.id
    free_bodies = model.jnt_bodyid[model.jnt_type == mujoco.mjtJoint.mjJNT_FREE]
    cargo_geom = np.isin(geom_roots, free_bodies) & ~robot_geom
    cargo_ids = np.flatnonzero(cargo_geom & (model.geom_contype != 0))
    inspection = RackInspection(model)
    range_addresses = [model.sensor(f"range_{name}").adr[0] for name, _, _ in FRONT_RAYS]
    legs = iter(route(heights))
    leg = next(legs)
    remaining = step_budget(timeout, model.opt.timestep)
    next_log = data.time
    hold_steps = 0
    speed = 0.0
    entered = False
    completed = 0
    brake_range = None
    last_cargo_state = None
    last_phase = None

    def front_range():
        values = data.sensordata[range_addresses]
        hits = values[values >= 0]
        return float(np.min(hits)) if len(hits) else None

    def cargo_clearance(turning):
        # Use simulated cargo outlines to cover gaps between the physical range rays.
        axes = base.xmat.reshape(3, 3).T
        nearest = math.inf
        for g in cargo_ids:
            center = axes @ (data.geom_xpos[g] - base.xpos)
            if np.linalg.norm(center) > model.geom_rbound[g] + 1.5:
                continue
            low, high = projected_offsets(model, g, axes @ data.geom_xmat[g].reshape(3, 3))
            lo, hi = center + low, center + high
            if lo[2] > 0.10 or hi[2] < -0.16:
                continue
            if turning:
                radial = math.hypot(max(0, lo[0], -hi[0]), max(0, lo[1], -hi[1]))
                if radial <= math.hypot(0.275, 0.25) + 0.04:
                    return 0.0
            elif hi[0] >= 0.275 and lo[1] <= 0.25 and hi[1] >= -0.25:
                nearest = min(nearest, max(0.0, lo[0] - 0.275))
        return nearest

    def sample():
        x, y = base.xpos[:2]
        extent = (-1) ** leg.lane * x
        progress = float(np.clip(extent + LENGTH / 2, 0, LENGTH)) if entered else 0.0
        return dict(t_s=float(data.time), lane=leg.lane + 1, phase=leg.phase if brake_range is None else "obstacle_brake",
                    base_x_m=float(x), base_y_m=float(y), base_speed_m_s=float(np.linalg.norm(data.sensor("base_vel").data[:2])),
                    lane_progress_m=progress, completed_lanes=completed, position_error_m=math.hypot(leg.x-x, leg.y-y),
                    lift_target_m=leg.lift, lift_m=float(data.sensor("lift_height").data[0]),
                    front_range_m=front_range(), brake_trigger_m=brake_range, **inspection.sample(data))

    def stop(reason, error=None):
        data.ctrl[wheels[0]] = data.ctrl[wheels[1]] = 0.0
        if error is not None:
            on_log(dict(t_s=float(data.time) if math.isfinite(data.time) else None, phase=leg.phase,
                        lane=leg.lane + 1, completed_lanes=completed, result=reason, reason=str(error)))
            return False
        final = {**sample(), "result": reason}
        on_log(final)
        if on_frame:
            on_frame(data, final)
        if viewer and viewer.is_running():
            viewer.set_texts((mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              f"Aisle {leg.lane + 1}   |   {reason.replace('_', ' ')}", ""))
            viewer.sync()
        return False

    try:
        check_state(data)
        mujoco.mj_forward(model, data)
        check_state(data)
    except FloatingPointError as error:
        return stop("simulation_error", error)
    last_camera = None
    while remaining:
        if viewer and not viewer.is_running():
            return stop("cancelled")
        start = time.monotonic()
        steps = min(5, remaining)
        dt = steps * model.opt.timestep
        drive = leg.phase in ("drive_to_lift", "drive_to_exit", "change_aisle")
        rotating = leg.phase in ("face_aisle", "face_crossing")
        fx, fy = math.cos(leg.yaw), math.sin(leg.yaw)
        dx, dy = leg.x - base.xpos[0], leg.y - base.xpos[1]
        along, lateral = fx * dx + fy * dy, -fy * dx + fx * dy
        yaw = math.atan2(base.xmat[3], base.xmat[0])
        desired_yaw = leg.yaw + (math.atan2(lateral, 0.60) if drive else 0.0)
        angle = math.remainder(desired_yaw - yaw, 2 * math.pi)
        forward = min(0.60, 1.8 * along) if drive and along > 0.015 else 0.0
        if (drive or rotating and abs(angle) > 0.018) and brake_range is None:
            distance = cargo_clearance(rotating)
            ray = front_range() if drive else None
            if ray is not None:
                distance = min(distance, ray)
            velocity = float(np.linalg.norm(data.sensor("base_vel").data[:2]))
            if distance <= 0.22 + velocity**2 / (2 * 0.8):
                brake_range = distance
                hold_steps = 0
        if brake_range is not None:
            forward = 0.0
        speed += np.clip(forward - speed, -0.8 * dt, 0.8 * dt)
        turn = 0.0
        if brake_range is None and (rotating or forward > 0) and abs(angle) > 0.018:
            turn = math.copysign(np.clip(2.8 * abs(angle), 0.38, 1.40), angle)
        data.ctrl[wheels[0]] = (speed - TRACK_Y * turn) / WHEEL_R
        data.ctrl[wheels[1]] = (speed + TRACK_Y * turn) / WHEEL_R
        lift[:] += np.clip(leg.lift - lift, -0.12 * dt, 0.12 * dt)
        mujoco.mj_step(model, data, nstep=steps)
        mujoco.mj_forward(model, data)
        remaining -= steps
        try:
            check_state(data)
        except FloatingPointError as error:
            return stop("simulation_error", error)

        x, y = base.xpos[:2]
        yaw = math.atan2(base.xmat[3], base.xmat[0])
        gyro = float(np.linalg.norm(data.sensor("base_gyro").data))
        extent = (-1) ** leg.lane * x
        on_lane = abs(y - AISLE_Y[leg.lane]) <= 0.24
        if leg.phase == "drive_to_lift" and on_lane and extent <= -LENGTH / 2:
            entered = True
        row = sample()
        position_error, height = row["position_error_m"], row["lift_m"]
        contacts = data.contact.geom
        a, b = contacts[:, 0], contacts[:, 1]
        if np.any((rack_geom[a] & robot_geom[b]) | (rack_geom[b] & robot_geom[a])):
            return stop("rack_contact")
        if np.any((cargo_geom[a] & robot_geom[b]) | (cargo_geom[b] & robot_geom[a])):
            return stop("cargo_contact")
        if leg.phase in ("drive_to_lift", "raise", "lower", "drive_to_exit") and not on_lane:
            return stop("outside_aisle")
        stopped = row["base_speed_m_s"] < 0.025 and gyro < math.radians(3)
        if brake_range is not None:
            ready = speed == 0
        elif rotating:
            ready = turn == 0 and abs(math.remainder(leg.yaw - yaw, 2 * math.pi)) < 0.035
        elif drive:
            ready = forward == 0 and position_error < 0.075
            if leg.phase == "drive_to_exit":
                ready = ready and entered and extent >= LENGTH / 2
        else:
            if position_error >= 0.075 or not stopped:
                return stop("lost_station")
            ready = lift[0] == leg.lift and abs(height - leg.lift) < 0.01 and abs(data.joint("lift").qvel[0]) < 0.01
        hold_steps = hold_steps + steps if ready and stopped else 0
        passed = hold_steps * model.opt.timestep >= (0.5 if leg.phase in ("raise", "lower") else 0.25)
        if passed and brake_range is not None:
            return stop("obstacle_stop")
        if passed and leg.phase == "drive_to_exit":
            completed += 1
            row["completed_lanes"] = completed
        row["result"] = "passed" if passed else "running"
        if on_frame:
            on_frame(data, row)
        if passed or data.time >= next_log or last_cargo_state != row["cargo_state"] or last_phase != row["phase"]:
            on_log(row)
            last_cargo_state = row["cargo_state"]
            last_phase = row["phase"]
            next_log = data.time + 0.5
        if viewer:
            pose = camera_pose(leg.lane + 1, leg.phase)
            if pose != last_camera:
                with viewer.lock():
                    viewer.cam.lookat[:], viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = pose
                last_camera = pose
            if passed or round(data.time * 100) % 10 == 0:
                viewer.set_texts((mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                  f"Aisle {leg.lane + 1} / 4    {row['phase'].replace('_', ' ')}\n"
                                  f"Distance  {row['lane_progress_m']:.2f} / {LENGTH:g} m\n"
                                  f"Lift  {height*100:.1f} cm    Cargo  {row['cargo_state']}", ""))
            viewer.sync()
            time.sleep(max(0.0, dt - (time.monotonic() - start)))
        if passed:
            if leg.phase == "change_aisle":
                entered = False
            leg = next(legs, None)
            if leg is None:
                return True
            hold_steps = 0
    return stop("timeout")
