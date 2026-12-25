"""두 로봇의 통로 예약, 카메라 확인, 접촉 피킹과 팔레트 인계를 같은 물리 시간에 실행한다."""

import math
import time
from collections import Counter
from contextlib import ExitStack
from datetime import datetime, timezone

import mujoco
import numpy as np
from build_scene import LIFT_TRAVEL, TRACK_Y, WHEEL_R, WHEEL_X
from cargo_model import projected_offsets
from fleet_battery import LOW_PERCENT, RESUME_PERCENT, Battery
from fleet_cargo import PRODUCTS as CATALOG
from fleet_cargo import (
    cage_plan,
    cart_label,
    check_load_limit,
    item_codes,
    next_pick,
    packing_version,
    payload_kg,
)
from fleet_reach import draw_reach
from fleet_scene import (
    CAM_X,
    CHARGERS,
    CROSS,
    GATE,
    HOMES,
    ITEM_MARKERS,
    LEVEL_HEIGHTS,
    MAST_TRAVEL,
    REACH_TRAVEL,
    CartQRReader,
    Reader,
    sector_xy,
    slot_xy,
    tag_x,
)
from l_cart import CART_OFFSETS, CartTransfer
from navigation import HEADROOM, MARGIN, scene_walls, transit_height
from navigation import plan as plan_transit
from packing import packed_load_fits
from pallet_order import DECK
from part_clearance import PartClearance
from roll_handling import inside_tray, roll_pose, roll_supported
from scene_assets import FIXTURE
from sector_stock import SECTORS
from simulation import above_load_limit, check_state, step_budget, supported_kg
from tray_transfer import normal_force

CART_APPROACH_Y = -1.40
CART_REACH = 0.53
# Allow two rejected pickups, replacement trips and the final return from outbound.
DEFAULT_TIMEOUT = 900.0


def pickup_distance(home, sector):
    """Distance along the controller's home, crossing, gate and scan waypoints."""
    _, lane_y = sector_xy(sector)
    scan_x = tag_x(sector) - SECTORS[sector].sign * CAM_X
    return abs(home[0] - CROSS) + abs(home[1] - lane_y) + abs(CROSS - GATE) + abs(GATE - scan_x)


def dispatch_timeout(count):
    return DEFAULT_TIMEOUT + 190 * max(0, count - 4)


class Traffic:
    def __init__(self):
        self.owner = {}

    def claim(self, robot, *zones):
        if any(self.owner.get(z, robot) != robot for z in zones):
            return False
        self.owner.update(dict.fromkeys(zones, robot))
        return True

    def release(self, robot, *zones):
        for z in zones:
            if self.owner.get(z) != robot:
                raise RuntimeError(f"{robot} does not own {z}")
            del self.owner[z]


def half_z(m, d, g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return projected_offsets(m, g, d.geom_xmat[g].reshape(3, 3))[1][2]
    return abs(d.geom_xmat[g].reshape(3, 3)[2]) @ m.geom_size[g]


def level_load(m, d, g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return abs(d.geom_xmat[g, 8]) < .08
    return d.geom_xmat[g, 8] > .995


def weighing_deck(m, d, supports, packages):
    """Sum vertical contact forces transferred to the deck and its fixed chocks."""
    load = 0.0
    wrench = np.empty(6)
    for i, contact in enumerate(d.contact):
        a, b = contact.geom1, contact.geom2
        if a in packages and b in supports:
            sign = -1
        elif b in packages and a in supports:
            sign = 1
        else:
            continue
        if contact.efc_address >= 0:
            mujoco.mj_contactForce(m, d, i, wrench)
            load += sign * (contact.frame.reshape(3, 3)[:, 2] @ wrench[:3])
    return load


def seated(m, d, g, support, target):
    bottom = d.geom_xpos[g, 2] - half_z(m, d, g)
    top = d.geom_xpos[support, 2] + half_z(m, d, support)
    velocity = d.joint(m.body(m.geom_bodyid[g]).jntadr[0]).qvel
    return (
        np.linalg.norm(d.geom_xpos[g, :2] - target) < 0.023
        and abs(bottom - top) < 0.003
        and level_load(m, d, g)
        and np.linalg.norm(velocity[:3]) < 0.013
        and np.linalg.norm(velocity[3:]) < 0.06
        and normal_force(m, d, g, support) > 0.3
    )


class Carrier:
    def __init__(self, m, d, index, traffic, log, cartons, percent=100.0, destination="A", catalog=CATALOG, cart_no=0):
        self.cart_id = cart_label(destination, cart_no)
        self.catalog = catalog
        self.m, self.d, self.home, self.traffic, self.log = m, d, HOMES[index], traffic, log
        self.name = f"R{index + 1}"
        self.destination = destination
        self.dock = m.site("cart_station_P-01").pos[:2].copy()
        self.battery = Battery(percent)
        self.charger = CHARGERS[index]
        self.cartons = cartons
        prefix = self.name + "_"
        self.wheels = [
            [m.actuator(f"{prefix}drive_{s}{i}").id for i in range(len(WHEEL_X))] for s in ("L", "R")
        ]
        self.base = d.body(prefix + "base")
        self.face = d.site(prefix + "tool_face")
        self.pad = m.geom(prefix + "pick_pad").id
        self.torso = d.actuator(prefix + "lift").ctrl
        self.lift = d.actuator(prefix + "mast").ctrl
        self.height = d.sensor(prefix + "mast_height").data
        self.lift_velocity = d.joint(prefix + "mast").qvel
        self.reach = d.actuator(prefix + "reach").ctrl
        self.extension = d.joint(prefix + "reach").qpos
        self.vel = d.sensor(prefix + "base_vel").data
        self.gyro = d.sensor(prefix + "base_gyro").data
        self.speed = 0.0
        self.phase = "parked"
        self.wait_s = 0.0
        self.tag = None
        self.unit = None
        self.receipt = None
        self.rejected_sku = None
        self.held = 0.0
        self.recovering = False
        self.realignments = 0
        self.placement_adjustments = []
        self.avoid_scene = None
        self.transits = []
        self.detours = []
        self.route = None

    def start(self, u, index, slot, lower):
        self.unit = u
        self.index = index
        self.sector = u["sector"]
        address = SECTORS[self.sector]
        self.lane = str(address.line)
        self.sign = address.sign
        self.pick_heading = 0.0 if self.sign == 1 else math.pi
        self.level = address.level
        self.source = self.m.geom("deck" + self.sector).id
        self.surface = LEVEL_HEIGHTS[self.level - 1]
        self.scan_height = LIFT_TRAVEL + self.surface - DECK
        _, self.y = sector_xy(self.sector)
        self.pick_xy = np.array(slot_xy(self.sector, u["slot"]))
        self.g = self.m.geom("unit" + str(u["id"])).id
        self.handling = self.catalog[u["sku"]].handling
        self.jaw_holding = False
        self.jaw_close_s = 0.0
        if self.handling == "jaws":
            self.jaw_drop = self.d.actuator(f"{self.name}_jaw_drop").ctrl
            self.jaw_ctrl = [self.d.actuator(f"{self.name}_jaw_{s}").ctrl for s in ("left", "right")]
            self.jaw_pads = [[self.m.geom(f"{self.name}_jaw_{s}_pad{end}").id for end in ("", "_rear")]
                             for s in ("left", "right")]
        self.pick_surface = self.m.geom(f"unit{u['id']}_tab").id if self.handling == "tray" else self.g
        self.top = self.d.site(f"unit{u['id']}_top")
        self.grip = None if self.handling == "jaws" else self.m.equality(f"{self.name}_unit{u['id']}_grip").id
        self.support = self.m.geom("pallet_deck").id if lower is None else lower
        self.center_stack = lower is not None and self.handling == "box"
        self.target = (
            self.dock + (slot.x, slot.y) if lower is None else self.d.geom_xpos[lower, :2].copy()
        )
        # Reach deeper rows with the boom, keeping the tracks outside the door.
        self.cart_reach = CART_REACH + self.target[1] - (self.dock[1] - 0.05)
        # Facing the cage, the tool sits 0.45 m to the chassis's left.
        self.cart_approach = (self.target[0] + 0.45, CART_APPROACH_Y)
        self.tag, self.scanned_sku, self.receipt = None, None, None
        self.scanned_cart = None
        self.rejected_sku = None
        self.dock_retries = 0
        self.change("request_lane")

    def holding(self):
        return self.jaw_holding if self.handling == "jaws" else bool(self.d.eq_active[self.grip])

    def change(self, phase):
        self.phase, self.held = phase, 0.0
        self.route = None
        self.recovering = False
        self.phase_started_at = self.d.time
        self.log(
            {
                "t_s": round(self.d.time, 2),
                "robot": self.name,
                "phase": phase,
                "battery_pct": round(self.battery.percent, 2),
                "sector": self.sector,
                "rack": SECTORS[self.sector].rack,
                "side": SECTORS[self.sector].side,
                "level": self.level,
                "shelf_m": self.surface,
                "lift_m": round(float(self.height[0]), 3),
                "tool_m": round(float(self.face.xpos[2]), 3),
                "reach_m": round(float(self.extension[0]), 3),
                "unit": self.unit["id"],
                "sku": self.unit["sku"],
                "slot": self.unit["slot"],
                "tag": self.tag,
                "scanned_sku": self.scanned_sku,
                "destination": self.destination,
                "scanned_cart": self.scanned_cart,
                "handling": self.handling,
            }
        )

    def power_phase(self, phase):
        self.phase, self.held = phase, 0.0
        self.log({"robot": self.name, "t_s": round(self.d.time, 2), "phase": phase,
                  "battery_pct": round(self.battery.percent, 2), "sku": None, "unit": None})

    def docked(self):
        return (math.dist(self.base.xpos[:2], self.charger) <= 0.05
                and math.hypot(*self.vel[:2]) < 0.022 and abs(self.gyro[2]) < 0.05)

    def navigate(self, point, axis, at=None, tolerance=0.026):
        pos = self.base.xpos[:2] if at is None else at
        dx, dy = point - pos
        c, s = math.cos(axis), math.sin(axis)
        along, lateral = c * dx + s * dy, c * dy - s * dx
        yaw = math.atan2(self.base.xmat[3], self.base.xmat[0])
        steer = (
            math.copysign(1, along) * np.clip(math.atan2(lateral, 0.34), -0.29, 0.29)
            if abs(along) > 0.024
            else 0.0
        )
        error = math.remainder(axis + steer - yaw, 2 * math.pi)
        turn = 0 if abs(error) < 0.012 else math.copysign(np.clip(3.4 * abs(error), 0.32, 1.7), error)
        drive = float(np.clip(2.0 * along, -0.65, 0.65)) if abs(error) < 0.35 else 0.0
        # Cross-aisle waypoints lead into a turn. A small sideways offset at
        # standstill is taken up by the next straight leg.
        at_waypoint = np.linalg.norm([dx, dy]) < tolerance
        if at is None and axis == math.pi / 2 and abs(along) < 0.002:
            at_waypoint = abs(lateral) < 0.055
        ready = (
            at_waypoint
            and abs(math.remainder(axis - yaw, 2 * math.pi)) < 0.035
            and np.linalg.norm(self.vel[:2]) < 0.022
            and abs(self.gyro[2]) < 0.05
        )
        return drive, turn, ready

    def recover_alignment(self, point, axis, *, corner=False):
        """Turn to the waypoint, close the residual gap, then align the chassis."""
        delta = point - self.base.xpos[:2]
        distance = math.hypot(*delta)
        yaw = math.atan2(self.base.xmat[3], self.base.xmat[0])
        # Once lateral error is small, straighten while closing the longitudinal gap.
        yaw_error = math.remainder(axis - yaw, math.tau)
        fine_turn = corner or axis != 0
        if distance < .035 and abs(yaw_error) < (.09 if fine_turn else .035):
            settled = math.hypot(*self.vel[:2]) < .022 and abs(self.gyro[2]) < .05
            # Stop the straight approach before rotating to face the pallet.
            # Use proportional steering at detour corners and when facing the pallet.
            # A minimum steering pulse can keep the gyro above the stop threshold.
            deadband = .017 if fine_turn else .035
            turn = 0. if abs(yaw_error) < deadband else 3.4 * yaw_error
            return 0., turn, settled and abs(yaw_error) < .035
        side = delta[1] * math.cos(axis) - delta[0] * math.sin(axis)
        if abs(side) < .025 and abs(math.remainder(axis - yaw, math.tau)) < .35:
            return self.navigate(point, axis, tolerance=.035)
        bearing = math.atan2(delta[1], delta[0])
        direction = 1 if math.cos(bearing - yaw) >= 0 else -1
        heading = axis if distance < .035 else bearing + (math.pi if direction < 0 else 0)
        error = math.remainder(heading - yaw, math.tau)
        drive = direction * min(.15, distance * 1.8) if distance >= .035 and abs(error) < .20 else 0.
        turn = math.copysign(np.clip(3.4 * abs(error), .32, 1.3), error) if abs(error) > .012 else 0.
        return drive, turn, False

    def home_transit(self, goal):
        """Keep the detour inside this robot's outside apron under the east lock."""
        if self.route is None:
            height = transit_height(self.m, self.d, self.name, LIFT_TRAVEL)
            walls = scene_walls(self.avoid_scene, height + HEADROOM)
            start = self.base.xpos[:2]
            south = self.home[1] < 0
            bounds = (5.8, -5.8, 9.6, -3.) if south else (5.8, 3., 9.6, 5.8)
            self.route = plan_transit(start, goal, walls, bounds)
            if len(self.route) > 2 and self.phase == "return_home":
                # Finish with a straight reverse into the original parking pose.
                # The subsequent cart tow starts along the horizontal axis.
                staging = (goal[0] + .85, goal[1])
                first = plan_transit(start, staging, walls, bounds)
                last = plan_transit(staging, goal, walls, bounds)
                if first:
                    elbow = (staging[0], first[-2][1])
                    if (math.dist(elbow, first[-2]) > .5 and math.dist(elbow, staging) > .5
                            and len(plan_transit(first[-2], elbow, walls, bounds)) == 2
                            and len(plan_transit(elbow, staging, walls, bounds)) == 2):
                        first.insert(-1, elbow)
                self.route = [*first, goal] if first and len(last) == 2 else []
            self.transits.append({
                "phase": self.phase, "height_m": round(height, 4), "headroom_m": HEADROOM,
                "blocked_by": [w.name for w in walls if w.blocks(start, goal, MARGIN)],
                "decision": "no_route" if not self.route else "direct" if len(self.route) == 2 else "detour",
            })
            if len(self.route) != 2:
                self.detours.append({"phase": self.phase, "path_m": self.route, "t_s": round(self.d.time, 2)})
            self.leg = 1
            self.leg_time = self.d.time
        if not self.route:
            return "no_route"
        if len(self.route) == 2:
            return self.navigate(goal, 0, tolerance=.035)
        elapsed = self.d.time - self.leg_time
        if elapsed > 25:
            return "detour_alignment_failed"
        p, q = self.route[self.leg-1:self.leg+1]
        axis = math.pi / 2 if abs(q[1] - p[1]) > abs(q[0] - p[0]) else 0.
        v, w, ready = self.navigate(q, axis, tolerance=.035)
        if elapsed > 10 and not ready:
            v, w, ready = self.recover_alignment(q, axis, corner=True)
        if ready and self.leg < len(self.route)-1:
            self.leg += 1
            self.leg_time = self.d.time
            return 0., 0., False
        return v, w, ready

    def motion(self):
        return {"yaw_rad": round(math.atan2(self.base.xmat[3], self.base.xmat[0]), 5),
                "speed_m_s": round(math.hypot(*self.vel[:2]), 5),
                "yaw_rate_rad_s": round(float(self.gyro[2]), 5),
                "xy_m": self.base.xpos[:2].round(5).tolist()}

    def on_source_shelf(self, geom):
        bottom = self.d.geom_xpos[geom, 2] - half_z(self.m, self.d, geom)
        return (
            np.linalg.norm(self.d.geom_xpos[geom, :2] - self.pick_xy) <= 0.04
            and abs(bottom - self.surface) <= 0.012
            and normal_force(self.m, self.d, geom, self.source) > 0.12
        )

    def drive(self, drive, turn, dt):
        self.speed += float(np.clip(drive - self.speed, -0.85 * dt, 0.85 * dt))
        self.d.ctrl[self.wheels[0]] = (self.speed - turn * TRACK_Y) / WHEEL_R
        self.d.ctrl[self.wheels[1]] = (self.speed + turn * TRACK_Y) / WHEEL_R

    def command(self, dt, scan):
        drive, turn, z = 0.0, 0.0, LIFT_TRAVEL
        ready = False
        next_phase = None
        phase = self.phase
        if self.height[0] > LIFT_TRAVEL + 0.10 and self.base.xmat[8] < math.cos(math.radians(10)):
            return "mast_tilt_stop"
        if phase in (
            "align_level",
            "scan",
            "raise_item",
            "clear_shelf",
            "extend_pick",
            "retract_empty",
        ):
            z = self.scan_height
        reach_target = 0.0
        if self.unit and phase in ("extend_pick", "align_pick", "engage", "raise_item"):
            reach_target = self.reach[0] + self.sign * (self.pick_xy[0] - self.face.xpos[0])
        if phase in ("extend_for_cart", "dock_pallet", "lower", "release"):
            reach_target = self.cart_reach
        if phase in ("to_charger", "from_charger"):
            target = self.charger if phase == "to_charger" else self.home
            drive, turn, ready = self.navigate(target, 0, tolerance=0.05)
            if ready and self.held >= 0.25:
                self.power_phase("charging" if phase == "to_charger" else "parked")
                drive = turn = 0.0
        elif phase == "charging":
            if math.dist(self.base.xpos[:2], self.charger) > 0.05:
                self.power_phase("to_charger")
            elif self.battery.percent >= RESUME_PERCENT and self.docked():
                self.battery.cycles += 1
                self.power_phase("from_charger")
        elif phase == "request_lane":
            if self.traffic.claim(self.name, "east", self.lane):
                self.change("leave_home")
            else:
                self.wait_s += dt
        elif phase == "request_dock":
            if self.traffic.claim(self.name, "east"):
                self.change("leave_lane")
            else:
                self.wait_s += dt
        elif phase == "scan":
            self.tag = scan(self.name)
            if self.tag != self.sector:
                self.change("tag_mismatch" if self.tag else "tag_unreadable")
                return self.phase
            occupants = [g for g in self.cartons if self.on_source_shelf(g)]
            if len(occupants) != 1:
                self.change("slot_mismatch")
                return self.phase
            self.observed = occupants[0]
            self.observed_top = self.d.site(self.m.geom(self.observed).name + "_top")
            self.change("extend_pick")
        elif phase == "extend_pick":
            ready = np.linalg.norm(self.pick_xy - self.face.xpos[:2]) < 0.016
            next_phase = "align_pick"
        elif phase == "retract_empty":
            ready = self.extension[0] < 0.008
            next_phase = "lower_for_travel"
        elif phase == "clear_shelf":
            clearance = abs(self.d.geom_xpos[self.g, 0] - self.d.geom_xpos[self.source, 0])
            _, extent = projected_offsets(self.m, self.g, self.d.geom_xmat[self.g].reshape(3, 3))
            ready = (
                self.extension[0] < 0.008
                and clearance > self.m.geom_size[self.source, 0] + extent[0] + 0.02
            )
            next_phase = "lower_for_travel"
        elif phase == "align_level":
            ready = abs(self.height[0] - self.scan_height) < 0.015 and abs(self.lift_velocity[0]) < 0.015
            next_phase = "scan"
        elif phase == "lower_for_travel":
            ready = abs(self.height[0] - LIFT_TRAVEL) < 0.015
            next_phase = "carry_to_gate"
        elif phase == "extend_for_cart":
            ready = abs(self.extension[0] - self.cart_reach) < 0.008
            next_phase = "dock_pallet"
        elif phase == "align_pick":
            if self.handling == "jaws":
                self.jaw_drop[:] = .072
            # Settle the extended mast above the carton before the final descent.
            gap = self.face.xpos[2] - self.observed_top.xpos[2]
            z = self.lift[0] + 0.045 - gap
            ready = (
                np.linalg.norm(self.pick_xy - self.face.xpos[:2]) < 0.016
                and abs(gap - 0.045) < 0.006
                and np.linalg.norm(self.gyro[:2]) < 0.025
            )
            next_phase = "engage"
        elif phase not in ("parked", "engage", "raise_item", "lower", "release"):
            motion = {
                "leave_home": ((CROSS, self.home[1]), 0, "enter_cross"),
                "enter_cross": ((CROSS, self.y), math.pi / 2, "enter_lane"),
                "enter_lane": ((GATE, self.y), self.pick_heading, "approach_tag"),
                "approach_tag": (
                    (tag_x(self.sector) - self.sign * CAM_X, self.y),
                    self.pick_heading,
                    "align_level",
                ),
                "carry_to_gate": ((GATE, self.y), self.pick_heading, "request_dock"),
                "leave_lane": ((CROSS, self.y), self.pick_heading, "cross_to_pallet"),
                "cross_to_pallet": ((CROSS, CART_APPROACH_Y), math.pi / 2, "approach_cart"),
                "approach_cart": (self.cart_approach, 0, "face_cart"),
                "face_cart": (self.cart_approach, math.pi / 2, "extend_for_cart"),
                "dock_pallet": (self.target, math.pi / 2, "lower"),
                "realign_pallet": (self.cart_approach, math.pi / 2, "extend_for_cart"),
                "withdraw": (self.cart_approach, math.pi / 2, "leave_cart"),
                "leave_cart": ((CROSS, CART_APPROACH_Y), 0, "return_cross"),
                "return_cross": ((CROSS, self.home[1]), math.pi / 2, "return_home"),
                "return_home": (self.home, 0, "parked"),
            }
            point, axis, next_phase = motion[phase]
            at = self.d.geom_xpos[self.g, :2] if phase == "dock_pallet" else None
            tol = 0.016 if phase == "dock_pallet" else 0.035
            if self.height[0] > 0.23:
                drive, turn, ready = self.navigate(point, axis, at, tol)
                if self.avoid_scene and phase in ("leave_home", "return_home"):
                    command = self.home_transit(point)
                    if isinstance(command, str):
                        return command
                    drive, turn, ready = command
                if phase in ("approach_cart", "face_cart", "realign_pallet", "return_cross"):
                    elapsed = self.d.time - self.phase_started_at
                    if elapsed > 30:
                        return "return_alignment_failed" if phase == "return_cross" else "cart_alignment_failed"
                    # After rejecting a carton, a robot may arrive abeam of the
                    # waypoint. Straight steering then has zero forward command.
                    recover = elapsed > 7
                    if phase == "return_cross":
                        dx, dy = point - self.base.xpos[:2]
                        recover = elapsed > 5 and abs(dy) < .002 and abs(dx) >= .055
                    if recover and not ready and not self.recovering:
                        self.recovering = True
                        self.realignments += 1
                    if self.recovering:
                        drive, turn, ready = self.recover_alignment(point, axis, corner=phase == "return_cross")
                if phase == "dock_pallet":
                    ready = ready and abs(point[1] - at[1]) < 0.006
                    if self.d.time - self.phase_started_at > 20:
                        return "dock_alignment_failed"
                    if (self.d.time - self.phase_started_at > 6 and np.linalg.norm(point - at) < tol
                            and abs(point[1] - at[1]) < .006 and abs(self.base.xmat[0]) < .030
                            and self.base.xmat[3] > 0):
                        drive = turn = 0.
                if at is not None and abs(point[1] - at[1]) < 0.001 and abs(point[0] - at[0]) >= tol:
                    if self.dock_retries >= 2:
                        return "dock_alignment_failed"
                    self.dock_retries += 1
                    self.change("realign_pallet")
                    ready = False
        elif phase == "engage":
            if not self.on_source_shelf(self.g) and not (self.handling == "jaws" and self.jaw_ctrl[0][0] > 0):
                self.change("slot_mismatch")
                return self.phase
            z = self.lift[0] + self.top.xpos[2] - 0.003 - self.face.xpos[2]
            ready = (
                self.tag == self.sector
                and self.scanned_sku == self.unit["sku"]
                and np.linalg.norm(self.top.xpos[:2] - self.face.xpos[:2]) < 0.020
                and normal_force(self.m, self.d, self.pad, self.pick_surface) > 0.12
            )
            next_phase = "raise_item"
            if self.handling == "jaws":
                z += .008
                if abs(self.face.xpos[2] - self.top.xpos[2] - .005) < .006:
                    for ctrl in self.jaw_ctrl:
                        ctrl[:] = .065
                self.jaw_forces = [sum(normal_force(self.m, self.d, pad, self.g) for pad in pads)
                                   for pads in self.jaw_pads]
                ready = min(self.jaw_forces) > .40
                if self.jaw_ctrl[0][0]:
                    self.jaw_close_s += dt
                    if self.jaw_close_s > 2 and not ready:
                        for ctrl in self.jaw_ctrl:
                            ctrl[:] = 0
                        return "jaw_contact_missing"
        elif phase == "raise_item":
            ready = (
                self.height[0] > self.scan_height - 0.013
                and self.d.geom_xpos[self.g, 2] - half_z(self.m, self.d, self.g) > self.surface + 0.11
            )
            next_phase = "clear_shelf"
        elif phase == "lower":
            top = self.d.geom_xpos[self.support, 2] + half_z(self.m, self.d, self.support)
            bottom = self.d.geom_xpos[self.g, 2] - half_z(self.m, self.d, self.g)
            # Correct depth once, in free space. Never move the scoring target.
            if self.center_stack and self.d.time - self.phase_started_at >= .36 and bottom > top + .01:
                error = self.target[1] - self.d.geom_xpos[self.g, 1]
                delta = float(np.clip(error, -.025, .025))
                self.cart_reach = float(np.clip(self.cart_reach + delta, 0, REACH_TRAVEL))
                reach_target = self.cart_reach
                self.placement_adjustments.append({"unit": self.unit["id"], "depth_mm": round(delta * 1000, 3)})
                self.center_stack = False
            z = self.lift[0] + top - 0.002 - bottom
            ready = normal_force(self.m, self.d, self.g, self.support) > 0.25
            next_phase = "release"
        elif phase == "release":
            ready = (
                not self.holding()
                and self.face.xpos[2] - self.top.xpos[2] > 0.035
                and seated(self.m, self.d, self.g, self.support, self.target)
            )
            if not ready and self.d.time - self.phase_started_at > 8:
                return "load_not_seated"
            next_phase = "withdraw"
        self.drive(drive, turn, dt)
        lift_speed = 0.24 if phase in ("align_level", "lower_for_travel") else 0.12
        self.lift[:] = np.clip(
            self.lift + np.clip(z - self.lift, -dt * lift_speed, dt * lift_speed), 0, MAST_TRAVEL
        )
        self.torso[:] = min(self.lift[0], LIFT_TRAVEL)
        self.reach[:] = np.clip(
            self.reach + np.clip(reach_target - self.reach, -dt * 0.14, dt * 0.14), 0, REACH_TRAVEL
        )
        if self.unit and self.holding():
            if self.handling == "jaws":
                x, y, z = self.base.xmat.reshape(3, 3).T @ (self.d.geom_xpos[self.g] - self.face.xpos)
                if abs(x) > .035 or abs(y) > .025 or not -.065 < z < -.008:
                    return "lost_grip"
            elif np.linalg.norm(self.face.xpos - self.top.xpos) > 0.04:
                return "lost_grip"
        self.held = self.held + dt if ready else 0.0
        settle = 0.5 if phase == "release" else 0.35 if phase == "align_pick" else 0.07
        if next_phase and self.held >= settle:
            if phase in ("dock_pallet", "lower"):
                self.scanned_cart = scan(self.name, cart=True)
                if self.scanned_cart != self.cart_id:
                    self.change("cart_qr_unreadable" if self.scanned_cart is None else "cart_destination_mismatch")
                    return self.phase
            if phase == "enter_lane":
                self.traffic.release(self.name, "east")
            elif phase == "align_pick":
                wide = self.handling == "tray"
                self.scanned_sku = scan(self.name, item=True, wide=wide)
                if self.scanned_sku is None:
                    self.scanned_sku = scan(self.name, item=True, wide=not wide)
                if self.scanned_sku != self.unit["sku"]:
                    self.change("item_unreadable" if self.scanned_sku is None else "item_mismatch")
                    return self.phase
                if self.observed != self.g or not self.on_source_shelf(self.g):
                    self.change("slot_mismatch")
                    return self.phase
                if self.handling == "tray" and not inside_tray(self.d, self.m.geom(self.g).name):
                    return "roll_left_tray"
            elif phase == "engage":
                if self.handling == "jaws":
                    self.jaw_holding = True
                else:
                    self.d.eq_active[self.grip] = 1
            elif phase == "leave_lane":
                self.traffic.release(self.name, self.lane)
                if self.rejected_sku:
                    next_phase = "return_cross"
            elif phase == "lower":
                if self.handling == "jaws":
                    for ctrl in self.jaw_ctrl:
                        ctrl[:] = 0
                    self.jaw_holding = False
                else:
                    self.d.eq_active[self.grip] = 0
            elif phase == "release":
                if self.handling == "jaws":
                    self.jaw_drop[:] = 0
                self.receipt = {
                    "unit": self.unit["id"],
                    "robot": self.name,
                    "tag": self.tag,
                    "scanned_sku": self.scanned_sku,
                    "pallet_slot": self.index + 1,
                    "scanned_cart": self.scanned_cart,
                }
                if self.handling == "jaws":
                    self.receipt["jaw_contact_n"] = self.jaw_forces
            elif phase == "return_home":
                self.traffic.release(self.name, "east")
            self.change(next_phase)
        return None


def run(
    m,
    d,
    tasks,
    timeout,
    *,
    on_log,
    viewer=None,
    on_frame=None,
    clearance=None,
    avoid_scene=None,
    on_scan=None,
    on_item_scan=None,
    on_cart_scan=None,
    reader=None,
    stock=(),
    order=None,
    battery_percent=(100.0, 100.0),
    destination="A",
    catalog=CATALOG,
    cart_no=0,
    dispatch_policy="queue",
    max_load_kg=None,
    show_reach=None,
    pick_robot=None,
    control_pc=None,
):
    if pick_robot not in (None, "R1", "R2"):
        raise ValueError("피킹 로봇은 R1 또는 R2여야 합니다.")
    if dispatch_policy not in ("queue", "nearest"):
        raise ValueError("Unknown dispatch policy")
    if destination not in CART_OFFSETS:
        raise ValueError("주문 목적지는 A 또는 B여야 합니다.")
    traffic = Traffic()
    cartons = [i for i in range(m.ngeom) if m.geom(i).name.startswith("unit") and m.geom(i).name[4:].isdigit()]
    if len(battery_percent) != 2:
        raise ValueError("R1과 R2의 초기 배터리 잔량을 각각 지정하세요.")
    carriers = [Carrier(m, d, i, traffic, on_log, cartons, battery_percent[i], destination, catalog, cart_no) for i in range(2)]
    dock = carriers[0].dock
    if avoid_scene:
        for c in carriers:
            c.avoid_scene = avoid_scene
    roots = m.body_rootid[m.geom_bodyid]
    owners = np.zeros(m.ngeom, dtype=int)
    for i, c in enumerate(carriers, 1):
        owners[roots == c.base.id] = i
    receipts = []
    unsupported_s = {}
    deck = m.geom("pallet_deck").id
    placements = {}
    staged = sorted((u for u in stock if u.get("pallet_slot")), key=lambda u: u["pallet_slot"])
    requested = Counter(order) if order is not None else Counter(u["sku"] for u in [*staged, *tasks])
    planned_kg = payload_kg(requested, catalog)
    if max_load_kg is not None and planned_kg > check_load_limit(max_load_kg):
        raise ValueError(f"화물 {planned_kg:g} kg이 카트 허용 하중 {max_load_kg:g} kg을 초과합니다.")
    version = staged[0].get("packing_version", 0) if staged else packing_version(requested)
    manifest = (staged[0].get("packing_order") or {"PARTS": staged[0].get("packing_count", 4)}) if staged else requested
    plan = cage_plan(manifest, version, catalog)
    trays = {m.geom(f"unit{u['id']}").id: f"unit{u['id']}" for u in [*stock, *tasks] if u["sku"] == "ROLL_TRAY"}
    cargo_geoms = {}
    for g in cartons:
        bodies = [m.geom_bodyid[g]]
        if g in trays:
            bodies.append(m.body(trays[g] + "_contents").id)
        cargo_geoms[g] = np.flatnonzero(np.isin(m.geom_bodyid, bodies))
    for unit in staged:
        index = unit["pallet_slot"] - 1
        slot = plan[index]
        support = deck if slot.below is None else placements[slot.below][0]
        saved_xy = unit["packed_pose"][:2] if unit.get("packed_pose") else (slot.x, slot.y)
        placements[index] = (m.geom(f"unit{unit['id']}").id, support, dock + saved_xy)
    blocked_slots = {(u["sector"], u["slot"]) for u in stock if (u.get("misplaced_sku") or u.get("label_unreadable"))}
    pending = [u for u in tasks if (u["sector"], u["slot"]) not in blocked_slots]
    assigned_ids = {u["id"] for u in tasks}
    backups = [u for u in stock if u["sector"] and not (u.get("misplaced_sku") or u.get("label_unreadable")) and u["id"] not in assigned_ids]
    misplacements = []
    concurrent = 0.0
    collisions = 0
    fixture_ids = [g for g in range(m.ngeom) if m.geom(g).name.startswith(FIXTURE)]
    fixture_mask = np.zeros(m.ngeom, dtype=bool)
    fixture_mask[fixture_ids] = True
    fixture_contact = None
    clearance = clearance or PartClearance(m)
    remaining = step_budget(timeout, m.opt.timestep)
    reader = reader or Reader()
    item_reader = Reader(ITEM_MARKERS, item_codes(catalog))
    package_reader = Reader(ITEM_MARKERS, item_codes(catalog), min_area=.009)
    cart_reader = CartQRReader()
    mujoco.mj_forward(m, d)
    cart = CartTransfer(m, d, carriers[0], on_log)
    cart_geoms = roots == cart.body.id
    supports = {g for g in range(m.ngeom) if m.geom(g).name.startswith("cart_cradle_")} | {deck}
    packages = set(cartons)

    def audit():
        loaded = Counter(r["scanned_sku"] for r in receipts)
        loaded.update(u["sku"] for u in staged)
        # A stack transmits its weight through the bottom package. Count it only once.
        load = weighing_deck(m, d, supports, packages)
        placed = {g for g, _, _ in placements.values()}
        unlisted = weighing_deck(m, d, supports | placed, packages - placed)
        expected_kg = payload_kg(loaded, catalog)
        expected = expected_kg * abs(m.opt.gravity[2])
        offset = d.geom_xpos[deck, :2] - dock
        stable = all(seated(m, d, g, s, target + offset) for g, s, target in placements.values())
        stable = stable and all(inside_tray(d, trays[g]) and roll_supported(m, d, trays[g])
                                for g, _, _ in placements.values() if g in trays)
        fits = packed_load_fits(m, d, deck, ((plan[i].layer, g) for i, (g, _, _) in placements.items()),
                                (0.48, 0.38))
        actual_kg = supported_kg(load, m.opt.gravity[2])
        accepted = (stable and fits and unlisted <= 0.12 and abs(load - expected) <= 0.10 * expected
                    and actual_kg is not None and not above_load_limit(actual_kg, max_load_kg))
        return requested - loaded, load, actual_kg, expected_kg, accepted

    min_distance = float(np.linalg.norm(carriers[0].base.xpos[:2] - carriers[1].base.xpos[:2]))

    def result(reason, failed_robot=None):
        for c in carriers:
            d.ctrl[c.wheels[0]] = d.ctrl[c.wheels[1]] = 0
        verified = {r["unit"]: r for r in receipts}
        verified.update({c.receipt["unit"]: c.receipt for c in carriers if c.receipt})
        report = {
            "result": reason,
            "t_s": round(d.time, 2),
            "robot_contacts": collisions,
            "realignments": {c.name: c.realignments for c in carriers},
            "detours": {c.name: c.detours for c in carriers if c.detours},
            "transits": {c.name: c.transits for c in carriers if c.transits},
            "placement_adjustments": [a for c in carriers for a in c.placement_adjustments],
            "min_center_distance_m": round(min_distance, 3),
            "both_moving_s": round(concurrent, 2),
            "waiting_s": {c.name: round(c.wait_s, 2) for c in carriers},
            "verified_packages": len(staged) + len(verified),
            "planned_load_kg": planned_kg,
            "max_load_kg": max_load_kg,
            "dispatch_policy": dispatch_policy,
            "packing_version": version,
            "batteries": {c.name: c.battery.report() for c in carriers},
            "misplacements": misplacements,
            "states": {
                c.name: "cart_" + cart.phase if c is cart.robot and cart.phase and c.phase == "parked" else c.phase
                for c in carriers
            },
            "cart": cart.report(),
            "destination": destination,
        }
        if fixture_contact:
            report["fixture_contact"] = fixture_contact
        if control_pc is not None:
            control_pc.finish(reason)
            report["control_pc"] = control_pc.report()
        if reason != "simulation_error":
            report["motion"] = {c.name: c.motion() for c in carriers}
        if clearance.report:
            report["part_clearance"] = clearance.report
        if failed_robot:
            report["failed_robot"] = failed_robot.name
            if reason == "jaw_contact_missing":
                report["jaw_contact_n"] = list(failed_robot.jaw_forces)
                report["tool_offset_m"] = (failed_robot.face.xpos - failed_robot.top.xpos).tolist()
            if reason == "load_not_seated":
                g = failed_robot.g
                speed = d.joint(m.body(m.geom_bodyid[g]).jntadr[0]).qvel
                report["load_error"] = {
                    "unit": m.geom(g).name,
                    "offset_m": round(float(np.linalg.norm(d.geom_xpos[g, :2] - failed_robot.target)), 4),
                    "support_n": round(normal_force(m, d, g, failed_robot.support), 3),
                    "angular_speed_rad_s": round(float(np.linalg.norm(speed[3:])), 3),
                }
            if reason in ("cart_qr_unreadable", "cart_destination_mismatch", "cart_brake_unsecured") and failed_robot.unit:
                report["refused_load"] = {"unit": failed_robot.unit["id"], "expected": failed_robot.cart_id,
                                          "scanned": failed_robot.scanned_cart,
                                          "grip_engaged": failed_robot.holding()}
        return report, list(verified.values())

    def contact_failure():
        nonlocal collisions, fixture_contact
        pairs = d.contact.geom
        if control_pc is not None and control_pc.contact(pairs):
            return "forklift_contact"
        collisions += int(np.count_nonzero(owners[pairs[:, 0]] * owners[pairs[:, 1]] == 2))
        if collisions:
            return "robot_contact"
        if fixture_ids:
            hit = np.flatnonzero(fixture_mask[pairs])
            if hit.size:
                row, col = divmod(int(hit[0]), 2)
                obstacle = pairs[row, col]
                body = m.geom_bodyid[pairs[row, 1 - col]]
                fixture_contact = {"object": m.geom(obstacle).name.removeprefix(FIXTURE),
                                   "body": m.body(body).name, "root": m.body(m.body_rootid[body]).name,
                                   "initial": d.time == 0}
                return "fixture_contact"
        return None

    def brake():
        nonlocal min_distance
        if control_pc is not None:
            control_pc.stop()
        for c in carriers:
            d.ctrl[c.wheels[0]] = d.ctrl[c.wheels[1]] = 0
        steady = 0
        for _ in range(min(remaining, step_budget(1.5, m.opt.timestep))):
            if failure := contact_failure():
                return result(failure)
            mujoco.mj_step(m, d)
            mujoco.mj_forward(m, d)
            min_distance = min(
                min_distance, float(np.linalg.norm(carriers[0].base.xpos[:2] - carriers[1].base.xpos[:2]))
            )
            steady = (
                steady + 1
                if all(np.linalg.norm(c.vel[:2]) < 0.015 and abs(c.gyro[2]) < 0.05 for c in carriers)
                else 0
            )
            if steady * m.opt.timestep >= 0.20:
                break
        report, partial = result(contact_failure() or "separation_stop")
        report["stopped"] = steady * m.opt.timestep >= 0.20
        return report, partial

    if clearance.report:
        clearance.sample(m, d)
    if (fixture_ids or control_pc is not None) and (failure := contact_failure()):
        return result(failure)
    if not cart.secured() or d.eq_active[cart.hitch]:
        return result("cart_brake_unsecured")
    if not cart.locked():
        return result("cart_door_unlocked")
    with ExitStack() as resources:
        camera = None

        def scan(robot, *, item=False, cart=False, wide=False):
            nonlocal camera
            # Charging or aborting before a scan needs no OpenGL context.
            if camera is None:
                camera = resources.enter_context(mujoco.Renderer(m, height=240, width=320))
            suffix, detector, callback = ("_reader", reader, on_scan)
            if item:
                suffix, detector, callback = ("_item_reader", item_reader, on_item_scan)
                if wide:
                    suffix, detector = "_package_reader", package_reader
            elif cart:
                suffix, detector, callback = ("_cart_reader", cart_reader, on_cart_scan)
            camera.update_scene(d, camera=robot + suffix)
            frame = camera.render()
            code = detector.read(frame)
            if callback:
                callback(robot, frame, code)
            return code

        while True:
            if control_pc is not None and not control_pc.poll(viewer):
                return result("cancelled")
            for c in carriers:
                if c.phase == "parked" and c.unit:
                    if c.receipt:
                        receipts.append(c.receipt)
                        placements[c.index] = (c.g, c.support, c.target)
                    c.unit, c.receipt = None, None
                if c.battery.percent == 0 and not c.docked():
                    return result("battery_depleted", c)
                if (c.phase == "parked" and c.battery.percent <= LOW_PERCENT
                        and not (c is cart.robot and cart.phase)):
                    c.power_phase("charging" if c.docked() else "to_charger")
            occupied = set(placements) | {c.index for c in carriers if c.unit and not c.rejected_sku}
            if (pending and not cart.phase and cart.station in ("empty_bay", "holding")
                    and cart.robot.phase == "parked"):
                cart.start("P-01", len(staged))
            if not cart.phase and cart.station == "P-01":
                working = any(c.unit for c in carriers)
                if pending and not working and cart.locked():
                    cart.operate_doors(True, len(placements))
                elif (pending or working) and not cart.opened():
                    return result("cart_door_interlock")
                elif not pending and not working and cart.opened():
                    cart.operate_doors(False, len(placements))
            for c in carriers:
                if cart.phase or cart.station != "P-01" or c.phase != "parked" or not pending:
                    continue
                if pick_robot is not None and c.name != pick_robot:
                    continue
                candidates = pending
                if control_pc is not None:
                    candidates = control_pc.pick_for(c.name, candidates)
                    if not candidates:
                        continue
                if dispatch_policy == "nearest":
                    candidates = sorted(candidates, key=lambda u: pickup_distance(c.home, u["sector"]))
                index, unit = next_pick(plan, placements, occupied, candidates, c.rejected_sku,
                                        prefer_pending_order=dispatch_policy == "nearest")
                if index is None:
                    continue
                pending.remove(unit)
                occupied.add(index)
                slot = plan[index]
                if control_pc is not None:
                    control_pc.record(c.name, "pick", unit=unit["id"], sector=unit["sector"], sku=unit["sku"])
                c.start(unit, index, slot, placements[slot.below][0] if slot.below is not None else None)
            all_parked = all(c.phase == "parked" for c in carriers)
            if pending and not cart.phase and cart.station == "P-01" and all_parked:
                raise ValueError("팔레트에서 주문을 적재할 자리를 찾지 못했습니다.")
            can_finish = all_parked or (cart.station == "P-01" and cart.robot.phase == "parked")
            if not pending and not cart.phase and not any(c.unit for c in carriers) and can_finish:
                if not cart.secured():
                    return result("cart_brake_unsecured")
                if not cart.locked():
                    return result("cart_door_unlocked")
                missing, _, _, _, stable = audit()
                if stable and cart.station == "P-01" and (missing or placements):
                    cart.start("holding" if missing else "outbound", len(placements))
                elif all_parked and (control_pc is None or control_pc.done):
                    break
            wall = time.monotonic()
            distance = float(np.linalg.norm(carriers[0].base.xpos[:2] - carriers[1].base.xpos[:2]))
            min_distance = min(min_distance, distance)
            if distance < 1.20:
                return brake()
            if remaining <= 0 or (viewer and not viewer.is_running()):
                return result("timeout" if remaining <= 0 else "cancelled")
            steps = min(5, remaining)
            dt = steps * m.opt.timestep
            if control_pc is not None and (failure := control_pc.command(traffic, dt)):
                return result(failure)
            doors_moving = cart.phase in ("open_doors", "close_doors", "lock_doors")
            if doors_moving:
                error = cart.move_doors(dt)
                if error:
                    return result(error)
            for c in carriers:
                towing_job = c is cart.robot and cart.phase and not doors_moving
                if c.phase in ("dock_pallet", "lower") and (not cart.secured() or d.eq_active[cart.hitch]):
                    return result("cart_brake_unsecured", c)
                error = cart.command(dt) if towing_job else c.command(dt, scan)
                if error in ("item_mismatch", "item_unreadable"):
                    blocked_slots.add((c.tag, c.unit["slot"]))
                    misplacements.append(
                        {
                            "robot": c.name,
                            "sector": c.tag,
                            "slot": c.unit["slot"],
                            "expected_sku": c.unit["sku"],
                            "scanned_sku": c.scanned_sku,
                            "detected_at": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                            "t_s": round(d.time, 2),
                        }
                    )
                    c.rejected_sku = c.unit["sku"]
                    replacement = next((u for u in backups if u["sku"] == c.rejected_sku), None)
                    if replacement:
                        backups.remove(replacement)
                        pending.append(replacement)
                    c.change("retract_empty")
                elif error:
                    return result(error, c)
            for i, c in enumerate(carriers, 1):
                if c.unit:
                    owners[cargo_geoms[c.g]] = i if c.holding() else 0
            if cart.phase:
                owners[cart_geoms] = int(d.eq_active[cart.hitch])
                for g, _, _ in placements.values():
                    owners[cargo_geoms[g]] = int(d.eq_active[cart.hitch])
            for _ in range(steps):
                mujoco.mj_step(m, d)
                if failure := contact_failure():
                    return result(failure)
            mujoco.mj_forward(m, d)
            if clearance.report:
                clearance.sample(m, d)
            if (fixture_ids or control_pc is not None) and (failure := contact_failure()):
                return result(failure)
            if trays:
                active = {c.g for c in carriers if c.unit and (c.holding() or c.receipt or c.phase == "release")}
                active.update(g for g, _, _ in placements.values())
                if any(not inside_tray(d, trays[g]) for g in active & trays.keys()):
                    return result("roll_left_tray")
            for c in carriers:
                if c.phase == "charging" and c.docked():
                    c.battery.charge(dt)
                else:
                    c.battery.discharge(dt, math.hypot(*c.vel[:2]), c.gyro[2], c.lift_velocity[0],
                                        c is cart.robot and d.eq_active[cart.hitch])
            if cart.phase and cart.origin != cart.destination and placements:
                offset = d.geom_xpos[deck, :2] - dock
                for g, support, target in placements.values():
                    force = normal_force(m, d, g, support)
                    unsupported_s[g] = unsupported_s.get(g, 0.0) + dt if force <= 0.12 else 0.0
                    displacement = np.linalg.norm(d.geom_xpos[g, :2] - target - offset)
                    if displacement > 0.032 or not level_load(m, d, g) or unsupported_s[g] > 0.08:
                        report, verified = result("cart_load_shifted")
                        report["load_error"] = {
                            "unit": m.geom(g).name,
                            "offset_m": round(float(displacement), 4),
                            "support_n": round(float(force), 3),
                        }
                        return report, verified
            remaining -= steps
            try:
                check_state(d)
            except FloatingPointError:
                return result("simulation_error")
            if all(np.linalg.norm(c.vel[:2]) > 0.05 for c in carriers):
                concurrent += dt
            if on_frame:
                on_frame(d, carriers)
            if viewer:
                legend = ""
                if control_pc is not None:
                    control_pc.refresh(viewer)
                if show_reach:
                    with viewer.lock():
                        viewer.user_scn.ngeom = 0
                        legend = draw_reach(viewer.user_scn, m, d, show_reach)
                viewer.set_texts(
                    (
                        mujoco.mjtFont.mjFONT_SHADOW,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        "\n".join(
                            f"{c.name}   {c.battery.percent:.0f}%   "
                            f"{'cart_' + cart.phase if c is cart.robot and cart.phase and c.phase == 'parked' else c.phase}   {c.tag or '-'}"
                            + (
                                f"   L{c.level}   shelf {c.surface:.2f} m   tool {c.face.xpos[2]:.2f} m"
                                f"   order {c.unit['sku']}   read {c.scanned_sku or '-'}"
                                f"   cart {c.destination}   QR {c.scanned_cart or '-'}"
                                if c.unit
                                else ""
                            )
                            for c in carriers
                        )
                        + f"\nPlanned load {planned_kg:g} kg"
                        + (f" / {max_load_kg:g} kg" if max_load_kg is not None else "")
                        + ("\n" + control_pc.panel() if control_pc is not None else "")
                        + (f"\nDashed tool travel (joint limits only)\n{legend}" if legend else "")
                        + (
                            "\nBlocked: " + ", ".join(f"{s} / slot {n}" for s, n in sorted(blocked_slots))
                            if blocked_slots
                            else ""
                        ),
                        "",
                    )
                )
                viewer.sync()
                time.sleep(max(0, dt - (time.monotonic() - wall)))
    missing, load, actual_kg, expected_kg, stable = audit()
    status = "passed"
    if missing:
        status = "partial" if placements else "needs_review"
    report, _ = result(status if stable else "unstable_load")
    shift = d.geom_xpos[deck, :2] - dock
    report["placement_offsets_mm"] = {
        str(i + 1): round(float(np.linalg.norm(d.geom_xpos[g, :2] - target - shift)) * 1000, 4)
        for i, (g, _, target) in placements.items()
    }
    report.update(
        packed_poses={
            str(index + 1): [*(d.geom_xpos[g, :2] - d.geom_xpos[deck, :2]).tolist(),
                             math.atan2(d.xmat[m.geom_bodyid[g], 3], d.xmat[m.geom_bodyid[g], 0])]
            for index, (g, _, _) in placements.items()
        },
        roll_poses={str(index + 1): roll_pose(d, trays[g]) for index, (g, _, _) in placements.items() if g in trays},
        cylinder_quats={str(index + 1): d.xquat[m.geom_bodyid[g]].tolist()
                        for index, (g, _, _) in placements.items() if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER},
        jaw_contacts_n={str(r["unit"]): r["jaw_contact_n"] for r in receipts if "jaw_contact_n" in r},
        pallet_load_kg=actual_kg,
        load_limit_exceeded=above_load_limit(actual_kg, max_load_kg),
        expected_load_kg=expected_kg,
        pallet_load_n=round(float(load), 3),
        expected_load_n=round(float(expected_kg * abs(m.opt.gravity[2])), 3),
        outstanding=dict(missing),
    )
    return report, sorted(receipts, key=lambda r: r["pallet_slot"])
