"""P-01 직선 이송로의 3면 롤테이너, 양개식 앞문과 R1 견인 작업."""

import math

import mujoco
import numpy as np

DOCK = (7.45, 0.73)
# Leave room for the 1 m deck and protruding tow eye at every hand-off.
STATIONS = {"empty_bay": 8.70, "P-01": DOCK[0], "holding": 9.975, "outbound": 11.25}
CART_EYE_X = 0.66
ROBOT_PIN_X = -0.35
PIN_HEIGHT = 0.165
DOOR_OPEN = math.radians(265)
CAGE_TOP = 1.65
DOORS = ("left", "right")
CART_OFFSETS = {"A": 0.0, "B": 6.0}


def mesh_panel(body, name, start, end, frame):
    """Use a thin contact panel behind the wire grid so a carton cannot pass between wires."""
    a, b = np.array(start), np.array(end)
    low = 0.20
    height = CAGE_TOP - low
    span = abs(b - a)
    body.add_geom(
        name=name,
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[*((a + b) / 2), low + height / 2],
        size=[*np.maximum(span / 2, 0.008), height / 2],
        mass=0.55,
        rgba=[0, 0, 0, 0],
    )

    def wire(p, z, q, h, radius, color):
        body.add_geom(
            type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            fromto=[*p, z, *q, h],
            size=[radius],
            rgba=color,
            mass=0,
            contype=0,
            conaffinity=0,
        )

    zinc = [0.65, 0.73, 0.74, 1]
    for p in (a, b):
        wire(p, low, p, CAGE_TOP, 0.014, frame)
    for z in (low, CAGE_TOP):
        wire(a, z, b, z, 0.014, frame)
    for z in np.linspace(low, CAGE_TOP, 11)[1:-1]:
        wire(a, z, b, z, 0.004, zinc)
    for fraction in np.linspace(0, 1, round(np.linalg.norm(b - a) / 0.12) + 1)[1:-1]:
        p = a + fraction * (b - a)
        wire(p, low, p, CAGE_TOP, 0.004, zinc)


def add_cart(spec, station, destination, *, parked=False):
    prefix = "parked_" if parked else ""
    offset = CART_OFFSETS[destination]
    cart = spec.worldbody.add_body(name=prefix + "roll_cage", pos=[STATIONS[station] + offset, DOCK[1], 0])
    if not parked:
        cart.add_joint(name="cart_slide", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], damping=0.7)
    box, tube = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CAPSULE
    teal, steel = [0.11, 0.48, 0.47, 1], [0.68, 0.73, 0.74, 1]
    cart.add_geom(name=prefix + "pallet_deck", type=box, pos=[0, 0, 0.1575], size=[0.5, 0.4, 0.0225], mass=4, rgba=teal)
    mesh_panel(cart, prefix + "cage_back", (-0.49, 0.39), (0.49, 0.39), teal)
    cart.add_geom(name="cart_qr_" + destination, type=mujoco.mjtGeom.mjGEOM_MESH, meshname="cart_qr_face",
                  material="qr_" + destination, pos=[-.12, 0.365, 1.25], mass=0, contype=0, conaffinity=0)
    for side, sign in zip(DOORS, (-1, 1)):
        mesh_panel(cart, prefix + "cage_" + side, (sign * 0.49, -0.39), (sign * 0.49, 0.39), teal)
        door = cart.add_body(name=prefix + "front_" + side, pos=[sign * 0.512, -0.412, 0])
        joint = "door_" + side
        mesh_panel(door, prefix + joint + "_panel", (0.0, 0.0), (-sign * 0.503, 0.0), [0.90, 0.58, 0.15, 1])
        if parked:
            continue
        door.add_joint(
            name=joint,
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[0, 0, sign],
            range=[0, DOOR_OPEN],
            damping=0.25,
            armature=0.008,
        )
        latch = spec.add_equality(
            name=joint + "_latch", type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT, name1=joint
        )
        latch.data[:5] = [0, 0, 0, 0, 0]
        motor = spec.add_actuator(
            name=joint + "_motor",
            target=joint,
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
            ctrlrange=[0, DOOR_OPEN],
            forcerange=[-5, 5],
        )
        motor.set_to_position(kp=18, kv=2.1)
    cart.add_geom(
        type=tube, fromto=[0.49, 0, PIN_HEIGHT, CART_EYE_X, 0, PIN_HEIGHT], size=[0.016], mass=0.12, rgba=steel
    )
    if not parked:
        cart.add_site(name="cart_eye", pos=[CART_EYE_X, 0, PIN_HEIGHT], size=[0.012])
        cart.add_site(name="cart_brake_pin", pos=[0, 0, 0.14], size=[0.004])
    for i, (x, y) in enumerate(((-0.39, -0.31), (-0.39, 0.31), (0.39, -0.31), (0.39, 0.31))):
        wheel = cart.add_body(name=f"{prefix}cart_wheel_{i}", pos=[x, y, 0.065])
        joint = f"cart_axle_{i}"
        wheel.add_geom(
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            fromto=[0, -0.024, 0, 0, 0.024, 0],
            size=[0.065],
            rgba=[0.12, 0.16, 0.17, 1],
            mass=0.2,
        )
        # Straight trolley lane with an ideal rolling constraint, driven only by the coupled robot.
        if parked:
            continue
        wheel.add_joint(name=joint, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
        rolling = spec.add_equality(
            type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT, name1=joint, name2="cart_slide"
        )
        rolling.data[:5] = [0, 1 / 0.065, 0, 0, 0]
    if parked:
        return
    for name, x in STATIONS.items():
        anchor = "cart_station_" + name
        spec.worldbody.add_site(name=anchor, pos=[x + offset, DOCK[1], 0.14], size=[0.004])
        spec.add_equality(
            name="cart_brake_" + name,
            type=mujoco.mjtEq.mjEQ_CONNECT,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            name1=anchor,
            name2="cart_brake_pin",
            active=(name == station),
        )
    spec.add_equality(
        name="cart_hitch",
        type=mujoco.mjtEq.mjEQ_CONNECT,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        name1="R1_tow_pin",
        name2="cart_eye",
        active=False,
    )


class CartTransfer:
    """All motion comes from the robot wheel actuators. The brake fixes a parked platform to its station."""

    def __init__(self, model, data, robot, log):
        self.data, self.robot, self.log = data, robot, log
        self.body = data.body("roll_cage")
        self.doors = [data.joint("door_" + side) for side in DOORS]
        self.latches = [model.equality(f"door_{side}_latch").id for side in DOORS]
        self.motors = [model.actuator(f"door_{side}_motor").id for side in DOORS]
        self.slide = data.joint("cart_slide")
        self.eye = data.site("cart_eye")
        self.pin = data.site("R1_tow_pin")
        self.hitch = model.equality("cart_hitch").id
        self.brakes = {name: model.equality("cart_brake_" + name).id for name in STATIONS}
        self.stations = {name: float(data.site("cart_station_" + name).xpos[0]) for name in STATIONS}
        parked = [name for name, brake in self.brakes.items() if data.eq_active[brake]]
        self.station = parked[0] if len(parked) == 1 else "unsecured"
        self.phase = None
        self.moves = []

    def change(self, phase):
        self.phase = phase
        self.started_at = self.data.time
        self.log(
            {
                "t_s": round(self.data.time, 2),
                "robot": self.robot.name,
                "phase": "cart_" + phase,
                "sku": None,
                "unit": None,
                "from": self.origin,
                "to": self.destination,
                "cart_x_m": round(float(self.body.xpos[0]), 3),
                "packages": self.count,
            }
        )

    def start(self, destination, count):
        self.origin, self.destination, self.count = self.station, destination, count
        self.approach_x = self.stations[self.origin] + CART_EYE_X - ROBOT_PIN_X + 0.50
        self.change("approach_bay")

    def doors_at(self, target):
        return all(abs(j.qpos[0] - target) < 0.014 and abs(j.qvel[0]) < 0.045 for j in self.doors)

    def locked(self):
        return bool(self.data.eq_active[self.latches].all() and self.doors_at(0))

    def opened(self):
        return bool(not self.data.eq_active[self.latches].any() and self.doors_at(DOOR_OPEN))

    def operate_doors(self, opening, count):
        self.origin = self.destination = self.station
        self.count = count
        self.gate_started = self.data.time
        self.change("open_doors" if opening else "close_doors")

    def move_doors(self, dt):
        if self.station != "P-01" or not self.secured() or self.data.eq_active[self.hitch]:
            return "cart_door_interlock"
        if self.data.time - self.gate_started > 8:
            return "cart_door_obstructed"
        if self.phase == "lock_doors":
            if self.locked():
                self.change("doors_locked")
                self.phase = None
            return None
        self.data.eq_active[self.latches] = 0
        target = DOOR_OPEN if self.phase == "open_doors" else 0
        current = self.data.ctrl[self.motors]
        self.data.ctrl[self.motors] = current + np.clip(target - current, -dt * 1.2, dt * 1.2)
        if self.doors_at(target):
            if target == 0:
                self.data.eq_active[self.latches] = 1
                self.change("lock_doors")
            else:
                self.change("doors_open")
                self.phase = None
        return None

    def command(self, dt):
        if self.phase in ("open_doors", "close_doors", "lock_doors"):
            return self.move_doors(dt)
        if not self.locked():
            return "cart_door_unlocked"
        c = self.robot
        drive = turn = 0.0
        origin_x, target_x = self.stations[self.origin], self.stations[self.destination]
        stand_off = CART_EYE_X - ROBOT_PIN_X
        y = DOCK[1]
        if self.phase == "approach_bay":
            if self.data.time - self.started_at > 30:
                return "cart_approach_failed"
            drive, turn, ready = c.navigate((self.approach_x, c.home[1]), 0)
            following = "align_lane"
        elif self.phase == "align_lane":
            drive, turn, ready = c.navigate((self.approach_x, y), math.pi / 2)
            following = "couple"
        elif self.phase == "couple":
            drive, turn, ready = c.navigate((origin_x + stand_off, y), 0, tolerance=0.050)
            ready = ready and np.linalg.norm(self.eye.xpos - self.pin.xpos) < 0.042
            if ready:
                self.data.eq_active[self.hitch] = 1
                self.latch_time = 0.0
            following = "latch"
        elif self.phase == "latch":
            if not self.data.eq_active[self.hitch]:
                return "cart_lost_hitch"
            self.latch_time += dt
            ready = (
                self.latch_time >= 0.35
                and np.linalg.norm(self.pin.xpos - self.eye.xpos) < 0.014
                and np.linalg.norm(c.vel[:2]) < 0.02
            )
            if ready:
                self.pickup_x = float(self.body.xpos[0])
                self.data.eq_active[self.brakes[self.origin]] = 0
                self.station = "in_transit"
            following = "transfer"
        elif self.phase == "transfer":
            if not self.data.eq_active[self.hitch] or np.linalg.norm(self.eye.xpos - self.pin.xpos) > 0.045:
                return "cart_lost_hitch"
            drive, turn, ready = c.navigate((target_x, y), 0, at=self.body.xpos[:2], tolerance=0.008)
            drive = float(np.clip(drive, -0.42, 0.42))
            ready = ready and abs(self.slide.qvel[0]) < 0.014
            if ready:
                self.data.eq_active[self.brakes[self.destination]] = 1
            following = "unhitch"
        elif self.phase == "unhitch":
            ready = (
                abs(self.body.xpos[0] - target_x) < 0.006
                and abs(self.slide.qvel[0]) < 0.01
                and self.data.eq_active[self.brakes[self.destination]]
            )
            if ready:
                self.data.eq_active[self.hitch] = 0
                self.station = self.destination
                self.moves.append(
                    {
                        "from": self.origin,
                        "to": self.destination,
                        "robot": c.name,
                        "packages": self.count,
                        "doors_locked": self.locked(),
                        "distance_m": round(float(abs(self.body.xpos[0] - self.pickup_x)), 3),
                        "t_s": round(self.data.time, 2),
                    }
                )
            following = "clear_handle"
        elif self.phase == "clear_handle":
            drive, turn, ready = c.navigate((target_x + stand_off + 0.50, y), 0)
            following = "return_lane"
        elif self.phase == "return_lane":
            drive, turn, ready = c.navigate((target_x + stand_off + 0.50, c.home[1]), math.pi / 2)
            following = "return_home"
        else:
            drive, turn, ready = c.navigate(c.home, 0, tolerance=0.05)
            following = "parked"
        c.drive(drive, turn, dt)
        if ready:
            self.change(following)
            if following == "parked":
                self.phase = None
        return None

    def report(self):
        return {
            "station": self.station,
            "phase": self.phase or "parked",
            "moves": self.moves,
            "coupled": bool(self.data.eq_active[self.hitch]),
            "braked": self.secured(),
            "doors_locked": self.locked(),
            "door_angles_deg": [round(math.degrees(j.qpos[0]), 1) for j in self.doors],
            "x_m": round(float(self.body.xpos[0]), 3),
        }

    def secured(self):
        return bool(
            self.station in self.brakes
            and bool(self.data.eq_active[self.brakes[self.station]])
            and abs(self.body.xpos[0] - self.stations[self.station]) < 0.012
            and abs(self.slide.qvel[0]) < 0.025
        )
