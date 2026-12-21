"""Straight shuttle lanes, motorised forks and freely supported inbound pallets."""

import math

import mujoco
import numpy as np

LANE_Y = -5.65
HOME = 8.25
SOURCE = 5.35
BAY = .88
REACH = 1.50  # base to centre of pallet
INSERT = HOME - SOURCE - REACH
DELIVER = HOME - BAY - REACH
ZONE = "inbound"
TARE_KG = 18.
TRUCKS = {"F1": 1, "F2": -1}
PAINT = {"F1": (.99, .53, .055), "F2": (.04, .61, .69)}
DARK = (.075, .12, .16)
STEEL = (.38, .46, .53)
TIMBER = (.71, .46, .22)


def box(body, pos, half, color, *, name="", mass=0., solid=False):
    return body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=half, mass=mass,
                         rgba=[*color, 1], contype=int(solid), conaffinity=int(solid))


def slide(spec, body, name, axis, limit, kp, kv, force):
    body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=axis, range=[-.025, limit + .025])
    motor = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                              ctrlrange=[0, limit], forcerange=[-force, force])
    motor.set_to_position(kp=kp, kv=kv)


def add_truck(spec, name, sign, payload):
    world = spec.worldbody
    color = PAINT[name]
    base = world.add_body(name=name, pos=[-sign * HOME, LANE_Y, 0],
                          quat=[1, 0, 0, 0] if sign == 1 else [0, 0, 0, 1])
    slide(spec, base, name + "_drive", [1, 0, 0], DELIVER, 34000, 9000, 4600)
    box(base, (0, 0, .44), (.83, .425, .24), color, mass=510, solid=True)
    box(base, (-.57, 0, .80), (.26, .423, .14), color, solid=True)
    box(base, (-.825, 0, .36), (.035, .44, .105), DARK)
    box(base, (-.04, 0, .8), (.215, .24, .072), DARK)
    box(base, (-.25, 0, .982), (.055, .24, .185), DARK)
    box(base, (.41, 0, .945), (.05, .20, .24), STEEL)
    box(base, (.36, 0, 1.21), (.105, .19, .035), DARK)
    box(base, (-.055, 0, 1.864), (.58, .49, .055), color, solid=True)
    box(base, (-.4, 0, 1.984), (.065, .065, .065), (1., .3, .02))
    for side in (-1, 1):
        for x in (-.57, .48):
            box(base, (x, side * .412, 1.24), (.032, .032, .57), DARK, solid=True)
            wheel = base.add_body(pos=[x, side * .447, .2198])
            wheel.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], damping=.05)
            for radius, width, shade, mass in ((.22, .075, DARK, 9), (.116, .083, STEEL, 0)):
                wheel.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[radius, width, 0],
                               quat=[.70710678, .70710678, 0, 0], rgba=[*shade, 1],
                               mass=mass, contype=int(bool(mass)), conaffinity=int(bool(mass)))
            box(wheel, (0, side * .085, .048), (.019, .005, .055), color)
        box(base, (.796, side * .348, 1.182), (.047, .045, 1.05), DARK, solid=True)
        box(base, (.853, side * .346, 1.17), (.012, .017, .98), STEEL)
    box(base, (.796, 0, 2.19), (.047, .385, .043), DARK, solid=True)
    lift = base.add_body(name=name + "_lift", gravcomp=1.)
    slide(spec, lift, name + "_hoist", [0, 0, 1], .36, 90000, 6500, 5000)
    box(lift, (.898, 0, .32), (.032, .445, .245), STEEL, mass=52, solid=True)
    for i, side in enumerate((-1, 1)):
        box(lift, (REACH, side * .245, .063), (.58, .068, .023), DARK,
            name=f"{name}_tine{i}", mass=7, solid=True)

    # Three runners leave two open channels. Only contact/friction holds the pallet.
    pallet = world.add_body(name=name + "_pallet", pos=[-sign * SOURCE, LANE_Y, 0])
    pallet.add_freejoint()
    for j, y in enumerate((-.451, 0, .451)):
        box(pallet, (0, y, .068), (.54, .048, .068), TIMBER, name=f"{name}_runner{j}", mass=3, solid=True)
    box(pallet, (0, 0, .159), (.55, .5, .023), (.84, .62, .33), name=name + "_deck",
        mass=TARE_KG - 9, solid=True)
    box(pallet, (0, 0, .516), (.485, .446, .334), (.81, .67, .48), name=name + "_load",
        mass=payload, solid=True)
    for x in (-.276, .276):
        box(pallet, (x, 0, .519), (.023, .449, .335), color)
    for side in (-1, 1):
        box(pallet, (0, side * .45, .535), (.165, .004, .11), (.98, .96, .91))
        for i in range(8):
            box(pallet, (-.114 + i * .031, side * .456, .535), (.005 + .002 * (i % 3), .002, .068), DARK)
    for x in (SOURCE, BAY):
        for side in (-1, 1):
            box(world, (-sign * x, LANE_Y + side * .59, .003), (.65, .025, .002), color)
            box(world, (-sign * x + side * .65, LANE_Y, .003), (.025, .59, .002), color)


def add_yard(spec, loads):
    for name, sign in TRUCKS.items():
        add_truck(spec, name, sign, loads[name])
    for side in (-1, 1):
        box(spec.worldbody, (0, LANE_Y + side * .845, .003), (9.6, .025, .002), (.97, .77, .21))
        for i in range(-9, 10):
            box(spec.worldbody, (i, LANE_Y + side * .845, .006), (.105, .026, .001), DARK)
    # Local operator desk on the visitor side of the marked lane.
    desk = spec.worldbody.add_body(name="PC-01", pos=[3.45, -7.72, 0])
    box(desk, (0, 0, .8), (1.12, .43, .045), STEEL, solid=True)
    for side in (-1, 1):
        box(desk, (side * .98, 0, .38), (.055, .36, .38), DARK, solid=True)
    box(desk, (.75, 0, 1.146), (.158, .29, .30), DARK, solid=True)
    for i in range(6):
        box(desk, (.75, -.292, 1.14 + i * .038), (.122, .006, .01), STEEL)
    box(desk, (.66, -.297, .955), (.025, .008, .025), (.1, 1., .5))
    box(desk, (-.24, .17, 1.02), (.105, .085, .2), DARK)
    box(desk, (-.24, .13, 1.43), (.716, .055, .409), DARK, solid=True)
    box(desk, (-.24, .073, 1.43), (.675, .006, .367), (.035, .19, .23))
    box(desk, (-.24, -.215, .864), (.425, .132, .018), DARK)
    for i in range(12):
        for j in range(4):
            box(desk, (-.612 + i * .067, -.3 + j * .057, .886), (.027, .022, .006), STEEL)
    box(desk, (.332, -.207, .87), (.065, .095, .028), DARK)
    box(desk, (.332, -.17, .899), (.012, .02, .004), STEEL)
    for i, (unit, color) in enumerate(zip(("R1", "R2", "F1", "F2"),
                                         [(.2, .88, 1.), (.99, .84, .2), *PAINT.values()])):
        z = 1.66 - i * .15
        box(desk, (-.78, .06, z), (.052, .009, .046), color)
        box(desk, (.283, .06, z), (.056, .009, .024), STEEL, name="pc_" + unit)


class Forklift:
    """One inward transfer and empty return, with independent pallet checks."""

    def __init__(self, model, data, name):
        self.name, self.d = name, data
        self.sign = TRUCKS[name]
        self.drive = data.actuator(name + "_drive").ctrl
        self.lift = data.actuator(name + "_hoist").ctrl
        self.x = data.joint(name + "_drive")
        self.z = data.joint(name + "_hoist")
        self.pallet = data.body(name + "_pallet")
        self.deck = model.geom(name + "_deck").id
        self.floor = model.geom("floor").id
        self.runners = [model.geom(f"{name}_runner{i}").id for i in range(3)]
        self.tines = [model.geom(f"{name}_tine{i}").id for i in (0, 1)]
        self.is_runner = np.zeros(model.ngeom, dtype=bool)
        self.is_runner[self.runners] = True
        self.is_tine = np.zeros(model.ngeom, dtype=bool)
        self.is_tine[self.tines] = True
        self.phase = "ready"
        self.since = self.wait = self.high = 0.
        self.unloaded = False

    def offset(self, x):
        return math.dist(self.pallet.xpos[:2], (-self.sign * x, LANE_Y))

    def supported(self):
        pairs = self.d.contact.geom
        # Verify both tines actually touch this pallet's underside.
        return all(np.any(((pairs[:, 0] == self.deck) & (pairs[:, 1] == tine)) |
                          ((pairs[:, 1] == self.deck) & (pairs[:, 0] == tine))) for tine in self.tines)

    def stop(self):
        self.drive[0] = self.x.qpos[0]
        self.lift[0] = self.z.qpos[0]

    def settled(self):
        pairs = self.d.contact.geom
        return bool(self.offset(BAY) < .04 and abs(self.pallet.xpos[2]) < .005
                    and self.pallet.xmat[8] > .999 and np.linalg.norm(self.pallet.cvel) < .02
                    and not self.is_tine[pairs].any()
                    and ((pairs[:, 0] == self.floor) & self.is_runner[pairs[:, 1]]).any())

    def advance(self, traffic, dt):
        elapsed = self.d.time - self.since
        if self.phase == "ready":
            if self.offset(SOURCE) > .025 or abs(self.pallet.xpos[2]) > .01:
                return "pallet_missing"
            self.phase = "insert"
        if self.phase == "done":
            return None if self.settled() else "pallet_shifted"
        if self.phase in ("carry", "lower", "return") and traffic.owner.get(ZONE) != self.name:
            return "inbound_reservation_lost"
        if elapsed > 25 and self.phase != "wait_zone":
            return "forklift_timeout"
        if self.phase in ("wait_zone", "carry"):
            centre = HOME - self.x.qpos[0] - REACH
            if (self.offset(centre) > .045 or self.pallet.xpos[2] < .23
                    or self.pallet.xmat[8] < .995 or not self.supported()):
                return "pallet_shifted"
        if self.phase == "wait_zone":
            if not traffic.claim(self.name, ZONE):
                self.wait += dt
                return None
            self.phase, self.since = "carry", self.d.time
        target, height, speed, after = {
            "insert": (INSERT, 0., .48, "lift"),
            "lift": (INSERT, .36, 0., "wait_zone"),
            "carry": (DELIVER, .36, .78, "lower"),
            "lower": (DELIVER, 0., 0., "return"),
            "return": (0., 0., .85, "done"),
        }[self.phase]
        self.drive[0] += max(-speed * dt, min(speed * dt, target - self.drive[0]))
        self.lift[0] += max(-.18 * dt, min(.18 * dt, height - self.lift[0]))
        self.high = max(self.high, float(self.pallet.xpos[2]))
        if (abs(self.x.qpos[0] - target) > .006 or abs(self.x.qvel[0]) > .01
                or abs(self.z.qpos[0] - height) > .022 or abs(self.z.qvel[0]) > .01):
            return None
        if self.phase == "lift" and (self.high < .23 or not self.supported()):
            return "lift_unconfirmed"
        if self.phase == "lower":
            if not self.settled():
                return "unload_unconfirmed"
            self.unloaded = True
        if self.phase == "return":
            if not self.settled():
                return "pallet_shifted"
            traffic.release(self.name, ZONE)
        self.phase, self.since = after, self.d.time
        return None
