"""Kinematic MuJoCo jig for an empty roll cage, shared with the level dock."""
import math
import time
from contextlib import nullcontext
from queue import SimpleQueue

import mujoco as mj
import numpy as np

from forklifts import DARK, STEEL, box

PITCH = .235
DEPTH = .8
BUNDLE = 5
TEAL = (.07, .47, .48)
AMBER = (.95, .56, .1)
HINGES = {"door_l": -1.5 * math.pi, "door_r": 1.5 * math.pi, "floor": -math.pi / 2,
          "side_r": -math.pi / 2, "side_l": math.pi / 2}


def nested_length(count):
    if type(count) is not int or not 1 <= count <= BUNDLE:
        raise ValueError("빈 롤테이너는 한 묶음에 1~5대입니다.")
    return round(DEPTH + (count - 1) * PITCH, 4)


def scene():
    return mj.MjSpec.from_string("""
    <mujoco>
      <compiler angle="radian"/>
      <option><flag filterparent="disable"/></option>
      <visual>
        <global offwidth="960" offheight="540"/>
        <headlight ambient=".48 .48 .48" diffuse=".68 .68 .68"/>
      </visual>
      <asset><texture type="skybox" builtin="gradient" rgb1=".54 .66 .76" rgb2=".84 .87 .91"
              width="512" height="512"/></asset>
      <worldbody>
        <light pos="0 -2 9" dir="0 .2 -1" diffuse=".8 .8 .8"/>
        <geom type="plane" size="18 18 .1" rgba=".78 .83 .85 1" contype="0" conaffinity="0"/>
      </worldbody>
    </mujoco>""")


def slider(world, name, pos):
    body = world.add_body(name=name, pos=pos)
    body.add_joint(name=name, type=mj.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0])
    return body


def panel(body, name, x, y, color):
    """Contact face and visible mesh in local coordinates from the hinge."""
    half = [max(.006, abs(x) / 2), max(.006, abs(y) / 2), .72]
    face = box(body, (x/2, y/2, .93), half, color, mass=.55, solid=True, name=name)
    face.rgba[3] = 0
    for f in np.linspace(0, 1, 7):
        w = .011 if f in (0., 1.) else .003
        box(body, (x*f, y*f, .93), (w, w, .72), color if w > .01 else STEEL)
    for z in np.linspace(.21, 1.65, 10):
        box(body, (x/2, y/2, z), (*half[:2], .005), color)


def cage(world, name, pos, *, loaded=False):
    """Tapered open underframe. Staggered wall pivots clear the raised deck."""
    frame = slider(world, name, pos)
    for s in (-1, 1):
        frame.add_geom(type=mj.mjtGeom.mjGEOM_CAPSULE, size=[.012, 0, 0],
                       fromto=[s*.27, -.38, .136, s*.47, .38, .136], mass=.06,
                       name=f"{name}_rail{s}", rgba=[*TEAL, 1])
        box(frame, (s*.47, .38, .18), (.018, .018, .052), TEAL)
        for i, y in enumerate((-.31, .31)):
            frame.add_geom(type=mj.mjtGeom.mjGEOM_CYLINDER, size=[.063, .013, 0],
                                   pos=[s*(.37 + .2*y/.76), y, .065],
                                   quat=[.70710678, 0, .70710678, 0],
                                   mass=.2, name=f"{name}_wheel{s}_{i}", rgba=[*DARK, 1])
    back = frame.add_body(pos=[-.48, .39, 0])
    panel(back, name+"_rear", .96, 0, TEAL)

    def hinge(parent, part, offset):
        joint = name+"_"+part
        body = parent.add_body(name=joint, pos=offset)
        body.add_joint(name=joint, type=mj.mjtJoint.mjJNT_HINGE,
                       axis=[1, 0, 0] if part == "floor" else [0, 0, 1])
        return body

    deck = hinge(frame, "floor", [0, .35, .17])
    box(deck, (0, -.37, 0), (.46, .37, .012), TEAL, solid=True, mass=4, name=name+"_deck")
    for s, side, pivot in [(-1, "l", .224), (1, "r", .304)]:
        wall = hinge(frame, "side_"+side, [s*.49, pivot, 0])
        panel(wall, name+"_wall_"+side, 0, -pivot-.39, TEAL)
        door = hinge(wall, "door_"+side, [s*.026, -pivot-.414, 0])
        panel(door, name+"_gate_"+side, -s*.506, 0, AMBER)
    if loaded:
        for s in (-1, 1):
            box(frame, (s*.21, -.04, .34), (.19, .25, .157), (.8, .62, .4), mass=.2,
                name=f"{name}_goods{s}", solid=True)
    return frame


def folded(name):
    return {name+"_"+part: value for part, value in HINGES.items()}


class Motion:
    """Interpolate guided axes and reject any contact before accepting a handoff."""
    def __init__(self, spec, initial, focus, distance):
        self.model = spec.compile()
        self.data = mj.MjData(self.model)
        self.focus, self.distance = focus, distance
        self.trace = []
        self.keys = SimpleQueue()
        self.frames = 0
        for k, v in initial.items():
            self.data.joint(k).qpos[0] = v
        self.check()

    def check(self):
        mj.mj_forward(self.model, self.data)
        if self.data.ncon:
            names = [self.model.geom(int(g)).name for g in self.data.contact[0].geom]
            raise ValueError(f"도크 동작 간섭 {names}")
        if not np.isfinite(self.data.qpos).all() or self.data.warning.number.any():
            raise ValueError("도크 자세 계산 실패")
        self.frames += 1

    def run(self, steps, viewer=False):
        handle = nullcontext()
        if viewer:
            from mujoco import viewer as gui
            handle = gui.launch_passive(self.model, self.data, key_callback=self.keys.put)
        with handle as window:
            if window:
                with window.lock():
                    window.cam.lookat[:] = self.focus
                    window.cam.distance = self.distance
                    window.cam.azimuth, window.cam.elevation = 118, -32
            for action, seconds, goal in steps:
                start = {k: self.data.joint(k).qpos[0] for k in goal}
                n = math.ceil(seconds * 60)
                for i in range(1, n+1):
                    alpha = (1 - math.cos(math.pi * i / n)) / 2
                    for k, v in goal.items():
                        self.data.joint(k).qpos[0] = start[k] + (v - start[k]) * alpha
                    self.data.time += seconds/n
                    self.check()
                    if window and i % 2 == 0:
                        if not window.is_running() or any(self.keys.get() == ord("X") for _ in range(self.keys.qsize())):
                            raise InterruptedError("도크 동작 취소")
                        window.set_texts((mj.mjtFont.mjFONT_SHADOW, mj.mjtGridPos.mjGRID_TOPLEFT,
                                          f"PC-01    {action}    X stop", ""))
                        window.sync()
                        time.sleep(1/30)
                if any(abs(self.data.joint(k).qpos[0] - v) > 1e-6 for k, v in goal.items()):
                    raise ValueError("이송 목표 미도달")
                self.trace.append(action)
        return {"actions": self.trace, "samples": self.frames, "contacts": int(self.data.ncon),
                "duration_s": round(self.data.time, 3)}


def operate(count, *, deploy=False, units=0, braked=True, viewer=False):
    """Last empty rolls out before unfolding. Reverse only after a zero-load check."""
    length = nested_length(count)
    if units != 0 or not braked:
        raise ValueError("제동된 빈 롤테이너만 접거나 펼 수 있습니다.")
    spec = scene()
    initial = {}
    for i in range(count):
        name = f"C{i}"
        cage(spec.worldbody, name, [0, i*PITCH, 0])
        if i or deploy:
            initial.update(folded(name))
    joints = folded("C0")
    target = {"C0": -1.45}
    if not deploy:
        initial.update(target)
    # Sequential pivots avoid both doors sweeping the centre at once.
    actions = [("open gates", 1.6, ["door_l", "door_r"]), ("raise deck", .85, ["floor"]),
               ("fold right", .7, ["side_r"]), ("fold left", .7, ["side_l"])]
    steps = [(label, duration, {"C0_"+k: joints["C0_"+k] for k in keys})
             for label, duration, keys in actions]
    if deploy:
        labels = ["extend left", "extend right", "lower deck", "close and lock"]
        steps = [("separate", 1.5, target)] + [
            (label, duration, dict.fromkeys(goal, 0.))
            for label, (_, duration, goal) in zip(labels, reversed(steps))]
    else:
        steps.append(("nest", 1.5, {"C0": 0.}))
    motion = Motion(spec, initial, (0, -.25, .76), 4.8)
    result = motion.run(steps, viewer)
    return {**result, "count": count, "nested_m": length, "deployed": deploy,
            "deck_locked": bool(deploy and abs(motion.data.joint("C0_floor").qpos[0]) < .001)}
