"""Mechanical fixtures for a loose cylinder and a separately simulated roll in a carrier tray."""

import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from fleet_cargo import PRODUCTS, ROLL_BAY_LENGTH

BOX = mujoco.mjtGeom.mjGEOM_BOX
ROLL_Y = .048


def add_roll(body, name, item, *, radius, length, mass):
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[radius, length / 2],
                  quat=[2**-.5, 0, 2**-.5, 0], mass=mass, rgba=item.color,
                  friction=[1.3, .003, .0002])


def add_chocks(parent, x, y, surface, *, along_y, prefix="", tray=False):
    # Two rails and end stops leave the cylinder in contact with the load-bearing deck.
    side = .037 if along_y else .030
    end = ROLL_BAY_LENGTH / 2 - .003 if along_y else .088
    rails = [(a, b, .014, .003) for a in (-.064, .064) for b in (-side, side)]
    for i, (along, across, length, width) in enumerate([*rails, (-end, 0, .003, side), (end, 0, .003, side)]):
        dx, dy = (across, along) if along_y else (along, across)
        sx, sy = (width, length) if along_y else (length, width)
        # A carried tray tilts during docking. Its end walls extend above the axle.
        half_height = .026 if tray and i >= len(rails) else .007
        parent.add_geom(name=prefix + str(i) if prefix else "", type=BOX,
                        pos=[x + dx, y + dy, surface + half_height], size=[sx, sy, half_height],
                        rgba=[.28, .39, .37, 1], mass=0)


def add_tray(parent, body, name, xy, surface, yaw, parked, saved_pose):
    body.add_geom(name=name + "_tab", type=BOX, pos=[0, -.009, .068], size=[.036, .026, .010],
                  mass=0, rgba=[.34, .72, .65, 1])
    body.add_geom(type=BOX, pos=[0, -.028, .034], size=[.016, .007, .030],
                  mass=0, rgba=[.34, .72, .65, 1])
    add_chocks(body, 0, ROLL_Y, .006, along_y=False, tray=True)
    local, relative = (saved_pose[:3], saved_pose[3:]) if saved_pose else ([0, ROLL_Y, .030], [1, 0, 0, 0])
    c, s = math.cos(yaw), math.sin(yaw)
    pose = [xy[0]+c*local[0]-s*local[1], xy[1]+s*local[0]+c*local[1], surface+.006+local[2]]
    quat = np.empty(4)
    mujoco.mju_mulQuat(quat, np.array([math.cos(yaw/2), 0, 0, math.sin(yaw/2)]), np.asarray(relative, dtype=float))
    roll = parent.add_body(name=name + "_contents", pos=pose, quat=quat)
    if not parked:
        roll.add_freejoint()
    add_roll(roll, name + "_roll", PRODUCTS["BARE_ROLL"], radius=.024, length=.16, mass=.11)
    return roll


def roll_pose(data, name):
    tray, roll = data.body(name), data.body(name + "_contents")
    inverse, relative = np.empty(4), np.empty(4)
    mujoco.mju_negQuat(inverse, tray.xquat)
    mujoco.mju_mulQuat(relative, inverse, roll.xquat)
    local = tray.xmat.reshape(3, 3).T @ (roll.xpos - tray.xpos)
    return [*local.tolist(), *relative.tolist()]


def inside_tray(data, name):
    tray, roll = data.body(name), data.body(name + "_contents")
    rotation = tray.xmat.reshape(3, 3).T
    x, y, z = rotation @ (roll.xpos - tray.xpos)
    axis = rotation @ roll.xmat.reshape(3, 3)[:, 0]
    return abs(x) <= .014 and abs(y - ROLL_Y) <= .014 and .018 <= z <= .043 and abs(axis[0]) >= .97


def roll_supported(model, data, name):
    roll, tray = model.geom(name + "_roll").id, model.body(name).id
    wrench = np.empty(6)
    for i, contact in enumerate(data.contact):
        if roll not in (contact.geom1, contact.geom2) or contact.efc_address < 0:
            continue
        other = contact.geom2 if contact.geom1 == roll else contact.geom1
        if model.geom_bodyid[other] == tray:
            mujoco.mj_contactForce(model, data, i, wrench)
            if wrench[0] > .08:
                return True
    return False


def add_jaws(boom, actuators):
    mount = ET.SubElement(boom, "body", name="jaw_mount", pos=".045 .33 .01")
    ET.SubElement(mount, "inertial", pos="0 0 0", mass=".025", diaginertia=".00003 .00003 .00003")
    ET.SubElement(mount, "joint", name="jaw_drop", type="slide", axis="0 0 -1", range="0 .072", damping="4")
    ET.SubElement(actuators, "position", name="jaw_drop", joint="jaw_drop", kp="1800", kv="25",
                  ctrlrange="0 .072", forcerange="-24 24")
    for side, sign in (("left", 1), ("right", -1)):
        name = "jaw_" + side
        jaw = ET.SubElement(mount, "body", name=name, pos=f"0 {sign*.083} .042")
        ET.SubElement(jaw, "joint", name=name, type="slide", axis=f"0 {-sign} 0",
                      range="0 .065", damping="2", armature=".001")
        # Two separated contact patches on each finger resist yaw while the base turns.
        for end, suffix in ((-.037, "_rear"), (.037, "")):
            ET.SubElement(jaw, "geom", name=name + "_pad" + suffix, type="box", pos=f"{end} 0 0",
                          size=".012 .006 .013", condim="6", friction="2 .01 .003", solref=".006 1",
                          mass=".009", rgba=".24 .25 .26 1")
            ET.SubElement(jaw, "geom", name=name + "_lip" + suffix, type="box", pos=f"{end} {-sign*.013} -.020",
                          size=".010 .013 .003", friction="2 .005 .0002", solref=".006 1",
                          mass=".002", rgba=".30 .32 .33 1")
        for end in (-.087,.087):
            ET.SubElement(jaw, "geom", type="box", pos=f"{end} {-sign*.012} 0",
                          size=".003 .012 .009", mass=".002", rgba=".30 .32 .33 1")
        ET.SubElement(actuators, "position", name=name, joint=name, kp="550", kv="5",
                      ctrlrange="0 .065", forcerange="-6 6")
