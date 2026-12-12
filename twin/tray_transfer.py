"""접촉 뒤 가상 스프링으로 상자를 보조해 목적지 선반의 빵 트레이에 내려놓는다."""
import math

import mujoco
import numpy as np

from build_scene import LIFT_TRAVEL, TABLE_TOP, TRACK_Y, WHEEL_R
from simulation import supported_kg


PHASES = ("lift_box", "back_out", "carry", "place", "release")
HOLD_SECONDS = 1.0
TURN_CLEAR_X = -0.12


def place_tray_on_shelf(model, data):
    """시뮬레이션 시작 전에만 사용하는 목적지 배치."""
    pose = data.joint(model.body("obj_tray").jntadr[0]).qpos
    shelf = model.body("shelf")
    shelf_top = shelf.pos[2] + model.geom_pos[shelf.geomadr[0], 2] + model.geom_size[shelf.geomadr[0], 2]
    pose[:3] = [0.394, -0.815, shelf_top + model.geom("tray_floor").size[2] + 0.003]
    angle = math.radians(-83) / 2
    pose[3:] = [math.cos(angle), 0, 0, math.sin(angle)]


def normal_force(model, data, geom_a, geom_b):
    total = 0.0
    wrench = np.empty(6)
    for i, c in enumerate(data.contact):
        if c.efc_address < 0:
            continue
        if ((c.geom1 == geom_a and c.geom2 == geom_b)
                or (c.geom1 == geom_b and c.geom2 == geom_a)):
            mujoco.mj_contactForce(model, data, i, wrench)
            total += wrench[0]
    return float(total)


def furniture_collision_tags(model):
    tags = np.zeros(model.ngeom, dtype=np.uint8)
    tags[model.body_rootid[model.geom_bodyid] == model.body("base").id] = 1
    tags[np.isin(model.geom_bodyid, [model.body("table").id, model.body("shelf").id])] = 2
    return tags


def furniture_contact(model, data, tags):
    contacts = data.contact
    pairs = contacts.geom
    matches = np.flatnonzero(((tags[pairs[:, 0]] | tags[pairs[:, 1]]) == 3) & (contacts.efc_address >= 0))
    if matches.size:
        return [model.body(model.geom_bodyid[g]).name for g in pairs[matches[0]]]
    return None


class TrayTransfer:
    """실제 손끝 접촉을 통과한 자세에서 시작한다. 보조력은 양쪽 물체에 반대로 가한다."""

    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.wrist = data.body("g1_left_wrist_yaw_link")
        self.box = data.body("obj_box")
        self.box_geom = model.body("obj_box").geomadr[0]
        self.floor = model.geom("tray_floor").id
        self.shelf = model.body("shelf").geomadr[0]
        rim_x, rim_y = model.geom("tray_back"), model.geom("tray_left")
        self.interior = np.array([rim_x.pos[0] - rim_x.size[0], rim_y.pos[1] - rim_y.size[1]])
        self.weight = model.body_mass[self.box.id] * abs(model.opt.gravity[2])
        self.loaded_weight = self.weight + model.body("obj_tray").mass[0] * abs(model.opt.gravity[2])
        self.origin_z = self.box.xpos[2]
        self.anchor = self.wrist.xmat.reshape(3, 3).T @ (self.box.xpos - self.wrist.xpos)
        self.prev_delta = np.zeros(3)
        self.relative_rotation = self.wrist.xmat.reshape(3, 3).T @ self.box.xmat.reshape(3, 3)
        self.assist = np.zeros(model.nv)
        self.force_n = 0.0
        self.active = False
        self.separation = 0.0

    def remove_forces(self):
        self.data.qfrc_applied[:] -= self.assist
        self.assist.fill(0.0)

    def clear_assist(self):
        self.remove_forces()
        self.force_n = 0.0
        self.active = False

    def apply_assist(self, period):
        self.clear_assist()
        target = self.wrist.xpos + self.wrist.xmat.reshape(3, 3) @ self.anchor
        delta = target - self.box.xpos
        self.separation = float(np.linalg.norm(delta))
        if self.separation >= 0.04:
            return
        force = 450.0 * delta + 14.0 * (delta - self.prev_delta) / period
        self.prev_delta = delta
        force *= min(1.0, 12.0 / max(float(np.linalg.norm(force)), 1e-9))
        self.force_n = float(np.linalg.norm(force))
        target_quat = np.empty(4)
        mujoco.mju_mat2Quat(target_quat, (self.wrist.xmat.reshape(3, 3) @ self.relative_rotation).ravel())
        rotation_error = np.empty(3)
        mujoco.mju_subQuat(rotation_error, target_quat, self.box.xquat)
        torque = self.box.xmat.reshape(3, 3) @ (0.7 * rotation_error)
        torque += 0.026 * (self.wrist.cvel[:3] - self.box.cvel[:3])
        torque *= min(1.0, 0.20 / max(float(np.linalg.norm(torque)), 1e-9))
        point = self.box.xpos
        mujoco.mj_applyFT(self.model, self.data, force, torque, point, self.box.id, self.assist)
        mujoco.mj_applyFT(self.model, self.data, -force, -torque, point, self.wrist.id, self.assist)
        self.data.qfrc_applied[:] += self.assist
        self.active = True

    def drive(self):
        # 차동 구동 베이스 전방의 상자 중심을 목표점으로 유도한다.
        base = self.data.body("base")
        yaw = math.atan2(base.xmat[3], base.xmat[0])
        forward = np.array([math.cos(yaw), math.sin(yaw)])
        lateral = np.array([-forward[1], forward[0]])
        arm = (self.box.xpos - base.xpos)[:2]
        error = (self.data.geom_xpos[self.floor] - self.box.xpos)[:2]
        turn = 2.5 * (error @ lateral) / max(0.25, arm @ forward)
        speed = 1.4 * (error @ forward) + turn * (arm @ lateral)
        scale = max(1.0, abs(turn) / 1.15, abs(speed) / 0.20)
        return (speed - turn * TRACK_Y) / (scale * WHEEL_R), (speed + turn * TRACK_Y) / (scale * WHEEL_R)

    def box_bottom(self):
        half_height = np.abs(self.box.xmat.reshape(3, 3)[2]) @ self.model.geom_size[self.box_geom]
        return self.box.xpos[2] - half_height

    def clearance(self):
        normal = self.data.geom_xmat[self.floor].reshape(3, 3)[:, 2]
        box_extent = np.abs(normal @ self.box.xmat.reshape(3, 3)) @ self.model.geom_size[self.box_geom]
        center_distance = normal @ (self.box.xpos - self.data.geom_xpos[self.floor])
        return center_distance - box_extent - self.model.geom_size[self.floor, 2]

    def command(self, phase, period):
        if phase == "release":
            self.clear_assist()
        else:
            self.apply_assist(period)
        lift_command = self.data.actuator("lift").ctrl[0]
        target = LIFT_TRAVEL
        if phase == "place":
            target = float(np.clip(lift_command + 3.0 * period * (0.006 - self.clearance()), 0.0, LIFT_TRAVEL))
        left, right = 0.0, 0.0
        if phase == "back_out":
            # 선회 경계보다 2.5 cm 뒤를 목표로 감속해 제동 반동으로 경계에 재진입하는 것을 막는다.
            distance = self.data.body("base").xpos[0] - (TURN_CLEAR_X - 0.025)
            left = right = -np.clip(2.2 * distance, 0.0, 0.19) / WHEEL_R
        elif phase == "carry":
            left, right = self.drive()
        return left, right, target

    def measure(self, phase, row, *, explain=False):
        model, data = self.model, self.data
        tray = data.geom_xpos[self.floor]
        delta = self.box.xpos - tray
        # 상자의 회전까지 반영해 네 테두리 안쪽에 전체 투영 면적이 들어가는지 확인한다.
        axes = data.geom_xmat[self.floor].reshape(3, 3).T
        extents = np.abs(axes @ self.box.xmat.reshape(3, 3)) @ model.geom_size[self.box_geom]
        relative = axes @ delta
        margin = float(np.min(self.interior - np.abs(relative[:2]) - extents[:2]))
        floor_force = normal_force(model, data, self.floor, self.box_geom)
        shelf_force = normal_force(model, data, self.floor, self.shelf)
        row.update(grip_mode="virtual_spring", assist_active=self.active,
                   assist_force_n=self.force_n, box_rise_m=float(self.box.xpos[2] - self.origin_z),
                   tray_error_m=float(np.linalg.norm(delta[:2])), rim_margin_m=margin,
                   floor_clearance_m=float(self.clearance()),
                   tray_load_kg=supported_kg(floor_force, model.opt.gravity[2]),
                   shelf_load_kg=supported_kg(shelf_force, model.opt.gravity[2]),
                   tray_load_n=floor_force, shelf_load_n=shelf_force)
        if phase == "lift_box":
            row["above_table_m"] = float(self.box_bottom() - TABLE_TOP)
            checks = {"table_clearance": row["above_table_m"] >= 0.05}
        elif phase == "back_out":
            checks = {"turning_space": data.body("base").xpos[0] <= TURN_CLEAR_X}
        elif phase == "carry":
            checks = {"tray_center": row["tray_error_m"] < 0.018, "base_speed": row["base_speed_m_s"] < 0.025}
        elif phase == "place":
            checks = {"inside_rims": margin > 0, "release_height": abs(row["floor_clearance_m"] - 0.006) < 0.004}
        else:
            velocity = data.joint(model.body("obj_box").jntadr[0]).qvel
            checks = {"assist_off": not self.active, "inside_rims": margin > 0,
                      "box_on_floor": abs(row["floor_clearance_m"]) <= 0.002,
                      "tray_load": abs(floor_force - self.weight) < 0.15 * self.weight,
                      "shelf_load": abs(shelf_force - self.loaded_weight) < 0.15 * self.loaded_weight,
                      "box_speed": np.linalg.norm(velocity[:3]) < 0.015,
                      "box_rotation_speed": np.linalg.norm(velocity[3:]) < 0.05}
        if explain:
            row["unmet_conditions"] = [name for name, met in checks.items() if not met]
        return all(checks.values())
