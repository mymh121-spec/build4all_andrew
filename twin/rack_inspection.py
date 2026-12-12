"""상자 형상과 접촉력으로 상판의 적재 상태를 측정한다."""
import mujoco
import numpy as np

from aisle_layout import AISLE_Y
from cargo_model import projected_offsets
from simulation import supported_kg


class RackInspection:
    def __init__(self, model):
        self.model = model
        self.box = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rack_top_box")
        self.floor = model.geom("floor").id
        self.tops = {model.geom(f"rack_top_{i}").id: i + 1 for i in range(len(AISLE_Y) + 1)}
        self.first_top = model.geom("rack_top_0").id
        # 기둥 끝과 상판이 같은 높이에서 함께 지지할 수 있다.
        self.top_for_geom = {int(g): top for top in self.tops
                             for g in np.flatnonzero(model.geom_bodyid == model.geom_bodyid[top])}
        if self.box >= 0:
            self.body = model.geom_bodyid[self.box]
            self.weight = model.body_mass[self.body] * abs(model.opt.gravity[2])
        self.wrench = np.zeros(6)

    def sample(self, data):
        """지지력은 바닥 또는 상판 윗면이 상자에 가하는 힘의 수직 성분이다."""
        floor_z = data.geom_xpos[self.floor, 2]
        deck_height = data.geom_xpos[self.first_top, 2] + self.model.geom_size[self.first_top, 2] - floor_z
        row = dict(rack_height_m=float(deck_height), cargo_state="empty", cargo_rack=None, cargo_top_m=None, cargo_margin_m=None,
                   cargo_mass_kg=None, cargo_load_kg=None, cargo_support_n=0.0, cargo_x_m=None, cargo_y_m=None)
        if self.box < 0:
            return row
        model = self.model
        pos = data.geom_xpos[self.box]
        rotation = data.geom_xmat[self.box].reshape(3, 3)
        low, high = projected_offsets(model, self.box, rotation)
        row.update(cargo_state="unsupported", cargo_mass_kg=float(model.body_mass[self.body]),
                   cargo_x_m=float(pos[0]), cargo_y_m=float(pos[1]),
                   cargo_top_m=float(pos[2] + high[2] - floor_z))
        loads = {}
        contacts = data.contact
        for index in np.flatnonzero(np.any(contacts.geom == self.box, axis=1) & (contacts.efc_address >= 0)):
            contact = contacts[index]
            first = contact.geom1 == self.box
            other = contact.geom2 if first else contact.geom1
            surface = self.floor if other == self.floor else self.top_for_geom.get(other)
            if surface is None:
                continue
            frame = contact.frame.reshape(3, 3)
            sign = -1 if first else 1
            if sign * frame[0, 2] < 0.5:
                continue
            if surface in self.tops:
                face_z = data.geom_xpos[surface, 2] + model.geom_size[surface, 2]
                if abs(contact.pos[2] - face_z) > 0.005:
                    continue
            mujoco.mj_contactForce(model, data, index, self.wrench)
            vertical = sign * (frame[:, 2] @ self.wrench[:3])
            if vertical > 0:
                loads[surface] = loads.get(surface, 0.0) + vertical
        if not loads:
            return row
        surface = max(loads, key=loads.get)
        row["cargo_support_n"] = float(loads[surface])
        if surface == self.floor:
            row["cargo_state"] = "on_floor"
            return row
        axes = data.geom_xmat[surface].reshape(3, 3).T
        local = axes @ (pos - data.geom_xpos[surface])
        if not np.array_equal(axes, np.eye(3)):
            low, high = projected_offsets(model, self.box, axes @ rotation)
        extent = np.maximum(abs(local + low), abs(local + high))
        margin = float(np.min((model.geom_size[surface] - extent)[:2]))
        row.update(cargo_rack=self.tops[surface], cargo_margin_m=margin)
        settled = (abs(loads[surface] - self.weight) <= 0.1 * self.weight
                   and np.linalg.norm(data.cvel[self.body, :3]) < 0.05
                   and np.linalg.norm(data.cvel[self.body, 3:]) < 0.05)
        if settled:
            row["cargo_load_kg"] = supported_kg(loads[surface], model.opt.gravity[2])
        if margin < -0.001:
            row["cargo_state"] = "overhang"
        elif settled:
            row["cargo_state"] = "supported"
        else:
            row["cargo_state"] = "settling"
        return row
