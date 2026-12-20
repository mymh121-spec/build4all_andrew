"""Measure Dust convex hulls against physical geoms outside the mount assembly."""

import mujoco
import numpy as np


class PartClearance:
    def __init__(self, model):
        self.next_sample = 0.
        self.report = {}
        self.targets = {}
        roots = model.body_rootid[model.geom_bodyid]
        physical = (model.geom_contype | model.geom_conaffinity) != 0
        for g in range(model.ngeom):
            name = model.geom(g).name
            if name.startswith("dust/"):
                self.targets[g] = np.flatnonzero(physical & (roots != roots[g]))
                self.report[name] = {"min_gap_mm": None, "within_5mm": False, "samples": 0}

    def sample(self, model, data):
        if data.time + 1e-8 < self.next_sample:
            return
        self.next_sample = data.time + .05
        for g, ids in self.targets.items():
            row = self.report[model.geom(g).name]
            row["samples"] += 1
            delta = data.geom_xpos[ids] - data.geom_xpos[g]
            limit = model.geom_rbound[ids] + model.geom_rbound[g] + .1
            near = np.einsum("ij,ij->i", delta, delta) <= limit**2
            near |= model.geom_type[ids] == mujoco.mjtGeom.mjGEOM_PLANE
            for other in ids[near]:
                gap = mujoco.mj_geomDistance(model, data, g, int(other), .1, None)
                if gap < .1 and (row["min_gap_mm"] is None or gap * 1000 < row["min_gap_mm"]):
                    row.update(min_gap_mm=gap * 1000, within_5mm=gap <= .005,
                               other=model.geom(int(other)).name or f"geom/{other}",
                               t_s=round(data.time, 4))
