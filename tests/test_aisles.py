import json
import subprocess
import sys
import unittest
import tempfile
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
import aisle_patrol
from aisle_layout import RackHeightError
from build_scene import build
from tray_transfer import normal_force
from rack_inspection import RackInspection


class AisleTest(unittest.TestCase):
    def test_cargo_between_rays_and_beside_turn_stops_without_contact(self):
        for rotating in (False, True):
            _, spec = build(four_aisles=True, rack_height_m=2.5, cargo_layout="floor")
            start = spec.body("base").pos.copy()
            if rotating:
                spec.body("base").quat = [2 ** -.5, 0, 0, 2 ** -.5]
            spec.geom("rack_top_box").size = [.005, .005, .05]
            spec.body("rack_top_cargo").pos = [start[0] + (.34 if rotating else 1),
                                              start[1] + (0 if rotating else .02), .05]
            m = spec.compile()
            rows = []
            aisle_patrol.run(m, mujoco.MjData(m), 7, on_log=rows.append)
            self.assertEqual(rows[-1]["result"], "obstacle_stop", rows[-1])

    @classmethod
    def setUpClass(cls):
        cls.model, _ = build(four_aisles=True)

    def test_rack_tops_measured_from_floor(self):
        for height, model in ((0.92, self.model), (2.5, build(four_aisles=True, rack_height_m=2.5)[0])):
            with self.subTest(height=height):
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)
                floor_z = data.geom("floor").xpos[2]
                for i in range(5):
                    ids = np.flatnonzero(model.geom_bodyid == model.body(f"rack_{i}").id)
                    centers = data.geom_xpos[ids, 2] - floor_z
                    half_heights = model.geom_size[ids, 2]
                    uprights = np.isclose(centers - half_heights, 0)
                    self.assertEqual(np.count_nonzero(uprights), 10)
                    np.testing.assert_allclose((centers + half_heights)[uprights], height)
                    top = model.geom(f"rack_top_{i}")
                    self.assertAlmostEqual(data.geom_xpos[top.id, 2] + top.size[2] - floor_z, height)
                self.assertAlmostEqual(model.joint("lift").range[1], 0.25)
                cargo = model.geom("rack_top_box")
                rack_top = model.geom("rack_top_2")
                joint = model.body("rack_top_cargo").jntadr[0]
                self.assertEqual(model.jnt_type[joint], mujoco.mjtJoint.mjJNT_FREE)
                self.assertAlmostEqual(data.geom_xpos[cargo.id, 2] - cargo.size[2] - floor_z, height)
                # 상자를 살짝 떨어뜨려 상판의 실제 접촉과 정지 하중을 확인한다.
                data.joint(joint).qpos[2] += 0.02
                mujoco.mj_step(model, data, nstep=round(1 / model.opt.timestep))
                mujoco.mj_forward(model, data)
                self.assertAlmostEqual(data.geom_xpos[cargo.id, 2] + cargo.size[2] - floor_z,
                                       height + 0.30, delta=0.001)
                self.assertAlmostEqual(normal_force(model, data, cargo.id, rack_top.id), 9.81, delta=0.05)

    def test_invalid_rack_heights_are_rejected(self):
        for height in (0, -1, 2.5001, float("nan"), float("inf")):
            with self.subTest(height=height), self.assertRaises(RackHeightError):
                build(four_aisles=True, rack_height_m=height)
        with self.assertRaises(RackHeightError):
            build(rack_height_m=2.5)

    def test_visits_every_gate_and_cycles_lift_without_reset(self):
        model, data = self.model, mujoco.MjData(self.model)
        rows = []
        self.assertTrue(aisle_patrol.run(model, data, 200, on_log=rows.append))
        passed = [r for r in rows if r["result"] == "passed"]
        for lane in range(1, 5):
            phases = {r["phase"]: r for r in passed if r["lane"] == lane}
            west, east = [data.geom(f"lane_{lane}_{side}").xpos for side in ("west", "east")]
            self.assertAlmostEqual(east[0] - west[0], 10)
            self.assertAlmostEqual(east[1], west[1])
            entry, exit_row = phases["face_aisle"], phases["drive_to_exit"]
            self.assertLessEqual(min(entry["base_x_m"], exit_row["base_x_m"]), west[0])
            self.assertGreaterEqual(max(entry["base_x_m"], exit_row["base_x_m"]), east[0])
            self.assertAlmostEqual(exit_row["base_y_m"], east[1], delta=0.08)
            self.assertEqual(exit_row["lane_progress_m"], 10)
            self.assertLess(abs(phases["raise"]["base_x_m"]), 0.05)
            self.assertAlmostEqual(phases["raise"]["lift_m"], (5 + 5 * lane) / 100, delta=0.01)
            self.assertAlmostEqual(phases["lower"]["lift_m"], 0.0, delta=0.01)
        self.assertEqual([r["lane"] for r in passed if r["phase"] == "change_aisle"], [1, 2, 3])
        self.assertEqual(rows[-1]["completed_lanes"], 4)

    def test_rack_contact_stops_wheels(self):
        model, data = self.model, mujoco.MjData(self.model)
        data.joint("base_free").qpos[:2] = [-3.0, -3.6]
        rows = []
        self.assertFalse(aisle_patrol.run(model, data, 1, on_log=rows.append))
        self.assertEqual(rows[-1]["result"], "rack_contact")
        for side in ("L", "R"):
            np.testing.assert_equal(data.actuator(f"drive_{side}0").ctrl, 0)

    def test_direct_cargo_contact_stops_wheels(self):
        model, data = self.model, mujoco.MjData(self.model)
        start = data.joint("base_free").qpos
        cargo = data.joint(model.body("rack_top_cargo").jntadr[0]).qpos
        cargo[:3] = [start[0], start[1] + 0.35, 0.15]
        rows = []
        self.assertFalse(aisle_patrol.run(model, data, 5, on_log=rows.append))
        self.assertEqual(rows[-1]["result"], "cargo_contact")

    def test_inspection_uses_actual_contacts_rotation_and_rack(self):
        model, data = self.model, mujoco.MjData(self.model)
        monitor = RackInspection(model)
        cargo = data.joint(model.body("rack_top_cargo").jntadr[0]).qpos
        mujoco.mj_forward(model, data)
        top = model.geom("rack_top_4")
        cargo[:3] = data.geom_xpos[top.id] + [0.0, 0.17, top.size[2] + 0.15 + 0.05]
        cargo[3:] = [2**-0.5, 0, 0, 2**-0.5]
        mujoco.mj_forward(model, data)
        airborne = monitor.sample(data)
        self.assertEqual(airborne["cargo_state"], "unsupported")
        self.assertAlmostEqual(airborne["cargo_mass_kg"], 1)
        self.assertIsNone(airborne["cargo_load_kg"])
        mujoco.mj_step(model, data, nstep=500)
        mujoco.mj_forward(model, data)
        sample = monitor.sample(data)
        self.assertEqual((sample["cargo_state"], sample["cargo_rack"]), ("overhang", 5))
        self.assertAlmostEqual(sample["cargo_margin_m"], -0.10, delta=0.002)
        self.assertAlmostEqual(sample["cargo_support_n"], 9.81, delta=0.05)
        self.assertAlmostEqual(sample["cargo_load_kg"], 1, delta=.005)

    def test_empty_rack_is_a_valid_scene(self):
        model, _ = build(four_aisles=True, cargo_layout="empty")
        data = mujoco.MjData(model)
        rows = []
        self.assertFalse(aisle_patrol.run(model, data, 0.60, on_log=rows.append))
        last = rows[-1]
        self.assertEqual(last["result"], "timeout")
        self.assertEqual(last["cargo_state"], "empty")
        self.assertIsNone(last["cargo_mass_kg"])
        self.assertIsNone(last["cargo_load_kg"])
        self.assertIsNone(last["cargo_top_m"])
        self.assertAlmostEqual(last["base_x_m"], data.body("base").xpos[0])
        self.assertEqual(last["phase"], "drive_to_lift")

    def test_floor_box_stops_patrol_before_contact_and_exports_terminal_state(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            output = Path(folder) / "정차 기록.html"
            proc = subprocess.run([sys.executable, ROOT / "twin/run_warehouse.py", "--four-aisles",
                                   "--cargo-layout", "floor", "--replay-html", output], capture_output=True, timeout=60)
            self.assertEqual(proc.returncode, 1)
            rows = [json.loads(line) for line in proc.stdout.splitlines()]
            last = rows[-1]
            self.assertEqual(last["result"], "obstacle_stop")
            self.assertEqual(last["cargo_state"], "on_floor")
            self.assertIsNone(last["cargo_rack"])
            self.assertGreater(last["brake_trigger_m"], last["front_range_m"])
            self.assertGreater(last["front_range_m"], 0.15)
            self.assertLess(last["base_speed_m_s"], 0.025)
            self.assertGreater(last["cargo_x_m"] - 0.20 - (last["base_x_m"] + 0.275), 0.15)
            self.assertAlmostEqual(last["cargo_x_m"], -2.5, places=4)
            page = output.read_text(encoding="utf-8")
            raw = page.split('<script type="application/json" id="data">', 1)[1].split("</script>", 1)[0]
            embedded = json.loads(raw)["rows"]
            self.assertEqual(len(embedded), len(rows))
            self.assertEqual(embedded[-1]["result"], "obstacle_stop")
            self.assertAlmostEqual(embedded[-1]["t_s"], last["t_s"], places=5)

    def test_unbalanced_load_falls_then_robot_stops(self):
        model, _ = build(four_aisles=True, rack_height_m=2.5, cargo_layout="fall")
        rows = []
        self.assertFalse(aisle_patrol.run(model, mujoco.MjData(model), 10, on_log=rows.append))
        states = [r["cargo_state"] for r in rows]
        self.assertLess(states.index("overhang"), states.index("unsupported"))
        self.assertLess(states.index("unsupported"), states.index("on_floor"))
        self.assertEqual(rows[0]["cargo_rack"], 1)
        self.assertGreater(rows[0]["cargo_top_m"], 2.5)
        self.assertLess(rows[-1]["cargo_top_m"], 0.5)
        self.assertEqual((rows[-1]["cargo_state"], rows[-1]["result"]), ("on_floor", "obstacle_stop"))

    def test_low_and_narrow_obstacles_meet_lower_ray_row(self):
        _, spec = build(four_aisles=True, rack_height_m=2.5, cargo_layout="floor")
        for half_width, half_height, offset in ((0.15, 0.05, 0.0), (0.02, 0.15, 0.105)):
            with self.subTest(half_width=half_width, half_height=half_height):
                spec.geom("rack_top_box").size = [0.2, half_width, half_height]
                spec.body("rack_top_cargo").pos = [-2.5, -2.7 + offset, half_height]
                model = spec.compile()
                data, rows = mujoco.MjData(model), []
                self.assertFalse(aisle_patrol.run(model, data, 10, on_log=rows.append))
                self.assertEqual(rows[-1]["result"], "obstacle_stop")
                self.assertGreater(rows[-1]["front_range_m"], 0.15)
                self.assertAlmostEqual(rows[-1]["cargo_x_m"], -2.5, places=4)
                for name in ("left", "center", "right"):
                    dist = data.sensor(f"range_{name}").data[0]
                    self.assertFalse(0 <= dist <= 0.55)

    def test_cli_uses_custom_height_and_reports_timeout(self):
        proc = subprocess.run([sys.executable, ROOT / "twin/run_warehouse.py", "--four-aisles",
                               "--aisle-heights-cm", "22", "5", "15", "10", "--timeout", "18"],
                              capture_output=True, timeout=60)
        self.assertEqual(proc.returncode, 1)
        rows = [json.loads(line) for line in proc.stdout.splitlines()]
        raised = next(r for r in rows if r["phase"] == "raise" and r["result"] == "passed")
        self.assertEqual(raised["lift_target_m"], 0.22)
        self.assertAlmostEqual(raised["lift_m"], 0.22, delta=0.01)
        self.assertEqual(rows[-1]["result"], "timeout")
        self.assertAlmostEqual(rows[-1]["t_s"], 18)
