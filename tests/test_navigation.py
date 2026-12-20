import json
import math
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from itertools import pairwise
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from drive_model import Drive, Response, collect, identify, read_model
from navigation import CONTROLLERS, HEADROOM, Tracker, Wall, plan, reserved, scene_walls
from navigation_lab import DYNAMIC, STATIC, experiment
from navigation_plot import comparison_svg
from robot_probe import measure
from scene_assets import read_scene

SAMPLE = ROOT / "examples/real2sim/blocked.json"


class RouteTest(unittest.TestCase):
    def test_replan_after_rotation_and_detect_no_route(self):
        start, end = (-2., 0.), (2., 0.)
        self.assertEqual(plan(start, end, []), [start, end])
        wall = Wall(0, 0, .8, .05, math.pi/2)
        route = plan(start, end, [wall])
        self.assertEqual((route[0], route[-1]), (start, end))
        self.assertGreater(len(route), 2)
        self.assertFalse(any(wall.blocks(a, b, .85) for a, b in pairwise(route)))
        self.assertEqual(plan(start, end, [wall], (-2, -1, 2, 1)), [])
        self.assertEqual(plan(start, (0, 0), [wall]), [])
        self.assertTrue(reserved((0, .1), [start, end]))
        self.assertFalse(reserved((0, .1), [(1.9, 0), end]))

    def test_warehouse_route_uses_rotated_fixture(self):
        walls = scene_walls(read_scene(SAMPLE))
        route = plan((8.6, -3.5), (6.1, -3.5), walls, (5.8, -5.8, 9, -3))
        self.assertGreater(len(route), 2)
        self.assertTrue(all(p[1] <= -3 for p in route))

    def test_blocked_home_stops_before_collision(self):
        scene = read_scene(SAMPLE)
        scene["fixtures"][0]["size_m"][0] = 6
        result = measure("R1", "1-R-2-3", .3, scene=scene, avoid=True, timeout=9)
        self.assertEqual(result["result"], "no_route")
        self.assertEqual(result["detours"][0]["path_m"], [])

    def test_conveyor_clearance_depends_on_travel_height_and_attachment(self):
        scene = read_scene(SAMPLE.with_name("conveyor.json"))
        row = measure("R1", "1-R-2-3", .3, timeout=9, scene=scene, avoid=True)
        transit = row["transits"][0]
        self.assertEqual(transit["decision"], "direct")
        self.assertLess(transit["height_m"] + HEADROOM, 1.4)
        self.assertLess(row["base_xy_m"][0], 6.6)
        self.assertNotIn("fixture_contact", row)
        scene["part"] = read_scene(SAMPLE)["part"]
        scene["part"].update(mounts=["R1_pick_boom"], offset_m=[0, 0, .9])
        tall = measure("R1", "1-R-2-3", .3, timeout=5, scene=scene, avoid=True)
        transit = tall["transits"][0]
        self.assertGreater(transit["height_m"] + HEADROOM, 1.4)
        self.assertIn("conveyor/belt", transit["blocked_by"])
        self.assertNotEqual(transit["decision"], "direct")

    def test_parked_equipment_blocks_one_robot_and_allows_the_other_to_detour(self):
        scene = read_scene(SAMPLE.with_name("parked-equipment.json"))
        stopped = measure("R1", "1-R-2-3", .3, timeout=6, scene=scene, avoid=True)
        self.assertEqual(stopped["result"], "no_route")
        self.assertIn("forklift/left-fork", stopped["transits"][0]["blocked_by"])
        self.assertNotIn("fixture_contact", stopped)
        other = measure("R2", "1-R-2-3", .3, timeout=6, scene=scene, avoid=True)
        self.assertEqual(other["transits"][0]["decision"], "detour")
        self.assertIn("cart/deck", other["transits"][0]["blocked_by"])

    @unittest.skipUnless(os.environ.get("LONG_FLEET_TESTS"), "long MuJoCo detour")
    def test_detour_reaches_pallet(self):
        scene = read_scene(SAMPLE.with_name("staged-pallet.json"))
        row = measure("R1", "1-R-2-3", .3, scene=scene, avoid=True, timeout=195)
        self.assertEqual(row["result"], "placed", row)
        self.assertIn("pallet/base", row["transits"][0]["blocked_by"])
        self.assertGreater(len(row["detours"][0]["path_m"]), 2)

    def test_feedback_is_bounded(self):
        route = [(0, 0), (1, 1)]
        for name in CONTROLLERS:
            control = Tracker(name, route)
            v, w = control.command((0, 0, 0, 0, 0), route)
            self.assertTrue(0 <= v <= .6 and 0 < w <= 1.6, name)

    def test_crossing_replans_and_yields_in_mujoco(self):
        fit = identify(collect())
        drive = Drive(**{k: Response(**v) for k, v in fit["model"].items()})
        rows = []
        for method in CONTROLLERS:
            with self.subTest(method=method):
                row = experiment(method, drive)
                rows.append(row)
                self.assertEqual(row["result"], "passed")
                self.assertGreater(row["yield_s"], 0)
                self.assertGreaterEqual(row["min_center_distance_m"], 1.2)
                first, second = row["events"]
                self.assertEqual(second["reason"], "new_wall")
                self.assertNotEqual(first["paths"][0][1:-1], second["paths"][0][1:-1])
                json.dumps(row, allow_nan=False)
        chart = ET.fromstring(comparison_svg(rows, [STATIC, DYNAMIC]))
        self.assertIn("Pure Pursuit", list(chart.itertext()))

    def test_no_route_is_not_scored_as_passed(self):
        wall = {"name": "stop", "center_m": [0., 0., 1.], "size_m": [.2, 12., 2.], "yaw_deg": 0}
        result = experiment("pid", scene={"fixtures": [wall]})
        self.assertEqual(result["result"], "no_route")
        self.assertIsNone(result["tracking_rmse_m"])
        json.dumps(result, allow_nan=False)


class DriveModelTest(unittest.TestCase):
    def setUp(self):
        self.rows = np.zeros((121, 5))
        self.rows[:, 0] = np.arange(len(self.rows)) * .05
        self.rows[:, 1:3] = np.random.default_rng(14).uniform(-1, 1, size=(121, 2))
        for i in range(120):
            self.rows[i+1, 3:] = .6*self.rows[i, 3:] + [.36, .18]*self.rows[i, 1:3]

    def test_identification_and_held_out_predictions(self):
        result = identify(self.rows)
        self.assertAlmostEqual(result["model"]["speed"]["gain"], .9)
        self.assertAlmostEqual(result["model"]["yaw"]["gain"], .45)
        self.assertAlmostEqual(result["model"]["yaw"]["lag_s"], -.05/math.log(.6))
        for axis in result["holdout"].values():
            self.assertLess(axis["fit_rmse"], 1e-10)
        self.rows[-10:, 3:] += .5
        changed = identify(self.rows)
        self.assertEqual(changed["model"], result["model"])
        self.assertGreater(changed["holdout"]["yaw"]["fit_rmse"], .1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "model.json"
            path.write_text(json.dumps(result), encoding="utf-8")
            self.assertEqual(read_model(path).speed.gain, result["model"]["speed"]["gain"])

    def test_rejects_invalid_sampling_and_unexcited_logs(self):
        for i, value in [(0, .5), (1, 0), (2, np.nan)]:
            rows = self.rows.copy()
            rows[:, i] = value
            with self.assertRaises(ValueError):
                identify(rows)
