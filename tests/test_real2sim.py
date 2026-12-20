import copy
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from convert_scene import fixture, rotation, split_fixture
from fleet_scene import build_fleet
from part_clearance import PartClearance
from robot_benchmark import benchmark, grade, markdown, summarize
from robot_probe import measure
from scene_assets import read_scene, validate

SAMPLE = ROOT / "examples/real2sim/blocked.json"


class SceneTest(unittest.TestCase):
    def test_room_anchor_and_object_rotation_are_independent(self):
        corners = np.array([[x, y, z] for x in (-1, 1) for y in (-.25, .25) for z in (0, 3)])
        points = corners @ rotation(np.pi / 6).T + [3, 4, 0]
        box = fixture("wall", points, np.pi / 6, [1, 1, 0], [10, 3, 0], 90)
        self.assertEqual(box["yaw_deg"], 120)
        np.testing.assert_allclose(box["center_m"], [7, 5, 1.5])
        np.testing.assert_allclose(box["size_m"], [2, .5, 3])

    def test_bad_geometry_is_rejected_before_compile(self):
        sample = read_scene(SAMPLE)
        for key, value in [("yaw_deg", float("nan")), ("size_m", [1, 0, 3]), ("center_m", [1, 2])]:
            scene = copy.deepcopy(sample)
            scene["fixtures"][0][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(scene)
        for key, value in [("mounts", ["R3_pick_boom"]), ("faces", [[0, 1, 8]] * 4), ("faces", [[0, 1, 1]] * 4),
                           ("vertices_m", [[0, 0, 0]] * 8), ("offset_m", [0, 330, 0])]:
            scene = copy.deepcopy(sample)
            scene["part"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(scene)
        sample["fixtures"] *= 2
        with self.assertRaises(ValueError):
            validate(sample)

    def test_rack_keeps_front_and_rear_uprights_separate(self):
        cube = read_scene(SAMPLE)["part"]
        vertices, triangles = [], []
        rack = read_scene(SAMPLE.with_name("rack-aisle.json"))["fixtures"]
        for box in rack:
            if not box["name"].startswith(("rack/", "beam/")):
                continue
            triangles.extend(np.array(cube["faces"]) + len(vertices))
            vertices.extend(np.sign(cube["vertices_m"]) * box["size_m"]/2 + box["center_m"])
        yaw = .43
        boxes = split_fixture("rack", np.array(vertices) @ rotation(yaw).T, np.array(triangles),
                              yaw, [0]*3, [0]*3, -np.degrees(yaw))
        feet = [b for b in boxes if b["center_m"][2] < .99]
        self.assertEqual(len(feet), 4)
        np.testing.assert_allclose([b["size_m"][:2] for b in feet], [[.1, .1]] * 4)
        self.assertEqual({b["center_m"][1] for b in feet}, {-4.65, -5.35})
        self.assertEqual(len([b for b in boxes if b["center_m"][2] == 1.05]), 2)
        scene = validate({"format": "warehouse-scene-v1", "fixtures": boxes})
        row = measure("R1", "1-R-2-3", .3, timeout=9, scene=scene, avoid=True)
        self.assertEqual(row["result"], "timeout")
        self.assertEqual(row["transits"][0]["decision"], "direct")
        self.assertLess(row["base_xy_m"][0], 6.6)

    def test_noncontact_dust_part_still_reports_interference(self):
        scene = read_scene(SAMPLE)
        scene["fixtures"] = [{"name": "plate", "size_m": [.006]*3,
                              "center_m": [8.84, -3.05, .227], "yaw_deg": 0}]
        model = build_fleet([], scene=scene)
        data = mujoco.MjData(model)
        probe = PartClearance(model)
        mujoco.mj_forward(model, data)
        probe.sample(model, data)
        row = probe.report["dust/R1_pick_boom"]
        self.assertTrue(row["within_5mm"])
        self.assertAlmostEqual(row["min_gap_mm"], 2., places=3)
        self.assertEqual(row["other"], "aha/plate")
        model.geom("aha/plate").pos[0] += .01
        data.time = .1
        mujoco.mj_forward(model, data)
        probe.sample(model, data)
        self.assertLess(row["min_gap_mm"], 0)
        self.assertFalse(np.any(data.contact.geom == model.geom("dust/R1_pick_boom").id))

    def test_moving_attachment_keeps_mass_inertia_and_existing_contacts(self):
        plain = build_fleet([])
        scene = read_scene(SAMPLE)
        model = build_fleet([], scene=scene)
        np.testing.assert_allclose(plain.body_mass, model.body_mass, rtol=0, atol=1e-12)
        np.testing.assert_allclose(plain.body_inertia, model.body_inertia, rtol=0, atol=1e-12)
        np.testing.assert_allclose(model.geom("aha/test-wall").size, [.6, .08, 1.3])
        data = mujoco.MjData(model)
        for name in scene["part"]["mounts"]:
            geom = model.geom("dust/" + name)
            self.assertEqual(geom.bodyid, model.body(name).id)
            self.assertEqual((geom.contype, geom.conaffinity), (0, 0))
            self.assertEqual(model.geom(name[:2] + "_pick_pad").contype, plain.geom(name[:2] + "_pick_pad").contype)
            for extension in (0, .7):
                data.joint(name[:2] + "_reach").qpos[0] = extension
                mujoco.mj_forward(model, data)
                parent = data.body(name)
                expected = parent.xpos + parent.xmat.reshape(3, 3) @ scene["part"]["offset_m"]
                np.testing.assert_allclose(data.geom_xpos[geom.id], expected, atol=1e-7)

    def test_contact_interrupts_only_the_blocked_path(self):
        scene = read_scene(SAMPLE)
        row = measure("R1", "1-R-2-3", .3, timeout=8, scene=scene)
        self.assertEqual((row["result"], row["fixture_contact"]["object"]), ("fixture_contact", "test-wall"))
        self.assertEqual(row["fixture_contact"]["root"], "R1_base")
        self.assertTrue(0 < row["t_s"] < 8)
        self.assertEqual(grade(row), 0)
        scene["fixtures"][0]["center_m"][0] = 8.6
        row = measure("R1", "1-R-2-3", .3, timeout=.1, scene=scene)
        self.assertEqual((row["result"], row["t_s"]), ("fixture_contact", 0))
        self.assertTrue(row["fixture_contact"]["initial"])
        report = benchmark({"bad": scene}, ["R2"], ["1-R-2-3"], [.3], repeat=1, battery=100, timeout=.1)
        summary = report["summary"][0]
        self.assertEqual(summary["trials"], 0)
        self.assertIsNone(summary["success_pct"])
        self.assertEqual(summary["excluded"], {"initial_overlap": 1})
        self.assertIn("R1_base", markdown(report))
        self.assertIsNone(report["trials"][0]["score"])

    def test_benchmark_runs_all_conditions_without_writing_stock(self):
        scene = read_scene(SAMPLE)
        report = benchmark({"baseline": None, "with|wall": scene}, ["R1"], ["1-R-2-3"], [.24, .30],
                           repeat=1, battery=95, timeout=.02)
        self.assertEqual(len(report["trials"]), 4)
        self.assertTrue(all(r["result"] == "timeout" for r in report["trials"]))
        for s in report["summary"]:
            self.assertEqual(s["success_pct"], 0)
            self.assertIsNone(s["mean_placed_s"])
            self.assertEqual(s["failures"], {"timeout": 2})
        self.assertIn("with\\|wall", markdown(report))
        json.dumps(report, allow_nan=False)

    def test_benchmark_archive_survives_next_invalid_input(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            out = Path(tmp)
            cmd = [sys.executable, ROOT/"twin/robot_benchmark.py", "--robot", "R1",
                   "--timeout", ".02", "--output", out]
            completed = subprocess.run(cmd, capture_output=True, check=False)
            self.assertEqual(completed.returncode, 0, completed.stderr)
            status = json.loads((out/"status.json").read_text(encoding="utf-8"))
            self.assertEqual(status["status"], "complete")
            previous = out/"runs"/status["run_id"]/"benchmark.json"
            self.assertEqual(previous.read_bytes(), (out/"benchmark.json").read_bytes())
            failed = subprocess.run([*cmd, "--scene", out/"missing.json"], capture_output=True, check=False)
            self.assertNotEqual(failed.returncode, 0)
            self.assertEqual(json.loads((out/"status.json").read_text(encoding="utf-8"))["status"], "failed")
            self.assertEqual(previous.read_bytes(), (out/"benchmark.json").read_bytes())


class ScoreTest(unittest.TestCase):
    def test_partial_credit_requires_observed_order_and_release(self):
        row = {"result": "timeout", "t_s": 20, "lifted_at_s": None, "at_cart_s": None}
        self.assertEqual(grade(row), 0)
        row.update(lifted_at_s=5)
        self.assertEqual(grade(row), 30)
        row.update(at_cart_s=12)
        self.assertEqual(grade(row), 60)
        row.update(result="placed", phase="withdraw", offset_mm=8.5)
        self.assertEqual(grade(row), 100)
        self.assertNotEqual(grade({**row, "at_cart_s": 4}), 100)
        self.assertNotEqual(grade({**row, "phase": "release"}), 100)
        for reason in ("robot_contact", "fixture_contact", "simulation_error", "cancelled"):
            self.assertEqual(grade({**row, "result": reason}), 0)

    def test_failed_trials_do_not_shorten_mean_completion_time(self):
        common = {"scene": "A", "robot": "R2"}
        summary = summarize([{**common, "result": "placed", "score": 100, "t_s": 90, "offset_mm": 3},
                             {**common, "result": "timeout", "score": 30, "t_s": 50}])
        self.assertEqual(summary["success_pct"], 50)
        self.assertEqual(summary["mean_score"], 65)
        self.assertEqual(summary["mean_placed_s"], 90)


@unittest.skipUnless(os.environ.get("BLENDER_PYTHON"), "set BLENDER_PYTHON to test the Blender bridge")
class BlenderTest(unittest.TestCase):
    def test_blend_result_and_two_part_glb_into_mujoco(self):
        python = str(Path(os.environ["BLENDER_PYTHON"]).resolve())
        with tempfile.TemporaryDirectory(dir=ROOT) as folder:
            env = dict(os.environ, BLENDER_USER_RESOURCES=str(Path(folder) / "blender"), PYTHONUTF8="1")
            script = """
import bpy, math
from pathlib import Path
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_cube_add(location=(1, 2, 1), rotation=(0, 0, math.pi / 2))
wall = bpy.context.object
wall.name = "wall"
wall.scale = (1, .1, 1)
bpy.context.preferences.filepaths.file_preview_type = "NONE"
bpy.ops.wm.save_as_mainfile(filepath=str(Path('office.blend').resolve()))
bpy.ops.wm.read_factory_settings(use_empty=True)
for x in (-1, 1):
    bpy.ops.mesh.primitive_cube_add(location=(x, 0, 0))
bpy.ops.export_scene.gltf(filepath=str(Path('part.glb').resolve()), export_format='GLB')
"""
            subprocess.run([python, "-c", script], check=True, cwd=folder, env=env, timeout=90)
            path = Path(folder)
            (path / "materials_result.json").write_text('{"scene":"office.blend"}', encoding="utf-8")
            subprocess.run([python, ROOT / "twin/convert_scene.py", "--aha", "materials_result.json",
                            "--object", "wall", "--split", "wall", "--dust", "part.glb", "--size-mm", "80",
                            "--mount", "roll_cage", "--output", "result.json"],
                           cwd=folder, env=env, check=True, timeout=90)
            scene = read_scene(path / "result.json")
            wall = scene["fixtures"][0]
            self.assertAlmostEqual(wall["yaw_deg"], 90, places=4)
            np.testing.assert_allclose(wall["center_m"], [1, 2, 1])
            np.testing.assert_allclose(wall["size_m"], [2, .2, 2], atol=1e-6)
            np.testing.assert_allclose(np.ptp(scene["part"]["vertices_m"], axis=0), [.08, .04, .04])
            self.assertEqual(len(scene["part"]["faces"]), 24)
            self.assertGreater(build_fleet([], scene=scene).geom("dust/roll_cage").id, 0)
