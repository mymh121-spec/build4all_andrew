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
from convert_scene import fixture, rotation
from fleet_scene import build_fleet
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
        for key, value in [("mounts", ["R3_pick_boom"]), ("faces", [[0, 1, 8]] * 4),
                           ("vertices_m", [[0, 0, 0]] * 8), ("offset_m", [0, 330, 0])]:
            scene = copy.deepcopy(sample)
            scene["part"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate(scene)
        sample["fixtures"] *= 2
        with self.assertRaises(ValueError):
            validate(sample)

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
                            "--object", "wall", "--dust", "part.glb", "--size-mm", "80",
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
