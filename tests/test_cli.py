import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
import build_scene
import run_twin


class EntryPointTest(unittest.TestCase):
    def test_comparison_runs_both_controllers_at_each_offset(self):
        proc = subprocess.run([sys.executable, ROOT / "twin/run_warehouse.py", "--compare"],
                              capture_output=True, check=True, timeout=120)
        results = [json.loads(line) for line in proc.stdout.splitlines()]
        self.assertEqual([(r["mode"], r["offset_cm"]) for r in results],
                         [(mode, offset) for mode in ("fixed", "adaptive") for offset in range(3)])
        for row in results:
            if (row["mode"], row["offset_cm"]) == ("fixed", 2):
                self.assertEqual((row["result"], row["phase"], row["unmet_conditions"]),
                                 ("timeout", "touch", ["contact"]))
                self.assertEqual(row["contact_force_n"], 0)
            else:
                self.assertEqual((row["result"], row["phase"]), ("passed", "lower"))
                self.assertGreaterEqual(row["contact_s"], 0.5)
                self.assertGreater(row["contact_force_n"], 0)
            if row["mode"] == "adaptive":
                self.assertLessEqual(row["ik_error_m"], 0.0005)

    def test_arm_viewer_honors_explicit_limit_and_manual_close(self):
        for args, open_steps, expected in [
            (["--seconds", "0.002"], 10, 1),
            (["--seconds", "0"], 10, 0),
            (["--seconds", "1"], 2, 2),
            ([], 10, 10),
        ]:
            with self.subTest(args=args):
                window = MagicMock()
                window.is_running.side_effect = [True] * open_steps + [False]
                with patch("mujoco.viewer.launch_passive") as launch, patch.object(run_twin.time, "sleep"), \
                        patch.object(sys, "argv", ["run_twin.py", "--viewer", *args]):
                    launch.return_value.__enter__.return_value = window
                    run_twin.main()
                self.assertEqual(window.sync.call_count, expected)
                data = launch.call_args.args[1]
                self.assertAlmostEqual(data.time, 0.002 * expected)
                launch.return_value.__exit__.assert_called_once()

    def test_arm_in_korean_path_from_another_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            model_dir = Path(tmp) / "로봇 실습"
            model_dir.mkdir()
            for name in ("arm.xml", "run_twin.py", "simulation.py"):
                shutil.copyfile(ROOT / "twin" / name, model_dir / name)
            proc = subprocess.run([sys.executable, model_dir / "run_twin.py", "--seconds", "1"],
                                  cwd=tmp, capture_output=True, check=True, timeout=30)
            rows = [json.loads(line) for line in proc.stdout.splitlines()]
            self.assertEqual(rows[-1]["t"], 1.0)
            self.assertNotEqual(rows[0]["tip_pos"], rows[-1]["tip_pos"])

    def test_g1_in_korean_path_without_removed_leg_mesh(self):
        original = build_scene.G1_XML
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "로봇 에셋"
            folder.mkdir()
            shutil.copyfile(original, folder / original.name)
            shutil.copytree(original.parent / "assets", folder / "assets",
                            ignore=shutil.ignore_patterns("left_hip_pitch_link.STL"))
            with patch.object(build_scene, "G1_XML", folder / original.name):
                model, _ = build_scene.build()
            self.assertGreater(model.nmesh, 0)
            self.assertEqual({i for i in model.geom_dataid if i >= 0}, set(range(model.nmesh)))

    def test_nonfinite_durations_are_rejected(self):
        for script, args in (("run_twin.py", ["--seconds", "inf"]), ("render_check.py", ["nan"]),
                             ("run_warehouse.py", ["--timeout", "-1"])):
            with self.subTest(script=script):
                proc = subprocess.run([sys.executable, ROOT / "twin" / script, *args],
                                      capture_output=True, timeout=15)
                self.assertEqual(proc.returncode, 2)
                self.assertIn(b"finite", proc.stderr)
