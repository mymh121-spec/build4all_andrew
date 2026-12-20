import json
import math
import os
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from fleet import Carrier
from l_cart import CartTransfer
from robot_probe import measure
from sector_stock import dispatch, load_text, setup, write_report


class RecoveryTest(unittest.TestCase):
    def test_stalled_bay_approach_stops_before_towing(self):
        stub = SimpleNamespace(phase="approach_bay", started_at=0., data=SimpleNamespace(time=30.01),
                               robot=None, locked=lambda: True, origin="P-01", destination="outbound",
                               stations={"P-01": 7.45, "outbound": 11.25})
        self.assertEqual(CartTransfer.command(stub, .01), "cart_approach_failed")

    def test_turn_when_only_lateral_error_remains_then_brake(self):
        stub = SimpleNamespace(base=SimpleNamespace(xpos=np.array([0., -.088, 0.]),
                                                    xmat=np.eye(3).ravel()),
                               vel=np.zeros(3), gyro=np.zeros(3))
        forward, turn, ready = Carrier.recover_alignment(stub, (0, 0), 0)
        self.assertFalse(ready)
        self.assertEqual(forward, 0)
        self.assertGreater(abs(turn), .1)
        stub.base.xpos[1] = -.008
        self.assertEqual(Carrier.recover_alignment(stub, (0, 0), 0), (0, 0, True))
        stub.gyro[2] = .15
        self.assertFalse(Carrier.recover_alignment(stub, (0, 0), 0)[2])

    def test_corner_settles_without_the_minimum_steering_pulse(self):
        angle = -.03636
        stub = SimpleNamespace(base=SimpleNamespace(xpos=np.array([6.24652, -5.02, 0.]),
                                                    xmat=[math.cos(angle), 0., 0., math.sin(angle)]),
                               vel=np.zeros(3), gyro=np.array([0., 0., .17871]))
        speed, turn, ready = Carrier.recover_alignment(stub, (6.25, -5.), 0, corner=True)
        self.assertFalse(ready)
        self.assertEqual(speed, 0.)
        self.assertTrue(0 < turn < .32)

    def test_attempts_do_not_claim_stock_or_hide_load_limits(self):
        with closing(sqlite3.connect(":memory:")) as db, tempfile.TemporaryDirectory() as tmp:
            db.row_factory = sqlite3.Row
            with db:
                setup(db, True)
            for i in range(2):
                def failed(stock, tasks):
                    return {"result": "unstable_load", "verified_packages": 1,
                            "placement_offsets_mm": {"1": 24.2}}, []

                dispatch(db, "2027-03-03", {"PARTS": 1}, failed)
            self.assertEqual(db.execute("SELECT COUNT(*) FROM units WHERE sector IS NOT NULL").fetchone()[0], 6)
            self.assertFalse(db.execute("SELECT * FROM movements WHERE action='ship'").fetchall())
            records = db.execute("SELECT report FROM dispatch_attempts").fetchall()
            self.assertEqual(len(records), 2)
            self.assertEqual(json.loads(records[0][0])["remaining_to_commit"], {"PARTS": 1})
            self.assertEqual(json.loads(records[0][0])["placement_offsets_mm"]["1"], 24.2)
            path = Path(tmp) / "stock.html"
            write_report(db, path)
            self.assertIn("unstable_load", path.read_text(encoding="utf-8"))
        allowed = load_text({"max_load_kg": .4, "pallet_load_kg": .4005, "load_limit_exceeded": False})
        failed = load_text({"max_load_kg": .4, "pallet_load_kg": .400501, "load_limit_exceeded": True})
        self.assertIn("0.400500", allowed)
        self.assertIn("0.400501", failed)
        self.assertIn("한도 초과", failed)

    @unittest.skipUnless(os.environ.get("LONG_FLEET_TESTS"), "long MuJoCo load test")
    def test_heavy_alignment_has_a_bounded_result(self):
        for robot, code in (("R1", "4-R-2-3"), ("R2", "1-R-2-3")):
            row = measure(robot, code, 1.5, timeout=175)
            self.assertTrue(math.isfinite(row["t_s"]))
            self.assertEqual(row["result"], "placed", row)
            self.assertLess(row["offset_mm"], 23)
            self.assertTrue(row["outside_registration_range"])

    @unittest.skipUnless(os.environ.get("LONG_FLEET_TESTS"), "full cart and ledger replay")
    def test_default_queue_substitutes_one_item_and_commits_only_once(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)/"test.sqlite3"
            with closing(sqlite3.connect(path)) as db:
                db.row_factory = sqlite3.Row
                setup(db, True)
                db.commit()
            command = [sys.executable, "-X", "utf8", ROOT/"twin/run_warehouse.py",
                       "--stock-db", path, "--pick-orders", ROOT/"examples/shipping-orders.json",
                       "--ship-date", "2027-03-03", "--swap-units", "1", "5"]
            for expected in ("passed", "already_dispatched"):
                proc = subprocess.run(command, cwd=ROOT, capture_output=True, timeout=1200, check=False)
                self.assertEqual(proc.returncode, 0, (proc.stderr, proc.stdout[-2200:]))
                report = json.loads(proc.stdout.splitlines()[-1])
                self.assertEqual(report["result"], expected)
                self.assertEqual(report["cart"]["station"], "outbound")
                self.assertEqual(report["robot_contacts"], 0)
                self.assertEqual(len(report["placement_offsets_mm"]), 4)
                self.assertLess(max(report["placement_offsets_mm"].values()), 23.)
            with closing(sqlite3.connect(path)) as db:
                self.assertEqual(db.execute("SELECT count(*) FROM dispatch_attempts").fetchone()[0], 1)
                self.assertEqual(db.execute("SELECT count(*) FROM movements WHERE action='ship'").fetchone()[0], 4)
                self.assertEqual(db.execute("SELECT count(*) FROM slot_issues").fetchone()[0], 1)
