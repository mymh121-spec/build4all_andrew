"""개선 전 실패 사례의 재발을 검출하는 장시간 시험."""
from pathlib import Path
import json
import sqlite3
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from robot_probe import measure


class PhysicalScenarios(unittest.TestCase):
    def test_alignment(self):
        for name, sector in (("R1", "4-R-2-3"), ("R2", "1-R-2-3")):
            with self.subTest(robot=name):
                row = measure(name, sector, 1.5, timeout=180)
                print(json.dumps(row), flush=True)
                self.assertEqual(row["result"], "placed", row)
                self.assertLess(row["offset_mm"], 23)
                self.assertTrue(row["outside_registration_range"])

    def test_swapped_order(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "demo.sqlite3"
            subprocess.run([sys.executable, "twin/sector_stock.py", "--db", path, "init", "--demo"],
                           cwd=ROOT, check=True, capture_output=True)
            cmd = [sys.executable, "twin/run_warehouse.py", "--stock-db", path, "--pick-orders",
                   "examples/shipping-orders.json", "--ship-date", "2027-03-03", "--swap-units", "1", "5"]
            for expected in ["passed", "already_dispatched"]:
                process = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, text=True, encoding="utf8")
                row = json.loads(process.stdout.splitlines()[-1])
                print(row, flush=True)
                self.assertEqual(process.returncode, 0, row)
                self.assertEqual(row["result"], expected)
                self.assertEqual(row["robot_contacts"], 0)
                self.assertLess(max(row["offsets_mm"].values()), 23)
            db = sqlite3.connect(path)
            try:
                self.assertEqual(db.execute("SELECT COUNT(*),COUNT(DISTINCT unit) FROM movements "
                                            "WHERE action='ship'").fetchone(), (4, 4))
                self.assertEqual(db.execute("SELECT COUNT(*) FROM slot_issues WHERE resolved_at IS NULL").fetchone()[0], 1)
            finally:
                db.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
