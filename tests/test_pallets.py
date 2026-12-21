import json
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
from control_pc import SAMPLE, load_plan, validate
from pallets import PalletRun, confirm, connect, history, rows


class PalletTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "inbound.sqlite3"
        self.db = connect(self.path)
        self.addCleanup(self.db.close)
        self.plan = load_plan(SAMPLE)
        self.run1 = PalletRun(self.db, self.plan["forklift_loads_kg"], self.plan["pallet_units"])

    def deliver(self, truck):
        for i, phase in enumerate(("insert", "lift", "wait_zone", "carry", "lower", "return", "done")):
            self.run1.transition(truck, phase, i + 1.)

    def test_legacy_single_bundle_and_duplicate_run_separation(self):
        del self.plan["pallet_units"]
        validate(self.plan)
        invalid = (True, 0, -1, .1, None)
        for count in invalid:
            with self.assertRaises(ValueError):
                validate({**self.plan, "pallet_units": {"F1": count, "F2": 1}})
        with closing(connect(self.path)) as db:
            run2 = PalletRun(db, self.plan["forklift_loads_kg"], None)
            self.assertEqual(run2.run_id, 2)
            self.assertEqual([p["pallet_id"] for p in rows(db)], ["P-003", "P-004", "P-001", "P-002"])
            self.assertEqual([p["units"] for p in rows(db, 2)], [1, 1])
        self.assertEqual([p["units"] for p in rows(self.db, 1)], [8, 13])

    def test_mismatch_holds_only_one_pallet_until_reinspection(self):
        self.deliver("F1")
        self.deliver("F2")
        for label, count in (("P-002", 8), ("P-001", 7)):
            row = confirm(self.db, "P-001", "inspect", label=label, count=count)
            self.assertEqual((row["status"], row["remaining"]), ("hold", 8))
            with self.assertRaises(ValueError):
                confirm(self.db, "P-001", "unload", count=0)
        confirm(self.db, "P-002", "inspect", label="P-002", count=13)
        confirm(self.db, "P-002", "unload", count=3)
        self.assertEqual([p["status"] for p in rows(self.db)], ["hold", "partial"])
        confirm(self.db, "P-001", "inspect", label="P-001", count=8)
        self.assertEqual([e["status"] for e in history(self.db, "P-001")][-3:], ["hold", "hold", "unloading"])

    def test_two_windows_and_repeated_remaining_count_do_not_double_decrement(self):
        self.deliver("F1")
        with closing(connect(self.path)) as operator:
            confirm(operator, "P-001", "inspect", label="P-001", count=8)
            first = confirm(operator, "P-001", "unload", count=3)
            again = confirm(self.db, "P-001", "unload", count=3)
            self.assertEqual(first, again)
            self.run1.refresh()
            self.assertEqual(self.run1.by_truck["F1"]["remaining"], 3)
            for count in (-1, 4, True, 2.5):
                with self.assertRaises(ValueError):
                    confirm(self.db, "P-001", "unload", count=count)
            with self.assertRaises(ValueError):
                confirm(operator, "P-001", "collect", label="P-001")
            self.assertEqual(confirm(operator, "P-001", "unload", count=0)["status"], "empty")
            with self.assertRaises(ValueError):
                confirm(operator, "P-001", "collect", label="P-002")
            confirm(operator, "P-001", "collect", label="P-001")
        with closing(connect(self.path)) as reader:
            self.assertEqual(rows(reader)[0]["status"], "collected")
            self.assertEqual([e["remaining"] for e in history(reader, "P-001")
                              if e["action"] == "unload"], [3, 0])
            json.dumps(rows(reader), allow_nan=False)

    def test_unfinished_return_or_fault_does_not_allow_inspection(self):
        self.run1.transition("F1", "return", 12.)
        self.run1.transition("F2", "pallet_missing", 0.)
        for pid in ("P-001", "P-002"):
            with self.assertRaises(ValueError):
                confirm(self.db, pid, "inspect", label=pid, count=8)
        self.run1.finish("cancelled", {"F1": SimpleNamespace(phase="return", unloaded=True),
                                       "F2": SimpleNamespace(phase="ready", unloaded=False)}, 13.)
        self.assertEqual([p["status"] for p in rows(self.db)], ["review", "review"])
        self.assertEqual(rows(self.db)[1]["action"], "pallet_missing")

    def test_interrupted_peer_keeps_delivered_pallet_and_manual_progress(self):
        self.deliver("F1")
        confirm(self.db, "P-001", "inspect", label="P-001", count=8)
        confirm(self.db, "P-001", "unload", count=5)
        trucks = {"F1": SimpleNamespace(phase="done", unloaded=True, settled=lambda: True),
                  "F2": SimpleNamespace(phase="carry", unloaded=False)}
        self.run1.finish("timeout", trucks, 14.)
        self.assertEqual([(r["status"], r["remaining"]) for r in rows(self.db)],
                         [("partial", 5), ("interrupted", 13)])
        self.assertEqual(rows(self.db)[0]["result"], "timeout")
        self.assertEqual(history(self.db, "P-002")[-1]["sim_s"], 14.)
