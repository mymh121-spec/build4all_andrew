import json
import os
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))

import pallets
from control_pc import execute, load_plan, SAMPLE
from l_cart import CART_EYE_X, STATIONS
from outbound import Blocked, Yard
from dock import settings, Trip
from folding import nested_length, operate


class YardTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "pc.sqlite"
        self.db = pallets.connect(self.path)
        self.addCleanup(self.db.close)
        self.yard = Yard(self.db)
        self.plan = load_plan(SAMPLE)

    def run_mode(self, mode, route="A", **dock):
        return execute({**self.plan, "destination": route, "dock": dock}, dock=mode, pallet_db=self.path)

    def test_aisle_spacing_and_independent_queues(self):
        xs = sorted(STATIONS.values())
        for a, b in zip(xs, xs[1:]):
            self.assertGreater(b - a, CART_EYE_X + .016 + .53)
        a = self.yard.reserve("A", "cart", local=True)
        other = pallets.connect(self.path)
        self.addCleanup(other.close)
        y = Yard(other)
        a2 = y.reserve("A", "cart", local=True)
        self.assertEqual([a["slot"], a2["slot"]], [1, 2])
        result = execute(load_plan(SAMPLE), pallet_db=self.path)
        self.assertEqual(result["result"], "waiting")
        self.assertEqual(pallets.rows(other), [])
        self.assertEqual(y.reserve("B", "cart", local=True)["slot"], 1)
        self.yard.release(a["id"], hold=True)
        self.assertEqual(y.snapshot()["free"], {"OUT-A": 1, "OUT-B": 1})
        self.assertEqual(y.snapshot()["hold"][0]["id"], a["id"])
        y.release(a2["id"])
        self.assertEqual(self.yard.reserve("B", "cart")["id"], a2["id"])

    def test_bad_receipt_or_unlocked_cart_cannot_enter_out(self):
        y = self.yard
        key = y.reserve("A", "cart", local=True)["id"]
        report = dict(result="passed", destination="A", outstanding={}, verified_packages=1,
                      load_limit_exceeded=False, cart=dict(station="outbound", coupled=False,
                      braked=True, doors_locked=True, moves=[{"packages": 1}]))
        with self.assertRaises(ValueError):
            y.stage_cart(key, report, [dict(unit=1, scanned_cart="B")])
        report["cart"]["doors_locked"] = False
        with self.assertRaises(ValueError):
            y.stage_cart(key, report, [dict(unit=1, scanned_cart="A")])
        with self.assertRaises(ValueError):
            y.stage_pallet(key, "A", 2, 3.)
        with self.assertRaises(Blocked):
            y.reserve("B", "pallet")
        self.assertEqual(y.asset(key)["state"], "reserved")

    def test_five_cart_pack_and_interlocks(self):
        for count in (1, 2, 5):
            folded = operate(count)
            opened = operate(count, deploy=True)
            self.assertFalse(folded["deck_locked"])
            self.assertTrue(opened["deck_locked"])
            self.assertEqual(folded["contacts"] + opened["contacts"], 0)
            self.assertGreater(opened["samples"], 300)
        self.assertEqual(nested_length(5), 1.74)
        for params in ({"units": 1}, {"braked": False}):
            with self.assertRaises(ValueError):
                operate(2, **params)
        for n in (0, True, 6):
            with self.assertRaises(ValueError):
                nested_length(n)

    def test_empty_bundles_and_pallets_unload_once(self):
        self.assertEqual(self.run_mode("stage-cart")["result"], "waiting")
        self.assertEqual(self.run_mode("stage-pallet")["result"], "waiting")
        r = self.run_mode("receive")
        self.assertEqual(r["result"], "passed")
        self.assertEqual(r["yard"]["empty"], {"cart": 5, "pallet": 2})
        self.assertEqual(r["trip"]["state"], "departed")
        self.assertEqual(r["trip"]["unloading"]["contacts"], 0)
        self.assertEqual(len(set(r["trip"]["returns"])), 7)
        for i in range(2):
            cart = self.yard.reserve("A", "cart")
            self.assertEqual(cart["state"], "reserved_folded")
            with self.assertRaises(Blocked):
                self.yard.reserve("B", "cart")
            self.assertEqual(self.yard.deploy(cart["id"])["count"], 5-i)
            with self.assertRaises(ValueError):
                self.yard.deploy(cart["id"])
        self.assertEqual(self.yard.snapshot()["empty"]["cart"], 3)

    def test_two_slot_reservation_is_atomic(self):
        self.run_mode("receive", return_carts=1, return_pallets=0)
        with self.assertRaises(Blocked):
            self.yard.reserve_pair("A")
        self.assertEqual(self.yard.queue("A"), [])
        self.assertEqual(self.yard.snapshot()["empty"]["cart"], 1)

    def test_wrong_destination_and_late_truck_keep_out(self):
        self.run_mode("receive", return_carts=0, return_pallets=3)
        for route in ("A", "A", "B"):
            self.assertEqual(self.run_mode("stage-pallet", route)["result"], "passed")
        self.assertEqual(self.run_mode("stage-pallet")["result"], "waiting")
        with self.assertRaises(ValueError):
            self.run_mode("dispatch", truck="TRUCK-02")
        b = self.run_mode("dispatch", "B")
        self.assertEqual([i["route"] for i in b["trip"]["shipment"]], ["B"])
        self.assertEqual(b["yard"]["free"], {"OUT-A": 0, "OUT-B": 2})
        self.assertEqual(self.run_mode("dispatch", "B")["result"], "waiting")
        self.assertEqual(self.run_mode("dispatch", limit_kg=57.9)["result"], "waiting")
        a = self.run_mode("dispatch", limit_kg=58)
        self.assertEqual(a["trip"]["shipped_kg"], 58)
        self.assertEqual(len(a["trip"]["waiting"]), 1)
        self.assertEqual(a["yard"]["free"]["OUT-A"], 1)
        self.assertEqual(self.run_mode("dispatch")["yard"]["free"]["OUT-A"], 2)
        self.assertEqual(self.db.execute("SELECT COUNT(*) FROM yard_event WHERE action='shipped'").fetchone()[0], 3)

    def test_single_dock_and_cancelled_load_restore_queue(self):
        self.run_mode("receive", return_carts=0)
        self.run_mode("stage-pallet")
        before = self.yard.queue("A")
        with Trip(self.yard, "A", settings(self.plan)):
            self.assertEqual(self.run_mode("dispatch", "B")["result"], "waiting")
        with patch("dock.transfer", side_effect=InterruptedError("stop")):
            failed = self.run_mode("dispatch")
        self.assertEqual(failed["result"], "cancelled")
        self.assertEqual(failed["yard"]["dock"], [])
        self.assertEqual(self.yard.queue("A"), before)
        self.assertEqual(self.run_mode("dispatch")["result"], "passed")
        self.assertEqual(self.run_mode("dispatch")["result"], "waiting")

    def test_limits_and_pick_timeout(self):
        for change in (dict(return_carts=6), dict(limit_kg=float("nan")),
                       dict(outbound_pallet_kg=-1), dict(return_pallets=True)):
            with self.assertRaises(ValueError):
                self.run_mode("receive", **change)
        self.assertEqual(self.run_mode("receive", limit_kg=74)["result"], "waiting")
        self.assertEqual(self.run_mode("cycle", limit_kg=60)["result"], "waiting")
        self.assertEqual(self.yard.snapshot()["empty"], {"cart": 0, "pallet": 0})
        stopped = execute(self.plan, dock="cycle", timeout=.05, pallet_db=self.path)
        self.assertEqual(stopped["result"], "timeout")
        self.assertEqual(stopped["yard"]["free"]["OUT-A"], 2)
        self.assertEqual(stopped["trip"]["state"], "cancelled")
        self.assertEqual(len(stopped["yard"]["hold"]), 1)
        self.assertEqual(self.run_mode("dispatch")["result"], "waiting")

    @unittest.skipUnless(os.environ.get("LONG_FLEET_TESTS"), "full nested cart, robots and truck")
    def test_b_cycle_while_a_is_full(self):
        self.run_mode("receive", return_carts=0)
        self.run_mode("stage-pallet")
        self.run_mode("stage-pallet")
        report = self.run_mode("cycle", "B")
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["result"], "passed", report)
        self.assertEqual(report["robot_contacts"], 0)
        self.assertIsNone(report["control_pc"]["unexpected_contact"])
        self.assertEqual(report["yard"]["free"], {"OUT-A": 0, "OUT-B": 2})
        self.assertEqual(report["yard"]["empty"], {"cart": 4, "pallet": 1})
        self.assertEqual([m["to"] for m in report["cart"]["moves"]], ["P-01", "outbound"])
        self.assertEqual([r["scanned_cart"] for r in report["receipts"]], ["B", "B"])
        trip = report["trip"]
        self.assertEqual(trip["state"], "departed")
        self.assertEqual(report["control_pc"]["out"]["state"], "shipped")
        self.assertEqual(report["outbound_pallet"]["state"], "shipped")
        self.assertEqual(trip["loading"]["contacts"], 0)
        self.assertEqual(trip["shipped_kg"], 66.07)
        self.assertEqual([r["kind"] for r in trip["shipment"]], ["cart", "pallet"])
        for row in trip["shipment"]:
            self.assertIn(row["asset_id"], trip["returns"])
            events = [e[0] for e in self.db.execute(
                "SELECT action FROM yard_event WHERE asset=? ORDER BY seq", (row["id"],))]
            self.assertEqual(events[-4:], ["staged", "loading", "loaded", "shipped"])
