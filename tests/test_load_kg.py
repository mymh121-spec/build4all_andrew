"""Operator load limits, persisted plans and the physical load at the dock."""
import json
import sqlite3
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from fleet import run
from fleet_cargo import cage_plan, packing_version, payload_kg, split_carts
from fleet_scene import build_fleet
from pallet_order import load_order_sheet
from sector_stock import run_orders, setup
from simulation import supported_kg


class LoadTest(unittest.TestCase):
    def test_packing_checks_quantity_and_mass(self):
        order = {"PARTS": 1, "SUPPLIES": 2}
        self.assertEqual(split_carts(order), [order])
        parts = split_carts(order, max_load_kg=.4)
        self.assertEqual([payload_kg(p) for p in parts], [.4, .16])
        self.assertEqual(len(split_carts(order, limit=1, max_load_kg=.4)), 3)
        rolls = {"ROLL_TRAY": 1, "BARE_ROLL": 1}
        self.assertEqual(payload_kg(rolls), .33)
        self.assertEqual(split_carts(rolls, max_load_kg=.33), [rolls])
        for cap in (0, -1, True, "0.4", float("inf"), float("nan"), .239):
            with self.subTest(cap=cap), self.assertRaisesRegex(ValueError, "kg"):
                split_carts(order, max_load_kg=cap)

    def test_use_stricter_cap_and_validate_combined_daily_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "orders.json"
            row = {"ship_date": "2027-03-03", "items": {"PARTS": 1}}
            path.write_text(json.dumps({"max_load_kg": .48, "orders": [row, row]}), encoding="utf8")
            orders, cap = load_order_sheet(path, max_load_kg=.5)
            self.assertEqual((orders, cap), ({"2027-03-03": {"PARTS": 2}}, .48))
            with self.assertRaisesRegex(ValueError, "0.48 kg"):
                load_order_sheet(path, max_load_kg=.4)
            _, cap = load_order_sheet(path, by_destination=True, max_load_kg=.4)
            self.assertEqual(cap, .4)

    def test_retry_keeps_cart_ids_and_never_loosens_saved_cap(self):
        order = {("2027-03-03", "A"): {"PARTS": 1, "SUPPLIES": 2}}
        with closing(sqlite3.connect(":memory:")) as db:
            db.row_factory = sqlite3.Row
            with db:
                setup(db)

            def queue(orders, limit):
                return run_orders(db, orders, self.fail, lambda *_: None, by_destination=True,
                                  numbered=True, include_deferred=True, max_load_kg=limit)

            def stored():
                rows = db.execute("SELECT cart_no, result FROM dispatches ORDER BY cart_no")
                return [(n, json.loads(r)["planned_load_kg"], json.loads(r)["max_load_kg"]) for n, r in rows]

            self.assertFalse(queue(order, .41))
            self.assertFalse(queue(order, .4))
            expected = [(1, .4, .4), (2, .16, .4)]
            self.assertEqual(stored(), expected)
            self.assertFalse(queue(order, .8))
            self.assertEqual(stored(), expected)
            with self.assertRaisesRegex(ValueError, "A-01"):
                queue({("2027-03-04", "B"): {"SUPPLIES": 1}}, .3)
            self.assertEqual(stored(), expected)

    def test_conversion_uses_model_gravity(self):
        self.assertEqual(supported_kg(4, -10), .4)
        self.assertIsNone(supported_kg(4, 0))

    def test_measured_overload_within_ten_percent_stops_before_towing(self):
        order = {"PARTS": 1, "SUPPLIES": 1}
        staged = [dict(id=i, sku=sku, sector=None, slot=None, pallet_slot=i, cart_destination="A",
                       cart_no=0, packing_order=order, packing_version=packing_version(order), packing_count=2)
                  for i, sku in enumerate(order, 1)]
        model = build_fleet(staged, cart_station="P-01", order=order)
        data = mujoco.MjData(model)
        model.body("unit2").mass[0] = .190
        mujoco.mj_setConst(model, data)
        mujoco.mj_step(model, data, nstep=500)
        mujoco.mj_forward(model, data)
        report, _ = run(model, data, [], .02, stock=staged, order=order, max_load_kg=.4, on_log=lambda _: None)
        self.assertTrue(report["load_limit_exceeded"])
        self.assertEqual(report["result"], "unstable_load")
        self.assertEqual(report["cart"]["moves"], [])
        self.assertEqual(report["expected_load_kg"], .4)
        self.assertAlmostEqual(report["pallet_load_kg"], .43, delta=.001)

    def test_small_discrepancies_must_stop_before_towing(self):
        # All three discrepancies fall inside the total force check's 10% tolerance.
        for sku, count, unrecorded, removed, expected, actual in (
            ("PARTS", 12, 5, None, 2.64, 2.88),
            ("PARTS", 12, None, "unit5", 2.88, 2.64),
            ("ROLL_TRAY", 6, None, "unit1_contents", 1.32, 1.21),
        ):
            with self.subTest(sku=sku, unrecorded=unrecorded, removed=removed):
                order = {sku: count}
                version = packing_version(order)
                plan = cage_plan(order, version)
                staged = [dict(id=i, sku=sku, sector=None, slot=None, pallet_slot=i, cart_destination="A",
                               cart_no=0, packing_order=order, packing_version=version, packing_count=len(plan))
                          for i in range(1, count + 1)]
                model = build_fleet(staged, cart_station="P-01", order=order)
                data = mujoco.MjData(model)
                if removed:
                    data.joint(model.body(removed).jntadr[0]).qpos[:3] = [13, -4, .1]
                mujoco.mj_step(model, data, nstep=500)
                mujoco.mj_forward(model, data)
                listed = [u for u in staged if u["id"] != unrecorded]
                report, _ = run(model, data, [], .02, stock=listed, order=order, on_log=lambda _: None)
                self.assertEqual(report["result"], "unstable_load")
                self.assertEqual(report["cart"]["moves"], [])
                self.assertEqual(report["expected_load_kg"], expected)
                self.assertAlmostEqual(report["pallet_load_kg"], actual, delta=.001)
