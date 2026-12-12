import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from pallet_order import build_cell, load_order, run

ORDERS = ROOT / "examples/pallet-orders.json"
DAY = "2027-03-03"


class ShippingTest(unittest.TestCase):
    def test_date_filter_and_duplicate_lines(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "주문표.json"
            path.write_text(
                json.dumps(
                    {
                        "orders": [
                            {"ship_date": DAY, "items": {"SUPPLIES": 1}},
                            {"ship_date": "2027-03-04", "items": {"PARTS": 3}},
                            {"ship_date": DAY, "items": {"SUPPLIES": 1, "PARTS": 1}},
                        ]
                    }
                ),
                encoding="utf-8-sig",
            )
            selected = load_order(path, DAY)
            self.assertEqual(list(selected.items()), [("PARTS", 1), ("SUPPLIES", 2)])
            self.assertEqual(load_order(path, "2027-03-04"), {"PARTS": 3})
            with self.assertRaisesRegex(ValueError, "no order"):
                load_order(path, "2027-03-05")

    def test_destination_orders_require_fleet_before_simulation(self):
        from pallet_order import load_orders
        path = ROOT / "examples/shipping-orders.json"
        orders = load_orders(path, by_destination=True)
        for day, route in orders:
            with self.subTest(destination=route):
                with self.assertRaisesRegex(ValueError, "--stock-db"):
                    load_order(path, day)
        self.assertEqual({route for _, route in orders}, {"A", "B"})

    def test_invalid_orders(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "order.json"
            for items in (
                {},
                {"PARTS": True},
                {"PARTS": -1},
                {"PARTS": 0},
                {"PARTS": 1.5},
                {"other": 1},
                {"PARTS": 4},
                {"PARTS": 3, "SUPPLIES": 4},
            ):
                with self.subTest(items=items):
                    path.write_text(json.dumps({"orders": [{"ship_date": DAY, "items": items}]}))
                    with self.assertRaises(ValueError):
                        load_order(path, DAY)

    def test_cli_verifies_both_layers_and_remaining_stock(self):
        proc = subprocess.run(
            [
                sys.executable,
                ROOT / "twin/run_warehouse.py",
                "--pick-orders",
                ORDERS,
                "--ship-date",
                DAY,
                "--max-load-kg",
                "0.8",
                "--rack-height-m",
                "2.5",
            ],
            capture_output=True,
            check=False,
            timeout=180,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        rows = list(map(json.loads, proc.stdout.splitlines()))
        final = rows[-1]
        self.assertEqual(final["result"], "passed")
        self.assertEqual(final["loaded"], {"PARTS": 2, "SUPPLIES": 2})
        self.assertEqual(final["remaining_stock"], {"PARTS": 1, "SUPPLIES": 1})
        self.assertAlmostEqual(final["pallet_load_n"], 7.848, delta=0.04)
        self.assertEqual(final["planned_load_kg"], .8)
        self.assertEqual(final["max_load_kg"], .8)
        self.assertEqual(final["expected_load_kg"], .8)
        self.assertAlmostEqual(final["pallet_load_kg"], .8, delta=.004)
        verified = [r for r in rows if r["result"] == "verified"]
        self.assertEqual([r["support"] for r in verified], ["pallet_deck", "pallet_deck", "PARTS_1", "PARTS_2"])
        self.assertEqual(len({r["unit"] for r in verified}), 4)

    def test_attached_package_is_not_counted_at_timeout(self):
        model = build_cell()
        rows = []
        self.assertFalse(run(model, mujoco.MjData(model), {"PARTS": 1}, DAY, 10, on_log=rows.append))
        self.assertEqual(rows[-1]["result"], "timeout")
        self.assertTrue(rows[-1]["attached"])
        self.assertEqual(rows[-1]["loaded"], {"PARTS": 0})

    def test_final_audit_rechecks_previously_loaded_package(self):
        model = build_cell()
        data, rows = mujoco.MjData(model), []
        displaced = False

        def move_first_package(state, phase, unit, index):
            nonlocal displaced
            if index == 1 and phase == "release" and not displaced:
                state.joint(model.body("PARTS_1").jntadr[0]).qpos[0] += 1.5
                displaced = True

        result = run(
            model, data, {"PARTS": 1, "SUPPLIES": 1}, DAY, 100, on_log=rows.append, on_frame=move_first_package
        )
        self.assertTrue(displaced)
        self.assertFalse(result)
        self.assertEqual(rows[-1]["result"], "unstable_load")
        self.assertEqual(rows[-1]["loaded"], {"PARTS": 0, "SUPPLIES": 1})
