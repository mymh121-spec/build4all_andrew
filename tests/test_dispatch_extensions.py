import json
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from fleet_cargo import PRODUCTS, split_carts
from sector_stock import connect, setup, product_catalog, register_product, run_orders


class DispatchExtensionsTest(unittest.TestCase):
    def test_overflow_uses_dimensions_and_number_of_units(self):
        self.assertEqual(split_carts({"PARTS": 33}), [{"PARTS": 32}, {"PARTS": 1}])
        self.assertEqual(split_carts({"ROLL_TRAY": 10}), [{"ROLL_TRAY": 9}, {"ROLL_TRAY": 1}])
        self.assertEqual(split_carts({"LONG_BOX": 3, "ROLL_TRAY": 1, "BARE_ROLL": 6, "PARTS": 1}),
                         [{"LONG_BOX": 3, "ROLL_TRAY": 1, "BARE_ROLL": 6, "PARTS": 1}])

    def test_held_orders_on_two_dates_have_distinct_cart_numbers(self):
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.row_factory = sqlite3.Row
        with db:
            setup(db)
        def no_stock(*args):
            self.fail("Empty shelves should not start a physical pick")

        for day in ("2027-03-12", "2027-03-13"):
            run_orders(db, {(day, "B"): {"ROLL_TRAY": 10}}, no_stock, lambda *_: None,
                       include_deferred=False, by_destination=True, numbered=True)
        self.assertEqual([tuple(r) for r in db.execute("SELECT cart_no,missing FROM deferred_picks ORDER BY cart_no")],
                         [(1, 9), (2, 1), (3, 9), (4, 1)])

    def test_custom_box_partial_cage_reopen_and_second_cage(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            path = directory / "stock.db"
            stock = [sys.executable, "-X", "utf8", str(ROOT / "twin/sector_stock.py"), "--db", str(path)]
            descriptor = ROOT / "examples/cargo/TEA_BOX.json"
            spec = json.loads(descriptor.read_text(encoding="utf8"))
            for args in (["init"], ["register", str(descriptor)], ["put", "1-R-2-1", "TEA_BOX", "1"]):
                subprocess.run(stock + args, check=True, capture_output=True)
            with closing(connect(path)) as db:
                with self.assertRaises(ValueError):
                    register_product(db, {**spec, "sku": "OTHER_BOX"})
                self.assertIn("TEA_BOX", product_catalog(db))
                self.assertNotIn("TEA_BOX", PRODUCTS)
            orders = directory / "orders.json"
            orders.write_text(json.dumps({"orders":[{"ship_date":"2027-03-12", "destination":"B",
                                                       "items":{"TEA_BOX":3}}]}), encoding="utf8")
            cmd = [sys.executable, "-u", "-X", "faulthandler", "-X", "utf8", str(ROOT / "twin/run_warehouse.py"), "--pick-orders", str(orders),
                   "--stock-db", str(path), "--cart-limit", "2"]
            def ship():
                result = subprocess.run(cmd, capture_output=True, timeout=600)
                rows = [json.loads(x) for x in result.stdout.splitlines()]
                final = [r for r in rows if "pallet" in r and r.get("cart_id")]
                self.assertTrue(final, (result.returncode, result.stderr, rows[-2:]))
                return result.returncode, final

            status, first = ship()
            self.assertEqual(status, 1, first)
            self.assertEqual([(r["cart_id"],r["result"]) for r in first],
                             [("B-01","partial"), ("B-02","needs_review")])
            self.assertEqual(first[0]["cart"]["station"], "holding")
            subprocess.run(stock + ["put", "3-R-2-1", "TEA_BOX", "2"], check=True, capture_output=True)
            status, final = ship()
            self.assertEqual(status, 0, final)
            self.assertEqual([r["verified_packages"] for r in final], [2, 1])
            self.assertTrue(all(r["cart"]["station"]=="outbound" and r["cart"]["doors_locked"] for r in final))
            self.assertTrue(all(r["robot_contacts"] == 0 for r in final))
            status, repeat = ship()
            self.assertEqual([r["result"] for r in repeat], ["already_dispatched"]*2)
            with closing(sqlite3.connect(path)) as db:
                self.assertEqual(db.execute("SELECT cart_no,count(*),count(DISTINCT unit) FROM movements WHERE action='ship' GROUP BY cart_no").fetchall(),
                                 [(1,2,2),(2,1,1)])
                self.assertEqual(db.execute("SELECT DISTINCT scanned_cart,scanned_sku,scanned_cart_id FROM movements WHERE action='ship'").fetchall(),
                                 [("B","TEA_BOX","B-01"), ("B","TEA_BOX","B-02")])
                self.assertEqual(db.execute("SELECT COUNT(*) FROM deferred_picks").fetchone()[0], 0)
