import math
import sqlite3
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from fleet import run, seated, weighing_deck
from fleet_cargo import MIXED_VERSION, PRODUCTS, cage_plan, next_pick
from fleet_scene import build_fleet
from pallet_order import load_orders
from roll_handling import ROLL_Y, inside_tray
from sector_stock import connect, dispatch, pallet_units, put, setup


class MixedCargoTest(unittest.TestCase):
    def test_roll_settles_on_deck_at_measured_release_offset(self):
        order = {"BARE_ROLL": 1}
        slot, = cage_plan(order, MIXED_VERSION)
        u = dict(id=1, sku="BARE_ROLL", sector=None, slot=None, pallet_slot=1,
                 packing_order=order, packing_version=MIXED_VERSION,
                 packed_pose=[slot.x + .005, slot.y - .014, math.pi / 2])
        m = build_fleet([u], cart_at_dock=True, order=order)
        d = mujoco.MjData(m)
        d.joint(m.body("unit1").jntadr[0]).qpos[2] += .012
        mujoco.mj_step(m, d, nstep=500)
        mujoco.mj_forward(m, d)
        g, deck = m.geom("unit1").id, m.geom("pallet_deck").id
        self.assertTrue(seated(m, d, g, deck, d.geom_xpos[deck, :2] + [slot.x, slot.y]))
        supports = {i for i in range(m.ngeom) if m.geom(i).name.startswith("cart_cradle_")} | {deck}
        self.assertAlmostEqual(weighing_deck(m, d, supports, {g}), .11 * 9.81, delta=.02)

    def test_one_disabled_jaw_prevents_lifting(self):
        u = dict(id=1, sku="BARE_ROLL", sector="1-R-2-1", slot=1)
        m = build_fleet([u], cart_at_dock=True, order={"BARE_ROLL": 1})
        m.actuator_forcerange[m.actuator("R1_jaw_right").id] = [0, 0]
        events = []
        report, receipts = run(m, mujoco.MjData(m), [u], 100, stock=[u], on_log=events.append)
        self.assertEqual((report["result"], receipts), ("jaw_contact_missing", []))
        self.assertNotIn("raise_item", [e["phase"] for e in events])

    def test_reopen_partial_tray_and_place_missing_box_in_reserved_slot(self):
        day, order = "2027-03-05", {"LONG_BOX": 1, "ROLL_TRAY": 1}
        pose = [.001, ROLL_Y, .030, 1, 0, 0, 0]
        def simulate(stock, tasks):
            u, = tasks
            index = 1 if u["sku"] == "LONG_BOX" else 2
            report = {"result": "passed" if index == 1 else "partial",
                      "roll_poses": {"2": pose}, "packing_version": MIXED_VERSION}
            return report, [dict(unit=u["id"], robot="R1", tag=u["sector"], scanned_sku=u["sku"],
                                 pallet_slot=index, scanned_cart="B")]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "stock.sqlite3"
            with closing(connect(path, create=True)) as db:
                with db:
                    setup(db)
                    put(db, "2-R-2-1", "ROLL_TRAY", 1)
                first = dispatch(db, day, order, simulate, destination="B")
                self.assertEqual(first["outstanding"], {"LONG_BOX": 1})
            with closing(connect(path)) as db:
                tray, = pallet_units(db, day, "B")
                self.assertEqual((tray["pallet_slot"], tray["roll_pose"]), (2, pose))
                m = build_fleet([tray], cart_station="holding", cart_destination="B", order=order)
                d = mujoco.MjData(m)
                mujoco.mj_forward(m, d)
                self.assertTrue(inside_tray(d, "unit1"))
                with db:
                    put(db, "1-R-2-1", "LONG_BOX", 1)
                final = dispatch(db, day, order, simulate, destination="B")
                self.assertEqual((final["result"], final["verified_packages"]), ("passed", 2))
                self.assertEqual([u["sku"] for u in pallet_units(db, day, "B")], ["LONG_BOX", "ROLL_TRAY"])

    def test_displaced_contents_stop_tray_before_receipt(self):
        u = dict(id=1, sku="ROLL_TRAY", sector="1-R-2-1", slot=1)
        m = build_fleet([u], cart_at_dock=True, order={"ROLL_TRAY": 1})
        d = mujoco.MjData(m)
        displaced = False
        def move_contents(data, robots):
            nonlocal displaced
            if not displaced and robots[0].phase == "raise_item":
                joint = m.body("unit1_contents").jntadr[0]
                data.joint(joint).qpos[0] += .12
                displaced = True
        r, receipts = run(m, d, [u], 140, stock=[u], on_log=lambda _: None, on_frame=move_contents)
        self.assertTrue(displaced)
        self.assertEqual((r["result"], receipts), ("roll_left_tray", []))

    def test_tray_with_other_product_label_is_quarantined(self):
        u = dict(id=1, sku="ROLL_TRAY", sector="1-R-2-1", slot=1)
        m = build_fleet([u], cart_at_dock=True)
        m.geom_matid[m.geom("unit1_label").id] = m.material("label_SUPPLIES").id
        rows = []
        report, receipts = run(m, mujoco.MjData(m), [u], 53, stock=[u], on_log=rows.append)
        self.assertFalse(receipts)
        self.assertEqual(report["misplacements"][0]["scanned_sku"], "SUPPLIES")
        self.assertNotIn("engage", [r["phase"] for r in rows])

    def test_manifest_reserves_floor_for_cylinders_and_bounds_stack_load(self):
        order = {"BARE_ROLL": 2, "LONG_BOX": 3, "ROLL_TRAY": 2, "SUPPLIES": 1}
        plan = cage_plan(order, MIXED_VERSION)
        self.assertEqual(plan, cage_plan(dict(reversed(list(order.items()))), MIXED_VERSION))
        self.assertEqual(len(plan), 8)
        for slot in plan:
            item = PRODUCTS[slot.sku]
            self.assertLessEqual(abs(slot.x) + item.width/2, .48)
            self.assertLessEqual(abs(slot.y) + item.length/2, .38)
            if slot.below is not None:
                self.assertEqual(plan[slot.below].sku, slot.sku)
                self.assertGreaterEqual(item.top_load, item.mass)
            if item.handling != "box":
                self.assertIsNone(slot.below)
        with self.assertRaisesRegex(ValueError, "공간"):
            cage_plan({"ROLL_TRAY": 32}, MIXED_VERSION)
        stock = [dict(sku="BARE_ROLL")]
        index, unit = next_pick(plan, {}, set(), stock, None)
        self.assertEqual(unit, stock[0])
        self.assertEqual(plan[index].sku, "BARE_ROLL")

    def test_nearest_mixed_pick_respects_stack_and_other_robot(self):
        plan = cage_plan({"LONG_BOX": 2, "ROLL_TRAY": 1}, MIXED_VERSION)
        near_tray = [{"sku": "ROLL_TRAY"}, {"sku": "LONG_BOX"}]
        args = (plan, {}, set(), near_tray, None)
        self.assertEqual(next_pick(*args)[1], near_tray[1])
        tray_slot, unit = next_pick(*args, prefer_pending_order=True)
        self.assertEqual(unit, near_tray[0])
        index, unit = next_pick(plan, {}, {tray_slot}, near_tray, None, prefer_pending_order=True)
        self.assertEqual(unit, near_tray[1])
        self.assertEqual(plan[index].layer, 0)
        self.assertEqual(next_pick(plan, {}, {index, tray_slot}, near_tray, None, prefer_pending_order=True),
                         (None, None))

    def test_mixed_order_through_inventory_and_dispatch(self):
        ((day, destination), order), = load_orders(ROOT / "examples/mixed-cargo.json", by_destination=True).items()
        with closing(sqlite3.connect(":memory:")) as db:
            db.row_factory = sqlite3.Row
            with db:
                setup(db)
                put(db, "1-R-2-1", "LONG_BOX", 2)
                put(db, "2-R-2-1", "ROLL_TRAY", 1)
                put(db, "3-R-2-1", "BARE_ROLL", 1)
            def simulate(stock, tasks):
                m = build_fleet(stock, cart_destination=destination, order=order)
                self.assertFalse(any("unit4_grip" in m.equality(i).name for i in range(m.neq)))
                return run(m, mujoco.MjData(m), tasks, 950, stock=stock, order=order,
                           destination=destination, on_log=lambda e: None)
            r = dispatch(db, day, order, simulate, destination=destination)
            self.assertEqual(r["result"], "passed", r)
            self.assertEqual((r["verified_packages"], r["robot_contacts"], r["cart"]["station"]), (4, 0, "outbound"))
            self.assertAlmostEqual(r["expected_load_n"], r["pallet_load_n"], delta=.25)
            self.assertEqual(r["planned_load_kg"], .89)
            self.assertEqual(r["expected_load_kg"], .89)
            self.assertAlmostEqual(r["pallet_load_kg"], .89, delta=.002)
            self.assertTrue(all(v > .4 for v in r["jaw_contacts_n"]["4"]))
            self.assertEqual(len(r["roll_poses"]), 1)
            self.assertEqual({row[0] for row in db.execute("SELECT scanned_cart FROM movements WHERE action='ship'")}, {"B"})
            self.assertEqual({row[0] for row in db.execute("SELECT robot FROM movements WHERE action='ship'")}, {"R1", "R2"})
            staged = pallet_units(db, day, destination)
            self.assertEqual(sum(bool(u.get("roll_pose")) for u in staged), 1)
            self.assertEqual(dispatch(db, day, order, None, destination=destination)["result"], "already_dispatched")
