import math
import sys
import unittest
from itertools import combinations
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from packing import (
    BOX_HALF,
    CAGE_CAPACITY,
    GAP,
    LONG_PITCH,
    PALLET_CAPACITY,
    SHORT_PITCH,
    available_slot,
    load_plan,
    packed_load_fits,
)


class PackingTest(unittest.TestCase):
    def test_close_rotated_cartons_after_tow_have_separate_footprints(self):
        import mujoco
        from fleet_scene import build_fleet
        poses = [(-.194353, -.060380, 1.561092), (-.045750, -.060463, 1.574089),
                 (-.185404, -.073219, 1.580948), (-.054929, -.070130, 1.575089)]
        stock = [dict(id=i, sku="SUPPLIES" if i == 1 else "PARTS", sector=None, slot=None, pallet_slot=i,
                      packing_count=4, packing_version=1, packed_pose=p) for i, p in enumerate(poses, 1)]
        m = build_fleet(stock, cart_at_dock=True)
        d = mujoco.MjData(m)
        deck = m.geom("pallet_deck").id
        geoms = [(i // 2, m.geom(f"unit{i + 1}").id) for i in range(4)]
        mujoco.mj_step(m, d, nstep=500)
        mujoco.mj_forward(m, d)
        self.assertTrue(packed_load_fits(m, d, deck, geoms, (.48, .38)))
        d.joint(m.body("unit4").jntadr[0]).qpos[0] -= .002
        mujoco.mj_forward(m, d)
        self.assertFalse(packed_load_fits(m, d, deck, geoms, (.48, .38)))

    def test_every_supported_order_fits_with_clearance_and_a_lower_carton(self):
        for cage, maximum in ((False, PALLET_CAPACITY), (True, CAGE_CAPACITY)):
            dx, dy = reversed(BOX_HALF) if cage else BOX_HALF
            for count in range(1, maximum + 1):
                with self.subTest(cage=cage, count=count):
                    plan = load_plan(count, cage=cage)
                    self.assertEqual(len(plan), count)
                    for i, s in enumerate(plan):
                        self.assertLessEqual(abs(s.x) + dx, 0.48 if cage else 0.50)
                        self.assertLessEqual(abs(s.y) + dy, 0.38 if cage else 0.40)
                        if s.layer:
                            self.assertLess(s.below, i)
                            b = plan[s.below]
                            self.assertEqual((s.x, s.y, s.layer), (b.x, b.y, b.layer + 1))
                    for a, b in combinations(plan, 2):
                        if a.layer == b.layer:
                            self.assertGreaterEqual(
                                max(abs(a.x - b.x) - 2 * dx, abs(a.y - b.y) - 2 * dy), GAP - 1e-9
                            )
            with self.assertRaises(ValueError):
                load_plan(maximum + 1, cage=cage)

    def test_backfill_uses_three_rows_and_preserves_saved_layout(self):
        from fleet_cargo import cage_plan, MIXED_VERSION
        order = {"LONG_BOX": 3, "ROLL_TRAY": 1, "BARE_ROLL": 6, "PARTS": 1}
        with self.assertRaises(ValueError):
            cage_plan(order, 2)
        slots = cage_plan(order, MIXED_VERSION)
        self.assertEqual(len(slots), 11)
        self.assertEqual([s.row for s in slots if s.sku == "PARTS"], [0])
        self.assertAlmostEqual((slots[0].y + .11) - (slots[-1].y - .105), .68)

    def test_two_robots_finish_the_rear_row_before_reserving_the_next(self):
        plan = load_plan(32, cage=True)
        self.assertEqual(len({s.x for s in plan}), 4)
        self.assertEqual(len({s.y for s in plan}), 4)
        self.assertGreater(plan[0].y, plan[-1].y)
        self.assertEqual(available_slot(plan, {}, {0}), 1)
        self.assertIsNone(available_slot(plan, {0, 1}, {2, 3}))
        self.assertIsNone(available_slot(plan, {0, 1, 2, 3}, {4, 5, 6, 7}))
        self.assertEqual(available_slot(plan, set(range(8)), set()), 8)

    def test_small_orders_close_the_gap_and_legacy_slots_keep_their_coordinates(self):
        for cage, old_pitch in ((True, 0.28), (False, 0.40)):
            plan = load_plan(4, cage=cage)
            pitch = SHORT_PITCH if cage else LONG_PITCH
            self.assertAlmostEqual(abs(plan[0].x - plan[1].x), pitch)
            self.assertLess(pitch, old_pitch)
            self.assertEqual([s.below for s in plan], [None, None, 0, 1])
        old = load_plan(4, cage=True, legacy=True)
        self.assertEqual([(s.x, s.y) for s in old], [(-0.26, -0.05), (0.02, -0.05)] * 2)

    def test_resume_uses_saved_count_position_and_rotation(self):
        import mujoco
        from fleet_scene import build_fleet
        from l_cart import DOCK, STATIONS

        plan = load_plan(24, cage=True)
        staged = []
        for i in range(5):
            staged.append(
                {
                    "id": i + 1,
                    "sku": "PARTS",
                    "sector": None,
                    "slot": None,
                    "pallet_slot": i + 1,
                    "packing_count": 24,
                    "packing_version": 1,
                    "packed_pose": [plan[i].x + 0.004, plan[i].y, math.pi / 2],
                }
            )
        model = build_fleet(staged, cart_station="holding")
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        p = data.geom("unit5")
        self.assertAlmostEqual(p.xpos[0], STATIONS["holding"] + plan[4].x + 0.004)
        self.assertAlmostEqual(p.xpos[1], DOCK[1] + plan[4].y)
        self.assertAlmostEqual(p.xpos[2] - data.geom("unit1").xpos[2], 0.06)
        self.assertAlmostEqual(p.xmat[3], 1.0)

    def test_measured_cartons_must_be_inside_the_walls_and_separate_on_each_layer(self):
        import mujoco
        from fleet_scene import build_fleet

        stock = [
            {
                "id": i,
                "sku": "PARTS",
                "sector": None,
                "slot": None,
                "pallet_slot": i,
                "packing_count": 32,
                "packing_version": 1,
            }
            for i in range(1, 33)
        ]
        plan = load_plan(32, cage=True)
        model = build_fleet(stock)
        data = mujoco.MjData(model)
        deck = model.geom("pallet_deck").id
        contents = [(s.layer, model.geom(f"unit{i}").id) for i, s in enumerate(plan, 1)]

        def fits():
            mujoco.mj_forward(model, data)
            return packed_load_fits(model, data, deck, contents, (0.48, 0.38))

        self.assertTrue(fits())
        pos = data.joint(model.body("unit1").jntadr[0]).qpos
        pos[0] += 0.04
        self.assertFalse(fits())
        pos[0] -= 0.04
        pos[1] += 0.18
        self.assertFalse(fits())

    def test_order_input_and_receipts_use_the_same_slot_capacity(self):
        import json
        import tempfile

        from pallet_order import load_order
        from sector_stock import verify_receipts

        day = "2027-03-03"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "order.json"

            def order(qty):
                path.write_text(json.dumps({"orders": [{"ship_date": day, "items": {"PARTS": qty}}]}))
                return load_order(path, day, demo_stock=False)

            self.assertEqual(order(32), {"PARTS": 32})
            with self.assertRaisesRegex(ValueError, "32"):
                order(33)
        plan = load_plan(32, cage=True)
        item = {"id": 32, "sku": "PARTS", "sector": "1-R-1-1"}
        receipt = {"unit": 32, "robot": "R1", "tag": "1-R-1-1", "scanned_sku": "PARTS", "pallet_slot": 32}
        staged = [{"pallet_slot": i} for i in range(1, 32)]
        self.assertEqual(
            verify_receipts([receipt], [item], staged, {32: item}, set(), True, plan), {"PARTS": 1}
        )
        with self.assertRaises(ValueError):
            verify_receipts(
                [receipt],
                [item],
                [u for u in staged if u["pallet_slot"] != 28],
                {32: item},
                set(),
                True,
                plan,
            )
