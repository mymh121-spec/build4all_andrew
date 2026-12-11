import json
import math
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

import mujoco
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
from fleet import run
from fleet_scene import CartQRReader, build_fleet
from l_cart import CART_OFFSETS, DOCK, DOOR_OPEN, STATIONS
from pallet_order import load_orders
from sector_stock import SCHEMA, connect, dispatch, pallet_units, parked_cart_snapshot, run_orders, setup, snapshot


class CartRouteTest(unittest.TestCase):
    def test_rejects_multiple_unknown_and_distant_qr_codes(self):
        def image(payload, size):
            qr = cv2.QRCodeEncoder_create().encode(payload)
            qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
            return cv2.resize(qr, (size, size), interpolation=cv2.INTER_NEAREST)

        reader = CartQRReader()
        for labels, size in ((["CART:A", "CART:B"], 140), (["CART:C"], 140), (["CART:A"], 35)):
            frame = np.full((240, 320), 255, np.uint8)
            for i, label in enumerate(labels):
                x = 10 + 160*i
                frame[50:50+size, x:x+size] = image(label, size)
            self.assertIsNone(reader.read(cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB)))

    def test_both_robot_cameras_read_each_cage_at_outer_slots(self):
        for route, offset in CART_OFFSETS.items():
            model = build_fleet([], cart_at_dock=True, cart_destination=route)
            self.assertNotEqual(model.geom("cart_qr_A").bodyid, model.geom("cart_qr_B").bodyid)
            data = mujoco.MjData(model)
            for side in ("left", "right"):
                data.joint("door_" + side).qpos[0] = DOOR_OPEN
            reader = CartQRReader()
            with mujoco.Renderer(model, 240, 320) as camera:
                for robot in ("R1", "R2"):
                    pose = data.joint(robot + "_base_free").qpos
                    for x in (-.345, .105):
                        for yaw in (1.55, 1.59):
                            pose[:2] = (DOCK[0] + offset + x + .45, -.135)
                            pose[3:] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
                            mujoco.mj_forward(model, data)
                            camera.update_scene(data, camera=robot + "_cart_reader")
                            self.assertEqual(reader.read(camera.render()), route)
                    pose[:2] = (8.6, -3.5 if robot == "R1" else 3.5)

    def check_refusal(self, expected, obscure, unbrake=False, cart_no=0):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name) / "stock.sqlite3"
        db = sqlite3.connect(path)
        self.addCleanup(db.close)
        db.row_factory = sqlite3.Row
        setup(db, True)
        db.commit()
        before = snapshot(db)
        reads = []

        def simulate(stock, tasks):
            m = build_fleet(stock, cart_at_dock=True, cart_destination="A", cart_no=2 if cart_no else 0)
            data = mujoco.MjData(m)
            def observed(robot, frame, route):
                reads.append(route)
                if obscure:
                    m.geom_matid[m.geom("cart_qr_A").id] = -1
                if unbrake:
                    data.eq_active[m.equality("cart_brake_P-01").id] = 0
            return run(m, data, tasks, 450, on_log=lambda _: None, on_cart_scan=observed,
                       stock=stock, order={"PARTS": 1}, destination=expected, cart_no=cart_no)

        report = dispatch(db, "2027-03-03", {"PARTS": 1}, simulate, destination=expected, cart_no=cart_no)
        reason = "cart_brake_unsecured" if unbrake else "cart_qr_unreadable" if obscure else "cart_destination_mismatch"
        self.assertEqual(report["result"], reason, report)
        with closing(connect(path)) as reopened:
            refusal = reopened.execute("SELECT destination,reason,scanned_cart,expected_cart_id FROM load_refusals").fetchone()
            self.assertEqual(tuple(refusal), (expected, reason, reads[-1], report["refused_load"]["expected"]))
        self.assertEqual(reads, ["A", None] if obscure else ["A-02" if cart_no else "A"])
        self.assertTrue(report["refused_load"]["grip_engaged"])
        self.assertEqual(report["verified_packages"], 0)
        self.assertEqual(snapshot(db), before)
        self.assertEqual(db.execute("SELECT COUNT(*) FROM movements WHERE action='ship'").fetchone()[0], 0)

    def test_wrong_cart_keeps_grip_and_stock(self):
        self.check_refusal("B", False)

    def test_other_number_on_same_route_keeps_grip_and_stock(self):
        self.check_refusal("A", False, cart_no=1)

    def test_obscured_after_alignment_keeps_grip_and_stock(self):
        self.check_refusal("A", True)

    def test_unbraked_after_alignment_keeps_grip_and_stock(self):
        self.check_refusal("A", False, unbrake=True)

    def test_same_date_destinations_and_deferred_are_independent(self):
        day = "2027-03-03"
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "orders.json"
            path.write_text(json.dumps({"orders": [
                {"ship_date": day, "items": {"PARTS": 1}},
                {"ship_date": day, "destination": "B", "items": {"PARTS": 3}}
            ]}))
            orders = load_orders(path, by_destination=True)
            self.assertEqual(orders, {(day, "A"): {"PARTS": 1}, (day, "B"): {"PARTS": 3}})
            with closing(connect(Path(tmp) / "db.sqlite3", create=True)) as db:
                with db:
                    setup(db, True)
                def simulate(date, route, order, stock, tasks):
                    receipts = [dict(unit=u["id"], robot="R1", tag=u["sector"], scanned_sku=u["sku"],
                                     pallet_slot=i, scanned_cart=route) for i, u in enumerate(tasks, 1)]
                    return {"result": "passed" if len(tasks) == sum(order.values()) else "partial"}, receipts
                run_orders(db, orders, simulate, lambda *_: None, by_destination=True, include_deferred=False)
                self.assertEqual(len(pallet_units(db, day, "A")), 1)
                self.assertEqual(len(pallet_units(db, day, "B")), 2)
                parked = parked_cart_snapshot(db, day, "B")
                model = build_fleet(snapshot(db), cart_destination="B", parked_cart=parked)
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)
                self.assertAlmostEqual(data.body("parked_roll_cage").xpos[0], STATIONS["outbound"])
                self.assertLess(abs(data.geom("parked_unit" + str(parked["units"][0]["id"])).xpos[0]
                                    - STATIONS["outbound"]), 0.5)
                self.assertEqual([tuple(row) for row in db.execute(
                    "SELECT destination,missing FROM deferred_picks")], [("B", 1)])
                def mismatch(stock, tasks):
                    return simulate(day, "B", {"SUPPLIES": 1}, stock, tasks)
                before = snapshot(db)
                with self.assertRaisesRegex(ValueError, "QR"):
                    dispatch(db, "2027-03-04", {"SUPPLIES": 1}, mismatch, destination="A")
                self.assertEqual(snapshot(db), before)

    def test_legacy_refusal_keeps_unknown_expected_cart(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "version11.sqlite3"
            with closing(sqlite3.connect(path)) as old, old:
                setup(old, True)
                old.execute("ALTER TABLE load_refusals DROP COLUMN expected_cart_id")
                old.execute("""INSERT INTO load_refusals(ship_date,destination,robot,unit,scanned_cart,reason,t_s)
                            VALUES('2027-03-03','A','R1',1,'A-02','cart_destination_mismatch',12)""")
                old.execute("PRAGMA user_version=11")
            cli = Path(__file__).resolve().parents[1] / "twin/sector_stock.py"
            output = subprocess.check_output([sys.executable, "-X", "utf8", str(cli),
                                              "--db", str(path), "refusals"], encoding="utf8")
            row = json.loads(output)
            self.assertEqual((row["expected_cart_id"], row["scanned_cart"]), ("기록 없음", "A-02"))
            with closing(connect(path)) as upgraded:
                self.assertIsNone(upgraded.execute("SELECT expected_cart_id FROM load_refusals").fetchone()[0])
                self.assertEqual(upgraded.execute("PRAGMA user_version").fetchone()[0], 12)

    def test_existing_shipments_default_to_a_without_fabricated_qr(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "legacy.sqlite3"
            day = "2027-03-03"
            with closing(sqlite3.connect(path)) as old, old:
                old.executescript(SCHEMA)
                old.execute("INSERT INTO dispatches VALUES(?,?,?)", (day, '{"PARTS":2}', '{"result":"partial"}'))
                old.execute("INSERT INTO units(id,sku) VALUES(1,'PARTS')")
                old.execute("INSERT INTO movements(unit,action,ship_date,dest_slot) VALUES(1,'ship',?,1)", (day,))
                old.execute("PRAGMA user_version=6")
            with closing(connect(path)) as db:
                self.assertIsNone(db.execute("SELECT scanned_cart FROM movements").fetchone()[0])
                self.assertEqual(tuple(db.execute("SELECT destination,missing FROM deferred_picks").fetchone()), ("A", 1))
                self.assertEqual(pallet_units(db, day, "B"), [])
                self.assertEqual(len(pallet_units(db, day, "A")), 1)
