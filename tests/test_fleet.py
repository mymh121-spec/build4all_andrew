import sqlite3
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from build_scene import LIFT_TRAVEL
from fleet import Carrier, Traffic, run
from fleet_battery import Battery, RESUME_PERCENT
from fleet_cargo import cage_plan
from fleet_scene import (
    CAM_X,
    CHARGERS,
    CROSS,
    ITEM_CODES,
    ITEM_MARKERS,
    LEVEL_HEIGHTS,
    MARKERS,
    Reader,
    build_fleet,
    sector_xy,
    tag_x,
)
from sector_stock import (
    SCHEMA,
    SECTORS,
    battery_levels,
    cart_record,
    choose_units,
    connect,
    dispatch,
    move,
    put,
    resolve_issue,
    run_orders,
    setup,
    snapshot,
    write_report,
)


class BatteryTest(unittest.TestCase):
    def test_energy_budget_and_charge_limit(self):
        for bad in (-1, 101, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                Battery(bad)
        idle, moving, towing = (Battery(26) for _ in range(3))
        idle.discharge(10, 0, 0, 0, False)
        moving.discharge(10, 0.5, 0.4, 0.1, False)
        towing.discharge(10, 0.5, 0.4, 0.1, True)
        self.assertGreater(idle.percent, moving.percent)
        self.assertGreater(moving.percent, towing.percent)
        towing.discharge(10000, 1, 1, 1, True)
        self.assertEqual(towing.percent, 0)
        towing.charge(10000)
        self.assertEqual(towing.percent, RESUME_PERCENT)
        self.assertEqual(towing.percent, 26 - towing.used + towing.charged)


class LedgerTest(unittest.TestCase):
    def test_upgrade_preserves_stock_and_reclaims_only_expired_reservations(self):
        before = snapshot(self.db)
        with self.db:
            self.db.execute("DROP TABLE dispatch_lease")
            self.db.execute("PRAGMA user_version=13")
        other = connect(self.path)
        self.addCleanup(other.close)
        self.assertEqual(snapshot(other), before)
        with other:
            other.execute("INSERT INTO dispatch_lease VALUES(1,'abandoned','[1]',0)")

        def superseded(stock, tasks):
            with other:
                other.execute("UPDATE dispatch_lease SET token='successor'")
            return {"result": "timeout"}, []

        with self.assertRaisesRegex(ValueError, "만료"):
            dispatch(self.db, "2027-03-03", {"PARTS": 1}, superseded)
        self.assertEqual(other.execute("SELECT token FROM dispatch_lease").fetchone()[0], "successor")
        self.assertEqual(snapshot(other), before)

    def test_dispatch_releases_writer_and_protects_picks(self):
        other = connect(self.path)
        self.addCleanup(other.close)
        other.execute("PRAGMA busy_timeout=50")

        def simulated(stock, tasks):
            self.assertFalse(self.db.in_transaction)
            with other:
                put(other, "1-R-1-1", "SUPPLIES", 1)
                move(other, "1-R-2-2", "3-L-2-1", "SUPPLIES", 1)
            with self.assertRaises(ValueError), other:
                move(other, "1-R-1-1", "3-L-2-1", "PARTS", 2)
            with self.assertRaisesRegex(ValueError, "진행 중"):
                dispatch(other, "2027-03-04", {"PARTS": 1}, None)
            u = tasks[0]
            return {"result": "passed"}, [dict(unit=u["id"], tag=u["sector"], scanned_sku=u["sku"],
                                                scanned_cart="A", robot="R1", pallet_slot=1)]

        dispatch(self.db, "2027-03-03", {"PARTS": 1}, simulated)
        self.assertEqual(len(snapshot(other)), 6)
        self.assertEqual(other.execute("SELECT count(*) FROM dispatch_lease").fetchone()[0], 0)

    def test_exception_expiry_and_stale_results_release_reservations(self):
        other = connect(self.path)
        self.addCleanup(other.close)

        def interrupted(stock, tasks):
            raise RuntimeError("cancelled")

        def expired(stock, tasks):
            with other:
                other.execute("UPDATE dispatch_lease SET expires=0")
            return {"result": "timeout"}, []

        def stale(stock, tasks):
            with other:
                other.execute("UPDATE units SET slot=3 WHERE id=?", (tasks[0]["id"],))
            return {"result": "timeout"}, []

        for callback, error in [(interrupted, RuntimeError), (expired, ValueError), (stale, ValueError)]:
            with self.assertRaises(error):
                dispatch(self.db, "2027-03-03", {"PARTS": 1}, callback)
            self.assertIsNone(other.execute("SELECT 1 FROM dispatch_lease").fetchone())
            self.assertEqual(len(snapshot(other)), 6)

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "stock.sqlite3"
        self.db = connect(self.path, create=True)
        self.addCleanup(self.db.close)
        with self.db:
            setup(self.db, True)

    def test_battery_checkpoint_survives_reopen_failure_and_duplicate_dispatch(self):
        with self.db:
            self.db.execute("DROP TABLE robot_batteries")
            self.db.execute("PRAGMA user_version=5")
        reopened = connect(self.path)
        self.addCleanup(reopened.close)
        self.assertEqual(battery_levels(reopened), (100, 100))
        levels = {"R1": {"percent": 48.2}, "R2": {"percent": 82.3}}

        def success(stock, tasks):
            u = tasks[0]
            return {"result": "passed", "batteries": levels}, [
                dict(unit=u["id"], tag=u["sector"], scanned_sku=u["sku"], scanned_cart="A", robot="R1", pallet_slot=1)
            ]

        dispatch(reopened, "2027-03-03", {"PARTS": 1}, success)
        dispatch(reopened, "2027-03-03", {"PARTS": 1}, None)
        dispatch(reopened, "2027-03-04", {"PARTS": 1},
                 lambda *_: ({"result": "timeout", "batteries": {}}, []))
        self.assertEqual(battery_levels(self.db), (48.2, 82.3))

    def test_moved_item_is_locatable_after_reopening_and_report_preserves_history(self):
        with self.db:
            move(self.db, "1-R-1-1", "3-L-2-1", "PARTS", 1)
        with connect(self.path) as second:
            moved = next(u for u in snapshot(second) if u["sector"] == "3-L-2-1")
            events = second.execute(
                "SELECT action,origin,destination FROM movements WHERE unit=? ORDER BY seq", (moved["id"],)
            ).fetchall()
            self.assertEqual(
                [tuple(e) for e in events], [("put", None, "1-R-1-1"), ("move", "1-R-1-1", "3-L-2-1")]
            )
            path = self.path.with_suffix(".html")
            write_report(second, path)
            self.assertIn("3-L-2-1 / 1", path.read_text("utf-8"))
        second.close()

    def test_failed_orders_and_double_run_do_not_consume_stock(self):
        before = snapshot(self.db)

        def interrupted(stock, tasks):
            return {"result": "tag_mismatch"}, []

        order = {"PARTS": 2}
        self.assertEqual(dispatch(self.db, "2027-03-03", order, interrupted)["result"], "tag_mismatch")
        self.assertEqual(snapshot(self.db), before)

        def verified(stock, tasks):
            return {"result": "passed"}, [
                {
                    "unit": u["id"],
                    "tag": u["sector"],
                    "scanned_sku": u["sku"],
                    "scanned_cart": "A",
                    "robot": f"R{i + 1}",
                    "pallet_slot": i + 1,
                }
                for i, u in enumerate(tasks)
            ]

        for read in (None, "SUPPLIES"):

            def invalid(stock, tasks, read=read):
                report, receipts = verified(stock, tasks)
                if read:
                    receipts[-1]["scanned_sku"] = read
                else:
                    del receipts[-1]["scanned_sku"]
                return report, receipts

            with self.assertRaises(ValueError):
                dispatch(self.db, "2027-03-03", order, invalid)
            self.assertEqual(snapshot(self.db), before)
        dispatch(self.db, "2027-03-03", order, verified)
        self.assertEqual(dispatch(self.db, "2027-03-03", order, None)["result"], "already_dispatched")
        with self.assertRaises(ValueError):
            dispatch(self.db, "2027-03-03", {"PARTS": 1}, verified)
        self.assertEqual(len(snapshot(self.db)), 4)
        self.assertEqual(self.db.execute("SELECT count(*) FROM movements WHERE action='ship'").fetchone()[0], 2)

    def test_legacy_partial_still_occupies_loading_station(self):
        with self.db:
            self.db.execute(
                "INSERT INTO dispatches(day,manifest,result) VALUES(?,?,?)",
                ("2027-03-03", '{"PARTS":2}', '{"result":"partial","verified_packages":1}'),
            )
        with self.assertRaisesRegex(ValueError, "P-01"):
            dispatch(self.db, "2027-03-04", {"PARTS": 1}, None)

    def test_legacy_cart_is_parked_before_fresh_order_and_shortage_survives_migration(self):
        old_day, new_day = "2027-03-03", "2027-03-04"
        with self.db:
            self.db.execute("UPDATE units SET sector=NULL,slot=NULL WHERE id=1")
            self.db.execute(
                """INSERT INTO movements(unit,action,destination,dest_slot,ship_date)
                               VALUES(1,'ship','P-01',1,?)""",
                (old_day,),
            )
            self.db.execute(
                "INSERT INTO dispatches(day,manifest,result) VALUES(?,?,?)",
                (old_day, '{"PARTS":2}', '{"result":"partial","verified_packages":1}'),
            )
            self.db.execute("DROP VIEW deferred_picks")
            self.db.execute("PRAGMA user_version=4")
        reopened = connect(self.path)
        self.addCleanup(reopened.close)
        self.assertEqual(
            tuple(reopened.execute("SELECT sku,picked,missing FROM deferred_picks").fetchone()),
            ("PARTS", 1, 1),
        )

        def simulate(day, order, stock, tasks):
            if day == old_day:
                self.assertEqual(tasks, [])
                self.assertEqual([u["id"] for u in stock if u.get("pallet_slot")], [1])
                return {
                    "result": "partial",
                    "cart": {
                        "station": "holding",
                        "braked": True,
                        "coupled": False,
                        "doors_locked": True,
                        "moves": [{"from": "P-01", "to": "holding", "packages": 1, "doors_locked": True}],
                    },
                }, []
            (u,) = tasks
            return {"result": "passed"}, [
                {
                    "unit": u["id"],
                    "tag": u["sector"],
                    "scanned_sku": u["sku"],
                    "scanned_cart": "A",
                    "robot": "R2",
                    "pallet_slot": 1,
                }
            ]

        reports = []
        self.assertTrue(
            run_orders(
                reopened,
                {new_day: {"PARTS": 1}},
                simulate,
                lambda day, r: reports.append((day, r["result"])),
                include_deferred=False,
            )
        )
        self.assertEqual(reports, [(old_day, "partial"), (new_day, "passed")])
        self.assertEqual(cart_record(reopened, old_day)["station"], "holding")

    def test_new_orders_precede_persistent_shortages_and_retries_only_pick_missing(self):
        first, second, third = "2027-03-03", "2027-03-04", "2027-03-05"
        order = {"PARTS": 4}

        def verified(day, manifest, stock, tasks):
            staged = sum(bool(u.get("pallet_slot")) for u in stock)
            receipts = [
                {
                    "unit": u["id"],
                    "tag": u["sector"],
                    "scanned_sku": u["sku"],
                    "scanned_cart": "A",
                    "robot": "R1",
                    "pallet_slot": staged + i,
                }
                for i, u in enumerate(tasks, 1)
            ]
            done = staged + len(tasks) == sum(manifest.values())
            station = "outbound" if done else "holding"
            moves = [
                {
                    "from": "holding" if staged else "empty_bay",
                    "to": "P-01",
                    "packages": staged,
                    "doors_locked": True,
                },
                {"from": "P-01", "to": station, "packages": staged + len(tasks), "doors_locked": True},
            ]
            return {
                "result": "passed" if done else "partial",
                "cart": {
                    "station": station,
                    "coupled": False,
                    "doors_locked": True,
                    "braked": True,
                    "moves": moves,
                },
            }, receipts

        outcomes = []

        def run(plan):
            outcomes.clear()
            return run_orders(
                self.db,
                plan,
                verified,
                lambda day, r: outcomes.append((day, r["result"])),
                include_deferred=True,
            )

        self.assertFalse(run({first: order, second: {"PARTS": 1}}))
        self.assertEqual(outcomes, [(first, "partial"), (second, "needs_review")])
        report_file = self.path.with_suffix(".html")
        write_report(self.db, report_file)
        html = report_file.read_text("utf-8")
        self.assertIn("후순위 피킹", html)
        self.assertIn("카트 적재 · 출고 대기", html)
        with self.db:
            put(self.db, "1-R-1-1", "PARTS", 1)
        self.assertFalse(run({third: {"PARTS": 1}}))
        self.assertEqual(outcomes, [(third, "passed"), (first, "partial"), (second, "needs_review")])
        self.assertEqual(
            [
                tuple(r)
                for r in self.db.execute(
                    "SELECT ship_date,requested,picked,missing FROM deferred_picks ORDER BY queue_seq"
                )
            ],
            [(first, 4, 3, 1), (second, 1, 0, 1)],
        )
        with self.db:
            put(self.db, "1-R-1-1", "PARTS", 2)
        self.assertTrue(run({}))
        self.assertEqual(outcomes, [(first, "passed"), (second, "passed")])
        self.assertEqual(self.db.execute("SELECT COUNT(*) FROM deferred_picks").fetchone()[0], 0)
        self.assertEqual(
            tuple(
                self.db.execute(
                    "SELECT COUNT(*),COUNT(DISTINCT unit) FROM movements WHERE action='ship'"
                ).fetchone()
            ),
            (6, 6),
        )

    def test_legacy_addresses_keep_unit_identity_history_and_right_face(self):
        path = self.path.with_name("legacy.sqlite3")
        old = sqlite3.connect(path)
        old.executescript(SCHEMA)
        with old:
            old.execute("INSERT INTO sectors VALUES('1-1-1',0)")
            old.execute("INSERT INTO units VALUES(10,'PARTS','1-1-1',2)")
            old.execute("INSERT INTO units VALUES(11,'PARTS',NULL,NULL)")
            old.execute("""INSERT INTO movements(unit,action,origin,origin_slot,destination,dest_slot,scanned)
                           VALUES(11,'ship','1-1-1',1,'P-01',1,'1-1-1')""")
            old.execute("""INSERT INTO movements(unit,action,destination,dest_slot)
                           VALUES(10,'put','1-1-1',2)""")
        old.close()
        for _ in range(2):
            db = connect(path)
            try:
                self.assertEqual(snapshot(db), [{"id": 10, "sku": "PARTS", "sector": "1-R-1-1", "slot": 2}])
                self.assertEqual(db.execute("SELECT count(*) FROM sectors").fetchone()[0], 48)
                self.assertEqual(
                    [
                        tuple(r)
                        for r in db.execute("SELECT origin,destination,scanned FROM movements ORDER BY seq")
                    ],
                    [("1-R-1-1", "P-01", "1-R-1-1"), (None, "1-R-1-1", None)],
                )
                self.assertEqual(list(db.execute("PRAGMA foreign_key_check")), [])
            finally:
                db.close()

    def test_legacy_shipment_has_no_fabricated_item_read(self):
        path = self.path.with_name("v2.sqlite3")
        old = sqlite3.connect(path)
        old.executescript(SCHEMA.replace(", scanned_sku TEXT", ""))
        with old:
            old.execute("INSERT INTO units VALUES(4,'SUPPLIES',NULL,NULL)")
            old.execute("INSERT INTO movements(unit,action,scanned) VALUES(4,'ship','1-R-2-2')")
            old.execute("PRAGMA user_version=2")
        old.close()
        upgraded = connect(path)
        self.addCleanup(upgraded.close)
        self.assertEqual(upgraded.execute("PRAGMA user_version").fetchone()[0], 14)
        self.assertEqual(
            tuple(upgraded.execute("SELECT scanned,scanned_sku FROM movements").fetchone()), ("1-R-2-2", None)
        )

    def test_slot_quarantine_survives_timeout_and_reopening(self):
        issue = {
            "robot": "R1",
            "sector": "1-R-1-1",
            "slot": 1,
            "expected_sku": "PARTS",
            "scanned_sku": "SUPPLIES",
            "t_s": 40.0,
            "detected_at": "2027-03-03T00:00:40+00:00",
        }
        dispatch(
            self.db,
            "2027-03-03",
            {"PARTS": 1},
            lambda *_: ({"result": "timeout", "misplacements": [issue]}, []),
        )
        second = connect(self.path)
        self.addCleanup(second.close)
        stock = snapshot(second)
        self.assertEqual([u["id"] for u in choose_units(stock, {"PARTS": 3})], [2, 3])
        with self.assertRaises(ValueError), second:
            move(second, "1-R-1-1", "4-L-1-1", "PARTS", 2)
        path = self.path.with_suffix(".html")
        write_report(second, path)
        self.assertIn("<strong>오배치</strong> (판독 SUPPLIES)", path.read_text("utf8"))
        with second:
            resolve_issue(second, "1-R-1-1", 1)
        self.assertIsNotNone(second.execute("SELECT resolved_at FROM slot_issues").fetchone()[0])
        self.assertEqual(choose_units(snapshot(second), {"PARTS": 1})[0]["id"], 1)

    def test_writer_exclusion_and_capacity_failure_are_atomic(self):
        with self.assertRaises(ValueError), self.db:
            move(self.db, "1-R-1-1", "1-R-2-2", "PARTS", 2)
        before = snapshot(self.db)
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            other = connect(self.path)
            try:
                other.execute("PRAGMA busy_timeout=10")
                with self.assertRaises(sqlite3.OperationalError):
                    other.execute("BEGIN IMMEDIATE")
            finally:
                other.close()
        self.assertEqual(snapshot(self.db), before)

    def test_upgrading_single_level_db_preserves_stock_and_adds_upper_slots(self):
        path = self.path.with_name("v1.sqlite3")
        db = sqlite3.connect(path)
        db.executescript(SCHEMA)
        with db:
            db.execute("INSERT INTO sectors VALUES('1-L-1-1',8)")
            db.execute("INSERT INTO units VALUES(7,'PARTS','1-L-1-1',1)")
            db.execute("PRAGMA user_version=1")
        db.close()
        db = connect(path)
        self.addCleanup(db.close)
        self.assertEqual(db.execute("SELECT count(*) FROM sectors").fetchone()[0], 48)
        with db:
            move(db, "1-L-1-1", "1-L-1-3", "PARTS", 1)
        self.assertEqual(snapshot(db), [{"id": 7, "sku": "PARTS", "sector": "1-L-1-3", "slot": 1}])
        self.assertEqual(db.execute("SELECT marker FROM sectors WHERE code='1-L-1-1'").fetchone()[0], 8)


class FleetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        db = sqlite3.connect(":memory:")
        db.row_factory = sqlite3.Row
        setup(db, True)
        cls.stock = snapshot(db)
        db.close()
        cls.model = build_fleet(cls.stock)

    def test_depleted_battery_stops_before_dispatch(self):
        events = []
        report, receipts = run(self.model, mujoco.MjData(self.model), self.stock[:1], 1,
                               on_log=events.append, battery_percent=(0, 100))
        self.assertEqual((report["result"], report["failed_robot"]), ("battery_depleted", "R1"))
        self.assertFalse(events or receipts)

        docked = mujoco.MjData(self.model)
        docked.joint("R1_base_free").qpos[:2] = CHARGERS[0]
        report, _ = run(self.model, docked, self.stock[:1], 1, on_log=events.append, battery_percent=(0, 100))
        self.assertEqual(report["states"]["R1"], "charging")
        self.assertGreater(report["batteries"]["R1"]["percent"], 0)

    def test_charging_requires_own_pad_and_still_tracks(self):
        m = self.model
        d = mujoco.MjData(m)
        robot = Carrier(m, d, 0, Traffic(), lambda _: None, [])
        base = d.joint("R1_base_free")
        for xy, speed, spin, expected in ((CHARGERS[1], 0, 0, False), (CHARGERS[0], 0.1, 0, False),
                                          (CHARGERS[0], 0, 0.1, False), (CHARGERS[0], 0, 0, True)):
            with self.subTest(xy=xy, speed=speed, spin=spin):
                base.qpos[:2] = xy
                base.qvel[[0, 5]] = [speed, spin]
                mujoco.mj_forward(m, d)
                self.assertEqual(robot.docked(), expected)

    def test_both_low_wait_for_chargers_before_cart_is_fetched(self):
        events = []
        with patch.object(mujoco, "Renderer", side_effect=AssertionError("charging should not open a camera")):
            report, receipts = run(self.model, mujoco.MjData(self.model), self.stock[:1], 8,
                                   on_log=events.append, battery_percent=(25, 22))
        self.assertEqual(report["result"], "timeout")
        self.assertEqual(report["states"], {"R1": "charging", "R2": "charging"})
        self.assertEqual(report["cart"]["station"], "empty_bay")
        self.assertEqual(report["robot_contacts"], 0)
        self.assertFalse(receipts or any(e["phase"].startswith("cart_") for e in events))
        for robot in ("R1", "R2"):
            self.assertEqual([e["phase"] for e in events if e["robot"] == robot], ["to_charger", "charging"])
            self.assertGreater(report["batteries"][robot]["charged_pct"], 0)

    def test_robots_take_turns_charging_while_order_is_loaded(self):
        units = [dict(id=10, sector="1-R-2-1", slot=1, sku="PARTS"),
                 dict(id=11, sector="2-L-2-1", slot=1, sku="SUPPLIES")]
        m = build_fleet(units, cart_at_dock=True)
        d = mujoco.MjData(m)
        events = []

        def log(event):
            events.append(event)
            if event["phase"] == "charging":
                i = int(event["robot"][1:]) - 1
                self.assertLessEqual(np.linalg.norm(d.body(event["robot"] + "_base").xpos[:2] - CHARGERS[i]), 0.05)

        report, receipts = run(m, d, units, 650, on_log=log, stock=units, battery_percent=(24, 28))
        self.assertEqual(report["result"], "passed", report)
        self.assertEqual(report["robot_contacts"], 0)
        self.assertEqual(report["cart"]["station"], "outbound")
        self.assertEqual({r["robot"] for r in receipts}, {"R1", "R2"})
        phases = {(e["robot"], e["phase"]): e for e in events}
        for robot in ("R1", "R2"):
            self.assertEqual(report["batteries"][robot]["cycles"], 1)
            self.assertEqual(phases[robot, "from_charger"]["battery_pct"], RESUME_PERCENT)
        self.assertLess(phases["R1", "charging"]["t_s"], phases["R2", "engage"]["t_s"])
        self.assertLess(phases["R2", "engage"]["t_s"], phases["R1", "from_charger"]["t_s"])
        self.assertLess(phases["R2", "release"]["t_s"], phases["R2", "to_charger"]["t_s"])
        self.assertLess(phases["R1", "from_charger"]["t_s"], phases["R1", "request_lane"]["t_s"])

    def test_all_48_shelf_addresses_decode_from_each_onboard_camera(self):
        m = self.model
        d = mujoco.MjData(m)
        reader = Reader()
        with mujoco.Renderer(m, height=240, width=320) as renderer:
            for robot in ("R1", "R2"):
                for code in SECTORS:
                    with self.subTest(robot=robot, code=code):
                        address = SECTORS[code]
                        pose = d.joint(robot + "_base_free").qpos
                        pose[:2] = [tag_x(code) - address.sign * CAM_X, sector_xy(code)[1]]
                        pose[3:] = [1, 0, 0, 0] if address.side == "R" else [0, 0, 0, 1]
                        d.joint(robot + "_mast").qpos[0] = (
                            LIFT_TRAVEL + LEVEL_HEIGHTS[address.level - 1] - LEVEL_HEIGHTS[0]
                        )
                        mujoco.mj_forward(m, d)
                        renderer.update_scene(d, camera=robot + "_reader")
                        self.assertEqual(reader.read(renderer.render()), code)
                d.joint(robot + "_base_free").qpos[:2] = [8.6, -3.5]
                mujoco.mj_forward(m, d)
                renderer.update_scene(d, camera=robot + "_reader")
                self.assertIsNone(reader.read(renderer.render()))

    def test_picks_from_lines_three_and_four(self):
        stock = [
            {"id": 1, "sku": "PARTS", "sector": "3-L-1-2", "slot": 1},
            {"id": 2, "sku": "SUPPLIES", "sector": "4-R-2-3", "slot": 3},
        ]
        model = build_fleet(stock)
        events = []
        result, receipts = run(model, mujoco.MjData(model), stock, 380, on_log=events.append)
        self.assertEqual(result["result"], "passed", result)
        self.assertEqual(result["robot_contacts"], 0)
        self.assertEqual([r["tag"] for r in receipts], ["3-L-1-2", "4-R-2-3"])
        self.assertEqual([r["scanned_sku"] for r in receipts], ["PARTS", "SUPPLIES"])
        grips = [r for r in events if r["phase"] == "raise_item"]
        for r in grips:
            self.assertAlmostEqual(
                r["tool_m"], r["shelf_m"] + (0.06 if r["sku"] == "PARTS" else 0.05), delta=0.014
            )
        self.assertEqual(len(grips), 2)
        self.assertTrue(all(r["lift_m"] < 0.27 for r in events if r["phase"] == "carry_to_gate"))

    def test_same_aisle_opposite_faces_share_traffic_but_not_the_pick_slot(self):
        stock = [
            {"id": 1, "sku": "PARTS", "sector": "1-L-1-1", "slot": 2},
            {"id": 2, "sku": "PARTS", "sector": "1-R-1-1", "slot": 2},
        ]
        model = build_fleet(stock)
        events = []
        report, receipts = run(model, mujoco.MjData(model), stock, 400, on_log=events.append)
        self.assertEqual(report["result"], "passed", report)
        self.assertEqual(report["robot_contacts"], 0)
        self.assertEqual([r["tag"] for r in receipts], [u["sector"] for u in stock])
        scans = [r for r in events if r["phase"] == "extend_pick"]
        self.assertEqual([(r["rack"], r["side"]) for r in scans], [(1, "L"), (2, "R")])
        self.assertGreater(report["waiting_s"]["R2"], 1)

    def test_wrong_visible_tag_stops_before_grip(self):
        m = self.model
        g = m.geom("sign1-R-1-1").id
        original = m.geom_matid[g]
        m.geom_matid[g] = m.material("ink1-L-1-1").id
        try:
            rows = []
            d = mujoco.MjData(m)
            db = sqlite3.connect(":memory:")
            self.addCleanup(db.close)
            db.row_factory = sqlite3.Row
            with db:
                setup(db, True)
            report = dispatch(
                db, "2027-03-03", {"PARTS": 1}, lambda stock, tasks: run(m, d, tasks, 145, on_log=rows.append)
            )
            self.assertEqual(report["result"], "tag_mismatch")
            self.assertEqual(rows[-1]["tag"], "1-L-1-1")
            self.assertEqual(snapshot(db), self.stock)
            self.assertEqual(db.execute("SELECT COUNT(*) FROM dispatches").fetchone()[0], 0)
            self.assertFalse(d.eq_active[m.equality("R1_unit1_grip").id])
        finally:
            m.geom_matid[g] = original

    def test_item_camera_refuses_ambiguous_unknown_and_shelf_markers(self):
        reader = Reader(ITEM_MARKERS, ITEM_CODES)
        for dictionary, ids in ((ITEM_MARKERS, [0, 1]), (ITEM_MARKERS, [49]), (MARKERS, [0])):
            with self.subTest(ids=ids):
                frame = np.full((240, 320), 255, np.uint8)
                for i, marker in enumerate(ids):
                    x = 16 + i * 160
                    frame[64:176, x : x + 112] = cv2.aruco.generateImageMarker(dictionary, marker, 112)
                self.assertIsNone(reader.read(cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB)))

    def test_return_cross_recovers_sideways_offset_once_and_bounds_stall(self):
        m = self.model
        d = mujoco.MjData(m)
        robot = Carrier(m, d, 0, Traffic(), lambda _: None, [])
        base = d.joint("R1_base_free")
        base.qpos[:2] = (CROSS + .06, robot.home[1])
        base.qpos[3:] = np.array([1, 0, 0, 1]) / np.sqrt(2)
        d.joint("R1_mast").qpos[:] = LIFT_TRAVEL
        mujoco.mj_forward(m, d)
        robot.start(self.stock[0], 0, cage_plan({"PARTS": 1}, 1)[0], None)
        robot.change("return_cross")
        # Hold the simulated body still to check the steering and the deadline.
        for t, attempts in ((4, 0), (6, 1), (7, 1)):
            d.time = t
            self.assertIsNone(robot.command(.01, None))
            self.assertEqual(robot.realignments, attempts)
        self.assertNotEqual(d.ctrl[robot.wheels[0][0]], d.ctrl[robot.wheels[1][0]])
        d.time = 31
        self.assertEqual(robot.command(.01, None), "return_alignment_failed")

    def test_carton_read_is_required_at_the_ordered_slot(self):
        for swap, observed, reason in ((True, "SUPPLIES", "needs_review"), (False, None, "needs_review")):
            with self.subTest(reason):
                m = build_fleet(self.stock, swap_units=(1, 4) if swap else None)
                if not swap:
                    # Blank only the target label. The next slot still holds a labelled PARTS carton.
                    m.geom_matid[m.geom("unit1_label").id] = -1
                d = mujoco.MjData(m)
                mujoco.mj_forward(m, d)
                geom = m.geom("unit4" if swap else "unit1").id
                start = d.geom_xpos[geom].copy()
                db = sqlite3.connect(":memory:")
                self.addCleanup(db.close)
                db.row_factory = sqlite3.Row
                with db:
                    setup(db, True)
                rows = []
                report = dispatch(
                    db,
                    "2027-03-03",
                    {"PARTS": 1},
                    lambda stock, tasks, m=m, d=d, rows=rows: run(m, d, tasks, 230, on_log=rows.append),
                )
                self.assertEqual(report["result"], reason, report)
                self.assertEqual(
                    {k: v for k, v in report["misplacements"][0].items() if k not in ("t_s", "detected_at")},
                    {
                        "robot": "R1",
                        "sector": "1-R-1-1",
                        "slot": 1,
                        "expected_sku": "PARTS",
                        "scanned_sku": observed,
                    },
                )
                self.assertNotIn("engage", [r["phase"] for r in rows])
                self.assertFalse(d.eq_active[m.equality("R1_unit1_grip").id])
                self.assertFalse(d.eq_active[m.equality("R1_unit4_grip").id])
                np.testing.assert_allclose(d.geom_xpos[geom], start, atol=0.002)
                self.assertEqual(len(snapshot(db)), len(self.stock))
                self.assertEqual(db.execute("SELECT COUNT(*) FROM slot_issues").fetchone()[0], 1)
                self.assertEqual(db.execute("SELECT COUNT(*) FROM dispatches").fetchone()[0], 1)
                self.assertEqual(
                    db.execute("SELECT COUNT(*) FROM movements WHERE action='ship'").fetchone()[0], 0
                )

    def test_misplaced_slot_other_sku_first_and_resume_same_pallet(self):
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.row_factory = sqlite3.Row
        with db:
            setup(db, True)
        order = {"PARTS": 3, "SUPPLIES": 1}
        day = "2027-03-03"
        events = []

        def simulate(stock, tasks, swap=None):
            model = build_fleet(stock, swap_units=swap, cart_station=cart_record(db, day).get("station"))
            return run(model, mujoco.MjData(model), tasks, 900, stock=stock, order=order, on_log=events.append)

        partial = dispatch(db, day, order, lambda stock, tasks: simulate(stock, tasks, (1, 5)))
        self.assertEqual(
            (partial["result"], partial["outstanding"], partial["verified_packages"]),
            ("partial", {"PARTS": 1}, 3),
            partial,
        )
        self.assertEqual(partial["robot_contacts"], 0)
        self.assertEqual(partial["cart"]["station"], "holding")
        self.assertTrue(partial["cart"]["doors_locked"])
        self.assertEqual(
            [(m["from"], m["to"], m["packages"]) for m in partial["cart"]["moves"]],
            [("empty_bay", "P-01", 0), ("P-01", "holding", 3)]
        )
        self.assertEqual(tuple(db.execute("SELECT sku,requested,picked,missing FROM deferred_picks").fetchone()),
                         ("PARTS", 3, 2, 1))
        refused = next(i for i, e in enumerate(events) if e["phase"] == "item_mismatch")
        after = events[refused + 1 :]
        next_job = next(e for e in after if e["robot"] == "R1" and e["phase"] == "request_lane")
        self.assertEqual(next_job["sku"], "SUPPLIES")
        self.assertTrue(
            any(e["robot"] == "R1" and e["sku"] == "SUPPLIES" and e["phase"] == "withdraw" for e in after)
        )
        self.assertTrue(any(e["robot"] == "R2" and e["unit"] == 3 and e["phase"] == "withdraw" for e in after))
        self.assertFalse(any(e["unit"] == 1 and e["phase"] == "engage" for e in events))
        self.assertEqual(db.execute("SELECT count(*) FROM movements WHERE action='ship'").fetchone()[0], 3)
        self.assertEqual(next(u for u in snapshot(db) if u["id"] == 1)["misplaced_sku"], "SUPPLIES")
        self.assertEqual(dispatch(db, day, order, None), partial)
        with db:
            resolve_issue(db, "1-R-1-1", 1)
        events.clear()
        final = dispatch(db, day, order, simulate)
        self.assertEqual(
            (final["result"], final["verified_packages"], final["outstanding"]), ("passed", 4, {}), final
        )
        self.assertAlmostEqual(final["pallet_load_n"], 0.88 * 9.81, delta=0.04)
        self.assertEqual(final["cart"]["station"], "outbound")
        self.assertTrue(final["cart"]["doors_locked"])
        self.assertTrue(all(m["doors_locked"] for m in final["cart"]["moves"]))
        self.assertFalse(final["cart"]["coupled"])
        self.assertEqual(
            [(m["to"], m["packages"]) for m in final["cart"]["moves"]],
            [("P-01", 0), ("holding", 3), ("P-01", 3), ("outbound", 4)]
        )
        self.assertEqual([e["unit"] for e in events if e["phase"] == "engage"], [1])
        self.assertEqual(
            db.execute("SELECT count(DISTINCT dest_slot) FROM movements WHERE action='ship'").fetchone()[0], 4
        )
        self.assertEqual(dispatch(db, day, order, None)["result"], "already_dispatched")
        self.assertEqual(db.execute("SELECT count(*) FROM deferred_picks").fetchone()[0], 0)

    def test_broken_cart_hitch_stops_before_any_pick(self):
        model = self.model
        unsecured = mujoco.MjData(model)
        unsecured.eq_active[model.equality("cart_brake_empty_bay").id] = 0
        report, _ = run(model, unsecured, self.stock[:1], 1, on_log=lambda _: None)
        self.assertEqual(report["result"], "cart_brake_unsecured")
        data = mujoco.MjData(model)
        hitch = model.equality("cart_hitch").id

        def disconnect(state, robots):
            if state.eq_active[hitch]:
                state.eq_active[hitch] = 0

        events = []
        report, receipts = run(model, data, self.stock[:1], 60, on_log=events.append, on_frame=disconnect)
        self.assertEqual(report["result"], "cart_lost_hitch", report)
        self.assertEqual(report["cart"]["moves"], [])
        self.assertFalse(receipts)
        self.assertNotIn("request_lane", [e["phase"] for e in events])

    def test_cart_losing_a_door_latch_during_towing_stops(self):
        model = self.model
        data = mujoco.MjData(model)
        hitch = model.equality("cart_hitch").id
        brake = model.equality("cart_brake_empty_bay").id
        latch = model.equality("door_right_latch").id

        def unlatch(state, robots):
            if state.eq_active[hitch] and not state.eq_active[brake]:
                state.eq_active[latch] = 0

        report, receipts = run(model, data, self.stock[:1], 55, on_log=lambda _: None, on_frame=unlatch)
        self.assertEqual(report["result"], "cart_door_unlocked", report)
        self.assertEqual(report["cart"]["station"], "in_transit")
        self.assertFalse(report["cart"]["moves"])
        self.assertFalse(receipts)

    def test_gate_lock_and_obstruction_prevent_dispatch(self):
        unit = self.stock[0]
        model = build_fleet([unit], cart_at_dock=True)
        data = mujoco.MjData(model)
        data.eq_active[model.equality("door_left_latch").id] = 0
        report, _ = run(model, data, [unit], 20, on_log=lambda _: None)
        self.assertEqual(report["result"], "cart_door_unlocked")
        motor = model.actuator("door_right_motor").id
        model.actuator_forcerange[motor] = [0, 0]
        events = []
        report, receipts = run(model, mujoco.MjData(model), [unit], 20, on_log=events.append)
        self.assertEqual(report["result"], "cart_door_obstructed", report)
        self.assertEqual(report["cart"]["station"], "P-01")
        self.assertFalse(report["cart"]["moves"])
        self.assertFalse(receipts)
        self.assertNotIn("request_lane", [e["phase"] for e in events])

    def test_loaded_cart_stops_if_a_carton_moves_off_its_slot(self):
        staged = {"id": 7, "sku": "PARTS", "sector": None, "slot": None, "pallet_slot": 1}
        model = build_fleet([staged])
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data, nstep=150)

        def displace(state, robots):
            if state.body("roll_cage").xpos[0] > 7.65:
                state.joint(model.body("unit7").jntadr[0]).qpos[0] += 0.10

        report, _ = run(
            model, data, [], 70, stock=[staged], order={"PARTS": 1}, on_log=lambda _: None, on_frame=displace
        )
        self.assertEqual(report["result"], "cart_load_shifted", report)
        self.assertEqual(report["cart"]["station"], "in_transit")
        self.assertFalse(report["cart"]["moves"])

    def test_shared_zone_and_distance_interlock(self):
        t = Traffic()
        self.assertTrue(t.claim("R1", "east", "1"))
        self.assertFalse(t.claim("R2", "east", "2"))
        self.assertNotIn("2", t.owner)
        t.release("R1", "east")
        self.assertFalse(t.claim("R2", "east", "1"))
        self.assertTrue(t.claim("R2", "east", "2"))
        m = self.model
        d = mujoco.MjData(m)
        d.joint("R1_base_free").qpos[:2] = [7.4, -3.5]
        d.joint("R2_base_free").qpos[:2] = [8.55, -3.5]
        d.joint("R1_base_free").qvel[0] = 0.32
        d.joint("R2_base_free").qvel[0] = -0.32
        report, _ = run(m, d, choose_units(self.stock, {"PARTS": 2}), 5, on_log=lambda r: None)
        self.assertEqual(report["result"], "separation_stop")
        self.assertEqual(report["robot_contacts"], 0)
        self.assertTrue(report["stopped"])

    def test_correct_face_wrong_level_aborts_before_engagement(self):
        item = {"id": 14, "sku": "SUPPLIES", "sector": "1-R-2-2", "slot": 1}
        model = build_fleet([item])
        model.geom_matid[model.geom("sign1-R-2-2").id] = model.material("ink1-R-2-3").id
        data = mujoco.MjData(model)
        rows = []
        result, receipts = run(model, data, [item], 150, on_log=rows.append)
        self.assertEqual(result["result"], "tag_mismatch", result)
        self.assertEqual(rows[-1]["tag"], "1-R-2-3")
        self.assertNotIn("engage", [r["phase"] for r in rows])
        self.assertFalse(data.eq_active[model.equality("R1_unit14_grip").id])
        self.assertEqual(receipts, [])

    def test_rack_height_bounds_visible_tiers_and_signs(self):
        with self.assertRaises(ValueError):
            build_fleet([{"id": 1, "sku": "PARTS", "sector": "4-L-1-3", "slot": 1}], 1.65)
        m = build_fleet([], 1.65)
        self.assertGreaterEqual(m.geom("deck1-R-1-2").id, 0)
        self.assertEqual(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "deck1-R-1-3"), -1)
        for code, sector in SECTORS.items():
            geom = self.model.geom("deck" + code)
            self.assertAlmostEqual(geom.pos[2] + geom.size[2], LEVEL_HEIGHTS[sector.level - 1])
            self.assertLess(self.model.geom("sign" + code).pos[2] + 0.131, 2.5)

    def test_correct_tag_but_carton_on_lower_tier_stops_before_reaching(self):
        unit = {"id": 17, "sku": "PARTS", "sector": "1-R-1-3", "slot": 1}
        m = build_fleet([unit])
        d = mujoco.MjData(m)
        d.joint(m.body("unit17").jntadr[0]).qpos[2] = 1.10 + 0.03
        events = []
        result, receipts = run(m, d, [unit], 150, on_log=events.append)
        self.assertEqual(result["result"], "slot_mismatch", result)
        self.assertEqual(events[-1]["tag"], "1-R-1-3")
        self.assertNotIn("extend_pick", [r["phase"] for r in events])
        self.assertEqual(receipts, [])

    def test_concurrent_pick_verifies_actual_support(self):
        m = self.model
        tasks = choose_units(self.stock, {"PARTS": 2})
        report, receipts = run(m, mujoco.MjData(m), tasks, 350, on_log=lambda r: None)
        self.assertEqual(report["result"], "passed", report)
        self.assertEqual(report["robot_contacts"], 0)
        self.assertGreater(report["min_center_distance_m"], 1.2)
        self.assertGreater(report["both_moving_s"], 1)
        self.assertGreater(report["waiting_s"]["R2"], 1)
        self.assertEqual({r["tag"] for r in receipts}, {"1-R-1-1", "2-L-1-3"})
        self.assertAlmostEqual(report["pallet_load_n"], 0.48 * 9.81, delta=0.03)
        self.assertEqual({SECTORS[r["tag"]].rack for r in receipts}, {2})
