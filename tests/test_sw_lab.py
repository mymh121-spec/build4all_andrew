"""격자 교통과 통신, 실습 기록 회귀 시험."""
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
import numpy as np
from sector_stock import connect, dispatch, put, setup, write_report
from simulation import above_load_limit
from traffic_lab import (create, run, path, step, digest, checkpoint, restore, reserve,
                         add_order, close_road, PICKS, WIDTH)
from vision_lab import Replay
from wms_lab import serve


class Ledger(unittest.TestCase):
    def test_lateral_error_uses_backward_leg(self):
        from types import SimpleNamespace
        from fleet import Carrier
        base = SimpleNamespace(xpos=np.array([0., .088, 0.]), xmat=np.eye(3).ravel())
        carrier = SimpleNamespace(base=base, correcting=False, integral=0., gyro=np.zeros(3))
        drive, turn = Carrier.align(carrier, (0., 0.), 0, .01)
        self.assertLess(drive, 0)
        self.assertEqual(turn, 0)
        base.xpos[0] = -.56
        drive, turn = Carrier.align(carrier, (0., 0.), 0, .01)
        self.assertGreater(drive, 0)
        self.assertLess(turn, 0)

    def test_history_filters_conditions(self):
        import mujoco
        from fleet_reach import draw_history
        from probe_lab import save, markers
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        params = dict(robot="R1", mass_kg=.2)
        sector = "1-R-2-1"
        save(db, dict(**params, sector=sector, result="placed", controller="pid", start_pct=100,
                      sku="PARTS", slot=1, friction=1, com_mm=0, timeout=180))
        history = markers(db, params, "pid", 180)
        self.assertTrue(history[sector])
        self.assertIsNone(markers(db, dict(params, robot="R2"), "pid", 180)[sector])
        self.assertIsNone(markers(db, params, "pid", 300)[sector])
        scene = mujoco.MjvScene(mujoco.MjModel.from_xml_string("<mujoco/>"), maxgeom=100)
        draw_history(scene, history)
        self.assertEqual(scene.ngeom, len(history))

    def test_upgrade_keeps_shelf(self):
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "legacy.sqlite3"
            db = connect(file, create=True)
            with db:
                setup(db)
                put(db, "1-R-2-1", "PARTS", 1)
                db.execute("DROP TABLE failed_runs")
                db.execute("PRAGMA user_version=12")
            db.close()
            db = connect(file)
            try:
                self.assertEqual(db.execute("PRAGMA user_version").fetchone()[0], 13)
                self.assertEqual(db.execute("SELECT COUNT(*) FROM failed_runs").fetchone()[0], 0)
                self.assertEqual(db.execute("SELECT sku FROM units").fetchone()[0], "PARTS")
            finally:
                db.close()

    def test_decimal_boundary(self):
        for cap, at, over in ((.4, .400500, .400501), (.72, .720500, .720501)):
            self.assertFalse(above_load_limit(at, cap))
            self.assertTrue(above_load_limit(over, cap))
        self.assertFalse(above_load_limit(None, .72))

    def test_failed_attempt_is_visible_and_not_a_receipt(self):
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.row_factory = sqlite3.Row
        setup(db)
        put(db, "1-R-2-1", "PARTS", 1)
        day = "2027-03-03"
        order = {"PARTS": 1}
        db.execute("INSERT INTO dispatches(day,route,cart_no,manifest,result) VALUES(?,?,?,?,?)",
                   (day, "A", 0, json.dumps(order), json.dumps(dict(result="queued", max_load_kg=.24))))
        db.commit()
        report = dispatch(db, day, order, lambda *_: (dict(result="passed", pallet_load_kg=.240501), []))
        self.assertEqual(report["result"], "unstable_load")
        self.assertEqual(db.execute("SELECT count(*) FROM failed_runs").fetchone()[0], 1)
        self.assertEqual(db.execute("SELECT count(*) FROM movements WHERE action='ship'").fetchone()[0], 0)
        self.assertEqual(db.execute("SELECT sector FROM units").fetchone()[0], "1-R-2-1")
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "report.html"
            write_report(db, file)
            html = file.read_text(encoding="utf8")
            for literal in ("0.240501 kg", "중단 이력", "한도 초과", "unstable_load"):
                self.assertIn(literal, html)

    def test_replay_preserves_original(self):
        view = np.full((100, 100, 3), 220, np.uint8)
        detector = type("Reader", (), {"read": lambda self, x: "A" if x.min() > 100 else None})()
        replay = Replay()
        replay(2.5, "R1", "_item", view, detector, "A")
        self.assertEqual(replay.frames[0]["matches"], 1)
        self.assertTrue((view == 220).all())


class Planning(unittest.TestCase):
    def test_routes_and_closure(self):
        blocked = [(WIDTH+2, 1, 6)]
        paths = [path(WIDTH+1, WIDTH+4, 0, set(), set(), blocked, method)
                 for method in ("astar", "dijkstra")]
        self.assertEqual(len(paths[0][0]), len(paths[1][0]))
        self.assertLess(paths[0][1], paths[1][1])
        self.assertGreater(len(paths[0][0]), 3)
        for route, _ in paths:
            self.assertNotIn(WIDTH+2, route[:5])
        s = create(1, 1, policy="queue")
        step(s)
        cell = s["robots"][0]["route"][1]
        self.assertGreater(close_road(s, cell, 25)[1], s["tick"]+2)

    def test_collision_prevention_and_deadline(self):
        for a, b in ((23, 23), (24, 23)):
            with self.assertRaises(ValueError):
                reserve([dict(cell=23, route=[a]), dict(cell=24, route=[b])], 0)
        s = create(1, 1, policy="queue")
        close_road(s, WIDTH+1, 200)
        self.assertEqual(run(s, 35)["result"], "deadlock")
        self.assertEqual(s["done"], {})
        self.assertEqual(s["retries"], 30)

    def test_exact_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "state.json"
            for n in (5, 10, 20):
                s = create(n, 70, seed=6)
                run(s, 17)
                checkpoint(s, file)
                copy = restore(file)
                self.assertEqual(run(copy), run(s))
                self.assertEqual(digest(s), digest(copy))
                self.assertEqual(set(s["done"]), set(s["orders"]))
                self.assertGreater(s["detection"]["tp"], 0)
                self.assertEqual(sum(s["detection"].values()), 2*n*s["tick"])
                self.assertFalse(add_order(s, s["orders"]["O1"]))
                self.assertEqual(sum(r["jobs"] for r in s["robots"]), 70)
            file.write_text(file.read_text().replace('"tick": 17', '"tick": 18'))
            with self.assertRaises(ValueError):
                restore(file)

    def test_matching_and_packing(self):
        from optimization import assign, pack
        self.assertEqual(assign([[1, 2], [1, 10]]), [(0, 1), (1, 0)])
        items = [(1, "PARTS", "A"), (2, "PARTS", "A"), (3, "SUPPLIES", "B")]
        result = pack(items, 480, size=(160, 130, 130))
        self.assertEqual(result["carts"], 2)
        a, b, c = result["placements"]
        self.assertEqual(sorted([a["mm"][2], b["mm"][2]]), [0, 60])
        self.assertNotEqual(a["cart"], c["cart"])
        self.assertEqual(pack(items, 460)["carts"], 3)
        with self.assertRaises(ValueError):
            pack(items, 180)
        with self.assertRaises(ValueError):
            pack([items[0], items[0]], 1000)

    def test_wms(self):
        s = create(5, 0)
        server = serve(s, 0)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = f"http://127.0.0.1:{server.server_port}"
        def post(route, data):
            req = Request(base + "/api/" + route, data=json.dumps(data).encode(),
                          headers={"Content-Type": "application/json"})
            with urlopen(req, timeout=8) as r:
                return json.load(r)
        with urlopen(base, timeout=8) as page:
            self.assertIn("로봇 운행", page.read().decode())
        job = dict(id="first", pick=PICKS[0], dock="A")
        self.assertTrue(post("orders", job)["created"])
        self.assertFalse(post("orders", job)["created"])
        self.assertEqual(post("pack", {"grams": 240})["placements"][0]["id"], "first")
        self.assertEqual(s["pending"], ["first"])
        with self.assertRaises(HTTPError):
            post("pack", {"grams": 1})
        with self.assertRaises(HTTPError):
            post("orders", dict(job, dock="B"))
        with self.assertRaises(HTTPError):
            post("step", dict(steps=-1))
        self.assertEqual(post("step", dict(steps=100))["completed"], 1)
        with urlopen(base + "/api/status", timeout=8) as response:
            self.assertEqual(json.load(response)["result"], "completed")
