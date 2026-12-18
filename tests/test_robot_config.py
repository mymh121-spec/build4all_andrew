"""외부 로봇 입력, 배터리 교체 및 물리 장면 조립."""
from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
import unittest

import mujoco
from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "twin"))
from fleet import run
from fleet_battery import Battery
from fleet_scene import build_fleet
from robot_config import SCHEMA, load_profiles, read_model
from sector_stock import battery_levels, save_batteries, setup

EXAMPLES = ROOT / "examples" / "robots"


class RobotConfigTest(unittest.TestCase):
    def setUp(self):
        self.profiles = load_profiles(EXAMPLES / "fleet.json")
        self.pack = self.profiles["R1"].battery

    def test_energy_and_thresholds(self):
        a = Battery(80, self.pack)
        b = Battery(80, self.profiles["R2"].battery)
        self.assertAlmostEqual(a.report()["remaining_wh"], 345.6)
        self.assertAlmostEqual(b.report()["remaining_wh"], 576)
        self.assertEqual((a.low_pct, b.low_pct, a.resume_pct, b.resume_pct), (25, 20, 85, 90))
        a.discharge(360, .5, 0., 0., False)
        self.assertEqual(a.report()["used_wh"], 13)
        a.charge(360)
        self.assertEqual(a.report()["charged_wh"], 24)
        a.charge(36000)
        self.assertEqual(a.percent, 85)
        self.assertEqual(Battery(100).report()["percent"], 100)

    def test_pack_state_moves_with_pack(self):
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.row_factory = sqlite3.Row
        setup(db)
        self.assertEqual(battery_levels(db, self.profiles), (80, 70))
        with db:
            save_batteries(db, {"R1": Battery(64, self.pack).report(),
                                "R2": Battery(39, self.profiles["R2"].battery).report()})
        swapped = {"R1": self.profiles["R2"], "R2": self.profiles["R1"]}
        self.assertEqual(battery_levels(db, swapped), (39, 64))
        self.assertEqual(battery_levels(db), (100, 100))
        new = replace(self.pack, pack_id="SPARE", initial_soc_pct=99)
        self.assertEqual(battery_levels(db, {"R1": replace(swapped["R2"], battery=new)}), (99, 100))
        with self.assertRaises(ValueError):
            battery_levels(db, {"R1": replace(swapped["R2"], battery=replace(self.pack, capacity_ah=40))})

    def test_invalid_inputs(self):
        Draft202012Validator.check_schema(json.loads(SCHEMA.read_text(encoding="utf8")))
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / "bad.json"
            for field, value in (("capacity_ah", -2), ("health_pct", 0), ("initial_soc_pct", 101),
                                 ("low_pct", 85), ("pack_id", "PACK-48-02"), ("power_kw", 1),
                                 ("charge_power_w", float("nan")), ("capacity_ah", True)):
                with self.subTest(field=field):
                    data = json.loads((EXAMPLES / "fleet.json").read_text(encoding="utf8"))
                    data["robots"]["R1"]["battery"][field] = value
                    file.write_text(json.dumps(data), encoding="utf8")
                    with self.assertRaises(ValueError):
                        load_profiles(file)
            file.write_text('{"schema_version":1,"robots":{},"robots":{}}', encoding="utf8")
            with self.assertRaisesRegex(ValueError, "중복"):
                load_profiles(file)

    def test_external_modules_and_charge_decision(self):
        profiles = load_profiles(EXAMPLES / "modules.json")
        for robot, profile in self.profiles.items():
            profiles[robot] = replace(profiles[robot], battery=profile.battery)
        model = build_fleet([], profiles=profiles)
        self.assertAlmostEqual(model.body("R1_module_column").mass[0], 8)
        self.assertAlmostEqual(model.body("R2_module_housing").mass[0], 10)
        events = []
        report, _ = run(model, mujoco.MjData(model), [], .02, profiles=profiles,
                        battery_percent=(23, 23), on_log=events.append)
        self.assertEqual(report["batteries"]["R1"]["pack_id"], "PACK-24-01")
        self.assertEqual([e["robot"] for e in events if e["phase"] == "to_charger"], ["R1"])

    def test_moving_joint_is_for_inspection_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "arm.xml"
            path.write_text('<mujoco><worldbody><body><joint name="elbow"/><geom size=".1" mass="1"/>'
                            '</body></worldbody></mujoco>', encoding="utf8")
            _, info = read_model(path)
            self.assertEqual(info["joints"], ["elbow"])
            self.assertFalse(info["fixed_module"])
            for filename in ("arm.xml", "../arm.xml", "https://example.com/arm.xml"):
                config = dict(schema_version=1, robots={"R1": {"upper_body": dict(format="mjcf", file=filename)}})
                file = Path(tmp) / "fleet.json"
                file.write_text(json.dumps(config), encoding="utf8")
                with self.assertRaises(ValueError):
                    load_profiles(file)

    def test_relative_mesh_and_orientation(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "parts").mkdir()
            (folder / "parts" / "cone.obj").write_text(
                "v 0 0 0\nv 0.1 0 0\nv 0 0.1 0\nv 0 0 0.1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n",
                encoding="utf8")
            path = folder / "head.xml"
            path.write_text('<mujoco><asset><mesh name="cone" file="parts/cone.obj"/></asset><worldbody>'
                            '<body name="head"><geom type="mesh" mesh="cone" mass="2"/></body>'
                            '</worldbody></mujoco>', encoding="utf8")
            module, info = read_model(path)
            self.assertTrue(info["fixed_module"])
            from fleet_scene import robot
            child = robot((0., 0.), upper=module).compile()
            self.assertAlmostEqual(child.body("module_head").mass[0], 2.)
            with self.assertRaises(ValueError):
                read_model(path, quat=(0, 0, 0, 0))
