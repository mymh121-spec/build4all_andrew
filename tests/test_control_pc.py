import json
import os
import sys
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
from control_pc import SAMPLE, ControlPC, execute, load_plan, validate
from fleet import Traffic
from forklifts import TARE_KG, ZONE, add_yard


class ControlPCTest(unittest.TestCase):
    def setUp(self):
        self.plan = load_plan(SAMPLE)
        spec = mujoco.MjSpec.from_string("""
            <mujoco>
              <option timestep=".002" integrator="implicitfast"/>
              <default><geom friction="1.2 0.02 0.002"/></default>
              <worldbody><geom name="floor" type="plane" size="20 10 .1"/></worldbody>
            </mujoco>""")
        add_yard(spec, self.plan["forklift_loads_kg"])
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.pc = ControlPC(self.model, self.data, self.plan)
        self.traffic = Traffic()

    def test_reject_ambiguous_assignments_and_invalid_loads(self):
        for kg in (0, -1, float("nan"), float("inf"), True, 101):
            with self.assertRaises(ValueError):
                validate({**self.plan, "forklift_loads_kg": {"F1": kg, "F2": 45}})
        for change in ({"first": "F3"}, {"destination": "C"}, {"picks": {}},
                       {"picks": dict.fromkeys(("R1", "R2"), self.plan["picks"]["R1"])}):
            with self.assertRaises(ValueError):
                validate({**self.plan, **change})
        jobs = list(self.plan["picks"].values())
        self.assertEqual(self.pc.pick_for("R2", jobs), jobs[1:])
        self.assertEqual(self.pc.pick_for("R1", jobs[::-1]), jobs[:1])

    def step(self):
        self.assertIsNone(self.pc.command(self.traffic, .01))
        mujoco.mj_step(self.model, self.data, 5)
        mujoco.mj_forward(self.model, self.data)
        self.assertFalse(self.pc.contact(self.data.contact.geom), self.pc.incident)
        self.assertFalse(self.data.warning.number.any())

    def test_reverse_priority_transports_free_pallets_and_releases_zone(self):
        self.pc.keys.put(ord("2"))
        self.assertTrue(self.pc.poll(None))
        for name, truck in self.pc.trucks.items():
            self.assertAlmostEqual(self.model.body(truck.pallet.id).mass[0],
                                   TARE_KG + self.plan["forklift_loads_kg"][name])
        for _ in range(4500):
            self.step()
            users = [n for n, t in self.pc.trucks.items() if t.phase in ("carry", "lower", "return")]
            self.assertEqual(users, [self.pc.owner] if users else [])
            if self.pc.done:
                break
        self.assertTrue(self.pc.done)
        self.assertNotIn(ZONE, self.traffic.owner)
        report = json.loads(json.dumps(self.pc.report(), allow_nan=False))
        self.assertEqual(list(report["pallets"]), ["P-001", "P-002"])
        self.assertEqual([p["status"] for p in report["pallets"].values()], ["inspection", "inspection"])
        self.assertEqual([e["device"] for e in report["events"] if e["action"] == "carry"], ["F2", "F1"])
        self.assertGreater(report["forklifts"]["F1"]["zone_wait_s"], 0)
        for row in report["forklifts"].values():
            self.assertTrue(row["at_bay"])
            self.assertGreater(row["max_clearance_m"], .23)
            self.assertLess(row["offset_mm"], 40)
        self.data.joint(self.model.body("F1_pallet").jntadr[0]).qpos[0] -= .2
        mujoco.mj_forward(self.model, self.data)
        self.assertEqual(self.pc.command(self.traffic, .01), "pallet_shifted")
        self.assertFalse(self.pc.report()["forklifts"]["F1"]["at_bay"])
        self.assertEqual(self.pc.report()["pallets"]["P-001"]["status"], "review")

    def test_missing_pallet_and_unexpected_contacts(self):
        joint = self.data.joint(self.model.body("F1_pallet").jntadr[0])
        joint.qpos[0] += .25
        mujoco.mj_forward(self.model, self.data)
        self.assertEqual(self.pc.command(self.traffic, .01), "pallet_missing")
        self.assertFalse(self.pc.done)
        joint.qpos[:2] = self.data.body("F2").xpos[:2]
        mujoco.mj_forward(self.model, self.data)
        self.assertTrue(self.pc.contact(self.data.contact.geom))
        self.assertTrue(self.pc.incident)

    def test_reservation_and_lost_load_stop_transfer(self):
        for _ in range(800):
            self.step()
            if self.pc.trucks["F1"].phase == "carry":
                break
        self.assertEqual(self.pc.trucks["F1"].phase, "carry")
        self.traffic.release("F1", ZONE)
        self.assertEqual(self.pc.command(self.traffic, .01), "inbound_reservation_lost")
        self.traffic.claim("F1", ZONE)
        self.data.joint(self.model.body("F1_pallet").jntadr[0]).qpos[2] += .1
        mujoco.mj_forward(self.model, self.data)
        self.assertEqual(self.pc.command(self.traffic, .01), "pallet_shifted")
        self.assertFalse(self.pc.report()["forklifts"]["F1"]["at_bay"])

    def test_manual_dispatch_pause_resume_and_cancel(self):
        pc = self.pc
        pc.paused = True
        window = Mock()
        window.lock.return_value = nullcontext()
        window.user_scn = mujoco.MjvScene(self.model, maxgeom=32)
        window.cam = mujoco.MjvCamera()
        pc.view = 3
        window.sync.side_effect = lambda: pc.keys.put(257)
        pc.keys.put(ord("2"))
        self.assertTrue(pc.poll(window))
        self.assertEqual(window.user_scn.ngeom, 4)
        self.assertEqual(self.data.time, 0.)
        self.step()
        self.assertEqual(pc.owner, "F2")
        pc.keys.put(ord("V"))
        self.assertTrue(pc.poll(window))
        self.assertEqual(pc.view, 0)
        np.testing.assert_allclose(window.cam.lookat, [1.85, -1.7, .8])
        pc.view = 3
        pc.keys.put(ord("P"))
        self.assertTrue(pc.poll(window))
        self.assertAlmostEqual(self.data.time, .01)
        self.assertEqual([e["action"] for e in pc.events[-2:]], ["pause", "resume"])
        pc.keys.put(ord("X"))
        self.assertFalse(pc.poll(window))
        pc.stop()
        for truck in pc.trucks.values():
            np.testing.assert_allclose(truck.drive, truck.x.qpos)
            np.testing.assert_allclose(truck.lift, truck.z.qpos)

    def test_timeout_preserves_all_four_assignments_without_receipts(self):
        report = execute(self.plan, timeout=5)
        self.assertEqual(report["result"], "timeout")
        self.assertEqual(report["receipts"], [])
        pc = report["control_pc"]
        self.assertEqual({r["device"] for r in pc["events"] if r["action"] in ("pick", "insert")},
                         {"R1", "R2", "F1", "F2"})
        self.assertFalse(any(f["at_bay"] for f in pc["forklifts"].values()))
        self.assertTrue(all(p["status"] == "interrupted" for p in pc["pallets"].values()))

    @unittest.skipUnless(os.environ.get("LONG_FLEET_TESTS"), "full four-vehicle dispatch")
    def test_outbound_cart_and_inbound_pallets_complete_in_one_run(self):
        report = execute(self.plan)
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["result"], "passed", report)
        self.assertEqual(report["cart"]["station"], "outbound")
        self.assertEqual(report["robot_contacts"], 0)
        self.assertEqual(len(report["receipts"]), 2)
        for receipt in report["receipts"]:
            job = self.plan["picks"][receipt["robot"]]
            self.assertEqual((receipt["tag"], receipt["scanned_sku"]), (job["sector"], job["sku"]))
            self.assertEqual(receipt["scanned_cart"], self.plan["destination"])
        pc = report["control_pc"]
        self.assertIsNone(pc["unexpected_contact"])
        self.assertTrue(all(p["status"] == "inspection" for p in pc["pallets"].values()))
        self.assertTrue(all(row["at_bay"] and row["phase"] == "done" for row in pc["forklifts"].values()))
