import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
import run_warehouse as warehouse
import sphere_carry
import tray_transfer

TABLE_OBJECTS = {"obj_box", "obj_bottle", "obj_banana", "obj_sack", "obj_bracket", "obj_tray"}


class WarehouseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, _ = warehouse.build()

    def setUp(self):
        self.data = mujoco.MjData(self.model)

    def supported_objects(self):
        supported = set()
        force = np.zeros(6)
        for index, contact in enumerate(self.data.contact):
            bodies = [self.model.body(self.model.geom_bodyid[g]).name for g in contact.geom]
            if "table" in bodies and contact.efc_address >= 0:
                mujoco.mj_contactForce(self.model, self.data, index, force)
                if force[0] > 0:
                    supported.update(TABLE_OBJECTS.intersection(bodies))
        return supported

    def test_objects_settle_on_table_without_initial_penetration(self):
        mujoco.mj_forward(self.model, self.data)
        table = self.model.body("table").geomadr[0]
        for name in TABLE_OBJECTS:
            with self.subTest(name=name):
                body = self.model.body(name)
                geoms = range(body.geomadr[0], body.geomadr[0] + body.geomnum[0])
                gap = min(mujoco.mj_geomDistance(self.model, self.data, table, g, 1, None) for g in geoms)
                self.assertAlmostEqual(gap, 0.003, places=6)
        mujoco.mj_step(self.model, self.data, nstep=round(1 / self.model.opt.timestep))
        mujoco.mj_forward(self.model, self.data)
        self.assertEqual(self.supported_objects(), TABLE_OBJECTS)

    def test_track_footprint_and_chassis_clearance(self):
        model, data = self.model, self.data
        mujoco.mj_forward(model, data)
        wheels = [model.body(f"wheel_{side}{i}").geomadr[0] for side in ("L", "R") for i in range(4)]
        centers, sizes = data.geom_xpos[wheels], model.geom_size[wheels]
        length = max(centers[:, 0] + sizes[:, 0]) - min(centers[:, 0] - sizes[:, 0])
        width = max(centers[:, 1] + sizes[:, 1]) - min(centers[:, 1] - sizes[:, 1])
        self.assertAlmostEqual(length, 0.55)
        self.assertAlmostEqual(width, 0.50)
        chassis = model.geom("chassis").id
        for wheel in wheels:
            self.assertGreater(mujoco.mj_geomDistance(model, data, chassis, wheel, 1, None), 0.009)

    def test_25_cm_sphere_settles_on_floor_and_can_roll(self):
        model, data = self.model, self.data
        ball = model.geom("cargo_sphere")
        joint = model.body("obj_sphere").jntadr[0]
        floor = model.geom("floor").id
        self.assertEqual(model.jnt_type[joint], mujoco.mjtJoint.mjJNT_FREE)
        self.assertEqual(ball.type[0], mujoco.mjtGeom.mjGEOM_SPHERE)
        self.assertAlmostEqual(ball.size[0], 0.25)
        mujoco.mj_forward(model, data)
        self.assertAlmostEqual(mujoco.mj_geomDistance(model, data, ball.id, floor, 1, None), 0.003)
        initial_xy = data.geom_xpos[ball.id, :2].copy()
        mujoco.mj_step(model, data, nstep=round(1 / model.opt.timestep))
        mujoco.mj_forward(model, data)
        pairs = [set(c.geom) - {ball.id} for c in data.contact if ball.id in c.geom]
        self.assertEqual(pairs, [{floor}])
        load = tray_transfer.normal_force(model, data, ball.id, floor)
        self.assertAlmostEqual(load, 9.81, delta=0.05)
        np.testing.assert_allclose(data.geom_xpos[ball.id, :2], initial_xy, atol=1e-5)
        data.joint(joint).qvel[0] = 0.25
        mujoco.mj_step(model, data, nstep=round(0.2 / model.opt.timestep))
        mujoco.mj_forward(model, data)
        self.assertGreater(data.geom_xpos[ball.id, 0] - initial_xy[0], 0.01)
        self.assertGreater(data.joint(joint).qvel[4], 0.1)

    def test_box_rests_inside_open_tray(self):
        model, data = self.model, self.data
        mujoco.mj_forward(model, data)
        tray = model.body("obj_tray")
        self.assertEqual(model.jnt_type[tray.jntadr[0]], mujoco.mjtJoint.mjJNT_FREE)
        box_pose = model.jnt_qposadr[model.body("obj_box").jntadr[0]]
        data.qpos[box_pose:box_pose + 3] = data.body("obj_tray").xpos + [0, 0, 0.08]
        mujoco.mj_step(model, data, nstep=1000)
        mujoco.mj_forward(model, data)
        floor = model.geom("tray_floor").id
        box = model.body("obj_box").geomadr[0]
        load = 0.0
        for i, c in enumerate(data.contact):
            if {c.geom1, c.geom2} == {floor, box}:
                force = np.zeros(6)
                mujoco.mj_contactForce(model, data, i, force)
                load += force[0]
        self.assertAlmostEqual(load, 0.25 * 9.81, delta=0.1)
        self.assertAlmostEqual(data.body("obj_box").xpos[2] - data.geom("tray_floor").xpos[2],
                               0.043, delta=0.002)
        self.assertIn("obj_tray", self.supported_objects())
        self.assertNotIn("obj_box", self.supported_objects())

    def test_sphere_mission_turns_and_drives_with_load_held(self):
        rows, wheel_commands = [], {}
        direction = None
        origins = None
        def observe(data, row):
            nonlocal direction, origins
            phase = row["phase"]
            if phase in ("sphere_turn", "sphere_drive"):
                command = (data.actuator("drive_L0").ctrl[0], data.actuator("drive_R0").ctrl[0])
                if max(map(abs, command)) > 0.2:
                    wheel_commands[phase] = command
            if phase == "sphere_turn" and row["result"] == "passed":
                base = data.body("base")
                direction = base.xmat.reshape(3, 3)[:2, 0].copy()
                direction /= np.linalg.norm(direction)
                origins = base.xpos[:2].copy(), data.body("obj_sphere").xpos[:2].copy()

        self.assertTrue(sphere_carry.run(self.model, self.data, 30, on_log=rows.append, on_frame=observe))
        passed = [r for r in rows if r["result"] == "passed"]
        self.assertEqual([r["phase"] for r in passed], list(sphere_carry.PHASES))
        grasp = passed[2]
        self.assertGreater(min(grasp["left_contact_n"], grasp["right_contact_n"]), 0.1)
        self.assertFalse(grasp["assist_active"])
        self.assertLess(np.prod(wheel_commands["sphere_turn"]), 0)
        self.assertGreater(min(wheel_commands["sphere_drive"]), 0)
        final = passed[-1]
        self.assertAlmostEqual(final["loaded_turn_deg"], 25, delta=1.5)
        for name, origin, metric in zip(("base", "obj_sphere"), origins, ("base_travel_m", "sphere_travel_m")):
            displacement = (self.data.body(name).xpos[:2] - origin) @ direction
            self.assertGreaterEqual(displacement, 1.0)
            self.assertAlmostEqual(final[metric], displacement)
        self.assertGreaterEqual(final["min_carry_clearance_m"], 0.10)
        self.assertGreaterEqual(final["held_s"], 1.0)
        self.assertTrue(final["assist_active"])
        self.assertEqual(final["other_contacts"], [])
        self.assertLessEqual(max(r["max_hand_assist_n"] for r in rows), sphere_carry.FORCE_LIMIT + 1e-9)
        np.testing.assert_allclose(self.data.qfrc_applied, 0, atol=1e-10)

    def test_sphere_requires_both_hands_to_start_assist(self):
        contacts = sphere_carry.SphereCarry.contacts
        def one_hand(mission):
            forces, points, other = contacts(mission)
            forces[1], points[1] = 0.0, None
            return forces, points, other

        rows = []
        with patch.object(sphere_carry.SphereCarry, "contacts", one_hand):
            self.assertFalse(sphere_carry.run(self.model, self.data, 10, on_log=rows.append))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("sphere_grasp", "timeout"))
        self.assertFalse(any(r["assist_active"] for r in rows))

    def test_dropped_sphere_cannot_count_as_carried(self):
        step = mujoco.mj_step
        model, data = self.model, self.data
        drop = False
        def observe(state, row):
            nonlocal drop
            if row["phase"] == "sphere_drive" and row["base_travel_m"] > 0.02:
                drop = True
        def step_and_drop(model, data):
            step(model, data)
            if drop:
                pose = data.joint(model.body("obj_sphere").jntadr[0]).qpos
                pose[2] = model.geom("cargo_sphere").size[0]

        rows = []
        with patch.object(mujoco, "mj_step", step_and_drop):
            self.assertFalse(sphere_carry.run(model, data, 30, on_log=rows.append, on_frame=observe))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("sphere_drive", "lost_clearance"))
        self.assertLess(rows[-1]["sphere_clearance_m"], 0.10)
        for side in "LR":
            self.assertEqual(data.actuator(f"drive_{side}0").ctrl[0], 0.0)
        np.testing.assert_allclose(data.qfrc_applied, 0, atol=1e-10)

    def test_box_hits_each_of_the_four_inner_rims(self):
        model = self.model
        for name, axis, sign in [("front", 0, -1), ("back", 0, 1), ("right", 1, -1), ("left", 1, 1)]:
            with self.subTest(rim=name):
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)
                box = model.body("obj_box")
                joint = data.joint(box.jntadr[0])
                rim = model.geom("tray_" + name)
                face = abs(rim.pos[axis]) - rim.size[axis]
                joint.qpos[:3] = data.geom("tray_floor").xpos + [0, 0, 0.043]
                joint.qpos[axis] += sign * (face - model.geom_size[box.geomadr[0], axis] - 0.004)
                joint.qvel[axis] = sign * 0.5
                forces = []
                for _ in range(40):
                    mujoco.mj_step(model, data)
                    forces.append(tray_transfer.normal_force(model, data, rim.id, box.geomadr[0]))
                self.assertGreater(max(forces), 0.1)

    def test_parking_and_lift(self):
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertTrue(warehouse.run(self.model, self.data, 18.0))
        passed = [r for r in rows if r["result"] == "passed"]
        self.assertEqual([r["phase"] for r in passed], ["settle", "approach", "raise", "lower"])
        for row in passed[1:]:
            self.assertLessEqual(row["park_error_m"], 0.03)
            self.assertLess(row["base_speed_m_s"], 0.02)
            self.assertGreaterEqual(row["held_s"], 0.5)
            self.assertLessEqual(abs(row["heading_error_rad"]), math.radians(3))
            self.assertLess(row["base_angular_speed_rad_s"], math.radians(2))
        self.assertAlmostEqual(passed[2]["lift_m"], 0.18, delta=0.02)
        self.assertAlmostEqual(passed[3]["lift_m"], 0.0, delta=0.02)

    def test_reversed_base_faces_table_before_lifting(self):
        base = self.data.joint("base_free").qpos
        base[:2] = [warehouse.PARK_X, warehouse.PARK_Y]
        base[3:] = [0, 0, 0, 1]  # 작업대를 등진 180도 자세
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertTrue(warehouse.run(self.model, self.data, 18))
        approach = [r for r in rows if r["phase"] == "approach"]
        self.assertGreater(abs(approach[0]["heading_error_rad"]), math.radians(90))
        self.assertEqual(approach[-1]["result"], "passed")
        self.assertLessEqual(abs(approach[-1]["heading_error_rad"]), math.radians(3))
        self.assertLess(approach[-1]["base_angular_speed_rad_s"], math.radians(2))
        self.assertLessEqual(approach[-1]["park_error_m"], 0.03)
        self.assertGreaterEqual(approach[-1]["held_s"], 0.5)

    def test_sideways_parking_from_both_directions(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                data = mujoco.MjData(self.model)
                pose = data.joint("base_free").qpos
                pose[:2] = [0.21, direction * 0.025]
                pose[3:] = [math.sqrt(0.5), 0, 0, direction * math.sqrt(0.5)]
                rows = []
                tags = tray_transfer.furniture_collision_tags(self.model)

                def observe(data, row):
                    self.assertIsNone(tray_transfer.furniture_contact(self.model, data, tags))

                self.assertTrue(warehouse.run(self.model, data, 25, on_log=rows.append, on_frame=observe))
                self.assertEqual({r["approach_waypoint"] for r in rows if r["phase"] == "approach"},
                                 {"clear", "centerline", "align", "final"})

    def test_deadline_expires_before_parking(self):
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 1.205))
        self.assertEqual(rows[-1]["phase"], "approach")
        self.assertEqual(rows[-1]["result"], "timeout")
        self.assertLessEqual(rows[-1]["t_s"], 1.205)
        self.assertIn("position", rows[-1]["unmet_conditions"])

    def test_reachable_box_contact_and_release(self):
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertTrue(warehouse.run(self.model, self.data, 18, touch_box=True))
        passed = {r["phase"]: r for r in rows if r["result"] == "passed"}
        self.assertGreater(passed["touch"]["index_box_force_n"], 0.0)
        self.assertGreaterEqual(passed["touch"]["held_s"], 0.5)
        self.assertFalse(passed["retract"]["index_box_contact"])
        self.assertEqual(passed["retract"]["index_box_contact_s"], 0)
        self.assertEqual(self.supported_objects(), TABLE_OBJECTS)

    def test_original_box_position_cannot_pass_contact_check(self):
        box_joint = self.model.body("obj_box").jntadr[0]
        start = self.model.jnt_qposadr[box_joint]
        self.data.qpos[start:start + 2] = [1.0, 0.30]
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 15, touch_box=True))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("touch", "timeout"))
        self.assertFalse(rows[-1]["index_box_contact"])
        self.assertEqual(rows[-1]["index_box_force_n"], 0)
        self.assertEqual(rows[-1]["index_box_contact_s"], 0)

    def test_timeout_during_contact_reports_last_sample(self):
        reference = []
        warehouse.run(self.model, mujoco.MjData(self.model), 18, touch_box=True, on_log=reference.append)
        contact_pass = next(r["t_s"] for r in reference if r["phase"] == "touch" and r["result"] == "passed")
        deadline = round(contact_pass - 0.01, 2)
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, deadline, touch_box=True))
        last = rows[-1]
        self.assertEqual((last["phase"], last["result"]), ("touch", "timeout"))
        self.assertAlmostEqual(last["t_s"], deadline)
        self.assertTrue(last["index_box_contact"])
        self.assertGreater(last["index_box_force_n"], 0)
        self.assertAlmostEqual(last["index_box_contact_s"], 0.49, places=3)
        self.assertEqual(last["unmet_conditions"], ["contact_hold_time"])

    def test_assisted_transfer_releases_box_into_shelf_tray(self):
        model, data = self.model, self.data
        tray_transfer.place_tray_on_shelf(model, data)
        rows = []
        self.assertTrue(warehouse.run(model, data, 35, to_tray=True, on_log=rows.append))
        phases = [r for r in rows if r["result"] == "passed"]
        self.assertEqual([r["phase"] for r in phases],
                         ["settle", "approach", "raise", "touch", *tray_transfer.PHASES])
        touch, lift, released = phases[3], phases[4], phases[-1]
        self.assertGreater(touch["index_box_force_n"], 0)
        self.assertGreaterEqual(touch["held_s"], 0.5)
        self.assertGreaterEqual(lift["above_table_m"], 0.05)
        self.assertGreaterEqual(lift["held_s"], 1.0)
        self.assertTrue(lift["assist_active"])
        self.assertFalse(released["assist_active"])
        self.assertEqual(released["assist_force_n"], 0)
        self.assertGreaterEqual(released["held_s"], 1.0)
        self.assertGreater(released["rim_margin_m"], 0)
        self.assertAlmostEqual(released["tray_load_n"], 0.25 * 9.81, delta=0.1)
        self.assertAlmostEqual(released["shelf_load_n"], 0.55 * 9.81, delta=0.1)
        self.assertAlmostEqual(released["tray_load_kg"], .25, delta=.01)
        self.assertAlmostEqual(released["shelf_load_kg"], .55, delta=.01)
        np.testing.assert_allclose(data.qfrc_applied, 0, atol=1e-10)

    def test_offset_box_reaches_tray_with_compact_base(self):
        model, data = self.model, self.data
        data.joint(model.body("obj_box").jntadr[0]).qpos[0] += 0.02
        tray_transfer.place_tray_on_shelf(model, data)
        rows = []
        self.assertTrue(warehouse.run(model, data, 35, to_tray=True, adaptive=True, on_log=rows.append))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("release", "passed"))
        self.assertGreater(rows[-1]["rim_margin_m"], 0)
        self.assertAlmostEqual(rows[-1]["tray_load_n"], 0.25 * 9.81, delta=0.1)

    def test_interrupted_transfer_removes_only_the_grip_force(self):
        tray_transfer.place_tray_on_shelf(self.model, self.data)
        # 남아 있어야 할 사용자 외력과 정리해야 할 파지 보조력을 구분한다.
        external = self.data.qfrc_applied.copy()
        external[-1] = 0.00001
        self.data.qfrc_applied[:] = external
        rows = []
        self.assertFalse(warehouse.run(self.model, self.data, 12.55, to_tray=True, on_log=rows.append))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("lift_box", "timeout"))
        self.assertGreater(rows[-1]["assist_force_n"], 0)
        self.assertEqual(rows[-1]["unmet_conditions"], ["hold_time"])
        np.testing.assert_allclose(self.data.qfrc_applied, external, atol=1e-10)

    def test_release_rejects_rim_shelf_and_upside_down_tray(self):
        model = self.model
        for setup in ("inside", "rim", "shelf", "upside_down"):
            with self.subTest(setup=setup):
                data = mujoco.MjData(model)
                tray_transfer.place_tray_on_shelf(model, data)
                tray = data.joint(model.body("obj_tray").jntadr[0]).qpos
                if setup == "upside_down":
                    tray[3:] = [0, 1, 0, 0]
                mujoco.mj_forward(model, data)
                box = data.joint(model.body("obj_box").jntadr[0]).qpos
                box[:3] = tray[:3] + [0, 0, 0.08]
                box[3:] = tray[3:]
                if setup == "shelf":
                    box[:3] = [0.70, -1.05, 0.45]
                elif setup == "rim":
                    box[:2] += 0.125 * data.body("obj_tray").xmat.reshape(3, 3)[:2, 0]
                mujoco.mj_step(model, data, nstep=1000)
                mujoco.mj_forward(model, data)
                row = {}
                ready = tray_transfer.TrayTransfer(model, data).measure("release", row, explain=True)
                self.assertEqual(ready, setup == "inside")
                self.assertEqual(not row["unmet_conditions"], ready)
                if setup == "upside_down":
                    self.assertGreater(row["tray_load_n"], 2)  # 뒤집힌 밑면도 상자를 받칠 수 있다.
                    self.assertLess(row["floor_clearance_m"], 0)
                    self.assertIn("shelf_load", row["unmet_conditions"])

    def test_lost_assist_stops_before_driving(self):
        tray_transfer.place_tray_on_shelf(self.model, self.data)
        original = tray_transfer.TrayTransfer.apply_assist

        def displace_anchor(grip, period):
            grip.anchor[0] += 0.05
            original(grip, period)

        rows = []
        with patch.object(tray_transfer.TrayTransfer, "apply_assist", displace_anchor):
            self.assertFalse(warehouse.run(self.model, self.data, 35, to_tray=True, on_log=rows.append))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("lift_box", "lost_assisted_grip"))
        self.assertGreaterEqual(rows[-1]["spring_error_m"], 0.04)
        self.assertFalse(rows[-1]["assist_active"])
        self.assertEqual(rows[-1]["assist_force_n"], 0)
        np.testing.assert_allclose(self.data.qfrc_applied, 0, atol=1e-10)

    def test_rotating_in_place_during_lift_fails(self):
        step = mujoco.mj_step

        def rotate(model, data, nstep):
            step(model, data, nstep=nstep)
            if data.actuator("lift").ctrl[0] > 0:
                data.joint("base_free").qvel[5] = 0.2

        rows = []
        with patch.object(mujoco, "mj_step", rotate), patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 18))
        last = rows[-1]
        self.assertEqual((last["phase"], last["result"]), ("raise", "lost_parking_position"))
        self.assertLessEqual(last["park_error_m"], 0.03)
        self.assertLess(abs(last["heading_error_rad"]), math.radians(3))
        self.assertGreater(last["base_angular_speed_rad_s"], math.radians(2))

    def test_simulator_warning_stops_mission(self):
        messages = []
        self.addCleanup(mujoco.set_mju_user_warning, mujoco.get_mju_user_warning())
        mujoco.set_mju_user_warning(messages.append)
        self.data.qvel[0] = float("nan")
        mujoco.mj_step(self.model, self.data)
        self.assertTrue(messages)
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 1))
        self.assertEqual(rows[-1]["result"], "simulation_error")
        self.assertEqual(rows[-1]["reason"], "mjWARN_BADQVEL")

    def test_nonfinite_sensor_before_first_step(self):
        self.data.sensor("lift_height").data[0] = float("nan")
        rows = []
        with patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 1))
        self.assertEqual(rows[-1]["reason"], "non-finite sensordata")

    def test_parking_drift_during_lift_fails(self):
        step = mujoco.mj_step

        def displace(model, data, nstep):
            step(model, data, nstep=nstep)
            if data.actuator("lift").ctrl[0] > 0:
                data.joint("base_free").qpos[0] -= 0.08

        rows = []
        with patch.object(mujoco, "mj_step", displace), patch.object(warehouse, "emit", rows.append):
            self.assertFalse(warehouse.run(self.model, self.data, 18))
        self.assertEqual((rows[-1]["phase"], rows[-1]["result"]), ("raise", "lost_parking_position"))
