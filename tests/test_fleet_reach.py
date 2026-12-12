import sys
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "twin"))
from fleet import run
from fleet_reach import configure_camera, draw_reach, travel
from fleet_scene import CAM_X, build_fleet, sector_xy, slot_xy, tag_x
from robot_probe import measure
from sector_stock import CAPACITY, LEVEL_HEIGHTS, SECTORS


class ReachTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.order = {"PARTS": 1}
        cls.stock = [{"id": 1, "sector": "1-R-2-3", "slot": 1, "sku": "PARTS"}]
        cls.model = build_fleet(cls.stock, order=cls.order, cart_station="P-01")

    def test_corners_track_the_rotated_base_at_any_extension(self):
        m = self.model
        d = mujoco.MjData(m)
        for robot, yaw in (("R1", .8), ("R2", -1.5)):
            base = d.joint(robot + "_base_free").qpos
            base[:2] += [.4, -.2]
            base[3:] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
            reach = d.joint(robot + "_reach").qpos
            mast = d.joint(robot + "_mast").qpos
            reach[0], mast[0] = .53, 1.35
            mujoco.mj_forward(m, d)
            start, arm, lift = travel(m, d, robot)
            for i, end in enumerate(m.joint(robot + "_reach").range):
                for j, height in enumerate(m.joint(robot + "_mast").range):
                    reach[0], mast[0] = end, height
                    mujoco.mj_forward(m, d)
                    np.testing.assert_allclose(d.site(robot + "_tool_face").xpos, start + i * arm + j * lift)

    def test_tool_marker_matches_all_shelf_slots_at_ideal_alignment(self):
        m = self.model
        d = mujoco.MjData(m)
        scene = mujoco.MjvScene(m, maxgeom=64)
        for robot in ("R1", "R2"):
            base = d.joint(robot + "_base_free").qpos
            reach = d.joint(robot + "_reach").qpos
            mast = d.joint(robot + "_mast").qpos
            for code, sector in SECTORS.items():
                sign = sector.sign
                base[:2] = [tag_x(code) - sign * CAM_X, sector_xy(code)[1]]
                base[3:] = [1, 0, 0, 0] if sign == 1 else [0, 0, 0, 1]
                reach[0] = mast[0] = 0
                mujoco.mj_forward(m, d)
                origin, arm, lift = travel(m, d, robot)
                z = LEVEL_HEIGHTS[sector.level - 1] + .060
                for slot in range(1, CAPACITY + 1):
                    with self.subTest(robot=robot, sector=code, slot=slot):
                        target = np.array([*slot_xy(code, slot), z])
                        reach[0] = sign * (target[0] - origin[0])
                        mast[0] = z - origin[2]
                        self.assertTrue(0 <= reach[0] <= np.linalg.norm(arm))
                        self.assertTrue(0 <= mast[0] <= np.linalg.norm(lift))
                        mujoco.mj_forward(m, d)
                        scene.ngeom = 0
                        draw_reach(scene, m, d, robot)
                        np.testing.assert_allclose(scene.geoms[scene.ngeom - 2].pos, target, atol=1e-6)
                        self.assertIn(f"{z:.2f} m", scene.geoms[scene.ngeom - 1].label)

    def test_selected_outlines_do_not_move_the_model(self):
        m = self.model
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        initial = d.qpos.copy()
        scene = mujoco.MjvScene(m, maxgeom=150)
        for selected in ("R1", "R2", "both"):
            scene.ngeom = 0
            legend = draw_reach(scene, m, d, selected)
            labels = [g.label for g in scene.geoms[:scene.ngeom] if g.type == mujoco.mjtGeom.mjGEOM_LABEL]
            for name in ("R1", "R2"):
                self.assertEqual(any(s.startswith(name) for s in labels), selected in (name, "both"))
                self.assertEqual(name in legend, selected in (name, "both"))
            self.assertGreater(scene.ngeom, len(labels))
        scene.ngeom = scene.maxgeom - 2
        self.assertIn("scene full", draw_reach(scene, m, d, "both"))
        self.assertEqual(scene.ngeom, scene.maxgeom - 2)
        np.testing.assert_array_equal(d.qpos, initial)

    def test_camera_tracks_selected_robot_and_keeps_default_without_outline(self):
        m = self.model
        cam = mujoco.MjvCamera()
        for name, side in (("R1", "R"), ("R2", "L")):
            configure_camera(cam, m, name, side=side)
            self.assertEqual(cam.type, mujoco.mjtCamera.mjCAMERA_TRACKING)
            self.assertEqual(cam.trackbodyid, m.body(name + "_base").id)
            np.testing.assert_array_equal(cam.lookat, m.body(cam.trackbodyid).pos)
        configure_camera(cam, m, "both")
        self.assertEqual(cam.type, mujoco.mjtCamera.mjCAMERA_FREE)
        self.assertGreater(cam.distance, 15)
        configure_camera(cam, m, None)
        np.testing.assert_array_equal(cam.lookat, [2, 0, .4])
        self.assertEqual((cam.distance, cam.azimuth, cam.elevation), (15, 90, -65))

    def test_viewer_refresh_keeps_physics_and_scan_scene_separate(self):
        m = self.model
        window = Mock()
        window.lock.return_value = nullcontext()
        window.user_scn = mujoco.MjvScene(m, maxgeom=128)
        counts = []
        window.sync.side_effect = lambda: counts.append(window.user_scn.ngeom)
        states = []
        for viewer in (None, window):
            d = mujoco.MjData(m)
            result, _ = run(m, d, self.stock, .04, viewer=viewer, show_reach="both",
                            stock=self.stock, order=self.order, on_log=lambda _: None)
            self.assertEqual(result["result"], "timeout")
            states.append(d.qpos.copy())
        self.assertGreater(len(counts), 1)
        self.assertEqual(min(counts), max(counts))
        self.assertGreater(min(counts), 0)
        np.testing.assert_array_equal(*states)

    def test_robot_probe_does_not_count_a_timeout_as_a_pick(self):
        for robot in ("R1", "R2"):
            row = measure(robot, "1-R-2-3", .30, timeout=.02)
            self.assertEqual((row["robot"], row["result"]), (robot, "timeout"))
            self.assertNotIn("offset_mm", row)
            self.assertIsNone(row["lifted_at_s"])
            self.assertIsNone(row["at_cart_s"])
            self.assertEqual(len(row["base_xy_m"]), 2)
        for mass in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                measure("R1", "1-R-2-3", mass)
        with self.assertRaises(ValueError):
            measure("R2", "1-R-2-4", .3)

    def test_pick_stays_on_the_requested_robot(self):
        row = measure("R2", "1-R-2-3", .30, timeout=150)
        self.assertEqual(row["result"], "placed", row)
        self.assertLess(0, row["lifted_at_s"])
        self.assertLess(row["lifted_at_s"], row["at_cart_s"])
        self.assertLess(row["at_cart_s"], row["t_s"])
        self.assertGreater(row["tool_z_m"], 0)
        self.assertLess(row["offset_mm"], 23)
        self.assertFalse(row["outside_registration_range"])
        self.assertGreater(row["battery"]["used_pct"], 0)
