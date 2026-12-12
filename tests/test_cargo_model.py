import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples" / "cargo"
sys.path.insert(0, str(ROOT / "twin"))
from build_scene import build
from cargo_model import CargoModelError, load_cargo, projected_offsets
from rack_inspection import RackInspection


def settled(model):
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=round(1 / model.opt.timestep))
    mujoco.mj_forward(model, data)
    return RackInspection(model).sample(data)


class CargoFileTest(unittest.TestCase):
    def test_lesson_objects_on_top(self):
        for name, height, force in (("parcel.xml", 2.70, 7.3575), ("carton.xml", 2.76, 4.905)):
            with self.subTest(name=name):
                model, _ = build(four_aisles=True, rack_height_m=2.5, cargo_model=EXAMPLES / name)
                row = settled(model)
                self.assertEqual((row["cargo_state"], row["cargo_rack"]), ("supported", 3))
                self.assertAlmostEqual(row["cargo_top_m"], height, delta=0.001)
                self.assertAlmostEqual(row["cargo_support_n"], force, delta=0.02)
                self.assertAlmostEqual(row["cargo_mass_kg"], force / 9.81)
                self.assertAlmostEqual(row["cargo_load_kg"], row["cargo_mass_kg"], delta=.002)

    def test_obj_offset_origin_and_rotation(self):
        model, _ = build(four_aisles=True, rack_height_m=2.5, cargo_layout="overhang", cargo_model=EXAMPLES / "carton.xml")
        row = settled(model)
        self.assertEqual(row["cargo_state"], "overhang")
        self.assertAlmostEqual(row["cargo_margin_m"], -0.05, delta=0.001)
        data = mujoco.MjData(model)
        joint = model.body("rack_top_cargo").jntadr[0]
        data.joint(joint).qpos[3:] = [2**-0.5, 2**-0.5, 0, 0]
        mujoco.mj_forward(model, data)
        geom = model.geom("rack_top_box").id
        lo, hi = projected_offsets(model, geom, data.geom_xmat[geom].reshape(3, 3))
        self.assertAlmostEqual(hi[2] - lo[2], 0.14, places=5)

    def test_round_geometry_projection(self):
        for kind, size, expected in (("sphere", ".25", (.25, .25, .25)),
                                     ("cylinder", ".1 .2", (.1, .2, .1))):
            xml = f'<mujoco><worldbody><geom type="{kind}" size="{size}"/></worldbody></mujoco>'
            model = mujoco.MjModel.from_xml_string(xml)
            rotation = np.array([[1,0,0], [0,0,-1], [0,1,0]])
            lo, hi = projected_offsets(model, 0, rotation)
            np.testing.assert_allclose(hi, expected)
            np.testing.assert_allclose(-lo, expected)

    def test_binary_stl_and_relative_unicode_path(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / "교육 자료"
            folder.mkdir()
            mesh = folder / "모형.stl"
            vertices = [(0,0,0), (200,0,0), (0,140,0), (0,0,260)]
            with mesh.open("wb") as out:
                out.write(bytes(80) + struct.pack("<I", 4))
                for a,b,c in ((0,2,1), (0,1,3), (0,3,2), (1,2,3)):
                    out.write(struct.pack("<12fH", 0,0,0, *vertices[a], *vertices[b], *vertices[c], 0))
            path = folder / "화물.xml"
            path.write_text((EXAMPLES / "carton.xml").read_text().replace("carton.obj", mesh.name), encoding="utf-8")
            model, _ = build(four_aisles=True, rack_height_m=2.5, cargo_model=path)
            row = settled(model)
            self.assertAlmostEqual(row["cargo_top_m"], 2.76, delta=0.001)
            self.assertAlmostEqual(row["cargo_support_n"], 4.905, delta=0.02)

    def test_invalid_files_and_empty_layout(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "invalid.xml"
            for xml in ("<bad/>", (EXAMPLES / "carton.xml").read_text(),
                        (EXAMPLES / "parcel.xml").read_text().replace('mass="0.75"', 'mass="0"')):
                path.write_text(xml, encoding="utf-8")
                with self.assertRaises(CargoModelError):
                    load_cargo(path)
        with self.assertRaises(CargoModelError):
            build(four_aisles=True, cargo_layout="empty", cargo_model=EXAMPLES / "parcel.xml")
        with self.assertRaises(CargoModelError):
            build(cargo_model=EXAMPLES / "parcel.xml")

    def test_floor_preset_through_cli(self):
        proc = subprocess.run([sys.executable, ROOT / "twin" / "run_warehouse.py", "--four-aisles",
                               "--cargo-model", EXAMPLES / "carton.xml", "--cargo-layout", "floor"],
                              capture_output=True, timeout=60)
        self.assertEqual(proc.returncode, 1, proc.stderr)
        last = json.loads(proc.stdout.splitlines()[-1])
        self.assertEqual((last["result"], last["cargo_state"]), ("obstacle_stop", "on_floor"))
        self.assertGreater(last["front_range_m"], 0.15)
