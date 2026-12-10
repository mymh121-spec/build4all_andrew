"""단일 강체 MJCF 화물을 읽고, 실제 형상의 투영 범위를 구한다."""
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np


class CargoModelError(ValueError):
    """화물 파일을 4통로 장면에서 사용할 수 없다."""


def projected_offsets(model, geom_id, rotation):
    """geom 중심을 기준으로 세 축에 투영한 최솟값과 최댓값."""
    kind = model.geom_type[geom_id]
    size = model.geom_size[geom_id]
    if kind == mujoco.mjtGeom.mjGEOM_MESH:
        mesh = model.geom_dataid[geom_id]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
        points = vertices @ rotation.T
        return points.min(axis=0), points.max(axis=0)
    if kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        span = np.full(3, size[0])
    elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        span = size[0] * np.hypot(rotation[:, 0], rotation[:, 1]) + size[1] * abs(rotation[:, 2])
    else:  # box
        span = abs(rotation) @ size
    return -span, span


def load_cargo(path):
    """MJCF의 물체 하나를 독립 컴파일해 초기 경계와 무게중심을 측정한다."""
    path = Path(path)
    if path.suffix.lower() != ".xml":
        raise CargoModelError("--cargo-model expects an MJCF .xml file; reference OBJ or binary STL in <asset>")
    try:
        root = ET.fromstring(path.read_bytes())
        # 한 물체의 물성만 가져온다. 임의의 장면 설정이나 제어기가 창고 장면에 섞이지 않게 한다.
        allowed = {"mujoco": {"asset", "worldbody"}, "asset": {"mesh"}, "worldbody": {"body"},
                   "body": {"freejoint", "geom"}, "geom": set(), "freejoint": set(), "mesh": set()}
        if root.tag != "mujoco" or any(child.tag not in allowed[node.tag] for node in root.iter() for child in node):
            raise ValueError("use <mujoco> with one free body and one collision geom (see docs/CARGO_LAB.md)")
        if any(len(root.findall(query)) != 1 for query in
               ("worldbody", "worldbody/body", "worldbody/body/freejoint", "worldbody/body/geom")):
            raise ValueError("one body with one <freejoint/> and one <geom> is required")
        geom = root.find("worldbody/body/geom")
        kind = geom.get("type", "sphere")
        if kind not in ("box", "sphere", "cylinder", "mesh"):
            raise ValueError("supported geom types: box, sphere, cylinder, mesh")
        if geom.get("mass") is None or not 0 < float(geom.get("mass")) < float("inf"):
            raise ValueError("set a finite positive geom mass in kg")
        if geom.get("contype", "1") != "1" or geom.get("conaffinity", "1") != "1":
            raise ValueError("keep the default collision masks for warehouse contact measurements")
        assets = {}
        meshes = root.findall("asset/mesh")
        if len(meshes) != int(kind == "mesh"):
            raise ValueError("a mesh geom requires one <asset><mesh>; primitives use no mesh file")
        for mesh in meshes:
            filename = mesh.get("file", "")
            if not filename:
                if not mesh.get("vertex", "").strip():
                    raise ValueError("supply a mesh file or inline MJCF vertices")
                continue
            relative = Path(filename)
            if relative.is_absolute() or relative.drive or ".." in relative.parts or relative.suffix.lower() not in (".obj", ".stl"):
                raise ValueError("mesh file must be a relative .obj or binary .stl inside the cargo folder")
            # 상대 경로를 XML 위치에서 해석하고 한글 경로의 파일도 Python으로 읽는다.
            mesh.set("name", mesh.get("name", relative.stem))
            alias = "warehouse_payload" + relative.suffix.lower()
            mesh.set("file", alias)
            assets[alias] = (path.parent / relative).read_bytes()
        root.find("worldbody/body").set("name", "cargo")
        geom.set("name", "box")
        spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"), assets=assets)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        g = model.geom("box").id
        low, high = projected_offsets(model, g, data.geom_xmat[g].reshape(3, 3))
        return spec, data.geom_xpos[g] + low, data.geom_xpos[g] + high, data.body("cargo").xipos.copy()
    except (OSError, ValueError, ET.ParseError) as error:
        raise CargoModelError(f"{path}: {error}") from error
