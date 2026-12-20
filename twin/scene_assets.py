"""Portable, metre-based scene data shared by Blender and the MuJoCo probe."""

import json
import math
from pathlib import Path

import numpy as np

FORMAT = "warehouse-scene-v1"
MOUNTS = ("R1_pick_boom", "R2_pick_boom", "roll_cage", *(f"rack_{i}" for i in range(5)))
FIXTURE = "aha/"
# Optional name prefixes distinguish stored stock from infrastructure in previews.
FIXTURE_COLORS = {
    "rack": [.12, .34, .56, 1],
    "beam": [.96, .49, .08, 1],
    "conveyor": [.29, .38, .43, 1],
    "pallet": [.66, .46, .24, 1],
    "cargo": [.82, .61, .36, 1],
    "forklift": [.97, .65, .08, 1],
    "cart": [.24, .56, .64, 1],
}
MAX_VERTICES = 100_000
MAX_TRIANGLES = 200_000


def _numbers(values, shape, label):
    a = np.asarray(values)
    if a.shape != shape or a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError(f"{label} 형식, 개수와 유한한 숫자 여부를 확인하세요.")
    return a


def validate(scene):
    if not isinstance(scene, dict) or scene.get("format") != FORMAT:
        raise ValueError(f"{FORMAT} 장면 파일이 필요합니다.")
    if set(scene) - {"format", "fixtures", "part"}:
        raise ValueError("장면 필드는 format, fixtures, part만 지원합니다.")
    boxes, part = scene.get("fixtures", []), scene.get("part")
    if not isinstance(boxes, list) or len(boxes) > 256 or (not boxes and part is None):
        raise ValueError("고정물 1~256개 또는 부품이 필요합니다.")
    names = set()
    for b in boxes:
        if not isinstance(b, dict) or set(b) != {"name", "center_m", "size_m", "yaw_deg"}:
            raise ValueError("고정물에는 name, center_m, size_m, yaw_deg가 필요합니다.")
        name = b["name"]
        if not isinstance(name, str) or not name.strip() or "\0" in name or name in names:
            raise ValueError("고정물 이름은 비어 있거나 중복될 수 없습니다.")
        names.add(name)
        center = _numbers(b["center_m"], (3,), "center_m")
        size = _numbers(b["size_m"], (3,), "size_m")
        _numbers(b["yaw_deg"], (), "yaw_deg")
        if min(size) < .001 or max(size) > 50 or max(abs(center)) > 50:
            raise ValueError(f"{name} 위치 또는 크기가 창고 범위를 벗어납니다. m 단위를 확인하세요.")
    if part is None:
        return scene
    if not isinstance(part, dict) or set(part) != {"mounts", "offset_m", "vertices_m", "faces"}:
        raise ValueError("부품에는 mounts, offset_m, vertices_m, faces가 필요합니다.")
    mounts = part["mounts"]
    if (not isinstance(mounts, list) or not mounts or any(m not in MOUNTS for m in mounts)
            or len(mounts) != len(set(mounts))):
        raise ValueError("부품 장착 위치 또는 중복을 확인하세요.")
    if max(abs(_numbers(part["offset_m"], (3,), "offset_m"))) > 5:
        raise ValueError("부품 중심이 장착 기준점에서 너무 멉니다.")
    v, f = part["vertices_m"], part["faces"]
    if not isinstance(v, list) or not isinstance(f, list) or not (
            4 <= len(v) <= MAX_VERTICES and 4 <= len(f) <= MAX_TRIANGLES):
        raise ValueError(f"부품은 정점 4~{MAX_VERTICES}개, 삼각형 4~{MAX_TRIANGLES}개를 지원합니다.")
    verts = _numbers(v, (len(v), 3), "vertices_m").astype(float)
    faces = _numbers(f, (len(f), 3), "faces")
    if faces.dtype.kind not in "iu" or faces.min() < 0 or faces.max() >= len(v):
        raise ValueError("삼각형의 정점 번호를 확인하세요.")
    if np.max(np.abs(verts)) > 5 or np.linalg.matrix_rank(verts - verts[0]) < 3:
        raise ValueError("부품은 3차원 입체여야 합니다. 중심과 m 단위를 확인하세요.")
    a, b, c = verts[faces].transpose(1, 0, 2)
    if np.any(np.linalg.norm(np.cross(b - a, c - a), axis=1) == 0):
        raise ValueError("면적이 0인 삼각형을 제거하세요.")
    return scene


def read_scene(path):
    path = Path(path)
    if path.stat().st_size > 32 * 1024 * 1024:
        raise ValueError("장면 파일이 32 MiB를 넘습니다. 메시를 단순화하세요.")
    return validate(json.loads(path.read_text(encoding="utf-8-sig")))


def attach_scene(spec, scene):
    import mujoco

    validate(scene)
    for b in scene.get("fixtures", []):
        a = math.radians(b["yaw_deg"]) / 2
        color = FIXTURE_COLORS.get(b["name"].partition("/")[0], [.68, .32, .17, 1])
        spec.worldbody.add_geom(
            name=FIXTURE + b["name"], type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=b["center_m"], size=np.array(b["size_m"]) / 2,
            quat=[math.cos(a), 0, 0, math.sin(a)], rgba=color,
        )
    if part := scene.get("part"):
        spec.add_mesh(name="dust_part", uservert=np.ravel(part["vertices_m"]),
                      userface=np.ravel(part["faces"]), inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_CONVEX)
        for mount in part["mounts"]:
            spec.body(mount).add_geom(
                name="dust/" + mount, type=mujoco.mjtGeom.mjGEOM_MESH, meshname="dust_part",
                pos=part["offset_m"], rgba=[.05, .78, .82, 1], mass=0, contype=0, conaffinity=0,
            )
