"""AHa-3D 장면과 Dust GLB 한 개를 MuJoCo 창고 시험용 JSON으로 변환한다."""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scene_assets import FORMAT, MAX_TRIANGLES, MAX_VERTICES, MOUNTS, validate


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fixture(name, points_m, heading, anchor_m, place_m, yaw_deg):
    """Fit an upright box aligned with the object's projected local X axis."""
    axes = rotation(heading)
    local = points_m @ axes
    low, high = local.min(axis=0), local.max(axis=0)
    center = axes @ ((low + high) / 2)
    position = rotation(math.radians(yaw_deg)) @ (center - anchor_m) + place_m
    return {"name": name, "center_m": position.round(7).tolist(), "size_m": (high - low).round(7).tolist(),
            "yaw_deg": round(math.degrees(heading) + yaw_deg, 6)}


def open_room(bpy, path):
    if path.suffix.lower() == ".json":
        result = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(result, dict) or not isinstance(result.get("scene"), str):
            raise ValueError("AHa-3D 결과 JSON에 scene 경로가 없습니다.")
        path = path.parent / result["scene"]
    if path.suffix.lower() != ".blend" or not path.is_file():
        raise ValueError(f"Blender 장면을 찾을 수 없습니다. {path}")
    bpy.ops.wm.open_mainfile(filepath=str(path.resolve()), load_ui=False, use_scripts=False)
    return {obj.name: obj for obj in bpy.context.scene.objects if obj.type == "MESH"}


def geometry(obj, graph, *, triangles=False):
    """Evaluate modifiers and parent transforms before taking any measurements."""
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    try:
        if not mesh.vertices:
            raise ValueError(f"{obj.name}에 정점이 없습니다.")
        matrix = np.asarray(evaluated.matrix_world)
        points = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
        mesh.vertices.foreach_get("co", points)
        world = points.reshape(-1, 3) @ matrix[:3, :3].T + matrix[:3, 3]
        if not triangles:
            return world, math.atan2(matrix[1, 0], matrix[0, 0])
        mesh.calc_loop_triangles()
        indices = np.empty(len(mesh.loop_triangles) * 3, dtype=np.int32)
        mesh.loop_triangles.foreach_get("vertices", indices)
        faces = indices.reshape(-1, 3)
        return world, faces[:, ::-1] if np.linalg.det(matrix[:3, :3]) < 0 else faces
    finally:
        evaluated.to_mesh_clear()


def dust_part(bpy, args):
    from mathutils import Euler

    if args.dust.suffix.lower() != ".glb" or not args.dust.is_file():
        raise ValueError("Dust의 GLB 파일을 지정하세요.")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if "FINISHED" not in bpy.ops.import_scene.gltf(filepath=str(args.dust.resolve())):
        raise ValueError("GLB를 열 수 없습니다.")
    graph = bpy.context.evaluated_depsgraph_get()
    vertices, faces = [], []
    nv = nf = 0
    for obj in bpy.context.scene.objects:
        if obj.type != "MESH":
            continue
        v, f = geometry(obj, graph, triangles=True)
        if not len(f):
            continue
        vertices.append(v)
        faces.append(f + nv)
        nv += len(v)
        nf += len(f)
        if nv > MAX_VERTICES or nf > MAX_TRIANGLES:
            raise ValueError("GLB를 단순화한 뒤 다시 시도하세요.")
    if not vertices:
        raise ValueError("GLB에 삼각형 메시가 없습니다.")
    points = np.vstack(vertices)
    bounds = np.ptp(points, axis=0)
    if not 0 < args.size_mm <= 5000 or not bounds.max() > 0:
        raise ValueError("부품의 가장 긴 변을 0 초과 5000 이하의 mm 값으로 지정하세요.")
    # Blender's glTF importer performs the Y-up to Z-up conversion.
    points -= (points.min(axis=0) + points.max(axis=0)) / 2
    points *= args.size_mm / 1000 / bounds.max()
    points = points @ np.array(Euler(np.radians(args.rotate_deg), "XYZ").to_matrix()).T
    return {"mounts": args.mount, "offset_m": (np.array(args.offset_mm) / 1000).tolist(),
            "vertices_m": points.round(8).tolist(), "faces": np.vstack(faces).tolist()}


def convert(args):
    import bpy

    scene = {"format": FORMAT, "fixtures": []}
    if args.aha:
        objects = open_room(bpy, args.aha)
        scale = bpy.context.scene.unit_settings.scale_length
        if args.list_objects:
            for obj in objects.values():
                print(obj.name, "m", *(round(d * scale, 4) for d in obj.dimensions))
            return
        graph = bpy.context.evaluated_depsgraph_get()
        for name in args.objects:
            if name not in objects:
                raise ValueError(f"{name} 메시를 찾을 수 없습니다. --list-objects로 이름을 확인하세요.")
            points, heading = geometry(objects[name], graph)
            scene["fixtures"].append(fixture(name, points * scale, heading, args.anchor_m,
                                             args.place_m, args.yaw_deg))
    if args.dust:
        scene["part"] = dust_part(bpy, args)
    validate(scene)
    output = args.output
    if output.suffix.lower() != ".json" or (args.aha and output.resolve() == args.aha.resolve()):
        raise ValueError("원본과 다른 .json 출력 경로를 지정하세요.")
    data = json.dumps(scene, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(data + "\n", encoding="utf-8")
    print(output, scene["fixtures"], "triangles", len(scene.get("part", {}).get("faces", [])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--aha", type=Path, help=".blend 또는 scene이 있는 AHa-3D 결과 JSON")
    parser.add_argument("--list-objects", action="store_true")
    parser.add_argument("--object", dest="objects", action="append", help="고정물 메시 이름. 여러 번 지정 가능")
    parser.add_argument("--anchor-m", nargs=3, type=float, default=(0, 0, 0), help="촬영 공간의 기준점")
    parser.add_argument("--place-m", nargs=3, type=float, default=(0, 0, 0), help="창고에서 기준점이 놓일 위치")
    parser.add_argument("--yaw-deg", type=float, default=0)
    parser.add_argument("--dust", type=Path, help="Dust에서 내보낸 GLB")
    parser.add_argument("--size-mm", type=float, help="부품의 가장 긴 변")
    parser.add_argument("--mount", action="append", choices=MOUNTS)
    parser.add_argument("--offset-mm", type=float, nargs=3, default=(0, 0, 0))
    parser.add_argument("--rotate-deg", type=float, nargs=3, default=(0, 0, 0))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.list_objects:
        if not args.aha:
            parser.error("--list-objects에는 --aha가 필요합니다.")
    else:
        if not args.output or not (args.aha or args.dust):
            parser.error("--aha 또는 --dust 입력과 --output이 필요합니다.")
        if bool(args.aha) != bool(args.objects):
            parser.error("--aha와 --object를 함께 지정하세요.")
        if args.dust and (not args.mount or args.size_mm is None):
            parser.error("--dust에는 --mount와 --size-mm가 필요합니다.")
        if not args.dust and (args.mount or args.size_mm is not None):
            parser.error("--mount와 --size-mm에는 --dust가 필요합니다.")
    try:
        convert(args)
    except ModuleNotFoundError as error:
        sys.exit(f"{error}. Blender bpy가 설치된 Python 환경을 사용하세요.")
    except (OSError, ValueError, RuntimeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
