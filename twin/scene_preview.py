"""적재 시험 전에 고정물 위치와 각 부품의 장착 방향을 정지 화면으로 확인한다."""

import argparse
from pathlib import Path

import mujoco
import numpy as np
from fleet_scene import build_fleet
from render_check import write_png
from scene_assets import FIXTURE, read_scene


def preview(scene, output):
    model = build_fleet([], cart_station="P-01", scene=scene)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    output.mkdir(parents=True, exist_ok=True)
    with mujoco.Renderer(model, 720, 1280, max_geom=model.ngeom + 256) as renderer:
        def capture(name, focus, distance, azimuth, elevation):
            cam = mujoco.MjvCamera()
            cam.lookat[:] = focus
            cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
            renderer.update_scene(data, cam)
            write_png(output / name, renderer.render())
            print(output / name)

        capture("warehouse.png", (3.5, 0, .75), 18.5, 90, -65)
        for i, box in enumerate(scene.get("fixtures", []), start=1):
            geom = model.geom(FIXTURE + box["name"])
            center = data.geom_xpos[geom.id]
            bases = [data.body(robot + "_base").xpos for robot in ("R1", "R2")]
            nearest = min(bases, key=lambda p: np.linalg.norm(center - p))
            focus = center.copy()
            if np.linalg.norm(center - nearest) < 3:
                focus[:2] = (center[:2] + nearest[:2]) / 2
            capture(f"fixture-{i}.png", focus, max(5, 3.5 * float(geom.rbound[0])), 109, -32)
        for mount in scene.get("part", {}).get("mounts", []):
            geom = model.geom("dust/" + mount)
            capture(f"{mount}.png", data.geom_xpos[geom.id], max(.06, 3.5 * float(geom.rbound[0])), -60, -37)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--output", type=Path, help="미리보기 폴더")
    args = parser.parse_args()
    try:
        preview(read_scene(args.scene), args.output or Path("real2sim-local") / args.scene.stem)
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
