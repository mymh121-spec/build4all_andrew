"""장면을 잠시 시뮬레이션한 뒤 PNG로 렌더링해 확인한다.  python twin/render_check.py [초] [출력경로]"""
import argparse
import math
import struct
import sys
import zlib
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).parent))
from build_scene import build  # noqa: E402
from simulation import check_state, duration


def write_png(path, rgb):
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
    Path(path).write_bytes(png)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seconds", nargs="?", type=duration, default=2.0)
    parser.add_argument("output", nargs="?", type=Path, default=Path("render.png"))
    args = parser.parse_args()
    model, _ = build()
    data = mujoco.MjData(model)
    for _ in range(math.ceil(args.seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
        check_state(data)
    mujoco.mj_forward(model, data)  # 0초를 포함해 출력할 프레임의 좌표를 갱신한다.
    check_state(data)
    print("base z:", round(float(data.qpos[2]), 3))
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.4, 0, 0.5]
    cam.distance, cam.azimuth, cam.elevation = 3.0, 140, -20
    with mujoco.Renderer(model, 720, 1280) as renderer:
        renderer.update_scene(data, cam)
        write_png(args.output, renderer.render())
    print("saved", args.output)


if __name__ == "__main__":
    main()
