"""장면을 잠시 시뮬레이션한 뒤 PNG로 렌더링해 확인한다.  python twin/render_check.py [초] [출력경로]"""
import struct
import sys
import zlib
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from build_scene import build  # noqa: E402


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
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("render.png")
    model, _ = build()
    data = mujoco.MjData(model)
    while data.time < secs:
        mujoco.mj_step(model, data)
    print("base z:", round(float(data.qpos[2]), 3), "nan:", bool(np.isnan(data.qpos).any()))
    r = mujoco.Renderer(model, 720, 1280)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.4, 0, 0.5]
    cam.distance, cam.azimuth, cam.elevation = 3.0, 140, -20
    r.update_scene(data, cam)
    write_png(out, r.render())
    print("saved", out)


if __name__ == "__main__":
    main()
