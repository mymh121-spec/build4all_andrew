"""5지 손 확인: 손을 펴고/쥐었을 때를 확대 렌더링한다.  python twin/hand_check.py <출력 접두사>"""
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from build_scene import build  # noqa: E402
from render_check import write_png  # noqa: E402


def act(model, suffix):
    for i in range(model.nu):
        if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i).endswith(suffix):
            return i
    raise KeyError(suffix)


def main():
    prefix = sys.argv[1] if len(sys.argv) > 1 else "hand"
    model, _ = build()
    print("nq", model.nq, "nu", model.nu, "neq", model.neq)
    data = mujoco.MjData(model)
    r = mujoco.Renderer(model, 720, 1000)
    cam = mujoco.MjvCamera()
    # \uc67c\uc190 \uc190\ubaa9 \uc6d4\ub4dc \uc88c\ud45c \uae30\uc900\uc73c\ub85c \ud655\ub300
    cam.distance, cam.azimuth, cam.elevation = 0.55, 160, -35
    for tag, close in (("open", 0.0), ("closed", 1.0)):
        data.ctrl[:] = 0
        for f in ("index", "middle", "ring", "pinky", "thumb"):
            i = act(model, f"lh_{f}")
            lo, hi = model.actuator_ctrlrange[i]
            data.ctrl[i] = (lo if abs(lo) > abs(hi) else hi) * close
        t0 = data.time
        while data.time - t0 < 1.5:
            mujoco.mj_step(model, data)
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "g1_left_wrist_yaw_link")
        cam.lookat[:] = data.xpos[bid] + np.array([0.08, -0.03, 0.0])
        r.update_scene(data, cam)
        write_png(f"{prefix}_{tag}.png", r.render())
        print(tag, "nan:", bool(np.isnan(data.qpos).any()))


if __name__ == "__main__":
    main()
