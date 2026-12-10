"""5지 손 확인: 손을 펴고/쥐었을 때를 확대 렌더링한다.  python twin/hand_check.py <출력 접두사>"""
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from build_scene import build  # noqa: E402
from render_check import write_png  # noqa: E402
from simulation import check_state


def main():
    prefix = sys.argv[1] if len(sys.argv) > 1 else "hand"
    model, _ = build()
    print("nq", model.nq, "nu", model.nu, "neq", model.neq)
    data = mujoco.MjData(model)
    cam = mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 0.55, 160, -35
    with mujoco.Renderer(model, 720, 1000) as renderer:
        for tag, close in (("open", 0.0), ("closed", 1.0)):
            for finger in ("index", "middle", "ring", "pinky", "thumb"):
                actuator = model.actuator(f"g1_lh_{finger}")
                data.ctrl[actuator.id] = max(actuator.ctrlrange, key=abs) * close
            for _ in range(round(1.5 / model.opt.timestep)):
                mujoco.mj_step(model, data)
                check_state(data)
            cam.lookat[:] = data.body("g1_left_wrist_yaw_link").xpos + np.array([0.08, -0.03, 0.0])
            renderer.update_scene(data, cam)
            write_png(f"{prefix}_{tag}.png", renderer.render())
            print("saved", f"{prefix}_{tag}.png")


if __name__ == "__main__":
    main()
