"""Draw each carrier's tool travel in the viewer, separate from physics and cameras."""

import mujoco
import numpy as np

COLORS = {"R1": ("cyan", (0.05, 0.94, 1.0, 1.0)), "R2": ("amber", (1.0, 0.66, 0.08, 1.0))}
_IDENTITY = np.eye(3).ravel()
_ZERO = np.zeros(3)


def travel(model, data, robot):
    """Return the tool reference at the lower limits and the two world-space strokes."""
    origin = data.site(robot + "_tool_face").xpos.copy()
    strokes = []
    for name in ("reach", "mast"):
        joint = model.joint(f"{robot}_{name}")
        axis = data.xaxis[joint.id]
        lo, hi = joint.range
        position = data.qpos[joint.qposadr[0]]
        origin += (lo - position) * axis
        strokes.append((hi - lo) * axis)
    return origin, *strokes


def draw_reach(scene, model, data, selection):
    """Append complete dashed outlines to an updated scene and return a viewer legend."""
    robots = tuple(COLORS) if selection == "both" else (selection,)
    legends = []
    for robot in robots:
        color, rgba = COLORS[robot]
        origin, arm, mast = travel(model, data, robot)
        width, height = np.linalg.norm(arm), np.linalg.norm(mast)
        # Round to the nearest dash count so tiny changes in axis length cannot flicker.
        across, up = max(1, round(width / 0.15)), max(1, round(height / 0.15))
        # Reserve space for the marker and label before drawing any part of this robot.
        if scene.ngeom + 2 * (across + up) + 2 > scene.maxgeom:
            legends.append(f"{robot}   outline unavailable (scene full)")
            continue
        for start, vector, count in (
            (origin, arm, across), (origin + mast, arm, across),
            (origin, mast, up), (origin + arm, mast, up),
        ):
            step = vector / count
            for i in range(count):
                geom = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_LINE, _ZERO, _ZERO, _IDENTITY, rgba)
                mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, 3,
                                     start + step * (i + 0.16), start + step * (i + 0.84))
                scene.ngeom += 1
        tip = data.site(robot + "_tool_face").xpos
        dot = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(dot, mujoco.mjtGeom.mjGEOM_SPHERE, [0.032] * 3, tip, _IDENTITY, rgba)
        dot.emission = 0.7
        scene.ngeom += 1
        label = scene.geoms[scene.ngeom]
        label_pos = origin + arm * 0.5 + mast * 1.06
        mujoco.mjv_initGeom(label, mujoco.mjtGeom.mjGEOM_LABEL, _ZERO, label_pos, _IDENTITY, rgba)
        label.label = f"{robot}  |  Z {tip[2]:.2f} m"
        scene.ngeom += 1
        legends.append(f"{robot} {color}   arm travel {width:.2f} m   lift travel {height:.2f} m")
    return "\n".join(legends)


def draw_history(scene, history):
    """첫 칸 위에 이전 시험 결과를 표시한다. 물리 장면과 카메라에는 추가하지 않는다."""
    from fleet_scene import slot_xy, SECTORS, LEVEL_HEIGHTS
    colors = {None: (.59, .62, .66, 1.), True: (.1, .9, .36, 1.), False: (1., .24, .04, 1.)}
    for sector, placed in history.items():
        if scene.ngeom >= scene.maxgeom:
            break
        z = LEVEL_HEIGHTS[SECTORS[sector].level - 1] + .13
        position = np.array([*slot_xy(sector, 1), z])
        dot = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(dot, mujoco.mjtGeom.mjGEOM_SPHERE, [.035] * 3, position, _IDENTITY, colors[placed])
        dot.emission = .55
        scene.ngeom += 1


def configure_camera(cam, model, selection, *, side=None):
    """Set the initial view only. A single selection tracks its base by default."""
    if selection in COLORS:
        body = model.body(selection + "_base")
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = body.id
        cam.lookat[:] = body.pos
        # Look down the aisle from the open side of the shelf being tested.
        cam.distance = 6.2 if side else 7.2
        cam.azimuth, cam.elevation = (-16 if side == "L" else 164), -56
    else:
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.trackbodyid = -1
        cam.lookat[:] = [3.3, 0, .9] if selection else [2, 0, .4]
        cam.distance, cam.azimuth, cam.elevation = (17.5, 90, -60) if selection else (15, 90, -65)
