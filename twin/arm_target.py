"""제어용 복사본에서 손끝 사이트의 위치 역기구학을 푼다."""
import mujoco
import numpy as np


def solve_position(model, data, site_id, actuators, seed, target):
    joints = model.actuator_trnid[actuators, 0]
    coords = model.jnt_qposadr[joints]
    dofs = model.jnt_dofadr[joints]
    low, high = model.jnt_range[joints].T
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    angles = np.clip(seed, low, high)
    jacobian = np.zeros((3, model.nv))
    best_angles, best_error = angles.copy(), float("inf")
    for _ in range(80):
        scratch.qpos[coords] = angles
        mujoco.mj_kinematics(model, scratch)
        mujoco.mj_comPos(model, scratch)
        residual = target - scratch.site_xpos[site_id]
        error = float(np.linalg.norm(residual))
        if error < best_error:
            best_angles, best_error = angles.copy(), error
        if error <= 0.0005:
            break
        mujoco.mj_jacSite(model, scratch, jacobian, None, site_id)
        jac = jacobian[:, dofs]
        delta = jac.T @ np.linalg.solve(jac @ jac.T + 0.0004 * np.eye(3), residual)
        angles = np.clip(angles + np.clip(delta, -0.12, 0.12), low, high)
    return best_angles, best_error
