"""Plug-frame inverse kinematics for the Phase 7 option-B controller.

The 5-DOF arm cannot generally hold plug-tip position, plug approach, and plug
roll at once. This solver minimises tip error and full plug-orientation error
together. It does not change ArmIk.solve, teacher v8, or joint limits.
"""

import numpy as np

ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
ORI_WEIGHT = 0.05


def _rot_vec(R_err):
    ang = float(np.arccos(np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)))
    if ang < 1e-9:
        return np.zeros(3)
    axis = np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ])
    n = float(np.linalg.norm(axis))
    if n < 1e-12:
        return np.zeros(3)
    return axis / n * ang


def plug_from_tool(T_tool, T_tip_in_tool):
    return np.asarray(T_tool, float) @ np.asarray(T_tip_in_tool, float)


def solve_plug_pose(ik, urdf, T_tip_des, T_tip_in_tool, q0=None, restarts=0, seed=0, iters=40):
    """Return joint radians, or None if every start fails the tip gate.

    Tip gate is 1.0 mm. Orientation is compromised. The gate is a solver check,
    not an ADR 0005 success condition.
    """
    T_tip_des = np.asarray(T_tip_des, float)
    T_tip_in_tool = np.asarray(T_tip_in_tool, float)
    rng = np.random.default_rng(seed)
    starts = []
    if q0 is not None:
        starts.append(np.asarray(q0, float))
    starts.append(np.zeros(5))
    starts += [rng.uniform(ik.lower, ik.upper) for _ in range(int(restarts))]

    def tip_pose(q):
        T_tool = urdf.fk(dict(zip(ARM, q)), "tool0")
        return plug_from_tool(T_tool, T_tip_in_tool)

    best = None
    for start in starts:
        q = np.clip(np.asarray(start, float), ik.lower, ik.upper)
        for _ in range(int(iters)):
            T = tip_pose(q)
            pos = T_tip_des[:3, 3] - T[:3, 3]
            rot = _rot_vec(T_tip_des[:3, :3] @ T[:3, :3].T)
            err = np.concatenate([pos, ORI_WEIGHT * rot])
            jac = np.zeros((6, 5))
            eps = 1e-6
            for j in range(5):
                dq = q.copy()
                dq[j] += eps
                Tp = tip_pose(dq)
                jac[:3, j] = (Tp[:3, 3] - T[:3, 3]) / eps
                jac[3:, j] = ORI_WEIGHT * _rot_vec(Tp[:3, :3] @ T[:3, :3].T) / eps
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), err)
            q = np.clip(q + step, ik.lower, ik.upper)
        T = tip_pose(q)
        tip_err_mm = float(np.linalg.norm(T[:3, 3] - T_tip_des[:3, 3]) * 1000.0)
        R_err = T_tip_des[:3, :3] @ T[:3, :3].T
        orient_err = float(np.degrees(np.arccos(np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0))))
        rec = {"q": q, "tip_err_mm": tip_err_mm, "orient_err_deg": orient_err}
        if best is None or (tip_err_mm + 0.1 * orient_err) < (best["tip_err_mm"] + 0.1 * best["orient_err_deg"]):
            best = rec
        if q0 is not None and tip_err_mm <= 1.0 and restarts == 0:
            break
    if best is None or best["tip_err_mm"] > 1.0:
        return None
    return best
