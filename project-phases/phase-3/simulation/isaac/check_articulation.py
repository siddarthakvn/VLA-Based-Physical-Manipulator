#!/usr/bin/env python3
"""Check the imported Isaac Sim articulation against the URDF forward kinematics (Phase 3).

Run with the Isaac Sim Python environment, after import_robot.py:
  ~/isaacsim-511-env/bin/python simulation/isaac/check_articulation.py /tmp/rj45_arm.urdf

Gravity is switched off, so only kinematics and the joint drives are tested.
  1. Arm: random joint_1..joint_5 configurations within limits are set in the simulator;
     every link's world position and orientation is compared with the URDF FK.
     The importer may re-orient link frames, so orientation is compared up to a constant
     per-link rotation measured at home.
  2. Gripper: gripper_joint is driven to targets through its position drive; the mimic
     followers must move the gears, bars and fingers to the URDF FK poses.
Writes robot/reports/data/isaac_articulation_check.json. No hardware I/O.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from check_fk import Urdf  # noqa: E402

USD = ROOT / "simulation/isaac/usd/rj45_arm.usd"
REPORT = ROOT / "robot/reports/data/isaac_articulation_check.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
LINKS = ["link_1", "link_2", "link_3", "link_4", "link_5", "tool0", "gripper_gear_1", "gripper_gear_2",
         "gripper_bar_1", "gripper_bar_2", "gripper_finger_1", "gripper_finger_2"]


def quat_wxyz_to_matrix(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def angle_deg(r):
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--samples", type=int, default=30)
    args = ap.parse_args()
    u = Urdf(args.urdf)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import RigidPrim, SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction

    omni.usd.get_context().open_stage(str(USD))
    for _ in range(10):
        app.update()
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 60)
    world.get_physics_context().set_gravity(0.0)
    art = world.scene.add(SingleArticulation("/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    idx = {n: dofs.index(n) for n in dofs}
    bodies = RigidPrim([f"/rj45_arm/{n}" for n in LINKS], name="bodies")
    bodies.initialize()

    def poses():
        p, q = bodies.get_world_poses()
        return {n: (np.asarray(p[i], float), quat_wxyz_to_matrix(np.asarray(q[i], float))) for i, n in enumerate(LINKS)}

    def settle(q_full, steps):
        art.set_joint_positions(q_full)
        art.apply_action(ArticulationAction(joint_positions=q_full))
        for _ in range(steps):
            world.step(render=False)

    def urdf_pose(qd, n):
        t = u.fk(qd, n)
        return t[:3, 3], t[:3, :3]

    zero = np.zeros(len(dofs))
    settle(zero, 5)
    home = poses()
    frame_fix = {n: urdf_pose({}, n)[1].T @ home[n][1] for n in LINKS}
    home_pos_err = max(np.linalg.norm(home[n][0] - urdf_pose({}, n)[0]) for n in LINKS) * 1000

    rng = np.random.default_rng(3)
    lo = np.array([u.joints[j]["limit"][0] for j in ARM])
    hi = np.array([u.joints[j]["limit"][1] for j in ARM])
    arm_pos, arm_rot, joint_err = 0.0, 0.0, 0.0
    for _ in range(args.samples):
        qa = rng.uniform(lo, hi)
        q_full = zero.copy()
        for j, v in zip(ARM, qa):
            q_full[idx[j]] = v
        settle(q_full, 2)
        got = poses()
        qd = dict(zip(ARM, qa))
        joint_err = max(joint_err, float(np.abs(np.asarray(art.get_joint_positions())[[idx[j] for j in ARM]] - qa).max()))
        for n in LINKS:
            p, r = urdf_pose(qd, n)
            arm_pos = max(arm_pos, np.linalg.norm(got[n][0] - p) * 1000)
            arm_rot = max(arm_rot, angle_deg((r @ frame_fix[n]).T @ got[n][1]))

    grip = []
    upper = u.joints["gripper_joint"]["limit"][1]
    for target in np.linspace(0.0, upper, 5):
        q_full = zero.copy()
        settle(zero, 1)
        q_full[idx["gripper_joint"]] = target
        art.apply_action(ArticulationAction(joint_positions=q_full, joint_indices=None))
        t0 = time.time()
        for _ in range(240):
            world.step(render=False)
        jp = np.asarray(art.get_joint_positions())
        qg = float(jp[idx["gripper_joint"]])
        got = poses()
        row = {"target_deg": float(np.degrees(target)), "gripper_joint_deg": float(np.degrees(qg)),
               "followers_deg": {n: float(np.degrees(jp[idx[n]])) for n in dofs if n.startswith("gripper_") and n != "gripper_joint"},
               "expected_followers_deg": {n: float(np.degrees(u.joints[n]["mimic"][1] * qg)) for n in dofs
                                          if n.startswith("gripper_") and n != "gripper_joint"}}
        pos_err, rot_err = {}, {}
        for n in LINKS[6:]:
            p, r = urdf_pose({"gripper_joint": qg}, n)
            pos_err[n] = float(np.linalg.norm(got[n][0] - p) * 1000)
            rot_err[n] = angle_deg((r @ frame_fix[n]).T @ got[n][1])
        row["link_pos_err_mm"], row["link_rot_err_deg"] = pos_err, rot_err
        row["sim_seconds"] = 240 / 120
        grip.append(row)

    out = {"usd": str(USD.relative_to(ROOT)), "dof_names": dofs,
           "home_max_link_pos_err_mm": float(home_pos_err),
           "arm_random_poses": args.samples, "arm_max_link_pos_err_mm": float(arm_pos),
           "arm_max_link_rot_err_deg": float(arm_rot), "arm_max_joint_readback_err_rad": joint_err,
           "gripper": grip}
    REPORT.write_text(json.dumps(out, indent=1))
    app.close()


if __name__ == "__main__":
    main()
