#!/usr/bin/env python3
"""Gravity-on check of the RJ45 scene at the two design poses (simulation only, no hardware).

Drives the joints to the IK pre-insert pose, then to the seated pose (joint targets, as a user
would type them in the GUI), and records where plug_tip settles relative to rj45_port.
This is a pose/contact sanity check, not an insertion controller.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_fixture_poses.py
Writes robot/reports/data/isaac_fixture_pose_check.json.
"""

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/isaac_fixture_pose_check.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
DT = 1 / 120


def main():
    design = json.loads(DESIGN.read_text())
    path = design["chosen"]["path_q_deg"]
    grip = design["grasp"]["gripper_joint_deg"]

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    tip = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")

    def world_m(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    def tip_in_port():
        p = world_m(port)
        rel = np.linalg.inv(p) @ world_m(tip)
        # port frame: z into the jack; report depth (z) and lateral/vertical offsets in mm
        return (rel[:3, 3] * 1000).tolist()

    def target(qd, gravity, seconds=3.0, teleport=False):
        world.get_physics_context().set_gravity(-9.81 if gravity else 0.0)
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = np.radians(grip)
        if teleport:
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=q))
        for _ in range(int(seconds / DT)):
            world.step(render=False)
        got = np.degrees(np.asarray(art.get_joint_positions()))
        return {"tip_in_port_mm": tip_in_port(),
                "joint_err_deg": {n: float(got[dofs.index(n)] - v) for n, v in zip(ARM, qd)}}

    out = {"port_frame": "x, y lateral; z = depth past the jack face (negative = outside)",
           "design_pre_insert_tip_depth_mm": -design["pre_insert_mm"],
           "design_seated_tip_depth_mm": design["dimensions_mm"]["insertion_depth"]["value"]}
    out["pre_insert_no_gravity"] = target(path[0], False, teleport=True)
    out["pre_insert_gravity"] = target(path[0], True, teleport=True)
    out["seated_from_pre_insert_gravity_joint_targets"] = target(path[-1], True)
    out["seated_teleport_no_gravity"] = target(path[-1], False, teleport=True)
    target(path[0], False, teleport=True)
    out["seated_from_pre_insert_no_gravity_joint_targets"] = target(path[-1], False)
    REPORT.write_text(json.dumps(out, indent=1))
    app.close()


if __name__ == "__main__":
    main()
