#!/usr/bin/env python3
"""Phase 6: load the existing RJ45 scene under Isaac Lab and step once.

Does not train. Records whether the Phase 3/4 USD appears at the Phase 5 prim paths,
whether the arm articulation initializes, and GPU memory.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_lab_scene.py
"""

import json
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
REPORT = ROOT / "robot/reports/data/lab_scene_load.json"


def gpu_mib():
    out = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=False,
    ).stdout
    for row in out.splitlines():
        if not row.strip():
            continue
        pid, mem = [x.strip() for x in row.split(",")]
        if int(pid) == os.getpid():
            return int(mem)
    return None


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.sim import SimulationCfg, SimulationContext

    sim = SimulationContext(SimulationCfg(dt=1 / 120, device="cuda:0"))
    # Reference the Phase 3/4 scene onto /World so the Phase 5 prim paths stay unchanged.
    # spawn=None on the articulation because the prim is already on the stage.
    stage = sim.stage
    world = stage.GetPrimAtPath("/World")
    if not world:
        stage.DefinePrim("/World", "Xform")
        world = stage.GetPrimAtPath("/World")
    world.GetReferences().AddReference(str(SCENE))
    # build_scene.py writes /World/physicsScene. Lab already created /physicsScene.
    # Two scenes produced: "Physics scenes stepping is not the same". Keep Lab's scene.
    scene_phys = stage.GetPrimAtPath("/World/physicsScene")
    deactivated = False
    if scene_phys:
        scene_phys.SetActive(False)
        deactivated = True
    paths = {
        "arm": bool(stage.GetPrimAtPath("/World/rj45_arm")),
        "fixture": bool(stage.GetPrimAtPath("/World/rj45_fixture")),
        "port": bool(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")),
        "tip": bool(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")),
        "physics_scenes": [str(p.GetPath()) for p in stage.Traverse() if p.GetTypeName() == "PhysicsScene"],
        "deactivated_scene_physics": deactivated,
    }
    robot = Articulation(ArticulationCfg(
        prim_path="/World/rj45_arm",
        spawn=None,
        actuators={
            "all": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                stiffness=None,
                damping=None,
            ),
        },
    ))
    sim.reset()
    robot.update(sim.get_physics_dt())
    q0 = robot.data.joint_pos.clone()
    names = list(robot.joint_names)
    j2 = names.index("joint_2")
    target = q0.clone()
    # 1 degree command, inside the Phase 5 joint-step cap. Checks that Lab drives the USD.
    target[:, j2] = q0[:, j2] + 0.017453292519943295
    for _ in range(24):
        robot.set_joint_position_target(target)
        robot.write_data_to_sim()
        sim.step()
        robot.update(sim.get_physics_dt())
    q1 = robot.data.joint_pos
    joint2_delta_deg = float((q1[0, j2] - q0[0, j2]) * 57.29577951308232)
    report = {
        "label": "MEASUREMENT: Isaac Lab load of the Phase 3/4 RJ45 scene, no training",
        "scene": str(SCENE),
        "paths": paths,
        "joint_names": names,
        "num_joints": int(robot.num_joints),
        "joint_6_present": "joint_6" in names,
        "steps": 24,
        "joint_2_command_deg": 1.0,
        "joint_2_measured_delta_deg": joint2_delta_deg,
        "gpu_this_process_mib": gpu_mib(),
        "ok": bool(paths["arm"] and paths["fixture"] and paths["port"] and paths["tip"]
                   and "joint_6" not in names and paths["physics_scenes"] == ["/physicsScene"]
                   and abs(joint2_delta_deg) > 0.2),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("lab_scene", report, flush=True)
    simulation_app.close()


if __name__ == "__main__":
    main()
