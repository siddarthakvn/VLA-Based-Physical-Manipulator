#!/usr/bin/env python3
"""Gravity-on drive checks of the imported articulation (Phase 3, simulation only).

Run with the Isaac Sim Python environment, after import_robot.py:
  ~/isaacsim-511-env/bin/python simulation/isaac/check_drives.py

  1. Hold home for 3 s: steady-state sag and peak excursion per actuated joint.
  2. Hold the worst gravity pose (joint_2 = +71.2 deg, joint_3 = -90 deg) for 3 s.
  3. Step joint_2 from 0 to 30 deg: overshoot and time to stay within 1 deg.
  4. Step gripper_joint from 0 to 40 deg and back to 0: final error and settle time.
Writes robot/reports/data/isaac_drive_check.json. Joint targets are set inside the
simulator only; there is no hardware I/O.
"""

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
USD = ROOT / "simulation/isaac/usd/rj45_arm.usd"
REPORT = ROOT / "robot/reports/data/isaac_drive_check.json"
ACTUATED = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "gripper_joint"]
DT = 1 / 120


def main():
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction

    omni.usd.get_context().open_stage(str(USD))
    for _ in range(10):
        app.update()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    idx = [dofs.index(n) for n in ACTUATED]

    def run(start, target, seconds):
        q0 = np.zeros(len(dofs))
        for n, v in start.items():
            q0[dofs.index(n)] = np.radians(v)
        art.set_joint_positions(q0)
        art.set_joint_velocities(np.zeros(len(dofs)))
        tgt = q0.copy()
        for n, v in target.items():
            tgt[dofs.index(n)] = np.radians(v)
        art.apply_action(ArticulationAction(joint_positions=tgt))
        trace = []
        for _ in range(int(seconds / DT)):
            world.step(render=False)
            trace.append(np.degrees(np.asarray(art.get_joint_positions())[idx]))
        return np.array(trace), np.degrees(tgt[idx])

    def hold_stats(trace, tgt):
        err = trace - tgt
        return {n: {"final_err_deg": float(err[-1, i]), "peak_err_deg": float(np.abs(err[:, i]).max())}
                for i, n in enumerate(ACTUATED)}

    def step_stats(trace, tgt, name, start_deg):
        i = ACTUATED.index(name)
        x = trace[:, i]
        span = tgt[i] - start_deg
        outside = np.where(np.abs(x - tgt[i]) > 1.0)[0]
        settle = float((outside[-1] + 1) * DT) if len(outside) else 0.0
        return {"target_deg": float(tgt[i]), "final_deg": float(x[-1]),
                "overshoot_deg": float(max(0.0, np.sign(span) * (x - tgt[i]).max())),
                "settle_within_1deg_s": settle if settle < len(x) * DT else None}

    view = art._articulation_view
    masses = {n: float(m) for n, m in zip(view.body_names, np.asarray(view.get_body_masses())[0])}
    home = {}
    worst = {"joint_2": 71.2, "joint_3": -90.0}
    t, g = run(home, home, 3.0)
    out = {"drive_settings": "robot/reports/data/isaac_import_check.json 'drives'",
           "physx_body_masses_kg": masses, "physx_total_mass_kg": sum(masses.values()),
           "hold_home": hold_stats(t, g)}
    t, g = run(worst, worst, 3.0)
    out["hold_worst_gravity_pose"] = hold_stats(t, g)
    t, g = run(home, {"joint_2": 30.0}, 3.0)
    out["step_joint_2_0_to_30"] = step_stats(t, g, "joint_2", 0.0)
    t, g = run(home, {"gripper_joint": 40.0}, 3.0)
    out["step_gripper_0_to_40"] = step_stats(t, g, "gripper_joint", 0.0)
    t, g = run({"gripper_joint": 40.0}, {"gripper_joint": 0.0}, 3.0)
    out["step_gripper_40_to_0"] = step_stats(t, g, "gripper_joint", 40.0)
    REPORT.write_text(json.dumps(out, indent=1))
    app.close()


if __name__ == "__main__":
    main()
