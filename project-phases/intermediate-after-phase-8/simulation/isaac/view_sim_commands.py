#!/usr/bin/env python3
"""Simulation-only command check in the Isaac Sim window.

Each frozen command is grounded first. A rejection leaves the arm still.
An accepted insert task moves the simulated arm along the recorded IK path.
Language output never contains joint angles or PWM. This is not an insertion score.

  ~/isaacsim-511-env/bin/python simulation/isaac/view_sim_commands.py
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from language.ground_command import ground  # noqa: E402

CONFIG = ROOT / "robot/reports/data/sim_command_config.json"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
REPORT = ROOT / "robot/reports/data/sim_command_check.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
DT = 1 / 60
MAX_STEP_DEG = 3.0
MOVE_DEG = 1.0
HOLD_REJECT_S = 2.5
HOLD_OPEN_S = 45.0


def arm_deg(art, dofs):
    got = np.degrees(np.asarray(art.get_joint_positions(), float))
    return np.array([got[dofs.index(name)] for name in ARM], float)


def apply_arm(art, dofs, q_deg, grip_deg):
    from isaacsim.core.utils.types import ArticulationAction

    q = np.asarray(art.get_joint_positions(), float).copy()
    for name, value in zip(ARM, q_deg):
        q[dofs.index(name)] = np.radians(value)
    q[dofs.index("gripper_joint")] = np.radians(grip_deg)
    art.apply_action(ArticulationAction(joint_positions=q))


def step_toward(world, art, dofs, goal_deg, grip_deg):
    current = arm_deg(art, dofs)
    delta = np.asarray(goal_deg, float) - current
    steps = max(1, int(np.ceil(np.max(np.abs(delta)) / MAX_STEP_DEG)))
    for i in range(1, steps + 1):
        q = current + delta * (i / steps)
        apply_arm(art, dofs, q, grip_deg)
        for _ in range(4):
            world.step(render=True)


def hold(world, art, dofs, q_deg, grip_deg, seconds):
    apply_arm(art, dofs, q_deg, grip_deg)
    for _ in range(int(seconds / DT)):
        world.step(render=True)


def main():
    if REPORT.exists():
        raise SystemExit(f"refusing to overwrite {REPORT}")

    cfg = json.loads(CONFIG.read_text())
    design = json.loads(DESIGN.read_text())
    path = [np.asarray(row, float) for row in design["chosen"]["path_q_deg"]]
    grip = float(design["grasp"]["gripper_joint_deg"])
    home = np.zeros(5)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": False})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(20):
        app.update()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)

    rows = []
    print("Isaac Sim window is open. Watch the arm for each command.", flush=True)
    for item in cfg["commands"]:
        step_toward(world, art, dofs, home, grip)
        hold(world, art, dofs, home, grip, 1.0)
        start = arm_deg(art, dofs)
        task = ground(item["text"])
        print(
            item["id"],
            repr(item["text"]),
            "valid",
            task.get("valid"),
            task.get("reason") or (task.get("cable_id"), task.get("port_id")),
            flush=True,
        )
        if task.get("valid"):
            print(item["id"], "accepted: moving along the recorded insertion path", flush=True)
            step_toward(world, art, dofs, path[0], grip)
            for waypoint in path[1:]:
                step_toward(world, art, dofs, waypoint, grip)
            hold(world, art, dofs, path[-1], grip, 1.0)
        else:
            print(item["id"], "rejected: arm stays still", flush=True)
            hold(world, art, dofs, start, grip, HOLD_REJECT_S)
        end = arm_deg(art, dofs)
        delta = float(np.max(np.abs(end - start)))
        moved = delta > MOVE_DEG
        if item["expect"] == "accept":
            checker_ok = (
                task.get("valid") is True
                and task.get("cable_id") == "held_plug"
                and task.get("port_id") == "port_1"
            )
        else:
            checker_ok = task.get("valid") is False and task.get("reason") == item["expect_reason"]
        motion_ok = moved is bool(item["expect_motion"])
        row = {
            "id": item["id"],
            "text": item["text"],
            "task": task,
            "expect": item["expect"],
            "expect_motion": item["expect_motion"],
            "start_joint_deg": start.tolist(),
            "end_joint_deg": end.tolist(),
            "max_joint_delta_deg": delta,
            "moved": moved,
            "checker_match": checker_ok,
            "motion_match": motion_ok,
            "match": checker_ok and motion_ok,
        }
        rows.append(row)
        print(item["id"], "moved", moved, "delta_deg", round(delta, 3), "match", row["match"], flush=True)

    matches = sum(int(row["match"]) for row in rows)
    report = {
        "label": "MEASUREMENT: simulation-only command check in the Isaac Sim window. Not an insertion score.",
        "config": str(CONFIG.relative_to(ROOT)),
        "n": len(rows),
        "matches": matches,
        "score": f"{matches} / {len(rows)}",
        "rows": rows,
        "note": "Accepted insert tasks moved the simulated arm. Rejected commands left it still. No hardware command was sent.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("score", report["score"], flush=True)
    print("holding the Isaac Sim window open", HOLD_OPEN_S, "s", flush=True)
    t_end = time.time() + HOLD_OPEN_S
    while app.is_running() and time.time() < t_end:
        world.step(render=True)
        time.sleep(DT)
    app.close()


if __name__ == "__main__":
    main()
