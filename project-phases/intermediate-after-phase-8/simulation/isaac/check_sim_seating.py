#!/usr/bin/env python3
"""Measure simulated RJ45 seating for the command path and a gravity-biased stream.

True plug_tip scores ADR 0005. This is not a Phase 5 or Phase 7 rescore.
The script refuses to overwrite an existing report.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_sim_seating.py simulation/isaac/output/rj45_arm.urdf
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "scripts"))
from check_fk import Urdf  # noqa: E402
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from ik_solver import ArmIk, TABLE_Z_MM  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402

CONFIG = ROOT / "robot/reports/data/sim_seating_config.json"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
REPORT = ROOT / "robot/reports/data/sim_seating_check.json"
DT = 1 / 120
MAX_STEP_DEG = 3.0
HOLD_S = 1.0
STREAM_SPEED_MM_S = 5.0


def score_adr0005(tip, hold_tip, penetration_mm, aborted):
    depth_ok = float(tip[2]) >= 14.0
    center_ok = abs(float(tip[0])) <= 0.5 and abs(float(tip[1])) <= 0.5
    hold_ok = (
        float(hold_tip[2]) >= 14.0
        and abs(float(hold_tip[0])) <= 0.5
        and abs(float(hold_tip[1])) <= 0.5
        and (float(tip[2]) - float(hold_tip[2])) <= 1.0
    )
    safe_ok = (not aborted) and penetration_mm <= 0.1
    return {
        "depth_ok": depth_ok,
        "center_ok": center_ok,
        "hold_ok": hold_ok,
        "safe_ok": safe_ok,
        "success": depth_ok and center_ok and hold_ok and safe_ok,
    }


def main() -> None:
    if REPORT.exists():
        raise SystemExit(f"refusing to overwrite {REPORT}")
    if len(sys.argv) != 2:
        raise SystemExit("usage: check_sim_seating.py <urdf>")
    urdf_path = Path(sys.argv[1])
    cfg = json.loads(CONFIG.read_text())
    design = json.loads(DESIGN.read_text())
    path = [np.asarray(row, float) for row in design["chosen"]["path_q_deg"]]
    grip_deg = float(design["grasp"]["gripper_joint_deg"])
    tip_off = float(design["plug_tip_from_tool0_mm"][2]) / 1000.0
    ik = ArmIk(urdf_path)
    urdf = Urdf(urdf_path)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Usd, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(20):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(grip_deg)
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    fixture_prim = stage.GetPrimAtPath("/World/rj45_fixture")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T
    plug_parts = [
        stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")
    ]

    def full(qd):
        q = np.zeros(len(dofs))
        for name, value in zip(ARM, qd):
            q[dofs.index(name)] = np.radians(value)
        q[dofs.index("gripper_joint")] = grip
        return q

    def arm_deg():
        q = np.degrees(np.asarray(art.get_joint_positions(), float))
        return np.array([q[dofs.index(name)] for name in ARM])

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    def tip_true_port():
        tip = wpose(tip_prim)
        port = wpose(port_prim)
        return (np.linalg.inv(port) @ tip)[:3, 3] * 1000.0

    def tip_fk_world(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        transform = urdf.fk(qd, "tool0")
        return (transform[:3, 3] + tip_off * transform[:3, 2]) * 1000.0

    def penetration_mm():
        worst = 0.0
        bounds = []
        for prim in boxes:
            box = UsdGeom.Cube(prim).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            bounds.append((np.array(box.GetMin()), np.array(box.GetMax())))
        for prim in plug_parts:
            world_pts = (wpose(prim) @ unit)[:3].T
            lo, hi = world_pts.min(0), world_pts.max(0)
            for blo, bhi in bounds:
                overlap = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (overlap > 0).all():
                    worst = max(worst, float(overlap.min() * 1000.0))
        return worst

    def apply(q_deg):
        art.apply_action(ArticulationAction(joint_positions=full(q_deg)))

    def teleport(q_deg):
        art.set_joint_positions(full(q_deg))
        art.set_joint_velocities(np.zeros(len(dofs)))
        apply(q_deg)

    def hold(q_deg, seconds):
        tips = []
        n = max(1, int(seconds / DT))
        for i in range(n):
            apply(q_deg)
            world.step(render=False)
            if i >= n - int(0.3 / DT):
                tips.append(tip_true_port())
        return np.mean(tips, 0), arm_deg()

    def measure_bias(q_des):
        teleport(q_des)
        q_cmd = np.array(q_des, float)
        target = tip_fk_world(q_des)
        for _ in range(6):
            hold(q_cmd, 1.6)
            tip = tip_fk_world(arm_deg())
            if np.linalg.norm(tip - target) <= HOLD_TIP_TOL_MM:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, arm_deg())
        return q_cmd - np.asarray(q_des, float)

    def reset_home():
        teleport(np.zeros(5))
        hold(np.zeros(5), 0.4)

    def run_command_path():
        reset_home()
        max_pen = 0.0
        current = arm_deg()
        goals = path
        for goal in goals:
            start = current.copy()
            delta = np.asarray(goal, float) - start
            steps = max(1, int(np.ceil(np.max(np.abs(delta)) / MAX_STEP_DEG)))
            for i in range(1, steps + 1):
                q = start + delta * (i / steps)
                apply(q)
                for _ in range(4):
                    world.step(render=False)
                    max_pen = max(max_pen, penetration_mm())
            current = arm_deg()
        tip, joints = hold(path[-1], HOLD_S)
        max_pen = max(max_pen, penetration_mm())
        scored = score_adr0005(tip, tip, max_pen, False)
        return {
            "id": "command_path",
            "tip_in_port_mm": tip.tolist(),
            "hold_tip_in_port_mm": tip.tolist(),
            "end_joint_deg": joints.tolist(),
            "seat_joint_deg": path[-1].tolist(),
            "max_penetration_mm": max_pen,
            "aborted": False,
            "adr0005": scored,
        }

    def run_gravity_stream():
        reset_home()
        supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)
        print("measuring gravity bias at home, pre-insert, and seat", flush=True)
        bias_home = measure_bias(np.zeros(5))
        bias_pre = measure_bias(path[0])
        bias_seat = measure_bias(path[-1])
        print("bias_home", np.round(bias_home, 3), "bias_pre", np.round(bias_pre, 3), "bias_seat", np.round(bias_seat, 3), flush=True)
        reset_home()
        q_cmd = np.zeros(5) + bias_home
        hold(q_cmd, 0.8)
        max_pen = 0.0
        aborted = False
        abort_reason = None

        def stream(q_from, q_to, bias_from, bias_to):
            nonlocal max_pen, aborted, abort_reason, q_cmd
            tip0 = tip_fk_world(q_from)
            tip1 = tip_fk_world(q_to)
            dist = float(np.linalg.norm(tip1 - tip0))
            n = max(2, int(np.ceil(dist / STREAM_SPEED_MM_S / DT)))
            q_prev = q_cmd.copy()
            tip_prev = tip0
            for i in range(1, n + 1):
                a = i / n
                q_d = (1.0 - a) * np.asarray(q_from, float) + a * np.asarray(q_to, float)
                bias = (1.0 - a) * np.asarray(bias_from, float) + a * np.asarray(bias_to, float)
                q_next = q_d + bias
                tip_cmd = tip_fk_world(q_d)
                port = wpose(port_prim)
                tip_port = (np.linalg.inv(port) @ np.append(tip_cmd / 1000.0, 1.0))[:3] * 1000.0
                pen = penetration_mm()
                max_pen = max(max_pen, pen)
                dec = supervisor.check(q_prev, q_next, tip_prev, tip_cmd, float(tip_port[2]), pen)
                if not dec["ok"]:
                    aborted = True
                    abort_reason = dec["reason"]
                    print("gravity_stream", dec["action"], dec["reason"], "pen", round(pen, 3), flush=True)
                    return False
                if np.max(np.abs(q_next - q_prev)) > MAX_STEP_DEG + 1e-6:
                    aborted = True
                    abort_reason = "joint_step"
                    return False
                apply(q_next)
                world.step(render=False)
                q_prev = q_next
                q_cmd = q_next
                tip_prev = tip_cmd
            return True

        ok = stream(np.zeros(5), path[0], bias_home, bias_pre)
        if ok:
            hold(path[0] + bias_pre, 0.5)
            q_cmd = path[0] + bias_pre
        last = max(1, len(path) - 1)
        for i, (prev, nxt) in enumerate(zip(path[:-1], path[1:])):
            if not ok:
                break
            a0 = i / last
            a1 = (i + 1) / last
            bias_from = (1.0 - a0) * bias_pre + a0 * bias_seat
            bias_to = (1.0 - a1) * bias_pre + a1 * bias_seat
            ok = stream(prev, nxt, bias_from, bias_to)
        tip_before, _ = hold(path[-1] + bias_seat, HOLD_S)
        tip_after, joints = hold(path[-1] + bias_seat, HOLD_S)
        max_pen = max(max_pen, penetration_mm())
        scored = score_adr0005(tip_before, tip_after, max_pen, aborted or supervisor.aborted)
        return {
            "id": "gravity_stream",
            "tip_in_port_mm": tip_before.tolist(),
            "hold_tip_in_port_mm": tip_after.tolist(),
            "end_joint_deg": joints.tolist(),
            "seat_joint_deg": path[-1].tolist(),
            "bias_home_deg": bias_home.tolist(),
            "bias_pre_deg": bias_pre.tolist(),
            "bias_seat_deg": bias_seat.tolist(),
            "max_penetration_mm": max_pen,
            "aborted": aborted or supervisor.aborted,
            "abort_reason": abort_reason or supervisor.abort_reason,
            "adr0005": scored,
        }

    rows = []
    print("case command_path", flush=True)
    rows.append(run_command_path())
    print("command_path tip", np.round(rows[-1]["tip_in_port_mm"], 3), "success", rows[-1]["adr0005"]["success"], flush=True)
    print("case gravity_stream", flush=True)
    rows.append(run_gravity_stream())
    print("gravity_stream tip", np.round(rows[-1]["tip_in_port_mm"], 3), "success", rows[-1]["adr0005"]["success"], flush=True)

    report = {
        "label": "MEASUREMENT: simulation seating check. Oracle tip scoring. Not a Phase 5 or Phase 7 rescore.",
        "config": str(CONFIG.relative_to(ROOT)),
        "contract": "ADR 0005",
        "cases": rows,
        "note": "True plug_tip scores seating. A command-path motion is not an insertion success.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("wrote", REPORT, flush=True)
    app.close()


if __name__ == "__main__":
    main()
