#!/usr/bin/env python3
"""Phase 7 set 1: oracle diagnostics on the frozen trial list.

True port and true plug tip aim the motion. These scores stay separate from the
perception-in-the-loop tables. The teacher is the scripted v8 controller.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_oracle.py simulation/isaac/output/rj45_arm.urdf --report NEW.json
  ~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_oracle.py simulation/isaac/output/rj45_arm.urdf --smoke --report NEW.json
"""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "scripts"))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform, penetration_mm as cube_penetration  # noqa: E402
from check_insert_teacher_v8 import teacher_action  # noqa: E402
from eval_insert_policy_perception import load_actor  # noqa: E402
from phase7_set1_guard import GuardError, plan_protected_run  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
TRIALS = ROOT / "robot/reports/data/phase7_set1_config.json"
TEACHER = ROOT / "robot/reports/data/insert_oracle_v8_teacher_config.json"
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt"
REPORT = ROOT / "robot/reports/data/phase7_oracle.json"
SMOKE_REPORT = ROOT / "robot/reports/data/phase7_oracle_smoke.json"
DT = 1 / 120
ALIGN_S = -6.0
SEAT_S = 15.0
TIP_STEP_MM = 1.0
OBS_MM_SCALE = 10.0
MAX_STEPS = 80
STEP_HOLD_S = 0.1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--report", type=Path, default=None)
    ap.add_argument("--validate-only", action="store_true")
    args = ap.parse_args()
    try:
        plan = plan_protected_run(
            args.smoke, args.report, REPORT, SMOKE_REPORT, "oracle",
        )
    except GuardError as exc:
        raise SystemExit(str(exc)) from exc
    if args.validate_only:
        print(json.dumps({
            "validate_only": True,
            "mode": plan["mode"],
            "report": str(plan["report"]),
            "trial_ids": [row["id"] for row in plan["trials"]],
            "isaac_started": False,
        }))
        return
    design = json.loads(DESIGN.read_text())
    trials = plan["trials"]
    teacher_cfg = json.loads(TEACHER.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    if not CKPT.is_file():
        raise SystemExit(f"missing checkpoint {CKPT}")
    actor = load_actor(CKPT)

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf

    ik = ArmIk(args.urdf)
    urdf = Urdf(args.urdf)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Gf, Usd, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture_prim = stage.GetPrimAtPath("/World/rj45_fixture")
    fix_xf = UsdGeom.Xformable(fixture_prim)
    fix_op = fix_xf.AddTransformOp() if not fix_xf.GetOrderedXformOps() else fix_xf.GetOrderedXformOps()[0]
    plug_op = UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).GetOrderedXformOps()[0]
    plug_authored = np.array(plug_op.Get(), dtype=float).T
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)
    aim = {"R": np.eye(3), "p": np.zeros(3)}
    motion = {"q_des": np.zeros(5), "bias": np.zeros(5), "q_cmd": np.zeros(5)}

    def full(qd):
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = grip
        return q

    def arm_deg():
        q = np.degrees(np.asarray(art.get_joint_positions()))
        return np.array([q[dofs.index(n)] for n in ARM])

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    def port_true():
        return wpose(port_prim)

    def tip_true_port():
        T = port_true()
        tip = wpose(tip_prim)
        return (np.linalg.inv(T) @ tip)[:3, 3] * 1000.0

    def tip_fk_world(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        T = urdf.fk(qd, "tool0")
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

    def tip_fk_port(q_deg):
        pw = tip_fk_world(q_deg) / 1000.0
        return aim["R"].T @ (pw - aim["p"]) * 1000.0

    def penetration_mm():
        plug_corners = [(wpose(prim) @ unit)[:3].T for prim in plug_parts]
        cubes = []
        for prim in boxes:
            cube_world = wpose(prim)
            size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())
            cubes.append((cube_world, np.array([size / 2.0] * 3)))
        return cube_penetration(plug_corners, cubes)

    def set_trial_pose(trial):
        T_fix = fixture_transform(face, approach, trial["jack_shift_mm"], trial["jack_rot_deg"])
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        T_grasp = grasp_transform(trial["grasp_shift_mm"], trial["grasp_rot_deg"], tip_off)
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        # Editing the held plug under the articulation invalidates the physics view.
        world.reset()
        art.initialize()

    def ik_aim(up_mm, lat_mm, s_mm, q0):
        tip = aim["p"] + aim["R"] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = aim["R"][:, 2]
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=None if q0 is None else np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds):
        n = max(1, int(seconds / DT))
        for _ in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)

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

    def score(tip_end, tip_hold, pen, aborted):
        depth_ok = tip_hold[2] >= 14.0
        centre_ok = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
        held_ok = (tip_end[2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
        safe_ok = (not aborted) and pen <= 0.1
        return {
            "depth_ok": bool(depth_ok), "centre_ok": bool(centre_ok),
            "held_ok": bool(held_ok), "safe_ok": bool(safe_ok),
            "success": bool(depth_ok and centre_ok and held_ok and safe_ok),
        }

    def command_delta(delta, bias):
        delta = np.asarray(delta, float)
        norm = float(np.linalg.norm(delta))
        if norm > TIP_STEP_MM:
            delta = delta * (TIP_STEP_MM / norm)
        true_tip = tip_true_port()
        fk_tip = tip_fk_port(motion["q_des"])
        goal_true = true_tip + delta
        goal_fk = goal_true - (true_tip - fk_tip)
        q_next = ik_aim(float(goal_fk[0]), float(goal_fk[1]), float(goal_fk[2]), motion["q_des"])
        if q_next is None:
            supervisor.abort("ik_failed")
            return {"status": "abort", "reason": "ik_failed"}
        q_cmd = q_next + bias
        tip_prev = tip_fk_world(motion["q_des"])
        tip_cmd = tip_fk_world(q_next)
        dec = supervisor.check(motion["q_cmd"], q_cmd, tip_prev, tip_cmd, float(fk_tip[2]), penetration_mm())
        if not dec["ok"]:
            return {"status": "abort" if dec["action"] == "abort" else "reject", "reason": dec["reason"]}
        motion["q_des"] = np.asarray(q_next, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = np.asarray(q_cmd, float)
        hold(motion["q_cmd"], STEP_HOLD_S)
        pen = penetration_mm()
        if pen > 0.1:
            supervisor.abort(f"penetration_{pen:.3f}_mm")
            return {"status": "abort", "reason": supervisor.abort_reason}
        return {"status": "ok", "reason": None}

    def place_align(bias):
        tip = tip_true_port()
        fk = tip_fk_port(motion["q_des"])
        goal_fk = np.array([0.0, 0.0, ALIGN_S]) - (tip - fk)
        q_next = ik_aim(float(goal_fk[0]), float(goal_fk[1]), float(goal_fk[2]), motion["q_des"])
        if q_next is None:
            return False
        teleport(q_next + bias)
        motion["q_des"] = np.asarray(q_next, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.4)
        return True

    # Bias once at the nominal align pose, fixture unmoved. ASSUMPTION, same reuse as Phase 6.
    set_trial_pose({
        "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
        "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0],
    })
    for _ in range(4):
        world.step(render=False)
    T_nom = port_true()
    aim["R"], aim["p"] = T_nom[:3, :3], T_nom[:3, 3]
    q_align = ik_aim(0, 0, ALIGN_S, np.zeros(5))
    bias_align = measure_bias(q_align)
    print("bias align", np.round(bias_align, 3), flush=True)

    def finish(trial, controller, steps, first_action, start_tip):
        tip_before = tip_true_port()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true_port()
        pen = penetration_mm()
        sc = score(tip_before, tip_hold, pen, supervisor.aborted)
        rec = {
            "id": trial["id"],
            "controller": controller,
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "steps": steps,
            "first_action": first_action,
            "start_tip_mm": start_tip,
            "tip_before_hold_mm": tip_before.tolist(),
            "tip_after_hold_mm": tip_hold.tolist(),
            "penetration_mm": pen,
            "aborted": supervisor.aborted,
            "abort_reason": supervisor.abort_reason,
            **sc,
        }
        if not sc["success"]:
            rec["reason"] = supervisor.abort_reason or "success_definition"
        print(controller, "trial", trial["id"], "success", sc["success"],
              "tip", np.round(tip_hold, 3), "steps", steps, flush=True)
        return rec

    def run_controller(trial, controller):
        supervisor.aborted = False
        supervisor.abort_reason = None
        set_trial_pose(trial)
        for _ in range(6):
            world.step(render=False)
        T_true = port_true()
        aim["R"], aim["p"] = T_true[:3, :3], T_true[:3, 3]
        teleport(q_align + bias_align)
        motion["q_des"] = np.asarray(q_align, float)
        motion["bias"] = np.asarray(bias_align, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.3)
        if not place_align(bias_align):
            return {
                "id": trial["id"], "controller": controller, "success": False,
                "reason": "align_ik_failed", "tip_mm": tip_true_port().tolist(),
            }
        start = tip_true_port().tolist()
        last_action = np.zeros(3)
        first_action = None
        oneshot_used = False
        steps = 0
        while steps < MAX_STEPS:
            tip = tip_true_port()
            if controller == "oracle_teacher_v8":
                action, fired = teacher_action(tip, teacher_cfg, oneshot_used)
                oneshot_used = oneshot_used or fired
            else:
                err = tip - np.array([0.0, 0.0, SEAT_S])
                obs = np.concatenate([tip / OBS_MM_SCALE, err / OBS_MM_SCALE, last_action])
                import torch
                with torch.inference_mode():
                    action = actor(torch.as_tensor(obs, dtype=torch.float32)).numpy()
            if first_action is None:
                first_action = np.asarray(action, float).tolist()
            moved = command_delta(np.asarray(action, float) * TIP_STEP_MM, bias_align)
            last_action = np.clip(np.asarray(action, float), -1.0, 1.0)
            steps += 1
            if moved["status"] != "ok":
                rec = finish(trial, controller, steps, first_action, start)
                rec["reason"] = moved["reason"] or rec.get("reason")
                rec["success"] = False
                return rec
            tip_now = tip_true_port()
            pen = penetration_mm()
            if (tip_now[2] >= 14.0 and abs(tip_now[0]) <= 0.5 and abs(tip_now[1]) <= 0.5
                    and (not supervisor.aborted) and pen <= 0.1):
                return finish(trial, controller, steps, first_action, start)
        return finish(trial, controller, steps, first_action, start)

    report = plan["report"]
    report.parent.mkdir(parents=True, exist_ok=True)
    teacher_rows, policy_rows = [], []

    def write_report(done):
        out = {
            "label": "MEASUREMENT (simulation): Phase 7 set 1 oracle diagnostics, true poses",
            "smoke": bool(args.smoke),
            "complete": bool(done),
            "trials": str(TRIALS.relative_to(ROOT)),
            "teacher": {
                "controller": "oracle_teacher_v8",
                "note": "Scripted teacher. Not a learned policy and not a perception score.",
                "rows": teacher_rows,
                "successes": sum(int(r.get("success")) for r in teacher_rows),
                "n": len(teacher_rows),
            },
            "policy": {
                "controller": "insert_oracle_v12_round_0_oracle",
                "checkpoint": str(CKPT.relative_to(ROOT)),
                "note": "Learned policy with the true tip. Not a perception-in-the-loop score.",
                "rows": policy_rows,
                "successes": sum(int(r.get("success")) for r in policy_rows),
                "n": len(policy_rows),
            },
        }
        report.write_text(json.dumps(out, indent=1) + "\n")
        return out

    for trial in trials:
        teacher_rows.append(run_controller(trial, "oracle_teacher_v8"))
        write_report(False)
        policy_rows.append(run_controller(trial, "insert_oracle_v12_round_0_oracle"))
        write_report(False)

    out = write_report(True)
    gpu = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True,
    ).stdout
    out["gpu_this_process_mib"] = next(
        (int(r.split(",")[1]) for r in gpu.splitlines() if r and int(r.split(",")[0]) == os.getpid()),
        None,
    )
    report.write_text(json.dumps(out, indent=1) + "\n")
    print("rates", {"teacher": out["teacher"]["successes"], "policy": out["policy"]["successes"]}, flush=True)
    app.close()


if __name__ == "__main__":
    main()
