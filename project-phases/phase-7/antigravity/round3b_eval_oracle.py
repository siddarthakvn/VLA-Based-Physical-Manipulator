#!/usr/bin/env python3
"""Pre-registered Isaac Sim runner for round3_controller (2-D midpoint keyhole + latch margin + URDF gravity FF, ORACLE aiming).

Does NOT modify any file in recorded/ or workspace/.
Writes report and traces strictly under results_from_antigravity/.
"""

import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

EVAL_ROOT = Path("/home/kvn/phase 7 evaluation")
WS = EVAL_ROOT / "workspace"
sys.path.insert(0, str(WS / "simulation/isaac"))
sys.path.insert(0, str(WS / "scripts"))
sys.path.insert(0, str(EVAL_ROOT / "results_from_antigravity"))

from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402
from check_insert_teacher_v8 import teacher_action  # noqa: E402
from pivot5dof import Pivot5DofController, rpy_port_deg  # noqa: E402
from round3_controller import plan_keyhole_r3  # noqa: E402
from urdf_gravity import UrdfGravityModel  # noqa: E402

PROTECTED = {
    EVAL_ROOT / "recorded/configs/phase7_set1_config.json": "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1",
    WS / "simulation/isaac/safety_supervisor.py": "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca",
    WS / "simulation/isaac/check_insert_teacher_v8.py": "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc",
    EVAL_ROOT / "recorded/docs/0005-baseline-insertion-contract.md": "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c",
}

SCENE = WS / "simulation/isaac/usd/rj45_scene.usd"
URDF = WS / "simulation/isaac/output/rj45_arm.urdf"
DESIGN = EVAL_ROOT / "recorded/configs/rj45_fixture_design.json"
TEACHER_CFG = EVAL_ROOT / "recorded/configs/insert_oracle_v8_teacher_config.json"

DT = 1 / 120
ALIGN_S = -6.0
TARGET_SEAT_S = 14.5
MAX_FK_TIP_STEP_MM = 0.85
MAX_JOINT_STEP_CMD_DEG = 2.5


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def check_protected():
    for p, exp in PROTECTED.items():
        got = sha256(p)
        if got != exp:
            raise SystemExit(f"protected file hash mismatch: {p}: {got} != {exp}")


def axis_err_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arccos(np.clip(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b)), -1.0, 1.0))))


def rot_err_deg(Ra, Rb):
    rel = np.asarray(Ra, float).T @ np.asarray(Rb, float)
    return float(np.degrees(np.arccos(np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0))))


def main():
    cfg_path = Path(sys.argv[1]) if len(sys.argv) >= 2 else EVAL_ROOT / "results_from_antigravity/round3b_oracle_config.json"
    if not cfg_path.is_absolute():
        cfg_path = EVAL_ROOT / cfg_path
    cfg = json.loads(cfg_path.read_text())
    cfg_sha = sha256(cfg_path)
    check_protected()
    if cfg.get("source_set1_sha256") != PROTECTED[EVAL_ROOT / "recorded/configs/phase7_set1_config.json"]:
        raise SystemExit("source_set1_sha256 mismatch")

    report_path = EVAL_ROOT / cfg["report"]
    trace_dir = EVAL_ROOT / cfg["trace_dir"]
    if report_path.exists():
        raise SystemExit(f"refusing to overwrite existing report {report_path}")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    trace_dir.mkdir(parents=True, exist_ok=True)

    design = json.loads(DESIGN.read_text())
    teacher_cfg = json.loads(TEACHER_CFG.read_text())
    trials = cfg["trials"]
    max_steps = int(cfg["max_steps"])
    step_hold_s = float(cfg["step_hold_s"])
    settle_steps = int(cfg["physics_steps_after_reset"])
    pose_bounds = cfg["pose_bounds"]
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    grip_deg = float(design["grasp"]["gripper_joint_deg"])
    face = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    depths = np.linspace(ALIGN_S, TARGET_SEAT_S, 42).tolist()

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf
    ik = ArmIk(URDF)
    urdf = Urdf(URDF)
    p5_ctrl = Pivot5DofController(ik, design)
    grav_model = UrdfGravityModel(URDF)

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
    grip = np.radians(grip_deg)

    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    tool_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    port_authored = wpose(port_prim)
    tip_in_tool_authored = np.linalg.inv(wpose(tool_prim)) @ wpose(tip_prim)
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

    def port_true():
        return wpose(port_prim)

    def tip_true_port():
        T = port_true()
        return (np.linalg.inv(T) @ wpose(tip_prim))[:3, 3] * 1000.0

    def plug_rpy_port():
        return rpy_port_deg(port_true()[:3, :3].T @ wpose(tip_prim)[:3, :3])

    def plug_tilt_deg():
        return axis_err_deg(wpose(tip_prim)[:3, 2], port_true()[:3, 2])

    def tip_fk_world(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        T = urdf.fk(qd, "tool0")
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

    def tip_fk_port(q_deg):
        pw = tip_fk_world(q_deg) / 1000.0
        return aim["R"].T @ (pw - aim["p"]) * 1000.0

    def penetration_detail():
        plug_corners = [(wpose(prim) @ unit)[:3].T for prim in plug_parts]
        cubes = [(wpose(prim), np.array([float(UsdGeom.Cube(prim).GetSizeAttr().Get()) / 2.0] * 3)) for prim in boxes]
        cube_names = [str(prim.GetPath()) for prim in boxes]
        worst, which = 0.0, None
        for pname, corners in zip(("body", "latch"), plug_corners):
            corners_h = np.concatenate([corners, np.ones((len(corners), 1))], axis=1).T
            for cname, (wfc, half) in zip(cube_names, cubes):
                local = (np.linalg.inv(wfc) @ corners_h)[:3].T
                lo, hi = local.min(0), local.max(0)
                ov = np.minimum(hi, half) - np.maximum(lo, -half)
                if (ov > 0).all():
                    scale = np.linalg.norm(wfc[:3, :3], axis=0)
                    val = float(np.min(ov * scale) * 1000.0)
                    if val > worst:
                        worst, which = val, {"plug": pname, "cube": cname}
        return worst, which

    def set_trial_pose(trial):
        T_fix = fixture_transform(face, approach, trial["jack_shift_mm"], trial["jack_rot_deg"])
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        T_grasp = grasp_transform(trial["grasp_shift_mm"], trial["grasp_rot_deg"], tip_off)
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        world.reset()
        art.initialize()
        return T_fix, T_grasp

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds):
        n = max(1, int(seconds / DT))
        for _ in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)

    def ramp(q_from, q_to, seconds):
        n = max(1, int(seconds / DT))
        q_from = np.asarray(q_from, float)
        q_to = np.asarray(q_to, float)
        for i in range(1, n + 1):
            a = i / n
            qi = (1.0 - a) * q_from + a * q_to
            art.apply_action(ArticulationAction(joint_positions=full(qi)))
            world.step(render=False)

    def measure_bias(q_des, hold_s=1.6, max_it=12, tol_mm=0.005):
        teleport(q_des)
        q_cmd = np.array(q_des, float)
        target = tip_fk_world(q_des)
        for _ in range(max_it):
            hold(q_cmd, hold_s)
            tip = tip_fk_world(arm_deg())
            if np.linalg.norm(tip - target) <= tol_mm:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, arm_deg())
        return q_cmd - np.asarray(q_des, float)

    def ik_aim_baseline(up_mm, lat_mm, s_mm, q0):
        tip = aim["p"] + aim["R"] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = aim["R"][:, 2]
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=None if q0 is None else np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])

    def score_adr0005(tip_end, tip_hold, pen, aborted):
        depth_ok = tip_hold[2] >= 14.0
        centre_ok = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
        held_ok = (tip_end[2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
        safe_ok = (not aborted) and pen <= 0.1
        return {
            "depth_ok": bool(depth_ok), "centre_ok": bool(centre_ok),
            "held_ok": bool(held_ok), "safe_ok": bool(safe_ok),
            "success": bool(depth_ok and centre_ok and held_ok and safe_ok),
        }

    def clamp_step_q(q_prev_deg, q_target_deg):
        q_prev = np.asarray(q_prev_deg, float)
        dq = np.asarray(q_target_deg, float) - q_prev
        max_j = float(np.max(np.abs(dq)))
        alpha = min(1.0, MAX_JOINT_STEP_CMD_DEG / max_j) if max_j > MAX_JOINT_STEP_CMD_DEG else 1.0
        tip_prev = tip_fk_world(q_prev)
        for _ in range(12):
            cand = q_prev + alpha * dq
            step_mm = float(np.linalg.norm(tip_fk_world(cand) - tip_prev))
            if step_mm <= MAX_FK_TIP_STEP_MM:
                return cand
            alpha *= min(0.85, (MAX_FK_TIP_STEP_MM * 0.95) / max(step_mm, 1e-6))
        return q_prev + alpha * dq

    def apply_q_checked(q_next_deg, bias, use_ramp=True, ramp_s=0.15, hold_s=0.15):
        q_cmd = np.asarray(q_next_deg, float) + bias
        tip_prev = tip_fk_world(motion["q_des"])
        tip_cmd = tip_fk_world(q_next_deg)
        fk_tip = tip_fk_port(motion["q_des"])
        pen0, _ = penetration_detail()
        dec = supervisor.check(motion["q_cmd"], q_cmd, tip_prev, tip_cmd, float(fk_tip[2]), pen0)
        if not dec["ok"]:
            return {"status": "abort" if dec["action"] == "abort" else "reject", "reason": dec["reason"]}
        q_prev_cmd = motion["q_cmd"].copy()
        motion["q_des"] = np.asarray(q_next_deg, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = np.asarray(q_cmd, float)
        if use_ramp:
            ramp(q_prev_cmd, motion["q_cmd"], ramp_s)
            hold(motion["q_cmd"], hold_s)
        else:
            hold(motion["q_cmd"], 0.1)
        pen, which = penetration_detail()
        if pen > 0.1:
            supervisor.abort(f"penetration_{pen:.3f}_mm")
            return {"status": "abort", "reason": supervisor.abort_reason, "pen": pen, "which": which}
        return {"status": "ok", "reason": None, "pen": pen, "which": which}

    # Calibrate free-space URDF gravity-torque gains ONCE at nominal align pose (s=-6 mm)!
    zero_pose = {"jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
                 "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]}
    set_trial_pose(zero_pose)
    for _ in range(4):
        world.step(render=False)
    T_nom = port_true()
    aim["R"], aim["p"] = T_nom[:3, :3], T_nom[:3, 3]
    q_align_nom = ik_aim_baseline(0, 0, ALIGN_S, np.zeros(5))
    bias_nom = measure_bias(q_align_nom, hold_s=1.6, max_it=12, tol_mm=0.005)
    grav_gains = grav_model.fit_gain(q_align_nom, bias_nom, grip_deg)
    # Also do a single exact refinement pass on j2/j3/j5 if residual exists?
    # Note: let's measure free-space residual at s=-15 to check our model accuracy!
    q_m15 = ik_aim_baseline(0, 0, -15.0, q_align_nom)
    bias_m15_pred = grav_model.predict_bias(q_m15, grav_gains, bias_nom, grip_deg)
    teleport(q_m15 + bias_m15_pred)
    hold(q_m15 + bias_m15_pred, 1.0)
    err_m15_mm = float(np.linalg.norm(tip_fk_world(arm_deg()) - tip_fk_world(q_m15)))
    print("bias_nom", np.round(bias_nom, 3), "grav_gains", np.round(grav_gains, 3),
          "free_space_m15_err_mm", round(err_m15_mm, 4), flush=True)

    rows = []
    t_start = time.time()

    def write_report(done):
        by_block = {}
        for r in rows:
            b = r["block"]
            by_block.setdefault(b, {"n": 0, "successes": 0, "reasons": {}})
            by_block[b]["n"] += 1
            by_block[b]["successes"] += int(bool(r["success"]))
            rsn = r.get("reason") or "success"
            by_block[b]["reasons"][rsn] = by_block[b]["reasons"].get(rsn, 0) + 1
        out = {
            "label": "MEASUREMENT (simulation): round3b (round3_controller + 5 um gravity FF calib, ORACLE)",
            "oracle": True,
            "contract": cfg["contract"],
            "config": str(cfg_path.relative_to(EVAL_ROOT)),
            "config_sha256": cfg_sha,
            "source_set1_sha256": cfg["source_set1_sha256"],
            "gravity_ff_calib": {
                "bias_nom_deg": [round(float(x), 4) for x in bias_nom],
                "grav_gains_deg_per_nm": [round(float(x), 4) for x in grav_gains],
                "free_space_m15_err_mm": round(err_m15_mm, 4),
            },
            "complete": bool(done),
            "elapsed_s": round(time.time() - t_start, 2),
            "by_block": by_block,
            "successes": sum(int(bool(r["success"])) for r in rows),
            "n": len(rows),
            "rows": rows,
        }
        report_path.write_text(json.dumps(out, indent=1) + "\n")
        return out

    for trial in trials:
        supervisor.aborted = False
        supervisor.abort_reason = None
        T_fix, T_grasp = set_trial_pose(trial)
        for _ in range(settle_steps):
            world.step(render=False)

        T_true = port_true()
        T_tip_in_tool = np.linalg.inv(wpose(tool_prim)) @ wpose(tip_prim)
        aim["R"], aim["p"] = T_true[:3, :3], T_true[:3, 3]

        port_exp = T_fix @ port_authored
        tip_exp = T_grasp @ tip_in_tool_authored
        if (float(np.linalg.norm((T_true[:3, 3] - port_exp[:3, 3]) * 1000.0)) > pose_bounds["port_origin_mm"]
                or axis_err_deg(T_true[:3, 2], port_exp[:3, 2]) > pose_bounds["port_axis_deg"]
                or float(np.linalg.norm((T_tip_in_tool[:3, 3] - tip_exp[:3, 3]) * 1000.0)) > pose_bounds["grasp_tip_mm"]
                or rot_err_deg(T_tip_in_tool[:3, :3], tip_exp[:3, :3]) > pose_bounds["grasp_rot_deg"]):
            raise SystemExit(f"pose application failed on trial {trial['id']}")

        ctrl_name = trial["controller"]
        trace = []
        steps = 0
        reason = None
        plan_max_ov = None
        plan_fclr_s0 = None
        plan_lclr_s2 = None

        if ctrl_name == "oracle_teacher_v8":
            bias_use = bias_nom
            teleport(q_align_nom + bias_use)
            motion["q_des"] = np.asarray(q_align_nom, float)
            motion["bias"] = bias_use
            motion["q_cmd"] = motion["q_des"] + bias_use
            hold(motion["q_cmd"], 0.3)
            tip = tip_true_port()
            fk = tip_fk_port(motion["q_des"])
            goal_fk = np.array([0.0, 0.0, ALIGN_S]) - (tip - fk)
            q_al = ik_aim_baseline(float(goal_fk[0]), float(goal_fk[1]), float(goal_fk[2]), motion["q_des"])
            teleport(q_al + bias_use)
            motion["q_des"] = np.asarray(q_al, float)
            motion["q_cmd"] = motion["q_des"] + bias_use
            hold(motion["q_cmd"], 0.4)
            start_tip = tip_true_port().tolist()
            start_rpy = plug_rpy_port().tolist()
            max_pen = penetration_detail()[0]
            max_tilt = plug_tilt_deg()
            oneshot_used = False
            while steps < max_steps:
                tip_now = tip_true_port()
                action, fired = teacher_action(tip_now, teacher_cfg, oneshot_used)
                oneshot_used = oneshot_used or fired
                delta = np.asarray(action, float)
                nrm = float(np.linalg.norm(delta))
                if nrm > 1.0:
                    delta = delta / nrm
                fk_tip = tip_fk_port(motion["q_des"])
                goal_fk = (tip_now + delta) - (tip_now - fk_tip)
                q_next = ik_aim_baseline(float(goal_fk[0]), float(goal_fk[1]), float(goal_fk[2]), motion["q_des"])
                moved = apply_q_checked(q_next, bias_use, use_ramp=False)
                steps += 1
                tip_post = tip_true_port()
                pen_post, which_post = penetration_detail()
                tilt_post = plug_tilt_deg()
                max_pen = max(max_pen, pen_post)
                max_tilt = max(max_tilt, tilt_post)
                trace.append({"step": steps, "tip_mm": [round(float(x), 4) for x in tip_post],
                              "rpy_deg": [round(float(x), 3) for x in plug_rpy_port()],
                              "pen_mm": round(float(pen_post), 5), "overlap": which_post, "status": moved["status"]})
                if moved["status"] != "ok":
                    reason = moved["reason"]
                    break
                if tip_post[2] >= 14.0 and abs(tip_post[0]) <= 0.5 and abs(tip_post[1]) <= 0.5 and pen_post <= 0.1:
                    break
        else:
            # round3_controller: 2-D midpoint keyhole + latch-margin optimization + URDF gravity FF!
            traj, best = plan_keyhole_r3(p5_ctrl, T_true, T_tip_in_tool, depths)
            plan_max_ov = float(max(x["overlap_mm"] for x in traj))
            plan_fclr_s0 = float(best["best_clr"])
            plan_lclr_s2 = float(best["best_latch_clr"])
            q_al = np.degrees(traj[0]["q"])
            bias_al = grav_model.predict_bias(q_al, grav_gains, bias_nom, grip_deg)
            teleport(q_al + bias_al)
            motion["q_des"] = np.asarray(q_al, float)
            motion["bias"] = bias_al
            motion["q_cmd"] = motion["q_des"] + bias_al
            hold(motion["q_cmd"], 0.4)

            start_tip = tip_true_port().tolist()
            start_rpy = plug_rpy_port().tolist()
            max_pen = penetration_detail()[0]
            max_tilt = plug_tilt_deg()

            wp = 1
            stall_streak = 0
            while steps < max_steps and wp < len(traj):
                q_next = clamp_step_q(motion["q_des"], np.degrees(traj[wp]["q"]))
                bias_next = grav_model.predict_bias(q_next, grav_gains, bias_nom, grip_deg)
                s_cmd = float(traj[wp]["s_mm"])
                in_entry = (-0.5 <= s_cmd <= 2.5)
                moved = apply_q_checked(q_next, bias_next, use_ramp=True,
                                        ramp_s=0.20 if in_entry else 0.15,
                                        hold_s=0.20 if in_entry else 0.15)
                steps += 1
                tip_post = tip_true_port()
                pen_post, which_post = penetration_detail()
                tilt_post = plug_tilt_deg()
                max_pen = max(max_pen, pen_post)
                max_tilt = max(max_tilt, tilt_post)
                trace.append({
                    "step": steps,
                    "wp": wp,
                    "s_cmd": round(s_cmd, 3),
                    "tip_mm": [round(float(x), 4) for x in tip_post],
                    "rpy_deg": [round(float(x), 3) for x in plug_rpy_port()],
                    "tilt_deg": round(float(tilt_post), 3),
                    "pen_mm": round(float(pen_post), 5),
                    "overlap": which_post,
                    "status": moved["status"],
                    "reason": moved["reason"],
                })
                if moved["status"] != "ok":
                    reason = moved["reason"]
                    break
                if tip_post[2] >= 14.0 and abs(tip_post[0]) <= 0.5 and abs(tip_post[1]) <= 0.5 and pen_post <= 0.1:
                    break
                lag = s_cmd - float(tip_post[2])
                if lag > 1.0:
                    stall_streak += 1
                    if stall_streak >= 6:
                        reason = "stall_lead_cap"
                        break
                else:
                    stall_streak = 0
                    if float(np.max(np.abs(np.degrees(traj[wp]["q"]) - motion["q_des"]))) < 0.02:
                        wp += 1

        tip_before = tip_true_port()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true_port()
        pen_final, _ = penetration_detail()
        max_pen = max(max_pen, pen_final)
        sc = score_adr0005(tip_before, tip_hold, max_pen, supervisor.aborted)
        if supervisor.aborted:
            sc["safe_ok"] = False
            sc["success"] = False
        final_reason = None if sc["success"] else (supervisor.abort_reason or reason or "success_definition")

        rec = {
            "id": int(trial["id"]),
            "block": trial["block"],
            "controller": ctrl_name,
            "source_set1_id": trial.get("source_set1_id"),
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "plan_max_ov_mm": None if plan_max_ov is None else round(plan_max_ov, 4),
            "plan_fclr_s0_mm": None if plan_fclr_s0 is None else round(plan_fclr_s0, 4),
            "plan_lclr_s2_mm": None if plan_lclr_s2 is None else round(plan_lclr_s2, 4),
            "start_tip_mm": [round(float(x), 3) for x in start_tip],
            "start_rpy_deg": [round(float(x), 3) for x in start_rpy],
            "tip_before_hold_mm": [round(float(x), 3) for x in tip_before],
            "tip_after_hold_mm": [round(float(x), 3) for x in tip_hold],
            "end_rpy_deg": [round(float(x), 3) for x in plug_rpy_port()],
            "max_tilt_deg": round(float(max_tilt), 3),
            "max_penetration_mm": round(float(max_pen), 4),
            "hold_penetration_mm": round(float(pen_final), 4),
            "steps": steps,
            "aborted": bool(supervisor.aborted),
            "abort_reason": supervisor.abort_reason,
            "reason": final_reason,
            **sc,
        }
        rows.append(rec)
        (trace_dir / f"trial_{trial['id']:02d}.json").write_text(json.dumps(trace) + "\n")
        write_report(False)
        print(
            f"[{trial['id']:2d}/{len(trials)-1}] {trial['block']:23s} src={str(trial.get('source_set1_id')):>4s} "
            f"ok={int(sc['success'])} st={steps:2d} tip={np.round(tip_hold, 2)} "
            f"pen={max_pen:.3f} tilt={max_tilt:.2f} {final_reason}",
            flush=True,
        )

    out = write_report(True)
    gpu = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True,
    ).stdout
    out["gpu_this_process_mib"] = next(
        (int(r.split(",")[1]) for r in gpu.splitlines() if r and int(r.split(",")[0]) == os.getpid()),
        None,
    )
    report_path.write_text(json.dumps(out, indent=1) + "\n")
    check_protected()
    print("\n=== COMPLETE ===", flush=True)
    for b, stats in out["by_block"].items():
        print(f"  {b:25s}: {stats['successes']:2d} / {stats['n']:2d}  {stats['reasons']}", flush=True)
    app.close()


if __name__ == "__main__":
    main()
