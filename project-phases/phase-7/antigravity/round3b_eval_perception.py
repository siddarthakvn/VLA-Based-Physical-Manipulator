#!/usr/bin/env python3
"""Pre-registered PERCEPTION-IN-THE-LOOP Isaac Sim runner for round3b (round3_controller + 5 um gravity FF calib, with stored traces).

Strictly separate from oracle runs:
  - M1 (ArUco) + P1b (plug keypoints) on rendered IMX219 frames aim the arm.
  - NO true Isaac poses are used for aiming, planning, gravity calibration per trial,
    or stall detection.
  - True Isaac USD poses are used ONLY for ADR 0005 scoring and score-only error logs.
  - Every command passes unmodified workspace/simulation/isaac/safety_supervisor.py.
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
sys.path.insert(0, str(WS / "perception"))
sys.path.insert(0, str(EVAL_ROOT / "results_from_antigravity"))

from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402
from pivot5dof import Pivot5DofController, rpy_port_deg  # noqa: E402
from round3_controller import plan_keyhole_r3  # noqa: E402
from urdf_gravity import UrdfGravityModel  # noqa: E402

PROTECTED = {
    EVAL_ROOT / "recorded/configs/phase7_set1_config.json": "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1",
    WS / "simulation/isaac/safety_supervisor.py": "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca",
    EVAL_ROOT / "recorded/docs/0005-baseline-insertion-contract.md": "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c",
}

SCENE = WS / "simulation/isaac/usd/rj45_scene.usd"
URDF = WS / "simulation/isaac/output/rj45_arm.urdf"
DESIGN = EVAL_ROOT / "recorded/configs/rj45_fixture_design.json"
SCENE_CHECK = WS / "robot/reports/data/isaac_scene_check.json"

DT = 1 / 120
PRE_S = -25.0
ALIGN_S = -6.0
TARGET_SEAT_S = 14.5
RENDER_STEPS = 8
MAX_FK_TIP_STEP_MM = 0.85
MAX_JOINT_STEP_CMD_DEG = 2.5


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def check_protected():
    for p, exp in PROTECTED.items():
        if sha256(p) != exp:
            raise SystemExit(f"protected file hash mismatch: {p}")


def axis_err_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arccos(np.clip(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b)), -1.0, 1.0))))


def main():
    cfg_path = Path(sys.argv[1]) if len(sys.argv) >= 2 else EVAL_ROOT / "results_from_antigravity/round3b_perception_config.json"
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
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    grip_deg = float(design["grasp"]["gripper_joint_deg"])
    face = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    depths = np.linspace(ALIGN_S, TARGET_SEAT_S, 42).tolist()

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf
    from common import Calibration, Fixture, Plug, inv
    from localizers import MarkerLocalizer
    from keypoint_net import PlugKeypointLocalizer
    import cv2

    ik = ArmIk(URDF)
    urdf = Urdf(URDF)
    p5_ctrl = Pivot5DofController(ik, design)
    grav_model = UrdfGravityModel(URDF)
    calib, fixture, plug = Calibration(), Fixture(), Plug()
    m1 = MarkerLocalizer(calib, fixture)
    p1b = PlugKeypointLocalizer(calib, plug, mode="map")

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera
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
    cam = Camera(prim_path=cam_info["prim"], resolution=(640, 480))
    world.reset()
    cam.initialize()
    dofs = list(art.dof_names)
    grip = np.radians(grip_deg)

    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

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

    def plug_tilt_deg():
        return axis_err_deg(wpose(tip_prim)[:3, 2], port_true()[:3, 2])

    def tip_fk_world(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        T = urdf.fk(qd, "tool0")
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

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
        cam.initialize()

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
        q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
        for i in range(1, n + 1):
            qi = (1.0 - i / n) * q_from + (i / n) * q_to
            art.apply_action(ArticulationAction(joint_positions=full(qi)))
            world.step(render=False)

    def capture_bgr():
        for _ in range(RENDER_STEPS):
            world.step(render=True)
        rgba = np.asarray(cam.get_rgba())
        if rgba.size == 0:
            return None
        return cv2.cvtColor(rgba[:, :, :3].astype(np.uint8), cv2.COLOR_RGB2BGR)

    def perceive():
        img = capture_bgr()
        q_meas = arm_deg()
        qd = {n: np.radians(v) for n, v in zip(ARM, q_meas)}
        T_base_cam = urdf.fk(qd, "link_5") @ calib.T_link5_cam
        prior = inv(T_base_cam) @ fixture.T_base_port_nominal
        out = {"image_ok": img is not None, "m1_valid": False, "p1b_valid": False}
        if img is None:
            return out
        m = m1(img, prior)
        plug_out = p1b(img)
        out["m1_valid"] = bool(m.get("valid"))
        out["p1b_valid"] = bool(plug_out.get("valid"))
        if m.get("valid"):
            T_bp = T_base_cam @ m["T_cam_port"]
            out["T_base_port_est"] = T_bp
            # Score-only errors
            T_tr = port_true()
            out["port_pos_err_mm"] = (T_tr[:3, :3].T @ (T_bp[:3, 3] - T_tr[:3, 3]) * 1000.0).tolist()
            out["port_axis_err_deg"] = axis_err_deg(T_bp[:3, 2], T_tr[:3, 2])
            if plug_out.get("valid"):
                T_pt = inv(m["T_cam_port"]) @ plug_out["T_cam_plug_tip"]
                out["tip_in_port_est_mm"] = (T_pt[:3, 3] * 1000.0).tolist()
        return out

    def measure_bias(q_des, hold_s=1.6, max_it=12, tol_mm=0.005):
        teleport(q_des)
        q_cmd = np.array(q_des, float)
        target = tip_fk_world(q_des)
        for _ in range(max_it):
            hold(q_cmd, hold_s)
            if np.linalg.norm(tip_fk_world(arm_deg()) - target) <= tol_mm:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, arm_deg())
        return q_cmd - np.asarray(q_des, float)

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

    def score_adr0005(tip_end, tip_hold, pen, aborted):
        depth_ok = tip_hold[2] >= 14.0
        centre_ok = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
        held_ok = (tip_end[2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
        safe_ok = (not aborted) and pen <= 0.1
        return {"depth_ok": bool(depth_ok), "centre_ok": bool(centre_ok),
                "held_ok": bool(held_ok), "safe_ok": bool(safe_ok),
                "success": bool(depth_ok and centre_ok and held_ok and safe_ok)}

    # Nominal free-space gravity calibration once (matches check_phase7_n1.py)
    set_trial_pose({"jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
                    "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]})
    for _ in range(4):
        world.step(render=False)
    T_nom = fixture.T_base_port_nominal
    def ik_port(T_p, s_mm, q0):
        tip = T_p[:3, 3] + T_p[:3, 2] * (s_mm / 1000.0)
        z = T_p[:3, 2]
        sol = ik.solve(tip - tip_off * z, z, q0=np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])
    q_pre_nom = ik_port(T_nom, PRE_S, np.zeros(5))
    q_al_nom = ik_port(T_nom, ALIGN_S, q_pre_nom)
    bias_nom = measure_bias(q_al_nom)
    grav_gains = grav_model.fit_gain(q_al_nom, bias_nom, grip_deg)
    print("bias_nom", np.round(bias_nom, 3), "grav_gains", np.round(grav_gains, 3), flush=True)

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
            "label": "MEASUREMENT (simulation): round3b PERCEPTION-IN-THE-LOOP (round3_controller + 5 um gravity FF, M1+P1b aiming, ADR 0005 true-pose scoring)",
            "oracle": False,
            "contract": cfg["contract"],
            "config": str(cfg_path.relative_to(EVAL_ROOT)),
            "config_sha256": cfg_sha,
            "source_set1_sha256": cfg["source_set1_sha256"],
            "complete": bool(done),
            "elapsed_s": round(time.time() - t_start, 2),
            "by_block": by_block,
            "successes": sum(int(bool(r["success"])) for r in rows),
            "n": len(rows),
            "rows": rows,
        }
        report_path.write_text(json.dumps(out, indent=1) + "\n")
        return out

    for trial in cfg["trials"]:
        supervisor.aborted = False
        supervisor.abort_reason = None
        set_trial_pose(trial)
        for _ in range(int(cfg["physics_steps_after_reset"])):
            world.step(render=False)

        # Step 1: Go to nominal pre-insert (s=-25 mm) and perceive with M1+P1b
        b_pre = grav_model.predict_bias(q_pre_nom, grav_gains, bias_nom, grip_deg)
        teleport(q_pre_nom + b_pre)
        motion_q_des = q_pre_nom.copy()
        motion_q_cmd = q_pre_nom + b_pre
        hold(motion_q_cmd, 0.3)
        look1 = perceive()
        if not look1["m1_valid"]:
            rows.append({"id": trial["id"], "block": trial["block"], "source_set1_id": trial.get("source_set1_id"),
                         "success": False, "reason": "perception_m1_invalid_pre", "m1_pre_valid": False,
                         "p1b_pre_valid": look1["p1b_valid"], "tip_after_hold_mm": tip_true_port().tolist(),
                         "max_penetration_mm": penetration_detail()[0], "aborted": False, "abort_reason": None})
            write_report(False)
            print(f"[{trial['id']:2d}] {trial['block']:17s} M1 invalid at pre", flush=True)
            continue

        T_est = look1["T_base_port_est"]
        # Step 2: Move safely to estimated align (s=-6 mm)
        q_al = ik_port(T_est, ALIGN_S, motion_q_des)
        if q_al is None:
            rows.append({"id": trial["id"], "block": trial["block"], "source_set1_id": trial.get("source_set1_id"),
                         "success": False, "reason": "align_ik_failed", "tip_after_hold_mm": tip_true_port().tolist(),
                         "max_penetration_mm": penetration_detail()[0], "aborted": False, "abort_reason": None})
            write_report(False)
            continue
        # Ramp smoothly from pre to align in checked steps
        move_ok = True
        reason = None
        for _ in range(40):
            qn = clamp_step_q(motion_q_des, q_al)
            bn = grav_model.predict_bias(qn, grav_gains, bias_nom, grip_deg)
            qc = qn + bn
            s_est = float((T_est[:3, :3].T @ (tip_fk_world(motion_q_des) / 1000.0 - T_est[:3, 3]))[2] * 1000.0)
            dec = supervisor.check(motion_q_cmd, qc, tip_fk_world(motion_q_des), tip_fk_world(qn), s_est, penetration_detail()[0])
            if not dec["ok"]:
                move_ok = False
                reason = dec["reason"]
                break
            ramp(motion_q_cmd, qc, 0.08)
            motion_q_des, motion_q_cmd = qn, qc
            if penetration_detail()[0] > 0.1:
                supervisor.abort(f"penetration_{penetration_detail()[0]:.3f}_mm")
                move_ok = False
                reason = supervisor.abort_reason
                break
            if float(np.max(np.abs(q_al - motion_q_des))) < 0.05:
                break
        hold(motion_q_cmd, 0.25)

        look2 = None
        trace = []
        max_pen = penetration_detail()[0]
        max_tilt = plug_tilt_deg()
        steps = 0
        if move_ok:
            look2 = perceive()
            if not look2["m1_valid"]:
                move_ok = False
                reason = "perception_m1_invalid_align"
            else:
                T_est = look2["T_base_port_est"]
                # Same-image tip offset correction (NO true pose!)
                corr = np.zeros(3)
                if look2["p1b_valid"] and "tip_in_port_est_mm" in look2:
                    tip_fk_est = (T_est[:3, :3].T @ (tip_fk_world(arm_deg()) / 1000.0 - T_est[:3, 3])) * 1000.0
                    corr = np.asarray(look2["tip_in_port_est_mm"], float) - tip_fk_est
                # Apply same-image tip shift to T_tip_in_tool_est (orientation nominal; no oracle grasp!)
                T_tip_est = np.eye(4)
                T_tip_est[2, 3] = tip_off
                # Convert port-frame corr into estimated port shift (subtracting corr from T_est origin)
                T_est_corr = T_est.copy()
                T_est_corr[:3, 3] = T_est[:3, 3] - T_est[:3, :3] @ (corr / 1000.0)
                traj, _ = plan_keyhole_r3(p5_ctrl, T_est_corr, T_tip_est, depths)
                trace = []
                wp = 0
                stall_streak = 0
                while steps < int(cfg["max_steps"]) and wp < len(traj):
                    qn = clamp_step_q(motion_q_des, np.degrees(traj[wp]["q"]))
                    bn = grav_model.predict_bias(qn, grav_gains, bias_nom, grip_deg)
                    qc = qn + bn
                    s_est_now = float((T_est_corr[:3, :3].T @ (tip_fk_world(motion_q_des) / 1000.0 - T_est_corr[:3, 3]))[2] * 1000.0)
                    dec = supervisor.check(motion_q_cmd, qc, tip_fk_world(motion_q_des), tip_fk_world(qn), s_est_now, penetration_detail()[0])
                    steps += 1
                    if not dec["ok"]:
                        reason = dec["reason"]
                        break
                    s_cmd_i = float(traj[wp]["s_mm"])
                    in_entry = (-0.5 <= s_cmd_i <= 2.5)
                    ramp(motion_q_cmd, qc, 0.20 if in_entry else 0.15)
                    hold(qc, 0.20 if in_entry else 0.15)
                    motion_q_des, motion_q_cmd = qn, qc
                    pen_post = penetration_detail()[0]
                    max_pen = max(max_pen, pen_post)
                    max_tilt = max(max_tilt, plug_tilt_deg())
                    trace.append({
                        "step": steps, "wp": wp, "s_cmd": round(float(traj[wp]["s_mm"]), 3),
                        "s_meas_est_mm": round(float((T_est_corr[:3, :3].T @ (tip_fk_world(arm_deg()) / 1000.0 - T_est_corr[:3, 3]))[2] * 1000.0), 3),
                        "tip_true_mm": [round(float(x), 4) for x in tip_true_port()],
                        "rpy_true_deg": [round(float(x), 3) for x in rpy_port_deg(port_true()[:3, :3].T @ wpose(tip_prim)[:3, :3])],
                        "pen_mm": round(float(pen_post), 5),
                    })
                    if pen_post > 0.1:
                        supervisor.abort(f"penetration_{pen_post:.3f}_mm")
                        reason = supervisor.abort_reason
                        break
                    # Stall check strictly from FK of measured joints in estimated port!
                    s_meas_est = float((T_est_corr[:3, :3].T @ (tip_fk_world(arm_deg()) / 1000.0 - T_est_corr[:3, 3]))[2] * 1000.0)
                    if float(traj[wp]["s_mm"]) - s_meas_est > 1.0:
                        stall_streak += 1
                        if stall_streak >= 6:
                            reason = "stall_lead_cap_est"
                            break
                    else:
                        stall_streak = 0
                        if float(np.max(np.abs(np.degrees(traj[wp]["q"]) - motion_q_des))) < 0.03:
                            wp += 1

        tip_before = tip_true_port()
        hold(motion_q_cmd, 1.0)
        tip_hold = tip_true_port()
        pen_final = penetration_detail()[0]
        max_pen = max(max_pen, pen_final)
        sc = score_adr0005(tip_before, tip_hold, max_pen, supervisor.aborted)
        if supervisor.aborted:
            sc["safe_ok"] = False
            sc["success"] = False
        final_reason = None if sc["success"] else (supervisor.abort_reason or reason or "success_definition")

        rec = {
            "id": int(trial["id"]),
            "block": trial["block"],
            "controller": "round3b_perception",
            "source_set1_id": trial.get("source_set1_id"),
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "m1_pre_valid": look1["m1_valid"],
            "p1b_pre_valid": look1["p1b_valid"],
            "m1_align_valid": None if look2 is None else look2["m1_valid"],
            "p1b_align_valid": None if look2 is None else look2["p1b_valid"],
            "align_port_pos_err_mm": None if (look2 is None or not look2["m1_valid"]) else [round(x, 3) for x in look2["port_pos_err_mm"]],
            "align_port_axis_err_deg": None if (look2 is None or not look2["m1_valid"]) else round(look2["port_axis_err_deg"], 3),
            "tip_before_hold_mm": [round(float(x), 3) for x in tip_before],
            "tip_after_hold_mm": [round(float(x), 3) for x in tip_hold],
            "max_tilt_deg": round(float(max_tilt), 3),
            "max_penetration_mm": round(float(max_pen), 4),
            "steps": steps,
            "aborted": bool(supervisor.aborted),
            "abort_reason": supervisor.abort_reason,
            "reason": final_reason,
            **sc,
        }
        rows.append(rec)
        trace_payload = {
            "id": int(trial["id"]),
            "source_set1_id": trial.get("source_set1_id"),
            "m1_pre_valid": look1["m1_valid"],
            "p1b_pre_valid": look1["p1b_valid"],
            "m1_align_valid": None if look2 is None else look2["m1_valid"],
            "p1b_align_valid": None if look2 is None else look2["p1b_valid"],
            "align_port_pos_err_mm": None if (look2 is None or not look2["m1_valid"]) else [round(x, 3) for x in look2["port_pos_err_mm"]],
            "align_port_axis_err_deg": None if (look2 is None or not look2["m1_valid"]) else round(look2["port_axis_err_deg"], 3),
            "steps": locals().get("trace", []),
        }
        (trace_dir / f"trial_{trial['id']:02d}.json").write_text(json.dumps(trace_payload) + "\n")
        write_report(False)
        print(
            f"[{trial['id']:2d}/{len(cfg['trials'])-1}] {trial['block']:17s} src={str(trial.get('source_set1_id')):>4s} "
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
    print("\n=== PERCEPTION COMPLETE ===", flush=True)
    for b, stats in out["by_block"].items():
        print(f"  {b:20s}: {stats['successes']:2d} / {stats['n']:2d}  {stats['reasons']}", flush=True)
    app.close()


if __name__ == "__main__":
    main()
