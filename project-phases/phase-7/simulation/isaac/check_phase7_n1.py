#!/usr/bin/env python3
"""Phase 7 set 1: scripted N1 insertion with perception in the loop (simulation).

The trial list is frozen in robot/reports/data/phase7_set1_config.json before the run.
Each trial applies the frozen jack shift, jack rotation, and grasp offset.
M1 estimates the jack. When P1b is also valid, the same-image tip-in-port offset aims the
plug. Perception never commands joints directly: estimates become IK targets, and the
safety supervisor gates every command. True Isaac poses score ADR 0005 only.
Near-face method is N1, chosen in ADR 0005 section 9. Probe decisions use FK of the
measured joints (simulation readback; the real servos have no position feedback).

  ~/isaacsim-511-env/bin/python simulation/isaac/check_phase7_n1.py <urdf> \
      --resume-from 8 --resume-to 15 --preserved robot/reports/data/phase7_n1_perception.json \
      --report experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json
  ~/isaacsim-511-env/bin/python simulation/isaac/check_phase7_n1.py <urdf> \
      --validate-only --resume-from 8 --resume-to 15 \
      --report experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json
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
sys.path.insert(0, str(ROOT / "perception"))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402
from phase7_scene import fixture_transform, grasp_transform, penetration_mm as cube_penetration  # noqa: E402
from phase7_set1_guard import GuardError, plan_n1  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
CONFIG = ROOT / "robot/reports/data/phase7_set1_config.json"
REPORT = ROOT / "robot/reports/data/phase7_n1_perception.json"
SMOKE_REPORT = ROOT / "robot/reports/data/phase7_n1_perception_smoke.json"
DT = 1 / 120
PRE_S = -25.0
ALIGN_S = -6.0
NEAR_S = -1.0
SEAT_S = 15.0
SEAT_SPEED_MM_S = 1.0
SEARCH_RADIUS_MM = 1.6
SEARCH_PITCH_MM = 0.10
PROBE_BUDGET = 856
ALIGN_SPEED_MM_S = 6.0
LATERAL_SPEED_MM_S = 8.0
RETRACT_SPEED_MM_S = 8.0
STALL_LAG_MM = 0.45
STALL_STEPS = 24
RENDER_STEPS = 8


def spiral(pitch, radius):
    pts = [(0.0, 0.0)]
    r = pitch
    while r <= radius + 1e-9:
        n = max(6, int(round(2 * np.pi * r / pitch)))
        for k in range(n):
            a = 2 * np.pi * k / n
            pts.append((r * np.cos(a), r * np.sin(a)))
        r += pitch
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--resume-from", type=int, default=None)
    ap.add_argument("--resume-to", type=int, default=None)
    ap.add_argument("--preserved", type=Path, default=None)
    ap.add_argument("--report", type=Path, default=None)
    ap.add_argument("--validate-only", action="store_true")
    args = ap.parse_args()
    try:
        plan = plan_n1(
            args.smoke, args.resume_from, args.resume_to, args.preserved,
            args.report, REPORT, SMOKE_REPORT,
        )
    except GuardError as exc:
        raise SystemExit(str(exc)) from exc
    if args.validate_only:
        print(json.dumps({
            "validate_only": True,
            "mode": plan["mode"],
            "report": str(plan["report"]),
            "trial_ids": [row["id"] for row in plan["trials"]],
            "preserved_ids": [row["id"] for row in plan["preserved_rows"]],
            "isaac_started": False,
        }))
        return
    cfg = json.loads(CONFIG.read_text())
    design = json.loads(DESIGN.read_text())
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    trials = plan["trials"]

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf
    from common import Calibration, Fixture, Plug, inv
    from localizers import MarkerLocalizer
    from keypoint_net import PlugKeypointLocalizer
    import cv2

    ik = ArmIk(args.urdf)
    urdf = Urdf(args.urdf)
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
    plug_xf = UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug"))
    plug_ops = plug_xf.GetOrderedXformOps()
    if not plug_ops:
        raise RuntimeError("held_plug has no transform")
    plug_op = plug_ops[0]
    plug_authored = np.array(plug_op.Get(), dtype=float).T
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    cam = Camera(prim_path=cam_info["prim"], resolution=(640, 480))
    world.reset()
    cam.initialize()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

    # Estimated port used for aiming. Updated only from perception.
    aim = {"R": np.eye(3), "p": np.zeros(3)}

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

    def _angle_deg(a, b):
        a = np.asarray(a, float)
        b = np.asarray(b, float)
        a = a / np.linalg.norm(a)
        b = b / np.linalg.norm(b)
        return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))

    def plug_tilt_deg():
        # Score-only. Plug body +Z vs the true port +Z. The body prim is scaled, so normalize.
        z_plug = wpose(plug_parts[0])[:3, 2]
        z_port = port_true()[:3, 2]
        return _angle_deg(z_plug, z_port)

    def axis_err_deg(T_est):
        # Score-only. Estimated approach axis vs the true port axis.
        return _angle_deg(T_est[:3, 2], port_true()[:3, 2])

    def fk_tool(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        return urdf.fk(qd, "tool0")

    def tip_fk_world(q_deg):
        T = fk_tool(q_deg)
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

    def tip_est(q_deg):
        pw = tip_fk_world(q_deg) / 1000.0
        return aim["R"].T @ (pw - aim["p"]) * 1000.0

    def tip_meas_world():
        return tip_fk_world(arm_deg())

    def penetration_mm():
        plug_corners = [(wpose(prim) @ unit)[:3].T for prim in plug_parts]
        cubes = []
        for prim in boxes:
            world = wpose(prim)
            size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())
            cubes.append((world, np.array([size / 2.0] * 3)))
        return cube_penetration(plug_corners, cubes)

    def set_trial_pose(trial):
        T_fix = fixture_transform(face, approach, trial["jack_shift_mm"], trial["jack_rot_deg"])
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        T_grasp = grasp_transform(trial["grasp_shift_mm"], trial["grasp_rot_deg"], tip_off)
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        # Editing the held plug under the articulation invalidates the physics view.
        world.reset()
        art.initialize()
        cam.initialize()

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

    def hold(q_cmd, seconds, render=False):
        n = max(1, int(seconds / DT))
        tips = []
        for i in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=render and i >= n - RENDER_STEPS)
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

    def capture_bgr():
        for _ in range(RENDER_STEPS):
            world.step(render=True)
        rgba = np.asarray(cam.get_rgba())
        if rgba.size == 0:
            return None
        rgb = rgba[:, :, :3].astype(np.uint8)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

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
        out["m1_quality"] = m.get("quality")
        out["p1b_quality"] = plug_out.get("quality")
        if m.get("valid"):
            T_base_port = T_base_cam @ m["T_cam_port"]
            out["T_base_port_est"] = T_base_port
            if plug_out.get("valid"):
                T_port_tip = inv(m["T_cam_port"]) @ plug_out["T_cam_plug_tip"]
                out["tip_in_port_est_mm"] = (T_port_tip[:3, 3] * 1000.0).tolist()
        # Score-only errors against the true port. Not used for aiming.
        T_true = port_true()
        if m.get("valid"):
            d = out["T_base_port_est"][:3, 3] - T_true[:3, 3]
            out["port_pos_err_mm"] = (T_true[:3, :3].T @ d * 1000.0).tolist()
        return out

    def set_aim(T_base_port):
        aim["R"] = np.asarray(T_base_port[:3, :3], float)
        aim["p"] = np.asarray(T_base_port[:3, 3], float)

    motion = {"q_des": np.zeros(5), "bias": np.zeros(5), "q_cmd": np.zeros(5)}

    def goto(q_des, bias, speed_mm_s, settle_s=0.0, watch_stall=False, stop_pen_mm=None,
             stop_depth_mm=None):
        q_des = np.asarray(q_des, float)
        bias = np.asarray(bias, float)
        q_from = motion["q_des"].copy()
        bias_from = motion["bias"].copy()
        tip0 = tip_fk_world(q_from)
        tip1 = tip_fk_world(q_des)
        dist = float(np.linalg.norm(tip1 - tip0))
        n = max(2, int(np.ceil(dist / max(speed_mm_s, 0.5) / DT)))
        if n > 20000:
            supervisor.abort(f"goto_steps_{n}")
            return {"status": "abort", "reason": supervisor.abort_reason}
        q_prev_cmd = motion["q_cmd"].copy()
        tip_prev_cmd = tip_fk_world(q_from)
        lag_steps = 0
        status, reason = "ok", None
        for i in range(1, n + 1):
            a = i / n
            q_d = (1.0 - a) * q_from + a * q_des
            b = (1.0 - a) * bias_from + a * bias
            q_cmd = q_d + b
            tip_cmd = tip_fk_world(q_d)
            s = float(tip_est(q_d)[2])
            dec = supervisor.check(q_prev_cmd, q_cmd, tip_prev_cmd, tip_cmd, s, penetration_mm())
            if dec["action"] == "reject":
                q_cmd = 0.5 * (q_prev_cmd + q_cmd)
                q_d = 0.5 * (motion["q_des"] + q_d)
                tip_cmd = tip_fk_world(q_d)
                s = float(tip_est(q_d)[2])
                dec = supervisor.check(q_prev_cmd, q_cmd, tip_prev_cmd, tip_cmd, s, penetration_mm())
            if not dec["ok"]:
                status = "abort" if dec["action"] == "abort" else "reject"
                reason = dec["reason"]
                print("goto", status, reason, "s", round(s, 3), "pen", round(penetration_mm(), 3),
                      flush=True)
                break
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)
            q_prev_cmd = q_cmd
            motion["q_des"], motion["bias"], motion["q_cmd"] = q_d, b, q_cmd
            tip_prev_cmd = tip_cmd
            tip_meas = tip_meas_world()
            if tip_meas[2] < TABLE_Z_MM + 5.0:
                supervisor.abort("below_table_clearance")
                status, reason = "abort", supervisor.abort_reason
                break
            if float(np.linalg.norm(tip_meas - tip_cmd)) > 8.0:
                supervisor.abort("tracking")
                status, reason = "abort", supervisor.abort_reason
                break
            pen = penetration_mm()
            if stop_pen_mm is not None and pen > stop_pen_mm:
                status, reason = "stall", f"probe_contact_{pen:.3f}"
                break
            if pen > 0.1:
                supervisor.abort(f"penetration_{pen:.3f}_mm")
                status, reason = "abort", supervisor.abort_reason
                break
            meas_s = float(tip_est(arm_deg())[2])
            if stop_depth_mm is not None and meas_s >= stop_depth_mm:
                status, reason = "ok", "entered"
                break
            if watch_stall and s > -0.2:
                if (s - meas_s) > STALL_LAG_MM:
                    lag_steps += 1
                else:
                    lag_steps = 0
                if lag_steps >= STALL_STEPS:
                    status, reason = "stall", "probe_stall"
                    break
        if settle_s > 0 and status == "ok":
            hold(motion["q_cmd"], settle_s)
        return {"status": status, "reason": reason}

    def score(tip_end, tip_hold, pen, aborted):
        depth_ok = tip_hold[2] >= 14.0
        centre_ok = abs(tip_hold[0]) <= 0.5 and abs(tip_hold[1]) <= 0.5
        held_ok = (tip_end[2] - tip_hold[2]) <= 1.0 and tip_hold[2] >= 14.0
        safe_ok = (not aborted) and pen <= 0.1
        return {"depth_ok": bool(depth_ok), "centre_ok": bool(centre_ok), "held_ok": bool(held_ok),
                "safe_ok": bool(safe_ok),
                "success": bool(depth_ok and centre_ok and held_ok and safe_ok)}

    # Nominal port and biases, fixture unmoved. Aiming later uses the estimated port.
    set_trial_pose({
        "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
        "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0],
    })
    for _ in range(4):
        world.step(render=False)
    T_nom = port_true()
    set_aim(T_nom)
    q_home = np.zeros(5)
    q_pre = ik_aim(0, 0, PRE_S, q_home)
    q_align = ik_aim(0, 0, ALIGN_S, q_pre)
    q_near = ik_aim(0, 0, NEAR_S, q_align)
    bias_pre = measure_bias(q_pre)
    bias_align = measure_bias(q_align)
    bias_near = measure_bias(q_near)
    print("bias pre", np.round(bias_pre, 3), "bias align", np.round(bias_align, 3),
          "bias near", np.round(bias_near, 3), flush=True)

    # Perceived-tip minus FK-tip, in the estimated port. Zero until a same-image look.
    corr = {"d": np.zeros(3), "src": "fk_estimated_port"}

    spiral_pts = spiral(SEARCH_PITCH_MM, SEARCH_RADIUS_MM)

    diag = {"tilt_near": None, "axis_err": None}

    def fail(trial, reason, **extra):
        rec = {"id": trial["id"], "jack_shift_mm": trial["jack_shift_mm"],
               "jack_rot_deg": trial["jack_rot_deg"], "grasp_shift_mm": trial["grasp_shift_mm"],
               "grasp_rot_deg": trial["grasp_rot_deg"], "success": False,
               "reason": reason, "tip_mm": tip_true_port().tolist(),
               "penetration_mm": penetration_mm(), "aborted": supervisor.aborted,
               "abort_reason": supervisor.abort_reason, "aim_source": corr["src"],
               "corr_mm": corr["d"].tolist(), "plug_tilt_deg": plug_tilt_deg(),
               "plug_tilt_near_deg": diag["tilt_near"], "axis_err_deg": diag["axis_err"]}
        rec.update(extra)
        print("trial", trial["id"], "success", False, "reason", reason,
              "tip", np.round(tip_true_port(), 3), "pen", round(penetration_mm(), 3), flush=True)
        return rec

    def update_corr(look_rec):
        """Same-image tip minus FK tip, both in the current estimated port."""
        tip_fk = tip_est(arm_deg())
        if (look_rec.get("m1_valid") and look_rec.get("p1b_valid")
                and look_rec.get("tip_in_port_est_mm") is not None):
            tip_si = np.asarray(look_rec["tip_in_port_est_mm"], float)
            corr["d"] = tip_si - tip_fk
            corr["src"] = "same_image"
        else:
            corr["d"] = np.zeros(3)
            corr["src"] = "fk_estimated_port"
        return tip_fk

    def ik_perceived(up, lat, s, q0):
        # Command the FK tip so the perceived tip lands on (up, lat, s).
        d = corr["d"]
        return ik_aim(up - d[0], lat - d[1], s - d[2], q0)

    def trim(up_fk, lat_fk, bias):
        # Simulation readback only. Real servos have no joint position feedback.
        for _ in range(4):
            tip = tip_est(arm_deg())
            if abs(tip[0] - up_fk) <= 0.04 and abs(tip[1] - lat_fk) <= 0.04:
                return True
            q_fix = ik_aim(up_fk + (up_fk - tip[0]), lat_fk + (lat_fk - tip[1]),
                           NEAR_S - corr["d"][2], motion["q_des"])
            if q_fix is None:
                return False
            moved_fix = goto(q_fix, bias, 2.0, settle_s=0.25)
            if moved_fix["status"] != "ok":
                return False
        tip = tip_est(arm_deg())
        return abs(tip[0] - up_fk) <= 0.06 and abs(tip[1] - lat_fk) <= 0.06

    def run_trial(trial):
        supervisor.aborted = False
        supervisor.abort_reason = None
        corr["d"] = np.zeros(3)
        corr["src"] = "fk_estimated_port"
        diag["tilt_near"] = None
        diag["axis_err"] = None
        set_trial_pose(trial)
        for _ in range(6):
            world.step(render=False)
        set_aim(T_nom)
        teleport(q_pre + bias_pre)
        motion["q_des"] = np.asarray(q_pre, float)
        motion["bias"] = np.asarray(bias_pre, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.6, render=True)
        look = perceive()
        print("trial", trial["id"], "look1", look["m1_valid"], "p1b", look.get("p1b_valid"),
              look.get("port_pos_err_mm"), "tip_si", look.get("tip_in_port_est_mm"), flush=True)
        if not look["m1_valid"]:
            return fail(trial, "m1_invalid_preinsert", look_pre=_public(look), aborted=False)

        set_aim(look["T_base_port_est"])
        tip_fk = update_corr(look)
        print("trial", trial["id"], "corr1", corr["src"], np.round(corr["d"], 3),
              "fk", np.round(tip_fk, 3), flush=True)
        q_corr = ik_perceived(0.0, 0.0, PRE_S, arm_deg())
        if q_corr is None:
            return fail(trial, "preinsert_ik_failed", look_pre=_public(look))
        moved = goto(q_corr, bias_pre, ALIGN_SPEED_MM_S, settle_s=0.3)
        if moved["status"] != "ok":
            return fail(trial, moved["reason"] or "preinsert_move_failed", look_pre=_public(look))

        q_align_est = ik_perceived(0.0, 0.0, ALIGN_S, motion["q_des"])
        if q_align_est is None or goto(q_align_est, bias_align, ALIGN_SPEED_MM_S, settle_s=0.3)["status"] != "ok":
            return fail(trial, supervisor.abort_reason or "align_move_failed", look_pre=_public(look))
        look2 = perceive()
        print("trial", trial["id"], "look2", look2["m1_valid"], "p1b", look2.get("p1b_valid"),
              look2.get("port_pos_err_mm"), "tip_si", look2.get("tip_in_port_est_mm"), flush=True)
        if look2["m1_valid"]:
            set_aim(look2["T_base_port_est"])
            look_used = look2
        else:
            look_used = look  # freeze last good jack estimate
        tip_fk = update_corr(look_used)
        print("trial", trial["id"], "corr2", corr["src"], np.round(corr["d"], 3),
              "fk", np.round(tip_fk, 3), flush=True)
        q_near_est = ik_perceived(0.0, 0.0, NEAR_S, motion["q_des"])
        if q_near_est is None or goto(q_near_est, bias_near, 2.0, settle_s=0.5)["status"] != "ok":
            return fail(trial, supervisor.abort_reason or "near_move_failed",
                        look_pre=_public(look), look_align=_public(look2))
        diag["tilt_near"] = plug_tilt_deg()
        diag["axis_err"] = (axis_err_deg(look_used["T_base_port_est"])
                            if look_used.get("T_base_port_est") is not None else None)
        print("trial", trial["id"], "near tip_true", np.round(tip_true_port(), 3),
              "fk_est", np.round(tip_est(arm_deg()), 3), "pen", round(penetration_mm(), 3),
              "tilt", round(diag["tilt_near"], 3),
              "axis_err", None if diag["axis_err"] is None else round(diag["axis_err"], 3),
              flush=True)

        probes = 0
        entered = False
        stall_count = 0
        enter_up = enter_lat = 0.0
        d = corr["d"]
        for du, dv in spiral_pts:
            if probes >= PROBE_BUDGET:
                break
            probes += 1
            up_fk, lat_fk = du - d[0], dv - d[1]
            q_try = ik_aim(up_fk, lat_fk, NEAR_S - d[2], motion["q_des"])
            if q_try is None:
                continue
            lat = goto(q_try, bias_near, LATERAL_SPEED_MM_S)
            if lat["status"] != "ok":
                return fail(trial, lat["reason"] or "lateral_move_failed", probes=probes,
                            look_pre=_public(look), look_align=_public(look2))
            trimmed = trim(up_fk, lat_fk, bias_near)
            if not trimmed:
                stall_count += 1
                if supervisor.aborted:
                    return fail(trial, supervisor.abort_reason or "trim_failed", probes=probes,
                                look_pre=_public(look), look_align=_public(look2))
            q_push = ik_aim(up_fk, lat_fk, SEAT_S - d[2], motion["q_des"])
            if q_push is None:
                continue
            tip_pre = tip_true_port()
            push = goto(q_push, bias_near, SEAT_SPEED_MM_S, watch_stall=True, stop_pen_mm=0.08,
                        stop_depth_mm=0.6)
            if probes <= 45 or probes % 25 == 0 or push["status"] == "abort":
                print("trial", trial["id"], "probe", probes, "pre", np.round(tip_pre, 3),
                      "push", push["status"], push["reason"],
                      "tip_true", np.round(tip_true_port(), 3),
                      "fk_s", round(float(tip_est(arm_deg())[2]), 3),
                      "pen", round(penetration_mm(), 3), "trim", trimmed, flush=True)
            if push["status"] == "abort":
                return fail(trial, push["reason"], probes=probes, entered=False,
                            look_pre=_public(look), look_align=_public(look2))
            tip_fk_est = tip_est(arm_deg())
            if push["status"] == "ok" and tip_fk_est[2] > 0.6:
                entered = True
                enter_up, enter_lat = up_fk, lat_fk
                break
            if push["status"] == "stall":
                stall_count += 1
            q_back = ik_aim(up_fk, lat_fk, ALIGN_S - d[2], motion["q_des"])
            if q_back is None:
                return fail(trial, "retract_ik_failed", probes=probes,
                            look_pre=_public(look), look_align=_public(look2))
            back = goto(q_back, bias_align, RETRACT_SPEED_MM_S)
            if back["status"] != "ok":
                return fail(trial, back["reason"] or "retract_failed", probes=probes,
                            look_pre=_public(look), look_align=_public(look2))
            if probes % 25 == 0:
                print("trial", trial["id"], "probe", probes, "tip_true",
                      np.round(tip_true_port(), 3), "stalls", stall_count, flush=True)

        if entered and not supervisor.aborted:
            q_seat = ik_aim(enter_up, enter_lat, SEAT_S - d[2], motion["q_des"])
            if q_seat is not None:
                seat = goto(q_seat, bias_near, SEAT_SPEED_MM_S, settle_s=0.25)
                print("trial", trial["id"], "seat", seat, "tip_true",
                      np.round(tip_true_port(), 3), flush=True)
                if seat["status"] != "ok":
                    return fail(trial, seat["reason"] or "seat_failed", probes=probes,
                                entered=True, look_pre=_public(look), look_align=_public(look2))

        tip_before = tip_true_port()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true_port()
        pen = penetration_mm()
        sc = score(tip_before, tip_hold, pen, supervisor.aborted)
        rec = {"id": trial["id"], "jack_shift_mm": trial["jack_shift_mm"],
               "jack_rot_deg": trial["jack_rot_deg"], "grasp_shift_mm": trial["grasp_shift_mm"],
               "grasp_rot_deg": trial["grasp_rot_deg"], "probes": probes,
               "entered": bool(entered), "stalls": stall_count, "aim_source": corr["src"],
               "corr_mm": corr["d"].tolist(),
               "tip_before_hold_mm": tip_before.tolist(), "tip_after_hold_mm": tip_hold.tolist(),
               "penetration_mm": pen, "aborted": supervisor.aborted,
               "abort_reason": supervisor.abort_reason,
               "look_pre": _public(look), "look_align": _public(look2),
               "tip_fk_est_mm": tip_fk.tolist(), "plug_tilt_near_deg": diag["tilt_near"],
               "plug_tilt_deg": plug_tilt_deg(), "axis_err_deg": diag["axis_err"], **sc}
        if not sc["success"]:
            rec["reason"] = supervisor.abort_reason or "success_definition"
        print("trial", trial["id"], "success", sc["success"], "tip", np.round(tip_hold, 3),
              "probes", probes, "entered", entered, flush=True)
        return rec

    def _public(look):
        keep = ("m1_valid", "p1b_valid", "m1_quality", "p1b_quality", "port_pos_err_mm",
                "tip_in_port_est_mm")
        return {k: look.get(k) for k in keep}

    report = plan["report"]
    report.parent.mkdir(parents=True, exist_ok=True)
    results = [dict(row) for row in plan["preserved_rows"]]

    def write_report(done):
        n_done = len(results)
        wins = sum(int(r.get("success")) for r in results)
        out = {
            "label": "MEASUREMENT (simulation): Phase 7 set 1, scripted N1, perception in the loop",
            "smoke": bool(args.smoke),
            "complete": bool(done),
            "config": str(CONFIG.relative_to(ROOT)),
            "trials": results,
            "n": n_done,
            "successes": wins,
            "success_fraction": wins / n_done if n_done else None,
        }
        if plan["mode"] == "resume":
            out["resume"] = {
                "preserved_source": plan["preserved_path"],
                "preserved_ids": [row["id"] for row in plan["preserved_rows"]],
                "ran_ids": [row["id"] for row in plan["trials"]],
            }
        report.write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
        return out

    for trial in trials:
        results.append(run_trial(trial))
        write_report(False)

    out = write_report(True)
    n = out["n"]
    wins = out["successes"]
    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out["gpu_this_process_mib"] = next((int(r.split(",")[1]) for r in gpu.splitlines()
                                        if r and int(r.split(",")[0]) == os.getpid()), None)
    report.write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    print("rates", {"n": n, "successes": wins, "success_fraction": out["success_fraction"]}, flush=True)
    app.close()


if __name__ == "__main__":
    main()
