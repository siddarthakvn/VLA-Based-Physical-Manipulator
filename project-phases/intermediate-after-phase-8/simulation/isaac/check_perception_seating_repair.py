#!/usr/bin/env python3
"""Perception-aimed seating repair after the near-face diagnosis (simulation).

Same MoveIt approach and M1+P1b aiming as the unrepaired perception path.
After the align look, the near stand-off is held further out by the diagnostic
depth bias, then a near look re-aims up and lateral from the camera. N1 then
searches from that stand-off. True Isaac poses score only.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_perception_seating_repair.py <urdf> \
      --gui --plan robot/reports/data/sim_insert_moveit_plan.json \
      --report robot/reports/data/sim_insert_moveit_n1_perception_repair_check.json

Refuses to overwrite an existing report. Not a Phase 5 or Phase 7 rescore.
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
sys.path.insert(0, str(ROOT))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from language.ground_command import ground  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
CONFIG = ROOT / "robot/reports/data/sim_insert_moveit_n1_perception_repair_config.json"
PROTECTED = {
    ROOT / "robot/reports/data/near_face_check.json",
    ROOT / "robot/reports/data/near_face_smoke.json",
    ROOT / "robot/reports/data/insertion_trials.json",
    ROOT / "robot/reports/data/sim_command_check.json",
    ROOT / "robot/reports/data/sim_seating_check.json",
    ROOT / "robot/reports/data/sim_seating_n1_check.json",
    ROOT / "robot/reports/data/sim_seating_n1_gui_check.json",
    ROOT / "robot/reports/data/moveit_coarse_plan_check.json",
    ROOT / "robot/reports/data/sim_insert_moveit_n1_check.json",
    ROOT / "robot/reports/data/sim_insert_moveit_n1_perception_check.json",
    ROOT / "robot/reports/data/perception_seating_diag.json",
    ROOT / "robot/reports/data/sim_insert_moveit_plan.json",
    ROOT / "robot/reports/data/live_sim_insert_session.json",
    ROOT / "robot/reports/data/phase7_n1_perception.json",
}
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
OUT = ROOT / "simulation/isaac/output/perception_seating_repair"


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


def _jsonable(obj):
    if hasattr(obj, "item"):
        return obj.item()
    if hasattr(obj, "tolist"):
        return obj.tolist()
    return str(obj)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    ap.add_argument("--gui", action="store_true",
                    help="open the Isaac Sim window; still scores ADR 0005")
    ap.add_argument("--plan", type=Path, required=True,
                    help="MoveIt coarse-approach plan JSON with waypoints_deg")
    ap.add_argument("--report", type=Path, required=True,
                    help="write this report; refuse to overwrite")
    args = ap.parse_args()
    if args.report.exists():
        raise SystemExit(f"refusing to overwrite {args.report}")
    if args.report.resolve() in {p.resolve() for p in PROTECTED}:
        raise SystemExit(f"refusing to write a protected report {args.report}")
    cfg = json.loads(CONFIG.read_text())
    repair_near_s = float(cfg["repair"]["commanded_near_s_mm"])
    design = json.loads(DESIGN.read_text())
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    plan = json.loads(args.plan.read_text())
    if not plan.get("success") or not plan.get("waypoints_deg"):
        raise SystemExit("MoveIt plan is missing or unsuccessful")
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0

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
    app = SimulationApp({"headless": not args.gui})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera
    from pxr import Usd, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    cam = Camera(prim_path=cam_info["prim"], resolution=(640, 480))
    world.reset()
    cam.initialize()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    boxes = [p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture")) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

    # Estimated port used for aiming. Updated only from perception after the first look.
    aim = {"R": np.eye(3), "p": np.zeros(3)}
    corr = {"d": np.zeros(3), "src": "fk_estimated_port"}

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
        z_plug = wpose(plug_parts[0])[:3, 2]
        z_port = port_true()[:3, 2]
        return _angle_deg(z_plug, z_port)

    def axis_err_deg(T_est):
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
        worst = 0.0
        bounds = []
        for p in boxes:
            r = UsdGeom.Cube(p).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            bounds.append((np.array(r.GetMin()), np.array(r.GetMax())))
        for prim in plug_parts:
            w = (wpose(prim) @ unit)[:3].T
            lo, hi = w.min(0), w.max(0)
            for blo, bhi in bounds:
                ov = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (ov > 0).all():
                    worst = max(worst, float(ov.min() * 1000))
        return worst

    def ik_aim(up_mm, lat_mm, s_mm, q0):
        tip = aim["p"] + aim["R"] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = aim["R"][:, 2]
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=None if q0 is None else np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])

    def ik_perceived(up, lat, s, q0):
        d = corr["d"]
        return ik_aim(up - d[0], lat - d[1], s - d[2], q0)

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds, render=None):
        n = max(1, int(seconds / DT))
        tips = []
        draw = args.gui if render is None else render
        for i in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=draw)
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
            return out, None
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
        T_true = port_true()
        if m.get("valid"):
            d = out["T_base_port_est"][:3, 3] - T_true[:3, 3]
            out["port_pos_err_mm"] = (T_true[:3, :3].T @ d * 1000.0).tolist()
            out["axis_err_deg"] = axis_err_deg(out["T_base_port_est"])
        return out, img

    def set_aim(T_base_port):
        aim["R"] = np.asarray(T_base_port[:3, :3], float)
        aim["p"] = np.asarray(T_base_port[:3, 3], float)

    def update_corr(look_rec):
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

    def public(look):
        keep = ("image_ok", "m1_valid", "p1b_valid", "m1_quality", "p1b_quality",
                "port_pos_err_mm", "tip_in_port_est_mm", "axis_err_deg")
        return {k: look.get(k) for k in keep}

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
            world.step(render=args.gui)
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

    def resample(points, max_step=3.0):
        pts = [np.asarray(p, float) for p in points]
        out = [pts[0]]
        for a, b in zip(pts, pts[1:]):
            delta = b - a
            n = max(1, int(np.ceil(float(np.max(np.abs(delta))) / max_step)))
            for i in range(1, n + 1):
                out.append(a + delta * (i / n))
        return out

    def stream_to(q_goal, bias_goal, frames=8):
        q_goal = np.asarray(q_goal, float)
        bias_goal = np.asarray(bias_goal, float)
        max_step = 0.0
        for _ in range(4000):
            q_from = motion["q_des"].copy()
            bias_from = motion["bias"].copy()
            remain = q_goal - q_from
            remain_b = bias_goal - bias_from
            span = max(float(np.max(np.abs(remain))), float(np.max(np.abs(remain_b))))
            if span <= 1e-6:
                return {"status": "ok", "reason": None, "max_step_deg": max_step}
            scale = min(1.0, 3.0 / span)
            q_prev_cmd = motion["q_cmd"].copy()
            tip_prev = tip_fk_world(q_from)
            accepted = False
            for _half in range(8):
                q_d = q_from + remain * scale
                b = bias_from + remain_b * scale
                q_cmd = q_d + b
                tip_cmd = tip_fk_world(q_d)
                s = float(tip_est(q_d)[2])
                dec = supervisor.check(q_prev_cmd, q_cmd, tip_prev, tip_cmd, s, penetration_mm())
                if dec["ok"]:
                    accepted = True
                    break
                if dec["action"] == "abort":
                    print("stream abort", dec["reason"], flush=True)
                    return {"status": "abort", "reason": dec["reason"], "max_step_deg": max_step}
                scale *= 0.5
            if not accepted:
                print("stream reject", dec["reason"], flush=True)
                return {"status": "reject", "reason": dec["reason"], "max_step_deg": max_step}
            step = float(np.max(np.abs(q_cmd - q_prev_cmd)))
            max_step = max(max_step, step)
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            for _ in range(frames):
                world.step(render=args.gui)
            motion["q_des"] = q_d
            motion["bias"] = b
            motion["q_cmd"] = q_cmd
            if penetration_mm() > 0.1:
                supervisor.abort(f"penetration_{penetration_mm():.3f}_mm")
                return {"status": "abort", "reason": supervisor.abort_reason, "max_step_deg": max_step}
        return {"status": "reject", "reason": "stream_step_budget", "max_step_deg": max_step}

    def trim(up_fk, lat_fk, bias):
        for _ in range(4):
            tip = tip_est(arm_deg())
            if abs(tip[0] - up_fk) <= 0.04 and abs(tip[1] - lat_fk) <= 0.04:
                return True
            q_fix = ik_aim(up_fk + (up_fk - tip[0]), lat_fk + (lat_fk - tip[1]),
                           repair_near_s - corr["d"][2], motion["q_des"])
            if q_fix is None:
                return False
            moved_fix = goto(q_fix, bias, 2.0, settle_s=0.25)
            if moved_fix["status"] != "ok":
                return False
        tip = tip_est(arm_deg())
        return abs(tip[0] - up_fk) <= 0.06 and abs(tip[1] - lat_fk) <= 0.06

    def fail(reason, **extra):
        rec = {"success": False, "reason": reason, "tip_mm": tip_true_port().tolist(),
               "penetration_mm": penetration_mm(), "aborted": supervisor.aborted,
               "abort_reason": supervisor.abort_reason, "aim_source": corr["src"],
               "corr_mm": corr["d"].tolist(), "plug_tilt_deg": plug_tilt_deg()}
        rec.update(extra)
        print("success", False, "reason", reason, "tip", np.round(tip_true_port(), 3), flush=True)
        return rec

    # Design pre-insert and gravity bias come from the unmoved nominal fixture.
    # That is the coarse MoveIt goal, not the online seating estimate.
    T_nom = port_true()
    set_aim(T_nom)
    q_home = np.zeros(5)
    q_pre = ik_aim(0, 0, PRE_S, q_home)
    q_align = ik_aim(0, 0, ALIGN_S, q_pre)
    q_near = ik_aim(0, 0, NEAR_S, q_align)
    if q_pre is None or q_align is None or q_near is None:
        raise SystemExit("design pre-insert IK failed")
    bias_pre = measure_bias(q_pre)
    bias_align = measure_bias(q_align)
    bias_near = measure_bias(q_near)
    print("bias pre", np.round(bias_pre, 3), "bias align", np.round(bias_align, 3),
          "bias near", np.round(bias_near, 3), flush=True)

    if args.gui:
        print("Isaac Sim window is open. Watch the perception seating repair.", flush=True)
    motion["q_des"] = arm_deg()
    motion["bias"] = np.zeros(5)
    motion["q_cmd"] = motion["q_des"].copy()
    print("returning home", flush=True)
    homed = stream_to(q_home, np.zeros(5))
    if homed["status"] != "ok":
        raise SystemExit(f"home stream failed: {homed}")
    hold(motion["q_cmd"], 1.0)

    task = ground(cfg["accept_command"])
    print("accept command", repr(cfg["accept_command"]), "valid", task.get("valid"),
          task.get("reason") or (task.get("cable_id"), task.get("port_id")), flush=True)
    if not task.get("valid"):
        raise SystemExit("accept command was rejected")
    print("accepted: MoveIt coarse approach, then repaired perception-aimed N1 seating", flush=True)

    waypoints = resample(plan["waypoints_deg"])
    approached = stream_to(waypoints[0], np.zeros(5))
    if approached["status"] != "ok":
        raise SystemExit(f"plan start stream failed: {approached}")
    max_step = approached["max_step_deg"]
    for waypoint in waypoints[1:]:
        moved = stream_to(waypoint, np.zeros(5))
        max_step = max(max_step, moved["max_step_deg"])
        if moved["status"] != "ok":
            raise SystemExit(f"approach stream failed: {moved}")
    end_approach = arm_deg()
    print("approach end", np.round(end_approach, 3), "max_step", round(max_step, 3), flush=True)

    arrived = goto(q_pre, bias_pre, ALIGN_SPEED_MM_S, settle_s=0.25)
    if arrived["status"] != "ok":
        trial = fail(arrived["reason"] or "arrive_pre_failed")
    else:
        hold(motion["q_cmd"], 0.6, render=True)
        look, img = perceive()
        OUT.mkdir(parents=True, exist_ok=True)
        if img is not None:
            cv2.imwrite(str(OUT / "look_pre.png"), img)
        print("look1", look["m1_valid"], "p1b", look.get("p1b_valid"),
              look.get("port_pos_err_mm"), "tip_si", look.get("tip_in_port_est_mm"), flush=True)
        if not look["m1_valid"]:
            trial = fail("m1_invalid_preinsert", look_pre=public(look),
                         approach_end_joint_deg=end_approach.tolist(),
                         approach_max_step_deg=max_step)
        else:
            set_aim(look["T_base_port_est"])
            tip_fk = update_corr(look)
            print("corr1", corr["src"], np.round(corr["d"], 3), "fk", np.round(tip_fk, 3), flush=True)
            q_corr = ik_perceived(0.0, 0.0, PRE_S, arm_deg())
            if q_corr is None:
                trial = fail("preinsert_ik_failed", look_pre=public(look))
            else:
                moved = goto(q_corr, bias_pre, ALIGN_SPEED_MM_S, settle_s=0.3)
                if moved["status"] != "ok":
                    trial = fail(moved["reason"] or "preinsert_move_failed", look_pre=public(look))
                else:
                    q_align_est = ik_perceived(0.0, 0.0, ALIGN_S, motion["q_des"])
                    if q_align_est is None or goto(q_align_est, bias_align, ALIGN_SPEED_MM_S,
                                                   settle_s=0.3)["status"] != "ok":
                        trial = fail(supervisor.abort_reason or "align_move_failed",
                                     look_pre=public(look))
                    else:
                        look2, img2 = perceive()
                        if img2 is not None:
                            cv2.imwrite(str(OUT / "look_align.png"), img2)
                        print("look2", look2["m1_valid"], "p1b", look2.get("p1b_valid"),
                              look2.get("port_pos_err_mm"), "tip_si", look2.get("tip_in_port_est_mm"),
                              flush=True)
                        if look2["m1_valid"]:
                            set_aim(look2["T_base_port_est"])
                            look_used = look2
                        else:
                            look_used = look
                        tip_fk = update_corr(look_used)
                        print("corr2", corr["src"], np.round(corr["d"], 3),
                              "fk", np.round(tip_fk, 3), flush=True)
                        ready_for_n1 = False
                        q_near_est = ik_perceived(0.0, 0.0, repair_near_s, motion["q_des"])
                        if q_near_est is None or goto(q_near_est, bias_near, 2.0,
                                                      settle_s=0.5)["status"] != "ok":
                            trial = fail(supervisor.abort_reason or "near_move_failed",
                                         look_pre=public(look), look_align=public(look2))
                        else:
                            look3, img3 = perceive()
                            if img3 is not None:
                                cv2.imwrite(str(OUT / "look_near.png"), img3)
                            print("look3", look3["m1_valid"], "p1b", look3.get("p1b_valid"),
                                  look3.get("port_pos_err_mm"), "tip_si", look3.get("tip_in_port_est_mm"),
                                  flush=True)
                            if look3.get("m1_valid") and look3.get("p1b_valid"):
                                set_aim(look3["T_base_port_est"])
                                look_used = look3
                                tip_fk = update_corr(look3)
                            else:
                                tip_fk = tip_est(arm_deg())
                            print("corr3", corr["src"], np.round(corr["d"], 3),
                                  "fk", np.round(tip_fk, 3), flush=True)
                            q_near_fix = ik_perceived(0.0, 0.0, repair_near_s, motion["q_des"])
                            if q_near_fix is None or goto(q_near_fix, bias_near, 2.0,
                                                          settle_s=0.4)["status"] != "ok":
                                trial = fail(supervisor.abort_reason or "near_correct_failed",
                                             look_pre=public(look), look_align=public(look2),
                                             look_near=public(look3))
                                ready_for_n1 = False
                            else:
                                ready_for_n1 = True
                                tilt_near = plug_tilt_deg()
                                axis_err = (axis_err_deg(look_used["T_base_port_est"])
                                            if look_used.get("T_base_port_est") is not None else None)
                                near_true = tip_true_port()
                                print("near tip_true", np.round(near_true, 3),
                                      "fk_est", np.round(tip_est(arm_deg()), 3),
                                      "pen", round(penetration_mm(), 3),
                                      "tilt", round(tilt_near, 3),
                                      "axis_err", None if axis_err is None else round(axis_err, 3),
                                      "stand_off", repair_near_s, flush=True)
                        if ready_for_n1:
                            spiral_pts = spiral(SEARCH_PITCH_MM, SEARCH_RADIUS_MM)
                            if len(spiral_pts) > PROBE_BUDGET:
                                raise SystemExit(f"spiral {len(spiral_pts)} exceeds budget {PROBE_BUDGET}")
                            probes = 0
                            entered = False
                            stall_count = 0
                            enter_up = enter_lat = 0.0
                            d = corr["d"]
                            trial = None
                            for du, dv in spiral_pts:
                                if probes >= PROBE_BUDGET:
                                    break
                                probes += 1
                                up_fk, lat_fk = du - d[0], dv - d[1]
                                q_try = ik_aim(up_fk, lat_fk, repair_near_s - d[2], motion["q_des"])
                                if q_try is None:
                                    continue
                                lat = goto(q_try, bias_near, LATERAL_SPEED_MM_S)
                                if lat["status"] != "ok":
                                    trial = fail(lat["reason"] or "lateral_move_failed", probes=probes,
                                                 look_pre=public(look), look_align=public(look2))
                                    break
                                trimmed = trim(up_fk, lat_fk, bias_near)
                                if not trimmed:
                                    stall_count += 1
                                    if supervisor.aborted:
                                        trial = fail(supervisor.abort_reason or "trim_failed",
                                                     probes=probes, look_pre=public(look),
                                                     look_align=public(look2))
                                        break
                                q_push = ik_aim(up_fk, lat_fk, SEAT_S - d[2], motion["q_des"])
                                if q_push is None:
                                    continue
                                push = goto(q_push, bias_near, SEAT_SPEED_MM_S, watch_stall=True,
                                            stop_pen_mm=0.08, stop_depth_mm=0.6)
                                if probes <= 3 or probes % 25 == 0 or push["status"] == "abort":
                                    print("probe", probes, "push", push["status"], push["reason"],
                                          "tip_true", np.round(tip_true_port(), 3),
                                          "fk_s", round(float(tip_est(arm_deg())[2]), 3),
                                          "pen", round(penetration_mm(), 3), "trim", trimmed,
                                          flush=True)
                                if push["status"] == "abort":
                                    trial = fail(push["reason"], probes=probes, entered=False,
                                                 look_pre=public(look), look_align=public(look2))
                                    break
                                tip_fk_est = tip_est(arm_deg())
                                if push["status"] == "ok" and tip_fk_est[2] > 0.6:
                                    entered = True
                                    enter_up, enter_lat = up_fk, lat_fk
                                    break
                                if push["status"] == "stall":
                                    stall_count += 1
                                q_back = ik_aim(up_fk, lat_fk, ALIGN_S - d[2], motion["q_des"])
                                if q_back is None:
                                    trial = fail("retract_ik_failed", probes=probes,
                                                 look_pre=public(look), look_align=public(look2))
                                    break
                                back = goto(q_back, bias_align, RETRACT_SPEED_MM_S)
                                if back["status"] != "ok":
                                    trial = fail(back["reason"] or "retract_failed", probes=probes,
                                                 look_pre=public(look), look_align=public(look2))
                                    break
                            if trial is None:
                                if entered and not supervisor.aborted:
                                    q_seat = ik_aim(enter_up, enter_lat, SEAT_S - d[2], motion["q_des"])
                                    if q_seat is not None:
                                        seat = goto(q_seat, bias_near, SEAT_SPEED_MM_S, settle_s=0.25)
                                        print("seat", seat, "tip_true", np.round(tip_true_port(), 3),
                                              flush=True)
                                        if seat["status"] != "ok":
                                            trial = fail(seat["reason"] or "seat_failed",
                                                         probes=probes, entered=True,
                                                         look_pre=public(look),
                                                         look_align=public(look2))
                                if trial is None:
                                    tip_before = tip_true_port()
                                    hold(motion["q_cmd"], 1.0)
                                    tip_hold = tip_true_port()
                                    pen = penetration_mm()
                                    sc = score(tip_before, tip_hold, pen, supervisor.aborted)
                                    trial = {
                                        "probes": probes, "entered": bool(entered),
                                        "stalls": stall_count, "aim_source": corr["src"],
                                        "corr_mm": corr["d"].tolist(),
                                        "tip_before_hold_mm": tip_before.tolist(),
                                        "tip_after_hold_mm": tip_hold.tolist(),
                                        "penetration_mm": pen, "aborted": supervisor.aborted,
                                        "abort_reason": supervisor.abort_reason,
                                        "look_pre": public(look), "look_align": public(look2),
                                        "look_near": public(look3),
                                        "near_tip_true_mm": near_true.tolist(),
                                        "repair_near_s_mm": repair_near_s,
                                        "tip_fk_est_mm": tip_fk.tolist(),
                                        "plug_tilt_near_deg": tilt_near,
                                        "plug_tilt_deg": plug_tilt_deg(),
                                        "axis_err_deg": axis_err, **sc,
                                    }
                                    if not sc["success"]:
                                        trial["reason"] = supervisor.abort_reason or "success_definition"
                                    print("success", sc["success"], "tip", np.round(tip_hold, 3),
                                          "probes", probes, "entered", entered, flush=True)

    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out = {
        "label": "MEASUREMENT: perception-aimed seating repair after near-face diagnosis. Not a Phase 5 rescore.",
        "config": "robot/reports/data/sim_insert_moveit_n1_perception_repair_config.json",
        "oracle": False,
        "repair": cfg["repair"],
        "perception": cfg["perception"],
        "command": cfg["accept_command"],
        "task": task,
        "plan_success": bool(plan.get("success")),
        "plan_points": plan.get("n_points"),
        "approach_end_joint_deg": end_approach.tolist(),
        "approach_max_step_deg": max_step,
        "bias_pre_deg": bias_pre.tolist(),
        "bias_align_deg": bias_align.tolist(),
        "bias_near_deg": bias_near.tolist(),
        "trial": trial,
        "success": bool(trial.get("success")),
        "gpu_this_process_mib": next((int(r.split(",")[1]) for r in gpu.splitlines()
                                      if r and int(r.split(",")[0]) == os.getpid()), None),
        "note": "Repair uses camera estimates and the diagnostic depth bias feedforward. True plug_tip scores ADR 0005. Oracle seating stays a separate record.",
    }
    args.report.write_text(json.dumps(out, indent=1, default=_jsonable))
    print("wrote", args.report, "success", out["success"], flush=True)
    if args.gui:
        print("holding the Isaac Sim window open", flush=True)
        for _ in range(int(45 / DT)):
            if not app.is_running():
                break
            world.step(render=True)
    app.close()


if __name__ == "__main__":
    main()
