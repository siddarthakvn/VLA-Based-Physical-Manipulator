#!/usr/bin/env python3
"""Phase 5 step 4: near-face insertion, N1 search vs N2 soft compliance (simulation).

Starts from an oracle pre-insert (true jack pose) plus a written tip offset, so the
two methods see the same geometric misses. Perception is not in this comparison;
step 5 adds it. Joints move by the force drives, gravity on, with gravity bias.
True plug_tip scores the ADR 0005 success definition. Probe decisions use FK of the
measured joints (simulation readback; the real servos have no position feedback).

  ~/isaacsim-511-env/bin/python simulation/isaac/check_near_face.py <urdf>
  ~/isaacsim-511-env/bin/python simulation/isaac/check_near_face.py <urdf> --smoke

Writes robot/reports/data/near_face_check.json (or near_face_smoke.json).
A command-path watch uses --command, --plan, and --report. That path grounds
the text, executes a MoveIt coarse plan under the 3 deg bound and the safety
supervisor, then runs N1. It does not overwrite the Phase 5 reports.
A live spoken loop uses --live --gui --plan. Accepted speech uses that same
seating path. Rejected speech leaves the arm still.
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
sys.path.insert(0, str(ROOT))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step  # noqa: E402
from language.ground_command import ground  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/near_face_check.json"
SMOKE_REPORT = ROOT / "robot/reports/data/near_face_smoke.json"
DT = 1 / 120
PRE_S = -25.0
ALIGN_S = -6.0
NEAR_S = -1.0  # settled free hold; the align bias alone left this pose 0.185 mm low
PROBE_S = 1.5
SEAT_S = 15.0
SEAT_SPEED_MM_S = 1.0  # MEASUREMENT: 1 mm/s creep from the near hold seated the aligned plug
# Trial config, written before the scored runs (ASSUMPTION / DEFINITION).
# Pitch is at or under the jack clearance per side (0.114 mm). The spiral to
# SEARCH_RADIUS_MM is 856 points; the budget covers that spiral so an offset
# inside the radius is reachable. The aborted first runner never searched.
SEARCH_RADIUS_MM = 1.6
SEARCH_PITCH_MM = 0.10
PROBE_BUDGET = 856
ALIGN_SPEED_MM_S = 6.0
LATERAL_SPEED_MM_S = 8.0
PROBE_SPEED_MM_S = 4.0
RETRACT_SPEED_MM_S = 8.0
# Effort scale 0.25 cannot hold the align pose (MEASUREMENT, near_face_gain_hold.json).
# 0.5 is the softest effort scale in that check that still held within 0.25 mm
# after its own gravity bias. Written here before the scored offset set.
N2_GAIN_SCALE = 0.5
N2_EFFORT_SCALE = 0.5
N2_SPEED_MM_S = 0.25  # 0.5 mm/s still jammed near 2 mm depth on the aligned smoke
# A probe is a miss when the measured tip stays this far behind the commanded
# depth after the command has crossed the face (ASSUMPTION).
STALL_LAG_MM = 0.45
STALL_STEPS = 24
OFFSETS_MM = [  # (up, lateral) at the align pose; first is the aligned sanity case
    (0.0, 0.0),
    (0.8, 0.0),
    (-0.8, 0.0),
    (0.0, 0.8),
    (0.0, -0.8),
    (1.2, 0.6),
]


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
    ap.add_argument("--smoke", action="store_true",
                    help="aligned N1 and N2 only; does not choose a method")
    ap.add_argument("--measure-gains", action="store_true",
                    help="hold the align pose at several drive scales; no insertion")
    ap.add_argument("--diagnose", action="store_true",
                    help="aligned push log: tip, penetration, plug tilt; no method choice")
    ap.add_argument("--track", action="store_true",
                    help="check whether a -0.8 mm miss can be moved back to the axis")
    ap.add_argument("--only-offset", type=float, nargs=2, metavar=("UP", "LAT"),
                    help="run one N1 offset; not a scored comparison")
    ap.add_argument("--report", type=Path,
                    help="write this report instead of the default; refuse to overwrite")
    ap.add_argument("--gui", action="store_true",
                    help="open the Isaac Sim window; still scores ADR 0005")
    ap.add_argument("--command",
                    help="typed insert command; accepted tasks use the MoveIt plan then N1")
    ap.add_argument("--reject-command",
                    help="typed command that must leave the arm still before the accept")
    ap.add_argument("--plan", type=Path,
                    help="MoveIt coarse-approach plan JSON with waypoints_deg")
    ap.add_argument("--live", action="store_true",
                    help="live spoken loop; accepted inserts use the MoveIt plan then N1")
    args = ap.parse_args()
    if args.command and (args.report is None or args.plan is None or not args.only_offset):
        raise SystemExit("command path needs --command, --plan, --report, and --only-offset")
    if args.live and (args.plan is None or not args.only_offset or not args.gui):
        raise SystemExit("live path needs --live, --gui, --plan, and --only-offset")
    if args.live and args.command:
        raise SystemExit("use either --live or --command")
    if args.report is not None and args.report.exists():
        raise SystemExit(f"refusing to overwrite {args.report}")
    design = json.loads(DESIGN.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    clearance = design["clearance_mm"]["width"] / 2.0  # per side, mm

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf
    ik = ArmIk(args.urdf)
    urdf = Urdf(args.urdf)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Usd, UsdGeom, UsdPhysics

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_m = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
                      .ComputeLocalToWorldTransform(0)).T
    port_R, port_p = port_m[:3, :3], port_m[:3, 3]

    boxes = [p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture")) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

    drives = {}
    for n in ARM:
        drives[n] = UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(f"/World/rj45_arm/joints/{n}"), "angular")
    gain0 = {n: (drives[n].GetStiffnessAttr().Get(), drives[n].GetDampingAttr().Get(),
                 drives[n].GetMaxForceAttr().Get()) for n in ARM}

    def apply_gains(scale, effort_scale=None):
        effort_scale = scale if effort_scale is None else effort_scale
        for n, d in drives.items():
            k, c, f = gain0[n]
            d.GetStiffnessAttr().Set(k * scale)
            d.GetDampingAttr().Set(c * scale)
            d.GetMaxForceAttr().Set(f * effort_scale)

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

    def tip_true():
        t = wpose(tip_prim)
        return (np.linalg.inv(port_m) @ t)[:3, 3] * 1000.0

    def fk_tool(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        return urdf.fk(qd, "tool0")

    def tip_fk_world(q_deg):
        T = fk_tool(q_deg)
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

    def tip_fk(q_deg):
        pw = tip_fk_world(q_deg) / 1000.0
        return port_R.T @ (pw - port_p) * 1000.0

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

    def ik_tip(up_mm, lat_mm, s_mm, q0):
        tip = port_p + port_R @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = port_R[:, 2]
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=None if q0 is None else np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds):
        n = max(1, int(seconds / DT))
        tips = []
        for i in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=args.gui)
            if i >= n - int(0.3 / DT):
                tips.append(tip_true())
        return np.mean(tips, 0), arm_deg()

    def measure_bias(q_des):
        teleport(q_des)
        q_cmd = np.array(q_des, float)
        target = tip_fk(q_des)
        for _ in range(6):
            hold(q_cmd, 1.6)
            tip = tip_fk(arm_deg())
            if np.linalg.norm(tip - target) <= HOLD_TIP_TOL_MM:
                return q_cmd - np.asarray(q_des, float)
            q_cmd = bias_step(q_cmd, q_des, arm_deg())
        return q_cmd - np.asarray(q_des, float)

    motion = {"q_des": np.zeros(5), "bias": np.zeros(5), "q_cmd": np.zeros(5), "table": "full"}
    bias_tables = {"full": None, "soft": None}
    # Free-hold depths outside the jack. Past the face the last free bias is held
    # (ASSUMPTION: the sag trend continues only weakly over the 15 mm seat).
    BIAS_DEPTHS_MM = (-6.0, -4.0, -2.0, -1.0)

    def bias_at(s_mm, table):
        rows = bias_tables[table]
        if not rows:
            return np.zeros(5)
        if s_mm <= rows[0][0]:
            return rows[0][1]
        if s_mm >= rows[-1][0]:
            return rows[-1][1]
        for (s0, b0), (s1, b1) in zip(rows, rows[1:]):
            if s0 <= s_mm <= s1:
                a = 0.0 if s1 == s0 else (s_mm - s0) / (s1 - s0)
                return (1.0 - a) * b0 + a * b1
        return rows[-1][1]

    def goto(q_des, bias, speed_mm_s, settle_s=0.0, watch_stall=False, stop_pen_mm=None,
             stop_depth_mm=None):
        """Interpolate desired joints from the last command. Supervisor sees FK tip.

        Returns ok / stall / reject / abort. A stall is a blocked probe, not a
        trial abort. Penetration above the budget still aborts.
        """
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
        status = "ok"
        reason = None
        for i in range(1, n + 1):
            a = i / n
            q_d = (1.0 - a) * q_from + a * q_des
            # Static depth bias over-lifted the stream (tip +0.31 mm at the face).
            # Use the bias passed for this move; the free stream with the align
            # bias crossed the face within 0.01 mm.
            b = (1.0 - a) * bias_from + a * bias
            q_cmd = q_d + b
            tip_cmd = tip_fk_world(q_d)
            s = float(tip_fk(q_d)[2])
            # Step cap is on the command. Measured lag is a tracking check below:
            # contact can hold the tip while the command advances by < 1 mm.
            dec = supervisor.check(q_prev_cmd, q_cmd, tip_prev_cmd, tip_cmd, s, penetration_mm())
            if dec["action"] == "reject":
                q_cmd = 0.5 * (q_prev_cmd + q_cmd)
                q_d = 0.5 * (motion["q_des"] + q_d)
                tip_cmd = tip_fk_world(q_d)
                s = float(tip_fk(q_d)[2])
                dec = supervisor.check(q_prev_cmd, q_cmd, tip_prev_cmd, tip_cmd, s, penetration_mm())
            if not dec["ok"]:
                status = "abort" if dec["action"] == "abort" else "reject"
                reason = dec["reason"]
                print("goto", status, reason, "s", round(s, 3), flush=True)
                break
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=args.gui)
            q_prev_cmd = q_cmd
            motion["q_des"] = q_d
            motion["bias"] = b
            motion["q_cmd"] = q_cmd
            tip_prev_cmd = tip_cmd
            tip_meas = tip_meas_world()
            if tip_meas[2] < TABLE_Z_MM + 5.0:
                supervisor.abort("below_table_clearance")
                status, reason = "abort", supervisor.abort_reason
                break
            # Commanded pose and measured tip must stay together. A soft drive
            # that cannot hold the arm is a failed trial, not a free swing.
            track = float(np.linalg.norm(tip_meas - tip_cmd))
            if track > 8.0:
                supervisor.abort(f"tracking_{track:.1f}_mm")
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
            meas_s = float(tip_fk(arm_deg())[2])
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

    q_pre = ik_tip(0, 0, PRE_S, np.zeros(5))
    q_align = ik_tip(0, 0, ALIGN_S, q_pre)
    q_near = ik_tip(0, 0, NEAR_S, q_align)
    bias_pre = measure_bias(q_pre)
    bias_align = measure_bias(q_align)
    bias_near = measure_bias(q_near)
    print("bias align", np.round(bias_align, 3), "bias near", np.round(bias_near, 3),
          "clearance/side", round(clearance, 3), flush=True)

    def measure_table(q_seed):
        rows = []
        q_prev = q_seed
        for s in BIAS_DEPTHS_MM:
            q_s = ik_tip(0, 0, s, q_prev)
            if q_s is None:
                raise SystemExit(f"bias IK failed at s={s}")
            b = measure_bias(q_s)
            rows.append((s, b))
            print("bias table", motion["table"], "s", s, np.round(b, 3), flush=True)
            q_prev = q_s
        return rows

    if args.track:
        teleport(q_pre + bias_pre)
        motion["q_des"] = np.asarray(q_pre, float)
        motion["bias"] = np.asarray(bias_pre, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.3)
        q_off = ik_tip(-0.8, 0.0, ALIGN_S, q_align)
        print("track align", goto(q_off, bias_align, ALIGN_SPEED_MM_S, settle_s=0.2),
              "tip", np.round(tip_true(), 3), flush=True)
        q_miss = ik_tip(-0.8, 0.0, NEAR_S, q_off)
        print("track miss", goto(q_miss, bias_near, 2.0, settle_s=0.4),
              "tip", np.round(tip_true(), 3), "q", np.round(motion["q_des"], 3), flush=True)
        q_axis = ik_tip(0.0, 0.0, NEAR_S, motion["q_des"])
        print("track axis ik", None if q_axis is None else np.round(q_axis, 3), flush=True)
        moved = goto(q_axis, bias_near, 2.0, settle_s=0.4)
        print("track axis", moved, "tip", np.round(tip_true(), 3),
              "fk", np.round(tip_fk(arm_deg()), 3), flush=True)
        app.close()
        return

    if args.diagnose:
        teleport(q_pre + bias_pre)
        motion["q_des"] = np.asarray(q_pre, float)
        motion["bias"] = np.asarray(bias_pre, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.4)
        moved = goto(q_align, bias_align, ALIGN_SPEED_MM_S, settle_s=0.25)
        print("diag align", moved, "tip", np.round(tip_true(), 3), "pen", round(penetration_mm(), 4), flush=True)
        q_near = ik_tip(0, 0, -1.0, q_align)
        bias_near = measure_bias(q_near)
        print("diag bias near", np.round(bias_near, 3), flush=True)
        teleport(q_pre + bias_pre)
        motion["q_des"] = np.asarray(q_pre, float)
        motion["bias"] = np.asarray(bias_pre, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.3)
        moved = goto(q_align, bias_align, ALIGN_SPEED_MM_S, settle_s=0.25)
        moved = goto(q_near, bias_near, 2.0, settle_s=0.8)
        print("diag near", moved, "tip", np.round(tip_true(), 3), "pen", round(penetration_mm(), 4), flush=True)
        q_goal = ik_tip(0, 0, SEAT_S, motion["q_des"])
        pushed = goto(q_goal, bias_near, 1.0)
        print("diag goto seat", pushed, "tip", np.round(tip_true(), 3),
              "pen", round(penetration_mm(), 4), flush=True)
        path = ROOT / "robot/reports/data/near_face_diagnose.json"
        path.write_text(json.dumps({"label": "MEASUREMENT (simulation): goto seat from near hold",
                                    "status": pushed["status"], "reason": pushed["reason"],
                                    "tip_mm": tip_true().tolist(),
                                    "penetration_mm": penetration_mm()}, indent=1))
        app.close()
        return
        samples = []
        bias_align = bias_near
        # One slow aligned push; stop logging if the supervisor ends the move.
        q_from = motion["q_des"].copy()
        bias_from = motion["bias"].copy()
        tip0 = tip_fk_world(q_from)
        tip1 = tip_fk_world(q_goal)
        dist = float(np.linalg.norm(tip1 - tip0))
        n = max(2, int(np.ceil(dist / 1.0 / DT)))
        last_s = -99
        status = "ok"
        for i in range(1, n + 1):
            a = i / n
            q_d = (1.0 - a) * q_from + a * q_goal
            q_cmd = q_d + bias_align
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=args.gui)
            motion["q_des"], motion["bias"], motion["q_cmd"] = q_d, bias_align, q_cmd
            tip = tip_true()
            if tip[2] >= last_s + 0.4 or i == n:
                body = wpose(plug_parts[0])
                # Plug +Z vs port +Z, degrees.
                z_plug = body[:3, 2]
                tilt = float(np.degrees(np.arccos(np.clip(np.dot(z_plug, port_R[:, 2]), -1, 1))))
                pen = penetration_mm()
                row = {"s_cmd": float(tip_fk(q_d)[2]), "tip_mm": tip.tolist(),
                       "pen_mm": pen, "plug_tilt_deg": tilt}
                samples.append(row)
                print("diag", np.round(tip, 3), "pen", round(pen, 4), "tilt", round(tilt, 3), flush=True)
                last_s = tip[2]
            if penetration_mm() > 0.1:
                status = "penetration"
                break
        path = ROOT / "robot/reports/data/near_face_diagnose.json"
        path.write_text(json.dumps({"label": "MEASUREMENT (simulation): aligned push from s=-6",
                                    "status": status, "samples": samples}, indent=1))
        app.close()
        return

    if args.measure_gains:
        rows = []
        target = tip_fk(q_align)
        for scale, effort in ((1.0, 1.0), (0.75, 1.0), (0.5, 1.0), (0.35, 1.0),
                              (0.5, 0.5), (0.35, 0.35), (0.25, 1.0), (0.25, 0.25)):
            apply_gains(scale, effort)
            bias = measure_bias(q_align)
            teleport(q_align + bias)
            tip, q_meas = hold(q_align + bias, 1.6)
            err = tip - target
            row = {"stiffness_scale": scale, "effort_scale": effort,
                   "bias_deg": bias.tolist(),
                   "tip_err_mm": err.tolist(), "tip_err_norm_mm": float(np.linalg.norm(err)),
                   "q_err_deg": (q_meas - q_align).tolist(),
                   "held": bool(np.linalg.norm(err) <= HOLD_TIP_TOL_MM)}
            rows.append(row)
            print("gain hold", scale, effort, "held", row["held"],
                  "tip err", np.round(err, 3), "norm", round(row["tip_err_norm_mm"], 3),
                  "bias", np.round(bias, 3), flush=True)
        apply_gains(1.0)
        path = ROOT / "robot/reports/data/near_face_gain_hold.json"
        path.write_text(json.dumps({"label": "MEASUREMENT (simulation): align hold vs drive scale",
                                    "bias_align_deg": bias_align.tolist(), "rows": rows}, indent=1))
        app.close()
        return

    spiral_pts = spiral(SEARCH_PITCH_MM, SEARCH_RADIUS_MM)
    if len(spiral_pts) > PROBE_BUDGET:
        raise SystemExit(f"spiral {len(spiral_pts)} exceeds budget {PROBE_BUDGET}")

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
        """Joint-space stream. Each applied command stays inside 3 deg and the supervisor."""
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
                s = float(tip_fk(q_d)[2])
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

    offsets = OFFSETS_MM[:1] if args.smoke else OFFSETS_MM
    if args.only_offset:
        offsets = [tuple(args.only_offset)]
    results = []

    def fail(method, offset, reason):
        rec = {"method": method, "offset_mm": list(offset), "success": False,
               "reason": reason, "tip_mm": tip_true().tolist(), "aborted": supervisor.aborted,
               "abort_reason": supervisor.abort_reason}
        print(method, offset, "success", False, "reason", reason, flush=True)
        return rec

    def run_trial(method, offset, arrive=False):
        supervisor.aborted = False
        supervisor.abort_reason = None
        apply_gains(1.0)
        motion["table"] = "full"
        up0, lat0 = offset
        if arrive:
            moved = goto(q_pre, bias_pre, ALIGN_SPEED_MM_S, settle_s=0.25)
            if moved["status"] != "ok":
                return fail(method, offset, moved["reason"] or "arrive_pre_failed")
        else:
            teleport(q_pre + bias_pre)
            motion["q_des"] = np.asarray(q_pre, float)
            motion["bias"] = np.asarray(bias_pre, float)
            motion["q_cmd"] = motion["q_des"] + motion["bias"]
            hold(motion["q_cmd"], 0.6)
        q_off = ik_tip(up0, lat0, ALIGN_S, q_align)
        if q_off is None:
            return fail(method, offset, "align_ik_failed")
        moved = goto(q_off, bias_align, ALIGN_SPEED_MM_S, settle_s=0.25)
        if moved["status"] != "ok":
            return fail(method, offset, moved["reason"] or "align_move_failed")
        q_near_off = ik_tip(up0, lat0, NEAR_S, q_off)
        if q_near_off is None:
            return fail(method, offset, "near_ik_failed")
        moved = goto(q_near_off, bias_near, 2.0, settle_s=0.6)
        if moved["status"] != "ok":
            return fail(method, offset, moved["reason"] or "near_move_failed")
        print(method, offset, "near tip", np.round(tip_true(), 3), flush=True)

        def trim(up, lat, bias):
            # Simulation readback only. Real servos have no joint position feedback.
            for _ in range(4):
                tip = tip_fk(arm_deg())
                if abs(tip[0] - up) <= 0.04 and abs(tip[1] - lat) <= 0.04:
                    return True
                q_fix = ik_tip(up + (up - tip[0]), lat + (lat - tip[1]), NEAR_S, motion["q_des"])
                if q_fix is None:
                    return False
                moved_fix = goto(q_fix, bias, 2.0, settle_s=0.25)
                if moved_fix["status"] != "ok":
                    return False
            tip = tip_fk(arm_deg())
            return abs(tip[0] - up) <= 0.06 and abs(tip[1] - lat) <= 0.06

        probes = 0
        entered = False
        stall_count = 0
        enter_up, enter_lat = up0, lat0
        if method == "N1":
            for du, dv in spiral_pts:
                if probes >= PROBE_BUDGET:
                    break
                probes += 1
                if probes == 1 or probes % 10 == 0:
                    print(method, offset, "probe", probes, "try", round(up0 + du, 3),
                          round(lat0 + dv, 3), "tip", np.round(tip_true(), 3), flush=True)
                q_try = ik_tip(up0 + du, lat0 + dv, NEAR_S, motion["q_des"])
                if q_try is None:
                    continue
                lat = goto(q_try, bias_near, LATERAL_SPEED_MM_S)
                if lat["status"] != "ok":
                    return fail(method, offset, lat["reason"] or "lateral_move_failed")
                trimmed = trim(up0 + du, lat0 + dv, bias_near)
                if probes <= 3:
                    print(method, offset, "probe", probes, "trim", trimmed,
                          "tip", np.round(tip_true(), 3), flush=True)
                if not trimmed:
                    stall_count += 1
                # Follow the seat path and stop once the tip is inside. A separate
                # IK to 1.5 mm left the tip on the wall; the continuous seat path does not.
                q_push = ik_tip(up0 + du, lat0 + dv, SEAT_S, motion["q_des"])
                if q_push is None:
                    continue
                push = goto(q_push, bias_near, SEAT_SPEED_MM_S, watch_stall=True, stop_pen_mm=0.08,
                            stop_depth_mm=0.6)
                if probes <= 3:
                    print(method, offset, "probe", probes, "push", push,
                          "tip", np.round(tip_true(), 3), "fk", np.round(tip_fk(arm_deg()), 3),
                          flush=True)
                if push["status"] == "abort":
                    return fail(method, offset, push["reason"])
                tip = tip_fk(arm_deg())
                if push["status"] == "ok" and tip[2] > 0.6:
                    entered = True
                    enter_up, enter_lat = up0 + du, lat0 + dv
                    break
                if push["status"] == "stall":
                    stall_count += 1
                # Retract to -1 mm left the tip on the plate (depth about -0.83 mm).
                # Clear to the align stand-off before the next lateral probe.
                q_back = ik_tip(up0 + du, lat0 + dv, ALIGN_S, motion["q_des"])
                if q_back is None:
                    return fail(method, offset, "retract_ik_failed")
                back = goto(q_back, bias_align, RETRACT_SPEED_MM_S)
                if probes <= 3:
                    print(method, offset, "probe", probes, "retract", back,
                          "tip", np.round(tip_true(), 3), flush=True)
                if back["status"] != "ok":
                    return fail(method, offset, back["reason"] or "retract_failed")
                if probes % 25 == 0:
                    print(method, offset, "probe", probes, "tip", np.round(tip_fk(arm_deg()), 3),
                          "stalls", stall_count, flush=True)
        else:
            apply_gains(N2_GAIN_SCALE, N2_EFFORT_SCALE)
            bias_soft = measure_bias(q_near_off)
            teleport(q_near_off + bias_soft)
            motion["q_des"] = np.asarray(q_near_off, float)
            motion["bias"] = np.asarray(bias_soft, float)
            motion["q_cmd"] = motion["q_des"] + motion["bias"]
            hold(motion["q_cmd"], 0.6)
            print("N2", offset, "bias_soft", np.round(bias_soft, 3),
                  "tip", np.round(tip_true(), 3), flush=True)
            probes = 1
            q_push = ik_tip(up0, lat0, SEAT_S, q_near_off)
            if q_push is None:
                apply_gains(1.0)
                return fail(method, offset, "n2_seat_ik_failed")
            push = goto(q_push, bias_soft, N2_SPEED_MM_S, watch_stall=True)
            print("N2", offset, "push", push, "tip", np.round(tip_true(), 3), flush=True)
            if push["status"] != "ok" and push["status"] != "stall":
                apply_gains(1.0)
                return fail(method, offset, push["reason"] or "n2_push_failed")
            tip = tip_fk(arm_deg())
            entered = push["status"] == "ok" and tip[2] > 0.6
            # Stay soft through the seat. Full gains return for the 1 s hold.
            if not entered:
                apply_gains(1.0)

        if entered and not supervisor.aborted and method == "N1":
            apply_gains(1.0)
            tip_now = tip_fk(arm_deg())
            # Keep the probe command that entered. Chasing the contact-shifted
            # measured tip holds the plug against the wall.
            q_seat = ik_tip(enter_up, enter_lat, SEAT_S, motion["q_des"])
            # Continue the same seat target the probe was already following.
            print(method, offset, "seat ik", q_seat is not None, "from", np.round(tip_now, 3),
                  "cmd", round(enter_up, 3), round(enter_lat, 3), flush=True)
            if q_seat is not None:
                # Full Phase 3 gains for the seat and the 1 s hold, both methods.
                # Do not teleport here: the plug may already be in the jack.
                seat_bias = bias_soft if method == "N2" else bias_near
                seat_speed = N2_SPEED_MM_S if method == "N2" else SEAT_SPEED_MM_S
                seat = goto(q_seat, seat_bias, seat_speed, settle_s=0.25)
                print(method, offset, "seat", seat, "tip", np.round(tip_true(), 3), flush=True)
                apply_gains(1.0)
                if seat["status"] != "ok":
                    return fail(method, offset, seat["reason"] or "seat_failed")

        tip_before_hold = tip_true()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true()
        pen = penetration_mm()
        sc = score(tip_before_hold, tip_hold, pen, supervisor.aborted)
        rec = {"method": method, "offset_mm": list(offset), "probes": probes, "entered": bool(entered),
               "stalls": stall_count, "tip_before_hold_mm": tip_before_hold.tolist(),
               "tip_after_hold_mm": tip_hold.tolist(), "penetration_mm": pen,
               "aborted": supervisor.aborted, "abort_reason": supervisor.abort_reason, **sc}
        print(method, offset, "success", sc["success"], "tip", np.round(tip_hold, 3),
              "probes", probes, "entered", entered, flush=True)
        return rec

    if args.command:
        plan = json.loads(args.plan.read_text())
        if not plan.get("success") or not plan.get("waypoints_deg"):
            raise SystemExit("MoveIt plan is missing or unsuccessful")
        print("Isaac Sim window is open. Watch the command path.", flush=True)
        motion["q_des"] = arm_deg()
        motion["bias"] = np.zeros(5)
        motion["q_cmd"] = motion["q_des"].copy()
        home = np.zeros(5)
        print("returning home", flush=True)
        homed = stream_to(home, np.zeros(5))
        if homed["status"] != "ok":
            raise SystemExit(f"home stream failed: {homed}")
        hold(motion["q_cmd"], 1.0)
        reject_row = None
        if args.reject_command:
            start = arm_deg()
            task_r = ground(args.reject_command)
            print("reject command", repr(args.reject_command), "valid", task_r.get("valid"),
                  task_r.get("reason"), flush=True)
            if task_r.get("valid"):
                raise SystemExit("reject command was accepted")
            print("rejected: arm stays still", flush=True)
            hold(motion["q_cmd"], 2.5)
            end = arm_deg()
            reject_row = {
                "text": args.reject_command,
                "task": task_r,
                "start_joint_deg": start.tolist(),
                "end_joint_deg": end.tolist(),
                "max_joint_delta_deg": float(np.max(np.abs(end - start))),
                "moved": bool(np.max(np.abs(end - start)) > 1.0),
            }
        start = arm_deg()
        task = ground(args.command)
        print("accept command", repr(args.command), "valid", task.get("valid"),
              task.get("reason") or (task.get("cable_id"), task.get("port_id")), flush=True)
        if not task.get("valid"):
            raise SystemExit("accept command was rejected")
        print("accepted: MoveIt coarse approach, then N1 seating", flush=True)
        approach_steps = []
        waypoints = resample(plan["waypoints_deg"])
        approached = stream_to(waypoints[0], np.zeros(5))
        if approached["status"] != "ok":
            raise SystemExit(f"plan start stream failed: {approached}")
        max_step = approached["max_step_deg"]
        for waypoint in waypoints[1:]:
            moved = stream_to(waypoint, np.zeros(5))
            approach_steps.append(moved)
            max_step = max(max_step, moved["max_step_deg"])
            if moved["status"] != "ok":
                raise SystemExit(f"approach stream failed: {moved}")
        end_approach = arm_deg()
        print("approach end", np.round(end_approach, 3), "max_step", round(max_step, 3), flush=True)
        trial = run_trial("N1", tuple(args.only_offset), arrive=True)
        out = {
            "label": "MEASUREMENT: accepted insert through MoveIt coarse approach, then oracle N1 seating. Not a Phase 5 rescore.",
            "config": "robot/reports/data/sim_insert_moveit_n1_config.json",
            "oracle": True,
            "reject": reject_row,
            "command": args.command,
            "task": task,
            "plan_success": bool(plan.get("success")),
            "plan_points": plan.get("n_points"),
            "approach_end_joint_deg": end_approach.tolist(),
            "approach_max_step_deg": max_step,
            "trial": trial,
            "success": bool(trial.get("success")),
            "note": "Seating uses true plug_tip. Language output contains no joint command.",
        }
        args.report.write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
        print("success", out["success"], "tip", trial.get("tip_after_hold_mm"), flush=True)
        if args.gui:
            print("holding the Isaac Sim window open", flush=True)
            for _ in range(int(45 / DT)):
                if not app.is_running():
                    break
                world.step(render=True)
        app.close()
        return

    if args.live:
        import select
        import live_sim_speech as live

        cfg = json.loads((ROOT / "robot/reports/data/live_sim_insert_config.json").read_text())
        plan = json.loads(args.plan.read_text())
        if not plan.get("success") or not plan.get("waypoints_deg"):
            raise SystemExit("MoveIt plan is missing or unsuccessful")
        out_dir = ROOT / "simulation/isaac/output/live_speech_insert"
        out_dir.mkdir(parents=True, exist_ok=True)
        session_log = out_dir / "session.jsonl"
        live.OUT_DIR = out_dir
        home = np.zeros(5)
        waypoints = resample(plan["waypoints_deg"])

        def retract_home():
            motion["q_des"] = arm_deg()
            if float(np.max(np.abs(motion["q_des"]))) <= 1.0 and float(tip_true()[2]) < -20.0:
                motion["bias"] = np.zeros(5)
                motion["q_cmd"] = motion["q_des"].copy()
                return {"status": "ok", "reason": None}
            print("returning home", flush=True)
            back = goto(q_pre, bias_pre, ALIGN_SPEED_MM_S, settle_s=0.2)
            if back["status"] != "ok":
                return back
            motion["bias"] = np.asarray(bias_pre, float)
            return stream_to(home, np.zeros(5))

        def follow_plan():
            approached = stream_to(waypoints[0], np.zeros(5))
            if approached["status"] != "ok":
                return approached
            max_step = approached["max_step_deg"]
            for waypoint in waypoints[1:]:
                moved = stream_to(waypoint, np.zeros(5))
                max_step = max(max_step, moved["max_step_deg"])
                if moved["status"] != "ok":
                    moved["max_step_deg"] = max_step
                    return moved
            return {"status": "ok", "reason": None, "max_step_deg": max_step}

        def wait_line(proc):
            assert proc.stdout is not None
            while app.is_running():
                ready, _, _ = select.select([proc.stdout], [], [], 0.0)
                if ready:
                    line = proc.stdout.readline()
                    if line == "":
                        raise SystemExit("Whisper worker stopped. See simulation/isaac/output/live_speech_insert/whisper_worker.err")
                    return line.strip()
                world.step(render=True)
            return ""

        print("Loading OpenAI Whisper. This is text only.", flush=True)
        worker = live.start_whisper()
        ready = wait_line(worker)
        if ready != "READY":
            raise SystemExit(f"Whisper worker did not start: {ready!r}")

        motion["q_des"] = arm_deg()
        motion["bias"] = np.zeros(5)
        motion["q_cmd"] = motion["q_des"].copy()
        homed = stream_to(home, np.zeros(5))
        if homed["status"] != "ok":
            raise SystemExit(f"home stream failed: {homed}")
        hold(motion["q_cmd"], 0.5)

        mic = live.MicListener(out_dir)
        mic.start()
        while app.is_running() and not mic.ready.is_set():
            if mic.error:
                raise SystemExit(mic.error)
            world.step(render=True)
        if mic.error:
            raise SystemExit(mic.error)

        print("Working examples:", flush=True)
        for line in cfg["working_examples"]:
            print(" ", line, flush=True)
        print("Accepted insert: MoveIt coarse plan, then N1 seating.", flush=True)
        print("Same command may be spoken more than once. Close the window to stop.", flush=True)

        rows = []
        try:
            while app.is_running():
                wav_path = mic.take()
                if wav_path is None:
                    world.step(render=True)
                    continue
                print("transcribing", wav_path.name, flush=True)
                if worker.stdin is None:
                    raise SystemExit("Whisper worker stdin closed")
                worker.stdin.write(str(wav_path) + "\n")
                worker.stdin.flush()
                text = wait_line(worker)
                if not app.is_running():
                    break
                task = ground(text)
                start = arm_deg()
                print("transcript", repr(text), flush=True)
                print(
                    "checker",
                    "accept" if task.get("valid") else "reject",
                    task.get("reason") or (task.get("cable_id"), task.get("port_id")),
                    flush=True,
                )
                trial = None
                approach = None
                if task.get("valid"):
                    print("accepted: MoveIt coarse approach, then N1 seating", flush=True)
                    home_move = retract_home()
                    if home_move["status"] != "ok":
                        trial = {"success": False, "reason": home_move.get("reason") or "home_failed"}
                    else:
                        hold(motion["q_cmd"], 0.4)
                        approach = follow_plan()
                        if approach["status"] != "ok":
                            trial = {"success": False, "reason": approach.get("reason") or "approach_failed"}
                        else:
                            print("approach end", np.round(arm_deg(), 3),
                                  "max_step", round(approach["max_step_deg"], 3), flush=True)
                            trial = run_trial("N1", tuple(args.only_offset), arrive=True)
                            print("seating", trial.get("success"), "tip", trial.get("tip_after_hold_mm"), flush=True)
                else:
                    print("rejected: arm stays still", flush=True)
                    hold(motion["q_cmd"], 2.5)
                while mic.take() is not None:
                    print("ignored speech captured while the arm was busy", flush=True)
                end = arm_deg()
                row = {
                    "wav": str(wav_path.relative_to(ROOT)),
                    "transcript": text,
                    "task": task,
                    "start_joint_deg": start.tolist(),
                    "end_joint_deg": end.tolist(),
                    "approach": approach,
                    "trial": trial,
                    "seated": bool(trial and trial.get("success")),
                }
                rows.append(row)
                with session_log.open("a") as fh:
                    fh.write(json.dumps(row, default=lambda o: o.item() if hasattr(o, "item") else str(o)) + "\n")
                print("Mic is on. Speak again.", flush=True)
        finally:
            mic.close()
            if worker.stdin:
                try:
                    worker.stdin.write("QUIT\n")
                    worker.stdin.flush()
                except BrokenPipeError:
                    pass
            worker.terminate()
            err_log = getattr(worker, "err_log", None)
            if err_log:
                err_log.close()
            summary = {
                "label": "MEASUREMENT: live spoken insert session on the MoveIt and N1 path. Not a Phase 8 rescore.",
                "config": "robot/reports/data/live_sim_insert_config.json",
                "n": len(rows),
                "accepted": sum(int(bool(r["task"].get("valid"))) for r in rows),
                "seated": sum(int(r["seated"]) for r in rows),
                "rows": rows,
            }
            (out_dir / "session_summary.json").write_text(json.dumps(summary, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
            print("session utterances", summary["n"], "accepted", summary["accepted"], "seated", summary["seated"], flush=True)
            app.close()
        return

    methods = ("N1",) if args.only_offset else ("N1", "N2")
    for method in methods:
        for off in offsets:
            results.append(run_trial(method, off))

    def rate(method):
        rows = [r for r in results if r["method"] == method]
        n = len(rows)
        wins = sum(int(r["success"]) for r in rows)
        return {"n": n, "successes": wins, "success_fraction": (wins / n) if n else None}

    out = {
        "label": "MEASUREMENT (simulation): near-face N1 vs N2 on written offsets, oracle jack pose",
        "smoke": bool(args.smoke),
        "config": {"search_radius_mm": SEARCH_RADIUS_MM, "search_pitch_mm": SEARCH_PITCH_MM,
                   "probe_budget": PROBE_BUDGET, "spiral_points": len(spiral_pts),
                   "n2_gain_scale": N2_GAIN_SCALE, "n2_effort_scale": N2_EFFORT_SCALE,
                   "near_s_mm": NEAR_S, "seat_speed_mm_s": SEAT_SPEED_MM_S,
                   "stall_lag_mm": STALL_LAG_MM,
                   "offsets_mm": offsets, "clearance_per_side_mm": clearance,
                   "success": "ADR 0005: depth>=14 mm, |up|,|lat|<=0.5 mm, held 1 s, penetration<=0.1 mm"},
        "bias_align_deg": bias_align.tolist(),
        "bias_near_deg": bias_near.tolist(),
        "trials": results,
        "rates": {"N1": rate("N1"), "N2": rate("N2")},
    }
    if not args.smoke and not args.only_offset:
        # Choice rule, fixed before looking: higher success count; tie -> N1
        # (does not depend on a chamfer the model lacks).
        n1, n2 = out["rates"]["N1"]["successes"], out["rates"]["N2"]["successes"]
        out["choice"] = "N1" if n1 >= n2 else "N2"
    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out["gpu_this_process_mib"] = next((int(r.split(",")[1]) for r in gpu.splitlines()
                                        if r and int(r.split(",")[0]) == os.getpid()), None)
    report = args.report if args.report is not None else (SMOKE_REPORT if (args.smoke or args.only_offset) else REPORT)
    report.write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print("rates", out["rates"], "choice", out.get("choice"), flush=True)
    apply_gains(1.0)
    if args.gui:
        print("holding the Isaac Sim window open", flush=True)
        for _ in range(int(45 / DT)):
            if not app.is_running():
                break
            world.step(render=True)
    app.close()


if __name__ == "__main__":
    main()
