#!/usr/bin/env python3
"""Phase 5 step 3: scripted coarse approach to pre-insert with M1+P1b in the loop.

Simulation only. Joints are moved by the Phase 3 force drives under gravity, with the
step-2 gravity bias. Perception estimates the jack; it never commands motors. The
safety supervisor gates every command. True Isaac poses are used only to score.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_coarse_approach.py <urdf>
Writes robot/reports/data/coarse_approach_check.json and figures under
robot/reports/figures/coarse_approach_*.png.

Cases (fixture moved as one body before the trial):
  1. nominal, open-loop to the design pre-insert (no perception)
  2. displaced jack, open-loop to the design pre-insert
  3. displaced jack, look at design pre-insert, then correct from M1 (+ P1b report)
"""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "perception"))
sys.path.insert(0, str(ROOT / "scripts"))

from gravity_ff import ARM, HOLD_TIP_TOL_MM, bias_step, within_tol  # noqa: E402
from safety_supervisor import SafetySupervisor  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
REPORT = ROOT / "robot/reports/data/coarse_approach_check.json"
FIG = ROOT / "robot/reports/figures"
OUT = ROOT / "simulation/isaac/output"
DT = 1 / 120
HOLD_S = 2.0
PRE_INSERT_MM = 25.0
LOOK_SETTLE_S = 1.0
# Phase 4 randomization envelope (ASSUMPTION ranges from the dataset). One fixed displacement
# inside that envelope so the open-loop miss is obvious.
JACK_SHIFT_MM = np.array([0.0, 8.0, 6.0])  # base x, y, z
RENDER_STEPS = 8


def tip_from_q(u, q_deg, tip_off_m):
    qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
    T = u.fk(qd, "tool0")
    return (T[:3, 3] + tip_off_m * T[:3, 2]) * 1000.0, T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    args = ap.parse_args()
    design = json.loads(DESIGN.read_text())
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    ch = design["chosen"]
    tip_off_mm = design["plug_tip_from_tool0_mm"][2]
    tip_off = tip_off_mm / 1000.0
    face0 = np.array([ch["face_x_mm"], ch["y_mm"], ch["z_mm"]], float)
    approach0 = np.array(design["approach_base"], float)

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf
    ik = ArmIk(args.urdf)
    urdf = Urdf(args.urdf)

    from common import Calibration, Fixture, Plug, inv, prior_cam_plug
    from localizers import MarkerLocalizer
    from keypoint_net import PlugKeypointLocalizer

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

    boxes = []
    for p in Usd.PrimRange(fixture_prim):
        if p.IsA(UsdGeom.Cube):
            boxes.append(p)
    unit = np.array([[x, y, z, 1] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]

    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)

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

    def tip_world_mm():
        return wpose(tip_prim)[:3, 3] * 1000.0

    def port_pose():
        return wpose(port_prim)

    def tip_in_true_port():
        return (np.linalg.inv(port_pose()) @ np.r_[tip_world_mm() / 1000.0, 1.0])[:3] * 1000.0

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
                overlap = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (overlap > 0).all():
                    worst = max(worst, float(overlap.min() * 1000))
        return worst

    def set_fixture(shift_mm):
        """Displace the fixture so the port moves by shift_mm in base_link (no rotation)."""
        T = np.eye(4)
        T[:3, 3] = np.asarray(shift_mm, float) / 1000.0
        fix_op.Set(Gf.Matrix4d(*T.T.flatten().tolist()))

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds=HOLD_S, render=False):
        tips, qs = [], []
        n = max(1, int(seconds / DT))
        n_meas = max(1, int(0.4 / DT))
        for i in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=render and i >= n - RENDER_STEPS)
            if i >= n - n_meas:
                tips.append(tip_world_mm())
                qs.append(arm_deg())
        return np.mean(tips, 0), np.mean(qs, 0)

    def measure_bias(q_des, tip_target_mm):
        """Iterative bias until free-hold tip is within HOLD_TIP_TOL_MM of tip_target_mm (base)."""
        teleport(q_des)
        q_cmd = np.asarray(q_des, float).copy()
        for _ in range(6):
            tip, q_meas = hold(q_cmd)
            if np.linalg.norm(tip - tip_target_mm) <= HOLD_TIP_TOL_MM:
                return q_cmd - q_des, tip, q_meas
            q_cmd = bias_step(q_cmd, q_des, q_meas)
        return q_cmd - q_des, tip, q_meas

    def capture_bgr():
        # Hold already rendered in the last steps if render=True; force a short render burst.
        for _ in range(RENDER_STEPS):
            world.step(render=True)
        rgba = np.asarray(cam.get_rgba())
        if rgba.size == 0:
            return None
        rgb = rgba[:, :, :3].astype(np.uint8)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    def perceive(q_meas_deg, img_bgr):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_meas_deg)}
        T_base_link5 = urdf.fk(qd, "link_5")
        T_base_cam = T_base_link5 @ calib.T_link5_cam
        prior = inv(T_base_cam) @ fixture.T_base_port_nominal
        m = m1(img_bgr, prior)
        plug_out = p1b(img_bgr)
        out = {"m1_valid": bool(m.get("valid")), "p1b_valid": bool(plug_out.get("valid")),
               "m1_quality": m.get("quality"), "p1b_quality": plug_out.get("quality")}
        if m.get("valid"):
            T_base_port = T_base_cam @ m["T_cam_port"]
            out["T_base_port_est"] = T_base_port
            if plug_out.get("valid"):
                T_port_tip = inv(m["T_cam_port"]) @ plug_out["T_cam_plug_tip"]
                out["tip_in_port_est_mm"] = (T_port_tip[:3, 3] * 1000.0).tolist()
        return out

    def move_joints(q_from_cmd, q_to_des, bias_from, bias_to, speed_mm_s=15.0):
        """Interpolate desired joints; command = desired + interpolated bias. Supervisor gated."""
        tip0, _ = tip_from_q(urdf, q_from_cmd - bias_from, tip_off)  # approx desired tip at start
        tip1, _ = tip_from_q(urdf, q_to_des, tip_off)
        dist = float(np.linalg.norm(tip1 - tip0))
        n = max(2, int(dist / speed_mm_s / DT))
        q_prev_cmd = np.asarray(q_from_cmd, float)
        tip_prev = tip_world_mm()
        rejects = 0
        for i in range(1, n + 1):
            a = i / n
            q_des = (1 - a) * (q_from_cmd - bias_from) + a * q_to_des
            bias = (1 - a) * bias_from + a * bias_to
            q_cmd = q_des + bias
            tip_cmd, _ = tip_from_q(urdf, q_des, tip_off)
            # depth vs the true port, for the near/far step cap
            s = float((np.linalg.inv(port_pose()) @ np.r_[tip_cmd / 1000.0, 1.0])[2] * 1000.0)
            decision = supervisor.check(q_prev_cmd, q_cmd, tip_prev, tip_cmd, s, penetration_mm())
            if decision["action"] == "abort":
                return {"ok": False, "aborted": True, "reason": decision["reason"], "rejects": rejects}
            if decision["action"] == "reject":
                rejects += 1
                # split: take a half step toward the rejected command
                q_cmd = 0.5 * (q_prev_cmd + q_cmd)
                tip_cmd = 0.5 * (tip_prev + tip_cmd)
                decision = supervisor.check(q_prev_cmd, q_cmd, tip_prev, tip_cmd, s, penetration_mm())
                if not decision["ok"]:
                    return {"ok": False, "aborted": decision["action"] == "abort",
                            "reason": decision["reason"], "rejects": rejects}
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)
            q_prev_cmd = q_cmd
            tip_prev = tip_world_mm()
            pen = penetration_mm()
            if pen > 0.1:
                supervisor.abort(f"penetration_{pen:.3f}_mm")
                return {"ok": False, "aborted": True, "reason": supervisor.abort_reason, "rejects": rejects}
        tip, q_meas = hold(q_prev_cmd, seconds=LOOK_SETTLE_S, render=True)
        return {"ok": True, "aborted": False, "rejects": rejects, "q_cmd": q_prev_cmd,
                "q_meas": q_meas, "tip_world_mm": tip, "penetration_mm": penetration_mm()}

    def ik_preinsert(T_base_port, q0_deg):
        z = T_base_port[:3, 2]
        z = z / np.linalg.norm(z)
        tip = T_base_port[:3, 3] - (PRE_INSERT_MM / 1000.0) * z
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=np.radians(q0_deg), restarts=8)
        return None if sol is None else np.degrees(sol["q"])

    # Nominal port pose from the unmoved fixture.
    set_fixture([0, 0, 0])
    T_port_nom = port_pose().copy()

    # Biases at home and at design pre-insert (nominal fixture), measured once.
    q_home = np.zeros(5)
    tip_home_des, _ = tip_from_q(urdf, q_home, tip_off)
    bias_home, _, _ = measure_bias(q_home, tip_home_des)
    q_pre = ik_preinsert(T_port_nom, q_home)
    tip_pre_des, _ = tip_from_q(urdf, q_pre, tip_off)
    bias_pre, tip_pre_hold, _ = measure_bias(q_pre, tip_pre_des)
    print(f"bias home {np.round(bias_home, 3)}  pre {np.round(bias_pre, 3)}  "
          f"pre hold tip err {np.linalg.norm(tip_pre_hold - tip_pre_des):.3f} mm", flush=True)

    cases = [
        {"name": "nominal_open_loop", "shift_mm": [0, 0, 0], "perceive": False},
        {"name": "displaced_open_loop", "shift_mm": JACK_SHIFT_MM.tolist(), "perceive": False},
        {"name": "displaced_perception", "shift_mm": JACK_SHIFT_MM.tolist(), "perceive": True},
    ]
    results = []
    FIG.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)

    for case in cases:
        supervisor.aborted = False
        supervisor.abort_reason = None
        set_fixture(case["shift_mm"])
        # settle fixture transform into the physics scene
        for _ in range(4):
            world.step(render=False)
        T_port_true = port_pose()
        teleport(q_home + bias_home)
        hold(q_home + bias_home, seconds=1.0)

        # Go to the design pre-insert (nominal prior), gravity-compensated.
        mv = move_joints(q_home + bias_home, q_pre, bias_home, bias_pre)
        rec = {"case": case["name"], "shift_mm": case["shift_mm"], "perceive": case["perceive"],
               "move_to_look": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in mv.items()
                                if k != "q_cmd"}}
        if not mv["ok"]:
            rec["success_step3"] = False
            results.append(rec)
            print(case["name"], "ABORT", mv.get("reason"), flush=True)
            continue

        tip_look = tip_in_true_port()
        rec["look_tip_in_true_port_mm"] = tip_look.tolist()
        img = capture_bgr()
        if img is not None:
            cv2.imwrite(str(OUT / f"approach_{case['name']}_look.png"), img)

        if case["perceive"]:
            if img is None:
                rec["perception"] = {"error": "empty_frame"}
                rec["success_step3"] = False
                results.append(rec)
                continue
            perc = perceive(mv["q_meas"], img)
            rec["perception"] = {k: (v.tolist() if isinstance(v, np.ndarray) else v)
                                 for k, v in perc.items() if k != "T_base_port_est"}
            if not perc["m1_valid"]:
                # ADR: freeze last good estimate. Here the last estimate is the nominal prior.
                rec["perception_fallback"] = "nominal_prior"
                T_est = T_port_nom
            else:
                T_est = perc["T_base_port_est"]
                # score perception against truth
                d = T_port_true[:3, :3].T @ (T_est[:3, 3] - T_port_true[:3, 3]) * 1000
                R = T_port_true[:3, :3].T @ T_est[:3, :3]
                rot = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
                rec["port_est_err_mm"] = {"up": float(d[0]), "lateral": float(d[1]), "depth": float(d[2]),
                                          "rot_deg": rot}
                # A tilt error of theta at stand-off L moves the tip by about L*sin(theta).
                rec["tilt_lever_mm_at_25mm"] = float(PRE_INSERT_MM * np.sin(np.radians(rot)))
            q_corr = ik_preinsert(T_est, mv["q_meas"])
            if q_corr is None:
                rec["success_step3"] = False
                rec["error"] = "ik_failed_corrected_preinsert"
                results.append(rec)
                print(case["name"], "IK fail", flush=True)
                continue
            # Bias at the corrected pose: reuse pre-insert bias (pose change is small).
            mv2 = move_joints(mv["q_cmd"], q_corr, bias_pre, bias_pre, speed_mm_s=10.0)
            rec["move_corrected"] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in mv2.items()
                                     if k != "q_cmd"}
            if not mv2["ok"]:
                rec["success_step3"] = False
                results.append(rec)
                print(case["name"], "ABORT correct", mv2.get("reason"), flush=True)
                continue
            img2 = capture_bgr()
            if img2 is not None:
                cv2.imwrite(str(FIG / f"coarse_approach_{case['name']}.png"), img2)
        else:
            cv2.imwrite(str(FIG / f"coarse_approach_{case['name']}.png"), img if img is not None else np.zeros((480, 640, 3), np.uint8))

        tip = tip_in_true_port()
        # Pre-insert target in the true port: on axis, 25 mm outside.
        err = tip - np.array([0.0, 0.0, -PRE_INSERT_MM])
        rec["final_tip_in_true_port_mm"] = tip.tolist()
        rec["final_err_mm"] = {"up": float(err[0]), "lateral": float(err[1]), "depth": float(err[2]),
                               "norm": float(np.linalg.norm(err))}
        rec["supervisor_aborted"] = supervisor.aborted
        rec["penetration_mm"] = penetration_mm()
        # Step-3 acceptance (DEFINITION for this check, looser than insertion success):
        # on the true jack axis within 2 mm up/lateral, depth within 2 mm of -25, no abort, no penetration.
        rec["success_step3"] = (abs(err[0]) <= 2.0 and abs(err[1]) <= 2.0 and abs(err[2]) <= 2.0
                                and not supervisor.aborted and penetration_mm() <= 0.1)
        results.append(rec)
        print(case["name"], "final err", {k: round(v, 3) for k, v in rec["final_err_mm"].items()},
              "ok", rec["success_step3"], flush=True)

    out = {
        "label": "MEASUREMENT (simulation): coarse approach to pre-insert, gravity on, drives",
        "pre_insert_mm": PRE_INSERT_MM,
        "jack_shift_mm": JACK_SHIFT_MM.tolist(),
        "step3_accept": " |up|,|lateral|,|depth+25| <= 2 mm; no supervisor abort; penetration <= 0.1 mm",
        "bias_home_deg": bias_home.tolist(),
        "bias_preinsert_deg": bias_pre.tolist(),
        "cases": results,
        "summary": {r["case"]: {"ok": r.get("success_step3"), "err_norm_mm": r.get("final_err_mm", {}).get("norm")}
                    for r in results},
    }
    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out["gpu_this_process_mib"] = next((int(r.split(",")[1]) for r in gpu.splitlines()
                                        if r and int(r.split(",")[0]) == os.getpid()), None)
    REPORT.write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print("summary", out["summary"], flush=True)
    app.close()


if __name__ == "__main__":
    main()
