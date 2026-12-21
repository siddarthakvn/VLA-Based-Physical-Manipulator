#!/usr/bin/env python3
"""Phase 7 plug-align diagnostic.

A new plug-frame compromise controller is tested. Teacher v8, the safety
supervisor, ADR 0005, collision geometry, and physics stay unchanged.
Jack translation stays zero. This is not a set-1 score.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_plug_align.py \
      simulation/isaac/output/rj45_arm.urdf robot/reports/data/phase7_plug_align_config.json
"""

import hashlib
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
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402
from check_insert_teacher_v8 import teacher_action  # noqa: E402
from plug_align_ik import solve_plug_pose  # noqa: E402

PROTECTED = {
    "robot/reports/data/phase7_set1_config.json": "9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1",
    "robot/reports/data/phase7_oracle.json": "690d0ec9ea2e6e0a65f3b37eb614d0bc84553ffa12014cc217f778e4c57de46d",
    "simulation/isaac/check_insert_teacher_v8.py": "6c17dbc5ce8f1a352baf15cb5b9baf78cf050f723f2627978f24313fbb15b7cc",
    "simulation/isaac/safety_supervisor.py": "b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca",
    "docs/decisions/0005-baseline-insertion-contract.md": "59a26e0c656136cb4b00846e964594470462d8aa0181b27702c292f7c720c21c",
}

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
TEACHER = ROOT / "robot/reports/data/insert_oracle_v8_teacher_config.json"
DT = 1 / 120
ALIGN_S = -6.0
TIP_STEP_MM = 1.0


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_protected():
    bad = []
    for rel, expected in PROTECTED.items():
        got = sha256(ROOT / rel)
        if got != expected:
            bad.append(f"{rel}: {got}")
    if bad:
        raise SystemExit("protected file hash mismatch: " + "; ".join(bad))


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def rot_err_deg(Ra, Rb):
    rel = np.asarray(Ra, float).T @ np.asarray(Rb, float)
    c = np.clip((np.trace(rel) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def vec3(v):
    return [float(v[0]), float(v[1]), float(v[2])]


def rpy_deg(R):
    z = R[:, 2]
    pitch = float(np.degrees(np.arctan2(-z[0], z[2])))
    yaw = float(np.degrees(np.arctan2(z[1], z[2])))
    roll = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    return {"pitch_deg": pitch, "yaw_deg": yaw, "roll_deg": roll}


def recover_zyx_deg(R):
    """Recover [roll, yaw, pitch] from R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    R = np.asarray(R, float)
    pitch = float(np.degrees(np.arctan2(-R[2, 0], np.hypot(R[2, 1], R[2, 2]))))
    roll = float(np.degrees(np.arctan2(R[2, 1], R[2, 2])))
    yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    return [roll, yaw, pitch]


def inside_opening(up, lat, bounds):
    in_main = (
        bounds["lat_min"] <= lat <= bounds["lat_max"]
        and bounds["main_up_min"] <= up <= bounds["up_max"]
    )
    in_slot = (
        bounds["slot_lat_min"] <= lat <= bounds["slot_lat_max"]
        and bounds["slot_up_min"] <= up <= bounds["main_up_min"]
    )
    return bool(in_main or in_slot)


def signed_clearance(up, lat, bounds):
    if inside_opening(up, lat, bounds):
        if bounds["main_up_min"] <= up <= bounds["up_max"] and bounds["lat_min"] <= lat <= bounds["lat_max"]:
            return float(min(
                lat - bounds["lat_min"], bounds["lat_max"] - lat,
                up - bounds["main_up_min"], bounds["up_max"] - up,
            ))
        return float(min(
            lat - bounds["slot_lat_min"], bounds["slot_lat_max"] - lat,
            up - bounds["slot_up_min"], bounds["main_up_min"] - up,
        ))

    def rect_out(u, l, umin, umax, lmin, lmax):
        du = 0.0 if umin <= u <= umax else min(abs(u - umin), abs(u - umax))
        dl = 0.0 if lmin <= l <= lmax else min(abs(l - lmin), abs(l - lmax))
        if umin <= u <= umax:
            return dl
        if lmin <= l <= lmax:
            return du
        return float(np.hypot(du, dl))

    d_main = rect_out(up, lat, bounds["main_up_min"], bounds["up_max"], bounds["lat_min"], bounds["lat_max"])
    d_slot = rect_out(up, lat, bounds["slot_up_min"], bounds["main_up_min"], bounds["slot_lat_min"], bounds["slot_lat_max"])
    return -float(min(d_main, d_slot))


def main():
    if len(sys.argv) < 3:
        raise SystemExit("usage: eval_phase7_plug_align.py <urdf> <config.json>")
    urdf_path = Path(sys.argv[1])
    cfg_path = Path(sys.argv[2])
    if not cfg_path.is_absolute():
        cfg_path = ROOT / cfg_path
    cfg = json.loads(cfg_path.read_text())
    check_protected()
    if cfg.get("source_set1_sha256") != PROTECTED["robot/reports/data/phase7_set1_config.json"]:
        raise SystemExit("config set-1 hash does not match the frozen contract")
    design = json.loads(DESIGN.read_text())
    trials = cfg["trials"]
    if len(trials) != int(cfg["n_trials"]) or [row["id"] for row in trials] != list(range(len(trials))):
        raise SystemExit("frozen trial ids are not a complete 0..n-1 list")
    teacher_cfg = json.loads(TEACHER.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    max_steps = int(cfg["max_steps"])
    step_hold_s = float(cfg["step_hold_s"])
    settle_steps = int(cfg["physics_steps_after_reset"])
    pose_bounds = cfg["pose_bounds"]
    report_path = ROOT / cfg["report"]
    trace_dir = ROOT / cfg["trace_dir"]
    if report_path.exists():
        raise SystemExit(f"refusing to overwrite existing report {report_path}")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    trace_dir.mkdir(parents=True, exist_ok=True)

    from ik_solver import ArmIk, TABLE_Z_MM
    from check_fk import Urdf

    ik = ArmIk(urdf_path)
    urdf = Urdf(urdf_path)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_simulation_interface
    from pxr import Gf, PhysxSchema, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture_prim = stage.GetPrimAtPath("/World/rj45_fixture")
    report_prims = [
        stage.GetPrimAtPath("/World/rj45_arm/tool0"),
        stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/body"),
        stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/latch"),
    ]
    for prim in Usd.PrimRange(fixture_prim):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            report_prims.append(prim)
    for prim in report_prims:
        if prim and prim.IsValid():
            api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
            api.CreateThresholdAttr().Set(0.0)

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
    tool_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0")
    body_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/body")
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

    def plug_rpy():
        port = port_true()
        tip = wpose(tip_prim)
        return rpy_deg(port[:3, :3].T @ tip[:3, :3])

    def plug_port_tilt_deg():
        return axis_err_deg(wpose(tip_prim)[:3, 2], port_true()[:3, 2])

    def tip_fk_world(q_deg):
        qd = {n: np.radians(v) for n, v in zip(ARM, q_deg)}
        T = urdf.fk(qd, "tool0")
        return (T[:3, 3] + tip_off * T[:3, 2]) * 1000.0

    def tip_fk_port(q_deg):
        pw = tip_fk_world(q_deg) / 1000.0
        return aim["R"].T @ (pw - aim["p"]) * 1000.0

    def classify_point(point_world):
        port = port_true()
        local = (np.linalg.inv(port) @ np.array([*point_world, 1.0]))[:3] * 1000.0
        return {"port_mm": [float(x) for x in local]}

    def read_contacts():
        headers, data = get_physx_simulation_interface().get_contact_report()
        rows = []
        for header in headers:
            c0 = str(PhysicsSchemaTools.intToSdfPath(header.collider0))
            c1 = str(PhysicsSchemaTools.intToSdfPath(header.collider1))
            start = int(header.contact_data_offset)
            count = int(header.num_contact_data)
            points = []
            for i in range(start, start + count):
                item = data[i]
                pos = vec3(item.position)
                impulse = vec3(item.impulse)
                points.append({
                    "position_m": pos,
                    "normal": vec3(item.normal),
                    "impulse_norm": float(np.linalg.norm(impulse)),
                    "separation_m": float(item.separation),
                    "port_mm": classify_point(pos)["port_mm"],
                })
            rows.append({"collider0": c0, "collider1": c1, "n_points": count, "points": points})
        return rows

    def loaded_contacts(rows):
        loaded = []
        for row in rows:
            names = row["collider0"] + " " + row["collider1"]
            if "held_plug" not in names or "rj45_fixture" not in names:
                continue
            for pt in row["points"]:
                if pt["impulse_norm"] > 0 and pt["separation_m"] <= 5e-5:
                    loaded.append({
                        "collider0": row["collider0"],
                        "collider1": row["collider1"],
                        "position_m": pt["position_m"],
                        "normal": pt["normal"],
                        "impulse_norm": pt["impulse_norm"],
                        "separation_m": pt["separation_m"],
                        "port_mm": pt["port_mm"],
                    })
        return loaded

    def opening_bounds():
        """Inner opening faces from live jack cubes, measured in the live port frame."""
        port = port_true()

        def inner(name, port_axis, sign):
            prim = stage.GetPrimAtPath(f"/World/rj45_fixture/jack/{name}")
            world_from = wpose(prim)
            size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())
            scale = np.linalg.norm(world_from[:3, :3], axis=0)
            half = 0.5 * size * scale
            axes = world_from[:3, :3]
            target = float(sign) * port[:3, int(port_axis)]
            dots = axes.T @ target
            local = int(np.argmax(np.abs(dots)))
            direction = np.sign(dots[local]) * axes[:, local]
            direction = direction / np.linalg.norm(direction)
            face_pt = world_from[:3, 3] + direction * half[local]
            return (np.linalg.inv(port) @ np.array([*face_pt, 1.0]))[:3] * 1000.0

        top = inner("top", 0, -1)
        left = inner("left", 1, -1)
        right = inner("right", 1, +1)
        ledge = inner("ledge_left", 0, +1)
        slot_bot = inner("bottom", 0, +1)
        ledge_l = inner("ledge_left", 1, -1)
        ledge_r = inner("ledge_right", 1, +1)
        return {
            "up_max": float(top[0]),
            "main_up_min": float(ledge[0]),
            "slot_up_min": float(slot_bot[0]),
            "lat_max": float(left[1]),
            "lat_min": float(right[1]),
            "slot_lat_max": float(ledge_l[1]),
            "slot_lat_min": float(ledge_r[1]),
            "source": "live USD inner faces of jack collision cubes, live port frame",
        }

    def nose_clearance(bounds):
        port = port_true()
        body = wpose(body_prim)
        corners = (body @ unit)[:3].T
        port_pts = np.array([(np.linalg.inv(port) @ np.array([*p, 1.0]))[:3] * 1000.0 for p in corners])
        nose = port_pts[np.argsort(-port_pts[:, 2])[:4]]
        records = []
        for pt in nose:
            up, lat, depth = [float(v) for v in pt]
            records.append({
                "up_mm": up, "lat_mm": lat, "depth_mm": depth,
                "inside_opening": inside_opening(up, lat, bounds),
                "signed_clearance_mm": signed_clearance(up, lat, bounds),
            })
        return {
            "min_signed_clearance_mm": min(r["signed_clearance_mm"] for r in records),
            "corners": records,
        }

    def penetration_detail():
        worst = 0.0
        which = None
        for prim in plug_parts:
            corners = (wpose(prim) @ unit)[:3].T
            corners_h = np.concatenate([corners, np.ones((len(corners), 1))], axis=1).T
            for box in boxes:
                cube_world = wpose(box)
                size = float(UsdGeom.Cube(box).GetSizeAttr().Get())
                half = np.array([size / 2.0] * 3)
                local = (np.linalg.inv(cube_world) @ corners_h)[:3].T
                lo, hi = local.min(0), local.max(0)
                overlap = np.minimum(hi, half) - np.maximum(lo, -half)
                if (overlap > 0).all():
                    scale = np.linalg.norm(cube_world[:3, :3], axis=0)
                    depth = float(np.min(overlap * scale) * 1000.0)
                    if depth > worst:
                        worst = depth
                        axis = int(np.argmin(overlap * scale))
                        normal_local = np.zeros(3)
                        normal_local[axis] = 1.0 if local.mean(0)[axis] >= 0 else -1.0
                        which = {
                            "plug_part": prim.GetName(),
                            "fixture_cube": str(box.GetPath()),
                            "overlap_mm": depth,
                            "cube_axis": axis,
                            "approx_normal_world": (cube_world[:3, :3] @ normal_local).tolist(),
                        }
        return worst, which

    port_authored = port_true()
    fixture_authored = wpose(fixture_prim)
    tool_authored = wpose(tool_prim)
    tip_authored = wpose(tip_prim)
    tip_in_tool_authored = np.linalg.inv(tool_authored) @ tip_authored

    def applied_rotation():
        fixture = wpose(fixture_prim)
        port = port_true()
        R_fix = fixture[:3, :3] @ np.linalg.inv(fixture_authored[:3, :3])
        R_port = port[:3, :3] @ np.linalg.inv(port_authored[:3, :3])
        return {
            "fixture_zyx_deg": recover_zyx_deg(R_fix),
            "port_relative_zyx_deg": recover_zyx_deg(R_port),
            "fixture_origin_mm": (fixture[:3, 3] * 1000.0).tolist(),
            "port_origin_mm": (port[:3, 3] * 1000.0).tolist(),
            "port_axes_world": port[:3, :3].tolist(),
            "fixture_axes_world": fixture[:3, :3].tolist(),
        }

    def set_trial_pose(pose):
        T_fix = fixture_transform(face, approach, pose["jack_shift_mm"], pose["jack_rot_deg"])
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        T_grasp = grasp_transform(pose["grasp_shift_mm"], pose["grasp_rot_deg"], tip_off)
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        world.reset()
        art.initialize()
        return T_fix, T_grasp

    def ik_aim(up_mm, lat_mm, s_mm, q0):
        tip = aim["p"] + aim["R"] @ (np.array([up_mm, lat_mm, s_mm]) / 1000.0)
        z = aim["R"][:, 2]
        tool = tip - tip_off * z
        sol = ik.solve(tool, z, q0=None if q0 is None else np.radians(q0), restarts=6)
        return None if sol is None else np.degrees(sol["q"])

    def tip_in_tool_now():
        tool = wpose(tool_prim)
        tip = wpose(tip_prim)
        return np.linalg.inv(tool) @ tip

    def plug_aim(goal_port_mm, q0, restarts):
        port = port_true()
        T_des = np.eye(4)
        T_des[:3, :3] = port[:3, :3]
        T_des[:3, 3] = port[:3, 3] + port[:3, :3] @ (np.asarray(goal_port_mm, float) / 1000.0)
        sol = solve_plug_pose(
            ik, urdf, T_des, tip_in_tool_now(),
            q0=None if q0 is None else np.radians(q0),
            restarts=restarts, seed=20261220, iters=36,
        )
        return None if sol is None else np.degrees(sol["q"])

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds):
        n = max(1, int(seconds / DT))
        collected = []
        for _ in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)
            collected.extend(read_contacts())
        return collected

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
        q_next = plug_aim(goal_true, motion["q_des"], restarts=0)
        if q_next is None:
            supervisor.abort("ik_failed")
            return {"status": "abort", "reason": "ik_failed", "q_next": None, "goal_true": goal_true.tolist(), "contacts": []}
        q_cmd = q_next + bias
        tip_prev = tip_fk_world(motion["q_des"])
        tip_cmd = tip_fk_world(q_next)
        dec = supervisor.check(motion["q_cmd"], q_cmd, tip_prev, tip_cmd, float(fk_tip[2]), penetration_detail()[0])
        if not dec["ok"]:
            return {
                "status": "abort" if dec["action"] == "abort" else "reject",
                "reason": dec["reason"], "q_next": q_next.tolist(), "goal_true": goal_true.tolist(), "contacts": [],
            }
        motion["q_des"] = np.asarray(q_next, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = np.asarray(q_cmd, float)
        contacts = hold(motion["q_cmd"], step_hold_s)
        pen = penetration_detail()[0]
        if pen > 0.1:
            supervisor.abort(f"penetration_{pen:.3f}_mm")
            return {"status": "abort", "reason": supervisor.abort_reason, "q_next": q_next.tolist(),
                    "goal_true": goal_true.tolist(), "contacts": contacts}
        return {"status": "ok", "reason": None, "q_next": q_next.tolist(), "goal_true": goal_true.tolist(), "contacts": contacts}

    def place_align(bias):
        q_next = plug_aim([0.0, 0.0, ALIGN_S], motion["q_des"], restarts=8)
        if q_next is None:
            return False
        teleport(q_next + bias)
        motion["q_des"] = np.asarray(q_next, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.4)
        return True

    def settle_pose(trial):
        T_fix, T_grasp = set_trial_pose(trial)
        for _ in range(settle_steps):
            world.step(render=False)
        port = port_true()
        tool = wpose(tool_prim)
        tip = wpose(tip_prim)
        body = wpose(body_prim)
        port_expected = T_fix @ port_authored
        tip_in_tool = np.linalg.inv(tool) @ tip
        tip_expected = T_grasp @ tip_in_tool_authored
        pen, which = penetration_detail()
        applied = applied_rotation()
        commanded = [float(v) for v in trial["jack_rot_deg"]]
        recovered = applied["port_relative_zyx_deg"]
        port_origin_err = float(np.linalg.norm((port[:3, 3] - port_expected[:3, 3]) * 1000.0))
        port_axis_err = axis_err_deg(port[:3, 2], port_expected[:3, 2])
        grasp_tip_err = float(np.linalg.norm((tip_in_tool[:3, 3] - tip_expected[:3, 3]) * 1000.0))
        grasp_rot_err = rot_err_deg(tip_in_tool[:3, :3], tip_expected[:3, :3])
        pose_ok = (
            port_origin_err <= float(pose_bounds["port_origin_mm"])
            and port_axis_err <= float(pose_bounds["port_axis_deg"])
            and grasp_tip_err <= float(pose_bounds["grasp_tip_mm"])
            and grasp_rot_err <= float(pose_bounds["grasp_rot_deg"])
        )
        return {
            "commanded_jack_rot_deg": commanded,
            "applied_after_reset": applied,
            "recovered_minus_commanded_deg": [recovered[i] - commanded[i] for i in range(3)],
            "port_origin_err_mm": port_origin_err,
            "port_axis_err_deg": port_axis_err,
            "grasp_tip_err_mm": grasp_tip_err,
            "grasp_rot_err_deg": grasp_rot_err,
            "pose_ok": bool(pose_ok),
            "plug_port_tip_mm": tip_true_port().tolist(),
            "plug_port_tilt_deg": plug_port_tilt_deg(),
            "plug_rpy_port_deg": plug_rpy(),
            "port_origin_mm": (port[:3, 3] * 1000.0).tolist(),
            "port_axes_world": port[:3, :3].tolist(),
            "tip_world_m": tip[:3, 3].tolist(),
            "tip_axes_world": tip[:3, :3].tolist(),
            "body_world_m": body[:3, 3].tolist(),
            "fixture_world_m": wpose(fixture_prim)[:3, 3].tolist(),
            "penetration_mm": pen,
            "overlap": which,
            "joint_deg": arm_deg().tolist(),
            "opening_bounds_port_mm": opening_bounds(),
        }

    zero = {
        "jack_shift_mm": [0.0, 0.0, 0.0], "jack_rot_deg": [0.0, 0.0, 0.0],
        "grasp_shift_mm": [0.0, 0.0, 0.0], "grasp_rot_deg": [0.0, 0.0, 0.0],
    }
    sign_checks = {}
    for name, rot_cmd, index in (
        ("roll_port", [1.0, 0.0, 0.0], 0),
        ("yaw_world_z", [0.0, 1.0, 0.0], 1),
        ("pitch_world_y", [0.0, 0.0, 1.0], 2),
    ):
        set_trial_pose(zero)
        for _ in range(4):
            world.step(render=False)
        base = applied_rotation()["port_relative_zyx_deg"]
        plus = dict(zero)
        plus["jack_rot_deg"] = rot_cmd
        set_trial_pose(plus)
        for _ in range(4):
            world.step(render=False)
        got = applied_rotation()["port_relative_zyx_deg"]
        delta = [got[i] - base[i] for i in range(3)]
        sign_checks[name] = {
            "commanded_deg": rot_cmd,
            "base_recovered_deg": base,
            "plus_recovered_deg": got,
            "delta_deg": delta,
            "passed": bool(abs(delta[index] - 1.0) < 0.15 and max(abs(delta[j]) for j in range(3) if j != index) < 0.15),
        }
        print("sign", name, sign_checks[name], flush=True)
    if not all(v["passed"] for v in sign_checks.values()):
        report_path.write_text(json.dumps({
            "label": "MEASUREMENT: plug-align diagnostic stopped",
            "reason": "jack rotation sign check failed",
            "sign_checks": sign_checks,
            "complete": False,
        }, indent=1) + "\n")
        app.close()
        raise SystemExit("jack rotation sign check failed")

    set_trial_pose(zero)
    for _ in range(4):
        world.step(render=False)
    T_nom = port_true()
    aim["R"], aim["p"] = T_nom[:3, :3], T_nom[:3, 3]
    q_align = ik_aim(0, 0, ALIGN_S, np.zeros(5))
    bias_align = measure_bias(q_align)
    print("bias align", np.round(bias_align, 3), flush=True)

    rows = []

    def write_report(done):
        by_factor = {}
        for rec in rows:
            by_factor.setdefault(rec.get("factor", "unknown"), {"n": 0, "successes": 0})
            by_factor[rec.get("factor", "unknown")]["n"] += 1
            by_factor[rec.get("factor", "unknown")]["successes"] += int(bool(rec.get("success")))
        out = {
            "label": "MEASUREMENT (simulation): Phase 7 plug-align diagnostic",
            "note": "Not a Phase 7 set-1 score. Not a robustness claim. Plug-frame compromise controller.",
            "config": str(cfg_path.relative_to(ROOT)),
            "config_sha256": sha256(cfg_path),
            "sign_checks": sign_checks,
            "complete": bool(done),
            "rows": rows,
            "successes": sum(int(r.get("success")) for r in rows),
            "n": len(rows),
            "by_factor": by_factor,
        }
        report_path.write_text(json.dumps(out, indent=1) + "\n")
        return out

    for trial in trials:
        supervisor.aborted = False
        supervisor.abort_reason = None
        pose = settle_pose(trial)
        if not pose["pose_ok"]:
            rec = {
                "id": trial["id"], "factor": trial["factor"], "success": False,
                "reason": "pose_application_failed", "settle": pose,
            }
            rows.append(rec)
            write_report(False)
            print("trial", trial["id"], "pose_application_failed", pose, flush=True)
            app.close()
            raise SystemExit("pose application failed")
        T_true = port_true()
        aim["R"], aim["p"] = T_true[:3, :3], T_true[:3, 3]
        teleport(q_align + bias_align)
        motion["q_des"] = np.asarray(q_align, float)
        motion["bias"] = np.asarray(bias_align, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.3)
        trace = []
        if not place_align(bias_align):
            rec = {
                "id": trial["id"], "factor": trial["factor"], "success": False,
                "reason": "align_ik_failed", "settle": pose,
            }
            rows.append(rec)
            write_report(False)
            print("trial", trial["id"], "align_ik_failed", flush=True)
            continue
        start = tip_true_port().tolist()
        start_rpy = plug_rpy()
        start_tilt = plug_port_tilt_deg()
        start_bounds = opening_bounds()
        start_clear = nose_clearance(start_bounds)
        oneshot_used = False
        steps = 0
        reason = None
        max_pen = 0.0
        max_tilt = start_tilt
        first_loaded = None
        last_pre_face = {
            "step": 0,
            "tip_mm": start,
            "rpy_port_deg": start_rpy,
            "tilt_deg": start_tilt,
            "nose_min_signed_clearance_mm": start_clear["min_signed_clearance_mm"],
            "opening_bounds_port_mm": start_bounds,
        }
        min_clear = start_clear["min_signed_clearance_mm"]
        min_pre_face_clear = start_clear["min_signed_clearance_mm"]
        roll_min = start_rpy["roll_deg"]
        roll_max = start_rpy["roll_deg"]
        pitch_min = start_rpy["pitch_deg"]
        pitch_max = start_rpy["pitch_deg"]
        yaw_min = start_rpy["yaw_deg"]
        yaw_max = start_rpy["yaw_deg"]
        while steps < max_steps:
            tip = tip_true_port()
            action, fired = teacher_action(tip, teacher_cfg, oneshot_used)
            oneshot_used = oneshot_used or fired
            moved = command_delta(np.asarray(action, float) * TIP_STEP_MM, bias_align)
            steps += 1
            tip_now = tip_true_port()
            tilt_now = plug_port_tilt_deg()
            rpy_now = plug_rpy()
            bounds = opening_bounds()
            clear_now = nose_clearance(bounds)
            pen_now, which = penetration_detail()
            loaded = loaded_contacts(moved.get("contacts") or [])
            max_pen = max(max_pen, pen_now)
            max_tilt = max(max_tilt, tilt_now)
            roll_min = min(roll_min, rpy_now["roll_deg"])
            roll_max = max(roll_max, rpy_now["roll_deg"])
            pitch_min = min(pitch_min, rpy_now["pitch_deg"])
            pitch_max = max(pitch_max, rpy_now["pitch_deg"])
            yaw_min = min(yaw_min, rpy_now["yaw_deg"])
            yaw_max = max(yaw_max, rpy_now["yaw_deg"])
            if clear_now["min_signed_clearance_mm"] < min_clear:
                min_clear = clear_now["min_signed_clearance_mm"]
            if tip_now[2] < 0.0:
                last_pre_face = {
                    "step": steps,
                    "tip_mm": tip_now.tolist(),
                    "rpy_port_deg": rpy_now,
                    "tilt_deg": tilt_now,
                    "nose_min_signed_clearance_mm": clear_now["min_signed_clearance_mm"],
                    "nose_corners": clear_now["corners"],
                    "opening_bounds_port_mm": bounds,
                }
                if clear_now["min_signed_clearance_mm"] < min_pre_face_clear:
                    min_pre_face_clear = clear_now["min_signed_clearance_mm"]
            if first_loaded is None and loaded:
                first_loaded = {
                    "step": steps,
                    "tip_mm": tip_now.tolist(),
                    "rpy_port_deg": rpy_now,
                    "tilt_deg": tilt_now,
                    "nose": clear_now,
                    "overlap": which,
                    "penetration_mm": pen_now,
                    "pairs": sorted({tuple(sorted((c["collider0"], c["collider1"]))) for c in loaded}),
                    "contacts": loaded,
                    "location_port_mm": loaded[0]["port_mm"],
                    "normal_world": loaded[0]["normal"],
                }
            trace.append({
                "step": steps,
                "tip_mm": tip_now.tolist(),
                "tip_world_mm": (wpose(tip_prim)[:3, 3] * 1000.0).tolist(),
                "rpy_port_deg": rpy_now,
                "tilt_deg": tilt_now,
                "nose_min_clearance_mm": clear_now["min_signed_clearance_mm"],
                "opening_bounds_port_mm": bounds,
                "penetration_mm": pen_now,
                "overlap": which,
                "n_loaded": len(loaded),
                "joint_deg": arm_deg().tolist(),
                "applied_after_reset": applied_rotation(),
                "status": moved["status"],
                "reason": moved["reason"],
            })
            if moved["status"] != "ok":
                reason = moved["reason"]
                break
            if (tip_now[2] >= 14.0 and abs(tip_now[0]) <= 0.5 and abs(tip_now[1]) <= 0.5
                    and (not supervisor.aborted) and pen_now <= 0.1):
                break
        tip_before = tip_true_port()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true_port()
        pen, which = penetration_detail()
        max_pen = max(max_pen, pen)
        end_rpy = plug_rpy()
        sc = score(tip_before, tip_hold, pen, supervisor.aborted)
        rec = {
            "id": trial["id"],
            "factor": trial["factor"],
            "source_set1_id": trial.get("source_set1_id"),
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "settle": pose,
            "start_tip_mm": start,
            "start_rpy_port_deg": start_rpy,
            "start_tilt_deg": start_tilt,
            "pre_face_alignment_error_mm": {
                "up": float(last_pre_face["tip_mm"][0]),
                "lateral": float(last_pre_face["tip_mm"][1]),
                "depth": float(last_pre_face["tip_mm"][2]),
            },
            "last_pre_face": last_pre_face,
            "steps": steps,
            "first_loaded": None if first_loaded is None else {
                "step": first_loaded["step"],
                "tip_mm": first_loaded["tip_mm"],
                "rpy_port_deg": first_loaded["rpy_port_deg"],
                "tilt_deg": first_loaded["tilt_deg"],
                "location_port_mm": first_loaded["location_port_mm"],
                "normal_world": first_loaded["normal_world"],
                "nose_min_signed_clearance_mm": first_loaded["nose"]["min_signed_clearance_mm"],
                "nose_corners": first_loaded["nose"]["corners"],
                "overlap": first_loaded["overlap"],
                "penetration_mm": first_loaded["penetration_mm"],
                "pairs": [list(p) for p in first_loaded["pairs"]],
                "n_loaded_points": len(first_loaded["contacts"]),
                "contacts": first_loaded["contacts"],
            },
            "roll_min_deg": roll_min,
            "roll_max_deg": roll_max,
            "pitch_min_deg": pitch_min,
            "pitch_max_deg": pitch_max,
            "yaw_min_deg": yaw_min,
            "yaw_max_deg": yaw_max,
            "min_nose_clearance_mm": min_clear,
            "min_pre_face_nose_clearance_mm": min_pre_face_clear,
            "tip_before_hold_mm": tip_before.tolist(),
            "tip_after_hold_mm": tip_hold.tolist(),
            "final_depth_mm": float(tip_hold[2]),
            "end_rpy_port_deg": end_rpy,
            "max_tilt_deg": max_tilt,
            "penetration_mm": pen,
            "max_penetration_mm": max_pen,
            "end_overlap": which,
            "aborted": supervisor.aborted,
            "abort_reason": supervisor.abort_reason,
            **sc,
        }
        if not sc["success"]:
            rec["reason"] = reason or supervisor.abort_reason or "success_definition"
            rec["success"] = False
        trace_path = trace_dir / f"trial_{trial['id']:02d}.json"
        trace_path.write_text(json.dumps({
            "id": trial["id"],
            "factor": trial["factor"],
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "trace": trace,
        }, indent=1) + "\n")
        rec["trace"] = str(trace_path.relative_to(ROOT))
        rows.append(rec)
        write_report(False)
        print(
            "trial", trial["id"], trial["factor"],
            "shift", trial["jack_shift_mm"],
            "rot", trial["jack_rot_deg"],
            "grasp", trial["grasp_shift_mm"], trial["grasp_rot_deg"],
            "success", rec["success"],
            "depth", round(float(tip_hold[2]), 3),
            "reason", rec.get("reason"), flush=True,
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
    print("rates", {"successes": out["successes"], "n": out["n"], "by_factor": out["by_factor"]}, flush=True)
    app.close()
    if (not out["complete"]) or out["n"] != len(trials):
        raise SystemExit("plug-align run incomplete")


if __name__ == "__main__":
    main()
