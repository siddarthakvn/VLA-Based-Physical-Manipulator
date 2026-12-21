#!/usr/bin/env python3
"""Phase 7 contact-jamming and single-axis translation diagnostics.

Teacher v8, safety supervisor, ADR 0005, and physics stay unchanged.
Geometric overlap and PhysX contact reports are logged separately.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_phase7_jamming_diagnostic.py \
      simulation/isaac/output/rj45_arm.urdf robot/reports/data/phase7_contact_jamming_config.json
"""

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

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
TEACHER = ROOT / "robot/reports/data/insert_oracle_v8_teacher_config.json"
DT = 1 / 120
ALIGN_S = -6.0
TIP_STEP_MM = 1.0


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def vec3(v):
    return [float(v[0]), float(v[1]), float(v[2])]


def main():
    if len(sys.argv) < 3:
        raise SystemExit("usage: eval_phase7_jamming_diagnostic.py <urdf> <config.json>")
    urdf_path = Path(sys.argv[1])
    cfg_path = Path(sys.argv[2])
    if not cfg_path.is_absolute():
        cfg_path = ROOT / cfg_path
    cfg = json.loads(cfg_path.read_text())
    design = json.loads(DESIGN.read_text())
    trials = cfg["trials"]
    teacher_cfg = json.loads(TEACHER.read_text())
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    max_steps = int(cfg["max_steps"])
    step_hold_s = float(cfg["step_hold_s"])
    settle_steps = int(cfg["physics_steps_after_reset"])
    report_path = ROOT / cfg["report"]
    trace_dir = ROOT / cfg["trace_dir"]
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
    from omni.physx.bindings._physx import ContactEventType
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
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    supervisor = SafetySupervisor(ik.lower, ik.upper, TABLE_Z_MM)
    aim = {"R": np.eye(3), "p": np.zeros(3)}
    motion = {"q_des": np.zeros(5), "bias": np.zeros(5), "q_cmd": np.zeros(5)}
    contact_state = {"pairs": [], "n": 0, "max_impulse": 0.0}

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
        up, lat, depth = [float(x) for x in local]
        if abs(up) >= abs(lat):
            side = "top" if up >= 0 else "bottom"
        else:
            side = "left" if lat >= 0 else "right"
        return {"port_mm": [up, lat, depth], "side": side}

    def read_contacts():
        headers, data = get_physx_simulation_interface().get_contact_report()
        rows = []
        for header in headers:
            c0 = str(PhysicsSchemaTools.intToSdfPath(header.collider0))
            c1 = str(PhysicsSchemaTools.intToSdfPath(header.collider1))
            event = str(header.type)
            start = int(header.contact_data_offset)
            count = int(header.num_contact_data)
            points = []
            for i in range(start, start + count):
                item = data[i]
                pos = vec3(item.position)
                normal = vec3(item.normal)
                impulse = vec3(item.impulse)
                sep = float(item.separation)
                mag = float(np.linalg.norm(impulse))
                points.append({
                    "position_m": pos,
                    "normal": normal,
                    "impulse": impulse,
                    "impulse_norm": mag,
                    "separation_m": sep,
                    "class": classify_point(pos),
                })
            rows.append({
                "collider0": c0,
                "collider1": c1,
                "event": event,
                "n_points": count,
                "points": points,
            })
        return rows

    def accumulate_contacts():
        rows = read_contacts()
        contact_state["n"] += len(rows)
        for row in rows:
            contact_state["pairs"].append(row)
            for pt in row["points"]:
                contact_state["max_impulse"] = max(contact_state["max_impulse"], pt["impulse_norm"])
        return rows

    def summarize_contacts(rows):
        pairs = sorted({tuple(sorted((r["collider0"], r["collider1"]))) for r in rows})
        sides = {}
        max_imp = 0.0
        n_points = 0
        plug_jack = []
        for row in rows:
            names = row["collider0"] + " " + row["collider1"]
            interesting = ("held_plug" in names or "tool0" in names) and "rj45_fixture" in names
            if not interesting:
                continue
            plug_jack.append({
                "collider0": row["collider0"],
                "collider1": row["collider1"],
                "event": row["event"],
                "n_points": row["n_points"],
                "points": row["points"][:8],
            })
            for pt in row["points"]:
                n_points += 1
                max_imp = max(max_imp, pt["impulse_norm"])
                side = pt["class"]["side"]
                sides[side] = sides.get(side, 0) + 1
        return {
            "n_headers": len(rows),
            "n_plug_fixture_points": n_points,
            "max_impulse_norm": max_imp,
            "sides": sides,
            "pairs": [list(p) for p in pairs],
            "plug_fixture": plug_jack[:12],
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
                        normal_world = cube_world[:3, :3] @ normal_local
                        which = {
                            "plug_part": prim.GetName(),
                            "fixture_cube": str(box.GetPath()),
                            "overlap_mm": depth,
                            "cube_axis": axis,
                            "approx_normal_world": normal_world.tolist(),
                        }
        return worst, which

    def penetration_mm():
        return penetration_detail()[0]

    port_authored = port_true()
    tool_authored = wpose(tool_prim)
    tip_authored = wpose(tip_prim)
    tip_in_tool_authored = np.linalg.inv(tool_authored) @ tip_authored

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
            collected.extend(accumulate_contacts())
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
        q_next = ik_aim(float(goal_fk[0]), float(goal_fk[1]), float(goal_fk[2]), motion["q_des"])
        if q_next is None:
            supervisor.abort("ik_failed")
            return {"status": "abort", "reason": "ik_failed", "q_next": None, "goal_true": goal_true.tolist(),
                    "contacts": []}
        q_cmd = q_next + bias
        tip_prev = tip_fk_world(motion["q_des"])
        tip_cmd = tip_fk_world(q_next)
        dec = supervisor.check(motion["q_cmd"], q_cmd, tip_prev, tip_cmd, float(fk_tip[2]), penetration_mm())
        if not dec["ok"]:
            return {
                "status": "abort" if dec["action"] == "abort" else "reject",
                "reason": dec["reason"], "q_next": q_next.tolist(), "goal_true": goal_true.tolist(),
                "contacts": [],
            }
        motion["q_des"] = np.asarray(q_next, float)
        motion["bias"] = np.asarray(bias, float)
        motion["q_cmd"] = np.asarray(q_cmd, float)
        contacts = hold(motion["q_cmd"], step_hold_s)
        pen = penetration_mm()
        if pen > 0.1:
            supervisor.abort(f"penetration_{pen:.3f}_mm")
            return {"status": "abort", "reason": supervisor.abort_reason, "q_next": q_next.tolist(),
                    "goal_true": goal_true.tolist(), "contacts": contacts}
        return {"status": "ok", "reason": None, "q_next": q_next.tolist(), "goal_true": goal_true.tolist(),
                "contacts": contacts}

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

    def settle_pose(trial):
        T_fix, T_grasp = set_trial_pose(trial)
        for _ in range(settle_steps):
            world.step(render=False)
            accumulate_contacts()
        port = port_true()
        tool = wpose(tool_prim)
        tip = wpose(tip_prim)
        port_expected = T_fix @ port_authored
        tip_in_tool = np.linalg.inv(tool) @ tip
        tip_expected = T_grasp @ tip_in_tool_authored
        pen, which = penetration_detail()
        plug_from_port = np.linalg.inv(port) @ tip
        return {
            "port_origin_err_mm": float(np.linalg.norm((port[:3, 3] - port_expected[:3, 3]) * 1000.0)),
            "port_axis_err_deg": axis_err_deg(port[:3, 2], port_expected[:3, 2]),
            "grasp_tip_err_mm": float(np.linalg.norm((tip_in_tool[:3, 3] - tip_expected[:3, 3]) * 1000.0)),
            "plug_port_tip_mm": tip_true_port().tolist(),
            "plug_port_tilt_deg": plug_port_tilt_deg(),
            "plug_port_axes": plug_from_port[:3, :3].tolist(),
            "port_origin_mm": (port[:3, 3] * 1000.0).tolist(),
            "penetration_mm": pen,
            "overlap": which,
            "joint_deg": arm_deg().tolist(),
        }

    zero = {
        "jack_shift_mm": [0.0, 0.0, 0.0], "jack_rot_deg": [0.0, 0.0, 0.0],
        "grasp_shift_mm": [0.0, 0.0, 0.0], "grasp_rot_deg": [0.0, 0.0, 0.0],
    }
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
        out = {
            "label": cfg.get("label", "MEASUREMENT (simulation): Phase 7 jamming diagnostic").replace(
                "DEFINITION:", "MEASUREMENT (simulation):"
            ),
            "note": cfg.get("note", "Not a Phase 7 set-1 score. Not a robustness claim."),
            "config": str(cfg_path.relative_to(ROOT)),
            "complete": bool(done),
            "rows": rows,
            "successes": sum(int(r.get("success")) for r in rows),
            "n": len(rows),
        }
        report_path.write_text(json.dumps(out, indent=1) + "\n")
        return out

    for trial in trials:
        supervisor.aborted = False
        supervisor.abort_reason = None
        contact_state["pairs"] = []
        contact_state["n"] = 0
        contact_state["max_impulse"] = 0.0
        pose = settle_pose(trial)
        T_true = port_true()
        aim["R"], aim["p"] = T_true[:3, :3], T_true[:3, 3]
        teleport(q_align + bias_align)
        motion["q_des"] = np.asarray(q_align, float)
        motion["bias"] = np.asarray(bias_align, float)
        motion["q_cmd"] = motion["q_des"] + motion["bias"]
        hold(motion["q_cmd"], 0.3)
        start_after_reset = {
            "plug_port_tip_mm": tip_true_port().tolist(),
            "plug_port_tilt_deg": plug_port_tilt_deg(),
            "joint_deg": arm_deg().tolist(),
        }
        trace = []
        if not place_align(bias_align):
            rec = {
                "id": trial["id"], "success": False, "reason": "align_ik_failed",
                "settle": pose, "after_reset_before_align": start_after_reset,
            }
            rows.append(rec)
            write_report(False)
            print("trial", trial["id"], "align_ik_failed", flush=True)
            continue
        start = tip_true_port().tolist()
        start_tilt = plug_port_tilt_deg()
        start_joints = arm_deg().tolist()
        first_action = None
        oneshot_used = False
        steps = 0
        reason = None
        max_pen = 0.0
        max_tilt = start_tilt
        first_contact_step = None
        first_overlap_step = None
        while steps < max_steps:
            tip = tip_true_port()
            action, fired = teacher_action(tip, teacher_cfg, oneshot_used)
            oneshot_used = oneshot_used or fired
            if first_action is None:
                first_action = np.asarray(action, float).tolist()
            moved = command_delta(np.asarray(action, float) * TIP_STEP_MM, bias_align)
            steps += 1
            tip_now = tip_true_port()
            tilt_now = plug_port_tilt_deg()
            pen_now, which = penetration_detail()
            contact_sum = summarize_contacts(moved.get("contacts") or [])
            max_pen = max(max_pen, pen_now)
            max_tilt = max(max_tilt, tilt_now)
            if first_overlap_step is None and pen_now > 0:
                first_overlap_step = steps
            if first_contact_step is None and contact_sum["n_plug_fixture_points"] > 0:
                first_contact_step = steps
            tip_world = wpose(tip_prim)
            fk_world = tip_fk_world(motion["q_des"])
            trace.append({
                "step": steps,
                "action": np.asarray(action, float).tolist(),
                "tip_mm": tip_now.tolist(),
                "fk_tip_mm": tip_fk_port(motion["q_des"]).tolist(),
                "tip_world_mm": (tip_world[:3, 3] * 1000.0).tolist(),
                "fk_tip_world_mm": fk_world.tolist(),
                "tool_axis_world": wpose(tool_prim)[:3, 2].tolist(),
                "plug_axis_world": tip_world[:3, 2].tolist(),
                "port_axis_world": port_true()[:3, 2].tolist(),
                "tilt_deg": tilt_now,
                "penetration_mm": pen_now,
                "overlap": which,
                "joint_deg": arm_deg().tolist(),
                "q_des_deg": np.asarray(motion["q_des"], float).tolist(),
                "q_cmd_deg": np.asarray(motion["q_cmd"], float).tolist(),
                "status": moved["status"],
                "reason": moved["reason"],
                "goal_true_mm": moved.get("goal_true"),
                "physx_contacts": contact_sum,
            })
            if moved["status"] != "ok":
                reason = moved["reason"]
                break
            pen = pen_now
            if (tip_now[2] >= 14.0 and abs(tip_now[0]) <= 0.5 and abs(tip_now[1]) <= 0.5
                    and (not supervisor.aborted) and pen <= 0.1):
                break
        tip_before = tip_true_port()
        hold(motion["q_cmd"], 1.0)
        tip_hold = tip_true_port()
        pen, which = penetration_detail()
        max_pen = max(max_pen, pen)
        end_tilt = plug_port_tilt_deg()
        max_tilt = max(max_tilt, end_tilt)
        sc = score(tip_before, tip_hold, pen, supervisor.aborted)
        rec = {
            "id": trial["id"],
            "source_id": trial.get("source_id"),
            "scale": trial.get("scale"),
            "axis": trial.get("axis"),
            "magnitude": trial.get("magnitude"),
            "controller": "oracle_teacher_v8",
            "jack_shift_mm": trial["jack_shift_mm"],
            "jack_rot_deg": trial["jack_rot_deg"],
            "grasp_shift_mm": trial["grasp_shift_mm"],
            "grasp_rot_deg": trial["grasp_rot_deg"],
            "settle": pose,
            "after_reset_before_align": start_after_reset,
            "start_tip_mm": start,
            "start_tilt_deg": start_tilt,
            "start_joint_deg": start_joints,
            "steps": steps,
            "first_action": first_action,
            "first_overlap_step": first_overlap_step,
            "first_physx_contact_step": first_contact_step,
            "tip_before_hold_mm": tip_before.tolist(),
            "tip_after_hold_mm": tip_hold.tolist(),
            "final_depth_mm": float(tip_hold[2]),
            "end_tilt_deg": end_tilt,
            "max_tilt_deg": max_tilt,
            "penetration_mm": pen,
            "max_penetration_mm": max_pen,
            "end_overlap": which,
            "end_joint_deg": arm_deg().tolist(),
            "max_contact_impulse_norm": contact_state["max_impulse"],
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
            "jack_shift_mm": trial["jack_shift_mm"],
            "trace": trace,
        }, indent=1) + "\n")
        rec["trace"] = str(trace_path.relative_to(ROOT))
        rows.append(rec)
        write_report(False)
        print("trial", trial["id"], "success", rec["success"], "depth", round(float(tip_hold[2]), 3),
              "tilt", round(max_tilt, 3), "pen", round(max_pen, 3),
              "contact_step", first_contact_step, "overlap_step", first_overlap_step,
              "steps", steps, "reason", rec.get("reason"), flush=True)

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
    print("rates", {"successes": out["successes"], "n": out["n"]}, flush=True)
    app.close()


if __name__ == "__main__":
    main()
