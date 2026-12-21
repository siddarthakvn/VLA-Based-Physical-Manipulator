#!/usr/bin/env python3
"""Verify Phase 7 roll reconstruction against live USD poses.

Sets the arm to logged Y-trial joint angles, reads the authored USD plug and
jack frames, and compares them with the FK reconstruction used by the
clearance measurement. Does not run insertion and does not change the scene
assets, teacher, or supervisor.
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from check_fk import Urdf  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
URDF_PATH = ROOT / "simulation/isaac/output/rj45_arm.urdf"
CLEAR = ROOT / "robot/reports/data/phase7_y_clearance.json"
REPORT = ROOT / "robot/reports/data/phase7_axis_isolation.json"
OUT = ROOT / "robot/reports/data/phase7_roll_reconstruction_check.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
Y_IDS = (3, 4, 9, 10, 15, 16, 21, 22)


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def rot_err_deg(Ra, Rb):
    R = np.asarray(Ra, float).T @ np.asarray(Rb, float)
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(c)))


def rpy_deg(R):
    z = R[:, 2]
    pitch = float(np.degrees(np.arctan2(-z[0], z[2])))
    yaw = float(np.degrees(np.arctan2(z[1], z[2])))
    x = R[:, 0]
    roll = float(np.degrees(np.arctan2(x[1], x[0])))
    return {"pitch_deg": pitch, "yaw_deg": yaw, "roll_deg": roll}


def orthonormal_tip(tip_meas_mm, plug_axis, x_fk):
    z = np.asarray(plug_axis, float)
    z = z / np.linalg.norm(z)
    x = np.asarray(x_fk, float)
    x = x - z * np.dot(x, z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = np.asarray(tip_meas_mm, float) / 1000.0
    return T


def main():
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(8):
        app.update()
    stage = omni.usd.get_context().get_stage()

    def wpose(path):
        prim = stage.GetPrimAtPath(path)
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    art.initialize()
    dofs = list(art.dof_names)

    port = wpose("/World/rj45_fixture/rj45_port")
    tip0 = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
    tool0 = wpose("/World/rj45_arm/tool0")
    body0 = wpose("/World/rj45_arm/tool0/held_plug/body")
    tip_in_tool = np.linalg.inv(tool0) @ tip0
    body_in_tip = np.linalg.inv(tip0) @ body0

    frames = {
        "port_origin_m": port[:3, 3].tolist(),
        "port_x_world": port[:3, 0].tolist(),
        "port_y_world": port[:3, 1].tolist(),
        "port_z_world": port[:3, 2].tolist(),
        "tip_in_tool": tip_in_tool.tolist(),
        "body_in_tip_translation_m": body_in_tip[:3, 3].tolist(),
        "plug_x_world_home": tip0[:3, 0].tolist(),
        "plug_y_world_home": tip0[:3, 1].tolist(),
        "plug_z_world_home": tip0[:3, 2].tolist(),
    }

    # Sign check on the authored frames: +roll about port z moves plug +x toward port +y.
    R_port = port[:3, :3]
    R_plug = tip0[:3, :3]
    R_rel = R_port.T @ R_plug
    home_rpy = rpy_deg(R_rel)

    urdf = Urdf(str(URDF_PATH))
    clear = json.loads(CLEAR.read_text())
    report = json.loads(REPORT.read_text())
    rows = {r["id"]: r for r in report["rows"]}
    clear_by_id = {t["id"]: t for t in clear["trials"]}

    checks = []
    for tid in Y_IDS:
        trace = json.loads((ROOT / rows[tid]["trace"]).read_text())["trace"]
        step = next(s for s in trace if s["step"] == clear_by_id[tid]["first_loaded_step"])
        q = np.zeros(len(dofs))
        for name, val in zip(ARM, step["joint_deg"]):
            q[dofs.index(name)] = np.radians(val)
        # Keep the authored gripper angle.
        if "gripper_joint" in dofs:
            q[dofs.index("gripper_joint")] = art.get_joint_positions()[dofs.index("gripper_joint")]
        # Drive to the logged joints, then compare USD and FK at the same live state.
        art.set_joint_positions(q)
        art.set_joint_velocities(np.zeros(len(dofs)))
        for _ in range(24):
            art.apply_action(ArticulationAction(joint_positions=q))
            world.step(render=False)
        measured = np.degrees(np.asarray(art.get_joint_positions()))
        measured_arm = [float(measured[dofs.index(name)]) for name in ARM]

        tip = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
        tool = wpose("/World/rj45_arm/tool0")
        body = wpose("/World/rj45_arm/tool0/held_plug/body")
        port_now = wpose("/World/rj45_fixture/rj45_port")
        qd = {name: np.radians(val) for name, val in zip(ARM, measured_arm)}
        T_tool_fk = urdf.fk(qd, "tool0")
        T_tip_fk = T_tool_fk @ tip_in_tool
        T_recon = orthonormal_tip(tip[:3, 3] * 1000.0, tip[:3, 2], T_tip_fk[:3, 0])

        R_usd = port_now[:3, :3].T @ tip[:3, :3]
        R_fk = port_now[:3, :3].T @ T_tip_fk[:3, :3]
        R_recon = port_now[:3, :3].T @ T_recon[:3, :3]
        usd_rpy = rpy_deg(R_usd)
        recon_rpy = rpy_deg(R_recon)
        logged_tip = np.array(step["tip_world_mm"])
        usd_tip = tip[:3, 3] * 1000.0

        # Nose corner from the live USD body, expressed in the live port frame.
        body_scale = np.linalg.norm(body[:3, :3], axis=0)
        local = np.array([0.5, 0.5, 0.5, 1.0])
        nose = (body @ local)[:3]
        nose_port = (np.linalg.inv(port_now) @ np.array([*nose, 1.0]))[:3] * 1000.0

        checks.append({
            "id": tid,
            "step": step["step"],
            "logged_joint_deg": step["joint_deg"],
            "live_joint_deg": measured_arm,
            "live_vs_logged_joint_deg": float(np.max(np.abs(np.array(measured_arm) - np.array(step["joint_deg"])))),
            "usd_tip_world_mm": usd_tip.tolist(),
            "logged_tip_world_mm": logged_tip.tolist(),
            "usd_vs_logged_tip_mm": float(np.linalg.norm(usd_tip - logged_tip)),
            "fk_vs_usd_tip_mm": float(np.linalg.norm(T_tip_fk[:3, 3] * 1000.0 - usd_tip)),
            "fk_vs_usd_rotation_deg": rot_err_deg(T_tip_fk[:3, :3], tip[:3, :3]),
            "recon_vs_usd_rotation_deg": rot_err_deg(T_recon[:3, :3], tip[:3, :3]),
            "fk_vs_usd_plug_axis_deg": axis_err_deg(T_tip_fk[:3, 2], tip[:3, 2]),
            "usd_rpy_port_deg": usd_rpy,
            "recon_rpy_port_deg": recon_rpy,
            "clearance_json_roll_deg": clear_by_id[tid]["plug_rpy_port_deg"]["roll_deg"],
            "usd_minus_recon_roll_deg": usd_rpy["roll_deg"] - recon_rpy["roll_deg"],
            "usd_minus_json_roll_deg": usd_rpy["roll_deg"] - clear_by_id[tid]["plug_rpy_port_deg"]["roll_deg"],
            "usd_body_half_m": (0.5 * body_scale).tolist(),
            "usd_nose_corner_port_mm": nose_port.tolist(),
            "tool_vs_tip_axis_deg": axis_err_deg(tool[:3, 2], tip[:3, 2]),
        })

    # Grasp-roll sign: +1 deg about plug z, tip origin fixed, should increase port roll by about +1 deg
    # if plug z aligns with port z. Done from the authored home tip frame, without moving the arm.
    z = tip0[:3, 2]
    z = z / np.linalg.norm(z)
    ang = np.radians(1.0)
    K = np.array([[0, -z[2], z[1]], [z[2], 0, -z[0]], [-z[1], z[0], 0]])
    R_delta = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * (K @ K)
    R_plus = R_port.T @ (R_delta @ tip0[:3, :3])
    sign_check = {
        "definition": "positive roll is atan2(plug_x_port_lat, plug_x_port_up)",
        "home_rpy_deg": home_rpy,
        "plus_1deg_about_plug_z_rpy_deg": rpy_deg(R_plus),
        "roll_delta_deg": rpy_deg(R_plus)["roll_deg"] - home_rpy["roll_deg"],
        "plug_z_vs_port_z_deg": axis_err_deg(tip0[:3, 2], port[:3, 2]),
    }

    max_rot = max(c["recon_vs_usd_rotation_deg"] for c in checks)
    max_fk_rot = max(c["fk_vs_usd_rotation_deg"] for c in checks)
    max_roll = max(abs(c["usd_minus_recon_roll_deg"]) for c in checks)
    max_tip = max(c["fk_vs_usd_tip_mm"] for c in checks)
    passed = bool(max_rot < 0.05 and max_fk_rot < 0.05 and max_roll < 0.05 and max_tip < 0.05 and abs(sign_check["roll_delta_deg"] - 1.0) < 0.05)
    out = {
        "label": "MEASUREMENT: Phase 7 roll reconstruction check against live USD poses",
        "pose_method": "drive to logged joints, then compare live USD and FK at the same state",
        "passed": passed,
        "frames": frames,
        "sign_check": sign_check,
        "checks": checks,
        "max_recon_vs_usd_rotation_deg": max_rot,
        "max_fk_vs_usd_rotation_deg": max_fk_rot,
        "max_abs_usd_minus_recon_roll_deg": max_roll,
        "max_fk_vs_usd_tip_mm": max_tip,
        "tolerances": {"rotation_deg": 0.05, "roll_deg": 0.05, "tip_mm": 0.05},
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print("wrote", OUT)
    print("passed", passed, "max_rot", max_rot, "max_fk_rot", max_fk_rot, "max_roll", max_roll, "max_tip", max_tip)
    print("sign", sign_check)
    for c in checks:
        print(
            c["id"],
            "usd_roll", round(c["usd_rpy_port_deg"]["roll_deg"], 4),
            "json_roll", round(c["clearance_json_roll_deg"], 4),
            "droll", round(c["usd_minus_recon_roll_deg"], 4),
            "rot", round(c["recon_vs_usd_rotation_deg"], 4),
            "tip", round(c["usd_vs_logged_tip_mm"], 4),
        )
    app.close()


if __name__ == "__main__":
    main()
