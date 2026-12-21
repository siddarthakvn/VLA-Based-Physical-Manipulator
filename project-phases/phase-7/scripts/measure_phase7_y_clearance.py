#!/usr/bin/env python3
"""Static Y-axis face-corner clearance measurement.

Reads the authored USD geometry and the existing Y-only traces.
Does not run insertion, and does not change the scene, teacher, or supervisor.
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
REPORT = ROOT / "robot/reports/data/phase7_axis_isolation.json"
CONFIG = ROOT / "robot/reports/data/phase7_axis_isolation_config.json"
OUT = ROOT / "robot/reports/data/phase7_y_clearance.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
Y_IDS = (3, 4, 9, 10, 15, 16, 21, 22)


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def rpy_deg(R):
    """Port-frame pitch, yaw, roll from a plug rotation whose columns are plug axes in port frame.

    Plug z is the insertion axis. At alignment, plug z matches port z.
    pitch about port y, yaw about port x, roll about port z.
    """
    z = R[:, 2]
    pitch = float(np.degrees(np.arctan2(-z[0], z[2])))
    yaw = float(np.degrees(np.arctan2(z[1], z[2])))
    x = R[:, 0]
    roll = float(np.degrees(np.arctan2(x[1], x[0])))
    return {"pitch_deg": pitch, "yaw_deg": yaw, "roll_deg": roll}


def cube_record(prim, UsdGeom, UsdPhysics):
    world = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T
    size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())
    scale = np.linalg.norm(world[:3, :3], axis=0)
    half = 0.5 * size * scale
    return {
        "path": str(prim.GetPath()),
        "center_m": world[:3, 3].tolist(),
        "half_m": half.tolist(),
        "axes": world[:3, :3].tolist(),
        "collision_api": bool(prim.HasAPI(UsdPhysics.CollisionAPI)),
        "contact_offset_m": None,
        "approximation": None,
    }


def corners_of(center, axes, half):
    signs = np.array([[x, y, z] for x in (-1.0, 1.0) for y in (-1.0, 1.0) for z in (-1.0, 1.0)])
    local = signs * half
    return center + local @ axes.T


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
    """Positive when the point is inside the opening, negative when outside. Millimetres."""
    if inside_opening(up, lat, bounds):
        dist_main = min(
            lat - bounds["lat_min"],
            bounds["lat_max"] - lat,
            up - bounds["main_up_min"],
            bounds["up_max"] - up,
        )
        dist_slot = min(
            lat - bounds["slot_lat_min"],
            bounds["slot_lat_max"] - lat,
            up - bounds["slot_up_min"],
            bounds["main_up_min"] - up,
        )
        # A point in the main cavity is also above the ledges. Use the cavity that contains it.
        if bounds["main_up_min"] <= up <= bounds["up_max"] and bounds["lat_min"] <= lat <= bounds["lat_max"]:
            return float(dist_main)
        return float(max(dist_main, dist_slot))
    # Outside: negative distance to the nearest opening region.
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


def nearest_lip(up, lat, bounds):
    edges = {
        "top_lip": abs(up - bounds["up_max"]),
        "main_bottom_or_ledge_top": abs(up - bounds["main_up_min"]),
        "left_lip": abs(lat - bounds["lat_max"]),
        "right_lip": abs(lat - bounds["lat_min"]),
        "slot_bottom": abs(up - bounds["slot_up_min"]),
        "ledge_left_inner": abs(lat - bounds["slot_lat_max"]),
        "ledge_right_inner": abs(lat - bounds["slot_lat_min"]),
    }
    name = min(edges, key=edges.get)
    return name, float(edges[name])


def box_corners_port(T_tip, part_in_tip, R_port, p_port):
    T_part = T_tip @ part_in_tip
    local = corners_of(np.zeros(3), np.eye(3), np.array([0.5, 0.5, 0.5]))
    world = (T_part[:3, :3] @ local.T).T + T_part[:3, 3]
    return np.array([R_port.T @ (p - p_port) for p in world]) * 1000.0


def nose_perimeter(port_pts, bounds):
    """Clearance of the nose rectangle, including edge samples.

    At first face contact the nose lies within a few hundredths of a millimetre
    of the jack face, and tilt is below 0.08 deg. The nose rectangle is the
    plug cross-section at the opening. A plane cut of the 22 mm body is not
    used: nose edges are nearly coplanar with the face, so that intersection
    is numerically unstable.
    """
    order = np.argsort(-port_pts[:, 2])
    nose = port_pts[order[:4]]
    depth_span = float(nose[:, 2].max() - nose[:, 2].min())
    centre = nose[:, :2].mean(axis=0)
    angles = np.arctan2(nose[:, 1] - centre[1], nose[:, 0] - centre[0])
    nose = nose[np.argsort(angles)]
    samples = []
    for i in range(4):
        a = nose[i]
        b = nose[(i + 1) % 4]
        for frac in (0.0, 0.25, 0.5, 0.75):
            samples.append(a + frac * (b - a))
    records = []
    for p in samples:
        up, lat = float(p[0]), float(p[1])
        records.append({
            "up_mm": up,
            "lat_mm": lat,
            "signed_clearance_mm": signed_clearance(up, lat, bounds),
            "inside_opening": inside_opening(up, lat, bounds),
        })
    return {
        "label": "COMPUTED nose-rectangle clearance from USD body corners",
        "nose_depth_span_mm": depth_span,
        "nose_depth_min_mm": float(nose[:, 2].min()),
        "nose_depth_max_mm": float(nose[:, 2].max()),
        "min_signed_clearance_mm": float(min(r["signed_clearance_mm"] for r in records)),
        "n_outside": int(sum(not r["inside_opening"] for r in records)),
        "samples": records,
    }


def roll_zero_pose(step, R_port):
    z = np.array(step["plug_axis_world"], float)
    z = z / np.linalg.norm(z)
    x_ref = R_port[:, 0]
    x = x_ref - z * np.dot(x_ref, z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array(step["tip_world_mm"]) / 1000.0
    return T


def loaded_points(step):
    rows = []
    for row in step["physx_contacts"].get("plug_fixture") or []:
        for pt in row["points"]:
            if pt["impulse_norm"] > 0 and pt["separation_m"] <= 5e-5:
                rows.append({
                    "collider0": row["collider0"],
                    "collider1": row["collider1"],
                    "position_m": pt["position_m"],
                    "normal": pt["normal"],
                    "impulse_norm": pt["impulse_norm"],
                    "separation_m": pt["separation_m"],
                    "port_mm": pt["class"]["port_mm"],
                })
    return rows


def main():
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from pxr import UsdGeom, UsdPhysics, PhysxSchema

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(8):
        app.update()
    stage = omni.usd.get_context().get_stage()

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    jack = {}
    for name in ("top", "bottom", "left", "right", "ledge_left", "ledge_right", "back"):
        prim = stage.GetPrimAtPath(f"/World/rj45_fixture/jack/{name}")
        rec = cube_record(prim, UsdGeom, UsdPhysics)
        api = PhysxSchema.PhysxCollisionAPI(prim) if prim.HasAPI(PhysxSchema.PhysxCollisionAPI) else None
        if api:
            rec["contact_offset_m"] = float(api.GetContactOffsetAttr().Get())
            rec["rest_offset_m"] = float(api.GetRestOffsetAttr().Get())
        mesh_api = UsdPhysics.MeshCollisionAPI(prim) if prim.HasAPI(UsdPhysics.MeshCollisionAPI) else None
        if mesh_api:
            rec["approximation"] = str(mesh_api.GetApproximationAttr().Get())
        jack[name] = rec

    plug = {}
    for name in ("body", "latch"):
        prim = stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{name}")
        rec = cube_record(prim, UsdGeom, UsdPhysics)
        api = PhysxSchema.PhysxCollisionAPI(prim) if prim.HasAPI(PhysxSchema.PhysxCollisionAPI) else None
        if api:
            rec["contact_offset_m"] = float(api.GetContactOffsetAttr().Get())
            rec["rest_offset_m"] = float(api.GetRestOffsetAttr().Get())
        mesh_api = UsdPhysics.MeshCollisionAPI(prim) if prim.HasAPI(UsdPhysics.MeshCollisionAPI) else None
        if mesh_api:
            rec["approximation"] = str(mesh_api.GetApproximationAttr().Get())
        plug[name] = rec

    tip = wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip"))
    tool = wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0"))
    port = wpose(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
    body = wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/body"))
    latch = wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/latch"))
    body_in_tip = np.linalg.inv(tip) @ body
    latch_in_tip = np.linalg.inv(tip) @ latch
    tip_in_tool = np.linalg.inv(tool) @ tip

    # Opening bounds in the authored port frame, from measured inner faces.
    port_R = port[:3, :3]
    port_p = port[:3, 3]

    def to_port(xyz):
        return port_R.T @ (np.asarray(xyz, float) - port_p)

    def inner_face(name, axis, sign):
        rec = jack[name]
        center = np.array(rec["center_m"])
        axes = np.array(rec["axes"])
        # axes columns are not necessarily unit; half already includes scale.
        half = np.array(rec["half_m"])
        # Move from centre toward the opening along the cube axis most aligned with the requested world axis.
        world_axis = np.zeros(3)
        world_axis[axis] = sign
        # cube local axis closest to world_axis
        dots = axes.T @ world_axis
        local = int(np.argmax(np.abs(dots)))
        direction = np.sign(dots[local]) * axes[:, local]
        direction = direction / np.linalg.norm(direction)
        face = center + direction * half[local]
        return to_port(face)

    top_inner = inner_face("top", 2, -1)
    left_inner = inner_face("left", 1, -1)
    right_inner = inner_face("right", 1, +1)
    ledge_top = inner_face("ledge_left", 2, +1)
    slot_bottom = inner_face("bottom", 2, +1)
    ledge_left_inner = inner_face("ledge_left", 1, -1)
    ledge_right_inner = inner_face("ledge_right", 1, +1)
    bounds = {
        "up_max": float(top_inner[0] * 1000.0),
        "main_up_min": float(ledge_top[0] * 1000.0),
        "slot_up_min": float(slot_bottom[0] * 1000.0),
        "lat_max": float(left_inner[1] * 1000.0),
        "lat_min": float(right_inner[1] * 1000.0),
        "slot_lat_max": float(ledge_left_inner[1] * 1000.0),
        "slot_lat_min": float(ledge_right_inner[1] * 1000.0),
        "source": "USD inner faces of jack collision cubes, expressed in the authored port frame",
    }

    urdf = Urdf(str(URDF_PATH))
    report = json.loads(REPORT.read_text())
    config = json.loads(CONFIG.read_text())
    trials = []
    for trial, row in zip(config["trials"], report["rows"]):
        if row["id"] not in Y_IDS:
            continue
        trace = json.loads((ROOT / row["trace"]).read_text())["trace"]
        contact = next(step for step in trace if loaded_points(step))
        prev = trace[contact["step"] - 2]
        port_origin = np.array(row["settle"]["port_origin_mm"]) / 1000.0
        # Zero jack rotation: port axes stay the authored axes, origin translates with the jack.
        R_port = port_R
        p_port = port_origin

        def pose_at(step):
            qd = {name: np.radians(val) for name, val in zip(ARM, step["joint_deg"])}
            T_tool = urdf.fk(qd, "tool0")
            T_tip = T_tool @ tip_in_tool
            tip_fk_mm = T_tip[:3, 3] * 1000.0
            tip_meas_mm = np.array(step["tip_world_mm"])
            # Use measured tip position and measured plug axis, with FK roll about that axis.
            z = np.array(step["plug_axis_world"], float)
            z = z / np.linalg.norm(z)
            x_fk = T_tip[:3, 0]
            x = x_fk - z * np.dot(x_fk, z)
            x = x / np.linalg.norm(x)
            y = np.cross(z, x)
            R = np.column_stack([x, y, z])
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = tip_meas_mm / 1000.0
            return T, {
                "tip_fk_world_mm": tip_fk_mm.tolist(),
                "tip_meas_world_mm": tip_meas_mm.tolist(),
                "tip_fk_vs_meas_mm": float(np.linalg.norm(tip_fk_mm - tip_meas_mm)),
                "plug_axis_fk_vs_meas_deg": axis_err_deg(T_tip[:3, 2], step["plug_axis_world"]),
                "tool_axis_fk_vs_meas_deg": axis_err_deg(T_tool[:3, 2], step["tool_axis_world"]),
            }

        def section(T_tip, part_in_tip, half_m):
            # Cube size is 1. The part transform already contains the measured scale.
            # half_m is kept only as a check against that scale.
            T_part = T_tip @ part_in_tip
            local_corners = corners_of(np.zeros(3), np.eye(3), np.array([0.5, 0.5, 0.5]))
            scale = np.linalg.norm(T_part[:3, :3], axis=0)
            if np.max(np.abs(scale - 2.0 * np.asarray(half_m))) > 1e-6:
                raise RuntimeError(f"cube scale mismatch: {scale} vs {half_m}")
            world = (T_part[:3, :3] @ local_corners.T).T + T_part[:3, 3]
            port_pts = np.array([R_port.T @ (p - p_port) for p in world]) * 1000.0
            # Leading face: four corners with the greatest port depth.
            order = np.argsort(-port_pts[:, 2])
            lead = port_pts[order[:4]]
            corners = []
            for pt in lead:
                up, lat, depth = [float(v) for v in pt]
                lip, lip_dist = nearest_lip(up, lat, bounds)
                corners.append({
                    "up_mm": up,
                    "lat_mm": lat,
                    "depth_mm": depth,
                    "inside_opening": inside_opening(up, lat, bounds),
                    "signed_clearance_mm": signed_clearance(up, lat, bounds),
                    "nearest_lip": lip,
                    "nearest_lip_distance_mm": lip_dist,
                })
            return {
                "min_signed_clearance_mm": min(c["signed_clearance_mm"] for c in corners),
                "max_depth_mm": max(c["depth_mm"] for c in corners),
                "min_depth_mm": min(c["depth_mm"] for c in corners),
                "corners": corners,
            }

        T_contact, check_contact = pose_at(contact)
        T_prev, check_prev = pose_at(prev)
        R_rel = R_port.T @ T_contact[:3, :3]
        body_half = np.array(plug["body"]["half_m"])
        latch_half = np.array(plug["latch"]["half_m"])
        contacts = loaded_points(contact)
        body_pts = box_corners_port(T_contact, body_in_tip, R_port, p_port)
        latch_pts = box_corners_port(T_contact, latch_in_tip, R_port, p_port)
        T_zero = roll_zero_pose(contact, R_port)
        zero_corners = section(T_zero, body_in_tip, body_half)
        logged_max = 0.0
        for header in contact["physx_contacts"].get("plug_fixture") or []:
            for pt in header["points"]:
                logged_max = max(logged_max, pt["impulse_norm"])
        matches = []
        lead = body_pts[np.argsort(-body_pts[:, 2])[:4]]
        for c in contacts:
            up, lat, depth = c["port_mm"]
            delta = lead[:, :2] - np.array([up, lat])
            idx = int(np.argmin(np.linalg.norm(delta, axis=1)))
            matches.append({
                "collider1": c["collider1"],
                "contact_up_mm": up,
                "contact_lat_mm": lat,
                "contact_depth_mm": depth,
                "nearest_leading_corner_up_mm": float(lead[idx, 0]),
                "nearest_leading_corner_lat_mm": float(lead[idx, 1]),
                "corner_distance_mm": float(np.linalg.norm(delta[idx])),
            })
        trials.append({
            "id": row["id"],
            "source_id": trial["source_id"],
            "jack_shift_mm": trial["jack_shift_mm"],
            "success": row["success"],
            "result_reason": row.get("reason"),
            "port_origin_mm": row["settle"]["port_origin_mm"],
            "first_loaded_step": contact["step"],
            "tip_mm": contact["tip_mm"],
            "tip_world_mm": contact["tip_world_mm"],
            "tilt_deg": contact["tilt_deg"],
            "penetration_mm": contact["penetration_mm"],
            "overlap": contact["overlap"],
            "pose_check": check_contact,
            "prev_step": prev["step"],
            "prev_tip_mm": prev["tip_mm"],
            "prev_pose_check": check_prev,
            "plug_rpy_port_deg": rpy_deg(R_rel),
            "plug_axes_port": R_rel.tolist(),
            "body_leading": section(T_contact, body_in_tip, body_half),
            "latch_leading": section(T_contact, latch_in_tip, latch_half),
            "prev_body_leading": section(T_prev, body_in_tip, body_half),
            "physx_loaded_contacts": contacts,
            "physx_pairs": sorted({
                tuple(sorted((c["collider0"], c["collider1"]))) for c in contacts
            }),
            "contact_log": {
                "n_headers": contact["physx_contacts"]["n_headers"],
                "stored_headers": len(contact["physx_contacts"].get("plug_fixture") or []),
                "n_plug_fixture_points": contact["physx_contacts"]["n_plug_fixture_points"],
                "max_impulse_norm": contact["physx_contacts"]["max_impulse_norm"],
                "stored_max_impulse_norm": logged_max,
                "stored_impulse_covers_step_max": bool(logged_max + 1e-8 >= contact["physx_contacts"]["max_impulse_norm"]),
            },
            "body_nose_perimeter": nose_perimeter(body_pts, bounds),
            "latch_crosses_face": bool(latch_pts[:, 2].min() <= 0.0 <= latch_pts[:, 2].max()),
            "latch_depth_range_mm": [float(latch_pts[:, 2].min()), float(latch_pts[:, 2].max())],
            "body_leading_roll_zero": zero_corners,
            "contact_corner_matches": matches,
            "joint_deg": contact["joint_deg"],
        })

    body_half_mm = np.array(plug["body"]["half_m"]) * 1000.0
    latch_half_mm = np.array(plug["latch"]["half_m"]) * 1000.0
    nominal = {
        "label": "COMPUTED from USD half-extents and USD opening bounds, aligned and centred",
        "body_half_up_mm": float(body_half_mm[0]),
        "body_half_lat_mm": float(body_half_mm[1]),
        "body_half_depth_mm": float(body_half_mm[2]),
        "latch_half_mm": latch_half_mm.tolist(),
        "side_clearance_mm": float(min(bounds["lat_max"] - body_half_mm[1], -bounds["lat_min"] - body_half_mm[1])),
        "vertical_clearance_mm": float(min(bounds["up_max"] - body_half_mm[0], -bounds["main_up_min"] - body_half_mm[0])),
        "aligned_body_corner_clearance_mm": None,
    }
    nominal["aligned_body_corner_clearance_mm"] = float(min(nominal["side_clearance_mm"], nominal["vertical_clearance_mm"]))

    out = {
        "label": "MEASUREMENT/COMPUTED: Phase 7 Y-only face-corner clearance from USD geometry and existing traces",
        "note": "No new insertion trial. Geometric clearance is not a PhysX contact force and is not the supervisor overlap.",
        "nominal_aligned_clearance": nominal,
        "scene": str(SCENE.relative_to(ROOT)),
        "authored_port_origin_m": port_p.tolist(),
        "authored_port_axes": port_R.tolist(),
        "tip_in_tool": tip_in_tool.tolist(),
        "body_in_tip": body_in_tip.tolist(),
        "latch_in_tip": latch_in_tip.tolist(),
        "jack_cubes": jack,
        "plug_cubes": plug,
        "opening_bounds_port_mm": bounds,
        "trials": trials,
    }
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    print("wrote", OUT)
    print("bounds", bounds)
    for t in trials:
        print(
            t["id"], "Y", t["jack_shift_mm"][1], "ok", t["success"],
            "step", t["first_loaded_step"],
            "body_clear", round(t["body_leading"]["min_signed_clearance_mm"], 4),
            "nose", round(t["body_nose_perimeter"]["min_signed_clearance_mm"], 4),
            "roll0", round(t["body_leading_roll_zero"]["min_signed_clearance_mm"], 4),
            "rpy", {k: round(v, 4) for k, v in t["plug_rpy_port_deg"].items()},
            "fk_err", round(t["pose_check"]["tip_fk_vs_meas_mm"], 4),
            "axis_err", round(t["pose_check"]["plug_axis_fk_vs_meas_deg"], 4),
        )
    app.close()


if __name__ == "__main__":
    main()
