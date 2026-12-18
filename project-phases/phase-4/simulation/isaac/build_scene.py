#!/usr/bin/env python3
"""Build the Phase 3 scene: table, unpowered RJ45 jack in a wall plate, and the robot holding a
plug on a cable stub (simulation geometry only; nothing is powered or wired).

Run with the Isaac Sim Python environment, after import_robot.py and scripts/rj45_fixture_design.py:
  ~/isaacsim-511-env/bin/python simulation/isaac/build_scene.py /tmp/rj45_arm.urdf

Writes simulation/isaac/usd/rj45_scene.usd (references rj45_arm.usd; gitignored) and
robot/reports/data/isaac_scene_check.json.

Frames added (URDF names are unchanged):
  tool0/plug_tip   plug front face centre, 18.48 mm along tool0 z (rear 4 mm of the plug in the jaws)
  rj45_port        jack opening centre on the face; z points into the jack (insertion direction)
The plug is rigidly part of tool0 (an ideal grasp). Slip, plug mass and cable stiffness are not modelled.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ARM_USD = ROOT / "simulation/isaac/usd/rj45_arm.usd"
SCENE_USD = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/isaac_scene_check.json"
ROBOT = "/World/rj45_arm"
CONTACT_OFFSET_M = 0.001
RIG = f"{ROBOT}/link_5/camera_rig"
CAMERA = f"{RIG}/imx219"
# Sony IMX219 active array 3280 x 2464 at 1.12 um (FACT, sensor datasheet): 3.6736 x 2.7597 mm.
SENSOR_MM = (3280 * 1.12e-3, 2464 * 1.12e-3)
LENS_DIAGONAL_FOV_DEG = 77.0  # ASSUMPTION: Waveshare IMX219-77; the user's lens variant is not identified
# DEFINITION (user request 2026-12-17): camera on the claw base (link_5), which does not move when
# the gripper opens. Optical centre in the tool0 frame (mm; x up at home, z = approach), aimed at a
# point between the plug tip (18.5) and the pre-insert port (43.5). Above every moving gripper part
# (x <= 14.4 mm over the full opening); the bracket stands on the rear block (servo housing).
CAMERA_EYE_TOOL0_MM = (38.0, 0.0, -90.0)
CAMERA_TARGET_TOOL0_MM = (0.0, 0.0, 25.0)
# Camera envelope in the camera frame (mm; the camera looks along -z, optical centre at the lens front):
# lens block and 25 x 24 board behind it.
CAMERA_BOX_MM = ((-12.5, 12.5), (-12.0, 12.0), (0.5, 16.0))
BRACKET_FOOT_TOOL0_MM = (24.0, 0.0, -130.0)  # top of the rear block (link_5 top x = 23.8 at z -138..-126)
WALL_M = 0.002
TABLE_SIZE_M = (0.6, 0.5, 0.02)
# ADR 0004 (DEFINITION): ArUco marker on the wall plate for the marker-baseline localizer. Visual only.
MARKER_DICT = "DICT_4X4_50"
MARKER_ID = 0
MARKER_SIZE_MM = 16.0
MARKER_ABOVE_PORT_MM = 22.0  # marker centre above the port centre, along rj45_port x
MARKER_PROUD_MM = 0.1


def marker_in_port():
    """Marker frame (OpenCV ArUco: origin at the centre, x right and y up as seen from the arm,
    z out of the plate toward the arm) in the rj45_port frame (x up, z into the jack)."""
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = (0, 1, 0), (1, 0, 0), (0, 0, -1)
    m[:3, 3] = (MARKER_ABOVE_PORT_MM / 1000.0, 0, -MARKER_PROUD_MM / 1000.0)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    args = ap.parse_args()
    design = json.loads(DESIGN.read_text())
    dim = {k: v["value"] / 1000.0 for k, v in design["dimensions_mm"].items()}
    ch = design["chosen"]
    face = np.array([ch["face_x_mm"], ch["y_mm"], ch["z_mm"]]) / 1000.0
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    grasp_len = design["grasp"]["grasp_length_mm"] / 1000.0

    sys.path.insert(0, str(ROOT / "scripts"))
    from check_fk import Urdf
    from ik_solver import TABLE_Z_MM

    u = Urdf(args.urdf)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateNew(str(SCENE_USD))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr().Set(9.81)

    from pxr import UsdLux

    UsdLux.DomeLight.Define(stage, "/World/lights/dome").CreateIntensityAttr().Set(800.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/lights/sun")
    sun.CreateIntensityAttr().Set(2500.0)
    sun.CreateAngleAttr().Set(1.0)
    UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(35.0, 0.0, 40.0))

    robot = stage.DefinePrim(ROBOT, "Xform")
    robot.GetReferences().AddReference("./rj45_arm.usd")

    def box(path, centre, size, color, collide=True):
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr().Set(1.0)
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(*map(float, centre)))
        xf.SetScale(Gf.Vec3f(*map(float, size)))
        cube.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
        if collide:
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            pc = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
            pc.CreateContactOffsetAttr().Set(CONTACT_OFFSET_M)
            pc.CreateRestOffsetAttr().Set(0.0)
        return cube

    table_top = TABLE_Z_MM / 1000.0
    box("/World/table", (-0.15, 0.0, table_top - TABLE_SIZE_M[2] / 2), TABLE_SIZE_M, (0.55, 0.45, 0.35))

    # Jack: cavity W x H with a latch slot on the bottom (latch down), plug stop at depth D.
    W, H = dim["jack_opening_width"], dim["jack_opening_height"]
    SW, SH = dim["jack_latch_slot_width"], dim["jack_latch_slot_height"]
    D, T = dim["insertion_depth"], WALL_M
    fx, fy, fz = face
    top, slot_bot = fz + H / 2, fz + H / 2 - SH
    cav_bot = fz - H / 2
    ox0, ox1 = fx - D - T, fx  # housing x span (into the jack is -X)
    cx, lx = 0.5 * (ox0 + ox1), ox1 - ox0
    grey = (0.85, 0.85, 0.82)
    UsdGeom.Xform.Define(stage, "/World/rj45_fixture")  # transformable as one body (Phase 4 randomization)
    jack = "/World/rj45_fixture/jack"
    box(f"{jack}/top", (cx, fy, top + T / 2), (lx, W + 2 * T, T), grey)
    box(f"{jack}/bottom", (cx, fy, slot_bot - T / 2), (lx, W + 2 * T, T), grey)
    box(f"{jack}/left", (cx, fy + W / 2 + T / 2, 0.5 * (top + slot_bot)), (lx, T, top - slot_bot), grey)
    box(f"{jack}/right", (cx, fy - W / 2 - T / 2, 0.5 * (top + slot_bot)), (lx, T, top - slot_bot), grey)
    side = (W - SW) / 2
    for s, sgn in (("ledge_left", 1), ("ledge_right", -1)):
        box(f"{jack}/{s}", (cx, fy + sgn * (SW / 2 + side / 2), 0.5 * (cav_bot + slot_bot)),
            (lx, side, cav_bot - slot_bot), grey)
    box(f"{jack}/back", (fx - D - T / 2, fy, 0.5 * (top + slot_bot)), (T, W, top - slot_bot), grey)

    # Wall plate around the jack, flush with the face, and a stand down to the table.
    PT, PW = dim["panel_thickness"], dim["panel_width"]
    p_top = top + T + dim["panel_height_above_jack"]
    p_bot = table_top
    plate = "/World/rj45_fixture/plate"
    white = (0.95, 0.95, 0.95)
    hx = fx - PT / 2
    hz0, hz1 = slot_bot - T, top + T
    hw = W / 2 + T
    box(f"{plate}/above", (hx, fy, 0.5 * (hz1 + p_top)), (PT, PW, p_top - hz1), white)
    box(f"{plate}/below", (hx, fy, 0.5 * (p_bot + hz0)), (PT, PW, hz0 - p_bot), white)
    for s, sgn in (("left", 1), ("right", -1)):
        box(f"{plate}/{s}", (hx, fy + sgn * 0.5 * (hw + PW / 2), 0.5 * (hz0 + hz1)),
            (PT, PW / 2 - hw, hz1 - hz0), white)
    box(f"{plate}/foot", (fx - 0.03, fy, table_top + 0.0025), (0.06, PW, 0.005), white)

    port = UsdGeom.Xform.Define(stage, "/World/rj45_fixture/rj45_port")
    rot_port = Gf.Rotation(Gf.Vec3d(0, 1, 0), -90.0)  # z -> -X, the insertion direction
    m = Gf.Matrix4d().SetRotate(rot_port) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*map(float, face)))
    port.AddTransformOp().Set(m)

    import cv2

    bits = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, MARKER_DICT)),
                                         MARKER_ID, 6)  # 4 x 4 bits + 1-cell black border, 1 px per cell
    cell = MARKER_SIZE_MM / 6 / 1000.0
    port_np = np.array(m).T
    mk = port_np @ marker_in_port()
    for r in range(6):
        for c in range(6):
            if bits[r, c] == 0:
                p = mk @ np.array([(c - 2.5) * cell, (2.5 - r) * cell, MARKER_PROUD_MM / 2000.0, 1.0])
                box(f"/World/rj45_fixture/marker/cell_{r}_{c}", p[:3], (MARKER_PROUD_MM / 1000.0, cell, cell),
                    (0.02, 0.02, 0.02), collide=False)

    # Plug under tool0, authored in the URDF tool0 frame (corrects any importer link-frame rotation).
    cache = UsdGeom.XformCache()
    tool_prim = stage.GetPrimAtPath(f"{ROBOT}/tool0")
    usd_tool = np.array(cache.GetLocalToWorldTransform(tool_prim)).T
    urdf_tool = u.fk({}, "tool0")
    fix = np.linalg.inv(usd_tool) @ urdf_tool  # URDF tool0 frame expressed in the USD tool0 prim
    held = UsdGeom.Xform.Define(stage, f"{ROBOT}/tool0/held_plug")
    held.AddTransformOp().Set(Gf.Matrix4d(*fix.T.flatten().tolist()))
    PWd, PH, PL = dim["plug_width"], dim["plug_body_height"], dim["plug_length"]
    LT = dim["plug_max_height"] - PH
    LW, LL = dim["latch_width"], dim["latch_length"]
    z0, z1 = -grasp_len, tip_off
    clear = (0.75, 0.85, 0.95)
    hp = f"{ROBOT}/tool0/held_plug"
    box(f"{hp}/body", (0, 0, 0.5 * (z0 + z1)), (PH, PWd, PL), clear)
    latch_front = z1 - 0.002  # ASSUMPTION: latch root 2 mm behind the plug nose
    box(f"{hp}/latch", (-(PH / 2 + LT / 2), 0, latch_front - LL / 2), (LT, LW, LL), clear)
    cable = UsdGeom.Cylinder.Define(stage, f"{hp}/cable")
    cable.CreateRadiusAttr().Set(dim["cable_diameter"] / 2)
    cable.CreateHeightAttr().Set(dim["cable_stub_length"])
    cable.CreateAxisAttr().Set("Z")
    UsdGeom.XformCommonAPI(cable).SetTranslate(Gf.Vec3d(0, 0, z0 - dim["cable_stub_length"] / 2))
    cable.CreateDisplayColorAttr().Set([Gf.Vec3f(0.1, 0.35, 0.8)])
    tip = UsdGeom.Xform.Define(stage, f"{hp}/plug_tip")
    UsdGeom.XformCommonAPI(tip).SetTranslate(Gf.Vec3d(0, 0, tip_off))

    cam_info = add_camera(stage, u.fk({}, "tool0"))

    grip_deg = float(design["grasp"]["gripper_joint_deg"])
    gj = stage.GetPrimAtPath(f"{ROBOT}/joints/gripper_joint")
    UsdPhysics.DriveAPI(gj, "angular").GetTargetPositionAttr().Set(grip_deg)
    js = PhysxSchema.JointStateAPI.Apply(gj, "angular") if hasattr(PhysxSchema, "JointStateAPI") else None
    if js is None:
        js = UsdPhysics.JointStateAPI.Apply(gj, "angular") if hasattr(UsdPhysics, "JointStateAPI") else None
    if js is not None:
        js.CreatePositionAttr().Set(grip_deg)

    stage.GetRootLayer().Save()

    # Static checks on the saved stage (no simulation stepping).
    cache = UsdGeom.XformCache()
    tip_w = np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(f"{hp}/plug_tip"))).T
    expect = urdf_tool @ np.array([0, 0, tip_off, 1.0])
    port_w = np.array(cache.GetLocalToWorldTransform(port.GetPrim())).T
    names = sorted(p.GetName() for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT))
                   if p.IsA(UsdPhysics.RevoluteJoint))
    urdf_rev = sorted(n for n, j in u.joints.items() if j["type"] == "revolute")
    out = {
        "scene": str(SCENE_USD.relative_to(ROOT)),
        "tool0_usd_vs_urdf_rotation_deg": float(np.degrees(np.arccos(np.clip((np.trace(fix[:3, :3]) - 1) / 2, -1, 1)))),
        "tool0_usd_vs_urdf_position_mm": float(np.linalg.norm(fix[:3, 3]) * 1000),
        "plug_tip_home_err_mm": float(np.linalg.norm(tip_w[:3, 3] - expect[:3]) * 1000),
        "port_position_mm": (port_w[:3, 3] * 1000).tolist(),
        "port_z_axis": port_w[:3, 2].tolist(),
        "revolute_joint_names_match_urdf": names == urdf_rev,
        "joint_6_present": any(n == "joint_6" for n in names),
        "clearance_per_side_mm": {"width": (W - PWd) / 2 * 1000, "height": (H - PH) / 2 * 1000},
        "gripper_target_deg": UsdPhysics.DriveAPI(gj, "angular").GetTargetPositionAttr().Get(),
        "gripper_initial_state_attrs": {a.GetName(): a.Get() for a in gj.GetAttributes() if a.GetName().startswith("state:")},
        "camera": cam_info,
        "fixture_powered": False,
        "marker": {"dictionary": MARKER_DICT, "id": MARKER_ID, "size_mm": MARKER_SIZE_MM,
                   "T_port_marker": marker_in_port().tolist(), "collision": False,
                   "label": "DEFINITION (ADR 0004)"},
        "contact_offset_m": CONTACT_OFFSET_M,
    }
    out["insertion_path_clearance"] = path_clearance(stage, u, design, hp)
    out["camera_clearance"] = camera_clearance(u, design)
    REPORT.write_text(json.dumps(out, indent=1))
    app.close()


def camera_in_tool0():
    """Camera pose (4x4, metres) in the URDF tool0 frame. USD cameras look along -z with +y up;
    image up is tool0 +x (world up at home)."""
    eye = np.array(CAMERA_EYE_TOOL0_MM) / 1000.0
    target = np.array(CAMERA_TARGET_TOOL0_MM) / 1000.0
    zc = (eye - target) / np.linalg.norm(eye - target)
    xc = np.cross([1.0, 0, 0], zc)
    xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = xc, yc, zc, eye
    return m


def camera_box_in_tool0():
    """4x4 transform taking the unit cube to the camera envelope, in the tool0 frame."""
    lo = np.array([a for a, _ in CAMERA_BOX_MM]) / 1000.0
    hi = np.array([b for _, b in CAMERA_BOX_MM]) / 1000.0
    return camera_in_tool0() @ _translate(*(0.5 * (lo + hi))) @ np.diag([*(hi - lo), 1.0])


def add_camera(stage, urdf_tool0_home):
    """Pinhole IMX219 camera and a visual bracket under link_5, placed via the URDF tool0 frame."""
    import math
    from pxr import Gf, UsdGeom

    gf = lambda a: Gf.Matrix4d(*a.T.flatten().tolist())
    link5 = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(f"{ROBOT}/link_5"))).T
    to_link5 = np.linalg.inv(link5) @ urdf_tool0_home  # tool0 frame -> link_5 prim frame (at home)
    m = camera_in_tool0()

    diag = math.hypot(*SENSOR_MM)
    focal = diag / 2 / math.tan(math.radians(LENS_DIAGONAL_FOV_DEG) / 2)
    UsdGeom.Xform.Define(stage, RIG)
    cam = UsdGeom.Camera.Define(stage, CAMERA)
    cam.AddTransformOp().Set(gf(to_link5 @ m))
    cam.CreateFocalLengthAttr().Set(focal)
    cam.CreateHorizontalApertureAttr().Set(SENSOR_MM[0])
    cam.CreateVerticalApertureAttr().Set(SENSOR_MM[1])
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.005, 10.0))

    def visual_box(path, tf, color):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr().Set(1.0)
        c.AddTransformOp().Set(gf(to_link5 @ tf))
        c.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])

    visual_box(f"{RIG}/board", camera_box_in_tool0(), (0.05, 0.05, 0.05))
    foot = np.array(BRACKET_FOOT_TOOL0_MM) / 1000.0
    top = m[:3, 3] + m[:3, 2] * CAMERA_BOX_MM[2][1] / 1000.0
    axis = top - foot
    length = np.linalg.norm(axis)
    a = axis / length
    b = np.cross([0, 1.0, 0], a)
    b /= np.linalg.norm(b)
    beam = np.eye(4)
    beam[:3, 0], beam[:3, 1], beam[:3, 2], beam[:3, 3] = b, np.cross(a, b), a, 0.5 * (foot + top)
    visual_box(f"{RIG}/bracket", beam @ np.diag([0.006, 0.012, length, 1.0]), (0.9, 0.5, 0.1))

    hfov = 2 * math.degrees(math.atan(SENSOR_MM[0] / 2 / focal))
    vfov = 2 * math.degrees(math.atan(SENSOR_MM[1] / 2 / focal))
    return {"prim": CAMERA, "model": "pinhole (no lens distortion)", "sensor_mm": SENSOR_MM,
            "diagonal_fov_deg": LENS_DIAGONAL_FOV_DEG, "fov_label": "ASSUMPTION (IMX219-77)",
            "focal_length_mm": focal, "hfov_deg": hfov, "vfov_deg": vfov,
            "eye_tool0_mm": list(CAMERA_EYE_TOOL0_MM), "target_tool0_mm": list(CAMERA_TARGET_TOOL0_MM),
            "tilt_down_deg": float(np.degrees(np.arctan2(CAMERA_EYE_TOOL0_MM[0] - CAMERA_TARGET_TOOL0_MM[0],
                                                         CAMERA_TARGET_TOOL0_MM[2] - CAMERA_EYE_TOOL0_MM[2]))),
            "distance_to_target_mm": float(np.linalg.norm(np.subtract(CAMERA_EYE_TOOL0_MM, CAMERA_TARGET_TOOL0_MM))),
            "bracket_foot_tool0_mm": list(BRACKET_FOOT_TOOL0_MM), "bracket_length_mm": float(length * 1000),
            "placement": "DEFINITION: on the claw base (link_5), eye-in-hand; does not move with the jaws",
            "mass": "camera + bracket not added to link_5 (ASSUMPTION: about 8 g, under 5% of SG90 stall at 0.1 m)"}


def _translate(x, y, z):
    t = np.eye(4)
    t[:3, 3] = (x, y, z)
    return t


def camera_clearance(u, design):
    """Vertex distance (mm) from robot meshes to the camera envelope: moving gripper parts over the
    full opening range, and link_4 over the full joint_5 range (both relative to tool0)."""
    from stl_geometry_audit import read_stl

    mesh_dir = ROOT / "ros2_ws/src/rj45_arm_description/meshes"
    inv_cam = np.linalg.inv(camera_in_tool0())
    lo = np.array([a for a, _ in CAMERA_BOX_MM]) / 1000.0
    hi = np.array([b for _, b in CAMERA_BOX_MM]) / 1000.0

    def gap(q, names):
        inv_tool = np.linalg.inv(u.fk(q, "tool0"))
        best = (1e9, None)
        for n in names:
            v = read_stl(mesh_dir / f"{n}.stl").reshape(-1, 3)
            t = inv_cam @ inv_tool @ u.fk(q, n)
            p = v @ t[:3, :3].T + t[:3, 3]
            d = np.linalg.norm(np.maximum(np.maximum(lo - p, p - hi), 0), axis=1)
            d[((p > lo) & (p < hi)).all(1)] = -1e-3
            if d.min() < best[0]:
                best = (float(d.min()), n)
        return best

    moving = ["gripper_gear_1", "gripper_gear_2", "gripper_bar_1", "gripper_bar_2",
              "gripper_finger_1", "gripper_finger_2", "link_5"]
    g_lo, g_hi = u.joints["gripper_joint"]["limit"]
    grip = min((gap({"gripper_joint": g}, moving) for g in np.linspace(g_lo, g_hi, 12)), key=lambda r: r[0])
    j_lo, j_hi = u.joints["joint_5"]["limit"]
    wrist = min(((*gap({"joint_5": j}, ["link_4", "link_3"]), float(np.degrees(j)))
                 for j in np.linspace(j_lo, j_hi, 19)), key=lambda r: r[0])
    return {"gripper_parts_and_claw_base_min_mm": grip[0] * 1000, "closest_gripper_part": grip[1],
            "wrist_links_min_mm": wrist[0] * 1000, "closest_wrist_link": wrist[1], "at_joint_5_deg": wrist[2],
            "note": "camera envelope only; the bracket is visual and its real shape is a later hardware design"}


def aabb_gap(a, b):
    """Separation (m) between two axis-aligned boxes (min, max); negative = overlap depth."""
    sep = np.maximum(a[0] - b[1], b[0] - a[1])
    return float(sep.max()) if (sep > 0).any() else float(sep.max())


def path_clearance(stage, u, design, hp):
    """Kinematic check along the IK insertion path from rj45_fixture_design.py (no physics):
    the plug's box against every fixture box, and robot mesh vertices against the fixture.
    Robot meshes are tested by vertex, so thin edges between vertices are not covered."""
    from pxr import Usd, UsdGeom
    from stl_geometry_audit import read_stl

    cache = UsdGeom.XformCache()
    boxes = {}
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture")):
        if p.IsA(UsdGeom.Cube):
            r = UsdGeom.Cube(p).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            boxes[str(p.GetPath())] = (np.array(r.GetMin()), np.array(r.GetMax()))
    tool = stage.GetPrimAtPath(f"{ROBOT}/tool0")
    tool_w = np.array(cache.GetLocalToWorldTransform(tool)).T
    plug_parts = {}
    for name in ("body", "latch"):
        prim = stage.GetPrimAtPath(f"{hp}/{name}")
        local = np.array(cache.GetLocalToWorldTransform(prim)).T
        corners = np.array([[x, y, z, 1] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
        plug_parts[name] = np.linalg.inv(tool_w) @ local @ corners.T  # corners in the USD tool0 frame
    urdf_tool0_home = u.fk({}, "tool0")
    usd_from_urdf = np.linalg.inv(tool_w) @ urdf_tool0_home

    mesh_dir = ROOT / "ros2_ws/src/rj45_arm_description/meshes"
    links = [n for n in u.links if n not in ("base_link", "tool0") and (mesh_dir / f"{n}.stl").exists()]
    verts = {n: read_stl(mesh_dir / f"{n}.stl").reshape(-1, 3)[::3] for n in links}
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    rows = []
    arm = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
    for s, qd in zip(design["chosen"]["path_s_mm"], design["chosen"]["path_q_deg"]):
        q = dict(zip(arm, np.radians(qd)))
        q["gripper_joint"] = grip
        t_tool = u.fk(q, "tool0") @ np.linalg.inv(usd_from_urdf)
        plug_gap = 1e9
        for pts in plug_parts.values():
            w = (t_tool @ pts)[:3].T
            pb = (w.min(0), w.max(0))
            plug_gap = min(plug_gap, min(aabb_gap(pb, b) for b in boxes.values()))
        cw = (u.fk(q, "tool0") @ camera_box_in_tool0() @ corners.T)[:3].T
        cam_gap = min(aabb_gap((cw.min(0), cw.max(0)), b) for b in boxes.values())
        robot_gap, closest = 1e9, None
        for n, v in verts.items():
            t = u.fk(q, n)
            w = v @ t[:3, :3].T + t[:3, 3]
            for b in boxes.values():
                d = np.maximum(np.maximum(b[0] - w, w - b[1]), 0)
                inside = ((w > b[0]) & (w < b[1])).all(1)
                dist = np.where(inside, -1.0, np.linalg.norm(d, axis=1))
                if dist.min() < robot_gap:
                    robot_gap, closest = float(dist.min()), n
        rows.append({"s_mm": s, "plug_gap_mm": plug_gap * 1000, "robot_gap_mm": robot_gap * 1000,
                     "closest_link": closest, "camera_gap_mm": cam_gap * 1000})
    return {"rows": rows,
            "min_camera_gap_mm": min(r["camera_gap_mm"] for r in rows),
            "min_plug_gap_mm": min(r["plug_gap_mm"] for r in rows),
            "min_robot_gap_mm": min(r["robot_gap_mm"] for r in rows),
            "note": "s = plug tip depth past the jack face (negative = outside). Vertex test for robot meshes "
                    "(every 3rd vertex); -1000 mm means a vertex inside a fixture box."}


if __name__ == "__main__":
    main()
