#!/usr/bin/env python3
"""Phase 4 step 3: synthetic gripper-camera dataset with exact poses (simulation only).

Each sample: the jack fixture (jack, plate, marker) is displaced from its nominal pose; the plug
sits slightly off in the jaws; the camera mount carries a small calibration residual; lights and
colours vary. The arm is placed (positions set, gravity off, no controller) on the approach line
toward the NOMINAL port, as it would aim from a prior, at a random distance. Labels give the true
poses and the 2D keypoints with a depth-tested visibility flag. About 8 % of samples have no jack.

  ~/isaacsim-511-env/bin/python simulation/isaac/generate_dataset.py <urdf> --preview
  ~/isaacsim-511-env/bin/python simulation/isaac/generate_dataset.py <urdf>
Writes simulation/isaac/output/dataset/<split>/*.png + labels.jsonl (gitignored) and
robot/reports/data/dataset_summary.json.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation/isaac"))
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
OUT = ROOT / "simulation/isaac/output/dataset"
SUMMARY = ROOT / "robot/reports/data/dataset_summary.json"
RESOLUTION = (640, 480)
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
SPLITS = {"train": (1200, 1000), "val": (200, 2000), "test": (300, 3000)}  # count, seed

# Randomization (ADR 0004 section 4)
JACK_SHIFT_MM = (5.0, 10.0, 10.0)  # +- along base x (depth), y, z
JACK_ROT_DEG = (2.0, 5.0, 5.0)  # +- about the port's own z (roll in the wall), world z (yaw), world y (pitch)
GRASP_SHIFT_MM = (1.0, 0.3, 2.0)  # +- in tool0 x (up in the jaws), y (jaw axis), z (along the plug)
GRASP_ROT_DEG = (3.0, 3.0, 5.0)  # +- about tool0 x, y, z (roll in the jaws)
CAMERA_SHIFT_MM, CAMERA_ROT_DEG = 1.0, 1.0
APPROACH_S_MM = (-45.0, -6.0)  # plug tip distance past the nominal jack face (negative = outside)
AIM_OFFSET_MM, AIM_TILT_DEG = 3.0, 3.0  # where the arm aims, around the nominal approach line
MIN_TIP_CLEAR_MM = 2.0  # reject views with the tip closer than this to the actual face
NEGATIVE_FRACTION = 0.08
RENDER_STEPS = 8
OCCLUSION_TOL_M = 0.002


def rot(axis, deg):
    a = np.radians(deg)
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k
    return m


def trans(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


def keypoints_local(dim, tip_off_m):
    """Named 3D points (metres) in their own frames: port opening corners on the face (port
    frame), marker corners in ArUco order TL, TR, BR, BL (marker frame), plug nose corners and
    centre (plug_tip frame; x up, y jaw axis)."""
    w, h = dim["jack_opening_width"] / 2, dim["jack_opening_height"] / 2
    pw, ph = dim["plug_width"] / 2, dim["plug_body_height"] / 2
    import build_scene as bs
    s = bs.MARKER_SIZE_MM / 2000.0
    return {
        "port": {"port_centre": (0, 0, 0), "port_tl": (h, -w, 0), "port_tr": (h, w, 0),
                 "port_br": (-h, w, 0), "port_bl": (-h, -w, 0)},
        "marker": {"marker_tl": (-s, s, 0), "marker_tr": (s, s, 0), "marker_br": (s, -s, 0), "marker_bl": (-s, -s, 0)},
        "plug": {"plug_centre": (0, 0, 0), "plug_tl": (ph, -pw, 0), "plug_tr": (ph, pw, 0),
                 "plug_br": (-ph, pw, 0), "plug_bl": (-ph, -pw, 0)},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("--preview", action="store_true", help="a few nominal views with keypoints drawn")
    ap.add_argument("--scale", type=float, default=1.0, help="multiply split sizes (quick runs)")
    args = ap.parse_args()

    import build_scene as bs
    from ik_solver import ArmIk

    design = json.loads(DESIGN.read_text())
    scene_info = json.loads(SCENE_CHECK.read_text())
    cam_info = scene_info["camera"]
    dim = {k: v["value"] / 1000.0 for k, v in design["dimensions_mm"].items()}
    ch = design["chosen"]
    face = np.array([ch["face_x_mm"], ch["y_mm"], ch["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    q_pre = np.radians(ch["path_q_deg"][0])
    ik = ArmIk(args.urdf)
    T_port_marker = bs.marker_in_port()
    kp_local = keypoints_local(dim, tip_off)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import cv2
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera
    from PIL import Image, ImageDraw
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics
    from scipy.spatial.transform import Rotation

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    gf = lambda a: Gf.Matrix4d(*np.asarray(a).T.flatten().tolist())
    npm = lambda prim: np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T

    # Kinematic views only. Anything moved per sample lives outside the robot articulation (editing
    # prims under its links makes PhysX rebuild it mid-run): a visual copy of the held plug and a
    # free render camera, both placed from FK. The fixture loses its colliders (nothing touches it).
    from pxr import PhysxSchema, Sdf

    def strip_physics(root):
        for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
            for api in (UsdPhysics.CollisionAPI, PhysxSchema.PhysxCollisionAPI):
                if p.HasAPI(api):
                    p.RemoveAPI(api)

    strip_physics("/World/rj45_fixture")
    strip_physics("/World/table")
    layer = stage.GetRootLayer()
    Sdf.CopySpec(layer, "/World/rj45_arm/tool0/held_plug", layer, "/World/dataset_plug")
    strip_physics("/World/dataset_plug")
    plug = stage.GetPrimAtPath("/World/dataset_plug")
    plug_op = UsdGeom.Xformable(plug).GetOrderedXformOps()[0]
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).MakeInvisible()
    src = UsdGeom.Camera(stage.GetPrimAtPath(cam_info["prim"]))
    dcam = UsdGeom.Camera.Define(stage, "/World/dataset_camera")
    for a in ("FocalLength", "HorizontalAperture", "VerticalAperture", "ClippingRange"):
        getattr(dcam, f"Create{a}Attr")().Set(getattr(src, f"Get{a}Attr")().Get())
    from calibrate_camera import camera_optical_in_link5
    T_link5_cam = camera_optical_in_link5(ik.u)

    fixture = stage.GetPrimAtPath("/World/rj45_fixture")
    fix_op = UsdGeom.Xformable(fixture).AddTransformOp()
    dome = UsdLux.DomeLight(stage.GetPrimAtPath("/World/lights/dome"))
    sun = UsdLux.DistantLight(stage.GetPrimAtPath("/World/lights/sun"))
    sun_xf = UsdGeom.XformCommonAPI(sun)
    plate_prims = [p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture/plate")) if p.IsA(UsdGeom.Cube)]
    jack_prims = [p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture/jack")) if p.IsA(UsdGeom.Cube)]
    table = UsdGeom.Cube(stage.GetPrimAtPath("/World/table"))

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(0.0)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    cam = Camera(prim_path="/World/dataset_camera", resolution=RESOLUTION)
    world.reset()
    cam.initialize()
    cam.add_distance_to_image_plane_to_frame()
    dofs = list(art.dof_names)
    arm_idx = [dofs.index(n) for n in ARM]
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    K_true = np.asarray(cam.get_intrinsics_matrix(), float) - np.array([[0, 0, 0.5], [0, 0, 0.5], [0, 0, 0]])
    flip = np.diag([1.0, -1.0, -1.0, 1.0])
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    tip_prim = stage.GetPrimAtPath("/World/dataset_plug/plug_tip")
    pose = {"T_grasp": np.eye(4), "T_cam": np.eye(4)}

    def place(q):
        """Hold the arm at q (targets = q), then put the plug copy and the render camera on the
        read-back pose and render without stepping physics."""
        full = np.zeros(len(dofs))
        full[arm_idx] = q
        full[dofs.index("gripper_joint")] = grip
        art.apply_action(ArticulationAction(joint_positions=full))
        for _ in range(4):
            art.set_joint_positions(full)
            art.set_joint_velocities(np.zeros(len(dofs)))
            world.step(render=False)
        q_act = np.asarray(art.get_joint_positions())[arm_idx]
        qd = dict(zip(ARM, q_act))
        plug_op.Set(gf(ik.u.fk(qd, "tool0") @ trans((0, 0, tip_off)) @ pose["T_grasp"] @ trans((0, 0, -tip_off))))
        cw = ik.u.fk(qd, "link_5") @ T_link5_cam @ pose["T_cam"]
        qx, qy, qz, qw = Rotation.from_matrix(cw[:3, :3]).as_quat()
        cam.set_world_pose(cw[:3, 3], np.array([qw, qx, qy, qz]), camera_axes="ros")
        full[arm_idx] = q_act  # hold exactly where FK placed the camera and plug
        art.apply_action(ArticulationAction(joint_positions=full))
        for _ in range(RENDER_STEPS):
            art.set_joint_positions(full)
            art.set_joint_velocities(np.zeros(len(dofs)))
            world.step(render=True)
        return q_act

    def arm_view(rng, s_mm, nominal=False):
        """IK pose aiming at the nominal port: tip s_mm past the face along the approach."""
        if nominal:
            off, z = np.zeros(3), approach
        else:
            off = rng.uniform(-1, 1, 3) * AIM_OFFSET_MM / 1000.0
            off -= (off @ approach) * approach
            tilt = rot(np.cross(approach, rng.normal(size=3)), rng.uniform(0, AIM_TILT_DEG))
            z = tilt[:3, :3] @ approach
        tip = face + off + approach * s_mm / 1000.0
        sol = ik.solve(tip - tip_off * z, z, q0=q_pre, restarts=4)
        return None if sol is None else sol["q"]

    def randomize(rng, nominal=False):
        r = {}
        if nominal:
            T_fix, T_grasp, T_cam = np.eye(4), np.eye(4), np.eye(4)
        else:
            d = rng.uniform(-1, 1, 3) * JACK_SHIFT_MM / 1000.0
            a = rng.uniform(-1, 1, 3) * JACK_ROT_DEG
            R = rot((0, 0, 1), a[1]) @ rot((0, 1, 0), a[2]) @ rot(-approach, a[0])
            T_fix = trans(face + d) @ R @ trans(-face)
            gd = rng.uniform(-1, 1, 3) * GRASP_SHIFT_MM / 1000.0
            ga = rng.uniform(-1, 1, 3) * GRASP_ROT_DEG
            T_grasp = trans(gd) @ rot((1, 0, 0), ga[0]) @ rot((0, 1, 0), ga[1]) @ rot((0, 0, 1), ga[2])
            ca = rng.normal(size=3)
            T_cam = trans(rng.uniform(-1, 1, 3) * CAMERA_SHIFT_MM / 1000.0) @ rot(ca, rng.uniform(0, CAMERA_ROT_DEG))
            r.update(jack_shift_mm=(d * 1000).tolist(), jack_rot_deg=a.tolist(), grasp_shift_mm=(gd * 1000).tolist(),
                     grasp_rot_deg=ga.tolist())
        fix_op.Set(gf(T_fix))
        pose["T_grasp"], pose["T_cam"] = T_grasp, T_cam  # applied in place(); grasp is about the plug tip
        if nominal:
            dome.GetIntensityAttr().Set(800.0)
            sun.GetIntensityAttr().Set(2500.0)
            sun_xf.SetRotate(Gf.Vec3f(35.0, 0.0, 40.0))
            plate_c, jack_c, table_c = (0.95,) * 3, (0.85, 0.85, 0.82), (0.55, 0.45, 0.35)
        else:
            dome.GetIntensityAttr().Set(float(rng.uniform(300, 1500)))
            sun.GetIntensityAttr().Set(float(rng.uniform(500, 4000)))
            sun_xf.SetRotate(Gf.Vec3f(float(rng.uniform(10, 80)), 0.0, float(rng.uniform(-180, 180))))
            g = rng.uniform(0.6, 1.0)
            plate_c = tuple(np.clip(g + rng.uniform(-0.05, 0.05, 3), 0, 1))
            jack_c = tuple(np.clip(rng.uniform(0.55, 0.95) + rng.uniform(-0.04, 0.04, 3), 0, 1))
            table_c = tuple(rng.uniform(0.2, 0.8, 3))
            r.update(dome=float(dome.GetIntensityAttr().Get()), sun=float(sun.GetIntensityAttr().Get()))
        for p in plate_prims:
            UsdGeom.Cube(p).GetDisplayColorAttr().Set([Gf.Vec3f(*map(float, plate_c))])
        for p in jack_prims:
            UsdGeom.Cube(p).GetDisplayColorAttr().Set([Gf.Vec3f(*map(float, jack_c))])
        table.GetDisplayColorAttr().Set([Gf.Vec3f(*map(float, table_c))])
        return r

    def label(q_act, negative):
        cam_w = npm(stage.GetPrimAtPath("/World/dataset_camera")) @ flip
        port_w, tip_w = npm(port_prim), npm(tip_prim)
        frames = {"port": port_w, "marker": port_w @ T_port_marker, "plug": tip_w}
        depth = np.asarray(cam.get_current_frame()["distance_to_image_plane"])
        inv = np.linalg.inv(cam_w)
        kps = {}
        for group, pts in kp_local.items():
            if negative and group != "plug":
                continue
            for name, p in pts.items():
                pc = inv @ frames[group] @ np.array([*p, 1.0])
                uv = K_true @ pc[:3]
                u, v = uv[:2] / uv[2]
                inside = 0 <= u < RESOLUTION[0] - 0.5 and 0 <= v < RESOLUTION[1] - 0.5
                d = float(depth[int(round(v)), int(round(u))]) if inside else None
                kps[name] = {"uv": [float(u), float(v)], "z_m": float(pc[2]), "in_image": bool(inside),
                             "visible": bool(inside and d is not None and np.isfinite(d) and d > pc[2] - OCCLUSION_TOL_M)}
        T_base_link5 = ik.u.fk(dict(zip(ARM, q_act)), "link_5")
        tool_w = ik.u.fk(dict(zip(ARM, q_act)), "tool0")
        tip_in_port = np.linalg.inv(port_w) @ tip_w[:, 3]
        return {"q_rad": q_act.tolist(), "gripper_rad": float(grip), "negative": negative,
                "T_base_camera_optical": cam_w.tolist(), "T_base_link5": T_base_link5.tolist(),
                "T_base_port": None if negative else port_w.tolist(),
                "T_tool0_plug_tip": (np.linalg.inv(tool_w) @ tip_w).tolist(),
                "T_camera_port": None if negative else (inv @ port_w).tolist(),
                "T_camera_plug_tip": (inv @ tip_w).tolist(),
                "tip_in_port_mm": None if negative else (tip_in_port[:3] * 1000).tolist(),
                "keypoints": kps}

    def draw(img, lab, path):
        d = ImageDraw.Draw(img)
        for name, k in lab["keypoints"].items():
            u, v = k["uv"]
            col = (255, 40, 40) if name.startswith("port") else (40, 180, 255) if name.startswith("marker") else (40, 200, 40)
            if not k["visible"]:
                col = (150, 150, 150)
            d.ellipse([u - 3, v - 3, u + 3, v + 3], outline=col, width=2)
        img.save(path)

    if args.preview:
        out = OUT / "preview"
        out.mkdir(parents=True, exist_ok=True)
        rng = np.random.default_rng(0)
        res = []
        detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, bs.MARKER_DICT)))
        cases = [("nominal", s, True) for s in (-45, -25, -12, -6, -2)] + [("random", -25, False)] * 4 + \
                [("random", -6, False)] * 4
        for k, (kind, s, nom) in enumerate(cases):
            randomize(rng, nominal=nom)
            q = None
            while q is None:
                q = arm_view(rng, s, nominal=nom)
            q_act = place(q)
            lab = label(q_act, False)
            rgb = np.asarray(cam.get_rgba())[:, :, :3].astype(np.uint8)
            corners, ids, _ = detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
            vis = {g: sum(lab["keypoints"][n]["visible"] for n in kp_local[g]) for g in kp_local}
            res.append({"case": kind, "s_mm": s, "tip_in_port_mm": lab["tip_in_port_mm"], "visible": vis,
                        "aruco_detected": ids is not None and bool((ids == bs.MARKER_ID).any())})
            draw(Image.fromarray(rgb), lab, out / f"preview_{k:02d}_{kind}_s{s}.png")
            print(res[-1], flush=True)
        (out / "preview.json").write_text(json.dumps(res, indent=1))
        app.close()
        return

    summary = {"label": "Synthetic dataset (simulation); poses exact from Isaac prims", "resolution": RESOLUTION,
               "K_true_opencv": K_true.tolist(), "randomization": {
                   "jack_shift_mm": JACK_SHIFT_MM, "jack_rot_deg": JACK_ROT_DEG, "grasp_shift_mm": GRASP_SHIFT_MM,
                   "grasp_rot_deg": GRASP_ROT_DEG, "camera_shift_mm": CAMERA_SHIFT_MM, "camera_rot_deg": CAMERA_ROT_DEG,
                   "approach_s_mm": APPROACH_S_MM, "aim_offset_mm": AIM_OFFSET_MM, "aim_tilt_deg": AIM_TILT_DEG,
                   "negative_fraction": NEGATIVE_FRACTION},
               "T_port_marker": T_port_marker.tolist(), "splits": {}}
    t0 = time.time()
    for split, (n, seed) in SPLITS.items():
        n = max(1, int(round(n * args.scale)))
        rng = np.random.default_rng(seed)
        d = OUT / split
        d.mkdir(parents=True, exist_ok=True)
        stats = {"n": 0, "negatives": 0, "ik_fail": 0, "too_close": 0, "port_centre_visible": 0, "marker_all_visible": 0,
                 "plug_centre_visible": 0}
        with open(d / "labels.jsonl", "w") as f:
            while stats["n"] < n:
                negative = bool(rng.random() < NEGATIVE_FRACTION)
                rnd = randomize(rng)
                UsdGeom.Imageable(fixture).MakeInvisible() if negative else UsdGeom.Imageable(fixture).MakeVisible()
                s = float(rng.uniform(*APPROACH_S_MM))
                q = arm_view(rng, s)
                if q is None:
                    stats["ik_fail"] += 1
                    continue
                q_act = place(q)
                lab = label(q_act, negative)
                if not negative and lab["tip_in_port_mm"][2] > -MIN_TIP_CLEAR_MM:
                    stats["too_close"] += 1
                    continue
                name = f"{split}_{stats['n']:05d}.png"
                Image.fromarray(np.asarray(cam.get_rgba())[:, :, :3].astype(np.uint8)).save(d / name)
                f.write(json.dumps({"image": name, "split": split, "seed": seed, "s_mm_nominal": s, **rnd, **lab}) + "\n")
                stats["n"] += 1
                stats["negatives"] += negative
                kp = lab["keypoints"]
                if not negative:
                    stats["port_centre_visible"] += kp["port_centre"]["visible"]
                    stats["marker_all_visible"] += all(kp[m]["visible"] for m in kp_local["marker"])
                stats["plug_centre_visible"] += kp["plug_centre"]["visible"]
                if stats["n"] % 100 == 0:
                    print(f"{split} {stats['n']}/{n}  {time.time() - t0:.0f} s", flush=True)
        summary["splits"][split] = stats
    summary["seconds"] = time.time() - t0
    SUMMARY.write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary["splits"], indent=1), flush=True)
    app.close()


if __name__ == "__main__":
    main()
