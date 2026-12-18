#!/usr/bin/env python3
"""Phase 4 step 2: calibrate the gripper camera in simulation and compare with the known values.

A planar checkerboard (10 x 7 squares, 9 mm) stands where the jack is (the fixture is hidden). The
arm is placed at varied poses around pre-insert (positions set, gravity off, no controller) and
the gripper camera renders each view. OpenCV then estimates:
  intrinsics  calibrateCamera on the detected corners
  hand-eye    calibrateHandEye (eye-in-hand): camera_optical in link_5, from URDF FK + board poses
Both are compared with the simulated camera (ADR 0004). Held-out views check the end result:
where the board is in base_link, computed from FK + hand-eye + PnP, against the true board.

  ~/isaacsim-511-env/bin/python simulation/isaac/calibrate_camera.py /tmp/rj45_arm.urdf
Writes robot/reports/data/camera_calibration_sim.json, images in simulation/isaac/output/calibration/.
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation/isaac"))
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
REPORT = ROOT / "robot/reports/data/camera_calibration_sim.json"
OUT = ROOT / "simulation/isaac/output/calibration"
RESOLUTION = (640, 480)
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]

INNER = (9, 6)  # inner corners (columns, rows); odd x even so the board has no 180-degree symmetry
SQUARE_M = 0.009
BOARD_X_M = -0.330  # board front face; jack face is at -0.310
BOARD_CENTRE_YZ_M = (-0.005, 0.100)
TILE_M = 0.0002  # black squares stand this far proud of the white backing

N_CALIB, N_HOLDOUT = 24, 8
JOINT_SPREAD_DEG = (20, 12, 15, 35, 20)  # uniform +- around pre-insert
IMAGE_MARGIN_PX = 25
MAX_VIEW_ANGLE_DEG = 55
N_OFFARM = 40
OFFARM_DIST_M = (0.10, 0.30)
OFFARM_TILT_DEG = 50
GRIPPER_DEPTH_M = 0.14  # anything nearer than this with the board hidden is the gripper
MASK_DILATE_PX = 12
SEED = 4


def board_origin_world():
    """Board frame: origin at the top-left inner corner seen from the front (+X looking -X);
    X along columns = world +Y, Y along rows = world -Z, Z into the board = world -X."""
    cy, cz = BOARD_CENTRE_YZ_M
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = (0, 1, 0), (0, 0, -1), (-1, 0, 0)
    m[:3, 3] = (BOARD_X_M + TILE_M, cy - (INNER[0] - 1) / 2 * SQUARE_M, cz + (INNER[1] - 1) / 2 * SQUARE_M)
    return m


def object_points():
    c, r = np.meshgrid(np.arange(INNER[0]), np.arange(INNER[1]))
    return np.stack([c.ravel() * SQUARE_M, r.ravel() * SQUARE_M, np.zeros(c.size)], 1).astype(np.float32)


def rot_deg(r):
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))))


def camera_optical_in_link5(u):
    import build_scene as bs
    flip = np.diag([1.0, -1.0, -1.0, 1.0])  # USD camera (-z view, +y up) -> OpenCV optical
    return np.linalg.inv(u.fk({}, "link_5")) @ u.fk({}, "tool0") @ bs.camera_in_tool0() @ flip


def board_outline():
    """Outer corners of the whole board (all squares plus a 3 mm white margin), board frame."""
    m = 0.003
    x0, y0 = -SQUARE_M - m, -SQUARE_M - m
    x1, y1 = INNER[0] * SQUARE_M + m, INNER[1] * SQUARE_M + m
    return np.array([[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0]])


def candidate_poses(u, q0, T_l5_cam, K, rng):
    """Random joint offsets around pre-insert; keep views that see the whole board at a usable
    angle with the arm clear of the board and table."""
    board = board_origin_world()
    obj = np.c_[object_points(), np.ones(len(object_points()))] @ board.T
    outline = np.c_[board_outline(), np.ones(4)] @ board.T
    normal = -board[:3, 2]  # board faces +X
    cands = []
    for _ in range(4000):
        qd = np.array(q0) + rng.uniform(-1, 1, 5) * JOINT_SPREAD_DEG
        q = {n: np.radians(v) for n, v in zip(ARM, qd)}
        cam = u.fk(q, "link_5") @ T_l5_cam
        pc = (np.linalg.inv(cam) @ obj.T).T[:, :3]
        if pc[:, 2].min() < 0.07:
            continue
        uv = (K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:]
        if (uv.min(0) < IMAGE_MARGIN_PX).any() or (uv.max(0) > np.array(RESOLUTION) - IMAGE_MARGIN_PX).any():
            continue
        ray = obj[:, :3].mean(0) - cam[:3, 3]
        if np.degrees(np.arccos(-ray @ normal / np.linalg.norm(ray))) > MAX_VIEW_ANGLE_DEG:
            continue
        pts = [u.fk(q, l)[:3, 3] for l in ("link_3", "link_4", "link_5", "tool0")]
        if min(p[0] for p in pts) < BOARD_X_M + 0.03 or min(p[2] for p in pts) < -0.04:
            continue
        po = (K @ (np.linalg.inv(cam) @ outline.T)[:3]).T
        cands.append((qd, cam, po[:, :2] / po[:, 2:]))
    return cands


def select_poses(cands, gripper_mask):
    """Drop views whose board outline overlaps the gripper's fixed image footprint, then pick a
    rotation- and position-diverse subset."""
    import cv2

    free = []
    for c in cands:
        poly = np.zeros_like(gripper_mask, np.uint8)
        cv2.fillConvexPoly(poly, np.round(c[2]).astype(np.int32), 1)
        if not (poly & gripper_mask).any():
            free.append(c)
    cands = free
    chosen = [cands[0]]
    while len(chosen) < N_CALIB + N_HOLDOUT and len(chosen) < len(cands):
        score = [min(rot_deg(c[1][:3, :3].T @ s[1][:3, :3]) + 200 * np.linalg.norm(c[1][:3, 3] - s[1][:3, 3])
                     for s in chosen) for c in cands]
        chosen.append(cands[int(np.argmax(score))])
    return [c[0] for c in chosen], len(cands)


def free_camera_poses(K, rng):
    """Off-arm views (camera optical pose in world): distances, tilts and board positions spread so
    the board covers the whole image over the set, roll kept under 30 degrees."""
    board = board_origin_world()
    outline = np.c_[board_outline(), np.ones(4)] @ board.T
    centre = outline[:, :3].mean(0)
    normal = -board[:3, 2]
    valid = []
    for _ in range(20000):
        d = rng.uniform(*OFFARM_DIST_M)
        tilt, az = np.radians(rng.uniform(0, OFFARM_TILT_DEG)), rng.uniform(0, 2 * np.pi)
        a = np.cross(normal, [0, 0, 1.0])
        a /= np.linalg.norm(a)
        b = np.cross(normal, a)
        direction = np.cos(tilt) * normal + np.sin(tilt) * (np.cos(az) * a + np.sin(az) * b)
        eye = centre + d * direction
        look = centre + board[:3, :2] @ (rng.uniform(-1, 1, 2) * [0.05, 0.04])
        z = (look - eye) / np.linalg.norm(look - eye)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        roll = np.radians(rng.uniform(-30, 30))
        y = np.cross(z, x)
        x, y = np.cos(roll) * x + np.sin(roll) * y, -np.sin(roll) * x + np.cos(roll) * y
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, eye
        pc = (np.linalg.inv(T) @ outline.T)[:3]
        if pc[2].min() < 0.05:
            continue
        uv = (K @ pc).T
        uv = uv[:, :2] / uv[:, 2:]
        if (uv.min(0) < 5).any() or (uv.max(0) > np.array(RESOLUTION) - 5).any():
            continue
        lo, hi = (uv.min(0) // 80).astype(int), (uv.max(0) // 80).astype(int)
        valid.append((T, lo, hi))
        if len(valid) == 3000:
            break
    # Greedy: each pick covers the image cells (80 px) seen least so far.
    cells = np.zeros((6, 8))
    chosen = []
    for _ in range(N_OFFARM):
        gains = [(1.0 / (1 + cells[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1])).sum() for _, lo, hi in valid]
        T, lo, hi = valid.pop(int(np.argmax(gains)))
        cells[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1] += 1
        chosen.append(T)
    return chosen


def canonical_order(corners):
    """findChessboardCorners may return the grid reversed. Keep the board's top-left inner corner
    first, i.e. the image corner with the smaller u + v. Valid while the camera roll relative to
    the upright board stays under 45 degrees (true for the selected poses; procedure rule)."""
    c = corners.reshape(-1, 2)
    return c[::-1].copy() if c[0].sum() > c[-1].sum() else c


def main():
    from check_fk import Urdf

    urdf = sys.argv[1] if len(sys.argv) > 1 else "/tmp/rj45_arm.urdf"
    u = Urdf(urdf)
    design = json.loads(DESIGN.read_text())
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    q0 = design["chosen"]["path_q_deg"][0]
    T_l5_cam_true = camera_optical_in_link5(u)
    W, H = RESOLUTION
    f_mm, (sw, sh) = cam_info["focal_length_mm"], cam_info["sensor_mm"]
    K_usd = np.array([[f_mm / sw * W, 0, W / 2], [0, f_mm / sh * H, H / 2], [0, 0, 1]])
    rng = np.random.default_rng(SEED)
    cands = candidate_poses(u, q0, T_l5_cam_true, K_usd, rng)

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import cv2
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera
    from PIL import Image
    from pxr import Gf, UsdGeom
    from scipy.spatial.transform import Rotation

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    stage.GetPrimAtPath("/World/rj45_fixture").SetActive(False)
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).MakeInvisible()

    def box(path, centre, size, color):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr().Set(1.0)
        xf = UsdGeom.XformCommonAPI(c)
        xf.SetTranslate(Gf.Vec3d(*map(float, centre)))
        xf.SetScale(Gf.Vec3f(*map(float, size)))
        c.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])

    board = board_origin_world()
    nc, nr = INNER[0] + 1, INNER[1] + 1
    cy, cz = BOARD_CENTRE_YZ_M
    box("/World/calib/backing", (BOARD_X_M - 0.001, cy, cz), (0.002, nc * SQUARE_M + 0.02, nr * SQUARE_M + 0.02),
        (0.95, 0.95, 0.95))
    for i in range(nc):
        for j in range(nr):
            if (i + j) % 2 == 0:
                p = board @ np.array([(i - 0.5) * SQUARE_M, (j - 0.5) * SQUARE_M, 0, 1])
                box(f"/World/calib/sq_{i}_{j}", (BOARD_X_M + TILE_M / 2, p[1], p[2]),
                    (TILE_M, SQUARE_M, SQUARE_M), (0.02, 0.02, 0.02))

    # Free camera with the gripper camera's optics, for the off-arm intrinsic stage.
    src = UsdGeom.Camera(stage.GetPrimAtPath(cam_info["prim"]))
    free_cam = UsdGeom.Camera.Define(stage, "/World/calib_free_camera")
    for a in ("FocalLength", "HorizontalAperture", "VerticalAperture", "ClippingRange"):
        getattr(free_cam, f"Create{a}Attr")().Set(getattr(src, f"Get{a}Attr")().Get())

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(0.0)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    cam = Camera(prim_path=cam_info["prim"], resolution=RESOLUTION)
    fcam = Camera(prim_path="/World/calib_free_camera", resolution=RESOLUTION)
    world.reset()
    cam.initialize()
    fcam.initialize()
    cam.add_distance_to_image_plane_to_frame()
    dofs = list(art.dof_names)
    arm_idx = [dofs.index(n) for n in ARM]
    grip = u.joints["gripper_joint"]["limit"][1]  # fully open: the closed jaws hide the lower half of the view
    K_isaac = np.asarray(cam.get_intrinsics_matrix(), float)
    # Isaac puts pixel i on [i, i+1); OpenCV puts its centre at i. Same optics, cx/cy 0.5 px lower.
    K_true = K_isaac - np.array([[0, 0, 0.5], [0, 0, 0.5], [0, 0, 0]])
    flip = np.diag([1.0, -1.0, -1.0, 1.0])

    def place(qd, grip_rad):
        """Teleport and hold: drive targets equal the pose, so the joints stay where they were set.
        Returns the joint angles read back after settling (what FK is computed from)."""
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = grip_rad
        art.apply_action(ArticulationAction(joint_positions=q))
        for _ in range(12):
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(len(dofs)))
            world.step(render=True)
        return np.asarray(art.get_joint_positions())[arm_idx]

    def detect(rgb):
        ok, corners = cv2.findChessboardCornersSB(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), INNER,
                                                  cv2.CALIB_CB_ACCURACY)
        return canonical_order(corners).astype(np.float32) if ok else None

    def grab(c):
        return np.asarray(c.get_rgba())[:, :, :3].astype(np.uint8)

    # The fingers ride on link_5 with the camera, so at a fixed opening they cover fixed pixels.
    # Measure that footprint with nothing else nearby (board hidden), from the depth image.
    OUT.mkdir(parents=True, exist_ok=True)
    stage.GetPrimAtPath("/World/calib").SetActive(False)
    masks = {}
    for label, g in (("open", grip), ("grasp", np.radians(design["grasp"]["gripper_joint_deg"]))):
        place(q0, g)
        depth = np.nan_to_num(np.asarray(cam.get_current_frame()["distance_to_image_plane"]), nan=np.inf,
                              posinf=np.inf)
        masks[label] = (depth < GRIPPER_DEPTH_M).astype(np.uint8)
        Image.fromarray(masks[label] * 255).save(OUT / f"gripper_mask_{label}.png")
    stage.GetPrimAtPath("/World/calib").SetActive(True)
    mask = cv2.dilate(masks["open"], np.ones((2 * MASK_DILATE_PX + 1,) * 2, np.uint8))
    poses, n_free = select_poses(cands, mask)
    print(f"candidates {len(cands)}, clear of gripper {n_free}", flush=True)

    # Stage 1: intrinsics off the arm (robot hidden; like calibrating the camera before mounting).
    T_board = board_origin_world()
    obj = object_points()
    off_poses = free_camera_poses(K_true, rng)
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/rj45_arm")).MakeInvisible()
    off = []
    for k, T in enumerate(off_poses):
        qx, qy, qz, qw = Rotation.from_matrix(T[:3, :3]).as_quat()
        fcam.set_world_pose(T[:3, 3], np.array([qw, qx, qy, qz]), camera_axes="ros")
        for _ in range(4):
            world.step(render=True)
        T = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/calib_free_camera"))
                     .ComputeLocalToWorldTransform(0)).T @ flip
        rgb = grab(fcam)
        Image.fromarray(rgb).save(OUT / f"offarm_{k:02d}.png")
        c = detect(rgb)
        off.append({"found": c is not None, "corners": c, "T_base_cam_true": T})
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/rj45_arm")).MakeVisible()
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).MakeInvisible()
    print(f"off-arm views {len(off)}, detected {sum(v['found'] for v in off)}", flush=True)

    # Stage 2: views from the arm, for hand-eye and the held-out check.
    views = []
    for k, qd in enumerate(poses):
        q_act = place(qd, grip)
        rgb = grab(cam)
        Image.fromarray(rgb).save(OUT / f"view_{k:02d}.png")
        c = detect(rgb)
        cm = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(cam_info["prim"])).ComputeLocalToWorldTransform(0)).T
        views.append({"q_deg": [float(v) for v in qd], "found": c is not None, "corners": c,
                      "q_readback_err_deg": float(np.abs(np.degrees(q_act) - qd).max()),
                      "T_base_link5": u.fk(dict(zip(ARM, q_act)), "link_5"),
                      "T_base_cam_true": cm @ flip})
        print(f"view {k:02d} found={c is not None}", flush=True)

    off_ok = [v for v in off if v["found"]]
    calib = [v for v in views[:N_CALIB] if v["found"]]
    hold = [v for v in views[N_CALIB:] if v["found"]]

    def calibrate(vs, flags=0):
        rms, K, dist, _, _ = cv2.calibrateCamera([obj] * len(vs), [v["corners"] for v in vs], RESOLUTION,
                                                 None, None, flags=flags)
        return {"K": K, "dist": dist.ravel(), "rms_px": rms,
                "fx_err_pct": 100 * (K[0, 0] - K_true[0, 0]) / K_true[0, 0],
                "fy_err_pct": 100 * (K[1, 1] - K_true[1, 1]) / K_true[1, 1],
                "cx_err_px": K[0, 2] - K_true[0, 2], "cy_err_px": K[1, 2] - K_true[1, 2]}

    intr = {"offarm_full": calibrate(off_ok),
            "offarm_k1k2": calibrate(off_ok, cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST),
            "onarm_only_full": calibrate(calib)}
    K, dist = intr["offarm_full"]["K"], intr["offarm_full"]["dist"]

    def pnp(v):
        ok, rv, tv = cv2.solvePnP(obj, v["corners"], K, dist)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
        proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
        return T, float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - v["corners"]) ** 2, 1))))

    board_cam = [pnp(v)[0] for v in calib]
    handeye = {}
    for name, method in (("tsai", cv2.CALIB_HAND_EYE_TSAI), ("park", cv2.CALIB_HAND_EYE_PARK),
                         ("horaud", cv2.CALIB_HAND_EYE_HORAUD), ("daniilidis", cv2.CALIB_HAND_EYE_DANIILIDIS)):
        R, t = cv2.calibrateHandEye([v["T_base_link5"][:3, :3] for v in calib], [v["T_base_link5"][:3, 3] for v in calib],
                                    [T[:3, :3] for T in board_cam], [T[:3, 3] for T in board_cam], method=method)
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = R, t.ravel()
        handeye[name] = {"T_link5_camera_optical": X,
                         "position_err_mm": float(np.linalg.norm(X[:3, 3] - T_l5_cam_true[:3, 3]) * 1000),
                         "rotation_err_deg": rot_deg(X[:3, :3].T @ T_l5_cam_true[:3, :3])}
    # Joint refinement: camera-in-link_5 (X) and board-in-base (Z) minimising corner reprojection
    # over all calibration views. Closed-form hand-eye is weak in translation when the views differ
    # by small rotations, as they do here (joint offsets of tens of degrees around one pose).
    from scipy.optimize import least_squares

    def se3(p):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = cv2.Rodrigues(p[:3])[0], p[3:]
        return T

    def vec(T):
        return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]

    X0 = handeye["park"]["T_link5_camera_optical"]
    Z0 = calib[0]["T_base_link5"] @ X0 @ board_cam[0]

    def residual(p):
        X, Z = se3(p[:6]), se3(p[6:])
        r = []
        for v in calib:
            Tcb = np.linalg.inv(v["T_base_link5"] @ X) @ Z
            proj, _ = cv2.projectPoints(obj, cv2.Rodrigues(Tcb[:3, :3])[0], Tcb[:3, 3], K, dist)
            r.append((proj.reshape(-1, 2) - v["corners"]).ravel())
        return np.concatenate(r)

    sol = least_squares(residual, np.r_[vec(X0), vec(Z0)], method="lm")
    X, Z_est = se3(sol.x[:6]), se3(sol.x[6:])
    handeye["refined_joint"] = {"T_link5_camera_optical": X,
                                "position_err_mm": float(np.linalg.norm(X[:3, 3] - T_l5_cam_true[:3, 3]) * 1000),
                                "rotation_err_deg": rot_deg(X[:3, :3].T @ T_l5_cam_true[:3, :3]),
                                "reproj_rms_px": float(np.sqrt(np.mean(sol.fun ** 2) * 2)),
                                "board_in_base_err_mm": float(np.linalg.norm(Z_est[:3, 3] - T_board[:3, 3]) * 1000)}

    def board_in_base(v):
        T, reproj = pnp(v)
        est = v["T_base_link5"] @ X @ T
        return {"q_deg": v["q_deg"], "reproj_rms_px": reproj,
                "board_position_err_mm": float(np.linalg.norm(est[:3, 3] - T_board[:3, 3]) * 1000),
                "board_rotation_err_deg": rot_deg(est[:3, :3].T @ T_board[:3, :3])}

    def truth_residual(v):
        """Detected corners vs the true corners projected with the true K and camera pose:
        renderer + detector error, independent of calibration."""
        pc = (np.linalg.inv(v["T_base_cam_true"]) @ T_board @ np.c_[obj, np.ones(len(obj))].T)[:3]
        uv = (K_true @ pc).T
        d = v["corners"] - uv[:, :2] / uv[:, 2:]
        return {"mean_offset_px": d.mean(0), "rms_px": float(np.sqrt((d ** 2).sum(1).mean()))}

    holdout = [board_in_base(v) for v in hold]
    truth = [truth_residual(v) for v in off_ok + calib + hold]
    pct = lambda key, p: float(np.percentile([h[key] for h in holdout], p))
    kd = lambda Km: {"fx": Km[0, 0], "fy": Km[1, 1], "cx": Km[0, 2], "cy": Km[1, 2]}
    out = {
        "label": "MEASUREMENT (simulation); OpenCV calibration of rendered images vs the simulated camera",
        "procedure": "stage 1 intrinsics off the arm (free camera, robot hidden); stage 2 hand-eye from arm "
                     "views with intrinsics fixed; held-out arm views give the board pose in base_link",
        "board": {"inner_corners": INNER, "square_mm": SQUARE_M * 1000, "front_face_x_mm": BOARD_X_M * 1000},
        "gripper_image_footprint_pct": {k: float(100 * m.mean()) for k, m in masks.items()},
        "views": {"offarm": len(off), "offarm_detected": len(off_ok), "arm_candidates": len(cands),
                  "arm_clear_of_gripper": n_free, "arm_calibration": N_CALIB, "arm_holdout": N_HOLDOUT,
                  "arm_detected_calibration": len(calib), "arm_detected_holdout": len(hold)},
        "intrinsics_true_opencv": kd(K_true),
        "intrinsics_isaac_reported": kd(K_isaac),
        "intrinsics": {k: {**kd(v["K"]), "dist_k1_k2_p1_p2_k3": v["dist"], "rms_px": v["rms_px"],
                           "fx_err_pct": v["fx_err_pct"], "fy_err_pct": v["fy_err_pct"],
                           "cx_err_px": v["cx_err_px"], "cy_err_px": v["cy_err_px"]} for k, v in intr.items()},
        "intrinsics_used": "offarm_full",
        "handeye_true_T_link5_camera_optical": T_l5_cam_true,
        "handeye": handeye,
        "handeye_used": "refined_joint (initialised from park)",
        "arm_joint_readback_err_deg_max": max(v["q_readback_err_deg"] for v in views),
        "sim_camera_vs_urdf_fk_max_mm": max(float(np.linalg.norm(
            (v["T_base_link5"] @ T_l5_cam_true)[:3, 3] - v["T_base_cam_true"][:3, 3]) * 1000) for v in views),
        "detected_vs_true_projection": {
            "rms_px_median": float(np.median([t["rms_px"] for t in truth])),
            "rms_px_max": float(max(t["rms_px"] for t in truth)),
            "mean_offset_px_median": np.median([t["mean_offset_px"] for t in truth], 0)},
        "holdout": holdout,
        "holdout_summary": {"board_position_err_mm_median": pct("board_position_err_mm", 50),
                            "board_position_err_mm_p95": pct("board_position_err_mm", 95),
                            "board_rotation_err_deg_median": pct("board_rotation_err_deg", 50),
                            "board_rotation_err_deg_p95": pct("board_rotation_err_deg", 95),
                            "reproj_rms_px_max": max(h["reproj_rms_px"] for h in holdout)},
        "arm_calibration_poses_q_deg": [v["q_deg"] for v in views[:N_CALIB]],
        "missed": {"offarm": [k for k, v in enumerate(off) if not v["found"]],
                   "arm": [k for k, v in enumerate(views) if not v["found"]]},
    }
    jd = lambda o: o.tolist() if hasattr(o, "tolist") else float(o)
    REPORT.write_text(json.dumps(out, indent=1, default=jd))
    print(json.dumps({k: out[k] for k in ("views", "intrinsics", "handeye", "holdout_summary", "missed",
                                          "detected_vs_true_projection", "sim_camera_vs_urdf_fk_max_mm",
                                          "arm_joint_readback_err_deg_max")}, indent=1,
                     default=lambda o: None if hasattr(o, "shape") and o.ndim == 2 else jd(o)))
    app.close()  # exits the process


if __name__ == "__main__":
    main()
