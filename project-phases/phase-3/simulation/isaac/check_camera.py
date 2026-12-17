#!/usr/bin/env python3
"""Render the gripper camera along the IK insertion path and check what it sees (simulation only).

The arm is placed at each IK pose directly (gravity off, no controller): a kinematic replay of
the planned straight insertion, for inspection. Insertion control is Phase 5.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_camera.py
Writes robot/reports/data/isaac_camera_check.json and, in robot/reports/figures/:
  isaac_camera_preinsert.png, isaac_camera_seated.png   gripper-camera view
  isaac_camera_mount.png                                 close-up showing where the camera sits
  isaac_insertion_replay.gif                             side view + gripper view along the path
"""

import json
import os
import subprocess
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
REPORT = ROOT / "robot/reports/data/isaac_camera_check.json"
FIG = ROOT / "robot/reports/figures"
RESOLUTION = (640, 480)  # IMX219 4:3; low resolution for the 6 GB GPU budget
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
OCCLUSION_TOL_M = 0.003


def gpu_mib():
    q = lambda args: subprocess.run(["nvidia-smi", *args, "--format=csv,noheader,nounits"],
                                    capture_output=True, text=True).stdout.strip()
    mine = [int(r.split(",")[1]) for r in q(["--query-compute-apps=pid,used_memory"]).splitlines()
            if r and int(r.split(",")[0]) == os.getpid()]
    used, total = q(["--query-gpu=memory.used,memory.total"]).split(",")
    return {"this_process_mib": mine[0] if mine else None, "gpu_used_mib": int(used), "gpu_total_mib": int(total)}


def look_at(eye, target, up=(0, 0, 1.0)):
    zc = (eye - target) / np.linalg.norm(eye - target)
    xc = np.cross(up, zc)
    xc /= np.linalg.norm(xc)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = xc, np.cross(zc, xc), zc, eye
    return m


def main():
    design = json.loads(DESIGN.read_text())
    cam_info = json.loads(SCENE_CHECK.read_text())["camera"]
    path_q, path_s = design["chosen"]["path_q_deg"], design["chosen"]["path_s_mm"]

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.sensors.camera import Camera
    from PIL import Image, ImageDraw
    from pxr import Gf, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()

    port_w = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
                      .ComputeLocalToWorldTransform(0)).T[:3, 3]

    def doc_camera(path, eye, target, focal):
        c = UsdGeom.Camera.Define(stage, path)
        c.AddTransformOp().Set(Gf.Matrix4d(*look_at(eye, target).T.flatten().tolist()))
        c.CreateFocalLengthAttr().Set(focal)
        c.CreateHorizontalApertureAttr().Set(20.955)
        c.CreateClippingRangeAttr().Set(Gf.Vec2f(0.005, 10.0))

    # Documentation viewpoints only (not saved into the scene file).
    doc_camera("/World/doc/side", port_w + [0.06, -0.22, 0.05], port_w + [0.05, 0, 0.0], 24.0)
    doc_camera("/World/doc/mount", port_w + [0.20, -0.12, 0.12], port_w + [0.12, 0, 0.03], 24.0)

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(0.0)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    cams = {k: Camera(prim_path=p, resolution=RESOLUTION) for k, p in
            (("gripper", cam_info["prim"]), ("side", "/World/doc/side"), ("mount", "/World/doc/mount"))}
    world.reset()
    for c in cams.values():
        c.initialize()
    cams["gripper"].add_distance_to_image_plane_to_frame()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])

    def pose(qd, frames=6):
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = grip
        for _ in range(frames):
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(len(dofs)))
            world.step(render=True)

    def wpos(path):
        return np.array(UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0)).T

    def rgb(name):
        return Image.fromarray(np.asarray(cams[name].get_rgba())[:, :, :3].astype(np.uint8))

    def inspect(label):
        cam = cams["gripper"]
        tip = wpos("/World/rj45_arm/tool0/held_plug/plug_tip")
        port = port_w
        plug_top = (tip @ np.array([0.0033, 0, -0.002, 1.0]))[:3]  # top face, 2 mm behind the nose
        face_above = port + np.array([0, 0, 0.008])
        pts = {"rj45_port": port, "plug_top_near_tip": plug_top, "plate_face_above_port": face_above}
        uv = cam.get_image_coords_from_world_points(np.array(list(pts.values())))
        depth = cam.get_current_frame()["distance_to_image_plane"]
        cm = wpos(cam_info["prim"])
        view = -cm[:3, 2]
        w, h = RESOLUTION
        res = {}
        for (name, p), (u, v) in zip(pts.items(), uv):
            inside = 0 <= u < w and 0 <= v < h
            expect = float((p - cm[:3, 3]) @ view)
            rendered = float(depth[int(v), int(u)]) if inside else None
            res[name] = {"pixel": [float(u), float(v)], "in_image": bool(inside), "expected_depth_m": expect,
                         "rendered_depth_m": rendered,
                         "occluded": None if rendered is None or name == "rj45_port"
                         else bool(rendered < expect - OCCLUSION_TOL_M)}
        img = rgb("gripper")
        d = ImageDraw.Draw(img)
        for name, c in (("rj45_port", (255, 60, 60)), ("plug_top_near_tip", (40, 200, 40))):
            u, v = res[name]["pixel"]
            d.ellipse([u - 5, v - 5, u + 5, v + 5], outline=c, width=2)
            d.text((u + 8, v - 6), name, fill=c)
        d.text((8, 8), f"gripper camera (IMX219, 77 deg diag ASSUMPTION) - {label}", fill=(0, 0, 0))
        img.save(FIG / f"isaac_camera_{label}.png")
        return res

    FIG.mkdir(parents=True, exist_ok=True)
    pose(path_q[0], 20)
    out = {"resolution": RESOLUTION, "camera": cam_info,
           "replay": "IK path poses set directly, gravity off (kinematic replay, no controller)"}
    out["preinsert"] = inspect("preinsert")
    fx = cam_info["focal_length_mm"] / cam_info["sensor_mm"][0] * RESOLUTION[0]
    dist = out["preinsert"]["rj45_port"]["expected_depth_m"]
    out["mm_per_pixel_at_port_preinsert"] = dist * 1000 / fx
    out["jack_opening_width_px_preinsert"] = design["dimensions_mm"]["jack_opening_width"]["value"] / out["mm_per_pixel_at_port_preinsert"]

    m = rgb("mount")
    d = ImageDraw.Draw(m)
    cam_px = cams["mount"].get_image_coords_from_world_points(wpos(cam_info["prim"])[:3, 3][None])[0]
    d.ellipse([cam_px[0] - 14, cam_px[1] - 14, cam_px[0] + 14, cam_px[1] + 14], outline=(255, 0, 0), width=3)
    d.text((cam_px[0] + 18, cam_px[1] - 20), "camera on claw base\n(orange = bracket)", fill=(200, 0, 0))
    m.save(FIG / "isaac_camera_mount.png")

    frames = []
    for s, qd in zip(path_s, path_q):
        pose(qd)
        a, b = rgb("side"), rgb("gripper")
        f = Image.new("RGB", (RESOLUTION[0] * 2, RESOLUTION[1]), "white")
        f.paste(a, (0, 0))
        f.paste(b, (RESOLUTION[0], 0))
        ImageDraw.Draw(f).text((10, 10), f"plug tip {s:+.1f} mm past the jack face  (kinematic replay, gravity off)",
                               fill=(0, 0, 0))
        frames.append(f.resize((RESOLUTION[0], RESOLUTION[1] // 2)))
    frames += [frames[-1]] * 6
    frames[0].save(FIG / "isaac_insertion_replay.gif", save_all=True, append_images=frames[1:], duration=250, loop=0)
    out["seated"] = inspect("seated")
    out["gpu"] = gpu_mib()
    out["figures"] = [str((FIG / n).relative_to(ROOT)) for n in
                      ("isaac_camera_preinsert.png", "isaac_camera_seated.png", "isaac_camera_mount.png",
                       "isaac_insertion_replay.gif")]
    REPORT.write_text(json.dumps(out, indent=1))
    app.close()


if __name__ == "__main__":
    main()
