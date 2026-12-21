#!/usr/bin/env python3
"""Static audit of Phase 7 cube-frame penetration geometry.

Loads the authored scene. Does not score insertion and does not change the supervisor.

  ~/isaacsim-511-env/bin/python simulation/isaac/audit_phase7_penetration_geometry.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from phase7_scene import penetration_mm as cube_penetration  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/phase7_penetration_geometry_audit.json"


def main():
    design = json.loads(DESIGN.read_text())
    dim = {k: v["value"] for k, v in design["dimensions_mm"].items()}
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from pxr import Usd, UsdGeom, UsdPhysics

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture = stage.GetPrimAtPath("/World/rj45_fixture")
    unit = np.array([[x, y, z, 1.0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    cubes = []
    cube_rows = []
    for prim in Usd.PrimRange(fixture):
        if not prim.IsA(UsdGeom.Cube):
            continue
        cube = UsdGeom.Cube(prim)
        world = wpose(prim)
        size = float(cube.GetSizeAttr().Get())
        scale = np.linalg.norm(world[:3, :3], axis=0)
        half_m = 0.5 * size * scale
        collide = prim.HasAPI(UsdPhysics.CollisionAPI)
        cubes.append((world, np.array([size / 2.0] * 3), prim))
        cube_rows.append({
            "path": str(prim.GetPath()),
            "size_attr": size,
            "scale": scale.tolist(),
            "half_extent_mm": (half_m * 1000.0).tolist(),
            "center_mm": (world[:3, 3] * 1000.0).tolist(),
            "collision_api": bool(collide),
            "in_supervisor_cube_list": True,
        })

    plug_parts = []
    plug_rows = []
    for name in ("body", "latch"):
        prim = stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{name}")
        world = wpose(prim)
        size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())
        scale = np.linalg.norm(world[:3, :3], axis=0)
        corners = (world @ unit)[:3].T
        plug_parts.append(corners)
        plug_rows.append({
            "path": str(prim.GetPath()),
            "size_attr": size,
            "scale": scale.tolist(),
            "extent_mm": (size * scale * 1000.0).tolist(),
            "center_mm": (world[:3, 3] * 1000.0).tolist(),
            "collision_api": bool(prim.HasAPI(UsdPhysics.CollisionAPI)),
        })

    port = wpose(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
    tip = wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip"))
    tip_port = (np.linalg.inv(port) @ tip)[:3, 3] * 1000.0
    body_in_tip = np.linalg.inv(tip) @ wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/body"))
    latch_in_tip = np.linalg.inv(tip) @ wpose(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/latch"))

    jack = {r["path"].split("/")[-1]: r for r in cube_rows if "/jack/" in r["path"]}
    opening = {
        "jack_opening_width_mm": dim["jack_opening_width"],
        "jack_opening_height_mm": dim["jack_opening_height"],
        "plug_width_mm": dim["plug_width"],
        "plug_body_height_mm": dim["plug_body_height"],
        "side_clearance_mm": 0.5 * (dim["jack_opening_width"] - dim["plug_width"]),
        "vertical_clearance_mm": 0.5 * (dim["jack_opening_height"] - dim["plug_body_height"]),
        "label": "COMPUTED from design dimensions, not a sim measurement",
    }

    def aligned_tip(depth_mm, up_mm=0.0, lat_mm=0.0):
        T = np.eye(4)
        T[:3, :3] = port[:3, :3]
        T[:3, 3] = port[:3, 3] + port[:3, :3] @ (np.array([up_mm, lat_mm, depth_mm]) / 1000.0)
        return T

    def corners_from_tip(T_tip, part_in_tip):
        world = T_tip @ part_in_tip
        return (world @ unit)[:3].T

    def overlap_at_aligned_plug(depth_mm, up_mm=0.0, lat_mm=0.0):
        T_tip = aligned_tip(depth_mm, up_mm, lat_mm)
        parts = [corners_from_tip(T_tip, body_in_tip), corners_from_tip(T_tip, latch_in_tip)]
        cubes_only = [(w, h) for w, h, _ in cubes]
        worst = cube_penetration(parts, cubes_only)
        jack_only = [(w, h) for w, h, p in cubes if "/jack/" in str(p.GetPath())]
        worst_jack = cube_penetration(parts, jack_only)
        collide_only = [(w, h) for w, h, p in cubes if p.HasAPI(UsdPhysics.CollisionAPI)]
        worst_collide = cube_penetration(parts, collide_only)
        return {
            "depth_mm": depth_mm,
            "up_mm": up_mm,
            "lat_mm": lat_mm,
            "overlap_all_fixture_cubes_mm": worst,
            "overlap_jack_cubes_mm": worst_jack,
            "overlap_collision_cubes_mm": worst_collide,
        }

    samples = []
    for depth in (-6.0, -1.0, -0.05, 0.0, 0.05, 2.0, 8.0, 14.0):
        samples.append(overlap_at_aligned_plug(depth))
    for up in (0.05, 0.10, 0.12, 0.15, 0.20):
        samples.append(overlap_at_aligned_plug(0.0, up_mm=up))
        samples.append(overlap_at_aligned_plug(2.0, up_mm=up))
    for lat in (0.05, 0.10, 0.12, 0.15, 0.20):
        samples.append(overlap_at_aligned_plug(0.0, lat_mm=lat))
        samples.append(overlap_at_aligned_plug(2.0, lat_mm=lat))

    marker_paths = [r["path"] for r in cube_rows if "/marker/" in r["path"]]
    visual_only = [r["path"] for r in cube_rows if not r["collision_api"]]
    out = {
        "label": "MEASUREMENT (USD geometry): Phase 7 penetration supervisor audit",
        "note": "Static scene audit. Not an insertion score. Geometric overlap is not a PhysX contact force.",
        "authored_tip_port_mm": tip_port.tolist(),
        "n_fixture_cubes_in_supervisor": len(cube_rows),
        "n_collision_cubes": sum(1 for r in cube_rows if r["collision_api"]),
        "n_visual_only_cubes": len(visual_only),
        "visual_only_cubes": visual_only,
        "marker_cubes_included_by_supervisor": marker_paths,
        "plug_parts": plug_rows,
        "jack_cubes": jack,
        "opening_clearance": opening,
        "aligned_overlap_samples": samples,
        "home_overlap_all_fixture_cubes_mm": cube_penetration(plug_parts, [(w, h) for w, h, _ in cubes]),
        "fixture_cubes": cube_rows,
    }
    REPORT.write_text(json.dumps(out, indent=1) + "\n")
    print("wrote", REPORT)
    print("cubes", len(cube_rows), "collision", out["n_collision_cubes"], "visual_only", out["n_visual_only_cubes"])
    print("clearance", opening)
    for s in samples:
        print(s)
    app.close()


if __name__ == "__main__":
    main()
