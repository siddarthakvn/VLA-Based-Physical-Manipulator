#!/usr/bin/env python3
"""Measure Phase 7 jack and grasp pose after apply, world.reset(), and physics.

No insertion score. Pass bounds come from the zero-control config written before this run.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_phase7_pose_after_reset.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from phase7_scene import fixture_transform, grasp_transform  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SET1 = ROOT / "robot/reports/data/phase7_set1_config.json"
CFG = ROOT / "robot/reports/data/phase7_zero_control_config.json"
REPORT = ROOT / "robot/reports/data/phase7_pose_after_reset.json"
DT = 1 / 120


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


def main():
    cfg = json.loads(CFG.read_text())
    design = json.loads(DESIGN.read_text())
    frozen0 = json.loads(SET1.read_text())["trials"][0]
    bounds = cfg["pose_pass"]
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    trials = [
        {"name": "zero", "trial": cfg["zero_trial"]},
        {"name": "set1_trial_0", "trial": frozen0},
    ]

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from pxr import Gf, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture_prim = stage.GetPrimAtPath("/World/rj45_fixture")
    fix_xf = UsdGeom.Xformable(fixture_prim)
    fix_op = fix_xf.AddTransformOp() if not fix_xf.GetOrderedXformOps() else fix_xf.GetOrderedXformOps()[0]
    plug_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")
    plug_op = UsdGeom.Xformable(plug_prim).GetOrderedXformOps()[0]
    plug_authored = np.array(plug_op.Get(), dtype=float).T
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1 / 30)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    art.initialize()

    def wpose(path):
        prim = stage.GetPrimAtPath(path)
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    port_authored = wpose("/World/rj45_fixture/rj45_port")
    tool_authored = wpose("/World/rj45_arm/tool0")
    tip_authored = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
    tip_in_tool_authored = np.linalg.inv(tool_authored) @ tip_authored

    def set_trial_pose(trial):
        T_fix = fixture_transform(face, approach, trial["jack_shift_mm"], trial["jack_rot_deg"])
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        T_grasp = grasp_transform(trial["grasp_shift_mm"], trial["grasp_rot_deg"], tip_off)
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        world.reset()
        art.initialize()
        return T_fix, T_grasp

    def measure(name, trial):
        T_fix, T_grasp = set_trial_pose(trial)
        port_before = wpose("/World/rj45_fixture/rj45_port")
        tool_before = wpose("/World/rj45_arm/tool0")
        tip_before = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
        for _ in range(int(cfg["physics_steps_after_reset"])):
            world.step(render=False)
        port = wpose("/World/rj45_fixture/rj45_port")
        tool = wpose("/World/rj45_arm/tool0")
        tip = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
        port_expected = T_fix @ port_authored
        tip_expected = T_grasp @ tip_in_tool_authored
        tip_in_tool = np.linalg.inv(tool) @ tip
        port_origin_mm = float(np.linalg.norm((port[:3, 3] - port_expected[:3, 3]) * 1000.0))
        port_axis_deg = axis_err_deg(port[:3, 2], port_expected[:3, 2])
        grasp_tip_mm = float(np.linalg.norm((tip_in_tool[:3, 3] - tip_expected[:3, 3]) * 1000.0))
        grasp_rot_deg = rot_err_deg(tip_in_tool[:3, :3], tip_expected[:3, :3])
        plug_port_tilt_deg = axis_err_deg(tip[:3, 2], port[:3, 2])
        passed = (
            port_origin_mm <= bounds["port_origin_mm"]
            and port_axis_deg <= bounds["port_axis_deg"]
            and grasp_tip_mm <= bounds["grasp_tip_mm"]
            and grasp_rot_deg <= bounds["grasp_rot_deg"]
        )
        rec = {
            "name": name,
            "trial": trial,
            "port_origin_err_mm": port_origin_mm,
            "port_axis_err_deg": port_axis_deg,
            "grasp_tip_err_mm": grasp_tip_mm,
            "grasp_rot_err_deg": grasp_rot_deg,
            "plug_port_tilt_deg": plug_port_tilt_deg,
            "port_origin_mm": (port[:3, 3] * 1000.0).tolist(),
            "tip_in_tool_mm": (tip_in_tool[:3, 3] * 1000.0).tolist(),
            "before_physics_port_origin_mm": (port_before[:3, 3] * 1000.0).tolist(),
            "before_physics_tip_in_tool_mm": ((np.linalg.inv(tool_before) @ tip_before)[:3, 3] * 1000.0).tolist(),
            "pass": bool(passed),
        }
        print(name, "pass", passed,
              "port_mm", round(port_origin_mm, 4),
              "port_deg", round(port_axis_deg, 4),
              "grasp_mm", round(grasp_tip_mm, 4),
              "grasp_deg", round(grasp_rot_deg, 4),
              "tilt", round(plug_port_tilt_deg, 3), flush=True)
        return rec

    rows = [measure(item["name"], item["trial"]) for item in trials]
    report = {
        "label": "MEASUREMENT: Phase 7 pose after apply, world.reset, and physics. No insertion score.",
        "config": str(CFG.relative_to(ROOT)),
        "bounds": bounds,
        "physics_steps_after_reset": cfg["physics_steps_after_reset"],
        "rows": rows,
        "all_pass": bool(all(r["pass"] for r in rows)),
    }
    REPORT.write_text(json.dumps(report, indent=1) + "\n")
    print("pose_all_pass", report["all_pass"], flush=True)
    app.close()


if __name__ == "__main__":
    main()
