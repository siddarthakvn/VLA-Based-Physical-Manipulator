#!/usr/bin/env python3
"""Phase 7 pose smoke: apply one frozen trial and print the true port and plug tip.

No insertion score.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_phase7_pose.py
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
TRIALS = ROOT / "robot/reports/data/phase7_set1_config.json"
REPORT = ROOT / "robot/reports/data/phase7_pose_smoke.json"


def main():
    design = json.loads(DESIGN.read_text())
    trial = json.loads(TRIALS.read_text())["trials"][0]
    face = np.array([
        design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"],
    ]) / 1000.0
    approach = np.array(design["approach_base"], float)
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture = stage.GetPrimAtPath("/World/rj45_fixture")
    fix_xf = UsdGeom.Xformable(fixture)
    fix_op = fix_xf.AddTransformOp() if not fix_xf.GetOrderedXformOps() else fix_xf.GetOrderedXformOps()[0]
    plug_op = UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).GetOrderedXformOps()[0]
    plug_authored = np.array(plug_op.Get(), dtype=float).T
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    world.reset()

    def wpose(path):
        prim = stage.GetPrimAtPath(path)
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    port0 = wpose("/World/rj45_fixture/rj45_port")
    tip0 = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
    T_fix = fixture_transform(face, approach, trial["jack_shift_mm"], trial["jack_rot_deg"])
    fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
    T_grasp = grasp_transform(trial["grasp_shift_mm"], trial["grasp_rot_deg"], tip_off)
    plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
    # Read the authored poses before physics. Gravity then moves the arm, not the grasp check.
    port1 = wpose("/World/rj45_fixture/rj45_port")
    tip1 = wpose("/World/rj45_arm/tool0/held_plug/plug_tip")
    for _ in range(4):
        world.step(render=False)
    port_shift_mm = (port1[:3, 3] - port0[:3, 3]) * 1000.0
    tip_shift_mm = (tip1[:3, 3] - tip0[:3, 3]) * 1000.0
    axis_dot = float(np.dot(port0[:3, 2], port1[:3, 2]))
    report = {
        "label": "MEASUREMENT: Phase 7 pose smoke, trial 0, no insertion",
        "trial": trial,
        "port_shift_mm": port_shift_mm.tolist(),
        "tip_shift_mm": tip_shift_mm.tolist(),
        "port_axis_dot": axis_dot,
        "port_moved": bool(np.linalg.norm(port_shift_mm) > 0.5),
        "tip_moved": bool(np.linalg.norm(tip_shift_mm) > 0.05),
        "port_rotated": bool(axis_dot < 0.9999),
    }
    REPORT.write_text(json.dumps(report, indent=1) + "\n")
    print("pose", report["port_moved"], report["tip_moved"], report["port_rotated"],
          np.round(port_shift_mm, 3), np.round(tip_shift_mm, 3), flush=True)
    app.close()


if __name__ == "__main__":
    main()
