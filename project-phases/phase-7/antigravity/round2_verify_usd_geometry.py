#!/usr/bin/env python3
"""Exact USD geometry + FK verification in Isaac Sim (free-space FK check + exact USD cube overlap math)."""

import json
import sys
from pathlib import Path
import numpy as np

EVAL_ROOT = Path("/home/kvn/phase 7 evaluation")
WS = EVAL_ROOT / "workspace"
sys.path.insert(0, str(WS / "simulation/isaac"))
sys.path.insert(0, str(WS / "scripts"))
sys.path.insert(0, str(EVAL_ROOT / "results_from_antigravity"))

from gravity_ff import ARM
from ik_solver import ArmIk
from phase7_scene import fixture_transform, grasp_transform
from pivot5dof import Pivot5DofController, _rodrigues, port_cube_overlap_mm, rpy_port_deg
from pivot5dof_v6 import _solve_pose_exact

SCENE = WS / "simulation/isaac/usd/rj45_scene.usd"
URDF = WS / "simulation/isaac/output/rj45_arm.urdf"
DESIGN = EVAL_ROOT / "recorded/configs/rj45_fixture_design.json"
SET1 = EVAL_ROOT / "recorded/configs/phase7_set1_config.json"
OUT = EVAL_ROOT / "results_from_antigravity/round2_usd_verification.json"


def main():
    design = json.loads(DESIGN.read_text())
    set1 = json.loads(SET1.read_text())
    ik = ArmIk(URDF)
    ctrl = Pivot5DofController(ik, design)
    tip_off = design["plug_tip_from_tool0_mm"][2] / 1000.0
    grip_deg = float(design["grasp"]["gripper_joint_deg"])
    face = np.array([design["chosen"]["face_x_mm"], design["chosen"]["y_mm"], design["chosen"]["z_mm"]]) / 1000.0
    approach = np.array(design["approach_base"], float)
    T_port_nom = np.array([[0, 0, -1, face[0]], [0, 1, 0, face[1]], [1, 0, 0, face[2]], [0, 0, 0, 1]], float)
    T_tip_nom = np.eye(4); T_tip_nom[2, 3] = tip_off

    cases = [("zero", {"id": -1, "jack_shift_mm": [0, 0, 0], "jack_rot_deg": [0, 0, 0],
                       "grasp_shift_mm": [0, 0, 0], "grasp_rot_deg": [0, 0, 0]})]
    for tid in (0, 5, 10, 14, 15):
        cases.append((f"set1_id{tid}", set1["trials"][tid]))

    precomputed = {}
    for name, tr in cases:
        T_fix = fixture_transform(face, approach, tr["jack_shift_mm"], tr["jack_rot_deg"])
        T_grasp = grasp_transform(tr["grasp_shift_mm"], tr["grasp_rot_deg"], tip_off)
        T_port_py = T_fix @ T_port_nom
        T_tip_py = T_grasp @ T_tip_nom
        if name == "zero":
            Td = np.eye(4)
            Td[:3, :3] = T_port_py[:3, :3]
            Td[:3, 3] = T_port_py[:3, :3] @ (np.array([0.0, 0.0, 14.05]) / 1000.0) + T_port_py[:3, 3]
            q_rad, T_pt_py = _solve_pose_exact(ctrl, T_port_py, Td, T_tip_py, ctrl.q_default, 0.1, 0.1, 0.0, iters=30)
            ov_py = port_cube_overlap_mm(T_pt_py, ctrl.plug_specs, ctrl.port_cubes)
        else:
            best = (999.0, None, None)
            for lat in np.linspace(-0.48, 0.48, 17):
                for yw in np.linspace(-2.5, 2.5, 51):
                    Td = np.eye(4)
                    Td[:3, :3] = T_port_py[:3, :3] @ _rodrigues(np.array([1.0, 0.0, 0.0]), np.radians(yw))
                    Td[:3, 3] = T_port_py[:3, 3] + T_port_py[:3, :3] @ (np.array([0.0, lat, 14.05]) / 1000.0)
                    q_c, T_c = _solve_pose_exact(ctrl, T_port_py, Td, T_tip_py, ctrl.q_default, 0.1, 0.1, 0.0, iters=25)
                    st = T_c[:3, 3] * 1000.0
                    if st[2] < 14.0 or abs(st[0]) > 0.5 or abs(st[1]) > 0.5:
                        continue
                    ov = port_cube_overlap_mm(T_c, ctrl.plug_specs, ctrl.port_cubes)
                    if ov < best[0]:
                        best = (ov, q_c, T_c)
            ov_py, q_rad, T_pt_py = best
        precomputed[name] = (T_fix, T_grasp, T_port_py, T_tip_py, q_rad, T_pt_py, ov_py)

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from pxr import Gf, Usd, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    fixture_prim = stage.GetPrimAtPath("/World/rj45_fixture")
    fix_xf = UsdGeom.Xformable(fixture_prim)
    fix_op = fix_xf.AddTransformOp() if not fix_xf.GetOrderedXformOps() else fix_xf.GetOrderedXformOps()[0]
    plug_op = UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug")).GetOrderedXformOps()[0]
    plug_authored = np.array(plug_op.Get(), dtype=float).T

    world = World(stage_units_in_meters=1.0, physics_dt=1 / 120, rendering_dt=1 / 30)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(grip_deg)
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_prim = stage.GetPrimAtPath("/World/rj45_fixture/rj45_port")
    tool_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0")
    boxes = [p for p in Usd.PrimRange(fixture_prim) if p.IsA(UsdGeom.Cube)]
    unit = np.array([[x, y, z, 1.0] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]

    def wpose(prim):
        return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T

    # 1. Read exact authored USD cube & plug geometry in port/tip frames
    T_port_auth = wpose(port_prim)
    T_tip_auth = wpose(tip_prim)
    usd_port_cubes = []
    for prim in boxes:
        wfc_in_port = np.linalg.inv(T_port_auth) @ wpose(prim)
        half = np.array([float(UsdGeom.Cube(prim).GetSizeAttr().Get()) / 2.0] * 3)
        usd_port_cubes.append((str(prim.GetPath()), wfc_in_port, half))
    usd_plug_parts = []
    for pname, prim in zip(("body", "latch"), plug_parts):
        T_in_tip = np.linalg.inv(T_tip_auth) @ wpose(prim)
        corners_in_tip = (T_in_tip @ unit)[:3].T
        usd_plug_parts.append((pname, corners_in_tip))

    def exact_usd_pen_at_Tpt(T_pt):
        worst, which = 0.0, None
        for pname, corners_in_tip in usd_plug_parts:
            c_port = (T_pt[:3, :3] @ corners_in_tip.T + T_pt[:3, 3:4])
            c_port_h = np.concatenate([c_port, np.ones((1, c_port.shape[1]))], axis=0)
            for cname, wfc_in_port, half in usd_port_cubes:
                local = (np.linalg.inv(wfc_in_port) @ c_port_h)[:3].T
                lo, hi = local.min(0), local.max(0)
                ov = np.minimum(hi, half) - np.maximum(lo, -half)
                if (ov > 0).all():
                    scale = np.linalg.norm(wfc_in_port[:3, :3], axis=0)
                    val = float(np.min(ov * scale) * 1000.0)
                    if val > worst:
                        worst, which = val, {"plug": pname, "cube": cname}
        return worst, which

    # 2. Free-space FK verification at s = -15 mm (zero contacts!)
    Td_fs = np.eye(4)
    Td_fs[:3, :3] = T_port_nom[:3, :3]
    Td_fs[:3, 3] = T_port_nom[:3, 3] + T_port_nom[:3, :3] @ (np.array([0.0, 0.0, -15.0]) / 1000.0)
    q_fs, T_fs_py = _solve_pose_exact(ctrl, T_port_nom, Td_fs, T_tip_nom, ctrl.q_default, 0.1, 0.1, 0.0, iters=30)
    q_full = np.zeros(len(dofs))
    for n, v in zip(ARM, np.degrees(q_fs)):
        q_full[dofs.index(n)] = np.radians(v)
    q_full[dofs.index("gripper_joint")] = grip
    art.set_joint_positions(q_full)
    art.set_joint_velocities(np.zeros(len(dofs)))
    world.step(render=False)
    q_read_rad = np.array([art.get_joint_positions()[dofs.index(n)] for n in ARM])
    T_tool_usd = wpose(tool_prim)
    T_tool_py = ctrl.fk.tip_pose(q_read_rad, np.eye(4))
    fk_pos_diff_mm = float(np.linalg.norm(T_tool_usd[:3, 3] - T_tool_py[:3, 3]) * 1000.0)
    fk_rot_diff_deg = float(np.degrees(np.arccos(np.clip((np.trace(T_tool_usd[:3, :3].T @ T_tool_py[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
    print(f"Free-space FK check (at actual read joints): pos_diff={fk_pos_diff_mm:.6f} mm, rot_diff={fk_rot_diff_deg:.6f} deg")

    # 3. Compare authored port/tip transforms and exact USD overlap vs Python model across all 6 cases
    auth_tip_in_tool = np.linalg.inv(wpose(tool_prim)) @ wpose(tip_prim)
    auth_port_pos_err_mm = float(np.linalg.norm(T_port_auth[:3, 3] - T_port_nom[:3, 3]) * 1000.0)
    auth_port_rot_err_deg = float(np.degrees(np.arccos(np.clip((np.trace(T_port_auth[:3, :3].T @ T_port_nom[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
    auth_tip_pos_err_mm = float(np.linalg.norm(auth_tip_in_tool[:3, 3] - T_tip_nom[:3, 3]) * 1000.0)
    auth_tip_rot_err_deg = float(np.degrees(np.arccos(np.clip((np.trace(auth_tip_in_tool[:3, :3].T @ T_tip_nom[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
    print(f"Authored port err: {auth_port_pos_err_mm:.6f} mm, {auth_port_rot_err_deg:.6f} deg")
    print(f"Authored tip  err: {auth_tip_pos_err_mm:.6f} mm, {auth_tip_rot_err_deg:.6f} deg")
    print(f"USD cubes count: {len(usd_port_cubes)} vs Python port_cubes: {len(ctrl.port_cubes)}")

    rows = []
    for name, tr in cases:
        T_fix, T_grasp, T_port_py, T_tip_py, q_rad, T_pt_py, ov_py = precomputed[name]
        q_deg = np.degrees(q_rad)
        pen_usd, pen_which = exact_usd_pen_at_Tpt(T_pt_py)
        lo_deg = np.degrees(ik.lower)
        hi_deg = np.degrees(ik.upper)
        margin_deg = float(min(np.min(q_deg - lo_deg), np.min(hi_deg - q_deg)))
        # Also test that fixture_transform / grasp_transform in USD match Python
        fix_op.Set(Gf.Matrix4d(*T_fix.T.flatten().tolist()))
        plug_op.Set(Gf.Matrix4d(*(plug_authored @ T_grasp).T.flatten().tolist()))
        T_port_usd = wpose(port_prim)
        T_tip_in_tool_usd = np.linalg.inv(wpose(tool_prim)) @ wpose(tip_prim)
        p_diff = float(np.linalg.norm(T_port_usd[:3, 3] - T_port_py[:3, 3]) * 1000.0)
        t_diff = float(np.linalg.norm(T_tip_in_tool_usd[:3, 3] - T_tip_py[:3, 3]) * 1000.0)
        pr_diff = float(np.degrees(np.arccos(np.clip((np.trace(T_port_usd[:3, :3].T @ T_port_py[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
        tr_diff = float(np.degrees(np.arccos(np.clip((np.trace(T_tip_in_tool_usd[:3, :3].T @ T_tip_py[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))))
        rows.append({
            "case": name,
            "port_pos_diff_mm": round(p_diff, 6),
            "port_rot_diff_deg": round(pr_diff, 6),
            "tip_in_tool_pos_diff_mm": round(t_diff, 6),
            "tip_in_tool_rot_diff_deg": round(tr_diff, 6),
            "py_tip_mm": np.round(T_pt_py[:3, 3] * 1000.0, 4).tolist(),
            "py_rpy_deg": np.round(rpy_port_deg(T_pt_py[:3, :3]), 4).tolist(),
            "py_overlap_mm": round(float(ov_py), 6),
            "usd_exact_pen_mm": round(float(pen_usd), 6),
            "pen_diff_mm": round(float(pen_usd - ov_py), 6),
            "usd_pen_detail": pen_which,
            "q_deg": np.round(q_deg, 3).tolist(),
            "min_joint_margin_deg": round(margin_deg, 3),
        })
        print(f"{name:10s}: port_d={p_diff:.6f}mm/{pr_diff:.6f}deg tip_d={t_diff:.6f}mm/{tr_diff:.6f}deg | "
              f"py_ov={ov_py:.6f}mm usd_pen={pen_usd:.6f}mm (diff={pen_usd-ov_py:+.6f}mm) | which={pen_which}")

    out = {
        "free_space_fk_pos_diff_mm": round(fk_pos_diff_mm, 6),
        "free_space_fk_rot_diff_deg": round(fk_rot_diff_deg, 6),
        "authored_port_pos_err_mm": round(auth_port_pos_err_mm, 6),
        "authored_port_rot_err_deg": round(auth_port_rot_err_deg, 6),
        "authored_tip_pos_err_mm": round(auth_tip_pos_err_mm, 6),
        "authored_tip_rot_err_deg": round(auth_tip_rot_err_deg, 6),
        "usd_cubes_count": len(usd_port_cubes),
        "py_cubes_count": len(ctrl.port_cubes),
        "rows": rows,
    }
    OUT.write_text(json.dumps(out, indent=2) + "\n")
    print("Wrote", OUT)
    app.close()


if __name__ == "__main__":
    main()
