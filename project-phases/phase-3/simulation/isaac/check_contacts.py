#!/usr/bin/env python3
"""Phase 3 step 5: contact sanity checks between the held plug and the unpowered jack fixture.

Simulation only. The joints are moved by the simulated position drives (targets stepped along
an IK line, as a test input), not set directly. This checks that contact behaves sensibly; it is
not an insertion controller (Phase 5).

  ~/isaacsim-511-env/bin/python simulation/isaac/check_contacts.py /tmp/rj45_arm.urdf
Writes robot/reports/data/isaac_contact_check.json.

  A  seated, gravity on, targets = seated pose, 3 s hold
  B  aligned push: targets along the straight insertion line at PUSH_MM_S, gravity off
  C  deliberate miss: the same line 2 mm above the opening, gravity off; the plug must stop on the plate
"""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/isaac_contact_check.json"
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
DT = 1 / 120
PUSH_MM_S = 5.0
MISS_OFFSET_MM = 2.0
PENETRATION_LIMIT_MM = 0.5  # sanity bound for "no tunnelling" with a 1 mm contact offset


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    args = ap.parse_args()
    design = json.loads(DESIGN.read_text())
    ch = design["chosen"]
    tip_off = design["plug_tip_from_tool0_mm"][2]
    face = np.array([ch["face_x_mm"], ch["y_mm"], ch["z_mm"]])
    approach = np.array(design["approach_base"])

    sys.path.insert(0, str(ROOT / "scripts"))
    from ik_solver import ArmIk

    ik = ArmIk(args.urdf)

    def ik_line(dz_mm, s_from, s_to, step=1.0):
        qs, q = [], None
        for s in np.arange(s_from, s_to + 1e-9, step):
            tip = face + approach * s + np.array([0, 0, dz_mm])
            sol = ik.solve((tip - tip_off * approach) / 1000.0, approach, q0=q, restarts=20 if q is None else 4)
            if sol is None:
                raise SystemExit(f"IK failed at s={s}, dz={dz_mm}")
            q = sol["q"]
            qs.append((float(s), np.degrees(q)))
        return qs

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Usd, UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])

    boxes = []
    for p in Usd.PrimRange(stage.GetPrimAtPath("/World/rj45_fixture")):
        if p.IsA(UsdGeom.Cube):
            r = UsdGeom.Cube(p).ComputeWorldBound(Usd.TimeCode.Default(), "default").ComputeAlignedRange()
            boxes.append((str(p.GetPath()).split("/")[-1], np.array(r.GetMin()), np.array(r.GetMax())))
    unit = np.array([[x, y, z, 1] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]).T
    plug_parts = [stage.GetPrimAtPath(f"/World/rj45_arm/tool0/held_plug/{n}") for n in ("body", "latch")]
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_m = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
                      .ComputeLocalToWorldTransform(0)).T

    def penetration_mm():
        """Deepest overlap (mm, >0 = penetration) of the plug boxes into any fixture box.
        The plug box is axis-aligned within 0.1 deg here, so its world AABB is used (conservative)."""
        worst, which = -1e9, None
        for prim in plug_parts:
            w = (np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T @ unit)[:3].T
            lo, hi = w.min(0), w.max(0)
            for name, blo, bhi in boxes:
                overlap = np.minimum(hi, bhi) - np.maximum(lo, blo)
                if (overlap > 0).all() and overlap.min() * 1000 > worst:
                    worst, which = overlap.min() * 1000, name
        return (max(worst, 0.0), which)

    def tip_in_port():
        t = np.array(UsdGeom.Xformable(tip_prim).ComputeLocalToWorldTransform(0)).T
        return (np.linalg.inv(port_m) @ t)[:3, 3] * 1000

    def full(qd):
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = grip
        return q

    def run(start_qd, targets, gravity, settle_s=2.0):
        """targets: list of arm angle arrays (deg), one per physics step; then hold the last."""
        world.get_physics_context().set_gravity(-9.81 if gravity else 0.0)
        art.set_joint_positions(full(start_qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        steps = list(targets) + [targets[-1]] * int(settle_s / DT)
        worst_pen, pen_part, trace, pos, tips = 0.0, None, [], [], []
        for i, qd in enumerate(steps):
            art.apply_action(ArticulationAction(joint_positions=full(qd)))
            world.step(render=False)
            if i % 4 == 0:
                pen, part = penetration_mm()
                if pen > worst_pen:
                    worst_pen, pen_part = pen, part
                trace.append(tip_in_port().round(3).tolist())
            if i >= len(steps) - int(1.0 / DT):
                pos.append(np.degrees(np.asarray(art.get_joint_positions())))
                tips.append(tip_in_port())
        q_end = np.degrees(np.asarray(art.get_joint_positions()))
        finite = bool(np.isfinite(q_end).all())
        target_end = np.array(targets[-1])
        return {"final_tip_in_port_mm": tip_in_port().tolist(),
                "max_penetration_mm": worst_pen, "deepest_into": pen_part,
                "no_tunnelling": worst_pen < PENETRATION_LIMIT_MM, "finite": finite,
                # Stability as position wobble: the PhysX velocity readback shows ~6 deg/s noise even
                # in free air while positions move < 5e-5 deg, so velocities are not used.
                "last_1s_joint_p2p_deg": {n: float(np.ptp(np.array(pos)[:, dofs.index(n)]))
                                          for n in ARM + ["gripper_joint"]},
                "last_1s_tip_p2p_mm": float(np.ptp(np.array(tips), 0).max()),
                "final_joint_err_deg": {n: float(q_end[dofs.index(n)] - target_end[k]) for k, n in enumerate(ARM)},
                "tip_trace_every_4_steps_mm": trace}

    def stream(line, speed_mm_s):
        """Per-step joint targets interpolated along IK points spaced 1 mm."""
        s = np.array([p[0] for p in line])
        q = np.array([p[1] for p in line])
        n = int((s[-1] - s[0]) / speed_mm_s / DT)
        ss = np.linspace(s[0], s[-1], n)
        return [np.array([np.interp(x, s, q[:, j]) for j in range(5)]) for x in ss]

    aligned = ik_line(0.0, -25.0, design["dimensions_mm"]["insertion_depth"]["value"])
    miss = ik_line(MISS_OFFSET_MM, -25.0, 5.0)
    seated = aligned[-1][1]

    out = {"dt_s": DT, "push_speed_mm_s": PUSH_MM_S, "contact_offset_m": 0.001,
           "port_frame": "x up, y lateral, z depth past the jack face",
           "penetration_limit_mm": PENETRATION_LIMIT_MM}
    out["0_free_hold_pre_insert_gravity"] = run(aligned[0][1], [aligned[0][1]], gravity=True, settle_s=3.0)
    out["A_seated_hold_gravity"] = run(seated, [seated], gravity=True, settle_s=3.0)
    out["B_aligned_push_no_gravity"] = run(aligned[0][1], stream(aligned, PUSH_MM_S), gravity=False)
    out["C_miss_2mm_high_no_gravity"] = run(miss[0][1], stream(miss, PUSH_MM_S), gravity=False)

    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out["gpu_this_process_mib"] = next((int(r.split(",")[1]) for r in gpu.splitlines()
                                        if r and int(r.split(",")[0]) == os.getpid()), None)
    REPORT.write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    app.close()


if __name__ == "__main__":
    main()
