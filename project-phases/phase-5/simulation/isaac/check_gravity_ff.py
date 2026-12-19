#!/usr/bin/env python3
"""Phase 5 step 2: gravity / drive feed-forward measurement (simulation only).

Holds and streams the simulated drives (not set_joint_positions). Gravity stays on.
Compensation is iterative joint bias from gravity_ff.py: command slightly past the
desired angles until the measured joints (and therefore the tip) match the desired pose.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_gravity_ff.py <urdf>
Writes robot/reports/data/gravity_ff_check.json and robot/reports/figures/gravity_ff.png.

  A  uncompensated hold at pre-insert (reproduces Phase 3's 5.73 mm sag)
  B  iterative-bias hold at s = -25, -18, -12, -6 mm (outside the plate)
  C  slow stream s = -25 → -6 mm at 5 mm/s, gravity on, with interpolated bias
  D  same stream without bias (gravity-on baseline)
"""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from gravity_ff import ARM, HOLD_TIP_TOL_MM, MAX_ITERS, bias_step, tip_err_mm, within_tol  # noqa: E402

SCENE = ROOT / "simulation/isaac/usd/rj45_scene.usd"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
REPORT = ROOT / "robot/reports/data/gravity_ff_check.json"
FIGURE = ROOT / "robot/reports/figures/gravity_ff.png"
DT = 1 / 120
HOLD_S = 2.5
SETTLE_MEAS_S = 0.4  # mean of the last 0.4 s after a hold
STREAM_MM_S = 5.0
HOLD_S_POSES = (-25.0, -18.0, -12.0, -6.0)
# Stay outside the plate: the plug tip is 18.48 mm past tool0, face is at s = 0.
STREAM_FROM, STREAM_TO = -25.0, -6.0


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

    def ik_at(s_mm, q0=None):
        tip = face + approach * s_mm
        sol = ik.solve((tip - tip_off * approach) / 1000.0, approach, q0=q0, restarts=20 if q0 is None else 4)
        if sol is None:
            raise SystemExit(f"IK failed at s={s_mm}")
        return np.degrees(sol["q"])

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import UsdGeom

    omni.usd.get_context().open_stage(str(SCENE))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
    world.get_physics_context().set_gravity(-9.81)
    art = world.scene.add(SingleArticulation("/World/rj45_arm", name="rj45_arm"))
    world.reset()
    dofs = list(art.dof_names)
    grip = np.radians(design["grasp"]["gripper_joint_deg"])
    tip_prim = stage.GetPrimAtPath("/World/rj45_arm/tool0/held_plug/plug_tip")
    port_m = np.array(UsdGeom.Xformable(stage.GetPrimAtPath("/World/rj45_fixture/rj45_port"))
                      .ComputeLocalToWorldTransform(0)).T

    def full(qd):
        q = np.zeros(len(dofs))
        for n, v in zip(ARM, qd):
            q[dofs.index(n)] = np.radians(v)
        q[dofs.index("gripper_joint")] = grip
        return q

    def arm_deg():
        q = np.degrees(np.asarray(art.get_joint_positions()))
        return np.array([q[dofs.index(n)] for n in ARM])

    def tip_in_port():
        t = np.array(UsdGeom.Xformable(tip_prim).ComputeLocalToWorldTransform(0)).T
        return (np.linalg.inv(port_m) @ t)[:3, 3] * 1000

    def teleport(qd):
        art.set_joint_positions(full(qd))
        art.set_joint_velocities(np.zeros(len(dofs)))
        art.apply_action(ArticulationAction(joint_positions=full(qd)))

    def hold(q_cmd, seconds=HOLD_S):
        """Drive to q_cmd for `seconds`; return mean of the last SETTLE_MEAS_S."""
        tips, qs = [], []
        n = int(seconds / DT)
        n_meas = int(SETTLE_MEAS_S / DT)
        for i in range(n):
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)
            if i >= n - n_meas:
                tips.append(tip_in_port())
                qs.append(arm_deg())
        return np.mean(tips, 0), np.mean(qs, 0)

    def compensate(q_des, target_tip, q_start):
        """Iterative joint bias. Returns dict with history."""
        teleport(q_start)
        q_cmd = np.asarray(q_des, float).copy()
        hist = []
        for it in range(MAX_ITERS):
            tip, q_meas = hold(q_cmd)
            err, mag = tip_err_mm(tip, target_tip)
            hist.append({"iter": it, "q_cmd_deg": q_cmd.tolist(), "q_meas_deg": q_meas.tolist(),
                         "tip_mm": tip.tolist(), "tip_err_mm": err.tolist(), "tip_err_norm_mm": mag})
            if within_tol(tip, target_tip):
                break
            q_cmd = bias_step(q_cmd, q_des, q_meas)
        ok = hist[-1]["tip_err_norm_mm"] <= HOLD_TIP_TOL_MM
        return {"ok": ok, "iters": len(hist), "q_des_deg": np.asarray(q_des).tolist(),
                "q_cmd_final_deg": hist[-1]["q_cmd_deg"], "bias_deg": (np.array(hist[-1]["q_cmd_deg"]) - q_des).tolist(),
                "final_tip_mm": hist[-1]["tip_mm"], "final_tip_err_mm": hist[-1]["tip_err_mm"],
                "final_tip_err_norm_mm": hist[-1]["tip_err_norm_mm"], "history": hist}

    def stream(biases_by_s, compensate_on):
        """Stream IK targets from STREAM_FROM to STREAM_TO at STREAM_MM_S, optionally adding bias(s)."""
        s_bias = np.array(sorted(biases_by_s))
        q_bias = np.array([biases_by_s[s] for s in s_bias]) if compensate_on else None
        q0 = ik_at(STREAM_FROM)
        q_start = q0 + (np.array(biases_by_s[STREAM_FROM]) if compensate_on else 0)
        teleport(q_start)
        # brief settle at the start pose
        hold(q_start, seconds=1.0)
        n = int((STREAM_TO - STREAM_FROM) / STREAM_MM_S / DT)
        ss = np.linspace(STREAM_FROM, STREAM_TO, n)
        q_prev = None
        trace = []
        for i, s in enumerate(ss):
            q_des = ik_at(float(s), q0=None if q_prev is None else np.radians(q_prev))
            q_prev = q_des
            if compensate_on:
                b = np.array([np.interp(s, s_bias, q_bias[:, j]) for j in range(5)])
                q_cmd = q_des + b
            else:
                q_cmd = q_des
            art.apply_action(ArticulationAction(joint_positions=full(q_cmd)))
            world.step(render=False)
            if i % 4 == 0 or i == n - 1:
                tip = tip_in_port()
                target = np.array([0.0, 0.0, float(s)])  # on-axis, at commanded depth
                err, mag = tip_err_mm(tip, target)
                trace.append({"s_mm": float(s), "tip_mm": tip.tolist(), "err_mm": err.tolist(), "err_norm_mm": mag})
        last = trace[-1]
        mags = [t["err_norm_mm"] for t in trace]
        ups = [t["err_mm"][0] for t in trace]
        return {"compensate": compensate_on, "end": last,
                "max_err_norm_mm": float(max(mags)), "median_err_norm_mm": float(np.median(mags)),
                "max_abs_up_mm": float(max(abs(u) for u in ups)), "trace": trace}

    # --- A: uncompensated pre-insert hold (Phase 3 reproduction) ---
    q_pre = ik_at(-25.0)
    teleport(q_pre)
    tip_a, q_a = hold(q_pre, seconds=3.0)
    target_pre = np.array([0.0, 0.0, -25.0])
    err_a, mag_a = tip_err_mm(tip_a, target_pre)
    A = {"label": "MEASUREMENT (simulation): uncompensated hold at pre-insert, gravity on",
         "q_des_deg": q_pre.tolist(), "q_meas_deg": q_a.tolist(),
         "tip_mm": tip_a.tolist(), "tip_err_mm": err_a.tolist(), "tip_err_norm_mm": mag_a,
         "phase3_reference_up_mm": -5.73}

    # --- B: compensated holds along the approach ---
    B = {"tol_mm": HOLD_TIP_TOL_MM, "max_iters": MAX_ITERS, "poses": {}}
    biases = {}
    q_seed = q_pre
    for s in HOLD_S_POSES:
        q_des = ik_at(s, q0=np.radians(q_seed))
        q_seed = q_des
        target = np.array([0.0, 0.0, float(s)])
        res = compensate(q_des, target, q_des)
        B["poses"][str(s)] = res
        biases[s] = np.array(res["bias_deg"])
        print(f"hold s={s}: ok={res['ok']} iters={res['iters']} "
              f"tip_err={res['final_tip_err_norm_mm']:.3f} mm bias={np.round(res['bias_deg'], 3)}",
              flush=True)

    # --- C/D: stream with and without bias ---
    print("stream uncompensated…", flush=True)
    D = stream(biases, compensate_on=False)
    print(f"  end err {D['end']['err_norm_mm']:.3f} mm, max |up| {D['max_abs_up_mm']:.3f}", flush=True)
    print("stream compensated…", flush=True)
    C = stream(biases, compensate_on=True)
    print(f"  end err {C['end']['err_norm_mm']:.3f} mm, max |up| {C['max_abs_up_mm']:.3f}", flush=True)

    out = {
        "label": "MEASUREMENT (simulation): gravity feed-forward by iterative joint bias",
        "dt_s": DT, "hold_s": HOLD_S, "stream_mm_s": STREAM_MM_S,
        "hold_tip_tol_mm": HOLD_TIP_TOL_MM,
        "A_uncompensated_pre_insert": A,
        "B_compensated_holds": B,
        "C_stream_compensated": C,
        "D_stream_uncompensated": D,
        "meets": {
            "A_reproduces_phase3_sag_within_0_2mm": abs(A["tip_err_mm"][0] - (-5.73)) < 0.2,
            "B_all_holds_within_tol": all(B["poses"][str(s)]["ok"] for s in HOLD_S_POSES),
            "C_stream_end_within_tol": C["end"]["err_norm_mm"] <= HOLD_TIP_TOL_MM,
            "C_better_than_D_at_end": C["end"]["err_norm_mm"] < D["end"]["err_norm_mm"],
        },
    }
    gpu = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    out["gpu_this_process_mib"] = next((int(r.split(",")[1]) for r in gpu.splitlines()
                                        if r and int(r.split(",")[0]) == os.getpid()), None)
    REPORT.write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(10, 4))
        for tr, lab, c in ((D["trace"], "uncompensated", "C3"), (C["trace"], "bias compensated", "C0")):
            ax[0].plot([t["s_mm"] for t in tr], [t["err_mm"][0] for t in tr], color=c, label=lab)
            ax[1].plot([t["s_mm"] for t in tr], [t["err_norm_mm"] for t in tr], color=c, label=lab)
        ax[0].axhline(0, color="k", lw=0.5)
        ax[0].set_xlabel("commanded tip depth s (mm)"); ax[0].set_ylabel("up error (mm)")
        ax[0].set_title("Stream under gravity, tip up error"); ax[0].legend(fontsize=8)
        ax[1].axhline(HOLD_TIP_TOL_MM, color="k", ls="--", lw=0.8, label=f"tol {HOLD_TIP_TOL_MM} mm")
        ax[1].set_xlabel("commanded tip depth s (mm)"); ax[1].set_ylabel("tip error norm (mm)")
        ax[1].set_title("Stream under gravity, tip error"); ax[1].legend(fontsize=8)
        fig.suptitle("MEASUREMENT (simulation): gravity feed-forward", fontsize=10)
        fig.tight_layout(); fig.savefig(FIGURE, dpi=110)
    except Exception as e:
        print("figure skipped:", e, flush=True)

    print("meets", out["meets"], flush=True)
    app.close()


if __name__ == "__main__":
    main()
