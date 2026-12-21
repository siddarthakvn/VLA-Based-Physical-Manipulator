#!/usr/bin/env python3
"""Numerical inverse kinematics for the rj45_arm tool0 frame (Phase 2, model only).

The arm has 5 revolute joints, so a full 6-D pose is over-constrained. The target is
the tool0 position (3) plus its approach direction, the tool0 z axis (2), which is
exactly 5 constraints. Roll about the approach axis is whatever the arm gives.
Position-only targets (3 constraints) are also supported.

Method: damped least squares on the geometric Jacobian. A joint pinned at a URDF limit
and pushed further is frozen and the step re-solved with the others; joints are then
clipped to the limits. Restarts from random seeds when a start does not converge.
Self-collision and the table are NOT checked here (see the failure modes).

Usage
  python3 scripts/ik_solver.py <expanded.urdf> solve --xyz X Y Z [--approach AX AY AZ]   (mm, base_link)
  python3 scripts/ik_solver.py <expanded.urdf> check [--samples 500]
      Round trip on random joint configurations, plus the horizontal-approach workspace
      map. Writes robot/reports/data/ik_check.json and
      robot/reports/figures/ik_workspace_horizontal.png.
Requires numpy (Pillow for the figure).
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_fk import Urdf, rot, rpy_matrix  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
DIR_WEIGHT_M = 0.1
POS_TOL_M = 1e-5
DIR_TOL = 1e-4
TABLE_Z_MM = -57.25
MIN_SUCCESS = 0.98


class ArmIk:
    def __init__(self, urdf_path, tip="tool0"):
        self.u = Urdf(urdf_path)
        chain, link = [], tip
        while link in self.u.child_joint:
            n = self.u.child_joint[link]
            chain.append(n)
            link = self.u.joints[n]["parent"]
        self.chain = chain[::-1]
        self.lower = np.array([self.u.joints[j]["limit"][0] for j in ARM])
        self.upper = np.array([self.u.joints[j]["limit"][1] for j in ARM])

    def fk(self, q):
        """tool0 pose (4x4, metres) and each arm joint's (point, unit axis) in base_link."""
        qd = dict(zip(ARM, q))
        t = np.eye(4)
        axes = []
        for n in self.chain:
            j = self.u.joints[n]
            step = np.eye(4)
            step[:3, :3] = rpy_matrix(*j["rpy"])
            step[:3, 3] = j["xyz"]
            t = t @ step
            if j["type"] == "revolute":
                a = t[:3, :3] @ j["axis"]
                axes.append((t[:3, 3].copy(), a / np.linalg.norm(a)))
                m = np.eye(4)
                m[:3, :3] = rot(j["axis"], qd[n])
                t = t @ m
        return t, axes

    def errors(self, q, p, z):
        t, axes = self.fk(q)
        pos, zc = t[:3, 3], t[:3, 2]
        jv = np.column_stack([np.cross(a, pos - o) for o, a in axes])
        if z is None:
            return p - pos, jv, np.linalg.norm(p - pos), 0.0
        jd = np.column_stack([np.cross(a, zc) for _, a in axes])
        e = np.concatenate([p - pos, DIR_WEIGHT_M * (z - zc)])
        ang = np.arccos(np.clip(zc @ z, -1, 1))
        return e, np.vstack([jv, DIR_WEIGHT_M * jd]), np.linalg.norm(p - pos), ang

    def solve_from(self, q, p, z, iters=150, damping=1e-3):
        for k in range(iters):
            e, jac, dp, ang = self.errors(q, p, z)
            if dp < POS_TOL_M and ang < DIR_TOL:
                return q, True, k
            free = np.ones(5, bool)
            for _ in range(5):
                jf = jac * free
                dq = jf.T @ np.linalg.solve(jf @ jf.T + damping ** 2 * np.eye(len(e)), e)
                pinned = ((q <= self.lower + 1e-9) & (dq < 0)) | ((q >= self.upper - 1e-9) & (dq > 0))
                if not (pinned & free).any():
                    break
                free &= ~pinned
            q = np.clip(q + dq, self.lower, self.upper)
        e, jac, dp, ang = self.errors(q, p, z)
        return q, dp < POS_TOL_M and ang < DIR_TOL, iters

    def solve(self, p_m, z=None, q0=None, restarts=20, seed=0, iters=150):
        """Joint angles (rad) putting tool0 at p_m (metres) with approach z, or None."""
        z = None if z is None else np.asarray(z, float) / np.linalg.norm(z)
        rng = np.random.default_rng(seed)
        starts = [np.zeros(5) if q0 is None else np.asarray(q0, float)]
        starts += [rng.uniform(self.lower, self.upper) for _ in range(restarts)]
        for i, s in enumerate(starts):
            q, ok, k = self.solve_from(s.copy(), np.asarray(p_m, float), z, iters)
            if ok:
                return {"q": q, "start": i, "iterations": k}
        return None


def round_trip(ik, n, rng):
    stats = {"samples": n, "solved": 0, "below_table": 0, "max_pos_err_mm": 0.0, "max_dir_err_deg": 0.0,
             "same_as_original": 0, "first_start_solved": 0, "times_ms": []}
    for _ in range(n):
        q_true = rng.uniform(ik.lower, ik.upper)
        t, _ = ik.fk(q_true)
        p, z = t[:3, 3], t[:3, 2]
        stats["below_table"] += int(p[2] * 1000 < TABLE_Z_MM)
        t0 = time.perf_counter()
        sol = ik.solve(p, z)
        stats["times_ms"].append((time.perf_counter() - t0) * 1000)
        if sol is None:
            stats.setdefault("failed_q_deg", []).append(np.round(np.degrees(q_true), 1).tolist())
            continue
        stats["solved"] += 1
        stats["first_start_solved"] += int(sol["start"] == 0)
        ts, _ = ik.fk(sol["q"])
        stats["max_pos_err_mm"] = max(stats["max_pos_err_mm"], np.linalg.norm(ts[:3, 3] - p) * 1000)
        stats["max_dir_err_deg"] = max(stats["max_dir_err_deg"],
                                       np.degrees(np.arccos(np.clip(ts[:3, 2] @ z, -1, 1))))
        stats["same_as_original"] += int(np.abs(sol["q"] - q_true).max() < 1e-3)
    tm = np.array(stats.pop("times_ms"))
    stats["time_ms_median"], stats["time_ms_max"] = float(np.median(tm)), float(tm.max())
    return stats


def workspace(ik, approach, xs, zs, y=0.0):
    grid = np.zeros((len(zs), len(xs)), int)
    for r, zz in enumerate(zs):
        for c, xx in enumerate(xs):
            p = np.array([xx, y, zz]) / 1000.0
            if ik.solve(p, approach, restarts=6, iters=60) is not None:
                grid[r, c] = 2
            elif ik.solve(p, None, restarts=6, iters=60) is not None:
                grid[r, c] = 1
        print(f"  workspace row z = {zz:.0f} mm done", flush=True)
    retried = 0
    for r in range(1, len(zs) - 1):
        for c in range(1, len(xs) - 1):
            near = sum(int(grid[rr, cc] == 2) for rr, cc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)))
            if grid[r, c] != 2 and near >= 2:
                retried += 1
                if ik.solve(np.array([xs[c], y, zs[r]]) / 1000.0, approach, restarts=40) is not None:
                    grid[r, c] = 2
    print(f"  retried {retried} cells next to reachable ones with 40 restarts", flush=True)
    return grid


def figure(grid, xs, zs, out):
    from PIL import Image, ImageDraw
    cell, pad = 16, 70
    w, h = max(len(xs) * cell + 2 * pad, 760), len(zs) * cell + 2 * pad + 40
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)
    colours = {0: (235, 235, 235), 1: (250, 200, 120), 2: (70, 160, 90)}
    for r in range(len(zs)):
        for c in range(len(xs)):
            x0 = pad + c * cell
            y0 = pad + (len(zs) - 1 - r) * cell
            d.rectangle([x0, y0, x0 + cell - 1, y0 + cell - 1], fill=colours[grid[r, c]])
    ty = pad + (len(zs) - 1 - (TABLE_Z_MM - zs[0]) / (zs[1] - zs[0])) * cell
    right = pad + len(xs) * cell
    d.line([pad, ty, right, ty], fill=(200, 40, 40), width=2)
    bx = pad + (0 - xs[0]) / (xs[1] - xs[0]) * cell + cell / 2
    d.line([bx, pad, bx, pad + len(zs) * cell], fill=(60, 60, 60), width=1)
    d.text((bx + 4, pad + 4), "base axis (x = 0)", fill=(60, 60, 60))
    d.text((10, 8), "tool0 reach in the plane y = 0 (base_link, mm). The arm faces -X (left).", fill="black")
    d.text((10, 24), "Green: reachable with the claw pointing horizontally forward (-X). "
                     "Orange: position reachable, not horizontally.", fill="black")
    d.text((10, 40), "Grey: not reachable within joint limits. Red line: table. "
                     "Self-collision and table contact not checked.", fill="black")
    for xv in range(-400, int(xs[-1]) + 1, 100):
        d.text((pad + (xv - xs[0]) / (xs[1] - xs[0]) * cell - 4, pad + len(zs) * cell + 8), f"{xv}", fill="black")
    d.text((pad, pad + len(zs) * cell + 24), "x (mm)", fill="black")
    for zv in range(0, int(zs[-1]) + 1, 100):
        d.text((10, pad + (len(zs) - 1 - (zv - zs[0]) / (zs[1] - zs[0])) * cell + 2), f"z {zv}", fill="black")
    img.save(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf", type=Path)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("solve")
    s.add_argument("--xyz", type=float, nargs=3, required=True)
    s.add_argument("--approach", type=float, nargs=3)
    c = sub.add_parser("check")
    c.add_argument("--samples", type=int, default=500)
    args = ap.parse_args()
    ik = ArmIk(args.urdf)

    if args.cmd == "solve":
        sol = ik.solve(np.array(args.xyz) / 1000.0, args.approach)
        if sol is None:
            print("no solution within joint limits")
            return 1
        t, _ = ik.fk(sol["q"])
        print(json.dumps({"joints_deg": dict(zip(ARM, np.round(np.degrees(sol["q"]), 3).tolist())),
                          "tool0_mm": np.round(t[:3, 3] * 1000, 3).tolist(),
                          "approach": np.round(t[:3, 2], 5).tolist()}, indent=1))
        return 0

    rng = np.random.default_rng(7)
    rt = round_trip(ik, args.samples, rng)
    print("round trip:", json.dumps(rt, indent=1), flush=True)
    xs = np.arange(-420.0, 160.0 + 1, 20.0)
    zs = np.arange(-60.0, 400.0 + 1, 20.0)
    grid = workspace(ik, np.array([-1.0, 0, 0]), xs, zs)
    (ROOT / "robot/reports/data/ik_workspace_grid.json").write_text(json.dumps(
        {"xs_mm": xs.tolist(), "zs_mm": zs.tolist(), "grid": grid.tolist(),
         "legend": {"2": "horizontal approach", "1": "position only", "0": "not reachable"}}))
    fig = ROOT / "robot/reports/figures/ik_workspace_horizontal.png"
    figure(grid, xs, zs, fig)
    reach = grid == 2
    above = zs >= TABLE_Z_MM
    xr = xs[reach[above].any(0)]
    zr = zs[reach.any(1) & above]
    ws = {"plane": "y = 0", "approach": [-1, 0, 0], "step_mm": 20,
          "cells": int(grid.size), "horizontal_reachable": int(reach.sum()), "position_only": int((grid == 1).sum()),
          "horizontal_x_range_mm": [float(xr.min()), float(xr.max())] if len(xr) else None,
          "horizontal_z_range_mm": [float(zr.min()), float(zr.max())] if len(zr) else None}
    print("workspace:", json.dumps(ws, indent=1))
    out = {"round_trip": rt, "workspace_horizontal": ws,
           "tolerances": {"position_mm": POS_TOL_M * 1000, "direction_rad": DIR_TOL},
           "pass_rule": f"solved >= {MIN_SUCCESS:.0%} of samples, every solution within 0.01 mm and 0.01 deg",
           "not_checked": ["self-collision", "table contact", "gripper opening"]}
    (ROOT / "robot/reports/data/ik_check.json").write_text(json.dumps(out, indent=1))
    ok = rt["solved"] >= MIN_SUCCESS * rt["samples"] and rt["max_pos_err_mm"] < 0.01 and rt["max_dir_err_deg"] < 0.01
    print("\nROUND TRIP", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
