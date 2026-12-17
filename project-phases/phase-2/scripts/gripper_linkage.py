#!/usr/bin/env python3
"""Gripper four-bar kinematics, travel limits, and URDF mimic fit.

Read-only. Claw STL file frame (mm); every pin axis is file +Y, so the linkage moves
in the file XZ plane. Pin centres are from robot/reports/PROPOSED_ASSEMBLY_MATES.md
(G3, G4, G6-G9). Input: Engranaje2 (driven gear, gripper servo) turned by theta about
+Y from the STL pose. Engranaje1 meshes with it at 1:1 (ASSUMPTION: equal gears; the
two sides are identical four-bars) and turns by -theta. Each finger closes its loop
through its bar.

Travel ends at the first of: fingers touching, a moving part entering Base de la
garra (outside a 4 mm bearing radius about its own pins), the four-bar reaching a
toggle (no solution), or the SG90 +/-90 deg window.

Usage: python3 scripts/gripper_linkage.py <stl_dir> [--json out.json]
Requires only numpy.
"""

import argparse
import json
from pathlib import Path

import numpy as np

import home_pose_proposal as hp
import stl_tool0_and_limits as tl
from stl_geometry_audit import read_stl

Y = np.array([0, 1.0, 0])
PINS_XZ = {
    "gear1": (-80.4135, 7.3220), "gear2": (-80.3000, 27.4144),
    "bar1": (-101.2292, 10.8309), "bar2": (-101.1540, 24.1408),
    "f1_gear": (-113.7344, -2.0861), "f1_bar": (-130.8559, 7.4887),
    "f2_gear": (-113.5125, 37.1983), "f2_bar": (-130.7410, 27.8174),
}
SIDES = {1: ("gear1", "bar1", "f1_gear", "f1_bar", "Engranaje1", "Barra1", "Pinza1", -1.0),
         2: ("gear2", "bar2", "f2_gear", "f2_bar", "Engranaje2", "Barra2", "Pinza2", 1.0)}
STEP_DEG = 0.25
BEARING_MM = 4.0


def pin(name):
    x, z = PINS_XZ[name]
    return np.array([x, 0.0, z])


def in_plane(v):
    v = np.array(v, float)
    v[..., 1] = 0.0
    return v


def solve_side(theta_deg, side, prev_q=None):
    g, b, pg, pb, _, _, _, sign = SIDES[side]
    G, B, P0, Q0 = pin(g), pin(b), pin(pg), pin(pb)
    a = sign * theta_deg
    P = G + (P0 - G) @ tl.rot(Y, np.radians(a)).T
    lf, lb = np.linalg.norm(in_plane(Q0 - P0)), np.linalg.norm(in_plane(Q0 - B))
    d = np.linalg.norm(in_plane(P - B))
    if d > lf + lb or d < abs(lf - lb):
        return None
    e = in_plane(P - B) / d
    x = (lb ** 2 - lf ** 2 + d ** 2) / (2 * d)
    h = np.sqrt(max(lb ** 2 - x ** 2, 0.0))
    perp = np.cross(Y, e)
    cands = [B + x * e + s * h * perp for s in (1, -1)]
    ref = prev_q if prev_q is not None else Q0
    Q = min(cands, key=lambda c: np.linalg.norm(c - ref))
    Q[1] = Q0[1]
    finger = hp.signed_angle(in_plane(Q0 - P0), in_plane(Q - P), Y)
    bar = hp.signed_angle(in_plane(Q0 - B), in_plane(Q - B), Y)
    return {"gear": a, "finger": finger, "bar": bar, "P": P, "Q": Q}


def place(tri, pivot, deg, shift=np.zeros(3)):
    return (tri - pivot) @ tl.rot(Y, np.radians(deg)).T + pivot + shift


def moved_parts(parts, st):
    out = {}
    for side, s in st.items():
        g, b, pg, _, gear_nm, bar_nm, fin_nm, _ = SIDES[side]
        out[gear_nm] = place(parts[gear_nm], pin(g), s["gear"])
        out[bar_nm] = place(parts[bar_nm], pin(b), s["bar"])
        out[fin_nm] = place(parts[fin_nm], pin(pg), s["finger"], s["P"] - pin(pg))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    names = ["Base de la garra", "Engranaje1", "Engranaje2", "Barra1", "Barra2", "Pinza1", "Pinza2"]
    parts = {}
    for nm in names:
        t = read_stl(args.stl_dir / f"{nm}.stl")
        if np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() < 0:
            t = t[:, ::-1]
        parts[nm] = t
    base = tl.Solid(parts["Base de la garra"])
    rng = np.random.default_rng(0)
    own_pins = {"Engranaje1": ["gear1", "f1_gear"], "Engranaje2": ["gear2", "f2_gear"],
                "Barra1": ["bar1", "f1_bar"], "Barra2": ["bar2", "f2_bar"],
                "Pinza1": ["f1_gear", "f1_bar"], "Pinza2": ["f2_gear", "f2_bar"]}
    samples = {nm: tl.inset_samples(parts[nm], 2.0, rng) for nm in own_pins}

    def tips(mp):
        out = []
        for nm in ("Pinza1", "Pinza2"):
            v = mp[nm].reshape(-1, 3)
            s = v[:, 0]
            out.append(v[s < s.min() + 1.0].mean(0))
        return out

    def contacts(theta, st, base_hits0):
        mp = moved_parts(parts, st)
        hits = {}
        for nm, smp in samples.items():
            side = 1 if nm.endswith("1") else 2
            s = st[side]
            if nm.startswith("Engranaje"):
                q = place(smp, pin(SIDES[side][0]), s["gear"])
            elif nm.startswith("Barra"):
                q = place(smp, pin(SIDES[side][1]), s["bar"])
            else:
                q = place(smp, pin(SIDES[side][2]), s["finger"], s["P"] - pin(SIDES[side][2]))
            far = np.ones(len(q), bool)
            for pn in own_pins[nm]:
                p_now = {"gear1": pin("gear1"), "gear2": pin("gear2"), "bar1": pin("bar1"), "bar2": pin("bar2"),
                         "f1_gear": st[1]["P"], "f2_gear": st[2]["P"], "f1_bar": st[1]["Q"], "f2_bar": st[2]["Q"]}[pn]
                far &= np.linalg.norm(in_plane(q - p_now), axis=1) > BEARING_MM
            h = base.contains(q) & far
            if base_hits0 is not None:
                h &= ~base_hits0[nm]
            hits[nm] = h
        f2 = tl.Solid(mp["Pinza2"])
        q1 = place(samples["Pinza1"], pin("f1_gear"), st[1]["finger"], st[1]["P"] - pin("f1_gear"))
        hits["Pinza1->Pinza2"] = f2.contains(q1)
        return hits, mp

    st0 = {s: solve_side(0.0, s) for s in SIDES}
    h0, mp0 = contacts(0.0, st0, None)
    base0 = {k: v for k, v in h0.items() if k in samples}
    t0 = tips(mp0)
    out = {"gap_at_stl_mm": float(np.linalg.norm(t0[0] - t0[1])), "inside_at_stl": {k: int(v.sum()) for k, v in h0.items()},
           "step_deg": STEP_DEG, "assumption": "gear ratio 1:1", "sweep": []}

    limits = {}
    for sign in (1, -1):
        prev = {s: None for s in SIDES}
        stop = None
        for k in range(1, int(90 / STEP_DEG) + 1):
            th = sign * k * STEP_DEG
            st = {s: solve_side(th, s, prev[s]) for s in SIDES}
            if any(v is None for v in st.values()):
                stop = {"deg": th - sign * STEP_DEG, "reason": "four-bar toggle"}
                break
            hits, mp = contacts(th, st, base0)
            bad = {kk: int(v.sum()) for kk, v in hits.items() if v.sum() >= 5}
            if bad:
                stop = {"deg": th - sign * STEP_DEG, "reason": "contact", "pairs": bad}
                break
            tp = tips(mp)
            out["sweep"].append({"theta": th, "gap_mm": float(np.linalg.norm(tp[0] - tp[1])),
                                 **{f"side{s}_{q}": st[s][q] for s in SIDES for q in ("gear", "finger", "bar")}})
            prev = {s: st[s]["Q"] for s in SIDES}
        limits["positive" if sign > 0 else "negative"] = stop or {"deg": sign * 90.0, "reason": "servo window"}
    out["limits"] = limits
    rows = sorted(out["sweep"] + [{"theta": 0.0, "gap_mm": out["gap_at_stl_mm"],
                                   **{f"side{s}_{q}": 0.0 for s in SIDES for q in ("gear", "finger", "bar")}}],
                  key=lambda r: r["theta"])
    out["sweep"] = rows
    th = np.array([r["theta"] for r in rows])
    fit = {}
    for s in SIDES:
        for q in ("finger", "bar"):
            y = np.array([r[f"side{s}_{q}"] for r in rows])
            m = float(th @ y / (th @ th))
            fit[f"side{s}_{q}"] = {"multiplier": m, "max_residual_deg": float(np.abs(y - m * th).max())}
    out["linear_mimic_fit"] = fit
    if args.json:
        args.json.write_text(json.dumps(out, indent=1))
    print(json.dumps({k: v for k, v in out.items() if k != "sweep"}, indent=1))
    print("gap range mm:", round(min(r["gap_mm"] for r in rows), 2), "..", round(max(r["gap_mm"] for r in rows), 2))


if __name__ == "__main__":
    main()
