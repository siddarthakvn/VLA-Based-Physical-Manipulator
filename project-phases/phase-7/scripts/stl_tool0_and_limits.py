#!/usr/bin/env python3
"""Computed tool0 and collision-limited joint ranges for the brazo-robotico STL set.

Uses the joint axes accepted in ADR 0002 (robot/reports/data/stl_joint_candidates.json).
The gripper is not mounted in the STL export, so it is placed on the joint_5 axis
by an explicit convention (claw pointing straight along the forearm) and a stated
disc gap. Every result is a computation on meshes, not a measurement of the arm.

Collision test: surface samples of the moving links, pushed 0.3 mm into their own
part, are tested for being inside any static part (vertical-ray parity; every STL
is closed) or below the table plane under the legs. A sample that is already
inside at the STL pose does not count. Each joint is swept on its own; the other
joints stay in the STL pose.

Usage: python3 scripts/stl_tool0_and_limits.py <stl_dir> [--json out.json] [--gap 1.0]
Requires only numpy.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from stl_geometry_audit import read_stl

ROOT = Path(__file__).resolve().parent.parent
CAND = json.loads((ROOT / "robot/reports/data/stl_joint_candidates.json").read_text())
BASE_ORIGIN = np.array([40.779253, 93.1076, 92.879566])
FILE_TO_BASE = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)

LINKS = {
    "base_link": ["Base", "Tapa Base", "Pata1", "Pata2", "Pata3", "Pata4", "Pata5"],
    "link_1": ["Eje Central", "Tapa Eje"],
    "link_2": ["Antebrazo"],
    "link_3": ["Brazo", "Seguro de servomotor"],
    "link_4": ["Muneca"],
    "link_5": ["Base de la garra", "Engranaje1", "Engranaje2", "Barra1", "Barra2", "Pinza1", "Pinza2"],
}
CHAIN = ["base_link", "link_1", "link_2", "link_3", "link_4", "link_5"]
CLAW = set(LINKS["link_5"])
MUNECA_BOSS_FACE_H = -14.2   # Muneca flat boss face along the joint_5 axis, from the shaft point (STL)
CLAW_SLOT_FACE_Z = 2.5       # claw disc face with the horn slot, above the horn-hole level (STL)
COLUMN_MM = 0.25
INSET_MM = 0.3
COARSE_DEG = 1.0
FINE_DEG = 0.1
NEW_HIT_THRESHOLD = 5
# Contacts this close to a joint's own axis are that joint's bearing faces (horn seat,
# side walls, disc-on-boss), which slide by design. Radii follow the seat sizes in the
# analysis report: Eje Central rim r = 49, Antebrazo seats r = 16, Muneca rim r = 19,
# claw disc r = 19.
BEARING_RADIUS_MM = {"joint_1": 50.0, "joint_2": 20.0, "joint_3": 20.0, "joint_4": 20.5, "joint_5": 20.0}


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def to_base(p):
    return (np.asarray(p) - BASE_ORIGIN) @ FILE_TO_BASE.T


def rot(axis, ang):
    k = unit(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * kx + (1 - np.cos(ang)) * kx @ kx


def inset_samples(tri, per_mm2, rng):
    """Area samples moved INSET_MM along each triangle's inward normal."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    cr = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(cr, axis=1)
    keep = area > 1e-9
    a, b, c, cr, area = a[keep], b[keep], c[keep], cr[keep], area[keep]
    nrm = cr / (2 * area[:, None])
    n = np.maximum(rng.poisson(area * per_mm2), 1)
    idx = np.repeat(np.arange(len(a)), n)
    s, t = rng.random(len(idx)), rng.random(len(idx))
    f = s + t > 1
    s[f], t[f] = 1 - s[f], 1 - t[f]
    pts = a[idx] + s[:, None] * (b[idx] - a[idx]) + t[:, None] * (c[idx] - a[idx])
    return pts - INSET_MM * nrm[idx]


class Solid:
    """Point-in-mesh test by counting crossings of a +Z ray on a COLUMN_MM grid."""

    def __init__(self, tri):
        self.lo, self.hi = tri.reshape(-1, 3).min(0) - 1, tri.reshape(-1, 3).max(0) + 1
        a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
        g = COLUMN_MM
        x0 = np.floor(np.minimum(np.minimum(a[:, 0], b[:, 0]), c[:, 0]) / g).astype(np.int64)
        x1 = np.floor(np.maximum(np.maximum(a[:, 0], b[:, 0]), c[:, 0]) / g).astype(np.int64)
        y0 = np.floor(np.minimum(np.minimum(a[:, 1], b[:, 1]), c[:, 1]) / g).astype(np.int64)
        y1 = np.floor(np.maximum(np.maximum(a[:, 1], b[:, 1]), c[:, 1]) / g).astype(np.int64)
        keys, zs = [], []
        for dx in range(int((x1 - x0).max()) + 1):
            for dy in range(int((y1 - y0).max()) + 1):
                ix, iy = x0 + dx, y0 + dy
                ok = (ix <= x1) & (iy <= y1)
                if not ok.any():
                    continue
                px, py = (ix[ok] + 0.5) * g, (iy[ok] + 0.5) * g
                A, B, C = a[ok], b[ok], c[ok]
                d = (B[:, 0] - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (B[:, 1] - A[:, 1])
                nz = np.abs(d) > 1e-12
                d = np.where(nz, d, 1.0)
                u = ((px - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (py - A[:, 1])) / d
                v = ((B[:, 0] - A[:, 0]) * (py - A[:, 1]) - (px - A[:, 0]) * (B[:, 1] - A[:, 1])) / d
                inside = nz & (u >= 0) & (v >= 0) & (u + v < 1)
                z = A[:, 2] + u * (B[:, 2] - A[:, 2]) + v * (C[:, 2] - A[:, 2])
                keys.append(self._key(ix[ok][inside], iy[ok][inside]))
                zs.append(z[inside])
        k, z = np.concatenate(keys), np.concatenate(zs)
        self.comp = np.sort(k * 1e5 + (z + 1000.0))
        self.keys = np.floor(self.comp / 1e5).astype(np.int64)

    @staticmethod
    def _key(ix, iy):
        return (ix + 100000) * 200000 + (iy + 100000)

    def contains(self, p):
        out = np.zeros(len(p), bool)
        m = np.all((p >= self.lo) & (p <= self.hi), axis=1)
        if not m.any():
            return out
        q = p[m]
        k = self._key(np.floor(q[:, 0] / COLUMN_MM).astype(np.int64), np.floor(q[:, 1] / COLUMN_MM).astype(np.int64))
        hi = np.searchsorted(self.keys, k, side="right")
        above = hi - np.searchsorted(self.comp, k * 1e5 + (q[:, 2] + 1000.0))
        out[m] = (above % 2) == 1
        return out


def claw_transform(gap):
    """Rigid map from the gripper's STL coordinates to arm STL (file) coordinates."""
    wp = CAND["wrist_pitch"]
    pn = unit(FILE_TO_BASE.T @ np.array(wp["shaft_dir_base"]))
    shaft = FILE_TO_BASE.T @ np.array(wp["shaft_candidates"]["-5.0"]["shaft_point_base"]) + BASE_ORIGIN
    hc = np.array(wp["claw_horn_center_file"])
    toward_wrist = -unit(FILE_TO_BASE.T @ np.array(CAND["axes"]["wrist_roll"]["dir_base"]))
    return pn, shaft, hc, toward_wrist, gap


def build_claw_map(stl_dir, gap):
    pn, shaft, hc, toward_wrist, gap = claw_transform(gap)
    fingers = np.vstack([read_stl(stl_dir / f"Pinza{i}.stl").reshape(-1, 3) for i in (1, 2)])
    zc = np.array([0, 0, 1.0])
    uc = fingers.mean(0) - hc
    uc = unit(uc - (uc @ zc) * zc)
    ua = unit(toward_wrist - (toward_wrist @ pn) * pn)
    bc = np.column_stack([uc, np.cross(zc, uc), zc])
    ba = np.column_stack([ua, np.cross(pn, ua), pn])
    r = ba @ bc.T
    horn_level_h = MUNECA_BOSS_FACE_H - gap - CLAW_SLOT_FACE_Z
    origin = shaft + horn_level_h * pn
    return lambda p: (np.asarray(p) - hc) @ r.T + origin, {
        "claw_long_axis_claw_frame": uc.tolist(), "horn_level_on_joint5_mm": horn_level_h, "gap_mm": gap}


def load_links(stl_dir, claw_map):
    parts = {}
    for link, names in LINKS.items():
        parts[link] = {}
        for name in names:
            t = read_stl(stl_dir / f"{name}.stl")
            if name in CLAW:
                t = claw_map(t.reshape(-1, 3)).reshape(-1, 3, 3)
            t = to_base(t.reshape(-1, 3)).reshape(-1, 3, 3)
            a, b, c = t[:, 0], t[:, 1], t[:, 2]
            if np.einsum("ij,ij->i", a, np.cross(b, c)).sum() < 0:
                t = t[:, ::-1]
            parts[link][name] = t
    return parts


def joint_axes():
    ax, rel, wp = CAND["axes"], CAND["relations"], CAND["wrist_pitch"]
    return {
        "joint_1": (np.zeros(3), np.array([0, 0, 1.0])),
        "joint_2": (np.array(rel["shoulder_point_at_arm_station_base"]), np.array(ax["shoulder"]["dir_base"])),
        "joint_3": (np.array(rel["elbow_point_nearest_roll_base"]), np.array(ax["elbow"]["dir_base"])),
        "joint_4": (np.array(ax["wrist_roll"]["point_base"]), np.array(ax["wrist_roll"]["dir_base"])),
        "joint_5": (np.array(wp["shaft_candidates"]["-5.0"]["shaft_point_base"]), np.array(wp["shaft_dir_base"])),
    }


def sweep(moving, owner, solids, floor_z, p, n, bearing_r):
    n = unit(n)
    d = moving - p
    radial = np.linalg.norm(d - np.outer(d @ n, n), axis=1)
    check = radial >= bearing_r

    def hit_at(deg):
        q = (moving - p) @ rot(n, np.radians(deg)).T + p
        inside = np.zeros(len(q), bool)
        who = np.full(len(q), "", dtype=object)
        for name, s in solids.items():
            h = s.contains(q) & ~inside
            inside |= h
            who[h] = name
        floor = q[:, 2] < floor_z
        who[floor & ~inside] = "table"
        return (inside & check) | floor, who, q

    base, _, _ = hit_at(0.0)
    out = {"inside_at_stl_pose": int(base.sum())}
    if base.any():
        axial = d @ n
        lo, hi = axial[base].min() - 0.5, axial[base].max() + 0.5
        check &= ~((axial >= lo) & (axial <= hi))
        out["face_slab_ignored_axial_mm"] = [round(float(lo), 2), round(float(hi), 2)]
        base, _, _ = hit_at(0.0)

    def new_hits(deg):
        h, who, q = hit_at(deg)
        return h & ~base, who, q

    for sign in (1, -1):
        limit, prev = None, 0.0
        for k in range(1, int(180 / COARSE_DEG) + 1):
            deg = sign * k * COARSE_DEG
            if new_hits(deg)[0].sum() >= NEW_HIT_THRESHOLD:
                fine = prev
                while abs(fine) < abs(deg):
                    nxt = fine + sign * FINE_DEG
                    new, who, q = new_hits(nxt)
                    if new.sum() >= NEW_HIT_THRESHOLD:
                        pairs = {}
                        for m, o in zip(owner[new], who[new]):
                            pairs[f"{m} -> {o}"] = pairs.get(f"{m} -> {o}", 0) + 1
                        limit = {"deg": round(fine, 2), "contact_points": int(new.sum()),
                                 "contact_pairs": pairs, "contact_centroid_base_mm": q[new].mean(0).round(1).tolist()}
                        break
                    fine = nxt
                if limit is None:
                    limit = {"deg": round(deg - sign * FINE_DEG, 2), "note": "fine search did not reproduce coarse hit"}
                break
            prev = deg
        out["positive" if sign > 0 else "negative"] = limit
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--gap", type=float, default=1.0, help="assumed gap between claw disc and Muneca boss face, mm")
    args = ap.parse_args()
    rng = np.random.default_rng(0)

    claw_map, claw_info = build_claw_map(args.stl_dir, args.gap)
    parts = load_links(args.stl_dir, claw_map)
    samples = {(lk, nm): inset_samples(t, 2.0, rng) for lk, ps in parts.items() for nm, t in ps.items()}
    solids = {nm: Solid(t) for ps in parts.values() for nm, t in ps.items()}
    axes = joint_axes()
    floor_z = float(np.concatenate([t.reshape(-1, 3) for t in parts["base_link"].values()])[:, 2].min())

    p5, n5 = axes["joint_5"]
    toward_wrist = -unit(np.array(CAND["axes"]["wrist_roll"]["dir_base"]))
    fwd = unit(toward_wrist - (toward_wrist @ n5) * n5)
    up = np.cross(fwd, n5)
    tips = []
    for name in ("Pinza1", "Pinza2"):
        v = to_base(claw_map(read_stl(args.stl_dir / f"{name}.stl").reshape(-1, 3)))
        s = (v - p5) @ fwd
        tips.append(v[s > s.max() - 1.0].mean(0))
    tool0 = 0.5 * (tips[0] + tips[1])
    d = tool0 - p5
    out = {
        "claw_placement": claw_info | {
            "convention": "claw disc on the joint_5 horn, slot face toward Muneca, fingers pointing along the forearm"},
        "tool0": {
            "definition": "midpoint of the two fingertip ends (vertices within 1 mm of each finger's farthest point), fingers at the STL opening",
            "point_base_mm": tool0.round(3).tolist(),
            "from_joint5_forward_mm": float(d @ fwd), "from_joint5_along_axis_mm": float(d @ n5),
            "from_joint5_up_mm": float(d @ up),
            "fingertip_gap_mm": float(np.linalg.norm(tips[0] - tips[1])),
            "fingertips_base_mm": [t.round(3).tolist() for t in tips],
        },
        "collision_sweep": {"method": "inset surface samples inside another part (ray parity) or below table",
                            "inset_mm": INSET_MM, "column_mm": COLUMN_MM, "coarse_deg": COARSE_DEG,
                            "fine_deg": FINE_DEG, "new_hit_threshold": NEW_HIT_THRESHOLD,
                            "floor_z_base_mm": floor_z, "sign": "right-hand rotation about each axis direction below"},
        "joints": {},
    }
    for i, j in enumerate(["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]):
        p, n = axes[j]
        mov_keys = [k for k in samples if k[0] in CHAIN[i + 1:]]
        moving = np.vstack([samples[k] for k in mov_keys])
        owner = np.concatenate([np.full(len(samples[k]), k[1], dtype=object) for k in mov_keys])
        static = {nm: solids[nm] for lk in CHAIN[:i + 1] for nm in parts[lk]}
        rng_ = sweep(moving, owner, static, floor_z, p, n, BEARING_RADIUS_MM[j])
        out["joints"][j] = {"axis_dir_base": n.tolist(), "axis_point_base": p.tolist(),
                            "bearing_radius_ignored_mm": BEARING_RADIUS_MM[j], "range_from_stl_pose_deg": rng_}

    if args.json:
        args.json.write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
