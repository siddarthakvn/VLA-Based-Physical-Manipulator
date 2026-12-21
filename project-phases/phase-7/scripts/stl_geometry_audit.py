#!/usr/bin/env python3
"""Read-only geometry audit of the brazo-robotico STL set.

Reports per-part bounding boxes and volumes, circular edge loops (hole rims,
shaft ends) fitted by least squares, and pairs of circles on different parts
that share an axis in the file frame. It does not modify the meshes and does
not decide which axes are joints.

Usage: python3 scripts/stl_geometry_audit.py <stl_dir> [--json out.json]
Requires only numpy.
"""

import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

WELD_DECIMALS = 4  # mm; STL vertices are float32
SHARP_DEG = 20.0
MIN_LOOP_VERTS = 8
CIRCLE_ACCEPT_MM = 0.01  # max radial error kept in the report
AXIS_ANGLE_DEG = 0.5
AXIS_DIST_MM = 0.05


def read_stl(path):
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * n != len(data):
        raise ValueError(f"{path.name}: not a binary STL")
    rec = np.frombuffer(data, dtype=np.uint8, count=50 * n, offset=84).reshape(n, 50)
    tri = rec[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
    return tri


def weld(tri):
    flat = tri.reshape(-1, 3)
    keys = np.round(flat, WELD_DECIMALS)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    faces = inv.reshape(-1, 3)
    verts = np.zeros_like(uniq)
    np.add.at(verts, inv, flat)
    counts = np.bincount(inv, minlength=len(uniq))[:, None]
    return verts / counts, faces


def mesh_stats(verts, faces):
    v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    cross = np.cross(v1 - v0, v2 - v0)
    area = 0.5 * np.linalg.norm(cross, axis=1)
    signed = np.einsum("ij,ij->i", v0, np.cross(v1, v2)) / 6.0
    volume = signed.sum()
    centroid = (signed[:, None] * (v0 + v1 + v2) / 4.0).sum(0) / volume if volume else None
    edges = np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]]), axis=1)
    _, ecount = np.unique(edges, axis=0, return_counts=True)
    return {
        "triangles": int(len(faces)),
        "bbox_min": verts.min(0).tolist(),
        "bbox_max": verts.max(0).tolist(),
        "extent": (verts.max(0) - verts.min(0)).tolist(),
        "surface_area_mm2": float(area.sum()),
        "volume_mm3": float(abs(volume)),
        "centroid": centroid.tolist() if centroid is not None else None,
        "watertight": bool(np.all(ecount == 2)),
        "nonmanifold_edges": int(np.sum(ecount > 2)),
        "boundary_edges": int(np.sum(ecount == 1)),
    }


def sharp_edges(verts, faces):
    v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    n = np.cross(v1 - v0, v2 - v0)
    norm = np.linalg.norm(n, axis=1)
    good = norm > 1e-12
    n[good] /= norm[good][:, None]
    e = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    fid = np.tile(np.arange(len(faces)), 3)
    e = np.sort(e, axis=1)
    order = np.lexsort((e[:, 1], e[:, 0]))
    e, fid = e[order], fid[order]
    same = np.all(e[1:] == e[:-1], axis=1)
    cos_lim = np.cos(np.radians(SHARP_DEG))
    out = []
    i = 0
    while i < len(e):
        j = i + 1
        while j < len(e) and same[j - 1]:
            j += 1
        if j - i != 2:
            out.append(e[i])
        elif np.dot(n[fid[i]], n[fid[i + 1]]) < cos_lim:
            out.append(e[i])
        i = j
    return np.array(out, dtype=np.int64).reshape(-1, 2)


def components(edges):
    adj = {}
    for a, b in edges:
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)
    seen, comps = set(), []
    for start in adj:
        if start in seen:
            continue
        stack, comp = [start], []
        seen.add(start)
        while stack:
            v = stack.pop()
            comp.append(v)
            for w in adj[v]:
                if w not in seen:
                    seen.add(w)
                    stack.append(w)
        comps.append((comp, all(len(adj[v]) == 2 for v in comp)))
    return comps


def fit_circle(pts):
    c = pts.mean(0)
    _, s, vt = np.linalg.svd(pts - c)
    normal = vt[2]
    planar = float(np.abs((pts - c) @ normal).max())
    u, v = vt[0], vt[1]
    xy = np.column_stack([(pts - c) @ u, (pts - c) @ v])
    a = np.column_stack([2 * xy, np.ones(len(xy))])
    b = (xy ** 2).sum(1)
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy = sol[0], sol[1]
    r = np.sqrt(sol[2] + cx ** 2 + cy ** 2)
    center = c + cx * u + cy * v
    rad = np.linalg.norm(xy - [cx, cy], axis=1)
    if normal[np.argmax(np.abs(normal))] < 0:
        normal = -normal
    return center, normal, float(r), float(np.abs(rad - r).max()), planar


def find_circles(verts, faces):
    out = []
    for comp, closed in components(sharp_edges(verts, faces)):
        if len(comp) < MIN_LOOP_VERTS:
            continue
        pts = verts[comp]
        center, normal, r, err, planar = fit_circle(pts)
        if err > CIRCLE_ACCEPT_MM or planar > CIRCLE_ACCEPT_MM or r < 0.5:
            continue
        out.append({
            "center": center.tolist(), "normal": normal.tolist(), "radius": r,
            "max_radial_err": err, "max_planar_err": planar,
            "verts": len(comp), "closed_loop": closed,
        })
    return out


def axis_relation(c1, c2):
    n1, n2 = np.array(c1["normal"]), np.array(c2["normal"])
    ang = np.degrees(np.arccos(min(1.0, abs(float(n1 @ n2)))))
    d = np.array(c2["center"]) - np.array(c1["center"])
    perp = d - (d @ n1) * n1
    return ang, float(np.linalg.norm(perp)), float(d @ n1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    files = sorted(args.stl_dir.glob("*.stl"))
    if not files:
        sys.exit(f"no STL files in {args.stl_dir}")
    report = {"source_dir": str(args.stl_dir), "parts": {}, "shared_axes": []}
    for f in files:
        verts, faces = weld(read_stl(f))
        stats = mesh_stats(verts, faces)
        stats["circles"] = find_circles(verts, faces)
        report["parts"][f.stem] = stats
    names = list(report["parts"])
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            for ca in report["parts"][a]["circles"]:
                for cb in report["parts"][b]["circles"]:
                    ang, dist, axial = axis_relation(ca, cb)
                    if ang <= AXIS_ANGLE_DEG and dist <= AXIS_DIST_MM:
                        report["shared_axes"].append({
                            "part_a": a, "part_b": b,
                            "center_a": ca["center"], "center_b": cb["center"],
                            "axis": ca["normal"], "radius_a": ca["radius"], "radius_b": cb["radius"],
                            "angle_deg": ang, "axis_distance_mm": dist, "axial_offset_mm": axial,
                            "err_a": ca["max_radial_err"], "err_b": cb["max_radial_err"],
                        })
    if args.json:
        args.json.write_text(json.dumps(report, indent=1))
    for name, s in report["parts"].items():
        ext = s["extent"]
        print(f"{name:24s} tris={s['triangles']:6d} extent=({ext[0]:7.2f},{ext[1]:7.2f},{ext[2]:7.2f}) "
              f"vol={s['volume_mm3'] / 1000:8.2f}cm3 watertight={s['watertight']} circles={len(s['circles'])}")
    print(f"shared axes across parts: {len(report['shared_axes'])}")


if __name__ == "__main__":
    main()
