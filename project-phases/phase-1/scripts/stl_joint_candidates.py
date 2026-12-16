#!/usr/bin/env python3
"""Candidate joint geometry for the brazo-robotico STL set.

Builds on stl_geometry_audit.py. Every axis comes from fitted circles or a
least-squares cylinder; nothing is hand-placed. The output feeds
robot/reports/ASSEMBLY_JOINT_ANALYSIS.md. A candidate here is not a verified
joint: the acceptance rule stays in robot/ROBOT_SPEC.md.

Usage: python3 scripts/stl_joint_candidates.py <stl_dir> [--json out.json]
Requires only numpy.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from stl_geometry_audit import find_circles, read_stl, weld

# base_link definition from robot/ROBOT_SPEC.md (file frame, mm)
BASE_ORIGIN = np.array([40.779253, 93.1076, 92.879566])
FILE_TO_BASE = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)

# Seeds select circle groups only; fitted values replace them.
SEEDS = {
    "joint_1": ("Eje Central", BASE_ORIGIN, np.array([0, 1.0, 0])),
    "shoulder": ("Antebrazo", np.array([27.04, 163.56, 80.0]), np.array([0, 0, 1.0])),
    "elbow": ("Antebrazo", np.array([31.14, 283.49, 80.0]), np.array([0, 0, 1.0])),
    "wrist_roll": ("Muneca", np.array([-55.03, 301.89, 105.37]), np.array([0.978, -0.209, 0])),
}
SEED_RADIUS_MM = 0.1
SERVO_GRID_RADIUS = {"Base": 1.5, "Eje Central": 1.3, "Brazo": 1.3}


def to_base(p):
    return FILE_TO_BASE @ (np.asarray(p) - BASE_ORIGIN)


def dir_to_base(d):
    return FILE_TO_BASE @ np.asarray(d)


def unit(v):
    return v / np.linalg.norm(v)


def canon(n):
    return n if n[np.argmax(np.abs(n))] > 0 else -n


def line_dist(p, n, q):
    d = q - p
    return float(np.linalg.norm(d - (d @ n) * n))


def closest_points(p1, d1, p2, d2):
    w = p1 - p2
    a, b, c, d, e = d1 @ d1, d1 @ d2, d2 @ d2, d1 @ w, d2 @ w
    den = a * c - b * b
    if abs(den) < 1e-12:
        return p1, p2 + ((p1 - p2) @ d2) * d2
    s, t = (b * e - c * d) / den, (a * e - b * d) / den
    return p1 + s * d1, p2 + t * d2


def axis_from_circles(circles, seed_pt, seed_dir):
    seed_dir = unit(seed_dir)
    group = [c for c in circles
             if abs(abs(np.array(c["normal"]) @ seed_dir) - 1) < 1e-3
             and line_dist(seed_pt, seed_dir, np.array(c["center"])) < SEED_RADIUS_MM]
    centers = np.array([c["center"] for c in group])
    n = canon(unit(np.mean([canon(np.array(c["normal"])) for c in group], axis=0)))
    p = centers.mean(0)
    spread = max(line_dist(p, n, c) for c in centers)
    return p, n, group, spread


def unique_holes(centers, normal, tol=0.05):
    out = []
    for h in centers:
        if not any(line_dist(u, normal, h) < tol for u in out):
            out.append(h)
    return np.array(out)


def grid_offset(holes, normal, axis_pt):
    c = holes.mean(0)
    x = holes - c
    x = x - np.outer(x @ normal, normal)
    long_dir = np.linalg.svd(x)[2][0]
    across = np.cross(normal, long_dir)
    d = axis_pt - c
    d = d - (d @ normal) * normal
    pair = sorted(np.linalg.norm(x[i] - x[j]) for i in range(len(holes)) for j in range(i + 1, len(holes)))
    return {"hole_spacings_mm": [round(float(s), 4) for s in pair],
            "axis_along_long_side_mm": float(abs(d @ long_dir)),
            "axis_across_mm": float(abs(d @ across))}


def cylinder_fit(v, p, n, iters=40):
    ref = [0, 0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0, 0]
    e1 = unit(np.cross(n, ref))
    e2 = np.cross(n, e1)

    def res(x):
        pp = p + x[0] * e1 + x[1] * e2
        nn = unit(n + x[2] * e1 + x[3] * e2)
        d = v - pp
        return np.linalg.norm(d - np.outer(d @ nn, nn), axis=1) - x[4]

    d = v - p
    x = np.array([0, 0, 0, 0, np.linalg.norm(d - np.outer(d @ n, n), axis=1).mean()])
    for _ in range(iters):
        r = res(x)
        jac = np.column_stack([(res(x + h) - r) / 1e-6 for h in np.eye(5) * 1e-6])
        dx = np.linalg.lstsq(jac, -r, rcond=None)[0]
        x += dx
        if np.abs(dx).max() < 1e-10:
            break
    pp = p + x[0] * e1 + x[1] * e2
    nn = unit(n + x[2] * e1 + x[3] * e2)
    r = res(x)
    return pp, nn, float(x[4]), float(np.sqrt((r ** 2).mean())), float(np.abs(r).max())


def ring_fit(v, center, n, radius, band=0.05):
    """Circle fit to vertices within `band` of a cylinder of `radius` about (center, n)."""
    a = unit(np.cross(n, [1.0, 0, 0] if abs(n[0]) < 0.9 else [0, 1.0, 0]))
    b = np.cross(n, a)
    q = v - center
    x, y = q @ a, q @ b
    sel = np.abs(np.hypot(x, y) - radius) < band
    if sel.sum() < 3:
        return {"vertices": int(sel.sum())}
    m = np.column_stack([x[sel], y[sel], np.ones(sel.sum())])
    s = np.linalg.lstsq(m, x[sel] ** 2 + y[sel] ** 2, rcond=None)[0]
    cx, cy = s[0] / 2, s[1] / 2
    r = float(np.sqrt(s[2] + cx * cx + cy * cy))
    return {"vertices": int(sel.sum()), "radius_mm": r, "center_offset_mm": float(np.hypot(cx, cy)),
            "max_err_mm": float(np.abs(np.hypot(x[sel] - cx, y[sel] - cy) - r).max())}


def local_extent(v, origin, x_dir, z_dir):
    x = unit(x_dir - (x_dir @ z_dir) * z_dir)
    rot = np.vstack([x, np.cross(z_dir, x), z_dir])
    q = (v - origin) @ rot.T
    return q.min(0).tolist(), q.max(0).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl_dir", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    mesh, circles = {}, {}
    for f in sorted(args.stl_dir.glob("*.stl")):
        v, fc = weld(read_stl(f))
        mesh[f.stem] = v
        circles[f.stem] = find_circles(v, fc)

    out = {"axes": {}, "relations": {}, "servo_grids": {}, "wrist": {}, "links": {}, "gripper": {}}
    ax = {}
    for name, (part, seed_pt, seed_dir) in SEEDS.items():
        p, n, group, spread = axis_from_circles(circles[part], seed_pt, seed_dir)
        ax[name] = (p, n)
        out["axes"][name] = {
            "part": part, "point_file": p.tolist(), "dir_file": n.tolist(),
            "point_base": to_base(p).tolist(), "dir_base": dir_to_base(n).tolist(),
            "radii": sorted({round(c["radius"], 4) for c in group}),
            "circles": len(group), "center_spread_mm": spread,
            "max_radial_err_mm": max(c["max_radial_err"] for c in group),
        }

    sh_p, sh_n = ax["shoulder"]
    el_p, el_n = ax["elbow"]
    ro_p, ro_n = ax["wrist_roll"]
    j1_p, j1_n = ax["joint_1"]

    sh_on, j1_on = closest_points(sh_p, sh_n, j1_p, j1_n)
    el_on, ro_on = closest_points(el_p, el_n, ro_p, ro_n)
    sh_station = sh_p + ((el_on - el_p) @ el_n) * sh_n
    toward_wrist = -ro_n
    link2 = el_on - sh_station
    out["relations"] = {
        "joint_1_vs_shoulder_angle_deg": float(np.degrees(np.arccos(abs(j1_n @ sh_n)))),
        "joint_1_to_shoulder_distance_mm": float(np.linalg.norm(sh_on - j1_on)),
        "shoulder_point_nearest_joint_1_base": to_base(sh_on).tolist(),
        "shoulder_vs_elbow_angle_deg": float(np.degrees(np.arccos(min(1.0, abs(sh_n @ el_n))))),
        "shoulder_to_elbow_distance_mm": float(np.linalg.norm(link2)),
        "shoulder_point_at_arm_station_base": to_base(sh_station).tolist(),
        "elbow_point_nearest_roll_base": to_base(el_on).tolist(),
        "elbow_vs_roll_angle_deg": float(np.degrees(np.arccos(abs(el_n @ ro_n)))),
        "elbow_to_roll_distance_mm": float(np.linalg.norm(el_on - ro_on)),
        "arm_station_offset_from_joint_1_mm": float((el_on - BASE_ORIGIN) @ sh_n),
        "stl_pose_link2_tilt_from_file_up_deg": float(np.degrees(np.arccos(unit(link2) @ [0, 1, 0]))),
        "stl_pose_roll_axis_elevation_deg": float(np.degrees(np.arcsin(toward_wrist[1]))),
        "stl_pose_link2_to_link3_angle_deg": float(np.degrees(np.arccos(unit(link2) @ toward_wrist))),
    }

    axis_for_grid = {"Base": (j1_p, "joint_1"), "Eje Central": (sh_p, "shoulder"), "Brazo": (el_p, "elbow")}
    for part, rad in SERVO_GRID_RADIUS.items():
        ref_n = j1_n if part == "Base" else sh_n
        cs = [c for c in circles[part] if abs(c["radius"] - rad) < 1e-3
              and abs(abs(np.array(c["normal"]) @ ref_n) - 1) < 1e-3]
        if part == "Base":
            cs = [c for c in cs if 60 < c["center"][1] < 90]
        holes = unique_holes([np.array(c["center"]) for c in cs], ref_n)
        g = grid_offset(holes, ref_n, axis_for_grid[part][0])
        g.update({"axis": axis_for_grid[part][1], "hole_radius_mm": rad, "holes": len(holes)})
        out["servo_grids"][part] = g

    v = mesh["Brazo"]
    d = v - ro_p
    t = d @ ro_n
    r = np.linalg.norm(d - np.outer(t, ro_n), axis=1)
    sel = (r > 18.85) & (r < 19.15) & (t > 0.5) & (t < 106)
    cp, cn, cr, rms, mx = cylinder_fit(v[sel], ro_p, ro_n)
    off = cp - ro_p
    pins = [c for c in circles["Brazo"] if abs(c["radius"] - 1.0) < 1e-3]
    e1 = unit(np.array([0, 0, 1.0]) - ro_n[2] * ro_n)
    e2 = np.cross(ro_n, e1)
    radial = sorted({round(float((np.array(c["center"]) - ro_p) @ e2), 3) for c in pins})
    out["wrist"] = {
        "brazo_tube_fit_radius_mm": cr, "brazo_tube_fit_rms_mm": rms, "brazo_tube_fit_max_mm": mx,
        "brazo_tube_vs_roll_angle_deg": float(np.degrees(np.arccos(min(1.0, abs(cn @ ro_n))))),
        "brazo_tube_vs_roll_offset_mm": float(np.linalg.norm(off - (off @ ro_n) * ro_n)),
        "brazo_tube_vertices": int(sel.sum()),
        "brazo_pin_radial_positions_mm": radial,
        "brazo_pin_plane_offset_mm": float(max(abs((np.array(c["center"]) - ro_p) @ e1) for c in pins)),
        "elbow_station_on_roll_mm": float((ro_on - ro_p) @ ro_n),
        "muneca_feature_stations_mm": sorted({round(float((np.array(c["center"]) - ro_p) @ ro_n), 4)
                                               for c in circles["Muneca"]
                                               if abs(abs(np.array(c["normal"]) @ ro_n) - 1) < 1e-4}),
    }

    link_frames = {
        "Eje Central": (BASE_ORIGIN, np.array([1.0, 0, 0]), np.array([0, 1.0, 0])),
        "Antebrazo": (sh_station, link2, sh_n),
        "Brazo": (ro_p, toward_wrist, sh_n),
        "Muneca": (ro_p, toward_wrist, sh_n),
    }
    for part, (o, x, z) in link_frames.items():
        lo, hi = local_extent(mesh[part], o, x, unit(z))
        out["links"][part] = {"min": lo, "max": hi, "extent": (np.array(hi) - np.array(lo)).tolist()}

    def pin(part, other):
        for c in circles[part]:
            for k in circles[other]:
                if abs(abs(np.array(c["normal"]) @ np.array(k["normal"])) - 1) < 1e-4 and \
                        line_dist(np.array(c["center"]), unit(np.array(c["normal"])), np.array(k["center"])) < 1e-3:
                    return np.array(c["center"])
        return None

    def gear_center(part, radius):
        return np.array(next(c["center"] for c in circles[part] if abs(c["radius"] - radius) < 1e-3))

    g1, g2 = pin("Base de la garra", "Engranaje1"), gear_center("Engranaje2", 2.4)
    b1, b2 = pin("Base de la garra", "Barra1"), pin("Base de la garra", "Barra2")
    p1, p2 = pin("Barra1", "Pinza1"), pin("Barra2", "Pinza2")
    q1, q2 = pin("Engranaje1", "Pinza1"), pin("Engranaje2", "Pinza2")
    plane = lambda a, b: float(np.linalg.norm((a - b)[[0, 2]]))
    gpair = unique_holes([np.array(c["center"]) for c in circles["Base de la garra"]
                          if abs(c["radius"] - 1.0) < 1e-3], np.array([0, 1.0, 0]))
    mid = gpair.mean(0)
    u = unit((gpair[1] - gpair[0]) * [1, 0, 1])
    w = (g2 - mid) * [1, 0, 1]
    out["gripper"] = {
        "gear_center_distance_mm": plane(g1, g2),
        "side_1": {"ground_link": plane(g1, b1), "gear_arm": plane(g1, q1), "finger": plane(q1, p1), "bar": plane(b1, p1)},
        "side_2": {"ground_link": plane(g2, b2), "gear_arm": plane(g2, q2), "finger": plane(q2, p2), "bar": plane(b2, p2)},
        "servo_pair_spacing_mm": plane(gpair[0], gpair[1]),
        "driven_gear_axis_from_pair_midpoint_mm": float(abs(w @ u)),
        "driven_gear_axis_off_pair_line_mm": float(np.linalg.norm(w - (w @ u) * u)),
    }
    for part in ("Muneca", "Base de la garra"):
        nn = np.array([c for c in circles[part] if abs(c["radius"] - 1.0) < 1e-3][0]["normal"])
        h = unique_holes([np.array(c["center"]) for c in circles[part] if abs(c["radius"] - 1.0) < 1e-3], unit(nn))
        out["gripper"][f"{part}_2mm_hole_pair_spacing_mm"] = line_dist(h[0], unit(nn), h[1])

    # Second wrist servo: body on the Muneca 27.6 mm pair, horn on Base de la garra.
    mc = [c for c in circles["Muneca"] if abs(c["radius"] - 1.0) < 1e-3]
    pn = canon(unit(np.mean([canon(np.array(c["normal"])) for c in mc], axis=0)))
    mh = unique_holes([np.array(c["center"]) for c in mc], pn)
    mh = np.array([h - ((h - mh[0]) @ pn) * pn for h in mh])
    mmid = mh.mean(0)
    mu = unit(mh[1] - mh[0])
    shafts = {}
    for k in (5.0, 5.3):
        for sign in (1, -1):
            s = mmid + sign * k * mu
            on_shaft, on_roll = closest_points(s, pn, ro_p, ro_n)
            shafts[f"{'+' if sign > 0 else '-'}{k}"] = {
                "shaft_point_base": to_base(on_shaft).tolist(),
                "distance_to_roll_axis_mm": float(np.linalg.norm(on_shaft - on_roll)),
                "station_from_elbow_along_roll_mm": float((on_roll - ro_on) @ toward_wrist),
                "muneca_r19_boss": ring_fit(mesh["Muneca"], on_shaft, pn, 19.0),
            }
    horn = [c for c in circles["Base de la garra"] if abs(c["radius"] - 2.5) < 1e-3][0]
    hc, hn = np.array(horn["center"]), unit(np.array(horn["normal"]))
    screws = [np.array(c["center"]) for c in circles["Base de la garra"]
              if abs(c["radius"] - 1.3) < 1e-3 and abs(abs(np.array(c["normal"]) @ hn) - 1) < 1e-4]
    out["wrist_pitch"] = {
        "muneca_pair_spacing_mm": float(np.linalg.norm(mh[1] - mh[0])),
        "shaft_dir_base": dir_to_base(pn).tolist(),
        "shaft_vs_roll_angle_deg": float(np.degrees(np.arccos(abs(pn @ ro_n)))),
        "shaft_vs_shoulder_angle_deg": float(np.degrees(np.arccos(min(1.0, abs(pn @ sh_n))))),
        "pair_line_vs_roll_angle_deg": float(np.degrees(np.arccos(min(1.0, abs(mu @ ro_n))))),
        "shaft_candidates": shafts,
        "claw_horn_radius_mm": horn["radius"],
        "claw_horn_center_file": hc.tolist(),
        "claw_horn_screw_offsets_mm": sorted({round(float(np.linalg.norm((s - hc) - ((s - hc) @ hn) * hn)), 4)
                                              for s in screws}),
        "claw_horn_vs_finger_pins_angle_deg": float(np.degrees(np.arccos(abs(hn @ [0, 1.0, 0])))),
        "claw_r19_disc": ring_fit(mesh["Base de la garra"], hc, hn, 19.0),
    }

    if args.json:
        args.json.write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
