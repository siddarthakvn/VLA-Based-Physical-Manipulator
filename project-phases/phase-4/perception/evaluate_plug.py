#!/usr/bin/env python3
"""Score held-plug localizers and the plug-to-port offset against the true poses (ADR 0004).

  ~/isaacsim-511-env/bin/python perception/evaluate_plug.py --split val    # development
  ~/isaacsim-511-env/bin/python perception/evaluate_plug.py --split test   # final numbers, run once
Writes robot/reports/data/plug_eval_<split>.json.

Plug errors (true plug_tip frame: up = x, lateral = y, along = z, in mm; rotation in degrees):
  camera   T_cam_plug_tip estimate vs truth: the perception itself
  tool0    through the calibrated hand-eye and URDF link_5 -> tool0 (the ADR output
           T_tool0_plug_tip); includes the injected camera-mount residual
Plug tip in the port frame (what insertion needs; vs the label tip_in_port_mm), on jack images:
  no_perception        nominal port and nominal grasp
  M1+nominal_grasp     port from M1 through FK + hand-eye; plug from FK with the nominal grasp
  M1+<P> same image    port and plug both from the same image: the mount and hand-eye cancel
"""

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, Calibration, Fixture, Plug, inv, load_split, pose_error, prior_cam_plug,  # noqa: E402
                    prior_cam_port)
from localizers import MarkerLocalizer, PlugEdgeLocalizer  # noqa: E402

TARGET_PLUG_P95_MM = {"up_mm": 0.5, "lateral_mm": 0.5}
DIST_BINS = {"far (tip 25-50 mm out)": (-60, -25), "mid (12-25 mm)": (-25, -12), "near (2-12 mm)": (-12, 0)}


class NominalGrasp:
    name = "P0_nominal_grasp"

    def __call__(self, img, prior):
        return {"valid": True, "method": self.name, "T_cam_plug_tip": prior}


def stats(errs, keys=("up_mm", "lateral_mm", "depth_mm", "rot_deg")):
    if not errs:
        return None
    out = {}
    for k in keys:
        a = np.abs([e[k] for e in errs])
        out[k] = {"median": float(np.median(a)), "p95": float(np.percentile(a, 95)), "max": float(a.max())}
    return out


def rel_err(est_mm, true_mm):
    d = np.asarray(est_mm) - np.asarray(true_mm)
    return {"up_mm": float(d[0]), "lateral_mm": float(d[1]), "depth_mm": float(d[2])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--split", default="val", choices=("val", "test", "train"))
    ap.add_argument("--methods", default="p0,p1a,p1b,p1bmap")
    args = ap.parse_args()
    calib, fixture, plug = Calibration(), Fixture(), Plug()
    rows = load_split(args.split)
    reg = {"p0": lambda: NominalGrasp(), "p1a": lambda: PlugEdgeLocalizer(calib, plug)}
    if "p1b" in args.methods:
        from keypoint_net import PlugKeypointLocalizer
        reg["p1b"] = lambda: PlugKeypointLocalizer(calib, plug, mode="pnp")
        reg["p1bmap"] = lambda: PlugKeypointLocalizer(calib, plug, mode="map")
    methods = [reg[k]() for k in args.methods.split(",") if k in reg]
    m1 = MarkerLocalizer(calib, fixture)
    prior_plug = prior_cam_plug(calib, plug)
    tip_nom_in_link5 = plug.T_link5_tool0 @ plug.T_tool0_tip_nominal

    port = {}
    for r in rows:
        if r["negative"]:
            continue
        out = m1(cv2.imread(r["path"]), prior_cam_port(r, calib, fixture))
        port[r["image"]] = out["T_cam_port"] if out["valid"] else None

    # Baselines that do not depend on the plug localizer.
    base = {"no_perception": [], "M1+nominal_grasp": []}
    for r in rows:
        if r["negative"]:
            continue
        tip_base = r["T_base_link5"] @ tip_nom_in_link5
        base["no_perception"].append(rel_err((inv(fixture.T_base_port_nominal) @ tip_base)[:3, 3] * 1000,
                                             r["tip_in_port_mm"]))
        if port[r["image"]] is not None:
            port_base = r["T_base_link5"] @ calib.T_link5_cam @ port[r["image"]]
            base["M1+nominal_grasp"].append(rel_err((inv(port_base) @ tip_base)[:3, 3] * 1000, r["tip_in_port_mm"]))

    res = {}
    rel = {k: {"n": len(v), "errors": stats(v, ("up_mm", "lateral_mm", "depth_mm"))} for k, v in base.items()}
    for m in methods:
        recs = []
        for r in rows:
            img = cv2.imread(r["path"])
            t0 = time.perf_counter()
            out = m(img, prior_plug)
            dt = (time.perf_counter() - t0) * 1000
            rec = {"image": r["image"], "valid": out["valid"], "ms": dt}
            if out["valid"]:
                T = out["T_cam_plug_tip"]
                rec["camera"] = pose_error(T, r["T_camera_plug_tip"])
                T_tool0 = inv(plug.T_link5_tool0) @ calib.T_link5_cam @ T
                rec["tool0"] = pose_error(T_tool0, r["T_tool0_plug_tip"])
                if not r["negative"] and port[r["image"]] is not None:
                    Tp = port[r["image"]]
                    rec["tip_in_port"] = rel_err((inv(Tp) @ T)[:3, 3] * 1000, r["tip_in_port_mm"])
                    # Same vector port -> tip, expressed in the TRUE port axes: removes the port
                    # rotation error and leaves the two position errors.
                    R = r["T_camera_port"][:3, :3]
                    v_true = R.T @ (r["T_camera_plug_tip"][:3, 3] - r["T_camera_port"][:3, 3])
                    rec["tip_in_port_position_only"] = rel_err(R.T @ (T[:3, 3] - Tp[:3, 3]) * 1000, v_true * 1000)
                    rec["tip_depth_mm"] = r["tip_in_port_mm"][2]
            recs.append(rec)
        ok = [x for x in recs if x["valid"]]
        s = {"images": len(recs), "valid_rate": len(ok) / len(recs),
             "ms_median": float(np.median([x["ms"] for x in recs])),
             "camera": stats([x["camera"] for x in ok]), "tool0": stats([x["tool0"] for x in ok])}
        s["meets_plug_target_camera_p95"] = {k: s["camera"][k]["p95"] <= v for k, v in TARGET_PLUG_P95_MM.items()}
        tp = [x for x in ok if "tip_in_port" in x]
        k3 = ("up_mm", "lateral_mm", "depth_mm")
        rel[f"M1+{m.name} same image"] = {
            "n": len(tp), "errors": stats([x["tip_in_port"] for x in tp], k3),
            "position_only": stats([x["tip_in_port_position_only"] for x in tp], k3),
            "by_distance": {b: stats([x["tip_in_port"] for x in tp if lo <= x["tip_depth_mm"] < hi], k3)
                            for b, (lo, hi) in DIST_BINS.items()}}
        res[m.name] = {"summary": s, "records": recs}
        p95 = lambda d: {k: round(v["p95"], 2) for k, v in d.items()}
        print(m.name, f"valid {s['valid_rate']:.3f} ms {s['ms_median']:.1f}", "camera p95", p95(s["camera"]),
              "tool0 p95", p95(s["tool0"]), flush=True)
    for k, v in rel.items():
        print("tip_in_port", k, v["n"], {a: (round(b["median"], 2), round(b["p95"], 2)) for a, b in v["errors"].items()})
    out = {"label": "MEASUREMENT (simulation): held-plug localization and plug tip in the port frame vs truth",
           "split": args.split, "n_images": len(rows), "plug_target_p95_mm": TARGET_PLUG_P95_MM,
           "axes": "plug: up = plug_tip x, lateral = y, depth = along the plug (z); tip_in_port: port x, y, z",
           "methods": res, "tip_in_port": rel}
    path = ROOT / f"robot/reports/data/plug_eval_{args.split}.json"
    path.write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)))


if __name__ == "__main__":
    main()
