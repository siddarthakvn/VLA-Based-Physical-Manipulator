#!/usr/bin/env python3
"""Score socket localizers on a dataset split against the true poses (ADR 0004 section 4).

  ~/isaacsim-511-env/bin/python perception/evaluate.py --split val     # development
  ~/isaacsim-511-env/bin/python perception/evaluate.py --split test    # final numbers, run once
Writes robot/reports/data/localization_eval_<split>.json.

Errors are given in the true port frame (up, lateral, depth) in two frames of reference:
  camera  T_cam_port estimate vs truth: the perception itself
  base    through FK + calibrated hand-eye vs the true T_base_port: includes the camera-mount
          residual the dataset injects (+-1 mm, +-1 deg) and the calibration error
"""

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (GRIPPER_MASK_GRASP, ROOT, Calibration, Fixture, inv, load_split, pose_error,  # noqa: E402
                    prior_cam_port)
from localizers import MarkerLocalizer, OpeningLocalizer  # noqa: E402

TARGETS_P95 = {"up_mm": 1.0, "lateral_mm": 1.0, "depth_mm": 2.0, "rot_deg": 2.0}
DIST_BINS = {"far (tip 25-50 mm out)": (-60, -25), "mid (12-25 mm)": (-25, -12), "near (2-12 mm)": (-12, 0)}


class PriorOnly:
    """No perception: the nominal fixture pose seen through FK + hand-eye."""
    name = "prior_only"

    def __call__(self, img, prior):
        return {"valid": True, "method": self.name, "T_cam_port": prior}


def m2_threshold(calib, fixture, mask):
    """Edge-score acceptance threshold from the TRAIN split's no-jack frames (max score + 10 %),
    so val and test stay unseen."""
    m = OpeningLocalizer(calib, fixture, mask)
    neg = [r for r in load_split("train") if r["negative"]]
    scores = [m(cv2.imread(r["path"]), prior_cam_port(r, calib, fixture))["quality"] for r in neg]
    thr = 1.1 * max(scores)
    print(f"M2 threshold {thr:.4f} from {len(neg)} train negatives", flush=True)
    return thr


def summarize(errs):
    if not errs:
        return None
    out = {}
    for k in ("up_mm", "lateral_mm", "depth_mm", "rot_deg"):
        a = np.abs([e[k] for e in errs])
        out[k] = {"median": float(np.median(a)), "p95": float(np.percentile(a, 95)), "max": float(a.max())}
    out["meets_targets_p95"] = {k: out[k]["p95"] <= v for k, v in TARGETS_P95.items()}
    return out


def evaluate(methods, rows, calib, fixture):
    res = {}
    for m in methods:
        recs = []
        for r in rows:
            img = cv2.imread(r["path"])
            prior = prior_cam_port(r, calib, fixture)
            t0 = time.perf_counter()
            out = m(img, prior)
            dt = (time.perf_counter() - t0) * 1000
            rec = {"image": r["image"], "negative": r["negative"], "valid": out["valid"], "ms": dt,
                   "tip_depth_mm": None if r["negative"] else r["tip_in_port_mm"][2]}
            if out["valid"] and not r["negative"]:
                T_base = r["T_base_link5"] @ calib.T_link5_cam
                for key, tag in (("T_cam_port", ""), ("T_cam_port_full", "_full")):
                    if key in out:
                        rec["camera" + tag] = pose_error(out[key], r["T_camera_port"])
                        rec["base" + tag] = pose_error(T_base @ out[key], r["T_base_port"])
                rec["corners_used"] = out.get("corners_used")
                rec["quality"] = out.get("quality")
            recs.append(rec)
        pos = [x for x in recs if not x["negative"]]
        neg = [x for x in recs if x["negative"]]
        ok = [x for x in pos if x["valid"]]
        s = {"positives": len(pos), "negatives": len(neg),
             "detection_rate": len(ok) / max(1, len(pos)),
             "false_detection_rate": sum(x["valid"] for x in neg) / max(1, len(neg)),
             "ms_median": float(np.median([x["ms"] for x in recs])),
             "camera": summarize([x["camera"] for x in ok]),
             "base": summarize([x["base"] for x in ok]),
             "by_distance_camera": {b: summarize([x["camera"] for x in ok if lo <= x["tip_depth_mm"] < hi])
                                    for b, (lo, hi) in DIST_BINS.items()},
             "detection_by_distance": {b: (lambda p: sum(x["valid"] for x in p) / max(1, len(p)))(
                 [x for x in pos if lo <= x["tip_depth_mm"] < hi]) for b, (lo, hi) in DIST_BINS.items()}}
        full = [x for x in ok if "camera_full" in x]
        if full:
            s["full_pnp_subset"] = {"n": len(full), "camera": summarize([x["camera_full"] for x in full]),
                                    "camera_rotation_prior_same_subset": summarize([x["camera"] for x in full])}
        if any(x.get("corners_used") for x in ok):
            s["corners_used_counts"] = {str(k): sum(x.get("corners_used") == k for x in ok) for k in (2, 4)}
        res[m.name] = {"summary": s, "records": recs}
        print(m.name, json.dumps({k: s[k] for k in ("detection_rate", "false_detection_rate", "ms_median")}),
              "camera p95", {k: round(v["p95"], 2) for k, v in (s["camera"] or {}).items() if k != "meets_targets_p95"},
              "base p95", {k: round(v["p95"], 2) for k, v in (s["base"] or {}).items() if k != "meets_targets_p95"},
              flush=True)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--split", default="val", choices=("val", "test", "train"))
    ap.add_argument("--methods", default="prior,m1raw,m1,m2,m2nogate,m3")
    args = ap.parse_args()
    calib, fixture = Calibration(), Fixture()
    rows = load_split(args.split)
    mask = cv2.imread(str(GRIPPER_MASK_GRASP), cv2.IMREAD_GRAYSCALE)
    reg = {"prior": lambda: PriorOnly(), "m1": lambda: MarkerLocalizer(calib, fixture),
           "m1raw": lambda: MarkerLocalizer(calib, fixture, refine_edges=False),
           "m2": lambda: OpeningLocalizer(calib, fixture, mask, threshold=m2_threshold(calib, fixture, mask)),
           "m2nogate": lambda: OpeningLocalizer(calib, fixture, mask, threshold=None, name="M2_opening_no_gate")}
    if "m3" in args.methods:
        from keypoint_net import KeypointLocalizer
        reg["m3"] = lambda: KeypointLocalizer(calib, fixture)
    methods = [reg[k]() for k in args.methods.split(",") if k in reg]
    res = evaluate(methods, rows, calib, fixture)
    out = {"label": "MEASUREMENT (simulation): localization vs true poses", "split": args.split,
           "n_images": len(rows), "targets_p95": TARGETS_P95,
           "inputs": "image, calibrated K/dist and hand-eye, FK of joint angles, fixture design, nominal prior",
           "methods": res}
    path = ROOT / f"robot/reports/data/localization_eval_{args.split}.json"
    path.write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o)))


if __name__ == "__main__":
    main()
