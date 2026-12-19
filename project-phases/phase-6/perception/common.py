"""Shared pieces for Phase 4 socket localization (ADR 0004).

A localizer may use only what the real robot would have: the image, the calibrated intrinsics and
hand-eye (camera_calibration_sim.json), the arm's joint angles through URDF FK (T_base_link5 in the
labels), the fixture design (dimensions, marker offset) and the nominal port pose as a prior.
True poses in the labels are for scoring only.
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATASET = ROOT / "simulation/isaac/output/dataset"
CALIB = ROOT / "robot/reports/data/camera_calibration_sim.json"
DESIGN = ROOT / "robot/reports/data/rj45_fixture_design.json"
SCENE_CHECK = ROOT / "robot/reports/data/isaac_scene_check.json"
GRIPPER_MASK_GRASP = ROOT / "simulation/isaac/output/calibration/gripper_mask_grasp.png"
URDF = ROOT / "simulation/isaac/output/rj45_arm.urdf"  # xacro-expanded rj45_arm_description
RESOLUTION = (640, 480)


def load_split(split):
    rows = [json.loads(l) for l in open(DATASET / split / "labels.jsonl")]
    for r in rows:
        r["path"] = str(DATASET / split / r["image"])
        for k, v in list(r.items()):
            if k.startswith("T_") and v is not None:
                r[k] = np.array(v)
    return rows


class Calibration:
    """Calibrated camera (stage 1 intrinsics, stage 2 refined hand-eye) - not the true values."""

    def __init__(self):
        c = json.loads(CALIB.read_text())
        i = c["intrinsics"][c["intrinsics_used"]]
        self.K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.0]])
        self.dist = np.array(i["dist_k1_k2_p1_p2_k3"], float)
        self.T_link5_cam = np.array(c["handeye"]["refined_joint"]["T_link5_camera_optical"])


class Fixture:
    """Design geometry (DEFINITION / cited dimensions) and the nominal port pose (prior)."""

    def __init__(self):
        d = json.loads(DESIGN.read_text())
        s = json.loads(SCENE_CHECK.read_text())
        dim = {k: v["value"] / 1000.0 for k, v in d["dimensions_mm"].items()}
        self.W, self.H = dim["jack_opening_width"], dim["jack_opening_height"]
        self.marker_size = s["marker"]["size_mm"] / 1000.0
        self.marker_id = s["marker"]["id"]
        self.marker_dict = s["marker"]["dictionary"]
        self.T_port_marker = np.array(s["marker"]["T_port_marker"])
        z = np.array(s["port_z_axis"], float)
        x = np.array([0, 0, 1.0])
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2] = x, np.cross(z, x), z
        T[:3, 3] = np.array(s["port_position_mm"]) / 1000.0
        self.T_base_port_nominal = T
        w, h = self.W / 2, self.H / 2
        # Opening corners in the port frame (x up, y lateral, z into the jack); TL as seen from the arm.
        self.opening = {"port_tl": (h, -w, 0), "port_tr": (h, w, 0), "port_br": (-h, w, 0), "port_bl": (-h, -w, 0)}


class Plug:
    """Held-plug design geometry (cited dimensions) and the nominal grasp (prior)."""

    def __init__(self):
        sys.path.insert(0, str(ROOT / "scripts"))
        from check_fk import Urdf

        d = json.loads(DESIGN.read_text())
        dim = {k: v["value"] / 1000.0 for k, v in d["dimensions_mm"].items()}
        self.W, self.H, self.L = dim["plug_width"], dim["plug_body_height"], dim["plug_length"]
        u = Urdf(str(URDF))
        self.T_link5_tool0 = inv(u.fk({}, "link_5")) @ u.fk({}, "tool0")
        self.T_tool0_tip_nominal = se3(np.eye(3), (0, 0, d["plug_tip_from_tool0_mm"][2] / 1000.0))
        w, h = self.W / 2, self.H / 2
        # Top-face corners in the plug_tip frame (x up, y jaw axis, z forward): nose pair, then back pair.
        self.top_face = {"nose_l": (h, -w, 0), "nose_r": (h, w, 0),
                         "back_r": (h, w, -self.L), "back_l": (h, -w, -self.L)}


def prior_cam_plug(calib, plug):
    """Where the plug tip should be in the camera with the nominal grasp (constant: the camera is on link_5)."""
    return inv(calib.T_link5_cam) @ plug.T_link5_tool0 @ plug.T_tool0_tip_nominal


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R.T, -R.T @ t
    return out


def prior_cam_port(row, calib, fixture):
    """Where the port should be in the camera, from FK + hand-eye + the nominal fixture pose."""
    return inv(row["T_base_link5"] @ calib.T_link5_cam) @ fixture.T_base_port_nominal


def project(K, T_cam_obj, pts):
    p = (T_cam_obj @ np.c_[np.asarray(pts, float), np.ones(len(pts))].T)[:3]
    uv = (K @ p).T
    return uv[:, :2] / uv[:, 2:]


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def pose_error(T_est, T_true):
    """Position error expressed in the TRUE port frame (up, lateral, depth) in mm, and rotation
    error in degrees: total, and the part about the port z axis (roll in the wall)."""
    d = T_true[:3, :3].T @ (T_est[:3, 3] - T_true[:3, 3]) * 1000
    R = T_true[:3, :3].T @ T_est[:3, :3]
    return {"up_mm": float(d[0]), "lateral_mm": float(d[1]), "depth_mm": float(d[2]),
            "rot_deg": rot_deg(R), "roll_deg": float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))}


def se3(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.ravel(t)
    return T
