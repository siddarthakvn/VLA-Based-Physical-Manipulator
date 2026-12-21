"""Analytical gravity-torque feed-forward from rj45_arm.urdf (ADR 0005 §7).

The Phase 3 Isaac Sim drives are ideal PD without a built-in gravity term, so
holding a pose q produces steady sag:  q_meas ≈ q_cmd - tau_g(q) / Kp.
Calibrating Kp_inv = bias_meas / tau_g(q_ref) ONCE at a free-space pose gives
exact pose-dependent gravity compensation across ANY trajectory q(s) without
contact windup or hardcoded lookup tables.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
import numpy as np

from check_fk import rpy_matrix, rot

ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


class UrdfGravityModel:
    def __init__(self, urdf_path):
        root = ET.parse(str(urdf_path)).getroot()
        self.links = {}
        for link in root.findall("link"):
            name = link.attrib["name"]
            iner = link.find("inertial")
            if iner is None:
                continue
            mass = float(iner.find("mass").attrib["value"])
            orig = iner.find("origin")
            xyz = np.array([float(x) for x in orig.attrib.get("xyz", "0 0 0").split()]) if orig is not None else np.zeros(3)
            self.links[name] = (mass, xyz)

        self.joints = {}
        self.children = {}
        for j in root.findall("joint"):
            name = j.attrib["name"]
            jtype = j.attrib["type"]
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            orig = j.find("origin")
            xyz = np.array([float(x) for x in orig.attrib.get("xyz", "0 0 0").split()]) if orig is not None else np.zeros(3)
            rpy = np.array([float(x) for x in orig.attrib.get("rpy", "0 0 0").split()]) if orig is not None else np.zeros(3)
            ax = j.find("axis")
            axis = np.array([float(x) for x in ax.attrib["xyz"].split()]) if ax is not None else np.array([0.0, 0.0, 1.0])
            axis = axis / np.linalg.norm(axis)
            self.joints[name] = {"type": jtype, "parent": parent, "child": child, "xyz": xyz, "rpy": rpy, "axis": axis}
            self.children.setdefault(parent, []).append(name)

    def _subtree_fk(self, q_dict):
        """Return world transforms of every link, plus (origin, axis) of ARM joints."""
        T_link = {"base_link": np.eye(4)}
        j_info = {}
        stack = ["base_link"]
        while stack:
            parent = stack.pop()
            Tp = T_link[parent]
            for jn in self.children.get(parent, []):
                j = self.joints[jn]
                step = np.eye(4)
                step[:3, :3] = rpy_matrix(*j["rpy"])
                step[:3, 3] = j["xyz"]
                Tj = Tp @ step
                if j["type"] == "revolute":
                    ang = float(q_dict.get(jn, 0.0))
                    if jn in ARM:
                        j_info[jn] = (Tj[:3, 3].copy(), Tj[:3, :3] @ j["axis"])
                    m = np.eye(4)
                    m[:3, :3] = rot(j["axis"], ang)
                    Tj = Tj @ m
                T_link[j["child"]] = Tj
                stack.append(j["child"])
        return T_link, j_info

    def _descendants(self, root_link):
        out = [root_link]
        stack = [root_link]
        while stack:
            lk = stack.pop()
            for jn in self.children.get(lk, []):
                ch = self.joints[jn]["child"]
                out.append(ch)
                stack.append(ch)
        return out

    def gravity_torque(self, q_deg: np.ndarray, gripper_deg: float = 8.43) -> np.ndarray:
        """Generalized gravity holding torque tau_g(q) (Nm) needed to resist gravity.

        Matches sign convention: bias_deg = +K_inv * tau_g(q).
        """
        qd = {n: np.radians(float(v)) for n, v in zip(ARM, q_deg)}
        qd["gripper_joint"] = np.radians(gripper_deg)
        # Apply linear mimic for gripper followers (matches URDF)
        qd["gripper_gear_1_joint"] = -1.0 * qd["gripper_joint"]
        qd["gripper_bar_1_joint"] = -1.21579 * qd["gripper_joint"]
        qd["gripper_bar_2_joint"] = 1.215793 * qd["gripper_joint"]
        qd["gripper_finger_1_joint"] = 1.111603 * qd["gripper_joint"]
        qd["gripper_finger_2_joint"] = -1.111605 * qd["gripper_joint"]

        T_link, j_info = self._subtree_fk(qd)
        g_vec = np.array([0.0, 0.0, -9.81])
        tau = np.zeros(5)
        for i, jn in enumerate(ARM):
            orig, axis = j_info[jn]
            child = self.joints[jn]["child"]
            t_g = 0.0
            for lk in self._descendants(child):
                if lk not in self.links:
                    continue
                mass, com_local = self.links[lk]
                T = T_link[lk]
                com_w = T[:3, 3] + T[:3, :3] @ com_local
                # Torque applied BY gravity on subtree = (com - orig) x (m * g)
                # Holding torque needed from drive = -axis . ((com - orig) x (m * g))
                t_g += float(-np.dot(axis, np.cross(com_w - orig, mass * g_vec)))
            tau[i] = t_g
        return tau

    def fit_gain(self, q_ref_deg: np.ndarray, bias_ref_deg: np.ndarray, gripper_deg: float = 8.43) -> np.ndarray:
        """Return effective 1/Kp (deg / Nm) per joint, guarding near-zero torque axes."""
        tau = self.gravity_torque(q_ref_deg, gripper_deg)
        gains = np.zeros(5)
        for i in range(5):
            if abs(tau[i]) > 1e-4:
                gains[i] = float(bias_ref_deg[i]) / float(tau[i])
        return gains

    def predict_bias(self, q_deg: np.ndarray, gains_deg_per_nm: np.ndarray, bias_fallback: np.ndarray, gripper_deg: float = 8.43) -> np.ndarray:
        tau = self.gravity_torque(q_deg, gripper_deg)
        out = np.asarray(bias_fallback, float).copy()
        for i in range(5):
            if abs(gains_deg_per_nm[i]) > 0.0:
                out[i] = float(gains_deg_per_nm[i] * tau[i])
        return out
