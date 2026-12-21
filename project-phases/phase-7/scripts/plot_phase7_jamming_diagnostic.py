#!/usr/bin/env python3
"""Plots for the Phase 7 contact and axis diagnostics. Reads measured JSON only."""

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_fk import Urdf  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CONTACT_TRACE = ROOT / "experiments/2026-12-20-phase7-contact-jamming/traces"
AXIS_REPORT = ROOT / "robot/reports/data/phase7_axis_isolation.json"
AXIS_CFG = ROOT / "robot/reports/data/phase7_axis_isolation_config.json"
OUT = ROOT / "experiments/2026-12-20-phase7-contact-jamming/plots"
AXIS_OUT = ROOT / "experiments/2026-12-20-phase7-axis-isolation/plots"
URDF = Urdf(str(ROOT / "simulation/isaac/output/rj45_arm.urdf"))
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


def load_trace(path):
    return json.loads(path.read_text())["trace"]


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def commanded_tool_tilt(q_des_deg, port_axis):
    qd = {name: np.radians(val) for name, val in zip(ARM, q_des_deg)}
    axis = URDF.fk(qd, "tool0")[:3, 2]
    return axis_err_deg(axis, port_axis)


def plot_contact_repeats():
    OUT.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(4, 4, figsize=(14, 12))
    titles = [
        "src0 100% penetration",
        "src1 100% 17 deg tilt",
        "src2 100% 18 deg tilt",
        "src3 100% penetration",
    ]
    for row in range(4):
        tr = load_trace(CONTACT_TRACE / f"trial_{row:02d}.json")
        step = np.array([s["step"] for s in tr])
        ax = axes[row, 0]
        for idx, name in enumerate(("up", "lat", "depth")):
            ax.plot(step, [s["tip_mm"][idx] for s in tr], label=f"true {name}")
            ax.plot(step, [s["fk_tip_mm"][idx] for s in tr], "--", label=f"FK {name}")
        ax.set_title(f"{titles[row]}: EE position")
        ax.set_ylabel("mm")
        if row == 0:
            ax.legend(fontsize=7, ncol=2)
        ax = axes[row, 1]
        ax.plot(step, [s["tilt_deg"] for s in tr])
        ax.set_title("plug-port tilt")
        ax.set_ylabel("deg")
        ax = axes[row, 2]
        for j in range(5):
            ax.plot(step, [s["joint_deg"][j] for s in tr], label=f"q{j+1}")
            ax.plot(step, [s["q_des_deg"][j] for s in tr], "--")
        ax.set_title("joints measured vs q_des")
        ax.set_ylabel("deg")
        ax = axes[row, 3]
        ax.plot(step, [s["tip_mm"][2] for s in tr], label="true depth")
        ax.plot(step, [s["fk_tip_mm"][2] for s in tr], "--", label="FK depth")
        ax.set_title("insertion depth")
        ax.set_ylabel("mm")
        if row == 0:
            ax.legend(fontsize=7)
        for col in range(4):
            axes[row, col].set_xlabel("step")
            axes[row, col].grid(True, alpha=0.3)
    fig.tight_layout()
    path = OUT / "contact_commanded_vs_actual.png"
    fig.savefig(path, dpi=120)
    print(path)

    fig, axes = plt.subplots(4, 1, figsize=(8, 10), sharex=False)
    for ax, row in zip(axes, range(4)):
        tr = load_trace(CONTACT_TRACE / f"trial_{row:02d}.json")
        step = np.array([s["step"] for s in tr])
        ax.plot(step, [s["tilt_deg"] for s in tr], label="actual plug-port tilt")
        ax.plot(step, [axis_err_deg(s["tool_axis_world"], s["port_axis_world"]) for s in tr],
                label="actual tool-port tilt")
        ax.plot(step, [commanded_tool_tilt(s["q_des_deg"], s["port_axis_world"]) for s in tr],
                "--", label="commanded tool-port tilt from FK(q_des)")
        ax.set_title(titles[row])
        ax.set_ylabel("deg")
        ax.set_xlabel("step")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
    fig.tight_layout()
    path = OUT / "contact_commanded_vs_actual_orientation.png"
    fig.savefig(path, dpi=120)
    print(path)


def plot_axis():
    AXIS_OUT.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(AXIS_CFG.read_text())
    rep = json.loads(AXIS_REPORT.read_text())
    rows = [r for r in rep["rows"] if r.get("axis") in ("X", "Y", "Z")]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    colors = {"X": "C0", "Y": "C1", "Z": "C2"}
    for axis in ("X", "Y", "Z"):
        xs, ys, oks = [], [], []
        for r in rows:
            if r["axis"] != axis:
                continue
            mag = abs(r["jack_shift_mm"][{"X": 0, "Y": 1, "Z": 2}[axis]])
            xs.append(mag)
            ys.append(1 if r["success"] else 0)
        ax.scatter(xs, ys, label=axis, c=colors[axis], s=60)
    ax.set_yticks([0, 1])
    ax.set_yticklabels(["fail", "success"])
    ax.set_xlabel("absolute world-axis shift mm")
    ax.set_title("Single-axis diagnostic, tested points only")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    path = AXIS_OUT / "axis_success_vs_shift.png"
    fig.savefig(path, dpi=120)
    print(path)

    fig, ax = plt.subplots(figsize=(9, 4.5))
    labels = []
    success = []
    for trial, row in zip(cfg["trials"], rep["rows"]):
        if trial["id"] == 0:
            labels.append("zero")
        else:
            labels.append(f"{trial['source_id']}{trial['axis']}{int(trial['magnitude']*100)}")
        success.append(1 if row["success"] else 0)
    ax.bar(range(len(success)), [1] * len(success), color=["C2" if s else "C3" for s in success])
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=90, fontsize=7)
    ax.set_yticks([])
    ax.set_title("Axis isolation trial outcomes: green success, red fail")
    fig.tight_layout()
    path = AXIS_OUT / "axis_trial_outcomes.png"
    fig.savefig(path, dpi=120)
    print(path)


if __name__ == "__main__":
    plot_contact_repeats()
    plot_axis()
