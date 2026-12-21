#!/usr/bin/env python3
"""Plot commanded versus actual sweep traces. Reads existing JSON only."""

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from check_fk import Urdf  # noqa: E402

TRACE = ROOT / "experiments/2026-12-20-phase7-translation-sweep/traces"
OUT = ROOT / "experiments/2026-12-20-phase7-contact-jamming/plots"
URDF = Urdf(str(ROOT / "simulation/isaac/output/rj45_arm.urdf"))
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
PORT_AXIS = np.array([-1.0, 0.0, 0.0])
CASES = [
    (0, "zero / success"),
    (4, "src0 100% / penetration"),
    (9, "src1 100% / 17 deg tilt"),
    (14, "src2 100% / 18 deg tilt"),
    (19, "src3 100% / penetration"),
]


def load(i):
    return json.loads((TRACE / f"trial_{i:02d}.json").read_text())["trace"]


def series(tr, key, idx=None):
    if idx is None:
        return np.array([s[key] for s in tr], float)
    return np.array([s[key][idx] for s in tr], float)


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def commanded_tool_tilt(q_des_deg):
    qd = {name: np.radians(val) for name, val in zip(ARM, q_des_deg)}
    axis = URDF.fk(qd, "tool0")[:3, 2]
    return axis_err_deg(axis, PORT_AXIS)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(5, 4, figsize=(14, 14), sharex=False)
    for row, (tid, title) in enumerate(CASES):
        tr = load(tid)
        step = np.array([s["step"] for s in tr])
        ax = axes[row, 0]
        for idx, name in enumerate(("up", "lat", "depth")):
            ax.plot(step, series(tr, "tip_mm", idx), label=f"true {name}")
            ax.plot(step, series(tr, "fk_tip_mm", idx), "--", label=f"FK {name}")
        ax.set_ylabel("mm")
        ax.set_title(f"{title}: EE position")
        if row == 0:
            ax.legend(fontsize=7, ncol=2)
        ax = axes[row, 1]
        ax.plot(step, series(tr, "tilt_deg"), label="true tilt")
        ax.set_ylabel("deg")
        ax.set_title("plug-port tilt")
        ax = axes[row, 2]
        for j in range(5):
            ax.plot(step, [s["joint_deg"][j] for s in tr], label=f"q{j+1}")
            ax.plot(step, [s["q_des_deg"][j] for s in tr], "--", label=f"qdes{j+1}")
        ax.set_ylabel("deg")
        ax.set_title("joints measured vs q_des")
        if row == 0:
            ax.legend(fontsize=6, ncol=2)
        ax = axes[row, 3]
        ax.plot(step, series(tr, "tip_mm", 2), label="true depth")
        ax.plot(step, series(tr, "fk_tip_mm", 2), "--", label="FK depth")
        ax.set_ylabel("mm")
        ax.set_title("insertion depth")
        if row == 0:
            ax.legend(fontsize=7)
        for col in range(4):
            axes[row, col].set_xlabel("step")
            axes[row, col].grid(True, alpha=0.3)
    fig.tight_layout()
    path = OUT / "sweep_commanded_vs_actual.png"
    fig.savefig(path, dpi=120)
    print(path)

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    for ax, (tid, title) in zip(axes.ravel(), CASES[1:]):
        tr = load(tid)
        step = np.array([s["step"] for s in tr])
        err = [float(np.max(np.abs(np.array(s["joint_deg"]) - np.array(s["q_des_deg"])))) for s in tr]
        ax.plot(step, series(tr, "tip_mm", 2), label="true depth mm")
        ax.plot(step, series(tr, "fk_tip_mm", 2), "--", label="FK depth mm")
        ax2 = ax.twinx()
        ax2.plot(step, series(tr, "tilt_deg"), color="C3", label="tilt deg")
        ax2.plot(step, err, color="C4", label="max |q-qdes| deg")
        ax.set_title(title)
        ax.set_xlabel("step")
        ax.set_ylabel("depth mm")
        ax2.set_ylabel("deg")
        ax.grid(True, alpha=0.3)
        lines, labels = ax.get_legend_handles_labels()
        lines2, labels2 = ax2.get_legend_handles_labels()
        ax.legend(lines + lines2, labels + labels2, fontsize=7)
    fig.tight_layout()
    path = OUT / "sweep_depth_tilt_joint_error.png"
    fig.savefig(path, dpi=120)
    print(path)

    fig, axes = plt.subplots(5, 1, figsize=(8, 12), sharex=False)
    for ax, (tid, title) in zip(axes, CASES):
        tr = load(tid)
        step = np.array([s["step"] for s in tr])
        ax.plot(step, series(tr, "tilt_deg"), label="actual plug-port tilt")
        ax.plot(step, [commanded_tool_tilt(s["q_des_deg"]) for s in tr], "--",
                label="commanded tool-port tilt from FK(q_des)")
        ax.set_title(title)
        ax.set_ylabel("deg")
        ax.set_xlabel("step")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)
    fig.tight_layout()
    path = OUT / "sweep_commanded_vs_actual_orientation.png"
    fig.savefig(path, dpi=120)
    print(path)


if __name__ == "__main__":
    main()
