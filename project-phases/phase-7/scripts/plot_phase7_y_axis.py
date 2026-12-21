#!/usr/bin/env python3
"""Plot the eight Phase 7 Y-only trajectories. Reads measured JSON only."""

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

REPORT = ROOT / "robot/reports/data/phase7_axis_isolation.json"
CONFIG = ROOT / "robot/reports/data/phase7_axis_isolation_config.json"
OUT = ROOT / "experiments/2026-12-20-phase7-y-axis/plots"
URDF = Urdf(str(ROOT / "simulation/isaac/output/rj45_arm.urdf"))
ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


def axis_err_deg(a, b):
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def commanded_tool_tilt(q_des_deg, port_axis):
    qd = {name: np.radians(val) for name, val in zip(ARM, q_des_deg)}
    return axis_err_deg(URDF.fk(qd, "tool0")[:3, 2], port_axis)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(CONFIG.read_text())
    rep = json.loads(REPORT.read_text())
    cases = []
    for trial, row in zip(cfg["trials"], rep["rows"]):
        if trial["axis"] == "Y":
            cases.append((trial, row))

    fig, axes = plt.subplots(8, 4, figsize=(14, 18))
    for i, (trial, row) in enumerate(cases):
        tr = json.loads((ROOT / row["trace"]).read_text())["trace"]
        step = np.array([s["step"] for s in tr])
        title = f"src{trial['source_id']} Y={trial['jack_shift_mm'][1]:g} {'ok' if row['success'] else 'fail'}"
        ax = axes[i, 0]
        ax.plot(step, [s["tip_mm"][2] for s in tr], label="true depth")
        ax.plot(step, [s["fk_tip_mm"][2] for s in tr], "--", label="FK depth")
        ax.set_title(f"{title}: depth")
        ax.set_ylabel("mm")
        if i == 0:
            ax.legend(fontsize=7)
        ax = axes[i, 1]
        ax.plot(step, [s["tip_mm"][1] for s in tr], label="true lat")
        ax.plot(step, [s["fk_tip_mm"][1] for s in tr], "--", label="FK lat")
        ax.plot(step, [s["tip_mm"][0] for s in tr], label="true up")
        ax.set_title("up / lateral")
        ax.set_ylabel("mm")
        if i == 0:
            ax.legend(fontsize=7)
        ax = axes[i, 2]
        ax.plot(step, [s["tilt_deg"] for s in tr], label="actual plug tilt")
        ax.plot(step, [axis_err_deg(s["tool_axis_world"], s["port_axis_world"]) for s in tr],
                label="actual tool tilt")
        ax.plot(step, [commanded_tool_tilt(s["q_des_deg"], s["port_axis_world"]) for s in tr],
                "--", label="commanded tool tilt")
        ax.set_title("orientation")
        ax.set_ylabel("deg")
        if i == 0:
            ax.legend(fontsize=7)
        ax = axes[i, 3]
        err = [float(np.max(np.abs(np.array(s["joint_deg"]) - np.array(s["q_des_deg"])))) for s in tr]
        ax.plot(step, err)
        ax.set_title("max |q - q_des|")
        ax.set_ylabel("deg")
        for col in range(4):
            axes[i, col].set_xlabel("step")
            axes[i, col].grid(True, alpha=0.3)
    fig.tight_layout()
    path = OUT / "y_commanded_vs_actual.png"
    fig.savefig(path, dpi=120)
    print(path)

    fig, ax = plt.subplots(figsize=(9, 4.2))
    labels = []
    colors = []
    for trial, row in cases:
        labels.append(f"{trial['source_id']}:{trial['jack_shift_mm'][1]:g}")
        colors.append("C2" if row["success"] else "C3")
    ax.bar(range(len(cases)), [1] * len(cases), color=colors)
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=45, ha="right")
    ax.set_yticks([])
    ax.set_title("Y-only outcomes: green success, red fail")
    fig.tight_layout()
    path = OUT / "y_trial_outcomes.png"
    fig.savefig(path, dpi=120)
    print(path)


if __name__ == "__main__":
    main()
