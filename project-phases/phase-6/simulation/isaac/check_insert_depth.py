#!/usr/bin/env python3
"""Phase 6: scripted oracle depth push from the aligned align pose.

Constant action [0, 0, 1] until ADR 0005 success, supervisor abort, or timeout.
This is a control check of the env, not a learned policy and not the Phase 5 baseline.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_insert_depth.py
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v1_config.json"
REPORT = ROOT / "robot/reports/data/insert_depth_oracle.json"


def gpu_mib():
    out = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=False,
    ).stdout
    for row in out.splitlines():
        if not row.strip():
            continue
        pid, mem = [x.strip() for x in row.split(",")]
        if int(pid) == os.getpid():
            return int(mem)
    return None


def main():
    cfg_written = json.loads(CONFIG.read_text())
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg

    env = InsertEnv(InsertEnvCfg())
    env.reset()
    action = torch.tensor([[0.0, 0.0, 1.0]], device=env.device)
    trace = [{"step": -1, "tip_mm": env.tip_true_port().tolist(), "pen_mm": env.penetration_mm()}]
    done = False
    steps = 0
    while not done and steps < 80:
        _, _, terminated, truncated, _ = env.step(action)
        steps += 1
        tip = env.tip_true_port().tolist()
        # After an auto-reset the live tip is the next episode. Use the saved end state.
        if int(terminated[0] or truncated[0]):
            tip = env.last_tip_mm
            done = True
        trace.append({
            "step": steps - 1,
            "tip_mm": tip,
            "pen_mm": env.last_penetration_mm if done else env.penetration_mm(),
            "cmd": bool(env.command_ok),
            "reason": env.supervisor_reason,
        })
        print("depth", steps, "tip", np.round(tip, 3), "pen", round(trace[-1]["pen_mm"], 3),
              "done", done, "success", env.last_success, flush=True)

    report = {
        "label": "MEASUREMENT: scripted oracle depth push, aligned start, ADR 0005 scoring",
        "config": str(CONFIG.relative_to(ROOT)),
        "oracle": True,
        "steps": steps,
        "success": bool(env.last_success),
        "aborted": bool(env.last_aborted),
        "tip_end_mm": env.last_tip_mm,
        "penetration_mm": env.last_penetration_mm,
        "trace": trace,
        "gpu_this_process_mib": gpu_mib(),
        "written_config_iterations": cfg_written["train"]["max_iterations"],
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("depth_check", {k: report[k] for k in ("success", "aborted", "steps", "tip_end_mm", "penetration_mm")}, flush=True)
    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
