#!/usr/bin/env python3
"""Phase 6 env smoke: reset the oracle insertion env and apply scripted depth commands.

Does not train. Records start tip, tip after ten +depth actions, rejects, and GPU memory.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_insert_env.py
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
REPORT = ROOT / "robot/reports/data/insert_env_smoke.json"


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
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg

    cfg = InsertEnvCfg()
    cfg.scene.num_envs = 1
    env = InsertEnv(cfg)
    obs, _ = env.reset()
    tip0 = env.tip_true_port().tolist()
    fk0 = env.tip_fk_port(env.arm_deg()).tolist()
    print("reset q", np.round(env.arm_deg(), 3), "q_des", np.round(env.q_des, 3),
          "usd", np.round(tip0, 3), "fk", np.round(fk0, 3), flush=True)
    print("bodies", list(env.robot.body_names), "tool_idx", env.tool_body,
          "tool_xyz", np.round(env.tool_pose()[:3, 3], 5), flush=True)
    rejects = []
    tips = [tip0]
    action = torch.tensor([[0.0, 0.0, 1.0]], device=env.device)
    for i in range(10):
        obs, rew, terminated, truncated, extras = env.step(action)
        tip = env.tip_true_port().tolist()
        fk = env.tip_fk_port(env.arm_deg()).tolist()
        tips.append(tip)
        if env.supervisor_reason:
            rejects.append({"step": i, "reason": env.supervisor_reason})
        print("step", i, "usd", np.round(tip, 3), "fk", np.round(fk, 3),
              "q", np.round(env.arm_deg(), 2), "rew", float(rew[0]),
              "cmd", env.command_ok, "reason", env.supervisor_reason, flush=True)
        if bool(terminated[0] or truncated[0]):
            break
    tip1 = tips[-1]
    report = {
        "label": "MEASUREMENT: oracle insertion env smoke, scripted +depth actions, no training",
        "oracle": True,
        "start_s_mm_command": -6.0,
        "tip_start_mm": tip0,
        "fk_start_mm": fk0,
        "tip_end_mm": tip1,
        "fk_end_mm": env.tip_fk_port(env.arm_deg()).tolist(),
        "q_end_deg": env.arm_deg().tolist(),
        "depth_change_mm": float(tip1[2] - tip0[2]),
        "fk_depth_change_mm": float(env.tip_fk_port(env.arm_deg())[2] - fk0[2]),
        "n_depth_actions": len(tips) - 1,
        "rejects": rejects,
        "bias_deg": env.bias.tolist(),
        "gpu_this_process_mib": gpu_mib(),
        "obs_shape": list(obs["policy"].shape),
        "ok": bool(len(tips) > 1 and np.isfinite(tip1).all() and (tip1[2] - tip0[2]) > 1.0),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("insert_smoke", report, flush=True)
    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
