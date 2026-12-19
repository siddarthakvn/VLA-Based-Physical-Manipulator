#!/usr/bin/env python3
"""Phase 6: log the current teacher on the failed 1.2 / 0.6 mm offset.

Does not change the teacher or ADR 0005.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_teacher_offset.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
REPORT = ROOT / "robot/reports/data/insert_teacher_offset_1p2.json"
DEPTH_GATE = -1.0
DEADBAND = 0.2


def teacher_action(tip):
    up, lat, depth = [float(x) for x in tip]
    if depth < DEPTH_GATE and (abs(up) > DEADBAND or abs(lat) > DEADBAND):
        action = np.array([-up, -lat, 0.0], float)
    else:
        action = np.array([0.0, 0.0, 1.0], float)
    return np.clip(action, -1.0, 1.0)


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env_cfg = InsertEnvCfg()
    env_cfg.seed = 20261219
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    env.cfg.reset_up_mm = 1.2
    env.cfg.reset_lat_mm = 0.6
    wrapped.reset()

    rows = []
    step = 0
    while True:
        tip = env.tip_true_port()
        action_np = teacher_action(tip)
        action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
        _, _, dones, _ = wrapped.step(action)
        rows.append({
            "step": step,
            "tip_mm": tip.tolist(),
            "action": action_np.tolist(),
            "penetration_mm": float(env.penetration_mm()),
        })
        step += 1
        if int(dones[0]) == 1 or step >= 16:
            break

    report = {
        "label": "MEASUREMENT: current teacher path on offset 1.2 / 0.6 mm",
        "success": bool(env.last_success),
        "aborted": bool(env.last_aborted),
        "steps_logged": len(rows),
        "tip_end_mm": env.last_tip_mm,
        "rows": rows,
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("teacher_offset", {"success": report["success"], "aborted": report["aborted"], "steps": len(rows)}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
