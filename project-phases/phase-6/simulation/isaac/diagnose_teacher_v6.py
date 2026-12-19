#!/usr/bin/env python3
"""Phase 6: log the v6 teacher on the aligned start.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_teacher_v6.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v6_teacher_config.json"
REPORT = ROOT / "robot/reports/data/insert_teacher_v6_aligned_path.json"


def main():
    cfg = json.loads(CONFIG.read_text())
    from check_insert_teacher_v6 import teacher_action
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    env.cfg.reset_up_mm = 0.0
    env.cfg.reset_lat_mm = 0.0
    wrapped.reset()

    rows = []
    step = 0
    while True:
        tip = env.tip_true_port()
        action_np = teacher_action(tip, cfg)
        action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
        _, _, dones, _ = wrapped.step(action)
        rows.append({"step": step, "tip_mm": tip.tolist(), "action": action_np.tolist()})
        step += 1
        if int(dones[0]) == 1 or step >= 14:
            break

    report = {
        "label": "MEASUREMENT: v6 teacher path on the aligned start",
        "steps_logged": len(rows),
        "success": bool(env.last_success),
        "aborted": bool(env.last_aborted),
        "rows": rows,
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("v6_path", len(rows), flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
