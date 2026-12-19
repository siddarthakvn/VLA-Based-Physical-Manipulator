#!/usr/bin/env python3
"""Phase 6: log the v1 policy actions on one oracle aligned episode.

Does not change the policy or the success definition.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_policy_actions.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v1/model_final.pt"
REPORT = ROOT / "robot/reports/data/insert_policy_actions_v1.json"


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    env = InsertEnv(InsertEnvCfg())
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    obs = wrapped.get_observations()
    rows = []
    for step in range(80):
        with torch.inference_mode():
            action = policy(obs)
        act = action[0].detach().cpu().numpy()
        tip_before = env.tip_true_port().tolist()
        obs, _, dones, _ = wrapped.step(action)
        done = int(dones[0]) == 1
        tip = env.last_tip_mm if done else env.tip_true_port().tolist()
        row = {
            "step": step,
            "action": np.round(act, 4).tolist(),
            "tip_before_mm": np.round(tip_before, 3).tolist(),
            "tip_mm": np.round(tip, 3).tolist(),
        }
        rows.append(row)
        if step < 8 or step % 10 == 0 or done:
            print("act", step, row["action"], "tip", row["tip_mm"], flush=True)
        if done:
            break

    actions = np.array([r["action"] for r in rows], float)
    report = {
        "label": "MEASUREMENT: insert_oracle_v1 policy actions on one aligned oracle episode",
        "checkpoint": str(CKPT.relative_to(ROOT)),
        "steps": len(rows),
        "success": bool(env.last_success),
        "action_mean": actions.mean(0).tolist(),
        "action_min": actions.min(0).tolist(),
        "action_max": actions.max(0).tolist(),
        "tip_end_mm": env.last_tip_mm,
        "rows": rows,
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("actions", {k: report[k] for k in ("steps", "success", "action_mean", "tip_end_mm")}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
