#!/usr/bin/env python3
"""Phase 6: log insert_oracle_v3 actions on the aligned start and the +0.8 mm up start.

Does not change the policy or the success definition.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_v3_actions.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v3/model_final.pt"
REPORT = ROOT / "robot/reports/data/insert_policy_actions_v3.json"
OFFSETS = [(0.0, 0.0), (0.8, 0.0)]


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

    episodes = []
    for up_mm, lat_mm in OFFSETS:
        env.cfg.reset_up_mm = up_mm
        env.cfg.reset_lat_mm = lat_mm
        obs, _ = wrapped.reset()
        rows = []
        step = 0
        while True:
            tip = env.tip_true_port().tolist()
            with torch.inference_mode():
                action = policy(obs)
            act = action[0].detach().cpu().tolist()
            obs, _, dones, _ = wrapped.step(action)
            rows.append({"step": step, "tip_mm": tip, "action": act})
            step += 1
            if int(dones[0]) == 1:
                episodes.append({
                    "offset_mm": [up_mm, lat_mm],
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "steps": env.last_steps,
                    "tip_end_mm": env.last_tip_mm,
                    "action_mean": [
                        sum(r["action"][i] for r in rows) / len(rows) for i in range(3)
                    ],
                    "rows": rows,
                })
                print("diag", episodes[-1]["offset_mm"], episodes[-1]["success"], episodes[-1]["action_mean"], flush=True)
                break

    report = {
        "label": "MEASUREMENT: insert_oracle_v3 actions on two oracle starts",
        "checkpoint": str(CKPT.relative_to(ROOT)),
        "episodes": episodes,
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("diag_done", len(episodes), flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
