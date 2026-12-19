#!/usr/bin/env python3
"""Phase 6: log aligned closed-loop actions for the v12 and v13 policies.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_insert_aligned.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v14_diag_config.json"
REPORT = ROOT / "robot/reports/data/insert_aligned_diag_v14.json"


def rollout(env, wrapped, policy, up_mm, lat_mm):
    import torch

    env.cfg.reset_up_mm = float(up_mm)
    env.cfg.reset_lat_mm = float(lat_mm)
    obs, _ = wrapped.reset()
    path = [{"step": 0, "tip_mm": env.tip_true_port().tolist(), "action": None}]
    step = 0
    while True:
        with torch.inference_mode():
            action = policy(obs)
        action_list = action[0].detach().cpu().tolist()
        obs, _, dones, _ = wrapped.step(action)
        step += 1
        path.append({
            "step": step,
            "action": action_list,
            "tip_mm": env.tip_true_port().tolist(),
            "penetration_mm": float(env.penetration_mm()),
        })
        if int(dones[0]) == 1:
            return {
                "success": bool(env.last_success),
                "aborted": bool(env.last_aborted),
                "steps": env.last_steps,
                "tip_mm": env.last_tip_mm,
                "penetration_mm": env.last_penetration_mm,
                "path": path,
            }


def main():
    cfg = json.loads(CONFIG.read_text())
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")

    rows = []
    up_mm, lat_mm = cfg["offset_mm"]
    for ckpt_rel in cfg["checkpoints"]:
        ckpt = ROOT / ckpt_rel
        runner.load(str(ckpt), load_optimizer=False)
        policy = runner.get_inference_policy(device=env.device)
        result = rollout(env, wrapped, policy, up_mm, lat_mm)
        result["checkpoint"] = ckpt_rel
        rows.append(result)
        print("diag", ckpt_rel, result["success"], result["steps"], result["tip_mm"], flush=True)
        for item in result["path"]:
            if item["action"] is None:
                continue
            print(
                "step", item["step"],
                [round(x, 3) for x in item["action"]],
                [round(x, 3) for x in item["tip_mm"]],
                round(item["penetration_mm"], 4),
                flush=True,
            )

    report = {
        "label": "MEASUREMENT: aligned closed-loop action log for v12 round 0 and v13",
        "config": str(CONFIG.relative_to(ROOT)),
        "rollouts": rows,
        "note": "Diagnostic only. Frozen offset scores are unchanged.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
