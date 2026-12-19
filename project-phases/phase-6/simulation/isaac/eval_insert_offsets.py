#!/usr/bin/env python3
"""Phase 6: score the aligned clone and a scripted depth push on frozen oracle offsets.

The offset list is written in insert_oracle_v3_offset_config.json before this run.
Oracle true poses. Not the Phase 5 perception trial set.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_insert_offsets.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v3_offset_config.json"
REPORT = ROOT / "robot/reports/data/insert_eval_v2_offsets.json"


def main():
    cfg = json.loads(CONFIG.read_text())
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    ckpt = ROOT / cfg["checkpoint"]
    if not ckpt.is_file():
        raise SystemExit(f"missing checkpoint {ckpt}")

    env_cfg = InsertEnvCfg()
    env_cfg.scene.num_envs = 1
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(ckpt), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)
    depth = torch.tensor([[0.0, 0.0, 1.0]], device=env.device)

    def rollout(name, choose):
        rows = []
        for up_mm, lat_mm in cfg["offsets_mm"]:
            env.cfg.reset_up_mm = float(up_mm)
            env.cfg.reset_lat_mm = float(lat_mm)
            obs, _ = wrapped.reset()
            start = env.tip_true_port().tolist()
            first = None
            while True:
                with torch.inference_mode():
                    action = choose(obs)
                if first is None:
                    first = action[0].detach().cpu().tolist()
                obs, _, dones, _ = wrapped.step(action)
                if int(dones[0]) == 1:
                    row = {
                        "controller": name,
                        "offset_mm": [float(up_mm), float(lat_mm)],
                        "start_tip_mm": start,
                        "first_action": first,
                        "tip_mm": env.last_tip_mm,
                        "success": bool(env.last_success),
                        "aborted": bool(env.last_aborted),
                        "penetration_mm": env.last_penetration_mm,
                        "steps": env.last_steps,
                    }
                    rows.append(row)
                    print("offset", name, row["offset_mm"], row["success"], row["tip_mm"], flush=True)
                    break
        return rows

    policy_rows = rollout("insert_oracle_v2", policy)
    scripted_rows = rollout("scripted_depth", lambda _obs: depth)
    report = {
        "label": "MEASUREMENT: oracle offset evaluation of insert_oracle_v2 and scripted depth, ADR 0005",
        "oracle": True,
        "config": str(CONFIG.relative_to(ROOT)),
        "checkpoint": cfg["checkpoint"],
        "policy_successes": sum(r["success"] for r in policy_rows),
        "scripted_successes": sum(r["success"] for r in scripted_rows),
        "n": len(cfg["offsets_mm"]),
        "policy": policy_rows,
        "scripted": scripted_rows,
        "note": "Frozen Phase 5 near-face offsets, oracle poses. Not the Phase 5 perception 1/8 set.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("eval", {"policy_successes": report["policy_successes"], "scripted_successes": report["scripted_successes"], "n": report["n"]}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
