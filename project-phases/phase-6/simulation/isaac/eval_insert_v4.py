#!/usr/bin/env python3
"""Phase 6: score insert_oracle_v4 on the frozen oracle offset list.

Runs only when the v4 train report says the written stop was met.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_insert_v4.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
TRAIN_CFG = ROOT / "robot/reports/data/insert_oracle_v4_config.json"
TRAIN_REPORT = ROOT / "robot/reports/data/insert_train_v4.json"
REPORT = ROOT / "robot/reports/data/insert_eval_v4_offsets.json"


def main():
    train_cfg = json.loads(TRAIN_CFG.read_text())
    train_report = json.loads(TRAIN_REPORT.read_text())
    if not train_report.get("stop_met"):
        raise SystemExit("v4 clone stop was not met; evaluation skipped")
    eval_cfg = json.loads((ROOT / train_cfg["eval_offsets"]).read_text())

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    ckpt = ROOT / "simulation/isaac/output/rl" / train_cfg["run"] / "model_final.pt"
    if not ckpt.is_file():
        raise SystemExit(f"missing checkpoint {ckpt}")

    env_cfg = InsertEnvCfg()
    env_cfg.scene.num_envs = 1
    env_cfg.seed = int(train_cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(ckpt), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    rows = []
    for up_mm, lat_mm in eval_cfg["offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        start = env.tip_true_port().tolist()
        first = None
        while True:
            with torch.inference_mode():
                action = policy(obs)
            if first is None:
                first = action[0].detach().cpu().tolist()
            obs, _, dones, _ = wrapped.step(action)
            if int(dones[0]) == 1:
                row = {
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
                print("offset", row["offset_mm"], row["success"], row["tip_mm"], flush=True)
                break

    n_ok = sum(row["success"] for row in rows)
    report = {
        "label": "MEASUREMENT: oracle offset evaluation of insert_oracle_v4, ADR 0005 scoring",
        "oracle": True,
        "config": str(TRAIN_CFG.relative_to(ROOT)),
        "checkpoint": str(ckpt.relative_to(ROOT)),
        "n": len(rows),
        "successes": n_ok,
        "trials": rows,
        "note": "Frozen Phase 5 near-face offsets. Not the Phase 5 perception 1/8 set.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("eval", {"successes": n_ok, "n": len(rows)}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
