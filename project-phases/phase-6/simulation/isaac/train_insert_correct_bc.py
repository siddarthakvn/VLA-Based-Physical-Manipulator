#!/usr/bin/env python3
"""Phase 6: clone the scripted correct-then-insert teacher into the policy.

Training offsets and the stop rule are written in insert_oracle_v3_config.json
before this run. The frozen eval offsets are scored later.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_correct_bc.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v3_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v3"
REPORT = ROOT / "robot/reports/data/insert_train_v3.json"
MAX_UPDATES = 4000
ERR_STOP = 0.02


def teacher_action(tip, depth_gate, deadband):
    up, lat, depth = [float(x) for x in tip]
    if depth < depth_gate and (abs(up) > deadband or abs(lat) > deadband):
        action = np.array([-up, -lat, 0.0], float)
    else:
        action = np.array([0.0, 0.0, 1.0], float)
    return np.clip(action, -1.0, 1.0)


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

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    depth_gate = float(cfg["teacher"]["correct_until_depth_mm"])
    deadband = float(cfg["teacher"]["correct_deadband_mm"])

    observations = []
    actions = []
    collection = []
    for up_mm, lat_mm in cfg["train_offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        steps = 0
        while True:
            target = teacher_action(env.tip_true_port(), depth_gate, deadband)
            observations.append(obs["policy"][0].detach().cpu().numpy().copy())
            actions.append(target.copy())
            action = torch.as_tensor(target, device=env.device, dtype=torch.float32).unsqueeze(0)
            obs, _, dones, _ = wrapped.step(action)
            steps += 1
            if int(dones[0]) == 1:
                collection.append({
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "steps": steps,
                    "tip_mm": env.last_tip_mm,
                })
                print("collect", collection[-1], flush=True)
                break

    batch = torch.as_tensor(np.stack(observations), device=env.device, dtype=torch.float32)
    target = torch.as_tensor(np.stack(actions), device=env.device, dtype=torch.float32)

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    actor = runner.alg.policy.actor
    opt = torch.optim.Adam(actor.parameters(), lr=1.0e-3)
    last_err = None
    updates = 0
    for updates in range(1, MAX_UPDATES + 1):
        pred = actor(batch)
        loss = torch.mean((pred - target) ** 2)
        opt.zero_grad()
        loss.backward()
        opt.step()
        last_err = float(torch.mean(torch.abs(pred.detach() - target)))
        if updates == 1 or updates % 200 == 0 or last_err <= ERR_STOP:
            print("bc", updates, "mae", round(last_err, 5), flush=True)
        if last_err <= ERR_STOP:
            break

    final = LOG_DIR / "model_final.pt"
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    runner.save(str(final))
    with torch.inference_mode():
        pred = actor(batch).cpu().numpy()
    target_np = target.detach().cpu().numpy()
    report = {
        "label": "MEASUREMENT: behavior clone of the scripted correct-then-insert teacher",
        "config": str(CONFIG.relative_to(ROOT)),
        "seed": int(env_cfg.seed),
        "collection": collection,
        "collection_successes": sum(row["success"] for row in collection),
        "n_obs": len(observations),
        "updates": updates,
        "mae": last_err,
        "stop_met": bool(last_err <= ERR_STOP),
        "pred_max_abs_err": float(np.max(np.abs(pred - target_np))),
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", {k: report[k] for k in ("collection_successes", "n_obs", "updates", "mae", "stop_met", "pred_max_abs_err")}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
