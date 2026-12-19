#!/usr/bin/env python3
"""Phase 6: clone the correct-then-insert teacher with the v4 max-error stop.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_v4.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v4_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v4"
REPORT = ROOT / "robot/reports/data/insert_train_v4.json"
MAX_UPDATES = 8000
MEAN_STOP = 0.02
MAX_STOP = 0.05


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
                    "steps": steps,
                })
                print("collect", collection[-1], flush=True)
                break

    batch = torch.as_tensor(np.stack(observations), device=env.device, dtype=torch.float32)
    target = torch.as_tensor(np.stack(actions), device=env.device, dtype=torch.float32)

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    actor = runner.alg.policy.actor
    opt = torch.optim.Adam(actor.parameters(), lr=1.0e-3)
    last_mean = None
    last_max = None
    updates = 0
    for updates in range(1, MAX_UPDATES + 1):
        pred = actor(batch)
        loss = torch.mean((pred - target) ** 2)
        opt.zero_grad()
        loss.backward()
        opt.step()
        err = torch.abs(pred.detach() - target)
        last_mean = float(torch.mean(err))
        last_max = float(torch.max(err))
        if updates == 1 or updates % 400 == 0 or (last_mean <= MEAN_STOP and last_max <= MAX_STOP):
            print("bc", updates, "mae", round(last_mean, 5), "max", round(last_max, 5), flush=True)
        if last_mean <= MEAN_STOP and last_max <= MAX_STOP:
            break

    final = LOG_DIR / "model_final.pt"
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    runner.save(str(final))
    stop_met = bool(last_mean <= MEAN_STOP and last_max <= MAX_STOP)
    report = {
        "label": "MEASUREMENT: v4 behavior clone of the scripted correct-then-insert teacher",
        "config": str(CONFIG.relative_to(ROOT)),
        "collection_successes": sum(row["success"] for row in collection),
        "collection_n": len(collection),
        "n_obs": len(observations),
        "updates": updates,
        "mae": last_mean,
        "max_abs_err": last_max,
        "stop_met": stop_met,
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
