#!/usr/bin/env python3
"""Phase 6: clone the 6/6 teacher, weighting corrections and episode starts.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_v10.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v10_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v10"
REPORT = ROOT / "robot/reports/data/insert_train_v10.json"
MAX_UPDATES = 8000
MEAN_STOP = 0.02
MAX_STOP = 0.05
OVERSAMPLE = 8


def main():
    cfg = json.loads(CONFIG.read_text())
    teacher_cfg = json.loads((ROOT / cfg["teacher_config"]).read_text())
    from check_insert_teacher_v8 import teacher_action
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

    observations = []
    actions = []
    starts = []
    collection = []
    seated_oneshot = 0
    for up_mm, lat_mm in cfg["train_offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        oneshot_used = False
        steps = 0
        roll_obs = []
        roll_act = []
        while True:
            action_np, fired = teacher_action(env.tip_true_port(), teacher_cfg, oneshot_used)
            if fired:
                oneshot_used = True
            roll_obs.append(obs["policy"][0].detach().cpu().numpy().copy())
            roll_act.append(action_np.copy())
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            obs, _, dones, _ = wrapped.step(action)
            steps += 1
            if int(dones[0]) == 1:
                seated = bool(env.last_success)
                collection.append({
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "success": seated,
                    "steps": steps,
                    "oneshot": bool(oneshot_used),
                    "kept": seated,
                })
                print("collect", collection[-1], flush=True)
                if seated:
                    base = len(observations)
                    observations.extend(roll_obs)
                    actions.extend(roll_act)
                    starts.append(base)
                    if oneshot_used:
                        seated_oneshot += 1
                break

    if seated_oneshot < 1 or not observations:
        raise SystemExit("no seated one-shot rollout; clone aborted")

    obs_np = np.stack(observations)
    act_np = np.stack(actions)
    corr_idx = np.flatnonzero(np.abs(act_np[:, 2]) < 1e-6)
    start_idx = np.array(starts, dtype=int)
    train_obs = np.concatenate([
        obs_np,
        np.repeat(obs_np[corr_idx], OVERSAMPLE, axis=0),
        np.repeat(obs_np[start_idx], OVERSAMPLE, axis=0),
    ])
    train_act = np.concatenate([
        act_np,
        np.repeat(act_np[corr_idx], OVERSAMPLE, axis=0),
        np.repeat(act_np[start_idx], OVERSAMPLE, axis=0),
    ])

    batch = torch.as_tensor(train_obs, device=env.device, dtype=torch.float32)
    target = torch.as_tensor(train_act, device=env.device, dtype=torch.float32)
    check_obs = torch.as_tensor(obs_np, device=env.device, dtype=torch.float32)
    check_act = torch.as_tensor(act_np, device=env.device, dtype=torch.float32)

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
        with torch.inference_mode():
            err = torch.abs(actor(check_obs) - check_act)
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
        "label": "MEASUREMENT: clone weighted for corrections and episode starts",
        "config": str(CONFIG.relative_to(ROOT)),
        "collection": collection,
        "kept_rollouts": sum(row["kept"] for row in collection),
        "seated_oneshot_rollouts": seated_oneshot,
        "n_obs": len(observations),
        "n_correction": int(len(corr_idx)),
        "n_start": int(len(start_idx)),
        "updates": updates,
        "mae": last_mean,
        "max_abs_err": last_max,
        "stop_met": stop_met,
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", {k: report[k] for k in ("kept_rollouts", "n_obs", "n_correction", "n_start", "updates", "mae", "max_abs_err", "stop_met")}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
