#!/usr/bin/env python3
"""Phase 6: teacher-only clone with heavier episode-start weighting.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_v13.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v13_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v13"
REPORT = ROOT / "robot/reports/data/insert_train_v13.json"


def collect_teacher(env, wrapped, teacher_action, teacher_cfg, offsets):
    import torch

    observations, actions, starts, rows = [], [], [], []
    for up_mm, lat_mm in offsets:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        oneshot_used = False
        steps = 0
        starts.append(len(observations))
        while True:
            action_np, fired = teacher_action(env.tip_true_port(), teacher_cfg, oneshot_used)
            if fired:
                oneshot_used = True
            observations.append(obs["policy"][0].detach().cpu().numpy().copy())
            actions.append(np.asarray(action_np, np.float32))
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            obs, _, dones, _ = wrapped.step(action)
            steps += 1
            if int(dones[0]) == 1:
                rows.append({
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "success": bool(env.last_success),
                    "steps": steps,
                    "start_obs": observations[starts[-1]].tolist(),
                    "start_action": actions[starts[-1]].tolist(),
                })
                print("teacher", {k: rows[-1][k] for k in ("offset_mm", "success", "steps")}, flush=True)
                break
    return observations, actions, starts, rows


def train_actor(actor, opt, observations, actions, starts, device, updates, corr_rep, start_rep):
    import torch

    obs_np = np.stack(observations)
    act_np = np.stack(actions)
    corr_idx = np.flatnonzero(np.abs(act_np[:, 2]) < 1e-6)
    start_idx = np.array(starts, dtype=int)
    train_obs = np.concatenate([
        obs_np,
        np.repeat(obs_np[corr_idx], corr_rep, axis=0),
        np.repeat(obs_np[start_idx], start_rep, axis=0),
    ])
    train_act = np.concatenate([
        act_np,
        np.repeat(act_np[corr_idx], corr_rep, axis=0),
        np.repeat(act_np[start_idx], start_rep, axis=0),
    ])
    batch = torch.as_tensor(train_obs, device=device, dtype=torch.float32)
    target = torch.as_tensor(train_act, device=device, dtype=torch.float32)
    check_obs = torch.as_tensor(obs_np, device=device, dtype=torch.float32)
    check_act = torch.as_tensor(act_np, device=device, dtype=torch.float32)
    start_obs = torch.as_tensor(obs_np[start_idx], device=device, dtype=torch.float32)
    start_act = torch.as_tensor(act_np[start_idx], device=device, dtype=torch.float32)
    last_mean = last_max = None
    start_pred = None
    for update in range(1, updates + 1):
        pred = actor(batch)
        loss = torch.mean((pred - target) ** 2)
        opt.zero_grad()
        loss.backward()
        opt.step()
        if update == updates or update % 1000 == 0:
            with torch.inference_mode():
                err = torch.abs(actor(check_obs) - check_act)
                start_pred = actor(start_obs).detach().cpu().numpy()
            last_mean = float(torch.mean(err))
            last_max = float(torch.max(err))
            print("bc", update, "mae", round(last_mean, 5), "max", round(last_max, 5), flush=True)
    start_fit = []
    for obs_row, act_row, pred_row in zip(obs_np[start_idx], act_np[start_idx], start_pred):
        start_fit.append({
            "obs": obs_row.tolist(),
            "teacher": act_row.tolist(),
            "predicted": pred_row.tolist(),
            "max_abs_err": float(np.max(np.abs(pred_row - act_row))),
        })
    return last_mean, last_max, len(observations), start_fit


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
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    actor = runner.alg.policy.actor
    opt = torch.optim.Adam(actor.parameters(), lr=1.0e-3)

    observations, actions, starts, teacher_rows = collect_teacher(
        env, wrapped, teacher_action, teacher_cfg, cfg["train_offsets_mm"]
    )
    mean, max_err, n_obs, start_fit = train_actor(
        actor, opt, observations, actions, starts, env.device,
        int(cfg["updates"]), int(cfg["correction_oversample"]), int(cfg["start_oversample"]),
    )
    final = LOG_DIR / "model_final.pt"
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    runner.save(str(final))
    report = {
        "label": "MEASUREMENT: teacher-only clone with heavier episode-start weighting",
        "config": str(CONFIG.relative_to(ROOT)),
        "n_obs": n_obs,
        "mae": mean,
        "max_abs_err": max_err,
        "teacher_rollouts": teacher_rows,
        "start_fit": start_fit,
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", {"n_obs": n_obs, "mae": mean, "max_abs_err": max_err}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
