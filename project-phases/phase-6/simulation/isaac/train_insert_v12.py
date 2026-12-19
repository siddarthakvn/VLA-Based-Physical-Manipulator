#!/usr/bin/env python3
"""Phase 6: DAgger clone that saves a checkpoint after every round.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_v12.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v12_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v12"
REPORT = ROOT / "robot/reports/data/insert_train_v12.json"
UPDATES = 4000
DAGGER_ROUNDS = 3
OVERSAMPLE = 8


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
                })
                print("teacher", rows[-1], flush=True)
                break
    return observations, actions, starts, rows


def collect_dagger(env, wrapped, policy, teacher_action, teacher_cfg, offsets):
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
            teacher_np, fired = teacher_action(env.tip_true_port(), teacher_cfg, oneshot_used)
            if fired:
                oneshot_used = True
            observations.append(obs["policy"][0].detach().cpu().numpy().copy())
            actions.append(np.asarray(teacher_np, np.float32))
            with torch.inference_mode():
                action = policy(obs)
            obs, _, dones, _ = wrapped.step(action)
            steps += 1
            if int(dones[0]) == 1:
                rows.append({
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "success": bool(env.last_success),
                    "steps": steps,
                })
                print("dagger", rows[-1], flush=True)
                break
    return observations, actions, starts, rows


def train_actor(actor, opt, observations, actions, starts, device, updates):
    import torch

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
    batch = torch.as_tensor(train_obs, device=device, dtype=torch.float32)
    target = torch.as_tensor(train_act, device=device, dtype=torch.float32)
    check_obs = torch.as_tensor(obs_np, device=device, dtype=torch.float32)
    check_act = torch.as_tensor(act_np, device=device, dtype=torch.float32)
    last_mean = last_max = None
    for update in range(1, updates + 1):
        pred = actor(batch)
        loss = torch.mean((pred - target) ** 2)
        opt.zero_grad()
        loss.backward()
        opt.step()
        if update == updates or update % 1000 == 0:
            with torch.inference_mode():
                err = torch.abs(actor(check_obs) - check_act)
            last_mean = float(torch.mean(err))
            last_max = float(torch.max(err))
            print("bc", update, "mae", round(last_mean, 5), "max", round(last_max, 5), flush=True)
    return last_mean, last_max, len(observations)


def save_round(runner, rnd):
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    path = LOG_DIR / f"model_round_{rnd}.pt"
    runner.save(str(path))
    print("saved", path, flush=True)
    return path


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
    rounds = []
    mean, max_err, n_obs = train_actor(actor, opt, observations, actions, starts, env.device, UPDATES)
    rounds.append({"round": 0, "kind": "teacher", "n_obs": n_obs, "mae": mean, "max_abs_err": max_err, "rollouts": teacher_rows})
    checkpoints = [str(save_round(runner, 0).relative_to(ROOT))]

    policy = runner.get_inference_policy(device=env.device)
    for rnd in range(1, DAGGER_ROUNDS + 1):
        new_obs, new_act, new_starts, rows = collect_dagger(
            env, wrapped, policy, teacher_action, teacher_cfg, cfg["train_offsets_mm"]
        )
        base = len(observations)
        observations.extend(new_obs)
        actions.extend(new_act)
        starts.extend([base + idx for idx in new_starts])
        mean, max_err, n_obs = train_actor(actor, opt, observations, actions, starts, env.device, UPDATES)
        rounds.append({"round": rnd, "kind": "dagger", "n_obs": n_obs, "mae": mean, "max_abs_err": max_err, "rollouts": rows})
        checkpoints.append(str(save_round(runner, rnd).relative_to(ROOT)))
        policy = runner.get_inference_policy(device=env.device)

    final = LOG_DIR / "model_final.pt"
    runner.save(str(final))
    report = {
        "label": "MEASUREMENT: DAgger clone with a checkpoint after every round",
        "config": str(CONFIG.relative_to(ROOT)),
        "rounds": rounds,
        "checkpoints": checkpoints,
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", {"rounds": len(rounds), "n_obs": rounds[-1]["n_obs"], "mae": rounds[-1]["mae"], "max_abs_err": rounds[-1]["max_abs_err"]}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
