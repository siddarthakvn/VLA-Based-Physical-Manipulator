#!/usr/bin/env python3
"""Phase 6: fine-tune the 5/6 checkpoint on near-face teacher samples.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_v14.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v14_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v14"
REPORT = ROOT / "robot/reports/data/insert_train_v14.json"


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


def train_actor(actor, opt, observations, actions, starts, device, cfg):
    import torch

    obs_np = np.stack(observations)
    act_np = np.stack(actions)
    tip_depth = obs_np[:, 2] * 10.0
    corr_idx = np.flatnonzero(np.abs(act_np[:, 2]) < 1e-6)
    start_idx = np.array(starts, dtype=int)
    near_idx = np.flatnonzero(
        (tip_depth >= cfg["near_face_depth_min_mm"]) & (tip_depth < cfg["near_face_depth_max_mm"])
    )
    train_obs = np.concatenate([
        obs_np,
        np.repeat(obs_np[corr_idx], int(cfg["correction_oversample"]), axis=0),
        np.repeat(obs_np[start_idx], int(cfg["start_oversample"]), axis=0),
        np.repeat(obs_np[near_idx], int(cfg["near_face_oversample"]), axis=0),
    ])
    train_act = np.concatenate([
        act_np,
        np.repeat(act_np[corr_idx], int(cfg["correction_oversample"]), axis=0),
        np.repeat(act_np[start_idx], int(cfg["start_oversample"]), axis=0),
        np.repeat(act_np[near_idx], int(cfg["near_face_oversample"]), axis=0),
    ])
    batch = torch.as_tensor(train_obs, device=device, dtype=torch.float32)
    target = torch.as_tensor(train_act, device=device, dtype=torch.float32)
    check_obs = torch.as_tensor(obs_np, device=device, dtype=torch.float32)
    check_act = torch.as_tensor(act_np, device=device, dtype=torch.float32)
    near_obs = torch.as_tensor(obs_np[near_idx], device=device, dtype=torch.float32)
    near_act = torch.as_tensor(act_np[near_idx], device=device, dtype=torch.float32)
    last_mean = last_max = near_mean = near_max = None
    updates = int(cfg["updates"])
    for update in range(1, updates + 1):
        pred = actor(batch)
        loss = torch.mean((pred - target) ** 2)
        opt.zero_grad()
        loss.backward()
        opt.step()
        if update == updates or update % 500 == 0:
            with torch.inference_mode():
                err = torch.abs(actor(check_obs) - check_act)
                near_err = torch.abs(actor(near_obs) - near_act)
            last_mean = float(torch.mean(err))
            last_max = float(torch.max(err))
            near_mean = float(torch.mean(near_err))
            near_max = float(torch.max(near_err))
            print(
                "bc", update,
                "mae", round(last_mean, 5),
                "max", round(last_max, 5),
                "near_mae", round(near_mean, 5),
                "near_max", round(near_max, 5),
                flush=True,
            )
    return {
        "n_obs": len(observations),
        "n_near": int(len(near_idx)),
        "mae": last_mean,
        "max_abs_err": last_max,
        "near_mae": near_mean,
        "near_max_abs_err": near_max,
    }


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

    init_ckpt = ROOT / cfg["init_checkpoint"]
    if not init_ckpt.is_file():
        raise SystemExit(f"missing init checkpoint {init_ckpt}")

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    runner.load(str(init_ckpt), load_optimizer=False)
    actor = runner.alg.policy.actor
    opt = torch.optim.Adam(actor.parameters(), lr=float(cfg["learning_rate"]))

    observations, actions, starts, teacher_rows = collect_teacher(
        env, wrapped, teacher_action, teacher_cfg, cfg["train_offsets_mm"]
    )
    fit = train_actor(actor, opt, observations, actions, starts, env.device, cfg)
    final = LOG_DIR / "model_final.pt"
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    runner.save(str(final))
    report = {
        "label": "MEASUREMENT: fine-tune of the 5/6 checkpoint on near-face teacher samples",
        "config": str(CONFIG.relative_to(ROOT)),
        "init_checkpoint": cfg["init_checkpoint"],
        "teacher_rollouts": teacher_rows,
        "fit": fit,
        "checkpoint": str(final.relative_to(ROOT)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", fit, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
