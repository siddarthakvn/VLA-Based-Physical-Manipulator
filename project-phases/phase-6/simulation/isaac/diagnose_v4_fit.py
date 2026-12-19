#!/usr/bin/env python3
"""Phase 6: find the worst v4 action error on a fresh teacher collection.

This is a fit diagnosis. It is not an ADR 0005 score.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_v4_fit.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v4_config.json"
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v4/model_final.pt"
REPORT = ROOT / "robot/reports/data/insert_v4_fit.json"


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
    meta = []
    for up_mm, lat_mm in cfg["train_offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        step = 0
        while True:
            tip = env.tip_true_port().tolist()
            target = teacher_action(tip, depth_gate, deadband)
            observations.append(obs["policy"][0].detach().cpu().numpy().copy())
            actions.append(target.copy())
            meta.append({"offset_mm": [float(up_mm), float(lat_mm)], "step": step, "tip_mm": tip})
            action = torch.as_tensor(target, device=env.device, dtype=torch.float32).unsqueeze(0)
            obs, _, dones, _ = wrapped.step(action)
            step += 1
            if int(dones[0]) == 1:
                break

    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    actor = runner.alg.policy.actor
    batch = torch.as_tensor(np.stack(observations), device=env.device, dtype=torch.float32)
    with torch.inference_mode():
        pred = actor(batch).cpu().numpy()
    target = np.stack(actions)
    err = np.abs(pred - target)
    worst = int(np.argmax(err.max(axis=1)))
    report = {
        "label": "MEASUREMENT: worst v4 action error on a fresh teacher collection, not an insertion score",
        "n_obs": len(observations),
        "mae": float(err.mean()),
        "max_abs_err": float(err.max()),
        "worst": {
            **meta[worst],
            "teacher": target[worst].tolist(),
            "pred": pred[worst].tolist(),
            "abs_err": err[worst].tolist(),
        },
        "n_samples_over_0_05": int(np.sum(err.max(axis=1) > 0.05)),
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("fit", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
