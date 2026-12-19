#!/usr/bin/env python3
"""Phase 6: find the worst v9 action error on a fresh seated teacher collection.

Not an ADR 0005 score.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_v9_fit.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v9_config.json"
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v9/model_final.pt"
REPORT = ROOT / "robot/reports/data/insert_v9_fit.json"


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
    meta = []
    for up_mm, lat_mm in cfg["train_offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        oneshot_used = False
        step = 0
        roll_obs, roll_act, roll_meta = [], [], []
        while True:
            tip = env.tip_true_port().tolist()
            action_np, fired = teacher_action(tip, teacher_cfg, oneshot_used)
            if fired:
                oneshot_used = True
            roll_obs.append(obs["policy"][0].detach().cpu().numpy().copy())
            roll_act.append(action_np.copy())
            roll_meta.append({
                "offset_mm": [float(up_mm), float(lat_mm)],
                "step": step,
                "tip_mm": tip,
                "correction": bool(abs(action_np[2]) < 1e-6),
            })
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            obs, _, dones, _ = wrapped.step(action)
            step += 1
            if int(dones[0]) == 1:
                if env.last_success:
                    observations.extend(roll_obs)
                    actions.extend(roll_act)
                    meta.extend(roll_meta)
                break

    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    batch = torch.as_tensor(np.stack(observations), device=env.device, dtype=torch.float32)
    with torch.inference_mode():
        pred = runner.alg.policy.actor(batch).cpu().numpy()
    target = np.stack(actions)
    err = np.abs(pred - target)
    worst = int(np.argmax(err.max(axis=1)))
    corr = np.array([m["correction"] for m in meta])
    report = {
        "label": "MEASUREMENT: worst v9 action error on a fresh seated teacher collection, not an insertion score",
        "n_obs": len(observations),
        "mae": float(err.mean()),
        "max_abs_err": float(err.max()),
        "n_samples_over_0_05": int(np.sum(err.max(axis=1) > 0.05)),
        "correction_mae": float(err[corr].mean()) if corr.any() else None,
        "depth_mae": float(err[~corr].mean()) if (~corr).any() else None,
        "worst": {
            **meta[worst],
            "teacher": target[worst].tolist(),
            "pred": pred[worst].tolist(),
            "abs_err": err[worst].tolist(),
        },
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("fit", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
