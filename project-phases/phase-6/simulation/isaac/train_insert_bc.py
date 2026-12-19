#!/usr/bin/env python3
"""Phase 6: clone the scripted oracle depth action into the insertion policy.

The v1 policy added up and lateral commands and missed. This run fits the actor
to the scripted action [0, 0, 1] on observations from that scripted rollout.
Oracle aligned only. Success is scored later by eval_insertion.py.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insert_bc.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v2_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/insert_oracle_v2"
REPORT = ROOT / "robot/reports/data/insert_train_v2.json"
TARGET = np.array([0.0, 0.0, 1.0], np.float32)
MAX_UPDATES = 2000
ERR_STOP = 0.02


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
    env_cfg.seed = int(cfg.get("seed", 20261219))
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    obs = wrapped.get_observations()
    collected = []
    action = torch.as_tensor(TARGET, device=env.device).unsqueeze(0)
    seated = False
    for _ in range(40):
        collected.append(obs["policy"][0].detach().cpu().numpy().copy())
        obs, _, dones, _ = wrapped.step(action)
        if int(dones[0]) == 1:
            seated = bool(env.last_success)
            break
    if not seated:
        raise SystemExit("scripted collection did not seat; clone aborted")

    batch = torch.as_tensor(np.stack(collected), device=env.device, dtype=torch.float32)
    target = torch.tensor(TARGET, device=env.device).repeat(len(collected), 1)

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
    # rsl_rl sets logger_type only inside learn(). Save still reads it after writing the file.
    runner.logger_type = runner.cfg.get("logger", "tensorboard")
    runner.save(str(final))
    with torch.inference_mode():
        pred = actor(batch).cpu().numpy()
    report = {
        "label": "MEASUREMENT: behavior clone of scripted action [0, 0, 1], oracle aligned observations",
        "config": str(CONFIG.relative_to(ROOT)),
        "seed": int(env_cfg.seed),
        "collection_seated": seated,
        "n_obs": len(collected),
        "updates": updates,
        "mae": last_err,
        "pred_mean": pred.mean(0).tolist(),
        "pred_max_abs_err": float(np.max(np.abs(pred - TARGET))),
        "checkpoint": str(final.relative_to(ROOT)),
        "target": cfg["action_target"],
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("bc_train", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
