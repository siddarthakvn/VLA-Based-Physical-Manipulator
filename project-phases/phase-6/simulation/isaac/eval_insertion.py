#!/usr/bin/env python3
"""Phase 6 evaluation of a saved insertion policy against ADR 0005.

Oracle env, aligned start. Not the Phase 5 perception trial set.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_insertion.py
  ~/isaacsim-511-env/bin/python simulation/isaac/eval_insertion.py --run insert_oracle_v1
"""

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
RUN_NAME = "insert_oracle_v0"
CKPT = ROOT / "simulation/isaac/output/rl" / RUN_NAME / "model_final.pt"
REPORT = ROOT / "robot/reports/data/insert_eval_v0.json"
N_EPISODES = 4
SEED = 20261219


def main():
    global RUN_NAME, CKPT, REPORT
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=RUN_NAME)
    ap.add_argument("--episodes", type=int, default=N_EPISODES)
    args = ap.parse_args()
    RUN_NAME = args.run
    CKPT = ROOT / "simulation/isaac/output/rl" / RUN_NAME / "model_final.pt"
    REPORT = ROOT / "robot/reports/data" / f"insert_eval_{RUN_NAME.rsplit('_', 1)[-1]}.json"
    n_episodes = args.episodes

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    if not CKPT.is_file():
        raise SystemExit(f"missing checkpoint {CKPT}")

    env_cfg = InsertEnvCfg()
    env_cfg.scene.num_envs = 1
    env_cfg.seed = SEED
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    episodes = []
    obs = wrapped.get_observations()
    while len(episodes) < n_episodes:
        with torch.inference_mode():
            action = policy(obs)
        obs, _, dones, _ = wrapped.step(action)
        if int(dones[0]) == 1:
            tip = env.last_tip_mm
            episodes.append({
                "tip_mm": tip,
                "success": bool(env.last_success),
                "aborted": bool(env.last_aborted),
                "penetration_mm": env.last_penetration_mm,
                "steps": env.last_steps,
            })
            print("episode", len(episodes) - 1, episodes[-1], flush=True)

    n_ok = sum(e["success"] for e in episodes)
    report = {
        "label": f"MEASUREMENT: oracle aligned evaluation of {RUN_NAME}, ADR 0005 scoring",
        "oracle": True,
        "checkpoint": str(CKPT.relative_to(ROOT)),
        "n": n_episodes,
        "successes": n_ok,
        "episodes": episodes,
        "note": "Aligned oracle start. Not the Phase 5 perception-in-the-loop 1/8 set.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("eval", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
