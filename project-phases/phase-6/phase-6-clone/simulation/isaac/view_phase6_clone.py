#!/usr/bin/env python3
"""Phase 6-clone: show the eight trained copies in the Isaac Lab window.

The scored training ran headless. This is a visual playback of the saved
policy on the same parallel scene. It is not a new score.

  ~/isaacsim-511-env/bin/python simulation/isaac/view_phase6_clone.py
"""

import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CKPT = ROOT / "simulation/isaac/output/rl/phase6_clone/model_final.pt"
NUM_ENVS = 8
EPISODES = 3


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=False)
    simulation_app = app_launcher.app

    import torch
    from insert_env_parallel import InsertEnvParallel, InsertEnvParallelCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    if not CKPT.is_file():
        raise SystemExit(f"missing checkpoint {CKPT}")

    env_cfg = InsertEnvParallelCfg()
    env_cfg.seed = 20261221
    env_cfg.scene.num_envs = NUM_ENVS
    env_cfg.random_reset = True
    env_cfg.reset_span_mm = 1.2
    env_cfg.viewer.eye = (6.0, 6.0, 4.5)
    env_cfg.viewer.lookat = (0.0, 0.0, 0.1)
    env = InsertEnvParallel(env_cfg)
    env.render_enabled = True
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    print("view parallel envs", NUM_ENVS, "visual only, not a score", flush=True)
    for episode in range(EPISODES):
        obs, _ = wrapped.reset()
        steps = 0
        while simulation_app.is_running():
            with torch.inference_mode():
                action = policy(obs)
            obs, _, dones, _ = wrapped.step(action)
            steps += 1
            if bool(torch.all(dones)):
                break
        tips = [env.tip_true_port(i).tolist() for i in range(NUM_ENVS)]
        print("view episode", episode, "steps", steps, "tips_mm", tips, flush=True)
        if not simulation_app.is_running():
            break

    print("holding the window open", flush=True)
    while simulation_app.is_running():
        env.sim.step(render=True)
        time.sleep(1.0 / 60.0)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
