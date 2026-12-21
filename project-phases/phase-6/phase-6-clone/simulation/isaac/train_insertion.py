#!/usr/bin/env python3
"""Phase 6 rsl_rl run on the oracle near-face insertion env.

PPO settings below are ASSUMPTION values, not a tuned selection.
Reward weights stay the env ASSUMPTION placeholders. This run is not a comparison
with the Phase 5 perception baseline.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_insertion.py
  ~/isaacsim-511-env/bin/python simulation/isaac/train_insertion.py --config robot/reports/data/insert_oracle_v1_config.json
"""

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))

# Defaults match the frozen v0 run. A later run passes its config file.
NUM_ENVS = 1
NUM_STEPS_PER_ENV = 32
MAX_ITERATIONS = 8
SEED = 20261219
RUN_NAME = "insert_oracle_v0"
LOG_DIR = ROOT / "simulation/isaac/output/rl" / RUN_NAME
REPORT = ROOT / "robot/reports/data/insert_train_v0.json"


def gpu_mib():
    out = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=False,
    ).stdout
    for row in out.splitlines():
        if not row.strip():
            continue
        pid, mem = [x.strip() for x in row.split(",")]
        if int(pid) == os.getpid():
            return int(mem)
    return None


def agent_cfg():
    from isaaclab_rl.rsl_rl import (
        RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg,
    )
    cfg = RslRlOnPolicyRunnerCfg(
        seed=SEED,
        device="cuda:0",
        num_steps_per_env=NUM_STEPS_PER_ENV,
        max_iterations=MAX_ITERATIONS,
        obs_groups={"policy": ["policy"], "critic": ["policy"]},
        save_interval=MAX_ITERATIONS,
        experiment_name=RUN_NAME,
        run_name=RUN_NAME,
        logger="tensorboard",
        policy=RslRlPpoActorCriticCfg(
            init_noise_std=0.5,
            actor_obs_normalization=False,
            critic_obs_normalization=False,
            actor_hidden_dims=[64, 64],
            critic_hidden_dims=[64, 64],
            activation="elu",
        ),
        algorithm=RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0,
            use_clipped_value_loss=True,
            clip_param=0.2,
            entropy_coef=0.0,
            num_learning_epochs=4,
            num_mini_batches=4,
            learning_rate=1.0e-3,
            schedule="fixed",
            gamma=0.99,
            lam=0.95,
            desired_kl=0.01,
            max_grad_norm=1.0,
        ),
    )
    return cfg


def apply_config(path):
    global NUM_ENVS, NUM_STEPS_PER_ENV, MAX_ITERATIONS, SEED, RUN_NAME, LOG_DIR, REPORT
    cfg = json.loads(Path(path).read_text())
    train = cfg["train"]
    NUM_ENVS = int(train["num_envs"])
    NUM_STEPS_PER_ENV = int(train["num_steps_per_env"])
    MAX_ITERATIONS = int(train["max_iterations"])
    SEED = int(train["seed"])
    RUN_NAME = str(train["run"])
    LOG_DIR = ROOT / "simulation/isaac/output/rl" / RUN_NAME
    REPORT = ROOT / "robot/reports/data" / f"insert_train_{RUN_NAME.rsplit('_', 1)[-1]}.json"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", type=Path, default=None)
    args = ap.parse_args()
    if args.config is not None:
        apply_config(args.config)

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    env_cfg = InsertEnvCfg()
    env_cfg.scene.num_envs = NUM_ENVS
    env_cfg.seed = SEED
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner_cfg = agent_cfg()
    runner = OnPolicyRunner(wrapped, runner_cfg.to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    t0 = time.time()
    runner.learn(num_learning_iterations=MAX_ITERATIONS, init_at_random_ep_len=False)
    elapsed = time.time() - t0
    ckpt = LOG_DIR / f"model_{MAX_ITERATIONS - 1}.pt"
    # rsl_rl saves at iterations that hit save_interval; also save the final policy explicitly.
    final = LOG_DIR / "model_final.pt"
    runner.save(str(final))
    report = {
        "label": f"MEASUREMENT: rsl_rl PPO run {RUN_NAME}, oracle insertion env, not a Phase 5 comparison",
        "run": RUN_NAME,
        "oracle": True,
        "num_envs": NUM_ENVS,
        "num_steps_per_env": NUM_STEPS_PER_ENV,
        "max_iterations": MAX_ITERATIONS,
        "seed": SEED,
        "elapsed_s": elapsed,
        "gpu_this_process_mib": gpu_mib(),
        "checkpoint": str(final.relative_to(ROOT)),
        "checkpoint_exists": final.is_file(),
        "log_dir": str(LOG_DIR.relative_to(ROOT)),
        "reward_weights": "ASSUMPTION placeholders in InsertEnvCfg; not tuned",
        "ppo": "ASSUMPTION first-run settings; not a trainer selection study",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("train", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
