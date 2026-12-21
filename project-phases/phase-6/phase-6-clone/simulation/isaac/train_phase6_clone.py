#!/usr/bin/env python3
"""Phase 6-clone: PPO on the parallel insertion environment.

  ~/isaacsim-511-env/bin/python simulation/isaac/train_phase6_clone.py
"""

import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/phase6_clone_train_config.json"
LOG_DIR = ROOT / "simulation/isaac/output/rl/phase6_clone"
REPORT = ROOT / "robot/reports/data/phase6_clone_train.json"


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
            return int(float(mem))
    return None


def main():
    cfg_json = json.loads(CONFIG.read_text())
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    from insert_env_parallel import InsertEnvParallel, InsertEnvParallelCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    env_cfg = InsertEnvParallelCfg()
    env_cfg.seed = int(cfg_json["seed"])
    env_cfg.scene.num_envs = int(cfg_json["num_envs"])
    env_cfg.random_reset = True
    env_cfg.reset_span_mm = float(cfg_json["reset_span_mm"])
    env = InsertEnvParallel(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    runner_cfg = agent_cfg()
    runner_cfg.seed = int(cfg_json["seed"])
    runner_cfg.num_steps_per_env = int(cfg_json["num_steps_per_env"])
    runner_cfg.max_iterations = int(cfg_json["max_iterations"])
    runner_cfg.save_interval = int(cfg_json["max_iterations"])
    runner_cfg.experiment_name = "phase6_clone"
    runner_cfg.run_name = "phase6_clone"
    runner = OnPolicyRunner(wrapped, runner_cfg.to_dict(), log_dir=str(LOG_DIR), device="cuda:0")
    t0 = time.time()
    runner.learn(num_learning_iterations=int(cfg_json["max_iterations"]), init_at_random_ep_len=False)
    elapsed = time.time() - t0
    ckpt = LOG_DIR / "model_final.pt"
    runner.save(str(ckpt))
    report = {
        "label": "MEASUREMENT: phase 6-clone parallel PPO training. Not an insertion score.",
        "num_envs": int(cfg_json["num_envs"]),
        "max_iterations": int(cfg_json["max_iterations"]),
        "num_steps_per_env": int(cfg_json["num_steps_per_env"]),
        "seed": int(cfg_json["seed"]),
        "elapsed_s": elapsed,
        "gpu_this_process_mib": gpu_mib(),
        "checkpoint": str(ckpt.relative_to(ROOT)),
        "checkpoint_exists": ckpt.is_file(),
    }
    REPORT.write_text(json.dumps(report, indent=1) + "\n")
    print("train", report, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
