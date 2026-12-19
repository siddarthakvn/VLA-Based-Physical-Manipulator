#!/usr/bin/env python3
"""Phase 6: play the learned policy in the Isaac Lab window.

This is a visual check. It is not a new ADR 0005 score.
The offset below already seated in the frozen oracle evaluation.

  ~/isaacsim-511-env/bin/python simulation/isaac/view_insert_policy.py
"""

import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CKPT = ROOT / "simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt"
REPORT = ROOT / "robot/reports/data/insert_policy_view.json"
# Frozen oracle offset that insert_oracle_v12 round 0 seated.
OFFSET_MM = (0.8, 0.0)
HOLD_OPEN_S = 90.0


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=False)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    if not CKPT.is_file():
        raise SystemExit(f"missing checkpoint {CKPT}")

    env_cfg = InsertEnvCfg()
    env_cfg.seed = 20261219
    env = InsertEnv(env_cfg)
    env.render_enabled = True
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    env.cfg.reset_up_mm = float(OFFSET_MM[0])
    env.cfg.reset_lat_mm = float(OFFSET_MM[1])
    obs, _ = wrapped.reset()
    start = env.tip_true_port().tolist()
    print("view start", OFFSET_MM, start, flush=True)
    while simulation_app.is_running():
        with torch.inference_mode():
            action = policy(obs)
        obs, _, dones, _ = wrapped.step(action)
        if int(dones[0]) == 1:
            break

    result = {
        "label": "VISUAL: Isaac Lab playback of insert_oracle_v12 round 0. Not a new score.",
        "checkpoint": str(CKPT.relative_to(ROOT)),
        "offset_mm": list(OFFSET_MM),
        "start_tip_mm": start,
        "tip_mm": env.last_tip_mm,
        "success": bool(env.last_success),
        "aborted": bool(env.last_aborted),
        "penetration_mm": env.last_penetration_mm,
        "steps": env.last_steps,
    }
    REPORT.write_text(json.dumps(result, indent=1))
    print("view", result, flush=True)
    print("holding the window open", HOLD_OPEN_S, "s", flush=True)
    t_end = time.time() + HOLD_OPEN_S
    while simulation_app.is_running() and time.time() < t_end:
        env.sim.step(render=True)
        time.sleep(1.0 / 60.0)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
