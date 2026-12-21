#!/usr/bin/env python3
"""Phase 6-clone: score the parallel-trained policy on the frozen Phase 6 offsets.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_phase6_clone_offsets.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
OFFSETS = ROOT / "robot/reports/data/insert_oracle_v3_offset_config.json"
CKPT = ROOT / "simulation/isaac/output/rl/phase6_clone/model_final.pt"
REPORT = ROOT / "robot/reports/data/phase6_clone_eval_offsets.json"


def main():
    if REPORT.exists():
        raise SystemExit(f"refusing to overwrite {REPORT}")
    if not CKPT.is_file():
        raise SystemExit(f"missing checkpoint {CKPT}")
    offsets = json.loads(OFFSETS.read_text())["offsets_mm"]
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env_parallel import InsertEnvParallel, InsertEnvParallelCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    env_cfg = InsertEnvParallelCfg()
    env_cfg.seed = 20261221
    env_cfg.scene.num_envs = 1
    env_cfg.random_reset = False
    env = InsertEnvParallel(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")
    runner.load(str(CKPT), load_optimizer=False)
    policy = runner.get_inference_policy(device=env.device)

    rows = []
    for up_mm, lat_mm in offsets:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        start = env.tip_true_port(0).tolist()
        first = None
        while True:
            with torch.inference_mode():
                action = policy(obs)
            if first is None:
                first = action[0].detach().cpu().tolist()
            obs, _, dones, _ = wrapped.step(action)
            if int(dones[0]) == 1:
                row = {
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "start_tip_mm": start,
                    "first_action": first,
                    "tip_mm": env.last_tip_mm[0],
                    "success": bool(env.last_success[0]),
                    "aborted": bool(env.last_aborted[0]),
                    "penetration_mm": float(env.last_penetration_mm[0]),
                    "steps": int(env.last_steps[0]),
                }
                rows.append(row)
                print("offset", row, flush=True)
                break
    report = {
        "label": "MEASUREMENT: phase 6-clone oracle offset evaluation, ADR 0005",
        "oracle": True,
        "checkpoint": str(CKPT.relative_to(ROOT)),
        "offsets": str(OFFSETS.relative_to(ROOT)),
        "n": len(rows),
        "successes": sum(int(r["success"]) for r in rows),
        "rows": rows,
        "note": "Not a perception score. Recorded Phase 6 score stays 5 / 6.",
    }
    REPORT.write_text(json.dumps(report, indent=1) + "\n")
    print("rates", report["successes"], "/", report["n"], flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
