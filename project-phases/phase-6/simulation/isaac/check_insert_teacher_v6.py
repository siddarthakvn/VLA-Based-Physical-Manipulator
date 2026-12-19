#!/usr/bin/env python3
"""Phase 6: score the near-face recheck teacher on the frozen offset list.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_insert_teacher_v6.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v6_teacher_config.json"
REPORT = ROOT / "robot/reports/data/insert_teacher_v6.json"


def teacher_action(tip, cfg):
    up, lat, depth = [float(x) for x in tip]
    coarse = depth < cfg["coarse_until_depth_mm"] and (
        abs(up) > cfg["coarse_deadband_mm"] or abs(lat) > cfg["coarse_deadband_mm"]
    )
    fine = depth < cfg["fine_until_depth_mm"] and (
        abs(up) > cfg["fine_deadband_mm"] or abs(lat) > cfg["fine_deadband_mm"]
    )
    if coarse or fine:
        action = np.array([-up, -lat, 0.0], float)
    else:
        action = np.array([0.0, 0.0, 1.0], float)
    return np.clip(action, -1.0, 1.0)


def main():
    cfg = json.loads(CONFIG.read_text())
    offsets = json.loads((ROOT / cfg["offsets"]).read_text())["offsets_mm"]
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)

    rows = []
    for up_mm, lat_mm in offsets:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        wrapped.reset()
        start = env.tip_true_port().tolist()
        first = None
        corrections = 0
        while True:
            action_np = teacher_action(env.tip_true_port(), cfg)
            if first is None:
                first = action_np.tolist()
            if action_np[2] == 0.0:
                corrections += 1
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            _, _, dones, _ = wrapped.step(action)
            if int(dones[0]) == 1:
                row = {
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "start_tip_mm": start,
                    "first_action": first,
                    "corrections": corrections,
                    "tip_mm": env.last_tip_mm,
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "penetration_mm": env.last_penetration_mm,
                    "steps": env.last_steps,
                }
                rows.append(row)
                print("teacher_v6", row["offset_mm"], row["success"], row["corrections"], row["tip_mm"], flush=True)
                break

    n_ok = sum(row["success"] for row in rows)
    report = {
        "label": "MEASUREMENT: near-face recheck teacher on frozen offsets, ADR 0005",
        "oracle": True,
        "config": str(CONFIG.relative_to(ROOT)),
        "successes": n_ok,
        "n": len(rows),
        "trials": rows,
        "note": "Scripted oracle teacher. Not a learned policy. Not the Phase 5 perception 1/8 set.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("teacher_v6_eval", {"successes": n_ok, "n": len(rows)}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
