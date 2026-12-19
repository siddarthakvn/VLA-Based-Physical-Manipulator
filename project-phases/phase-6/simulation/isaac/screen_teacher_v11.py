#!/usr/bin/env python3
"""Phase 6: screen extra training offsets with the 6/6 teacher.

  ~/isaacsim-511-env/bin/python simulation/isaac/screen_teacher_v11.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
CONFIG = ROOT / "robot/reports/data/insert_oracle_v11_teacher_screen.json"
REPORT = ROOT / "robot/reports/data/insert_teacher_v11_screen.json"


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

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)

    rows = []
    for up_mm, lat_mm in cfg["candidate_offsets_mm"]:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        wrapped.reset()
        oneshot_used = False
        while True:
            action_np, fired = teacher_action(env.tip_true_port(), teacher_cfg, oneshot_used)
            if fired:
                oneshot_used = True
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            _, _, dones, _ = wrapped.step(action)
            if int(dones[0]) == 1:
                row = {
                    "offset_mm": [float(up_mm), float(lat_mm)],
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "steps": env.last_steps,
                    "tip_mm": env.last_tip_mm,
                    "penetration_mm": env.last_penetration_mm,
                    "oneshot": bool(oneshot_used),
                }
                rows.append(row)
                print("screen", row, flush=True)
                break

    report = {
        "label": "MEASUREMENT: teacher screen of extra training offsets, ADR 0005",
        "successes": sum(row["success"] for row in rows),
        "n": len(rows),
        "trials": rows,
        "seated_offsets_mm": [row["offset_mm"] for row in rows if row["success"]],
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("screen_eval", {"successes": report["successes"], "n": report["n"], "seated": report["seated_offsets_mm"]}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
