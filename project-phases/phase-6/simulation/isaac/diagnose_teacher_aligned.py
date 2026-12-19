#!/usr/bin/env python3
"""Phase 6: log the v8 teacher tip path on the aligned start.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_teacher_aligned.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
REPORT = ROOT / "robot/reports/data/insert_teacher_aligned_path.json"
TEACHER = ROOT / "robot/reports/data/insert_oracle_v8_teacher_config.json"


def main():
    teacher_cfg = json.loads(TEACHER.read_text())
    from check_insert_teacher_v8 import teacher_action
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env_cfg = InsertEnvCfg()
    env_cfg.seed = 20261219
    env_cfg.reset_up_mm = 0.0
    env_cfg.reset_lat_mm = 0.0
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    wrapped.reset()
    oneshot_used = False
    path = [{"step": 0, "tip_mm": env.tip_true_port().tolist(), "action": None}]
    step = 0
    while True:
        action_np, fired = teacher_action(env.tip_true_port(), teacher_cfg, oneshot_used)
        if fired:
            oneshot_used = True
        action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
        _, _, dones, _ = wrapped.step(action)
        step += 1
        row = {
            "step": step,
            "action": action_np.tolist(),
            "tip_mm": env.tip_true_port().tolist(),
            "penetration_mm": float(env.penetration_mm()),
            "oneshot": bool(fired),
        }
        path.append(row)
        print("step", step, [round(x, 3) for x in row["action"]], [round(x, 3) for x in row["tip_mm"]], round(row["penetration_mm"], 4), flush=True)
        if int(dones[0]) == 1:
            break

    report = {
        "label": "MEASUREMENT: v8 teacher aligned tip path",
        "success": bool(env.last_success),
        "aborted": bool(env.last_aborted),
        "steps": env.last_steps,
        "tip_mm": env.last_tip_mm,
        "penetration_mm": env.last_penetration_mm,
        "path": path,
        "note": "Diagnostic of the scripted teacher. Not a learned-policy score.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("teacher_aligned", {"success": report["success"], "steps": report["steps"], "tip_mm": report["tip_mm"]}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
