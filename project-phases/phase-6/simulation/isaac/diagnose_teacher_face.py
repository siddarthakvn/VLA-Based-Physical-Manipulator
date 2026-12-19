#!/usr/bin/env python3
"""Phase 6: log the scripted teacher tip path on the aligned start and +0.8 mm up.

Compares the face crossing with the v3 policy log. Does not change ADR 0005.

  ~/isaacsim-511-env/bin/python simulation/isaac/diagnose_teacher_face.py
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
REPORT = ROOT / "robot/reports/data/insert_teacher_face_v3.json"
OFFSETS = [(0.0, 0.0), (0.8, 0.0)]
DEPTH_GATE = -1.0
DEADBAND = 0.2


def teacher_action(tip):
    up, lat, depth = [float(x) for x in tip]
    if depth < DEPTH_GATE and (abs(up) > DEADBAND or abs(lat) > DEADBAND):
        action = np.array([-up, -lat, 0.0], float)
    else:
        action = np.array([0.0, 0.0, 1.0], float)
    return np.clip(action, -1.0, 1.0)


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env = InsertEnv(InsertEnvCfg())
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)

    episodes = []
    for up_mm, lat_mm in OFFSETS:
        env.cfg.reset_up_mm = up_mm
        env.cfg.reset_lat_mm = lat_mm
        wrapped.reset()
        rows = []
        step = 0
        while True:
            tip = env.tip_true_port()
            action_np = teacher_action(tip)
            action = torch.as_tensor(action_np, device=env.device, dtype=torch.float32).unsqueeze(0)
            _, _, dones, _ = wrapped.step(action)
            rows.append({"step": step, "tip_mm": tip.tolist(), "action": action_np.tolist()})
            step += 1
            if int(dones[0]) == 1:
                episodes.append({
                    "offset_mm": [up_mm, lat_mm],
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "steps": env.last_steps,
                    "tip_end_mm": env.last_tip_mm,
                    "rows": rows,
                })
                print("teacher", episodes[-1]["offset_mm"], episodes[-1]["success"], flush=True)
                break

    report = {
        "label": "MEASUREMENT: scripted teacher tip path on two oracle starts",
        "episodes": [{k: ep[k] for k in ("offset_mm", "success", "aborted", "steps", "tip_end_mm", "rows")} for ep in episodes],
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("teacher_done", len(episodes), flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
