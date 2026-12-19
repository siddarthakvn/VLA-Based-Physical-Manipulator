#!/usr/bin/env python3
"""Phase 6: replay the logged v3 aligned actions from the aligned start.

  ~/isaacsim-511-env/bin/python simulation/isaac/replay_v3_actions.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
SOURCE = ROOT / "robot/reports/data/insert_policy_actions_v3.json"
REPORT = ROOT / "robot/reports/data/insert_v3_action_replay.json"


def main():
    logged = json.loads(SOURCE.read_text())
    episode = next(ep for ep in logged["episodes"] if ep["offset_mm"] == [0.0, 0.0])
    actions = [row["action"] for row in episode["rows"]]

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import torch
    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    env_cfg = InsertEnvCfg()
    env_cfg.seed = 20261219
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    env.cfg.reset_up_mm = 0.0
    env.cfg.reset_lat_mm = 0.0
    wrapped.reset()

    rows = []
    done = False
    for step, act in enumerate(actions):
        tip = env.tip_true_port().tolist()
        action = torch.tensor([act], device=env.device, dtype=torch.float32)
        _, _, dones, _ = wrapped.step(action)
        rows.append({"step": step, "tip_mm": tip, "action": act})
        if int(dones[0]) == 1:
            done = True
            break

    report = {
        "label": "MEASUREMENT: open-loop replay of logged v3 aligned actions",
        "source": str(SOURCE.relative_to(ROOT)),
        "steps_replayed": len(rows),
        "episode_done": done,
        "success": bool(env.last_success) if done else False,
        "aborted": bool(env.last_aborted) if done else False,
        "tip_end_mm": env.last_tip_mm if done else env.tip_true_port().tolist(),
        "penetration_mm": float(env.penetration_mm()) if done else None,
        "rows": rows,
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("replay", {k: report[k] for k in ("steps_replayed", "success", "aborted", "tip_end_mm", "penetration_mm")}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
