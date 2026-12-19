#!/usr/bin/env python3
"""Phase 6: score every saved insert_oracle_v12 round on the frozen offset list.

  ~/isaacsim-511-env/bin/python simulation/isaac/eval_insert_v12.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
TRAIN_CFG = ROOT / "robot/reports/data/insert_oracle_v12_config.json"
REPORT = ROOT / "robot/reports/data/insert_eval_v12_offsets.json"
ROUNDS = (0, 1, 2, 3)


def score_checkpoint(env, wrapped, policy, offsets):
    import torch

    rows = []
    for up_mm, lat_mm in offsets:
        env.cfg.reset_up_mm = float(up_mm)
        env.cfg.reset_lat_mm = float(lat_mm)
        obs, _ = wrapped.reset()
        start = env.tip_true_port().tolist()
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
                    "tip_mm": env.last_tip_mm,
                    "success": bool(env.last_success),
                    "aborted": bool(env.last_aborted),
                    "penetration_mm": env.last_penetration_mm,
                    "steps": env.last_steps,
                }
                rows.append(row)
                print("offset", row["offset_mm"], row["success"], row["first_action"], row["tip_mm"], flush=True)
                break
    return rows


def main():
    train_cfg = json.loads(TRAIN_CFG.read_text())
    eval_cfg = json.loads((ROOT / train_cfg["eval_offsets"]).read_text())
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    from insert_env import InsertEnv, InsertEnvCfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from rsl_rl.runners import OnPolicyRunner
    from train_insertion import agent_cfg

    run_dir = ROOT / "simulation/isaac/output/rl" / train_cfg["run"]
    checkpoints = [run_dir / f"model_round_{rnd}.pt" for rnd in ROUNDS]
    missing = [str(path) for path in checkpoints if not path.is_file()]
    if missing:
        raise SystemExit("missing checkpoints: " + ", ".join(missing))

    env_cfg = InsertEnvCfg()
    env_cfg.seed = int(train_cfg["seed"])
    env = InsertEnv(env_cfg)
    wrapped = RslRlVecEnvWrapper(env, clip_actions=1.0)
    runner = OnPolicyRunner(wrapped, agent_cfg().to_dict(), log_dir=None, device="cuda:0")

    round_reports = []
    for rnd, ckpt in zip(ROUNDS, checkpoints):
        runner.load(str(ckpt), load_optimizer=False)
        policy = runner.get_inference_policy(device=env.device)
        print("checkpoint", ckpt.name, flush=True)
        rows = score_checkpoint(env, wrapped, policy, eval_cfg["offsets_mm"])
        n_ok = sum(row["success"] for row in rows)
        round_reports.append({
            "round": rnd,
            "checkpoint": str(ckpt.relative_to(ROOT)),
            "n": len(rows),
            "successes": n_ok,
            "trials": rows,
        })
        print("eval_round", {"round": rnd, "successes": n_ok, "n": len(rows)}, flush=True)

    best = max(round_reports, key=lambda item: (item["successes"], -item["round"]))
    report = {
        "label": "MEASUREMENT: oracle offset evaluation of every saved insert_oracle_v12 round, ADR 0005 scoring",
        "oracle": True,
        "config": str(TRAIN_CFG.relative_to(ROOT)),
        "rounds": round_reports,
        "best_round": best["round"],
        "best_successes": best["successes"],
        "n": best["n"],
        "note": "Every saved round is reported. Frozen Phase 5 near-face offsets. Training offsets were separate. Not the Phase 5 perception 1/8 set.",
    }
    REPORT.write_text(json.dumps(report, indent=1))
    print("eval", {"best_round": best["round"], "best_successes": best["successes"], "n": best["n"]}, flush=True)
    wrapped.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
