#!/usr/bin/env python3
"""Phase 6-clone: measure headless VRAM for one candidate parallel environment count.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_phase6_clone_vram.py --num-envs 1
"""

import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
COUNTS = (1, 2, 4, 8)
CAP_MIB = 4500
STEPS = 8


def gpu_snapshot():
    proc = subprocess.run(
        ["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=False,
    ).stdout
    process_mib = None
    for row in proc.splitlines():
        if not row.strip():
            continue
        pid, mem = [x.strip() for x in row.split(",")]
        if int(pid) == os.getpid():
            process_mib = int(float(mem))
            break
    total = subprocess.run(
        ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=False,
    ).stdout.strip()
    device_mib = int(float(total)) if total else None
    return process_mib, device_mib


def measure(num_envs):
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app
    import torch
    from insert_env_parallel import InsertEnvParallel, InsertEnvParallelCfg

    cfg = InsertEnvParallelCfg()
    cfg.seed = 20261221
    cfg.scene.num_envs = int(num_envs)
    cfg.random_reset = True
    env = InsertEnvParallel(cfg)
    action = torch.zeros((num_envs, 3), device=env.device)
    action[:, 2] = 1.0
    for _ in range(STEPS):
        env.step(action)
    process_mib, device_mib = gpu_snapshot()
    tips = [env.tip_true_port(i).tolist() for i in range(num_envs)]
    measured = process_mib if process_mib is not None else device_mib
    row = {
        "label": "MEASUREMENT: phase 6-clone headless VRAM smoke. Not an insertion score.",
        "num_envs": num_envs,
        "steps": STEPS,
        "gpu_process_mib": process_mib,
        "gpu_device_mib": device_mib,
        "gpu_mib": measured,
        "gpu_source": "process" if process_mib is not None else "device",
        "cap_mib": CAP_MIB,
        "tips_mm": tips,
        "ok": measured is not None and measured <= CAP_MIB,
    }
    out = ROOT / "robot/reports/data" / f"phase6_clone_vram_{num_envs}.json"
    out.write_text(json.dumps(row, indent=1) + "\n")
    print(json.dumps(row), flush=True)
    env.close()
    simulation_app.close()
    return row


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--num-envs", type=int, required=True)
    args = parser.parse_args()
    if args.num_envs not in COUNTS:
        raise SystemExit(f"num_envs must be one of {COUNTS}")
    try:
        measure(args.num_envs)
    except Exception:
        import traceback
        Path("/tmp/phase6_clone_vram_error.txt").write_text(traceback.format_exc())
        raise
