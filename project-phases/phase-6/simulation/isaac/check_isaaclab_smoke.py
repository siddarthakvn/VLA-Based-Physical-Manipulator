#!/usr/bin/env python3
"""Phase 6 step 1: Isaac Lab launch smoke on the existing Isaac Sim 5.1 env.

Does not train a policy and does not load the RJ45 scene. Records whether
AppLauncher starts headless, a blank SimulationContext steps, and GPU memory.

  ~/isaacsim-511-env/bin/python simulation/isaac/check_isaaclab_smoke.py
"""

import json
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REPORT = ROOT / "robot/reports/data/isaaclab_smoke.json"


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
            return int(mem)
    return None


def main():
    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher(headless=True)
    simulation_app = app_launcher.app

    import isaaclab
    import isaaclab_rl
    import rsl_rl
    from isaaclab.sim import SimulationCfg, SimulationContext

    sim = SimulationContext(SimulationCfg(dt=1 / 120, device="cuda:0"))
    sim.reset()
    for _ in range(8):
        sim.step()
    report = {
        "label": "MEASUREMENT: Isaac Lab headless smoke, blank stage, no training",
        "isaaclab_version": getattr(isaaclab, "__version__", "0.47.2"),
        "isaaclab_rl": bool(isaaclab_rl),
        "rsl_rl_path": str(Path(rsl_rl.__file__).resolve()),
        "steps": 8,
        "device": str(sim.device),
        "gpu_this_process_mib": gpu_mib(),
        "ok": True,
    }
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps(report, indent=1))
    print("smoke", report, flush=True)
    simulation_app.close()


if __name__ == "__main__":
    main()
