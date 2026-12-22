#!/usr/bin/env python3
"""Phase 8: score the frozen command list against the scene catalog.

  python3 scripts/check_phase8_commands.py
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from language.ground_command import ground, load_scene  # noqa: E402

CONFIG = ROOT / "robot/reports/data/phase8_command_config.json"
REPORT = ROOT / "robot/reports/data/phase8_command_check.json"


def main():
    if REPORT.exists():
        raise SystemExit(f"refusing to overwrite {REPORT}")
    cfg = json.loads(CONFIG.read_text())
    scene = load_scene(ROOT / cfg["scene"])
    rows = []
    for item in cfg["commands"]:
        got = ground(item["text"], scene)
        if item["expect"] == "accept":
            ok = (
                got.get("valid") is True
                and got.get("cable_id") == item["cable_id"]
                and got.get("port_id") == item["port_id"]
                and "pwm" not in got
                and "joints" not in got
            )
        else:
            ok = got.get("valid") is False and got.get("reason") == item["reason"]
        row = {
            "id": item["id"],
            "text": item["text"],
            "expect": item["expect"],
            "got": got,
            "match": bool(ok),
        }
        rows.append(row)
        print(item["id"], "match" if ok else "MISMATCH", got, flush=True)
    report = {
        "label": "MEASUREMENT: Phase 8 text grounding on the frozen command list. Not an insertion score.",
        "config": str(CONFIG.relative_to(ROOT)),
        "n": len(rows),
        "matches": sum(int(r["match"]) for r in rows),
        "rows": rows,
        "note": "ASR is not installed. These results are typed transcripts only.",
    }
    REPORT.write_text(json.dumps(report, indent=1) + "\n")
    print("matches", report["matches"], "/", report["n"], flush=True)


if __name__ == "__main__":
    main()
