# Intermediate findings after Phase 8 (published 2026-12-22)

This page is an intermediate record between Phase 8 and Phase 9. The seating and MoveIt work stays open. Phase 9 hardware stays closed.

Scope: simulation only. Isaac Sim 5.1.0. ROS 2 Humble.

Contracts: [ADR 0010](docs/decisions/0010-simulation-command-path.md) and [ADR 0011](docs/decisions/0011-simulation-seating-and-moveit-planner.md). Findings: [INTERMEDIATE_AFTER_PHASE8_FINDINGS.md](robot/reports/INTERMEDIATE_AFTER_PHASE8_FINDINGS.md).

ADR 0005 stays the insertion success definition. The penetration budget stays 0.1 mm. A command-path motion or a MoveIt plan is not insertion success. Oracle seating and perception seating stay separate. No sim-to-real claim.

## Findings

| Check | Result | Label |
|-------|--------|-------|
| Typed visual command check | **8 / 8** | MEASUREMENT |
| Command-path replay seating | Failed ADR 0005. Tip depth -0.289 mm | MEASUREMENT |
| Gravity-biased stream seating | Failed ADR 0005. Tip depth -0.272 mm | MEASUREMENT |
| Nominal oracle N1 | Seated. Tip after hold depth 14.997 mm | MEASUREMENT |
| MoveIt coarse plan | Succeeded. 8 waypoints. End error 0.513° | MEASUREMENT |
| Accepted insert, MoveIt then oracle N1 | Seated. Penetration 0.00020 mm | MEASUREMENT |
| Live spoken seating session | 3 seated, 1 reject | MEASUREMENT |
| Perception-aimed nominal seating | Failed ADR 0005. Penetration abort 0.182 mm | MEASUREMENT |
| Perception near-face repair then N1 | Failed ADR 0005. 856 probes, `entered` False | MEASUREMENT |

**MEASUREMENT.** The repair left the true near tip at `[-0.358, 0.044, -1.540]` mm. Lateral 0.044 mm is inside the 0.114 mm clearance. Up 0.358 mm is outside that clearance.

**FACT.** The live spoken loop stays on the oracle seating path. Recorded Phase 5 through Phase 8 scores stay unchanged.

## Read the recorded scores

The published runners refuse to overwrite the recorded reports.

```bash
python3 -c "import json; print(json.load(open('robot/reports/data/sim_command_check.json'))['score'])"
python3 -c "import json; print(json.load(open('robot/reports/data/sim_insert_moveit_n1_check.json'))['success'])"
python3 -c "import json; print(json.load(open('robot/reports/data/sim_insert_moveit_n1_perception_repair_check.json'))['success'])"
```

## Kept local

- Isaac USD scenes and the generated URDF
- Kit STL meshes
- Perception weights `m3_keypoints.pt` and `p1_keypoints.pt`
- Camera look images and live microphone WAV files
- Local Whisper and Isaac environments
- Mission dashboard

Reproduce perception aiming by restoring those local weights and the Isaac scene. Phase 9 stays closed.
