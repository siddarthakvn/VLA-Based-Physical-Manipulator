# Phase 7: domain randomization and measured insertion outcomes (complete 2026-12-21)

Goal: randomize the simulated insertion task and record failure cases. The exit is a written randomization set and measured outcomes. Robustness is not the exit gate.

**Exit criteria (met in simulation):** a frozen randomization set and measured outcomes. Contract: [ADR 0007](docs/decisions/0007-domain-randomization-contract.md). Success definition: [ADR 0005](docs/decisions/0005-baseline-insertion-contract.md).

Every number below is a **simulation** result (Isaac Sim 5.1.0, Isaac Lab 2.3.0, RTX 4050 Laptop 6 GB). True Isaac poses score ADR 0005. Oracle evaluations used the true tip. Perception evaluations fed the controller perceived poses only.

**Status:** Closed on the user's go, 2026-12-21.  
**Scope:** Simulation only. Isaac Sim 5.1.0.  
**Success definition:** ADR 0005, unchanged. Penetration budget 0.1 mm, unchanged.  
**Contract:** ADR 0007.

Labels: FACT / MEASUREMENT / COMPUTED / INTERPRETATION / CONCLUSION.

No robustness claim. No sim-to-real claim. Phase 8 stays closed.

## Exit

ADR 0007 exit is a written randomization set and measured outcomes. Both exist.

- Frozen set-1: `robot/reports/data/phase7_set1_config.json`
- Seed `20261220`, 16 trials
- SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`

## Recorded set-1 scores

Oracle aiming and perception-in-the-loop aiming are separate.

| Controller | Aiming | Score |
|------------|--------|-------|
| Scripted N1 | Perception | **0 / 16** |
| Learned `insert_oracle_v12` round 0 | Perception | **0 / 16** |
| Scripted teacher v8 | Oracle | **0 / 16** |
| Learned `insert_oracle_v12` round 0 | Oracle | **0 / 16** |

**MEASUREMENT.** N1 failures: 7 penetration aborts, 4 tracking aborts, 5 search-budget exhaustions. Combined N1 record: `experiments/2026-12-20-phase7-set1/results/phase7_n1_perception_resume_8_15.json`.

**MEASUREMENT.** Teacher hold depths stayed between −1.922 mm and +0.473 mm. No teacher hold reached 14 mm. Record: `robot/reports/data/phase7_oracle.json`.

**CONCLUSION.** The recorded set-1 zero is not explained by perception alone. The true-pose teacher also scored **0 / 16**.

Phase 6 scores stay comparison records: learned oracle **5 / 6**, teacher **6 / 6**, learned perception on the Phase 5 shifts **0 / 8**. Phase 5 N1 remains **1 / 8**. Those are not set-1 scores.

## Diagnostics

These tallies are not set-1 scores.

| Diagnostic | Result |
|------------|--------|
| Zero-randomization teacher control | Success |
| Translation-only, set-1 ids 0–3 | **0 / 4** |
| Translation sweep | **10 / 20** |
| Axis isolation | **17 / 25**. Z **8 / 8**, X **7 / 8**, Y **1 / 8** |
| Rotation-only, one axis at a time | **22 / 49**. Roll **7 / 16**, yaw **1 / 16**, pitch **13 / 16** |
| Factor isolation, teacher v8 | **7 / 49**. Translation **6 / 16**. Combined rotation **0 / 16**. Grasp **0 / 16** |
| Plug-align controller | **0 / 33**, including a failed zero control |

## Later independent controller rounds

A later independent agent ran additional simulation controllers in a separate folder. Those runs do not rewrite the recorded set-1 scores above.

| Round | Oracle combined set-1 | Perception combined set-1 |
|-------|------------------------|---------------------------|
| Round 1, `pivot5dof_v7` / `v6` perception | **0 / 16** | **0 / 16** |
| Round 2, `r2` and `r2b` | **0 / 16** | **0 / 16** on `r2b` |
| Round 3a | **0 / 16** | No result file |
| Round 3b | **1 / 16** | **0 / 16** |

**MEASUREMENT.** Round 3b seated set-1 id 5. Hold tip `[0.018, -0.036, 14.411]` mm. Maximum penetration 0.0699 mm. Supervisor did not abort.

**MEASUREMENT.** Round 3b isolated oracle scores: translation **12 / 16**, rotation **0 / 16**, grasp **4 / 16**.

**MEASUREMENT.** Round 1 `pivot5dof_v7` isolated oracle scores: translation **12 / 16**, rotation **1 / 16**, grasp **4 / 16**. Combined set-1 remained **0 / 16**.

**MEASUREMENT.** Round 3a oracle combined set-1 was **0 / 16**. A Round 3a perception config was written. No Round 3a perception result file exists.

**INTERPRETATION.** Isolated gains did not produce a reliable combined set-1 result. The best measured combined oracle score is **1 / 16**. Perception remained **0 / 16**.

**INTERPRETATION.** Later reports describe a seated-pose search in which only set-1 ids 5 and 10 had a seated pose with penetration ≤ 0.1 mm. That search is not a proof that every future controller must score **0 / 16**. The measured combined outcome is oracle **1 / 16** and perception **0 / 16**.

## Conclusion

Phase 7 is closed with measured outcomes. The written randomization set was scored. The recorded controllers scored **0 / 16**. A later oracle controller scored **1 / 16**. No controller reached a reliable randomized insertion result. Camera-guided physical insertion is not demonstrated.


## Contents

| Path | What |
|------|------|
| `docs/decisions/0007-…` | Domain randomization contract and close result |
| `docs/decisions/0005-…` | ADR 0005 success definition used for every scored trial |
| `simulation/isaac/*phase7*`, `check_phase7_*.py`, `eval_phase7_*.py` | Set-1 freeze, scoring, and diagnostic runners |
| `simulation/isaac/safety_supervisor.py`, `gravity_ff.py`, `insert_env.py` | Safety checks, gravity bias, and the near-face environment |
| `scripts/ik_solver.py`, `scripts/check_fk.py` | IK and URDF FK used by the runners |
| `perception/` | M1 and P1b code used by the perception evaluations. Weights are kept local. |
| `robot/reports/data/` | Frozen set-1 list, measured JSON, and configs written before the runs |
| `experiments/` | Diagnostic reports, result JSON, and plots. Traces and logs stay local. |
| `antigravity/` | Later independent controller rounds: contracts, runners, configs, result JSON, and that agent's reports |

## Kept local

The public folder holds the findings, runners, measured JSON, diagnostic reports, and plots. These artifacts stay on the local machine, same policy as Phases 5 and 6:

- Policy checkpoints and perception weights
- Kit STL meshes and Isaac USD scenes
- Per-trial traces, logs, video, and the mission dashboard

## Reproducing

Use this folder as the working tree. First build the Phase 4 scene ([Phase 4](../phase-4/README.md)): URDF at `simulation/isaac/output/rj45_arm.urdf`, scene at `simulation/isaac/usd/rj45_scene.usd`. Retrain the perception weights with the Phase 4 scripts. Do not change `phase7_set1_config.json` after seeing results.

```bash
ISAAC=~/isaacsim-511-env/bin/python
URDF=simulation/isaac/output/rj45_arm.urdf
$ISAAC simulation/isaac/check_phase7_n1.py $URDF
$ISAAC simulation/isaac/eval_phase7_oracle.py $URDF
$ISAAC simulation/isaac/eval_phase7_policy_perception.py $URDF
```

The recorded set-1 scores stay **0 / 16**. A later oracle controller scored **1 / 16**. Perception remained **0 / 16**. The safety supervisor still gates every command. The language layer is outside this phase and never outputs raw PWM. No sim-to-real claim is made. Phase 8 stays closed.
