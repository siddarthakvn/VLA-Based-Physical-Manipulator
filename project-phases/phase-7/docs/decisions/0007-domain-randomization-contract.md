# ADR 0007: Domain randomization contract (simulation, Phase 7)

**Status:** Accepted (2026-12-19), opened with the user's go for Phase 7. Closed 2026-12-21 on the user's go.

**Context:**
- Roadmap Phase 7: randomize the insertion task and report failure cases. Exit needs a written randomization set and measured outcomes. Robustness is not claimed from the phase opening.
- Phase 5 scored scripted N1 with perception in the loop at **1 / 8** on frozen jack translations. Grasp was nominal. Fixture rotation was zero.
- Phase 6 scored the learned policy at **0 / 8** on that same list. Oracle learned score remains **5 / 6**. Scripted teacher remains **6 / 6**.
- ADR 0005 success stays unchanged. True Isaac poses score. Perception outputs poses only.
- Carried simulation limits: gravity sag 5.73 mm uncompensated, compensated stream residual 0.24 mm, drive lag about 0.21 mm, M1 socket tilt error about 7°, near-contact plug error about 1 mm, RJ45 clearance about ±0.11 mm.

## Decisions

### 1. Scope

- Phase 7 is simulation only: Isaac Sim 5.1.0 and Isaac Lab 2.3.0 already in `~/isaacsim-511-env`.
- First work is evaluation of the existing controllers on a frozen randomized list. Retraining is optional later work, not the exit gate.
- A later retrain, if run, uses a separate training distribution and is scored on a held-out list written before that evaluation.
- Voice, hardware, MoveIt, and `ros2_control` stay outside this phase.

### 2. Success and safety

- Success remains ADR 0005: tip depth ≥ 14 mm, `|up|` and `|lateral|` ≤ 0.5 mm, 1 s hold, supervisor never aborted, penetration ≤ 0.1 mm.
- Every command still passes the Phase 5 safety supervisor.
- Gravity feed-forward stays on.
- Oracle aiming and perception-in-the-loop aiming are scored in separate tables.

### 3. Controllers under test

Written before any scored Phase 7 run:

1. Phase 5 scripted N1 with M1 and same-image P1b. This is the primary perception-in-the-loop controller.
2. `insert_oracle_v12` round 0, same perceived approach and handoff as `insert_policy_perception_config.json`.
3. Oracle diagnostics, separate tables: scripted teacher `v8` and `insert_oracle_v12` round 0, true poses for aiming and scoring.

The old scores **1 / 8**, **0 / 8**, **5 / 6**, and **6 / 6** stay comparison records. They are not Phase 7 results.

### 4. First randomization set

**DEFINITION.** Set 1 freezes these factors. Ranges are **ASSUMPTION** unless a row cites a prior measurement. The frozen trial list is `robot/reports/data/phase7_set1_config.json`, generated from seed `20261220` by `simulation/isaac/freeze_phase7_set1.py` before any scored run. Ranges, seed, trial count, and controllers stay fixed.

| Factor | Set-1 range | Label |
|--------|-------------|-------|
| Jack translation | Phase 5 box: x ∈ [−3, 3] mm, y ∈ [−6, 6] mm, z ∈ [−5, 5] mm | ASSUMPTION, reused from `insertion_trial_config.json` |
| Jack roll in the wall | Uniform [−2°, +2°] about the port axis | ASSUMPTION, first component of Phase 4 `jack_rot_deg` |
| Jack yaw and pitch | Uniform [−5°, +5°] each | ASSUMPTION, other two components of Phase 4 `jack_rot_deg` |
| Grasp shift | Uniform within Phase 4 dataset bounds: ±1.0 mm tool0 x, ±0.3 mm tool0 y, ±2.0 mm tool0 z | ASSUMPTION, `generate_dataset.py` |
| Grasp rotation | Uniform within ±3°, ±3°, ±5° about tool0 x, y, z, applied about the plug tip | ASSUMPTION, `generate_dataset.py`. If the runner cannot apply this rigid offset, the config records the deferral before the run. |
| Trial count | 16 | ASSUMPTION, coverage choice, not a power calculation |
| Seed | `20261220` | DEFINITION |

Held fixed in set 1:

- Camera mount at nominal.
- Gravity compensation on. No mass or drive-gain jitter.
- Lighting, texture, and sensor noise deferred.
- Jack geometry stays the Phase 3 sharp-box model.
- ADR 0005 bands and the 0.1 mm penetration budget.

The Phase 5 eight jack shifts may be replayed only as a labelled control subset. That replay is not the Phase 7 randomization result.

### 5. Later sets

Wider jack translation up to the Phase 4 envelope ±5 / ±10 / ±10 mm, camera-mount residual ±1 mm / ±1°, and appearance noise each need their own written config before they are run. No real-camera noise model has been measured.

### 6. Reporting

Results stay empty until a run writes a complete report. Each scored trial records the drawn factors, controller, ADR 0005 pass or fail, true tip in the true port, penetration, abort reason, and, for perception runs, M1/P1b validity. Aggregates report `k / n` on this list only, plus failure counts by reason. Simulation limits are stated with the scores.

## Consequences

- No Phase 7 success count exists until a scored run finishes.
- Oracle **5 / 6** and teacher **6 / 6** do not become perception-in-the-loop results.
- No sim-to-real claim follows from a Phase 7 simulation run.
- Phase 8 stays closed.

## Result (2026-12-21, Phase 7 close)

**MEASUREMENT.** Frozen set-1 scored **0 / 16** for scripted N1, learned perception, teacher v8, and learned oracle.

**MEASUREMENT.** A later independent oracle controller scored **1 / 16** on the same frozen combined poses. Perception remained **0 / 16**.

**CONCLUSION.** The written set and the measured outcomes both exist. No robustness claim is made. Phase 7 closed on the user's go. Findings: `robot/reports/PHASE7_FINDINGS.md`.
