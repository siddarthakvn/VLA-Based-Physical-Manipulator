# ADR 0008: Phase 6-clone parallel-environment trial

**Status:** Accepted (2026-12-21), opened with the user's go. Phase 8 stays closed.

**Context:**
- Phase 6 trained and scored one environment at a time. Best learned oracle offset score: **5 / 6**. Learned perception on the Phase 5 shifts: **0 / 8**.
- Phase 7 frozen set-1 learned oracle score: **0 / 16**. Recorded set-1 scores stay unchanged.
- ADR 0006 kept parallel environments few until a VRAM measurement. No later measurement raised the count.
- The user asked to trial the usual Isaac Lab pattern: many copies of the arm learning together. Name: phase 6-clone.
- "Clone" here means parallel environments. It does not mean the earlier behavior-clone runs.

## Decisions

### 1. Scope

- Simulation only. Isaac Sim 5.1.0 and Isaac Lab 2.3.0 already installed.
- New parallel environment. The recorded Phase 6 `insert_env.py` stays unchanged.
- Trainer: `rsl_rl` PPO already in `~/isaacsim-511-env`. No new package install.
- Oracle aiming only. True tip in the true port. Perception is not part of this trial's keep rule.
- Success remains ADR 0005. Penetration budget stays 0.1 mm. The safety supervisor stays in the command path.
- The policy still outputs three bounded port-frame Cartesian deltas. No `joint_6`. No PWM.

### 2. Written before any scored run

- Phase 6 comparison list: frozen offsets in `robot/reports/data/insert_oracle_v3_offset_config.json`. Recorded learned score: **5 / 6**.
- Phase 7 comparison list: frozen set-1 in `robot/reports/data/phase7_set1_config.json`. Recorded learned oracle score: **0 / 16**.
- Do not edit either frozen list after this contract is written.
- Training resets sample near-face up and lateral offsets uniformly in `[-1.2, 1.2]` mm. Jack and grasp stay nominal. The frozen evaluation lists are not used as training starts.
- Seed `20261221`.
- PPO settings stay the Phase 6 ASSUMPTION values, except `num_envs`.
- Training length, written now: 400 iterations, 32 steps per environment.
- Reward weights stay the Phase 6 ASSUMPTION placeholders.

### 3. VRAM procedure

- Headless smoke counts: 1, 2, 4, 8.
- Record process GPU memory after 8 environment steps.
- Choose the largest tested count that completes and stays at or below 4500 MiB.
- Write that count into the train config before training starts.
- If only 1 environment fits, stop and report that the parallel trial could not run.

### 4. Keep rule

Keep the new checkpoint only if both comparisons are strictly better:

- Phase 6 frozen offsets: successes greater than **5 / 6**
- Phase 7 frozen set-1 oracle: successes greater than **0 / 16**

If either comparison fails, discard the new checkpoint as a replacement. Recorded Phase 6 and Phase 7 scores stay as they are. A GUI view is not a score. No robustness claim. No sim-to-real claim.

## Consequences

- Phase 8 stays closed.
- A better parallel score, if measured, is a simulation result only.
- Oracle scores stay separate from perception-in-the-loop scores.

## Result

**MEASUREMENT.** The scored trial used 8 environments. Frozen Phase 6 offsets: **0 / 6**. Frozen set-1 oracle: **0 / 16**.

**CONCLUSION.** The keep rule failed. The checkpoint is not kept. Recorded Phase 6 and Phase 7 scores stay unchanged. Experiment: `experiments/2026-12-21-phase6-clone/EXPERIMENT.md`.
