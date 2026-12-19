# ADR 0006: Learned insertion contract (Isaac Lab, Phase 6)

**Status:** Accepted (2026-12-19), opened with the user's go for Phase 6.

**Context:**
- Phase 5 recorded a scripted baseline: N1 search with M1+P1b in the loop succeeded on **1 / 8** frozen trials (`insertion_trials.json`). Failures were mostly plate contact and the 0.1 mm penetration abort.
- The arm has **5** revolute joints. Roll about the approach axis is not independently controllable (Phase 2 K1).
- Roadmap Phase 6: learn final alignment and insertion, not the whole task. Candidate action is a bounded pose delta. PPO is a candidate, not a selection. Reward weights stay **TBD** until measured.
- GPU budget is 6 GB VRAM. `rsl_rl` is already in `~/isaacsim-511-env`. Other trainers are not installed.

## Decisions

### 1. Scope

- Learn only the near-face alignment and insertion in simulation.
- Coarse approach stays the Phase 5 scripted path (gravity bias + M1), or a reset that places the plug near the jack. The policy does not start from home as the first experiment.
- Success remains ADR 0005. The Phase 5 **1 / 8** rate is the comparison baseline. A new scored set must be frozen before it is run.

### 2. Action and safety

- Policy outputs are bounded Cartesian deltas in the port frame, not PWM and not raw unbounded joint targets.
- Because the arm is 5-DOF, orientation deltas that the chain cannot realize are clipped or omitted. The first action set is **TBD** after a reachability check; the roadmap's 6-D delta is a candidate, not a locked interface.
- Every command still passes the Phase 5 safety supervisor (joint limits, step bounds, penetration abort). A learned action never skips that check.
- Perception, if used, still outputs poses only.

### 3. Trainer and stack

- Use the existing Isaac Lab 2.3.0 and Isaac Sim 5.1.0 in `~/isaacsim-511-env`.
- First trainer candidate: `rsl_rl` (already installed). Do not install skrl, rl_games, or sb3 unless a compatibility report is approved.
- Parallel environments stay few until a VRAM measurement says otherwise.

### 4. Rewards and contacts

- Reward terms and weights are **TBD** until a short experiment records them. Do not copy numbers from unrelated Isaac Lab tasks and treat them as tuned.
- Contact abort remains the ADR 0005 penetration budget unless a later measurement revises it in writing.

## Consequences

- Phase 6 code lives under `simulation/` and may call existing IK, supervisor, and perception modules.
- Domain randomization claims wait for Phase 7.
- No sim-to-real claim is made from a simulation training run.

## First action set (2026-12-19)

**MEASUREMENT** (`near_face_reach.json`, model IK, no simulator): from the near-face pose, every tested port-frame position delta of 0.25, 0.5 and 1.0 mm on each axis, and a 1 mm diagonal, solved with a joint step of at most 0.59°. Approach tilts of 0.5–2° also solved. Roll is not an independent command.

**Decision:** the first policy action is three bounded Cartesian deltas in the port frame (up, lateral, depth). The Euclidean step is capped at the ADR 0005 near-face limit of 1 mm. Approach stays on the port axis. Approach tilt is reachable and is left for a later action set.

## First run (2026-12-19)

Oracle env, aligned start, 1 environment, `rsl_rl` PPO, 8 iterations. Evaluation of that checkpoint: **0 / 4** ADR 0005 successes (`insert_eval_v0.json`).

A later scripted check, written before the run (`insert_oracle_v1_config.json`): constant depth action from the same aligned start seated in 21 steps, tip −0.069 / 0.023 / 14.997 mm (`insert_depth_oracle.json`). The 80-iteration oracle run `insert_oracle_v1` still evaluated **0 / 4** (`insert_eval_v1.json`). Neither score is a comparison with the Phase 5 **1 / 8** perception baseline. Reward weights and PPO settings remain **ASSUMPTION**.

## Aligned oracle clone (2026-12-19)

**MEASUREMENT.** One v1 episode logged mean action about 0.222 / 0.165 / 0.562 and ended near tip 1.25 / 2.51 / −0.98 mm (`insert_policy_actions_v1.json`).

**Definition before the clone.** `insert_oracle_v2_config.json`: fit the actor to scripted action `[0, 0, 1]` on observations from that seated rollout. Stop at mean absolute action error ≤ 0.02 or 2000 updates. Score 4 aligned oracle episodes with ADR 0005.

**MEASUREMENT.** Collection seated. Clone stopped at update 35 with mean absolute error 0.0175 and worst sample error 0.238 (`insert_train_v2.json`). Evaluation of that checkpoint: **4 / 4**. Each episode seated in 21 steps, tip about −0.069 / −0.036 / 14.427 mm, penetration about 0.0017 mm, no abort (`insert_eval_v2.json`).

**Scope.** This is the aligned oracle evaluation. The Phase 5 perception baseline remains **1 / 8**. The clone copies the depth command that already seats from an aligned start.

## Frozen oracle offsets (2026-12-19)

**Definition before the runs.** `insert_oracle_v3_offset_config.json` reuses the Phase 5 near-face offsets: aligned, ±0.8 mm up, ±0.8 mm lateral, and 1.2 / 0.6 mm.

**MEASUREMENT.** `insert_oracle_v2` scored **1 / 6**. Scripted `[0, 0, 1]` scored **1 / 6**. Only the aligned start seated (`insert_eval_v2_offsets.json`). The +0.8 mm up case aborted near the face. The other offset cases ended outside the face or timed out.

**MEASUREMENT.** A scripted oracle correct-then-insert, with the 0.2 mm deadband and −1.0 mm depth gate written first, scored **5 / 6** (`insert_correct_oracle.json`). Offset 1.2 / 0.6 mm aborted at step 52 with penetration 1.494 mm. That case stays in the frozen list.

## Correction clone (2026-12-19)

**Definition before the run.** `insert_oracle_v3_config.json`: clone the teacher on training offsets separate from the frozen eval list. Stop at mean action error ≤ 0.02 or 4000 updates.

**MEASUREMENT.** Teacher collection seated **13 / 13**. Clone stopped at update 526, mean error 0.0200, worst error 0.587. Evaluation of `insert_oracle_v3` on the frozen offsets: **1 / 6**. Only 1.2 / 0.6 mm seated (`insert_eval_v3_offsets.json`).

**MEASUREMENT.** Logged aligned actions, replayed open loop, reproduced the face stop. The teacher crosses the same face with 1 mm depth steps and seats.

**MEASUREMENT.** v4 required max action error ≤ 0.05. After 8000 updates the max error was 0.364, so the stop was not met and no insertion score was recorded. The worst fresh-fit sample is the aligned first step: predicted depth 0.637, teacher depth 1.0.

## Frozen-offset teacher (2026-12-19)

**MEASUREMENT.** A 0.05 mm deadband on the approach scored **0 / 6**. The aligned path oscillated after the first depth step. A one-shot that also fired after entry scored **1 / 6**.

**MEASUREMENT.** The outside-only one-shot teacher scored **6 / 6** on the frozen offsets (`insert_teacher_v8.json`). This is a scripted oracle teacher.

**MEASUREMENT.** The clone of that teacher did not meet max error ≤ 0.05. After 8000 updates the max error was 0.635. No learned insertion score was recorded for that clone.

**MEASUREMENT.** A later clone weighted every correction sample. After 8000 updates the mean error was 0.0175 and the max error was 0.998. The worst sample was the aligned first step: predicted depth 0.002, teacher depth 1.0. That clone was not scored.

**MEASUREMENT.** A clone that weighted both corrections and episode starts reached mean error 0.0130 and max error 0.545 after 8000 updates. The stop was not met, so that clone was not scored at training time. The worst sample predicted depth 0.455 where the teacher commanded depth 1.0.

## Learned offset scores (2026-12-19)

**MEASUREMENT.** After a later eval config was written, the v10 checkpoint scored **0 / 6** on the frozen offsets (`insert_eval_v10_offsets.json`).

**MEASUREMENT.** DAgger clone `insert_oracle_v11` scored **3 / 6** (`insert_eval_v11_offsets.json`). Training-offset DAgger success peaked at **14 / 17** and the final checkpoint was the only one saved.

**MEASUREMENT.** `insert_oracle_v12` saved every round. Frozen-offset scores were **5 / 6**, **4 / 6**, **2 / 6**, and **3 / 6** (`insert_eval_v12_offsets.json`). The best learned score is round 0, **5 / 6**. The miss was the aligned start: abort, penetration 0.149 mm, tip 0.167 / −0.012 / 0.066 mm.

**MEASUREMENT.** The v8 teacher aligned path commands depth 1.0 every step and seats with no correction (`insert_teacher_aligned_path.json`). After the first depth step the tip is at up 0.146 mm and depth −5.039 mm. After six steps the tip is at up −0.027 mm and depth −0.042 mm.

**MEASUREMENT.** `insert_oracle_v13` scored **1 / 6**. `insert_oracle_v14`, fine-tuned from the 5 / 6 checkpoint, also scored **1 / 6**.

**INTERPRETATION.** The best learned oracle policy on this frozen list is **5 / 6**. The scripted teacher remains **6 / 6**. These oracle scores are separate from the Phase 5 perception baseline **1 / 8**.

## Perception-in-the-loop evaluation (2026-12-19)

**Definition before the run.** `insert_policy_perception_config.json`: reuse the frozen Phase 5 jack shifts. Run the perceived approach to align depth −6 mm, then let `insert_oracle_v12` round 0 command the remaining motion. The policy observation is the perceived tip. True poses score ADR 0005 only.

**MEASUREMENT.** The learned policy scored **0 / 8** (`insert_policy_perception.json`). Four trials aborted on penetration. Four trials reached the 80-step budget with the tip still outside the seat. Trial 7, the Phase 5 success, ended at true tip −0.366 / 0.448 / −4.914 mm and perceived tip about −0.004 / −0.057 / −5.981 mm. GPU **1717 MiB**.

**MEASUREMENT.** An Isaac Lab GUI playback of the same checkpoint on the +0.8 mm up offset aborted, penetration 1.701 mm (`insert_policy_view.json`). That playback is visual only. The headless oracle score for that offset remains the earlier **5 / 6** evaluation.

**CONCLUSION.** Phase 6 closed on the user's go. The learned oracle offset score is **5 / 6**. The learned perception-in-the-loop score is **0 / 8**. The Phase 5 scripted baseline remains **1 / 8**.
