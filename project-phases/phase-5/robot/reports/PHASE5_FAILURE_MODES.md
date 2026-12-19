# Phase 5 failure modes: scripted insertion baseline (Isaac Sim, perception in the loop)

**Date:** 2026-12-19  
**Scope:**
- `docs/decisions/0005-baseline-insertion-contract.md`
- `simulation/isaac/` (`safety_supervisor.py`, `gravity_ff.py`, `check_coarse_approach.py`, `check_near_face.py`, `check_insertion_trials.py`)
- `perception/` (M1, P1b as used online)
- frozen trial config `robot/reports/data/insertion_trial_config.json`

**Purpose:** Phase 5 exit record for the **scripted** RJ45 insertion baseline. It lists where the controller, supervisor, and perception-in-the-loop stack can fail, with measured rates where available. Numbers are **simulation** (Isaac Sim 5.1.0, Phase 3/4 scene) unless labelled otherwise. Phase 2–4 failure modes still apply.

"Effect" is what goes wrong downstream if the item is ignored.

**Scored baselines (MEASUREMENT, simulation):**

| Set | Perception | Trials | Success (ADR 0005) | Source |
|-----|------------|--------|-------------------|--------|
| Step 4 near-face (oracle jack, written tip offsets) | No | 6 offsets × N1 | 2 / 6 | `near_face_check.json` |
| Step 5 randomized jack shifts | M1 + P1b same-image | 8 frozen | **1 / 8** | `insertion_trials.json` |

## 1. Contract, scoring and motion stack

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| B1 | Success is defined in ADR 0005 (depth ≥ 14 mm, |up|,|lat| ≤ 0.5 mm, 1 s hold, supervisor clean, penetration ≤ 0.1 mm). Online control uses **estimated** port and same-image tip offset; **true** `plug_tip` scores only. | **DEFINITION** | Claims must name which poses were used. Mixing oracle and estimated scores invalidates the baseline. | Keep runners labelled; oracle diagnostics stay separate (`check_near_face.py`). |
| B2 | Motion is Isaac joint PD + numerical IK (`scripts/ik_solver.py`). No MoveIt, no `ros2_control`, no ROS runtime on the insertion path. | **FACT** (phase gate) | Results do not transfer to a ROS hardware stack without a new integration phase. | Defer MoveIt until multi-goal or hardware path needs it (ADR 0005). |
| B3 | Five joints cannot set roll about the approach axis (Phase 2 K1). Fixture placement keeps latch-down near the nominal path (F5). | **COMPUTED** | Large jack tilt or grasp roll errors cannot be corrected in roll. | Fix socket tilt (Phase 4 S1) or accept tilt-tolerant geometry (chamfer, wider acceptance band). |
| B4 | Gravity sag is compensated by iterative joint bias (`gravity_ff.py`) before scored runs. Uncompensated sag was 5.73 mm (Phase 3 V2). | **MEASUREMENT** / **FACT** | Without bias, the tip starts low; insertion never reaches the written baseline. | Re-measure bias after drive or mass model changes. |

## 2. Perception in the loop (M1 + P1b)

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| L1 | **All eight step-5 trials had valid M1 and P1b** on the pre-insert look. Invalid M1 would abort per config; that path was not exercised in the scored set. | **MEASUREMENT** | Detection dropout near the face (Phase 4 S5) is untested on this baseline. | Add trials or logs where M1 fails in the near band; freeze-last-good policy needs measurement. |
| L2 | P1b `__call__` returns `valid: True` unconditionally; there is no quality gate on plug keypoints. | **FACT** | Bad plug poses still drive `corr` and same-image aiming. | Add a confidence or reprojection gate before correcting IK (Phase 6 prep or perception patch). |
| L3 | Same-image offset `inv(T_cam_port) @ T_cam_plug_tip` cancels mount/hand-eye bias **in principle** (ADR 0004 R1). Online aiming applies `corr = tip_si − tip_fk` in the **estimated** port frame. | **FACT** (design) | Wrong M1 rotation still rotates the corrected target; axis error remains. | Reduce tilt (S1); re-measure at align depth only. |
| L4 | Align-look **jack-axis error** on failures was about **1.2–2.8°**; the sole success (trial 7) had **~0.33°**. Port position error at align was often ~0.1–0.2 mm in-plane but **~0.5–1.7 mm** along the approach axis. | **MEASUREMENT** (step 5, score-only fields) | Tilt levered over stand-off and near-face motion mis-aims the spiral centre relative to the true opening (~±0.11 mm clearance). | Multi-view or larger marker; tighten M1 rotation; widen search only with supervisor budget review. |
| L5 | Far from contact, same-image depth in the port frame can disagree by several millimetres from FK (large `tip_si` z at pre-insert look). The controller does not command that raw depth; it uses `corr` at near/align after re-look. | **MEASUREMENT** (observed in logs) | Misleading if read as "perception error at the face" without stage context. | Log stage-specific errors only; avoid single-number perception summaries. |

## 3. Coarse approach and align stages

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| A1 | Coarse approach (step 3) with M1 reduced a +8 mm lateral jack shift to **~1.24 mm** residual at 25 mm stand-off, matching tilt lever arm (Phase 5 step 3). | **MEASUREMENT** | Perception-in-the-loop does not remove tilt residual before near-face. | Align re-look + N1 search; fix S1 for a tighter ceiling. |
| A2 | Trial **6** aborted during the **near** move with penetration **0.107 mm** before any spiral probe (`probes` not recorded). | **MEASUREMENT** | Some jack shifts violate the plate-contact budget on the path to s = −1 mm even after align. | Soften near approach, add face-distance check on commanded path, or shrink jack randomization envelope. |
| A3 | Retract after failed probes uses **align stand-off** s = −6 mm and **`bias_align`**, not pre-insert bias. Retract to s = −1 mm left the tip on the plate in step 4 development. | **FACT** (implemented) | Wrong retract depth stalls the spiral on the plate (step 4 learning). | Keep align retract; document in trial config. |

## 4. N1 contact-guided search

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| N1 | **Face contact dominates failures:** six trials aborted at **0.10–0.11 mm** penetration with tip depth still **outside** the cavity (roughly −0.22…+0.01 mm). Probes stall on `probe_contact_*` or `probe_stall` at the face. | **MEASUREMENT** (step 5) | The 0.1 mm budget (Phase 3 contact ASSUMPTION) triggers before the plug enters the opening on most shifts. | Chamfer model (F2), slower face speed, compliance (N2 rejected for low rate), or larger search centred on true opening (oracle-only diagnostic). |
| N2 | **Trial 3 exhausted the full spiral** (856 probes, budget 856) without `entered`; tip hold depth **~−5.9 mm**, 1711 stall counts logged. Spiral radius **1.6 mm**, pitch **0.10 mm** (frozen config). | **MEASUREMENT** | ~88 min wall time for one trial is possible when every probe retracts from the face. | Cap probes after no-entry streak; adapt centre from contact pattern; do not change frozen list post-hoc. |
| N3 | **Oracle step 4** seated **2/6** offsets with the same N1 parameters and **no** perception error. Step 5 **1/8** with perception and jack translation only. | **MEASUREMENT** | Perception plus shift randomization costs roughly half the oracle success rate on these small sets (not statistically stable). | Treat 1/8 as the scored perception baseline, not a production rate; more trials TBD. |
| N4 | Step 4 failures that **did** enter often **jammed near ~2 mm** depth on seat (penetration 0.100 mm). Step 5 rarely entered, so seat jam was secondary on this set. | **MEASUREMENT** (step 4) / **INTERPRETATION** | Partial entry plus seat may still fail when search succeeds; sharp jack corners (F2). | Seat path from probe command (implemented); chamfer or compliance if entry rate improves. |
| N5 | Search uses FK of **simulated joint readback** for stall/depth decisions. Real servos have no position feedback. | **ASSUMPTION** (documented) | Sim success may overstate controllability on hardware. | Hardware phase: force or encoder feedback; label sim readback in all reports. |
| N6 | **Trim** loop targets ~0.04 mm FK error in the estimated port; many probes logged `trim False` while still continuing. | **MEASUREMENT** (logs) | Lateral IK error leaves the true tip offset from spiral centre by **~0.29 mm** (typical retract pattern in trial 3). | Stronger trim, smaller spiral pitch, or perception gate before search. |

## 5. Safety supervisor and contacts

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| S1 | Penetration abort at **0.1 mm** is hard (ADR 0005, Phase 3 budget). Plate and jack are **sharp boxes** (F2); contact at the face often reaches 0.08–0.11 mm before axial entry. | **MEASUREMENT** / **FACT** | Policy cannot "slide" along the plate without abort unless contact geometry or budget changes. | Model chamfer; separate plate vs jack contact pairs; re-measure budget in sim. |
| S2 | Cartesian step caps: **1 mm** near the face, **5 mm** far; joint step **3°**. Rejected commands are halved once per tick batch. | **DEFINITION** | Very stiff contact can burn many physics steps per probe (long runtime). | Expected for scored config; do not loosen without ADR amendment. |
| S3 | Measured tip vs command tracking abort if lag **> 8 mm**; near-face seat uses commanded steps for supervisor, not measured lag alone. | **FACT** (implemented) | Distinguishes contact hold from runaway tracking. | Keep for hardware port; tune lag threshold from drive model. |

## 6. Runtime and reproducibility

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| R1 | Full eight-trial scored run: **~88 min** wall time, **~1723 MiB** GPU. Trial 3 dominated duration (856 probes). | **MEASUREMENT** | CI or large trial grids need background jobs and incremental JSON (`complete` flag). | `--smoke` for one trial; probe budget is a cost knob for future studies. |
| R2 | Kit may exit **0** on Python exceptions; checks must grep logs for `Traceback`. | **FACT** (Phase 3 P2) | False "success" if only exit code is watched. | Grep logs; verify `insertion_trials.json` has `complete: true`. |
| R3 | Weights and Isaac logs are gitignored. Reproduce from URDF, scene USD, config JSON, and runner version. | **FACT** | Published phase folder cannot include weights or kit meshes per project policy. | `project-phases/phase-5/` publishes findings and JSON summaries only. |

## Exit criteria check (DEVELOPMENT_ROADMAP, Phase 5)

| Criterion | Status |
|-----------|--------|
| Insertion contract (ADR 0005) | Done. Near-face **N1** chosen (§9). Perception-in-the-loop rate recorded (§10). |
| Gravity feed-forward | Done (`gravity_ff.py`, measured holds ≤ 0.25 mm). |
| Coarse approach with M1 | Done (~1.24 mm residual on displaced jack). |
| Near-face method evaluated | Done (N1 vs N2 oracle). |
| Randomized trials, perception in loop, written success definition | Done: **1 / 8** (`insertion_trials.json`). |
| Failure modes (this document) | Done. |
| User approval to close Phase 5 | **Met** 2026-12-19: user said go ahead with Phase 6. |
| Publish `project-phases/phase-5/` | **Done** with this folder (no weights, dataset images, video, kit meshes). |

## Summary conclusion

**CONCLUSION (simulation, this phase):** The scripted **N1** baseline with Phase 4 **M1 + P1b** same-image aiming is **not** a reliable RJ45 insertion policy on the frozen eight-trial set (**12.5 %** success). Failures are dominated by **plate contact** and **penetration abort** before seating, not by invalid detections. The single success correlates with the **lowest jack-axis error** in the set. Oracle geometry (**2/6**) remains an upper bound without perception or jack-shift error.

**HYPOTHESIS (not tested here):** Improving socket tilt (Phase 4 S1), adding chamfer geometry (F2), gating P1b quality (L2), and hardware-appropriate contact sensing would raise the rate more than widening the spiral alone within the current 0.1 mm penetration contract.