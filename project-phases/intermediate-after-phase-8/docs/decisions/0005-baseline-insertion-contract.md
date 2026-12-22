# ADR 0005: Baseline insertion contract (scripted, Isaac Sim)

**Status:** Accepted (2026-12-18).
- User choices: stay in Isaac Sim for Phase 5 (no MoveIt / ros2_control install); evaluate both near-face strategies (contact-guided search and soft compliance), then choose.
- Longer-term intent: the same arm should later place USB cables as well as Ethernet. That does **not** expand Phase 5. Phase 5 remains a single unpowered RJ45 insertion baseline.

**Context:**
- Phase 3: gravity sag 5.73 mm at pre-insert; drive lag 0.21 mm high when streaming a path; jack clearance about ±0.11 mm per side; seated depth 15 mm (**ASSUMPTION** in the fixture design).
- Phase 4: same-image plug tip in the jack frame near contact is about 1.07 / 0.75 mm (95th percentile, up / lateral). Socket tilt about 7°. Blind open-loop insertion from a single image is about 10× coarser than the clearance (`PHASE4_FAILURE_MODES.md` R1).
- Architecture: perception and language never command motors. Motion passes a deterministic safety supervisor (`SYSTEM_ARCHITECTURE.md`).

## Decisions

### 1. Stack for Phase 5: Isaac only

- All Phase 5 motion runs in Isaac Sim 5.1.0 (`~/isaacsim-511-env`) against the Phase 3/4 scene.
- Joint targets come from the existing numerical IK (`scripts/ik_solver.py`: position + approach direction) and URDF FK. No MoveIt, no `ros2_control`, no new installs without a separate compatibility report and approval.
- MoveIt remains a later option when cluttered multi-goal planning or a shared ROS plan → hardware path is needed (e.g. multi-cable scenes). It is not required for this baseline.

### 2. Perception feeds the planner; it does not move the arm

Inputs the insertion controller may use (from ADR 0004 / `perception/`):

| Signal | Use |
|--------|-----|
| M1 `T_cam_port` (valid) | Jack pose; through FK + calibrated hand-eye → `base_link` for approach targets |
| P1b `T_cam_plug_tip` (valid) | Held plug; **prefer same-image** `inv(T_cam_port) @ T_cam_plug_tip` for the tip-in-port offset (cancels mount / hand-eye residual) |
| Quality / `valid` | Abort or freeze the last good estimate if detection fails (Phase 4 S5) |

True Isaac prim poses may be used only to **score** trials, never as the online estimate in a claimed "perception-in-the-loop" run. A separate oracle baseline (true poses) is allowed for diagnosis and is labelled as such.

### 3. Stages (scripted state machine)

| Stage | Goal | Bound (DEFINITION, mm unless noted) |
|-------|------|-------------------------------------|
| **Home → approach** | Tip on the jack axis, facing the port, outside the plate | Pre-insert stand-off 25 mm (`pre_insert_mm` in the fixture design) |
| **Align** | Tip on axis near the face; re-measure with M1+P1b | Re-measure when tip depth is in about −12…−6 mm (near-contact band from Phase 4) |
| **Near-face** | Close the residual that perception cannot resolve | Two candidates, evaluated then chosen (section 4) |
| **Insert** | Drive along port z to seated depth | Seat depth 15 mm (**ASSUMPTION**); speed and step limits set by the safety supervisor |
| **Verify** | Check success definition (section 5); hold briefly under gravity | Pass / fail recorded; no retry policy locked yet |

Roll about the approach axis is whatever the 5-joint arm gives (Phase 2 K1). The fixture placement keeps latch-down near that path (Phase 3 F5).

### 4. Near-face strategies (evaluate both, then choose)

Neither is selected until scored on the same randomized trial set.

| ID | Method | Idea |
|----|--------|------|
| N1 | Contact-guided search | From the align pose, small lateral / up offsets (spiral or grid) within a declared search radius; advance a little along z; abort that probe on "bad" contact (high force / wrong contact pair); accept when tip advances into the cavity without jamming on the plate |
| N2 | Soft compliance | Softer contact / limited drive effort near the face so plate and jack chamfer (if present) can nudge the plug; still under joint/Cartesian bounds and an abort on excessive penetration or wrong contact |

Shared rules for both:
- Search or compliance radius and force / penetration abort thresholds are **ASSUMPTION** until measured in sim; they are written into the trial config before the test set runs.
- The jack model today is sharp boxes (Phase 3 F2): no real chamfer. N2's benefit may be weak until a chamfer is added as an explicit model change (labelled ASSUMPTION / DEFINITION).
- Choice is recorded in this ADR after the test numbers, same style as ADR 0004.

### 5. Success definition (written before trials)

A trial **succeeds** only if **all** of the following hold at the end of Verify (MEASUREMENT against Isaac ground truth when scoring):

1. **Seated depth:** plug tip depth in the port frame `z ≥ 14.0 mm` (1 mm short of the 15 mm design depth; ASSUMPTION buffer for contact settling).
2. **Centring:** `|up| ≤ 0.5 mm` and `|lateral| ≤ 0.5 mm` in the port frame (looser than the ±0.11 mm clearance; captures "in the cavity and held," not "perfect FCC fit"). The clearance number remains the physical limit; this is the **baseline acceptance band**.
3. **Held:** after a short gravity hold (DEFINITION: 1.0 s), the tip has not backed out by more than 1.0 mm and still meets (1)–(2).
4. **Safe:** the safety supervisor never aborted; no penetration beyond the contact-check budget used in Phase 3 (≤ 0.1 mm ASSUMPTION until re-measured).

A trial **fails** if any of (1)–(4) fail, or if Align / Near-face exceeds a step or time budget (written in the trial config). Rates are reported as median / success fraction with MEASUREMENT (simulation) labels. Targets for the baseline rate are **TBD** until a first oracle run sets a ceiling.

### 6. Safety supervisor (deterministic)

Every motion command (joint target or Cartesian step) must pass:

| Check | Bound (initial DEFINITION; tighten from measurements) |
|-------|--------------------------------------------------------|
| Joint position | Inside URDF limits with a margin (ASSUMPTION: 1°) |
| Per-step joint change | Cap (ASSUMPTION: 3° per physics tick batch, matching Phase 2 IK feasible_rule spirit) |
| Cartesian tip step | Cap near the face (ASSUMPTION: 1 mm) and far (ASSUMPTION: 5 mm) |
| Workspace | Tip z above the table; tip not behind the plate when outside the jack |
| Perception | If `valid` is false in Align, freeze last good estimate or abort (config flag) |
| Contact | Abort on unexpected contact pairs (e.g. link mesh vs plate) or penetration above budget |

The supervisor returns allow / reject / abort. Rejected commands are not applied. It never softens into a learned policy.

### 7. Gravity and drive feed-forward

Before any scored insertion under gravity, the controller must compensate the Phase 3 sag (V2) so the tip at a commanded pre-insert pose is not ~5.7 mm low. **Chosen method (2026-12-18, step 2):** iterative joint bias — command `q_cmd ← q_cmd + (q_des − q_meas)` until the free-hold tip error is ≤ 0.25 mm (`simulation/isaac/gravity_ff.py`). Measured: holds at s = −25…−6 mm reach ≤ 0.014 mm in 2 iterations; a 5 mm/s stream with interpolated bias ends 0.24 mm off (`robot/reports/data/gravity_ff_check.json`). Path streaming must not rely on a single jump to seated angles (Phase 3 V3 jam). Residual stream error (~0.2 mm up) stays inside the later safety/align budget; perception remains the larger error near contact.

### 8. Out of scope in Phase 5

- USB or any second connector type (future multi-cable mission; needs its own fixture dimensions, perception targets and success definition)
- Voice / LLM tasking
- RL / learned insertion (Phase 6)
- MoveIt / ros2_control / real servos
- Powered network equipment
- Changing ADR 0004 targets retrospectively

## Alternatives considered

- **Install MoveIt for Phase 5.** Rejected for now. The task is a short axial insertion with known fixture geometry; existing IK + Isaac contacts are enough. MoveIt is deferred until cluttered or multi-goal planning needs it (e.g. later USB + Ethernet scenes).
- **Open-loop insert from one perception shot.** Rejected. ~1 mm vs ~0.11 mm clearance (Phase 4 R1).
- **Pick one near-face method before measuring.** Rejected. User chose evaluate-both (N1 and N2), then choose.
- **Expand Phase 5 to USB now.** Rejected. USB needs its own geometry and perception contract; Ethernet baseline first keeps the exit criterion testable.

## Consequences

- Implementation lives under `simulation/isaac/` (controller / trial runner) and may call `perception/` for estimates. No new ROS packages required for the baseline.
- The sharp jack model may bias N2; adding a chamfer is an allowed model change if labelled and re-checked for contacts.
- USB / multi-cable work waits for a later phase and a new ADR; the Phase 5 supervisor and stage machine should stay connector-agnostic where cheap (frames, bounds, abort logic) so they can be reused.
- After N1/N2 are scored, amend this ADR with the chosen near-face method and the measured success rates.

### 9. Near-face choice (2026-12-18, step 4)

**MEASUREMENT** (simulation, oracle jack pose, written offsets, `robot/reports/data/near_face_check.json`):

| Method | Successes | Notes |
|--------|-----------|-------|
| N1 contact-guided search | 2 / 6 | Seated the aligned case and the −0.8 mm up case. The other four entered, then the seat jammed near 2 mm depth and the supervisor aborted at penetration 0.100 mm. |
| N2 soft compliance | 1 / 6 | Stiffness and effort both scaled to 0.5. The +0.8 mm up case seated. The aligned case stalled near 2 mm; the other four stopped at the face. |

**Choice rule, fixed before the scored run:** higher success count; a tie selects N1. **Chosen method: N1.**

N2 was not run at the first written scale of 0.25. **MEASUREMENT:** effort scale 0.25 or 0.35 cannot hold the align pose; the arm falls. Effort scale 0.5 held within 0.25 mm after its own gravity bias (`near_face_gain_hold.json`). The jack remains sharp boxes (Phase 3 F2).

This set is not the Phase 5 randomized trial set. Perception was not in the loop. Probe decisions used FK of simulated joint readback. Neither rate is a baseline insertion claim. Step 5 uses N1 with perception and the ADR 0005 success definition.

### 10. Perception-in-the-loop baseline (2026-12-19, step 5)

**MEASUREMENT** (simulation, frozen jack translations in `insertion_trial_config.json`, M1+P1b same-image aiming, N1 near-face, `robot/reports/data/insertion_trials.json`):

| Outcome | Count | Notes |
|---------|-------|-------|
| ADR 0005 success | **1 / 8** | Trial 7 only: tip −0.021 / 0.089 / 14.963 mm, 7 probes, axis error ~0.33° at align look. |
| Penetration abort at face | 6 | Trials 0–2, 4–6: supervisor at 0.10–0.11 mm with tip depth still outside the jack. |
| Search budget exhausted | 1 | Trial 3: 856 probes, never entered, tip held ~−5.9 mm depth. |

All trials had valid M1 and P1b on the pre-insert look. True poses scored success only; online aiming used estimated port and same-image tip offset when both detectors were valid.

**CONCLUSION (simulation, this set only):** The scripted N1 baseline with Phase 4 perception is **not** a reliable insertion policy (12.5 % success on eight frozen shifts). Failures are dominated by face contact and penetration abort before seating, not by invalid detections. This does not change the contract in sections 5–6; it records the first scored perception-in-the-loop rate.
