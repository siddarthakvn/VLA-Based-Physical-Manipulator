# Pre-Registered Contract: `pivot5dof_v3` Keyhole Oracle Evaluation

**Written before any Isaac Sim run of `pivot5dof_v3`.**

## 1. Change from `pivot5dof_v2` to `pivot5dof_v3`
Trace inspection of `pivot5dof_v2` (`trial_01.json`, `trial_02.json`, `trial_08.json`, `trial_09.json`) revealed that holding `bias` constant at `s = -6 mm` leaves a **-0.17 to -0.19 mm vertical gravity drop** by `s = 0 mm` (and ~-0.58 mm by `s = 14.5 mm`), matching the URDF gravity torque derivative (`MG995` gain `2.44 deg/Nm`, `SG90` gain `10.5 deg/Nm`). That drop pushed even the zero control (`-0.119 mm`) and `translation_only` trials (`-0.116 mm`) onto `jack/ledge_left` and `jack/bottom` (latch vertical clearance is only `0.083 mm`).

`pivot5dof_v3` makes **ONE physics change** relative to `pivot5dof_v2`:
- **Pose-dependent analytical URDF gravity feed-forward** (`results_from_antigravity/urdf_gravity.py`):
  1. Measure `bias_nom` ONCE at the nominal free-space align pose (`s = -6 mm`).
  2. Fit `gains = bias_nom / tau_g(q_align_nom)` from `rj45_arm.urdf` link masses & COMs.
  3. At every command `q_next`, apply `q_cmd = q_next + predict_bias(q_next, gains, bias_nom)`.
  4. Zero contact tuning, zero integrator windup, zero oracle peeking into contact forces.
- Also keep `up` offset at `0.0 mm` (no change to `pivot5dof_v2` trajectory planner itself, isolating the gravity-FF fix cleanly — and keep `stall_lead_cap` at 6 steps so minor 1-step lip settling can clear cleanly without blind plowing).

## 2. Success, Safety, and Trial List (Unchanged)
- ADR 0005 unchanged; `safety_supervisor.py` unchanged; `0.1 mm` penetration budget unchanged.
- Same 66 trials copied from `pivot5dof_v2_oracle_config.json`:
  - `0`: `teacher_v8_zero_control`
  - `1`: `zero`
  - `2–17`: `translation_only`
  - `18–33`: `rotation_only`
  - `34–49`: `grasp_only`
  - `50–65`: `full_set1`
- ORACLE aiming only; never mixed with perception-in-the-loop scores.
- All historical scores and `v1`/`v2` outputs stay intact.
