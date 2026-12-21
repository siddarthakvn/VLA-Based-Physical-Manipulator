# Pre-Registered Contract: `pivot5dof_v4` Keyhole + URDF Gravity FF + 120 Hz Ramp (Oracle)

**Written before any Isaac Sim run of `pivot5dof_v4`.**

## 1. Change from `pivot5dof_v3` to `pivot5dof_v4`
Trace inspection of `pivot5dof_v3` (`trial_01.json`, `trial_02.json`) revealed a textbook **half-period step-jump resonance**:
- Issuing instantaneous step jumps of `q_cmd` and holding for `0.1 s` excited an alternating `±0.05..0.09 mm` vertical oscillation (steps 32–41 of `trial_01.json`: `+0.062, -0.005, +0.054, -0.005, +0.052, -0.026, +0.055, -0.027, +0.054, -0.027 mm`).
- On `translation_only`, that `+0.085 mm` ringing peak pushed the plug onto `jack/top` at `s = 0.0 mm`, even though `pivot5dof_v3` had `0.000 mm` penetration aborts across all 66 trials and `free_space_m15_err_mm = 0.0083 mm`.

`pivot5dof_v4` makes **ONE physics change** relative to `pivot5dof_v3`:
- **Smooth 120 Hz linear joint ramp** across `step_hold_s = 0.20 s` (24 physics ticks per `0.5 mm` axial step, speed `2.5 mm/s`), eliminating the instantaneous step-jump excitation.
- Everything else stays identical: `pivot5dof_v2` keyhole plan, `urdf_gravity.py` pose-dependent gravity FF, unmodified `safety_supervisor.py`, unchanged ADR 0005, unchanged `0.1 mm` penetration budget, same 66 trials.

## 2. Success, Safety, and Separation Rules (Unchanged)
- ADR 0005 unchanged; `safety_supervisor.py` unchanged; `0.1 mm` penetration budget unchanged.
- Oracle aiming only; never reported as perception-in-the-loop.
- All historical scores and `v1`/`v2`/`v3` results remain intact.
