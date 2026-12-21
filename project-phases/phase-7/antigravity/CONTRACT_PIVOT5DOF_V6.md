# Pre-Registered Contract: `pivot5dof_v6` Midpoint-Pivoted Keyhole (Oracle)

**Written before any Isaac Sim run of `pivot5dof_v6`.**

## 1. Change from `pivot5dof_v5` to `pivot5dof_v6`
`pivot5dof_v5` measured a razor-sharp sharp-box entry threshold across all 65 trials:
- `12 / 12` trials with `|start_roll| <= 1.092°` seated (`zero` `1/1`, `translation_only` `10/16`, `grasp_only` `2/16`, zero penetration aborts).
- `0 / 53` trials with `|start_roll| >= 1.194°` cleared the sharp face (`stall_lead_cap`).

`pivot5dof_v6` makes **ONE change** relative to `pivot5dof_v5`:
- Replace `plan_keyhole_v2` (parameterized at `s_seat = 14.5 mm`) with `plan_keyhole_midpoint` (`results_from_antigravity/pivot5dof_v6.py`), parameterized at the cavity midpoint **`s_mid = 7.25 mm`**. A 1-D yaw sweep exploits the exact 5-DOF Pfaffian coupling `Δroll ≈ -2.40·Δyaw` to bring `|roll| <= 1.01°` (`face_clr >= 0`) while keeping both the face (`s=0`) and seat (`s=14.5`) inside the cavity walls (`max_ov <= 0.1 mm`).
- Everything else stays identical: `urdf_gravity.py` pose-dependent gravity FF, `ramp(0.15 s) + hold(0.15 s)`, unmodified `safety_supervisor.py`, unchanged ADR 0005, unchanged `0.1 mm` penetration budget, same 66 trials (`teacher_v8_zero_control` on unmodified `hold(0.10 s)`).

## 2. Success, Safety, and Separation Rules (Unchanged)
- ADR 0005 unchanged; `safety_supervisor.py` unchanged; `0.1 mm` penetration budget unchanged.
- Oracle aiming only; never mixed with perception-in-the-loop scores.
- All historical records and `v1`–`v5` outputs stay intact.
