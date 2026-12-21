# Pre-Registered Contract: `pivot5dof_v7` Unified Midpoint Keyhole + Roll Minimization (Oracle)

**Written before any Isaac Sim run of `pivot5dof_v7`.**

## 1. Change from `pivot5dof_v6` to `pivot5dof_v7`
Comparing `pivot5dof_v5` (`translation_only: 10/16`, `grasp_only: 2/16`) and `pivot5dof_v6` (`translation_only: 6/16`, `grasp_only: 2/16`) revealed that:
- Combined across `v5` and `v6`, **`12/16`** of `translation_only` and **`4/16`** of `grasp_only` seated cleanly (`pen <= 0.099 mm`).
- `v6` missed `src 0, 3, 4, 7, 12` and `grasp src 4, 14` because its objective penalized `|yaw|` (`0.015`) more strongly than `|roll|` (`0.010`), leaving `0.48–1.02°` of unnecessary roll that caught the sharp latch front face at `s = 2.0 mm`.

`pivot5dof_v7` (`results_from_antigravity/pivot5dof_v7.py`) makes one clean unified change:
- **Latch-centered vertical midpoint `up = +0.015 mm`** (midpoint of `[-0.0827 mm` latch-bottom, `+0.1163 mm` body-top clearance).
- **Minimize `|roll|` directly (`0.06 * |roll| + 0.004 * |yaw|`)** while guarding `worst_ov <= 0.092 mm` and `face_clr >= +0.025 mm`.
- Everything else stays identical: `urdf_gravity.py` pose-dependent gravity FF, `ramp(0.15 s) + hold(0.15 s)`, unmodified `safety_supervisor.py`, unchanged ADR 0005, unchanged `0.1 mm` penetration budget, same 66 trials (`teacher_v8_zero_control` on unmodified `hold(0.10 s)`).

## 2. Rules (Unchanged)
- ADR 0005 unchanged; `safety_supervisor.py` unchanged; `0.1 mm` penetration budget unchanged.
- Oracle aiming only; never mixed with perception-in-the-loop scores.
- All historical records and `v1`–`v6` outputs stay intact.
