# Pre-Registered Contract: `pivot5dof_v5` Keyhole + URDF Gravity FF + Ramp-and-Settle (Oracle)

**Written before any Isaac Sim run of `pivot5dof_v5`.**

## 1. Change from `pivot5dof_v4` to `pivot5dof_v5`
Free-space measurement in Isaac Sim 5.1.0 showed:
- `ramp(0.20 s)` alone left `+0.0965 to +0.0987 mm` vertical velocity lag (and `-0.067 mm` axial lag).
- `ramp(0.15 s) + hold(0.15 s)` collapsed the tracking error to **`+0.0008 mm` at `s = -5.5`, `-0.0015 mm` at `s = -3.0`, and `-0.0041 mm` at `s = -0.5 mm`** (`0.010 mm` axial lag).

`pivot5dof_v5` makes **ONE physics change** relative to `pivot5dof_v4`:
- Replace `ramp(0.20 s)` with **`ramp(0.15 s) + hold(0.15 s)`** for `pivot5dof_v5` steps (keeping `teacher_v8_zero_control` on its original unmodified `hold(0.10 s)` so it reproduces `1 / 1`).
- Everything else stays identical: `pivot5dof_v2` keyhole plan, `urdf_gravity.py` pose-dependent gravity FF, unmodified `safety_supervisor.py`, unchanged ADR 0005, unchanged `0.1 mm` penetration budget, same 66 trials.

## 2. Success, Safety, and Separation Rules (Unchanged)
- ADR 0005 unchanged; `safety_supervisor.py` unchanged; `0.1 mm` penetration budget unchanged.
- Oracle aiming only; never reported as perception-in-the-loop.
- All historical scores and `v1`–`v4` results remain intact.
