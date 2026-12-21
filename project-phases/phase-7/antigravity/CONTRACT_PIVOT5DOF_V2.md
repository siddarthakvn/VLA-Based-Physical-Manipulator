# Pre-Registered Contract: `pivot5dof_v2` Keyhole Oracle Evaluation

**Written before any Isaac Sim run of `pivot5dof_v2`.**

## 1. Purpose
Tests the `pivot5dof_v2` smooth constant-keyhole-axis 5-DOF controller (`results_from_antigravity/pivot5dof_v2.py`) in Isaac Sim 5.1.0 as a **new labelled oracle experiment** on the frozen Phase 7 set-1 values (`recorded/configs/phase7_set1_config.json`, SHA-256 `9078996027920f0cfe8b8c867abe0a7c9f1a7d3aa4fd898ba5b76610d0c9c2e1`).

This experiment keeps all historical records and `pivot5dof_v1` results intact. It does NOT overwrite `pivot5dof_oracle_results.json`.

## 2. Changes from `pivot5dof_v1` to `pivot5dof_v2`
Diagnosed directly from `pivot5dof_v1` traces (`trial_01.json`, `trial_05.json`, `trial_10.json`):
1. **Removed the `trim_up`/`trim_lat` integrator** that wound up negatively on free-space approach lag and dragged `zero` down to `-0.228 mm`.
2. **Replaced discontinuous per-step re-optimization and fast-path snapping with ONE smooth keyhole-aligned trajectory** (`s = -6.0 .. 14.5 mm`, `0.5 mm` steps) moving strictly along the optimal seated plug axis (`rspan <= 0.023°` on `translation_only`, vs `1.1°` chatter in v1).
3. **Per-trial free-space gravity feed-forward (`measure_bias(q_align)`)** per ADR 0005 §7 (no contact, max 2-4 ticks until `<= 0.25 mm`).
4. **Anti-jam lead cap**: stop advancing if `(s_cmd - s_true) > 1.0 mm` for 4 consecutive steps.

## 3. Success & Safety (Unchanged)
- ADR 0005 unchanged: `depth >= 14.0 mm`, `|up| <= 0.5 mm`, `|lat| <= 0.5 mm`, held `1.0 s`, supervisor never aborted, `penetration <= 0.1 mm`.
- Unmodified `workspace/simulation/isaac/safety_supervisor.py` (SHA-256 `b5317163772c2be5ffac8979b519077a12eaa83029de90a3cd6d761db154fbca`).
- Oracle aiming (`true port + true plug tip`). Never reported as perception-in-the-loop.
- No failed trial may be dropped.

## 4. Trial List (`pivot5dof_v2_oracle_config.json`)
Same 66 trials:
- `0`: `teacher_v8_zero_control` (unmodified Teacher v8 reproduction)
- `1`: `zero` (`pivot5dof_v2` zero control)
- `2–17`: `translation_only` (set-1 sources `0..15`)
- `18–33`: `rotation_only` (set-1 sources `0..15`)
- `34–49`: `grasp_only` (set-1 sources `0..15`)
- `50–65`: `full_set1` (set-1 sources `0..15`)
