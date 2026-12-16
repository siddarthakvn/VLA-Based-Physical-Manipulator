# Phase 1 — Digital robot specification (complete 2026-12-16)

Goal: a build-first digital specification of a 5-DOF 3D-printed arm (MG995 / SG90 servos) that later URDF/Xacro must follow, for voice-guided RJ45 insertion on an unpowered fixture ([ADR 0001](docs/decisions/0001-ethernet-insertion-mission-and-phase-map.md)).

**Source of truth:** [`robot/ROBOT_SPEC.md`](robot/ROBOT_SPEC.md). Every number carries a claim label (MEASUREMENT, ACCEPTED, COMPUTED, ESTIMATE, DEFINITION, ASSUMPTION, TBD).

## Findings

| Item | Result | Label |
|------|--------|-------|
| Arm chain | 5 revolute joints (`joint_1` … `joint_5`), gripper is `link_5`, `tool0` fixed on `link_5`; `joint_6` reserved, not encoded | [ADR 0002](docs/decisions/0002-joint-acceptance-servo-geometry-and-5dof-chain.md) |
| `joint_1` (base) | Axis from two coaxial STL circles, < 0.00001 mm error | MEASUREMENT |
| `joint_2` … `joint_5` | Accepted from servo geometry (horn seat + hole pattern + published shaft position), residuals ≤ 0.35 mm | ACCEPTED |
| Link lengths | Shoulder → elbow 120.000 mm; elbow → wrist-pitch pivot 120.600 mm | ACCEPTED |
| `tool0` | 130.6 mm forward of the `joint_5` pivot (claw straight, 1 mm disc gap assumed) | COMPUTED |
| Home pose | Every servo at 90° = joint 0: base facing forward, upper arm vertical, forearm at 90°, claw level, claw straight | DEFINITION (user-confirmed) |
| Position limits about home | `joint_1` ±90°, `joint_2` −90°/+71.2°, `joint_3` −90°/+45.2°, `joint_4` ±90°, `joint_5` ±90° (servo ±90° ∩ self-collision) | COMPUTED |
| Mass | Whole robot about 1 kg or less (scale); per-link estimate from mesh volumes + servo masses | MEASUREMENT (approx.) / ESTIMATE |
| Onshape cross-check | 20 of 21 parts match the STL files exactly (bounding box 0.000 mm, volume 0.1 mm³); read-only | OBSERVED |

Deferred to Phase 2: `tool0` orientation, velocity/effort limits, inertia, gripper mimic joints.

![Home pose and joint_2 range](robot/reports/figures/home_joint_2.png)

## Contents

| Path | What |
|------|------|
| `robot/ROBOT_SPEC.md` | Specification (names, frames, axes, home, limits, `tool0`, mass, evidence ledger) |
| `robot/reports/` | Joint analysis, component inventory, proposed Onshape mates, figures, raw JSON results |
| `docs/decisions/` | ADR 0001 (mission and phase map), ADR 0002 (joint acceptance rule, 5-joint chain) |
| `scripts/` | Read-only numpy analysis scripts that produced the results ([scripts/README.md](scripts/README.md)) |

The print meshes (STL) are the kit creator's design and are **not** published here. The scripts need them as input to reproduce the results.

No URDF, ROS packages, simulation, or servo code exist in this phase by design.
