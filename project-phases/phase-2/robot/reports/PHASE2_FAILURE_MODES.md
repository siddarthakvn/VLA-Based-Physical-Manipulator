# Phase 2 failure modes: URDF, gripper and IK

**Date:** 2026-12-16  
**Scope:** `ros2_ws/src/rj45_arm_description`, `scripts/check_fk.py`, `scripts/gripper_linkage.py`, `scripts/ik_solver.py`.  
**Purpose:** Phase 2 exit criterion. This lists where the model can be wrong, how much it matters, and when each item gets fixed. Everything here is about the **model**. Nothing has been measured on hardware.

Labels follow the project convention. "Effect" is what goes wrong downstream if the item is ignored.

## 1. Geometry and frames

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| G1 | `joint_2` … `joint_5` axes are **ACCEPTED** from STL servo geometry, not **VERIFIED** like `joint_1`. Residuals are up to 0.35 mm (ADR 0002). | **ACCEPTED** | Small `tool0` position error, growing with reach. | Calibrate on the physical arm (hardware phase). |
| G2 | The claw-disc gap is assumed to be 1.0 mm (A6). | **ASSUMPTION** | `tool0` shifts along `joint_5` by the same error, and the `joint_5` range shifts. | Measure on the assembled claw. |
| G3 | The physical arm is assembled to match the servo-90° home (user decision). A servo horn can only be fitted in discrete spline steps, so the real home can be off by a few degrees. | **ASSUMPTION** (A4) | Every joint angle is offset. | Per-joint calibration offsets in the hardware phase. The URDF does not change (ADR 0003). |
| G4 | Each servo is assumed to travel ±90° about home (A7). | **ASSUMPTION** | URDF limits wider than a real servo can reach; plans that are unreachable. | Measure each servo's end stops at calibration and narrow the limits. |
| G5 | The kit meshes are local and gitignored. A fresh clone has no meshes until `build_description.py` is run with the kit STL files. | **FACT** | RViz shows no geometry, and the `check_fk.py` gripper checks are skipped. | Documented in the package README. |

## 2. Limits and collisions

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| L1 | Position limits are **single-joint** collision-free ranges about home. Combinations of joints can make the arm hit itself or the table: 30 of 500 random in-limit poses put `tool0` below the table. | **COMPUTED** | IK and sliders allow colliding poses. | Collision checking in motion planning (later phase). |
| L2 | The table (z = −57.25 mm) is not in the URDF. | **FACT** | Nothing stops a plan through the table. | Add the table to the planning scene later. |
| L3 | Limits are taken at the first mesh contact, with no clearance margin. | **COMPUTED** | Real parts, which carry print tolerance, may rub before the limit. | Add a margin when planning; confirm on hardware. |
| L4 | Collision meshes are the full-resolution visual meshes. | **FACT** | Slow collision checks in planning or simulation. | Simplified collision meshes when planning starts. |

## 3. Mass and dynamics

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| D1 | Per-link masses are an **ESTIMATE** (total 0.806 kg). The weighed whole robot is about 1 kg or less. | **ESTIMATE** | Wrong gravity load and torque margins in simulation. | Weigh one MG995, one SG90 and the arm above the base (optional, PROJECT_STATUS). |
| D2 | Inertia assumes uniform density over each printed part. Real servos are dense blocks at the joints. | **ASSUMPTION** | Centre of mass and inertia off; matters for dynamics, not for FK or IK. | Model servos as point masses before dynamic simulation. |
| D3 | Velocity and effort are nominal datasheet values at 4.8 V. | **ASSUMPTION** | Real servos are slower under load and stall earlier, especially the SG90 at 0.177 N·m. | Measure under load in the hardware phase; derate in planning. |

## 4. Gripper

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| P1 | The URDF cannot close the two four-bar loops. Followers are linear mimics, exact at closed and at the widest gap. In between, the fingertip gap is off by up to 8.2 mm, or up to 3.8 mm while the gap is 20 mm or less. | **COMPUTED** | The RViz picture and any gap read from the URDF are wrong mid-stroke. | Use the exact table in `gripper_linkage.json` for gap ↔ servo angle. Model the closed loop in Isaac (Phase 3). |
| P2 | The two gears are assumed to be equal (1:1). | **ASSUMPTION** | If not 1:1, the jaws open asymmetrically and the range changes. | Count teeth on the printed gears. |
| P3 | "Closed" is jaws touching, a 9.09 mm tip-centre gap, not a modelled grasp. Contact forces and plug fit are not modelled. | **FACT** | No grasp-success prediction for an RJ45 plug. | Grasp modelling in simulation; custom RJ45 gripper still **TBD**. |
| P4 | `tool0` is fixed on the claw base and does not follow the fingers. | **DEFINITION** (ADR 0003) | The plug's real position in the jaws can differ from `tool0` by a few millimetres. | Measure the plug position in the grasp; add a plug frame later. |
| P5 | Gripper servo direction (which way opens) is not known for the physical servo. | **UNKNOWN** | Inverted open/close on hardware. | Calibration in the hardware phase. |

## 5. Inverse kinematics

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| K1 | 5 joints: IK matches position and approach direction, but **not roll** about the approach. An RJ45 plug's clip must face a specific way. | **FACT** (kinematic count) | The arm may reach the port but with the clip rotated the wrong way. | Check the roll at each target in the task's workspace; choose port orientation and placement to suit. Open question for planning. |
| K2 | Singular strip: with the claw horizontal, targets about 140 mm in front of the base put the wrist over the base axis. The arm is offset about 5 mm sideways, so targets at y = 0 there are unreachable. | **COMPUTED** + **INTERPRETATION** (tested in plane y = −5.07 mm) | IK fails, or the joints swing far, near that line. | Place the port away from that line; planner keeps clear of it. |
| K3 | Random restarts: 1 of 500 reachable test targets was not solved. | **MEASUREMENT** (of the solver) | Rare false "unreachable". | More restarts or analytic seeds if it matters. |
| K4 | Different solutions for the same target: 66 of 499 came back in a different configuration from the one used to generate the target. | **MEASUREMENT** | Jumps between elbow and wrist configurations along a path. | Seed with the current pose and pick the nearest solution (planning phase). |
| K5 | The IK ignores collisions, the table and gripper opening (L1, L2). | **FACT** | Valid IK answers can be physically impossible. | Motion planning with a collision model (later phase). |
| K6 | The workspace map covers one plane (y = 0) at 20 mm resolution, with one approach direction. | **FACT** | Reachability elsewhere is inferred, not computed. | Map the real port placement when the fixture is designed. |

## 6. Environment

| # | Failure mode | Label | Effect | Mitigation / when |
|---|--------------|-------|--------|-------------------|
| E1 | System SciPy and Matplotlib are built for NumPy 1.x, while NumPy 2.2.6 is installed. They fail to import. | **FACT** | Scripts using them crash. | Project scripts use only numpy and Pillow. Fixing the environment needs user approval. |

## Not failure modes, but limits of this phase

- No hardware has been measured against the model. Every number here is computed from the kit STL files plus user decisions.
- No motor, servo or PWM path exists (phase gate). The LLM/VLA never commands joints directly.
