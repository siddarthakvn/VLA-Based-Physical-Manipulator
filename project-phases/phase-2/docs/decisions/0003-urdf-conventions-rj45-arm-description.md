# ADR 0003: URDF conventions for `rj45_arm_description`

**Status:** Accepted (2026-12-16, user choices in Phase 2 setup)  
**Context:** Phase 2 encodes `robot/ROBOT_SPEC.md` as URDF/Xacro. The spec leaves several conventions for Phase 2: frames, `tool0` orientation, meshes, the gripper, and velocity/effort.

## Decisions

### 1. Package

The package is `ros2_ws/src/rj45_arm_description` (ament_cmake, ROS 2 Humble).

### 2. Generated from Phase 1 data

`scripts/build_description.py` writes `urdf/rj45_arm_params.xacro` and the link meshes from the Phase 1 data files. Nobody types numbers by hand. The main Xacro only references those properties.

### 3. Zero and frames

- URDF zero is the user-confirmed servo-90° home.
- Each link frame sits on its parent joint's axis point, with the `base_link` orientation at home.
- Joint origins are therefore pure translations (`rpy = 0`).
- Axes are the home axis directions in `base_link`, unrounded. `joint_2`, `joint_3` and `joint_5` are ≈ −Y, so positive tips the arm forward and down, as in the spec.

### 4. `tool0`

- **Position:** the fingertip midpoint at the STL opening, 130.606 mm forward of `joint_5`.
- **Orientation:**
  - z = approach, out of the fingers along the forearm;
  - x = up at home (base +Z projected perpendicular to z);
  - y = z × x.

### 5. Meshes

- Visual and collision geometry are per-link STL files, generated in the link frame in metres from the kit STL files.
- They stay on this machine (gitignored) and are never published, because they derive from the kit creator's design.
- A fresh clone must run the generator before building.

### 6. Gripper

Amended 2026-12-16: the first version kept the gripper rigid. It now opens and closes.

- **Links:** `link_5` keeps only `Base de la garra`. The moving parts are separate links: `gripper_gear_1`/`_2` (`Engranaje1`/`2`), `gripper_bar_1`/`_2` (`Barra1`/`2`), `gripper_finger_1`/`_2` (`Pinza1`/`2`).
- **Actuated joint:** `gripper_joint` (`link_5` → `gripper_gear_2`). It is the angle of the servo-driven gear `Engranaje2` about the pin axis.
  - Zero means the jaws touch: the gear is at −2.25° from the STL pose, where the tip-centre gap is 9.09 mm.
  - Upper limit 64.5° (1.1257 rad), the widest gap: 74.35 mm.
  - Beyond the widest gap the jaws close again, so that range is excluded; `Barra1` would hit the claw base at +89.25° from the STL pose.
- **Mimic followers** of `gripper_joint`, all with offset 0:
  - `gripper_gear_1_joint`: multiplier −1. Exact for a 1:1 gear mesh (**ASSUMPTION**: equal gears).
  - `gripper_bar_{1,2}_joint`: multiplier ∓1.2158.
  - `gripper_finger_{1,2}_joint` (finger hangs from its bar at the bar–finger pin): multiplier ±1.1116. Corrected 2026-12-17: an earlier version of this ADR gave ±0.8958, the value for fingers hung from the gears.
- **Approximation.** URDF is a tree and cannot close the two four-bar loops. The linear multipliers are chords: exact at closed and at the widest gap.
  - Between those, angle errors are up to 1.89° (bar) and 2.67° (finger).
  - Fingertip gap error is up to 8.2 mm over the stroke, and up to 3.8 mm while the gap is 20 mm or less.
  - The gear-side finger pin drifts by the same order.
  - The exact gap versus servo angle relation is the table in `robot/reports/data/gripper_linkage.json`, not the URDF.
- Velocity and effort: SG90 values (section 7). Gripper part masses come from mesh volume at 1.24 g/cm³ (PLA, **ASSUMPTION**), 34.0 g in total. They are taken out of the `link_5` estimate, so the total stays 0.806 kg.
- `tool0` stays fixed on `link_5`. It does not follow the fingers.
- `joint_6` is not encoded (ADR 0002).

### 7. Velocity and effort

These are nominal datasheet values at 4.8 V, labelled **ASSUMPTION** and not measured:

| Servo | Speed | Stall torque | URDF velocity | URDF effort |
|-------|-------|--------------|---------------|-------------|
| MG995 | 0.20 s/60° | 8.5 kgf·cm | 5.236 rad/s | 0.834 N·m |
| SG90 | 0.10 s/60° | 1.8 kgf·cm | 10.472 rad/s | 0.177 N·m |

### 8. Inertia

- Mass per link is the spec ESTIMATE.
- The centre of mass and inertia come from each closed link mesh at uniform density (**ASSUMPTION**: servo mass is spread over the printed part, not concentrated at the servo).

## Consequences

- **Testing.** `scripts/check_fk.py` checks the expanded URDF against the spec and an independent model; it must pass before IK work.
- **Hardware calibration.** Servo direction and per-joint calibration offsets map servo commands to these joint angles in the hardware phase. The URDF does not change for them.
- **Collision geometry.** Uses the full-resolution meshes. Simplified collision meshes may be needed for planning in later phases.
