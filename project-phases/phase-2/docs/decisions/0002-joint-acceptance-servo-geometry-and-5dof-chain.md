# ADR 0002 — Servo-geometry acceptance for joints 2–5, 5-joint arm chain, reserved `joint_6`

**Status:** accepted  
**Date:** 2026-12-16  
**Amends:** [ADR 0001](0001-ethernet-insertion-mission-and-phase-map.md), decision 4 (gripper on the wrist) and decision 6 (acceptance rule for the remaining axes)  
**Claim labels:** Decisions are project **FACT**s. Servo models are **USER-STATED**. Geometry is **OBSERVED** from STL and then **ACCEPTED** under the rule below. Nothing here is **VERIFIED** to the `joint_1` tolerance except `joint_1`.

## Context

`joint_1` passed the two-circle rule: closed circles on two parts are coaxial within 0.000001 mm. Shoulder, elbow, wrist roll, and wrist pitch cannot pass that rule from STL alone, because the servo bodies are not modelled. The parent or child part therefore has no circle to share.

P1-T3 (`scripts/stl_joint_candidates.py`) located each of those axes in two ways. One is the horn seat on the driven part. The other is the servo mounting-hole pattern on the part that holds the servo. The two methods agree within 0.35 mm.

On 2026-12-16 the user stated the servo models used in the build: MG995 for base, shoulder, and elbow, and SG90 for wrist roll, wrist pitch, and gripper.

The kit creator's assembly video names six servos (FABRI creator, "Robotic Arm with Arduino - Save/Play/Export/Import Positions", 2024-08-14, youtu.be/ZEir102PxJ8). It also shows the claw mounted on the wrist.

The user's Onshape screenshots showed two features. One is the SG90 pocket in `Muneca`. The other is the round boss on `Muneca` where the servo top exits, which mates with the round horn disc on `Base de la garra`.

Published servo geometry:
- MG995 / MG996R: 48 × 10 mm hole grid. The shaft is centred across the body, about 10.15 mm from the case centre ([ink.parts MG996R](https://ink.parts/servo/MG996R); MG995 shares the case table per [kernelCAD](https://kernelcad.com/standards/standard-servo/mg995-servo/)).
- SG90: two tab holes. The shaft lies on the hole line, about 5.35 mm from the hole midpoint ([OpenSCAD MCAD `servos.scad`](https://github.com/openscad/MCAD/blob/master/servos.scad)).

## Decision

1. **Servo-geometry acceptance rule.** For `joint_2` … `joint_5`, a joint axis is **ACCEPTED** when all three of these hold:
   - the horn seat on the driven part fixes a line,
   - the servo mounting pattern on the holding part, combined with the published servo geometry, places the shaft on that line within 0.5 mm,
   - the line's angle to its neighbouring joints matches the design (parallel or perpendicular) within 0.5°.

   The stated uncertainty is the measured disagreement. **ACCEPTED** is weaker than **VERIFIED**, and the spec keeps the two labels separate. `joint_1` stays **VERIFIED**.

2. **Arm chain.** The arm has five revolute joints:
   - `joint_1`: base yaw
   - `joint_2`: shoulder
   - `joint_3`: elbow
   - `joint_4`: wrist roll
   - `joint_5`: wrist pitch

   `link_5` is the gripper sub-assembly: `Base de la garra`, `Tapa garra`, and the finger linkage. `tool0` attaches to `link_5` by a fixed transform.

3. **`joint_6` / `link_6`.** These are reserved names only. They are not part of the kinematic chain, and the future URDF will not encode them. They are kept for a possible later wrist joint. If reserving them causes trouble when the URDF is written, they are dropped by a one-line amendment to this ADR.

4. **Gripper actuation.** The sixth servo (SG90) turns the driven gear (`Engranaje2`) and moves both fingers through one linkage. It is a separate gripper joint, not `joint_6`. Its URDF name and modelling are Phase 2 decisions, for example one driven joint plus mimic joints, because URDF cannot represent the closed four-bar linkage.

5. **`joint_5` pivot.** The shaft sits at the far-end spot: 120.600 mm from the elbow along the wrist-roll axis, at `base_link` (−127.587, −12.479, 215.589) mm in the STL pose. Evidence:
   - the `Muneca` 19.000 mm boss is centred there within 0.008 mm (1094 vertices);
   - the SG90 top clears the capsule opening only at that spot;
   - the claw disc is a 19.003 mm circle about its horn hole.

   The other spot (110.6 mm) is rejected.

6. **Deferred to measurement (point 4 of the 2026-12-16 review).** These stay **TBD** and are explicitly deferred: joint limits, home angles for `joint_2` … `joint_5`, masses and inertias, and `tool0`. The `joint_5` zero convention ("claw straight in line with the forearm at servo 90°") waits for the user's assembly confirmation.

## Alternatives considered

- **Hold `joint_2` … `joint_5` to the `joint_1` two-circle rule.** Rejected. STL without servo bodies can never meet it. A physical pivot measurement on a printed arm would be no more accurate than 0.35 mm.
- **Drop `joint_6` now.** Not chosen. The user prefers to keep the name reserved. Dropping it remains open if it complicates the URDF.
- **Name the gripper joint `joint_6`.** Rejected. It would make the gripper look like an arm degree of freedom to the planner.

## Consequences

- `robot/ROBOT_SPEC.md` lists `joint_2` … `joint_5` as **ACCEPTED** with their residuals, `joint_6` as reserved and not encoded, and `tool0` under `link_5`.
- `PROPOSED_ASSEMBLY_MATES.md` M13 (wrist pitch) has a fixed parent location. It still needs user approval before anything changes in Onshape.
- Phase 1 exit now depends only on point 4: limits, home angles, mass, `tool0`, and the `joint_5` zero confirmation. These can be filled or explicitly deferred. Phase 2 stays closed until `PROJECT_STATUS.md` and the phase gate are revised.
- Servo models are as stated by the user. Clone servos vary slightly, and the units in the build have not been measured.
