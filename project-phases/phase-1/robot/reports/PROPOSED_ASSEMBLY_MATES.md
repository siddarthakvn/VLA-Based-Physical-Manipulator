# Proposed Assembly Mates — `brazo-arm` / `Assembly 1`

**Status:** PROPOSAL. Not applied. Waiting for your approval.  
**Date:** 2026-12-16  
**Basis:** STL analysis in [ASSEMBLY_JOINT_ANALYSIS.md](ASSEMBLY_JOINT_ANALYSIS.md). The current mates in `Assembly 1` were not readable, so some of these may already exist.

## Rules for applying this plan

- Do not edit the original document. Make an Onshape **Branch** or **Copy** first, then add mates there.
- Leave revolute limits off. Joint limits are **UNKNOWN**. Do not enter MG995 datasheet travel.
- Do not attach the gripper to `Muneca` (M13) until step G0 below is confirmed.
- After each mate, check that the parts did not jump. A jump means the connector locations disagree with the STL pose. Note the distance and report it.
- Positive rotation direction is a convention. It is fixed later, in Phase 2.

## Fixed vs movable

| Fixed (ground or fastened to ground) | Movable |
|--------------------------------------|---------|
| `Base` (Fix in assembly), `Tapa Base`, `Pata1` … `Pata5` | `Eje Central` + `Tapa Eje` about `joint_1` |
| | `Antebrazo` about the shoulder |
| | `Brazo` + `Seguro de servomotor` about the elbow |
| | `Muneca` about the wrist roll |
| | Gripper sub-assembly about the wrist pitch (M13, after G0) |
| | Gripper linkage, built as a sub-assembly with 1 input |

Expected free DOF after arm mates M1–M12: **4**. After M13: **5**. Gripper sub-assembly after G1–G9 with a gear relation: **1**. Onshape reports remaining DOF on each instance. Compare against these counts.

## Arm mates

Coordinates are file-frame mm (STL import frame), followed by `base_link` mm where useful. If Onshape rotated the import (Y-up → Z-up), convert first. See user action 2 in the analysis report.

| # | Instances | Mate type | Mate connector locations | Rotation axis | Expected DOF | Reason |
|---|-----------|-----------|--------------------------|---------------|--------------|--------|
| M0 | `Base` | Fix | — | — | 0 | Ground part |
| M1–M5 | `Pata1` … `Pata5` → `Base` | Fastened | Use current positions | — | 0 | Legs sit 106.49 mm from the `joint_1` axis, spaced 72°. No fastener feature was found, so confirm how they attach. |
| M6 | `Tapa Base` → `Base` | Fastened | Coaxial screw holes, e.g. hole center (41.342, 36.358, 132.960) file | — | 0 | r = 1.5 / 2.333 / 3.5 holes coaxial at < 0.00001 mm |
| M7 | `Eje Central` → `Base` | **Revolute** (`joint_1`) | `Base` r = 46 mm top edge center and `Eje Central` r = 49 mm bottom edge center. Both at file (40.779253, 93.1076, 92.879566) = `base_link` origin. | file +Y = `base_link` +Z | 1 | **VERIFIED** axis |
| M8 | `Tapa Eje` → `Eje Central` | Fastened | Coaxial r = 1.5 holes, e.g. `Tapa Eje` hole center (63.562, 134.843, 115.302) file | — | 0 | Screw holes coaxial at < 0.00001 mm |
| M9 | `Antebrazo` → `Eje Central` | **Revolute** (shoulder) | `Antebrazo` lower r = 12.5 horn-recess center, file (27.037, 163.561, 92.673). Parent connector at the same location, owned by `Eje Central`. | file (−0.000506, 0, 1) ≈ file +Z = `base_link` −Y | 1 | **OBSERVED.** `Eje Central` has no circle here, so the parent connector must be placed by position, not by an edge. Verify in Onshape that the connector owner is `Eje Central`. |
| M10 | `Brazo` → `Antebrazo` | **Revolute** (elbow) | `Antebrazo` upper r = 12.5 horn-recess center, file (31.136, 283.491, 92.675). Child connector at the same location, owned by `Brazo`. | file (−0.000506, 0, 1) | 1 | **OBSERVED.** Same limitation: `Brazo` has no circle on this axis. |
| M11 | `Seguro de servomotor` → `Brazo` | Fastened | Coaxial r = 1.0 hole, file (−50.151, 284.790, 105.334) | — | 0 | Holes coaxial at < 0.00001 mm |
| M12 | `Muneca` → `Brazo` | **Revolute** (wrist roll) | `Muneca` r = 19.0088 rim center, file (−55.028, 301.890, 105.374). Parent connector at the same location, owned by `Brazo`. | file (0.977829, −0.209406, 0.000495) | 1 | **OBSERVED.** The `Brazo` tube is 0.03–0.16 mm and 0.01–0.05° from this axis, depending on the fit window. No closed circle on `Brazo`. |
| M13 | Gripper sub-assembly → `Muneca` | **Revolute** (wrist pitch) | Child: `Base de la garra` r = 2.5 horn-hole center, file (−42.300, 192.385, 7.664), axis file +Z. Parent: center of the `Muneca` r = 19 boss edge (far-end spot, 120.600 mm from the elbow). Child: center of the claw's r = 19 disc edge. Mate the two disc faces. | `Muneca` hole axis, file (−0.002320, 0.008468, 0.999961) | 1 | **ACCEPTED** (ADR 0002). Held until you approve the mate plan. No sixth arm joint is proposed. |

## Gripper sub-assembly (built flat first)

Build it as its own assembly or as a group fixed at `Base de la garra`. Coordinates are in the gripper's flat layout in the file frame. Every pin axis is file +Y.

| # | Instances | Mate type | Connector location (file X, Z; mm) | Expected DOF | Reason |
|---|-----------|-----------|-------------------------------------|--------------|--------|
| G1 | `Base de la garra` | Fix in sub-assembly | — | 0 | Gripper ground |
| G2 | `Tapa garra` → `Base de la garra` | Fastened | Lid hole pair matches the 23.268 mm base pair. `Tapa garra` is not in place in the STL, so align the holes. | 0 | Same hole pattern |
| G3 | `Engranaje1` → `Base de la garra` | Revolute | (−80.4135, 7.3220) | 1 | Pin holes coaxial |
| G4 | `Engranaje2` → `Base de la garra` | Revolute | (−80.3000, 27.4144): `Engranaje2` r = 2.4 bore, parent connector owned by `Base de la garra` | 1 | Servo-shaft axis. 5.000 mm from the 27.6 mm hole-pair midpoint. No base hole. |
| G5 | `Engranaje1` ↔ `Engranaje2` | Gear relation | — | removes 1 | Ratio **TBD**. Count the teeth before setting it. Do not assume 1:1. |
| G6 | `Barra1` → `Base de la garra` | Revolute | (−101.2292, 10.8309) | 1 | Pin holes coaxial |
| G7 | `Barra2` → `Base de la garra` | Revolute | (−101.1540, 24.1408) | 1 | Pin holes coaxial |
| G8 | `Pinza1` → `Engranaje1` and `Pinza1` → `Barra1` | Revolute ×2 | (−113.7344, −2.0861) and (−130.8559, 7.4887) | closes loop | Pin holes coaxial |
| G9 | `Pinza2` → `Engranaje2` and `Pinza2` → `Barra2` | Revolute ×2 | (−113.5125, 37.1983) and (−130.7410, 27.8174) | closes loop | Pin holes coaxial |

Expected: 1 free DOF (the servo input at `Engranaje2`) once G5 is set. If Onshape reports more, a loop mate is missing. If it reports 0, the loop is over-constrained.

## Not proposed until you confirm

| # | Candidate | Why it waits |
|---|-----------|--------------|
| G0 | M13: gripper sub-assembly → `Muneca` (Revolute, wrist pitch) | Revised 2026-12-16 from Fastened. The creator video and the STL horn seat show the claw turning on a servo mounted on `Muneca`. The shaft end is settled (far end, ADR 0002). Two things wait for you: the claw angle at servo neutral, and whether this jaw gripper is used at all (the project plans a custom RJ45 gripper). |
| — | Revolute limits on M7, M9, M10, M12, M13 | Need measured travel |
| — | Servo bodies as parts | Not in the STL set. They would add mass and interference geometry. |

## After you approve

1. You make an Onshape branch or copy.
2. Mates are added there, either by you following this table or by the agent if Onshape access is set up.
3. Record Onshape's DOF count and any part jumps, then update `ASSEMBLY_JOINT_ANALYSIS.md` and `robot/ROBOT_SPEC.md`.
4. Phase 2 stays closed until the acceptance-rule decision (user action 4) is made.
