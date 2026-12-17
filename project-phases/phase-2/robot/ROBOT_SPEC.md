# Robot Digital Specification

**Status:** Phase 1 **complete** (user-approved 2026-12-16). P1-T1 locked the names. P1-T2 measured the `joint_1` axis. P1-T3 found `joint_2` … `joint_5` in the STL files, and on 2026-12-16 they were **ACCEPTED** under the servo-geometry rule ([ADR 0002](../docs/decisions/0002-joint-acceptance-servo-geometry-and-5dof-chain.md)). The arm has 5 revolute joints plus a gripper. Point 4: `tool0` position and collision-free ranges are **COMPUTED** from the STL files and cross-checked against Onshape geometry (2026-12-16). The servo-90° home pose (with the `joint_5` zero) was confirmed by the user the same day, which fixes the URDF position limits. Mass: whole robot about 1 kg or less (weighed), with a per-link estimate. **Phase 1 complete (user-approved 2026-12-16).** Explicitly deferred to Phase 2: velocity and effort limits, `tool0` orientation, inertia.  
**Source of truth for:** future URDF/Xacro (Phase 2, not open)  
**Claim labels:**
- Locked names: **FACT** (project decision).
- `joint_1` axis: **MEASUREMENT**, **VERIFIED** under the two-circle rule.
- `joint_2` … `joint_5` axes: **ACCEPTED** under the servo-geometry rule (ADR 0002), with stated residuals. This is weaker than **VERIFIED**.
- Servo models: **USER-STATED**.
- `tool0` position and collision-free ranges: **COMPUTED** — derived numerically from STL geometry under the assumptions listed with them. Not physically measured.
- Unfilled numbers stay **TBD**.
- Task and hardware notes are **INTENT**, not measurements.

**Related:** [ADR 0001](../docs/decisions/0001-ethernet-insertion-mission-and-phase-map.md), [ADR 0002](../docs/decisions/0002-joint-acceptance-servo-geometry-and-5dof-chain.md), [Assembly joint analysis](reports/ASSEMBLY_JOINT_ANALYSIS.md), [Component inventory](reports/COMPONENT_INVENTORY.md), [Proposed mates](reports/PROPOSED_ASSEMBLY_MATES.md)

---

## Purpose

Define the digital serial-manipulator specification that simulation and (later) hardware must match. This document is the source of truth for link/joint/frame names and hierarchy before any URDF/Xacro is written.

The task this specification must eventually support is voice-guided insertion of an RJ45 plug into a named port on an unpowered test fixture ([ADR 0001](../docs/decisions/0001-ethernet-insertion-mission-and-phase-map.md)). That task is **INTENT**. This file does not claim the arm can do it.

## Task and hardware constraints

These constraints bound later phases. They are not joint measurements and they do not lock a BOM.

| Item | Statement | Label |
|------|-----------|-------|
| Task | Select a named Ethernet cable and insert the RJ45 plug into a named port on an unpowered, low-voltage fixture. | **INTENT** |
| Gripper | The kit's jaw gripper is `link_5`. Its 19 mm horn disc bolts to the `joint_5` SG90 horn, which sits on the matching 19 mm `Muneca` boss. Its angle at servo 90° is the user's assembly choice and is not yet confirmed. A custom RJ45 gripper is still to be designed. Whether it reuses this horn interface is unknown. | **ACCEPTED** (mount) / **TBD** (zero angle) / **UNKNOWN** (RJ45 gripper) |
| Wrist camera | Planned. Extrinsics and intrinsics are not measured. | **INTENT** / **TBD** |
| Intended electronics | Raspberry Pi, PCA9685 PWM driver, MG995 and SG90 servos. Not a locked BOM. | **INTENT** |
| Servo feedback | MG995 and SG90 commands in this project do not provide direct joint-position feedback. A PWM value is not a measured joint angle. | **FACT** (constraint) |
| DOF count | 5 revolute arm joints (`joint_1` … `joint_5`: base yaw, shoulder, elbow, wrist roll, wrist pitch) plus 1 gripper input. That is 6 servos. `joint_6` is a reserved name only and is not encoded (ADR 0002). | **ACCEPTED** (STL + video + user statement) |
| Servo models | MG995 at `joint_1`, `joint_2`, `joint_3` (48 × 10 mm four-hole grid). SG90 at `joint_4`, `joint_5`, and the gripper (two-hole 27.6 mm pattern). The kit creator used MG90S in the SG90 positions; the footprint is the same. | **USER-STATED** (models) / **OBSERVED** (patterns) |

## Robot overview

- **Type:** Serial manipulator (digital specification only)  
- **DOF:** 5 revolute arm joints (`joint_1` … `joint_5`) plus a 1-input gripper. `joint_1` is **VERIFIED**. `joint_2` … `joint_5` are **ACCEPTED** (ADR 0002). `joint_6` / `link_6` are reserved names and are not part of the chain.  
- **Actuation / mechanics:** Not locked (no BOM, no servo selection in this document)  
- **End-effector frame:** `tool0` (tool / grasp / task frame; geometry TBD)  
- **STL source:** `brazo-robotico` print meshes (21 files). File units are millimeters. File +Y is up. On 2026-12-16 the 21 files were present at `/home/kvn/Downloads/brazo-robotico-stls/`. An identical copy at `brazo-robotico-stls/` in the repo root is gitignored and not committed. That check listed the files and compared the two directories. On the same day P1-T3 re-fitted circles with `scripts/stl_geometry_audit.py` and `scripts/stl_joint_candidates.py` (see the evidence ledger).
- **Onshape:** document `brazo-arm` was not accessible on 2026-12-16 (no session, API key, or MCP). Nothing in this file is CAD-derived.

## DOF

| Index | Joint name | Child link | Type | Axis in `base_link` | Notes |
|-------|------------|------------|------|---------------------|-------|
| 1 | `joint_1` | `link_1` | revolute | `0 0 1` | **MEASUREMENT** (**VERIFIED**). Base spin. `Eje Central` about `Base`. |
| 2 | `joint_2` | `link_2` | revolute | (−0.000506, −1, 0) | **ACCEPTED**. Shoulder: `Antebrazo` about `Eje Central` (MG995). Residual 0.25 mm between the horn seat and the servo grid. |
| 3 | `joint_3` | `link_3` | revolute | (−0.000506, −1, 0) | **ACCEPTED**. Elbow: `Brazo` about `Antebrazo` (MG995). Residual 0.25 mm. |
| 4 | `joint_4` | `link_4` | revolute | (−0.977829, 0.000495, 0.209406) in the STL pose | **ACCEPTED**. Wrist roll: `Muneca` about `Brazo` (SG90). Shaft is 5.30 mm from the hole midpoint against 5.35 mm in the SG90 drawing. The `Brazo` tube agrees within 0.03–0.16 mm. |
| 5 | `joint_5` | `link_5` | revolute | (−0.002320, −0.999961, −0.008468) in the STL pose | **ACCEPTED**. Wrist pitch: gripper sub-assembly about `Muneca` (SG90). Pivot 120.600 mm from the elbow (ledger). Residual 0.35 mm against the SG90 drawing. |
| 6 | `joint_6` | `link_6` | — | — | **Reserved name only.** Not in the kinematic chain and not encoded in the URDF (ADR 0002). |

Mesh-to-link mapping:

| Link | Meshes |
|------|--------|
| `base_link` | `Base`, `Tapa Base`, `Pata1` … `Pata5` |
| `link_1` | `Eje Central`, `Tapa Eje` |
| `link_2` | `Antebrazo` |
| `link_3` | `Brazo`, `Seguro de servomotor` |
| `link_4` | `Muneca` |
| `link_5` | `Base de la garra`, `Tapa garra`, finger linkage |

The gripper adds one actuated input through a gear and linkage. It is a separate gripper joint, not `joint_6`; its URDF name and modelling are Phase 2 decisions.

**Fixed (non-DOF) attachment:** `tool0` is attached to `link_5` by a fixed transform (offset **TBD**, point 4).

## Naming conventions

| Kind | Rule | Locked names |
|------|------|--------------|
| World frame | Simulation / planning world | `world` |
| Base link | Robot root link | `base_link` |
| Moving links | `link_N` for N = 1…6 | `link_1` … `link_6` |
| Actuated joints | `joint_N` connects parent to `link_N` | `joint_1` … `joint_6` |
| End-effector | Tool / task frame | `tool0` |

**Do not rename** these without an explicit ADR and Phase 1 spec revision. `link_6` and `joint_6` stay reserved but unused (ADR 0002).

## Frame hierarchy

Locked parent → child tree:

```text
world
└── base_link
    └── link_1          ← joint_1
        └── link_2      ← joint_2
            └── link_3  ← joint_3
                └── link_4  ← joint_4
                    └── link_5  ← joint_5   (gripper sub-assembly)
                        └── tool0       (fixed joint; name TBD in URDF later)
```

`link_6` / `joint_6` are reserved names and are not in this tree (ADR 0002). Gripper finger links hang off `link_5`; their names are a Phase 2 decision.

| Child frame | Parent frame | Connecting joint | Joint type |
|-------------|--------------|------------------|------------|
| `base_link` | `world` | (TF / world placement) | fixed (sim placement; not a robot DOF) |
| `link_1` | `base_link` | `joint_1` | revolute; axis `0 0 1` (**MEASUREMENT**) |
| `link_2` | `link_1` | `joint_2` | revolute; axis **ACCEPTED** |
| `link_3` | `link_2` | `joint_3` | revolute; axis **ACCEPTED** |
| `link_4` | `link_3` | `joint_4` | revolute; axis **ACCEPTED** |
| `link_5` | `link_4` | `joint_5` | revolute; axis **ACCEPTED** |
| `tool0` | `link_5` | fixed EE attach | fixed; position **COMPUTED**; orientation z = approach, x = up at home (ADR 0003) |

**Measured:** `joint_1` axis is `base_link` +Z. **Accepted (ADR 0002):** `joint_2` … `joint_5` axes and link lengths (see Dimensions). **Computed:** `tool0` position (see `tool0` below). **Not known:** `tool0` orientation convention.

## Dimensions

`base_link` origin is the `joint_1` point defined below. In that frame `joint_1` is at the origin. Other origins are still **TBD**.

| Parameter | Value | Unit | Status |
|-----------|-------|------|--------|
| `joint_1` origin in `base_link` | `0 0 0` | m | **MEASUREMENT** / frame definition |
| `joint_1` axis in `base_link` | `0 0 1` | — | **MEASUREMENT** |
| `Base` circle radius, 0.028375 m below the origin | 0.046 | m | **MEASUREMENT** |
| `Eje Central` circle radius, 0.002000 m above the origin | 0.049 | m | **MEASUREMENT** |
| `joint_2` … `joint_5` origins | see the table below | mm | **ACCEPTED** (ADR 0002) |
| `tool0` offset from `joint_5` pivot | forward 130.6, along `joint_5` axis −7.3, up −4.9 | mm | **COMPUTED** (see `tool0` below); orientation **TBD** |
| Mass / inertia | total ≈ 1 kg or less (weighed); per-link estimate in Mass below | kg, kg·m² | Total **MEASUREMENT** (approx.); per-link **ESTIMATE**; inertia deferred to Phase 2 (from meshes) |

### Accepted geometry from STL (P1-T3, ADR 0002)

These values are **ACCEPTED** under the servo-geometry rule. They do not meet the `joint_1` two-circle rule. Values are pose-independent unless marked. Sources and residuals are in [ASSEMBLY_JOINT_ANALYSIS.md](reports/ASSEMBLY_JOINT_ANALYSIS.md) and `robot/reports/data/stl_joint_candidates.json`.

| Parameter | Value | Unit |
|-----------|-------|------|
| Shoulder axis height above `base_link` origin | 70.453 | mm |
| Common normal, `joint_1` axis ↔ shoulder axis | 13.741 | mm |
| Angle, `joint_1` ↔ shoulder | 90.0000° (1.570796 rad) | — |
| Shoulder ↔ elbow (parallel axes) | 120.000 | mm |
| Elbow ↔ wrist-roll line distance | 0.050 | mm |
| Angle, elbow ↔ wrist roll | 90.0000° (1.570796 rad) | — |
| `joint_1` axis to arm mid-plane, along the shoulder axis | 12.543 | mm |
| Elbow → `Muneca` horn plate, along wrist roll | 92.600 | mm |
| Shoulder pivot in `base_link` (STL pose, arm mid-plane) | (−13.748, −12.536, 70.453) | mm |
| Elbow pivot in `base_link` (STL pose, arm mid-plane) | (−9.650, −12.538, 190.383) | mm |
| Shoulder/elbow servo grid offset vs `joint_1` reference | 0.25 across the centerline (`joint_1`: 0.000) | mm |
| Angle, wrist roll ↔ wrist pitch | 89.99998° | — |
| Wrist roll ↔ wrist pitch line distance | 0.000003 | mm |
| Elbow → `joint_5` pivot, along wrist roll | 120.600 | mm |
| `Muneca` horn plate → `joint_5` pivot, along wrist roll | 28.000 | mm |
| `joint_5` pivot → `Muneca` free end, along wrist roll | 18.997 | mm |
| `joint_5` pivot in `base_link` (STL pose) | (−127.587, −12.479, 215.589) | mm |

### `tool0` (point 4 A, 2026-12-16)

**COMPUTED** by `scripts/stl_tool0_and_limits.py` → `robot/reports/data/stl_tool0_limits.json`.

Definition: midpoint of the two fingertip ends (vertices within 1 mm of each finger's farthest point along the claw's long axis), fingers at the opening they have in the STL.

The claw is placed on `link_5` by these assumptions:

- The claw's r = 19.003 mm disc is coaxial with the `joint_5` axis, its slot face toward `Muneca`.
- There is a 1.0 mm gap between the claw disc and the `Muneca` boss face (**ASSUMPTION**; a different gap shifts `tool0` along the `joint_5` axis by the same amount).
- The claw points straight along the forearm. This is the `joint_5` zero (user-confirmed 2026-12-16).

| Quantity | Value | Unit |
|----------|-------|------|
| `tool0` from the `joint_5` pivot: forward (along the forearm, perpendicular to `joint_5`) | 130.606 | mm |
| … along the `joint_5` axis | −7.336 | mm |
| … up (forward × `joint_5` axis) | −4.873 | mm |
| `tool0` in `base_link` (STL pose, claw straight) | (−256.301, −5.036, 238.235) | mm |
| Fingertip gap at the STL opening | 14.17 | mm |

The fingertips move when the gripper opens or closes, so `tool0` at another opening differs by a few millimetres along the forward direction. The orientation of `tool0` (which axis is the approach direction) is a Phase 2 convention and stays **TBD**.

### `base_link` frame

**DEFINITION** chosen so the measured axis is the Z axis.

| Axis | Direction |
|------|-----------|
| Origin | Center of the base spin axis on the shared `Base` / `Eje Central` plane |
| +Z | File +Y (up), along the spin axis |
| +X | File +X |
| +Y | File −Z |

File-frame coordinates of the origin, from the STL vertex values:

| | mm |
|--|-----|
| X | 40.779253 |
| Y | 93.1076 |
| Z | 92.879566 |

### How `joint_1` was measured

Two planar vertex rings in the STL files are circles about the same vertical line. A least-squares circle on each ring:

| Part | Plane Y (mm) | Vertices | Radius (mm) | Max radial error (mm) |
|------|----------------|----------|-------------|------------------------|
| `Base.stl` | 64.7326 | 109 | 46.000000 | < 0.00001 |
| `Eje Central.stl` | 95.1076 | 168 | 49.000000 | < 0.00001 |

The two centers agree to < 0.000001 mm in X and Z. `Base.stl` ends and `Eje Central.stl` begins on the same plane, Y = 93.1076 mm. The joint point is the axis at that plane.

The STL files are not committed to this git repository. A gitignored duplicate sits at `brazo-robotico-stls/` in the repo root. The circles above were measured on 2026-10-02 from the local print export. The 2026-10-09 reconciliation did not re-fit the meshes. The 2026-12-16 P1-T3 re-fit reproduced them (evidence ledger).

### Evidence ledger

| Claim | Label | Record |
|-------|--------|--------|
| `Base` circle radius 46.000 mm on file-frame plane Y = 64.7326 mm | **MEASUREMENT** | 109 vertices. Max radial error < 0.00001 mm. |
| `Eje Central` circle radius 49.000 mm on file-frame plane Y = 95.1076 mm | **MEASUREMENT** | 168 vertices. Max radial error < 0.00001 mm. |
| Those two centers agree to < 0.000001 mm in file X and Z | **MEASUREMENT** | |
| `Base` and `Eje Central` meet on file-frame plane Y = 93.1076 mm | **MEASUREMENT** | `joint_1` point lies on the axis in that plane. |
| `base_link` origin in the file frame is (40.779253, 93.1076, 92.879566) mm | **MEASUREMENT** + **DEFINITION** | +Z = file +Y, +X = file +X, +Y = file −Z. |
| `joint_1` axis in `base_link` is (0, 0, 1). Home angle is 0 rad | **MEASUREMENT** + **DEFINITION** | 0 rad means this STL pose, not a measured servo zero. |
| `Brazo` and `Muneca` centerlines are about 2.1 mm apart and about 1.5° from parallel | **OBSERVATION** | 2026-10-02 cylinder search. Does not verify a shared pin. Not used as a joint origin. |
| `Eje Central` horn cylinder is about 21 mm from the long axis of `Antebrazo` | **OBSERVATION** | Same search. Does not verify a shared pin. Not used as a joint origin. |
| No verified shared pin for the shoulder, elbow, or wrist | **UNKNOWN** | Still true. Since 2026-12-16 `joint_2` … `joint_5` are **ACCEPTED** under the servo-geometry rule instead (ADR 0002). |
| `joint_5` and `joint_6` have no link mesh in this 21-file set | **OBSERVATION** | Superseded on 2026-12-16 for `joint_5`: the gripper sub-assembly is the wrist-pitch child link (rows below). `joint_6` is unchanged. |
| Gripper meshes are exported away from the wrist | **OBSERVATION** | `Base de la garra`, `Engranaje1`, `Engranaje2`, `Barra1`, `Barra2`, `Pinza1`, `Pinza2`, `Tapa garra`. The STL pose does not place them on the arm. The creator's video shows them mounted on `Muneca` (rows below). Their mount angle is **UNKNOWN**. `Seguro de servomotor` is a clip, not a link. |
| Joint limits, mass / inertia, and `tool0` | **UNKNOWN** | One STL pose has no travel and no mass. Superseded in part on 2026-12-16: `tool0` position and collision-free ranges are **COMPUTED** (rows at the end). URDF limits and mass remain **TBD**. |
| 2026-12-16 re-fit reproduces `joint_1`: `Base` r = 46.000 and `Eje Central` r = 49.000 rims on Y = 93.1076 mm, axes 1.6e-6 mm apart | **MEASUREMENT** | `scripts/stl_geometry_audit.py`. Same cylinders as the 64.7326 / 95.1076 mm rings above. No change to `joint_1`. |
| `Antebrazo` has a horn seat at each end (r = 16 / 12.5 / 3.75 coaxial, 2 × r = 1.5 at ±7.25 mm), axes parallel and 120.000 mm apart | **OBSERVED** | Single-part circles. Center spread 0.0005 mm. Same horn pattern as the `joint_1` seat in `Eje Central`. |
| `Base`, `Eje Central`, and `Brazo` each carry a 48 × 10 mm four-hole servo grid. Axis offsets from the grid: 10.250 / 0.000 (`joint_1`), 10.249 / 0.251 (shoulder), 10.250 / 0.250 (elbow) mm along / across | **OBSERVED** | Supports shoulder and elbow placement. The 0.25 mm residual is why they are not verified. |
| `Muneca` r = 19.0088 rim and r = 2.5 hole share one axis (0.000001 mm). `Brazo` tube fits are 0.03–0.16 mm and 0.01–0.05° from that axis across 15 near-surface windows (RMS 0.02–0.06 mm) | **OBSERVED** | Wrist-roll candidate. Fit is window-dependent; see the sensitivity table in the analysis report. Supersedes the 2026-10-02 "2.1 mm / 1.5°" observation as the reference. That row stays as history. |
| Wrist and gripper servo pockets use a two-hole 27.6 mm pattern (shaft 5.30 / 5.00 mm from midpoint), not the 48 × 10 mm grid | **OBSERVED** | SG90 per the user (2026-12-16). The published SG90 offset is about 5.35 mm. |
| `Muneca` and `Base de la garra` each have a 2 × r = 1.0 mm hole pair 27.600 mm apart | **OBSERVED** | Reinterpreted on 2026-12-16. On `Muneca` it holds the wrist-pitch servo body. On `Base de la garra` it holds the gripper servo. Neither pair joins the two parts directly. |
| Wrist-pitch servo: the `Muneca` 27.6 mm pair's hole axis is 89.99998° from the wrist roll, and the pair line is parallel to the roll (0.00002°). A shaft on that line passes 0.000003 mm from the roll axis. | **OBSERVED** | `scripts/stl_joint_candidates.py` → `wrist_pitch`. The shaft sits 5.0–5.3 mm from the pair midpoint. The side is resolved by the next row. In the STL pose the axis is 0.50° from the shoulder axis. |
| `Muneca` has a 19.000 mm boss about the far-end spot: 1094 vertices on r = 19.008 mm, centred 0.008 mm from it. The near-end spot has 25 such vertices. The SG90 top (11.8 mm) clears the capsule opening (r = 6.500 mm round end) only at the far-end spot. | **OBSERVED** → **ACCEPTED** | `wrist_pitch.shaft_candidates.*.muneca_r19_boss`. `joint_5` pivot = far-end spot, 120.600 mm from the elbow. User screenshots (2026-12-16) showed the SG90 pocket and this boss. |
| `Base de la garra` horn disc is r = 19.003 mm, centred 0.024 mm from its r = 2.5 horn hole | **OBSERVED** | `wrist_pitch.claw_r19_disc`. Same radius as the `Muneca` boss, so the two discs sit face to face about `joint_5`. |
| Servo models: MG995 at `joint_1` … `joint_3`; SG90 at `joint_4`, `joint_5`, gripper | **USER-STATED** (2026-12-16) | Published geometry: MG995 shaft centred across a 48 × 10 mm grid ([ink.parts MG996R](https://ink.parts/servo/MG996R)); SG90 shaft on the tab-hole line about 5.35 mm from its midpoint ([MCAD `servos.scad`](https://github.com/openscad/MCAD/blob/master/servos.scad)). Basis of ADR 0002. |
| `Base de la garra` has a horn seat: r = 2.5 hole with 2 × r = 1.3 at ±4.5 mm, axis 89.99997° from the finger pins | **OBSERVED** | Same horn pattern as the `Muneca` wrist-roll seat. This is where the wrist-pitch servo's horn attaches to the gripper. No shared circle exists, because the servo is not modelled, so it is not **VERIFIED**. |
| Creator assembly video "Robotic Arm with Arduino - Save/Play/Export/Import Positions" (FABRI creator, 2024-08-14, youtu.be/ZEir102PxJ8): six servos. MG995 at base, shoulder, and elbow. MG90S in `Brazo` (wrist roll), screwed to the wrist (wrist pitch), and at the claw base. "insert the claw into the wrist and screw it in place." | **OBSERVED** (creator's narration + 4 still frames) | Describes the kit design, not your build. Only the published transcript and thumbnails were reviewed. The motion footage was not analysed. |
| Gripper is one actuated linkage: driven `Engranaje2`, idler `Engranaje1`, two four-bar sides (21.109 / 34.624 / 19.617 / 29.815 mm) | **OBSERVED** | Internal pins coaxial at < 0.00001 mm. Opening range **COMPUTED** in Phase 2: driven gear −2.25° (jaws touch, gap 9.09 mm) to +62.25° (widest, 74.35 mm) from the STL pose. Assumes a 1:1 gear ratio. |
| No feature supports a sixth arm joint | **OBSERVED** | Absence in this STL set and the creator's servo list. The 2026-12-16 "no fifth joint" reading was wrong and is replaced by the wrist-pitch rows above. |
| Onshape assembly mates | **UNKNOWN** → **OBSERVED: none exist** | 2026-12-16 read-only API: `Assembly 1` is empty; `Part Studio 1` holds the imported STL parts at the origin. Proposed mates await approval. |
| Onshape part geometry equals the STL files: 20 of 21 parts match in exact bounding box (0.000 mm) and volume (0.1 mm³) | **OBSERVED** | 2026-12-16 read-only GET (`boundingboxes`, `massproperties`). `Seguro de servomotor` imported unrotated. `Antebrazo` is a surface body in Onshape. Document microversion unchanged. |
| `tool0` = (130.606 forward, −7.336 along `joint_5`, −4.873 up) mm from the `joint_5` pivot | **COMPUTED** | `stl_tool0_and_limits.py`. Assumes a 1.0 mm disc gap, the claw straight, and fingers at the STL opening. |
| Collision-free ranges from the STL pose: `joint_1` free, `joint_2` −129.2° / +59.4°, `joint_3` up to +55.1° (free negative), `joint_4` free, `joint_5` ±106° | **COMPUTED** | Same script. Single-joint sweeps; servos and horns not modelled. Not URDF limits until the servo window is placed. |

Six reserved joint names remain a naming **FACT** from P1-T1. The arm chain uses five of them. `joint_6` is reserved and not encoded (ADR 0002).

### Information by source

| Source | What it provides |
|--------|------------------|
| CAD-derived (Onshape) | User screenshots (2026-12-16) of the SG90 pocket, the `Muneca` boss, and the claw horn disc. Read-only API cross-check (2026-12-16): geometry equals the STL files; no assembly or mates. |
| STL-derived | `joint_1` (**VERIFIED**). `joint_2` … `joint_5` axes and link lengths (**ACCEPTED**, ADR 0002). Mounting patterns, gripper linkage, mesh volumes (**OBSERVED**). `tool0` position and collision-free ranges (**COMPUTED**). |
| Published / user-stated | Servo models (user). MG995 and SG90 shaft geometry (published drawings). Kit servo layout (creator video). |
| Physically verified | Nothing. |
| Assumptions | A4, A5, and A6 below. |
| User decisions | Servo-90° home for every joint, including the `joint_5` zero (confirmed 2026-12-16). |
| Missing | Measured per-link masses and inertia, `tool0` orientation, velocity / effort, Onshape mates. |

## Joint limits

A URDF limit is the overlap of two ranges:

1. **Servo travel.** MG995 / SG90 rotate about 180°. Where that 180° window sits on each joint depends on how the horn is pressed on. It is fixed by the confirmed servo-90° home (point 4 C, closed 2026-12-16).
2. **Collision-free range.** How far the joint can turn before parts hit each other or the table. **COMPUTED** below.

The servo window is now placed by the confirmed home (see Home pose), which gives:

| Joint | Lower | Upper | Velocity | Effort | Status |
|-------|-------|-------|----------|--------|--------|
| `joint_1` | −1.5708 rad (−90°) | +1.5708 rad (+90°) | **TBD** | **TBD** | **COMPUTED**: servo window; no self-collision |
| `joint_2` | −1.5708 rad (−90°) | +1.2427 rad (+71.2°) | **TBD** | **TBD** | **COMPUTED**: upper is claw-to-leg contact |
| `joint_3` | −1.5708 rad (−90°) | +0.7889 rad (+45.2°) | **TBD** | **TBD** | **COMPUTED**: upper is `Brazo`-to-`Antebrazo` contact |
| `joint_4` | −1.5708 rad (−90°) | +1.5708 rad (+90°) | **TBD** | **TBD** | **COMPUTED**: servo window |
| `joint_5` | −1.5708 rad (−90°) | +1.5708 rad (+90°) | **TBD** | **TBD** | **COMPUTED**: servo window (collision at ±106.6°) |

Angles are about the confirmed home, measured by single-joint sweeps from it. The ±90° assumes nominal 180° servo travel (**ASSUMPTION**). Velocity and effort stay **TBD** (servo datasheet values under load are not measured).

The section below is the earlier sweep from the STL pose. It is kept as history.

### Collision-free range from the STL pose (point 4 B, 2026-12-16)

**COMPUTED** by `scripts/stl_tool0_and_limits.py` → `robot/reports/data/stl_tool0_limits.json`.

Method:

- Each joint is swept alone from the STL pose. Every other joint stays at the STL pose, and the claw is straight (`tool0` assumptions above).
- A collision means at least 5 surface samples of the moving links lie more than 0.3 mm inside a part of the fixed links (vertical-ray parity; every STL is a closed mesh), or below the table plane under the legs (`base_link` z = −57.25 mm).
- The sweep uses 1° steps, refined to 0.1°.
- Ignored on purpose:
  - Contact within the servo/bearing radius of each joint (50 / 20 / 20 / 20.5 / 20 mm). Horns and bearings are not modelled.
  - For `joint_2`, a 2.3 mm-thick slab at the `Antebrazo` side face. That face already sits about 1 mm inside the `Eje Central` fork wall in the STL pose and only slides along it.

Positive angle = right-hand rotation about the axis direction stored in the JSON. For `joint_2`, `joint_3` and `joint_5` (axis ≈ `base_link` −Y), positive tips the arm forward and down.

| Joint | Positive stop | What hits | Negative stop | What hits |
|-------|---------------|-----------|---------------|-----------|
| `joint_1` | none within 180° | — | none within 180° | — |
| `joint_2` | +59.4° | fingertips reach the table | −129.2° | `Antebrazo` hits `Eje Central` |
| `joint_3` | +55.1° | `Brazo` hits `Antebrazo` | none within 180° | — |
| `joint_4` | none within 180° | — | none within 180° | — |
| `joint_5` | +106.1° | claw base hits `Muneca` | −106.8° | claw base hits `Muneca` |

Limits of this result:

- Single-joint sweeps from one pose. Combined poses (for example, shoulder forward plus elbow down) can collide earlier, which Phase 2 collision checking must handle.
- Servo bodies, horns, screws, and cables are not in the STL set, so real clearances are smaller.
- `joint_5` depends on the assumed 1.0 mm disc gap.

Units when filled: rad (position), rad/s (velocity), N·m (effort) unless noted.

### Onshape cross-check (2026-12-16)

- **Method.** Read-only GET requests to the Onshape REST API from the user's logged-in tab: parts list, exact bounding boxes, mass properties. No credentials were read or stored.
- **Result.** For 20 of the 21 parts, Onshape's exact bounding boxes match the STL files to 0.000 mm and the volumes to 0.1 mm³.
  - `Seguro de servomotor` was imported without the Y→Z rotation, so its box differs. It is a clip, not a link.
  - `Antebrazo` is a surface body in Onshape, so it has no volume there. Its STL volume is 84.2 cm³.
- **What this shows.** The STL-based results above use the same geometry that Onshape holds.
- **What it does not show.** Onshape could not re-run the sweep itself:
  - The document has no assembly or mates.
  - A FeatureScript evaluation is a POST request, and it was refused without the session's anti-forgery token, which was deliberately not used.
- **Document unchanged.** Its microversion was `47f196630eeba213a29b015a` before and after.

## Home pose

Home = every servo at 90° = every joint at 0 rad. The pose is defined geometrically (below) and the physical arm is assembled to match it. This replaces the earlier plan to photograph an already-built arm.

For reference only, the STL pose has `Antebrazo` leaning 1.9571° (0.034158 rad) from vertical toward +X. The wrist roll axis is raised 12.0875° (0.210966 rad) above horizontal, and the `Antebrazo`–`Brazo` angle is 79.8695° (1.393986 rad). These are **OBSERVED** pose values, not home definitions.

| Joint | Home position | Status |
|-------|---------------|--------|
| `joint_1` | 0 rad = servo 90°, arm facing `base_link` −X | **DEFINITION** (STL pose; user-confirmed 2026-12-16) |
| `joint_2` | 0 rad = servo 90°, upper arm vertical | **DEFINITION** (user-confirmed 2026-12-16) |
| `joint_3` | 0 rad = servo 90°, forearm at 90° to the upper arm | **DEFINITION** (user-confirmed 2026-12-16) |
| `joint_4` | 0 rad = servo 90°, claw level | **DEFINITION** (user-confirmed 2026-12-16) |
| `joint_5` | 0 rad = servo 90°, claw straight along the forearm | **DEFINITION** (user-confirmed 2026-12-16); closes point 4 D |

### Servo-90° home (design-first, confirmed 2026-12-16)

**DEFINITION.** The user confirmed each servo on 2026-12-16. The physical arm must be assembled to match.

Approach (user decision, 2026-12-16): the home pose is defined here, and the physical arm is assembled to match it. Each servo is set to 90° (centre pulse), and its horn is pressed on so the link sits in the pose below. The home pose is the URDF zero of each joint.

Computed by `scripts/home_pose_proposal.py` → `robot/reports/data/home_pose_proposal.json`. Figures: `robot/reports/figures/home_joint_1.png` … `home_joint_5.png`, each showing home − 90°, home, and home + 90°.

| Joint | Servo 90° means | Turn from STL pose | Self-collision from home | URDF limits about home |
|-------|-----------------|--------------------|--------------------------|----------------------------------|
| `joint_1` | Arm facing `base_link` −X | 0.00° | none | −90° … +90° |
| `joint_2` | Shoulder → elbow line vertical | +1.96° | −131.2° (`Antebrazo` hits `Eje Central`), +71.2° (claw hits leg `Pata5`) | −90° … +71.2° |
| `joint_3` | Forearm at 90° to the upper arm | +10.13° | +45.2° (`Brazo` hits `Antebrazo`) | −90° … +45.2° |
| `joint_4` | `joint_5` axis parallel to `joint_2` axis (claw level, fingers open sideways) | −0.50° | none | −90° … +90° |
| `joint_5` | Claw straight along the forearm | 0.00° | ±106.6° (claw base hits `Muneca`) | −90° … +90° |

Notes:

- **Limits.** Limits = servo ±90° (**ASSUMPTION**: nominal 180° travel) ∩ single-joint self-collision from home.
- **Table.** Table contact is a planning constraint, not a joint limit. From home it occurs at `joint_2` +51.2° / −152.7° and `joint_3` +77.6°.
- **Positive direction.** Right-hand rotation about the stored axis direction. For `joint_2`, `joint_3` and `joint_5`, positive tips the arm forward and down. Which end of the servo (0 or 180) is the positive side depends on the mount, and is checked at first power-up.
- **Horn spline.** A horn can only be pressed on in whole-tooth steps, typically about 14–17° per tooth on these servos. Each servo's 90° pulse also varies by unit. The built arm will therefore be off by a few degrees per joint, which is corrected later by a per-joint calibration offset in software (hardware phase), not by changing this spec.

## Mass

**Point 4 E: ESTIMATE recorded (2026-12-16; see the allocation below).** Onshape has no material assigned (`hasMass: false`), and the print infill is unknown. Part volumes are exact (**COMPUTED** from the closed STL meshes, matching Onshape):

| Link | Volume (cm³) | Solid-PLA upper bound at 1.24 g/cm³ (g) |
|------|--------------|------------------------------------------|
| `base_link` | 180.7 | 224 |
| `link_1` | 105.9 | 131 |
| `link_2` | 84.2 | 104 |
| `link_3` | 53.1 | 66 |
| `link_4` | 21.5 | 27 |
| `link_5` (gripper, without `Tapa garra`) | 47.3 | 59 |

The upper bound assumes 100 % infill and PLA (**ASSUMPTION**). Servos (MG995 ≈ 55 g, SG90 ≈ 9 g, nominal datasheet values), horns, and screws are not included. A kitchen-scale weighing per link would replace this.

### Whole-robot mass and per-link allocation (2026-12-16)

**Whole robot including servos: about 1 kg or less on a weighing scale** (**MEASUREMENT**, user, approximate, 2026-12-16). This is consistent with the ≤ 0.8 kg parts estimate plus horns, screws, and cables.

**Parts estimate: about 0.8 kg at most** (**ESTIMATE**).

- **Earlier figure.** The user first stated about 1.5 kg (later 1.2–1.4 kg). On clarification this was not weighed: it was estimated from about 600 g of servos plus about 600 g of PLA.
- **Servos.** Nominal datasheet masses give about 190 g for 3 × MG995 (≈ 55 g) plus 3 × SG90 (≈ 9 g), so the 600 g servo figure was too high.
- **PLA.** About 610 g matches the solid-infill upper bound below. Real prints with infill weigh less.
- **Result.** The superseded 1.5 kg is kept only as history.

Per-link masses for simulation are an **ESTIMATE**:

- **Moving links:** solid-PLA printed mass plus the servo body each link carries. This leans heavy, which is the conservative side for servo torque.
- **`base_link`:** its own printed mass plus the `joint_1` servo.

Servo placement follows the mounting patterns: `joint_1` MG995 in `Base`, `joint_2` MG995 in `Eje Central`, `joint_3` MG995 and `joint_4` SG90 in `Brazo`, `joint_5` SG90 in `Muneca`, and the gripper SG90 in `Base de la garra`.

| Link | Printed (g) | Servo (g) | Estimate (g) |
|------|-------------|-----------|--------------|
| `link_1` | 131 | 55 | 186 |
| `link_2` | 104 | — | 104 |
| `link_3` | 66 | 55 + 9 | 130 |
| `link_4` | 27 | 9 | 36 |
| `link_5` (incl. `Tapa garra`) | 62 | 9 | 71 |
| Moving total | | | 527 |
| `base_link` | 224 | 55 | 279 |
| Whole robot | | | 806 |

Notes:

- **Not included.** Horns, screws, and cables (small). Real infill would lower all the printed values.
- **Base mass.** Does not affect the dynamics: `base_link` is fixed, so its mass does not enter the motion.
- **Still unknown.** Inertia tensors and centres of mass are not measured. Phase 2 will derive them from the mesh geometry at these masses (uniform density per link, **ASSUMPTION**).
- **Replacing the estimate.** Weighing the moving links (or the arm above the base) would replace the moving-link estimates.

## Assumptions

| ID | Statement | Label |
|----|-----------|-------|
| A1 | Six joint names are reserved; the arm chain uses `joint_1` … `joint_5`. `joint_1` is **VERIFIED**. `joint_2` … `joint_5` are **ACCEPTED** under the servo-geometry rule. `joint_6` is reserved and not encoded. | **FACT** (names, ADR 0002) + **MEASUREMENT** (`joint_1`) + **ACCEPTED** (2–5) |
| A2 | Names and hierarchy above are frozen for URDF encoding | **FACT** (P1-T1 decision; tree revised by ADR 0002) |
| A3 | Per-link mass is an **ESTIMATE** (solid-PLA printed mass plus nominal servo masses); the whole robot weighs about 1 kg or less (**MEASUREMENT**, approx.). Home is a user-confirmed **DEFINITION**. Position limits and `tool0` position are **COMPUTED** with stated assumptions. `tool0` orientation, velocity, effort, and inertia are explicitly deferred to Phase 2. | **FACT** (ADR 0002; updated 2026-12-16) |
| A4 | Physical hardware will eventually match this digital spec after numbers are validated | **ASSUMPTION** |
| A5 | `world` → `base_link` is a fixed placement in sim, not a robot actuator | **ASSUMPTION** |
| A6 | Claw-disc-to-`Muneca`-boss gap is 1.0 mm | **ASSUMPTION** (affects `tool0` along `joint_5` and the `joint_5` range) |
| A7 | Each servo travels a nominal 180° (±90° about its 90° home) | **ASSUMPTION** (datasheet nominal; unit-to-unit variation corrected by calibration later) |

## Phase 2 handoff

**Phase 1 is complete (user-approved 2026-12-16).** Axes, link lengths, home pose, position limits, `tool0` position, and mass are filled. Phase 2 is **not open yet**; it opens only when the user explicitly opens it and the phase gate is revised.

Once opened, Phase 2 may:

1. Create a ROS 2 description package (name TBD then)  
2. Encode this spec as URDF/Xacro using the **same** link/joint/frame names  
3. Visualize with `robot_state_publisher` + RViz  

**Phase 2 status (complete, user-approved 2026-12-17):** `ros2_ws/src/rj45_arm_description` encodes this spec ([ADR 0003](../docs/decisions/0003-urdf-conventions-rj45-arm-description.md)). It passes `check_urdf` and `scripts/check_fk.py` (46 checks, including the gripper). Numerical IK for `tool0` position + approach direction (`scripts/ik_solver.py`) solves 499/500 random reachable targets within 0.01 mm / 0.01°. Self-collision and table contact are not checked.

The deferrals are now filled as follows:

- **`tool0` orientation:** z = approach, x = up at home (**DEFINITION**, user choice).
- **Velocity and effort:** nominal datasheet values (**ASSUMPTION**).
- **Inertia:** computed from the meshes at uniform density (**COMPUTED** + **ASSUMPTION**).
- **Gripper open/close:** `gripper_joint` = driven-gear angle, 0 = jaws touching (tip-centre gap 9.09 mm), upper 64.5° = widest gap 74.35 mm. **COMPUTED** from the STL linkage (`scripts/gripper_linkage.py`); the 1:1 gear ratio is an **ASSUMPTION**. Fingers, bars and the idler gear are linear mimic joints, exact at both ends and approximate between (ADR 0003 §6).

Carried into Phase 2 as explicit deferrals (original list):

- `tool0` orientation convention
- Velocity and effort limits (from servo datasheets, labelled as such)
- Inertia tensors and centres of mass from the meshes at the estimated link masses
- The gripper actuation joint (mimic joints, ADR 0002)
