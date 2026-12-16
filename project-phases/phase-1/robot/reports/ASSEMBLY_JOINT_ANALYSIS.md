# Assembly and Joint Geometry Analysis — `brazo-robotico`

**Date:** 2026-12-16  
**Phase:** 1 (specification). No URDF, no ROS package, no Onshape edits.  
**Inputs:** 21 STL files at `/home/kvn/Downloads/brazo-robotico-stls/`. Onshape document `brazo-arm` was **not** accessible.  
**Reproduce:**

```bash
python3 scripts/stl_geometry_audit.py   /home/kvn/Downloads/brazo-robotico-stls --json robot/reports/data/stl_geometry_audit.json
python3 scripts/stl_joint_candidates.py /home/kvn/Downloads/brazo-robotico-stls --json robot/reports/data/stl_joint_candidates.json
```

Both scripts need only numpy and do not modify the meshes. Run them from the repository root. Running them on the identical repo-root copy `brazo-robotico-stls/` gave identical JSON.

## Status labels

| Label | Meaning in this report |
|-------|------------------------|
| **VERIFIED** | Meets the Phase 1 acceptance rule in `robot/ROBOT_SPEC.md`: closed circles on two different parts share one axis with center agreement < 0.000001 mm and radial error < 0.00001 mm. |
| **OBSERVED** | Geometric evidence from the STL files supports the claim, but it does not meet that rule (for example, circles on one part only, or a fit with larger residual). |
| **ASSUMED** | Taken as true without geometric evidence. Kept to a minimum and named. |
| **UNKNOWN** | The files cannot answer it. |
| **TBD** | A value that a later measurement or decision must fill. |

No statement here is **CAD-derived** (Onshape was not read) or **physically verified** (no hardware was measured).

> **Update 2026-12-16, [ADR 0002](../../docs/decisions/0002-joint-acceptance-servo-geometry-and-5dof-chain.md).** The user stated the servo models: MG995 at base, shoulder, and elbow; SG90 at wrist roll, wrist pitch, and gripper. The shoulder, elbow, wrist-roll, and wrist-pitch axes below are now **ACCEPTED** under the servo-geometry rule. That rule combines the horn seat, the servo hole pattern, and the published shaft position, and it is weaker than **VERIFIED**.
>
> The arm chain is `joint_1` … `joint_5` with the gripper as `link_5`. `joint_6` is reserved and not encoded. The wrist-pitch pivot is the far-end spot, 120.600 mm from the elbow (`Muneca` 19 mm boss). User actions 3, 5, and 6 are closed. Update 2026-12-16 (point 4): `tool0`, collision ranges, the servo-90° home (user-confirmed), and the URDF position limits are in `robot/ROBOT_SPEC.md`. Mass remains.

## Summary

- **Onshape:** not inspected. No logged-in session, API credentials, or Onshape MCP were available. Whether `Assembly 1` contains instances and mates is **UNKNOWN**.
- **Assembly mates:** none could be read. The STL files carry no mate data. A mate plan for your approval is in [PROPOSED_ASSEMBLY_MATES.md](PROPOSED_ASSEMBLY_MATES.md).
- **Candidate DOF:** 4 revolute arm joints plus 1 actuated gripper DOF. No evidence in these files supports a fifth or sixth arm joint.
- **Verified DOF:** 1 (`joint_1`).
- **Known axes:** `joint_1` (**VERIFIED**). Shoulder, elbow, and wrist roll axes are **OBSERVED** with numeric lines below.
- **Known link geometry (OBSERVED):** shoulder→elbow 120.000 mm. Shoulder axis 70.453 mm above `base_link` and 13.741 mm from the `joint_1` axis. Wrist roll axis within 0.050 mm of the elbow axis.
- **Unknown:** joint limits, home angles for joints 2–4, masses, `tool0`, gripper mounting, servo models at the wrist and gripper, interference.

## Onshape access

| Method | Result | Evidence |
|--------|--------|----------|
| Browser session | Not available | The IDE browser opened `cad.onshape.com/documents` and was redirected to `cad.onshape.com/signin`. It does not share your desktop browser session. No sign-in was attempted. |
| Onshape API | Not available | No environment variable name containing `onshape`, no `~/.onshape*` or `~/.config/onshape*`, and no `onshape_client` Python package. No credential values were read. |
| Onshape MCP / CAD integration | Not available | `.cursor/mcp.json` and `~/.cursor/mcp.json` do not mention Onshape. |
| Local STEP / STL / assembly export | STL only | 21 STL files. The original download zip holds the same 21 STLs and no STEP, Parasolid, or assembly file. |

**Not inspected (Task 1):** Part Studio 1 contents, Assembly 1 instances, derived parts, mates, mate connectors, mate limits, instance transforms, suppressed parts. Every conclusion below comes from the STL meshes alone.

## Method

1. Parse each binary STL. Weld vertices at 0.0001 mm.
2. Mark sharp edges, where the dihedral angle is above 20°. Group them into connected loops.
3. Fit a plane and a least-squares circle to each loop. Keep loops with radial and planar error ≤ 0.01 mm.
4. Pair circles on different parts whose axes agree within 0.5° and 0.05 mm.
5. For candidate joints, fit an axis to the coaxial circle group on one part. Then:
   - compare it with servo mounting-hole grids on the mating part, using `joint_1` as the reference case;
   - fit a cylinder to the mating part where it has no closed circle;
   - express the result in `base_link` as defined in `robot/ROBOT_SPEC.md`.

The `joint_1` result was reproduced. The `Base` circle (r = 46.000 mm) and the `Eje Central` circle (r = 49.000 mm) meet on file plane Y = 93.1076 mm. Their axes are 1.6e-6 mm apart, with radial error < 8e-6 mm.

## Joint table

All coordinates are in `base_link` (mm), with the arm in the STL pose and `joint_1` = 0. Axis directions are lines; the positive rotation sense is **TBD**.

| Joint ID | Parent | Child | Joint type | Axis (`base_link`) | Pivot (`base_link`, mm) | Servo | Status | Confidence | Evidence |
|----------|--------|-------|------------|--------------------|-------------------------|-------|--------|------------|----------|
| `joint_1` (base yaw) | `Base` | `Eje Central` | revolute | (0, 0, 1) | (0, 0, 0) | Servo body in `Base` (inferred from hole grid). Model **UNKNOWN**. | **VERIFIED** | High | `Base` r = 46 and `Eje Central` r = 49 circles coaxial (< 0.000001 mm). `Eje Central` horn seat r = 12.5 on the same axis. `Base` 48 × 10 mm hole grid puts the axis 10.250 mm along and 0.000 mm across its centerline. |
| shoulder (`joint_2` candidate) | `Eje Central` | `Antebrazo` | revolute | (−0.000506, −1.000000, 0.000000) | (−13.748, −12.536, 70.453) | Servo body in `Eje Central`. Model **UNKNOWN**. | **OBSERVED** | Medium-high | `Antebrazo` lower end has r = 16, 12.5, 3.75 circles on one axis (spread 0.0005 mm) and 2 × r = 1.5 horn-screw holes at ±7.25 mm. That is the same horn pattern as `joint_1`. The `Eje Central` 48 × 10 mm grid puts the axis 10.249 mm along and **0.251 mm** across. `Eje Central` has no circle on this axis. |
| elbow (`joint_3` candidate) | `Antebrazo` | `Brazo` | revolute | (−0.000506, −1.000000, 0.000000) | (−9.650, −12.538, 190.383) | Servo body in `Brazo`. Model **UNKNOWN**. | **OBSERVED** | Medium-high | `Antebrazo` upper end has the same circle set and horn pattern. The `Brazo` 48 × 10 mm grid puts the axis 10.250 mm along and **0.250 mm** across. `Brazo` has no circle on this axis. |
| wrist roll (`joint_4` candidate) | `Brazo` | `Muneca` | revolute | toward wrist (−0.977829, 0.000495, 0.209406) | Passes within 0.050 mm of the elbow pivot. `Muneca` horn plate is 92.600 mm from the elbow along this axis. | Servo body in `Brazo`, clipped by `Seguro de servomotor`. Two-hole 27.6 mm pattern. Model **UNKNOWN**. | **OBSERVED** | Medium | `Muneca` r = 19.0088 rim and r = 2.5 horn hole coaxial (0.000001 mm), with 2 × r = 1.3 at ±4.5 mm. The `Brazo` tube is not a true cylinder. Fits over 15 near-surface vertex windows put its axis 0.03–0.16 mm and 0.01–0.05° from that line (RMS 0.02–0.06 mm). `Brazo` 2 mm pin holes lie in a plane through the axis (≤ 0.044 mm). |
| gripper actuation | `Base de la garra` | `Engranaje2` (driven) → `Engranaje1`, `Barra1/2`, `Pinza1/2` | revolute input + passive linkage | Pin direction in the gripper's own flat layout. Not placed on the arm. | Not placed on the arm | Driven gear on a servo shaft. Two-hole 27.6 mm pattern. Model **UNKNOWN**. | **OBSERVED** (internal); mount **UNKNOWN** | Medium | Linkage pins coaxial across parts (< 0.00001 mm). `Engranaje2` has an r = 2.4 bore and 2 × r = 1.3 at ±4.45 mm with no matching base hole. Its axis lies on the 27.6 mm hole-pair line, 5.000 mm from the midpoint. |
| wrist pitch (`joint_5` candidate, added 2026-12-16) | `Muneca` | gripper sub-assembly (`Base de la garra` + linkage) | revolute | (−0.002320, −0.999961, −0.008468): 89.99998° from the wrist roll, 0.50° from the shoulder in the STL pose | (−127.587, −12.479, 215.589): on the wrist-roll axis (0.000003 mm), 120.600 mm from the elbow. The `Muneca` r = 19 boss is centred there within 0.008 mm; the 110.6 mm spot is rejected. | Servo body on `Muneca` (27.6 mm pair), horn on `Base de la garra`. SG90 (user); MG90S in the creator video. | **OBSERVED** | Medium | The `Muneca` 2 × r = 1.0 pair is 27.600 mm apart; its hole axis is perpendicular to the roll and the pair line is parallel to it. `Base de la garra` has an r = 2.5 horn hole with 2 × r = 1.3 at ±4.5 mm, the same horn pattern as the wrist-roll seat. The creator video says a servo is "screwed to the wrist" and the claw is inserted "into the wrist". The gripper's angle about this axis is **UNKNOWN**. |
| `joint_6` | — | — | — | — | — | — | **UNKNOWN** | — | No mesh or feature supports a sixth arm joint. The creator's sixth servo is the gripper. It probably does not exist on this arm. |

The shoulder pivot point is taken where the arm's mid-plane crosses the shoulder axis (`base_link` Y = −12.54). The shoulder point nearest the `joint_1` axis is (−13.741, 0.007, 70.453). Any point on the line is a valid revolute origin. The choice is a Phase 2 convention.

### Candidate link mapping

| Reserved name | Candidate mesh(es) | Status |
|---------------|--------------------|--------|
| `base_link` | `Base`, `Tapa Base`, `Pata1` … `Pata5` | **OBSERVED** |
| `link_1` | `Eje Central`, `Tapa Eje` | **VERIFIED** for the `joint_1` axis; cover attachment **OBSERVED** |
| `link_2` | `Antebrazo` | **OBSERVED** |
| `link_3` | `Brazo`, `Seguro de servomotor` | **OBSERVED** |
| `link_4` | `Muneca` | **OBSERVED** |
| `link_5` | gripper sub-assembly: `Base de la garra`, `Tapa garra`, linkage | **OBSERVED** (mount angle **UNKNOWN**) |
| `link_6` | none | **UNKNOWN** |
| `tool0` | between the fingers; offset **TBD** | **TBD** |

Reserved names are not reassigned by this report. Adopting this mapping, or dropping `joint_6`, needs your decision and an ADR.

## Candidate DOF count

| Count | Value | Basis |
|-------|-------|-------|
| Candidate actuated DOF | 6 | 5 arm revolute (`joint_1`, shoulder, elbow, wrist roll, wrist pitch) + 1 gripper input. This matches the six servos in the creator video. |
| Verified actuated DOF | 1 | `joint_1` only |
| Passive joints in gripper | 6 pin joints + 1 gear mesh | Not independent DOF; they form a 1-DOF linkage |
| Arm DOF from CAD mates | **UNKNOWN** | Onshape not read |
| Physical DOF | **UNKNOWN** | Not inspected |

Duplicate and decorative parts are not counted. The five legs, two covers, and the servo clip are fixed parts.

## Joint geometry

### Axis lines in the file frame (mm)

| Axis | Point on line | Direction | Circles used | Center spread |
|------|---------------|-----------|--------------|---------------|
| `joint_1` | (40.779254, ·, 92.879565) | (0, 1, 0) | `Eje Central` r = 3.5, 4.75, 12.5 ×2, 49 | 0.0000005 mm |
| shoulder | (27.0315, 163.5608, 105.4159) | (−0.000506, 0, 1.000000) | `Antebrazo` r = 3.75, 12.5 ×2, 16 ×2 | 0.0005 mm |
| elbow | (31.1296, 283.4908, 105.4180) | (−0.000506, 0, 1.000000) | `Antebrazo` r = 3.75, 12.5 ×2, 16 ×2 | 0.0005 mm |
| wrist roll | (−57.2281, 302.3616, 105.3733) | (0.977829, −0.209406, 0.000495) | `Muneca` r = 2.5, 19.0088 | 0.000001 mm |

`base_link` mapping: X = file X; Y = −file Z; Z = file Y; origin at file (40.779253, 93.1076, 92.879566) mm.

### Pose-independent relations (OBSERVED)

These values do not depend on the STL pose of joints 2–4. They are the numbers a later kinematic model needs.

| Relation | Value | Angle |
|----------|-------|-------|
| `joint_1` vs shoulder | Common normal 13.741 mm. Shoulder axis 70.453 mm above the `base_link` origin. | 90.0000° (1.570796 rad) |
| shoulder vs elbow | Parallel. 120.000 mm apart. | 0.0000° |
| elbow vs wrist roll | Lines pass 0.050 mm apart; they nearly intersect. | 90.0000° (1.570796 rad) |
| `joint_1` axis to arm mid-plane, measured along the shoulder axis | 12.543 mm | — |
| Elbow to `Muneca` horn plate along wrist roll | 92.600 mm (plate far face 95.600 mm) | — |
| Elbow to `Muneca` rim facing `Brazo` | 88.100 mm | — |
| Elbow to far end of `Muneca` mesh | 139.597 mm (mesh extent, not a tool point) | — |
| Shoulder/elbow axis tilt about `base_link` Z | 0.0290° (0.000506 rad) | — |

The 0.0290° tilt is a small rotation of the whole upper arm about the `joint_1` axis in this STL pose.

### STL-pose configuration (not a home definition)

| Quantity | Value |
|----------|-------|
| Shoulder → elbow vector in `base_link` | (4.098, −0.002, 119.930) mm |
| `Antebrazo` lean from vertical, toward +X | 1.9571° (0.034158 rad) |
| Wrist roll axis, toward wrist, elevation above horizontal | 12.0875° (0.210966 rad), pointing toward −X |
| Angle between `Antebrazo` and `Brazo` directions | 79.8695° (1.393986 rad) |
| Elbow pivot → `Muneca` horn plate in `base_link` | (−90.547, 0.046, 19.391) mm |

Parent and child link frames for the URDF are not defined here. Choosing them is a Phase 2 convention. Home angles for joints 2–4 are **TBD**. Using the STL pose as zero would be a definition, not a measurement.

## Link dimensions

Kinematic length means axis-to-axis. Mesh extent means the bounding box of the part in a frame aligned with its joint axes.

| Link | Kinematic length | Mesh extent in link frame (mm) | Frame used | Status |
|------|------------------|---------------------------------|------------|--------|
| `Eje Central` (`link_1`) | `joint_1` → shoulder: 70.453 up, 13.741 across, 12.543 along the shoulder axis | 98.000 × 98.000 × 94.775 | `base_link` axes | **OBSERVED** |
| `Antebrazo` (`link_2`) | 120.000 shoulder → elbow | 162.000 × 45.259 × 27.500 | x: shoulder→elbow, z: shoulder axis | **OBSERVED**. 162.000 = 120.000 + 2 × 21.000 boss radius. |
| `Brazo` (`link_3`) | Elbow → wrist roll: 0.050 offset. Elbow → `Muneca` horn plate: 92.600 | 110.748 × 42.654 × 38.002 | x: wrist roll toward wrist, z: elbow axis | **OBSERVED** |
| `Muneca` (`link_4`) | Wrist roll → tool: **TBD** | 51.497 × 38.131 × 38.017 | Same as `Brazo` | **OBSERVED** extent; tool length **TBD** |

### Mounting features

| Part | Feature | Geometry |
|------|---------|----------|
| `Base` | Servo hole grid for `joint_1` | 4 × r = 1.5 mm, 48.000 × 10.000 mm |
| `Eje Central` | Horn seat on `joint_1` | r = 12.5 recess (8.1 mm deep), r = 4.75 and r = 3.5 center holes, 2 × r = 1.5 at ±7.25 mm |
| `Eje Central` | Shoulder servo hole grid | 4 × r = 1.3 mm, 48.000 × 10.000 mm, holes along the shoulder axis |
| `Eje Central` | `Tapa Eje` screws | 2 × r = 1.5 mm |
| `Antebrazo` | Horn seat, each end | r = 16 boss face, r = 12.5 recess, r = 3.75 center, 2 × r = 1.5 at ±7.25 mm along the link |
| `Brazo` | Elbow servo hole grid | 4 × r = 1.3 mm, 48.000 × 10.000 mm |
| `Brazo` | Wrist servo / clip holes | r = 1.0 mm, parallel to wrist roll. Radial stations −19.100, +8.500, +15.700 mm. −19.1 / +8.5 are 27.600 mm apart. |
| `Muneca` | Wrist horn pattern | r = 2.5 center, 2 × r = 1.3 at ±4.5 mm, 3.0 mm plate |
| `Muneca` | Candidate gripper interface | 2 × r = 1.0 mm, 27.600 mm apart, perpendicular to the wrist roll |
| `Base de la garra` | Candidate wrist interface | 2 × r = 1.0 mm, 27.600 mm apart, parallel to the gripper pins |
| `Base de la garra` / `Tapa garra` | Lid screws | Hole pair 23.268 mm apart on both parts |

## Existing mates

**UNKNOWN.** Onshape was not readable, and STL files carry no mates.

## Missing assembly mates

If `Assembly 1` has no mates, every joint above is missing one. If it has mates, they have not been compared with this analysis. A proposed mate set, which needs your approval before any change to the document, is in [PROPOSED_ASSEMBLY_MATES.md](PROPOSED_ASSEMBLY_MATES.md).

## Mechanical constraints

| Constraint | Status | Notes |
|------------|--------|-------|
| Joint limits (all joints) | **UNKNOWN** | One posed STL contains no travel. MG995 advertised range is not used as a joint limit. |
| Mate limits | **UNKNOWN** | Onshape not read. |
| Servo class at `joint_1`, shoulder, elbow | **OBSERVED** pattern only | Same four-hole 48.000 × 10.000 mm grid, with the shaft 10.25 mm from the grid center. Whether this grid matches an MG995 must be checked on the physical servo. |
| Servo class at wrist roll and gripper | **OBSERVED** pattern only | Two-hole 27.600 mm pattern, a different layout from the 48 × 10 mm grid. The shaft sits 5.00 mm from the midpoint (gripper) and 5.30 mm (wrist). That 0.30 mm difference is unexplained. If every servo is supposed to be an MG995, these two pockets disagree with that. |
| Component interference | **UNKNOWN** | Not computed. Four main meshes have non-manifold edges. One open question: the `Muneca` rim (r = 19.009 mm) and the `Brazo` tube (fit r ≈ 18.96–19.04 mm) overlap by 1.65 mm along the wrist axis. That could be a sleeve fit or an interference. |
| Collisions over the joint range | **UNKNOWN** | Needs limits and a swept-volume or Onshape interference check. |
| Gripper opening geometry | **OBSERVED** link lengths; range **UNKNOWN** | Gear centers 20.093 mm apart. Each side: ground link 21.109, gear arm 34.624, finger coupler 19.617, bar 29.815 mm (both sides equal within 0.000002 mm). Not a parallelogram, so fingertip motion is not pure translation. Opening range needs gear tooth count, servo travel, and collision limits. |
| Gripper fit to the RJ45 task | **UNKNOWN** | The project plans a custom RJ45 gripper. These parts are the original jaw gripper. |

## Validation (Task 10)

| Check | Result |
|-------|--------|
| 1. STL vs Onshape measurements | **Not performed.** No Onshape access. |
| 2. Assembly hierarchy vs physical robot | **Not performed.** Needs your inspection. |
| 3. Candidate joints vs moving components | Consistent. Four moving arm bodies (`Eje Central`, `Antebrazo`, `Brazo`, `Muneca`) ↔ four revolute candidates. Gripper parts form one actuated linkage. |
| 4. Joint axes vs servo mounting | `joint_1`: 0.000 mm across the servo grid centerline. Shoulder and elbow: 0.25 mm across. Wrist and gripper: 5.30 vs 5.00 mm shaft offset on the 27.6 mm pattern. The 0.25 mm and 0.30 mm discrepancies are why joints 2–4 stay **OBSERVED**. |
| 5. Link dimensions vs CAD model | STL only. `Antebrazo` length 162.000 = 120.000 + 2 × 21.000 is self-consistent. |
| Reproducibility | Same JSON from both STL copies. |

CAD consistency does not validate the physical robot.

## Relation to earlier notes

The 2026-10-02 cylinder search recorded `Brazo` and `Muneca` centerlines as about 2.1 mm apart and 1.5° from parallel. This analysis uses different features (the `Muneca` rim plus a `Brazo` tube fit) and finds 0.03–0.16 mm and 0.01–0.05° across 15 near-surface vertex windows. The script's default window gives 0.049 mm and 0.028°. Wider windows that include other `Brazo` surfaces drift up to 0.62 mm and 0.25°. The earlier entry stays in the ledger as historical. This report is the newer reference.

### Wrist tube fit sensitivity

| Vertex window (radius band around the wrist axis) | Fits | Axis offset | Axis angle | Fit radius | RMS |
|---------------------------------------------------|------|-------------|------------|------------|-----|
| 18.85–19.15, 18.90–19.10, 18.95–19.06 mm | 15 | 0.027–0.164 mm | 0.008–0.051° | 18.958–19.035 mm | 0.018–0.058 mm |
| 18.70–19.20 mm | 5 | 0.073–0.279 mm | 0.062–0.098° | 18.888–19.045 mm | 0.081–0.108 mm |
| 18.00–19.20 mm (includes other surfaces) | 5 | 0.113–0.615 mm | 0.169–0.245° | 18.537–19.030 mm | 0.227–0.327 mm |

Each band was combined with five axial ranges along the axis: 0.5–106, 10–100, 20–90, 0.5–60, and 50–106 mm. The wrist roll axis itself comes from `Muneca` circles, not from this fit. The fit only tests whether `Brazo` agrees with it.

The earlier "about 21 mm" note on `Eje Central` vs `Antebrazo` compared a horn cylinder with the long axis of `Antebrazo`. The `Antebrazo` bosses have a 21.000 mm outer radius. The shoulder axis is 13.741 mm from the `joint_1` axis.

## Unknown information

- Every Onshape-side fact in Task 1.
- Joint limits, velocity, effort, and positive rotation sense for every joint.
- Home angles for joints 2–4.
- Servo models at each joint, and how far each horn is from the seat.
- Masses and inertias. Mesh volumes are listed in [COMPONENT_INVENTORY.md](COMPONENT_INVENTORY.md). Density and infill are unknown.
- How the gripper or a future RJ45 tool mounts on `Muneca`, and therefore `tool0`.
- Interference and collision envelopes.
- Physical backlash, compliance, and print tolerances.

## Required user actions

1. **Onshape access, choose one.** Export `Assembly 1` as STEP with mates intact, and send the file path. Or run this read-only check yourself in Onshape: open `Assembly 1`, look at the Mates list, and report whether any Revolute or Fastened mates exist. Do not share passwords, cookies, or API secrets.
2. **Onshape frame check.** In `Part Studio 1`, measure the `Base` top circle center. If the import rotated file +Y to Onshape +Z, it should read (40.779, −92.880, 93.108) mm or similar. Report what Onshape shows so the two frames can be reconciled.
3. **Physical servo check.** *Closed 2026-12-16.* MG995 at base, shoulder, and elbow; SG90 at wrist roll, wrist pitch, and gripper (user statement).
4. **Acceptance rule decision.** *Closed 2026-12-16.* Servo-geometry rule adopted (ADR 0002).
5. **Joint count decision.** *Closed 2026-12-16.* Wrist pitch is `joint_5`. `joint_6` is reserved and not encoded (ADR 0002).
6. **Wrist-pitch check.** The shaft side is *closed*: far end, 120.600 mm (user screenshots plus the boss fit). Zero *closed* (2026-12-16): the user confirmed the design-first servo-90° home (claw straight along the forearm); the arm will be assembled to match. See `robot/ROBOT_SPEC.md` → Home pose.
7. **Limits.** Measure the usable travel of each joint on the assembled arm, by hand, with servos unpowered.
8. **Mate plan approval.** Approve, edit, or reject [PROPOSED_ASSEMBLY_MATES.md](PROPOSED_ASSEMBLY_MATES.md) before anything is changed in Onshape.
