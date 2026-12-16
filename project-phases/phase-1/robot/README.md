# Robot (digital specification)

Phase 1 source of truth: [ROBOT_SPEC.md](ROBOT_SPEC.md).

Locked: link and joint names, the frame tree, and the measured `joint_1` axis. Shoulder, elbow, and wrist-roll axes are **OBSERVED** candidates from the STL files, not verified. Limits, mass, and `tool0` are **TBD**. The physical degree-of-freedom count is unknown.

| Path | Content |
|------|---------|
| `reports/ASSEMBLY_JOINT_ANALYSIS.md` | Joint candidates, evidence, unknowns, and required user actions |
| `reports/COMPONENT_INVENTORY.md` | Per-part measurements, classification, and hierarchy |
| `reports/PROPOSED_ASSEMBLY_MATES.md` | Onshape mate plan. Not applied; needs approval. |
| `reports/data/*.json` | Script output behind those reports |

The 21 `brazo-robotico` STL files are not in git. On this machine they are at `/home/kvn/Downloads/brazo-robotico-stls/`. Do not invent joint coordinates from them, and do not treat the detached gripper meshes as a wrist-mounted RJ45 tool.

URDF and ROS 2 description packages belong to Phase 2, which is not open. See [ADR 0001](../docs/decisions/0001-ethernet-insertion-mission-and-phase-map.md).
