# Scripts

Read-only analysis utilities. No robot control, servo, or ROS code lives here.

| Script | Purpose | Dependencies |
|--------|---------|--------------|
| `stl_geometry_audit.py` | Per-part bounding boxes, volumes, mesh quality, fitted circular edges, and coaxial circles shared between parts | numpy |
| `stl_joint_candidates.py` | Candidate joint axes, servo-grid offsets, wrist cylinder fit, link extents, and gripper linkage lengths. Run as `python3 scripts/stl_joint_candidates.py <stl_dir>`; it imports the audit module from the same folder. | numpy, `stl_geometry_audit.py` |
| `render_joint_diagram.py` | Teaching figure: renders the STL parts by link with the candidate joint axes. Output: `robot/reports/figures/joint_map.png`. | numpy, Pillow, `stl_joint_candidates.json` |
| `render_gripper_diagram.py` | Teaching figure: labelled view of the gripper sub-assembly. Output: `robot/reports/figures/gripper_explained.png`. | numpy, Pillow, `render_joint_diagram.py` |
| `stl_tool0_and_limits.py` | Places the claw on the `joint_5` horn, computes `tool0`, and sweeps each joint for collisions (inset surface samples inside other parts, or below the table). Run as `python3 scripts/stl_tool0_and_limits.py <stl_dir> --json robot/reports/data/stl_tool0_limits.json` (about 2–3 min). | numpy, `stl_joint_candidates.json` |
| `home_pose_proposal.py` | Proposed servo-90° home pose per joint, re-sweep from home (self-collision vs table), and `home_joint_*.png` figures. Run from `scripts/`: `python3 home_pose_proposal.py ../brazo-robotico-stls --json ../robot/reports/data/home_pose_proposal.json --figdir ../robot/reports/figures` (about 6 min). | numpy, Pillow, `stl_tool0_and_limits.py`, `render_joint_diagram.py` |

The STL scripts never modify the meshes. Their output feeds `robot/reports/`. A candidate axis from these scripts is **OBSERVED** evidence, not a verified joint. The acceptance rule lives in `robot/ROBOT_SPEC.md`.
