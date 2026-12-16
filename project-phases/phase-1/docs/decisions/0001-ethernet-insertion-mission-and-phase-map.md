# ADR 0001 — Ethernet insertion mission, control boundary, and phase map

**Status:** accepted; decisions 4 and 6 amended by [ADR 0002](0002-joint-acceptance-servo-geometry-and-5dof-chain.md)  
**Date:** 2026-12-16  
**Claim labels:** Decisions below are project **FACT**s (what this repository will treat as binding). Capabilities described here are **INTENT** until a phase records a measurement. No joint coordinate in this ADR is a new measurement.

## Context

The repository was bootstrapped as a generic voice-grounded manipulator. `robot/ROBOT_SPEC.md` locks link and joint names and records one measured axis (`joint_1`). The print meshes for the `brazo-robotico` arm are not in git. A 2026-10-02 cylinder search did not verify a shared pin for `joint_2`, `joint_3`, or `joint_4`.

On 2026-12-16 the project objective was set to a voice-guided vision-language-action system that connects an Ethernet RJ45 plug to a named port. The standing phase gate (`.cursor/rules/phase-gate-phase1.mdc`) still forbids URDF, ROS 2 packages, Isaac assets, servo code, and voice pipelines. The older `DEVELOPMENT_ROADMAP.md` still described Phase 0 as current and put MoveIt / Gazebo ahead of the Ethernet-fixture simulation.

## Decision

1. **Mission (INTENT, not a demonstrated behavior).** The system is to take a spoken command, ground a cable and a port, localize an RJ45 plug and a socket, plan a coarse approach, fine-align, insert under a deterministic safety supervisor, and verify or recover. The fixture is unpowered and low-voltage. Live network equipment is not assumed.

2. **Phase map.** Track Phases 0–10 as listed in `DEVELOPMENT_ROADMAP.md`. Phase 1 is the open phase. Phases 2–10 are not open. A phase is open only after `PROJECT_STATUS.md` and the phase-gate rule say so.

3. **Control boundary.** A language model or VLA model must not emit raw PWM, servo ticks, or unvalidated joint commands. A learned action, including a bounded Cartesian delta, must pass deterministic validation, action bounds, workspace and joint limits, a watchdog, and collision or contact checks before any robot interface.

4. **Geometry boundary.** Do not invent joint axes, origins, limits, link lengths, masses, or `tool0`. Reserved names `joint_1` … `joint_6` are not a measured degree-of-freedom count. Do not attach the detached gripper meshes to the wrist. A custom RJ45 gripper is undesigned; wrist compatibility is **UNKNOWN**.

5. **Hardware list is not a BOM.** Raspberry Pi, PCA9685, and MG995 are the intended robot-side stack. They are not locked as the final design. An MG995 PWM command is not a measured joint angle. Joint-position feedback from those servos is not available.

6. **Phase 2 stays closed** until the remaining joint axes that the URDF would encode are measured from original CAD or from a re-export whose bores meet the `joint_1` circle tolerance (center agreement under 0.000001 mm, max radial error under 0.00001 mm), and the phase gate is revised. Limits, mass, and `tool0` stay **TBD** until measured or explicitly deferred by a later decision.

## Alternatives considered

- **Start URDF, ROS 2 packages, Isaac, perception, or voice now** with placeholder kinematics. Rejected. That crosses the Phase 1 gate and would publish invented geometry.
- **Keep the Phase 0–7 roadmap** (MoveIt/Gazebo before Isaac, voice before insertion RL). Rejected. It marked the wrong current phase and did not match the Ethernet insertion sequence.
- **Treat six reserved joint names as a measured 6-DOF arm.** Rejected. Only `joint_1` is a measurement on the current meshes.

## Consequences

- Software work in Phase 1 is specification, evidence, and environment facts. Motion, perception, RL, and voice code wait.
- The physical blocker is unchanged: CAD joint axes, or a re-export with true circular bores, plus later limits, mass, and tool geometry. Those measurements are user work.
- Papers and notes that still say "6-DOF" or cite the old phase numbers are not rewritten by this ADR. They must not be read as a measured DOF count. The roadmap keeps a short map from the old numbers to the new ones.
