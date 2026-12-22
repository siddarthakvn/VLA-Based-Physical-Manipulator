# ADR 0011: Simulation seating repair and MoveIt planner

**Status:** Accepted (2026-12-22), opened with the user's go: "i want both". Phase 9 hardware stays closed.

**Context:**
- Phase 8 is closed. The simulation command path can move the Isaac arm after an accepted insert task. That visual check is not an insertion score.
- The accepted command-path end pose did not reach the recorded seated joint targets. The user observed that the plug is not placed correctly in the socket.
- ADR 0005 remains the insertion success definition. The penetration budget stays 0.1 mm.
- MoveIt is not installed. A package install needs a compatibility report and approval.
- The arm is 5 DoF plus gripper. `joint_6` stays unused.
- Language output must not become PWM, servo ticks, or joint commands.

## Decisions

### 1. Scope

- Simulation only. Isaac Sim 5.1.0 is already installed.
- Two work items, both requested:
  1. Measure why the simulated plug is not seating, then repair that seating under ADR 0005.
  2. Add MoveIt as the coarse planner around that insertion, after install approval.
- Phase 9 hardware, PWM, serial, and physical arm build stay closed.
- Recorded Phase 5, Phase 6, Phase 6-clone, Phase 7, Phase 8, and typed visual-check scores stay unchanged.
- This work does not claim sim-to-real transfer.

### 2. Seating contract

- Success stays ADR 0005: tip depth ≥ 14 mm, `|up|` and `|lateral|` ≤ 0.5 mm, 1 s hold, supervisor clean, penetration ≤ 0.1 mm.
- True Isaac `plug_tip` scores seating. A command-path motion check is not a seating score.
- The first seating run uses the nominal fixture. Oracle scoring is labelled oracle.
- Gravity compensation, when used, is the existing iterative joint bias in `simulation/isaac/gravity_ff.py`.
- Every joint command stays inside the existing 3° step bound and the safety supervisor.
- The recorded files `insertion_trials.json`, Phase 7 set-1 results, and `sim_command_check.json` are not overwritten.

Config written before the first seating run: `robot/reports/data/sim_seating_config.json`.

### 3. MoveIt contract

- MoveIt plans the coarse approach. It does not seat the RJ45 plug and does not replace ADR 0005.
- Planning group is `joint_1` … `joint_5`. Gripper is separate. No `joint_6`.
- A 5 DoF pose goal that cannot meet position plus approach fails closed.
- MoveIt output is a joint trajectory. The safety supervisor still allow / reject / abort before execution.
- `ros2_control` in this slice is mock or simulation execution only. No hardware interface.
- Install waits for approval of `robot/reports/MOVEIT_HUMBLE_COMPATIBILITY.md`.
- ROS stays Humble. Isaac stays in `~/isaacsim-511-env`. MoveIt stays on system ROS Python 3.10.

### 4. Command path after seating repair

spoken or typed text → Whisper if spoken → `language.ground_command` → accept or reject.

- Reject: the simulated arm stays still.
- Accept: planner may move the simulated arm. After seating repair, an accepted insert task uses the repaired seating path.
- Later, after MoveIt is installed and checked, the coarse approach may come from MoveIt. Insertion after pre-insert stays on the seating path.

### 5. Exit

- A written seating measurement exists for the current command path and for the repair attempt.
- MoveIt is either installed after approval and shown to plan a coarse approach, or still waiting on that approval.
- Hardware deployment stays closed. No insertion success is claimed without an ADR 0005 measurement.

## Result

**MEASUREMENT.** Command-path replay failed ADR 0005. Tip stayed outside the jack at depth -0.289 mm. Gravity-biased streaming also failed, tip depth -0.272 mm. Nominal oracle N1 seated: tip after hold `[-0.077, 0.056, 14.997]` mm, penetration 0.00024 mm. Reports: `sim_seating_check.json`, `sim_seating_n1_check.json`. Approved MoveIt packages are installed. Coarse plan home to pre-insert succeeded: 8 waypoints, end error 0.513°. Report: `moveit_coarse_plan_check.json`. That plan is not an insertion score. A later GUI watch accepted `connect the ethernet cable to the port`, executed the MoveIt approach under the 3° bound, then oracle N1 seated: tip after hold `[-0.077, 0.056, 14.997]` mm, penetration 0.00020 mm. Report: `sim_insert_moveit_n1_check.json`. Nominal oracle case. A later live spoken session seated 3 accepted repeats and rejected `Insert the plate into the jack.` as `cable_unspecified`. Report: `live_sim_insert_session.json`. A later perception-aimed nominal check kept M1 and P1b valid, then failed ADR 0005. Supervisor abort at penetration 0.182 mm after 65 probes. Tip `[-0.315, 0.073, 0.024]` mm. Report: `sim_insert_moveit_n1_perception_check.json`. Oracle and perception stay separate. A later near-face diagnosis stopped before N1. Oracle near tip `[-0.003, -0.012, -1.009]` mm. Perception near tip `[-0.185, 0.153, -0.424]` mm, outside the 0.114 mm clearance. Report: `perception_seating_diag.json`. A later perception near-face repair commanded stand-off -1.80 mm. True near tip `[-0.358, 0.044, -1.540]` mm. Lateral 0.044 mm is inside clearance. Up 0.358 mm is outside clearance. N1 searched 856 probes and did not enter. Tip after hold `[1.262, 0.012, -5.726]` mm. ADR 0005 failed. Report: `sim_insert_moveit_n1_perception_repair_check.json`.

## Consequences

- Watching the arm move remains separate from seating success.
- A MoveIt plan in RViz is not an insertion score.
- Hardware later still needs calibration, PWM mapping, and real sensing. That later work is not declared finished by this ADR.
