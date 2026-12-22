# Simulation

Phase 3: Isaac Sim 5.1.0 robot and unpowered RJ45 fixture. Scripts run with the Isaac Sim Python environment `~/isaacsim-511-env` (Python 3.11), headless unless stated.

| Script | Purpose |
|--------|---------|
| `isaac/import_robot.py` | Imports the expanded URDF (`xacro ... > /tmp/rj45_arm.urdf`) to `isaac/usd/rj45_arm.usd`. Fixes the importer's mimic joints (finite limits, reference joint, gearing), gives massless frame links 1e-5 kg (PhysX otherwise assigns 1 kg), and sets force drives capped at servo stall torque with critical damping. Writes `robot/reports/data/isaac_import_check.json`. |
| `isaac/check_articulation.py` | Gravity off: random arm poses and gripper openings in the simulator vs the URDF FK. Writes `robot/reports/data/isaac_articulation_check.json`. |
| `isaac/check_drives.py` | Gravity on: hold at home and at the worst gravity pose, plus joint_2 and gripper steps. Writes `robot/reports/data/isaac_drive_check.json`. |
| `isaac/build_scene.py` | Table, unpowered RJ45 jack in a wall plate, and the plug + cable stub held on `tool0` → `isaac/usd/rj45_scene.usd`. Adds `plug_tip` and `rj45_port` frames; checks the clearance along the IK insertion path (kinematic). Needs `scripts/rj45_fixture_design.py` output. Writes `robot/reports/data/isaac_scene_check.json`. |

```bash
~/isaacsim-511-env/bin/python simulation/isaac/import_robot.py /tmp/rj45_arm.urdf
~/isaacsim-511-env/bin/python simulation/isaac/check_articulation.py /tmp/rj45_arm.urdf
~/isaacsim-511-env/bin/python simulation/isaac/check_drives.py
python3 scripts/rj45_fixture_design.py /tmp/rj45_arm.urdf        # ~11 min; --reuse-grid to re-select only
~/isaacsim-511-env/bin/python simulation/isaac/build_scene.py /tmp/rj45_arm.urdf
~/isaacsim-511-env/bin/python simulation/isaac/check_fixture_poses.py
~/isaacsim-511-env/bin/python simulation/isaac/check_camera.py
```

`check_fixture_poses.py` drives to the IK pre-insert and seated poses with gravity on and off, and records `plug_tip` in the port frame. `check_camera.py` renders the gripper-mounted IMX219 camera (on `link_5`; pinhole, 640 × 480, 77° diagonal **ASSUMPTION**) at the pre-insert and seated poses. It checks that the port and plug are in view and not occluded, records GPU memory, and writes a kinematic insertion replay GIF (IK poses set directly, gravity off; not a controller). `scripts/render_camera_mount.py` draws the dimensioned mount side view.

`isaac/check_contacts.py /tmp/rj45_arm.urdf`: contact sanity with the simulated drives — seated hold under gravity, a push along the aligned line, and a 2 mm miss. It reports penetration, final `plug_tip` and position wobble → `robot/reports/data/isaac_contact_check.json`.

### Phase 4

`isaac/calibrate_camera.py <urdf>`: calibrates the gripper camera in simulation in two stages:
1. lens intrinsics off the arm (free camera with the same optics);
2. hand-eye on the arm (Park, then a joint refinement).

Both are compared with the true simulated values; held-out views check the board pose in `base_link`. It writes `robot/reports/data/camera_calibration_sim.json`, with images in `isaac/output/calibration/` (gitignored). It takes about 30 s.

`isaac/generate_dataset.py <urdf> [--preview]`: randomized gripper-camera images, with labels for the true poses and 2D keypoint visibility. Randomized: jack pose, grip offset, camera-mount residual, lighting and colours; about 8 % of images have no jack.
- Output goes to `isaac/output/dataset/{train,val,test}/` (gitignored), with a summary in `robot/reports/data/dataset_summary.json`.
- The full run takes about 6 min; `--preview` renders 13 annotated views.

Socket localization (`perception/`, plain Python in the same environment, no Kit):
- `~/isaacsim-511-env/bin/python perception/keypoint_net.py train [port|plug]` trains M3 (jack) or P1b (held plug), each about 9 min on the GPU. Weights go in `isaac/output/models/` (gitignored).
- `~/isaacsim-511-env/bin/python perception/evaluate_plug.py --split val|test` scores the held-plug localizers and the plug tip in the jack frame, and writes `robot/reports/data/plug_eval_<split>.json`.
- `~/isaacsim-511-env/bin/python perception/evaluate.py --split val|test` scores the prior, M1, M2 and M3 against the true poses and writes `robot/reports/data/localization_eval_<split>.json`. Use `val` for development; `test` is for final numbers.

Background shells have a private `/tmp`, so expand the URDF into the repo for those runs: `xacro ... > simulation/isaac/output/rj45_arm.urdf`.

`isaac/replay_insertion.py` runs in the GUI Script Editor with `rj45_scene.usd` open:

```python
exec(open("/home/kvn/Documents/voice-grounded-physical-ai-arm/simulation/isaac/replay_insertion.py").read())
```

It sets the joint positions directly every physics step along the IK path (home → pre-insert in 3 s, a 1 s hold, a 6 s straight insertion) with gravity off, and restores gravity on Stop. This is a kinematic replay, not a controller. Tested headless: the plug tip reaches 15.0 mm deep, within 0.02 mm laterally.

Kit exits with code 0 even when the script raises, so check the JSON output or the log for `Traceback`.

`isaac/usd/` is gitignored: it contains the kit meshes.

### Phase 5

`isaac/gravity_ff.py`: iterative joint-bias helper for the Phase 3 PD drives (no gravity torque term).

`isaac/check_gravity_ff.py <urdf>`: measures uncompensated sag, compensated free holds along the approach, and a slow stream with and without bias. Writes `robot/reports/data/gravity_ff_check.json` and `robot/reports/figures/gravity_ff.png`. About 30 s.

`isaac/safety_supervisor.py`: ADR 0005 joint, step, workspace and penetration checks. Returns allow / reject / abort.

`isaac/check_coarse_approach.py <urdf>`: home → design pre-insert under gravity with bias, then optionally correct from M1. Three cases (nominal open-loop, displaced open-loop, displaced + perception). Writes `robot/reports/data/coarse_approach_check.json` and `robot/reports/figures/coarse_approach_*.png`. About 35 s.

`isaac/check_near_face.py <urdf>`: oracle-pose near-face comparison of N1 search and N2 soft compliance on the written offsets. Writes `robot/reports/data/near_face_check.json`. The scored run took about 59 min. `--smoke` runs the aligned pair only.

`isaac/check_insertion_trials.py <urdf>`: frozen randomized trials (config `robot/reports/data/insertion_trial_config.json`) with M1+P1b in the loop and N1 near-face. True `plug_tip` scores ADR 0005 only. Writes `robot/reports/data/insertion_trials.json` (incremental `complete` flag). `--smoke` runs trial 0 only. The scored eight-trial run took about 88 min.

### Phase 6

`isaac/check_isaaclab_smoke.py`: headless Isaac Lab launch on a blank stage, 8 physics steps, GPU memory. Writes `robot/reports/data/isaaclab_smoke.json`. Does not train.

`isaac/check_near_face_reach.py <urdf>`: model-only IK check of near-face Cartesian deltas and approach tilts. Writes `robot/reports/data/near_face_reach.json`.

`isaac/check_lab_scene.py`: loads the Phase 3/4 scene in Isaac Lab, deactivates the scene's extra physics prim, and commands `joint_2` by 1°. Writes `robot/reports/data/lab_scene_load.json`.

`isaac/insert_env.py`: oracle near-face DirectRLEnv. Action is three bounded port-frame deltas. The Phase 5 supervisor gates every joint command. USD plug xforms did not follow physics in this Lab load, so the tip is taken from the simulated `tool0` body plus the cached plug offset.

`isaac/check_insert_env.py`: scripted +depth smoke of that env. Writes `robot/reports/data/insert_env_smoke.json`.

`isaac/train_insertion.py`: short `rsl_rl` PPO run. Writes a checkpoint under `isaac/output/rl/` (gitignored) and `robot/reports/data/insert_train_v0.json`.

`isaac/eval_insertion.py`: scores a saved checkpoint with ADR 0005 on oracle aligned episodes. `--run insert_oracle_v2` evaluates that run. Writes `robot/reports/data/insert_eval_v0.json`, `insert_eval_v1.json`, or `insert_eval_v2.json`.

`isaac/check_insert_depth.py`: scripted oracle depth push from the aligned start. Writes `robot/reports/data/insert_depth_oracle.json`. Config for the longer run: `robot/reports/data/insert_oracle_v1_config.json`.

`isaac/diagnose_policy_actions.py`: logs one aligned episode of v1 actions. Writes `robot/reports/data/insert_policy_actions_v1.json`.

`isaac/train_insert_bc.py`: behavior clone of scripted action `[0, 0, 1]` for `insert_oracle_v2`. Config: `robot/reports/data/insert_oracle_v2_config.json`. Writes `robot/reports/data/insert_train_v2.json`. Success is scored afterward by `eval_insertion.py`.

`isaac/eval_insert_offsets.py`: scores `insert_oracle_v2` and scripted depth on the frozen offset list in `robot/reports/data/insert_oracle_v3_offset_config.json`. Writes `robot/reports/data/insert_eval_v2_offsets.json`.

`isaac/check_insert_correct.py`: scripted oracle correct-then-insert on that same list. Config: `robot/reports/data/insert_oracle_v3_correct_config.json`. Writes `robot/reports/data/insert_correct_oracle.json`.

`isaac/train_insert_correct_bc.py`: clones that teacher for `insert_oracle_v3`. Writes `robot/reports/data/insert_train_v3.json`.

`isaac/eval_insert_v3.py`: scores `insert_oracle_v3` on the frozen offsets. Writes `robot/reports/data/insert_eval_v3_offsets.json`.

`isaac/train_insert_v4.py`: same clone with the v4 max-error stop. Writes `robot/reports/data/insert_train_v4.json`. `eval_insert_v4.py` scores that checkpoint only if the stop was met.

`isaac/check_insert_teacher_v8.py`: outside-only one-shot oracle teacher. Writes `robot/reports/data/insert_teacher_v8.json`.

`isaac/train_insert_v8.py`: clones that teacher. Writes `robot/reports/data/insert_train_v8.json`. `eval_insert_v8.py` scores the checkpoint only if the written stop was met.

`isaac/train_insert_v9.py`: clones the same teacher and weights every correction sample. Writes `robot/reports/data/insert_train_v9.json`. `eval_insert_v9.py` scores the checkpoint only if the written stop was met.

`isaac/train_insert_v10.py`: clones the same teacher and weights corrections and episode starts. Writes `robot/reports/data/insert_train_v10.json`. `eval_insert_v10.py` later scored that checkpoint **0 / 6** (`insert_eval_v10_offsets.json`).

`isaac/train_insert_v11.py`: DAgger clone of the v8 teacher. Writes `robot/reports/data/insert_train_v11.json`. `eval_insert_v11.py` scores the final checkpoint. Measured frozen-offset score **3 / 6** (`insert_eval_v11_offsets.json`).

`isaac/train_insert_v12.py`: same DAgger procedure, saving `model_round_0.pt` through `model_round_3.pt`. Writes `robot/reports/data/insert_train_v12.json`. `eval_insert_v12.py` scores every saved round. Measured scores **5 / 6**, **4 / 6**, **2 / 6**, **3 / 6** (`insert_eval_v12_offsets.json`). Best learned checkpoint: `simulation/isaac/output/rl/insert_oracle_v12/model_round_0.pt`.

`isaac/train_insert_v13.py`: teacher-only clone with start repeats 64. `eval_insert_v13.py` measured **1 / 6** (`insert_eval_v13_offsets.json`).

`isaac/train_insert_v14.py`: fine-tune of the v12 round-0 checkpoint. `eval_insert_v14.py` measured **1 / 6** (`insert_eval_v14_offsets.json`).

`isaac/diagnose_insert_aligned.py` and `isaac/diagnose_teacher_aligned.py`: aligned path logs. They are not new frozen-offset scores.

`isaac/eval_insert_policy_perception.py`: perceived approach, then the learned policy. Config written first: `robot/reports/data/insert_policy_perception_config.json`. Measured **0 / 8** (`insert_policy_perception.json`).

`isaac/view_insert_policy.py`: Isaac Lab GUI playback of `insert_oracle_v12` round 0. Visual only. Writes `robot/reports/data/insert_policy_view.json`.

### Phase 6-clone

`isaac/insert_env_parallel.py`: parallel copies of the near-face insertion scene. The recorded Phase 6 env stays in `insert_env.py`.

`isaac/check_phase6_clone_vram.py --num-envs N`: headless VRAM smoke for one count. Writes `robot/reports/data/phase6_clone_vram_N.json`.

`isaac/train_phase6_clone.py`: PPO from `robot/reports/data/phase6_clone_train_config.json`. Writes `robot/reports/data/phase6_clone_train.json`.

`isaac/eval_phase6_clone_offsets.py`: frozen Phase 6 offsets. Measured **0 / 6** (`phase6_clone_eval_offsets.json`).

`isaac/eval_phase6_clone_set1.py`: frozen set-1, oracle aiming. Measured **0 / 16** (`phase6_clone_eval_set1.json`). Not a perception score. The checkpoint was not kept.

### Phase 7

`isaac/freeze_phase7_set1.py`: writes the frozen set-1 trial list `robot/reports/data/phase7_set1_config.json` from seed `20261220`. No simulator and no insertion score. The script refuses to overwrite an existing list.

### Simulation command path

`isaac/view_sim_commands.py`: typed frozen commands in the Isaac Sim window. Measured **8 / 8** (`robot/reports/data/sim_command_check.json`). The script refuses to overwrite that report.

`isaac/live_sim_speech.py`: live spoken loop. The microphone stays on. OpenAI Whisper transcribes each utterance. An accepted insert task returns the arm home if needed, follows the MoveIt coarse plan under the 3° bound and safety supervisor, then runs oracle N1 seating. A rejection leaves the arm still. The same accepted command may be spoken more than once. Speech captured while the arm is moving is ignored. Local WAVs go to `isaac/output/live_speech_insert/` (gitignored). Config: `robot/reports/data/live_sim_insert_config.json`. Not a Phase 8 rescore.

### Simulation seating and MoveIt planner

`isaac/check_sim_seating.py`: command-path and gravity-stream seating diagnostic. Writes `robot/reports/data/sim_seating_check.json` and refuses overwrite.

Nominal oracle N1 seating used `isaac/check_near_face.py`. Report: `robot/reports/data/sim_seating_n1_check.json`.

MoveIt coarse plan check is `scripts/check_moveit_coarse_plan.py`, on system ROS Python 3.10. Plan only. Report: `robot/reports/data/moveit_coarse_plan_check.json`.

Accepted-insert watch: `scripts/plan_moveit_insert_approach.py` writes `robot/reports/data/sim_insert_moveit_plan.json`. Then `isaac/check_near_face.py` with `--gui --command --plan --report` grounds the text, executes the plan under the 3° bound and the safety supervisor, and runs oracle N1. Report: `robot/reports/data/sim_insert_moveit_n1_check.json`.

Perception-aimed seating: `isaac/check_perception_seating.py` follows the same MoveIt plan, then aims N1 from M1 and same-image P1b. True `plug_tip` scores ADR 0005. Config: `robot/reports/data/sim_insert_moveit_n1_perception_config.json`. Measured failure: supervisor abort at penetration 0.182 mm. Report: `robot/reports/data/sim_insert_moveit_n1_perception_check.json`. Oracle seating stays a separate record.

Near-face diagnosis: `isaac/check_perception_seating_diag.py` runs oracle aiming and perception aiming to the near-face pose and stops before N1. Config: `robot/reports/data/perception_seating_diag_config.json`. Report: `robot/reports/data/perception_seating_diag.json`. Not an insertion score.

Perception near-face repair: `isaac/check_perception_seating_repair.py` holds a conservative camera stand-off, re-aims from a near M1+P1b look, then runs N1. Config: `robot/reports/data/sim_insert_moveit_n1_perception_repair_config.json`. Measured failure: ADR 0005 after 856 probes, `entered` False. Report: `robot/reports/data/sim_insert_moveit_n1_perception_repair_check.json`. Oracle seating stays a separate record.
