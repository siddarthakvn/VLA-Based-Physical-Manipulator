# ADR 0010: Simulation-only command path

**Status:** Accepted (2026-12-22), opened with the user's go. Phase 9 stays closed.

**Context:**
- Phase 8 is closed. Text grounding matched **8 / 8**. OpenAI Whisper spoken scores are **7 / 7** and **7 / 7**.
- The user asked to open a simulation-only path and watch every frozen command in Isaac Sim.
- A language output must not become PWM, servo ticks, or joint commands.
- Recorded insertion scores stay unchanged. A visual motion check is not an insertion score.

## Decisions

### 1. Scope

- Simulation only. Isaac Sim 5.1.0, already installed. No new package install.
- Phase 9 hardware stays closed.
- MoveIt and `ros2_control` stay unstarted. This check uses the existing Isaac scene and the existing IK insertion path.
- The frozen command list is the Phase 8 list in `robot/reports/data/phase8_command_config.json`. That list is not edited.

### 2. Command path

spoken or typed text → `language.ground_command` → accept or reject.

- Reject: the simulated arm stays still.
- Accept: the planner may move the simulated arm along the existing design path from home to pre-insert and then along the insertion path.
- The accepted task names `insert`, `held_plug`, and `port_1`. It contains no joint angles and no PWM.
- Joint targets come from the recorded fixture design path, not from the language layer.
- Every commanded joint step stays within the existing 3° safety step bound.

### 3. Written before the visual run

Config: `robot/reports/data/sim_command_config.json`.

Each frozen command has an expected checker result and an expected motion result:
- accept → motion expected
- reject → no motion expected

The run is a visual check. It does not rescore Phase 5, Phase 6, Phase 7, or Phase 8.

### 4. Exit

The eight frozen commands have been checked, and Isaac Sim has shown motion only for accepted insert tasks. Hardware deployment stays closed.

### 5. Live spoken loop

Opened 2026-12-22 on the user's go to speak a working command, watch the Isaac Sim arm, keep the microphone on, and repeat the same command.

- The microphone stays on for the session.
- Each utterance is saved as a new local WAV. Recorded Phase 8 audio is not overwritten.
- OpenAI Whisper transcribes the WAV to text. The transcript still has to pass `language.ground_command`.
- Accept: the simulated arm returns to home, then moves along the recorded insertion path.
- Reject: the simulated arm stays still.
- The same accepted command may be spoken more than once.
- This loop is not a Phase 8 rescore and not an insertion score.

Config: `robot/reports/data/live_sim_speech_config.json`.

## Consequences

- Joint and PWM sentences remain rejections. The arm does not move for those lines.
- Watching the simulated arm move is not an insertion success and not a sim-to-real result.

## Result

**MEASUREMENT.** The Isaac Sim window check matched **8 / 8** (`sim_command_check.json`). c01, c02, and c05 were accepted and the arm moved. The five rejected commands left the arm still. Accepted runs changed a joint by about 48.9°. The end pose did not reach the recorded seated joint targets. This is not an insertion score.
