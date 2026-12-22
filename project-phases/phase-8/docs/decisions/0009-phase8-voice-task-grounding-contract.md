# ADR 0009: Phase 8 voice and task-grounding contract

**Status:** Accepted (2026-12-21). Closed on the user's go, 2026-12-22. Phase 9 stays closed.

**Context:**
- Roadmap Phase 8: speech to text, then a structured cable and port choice grounded in the scene. Exit: a command such as "connect the blue Ethernet cable to port 4" becomes a validated task object on a fixture scene.
- The current scene is one unpowered RJ45 fixture and one held plug. Port 4 is not in that scene. Cable color was not measured.
- No speech engine is installed in the system Python or in `~/isaacsim-511-env`. `transformers` is present in the Isaac environment and is not an approved ASR choice.
- Recorded insertion scores stay unchanged. A grounded task is not an insertion success.
- ADR 0001: a language model or VLA must not emit PWM, servo ticks, or unvalidated joint commands.

## Decisions

### 1. Scope

- Phase 8 starts with text commands. A typed transcript is the input until an ASR engine is approved and installed.
- The language layer proposes a task. A deterministic validator accepts or rejects it against the scene catalog.
- The accepted object names an action, a cable, and a port. It contains no joint angles, no PWM, and no trajectory.
- Insertion controllers stay behind the existing safety supervisor. Phase 8 does not rescore insertion.
- No package install in this opening. ASR stays closed until a compatibility report and approval.

### 2. Scene catalog

Written from the existing fixture, not from the roadmap example:

- Fixture: one unpowered RJ45 port, id `port_1`
- Cable: one held Ethernet plug, id `held_plug`
- Cable color: unknown
- Ports `port_2`, `port_3`, and `port_4` are absent

A command that names port 4 is rejected. A command that requires the cable to be blue is rejected while color is unknown.

### 3. Task schema

`rj45_task_v1`:

- `action`: `insert`
- `cable_id`: `held_plug`
- `port_id`: `port_1`
- `source_text`: the input transcript
- no motor fields

### 4. Written before the first scored check

Frozen command list: `robot/reports/data/phase8_command_config.json`.

Each row has the transcript and the expected validator result. The list is not edited after the check.

### 5. Exit

Phase 8 exit is a validated task object, or a recorded rejection, for the written commands. Speech-to-text remains open until an approved engine transcribes audio. Insertion success is outside this exit.

## Consequences

- Phase 9 stays closed.
- The roadmap example "port 4" is a grounding test. On the current one-port scene the correct result is rejection.
- Oracle and perception insertion scores stay separate from Phase 8 grounding results.

## Result

**MEASUREMENT.** The frozen text list matched **8 / 8** expected accept or reject results (`phase8_command_check.json`). This is not an insertion score.

**MEASUREMENT.** After the approved Vosk install, the spoken frozen list matched **1 / 7** (`phase8_speech_check.json`). Only c02 matched. c03 and c05 transcripts changed on repeat transcription of the same WAV, and those variants still failed the match rule. This is not an insertion score.

**MEASUREMENT.** A later spoken rerun of the same frozen commands matched **0 / 7** (`phase8_speech_rerun_check.json`). The first **1 / 7** stays recorded. Phase 8 stays open. This is not an insertion score.

**MEASUREMENT.** faster-whisper 1.2.1 rescored the same WAV files. The first set matched **7 / 7** (`phase8_faster_whisper_first_check.json`). The rerun set matched **7 / 7** (`phase8_faster_whisper_rerun_check.json`). The Vosk scores stay recorded. Transcripts often repeated the sentence. Rerun c05 named `port 1` and `port 2`, and the unchanged validator accepted `port_1`. This is not an insertion score.

**MEASUREMENT.** OpenAI Whisper 20250625 rescored the same WAV files. The first set matched **7 / 7** (`phase8_whisper_first_check.json`). The rerun set matched **7 / 7** (`phase8_whisper_rerun_check.json`). Both Whisper c05 transcripts named `port 1` and `port 2`, and the unchanged validator accepted `port_1`. Earlier ASR scores stay recorded. This is not an insertion score.

**FACT.** On 2026-12-22 the user said "keep open ai whispr only". OpenAI Whisper is the kept Phase 8 speech engine. Vosk and faster-whisper local installs were removed. Their recorded scores stay.

**CONCLUSION.** Phase 8 closed on the user's go, 2026-12-22: "lose Phase 8 and publish the Phase 8 findings to GitHub." The written exit is met. Findings: `robot/reports/PHASE8_FINDINGS.md`. Phase 9 stays closed.
