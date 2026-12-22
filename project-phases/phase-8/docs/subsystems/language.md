# Language grounding

## Purpose

Turn a text command into a validated insert task for the fixture scene, or reject it.

## Inputs

- Transcript text
- Scene catalog `robot/reports/data/phase8_scene_catalog.json`

## Outputs

- Accepted `rj45_task_v1`: `action`, `cable_id`, `port_id`, `source_text`
- Rejection with a reason

## Dependencies

The validator uses the Python standard library. Speech transcripts use the kept OpenAI Whisper 20250625 environment in `~/phase8-whisper-env`.

## Data flow

Text → normalize → reject motor language → parse insert, cable, and port → validate against the scene catalog.

## Runtime behavior

The current scene has `port_1` and `held_plug`. Port 4 is absent. Cable color is unknown. A task object contains no PWM and no joint command.

## Failure modes

- Empty text
- Motor, PWM, servo, or joint command
- Port not in the scene
- Cable color requested while color is unknown
- Cable or port not named

## Tests

`python3 scripts/check_phase8_commands.py` scores the frozen text list in `robot/reports/data/phase8_command_config.json`. That text check matched **8 / 8**.

Spoken commands are scored only from recorded WAV files. The first spoken frozen list matched **1 / 7** with Vosk (`robot/reports/data/phase8_speech_check.json`). The later Vosk rerun matched **0 / 7** (`robot/reports/data/phase8_speech_rerun_check.json`). faster-whisper later scored those same files **7 / 7** and **7 / 7**. OpenAI Whisper scored those same files **7 / 7** and **7 / 7** (`robot/reports/data/phase8_whisper_first_check.json`, `robot/reports/data/phase8_whisper_rerun_check.json`). The kept engine is OpenAI Whisper.

## Research relevance

Phase 8 grounding only. Phase 8 is closed. Not an insertion result. Findings: `robot/reports/PHASE8_FINDINGS.md`.
