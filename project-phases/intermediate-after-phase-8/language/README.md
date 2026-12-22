# Language grounding

Phase 8 turns a text command into a validated `rj45_task_v1` object, or a rejection.

The current scene has one port, `port_1`, and one held plug, `held_plug`. Cable color is unknown. Port 4 is not in the scene.

```bash
python3 scripts/check_phase8_commands.py
```

The checker reads `robot/reports/data/phase8_command_config.json` and writes `robot/reports/data/phase8_command_check.json`. A grounded task is not an insertion score. A task object never contains PWM or joint commands.

Speech recognition uses the kept OpenAI Whisper environment:

```bash
~/phase8-whisper-env/bin/python -c "from language.transcribe_whisper import transcribe; print(transcribe('command.wav'))"
```

The WAV must be 16 kHz, 16-bit, mono. The transcript still goes through `language.ground_command`.

The live Isaac Sim loop keeps the microphone on:

```bash
~/isaacsim-511-env/bin/python simulation/isaac/live_sim_speech.py
```

Speak a working insert command. The same command may be spoken more than once. A rejection leaves the simulated arm still. This is not a Phase 8 rescore.

The first spoken frozen list matched **1 / 7** with Vosk (`robot/reports/data/phase8_speech_check.json`). A later Vosk rerun matched **0 / 7** (`robot/reports/data/phase8_speech_rerun_check.json`). faster-whisper later scored the same files **7 / 7** and **7 / 7**. OpenAI Whisper scored the same files **7 / 7** and **7 / 7** (`robot/reports/data/phase8_whisper_first_check.json`, `robot/reports/data/phase8_whisper_rerun_check.json`). On 2026-12-22 the user kept OpenAI Whisper only. Earlier scores stay recorded. Phase 8 closed the same day. This is not an insertion score. Findings: `robot/reports/PHASE8_FINDINGS.md`.
