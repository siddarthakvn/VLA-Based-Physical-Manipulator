# Phase 8: voice recognition and task grounding (complete 2026-12-22)

Goal: speech to text, then a structured cable and port choice grounded in the scene. A task object stays bounded. It contains no PWM, servo ticks, or joint commands.

**Exit criteria (met):** a written command becomes a validated task object, or a recorded rejection, on the fixture scene. Contract: [ADR 0009](docs/decisions/0009-phase8-voice-task-grounding-contract.md). Findings: [PHASE8_FINDINGS.md](robot/reports/PHASE8_FINDINGS.md).

The current scene has one unpowered RJ45 port, `port_1`, and one held plug, `held_plug`. Cable color was not measured. Port 4 is absent, so the roadmap example "connect the blue Ethernet cable to port 4" is rejected as `port_absent`.

## Findings

| Check | Engine | Score | Label |
|-------|--------|-------|-------|
| Frozen text list | Typed transcript | **8 / 8** | MEASUREMENT |
| First spoken set | Vosk 0.3.45 | **1 / 7** | MEASUREMENT |
| Spoken rerun set | Vosk 0.3.45 | **0 / 7** | MEASUREMENT |
| First spoken set | faster-whisper 1.2.1 | **7 / 7** | MEASUREMENT |
| Spoken rerun set | faster-whisper 1.2.1 | **7 / 7** | MEASUREMENT |
| First spoken set | OpenAI Whisper 20250625 | **7 / 7** | MEASUREMENT |
| Spoken rerun set | OpenAI Whisper 20250625 | **7 / 7** | MEASUREMENT |

**FACT.** The kept speech engine is OpenAI Whisper. Earlier ASR scores stay recorded.

**MEASUREMENT.** Both Whisper c05 transcripts named `port 1` and `port 2`. The validator accepted `port_1` from the first port token.

**FACT.** A grounded task is not an insertion success. Phase 8 did not train a VLA. Recorded insertion scores stay unchanged.

## Reproduce the text check

The published checker refuses to overwrite `phase8_command_check.json`. Read the recorded score, or run the checker only against a copy of the config if a new output path is added later.

```bash
python3 -c "import json; print(json.load(open('robot/reports/data/phase8_command_check.json'))['matches'])"
```

Speech scores were measured from recorded 16 kHz mono WAV files. Those WAV files stay local.

## Kept local

- Recorded microphone WAV files
- Local Whisper, Vosk, and faster-whisper environments and model weights
- Static ffmpeg binary
- Mission dashboard

No hardware, PWM, or sim-to-real claim is published here. Phase 9 stays closed.
