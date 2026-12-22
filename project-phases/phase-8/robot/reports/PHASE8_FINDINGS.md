# Phase 8 findings

**Status:** Closed on the user's go, 2026-12-22.  
**Scope:** Voice to text, then a validated task object or a recorded rejection.  
**Contract:** ADR 0009.  
**Kept speech engine:** OpenAI Whisper 20250625, model `small`, CPU.

Labels: FACT / MEASUREMENT / INTERPRETATION / CONCLUSION.

A grounded task is not an insertion score. No motor command was emitted. No sim-to-real claim. Phase 9 stays closed.

## Exit

ADR 0009 exit is a validated task object, or a recorded rejection, for the written commands, after an approved engine transcribes audio.

- Frozen command list: `robot/reports/data/phase8_command_config.json`
- Scene: one port `port_1`, one held plug `held_plug`, cable color unknown, port 4 absent
- Text check: **8 / 8**
- Spoken checks used seven recorded commands. The eighth frozen row is empty text and belongs to the typed check.

## Recorded grounding scores

| Check | Engine | Score |
|-------|--------|-------|
| Frozen text list | Typed transcript | **8 / 8** |
| First spoken set | Vosk 0.3.45 | **1 / 7** |
| Spoken rerun set | Vosk 0.3.45 | **0 / 7** |
| First spoken set | faster-whisper 1.2.1 | **7 / 7** |
| Spoken rerun set | faster-whisper 1.2.1 | **7 / 7** |
| First spoken set | OpenAI Whisper 20250625 | **7 / 7** |
| Spoken rerun set | OpenAI Whisper 20250625 | **7 / 7** |

**MEASUREMENT.** Typed accepts named `held_plug` and `port_1`. Port 4 was rejected as `port_absent`. Blue was rejected as `color_unknown`. Joint and PWM lines were rejected as `motor_command`. Empty text was rejected as `empty`. Record: `robot/reports/data/phase8_command_check.json`.

**MEASUREMENT.** The first Vosk spoken check matched only c02, `insert the plug into the jack`. Record: `robot/reports/data/phase8_speech_check.json`. The Vosk rerun matched **0 / 7**. Record: `robot/reports/data/phase8_speech_rerun_check.json`. Those scores stay recorded.

**MEASUREMENT.** faster-whisper later scored the same WAV files **7 / 7** and **7 / 7**. Records: `robot/reports/data/phase8_faster_whisper_first_check.json` and `robot/reports/data/phase8_faster_whisper_rerun_check.json`.

**MEASUREMENT.** OpenAI Whisper later scored the same WAV files **7 / 7** and **7 / 7**. Records: `robot/reports/data/phase8_whisper_first_check.json` and `robot/reports/data/phase8_whisper_rerun_check.json`.

**FACT.** On 2026-12-22 the user kept OpenAI Whisper only. Vosk and faster-whisper local installs were later removed. Their scores stay recorded. Record: `robot/reports/data/phase8_asr_engine_choice.json`.

## Limits

**MEASUREMENT.** Both Whisper c05 transcripts named `port 1` and `port 2`. The unchanged validator accepted `port_1` from the first port token. Those rows match the frozen accept rule. They are not clean single-port transcripts.

**MEASUREMENT.** Whisper c06 wrote `2` where the prompt said `to`. The validator still rejected the line as `motor_command` because `joint 1` remained.

**INTERPRETATION.** The Whisper **7 / 7** scores are match counts against the frozen validator rule. They are not a claim that every transcript was a clean copy of the prompt.

**FACT.** The current scene has one port. The roadmap example "connect the blue Ethernet cable to port 4" is correctly rejected as `port_absent`.

**FACT.** Phase 8 did not train a VLA. The language path is OpenAI Whisper plus the deterministic checker in `language/ground_command.py`.

**FACT.** Recorded insertion scores stay unchanged: Phase 6 learned oracle **5 / 6**, learned perception **0 / 8**; Phase 7 set-1 **0 / 16**; later oracle round 3b **1 / 16**; Phase 7 perception **0 / 16**.

## Conclusion

Phase 8 is closed. The written commands produced recorded accepts and rejections. OpenAI Whisper transcribed the recorded spoken sets and matched **7 / 7** on each set. The earlier Vosk spoken scores remain **1 / 7** and **0 / 7**. Insertion from a spoken command is not demonstrated.
