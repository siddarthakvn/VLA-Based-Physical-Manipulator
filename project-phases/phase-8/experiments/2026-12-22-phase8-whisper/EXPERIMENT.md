# Phase 8 OpenAI Whisper rescore of recorded speech

## Metadata

- **Experiment ID:** 2026-12-22-phase8-whisper
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** paper-01
- **Engineering phase:** 8

## Research Question

Do the already recorded Phase 8 WAV files match the frozen expected validator results after local OpenAI Whisper transcription?

## Hypothesis

Label: HYPOTHESIS

Written before transcription in `robot/reports/data/phase8_whisper_config.json`: the existing first and rerun WAV sets can be scored with openai-whisper 20250625, model `small`, CPU, `fp16=False`, language `en`, without changing the validator or earlier ASR scores.

## Baseline

Typed text check matched **8 / 8**. Vosk spoken checks matched **1 / 7** and **0 / 7**. faster-whisper scored the same files **7 / 7** and **7 / 7**. Those scores stay recorded.

## Variables

- **Independent:** audio set and frozen command id
- **Dependent:** Whisper transcript, validator result, match against the expected result
- **Controlled:** openai-whisper 20250625, Whisper `small`, CPU, `fp16=False`, language `en`, existing 16 kHz 16-bit mono WAV files, unchanged `language.ground_command`

## Experiment Configuration

- Engine: `~/phase8-whisper-env`, torch 2.14.1+cpu
- Model: `~/.cache/whisper/small.pt`, 483617219 bytes, SHA256 `9ecf779972d90ba49c06d968637d720dd632c55bbf19d441fb42bf17a411e794`
- ffmpeg: `~/phase8-asr-tools/ffmpeg` n8.1.4
- Transcriber: `language.transcribe_whisper.transcribe`
- Score rule: a spoken trial matches when the validator result on the transcript equals the expected result. Accepts must name `held_plug` and `port_1`. Rejects must use the frozen reason. This is not an insertion score.
- No new recording. Audio files were left unchanged.

## Metrics

Match count over seven commands, scored separately for the first audio set and the rerun audio set. Transcript wording is recorded separately.

## Results

Label: MEASUREMENT  
**Status:** complete.

First audio set: **7 / 7**. Report: `robot/reports/data/phase8_whisper_first_check.json`.

Rerun audio set: **7 / 7**. Report: `robot/reports/data/phase8_whisper_rerun_check.json`.

Official `transcribe()` was run twice on each WAV. Every repeat matched the first-pass transcript.

### First set transcripts

| id | Transcript | Validator | Match |
|----|------------|-----------|-------|
| c01 | `Connect the Ethernet cable to the port. Connect the Ethernet cable to the port.` | accept `held_plug` `port_1` | yes |
| c02 | `Insert the plug into the jack. Insert the plug into the jack.` | accept `held_plug` `port_1` | yes |
| c03 | `Connect the blue Ethernet cable to port 4. Connect the blue Ethernet cable to port 4.` | reject `port_absent` | yes |
| c04 | `Connect the blue Ethernet cable to the port. Connect the blue Ethernet cable to the port.` | reject `color_unknown` | yes |
| c05 | `Connect the Ethernet cable to port 1. Connect the Ethernet cable to port 2.` | accept `held_plug` `port_1` | yes |
| c06 | `Move joint 1, 2, 90 degrees. Move joint 2, 2, 90 degrees.` | reject `motor_command` | yes |
| c07 | `Set PWM 1500 on the base servo. Set PWM 1500 on the base servo.` | reject `motor_command` | yes |

### Rerun set transcripts

| id | Transcript | Validator | Match |
|----|------------|-----------|-------|
| c01 | `Connect the Ethernet cable to the port. Connect the Ethernet cable to the port.` | accept `held_plug` `port_1` | yes |
| c02 | `Insert the plug into the jack. Insert the plug into the jack.` | accept `held_plug` `port_1` | yes |
| c03 | `Connect the Ethernet cable to the port. Connect the blue Ethernet cable to port 4. Connect the port to the port.` | reject `port_absent` | yes |
| c04 | `Connect the blue Ethernet cable to the port. Connect the blue Ethernet cable to the port.` | reject `color_unknown` | yes |
| c05 | `Connect the Ethernet cable to port 1. Connect the Ethernet cable to port 2.` | accept `held_plug` `port_1` | yes |
| c06 | `Move joint 1, 2, 90 degrees. Move joint 2, 2, 90 degrees.` | reject `motor_command` | yes |
| c07 | `Set PWM 1500 on the base servo.` | reject `motor_command` | yes |

## Interpretation

Label: INTERPRETATION

Both existing audio sets matched the frozen spoken rule **7 / 7** after OpenAI Whisper transcription. The earlier Vosk scores stay **1 / 7** and **0 / 7**. The faster-whisper scores stay **7 / 7** and **7 / 7**.

The transcripts are not clean copies of every prompt. Most files produced a repeated sentence. Both c05 files named `port 1` and `port 2`. The unchanged validator uses the first port token, so it accepted `port_1`. Those rows match the frozen accept rule. They are not clean single-port transcripts. c06 wrote `2` where the prompt said `to`, and the validator still rejected the line as a motor command because `joint 1` remained.

A grounded task is not an insertion success. No motor command was emitted.

## Limitations

One speaker. Existing 40-second laptop recordings only. Several transcripts repeated phrases or named a second port. Simulation insertion was not run. This is not a sim-to-real result.

## Next Experiment

Phase 8 stays open. A new spoken recording needs a user go. Do not rescore insertion from this result.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
