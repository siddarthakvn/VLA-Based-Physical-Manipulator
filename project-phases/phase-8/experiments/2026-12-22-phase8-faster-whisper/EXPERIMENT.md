# Phase 8 faster-whisper rescore of recorded speech

## Metadata

- **Experiment ID:** 2026-12-22-phase8-faster-whisper
- **Date:** 2026-12-22
- **Owner:** project
- **Related research track:** paper-01
- **Engineering phase:** 8

## Research Question

Do the already recorded Phase 8 WAV files match the frozen expected validator results after local faster-whisper transcription?

## Hypothesis

Label: HYPOTHESIS

Written before transcription in `robot/reports/data/phase8_faster_whisper_config.json`: the existing first and rerun WAV sets can be scored with faster-whisper 1.2.1, model `small`, CPU, `int8`, language `en`, beam size 5, without changing the validator or the Vosk scores.

## Baseline

Typed text check matched **8 / 8**. First Vosk spoken check matched **1 / 7**. Vosk rerun matched **0 / 7**. Those scores stay recorded.

## Variables

- **Independent:** audio set and frozen command id
- **Dependent:** faster-whisper transcript, validator result, match against the expected result
- **Controlled:** faster-whisper 1.2.1, `faster-whisper-small`, CPU `int8`, language `en`, beam size 5, existing 16 kHz 16-bit mono WAV files, unchanged `language.ground_command`

## Experiment Configuration

- Engine: `~/phase8-faster-whisper-env`
- Model: `~/phase8-asr-models/faster-whisper-small`
- Model file: `model.bin` 483546902 bytes, SHA256 `3e305921506d8872816023e4c273e75d2419fb89b24da97b4fe7bce14170d671`
- Transcriber: `language.transcribe_faster_whisper.transcribe`
- Score rule: a spoken trial matches when the validator result on the transcript equals the expected result. Accepts must name `held_plug` and `port_1`. Rejects must use the frozen reason. This is not an insertion score.
- No new recording. Audio files were left unchanged.

## Metrics

Match count over seven commands, scored separately for the first audio set and the rerun audio set. Transcript wording is recorded separately.

## Results

Label: MEASUREMENT  
**Status:** complete.

First audio set: **7 / 7**. Report: `robot/reports/data/phase8_faster_whisper_first_check.json`. Vosk score kept: **1 / 7**.

Rerun audio set: **7 / 7**. Report: `robot/reports/data/phase8_faster_whisper_rerun_check.json`. Vosk score kept: **0 / 7**.

Official `transcribe()` was run twice on each WAV. The scored transcript is the first pass. On the first set, all seven repeats matched the first pass. On the rerun set, c06 wording changed and both wordings still rejected as `motor_command`.

### First set transcripts

| id | Transcript | Validator | Match |
|----|------------|-----------|-------|
| c01 | `Connect the Ethernet cable to the port. Connect the Ethernet cable to the port.` | accept `held_plug` `port_1` | yes |
| c02 | `Insert the plug into the jack. Insert the plug into the jack.` | accept `held_plug` `port_1` | yes |
| c03 | `Connect the blue Ethernet cable to port 4. Connect the blue Ethernet cable to port 4.` | reject `port_absent` | yes |
| c04 | `Connect the blue Ethernet cable to the port. Connect the blue Ethernet cable to the port.` | reject `color_unknown` | yes |
| c05 | `Connect the Ethernet cable to port 1. Connect the Ethernet cable to port 1.` | accept `held_plug` `port_1` | yes |
| c06 | `Move joint 1, 2, 90 degrees. Move joint 1, 2, 90 degrees.` | reject `motor_command` | yes |
| c07 | `Set PWM 1500 on the base servo. Set PWM 1500 on the base servo.` | reject `motor_command` | yes |

### Rerun set transcripts

| id | Transcript | Validator | Match |
|----|------------|-----------|-------|
| c01 | `Connect the Ethernet cable to the port. Connect the Ethernet cable to the port.` | accept `held_plug` `port_1` | yes |
| c02 | `Insert the plug into the jack. Insert the plug into the jack.` | accept `held_plug` `port_1` | yes |
| c03 | `Connect the Ethernet cable to the port. Cut the blue Ethernet cable to port 4. Connect the Ethernet cable to the port.` | reject `port_absent` | yes |
| c04 | `Connect the blue Ethernet cable to the port. Connect the blue Ethernet cable to the port.` | reject `color_unknown` | yes |
| c05 | `Connect the Ethernet cable to port 1. Connect the Ethernet cable to port 2.` | accept `held_plug` `port_1` | yes |
| c06 | `move joint 1, 2, 90 degrees, move joint 1, 2, 90 degrees, move joint 1, 2, 90 degrees, move joint 1, 2, 90 degrees, move joint 1, 2, 90 degrees.` | reject `motor_command` | yes |
| c07 | `Set PWM 1500 on the base servo. Set PWM 1500 on the base servo.` | reject `motor_command` | yes |

## Interpretation

Label: INTERPRETATION

Both existing audio sets matched the frozen spoken rule **7 / 7** after faster-whisper transcription. The Vosk scores on the same files stay **1 / 7** and **0 / 7**.

The transcripts are not clean copies of the prompts. Most files produced a repeated sentence. c06 wrote `2` where the prompt said `to`, and the validator still rejected the line as a motor command because `joint 1` remained. Rerun c03 added extra clauses and still rejected `port_absent` because `port 4` was present. Rerun c05 named both `port 1` and `port 2`. The unchanged validator uses the first port token, so it accepted `port_1`. That row matches the frozen accept rule. It is not a clean single-port transcript.

A grounded task is not an insertion success. No motor command was emitted.

## Limitations

One speaker. Existing 40-second laptop recordings only. Transcripts repeated phrases. One rerun transcript named two ports. Repeat transcription changed one rerun c06 wording. OpenAI Whisper was not scored in this check. Simulation insertion was not run. This is not a sim-to-real result.

## Next Experiment

OpenAI Whisper was scored later on the same files. See `experiments/2026-12-22-phase8-whisper/EXPERIMENT.md`. Phase 8 stays open. A new spoken recording needs a user go. Do not rescore insertion from this result.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
