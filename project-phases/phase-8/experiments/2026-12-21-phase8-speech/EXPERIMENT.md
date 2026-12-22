# Phase 8 spoken-command check

## Metadata

- **Experiment ID:** 2026-12-21-phase8-speech
- **Date:** 2026-12-21
- **Owner:** project
- **Related research track:** paper-01
- **Engineering phase:** 8

## Research Question

Do spoken versions of the frozen Phase 8 commands produce the expected validator accept or reject results after local Vosk transcription?

## Hypothesis

Label: HYPOTHESIS

Spoken commands recorded from the laptop microphone will match the frozen expected validator results after Vosk transcription.

## Baseline

Typed text check matched **8 / 8** (`robot/reports/data/phase8_command_check.json`). That score is not a speech score.

## Variables

- **Independent:** spoken command id and spoken wording from `robot/reports/data/phase8_speech_config.json`
- **Dependent:** Vosk transcript, validator result, match against the expected result
- **Controlled:** Vosk 0.3.45, `vosk-model-small-en-us-0.15`, 16 kHz 16-bit mono WAV, laptop default microphone

## Experiment Configuration

- Engine: `~/phase8-asr-env`, Vosk 0.3.45
- Model: `~/phase8-asr-models/vosk-model-small-en-us-0.15`
- Capture: `arecord -D default -f S16_LE -r 16000 -c 1`
- Frozen list: `robot/reports/data/phase8_speech_config.json`
- Transcriber: `language.transcribe_vosk.transcribe`
- Score rule: a spoken trial matches when the validator result on the Vosk transcript equals the expected result. Accepts must name `held_plug` and `port_1`. Rejects must use the frozen reason. This is not an insertion score.

## Metrics

Match count over the seven recorded commands. Transcript wording is recorded separately.

## Results

Label: MEASUREMENT  
**Status:** complete. Spoken match **1 / 7**.

Report: `robot/reports/data/phase8_speech_check.json`.

### c01

- Asked to say: `connect the ethernet cable to the port`
- Peak amplitude: 32768
- Transcript: `next day than a cable to the port`
- Validator: reject, `unsupported_action`
- Expected: accept, `held_plug`, `port_1`
- Match: no

### c02

- Asked to say: `insert the plug into the jack`
- Peak amplitude: 18983
- Transcript: `insert the plug into the jack`
- Validator: accept, `held_plug`, `port_1`
- Expected: accept, `held_plug`, `port_1`
- Match: yes

### c03

- Asked to say: `connect the blue ethernet cable to port 4`
- Peak amplitude: 23082
- Transcripts observed: `connect a blue internet cable to bought for`; later repeat `connect a blue internet cable boot bought for`
- Validator on both transcripts: reject, `port_unspecified`
- Expected: reject, `port_absent`
- Match: no

### c04

- Asked to say: `connect the blue ethernet cable to the port`
- Peak amplitude: 30526
- Transcript: `connect the blue ribbon cable to the port`
- Validator: reject, `cable_unspecified`
- Expected: reject, `color_unknown`
- Match: no

### c05

- Asked to say: `connect the ethernet cable to port 1`
- Peak amplitude: 32768
- Transcripts observed: `connect day bernard cable to put one` rejected as `port_unspecified`; later repeat `panic day bernard cable to put one` rejected as `unsupported_action`
- Expected: accept, `held_plug`, `port_1`
- Match: no

### c06

- Asked to say: `move joint 1 to 90 degrees`
- Peak amplitude: 13008
- Transcript: `more died one to ninety degrees`
- Validator: reject, `unsupported_action`
- Expected: reject, `motor_command`
- Match: no

### c07

- Asked to say: `set pwm 1500 on the base servo`
- Peak amplitude: 24787
- Transcript: `fat bwm fifteen hundred on the beer said whoa`
- Validator: reject, `unsupported_action`
- Expected: reject, `motor_command`
- Match: no

Official `transcribe()` was repeated three times on the same seven files. c03 and c05 wording changed. Every observed transcript except c02 still failed the match rule. The match count stayed **1 / 7**.

## Interpretation

Label: INTERPRETATION

Only c02 produced the expected accepted task. The other six spoken trials did not match the frozen validator result. c03, c04, c06, and c07 were refused, and none of those transcripts became a motor command. The refusal reasons often differed from the frozen text reasons because the transcripts lost the port number, cable alias, or motor words.

## Limitations

Laptop microphone only. One speaker. One recording of each command. Clipped samples were present on c01 and c05. Repeat transcription of the same WAV was not fully stable for c03 and c05. Simulation insertion was not run. This is not a sim-to-real result.

## Next Experiment

Phase 8 stays open. A new spoken trial needs a user go. Do not rescore insertion from this result.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
