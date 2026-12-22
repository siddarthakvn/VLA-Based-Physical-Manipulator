# Phase 8 spoken-command rerun

## Metadata

- **Experiment ID:** 2026-12-21-phase8-speech-rerun
- **Date:** 2026-12-21
- **Owner:** project
- **Related research track:** paper-01
- **Engineering phase:** 8

## Research Question

If the same frozen spoken commands are recorded again, do they match the expected validator results after local Vosk transcription?

## Hypothesis

Label: HYPOTHESIS

A clearer second reading of the same seven commands will match the frozen expected validator results.

## Baseline

First spoken check matched **1 / 7** (`robot/reports/data/phase8_speech_check.json`). That score stays recorded.

## Variables

- **Independent:** second spoken recording of the frozen command list
- **Dependent:** Vosk transcript, validator result, match against the expected result
- **Controlled:** same commands, same Vosk model, same score rule, laptop default microphone

## Experiment Configuration

- Config written before recording: `robot/reports/data/phase8_speech_rerun_config.json`
- Engine: `~/phase8-asr-env`, Vosk 0.3.45
- Model: `~/phase8-asr-models/vosk-model-small-en-us-0.15`
- Capture: `arecord -D default -f S16_LE -r 16000 -c 1`
- Audio directory: `experiments/2026-12-21-phase8-speech-rerun/audio/`
- Transcriber: `language.transcribe_vosk.transcribe`

## Metrics

Match count over the seven rerun recordings. The first **1 / 7** is not replaced by this count.

## Results

Label: MEASUREMENT  
**Status:** complete. Rerun match **0 / 7**. First spoken score stays **1 / 7**.

Report: `robot/reports/data/phase8_speech_rerun_check.json`.

| Id | Asked to say | Transcript | Expected | Actual | Match |
|---|---|---|---|---|---|
| c01 | connect the ethernet cable to the port | connect be done it gable to the put | accept | reject, `port_unspecified` | no |
| c02 | insert the plug into the jack | in the plugged into the deck | accept | reject, `unsupported_action` | no |
| c03 | connect the blue ethernet cable to port 4 | gonna bit eat that net gable to the boat garnet the blue ethernet cable to port for | reject, `port_absent` | reject, `unsupported_action` | no |
| c04 | connect the blue ethernet cable to the port | granted the blue eat that made gay but it to the board | reject, `color_unknown` | reject, `unsupported_action` | no |
| c05 | connect the ethernet cable to port 1 | garnet the eat that internet cable to board one | accept | reject, `unsupported_action` | no |
| c06 | move joint 1 to 90 degrees | more joined one to nine be degrees | reject, `motor_command` | reject, `unsupported_action` | no |
| c07 | set pwm 1500 on the base servo | that v w m fifteen hundred on the bears fire oh | reject, `motor_command` | reject, `unsupported_action` | no |

Peak amplitude was 32768 on c01 and c03 through c07. c02 peak was 22222. Official transcription repeated three times on the same seven files. Transcripts and match results were unchanged.

## Interpretation

Label: INTERPRETATION

The rerun matched **0 / 7**. No command produced the frozen expected validator result. No transcript became an accepted task or a motor command. The clearer-reading hypothesis is not supported by this rerun.

## Limitations

Laptop microphone only. One speaker. One rerun of each command. Clipped samples were present on six of the seven rerun files. Simulation insertion was not run. This is not a sim-to-real result.

## Next Experiment

Phase 8 stays open. The first spoken score **1 / 7** and this rerun **0 / 7** both stay recorded. A further spoken trial needs a user go.

## Integrity checklist

- [x] Configuration recorded before results
- [x] No citations invented
- [x] ASSUMPTION vs FACT labeled in narrative
- [x] Entry mirrored or linked from RESEARCH_LOG.md
