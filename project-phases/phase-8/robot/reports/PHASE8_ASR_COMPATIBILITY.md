# Phase 8 ASR compatibility report

**Date:** 2026-12-21  
**Status:** Approved and installed 2026-12-21. Vosk 0.3.45 imported on Python 3.10.12. Model loaded. First spoken check matched **1 / 7**. Later rerun matched **0 / 7**. Local Vosk install later removed on 2026-12-22 after the user kept OpenAI Whisper only. Recorded scores stay.  
**Gate:** ASR needed this report and approval. Both exist.

## Host facts

| Item | Result | Label |
|------|--------|-------|
| OS | Ubuntu 22.04.5 | FACT |
| ROS | Humble present. ASR does not need a ROS package. | FACT |
| System Python | 3.10.12, pip 22.0.2 | FACT |
| Isaac Python | 3.11.18 in `~/isaacsim-511-env` | FACT |
| System ASR packages | `whisper`, `vosk`, `faster-whisper`, and `speech_recognition` are absent | FACT |
| Isaac ASR packages | same engines absent. `torch` 2.7.0+cu128 and `transformers` 5.25.0 are present | FACT |
| Microphone | `arecord` sees `HDA Intel PCH`, `ALC257 Analog` | FACT |
| `ffmpeg` | not on `PATH` | FACT |
| GPU | RTX 4050 Laptop, 6141 MiB | FACT |
| Disk | 41 GB free on `/` | FACT |

## Candidates

### Vosk 0.3.45

- PyPI lists Python `>=3` and a Linux x86_64 wheel. Source: [PyPI vosk 0.3.45](https://pypi.org/project/vosk/0.3.45/).
- The install page still says Python 3.5–3.9. Source: [Vosk install](https://alphacephei.com/vosk/install). Python 3.10 import is untested on this host.
- Download-only check on system Python resolved `vosk==0.3.45` plus `cffi`, `requests`, `tqdm`, `srt`, `websockets`, and their wheels. No package was installed.
- Runs offline after a model download. The small US English model `vosk-model-small-en-us-0.15` is listed at 40 MB. Source: [Vosk models](https://alphacephei.com/vosk/models).
- Vendor word-error rates on that page are not project measurements.
- Audio path can be 16 kHz mono PCM from `arecord`. `ffmpeg` is not required for that path.

### PocketSphinx

- Ubuntu 22.04 candidate `python3-pocketsphinx` `1:0.1.15-2build5` depends on Python `>= 3.10` and `< 3.11`. Not installed.
- No project transcription score exists.

### OpenAI Whisper 20250625

- Needs `torch`, `tiktoken`, `numba`, and `triton`. System Python has no `torch`.
- Official setup notes `ffmpeg`. `ffmpeg` is missing.
- Isaac already has CUDA `torch`. Putting Whisper in the Isaac environment would share the 6 GB GPU with simulation.
- Not the first install.

### faster-whisper 1.2.1

- Needs `ctranslate2`, `onnxruntime`, and `av`. None of those are in system Python.
- GPU use needs CUDA 12 libraries. CPU use is possible, but this host has not imported the package.
- Not the first install.

## Recommendation

Use a separate Python 3.10 environment, not system site-packages and not `~/isaacsim-511-env`.

Proposed first engine: Vosk 0.3.45 with `vosk-model-small-en-us-0.15`.

Proposed layout:

```text
python3 -m venv ~/phase8-asr-env
~/phase8-asr-env/bin/pip install vosk==0.3.45
```

Then download and unpack `vosk-model-small-en-us-0.15` under a local models directory that stays out of git.

The transcript still goes through the existing Phase 8 validator. ASR output is text only. It does not command motors.

## Install result

**MEASUREMENT.** `~/phase8-asr-env` imported Vosk 0.3.45 on Python 3.10.12. The small English model loaded. A 3-second microphone capture peaked at 14925 and Vosk returned empty text. That smoke is not a spoken-command score. Record: `robot/reports/data/phase8_asr_install.json`.
