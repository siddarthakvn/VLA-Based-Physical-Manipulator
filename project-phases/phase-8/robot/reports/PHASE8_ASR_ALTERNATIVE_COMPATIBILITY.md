# Phase 8 alternative ASR compatibility report

**Date:** 2026-12-21  
**Status:** Report written before install. User go: "i will give you the access to install chose the best one and we will try with other one as well". faster-whisper 1.2.1 was later installed and scored on the existing WAV files. OpenAI Whisper was later installed and scored separately. Report: `robot/reports/PHASE8_WHISPER_COMPATIBILITY.md`. Local faster-whisper install later removed on 2026-12-22 after the user kept OpenAI Whisper only. Recorded faster-whisper scores stay **7 / 7** and **7 / 7**.  
**Gate:** A new package install needs this report and approval. The user authorized the install.

Recorded spoken scores stay unchanged: first Vosk check **1 / 7**, Vosk rerun **0 / 7**. Text check stays **8 / 8**.

## Host facts

| Item | Result | Label |
|------|--------|-------|
| OS | Ubuntu 22.04.5 | FACT |
| System Python | 3.10.12, pip 22.0.2 | FACT |
| RAM | 15 GiB total, 8.8 GiB available at check time | MEASUREMENT |
| Disk | 38 GB free on `/` after the download checks | MEASUREMENT |
| GPU | RTX 4050 Laptop, 6141 MiB, 372 MiB used, driver 580.178.04 | MEASUREMENT |
| CUDA libraries seen by `ldconfig` | `libcublas.so.11` present. `libcudnn` not listed | MEASUREMENT |
| `ffmpeg` | not on `PATH` | FACT |
| `sudo -n` | password required | MEASUREMENT |
| System ASR imports | `faster_whisper`, `whisper`, `torch`, `ctranslate2`, `onnxruntime`, `av`, and `pocketsphinx` absent | MEASUREMENT |
| Existing Vosk env | `~/phase8-asr-env`, Python 3.10.12 | FACT |

## Candidates

### faster-whisper 1.2.1

- PyPI requires Python `>=3.9`. Source: [PyPI faster-whisper 1.2.1](https://pypi.org/project/faster-whisper/1.2.1/).
- Depends on `ctranslate2`, `onnxruntime`, `av`, `tokenizers`, and `huggingface-hub`.
- Official docs say system FFmpeg is not required because PyAV bundles the decoder.
- GPU use needs CUDA 12 and cuDNN 9. This host check saw CUDA 11 cuBLAS and no cuDNN.
- CPU use is supported. A published small-model CPU timing exists on that page. That timing is not a project measurement.
- Download-only check on system Python resolved 29 wheels, 114 MB. Nothing was installed by that check.
- The CTranslate2 `small` model is published as about 486 MB, with `model.bin` 484 MB. Source: [Systran/faster-whisper-small](https://huggingface.co/Systran/faster-whisper-small).
- After install, the existing first and rerun WAV sets each matched **7 / 7** with the unchanged validator. Reports: `robot/reports/data/phase8_faster_whisper_first_check.json` and `robot/reports/data/phase8_faster_whisper_rerun_check.json`. Vosk scores stay **1 / 7** and **0 / 7**. This is not an insertion score.

### OpenAI Whisper 20250625

- PyPI package `openai-whisper` 20250625. Source: [PyPI openai-whisper](https://pypi.org/project/openai-whisper/).
- Needs `torch`, `tiktoken`, `numba`, and `triton`.
- Official setup requires the `ffmpeg` command. `ffmpeg` is absent, and `sudo` needs a password, so this session cannot install `ffmpeg`.
- System pip 22.0.2 failed to download `openai-whisper==20250625` because the package metadata name did not match.
- A temporary environment with pip 26.3.1 resolved 42 files, 2.9 GB, including `torch` 2.14.1 and CUDA 13 wheels. That download was removed after the check. Nothing was installed into a project environment.
- No project transcription score exists.

### Larger Vosk model

- `vosk-model-en-us-0.22-lgraph` is listed at 128 MB. `vosk-model-en-us-0.22` is listed at 1.8 GB. Source: [Vosk models](https://alphacephei.com/vosk/models).
- Vendor word-error rates on that page are not project measurements.
- This is a larger Vosk model, not a different engine.
- The large 0.22 model page says big models can need up to 16 GB memory. This host has 15 GiB RAM.

### PocketSphinx

- Ubuntu candidate `python3-pocketsphinx` `1:0.1.15-2build5`. Not installed.
- Install needs `sudo`, which needs a password in this session.
- No project transcription score exists.

## Recommendation

Install **faster-whisper 1.2.1** first, in a separate environment `~/phase8-faster-whisper-env`. Use model `small`, device `cpu`, compute type `int8`, language `en`. Keep the existing validator. Score the already recorded WAV files. Do not overwrite the Vosk scores.

OpenAI Whisper was the second engine. It was later installed with a user-space static `ffmpeg` and scored on the same WAV files. Report: `robot/reports/PHASE8_WHISPER_COMPATIBILITY.md`.

The transcript remains text only. It does not command motors.

## Proposed install

```text
python3 -m venv ~/phase8-faster-whisper-env
~/phase8-faster-whisper-env/bin/pip install faster-whisper==1.2.1
```

Then download model `small` into `~/phase8-asr-models/faster-whisper-small`.
