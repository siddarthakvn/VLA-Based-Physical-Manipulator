# Phase 8 OpenAI Whisper compatibility report

**Date:** 2026-12-22  
**Status:** Report written before install. User go: "i will give you the access to install chose the best one and we will try with other one as well". OpenAI Whisper 20250625 was later installed and scored on the existing WAV files.  
**Gate:** A new package install needs this report and approval. The user asked to try the second engine.

Recorded scores stay unchanged: text **8 / 8**, Vosk **1 / 7** and **0 / 7**, faster-whisper **7 / 7** and **7 / 7**.

## Host facts

| Item | Result | Label |
|------|--------|-------|
| OS | Ubuntu 22.04.5, glibc 2.35 | MEASUREMENT |
| System Python | 3.10.12 | FACT |
| `ffmpeg` on `PATH` | absent | MEASUREMENT |
| `sudo -n` | password required in the earlier check | MEASUREMENT |
| Disk | 35 GB free on `/` during this check | MEASUREMENT |
| GPU path | not required for this trial | FACT |

## Package facts

- `openai-whisper` 20250625 requires Python `>=3.8` and lists 3.10. Source: [PyPI openai-whisper 20250625](https://pypi.org/project/openai-whisper/20250625/).
- Official setup requires the `ffmpeg` command. Source: the same PyPI page and [whisper/audio.py](https://github.com/openai/whisper/blob/v20250625/whisper/audio.py).
- A default `pip download openai-whisper==20250625` started pulling `torch` 2.14.1 and CUDA 13 wheels, including `nvidia_cudnn_cu13` 553.1 MB. That download was stopped. The earlier 2026-12-21 check resolved 42 files and 2.9 GB on that default path.
- CPU-only `torch` from `https://download.pytorch.org/whl/cpu` downloaded 10 files, 198 MB. The wheel is `torch-2.14.1+cpu`.
- A throwaway environment imported that CPU torch with `cuda.is_available()` false.
- After CPU torch was present, `pip install --dry-run openai-whisper==20250625` would install `openai-whisper`, `numpy`, `numba`, `tiktoken`, `triton`, and related wheels. It would keep `torch-2.14.1+cpu`.
- Whisper Python dependencies downloaded for the size check: source archive 792 KB, plus 316 MB of dependency wheels. CPU torch is separate.

## ffmpeg without sudo

- [FFmpeg.org Linux downloads](https://ffmpeg.org/download.html) now points at BtbN static builds. The johnvansickle builds were removed from that page as unmaintained.
- Candidate: `ffmpeg-n8.1-latest-linux64-gpl-8.1.tar.xz` from [BtbN/FFmpeg-Builds latest](https://github.com/BtbN/FFmpeg-Builds/releases/tag/latest).
- Header check: HTTP 200, content length 62457492 bytes.
- Published SHA256: `f244f60485759017822ee0c8d4f08ffbee44702f150cf50ea82303745ad56350`.
- BtbN Linux builds target glibc 2.28 or newer. This host has glibc 2.35.
- The binary can live in `~/phase8-asr-tools` and be placed on `PATH` only for the Whisper process. No `sudo` is required.

## Recommendation

Install OpenAI Whisper 20250625 in `~/phase8-whisper-env` with CPU torch 2.14.1+cpu. Put the verified static `ffmpeg` in `~/phase8-asr-tools`. Use model `small`, device `cpu`, `fp16=False`, language `en`. Score the already recorded WAV files. Keep the validator, the Vosk scores, and the faster-whisper scores unchanged.

Do not install the default CUDA torch stack. Do not put Whisper in `~/isaacsim-511-env`.

The transcript remains text only. It does not command motors.

## Proposed install

```text
python3 -m venv ~/phase8-whisper-env
~/phase8-whisper-env/bin/pip install torch --index-url https://download.pytorch.org/whl/cpu
~/phase8-whisper-env/bin/pip install openai-whisper==20250625
```

Then place the verified `ffmpeg` binary in `~/phase8-asr-tools` and download Whisper model `small`.

## Install and score result

**MEASUREMENT.** `~/phase8-whisper-env` imported openai-whisper 20250625 with torch 2.14.1+cpu. CUDA was unavailable in that environment. The static ffmpeg archive matched SHA256 `f244f60485759017822ee0c8d4f08ffbee44702f150cf50ea82303745ad56350` and decoded one existing WAV. Whisper `small.pt` is 483617219 bytes, SHA256 `9ecf779972d90ba49c06d968637d720dd632c55bbf19d441fb42bf17a411e794`. Record: `robot/reports/data/phase8_whisper_install.json`.

**MEASUREMENT.** The existing first and rerun WAV sets each matched **7 / 7**. Reports: `robot/reports/data/phase8_whisper_first_check.json` and `robot/reports/data/phase8_whisper_rerun_check.json`. Earlier ASR scores stay recorded. This is not an insertion score.

**FACT.** On 2026-12-22 the user kept OpenAI Whisper only. This is the remaining Phase 8 speech engine.
