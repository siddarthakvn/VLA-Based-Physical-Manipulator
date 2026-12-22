"""Transcribe a WAV with the kept local OpenAI Whisper small model.

The transcript is text only. It still has to pass language.ground_command.
"""

from __future__ import annotations

import os
from pathlib import Path

FFMPEG_DIR = Path.home() / "phase8-asr-tools"
_MODEL = None


def _model():
    global _MODEL
    if _MODEL is None:
        import whisper

        _MODEL = whisper.load_model("small", device="cpu")
    return _MODEL


def transcribe(wav_path: Path) -> str:
    ffmpeg_dir = str(FFMPEG_DIR)
    path = os.environ.get("PATH", "")
    if ffmpeg_dir not in path.split(":"):
        os.environ["PATH"] = ffmpeg_dir + (":" + path if path else "")

    result = _model().transcribe(str(wav_path), language="en", fp16=False)
    text = str(result.get("text", "")).strip()
    return " ".join(text.split())
