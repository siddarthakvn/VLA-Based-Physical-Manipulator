"""Historical faster-whisper transcriber used for the recorded 7 / 7 scores.

The local faster-whisper install was removed after the user kept OpenAI Whisper only.
New transcripts use language.transcribe_whisper. A transcript is text only
and still has to pass language.ground_command.
"""

from __future__ import annotations

from pathlib import Path

MODEL = Path.home() / "phase8-asr-models/faster-whisper-small"


def transcribe(wav_path: Path, model_path: Path = MODEL) -> str:
    from faster_whisper import WhisperModel

    model = WhisperModel(str(model_path), device="cpu", compute_type="int8")
    segments, _info = model.transcribe(str(wav_path), language="en", beam_size=5)
    text = " ".join(segment.text.strip() for segment in segments)
    return " ".join(text.split())
