"""Historical Vosk transcriber used for the recorded 1 / 7 and 0 / 7 scores.

The local Vosk install was removed after the user kept OpenAI Whisper only.
New transcripts use language.transcribe_whisper. A transcript is text only
and still has to pass language.ground_command.
"""

from __future__ import annotations

import json
import wave
from pathlib import Path

MODEL = Path.home() / "phase8-asr-models/vosk-model-small-en-us-0.15"


def transcribe(wav_path: Path, model_path: Path = MODEL) -> str:
    from vosk import KaldiRecognizer, Model, SetLogLevel

    SetLogLevel(-1)
    with wave.open(str(wav_path)) as wav:
        if wav.getnchannels() != 1 or wav.getsampwidth() != 2 or wav.getframerate() != 16000:
            raise ValueError("WAV must be 16 kHz, 16-bit, mono")
        recognizer = KaldiRecognizer(Model(str(model_path)), wav.getframerate())
        while True:
            data = wav.readframes(4000)
            if not data:
                break
            recognizer.AcceptWaveform(data)
    result = json.loads(recognizer.FinalResult())
    return str(result.get("text", "")).strip()
