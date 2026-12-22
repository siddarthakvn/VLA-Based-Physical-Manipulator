"""Keep the Whisper model loaded and transcribe WAV paths from stdin.

Each line in is a WAV path. Each line out is the transcript.
The transcript is text only. It still has to pass language.ground_command.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from language.transcribe_whisper import transcribe  # noqa: E402


def main() -> None:
    print("READY", flush=True)
    for line in sys.stdin:
        path = line.strip()
        if not path or path == "QUIT":
            break
        text = transcribe(Path(path))
        print(text.replace("\n", " ").strip(), flush=True)


if __name__ == "__main__":
    main()
