#!/usr/bin/env python3
"""Live spoken commands for the Isaac Sim arm.

The microphone stays on. Each utterance is transcribed by the kept OpenAI
Whisper install, then grounded. An accepted insert task uses the MoveIt
coarse plan, then N1 seating. A rejection leaves the arm still. The same
accepted command may be spoken more than once. Language output never
contains joint angles or PWM. This is not a Phase 8 rescore.

  ~/isaacsim-511-env/bin/python simulation/isaac/live_sim_speech.py
"""

from __future__ import annotations

import array
import json
import math
import select
import subprocess
import sys
import threading
import wave
from collections import deque
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "simulation" / "isaac"))
from language.ground_command import ground  # noqa: E402
from view_sim_commands import (  # noqa: E402
    DESIGN,
    DT,
    HOLD_REJECT_S,
    MOVE_DEG,
    SCENE,
    arm_deg,
    hold,
    step_toward,
)

CONFIG = ROOT / "robot/reports/data/live_sim_speech_config.json"
OUT_DIR = ROOT / "simulation/isaac/output/live_speech"
WHISPER_PY = Path.home() / "phase8-whisper-env" / "bin" / "python"
WORKER = ROOT / "language/whisper_worker.py"
SR = 16000
CHUNK = 1600  # 0.1 s
PRE_ROLL = 3
START_HOLD = 2
END_SILENCE = 8
MIN_SPEECH = 4
MAX_UTTER = 80


def write_wav(path: Path, samples: array.array) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        wf.writeframes(samples.tobytes())


def rms_of(samples: array.array) -> float:
    if not samples:
        return 0.0
    return math.sqrt(sum(s * s for s in samples) / len(samples))


class MicListener:
    def __init__(self, out_dir: Path):
        self.out_dir = out_dir
        self.queue: deque[Path] = deque()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.ready = threading.Event()
        self.error: str | None = None
        self.ambient = 0.0
        self.index = 0
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def take(self) -> Path | None:
        with self.lock:
            if not self.queue:
                return None
            return self.queue.popleft()

    def close(self) -> None:
        self.stop.set()

    def _run(self) -> None:
        proc = subprocess.Popen(
            ["arecord", "-q", "-f", "S16_LE", "-r", str(SR), "-c", "1", "-t", "raw"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        try:
            calib = array.array("h")
            need = int(1.5 * SR)
            while len(calib) < need and not self.stop.is_set():
                raw = proc.stdout.read(CHUNK * 2)
                if not raw:
                    err = proc.stderr.read().decode("utf-8", "replace") if proc.stderr else ""
                    self.error = err or "microphone capture stopped during calibration"
                    return
                chunk = array.array("h")
                chunk.frombytes(raw)
                calib.extend(chunk)
            self.ambient = rms_of(calib)
            self.ready.set()
            print("ambient_rms", round(self.ambient, 1), flush=True)
            print("Mic is on. Speak a working command.", flush=True)

            start_thr = max(1200.0, self.ambient * 6.0)
            keep_thr = max(700.0, self.ambient * 3.0)
            pre: deque[array.array] = deque(maxlen=PRE_ROLL)
            collecting = False
            loud_run = 0
            quiet_run = 0
            speech_chunks = 0
            voiced = array.array("h")

            while not self.stop.is_set():
                raw = proc.stdout.read(CHUNK * 2)
                if not raw:
                    break
                chunk = array.array("h")
                chunk.frombytes(raw)
                level = rms_of(chunk)
                if not collecting:
                    pre.append(chunk)
                    if level >= start_thr:
                        loud_run += 1
                    else:
                        loud_run = 0
                    if loud_run >= START_HOLD:
                        collecting = True
                        voiced = array.array("h")
                        for item in pre:
                            voiced.extend(item)
                        speech_chunks = loud_run
                        quiet_run = 0
                        loud_run = 0
                        print("listening...", flush=True)
                    continue

                voiced.extend(chunk)
                if level >= keep_thr:
                    speech_chunks += 1
                    quiet_run = 0
                else:
                    quiet_run += 1
                too_long = len(voiced) >= MAX_UTTER * CHUNK
                ended = quiet_run >= END_SILENCE
                if ended or too_long:
                    collecting = False
                    loud_run = 0
                    quiet_run = 0
                    pre.clear()
                    if speech_chunks >= MIN_SPEECH:
                        self.index += 1
                        path = self.out_dir / f"utt_{self.index:04d}.wav"
                        write_wav(path, voiced)
                        with self.lock:
                            self.queue.append(path)
                        print("captured", path.name, flush=True)
                    else:
                        print("too short, speak again", flush=True)
                    speech_chunks = 0
                    voiced = array.array("h")
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()


def start_whisper() -> subprocess.Popen:
    if not WHISPER_PY.is_file():
        raise SystemExit(f"missing Whisper interpreter {WHISPER_PY}")
    err_log = (OUT_DIR / "whisper_worker.err").open("w")
    proc = subprocess.Popen(
        [str(WHISPER_PY), str(WORKER)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=err_log,
        text=True,
        bufsize=1,
    )
    proc.err_log = err_log  # type: ignore[attr-defined]
    return proc


def read_line(proc: subprocess.Popen, world, app) -> str:
    assert proc.stdout is not None
    while app.is_running():
        ready, _, _ = select_ready(proc.stdout)
        if ready:
            line = proc.stdout.readline()
            if line == "":
                raise SystemExit("Whisper worker stopped. See simulation/isaac/output/live_speech/whisper_worker.err")
            return line.strip()
        world.step(render=True)
    return ""


def select_ready(stream) -> tuple[bool, None, None]:
    ready, _, _ = select.select([stream], [], [], 0.0)
    return bool(ready), None, None


def transcribe(proc: subprocess.Popen, wav_path: Path, world, app) -> str:
    assert proc.stdin is not None
    proc.stdin.write(str(wav_path) + "\n")
    proc.stdin.flush()
    return read_line(proc, world, app)


def main() -> None:
    urdf = ROOT / "simulation/isaac/output/rj45_arm.urdf"
    plan = ROOT / "robot/reports/data/sim_insert_moveit_plan.json"
    if not urdf.is_file():
        raise SystemExit(f"missing URDF {urdf}")
    if not plan.is_file():
        raise SystemExit(f"missing MoveIt plan {plan}")
    runner = ROOT / "simulation/isaac/check_near_face.py"
    os_argv = [
        sys.executable,
        str(runner),
        str(urdf),
        "--gui",
        "--live",
        "--only-offset",
        "0.0",
        "0.0",
        "--plan",
        str(plan),
    ]
    raise SystemExit(subprocess.call(os_argv))


if __name__ == "__main__":
    main()
