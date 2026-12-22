"""Turn one text command into a validated RJ45 task, or a rejection.

The language layer never emits joint angles, PWM, or servo ticks.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "robot/reports/data/phase8_scene_catalog.json"

MOTOR_PATTERNS = (
    r"\bpwm\b",
    r"\bservo\b",
    r"\bjoint[_ ]?\d\b",
    r"\bduty\b",
    r"\bgpio\b",
    r"\btorque\b",
)
INSERT_PATTERNS = (
    r"\bconnect\b",
    r"\binsert\b",
    r"\bplug\b.+\binto\b",
    r"\bseat\b",
)
COLOR_WORDS = ("blue", "red", "green", "yellow", "black", "white", "gray", "grey", "orange")
PORT_NUMBER = re.compile(r"\bport\s+(\d+|one|two|three|four)\b")
WORD_TO_PORT = {"one": "1", "two": "2", "three": "3", "four": "4"}


def load_scene(path: Path = SCENE) -> dict:
    return json.loads(path.read_text())


def normalize(text: str) -> str:
    text = text.lower().strip()
    text = re.sub(r"[^a-z0-9_ ]+", " ", text)
    return re.sub(r"\s+", " ", text).strip()


def reject(text: str, reason: str) -> dict:
    return {
        "schema": "rj45_task_v1",
        "valid": False,
        "reason": reason,
        "source_text": text,
    }


def accept(text: str, cable_id: str, port_id: str) -> dict:
    return {
        "schema": "rj45_task_v1",
        "valid": True,
        "action": "insert",
        "cable_id": cable_id,
        "port_id": port_id,
        "source_text": text,
    }


def ground(text: str, scene: dict | None = None) -> dict:
    scene = load_scene() if scene is None else scene
    raw = text if text is not None else ""
    norm = normalize(raw)
    if not norm:
        return reject(raw, "empty")
    if any(re.search(pat, norm) for pat in MOTOR_PATTERNS):
        return reject(raw, "motor_command")
    if not any(re.search(pat, norm) for pat in INSERT_PATTERNS):
        return reject(raw, "unsupported_action")

    ports = {p["id"]: p for p in scene["ports"]}
    cables = {c["id"]: c for c in scene["cables"]}
    if len(ports) != 1 or len(cables) != 1:
        return reject(raw, "scene_not_unique")
    port = next(iter(ports.values()))
    cable = next(iter(cables.values()))

    mentioned = PORT_NUMBER.search(norm)
    if mentioned:
        number = WORD_TO_PORT.get(mentioned.group(1), mentioned.group(1))
        port_id = f"port_{number}"
        if port_id not in ports:
            return reject(raw, "port_absent")
    elif not any(alias in norm for alias in port["aliases"]):
        return reject(raw, "port_unspecified")

    if not any(alias in norm for alias in cable["aliases"]):
        return reject(raw, "cable_unspecified")

    asked_colors = [word for word in COLOR_WORDS if re.search(rf"\b{word}\b", norm)]
    if asked_colors:
        if cable.get("color") is None:
            return reject(raw, "color_unknown")
        if cable.get("color") not in asked_colors:
            return reject(raw, "color_mismatch")

    task = accept(raw, cable["id"], port["id"])
    return validate_task(task, scene)


def validate_task(task: dict, scene: dict | None = None) -> dict:
    scene = load_scene() if scene is None else scene
    forbidden = {"pwm", "joint", "joints", "servo", "trajectory", "angles"}
    if forbidden.intersection(task):
        return reject(task.get("source_text", ""), "motor_command")
    if task.get("schema") != "rj45_task_v1" or task.get("action") != "insert":
        return reject(task.get("source_text", ""), "unsupported_action")
    port_ids = {p["id"] for p in scene["ports"]}
    cable_ids = {c["id"] for c in scene["cables"]}
    if task.get("port_id") not in port_ids:
        return reject(task.get("source_text", ""), "port_absent")
    if task.get("cable_id") not in cable_ids:
        return reject(task.get("source_text", ""), "cable_unspecified")
    return task
