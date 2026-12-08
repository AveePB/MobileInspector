"""Cobra Flex serial protocol: JSON frames terminated by a newline.

Command ids (taken from the official ugv_bringup driver):
    T=13   velocity            {"T":13,"X":<m/s>,"Z":<rad/s>}
    T=3    OLED text line      {"T":3,"lineNum":<0-3>,"Text":"..."}
    T=132  lights              {"T":132,"IO1":<0-255>,"IO2":<0-255>}
    T=131  feedback stream     {"T":131,"cmd":1}
Feedback frame:
    T=1001 {"T":1001,"odl":..,"odr":..,"v":..,...}
           odl/odr - left/right wheel odometry, v - battery voltage [0.01 V]

This module has no ROS or serial dependencies, so it can be unit-tested anywhere.
"""
import json
from typing import Optional

T_OLED = 3
T_VELOCITY = 13
T_FEEDBACK_STREAM = 131
T_LIGHTS = 132
T_FEEDBACK = 1001

OLED_LINES = 4
OLED_MAX_CHARS = 20


def _frame(payload: dict) -> bytes:
    return (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')


def cmd_velocity(linear_x: float, angular_z: float) -> bytes:
    return _frame({'T': T_VELOCITY, 'X': float(linear_x), 'Z': float(angular_z)})


def cmd_lights(io1: int, io2: int) -> bytes:
    clamp = lambda v: max(0, min(255, int(v)))  # noqa: E731
    return _frame({'T': T_LIGHTS, 'IO1': clamp(io1), 'IO2': clamp(io2)})


def cmd_display(line: int, text: str) -> bytes:
    line = max(0, min(OLED_LINES - 1, int(line)))
    return _frame({'T': T_OLED, 'lineNum': line, 'Text': str(text)[:OLED_MAX_CHARS]})


def cmd_feedback_stream(enable: bool = True) -> bytes:
    return _frame({'T': T_FEEDBACK_STREAM, 'cmd': 1 if enable else 0})


def parse_feedback(raw) -> Optional[dict]:
    """Parse one received line. Returns the dict for T=1001 frames, otherwise None."""
    if isinstance(raw, (bytes, bytearray)):
        try:
            raw = raw.decode('utf-8')
        except UnicodeDecodeError:
            return None
    raw = raw.strip()
    if not raw.startswith('{'):
        return None
    try:
        data = json.loads(raw)
    except json.JSONDecodeError:
        return None
    if not isinstance(data, dict):
        return None
    try:
        if int(data.get('T', -1)) != T_FEEDBACK:
            return None
    except (TypeError, ValueError):
        return None
    for key in ('odl', 'odr', 'v'):
        if key not in data:
            return None
    return data
