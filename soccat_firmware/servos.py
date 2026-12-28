"""Servo IDs and where each one sits on the bus (wiring diagram v0.9).

Bus layout, all on one Dynamixel TTL line at battery voltage:

    hub socket 1 -> pelvis splitter -> IMU board
                                    -> chest splitter -> [11] -> [12] -> HAT servo port 1
                                                      -> [13] -> [14]   (left arm)
                                                      -> [15] -> [16]   (right arm)
    hub socket 2 -> [1] -> [2] -> [3] -> [4] -> [5]   (left leg)
    hub socket 3 -> [6] -> [7] -> [8] -> [9] -> [10]  (right leg)
"""

from __future__ import annotations

from typing import NamedTuple


class Joint(NamedTuple):
    id: int
    name: str
    branch: str


JOINTS: dict[int, Joint] = {
    j.id: j
    for j in [
        Joint(1, "left_hip_yaw", "left leg (hub socket 2)"),
        Joint(2, "left_hip_roll", "left leg (hub socket 2)"),
        Joint(3, "left_hip_pitch", "left leg (hub socket 2)"),
        Joint(4, "left_knee", "left leg (hub socket 2)"),
        Joint(5, "left_ankle", "left leg (hub socket 2)"),
        Joint(6, "right_hip_yaw", "right leg (hub socket 3)"),
        Joint(7, "right_hip_roll", "right leg (hub socket 3)"),
        Joint(8, "right_hip_pitch", "right leg (hub socket 3)"),
        Joint(9, "right_knee", "right leg (hub socket 3)"),
        Joint(10, "right_ankle", "right leg (hub socket 3)"),
        Joint(11, "neck_yaw", "neck (chest splitter)"),
        Joint(12, "head_pitch", "neck (chest splitter)"),
        Joint(13, "left_shoulder_pitch", "left arm (chest splitter)"),
        Joint(14, "left_shoulder_roll", "left arm (chest splitter)"),
        Joint(15, "right_shoulder_pitch", "right arm (chest splitter)"),
        Joint(16, "right_shoulder_roll", "right arm (chest splitter)"),
    ]
}

ALL_IDS = sorted(JOINTS)


def label(servo_id: int) -> str:
    joint = JOINTS.get(servo_id)
    return f"[{servo_id}] {joint.name}" if joint else f"[{servo_id}] (not in the robot's ID map)"


def parse_ids(text: str) -> list[int]:
    """Parse "all", "3", "1,2,5" or "1-5,11" into a sorted list of IDs."""
    text = text.strip().lower()
    if text == "all":
        return list(ALL_IDS)
    ids: set[int] = set()
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = (int(x) for x in part.split("-", 1))
            if lo > hi:
                raise ValueError(f"range {part} runs backwards")
            ids.update(range(lo, hi + 1))
        else:
            ids.add(int(part))
    for i in ids:
        if not 0 <= i <= 252:
            raise ValueError(f"servo ID {i} is outside 0-252")
    if not ids:
        raise ValueError("no servo IDs given")
    return sorted(ids)
