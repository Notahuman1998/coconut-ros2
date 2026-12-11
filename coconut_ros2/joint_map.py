"""Angle math between Coconut's servo degrees and ROS joint radians.

No ROS imports here, so this file is tested with plain pytest on any computer.

Convention (same as the Sesame model in lukehollis/sesame-ml): a joint's value in
radians IS the servo angle the firmware commands, converted to radians. The URDF's
joint origins already contain each servo's zero, so no sign flips are needed here.
`zero_offsets_deg` is only for small calibration fixes on one robot:
    rad = (servo_deg - zero_offset_deg) * pi / 180
"""
import json
import math
from typing import Sequence

# Firmware channel order CH0..CH7 (include/config.h in coconut-quadruped).
CHANNEL_NAMES = ('R1', 'R2', 'L1', 'L2', 'R4', 'R3', 'L3', 'L4')
STAND_POSE_DEG = (135, 45, 45, 135, 0, 180, 0, 180)
# Coconut's safe angle clamps (servoMinAngle / servoMaxAngle in include/config.h).
MIN_DEG = (90, 5, 5, 90, 0, 0, 0, 0)
MAX_DEG = (175, 90, 90, 175, 180, 180, 180, 180)

NO_OFFSETS = (0.0,) * 8


def parse_live(body) -> list:
    """Read the 8 servo angles from a GET /api/studio/live reply. Raises ValueError."""
    if isinstance(body, bytes):
        body = body.decode('utf-8', errors='replace')
    try:
        data = json.loads(body)
    except json.JSONDecodeError as err:
        raise ValueError(f'reply is not JSON: {body[:60]!r}') from err
    pose = data.get('pose') if isinstance(data, dict) else None
    if not isinstance(pose, list) or len(pose) != 8:
        raise ValueError(f'reply has no "pose" with 8 angles: {body[:60]!r}')
    if not all(isinstance(a, (int, float)) and not isinstance(a, bool) and math.isfinite(a)
               for a in pose):
        raise ValueError(f'"pose" has a value that is not a finite number: {pose!r}')
    return [int(round(a)) for a in pose]


def clamp_deg(pose_deg: Sequence[float]) -> list:
    """Round each angle to whole degrees, then clamp it to Coconut's safe range."""
    return [min(max(int(round(a)), lo), hi) for a, lo, hi in zip(pose_deg, MIN_DEG, MAX_DEG)]


def deg_to_rad(pose_deg: Sequence[float], zero_offsets_deg: Sequence[float] = NO_OFFSETS) -> list:
    """Servo degrees (channel order) -> joint radians (channel order)."""
    return [math.radians(a - z) for a, z in zip(pose_deg, zero_offsets_deg)]


def command_to_deg(names: Sequence[str], positions: Sequence[float],
                   current_deg: Sequence[int],
                   zero_offsets_deg: Sequence[float] = NO_OFFSETS) -> list:
    """A JointState command (any subset of joints, radians) -> 8 safe servo degrees.

    Joints the command does not name keep `current_deg`. Unknown names, NaN and
    infinity are ignored. The result is rounded and clamped.
    """
    target = [float(a) for a in current_deg]
    for name, rad in zip(names, positions):
        if name not in CHANNEL_NAMES:
            continue
        ch = CHANNEL_NAMES.index(name)
        deg = math.degrees(rad) + zero_offsets_deg[ch]
        if math.isfinite(deg):          # skips NaN, infinity, and radians too big to convert
            target[ch] = deg
    return clamp_deg(target)


def slider_zeros(zero_offsets_deg: Sequence[float] = NO_OFFSETS) -> dict:
    """Where joint_state_publisher_gui's sliders start (its `zeros`): the stand pose in joint
    radians, so sliders left where they start command exactly the stand pose."""
    return dict(zip(CHANNEL_NAMES, deg_to_rad(STAND_POSE_DEG, zero_offsets_deg)))


def pose_query(pose_deg: Sequence[int]) -> str:
    """Query string for GET /api/studio/pose, e.g. 'a=135,45,45,135,0,180,0,180'."""
    return 'a=' + ','.join(str(int(a)) for a in pose_deg)
