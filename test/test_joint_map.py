"""Angle math between the robot's servo degrees and ROS joint radians.

Runs anywhere with plain pytest (no ROS needed):  python3 -m pytest test/test_joint_map.py
"""
import math

import pytest

from coconut_ros2.joint_map import (
    CHANNEL_NAMES,
    STAND_POSE_DEG,
    command_to_deg,
    deg_to_rad,
    parse_live,
    pose_query,
)

STAND = [135, 45, 45, 135, 0, 180, 0, 180]


def test_parse_live_reads_pose():
    body = ('{"padConnected":false,"lastButton":"","lastAgoMs":999999,'
            '"cmd":"","pose":[135,45,45,135,0,180,0,180]}')
    assert parse_live(body) == STAND


def test_parse_live_accepts_bytes():
    assert parse_live(b'{"pose":[1,2,3,4,5,6,7,8]}') == [1, 2, 3, 4, 5, 6, 7, 8]


@pytest.mark.parametrize('bad', [
    '{"cmd":""}',                                # no pose
    '{"pose":[1,2,3,4,5,6,7]}',                  # 7 values
    '<html>500 Internal Server Error</html>',    # not JSON
    '{"pose":[1,2,3,4,5,6,7,"x"]}',              # not a number
    '[1,2,3,4,5,6,7,8]',                         # JSON, but not an object
    '{"pose":[1e400,45,45,135,0,180,0,180]}',    # too big: Python reads it as infinity
    '{"pose":[Infinity,45,45,135,0,180,0,180]}', # infinity
    '{"pose":[NaN,45,45,135,0,180,0,180]}',      # not a number
])
def test_parse_live_rejects_bad_replies(bad):
    with pytest.raises(ValueError):
        parse_live(bad)


def test_deg_to_rad_stand_hip():
    assert deg_to_rad(STAND)[0] == pytest.approx(2.35619449)


def test_deg_to_rad_gives_eight_values():
    assert deg_to_rad(STAND) == pytest.approx(
        [2.35619449, 0.78539816, 0.78539816, 2.35619449, 0.0, 3.14159265, 0.0, 3.14159265])


def test_zero_offset_shifts_angle():
    assert deg_to_rad([100] + [0] * 7, [10] + [0] * 7)[0] == pytest.approx(math.radians(90))


def test_command_round_trip_is_exact():
    rad = [math.radians(d) for d in STAND]
    assert command_to_deg(CHANNEL_NAMES, rad, [90] * 8) == STAND


def test_command_with_zero_offset_adds_it_back():
    zeros = [10] + [0] * 7
    assert command_to_deg(['R1'], [math.radians(120)], STAND, zeros)[0] == 130


def test_command_clamps_to_coconut_limits():
    out = command_to_deg(['R1', 'R2'], [math.radians(200), math.radians(-30)], STAND)
    assert out[:2] == [175, 5]


def test_command_ignores_nan_and_unknown_names():
    out = command_to_deg(['R1', 'tail'], [float('nan'), 1.0], STAND)
    assert out == STAND


def test_command_ignores_infinity():
    assert command_to_deg(['L4'], [float('inf')], STAND) == STAND


def test_command_keeps_missing_joints():
    out = command_to_deg(['R3'], [math.radians(120)], STAND)
    assert out == [135, 45, 45, 135, 0, 120, 0, 180]


def test_command_rounds_to_nearest_degree():
    assert command_to_deg(['R3'], [math.radians(119.6)], STAND)[5] == 120


def test_pose_query_stand():
    assert pose_query(STAND_POSE_DEG) == 'a=135,45,45,135,0,180,0,180'


@pytest.mark.parametrize('huge', [1e308, -1e308])
def test_command_too_big_to_be_an_angle_is_ignored(huge):
    """degrees(1e308) is infinity: it must be skipped like NaN, not crash the node."""
    assert command_to_deg(['R1'], [huge], STAND) == STAND


def test_slider_zeros_without_offsets_are_the_stand_pose_in_radians():
    from coconut_ros2.joint_map import slider_zeros
    assert slider_zeros() == pytest.approx(dict(zip(CHANNEL_NAMES, [math.radians(a) for a in STAND])))


def test_sliders_at_their_start_command_exactly_stand_with_offsets():
    """With calibration offsets set, sliders left where they start must still mean 'stand',
    or starting drive mode would move the robot by the offsets."""
    from coconut_ros2.joint_map import slider_zeros
    offsets = [5.0, -3.0, 0.0, 2.0, 0.0, -4.0, 0.0, 1.0]
    zeros = slider_zeros(offsets)
    assert command_to_deg(list(zeros), list(zeros.values()), STAND, offsets) == STAND
