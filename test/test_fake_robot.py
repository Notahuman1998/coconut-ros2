"""The fake robot answers the same two URLs as Coconut's firmware.

Runs anywhere with plain pytest (no ROS needed):  python3 -m pytest test/test_fake_robot.py
"""
import json
import threading
import urllib.error
import urllib.request

import pytest

from coconut_ros2.fake_robot import FakeRobot, demo_pose, make_server

STAND = [135, 45, 45, 135, 0, 180, 0, 180]
# Coconut's servo clamps (include/config.h)
MIN_DEG = [90, 5, 5, 90, 0, 0, 0, 0]
MAX_DEG = [175, 90, 90, 175, 180, 180, 180, 180]


@pytest.fixture
def server():
    """A FakeRobot without the demo motion, served on a free port."""
    robot = FakeRobot(demo=False)
    httpd = make_server(robot, port=0)
    thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    thread.start()
    yield f'http://127.0.0.1:{httpd.server_address[1]}'
    httpd.shutdown()
    httpd.server_close()


def get(url):
    """(status, parsed JSON) for a GET, also for 4xx replies."""
    try:
        with urllib.request.urlopen(url, timeout=2) as reply:
            return reply.status, json.loads(reply.read())
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read() or b'{}')


def test_live_returns_stand_pose_without_demo(server):
    status, live = get(server + '/api/studio/live')
    assert status == 200
    assert live['pose'] == STAND
    assert set(live) == {'padConnected', 'lastButton', 'lastAgoMs', 'cmd', 'pose'}


def test_demo_pose_stays_inside_limits():
    for i in range(400):
        pose = demo_pose(i * 0.05)
        assert all(MIN_DEG[ch] <= a <= MAX_DEG[ch] for ch, a in enumerate(pose)), pose


def test_demo_pose_moves():
    assert demo_pose(0.0) != demo_pose(0.5)


def test_demo_robot_live_pose_changes_over_time():
    robot = FakeRobot(demo=True)
    assert robot.live_json(now=robot.started_at)['pose'] != robot.live_json(now=robot.started_at + 0.5)['pose']


def test_pose_sets_and_clamps(server):
    status, reply = get(server + '/api/studio/pose?a=200,45,45,135,0,120,0,180')
    assert status == 200
    assert reply['pose'] == [175, 45, 45, 135, 0, 120, 0, 180]
    assert reply['cmd'] == 'studio_pose'
    assert get(server + '/api/studio/live')[1]['pose'] == [175, 45, 45, 135, 0, 120, 0, 180]


def test_pose_uses_the_studio_foot_limits(server):
    # Studio guard: R4/L3 lift at most 165, R3/L4 (180 = down) at least 180 - 165 = 15.
    _, reply = get(server + '/api/studio/pose?a=135,45,45,135,180,0,180,0')
    assert reply['pose'][4:] == [165, 15, 165, 15]


def test_pose_stops_the_demo():
    robot = FakeRobot(demo=True)
    robot.handle_pose('a=135,45,45,135,0,180,0,180')
    assert robot.live_json(now=robot.started_at + 0.5)['pose'] == STAND


def test_pose_with_seven_values_is_400_and_keeps_state(server):
    status, reply = get(server + '/api/studio/pose?a=1,2,3,4,5,6,7')
    assert status == 400
    assert reply == {'error': 'need 8 angles'}
    assert get(server + '/api/studio/live')[1]['pose'] == STAND


def test_pose_without_a_is_400(server):
    assert get(server + '/api/studio/pose')[0] == 400


def test_pose_non_numbers_count_as_zero_then_clamp(server):
    _, reply = get(server + '/api/studio/pose?a=x,45,45,135,0,180,0,180')
    assert reply['pose'][0] == 90  # 0, clamped to R1's minimum


def test_pose_extra_values_are_ignored(server):
    _, reply = get(server + '/api/studio/pose?a=100,45,45,135,0,180,0,180,99')
    assert reply['pose'] == [100, 45, 45, 135, 0, 180, 0, 180]


def test_unknown_path_is_404(server):
    assert get(server + '/api/nope')[0] == 404
