"""The bridge node against the fake robot: joint states out, commands in.

Needs ROS 2 (rclpy), so it runs in the container (skipped elsewhere):
    python3 -m pytest test/test_bridge_node.py
The timers are slowed to almost never, so each test calls poll_once()/send_pending() itself.
"""
import math
import socket
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

from coconut_ros2.bridge_node import CoconutBridge  # noqa: E402
from coconut_ros2.fake_robot import FakeRobot, make_server  # noqa: E402

NAMES = ['R1', 'R2', 'L1', 'L2', 'R4', 'R3', 'L3', 'L4']
STAND = [135, 45, 45, 135, 0, 180, 0, 180]


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def serve(robot, port=0):
    httpd = make_server(robot, port=port)
    threading.Thread(target=httpd.serve_forever, kwargs={'poll_interval': 0.05},
                     daemon=True).start()
    return httpd


@pytest.fixture
def fake():
    """(FakeRobot standing still, its base URL)."""
    robot = FakeRobot(demo=False)
    httpd = serve(robot)
    yield robot, f'http://127.0.0.1:{httpd.server_address[1]}'
    httpd.shutdown()
    httpd.server_close()


def make_bridge(url):
    return CoconutBridge(parameter_overrides=[
        Parameter('robot_url', value=url),
        Parameter('poll_hz', value=0.001),      # timers practically off
        Parameter('command_hz', value=0.001),
    ])


def spin_until(nodes, done, timeout=3.0):
    """Spin until done() is True. done() may have side effects (e.g. send_pending), so it is
    never called again after it returned True."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if done():
            return True
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=0.02)
    return False


def test_poll_publishes_eight_joints_in_radians(fake):
    _, url = fake
    bridge = make_bridge(url)
    listener = rclpy.create_node('listener')
    got = []
    listener.create_subscription(JointState, '/joint_states', got.append, 10)
    try:
        assert spin_until([bridge, listener], lambda: bridge.count_subscribers('/joint_states') > 0)
        assert bridge.poll_once() is True
        assert spin_until([bridge, listener], lambda: got)
        assert list(got[0].name) == NAMES
        assert list(got[0].position) == pytest.approx([math.radians(a) for a in STAND])
    finally:
        listener.destroy_node()
        bridge.destroy_node()


def test_command_reaches_robot(fake):
    robot, url = fake
    bridge = make_bridge(url)
    try:
        bridge.poll_once()
        bridge.on_command(JointState(name=['R3'], position=[math.radians(120)]))
        assert bridge.send_pending() is True
        assert robot.live_json()['pose'] == [135, 45, 45, 135, 0, 120, 0, 180]
    finally:
        bridge.destroy_node()


def test_command_topic_is_coconut_joint_commands(fake):
    robot, url = fake
    bridge = make_bridge(url)
    talker = rclpy.create_node('talker')
    pub = talker.create_publisher(JointState, '/coconut/joint_commands', 10)
    try:
        bridge.poll_once()
        assert spin_until([bridge, talker], lambda: pub.get_subscription_count() > 0)
        pub.publish(JointState(name=['R1'], position=[math.radians(100)]))
        assert spin_until([bridge, talker], bridge.send_pending)
        assert robot.live_json()['pose'][0] == 100
    finally:
        talker.destroy_node()
        bridge.destroy_node()


def test_command_equal_to_current_pose_sends_nothing(fake):
    robot, url = fake
    bridge = make_bridge(url)
    try:
        assert bridge.poll_once() is True
        bridge.on_command(JointState(name=NAMES, position=[math.radians(a) for a in STAND]))
        assert bridge.send_pending() is False
        assert robot.live_json()['cmd'] == ''   # the robot never got a pose
    finally:
        bridge.destroy_node()


def test_unchanged_command_is_sent_once(fake):
    _, url = fake
    bridge = make_bridge(url)
    try:
        bridge.poll_once()
        bridge.on_command(JointState(name=['R1'], position=[math.radians(100)]))
        assert bridge.send_pending() is True
        bridge.on_command(JointState(name=['R1'], position=[math.radians(100)]))
        assert bridge.send_pending() is False
    finally:
        bridge.destroy_node()


def test_out_of_range_command_is_clamped_before_sending(fake):
    robot, url = fake
    bridge = make_bridge(url)
    try:
        bridge.poll_once()
        bridge.on_command(JointState(name=['R1', 'R2'], position=[math.radians(300), float('nan')]))
        assert bridge.send_pending() is True
        assert robot.live_json()['pose'][:2] == [175, 45]
    finally:
        bridge.destroy_node()


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def test_robot_offline_does_not_raise_and_recovers():
    port = free_port()
    bridge = make_bridge(f'http://127.0.0.1:{port}')
    try:
        assert bridge.poll_once() is False
        bridge.on_command(JointState(name=['R1'], position=[math.radians(100)]))
        assert bridge.send_pending() is False        # robot away: nothing sent, no crash
        robot = FakeRobot(demo=False)
        httpd = serve(robot, port=port)
        try:
            assert bridge.poll_once() is True         # robot back
            assert bridge.send_pending() is False     # a command from before the robot's pose was known is dropped
            assert robot.live_json()['cmd'] == ''
            bridge.on_command(JointState(name=['R1'], position=[math.radians(100)]))
            assert bridge.send_pending() is True      # a new command goes out
        finally:
            httpd.shutdown()
            httpd.server_close()
    finally:
        bridge.destroy_node()


def test_robot_offline_publishes_nothing():
    """No reply means no /joint_states message: RViz keeps the last pose, it never gets zeros."""
    bridge = make_bridge(f'http://127.0.0.1:{free_port()}')
    listener = rclpy.create_node('listener_offline')
    got = []
    listener.create_subscription(JointState, '/joint_states', got.append, 10)
    try:
        assert spin_until([bridge, listener], lambda: bridge.count_subscribers('/joint_states') > 0)
        assert bridge.poll_once() is False
        spin_until([bridge, listener], lambda: got, timeout=0.5)
        assert got == []
    finally:
        listener.destroy_node()
        bridge.destroy_node()


def test_command_before_the_first_pose_sends_nothing(fake):
    """Drive mode starting while the robot's first reply is still on its way must not move it."""
    robot, url = fake
    bridge = make_bridge(url)
    try:
        bridge.on_command(JointState(name=NAMES, position=[math.radians(a) for a in STAND]))
        assert bridge.send_pending() is False
        assert robot.live_json()['cmd'] == ''
    finally:
        bridge.destroy_node()


def test_idle_sliders_do_not_fight_the_robot(fake):
    """The robot moves on its own (Wave from its phone page) while the sliders sit still at
    stand and keep republishing it: the bridge must not send stand and cancel the move."""
    robot, url = fake
    bridge = make_bridge(url)
    stand_cmd = JointState(name=NAMES, position=[math.radians(a) for a in STAND])
    wave = [100, 45, 45, 90, 80, 180, 165, 180]
    try:
        assert bridge.poll_once() is True
        bridge.on_command(stand_cmd)
        assert bridge.send_pending() is False
        robot.handle_pose('a=' + ','.join(map(str, wave)))   # the robot waves by itself
        assert bridge.poll_once() is True
        bridge.on_command(stand_cmd)                         # sliders untouched, republished
        assert bridge.send_pending() is False
        assert robot.live_json()['pose'] == wave
    finally:
        bridge.destroy_node()


def test_bad_reply_does_not_raise():
    """A web server that is not Coconut (HTML, wrong JSON) is a warning, not a crash."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class NotCoconut(BaseHTTPRequestHandler):
        def do_GET(self):
            body = b'<html>hello</html>'
            self.send_response(200)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    httpd = ThreadingHTTPServer(('127.0.0.1', 0), NotCoconut)
    threading.Thread(target=httpd.serve_forever, kwargs={'poll_interval': 0.05}, daemon=True).start()
    bridge = make_bridge(f'http://127.0.0.1:{httpd.server_address[1]}')
    try:
        assert bridge.poll_once() is False
    finally:
        bridge.destroy_node()
        httpd.shutdown()
        httpd.server_close()


@pytest.mark.parametrize('name', ['poll_hz', 'command_hz', 'timeout_s'])
def test_rate_or_timeout_of_zero_is_a_clear_error(name):
    with pytest.raises(ValueError, match=name):
        CoconutBridge(parameter_overrides=[Parameter(name, value=0.0)])


def test_whole_numbers_in_settings_are_accepted(fake):
    """`poll_hz: 10` or `zero_offsets_deg: [0, 0, ...]` in the yaml must not stop the node."""
    _, url = fake
    bridge = CoconutBridge(parameter_overrides=[
        Parameter('robot_url', value=url),
        Parameter('poll_hz', value=1),
        Parameter('command_hz', value=1),
        Parameter('timeout_s', value=1),
        Parameter('zero_offsets_deg', value=[0, 0, 0, 0, 0, 0, 0, 0]),
    ])
    try:
        assert bridge.timeout_s == 1.0
        assert bridge.poll_once() is True
    finally:
        bridge.destroy_node()
