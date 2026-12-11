"""ROS 2 bridge between Coconut's web API and ROS topics.

    robot  GET /api/studio/live  --(poll_hz)-->     /joint_states            (sensor_msgs/JointState)
    robot  GET /api/studio/pose  <--(command_hz)--  /coconut/joint_commands  (sensor_msgs/JointState)

The angles are the ones the robot was told to go to (its servos give no feedback).
The robot clamps every pose itself; the bridge clamps too. Commands wait until the robot's
pose is known, and a pose is sent only when the command changes: the first one only if it
differs from the robot's pose, later ones only if they differ from the previous command.
So sliders left alone never fight the robot (a wave from its phone page, a gait).
"""
import http.client
import urllib.request

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from coconut_ros2.joint_map import CHANNEL_NAMES, command_to_deg, deg_to_rad, parse_live, pose_query

# What can go wrong talking to the robot: no route / timeout / refused (OSError, incl. HTTP
# error codes), a broken HTTP reply, or a reply that is not Coconut's JSON (ValueError).
ROBOT_ERRORS = (OSError, http.client.HTTPException, ValueError)
WARN_EVERY_S = 5.0


class CoconutBridge(Node):
    def __init__(self, **kwargs):
        super().__init__('coconut_bridge', **kwargs)
        self.robot_url = self.declare_parameter('robot_url', 'http://192.168.4.1').value.rstrip('/')
        poll_hz = self._positive('poll_hz', 10.0)
        self.timeout_s = self._positive('timeout_s', 1.0)
        command_hz = self._positive('command_hz', 5.0)
        self.zero_offsets_deg = [float(z) for z in self._number_param('zero_offsets_deg', [0.0] * 8)]
        if len(self.zero_offsets_deg) != 8:
            raise ValueError('zero_offsets_deg needs 8 values (R1 R2 L1 L2 R4 R3 L3 L4)')

        self._robot_deg = None   # last pose read from the robot
        self._target = None      # last pose asked for on /coconut/joint_commands
        self._pending = False    # the target changed and has not reached the robot yet

        self._joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(JointState, 'coconut/joint_commands', self.on_command, 10)
        self.create_timer(1.0 / poll_hz, self.poll_once)
        self.create_timer(1.0 / command_hz, self.send_pending)
        self.get_logger().info(f'Coconut bridge: reading {self.robot_url} at {poll_hz:g} Hz')

    def _number_param(self, name, default):
        """Declare a number setting that also accepts whole numbers (10 as well as 10.0)."""
        return self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value

    def _positive(self, name: str, default: float) -> float:
        value = float(self._number_param(name, default))
        if not value > 0:
            raise ValueError(f'{name} must be above 0, got {value:g}')
        return value

    def _get(self, path: str) -> bytes:
        with urllib.request.urlopen(self.robot_url + path, timeout=self.timeout_s) as reply:
            return reply.read()

    def poll_once(self) -> bool:
        """Read the robot's pose and publish it on /joint_states. False if the robot did not answer."""
        try:
            pose = parse_live(self._get('/api/studio/live'))
        except ROBOT_ERRORS as err:
            self.get_logger().warning(f'No pose from {self.robot_url}: {err}',
                                      throttle_duration_sec=WARN_EVERY_S)
            return False
        self._robot_deg = pose
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(CHANNEL_NAMES)
        msg.position = deg_to_rad(pose, self.zero_offsets_deg)
        self._joint_pub.publish(msg)
        return True

    def on_command(self, msg: JointState) -> None:
        """A new target. Joints the message leaves out keep the previous target."""
        if self._robot_deg is None:
            self.get_logger().warning('No pose from the robot yet: command ignored',
                                      throttle_duration_sec=WARN_EVERY_S)
            return
        previous = self._target if self._target is not None else self._robot_deg
        target = command_to_deg(msg.name, msg.position, previous, self.zero_offsets_deg)
        if target != previous:
            self._pending = True
        self._target = target

    def send_pending(self) -> bool:
        """Send the target to the robot if it changed. False if nothing was sent."""
        if not self._pending:
            return False
        try:
            self._get('/api/studio/pose?' + pose_query(self._target))
        except ROBOT_ERRORS as err:
            self.get_logger().warning(f'Could not send a pose to {self.robot_url}: {err}',
                                      throttle_duration_sec=WARN_EVERY_S)
            return False
        self._pending = False
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoconutBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
