"""ROS 2 bridge between Coconut's web API and ROS topics.

    robot  GET /api/studio/live  --(poll_hz)-->     /joint_states            (sensor_msgs/JointState)
    robot  GET /api/studio/pose  <--(command_hz)--  /coconut/joint_commands  (sensor_msgs/JointState)

The angles are the ones the robot was told to go to (its servos give no feedback).
The robot clamps every pose itself; the bridge clamps too, and sends a pose only when it
differs from the last one sent (or, before the first send, from the robot's own pose).
"""
import http.client
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from coconut_ros2.joint_map import (CHANNEL_NAMES, STAND_POSE_DEG, command_to_deg, deg_to_rad,
                                    parse_live, pose_query)

# What can go wrong talking to the robot: no route / timeout / refused (OSError, incl. HTTP
# error codes), a broken HTTP reply, or a reply that is not Coconut's JSON (ValueError).
ROBOT_ERRORS = (OSError, http.client.HTTPException, ValueError)
WARN_EVERY_S = 5.0


class CoconutBridge(Node):
    def __init__(self, **kwargs):
        super().__init__('coconut_bridge', **kwargs)
        self.robot_url = self.declare_parameter('robot_url', 'http://192.168.4.1').value.rstrip('/')
        poll_hz = self.declare_parameter('poll_hz', 10.0).value
        self.timeout_s = self.declare_parameter('timeout_s', 0.5).value
        command_hz = self.declare_parameter('command_hz', 5.0).value
        self.zero_offsets_deg = list(self.declare_parameter('zero_offsets_deg', [0.0] * 8).value)
        if len(self.zero_offsets_deg) != 8:
            raise ValueError('zero_offsets_deg needs 8 values (R1 R2 L1 L2 R4 R3 L3 L4)')

        self._robot_deg = None   # last pose read from the robot
        self._target = None      # last pose asked for on /coconut/joint_commands
        self._last_sent = None   # last pose sent to the robot

        self._joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(JointState, 'coconut/joint_commands', self.on_command, 10)
        self.create_timer(1.0 / poll_hz, self.poll_once)
        self.create_timer(1.0 / command_hz, self.send_pending)
        self.get_logger().info(f'Coconut bridge: reading {self.robot_url} at {poll_hz:g} Hz')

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
        """A new target. Joints the message leaves out keep the last target (or the robot's pose)."""
        base = self._target or self._robot_deg or list(STAND_POSE_DEG)
        self._target = command_to_deg(msg.name, msg.position, base, self.zero_offsets_deg)

    def send_pending(self) -> bool:
        """Send the target to the robot if it changed. False if nothing was sent."""
        if self._target is None:
            return False
        reference = self._last_sent if self._last_sent is not None else self._robot_deg
        if self._target == reference:
            return False
        try:
            self._get('/api/studio/pose?' + pose_query(self._target))
        except ROBOT_ERRORS as err:
            self.get_logger().warning(f'Could not send a pose to {self.robot_url}: {err}',
                                      throttle_duration_sec=WARN_EVERY_S)
            return False
        self._last_sent = list(self._target)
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
