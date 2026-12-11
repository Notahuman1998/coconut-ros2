"""Coconut's model in RViz, moved by the real robot (or a fake one).

    ros2 launch coconut_ros2 bridge.launch.py                      # real robot at 192.168.4.1
    ros2 launch coconut_ros2 bridge.launch.py robot_url:=http://192.168.1.42
    ros2 launch coconut_ros2 bridge.launch.py fake:=true           # no robot needed
    ros2 launch coconut_ros2 bridge.launch.py drive:=true          # sliders move the robot
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from coconut_ros2.joint_map import CHANNEL_NAMES, STAND_POSE_DEG

REAL_ROBOT_URL = 'http://192.168.4.1'   # the robot's own Wi-Fi (Coconut_Controller)
FAKE_ROBOT_URL = 'http://127.0.0.1:8080'


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def _nodes(context):
    pkg = get_package_share_directory('coconut_ros2')
    fake = _is_true(context, 'fake')
    url = LaunchConfiguration('robot_url').perform(context) or (FAKE_ROBOT_URL if fake else REAL_ROBOT_URL)

    bridge = Node(
        package='coconut_ros2',
        executable='coconut_bridge',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'bridge.yaml'), {'robot_url': url}],
    )
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'rsp.launch.py'))),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'coconut.rviz')]),
    ]
    if fake:
        # Start the fake robot first, so the bridge does not warn while it boots.
        actions += [Node(package='coconut_ros2', executable='fake_robot', output='screen'),
                    TimerAction(period=1.0, actions=[bridge])]
    else:
        actions.append(bridge)
    if _is_true(context, 'drive'):
        # Sliders start at the stand pose and send to the bridge, not to /joint_states.
        actions.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=[{'zeros': {n: math.radians(d) for n, d in zip(CHANNEL_NAMES, STAND_POSE_DEG)}}],
            remappings=[('joint_states', '/coconut/joint_commands')],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_url', default_value='',
                              description=f'Robot address. Default {REAL_ROBOT_URL}, '
                                          f'or {FAKE_ROBOT_URL} with fake:=true'),
        DeclareLaunchArgument('fake', default_value='false',
                              description='true: start a fake robot (no hardware needed)'),
        DeclareLaunchArgument('drive', default_value='false',
                              description='true: RViz sliders move the robot'),
        OpaqueFunction(function=_nodes),
    ])
