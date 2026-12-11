"""Coconut's model in RViz, moved by sliders. No robot needed.

    ros2 launch coconut_ros2 view.launch.py      (or, on the Mac: make view)
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from coconut_ros2.joint_map import CHANNEL_NAMES, STAND_POSE_DEG


def generate_launch_description():
    pkg = get_package_share_directory('coconut_ros2')

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'rsp.launch.py')))

    sliders = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        # The sliders start at the stand pose.
        parameters=[{'zeros': {n: math.radians(d) for n, d in zip(CHANNEL_NAMES, STAND_POSE_DEG)}}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'coconut.rviz')],
    )

    return LaunchDescription([rsp, sliders, rviz])
