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

# The sliders start at the stand pose (servo degrees, channel order R1 R2 L1 L2 R4 R3 L3 L4).
STAND_DEG = {'R1': 135, 'R2': 45, 'L1': 45, 'L2': 135, 'R4': 0, 'R3': 180, 'L3': 0, 'L4': 180}


def generate_launch_description():
    pkg = get_package_share_directory('coconut_ros2')

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'rsp.launch.py')))

    sliders = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        parameters=[{'zeros': {name: math.radians(deg) for name, deg in STAND_DEG.items()}}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'coconut.rviz')],
    )

    return LaunchDescription([rsp, sliders, rviz])
