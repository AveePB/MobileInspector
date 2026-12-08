"""Cobra Flex base driver.

    ros2 launch mobile_inspector_base base.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mobile_inspector_base',
            executable='cobra_flex_driver_node',
            name='cobra_flex_driver',
            output='screen',
        ),
    ])