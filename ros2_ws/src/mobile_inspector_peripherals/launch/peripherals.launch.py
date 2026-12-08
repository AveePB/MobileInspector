"""Peripherals controller node + static transform base_footprint -> IMU frame.

    ros2 launch mobile_inspector_peripherals peripherals.launch.py

IMU mounting (from the robot): board X arrow points RIGHT, Y arrow points FORWARD, Z up.
ROS (REP-103) wants x forward, y left, z up, so the IMU frame is the base frame rotated by -90 deg
about z: imu_yaw = -1.5708. The position (imu_x/y/z) defaults to zeros as a PLACEHOLDER; a few
centimetres of error do not matter for the gyro. Set PUBLISH_STATIC_TF = False once the robot
description publishes this transform. IMU_FRAME must match IMU_FRAME in peripherals_node.py.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

# --- launch configuration (edit here instead of launch args / YAML) ----------
PUBLISH_STATIC_TF = True
PARENT_FRAME = 'base_footprint'
IMU_FRAME = 'peripherals_imu_link'

IMU_X = '0.0'          # [m] forward of the parent frame (placeholder)
IMU_Y = '0.0'          # [m] left of the parent frame (placeholder)
IMU_Z = '0.0'          # [m] above the parent frame (placeholder)
IMU_YAW = '-1.5708'    # [rad] board X right + Y forward = base rotated by -90 deg
# -----------------------------------------------------------------------------


def generate_launch_description():
    actions = [
        Node(
            package='mobile_inspector_peripherals',
            executable='peripherals_node',
            name='peripherals',
            output='screen',
        ),
    ]

    if PUBLISH_STATIC_TF:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='peripherals_imu_static_tf',
                arguments=[
                    '--x', IMU_X, '--y', IMU_Y, '--z', IMU_Z,
                    '--yaw', IMU_YAW, '--pitch', '0', '--roll', '0',
                    '--frame-id', PARENT_FRAME, '--child-frame-id', IMU_FRAME,
                ],
            )
        )

    return LaunchDescription(actions)