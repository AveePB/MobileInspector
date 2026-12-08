from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    csi_camera_node = Node(
        package='mobile_inspector_vision',
        executable='csi_camera_node',
        name='arducam_csi_node',
        output='screen',
    )

    yolo_detector_node = Node(
        package='mobile_inspector_vision',
        executable='yolo_detector_node',
        name='yolo_detector_node',
        output='screen',
    )

    return LaunchDescription([
        csi_camera_node,
        yolo_detector_node,
    ])