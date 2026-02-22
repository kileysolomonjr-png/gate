from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    camera_node = Node(
        package='gate_cam_demo',
        executable='camera_gate_node',
        name='camera_gate_node',
        output='screen',
        parameters=[{'image_topic': '/color/image_raw', 'publish_debug_image': True}],
    )

    ld.add_action(camera_node)

    return ld
