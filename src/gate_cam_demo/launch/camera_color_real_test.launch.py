from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    gate_cam_share = get_package_share_directory('gate_cam_demo')
    depthai_share = get_package_share_directory('depthai_ros_driver')

    default_params = os.path.join(gate_cam_share, 'config', 'oak_rgb_color_test.yaml')
    depthai_launch = os.path.join(depthai_share, 'launch', 'camera.launch.py')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='DepthAI camera params file for real color test',
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/oak/rgb/image_raw',
        description='Image topic consumed by camera_color_test_node',
    )

    camera_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(depthai_launch),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'rectify_rgb': 'false',
            'enable_depth': 'false',
            'enable_color': 'true',
        }.items(),
    )

    color_test = Node(
        package='gate_cam_demo',
        executable='camera_color_test_node',
        name='camera_color_test_node',
        output='screen',
        parameters=[{'image_topic': LaunchConfiguration('image_topic')}],
    )

    return LaunchDescription(
        [
            params_file_arg,
            image_topic_arg,
            camera_driver,
            color_test,
        ]
    )
