from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('car_vision'), 'config', 'car_vision.yaml']
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config',
                default_value=default_config,
                description='唯一的节点参数文件。',
            ),
            Node(
                package='car_vision',
                executable='car_vision_node',
                name='car_vision',
                output='screen',
                parameters=[LaunchConfiguration('config')],
            ),
        ]
    )
