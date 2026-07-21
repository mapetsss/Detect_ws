from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    auto_arm_enabled = LaunchConfiguration("auto_arm_enabled")
    auto_start = LaunchConfiguration("auto_start")

    args = [
        DeclareLaunchArgument(
            "config_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("px4_offboard_mission"),
                "config",
                "wildlife_mission.yaml",
            ]),
        ),
        DeclareLaunchArgument("auto_arm_enabled", default_value="true"),
        DeclareLaunchArgument("auto_start", default_value="false"),
    ]

    node = Node(
        package="px4_offboard_mission",
        executable="wildlife_mission_node",
        name="wildlife_mission_node",
        output="screen",
        parameters=[
            config_file,
            {
                "auto_arm_enabled": auto_arm_enabled,
                "auto_start": auto_start,
            },
        ],
    )

    return LaunchDescription(args + [node])
