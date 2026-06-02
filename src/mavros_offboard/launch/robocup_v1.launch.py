from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    param1_arg = DeclareLaunchArgument("param1", default_value="2")
    param2_arg = DeclareLaunchArgument("param2", default_value="3")
    param3_arg = DeclareLaunchArgument("param3", default_value="2")
    param4_arg = DeclareLaunchArgument("param4", default_value="10")
    pose_timeout_arg = DeclareLaunchArgument("pose_timeout_s", default_value="1.0")

    node = Node(
        package="mavros_offboard",
        executable="robocup_v1",
        name="mavros_offboard_node",
        output="screen",
        parameters=[
            {
                "param1": LaunchConfiguration("param1"),
                "param2": LaunchConfiguration("param2"),
                "param3": LaunchConfiguration("param3"),
                "param4": LaunchConfiguration("param4"),
                "pose_timeout_s": LaunchConfiguration("pose_timeout_s"),
            }
        ],
    )

    return LaunchDescription(
        [
            param1_arg,
            param2_arg,
            param3_arg,
            param4_arg,
            pose_timeout_arg,
            node,
        ]
    )
