from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("takeoff_x_m", default_value="0.0"),
        DeclareLaunchArgument("takeoff_y_m", default_value="0.0"),
        DeclareLaunchArgument("flight_altitude_m", default_value="1.4"),
        DeclareLaunchArgument("orbit_radius_m", default_value="1.024"),
        DeclareLaunchArgument("turn_count", default_value="1"),
        DeclareLaunchArgument("turn_duration_per_circle_s", default_value="10.0"),
        DeclareLaunchArgument("position_tolerance_m", default_value="0.15"),
        DeclareLaunchArgument("setpoint_rate_hz", default_value="20.0"),
        DeclareLaunchArgument("prestream_time_s", default_value="3.0"),
        DeclareLaunchArgument("pose_timeout_s", default_value="2.5"),
        DeclareLaunchArgument("mode_retry_period_s", default_value="1.0"),
        DeclareLaunchArgument("land_mode", default_value="AUTO.LAND"),
        DeclareLaunchArgument("setpoint_frame_id", default_value="map"),
    ]

    node = Node(
        package="ceshi_raoquan",
        executable="raoquan_node",
        name="ceshi_raoquan",
        output="screen",
        parameters=[{
            "takeoff_x_m": LaunchConfiguration("takeoff_x_m"),
            "takeoff_y_m": LaunchConfiguration("takeoff_y_m"),
            "flight_altitude_m": LaunchConfiguration("flight_altitude_m"),
            "orbit_radius_m": LaunchConfiguration("orbit_radius_m"),
            "turn_count": LaunchConfiguration("turn_count"),
            "turn_duration_per_circle_s": LaunchConfiguration("turn_duration_per_circle_s"),
            "position_tolerance_m": LaunchConfiguration("position_tolerance_m"),
            "setpoint_rate_hz": LaunchConfiguration("setpoint_rate_hz"),
            "prestream_time_s": LaunchConfiguration("prestream_time_s"),
            "pose_timeout_s": LaunchConfiguration("pose_timeout_s"),
            "mode_retry_period_s": LaunchConfiguration("mode_retry_period_s"),
            "land_mode": LaunchConfiguration("land_mode"),
            "setpoint_frame_id": LaunchConfiguration("setpoint_frame_id"),
        }],
    )

    return LaunchDescription(args + [node])
