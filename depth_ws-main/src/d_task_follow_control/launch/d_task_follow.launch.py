from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _start_mission_nodes(event, context, mission_nodes):
    if context.is_shutdown:
        return []
    if event.returncode != 0:
        raise RuntimeError(
            f'radar readiness gate exited with code {event.returncode}')
    return mission_nodes


def generate_launch_description():
    control_config = PathJoinSubstitution([
        FindPackageShare('d_task_follow_control'),
        'config',
        'd_task_follow_control.yaml',
    ])
    vision_config = PathJoinSubstitution([
        FindPackageShare('car_vision'),
        'config',
        'car_vision.yaml',
    ])

    radar_manager = Node(
        package='d_task_follow_control',
        executable='radar_localization_manager',
        name='radar_localization_manager',
        output='screen',
        parameters=[LaunchConfiguration('control_config')],
    )
    radar_ready_gate = Node(
        package='d_task_follow_control',
        executable='radar_ready_gate',
        name='radar_ready_gate',
        output='screen',
        parameters=[{
            'ready_topic': LaunchConfiguration('radar_ready_topic'),
            'timeout_s': ParameterValue(
                LaunchConfiguration('radar_ready_timeout_s'),
                value_type=float,
            ),
        }],
    )
    mission_nodes = [
        Node(
            package='car_vision',
            executable='car_vision_node',
            name='car_vision',
            output='screen',
            parameters=[LaunchConfiguration('vision_config')],
            condition=IfCondition(LaunchConfiguration('start_vision')),
        ),
        Node(
            package='d_task_follow_control',
            executable='servo_driver_node',
            name='servo_driver_node',
            output='screen',
            parameters=[LaunchConfiguration('control_config')],
            condition=IfCondition(LaunchConfiguration('start_servo')),
        ),
        Node(
            package='d_task_follow_control',
            executable='d_task_follow_control_node',
            name='d_task_follow_control',
            output='screen',
            parameters=[LaunchConfiguration('control_config')],
        ),
        Node(
            package='d_task_follow_control',
            executable='nanodap_mission_trigger',
            name='nanodap_mission_trigger',
            output='screen',
            parameters=[LaunchConfiguration('control_config')],
            condition=IfCondition(
                LaunchConfiguration('start_nanodap_trigger')),
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'control_config',
            default_value=control_config,
            description='Mission controller parameter file.',
        ),
        DeclareLaunchArgument(
            'vision_config',
            default_value=vision_config,
            description='D435 detector parameter file.',
        ),
        DeclareLaunchArgument(
            'radar_ready_topic',
            default_value='/radar_localization/ready',
            description='Bool topic that releases all mission-side nodes.',
        ),
        DeclareLaunchArgument(
            'radar_ready_timeout_s',
            default_value='120.0',
            description='Fail startup if radar readiness takes longer.',
        ),
        DeclareLaunchArgument(
            'start_vision',
            default_value='true',
            description='Start the vision node after radar readiness.',
        ),
        DeclareLaunchArgument(
            'start_servo',
            default_value='true',
            description='Start the servo node after radar readiness.',
        ),
        DeclareLaunchArgument(
            'start_nanodap_trigger',
            default_value='true',
            description='Start the NanoDAP node after radar readiness.',
        ),
        RegisterEventHandler(OnProcessExit(
            target_action=radar_ready_gate,
            on_exit=lambda event, context: _start_mission_nodes(
                event, context, mission_nodes),
        )),
        radar_manager,
        radar_ready_gate,
    ])
