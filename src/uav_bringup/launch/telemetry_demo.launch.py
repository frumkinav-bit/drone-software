"""Демо: тестовые данные -> telemetry_node -> журнал CSV, диагностика и заглушка автопилота.

Запускать из корня репозитория.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # Аргументы запуска: их можно менять в командной строке (csv_path:=... rate_hz:=...)
        DeclareLaunchArgument('csv_path', default_value='data/test/sample_telemetry.csv'),
        DeclareLaunchArgument('rate_hz', default_value='1.0'),
        DeclareLaunchArgument('uav_id', default_value='uav_01'),
        # Минимальный уровень сообщений в журнале событий: DEBUG, INFO, WARN, ERROR или FATAL
        DeclareLaunchArgument('min_level', default_value='INFO'),
        DeclareLaunchArgument('record_bag', default_value='false'),  # true — ещё и писать rosbag2

        Node(
            package='uav_autopilot',
            executable='test_data_player',
            name='test_data_player',
            output='screen',  # выводить сообщения узла в терминал
            parameters=[{
                'csv_path': ParameterValue(LaunchConfiguration('csv_path'), value_type=str),
                'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
            }],
        ),
        Node(
            package='uav_telemetry',
            executable='telemetry_node',
            name='telemetry_node',
            output='screen',
            respawn=True,        # если узел упал, launch перезапустит его
            respawn_delay=2.0,   # через 2 секунды
            parameters=[{
                'uav_id': ParameterValue(LaunchConfiguration('uav_id'), value_type=str),
            }],
        ),
        Node(
            package='uav_telemetry',
            executable='mission_monitor',
            name='mission_monitor',
            output='screen',
            respawn=True,        # если узел упал, launch перезапустит его
            respawn_delay=2.0,   # через 2 секунды
        ),
        Node(
            package='uav_telemetry',
            executable='telemetry_logger',
            name='telemetry_logger',
            output='screen',
            respawn=True,        # если узел упал, launch перезапустит его
            respawn_delay=2.0,   # через 2 секунды
        ),
        Node(
            package='uav_telemetry',
            executable='diagnostics_node',
            name='diagnostics_node',
            output='screen',
            respawn=True,        # если узел упал, launch перезапустит его
            respawn_delay=2.0,   # через 2 секунды
        ),
        # Заглушка автопилота: принимает команды из /uav/command и пишет их в журнал
        Node(
            package='uav_autopilot',
            executable='autopilot_bridge',
            name='autopilot_bridge',
            output='screen',
            parameters=[{'source': 'stub'}],
        ),
        # Общий журнал событий: все сообщения узлов из /rosout -> telemetry_logs/events_*.csv
        Node(
            package='uav_telemetry',
            executable='event_logger',
            name='event_logger',
            output='screen',
            respawn=True,        # если узел упал, launch перезапустит его
            respawn_delay=2.0,   # через 2 секунды
            parameters=[{'min_level': ParameterValue(LaunchConfiguration('min_level'), value_type=str)}],
        ),
        # Необязательная запись всех тем в rosbag2: record_bag:=true (папка bags/ в текущей директории)
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', 'bags/' + 'run', '/uav/raw_state', '/uav/telemetry', '/diagnostics'],
            condition=IfCondition(LaunchConfiguration('record_bag')),
            output='screen',
        ),
    ])
