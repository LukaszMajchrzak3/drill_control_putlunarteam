import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('drill_control')
    default_config = os.path.join(pkg_share, 'config', 'drill_config.yaml')

    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can0',
        description='Interfejs SocketCAN (np. can0 lub vcan0)'
    )
    action_timeout_arg = DeclareLaunchArgument(
        'action_timeout_sec',
        default_value='5.0',
        description='Domyślny timeout akcji /drill/execute [s]'
    )
    cmd_period_arg = DeclareLaunchArgument(
        'cmd_period_ms',
        default_value='50',
        description='Okres wysyłania ramek sterujących 0x201 [ms]'
    )
    bus_watchdog_arg = DeclareLaunchArgument(
        'bus_watchdog_ms',
        default_value='500',
        description='Próg wykrycia ciszy na magistrali CAN [ms]'
    )
    manual_timeout_arg = DeclareLaunchArgument(
        'manual_timeout_ms',
        default_value='200',
        description='Czas zaniku komend manualnych do powrotu do IDLE [ms]'
    )
    log_file_arg = DeclareLaunchArgument(
        'log_file_path',
        default_value='/tmp/drill_driver.log',
        description='Ścieżka pliku logów zdarzeń sterownika'
    )
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Ścieżka do pliku parametrów YAML'
    )
    monorepo_remaps_arg = DeclareLaunchArgument(
        'monorepo_remaps',
        default_value='true',
        description='Mapuje /estop -> /estop_lock oraz /drill/weight -> /weight zgodnie z SOFTWARE_ARCHITECTURE.md'
    )
    enable_teleop_arg = DeclareLaunchArgument(
        'enable_teleop',
        default_value='false',
        description='Uruchamia lokalnie węzeł drill_teleop_node (domyślnie false, gdy pad działa na stacji operatora)'
    )

    node_params = [
        LaunchConfiguration('config_file'),
        {
            'can_interface': LaunchConfiguration('can_interface'),
            'action_timeout_sec': LaunchConfiguration('action_timeout_sec'),
            'cmd_period_ms': LaunchConfiguration('cmd_period_ms'),
            'bus_watchdog_ms': LaunchConfiguration('bus_watchdog_ms'),
            'manual_timeout_ms': LaunchConfiguration('manual_timeout_ms'),
            'log_file_path': LaunchConfiguration('log_file_path'),
        }
    ]

    monorepo_remappings = [
        ('/estop', '/estop_lock'),
        ('/drill/weight', '/weight'),
    ]

    driver_monorepo = Node(
        package='drill_control',
        executable='drill_driver_node',
        name='drill_driver_node',
        output='screen',
        parameters=node_params,
        remappings=monorepo_remappings,
        condition=IfCondition(LaunchConfiguration('monorepo_remaps')),
    )

    driver_standalone = Node(
        package='drill_control',
        executable='drill_driver_node',
        name='drill_driver_node',
        output='screen',
        parameters=node_params,
        condition=UnlessCondition(LaunchConfiguration('monorepo_remaps')),
    )

    teleop_monorepo = Node(
        package='drill_control',
        executable='drill_teleop_node',
        name='drill_teleop_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
        remappings=[('/estop', '/estop_lock')],
        condition=IfCondition(LaunchConfiguration('enable_teleop')),
    )

    return LaunchDescription([
        can_interface_arg,
        action_timeout_arg,
        cmd_period_arg,
        bus_watchdog_arg,
        manual_timeout_arg,
        log_file_arg,
        config_file_arg,
        monorepo_remaps_arg,
        enable_teleop_arg,
        driver_monorepo,
        driver_standalone,
        teleop_monorepo,
    ])
