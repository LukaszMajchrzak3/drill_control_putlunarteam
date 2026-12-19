import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _env_or_default(name: str, default: str) -> str:
    val = os.environ.get(name, '').strip()
    return val if val else default


def generate_launch_description():
    pkg_share = get_package_share_directory('drill_control')
    default_config = os.path.join(pkg_share, 'config', 'drill_config.yaml')

    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value=_env_or_default('CAN_INTERFACE', 'can0'),
        description='Interfejs SocketCAN (can0 na łaziku lub vcan0 w testach)'
    )
    action_timeout_arg = DeclareLaunchArgument(
        'action_timeout_sec',
        default_value=_env_or_default('ACTION_TIMEOUT_SEC', '30.0'),
        description='Domyślny timeout akcji /drill/execute [s] (ICD_DRILL v1.0: 30.0)'
    )
    cmd_period_arg = DeclareLaunchArgument(
        'cmd_period_ms',
        default_value='50',
        description='Okres wysyłania ramek sterujących 0x201 oraz diagnostyki /drill/state [ms]'
    )
    bus_watchdog_arg = DeclareLaunchArgument(
        'bus_watchdog_ms',
        default_value='500',
        description='Próg wykrycia ciszy na magistrali CAN [ms]'
    )
    manual_timeout_arg = DeclareLaunchArgument(
        'manual_timeout_ms',
        default_value='200',
        description='Czas zaniku komend manualnych do powrotu do IDLE [ms] (rozszerzenie teleop)'
    )
    log_file_arg = DeclareLaunchArgument(
        'log_file_path',
        default_value=_env_or_default('LOG_FILE_PATH', '/tmp/drill_driver.log'),
        description='Ścieżka pliku logów zdarzeń sterownika'
    )
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Ścieżka do pliku parametrów YAML'
    )
    monorepo_remaps_arg = DeclareLaunchArgument(
        'monorepo_remaps',
        default_value=_env_or_default('MONOREPO_REMAPS', 'false'),
        description='Opcjonalny remap /estop -> /estop_lock oraz /drill/weight -> /weight (domyślnie false wg ICD_DRILL v1.0)'
    )
    enable_teleop_arg = DeclareLaunchArgument(
        'enable_teleop',
        default_value='false',
        description='Uruchamia pomocniczy węzeł drill_teleop_node (domyślnie false)'
    )

    node_params = [
        LaunchConfiguration('config_file'),
        {
            'can_interface': ParameterValue(LaunchConfiguration('can_interface'), value_type=str),
            'action_timeout_sec': ParameterValue(LaunchConfiguration('action_timeout_sec'), value_type=float),
            'cmd_period_ms': ParameterValue(LaunchConfiguration('cmd_period_ms'), value_type=int),
            'bus_watchdog_ms': ParameterValue(LaunchConfiguration('bus_watchdog_ms'), value_type=int),
            'manual_timeout_ms': ParameterValue(LaunchConfiguration('manual_timeout_ms'), value_type=int),
            'log_file_path': ParameterValue(LaunchConfiguration('log_file_path'), value_type=str),
        }
    ]

    monorepo_remappings = [
        ('/estop', '/estop_lock'),
        ('/drill/weight', '/weight'),
    ]

    driver_standalone = Node(
        package='drill_control',
        executable='drill_driver_node',
        name='drill_driver_node',
        output='screen',
        parameters=node_params,
        condition=UnlessCondition(LaunchConfiguration('monorepo_remaps')),
    )

    driver_monorepo = Node(
        package='drill_control',
        executable='drill_driver_node',
        name='drill_driver_node',
        output='screen',
        parameters=node_params,
        remappings=monorepo_remappings,
        condition=IfCondition(LaunchConfiguration('monorepo_remaps')),
    )

    teleop_standalone = Node(
        package='drill_control',
        executable='drill_teleop_node',
        name='drill_teleop_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_teleop'), "'.strip().lower() in ('true', '1', 'yes') and ",
            "'", LaunchConfiguration('monorepo_remaps'), "'.strip().lower() not in ('true', '1', 'yes')"
        ])),
    )

    teleop_monorepo = Node(
        package='drill_control',
        executable='drill_teleop_node',
        name='drill_teleop_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
        remappings=[('/estop', '/estop_lock')],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('enable_teleop'), "'.strip().lower() in ('true', '1', 'yes') and ",
            "'", LaunchConfiguration('monorepo_remaps'), "'.strip().lower() in ('true', '1', 'yes')"
        ])),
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
        driver_standalone,
        driver_monorepo,
        teleop_standalone,
        teleop_monorepo,
    ])
