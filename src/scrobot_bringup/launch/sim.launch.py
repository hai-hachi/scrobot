import os
import sys
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, arguments=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(package),
                'launch',
                launch_file,
            )
        ),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def _production_yolo_model_default():
    """Use an explicit environment override, otherwise the published detector YAML."""
    config_path = (
        Path(get_package_share_directory('scrobot_perception'))
        / 'config/yolo_shuttle_detector.yaml'
    )
    with config_path.open('r', encoding='utf-8') as stream:
        detector = yaml.safe_load(stream)
    try:
        configured = str(
            detector['yolo_shuttle_detector']['ros__parameters'].get(
                'model_path', ''
            )
        ).strip()
    except (TypeError, KeyError, AttributeError) as exc:
        raise RuntimeError(
            f'Invalid production YOLO detector configuration: {config_path}'
        ) from exc
    # Keep the legacy environment variable as an explicit override.
    return os.environ.get('SCROBOT_YOLO_MODEL', '').strip() or configured


def generate_launch_description():
    # Same installed simulation-only YAML read by simulation.launch.py.
    # This controls whether Collision Monitor goes straight to diff_drive,
    # or through the optional closed-loop wheel RPM response surrogate.
    calibration_path = (
        Path(get_package_share_directory('scrobot_simulation'))
        / 'config/mobility_calibration.yaml'
    )
    with calibration_path.open('r', encoding='utf-8') as stream:
        mobility = yaml.safe_load(stream)
    if not isinstance(mobility, dict) or mobility.get('schema_version') != 1:
        raise RuntimeError(f'Invalid Mobility Lab published config: {calibration_path}')
    sys.path.insert(0, str(Path(get_package_share_directory('scrobot_simulation')) / 'launch'))
    from odometry_rate_config import load_rates, load_pipeline, prepare_configurations
    sim_pkg = Path(get_package_share_directory('scrobot_simulation'))
    odometry_config = sim_pkg / 'config/odometry_calibration.yaml'
    odometry_document = yaml.safe_load(odometry_config.read_text(encoding='utf-8'))
    rates = load_rates(odometry_config)
    pipeline = load_pipeline(odometry_config)
    pipeline_options = (
        {'pipeline': pipeline}
        if isinstance(odometry_document, dict) and 'pipeline' in odometry_document
        else {}
    )
    generated_odometry = prepare_configurations(
        rates,
        Path(get_package_share_directory('scrobot_control')) / 'config/controllers.yaml',
        Path(get_package_share_directory('scrobot_localization')) / 'config/ekf.yaml',
        **pipeline_options,
    )
    motor = mobility['motor']
    if motor['model'] not in ('baseline', 'first_order'):
        raise RuntimeError(f"Invalid simulation motor model: {motor['model']}")
    motor_model_enabled = motor['model'] == 'first_order'
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')
    mission_enabled = LaunchConfiguration('mission_enabled')
    mission_autostart = LaunchConfiguration('mission_autostart')
    global_localization_enabled = LaunchConfiguration('global_localization_enabled')
    tag_search_angular_velocity = LaunchConfiguration('tag_search_angular_velocity')
    tag_search_hold_after_lock = LaunchConfiguration('tag_search_hold_after_lock')
    use_magnetometer = LaunchConfiguration('use_magnetometer')
    use_madgwick = LaunchConfiguration('use_madgwick')

    model_path = LaunchConfiguration('model_path')
    device = LaunchConfiguration('device')
    publish_debug_image = LaunchConfiguration('publish_debug_image')
    enable_yolo = LaunchConfiguration('enable_yolo')

    shuttle_mode = LaunchConfiguration('shuttle_mode')
    shuttle_count = LaunchConfiguration('shuttle_count')
    shuttle_seed = LaunchConfiguration('shuttle_seed')

    robot_x = LaunchConfiguration('robot_x')
    robot_y = LaunchConfiguration('robot_y')
    robot_z = LaunchConfiguration('robot_z')
    robot_yaw = LaunchConfiguration('robot_yaw')

    return_to_idle = LaunchConfiguration('return_to_idle')

    stack_delay = LaunchConfiguration('stack_delay')
    shuttle_delay = LaunchConfiguration('shuttle_delay')
    mission_delay = LaunchConfiguration('mission_delay')

    simulation = include(
        'scrobot_simulation',
        'simulation.launch.py',
        {
            'use_sim_time': use_sim_time,
            'headless': headless,
            'world': world,
            'x': robot_x,
            'y': robot_y,
            'z': robot_z,
            'yaw': robot_yaw,
            'enable_magnetometer': use_magnetometer,
        },
    )

    control = include(
        'scrobot_control',
        'control_stack.launch.py',
        {
            'use_sim_time': use_sim_time,
            'collision_monitor_output': (
                '/cmd_vel_motor_target' if motor_model_enabled
                else '/diff_drive_controller/cmd_vel'
            ),
        },
    )

    # This path is simulation-only. It never appears in robot.launch.py.
    # The physical STM32 already includes its closed-loop motor PID and must
    # not have a second response filter applied.
    sim_motor_response = Node(
        package='scrobot_simulation',
        executable='sim_motor_response',
        name='sim_motor_response',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'tau_left': float(motor['tau_left']),
            'tau_right': float(motor['tau_right']),
            'gain_left': float(motor['gain_left']),
            'gain_right': float(motor['gain_right']),
            'command_timeout': 0.4,
        }],
    ) if motor_model_enabled else None

    local_localization = include(
        'scrobot_localization',
        'localization.launch.py',
        {
            'use_sim_time': use_sim_time,
            'use_magnetometer': use_magnetometer,
            'use_madgwick': use_madgwick,
            'ekf_params': generated_odometry['ekf_params'],
        },
    )

    global_localization = include(
        'scrobot_localization',
        'global_localization.launch.py',
        {
            'use_sim_time': use_sim_time,
            'search_angular_velocity': tag_search_angular_velocity,
            'hold_after_lock': tag_search_hold_after_lock,
        },
        condition=IfCondition(global_localization_enabled),
    )

    perception = include(
        'scrobot_perception',
        'perception.launch.py',
        {
            'use_sim_time': use_sim_time,
            'enable_yolo': enable_yolo,
            'model_path': model_path,
            'device': device,
            'publish_debug_image': publish_debug_image,
        },
    )

    shuttles = include(
        'scrobot_simulation',
        'spawn_shuttles.launch.py',
        {
            'mode': shuttle_mode,
            'count': shuttle_count,
            'seed': shuttle_seed,
            'batch': shuttle_seed,
        },
    )

    mission = include(
        'scrobot_mission',
        'sweep_mission.launch.py',
        {
            'use_sim_time': use_sim_time,
            'autostart': mission_autostart,
            'return_to_idle': return_to_idle,
            'idle_x': robot_x,
            'idle_y': robot_y,
            'idle_yaw': robot_yaw,
        },
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
        ),
        # Optional lab overrides; the standard production launch remains
        # GUI-on, production-world and mission-on by default.
        DeclareLaunchArgument('headless', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument(
            'world',
            default_value=str(
                Path(get_package_share_directory('scrobot_simulation'))
                / 'worlds/badminton_court.sdf'),
        ),
        DeclareLaunchArgument('mission_enabled', default_value='true',
                              choices=['true', 'false']),
        # Full-stack idle performance test uses mission_autostart:=false to
        # launch Nav2 and collection components without initiating movement.
        DeclareLaunchArgument('mission_autostart', default_value='true',
                              choices=['true', 'false']),
        # The standard full-simulation launch keeps the on-demand global
        # localizer optional; Mission Lab enables its production action servers.
        DeclareLaunchArgument('global_localization_enabled', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('tag_search_angular_velocity', default_value='0.45'),
        DeclareLaunchArgument('tag_search_hold_after_lock', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument(
            'use_magnetometer',
            default_value=str(pipeline['nodes']['magnetometer']).lower(),
            choices=['true', 'false'],
            description=(
                'Enable the published Odometry Lab magnetometer source and Madgwick magnetic fusion.'
            ),
        ),
        DeclareLaunchArgument(
            'use_madgwick',
            default_value=str(pipeline['nodes']['madgwick']).lower(),
            choices=['true', 'false'],
            description='Use Madgwick orientation, or fuse the raw IMU feedthrough in the EKF.',
        ),
        DeclareLaunchArgument('enable_yolo', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument(
            'model_path',
            default_value=_production_yolo_model_default(),
            description=(
                'Production shuttle YOLO model. Explicit launch arguments and '
                'SCROBOT_YOLO_MODEL override the published detector YAML.'
            ),
        ),
        DeclareLaunchArgument(
            'device',
            default_value='0',
            description='Ultralytics inference device.',
        ),
        DeclareLaunchArgument(
            'publish_debug_image',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'Publish annotated YOLO RGB to '
                '/perception/shuttle_debug/image for RQt/presentation capture.'
            ),
        ),

        DeclareLaunchArgument(
            'shuttle_mode',
            default_value='mixed',
            choices=['random', 'cluster', 'mixed'],
        ),
        DeclareLaunchArgument(
            'shuttle_count',
            default_value='50',
            description='Number of shuttles in the final mission layout.',
        ),
        DeclareLaunchArgument(
            'shuttle_seed',
            default_value='20261003',
            description='Repeatable shuttle-layout seed.',
        ),

        # Preserve the validated regression start by default. For presentation
        # recording, override these with the designated top-right idle pose
        # (8.19, 1.70, 3.14159) and set return_to_idle:=true.
        DeclareLaunchArgument('robot_x', default_value='2.0'),
        DeclareLaunchArgument('robot_y', default_value='3.05'),
        DeclareLaunchArgument('robot_z', default_value='0.003'),
        DeclareLaunchArgument('robot_yaw', default_value='3.14159'),

        DeclareLaunchArgument(
            'return_to_idle',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'After the sweep, use Nav2 to return to the original spawn/idle '
                'pose before publishing COMPLETE.'
            ),
        ),
        DeclareLaunchArgument('stack_delay', default_value='4.0'),
        DeclareLaunchArgument('shuttle_delay', default_value='5.0'),
        DeclareLaunchArgument(
            'mission_delay',
            default_value='15.0',
            description=(
                'Delay so the 50-shuttle spawn, sensors, controllers, '
                'perception, and evaluator are ready before mission autostart.'
            ),
        ),

        simulation,
        *([sim_motor_response] if sim_motor_response is not None else []),
        TimerAction(
            period=stack_delay,
            actions=[
                control,
                local_localization,
                perception,
                global_localization,
            ],
        ),
        TimerAction(period=shuttle_delay, actions=[shuttles]),
        TimerAction(period=mission_delay, actions=[mission],
                    condition=IfCondition(mission_enabled)),
    ])
