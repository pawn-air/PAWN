import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value=os.environ.get('PAWN_VISION_DRONE_ID', '1'),
        description='ID of the drone (e.g. 1, 2) for multi-drone namespacing',
    )
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value=os.environ.get('PAWN_VISION_MODE', 'multiplexed'),
        description='Processing mode: multiplexed (real-time) or synchronous',
    )
    infer_width_arg = DeclareLaunchArgument(
        'infer_width',
        default_value=os.environ.get('PAWN_VISION_INFER_WIDTH', '640'),
        description='Inference width in pixels (e.g. 640, 480, 416; 0 = native frame width)',
    )
    enabled_modules_arg = DeclareLaunchArgument(
        'enabled_modules',
        default_value=os.environ.get('PAWN_VISION_MODULES', 'auto'),
        description='Module list override (auto = use boolean flags, all, none, or comma-separated list)',
    )
    enable_human_animal_arg = DeclareLaunchArgument(
        'enable_human_animal',
        default_value=os.environ.get('PAWN_VISION_ENABLE_HUMAN_ANIMAL', 'true'),
        description='Enable Module 1 (Human & Pet Detection + Pose)',
    )
    enable_fire_smoke_arg = DeclareLaunchArgument(
        'enable_fire_smoke',
        default_value=os.environ.get('PAWN_VISION_ENABLE_FIRE_SMOKE', 'true'),
        description='Enable Module 2 (Flame & Smoke Detection)',
    )
    enable_hazard_signs_arg = DeclareLaunchArgument(
        'enable_hazard_signs',
        default_value=os.environ.get('PAWN_VISION_ENABLE_HAZARD_SIGNS', 'true'),
        description='Enable Module 3 (ISO 7010 / GHS Hazard Signs)',
    )
    enable_structural_arg = DeclareLaunchArgument(
        'enable_structural',
        default_value=os.environ.get('PAWN_VISION_ENABLE_STRUCTURAL', 'true'),
        description='Enable Module 4 (Structural Cracks & Heavy Damage)',
    )
    stats_log_period_arg = DeclareLaunchArgument(
        'stats_log_period_sec',
        default_value=os.environ.get('PAWN_VISION_STATS_LOG_SEC', '5.0'),
        description='Periodic FPS & end-to-end latency log interval in seconds (0 = disable)',
    )

    drone_id = LaunchConfiguration('drone_id')
    mode = LaunchConfiguration('mode')
    infer_width = LaunchConfiguration('infer_width')
    enabled_modules = LaunchConfiguration('enabled_modules')
    enable_human_animal = LaunchConfiguration('enable_human_animal')
    enable_fire_smoke = LaunchConfiguration('enable_fire_smoke')
    enable_hazard_signs = LaunchConfiguration('enable_hazard_signs')
    enable_structural = LaunchConfiguration('enable_structural')
    stats_log_period_sec = LaunchConfiguration('stats_log_period_sec')

    vision_node = Node(
        package='pawn_vision',
        executable='vision_node',
        name='pawn_vision_node',
        namespace=['drone_', drone_id],
        parameters=[{
            'drone_id': ParameterValue(drone_id, value_type=int),
            'mode': mode,
            'infer_width': ParameterValue(infer_width, value_type=int),
            'enabled_modules': ParameterValue(enabled_modules, value_type=str),
            'enable_human_animal': ParameterValue(enable_human_animal, value_type=bool),
            'enable_fire_smoke': ParameterValue(enable_fire_smoke, value_type=bool),
            'enable_hazard_signs': ParameterValue(enable_hazard_signs, value_type=bool),
            'enable_structural': ParameterValue(enable_structural, value_type=bool),
            'stats_log_period_sec': ParameterValue(stats_log_period_sec, value_type=float),
        }],
        output='screen',
    )

    return LaunchDescription([
        drone_id_arg,
        mode_arg,
        infer_width_arg,
        enabled_modules_arg,
        enable_human_animal_arg,
        enable_fire_smoke_arg,
        enable_hazard_signs_arg,
        enable_structural_arg,
        stats_log_period_arg,
        vision_node,
    ])
