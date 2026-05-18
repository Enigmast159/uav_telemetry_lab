"""Launch the existing project telemetry pipeline together with the lab node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    terrain_share = get_package_share_directory('terrain_mapping_system')
    lab_share = get_package_share_directory('uav_telemetry_lab')

    config_path = os.path.join(lab_share, 'config', 'telemetry_processor.yaml')
    mission_config = os.path.join(terrain_share, 'config', 'mission_controller.yaml')

    enable_mission_control_arg = DeclareLaunchArgument(
        'enable_mission_control',
        default_value='true',
        description='Launch the existing mission_controller to generate real vehicle motion.',
    )
    dry_run_arg = DeclareLaunchArgument(
        'dry_run',
        default_value='false',
        description='Pass through to terrain_mapping_system/mission_control.launch.py.',
    )
    world_name_arg = DeclareLaunchArgument(
        'world_name',
        default_value='random_terrain_ardupilot',
        description='Gazebo world used by the existing sim bridge.',
    )
    model_name_arg = DeclareLaunchArgument(
        'model_name',
        default_value='iris_with_ardupilot',
        description='Vehicle model name used by the existing sim bridge.',
    )

    sim_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(terrain_share, 'launch', 'sim_bridge.launch.py')),
        launch_arguments={
            'world_name': LaunchConfiguration('world_name'),
            'model_name': LaunchConfiguration('model_name'),
        }.items(),
    )

    mission_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(terrain_share, 'launch', 'mission_control.launch.py')),
        launch_arguments={
            'config_file': mission_config,
            'dry_run': LaunchConfiguration('dry_run'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_mission_control')),
    )

    telemetry_processor = Node(
        package='uav_telemetry_lab',
        executable='telemetry_processor',
        name='telemetry_processor',
        output='screen',
        parameters=[
            config_path,
            {'use_sim_time': True},
        ],
        remappings=[
            ('input_pose', '/terrain_mapping/vehicle/pose'),
            ('mission_state', '/terrain_mapping/mission/state'),
            ('processed_telemetry', '/lab/telemetry/processed'),
            ('telemetry_warning', '/lab/telemetry/warning'),
            ('telemetry_status', '/lab/telemetry/status'),
        ],
    )

    return LaunchDescription([
        enable_mission_control_arg,
        dry_run_arg,
        world_name_arg,
        model_name_arg,
        sim_bridge,
        mission_control,
        telemetry_processor,
    ])
