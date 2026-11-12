"""Run offline map processing with the package's default YAML."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import ExecutableInPackage, FindPackageShare


def _process(context):
    command = [
        ExecutableInPackage(package='voxel_map_tools', executable='process_map'),
        '--config', LaunchConfiguration('config').perform(context),
    ]
    if IfCondition(LaunchConfiguration('overwrite')).evaluate(context):
        command.append('--overwrite')
    return [ExecuteProcess(cmd=command, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=PathJoinSubstitution([
                FindPackageShare('voxel_map_tools'), 'config', 'default.yaml']),
            description='Offline map processing YAML file.'),
        DeclareLaunchArgument(
            'overwrite', default_value='false',
            description='Replace existing outputs owned by this tool.'),
        OpaqueFunction(function=_process),
    ])
