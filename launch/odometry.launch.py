# SPDX-License-Identifier: MIT
"""Launch the local odometry node with a sensor preset and optional overrides."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def make_node(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    config = Path(get_package_share_directory('fastlio2rv')) / 'config'
    files = [str(config / 'mapping.yaml')]
    if arg('profile') != 'default':
        files.append(str(config / (arg('profile') + '.yaml')))
    if arg('params_file'):
        files.append(arg('params_file'))
    overrides = {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, kind in (('use_sim_time', bool), ('local_rate', float), ('save_local_pcd', str))
        if arg(name)
    }
    # Leave YAML precedence intact unless the user requests an explicit override.
    if arg('align_gravity') != 'config':
        overrides['lio_builder.align_gravity'] = arg('align_gravity') == 'true'
    return [Node(package='fastlio2rv', executable='odometry_node', output='screen',
                 parameters=files + [overrides])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='c01', choices=['default', 'c01', 'mid360_bag']),
        DeclareLaunchArgument('params_file', default_value='', description='Additional ROS parameter YAML'),
        DeclareLaunchArgument('align_gravity', default_value='config', choices=['config', 'true', 'false'],
                              description='Align initial roll/pitch with gravity, or inherit the YAML setting'),
        DeclareLaunchArgument('local_rate', default_value='', description='Override synchronization checks per second'),
        DeclareLaunchArgument('save_local_pcd', default_value='', description='New PCD file for the local tree on shutdown'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=make_node),
    ])
