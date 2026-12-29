# Copyright 2026 jerry
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Launch the multi-segment coverage executor."""

import os

from ament_index_python.packages import get_package_share_directory
from climbot_common.dds import local_dds_environment
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _manager_node(context):
    """Apply the same local DDS policy as the included tracker."""
    return [Node(
        package='climbot_control',
        executable='coverage_manager_node',
        name='coverage_manager',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'inspection_default_enabled': LaunchConfiguration('inspection_default_enabled'),
            'inspection_output_root': LaunchConfiguration('inspection_output_root'),
        }],
        additional_env=local_dds_environment(
            os.path.join(get_package_share_directory('climbot_common'),
                         'config', 'fastdds_control_local.xml'), context.environment),
        output='screen',
    )]


def generate_launch_description():
    """Reuse the tracker configuration with standalone mode disabled."""
    tracker_launch = PathJoinSubstitution([
        FindPackageShare('climbot_control'), 'launch', 'line_tracker.launch.py'])
    default_config = PathJoinSubstitution([
        FindPackageShare('climbot_control'), 'config', 'control.yaml'])
    default_archive_root = os.path.join(os.path.expanduser('~'), 'climbot_data')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # Deliberately not named config_file. Included launch files inherit the
        # parent scope, and a declared default is skipped for a name the parent
        # already set, so a combined launch that declares config_file for its
        # planner would hand the planner's file to the tracker. The tracker
        # would then start on built-in defaults, including no slip
        # compensation, without reporting anything. A distinct name plus the
        # explicit pass below makes that collision impossible.
        DeclareLaunchArgument('control_config_file', default_value=default_config),
        DeclareLaunchArgument('tracking_mode', default_value='time'),
        DeclareLaunchArgument('robot_geometry', default_value='vacuum_chassis'),
        DeclareLaunchArgument('inspection_default_enabled', default_value='true'),
        DeclareLaunchArgument(
            'inspection_output_root',
            default_value=EnvironmentVariable(
                'CLIMBOT_DATA_ROOT', default_value=default_archive_root)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(tracker_launch),
            launch_arguments={
                'standalone_mode': 'false',
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'config_file': LaunchConfiguration('control_config_file'),
                'tracking_mode': LaunchConfiguration('tracking_mode'),
                'robot_geometry': LaunchConfiguration('robot_geometry'),
            }.items(),
        ),
        OpaqueFunction(function=_manager_node),
    ])
