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

"""Launch coverage planning and optional RViz visualization."""

import os

from ament_index_python.packages import get_package_share_directory
from climbot_description.robot_geometry import load_robot
from climbot_description.wall_frame import reference_grid_spacing
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _planner_node(context, *, wall_surface, inspection_camera):
    """Create the planner after resolving its explicit geometry profile."""
    geometry = LaunchConfiguration('robot_geometry').perform(context)
    footprint = load_robot(geometry)['footprint']
    profile = LaunchConfiguration('inspection_geometry_profile').perform(context)
    if profile not in ('calibrated', 'configured'):
        raise RuntimeError(
            'inspection_geometry_profile must be calibrated or configured.')
    parameters = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'robot_geometry': geometry,
        'input_mode': LaunchConfiguration('input_mode'),
        'region_type': LaunchConfiguration('region_type'),
        'sweep_direction': LaunchConfiguration('sweep_direction'),
        'robot_length': float(footprint['length_m']),
        'robot_width': float(footprint['width_m']),
        'edge_clearance': float(footprint['edge_clearance_m']),
        'wall_width': float(wall_surface['width_m']),
        'wall_height': float(wall_surface['height_m']),
        # Not a launch argument. The wall_grid_spacing argument switches the
        # grid painted on the wall face in Gazebo, which is the one that ends
        # up in photographs; this overlay is only ever looked at by a person.
        'wall_grid_spacing': reference_grid_spacing(),
    }
    if profile == 'calibrated':
        # Physical camera geometry is common to planning and inspection. The
        # lateral scan overlap is deliberately absent: it is a mission policy,
        # independent of the longitudinal photo-trigger overlap.
        parameters.update({
            'detection_width': float(inspection_camera['footprint']['effective_width_m']),
            'detection_length': float(inspection_camera['footprint']['effective_length_m']),
            'detection_forward_offset': float(
                inspection_camera['optical_mount']['center_xyz_m'][0]),
        })
    return [Node(
        package='climbot_coverage',
        executable='coverage_planner_node',
        name='coverage_planner',
        parameters=[LaunchConfiguration('config_file'), parameters],
        output='screen',
    )]


def generate_launch_description():
    """Create the coverage-planning launch description."""
    package_share = get_package_share_directory('climbot_coverage')
    description_share = get_package_share_directory('climbot_description')
    default_config = os.path.join(
        package_share, 'config', 'coverage_rectangle.yaml')
    rviz_config = os.path.join(package_share, 'rviz', 'coverage.rviz')
    with open(os.path.join(description_share, 'config', 'wall.yaml')) as handle:
        wall_surface = yaml.safe_load(handle)['wall']['surface']
    with open(os.path.join(description_share, 'config', 'inspection_camera.yaml')) as handle:
        inspection_camera = yaml.safe_load(handle)['inspection_camera']
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_geometry', default_value='vacuum_chassis'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('config_file', default_value=default_config),
        DeclareLaunchArgument('input_mode', default_value='parameters'),
        DeclareLaunchArgument('region_type', default_value='rectangle'),
        DeclareLaunchArgument('sweep_direction', default_value='horizontal'),
        DeclareLaunchArgument(
            'inspection_geometry_profile', default_value='calibrated',
            description=(
                'calibrated uses shared camera geometry; configured preserves '
                'YAML geometry.'),
        ),
        OpaqueFunction(function=_planner_node, kwargs={
            'wall_surface': wall_surface,
            'inspection_camera': inspection_camera,
        }),
        rviz,
    ])
