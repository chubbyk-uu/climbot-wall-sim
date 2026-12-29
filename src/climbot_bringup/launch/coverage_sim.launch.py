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

"""Launch the wall simulation, coverage planner, and RViz together."""

import os

from ament_index_python.packages import get_package_share_directory
from climbot_description.wall_frame import reference_grid_spacing
from climbot_gazebo.geometry_launch import select_simulation
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    """Create the combined stage-five launch description."""
    gazebo_share = get_package_share_directory('climbot_gazebo')
    coverage_share = get_package_share_directory('climbot_coverage')
    inspection_share = get_package_share_directory('climbot_inspection')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            gazebo_share, 'launch', LaunchConfiguration('simulation_launch_file')])),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_geometry': LaunchConfiguration('robot_geometry'),
            'clock_publish_hz': LaunchConfiguration('clock_publish_hz'),
            'adhesion_mode': LaunchConfiguration('resolved_adhesion_mode'),
            'headless': LaunchConfiguration('headless'),
            'gpu_backend': LaunchConfiguration('gpu_backend'),
            'mesa': LaunchConfiguration('mesa'),
            'gui_gpu_backend': LaunchConfiguration('gui_gpu_backend'),
            'wall_grid_spacing': LaunchConfiguration('wall_grid_spacing'),
            'wall_texture': LaunchConfiguration('wall_texture'),
            'localization_profile': LaunchConfiguration('localization_profile'),
            'prism_extrinsic_error_mode': LaunchConfiguration(
                'prism_extrinsic_error_mode'),
            'prism_extrinsic_error_robot_m': LaunchConfiguration(
                'prism_extrinsic_error_robot_m'),
            'measurement_timestamp_error_mode': LaunchConfiguration(
                'measurement_timestamp_error_mode'),
            'measurement_timestamp_bias_s': LaunchConfiguration(
                'measurement_timestamp_bias_s'),
            'measurement_timestamp_jitter_stddev_s': LaunchConfiguration(
                'measurement_timestamp_jitter_stddev_s'),
            'measurement_timestamp_jitter_seed': LaunchConfiguration(
                'measurement_timestamp_jitter_seed'),
        }.items(),
    )
    coverage = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                coverage_share, 'launch', 'coverage_planner.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_geometry': LaunchConfiguration('robot_geometry'),
            'rviz': 'true',
            'config_file': LaunchConfiguration('config_file'),
            'input_mode': LaunchConfiguration('input_mode'),
            'region_type': LaunchConfiguration('region_type'),
            'sweep_direction': LaunchConfiguration('sweep_direction'),
        }.items(),
    )
    inspection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                inspection_share, 'launch', 'inspection.launch.py')),
        condition=IfCondition(LaunchConfiguration('inspection')),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_geometry': LaunchConfiguration('robot_geometry'),
            'flat_field_file': LaunchConfiguration('flat_field_file'),
            'render_headless': LaunchConfiguration('headless'),
            'render_gpu_backend': LaunchConfiguration('gpu_backend'),
            'render_gui_gpu_backend': LaunchConfiguration('gui_gpu_backend'),
        }.items(),
    )

    default_config = os.path.join(
        coverage_share, 'config', 'coverage_rectangle.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('robot_geometry', default_value='vacuum_chassis'),
        DeclareLaunchArgument('adhesion_mode', default_value='auto'),
        # The wall launch this includes supports both, and coverage_mission
        # declares both. Without them the two combined entry points differ in
        # what they can do for no reason an operator can see.
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo without its GUI; RViz still opens.',
        ),
        DeclareLaunchArgument(
            'clock_publish_hz',
            default_value='500',
            description='ROS /clock rate; 0 keeps the 1000 Hz direct Gazebo bridge.',
        ),
        DeclareLaunchArgument(
            'gpu_backend',
            default_value='auto',
            description='Rendering backend: auto, software, wsl_d3d12, or native. '
                        'WSL auto uses the D3D12 GPU path.',
        ),
        DeclareLaunchArgument(
            'mesa', default_value=EnvironmentVariable('CLIMBOT_MESA', default_value='private'),
            description='WSL D3D12 Mesa: private patched build or explicit system.',
        ),
        DeclareLaunchArgument(
            'gui_gpu_backend',
            default_value='auto',
            description='Gazebo GUI backend: auto, shared, or software.',
        ),
        DeclareLaunchArgument('config_file', default_value=default_config),
        DeclareLaunchArgument('input_mode', default_value='parameters'),
        DeclareLaunchArgument('region_type', default_value='rectangle'),
        DeclareLaunchArgument('sweep_direction', default_value='horizontal'),
        DeclareLaunchArgument(
            'inspection',
            default_value='false',
            description='Optional G1/G2 nodes for preview; use coverage_mission for execution.',
        ),
        DeclareLaunchArgument(
            'flat_field_file',
            default_value='',
            description='Optional flat-field NPZ reference; raw images remain unchanged.',
        ),
        # The grid painted on the wall face in Gazebo, which is the one that
        # ends up in photographs. Set it to 0 for a run that photographs the
        # wall. It deliberately does not reach the RViz overlay: that one is
        # only ever looked at by a person, and its switch is unticking the
        # Wall Reference Grid display, which needs no restart.
        DeclareLaunchArgument(
            'wall_grid_spacing',
            default_value=repr(reference_grid_spacing()),
            description='Reference grid pitch on the Gazebo wall face in '
                        'metres; 0 paints none. Does not affect RViz.',
        ),
        DeclareLaunchArgument(
            'wall_texture',
            default_value='',
            description='Bake manifest from tools/bake_wall_texture.py; empty '
                        'leaves the wall its flat colour.',
        ),
        DeclareLaunchArgument(
            'localization_profile', default_value='precision',
            description='Total-station measurement model: precision or realistic.',
        ),
        DeclareLaunchArgument(
            'prism_extrinsic_error_mode', default_value='auto',
            description='Fixed prism residual: auto, enabled, or disabled.',
        ),
        DeclareLaunchArgument(
            'prism_extrinsic_error_robot_m', default_value='[0.020, -0.010, 0.0]',
            description='Actual prism-minus-EKF robot-frame residual [m].',
        ),
        DeclareLaunchArgument(
            'measurement_timestamp_error_mode', default_value='auto',
            description='Clock stamp bias/jitter: auto, enabled, or disabled.',
        ),
        DeclareLaunchArgument(
            'measurement_timestamp_bias_s', default_value='0.020',
            description='Header-stamp clock bias in seconds.',
        ),
        DeclareLaunchArgument(
            'measurement_timestamp_jitter_stddev_s', default_value='0.002',
            description='Header-stamp jitter one-sigma in seconds.',
        ),
        DeclareLaunchArgument(
            'measurement_timestamp_jitter_seed', default_value='20260827',
            description='Seed for header-stamp jitter.',
        ),
        OpaqueFunction(function=select_simulation),
        simulation,
        inspection,
        coverage,
    ])
