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

"""Launch the complete click-plan-start-execute chain in one command."""

import os

from ament_index_python.packages import get_package_share_directory
from climbot_gazebo.geometry_launch import select_simulation
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    """Bring up simulation, planner, RViz, tracker and manager together."""
    gazebo_share = get_package_share_directory('climbot_gazebo')
    coverage_share = get_package_share_directory('climbot_coverage')
    control_share = get_package_share_directory('climbot_control')
    inspection_share = get_package_share_directory('climbot_inspection')
    default_archive_root = os.path.join(os.path.expanduser('~'), 'climbot_data')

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
    planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                coverage_share, 'launch', 'coverage_planner.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_geometry': LaunchConfiguration('robot_geometry'),
            'rviz': LaunchConfiguration('rviz'),
            'config_file': LaunchConfiguration('planner_config_file'),
            'input_mode': LaunchConfiguration('input_mode'),
            'region_type': LaunchConfiguration('region_type'),
            'sweep_direction': LaunchConfiguration('sweep_direction'),
        }.items(),
    )
    # The executor is what coverage_sim.launch.py leaves out: without it the
    # planned task is previewed but nothing can ever run it. Both parameter
    # files are passed explicitly and carry distinct argument names, because
    # one shared config_file would reach whichever include is expanded and
    # leave the other node running on built-in defaults.
    execution = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                control_share, 'launch', 'coverage_executor.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'robot_geometry': LaunchConfiguration('robot_geometry'),
            'control_config_file': LaunchConfiguration('control_config_file'),
            'tracking_mode': LaunchConfiguration('tracking_mode'),
            'inspection_default_enabled': LaunchConfiguration('inspection'),
            'inspection_output_root': LaunchConfiguration('inspection_output_root'),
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
            'inspection_output_root': LaunchConfiguration('inspection_output_root'),
            'flat_field_file': LaunchConfiguration('flat_field_file'),
            'render_headless': LaunchConfiguration('headless'),
            'render_gpu_backend': LaunchConfiguration('gpu_backend'),
            'render_gui_gpu_backend': LaunchConfiguration('gui_gpu_backend'),
        }.items(),
    )

    # This launch runs the RViz click workflow by default, where the shape is
    # a runtime choice, so it needs a config whose task_id does not name one.
    default_planner_config = os.path.join(
        coverage_share, 'config', 'coverage_interactive.yaml')
    default_control_config = os.path.join(
        control_share, 'config', 'control.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('robot_geometry', default_value='vacuum_chassis'),
        DeclareLaunchArgument('adhesion_mode', default_value='auto'),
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
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open RViz, which provides the Publish Point tool.',
        ),
        DeclareLaunchArgument(
            'planner_config_file',
            default_value=default_planner_config,
            description='Planner parameter file; region corners are ignored '
                        'in rviz input mode.',
        ),
        DeclareLaunchArgument(
            'control_config_file',
            default_value=default_control_config,
            description='Line-tracker parameter file.',
        ),
        DeclareLaunchArgument(
            'input_mode',
            default_value='rviz',
            description='Region input: rviz clicks or configured parameters.',
        ),
        DeclareLaunchArgument('region_type', default_value='rectangle'),
        DeclareLaunchArgument('sweep_direction', default_value='horizontal'),
        DeclareLaunchArgument(
            'inspection',
            default_value='true',
            description='Start G1 manual and G2 position-triggered inspection.',
        ),
        DeclareLaunchArgument(
            'inspection_output_root',
            default_value=EnvironmentVariable(
                'CLIMBOT_DATA_ROOT', default_value=default_archive_root),
            description=(
                'G4 root on the archive recorder host; defaults to CLIMBOT_DATA_ROOT, '
                'or the current user home directory plus climbot_data. Must be absolute.'),
        ),
        DeclareLaunchArgument(
            'flat_field_file',
            default_value='',
            description='Optional flat-field NPZ reference; raw archive images remain unchanged.',
        ),
        # The grid painted on the wall face in Gazebo, which is the one that
        # ends up in photographs. Set it to 0 for a run that photographs the
        # wall. It deliberately does not reach the RViz overlay: that one is
        # only ever looked at by a person, and its switch is unticking the
        # Wall Reference Grid display, which needs no restart.
        DeclareLaunchArgument(
            'wall_grid_spacing',
            default_value='0',
            description='Reference grid pitch on the Gazebo wall face in '
                        'metres; 0 paints none. Does not affect RViz.',
        ),
        DeclareLaunchArgument(
            'wall_texture',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('CLIMBOT_DATA_ROOT', default_value=default_archive_root),
                'assets', 'wall_local_m2_v6', 'wall_texture.json']),
            description='Default: the M2 diagnostic wall (open seams and cracks drawn from the '
                        'physical surface) under the data root; '
                        'an explicit empty value leaves the wall its plain colour. '
                        'Missing assets are errors.',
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
        DeclareLaunchArgument(
            'tracking_mode',
            default_value='time',
            description='Straight-line control: distance or time. The panel '
                        'can also switch it while no task is running.',
        ),
        OpaqueFunction(function=select_simulation),
        simulation,
        inspection,
        planning,
        execution,
    ])
