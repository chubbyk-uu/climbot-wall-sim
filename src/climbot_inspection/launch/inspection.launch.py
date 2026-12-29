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

"""Launch simulator-agnostic manual and position-triggered inspection."""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _parameters(config, node_name):
    """Return one node's YAML parameters or raise a launch-time contract error."""
    try:
        return config[node_name]['ros__parameters']
    except (KeyError, TypeError) as error:
        raise RuntimeError(
            f'Inspection config must define {node_name}.ros__parameters.') from error


def _validate_inspection_contract(context):
    """Reject cross-node capture settings that cannot produce an accepted archive."""
    config_path = LaunchConfiguration('config_file').perform(context)
    with open(config_path, encoding='utf-8') as handle:
        config = yaml.safe_load(handle)
    automatic = _parameters(config, 'automatic_capture_node')
    recorder = _parameters(config, 'archive_recorder_node')
    try:
        automatic_overlap = float(automatic['image_overlap_ratio'])
        recorder_overlap = float(recorder['image_overlap_ratio'])
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(
            'Inspection capture/recorder geometry parameters must be finite numbers.') from error
    if not all(math.isfinite(value) for value in
               (automatic_overlap, recorder_overlap)):
        raise RuntimeError('Inspection capture/recorder geometry parameters must be finite.')
    if not 0.0 <= automatic_overlap < 1.0 or automatic_overlap != recorder_overlap:
        raise RuntimeError(
            'automatic_capture_node and archive_recorder_node must share one '
            'image_overlap_ratio within [0, 1).')
    return []


def generate_launch_description():
    """Expose topic/config overrides for simulation and future real cameras."""
    package_share = get_package_share_directory('climbot_inspection')
    common_share = get_package_share_directory('climbot_common')
    description_share = get_package_share_directory('climbot_description')
    default_config = os.path.join(package_share, 'config', 'inspection.yaml')
    default_archive_root = os.path.join(os.path.expanduser('~'), 'climbot_data')
    with open(os.path.join(
            description_share, 'config', 'inspection_camera.yaml')) as handle:
        camera = yaml.safe_load(handle)['inspection_camera']
    mount = camera['optical_mount']
    geometry = {
        'effective_length_m': camera['footprint']['effective_length_m'],
        'expected_width': camera['image']['width_px'],
        'expected_height': camera['image']['height_px'],
        'camera_mount_x_m': mount['center_xyz_m'][0],
        'camera_mount_y_m': mount['center_xyz_m'][1],
        'camera_mount_z_m': mount['center_xyz_m'][2],
        'camera_mount_roll_rad': mount['rpy_rad'][0],
        'camera_mount_pitch_rad': mount['rpy_rad'][1],
        'camera_mount_yaw_rad': mount['rpy_rad'][2],
    }
    large_image_environment = {}
    if not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        large_image_environment = {
            'FASTRTPS_DEFAULT_PROFILES_FILE': os.path.join(
                common_share, 'config', 'fastdds_inspection_image.xml'),
        }
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('config_file', default_value=default_config),
        OpaqueFunction(function=_validate_inspection_contract),
        DeclareLaunchArgument('flat_field_file', default_value=''),
        DeclareLaunchArgument('archive_recorder', default_value='true'),
        # How the run was rendered is not visible in the images but decides
        # whether two acquisitions are comparable. 'unknown' is honest for a
        # recorder started outside the simulation launch.
        DeclareLaunchArgument('render_headless', default_value='unknown'),
        DeclareLaunchArgument('render_gpu_backend', default_value='unknown'),
        DeclareLaunchArgument('render_gui_gpu_backend', default_value='unknown'),
        DeclareLaunchArgument(
            'inspection_output_root',
            default_value=EnvironmentVariable(
                'CLIMBOT_DATA_ROOT', default_value=default_archive_root)),
        Node(
            package='climbot_inspection',
            executable='capture_once_node',
            name='capture_once_node',
            parameters=[LaunchConfiguration('config_file'), {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            # This node republishes the canonical 2 MiB mono8 image to the
            # archive. Shared-memory capacity belongs to the writer.
            additional_env=large_image_environment,
            output='screen',
        ),
        Node(
            package='climbot_inspection',
            executable='flat_field_node',
            name='flat_field_node',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'calibration_file': LaunchConfiguration('flat_field_file'),
            }],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('flat_field_file'), "' != ''"])),
            output='screen',
        ),
        DeclareLaunchArgument('automatic_capture', default_value='true'),
        Node(
            package='climbot_inspection',
            executable='automatic_capture_node',
            name='automatic_capture_node',
            parameters=[LaunchConfiguration('config_file'), geometry, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            condition=IfCondition(LaunchConfiguration('automatic_capture')),
            output='screen',
        ),
        Node(
            package='climbot_inspection',
            executable='archive_recorder_node',
            name='archive_recorder_node',
            parameters=[LaunchConfiguration('config_file'), geometry, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'output_root': LaunchConfiguration('inspection_output_root'),
                'flat_field_file': LaunchConfiguration('flat_field_file'),
                # launch_ros infers a type from the resolved text, so an
                # unwrapped 'true' would arrive as BOOL and fail the node's
                # string declaration. These stay text because 'unknown' is a
                # legitimate value for all three.
                'render_headless': ParameterValue(
                    LaunchConfiguration('render_headless'), value_type=str),
                'render_gpu_backend': ParameterValue(
                    LaunchConfiguration('render_gpu_backend'), value_type=str),
                'render_gui_gpu_backend': ParameterValue(
                    LaunchConfiguration('render_gui_gpu_backend'), value_type=str),
            }],
            condition=IfCondition(LaunchConfiguration('archive_recorder')),
            output='screen',
        ),
    ])
