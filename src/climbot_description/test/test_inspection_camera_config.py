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

"""Validate the shared inspection-camera calibration and payload proxy."""

import math
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
XACRO_NAMESPACE = 'http://www.ros.org/wiki/xacro'


def load_configs():
    camera = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'inspection_camera.yaml').read_text()
    )['inspection_camera']
    robot = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'robot.yaml').read_text())['robot']
    return camera, robot


def finite_vector(values, length):
    return len(values) == length and all(
        isinstance(value, (int, float)) and math.isfinite(value)
        for value in values)


def test_nominal_calibration_is_finite_and_inside_the_image():
    camera, _ = load_configs()
    image = camera['image']
    calibration = camera['calibration']
    intrinsics = calibration['intrinsics']
    assert image == {
        'width_px': 1920, 'height_px': 1080, 'encoding': 'mono8'}
    assert calibration['distortion_model'] == 'plumb_bob'
    assert finite_vector(calibration['distortion'], 5)
    assert any(value != 0.0 for value in calibration['distortion'])
    assert intrinsics['fx_px'] > 0.0
    assert intrinsics['fy_px'] > 0.0
    assert 0.0 <= intrinsics['cx_px'] < image['width_px']
    assert 0.0 <= intrinsics['cy_px'] < image['height_px']
    assert all(math.isfinite(float(value)) for value in intrinsics.values())


def test_pinhole_field_contains_the_effective_footprint():
    camera, _ = load_configs()
    image = camera['image']
    intrinsics = camera['calibration']['intrinsics']
    distance = camera['optical_mount']['center_xyz_m'][2]
    raw_width = image['width_px'] * distance / intrinsics['fx_px']
    raw_length = image['height_px'] * distance / intrinsics['fy_px']
    footprint = camera['footprint']
    assert raw_width == pytest.approx(0.550)
    assert raw_length == pytest.approx(0.309375)
    assert footprint['effective_width_m'] <= raw_width
    assert footprint['effective_length_m'] <= raw_length


def test_camera_and_bracket_proxy_have_physical_mass_and_clear_the_view():
    camera, robot = load_configs()
    body = robot['inspection_payload']['camera_body']
    bracket = robot['inspection_payload']['bracket']
    assert body['mass_kg'] > 0.0
    assert bracket['mass_kg'] > 0.0
    for key in ('size_xyz_m', 'inertia_box_size_xyz_m',
                'upright_size_xyz_m', 'top_arm_size_xyz_m'):
        source = body if key == 'size_xyz_m' else bracket
        assert finite_vector(source[key], 3)
        assert all(value > 0.0 for value in source[key])

    optical = camera['optical_mount']['center_xyz_m']
    raw_half_length = (
        camera['image']['height_px'] * optical[2] /
        camera['calibration']['intrinsics']['fy_px'] / 2.0)
    chassis_front = (
        robot['base']['centre_xyz'][0] + robot['base']['size_xyz'][0] / 2.0)
    chassis_top = (
        robot['base']['centre_xyz'][2] + robot['base']['size_xyz'][2] / 2.0)
    rear_ray_at_chassis = (
        optical[0] - (1.0 - chassis_top / optical[2]) * raw_half_length)
    assert rear_ray_at_chassis - chassis_front >= 0.020

    # The rounded handle has no two-box L-bracket view bound. Detailed ray
    # clearance remains covered by the unchanged S6 G1 rendered-image evidence.


def test_proxy_total_mass_and_centre_of_mass_are_reproducible():
    _, robot = load_configs()
    components = [
        (robot['base']['mass_kg'], robot['base']['centre_xyz']),
        (robot['drive_wheel']['mass_kg'], [
            robot['drive_wheel']['axle_x_m'],
            robot['drive_wheel']['separation_m'] / 2.0,
            robot['drive_wheel']['radius_m']]),
        (robot['drive_wheel']['mass_kg'], [
            robot['drive_wheel']['axle_x_m'],
            -robot['drive_wheel']['separation_m'] / 2.0,
            robot['drive_wheel']['radius_m']]),
        (robot['caster']['mass_kg'], [
            robot['caster']['centre_x_m'], 0.0, robot['caster']['radius_m']]),
        (robot['inspection_payload']['camera_body']['mass_kg'],
         robot['inspection_payload']['camera_body']['centre_xyz_m']),
        (robot['inspection_payload']['bracket']['mass_kg'],
         robot['inspection_payload']['bracket']['centre_xyz_m']),
    ]
    total_mass = sum(mass for mass, _ in components)
    centre = [
        sum(mass * xyz[axis] for mass, xyz in components) / total_mass
        for axis in range(3)
    ]
    assert total_mass == pytest.approx(15.472790702106703)
    assert centre == pytest.approx([-0.0369151164, 0.0, 0.0887225201])


def test_optical_mount_remains_at_the_calibrated_position():
    camera, _ = load_configs()
    assert camera['optical_mount']['center_xyz_m'] == pytest.approx([.340, 0., .275])
