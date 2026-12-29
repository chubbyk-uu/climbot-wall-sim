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

"""Verify the front camera lever arm follows every wall-plane heading."""

import math

from climbot_gazebo.camera_projection import camera_centre, optical_axis_footprint
import pytest


@pytest.mark.parametrize(
    'yaw, expected',
    [(0.0, [5.34, 2.0, 0.276]),
     (math.pi / 2.0, [5.0, 2.34, 0.276]),
     (math.pi, [4.66, 2.0, 0.276]),
     (-math.pi / 2.0, [5.0, 1.66, 0.276])])
def test_camera_centre_rotates_the_front_offset(yaw, expected):
    actual = camera_centre(
        [5.0, 2.0, 0.001], yaw, [0.34, 0.0, 0.275])
    assert actual == pytest.approx(expected)


@pytest.mark.parametrize(
    'position, yaw, offset',
    [([float('nan'), 0.0, 0.0], 0.0, [0.3, 0.0, 0.275]),
     ([0.0, 0.0, 0.0], float('inf'), [0.3, 0.0, 0.275]),
     ([0.0, 0.0, 0.0], 0.0, [0.3, float('nan'), 0.275])])
def test_nonfinite_projection_input_is_rejected(position, yaw, offset):
    with pytest.raises(ValueError):
        camera_centre(position, yaw, offset)


def test_optical_footprint_intersects_a_sloped_surface():
    import numpy as np

    axis = np.array([0.1, 0, -1.0])
    axis /= np.linalg.norm(axis)
    camera = np.array([2.0, 3.0, 0.275])
    point, distance = optical_axis_footprint(camera, axis, lambda x, y: 0.01 * (x - 2))
    expected_distance = 0.275 / (0.01 * axis[0] - axis[2])
    np.testing.assert_allclose(point, camera + expected_distance * axis, atol=1e-12)
    assert distance == pytest.approx(expected_distance)
    assert point[2] == pytest.approx(0.01 * (point[0] - 2), abs=1e-12)


@pytest.mark.parametrize('axis', [[0, 0, 1], [1, 0, 0], [0, 0, -2]])
def test_optical_footprint_rejects_backward_parallel_or_nonunit_rays(axis):
    with pytest.raises(ValueError):
        optical_axis_footprint([0, 0, 0.275], axis)
