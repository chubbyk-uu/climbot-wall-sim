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

"""Verify actual two-dimensional inspection-footprint coverage metrics."""

import math

from climbot_gazebo.coverage_metrics import footprint_coverage
import pytest


def test_dense_horizontal_scan_covers_the_requested_rectangle():
    polygon = [(0.0, -0.25), (1.0, -0.25), (1.0, 0.25), (0.0, 0.25)]
    result = footprint_coverage(
        polygon, [[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]],
        width=0.5, length=0.1, resolution=0.01)
    assert result['ratio'] == pytest.approx(1.0)
    assert result['missed_ratio'] == pytest.approx(0.0)


def test_metric_detects_a_narrower_actual_footprint():
    polygon = [(0.0, -0.25), (1.0, -0.25), (1.0, 0.25), (0.0, 0.25)]
    result = footprint_coverage(
        polygon, [[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]],
        width=0.4, length=0.1, resolution=0.01)
    assert result['ratio'] == pytest.approx(0.8)


def test_separate_scan_paths_do_not_cover_the_transition_between_them():
    polygon = [(0.0, -0.1), (1.0, -0.1), (1.0, 1.1), (0.0, 1.1)]
    paths = [
        [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
        [(1.0, 1.0, math.pi), (0.0, 1.0, math.pi)],
    ]
    result = footprint_coverage(
        polygon, paths, width=0.2, length=0.1, resolution=0.01)
    assert result['ratio'] == pytest.approx(1.0 / 3.0)


def test_front_camera_offset_moves_the_evaluated_footprint():
    polygon = [(0.3, -0.25), (1.3, -0.25), (1.3, 0.25), (0.3, 0.25)]
    result = footprint_coverage(
        polygon, [[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]],
        width=0.5, length=0.1, resolution=0.01, forward_offset=0.3)
    assert result['ratio'] == pytest.approx(1.0)


@pytest.mark.parametrize(
    'width,length,resolution',
    [(0.0, 0.1, 0.01), (0.5, -0.1, 0.01), (0.5, 0.1, 0.0)])
def test_metric_rejects_invalid_dimensions(width, length, resolution):
    polygon = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    with pytest.raises(ValueError):
        footprint_coverage(
            polygon, [], width=width, length=length, resolution=resolution)
