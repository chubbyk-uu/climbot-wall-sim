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

"""Verify normal-load summaries preserve physics-step lift-off samples."""

import importlib.util
import os

import pytest

_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'scripts', 'measure_normal_loads.py')
_SPEC = importlib.util.spec_from_file_location('measure_normal_loads', _PATH)
measurement = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(measurement)


def test_empty_load_series_has_no_statistics():
    assert measurement.load_statistics([]) is None


def test_zero_load_steps_reduce_contact_ratio():
    result = measurement.load_statistics([40.0, 0.0, 20.0, 0.0])
    assert result['mean'] == pytest.approx(15.0)
    assert result['min'] == 0.0
    assert result['max'] == 40.0
    assert result['samples'] == 4
    assert result['zero_samples'] == 2
    assert result['contact_ratio'] == pytest.approx(0.5)


def test_positive_load_at_every_step_is_full_contact():
    result = measurement.load_statistics([35.9, 37.2, 40.1])
    assert result['zero_samples'] == 0
    assert result['contact_ratio'] == pytest.approx(1.0)


def test_heading_sweep_wraps_values_and_preserves_order():
    assert measurement.normalise_headings([0, 15, -15, 390]) == [
        0.0, 15.0, 345.0, 30.0]


@pytest.mark.parametrize('headings', [[], [0, 360], [float('nan')], [float('inf')]])
def test_heading_sweep_rejects_empty_duplicate_or_non_finite_values(headings):
    with pytest.raises(ValueError):
        measurement.normalise_headings(headings)
