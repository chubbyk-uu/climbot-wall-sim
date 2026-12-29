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

"""Validate throughput measurements independently of transport latency."""

import importlib.util
from pathlib import Path

SPEC = importlib.util.spec_from_file_location(
    'native_clock', Path(__file__).resolve().parents[3] / 'tools/observe_native_stats.py')
OBSERVER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(OBSERVER)


def test_transport_jitter_does_not_change_publisher_clock_ratio():
    """Callback scheduling must not masquerade as slower simulation."""
    points = [[21, 10, 20, 0, False, 10000, 1, .001],
              [22, 11, 21, 0, False, 11000, 1, .001]]
    assert OBSERVER.summarize(points)['native_clock_ratio'] == 1
    points[-1][0] = 29
    assert OBSERVER.summarize(points)['native_clock_ratio'] == 1


def test_reset_inside_window_is_explicitly_invalid():
    """Do not hide a clock reset by using only endpoints."""
    points = [[21, 10, 20, 0, False, 10000, 1, .001],
              [22, 0, 21, 0, False, 0, 1, .001],
              [23, 12, 22, 0, False, 12000, 1, .001]]
    result = OBSERVER.summarize(points)
    assert result['native_clock_ratio'] is None
    assert not result['checks']['source_clocks_monotonic']


def test_pause_after_warmup_is_not_silently_removed():
    """Retain pauses as failures instead of selecting a passing subwindow."""
    points = [[21, 10, 20, 0, False, 10000, 1, .001],
              [22, 10, 21, 1, True, 10000, 0, .001]]
    result = OBSERVER.summarize(points)
    assert result['native_clock_ratio'] is None
    assert not result['checks']['no_pause_after_warmup']
