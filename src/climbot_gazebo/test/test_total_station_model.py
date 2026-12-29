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

"""Unit tests for the deterministic realistic total-station model."""


from climbot_gazebo.total_station_model import resolve_component_enabled
import pytest


def test_precision_profile_leaves_both_realistic_components_off_by_default():
    assert not resolve_component_enabled('precision', 'auto')


def test_realistic_profile_enables_both_components_but_each_can_be_overridden():
    assert resolve_component_enabled('realistic', 'auto')
    assert not resolve_component_enabled('realistic', 'disabled')
    assert resolve_component_enabled('precision', 'enabled')


def test_profile_and_component_mode_are_validated():
    with pytest.raises(ValueError):
        resolve_component_enabled('unknown', 'auto')
    with pytest.raises(ValueError):
        resolve_component_enabled('precision', 'sometimes')
