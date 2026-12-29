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

"""Verify standalone URDF defaults match the shared robot description."""

from pathlib import Path

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
XACRO_NAMESPACE = 'http://www.ros.org/wiki/xacro'


def test_default_geometry_uses_the_accepted_parts():
    """The default scalar aggregate and generated parts agree."""
    from climbot_description.robot_geometry import load_robot
    robot = load_robot(description_share=PACKAGE_ROOT)
    assert robot['drive_wheel']['radius_m'] == pytest.approx(.0475)
    assert robot['caster']['centre_x_m'] == pytest.approx(-.25)
    assert robot['mass_properties']['mass_kg'] == pytest.approx(15.472790702106703)
