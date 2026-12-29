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

"""Keep the optional G1 emissive reference independent of incident lighting."""


def prepare_emissive_g1_target(world):
    """Remove reflected light from the reference; retain emission and geometry."""
    count = 0
    for visual in world.findall('.//visual'):
        if not visual.get('name', '').startswith('g1_target_'):
            continue
        material = visual.find('material')
        if material is None or material.find('emissive') is None:
            raise ValueError('G1 reference must declare its emissive color')
        for field in ['ambient', 'diffuse']:
            channel = material.find(field)
            if channel is None:
                raise ValueError('G1 reference lacks ambient/diffuse material')
            channel.text = '0 0 0 1'
        count += 1
    return count
