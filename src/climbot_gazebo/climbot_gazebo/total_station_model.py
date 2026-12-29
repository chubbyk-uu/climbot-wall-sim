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

"""
Profile resolution for the total-station measurement model.

The measurement arithmetic moved to C++ with the simulator node
(climbot_gazebo/total_station_model.hpp). What stays here is the part with a
Python caller: launch files resolve profile components before any node exists.
"""


LOCALIZATION_PROFILES = ('precision', 'realistic')
COMPONENT_MODES = ('auto', 'enabled', 'disabled')


def resolve_component_enabled(profile, mode):
    """Resolve one independently-overridable component of a named profile."""
    if profile not in LOCALIZATION_PROFILES:
        raise ValueError(
            'localization_profile must be one of %s, not %r.' % (
                ', '.join(LOCALIZATION_PROFILES), profile))
    if mode not in COMPONENT_MODES:
        raise ValueError(
            'component mode must be one of %s, not %r.' % (
                ', '.join(COMPONENT_MODES), mode))
    if mode == 'auto':
        return profile == 'realistic'
    return mode == 'enabled'
