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

"""Select loopback DDS for local control without RMW adding an SHM transport."""

import os
from pathlib import Path


def local_dds_environment(profile_path, environment=None):
    """Return child overrides; explicit operator transports and network scope win."""
    env = os.environ if environment is None else environment
    if env.get('FASTRTPS_DEFAULT_PROFILES_FILE') or env.get('FASTDDS_BUILTIN_TRANSPORTS'):
        return {}
    middleware = env.get('RMW_IMPLEMENTATION', '')
    if middleware and not middleware.startswith('rmw_fastrtps'):
        return {}
    local = (env.get('ROS_LOCALHOST_ONLY') == '1' or
             env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST')
    if not local:
        return {}
    profile = Path(profile_path)
    if not profile.is_file():
        raise FileNotFoundError(f'Control DDS loopback profile is missing: {profile}')
    # rmw_fastrtps LOCALHOST appends its own SHM descriptor even when XML
    # disables built-in transports. SYSTEM_DEFAULT leaves this explicit,
    # loopback-only profile intact; ROS_LOCALHOST_ONLY=1 would override it.
    return {
        'FASTRTPS_DEFAULT_PROFILES_FILE': str(profile.resolve()),
        'ROS_LOCALHOST_ONLY': '0',
        'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT',
    }
