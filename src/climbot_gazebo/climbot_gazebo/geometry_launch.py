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

"""Select one simulation entry for both combined coverage launches."""

from climbot_description.robot_geometry import resolve_adhesion
from launch.actions import LogInfo, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration


def select_simulation(context):
    """Resolve an explicit pair before expanding the simulation include."""
    geometry = LaunchConfiguration('robot_geometry').perform(context)
    adhesion = resolve_adhesion(geometry, LaunchConfiguration('adhesion_mode').perform(context))
    filename = 'climbot_wall.launch.py'
    return [
        SetLaunchConfiguration('simulation_launch_file', filename),
        SetLaunchConfiguration('resolved_adhesion_mode', adhesion),
        LogInfo(msg=f'Selected robot={geometry}, adhesion={adhesion}'),
    ]
