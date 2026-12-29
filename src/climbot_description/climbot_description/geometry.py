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
Quaternion and angle helpers shared by the simulation nodes.

The arithmetic lives in C++ (climbot_description/geometry.hpp) and is bound
here rather than written twice. Nodes on the control and localization hot
paths need it without an interpreter, and a second Python copy of the same
convention is how the two would eventually stop agreeing.

Quaternions are (x, y, z, w) tuples, matching the geometry_msgs field order.
"""

from _climbot_description import (
    quaternion_conjugate,
    quaternion_from_rpy,
    quaternion_multiply,
    rotate_vector,
    wrap_angle,
    yaw_from_quaternion,
)

__all__ = [
    'quaternion_conjugate',
    'quaternion_from_rpy',
    'quaternion_multiply',
    'quaternion_tuple',
    'rotate_vector',
    'wrap_angle',
    'yaw_from_quaternion',
]


def quaternion_tuple(message):
    """Return a geometry_msgs Quaternion as an (x, y, z, w) tuple."""
    # Stays in Python: it adapts a ROS message, and the C++ callers that need
    # the same thing already hold a geometry_msgs quaternion of their own.
    return (message.x, message.y, message.z, message.w)
