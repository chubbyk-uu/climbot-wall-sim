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

"""Project the fixed camera optical centre from a wall-plane robot pose."""

import math


def camera_centre(position, yaw, optical_offset):
    """Apply planar robot yaw to a 3-D base_link-to-camera translation."""
    if len(position) != 3 or len(optical_offset) != 3:
        raise ValueError('position and optical_offset must have three values')
    values = [*position, yaw, *optical_offset]
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError('camera projection inputs must be finite')
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return [
        position[0] + cosine * optical_offset[0] - sine * optical_offset[1],
        position[1] + sine * optical_offset[0] + cosine * optical_offset[1],
        position[2] + optical_offset[2],
    ]


def optical_axis_footprint(camera, axis, height=None, height_bound_m=0.05):
    """
    Intersect a wall-frame ray with z=height(x,y), checking the final residual.

    The M2 source is bounded within +/-30 mm. The explicit bracket avoids the
    old three-iteration fixed-point approximation at steep groove shoulders.
    ``height=None`` denotes the reference plane. Return (point, ray distance).
    """
    import numpy as np
    from scipy.optimize import brentq

    camera, axis = np.asarray(camera, float), np.asarray(axis, float)
    if (camera.shape != (3,) or axis.shape != (3,) or
            not np.isfinite([*camera, *axis, height_bound_m]).all() or
            height_bound_m <= 0 or axis[2] >= -1e-9 or
            abs(np.linalg.norm(axis) - 1.0) > 1e-6):
        raise ValueError('footprint needs a finite camera and a unit ray toward the wall')
    if camera[2] <= height_bound_m:
        raise ValueError('camera must be outside the bounded wall surface')
    if height is None:
        distance = -camera[2] / axis[2]
    else:
        def residual(distance):
            point = camera + distance * axis
            return float(point[2] - height(point[0], point[1]))

        lower = (camera[2] - height_bound_m) / -axis[2]
        upper = (camera[2] + height_bound_m) / -axis[2]
        distance = brentq(residual, lower, upper, xtol=1e-12)
        if abs(residual(distance)) > 1e-9:
            raise ValueError('optical footprint did not converge on the surface')
    return camera + distance * axis, float(distance)
