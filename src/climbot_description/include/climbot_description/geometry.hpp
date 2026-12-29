// Copyright 2026 jerry
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#ifndef CLIMBOT_DESCRIPTION__GEOMETRY_HPP_
#define CLIMBOT_DESCRIPTION__GEOMETRY_HPP_

namespace climbot_description
{

/// Component order matches geometry_msgs, so a message maps field by field.
struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Wrap an angle to [-pi, pi].
double wrapAngle(double angle);

/// Return the product of two quaternions.
Quaternion quaternionMultiply(const Quaternion & first, const Quaternion & second);

/// Return the conjugate, which inverts a unit quaternion.
Quaternion quaternionConjugate(const Quaternion & quaternion);

/// Return the quaternion for fixed-axis roll, pitch and yaw.
Quaternion quaternionFromRpy(double roll, double pitch, double yaw);

/// Rotate a vector by a unit quaternion.
Vector3 rotateVector(const Quaternion & quaternion, const Vector3 & vector);

/// Return the yaw angle of a quaternion.
double yawFromQuaternion(const Quaternion & quaternion);

}  // namespace climbot_description

#endif  // CLIMBOT_DESCRIPTION__GEOMETRY_HPP_
