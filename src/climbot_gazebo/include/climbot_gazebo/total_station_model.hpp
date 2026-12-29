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

#ifndef CLIMBOT_GAZEBO__TOTAL_STATION_MODEL_HPP_
#define CLIMBOT_GAZEBO__TOTAL_STATION_MODEL_HPP_

#include <array>
#include <cstdint>
#include <string>

namespace climbot_gazebo
{

/// Deterministic pieces of the total-station measurement model.
///
/// Free of ROS messages so the physical convention and timestamp arithmetic
/// can be checked directly. The node owns parameter plumbing and publication
/// order.

bool isLocalizationProfile(const std::string & profile);
bool isComponentMode(const std::string & mode);

/// Resolve one independently-overridable component of a named profile.
bool resolveComponentEnabled(const std::string & profile, const std::string & mode);

/// Rotate a robot-frame prism residual into wall work coordinates.
///
/// The robot and wall frames share +Z as the wall normal. The residual's first
/// two components are therefore rotated by truth yaw in the wall plane; this
/// makes the position error reverse direction when the robot reverses.
std::array<double, 3> rotateRobotResidualToWall(
  const std::array<double, 3> & residual_robot_m, double yaw_rad);

/// Return a header timestamp carrying clock bias and independent jitter only.
///
/// builtin_interfaces/Time cannot represent a negative nanosecond value, so a
/// negative result is clamped. That only affects the first moment of a
/// negative-bias simulation; delivery scheduling continues to use the source
/// time, never this stamped value.
int64_t timestampWithClockErrorNs(int64_t source_ns, double correction_s);

}  // namespace climbot_gazebo

#endif  // CLIMBOT_GAZEBO__TOTAL_STATION_MODEL_HPP_
