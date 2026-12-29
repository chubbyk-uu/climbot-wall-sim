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

#ifndef CLIMBOT_GAZEBO__WALL_WHEEL_ODOM_ADAPTER_HPP_
#define CLIMBOT_GAZEBO__WALL_WHEEL_ODOM_ADAPTER_HPP_

#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace climbot_gazebo
{

struct WheelOdomAdapterConfig
{
  double forward_velocity_stddev_mps{0.03};
  double yaw_rate_stddev_rps{0.05};
  double unobserved_variance{1e6};
  // Wheel-to-true distance ratio when driving straight up (and down) the wall.
  // Longitudinal tyre slip ratio is set by traction over normal load, not by
  // speed, so climbing over-reads and descending under-reads by a fixed
  // fraction. One means no correction.
  double gravity_creep_uphill_ratio{1.0};
  double gravity_creep_downhill_ratio{1.0};
};

/// Validate the stable parameter contract shared with the former Python node.
void validateWheelOdomAdapterConfig(const WheelOdomAdapterConfig & config);

/// Preserve the raw observation while expressing the wall-slip uncertainty
/// consumed by robot_localization (twist.x and twist.angular.z only).
// Component of the body +x axis along wall +Y (up), from a wall-frame attitude.
double forwardUpComponent(const geometry_msgs::msg::Quaternion & wall_orientation);

// Odometry/true distance ratio for travel whose up component is uphill_component
// (+1 straight up, -1 straight down, 0 across the wall).
double gravityCreepRatio(double uphill_component, const WheelOdomAdapterConfig & config);

// forward_up_component is forwardUpComponent() of the current attitude; zero
// leaves the forward velocity unchanged.
nav_msgs::msg::Odometry adaptWallWheelOdometry(
  const nav_msgs::msg::Odometry & source, const WheelOdomAdapterConfig & config,
  double forward_up_component = 0.0);

}  // namespace climbot_gazebo

#endif  // CLIMBOT_GAZEBO__WALL_WHEEL_ODOM_ADAPTER_HPP_
