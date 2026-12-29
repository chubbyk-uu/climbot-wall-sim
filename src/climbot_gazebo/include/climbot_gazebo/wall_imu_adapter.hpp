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

#ifndef CLIMBOT_GAZEBO__WALL_IMU_ADAPTER_HPP_
#define CLIMBOT_GAZEBO__WALL_IMU_ADAPTER_HPP_

#include <cstdint>
#include <random>

#include "sensor_msgs/msg/imu.hpp"

namespace climbot_gazebo
{

struct WallImuAdapterConfig
{
  double orientation_stddev_rad{0.0017453292519943296};
  int64_t random_seed{17};
};

/// Validate the stable parameter contract shared with the former Python node.
void validateWallImuAdapterConfig(const WallImuAdapterConfig & config);

/// Copy an IMU observation and inject independent RPY attitude uncertainty.
/// The supplied engine is intentionally owned by the node so every input
/// observation advances the deterministic noise sequence exactly once.
sensor_msgs::msg::Imu adaptWallImu(
  const sensor_msgs::msg::Imu & source, const WallImuAdapterConfig & config,
  std::mt19937 & random_engine);

}  // namespace climbot_gazebo

#endif  // CLIMBOT_GAZEBO__WALL_IMU_ADAPTER_HPP_
