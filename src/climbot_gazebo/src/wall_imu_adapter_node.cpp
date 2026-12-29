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

#include <memory>
#include <random>

#include "climbot_gazebo/wall_imu_adapter.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

class WallImuAdapter : public rclcpp::Node
{
public:
  WallImuAdapter()
  : Node("wall_imu_adapter")
  {
    config_.orientation_stddev_rad = declare_parameter(
      "orientation_stddev_rad", 0.0017453292519943296);
    config_.random_seed = declare_parameter("random_seed", int64_t{17});
    climbot_gazebo::validateWallImuAdapterConfig(config_);
    random_engine_.seed(static_cast<std::mt19937::result_type>(config_.random_seed));
    publisher_ = create_publisher<sensor_msgs::msg::Imu>("/imu_wall", 50);
    subscription_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu", 50, [this](const sensor_msgs::msg::Imu::SharedPtr source) {
        publisher_->publish(climbot_gazebo::adaptWallImu(*source, config_, random_engine_));
      });
  }

private:
  climbot_gazebo::WallImuAdapterConfig config_;
  std::mt19937 random_engine_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<WallImuAdapter>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("wall_imu_adapter"), "Node failed: %s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
