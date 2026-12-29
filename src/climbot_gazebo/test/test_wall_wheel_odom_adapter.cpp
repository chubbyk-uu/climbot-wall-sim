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

#include <cmath>
#include <limits>

#include "climbot_gazebo/wall_wheel_odom_adapter.hpp"
#include "gtest/gtest.h"

namespace
{

TEST(WallWheelOdomAdapter, PreservesMeasurementsAndPublishesTheEkfCovarianceContract)
{
  nav_msgs::msg::Odometry source;
  source.header.stamp.sec = 7;
  source.header.stamp.nanosec = 123U;
  source.header.frame_id = "odom";
  source.child_frame_id = "base_link";
  source.pose.pose.position.x = 1.25;
  source.twist.twist.linear.x = 0.12;
  source.twist.twist.angular.z = -0.08;
  const climbot_gazebo::WheelOdomAdapterConfig config{0.03, 0.05, 1e6};

  const auto adapted = climbot_gazebo::adaptWallWheelOdometry(source, config);

  EXPECT_EQ(adapted.header.stamp.sec, source.header.stamp.sec);
  EXPECT_EQ(adapted.header.stamp.nanosec, source.header.stamp.nanosec);
  EXPECT_EQ(adapted.header.frame_id, source.header.frame_id);
  EXPECT_EQ(adapted.child_frame_id, source.child_frame_id);
  EXPECT_DOUBLE_EQ(adapted.pose.pose.position.x, source.pose.pose.position.x);
  EXPECT_DOUBLE_EQ(adapted.twist.twist.linear.x, source.twist.twist.linear.x);
  EXPECT_DOUBLE_EQ(adapted.twist.twist.angular.z, source.twist.twist.angular.z);
  EXPECT_DOUBLE_EQ(adapted.twist.covariance[0U], 0.0009);
  EXPECT_DOUBLE_EQ(adapted.twist.covariance[35U], 0.0025);
  for (const auto index : {0U, 7U, 14U, 21U, 28U, 35U}) {
    EXPECT_DOUBLE_EQ(adapted.pose.covariance[index], 1e6);
  }
  for (const auto index : {7U, 14U, 21U, 28U}) {
    EXPECT_DOUBLE_EQ(adapted.twist.covariance[index], 1e6);
  }
}

TEST(WallWheelOdomAdapter, RemovesGravityCreepAlongTheDirectionOfTravel)
{
  climbot_gazebo::WheelOdomAdapterConfig config;
  config.gravity_creep_uphill_ratio = 1.16;
  config.gravity_creep_downhill_ratio = 0.9;
  nav_msgs::msg::Odometry source;
  source.twist.twist.linear.x = 0.348;
  source.twist.twist.angular.z = 0.02;

  // Across the wall gravity has no component along the wheels.
  EXPECT_DOUBLE_EQ(
    climbot_gazebo::adaptWallWheelOdometry(source, config, 0.0).twist.twist.linear.x, 0.348);
  // Climbing over-reads, descending under-reads; diagonal travel scales linearly.
  EXPECT_NEAR(
    climbot_gazebo::adaptWallWheelOdometry(source, config, 1.0).twist.twist.linear.x, 0.3, 1e-12);
  source.twist.twist.linear.x = 0.27;
  EXPECT_NEAR(
    climbot_gazebo::adaptWallWheelOdometry(source, config, -1.0).twist.twist.linear.x, 0.3, 1e-12);
  EXPECT_NEAR(climbot_gazebo::gravityCreepRatio(0.5, config), 1.08, 1e-12);
  // Reversing up the wall is uphill travel although the nose points down.
  source.twist.twist.linear.x = -0.348;
  EXPECT_NEAR(
    climbot_gazebo::adaptWallWheelOdometry(source, config, -1.0).twist.twist.linear.x, -0.3,
    1e-12);
  // Only the forward velocity changes.
  EXPECT_DOUBLE_EQ(
    climbot_gazebo::adaptWallWheelOdometry(source, config, 1.0).twist.twist.angular.z, 0.02);
}

TEST(WallWheelOdomAdapter, ReadsTheUpComponentFromTheWallFrameAttitude)
{
  geometry_msgs::msg::Quaternion q;
  EXPECT_NEAR(climbot_gazebo::forwardUpComponent(q), 0.0, 1e-12);
  // Yaw +90 deg about the wall normal points the nose up the wall.
  q.w = std::sqrt(0.5);
  q.z = std::sqrt(0.5);
  EXPECT_NEAR(climbot_gazebo::forwardUpComponent(q), 1.0, 1e-12);
  q.z = -std::sqrt(0.5);
  EXPECT_NEAR(climbot_gazebo::forwardUpComponent(q), -1.0, 1e-12);
}

TEST(WallWheelOdomAdapter, RejectsInvalidParameters)
{
  EXPECT_THROW(
    climbot_gazebo::validateWheelOdomAdapterConfig({-0.01, 0.05, 1e6}),
    std::invalid_argument);
  EXPECT_THROW(
    climbot_gazebo::validateWheelOdomAdapterConfig({0.03, 0.05, 0.0}),
    std::invalid_argument);
  EXPECT_THROW(
    climbot_gazebo::validateWheelOdomAdapterConfig(
      {std::numeric_limits<double>::quiet_NaN(), 0.05, 1e6}), std::invalid_argument);
  EXPECT_THROW(
    climbot_gazebo::validateWheelOdomAdapterConfig({0.03, 0.05, 1e6, 3.0, 0.9}),
    std::invalid_argument);
  EXPECT_THROW(
    climbot_gazebo::validateWheelOdomAdapterConfig(
      {0.03, 0.05, 1e6, 1.16, std::numeric_limits<double>::infinity()}),
    std::invalid_argument);
}

}  // namespace
