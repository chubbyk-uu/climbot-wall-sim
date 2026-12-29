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

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "climbot_gazebo/total_station_model.hpp"

namespace
{
constexpr double kHalfPi = 1.57079632679489661923;
}  // namespace

TEST(TotalStationModel, AutoFollowsTheProfileAndOverridesWin)
{
  EXPECT_FALSE(climbot_gazebo::resolveComponentEnabled("precision", "auto"));
  EXPECT_TRUE(climbot_gazebo::resolveComponentEnabled("realistic", "auto"));
  EXPECT_TRUE(climbot_gazebo::resolveComponentEnabled("precision", "enabled"));
  EXPECT_FALSE(climbot_gazebo::resolveComponentEnabled("realistic", "disabled"));
}

TEST(TotalStationModel, RejectsUnknownProfilesAndModes)
{
  EXPECT_THROW(
    climbot_gazebo::resolveComponentEnabled("approximate", "auto"), std::invalid_argument);
  EXPECT_THROW(
    climbot_gazebo::resolveComponentEnabled("precision", "sometimes"), std::invalid_argument);
}

TEST(TotalStationModel, ResidualReversesWhenTheRobotReverses)
{
  // The point of rotating into the wall plane: a forward-mounted prism offset
  // must push the measurement the other way once the robot turns around.
  const std::array<double, 3> residual{0.02, 0.0, 0.0};
  const auto forward = climbot_gazebo::rotateRobotResidualToWall(residual, 0.0);
  const auto reversed = climbot_gazebo::rotateRobotResidualToWall(residual, 2.0 * kHalfPi);
  EXPECT_NEAR(forward[0], 0.02, 1e-12);
  EXPECT_NEAR(reversed[0], -0.02, 1e-12);
}

TEST(TotalStationModel, ResidualRotatesLateralIntoTheWallPlane)
{
  const std::array<double, 3> residual{0.0, 0.01, 0.003};
  const auto rotated = climbot_gazebo::rotateRobotResidualToWall(residual, kHalfPi);
  EXPECT_NEAR(rotated[0], -0.01, 1e-12);
  EXPECT_NEAR(rotated[1], 0.0, 1e-12);
  // The wall normal is shared, so the third component never rotates.
  EXPECT_NEAR(rotated[2], 0.003, 1e-12);
}

TEST(TotalStationModel, AppliesAClockCorrectionInNanoseconds)
{
  EXPECT_EQ(climbot_gazebo::timestampWithClockErrorNs(1'000'000'000LL, 0.02), 1'020'000'000LL);
  EXPECT_EQ(climbot_gazebo::timestampWithClockErrorNs(1'000'000'000LL, -0.02), 980'000'000LL);
}

TEST(TotalStationModel, ClampsANegativeStampToZero)
{
  // builtin_interfaces/Time has no negative nanosecond representation.
  EXPECT_EQ(climbot_gazebo::timestampWithClockErrorNs(1'000'000LL, -5.0), 0LL);
}
