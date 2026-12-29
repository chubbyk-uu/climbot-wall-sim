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

#include "climbot_control/segment_duration.hpp"

#include <algorithm>
#include <cmath>

#include "climbot_control/travel_profile.hpp"
#include "climbot_control/turn_profile.hpp"

namespace climbot_control
{

double estimateTurnDuration(double turn_angle, const DurationModel & model)
{
  if (!std::isfinite(turn_angle)) {
    return model.segmentOverhead();
  }
  const auto profile = planTurn(turn_angle, model.max_turn_rate, model.turn_acceleration);
  return profile.duration + model.segmentOverhead();
}

double estimateTravelDuration(double length, const DurationModel & model)
{
  if (!std::isfinite(length) || length <= 0.0 ||
    !(model.cruise_speed > 0.0) || !(model.linear_acceleration > 0.0) ||
    !(model.braking_deceleration > 0.0))
  {
    return 0.0;
  }
  // The same curve the time-parameterised controller drives from, only asked
  // for the pair of ramps the distance-based controller actually produces: it
  // accelerates at the rate limiter's bound and brakes on the far gentler
  // distance-to-stop curve.
  return planTravel(
    length, model.cruise_speed, model.linear_acceleration,
    model.braking_deceleration).duration;
}

double estimateSegmentDuration(double length, double turn_angle, const DurationModel & model)
{
  return estimateTurnDuration(turn_angle, model) + estimateTravelDuration(length, model);
}

}  // namespace climbot_control
