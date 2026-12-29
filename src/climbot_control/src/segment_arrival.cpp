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

#include "climbot_control/segment_arrival.hpp"

#include <cmath>

namespace climbot_control
{

void SegmentArrival::reset()
{
  settling_ = false;
  settle_started_s_ = 0.0;
}

bool SegmentArrival::update(
  double now_s, double position_error, double heading_error,
  double linear_speed, double angular_speed, const Tolerances & tolerances)
{
  const double heading = std::abs(heading_error);
  const bool stopped = linear_speed <= tolerances.linear_speed &&
    angular_speed <= tolerances.angular_speed;
  const bool inside_loose = position_error <= tolerances.position_exit &&
    heading <= tolerances.heading_exit && stopped;
  const bool inside_tight = position_error <= tolerances.position &&
    heading <= tolerances.heading && stopped;

  if (!inside_loose) {
    reset();
    return false;
  }
  if (!inside_tight) {
    // Inside the loose band but not the tight one: hold, but do not finish.
    //
    // The settle already started is kept - that is what the two bands are for,
    // and restarting the clock every time the robot drifts across the tight
    // edge would mean a robot settling right on it never finishes. But the
    // segment is not completed from out here either: completing needs the
    // tight band, at the moment of completing, and the loose band only decides
    // how much drift is tolerated on the way there.
    return false;
  }
  if (!settling_) {
    settling_ = true;
    settle_started_s_ = now_s;
    return false;
  }
  return (now_s - settle_started_s_) >= tolerances.settle_s;
}

}  // namespace climbot_control
