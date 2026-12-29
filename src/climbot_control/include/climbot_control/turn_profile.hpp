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

#ifndef CLIMBOT_CONTROL__TURN_PROFILE_HPP_
#define CLIMBOT_CONTROL__TURN_PROFILE_HPP_

namespace climbot_control
{
struct TurnProfile
{
  double sign{1.0};
  double peak_rate{0.0};
  double ramp_duration{0.0};
  double coast_duration{0.0};
  double acceleration{0.0};
  double duration{0.0};

  bool isTrapezoidal() const noexcept {return coast_duration > 0.0;}
};

struct TurnSample
{
  double angle{0.0};
  double angular_rate{0.0};
};

TurnProfile planTurn(double delta_angle, double max_rate, double acceleration);
TurnSample sampleTurn(const TurnProfile & profile, double elapsed);
}  // namespace climbot_control
#endif
