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

#ifndef CLIMBOT_CONTROL__COMMAND_WATCHDOG_HPP_
#define CLIMBOT_CONTROL__COMMAND_WATCHDOG_HPP_

#include "climbot_control/line_tracker.hpp"

namespace climbot_control
{

class CommandWatchdog
{
public:
  explicit CommandWatchdog(double timeout_s);

  bool accept(const Command & command, double received_time_s);
  Command commandAt(double current_time_s) const;
  bool timedOut(double current_time_s) const;

private:
  double timeout_s_;
  double received_time_s_{0.0};
  Command command_{};
  bool have_command_{false};
};

}  // namespace climbot_control

#endif  // CLIMBOT_CONTROL__COMMAND_WATCHDOG_HPP_
