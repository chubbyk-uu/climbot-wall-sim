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

#include "climbot_control/command_watchdog.hpp"

#include <cmath>
#include <stdexcept>

namespace climbot_control
{

CommandWatchdog::CommandWatchdog(double timeout_s)
: timeout_s_(timeout_s)
{
  if (!std::isfinite(timeout_s_) || timeout_s_ <= 0.0) {
    throw std::invalid_argument("Watchdog timeout must be positive and finite.");
  }
}

bool CommandWatchdog::accept(const Command & command, double received_time_s)
{
  if (!std::isfinite(command.linear) || !std::isfinite(command.angular) ||
    !std::isfinite(received_time_s))
  {
    command_ = {};
    have_command_ = false;
    return false;
  }
  command_ = command;
  received_time_s_ = received_time_s;
  have_command_ = true;
  return true;
}

bool CommandWatchdog::timedOut(double current_time_s) const
{
  return !std::isfinite(current_time_s) || !have_command_ ||
         current_time_s < received_time_s_ ||
         current_time_s - received_time_s_ > timeout_s_;
}

Command CommandWatchdog::commandAt(double current_time_s) const
{
  return timedOut(current_time_s) ? Command{} : command_;
}

}  // namespace climbot_control
