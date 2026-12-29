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

#ifndef CLIMBOT_GAZEBO__VACUUM_IO_HPP_
#define CLIMBOT_GAZEBO__VACUUM_IO_HPP_
#include "climbot_gazebo/pressure_sensor.hpp"
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <array>
#include <memory>
#include <mutex>
#include <vector>

namespace climbot_gazebo::vacuum
{
class VacuumIO
{
public:
  explicit VacuumIO(const std::shared_ptr<sdf::Element> & sdf);
  void reset();
  std::vector<double> apply(double time);
  double openingArea() const {return openingArea_;}
  void publish(double time, std::vector<double> & state);

private:
  struct Command {double time{};int kind{}, index{}, value{};};
  void enqueue(int kind, int index, int value);
  void execute(const Command & command);
  std::unique_ptr<PressureSensor> sensor_;
  gz::transport::Node::Publisher pressure_, ambient_, truth_;
  std::mutex mutex_;
  std::vector<Command> pending_, events_;
  std::size_t nextEvent_{};
  std::array<bool, 3> enabled_{true, true, true}, failed_{};
  uint64_t revision_{}, rejected_{};
  double nextTruth_{}, truthPeriod_{};
  std::optional<PressureSample> last_;
  std::vector<std::pair<double, double>> openings_;
  double openingArea_{};
  // Destroy the transport subscriptions before the callback-owned state.
  gz::transport::Node node_;
};
}  // namespace climbot_gazebo::vacuum
#endif
