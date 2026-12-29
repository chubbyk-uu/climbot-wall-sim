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

#include "climbot_gazebo/compact_stats_gui.hpp"

#include <cmath>
#include <gz/msgs/world_stats.pb.h>
#include <gz/plugin/Register.hh>
#include <QMetaObject>

namespace climbot_gazebo
{
ClimbotWorldStats::~ClimbotWorldStats()
{
  node_.Unsubscribe("/world/climbot_wall/stats");
}

QString ClimbotWorldStats::Factor() const
{
  return factor_;
}

void ClimbotWorldStats::LoadConfig(const tinyxml2::XMLElement *)
{
  title = "Realtime factor";
  node_.Subscribe<gz::msgs::WorldStatistics>("/world/climbot_wall/stats",
    [this](const gz::msgs::WorldStatistics & message) {
      const double value = message.real_time_factor();
      const QString text = message.paused() ? "Paused" :
      (std::isfinite(value) && value >= 0.0 ?
      QString::number(value * 100.0, 'f', 1) + "%" : "--");
      // Transport callbacks never touch the QML item from a worker thread.
      QMetaObject::invokeMethod(this, [this, text]() {
        factor_ = text;
        emit FactorChanged();
        }, Qt::QueuedConnection);
    });
}
}  // namespace climbot_gazebo

GZ_ADD_PLUGIN(climbot_gazebo::ClimbotWorldStats, gz::gui::Plugin)
