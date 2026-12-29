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

#ifndef CLIMBOT_GAZEBO__COMPACT_STATS_GUI_HPP_
#define CLIMBOT_GAZEBO__COMPACT_STATS_GUI_HPP_

#include <gz/gui/Plugin.hh>
#include <gz/transport/Node.hh>
#include <QString>

namespace climbot_gazebo
{
class ClimbotWorldStats : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(QString factor READ Factor NOTIFY FactorChanged)

public:
  ~ClimbotWorldStats() override;
  QString Factor() const;

signals:
  void FactorChanged();

protected:
  void LoadConfig(const tinyxml2::XMLElement * element) override;

private:
  QString factor_{"--"};
  gz::transport::Node node_;
};
}  // namespace climbot_gazebo
#endif  // CLIMBOT_GAZEBO__COMPACT_STATS_GUI_HPP_
