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

#ifndef CLIMBOT_GAZEBO__FAN_VISUALS_GUI_HPP_
#define CLIMBOT_GAZEBO__FAN_VISUALS_GUI_HPP_

#include <array>
#include <memory>
#include <mutex>
#include <optional>
#include <gz/gui/Plugin.hh>
#include <gz/math/Quaternion.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/transport/Node.hh>

namespace climbot_gazebo
{
// Display animation only. No rotor rigid bodies, torque, collision or sensor
// pixels are changed. 0.6 rev/s at normalized speed 1 makes motion readable;
// actual motor RPM is not known and is not inferred from the display speed.
class ClimbotFanVisuals : public gz::gui::Plugin
{
  Q_OBJECT

public:
  ~ClimbotFanVisuals() override;

protected:
  void LoadConfig(const tinyxml2::XMLElement *) override;
  bool eventFilter(QObject * object, QEvent * event) override;

private:
  std::mutex mutex_;
  std::array<double, 3> angles_{};
  std::array<double, 3> previousSpeeds_{};
  std::optional<double> previousTime_, generation_;
  // Rendering objects are accessed exclusively from the PreRender callback.
  std::weak_ptr<gz::rendering::Scene> scene_;
  std::array<std::weak_ptr<gz::rendering::Visual>, 3> rotors_;
  std::array<gz::math::Quaterniond, 3> baseRotations_;
  gz::transport::Node node_;
};
}  // namespace climbot_gazebo
#endif  // CLIMBOT_GAZEBO__FAN_VISUALS_GUI_HPP_
