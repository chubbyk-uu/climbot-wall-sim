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

#ifndef CLIMBOT_DESCRIPTION__WALL_FRAME_HPP_
#define CLIMBOT_DESCRIPTION__WALL_FRAME_HPP_

#include <array>
#include <map>
#include <string>

#include "climbot_description/geometry.hpp"

namespace climbot_description
{

/// Right-handed wall work frame: +X along the wall, +Y up, +Z outward.
///
/// The origin is the wall's lower-left corner, so the working surface is
/// x in [0, width] and y in [0, height] and no wall coordinate is negative.
/// The stored pose is that of the wall frame expressed in the Gazebo world
/// frame, so positionFromWorld maps world coordinates into wall ones.
///
/// This is the single implementation of that transform. The Python package
/// binds to it rather than repeating it: every node that converts Gazebo truth
/// into wall coordinates has to agree, and two implementations of one
/// convention is how they stop agreeing.
class WallFrame
{
public:
  WallFrame(
    const std::array<double, 3> & origin_xyz,
    const std::array<double, 3> & origin_rpy,
    const std::map<std::string, double> & surface = {});

  /// Load a wall frame from a YAML file with a top-level `wall` key.
  static WallFrame fromYaml(const std::string & path);

  Vector3 positionFromWorld(const Vector3 & position) const;
  Quaternion orientationFromWorld(const Quaternion & quaternion) const;
  Quaternion rotationWorldFromWall() const {return world_from_wall_;}

  const std::array<double, 3> & origin() const {return origin_;}
  const std::array<double, 3> & rollPitchYaw() const {return roll_pitch_yaw_;}
  const std::map<std::string, double> & surface() const {return surface_;}

private:
  std::array<double, 3> origin_{};
  std::array<double, 3> roll_pitch_yaw_{};
  std::map<std::string, double> surface_;
  Quaternion world_from_wall_;
  Quaternion wall_from_world_;
};

}  // namespace climbot_description

#endif  // CLIMBOT_DESCRIPTION__WALL_FRAME_HPP_
