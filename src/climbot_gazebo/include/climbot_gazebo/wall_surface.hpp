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
#ifndef CLIMBOT_GAZEBO__WALL_SURFACE_HPP_
#define CLIMBOT_GAZEBO__WALL_SURFACE_HPP_
#include <array>
#include <string>
#include <vector>
namespace climbot_gazebo
{
struct SealLeak
{
  double area_m2{}, channel_area_m2{};
  std::size_t evaluations{};
};
// SI wall coordinates. Immutable, precomputed coefficients; queries allocate nothing.
// Seed realization is an offline operation; serialized modes are shared with runtime.
class WallSurface
{
public:
  explicit WallSurface(const std::string & resolved_yaml);
  double roughness(double u, double v) const;
  double grooveDepth(double u, double v) const;
  double height(double u, double v) const {return roughness(u, v) - grooveDepth(u, v);}
  std::array<double, 3> normal(double u, double v, double epsilon = 1e-6) const;
  // Feature-split perimeter integration, independent of mechanical quadrature.
  // corners are attachment points in the wall frame, ordered around the seal.
  SealLeak sealLeak(
    const std::array<std::array<double, 3>, 4> & corners,
    double band, double free_height, double drape, double transition,
    const std::array<double, 2> & wall_size, int refinement = 1) const;

private:
  struct Mode {double ku, kv, phase, weight;};
  struct Groove
  {
    double u, v, du, dv, length, width, lo, hi, scale, shoulder, taper, radius, chamfer;
    bool trapezoid;
  };
  std::vector<Mode> modes_;
  std::vector<Groove> grooves_;
};
// Offline spherical dilation of sampled native source heights. The source grid
// must include feature rims; callers independently bound discretization error.
class SphereEnvelope
{
public:
  SphereEnvelope(std::vector<double> u, std::vector<double> v, std::vector<double> height);
  double height(double u, double v, double radius) const;

private:
  std::vector<double> u_, v_, heights_;
  double maximum_;
};
}  // namespace climbot_gazebo
#endif  // CLIMBOT_GAZEBO__WALL_SURFACE_HPP_
