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

// A diagnostic of ODE's face-normal rule at a triangle vertex, not a solver fix.
#include <ode/ode.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>

int main()
{
  if (!dInitODE2(0)) {return 2;}
  bool reproduced = true;
  std::cout << std::setprecision(17) << "{\"cases\":[";
  for (bool vertex : {false, true}) {
    std::array<dReal, 9> points = vertex ? std::array<dReal, 9>{
      0, 0, 0, .00001, 0, -.00008, 0, .00001, 0} : std::array<dReal, 9>{
      -.01, -.01, 0, .01, -.01, 0, 0, .01, 0};
    std::array<dTriIndex, 3> indices{0, 1, 2};
    auto data = dGeomTriMeshDataCreate();
    dGeomTriMeshDataBuildDouble(data, points.data(), 3*sizeof(dReal), 3,
      indices.data(), 3, 3*sizeof(dTriIndex));
    auto mesh = dCreateTriMesh(nullptr, data, nullptr, nullptr, nullptr);
    auto sphere = dCreateSphere(nullptr, .0001);
    dGeomSetPosition(sphere, 0, 0, .000099);
    dContactGeom contacts[8];
    const int count = dCollide(mesh, sphere, 8, contacts, sizeof(dContactGeom));
    double angle = -1;
    if (count) {
      const auto & normal = contacts[0].normal;
      const double length = std::sqrt(normal[0]*normal[0]+normal[1]*normal[1]+normal[2]*normal[2]);
      angle = std::acos(std::clamp(std::abs(normal[2])/length, 0.0, 1.0))*180/std::acos(-1.0);
    }
    reproduced = reproduced && count > 0 && (vertex ? angle > 80 : angle < 1e-6);
    if (vertex) {std::cout << ',';}
    std::cout << "{\"location\":\"" << (vertex ? "steep_face_vertex" : "flat_face_interior") <<
      "\",\"contacts\":" << count << ",\"normal_from_vertical_deg\":" << angle << '}';
    dGeomDestroy(sphere);dGeomDestroy(mesh);dGeomTriMeshDataDestroy(data);
  }
  std::cout << "],\"face_normal_rule_reproduced\":" << (reproduced ? "true" : "false") << "}\n";
  dCloseODE();return reproduced ? 0 : 1;
}
