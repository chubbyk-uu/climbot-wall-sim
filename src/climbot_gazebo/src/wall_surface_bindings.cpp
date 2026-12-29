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
#include "climbot_gazebo/wall_surface.hpp"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
namespace py = pybind11;
using Surface = climbot_gazebo::WallSurface;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
PYBIND11_MODULE(_climbot_surface, module)
{
  py::class_<Surface>(module, "WallSurface")
  .def(py::init<const std::string &>())
  .def("evaluate", [](const Surface & surface, Array u, Array v, int kind) {
      auto a = u.request(), b = v.request();
      if (a.shape != b.shape || kind < 0 || kind > 2) {
        throw py::value_error("surface arrays must have matching shapes and a valid query kind");
      }
      py::array_t<double> out(a.shape);auto dst = out.mutable_data();
      auto x = static_cast<const double *>(a.ptr), y = static_cast<const double *>(b.ptr);
      {py::gil_scoped_release release;
        for (py::ssize_t i = 0; i < a.size; ++i) {
          dst[i] = kind == 0 ? surface.height(x[i], y[i]) :
          (kind == 1 ? surface.roughness(x[i], y[i]) : surface.grooveDepth(x[i], y[i]));
        }
      }
      return out;
  })
  .def("seal_leak", [](const Surface & surface, Array input, double band,
    double freeHeight, double drape, double transition, double width, double height,
    int refinement) {
      if (input.ndim() != 2 || input.shape(0) != 4 || input.shape(1) != 3) {
        throw py::value_error("seal corners must have shape [4,3]");
      }
      std::array<std::array<double, 3>, 4> corners;
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 3; ++j) {
          corners[i][j] = input.data()[3 * i + j];
        }
      }
      climbot_gazebo::SealLeak result;
      {py::gil_scoped_release release;
        result = surface.sealLeak(corners, band, freeHeight, drape, transition,
        {width, height}, refinement);}
      py::dict out;out["area_m2"] = result.area_m2;
      out["channel_area_m2"] = result.channel_area_m2;
      out["evaluations"] = result.evaluations;return out;
  });
  py::class_<climbot_gazebo::SphereEnvelope>(module, "SphereEnvelope")
  .def(py::init([](Array u, Array v, Array heights) {
      if (u.ndim() != 1 || v.ndim() != 1 || heights.ndim() != 2 ||
      heights.shape(0) != v.size() || heights.shape(1) != u.size())
      {
        throw py::value_error("envelope needs 1D axes and matching [v,u] source heights");
      }
      return climbot_gazebo::SphereEnvelope(
        {u.data(), u.data() + u.size()}, {v.data(), v.data() + v.size()},
        {heights.data(), heights.data() + heights.size()});
  }))
  .def("evaluate", [](const climbot_gazebo::SphereEnvelope & surface, Array u, Array v, double r) {
      if (u.request().shape != v.request().shape) {
        throw py::value_error("envelope coordinates must have matching shapes");
      }
      py::array_t<double> out(u.request().shape);auto dst = out.mutable_data();
      auto x = u.data(), y = v.data();
      {py::gil_scoped_release release;
        for (py::ssize_t i = 0; i < u.size(); ++i) {
          dst[i] = surface.height(x[i], y[i], r);
        }
      }
      return out;
  });

}
