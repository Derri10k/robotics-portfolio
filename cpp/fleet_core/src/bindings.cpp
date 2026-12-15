// Python bindings: exposes the C++ planner core as the module fleet.fleet_core.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "fleet_core/planner.hpp"

namespace py = pybind11;
using namespace fleet_core;

PYBIND11_MODULE(fleet_core, m) {
  m.doc() = "C++ planner core for the fleet: grid A*, reservation table and space-time A*";

  py::class_<Grid>(m, "Grid")
      .def(py::init<int, int, std::vector<std::uint8_t>>(), py::arg("rows"), py::arg("cols"), py::arg("free_cells"))
      .def_property_readonly("rows", &Grid::rows)
      .def_property_readonly("cols", &Grid::cols)
      .def("is_free", &Grid::is_free)
      .def("neighbors", &Grid::neighbors);

  py::class_<ReservationTable>(m, "ReservationTable")
      .def(py::init<>())
      .def("is_free", &ReservationTable::is_free, py::arg("cell"), py::arg("t"), py::arg("robot_id"))
      .def("can_move", &ReservationTable::can_move, py::arg("a"), py::arg("b"), py::arg("t"), py::arg("robot_id"))
      .def("can_park", &ReservationTable::can_park, py::arg("cell"), py::arg("t"), py::arg("robot_id"))
      .def("reserve", &ReservationTable::reserve, py::arg("robot_id"), py::arg("path"), py::arg("start_time"))
      .def("release", &ReservationTable::release, py::arg("robot_id"));

  m.def(
      "astar",
      [](const Grid& grid, const Cell& start, const Cell& goal) {
        AStarResult r = astar(grid, start, goal);
        return py::make_tuple(r.path, r.expanded);
      },
      py::arg("grid"), py::arg("start"), py::arg("goal"), "Shortest path and the number of cells searched");

  m.def(
      "space_time_astar",
      [](const Grid& grid, const ReservationTable& table, int robot_id, const Cell& start, const Cell& goal,
         int start_time, int horizon, int max_detour) -> py::object {
        auto path = space_time_astar(grid, table, robot_id, start, goal, start_time, horizon, max_detour);
        if (!path) return py::none();
        return py::cast(*path);
      },
      py::arg("grid"), py::arg("table"), py::arg("robot_id"), py::arg("start"), py::arg("goal"),
      py::arg("start_time"), py::arg("horizon") = -1, py::arg("max_detour") = kMaxDetour,
      "Collision-free route (one cell per second), or None");
}
