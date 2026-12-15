// Plain C++ unit tests for the planner core (run with ctest). No Python needed.
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

#include "fleet_core/planner.hpp"

using namespace fleet_core;

// A T-junction:   #######
//                 #.....#
//                 ###.###
//                 #######
Grid t_junction() {
  const std::vector<std::string> rows = {"#######", "#.....#", "###.###", "#######"};
  std::vector<std::uint8_t> free;
  for (const auto& row : rows)
    for (char ch : row) free.push_back(ch == '.' ? 1 : 0);
  return Grid(4, 7, free);
}

void test_astar_straight_line() {
  Grid g = t_junction();
  AStarResult r = astar(g, {1, 1}, {1, 5});
  assert(r.path.size() == 5);
  assert(r.path.front() == Cell(1, 1) && r.path.back() == Cell(1, 5));
}

void test_reservations_block_others_only() {
  ReservationTable table;
  table.reserve(0, {{1, 1}, {1, 2}, {1, 3}}, 0);
  assert(!table.is_free({1, 2}, 1, 1));
  assert(table.is_free({1, 2}, 1, 0));
  assert(!table.is_free({1, 3}, 50, 1));  // parked at the end
  assert(!table.can_move({1, 2}, {1, 1}, 0, 1));  // head-on swap
  table.release(0);
  assert(table.is_free({1, 3}, 50, 1));
}

void test_space_time_planner_avoids_a_crossing_robot() {
  Grid g = t_junction();
  ReservationTable table;
  table.reserve(0, {{1, 1}, {1, 2}, {1, 3}, {1, 4}, {1, 5}}, 0);
  auto path = space_time_astar(g, table, 1, {2, 3}, {1, 3}, 0);
  assert(path.has_value());
  assert(path->back() == Cell(1, 3));
  assert(path->size() - 1 != 2);  // must not arrive while robot 0 is there
  for (std::size_t t = 0; t < path->size(); ++t) assert(table.is_free((*path)[t], static_cast<int>(t), 1));
}

void test_goal_occupied_forever() {
  Grid g = t_junction();
  ReservationTable table;
  table.reserve(0, {{1, 5}}, 0);
  assert(!space_time_astar(g, table, 1, {1, 1}, {1, 5}, 0).has_value());
}

int main() {
  test_astar_straight_line();
  test_reservations_block_others_only();
  test_space_time_planner_avoids_a_crossing_robot();
  test_goal_occupied_forever();
  std::cout << "All fleet_core C++ tests passed\n";
  return 0;
}
