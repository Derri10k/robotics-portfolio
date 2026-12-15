// Path planners: plain A* on the grid, and space-time A* around other robots' bookings.
#pragma once

#include <optional>
#include <vector>

#include "fleet_core/grid.hpp"
#include "fleet_core/reservation_table.hpp"

namespace fleet_core {

constexpr int kMaxDetour = 4;  // same as fleet/traffic.py MAX_DETOUR

struct AStarResult {
  std::vector<Cell> path;  // empty if there is no path
  int expanded = 0;
};

// Shortest 4-connected path (Manhattan heuristic), like fleet/planner.py astar().
AStarResult astar(const Grid& grid, const Cell& start, const Cell& goal);

// True driving distance from every cell to goal (-1 = unreachable).
const std::vector<int>& distances_to(const Grid& grid, const Cell& goal);

// Port of fleet/traffic.py space_time_astar(). horizon < 0 means "default";
// max_detour < 0 means "no limit". Returns nullopt when no route is found.
std::optional<std::vector<Cell>> space_time_astar(const Grid& grid, const ReservationTable& table,
                                                  int robot_id, const Cell& start, const Cell& goal,
                                                  int start_time, int horizon = -1,
                                                  int max_detour = kMaxDetour);

}  // namespace fleet_core
