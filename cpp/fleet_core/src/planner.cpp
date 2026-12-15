#include "fleet_core/planner.hpp"

#include <cstdlib>
#include <deque>
#include <map>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace fleet_core {

namespace {

int manhattan(const Cell& a, const Cell& b) { return std::abs(a.first - b.first) + std::abs(a.second - b.second); }

std::uint64_t state_key(const Cell& c, int t) {
  return (static_cast<std::uint64_t>(c.first & 0xffff) << 48) |
         (static_cast<std::uint64_t>(c.second & 0xffff) << 32) | static_cast<std::uint32_t>(t);
}

}  // namespace

AStarResult astar(const Grid& grid, const Cell& start, const Cell& goal) {
  // Heap entries (f, h, counter, cell), smallest first: identical ordering to fleet/planner.py.
  using Entry = std::tuple<int, int, long, int>;  // cell stored as its index
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  const int n = grid.rows() * grid.cols();
  std::vector<int> g(n, 1'000'000'000), came_from(n, -1);
  std::vector<char> closed(n, 0);
  long counter = 0;
  const int s = grid.index(start), goal_index = grid.index(goal);
  g[s] = 0;
  open.emplace(manhattan(start, goal), manhattan(start, goal), counter++, s);
  AStarResult result;
  while (!open.empty()) {
    const int idx = std::get<3>(open.top());
    open.pop();
    if (closed[idx]) continue;
    closed[idx] = 1;
    ++result.expanded;
    if (idx == goal_index) {
      for (int i = idx; i != -1; i = came_from[i]) result.path.insert(result.path.begin(), {i / grid.cols(), i % grid.cols()});
      return result;
    }
    const Cell cell{idx / grid.cols(), idx % grid.cols()};
    for (const auto& nxt : grid.neighbors(cell)) {
      const int ni = grid.index(nxt);
      const int new_g = g[idx] + 1;
      if (new_g < g[ni]) {
        g[ni] = new_g;
        came_from[ni] = idx;
        const int h = manhattan(nxt, goal);
        open.emplace(new_g + h, h, counter++, ni);
      }
    }
  }
  return result;
}

const std::vector<int>& distances_to(const Grid& grid, const Cell& goal) {
  static std::map<std::pair<const Grid*, int>, std::vector<int>> cache;
  const auto key = std::make_pair(&grid, grid.index(goal));
  auto it = cache.find(key);
  if (it != cache.end()) return it->second;
  std::vector<int> dist(grid.rows() * grid.cols(), -1);
  std::deque<Cell> frontier{goal};
  dist[grid.index(goal)] = 0;
  while (!frontier.empty()) {
    const Cell cell = frontier.front();
    frontier.pop_front();
    for (const auto& nxt : grid.neighbors(cell)) {
      if (dist[grid.index(nxt)] < 0) {
        dist[grid.index(nxt)] = dist[grid.index(cell)] + 1;
        frontier.push_back(nxt);
      }
    }
  }
  return cache.emplace(key, std::move(dist)).first->second;
}

std::optional<std::vector<Cell>> space_time_astar(const Grid& grid, const ReservationTable& table,
                                                  int robot_id, const Cell& start, const Cell& goal,
                                                  int start_time, int horizon, int max_detour) {
  int parker = 0, since = 0;
  if (table.parked_by(goal, &parker, &since) && parker != robot_id) return std::nullopt;
  const std::vector<int>& dist = distances_to(grid, goal);
  if (dist[grid.index(start)] < 0) return std::nullopt;
  if (horizon < 0) horizon = 2 * dist[grid.index(start)] + 30;
  const int limit = start_time + horizon;
  const int budget = max_detour >= 0 ? dist[grid.index(start)] + max_detour : 1'000'000'000;

  // Heap entries (f, counter, row, col, t, moves): same order as the Python heap.
  using Entry = std::tuple<int, long, int, int, int, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::unordered_map<std::uint64_t, std::uint64_t> came_from;
  std::unordered_set<std::uint64_t> seen{state_key(start, start_time)};
  long counter = 0;
  open.emplace(dist[grid.index(start)], counter++, start.first, start.second, start_time, 0);

  while (!open.empty()) {
    const auto [f, order, r, c, t, moves] = open.top();
    open.pop();
    const Cell cell{r, c};
    if (cell == goal && table.can_park(cell, t, robot_id)) {
      std::vector<Cell> path{cell};
      std::uint64_t state = state_key(cell, t);
      for (auto it = came_from.find(state); it != came_from.end(); it = came_from.find(state)) {
        state = it->second;
        path.push_back({static_cast<int>((state >> 48) & 0xffff), static_cast<int>((state >> 32) & 0xffff)});
      }
      return std::vector<Cell>(path.rbegin(), path.rend());
    }
    if (t >= limit) continue;
    std::vector<Cell> options{cell};  // staying put = waiting one second
    for (const auto& n : grid.neighbors(cell)) options.push_back(n);
    for (const auto& nxt : options) {
      const std::uint64_t state = state_key(nxt, t + 1);
      const int new_moves = moves + (nxt != cell ? 1 : 0);
      if (new_moves + dist[grid.index(nxt)] > budget) continue;  // too long a detour: better to wait
      if (seen.count(state) || !table.can_move(cell, nxt, t, robot_id)) continue;
      seen.insert(state);
      came_from[state] = state_key(cell, t);
      const int g = t + 1 - start_time;
      open.emplace(g + dist[grid.index(nxt)], counter++, nxt.first, nxt.second, t + 1, new_moves);
    }
  }
  return std::nullopt;
}

}  // namespace fleet_core
