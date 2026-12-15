#include "fleet_core/reservation_table.hpp"

namespace fleet_core {

bool ReservationTable::is_free(const Cell& cell, int t, int robot_id) const {
  auto owner = cells_.find(time_key(cell, t));
  if (owner != cells_.end() && owner->second != robot_id) return false;
  auto park = parked_.find(cell_key(cell));
  return park == parked_.end() || park->second.first == robot_id || t < park->second.second;
}

bool ReservationTable::can_move(const Cell& a, const Cell& b, int t, int robot_id) const {
  if (!is_free(b, t + 1, robot_id)) return false;
  auto swapper = moves_.find(move_key(b, a, t));  // someone driving the other way at the same time
  return swapper == moves_.end() || swapper->second == robot_id;
}

bool ReservationTable::can_park(const Cell& cell, int t, int robot_id) const {
  if (!is_free(cell, t, robot_id)) return false;
  auto last = last_use_.find(cell_key(cell));
  int last_time = last == last_use_.end() ? -1 : last->second;
  if (last_time < t) return true;
  for (int s = t; s <= last_time; ++s) {
    auto owner = cells_.find(time_key(cell, s));
    if (owner != cells_.end() && owner->second != robot_id) return false;
  }
  return true;
}

void ReservationTable::reserve(int robot_id, const std::vector<Cell>& path, int start_time) {
  release(robot_id);
  if (path.empty()) return;
  std::vector<Owned> owned;
  owned.reserve(path.size() * 2 + 1);
  for (std::size_t i = 0; i < path.size(); ++i) {
    const int t = start_time + static_cast<int>(i);
    const std::uint64_t key = time_key(path[i], t);
    cells_[key] = robot_id;
    auto& last = last_use_.try_emplace(cell_key(path[i]), -1).first->second;
    if (t > last) last = t;
    owned.push_back({Owned::kCell, key, {}});
    if (i + 1 < path.size()) {
      const MoveKey mk = move_key(path[i], path[i + 1], t);
      moves_[mk] = robot_id;
      owned.push_back({Owned::kMove, 0, mk});
    }
  }
  const std::uint64_t end_key = cell_key(path.back());
  parked_[end_key] = {robot_id, start_time + static_cast<int>(path.size()) - 1};
  owned.push_back({Owned::kPark, end_key, {}});
  owned_[robot_id] = std::move(owned);
}

void ReservationTable::release(int robot_id) {
  auto it = owned_.find(robot_id);
  if (it == owned_.end()) return;
  for (const auto& entry : it->second) {
    if (entry.kind == Owned::kCell) {
      auto c = cells_.find(entry.key);
      if (c != cells_.end() && c->second == robot_id) cells_.erase(c);
    } else if (entry.kind == Owned::kMove) {
      auto m = moves_.find(entry.move);
      if (m != moves_.end() && m->second == robot_id) moves_.erase(m);
    } else {
      auto p = parked_.find(entry.key);
      if (p != parked_.end() && p->second.first == robot_id) parked_.erase(p);
    }
  }
  owned_.erase(it);
}

bool ReservationTable::parked_by(const Cell& cell, int* robot_id, int* since) const {
  auto p = parked_.find(cell_key(cell));
  if (p == parked_.end()) return false;
  *robot_id = p->second.first;
  *since = p->second.second;
  return true;
}

}  // namespace fleet_core
