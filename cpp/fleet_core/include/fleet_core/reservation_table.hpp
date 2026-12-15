// Space-time reservation table: who has booked which cell at which second.
// A line-by-line port of fleet/traffic.py's ReservationTable, so both give identical results.
#pragma once

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "fleet_core/grid.hpp"

namespace fleet_core {

class ReservationTable {
 public:
  bool is_free(const Cell& cell, int t, int robot_id) const;
  bool can_move(const Cell& a, const Cell& b, int t, int robot_id) const;
  bool can_park(const Cell& cell, int t, int robot_id) const;
  void reserve(int robot_id, const std::vector<Cell>& path, int start_time);
  void release(int robot_id);
  // The robot parked on this cell and the time it parked, if any.
  bool parked_by(const Cell& cell, int* robot_id, int* since) const;

 private:
  // Keys packed into 64 bits for fast hashing: 16 bits per coordinate, 32 bits of time.
  static std::uint64_t cell_key(const Cell& c) {
    return (static_cast<std::uint64_t>(c.first & 0xffff) << 16) | static_cast<std::uint64_t>(c.second & 0xffff);
  }
  static std::uint64_t time_key(const Cell& c, int t) {
    return (cell_key(c) << 32) | static_cast<std::uint32_t>(t);
  }

  struct MoveKey {
    std::uint64_t from_to;  // both cells
    int t;
    bool operator==(const MoveKey& o) const { return from_to == o.from_to && t == o.t; }
  };
  struct MoveKeyHash {
    std::size_t operator()(const MoveKey& k) const {
      return std::hash<std::uint64_t>()(k.from_to * 0x9E3779B97F4A7C15ULL ^ static_cast<std::uint32_t>(k.t));
    }
  };
  static MoveKey move_key(const Cell& a, const Cell& b, int t) { return {(cell_key(a) << 32) | cell_key(b), t}; }

  struct Owned {
    enum Kind { kCell, kMove, kPark } kind;
    std::uint64_t key;
    MoveKey move;
  };

  std::unordered_map<std::uint64_t, int> cells_;                    // (cell, t) -> robot
  std::unordered_map<MoveKey, int, MoveKeyHash> moves_;             // (from, to, t) -> robot
  std::unordered_map<std::uint64_t, std::pair<int, int>> parked_;   // cell -> (robot, from time)
  std::unordered_map<std::uint64_t, int> last_use_;                 // cell -> latest booked time
  std::unordered_map<int, std::vector<Owned>> owned_;               // robot -> its bookings
};

}  // namespace fleet_core
