// Samples a list of timed waypoints at any moment in time.
//
// Between two waypoints we use cubic Hermite interpolation: it matches the
// position AND velocity at both ends, so the reference has no sudden jumps.
#pragma once

#include <cstddef>
#include <utility>
#include <vector>

namespace rmcl_controllers
{

struct Waypoint
{
  double time{0.0};                // seconds from the start of the trajectory
  std::vector<double> positions;   // one per joint
  std::vector<double> velocities;  // one per joint (empty = zero)
};

struct Sample
{
  std::vector<double> positions;
  std::vector<double> velocities;
};

class TrajectorySampler
{
public:
  // start: where the joints are when the trajectory begins (used as a waypoint at t = 0)
  TrajectorySampler(const std::vector<double> & start, std::vector<Waypoint> waypoints)
  : waypoints_(std::move(waypoints))
  {
    Waypoint first{0.0, start, std::vector<double>(start.size(), 0.0)};
    if (waypoints_.empty() || waypoints_.front().time > 0.0) {
      waypoints_.insert(waypoints_.begin(), first);
    }
    for (auto & w : waypoints_) {
      if (w.velocities.size() != w.positions.size()) {
        w.velocities.assign(w.positions.size(), 0.0);
      }
    }
  }

  double duration() const { return waypoints_.back().time; }
  bool finished(double t) const { return t >= duration(); }

  Sample sample(double t) const
  {
    if (t <= waypoints_.front().time) {
      return {waypoints_.front().positions, std::vector<double>(waypoints_.front().positions.size(), 0.0)};
    }
    if (t >= waypoints_.back().time) {
      return {waypoints_.back().positions, std::vector<double>(waypoints_.back().positions.size(), 0.0)};
    }
    std::size_t i = 1;
    while (waypoints_[i].time < t) {
      ++i;
    }
    const Waypoint & a = waypoints_[i - 1];
    const Waypoint & b = waypoints_[i];
    const double h = b.time - a.time;
    const double s = (t - a.time) / h;
    // Hermite basis functions and their derivatives
    const double h00 = 2 * s * s * s - 3 * s * s + 1, h10 = s * s * s - 2 * s * s + s;
    const double h01 = -2 * s * s * s + 3 * s * s, h11 = s * s * s - s * s;
    const double d00 = (6 * s * s - 6 * s) / h, d10 = 3 * s * s - 4 * s + 1;
    const double d01 = (-6 * s * s + 6 * s) / h, d11 = 3 * s * s - 2 * s;

    Sample out;
    out.positions.resize(a.positions.size());
    out.velocities.resize(a.positions.size());
    for (std::size_t j = 0; j < a.positions.size(); ++j) {
      out.positions[j] = h00 * a.positions[j] + h10 * h * a.velocities[j] + h01 * b.positions[j] +
        h11 * h * b.velocities[j];
      out.velocities[j] = d00 * a.positions[j] + d10 * a.velocities[j] + d01 * b.positions[j] +
        d11 * b.velocities[j];
    }
    return out;
  }

private:
  std::vector<Waypoint> waypoints_;
};

}  // namespace rmcl_controllers
