#include <gtest/gtest.h>

#include <vector>

#include "rmcl_controllers/trajectory_sampler.hpp"

using rmcl_controllers::TrajectorySampler;
using rmcl_controllers::Waypoint;

TEST(TrajectorySampler, StartsAtStartAndEndsAtGoal)
{
  TrajectorySampler traj({0.0, 1.0}, {Waypoint{2.0, {1.0, -1.0}, {0.0, 0.0}}});
  EXPECT_DOUBLE_EQ(traj.sample(0.0).positions[0], 0.0);
  EXPECT_DOUBLE_EQ(traj.sample(2.0).positions[1], -1.0);
  EXPECT_DOUBLE_EQ(traj.sample(5.0).positions[0], 1.0);
  EXPECT_DOUBLE_EQ(traj.sample(5.0).velocities[0], 0.0);
  EXPECT_DOUBLE_EQ(traj.duration(), 2.0);
}

TEST(TrajectorySampler, PassesThroughWaypoints)
{
  TrajectorySampler traj({0.0}, {Waypoint{1.0, {0.5}, {0.3}}, Waypoint{2.0, {2.0}, {0.0}}});
  EXPECT_NEAR(traj.sample(1.0).positions[0], 0.5, 1e-12);
  EXPECT_NEAR(traj.sample(1.0).velocities[0], 0.3, 1e-12);
}

TEST(TrajectorySampler, VelocityMatchesChangeInPosition)
{
  TrajectorySampler traj({0.0}, {Waypoint{1.0, {0.5}, {0.8}}, Waypoint{2.5, {2.0}, {0.0}}});
  const double h = 1e-6;
  for (double t = 0.1; t < 2.4; t += 0.17) {
    const double numeric = (traj.sample(t + h).positions[0] - traj.sample(t - h).positions[0]) / (2 * h);
    EXPECT_NEAR(traj.sample(t).velocities[0], numeric, 1e-5);
  }
}

TEST(TrajectorySampler, MissingVelocitiesMeanStopAtWaypoint)
{
  TrajectorySampler traj({0.0}, {Waypoint{1.0, {1.0}, {}}});
  EXPECT_NEAR(traj.sample(1.0 - 1e-9).velocities[0], 0.0, 1e-6);
}
