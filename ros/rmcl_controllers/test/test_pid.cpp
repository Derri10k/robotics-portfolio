#include <gtest/gtest.h>

#include <cmath>

#include "rmcl_controllers/pid.hpp"

using rmcl_controllers::Pid;
using rmcl_controllers::PidGains;

TEST(Pid, ProportionalOnly)
{
  Pid pid(PidGains{10.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(pid.compute(0.3, 0.0, 0.01), 3.0);
}

TEST(Pid, IntegralBuildsUpOverTime)
{
  Pid pid(PidGains{0.0, 2.0, 0.0});
  double out = 0.0;
  for (int i = 0; i < 100; ++i) {
    out = pid.compute(0.5, 0.0, 0.01);
  }
  EXPECT_NEAR(out, 2.0 * 0.5 * 1.0, 1e-12);
}

TEST(Pid, DerivativeOpposesFastChange)
{
  Pid pid(PidGains{0.0, 0.0, 4.0});
  EXPECT_DOUBLE_EQ(pid.compute(0.0, -1.0, 0.01), -4.0);
}

TEST(Pid, OutputIsLimitedAndIntegralDoesNotWindUp)
{
  PidGains g{100.0, 50.0, 0.0};
  g.max_output = 5.0;
  Pid pid(g);
  double out = 0.0;
  for (int i = 0; i < 1000; ++i) {
    out = pid.compute(1.0, 0.0, 0.01);
  }
  EXPECT_DOUBLE_EQ(out, 5.0);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, IntegralIsClamped)
{
  PidGains g{0.0, 1.0, 0.0};
  g.max_integral = 0.2;
  Pid pid(g);
  for (int i = 0; i < 1000; ++i) {
    pid.compute(1.0, 0.0, 0.01);
  }
  EXPECT_DOUBLE_EQ(pid.integral(), 0.2);
}

TEST(Pid, RejectsBadInputs)
{
  Pid pid(PidGains{10.0, 1.0, 1.0});
  EXPECT_DOUBLE_EQ(pid.compute(NAN, 0.0, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(1.0, INFINITY, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(1.0, 0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, ResetClearsIntegral)
{
  Pid pid(PidGains{0.0, 1.0, 0.0});
  pid.compute(1.0, 0.0, 1.0);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.compute(0.0, 0.0, 1.0), 0.0);
}

// Closed loop: PID drives a simulated motor (inertia + friction + constant load) to a target.
TEST(Pid, DrivesSimulatedJointToTargetAgainstLoad)
{
  PidGains g{60.0, 100.0, 8.0};
  g.max_output = 20.0;
  Pid pid(g);
  const double inertia = 0.5, damping = 0.1, load = -1.5, dt = 0.001, target = 1.0;
  double pos = 0.0, vel = 0.0;
  for (int i = 0; i < 6000; ++i) {
    const double torque = pid.compute(target - pos, -vel, dt);
    vel += (torque - damping * vel + load) / inertia * dt;
    pos += vel * dt;
  }
  EXPECT_NEAR(pos, target, 1e-3);
}
