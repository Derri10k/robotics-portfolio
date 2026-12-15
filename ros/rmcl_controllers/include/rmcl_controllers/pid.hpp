// PID controller for one joint. Same maths as src/motion_control/pid.py, in C++.
//
//   torque = kp * error + ki * integral(error) + kd * (rate of change of error)
//
// Pure C++ with no ROS, so it is easy to unit test and fast enough for a 1 kHz loop.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace rmcl_controllers
{

struct PidGains
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double max_output{std::numeric_limits<double>::infinity()};
  double max_integral{std::numeric_limits<double>::infinity()};
};

class Pid
{
public:
  Pid() = default;
  explicit Pid(const PidGains & gains) : gains_(gains) {}

  void set_gains(const PidGains & gains) { gains_ = gains; }
  const PidGains & gains() const { return gains_; }
  void reset() { integral_ = 0.0; }
  double integral() const { return integral_; }

  // error: desired - actual position. error_rate: desired - actual velocity. dt: seconds.
  double compute(double error, double error_rate, double dt)
  {
    if (!(dt > 0.0) || !std::isfinite(error) || !std::isfinite(error_rate)) {
      return 0.0;  // never output garbage
    }
    const double new_integral =
      std::clamp(integral_ + error * dt, -gains_.max_integral, gains_.max_integral);
    const double raw = gains_.kp * error + gains_.ki * new_integral + gains_.kd * error_rate;
    const double limited = std::clamp(raw, -gains_.max_output, gains_.max_output);
    // Anti-windup: stop integrating while the motor is maxed out.
    if (limited == raw) {
      integral_ = new_integral;
    }
    return limited;
  }

private:
  PidGains gains_{};
  double integral_{0.0};
};

}  // namespace rmcl_controllers
