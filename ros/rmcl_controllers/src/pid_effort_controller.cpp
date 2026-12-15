#include "rmcl_controllers/pid_effort_controller.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace rmcl_controllers
{

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

CallbackReturn PidEffortController::on_init()
{
  auto node = get_node();
  node->declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
  node->declare_parameter<std::vector<double>>("kp", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("ki", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("kd", std::vector<double>{});
  node->declare_parameter<std::vector<double>>("max_effort", std::vector<double>{});
  node->declare_parameter<double>("max_integral", 1.0);
  // Publish ~/controller_state every N control cycles (10 at 1 kHz = 100 Hz), to keep listeners light.
  node->declare_parameter<int>("state_publish_divider", 10);
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration PidEffortController::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/effort");
  }
  return config;
}

InterfaceConfiguration PidEffortController::state_interface_configuration() const
{
  // Order matters: position of every joint first, then velocity of every joint.
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/position");
  }
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/velocity");
  }
  return config;
}

CallbackReturn PidEffortController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  joint_names_ = node->get_parameter("joints").as_string_array();
  const auto kp = node->get_parameter("kp").as_double_array();
  const auto ki = node->get_parameter("ki").as_double_array();
  const auto kd = node->get_parameter("kd").as_double_array();
  const auto max_effort = node->get_parameter("max_effort").as_double_array();
  const double max_integral = node->get_parameter("max_integral").as_double();
  publish_divider_ = std::max<int>(1, static_cast<int>(node->get_parameter("state_publish_divider").as_int()));

  const std::size_t n = joint_names_.size();
  if (n == 0 || kp.size() != n || ki.size() != n || kd.size() != n || max_effort.size() != n) {
    RCLCPP_ERROR(node->get_logger(), "'joints', 'kp', 'ki', 'kd' and 'max_effort' must all have the same, non-zero length");
    return CallbackReturn::ERROR;
  }
  pids_.clear();
  for (std::size_t i = 0; i < n; ++i) {
    pids_.emplace_back(PidGains{kp[i], ki[i], kd[i], max_effort[i], max_integral});
  }

  subscription_ = node->create_subscription<TrajectoryMsg>(
    "~/joint_trajectory", rclcpp::SystemDefaultsQoS(),
    [this](const std::shared_ptr<TrajectoryMsg> msg) {
      if (msg->joint_names != joint_names_) {
        RCLCPP_WARN(get_node()->get_logger(), "Rejected trajectory: joint names must be exactly the controller's joints, in order");
        return;
      }
      for (const auto & point : msg->points) {
        if (point.positions.size() != joint_names_.size()) {
          RCLCPP_WARN(get_node()->get_logger(), "Rejected trajectory: a point has the wrong number of positions");
          return;
        }
      }
      incoming_.writeFromNonRT(msg);
    });

  state_publisher_ = node->create_publisher<StateMsg>("~/controller_state", rclcpp::SystemDefaultsQoS());
  realtime_state_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<StateMsg>>(state_publisher_);
  auto & msg = realtime_state_publisher_->msg_;
  msg.joint_names = joint_names_;
  for (auto * point : {&msg.reference, &msg.feedback, &msg.error}) {
    point->positions.resize(n);
    point->velocities.resize(n);
  }
  msg.output.effort.resize(n);

  RCLCPP_INFO(node->get_logger(), "Configured PID effort controller for %zu joints", n);
  return CallbackReturn::SUCCESS;
}

CallbackReturn PidEffortController::on_activate(const rclcpp_lifecycle::State &)
{
  // Start by holding the joints exactly where they are.
  hold_positions_.resize(joint_names_.size());
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    hold_positions_[i] = state_interfaces_[i].get_optional().value_or(0.0);
    pids_[i].reset();
  }
  sampler_.reset();
  active_msg_.reset();
  incoming_.writeFromNonRT(nullptr);
  return CallbackReturn::SUCCESS;
}

CallbackReturn PidEffortController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & command : command_interfaces_) {
    (void)command.set_value(0.0);  // no torque when we stop
  }
  return CallbackReturn::SUCCESS;
}

return_type PidEffortController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const std::size_t n = joint_names_.size();
  const double dt = period.seconds();

  // Did a new trajectory arrive? Start it from where the reference currently is.
  const auto latest = *incoming_.readFromRT();
  if (latest && latest != active_msg_) {
    active_msg_ = latest;
    std::vector<Waypoint> waypoints;
    waypoints.reserve(latest->points.size());
    for (const auto & p : latest->points) {
      waypoints.push_back(Waypoint{rclcpp::Duration(p.time_from_start).seconds(), p.positions, p.velocities});
    }
    std::vector<double> start = hold_positions_;
    if (sampler_) {
      start = sampler_->sample((time - trajectory_start_).seconds()).positions;
    }
    sampler_ = std::make_unique<TrajectorySampler>(start, std::move(waypoints));
    trajectory_start_ = time;
  }

  Sample reference{hold_positions_, std::vector<double>(n, 0.0)};
  if (sampler_) {
    reference = sampler_->sample((time - trajectory_start_).seconds());
  }

  cycles_since_publish_ = (cycles_since_publish_ + 1) % publish_divider_;
  const bool publish = cycles_since_publish_ == 0 && realtime_state_publisher_ && realtime_state_publisher_->trylock();
  for (std::size_t i = 0; i < n; ++i) {
    const double position = state_interfaces_[i].get_optional().value_or(std::nan(""));
    const double velocity = state_interfaces_[n + i].get_optional().value_or(std::nan(""));
    const double error = reference.positions[i] - position;
    const double error_rate = reference.velocities[i] - velocity;
    const double effort = pids_[i].compute(error, error_rate, dt);
    (void)command_interfaces_[i].set_value(effort);  // NaN state -> PID outputs 0 torque

    if (publish) {
      auto & msg = realtime_state_publisher_->msg_;
      msg.reference.positions[i] = reference.positions[i];
      msg.reference.velocities[i] = reference.velocities[i];
      msg.feedback.positions[i] = position;
      msg.feedback.velocities[i] = velocity;
      msg.error.positions[i] = error;
      msg.error.velocities[i] = error_rate;
      msg.output.effort[i] = effort;
    }
  }
  if (publish) {
    realtime_state_publisher_->msg_.header.stamp = time;
    realtime_state_publisher_->unlockAndPublish();
  }
  return return_type::OK;
}

}  // namespace rmcl_controllers

PLUGINLIB_EXPORT_CLASS(rmcl_controllers::PidEffortController, controller_interface::ControllerInterface)
