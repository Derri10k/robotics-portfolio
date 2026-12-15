// A ros2_control controller that follows a joint trajectory by commanding motor
// torques (effort) through one PID loop per joint.
//
// Topics (relative to the controller's name, e.g. /pid_controller/...):
//   ~/joint_trajectory  (in)  trajectory_msgs/JointTrajectory to follow
//   ~/controller_state  (out) reference, feedback, error and torque output
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "rmcl_controllers/pid.hpp"
#include "rmcl_controllers/trajectory_sampler.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace rmcl_controllers
{

class PidEffortController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using TrajectoryMsg = trajectory_msgs::msg::JointTrajectory;
  using StateMsg = control_msgs::msg::JointTrajectoryControllerState;

  std::vector<std::string> joint_names_;
  std::vector<Pid> pids_;

  // New trajectories arrive on a ROS thread; the realtime buffer hands them to update() safely.
  realtime_tools::RealtimeBuffer<std::shared_ptr<TrajectoryMsg>> incoming_;
  std::shared_ptr<TrajectoryMsg> active_msg_;
  std::unique_ptr<TrajectorySampler> sampler_;
  rclcpp::Time trajectory_start_;

  std::vector<double> hold_positions_;
  int publish_divider_{10};
  int cycles_since_publish_{0};
  rclcpp::Subscription<TrajectoryMsg>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::Publisher<StateMsg>> state_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<StateMsg>> realtime_state_publisher_;
};

}  // namespace rmcl_controllers
