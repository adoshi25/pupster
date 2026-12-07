// See include/flight_pose_controller/flight_pose_controller.hpp for what this controller does and why.

#include "flight_pose_controller/flight_pose_controller.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace flight_pose_controller
{

namespace
{
// The same caps the Pupper's hardware interface clamps to (control_board_hardware_interface.cpp):
// refusing out-of-range values at configure time is clearer than having them clamped silently.
constexpr double kKpMax = 10.0;
constexpr double kKdMax = 1.0;
const char * kSlots[FlightPoseController::kPerJoint] = {"position", "velocity", "effort", "kp", "kd"};
}  // namespace

controller_interface::CallbackReturn FlightPoseController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", std::vector<std::string>{});
    auto_declare<std::vector<double>>("flight_pose", std::vector<double>{});
    auto_declare<double>("kp", 7.5);
    auto_declare<double>("kd", 0.25);
    auto_declare<double>("transition_s", 2.0);
    auto_declare<double>("release_kd", 0.1);
  } catch (const std::exception & e) {
    fprintf(stderr, "flight_pose_controller: declaring parameters failed: %s\n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FlightPoseController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  joints_ = node->get_parameter("joints").as_string_array();
  flight_pose_ = node->get_parameter("flight_pose").as_double_array();
  kp_ = node->get_parameter("kp").as_double();
  kd_ = node->get_parameter("kd").as_double();
  transition_s_ = node->get_parameter("transition_s").as_double();
  release_kd_ = node->get_parameter("release_kd").as_double();

  auto refuse = [&](const std::string & why) {
    RCLCPP_ERROR(node->get_logger(), "not configured: %s", why.c_str());
    return controller_interface::CallbackReturn::ERROR;
  };
  if (joints_.empty()) return refuse("'joints' is empty");
  if (flight_pose_.size() != joints_.size()) {
    return refuse("'flight_pose' has " + std::to_string(flight_pose_.size()) + " values for " +
                  std::to_string(joints_.size()) + " joints");
  }
  for (double q : flight_pose_) {
    if (!std::isfinite(q)) return refuse("'flight_pose' has a value that is not finite");
  }
  if (!(kp_ > 0.0 && kp_ <= kKpMax)) return refuse("'kp' must be in (0, 10]: 0 would leave the legs limp");
  if (!(kd_ >= 0.0 && kd_ <= kKdMax)) return refuse("'kd' must be in [0, 1]");
  if (!(release_kd_ >= 0.0 && release_kd_ <= kKdMax)) return refuse("'release_kd' must be in [0, 1]");
  if (!(transition_s_ >= 0.5 && transition_s_ <= 10.0)) {
    return refuse("'transition_s' must be 0.5 to 10 s: shorter snaps the legs");
  }
  RCLCPP_INFO(node->get_logger(), "configured: %zu joints, kp %.2f, kd %.2f, transition %.1f s",
              joints_.size(), kp_, kd_, transition_s_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration FlightPoseController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {
    for (const char * slot : kSlots) cfg.names.push_back(j + "/" + slot);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration FlightPoseController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) cfg.names.push_back(j + "/position");
  return cfg;
}

controller_interface::CallbackReturn FlightPoseController::on_activate(const rclcpp_lifecycle::State &)
{
  // The controller manager hands the interfaces over in the order asked for above; check, don't assume.
  if (command_interfaces_.size() != joints_.size() * kPerJoint || state_interfaces_.size() != joints_.size()) {
    RCLCPP_ERROR(get_node()->get_logger(), "not activated: got %zu command and %zu state interfaces",
                 command_interfaces_.size(), state_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (state_interfaces_[i].get_prefix_name() != joints_[i]) {
      RCLCPP_ERROR(get_node()->get_logger(), "not activated: state interface %zu is %s, expected %s", i,
                   state_interfaces_[i].get_prefix_name().c_str(), joints_[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  start_pose_.assign(joints_.size(), 0.0);
  for (size_t i = 0; i < joints_.size(); ++i) {
    const double q = state_interfaces_[i].get_value();
    if (!std::isfinite(q)) {
      RCLCPP_ERROR(get_node()->get_logger(), "not activated: %s reads %f", joints_[i].c_str(), q);
      return controller_interface::CallbackReturn::ERROR;
    }
    start_pose_[i] = q;
  }
  failed_cycles_ = 0;
  started_ = false;  // the clock starts on the first update, in the controller manager's own time
  RCLCPP_INFO(get_node()->get_logger(), "activated: moving to the flight pose over %.1f s", transition_s_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type FlightPoseController::update(const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (!started_) {
    start_time_ = time;
    started_ = true;
  }
  const double s = std::clamp((time - start_time_).seconds() / transition_s_, 0.0, 1.0);
  bool all_written = true;
  for (size_t i = 0; i < joints_.size(); ++i) {
    const size_t b = i * kPerJoint;
    all_written &= command_interfaces_[b + kPosition].set_value(start_pose_[i] + s * (flight_pose_[i] - start_pose_[i]));
    all_written &= command_interfaces_[b + kVelocity].set_value(0.0);
    all_written &= command_interfaces_[b + kEffort].set_value(0.0);
    all_written &= command_interfaces_[b + kKp].set_value(kp_);
    all_written &= command_interfaces_[b + kKd].set_value(kd_);
  }
  if (!all_written) {
    // Never return ERROR here: the controller manager would deactivate this controller, and that
    // releases the legs. Keep writing every cycle (the last good values stay on the hardware) and say so.
    ++failed_cycles_;
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "a command write failed (%zu cycles so far); still holding", failed_cycles_);
  }
  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn FlightPoseController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Let go the way the NeuralController does: no stiffness, a little damping. robot_api refuses to
  // switch away from this controller while the drone is armed, so this only happens on the ground.
  for (size_t i = 0; i < joints_.size() && (i + 1) * kPerJoint <= command_interfaces_.size(); ++i) {
    const size_t b = i * kPerJoint;
    bool ok = command_interfaces_[b + kVelocity].set_value(0.0);
    ok &= command_interfaces_[b + kEffort].set_value(0.0);
    ok &= command_interfaces_[b + kKp].set_value(0.0);
    ok &= command_interfaces_[b + kKd].set_value(release_kd_);
    if (!ok) RCLCPP_WARN(get_node()->get_logger(), "releasing %s: a command write failed", joints_[i].c_str());
  }
  RCLCPP_INFO(get_node()->get_logger(), "deactivated: legs released (kp 0, kd %.2f)", release_kd_);
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace flight_pose_controller

PLUGINLIB_EXPORT_CLASS(flight_pose_controller::FlightPoseController, controller_interface::ControllerInterface)
