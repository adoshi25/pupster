// flight_pose_controller: holds Pupper's twelve leg joints in one fixed pose while the drone is armed.
//
// Option B of flight_stack/docs/flight_pose_options.md. Status: PROPOSAL for TA review; bench-tested
// only against mock hardware (test/mock_bench), never on the robot.
//
// What it does, and nothing else:
//   on_activate   records where each joint is now (refuses to activate if any reading is not finite)
//   update        moves every joint in a straight line from there to `flight_pose` over `transition_s`,
//                 then holds it, writing position, kp and kd every cycle (velocity and effort 0).
//                 No kp = 0 gap: the first cycle already writes a real position and the holding gains.
//   on_deactivate leaves the legs damped (kp 0, kd `release_kd`), the same as the course's
//                 NeuralController does when it lets go.
//
// What it deliberately does NOT have: no topic subscriptions (nothing can go quiet), no tilt
// e-stop and no /emergency_stop handling (a hanging body swings; relaxing the legs mid-air is
// worse than holding them). Stopping it is robot_api's job: it refuses to switch away from this
// controller while the drone is armed (FLIGHT_INTERLOCK).

#pragma once

#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"

namespace flight_pose_controller
{

class FlightPoseController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Command interfaces per joint, in this order (index = joint * kPerJoint + slot).
  static constexpr size_t kPosition = 0, kVelocity = 1, kEffort = 2, kKp = 3, kKd = 4, kPerJoint = 5;

private:
  std::vector<std::string> joints_;
  std::vector<double> flight_pose_;
  std::vector<double> start_pose_;
  double kp_ = 7.5;
  double kd_ = 0.25;
  double transition_s_ = 2.0;
  double release_kd_ = 0.1;
  bool started_ = false;
  size_t failed_cycles_ = 0;
  rclcpp::Time start_time_;
};

}  // namespace flight_pose_controller
