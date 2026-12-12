// ros2_control SystemInterface for ODrive S1 / Pro (fw 0.6.x) over SocketCAN, velocity control.
#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "karr_hardware/socketcan.hpp"
#include "rclcpp/rclcpp.hpp"

namespace karr_hardware
{

class ODriveSystem : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using Clock = std::chrono::steady_clock;

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Axis
  {
    std::string joint;
    uint8_t node_id{0};
    double direction{1.0};  // -1 for wheels whose motor spins backwards for +joint (left/right mirror)
    // Friction feed-forward (Nm at the motor), sent with every velocity command in the commanded direction so the
    // PI loop doesn't have to wind up against a constant drag (rear disc brakes). 0 = off. Not applied below
    // friction_deadband (rad/s) so a zero / tiny command doesn't chatter between +ff and -ff.
    double friction_torque{0.0};
    double friction_deadband{0.05};
    double cmd_vel{0.0};    // rad/s at the wheel
    double pos{0.0}, vel{0.0}, effort{0.0};
    double axis_error{0.0}, axis_state{0.0};  // exported as extra state interfaces (see /dynamic_joint_states)
    Clock::time_point last_heartbeat{}, last_encoder{};
    bool seen_heartbeat{false}, seen_encoder{false}, encoder_valid{false};
  };

  void drain();
  void idle_all();
  rclcpp::Logger log() const { return rclcpp::get_logger("ODriveSystem"); }

  SocketCan can_;
  std::string ifname_{"can_karr"};
  std::vector<Axis> axes_;
  std::chrono::milliseconds feedback_timeout_{200};
  std::chrono::milliseconds activate_timeout_{2000};
  uint32_t input_mode_{1};
  bool active_{false};
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
};

}  // namespace karr_hardware
