// ros2_control SystemInterface for RobStride 02 actuators over SocketCAN (private protocol, MIT mode).
// Position command per joint; the target is slewed at max_velocity and sent with kp/kd every cycle.
#pragma once

#include <chrono>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "karr_hardware/socketcan.hpp"
#include "rclcpp/rclcpp.hpp"

namespace karr_hardware
{

class RobstrideSystem : public hardware_interface::SystemInterface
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
  struct Motor
  {
    std::string joint;
    uint8_t can_id{0};
    double direction{1.0};
    double gear_ratio{1.0};   // actuator output rad per joint rad (external gearing after the RS02)
    double offset{0.0};       // joint angle (rad) when the actuator reads 0 (its mechanical zero)
    // The RS02 output encoder is absolute over ONE turn only: after power-up it reports [0, 2pi) and forgets
    // whole turns (tested 2026-12-09). While disabled we re-pick the whole-turn offset so the reading lands in
    // [-pi, pi); steering travel (hard stops ~±165 deg) never leaves that window. Frozen while enabled.
    bool single_turn{true};
    double turn_offset{0.0};  // actuator rad, multiple of 2pi, subtracted from raw feedback
    double kp{30.0}, kd{1.0}; // MIT gains, actuator side (Nm/rad, Nm s/rad)
    double max_velocity{1.5}; // joint rad/s: how fast the target may move
    double pos_min{-1.0}, pos_max{1.0};
    double cmd_pos{0.0};
    double target{0.0};       // slewed joint target actually sent
    double pos{0.0}, vel{0.0}, effort{0.0};
    double fault{0.0}, mode{0.0}, temperature{0.0};
    Clock::time_point last_feedback{};
    bool seen{false};
  };

  double to_joint(const Motor & m, double motor) const
  {
    return m.offset + m.direction * (motor - m.turn_offset) / m.gear_ratio;
  }
  double to_motor(const Motor & m, double joint) const
  {
    return m.turn_offset + m.direction * m.gear_ratio * (joint - m.offset);
  }
  void drain();
  bool wait_for(const std::function<bool(const Motor &)> & pred, std::chrono::milliseconds timeout);
  void stop_all();
  rclcpp::Logger log() const { return rclcpp::get_logger("RobstrideSystem"); }

  SocketCan can_;
  std::string ifname_{"can_karr"};
  uint8_t host_id_{0xFD};
  std::vector<Motor> motors_;
  std::chrono::milliseconds feedback_timeout_{200};
  uint32_t can_timeout_ms_{200};
  bool active_{false};
  Clock::time_point last_poll_{};
  // RobStrides only answer when commanded, and the controller manager activates every hardware component before the
  // first write(). If another component is slow to activate (ODrive: ~0.5 s), the feedback looks stale on the first
  // read(), so the feedback timeout starts at the first control cycle, not at on_activate().
  bool first_cycle_{true};
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
};

}  // namespace karr_hardware
