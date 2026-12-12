#include "karr_hardware/odrive_system.hpp"

#include <cmath>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "karr_hardware/odrive_protocol.hpp"

namespace karr_hardware
{
namespace hi = hardware_interface;
constexpr double kTwoPi = 2.0 * M_PI;

namespace
{
std::string param(const std::unordered_map<std::string, std::string> & p, const std::string & key, const std::string & dflt)
{
  const auto it = p.find(key);
  return it == p.end() ? dflt : it->second;
}
}  // namespace

ODriveSystem::CallbackReturn ODriveSystem::on_init(const hi::HardwareComponentInterfaceParams & params)
{
  if (hi::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & info = params.hardware_info;
  ifname_ = param(info.hardware_parameters, "can_interface", ifname_);
  feedback_timeout_ = std::chrono::milliseconds(std::stoi(param(info.hardware_parameters, "feedback_timeout_ms", "200")));
  activate_timeout_ = std::chrono::milliseconds(std::stoi(param(info.hardware_parameters, "activate_timeout_ms", "2000")));
  input_mode_ = param(info.hardware_parameters, "input_mode", "passthrough") == "vel_ramp" ? odrive::kVelRamp
                                                                                           : odrive::kPassthrough;
  for (const auto & j : info.joints) {
    if (j.command_interfaces.size() != 1 || j.command_interfaces[0].name != hi::HW_IF_VELOCITY) {
      RCLCPP_FATAL(log(), "Joint '%s': exactly one 'velocity' command interface expected", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!j.parameters.count("node_id")) {
      RCLCPP_FATAL(log(), "Joint '%s': missing <param name=\"node_id\">", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    Axis a;
    a.joint = j.name;
    a.node_id = static_cast<uint8_t>(std::stoi(j.parameters.at("node_id")));
    a.direction = std::stod(param(j.parameters, "direction", "1")) < 0 ? -1.0 : 1.0;
    a.friction_torque = std::stod(param(j.parameters, "friction_torque", "0.0"));
    a.friction_deadband = std::stod(param(j.parameters, "friction_deadband", "0.05"));
    if (a.friction_torque < 0.0 || a.friction_torque > 3.0) {
      RCLCPP_FATAL(log(), "Joint '%s': friction_torque %.2f Nm out of [0, 3]", j.name.c_str(), a.friction_torque);
      return CallbackReturn::ERROR;
    }
    axes_.push_back(a);
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hi::StateInterface> ODriveSystem::export_state_interfaces()
{
  std::vector<hi::StateInterface> s;
  for (auto & a : axes_) {
    s.emplace_back(a.joint, hi::HW_IF_POSITION, &a.pos);
    s.emplace_back(a.joint, hi::HW_IF_VELOCITY, &a.vel);
    s.emplace_back(a.joint, hi::HW_IF_EFFORT, &a.effort);
    s.emplace_back(a.joint, "axis_error", &a.axis_error);
    s.emplace_back(a.joint, "axis_state", &a.axis_state);
  }
  return s;
}

std::vector<hi::CommandInterface> ODriveSystem::export_command_interfaces()
{
  std::vector<hi::CommandInterface> c;
  for (auto & a : axes_) {
    c.emplace_back(a.joint, hi::HW_IF_VELOCITY, &a.cmd_vel);
  }
  return c;
}

ODriveSystem::CallbackReturn ODriveSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!can_.open(ifname_)) {
    RCLCPP_FATAL(log(), "%s", can_.error().c_str());
    return CallbackReturn::ERROR;
  }
  // Wait briefly for heartbeats so a missing or mis-numbered ODrive fails here, before anything is enabled
  const auto deadline = Clock::now() + std::chrono::milliseconds(500);
  while (Clock::now() < deadline) {
    drain();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  bool ok = true;
  for (const auto & a : axes_) {
    if (!a.seen_heartbeat) {
      RCLCPP_ERROR(log(), "No heartbeat from ODrive node %u (%s) on %s", a.node_id, a.joint.c_str(), ifname_.c_str());
      ok = false;
    } else if (!a.seen_encoder) {
      RCLCPP_ERROR(log(), "ODrive node %u sends no encoder estimates: set axis0.config.can.encoder_msg_rate_ms = 10",
                   a.node_id);
      ok = false;
    }
  }
  return ok ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

ODriveSystem::CallbackReturn ODriveSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  can_.close();
  return CallbackReturn::SUCCESS;
}

ODriveSystem::CallbackReturn ODriveSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (auto & a : axes_) {
    a.cmd_vel = 0.0;
    can_.send(odrive::clear_errors(a.node_id));
    can_.send(odrive::set_controller_mode(a.node_id, odrive::kVelocityControl, input_mode_));
    can_.send(odrive::set_input_vel(a.node_id, 0.0f));
    can_.send(odrive::set_axis_state(a.node_id, odrive::kClosedLoop));
  }
  const auto deadline = Clock::now() + activate_timeout_;
  while (Clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    drain();
    bool all = true;
    for (auto & a : axes_) {
      can_.send(odrive::set_input_vel(a.node_id, 0.0f));  // keep the watchdog fed while we wait
      all = all && static_cast<uint32_t>(a.axis_state) == odrive::kClosedLoop;
    }
    if (all) {
      active_ = true;
      RCLCPP_INFO(log(), "All %zu ODrives in CLOSED_LOOP_CONTROL", axes_.size());
      return CallbackReturn::SUCCESS;
    }
  }
  for (const auto & a : axes_) {
    if (static_cast<uint32_t>(a.axis_state) != odrive::kClosedLoop) {
      RCLCPP_ERROR(log(), "ODrive node %u (%s) did not enter closed loop: state %.0f, axis_error 0x%08X", a.node_id,
                   a.joint.c_str(), a.axis_state, static_cast<uint32_t>(a.axis_error));
    }
  }
  idle_all();
  return CallbackReturn::ERROR;
}

ODriveSystem::CallbackReturn ODriveSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  idle_all();
  return CallbackReturn::SUCCESS;
}

ODriveSystem::CallbackReturn ODriveSystem::on_error(const rclcpp_lifecycle::State &)
{
  idle_all();
  return CallbackReturn::SUCCESS;
}

void ODriveSystem::idle_all()
{
  active_ = false;
  for (const auto & a : axes_) {
    can_.send(odrive::set_input_vel(a.node_id, 0.0f));
    can_.send(odrive::set_axis_state(a.node_id, odrive::kIdle));
  }
}

void ODriveSystem::drain()
{
  const auto now = Clock::now();
  while (auto f = can_.receive()) {
    if (f->can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) {
      continue;  // Robstride (extended ids) and error frames
    }
    const uint8_t node = odrive::node_of(f->can_id);
    const uint8_t cmd = odrive::cmd_of(f->can_id);
    for (auto & a : axes_) {
      if (a.node_id != node) continue;
      if (cmd == odrive::kHeartbeat) {
        if (auto hb = odrive::parse_heartbeat(*f)) {
          a.axis_error = static_cast<double>(hb->axis_error);
          a.axis_state = static_cast<double>(hb->axis_state);
          a.last_heartbeat = now;
          a.seen_heartbeat = true;
        }
      } else if (cmd == odrive::kGetEncoderEstimates) {
        if (auto e = odrive::parse_encoder(*f)) {
          a.last_encoder = now;
          a.seen_encoder = true;
          if (std::isfinite(e->pos) && std::isfinite(e->vel)) {
            a.pos = a.direction * e->pos * kTwoPi;
            a.vel = a.direction * e->vel * kTwoPi;
            a.encoder_valid = true;
          } else {
            // NaN until the encoder is calibrated / ready: keep the last value so joint_states and TF stay valid
            a.encoder_valid = false;
            RCLCPP_WARN_THROTTLE(log(), throttle_clock_, 10000,
                                 "ODrive node %u (%s) reports NaN encoder estimate: motor/encoder not calibrated?",
                                 a.node_id, a.joint.c_str());
          }
        }
      } else if (cmd == odrive::kGetTorques) {
        if (auto t = odrive::parse_torques(*f)) {
          a.effort = a.direction * t->estimate;
        }
      }
    }
  }
}

hi::return_type ODriveSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  drain();
  if (!active_) {
    return hi::return_type::OK;
  }
  const auto now = Clock::now();
  for (const auto & a : axes_) {
    if (now - a.last_heartbeat > feedback_timeout_ || now - a.last_encoder > feedback_timeout_) {
      RCLCPP_ERROR(log(), "Lost feedback from ODrive node %u (%s)", a.node_id, a.joint.c_str());
      return hi::return_type::ERROR;
    }
    if (!a.encoder_valid) {
      RCLCPP_ERROR(log(), "ODrive node %u (%s): encoder estimate is NaN while driving", a.node_id, a.joint.c_str());
      return hi::return_type::ERROR;
    }
    if (static_cast<uint32_t>(a.axis_error) != 0 || static_cast<uint32_t>(a.axis_state) != odrive::kClosedLoop) {
      RCLCPP_ERROR(log(), "ODrive node %u (%s) left closed loop: state %.0f, axis_error 0x%08X", a.node_id,
                   a.joint.c_str(), a.axis_state, static_cast<uint32_t>(a.axis_error));
      return hi::return_type::ERROR;
    }
  }
  return hi::return_type::OK;
}

hi::return_type ODriveSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) {
    return hi::return_type::OK;
  }
  for (const auto & a : axes_) {
    const double cmd = std::isfinite(a.cmd_vel) ? a.cmd_vel : 0.0;
    const double ff = std::abs(cmd) < a.friction_deadband ? 0.0 : std::copysign(a.friction_torque, cmd);
    if (!can_.send(odrive::set_input_vel(a.node_id, static_cast<float>(a.direction * cmd / kTwoPi),
                                         static_cast<float>(a.direction * ff)))) {
      RCLCPP_ERROR_THROTTLE(log(), throttle_clock_, 1000, "CAN send failed on %s (bus off / TX queue full?)",
                            ifname_.c_str());
    }
  }
  return hi::return_type::OK;
}

}  // namespace karr_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(karr_hardware::ODriveSystem, hardware_interface::SystemInterface)
