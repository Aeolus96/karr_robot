#include "karr_hardware/robstride_system.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "karr_hardware/robstride_protocol.hpp"

namespace karr_hardware
{
namespace hi = hardware_interface;
namespace rs = robstride;

namespace
{
std::string param(const std::unordered_map<std::string, std::string> & p, const std::string & key, const std::string & dflt)
{
  const auto it = p.find(key);
  return it == p.end() ? dflt : it->second;
}
}  // namespace

RobstrideSystem::CallbackReturn RobstrideSystem::on_init(const hi::HardwareComponentInterfaceParams & params)
{
  if (hi::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & info = params.hardware_info;
  ifname_ = param(info.hardware_parameters, "can_interface", ifname_);
  host_id_ = static_cast<uint8_t>(std::stoi(param(info.hardware_parameters, "host_id", "253")));
  feedback_timeout_ = std::chrono::milliseconds(std::stoi(param(info.hardware_parameters, "feedback_timeout_ms", "200")));
  can_timeout_ms_ = static_cast<uint32_t>(std::stoul(param(info.hardware_parameters, "can_timeout_ms", "200")));

  for (const auto & j : info.joints) {
    if (j.command_interfaces.size() != 1 || j.command_interfaces[0].name != hi::HW_IF_POSITION) {
      RCLCPP_FATAL(log(), "Joint '%s': exactly one 'position' command interface expected", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!j.parameters.count("can_id")) {
      RCLCPP_FATAL(log(), "Joint '%s': missing <param name=\"can_id\">", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    Motor m;
    m.joint = j.name;
    m.can_id = static_cast<uint8_t>(std::stoi(j.parameters.at("can_id")));
    m.direction = std::stod(param(j.parameters, "direction", "1")) < 0 ? -1.0 : 1.0;
    m.gear_ratio = std::stod(param(j.parameters, "gear_ratio", "1.0"));
    m.offset = std::stod(param(j.parameters, "offset", "0.0"));
    m.single_turn = param(j.parameters, "single_turn", "true") == "true";
    m.kp = std::stod(param(j.parameters, "kp", "30.0"));
    m.kd = std::stod(param(j.parameters, "kd", "1.0"));
    m.max_velocity = std::stod(param(j.parameters, "max_velocity", "1.5"));
    const auto & ci = j.command_interfaces[0];
    m.pos_min = ci.min.empty() ? -1.0 : std::stod(ci.min);
    m.pos_max = ci.max.empty() ? 1.0 : std::stod(ci.max);
    if (m.gear_ratio <= 0.0 || m.pos_min >= m.pos_max) {
      RCLCPP_FATAL(log(), "Joint '%s': gear_ratio must be > 0 and min < max", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    motors_.push_back(m);
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hi::StateInterface> RobstrideSystem::export_state_interfaces()
{
  std::vector<hi::StateInterface> s;
  for (auto & m : motors_) {
    s.emplace_back(m.joint, hi::HW_IF_POSITION, &m.pos);
    s.emplace_back(m.joint, hi::HW_IF_VELOCITY, &m.vel);
    s.emplace_back(m.joint, hi::HW_IF_EFFORT, &m.effort);
    s.emplace_back(m.joint, "fault", &m.fault);
    s.emplace_back(m.joint, "mode", &m.mode);
    s.emplace_back(m.joint, "temperature", &m.temperature);
  }
  return s;
}

std::vector<hi::CommandInterface> RobstrideSystem::export_command_interfaces()
{
  std::vector<hi::CommandInterface> c;
  for (auto & m : motors_) {
    c.emplace_back(m.joint, hi::HW_IF_POSITION, &m.cmd_pos);
  }
  return c;
}

void RobstrideSystem::drain()
{
  const auto now = Clock::now();
  while (auto f = can_.receive()) {
    if (!(f->can_id & CAN_EFF_FLAG) || (f->can_id & CAN_ERR_FLAG)) {
      continue;  // ODrive (standard ids) and error frames
    }
    const uint8_t type = rs::type_of(*f);
    if (type == rs::kFeedback) {
      const auto fb = rs::parse_feedback(*f);
      if (!fb) continue;
      for (auto & m : motors_) {
        if (m.can_id != fb->motor) continue;
        if (m.single_turn && !active_) {
          m.turn_offset = 2.0 * M_PI * std::floor((fb->pos + M_PI) / (2.0 * M_PI));
        }
        m.pos = to_joint(m, fb->pos);
        m.vel = m.direction * fb->vel / m.gear_ratio;
        m.effort = m.direction * fb->torque * m.gear_ratio;
        m.fault = fb->fault;
        m.mode = fb->mode;
        m.temperature = fb->temp_c;
        m.last_feedback = now;
        m.seen = true;
      }
    } else if (type == rs::kFault) {
      const uint8_t motor = (f->can_id >> 8) & 0xFF;
      uint32_t fault = 0;
      std::memcpy(&fault, f->data, 4);
      RCLCPP_ERROR_THROTTLE(log(), throttle_clock_, 1000, "RobStride %u fault frame: 0x%08X", motor, fault);
    }
  }
}

bool RobstrideSystem::wait_for(const std::function<bool(const Motor &)> & pred, std::chrono::milliseconds timeout)
{
  const auto deadline = Clock::now() + timeout;
  while (Clock::now() < deadline) {
    drain();
    if (std::all_of(motors_.begin(), motors_.end(), pred)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

RobstrideSystem::CallbackReturn RobstrideSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!can_.open(ifname_)) {
    RCLCPP_FATAL(log(), "%s", can_.error().c_str());
    return CallbackReturn::ERROR;
  }
  // A stop (disable) frame is harmless and every RobStride answers it with a feedback frame: use it as a ping.
  for (auto & m : motors_) {
    m.seen = false;
    can_.send(rs::stop(host_id_, m.can_id, false));
  }
  if (!wait_for([](const Motor & m) { return m.seen; }, std::chrono::milliseconds(500))) {
    for (const auto & m : motors_) {
      if (!m.seen) RCLCPP_ERROR(log(), "No reply from RobStride id %u (%s) on %s", m.can_id, m.joint.c_str(), ifname_.c_str());
    }
    return CallbackReturn::ERROR;
  }
  for (const auto & m : motors_) {
    RCLCPP_INFO(log(), "RobStride %u (%s) at %.3f rad, fault 0x%02X", m.can_id, m.joint.c_str(), m.pos,
                static_cast<unsigned>(m.fault));
  }
  return CallbackReturn::SUCCESS;
}

RobstrideSystem::CallbackReturn RobstrideSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  can_.close();
  return CallbackReturn::SUCCESS;
}

RobstrideSystem::CallbackReturn RobstrideSystem::on_activate(const rclcpp_lifecycle::State &)
{
  for (auto & m : motors_) {
    m.seen = false;
    can_.send(rs::stop(host_id_, m.can_id, true));  // clear latched faults
  }
  if (!wait_for([](const Motor & m) { return m.seen; }, std::chrono::milliseconds(500))) {
    RCLCPP_ERROR(log(), "RobStride motors did not answer before enable");
    return CallbackReturn::ERROR;
  }
  for (auto & m : motors_) {
    if (m.pos < m.pos_min - 0.05 || m.pos > m.pos_max + 0.05) {
      RCLCPP_ERROR(log(), "RobStride %u (%s) is at %.3f rad, outside [%.3f, %.3f]. Zero not set, or wrong offset/direction?",
                   m.can_id, m.joint.c_str(), m.pos, m.pos_min, m.pos_max);
      return CallbackReturn::ERROR;
    }
    if (m.fault != 0.0) {
      RCLCPP_ERROR(log(), "RobStride %u (%s) still reports fault 0x%02X", m.can_id, m.joint.c_str(),
                   static_cast<unsigned>(m.fault));
      return CallbackReturn::ERROR;
    }
  }
  for (auto & m : motors_) {
    m.target = m.pos;   // start from where the wheel is: no jump on enable
    m.cmd_pos = m.pos;
    m.seen = false;
    can_.send(rs::write_param_u8(host_id_, m.can_id, rs::kRunMode, 0));  // MIT / operation mode
    // Motor-side watchdog: the actuator stops by itself if this host goes quiet (crash, cable, bus off)
    can_.send(rs::write_param_u32(host_id_, m.can_id, rs::kCanTimeout, can_timeout_ms_ * 20));
    can_.send(rs::enable(host_id_, m.can_id));
  }
  if (!wait_for([](const Motor & m) { return m.seen && m.mode == 2.0; }, std::chrono::milliseconds(500))) {
    RCLCPP_ERROR(log(), "RobStride motors did not report run mode after enable");
    stop_all();
    return CallbackReturn::ERROR;
  }
  active_ = true;
  first_cycle_ = true;
  RCLCPP_INFO(log(), "%zu RobStride motors enabled (MIT mode)", motors_.size());
  return CallbackReturn::SUCCESS;
}

void RobstrideSystem::stop_all()
{
  active_ = false;
  for (const auto & m : motors_) {
    can_.send(rs::stop(host_id_, m.can_id, false));
  }
}

RobstrideSystem::CallbackReturn RobstrideSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_all();
  return CallbackReturn::SUCCESS;
}

RobstrideSystem::CallbackReturn RobstrideSystem::on_error(const rclcpp_lifecycle::State &)
{
  stop_all();
  return CallbackReturn::SUCCESS;
}

hi::return_type RobstrideSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  drain();
  const auto now = Clock::now();
  if (!active_) {
    // Disabled: ping at ~20 Hz so joint_states / TF still show where the wheels point
    if (can_.is_open() && now - last_poll_ > std::chrono::milliseconds(50)) {
      for (const auto & m : motors_) can_.send(rs::stop(host_id_, m.can_id, false));
      last_poll_ = now;
    }
    return hi::return_type::OK;
  }
  if (first_cycle_) {
    first_cycle_ = false;
    for (auto & m : motors_) m.last_feedback = now;  // replies to the first write() arrive from the next cycle on
  }
  for (const auto & m : motors_) {
    if (now - m.last_feedback > feedback_timeout_) {
      RCLCPP_ERROR(log(), "Lost feedback from RobStride %u (%s)", m.can_id, m.joint.c_str());
      return hi::return_type::ERROR;
    }
    if (m.fault != 0.0 || m.mode != 2.0) {
      RCLCPP_ERROR(log(), "RobStride %u (%s): fault 0x%02X, mode %.0f", m.can_id, m.joint.c_str(),
                   static_cast<unsigned>(m.fault), m.mode);
      return hi::return_type::ERROR;
    }
  }
  return hi::return_type::OK;
}

hi::return_type RobstrideSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!active_) {
    return hi::return_type::OK;
  }
  const double dt = std::clamp(period.seconds(), 1e-4, 0.1);
  for (auto & m : motors_) {
    const double goal = std::isfinite(m.cmd_pos) ? std::clamp(m.cmd_pos, m.pos_min, m.pos_max) : m.target;
    const double step = std::clamp(goal - m.target, -m.max_velocity * dt, m.max_velocity * dt);
    m.target += step;
    const double vel_ff = step / dt;
    const auto f = rs::mit(m.can_id, static_cast<float>(to_motor(m, m.target)),
                           static_cast<float>(m.direction * m.gear_ratio * vel_ff), static_cast<float>(m.kp),
                           static_cast<float>(m.kd), 0.0f);
    if (!can_.send(f)) {
      RCLCPP_ERROR_THROTTLE(log(), throttle_clock_, 1000, "CAN send failed on %s", ifname_.c_str());
    }
  }
  return hi::return_type::OK;
}

}  // namespace karr_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(karr_hardware::RobstrideSystem, hardware_interface::SystemInterface)
