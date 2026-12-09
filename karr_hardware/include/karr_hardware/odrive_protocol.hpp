// ODrive CANSimple (firmware 0.6.x), 11-bit IDs: id = node_id << 5 | cmd. Little-endian payloads. No ROS.
// Reference: https://docs.odriverobotics.com/v/latest/manual/can-protocol.html
#pragma once

#include <linux/can.h>

#include <cstdint>
#include <cstring>
#include <optional>

namespace karr_hardware::odrive
{

enum Cmd : uint8_t
{
  kHeartbeat = 0x01,
  kSetAxisState = 0x07,
  kGetEncoderEstimates = 0x09,
  kSetControllerMode = 0x0B,
  kSetInputVel = 0x0D,
  kClearErrors = 0x18,
  kGetTorques = 0x1C,
};

enum AxisState : uint32_t { kIdle = 1, kClosedLoop = 8 };
enum ControlMode : uint32_t { kVelocityControl = 2 };
enum InputMode : uint32_t { kPassthrough = 1, kVelRamp = 2 };

inline uint32_t make_id(uint8_t node, uint8_t cmd) { return (static_cast<uint32_t>(node) << 5) | cmd; }
inline uint8_t node_of(uint32_t id) { return static_cast<uint8_t>((id >> 5) & 0x3F); }
inline uint8_t cmd_of(uint32_t id) { return static_cast<uint8_t>(id & 0x1F); }

namespace detail
{
template<typename T>
void put(can_frame & f, int offset, T v) { std::memcpy(f.data + offset, &v, sizeof(T)); }  // arm64/x86: little-endian
template<typename T>
T get(const can_frame & f, int offset) { T v; std::memcpy(&v, f.data + offset, sizeof(T)); return v; }
inline can_frame frame(uint8_t node, uint8_t cmd, uint8_t dlc)
{
  can_frame f{};
  f.can_id = make_id(node, cmd);
  f.can_dlc = dlc;
  return f;
}
}  // namespace detail

inline can_frame set_axis_state(uint8_t node, uint32_t state)
{
  auto f = detail::frame(node, kSetAxisState, 4);
  detail::put(f, 0, state);
  return f;
}

inline can_frame set_controller_mode(uint8_t node, uint32_t control_mode, uint32_t input_mode)
{
  auto f = detail::frame(node, kSetControllerMode, 8);
  detail::put(f, 0, control_mode);
  detail::put(f, 4, input_mode);
  return f;
}

// vel in turns/s, torque feed-forward in Nm. Every one of these also feeds the ODrive watchdog.
inline can_frame set_input_vel(uint8_t node, float vel, float torque_ff = 0.0f)
{
  auto f = detail::frame(node, kSetInputVel, 8);
  detail::put(f, 0, vel);
  detail::put(f, 4, torque_ff);
  return f;
}

inline can_frame clear_errors(uint8_t node)
{
  auto f = detail::frame(node, kClearErrors, 1);
  f.data[0] = 0;  // 0 = don't blink the LED
  return f;
}

struct Heartbeat
{
  uint32_t axis_error;
  uint8_t axis_state;
  uint8_t procedure_result;
};
struct Encoder
{
  float pos;  // turns
  float vel;  // turns/s
};
struct Torques
{
  float target;    // Nm
  float estimate;  // Nm
};

inline bool is_from(const can_frame & f, uint8_t node, uint8_t cmd)
{
  return !(f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) && f.can_id == make_id(node, cmd);
}

inline std::optional<Heartbeat> parse_heartbeat(const can_frame & f)
{
  if (f.can_dlc < 6) return std::nullopt;
  return Heartbeat{detail::get<uint32_t>(f, 0), f.data[4], f.data[5]};
}
inline std::optional<Encoder> parse_encoder(const can_frame & f)
{
  if (f.can_dlc < 8) return std::nullopt;
  return Encoder{detail::get<float>(f, 0), detail::get<float>(f, 4)};
}
inline std::optional<Torques> parse_torques(const can_frame & f)
{
  if (f.can_dlc < 8) return std::nullopt;
  return Torques{detail::get<float>(f, 0), detail::get<float>(f, 4)};
}

}  // namespace karr_hardware::odrive
