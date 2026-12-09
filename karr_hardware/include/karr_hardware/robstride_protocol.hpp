// RobStride private CAN protocol (29-bit extended IDs, 1 Mbit/s). No ROS.
//   id bits 28..24 = communication type, 23..8 = data area 2 (usually host id), 7..0 = target motor id.
// Ranges below are for the RobStride 02 (RS02); other models differ (see robstride_ros2's README table).
#pragma once

#include <linux/can.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <optional>

namespace karr_hardware::robstride
{

enum Type : uint8_t
{
  kGetId = 0,
  kMitControl = 1,  // "operation control": pos, vel, kp, kd + torque feed-forward in the id
  kFeedback = 2,
  kEnable = 3,
  kStop = 4,        // data[0] = 1 also clears faults
  kSetZero = 6,     // data[0] = 1: current position becomes mechanical zero
  kSetId = 7,
  kReadParam = 17,
  kWriteParam = 18, // RAM only; kSaveParams writes to flash
  kFault = 21,
  kSaveParams = 22,
};

// Parameter indices (0x70xx table)
enum Param : uint16_t
{
  kRunMode = 0x7005,  // 0 = MIT/operation, 1 = PP position, 2 = speed, 3 = current, 5 = CSP position (fw dependent)
  kIqRef = 0x7006,
  kSpdRef = 0x700A,
  kLimitTorque = 0x700B,
  kLocRef = 0x7016,
  kLimitSpd = 0x7017,
  kLimitCur = 0x7018,
  kMechPos = 0x7019,
  kMechVel = 0x701B,
  kVBus = 0x701C,
  kCanTimeout = 0x7028,  // u32, 20 kHz ticks (20000 = 1 s); motor stops if no frame for this long. 0 = off
};

struct Limits
{
  float p_max, v_max, t_max, kp_max, kd_max;
};
constexpr Limits kRS02{12.566370614f, 44.0f, 17.0f, 500.0f, 5.0f};  // +-4pi rad, +-44 rad/s, +-17 Nm

inline uint16_t to_u16(float x, float lo, float hi)
{
  x = std::clamp(x, lo, hi);
  return static_cast<uint16_t>((x - lo) * 65535.0f / (hi - lo) + 0.5f);
}
inline float from_u16(uint16_t u, float lo, float hi) { return lo + (hi - lo) * static_cast<float>(u) / 65535.0f; }

inline can_frame make(uint8_t type, uint16_t area2, uint8_t motor, uint8_t dlc = 8)
{
  can_frame f{};
  f.can_id = CAN_EFF_FLAG | (static_cast<uint32_t>(type) << 24) | (static_cast<uint32_t>(area2) << 8) | motor;
  f.can_dlc = dlc;
  return f;
}

inline can_frame enable(uint8_t host, uint8_t motor) { return make(kEnable, host, motor); }

inline can_frame stop(uint8_t host, uint8_t motor, bool clear_fault)
{
  auto f = make(kStop, host, motor);
  f.data[0] = clear_fault ? 1 : 0;
  return f;
}

inline can_frame set_zero(uint8_t host, uint8_t motor)
{
  auto f = make(kSetZero, host, motor);
  f.data[0] = 1;
  return f;
}

inline can_frame save_params(uint8_t host, uint8_t motor)
{
  auto f = make(kSaveParams, host, motor);
  for (int i = 0; i < 8; ++i) f.data[i] = static_cast<uint8_t>(i + 1);
  return f;
}

inline can_frame write_param_u8(uint8_t host, uint8_t motor, uint16_t index, uint8_t value)
{
  auto f = make(kWriteParam, host, motor);
  f.data[0] = index & 0xFF;
  f.data[1] = index >> 8;
  f.data[4] = value;
  return f;
}

inline can_frame write_param_u32(uint8_t host, uint8_t motor, uint16_t index, uint32_t value)
{
  auto f = make(kWriteParam, host, motor);
  f.data[0] = index & 0xFF;
  f.data[1] = index >> 8;
  std::memcpy(f.data + 4, &value, 4);  // little-endian
  return f;
}

inline can_frame write_param_f32(uint8_t host, uint8_t motor, uint16_t index, float value)
{
  auto f = make(kWriteParam, host, motor);
  f.data[0] = index & 0xFF;
  f.data[1] = index >> 8;
  std::memcpy(f.data + 4, &value, 4);  // little-endian
  return f;
}

inline can_frame read_param(uint8_t host, uint8_t motor, uint16_t index)
{
  auto f = make(kReadParam, host, motor);
  f.data[0] = index & 0xFF;
  f.data[1] = index >> 8;
  return f;
}

// MIT frame: motor-side units (rad, rad/s, Nm). Big-endian u16 fields.
inline can_frame mit(uint8_t motor, float pos, float vel, float kp, float kd, float torque_ff, const Limits & l = kRS02)
{
  auto f = make(kMitControl, to_u16(torque_ff, -l.t_max, l.t_max), motor);
  const uint16_t p = to_u16(pos, -l.p_max, l.p_max);
  const uint16_t v = to_u16(vel, -l.v_max, l.v_max);
  const uint16_t k = to_u16(kp, 0.0f, l.kp_max);
  const uint16_t d = to_u16(kd, 0.0f, l.kd_max);
  const uint16_t w[4] = {p, v, k, d};
  for (int i = 0; i < 4; ++i) {
    f.data[2 * i] = w[i] >> 8;
    f.data[2 * i + 1] = w[i] & 0xFF;
  }
  return f;
}

struct Feedback
{
  uint8_t motor;
  uint8_t host;
  uint8_t fault;  // bits: 0 undervoltage, 1 overcurrent, 2 overtemp, 3 magnetic encoder, 4 hall, 5 uncalibrated
  uint8_t mode;   // 0 reset, 1 calibration, 2 run
  float pos, vel, torque, temp_c;
};

inline uint8_t type_of(const can_frame & f) { return static_cast<uint8_t>((f.can_id & CAN_EFF_MASK) >> 24); }

inline std::optional<Feedback> parse_feedback(const can_frame & f, const Limits & l = kRS02)
{
  if (!(f.can_id & CAN_EFF_FLAG) || type_of(f) != kFeedback || f.can_dlc < 8) return std::nullopt;
  const uint32_t id = f.can_id & CAN_EFF_MASK;
  auto u16 = [&](int i) { return static_cast<uint16_t>((f.data[i] << 8) | f.data[i + 1]); };
  Feedback fb{};
  fb.host = id & 0xFF;
  fb.motor = (id >> 8) & 0xFF;
  fb.fault = (id >> 16) & 0x3F;
  fb.mode = (id >> 22) & 0x03;
  fb.pos = from_u16(u16(0), -l.p_max, l.p_max);
  fb.vel = from_u16(u16(2), -l.v_max, l.v_max);
  fb.torque = from_u16(u16(4), -l.t_max, l.t_max);
  fb.temp_c = static_cast<float>(u16(6)) / 10.0f;
  return fb;
}

}  // namespace karr_hardware::robstride
