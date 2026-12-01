// Speed and turn limits between cmd_vel and the steering kinematics. No ROS in here (test/test_limits.cpp).
//
// The limiter has two kinds of motion and never mixes them:
//
// DRIVING (|linear.x| requested >= swing_speed_threshold)
//   The turn is handled as a curvature k = wz / vx (1 / turning radius), so speeding up or slowing down never changes
//   the path's shape or the steering angles. Every cycle:
//     1. Speed:        vx clamped to [-max_reverse_speed, max_speed], then moved toward it at most max_accel (speeding
//                      up) or max_decel (slowing down, and on cmd_vel timeout) per second. Reversing stops first.
//     2. Curvature:    |k| <= 1 / min_turn_radius            tightest turn while driving (default 1.0 m)
//                      |k| <= max_lateral_accel / vx^2       <- the "no 50 deg steering at 6 mph" rule: sideways
//                                                               acceleration in a turn is v^2 * k
//                      |k| <= max_angular_speed / |vx|
//     3. Curvature change: k moves toward its target at most max_curvature_rate per second, so the steering swings in
//                      gradually. It drops to a new, lower limit at once if speed went up.
//   Output: vx and wz = vx * k.
//
// SWING TURN (|linear.x| requested < swing_speed_threshold and angular.z != 0)
//   Turning on the spot: in front mode about the middle of the rear axle (front wheels at ~72 deg), in four_wheel mode
//   about the robot centre. Only from standstill: if the robot is driving, it first slows to a stop on its current
//   path. wz then ramps at max_angular_accel up to max_angular_speed. Asking to drive again stops the swing first.
//   allow_swing_turn: false disables it.
//
// Steering alignment (applied by the drive node): while a steering motor lags far behind its target, the wheels slow
// down (alignment_scale) and the limiter doesn't speed up.
#pragma once

#include <utility>
#include <vector>

namespace karr_control
{

constexpr double STOPPED = 1e-3;  // m/s or rad/s

struct Limits
{
  double max_speed = 2.68;          // m/s forward (6 mph)
  double max_reverse_speed = 1.0;   // m/s
  double max_accel = 0.5;           // m/s^2 when speeding up
  double max_decel = 1.0;           // m/s^2 when slowing down / stopping on timeout
  double max_angular_speed = 1.0;   // rad/s
  double max_angular_accel = 1.0;   // rad/s^2, swing turns
  double max_lateral_accel = 1.0;   // m/s^2 (v^2 * k). Tip-over is ~5 m/s^2 for this robot; keep a big margin.
  double min_turn_radius = 1.0;     // m, tightest turn while driving
  double max_curvature_rate = 1.0;  // 1/m per s: from straight to the tightest (1 m) turn takes 1 s
  double swing_speed_threshold = 0.05;  // m/s: a linear.x request below this (with angular.z) means "swing turn"
  bool allow_swing_turn = true;
};

class CommandLimiter
{
public:
  explicit CommandLimiter(const Limits & limits = Limits()) : limits_(limits) {}

  // Advance one cycle of length dt (s) toward the requested command. Returns the limited (vx, wz).
  // speed_up in [0, 1] scales how fast the limiter may increase speed or swing rate (0 = hold; slowing down and
  // steering changes are never held). The drive node lowers it while the steering hasn't caught up.
  std::pair<double, double> step(double vx_cmd, double wz_cmd, double dt, double speed_up = 1.0);

  // Largest |k| allowed while driving at speed vx
  double max_curvature(double vx) const;
  void reset() {vx_ = k_ = spin_ = 0.0;}

  double vx() const {return vx_;}
  double k() const {return k_;}
  double wz() const {return vx_ * k_ + spin_;}
  const Limits & limits() const {return limits_;}

private:
  Limits limits_;
  double vx_ = 0.0;    // m/s
  double k_ = 0.0;     // 1/m, curvature while driving
  double spin_ = 0.0;  // rad/s, swing turn rate
};

// Wheel speed factor from steering errors (rad, target - measured): 1 below full_speed_below, 0 above stop_above,
// linear in between. Driving with misaligned wheels scrubs tyres and pushes the robot off its path.
double alignment_scale(const std::vector<double> & errors, double full_speed_below = 0.1, double stop_above = 0.5);

}  // namespace karr_control
