// Ackermann steering kinematics for K.A.R.R.: four independently steered and driven wheels, tied together in software.
//
// No ROS in here, so it is easy to test (test/test_kinematics.cpp).
//
// Input is a forward speed vx and a turn rate wz (cmd_vel linear.x, angular.z). The robot turns about a point on a
// line across the robot (the ICR), at distance vx / wz to the side. Each wheel's ground velocity is
//     u = (vx - wz * y,  wz * (x - rx))
// for a wheel at (x, y); rx is where that line crosses the robot. The steering angle is the direction of u and the
// wheel speed is its length, so every wheel points at the same ICR (Ackermann). The two modes only differ in rx:
//
//   front       Front Ackermann, rear wheels locked straight. rx = rear axle, so the rear wheels' u has no sideways
//               part and their angle is always 0. base_link (the robot centre) sees a small sideways velocity in
//               turns (wz * distance from base_link to the rear axle).
//   four_wheel  Double Ackermann. rx = 0 (robot centre): the rear wheels steer opposite to the front, which roughly
//               halves the turning radius.
//
// There is no sideways (crab) mode: cmd_vel linear.y is ignored.
#pragma once

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace karr_control
{

enum class Mode { Front, FourWheel };

// "front" | "four_wheel"; nullopt for anything else
std::optional<Mode> parse_mode(const std::string & s);

struct Module
{
  std::string name;  // "fl", "fr", "bl", "br"
  double x;          // steering pivot in base_link (m)
  double y;
};

struct WheelCommand
{
  double angle;  // steering angle (rad)
  double speed;  // wheel speed (rad/s)
};

struct BodyTwist
{
  double vx, vy, wz;
};

// Commands for every module (same order as `modules`) for a forward speed vx (m/s) and turn rate wz (rad/s).
//
// In front mode rear modules (x below the robot centre) always get angle 0.
// When a wheel would not move, it keeps its previous angle (prev_angles, same order; empty = 0), so wheels don't snap
// back to straight when stopping.
// If an angle is outside +-steer_limit (90 deg), the wheel turns the other way and spins backwards instead, so
// commands stay well inside the +-165 deg hard stop.
// If max_wheel_speed > 0, all wheels are scaled down together so the path shape is kept.
std::vector<WheelCommand> module_commands(
  double vx, double wz, const std::vector<Module> & modules, Mode mode, double wheel_radius,
  double steer_limit = M_PI / 2, double max_wheel_speed = 0.0, const std::vector<double> & prev_angles = {},
  double eps = 1e-4);

// Least-squares body twist (vx, vy, wz) at base_link from measured steering angles and wheel speeds (rad/s), both in
// module order. vy is measured, not commanded: it is non-zero in front-mode turns or when wheels slip.
BodyTwist body_twist(
  const std::vector<Module> & modules, const std::vector<double> & angles,
  const std::vector<double> & wheel_speeds, double wheel_radius);

}  // namespace karr_control
