#include "karr_control/kinematics.hpp"

#include <algorithm>
#include <stdexcept>

namespace karr_control
{

std::optional<Mode> parse_mode(const std::string & s)
{
  if (s == "front") {return Mode::Front;}
  if (s == "four_wheel") {return Mode::FourWheel;}
  return std::nullopt;
}

std::vector<WheelCommand> module_commands(
  double vx, double wz, const std::vector<Module> & modules, Mode mode, double wheel_radius,
  double steer_limit, double max_wheel_speed, const std::vector<double> & prev_angles, double eps)
{
  double rx = 0.0;
  if (mode == Mode::Front) {
    double sum = 0.0;
    int n = 0;
    for (const auto & m : modules) {
      if (m.x < 0) {sum += m.x; ++n;}
    }
    if (n == 0) {throw std::invalid_argument("front mode needs modules behind base_link (x < 0)");}
    rx = sum / n;
  }

  std::vector<WheelCommand> out;
  out.reserve(modules.size());
  for (size_t i = 0; i < modules.size(); ++i) {
    const auto & m = modules[i];
    const double ux = vx - wz * m.y;
    const double uy = wz * (m.x - rx);
    double speed = std::hypot(ux, uy);
    double angle;
    if (mode == Mode::Front && m.x < 0) {
      angle = 0.0;
      speed = std::copysign(speed, ux);
    } else if (speed < eps) {
      angle = i < prev_angles.size() ? prev_angles[i] : 0.0;
      speed = 0.0;
    } else {
      angle = std::atan2(uy, ux);
      if (std::abs(angle) > steer_limit) {
        angle = std::remainder(angle + M_PI, 2 * M_PI);
        speed = -speed;
      }
      angle = std::clamp(angle, -steer_limit, steer_limit);
    }
    out.push_back({angle, speed / wheel_radius});
  }

  if (max_wheel_speed > 0) {
    double peak = 0.0;
    for (const auto & c : out) {peak = std::max(peak, std::abs(c.speed));}
    if (peak > max_wheel_speed) {
      const double k = max_wheel_speed / peak;
      for (auto & c : out) {c.speed *= k;}
    }
  }
  return out;
}

BodyTwist body_twist(
  const std::vector<Module> & modules, const std::vector<double> & angles,
  const std::vector<double> & wheel_speeds, double wheel_radius)
{
  // Each module gives two rows:  [1 0 -y] t = v cos a,  [0 1 x] t = v sin a.  Solve the 3x3 normal equations.
  double M[3][3] = {{0}}, b[3] = {0};
  for (size_t i = 0; i < modules.size(); ++i) {
    const double v = wheel_speeds[i] * wheel_radius;
    const double rows[2][3] = {{1.0, 0.0, -modules[i].y}, {0.0, 1.0, modules[i].x}};
    const double rhs[2] = {v * std::cos(angles[i]), v * std::sin(angles[i])};
    for (int r = 0; r < 2; ++r) {
      for (int p = 0; p < 3; ++p) {
        b[p] += rows[r][p] * rhs[r];
        for (int q = 0; q < 3; ++q) {M[p][q] += rows[r][p] * rows[r][q];}
      }
    }
  }
  auto det3 = [](const double A[3][3]) {
      return A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) -
             A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) +
             A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    };
  const double d = det3(M);
  if (std::abs(d) < 1e-12) {return {0.0, 0.0, 0.0};}
  double sol[3];
  for (int c = 0; c < 3; ++c) {     // Cramer's rule
    double A[3][3];
    for (int r = 0; r < 3; ++r) {
      for (int q = 0; q < 3; ++q) {A[r][q] = q == c ? b[r] : M[r][q];}
    }
    sol[c] = det3(A) / d;
  }
  return {sol[0], sol[1], sol[2]};
}

}  // namespace karr_control
