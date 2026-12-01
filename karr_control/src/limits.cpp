#include "karr_control/limits.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace karr_control
{
namespace
{
double toward(double x, double target, double step) {return x + std::clamp(target - x, -step, step);}
}  // namespace

double CommandLimiter::max_curvature(double vx) const
{
  const auto & lim = limits_;
  double k = lim.min_turn_radius > 0 ? 1.0 / lim.min_turn_radius : std::numeric_limits<double>::infinity();
  if (std::abs(vx) > STOPPED) {
    k = std::min({k, lim.max_lateral_accel / (vx * vx), lim.max_angular_speed / std::abs(vx)});
  }
  return k;
}

std::pair<double, double> CommandLimiter::step(double vx_cmd, double wz_cmd, double dt, double speed_up)
{
  const auto & lim = limits_;
  const bool swing = lim.allow_swing_turn && std::abs(vx_cmd) < lim.swing_speed_threshold &&
    std::abs(wz_cmd) > STOPPED;

  if (swing) {
    // stop on the current path, then turn on the spot
    vx_ = toward(vx_, 0.0, lim.max_decel * dt);
    if (std::abs(vx_) <= STOPPED) {
      vx_ = 0.0;
      k_ = 0.0;
      const double target = std::clamp(wz_cmd, -lim.max_angular_speed, lim.max_angular_speed);
      const double rate = lim.max_angular_accel * (std::abs(target) > std::abs(spin_) ? speed_up : 1.0);
      spin_ = toward(spin_, target, rate * dt);
    }
    return {vx_, wz()};
  }

  // driving (or stopping): end any swing turn before moving off
  if (std::abs(spin_) > STOPPED) {
    spin_ = toward(spin_, 0.0, lim.max_angular_accel * dt);
    return {vx_, wz()};
  }
  spin_ = 0.0;

  double target = std::clamp(vx_cmd, -lim.max_reverse_speed, lim.max_speed);
  if (vx_ * target < 0) {target = 0.0;}   // reversing: stop first
  const double rate = std::abs(target) > std::abs(vx_) ? lim.max_accel * speed_up : lim.max_decel;
  vx_ = toward(vx_, target, rate * dt);

  const double k_max = max_curvature(vx_);
  const double k_target = std::abs(vx_cmd) >= lim.swing_speed_threshold ?
    std::clamp(wz_cmd / vx_cmd, -k_max, k_max) :
    k_;                                  // stopping: keep the current path
  k_ = std::clamp(toward(k_, k_target, lim.max_curvature_rate * dt), -k_max, k_max);
  return {vx_, wz()};
}

double alignment_scale(const std::vector<double> & errors, double full_speed_below, double stop_above)
{
  double e = 0.0;
  for (double x : errors) {e = std::max(e, std::abs(x));}
  if (e <= full_speed_below) {return 1.0;}
  if (e >= stop_above) {return 0.0;}
  return (stop_above - e) / (stop_above - full_speed_below);
}

}  // namespace karr_control
