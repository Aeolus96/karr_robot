#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "karr_control/kinematics.hpp"
#include "karr_control/limits.hpp"

using karr_control::alignment_scale;
using karr_control::CommandLimiter;
using karr_control::Limits;

namespace
{
constexpr double DT = 0.02;
constexpr double R = 0.1225;
const std::vector<karr_control::Module> MODS = {
  {"fl", 0.3556, 0.2286}, {"fr", 0.3556, -0.2286}, {"bl", -0.3556, 0.2286}, {"br", -0.3556, -0.2286}};

std::pair<double, double> run(CommandLimiter & lim, double vx, double wz, double seconds, double speed_up = 1.0)
{
  std::pair<double, double> out{lim.vx(), lim.wz()};
  const int n = static_cast<int>(std::lround(seconds / DT));
  for (int i = 0; i < n; ++i) {out = lim.step(vx, wz, DT, speed_up);}
  return out;
}

// largest |front steering angle| in degrees
double front_angle_deg(double vx, double wz)
{
  const auto c = karr_control::module_commands(vx, wz, MODS, karr_control::Mode::Front, R);
  return std::max(std::abs(c[0].angle), std::abs(c[1].angle)) * 180.0 / M_PI;
}

Limits with(double Limits::* field, double v)
{
  Limits l;
  l.*field = v;
  return l;
}
}  // namespace

TEST(Limits, SpeedLimits)
{
  CommandLimiter lim;
  EXPECT_NEAR(run(lim, 10.0, 0, 20).first, 2.68, 1e-9);
  EXPECT_NEAR(run(lim, -10.0, 0, 20).first, -1.0, 1e-9);
}

TEST(Limits, AccelerationIsLimited)
{
  CommandLimiter lim(with(&Limits::max_accel, 0.5));
  EXPECT_NEAR(run(lim, 2.0, 0, 1.0).first, 0.5, 0.02);
}

TEST(Limits, ReversingStopsFirst)
{
  CommandLimiter lim;
  run(lim, 1.0, 0, 5);
  std::vector<double> seen;
  for (int i = 0; i < 200; ++i) {seen.push_back(lim.step(-1.0, 0, DT).first);}
  const auto it = std::find_if(seen.begin(), seen.end(), [](double v) {return v < 0;});
  ASSERT_NE(it, seen.end());
  ASSERT_NE(it, seen.begin());
  EXPECT_NEAR(*(it - 1), 0.0, 1e-9);
}

TEST(Limits, TeleopForwardTurnIsNotASwingTurn)
{
  // teleop_twist_keyboard 'u' = 0.5 m/s + 1.0 rad/s (0.5 m radius): clamped to the 1 m driving minimum
  CommandLimiter lim;
  double vx = 0, wz = 0;
  for (int t = 0; t < 150; ++t) {
    std::tie(vx, wz) = lim.step(0.5, 1.0, DT);
    if (vx > 0.01) {
      EXPECT_GE(vx / wz, 1.0 - 1e-9);
      EXPECT_LT(front_angle_deg(vx, wz), 45);
    }
  }
  EXPECT_NEAR(vx / wz, 1.0, 1e-6);
}

TEST(Limits, CurvatureSwingsInGradually)
{
  CommandLimiter lim(with(&Limits::max_curvature_rate, 1.0));
  run(lim, 0.5, 0, 2);
  run(lim, 0.5, 0.5, 0.5);
  EXPECT_NEAR(lim.k(), 0.5, 0.03);
}

TEST(Limits, SpeedingUpKeepsThePath)
{
  CommandLimiter lim;
  const auto [vx1, wz1] = run(lim, 0.3, 0.3, 3);    // 1 m radius, settled
  const auto [vx2, wz2] = run(lim, 0.6, 0.6, 0.4);  // same radius, faster
  EXPECT_NEAR(vx1 / wz1, 1.0, 1e-6);
  EXPECT_NEAR(vx2 / wz2, 1.0, 1e-6);
}

TEST(Limits, NoSharpSteeringAtFullSpeed)
{
  CommandLimiter lim;
  run(lim, 2.68, 0, 10);
  const auto [vx, wz] = run(lim, 2.68, 1.0, 3);
  EXPECT_LE(vx * wz, 1.0 + 1e-9);
  EXPECT_LT(front_angle_deg(vx, wz), 10);
}

TEST(Limits, SwingTurnFromStandstill)
{
  CommandLimiter lim;
  const auto [vx, wz] = run(lim, 0.0, 1.0, 3);
  EXPECT_EQ(vx, 0);
  EXPECT_NEAR(wz, 1.0, 1e-6);
  EXPECT_NEAR(front_angle_deg(1e-9, 1.0), 72.2, 0.5);
}

TEST(Limits, SwingRequestWhileDrivingStopsFirst)
{
  CommandLimiter lim;
  run(lim, 1.0, 0, 4);
  auto [vx, wz] = lim.step(0.0, 1.0, DT);
  EXPECT_GT(vx, 0.9);                               // still on its straight path, slowing
  EXPECT_NEAR(wz, 0.0, 1e-9);
  std::tie(vx, wz) = run(lim, 0.0, 1.0, 1.2);
  EXPECT_EQ(vx, 0);                                 // stopped, then swing starts
  EXPECT_NEAR(run(lim, 0.0, 1.0, 2).second, 1.0, 1e-6);
}

TEST(Limits, DriveAfterSwingEndsSwingFirst)
{
  CommandLimiter lim;
  run(lim, 0.0, 1.0, 3);
  auto [vx, wz] = lim.step(0.5, 0.0, DT);
  EXPECT_EQ(vx, 0);
  EXPECT_GT(wz, 0);
  EXPECT_LT(wz, 1.0);
  std::tie(vx, wz) = run(lim, 0.5, 0.0, 2);
  EXPECT_GT(vx, 0);
  EXPECT_NEAR(wz, 0.0, 1e-9);
}

TEST(Limits, SwingCanBeDisabled)
{
  Limits l;
  l.allow_swing_turn = false;
  CommandLimiter lim(l);
  const auto [vx, wz] = run(lim, 0.0, 1.0, 3);
  EXPECT_EQ(vx, 0.0);
  EXPECT_EQ(wz, 0.0);
}

TEST(Limits, TimeoutStopKeepsThePath)
{
  CommandLimiter lim;
  auto [vx, wz] = run(lim, 0.5, 0.25, 4);
  const double r = vx / wz;
  std::tie(vx, wz) = run(lim, 0.0, 0.0, 0.2);
  EXPECT_GT(vx, 0);
  EXPECT_LT(vx, 0.5);
  EXPECT_NEAR(vx / wz, r, 1e-6);
}

TEST(Limits, HoldWhileSteeringCatchesUp)
{
  CommandLimiter lim;
  run(lim, 1.0, 0, 1.0);
  const double v_before = lim.vx();
  EXPECT_NEAR(run(lim, 2.0, 0, 1.0, 0.0).first, v_before, 1e-9);
  EXPECT_NEAR(run(lim, 0.0, 0, 5.0, 0.0).first, 0.0, 1e-9);   // slowing down still works
}

TEST(Limits, AlignmentScale)
{
  EXPECT_NEAR(alignment_scale({0.0, 0.05}), 1.0, 1e-9);
  EXPECT_NEAR(alignment_scale({0.3}), 0.5, 1e-9);
  EXPECT_NEAR(alignment_scale({0.6, 0.0}), 0.0, 1e-9);
  EXPECT_NEAR(alignment_scale({}), 1.0, 1e-9);
}
