#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "karr_control/kinematics.hpp"

using karr_control::body_twist;
using karr_control::Mode;
using karr_control::module_commands;

namespace
{
constexpr double R = 0.1225;
const std::vector<karr_control::Module> MODS = {
  {"fl", 0.3556, 0.2286}, {"fr", 0.3556, -0.2286}, {"bl", -0.3556, 0.2286}, {"br", -0.3556, -0.2286}};
enum { FL, FR, BL, BR };
constexpr double TOL = 1e-6;
}  // namespace

TEST(Kinematics, StraightFront)
{
  for (const auto & c : module_commands(1.0, 0, MODS, Mode::Front, R)) {
    EXPECT_NEAR(c.angle, 0, TOL);
    EXPECT_NEAR(c.speed, 1.0 / R, TOL);
  }
}

TEST(Kinematics, StraightFourWheel)
{
  for (const auto & c : module_commands(1.0, 0, MODS, Mode::FourWheel, R)) {
    EXPECT_NEAR(c.angle, 0, TOL);
    EXPECT_NEAR(c.speed, 1.0 / R, TOL);
  }
}

TEST(Kinematics, FrontLeftTurnIsAckermann)
{
  const auto c = module_commands(1.0, 0.5, MODS, Mode::Front, R);
  EXPECT_EQ(c[BL].angle, 0);                      // rear locked
  EXPECT_EQ(c[BR].angle, 0);
  EXPECT_GT(c[FL].angle, c[FR].angle);            // inner (left) wheel steers more
  EXPECT_GT(c[FR].angle, 0);
  EXPECT_GT(c[BR].speed, c[BL].speed);            // outer rear wheel spins faster
  // all wheel normals meet on the rear axle line at y = v / w = 2 m
  for (int i : {FL, FR}) {
    const double y_icr = MODS[i].y + (MODS[i].x + 0.3556) / std::tan(c[i].angle);
    EXPECT_NEAR(y_icr, 2.0, TOL);
  }
}

TEST(Kinematics, FourWheelDoubleAckermannIsSymmetric)
{
  const auto c = module_commands(1.0, 0.5, MODS, Mode::FourWheel, R);
  EXPECT_NEAR(c[FL].angle, -c[BL].angle, TOL);
  EXPECT_NEAR(c[FR].angle, -c[BR].angle, TOL);
}

TEST(Kinematics, FourWheelTurnsTighterThanFront)
{
  const auto front = module_commands(1.0, 0.5, MODS, Mode::Front, R);
  const auto four = module_commands(1.0, 0.5, MODS, Mode::FourWheel, R);
  EXPECT_LT(std::abs(four[FL].angle), std::abs(front[FL].angle));  // same turn rate needs less steering angle
}

TEST(Kinematics, TurnInPlaceStaysInsideHardStop)
{
  for (auto mode : {Mode::Front, Mode::FourWheel}) {
    for (const auto & c : module_commands(0, 1.0, MODS, mode, R)) {
      EXPECT_LE(std::abs(c.angle), M_PI / 2);
    }
  }
}

TEST(Kinematics, ReverseFlipsInsteadOfTurningAround)
{
  for (const auto & c : module_commands(-1.0, 0, MODS, Mode::FourWheel, R)) {
    EXPECT_NEAR(c.angle, 0, TOL);
    EXPECT_NEAR(c.speed, -1.0 / R, TOL);
  }
}

TEST(Kinematics, SpeedLimitScalesAllWheels)
{
  double peak = 0;
  for (const auto & c : module_commands(5.0, 1.0, MODS, Mode::Front, R, M_PI / 2, 21.9)) {
    peak = std::max(peak, std::abs(c.speed));
  }
  EXPECT_NEAR(peak, 21.9, TOL);
}

TEST(Kinematics, StoppedWheelsKeepAngle)
{
  const std::vector<double> prev = {0.3, 0.2, -0.3, -0.2};
  const auto c = module_commands(0, 0, MODS, Mode::FourWheel, R, M_PI / 2, 0.0, prev);
  for (size_t i = 0; i < prev.size(); ++i) {EXPECT_EQ(c[i].angle, prev[i]);}
}

namespace
{
void check_odometry(Mode mode, double vx, double wz)
{
  const auto c = module_commands(vx, wz, MODS, mode, R);
  std::vector<double> a, w;
  for (const auto & x : c) {a.push_back(x.angle); w.push_back(x.speed);}
  const auto got = body_twist(MODS, a, w, R);
  const double vy = mode == Mode::Front ? wz * 0.3556 : 0.0;   // base_link slides sideways in front-steer turns
  EXPECT_NEAR(got.vx, vx, TOL);
  EXPECT_NEAR(got.vy, vy, TOL);
  EXPECT_NEAR(got.wz, wz, TOL);
}
}  // namespace

TEST(Kinematics, OdometryInvertsCommandsFront) {check_odometry(Mode::Front, 1.0, 0.5);}
TEST(Kinematics, OdometryInvertsCommandsFourWheel) {check_odometry(Mode::FourWheel, 0.8, -0.4);}
