#include <gtest/gtest.h>

#include "karr_hardware/odrive_protocol.hpp"
#include "karr_hardware/robstride_protocol.hpp"

using namespace karr_hardware;

TEST(ODrive, Ids)
{
  EXPECT_EQ(odrive::make_id(3, odrive::kSetInputVel), 0x6Du);  // 3 << 5 | 0x0D
  EXPECT_EQ(odrive::node_of(0x6D), 3);
  EXPECT_EQ(odrive::cmd_of(0x6D), odrive::kSetInputVel);
}

TEST(ODrive, SetInputVelLittleEndianFloat)
{
  const auto f = odrive::set_input_vel(1, 1.0f);
  EXPECT_EQ(f.can_id, 0x2Du);
  EXPECT_EQ(f.can_dlc, 8);
  const uint8_t one[4] = {0x00, 0x00, 0x80, 0x3F};  // 1.0f
  for (int i = 0; i < 4; ++i) EXPECT_EQ(f.data[i], one[i]);
  for (int i = 4; i < 8; ++i) EXPECT_EQ(f.data[i], 0);
}

TEST(ODrive, Heartbeat)
{
  can_frame f{};
  f.can_id = odrive::make_id(2, odrive::kHeartbeat);
  f.can_dlc = 8;
  f.data[0] = 0x01;  // axis_error = 1
  f.data[4] = 8;     // closed loop
  const auto hb = odrive::parse_heartbeat(f);
  ASSERT_TRUE(hb);
  EXPECT_EQ(hb->axis_error, 1u);
  EXPECT_EQ(hb->axis_state, 8);
}

TEST(Robstride, EnableId)
{
  const auto f = robstride::enable(0xFD, 11);
  EXPECT_TRUE(f.can_id & CAN_EFF_FLAG);
  EXPECT_EQ(f.can_id & CAN_EFF_MASK, 0x0300FD0Bu);
}

TEST(Robstride, WriteRunMode)
{
  const auto f = robstride::write_param_u8(0xFD, 14, robstride::kRunMode, 0);
  EXPECT_EQ(f.can_id & CAN_EFF_MASK, 0x1200FD0Eu);
  EXPECT_EQ(f.data[0], 0x05);
  EXPECT_EQ(f.data[1], 0x70);
}

TEST(Robstride, MitCenterIsMidScale)
{
  const auto f = robstride::mit(11, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  EXPECT_EQ((f.can_id & CAN_EFF_MASK) >> 24, 1u);
  EXPECT_EQ((f.can_id >> 8) & 0xFFFF, 0x8000u);  // 0 Nm feed-forward
  EXPECT_EQ(f.data[0], 0x80);                    // pos 0 rad = mid-scale, big-endian
  EXPECT_EQ(f.data[1], 0x00);
  EXPECT_EQ(f.data[4], 0x00);                    // kp 0
}

TEST(Robstride, FeedbackRoundTrip)
{
  can_frame f{};
  // type 2, mode 2 (run), fault 0, motor 11, host 0xFD
  f.can_id = CAN_EFF_FLAG | (2u << 24) | (2u << 22) | (11u << 8) | 0xFD;
  f.can_dlc = 8;
  const uint16_t p = robstride::to_u16(1.0f, -robstride::kRS02.p_max, robstride::kRS02.p_max);
  f.data[0] = p >> 8;
  f.data[1] = p & 0xFF;
  f.data[2] = 0x80;  // vel 0
  f.data[4] = 0x80;  // torque 0
  f.data[6] = 0x01;  // 25.6 C
  f.data[7] = 0x00;
  const auto fb = robstride::parse_feedback(f);
  ASSERT_TRUE(fb);
  EXPECT_EQ(fb->motor, 11);
  EXPECT_EQ(fb->host, 0xFD);
  EXPECT_EQ(fb->mode, 2);
  EXPECT_EQ(fb->fault, 0);
  EXPECT_NEAR(fb->pos, 1.0f, 1e-3f);
  EXPECT_NEAR(fb->vel, 0.0f, 2e-3f);
  EXPECT_NEAR(fb->temp_c, 25.6f, 1e-3f);
}
