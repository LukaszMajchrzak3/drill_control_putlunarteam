#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "drill_control/drill_protocol.hpp"

namespace {

using namespace drill_control;

TEST(DrillProtocolTest, DrillCmdRoundTripAndEndianness) {
  DrillCmdFrame in{};
  in.command = DrillCommand::AUTO_DRILL;
  in.seq_id = 42;
  in.target_rpm = -120;
  in.target_feed_mm_s = 15;

  const auto raw = encodeDrillCmd(in);
  EXPECT_EQ(raw.size(), CAN_DLC_DRILL_CMD);
  EXPECT_EQ(raw[0], 2U);
  EXPECT_EQ(raw[1], 42U);
  // -120 in two's complement LE = 0xFF88 -> [0x88, 0xFF]
  EXPECT_EQ(raw[2], 0x88U);
  EXPECT_EQ(raw[3], 0xFFU);
  EXPECT_EQ(raw[4], 15U);
  EXPECT_EQ(raw[5], 0U);

  DrillCmdFrame out{};
  ASSERT_TRUE(decodeDrillCmd(raw.data(), static_cast<uint8_t>(raw.size()), out));
  EXPECT_EQ(out.command, in.command);
  EXPECT_EQ(out.seq_id, in.seq_id);
  EXPECT_EQ(out.target_rpm, in.target_rpm);
  EXPECT_EQ(out.target_feed_mm_s, in.target_feed_mm_s);
}

TEST(DrillProtocolTest, DrillStatusRoundTripAndHelpers) {
  DrillStatusFrame in{};
  in.exec_state = DrillExecState::IN_PROGRESS;
  in.last_seq_id = 255;
  in.error_code = DrillErrorCode::LIMIT_HIT;
  in.limit_switches = LIMIT_TOP_BIT | LIMIT_BOTTOM_BIT;
  in.current_depth_mm = 320;
  in.motor_current_ma = 65535;

  const auto raw = encodeDrillStatus(in);
  EXPECT_EQ(raw.size(), CAN_DLC_DRILL_STATUS);

  DrillStatusFrame out{};
  ASSERT_TRUE(decodeDrillStatus(raw.data(), static_cast<uint8_t>(raw.size()), out));
  EXPECT_EQ(out.exec_state, in.exec_state);
  EXPECT_EQ(out.last_seq_id, 255U);
  EXPECT_EQ(out.error_code, DrillErrorCode::LIMIT_HIT);
  EXPECT_TRUE(out.limit_top());
  EXPECT_TRUE(out.limit_bottom());
  EXPECT_EQ(out.current_depth_mm, 320);
  EXPECT_NEAR(out.depth_m(), 0.320f, 1e-6f);
  EXPECT_EQ(out.motor_current_ma, 65535U);
}

TEST(DrillProtocolTest, PayloadSensorsRoundTripNegativeTemp) {
  PayloadSensorsFrame in{};
  in.sample_weight_g = 156.4f;
  in.motor_temp_deci_c = -125;

  const auto raw = encodePayloadSensors(in);
  EXPECT_EQ(raw.size(), CAN_DLC_PAYLOAD_SENSORS);

  PayloadSensorsFrame out{};
  ASSERT_TRUE(decodePayloadSensors(raw.data(), static_cast<uint8_t>(raw.size()), out));
  EXPECT_NEAR(out.sample_weight_g, 156.4f, 1e-4f);
  EXPECT_EQ(out.motor_temp_deci_c, -125);
  EXPECT_NEAR(out.motor_temp_c(), -12.5f, 1e-4f);
}

TEST(DrillProtocolTest, RejectsShortDlcAndNullptr) {
  const uint8_t buf[8]{};
  DrillCmdFrame cmd{};
  DrillStatusFrame st{};
  PayloadSensorsFrame se{};

  EXPECT_FALSE(decodeDrillCmd(nullptr, CAN_DLC_DRILL_CMD, cmd));
  EXPECT_FALSE(decodeDrillCmd(buf, CAN_DLC_DRILL_CMD - 1, cmd));
  EXPECT_FALSE(decodeDrillStatus(nullptr, CAN_DLC_DRILL_STATUS, st));
  EXPECT_FALSE(decodeDrillStatus(buf, CAN_DLC_DRILL_STATUS - 1, st));
  EXPECT_FALSE(decodePayloadSensors(nullptr, CAN_DLC_PAYLOAD_SENSORS, se));
  EXPECT_FALSE(decodePayloadSensors(buf, CAN_DLC_PAYLOAD_SENSORS - 1, se));
}

TEST(DrillProtocolTest, RejectsInvalidEnumsAndNonFiniteFloat) {
  const uint8_t bad_cmd[6] = {5, 1, 0, 0, 0, 0};
  DrillCmdFrame cmd{};
  EXPECT_FALSE(decodeDrillCmd(bad_cmd, 6, cmd));

  const uint8_t bad_state[8] = {4, 1, 0, 0, 0, 0, 0, 0};
  const uint8_t bad_err[8] = {0, 1, 5, 0, 0, 0, 0, 0};
  DrillStatusFrame st{};
  EXPECT_FALSE(decodeDrillStatus(bad_state, 8, st));
  EXPECT_FALSE(decodeDrillStatus(bad_err, 8, st));

  PayloadSensorsFrame se_nan{std::numeric_limits<float>::quiet_NaN(), 250};
  PayloadSensorsFrame se_inf{std::numeric_limits<float>::infinity(), 250};
  PayloadSensorsFrame out{};
  const auto raw_nan = encodePayloadSensors(se_nan);
  const auto raw_inf = encodePayloadSensors(se_inf);
  EXPECT_FALSE(decodePayloadSensors(raw_nan.data(), static_cast<uint8_t>(raw_nan.size()), out));
  EXPECT_FALSE(decodePayloadSensors(raw_inf.data(), static_cast<uint8_t>(raw_inf.size()), out));
}

TEST(DrillProtocolTest, StringConversions) {
  EXPECT_EQ(commandToString(DrillCommand::TARE_SCALE), "TARE_SCALE");
  EXPECT_EQ(execStateToString(DrillExecState::IN_PROGRESS), "IN_PROGRESS");
  EXPECT_EQ(errorCodeToString(DrillErrorCode::OVERCURRENT), "OVERCURRENT");
  EXPECT_EQ(errorCodeToString(static_cast<DrillErrorCode>(0xFF)), "UNKNOWN");
}

}  // namespace