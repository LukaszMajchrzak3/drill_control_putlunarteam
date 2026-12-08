#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

namespace drill_control {

// Classic CAN 2.0A 11-bit Identifiers (ICD_DRILL v1.0)
constexpr uint32_t CAN_ID_GLOBAL_ESTOP    = 0x001;
constexpr uint32_t CAN_ID_DRILL_CMD       = 0x201;
constexpr uint32_t CAN_ID_DRILL_STATUS    = 0x210;
constexpr uint32_t CAN_ID_PAYLOAD_SENSORS = 0x211;

enum class DrillCommand : uint8_t {
  IDLE        = 0,
  MANUAL      = 1,
  AUTO_DRILL  = 2,
  RETRACT     = 3,
  RESET_ERROR = 4
};

enum class DrillStatus : uint8_t {
  IDLE        = 0,
  IN_PROGRESS = 1,
  DONE        = 2,
  ERROR       = 3
};

enum class DrillError : uint8_t {
  OK          = 0,
  TIMEOUT     = 1,
  OVERCURRENT = 2,
  STALL       = 3,
  LIMIT_HIT   = 4,
  ESTOP       = 5
};

struct DrillCmdFrame {
  DrillCommand command{DrillCommand::IDLE};
  uint8_t seq_id{0};
  int16_t target_rpm{0};
  int16_t target_feed_mm_s{0};
  int16_t target_module_feed_mm_s{0};
};

struct DrillStatusFrame {
  DrillStatus status{DrillStatus::IDLE};
  DrillError error_code{DrillError::OK};
  uint8_t limit_switches{0};
  uint8_t seq_id{0};
  int16_t depth_mm{0};
  uint16_t current_ma{0};

  float depth_m() const {
    return static_cast<float>(depth_mm) / 1000.0f;
  }
};

struct PayloadSensorsFrame {
  float sample_weight_g{0.0f};
  int16_t motor_temp_deci_c{0};

  float motor_temp_c() const {
    return static_cast<float>(motor_temp_deci_c) / 10.0f;
  }
};

inline std::string commandToString(DrillCommand cmd) {
  switch (cmd) {
    case DrillCommand::IDLE:        return "IDLE";
    case DrillCommand::MANUAL:      return "MANUAL";
    case DrillCommand::AUTO_DRILL:  return "AUTO_DRILL";
    case DrillCommand::RETRACT:     return "RETRACT";
    case DrillCommand::RESET_ERROR: return "RESET_ERROR";
    default:                        return "UNKNOWN";
  }
}

inline std::string statusToString(DrillStatus st) {
  switch (st) {
    case DrillStatus::IDLE:        return "IDLE";
    case DrillStatus::IN_PROGRESS: return "IN_PROGRESS";
    case DrillStatus::DONE:        return "DONE";
    case DrillStatus::ERROR:       return "ERROR";
    default:                       return "UNKNOWN";
  }
}

inline std::string errorToString(DrillError err) {
  switch (err) {
    case DrillError::OK:          return "OK";
    case DrillError::TIMEOUT:     return "TIMEOUT";
    case DrillError::OVERCURRENT: return "OVERCURRENT";
    case DrillError::STALL:       return "STALL";
    case DrillError::LIMIT_HIT:   return "LIMIT_HIT";
    case DrillError::ESTOP:       return "ESTOP";
    default:                      return "UNKNOWN";
  }
}

inline std::array<uint8_t, 8> encodeDrillCmd(const DrillCmdFrame & msg) {
  std::array<uint8_t, 8> data{};
  data[0] = static_cast<uint8_t>(msg.command);
  data[1] = msg.seq_id;

  const uint16_t rpm_u = static_cast<uint16_t>(msg.target_rpm);
  data[2] = static_cast<uint8_t>(rpm_u & 0xFF);
  data[3] = static_cast<uint8_t>((rpm_u >> 8) & 0xFF);

  const uint16_t f1_u = static_cast<uint16_t>(msg.target_feed_mm_s);
  data[4] = static_cast<uint8_t>(f1_u & 0xFF);
  data[5] = static_cast<uint8_t>((f1_u >> 8) & 0xFF);

  const uint16_t f2_u = static_cast<uint16_t>(msg.target_module_feed_mm_s);
  data[6] = static_cast<uint8_t>(f2_u & 0xFF);
  data[7] = static_cast<uint8_t>((f2_u >> 8) & 0xFF);
  return data;
}

inline bool decodeDrillStatus(const uint8_t * data, uint8_t dlc, DrillStatusFrame & out) {
  if (dlc < 8 || data == nullptr) {
    return false;
  }
  out.status = static_cast<DrillStatus>(data[0]);
  out.error_code = static_cast<DrillError>(data[1]);
  out.limit_switches = data[2];
  out.seq_id = data[3];

  const uint16_t depth_u = static_cast<uint16_t>(data[4]) |
                           (static_cast<uint16_t>(data[5]) << 8);
  out.depth_mm = static_cast<int16_t>(depth_u);

  out.current_ma = static_cast<uint16_t>(data[6]) |
                   (static_cast<uint16_t>(data[7]) << 8);
  return true;
}

inline bool decodePayloadSensors(const uint8_t * data, uint8_t dlc, PayloadSensorsFrame & out) {
  if (dlc < 6 || data == nullptr) {
    return false;
  }
  uint32_t weight_bits = static_cast<uint32_t>(data[0]) |
                         (static_cast<uint32_t>(data[1]) << 8) |
                         (static_cast<uint32_t>(data[2]) << 16) |
                         (static_cast<uint32_t>(data[3]) << 24);
  std::memcpy(&out.sample_weight_g, &weight_bits, sizeof(float));

  const uint16_t temp_u = static_cast<uint16_t>(data[4]) |
                          (static_cast<uint16_t>(data[5]) << 8);
  out.motor_temp_deci_c = static_cast<int16_t>(temp_u);
  return true;
}

}  // namespace drill_control
