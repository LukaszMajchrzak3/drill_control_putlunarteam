#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <cmath>
#include <limits>

namespace drill_control {

// Classic CAN 2.0A 11-bit Identifiers (ICD_DRILL v1.0 FROZEN)
constexpr uint32_t CAN_ID_GLOBAL_ESTOP    = 0x001;
constexpr uint32_t CAN_ID_DRILL_CMD       = 0x201;
constexpr uint32_t CAN_ID_DRILL_STATUS    = 0x210;
constexpr uint32_t CAN_ID_PAYLOAD_SENSORS = 0x211;

// Required DLC values (ICD_DRILL v1.0 FROZEN)
constexpr uint8_t CAN_DLC_GLOBAL_ESTOP    = 1;
constexpr uint8_t CAN_DLC_DRILL_CMD       = 6;
constexpr uint8_t CAN_DLC_DRILL_STATUS    = 8;
constexpr uint8_t CAN_DLC_PAYLOAD_SENSORS = 6;

// GLOBAL_ESTOP payload flag
constexpr uint8_t ESTOP_TRIGGER_BYTE      = 0x01;

// Limit switch bitmasks in DRILL_STATUS B3 (ICD_DRILL v1.0 FROZEN)
constexpr uint8_t LIMIT_TOP_BIT           = 0x01;  // bit0: krańcówka górna
constexpr uint8_t LIMIT_BOTTOM_BIT        = 0x02;  // bit1: krańcówka dolna

enum class DrillCommand : uint8_t {
  IDLE       = 0,
  MANUAL     = 1,
  AUTO_DRILL = 2,
  RETRACT    = 3,
  TARE_SCALE = 4
};

enum class DrillExecState : uint8_t {
  IDLE        = 0,
  IN_PROGRESS = 1,
  DONE        = 2,
  ERROR       = 3
};

enum class DrillErrorCode : uint8_t {
  OK          = 0,
  TIMEOUT     = 1,
  OVERCURRENT = 2,
  LIMIT_HIT   = 3,
  ESTOP       = 4
};

// 0x201 DRILL_CMD (DLC = 6, Little-Endian)
struct DrillCmdFrame {
  DrillCommand command{DrillCommand::IDLE};
  uint8_t seq_id{0};
  int16_t target_rpm{0};
  int16_t target_feed_mm_s{0};
};

// 0x210 DRILL_STATUS (DLC = 8, Little-Endian)
struct DrillStatusFrame {
  DrillExecState exec_state{DrillExecState::IDLE};
  uint8_t last_seq_id{0};
  DrillErrorCode error_code{DrillErrorCode::OK};
  uint8_t limit_switches{0};
  int16_t current_depth_mm{0};
  uint16_t motor_current_ma{0};

  float depth_m() const {
    return static_cast<float>(current_depth_mm) * 0.001f;
  }

  bool limit_top() const {
    return (limit_switches & LIMIT_TOP_BIT) != 0;
  }

  bool limit_bottom() const {
    return (limit_switches & LIMIT_BOTTOM_BIT) != 0;
  }
};

// 0x211 PAYLOAD_SENSORS (DLC = 6, Little-Endian)
struct PayloadSensorsFrame {
  float sample_weight_g{0.0f};
  int16_t motor_temp_deci_c{0};

  float motor_temp_c() const {
    return static_cast<float>(motor_temp_deci_c) * 0.1f;
  }
};

namespace detail {

inline void writeLeU16(uint8_t * dst, uint16_t val) {
  dst[0] = static_cast<uint8_t>(val & 0xFFU);
  dst[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
}

inline void writeLeI16(uint8_t * dst, int16_t val) {
  uint16_t u = 0;
  std::memcpy(&u, &val, sizeof(u));
  writeLeU16(dst, u);
}

inline uint16_t readLeU16(const uint8_t * src) {
  return static_cast<uint16_t>(
    static_cast<uint16_t>(src[0]) |
    static_cast<uint16_t>(static_cast<uint16_t>(src[1]) << 8));
}

inline int16_t readLeI16(const uint8_t * src) {
  const uint16_t u = readLeU16(src);
  int16_t s = 0;
  std::memcpy(&s, &u, sizeof(s));
  return s;
}

inline void writeLeF32(uint8_t * dst, float val) {
  uint32_t bits = 0;
  std::memcpy(&bits, &val, sizeof(bits));
  dst[0] = static_cast<uint8_t>(bits & 0xFFU);
  dst[1] = static_cast<uint8_t>((bits >> 8) & 0xFFU);
  dst[2] = static_cast<uint8_t>((bits >> 16) & 0xFFU);
  dst[3] = static_cast<uint8_t>((bits >> 24) & 0xFFU);
}

inline float readLeF32(const uint8_t * src) {
  const uint32_t bits =
    static_cast<uint32_t>(src[0]) |
    (static_cast<uint32_t>(src[1]) << 8) |
    (static_cast<uint32_t>(src[2]) << 16) |
    (static_cast<uint32_t>(src[3]) << 24);
  float val = 0.0f;
  std::memcpy(&val, &bits, sizeof(val));
  return val;
}

}  // namespace detail

inline std::string commandToString(DrillCommand cmd) {
  switch (cmd) {
    case DrillCommand::IDLE:       return "IDLE";
    case DrillCommand::MANUAL:     return "MANUAL";
    case DrillCommand::AUTO_DRILL: return "AUTO_DRILL";
    case DrillCommand::RETRACT:    return "RETRACT";
    case DrillCommand::TARE_SCALE: return "TARE_SCALE";
    default:                       return "UNKNOWN";
  }
}

inline std::string execStateToString(DrillExecState st) {
  switch (st) {
    case DrillExecState::IDLE:        return "IDLE";
    case DrillExecState::IN_PROGRESS: return "IN_PROGRESS";
    case DrillExecState::DONE:        return "DONE";
    case DrillExecState::ERROR:       return "ERROR";
    default:                          return "UNKNOWN";
  }
}

inline std::string errorCodeToString(DrillErrorCode err) {
  switch (err) {
    case DrillErrorCode::OK:          return "OK";
    case DrillErrorCode::TIMEOUT:     return "TIMEOUT";
    case DrillErrorCode::OVERCURRENT: return "OVERCURRENT";
    case DrillErrorCode::LIMIT_HIT:   return "LIMIT_HIT";
    case DrillErrorCode::ESTOP:       return "ESTOP";
    default:                          return "UNKNOWN";
  }
}

inline std::array<uint8_t, CAN_DLC_DRILL_CMD> encodeDrillCmd(const DrillCmdFrame & msg) {
  std::array<uint8_t, CAN_DLC_DRILL_CMD> data{};
  data[0] = static_cast<uint8_t>(msg.command);
  data[1] = msg.seq_id;
  detail::writeLeI16(&data[2], msg.target_rpm);
  detail::writeLeI16(&data[4], msg.target_feed_mm_s);
  return data;
}

inline bool isValidDrillCommand(uint8_t val) {
  return val <= static_cast<uint8_t>(DrillCommand::TARE_SCALE);
}

inline bool isValidExecState(uint8_t val) {
  return val <= static_cast<uint8_t>(DrillExecState::ERROR);
}

inline bool isValidErrorCode(uint8_t val) {
  return val <= static_cast<uint8_t>(DrillErrorCode::ESTOP);
}

inline bool decodeDrillCmd(const uint8_t * data, uint8_t dlc, DrillCmdFrame & out) {
  if (data == nullptr || dlc < CAN_DLC_DRILL_CMD) {
    return false;
  }
  if (!isValidDrillCommand(data[0])) {
    return false;
  }
  out.command = static_cast<DrillCommand>(data[0]);
  out.seq_id = data[1];
  out.target_rpm = detail::readLeI16(&data[2]);
  out.target_feed_mm_s = detail::readLeI16(&data[4]);
  return true;
}

inline std::array<uint8_t, CAN_DLC_DRILL_STATUS> encodeDrillStatus(const DrillStatusFrame & msg) {
  std::array<uint8_t, CAN_DLC_DRILL_STATUS> data{};
  data[0] = static_cast<uint8_t>(msg.exec_state);
  data[1] = msg.last_seq_id;
  data[2] = static_cast<uint8_t>(msg.error_code);
  data[3] = msg.limit_switches;
  detail::writeLeI16(&data[4], msg.current_depth_mm);
  detail::writeLeU16(&data[6], msg.motor_current_ma);
  return data;
}

inline bool decodeDrillStatus(const uint8_t * data, uint8_t dlc, DrillStatusFrame & out) {
  if (data == nullptr || dlc < CAN_DLC_DRILL_STATUS) {
    return false;
  }
  if (!isValidExecState(data[0]) || !isValidErrorCode(data[2])) {
    return false;
  }
  out.exec_state = static_cast<DrillExecState>(data[0]);
  out.last_seq_id = data[1];
  out.error_code = static_cast<DrillErrorCode>(data[2]);
  out.limit_switches = data[3];
  out.current_depth_mm = detail::readLeI16(&data[4]);
  out.motor_current_ma = detail::readLeU16(&data[6]);
  return true;
}

inline std::array<uint8_t, CAN_DLC_PAYLOAD_SENSORS> encodePayloadSensors(
  const PayloadSensorsFrame & msg)
{
  std::array<uint8_t, CAN_DLC_PAYLOAD_SENSORS> data{};
  detail::writeLeF32(&data[0], msg.sample_weight_g);
  detail::writeLeI16(&data[4], msg.motor_temp_deci_c);
  return data;
}

inline bool decodePayloadSensors(const uint8_t * data, uint8_t dlc, PayloadSensorsFrame & out) {
  if (data == nullptr || dlc < CAN_DLC_PAYLOAD_SENSORS) {
    return false;
  }
  const float weight = detail::readLeF32(&data[0]);
  if (!std::isfinite(weight)) {
    return false;
  }
  out.sample_weight_g = weight;
  out.motor_temp_deci_c = detail::readLeI16(&data[4]);
  return true;
}

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
  "Wymagany 32-bitowy IEEE-754 float");

}  // namespace drill_control
