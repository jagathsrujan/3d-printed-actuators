#pragma once

/**
 * Portable, zero-dependency C++17 MIT Cheetah CAN protocol codec, impedance
 * control math, B-G431B-ESC1 (MB1419) VBUS/NTC transfer functions, and
 * deterministic actuator safety supervisor.
 *
 * Compiles identically on both STM32G431 (arm-none-eabi-g++) and x86_64 CI
 * host unit tests (g++ -std=c++17 -Wall -Wextra -Werror).
 */

#include <cmath>
#include <cstdint>
#include <cstring>

namespace qdd {

// ---------------- MIT Cheetah / CubeMars Frame Scaling ----------------
static constexpr float P_MIN = -12.5f;
static constexpr float P_MAX = 12.5f;
static constexpr float V_MIN = -30.0f;
static constexpr float V_MAX = 30.0f;
static constexpr float KP_MIN = 0.0f;
static constexpr float KP_MAX = 500.0f;
static constexpr float KD_MIN = 0.0f;
static constexpr float KD_MAX = 5.0f;
static constexpr float T_MIN = -12.0f;
static constexpr float T_MAX = 12.0f;

static constexpr uint8_t SPECIAL_PREFIX_BYTE = 0xFFu;
static constexpr uint8_t SPECIAL_ENTER_MOTOR_MODE = 0xFCu;
static constexpr uint8_t SPECIAL_EXIT_MOTOR_MODE = 0xFDu;
static constexpr uint8_t SPECIAL_ZERO_SENSOR = 0xFEu;

// ---------------- ST B-G431B-ESC1 (MB1419 Sheet 6) Sensing Constants ----------------
// VBUS divider on PA0 (A_VBUS): R68 = 169 kOhm (top), R76 = 18 kOhm (bottom)
static constexpr float VBUS_R_TOP_OHMS = 169000.0f;
static constexpr float VBUS_R_BOT_OHMS = 18000.0f;
static constexpr float VBUS_DIVIDER_GAIN = (VBUS_R_TOP_OHMS + VBUS_R_BOT_OHMS) / VBUS_R_BOT_OHMS;

// High-side NTC divider on PB14 (A_TEMPERATURE):
//   +3.3V -- [RT1: 10 kOhm NTC, B25/85 = 3455 K] -- PB14 -- [R60: 4.7 kOhm] -- GND
static constexpr float NTC_VREF_V = 3.3f;
static constexpr float NTC_R_PULLDOWN_OHMS = 4700.0f;
static constexpr float NTC_R25_OHMS = 10000.0f;
static constexpr float NTC_BETA_K = 3455.0f;
static constexpr float NTC_T0_K = 298.15f;

// ---------------- Bit Packing / Unpacking ----------------

/**
 * Quantize a float into an unsigned N-bit integer (1 <= bits <= 16) using
 * deterministic round-half-up (floor(x + 0.5)) in double precision so C++
 * matches Python host/mit_can_codec.py bit-for-bit on all code points.
 */
inline uint16_t float_to_uint(float val, float v_min, float v_max, uint8_t bits) {
  if (bits == 0 || bits > 16 || !(v_max > v_min)) {
    return 0u;
  }
  double x = static_cast<double>(val);
  if (std::isnan(x)) {
    x = 0.0;
  }
  const double d_min = static_cast<double>(v_min);
  const double d_max = static_cast<double>(v_max);
  if (x < d_min) {
    x = d_min;
  } else if (x > d_max) {
    x = d_max;
  }
  const uint32_t max_int = (1u << bits) - 1u;
  const double span = d_max - d_min;
  const double scaled = (x - d_min) * static_cast<double>(max_int) / span;
  const double rounded = std::floor(scaled + 0.5);
  if (rounded <= 0.0) {
    return 0u;
  }
  if (rounded >= static_cast<double>(max_int)) {
    return static_cast<uint16_t>(max_int);
  }
  return static_cast<uint16_t>(rounded);
}

inline float uint_to_float(uint16_t raw, float v_min, float v_max, uint8_t bits) {
  if (bits == 0 || bits > 16 || !(v_max > v_min)) {
    return v_min;
  }
  const uint32_t max_int = (1u << bits) - 1u;
  const uint32_t masked = static_cast<uint32_t>(raw) & max_int;
  const double d_min = static_cast<double>(v_min);
  const double d_max = static_cast<double>(v_max);
  return static_cast<float>(
      (static_cast<double>(masked) * (d_max - d_min) / static_cast<double>(max_int)) + d_min);
}

struct MitCommand {
  float p_des = 0.0f;   // Desired output shaft angle [rad]
  float v_des = 0.0f;   // Desired output shaft velocity [rad/s]
  float kp = 0.0f;      // Virtual spring stiffness [N*m/rad]
  float kd = 0.0f;      // Virtual damping [N*m*s/rad]
  float t_ff = 0.0f;    // Feedforward output torque [N*m]
};

struct MitFeedback {
  uint8_t node_id = 1u;
  float p_meas = 0.0f;  // Measured output shaft angle [rad]
  float v_meas = 0.0f;  // Measured output shaft velocity [rad/s]
  float t_meas = 0.0f;  // Estimated output torque [N*m]
};

enum class MitSpecialCmd : uint8_t {
  None = 0,
  EnterMotorMode = 1,  // FF FF FF FF FF FF FF FC
  ExitMotorMode = 2,   // FF FF FF FF FF FF FF FD
  ZeroSensor = 3,      // FF FF FF FF FF FF FF FE
};

enum class MitRxKind : uint8_t {
  Invalid = 0,
  Impedance = 1,
  Special = 2,
};

struct MitDecodedRx {
  MitRxKind kind = MitRxKind::Invalid;
  MitSpecialCmd special = MitSpecialCmd::None;
  MitCommand cmd = {};
};

inline void pack_special_frame(MitSpecialCmd special, uint8_t out[8]) {
  for (int i = 0; i < 7; ++i) {
    out[i] = SPECIAL_PREFIX_BYTE;
  }
  switch (special) {
    case MitSpecialCmd::EnterMotorMode:
      out[7] = SPECIAL_ENTER_MOTOR_MODE;
      break;
    case MitSpecialCmd::ExitMotorMode:
      out[7] = SPECIAL_EXIT_MOTOR_MODE;
      break;
    case MitSpecialCmd::ZeroSensor:
      out[7] = SPECIAL_ZERO_SENSOR;
      break;
    default:
      out[7] = 0xFFu;
      break;
  }
}

inline void pack_mit_command(const MitCommand& cmd, uint8_t out[8]) {
  const uint16_t p = float_to_uint(cmd.p_des, P_MIN, P_MAX, 16u);
  const uint16_t v = float_to_uint(cmd.v_des, V_MIN, V_MAX, 12u);
  const uint16_t kp = float_to_uint(cmd.kp, KP_MIN, KP_MAX, 12u);
  const uint16_t kd = float_to_uint(cmd.kd, KD_MIN, KD_MAX, 12u);
  const uint16_t t = float_to_uint(cmd.t_ff, T_MIN, T_MAX, 12u);

  out[0] = static_cast<uint8_t>((p >> 8) & 0xFFu);
  out[1] = static_cast<uint8_t>(p & 0xFFu);
  out[2] = static_cast<uint8_t>((v >> 4) & 0xFFu);
  out[3] = static_cast<uint8_t>(((v & 0x0Fu) << 4) | ((kp >> 8) & 0x0Fu));
  out[4] = static_cast<uint8_t>(kp & 0xFFu);
  out[5] = static_cast<uint8_t>((kd >> 4) & 0xFFu);
  out[6] = static_cast<uint8_t>(((kd & 0x0Fu) << 4) | ((t >> 8) & 0x0Fu));
  out[7] = static_cast<uint8_t>(t & 0xFFu);
}

/**
 * Decode an 8-byte MIT RX payload.
 * CRITICAL: Always inspects the 7-byte 0xFF special control prefix FIRST so
 * Enter/Exit/Zero frames can never be misinterpreted as maximum-torque commands.
 */
inline MitDecodedRx decode_mit_rx_frame(const uint8_t data[8]) {
  MitDecodedRx res = {};
  bool is_special_prefix = true;
  for (int i = 0; i < 7; ++i) {
    if (data[i] != SPECIAL_PREFIX_BYTE) {
      is_special_prefix = false;
      break;
    }
  }
  if (is_special_prefix) {
    switch (data[7]) {
      case SPECIAL_ENTER_MOTOR_MODE:
        res.kind = MitRxKind::Special;
        res.special = MitSpecialCmd::EnterMotorMode;
        return res;
      case SPECIAL_EXIT_MOTOR_MODE:
        res.kind = MitRxKind::Special;
        res.special = MitSpecialCmd::ExitMotorMode;
        return res;
      case SPECIAL_ZERO_SENSOR:
        res.kind = MitRxKind::Special;
        res.special = MitSpecialCmd::ZeroSensor;
        return res;
      default:
        res.kind = MitRxKind::Invalid;
        res.special = MitSpecialCmd::None;
        return res;
    }
  }

  const uint16_t p = static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
  const uint16_t v = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 4) | (data[3] >> 4));
  const uint16_t kp = static_cast<uint16_t>((static_cast<uint16_t>(data[3] & 0x0Fu) << 8) | data[4]);
  const uint16_t kd = static_cast<uint16_t>((static_cast<uint16_t>(data[5]) << 4) | (data[6] >> 4));
  const uint16_t t = static_cast<uint16_t>((static_cast<uint16_t>(data[6] & 0x0Fu) << 8) | data[7]);

  res.kind = MitRxKind::Impedance;
  res.cmd.p_des = uint_to_float(p, P_MIN, P_MAX, 16u);
  res.cmd.v_des = uint_to_float(v, V_MIN, V_MAX, 12u);
  res.cmd.kp = uint_to_float(kp, KP_MIN, KP_MAX, 12u);
  res.cmd.kd = uint_to_float(kd, KD_MIN, KD_MAX, 12u);
  res.cmd.t_ff = uint_to_float(t, T_MIN, T_MAX, 12u);
  return res;
}

inline void pack_mit_feedback(const MitFeedback& fb, uint8_t out[6]) {
  const uint16_t p = float_to_uint(fb.p_meas, P_MIN, P_MAX, 16u);
  const uint16_t v = float_to_uint(fb.v_meas, V_MIN, V_MAX, 12u);
  const uint16_t t = float_to_uint(fb.t_meas, T_MIN, T_MAX, 12u);

  out[0] = fb.node_id;
  out[1] = static_cast<uint8_t>((p >> 8) & 0xFFu);
  out[2] = static_cast<uint8_t>(p & 0xFFu);
  out[3] = static_cast<uint8_t>((v >> 4) & 0xFFu);
  out[4] = static_cast<uint8_t>(((v & 0x0Fu) << 4) | ((t >> 8) & 0x0Fu));
  out[5] = static_cast<uint8_t>(t & 0xFFu);
}

inline MitFeedback unpack_mit_feedback(const uint8_t data[6]) {
  MitFeedback fb = {};
  fb.node_id = data[0];
  const uint16_t p = static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[2]);
  const uint16_t v = static_cast<uint16_t>((static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4));
  const uint16_t t = static_cast<uint16_t>((static_cast<uint16_t>(data[4] & 0x0Fu) << 8) | data[5]);

  fb.p_meas = uint_to_float(p, P_MIN, P_MAX, 16u);
  fb.v_meas = uint_to_float(v, V_MIN, V_MAX, 12u);
  fb.t_meas = uint_to_float(t, T_MIN, T_MAX, 12u);
  return fb;
}

// ---------------- MIT Impedance Control Law ----------------

inline float compute_mit_iq_cmd(const MitCommand& cmd,
                                float q_out,
                                float dq_out,
                                float gear_ratio,
                                float kt_motor,
                                float current_limit_a) {
  if (!std::isfinite(cmd.p_des) || !std::isfinite(cmd.v_des) ||
      !std::isfinite(cmd.kp) || !std::isfinite(cmd.kd) || !std::isfinite(cmd.t_ff) ||
      !std::isfinite(q_out) || !std::isfinite(dq_out) ||
      !std::isfinite(gear_ratio) || !std::isfinite(kt_motor) || !std::isfinite(current_limit_a) ||
      gear_ratio <= 0.0f || kt_motor <= 0.0f || current_limit_a <= 0.0f) {
    return 0.0f;
  }
  const float kp = (cmd.kp < 0.0f) ? 0.0f : cmd.kp;
  const float kd = (cmd.kd < 0.0f) ? 0.0f : cmd.kd;
  const float tau_out = kp * (cmd.p_des - q_out) + kd * (cmd.v_des - dq_out) + cmd.t_ff;
  const float iq = tau_out / (gear_ratio * kt_motor);
  if (!std::isfinite(iq)) {
    return 0.0f;
  }
  if (iq > current_limit_a) {
    return current_limit_a;
  }
  if (iq < -current_limit_a) {
    return -current_limit_a;
  }
  return iq;
}

// ---------------- MB1419 VBUS & NTC Transfer Functions ----------------

inline float compute_vbus_volts(float v_adc) {
  if (!std::isfinite(v_adc) || v_adc <= 0.0f) {
    return 0.0f;
  }
  return v_adc * VBUS_DIVIDER_GAIN;
}

inline float compute_ntc_temp_c(float v_adc) {
  if (!std::isfinite(v_adc)) {
    return 200.0f;  // Fail-safe hot
  }
  if (v_adc >= (NTC_VREF_V - 0.01f)) {
    return 200.0f;  // Shorted NTC or extreme overtemp
  }
  if (v_adc <= 0.01f) {
    return -50.0f;  // Open NTC / disconnected
  }
  const float r_ntc = NTC_R_PULLDOWN_OHMS * ((NTC_VREF_V / v_adc) - 1.0f);
  if (r_ntc <= 1.0f) {
    return 200.0f;
  }
  const float inv_t = (1.0f / NTC_T0_K) + (1.0f / NTC_BETA_K) * std::log(r_ntc / NTC_R25_OHMS);
  if (inv_t <= 0.0f) {
    return 200.0f;
  }
  return (1.0f / inv_t) - 273.15f;
}

// ---------------- Safety State Machine & Fault Supervisor ----------------

enum class ActuatorState : uint8_t {
  DISABLED = 0,
  CALIBRATING = 1,
  ARMED = 2,
  FAULT = 3,
};

enum FaultBits : uint8_t {
  FAULT_NONE = 0x00u,
  FAULT_VBUS_LOW = 1u << 0,
  FAULT_VBUS_HIGH = 1u << 1,
  FAULT_OVERTEMP = 1u << 2,
  FAULT_OVERCURRENT = 1u << 3,
  FAULT_WATCHDOG = 1u << 4,
  FAULT_ENCODER = 1u << 5,
  FAULT_FOC_INIT = 1u << 6,
};

static constexpr uint8_t NON_RECOVERABLE_FAULTS = FAULT_ENCODER | FAULT_FOC_INIT;

struct SafetyConfig {
  float vbus_min_v = 9.0f;
  float vbus_max_v = 27.5f;         // Below MB1419 D20 (SMM4F26A) 28.9V min breakdown
  float temp_max_c = 80.0f;         // Board NTC shutdown threshold
  float overcurrent_a = 15.0f;      // Instantaneous software phase/q-axis trip
  uint8_t overcurrent_samples = 5u; // Consecutive samples to reject switching spikes
  uint32_t watchdog_timeout_ms = 250u;
};

class SafetySupervisor {
 public:
  explicit SafetySupervisor(const SafetyConfig& cfg = SafetyConfig()) : cfg_(cfg) {}

  ActuatorState state() const { return state_; }
  uint8_t faults() const { return faults_; }
  bool isCalibrated() const { return calibrated_; }
  bool isWatchdogEnabled() const { return watchdog_enabled_; }
  const SafetyConfig& config() const { return cfg_; }
  void setConfig(const SafetyConfig& cfg) { cfg_ = cfg; }

  void latchFault(uint8_t fault_bit) {
    if (fault_bit == FAULT_NONE) {
      return;
    }
    faults_ |= fault_bit;
    state_ = ActuatorState::FAULT;
  }

  bool beginCalibration() {
    if (state_ != ActuatorState::DISABLED || faults_ != FAULT_NONE) {
      return false;
    }
    state_ = ActuatorState::CALIBRATING;
    return true;
  }

  void finishCalibration(bool ok) {
    if (state_ != ActuatorState::CALIBRATING) {
      return;
    }
    if (ok) {
      calibrated_ = true;
      state_ = ActuatorState::DISABLED;
    } else {
      calibrated_ = false;
      latchFault(FAULT_FOC_INIT);
    }
  }

  bool requestArm(uint32_t now_ms, float vbus_v, float temp_c, bool enable_watchdog) {
    if (!calibrated_ || state_ != ActuatorState::DISABLED || faults_ != FAULT_NONE) {
      return false;
    }
    if (!checkVbusAndTemp(vbus_v, temp_c)) {
      return false;
    }
    watchdog_enabled_ = enable_watchdog;
    last_cmd_ms_ = now_ms;
    oc_count_ = 0u;
    state_ = ActuatorState::ARMED;
    return true;
  }

  void requestDisarm() {
    if (state_ == ActuatorState::ARMED) {
      state_ = ActuatorState::DISABLED;
      watchdog_enabled_ = false;
      oc_count_ = 0u;
    }
  }

  void feedWatchdog(uint32_t now_ms) {
    last_cmd_ms_ = now_ms;
  }

  bool clearFaults(float vbus_v, float temp_c) {
    if ((faults_ & NON_RECOVERABLE_FAULTS) != 0u) {
      return false;
    }
    if (!std::isfinite(vbus_v) || vbus_v < cfg_.vbus_min_v || vbus_v > cfg_.vbus_max_v) {
      return false;
    }
    if (!std::isfinite(temp_c) || temp_c > cfg_.temp_max_c) {
      return false;
    }
    faults_ = FAULT_NONE;
    oc_count_ = 0u;
    watchdog_enabled_ = false;
    state_ = ActuatorState::DISABLED;
    return true;
  }

  ActuatorState update(uint32_t now_ms, float vbus_v, float temp_c, float abs_iq_a) {
    checkVbusAndTemp(vbus_v, temp_c);

    if (state_ == ActuatorState::ARMED) {
      if (!std::isfinite(abs_iq_a) || std::fabs(abs_iq_a) > cfg_.overcurrent_a) {
        if (oc_count_ < 255u) {
          ++oc_count_;
        }
        if (oc_count_ >= cfg_.overcurrent_samples) {
          latchFault(FAULT_OVERCURRENT);
        }
      } else {
        oc_count_ = 0u;
      }

      if (watchdog_enabled_ && (now_ms - last_cmd_ms_) > cfg_.watchdog_timeout_ms) {
        latchFault(FAULT_WATCHDOG);
      }
    } else {
      oc_count_ = 0u;
    }

    return state_;
  }

 private:
  bool checkVbusAndTemp(float vbus_v, float temp_c) {
    bool ok = true;
    if (!std::isfinite(vbus_v) || vbus_v < cfg_.vbus_min_v) {
      latchFault(FAULT_VBUS_LOW);
      ok = false;
    } else if (vbus_v > cfg_.vbus_max_v) {
      latchFault(FAULT_VBUS_HIGH);
      ok = false;
    }
    if (!std::isfinite(temp_c) || temp_c > cfg_.temp_max_c) {
      latchFault(FAULT_OVERTEMP);
      ok = false;
    }
    return ok;
  }

  SafetyConfig cfg_;
  ActuatorState state_ = ActuatorState::DISABLED;
  uint8_t faults_ = FAULT_NONE;
  bool calibrated_ = false;
  bool watchdog_enabled_ = false;
  uint32_t last_cmd_ms_ = 0u;
  uint8_t oc_count_ = 0u;
};

// ---------------- Diagnostic CAN Telemetry Frame (8 bytes, ID = 0x100 + node_id) ----------------

struct DiagTelemetry {
  ActuatorState state = ActuatorState::DISABLED;
  uint8_t fault_flags = FAULT_NONE;
  uint16_t vbus_mv = 0u;
  int16_t temp_dc = 0;   // Deci-degrees C (253 = 25.3 C)
  int16_t iq_ma = 0;     // Milliamps
};

inline void pack_diag_frame(const DiagTelemetry& d, uint8_t out[8]) {
  out[0] = static_cast<uint8_t>(d.state);
  out[1] = d.fault_flags;
  out[2] = static_cast<uint8_t>(d.vbus_mv & 0xFFu);
  out[3] = static_cast<uint8_t>((d.vbus_mv >> 8) & 0xFFu);
  const uint16_t t_u16 = static_cast<uint16_t>(d.temp_dc);
  out[4] = static_cast<uint8_t>(t_u16 & 0xFFu);
  out[5] = static_cast<uint8_t>((t_u16 >> 8) & 0xFFu);
  const uint16_t iq_u16 = static_cast<uint16_t>(d.iq_ma);
  out[6] = static_cast<uint8_t>(iq_u16 & 0xFFu);
  out[7] = static_cast<uint8_t>((iq_u16 >> 8) & 0xFFu);
}

inline DiagTelemetry unpack_diag_frame(const uint8_t data[8]) {
  DiagTelemetry d = {};
  d.state = static_cast<ActuatorState>(data[0]);
  d.fault_flags = data[1];
  d.vbus_mv = static_cast<uint16_t>(data[2] | (static_cast<uint16_t>(data[3]) << 8));
  d.temp_dc = static_cast<int16_t>(data[4] | (static_cast<uint16_t>(data[5]) << 8));
  d.iq_ma = static_cast<int16_t>(data[6] | (static_cast<uint16_t>(data[7]) << 8));
  return d;
}

// ---------------- Portable IEEE 802.3 CRC-32 & Flash Calibration Record ----------------

static constexpr uint32_t CALIBRATION_MAGIC = 0x51444431u;  // "QDD1"
static constexpr uint16_t CALIBRATION_VERSION = 1u;
static constexpr uint32_t CALIBRATION_RECORD_SIZE = 48u;    // 6 x 64-bit STM32G4 doublewords

/**
 * Standard IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320, init 0xFFFFFFFF,
 * final XOR 0xFFFFFFFF) — matches Python zlib.crc32(data) & 0xFFFFFFFF bit-for-bit.
 */
inline uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

struct CalibrationRecord {
  uint32_t magic = CALIBRATION_MAGIC;
  uint16_t version = CALIBRATION_VERSION;
  uint8_t node_id = 1u;
  int8_t sensor_direction = 1;       // +1 (CW) or -1 (CCW)
  float zero_electric_angle = 0.0f;  // [0, 2*pi] rad
  float gear_ratio = 6.5f;
  float current_limit_a = 4.0f;
  float vbus_min_v = 9.0f;
  float vbus_max_v = 27.5f;
  float temp_max_c = 80.0f;
  uint32_t crc32 = 0u;
};

namespace detail {

inline void write_u16_le(uint8_t* dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void write_u32_le(uint8_t* dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline void write_f32_le(uint8_t* dst, float f) {
  uint32_t u = 0u;
  std::memcpy(&u, &f, sizeof(u));
  write_u32_le(dst, u);
}

inline uint16_t read_u16_le(const uint8_t* src) {
  return static_cast<uint16_t>(src[0] | (static_cast<uint16_t>(src[1]) << 8));
}

inline uint32_t read_u32_le(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

inline float read_f32_le(const uint8_t* src) {
  const uint32_t u = read_u32_le(src);
  float f = 0.0f;
  std::memcpy(&f, &u, sizeof(f));
  return f;
}

}  // namespace detail

inline void serialize_calibration(const CalibrationRecord& rec, uint8_t out[CALIBRATION_RECORD_SIZE]) {
  std::memset(out, 0, CALIBRATION_RECORD_SIZE);
  detail::write_u32_le(out + 0, CALIBRATION_MAGIC);
  detail::write_u16_le(out + 4, CALIBRATION_VERSION);
  out[6] = rec.node_id;
  out[7] = static_cast<uint8_t>(rec.sensor_direction);
  detail::write_f32_le(out + 8, rec.zero_electric_angle);
  detail::write_f32_le(out + 12, rec.gear_ratio);
  detail::write_f32_le(out + 16, rec.current_limit_a);
  detail::write_f32_le(out + 20, rec.vbus_min_v);
  detail::write_f32_le(out + 24, rec.vbus_max_v);
  detail::write_f32_le(out + 28, rec.temp_max_c);
  // Bytes 32..43 reserved (zero-initialized)
  const uint32_t computed_crc = crc32(out, 44u);
  detail::write_u32_le(out + 44, computed_crc);
}

inline bool deserialize_calibration(const uint8_t in[CALIBRATION_RECORD_SIZE], CalibrationRecord& out) {
  const uint32_t magic = detail::read_u32_le(in + 0);
  const uint16_t version = detail::read_u16_le(in + 4);
  if (magic != CALIBRATION_MAGIC || version != CALIBRATION_VERSION) {
    return false;
  }

  const uint32_t stored_crc = detail::read_u32_le(in + 44);
  const uint32_t computed_crc = crc32(in, 44u);
  if (stored_crc != computed_crc) {
    return false;
  }

  CalibrationRecord rec = {};
  rec.magic = magic;
  rec.version = version;
  rec.node_id = in[6];
  rec.sensor_direction = static_cast<int8_t>(in[7]);
  rec.zero_electric_angle = detail::read_f32_le(in + 8);
  rec.gear_ratio = detail::read_f32_le(in + 12);
  rec.current_limit_a = detail::read_f32_le(in + 16);
  rec.vbus_min_v = detail::read_f32_le(in + 20);
  rec.vbus_max_v = detail::read_f32_le(in + 24);
  rec.temp_max_c = detail::read_f32_le(in + 28);
  rec.crc32 = stored_crc;

  if (rec.node_id < 1u || rec.node_id > 127u) {
    return false;
  }
  if (rec.sensor_direction != 1 && rec.sensor_direction != -1) {
    return false;
  }
  if (!std::isfinite(rec.zero_electric_angle) ||
      rec.zero_electric_angle < 0.0f || rec.zero_electric_angle > 6.2832f) {
    return false;
  }
  if (!std::isfinite(rec.gear_ratio) || rec.gear_ratio <= 0.0f || rec.gear_ratio > 500.0f) {
    return false;
  }
  if (!std::isfinite(rec.current_limit_a) || rec.current_limit_a <= 0.0f || rec.current_limit_a > 40.0f) {
    return false;
  }
  if (!std::isfinite(rec.vbus_min_v) || !std::isfinite(rec.vbus_max_v) ||
      rec.vbus_min_v < 5.0f || rec.vbus_max_v <= rec.vbus_min_v || rec.vbus_max_v > 32.0f) {
    return false;
  }
  if (!std::isfinite(rec.temp_max_c) || rec.temp_max_c < 30.0f || rec.temp_max_c > 125.0f) {
    return false;
  }

  out = rec;
  return true;
}

}  // namespace qdd
