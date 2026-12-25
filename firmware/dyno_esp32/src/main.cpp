/**
 * QDD-5010 Phase 2 Bench Dynamometer Controller — ESP32 DevKit
 *
 * Synchronized 80 Hz instrumentation controller combining:
 *   - HX711 24-bit ADC + 10 kg load cell on 100 mm torque arm (GPIO 32 DOUT, GPIO 33 SCK)
 *   - Output-side MT6701 14-bit magnetic encoder over I2C @ 400 kHz (GPIO 21 SDA, GPIO 22 SCL)
 *   - Native ESP32 TWAI 1 Mbps Classic CAN via SN65HVD230 (GPIO 5 TX, GPIO 4 RX)
 *     sharing exact MIT Cheetah codec from ../qdd_5010/include/mit_protocol.hpp
 *
 * Streams standardized CSV telemetry lines directly compatible with:
 *   firmware/qdd_5010/host/generate_datasheet.py
 *
 * Serial Commands (115200 baud):
 *   T          -> Tare HX711 load cell at zero load
 *   C<kg>      -> Calibrate HX711 with known hanging mass (e.g. C1.000)
 *   Z          -> Zero both QDD-5010 motor encoder and output MT6701 angle
 *   R          -> Run automated 4-phase dyno characterization sweep (CSV output)
 *   L          -> Toggle live 80 Hz CSV monitoring stream
 *   S          -> Emergency stop / send MIT EXIT_MOTOR_MODE (0xFF..FD)
 */

#include <Arduino.h>
#include <HX711.h>
#include <Wire.h>
#include <driver/twai.h>
#include <cmath>
#include <cstdint>

#include "dyno_math.hpp"
#include "mit_protocol.hpp"

#ifndef DYNO_TARGET_NODE_ID
#define DYNO_TARGET_NODE_ID 1
#endif

#ifndef DYNO_MASTER_CAN_ID
#define DYNO_MASTER_CAN_ID 0
#endif

#ifndef DYNO_GEAR_RATIO_X10
#define DYNO_GEAR_RATIO_X10 65
#endif

// ---------------- ESP32 Pinout ----------------
static constexpr int PIN_HX711_DOUT = 32;
static constexpr int PIN_HX711_SCK = 33;
static constexpr int PIN_I2C_SDA = 21;
static constexpr int PIN_I2C_SCL = 22;
static constexpr gpio_num_t PIN_CAN_TX = GPIO_NUM_5;
static constexpr gpio_num_t PIN_CAN_RX = GPIO_NUM_4;

// ---------------- MT6701 I2C Constants ----------------
static constexpr uint8_t MT6701_I2C_ADDR = 0x06u;
static constexpr uint8_t MT6701_REG_ANGLE_HI = 0x03u;
static constexpr float TWO_PI_F = 6.28318530718f;
static constexpr float GEAR_RATIO = static_cast<float>(DYNO_GEAR_RATIO_X10) / 10.0f;
static constexpr float KT_MOTOR = 8.27f / 360.0f;

// ---------------- Dyno State ----------------
static HX711 hx711;
static dyno::Hx711Scale torque_scale(0, 42800.0f, dyno::DEFAULT_ARM_LENGTH_M, dyno::DEFAULT_OVERLOAD_FORCE_N);
static dyno::BacklashEstimator backlash_est;

static bool twai_ready = false;
static bool live_stream = false;
static bool sweep_active = false;
static uint32_t sweep_start_ms = 0u;
static uint32_t last_sample_us = 0u;
static constexpr uint32_t SAMPLE_PERIOD_US = 12500u;  // 80 Hz (matches HX711 80 SPS)

// Multi-turn unwrapped MT6701 output encoder tracking
static float out_prev_wrapped_rad = 0.0f;
static float out_unwrapped_rad = 0.0f;
static float out_zero_offset_rad = 0.0f;
static bool out_encoder_seeded = false;

// Latest CAN telemetry received from QDD-5010
static qdd::MitFeedback latest_fb = {};
static qdd::DiagTelemetry latest_diag = {};
static float latest_vbus_v = 24.0f;
static float latest_temp_c = 25.0f;
static float latest_iq_a = 0.0f;
static int32_t latest_hx711_raw = 0;

static char serial_line[64] = {};
static size_t serial_pos = 0u;

// ---------------- MT6701 I2C Reader ----------------

static bool readMt6701WrappedRad(float& out_rad) {
  Wire.beginTransmission(MT6701_I2C_ADDR);
  Wire.write(MT6701_REG_ANGLE_HI);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(static_cast<int>(MT6701_I2C_ADDR), 2) != 2) {
    return false;
  }
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  const uint16_t raw14 = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 6) | (lo >> 2));
  out_rad = (static_cast<float>(raw14) / 16384.0f) * TWO_PI_F;
  return true;
}

static float updateOutputEncoderRad() {
  float wrapped = 0.0f;
  if (!readMt6701WrappedRad(wrapped)) {
    return out_unwrapped_rad - out_zero_offset_rad;
  }
  if (!out_encoder_seeded) {
    out_prev_wrapped_rad = wrapped;
    out_unwrapped_rad = wrapped;
    out_zero_offset_rad = wrapped;
    out_encoder_seeded = true;
    return 0.0f;
  }
  float delta = wrapped - out_prev_wrapped_rad;
  if (delta > 3.14159265f) {
    delta -= TWO_PI_F;
  } else if (delta < -3.14159265f) {
    delta += TWO_PI_F;
  }
  out_prev_wrapped_rad = wrapped;
  out_unwrapped_rad += delta;
  return out_unwrapped_rad - out_zero_offset_rad;
}

// ---------------- ESP32 Native TWAI (1 Mbps Classic CAN) ----------------

static bool initTwaiCan() {
  twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CAN_TX, PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) != ESP_OK) {
    return false;
  }
  if (twai_start() != ESP_OK) {
    return false;
  }
  return true;
}

static bool sendCanFrame8(uint32_t std_id, const uint8_t data[8]) {
  if (!twai_ready) {
    return false;
  }
  twai_message_t msg = {};
  msg.identifier = std_id & 0x7FFu;
  msg.extd = 0;
  msg.rtr = 0;
  msg.data_length_code = 8u;
  for (int i = 0; i < 8; ++i) {
    msg.data[i] = data[i];
  }
  return twai_transmit(&msg, pdMS_TO_TICKS(5)) == ESP_OK;
}

static void drainCanRx() {
  if (!twai_ready) {
    return;
  }
  twai_message_t rx = {};
  const uint32_t diag_id = 0x100u + static_cast<uint32_t>(DYNO_TARGET_NODE_ID);
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.extd != 0 || rx.rtr != 0) {
      continue;
    }
    if (rx.identifier == static_cast<uint32_t>(DYNO_MASTER_CAN_ID) &&
        rx.data_length_code == 6u &&
        rx.data[0] == static_cast<uint8_t>(DYNO_TARGET_NODE_ID)) {
      latest_fb = qdd::unpack_mit_feedback(rx.data);
    } else if (rx.identifier == diag_id && rx.data_length_code == 8u) {
      latest_diag = qdd::unpack_diag_frame(rx.data);
      latest_vbus_v = static_cast<float>(latest_diag.vbus_mv) / 1000.0f;
      latest_temp_c = static_cast<float>(latest_diag.temp_dc) / 10.0f;
      latest_iq_a = static_cast<float>(latest_diag.iq_ma) / 1000.0f;
    }
  }
}

static void sendSpecialCmd(qdd::MitSpecialCmd special) {
  uint8_t buf[8] = {};
  qdd::pack_special_frame(special, buf);
  sendCanFrame8(DYNO_TARGET_NODE_ID, buf);
}

static void sendImpedanceCmd(const qdd::MitCommand& cmd) {
  uint8_t buf[8] = {};
  qdd::pack_mit_command(cmd, buf);
  sendCanFrame8(DYNO_TARGET_NODE_ID, buf);
}

// ---------------- CSV Telemetry Output ----------------

static void printCsvHeader() {
  Serial.println("time_s,phase,q_des_rad,q_motor_out_rad,q_out_rad,dq_out_rad_s,iq_a,tau_cmd_nm,tau_meas_nm,vbus_v,temp_c");
}

static void printCsvRow(float time_s,
                        const char* phase,
                        const qdd::MitCommand& cmd,
                        float q_out_rad,
                        float tau_cell_nm) {
  const float iq_est =
      (latest_diag.vbus_mv > 0u) ? latest_iq_a : (latest_fb.t_meas / (GEAR_RATIO * KT_MOTOR));
  const float tau_cmd =
      cmd.kp * (cmd.p_des - latest_fb.p_meas) + cmd.kd * (cmd.v_des - latest_fb.v_meas) + cmd.t_ff;

  Serial.printf("%.6f,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.3f\n",
                time_s,
                phase,
                cmd.p_des,
                latest_fb.p_meas,
                q_out_rad,
                latest_fb.v_meas,
                iq_est,
                tau_cmd,
                tau_cell_nm,
                latest_vbus_v,
                latest_temp_c);
}

// ---------------- Serial Command Handler ----------------

static void handleCommand(const char* line) {
  if (line[0] == '\0') {
    return;
  }
  const char c = line[0];
  if (c == 'T' || c == 't') {
    int64_t sum = 0;
    for (int i = 0; i < 16; ++i) {
      while (!hx711.is_ready()) {
        delay(1);
      }
      sum += hx711.read();
    }
    torque_scale.setTare(static_cast<int32_t>(sum / 16));
    Serial.printf("# Tared HX711 offset=%ld\n", static_cast<long>(torque_scale.tareOffset()));
  } else if (c == 'C' || c == 'c') {
    const float mass_kg = static_cast<float>(atof(line + 1));
    int64_t sum = 0;
    for (int i = 0; i < 16; ++i) {
      while (!hx711.is_ready()) {
        delay(1);
      }
      sum += hx711.read();
    }
    const int32_t avg_raw = static_cast<int32_t>(sum / 16);
    if (torque_scale.calibrateWithKnownMassKg(avg_raw, mass_kg)) {
      Serial.printf("# Calibrated HX711: %.2f counts/N (mass=%.3f kg, arm=%.3f m)\n",
                    torque_scale.countsPerNewton(),
                    mass_kg,
                    torque_scale.armLengthM());
    } else {
      Serial.println("# ERROR: Invalid calibration mass or zero load delta.");
    }
  } else if (c == 'Z' || c == 'z') {
    out_zero_offset_rad = out_unwrapped_rad;
    backlash_est.reset();
    sendSpecialCmd(qdd::MitSpecialCmd::ZeroSensor);
    Serial.println("# Zeroed output MT6701 and sent MIT ZERO_SENSOR.");
  } else if (c == 'R' || c == 'r') {
    out_zero_offset_rad = out_unwrapped_rad;
    backlash_est.reset();
    sendSpecialCmd(qdd::MitSpecialCmd::ZeroSensor);
    delay(20);
    sendSpecialCmd(qdd::MitSpecialCmd::EnterMotorMode);
    sweep_active = true;
    live_stream = false;
    sweep_start_ms = millis();
    printCsvHeader();
  } else if (c == 'L' || c == 'l') {
    live_stream = !live_stream;
    if (live_stream) {
      printCsvHeader();
    }
  } else if (c == 'S' || c == 's') {
    sweep_active = false;
    live_stream = false;
    sendSpecialCmd(qdd::MitSpecialCmd::ExitMotorMode);
    Serial.println("# STOPPED: Sent MIT EXIT_MOTOR_MODE (0xFF..FD).");
  }
}

static void pollSerial() {
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      serial_line[serial_pos] = '\0';
      handleCommand(serial_line);
      serial_pos = 0u;
    } else if (serial_pos + 1u < sizeof(serial_line)) {
      serial_line[serial_pos++] = ch;
    }
  }
}

// ---------------- Arduino Entry Points ----------------

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("# === QDD-5010 Phase 2 Bench Dynamometer (ESP32) ===");

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000u);

  hx711.begin(PIN_HX711_DOUT, PIN_HX711_SCK);
  twai_ready = initTwaiCan();

  Serial.printf("# TWAI 1 Mbps CAN: %s (TX=GPIO%d, RX=GPIO%d, target_id=%d)\n",
                twai_ready ? "READY" : "FAILED",
                static_cast<int>(PIN_CAN_TX),
                static_cast<int>(PIN_CAN_RX),
                DYNO_TARGET_NODE_ID);
  Serial.println("# Commands: T (tare), C<kg> (calibrate), Z (zero), R (run sweep), L (live CSV), S (stop)");
}

void loop() {
  pollSerial();
  drainCanRx();

  if (hx711.is_ready()) {
    latest_hx711_raw = hx711.read();
  }

  const uint32_t now_us = micros();
  if ((now_us - last_sample_us) < SAMPLE_PERIOD_US) {
    return;
  }
  last_sample_us = now_us;

  const float q_out_rad = updateOutputEncoderRad();
  const dyno::TorqueReading tr = torque_scale.read(latest_hx711_raw);

  // Hardware overload guard (> 9.5 kgf = 93.2 N on 10 kg load cell -> immediate E-stop!)
  if (tr.overload && (sweep_active || live_stream)) {
    sweep_active = false;
    sendSpecialCmd(qdd::MitSpecialCmd::ExitMotorMode);
    Serial.printf("# FAULT: LOAD CELL OVERLOAD (%.2f N > %.1f N) -> EXIT_MOTOR_MODE!\n",
                  tr.force_n,
                  torque_scale.overloadForceN());
    return;
  }

  if (sweep_active) {
    const float t_s = static_cast<float>(millis() - sweep_start_ms) / 1000.0f;
    qdd::MitCommand cmd = {};
    const char* phase = "kt_ramp";

    if (t_s < 2.0f) {
      // Phase 1: Torque-current ramp (-1.5 -> +1.5 N*m)
      phase = "kt_ramp";
      cmd.t_ff = -1.5f + 1.5f * t_s;
      cmd.kd = 0.05f;
    } else if (t_s < 5.0f) {
      // Phase 2: Backlash hysteresis cycle (sinusoidal torque reversal)
      phase = "backlash";
      const float u = (t_s - 2.0f) / 3.0f;
      cmd.t_ff = 1.2f * sinf(TWO_PI_F * u);
      cmd.kd = 0.15f;
      backlash_est.addSample(latest_fb.p_meas * GEAR_RATIO, GEAR_RATIO, q_out_rad);
    } else if (t_s < 6.5f) {
      // Phase 3: Closed-loop step response (0 -> 0.5 rad)
      phase = "step";
      cmd.p_des = (t_s >= 5.25f) ? 0.5f : 0.0f;
      cmd.kp = 10.0f;
      cmd.kd = 0.30f;
    } else if (t_s < 11.5f) {
      // Phase 4: Sustained thermal load hold
      phase = "thermal";
      cmd.t_ff = 1.2f;
      cmd.kd = 0.10f;
    } else {
      sweep_active = false;
      sendSpecialCmd(qdd::MitSpecialCmd::ExitMotorMode);
      Serial.printf("# Sweep complete. Estimated backlash = %.2f arcmin (%.3f deg)\n",
                    backlash_est.backlashArcmin(),
                    backlash_est.backlashDeg());
      return;
    }

    sendImpedanceCmd(cmd);
    drainCanRx();
    printCsvRow(t_s, phase, cmd, q_out_rad, tr.torque_nm);
  } else if (live_stream) {
    const qdd::MitCommand zero_cmd = {};
    printCsvRow(static_cast<float>(millis()) / 1000.0f, "live", zero_cmd, q_out_rad, tr.torque_nm);
  }
}
