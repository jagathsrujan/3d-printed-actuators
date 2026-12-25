/**
 * QDD-5010 Production Firmware — ST B-G431B-ESC1 + 5010 360KV + MT6701 (ABZ)
 *
 * Hardware Mapping (verified against ST MB1419 Rev B-01 Schematic & UM2516 Rev 4):
 *   - 6-PWM Inverter (TIM1): A_PHASE_UH..A_PHASE_WL (STL180N6F7 40A MOSFETs)
 *   - 3-Shunt Lowside Current Sense: 3 mOhm shunts, internal OPAMP gain -64/7
 *   - MT6701 Encoder (1024 PPR ABZ -> 4096 CPR) on J8 solder pads:
 *       J8.1 A+/H1 -> PB6 (TIM4_CH1, AF2, ICFilter=6)
 *       J8.2 B+/H2 -> PB7 (TIM4_CH2, AF2, ICFilter=6)
 *       J8.3 Z+/H3 -> PB8 (EXTI rising-edge Z-index capture & pulse counter)
 *       J8.4 -> 5V_ESC, J8.5 -> GND
 *   - Onboard CAN Transceiver (TCAN330DCNT U2 + AS11P2TLRQ U1):
 *       PA11 (CAN_RX), PB9 (CAN_TX), PC11 (A_CAN_SHDN), PC14 (A_CAN_TERM)
 *   - Persistent Flash Calibration Store: STM32G431CB Bank 1 Page 63 (0x0801F800)
 *   - DMA-sampled Analog Monitors (via _readADCVoltageLowSide, NEVER analogRead):
 *       PA0  (A_VBUS):        169k / 18k divider (gain 187/18 = 10.3889 V/V)
 *       PB14 (A_TEMPERATURE): +3.3V -- [10k NTC B=3455K] -- PB14 -- [4.7k] -- GND
 *   - Serial Console: USART2 (PB3 TX / PB4 RX) via ST-LINK/V2-1 VCP @ 115200 baud
 *
 * Gearbox:
 *   QDD-5010 zero-undercut planetary (12T sun / 27T planets / 66T ring, m=1.25 mm)
 *   GEAR_RATIO = 1 + 66/12 = 6.5:1
 */

#include <Arduino.h>
#include <SimpleFOC.h>
#include <cmath>
#include <cstdint>

#include "b_g431_fdcan.hpp"
#include "b_g431_flash_cfg.hpp"
#include "b_g431_tim4_encoder.hpp"
#include "mit_protocol.hpp"

#ifndef QDD_CAN_NODE_ID
#define QDD_CAN_NODE_ID 1
#endif

#ifndef QDD_CAN_MASTER_ID
#define QDD_CAN_MASTER_ID 0
#endif

#ifndef QDD_CAN_ENABLE_TERM
#define QDD_CAN_ENABLE_TERM 1
#endif

// ---------------- Actuator Hardware Constants ----------------
static constexpr int MOTOR_POLE_PAIRS = 7;          // 5010 360KV is 12N14P -> 7 pole pairs
static constexpr float MOTOR_KV = 360.0f;           // RPM/V
static constexpr float KT_MOTOR = 8.27f / MOTOR_KV; // ~0.02297 N*m/A (amplitude-invariant FOC)
static constexpr float GEAR_RATIO = 6.5f;           // QDD-5010 planetary (12T/27T/66T m=1.25)

static constexpr float INITIAL_SUPPLY_VOLTAGE_V = 12.0f; // Updated dynamically from A_VBUS DMA
static constexpr float VOLTAGE_LIMIT_V = 4.0f;           // Safe initial bring-up ceiling
static constexpr float CURRENT_LIMIT_A = 4.0f;           // Raise gradually up to 15-20A with cooling
static constexpr uint32_t MT6701_ABZ_PPR = 1024u;        // 1024 PPR -> 4096 CPR on TIM4
static constexpr uint32_t TIM4_IC_FILTER = 6u;           // Hardware glitch filter (~140 ns)

// ---------------- SimpleFOC & Peripheral Objects ----------------
BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver6PWM driver(A_PHASE_UH, A_PHASE_UL, A_PHASE_VH, A_PHASE_VL, A_PHASE_WH, A_PHASE_WL);
LowsideCurrentSense current_sense(0.003f, -64.0f / 7.0f, A_OP1_OUT, A_OP2_OUT, A_OP3_OUT);
B_G431_TIM4_Encoder encoder(MT6701_ABZ_PPR, TIM4_IC_FILTER);
B_G431_FDCAN can_bus;

// ---------------- Runtime Config (Defaults or Loaded from Flash Page 63) ----------------
static uint8_t active_node_id = static_cast<uint8_t>(QDD_CAN_NODE_ID);
static float active_gear_ratio = GEAR_RATIO;
static float active_current_limit_a = CURRENT_LIMIT_A;
static bool cal_loaded_from_flash = false;

static qdd::SafetyConfig makeSafetyConfig(float current_limit_a,
                                          float vbus_min_v = 9.0f,
                                          float vbus_max_v = 27.5f,
                                          float temp_max_c = 80.0f) {
  qdd::SafetyConfig cfg = {};
  cfg.vbus_min_v = vbus_min_v;
  cfg.vbus_max_v = vbus_max_v;
  cfg.temp_max_c = temp_max_c;
  cfg.overcurrent_a = (current_limit_a * 1.5f < 25.0f) ? (current_limit_a * 1.5f) : 25.0f;
  cfg.overcurrent_samples = 5u;
  cfg.watchdog_timeout_ms = 250u;
  return cfg;
}

static qdd::SafetySupervisor safety(makeSafetyConfig(CURRENT_LIMIT_A));
static qdd::MitCommand mit_cmd = {};
static float q_zero_offset = 0.0f;
static float vbus_filtered_v = 0.0f;
static float temp_filtered_c = 25.0f;
static bool current_sense_ready = false;

static uint32_t last_safety_ms = 0u;
static uint32_t last_diag_ms = 0u;
static qdd::ActuatorState prev_reported_state = qdd::ActuatorState::DISABLED;
static uint8_t prev_reported_faults = qdd::FAULT_NONE;

// ---------------- Helper Functions ----------------

static const char* stateName(qdd::ActuatorState s) {
  switch (s) {
    case qdd::ActuatorState::DISABLED:
      return "DISABLED";
    case qdd::ActuatorState::CALIBRATING:
      return "CALIBRATING";
    case qdd::ActuatorState::ARMED:
      return "ARMED";
    case qdd::ActuatorState::FAULT:
      return "FAULT";
    default:
      return "UNKNOWN";
  }
}

static void enforceMotorBridgeState() {
  if (safety.state() == qdd::ActuatorState::ARMED) {
    if (motor.enabled == 0) {
      motor.enable();
    }
  } else {
    if (motor.enabled != 0) {
      motor.target = 0.0f;
      motor.disable();
    }
  }
}

static void sampleSensorsFromDma(bool seed) {
  if (!current_sense_ready || current_sense.params == nullptr) {
    return;
  }
  const float vbus_adc = _readADCVoltageLowSide(A_VBUS, current_sense.params);
  const float temp_adc = _readADCVoltageLowSide(A_TEMPERATURE, current_sense.params);
  const float vbus_v = qdd::compute_vbus_volts(vbus_adc);
  const float temp_c = qdd::compute_ntc_temp_c(temp_adc);

  if (seed) {
    vbus_filtered_v = vbus_v;
    temp_filtered_c = temp_c;
  } else {
    vbus_filtered_v = 0.90f * vbus_filtered_v + 0.10f * vbus_v;
    temp_filtered_c = 0.90f * temp_filtered_c + 0.10f * temp_c;
  }

  // Keep driver supply scaling synced to measured DC bus voltage within safe bounds
  if (vbus_filtered_v >= 9.0f && vbus_filtered_v <= 28.0f) {
    driver.voltage_power_supply = vbus_filtered_v;
  }
}

static void sendMitCanReply() {
  const float q_out = (motor.shaftAngle() / active_gear_ratio) - q_zero_offset;
  const float dq_out = motor.shaftVelocity() / active_gear_ratio;
  const float tau_meas = motor.current.q * KT_MOTOR * active_gear_ratio;

  qdd::MitFeedback fb = {};
  fb.node_id = active_node_id;
  fb.p_meas = q_out;
  fb.v_meas = dq_out;
  fb.t_meas = tau_meas;

  uint8_t payload[6] = {};
  qdd::pack_mit_feedback(fb, payload);
  can_bus.sendMitFeedback(payload);
}

static void sendDiagCanFrame() {
  qdd::DiagTelemetry d = {};
  d.state = safety.state();
  d.fault_flags = safety.faults();
  const float vbus_clamped =
      (vbus_filtered_v < 0.0f) ? 0.0f : (vbus_filtered_v > 65.0f ? 65.0f : vbus_filtered_v);
  d.vbus_mv = static_cast<uint16_t>(vbus_clamped * 1000.0f + 0.5f);
  const float temp_clamped =
      (temp_filtered_c < -50.0f) ? -50.0f : (temp_filtered_c > 200.0f ? 200.0f : temp_filtered_c);
  d.temp_dc = static_cast<int16_t>(temp_clamped * 10.0f);
  const float iq_clamped =
      (motor.current.q < -32.0f) ? -32.0f : (motor.current.q > 32.0f ? 32.0f : motor.current.q);
  d.iq_ma = static_cast<int16_t>(iq_clamped * 1000.0f);

  uint8_t payload[8] = {};
  qdd::pack_diag_frame(d, payload);
  can_bus.sendDiagnosticFrame(payload);
}

static void updateStatusLed(uint32_t now_ms) {
  bool led_on = false;
  switch (safety.state()) {
    case qdd::ActuatorState::DISABLED:
      led_on = (now_ms % 1000u) < 100u;
      break;
    case qdd::ActuatorState::CALIBRATING:
      led_on = ((now_ms / 50u) % 2u) == 0u;
      break;
    case qdd::ActuatorState::ARMED:
      led_on = true;
      break;
    case qdd::ActuatorState::FAULT: {
      const uint32_t phase = now_ms % 1000u;
      led_on = (phase < 100u) || (phase >= 200u && phase < 300u);
      break;
    }
  }
  // MB1419 Sheet 4: D4 (LED_RED) on PC6 is active-high via R28 (510 Ohm) to GND
  digitalWrite(LED_BUILTIN, led_on ? HIGH : LOW);
}

// ---------------- Serial Commander (115200 baud via ST-LINK VCP) ----------------
// Commands:
//   E1 / E0  -> Arm (bench mode, watchdog off) / Disarm (Hi-Z)
//   C        -> Clear recoverable faults (if VBUS & NTC are healthy)
//   P<rad>   -> Set desired output position p_des [rad]
//   V<rad/s> -> Set desired output velocity v_des [rad/s]
//   K<val>   -> Set virtual spring Kp [N*m/rad]
//   D<val>   -> Set virtual damping Kd [N*m*s/rad]
//   F<Nm>    -> Set feedforward torque t_ff [N*m]
//   Z        -> Zero output angle at current position
//   W        -> Write (save) FOC calibration to STM32G4 Flash Page 63 (CRC32)
//   R        -> Reset (erase) saved Flash calibration (reboot to re-align)
//   S        -> Print live status (state, faults, VBUS, NTC, q, dq, Iq, Z-index)
Commander commander(Serial);

static void printStatus() {
  const float q_out = (motor.shaftAngle() / active_gear_ratio) - q_zero_offset;
  const float dq_out = motor.shaftVelocity() / active_gear_ratio;
  Serial.print("STATE=");
  Serial.print(stateName(safety.state()));
  Serial.print(" FAULTS=0x");
  Serial.print(safety.faults(), HEX);
  Serial.print(" VBUS=");
  Serial.print(vbus_filtered_v, 2);
  Serial.print("V TEMP=");
  Serial.print(temp_filtered_c, 1);
  Serial.print("C Q=");
  Serial.print(q_out, 3);
  Serial.print("rad DQ=");
  Serial.print(dq_out, 2);
  Serial.print("rad/s IQ=");
  Serial.print(motor.current.q, 2);
  Serial.print("A IDX=");
  Serial.print(encoder.getIndexCount());
  Serial.print("@");
  Serial.print(encoder.getLastIndexRawCount());
  Serial.print(" CAL=");
  Serial.println(cal_loaded_from_flash ? "FLASH" : "RAM");
}

void onEnable(char* cmd) {
  const bool want_arm = (atoi(cmd) != 0);
  if (want_arm) {
    if (safety.requestArm(millis(), vbus_filtered_v, temp_filtered_c, false)) {
      mit_cmd.p_des = (motor.shaftAngle() / active_gear_ratio) - q_zero_offset;
      mit_cmd.v_des = 0.0f;
      mit_cmd.t_ff = 0.0f;
      if (mit_cmd.kp == 0.0f && mit_cmd.kd == 0.0f) {
        mit_cmd.kp = 1.5f;
        mit_cmd.kd = 0.08f;
      }
      enforceMotorBridgeState();
      Serial.println("ARMED (Serial bench mode)");
    } else {
      Serial.print("ARM REJECTED: state=");
      Serial.print(stateName(safety.state()));
      Serial.print(" faults=0x");
      Serial.println(safety.faults(), HEX);
    }
  } else {
    safety.requestDisarm();
    enforceMotorBridgeState();
    Serial.println("DISABLED (Hi-Z)");
  }
}

void onClearFaults(char* /*cmd*/) {
  if (safety.clearFaults(vbus_filtered_v, temp_filtered_c)) {
    Serial.println("Faults cleared -> DISABLED");
  } else {
    Serial.print("Cannot clear faults: faults=0x");
    Serial.print(safety.faults(), HEX);
    Serial.print(" VBUS=");
    Serial.print(vbus_filtered_v, 2);
    Serial.print("V TEMP=");
    Serial.print(temp_filtered_c, 1);
    Serial.println("C");
  }
}

void onSaveFlash(char* /*cmd*/) {
  if (!safety.isCalibrated()) {
    Serial.println("ERROR: Cannot save — motor is not calibrated.");
    return;
  }
  // Always put MOSFET bridge Hi-Z before erasing/programming single-bank Flash
  safety.requestDisarm();
  enforceMotorBridgeState();

  qdd::CalibrationRecord rec = {};
  rec.node_id = active_node_id;
  rec.sensor_direction = (motor.sensor_direction == Direction::CCW) ? -1 : 1;
  rec.zero_electric_angle = motor.zero_electric_angle;
  rec.gear_ratio = active_gear_ratio;
  rec.current_limit_a = active_current_limit_a;
  rec.vbus_min_v = safety.config().vbus_min_v;
  rec.vbus_max_v = safety.config().vbus_max_v;
  rec.temp_max_c = safety.config().temp_max_c;

  if (qdd_flash::saveCalibration(rec)) {
    cal_loaded_from_flash = true;
    qdd::CalibrationRecord verify = {};
    qdd_flash::loadCalibration(verify);
    Serial.print("Saved calibration to Flash Page 63 (0x0801F800), CRC32=0x");
    Serial.println(verify.crc32, HEX);
  } else {
    Serial.println("ERROR: Flash calibration save failed!");
  }
}

void onResetFlash(char* /*cmd*/) {
  safety.requestDisarm();
  enforceMotorBridgeState();
  if (qdd_flash::eraseCalibration()) {
    cal_loaded_from_flash = false;
    Serial.println("Erased Flash calibration (Page 63). Reboot to run FOC alignment.");
  } else {
    Serial.println("ERROR: Flash page erase failed!");
  }
}

void onPos(char* cmd) { commander.scalar(&mit_cmd.p_des, cmd); }
void onVel(char* cmd) { commander.scalar(&mit_cmd.v_des, cmd); }
void onKp(char* cmd) { commander.scalar(&mit_cmd.kp, cmd); }
void onKd(char* cmd) { commander.scalar(&mit_cmd.kd, cmd); }
void onTauFF(char* cmd) { commander.scalar(&mit_cmd.t_ff, cmd); }
void onZero(char* /*cmd*/) {
  q_zero_offset = motor.shaftAngle() / active_gear_ratio;
  mit_cmd.p_des = 0.0f;
  Serial.println("Zeroed output shaft angle.");
}
void onStatus(char* /*cmd*/) { printStatus(); }

// ---------------- CAN Frame Dispatch ----------------

static void pollAndHandleCan(uint32_t now_ms) {
  uint8_t rx_buf[8] = {};
  while (can_bus.pollRx(rx_buf)) {
    const qdd::MitDecodedRx decoded = qdd::decode_mit_rx_frame(rx_buf);
    if (decoded.kind == qdd::MitRxKind::Special) {
      switch (decoded.special) {
        case qdd::MitSpecialCmd::EnterMotorMode:
          if (safety.requestArm(now_ms, vbus_filtered_v, temp_filtered_c, true)) {
            mit_cmd.p_des = (motor.shaftAngle() / active_gear_ratio) - q_zero_offset;
            mit_cmd.v_des = 0.0f;
            mit_cmd.kp = 0.0f;
            mit_cmd.kd = 0.0f;
            mit_cmd.t_ff = 0.0f;
            enforceMotorBridgeState();
          }
          sendMitCanReply();
          break;
        case qdd::MitSpecialCmd::ExitMotorMode:
          safety.requestDisarm();
          if (safety.state() == qdd::ActuatorState::FAULT) {
            safety.clearFaults(vbus_filtered_v, temp_filtered_c);
          }
          enforceMotorBridgeState();
          sendMitCanReply();
          break;
        case qdd::MitSpecialCmd::ZeroSensor:
          q_zero_offset = motor.shaftAngle() / active_gear_ratio;
          mit_cmd.p_des = 0.0f;
          sendMitCanReply();
          break;
        default:
          break;
      }
    } else if (decoded.kind == qdd::MitRxKind::Impedance) {
      mit_cmd = decoded.cmd;
      safety.feedWatchdog(now_ms);
      sendMitCanReply();
    }
  }
}

// ---------------- Arduino Entry Points ----------------

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);
  delay(300);
  Serial.println("\n=== QDD-5010 Production FOC + MIT CAN Firmware (6.5:1) ===");

  // 0. Attempt to load persistent calibration from STM32G431CB Flash Page 63
  qdd::CalibrationRecord saved_cal = {};
  if (qdd_flash::loadCalibration(saved_cal)) {
    cal_loaded_from_flash = true;
    active_node_id = saved_cal.node_id;
    active_gear_ratio = saved_cal.gear_ratio;
    active_current_limit_a = saved_cal.current_limit_a;
    safety.setConfig(makeSafetyConfig(
        saved_cal.current_limit_a, saved_cal.vbus_min_v, saved_cal.vbus_max_v, saved_cal.temp_max_c));
    motor.sensor_direction = (saved_cal.sensor_direction < 0) ? Direction::CCW : Direction::CW;
    motor.zero_electric_angle = saved_cal.zero_electric_angle;
    Serial.print("Loaded Flash calibration (Page 63, CRC32=0x");
    Serial.print(saved_cal.crc32, HEX);
    Serial.print(", zero_el=");
    Serial.print(saved_cal.zero_electric_angle, 4);
    Serial.println(" rad)");
  } else {
    Serial.println("No valid Flash calibration found; will run FOC sensor alignment.");
  }

  // 1. Native STM32G431 TIM4 hardware quadrature encoder on PB6/PB7 + PB8 Z-index
  encoder.init();
  if (!encoder.isInitialized()) {
    Serial.println("ERROR: TIM4 encoder init failed!");
    safety.latchFault(qdd::FAULT_ENCODER);
  }
  motor.linkSensor(&encoder);

  // 2. 6-PWM TIM1 inverter driver init
  driver.voltage_power_supply = INITIAL_SUPPLY_VOLTAGE_V;
  driver.voltage_limit = VOLTAGE_LIMIT_V;
  driver.pwm_frequency = 25000;
  if (!driver.init()) {
    Serial.println("ERROR: 6-PWM driver init failed!");
    safety.latchFault(qdd::FAULT_FOC_INIT);
  }
  motor.linkDriver(&driver);

  // 3. 3-shunt lowside current sense init (PCB-hardwired shunts -> skip_align = true)
  current_sense.linkDriver(&driver);
  current_sense.skip_align = true;
  if (safety.faults() == qdd::FAULT_NONE) {
    if (!current_sense.init()) {
      Serial.println("ERROR: Current sense init failed!");
      safety.latchFault(qdd::FAULT_FOC_INIT);
    } else {
      current_sense_ready = true;
      motor.linkCurrentSense(&current_sense);
    }
  }

  // 4. Settle DMA ADC1 readings for VBUS & NTC (NEVER call analogRead after current_sense.init!)
  if (current_sense_ready) {
    delay(20);
    sampleSensorsFromDma(true);
    for (int i = 0; i < 15; ++i) {
      delay(2);
      sampleSensorsFromDma(false);
    }
    Serial.print("Measured VBUS=");
    Serial.print(vbus_filtered_v, 2);
    Serial.print("V, Board NTC=");
    Serial.print(temp_filtered_c, 1);
    Serial.println("C");
  }

  // 5. Initialize FDCAN1 AFTER current_sense.init() (b_g431_mcu.cpp calls HAL_Init())
  if (!can_bus.init(active_node_id,
                    static_cast<uint16_t>(QDD_CAN_MASTER_ID),
                    QDD_CAN_ENABLE_TERM != 0)) {
    Serial.println("WARNING: FDCAN1 init failed! Serial Commander remains active.");
  } else {
    Serial.print("FDCAN1 ready @ 1 Mbps (node_id=");
    Serial.print(active_node_id);
    Serial.print(", master_id=");
    Serial.print(QDD_CAN_MASTER_ID);
    Serial.print(", term=");
    Serial.print(QDD_CAN_ENABLE_TERM ? "ON" : "OFF");
    Serial.println(")");
  }

  // 6. Configure FOC torque/current controller with safe 5010 360KV parameters
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::torque;
  motor.voltage_sensor_align = 0.4f;  // ~1.6-2.5A on 0.15-0.25 Ohm 5010 stator (safe for 3A PSU)
  motor.current_limit = active_current_limit_a;
  motor.voltage_limit = VOLTAGE_LIMIT_V;

  // Physically derived ~500 Hz starter current-loop gains for 5010 (~0.1 Ohm, ~35 uH)
  motor.PID_current_q.P = 0.15f;
  motor.PID_current_q.I = 150.0f;
  motor.PID_current_d.P = 0.15f;
  motor.PID_current_d.I = 150.0f;
  motor.LPF_current_q.Tf = 0.001f;
  motor.LPF_current_d.Tf = 0.001f;
  motor.LPF_velocity.Tf = 0.003f;

  motor.useMonitoring(Serial);

  // 7. Run sensor/FOC calibration only if hardware & VBUS/NTC checks pass
  //    (If cal_loaded_from_flash == true, SimpleFOC skips alignment spin -> instant ready!)
  safety.update(millis(), vbus_filtered_v, temp_filtered_c, 0.0f);
  if (safety.beginCalibration()) {
    updateStatusLed(millis());
    motor.init();
    const bool foc_ok = (motor.initFOC() != 0);
    safety.finishCalibration(foc_ok);
    if (!foc_ok) {
      Serial.println("ERROR: FOC alignment failed! Check MT6701 magnet gap (1.0-1.5 mm) & J8 ABZ wiring.");
    } else {
      q_zero_offset = motor.shaftAngle() / active_gear_ratio;
      if (cal_loaded_from_flash) {
        Serial.println("Instant FOC ready from Flash -> DISABLED (Hi-Z).");
      } else {
        Serial.println("FOC calibration complete -> DISABLED (Hi-Z). Send 'W' to save to Flash.");
      }
    }
  } else {
    Serial.print("Skipping FOC calibration due to pre-check fault: 0x");
    Serial.println(safety.faults(), HEX);
  }

  // Always start in safe Hi-Z DISABLED (or FAULT) state until explicitly armed
  motor.disable();
  enforceMotorBridgeState();

  // 8. Register Serial bench Commander
  commander.add('E', onEnable, "Arm/Disarm bench mode (1/0)");
  commander.add('C', onClearFaults, "Clear recoverable faults");
  commander.add('P', onPos, "Target output angle [rad]");
  commander.add('V', onVel, "Target output velocity [rad/s]");
  commander.add('K', onKp, "Spring Kp [N*m/rad]");
  commander.add('D', onKd, "Damper Kd [N*m*s/rad]");
  commander.add('F', onTauFF, "Feedforward torque [N*m]");
  commander.add('Z', onZero, "Zero output position");
  commander.add('W', onSaveFlash, "Save calibration to Flash (Page 63)");
  commander.add('R', onResetFlash, "Erase saved Flash calibration");
  commander.add('S', onStatus, "Print live telemetry, faults & Z-index");

  printStatus();
  sendDiagCanFrame();
}

void loop() {
  const uint32_t now_ms = millis();

  // 1. 1 kHz DMA sensor & safety supervisor tick
  if ((now_ms - last_safety_ms) >= 1u) {
    last_safety_ms = now_ms;
    sampleSensorsFromDma(false);
    safety.update(now_ms, vbus_filtered_v, temp_filtered_c, fabsf(motor.current.q));
    enforceMotorBridgeState();
    updateStatusLed(now_ms);
  }

  // 2. Non-blocking CAN command processing & immediate MIT 6-byte reply
  pollAndHandleCan(now_ms);

  // 3. Fast inner FOC loop when ARMED; passive encoder tracking when DISABLED/FAULT
  if (safety.state() == qdd::ActuatorState::ARMED) {
    motor.loopFOC();
    const float q_out = (motor.shaftAngle() / active_gear_ratio) - q_zero_offset;
    const float dq_out = motor.shaftVelocity() / active_gear_ratio;
    const float iq_cmd = qdd::compute_mit_iq_cmd(
        mit_cmd, q_out, dq_out, active_gear_ratio, KT_MOTOR, active_current_limit_a);
    motor.move(iq_cmd);
  } else {
    encoder.update();
    enforceMotorBridgeState();
  }

  // 4. 10 Hz diagnostic CAN heartbeat (and immediate push on state/fault transitions)
  const bool state_changed =
      (safety.state() != prev_reported_state) || (safety.faults() != prev_reported_faults);
  if (state_changed || (now_ms - last_diag_ms) >= 100u) {
    last_diag_ms = now_ms;
    prev_reported_state = safety.state();
    prev_reported_faults = safety.faults();
    sendDiagCanFrame();
  }

  // 5. Serial Commander (non-blocking)
  commander.run();
}
