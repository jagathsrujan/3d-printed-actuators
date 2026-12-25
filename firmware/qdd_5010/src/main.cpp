/**
 * QDD-5010 Starter Firmware — ST B-G431B-ESC1 + 5010 360KV + MT6701 (ABZ)
 *
 * Verified B-G431B-ESC1 Hardware Mapping:
 *   - 6-PWM Inverter: A_PHASE_UH..A_PHASE_WL (STL180N6F7 40A MOSFETs)
 *   - 3-Shunt Lowside Current Sense: 3 mOhm shunts, internal op-amp gain -64/7
 *   - MT6701 Encoder (1024 PPR ABZ mode):
 *       A -> PB6 (H1/A+)
 *       B -> PB7 (H2/B+)
 *       Z -> PB8 (H3/Z+)
 *   - Onboard CAN Transceiver: PA11 (CAN_RX), PB9 (CAN_TX) -> CANH / CANL pads
 *
 * Control Law (MIT Cheetah Impedance Mode over Serial Commander / CAN):
 *   tau_motor = (kp * (q_des - q_out) + kd * (dq_des - dq_out) + tau_ff) / GEAR_RATIO
 *   i_q_cmd   = clamp(tau_motor / KT_MOTOR, -CURRENT_LIMIT_A, +CURRENT_LIMIT_A)
 *
 * SAFETY FIRST:
 *   Start on a current-limited 12V bench supply (2-3A limit) with the motor unloaded
 *   before connecting a 24V SMPS/LiPo or installing inside the 3D-printed gearbox.
 */

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include <encoders/stm32hwencoder/STM32HWEncoder.h>

// ---------------- Actuator Hardware Constants ----------------
static constexpr int MOTOR_POLE_PAIRS = 7;          // 5010 360KV is 12N14P -> 7 pole pairs
static constexpr float MOTOR_KV = 360.0f;           // RPM/V
static constexpr float KT_MOTOR = 8.27f / MOTOR_KV; // ~0.023 N*m/A
static constexpr float GEAR_RATIO = 9.0f;           // QDD-5010 planetary (10T/35T/80T)

static constexpr float SUPPLY_VOLTAGE_V = 12.0f;    // Start at 12V; raise to 24V after bring-up
static constexpr float VOLTAGE_LIMIT_V = 4.0f;      // Safe initial bring-up ceiling
static constexpr float CURRENT_LIMIT_A = 4.0f;      // Raise gradually up to 15-20A with cooling
static constexpr int MT6701_ABZ_PPR = 1024;         // Default MT6701 ABZ lines (4096 CPR)

// ---------------- SimpleFOC Objects ----------------
BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver6PWM driver(A_PHASE_UH, A_PHASE_UL, A_PHASE_VH, A_PHASE_VL, A_PHASE_WH, A_PHASE_WL);
LowsideCurrentSense current_sense(0.003f, -64.0f / 7.0f, A_OP1_OUT, A_OP2_OUT, A_OP3_OUT);

// STM32 TIM4 Hardware Quadrature Encoder on PB6 (A), PB7 (B), PB8 (Z)
STM32HWEncoder encoder(MT6701_ABZ_PPR, PB6, PB7, PB8);

// ---------------- MIT Impedance State (Output Shaft Frame) ----------------
struct MitCommand {
  float q_des = 0.0f;      // Desired output angle [rad]
  float dq_des = 0.0f;     // Desired output velocity [rad/s]
  float kp = 1.5f;         // Virtual spring stiffness [N*m/rad]
  float kd = 0.08f;        // Virtual damping [N*m*s/rad]
  float tau_ff = 0.0f;     // Feedforward output torque [N*m]
  bool enabled = false;
};

static MitCommand mit_cmd;
static float q_zero_offset = 0.0f;

// Serial Commander for instant bench bring-up (115200 baud via ST-LINK VCP)
// Commands:
//   E1 / E0  -> Enable / Disable impedance output
//   P<rad>   -> Set desired output position q_des [rad]
//   K<val>   -> Set virtual spring Kp [N*m/rad]
//   D<val>   -> Set virtual damping Kd [N*m*s/rad]
//   F<Nm>    -> Set feedforward torque tau_ff [N*m]
//   Z        -> Zero output angle at current position
Commander commander(Serial);

void onEnable(char* cmd) {
  mit_cmd.enabled = (atoi(cmd) != 0);
  if (!mit_cmd.enabled) {
    motor.target = 0.0f;
  }
  Serial.print("MIT enabled=");
  Serial.println(mit_cmd.enabled ? 1 : 0);
}
void onPos(char* cmd) { commander.scalar(&mit_cmd.q_des, cmd); }
void onKp(char* cmd) { commander.scalar(&mit_cmd.kp, cmd); }
void onKd(char* cmd) { commander.scalar(&mit_cmd.kd, cmd); }
void onTauFF(char* cmd) { commander.scalar(&mit_cmd.tau_ff, cmd); }
void onZero(char* /*cmd*/) {
  q_zero_offset = motor.shaftAngle() / GEAR_RATIO;
  mit_cmd.q_des = 0.0f;
  Serial.println("Zeroed output shaft angle.");
}

void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);
  delay(500);
  Serial.println("\n=== QDD-5010 FOC + MIT Impedance Bring-up ===");

  // 1. Hardware encoder init
  encoder.init();
  motor.linkSensor(&encoder);

  // 2. 6-PWM driver init
  driver.voltage_power_supply = SUPPLY_VOLTAGE_V;
  driver.voltage_limit = VOLTAGE_LIMIT_V;
  driver.pwm_frequency = 25000;  // 25 kHz silent ultrasonic PWM
  if (!driver.init()) {
    Serial.println("ERROR: Driver init failed!");
    while (true) delay(1000);
  }
  motor.linkDriver(&driver);

  // 3. 3-shunt lowside current sense init
  current_sense.linkDriver(&driver);
  if (!current_sense.init()) {
    Serial.println("ERROR: Current sense init failed!");
    while (true) delay(1000);
  }
  motor.linkCurrentSense(&current_sense);

  // 4. FOC current-mode torque control configuration
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.controller = MotionControlType::torque;
  motor.voltage_sensor_align = 1.5f;  // Gentle alignment voltage for low-R 5010 motor
  motor.current_limit = CURRENT_LIMIT_A;
  motor.voltage_limit = VOLTAGE_LIMIT_V;

  // Conservative starter current-loop PID gains (tune on bench with Serial plotter)
  motor.PID_current_q.P = 1.2f;
  motor.PID_current_q.I = 120.0f;
  motor.PID_current_d.P = 1.2f;
  motor.PID_current_d.I = 120.0f;
  motor.LPF_current_q.Tf = 0.002f;
  motor.LPF_current_d.Tf = 0.002f;

  motor.useMonitoring(Serial);
  motor.init();
  if (!motor.initFOC()) {
    Serial.println("ERROR: FOC alignment failed! Check MT6701 magnet gap (1.0-1.5 mm) & ABZ wiring.");
    while (true) delay(1000);
  }

  q_zero_offset = motor.shaftAngle() / GEAR_RATIO;

  commander.add('E', onEnable, "Enable MIT control (0/1)");
  commander.add('P', onPos, "Target output angle [rad]");
  commander.add('K', onKp, "Spring Kp [N*m/rad]");
  commander.add('D', onKd, "Damper Kd [N*m*s/rad]");
  commander.add('F', onTauFF, "Feedforward torque [N*m]");
  commander.add('Z', onZero, "Zero output position");

  Serial.println("Ready! Send 'E1' to enable virtual spring, 'P1.57' to move 90 deg, 'E0' to disable.");
}

void loop() {
  // Fast inner FOC current loop (target 15-20 kHz)
  motor.loopFOC();

  if (mit_cmd.enabled) {
    const float q_out = (motor.shaftAngle() / GEAR_RATIO) - q_zero_offset;
    const float dq_out = motor.shaftVelocity() / GEAR_RATIO;

    // MIT Cheetah impedance law
    const float tau_out = mit_cmd.kp * (mit_cmd.q_des - q_out)
                        + mit_cmd.kd * (mit_cmd.dq_des - dq_out)
                        + mit_cmd.tau_ff;
    const float i_q_cmd = constrain(tau_out / (GEAR_RATIO * KT_MOTOR), -CURRENT_LIMIT_A, CURRENT_LIMIT_A);
    motor.move(i_q_cmd);
  } else {
    motor.move(0.0f);
  }

  commander.run();
}
