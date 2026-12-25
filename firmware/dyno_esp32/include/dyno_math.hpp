#pragma once

/**
 * Portable, zero-dependency C++17 Bench Dynamometer Signal Processing & Math.
 *
 * Covers Phase 2 QDD-5010 dyno instrumentation:
 *   1. Hx711Scale: 24-bit load cell tare, 2-point known-mass calibration,
 *      torque conversion using the 100 mm (0.100 m) 3D-printed torque arm,
 *      and 9.5 kgf (93.2 N) overload protection.
 *   2. BacklashEstimator: peak-to-peak gearbox lost motion (rad, deg, arcmin)
 *      from synchronized (q_motor / gear_ratio, q_output) hysteresis sweeps.
 *   3. EfficiencyCalculator: electro-mechanical efficiency eta = P_mech / P_elec
 *      with safe zero-power / negative-power guards.
 *
 * Compiles cleanly under both ESP32 (xtensa-esp32-elf-g++) and x86_64 CI
 * host tests (g++ -std=c++17 -Wall -Wextra -Werror).
 */

#include <cmath>
#include <cstdint>

namespace dyno {

static constexpr float GRAVITY_M_S2 = 9.80665f;
static constexpr float DEFAULT_ARM_LENGTH_M = 0.100f;    // 100 mm 3D-printed dyno torque arm
static constexpr float DEFAULT_OVERLOAD_FORCE_N = 93.2f; // 9.5 kgf safety ceiling on 10 kg load cell
static constexpr float RAD_TO_DEG = 57.29577951308232f;
static constexpr float DEG_TO_ARCMIN = 60.0f;

// ---------------- HX711 Load Cell & Torque Arm ----------------

struct TorqueReading {
  float force_n = 0.0f;
  float torque_nm = 0.0f;
  bool overload = false;
};

class Hx711Scale {
 public:
  explicit Hx711Scale(int32_t tare_offset = 0,
                      float counts_per_newton = 42800.0f,
                      float arm_length_m = DEFAULT_ARM_LENGTH_M,
                      float overload_force_n = DEFAULT_OVERLOAD_FORCE_N)
      : tare_offset_(tare_offset),
        counts_per_newton_(counts_per_newton),
        arm_length_m_(arm_length_m),
        overload_force_n_(overload_force_n) {}

  void setTare(int32_t raw_counts) { tare_offset_ = raw_counts; }
  int32_t tareOffset() const { return tare_offset_; }

  bool setCountsPerNewton(float cpn) {
    if (!std::isfinite(cpn) || std::fabs(cpn) < 1e-3f) {
      return false;
    }
    counts_per_newton_ = cpn;
    return true;
  }
  float countsPerNewton() const { return counts_per_newton_; }

  bool setArmLengthM(float arm_m) {
    if (!std::isfinite(arm_m) || arm_m <= 0.0f) {
      return false;
    }
    arm_length_m_ = arm_m;
    return true;
  }
  float armLengthM() const { return arm_length_m_; }
  float overloadForceN() const { return overload_force_n_; }

  /**
   * Two-point dead-weight calibration (e.g., hang a known 1.000 kg mass from
   * the torque-arm hook after calling setTare() at zero load).
   */
  bool calibrateWithKnownMassKg(int32_t loaded_raw_counts, float mass_kg) {
    if (!std::isfinite(mass_kg) || mass_kg <= 0.0f) {
      return false;
    }
    const double delta = static_cast<double>(loaded_raw_counts) - static_cast<double>(tare_offset_);
    const double force_n = static_cast<double>(mass_kg) * static_cast<double>(GRAVITY_M_S2);
    const double cpn = delta / force_n;
    if (!std::isfinite(cpn) || std::fabs(cpn) < 1.0) {
      return false;
    }
    counts_per_newton_ = static_cast<float>(cpn);
    return true;
  }

  float rawToForceN(int32_t raw_counts) const {
    if (!std::isfinite(counts_per_newton_) || std::fabs(counts_per_newton_) < 1e-3f) {
      return 0.0f;
    }
    const double delta = static_cast<double>(raw_counts) - static_cast<double>(tare_offset_);
    return static_cast<float>(delta / static_cast<double>(counts_per_newton_));
  }

  float raw_to_torque_nm(int32_t raw_counts, float arm_length_m = DEFAULT_ARM_LENGTH_M) const {
    if (!std::isfinite(arm_length_m) || arm_length_m <= 0.0f) {
      return 0.0f;
    }
    return rawToForceN(raw_counts) * arm_length_m;
  }

  bool isOverloaded(int32_t raw_counts) const {
    return std::fabs(rawToForceN(raw_counts)) > overload_force_n_;
  }

  TorqueReading read(int32_t raw_counts) const {
    TorqueReading r = {};
    r.force_n = rawToForceN(raw_counts);
    r.torque_nm = r.force_n * arm_length_m_;
    r.overload = std::fabs(r.force_n) > overload_force_n_;
    return r;
  }

 private:
  int32_t tare_offset_;
  float counts_per_newton_;
  float arm_length_m_;
  float overload_force_n_;
};

// ---------------- Dual-Encoder Gearbox Backlash Estimator ----------------

class BacklashEstimator {
 public:
  void reset() {
    sample_count_ = 0u;
    min_delta_rad_ = 0.0f;
    max_delta_rad_ = 0.0f;
  }

  /**
   * Ingest one synchronized (motor_angle_rad, output_angle_rad) sample.
   * Taking (max_delta - min_delta) across positive/negative torque reversals
   * automatically cancels any static encoder zero-offset between motor & output.
   */
  bool addSample(float q_motor_rad, float gear_ratio, float q_output_rad) {
    if (!std::isfinite(q_motor_rad) || !std::isfinite(gear_ratio) ||
        !std::isfinite(q_output_rad) || gear_ratio <= 0.0f) {
      return false;
    }
    const float delta = (q_motor_rad / gear_ratio) - q_output_rad;
    if (!std::isfinite(delta)) {
      return false;
    }
    if (sample_count_ == 0u) {
      min_delta_rad_ = delta;
      max_delta_rad_ = delta;
    } else {
      if (delta < min_delta_rad_) {
        min_delta_rad_ = delta;
      }
      if (delta > max_delta_rad_) {
        max_delta_rad_ = delta;
      }
    }
    ++sample_count_;
    return true;
  }

  uint32_t sampleCount() const { return sample_count_; }

  float backlashRad() const {
    if (sample_count_ < 2u) {
      return 0.0f;
    }
    return max_delta_rad_ - min_delta_rad_;
  }

  float backlashDeg() const { return backlashRad() * RAD_TO_DEG; }
  float backlashArcmin() const { return backlashDeg() * DEG_TO_ARCMIN; }

 private:
  uint32_t sample_count_ = 0u;
  float min_delta_rad_ = 0.0f;
  float max_delta_rad_ = 0.0f;
};

// ---------------- Electro-Mechanical Efficiency Calculator ----------------

struct PowerMetrics {
  float p_mech_w = 0.0f;
  float p_elec_w = 0.0f;
  float efficiency = 0.0f;
  bool valid = false;
};

class EfficiencyCalculator {
 public:
  static float computeEfficiency(float tau_out_nm,
                                 float dq_out_rad_s,
                                 float vbus_v,
                                 float i_bus_a,
                                 float min_elec_power_w = 1.0f) {
    return evaluate(tau_out_nm, dq_out_rad_s, vbus_v, i_bus_a, min_elec_power_w).efficiency;
  }

  static PowerMetrics evaluate(float tau_out_nm,
                               float dq_out_rad_s,
                               float vbus_v,
                               float i_bus_a,
                               float min_elec_power_w = 1.0f) {
    PowerMetrics m = {};
    if (!std::isfinite(tau_out_nm) || !std::isfinite(dq_out_rad_s) ||
        !std::isfinite(vbus_v) || !std::isfinite(i_bus_a) ||
        !std::isfinite(min_elec_power_w) || min_elec_power_w <= 0.0f) {
      return m;
    }

    m.p_mech_w = tau_out_nm * dq_out_rad_s;
    m.p_elec_w = vbus_v * i_bus_a;

    // Only define motoring efficiency when electrical input exceeds noise floor
    // and mechanical output power is positive (motoring quadrant).
    if (vbus_v <= 0.0f || m.p_elec_w < min_elec_power_w || m.p_mech_w <= 0.0f) {
      m.efficiency = 0.0f;
      m.valid = false;
      return m;
    }

    float eta = m.p_mech_w / m.p_elec_w;
    if (eta < 0.0f) {
      eta = 0.0f;
    } else if (eta > 1.0f) {
      eta = 1.0f;
    }
    m.efficiency = eta;
    m.valid = true;
    return m;
  }
};

}  // namespace dyno
