"""Cross-language bit-exact protocol & firmware safety tests for QDD-5010.

Compiles a native C++17 test binary against ``firmware/qdd_5010/include/mit_protocol.hpp``
using ``g++ -std=c++17 -Wall -Wextra -Werror`` and verifies:
  1. Bit-exact byte equality between C++ ``mit_protocol.hpp`` and Python
     ``host/mit_can_codec.py`` across 1,000+ randomized & boundary vectors.
  2. MIT special control frames (0xFF..FC Enter, 0xFF..FD Exit, 0xFF..FE Zero)
     and invalid 0xFF*7 frames are never decoded as max-torque commands.
  3. NaN/Inf rejection on host Python and fail-safe handling in embedded C++.
  4. MIT impedance torque/current math (6.5:1 ratio), MB1419 VBUS (187/18) and
     high-side NTC (10k B=3455 / 4.7k) transfer functions, diagnostic frame
     encoding, and all SafetySupervisor state/fault transitions.
"""

from __future__ import annotations

import importlib.util
import json
import math
import random
import struct
import subprocess
import sys
import zlib
from pathlib import Path

import pytest
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
FIRMWARE_DIR = REPO_ROOT / "firmware" / "qdd_5010"
INCLUDE_DIR = FIRMWARE_DIR / "include"
HOST_DIR = FIRMWARE_DIR / "host"
CODEC_PATH = HOST_DIR / "mit_can_codec.py"


def _load_codec():
    spec = importlib.util.spec_from_file_location("mit_can_codec", CODEC_PATH)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    sys.modules["mit_can_codec"] = mod
    spec.loader.exec_module(mod)
    return mod


def _to_f32(val: float) -> float:
    return struct.unpack("<f", struct.pack("<f", val))[0]


CPP_HARNESS = r"""
#include "mit_protocol.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

static void print_hex(const uint8_t* data, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    std::printf("%02x", static_cast<unsigned>(data[i]));
  }
}

static bool parse_hex(const std::string& hex, uint8_t* out, size_t n) {
  if (hex.size() != n * 2) return false;
  for (size_t i = 0; i < n; ++i) {
    unsigned int byte_val = 0;
    if (std::sscanf(hex.c_str() + 2 * i, "%02x", &byte_val) != 1) return false;
    out[i] = static_cast<uint8_t>(byte_val);
  }
  return true;
}

static int run_unit_assertions() {
  using namespace qdd;

  // 1. Special frames must NEVER decode as impedance commands
  {
    uint8_t f[8] = {};
    pack_special_frame(MitSpecialCmd::EnterMotorMode, f);
    MitDecodedRx rx = decode_mit_rx_frame(f);
    if (rx.kind != MitRxKind::Special || rx.special != MitSpecialCmd::EnterMotorMode) return 10;

    pack_special_frame(MitSpecialCmd::ExitMotorMode, f);
    rx = decode_mit_rx_frame(f);
    if (rx.kind != MitRxKind::Special || rx.special != MitSpecialCmd::ExitMotorMode) return 11;

    pack_special_frame(MitSpecialCmd::ZeroSensor, f);
    rx = decode_mit_rx_frame(f);
    if (rx.kind != MitRxKind::Special || rx.special != MitSpecialCmd::ZeroSensor) return 12;

    uint8_t bad_special[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    rx = decode_mit_rx_frame(bad_special);
    if (rx.kind != MitRxKind::Invalid) return 13;

    uint8_t bad_special2[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    rx = decode_mit_rx_frame(bad_special2);
    if (rx.kind != MitRxKind::Invalid) return 14;
  }

  // 2. Non-finite guards in float_to_uint and compute_mit_iq_cmd
  {
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float pinf = std::numeric_limits<float>::infinity();
    const float ninf = -std::numeric_limits<float>::infinity();

    if (float_to_uint(qnan, KP_MIN, KP_MAX, 12u) != 0u) return 20;
    if (float_to_uint(qnan, T_MIN, T_MAX, 12u) != 2048u) return 21;
    if (float_to_uint(pinf, T_MIN, T_MAX, 12u) != 4095u) return 22;
    if (float_to_uint(ninf, T_MIN, T_MAX, 12u) != 0u) return 23;

    MitCommand bad_cmd = {qnan, 0.0f, 10.0f, 0.5f, 1.0f};
    if (compute_mit_iq_cmd(bad_cmd, 0.0f, 0.0f, 6.5f, 8.27f / 360.0f, 4.0f) != 0.0f) return 24;
  }

  // 3. MIT impedance math at 6.5:1 ratio and clamping
  {
    const float gear_ratio = 6.5f;
    const float kt = 8.27f / 360.0f;
    MitCommand cmd = {1.0f, 0.5f, 2.0f, 0.4f, 0.3f};
    // tau_out = 2.0*(1.0 - 0.5) + 0.4*(0.5 - 0.25) + 0.3 = 1.0 + 0.1 + 0.3 = 1.4 Nm
    // iq = 1.4 / (6.5 * 8.27/360) = 9.376... -> clamped to 4.0 A
    const float iq_clamped = compute_mit_iq_cmd(cmd, 0.5f, 0.25f, gear_ratio, kt, 4.0f);
    if (std::fabs(iq_clamped - 4.0f) > 1e-5f) return 30;

    // Unclamped check (limit 15A)
    const float iq_free = compute_mit_iq_cmd(cmd, 0.5f, 0.25f, gear_ratio, kt, 15.0f);
    const float expected_iq = 1.4f / (gear_ratio * kt);
    if (std::fabs(iq_free - expected_iq) > 1e-4f) return 31;

    // Negative Kp/Kd clamped to 0
    MitCommand neg_gain = {1.0f, 1.0f, -50.0f, -2.0f, -0.2f};
    const float iq_neg = compute_mit_iq_cmd(neg_gain, 0.0f, 0.0f, gear_ratio, kt, 15.0f);
    const float expected_neg = -0.2f / (gear_ratio * kt);
    if (std::fabs(iq_neg - expected_neg) > 1e-4f) return 32;
  }

  // 4. MB1419 VBUS (169k / 18k) and NTC (10k B=3455 / 4.7k) transfer functions
  {
    const float v12_adc = 12.0f * 18.0f / 187.0f;
    const float v24_adc = 24.0f * 18.0f / 187.0f;
    if (std::fabs(compute_vbus_volts(v12_adc) - 12.0f) > 1e-4f) return 40;
    if (std::fabs(compute_vbus_volts(v24_adc) - 24.0f) > 1e-4f) return 41;
    if (compute_vbus_volts(-1.0f) != 0.0f) return 42;

    // 25 C -> R_ntc = 10 kOhm -> V_adc = 3.3 * 4.7 / 14.7 = 1.055102 V
    const float t25 = compute_ntc_temp_c(3.3f * 4700.0f / 14700.0f);
    if (std::fabs(t25 - 25.0f) > 0.05f) return 43;

    // 80 C -> R_ntc = 10000 * exp(3455 * (1/353.15 - 1/298.15))
    const float r80 = 10000.0f * std::exp(3455.0f * (1.0f / 353.15f - 1.0f / 298.15f));
    const float v80 = 3.3f * 4700.0f / (r80 + 4700.0f);
    const float t80 = compute_ntc_temp_c(v80);
    if (std::fabs(t80 - 80.0f) > 0.05f) return 44;

    // Shorted NTC -> fail-safe hot (> 80 C)
    if (compute_ntc_temp_c(3.3f) < 150.0f) return 45;
  }

  // 5. SafetySupervisor state machine, fault latching, debounce, watchdog & recovery
  {
    SafetyConfig cfg = {};
    cfg.vbus_min_v = 9.0f;
    cfg.vbus_max_v = 27.5f;
    cfg.temp_max_c = 80.0f;
    cfg.overcurrent_a = 10.0f;
    cfg.overcurrent_samples = 5u;
    cfg.watchdog_timeout_ms = 250u;

    SafetySupervisor s(cfg);
    if (s.state() != ActuatorState::DISABLED) return 50;
    // Cannot arm before calibration
    if (s.requestArm(0u, 24.0f, 30.0f, true)) return 51;

    // Calibration -> DISABLED
    if (!s.beginCalibration()) return 52;
    if (s.state() != ActuatorState::CALIBRATING) return 53;
    s.finishCalibration(true);
    if (s.state() != ActuatorState::DISABLED || !s.isCalibrated()) return 54;

    // Arm with watchdog
    if (!s.requestArm(100u, 24.0f, 30.0f, true)) return 55;
    if (s.state() != ActuatorState::ARMED) return 56;

    // Feed watchdog at t=300ms (delta=200 <= 250) -> stays ARMED
    s.feedWatchdog(300u);
    if (s.update(550u, 24.0f, 35.0f, 2.0f) != ActuatorState::ARMED) return 57;

    // Overcurrent debounce: 4 samples over limit must NOT trip, 5th MUST trip
    for (int i = 0; i < 4; ++i) {
      if (s.update(550u, 24.0f, 35.0f, 12.0f) != ActuatorState::ARMED) return 58;
    }
    // Drop back below limit resets counter
    if (s.update(550u, 24.0f, 35.0f, 5.0f) != ActuatorState::ARMED) return 59;
    for (int i = 0; i < 4; ++i) {
      if (s.update(550u, 24.0f, 35.0f, 12.0f) != ActuatorState::ARMED) return 60;
    }
    if (s.update(550u, 24.0f, 35.0f, 12.0f) != ActuatorState::FAULT) return 61;
    if ((s.faults() & FAULT_OVERCURRENT) == 0u) return 62;

    // Clear fault fails if VBUS is currently bad; succeeds when healthy
    if (s.clearFaults(7.5f, 35.0f)) return 63;
    if (!s.clearFaults(24.0f, 35.0f)) return 64;
    if (s.state() != ActuatorState::DISABLED || s.faults() != FAULT_NONE) return 65;

    // Watchdog timeout trip (251 ms past last feed) + uint32 wrap-around test
    const uint32_t t_wrap = 0xFFFFFF80u;
    if (!s.requestArm(t_wrap, 24.0f, 35.0f, true)) return 66;
    if (s.update(t_wrap + 250u, 24.0f, 35.0f, 1.0f) != ActuatorState::ARMED) return 67;
    if (s.update(t_wrap + 251u, 24.0f, 35.0f, 1.0f) != ActuatorState::FAULT) return 68;
    if ((s.faults() & FAULT_WATCHDOG) == 0u) return 69;
    if (!s.clearFaults(24.0f, 35.0f)) return 70;

    // VBUS_HIGH & OVERTEMP faults
    if (!s.requestArm(1000u, 24.0f, 35.0f, false)) return 71;  // bench mode: watchdog off
    if (s.update(5000u, 24.0f, 35.0f, 1.0f) != ActuatorState::ARMED) return 72;
    if (s.update(5001u, 28.0f, 85.0f, 1.0f) != ActuatorState::FAULT) return 73;
    if ((s.faults() & (FAULT_VBUS_HIGH | FAULT_OVERTEMP)) != (FAULT_VBUS_HIGH | FAULT_OVERTEMP)) return 74;
    if (s.clearFaults(24.0f, 85.0f)) return 75;
    if (!s.clearFaults(24.0f, 70.0f)) return 76;

    // Non-recoverable FAULT_ENCODER cannot be cleared
    s.latchFault(FAULT_ENCODER);
    if (s.clearFaults(24.0f, 30.0f)) return 77;
    if (s.state() != ActuatorState::FAULT) return 78;

    // Failed calibration latches non-recoverable FAULT_FOC_INIT
    SafetySupervisor s2(cfg);
    s2.beginCalibration();
    s2.finishCalibration(false);
    if (s2.state() != ActuatorState::FAULT || (s2.faults() & FAULT_FOC_INIT) == 0u) return 79;
    if (s2.clearFaults(24.0f, 30.0f)) return 80;
  }

  // 6. Diagnostic frame roundtrip
  {
    DiagTelemetry in = {ActuatorState::FAULT, FAULT_WATCHDOG | FAULT_VBUS_HIGH, 24150u, 542, -3120};
    uint8_t buf[8] = {};
    pack_diag_frame(in, buf);
    DiagTelemetry out = unpack_diag_frame(buf);
    if (out.state != in.state || out.fault_flags != in.fault_flags ||
        out.vbus_mv != in.vbus_mv || out.temp_dc != in.temp_dc || out.iq_ma != in.iq_ma) {
      return 90;
    }
  }

  // 7. IEEE CRC-32 standard check vector ("123456789" -> 0xCBF43926) & CalibrationRecord
  {
    const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    if (crc32(check_vec, 9u) != 0xCBF43926u) return 100;

    CalibrationRecord rec = {};
    rec.node_id = 3u;
    rec.sensor_direction = -1;
    rec.zero_electric_angle = 2.71828f;
    rec.gear_ratio = 6.5f;
    rec.current_limit_a = 12.0f;
    rec.vbus_min_v = 9.5f;
    rec.vbus_max_v = 27.0f;
    rec.temp_max_c = 78.0f;

    uint8_t raw[CALIBRATION_RECORD_SIZE] = {};
    serialize_calibration(rec, raw);

    CalibrationRecord dec = {};
    if (!deserialize_calibration(raw, dec)) return 101;
    if (dec.magic != CALIBRATION_MAGIC || dec.version != CALIBRATION_VERSION) return 102;
    if (dec.node_id != 3u || dec.sensor_direction != -1) return 103;
    if (std::fabs(dec.zero_electric_angle - rec.zero_electric_angle) > 1e-6f) return 104;
    if (std::fabs(dec.gear_ratio - 6.5f) > 1e-6f) return 105;
    if (std::fabs(dec.current_limit_a - 12.0f) > 1e-6f) return 106;
    if (std::fabs(dec.vbus_min_v - 9.5f) > 1e-6f || std::fabs(dec.vbus_max_v - 27.0f) > 1e-6f) return 107;
    if (std::fabs(dec.temp_max_c - 78.0f) > 1e-6f) return 108;

    // Every single 1-bit flip across all 48 bytes (384 bit flips) MUST fail CRC/magic/version!
    for (uint32_t byte_i = 0u; byte_i < CALIBRATION_RECORD_SIZE; ++byte_i) {
      for (int bit = 0; bit < 8; ++bit) {
        uint8_t corrupted[CALIBRATION_RECORD_SIZE] = {};
        std::memcpy(corrupted, raw, CALIBRATION_RECORD_SIZE);
        corrupted[byte_i] ^= static_cast<uint8_t>(1u << bit);
        CalibrationRecord bad_out = {};
        if (deserialize_calibration(corrupted, bad_out)) return 109;
      }
    }

    // Erased Flash (all 0xFF) and zeroed Flash (all 0x00) must fail
    uint8_t erased[CALIBRATION_RECORD_SIZE];
    std::memset(erased, 0xFF, sizeof(erased));
    if (deserialize_calibration(erased, dec)) return 110;
    std::memset(erased, 0x00, sizeof(erased));
    if (deserialize_calibration(erased, dec)) return 111;

    // Semantically invalid sensor_direction=0 with valid CRC must still fail
    CalibrationRecord bad_sem = rec;
    bad_sem.sensor_direction = 0;
    serialize_calibration(bad_sem, raw);
    if (deserialize_calibration(raw, dec)) return 112;
  }

  return 0;
}

int main() {
  const int rc = run_unit_assertions();
  if (rc != 0) {
    std::fprintf(stderr, "UNIT_ASSERT_FAIL=%d\n", rc);
    return rc;
  }

  // Streaming cross-language test protocol over stdin/stdout:
  //   CMD <p> <v> <kp> <kd> <t> -> outputs 16-char hex + decoded floats
  //   FB  <id> <p> <v> <t>      -> outputs 12-char hex + decoded floats
  //   DEC <16-char hex>         -> outputs kind + fields
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream iss(line);
    std::string op;
    iss >> op;
    if (op == "CMD") {
      qdd::MitCommand c = {};
      iss >> c.p_des >> c.v_des >> c.kp >> c.kd >> c.t_ff;
      uint8_t raw[8] = {};
      qdd::pack_mit_command(c, raw);
      qdd::MitDecodedRx dec = qdd::decode_mit_rx_frame(raw);
      print_hex(raw, 8);
      std::printf(" %u %.7g %.7g %.7g %.7g %.7g\n",
                  static_cast<unsigned>(dec.kind),
                  dec.cmd.p_des, dec.cmd.v_des, dec.cmd.kp, dec.cmd.kd, dec.cmd.t_ff);
    } else if (op == "FB") {
      unsigned int id = 0;
      qdd::MitFeedback fb = {};
      iss >> id >> fb.p_meas >> fb.v_meas >> fb.t_meas;
      fb.node_id = static_cast<uint8_t>(id);
      uint8_t raw[6] = {};
      qdd::pack_mit_feedback(fb, raw);
      qdd::MitFeedback dec = qdd::unpack_mit_feedback(raw);
      print_hex(raw, 6);
      std::printf(" %u %.7g %.7g %.7g\n",
                  static_cast<unsigned>(dec.node_id),
                  dec.p_meas, dec.v_meas, dec.t_meas);
    } else if (op == "DEC") {
      std::string hex;
      iss >> hex;
      uint8_t raw[8] = {};
      if (!parse_hex(hex, raw, 8)) return 99;
      qdd::MitDecodedRx dec = qdd::decode_mit_rx_frame(raw);
      std::printf("%u %u\n", static_cast<unsigned>(dec.kind), static_cast<unsigned>(dec.special));
    } else if (op == "CAL") {
      qdd::CalibrationRecord rec = {};
      unsigned int nid = 1;
      int dir = 1;
      iss >> nid >> dir >> rec.zero_electric_angle >> rec.gear_ratio >> rec.current_limit_a;
      rec.node_id = static_cast<uint8_t>(nid);
      rec.sensor_direction = static_cast<int8_t>(dir);
      uint8_t raw[qdd::CALIBRATION_RECORD_SIZE] = {};
      qdd::serialize_calibration(rec, raw);
      print_hex(raw, qdd::CALIBRATION_RECORD_SIZE);
      std::printf("\n");
    }
  }
  return 0;
}
"""


@pytest.fixture(scope="module")
def cpp_harness_bin(tmp_path_factory: pytest.TempPathFactory) -> Path:
    build_dir = tmp_path_factory.mktemp("mit_cpp_harness")
    src = build_dir / "harness.cpp"
    exe = build_dir / "harness"
    src.write_text(CPP_HARNESS, encoding="utf-8")

    cmd = [
        "g++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-O2",
        f"-I{INCLUDE_DIR}",
        str(src),
        "-o",
        str(exe),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"C++ harness compile failed:\n{proc.stderr}"
    return exe


def test_python_special_frames_and_nonfinite_rejection() -> None:
    mod = _load_codec()

    assert mod.pack_special_command(mod.MitSpecialCommand.ENTER_MOTOR_MODE) == mod.ENTER_MOTOR_MODE_FRAME
    assert mod.pack_special_command(mod.MitSpecialCommand.EXIT_MOTOR_MODE) == mod.EXIT_MOTOR_MODE_FRAME
    assert mod.pack_special_command(mod.MitSpecialCommand.ZERO_SENSOR) == mod.ZERO_SENSOR_FRAME

    for frame, expected in [
        (mod.ENTER_MOTOR_MODE_FRAME, mod.MitSpecialCommand.ENTER_MOTOR_MODE),
        (mod.EXIT_MOTOR_MODE_FRAME, mod.MitSpecialCommand.EXIT_MOTOR_MODE),
        (mod.ZERO_SENSOR_FRAME, mod.MitSpecialCommand.ZERO_SENSOR),
    ]:
        assert mod.decode_mit_rx_frame(frame) is expected
        with pytest.raises(ValueError, match="special control frame"):
            mod.unpack_mit_command(frame)

    with pytest.raises(ValueError, match="Unknown MIT special"):
        mod.decode_mit_rx_frame(bytes([0xFF] * 8))

    for bad in [float("nan"), float("inf"), float("-inf")]:
        with pytest.raises(ValueError, match="Non-finite"):
            mod.float_to_uint(bad, mod.P_MIN, mod.P_MAX, 16)
        with pytest.raises(ValueError, match="Non-finite"):
            mod.pack_mit_command(mod.MitCommandFrame(bad, 0.0, 1.0, 0.1, 0.0))


def test_cpp_unit_assertions_and_cross_language_bit_exactness(cpp_harness_bin: Path) -> None:
    mod = _load_codec()
    rng = random.Random(20261225)

    # Build 1,100+ deterministic test vectors covering boundaries, half-integers, clamping, and random values
    cmd_vectors: list[tuple[float, float, float, float, float]] = [
        (0.0, 0.0, 0.0, 0.0, 0.0),
        (-12.5, -30.0, 0.0, 0.0, -12.0),
        (12.5, 30.0, 500.0, 5.0, 11.5),  # Note: all-max (12.5,30,500,5,12) hits 0xFF*8 special prefix!
        (-20.0, 50.0, -10.0, 10.0, -25.0),  # Out-of-range clamp test
        (math.pi / 2, -2.5, 25.0, 0.8, 1.2),
    ]
    # Add exact half-integer quantization boundaries where round-half-to-even vs round-half-up diverge
    for idx in range(0, 4095, 37):
        t_half = -12.0 + (idx + 0.5) * 24.0 / 4095.0
        v_half = -30.0 + (idx + 0.5) * 60.0 / 4095.0
        cmd_vectors.append((_to_f32(0.0), _to_f32(v_half), _to_f32(10.0), _to_f32(0.5), _to_f32(t_half)))

    for _ in range(1000):
        cmd_vectors.append(
            (
                _to_f32(rng.uniform(-14.0, 14.0)),
                _to_f32(rng.uniform(-35.0, 35.0)),
                _to_f32(rng.uniform(-5.0, 510.0)),
                _to_f32(rng.uniform(-0.5, 5.5)),
                _to_f32(rng.uniform(-14.0, 14.0)),
            )
        )

    fb_vectors: list[tuple[int, float, float, float]] = [
        (1, 0.0, 0.0, 0.0),
        (255, -12.5, -30.0, -12.0),
        (42, 12.5, 30.0, 12.0),
    ]
    for _ in range(300):
        fb_vectors.append(
            (
                rng.randint(0, 255),
                _to_f32(rng.uniform(-14.0, 14.0)),
                _to_f32(rng.uniform(-35.0, 35.0)),
                _to_f32(rng.uniform(-14.0, 14.0)),
            )
        )

    stdin_lines: list[str] = []
    for p, v, kp, kd, t in cmd_vectors:
        stdin_lines.append(f"CMD {p:.9g} {v:.9g} {kp:.9g} {kd:.9g} {t:.9g}")
    for nid, p, v, t in fb_vectors:
        stdin_lines.append(f"FB {nid} {p:.9g} {v:.9g} {t:.9g}")
    for frame in [
        mod.ENTER_MOTOR_MODE_FRAME,
        mod.EXIT_MOTOR_MODE_FRAME,
        mod.ZERO_SENSOR_FRAME,
        bytes([0xFF] * 8),
    ]:
        stdin_lines.append(f"DEC {frame.hex()}")

    proc = subprocess.run(
        [str(cpp_harness_bin)],
        input="\n".join(stdin_lines) + "\n",
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"C++ harness failed (rc={proc.returncode}):\n{proc.stderr}"

    out_lines = proc.stdout.strip().splitlines()
    assert len(out_lines) == len(stdin_lines)

    idx = 0
    for vec in cmd_vectors:
        p, v, kp, kd, t = (_to_f32(x) for x in vec)
        py_bytes = mod.pack_mit_command(mod.MitCommandFrame(p, v, kp, kd, t))
        parts = out_lines[idx].split()
        cpp_hex = parts[0]
        assert cpp_hex == py_bytes.hex(), f"CMD mismatch for {vec}: cpp={cpp_hex} py={py_bytes.hex()}"
        idx += 1

    for nid, p, v, t in fb_vectors:
        py_bytes = mod.pack_mit_feedback(mod.MitFeedbackFrame(nid, _to_f32(p), _to_f32(v), _to_f32(t)))
        parts = out_lines[idx].split()
        cpp_hex = parts[0]
        assert cpp_hex == py_bytes.hex(), f"FB mismatch for {(nid, p, v, t)}: cpp={cpp_hex} py={py_bytes.hex()}"
        idx += 1

    # Verify special frame decode lines
    assert out_lines[idx] == "2 1"  # Special, EnterMotorMode
    assert out_lines[idx + 1] == "2 2"  # Special, ExitMotorMode
    assert out_lines[idx + 2] == "2 3"  # Special, ZeroSensor
    assert out_lines[idx + 3] == "0 0"  # Invalid, None


def test_cpp_calibration_crc32_matches_python_zlib(cpp_harness_bin: Path) -> None:
    proc = subprocess.run(
        [str(cpp_harness_bin)],
        input="CAL 5 -1 1.23456 6.5 10.0\n",
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"C++ harness failed:\n{proc.stderr}"
    raw = bytes.fromhex(proc.stdout.strip())
    assert len(raw) == 48
    assert raw[:4] == b"1DDQ"  # 0x51444431 little-endian
    stored_crc = struct.unpack("<I", raw[44:48])[0]
    py_crc = zlib.crc32(raw[:44]) & 0xFFFFFFFF
    assert stored_crc == py_crc


def test_host_loopback_and_datasheet_pipeline(tmp_path: Path) -> None:
    csv_path = tmp_path / "telemetry.csv"
    png_path = tmp_path / "qdd_datasheet.png"
    json_path = tmp_path / "metrics.json"

    # 1. Run qdd_host.py in deterministic physics simulator mode -> CSV
    host_proc = subprocess.run(
        [
            sys.executable,
            str(HOST_DIR / "qdd_host.py"),
            "--backend",
            "sim",
            "--mode",
            "characterize",
            "--rate-hz",
            "200",
            "--output",
            str(csv_path),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert host_proc.returncode == 0, f"qdd_host.py failed:\n{host_proc.stderr}"
    assert csv_path.exists() and csv_path.stat().st_size > 1000

    # 2. Run generate_datasheet.py -> 4-panel PNG + JSON summary
    ds_proc = subprocess.run(
        [
            sys.executable,
            str(HOST_DIR / "generate_datasheet.py"),
            "--csv",
            str(csv_path),
            "--png",
            str(png_path),
            "--json",
            str(json_path),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert ds_proc.returncode == 0, f"generate_datasheet.py failed:\n{ds_proc.stderr}"
    assert png_path.exists() and png_path.stat().st_size > 10_000
    assert json_path.exists()

    # Verify PNG image integrity & dimensions
    with Image.open(png_path) as img:
        assert img.format == "PNG"
        assert img.width >= 1200 and img.height >= 800

    # Verify extracted physics metrics match QDD-5010 6.5:1 simulator ground truth
    metrics = json.loads(json_path.read_text(encoding="utf-8"))
    expected_kt = (8.27 / 360.0) * 6.5 * 0.92  # ~0.13737 N*m/A
    assert metrics["sample_count"] > 1000
    assert metrics["kt_effective_nm_per_a"] == pytest.approx(expected_kt, rel=0.05)
    assert metrics["kt_r2"] > 0.99
    assert 10.0 <= metrics["backlash_arcmin"] <= 16.0  # Configured 13.0 arcmin deadzone
    assert 5.0 <= metrics["step_rise_time_ms"] <= 200.0
    assert metrics["estimated_bandwidth_hz"] > 1.0
    assert metrics["temp_rise_c"] > 0.2
    assert metrics["vbus_mean_v"] == pytest.approx(24.0, abs=0.1)


DYNO_CPP_HARNESS = r"""
#include "dyno_math.hpp"

#include <cmath>
#include <cstdio>
#include <limits>

int main() {
  using namespace dyno;

  // 1. Hx711Scale tare, 2-point dead-weight calibration (1.0 kg), 100 mm torque arm, overload guard
  {
    Hx711Scale scale;
    scale.setTare(100000);
    // Simulate 1.000 kg hanging mass -> 9.80665 N -> +420,000 counts above tare
    if (!scale.calibrateWithKnownMassKg(520000, 1.0f)) return 10;
    const float expected_cpn = 420000.0f / GRAVITY_M_S2;
    if (std::fabs(scale.countsPerNewton() - expected_cpn) > 1.0f) return 11;

    // 2.000 kg -> 19.6133 N -> 1.96133 N*m on 0.100 m arm
    const int32_t raw_2kg = 100000 + 840000;
    const TorqueReading r2 = scale.read(raw_2kg);
    if (std::fabs(r2.force_n - 2.0f * GRAVITY_M_S2) > 1e-3f) return 12;
    if (std::fabs(r2.torque_nm - 2.0f * GRAVITY_M_S2 * 0.100f) > 1e-4f) return 13;
    if (r2.overload) return 14;
    if (std::fabs(scale.raw_to_torque_nm(raw_2kg, 0.100f) - r2.torque_nm) > 1e-5f) return 15;

    // Overload boundary: 9.4 kgf (~92.18 N <= 93.2 N) safe; 9.6 kgf (~94.14 N > 93.2 N) overload!
    const int32_t raw_94 = 100000 + static_cast<int32_t>(9.4 * 420000.0);
    const int32_t raw_96 = 100000 + static_cast<int32_t>(9.6 * 420000.0);
    if (scale.isOverloaded(raw_94)) return 16;
    if (!scale.isOverloaded(raw_96)) return 17;
    if (!scale.read(raw_96).overload) return 18;
    // Negative direction overload must also trip
    const int32_t raw_neg96 = 100000 - static_cast<int32_t>(9.6 * 420000.0);
    if (!scale.isOverloaded(raw_neg96)) return 19;

    // Invalid calibration inputs rejected
    if (scale.calibrateWithKnownMassKg(100000, 1.0f)) return 20;  // zero delta
    if (scale.calibrateWithKnownMassKg(520000, 0.0f)) return 21;  // zero mass
    if (scale.calibrateWithKnownMassKg(520000, -1.0f)) return 22; // negative mass
  }

  // 2. BacklashEstimator: exact arcmin recovery + static offset invariance
  {
    BacklashEstimator est;
    const float gear_ratio = 6.5f;
    const float static_offset = 0.42f;             // arbitrary alignment offset [rad]
    const float half_bl_rad = 6.5f / (60.0f * RAD_TO_DEG);  // 13.0 arcmin peak-to-peak

    // Sweep positive & negative contact flanks
    est.addSample((0.5f + half_bl_rad + static_offset) * gear_ratio, gear_ratio, 0.5f);
    est.addSample((0.5f - half_bl_rad + static_offset) * gear_ratio, gear_ratio, 0.5f);
    est.addSample((-0.3f + half_bl_rad + static_offset) * gear_ratio, gear_ratio, -0.3f);

    if (est.sampleCount() != 3u) return 30;
    if (std::fabs(est.backlashArcmin() - 13.0f) > 0.02f) return 31;
    if (std::fabs(est.backlashDeg() - (13.0f / 60.0f)) > 5e-4f) return 32;

    // Invalid inputs rejected without corrupting state
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    if (est.addSample(qnan, gear_ratio, 0.0f)) return 33;
    if (est.addSample(0.0f, 0.0f, 0.0f)) return 34;
    if (est.sampleCount() != 3u) return 35;
  }

  // 3. EfficiencyCalculator: nominal motoring, near-zero power guard, regen/negative, clamp
  {
    // P_mech = 2.0 N*m * 10.0 rad/s = 20 W; P_elec = 24 V * 1.0 A = 24 W -> eta = 0.83333
    const PowerMetrics pm = EfficiencyCalculator::evaluate(2.0f, 10.0f, 24.0f, 1.0f);
    if (!pm.valid) return 40;
    if (std::fabs(pm.p_mech_w - 20.0f) > 1e-4f) return 41;
    if (std::fabs(pm.p_elec_w - 24.0f) > 1e-4f) return 42;
    if (std::fabs(pm.efficiency - (20.0f / 24.0f)) > 1e-4f) return 43;

    // Near-zero electrical power (< 1 W) -> invalid & 0.0
    const PowerMetrics low_p = EfficiencyCalculator::evaluate(0.1f, 0.5f, 24.0f, 0.01f);
    if (low_p.valid || low_p.efficiency != 0.0f) return 44;

    // Negative mechanical power (braking/regen) -> invalid & 0.0
    const PowerMetrics regen = EfficiencyCalculator::evaluate(-2.0f, 5.0f, 24.0f, 1.0f);
    if (regen.valid || regen.efficiency != 0.0f) return 45;

    // Measurement noise causing P_mech > P_elec -> clamped safely to 1.0
    const float clamped = EfficiencyCalculator::computeEfficiency(5.0f, 10.0f, 24.0f, 1.0f);
    if (std::fabs(clamped - 1.0f) > 1e-6f) return 46;

    // NaN guard
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    if (EfficiencyCalculator::computeEfficiency(qnan, 10.0f, 24.0f, 1.0f) != 0.0f) return 47;
  }

  return 0;
}
"""


def test_dyno_math_cpp_harness(tmp_path: Path) -> None:
    dyno_include = REPO_ROOT / "firmware" / "dyno_esp32" / "include"
    src = tmp_path / "dyno_harness.cpp"
    exe = tmp_path / "dyno_harness"
    src.write_text(DYNO_CPP_HARNESS, encoding="utf-8")

    compile_proc = subprocess.run(
        [
            "g++",
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            f"-I{dyno_include}",
            str(src),
            "-o",
            str(exe),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert compile_proc.returncode == 0, f"dyno_math.hpp compile failed:\n{compile_proc.stderr}"

    run_proc = subprocess.run([str(exe)], capture_output=True, text=True, check=False)
    assert run_proc.returncode == 0, f"dyno_math.hpp assertion failed (rc={run_proc.returncode}):\n{run_proc.stderr}"


