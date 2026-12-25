"""MIT Cheetah / CubeMars-compatible 8-byte CAN frame packer & unpacker for QDD-5010.

Standard 8-byte command frame (Host -> Actuator, CAN ID = node_id):
  - p_des:  16-bit unsigned  [-12.5, +12.5] rad
  - v_des:  12-bit unsigned  [-30.0, +30.0] rad/s
  - kp:     12-bit unsigned  [0.0, 500.0] N*m/rad
  - kd:     12-bit unsigned  [0.0, 5.0]   N*m*s/rad
  - t_ff:   12-bit unsigned  [-12.0, +12.0] N*m

Special 8-byte control frames (Host -> Actuator, CAN ID = node_id):
  - ENTER_MOTOR_MODE_FRAME: FF FF FF FF FF FF FF FC
  - EXIT_MOTOR_MODE_FRAME:  FF FF FF FF FF FF FF FD
  - ZERO_SENSOR_FRAME:      FF FF FF FF FF FF FF FE

Standard 6-byte reply frame (Actuator -> Host, CAN ID = master_id, default 0x00):
  - id:      8-bit node ID
  - p_meas: 16-bit unsigned  [-12.5, +12.5] rad
  - v_meas: 12-bit unsigned  [-30.0, +30.0] rad/s
  - t_meas: 12-bit unsigned  [-12.0, +12.0] N*m (torque estimate)

Quantization uses deterministic round-half-up ``math.floor(x + 0.5)`` in IEEE-754
double precision so Python host frames match firmware ``include/mit_protocol.hpp``
bit-for-bit on every code point.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -30.0, 30.0
KP_MIN, KP_MAX = 0.0, 500.0
KD_MIN, KD_MAX = 0.0, 5.0
T_MIN, T_MAX = -12.0, 12.0

SPECIAL_PREFIX = bytes([0xFF] * 7)
ENTER_MOTOR_MODE_FRAME = SPECIAL_PREFIX + bytes([0xFC])
EXIT_MOTOR_MODE_FRAME = SPECIAL_PREFIX + bytes([0xFD])
ZERO_SENSOR_FRAME = SPECIAL_PREFIX + bytes([0xFE])


class MitSpecialCommand(Enum):
    ENTER_MOTOR_MODE = 0xFC
    EXIT_MOTOR_MODE = 0xFD
    ZERO_SENSOR = 0xFE


def float_to_uint(val: float, v_min: float, v_max: float, bits: int) -> int:
    if not math.isfinite(val):
        raise ValueError(f"Non-finite value passed to float_to_uint: {val!r}")
    if bits <= 0 or bits > 16:
        raise ValueError(f"bits must be in 1..16, got {bits}")
    if not (v_max > v_min):
        raise ValueError(f"v_max ({v_max}) must be > v_min ({v_min})")

    clamped = max(v_min, min(v_max, float(val)))
    max_int = (1 << bits) - 1
    span = v_max - v_min
    scaled = (clamped - v_min) * max_int / span
    rounded = int(math.floor(scaled + 0.5))
    return max(0, min(max_int, rounded))


def uint_to_float(raw: int, v_min: float, v_max: float, bits: int) -> float:
    if bits <= 0 or bits > 16:
        raise ValueError(f"bits must be in 1..16, got {bits}")
    max_int = (1 << bits) - 1
    masked = int(raw) & max_int
    span = v_max - v_min
    return (masked * span / max_int) + v_min


@dataclass(frozen=True)
class MitCommandFrame:
    p_des: float
    v_des: float
    kp: float
    kd: float
    t_ff: float


@dataclass(frozen=True)
class MitFeedbackFrame:
    node_id: int
    p_meas: float
    v_meas: float
    t_meas: float


def pack_special_command(cmd: MitSpecialCommand) -> bytes:
    """Pack one of the 3 MIT Cheetah 8-byte special control frames."""
    return SPECIAL_PREFIX + bytes([cmd.value])


def pack_mit_command(cmd: MitCommandFrame) -> bytes:
    """Pack a MIT impedance command into an 8-byte CAN payload."""
    p = float_to_uint(cmd.p_des, P_MIN, P_MAX, 16)
    v = float_to_uint(cmd.v_des, V_MIN, V_MAX, 12)
    kp = float_to_uint(cmd.kp, KP_MIN, KP_MAX, 12)
    kd = float_to_uint(cmd.kd, KD_MIN, KD_MAX, 12)
    t = float_to_uint(cmd.t_ff, T_MIN, T_MAX, 12)

    return bytes(
        [
            (p >> 8) & 0xFF,
            p & 0xFF,
            (v >> 4) & 0xFF,
            ((v & 0x0F) << 4) | ((kp >> 8) & 0x0F),
            kp & 0xFF,
            (kd >> 4) & 0xFF,
            ((kd & 0x0F) << 4) | ((t >> 8) & 0x0F),
            t & 0xFF,
        ]
    )


def decode_mit_rx_frame(data: bytes) -> MitSpecialCommand | MitCommandFrame:
    """Decode an 8-byte Host -> Actuator MIT CAN payload.

    Always inspects the 7-byte ``0xFF`` special control prefix first so
    Enter/Exit/Zero frames can never be misinterpreted as maximum-torque commands.
    """
    if len(data) != 8:
        raise ValueError(f"Expected 8 bytes for MIT RX frame, got {len(data)}")
    if data[:7] == SPECIAL_PREFIX:
        try:
            return MitSpecialCommand(data[7])
        except ValueError as exc:
            raise ValueError(f"Unknown MIT special command byte: 0x{data[7]:02X}") from exc

    p = (data[0] << 8) | data[1]
    v = (data[2] << 4) | (data[3] >> 4)
    kp = ((data[3] & 0x0F) << 8) | data[4]
    kd = (data[5] << 4) | (data[6] >> 4)
    t = ((data[6] & 0x0F) << 8) | data[7]
    return MitCommandFrame(
        p_des=uint_to_float(p, P_MIN, P_MAX, 16),
        v_des=uint_to_float(v, V_MIN, V_MAX, 12),
        kp=uint_to_float(kp, KP_MIN, KP_MAX, 12),
        kd=uint_to_float(kd, KD_MIN, KD_MAX, 12),
        t_ff=uint_to_float(t, T_MIN, T_MAX, 12),
    )


def unpack_mit_command(data: bytes) -> MitCommandFrame:
    """Unpack an 8-byte MIT impedance CAN payload (rejects special control frames)."""
    decoded = decode_mit_rx_frame(data)
    if isinstance(decoded, MitSpecialCommand):
        raise ValueError(
            f"Received MIT special control frame {decoded.name}; use decode_mit_rx_frame()"
        )
    return decoded


def pack_mit_feedback(fb: MitFeedbackFrame) -> bytes:
    """Pack a 6-byte actuator telemetry CAN reply frame."""
    p = float_to_uint(fb.p_meas, P_MIN, P_MAX, 16)
    v = float_to_uint(fb.v_meas, V_MIN, V_MAX, 12)
    t = float_to_uint(fb.t_meas, T_MIN, T_MAX, 12)
    return bytes(
        [
            fb.node_id & 0xFF,
            (p >> 8) & 0xFF,
            p & 0xFF,
            (v >> 4) & 0xFF,
            ((v & 0x0F) << 4) | ((t >> 8) & 0x0F),
            t & 0xFF,
        ]
    )


def unpack_mit_feedback(data: bytes) -> MitFeedbackFrame:
    """Unpack a 6-byte actuator telemetry CAN reply frame."""
    if len(data) != 6:
        raise ValueError(f"Expected 6 bytes for MIT feedback, got {len(data)}")
    node_id = data[0]
    p = (data[1] << 8) | data[2]
    v = (data[3] << 4) | (data[4] >> 4)
    t = ((data[4] & 0x0F) << 8) | data[5]
    return MitFeedbackFrame(
        node_id=node_id,
        p_meas=uint_to_float(p, P_MIN, P_MAX, 16),
        v_meas=uint_to_float(v, V_MIN, V_MAX, 12),
        t_meas=uint_to_float(t, T_MIN, T_MAX, 12),
    )
