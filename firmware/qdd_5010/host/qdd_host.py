"""Host Python controller, MIT CAN transport, and deterministic physics loopback for QDD-5010.

Supports two backends:
  - ``sim``: Built-in deterministic physics simulator (6.5:1 planetary + 5010 360KV
    + gearbox backlash + thermal model) that exercises the exact 8-byte/6-byte
    MIT CAN binary codec end-to-end with zero hardware required.
  - ``socketcan`` / ``slcan`` / any ``python-can`` interface (lazy-imported when
    selected on a real bench/robot host).

CLI examples:
  python qdd_host.py --backend sim --mode characterize --output telemetry.csv
  python qdd_host.py --backend sim --mode step --step-rad 1.0 --output step.csv
  python qdd_host.py --backend socketcan --channel can0 --node-id 1 --mode spring --output spring.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

try:
    from .mit_can_codec import (
        ENTER_MOTOR_MODE_FRAME,
        EXIT_MOTOR_MODE_FRAME,
        ZERO_SENSOR_FRAME,
        MitCommandFrame,
        MitFeedbackFrame,
        MitSpecialCommand,
        decode_mit_rx_frame,
        pack_mit_command,
        pack_mit_feedback,
        unpack_mit_feedback,
    )
except ImportError:  # pragma: no cover - direct script execution
    from mit_can_codec import (  # type: ignore[no-redef]
        ENTER_MOTOR_MODE_FRAME,
        EXIT_MOTOR_MODE_FRAME,
        ZERO_SENSOR_FRAME,
        MitCommandFrame,
        MitFeedbackFrame,
        MitSpecialCommand,
        decode_mit_rx_frame,
        pack_mit_command,
        pack_mit_feedback,
        unpack_mit_feedback,
    )

CSV_FIELDS = (
    "time_s",
    "phase",
    "q_des_rad",
    "q_motor_out_rad",
    "q_out_rad",
    "dq_out_rad_s",
    "iq_a",
    "tau_cmd_nm",
    "tau_meas_nm",
    "vbus_v",
    "temp_c",
)


@dataclass(frozen=True)
class TelemetrySample:
    time_s: float
    phase: str
    q_des_rad: float
    q_motor_out_rad: float
    q_out_rad: float
    dq_out_rad_s: float
    iq_a: float
    tau_cmd_nm: float
    tau_meas_nm: float
    vbus_v: float
    temp_c: float


class CanBackend(Protocol):
    """Minimal synchronous request/reply CAN transport interface."""

    def exchange(self, node_id: int, payload: bytes, dt_s: float = 0.002) -> bytes:
        """Send an 8-byte MIT CAN payload to ``node_id`` and return the 6-byte reply."""

    def read_extra_telemetry(self) -> tuple[float, float, float, float]:
        """Return (q_out_rad, iq_a, vbus_v, temp_c) from simulator or diagnostic frames."""

    def set_external_torque(self, tau_ext_nm: float) -> None:
        """Apply an external disturbance/dyno torque (no-op on real hardware)."""

    def close(self) -> None:
        """Release bus resources."""


@dataclass
class QddPhysicsParams:
    """Representative QDD-5010 (5010 360KV + 6.5:1 planetary) physical model."""

    gear_ratio: float = 6.5
    motor_kv: float = 360.0
    phase_resistance_ohm: float = 0.18
    gear_efficiency: float = 0.92
    current_limit_a: float = 15.0
    inertia_out_kgm2: float = 0.0032
    viscous_damping_nms_rad: float = 0.018
    coulomb_friction_nm: float = 0.035
    backlash_half_rad: float = math.radians(6.5 / 60.0)  # 13.0 arcmin total deadzone
    ambient_temp_c: float = 25.0
    thermal_cap_j_per_c: float = 18.0
    thermal_res_c_per_w: float = 6.5
    vbus_v: float = 24.0

    @property
    def kt_motor(self) -> float:
        return 8.27 / self.motor_kv

    @property
    def kt_output(self) -> float:
        return self.kt_motor * self.gear_ratio * self.gear_efficiency


class SimulatedQddBackend:
    """Deterministic QDD-5010 physics simulator speaking raw 8B/6B MIT CAN bytes."""

    def __init__(self, node_id: int = 1, params: QddPhysicsParams | None = None) -> None:
        self.node_id = node_id
        self.params = params or QddPhysicsParams()
        self.armed = False
        self.q_motor_out_rad = 0.0  # Motor encoder angle divided by gear ratio
        self.q_out_rad = 0.0        # Output shaft angle (includes backlash deadzone)
        self.dq_out_rad_s = 0.0
        self.q_zero_offset = 0.0
        self.iq_a = 0.0
        self.tau_meas_nm = 0.0
        self.temp_c = self.params.ambient_temp_c
        self.tau_ext_nm = 0.0
        self._active_cmd = MitCommandFrame(0.0, 0.0, 0.0, 0.0, 0.0)

    def set_external_torque(self, tau_ext_nm: float) -> None:
        self.tau_ext_nm = float(tau_ext_nm)

    def _step_physics(self, dt_s: float) -> None:
        p = self.params
        substeps = max(1, int(math.ceil(dt_s / 0.0005)))
        h = dt_s / substeps

        for _ in range(substeps):
            q_rel = self.q_motor_out_rad - self.q_zero_offset
            if self.armed:
                tau_des = (
                    self._active_cmd.kp * (self._active_cmd.p_des - q_rel)
                    + self._active_cmd.kd * (self._active_cmd.v_des - self.dq_out_rad_s)
                    + self._active_cmd.t_ff
                )
                iq_cmd = tau_des / (p.gear_ratio * p.kt_motor)
                self.iq_a = max(-p.current_limit_a, min(p.current_limit_a, iq_cmd))
            else:
                self.iq_a = 0.0

            tau_em_out = self.iq_a * p.kt_output
            self.tau_meas_nm = tau_em_out

            # Viscous + smooth Coulomb friction
            tau_fric = (
                p.viscous_damping_nms_rad * self.dq_out_rad_s
                + p.coulomb_friction_nm * math.tanh(self.dq_out_rad_s / 0.15)
            )
            ddq = (tau_em_out + self.tau_ext_nm - tau_fric) / p.inertia_out_kgm2
            self.dq_out_rad_s += ddq * h
            self.q_motor_out_rad += self.dq_out_rad_s * h

            # Backlash contact model between motor-side and output shaft
            delta = self.q_motor_out_rad - self.q_out_rad
            if delta > p.backlash_half_rad:
                self.q_out_rad = self.q_motor_out_rad - p.backlash_half_rad
            elif delta < -p.backlash_half_rad:
                self.q_out_rad = self.q_motor_out_rad + p.backlash_half_rad

            # First-order lumped thermal model (3-phase copper + switching loss)
            p_loss_w = 1.5 * (self.iq_a ** 2) * p.phase_resistance_ohm + (0.45 if self.armed else 0.1)
            dtemp = (p_loss_w - (self.temp_c - p.ambient_temp_c) / p.thermal_res_c_per_w) / p.thermal_cap_j_per_c
            self.temp_c += dtemp * h

    def exchange(self, node_id: int, payload: bytes, dt_s: float = 0.002) -> bytes:
        if node_id != self.node_id:
            raise ValueError(f"Simulated backend configured for node_id={self.node_id}, got {node_id}")
        decoded = decode_mit_rx_frame(payload)
        if isinstance(decoded, MitSpecialCommand):
            if decoded is MitSpecialCommand.ENTER_MOTOR_MODE:
                self.armed = True
                self._active_cmd = MitCommandFrame(
                    p_des=self.q_motor_out_rad - self.q_zero_offset,
                    v_des=0.0,
                    kp=0.0,
                    kd=0.0,
                    t_ff=0.0,
                )
            elif decoded is MitSpecialCommand.EXIT_MOTOR_MODE:
                self.armed = False
                self.iq_a = 0.0
            elif decoded is MitSpecialCommand.ZERO_SENSOR:
                self.q_zero_offset = self.q_motor_out_rad
                self.q_out_rad = self.q_motor_out_rad
        else:
            self._active_cmd = decoded

        self._step_physics(dt_s)
        fb = MitFeedbackFrame(
            node_id=self.node_id,
            p_meas=self.q_motor_out_rad - self.q_zero_offset,
            v_meas=self.dq_out_rad_s,
            t_meas=self.tau_meas_nm,
        )
        return pack_mit_feedback(fb)

    def read_extra_telemetry(self) -> tuple[float, float, float, float]:
        return (
            self.q_out_rad - self.q_zero_offset,
            self.iq_a,
            self.params.vbus_v,
            self.temp_c,
        )

    def close(self) -> None:
        self.armed = False


class PythonCanBackend:
    """Real hardware CAN backend powered by optional ``python-can``."""

    def __init__(
        self,
        interface: str = "socketcan",
        channel: str = "can0",
        bitrate: int = 1_000_000,
        master_id: int = 0x00,
        timeout_s: float = 0.05,
        gear_ratio: float = 6.5,
        motor_kv: float = 360.0,
    ) -> None:
        try:
            import can  # type: ignore[import-not-found]
        except ImportError as exc:  # pragma: no cover - hardware only
            raise RuntimeError(
                "python-can is required for hardware CAN backends. "
                "Install with: pip install python-can"
            ) from exc

        self._can = can
        self._bus = can.interface.Bus(interface=interface, channel=channel, bitrate=bitrate)
        self._master_id = master_id
        self._timeout_s = timeout_s
        self._kt_out = (8.27 / motor_kv) * gear_ratio
        self._last_fb = MitFeedbackFrame(0, 0.0, 0.0, 0.0)
        self._vbus_v = 24.0
        self._temp_c = 25.0

    def set_external_torque(self, tau_ext_nm: float) -> None:
        _ = tau_ext_nm  # Physical load is applied on the dyno rig

    def exchange(self, node_id: int, payload: bytes, dt_s: float = 0.002) -> bytes:
        msg = self._can.Message(
            arbitration_id=node_id,
            data=payload,
            is_extended_id=False,
        )
        self._bus.send(msg)
        deadline = time.monotonic() + self._timeout_s
        diag_id = 0x100 + node_id
        while time.monotonic() < deadline:
            rx = self._bus.recv(timeout=max(0.001, deadline - time.monotonic()))
            if rx is None:
                break
            if rx.arbitration_id == diag_id and len(rx.data) == 8:
                vbus_mv = rx.data[2] | (rx.data[3] << 8)
                temp_raw = rx.data[4] | (rx.data[5] << 8)
                if temp_raw >= 0x8000:
                    temp_raw -= 0x10000
                self._vbus_v = vbus_mv / 1000.0
                self._temp_c = temp_raw / 10.0
            elif rx.arbitration_id == self._master_id and len(rx.data) == 6 and rx.data[0] == node_id:
                raw = bytes(rx.data)
                self._last_fb = unpack_mit_feedback(raw)
                return raw
        raise TimeoutError(f"Timed out waiting for MIT CAN reply from node_id={node_id}")

    def read_extra_telemetry(self) -> tuple[float, float, float, float]:
        iq_est = self._last_fb.t_meas / self._kt_out if self._kt_out > 0 else 0.0
        return (self._last_fb.p_meas, iq_est, self._vbus_v, self._temp_c)

    def close(self) -> None:
        self._bus.shutdown()


class QddHostController:
    """High-level QDD-5010 host controller with test routines and CSV telemetry."""

    def __init__(self, backend: CanBackend, node_id: int = 1, real_time: bool = False) -> None:
        self.backend = backend
        self.node_id = node_id
        self.real_time = real_time

    def enter_motor_mode(self) -> MitFeedbackFrame:
        return unpack_mit_feedback(self.backend.exchange(self.node_id, ENTER_MOTOR_MODE_FRAME))

    def exit_motor_mode(self) -> MitFeedbackFrame:
        return unpack_mit_feedback(self.backend.exchange(self.node_id, EXIT_MOTOR_MODE_FRAME))

    def zero_sensor(self) -> MitFeedbackFrame:
        return unpack_mit_feedback(self.backend.exchange(self.node_id, ZERO_SENSOR_FRAME))

    def send_impedance(
        self,
        p_des: float,
        v_des: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
        t_ff: float = 0.0,
        dt_s: float = 0.002,
    ) -> MitFeedbackFrame:
        cmd = MitCommandFrame(p_des=p_des, v_des=v_des, kp=kp, kd=kd, t_ff=t_ff)
        raw_reply = self.backend.exchange(self.node_id, pack_mit_command(cmd), dt_s=dt_s)
        return unpack_mit_feedback(raw_reply)

    def _record_step(
        self,
        t_s: float,
        phase: str,
        p_des: float,
        v_des: float,
        kp: float,
        kd: float,
        t_ff: float,
        dt_s: float,
    ) -> TelemetrySample:
        fb = self.send_impedance(p_des=p_des, v_des=v_des, kp=kp, kd=kd, t_ff=t_ff, dt_s=dt_s)
        q_out, iq_a, vbus_v, temp_c = self.backend.read_extra_telemetry()
        tau_cmd = kp * (p_des - fb.p_meas) + kd * (v_des - fb.v_meas) + t_ff
        if self.real_time:
            time.sleep(dt_s)
        return TelemetrySample(
            time_s=t_s,
            phase=phase,
            q_des_rad=p_des,
            q_motor_out_rad=fb.p_meas,
            q_out_rad=q_out,
            dq_out_rad_s=fb.v_meas,
            iq_a=iq_a,
            tau_cmd_nm=tau_cmd,
            tau_meas_nm=fb.t_meas,
            vbus_v=vbus_v,
            temp_c=temp_c,
        )

    def run_step_response(
        self,
        step_rad: float = 1.0,
        kp: float = 12.0,
        kd: float = 0.35,
        duration_s: float = 0.8,
        rate_hz: float = 500.0,
    ) -> list[TelemetrySample]:
        dt_s = 1.0 / rate_hz
        n_steps = int(round(duration_s * rate_hz))
        step_start = int(round(0.1 * rate_hz))
        samples: list[TelemetrySample] = []

        self.zero_sensor()
        self.enter_motor_mode()
        self.backend.set_external_torque(0.0)
        for i in range(n_steps):
            t_s = i * dt_s
            p_des = step_rad if i >= step_start else 0.0
            samples.append(self._record_step(t_s, "step", p_des, 0.0, kp, kd, 0.0, dt_s))
        self.exit_motor_mode()
        return samples

    def run_virtual_spring_test(
        self,
        kp: float = 10.0,
        kd: float = 0.25,
        sweep_torque_nm: float = 1.2,
        duration_s: float = 2.0,
        rate_hz: float = 250.0,
    ) -> list[TelemetrySample]:
        dt_s = 1.0 / rate_hz
        n_steps = int(round(duration_s * rate_hz))
        samples: list[TelemetrySample] = []

        self.zero_sensor()
        self.enter_motor_mode()
        for i in range(n_steps):
            t_s = i * dt_s
            tau_ext = sweep_torque_nm * math.sin(2.0 * math.pi * t_s / duration_s)
            self.backend.set_external_torque(tau_ext)
            samples.append(self._record_step(t_s, "backlash", 0.0, 0.0, kp, kd, 0.0, dt_s))
        self.backend.set_external_torque(0.0)
        self.exit_motor_mode()
        return samples

    def run_full_characterization(self, rate_hz: float = 250.0) -> list[TelemetrySample]:
        """Run a 4-phase dyno characterization sweep (kt, backlash, step, thermal)."""
        dt_s = 1.0 / rate_hz
        samples: list[TelemetrySample] = []
        t_cursor = 0.0

        self.zero_sensor()
        self.enter_motor_mode()

        # Phase 1: Torque vs Current ramp (open-loop feedforward torque sweep, locked-rotor style load)
        n_kt = int(round(1.0 * rate_hz))
        for i in range(n_kt):
            frac = i / max(1, n_kt - 1)
            t_ff = -1.8 + 3.6 * frac
            self.backend.set_external_torque(-t_ff * 0.92)  # Dyno reaction brake
            samples.append(self._record_step(t_cursor, "kt_ramp", 0.0, 0.0, 0.0, 0.05, t_ff, dt_s))
            t_cursor += dt_s

        # Phase 2: Backlash hysteresis cycle (sinusoidal torque reversal at zero target)
        self.zero_sensor()
        n_bl = int(round(1.6 * rate_hz))
        for i in range(n_bl):
            theta = 2.0 * math.pi * (i / max(1, n_bl - 1))
            tau_ext = 1.2 * math.sin(theta)
            self.backend.set_external_torque(tau_ext)
            samples.append(self._record_step(t_cursor, "backlash", 0.0, 0.0, 14.0, 0.35, 0.0, dt_s))
            t_cursor += dt_s

        # Phase 3: Closed-loop step response (0 -> 1.0 rad)
        self.backend.set_external_torque(0.0)
        self.zero_sensor()
        n_step = int(round(0.8 * rate_hz))
        step_idx = int(round(0.1 * rate_hz))
        for i in range(n_step):
            p_des = 1.0 if i >= step_idx else 0.0
            samples.append(self._record_step(t_cursor, "step", p_des, 0.0, 12.0, 0.35, 0.0, dt_s))
            t_cursor += dt_s

        # Phase 4: Sustained thermal load soak (~1.5 N*m continuous output load)
        n_therm = int(round(3.0 * rate_hz))
        for _ in range(n_therm):
            self.backend.set_external_torque(-1.5)
            samples.append(self._record_step(t_cursor, "thermal", 1.0, 0.0, 10.0, 0.25, 1.5, dt_s))
            t_cursor += dt_s

        self.backend.set_external_torque(0.0)
        self.exit_motor_mode()
        return samples


def write_telemetry_csv(samples: list[TelemetrySample], output_path: Path) -> Path:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(CSV_FIELDS)
        for s in samples:
            writer.writerow(
                [
                    f"{s.time_s:.6f}",
                    s.phase,
                    f"{s.q_des_rad:.6f}",
                    f"{s.q_motor_out_rad:.6f}",
                    f"{s.q_out_rad:.6f}",
                    f"{s.dq_out_rad_s:.6f}",
                    f"{s.iq_a:.6f}",
                    f"{s.tau_cmd_nm:.6f}",
                    f"{s.tau_meas_nm:.6f}",
                    f"{s.vbus_v:.3f}",
                    f"{s.temp_c:.3f}",
                ]
            )
    return output_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="QDD-5010 MIT CAN Host Controller & Simulator")
    parser.add_argument("--backend", choices=("sim", "socketcan", "slcan"), default="sim")
    parser.add_argument("--channel", default="can0", help="CAN channel (for hardware backends)")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    parser.add_argument("--node-id", type=int, default=1)
    parser.add_argument("--mode", choices=("step", "spring", "characterize"), default="characterize")
    parser.add_argument("--step-rad", type=float, default=1.0)
    parser.add_argument("--kp", type=float, default=12.0)
    parser.add_argument("--kd", type=float, default=0.35)
    parser.add_argument("--rate-hz", type=float, default=250.0)
    parser.add_argument("--output", type=Path, required=True, help="Output CSV telemetry path")
    args = parser.parse_args(argv)

    if args.backend == "sim":
        backend: CanBackend = SimulatedQddBackend(node_id=args.node_id)
        real_time = False
    else:
        backend = PythonCanBackend(interface=args.backend, channel=args.channel, bitrate=args.bitrate)
        real_time = True

    ctrl = QddHostController(backend=backend, node_id=args.node_id, real_time=real_time)
    try:
        if args.mode == "step":
            samples = ctrl.run_step_response(
                step_rad=args.step_rad, kp=args.kp, kd=args.kd, rate_hz=args.rate_hz
            )
        elif args.mode == "spring":
            samples = ctrl.run_virtual_spring_test(kp=args.kp, kd=args.kd, rate_hz=args.rate_hz)
        else:
            samples = ctrl.run_full_characterization(rate_hz=args.rate_hz)
        write_telemetry_csv(samples, args.output)
    finally:
        backend.close()

    print(f"Wrote {len(samples)} telemetry samples to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
