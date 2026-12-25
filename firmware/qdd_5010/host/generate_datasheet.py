"""Automated 4-panel QDD-5010 Actuator Engineering Datasheet generator.

Ingests dyno or simulator CSV telemetry logs produced by ``qdd_host.py`` and outputs:
  1. A publication-quality 4-panel PNG datasheet:
       - Panel 1: Torque vs. Phase Current (Iq) & Effective Kt linear fit
       - Panel 2: Output Backlash Hysteresis Loop (arcmin lost motion vs torque)
       - Panel 3: Closed-Loop Step Response (rise time, overshoot, bandwidth)
       - Panel 4: Thermal Rise Curve (temperature & RMS current over time)
  2. A deterministic JSON summary of extracted engineering metrics.

CLI example:
  python generate_datasheet.py --csv telemetry.csv --png datasheet.png --json metrics.json
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


@dataclass(frozen=True)
class DatasheetMetrics:
    sample_count: int
    kt_effective_nm_per_a: float
    kt_r2: float
    peak_torque_nm: float
    peak_current_a: float
    backlash_arcmin: float
    step_rise_time_ms: float
    step_overshoot_pct: float
    step_settling_time_ms: float
    estimated_bandwidth_hz: float
    temp_start_c: float
    temp_peak_c: float
    temp_rise_c: float
    vbus_mean_v: float


def load_telemetry_csv(csv_path: Path) -> dict[str, np.ndarray]:
    rows: list[dict[str, str]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            rows.append(row)
    if not rows:
        raise ValueError(f"Telemetry CSV is empty: {csv_path}")

    return {
        "time_s": np.array([float(r["time_s"]) for r in rows], dtype=np.float64),
        "phase": np.array([r.get("phase", "all") for r in rows], dtype=object),
        "q_des_rad": np.array([float(r["q_des_rad"]) for r in rows], dtype=np.float64),
        "q_motor_out_rad": np.array([float(r["q_motor_out_rad"]) for r in rows], dtype=np.float64),
        "q_out_rad": np.array([float(r["q_out_rad"]) for r in rows], dtype=np.float64),
        "dq_out_rad_s": np.array([float(r["dq_out_rad_s"]) for r in rows], dtype=np.float64),
        "iq_a": np.array([float(r["iq_a"]) for r in rows], dtype=np.float64),
        "tau_cmd_nm": np.array([float(r["tau_cmd_nm"]) for r in rows], dtype=np.float64),
        "tau_meas_nm": np.array([float(r["tau_meas_nm"]) for r in rows], dtype=np.float64),
        "vbus_v": np.array([float(r["vbus_v"]) for r in rows], dtype=np.float64),
        "temp_c": np.array([float(r["temp_c"]) for r in rows], dtype=np.float64),
    }


def _phase_mask(data: dict[str, np.ndarray], phase_name: str) -> np.ndarray:
    mask = data["phase"] == phase_name
    if np.any(mask):
        return mask
    return np.ones_like(data["time_s"], dtype=bool)


def compute_datasheet_metrics(data: dict[str, np.ndarray]) -> DatasheetMetrics:
    # 1. Torque vs Current linear fit (Kt)
    kt_mask = _phase_mask(data, "kt_ramp")
    iq_kt = data["iq_a"][kt_mask]
    tau_kt = data["tau_meas_nm"][kt_mask]
    if np.std(iq_kt) > 1e-6:
        slope, intercept = np.polyfit(iq_kt, tau_kt, 1)
        tau_pred = slope * iq_kt + intercept
        ss_res = float(np.sum((tau_kt - tau_pred) ** 2))
        ss_tot = float(np.sum((tau_kt - np.mean(tau_kt)) ** 2))
        r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 1.0
    else:
        slope, r2 = 0.0, 0.0

    # 2. Backlash hysteresis width (arcminutes)
    bl_mask = _phase_mask(data, "backlash")
    lost_motion_rad = data["q_motor_out_rad"][bl_mask] - data["q_out_rad"][bl_mask]
    lost_motion_arcmin = lost_motion_rad * (180.0 / math.pi) * 60.0
    backlash_arcmin = float(np.max(lost_motion_arcmin) - np.min(lost_motion_arcmin))

    # 3. Step response metrics (10-90% rise time, overshoot, 2% settling time, -3 dB bandwidth)
    step_mask = _phase_mask(data, "step")
    t_step = data["time_s"][step_mask]
    q_des = data["q_des_rad"][step_mask]
    q_out = data["q_out_rad"][step_mask]

    rise_time_ms = 0.0
    overshoot_pct = 0.0
    settling_time_ms = 0.0
    bandwidth_hz = 0.0

    if len(t_step) >= 5:
        q_init = float(q_des[0])
        q_final = float(q_des[-1])
        step_amp = q_final - q_init
        if abs(step_amp) > 1e-3:
            step_indices = np.where(np.abs(q_des - q_init) > 0.5 * abs(step_amp))[0]
            if len(step_indices) > 0:
                idx0 = int(step_indices[0])
                t0 = float(t_step[idx0])
                y = (q_out[idx0:] - q_init) / step_amp
                t_rel = t_step[idx0:] - t0

                i10 = np.where(y >= 0.10)[0]
                i90 = np.where(y >= 0.90)[0]
                if len(i10) > 0 and len(i90) > 0 and i90[0] >= i10[0]:
                    tr_s = float(t_rel[i90[0]] - t_rel[i10[0]])
                    rise_time_ms = tr_s * 1000.0
                    if tr_s > 1e-6:
                        bandwidth_hz = 0.35 / tr_s

                y_peak = float(np.max(y))
                overshoot_pct = max(0.0, (y_peak - 1.0) * 100.0)

                out_of_band = np.where(np.abs(y - 1.0) > 0.02)[0]
                if len(out_of_band) > 0 and out_of_band[-1] + 1 < len(t_rel):
                    settling_time_ms = float(t_rel[out_of_band[-1] + 1]) * 1000.0
                elif len(out_of_band) == 0:
                    settling_time_ms = 0.0
                else:
                    settling_time_ms = float(t_rel[-1]) * 1000.0

    # 4. Thermal & supply metrics
    temp = data["temp_c"]
    temp_start_c = float(temp[0])
    temp_peak_c = float(np.max(temp))

    return DatasheetMetrics(
        sample_count=int(len(data["time_s"])),
        kt_effective_nm_per_a=round(float(slope), 5),
        kt_r2=round(float(r2), 6),
        peak_torque_nm=round(float(np.max(np.abs(data["tau_meas_nm"]))), 4),
        peak_current_a=round(float(np.max(np.abs(data["iq_a"]))), 4),
        backlash_arcmin=round(backlash_arcmin, 3),
        step_rise_time_ms=round(rise_time_ms, 2),
        step_overshoot_pct=round(overshoot_pct, 2),
        step_settling_time_ms=round(settling_time_ms, 2),
        estimated_bandwidth_hz=round(bandwidth_hz, 2),
        temp_start_c=round(temp_start_c, 2),
        temp_peak_c=round(temp_peak_c, 2),
        temp_rise_c=round(temp_peak_c - temp_start_c, 2),
        vbus_mean_v=round(float(np.mean(data["vbus_v"])), 2),
    )


def generate_datasheet(
    csv_path: Path,
    png_path: Path,
    json_path: Path | None = None,
    title: str = "QDD-5010 (6.5:1) Actuator Engineering Datasheet",
) -> DatasheetMetrics:
    data = load_telemetry_csv(csv_path)
    metrics = compute_datasheet_metrics(data)

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.8), dpi=150)
    fig.patch.set_facecolor("#0f172a")
    fig.suptitle(title, color="#f8fafc", fontsize=15, fontweight="bold", y=0.97)

    panel_bg = "#1e293b"
    grid_color = "#334155"
    text_color = "#e2e8f0"

    for ax in axes.flat:
        ax.set_facecolor(panel_bg)
        ax.grid(True, color=grid_color, linestyle="--", linewidth=0.7, alpha=0.8)
        ax.tick_params(colors=text_color, labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#475569")

    # Panel 1: Torque vs Current & Kt
    ax1 = axes[0, 0]
    kt_mask = _phase_mask(data, "kt_ramp")
    iq_kt = data["iq_a"][kt_mask]
    tau_kt = data["tau_meas_nm"][kt_mask]
    ax1.scatter(iq_kt, tau_kt, s=12, color="#38bdf8", alpha=0.75, label="Measured")
    if len(iq_kt) >= 2:
        x_line = np.linspace(float(np.min(iq_kt)), float(np.max(iq_kt)), 100)
        ax1.plot(
            x_line,
            metrics.kt_effective_nm_per_a * x_line,
            color="#f59e0b",
            linewidth=2.0,
            label=f"Fit: Kt = {metrics.kt_effective_nm_per_a:.4f} N·m/A (R²={metrics.kt_r2:.4f})",
        )
    ax1.set_title("1. Torque vs. Phase Current & Effective Kt", color="#f8fafc", fontsize=11, fontweight="bold")
    ax1.set_xlabel("q-axis Current Iq [A]", color=text_color)
    ax1.set_ylabel("Output Torque [N·m]", color=text_color)
    ax1.legend(facecolor="#0f172a", edgecolor="#475569", labelcolor=text_color, fontsize=8.5)

    # Panel 2: Backlash Hysteresis Loop (arcmin)
    ax2 = axes[0, 1]
    bl_mask = _phase_mask(data, "backlash")
    lost_arcmin = (data["q_motor_out_rad"][bl_mask] - data["q_out_rad"][bl_mask]) * (180.0 / math.pi) * 60.0
    tau_bl = data["tau_meas_nm"][bl_mask]
    ax2.plot(tau_bl, lost_arcmin, color="#34d399", linewidth=1.8, label="Hysteresis Loop")
    ax2.axhline(0.0, color="#64748b", linewidth=0.8)
    ax2.axvline(0.0, color="#64748b", linewidth=0.8)
    bl_pad = max(3.5, 0.45 * float(np.max(np.abs(lost_arcmin))) if len(lost_arcmin) else 3.5)
    ax2.set_ylim(float(np.min(lost_arcmin)) - bl_pad, float(np.max(lost_arcmin)) + bl_pad)
    ax2.text(
        0.50,
        0.50,
        f"Total Backlash: {metrics.backlash_arcmin:.2f} arcmin",
        transform=ax2.transAxes,
        ha="center",
        va="center",
        color="#f8fafc",
        fontsize=9.5,
        bbox={"facecolor": "#0f172a", "edgecolor": "#34d399", "boxstyle": "round,pad=0.4"},
    )
    ax2.set_title("2. Gearbox Backlash Hysteresis Loop", color="#f8fafc", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Output Torque [N·m]", color=text_color)
    ax2.set_ylabel("Lost Motion (q_motor/R - q_out) [arcmin]", color=text_color)
    ax2.legend(loc="upper right", facecolor="#0f172a", edgecolor="#475569", labelcolor=text_color, fontsize=8.5)

    # Panel 3: Step Response & Bandwidth
    ax3 = axes[1, 0]
    step_mask = _phase_mask(data, "step")
    t_step = data["time_s"][step_mask]
    t_rel = t_step - t_step[0]
    ax3.plot(t_rel * 1000.0, data["q_des_rad"][step_mask], "--", color="#94a3b8", linewidth=1.5, label="Target q_des")
    ax3.plot(t_rel * 1000.0, data["q_out_rad"][step_mask], color="#a78bfa", linewidth=2.0, label="Output q_out")
    ax3.text(
        0.48,
        0.16,
        f"Rise (10-90%): {metrics.step_rise_time_ms:.1f} ms\n"
        f"Overshoot: {metrics.step_overshoot_pct:.1f}%\n"
        f"Bandwidth: {metrics.estimated_bandwidth_hz:.1f} Hz",
        transform=ax3.transAxes,
        color="#f8fafc",
        fontsize=8.5,
        bbox={"facecolor": "#0f172a", "edgecolor": "#a78bfa", "boxstyle": "round,pad=0.35"},
    )
    ax3.set_title("3. Closed-Loop Step Response & Bandwidth", color="#f8fafc", fontsize=11, fontweight="bold")
    ax3.set_xlabel("Time [ms]", color=text_color)
    ax3.set_ylabel("Output Angle [rad]", color=text_color)
    ax3.legend(loc="lower right", facecolor="#0f172a", edgecolor="#475569", labelcolor=text_color, fontsize=8.5)

    # Panel 4: Thermal Rise Curve
    ax4 = axes[1, 1]
    t_all = data["time_s"] - data["time_s"][0]
    ax4.plot(t_all, data["temp_c"], color="#fb7185", linewidth=2.0, label="Board NTC Temp [°C]")
    ax4.axhline(80.0, color="#ef4444", linestyle=":", linewidth=1.3, label="Fault Limit (80 °C)")
    ax4.set_ylim(20.0, max(86.0, float(np.max(data["temp_c"])) + 8.0))
    ax4.text(
        0.04,
        0.72,
        f"Start: {metrics.temp_start_c:.1f} °C | Peak: {metrics.temp_peak_c:.1f} °C\n"
        f"ΔT: +{metrics.temp_rise_c:.2f} °C | Vbus: {metrics.vbus_mean_v:.1f} V",
        transform=ax4.transAxes,
        color="#f8fafc",
        fontsize=8.5,
        bbox={"facecolor": "#0f172a", "edgecolor": "#fb7185", "boxstyle": "round,pad=0.35"},
    )
    ax4.set_title("4. Thermal Rise Curve", color="#f8fafc", fontsize=11, fontweight="bold")
    ax4.set_xlabel("Elapsed Time [s]", color=text_color)
    ax4.set_ylabel("Temperature [°C]", color=text_color)
    ax4.legend(loc="center right", facecolor="#0f172a", edgecolor="#475569", labelcolor=text_color, fontsize=8.5)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, facecolor=fig.get_facecolor())
    plt.close(fig)

    if json_path is not None:
        json_path.parent.mkdir(parents=True, exist_ok=True)
        json_path.write_text(json.dumps(asdict(metrics), indent=2) + "\n", encoding="utf-8")

    return metrics


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate QDD-5010 4-panel Actuator Datasheet PNG & JSON")
    parser.add_argument("--csv", type=Path, required=True, help="Input telemetry CSV path")
    parser.add_argument("--png", type=Path, required=True, help="Output 4-panel datasheet PNG path")
    parser.add_argument("--json", type=Path, default=None, help="Optional output metrics JSON path")
    parser.add_argument("--title", default="QDD-5010 (6.5:1) Actuator Engineering Datasheet")
    args = parser.parse_args(argv)

    metrics = generate_datasheet(args.csv, args.png, args.json, title=args.title)
    print(json.dumps(asdict(metrics), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
