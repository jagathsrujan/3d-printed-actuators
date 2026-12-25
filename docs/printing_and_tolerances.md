# 3D Printing & Tolerance Calibration Guide

3D-printed actuators succeed or fail on **dimensional accuracy, wall strength, and low-friction meshing**. Every model in this repo reads clearances from `configs/print_profiles.yaml`.

---

## Print Orientation

All exported files under `outputs/<name>/parts/` are pre-oriented **flat on `Z = 0`** for support-free printing:

- **Gears & Cycloid Disc:** Print flat so tooth profiles lie in the XY plane for smooth involute/epitrochoid contours.
- **Harmonic Flexspline Cup:** Print closed output base on the build plate with the thin skirt and gear teeth growing upward. Do **not** enable supports.
- **Ring-Pin Housing (Cycloidal):** Print base-down so outer ring pins print vertically.

---

## Recommended Slicer Settings

| Setting | Rigid Gears / Housings (PLA+, PETG, PA-CF) | Harmonic Flexspline (TPU 95A / PA12) |
|---|---|---|
| Nozzle | 0.4 mm | 0.4 mm |
| Layer height | 0.16 – 0.20 mm | 0.16 mm |
| Wall loops (perimeters) | 4 – 5 (outer wall first for gear accuracy) | 3 – 4 (100% solid thin skirt) |
| Infill | 30 – 50% gyroid | 100% (skirt is pure perimeters) |
| Seam position | Aligned on non-contact face or random on gears | Random (avoids stiff vertical ridge in flexspline) |
| Elephant-foot compensation | 0.15 – 0.20 mm | 0.10 – 0.15 mm |
| Supports | None | None |

---

## Tuning Tolerances for Your Printer

If gears bind or feel sloppy after a test print, duplicate a profile in `configs/print_profiles.yaml` and tune:

- **`gear_backlash_mm`** (default `0.15 mm`): Increase by `+0.05 mm` if planetary/harmonic teeth bind; decrease to `0.10 mm` on well-tuned printers for tighter backlash.
- **`xy_clearance_mm`** (default `0.20 mm`): Controls bolt clearance, planet bore clearance, and cycloid disc-to-pin clearance.
- **`bearing_press_clearance_mm`** (default `0.12 mm`): Controls press-fit tightness for `608ZZ` bearings and dowel pins.
- **`shaft_clearance_mm`** (default `0.15 mm`): Controls NEMA 17 5 mm D-shaft fit.

### Lubrication & Break-In

1. Lightly deburr first-layer edges (especially gear roots and cycloid valleys).
2. Apply a thin film of **PTFE dry lube** or **plastic-safe silicone grease** (avoid petroleum greases on ABS/PC/some PETG blends).
3. Run the actuator unloaded at low speed (30–60 RPM input) for 5–10 minutes to burnish layer lines before loading.
