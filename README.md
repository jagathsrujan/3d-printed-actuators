# 3D Printed Actuators

Parametric, 3D-printable rotary actuators engineered in Python with [`build123d`](https://build123d.readthedocs.io/) for a **seamless cloud-to-PC CAD workflow**.

Design, iterate, verify watertight meshes, and export exact B-Rep **`.step`** (for Fusion 360 / FreeCAD / Onshape) plus slicer-ready **`.stl`** and **`.3mf`** files right from a headless remote cloud environment—then clone onto your PC whenever you want interactive 3D CAD viewing or direct slicing.

---

## Flagship Build: `QDD-5010` (Startup-Grade Quasi-Direct Drive)

Our locked flagship actuator targets modern robotics (arms, quadrupeds, cobots) on an Indian student/startup budget (**~₹4,850–₹5,920/joint**):

- **Motor:** `5010 360KV` pancake BLDC (`12N14P`, 7 pole pairs, 4 mm shaft, 16×19 mm M3 mount)
- **Driver + MCU + CAN:** `ST B-G431B-ESC1` (`STM32G431CB` 170 MHz + CORDIC, 40A MOSFETs, 3-shunt current sense, onboard 1 Mbps `FDCAN1`, Page-63 CRC32 Flash calibration)
- **Encoder:** `MT6701` 14-bit magnetic encoder (ABZ quadrature → STM32 `TIM4` on `J8` `PB6/PB7`, Z-index EXTI on `PB8`) + `Ø6×2.5 mm` N35 diametric magnet (`1.25 mm` verified air gap)
- **Gearbox & Output:** **6.5:1** zero-undercut profile-shifted planetary (`12T / 27T / 66T`, `m = 1.25 mm`, `x = +0.35 / -0.35`, `SF_PETG = 4.33`) + straddle-mounted 2-plate carrier + **`6808ZZ` (40×52×7 mm)** bearing w/ inner-race relief step + two-stage India-stocked `M3×35`/`M3×50` fasteners (10 support-free printable parts, `0.000 mm³` B-Rep collisions)
- **Firmware & Host Tools:** PlatformIO (`ststm32@19.7.1`) + SimpleFOC 25 kHz FOC + native `FDCAN1` **MIT Cheetah impedance control** + VBUS/NTC/watchdog `SafetySupervisor` → [`firmware/qdd_5010/`](firmware/qdd_5010/README.md)

![QDD-5010 Preview](docs/images/qdd5010_preview.png)

---

## Phase 2 Bench Dynamometer & Automated Datasheet Pipeline

Measure real stall/continuous torque, backlash (arcmin), step bandwidth, and thermal rise for **~₹1,058** in domestic Indian electronics (`ESP32 + HX711/10 kg load cell + MT6701 + SN65HVD230`) + 4 support-free 3D-printed parts (`actuators build dyno`):

| 3D-Printed HX711/10 kg Dyno Rig (`dyno`) | Automated 4-Panel Datasheet Output (`generate_datasheet.py`) |
|---|---|
| ![Dyno Preview](docs/images/dyno_preview.png) | ![Sample Datasheet](firmware/qdd_5010/host/sample_datasheet_sim.png) |

---

## Included Parametric Assemblies

| Target | Default Ratio | Hardware Stack | Printable Parts | Key Strength |
|---|---:|---|---|---|
| **QDD-5010 BLDC** (`qdd5010`) | **6.5:1** (`12 / 27 / 66`, `m=1.25`, `x=±0.35`) | `5010 360KV` + `B-G431B-ESC1` + `MT6701` + `6808ZZ` | 10 parts (straddle carrier, 2-tier rear bay, L-cradle) | Backdrivable QDD w/ FOC torque/impedance, 1 Mbps CAN, India fasteners `<=50 mm` |
| **QDD-5010 Dyno Rig** (`dyno`) | **1:1** (`100 mm` arm) | `10 kg` HX711 load cell + output `MT6701` + ESP32 | 4 parts (base cradle, 100 mm arm, anvil, encoder bridge) | Real N·m, arcmin backlash, step response & thermal characterization |
| **Planetary Gearbox** (`planetary`) | **5:1** (`12 / 18 / 48`, `α=25°`, 3 planets) | NEMA 17 (5 mm D-shaft) | 5 parts (scalloped bolt bosses, zero undercut) | High efficiency, compact, support-free in PLA/PETG/PA-CF |
| **Cycloidal Drive** (`cycloidal`) | **11:1** (11 lobes, 12 ring pins, 1.5 mm ecc.) | NEMA 17 + 2× `6800ZZ` bearings | 4 parts (`48 pts/lobe` disc, thick eccentric boss) | High torque density, shock resistance, near-zero backlash |
| **Harmonic (Strain-Wave) Drive** (`harmonic`) | **30:1** (60/62 stub teeth, `4× 625ZZ` WG) | NEMA 17 (5 mm D-shaft) | 3 parts (34 mm cup, 50° bevel, centered `4× 625ZZ` WG) | ~96.5% WG efficiency, `83%` tooth backing, zero shield rub, PA12/TPU safe |

### Starter NEMA 17 Previews (Generated Headlessly)

| Planetary Gearbox (5:1) | Cycloidal Drive (11:1) | Harmonic Drive (30:1) |
|---|---|---|
| ![Planetary Preview](docs/images/planetary_preview.png) | ![Cycloidal Preview](docs/images/cycloidal_preview.png) | ![Harmonic Preview](docs/images/harmonic_preview.png) |

---

## Quickstart (Cloud or PC)

```bash
git clone https://github.com/jagathsrujan/3d-printed-actuators.git
cd 3d-printed-actuators

python3 -m venv .venv
source .venv/bin/activate        # On Windows PowerShell: .venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

### Build CAD Files, Verify Printability, and Render Previews

```bash
# Build all three actuators (exports bed-ready .stl, .step, .3mf, assembly .step, and BOM.md)
actuators build all --render --verify

# Build a single actuator with a specific print tolerance profile
actuators build planetary --profile petg_functional --verify

# Build from a custom YAML configuration
actuators build cycloidal --config configs/cycloidal_default.yaml --out outputs --render

# Inspect gear ratios, dimensions, and part list as JSON
actuators info all

# Run kinematic & watertight mesh test suite
pytest
```

Generated files appear under `outputs/<actuator_name>/`:
- `parts/*.stl` & `parts/*.3mf` — oriented flat on `Z = 0`, ready to drop into OrcaSlicer / Bambu Studio / PrusaSlicer / Cura
- `parts/*.step` & `assembly/*_assembly.step` — exact NURBS CAD for Fusion 360, FreeCAD, SolidWorks, or Onshape
- `BOM.md` & `bom.json` — printed part list (with estimated filament mass) + off-the-shelf fastener & bearing list

---

## Shifting from Cloud to PC

See [`docs/cloud_to_pc_workflow.md`](docs/cloud_to_pc_workflow.md) for the full guide. In short, you have three zero-friction options on your PC:

1. **Direct Slicing via GitHub Actions Artifacts (no local Python needed):** Every push runs `.github/workflows/cad-ci.yml` and uploads ready-to-slice `.stl`, `.3mf`, and `.step` bundles under the repo's **Actions** tab.
2. **Interactive Parametric CAD in VS Code:** Clone the repo, open in VS Code (accept the recommended `OCP CAD Viewer` extension), run `pip install -e ".[pc]"`, and run:
   ```bash
   actuators view planetary
   ```
3. **GUI CAD Editing:** Open any exported `assembly/*_assembly.step` or `parts/*.step` directly in **FreeCAD**, **Fusion 360**, **Onshape**, or **SolidWorks**.

---

## Repository Structure

```text
3d-printed-actuators/
├── configs/
│   ├── print_profiles.yaml        # FDM tolerances & material presets (PLA, PETG, PA-CF, TPU-95A)
│   ├── planetary_default.yaml     # 5:1 NEMA 17 planetary gearbox parameters
│   ├── cycloidal_default.yaml     # 11:1 NEMA 17 cycloidal drive parameters
│   └── harmonic_default.yaml      # 30:1 strain-wave drive parameters
├── src/actuators/
│   ├── config.py                  # Validated dataclasses & YAML loaders
│   ├── geometry/
│   │   ├── involute.py            # Exact external & internal involute gear generator
│   │   ├── cycloid.py             # Exact shortened epitrochoid disc generator
│   │   └── hardware.py            # D-shaft cutouts, NEMA mount & bolt-circle helpers
│   ├── models/
│   │   ├── planetary.py           # Planetary gearbox assembly
│   │   ├── cycloidal.py           # Cycloidal drive assembly
│   │   └── harmonic.py            # Harmonic (strain-wave) drive assembly
│   ├── render.py                  # Headless assembled/exploded 3D PNG preview renderer
│   ├── verify.py                  # Automated watertightness & bed-fit STL verifier
│   └── cli.py                     # `actuators` CLI entrypoint
├── tests/                         # Kinematic constraint tests + end-to-end watertight CAD tests
└── docs/                          # Cloud-to-PC workflow, printing/tolerances, and actuator math
```

---

## Documentation

- [India Hardware Sourcing & Budget Guide (`QDD-5010` BOM)](docs/india_hardware_sourcing.md)
- [QDD-5010 SimpleFOC + MIT CAN Firmware](firmware/qdd_5010/README.md)
- [Cloud-to-PC Workflow](docs/cloud_to_pc_workflow.md)
- [3D Printing & Tolerance Guide](docs/printing_and_tolerances.md)
- [Actuator Kinematics & Gear Math](docs/actuator_math.md)
