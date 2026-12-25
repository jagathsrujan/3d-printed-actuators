# 3D Printed Actuators

Parametric, 3D-printable rotary actuators engineered in Python with [`build123d`](https://build123d.readthedocs.io/) for a **seamless cloud-to-PC CAD workflow**.

Design, iterate, verify watertight meshes, and export exact B-Rep **`.step`** (for Fusion 360 / FreeCAD / Onshape) plus slicer-ready **`.stl`** and **`.3mf`** files right from a headless remote cloud environment—then clone onto your PC whenever you want interactive 3D CAD viewing or direct slicing.

---

## Included Starter Actuators

| Actuator | Default Ratio | Motor Interface | Printable Parts | Key Strength |
|---|---:|---|---|---|
| **Planetary Gearbox** (`planetary`) | **5:1** (`12 / 18 / 48` teeth, 3 planets) | NEMA 17 (5 mm D-shaft) | Sun, Planet (×3), Ring Housing, Carrier, Motor Mount | High efficiency, compact, easy to print in PLA/PETG/PA-CF |
| **Cycloidal Drive** (`cycloidal`) | **11:1** (11 lobes, 12 ring pins, 1.5 mm ecc.) | NEMA 17 + 1× 608ZZ bearing | Ring-Pin Housing, Eccentric Cam, Cycloid Disc, Output Carrier | High torque density, shock resistance, near-zero backlash |
| **Harmonic (Strain-Wave) Drive** (`harmonic`) | **30:1** (60/62 teeth, 2-lobe wave gen.) | NEMA 17 (5 mm D-shaft) | Flexspline Cup (TPU 95A / PA12), Circular Spline, Wave Generator | Ultra-high single-stage reduction in a tiny coaxial footprint |

### Rendered Previews (Generated Headlessly)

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

- [Cloud-to-PC Workflow](docs/cloud_to_pc_workflow.md)
- [3D Printing & Tolerance Guide](docs/printing_and_tolerances.md)
- [Actuator Kinematics & Gear Math](docs/actuator_math.md)
