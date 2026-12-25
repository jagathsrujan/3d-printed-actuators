# Cloud-to-PC CAD Workflow

This repository is structured around **code-first parametric B-Rep CAD (`build123d`)**, so every design edit is plain text (Python + YAML), version-controlled in Git, verifiable headlessly in the cloud, and opens natively on a desktop PC with zero file conversion loss.

---

## 1. Working in the Remote Cloud Environment

In a remote headless Linux workspace:

1. Edit parameters in `configs/*.yaml` (or create a new variant like `configs/planetary_8to1.yaml`) or modify CAD models in `src/actuators/models/`.
2. Run kinematic and mesh validation:
   ```bash
   pytest
   ```
3. Build `.stl`, `.step`, `.3mf`, BOM, and headless 3D preview PNGs:
   ```bash
   actuators build all --render --verify
   ```
4. Commit and push to GitHub. GitHub Actions automatically rebuilds and attaches all CAD outputs as downloadable build artifacts.

---

## 2. Shifting to Your Local PC

Whenever you want to inspect models interactively in 3D, edit them in GUI CAD, or send parts to your 3D printer:

### Option A — Instant Download from GitHub Actions (No Install Required)
1. Open the repository on GitHub → **Actions** tab → click the latest successful **CAD Build & Verify** run.
2. Download the **`actuator-cad-outputs`** artifact ZIP.
3. Drop the `.stl` or `.3mf` files from `parts/` directly into **OrcaSlicer**, **Bambu Studio**, **PrusaSlicer**, or **Cura**.

### Option B — Full Interactive Parametric CAD in VS Code
1. Clone and install on your PC (Windows, macOS, or Linux):
   ```bash
   git clone https://github.com/jagathsrujan/3d-printed-actuators.git
   cd 3d-printed-actuators
   python -m venv .venv
   # Activate .venv, then:
   pip install -e ".[dev,pc]"
   ```
2. Open the folder in **VS Code** and accept the workspace extension recommendation for **OCP CAD Viewer** (`bernhard-42.ocp-cad-viewer`).
3. Start the OCP CAD Viewer panel in VS Code, then run:
   ```bash
   actuators view planetary
   actuators view cycloidal
   actuators view harmonic
   ```
   You get full interactive orbit, section planes, measurements, and body toggling directly alongside your Python/YAML code.

### Option C — GUI CAD (FreeCAD, Fusion 360, Onshape, SolidWorks)
Because `build123d` uses the OpenCascade B-Rep kernel, every build exports true analytic **`.step`** files (`parts/*.step` and `assembly/*_assembly.step`) — not tessellated meshes. Import them directly into FreeCAD, Fusion 360, Onshape, or SolidWorks for sketching, FEM simulation, or housing integration with larger robot assemblies.
