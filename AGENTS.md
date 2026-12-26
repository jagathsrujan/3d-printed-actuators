# AGENTS.md — 3D Printed Actuators Engineering Protocol

This repository (`jagathsrujan/3d-printed-actuators`) uses a **dual-agent CAD & engineering workflow**:
- **Codex (`gpt-6.3-astra`)**: Performs parametric CAD design (`build123d`), mechanical/kinematic/structural/thermal analysis, FDM DFM optimization, and embedded firmware/host tooling engineering.
- **Antigravity (Verifier & Orchestrator)**: Independently runs deterministic verification gates (`pytest`, `actuators build ... --verify --render`, B-Rep collision checks, overhang checks, firmware/C++17 checks), audits diffs, and feeds findings or next milestones back into Codex.

## Environment & Commands

Always use the repository virtual environment `.venv` when running Python commands:

```bash
.venv/bin/pytest -v
.venv/bin/actuators info all
.venv/bin/actuators build <target> --out outputs --verify --render
.venv/bin/ruff check src tests
```

Valid build targets: `qdd5010`, `dyno`, `planetary`, `cycloidal`, `harmonic`, `all`.

## Hard Engineering & Verification Gates (Non-Negotiable)

1. **Zero B-Rep Intersections**: Every static and dynamic assembly check must maintain **`0.000 mm³`** unintended collision volume (including hardware digital twins such as `5010` motor, `B-G431B-ESC1`, `MT6701`, bearings, fasteners, load cell).
2. **Watertight & Bed-Ready FDM Parts**: All exported parts must be watertight solids (`trimesh.is_watertight == True`), oriented flat on `Z = 0`, and support-free (unsupported overhang area near `0.000 mm²` at `> 45°`, `z > 0.3 mm`).
3. **Real-World Assembly & India Sourcing**: Use India-stocked metric fasteners (`M2.5`, `M3` `<= 55 mm`, `M5`), real self-tapping pilot diameters (`Ø2.10 mm` for `M2.5`), heat-set insert pockets where loaded, and verified bearing inner-race relief steps so rotating parts never rub stationary outer races or shields.
4. **Deterministic Proofs Only**: Never claim a metric or fix without running a script/test that proves it numerically. Update `docs/engineering_audit_log.md` only with verified numbers.
5. **Cross-Language Firmware Integrity**: Keep `firmware/qdd_5010/include/mit_protocol.hpp` and `firmware/qdd_5010/host/mit_can_codec.py` bit-exact (`pytest tests/test_mit_protocol.py` + `g++ -std=c++17 -Wall -Wextra -Werror`).

## Output Format for Antigravity Handoff

At the end of every turn, summarize:
1. **Files Changed**: Exact paths and key parametric/engineering deltas.
2. **Deterministic Proofs Run**: Commands executed and measured numerical results.
3. **Open Findings / Next Task**: Concrete engineering item(s) ready for verification or the next wave.
