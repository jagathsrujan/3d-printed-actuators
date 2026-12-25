"""Automated mesh and printability verification for exported STL files."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import trimesh


@dataclass(frozen=True)
class MeshCheckResult:
    """Verification metrics for a single exported STL mesh."""

    part_name: str
    path: Path
    is_watertight: bool
    is_volume: bool
    volume_cm3: float
    bbox_mm: tuple[float, float, float]
    triangles: int
    fits_standard_bed: bool
    passed: bool
    issues: tuple[str, ...]


def verify_stl_file(
    stl_path: Path,
    max_bed_mm: tuple[float, float, float] = (180.0, 180.0, 180.0),
) -> MeshCheckResult:
    """Load an STL file with trimesh and verify printability invariants."""
    mesh = trimesh.load(str(stl_path), force="mesh")
    if not isinstance(mesh, trimesh.Trimesh):
        raise ValueError(f"Expected Trimesh from {stl_path}, got {type(mesh).__name__}")

    extents = tuple(float(v) for v in mesh.extents)
    volume_cm3 = float(abs(mesh.volume)) / 1000.0
    is_watertight = bool(mesh.is_watertight)
    is_volume = bool(mesh.is_volume)
    fits_bed = all(ext <= lim for ext, lim in zip(extents, max_bed_mm))

    issues: list[str] = []
    if not is_watertight:
        issues.append("Mesh is not watertight (non-manifold edges or holes)")
    if volume_cm3 <= 0.01:
        issues.append(f"Mesh volume is too small ({volume_cm3:.4f} cm^3)")
    if not fits_bed:
        issues.append(f"Part extents {extents} exceed bed limit {max_bed_mm}")
    if len(mesh.faces) < 12:
        issues.append(f"Unexpectedly low triangle count ({len(mesh.faces)})")

    return MeshCheckResult(
        part_name=stl_path.stem,
        path=stl_path,
        is_watertight=is_watertight,
        is_volume=is_volume,
        volume_cm3=round(volume_cm3, 3),
        bbox_mm=(round(extents[0], 2), round(extents[1], 2), round(extents[2], 2)),
        triangles=len(mesh.faces),
        fits_standard_bed=fits_bed,
        passed=len(issues) == 0,
        issues=tuple(issues),
    )


def verify_directory(
    parts_dir: Path,
    max_bed_mm: tuple[float, float, float] = (180.0, 180.0, 180.0),
) -> list[MeshCheckResult]:
    """Verify every .stl file inside `parts_dir`."""
    stl_files = sorted(parts_dir.glob("*.stl"))
    if not stl_files:
        raise FileNotFoundError(f"No .stl files found in {parts_dir}")
    return [verify_stl_file(p, max_bed_mm=max_bed_mm) for p in stl_files]
