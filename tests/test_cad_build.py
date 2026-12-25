"""End-to-end CAD build, STL/STEP/3MF export, and watertightness verification tests."""

from __future__ import annotations

from pathlib import Path

import pytest

from actuators.models import (
    build_cycloidal_actuator,
    build_harmonic_actuator,
    build_planetary_actuator,
    build_qdd_5010_actuator,
)
from actuators.verify import verify_directory


@pytest.mark.parametrize(
    ("name", "builder", "expected_parts"),
    [
        ("planetary", build_planetary_actuator, 5),
        ("cycloidal", build_cycloidal_actuator, 4),
        ("harmonic", build_harmonic_actuator, 3),
        ("qdd5010", build_qdd_5010_actuator, 8),
    ],
)
def test_actuator_build_export_and_watertight_stl(
    tmp_path: Path,
    name: str,
    builder,
    expected_parts: int,
) -> None:
    assembly = builder()
    assert len(assembly.parts) == expected_parts

    out_dir = tmp_path / name
    exported = assembly.export(out_dir, formats=("stl", "step", "3mf"))

    assert len(exported["parts_stl"]) == expected_parts
    assert len(exported["parts_step"]) == expected_parts
    assert len(exported["parts_3mf"]) == expected_parts
    assert len(exported["assembly"]) == 1
    assert exported["assembly"][0].stat().st_size > 1000
    assert (out_dir / "BOM.md").exists()
    assert (out_dir / "bom.json").exists()

    results = verify_directory(out_dir / "parts")
    assert len(results) == expected_parts
    for res in results:
        assert res.passed, f"{res.part_name} failed verification: {res.issues}"
        assert res.is_watertight
        assert res.volume_cm3 > 0.1
        assert res.fits_standard_bed
