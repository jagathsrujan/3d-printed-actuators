"""End-to-end CAD build, STL/STEP/3MF export, B-Rep collision, hardware twin, assembly realism, and FDM overhang tests."""

from __future__ import annotations

from pathlib import Path

import pytest

from actuators.audit import audit_assembly
from actuators.models import (
    build_cycloidal_actuator,
    build_dyno_qdd5010_rig,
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
        ("qdd5010", build_qdd_5010_actuator, 10),
        ("dyno", build_dyno_qdd5010_rig, 4),
    ],
)
def test_actuator_build_export_and_deterministic_audit(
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

    # Deterministic OpenCascade B-Rep collision + trimesh FDM overhang + Wave 4 realism & hardware twin audits
    audit = audit_assembly(assembly, parts_dir=out_dir / "parts", max_overhang_area_mm2=1.0)
    assert audit.collisions.passed, f"{name} B-Rep collisions: {audit.collisions.unexpected_collisions}"
    for fdm in audit.fdm_parts:
        assert fdm.passed, f"{name}/{fdm.part_name} FDM audit failed: {fdm.issues}"
        assert fdm.overhang_area_mm2 < 1.0

    if name == "qdd5010":
        assert audit.qdd_hardware is not None
        assert audit.qdd_hardware.passed, (
            f"QDD-5010 hardware twin failed: issues={audit.qdd_hardware.issues}, "
            f"hw_vs_printed={audit.qdd_hardware.hardware_vs_printed}, "
            f"hw_vs_hw={audit.qdd_hardware.hardware_vs_hardware}"
        )
        assert 0.8 <= audit.qdd_hardware.magnet_air_gap_mm <= 1.7
        assert audit.qdd_hardware.motor_bell_to_sun_gap_mm == pytest.approx(0.0, abs=0.05)
        assert audit.qdd_hardware.ring_to_front_cap_gap_mm == pytest.approx(0.0, abs=0.05)
        assert audit.qdd_hardware.retainer_to_bell_gap_mm >= 0.8
        assert audit.qdd_hardware.bearing_outer_race_rub_mm3 == pytest.approx(0.0, abs=1e-4)
        assert audit.qdd_hardware.wire_drop_blockage_mm3 == pytest.approx(0.0, abs=1e-4)
        assert audit.qdd_hardware.m25_pilot_diameter_mm < 2.20
        assert audit.qdd_hardware.max_bom_bolt_length_mm <= 55.0
        assert audit.qdd_hardware.flange_bolt_edge_wall_mm >= 2.6

    if name == "harmonic":
        assert audit.harmonic_audit is not None
        assert audit.harmonic_audit.passed, f"Harmonic roller audit failed: {audit.harmonic_audit.issues}"
        assert abs(audit.harmonic_audit.roller_axial_offset_mm) <= 1.0
        assert audit.harmonic_audit.roller_inner_race_seat_od_mm <= 7.5

    if name == "dyno":
        assert audit.dyno_audit is not None
        assert audit.dyno_audit.passed, (
            f"Dyno hardware twin failed: issues={audit.dyno_audit.issues}, "
            f"hw_vs_printed={audit.dyno_audit.hardware_vs_printed}, "
            f"hw_vs_hw={audit.dyno_audit.hardware_vs_hardware}"
        )
        assert 0.8 <= audit.dyno_audit.output_magnet_air_gap_mm <= 1.7
        assert audit.dyno_audit.m25_pilot_diameter_mm < 2.20
