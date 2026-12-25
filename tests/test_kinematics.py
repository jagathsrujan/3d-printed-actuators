"""Kinematic, constraint, and tolerance validation tests for actuator configs."""

from __future__ import annotations

from dataclasses import replace

import pytest

from actuators.config import (
    load_cycloidal_config,
    load_harmonic_config,
    load_planetary_config,
    load_print_profiles,
)


def test_default_print_profiles_load() -> None:
    profiles = load_print_profiles()
    assert {"pla_standard", "petg_functional", "pa_cf_heavy_duty", "tpu_95a_flexspline"} <= set(profiles)
    for prof in profiles.values():
        assert prof.nozzle_mm > 0
        assert prof.xy_clearance_mm > 0
        assert prof.gear_backlash_mm > 0


def test_planetary_default_kinematics_and_validation() -> None:
    cfg = load_planetary_config()
    assert cfg.gear_ratio == pytest.approx(5.0)
    assert (cfg.sun_teeth + cfg.ring_teeth) % cfg.num_planets == 0
    assert cfg.ring_teeth == cfg.sun_teeth + 2 * cfg.planet_teeth

    # Invalid ring teeth count must fail
    bad_ring = replace(cfg, ring_teeth=cfg.ring_teeth + 2)
    with pytest.raises(ValueError, match="ring_teeth"):
        bad_ring.validate()

    # Assembly constraint violation must fail
    bad_planets = replace(cfg, num_planets=7)
    with pytest.raises(ValueError, match="assembly constraint"):
        bad_planets.validate()


def test_cycloidal_default_kinematics_and_validation() -> None:
    cfg = load_cycloidal_config()
    assert cfg.gear_ratio == pytest.approx(11.0)
    assert cfg.num_ring_pins == 12
    assert 0.2 < cfg.trochoid_ratio < 0.75

    # Undercut eccentricity must fail
    bad_ecc = replace(cfg, eccentricity_mm=2.9)
    with pytest.raises(ValueError, match="undercut"):
        bad_ecc.validate()


def test_harmonic_default_kinematics_and_validation() -> None:
    cfg = load_harmonic_config()
    assert cfg.gear_ratio == pytest.approx(30.0)
    assert cfg.circular_spline_teeth - cfg.flexspline_teeth == 2

    # Non-2 tooth difference must fail
    bad_delta = replace(cfg, circular_spline_teeth=64)
    with pytest.raises(ValueError, match="== 2"):
        bad_delta.validate()
