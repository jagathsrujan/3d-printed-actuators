"""Kinematic, constraint, and tolerance validation tests for actuator configs."""

from __future__ import annotations

from dataclasses import replace

import pytest

from actuators.config import (
    load_cycloidal_config,
    load_dyno_qdd5010_config,
    load_harmonic_config,
    load_planetary_config,
    load_print_profiles,
    load_qdd_5010_config,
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


def test_qdd_5010_kinematics_and_validation() -> None:
    cfg = load_qdd_5010_config()
    assert cfg.gear_ratio == pytest.approx(6.5)
    assert cfg.module_mm == pytest.approx(1.25)
    assert (cfg.sun_teeth, cfg.planet_teeth, cfg.ring_teeth) == (12, 27, 66)
    assert cfg.sun_profile_shift == pytest.approx(0.35)
    assert cfg.planet_profile_shift == pytest.approx(-0.35)
    assert cfg.ring_profile_shift == pytest.approx(-0.35)
    assert cfg.sun_profile_shift + cfg.planet_profile_shift == pytest.approx(0.0)
    assert cfg.ring_teeth == cfg.sun_teeth + 2 * cfg.planet_teeth
    assert (cfg.sun_teeth + cfg.ring_teeth) % cfg.num_planets == 0
    assert cfg.output_bearing_id_mm == pytest.approx(40.0)
    assert cfg.output_bearing_od_mm == pytest.approx(52.0)
    assert cfg.carrier_thickness_mm >= 8.0

    bad_cap = replace(cfg, front_cap_thickness_mm=6.0)
    with pytest.raises(ValueError, match="front_cap_thickness_mm"):
        bad_cap.validate()


def test_wave2_and_wave4_mechanical_config_upgrades() -> None:
    # MECH-M5: 25 deg pressure angle eliminates undercut on both 12T sun and 18T planet at x=0
    pcfg = load_planetary_config()
    assert pcfg.pressure_angle_deg == pytest.approx(25.0)
    assert pcfg.sun_profile_shift == pytest.approx(0.0)
    assert pcfg.planet_profile_shift == pytest.approx(0.0)
    assert pcfg.ring_profile_shift == pytest.approx(0.0)
    assert pcfg.housing_wall_mm >= 7.5

    ccfg = load_cycloidal_config()
    assert ccfg.central_bearing_id_mm == pytest.approx(10.0)
    assert ccfg.central_bearing_od_mm == pytest.approx(19.0)

    hcfg = load_harmonic_config()
    assert hcfg.addendum_coeff == pytest.approx(0.55)
    assert hcfg.dedendum_coeff == pytest.approx(0.75)
    assert hcfg.flexspline_cup_length_mm == pytest.approx(34.0)
    assert hcfg.flexspline_wall_thickness_mm == pytest.approx(1.2)
    assert hcfg.roller_bearing_od_mm == pytest.approx(16.0)
    assert hcfg.rollers_per_lobe == 2

    dcfg = load_dyno_qdd5010_config()
    assert dcfg.lever_arm_length_mm == pytest.approx(100.0)
    assert 0.8 <= dcfg.magnet_air_gap_mm <= 1.7
    bad_gap = replace(dcfg, magnet_air_gap_mm=2.5)
    with pytest.raises(ValueError, match="magnet_air_gap_mm"):
        bad_gap.validate()


def test_mit_can_codec_roundtrip() -> None:
    import importlib.util
    from pathlib import Path

    codec_path = Path(__file__).resolve().parents[1] / "firmware" / "qdd_5010" / "host" / "mit_can_codec.py"
    spec = importlib.util.spec_from_file_location("mit_can_codec", codec_path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    import sys

    sys.modules["mit_can_codec"] = mod
    spec.loader.exec_module(mod)

    cmd = mod.MitCommandFrame(p_des=1.57, v_des=-2.5, kp=25.0, kd=0.8, t_ff=1.2)
    raw = mod.pack_mit_command(cmd)
    assert len(raw) == 8
    decoded = mod.unpack_mit_command(raw)
    assert decoded.p_des == pytest.approx(cmd.p_des, abs=1e-3)
    assert decoded.v_des == pytest.approx(cmd.v_des, abs=2e-2)
    assert decoded.kp == pytest.approx(cmd.kp, abs=0.2)
    assert decoded.kd == pytest.approx(cmd.kd, abs=5e-3)
    assert decoded.t_ff == pytest.approx(cmd.t_ff, abs=1e-2)

    fb = mod.MitFeedbackFrame(node_id=3, p_meas=-0.75, v_meas=4.2, t_meas=-2.1)
    raw_fb = mod.pack_mit_feedback(fb)
    assert len(raw_fb) == 6
    dec_fb = mod.unpack_mit_feedback(raw_fb)
    assert dec_fb.node_id == 3
    assert dec_fb.p_meas == pytest.approx(fb.p_meas, abs=1e-3)
    assert dec_fb.v_meas == pytest.approx(fb.v_meas, abs=2e-2)
    assert dec_fb.t_meas == pytest.approx(fb.t_meas, abs=1e-2)

