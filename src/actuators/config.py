"""Configuration dataclasses and YAML loaders for print profiles and actuators."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIGS_DIR = REPO_ROOT / "configs"


@dataclass(frozen=True)
class PrintProfile:
    """FDM print tolerance and slicer recommendations."""

    name: str
    material: str
    nozzle_mm: float
    layer_height_mm: float
    xy_clearance_mm: float
    gear_backlash_mm: float
    bearing_press_clearance_mm: float
    shaft_clearance_mm: float
    wall_loops: int
    infill_percent: int
    notes: str = ""


@dataclass(frozen=True)
class PlanetaryConfig:
    """Parametric planetary gearbox rotary actuator configuration."""

    name: str
    print_profile: str
    module_mm: float
    pressure_angle_deg: float
    sun_teeth: int
    planet_teeth: int
    ring_teeth: int
    num_planets: int
    gear_width_mm: float
    housing_wall_mm: float
    motor_shaft_diameter_mm: float
    motor_shaft_flat_mm: float
    motor_bolt_spacing_mm: float
    motor_pilot_diameter_mm: float
    motor_mount_thickness_mm: float
    planet_pin_diameter_mm: float
    carrier_thickness_mm: float
    output_hub_diameter_mm: float
    output_bolt_circle_mm: float
    output_bolt_count: int
    output_bolt_diameter_mm: float
    housing_flange_bolt_count: int
    housing_flange_bolt_diameter_mm: float
    sun_profile_shift: float = 0.0
    planet_profile_shift: float = 0.0
    ring_profile_shift: float = 0.0
    tip_shortening_coeff: float = 0.0

    @property
    def gear_ratio(self) -> float:
        """Reduction ratio with fixed ring, sun input, carrier output."""
        return 1.0 + (self.ring_teeth / self.sun_teeth)

    @property
    def carrier_radius_mm(self) -> float:
        """Center distance from axis to each planet gear."""
        return 0.5 * self.module_mm * (self.sun_teeth + self.planet_teeth)

    def validate(self) -> None:
        if self.module_mm <= 0:
            raise ValueError("module_mm must be positive")
        if self.sun_teeth < 8 or self.planet_teeth < 8:
            raise ValueError("sun_teeth and planet_teeth must be >= 8 to avoid severe undercut")
        expected_ring = self.sun_teeth + 2 * self.planet_teeth
        if self.ring_teeth != expected_ring:
            raise ValueError(
                f"ring_teeth ({self.ring_teeth}) must equal sun_teeth + 2*planet_teeth ({expected_ring})"
            )
        if self.num_planets < 2:
            raise ValueError("num_planets must be at least 2")
        if (self.sun_teeth + self.ring_teeth) % self.num_planets != 0:
            raise ValueError(
                f"Planetary assembly constraint violated: "
                f"(sun_teeth + ring_teeth) % num_planets = "
                f"({self.sun_teeth} + {self.ring_teeth}) % {self.num_planets} != 0"
            )
        # Adjacent planet tip collision check
        planet_tip_radius = 0.5 * self.module_mm * (
            self.planet_teeth + 2.0 * (1.0 + self.planet_profile_shift - self.tip_shortening_coeff)
        )
        min_center_dist = 2.0 * self.carrier_radius_mm * math.sin(math.pi / self.num_planets)
        if min_center_dist <= 2.0 * planet_tip_radius:
            raise ValueError(
                f"Planets collide! Center-to-center distance {min_center_dist:.2f} mm <= "
                f"planet outer diameter {2 * planet_tip_radius:.2f} mm"
            )


@dataclass(frozen=True)
class CycloidalConfig:
    """Parametric cycloidal drive actuator configuration."""

    name: str
    print_profile: str
    num_lobes: int
    ring_pin_circle_diameter_mm: float
    ring_pin_diameter_mm: float
    eccentricity_mm: float
    disc_thickness_mm: float
    central_bearing_od_mm: float
    central_bearing_id_mm: float
    motor_shaft_diameter_mm: float
    motor_shaft_flat_mm: float
    num_output_pins: int
    output_pin_circle_diameter_mm: float
    output_pin_diameter_mm: float
    housing_wall_mm: float
    housing_base_thickness_mm: float
    motor_bolt_spacing_mm: float
    motor_pilot_diameter_mm: float
    carrier_thickness_mm: float
    output_bolt_circle_mm: float
    output_bolt_count: int
    output_bolt_diameter_mm: float

    @property
    def num_ring_pins(self) -> int:
        return self.num_lobes + 1

    @property
    def gear_ratio(self) -> float:
        """Reduction ratio with fixed outer ring pins (magnitude)."""
        return float(self.num_lobes)

    @property
    def trochoid_ratio(self) -> float:
        """Shortened trochoid ratio K1 = e * (N + 1) / R_pin_circle. Must be < 1."""
        r_ring = 0.5 * self.ring_pin_circle_diameter_mm
        return self.eccentricity_mm * self.num_ring_pins / r_ring

    def validate(self) -> None:
        if self.num_lobes < 5:
            raise ValueError("num_lobes must be >= 5")
        if self.eccentricity_mm <= 0:
            raise ValueError("eccentricity_mm must be positive")
        if self.trochoid_ratio >= 0.95:
            raise ValueError(
                f"Cycloid undercut risk: trochoid ratio K1={self.trochoid_ratio:.3f} >= 0.95. "
                "Decrease eccentricity_mm or increase ring_pin_circle_diameter_mm."
            )
        r_ring = 0.5 * self.ring_pin_circle_diameter_mm
        pin_chord = 2.0 * r_ring * math.sin(math.pi / self.num_ring_pins)
        if self.ring_pin_diameter_mm >= pin_chord * 0.85:
            raise ValueError(
                f"Ring pins overlap or are too close: pin dia {self.ring_pin_diameter_mm:.2f} mm "
                f"vs chord {pin_chord:.2f} mm"
            )
        if self.eccentricity_mm >= 0.5 * self.ring_pin_diameter_mm:
            raise ValueError("eccentricity_mm should be less than ring_pin_diameter_mm / 2")
        # Output pin holes must stay safely between central bearing and disc valley
        disc_min_radius = r_ring - self.eccentricity_mm - 0.5 * self.ring_pin_diameter_mm
        output_hole_radius = 0.5 * self.output_pin_diameter_mm + self.eccentricity_mm
        r_out = 0.5 * self.output_pin_circle_diameter_mm
        if r_out - output_hole_radius <= 0.5 * self.central_bearing_od_mm + 2.0:
            raise ValueError("Output pin holes encroach on central bearing bore")
        if r_out + output_hole_radius >= disc_min_radius - 2.0:
            raise ValueError("Output pin holes encroach on cycloid disc outer valleys")


@dataclass(frozen=True)
class HarmonicConfig:
    """Parametric harmonic (strain-wave) drive configuration."""

    name: str
    print_profile: str
    module_mm: float
    pressure_angle_deg: float
    flexspline_teeth: int
    circular_spline_teeth: int
    tooth_face_width_mm: float
    flexspline_cup_length_mm: float
    flexspline_wall_thickness_mm: float
    flexspline_base_thickness_mm: float
    wave_generator_height_mm: float
    radial_deflection_mm: float
    circular_spline_outer_diameter_mm: float
    circular_spline_height_mm: float
    mounting_bolt_count: int
    mounting_bolt_diameter_mm: float
    motor_shaft_diameter_mm: float
    motor_shaft_flat_mm: float
    output_bolt_circle_mm: float
    output_bolt_count: int
    output_bolt_diameter_mm: float
    addendum_coeff: float = 0.55
    dedendum_coeff: float = 0.75
    tooth_backlash_mm: float = 0.15
    roller_bearing_id_mm: float = 5.0
    roller_bearing_od_mm: float = 16.0
    roller_bearing_width_mm: float = 5.0
    rollers_per_lobe: int = 2

    @property
    def gear_ratio(self) -> float:
        """Reduction ratio magnitude with fixed circular spline and flexspline output."""
        return self.flexspline_teeth / (self.circular_spline_teeth - self.flexspline_teeth)

    @property
    def flexspline_pitch_diameter_mm(self) -> float:
        return self.module_mm * self.flexspline_teeth

    @property
    def circular_spline_pitch_diameter_mm(self) -> float:
        return self.module_mm * self.circular_spline_teeth

    def validate(self) -> None:
        if self.module_mm <= 0:
            raise ValueError("module_mm must be positive")
        tooth_diff = self.circular_spline_teeth - self.flexspline_teeth
        if tooth_diff != 2:
            raise ValueError(
                f"Standard 2-lobe elliptical wave generator requires "
                f"circular_spline_teeth - flexspline_teeth == 2 (got {tooth_diff})"
            )
        if self.flexspline_teeth < 30 or self.flexspline_teeth % 2 != 0:
            raise ValueError("flexspline_teeth must be an even integer >= 30 for printable strain levels")
        if self.flexspline_wall_thickness_mm < 0.8:
            raise ValueError("flexspline_wall_thickness_mm must be >= 0.8 mm for FDM printability")
        r_root_circ = 0.5 * self.circular_spline_pitch_diameter_mm + self.dedendum_coeff * self.module_mm
        if 0.5 * self.circular_spline_outer_diameter_mm <= r_root_circ + 3.0:
            raise ValueError("circular_spline_outer_diameter_mm is too small for spline teeth + wall")
        if self.flexspline_cup_length_mm <= self.tooth_face_width_mm + self.flexspline_base_thickness_mm:
            raise ValueError("flexspline_cup_length_mm must exceed tooth_face_width + base_thickness")


@dataclass(frozen=True)
class QDD5010Config:
    """Parametric QDD-5010 BLDC quasi-direct drive actuator configuration."""

    name: str
    print_profile: str
    module_mm: float
    pressure_angle_deg: float
    sun_teeth: int
    planet_teeth: int
    ring_teeth: int
    num_planets: int
    gear_width_mm: float
    planet_pin_diameter_mm: float
    motor_od_mm: float
    motor_body_height_mm: float
    motor_shaft_diameter_mm: float
    motor_stator_mount_spacing_a_mm: float
    motor_stator_mount_spacing_b_mm: float
    motor_bell_bolt_circle_mm: float
    motor_bell_bolt_count: int
    output_bearing_id_mm: float
    output_bearing_od_mm: float
    output_bearing_width_mm: float
    output_bolt_circle_mm: float
    output_bolt_count: int
    output_bolt_diameter_mm: float
    housing_wall_mm: float
    housing_flange_bolt_count: int
    housing_flange_bolt_diameter_mm: float
    motor_mount_thickness_mm: float
    carrier_thickness_mm: float
    front_cap_thickness_mm: float
    magnet_diameter_mm: float
    magnet_thickness_mm: float
    encoder_pcb_size_mm: float
    encoder_mount_spacing_mm: float
    esc_pcb_width_mm: float
    esc_pcb_length_mm: float
    rear_cover_height_mm: float
    sun_profile_shift: float = 0.0
    planet_profile_shift: float = 0.0
    ring_profile_shift: float = 0.0
    tip_shortening_coeff: float = 0.0

    @property
    def gear_ratio(self) -> float:
        return 1.0 + (self.ring_teeth / self.sun_teeth)

    @property
    def carrier_radius_mm(self) -> float:
        return 0.5 * self.module_mm * (self.sun_teeth + self.planet_teeth)

    def validate(self) -> None:
        if self.module_mm <= 0:
            raise ValueError("module_mm must be positive")
        expected_ring = self.sun_teeth + 2 * self.planet_teeth
        if self.ring_teeth != expected_ring:
            raise ValueError(
                f"ring_teeth ({self.ring_teeth}) must equal sun_teeth + 2*planet_teeth ({expected_ring})"
            )
        if (self.sun_teeth + self.ring_teeth) % self.num_planets != 0:
            raise ValueError(
                f"QDD planetary assembly constraint violated: "
                f"({self.sun_teeth} + {self.ring_teeth}) % {self.num_planets} != 0"
            )
        planet_tip_radius = 0.5 * self.module_mm * (
            self.planet_teeth + 2.0 * (1.0 + self.planet_profile_shift - self.tip_shortening_coeff)
        )
        min_center_dist = 2.0 * self.carrier_radius_mm * math.sin(math.pi / self.num_planets)
        if min_center_dist <= 2.0 * planet_tip_radius:
            raise ValueError("QDD planets collide; reduce num_planets or adjust teeth counts")
        if self.output_bearing_od_mm <= self.output_bearing_id_mm:
            raise ValueError("output_bearing_od_mm must exceed output_bearing_id_mm")
        if self.output_bolt_circle_mm + self.output_bolt_diameter_mm >= self.output_bearing_id_mm - 2.0:
            raise ValueError("output_bolt_circle_mm must fit safely inside output_bearing_id_mm")
        if self.front_cap_thickness_mm < self.output_bearing_width_mm + 1.0:
            raise ValueError("front_cap_thickness_mm must accommodate output_bearing_width_mm + retaining lip")


def _load_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping in {path}")
    return data


def load_print_profiles(path: Path | None = None) -> dict[str, PrintProfile]:
    """Load all named FDM print tolerance profiles."""
    profile_path = path or (CONFIGS_DIR / "print_profiles.yaml")
    raw = _load_yaml(profile_path)
    profiles: dict[str, PrintProfile] = {}
    for name, entry in raw.get("profiles", {}).items():
        profiles[name] = PrintProfile(name=name, **entry)
    return profiles


def load_print_profile(name: str, path: Path | None = None) -> PrintProfile:
    profiles = load_print_profiles(path)
    if name not in profiles:
        available = ", ".join(sorted(profiles))
        raise KeyError(f"Unknown print profile '{name}'. Available: {available}")
    return profiles[name]


def load_planetary_config(path: Path | None = None) -> PlanetaryConfig:
    cfg_path = path or (CONFIGS_DIR / "planetary_default.yaml")
    cfg = PlanetaryConfig(**_load_yaml(cfg_path))
    cfg.validate()
    return cfg


def load_cycloidal_config(path: Path | None = None) -> CycloidalConfig:
    cfg_path = path or (CONFIGS_DIR / "cycloidal_default.yaml")
    cfg = CycloidalConfig(**_load_yaml(cfg_path))
    cfg.validate()
    return cfg


def load_harmonic_config(path: Path | None = None) -> HarmonicConfig:
    cfg_path = path or (CONFIGS_DIR / "harmonic_default.yaml")
    cfg = HarmonicConfig(**_load_yaml(cfg_path))
    cfg.validate()
    return cfg


@dataclass(frozen=True)
class DynoQDD5010Config:
    """Parametric 3D-printed benchtop dynamometer & backlash test rig for QDD-5010."""

    name: str
    print_profile: str
    actuator_bolt_circle_mm: float
    actuator_bolt_count: int
    actuator_bolt_diameter_mm: float
    actuator_output_bolt_circle_mm: float
    actuator_output_bolt_count: int
    actuator_output_bolt_diameter_mm: float
    lever_arm_length_mm: float
    lever_beam_width_mm: float
    lever_beam_thickness_mm: float
    load_cell_length_mm: float
    load_cell_width_mm: float
    load_cell_height_mm: float
    load_cell_fixed_hole_pitch_mm: float
    load_cell_load_hole_pitch_mm: float
    magnet_diameter_mm: float
    magnet_thickness_mm: float
    encoder_pcb_size_mm: float
    encoder_mount_spacing_mm: float
    magnet_air_gap_mm: float
    base_plate_thickness_mm: float

    @property
    def gear_ratio(self) -> float:
        """1:1 direct torque arm ratio (100 mm calibrated moment arm)."""
        return 1.0

    def validate(self) -> None:
        if self.lever_arm_length_mm < 50.0:
            raise ValueError("lever_arm_length_mm must be >= 50.0 mm")
        if not (0.8 <= self.magnet_air_gap_mm <= 1.7):
            raise ValueError("magnet_air_gap_mm must be within [0.8, 1.7] mm for MT6701")
        if self.load_cell_length_mm <= 40.0:
            raise ValueError("load_cell_length_mm must exceed 40 mm")


def load_dyno_qdd5010_config(path: Path | None = None) -> DynoQDD5010Config:
    cfg_path = path or (CONFIGS_DIR / "dyno_qdd5010_default.yaml")
    cfg = DynoQDD5010Config(**_load_yaml(cfg_path))
    cfg.validate()
    return cfg


def load_qdd_5010_config(path: Path | None = None) -> QDD5010Config:
    cfg_path = path or (CONFIGS_DIR / "qdd_5010_default.yaml")
    cfg = QDD5010Config(**_load_yaml(cfg_path))
    cfg.validate()
    return cfg

