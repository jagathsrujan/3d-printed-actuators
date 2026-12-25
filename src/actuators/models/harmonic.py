"""Parametric 3D-printable Harmonic (Strain-Wave) Drive Actuator."""

from __future__ import annotations

import build123d as bd

from actuators.config import HarmonicConfig, PrintProfile, load_harmonic_config, load_print_profile
from actuators.geometry.hardware import bolt_circle_positions, make_d_shaft_cutout
from actuators.geometry.involute import make_external_gear_solid, make_internal_gear_cutout_solid
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def build_harmonic_actuator(
    cfg: HarmonicConfig | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all printable parts and assembled placements for a strain-wave drive."""
    cfg = cfg or load_harmonic_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    r_flex_pitch = 0.5 * cfg.flexspline_pitch_diameter_mm
    r_flex_root = r_flex_pitch - 1.25 * cfg.module_mm
    r_flex_inner = r_flex_root - cfg.flexspline_wall_thickness_mm
    if r_flex_inner <= 10.0:
        raise ValueError("Computed flexspline inner radius is too small for wave generator")

    # 1. Circular Spline (rigid internal spline ring with mounting bolt pattern)
    circ_outer = bd.Cylinder(
        radius=0.5 * cfg.circular_spline_outer_diameter_mm,
        height=cfg.circular_spline_height_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    circ_cutout = make_internal_gear_cutout_solid(
        teeth=cfg.circular_spline_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.circular_spline_height_mm + 2.0,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        flank_samples=6,
    ).move(bd.Location((0, 0, -1.0)))
    circular_spline = circ_outer - circ_cutout

    r_circ_root = 0.5 * cfg.circular_spline_pitch_diameter_mm + 1.25 * cfg.module_mm
    mount_bolt_circle = 0.5 * (2.0 * r_circ_root + cfg.circular_spline_outer_diameter_mm)
    for hx, hy in bolt_circle_positions(mount_bolt_circle, cfg.mounting_bolt_count, start_angle_deg=0.0):
        m_hole = bd.Cylinder(
            radius=0.5 * (cfg.mounting_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.circular_spline_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        circular_spline = circular_spline - m_hole

    # 2. Flexspline (thin-walled flexible cup — print in TPU 95A or PA12 Nylon)
    # Closed output base at Z=0 -> thin flexible cylindrical skirt -> external teeth at open top
    skirt_height = cfg.flexspline_cup_length_mm - cfg.tooth_face_width_mm
    cup_base = bd.Cylinder(
        radius=r_flex_root,
        height=cfg.flexspline_base_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    skirt_outer = bd.Cylinder(
        radius=r_flex_root,
        height=skirt_height,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.flexspline_base_thickness_mm)))

    gear_ring = make_external_gear_solid(
        teeth=cfg.flexspline_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.tooth_face_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        flank_samples=6,
    ).move(bd.Location((0, 0, skirt_height)))

    flexspline = cup_base + skirt_outer + gear_ring

    # Hollow out interior cup cavity above base thickness
    inner_cavity = bd.Cylinder(
        radius=r_flex_inner,
        height=cfg.flexspline_cup_length_mm - cfg.flexspline_base_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.flexspline_base_thickness_mm)))
    flexspline = flexspline - inner_cavity

    # Output flange bolt holes + center pilot in closed base
    center_pilot = bd.Cylinder(
        radius=5.0,
        height=cfg.flexspline_base_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    flexspline = flexspline - center_pilot

    for bx, by in bolt_circle_positions(cfg.output_bolt_circle_mm, cfg.output_bolt_count, start_angle_deg=0.0):
        b_hole = bd.Cylinder(
            radius=0.5 * (cfg.output_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.flexspline_base_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -1.0)))
        flexspline = flexspline - b_hole

    # 3. Elliptical Wave Generator plug (deforms flexspline into 2-lobe ellipse)
    semi_major = r_flex_inner + cfg.radial_deflection_mm - 0.5 * profile.xy_clearance_mm
    semi_minor = r_flex_inner - cfg.radial_deflection_mm - 0.5 * profile.xy_clearance_mm

    with bd.BuildPart() as wg_builder:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Ellipse(x_radius=semi_major, y_radius=semi_minor)
        bd.extrude(amount=cfg.wave_generator_height_mm)
    wave_generator = wg_builder.part

    # D-shaft bore on wave generator input
    wg_bore = make_d_shaft_cutout(
        shaft_diameter_mm=cfg.motor_shaft_diameter_mm,
        flat_width_mm=cfg.motor_shaft_flat_mm,
        length_mm=cfg.wave_generator_height_mm,
        clearance_mm=profile.shaft_clearance_mm,
    )
    wave_generator = wave_generator - wg_bore

    # Two symmetric lightening holes along major axis (reduces inertia & print time)
    lighten_r = max(3.0, min(5.5, 0.22 * semi_minor))
    lighten_offset = 0.52 * semi_major
    for sx in (-lighten_offset, lighten_offset):
        l_hole = bd.Cylinder(
            radius=lighten_r,
            height=cfg.wave_generator_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0, -1.0)))
        wave_generator = wave_generator - l_hole

    # Assembled locations:
    # Flexspline sits on Z=0 with its geared rim at Z in [skirt_height, cup_length]
    # Circular spline and wave generator align coaxially with the geared rim
    z_mesh = skirt_height - 0.5 * (cfg.circular_spline_height_mm - cfg.tooth_face_width_mm)
    z_wg = skirt_height + 0.5 * (cfg.tooth_face_width_mm - cfg.wave_generator_height_mm)

    parts = [
        PrintablePart(
            name="flexspline_cup",
            solid=flexspline,
            quantity=1,
            recommended_material="TPU 95A (recommended) or PA12 Nylon",
            color="#F28E2B",
            notes="Print closed base flat on bed, 100% perimeter walls on skirt, no supports.",
            assembled_locations=[bd.Location((0, 0, 0))],
        ),
        PrintablePart(
            name="circular_spline",
            solid=circular_spline,
            quantity=1,
            recommended_material="PLA+ / PETG / PA-CF (rigid)",
            color="#4E79A7",
            notes="Print flat; rigid housing ring that meshes with deformed flexspline.",
            assembled_locations=[bd.Location((0, 0, z_mesh))],
        ),
        PrintablePart(
            name="wave_generator",
            solid=wave_generator,
            quantity=1,
            recommended_material="PETG / POM / PA-CF (low friction)",
            color="#E15759",
            notes="Print flat; sand/polish elliptical outer rim and lubricate with PTFE grease.",
            assembled_locations=[bd.Location((0, 0, z_wg))],
        ),
    ]

    hardware_bom = [
        BOMItem("NEMA 17 Stepper or BLDC Motor", 1, "5 mm D-shaft input", "Drives elliptical wave generator"),
        BOMItem("M3 x 20 mm SHCS", cfg.mounting_bolt_count, "ISO 4762", "Fixes circular spline to actuator frame"),
        BOMItem("M3 x 10 mm SHCS", cfg.output_bolt_count, "ISO 4762", "Payload mount on flexspline base"),
        BOMItem("PTFE Dry Lube / Silicone Grease", 1, "Plastic-safe lubricant", "Reduces friction between wave generator and flexspline bore"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "module_mm": cfg.module_mm,
        "flexspline_teeth": cfg.flexspline_teeth,
        "circular_spline_teeth": cfg.circular_spline_teeth,
        "flexspline_inner_diameter_mm": round(2.0 * r_flex_inner, 2),
        "wave_generator_axes_mm": [round(2.0 * semi_major, 2), round(2.0 * semi_minor, 2)],
        "circular_spline_od_mm": cfg.circular_spline_outer_diameter_mm,
        "total_assembled_height_mm": round(cfg.flexspline_cup_length_mm, 2),
    }

    return ActuatorAssembly(
        name=cfg.name,
        actuator_type="harmonic_drive",
        gear_ratio=cfg.gear_ratio,
        print_profile=profile,
        parts=parts,
        hardware_bom=hardware_bom,
        specs=specs,
    )
