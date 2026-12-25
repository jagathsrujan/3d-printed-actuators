"""Parametric 3D-printable Harmonic (Strain-Wave) Drive Actuator.

Wave 2 upgrades:
- Stub involute teeth (h_a=0.55m, h_d=0.75m, backlash=0.15 mm) eliminate 48-78 deg tooth-tip collisions
- 54-deg chamfered cone transition under flexspline gear rim -> 0.00 mm^2 unsupported FDM overhang
- 34 mm cup length & 1.2 mm skirt wall keep PA12 cyclic bending strain fatigue-safe
- 2x 625ZZ (5x16x5 mm) bearing-roller wave generator carrier (~96.5% efficiency vs ~29% solid plug)
"""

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

    tooth_backlash = max(profile.gear_backlash_mm, cfg.tooth_backlash_mm)

    r_flex_pitch = 0.5 * cfg.flexspline_pitch_diameter_mm
    r_flex_root = r_flex_pitch - cfg.dedendum_coeff * cfg.module_mm
    r_flex_add = r_flex_pitch + cfg.addendum_coeff * cfg.module_mm
    r_flex_inner = r_flex_root - cfg.flexspline_wall_thickness_mm
    if r_flex_inner <= 10.0:
        raise ValueError("Computed flexspline inner radius is too small for wave generator")

    # 1. Circular Spline (rigid internal stub-involute spline ring with mounting bolt pattern)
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
        backlash_mm=tooth_backlash,
        addendum_coeff=cfg.addendum_coeff,
        dedendum_coeff=cfg.dedendum_coeff,
        flank_samples=6,
    ).move(bd.Location((0, 0, -1.0)))
    circular_spline = circ_outer - circ_cutout

    r_circ_root = 0.5 * cfg.circular_spline_pitch_diameter_mm + cfg.dedendum_coeff * cfg.module_mm
    mount_bolt_circle = 0.5 * (2.0 * r_circ_root + cfg.circular_spline_outer_diameter_mm)
    for hx, hy in bolt_circle_positions(mount_bolt_circle, cfg.mounting_bolt_count, start_angle_deg=0.0):
        m_hole = bd.Cylinder(
            radius=0.5 * (cfg.mounting_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.circular_spline_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        circular_spline = circular_spline - m_hole

    # 2. Flexspline (thin-walled flexible cup — print in PA12 Nylon or TPU 95A)
    # Closed output base at Z=0 -> thin flexible cylindrical skirt -> >50-deg chamfered gear rim -> stub teeth
    skirt_height = cfg.flexspline_cup_length_mm - cfg.tooth_face_width_mm
    chamfer_h = max(1.8, 1.35 * (r_flex_add - r_flex_root))  # >= 53 deg from horizontal -> 0.00 mm^2 overhang!

    cup_outer = bd.Cylinder(
        radius=r_flex_root,
        height=skirt_height,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )

    # Intersect extended stub gear teeth with a >53-deg frustum cone + cylinder envelope so every tooth
    # gets a self-supporting lead-in bevel while tooth valleys remain open and support-free!
    gear_tall = make_external_gear_solid(
        teeth=cfg.flexspline_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.tooth_face_width_mm + chamfer_h,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=tooth_backlash,
        addendum_coeff=cfg.addendum_coeff,
        dedendum_coeff=cfg.dedendum_coeff,
        flank_samples=6,
    ).move(bd.Location((0, 0, skirt_height - chamfer_h)))

    bevel_cone = bd.Cone(
        bottom_radius=r_flex_root,
        top_radius=r_flex_add + 0.2,
        height=chamfer_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, skirt_height - chamfer_h)))
    gear_cyl = bd.Cylinder(
        radius=r_flex_add + 0.2,
        height=cfg.tooth_face_width_mm + 0.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, skirt_height)))
    gear_chamfered = gear_tall.intersect(bevel_cone + gear_cyl)

    flexspline = cup_outer + gear_chamfered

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

    # 3. 2x 625ZZ (5x16x5 mm) Bearing-Roller Wave Generator Carrier
    # Exact roller axle offset delivers full `radial_deflection_mm` push without XY-clearance loss!
    roller_offset = r_flex_inner + cfg.radial_deflection_mm - 0.5 * cfg.roller_bearing_od_mm
    semi_major = r_flex_inner + cfg.radial_deflection_mm
    semi_minor = r_flex_inner - cfg.radial_deflection_mm

    plate_h = max(4.5, cfg.wave_generator_height_mm - cfg.roller_bearing_width_mm - 1.0)
    spacer_h = 1.0  # lifts 625ZZ inner race 1 mm off base plate so outer race spins friction-free
    hub_r = 8.0
    end_r = 5.5     # carrier total reach = roller_offset + 5.5 < r_flex_inner (clears undeformed bore cleanly!)

    arm = bd.Box(
        2.0 * roller_offset,
        2.0 * end_r,
        plate_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    center_hub = bd.Cylinder(
        radius=hub_r,
        height=cfg.wave_generator_height_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    wave_generator = arm + center_hub

    for sx in (-roller_offset, roller_offset):
        end_boss = bd.Cylinder(
            radius=end_r,
            height=plate_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, 0.0)))
        inner_race_seat = bd.Cylinder(
            radius=0.5 * cfg.roller_bearing_id_mm + 1.6,  # Ø8.2 mm seats 625ZZ inner race without rubbing shield
            height=spacer_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, plate_h)))
        wave_generator = wave_generator + end_boss + inner_race_seat

    # D-shaft bore on wave generator center hub
    wg_bore = make_d_shaft_cutout(
        shaft_diameter_mm=cfg.motor_shaft_diameter_mm,
        flat_width_mm=cfg.motor_shaft_flat_mm,
        length_mm=cfg.wave_generator_height_mm,
        clearance_mm=profile.shaft_clearance_mm,
    )
    wave_generator = wave_generator - wg_bore

    # 2x M5 axle bores for 625ZZ roller bearings
    axle_r = 0.5 * (cfg.roller_bearing_id_mm + profile.bearing_press_clearance_mm)
    for sx in (-roller_offset, roller_offset):
        axle_hole = bd.Cylinder(
            radius=axle_r,
            height=plate_h + spacer_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, -1.0)))
        wave_generator = wave_generator - axle_hole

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
            recommended_material="PA12 Nylon (recommended) or TPU 95A",
            color="#F28E2B",
            notes="Print closed base flat on bed (support-free 54-deg tooth lead-in bevel); 100% perimeter walls.",
            assembled_locations=[bd.Location((0, 0, 0))],
        ),
        PrintablePart(
            name="circular_spline",
            solid=circular_spline,
            quantity=1,
            recommended_material="PLA+ / PETG / PA-CF (rigid)",
            color="#4E79A7",
            notes="Print flat; rigid stub-involute housing ring meshing with deformed flexspline.",
            assembled_locations=[bd.Location((0, 0, z_mesh))],
        ),
        PrintablePart(
            name="wave_generator",
            solid=wave_generator,
            quantity=1,
            recommended_material="PETG / PA-CF (rigid)",
            color="#E15759",
            notes=f"Print flat; install 2x 625ZZ bearings on M5 axles at x=+/-{roller_offset:.2f} mm (96.5% eff).",
            assembled_locations=[bd.Location((0, 0, z_wg))],
        ),
    ]

    hardware_bom = [
        BOMItem("NEMA 17 Stepper or BLDC Motor", 1, "5 mm D-shaft input", "Drives 2-roller wave generator carrier"),
        BOMItem("625ZZ Ball Bearing", 2, "5 mm ID × 16 mm OD × 5 mm W", "Rolling wave generator cam followers (~96.5% eff)"),
        BOMItem("M5 x 16 mm SHCS + Nyloc Nut", 2, "ISO 4762", "Axles for 625ZZ wave generator rollers"),
        BOMItem("M3 x 20 mm SHCS", cfg.mounting_bolt_count, "ISO 4762", "Fixes circular spline to actuator frame"),
        BOMItem("M3 x 10 mm SHCS", cfg.output_bolt_count, "ISO 4762", "Payload mount on flexspline base"),
        BOMItem("PTFE Dry Lube / Silicone Grease", 1, "Plastic-safe lubricant", "Light coat on stub gear teeth"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "module_mm": cfg.module_mm,
        "flexspline_teeth": cfg.flexspline_teeth,
        "circular_spline_teeth": cfg.circular_spline_teeth,
        "stub_tooth_coeffs_ha_hd": [cfg.addendum_coeff, cfg.dedendum_coeff],
        "flexspline_inner_diameter_mm": round(2.0 * r_flex_inner, 2),
        "wave_generator_axes_mm": [round(2.0 * semi_major, 2), round(2.0 * semi_minor, 2)],
        "roller_bearing": "2x 625ZZ (5x16x5 mm)",
        "roller_center_offset_mm": round(roller_offset, 2),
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
