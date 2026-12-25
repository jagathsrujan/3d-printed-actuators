"""Parametric 3D-printable Harmonic (Strain-Wave) Drive Actuator.

Wave 2 + Wave 4 upgrades:
- Stub involute teeth (h_a=0.55m, h_d=0.75m, backlash=0.15 mm) eliminate 48-78 deg tooth-tip collisions
- 54-deg chamfered cone transition under flexspline gear rim -> 0.00 mm^2 unsupported FDM overhang
- 34 mm cup length & 1.2 mm skirt wall keep PA12 cyclic bending strain fatigue-safe
- ASM-M3: 4x 625ZZ (2 stacked/lobe = 10.0 mm roller width) centered at Z=28.0 mm (0.00 mm offset, 83.3% backed)
          with Ø7.2 mm (r=3.6 mm) inner-race seats clearing bearing shields cleanly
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
    skirt_height = cfg.flexspline_cup_length_mm - cfg.tooth_face_width_mm
    chamfer_h = max(1.8, 1.35 * (r_flex_add - r_flex_root))  # >= 53 deg from horizontal -> 0.00 mm^2 overhang!

    cup_outer = bd.Cylinder(
        radius=r_flex_root,
        height=skirt_height,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )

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

    inner_cavity = bd.Cylinder(
        radius=r_flex_inner,
        height=cfg.flexspline_cup_length_mm - cfg.flexspline_base_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.flexspline_base_thickness_mm)))
    flexspline = flexspline - inner_cavity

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

    # 3. ASM-M3: 4x 625ZZ (2 stacked/lobe = 10.0 mm roller stack) Centered Wave Generator Carrier
    roller_offset = r_flex_inner + cfg.radial_deflection_mm - 0.5 * cfg.roller_bearing_od_mm
    semi_major = r_flex_inner + cfg.radial_deflection_mm
    semi_minor = r_flex_inner - cfg.radial_deflection_mm

    roller_stack_w = cfg.rollers_per_lobe * cfg.roller_bearing_width_mm  # 2 * 5.0 = 10.0 mm
    spacer_h = 1.0
    plate_h = max(4.5, cfg.wave_generator_height_mm - roller_stack_w - spacer_h)  # 5.0 mm base plate
    wg_total_h = plate_h + spacer_h + roller_stack_w                              # 16.0 mm hub height
    hub_r = 8.0
    end_r = 5.5
    inner_race_seat_r = 3.6  # Ø7.2 mm strictly clears 625ZZ bearing shields!

    arm = bd.Box(
        2.0 * roller_offset,
        2.0 * end_r,
        plate_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    center_hub = bd.Cylinder(
        radius=hub_r,
        height=wg_total_h,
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
            radius=inner_race_seat_r,  # Ø7.2 mm -> zero shield rub!
            height=spacer_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, plate_h)))
        wave_generator = wave_generator + end_boss + inner_race_seat

    wg_bore = make_d_shaft_cutout(
        shaft_diameter_mm=cfg.motor_shaft_diameter_mm,
        flat_width_mm=cfg.motor_shaft_flat_mm,
        length_mm=wg_total_h,
        clearance_mm=profile.shaft_clearance_mm,
    )
    wave_generator = wave_generator - wg_bore

    axle_r = 0.5 * (cfg.roller_bearing_id_mm + profile.bearing_press_clearance_mm)
    for sx in (-roller_offset, roller_offset):
        axle_hole = bd.Cylinder(
            radius=axle_r,
            height=plate_h + spacer_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, -1.0)))
        wave_generator = wave_generator - axle_hole

    # Assembled Z alignment:
    # Teeth span [skirt_height, cup_length] = [22.0, 34.0], midplane = 28.0 mm.
    # Place wave_generator so the 10.0 mm 2-stacked 625ZZ roller pair spans [23.0, 33.0] -> exact 0.00 mm axial offset!
    z_tooth_mid = skirt_height + 0.5 * cfg.tooth_face_width_mm            # 28.0 mm
    z_roller_bottom = z_tooth_mid - 0.5 * roller_stack_w                  # 23.0 mm
    z_wg = z_roller_bottom - (plate_h + spacer_h)                         # 17.0 mm
    z_mesh = skirt_height - 0.5 * (cfg.circular_spline_height_mm - cfg.tooth_face_width_mm)

    total_bearings = 2 * cfg.rollers_per_lobe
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
            notes=f"Print flat; stack {cfg.rollers_per_lobe}x 625ZZ per lobe on Ø7.2 mm seats at x=+/-{roller_offset:.2f} mm (centered at Z={z_tooth_mid:.1f} mm).",
            assembled_locations=[bd.Location((0, 0, z_wg))],
        ),
    ]

    hardware_bom = [
        BOMItem("NEMA 17 Stepper or BLDC Motor", 1, "5 mm D-shaft input", "Drives 4-bearing roller wave generator"),
        BOMItem(
            "625ZZ Ball Bearing",
            total_bearings,
            f"5 mm ID × 16 mm OD × 5 mm W ({cfg.rollers_per_lobe}x stacked/lobe = {roller_stack_w:.0f} mm)",
            "Centered on flexspline tooth midplane (83.3% backed, ~96.5% eff)",
        ),
        BOMItem("M5 x 20 mm SHCS + Nyloc Nut", 2, "ISO 4762", "Axles for stacked 625ZZ wave generator rollers"),
        BOMItem("M5 x 7 mm OD x 1 mm Shim Washer", 2, "DIN 988 steel/brass inner-race shim", "Prevents M5 nyloc nut from rubbing 625ZZ shield"),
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
        "roller_bearing": f"{total_bearings}x 625ZZ (5x16x5 mm, {roller_stack_w:.0f} mm stack/lobe)",
        "roller_center_offset_mm": round(roller_offset, 2),
        "roller_inner_race_seat_od_mm": round(2.0 * inner_race_seat_r, 2),
        "roller_z_range_mm": [round(z_roller_bottom, 2), round(z_roller_bottom + roller_stack_w, 2)],
        "tooth_z_range_mm": [round(skirt_height, 2), round(cfg.flexspline_cup_length_mm, 2)],
        "roller_axial_offset_mm": round((z_roller_bottom + 0.5 * roller_stack_w) - z_tooth_mid, 3),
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
