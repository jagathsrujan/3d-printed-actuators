"""Parametric 3D-printable Cycloidal Drive Actuator."""

from __future__ import annotations

import build123d as bd

from actuators.config import CycloidalConfig, PrintProfile, load_cycloidal_config, load_print_profile
from actuators.geometry.cycloid import make_cycloid_disc_solid
from actuators.geometry.hardware import bolt_circle_positions, make_d_shaft_cutout, nema_mount_positions
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def build_cycloidal_actuator(
    cfg: CycloidalConfig | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all printable parts and assembled placements for a cycloidal drive actuator."""
    cfg = cfg or load_cycloidal_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    r_ring_pins = 0.5 * cfg.ring_pin_circle_diameter_mm
    housing_od = cfg.ring_pin_circle_diameter_mm + cfg.ring_pin_diameter_mm + 2.0 * cfg.housing_wall_mm
    housing_inner_pocket_r = r_ring_pins + 0.5 * cfg.ring_pin_diameter_mm + 0.8

    # 1. Fixed ring-pin housing with integrated outer pins & NEMA 17 base mount
    pin_height = cfg.disc_thickness_mm + 1.5
    housing_total_h = cfg.housing_base_thickness_mm + pin_height

    outer_cyl = bd.Cylinder(
        radius=0.5 * housing_od,
        height=housing_total_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    inner_pocket = bd.Cylinder(
        radius=housing_inner_pocket_r,
        height=pin_height + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.housing_base_thickness_mm)))
    ring_housing = outer_cyl - inner_pocket

    # Add integrated ring pins protruding inward along the inner housing wall
    pin_positions = bolt_circle_positions(cfg.ring_pin_circle_diameter_mm, cfg.num_ring_pins, start_angle_deg=0.0)
    for px, py in pin_positions:
        pin = bd.Cylinder(
            radius=0.5 * cfg.ring_pin_diameter_mm,
            height=pin_height,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, cfg.housing_base_thickness_mm)))
        ring_housing = ring_housing + pin

    # NEMA 17 pilot bore + 4 mounting holes in base
    pilot_bore = bd.Cylinder(
        radius=0.5 * (cfg.motor_pilot_diameter_mm + profile.xy_clearance_mm),
        height=cfg.housing_base_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    ring_housing = ring_housing - pilot_bore

    for mx, my in nema_mount_positions(cfg.motor_bolt_spacing_mm):
        m_hole = bd.Cylinder(
            radius=0.5 * (3.2 + profile.xy_clearance_mm),
            height=cfg.housing_base_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((mx, my, -1.0)))
        ring_housing = ring_housing - m_hole

    # 2. Cycloid disc with central 608 bearing pocket & circular output pin holes
    disc = make_cycloid_disc_solid(
        num_lobes=cfg.num_lobes,
        ring_pin_circle_diameter_mm=cfg.ring_pin_circle_diameter_mm,
        ring_pin_diameter_mm=cfg.ring_pin_diameter_mm,
        eccentricity_mm=cfg.eccentricity_mm,
        thickness_mm=cfg.disc_thickness_mm,
        clearance_mm=profile.xy_clearance_mm,
    )
    bearing_bore = bd.Cylinder(
        radius=0.5 * (cfg.central_bearing_od_mm + profile.bearing_press_clearance_mm),
        height=cfg.disc_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    disc = disc - bearing_bore

    output_hole_dia = cfg.output_pin_diameter_mm + 2.0 * cfg.eccentricity_mm + profile.xy_clearance_mm
    for ox, oy in bolt_circle_positions(cfg.output_pin_circle_diameter_mm, cfg.num_output_pins, start_angle_deg=0.0):
        out_hole = bd.Cylinder(
            radius=0.5 * output_hole_dia,
            height=cfg.disc_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ox, oy, -1.0)))
        disc = disc - out_hole

    # 3. Eccentric input cam (mounts on NEMA 17 D-shaft, drives 608 bearing inner race at +e offset)
    cam_flange_h = 3.0
    cam_boss_h = cfg.disc_thickness_mm
    cam_flange = bd.Cylinder(
        radius=0.5 * cfg.central_bearing_id_mm + cfg.eccentricity_mm + 3.0,
        height=cam_flange_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    cam_eccentric_boss = bd.Cylinder(
        radius=0.5 * (cfg.central_bearing_id_mm - profile.bearing_press_clearance_mm),
        height=cam_boss_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((cfg.eccentricity_mm, 0, cam_flange_h)))
    eccentric_cam = cam_flange + cam_eccentric_boss

    # Rotate D-flat onto -X side (thin side opposite +e offset) so minimum boss wall >= 1.44 mm with 6800ZZ!
    d_shaft = make_d_shaft_cutout(
        shaft_diameter_mm=cfg.motor_shaft_diameter_mm,
        flat_width_mm=cfg.motor_shaft_flat_mm,
        length_mm=cam_flange_h + cam_boss_h,
        clearance_mm=profile.shaft_clearance_mm,
    ).rotate(bd.Axis.Z, 180.0)
    eccentric_cam = eccentric_cam - d_shaft

    # 4. Output pin carrier (flange + integrated output pins that ride inside cycloid disc holes)
    carrier_od = cfg.output_pin_circle_diameter_mm + cfg.output_pin_diameter_mm + 12.0
    carrier_plate = bd.Cylinder(
        radius=0.5 * carrier_od,
        height=cfg.carrier_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    output_pin_len = cfg.disc_thickness_mm - 0.5
    for ox, oy in bolt_circle_positions(cfg.output_pin_circle_diameter_mm, cfg.num_output_pins, start_angle_deg=0.0):
        out_pin = bd.Cylinder(
            radius=0.5 * cfg.output_pin_diameter_mm,
            height=output_pin_len,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ox, oy, cfg.carrier_thickness_mm)))
        carrier_plate = carrier_plate + out_pin

    # Center clearance bore + output bolt circle
    carrier_center_hole = bd.Cylinder(
        radius=0.5 * (cfg.central_bearing_id_mm + 4.0),
        height=cfg.carrier_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    carrier_plate = carrier_plate - carrier_center_hole

    for bx, by in bolt_circle_positions(cfg.output_bolt_circle_mm, cfg.output_bolt_count, start_angle_deg=45.0):
        b_hole = bd.Cylinder(
            radius=0.5 * (cfg.output_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.carrier_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -1.0)))
        carrier_plate = carrier_plate - b_hole

    # Assembled locations:
    # - Housing starts at Z=0
    # - Eccentric cam flange sits inside base pocket, boss rises through disc center
    # - Cycloid disc sits at (+e, 0, base + 0.75) contacting ring pin at (+R, 0)
    # - Output carrier flipped upside-down (rotated 180 deg around X) so its pins drop down into disc holes
    z_disc = cfg.housing_base_thickness_mm + 0.75
    z_cam = z_disc - cam_flange_h
    z_carrier_top = z_disc + cfg.disc_thickness_mm + cfg.carrier_thickness_mm + 0.75

    parts = [
        PrintablePart(
            name="ring_pin_housing",
            solid=ring_housing,
            quantity=1,
            recommended_material=profile.material,
            color="#4E79A7",
            notes="Print flat with base on build plate; outer ring pins print vertically without supports.",
            assembled_locations=[bd.Location((0, 0, 0))],
        ),
        PrintablePart(
            name="eccentric_cam",
            solid=eccentric_cam,
            quantity=1,
            recommended_material="PA-CF / PETG / PLA+",
            color="#E15759",
            notes="Print flange-down; D-flat oriented on -X for >=1.4 mm wall; press-fit 2x 6800ZZ (10x19x5).",
            assembled_locations=[bd.Location((0, 0, z_cam))],
        ),
        PrintablePart(
            name="cycloid_disc",
            solid=disc,
            quantity=1,
            recommended_material="PA-CF / PETG / PLA+",
            color="#F28E2B",
            notes="Print flat (48 pts/lobe, 5 walls); press 2x stacked 6800ZZ (10x19x5 mm) into center bore.",
            assembled_locations=[bd.Location((cfg.eccentricity_mm, 0, z_disc))],
        ),
        PrintablePart(
            name="output_carrier",
            solid=carrier_plate,
            quantity=1,
            recommended_material=profile.material,
            color="#76B7B2",
            notes="Print flange-down with output pins pointing up; flips onto cycloid disc during assembly.",
            assembled_locations=[bd.Location((0, 0, z_carrier_top), (180, 0, 0))],
        ),
    ]

    hardware_bom = [
        BOMItem("NEMA 17 Stepper Motor", 1, "42x42 mm, 5 mm D-shaft (4.5 mm flat)", "Input drive"),
        BOMItem("6800ZZ Ball Bearing", 2, "10 mm ID × 19 mm OD × 5 mm W (stacked pair = 10 mm)", "Eccentric bearing inside cycloid disc"),
        BOMItem("M3 x 8 mm SHCS", 4, "ISO 4762", "Motor to ring-pin housing"),
        BOMItem("M3 x 12 mm SHCS", cfg.output_bolt_count, "ISO 4762", "Payload attachment to output carrier"),
        BOMItem("PTFE / Silicone Grease", 1, "Plastic-safe lubricant", "Light coat on ring pins & output pins"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "num_lobes": cfg.num_lobes,
        "num_ring_pins": cfg.num_ring_pins,
        "eccentricity_mm": cfg.eccentricity_mm,
        "trochoid_ratio_k1": round(cfg.trochoid_ratio, 3),
        "housing_od_mm": round(housing_od, 2),
        "output_hole_diameter_mm": round(output_hole_dia, 2),
        "total_assembled_height_mm": round(z_carrier_top, 2),
    }

    return ActuatorAssembly(
        name=cfg.name,
        actuator_type="cycloidal_drive",
        gear_ratio=cfg.gear_ratio,
        print_profile=profile,
        parts=parts,
        hardware_bom=hardware_bom,
        specs=specs,
    )
