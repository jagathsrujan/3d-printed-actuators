"""Parametric 3D-printable Planetary Gearbox Rotary Actuator."""

from __future__ import annotations

import math

import build123d as bd

from actuators.config import PlanetaryConfig, PrintProfile, load_planetary_config, load_print_profile
from actuators.geometry.hardware import bolt_circle_positions, make_d_shaft_cutout, nema_mount_positions
from actuators.geometry.involute import make_external_gear_solid, make_internal_gear_cutout_solid
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def build_planetary_actuator(
    cfg: PlanetaryConfig | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all printable parts and assembled placements for a planetary gearbox actuator."""
    cfg = cfg or load_planetary_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    r_ring_root = 0.5 * cfg.module_mm * cfg.ring_teeth + 1.25 * cfg.module_mm
    housing_od = 2.0 * (r_ring_root + cfg.housing_wall_mm)
    housing_bolt_circle = housing_od - cfg.housing_wall_mm

    # 1. Sun gear (mounts onto motor D-shaft)
    sun_raw = make_external_gear_solid(
        teeth=cfg.sun_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.gear_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
    )
    sun_bore = make_d_shaft_cutout(
        shaft_diameter_mm=cfg.motor_shaft_diameter_mm,
        flat_width_mm=cfg.motor_shaft_flat_mm,
        length_mm=cfg.gear_width_mm,
        clearance_mm=profile.shaft_clearance_mm,
    )
    sun_gear = sun_raw - sun_bore

    # 2. Planet gear (single print-ready solid; quantity = num_planets)
    planet_raw = make_external_gear_solid(
        teeth=cfg.planet_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.gear_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
    )
    planet_bore = bd.Cylinder(
        radius=0.5 * (cfg.planet_pin_diameter_mm + profile.xy_clearance_mm),
        height=cfg.gear_width_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    planet_gear = planet_raw - planet_bore

    # 3. Ring gear housing (internal involute ring gear + outer mounting bolt holes)
    # If planet_teeth is even, ring must be shifted by half a pitch so planets mesh both sun and ring.
    ring_phase = (math.pi / cfg.ring_teeth) if (cfg.planet_teeth % 2 == 0) else 0.0
    ring_height = cfg.gear_width_mm + 1.5  # slight axial clearance for gear stack
    ring_outer = bd.Cylinder(
        radius=0.5 * housing_od,
        height=ring_height,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    ring_cutout = make_internal_gear_cutout_solid(
        teeth=cfg.ring_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=ring_height + 2.0,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        phase_rad=ring_phase,
    ).move(bd.Location((0, 0, -1.0)))
    ring_housing = ring_outer - ring_cutout

    for hx, hy in bolt_circle_positions(housing_bolt_circle, cfg.housing_flange_bolt_count, start_angle_deg=30.0):
        hole = bd.Cylinder(
            radius=0.5 * (cfg.housing_flange_bolt_diameter_mm + profile.xy_clearance_mm),
            height=ring_height + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        ring_housing = ring_housing - hole

    # 4. Planet carrier with integrated pins (or press-fit M5 pin bosses) & output flange
    carrier_od = 2.0 * (cfg.carrier_radius_mm + 0.5 * cfg.planet_pin_diameter_mm + 3.5)
    carrier_base = bd.Cylinder(
        radius=0.5 * carrier_od,
        height=cfg.carrier_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # Central raised output boss on top of carrier
    output_boss_h = 5.0
    output_boss = bd.Cylinder(
        radius=0.5 * cfg.output_hub_diameter_mm,
        height=output_boss_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.carrier_thickness_mm)))
    carrier = carrier_base + output_boss

    # Lightening center bore
    center_bore = bd.Cylinder(
        radius=0.5 * (cfg.motor_shaft_diameter_mm + 3.0),
        height=cfg.carrier_thickness_mm + output_boss_h + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    carrier = carrier - center_bore

    # Planet axle pin holes (designed for M5 bolts/dowels)
    planet_angles = [2.0 * math.pi * i / cfg.num_planets for i in range(cfg.num_planets)]
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        pin_hole = bd.Cylinder(
            radius=0.5 * (cfg.planet_pin_diameter_mm + profile.bearing_press_clearance_mm),
            height=cfg.carrier_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, -1.0)))
        carrier = carrier - pin_hole

    # Output flange bolt pattern
    for bx, by in bolt_circle_positions(cfg.output_bolt_circle_mm, cfg.output_bolt_count, start_angle_deg=45.0):
        bolt_hole = bd.Cylinder(
            radius=0.5 * (cfg.output_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.carrier_thickness_mm + output_boss_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -1.0)))
        carrier = carrier - bolt_hole

    # 5. Motor mount plate (NEMA 17 pilot + 4 bolt holes + ring housing bolt pattern)
    mount_plate = bd.Cylinder(
        radius=0.5 * housing_od,
        height=cfg.motor_mount_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    pilot_hole = bd.Cylinder(
        radius=0.5 * (cfg.motor_pilot_diameter_mm + profile.xy_clearance_mm),
        height=cfg.motor_mount_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    mount_plate = mount_plate - pilot_hole

    for mx, my in nema_mount_positions(cfg.motor_bolt_spacing_mm):
        m_hole = bd.Cylinder(
            radius=0.5 * (3.2 + profile.xy_clearance_mm),
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((mx, my, -1.0)))
        mount_plate = mount_plate - m_hole

    for hx, hy in bolt_circle_positions(housing_bolt_circle, cfg.housing_flange_bolt_count, start_angle_deg=30.0):
        h_hole = bd.Cylinder(
            radius=0.5 * (cfg.housing_flange_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        mount_plate = mount_plate - h_hole

    # Compute exact assembled placements along Z so gears mesh cleanly without overlap
    z_mount = 0.0
    z_ring = cfg.motor_mount_thickness_mm
    z_gears = z_ring + 0.75
    z_carrier = z_ring + ring_height + 0.5

    planet_locations: list[bd.Location] = []
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        # Rotate planet so a space faces the sun tooth along its radial line
        spin_rad = ang + math.pi + (math.pi / cfg.planet_teeth if cfg.planet_teeth % 2 == 0 else 0.0) - (
            ang * cfg.sun_teeth / cfg.planet_teeth
        )
        planet_locations.append(bd.Location((px, py, z_gears), (0, 0, math.degrees(spin_rad))))

    parts = [
        PrintablePart(
            name="motor_mount_plate",
            solid=mount_plate,
            quantity=1,
            recommended_material=profile.material,
            color="#59A14F",
            notes="Print flat; NEMA 17 pilot bore faces motor.",
            assembled_locations=[bd.Location((0, 0, z_mount))],
        ),
        PrintablePart(
            name="ring_gear_housing",
            solid=ring_housing,
            quantity=1,
            recommended_material=profile.material,
            color="#4E79A7",
            notes="Print flat with outer walls first for accurate internal gear teeth.",
            assembled_locations=[bd.Location((0, 0, z_ring))],
        ),
        PrintablePart(
            name="sun_gear",
            solid=sun_gear,
            quantity=1,
            recommended_material="PA-CF / PETG / PLA+",
            color="#E15759",
            notes="Press-fit onto NEMA 17 5mm D-shaft.",
            assembled_locations=[bd.Location((0, 0, z_gears))],
        ),
        PrintablePart(
            name="planet_gear",
            solid=planet_gear,
            quantity=cfg.num_planets,
            recommended_material="PA-CF / PETG / PLA+",
            color="#F28E2B",
            notes=f"Print {cfg.num_planets}x identical copies; light PTFE/silicone grease recommended.",
            assembled_locations=planet_locations,
        ),
        PrintablePart(
            name="planet_carrier",
            solid=carrier,
            quantity=1,
            recommended_material=profile.material,
            color="#76B7B2",
            notes="Print flat with output hub facing up; install M5 dowel/shoulder bolts for planets.",
            assembled_locations=[bd.Location((0, 0, z_carrier))],
        ),
    ]

    hardware_bom = [
        BOMItem("NEMA 17 Stepper Motor", 1, "42x42 mm, 5 mm D-shaft (4.5 mm flat)", "Input drive"),
        BOMItem("M3 x 8 mm SHCS", 4, "ISO 4762", "Motor to mount plate"),
        BOMItem("M3 x 25 mm SHCS + Nut", cfg.housing_flange_bolt_count, "ISO 4762 + M3 hex/heat-set", "Mount plate to ring housing"),
        BOMItem("M5 x 20 mm Dowel Pin or Shoulder Bolt", cfg.num_planets, "5 mm OD", "Planet gear axles in carrier"),
        BOMItem("PTFE / Silicone Grease", 1, "Plastic-safe lubricant", "Light coat on gear flanks"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "module_mm": cfg.module_mm,
        "teeth_sun_planet_ring": [cfg.sun_teeth, cfg.planet_teeth, cfg.ring_teeth],
        "num_planets": cfg.num_planets,
        "housing_od_mm": round(housing_od, 2),
        "carrier_radius_mm": round(cfg.carrier_radius_mm, 2),
        "total_assembled_height_mm": round(z_carrier + cfg.carrier_thickness_mm + output_boss_h, 2),
    }

    return ActuatorAssembly(
        name=cfg.name,
        actuator_type="planetary_gearbox",
        gear_ratio=cfg.gear_ratio,
        print_profile=profile,
        parts=parts,
        hardware_bom=hardware_bom,
        specs=specs,
    )
