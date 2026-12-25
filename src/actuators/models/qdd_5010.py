"""Parametric 3D-printable QDD-5010 Quasi-Direct Drive BLDC Actuator.

Hardware stack (India budget flagship):
- Motor: 5010 360KV pancake BLDC (12N14P, 7 pole pairs, 16x19 mm M3 stator mount)
- Gearbox: 9:1 single-stage involute planetary (Z_s=10, Z_p=35, Z_r=80, m=1.0 mm)
- Output bearing: 6808-2RS / 6808ZZ thin-section ball bearing (40x52x7 mm)
- Encoder: MT6701 (23x23 mm PCB) + 6x2.5 mm N35 diametric magnet
- Controller: ST B-G431B-ESC1 (30x41 mm, STM32G431CB + 40A 3-shunt FOC + CAN)
"""

from __future__ import annotations

import math

import build123d as bd

from actuators.config import PrintProfile, QDD5010Config, load_print_profile, load_qdd_5010_config
from actuators.geometry.hardware import bolt_circle_positions
from actuators.geometry.involute import make_external_gear_solid, make_internal_gear_cutout_solid
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def build_qdd_5010_actuator(
    cfg: QDD5010Config | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all 8 printable parts and assembled placements for the QDD-5010 actuator."""
    cfg = cfg or load_qdd_5010_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    r_ring_root = 0.5 * cfg.module_mm * cfg.ring_teeth + 1.25 * cfg.module_mm
    housing_od = 2.0 * (r_ring_root + cfg.housing_wall_mm)
    housing_bolt_circle = housing_od - cfg.housing_wall_mm
    flange_bolts = bolt_circle_positions(housing_bolt_circle, cfg.housing_flange_bolt_count, start_angle_deg=30.0)
    flange_hole_r = 0.5 * (cfg.housing_flange_bolt_diameter_mm + profile.xy_clearance_mm)

    # 1. Rear Electronics Cover (houses MT6701 coaxial pedestal + B-G431B-ESC1 cradle)
    rear_base_t = 3.0
    rear_outer = bd.Cylinder(
        radius=0.5 * housing_od,
        height=cfg.rear_cover_height_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    rear_cavity_r = 0.5 * housing_od - cfg.housing_wall_mm - 2.5
    rear_cavity = bd.Cylinder(
        radius=rear_cavity_r,
        height=cfg.rear_cover_height_mm - rear_base_t + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, rear_base_t)))
    rear_cover = rear_outer - rear_cavity

    # Coaxial MT6701 encoder pedestal (23x23 mm PCB pocket + 4x M2.5 mounting holes)
    pedestal_h = cfg.rear_cover_height_mm - 7.5
    pedestal = bd.Box(
        cfg.encoder_pcb_size_mm + 4.0,
        cfg.encoder_pcb_size_mm + 4.0,
        pedestal_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, rear_base_t)))
    rear_cover = rear_cover + pedestal

    half_enc = 0.5 * cfg.encoder_mount_spacing_mm
    for ex, ey in [(-half_enc, -half_enc), (half_enc, -half_enc), (half_enc, half_enc), (-half_enc, half_enc)]:
        enc_hole = bd.Cylinder(
            radius=1.25,  # M2.5 self-tapping pilot
            height=pedestal_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ex, ey, rear_base_t + 1.0)))
        rear_cover = rear_cover - enc_hole

    # Two raised mounting rails for ST B-G431B-ESC1 (30x41 mm) offset off-center in the rear bay
    esc_rail_y = 21.0
    for sx in (-16.0, 16.0):
        rail = bd.Box(
            4.5,
            8.0,
            6.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, esc_rail_y, rear_base_t)))
        rear_cover = rear_cover + rail

    # Cable exit slot (24V power + CANH/CANL) + opposite cooling vent
    for ang_deg in (0.0, 90.0, 180.0, 270.0):
        slot_w = 14.0 if ang_deg == 90.0 else 10.0
        vent = bd.Box(
            slot_w,
            cfg.housing_wall_mm + 8.0,
            8.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0, 0.5 * housing_od - 2.0, rear_base_t + 3.0))).rotate(bd.Axis.Z, ang_deg)
        rear_cover = rear_cover - vent

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.rear_cover_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        rear_cover = rear_cover - h

    # 2. Diametric Magnet Holder Cap (press-fits onto 4mm rear shaft, holds 6x2.5mm N35 magnet)
    mag_cap_od = cfg.magnet_diameter_mm + 3.2
    mag_cap_h = cfg.magnet_thickness_mm + 3.0
    mag_cap = bd.Cylinder(
        radius=0.5 * mag_cap_od,
        height=mag_cap_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    shaft_bore = bd.Cylinder(
        radius=0.5 * (cfg.motor_shaft_diameter_mm + profile.shaft_clearance_mm),
        height=3.2,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -0.2)))
    mag_pocket = bd.Cylinder(
        radius=0.5 * (cfg.magnet_diameter_mm + profile.bearing_press_clearance_mm),
        height=cfg.magnet_thickness_mm + 0.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, mag_cap_h - cfg.magnet_thickness_mm)))
    magnet_holder = mag_cap - shaft_bore - mag_pocket

    # 3. Motor Stator Mount Plate (5010 16x19 mm M3 cross + rear encoder clearance + phase wire slots)
    stator_mount = bd.Cylinder(
        radius=0.5 * housing_od,
        height=cfg.motor_mount_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    center_clear = bd.Cylinder(
        radius=7.0,  # 14 mm bore for rear shaft & magnet holder access
        height=cfg.motor_mount_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    stator_mount = stator_mount - center_clear

    # Verified 5010 360KV stator base cross pattern (16 mm along X, 19 mm along Y)
    ha = 0.5 * cfg.motor_stator_mount_spacing_a_mm
    hb = 0.5 * cfg.motor_stator_mount_spacing_b_mm
    for mx, my in [(-ha, 0.0), (ha, 0.0), (0.0, -hb), (0.0, hb)]:
        m_hole = bd.Cylinder(
            radius=0.5 * (3.2 + profile.xy_clearance_mm),
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((mx, my, -1.0)))
        stator_mount = stator_mount - m_hole

    # 3 radial wire/cooling slots around stator base
    for wx, wy in bolt_circle_positions(42.0, 3, start_angle_deg=90.0):
        w_hole = bd.Cylinder(
            radius=4.0,
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((wx, wy, -1.0)))
        stator_mount = stator_mount - w_hole

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        stator_mount = stator_mount - h

    # 4. Ring Gear Housing (lower motor bell chamber + upper 80T internal involute ring gear)
    motor_chamber_h = cfg.motor_body_height_mm + 4.5  # motor height + sun flange axial clearance
    gear_chamber_h = cfg.gear_width_mm + 2.0
    ring_total_h = motor_chamber_h + gear_chamber_h
    ring_tip_r = 0.5 * cfg.module_mm * cfg.ring_teeth - 0.90 * cfg.module_mm

    ring_outer = bd.Cylinder(
        radius=0.5 * housing_od,
        height=ring_total_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # Lower motor chamber has same ID as internal gear tip circle -> 100% support-free print!
    motor_bore = bd.Cylinder(
        radius=ring_tip_r,
        height=motor_chamber_h + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -0.5)))

    ring_phase = (math.pi / cfg.ring_teeth) if (cfg.planet_teeth % 2 == 0) else 0.0
    ring_gear_cut = make_internal_gear_cutout_solid(
        teeth=cfg.ring_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=gear_chamber_h + 2.0,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        phase_rad=ring_phase,
        flank_samples=6,
    ).move(bd.Location((0, 0, motor_chamber_h - 0.5)))
    ring_housing = ring_outer - motor_bore - ring_gear_cut

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=ring_total_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        ring_housing = ring_housing - h

    # 5. Flanged Sun Gear Hub (bolts directly onto 5010 rotor bell + 4mm shaft pilot)
    sun_flange_t = 3.5
    sun_flange = bd.Cylinder(
        radius=12.0,  # 24 mm flange clears M3 bell bolts at 12 mm BCD
        height=sun_flange_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    sun_teeth_solid = make_external_gear_solid(
        teeth=cfg.sun_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.gear_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        flank_samples=8,
    ).move(bd.Location((0, 0, sun_flange_t)))
    sun_hub = sun_flange + sun_teeth_solid

    sun_shaft_bore = bd.Cylinder(
        radius=0.5 * (cfg.motor_shaft_diameter_mm + profile.shaft_clearance_mm),
        height=sun_flange_t + cfg.gear_width_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    sun_hub = sun_hub - sun_shaft_bore

    for bx, by in bolt_circle_positions(cfg.motor_bell_bolt_circle_mm, max(2, cfg.motor_bell_bolt_count), start_angle_deg=0.0):
        b_hole = bd.Cylinder(
            radius=0.5 * (3.2 + profile.xy_clearance_mm),
            height=sun_flange_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -1.0)))
        sun_hub = sun_hub - b_hole

    # 6. Planet Gear (35T involute spur gear, print 3x)
    planet_raw = make_external_gear_solid(
        teeth=cfg.planet_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.gear_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        flank_samples=6,
    )
    planet_bore = bd.Cylinder(
        radius=0.5 * (cfg.planet_pin_diameter_mm + profile.xy_clearance_mm),
        height=cfg.gear_width_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    planet_gear = planet_raw - planet_bore

    # 7. Output Carrier with Integrated 6808ZZ 40 mm Bearing Journal & Output Flange
    carrier_od = 2.0 * (cfg.carrier_radius_mm + 0.5 * cfg.planet_pin_diameter_mm + 4.0)
    carrier_disc = bd.Cylinder(
        radius=0.5 * carrier_od,
        height=cfg.carrier_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # 40 mm bearing inner-race journal rises through 6808ZZ (7 mm wide) + 1.5 mm proud output face
    journal_h = cfg.output_bearing_width_mm + 2.0
    bearing_journal = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_id_mm - profile.bearing_press_clearance_mm),
        height=journal_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.carrier_thickness_mm)))
    output_carrier = carrier_disc + bearing_journal

    # Hollow center bore (14 mm) for through-joint wiring or output encoder magnet mount
    carrier_bore = bd.Cylinder(
        radius=7.0,
        height=cfg.carrier_thickness_mm + journal_h + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    output_carrier = output_carrier - carrier_bore

    planet_angles = [2.0 * math.pi * i / cfg.num_planets for i in range(cfg.num_planets)]
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        p_hole = bd.Cylinder(
            radius=0.5 * (cfg.planet_pin_diameter_mm + profile.bearing_press_clearance_mm),
            height=cfg.carrier_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, -1.0)))
        output_carrier = output_carrier - p_hole

    for ox, oy in bolt_circle_positions(cfg.output_bolt_circle_mm, cfg.output_bolt_count, start_angle_deg=0.0):
        o_hole = bd.Cylinder(
            radius=0.5 * (cfg.output_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.carrier_thickness_mm + journal_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ox, oy, -1.0)))
        output_carrier = output_carrier - o_hole

    # 8. Front Bearing Cap (captures 6808ZZ 52 mm outer race against cantilever arm loads)
    front_cap = bd.Cylinder(
        radius=0.5 * housing_od,
        height=cfg.front_cap_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # Bearing outer-race seat from bottom face up to retaining lip
    bearing_seat_r = 0.5 * (cfg.output_bearing_od_mm + profile.bearing_press_clearance_mm)
    bearing_seat = bd.Cylinder(
        radius=bearing_seat_r,
        height=cfg.output_bearing_width_mm + 0.3,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -0.2)))
    # Clear bore through retaining lip (smaller than 52 mm OD, larger than 40 mm journal OD)
    lip_clear = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_od_mm - 5.0),
        height=cfg.front_cap_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    front_cap = front_cap - bearing_seat - lip_clear

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.front_cap_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        front_cap = front_cap - h

    # Compute exact coaxial assembled stack positions along Z
    z_rear = 0.0
    z_stator = cfg.rear_cover_height_mm
    z_magnet = z_stator - mag_cap_h + 1.5
    z_ring = z_stator + cfg.motor_mount_thickness_mm
    z_sun = z_ring + motor_chamber_h - sun_flange_t + 1.0
    z_gears = z_sun + sun_flange_t
    z_carrier = z_ring + ring_total_h - 0.5
    z_front_cap = z_carrier + cfg.carrier_thickness_mm - 0.5

    planet_locations: list[bd.Location] = []
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        spin_rad = ang + math.pi + (math.pi / cfg.planet_teeth if cfg.planet_teeth % 2 == 0 else 0.0) - (
            ang * cfg.sun_teeth / cfg.planet_teeth
        )
        planet_locations.append(bd.Location((px, py, z_gears), (0, 0, math.degrees(spin_rad))))

    parts = [
        PrintablePart(
            name="rear_electronics_cover",
            solid=rear_cover,
            quantity=1,
            recommended_material=profile.material,
            color="#334155",
            notes="Print flat base-down; mounts MT6701 PCB coaxially (1.2 mm air gap) & B-G431B-ESC1.",
            assembled_locations=[bd.Location((0, 0, z_rear))],
        ),
        PrintablePart(
            name="magnet_holder_cap",
            solid=magnet_holder,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#A855F7",
            notes="Press-fit 6x2.5 mm N35 diametric magnet in top pocket; glue onto 4 mm motor shaft.",
            assembled_locations=[bd.Location((0, 0, z_magnet))],
        ),
        PrintablePart(
            name="motor_stator_mount",
            solid=stator_mount,
            quantity=1,
            recommended_material="PETG / PA-CF (high temp)",
            color="#59A14F",
            notes="Bolts to 5010 stator (16x19 mm M3 cross). Route 3 phase leads through side slots.",
            assembled_locations=[bd.Location((0, 0, z_stator))],
        ),
        PrintablePart(
            name="ring_gear_housing",
            solid=ring_housing,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#4E79A7",
            notes="Print flat base-down, 5 walls, outer wall first for accurate 80T internal gear.",
            assembled_locations=[bd.Location((0, 0, z_ring))],
        ),
        PrintablePart(
            name="sun_gear_hub",
            solid=sun_hub,
            quantity=1,
            recommended_material="PA-CF / PETG (100% infill)",
            color="#E15759",
            notes="Print flange-down at 0.16 mm layer height; bolts directly onto 5010 rotor bell (12 mm BCD).",
            assembled_locations=[bd.Location((0, 0, z_sun))],
        ),
        PrintablePart(
            name="planet_gear",
            solid=planet_gear,
            quantity=cfg.num_planets,
            recommended_material="PA-CF / PETG",
            color="#F28E2B",
            notes=f"Print {cfg.num_planets}x identical 35T gears; apply light PTFE/silicone grease.",
            assembled_locations=planet_locations,
        ),
        PrintablePart(
            name="output_carrier",
            solid=output_carrier,
            quantity=1,
            recommended_material="PA-CF / PETG (5 walls)",
            color="#76B7B2",
            notes="Press 6808ZZ (40 mm ID) onto raised journal; install 3x M5 planet axle pins.",
            assembled_locations=[bd.Location((0, 0, z_carrier))],
        ),
        PrintablePart(
            name="front_bearing_cap",
            solid=front_cap,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#64748B",
            notes="Print flat top-down (lip on bed); captures 6808ZZ 52 mm outer race.",
            assembled_locations=[bd.Location((0, 0, z_front_cap))],
        ),
    ]

    hardware_bom = [
        BOMItem("5010 360KV Pancake BLDC Motor", 1, "12N14P (7 pole pairs), Ø50 mm, 4 mm shaft, 16x19 mm M3 mount", "Robu.in / FlyRobo (~₹1,066–₹1,499)"),
        BOMItem("ST B-G431B-ESC1 Discovery", 1, "STM32G431CB, 40A FOC, 3-shunt current sense, onboard CAN", "Evelta Mumbai (~₹2,791–₹3,802)"),
        BOMItem("MT6701 Magnetic Encoder Module", 1, "14-bit ABZ/I2C/SSI + Ø6x2.5 mm N35 diametric magnet", "Robu.in XJX-134 (₹269)"),
        BOMItem("6808-2RS / 6808ZZ Ball Bearing", 1, "40 mm ID × 52 mm OD × 7 mm W thin-section bearing", "Local bearing shop / Robu (~₹120–₹350)"),
        BOMItem("M5 x 20 mm Dowel Pin or Shoulder Bolt", cfg.num_planets, "5 mm OD steel pins", "Planet gear axles"),
        BOMItem("M3 x 60 mm SHCS + M3 Nuts", cfg.housing_flange_bolt_count, "ISO 4762 full-stack tie bolts", "Clamps rear cover through front bearing cap"),
        BOMItem("M3 x 8 mm SHCS", 6, "ISO 4762", "4x stator mount + 2x sun hub to 5010 bell"),
        BOMItem("M2.5 x 6 mm Screws", 4, "ISO 7045", "Mounts MT6701 PCB onto coaxial pedestal"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "module_mm": cfg.module_mm,
        "teeth_sun_planet_ring": [cfg.sun_teeth, cfg.planet_teeth, cfg.ring_teeth],
        "num_planets": cfg.num_planets,
        "motor": "5010 360KV (12N14P, 7 pole pairs)",
        "driver": "ST B-G431B-ESC1 (STM32G431CB, 40A FOC, CAN)",
        "encoder": "MT6701 (14-bit ABZ -> TIM4 PB6/PB7/PB8)",
        "output_bearing": "6808ZZ (40x52x7 mm)",
        "housing_od_mm": round(housing_od, 2),
        "total_assembled_height_mm": round(z_front_cap + cfg.front_cap_thickness_mm, 2),
    }

    return ActuatorAssembly(
        name=cfg.name,
        actuator_type="qdd_5010",
        gear_ratio=cfg.gear_ratio,
        print_profile=profile,
        parts=parts,
        hardware_bom=hardware_bom,
        specs=specs,
    )
