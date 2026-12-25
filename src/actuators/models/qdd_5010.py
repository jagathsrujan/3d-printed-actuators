"""Parametric 3D-printable QDD-5010 v2 Quasi-Direct Drive BLDC Actuator.

Hardware stack (India budget flagship):
- Motor: 5010 360KV pancake BLDC (12N14P, 7 pole pairs, 16x19 mm M3 stator mount)
- Gearbox (D3): 6.5:1 profile-shifted involute planetary (Z_s=12, Z_p=27, Z_r=66, m=1.25 mm)
- Output bearing: 6808-2RS / 6808ZZ thin-section ball bearing (40x52x7 mm)
- Encoder: MT6701 (23x23 mm PCB) + 6x2.5 mm N35 diametric magnet (1.25 mm air gap)
- Controller: ST B-G431B-ESC1 (30x41x12 mm, STM32G431CB + 40A 3-shunt FOC + CAN)
"""

from __future__ import annotations

import math

import build123d as bd

from actuators.config import PrintProfile, QDD5010Config, load_print_profile, load_qdd_5010_config
from actuators.geometry.hardware import bolt_circle_positions
from actuators.geometry.involute import make_external_gear_solid, make_internal_gear_cutout_solid
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def _make_flanged_barrel(
    barrel_radius: float,
    height: float,
    bolt_positions: list[tuple[float, float]],
    ear_radius: float,
) -> bd.Part:
    """Create a cylinder with integrated full-height scalloped radial bolt bosses."""
    body = bd.Cylinder(
        radius=barrel_radius,
        height=height,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    for bx, by in bolt_positions:
        ear = bd.Cylinder(
            radius=ear_radius,
            height=height,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, 0.0)))
        body = body + ear
    return body


def _make_diamond_vent_prism(
    w_half: float,
    h_half: float,
    z_center: float,
    radial_length: float,
) -> bd.Part:
    """Build a >45-deg self-supporting diamond prism centered along Y for radial vents."""
    pts = [
        (0.0, z_center - h_half),
        (w_half, z_center),
        (0.0, z_center + h_half),
        (-w_half, z_center),
    ]
    with bd.BuildPart() as vent:
        with bd.BuildSketch(bd.Plane.XZ):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=0.5 * radial_length, both=True)
    return vent.part


def build_qdd_5010_actuator(
    cfg: QDD5010Config | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all 9 printable parts and assembled placements for the QDD-5010 v2 actuator."""
    cfg = cfg or load_qdd_5010_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    r_ring_pitch = 0.5 * cfg.module_mm * cfg.ring_teeth
    r_ring_root = r_ring_pitch + (1.25 + cfg.ring_profile_shift) * cfg.module_mm
    r_ring_base = r_ring_pitch * math.cos(math.radians(cfg.pressure_angle_deg))
    r_ring_tip = max(
        r_ring_base * 1.001,
        r_ring_pitch - (0.90 - cfg.ring_profile_shift - cfg.tip_shortening_coeff) * cfg.module_mm,
    )

    r_barrel = r_ring_root + cfg.housing_wall_mm
    housing_od = 2.0 * r_barrel
    flange_hole_r = 0.5 * (cfg.housing_flange_bolt_diameter_mm + profile.xy_clearance_mm)
    # Place 6 tie bolts outside ring root with >= 2.5 mm inner wall & >= 2.85 mm boss outer wall (zero nut overhang)
    flange_bolt_r = r_ring_root + 2.5 + flange_hole_r
    housing_bolt_circle = 2.0 * flange_bolt_r
    ear_radius = max(4.6, flange_hole_r + 2.88)
    flange_bolts = bolt_circle_positions(housing_bolt_circle, cfg.housing_flange_bolt_count, start_angle_deg=30.0)

    # Coaxial Z-stack layout (all dimensions in world mm):
    # - rear_electronics_cover: [0.0, rear_cover_height_mm] (default 31.0 mm)
    #   * base floor: [0.0, 3.0]
    #   * ESC standoffs: [3.0, 5.5] -> ST B-G431B-ESC1 (41x30x12 mm) occupies [5.5, 17.5]
    #   * encoder_bridge: [20.5, 23.0] (3.0 mm clearance above ESC)
    #   * MT6701 PCB (23x23x2.5 mm): [23.0, 25.5]
    # - magnet_holder_cap: [26.75, 35.75] (1.25 mm magnet-to-IC air gap; 0.25 mm below 5010 body)
    # - motor_stator_mount: [31.0, 36.0]
    # - 5010 motor body: [36.0, 56.0]
    # - sun_gear_hub: [56.0, 71.5] (flange [56.0, 59.5] flush on bell, teeth [59.5, 71.5])
    # - planet_gears: [59.5, 71.5]
    # - output_carrier: disc [72.0, 80.0], journal [80.0, 89.5] (6808ZZ sits at [80.0, 87.0])
    # - ring_gear_housing: [36.0, 80.5] (bolts FLUSH to front_bearing_cap, 0.5 mm above carrier disc)
    # - front_bearing_cap: [80.5, 89.0] (7.05 mm bearing pocket [80.0, 87.05] -> 0.05 mm axial clearance)
    rear_base_t = 3.0
    esc_standoff_h = 2.5
    z_bridge = 20.5
    bridge_t = 2.5
    mt6701_pcb_t = 2.5
    z_mt6701_top = z_bridge + bridge_t + mt6701_pcb_t  # 25.50 mm
    mag_air_gap_mm = 1.25
    z_mag_bottom = z_mt6701_top + mag_air_gap_mm       # 26.75 mm

    z_rear = 0.0
    z_stator = cfg.rear_cover_height_mm
    z_ring = z_stator + cfg.motor_mount_thickness_mm
    sun_flange_t = 3.5
    z_sun = z_ring + cfg.motor_body_height_mm          # Flush on 5010 rotor bell top (0.000 mm float)
    z_gears = z_sun + sun_flange_t
    z_carrier = z_gears + cfg.gear_width_mm + 0.5
    z_front_cap = z_carrier + cfg.carrier_thickness_mm + 0.5
    ring_total_h = z_front_cap - z_ring
    motor_chamber_h = z_gears - z_ring

    # 1. Rear Electronics Cover (coaxial 2-tier Ø78 mm bay + 50-deg diamond vents + scalloped bolt bosses)
    rear_outer = _make_flanged_barrel(r_barrel, cfg.rear_cover_height_mm, flange_bolts, ear_radius)
    rear_cavity_r = min(39.0, r_barrel - 7.5)  # 39.0 mm (Ø78 mm) -> >13.5 mm radial margin around 41x30 ESC
    rear_cavity = bd.Cylinder(
        radius=rear_cavity_r,
        height=cfg.rear_cover_height_mm - rear_base_t + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, rear_base_t)))
    rear_cover = rear_outer - rear_cavity

    # Lower-tier coaxial standoffs for ST B-G431B-ESC1 (41x30x12 mm, Z in [5.5, 17.5])
    for sx in (-16.5, 16.5):
        standoff = bd.Box(
            5.0,
            24.0,
            esc_standoff_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sx, 0.0, rear_base_t)))
        rear_cover = rear_cover + standoff

    # Upper-tier support pilasters at +/-Y (90 deg / 270 deg, solid wall between vents, zero overhang)
    pilaster_h = z_bridge - rear_base_t  # 17.5 mm -> flat top at Z = 20.5 mm
    pilaster_y = rear_cavity_r - 3.75    # 35.25 mm; inner edge at 31.25 mm (>16 mm clear of ESC Y=+-15)
    bridge_bolt_y = rear_cavity_r - 4.0  # 35.0 mm
    for sign_y in (-1.0, 1.0):
        pilaster = bd.Box(
            10.0,
            8.0,
            pilaster_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * pilaster_y, rear_base_t)))
        rear_cover = rear_cover + pilaster

        # Upward-facing M2.5 self-tapping pilot hole for encoder_bridge (zero overhang)
        p_hole = bd.Cylinder(
            radius=1.25,
            height=8.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_bolt_y, z_bridge - 7.0)))
        rear_cover = rear_cover - p_hole

    # 6 self-supporting >50-deg diamond cooling/cable vents at 0, 60, 120, 180, 240, 300 deg
    # (strictly centered halfway between the 6 flange tie bolts at 30, 90, 150, 210, 270, 330 deg!)
    vent_r_mid = 0.5 * (rear_cavity_r + r_barrel)
    vent_radial_len = (r_barrel - rear_cavity_r) + 8.0
    for ang_deg in (0.0, 60.0, 120.0, 180.0, 240.0, 300.0):
        is_cable_exit = ang_deg == 0.0
        w_half = 6.0 if is_cable_exit else 5.0
        h_half = 7.4 if is_cable_exit else 6.2  # atan(6.2/5.0) = 51.1 deg > 45 deg -> 0.00 mm^2 overhang
        vent = (
            _make_diamond_vent_prism(w_half, h_half, z_center=12.5, radial_length=vent_radial_len)
            .move(bd.Location((0.0, vent_r_mid, 0.0)))
            .rotate(bd.Axis.Z, ang_deg - 90.0)
        )
        rear_cover = rear_cover - vent

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.rear_cover_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        rear_cover = rear_cover - h

    # 2. Encoder Bridge (separate flat-printed spider seating MT6701 coaxially at Z in [20.5, 23.0])
    bridge_pad = bd.Box(
        cfg.encoder_pcb_size_mm + 4.0,
        cfg.encoder_pcb_size_mm + 4.0,
        bridge_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    bridge_arm = bd.Box(
        10.0,
        2.0 * rear_cavity_r,
        bridge_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    bridge_clip = bd.Cylinder(
        radius=rear_cavity_r - 0.5,  # 0.5 mm radial clearance inside rear cover cavity
        height=bridge_t + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    encoder_bridge = (bridge_pad + bridge_arm) & bridge_clip

    half_enc = 0.5 * cfg.encoder_mount_spacing_mm
    for ex, ey in [(-half_enc, -half_enc), (half_enc, -half_enc), (half_enc, half_enc), (-half_enc, half_enc)]:
        enc_hole = bd.Cylinder(
            radius=1.25,  # M2.5 self-tapping pilot for MT6701 PCB
            height=bridge_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ex, ey, -1.0)))
        encoder_bridge = encoder_bridge - enc_hole

    for sign_y in (-1.0, 1.0):
        b_hole = bd.Cylinder(
            radius=1.45,  # M2.5 clearance hole to rear_cover pilasters
            height=bridge_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_bolt_y, -1.0)))
        encoder_bridge = encoder_bridge - b_hole

    # 3. Diametric Magnet Holder Cap (printed support-free: shaft bore down w/ 50-deg cone roof, magnet pocket up;
    #    flipped 180 deg in assembly so Ø6x2.5 mm magnet faces -Z toward MT6701 with exact 1.25 mm air gap!)
    mag_cap_od = cfg.magnet_diameter_mm + 3.6  # 9.6 mm OD (clears Ø14 mm stator center bore by 2.2 mm/side)
    shaft_bore_r = 0.5 * (cfg.motor_shaft_diameter_mm + profile.shaft_clearance_mm)
    mag_pocket_r = 0.5 * (cfg.magnet_diameter_mm + profile.bearing_press_clearance_mm)
    shaft_cyl_h = 2.5
    shaft_cone_h = 2.5  # atan(2.5 / 2.09) = 50.1 deg -> 0.00 mm^2 unsupported overhang
    divider_t = 1.5     # 1.5 mm solid internal divider wall separating shaft & magnet
    mag_cap_h = shaft_cyl_h + shaft_cone_h + divider_t + cfg.magnet_thickness_mm  # 9.00 mm

    mag_cap = bd.Cylinder(
        radius=0.5 * mag_cap_od,
        height=mag_cap_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    shaft_cyl = bd.Cylinder(
        radius=shaft_bore_r,
        height=shaft_cyl_h + 0.2,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -0.2)))
    shaft_cone = bd.Cone(
        bottom_radius=shaft_bore_r,
        top_radius=0.05,
        height=shaft_cone_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, shaft_cyl_h)))
    mag_pocket = bd.Cylinder(
        radius=mag_pocket_r,
        height=cfg.magnet_thickness_mm + 0.4,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, mag_cap_h - cfg.magnet_thickness_mm)))
    magnet_holder = mag_cap - shaft_cyl - shaft_cone - mag_pocket
    z_mag_top = z_mag_bottom + mag_cap_h  # 35.75 mm -> 0.25 mm below 5010 motor body (Z = 36.0)

    # 4. Motor Stator Mount Plate (5010 16x19 mm M3 cross + Ø14 mm center bore + phase wire slots)
    stator_mount = _make_flanged_barrel(r_barrel, cfg.motor_mount_thickness_mm, flange_bolts, ear_radius)
    center_clear = bd.Cylinder(
        radius=7.0,  # Ø14 mm bore for magnet holder cap & rear shaft
        height=cfg.motor_mount_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    stator_mount = stator_mount - center_clear

    ha = 0.5 * cfg.motor_stator_mount_spacing_a_mm
    hb = 0.5 * cfg.motor_stator_mount_spacing_b_mm
    for mx, my in [(-ha, 0.0), (ha, 0.0), (0.0, -hb), (0.0, hb)]:
        m_hole = bd.Cylinder(
            radius=0.5 * (3.2 + profile.xy_clearance_mm),
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((mx, my, -1.0)))
        stator_mount = stator_mount - m_hole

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

    # 5. Ring Gear Housing (motor chamber + 66T shifted internal ring gear; extends FLUSH to front_bearing_cap)
    ring_outer = _make_flanged_barrel(r_barrel, ring_total_h, flange_bolts, ear_radius)
    # Slightly smaller lower bore radius eliminates polygon chord overhang slivers at gear transition (0.00 mm^2!)
    motor_bore_r = r_ring_tip * math.cos(math.pi / cfg.ring_teeth) - 0.08
    motor_bore = bd.Cylinder(
        radius=motor_bore_r,
        height=motor_chamber_h + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -0.5)))

    ring_phase = (math.pi / cfg.ring_teeth) if (cfg.planet_teeth % 2 == 0) else 0.0
    ring_gear_cut = make_internal_gear_cutout_solid(
        teeth=cfg.ring_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=(ring_total_h - motor_chamber_h) + 2.0,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        phase_rad=ring_phase,
        flank_samples=6,
        profile_shift=cfg.ring_profile_shift,
        tip_shortening_coeff=cfg.tip_shortening_coeff,
    ).move(bd.Location((0, 0, motor_chamber_h - 0.5)))
    ring_housing = ring_outer - motor_bore - ring_gear_cut

    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=ring_total_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        ring_housing = ring_housing - h

    # 6. Flanged Sun Gear Hub (sits FLUSH on 5010 bell; Ø26 mm x 3.5 mm flange; blind bottom M3 holes stop 0.5 mm below teeth!)
    sun_flange = bd.Cylinder(
        radius=13.0,  # Ø26 mm flange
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
        profile_shift=cfg.sun_profile_shift,
        tip_shortening_coeff=cfg.tip_shortening_coeff,
    ).move(bd.Location((0, 0, sun_flange_t)))
    sun_hub = sun_flange + sun_teeth_solid

    sun_shaft_bore = bd.Cylinder(
        radius=shaft_bore_r,
        height=sun_flange_t + cfg.gear_width_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    sun_hub = sun_hub - sun_shaft_bore

    # 2x M3 blind pilot holes from bottom (Z_local in [-0.2, 3.0]) with 50-deg drill-point roof -> 0.00 mm^2 overhang & zero tooth collision!
    bell_hole_r = 1.5  # Ø3.0 mm M3 threaded/self-tapping pilot from beneath 5010 bell
    bell_cyl_top = 1.2
    bell_cone_h = 1.8  # apex at Z_local = 3.0 mm (0.5 mm below sun teeth at Z_local = 3.5), atan(1.8/1.5) = 50.2 deg
    for bx, by in bolt_circle_positions(cfg.motor_bell_bolt_circle_mm, max(2, cfg.motor_bell_bolt_count), start_angle_deg=0.0):
        b_cyl = bd.Cylinder(
            radius=bell_hole_r,
            height=bell_cyl_top + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -0.2)))
        b_cone = bd.Cone(
            bottom_radius=bell_hole_r,
            top_radius=0.05,
            height=bell_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, bell_cyl_top)))
        sun_hub = sun_hub - b_cyl - b_cone

    # 7. Planet Gear (27T shifted involute spur gear, print 3x)
    planet_raw = make_external_gear_solid(
        teeth=cfg.planet_teeth,
        module_mm=cfg.module_mm,
        thickness_mm=cfg.gear_width_mm,
        pressure_angle_deg=cfg.pressure_angle_deg,
        backlash_mm=profile.gear_backlash_mm,
        flank_samples=6,
        profile_shift=cfg.planet_profile_shift,
        tip_shortening_coeff=cfg.tip_shortening_coeff,
    )
    planet_bore = bd.Cylinder(
        radius=0.5 * (cfg.planet_pin_diameter_mm + profile.xy_clearance_mm),
        height=cfg.gear_width_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    planet_gear = planet_raw - planet_bore

    # 8. Output Carrier (8.0 mm thick disc + 6808ZZ 40 mm bearing journal + proud output flange)
    carrier_od = 2.0 * (cfg.carrier_radius_mm + 0.5 * cfg.planet_pin_diameter_mm + 4.0)
    carrier_disc = bd.Cylinder(
        radius=0.5 * carrier_od,
        height=cfg.carrier_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # Journal rises through 6808ZZ (7 mm wide) + 2.5 mm so output face sits 0.5 mm proud of front cap
    journal_h = cfg.output_bearing_width_mm + 2.5
    bearing_journal = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_id_mm - profile.bearing_press_clearance_mm),
        height=journal_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.carrier_thickness_mm)))
    output_carrier = carrier_disc + bearing_journal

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

    # 9. Front Bearing Cap — PRINTED FLIPPED (retaining lip flat on Z=0 -> 0.00 mm^2 overhang!),
    #    assembled with 180-deg X rotation so cap bolts FLUSH onto ring_gear_housing at z_front_cap
    #    and provides an exact 7.05 mm axial bearing pocket between carrier shoulder and retaining lip!
    front_cap_bolts = [(bx, -by) for bx, by in flange_bolts]  # pre-mirror Y for 180-deg X assembly flip
    front_cap = _make_flanged_barrel(r_barrel, cfg.front_cap_thickness_mm, front_cap_bolts, ear_radius)

    bearing_axial_pocket = cfg.output_bearing_width_mm + 0.05  # 7.05 mm total axial pocket (0.05 mm clearance)
    carrier_to_cap_gap = z_front_cap - (z_carrier + cfg.carrier_thickness_mm)  # 0.50 mm
    bearing_seat_depth = bearing_axial_pocket - carrier_to_cap_gap             # 6.55 mm inside cap
    lip_thickness = cfg.front_cap_thickness_mm - bearing_seat_depth            # 1.95 mm retaining lip on Z=0

    # Clear bore through retaining lip (smaller than 52 mm OD, larger than 40 mm journal OD)
    lip_clear = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_od_mm - 5.0),
        height=cfg.front_cap_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    # Bearing outer-race pocket opens UPWARD in print orientation (Z_local in [lip_thickness, top]) -> 0.00 mm^2 overhang!
    bearing_seat_r = 0.5 * (cfg.output_bearing_od_mm + profile.bearing_press_clearance_mm)
    bearing_seat = bd.Cylinder(
        radius=bearing_seat_r,
        height=bearing_seat_depth + 0.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, lip_thickness)))
    front_cap = front_cap - lip_clear - bearing_seat

    for hx, hy in front_cap_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.front_cap_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        front_cap = front_cap - h

    # Exact planet phasing: ang * (1 + Z_s/Z_p) + pi + pi/Z_p guarantees 0.000 mm^3 mesh interference!
    planet_locations: list[bd.Location] = []
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        spin_rad = ang * (1.0 + cfg.sun_teeth / cfg.planet_teeth) + math.pi + math.pi / cfg.planet_teeth
        planet_locations.append(bd.Location((px, py, z_gears), (0, 0, math.degrees(spin_rad))))

    total_stack_h = z_front_cap + cfg.front_cap_thickness_mm
    total_assembled_h = max(total_stack_h, z_carrier + cfg.carrier_thickness_mm + journal_h)
    tie_bolt_len_mm = int(math.ceil((total_stack_h + 6.0) / 5.0) * 5)

    parts = [
        PrintablePart(
            name="rear_electronics_cover",
            solid=rear_cover,
            quantity=1,
            recommended_material=profile.material,
            color="#334155",
            notes="Print flat base-down (support-free >50-deg diamond vents); lower tier holds B-G431B-ESC1 coaxially.",
            assembled_locations=[bd.Location((0, 0, z_rear))],
        ),
        PrintablePart(
            name="encoder_bridge",
            solid=encoder_bridge,
            quantity=1,
            recommended_material=profile.material,
            color="#0EA5E9",
            notes="Print flat; bolts onto rear cover pilasters to hold MT6701 PCB 3 mm above ESC.",
            assembled_locations=[bd.Location((0, 0, z_bridge))],
        ),
        PrintablePart(
            name="magnet_holder_cap",
            solid=magnet_holder,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#A855F7",
            notes="Print shaft-bore down (50-deg cone roof, support-free); flips in assembly for 1.25 mm MT6701 air gap.",
            assembled_locations=[bd.Location((0, 0, z_mag_top), (180, 0, 0))],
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
            notes=f"Print flat base-down, 5 walls, outer wall first for {cfg.ring_teeth}T internal gear; bolts flush to front cap.",
            assembled_locations=[bd.Location((0, 0, z_ring))],
        ),
        PrintablePart(
            name="sun_gear_hub",
            solid=sun_hub,
            quantity=1,
            recommended_material="PA-CF / PETG (100% infill)",
            color="#E15759",
            notes="Print flange-down; sits flush on 5010 bell with 2x blind M3 holes from beneath bell.",
            assembled_locations=[bd.Location((0, 0, z_sun))],
        ),
        PrintablePart(
            name="planet_gear",
            solid=planet_gear,
            quantity=cfg.num_planets,
            recommended_material="PA-CF / PETG",
            color="#F28E2B",
            notes=f"Print {cfg.num_planets}x identical {cfg.planet_teeth}T profile-shifted gears; light PTFE grease.",
            assembled_locations=planet_locations,
        ),
        PrintablePart(
            name="output_carrier",
            solid=output_carrier,
            quantity=1,
            recommended_material="PA-CF / PETG (5 walls)",
            color="#76B7B2",
            notes="8 mm thick carrier disc; press 6808ZZ (40 mm ID) onto raised journal & install 3x M5 pins.",
            assembled_locations=[bd.Location((0, 0, z_carrier))],
        ),
        PrintablePart(
            name="front_bearing_cap",
            solid=front_cap,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#64748B",
            notes="Print lip-down on Z=0 (support-free); flips in assembly for 7.05 mm 6808ZZ axial pocket.",
            assembled_locations=[bd.Location((0, 0, z_front_cap + cfg.front_cap_thickness_mm), (180, 0, 0))],
        ),
    ]

    hardware_bom = [
        BOMItem("5010 360KV Pancake BLDC Motor", 1, "12N14P (7 pole pairs), Ø50 mm, 4 mm shaft, 16x19 mm M3 mount", "Robu.in / FlyRobo (~₹1,066–₹1,499)"),
        BOMItem("ST B-G431B-ESC1 Discovery", 1, "STM32G431CB, 40A FOC, 3-shunt current sense, onboard CAN", "Evelta Mumbai (~₹2,791–₹3,802)"),
        BOMItem("MT6701 Magnetic Encoder Module", 1, "14-bit ABZ/I2C/SSI + Ø6x2.5 mm N35 diametric magnet", "Robu.in XJX-134 (₹269)"),
        BOMItem("6808-2RS / 6808ZZ Ball Bearing", 1, "40 mm ID × 52 mm OD × 7 mm W thin-section bearing", "Local bearing shop / Robu (~₹120–₹350)"),
        BOMItem("M5 x 20 mm Dowel Pin or Shoulder Bolt", cfg.num_planets, "5 mm OD steel pins", "Planet gear axles"),
        BOMItem(
            f"M3 x {tie_bolt_len_mm} mm SHCS (or M3 Threaded Rod) + M3 Nyloc Nuts",
            cfg.housing_flange_bolt_count,
            f"ISO 4762 full-stack tie bolts (stack {total_stack_h:.1f} mm + 6 mm nut engagement)",
            "Clamps rear cover through front bearing cap via 6 scalloped bosses",
        ),
        BOMItem("M3 x 6 mm SHCS", 6, "ISO 4762", "4x stator mount + 2x sun hub from beneath 5010 bell"),
        BOMItem("M2.5 x 6 mm Screws", 6, "ISO 7045", "4x MT6701 PCB to encoder_bridge + 2x bridge to rear cover"),
    ]

    specs = {
        "gear_ratio": round(cfg.gear_ratio, 3),
        "module_mm": cfg.module_mm,
        "teeth_sun_planet_ring": [cfg.sun_teeth, cfg.planet_teeth, cfg.ring_teeth],
        "profile_shifts_sun_planet_ring": [cfg.sun_profile_shift, cfg.planet_profile_shift, cfg.ring_profile_shift],
        "tip_shortening_coeff": cfg.tip_shortening_coeff,
        "num_planets": cfg.num_planets,
        "motor": "5010 360KV (12N14P, 7 pole pairs)",
        "driver": "ST B-G431B-ESC1 (STM32G431CB, 40A FOC, CAN)",
        "encoder": "MT6701 (14-bit ABZ -> TIM4 PB6/PB7/PB8, 1.25 mm air gap)",
        "output_bearing": "6808ZZ (40x52x7 mm, 7.05 mm axial pocket)",
        "housing_od_mm": round(housing_od, 2),
        "flange_bolt_circle_mm": round(housing_bolt_circle, 2),
        "flange_bolt_edge_wall_mm": round(ear_radius - flange_hole_r, 2),
        "tie_bolt_length_mm": tie_bolt_len_mm,
        "total_stack_height_mm": round(total_stack_h, 2),
        "total_assembled_height_mm": round(total_assembled_h, 2),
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
