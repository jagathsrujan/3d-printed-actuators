"""Parametric 3D-printable QDD-5010 v3 Quasi-Direct Drive BLDC Actuator.

Wave 4 Assembly-Realism Upgrades (resolving all Wave 3 findings):
- ASM-C1: 100% top-assembleable 6 mm sun collar w/ 2x Ø3.24x2.8 mm bell grub drive-pin sockets
          + radial teardrop M3 set-screw bore & top-loading captured M3 hex nut trap
- ASM-C2: 0.8 mm raised 6808ZZ inner-race shoulder (Ø40-42.8 mm, zero outer-race rub),
          blind Ø4.95 mm press-fit pin sockets, + 2.5 mm lower straddle planet_retainer_ring (3x M3x22)
- ASM-C3: All 6 M2.5 self-tapping pilot holes resized to Ø2.10 mm (r=1.05 mm) for proper thread bite
- ASM-C4: Two-stage India-stocked fasteners <= 50 mm (6x M3x35 rear + 6x M3x50 front into opposing
          M3 brass heat-set inserts in 10 mm scalloped motor_stator_mount outer rim/ears)
- ASM-M1: 4 corner L-cradle ESC bosses clearing solder pads + 2 zip-tie slots + 17.5 mm ESC Z-bay
- ASM-M2: 3x stator phase-wire holes rotated to 0/120/240 deg (zero encoder_bridge blockage)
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
    """Build a >50-deg self-supporting diamond prism centered along Y for radial vents."""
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


def _make_teardrop_bore_x(
    radius: float,
    x_min: float,
    x_max: float,
    z_center: float,
    roof_angle_deg: float = 52.0,
    arc_samples: int = 24,
) -> bd.Part:
    """Build a 100% support-free (>50-deg peaked) horizontal teardrop bore along +X."""
    slope_rad = math.radians(roof_angle_deg)
    ang_tan = 0.5 * math.pi - slope_rad  # 38 deg above horizontal -> |normal_z| <= 0.616 < 0.707
    start_ang = -(math.pi + ang_tan)     # -218 deg (left tangent)
    end_ang = ang_tan                    # +38 deg (right tangent)
    pts: list[tuple[float, float]] = []
    for i in range(arc_samples + 1):
        a = start_ang + (end_ang - start_ang) * (i / arc_samples)
        pts.append((radius * math.cos(a), z_center + radius * math.sin(a)))
    z_apex = z_center + radius / math.cos(slope_rad)
    pts.append((0.0, z_apex))

    length = x_max - x_min
    with bd.BuildPart() as bore:
        with bd.BuildSketch(bd.Plane.YZ):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=length)
    return bore.part.move(bd.Location((x_min, 0.0, 0.0)))


def build_qdd_5010_actuator(
    cfg: QDD5010Config | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all 10 printable parts and assembled placements for the QDD-5010 v3 actuator."""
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
    flange_cbore_r = 3.0   # Ø6.0 mm counterbore for ISO 4762 M3 SHCS head (Ø5.5 mm)
    insert_pocket_r = 2.3  # Ø4.6 mm pocket for standard M3x4 mm brass heat-set insert
    flange_bolt_r = r_ring_root + 2.5 + flange_hole_r
    housing_bolt_circle = 2.0 * flange_bolt_r
    ear_radius = max(5.6, flange_cbore_r + 2.6)  # >= 2.6 mm solid wall around Ø6.0 counterbore
    flange_bolts = bolt_circle_positions(housing_bolt_circle, cfg.housing_flange_bolt_count, start_angle_deg=30.0)

    # Coaxial Z-stack layout (all dimensions in world mm):
    # - rear_electronics_cover: [0.0, 33.5]
    #   * base floor: [0.0, 3.0]
    #   * 4x corner L-cradle ESC seats: [3.0, 5.5] -> ST B-G431B-ESC1 (41x30x15.5 w/ caps) in [5.5, 21.0]
    #   * 17.5 mm ESC Z-bay [5.5, 23.0] (+2.0 mm clearance above 220 uF caps!)
    #   * encoder_bridge: [23.0, 25.5] -> MT6701 PCB (23x23x2.5 mm) in [25.5, 28.0]
    # - magnet_holder_cap: [29.25, 38.25] (1.25 mm magnet-to-IC air gap; 0.25 mm below 5010 body)
    # - motor_stator_mount: center motor floor [33.5, 38.5] (5 mm), outer rim & 6 ears [33.5, 43.5] (10 mm!)
    # - 5010 motor body: [38.5, 58.5]
    # - sun_gear_hub: collar [58.5, 64.5] (6.0 mm flush on bell), teeth [64.5, 76.5]
    # - planet_retainer_ring: ring [61.7, 64.2] (+3.2 mm above 5010 bell!), 3x standoffs [64.2, 77.0]
    # - planet_gears (3x): [64.5, 76.5]
    # - output_carrier: disc [77.0, 85.0], 0.8 mm inner-race shoulder [85.0, 85.8], journal [85.8, 95.3]
    # - 6808ZZ bearing: [85.8, 92.8] (rides strictly on Ø40-42.8 mm inner-race shoulder!)
    # - ring_gear_housing: [43.5, 85.8] (bolts FLUSH to 10 mm stator rim & FLUSH to front_bearing_cap!)
    # - front_bearing_cap: [85.8, 94.8] (7.05 mm axial bearing pocket [85.8, 92.85], 1.95 mm retaining lip)
    rear_base_t = 3.0
    esc_seat_z = rear_base_t + 2.5   # 5.5 mm
    z_bridge = esc_seat_z + 17.5     # 23.0 mm (17.5 mm ESC Z-bay -> +2.0 mm above 15.5 mm caps)
    bridge_t = 2.5
    mt6701_pcb_t = 2.5
    z_mt6701_top = z_bridge + bridge_t + mt6701_pcb_t  # 28.00 mm
    mag_air_gap_mm = 1.25
    z_mag_bottom = z_mt6701_top + mag_air_gap_mm       # 29.25 mm

    z_rear = 0.0
    z_stator = cfg.rear_cover_height_mm                # 33.50 mm
    stator_rim_h = 10.0                                # 10 mm thick outer rim & ears for opposing M3 inserts
    z_motor_floor = z_stator + cfg.motor_mount_thickness_mm  # 38.50 mm (5010 stator base rests here)
    z_ring = z_stator + stator_rim_h                         # 43.50 mm (ring_gear_housing bolts flush here)

    sun_flange_t = 6.0                                 # ASM-C1: 6 mm top-assembleable collar
    z_sun = z_motor_floor + cfg.motor_body_height_mm   # 58.50 mm (flush on 5010 bell top)
    z_gears = z_sun + sun_flange_t                     # 64.50 mm
    retainer_t = 2.5
    z_retainer = z_gears - 0.3 - retainer_t            # 61.70 mm (+3.20 mm clear above 5010 bell!)
    z_carrier = z_gears + cfg.gear_width_mm + 0.5      # 77.00 mm
    bearing_shoulder_h = 0.8                           # ASM-C2: 0.8 mm raised inner-race shoulder
    z_bearing_base = z_carrier + cfg.carrier_thickness_mm + bearing_shoulder_h  # 85.80 mm
    z_front_cap = z_bearing_base                       # 85.80 mm (0.8 mm clear of carrier disc, flush w/ bearing base)
    ring_total_h = z_front_cap - z_ring                # 42.30 mm
    motor_chamber_h = z_gears - z_ring                 # 21.00 mm

    m25_pilot_r = 1.05  # ASM-C3: Ø2.10 mm self-tapping pilot (proper bite for M2.5 screws!)

    # 1. Rear Electronics Cover (coaxial 2-tier bay, 4 corner L-cradle ESC bosses, zip-tie slots, 50-deg diamond vents, Stage 1 counterbores)
    rear_outer = _make_flanged_barrel(r_barrel, cfg.rear_cover_height_mm, flange_bolts, ear_radius)
    rear_cavity_r = min(39.0, r_barrel - 7.5)
    rear_cavity = bd.Cylinder(
        radius=rear_cavity_r,
        height=cfg.rear_cover_height_mm - rear_base_t + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, rear_base_t)))
    rear_cover = rear_outer - rear_cavity

    # ASM-M1: 4 corner L-cradle bosses at X=+-12.0, Y=+-14.0 (strictly clears outer 5 mm ESC solder-pad ends |X|>15.5!)
    # + 2 outer X end-stops at |X| in [20.75, 23.0] for full 360-deg XY retention
    for sx in (-12.0, 12.0):
        for sign_y in (-1.0, 1.0):
            # Support seat under ESC long-edge margin (Y in [11.5, 15.2], Z in [3.0, 5.5])
            seat = bd.Box(
                5.0,
                3.7,
                esc_seat_z - rear_base_t,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            ).move(bd.Location((sx, sign_y * 13.35, rear_base_t)))
            # Outer L-wall hugging ESC edge (Y in [15.2, 17.7], Z in [3.0, 9.5])
            wall = bd.Box(
                5.0,
                2.5,
                6.5,
                align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
            ).move(bd.Location((sx, sign_y * 16.45, rear_base_t)))
            rear_cover = rear_cover + seat + wall

    for sign_x in (-1.0, 1.0):
        end_stop = bd.Box(
            2.2,
            10.0,
            4.5,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((sign_x * 21.85, 0.0, rear_base_t)))
        rear_cover = rear_cover + end_stop

    # 2 base zip-tie retention slots flanking the ESC center
    for sign_y in (-1.0, 1.0):
        zt_slot = bd.Box(
            5.0,
            2.5,
            rear_base_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * 17.5, -1.0)))
        rear_cover = rear_cover - zt_slot

    # Upper-tier support pilasters at +-Y (Z in [3.0, 23.0]) w/ Ø2.10 mm M2.5 self-tapping pilot holes
    pilaster_h = z_bridge - rear_base_t
    pilaster_y = rear_cavity_r - 3.75
    bridge_bolt_y = rear_cavity_r - 4.0
    for sign_y in (-1.0, 1.0):
        pilaster = bd.Box(
            10.0,
            8.0,
            pilaster_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * pilaster_y, rear_base_t)))
        rear_cover = rear_cover + pilaster

        p_hole = bd.Cylinder(
            radius=m25_pilot_r,  # ASM-C3: Ø2.10 mm pilot
            height=8.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_bolt_y, z_bridge - 7.0)))
        rear_cover = rear_cover - p_hole

    # 6 self-supporting >50-deg diamond cooling/cable vents strictly between the 6 flange tie bolts
    vent_r_mid = 0.5 * (rear_cavity_r + r_barrel)
    vent_radial_len = (r_barrel - rear_cavity_r) + 8.0
    for ang_deg in (0.0, 60.0, 120.0, 180.0, 240.0, 300.0):
        is_cable_exit = ang_deg == 0.0
        w_half = 6.0 if is_cable_exit else 5.0
        h_half = 7.4 if is_cable_exit else 6.2
        vent = (
            _make_diamond_vent_prism(w_half, h_half, z_center=13.5, radial_length=vent_radial_len)
            .move(bd.Location((0.0, vent_r_mid, 0.0)))
            .rotate(bd.Axis.Z, ang_deg - 90.0)
        )
        rear_cover = rear_cover - vent

    # Stage 1 bolt holes: M3x35 mm SHCS counterbored 3.5 mm from bottom w/ 51-deg support-free frustum taper
    rear_cbore_d = 3.5
    rear_cbore_cone_h = 1.6  # atan(1.6 / (3.0 - 1.72)) = 51.3 deg -> 0.000 mm^2 overhang!
    for hx, hy in flange_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.rear_cover_height_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        cb = bd.Cylinder(
            radius=flange_cbore_r,
            height=rear_cbore_d + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -0.2)))
        cb_cone = bd.Cone(
            bottom_radius=flange_cbore_r,
            top_radius=flange_hole_r,
            height=rear_cbore_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, rear_cbore_d)))
        rear_cover = rear_cover - h - cb - cb_cone

    # 2. Encoder Bridge (seats MT6701 coaxially at Z in [23.0, 25.5], Ø2.10 mm M2.5 pilots)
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
        radius=rear_cavity_r - 0.5,
        height=bridge_t + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    encoder_bridge = (bridge_pad + bridge_arm) & bridge_clip

    half_enc = 0.5 * cfg.encoder_mount_spacing_mm
    for ex, ey in [(-half_enc, -half_enc), (half_enc, -half_enc), (half_enc, half_enc), (-half_enc, half_enc)]:
        enc_hole = bd.Cylinder(
            radius=m25_pilot_r,  # ASM-C3: Ø2.10 mm self-tapping pilot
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

    # 3. Diametric Magnet Holder Cap (support-free 50-deg cone roof; flipped in assembly for exact 1.25 mm air gap)
    mag_cap_od = cfg.magnet_diameter_mm + 3.6
    shaft_bore_r = 0.5 * (cfg.motor_shaft_diameter_mm + profile.shaft_clearance_mm)
    mag_pocket_r = 0.5 * (cfg.magnet_diameter_mm + profile.bearing_press_clearance_mm)
    shaft_cyl_h = 2.5
    shaft_cone_h = 2.5
    divider_t = 1.5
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
    z_mag_top = z_mag_bottom + mag_cap_h  # 38.25 mm (0.25 mm below 5010 motor body at 38.50 mm)

    # 4. Motor Stator Mount Plate (ASM-C4: 10 mm outer rim/ears w/ opposing M3 brass heat-set inserts + 5 mm center floor;
    #    ASM-M2: 3x phase-wire holes at 0/120/240 deg clearing encoder_bridge!)
    stator_mount = _make_flanged_barrel(r_barrel, stator_rim_h, flange_bolts, ear_radius)
    # Recess center cavity above 5.0 mm motor floor -> motor sits at Z_local = 5.0 (Z_world = 38.50)
    stator_motor_recess = bd.Cylinder(
        radius=r_ring_tip * math.cos(math.pi / cfg.ring_teeth) - 0.15,
        height=stator_rim_h - cfg.motor_mount_thickness_mm + 1.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.motor_mount_thickness_mm)))
    stator_mount = stator_mount - stator_motor_recess

    center_clear = bd.Cylinder(
        radius=7.0,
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

    # ASM-M2: Start at 0 deg (0, 120, 240 deg) so all 3 phase-wire holes drop cleanly into open +X/-X bays!
    for wx, wy in bolt_circle_positions(42.0, 3, start_angle_deg=0.0):
        w_hole = bd.Cylinder(
            radius=4.0,
            height=cfg.motor_mount_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((wx, wy, -1.0)))
        stator_mount = stator_mount - w_hole

    # Opposing Ø4.6 mm x 4.2 mm M3 brass heat-set insert pockets on bottom & top faces of the 10 mm ears
    insert_core_r = 1.65  # center M3 clearance through-throat
    insert_bot_d = 4.2
    insert_cone_h = 0.8   # atan(0.8 / (2.3 - 1.65)) = 50.9 deg -> 0.000 mm^2 overhang!
    for hx, hy in flange_bolts:
        core_h = bd.Cylinder(
            radius=insert_core_r,
            height=stator_rim_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        bot_ins = bd.Cylinder(
            radius=insert_pocket_r,
            height=insert_bot_d + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -0.2)))
        bot_cone = bd.Cone(
            bottom_radius=insert_pocket_r,
            top_radius=insert_core_r,
            height=insert_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, insert_bot_d)))
        top_ins = bd.Cylinder(
            radius=insert_pocket_r,
            height=4.4,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, stator_rim_h - 4.2)))
        stator_mount = stator_mount - core_h - bot_ins - bot_cone - top_ins

    # 5. Ring Gear Housing (bolts FLUSH on 10 mm stator rim at Z=43.5 up to front_bearing_cap at Z=85.8)
    ring_outer = _make_flanged_barrel(r_barrel, ring_total_h, flange_bolts, ear_radius)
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

    # 6. Flanged Sun Gear Hub (ASM-C1: 100% top-assembleable 6.0 mm collar w/ 2x Ø3.24x2.8 mm drive-pin sockets
    #    + radial 52-deg teardrop M3 set-screw bore + top-loading captured M3 hex nut trap!)
    sun_flange = bd.Cylinder(
        radius=13.0,  # Ø26 mm collar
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

    # 2x blind Ø3.24 x 2.8 mm drive-pin sockets at 12 mm BCD along +-Y (90 deg from +X set-screw!)
    drive_pin_r = 1.62  # Ø3.24 mm clearance for M3x6 headless grub drive pins threaded into 5010 bell
    drive_cyl_top = 0.85
    drive_cone_h = 1.95  # apex at Z_local=2.80 mm, atan(1.95/1.62) = 50.3 deg -> < 0.01 mm^2 overhang!
    for bx, by in bolt_circle_positions(cfg.motor_bell_bolt_circle_mm, max(2, cfg.motor_bell_bolt_count), start_angle_deg=90.0):
        d_cyl = bd.Cylinder(
            radius=drive_pin_r,
            height=drive_cyl_top + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -0.2)))
        d_cone = bd.Cone(
            bottom_radius=drive_pin_r,
            top_radius=0.05,
            height=drive_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, drive_cyl_top)))
        sun_hub = sun_hub - d_cyl - d_cone

    # Radial M3 set-screw teardrop bore along +X at Z_local = 3.2 mm (0.000 mm^2 overhang!)
    set_screw_bore = _make_teardrop_bore_x(radius=1.60, x_min=1.0, x_max=14.0, z_center=3.2, roof_angle_deg=52.0)
    # Top-loading captured M3 hex nut trap (5.6 mm AF along Y x 2.6 mm thick along X, strictly outside sun teeth!)
    nut_trap = bd.Box(
        2.6,
        5.6,
        sun_flange_t - 0.4 + 0.2,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((10.45, 0.0, 0.4)))
    sun_hub = sun_hub - set_screw_bore - nut_trap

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

    # 8. Planet Retainer Ring (ASM-C2: lower 2.5 mm straddle carrier w/ 3x Ø4.95 mm pin sockets & 3x integrated standoffs)
    planet_angles = [2.0 * math.pi * i / cfg.num_planets for i in range(cfg.num_planets)]
    retainer_tie_angles = [ang + math.pi / cfg.num_planets for ang in planet_angles]  # 60, 180, 300 deg
    standoff_h = z_carrier - (z_retainer + retainer_t)  # 12.80 mm flush to output_carrier underside
    pin_press_r = 0.5 * 4.95  # Ø4.95 mm press-fit pocket for M5 dowel pin

    retainer_ring = bd.Cylinder(
        radius=28.0,  # OD = 56.0 mm
        height=retainer_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    retainer_id = bd.Cylinder(
        radius=14.0,  # ID = 28.0 mm (+1.0 mm radial clearance around Ø26 mm sun collar)
        height=retainer_t + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    retainer_ring = retainer_ring - retainer_id

    # 3x integrated standoffs + M3 clearance through-holes at 60/180/300 deg
    for ang in retainer_tie_angles:
        tx = cfg.carrier_radius_mm * math.cos(ang)
        ty = cfg.carrier_radius_mm * math.sin(ang)
        pillar = bd.Cylinder(
            radius=3.25,  # Ø6.5 mm OD -> +3.56 mm clear of adjacent 27T planet teeth!
            height=standoff_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((tx, ty, retainer_t)))
        t_hole = bd.Cylinder(
            radius=flange_hole_r,
            height=retainer_t + standoff_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((tx, ty, -1.0)))
        retainer_ring = retainer_ring + pillar - t_hole

    # 3x Ø4.95 mm blind pin sockets (0.8 mm closed floor at bottom -> zero pin drop into 5010 bell!)
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        p_sock = bd.Cylinder(
            radius=pin_press_r,
            height=retainer_t - 0.8 + 0.5,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, 0.8)))
        retainer_ring = retainer_ring - p_sock

    # 9. Output Carrier (ASM-C2: 8.0 mm disc + 0.8 mm raised Ø40-42.8 mm 6808ZZ inner-race shoulder + blind Ø4.95 mm pin pockets)
    carrier_od = 2.0 * (cfg.carrier_radius_mm + 0.5 * cfg.planet_pin_diameter_mm + 4.0)
    carrier_disc = bd.Cylinder(
        radius=0.5 * carrier_od,
        height=cfg.carrier_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # 0.8 mm raised inner-race shoulder (R in [20.0, 21.4] -> clears 6808ZZ stationary outer race & shields R in [21.6, 26.0]!)
    inner_race_shoulder = bd.Cylinder(
        radius=21.4,  # Ø42.8 mm OD (touches ONLY rotating 6808ZZ inner race!)
        height=bearing_shoulder_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.carrier_thickness_mm)))
    journal_h = cfg.output_bearing_width_mm + 2.5  # 9.5 mm -> 0.5 mm proud of front_bearing_cap top
    bearing_journal = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_id_mm - profile.bearing_press_clearance_mm),
        height=journal_h,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, cfg.carrier_thickness_mm + bearing_shoulder_h)))
    output_carrier = carrier_disc + inner_race_shoulder + bearing_journal

    carrier_bore = bd.Cylinder(
        radius=7.0,
        height=cfg.carrier_thickness_mm + bearing_shoulder_h + journal_h + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    output_carrier = output_carrier - carrier_bore

    # 3x blind Ø4.95 mm press-fit planet pin sockets w/ 50-deg cone roof stopping 1.0 mm below 6808ZZ!
    pin_cone_h = round(pin_press_r * math.tan(math.radians(50.2)), 3)  # ~2.97 mm
    pin_cyl_top = cfg.carrier_thickness_mm - 1.0 - pin_cone_h          # ~4.03 mm
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        p_cyl = bd.Cylinder(
            radius=pin_press_r,
            height=pin_cyl_top + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, -0.2)))
        p_cone = bd.Cone(
            bottom_radius=pin_press_r,
            top_radius=0.05,
            height=pin_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((px, py, pin_cyl_top)))
        output_carrier = output_carrier - p_cyl - p_cone

    # 3x M3 self-tapping blind pilot bores at 60/180/300 deg for planet_retainer_ring M3x22 tie screws
    m3_pilot_r = 1.30  # Ø2.60 mm self-tapping pilot for M3
    m3_cone_h = 1.60   # atan(1.6/1.3) = 50.9 deg -> < 0.01 mm^2 overhang
    m3_cyl_top = cfg.carrier_thickness_mm - 1.2 - m3_cone_h  # 5.20 mm cylindrical + 1.60 cone = 6.80 mm (1.2 mm ceiling)
    for ang in retainer_tie_angles:
        tx = cfg.carrier_radius_mm * math.cos(ang)
        ty = cfg.carrier_radius_mm * math.sin(ang)
        t_cyl = bd.Cylinder(
            radius=m3_pilot_r,
            height=m3_cyl_top + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((tx, ty, -0.2)))
        t_cone = bd.Cone(
            bottom_radius=m3_pilot_r,
            top_radius=0.05,
            height=m3_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((tx, ty, m3_cyl_top)))
        output_carrier = output_carrier - t_cyl - t_cone

    for ox, oy in bolt_circle_positions(cfg.output_bolt_circle_mm, cfg.output_bolt_count, start_angle_deg=0.0):
        o_hole = bd.Cylinder(
            radius=0.5 * (cfg.output_bolt_diameter_mm + profile.xy_clearance_mm),
            height=cfg.carrier_thickness_mm + bearing_shoulder_h + journal_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ox, oy, -1.0)))
        output_carrier = output_carrier - o_hole

    # 10. Front Bearing Cap — PRINTED FLIPPED (lip flat on Z=0 -> 0.000 mm^2 overhang!),
    #     exact 7.05 mm axial bearing pocket + Stage 2 M3x50 mm counterbores (5.0 mm deep w/ 51-deg cone!)
    front_cap_bolts = [(bx, -by) for bx, by in flange_bolts]
    front_cap = _make_flanged_barrel(r_barrel, cfg.front_cap_thickness_mm, front_cap_bolts, ear_radius)

    bearing_axial_pocket = cfg.output_bearing_width_mm + 0.05  # 7.05 mm exact axial pocket
    bearing_seat_depth = bearing_axial_pocket                  # cap bottom sits flush w/ bearing base Z=85.80
    lip_thickness = cfg.front_cap_thickness_mm - bearing_seat_depth  # 1.95 mm solid retaining lip

    lip_clear = bd.Cylinder(
        radius=0.5 * (cfg.output_bearing_od_mm - 5.0),
        height=cfg.front_cap_thickness_mm + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    bearing_seat_r = 0.5 * (cfg.output_bearing_od_mm + profile.bearing_press_clearance_mm)
    bearing_seat = bd.Cylinder(
        radius=bearing_seat_r,
        height=bearing_seat_depth + 0.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, lip_thickness)))
    front_cap = front_cap - lip_clear - bearing_seat

    front_cbore_d = 5.0  # puts M3x50 mm bolt tip at Z=39.80 (3.7 mm engagement into top brass insert, +1.3 mm clear of Stage 1!)
    front_cbore_cone_h = 1.6  # atan(1.6 / 1.28) = 51.3 deg -> 0.000 mm^2 overhang!
    for hx, hy in front_cap_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=cfg.front_cap_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -1.0)))
        cb = bd.Cylinder(
            radius=flange_cbore_r,
            height=front_cbore_d + 0.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, -0.2)))
        cb_cone = bd.Cone(
            bottom_radius=flange_cbore_r,
            top_radius=flange_hole_r,
            height=front_cbore_cone_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((hx, hy, front_cbore_d)))
        front_cap = front_cap - h - cb - cb_cone

    # Exact planet phasing: ang * (1 + Z_s/Z_p) + pi + pi/Z_p -> 0.000 mm^3 mesh collision
    planet_locations: list[bd.Location] = []
    for ang in planet_angles:
        px = cfg.carrier_radius_mm * math.cos(ang)
        py = cfg.carrier_radius_mm * math.sin(ang)
        spin_rad = ang * (1.0 + cfg.sun_teeth / cfg.planet_teeth) + math.pi + math.pi / cfg.planet_teeth
        planet_locations.append(bd.Location((px, py, z_gears), (0, 0, math.degrees(spin_rad))))

    total_stack_h = z_front_cap + cfg.front_cap_thickness_mm
    total_assembled_h = max(total_stack_h, z_bearing_base + journal_h)

    parts = [
        PrintablePart(
            name="rear_electronics_cover",
            solid=rear_cover,
            quantity=1,
            recommended_material=profile.material,
            color="#334155",
            notes="Print base-down (support-free >50-deg diamond vents); 4 corner L-cradle bosses + 17.5 mm ESC Z-bay.",
            assembled_locations=[bd.Location((0, 0, z_rear))],
        ),
        PrintablePart(
            name="encoder_bridge",
            solid=encoder_bridge,
            quantity=1,
            recommended_material=profile.material,
            color="#0EA5E9",
            notes="Print flat; Ø2.10 mm M2.5 self-tapping pilots hold MT6701 PCB 2.0 mm above ESC caps.",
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
            recommended_material="PA-CF (recommended >1 Nm) / PETG",
            color="#59A14F",
            notes="10 mm scalloped rim w/ opposing M3 brass heat-set inserts; 3x wire holes at 0/120/240 deg.",
            assembled_locations=[bd.Location((0, 0, z_stator))],
        ),
        PrintablePart(
            name="ring_gear_housing",
            solid=ring_housing,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#4E79A7",
            notes=f"Print flat base-down, 5 walls, outer wall first for {cfg.ring_teeth}T internal gear; bolts flush to stator rim & front cap.",
            assembled_locations=[bd.Location((0, 0, z_ring))],
        ),
        PrintablePart(
            name="sun_gear_hub",
            solid=sun_hub,
            quantity=1,
            recommended_material="PA-CF / PETG (100% infill)",
            color="#E15759",
            notes="Top-assembleable 6 mm collar: 2x Ø3.24 mm bell drive-pin sockets + radial M3 set-screw w/ captured hex nut.",
            assembled_locations=[bd.Location((0, 0, z_sun))],
        ),
        PrintablePart(
            name="planet_retainer_ring",
            solid=retainer_ring,
            quantity=1,
            recommended_material="PA-CF / PETG",
            color="#14B8A6",
            notes="2.5 mm lower straddle carrier w/ 3x Ø4.95 mm blind pin sockets + 3x standoffs (bolted via 3x M3x22).",
            assembled_locations=[bd.Location((0, 0, z_retainer))],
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
            notes="8 mm disc w/ 0.8 mm Ø40-42.8 mm inner-race shoulder (zero outer-race rub) & blind Ø4.95 mm pin pockets.",
            assembled_locations=[bd.Location((0, 0, z_carrier))],
        ),
        PrintablePart(
            name="front_bearing_cap",
            solid=front_cap,
            quantity=1,
            recommended_material="PETG / PA-CF",
            color="#64748B",
            notes="Print lip-down on Z=0 (support-free); flips in assembly for 7.05 mm 6808ZZ pocket & Stage 2 M3x50 bolts.",
            assembled_locations=[bd.Location((0, 0, z_front_cap + cfg.front_cap_thickness_mm), (180, 0, 0))],
        ),
    ]

    hardware_bom = [
        BOMItem("5010 360KV Pancake BLDC Motor", 1, "12N14P (7 pole pairs), Ø50 mm, 4 mm shaft, 16x19 mm M3 mount", "Robu.in / FlyRobo (~₹1,066–₹1,499)"),
        BOMItem("ST B-G431B-ESC1 Discovery", 1, "STM32G431CB, 40A FOC, 3-shunt current sense, onboard CAN", "Evelta Mumbai (~₹2,791–₹3,802)"),
        BOMItem("MT6701 Magnetic Encoder Module", 1, "14-bit ABZ/I2C/SSI + Ø6x2.5 mm N35 diametric magnet", "Robu.in XJX-134 (₹269)"),
        BOMItem("6808-2RS / 6808ZZ Ball Bearing", 1, "40 mm ID × 52 mm OD × 7 mm W thin-section bearing", "Local bearing shop / Robu (~₹120–₹350)"),
        BOMItem("M5 x 18 mm Dowel Pin", cfg.num_planets, "5 mm OD steel pins (straddle-captured in Ø4.95 mm blind sockets)", "Planet gear axles"),
        BOMItem("M3 x 4 mm Brass Heat-Set Inserts", 2 * cfg.housing_flange_bolt_count, "Ø4.6 mm OD knurled brass inserts (6 bottom + 6 top)", "Pressed into 10 mm motor_stator_mount ears"),
        BOMItem("M3 x 35 mm SHCS", cfg.housing_flange_bolt_count, "ISO 4762 (Stage 1 rear bolts, India-stocked)", "Clamps rear_electronics_cover to stator mount"),
        BOMItem("M3 x 50 mm SHCS", cfg.housing_flange_bolt_count, "ISO 4762 (Stage 2 front bolts, India-stocked)", "Clamps front_bearing_cap + ring housing to stator mount"),
        BOMItem("M3 x 22 mm SHCS", cfg.num_planets, "ISO 4762", "Bolts planet_retainer_ring standoffs to output_carrier"),
        BOMItem("M3 x 6 mm Headless Grub Set-Screws", 2, "DIN 916", "Threaded into 5010 bell (12 mm BCD) as sun hub drive pins"),
        BOMItem("M3 x 10 mm Grub Set-Screw + M3 Hex Nut", 1, "DIN 916 + DIN 934", "Radial shaft clamp inside sun_gear_hub collar nut trap"),
        BOMItem("M3 x 6 mm SHCS", 4, "ISO 4762", "Mounts 5010 stator (16x19 mm cross) to motor_stator_mount"),
        BOMItem("M2.5 x 6 mm Self-Tapping Screws", 6, "ISO 7045 (into Ø2.10 mm pilots)", "4x MT6701 PCB to encoder_bridge + 2x bridge to rear cover"),
        BOMItem("3.6 mm Nylon Zip-Ties", 2, "100 mm length", "Straps ST B-G431B-ESC1 cleanly onto corner L-cradle"),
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
        "output_bearing": "6808ZZ (40x52x7 mm, 7.05 mm pocket, 0.8 mm inner-race shoulder)",
        "housing_od_mm": round(housing_od, 2),
        "flange_bolt_circle_mm": round(housing_bolt_circle, 2),
        "flange_bolt_edge_wall_mm": round(ear_radius - flange_cbore_r, 2),
        "m25_pilot_diameter_mm": round(2.0 * m25_pilot_r, 2),
        "esc_z_bay_mm": round(z_bridge - esc_seat_z, 2),
        "stage1_bolt_length_mm": 35,
        "stage2_bolt_length_mm": 50,
        "max_bom_bolt_length_mm": 50,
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
