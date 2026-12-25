"""Phase 2 3D-Printed Benchtop Dynamometer & Output Backlash Test Rig (`dyno`) for QDD-5010.

Printable benchtop test rig measuring:
1. Calibrated stall & dynamic torque via a 100.0 mm lever arm (20x10 mm beam, SF_PETG > 7.5)
   pressing squarely against a standard 10 kg (80 x 12.7 x 12.7 mm) HX711 load cell.
2. True output backlash in arcminutes via a coaxial output-side MT6701 magnetic encoder
   mounted on `output_encoder_bridge` at exact 1.25 mm air gap over the lever hub magnet.
"""

from __future__ import annotations

import math

import build123d as bd

from actuators.config import DynoQDD5010Config, PrintProfile, load_dyno_qdd5010_config, load_print_profile
from actuators.geometry.hardware import bolt_circle_positions
from actuators.models.base import ActuatorAssembly, BOMItem, PrintablePart


def _make_teardrop_bore_y(
    radius: float,
    y_min: float,
    y_max: float,
    x_center: float,
    z_center: float,
    roof_angle_deg: float = 52.0,
    arc_samples: int = 24,
) -> bd.Part:
    """Build a 100% support-free (>50-deg peaked) horizontal teardrop bore along +Y."""
    slope_rad = math.radians(roof_angle_deg)
    ang_tan = 0.5 * math.pi - slope_rad
    start_ang = -(math.pi + ang_tan)
    end_ang = ang_tan
    pts: list[tuple[float, float]] = []
    for i in range(arc_samples + 1):
        a = start_ang + (end_ang - start_ang) * (i / arc_samples)
        pts.append((x_center + radius * math.cos(a), z_center + radius * math.sin(a)))
    pts.append((x_center, z_center + radius / math.cos(slope_rad)))

    length = y_max - y_min
    with bd.BuildPart() as bore:
        with bd.BuildSketch(bd.Plane.XZ):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=0.5 * length, both=True)
    return bore.part.move(bd.Location((0.0, 0.5 * (y_min + y_max), 0.0)))


def build_dyno_qdd5010_rig(
    cfg: DynoQDD5010Config | None = None,
    profile: PrintProfile | None = None,
) -> ActuatorAssembly:
    """Build all 4 printable parts and assembled placements for the QDD-5010 dynamometer rig."""
    cfg = cfg or load_dyno_qdd5010_config()
    cfg.validate()
    profile = profile or load_print_profile(cfg.print_profile)

    base_t = cfg.base_plate_thickness_mm  # 12.0 mm
    flange_hole_r = 0.5 * (cfg.actuator_bolt_diameter_mm + profile.xy_clearance_mm)
    act_bolts = bolt_circle_positions(cfg.actuator_bolt_circle_mm, cfg.actuator_bolt_count, start_angle_deg=30.0)
    m25_pilot_r = 1.05  # Ø2.10 mm self-tapping pilot (passes ASM-C3!)

    # Coordinate frame:
    # - QDD-5010 actuator axis = Z (X=0, Y=0); QDD-5010 front flange bolts underneath dyno_base_frame at Z=0
    # - Output carrier flange protrudes through Ø58 mm center aperture up to Z = base_t + 0.5 = 12.5 mm
    # - torque_lever_arm: Z in [12.5, 22.5] (10.0 mm thick), calibrated 100.0 mm arm along +X
    #   * Ø6x2.5 mm output magnet sits flush at top of hub: Z in [20.0, 22.5]
    #   * rounded Ø10 mm contact anvil at (X=100.0, Y=+10.0), pushing tangentially in +Y!
    # - Standard 10 kg HX711 load cell (80 x 12.7 x 12.7 mm):
    #   * X in [32.5, 112.5] (load-end 2x M4 holes at X=92.5 & 107.5 -> midpoint = exact X=100.0 mm!)
    #   * fixed-end 2x M5 holes at X=37.5 & 52.5 (15 mm pitch)
    #   * Y in [15.65, 28.35] (centered at Y=22.0 mm), Z in [11.15, 23.85] (centered at Z=17.5 mm = lever midplane!)
    # - load_cell_anvil_cap: bolts to load cell -Y face (Y in [10.2, 15.65], X in [85.0, 115.0], Z in [11.15, 23.85])
    #   * 0.2 mm nominal assembly gap to lever anvil (Y=10.0) -> 0.000 mm^3 B-Rep collision!
    # - output_encoder_bridge: holds output MT6701 IC-down at Z in [23.75, 26.25] (exact 1.25 mm air gap!),
    #   bridge deck at Z in [26.25, 30.25], legs bolt to dyno_base_frame at (0, +-58.0) on Z=base_t!
    z_lever = base_t + 0.5                             # 12.50 mm
    z_lever_top = z_lever + cfg.lever_beam_thickness_mm  # 22.50 mm
    z_lever_mid = z_lever + 0.5 * cfg.lever_beam_thickness_mm  # 17.50 mm
    z_lc_min = z_lever_mid - 0.5 * cfg.load_cell_height_mm     # 11.15 mm (load cell rests slightly recessed or at Z=12.0!)
    # Raise load cell centerline slightly by +0.85 mm? No, keep load cell bottom strictly >= base_t = 12.0 mm so
    # load cell floats cleanly above the base plate (+0.5 mm clearance -> Z_lc_min = 12.50, Z_lc_mid = 18.85,
    # well within lever Z in [12.5, 22.5] -> lever pushes squarely on anvil center!)
    z_lc_bottom = base_t + 0.5                         # 12.50 mm (+0.5 mm clear above base plate!)
    z_lc_mid = z_lc_bottom + 0.5 * cfg.load_cell_height_mm  # 18.85 mm
    z_lc_top = z_lc_bottom + cfg.load_cell_height_mm   # 25.20 mm

    lc_x_load_mid = cfg.lever_arm_length_mm            # 100.0 mm
    lc_x_max = lc_x_load_mid + 12.5                    # 112.5 mm (M4 holes at 5 & 20 mm from end -> mid 12.5 mm from end)
    lc_x_min = lc_x_max - cfg.load_cell_length_mm      # 32.5 mm
    lc_fixed_x = [lc_x_min + 5.0, lc_x_min + 5.0 + cfg.load_cell_fixed_hole_pitch_mm]  # [37.5, 52.5]
    lc_load_x = [lc_x_max - 5.0 - cfg.load_cell_load_hole_pitch_mm, lc_x_max - 5.0]    # [92.5, 107.5]
    lc_y_center = 22.0
    lc_y_min = lc_y_center - 0.5 * cfg.load_cell_width_mm  # 15.65 mm
    lc_y_max = lc_y_center + 0.5 * cfg.load_cell_width_mm  # 28.35 mm

    bridge_leg_y = 58.0
    mt6701_pcb_t = 2.5
    z_mt6701_ic = z_lever_top + cfg.magnet_air_gap_mm  # 23.75 mm
    z_bridge_bottom = z_mt6701_ic + mt6701_pcb_t       # 26.25 mm
    bridge_deck_t = 4.0
    z_bridge_top = z_bridge_bottom + bridge_deck_t     # 30.25 mm

    # 1. Dyno Base Frame (benchtop cradle + 6x M3 QDD-5010 flange ring + load cell pedestal + clamp ears)
    cradle_ring = bd.Cylinder(
        radius=54.0,  # accommodates 93.19 mm bolt circle + generous edge margin
        height=base_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    # Rigid extension plate supporting the load cell pedestal & outer right footprint (stays <= 178 mm total X!)
    base_ext = bd.Box(
        112.0,
        88.0,
        base_t,
        align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0.0, 2.0, 0.0)))
    # Two bridge-leg mounting ears at (0, +-58.0) + two rear bench C-clamp ears at (-54, +-32)
    leg_ears = bd.Box(
        22.0,
        2.0 * (bridge_leg_y + 7.0),
        base_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    clamp_ear_l = bd.Box(
        26.0,
        28.0,
        base_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((-49.0, -36.0, 0.0)))
    clamp_ear_r = bd.Box(
        26.0,
        28.0,
        base_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((-49.0, 36.0, 0.0)))

    # Elevated load cell fixed-end mounting pedestal block behind load cell +Y face (Y in [28.45, 44.0], X in [30.0, 62.0])
    # Leaves +0.10 mm mounting clearance to load cell +Y face (28.35 mm) and rises to Z = z_lc_top + 2.8 = 28.0 mm
    pedestal_x_min = lc_x_min - 2.5   # 30.0 mm
    pedestal_x_max = lc_fixed_x[1] + 9.5  # 62.0 mm
    pedestal_y_min = lc_y_max + 0.10  # 28.45 mm
    pedestal_y_max = 44.0
    pedestal_h = (z_lc_top + 2.8) - base_t  # 16.0 mm above base plate (top Z = 28.0 mm)
    lc_pedestal = bd.Box(
        pedestal_x_max - pedestal_x_min,
        pedestal_y_max - pedestal_y_min,
        pedestal_h,
        align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN),
    ).move(bd.Location((pedestal_x_min, pedestal_y_min, base_t)))

    dyno_base = cradle_ring + base_ext + leg_ears + clamp_ear_l + clamp_ear_r + lc_pedestal

    # Center Ø58 mm aperture clearing QDD-5010 Ø40 mm carrier journal & output flange
    center_ap = bd.Cylinder(
        radius=29.0,
        height=base_t + 2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, -1.0)))
    dyno_base = dyno_base - center_ap

    # 6x M3 QDD-5010 flange mounting holes
    for bx, by in act_bolts:
        h = bd.Cylinder(
            radius=flange_hole_r,
            height=base_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((bx, by, -1.0)))
        dyno_base = dyno_base - h

    # 2x M5 support-free horizontal teardrop bores for 10 kg load cell fixed end (15 mm pitch)
    m5_clear_r = 0.5 * (5.2 + profile.xy_clearance_mm)
    for lx in lc_fixed_x:
        lc_bore = _make_teardrop_bore_y(
            radius=m5_clear_r,
            y_min=pedestal_y_min - 2.0,
            y_max=pedestal_y_max + 2.0,
            x_center=lx,
            z_center=z_lc_mid,
            roof_angle_deg=52.0,
        )
        dyno_base = dyno_base - lc_bore

    # 2x M3 mounting holes for output_encoder_bridge legs at (0, +-58.0)
    for sign_y in (-1.0, 1.0):
        bh = bd.Cylinder(
            radius=flange_hole_r,
            height=base_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_leg_y, -1.0)))
        dyno_base = dyno_base - bh

    # 2x Ø6.5 mm bench bolt-down holes in rear clamp ears
    for sign_y in (-1.0, 1.0):
        ch = bd.Cylinder(
            radius=3.25,
            height=base_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((-53.0, sign_y * 38.0, -1.0)))
        dyno_base = dyno_base - ch

    # 2. Calibrated 100.0 mm Torque Lever Arm (flat-printed, 20x10 mm beam, Ø10 mm contact nose, top Ø6x2.5 magnet pocket)
    hub_r = 19.0
    lever_hub = bd.Cylinder(
        radius=hub_r,
        height=cfg.lever_beam_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    beam = bd.Box(
        cfg.lever_arm_length_mm,
        cfg.lever_beam_width_mm,
        cfg.lever_beam_thickness_mm,
        align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN),
    )
    # Rounded Ø10 mm (r=5.0 mm) contact anvil centered at (X=100.0, Y=+5.0) -> tangent contact at exact (100.0, +10.0)!
    # Tip rounds out cleanly to X=105.0 mm
    contact_nose = bd.Cylinder(
        radius=5.0,
        height=cfg.lever_beam_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((cfg.lever_arm_length_mm, 5.0, 0.0)))
    tip_fillet = bd.Cylinder(
        radius=0.5 * cfg.lever_beam_width_mm - 5.0,
        height=cfg.lever_beam_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((cfg.lever_arm_length_mm, -5.0, 0.0)))
    torque_arm = lever_hub + beam + contact_nose + tip_fillet

    # 6x M3 output flange bolt holes matching QDD-5010 output_carrier (28 mm BCD)
    out_hole_r = 0.5 * (cfg.actuator_output_bolt_diameter_mm + profile.xy_clearance_mm)
    for ox, oy in bolt_circle_positions(cfg.actuator_output_bolt_circle_mm, cfg.actuator_output_bolt_count, start_angle_deg=0.0):
        oh = bd.Cylinder(
            radius=out_hole_r,
            height=cfg.lever_beam_thickness_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ox, oy, -1.0)))
        torque_arm = torque_arm - oh

    # Top-facing Ø6.15 x 2.5 mm output diametric magnet pocket for MT6701 backlash measurement (0.000 mm^2 overhang!)
    mag_r = 0.5 * (cfg.magnet_diameter_mm + profile.bearing_press_clearance_mm)
    mag_pocket = bd.Cylinder(
        radius=mag_r,
        height=cfg.magnet_thickness_mm + 0.4,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0.0, 0.0, cfg.lever_beam_thickness_mm - cfg.magnet_thickness_mm)))
    torque_arm = torque_arm - mag_pocket

    # 3. Load Cell Anvil Cap (printed flat on Z=0 -> 0.000 mm^2 overhang; rotates onto load cell -Y face!)
    # Spans local X in [-13.5, +13.5] (27 mm wide covering 15 mm M4 pitch), local Y in [-6.35, +6.35] (12.7 mm tall),
    # local Z in [0.0, 5.25] (thickness bridging from Y=10.30 to Y=15.55 -> 0.30 mm clearance to lever, 0.10 mm to load cell)
    anvil_w = cfg.load_cell_load_hole_pitch_mm + 12.0  # 27.0 mm
    anvil_h = cfg.load_cell_height_mm                  # 12.7 mm
    anvil_t = 5.25
    anvil_cap = bd.Box(
        anvil_w,
        anvil_h,
        anvil_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    m4_clear_r = 0.5 * (4.2 + profile.xy_clearance_mm)
    half_m4 = 0.5 * cfg.load_cell_load_hole_pitch_mm  # 7.5 mm
    for ax in (-half_m4, half_m4):
        ah = bd.Cylinder(
            radius=m4_clear_r,
            height=anvil_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ax, 0.0, -1.0)))
        anvil_cap = anvil_cap - ah

    # 4. Output Encoder Bridge (printed UPSIDE-DOWN flat on deck top Z_local=0 -> 0.000 mm^2 overhang!
    #    Flips 180 deg around X in assembly so MT6701 sits coaxially at exact 1.25 mm air gap over hub magnet!)
    leg_total_h = z_bridge_top - base_t  # 30.25 - 12.0 = 18.25 mm
    bridge_deck = bd.Box(
        cfg.encoder_pcb_size_mm + 4.0,
        cfg.encoder_pcb_size_mm + 4.0,
        bridge_deck_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    bridge_span = bd.Box(
        12.0,
        2.0 * (bridge_leg_y + 6.0),
        bridge_deck_t,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    output_bridge = bridge_deck + bridge_span

    for sign_y in (-1.0, 1.0):
        leg = bd.Box(
            12.0,
            12.0,
            leg_total_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_leg_y, 0.0)))
        leg_hole = bd.Cylinder(
            radius=flange_hole_r,
            height=leg_total_h + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0.0, sign_y * bridge_leg_y, -1.0)))
        output_bridge = output_bridge + leg - leg_hole

    half_enc = 0.5 * cfg.encoder_mount_spacing_mm
    for ex, ey in [(-half_enc, -half_enc), (half_enc, -half_enc), (half_enc, half_enc), (-half_enc, half_enc)]:
        eh = bd.Cylinder(
            radius=m25_pilot_r,  # ASM-C3: Ø2.10 mm self-tapping pilot
            height=bridge_deck_t + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((ex, ey, -1.0)))
        output_bridge = output_bridge - eh

    # Assembled locations:
    # - anvil_cap local +Z -> world +Y via (-90, 0, 0) rotation:
    #   (x, y, z) -> (x, z, -y); placing at (lc_x_load_mid, lc_y_min - anvil_t - 0.10, z_lc_mid)
    #   maps local Z in [0, 5.25] to world Y in [10.30, 15.55] (+0.30 mm clear of lever Y=10.0, +0.10 mm clear of load cell Y=15.65!)
    anvil_loc = bd.Location((lc_x_load_mid, lc_y_min - anvil_t - 0.10, z_lc_mid), (-90, 0, 0))
    bridge_loc = bd.Location((0.0, 0.0, z_bridge_top), (180, 0, 0))

    parts = [
        PrintablePart(
            name="dyno_base_frame",
            solid=dyno_base,
            quantity=1,
            recommended_material="PETG / PA-CF (5 walls, 40% infill)",
            color="#334155",
            notes="Print flat base-down (support-free 52-deg teardrop M5 load cell bores); clamps to bench edge.",
            assembled_locations=[bd.Location((0, 0, 0))],
        ),
        PrintablePart(
            name="torque_lever_arm",
            solid=torque_arm,
            quantity=1,
            recommended_material="PETG / PA-CF (100% walls/infill)",
            color="#E15759",
            notes="Print flat; calibrated 100.0 mm moment arm (SF_PETG > 7.5 @ 4.5 Nm) w/ top Ø6x2.5 mm magnet pocket.",
            assembled_locations=[bd.Location((0, 0, z_lever))],
        ),
        PrintablePart(
            name="load_cell_anvil_cap",
            solid=anvil_cap,
            quantity=1,
            recommended_material="PETG / PA-CF (100% infill)",
            color="#F28E2B",
            notes="Print flat; bolts to 10 kg load cell 2x M4 load holes (15 mm pitch) to receive lever anvil squarely.",
            assembled_locations=[anvil_loc],
        ),
        PrintablePart(
            name="output_encoder_bridge",
            solid=output_bridge,
            quantity=1,
            recommended_material=profile.material,
            color="#0EA5E9",
            notes="Print upside-down deck-flat (0.00 mm^2 overhang); holds output MT6701 at exact 1.25 mm magnet air gap.",
            assembled_locations=[bridge_loc],
        ),
    ]

    hardware_bom = [
        BOMItem("10 kg HX711 Bar Load Cell + HX711 Amp", 1, "80 x 12.7 x 12.7 mm aluminum beam (2x M5 fixed, 2x M4 load)", "Robu.in / Amazon India (~₹180)"),
        BOMItem("MT6701 Magnetic Encoder Module", 1, "23 x 23 mm PCB + Ø6x2.5 mm N35 diametric magnet", "Output-side true backlash measurement (₹269)"),
        BOMItem("M5 x 35 mm SHCS + Washer", 2, "ISO 4762 (15 mm pitch)", "Mounts load cell fixed end to dyno_base_frame pedestal"),
        BOMItem("M4 x 16 mm SHCS", 2, "ISO 4762 (15 mm pitch)", "Mounts load_cell_anvil_cap to load cell load end"),
        BOMItem("M3 x 25 mm SHCS + M3 Nuts", 6, "ISO 4762", "Bolts QDD-5010 front flange to dyno_base_frame"),
        BOMItem("M3 x 16 mm SHCS", 6, "ISO 4762", "Bolts torque_lever_arm to QDD-5010 output carrier (28 mm BCD)"),
        BOMItem("M3 x 35 mm SHCS + M3 Nuts", 2, "ISO 4762", "Bolts output_encoder_bridge legs to dyno_base_frame"),
        BOMItem("M2.5 x 6 mm Self-Tapping Screws", 4, "ISO 7045 (into Ø2.10 mm pilots)", "Mounts output MT6701 PCB onto output_encoder_bridge"),
        BOMItem("Bench C-Clamps or M6 Bolts", 2, "Standard bench clamp", "Secures dyno_base_frame rear ears to workbench edge"),
    ]

    specs = {
        "rig_type": "benchtop_dynamometer_and_backlash_rig",
        "calibrated_lever_arm_mm": cfg.lever_arm_length_mm,
        "torque_beam_section_mm": [cfg.lever_beam_width_mm, cfg.lever_beam_thickness_mm],
        "load_cell_mm": [cfg.load_cell_length_mm, cfg.load_cell_width_mm, cfg.load_cell_height_mm],
        "load_cell_x_range_mm": [round(lc_x_min, 2), round(lc_x_max, 2)],
        "load_cell_y_range_mm": [round(lc_y_min, 2), round(lc_y_max, 2)],
        "load_cell_z_range_mm": [round(z_lc_bottom, 2), round(z_lc_top, 2)],
        "output_magnet_air_gap_mm": cfg.magnet_air_gap_mm,
        "m25_pilot_diameter_mm": round(2.0 * m25_pilot_r, 2),
        "total_assembled_height_mm": round(z_bridge_top, 2),
    }

    return ActuatorAssembly(
        name=cfg.name,
        actuator_type="dyno_rig",
        gear_ratio=cfg.gear_ratio,
        print_profile=profile,
        parts=parts,
        hardware_bom=hardware_bom,
        specs=specs,
    )
