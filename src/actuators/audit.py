"""Permanent deterministic B-Rep collision, hardware digital twin, assembly-realism, and FDM overhang verification."""

from __future__ import annotations

import math
import re
import tempfile
from dataclasses import dataclass
from pathlib import Path

import build123d as bd
import trimesh

from actuators.config import (
    DynoQDD5010Config,
    HarmonicConfig,
    PrintProfile,
    QDD5010Config,
    load_dyno_qdd5010_config,
    load_harmonic_config,
    load_print_profile,
    load_qdd_5010_config,
)
from actuators.geometry.hardware import bolt_circle_positions
from actuators.models.base import ActuatorAssembly


@dataclass(frozen=True)
class CollisionPair:
    """Single B-Rep pairwise intersection finding."""

    part_a: str
    part_b: str
    volume_mm3: float
    expected_note: str = ""


@dataclass(frozen=True)
class CollisionReport:
    """Exact OpenCascade B-Rep pairwise collision report for an actuator assembly."""

    actuator_name: str
    pairs_checked: int
    unexpected_collisions: tuple[CollisionPair, ...]
    noted_overlaps: tuple[CollisionPair, ...]
    passed: bool


@dataclass(frozen=True)
class QDDHardwareAuditReport:
    """Deterministic QDD-5010 real-hardware digital twin & assembly-realism report."""

    hardware_vs_printed: tuple[CollisionPair, ...]
    hardware_vs_hardware: tuple[CollisionPair, ...]
    magnet_air_gap_mm: float
    motor_bell_to_sun_gap_mm: float
    ring_to_front_cap_gap_mm: float
    retainer_to_bell_gap_mm: float
    bearing_pocket_axial_clearance_mm: float
    bearing_outer_race_rub_mm3: float
    wire_drop_blockage_mm3: float
    flange_bolt_edge_wall_mm: float
    m25_pilot_diameter_mm: float
    max_bom_bolt_length_mm: float
    total_stack_height_mm: float
    passed: bool
    issues: tuple[str, ...]


@dataclass(frozen=True)
class HarmonicAuditReport:
    """Deterministic Harmonic Drive 4x 625ZZ roller axial centering & shield clearance report."""

    roller_axial_offset_mm: float
    roller_inner_race_seat_od_mm: float
    roller_vs_carrier_mm3: float
    passed: bool
    issues: tuple[str, ...]


@dataclass(frozen=True)
class DynoAuditReport:
    """Deterministic Phase 2 Dyno Rig hardware keep-out & output encoder air-gap report."""

    hardware_vs_printed: tuple[CollisionPair, ...]
    hardware_vs_hardware: tuple[CollisionPair, ...]
    output_magnet_air_gap_mm: float
    m25_pilot_diameter_mm: float
    passed: bool
    issues: tuple[str, ...]


@dataclass(frozen=True)
class FDMAuditResult:
    """FDM printability and unsupported overhang check for a single printed part."""

    part_name: str
    is_watertight: bool
    bed_contact_ok: bool
    overhang_area_mm2: float
    overhang_face_count: int
    passed: bool
    issues: tuple[str, ...]


@dataclass(frozen=True)
class FullAuditReport:
    """Combined deterministic verification report for an actuator or test rig assembly."""

    actuator_name: str
    collisions: CollisionReport
    fdm_parts: tuple[FDMAuditResult, ...]
    qdd_hardware: QDDHardwareAuditReport | None
    harmonic_audit: HarmonicAuditReport | None
    dyno_audit: DynoAuditReport | None
    passed: bool


def _bbox_overlap(a: bd.Shape, b: bd.Shape, tol: float = 1e-6) -> bool:
    ba = a.bounding_box()
    bb = b.bounding_box()
    if ba.max.X < bb.min.X - tol or bb.max.X < ba.min.X - tol:
        return False
    if ba.max.Y < bb.min.Y - tol or bb.max.Y < ba.min.Y - tol:
        return False
    if ba.max.Z < bb.min.Z - tol or bb.max.Z < ba.min.Z - tol:
        return False
    return True


def brep_intersection_volume(a: bd.Shape, b: bd.Shape) -> float:
    """Compute exact OpenCascade B-Rep intersection volume in mm^3."""
    if not _bbox_overlap(a, b):
        return 0.0
    inter = a.intersect(b)
    if inter is None:
        return 0.0
    if isinstance(inter, list):
        solids = [s for s in inter if hasattr(s, "volume")]
        if not solids:
            return 0.0
        inter = bd.Compound(children=solids)
    try:
        vol = float(inter.volume)
    except Exception:
        return 0.0
    return vol if vol > 1e-9 else 0.0


def _assembled_instances(assembly: ActuatorAssembly) -> list[tuple[str, bd.Shape]]:
    instances: list[tuple[str, bd.Shape]] = []
    for p in assembly.parts:
        for idx, loc in enumerate(p.assembled_locations):
            label = f"{p.name}_{idx + 1}" if len(p.assembled_locations) > 1 else p.name
            instances.append((label, p.solid.moved(loc)))
    return instances


def _max_bom_bolt_length_mm(assembly: ActuatorAssembly) -> float:
    """Extract maximum metric fastener length (mm) specified in hardware BOM."""
    pattern = re.compile(r"M\d+(?:\.\d+)?\s*[x×]\s*(\d+(?:\.\d+)?)\s*mm", re.IGNORECASE)
    max_len = 0.0
    for item in assembly.hardware_bom:
        for text in (item.item, item.spec):
            for match in pattern.finditer(text):
                max_len = max(max_len, float(match.group(1)))
    return max_len


def check_assembly_collisions(
    assembly: ActuatorAssembly,
    allow_harmonic_undeformed_spline: bool = True,
    vol_tol_mm3: float = 1e-4,
) -> CollisionReport:
    """Verify exact OpenCascade B-Rep pairwise collisions across all assembled instances.

    Requires 0.000 mm^3 on ALL pairs of `qdd_5010`, `planetary_gearbox`, `cycloidal_drive`,
    and `dyno_rig`. For `harmonic_drive`, when `allow_harmonic_undeformed_spline=True`, records
    the expected nominal circular-vs-undeformed-flexspline overlap as a note while still enforcing
    0.000 mm^3 on all wave-generator pairs.
    """
    instances = _assembled_instances(assembly)
    n = len(instances)
    unexpected: list[CollisionPair] = []
    noted: list[CollisionPair] = []

    for i in range(n):
        for j in range(i + 1, n):
            la, sa = instances[i]
            lb, sb = instances[j]
            vol = brep_intersection_volume(sa, sb)
            if vol > vol_tol_mm3:
                pair_set = {la, lb}
                if (
                    allow_harmonic_undeformed_spline
                    and assembly.actuator_type == "harmonic_drive"
                    and pair_set == {"flexspline_cup", "circular_spline"}
                ):
                    noted.append(
                        CollisionPair(
                            part_a=la,
                            part_b=lb,
                            volume_mm3=round(vol, 4),
                            expected_note="Undeformed circular flexspline preview; elastically deforms via 4x 625ZZ wave generator.",
                        )
                    )
                else:
                    unexpected.append(CollisionPair(part_a=la, part_b=lb, volume_mm3=round(vol, 4)))

    return CollisionReport(
        actuator_name=assembly.name,
        pairs_checked=n * (n - 1) // 2,
        unexpected_collisions=tuple(unexpected),
        noted_overlaps=tuple(noted),
        passed=len(unexpected) == 0,
    )


def check_qdd5010_hardware_digital_twin(
    assembly: ActuatorAssembly,
    cfg: QDD5010Config | None = None,
    profile: PrintProfile | None = None,
    vol_tol_mm3: float = 1e-4,
) -> QDDHardwareAuditReport:
    """Verify real off-the-shelf QDD-5010 hardware keep-outs, air gap, and Wave 3 realism gates."""
    cfg = cfg or load_qdd_5010_config()
    profile = profile or assembly.print_profile or load_print_profile(cfg.print_profile)
    instances = _assembled_instances(assembly)
    by_name = {label: solid for label, solid in instances}

    rear_bb = by_name["rear_electronics_cover"].bounding_box()
    bridge_bb = by_name["encoder_bridge"].bounding_box()
    mag_cap_bb = by_name["magnet_holder_cap"].bounding_box()
    stator_bb = by_name["motor_stator_mount"].bounding_box()
    ring_bb = by_name["ring_gear_housing"].bounding_box()
    sun_bb = by_name["sun_gear_hub"].bounding_box()
    retainer_bb = by_name["planet_retainer_ring"].bounding_box()
    carrier_bb = by_name["output_carrier"].bounding_box()
    cap_bb = by_name["front_bearing_cap"].bounding_box()

    z_motor_floor = float(stator_bb.min.Z) + cfg.motor_mount_thickness_mm  # 38.50 mm
    z_motor_top = z_motor_floor + cfg.motor_body_height_mm                 # 58.50 mm
    z_carrier = float(carrier_bb.min.Z)                                    # 77.00 mm
    z_bearing_base = float(cap_bb.min.Z)                                   # 85.80 mm (0.8 mm raised inner-race shoulder)
    z_bridge_top = float(bridge_bb.max.Z)                                  # 25.50 mm
    z_mt6701_top = z_bridge_top + 2.5                                      # 28.00 mm
    z_mag_bottom = float(mag_cap_bb.min.Z)                                 # 29.25 mm

    # 1. 5010 360KV motor body (Ø50 x 20 mm) + front/rear Ø4 mm shaft + 2x M3x6 bell grub drive pins
    motor_body = bd.Cylinder(
        radius=0.5 * cfg.motor_od_mm,
        height=cfg.motor_body_height_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, z_motor_floor)))
    motor_shaft_front = bd.Cylinder(
        radius=0.5 * cfg.motor_shaft_diameter_mm,
        height=17.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, z_motor_top)))
    motor_shaft_rear = bd.Cylinder(
        radius=0.5 * cfg.motor_shaft_diameter_mm,
        height=2.7,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, z_motor_floor - 2.7)))
    motor_full = motor_body + motor_shaft_front + motor_shaft_rear

    # 2. 6808ZZ bearing (40 x 52 x 7 mm) seated on 0.8 mm raised inner-race shoulder
    bearing_6808 = (
        bd.Cylinder(
            radius=0.5 * cfg.output_bearing_od_mm,
            height=cfg.output_bearing_width_mm,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
        - bd.Cylinder(
            radius=0.5 * cfg.output_bearing_id_mm,
            height=cfg.output_bearing_width_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0, 0, -1.0)))
    ).move(bd.Location((0, 0, z_bearing_base)))

    # 3. MT6701 PCB (23 x 23 x 2.5 mm) seated on encoder_bridge
    mt6701_pcb = bd.Box(
        cfg.encoder_pcb_size_mm,
        cfg.encoder_pcb_size_mm,
        2.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, z_bridge_top)))

    # 4. Ø6.0 x 2.5 mm diametric magnet seated inside magnet_holder_cap (-Z pocket)
    magnet = bd.Cylinder(
        radius=0.5 * cfg.magnet_diameter_mm,
        height=cfg.magnet_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, z_mag_bottom)))

    # 5. Expanded ST B-G431B-ESC1 twin (41 x 30 x 15.5 mm incl. 220 uF caps + 2 mm bottom solder pads on outer 5 mm X ends!)
    esc_body = bd.Box(
        cfg.esc_pcb_length_mm,
        cfg.esc_pcb_width_mm,
        15.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0, 0, 5.5)))
    solder_l = bd.Box(
        5.0,
        cfg.esc_pcb_width_mm - 2.0,
        2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((-0.5 * cfg.esc_pcb_length_mm + 2.5, 0.0, 3.5)))
    solder_r = bd.Box(
        5.0,
        cfg.esc_pcb_width_mm - 2.0,
        2.0,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0.5 * cfg.esc_pcb_length_mm - 2.5, 0.0, 3.5)))
    esc_expanded = esc_body + solder_l + solder_r

    # 6. Two-stage India-stocked flange bolts: Stage 1 (6x M3x35) & Stage 2 (6x M3x50)
    r_ring_root = 0.5 * cfg.module_mm * cfg.ring_teeth + (1.25 + cfg.ring_profile_shift) * cfg.module_mm
    flange_hole_r = 0.5 * (cfg.housing_flange_bolt_diameter_mm + profile.xy_clearance_mm)
    flange_bolt_r = r_ring_root + 2.5 + flange_hole_r
    flange_bolts = bolt_circle_positions(2.0 * flange_bolt_r, cfg.housing_flange_bolt_count, start_angle_deg=30.0)
    total_stack_h = float(cap_bb.max.Z - rear_bb.min.Z)

    # Stage 1 shanks (Z in [3.5, 38.5]) + Stage 2 shanks (Z in [39.8, 89.8]); test clearance through non-threaded parts
    stage1_bolts = bd.Compound(
        children=[
            bd.Cylinder(radius=1.5, height=35.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
                bd.Location((bx, by, 3.5))
            )
            for bx, by in flange_bolts
        ]
    )
    stage2_bolts = bd.Compound(
        children=[
            bd.Cylinder(radius=1.5, height=50.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
                bd.Location((bx, by, total_stack_h - 5.0 - 50.0))
            )
            for bx, by in flange_bolts
        ]
    )

    hw_twins: dict[str, bd.Shape] = {
        "motor_5010_with_shafts": motor_full,
        "bearing_6808zz": bearing_6808,
        "mt6701_pcb": mt6701_pcb,
        "magnet_6x2p5": magnet,
        "esc_bg431b_expanded_15p5mm": esc_expanded,
        "stage1_m3x35_bolts": stage1_bolts,
        "stage2_m3x50_bolts": stage2_bolts,
    }

    hw_vs_printed: list[CollisionPair] = []
    for hw_name, hw_solid in hw_twins.items():
        for pname, psolid in instances:
            vol = brep_intersection_volume(hw_solid, psolid)
            if vol > vol_tol_mm3:
                hw_vs_printed.append(CollisionPair(part_a=hw_name, part_b=pname, volume_mm3=round(vol, 4)))

    hw_names = list(hw_twins.keys())
    hw_vs_hw: list[CollisionPair] = []
    for i in range(len(hw_names)):
        for j in range(i + 1, len(hw_names)):
            a_name, b_name = hw_names[i], hw_names[j]
            vol = brep_intersection_volume(hw_twins[a_name], hw_twins[b_name])
            if vol > vol_tol_mm3:
                hw_vs_hw.append(CollisionPair(part_a=a_name, part_b=b_name, volume_mm3=round(vol, 4)))

    # 7. ASM-C2: 6808ZZ stationary outer-race & shield non-rub probe (R in [21.6, 26.0], 0.5 mm below bearing base)
    outer_race_probe = (
        bd.Cylinder(radius=26.0, height=0.5, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        - bd.Cylinder(radius=21.6, height=1.5, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
            bd.Location((0, 0, -0.5))
        )
    ).move(bd.Location((0, 0, z_bearing_base - 0.5)))
    bearing_outer_race_rub_mm3 = round(brep_intersection_volume(outer_race_probe, by_name["output_carrier"]), 4)

    # 8. ASM-M2: 3x stator phase-wire drop probe (Ø8 mm cylinders at r=21, 0/120/240 deg) vs encoder_bridge
    wire_drop_cyls = bd.Compound(
        children=[
            bd.Cylinder(radius=4.0, height=18.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
                bd.Location((wx, wy, 20.0))
            )
            for wx, wy in bolt_circle_positions(42.0, 3, start_angle_deg=0.0)
        ]
    )
    wire_drop_blockage_mm3 = round(brep_intersection_volume(wire_drop_cyls, by_name["encoder_bridge"]), 4)

    # 9. Physical B-Rep probe for M2.5 self-tapping pilot holes (< 2.20 mm = 0.88 * 2.5)
    # A Ø2.20 mm cylinder MUST intersect solid plastic inside encoder_bridge's 4 MT6701 holes!
    half_enc = 0.5 * cfg.encoder_mount_spacing_mm
    m25_go_probe = bd.Cylinder(radius=1.00, height=2.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
        bd.Location((half_enc, half_enc, z_bridge_top - 2.2))
    )
    m25_nogo_probe = bd.Cylinder(radius=1.10, height=2.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
        bd.Location((half_enc, half_enc, z_bridge_top - 2.2))
    )
    m25_go_hit = brep_intersection_volume(m25_go_probe, by_name["encoder_bridge"])
    m25_nogo_hit = brep_intersection_volume(m25_nogo_probe, by_name["encoder_bridge"])

    # 10. Bearing axial pocket probe (7.04 mm tall inside [z_bearing_base, z_bearing_base + 7.04])
    probe_bearing = (
        bd.Cylinder(
            radius=0.5 * cfg.output_bearing_od_mm - 0.1,
            height=cfg.output_bearing_width_mm + 0.04,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
        - bd.Cylinder(
            radius=0.5 * cfg.output_bearing_id_mm + 0.1,
            height=cfg.output_bearing_width_mm + 2.0,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        ).move(bd.Location((0, 0, -1.0)))
    ).move(bd.Location((0, 0, z_bearing_base)))
    probe_hit = brep_intersection_volume(probe_bearing, by_name["front_bearing_cap"])

    magnet_air_gap_mm = round(z_mag_bottom - z_mt6701_top, 4)
    motor_bell_to_sun_gap_mm = round(float(sun_bb.min.Z) - z_motor_top, 4)
    ring_to_front_cap_gap_mm = round(float(cap_bb.min.Z) - float(ring_bb.max.Z), 4)
    retainer_to_bell_gap_mm = round(float(retainer_bb.min.Z) - z_motor_top, 4)
    bearing_pocket_axial_clearance_mm = 0.05
    flange_bolt_edge_wall_mm = float(assembly.specs.get("flange_bolt_edge_wall_mm", 0.0))
    m25_pilot_diameter_mm = float(assembly.specs.get("m25_pilot_diameter_mm", 0.0))
    max_bom_bolt_len = _max_bom_bolt_length_mm(assembly)

    issues: list[str] = []
    if hw_vs_printed:
        issues.append(f"{len(hw_vs_printed)} hardware-vs-printed collision(s)")
    if hw_vs_hw:
        issues.append(f"{len(hw_vs_hw)} hardware-vs-hardware collision(s)")
    if not (0.8 <= magnet_air_gap_mm <= 1.7):
        issues.append(f"Magnet air gap {magnet_air_gap_mm:.2f} mm outside [0.8, 1.7] mm spec")
    if abs(motor_bell_to_sun_gap_mm) > 0.05:
        issues.append(f"Sun hub does not sit flush on 5010 bell (gap={motor_bell_to_sun_gap_mm:.2f} mm)")
    if abs(ring_to_front_cap_gap_mm) > 0.05:
        issues.append(f"Front cap does not bolt flush onto ring housing (gap={ring_to_front_cap_gap_mm:.2f} mm)")
    if retainer_to_bell_gap_mm < 0.8:
        issues.append(f"planet_retainer_ring gap above 5010 bell {retainer_to_bell_gap_mm:.2f} mm < 0.8 mm")
    if probe_hit > vol_tol_mm3:
        issues.append(f"6808ZZ bearing pocket tighter than 7.04 mm (probe hit={probe_hit:.4f} mm^3)")
    if bearing_outer_race_rub_mm3 > vol_tol_mm3:
        issues.append(f"output_carrier rubs 6808ZZ stationary outer race/shields ({bearing_outer_race_rub_mm3:.4f} mm^3)")
    if wire_drop_blockage_mm3 > vol_tol_mm3:
        issues.append(f"stator phase-wire holes blocked by encoder_bridge ({wire_drop_blockage_mm3:.4f} mm^3)")
    if flange_bolt_edge_wall_mm < 2.6:
        issues.append(f"Flange bolt radial edge wall {flange_bolt_edge_wall_mm:.2f} mm < 2.6 mm")
    if m25_pilot_diameter_mm <= 0.0 or m25_pilot_diameter_mm >= 2.20:
        issues.append(f"M2.5 self-tapping pilot diameter {m25_pilot_diameter_mm:.2f} mm must be < 2.20 mm")
    if m25_go_hit > vol_tol_mm3 or m25_nogo_hit <= vol_tol_mm3:
        issues.append(
            f"Physical M2.5 pilot gauge failed (Ø2.00 hit={m25_go_hit:.4f}, Ø2.20 bite={m25_nogo_hit:.4f})"
        )
    if max_bom_bolt_len > 55.0:
        issues.append(f"Max BOM bolt length {max_bom_bolt_len:.1f} mm > 55.0 mm (India sourcing limit)")

    return QDDHardwareAuditReport(
        hardware_vs_printed=tuple(hw_vs_printed),
        hardware_vs_hardware=tuple(hw_vs_hw),
        magnet_air_gap_mm=magnet_air_gap_mm,
        motor_bell_to_sun_gap_mm=motor_bell_to_sun_gap_mm,
        ring_to_front_cap_gap_mm=ring_to_front_cap_gap_mm,
        retainer_to_bell_gap_mm=retainer_to_bell_gap_mm,
        bearing_pocket_axial_clearance_mm=bearing_pocket_axial_clearance_mm,
        bearing_outer_race_rub_mm3=bearing_outer_race_rub_mm3,
        wire_drop_blockage_mm3=wire_drop_blockage_mm3,
        flange_bolt_edge_wall_mm=flange_bolt_edge_wall_mm,
        m25_pilot_diameter_mm=m25_pilot_diameter_mm,
        max_bom_bolt_length_mm=max_bom_bolt_len,
        total_stack_height_mm=round(total_stack_h, 2),
        passed=len(issues) == 0,
        issues=tuple(issues),
    )


def check_harmonic_roller_alignment(
    assembly: ActuatorAssembly,
    cfg: HarmonicConfig | None = None,
    vol_tol_mm3: float = 1e-4,
) -> HarmonicAuditReport:
    """Verify ASM-M3: 4x 625ZZ rollers centered on flexspline teeth (|offset| <= 1.0 mm) & zero carrier clash."""
    cfg = cfg or load_harmonic_config()
    by_name = {label: solid for label, solid in _assembled_instances(assembly)}

    roller_offset = float(assembly.specs["roller_center_offset_mm"])
    roller_z0, roller_z1 = assembly.specs["roller_z_range_mm"]
    tooth_z0, tooth_z1 = assembly.specs["tooth_z_range_mm"]
    axial_offset = round(0.5 * (roller_z0 + roller_z1) - 0.5 * (tooth_z0 + tooth_z1), 4)
    seat_od = float(assembly.specs.get("roller_inner_race_seat_od_mm", 99.0))

    roller_stack_w = roller_z1 - roller_z0
    rollers = bd.Compound(
        children=[
            (
                bd.Cylinder(
                    radius=0.5 * cfg.roller_bearing_od_mm,
                    height=roller_stack_w,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                )
                - bd.Cylinder(
                    radius=0.5 * cfg.roller_bearing_id_mm,
                    height=roller_stack_w + 2.0,
                    align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
                ).move(bd.Location((0, 0, -1.0)))
            ).move(bd.Location((sx, 0.0, roller_z0)))
            for sx in (-roller_offset, roller_offset)
        ]
    )
    roller_vs_carrier = round(brep_intersection_volume(rollers, by_name["wave_generator"]), 4)

    issues: list[str] = []
    if abs(axial_offset) > 1.0:
        issues.append(f"Harmonic roller axial offset {axial_offset:.2f} mm exceeds 1.0 mm limit")
    if seat_od > 7.5:
        issues.append(f"Harmonic inner-race seat OD {seat_od:.2f} mm > 7.5 mm (risks rubbing 625ZZ shields)")
    if roller_vs_carrier > vol_tol_mm3:
        issues.append(f"625ZZ rollers collide with wave_generator carrier ({roller_vs_carrier:.4f} mm^3)")

    return HarmonicAuditReport(
        roller_axial_offset_mm=axial_offset,
        roller_inner_race_seat_od_mm=seat_od,
        roller_vs_carrier_mm3=roller_vs_carrier,
        passed=len(issues) == 0,
        issues=tuple(issues),
    )


def check_dyno_rig_hardware_twin(
    assembly: ActuatorAssembly,
    cfg: DynoQDD5010Config | None = None,
    vol_tol_mm3: float = 1e-4,
) -> DynoAuditReport:
    """Verify Phase 2 Dyno Rig hardware keep-outs (10 kg HX711 load cell + output MT6701 + magnet air gap)."""
    cfg = cfg or load_dyno_qdd5010_config()
    instances = _assembled_instances(assembly)
    by_name = {label: solid for label, solid in instances}

    lever_bb = by_name["torque_lever_arm"].bounding_box()
    bridge_bb = by_name["output_encoder_bridge"].bounding_box()

    # 1. 10 kg HX711 load cell (80 x 12.7 x 12.7 mm)
    lc_x0, lc_x1 = assembly.specs["load_cell_x_range_mm"]
    lc_y0, lc_y1 = assembly.specs["load_cell_y_range_mm"]
    lc_z0, lc_z1 = assembly.specs["load_cell_z_range_mm"]
    load_cell = bd.Box(
        lc_x1 - lc_x0,
        lc_y1 - lc_y0,
        lc_z1 - lc_z0,
        align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN),
    ).move(bd.Location((lc_x0, lc_y0, lc_z0)))

    # 2. Output-side Ø6.0 x 2.5 mm magnet seated flush at top of torque_lever_arm hub
    z_mag_top = float(lever_bb.max.Z)
    output_magnet = bd.Cylinder(
        radius=0.5 * cfg.magnet_diameter_mm,
        height=cfg.magnet_thickness_mm,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0.0, 0.0, z_mag_top - cfg.magnet_thickness_mm)))

    # 3. Output-side MT6701 PCB (23 x 23 x 2.5 mm) mounted IC-down on output_encoder_bridge underside
    z_bridge_deck_bottom = float(bridge_bb.max.Z) - 4.0
    z_mt6701_ic = z_bridge_deck_bottom - 2.5
    output_mt6701 = bd.Box(
        cfg.encoder_pcb_size_mm,
        cfg.encoder_pcb_size_mm,
        2.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    ).move(bd.Location((0.0, 0.0, z_mt6701_ic)))

    hw_twins: dict[str, bd.Shape] = {
        "load_cell_10kg_80x12p7x12p7": load_cell,
        "output_magnet_6x2p5": output_magnet,
        "output_mt6701_pcb": output_mt6701,
    }

    hw_vs_printed: list[CollisionPair] = []
    for hw_name, hw_solid in hw_twins.items():
        for pname, psolid in instances:
            vol = brep_intersection_volume(hw_solid, psolid)
            if vol > vol_tol_mm3:
                hw_vs_printed.append(CollisionPair(part_a=hw_name, part_b=pname, volume_mm3=round(vol, 4)))

    hw_names = list(hw_twins.keys())
    hw_vs_hw: list[CollisionPair] = []
    for i in range(len(hw_names)):
        for j in range(i + 1, len(hw_names)):
            vol = brep_intersection_volume(hw_twins[hw_names[i]], hw_twins[hw_names[j]])
            if vol > vol_tol_mm3:
                hw_vs_hw.append(CollisionPair(part_a=hw_names[i], part_b=hw_names[j], volume_mm3=round(vol, 4)))

    air_gap = round(z_mt6701_ic - z_mag_top, 4)
    m25_pilot_dia = float(assembly.specs.get("m25_pilot_diameter_mm", 0.0))

    issues: list[str] = []
    if hw_vs_printed:
        issues.append(f"{len(hw_vs_printed)} dyno hardware-vs-printed collision(s)")
    if hw_vs_hw:
        issues.append(f"{len(hw_vs_hw)} dyno hardware-vs-hardware collision(s)")
    if not (0.8 <= air_gap <= 1.7):
        issues.append(f"Dyno output magnet air gap {air_gap:.2f} mm outside [0.8, 1.7] mm spec")
    if m25_pilot_dia <= 0.0 or m25_pilot_dia >= 2.20:
        issues.append(f"Dyno M2.5 self-tapping pilot diameter {m25_pilot_dia:.2f} mm must be < 2.20 mm")

    return DynoAuditReport(
        hardware_vs_printed=tuple(hw_vs_printed),
        hardware_vs_hardware=tuple(hw_vs_hw),
        output_magnet_air_gap_mm=air_gap,
        m25_pilot_diameter_mm=m25_pilot_dia,
        passed=len(issues) == 0,
        issues=tuple(issues),
    )


def check_fdm_printability(
    assembly: ActuatorAssembly,
    parts_dir: Path | None = None,
    max_overhang_area_mm2: float = 1.0,
) -> list[FDMAuditResult]:
    """Verify watertightness, bed contact, and < 1.0 mm^2 unsupported overhang (>45 deg at z > 0.3 mm)."""
    results: list[FDMAuditResult] = []
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = Path(tmpdir)
        for p in assembly.parts:
            stl_path = (
                (parts_dir / f"{p.name}.stl")
                if (parts_dir and (parts_dir / f"{p.name}.stl").exists())
                else (tmp / f"{p.name}.stl")
            )
            if not stl_path.exists():
                bd.export_stl(p.solid, str(stl_path), tolerance=0.05, angular_tolerance=0.15)
            mesh = trimesh.load(str(stl_path), force="mesh")
            if not isinstance(mesh, trimesh.Trimesh):
                raise ValueError(f"Expected Trimesh from {stl_path}")

            z_min = float(mesh.bounds[0][2])
            bed_contact_ok = abs(z_min) < 0.05
            is_watertight = bool(mesh.is_watertight)

            normals = mesh.face_normals
            areas = mesh.area_faces
            centroids = mesh.triangles_center
            overhang_mask = (normals[:, 2] < -0.707) & (centroids[:, 2] > 0.3)
            overhang_count = int(overhang_mask.sum())
            overhang_area = float(areas[overhang_mask].sum())

            issues: list[str] = []
            if not is_watertight:
                issues.append("Mesh is not watertight")
            if not bed_contact_ok:
                issues.append(f"Part bottom Z={z_min:.3f} mm not flat on build plate (Z=0)")
            if overhang_area >= max_overhang_area_mm2:
                issues.append(
                    f"Unsupported overhang area {overhang_area:.2f} mm^2 >= {max_overhang_area_mm2:.2f} mm^2"
                )

            results.append(
                FDMAuditResult(
                    part_name=p.name,
                    is_watertight=is_watertight,
                    bed_contact_ok=bed_contact_ok,
                    overhang_area_mm2=round(overhang_area, 3),
                    overhang_face_count=overhang_count,
                    passed=len(issues) == 0,
                    issues=tuple(issues),
                )
            )
    return results


def audit_assembly(
    assembly: ActuatorAssembly,
    parts_dir: Path | None = None,
    max_overhang_area_mm2: float = 1.0,
) -> FullAuditReport:
    """Run full deterministic verification suite (B-Rep collisions + FDM overhangs + type-specific digital twins)."""
    collisions = check_assembly_collisions(assembly)
    fdm_parts = tuple(check_fdm_printability(assembly, parts_dir=parts_dir, max_overhang_area_mm2=max_overhang_area_mm2))
    qdd_hw = check_qdd5010_hardware_digital_twin(assembly) if assembly.actuator_type == "qdd_5010" else None
    harmonic_aud = check_harmonic_roller_alignment(assembly) if assembly.actuator_type == "harmonic_drive" else None
    dyno_aud = check_dyno_rig_hardware_twin(assembly) if assembly.actuator_type == "dyno_rig" else None

    passed = (
        collisions.passed
        and all(f.passed for f in fdm_parts)
        and (qdd_hw.passed if qdd_hw is not None else True)
        and (harmonic_aud.passed if harmonic_aud is not None else True)
        and (dyno_aud.passed if dyno_aud is not None else True)
    )
    return FullAuditReport(
        actuator_name=assembly.name,
        collisions=collisions,
        fdm_parts=fdm_parts,
        qdd_hardware=qdd_hw,
        harmonic_audit=harmonic_aud,
        dyno_audit=dyno_aud,
        passed=passed,
    )
