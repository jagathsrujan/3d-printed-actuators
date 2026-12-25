"""Exact involute spur and internal ring gear profile generators for 3D printing."""

from __future__ import annotations

import math

import build123d as bd


def involute_angle(alpha_rad: float) -> float:
    """Return the involute function inv(alpha) = tan(alpha) - alpha."""
    return math.tan(alpha_rad) - alpha_rad


def _involute_polar_angle(r: float, r_base: float) -> float:
    """Return polar angle phi(r) along an involute starting from (r_base, 0)."""
    if r <= r_base:
        return 0.0
    t = math.sqrt((r / r_base) ** 2 - 1.0)
    return t - math.atan(t)


def external_involute_points(
    teeth: int,
    module_mm: float,
    pressure_angle_deg: float = 20.0,
    backlash_mm: float = 0.15,
    addendum_coeff: float = 1.0,
    dedendum_coeff: float = 1.25,
    flank_samples: int = 8,
    phase_rad: float = 0.0,
) -> list[tuple[float, float]]:
    """Generate a strictly CCW closed polygon for an external involute spur gear.

    Tooth 0 is centered along +X (angle = phase_rad).
    """
    alpha = math.radians(pressure_angle_deg)
    r_pitch = 0.5 * module_mm * teeth
    r_base = r_pitch * math.cos(alpha)
    r_add = r_pitch + addendum_coeff * module_mm
    r_root = max(0.5, r_pitch - dedendum_coeff * module_mm)

    # Tooth thickness at pitch circle reduced by backlash for 3D printing clearance
    tooth_thickness_pitch = 0.5 * math.pi * module_mm - backlash_mm
    if tooth_thickness_pitch <= 0:
        raise ValueError("backlash_mm is too large for the specified module_mm")

    half_tooth_pitch = 0.5 * tooth_thickness_pitch / r_pitch
    half_tooth_base = half_tooth_pitch + involute_angle(alpha)

    # Prevent pointed/self-intersecting tips on low-tooth-count gears
    max_phi = _involute_polar_angle(r_add, r_base)
    if max_phi >= half_tooth_base - 1e-3:
        # Binary-search safe tip radius
        lo, hi = r_pitch, r_add
        for _ in range(24):
            mid = 0.5 * (lo + hi)
            if _involute_polar_angle(mid, r_base) < half_tooth_base - 2e-3:
                lo = mid
            else:
                hi = mid
        r_add = lo

    r_start = max(r_root, r_base)
    radii_up = [
        r_start + (r_add - r_start) * (i / flank_samples)
        for i in range(flank_samples + 1)
    ]
    phis_up = [_involute_polar_angle(r, r_base) for r in radii_up]

    pitch_angle = 2.0 * math.pi / teeth
    points: list[tuple[float, float]] = []

    for k in range(teeth):
        center_angle = phase_rad + k * pitch_angle
        # Root midpoint before tooth k (keeps root arc smooth and non-degenerate)
        root_mid_angle = center_angle - 0.5 * pitch_angle
        points.append((r_root * math.cos(root_mid_angle), r_root * math.sin(root_mid_angle)))

        # If root is below base circle, add radial transition at the base-circle start angle
        if r_root < r_base:
            a_root_r = center_angle - half_tooth_base
            points.append((r_root * math.cos(a_root_r), r_root * math.sin(a_root_r)))

        # Right flank: rising from r_start to r_add
        for r, phi in zip(radii_up, phis_up):
            ang = center_angle - half_tooth_base + phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

        # Left flank: descending from r_add to r_start
        for r, phi in zip(reversed(radii_up), reversed(phis_up)):
            ang = center_angle + half_tooth_base - phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

        if r_root < r_base:
            a_root_l = center_angle + half_tooth_base
            points.append((r_root * math.cos(a_root_l), r_root * math.sin(a_root_l)))

    return points


def internal_involute_cutout_points(
    teeth: int,
    module_mm: float,
    pressure_angle_deg: float = 20.0,
    backlash_mm: float = 0.15,
    addendum_coeff: float = 0.90,
    dedendum_coeff: float = 1.25,
    flank_samples: int = 8,
    phase_rad: float = 0.0,
) -> list[tuple[float, float]]:
    """Generate a strictly CCW closed polygon for the INNER CUTOUT of an internal ring gear.

    Subtracting this cutout from an outer cylinder produces an internal gear whose
    tooth SPACES are centered at angles `phase_rad + k * 2*pi/teeth`.
    """
    alpha = math.radians(pressure_angle_deg)
    r_pitch = 0.5 * module_mm * teeth
    r_base = r_pitch * math.cos(alpha)
    # Outward root of internal gear tooth space (receives external gear tips)
    r_space_outer = r_pitch + dedendum_coeff * module_mm
    # Inward tip of internal gear tooth (uses 0.90*m for safe 3D-printable tip clearance)
    r_tooth_inner = max(r_base * 1.001, r_pitch - addendum_coeff * module_mm)

    # Space width at pitch circle widened by backlash for smooth meshing
    space_width_pitch = 0.5 * math.pi * module_mm + backlash_mm
    half_space_pitch = 0.5 * space_width_pitch / r_pitch
    half_space_base = half_space_pitch + involute_angle(alpha)

    max_phi = _involute_polar_angle(r_space_outer, r_base)
    if max_phi >= half_space_base - 1e-3:
        lo, hi = r_pitch, r_space_outer
        for _ in range(24):
            mid = 0.5 * (lo + hi)
            if _involute_polar_angle(mid, r_base) < half_space_base - 2e-3:
                lo = mid
            else:
                hi = mid
        r_space_outer = lo

    radii_up = [
        r_tooth_inner + (r_space_outer - r_tooth_inner) * (i / flank_samples)
        for i in range(flank_samples + 1)
    ]
    phis_up = [_involute_polar_angle(r, r_base) for r in radii_up]

    pitch_angle = 2.0 * math.pi / teeth
    points: list[tuple[float, float]] = []

    for k in range(teeth):
        center_angle = phase_rad + k * pitch_angle
        # Midpoint of the internal tooth tip before space k
        tip_mid_angle = center_angle - 0.5 * pitch_angle
        points.append((r_tooth_inner * math.cos(tip_mid_angle), r_tooth_inner * math.sin(tip_mid_angle)))

        # Rising into space k
        for r, phi in zip(radii_up, phis_up):
            ang = center_angle - half_space_base + phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

        # Descending out of space k back to internal tooth tip radius
        for r, phi in zip(reversed(radii_up), reversed(phis_up)):
            ang = center_angle + half_space_base - phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

    return points


def make_external_gear_solid(
    teeth: int,
    module_mm: float,
    thickness_mm: float,
    pressure_angle_deg: float = 20.0,
    backlash_mm: float = 0.15,
    phase_rad: float = 0.0,
    flank_samples: int = 8,
) -> bd.Part:
    """Extrude an external involute spur gear centered on Z in [0, thickness_mm]."""
    pts = external_involute_points(
        teeth=teeth,
        module_mm=module_mm,
        pressure_angle_deg=pressure_angle_deg,
        backlash_mm=backlash_mm,
        flank_samples=flank_samples,
        phase_rad=phase_rad,
    )
    with bd.BuildPart() as gear:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=thickness_mm)
    return gear.part


def make_internal_gear_cutout_solid(
    teeth: int,
    module_mm: float,
    thickness_mm: float,
    pressure_angle_deg: float = 20.0,
    backlash_mm: float = 0.15,
    phase_rad: float = 0.0,
    flank_samples: int = 8,
) -> bd.Part:
    """Extrude the negative cutout solid for an internal ring gear in Z [0, thickness_mm]."""
    pts = internal_involute_cutout_points(
        teeth=teeth,
        module_mm=module_mm,
        pressure_angle_deg=pressure_angle_deg,
        backlash_mm=backlash_mm,
        flank_samples=flank_samples,
        phase_rad=phase_rad,
    )
    with bd.BuildPart() as cutout:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=thickness_mm)
    return cutout.part
