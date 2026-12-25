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
    profile_shift: float = 0.0,
    tip_shortening_coeff: float = 0.0,
    fillet_samples: int = 4,
) -> list[tuple[float, float]]:
    """Generate a strictly CCW closed polygon for an external involute spur gear.

    Tooth 0 is centered along +X (angle = phase_rad). Supports ISO 21771 profile
    shift (`profile_shift`), tip shortening (`tip_shortening_coeff`), stub-tooth
    coefficients, and a smooth concave root fillet transition.
    """
    alpha = math.radians(pressure_angle_deg)
    r_pitch = 0.5 * module_mm * teeth
    r_base = r_pitch * math.cos(alpha)
    r_add = r_pitch + (addendum_coeff + profile_shift - tip_shortening_coeff) * module_mm
    r_root = max(0.5, r_pitch - (dedendum_coeff - profile_shift) * module_mm)

    # ISO shifted tooth thickness at pitch circle reduced by backlash for 3D printing clearance
    tooth_thickness_pitch = (0.5 * math.pi + 2.0 * profile_shift * math.tan(alpha)) * module_mm - backlash_mm
    if tooth_thickness_pitch <= 0:
        raise ValueError("backlash_mm is too large for the specified module_mm and profile_shift")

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

    # Reserve a small non-active root zone for a smooth stress-relieving fillet
    clearance_budget = max(0.0, min(0.15 * module_mm, 0.30 * max(0.0, r_pitch - r_root)))
    r_start = min(r_pitch, max(r_base, r_root + clearance_budget))
    fillet_h = max(0.0, min(0.22 * module_mm, r_start - r_root))

    radii_up = [
        r_start + (r_add - r_start) * (i / flank_samples)
        for i in range(flank_samples + 1)
    ]
    phis_up = [_involute_polar_angle(r, r_base) for r in radii_up]
    phi_start = phis_up[0]

    pitch_angle = 2.0 * math.pi / teeth
    points: list[tuple[float, float]] = []

    for k in range(teeth):
        center_angle = phase_rad + k * pitch_angle
        # Root midpoint before tooth k (keeps root arc smooth and non-degenerate)
        root_mid_angle = center_angle - 0.5 * pitch_angle
        points.append((r_root * math.cos(root_mid_angle), r_root * math.sin(root_mid_angle)))

        ang_r_start = center_angle - half_tooth_base + phi_start
        ang_l_start = center_angle + half_tooth_base - phi_start
        delta_ang = ang_r_start - root_mid_angle
        use_fillet = fillet_samples >= 2 and fillet_h > 1e-4 and delta_ang > 1e-4
        d_ang = min(0.65 * delta_ang, fillet_h / r_root) if use_fillet else 0.0
        fillet_meets_start = abs((r_root + fillet_h) - r_start) < 1e-6

        # Smooth concave root fillet blending from root circle into right flank
        if use_fillet:
            for j in range(fillet_samples + 1):
                if j == fillet_samples and fillet_meets_start:
                    continue
                th = 0.5 * math.pi * (j / fillet_samples)
                rf = r_root + fillet_h * (1.0 - math.cos(th))
                af = ang_r_start - d_ang * (1.0 - math.sin(th))
                points.append((rf * math.cos(af), rf * math.sin(af)))
        elif r_root < r_start:
            points.append((r_root * math.cos(ang_r_start), r_root * math.sin(ang_r_start)))

        # Right flank: rising from r_start to r_add
        for r, phi in zip(radii_up, phis_up):
            ang = center_angle - half_tooth_base + phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

        # Left flank: descending from r_add to r_start
        for r, phi in zip(reversed(radii_up), reversed(phis_up)):
            ang = center_angle + half_tooth_base - phi
            points.append((r * math.cos(ang), r * math.sin(ang)))

        # Smooth concave root fillet blending from left flank down to root circle
        if use_fillet:
            for j in range(fillet_samples, -1, -1):
                if j == fillet_samples and fillet_meets_start:
                    continue
                th = 0.5 * math.pi * (j / fillet_samples)
                rf = r_root + fillet_h * (1.0 - math.cos(th))
                af = ang_l_start + d_ang * (1.0 - math.sin(th))
                points.append((rf * math.cos(af), rf * math.sin(af)))
        elif r_root < r_start:
            points.append((r_root * math.cos(ang_l_start), r_root * math.sin(ang_l_start)))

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
    profile_shift: float = 0.0,
    tip_shortening_coeff: float = 0.0,
) -> list[tuple[float, float]]:
    """Generate a strictly CCW closed polygon for the INNER CUTOUT of an internal ring gear.

    Subtracting this cutout from an outer cylinder produces an internal gear whose
    tooth SPACES are centered at angles `phase_rad + k * 2*pi/teeth`.
    Follows ISO 21771 sign convention where `x_r = x_p` for zero-sum planetary meshing.
    """
    alpha = math.radians(pressure_angle_deg)
    r_pitch = 0.5 * module_mm * teeth
    r_base = r_pitch * math.cos(alpha)
    # Outward root of internal gear tooth space (receives external gear tips)
    r_space_outer = r_pitch + (dedendum_coeff + profile_shift) * module_mm
    # Inward tip of internal gear tooth
    r_tooth_inner = max(
        r_base * 1.001,
        r_pitch - (addendum_coeff - profile_shift - tip_shortening_coeff) * module_mm,
    )

    # Space width at pitch circle (ISO shifted + widened by backlash for smooth meshing)
    space_width_pitch = (0.5 * math.pi + 2.0 * profile_shift * math.tan(alpha)) * module_mm + backlash_mm
    if space_width_pitch <= 0:
        raise ValueError("Invalid internal gear space width for specified profile_shift and backlash_mm")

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
    profile_shift: float = 0.0,
    tip_shortening_coeff: float = 0.0,
    addendum_coeff: float = 1.0,
    dedendum_coeff: float = 1.25,
) -> bd.Part:
    """Extrude an external involute spur gear centered on Z in [0, thickness_mm]."""
    pts = external_involute_points(
        teeth=teeth,
        module_mm=module_mm,
        pressure_angle_deg=pressure_angle_deg,
        backlash_mm=backlash_mm,
        addendum_coeff=addendum_coeff,
        dedendum_coeff=dedendum_coeff,
        flank_samples=flank_samples,
        phase_rad=phase_rad,
        profile_shift=profile_shift,
        tip_shortening_coeff=tip_shortening_coeff,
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
    profile_shift: float = 0.0,
    tip_shortening_coeff: float = 0.0,
    addendum_coeff: float = 0.90,
    dedendum_coeff: float = 1.25,
) -> bd.Part:
    """Extrude the negative cutout solid for an internal ring gear in Z [0, thickness_mm]."""
    pts = internal_involute_cutout_points(
        teeth=teeth,
        module_mm=module_mm,
        pressure_angle_deg=pressure_angle_deg,
        backlash_mm=backlash_mm,
        addendum_coeff=addendum_coeff,
        dedendum_coeff=dedendum_coeff,
        flank_samples=flank_samples,
        phase_rad=phase_rad,
        profile_shift=profile_shift,
        tip_shortening_coeff=tip_shortening_coeff,
    )
    with bd.BuildPart() as cutout:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=thickness_mm)
    return cutout.part
