"""Exact shortened epitrochoid profile generator for cycloidal drive discs."""

from __future__ import annotations

import math

import build123d as bd


def cycloid_disc_points(
    num_lobes: int,
    ring_pin_circle_diameter_mm: float,
    ring_pin_diameter_mm: float,
    eccentricity_mm: float,
    clearance_mm: float = 0.15,
    samples_per_lobe: int = 48,
) -> list[tuple[float, float]]:
    """Generate a smooth closed CCW polygon for a cycloid disc profile.

    With `num_lobes = N`, the disc engages `N + 1` fixed outer ring pins arranged on
    `ring_pin_circle_diameter_mm`. At theta=0 the disc has a valley at (R - e - r_eff, 0),
    which contacts the pin at (R, 0) when the disc is offset by (+e, 0).
    """
    r_ring = 0.5 * ring_pin_circle_diameter_mm
    r_pin_eff = 0.5 * ring_pin_diameter_mm + 0.5 * clearance_mm
    n_pins = num_lobes + 1

    k_inv = r_ring / (eccentricity_mm * n_pins)
    if k_inv <= 1.05:
        raise ValueError(
            f"Invalid cycloid geometry: R / (e * (N + 1)) = {k_inv:.3f} must be > 1.05 to avoid undercut."
        )

    total_samples = num_lobes * samples_per_lobe
    points: list[tuple[float, float]] = []

    for i in range(total_samples):
        theta = 2.0 * math.pi * i / total_samples
        psi = math.atan2(
            math.sin(num_lobes * theta),
            k_inv - math.cos(num_lobes * theta),
        )
        x = (
            r_ring * math.cos(theta)
            - eccentricity_mm * math.cos(n_pins * theta)
            - r_pin_eff * math.cos(theta - psi)
        )
        y = (
            r_ring * math.sin(theta)
            - eccentricity_mm * math.sin(n_pins * theta)
            - r_pin_eff * math.sin(theta - psi)
        )
        points.append((x, y))

    return points


def make_cycloid_disc_solid(
    num_lobes: int,
    ring_pin_circle_diameter_mm: float,
    ring_pin_diameter_mm: float,
    eccentricity_mm: float,
    thickness_mm: float,
    clearance_mm: float = 0.15,
    samples_per_lobe: int = 48,
) -> bd.Part:
    """Extrude a cycloid disc solid in Z [0, thickness_mm]."""
    pts = cycloid_disc_points(
        num_lobes=num_lobes,
        ring_pin_circle_diameter_mm=ring_pin_circle_diameter_mm,
        ring_pin_diameter_mm=ring_pin_diameter_mm,
        eccentricity_mm=eccentricity_mm,
        clearance_mm=clearance_mm,
        samples_per_lobe=samples_per_lobe,
    )
    with bd.BuildPart() as disc:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Polygon(*pts, align=None)
        bd.extrude(amount=thickness_mm)
    return disc.part
