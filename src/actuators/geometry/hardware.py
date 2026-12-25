"""Reusable 3D-printable mechanical features (D-shafts, NEMA17 mounts, bolt circles)."""

from __future__ import annotations

import math

import build123d as bd


def make_d_shaft_cutout(
    shaft_diameter_mm: float,
    flat_width_mm: float,
    length_mm: float,
    clearance_mm: float = 0.15,
) -> bd.Part:
    """Create a D-shaft bore cutout centered on the Z axis spanning [-1, length_mm + 1].

    `flat_width_mm` is the distance from the circular side to the flat face
    (e.g. 4.5 mm on a standard 5.0 mm NEMA 17 D-shaft).
    """
    r = 0.5 * (shaft_diameter_mm + clearance_mm)
    # Distance from shaft center to flat face along +X
    flat_offset = (flat_width_mm + 0.5 * clearance_mm) - r
    if flat_offset <= 0 or flat_offset >= r:
        # Fall back to round bore if flat_width doesn't clip the circle
        return bd.Cylinder(radius=r, height=length_mm + 2.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).move(
            bd.Location((0, 0, -1.0))
        )

    with bd.BuildPart() as bore:
        with bd.BuildSketch(bd.Plane.XY):
            bd.Circle(radius=r)
            # Remove the flat chord on +X so the D-key stays solid in the hub
            cut_w = r - flat_offset + 1.0
            with bd.Locations((flat_offset + 0.5 * cut_w, 0)):
                bd.Rectangle(cut_w, 2.5 * r, mode=bd.Mode.SUBTRACT)
        bd.extrude(amount=length_mm + 2.0)
    return bore.part.move(bd.Location((0, 0, -1.0)))


def bolt_circle_positions(
    diameter_mm: float,
    count: int,
    start_angle_deg: float = 0.0,
) -> list[tuple[float, float]]:
    """Return (x, y) coordinates evenly spaced on a bolt circle."""
    r = 0.5 * diameter_mm
    positions: list[tuple[float, float]] = []
    for i in range(count):
        ang = math.radians(start_angle_deg) + 2.0 * math.pi * i / count
        positions.append((r * math.cos(ang), r * math.sin(ang)))
    return positions


def nema_mount_positions(bolt_spacing_mm: float = 31.0) -> list[tuple[float, float]]:
    """Return the 4 corner hole positions for a square NEMA stepper pattern (31 mm for NEMA 17)."""
    h = 0.5 * bolt_spacing_mm
    return [(-h, -h), (h, -h), (h, h), (-h, h)]
