"""Headless 3D preview renderer for cloud environments and documentation."""

from __future__ import annotations

from pathlib import Path
from tempfile import TemporaryDirectory

import build123d as bd
import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from actuators.models.base import ActuatorAssembly


def _part_to_trimesh(solid: bd.Shape, tmp_dir: Path, name: str) -> trimesh.Trimesh:
    stl_file = tmp_dir / f"{name}.stl"
    bd.export_stl(solid, str(stl_file), tolerance=0.12, angular_tolerance=0.25)
    mesh = trimesh.load(str(stl_file), force="mesh")
    if not isinstance(mesh, trimesh.Trimesh):
        raise ValueError(f"Failed to tessellate {name}")
    return mesh


def _shade_faces(mesh: trimesh.Trimesh, hex_color: str, light_dir: np.ndarray) -> np.ndarray:
    base = np.array(to_rgb(hex_color), dtype=float)
    normals = mesh.face_normals
    dots = np.clip(normals @ light_dir, -1.0, 1.0)
    # Soft studio lighting: ambient 0.44 + diffuse 0.56
    intensity = 0.44 + 0.56 * np.clip(0.5 * (dots + 1.0), 0.0, 1.0)
    rgba = np.ones((len(normals), 4), dtype=float)
    rgba[:, :3] = np.clip(base[None, :] * intensity[:, None], 0.0, 1.0)
    return rgba


def _plot_meshes_3d(
    ax: plt.Axes,
    items: list[tuple[trimesh.Trimesh, str]],
    elev: float,
    azim: float,
    title: str,
) -> None:
    light_dir = np.array([0.45, -0.55, 0.70])
    light_dir /= np.linalg.norm(light_dir)

    all_tris = []
    all_colors = []
    all_verts = []
    for mesh, color in items:
        all_tris.append(mesh.triangles)
        all_colors.append(_shade_faces(mesh, color, light_dir))
        all_verts.append(mesh.vertices)

    # Combine all parts into a single Poly3DCollection so matplotlib depth-sorts
    # every triangle across all parts accurately instead of per-part centroids.
    combined_tris = np.concatenate(all_tris, axis=0)
    combined_colors = np.concatenate(all_colors, axis=0)
    poly = Poly3DCollection(
        combined_tris,
        facecolors=combined_colors,
        linewidths=0.04,
        edgecolors=(0.12, 0.12, 0.12, 0.10),
    )
    ax.add_collection3d(poly)

    pts = np.vstack(all_verts)
    mins = pts.min(axis=0)
    maxs = pts.max(axis=0)
    center = 0.5 * (mins + maxs)
    half_span = 0.54 * float(np.max(maxs - mins))

    ax.set_xlim(center[0] - half_span, center[0] + half_span)
    ax.set_ylim(center[1] - half_span, center[1] + half_span)
    ax.set_zlim(center[2] - half_span, center[2] + half_span)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=11, fontweight="bold", pad=6, color="#1F2937")


def render_assembly_preview(assembly: ActuatorAssembly, output_png: Path) -> Path:
    """Render a side-by-side Assembled + Exploded 3D preview PNG headlessly."""
    output_png.parent.mkdir(parents=True, exist_ok=True)

    assembled_items: list[tuple[trimesh.Trimesh, str]] = []
    exploded_items: list[tuple[trimesh.Trimesh, str]] = []
    legend_entries: list[tuple[str, str, int]] = []

    with TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        z_cursor = 0.0
        gap_mm = 18.0
        for p in assembly.parts:
            legend_entries.append((p.name, p.color, p.quantity))
            part_meshes: list[trimesh.Trimesh] = []
            for inst_idx, loc in enumerate(p.assembled_locations):
                moved = p.solid.moved(loc)
                mesh = _part_to_trimesh(moved, tmp_dir, f"{p.name}_{inst_idx}")
                assembled_items.append((mesh, p.color))
                part_meshes.append(mesh)

            # Stack each part cleanly above the previous part's Z extent with uniform gap
            z_min = min(float(m.bounds[0, 2]) for m in part_meshes)
            z_max = max(float(m.bounds[1, 2]) for m in part_meshes)
            shift_z = z_cursor - z_min
            for m in part_meshes:
                exploded = m.copy()
                exploded.apply_translation([0.0, 0.0, shift_z])
                exploded_items.append((exploded, p.color))
            z_cursor += (z_max - z_min) + gap_mm

    fig = plt.figure(figsize=(12, 5.8), dpi=160, facecolor="#F8FAFC")
    ax1 = fig.add_subplot(1, 2, 1, projection="3d", facecolor="#F8FAFC")
    ax2 = fig.add_subplot(1, 2, 2, projection="3d", facecolor="#F8FAFC")

    _plot_meshes_3d(ax1, assembled_items, elev=40, azim=-40, title="Assembled View")
    _plot_meshes_3d(ax2, exploded_items, elev=24, azim=-46, title="Exploded Stack (Print Parts)")

    fig.suptitle(
        f"{assembly.name}  |  Ratio {assembly.gear_ratio:.1f}:1  |  Profile: {assembly.print_profile.name}",
        fontsize=13,
        fontweight="bold",
        color="#0F172A",
        y=0.97,
    )

    handles = [
        plt.Line2D([0], [0], marker="s", color="w", label=f"{name} (x{qty})", markerfacecolor=col, markersize=9)
        for name, col, qty in legend_entries
    ]
    fig.legend(
        handles=handles,
        loc="lower center",
        ncol=min(5, len(handles)),
        frameon=False,
        fontsize=9,
        bbox_to_anchor=(0.5, 0.02),
    )

    plt.tight_layout(rect=(0, 0.06, 1, 0.93))
    fig.savefig(output_png, dpi=160, facecolor=fig.get_facecolor())
    plt.close(fig)
    return output_png
