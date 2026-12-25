"""Base assembly data structures and CAD/BOM exporters."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import build123d as bd

from actuators.config import PrintProfile


@dataclass
class PrintablePart:
    """A single 3D-printable part in bed-ready orientation plus assembly placements."""

    name: str
    solid: bd.Part
    quantity: int = 1
    recommended_material: str = "PLA+ / PETG / PA-CF"
    color: str = "#4E79A7"
    notes: str = ""
    assembled_locations: list[bd.Location] = field(default_factory=lambda: [bd.Location((0, 0, 0))])

    def bounding_box_mm(self) -> tuple[float, float, float]:
        bb = self.solid.bounding_box()
        return (bb.size.X, bb.size.Y, bb.size.Z)

    def volume_cm3(self) -> float:
        return self.solid.volume / 1000.0


@dataclass(frozen=True)
class BOMItem:
    """Off-the-shelf hardware item required for assembly."""

    item: str
    quantity: int
    spec: str
    notes: str = ""


@dataclass
class ActuatorAssembly:
    """Complete parametric actuator containing print-ready parts, assembly, and metadata."""

    name: str
    actuator_type: str
    gear_ratio: float
    print_profile: PrintProfile
    parts: list[PrintablePart]
    hardware_bom: list[BOMItem]
    specs: dict[str, Any]

    def assembled_compound(self) -> bd.Compound:
        """Build a multi-body build123d Compound in assembled positions."""
        children: list[bd.Shape] = []
        for p in self.parts:
            for idx, loc in enumerate(p.assembled_locations):
                moved = p.solid.moved(loc)
                moved.label = f"{p.name}_{idx + 1}" if len(p.assembled_locations) > 1 else p.name
                moved.color = bd.Color(p.color)
                children.append(moved)
        return bd.Compound(label=self.name, children=children)

    def export(
        self,
        output_dir: Path,
        formats: tuple[str, ...] = ("stl", "step", "3mf"),
        stl_tolerance: float = 0.05,
        stl_angular_tolerance: float = 0.15,
    ) -> dict[str, list[Path]]:
        """Export print-ready parts, full assembly STEP, and BOM files."""
        output_dir.mkdir(parents=True, exist_ok=True)
        parts_dir = output_dir / "parts"
        assembly_dir = output_dir / "assembly"
        parts_dir.mkdir(exist_ok=True)
        assembly_dir.mkdir(exist_ok=True)

        exported: dict[str, list[Path]] = {"parts_stl": [], "parts_step": [], "parts_3mf": [], "assembly": [], "bom": []}

        for p in self.parts:
            if "stl" in formats:
                stl_path = parts_dir / f"{p.name}.stl"
                bd.export_stl(
                    p.solid,
                    str(stl_path),
                    tolerance=stl_tolerance,
                    angular_tolerance=stl_angular_tolerance,
                )
                exported["parts_stl"].append(stl_path)

            if "step" in formats:
                step_path = parts_dir / f"{p.name}.step"
                bd.export_step(p.solid, str(step_path))
                exported["parts_step"].append(step_path)

            if "3mf" in formats:
                threemf_path = parts_dir / f"{p.name}.3mf"
                mesher = bd.Mesher()
                mesher.add_shape(p.solid)
                mesher.write(str(threemf_path))
                exported["parts_3mf"].append(threemf_path)

        # Export full assembled STEP for Fusion 360 / FreeCAD / Onshape / VS Code OCP viewer
        if "step" in formats:
            asm_step = assembly_dir / f"{self.name}_assembly.step"
            bd.export_step(self.assembled_compound(), str(asm_step))
            exported["assembly"].append(asm_step)

        bom_json = output_dir / "bom.json"
        bom_md = output_dir / "BOM.md"
        self._write_bom(bom_json, bom_md)
        exported["bom"].extend([bom_json, bom_md])

        return exported

    def _write_bom(self, json_path: Path, md_path: Path) -> None:
        printed_rows = []
        for p in self.parts:
            dx, dy, dz = p.bounding_box_mm()
            vol = p.volume_cm3()
            # Approximate PLA/PETG mass at ~1.24 g/cm3 * ~0.55 effective fill factor
            est_mass_g = vol * 1.24 * 0.55
            printed_rows.append(
                {
                    "name": p.name,
                    "quantity": p.quantity,
                    "material": p.recommended_material,
                    "bbox_mm": [round(dx, 2), round(dy, 2), round(dz, 2)],
                    "solid_volume_cm3": round(vol, 2),
                    "est_print_mass_g_each": round(est_mass_g, 1),
                    "notes": p.notes,
                }
            )

        payload = {
            "name": self.name,
            "actuator_type": self.actuator_type,
            "gear_ratio": self.gear_ratio,
            "print_profile": self.print_profile.name,
            "specs": self.specs,
            "printed_parts": printed_rows,
            "hardware": [
                {"item": h.item, "quantity": h.quantity, "spec": h.spec, "notes": h.notes}
                for h in self.hardware_bom
            ],
        }
        json_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

        lines = [
            f"# Bill of Materials — `{self.name}`",
            "",
            f"- **Actuator type:** {self.actuator_type}",
            f"- **Reduction ratio:** {self.gear_ratio:.2f}:1",
            f"- **Print profile:** `{self.print_profile.name}` ({self.print_profile.material})",
            f"- **Slicer baseline:** {self.print_profile.layer_height_mm} mm layer height, "
            f"{self.print_profile.wall_loops} walls, {self.print_profile.infill_percent}% infill",
            "",
            "## 3D-Printed Parts",
            "",
            "| Part | Qty | Material | Size (X × Y × Z mm) | Est. Mass (g/ea) | Notes |",
            "|---|---:|---|---|---:|---|",
        ]
        for row in printed_rows:
            bx, by, bz = row["bbox_mm"]
            lines.append(
                f"| `{row['name']}` | {row['quantity']} | {row['material']} | "
                f"{bx:.1f} × {by:.1f} × {bz:.1f} | {row['est_print_mass_g_each']:.1f} | {row['notes']} |"
            )

        lines.extend(
            [
                "",
                "## Off-the-Shelf Hardware",
                "",
                "| Item | Qty | Specification | Notes |",
                "|---|---:|---|---|",
            ]
        )
        for h in self.hardware_bom:
            lines.append(f"| {h.item} | {h.quantity} | {h.spec} | {h.notes} |")
        lines.append("")
        md_path.write_text("\n".join(lines), encoding="utf-8")
