"""Command-line interface for building, verifying, rendering, and viewing actuators."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Callable

from actuators.config import (
    load_cycloidal_config,
    load_dyno_qdd5010_config,
    load_harmonic_config,
    load_planetary_config,
    load_print_profile,
    load_qdd_5010_config,
)
from actuators.models import (
    ActuatorAssembly,
    build_cycloidal_actuator,
    build_dyno_qdd5010_rig,
    build_harmonic_actuator,
    build_planetary_actuator,
    build_qdd_5010_actuator,
)
from actuators.audit import audit_assembly
from actuators.render import render_assembly_preview
from actuators.verify import verify_directory


def _build_by_kind(
    kind: str,
    config_path: Path | None = None,
    profile_override: str | None = None,
) -> ActuatorAssembly:
    profile = load_print_profile(profile_override) if profile_override else None
    builders: dict[str, Callable[[], ActuatorAssembly]] = {
        "planetary": lambda: build_planetary_actuator(load_planetary_config(config_path), profile=profile),
        "cycloidal": lambda: build_cycloidal_actuator(load_cycloidal_config(config_path), profile=profile),
        "harmonic": lambda: build_harmonic_actuator(load_harmonic_config(config_path), profile=profile),
        "qdd5010": lambda: build_qdd_5010_actuator(load_qdd_5010_config(config_path), profile=profile),
        "dyno": lambda: build_dyno_qdd5010_rig(load_dyno_qdd5010_config(config_path), profile=profile),
    }
    if kind not in builders:
        raise ValueError(f"Unknown actuator kind '{kind}'. Choose from: {', '.join(builders)}")
    return builders[kind]()


def _resolve_targets(target: str) -> list[str]:
    if target == "all":
        return ["planetary", "cycloidal", "harmonic", "qdd5010", "dyno"]
    return [target]


def cmd_build(args: argparse.Namespace) -> int:
    targets = _resolve_targets(args.target)
    if args.config and len(targets) > 1:
        print("Error: --config can only be used when building a single actuator target.", file=sys.stderr)
        return 2

    formats = tuple(fmt.strip().lower() for fmt in args.formats.split(",") if fmt.strip())
    out_root = Path(args.out)
    all_ok = True

    for kind in targets:
        print(f"\n==> Building {kind} actuator...")
        assembly = _build_by_kind(kind, config_path=Path(args.config) if args.config else None, profile_override=args.profile)
        target_dir = out_root / assembly.name
        exported = assembly.export(target_dir, formats=formats)

        print(f"    Name:   {assembly.name}")
        print(f"    Ratio:  {assembly.gear_ratio:.2f}:1")
        print(f"    Output: {target_dir}")
        print(f"    Parts:  {len(assembly.parts)} printable files ({', '.join(formats)})")

        if args.render:
            preview_path = Path(args.render_dir) / f"{kind}_preview.png" if args.render_dir else (target_dir / "preview.png")
            render_assembly_preview(assembly, preview_path)
            print(f"    Render: {preview_path}")

        if args.verify:
            if "stl" not in formats:
                print("    Verify skipped (stl not in --formats)")
            else:
                results = verify_directory(target_dir / "parts")
                for r in results:
                    status = "PASS" if r.passed else "FAIL"
                    print(
                        f"    [{status}] {r.part_name}: watertight={r.is_watertight}, "
                        f"vol={r.volume_cm3:.2f} cm^3, bbox={r.bbox_mm} mm, tris={r.triangles}"
                    )
                    if not r.passed:
                        all_ok = False
                        for issue in r.issues:
                            print(f"           - {issue}", file=sys.stderr)

                audit = audit_assembly(assembly, parts_dir=target_dir / "parts")
                c_status = "PASS" if audit.collisions.passed else "FAIL"
                print(
                    f"    [{c_status}] B-Rep Collisions: "
                    f"{len(audit.collisions.unexpected_collisions)} unexpected / "
                    f"{audit.collisions.pairs_checked} pairs checked"
                )
                for col in audit.collisions.unexpected_collisions:
                    print(f"           - COLLISION {col.part_a} x {col.part_b}: {col.volume_mm3:.4f} mm^3", file=sys.stderr)

                max_oh = max((f.overhang_area_mm2 for f in audit.fdm_parts), default=0.0)
                fdm_ok = all(f.passed for f in audit.fdm_parts)
                print(f"    [{'PASS' if fdm_ok else 'FAIL'}] FDM Overhangs (>45 deg): max={max_oh:.3f} mm^2 (< 1.0 mm^2 limit)")
                for f in audit.fdm_parts:
                    if not f.passed:
                        for issue in f.issues:
                            print(f"           - {f.part_name}: {issue}", file=sys.stderr)

                if audit.qdd_hardware is not None:
                    hw = audit.qdd_hardware
                    hw_status = "PASS" if hw.passed else "FAIL"
                    print(
                        f"    [{hw_status}] QDD-5010 Hardware Twin: "
                        f"hw_vs_printed={len(hw.hardware_vs_printed)}, hw_vs_hw={len(hw.hardware_vs_hardware)}, "
                        f"mag_gap={hw.magnet_air_gap_mm:.2f} mm, rub={hw.bearing_outer_race_rub_mm3:.3f} mm^3, "
                        f"wire_blk={hw.wire_drop_blockage_mm3:.3f} mm^3, m25_pilot={hw.m25_pilot_diameter_mm:.2f} mm, "
                        f"max_bolt={hw.max_bom_bolt_length_mm:.0f} mm"
                    )
                    for issue in hw.issues:
                        print(f"           - {issue}", file=sys.stderr)

                if audit.harmonic_audit is not None:
                    ha = audit.harmonic_audit
                    ha_status = "PASS" if ha.passed else "FAIL"
                    print(
                        f"    [{ha_status}] Harmonic 4x625ZZ Rollers: "
                        f"axial_offset={ha.roller_axial_offset_mm:.2f} mm, "
                        f"seat_od={ha.roller_inner_race_seat_od_mm:.2f} mm, "
                        f"carrier_clash={ha.roller_vs_carrier_mm3:.3f} mm^3"
                    )
                    for issue in ha.issues:
                        print(f"           - {issue}", file=sys.stderr)

                if audit.dyno_audit is not None:
                    da = audit.dyno_audit
                    da_status = "PASS" if da.passed else "FAIL"
                    print(
                        f"    [{da_status}] Dyno Rig Hardware Twin: "
                        f"hw_vs_printed={len(da.hardware_vs_printed)}, hw_vs_hw={len(da.hardware_vs_hardware)}, "
                        f"out_mag_gap={da.output_magnet_air_gap_mm:.2f} mm, m25_pilot={da.m25_pilot_diameter_mm:.2f} mm"
                    )
                    for issue in da.issues:
                        print(f"           - {issue}", file=sys.stderr)
                if not audit.passed:
                    all_ok = False
        _ = exported

    return 0 if all_ok else 1


def cmd_info(args: argparse.Namespace) -> int:
    for kind in _resolve_targets(args.target):
        assembly = _build_by_kind(kind, config_path=Path(args.config) if args.config else None, profile_override=args.profile)
        summary = {
            "name": assembly.name,
            "type": assembly.actuator_type,
            "gear_ratio": assembly.gear_ratio,
            "print_profile": assembly.print_profile.name,
            "specs": assembly.specs,
            "parts": [
                {"name": p.name, "qty": p.quantity, "material": p.recommended_material}
                for p in assembly.parts
            ],
        }
        print(json.dumps(summary, indent=2))
    return 0


def cmd_view(args: argparse.Namespace) -> int:
    """Display an actuator interactively in VS Code OCP CAD Viewer on local PC."""
    try:
        from ocp_vscode import show  # type: ignore[import-not-found]
    except ImportError:
        print(
            "ocp-vscode is not installed. On your local PC, install the optional PC extras:\n"
            "  pip install -e '.[pc]'\n"
            "and install the VS Code extension 'bernhard-42.ocp-cad-viewer'.\n"
            "In headless cloud environments, use `actuators build <target> --render` instead.",
            file=sys.stderr,
        )
        return 1

    assembly = _build_by_kind(args.target, config_path=Path(args.config) if args.config else None, profile_override=args.profile)
    show(assembly.assembled_compound())
    print(f"Sent {assembly.name} assembly to OCP CAD Viewer.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="actuators",
        description="Parametric 3D-printed rotary actuators (planetary, cycloidal, harmonic).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_build = sub.add_parser("build", help="Generate STEP/STL/3MF CAD files and BOM")
    p_build.add_argument("target", choices=["planetary", "cycloidal", "harmonic", "qdd5010", "dyno", "all"])
    p_build.add_argument("--config", help="Path to a custom YAML actuator config")
    p_build.add_argument("--profile", help="Override print profile name from configs/print_profiles.yaml")
    p_build.add_argument("--out", default="outputs", help="Output directory (default: outputs)")
    p_build.add_argument("--formats", default="stl,step,3mf", help="Comma-separated formats: stl,step,3mf")
    p_build.add_argument("--render", action="store_true", help="Also render headless PNG preview")
    p_build.add_argument("--render-dir", help="Optional directory to place rendered preview PNGs")
    p_build.add_argument("--verify", action="store_true", help="Verify exported STL meshes for printability")
    p_build.set_defaults(func=cmd_build)

    p_info = sub.add_parser("info", help="Print kinematic specs and part list as JSON")
    p_info.add_argument("target", choices=["planetary", "cycloidal", "harmonic", "qdd5010", "dyno", "all"])
    p_info.add_argument("--config", help="Path to a custom YAML actuator config")
    p_info.add_argument("--profile", help="Override print profile name")
    p_info.set_defaults(func=cmd_info)

    p_view = sub.add_parser("view", help="Preview assembled actuator in local VS Code OCP CAD Viewer")
    p_view.add_argument("target", choices=["planetary", "cycloidal", "harmonic", "qdd5010", "dyno"])
    p_view.add_argument("--config", help="Path to a custom YAML actuator config")
    p_view.add_argument("--profile", help="Override print profile name")
    p_view.set_defaults(func=cmd_view)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
