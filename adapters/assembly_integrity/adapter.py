#!/usr/bin/env python3
"""Independent mass-properties and hierarchy check for an assembly STEP.

Reads ``assembly.step`` from --out and the AssemblySpec from the request. It
never imports ``assembly_build`` and never reads build metadata or the BOM.
The contract is ``docs/ASSEMBLY_PHASE2.md`` section 3.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from typing import Any

from spec_contract import (
    MATERIALS,
    SpecError,
    deep_copy,
    expected_totals,
    unit_volume_m3,
    validate_spec,
)

ADAPTER = "assembly_integrity"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
INTEGRITY_SCHEMA = "loop.assembly-integrity.v1"
INTEGRITY_FILE = "assembly-integrity.json"
VOLUME_REL_TOL = 0.005
MASS_REL_TOL = 0.005
COG_TOL_M = 1e-6
CHECK_NAMES = (
    "mapped_solids",
    "mass_match",
    "cog_inside_envelope",
    "inertia_positive",
    "hierarchy_valid",
)


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


class EngineUnavailable(RuntimeError):
    """CadQuery/OpenCascade cannot be loaded."""


def _clean(value: float, digits: int = 12) -> float:
    rounded = round(float(value), digits)
    return 0.0 if abs(rounded) < 1e-15 else rounded


def _write_json(path: Path, obj: Any) -> None:
    text = json.dumps(obj, indent=2, sort_keys=True, allow_nan=False) + "\n"
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _artifact(out_dir: Path, relative: str, media_type: str) -> dict[str, Any]:
    target = (out_dir / relative).resolve()
    root = out_dir.resolve()
    if root not in target.parents:
        raise RuntimeError(f"artifact path escapes output directory: {relative}")
    if not target.is_file() or target.is_symlink():
        raise RuntimeError(f"artifact is missing or not a regular file: {relative}")
    data = target.read_bytes()
    return {
        "path": relative,
        "media_type": media_type,
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


def _engine() -> dict[str, str]:
    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001 - keep the failure explicit
        raise EngineUnavailable(f"cannot import cadquery: {exc}") from exc
    return {"name": "cadquery", "version": str(getattr(cq, "__version__", "unknown"))}


def _failed_result(
    request_id: str,
    engine: dict[str, str],
    code: str,
    message: str,
    artifacts: list[dict[str, Any]] | None = None,
    summary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": engine,
        "summary": summary or {},
        "artifacts": artifacts or [],
        "error": {"code": code, "message": message},
    }


def _write_result(out_dir: Path, result: dict[str, Any]) -> None:
    _write_json(out_dir / "result.json", result)


def _load_envelope(request_path: Path) -> tuple[dict[str, Any], str]:
    try:
        raw = json.loads(request_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise EnvelopeError(f"cannot read request JSON: {exc}") from exc
    if not isinstance(raw, dict):
        raise EnvelopeError("request must be a JSON object")
    expected = {"schema", "request_id", "adapter", "input"}
    missing = sorted(expected - set(raw))
    extra = sorted(set(raw) - expected)
    if missing:
        raise EnvelopeError(f"request is missing keys: {', '.join(missing)}")
    if extra:
        raise EnvelopeError(f"request has unexpected keys: {', '.join(extra)}")
    if raw.get("schema") != REQUEST_SCHEMA:
        raise EnvelopeError(f"request.schema must be {REQUEST_SCHEMA!r}")
    if raw.get("adapter") != ADAPTER:
        raise EnvelopeError(f"request.adapter must be {ADAPTER!r}")
    request_id = raw.get("request_id")
    if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
        raise EnvelopeError("request.request_id must be a non-empty string")
    payload = raw.get("input")
    if not isinstance(payload, dict):
        raise EnvelopeError("request.input must be a JSON object")
    unknown = sorted(set(payload) - {"assembly_spec"})
    if unknown:
        raise EnvelopeError(f"request.input has unknown fields: {', '.join(unknown)}")
    if "assembly_spec" not in payload:
        raise EnvelopeError("request.input.assembly_spec is required")
    return raw, request_id


def hierarchy_summary(components: list[dict[str, Any]]) -> dict[str, Any]:
    """Return roots, parent links, max depth and one-root-per-subsystem map.

    Basic reference, subsystem, and cycle checks have already run in
    validate_spec. This function checks the benchmark rule: exactly one root
    per subsystem, with all other components parented inside that subsystem.
    """
    by_id = {comp["id"]: comp for comp in components}
    roots_by_subsystem: dict[str, list[str]] = {}
    roots: list[str] = []
    parent_links = 0
    for comp in components:
        roots_by_subsystem.setdefault(comp["subsystem"], [])
        if comp["parent"] is None:
            roots.append(comp["id"])
            roots_by_subsystem[comp["subsystem"]].append(comp["id"])
        else:
            parent_links += 1

    depth_memo: dict[str, int] = {}

    def depth(cid: str) -> int:
        if cid in depth_memo:
            return depth_memo[cid]
        parent = by_id[cid]["parent"]
        value = 0 if parent is None else 1 + depth(parent)
        depth_memo[cid] = value
        return value

    max_depth = max(depth(cid) for cid in by_id)
    roots_per_subsystem: dict[str, str] = {}
    exactly_one = True
    for subsystem in sorted(roots_by_subsystem):
        items = sorted(roots_by_subsystem[subsystem])
        if len(items) == 1:
            roots_per_subsystem[subsystem] = items[0]
        elif not items:
            exactly_one = False
            roots_per_subsystem[subsystem] = "MISSING"
        else:
            exactly_one = False
            roots_per_subsystem[subsystem] = "MULTIPLE:" + ",".join(items)
    return {
        "roots": sorted(roots),
        "parent_links": parent_links,
        "max_depth": max_depth,
        "roots_per_subsystem": roots_per_subsystem,
        "one_root_per_subsystem": exactly_one,
    }


def expanded_instances(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Expand component types in spec order with pattern counts."""
    instances: list[dict[str, Any]] = []
    for comp in spec["components"]:
        unit_volume = unit_volume_m3(comp["kind"], comp["parameters"])
        density = MATERIALS[comp["material_id"]]["density_kg_m3"]
        for index in range(int(comp["pattern"]["count"])):
            instances.append(
                {
                    "id": comp["id"],
                    "index": index,
                    "volume_m3": unit_volume,
                    "density_kg_m3": density,
                }
            )
    return instances


def _empty_record(
    spec: dict[str, Any], totals: dict[str, Any], hierarchy: dict[str, Any]
) -> dict[str, Any]:
    return {
        "schema": INTEGRITY_SCHEMA,
        "passed": False,
        "checks": {name: False for name in CHECK_NAMES},
        "expected": {
            "instance_count": totals["instance_count"],
            "mass_kg": _clean(totals["mass_kg"]),
            "envelope_m": spec["envelope_m"],
            "one_root_per_subsystem": True,
        },
        "measured": {
            "solid_count": 0,
            "mapped_count": 0,
            "mass_kg": 0.0,
            "center_of_mass_m": [0.0, 0.0, 0.0],
            "inertia_kg_m2": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            "principal_moments_kg_m2": [0.0, 0.0, 0.0],
            "envelope_margins_m": {
                "x_min": 0.0,
                "x_max": 0.0,
                "y_min": 0.0,
                "y_max": 0.0,
                "z_min": 0.0,
                "z_max": 0.0,
            },
        },
        "hierarchy": {
            "roots": hierarchy["roots"],
            "parent_links": hierarchy["parent_links"],
            "max_depth": hierarchy["max_depth"],
            "roots_per_subsystem": hierarchy["roots_per_subsystem"],
        },
        "errors": [],
    }


def _volume_properties(solid: Any, density: float) -> tuple[float, list[float], list[list[float]]]:
    """Return (mass kg, centre m, inertia tensor about centre kg m^2)."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.wrapped, props)
    volume_mm3 = float(props.Mass())
    if not (math.isfinite(volume_mm3) and volume_mm3 > 0.0):
        raise ValueError(f"non-positive or non-finite solid volume {volume_mm3!r} mm^3")
    volume_m3 = volume_mm3 * 1e-9
    centre = props.CentreOfMass()
    centre_m = [float(centre.X()) * 1e-3, float(centre.Y()) * 1e-3, float(centre.Z()) * 1e-3]
    if not all(math.isfinite(value) for value in centre_m):
        raise ValueError("solid centre of mass is not finite")
    matrix = props.MatrixOfInertia()
    inertia = [
        [float(matrix.Value(row, col)) * 1e-15 * density for col in range(1, 4)]
        for row in range(1, 4)
    ]
    for row in inertia:
        if not all(math.isfinite(value) for value in row):
            raise ValueError("solid inertia tensor is not finite")
    return volume_m3 * density, centre_m, inertia


def check_integrity(spec: dict[str, Any], step_path: Path) -> dict[str, Any]:
    """Re-import STEP and return the complete loop.assembly-integrity.v1 record."""
    totals = expected_totals(spec)
    hierarchy = hierarchy_summary(spec["components"])
    record = _empty_record(spec, totals, hierarchy)
    checks = record["checks"]
    errors: list[str] = record["errors"]
    expected = record["expected"]
    measured = record["measured"]
    envelope = spec["envelope_m"]
    length, width, height = envelope["length"], envelope["width"], envelope["height"]

    checks["hierarchy_valid"] = bool(hierarchy["one_root_per_subsystem"])
    if not hierarchy["one_root_per_subsystem"]:
        errors.append(
            "hierarchy must have exactly one root per subsystem; got "
            f"{hierarchy['roots_per_subsystem']}"
        )

    if not step_path.is_file() or step_path.is_symlink():
        errors.append("assembly.step is missing or is not a regular file")
        return record

    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001
        raise EngineUnavailable(f"cannot import cadquery: {exc}") from exc

    try:
        workplane = cq.importers.importStep(str(step_path))
        solids = workplane.solids().vals()
    except Exception as exc:  # noqa: BLE001 - malformed STEP is a failed check
        errors.append(f"STEP import failed: {type(exc).__name__}: {exc}")
        return record

    instances = expanded_instances(spec)
    measured["solid_count"] = len(solids)
    if len(solids) != len(instances):
        errors.append(
            f"solid count mismatch: imported {len(solids)} solids, expected "
            f"{len(instances)} expanded instances in spec order"
        )

    rows: list[tuple[float, list[float], list[list[float]]]] = []
    mapped_ok = len(solids) == len(instances)
    worst_volume_error = 0.0
    mapping_error_count = 0
    for index, (solid, instance) in enumerate(zip(solids, instances)):
        try:
            mass, centre, inertia = _volume_properties(solid, instance["density_kg_m3"])
        except Exception as exc:  # noqa: BLE001 - bad solid is a failed mapping, not a crash
            mapped_ok = False
            mapping_error_count += 1
            if mapping_error_count <= 5:
                errors.append(f"solid {index} ({instance['id']}#{instance['index']}): {exc}")
            continue
        measured_volume = mass / instance["density_kg_m3"] if instance["density_kg_m3"] > 0 else 0.0
        relative_error = abs(measured_volume - instance["volume_m3"]) / max(
            instance["volume_m3"], 1e-12
        )
        worst_volume_error = max(worst_volume_error, relative_error)
        if not (math.isfinite(relative_error) and relative_error <= VOLUME_REL_TOL):
            mapped_ok = False
            mapping_error_count += 1
            if mapping_error_count <= 5:
                errors.append(
                    f"solid {index} ({instance['id']}#{instance['index']}): volume "
                    f"{measured_volume:.12g} m^3 vs expected {instance['volume_m3']:.12g} m^3 "
                    f"(relative error {relative_error:.6g}, limit {VOLUME_REL_TOL})"
                )
            continue
        rows.append((mass, centre, inertia))

    if not rows:
        if not errors:
            errors.append("no valid mapped solids; mass properties cannot be computed")
        return record

    measured["mapped_count"] = len(rows)
    checks["mapped_solids"] = bool(mapped_ok and len(rows) == len(instances) and len(rows) > 0)
    if not checks["mapped_solids"] and mapping_error_count > 5:
        errors.append(f"{mapping_error_count} total solids failed mapping checks")

    total_mass = math.fsum(row[0] for row in rows)
    if not (math.isfinite(total_mass) and total_mass > 0.0):
        errors.append("assembled mass is not positive and finite")
        return record
    measured["mass_kg"] = _clean(total_mass, 12)

    mass_error = abs(total_mass - totals["mass_kg"]) / max(abs(totals["mass_kg"]), 1e-12)
    checks["mass_match"] = bool(math.isfinite(mass_error) and mass_error <= MASS_REL_TOL)
    if not checks["mass_match"]:
        errors.append(
            f"mass mismatch: measured {total_mass:.9g} kg vs analytic BOM "
            f"{totals['mass_kg']:.9g} kg (relative error {mass_error:.6g}, limit {MASS_REL_TOL})"
        )

    cog = [
        math.fsum(row[0] * row[1][axis] for row in rows) / total_mass for axis in range(3)
    ]
    measured["center_of_mass_m"] = [_clean(value, 12) for value in cog]
    margins = {
        "x_min": _clean(cog[0]),
        "x_max": _clean(length - cog[0]),
        "y_min": _clean(cog[1] + width / 2.0),
        "y_max": _clean(width / 2.0 - cog[1]),
        "z_min": _clean(cog[2]),
        "z_max": _clean(height - cog[2]),
    }
    measured["envelope_margins_m"] = margins
    cog_ok = bool(
        all(math.isfinite(value) for value in cog)
        and 0.0 - COG_TOL_M <= cog[0] <= length + COG_TOL_M
        and -width / 2.0 - COG_TOL_M <= cog[1] <= width / 2.0 + COG_TOL_M
        and 0.0 - COG_TOL_M <= cog[2] <= height + COG_TOL_M
    )
    checks["cog_inside_envelope"] = cog_ok
    if not cog_ok:
        errors.append(
            f"centre of mass {measured['center_of_mass_m']} m is outside envelope "
            f"x:[0,{length}], y:[-{width / 2.0},{width / 2.0}], z:[0,{height}]"
        )

    inertia = [[0.0, 0.0, 0.0] for _ in range(3)]
    for mass, centre, local_inertia in rows:
        rx, ry, rz = (centre[axis] - cog[axis] for axis in range(3))
        r = [rx, ry, rz]
        r2 = rx * rx + ry * ry + rz * rz
        for a in range(3):
            for b in range(3):
                inertia[a][b] += local_inertia[a][b] + mass * (
                    (r2 if a == b else 0.0) - r[a] * r[b]
                )

    symmetric = [[0.5 * (inertia[a][b] + inertia[b][a]) for b in range(3)] for a in range(3)]
    max_abs = max(abs(symmetric[a][b]) for a in range(3) for b in range(3))
    asymmetry = max(abs(inertia[a][b] - inertia[b][a]) for a in range(3) for b in range(3))
    symmetry_ok = math.isfinite(asymmetry) and asymmetry <= 1e-9 * max(1.0, max_abs)
    try:
        import numpy as np

        eigenvalues = sorted(float(value) for value in np.linalg.eigvalsh(np.array(symmetric)))
    except Exception as exc:  # noqa: BLE001
        eigenvalues = []
        errors.append(f"principal inertia computation failed: {type(exc).__name__}: {exc}")
    positive = bool(
        len(eigenvalues) == 3
        and all(math.isfinite(value) and value > 0.0 for value in eigenvalues)
    )
    checks["inertia_positive"] = bool(symmetry_ok and positive)
    if not symmetry_ok:
        errors.append(f"inertia tensor is not symmetric within tolerance: max asymmetry {asymmetry:.6g}")
    if not positive:
        errors.append(f"principal moments must be finite and positive, got {eigenvalues}")
    measured["inertia_kg_m2"] = [[_clean(value, 12) for value in row] for row in inertia]
    measured["principal_moments_kg_m2"] = [_clean(value, 12) for value in eigenvalues]

    record["errors"] = errors
    record["passed"] = bool(all(checks.values()) and not errors)
    return record


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check assembly mass properties and hierarchy")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Job directory containing assembly.step and outputs")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"assembly_integrity: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    record_path = out_dir / INTEGRITY_FILE
    try:
        if record_path.is_file() or record_path.is_symlink():
            record_path.unlink()
    except OSError as exc:
        print(f"assembly_integrity: cannot clean output: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        engine = {"name": "cadquery", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"assembly_integrity: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(
            out_dir,
            _failed_result(
                request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)
            ),
        )
        print(f"assembly_integrity: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_assembly_spec", str(exc)))
        return 0

    step_path = out_dir / "assembly.step"
    try:
        record = check_integrity(deep_copy(spec), step_path)
    except EngineUnavailable as exc:
        _write_result(
            out_dir,
            _failed_result(
                request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)
            ),
        )
        print(f"assembly_integrity: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - unexpected engine failure becomes a failed record
        totals = expected_totals(spec)
        hierarchy = hierarchy_summary(spec["components"])
        record = _empty_record(spec, totals, hierarchy)
        record["checks"]["hierarchy_valid"] = bool(hierarchy["one_root_per_subsystem"])
        record["errors"].append(f"integrity internal error: {type(exc).__name__}: {exc}")

    try:
        _write_json(record_path, record)
        artifacts = [_artifact(out_dir, INTEGRITY_FILE, "application/json")]
        failed_checks = sorted(name for name, value in record["checks"].items() if not value)
        measured = record["measured"]
        summary = {
            "integrity_passed": record["passed"],
            "failed_checks": failed_checks,
            "solid_count": measured["solid_count"],
            "mapped_count": measured["mapped_count"],
            "mass_kg": measured["mass_kg"],
            "center_of_mass_m": measured["center_of_mass_m"],
            "principal_moments_kg_m2": measured["principal_moments_kg_m2"],
            "hierarchy": record["hierarchy"],
        }
        if record["passed"]:
            result = {
                "schema": RESULT_SCHEMA,
                "request_id": request_id,
                "adapter": ADAPTER,
                "status": "passed",
                "engine": engine,
                "summary": summary,
                "artifacts": artifacts,
                "error": None,
            }
        else:
            message = "integrity failed: " + (
                ", ".join(failed_checks) if failed_checks else "unknown"
            )
            if record["errors"]:
                message += "; " + "; ".join(str(item) for item in record["errors"][:3])
            result = _failed_result(
                request_id,
                engine,
                "assembly_integrity_failed",
                message,
                artifacts=artifacts,
                summary=summary,
            )
        _write_result(out_dir, result)
        return 0
    except OSError as exc:
        print(f"assembly_integrity: cannot write result: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
