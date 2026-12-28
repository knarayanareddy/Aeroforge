#!/usr/bin/env python3
"""Independently check an assembly STEP compound against its AssemblySpec.

Contract: docs/ASSEMBLY_CONTRACTS.md (assembly layer v1). This adapter re-imports
``assembly.step`` from --out and measures it. It never imports the builder and
does not read ``assembly-meta.json`` or ``bill-of-materials.json``.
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
    MAX_INSTANCES,
    SpecError,
    deep_copy,
    expected_totals,
    validate_spec,
)

ADAPTER = "assembly_check"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
QA_SCHEMA = "loop.assembly-qa.v1"
QA_FILE = "assembly-qa.json"
VOLUME_REL_TOL = 0.005
SCALE_MIN = 0.98
SCALE_MAX = 1.002
CHECK_NAMES = (
    "valid_solids",
    "solid_count_match",
    "bounds_within_envelope",
    "scale_match",
    "volume_match",
    "mass_budget",
    "materials_resolved",
    "subsystems_present",
    "instance_budget",
)


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


class EngineUnavailable(RuntimeError):
    """CadQuery/OpenCascade cannot be loaded."""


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


def _clean(value: float, digits: int = 12) -> float:
    rounded = round(float(value), digits)
    return 0.0 if abs(rounded) < 1e-15 else rounded


def _empty_measured() -> dict[str, Any]:
    return {
        "solid_count": 0,
        "valid_solids": 0,
        "volume_m3": 0.0,
        "surface_area_m2": 0.0,
        "bounds_m": {"x": [0.0, 0.0], "y": [0.0, 0.0], "z": [0.0, 0.0]},
        "extents_m": {"length": 0.0, "width": 0.0, "height": 0.0},
        "scale_ratio": {"length": 0.0, "width": 0.0, "height": 0.0},
    }


def _empty_qa(spec: dict[str, Any], totals: dict[str, Any]) -> dict[str, Any]:
    return {
        "schema": QA_SCHEMA,
        "passed": False,
        "checks": {name: False for name in CHECK_NAMES},
        "expected": {
            "instance_count": totals["instance_count"],
            "component_types": totals["component_types"],
            "volume_m3": _clean(totals["volume_m3"], 15),
            "mass_kg": _clean(totals["mass_kg"], 12),
            "mass_budget_kg": spec["mass_budget_kg"],
            "subsystems": totals["subsystems"],
            "envelope_m": spec["envelope_m"],
        },
        "measured": _empty_measured(),
        "errors": [],
    }


def _check_spec(spec: dict[str, Any], totals: dict[str, Any], qa: dict[str, Any]) -> None:
    """Check the spec-derived properties. Geometry checks are added later."""
    checks = qa["checks"]
    errors: list[str] = qa["errors"]
    checks["mass_budget"] = bool(totals["mass_kg"] <= spec["mass_budget_kg"] + 1e-9)
    if not checks["mass_budget"]:
        errors.append(
            f"BOM mass {totals['mass_kg']:.6g} kg exceeds mass budget {spec['mass_budget_kg']:.6g} kg"
        )
    resolved = all(
        comp["material_id"] in MATERIALS and MATERIALS[comp["material_id"]]["density_kg_m3"] > 0.0
        for comp in spec["components"]
    )
    checks["materials_resolved"] = bool(resolved)
    if not resolved:
        errors.append("one or more components use a material that cannot be resolved")
    checks["subsystems_present"] = not totals["missing_subsystems"]
    if not checks["subsystems_present"]:
        errors.append(f"missing required subsystems: {', '.join(totals['missing_subsystems'])}")
    min_instances = int(totals["min_instances"])
    checks["instance_budget"] = bool(min_instances <= totals["instance_count"] <= MAX_INSTANCES)
    if not checks["instance_budget"]:
        errors.append(
            f"instance count {totals['instance_count']} is outside {min_instances}..{MAX_INSTANCES}"
        )


def check_assembly(spec: dict[str, Any], step_path: Path) -> dict[str, Any]:
    """Re-import STEP and return the complete loop.assembly-qa.v1 record."""
    totals = expected_totals(spec)
    qa = _empty_qa(spec, totals)
    checks = qa["checks"]
    errors: list[str] = qa["errors"]
    expected = qa["expected"]
    measured = qa["measured"]
    envelope = spec["envelope_m"]
    L, W, H = envelope["length"], envelope["width"], envelope["height"]

    _check_spec(spec, totals, qa)

    if not step_path.is_file() or step_path.is_symlink():
        errors.append("assembly.step is missing or is not a regular file")
        return qa

    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001
        raise EngineUnavailable(f"cannot import cadquery: {exc}") from exc

    try:
        workplane = cq.importers.importStep(str(step_path))
        shape = workplane.val()
        solids = workplane.solids().vals()
    except Exception as exc:  # noqa: BLE001 - malformed STEP is a QA failure
        errors.append(f"STEP import failed: {type(exc).__name__}: {exc}")
        return qa

    measured["solid_count"] = len(solids)
    valid_count = 0
    for solid in solids:
        try:
            if bool(solid.isValid()):
                valid_count += 1
        except Exception:  # noqa: BLE001 - an invalid solid is a failed check, not a crash
            pass
    measured["valid_solids"] = valid_count
    checks["valid_solids"] = bool(len(solids) > 0 and valid_count == len(solids))
    if not checks["valid_solids"]:
        errors.append(f"valid solids: {valid_count} of {len(solids)} solids are valid")

    checks["solid_count_match"] = len(solids) == totals["instance_count"]
    if not checks["solid_count_match"]:
        errors.append(
            f"solid count mismatch: measured {len(solids)}, expected {totals['instance_count']}"
        )

    if not solids or not shape.isValid():
        errors.append("assembly.step does not contain a valid solid assembly")
        return qa

    try:
        volume_mm3 = math.fsum(float(solid.Volume()) for solid in solids)
        area_mm2 = math.fsum(float(solid.Area()) for solid in solids)
        bbox = shape.BoundingBox()
        bounds_m = {
            "x": [_clean(bbox.xmin / 1000.0), _clean(bbox.xmax / 1000.0)],
            "y": [_clean(bbox.ymin / 1000.0), _clean(bbox.ymax / 1000.0)],
            "z": [_clean(bbox.zmin / 1000.0), _clean(bbox.zmax / 1000.0)],
        }
    except Exception as exc:  # noqa: BLE001
        errors.append(f"could not measure STEP assembly: {type(exc).__name__}: {exc}")
        return qa

    if not (math.isfinite(volume_mm3) and volume_mm3 > 0.0):
        errors.append("measured volume is not positive and finite")
        return qa
    if not (math.isfinite(area_mm2) and area_mm2 > 0.0):
        errors.append("measured surface area is not positive and finite")
        return qa

    volume_m3 = volume_mm3 * 1e-9
    measured["volume_m3"] = _clean(volume_m3, 15)
    measured["surface_area_m2"] = _clean(area_mm2 * 1e-6, 12)
    measured["bounds_m"] = bounds_m
    extents = {
        "length": _clean(bounds_m["x"][1] - bounds_m["x"][0]),
        "width": _clean(bounds_m["y"][1] - bounds_m["y"][0]),
        "height": _clean(bounds_m["z"][1] - bounds_m["z"][0]),
    }
    scale_ratio = {
        "length": _clean(extents["length"] / L, 9),
        "width": _clean(extents["width"] / W, 9),
        "height": _clean(extents["height"] / H, 9),
    }
    measured["extents_m"] = extents
    measured["scale_ratio"] = scale_ratio

    tolerance = max(0.005, 0.001 * max(L, W, H))
    within = (
        bounds_m["x"][0] >= -tolerance
        and bounds_m["x"][1] <= L + tolerance
        and bounds_m["y"][0] >= -W / 2.0 - tolerance
        and bounds_m["y"][1] <= W / 2.0 + tolerance
        and bounds_m["z"][0] >= -tolerance
        and bounds_m["z"][1] <= H + tolerance
    )
    checks["bounds_within_envelope"] = bool(within)
    if not within:
        errors.append(
            f"bounds {bounds_m} fall outside the envelope x:[0,{L}], y:[-{W / 2.0},{W / 2.0}], z:[0,{H}] "
            f"with tolerance {tolerance:.6g} m"
        )

    scale_ok = all(
        math.isfinite(ratio) and (SCALE_MIN - 1e-9) <= ratio <= (SCALE_MAX + 1e-9)
        for ratio in scale_ratio.values()
    )
    checks["scale_match"] = bool(scale_ok)
    if not scale_ok:
        errors.append(
            "scale mismatch: measured extent / envelope must be in "
            f"[{SCALE_MIN}, {SCALE_MAX}], got {scale_ratio}"
        )

    volume_error = abs(volume_m3 - totals["volume_m3"]) / max(abs(totals["volume_m3"]), 1e-12)
    checks["volume_match"] = bool(math.isfinite(volume_error) and volume_error <= VOLUME_REL_TOL)
    if not checks["volume_match"]:
        errors.append(
            f"volume mismatch: measured {volume_m3:.12g} m^3 vs expected {totals['volume_m3']:.12g} m^3 "
            f"(relative error {volume_error:.6g}, limit {VOLUME_REL_TOL})"
        )

    qa["passed"] = all(bool(value) for value in checks.values()) and not errors
    return qa


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Independently check an assembly STEP compound")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Job directory containing assembly.step and outputs")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"assembly_check: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    qa_path = out_dir / QA_FILE
    try:
        if qa_path.is_file() or qa_path.is_symlink():
            qa_path.unlink()
    except OSError as exc:
        print(f"assembly_check: cannot clean output: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        engine = {"name": "cadquery", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"assembly_check: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"assembly_check: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_assembly_spec", str(exc)))
        return 0

    step_path = out_dir / "assembly.step"
    try:
        qa = check_assembly(deep_copy(spec), step_path)
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"assembly_check: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - turn unexpected engine failures into a failed QA record
        totals = expected_totals(spec)
        qa = _empty_qa(spec, totals)
        try:
            _check_spec(spec, totals, qa)
        except Exception:  # noqa: BLE001 - keep the original QA failure reportable
            pass
        qa["errors"].append(f"QA internal error: {type(exc).__name__}: {exc}")

    try:
        _write_json(qa_path, qa)
        artifacts = [_artifact(out_dir, QA_FILE, "application/json")]
        failed_checks = sorted(name for name, value in qa["checks"].items() if not value)
        summary = {
            "qa_passed": qa["passed"],
            "failed_checks": failed_checks,
            "instance_count": qa["expected"]["instance_count"],
            "solid_count": qa["measured"]["solid_count"],
            "volume_m3": qa["measured"]["volume_m3"],
            "mass_kg": qa["expected"]["mass_kg"],
            "bounds_m": qa["measured"]["bounds_m"],
            "extents_m": qa["measured"]["extents_m"],
            "scale_ratio": qa["measured"]["scale_ratio"],
        }
        if qa["passed"]:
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
            message = "QA failed: " + (", ".join(failed_checks) if failed_checks else "unknown")
            if qa["errors"]:
                message += "; " + "; ".join(str(item) for item in qa["errors"][:3])
            result = _failed_result(
                request_id, engine, "assembly_qa_failed", message, artifacts=artifacts, summary=summary
            )
        _write_result(out_dir, result)
        return 0
    except OSError as exc:
        print(f"assembly_check: cannot write result: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
