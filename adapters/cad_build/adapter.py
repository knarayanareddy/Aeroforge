#!/usr/bin/env python3
"""Build a `mounting_plate` STEP model from a loop DesignSpec.

Contract: docs/CONTRACTS.md (adapter protocol v1). Output is written only into
the directory passed with --out. The builder never approves its own geometry;
adapters/cad_check does the independent STEP re-import.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
from typing import Any

ADAPTER = "cad_build"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
DESIGN_SCHEMA = "loop.design-spec.v1"
BUILD_META_SCHEMA = "loop.build-meta.v1"
FAMILY = "mounting_plate"
MATERIAL_ID = "steel_1018_nominal"
DENSITY_KG_M3 = 7850.0
MAX_DIM_MM = 10_000.0
EPS = 1e-9


class DesignError(ValueError):
    """The request is well formed, but the design spec is not valid."""


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


class EngineUnavailable(RuntimeError):
    """CadQuery/OpenCascade cannot be loaded."""


@dataclass(frozen=True)
class Plate:
    length_mm: float
    width_mm: float
    thickness_mm: float
    corner_radius_mm: float
    hole_diameter_mm: float
    hole_inset_mm: float
    hole_count: int

    @property
    def centers_mm(self) -> list[tuple[float, float]]:
        e = self.hole_inset_mm
        return [
            (e, e),
            (self.length_mm - e, e),
            (self.length_mm - e, self.width_mm - e),
            (e, self.width_mm - e),
        ]

    @property
    def expected_volume_mm3(self) -> float:
        area = self.length_mm * self.width_mm - (4.0 - math.pi) * self.corner_radius_mm ** 2
        hole_area = self.hole_count * math.pi * (self.hole_diameter_mm / 2.0) ** 2
        return (area - hole_area) * self.thickness_mm

    @property
    def expected_volume_m3(self) -> float:
        return self.expected_volume_mm3 * 1e-9

    @property
    def expected_mass_kg(self) -> float:
        return self.expected_volume_m3 * DENSITY_KG_M3

    @property
    def expected_bounds_mm(self) -> dict[str, list[float]]:
        return {
            "x": [0.0, self.length_mm],
            "y": [0.0, self.width_mm],
            "z": [0.0, self.thickness_mm],
        }


def _number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DesignError(f"{name} must be a finite number")
    result = float(value)
    if not math.isfinite(result):
        raise DesignError(f"{name} must be a finite number")
    return result


def parse_design_spec(spec: Any) -> Plate:
    """Validate a DesignSpec and return dimensions in millimetres."""
    if not isinstance(spec, dict):
        raise DesignError("design_spec must be a JSON object")
    expected_keys = {"schema", "family", "material_id", "parameters"}
    missing = sorted(expected_keys - set(spec))
    extra = sorted(set(spec) - expected_keys)
    if missing:
        raise DesignError(f"design_spec is missing keys: {', '.join(missing)}")
    if extra:
        raise DesignError(f"design_spec has unexpected keys: {', '.join(extra)}")
    if spec["schema"] != DESIGN_SCHEMA:
        raise DesignError(f"design_spec.schema must be {DESIGN_SCHEMA!r}")
    if spec["family"] != FAMILY:
        raise DesignError(f"design_spec.family must be {FAMILY!r}")
    if spec["material_id"] != MATERIAL_ID:
        raise DesignError(f"design_spec.material_id must be {MATERIAL_ID!r}")
    params = spec["parameters"]
    if not isinstance(params, dict):
        raise DesignError("design_spec.parameters must be a JSON object")
    required = {
        "length_m",
        "width_m",
        "thickness_m",
        "corner_radius_m",
        "hole_diameter_m",
        "hole_inset_m",
        "hole_count",
    }
    missing = sorted(required - set(params))
    extra = sorted(set(params) - required)
    if missing:
        raise DesignError(f"parameters is missing keys: {', '.join(missing)}")
    if extra:
        raise DesignError(f"parameters has unexpected keys: {', '.join(extra)}")

    raw_count = params["hole_count"]
    if isinstance(raw_count, bool) or not isinstance(raw_count, (int, float)):
        raise DesignError("hole_count must be the integer 4")
    if isinstance(raw_count, float) and not raw_count.is_integer():
        raise DesignError("hole_count must be the integer 4")
    if int(raw_count) != 4:
        raise DesignError("hole_count must be exactly 4 in v1")

    length = _number(params["length_m"], "length_m") * 1000.0
    width = _number(params["width_m"], "width_m") * 1000.0
    thickness = _number(params["thickness_m"], "thickness_m") * 1000.0
    radius = _number(params["corner_radius_m"], "corner_radius_m") * 1000.0
    diameter = _number(params["hole_diameter_m"], "hole_diameter_m") * 1000.0
    inset = _number(params["hole_inset_m"], "hole_inset_m") * 1000.0

    for name, value in (
        ("length_m", length),
        ("width_m", width),
        ("thickness_m", thickness),
        ("corner_radius_m", radius),
        ("hole_diameter_m", diameter),
        ("hole_inset_m", inset),
    ):
        if not math.isfinite(value) or value > MAX_DIM_MM:
            raise DesignError(f"{name} must be a finite dimension no larger than 10 m")
    if length <= 0.0 or width <= 0.0 or thickness <= 0.0:
        raise DesignError("length_m, width_m, and thickness_m must be greater than zero")
    if diameter <= 0.0:
        raise DesignError("hole_diameter_m must be greater than zero")
    if radius < 0.0:
        raise DesignError("corner_radius_m must be zero or greater")
    if radius > min(length, width) / 2.0 + EPS:
        raise DesignError("corner_radius_m must not exceed half of the smaller plate side")
    if inset <= diameter / 2.0:
        raise DesignError("hole_inset_m must be greater than the hole radius")
    if length - 2.0 * inset <= diameter:
        raise DesignError("the two holes along length_m must not overlap or leave the plate")
    if width - 2.0 * inset <= diameter:
        raise DesignError("the two holes along width_m must not overlap or leave the plate")
    wall_tol = EPS
    if inset - diameter / 2.0 < 1.0 - wall_tol:
        raise DesignError("minimum wall violated: hole edge must be at least 1 mm from the outer edge")
    if length - 2.0 * inset - diameter < 1.0 - wall_tol:
        raise DesignError("minimum wall violated: at least 1 mm is required between holes along length_m")
    if width - 2.0 * inset - diameter < 1.0 - wall_tol:
        raise DesignError("minimum wall violated: at least 1 mm is required between holes along width_m")
    if inset - diameter / 2.0 - radius < 1.0 - wall_tol:
        raise DesignError("minimum wall violated: hole edge must be at least 1 mm clear of the corner fillet")

    return Plate(
        length_mm=length,
        width_mm=width,
        thickness_mm=thickness,
        corner_radius_mm=radius,
        hole_diameter_mm=diameter,
        hole_inset_mm=inset,
        hole_count=4,
    )


def _load_envelope(request_path: Path, adapter: str) -> tuple[dict[str, Any], str]:
    try:
        raw = json.loads(request_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise EnvelopeError(f"cannot read request JSON: {exc}") from exc
    if not isinstance(raw, dict):
        raise EnvelopeError("request must be a JSON object")
    if raw.get("schema") != REQUEST_SCHEMA:
        raise EnvelopeError(f"request.schema must be {REQUEST_SCHEMA!r}")
    if raw.get("adapter") != adapter:
        raise EnvelopeError(f"request.adapter must be {adapter!r}")
    request_id = raw.get("request_id")
    if not isinstance(request_id, str) or not request_id:
        raise EnvelopeError("request.request_id must be a non-empty string")
    if not isinstance(raw.get("input"), dict):
        raise EnvelopeError("request.input must be a JSON object")
    return raw, request_id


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
) -> dict[str, Any]:
    return {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": engine,
        "summary": {},
        "artifacts": artifacts or [],
        "error": {"code": code, "message": message},
    }


def _write_result(out_dir: Path, result: dict[str, Any]) -> None:
    _write_json(out_dir / "result.json", result)


def _remove_own_outputs(out_dir: Path) -> None:
    for name in ("model.step", "build-meta.json"):
        path = out_dir / name
        if path.is_file() or path.is_symlink():
            path.unlink()


def build_plate(plate: Plate, out_dir: Path) -> dict[str, Any]:
    """Build and export the plate. Returns deterministic build metadata."""
    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001
        raise EngineUnavailable(f"cannot import cadquery: {exc}") from exc

    body = cq.Workplane("XY").box(
        plate.length_mm,
        plate.width_mm,
        plate.thickness_mm,
        centered=(False, False, False),
    )
    if plate.corner_radius_mm > 0.0:
        body = body.edges("|Z").fillet(plate.corner_radius_mm)
    body = body.faces(">Z").workplane().pushPoints(plate.centers_mm).hole(plate.hole_diameter_mm)

    shape = body.val()
    solids = body.solids().vals()
    if len(solids) != 1 or not shape.isValid() or len(solids[0].Faces()) == 0:
        raise RuntimeError("CadQuery produced an invalid plate solid")
    measured_volume_mm3 = float(shape.Volume())
    if not math.isfinite(measured_volume_mm3) or measured_volume_mm3 <= 0.0:
        raise RuntimeError("CadQuery produced a non-positive volume")

    step_path = out_dir / "model.step"
    with tempfile.TemporaryDirectory(prefix=".cad_build_", dir=out_dir) as tmp_dir:
        tmp_step = Path(tmp_dir) / "model.step"
        cq.exporters.export(body, str(tmp_step), exportType="STEP")
        if not tmp_step.is_file() or tmp_step.stat().st_size == 0:
            raise RuntimeError("STEP export produced no file")
        # OpenCascade stamps FILE_NAME with the current time. Replace it so the
        # same design always produces the same bytes and hash.
        data = tmp_step.read_bytes()
        normalized, replacements = re.subn(
            rb"(FILE_NAME\(\s*'(?:[^']|'')*'\s*,\s*')[^']*(')",
            rb"\g<1>1970-01-01T00:00:00\g<2>",
            data,
            count=1,
        )
        if replacements != 1:
            raise RuntimeError("STEP export did not contain the expected FILE_NAME timestamp")
        tmp_step.write_bytes(normalized)
        os.replace(tmp_step, step_path)

    bounds = shape.BoundingBox()

    def clean(value: float) -> float:
        rounded = round(float(value), 9)
        return 0.0 if abs(rounded) < 1e-9 else rounded

    bounds_mm = {
        "x": [clean(bounds.xmin), clean(bounds.xmax)],
        "y": [clean(bounds.ymin), clean(bounds.ymax)],
        "z": [clean(bounds.zmin), clean(bounds.zmax)],
    }
    volume_m3 = measured_volume_mm3 * 1e-9
    mass_kg = volume_m3 * DENSITY_KG_M3
    return {
        "schema": BUILD_META_SCHEMA,
        "engine": {"name": "cadquery", "version": str(getattr(cq, "__version__", "unknown"))},
        "design": {
            "length_mm": plate.length_mm,
            "width_mm": plate.width_mm,
            "thickness_mm": plate.thickness_mm,
            "corner_radius_mm": plate.corner_radius_mm,
            "hole_diameter_mm": plate.hole_diameter_mm,
            "hole_inset_mm": plate.hole_inset_mm,
            "hole_count": plate.hole_count,
            "hole_centers_mm": [list(center) for center in plate.centers_mm],
        },
        "bounds_mm": bounds_mm,
        "volume_mm3": round(measured_volume_mm3, 9),
        "volume_m3": round(volume_m3, 15),
        "mass_kg": round(mass_kg, 12),
        "density_kg_m3": DENSITY_KG_M3,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build a mounting plate STEP model")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Output job directory")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"cad_build: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request), ADAPTER)
    except EnvelopeError as exc:
        engine = {"name": "cadquery", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"cad_build: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"cad_build: {exc}", file=sys.stderr)
        return 2

    try:
        plate = parse_design_spec(envelope["input"].get("design_spec"))
    except DesignError as exc:
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_design_spec", str(exc)))
        return 0

    _remove_own_outputs(out_dir)
    try:
        meta = build_plate(plate, out_dir)
        _write_json(out_dir / "build-meta.json", meta)
        artifacts = [
            _artifact(out_dir, "model.step", "model/step"),
            _artifact(out_dir, "build-meta.json", "application/json"),
        ]
        result = {
            "schema": RESULT_SCHEMA,
            "request_id": request_id,
            "adapter": ADAPTER,
            "status": "passed",
            "engine": engine,
            "summary": {
                "bounds_mm": meta["bounds_mm"],
                "volume_m3": meta["volume_m3"],
                "mass_kg": meta["mass_kg"],
                "hole_count": plate.hole_count,
                "corner_radius_m": plate.corner_radius_mm / 1000.0,
            },
            "artifacts": artifacts,
            "error": None,
        }
        _write_result(out_dir, result)
        return 0
    except EngineUnavailable as exc:
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"cad_build: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - report every build failure in result.json
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, engine, "cad_build_failed", f"{type(exc).__name__}: {exc}"))
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
