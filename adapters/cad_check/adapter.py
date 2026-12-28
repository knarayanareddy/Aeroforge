#!/usr/bin/env python3
"""Independently check a `mounting_plate` STEP file against its DesignSpec.

Contract: docs/CONTRACTS.md (adapter protocol v1). This adapter re-imports
`model.step` from --out with CadQuery/OpenCascade. It does not read or trust
`build-meta.json`. A failed geometry check is written as a valid QA record and
a failed adapter result; the process returns 0 in that case.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from typing import Any

ADAPTER = "cad_check"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
DESIGN_SCHEMA = "loop.design-spec.v1"
QA_SCHEMA = "loop.geometry-qa.v1"
FAMILY = "mounting_plate"
MATERIAL_ID = "steel_1018_nominal"
DENSITY_KG_M3 = 7850.0
MAX_DIM_MM = 10_000.0
EPS = 1e-9
BOUNDS_TOL_MM = 0.01
VOLUME_REL_TOL = 0.005
MASS_REL_TOL = 0.005
HOLE_CENTER_TOL_MM = 0.1
RADIUS_TOL_MM = 0.02
HEIGHT_TOL_MM = 0.02
CORNER_ZONE_TOL_MM = 0.2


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
    if inset - diameter / 2.0 < 1.0 - EPS:
        raise DesignError("minimum wall violated: hole edge must be at least 1 mm from the outer edge")
    if length - 2.0 * inset - diameter < 1.0 - EPS:
        raise DesignError("minimum wall violated: at least 1 mm is required between holes along length_m")
    if width - 2.0 * inset - diameter < 1.0 - EPS:
        raise DesignError("minimum wall violated: at least 1 mm is required between holes along width_m")
    if inset - diameter / 2.0 - radius < 1.0 - EPS:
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


def _empty_qa(plate: Plate) -> dict[str, Any]:
    return {
        "schema": QA_SCHEMA,
        "passed": False,
        "checks": {
            "valid_solid": False,
            "single_solid": False,
            "bounds_match": False,
            "volume_match": False,
            "mass_match": False,
            "holes_match": False,
            "fillets_match": False,
        },
        "expected": {
            "bounds_mm": plate.expected_bounds_mm,
            "volume_m3": round(plate.expected_volume_m3, 15),
            "mass_kg": round(plate.expected_mass_kg, 12),
            "hole_count": plate.hole_count,
            "hole_diameter_m": round(plate.hole_diameter_mm / 1000.0, 12),
            "corner_radius_m": round(plate.corner_radius_mm / 1000.0, 12),
        },
        "measured": {
            "bounds_mm": None,
            "volume_m3": None,
            "mass_kg": None,
            "surface_area_m2": None,
            "hole_count": 0,
            "hole_diameters_m": [],
            "hole_centers_mm": [],
            "corner_fillet_count": 0,
        },
        "errors": [],
    }


def _rel_error(measured: float, expected: float) -> float:
    if not (math.isfinite(measured) and math.isfinite(expected)) or expected == 0.0:
        return math.inf
    return abs(measured - expected) / abs(expected)


def _bounds_match(measured: dict[str, list[float]], expected: dict[str, list[float]]) -> bool:
    for axis in ("x", "y", "z"):
        if axis not in measured or axis not in expected:
            return False
        if len(measured[axis]) != 2 or len(expected[axis]) != 2:
            return False
        for actual, wanted in zip(measured[axis], expected[axis]):
            if not (math.isfinite(actual) and math.isfinite(wanted)):
                return False
            if abs(actual - wanted) > BOUNDS_TOL_MM:
                return False
    return True


def _match_centers(
    expected: list[tuple[float, float]], detected: list[tuple[float, float]]
) -> bool:
    if len(expected) != 4 or len(detected) != 4:
        return False
    used = [False] * len(detected)
    for ex, ey in expected:
        found = False
        for index, (dx, dy) in enumerate(detected):
            if used[index]:
                continue
            if math.hypot(dx - ex, dy - ey) <= HOLE_CENTER_TOL_MM:
                used[index] = True
                found = True
                break
        if not found:
            return False
    return all(used)


def _extract_cylinders(shape: Any) -> list[dict[str, float]]:
    """Return descriptors for every vertical cylindrical face."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    cylinders: list[dict[str, float]] = []
    for face in shape.Faces():
        try:
            if face.geomType() != "CYLINDER":
                continue
            adaptor = BRepAdaptor_Surface(face.wrapped)
            cylinder = adaptor.Cylinder()
            radius = float(cylinder.Radius())
            direction = cylinder.Axis().Direction()
            if abs(abs(float(direction.Z())) - 1.0) > 1e-6:
                continue
            if abs(float(direction.X())) > 1e-6 or abs(float(direction.Y())) > 1e-6:
                continue
            center = face.Center()
            bbox = face.BoundingBox()
            height = float(bbox.zmax - bbox.zmin)
            area = float(face.Area())
            if radius <= 0.0 or height <= 0.0 or area <= 0.0:
                continue
            cylinders.append(
                {
                    "radius_mm": radius,
                    "center_x_mm": float(center.x),
                    "center_y_mm": float(center.y),
                    "z_min_mm": float(bbox.zmin),
                    "z_max_mm": float(bbox.zmax),
                    "height_mm": height,
                    "area_mm2": area,
                    "span_rad": area / (radius * height),
                }
            )
        except Exception:  # noqa: BLE001 - a malformed face must not crash the QA record
            continue
    return cylinders


def _near(value: float, wanted: float, tolerance: float) -> bool:
    return abs(value - wanted) <= tolerance


def check_plate(plate: Plate, step_path: Path) -> dict[str, Any]:
    """Re-import STEP and return the complete loop.geometry-qa.v1 record."""
    qa = _empty_qa(plate)
    checks = qa["checks"]
    errors: list[str] = qa["errors"]

    if not step_path.is_file() or step_path.is_symlink():
        errors.append("model.step is missing or is not a regular file")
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

    checks["single_solid"] = len(solids) == 1
    if len(solids) != 1:
        errors.append(f"expected exactly one solid, found {len(solids)}")
    try:
        checks["valid_solid"] = bool(solids) and bool(shape.isValid()) and all(bool(s.isValid()) for s in solids)
    except Exception:
        checks["valid_solid"] = False
    if not checks["valid_solid"]:
        errors.append("STEP shape is not a valid solid")
    if not solids:
        return qa

    try:
        volume_mm3 = float(shape.Volume())
        area_mm2 = float(shape.Area())
        bbox = shape.BoundingBox()

        def clean(value: float) -> float:
            rounded = round(float(value), 9)
            return 0.0 if abs(rounded) < 1e-9 else rounded

        bounds_mm = {
            "x": [clean(bbox.xmin), clean(bbox.xmax)],
            "y": [clean(bbox.ymin), clean(bbox.ymax)],
            "z": [clean(bbox.zmin), clean(bbox.zmax)],
        }
    except Exception as exc:  # noqa: BLE001
        errors.append(f"could not measure STEP shape: {type(exc).__name__}: {exc}")
        return qa

    if not math.isfinite(volume_mm3) or volume_mm3 <= 0.0:
        errors.append("measured volume is not positive and finite")
        return qa
    if not math.isfinite(area_mm2) or area_mm2 <= 0.0:
        errors.append("measured surface area is not positive and finite")
        return qa

    volume_m3 = volume_mm3 * 1e-9
    mass_kg = volume_m3 * DENSITY_KG_M3
    measured = qa["measured"]
    measured["bounds_mm"] = bounds_mm
    measured["volume_m3"] = round(volume_m3, 15)
    measured["mass_kg"] = round(mass_kg, 12)
    measured["surface_area_m2"] = round(area_mm2 * 1e-6, 12)

    checks["bounds_match"] = _bounds_match(bounds_mm, plate.expected_bounds_mm)
    if not checks["bounds_match"]:
        errors.append(
            "bounds mismatch: measured "
            f"{bounds_mm} vs expected {plate.expected_bounds_mm} (tolerance {BOUNDS_TOL_MM} mm)"
        )
    volume_rel = _rel_error(volume_m3, plate.expected_volume_m3)
    checks["volume_match"] = math.isfinite(volume_rel) and volume_rel <= VOLUME_REL_TOL
    if not checks["volume_match"]:
        errors.append(
            f"volume mismatch: measured {volume_m3:.12g} m^3 vs expected "
            f"{plate.expected_volume_m3:.12g} m^3 (relative error {volume_rel:.6g})"
        )
    mass_rel = _rel_error(mass_kg, plate.expected_mass_kg)
    checks["mass_match"] = math.isfinite(mass_rel) and mass_rel <= MASS_REL_TOL
    if not checks["mass_match"]:
        errors.append(
            f"mass mismatch: measured {mass_kg:.9g} kg vs expected "
            f"{plate.expected_mass_kg:.9g} kg (relative error {mass_rel:.6g})"
        )

    cylinders = _extract_cylinders(shape)

    def through_height(cyl: dict[str, float]) -> bool:
        return (
            _near(cyl["height_mm"], plate.thickness_mm, HEIGHT_TOL_MM)
            and _near(cyl["z_min_mm"], 0.0, HEIGHT_TOL_MM)
            and _near(cyl["z_max_mm"], plate.thickness_mm, HEIGHT_TOL_MM)
        )

    # Full-round vertical cylinders reaching through the plate are holes.
    full_cylinders = [
        cyl for cyl in cylinders
        if through_height(cyl) and cyl["span_rad"] > 1.8 * math.pi
    ]
    # Partial vertical cylinders are corner fillet faces (about a quarter turn each).
    partial_cylinders = [
        cyl for cyl in cylinders
        if through_height(cyl) and 0.1 * math.pi < cyl["span_rad"] < 1.5 * math.pi
    ]
    measured["corner_fillet_count"] = len(partial_cylinders)

    hole_faces = [
        cyl for cyl in full_cylinders
        if _near(cyl["radius_mm"], plate.hole_diameter_mm / 2.0, RADIUS_TOL_MM)
    ]
    hole_faces_sorted = sorted(hole_faces, key=lambda c: (round(c["center_y_mm"], 6), round(c["center_x_mm"], 6)))
    detected_centers = [(c["center_x_mm"], c["center_y_mm"]) for c in hole_faces_sorted]
    measured["hole_count"] = len(hole_faces)
    measured["hole_diameters_m"] = [round(2.0 * c["radius_mm"] / 1000.0, 12) for c in hole_faces_sorted]
    measured["hole_centers_mm"] = [
        [round(c["center_x_mm"], 6), round(c["center_y_mm"], 6)] for c in hole_faces_sorted
    ]
    holes_ok = (
        len(full_cylinders) == plate.hole_count
        and len(hole_faces) == plate.hole_count
        and _match_centers(plate.centers_mm, detected_centers)
    )
    checks["holes_match"] = bool(holes_ok)
    if not holes_ok:
        errors.append(
            f"hole mismatch: found {len(full_cylinders)} full through cylinders and "
            f"{len(hole_faces)} with diameter {plate.hole_diameter_mm:g} mm; expected "
            f"{plate.hole_count} at {plate.centers_mm} (center tolerance {HOLE_CENTER_TOL_MM} mm)"
        )

    if plate.corner_radius_mm > 0.0:
        fillet_faces = [
            cyl for cyl in partial_cylinders
            if _near(cyl["radius_mm"], plate.corner_radius_mm, RADIUS_TOL_MM)
        ]
        zones: dict[str, list[dict[str, float]]] = {"bl": [], "br": [], "tr": [], "tl": []}
        for cyl in fillet_faces:
            x, y = cyl["center_x_mm"], cyl["center_y_mm"]
            r = plate.corner_radius_mm
            zt = CORNER_ZONE_TOL_MM
            if x <= r + zt and y <= r + zt:
                zones["bl"].append(cyl)
            elif x >= plate.length_mm - r - zt and y <= r + zt:
                zones["br"].append(cyl)
            elif x >= plate.length_mm - r - zt and y >= plate.width_mm - r - zt:
                zones["tr"].append(cyl)
            elif x <= r + zt and y >= plate.width_mm - r - zt:
                zones["tl"].append(cyl)
        fillets_ok = (
            len(partial_cylinders) == 4
            and len(fillet_faces) == 4
            and all(len(items) == 1 for items in zones.values())
        )
        if not fillets_ok:
            errors.append(
                "fillet mismatch: expected four corner fillets of radius "
                f"{plate.corner_radius_mm:g} mm; found {len(partial_cylinders)} partial vertical "
                f"cylinders ({len(fillet_faces)} with the expected radius)"
            )
    else:
        fillets_ok = len(partial_cylinders) == 0
        if not fillets_ok:
            errors.append(
                f"fillet mismatch: corner radius is 0 but found {len(partial_cylinders)} partial vertical cylinders"
            )
    checks["fillets_match"] = bool(fillets_ok)

    qa["passed"] = all(bool(value) for value in checks.values()) and not errors
    return qa


def _write_result(out_dir: Path, result: dict[str, Any]) -> None:
    _write_json(out_dir / "result.json", result)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Independently check a mounting plate STEP file")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Job directory containing model.step and outputs")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"cad_check: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request), ADAPTER)
    except EnvelopeError as exc:
        engine = {"name": "cadquery", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"cad_check: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"cad_check: {exc}", file=sys.stderr)
        return 2

    try:
        plate = parse_design_spec(envelope["input"].get("design_spec"))
    except DesignError as exc:
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_design_spec", str(exc)))
        return 0

    step_path = out_dir / "model.step"
    try:
        qa = check_plate(plate, step_path)
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"cad_check: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - turn unexpected engine failures into a failed QA record
        qa = _empty_qa(plate)
        qa["errors"].append(f"QA internal error: {type(exc).__name__}: {exc}")

    try:
        _write_json(out_dir / "geometry-qa.json", qa)
        artifacts = [_artifact(out_dir, "geometry-qa.json", "application/json")]
        failed_checks = sorted(key for key, value in qa["checks"].items() if not value)
        if qa["passed"]:
            result = {
                "schema": RESULT_SCHEMA,
                "request_id": request_id,
                "adapter": ADAPTER,
                "status": "passed",
                "engine": engine,
                "summary": {
                    "qa_passed": True,
                    "volume_m3": qa["measured"]["volume_m3"],
                    "mass_kg": qa["measured"]["mass_kg"],
                    "hole_count": qa["measured"]["hole_count"],
                    "corner_fillet_count": qa["measured"]["corner_fillet_count"],
                },
                "artifacts": artifacts,
                "error": None,
            }
        else:
            message = "QA failed: " + (", ".join(failed_checks) if failed_checks else "unknown")
            if qa["errors"]:
                message += "; " + "; ".join(str(item) for item in qa["errors"][:3])
            result = _failed_result(
                request_id,
                engine,
                "geometry_qa_failed",
                message,
                artifacts=artifacts,
            )
            result["summary"] = {
                "qa_passed": False,
                "failed_checks": failed_checks,
                "volume_m3": qa["measured"]["volume_m3"],
                "mass_kg": qa["measured"]["mass_kg"],
                "hole_count": qa["measured"]["hole_count"],
                "corner_fillet_count": qa["measured"]["corner_fillet_count"],
            }
        _write_result(out_dir, result)
        return 0
    except OSError as exc:
        print(f"cad_check: cannot write result: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
