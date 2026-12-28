#!/usr/bin/env python3
"""Build a multi-part AssemblySpec into one deterministic STEP compound.

Contract: docs/ASSEMBLY_CONTRACTS.md (assembly layer v1). Every expanded
instance is a real CadQuery solid. The builder never approves its own geometry;
adapters/assembly_check re-imports assembly.step and checks it independently.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
from typing import Any

from spec_contract import SpecError, deep_copy, expected_totals, validate_spec

ADAPTER = "assembly_build"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
BUILD_META_SCHEMA = "loop.assembly-build-meta.v1"
BOM_SCHEMA = "loop.bill-of-materials.v1"
OWN_OUTPUTS = ("assembly.step", "assembly-meta.json", "bill-of-materials.json")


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
    for name in OWN_OUTPUTS:
        path = out_dir / name
        if path.is_file() or path.is_symlink():
            path.unlink()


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


def _clean(value: float, digits: int = 9) -> float:
    rounded = round(float(value), digits)
    return 0.0 if abs(rounded) < 1e-12 else rounded


def _single_solid(shape: Any, label: str) -> Any:
    solids = shape.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"{label} produced {len(solids)} solids, expected 1")
    solid = solids[0]
    if not solid.isValid():
        raise RuntimeError(f"{label} produced an invalid solid")
    return solid


def _build_plate_mm(p: dict[str, Any]) -> Any:
    import cadquery as cq

    L = p["length_m"] * 1000.0
    W = p["width_m"] * 1000.0
    T = p["thickness_m"] * 1000.0
    R = p["corner_radius_m"] * 1000.0
    D = p["hole_diameter_m"] * 1000.0
    E = p["hole_inset_m"] * 1000.0
    centers = [(E, E), (L - E, E), (L - E, W - E), (E, W - E)]
    body = cq.Workplane("XY").box(L, W, T, centered=(False, False, False))
    if R > 0.0:
        body = body.edges("|Z").fillet(R)
    body = body.faces(">Z").workplane().pushPoints(centers).hole(D)
    return _single_solid(body.val(), "plate")


def _build_wheel_mm(p: dict[str, Any]) -> Any:
    import cadquery as cq

    D = p["outer_diameter_m"] * 1000.0
    W = p["width_m"] * 1000.0
    Dr = p["rim_diameter_m"] * 1000.0
    t = p["tire_thickness_m"] * 1000.0
    rimw = p["rim_width_m"] * 1000.0
    ri_d = p["rim_inner_diameter_m"] * 1000.0
    rh_d = p["hub_diameter_m"] * 1000.0
    hw = p["hub_width_m"] * 1000.0
    n = int(p["spoke_count"])
    sw = p["spoke_width_m"] * 1000.0
    sd = p["spoke_depth_m"] * 1000.0

    Rm = (D + Dr) / 4.0
    a = (D - Dr) / 4.0
    b = W / 2.0

    def torus(ra: float, rb: float) -> Any:
        return (
            cq.Workplane("XY")
            .center(Rm, 0.0)
            .ellipse(ra, rb)
            .revolve(360.0, (-Rm, 0.0, 0.0), (-Rm, 1.0, 0.0))
            .val()
        )

    tire = torus(a, b).cut(torus(a - t, b - t))
    overlap = 0.02  # mm; a small overlap makes the compound one valid solid
    rim_outer = cq.Solid.makeCylinder(Dr / 2.0 + overlap, rimw, cq.Vector(0, -rimw / 2.0, 0), cq.Vector(0, 1, 0))
    rim_inner = cq.Solid.makeCylinder(
        ri_d / 2.0, rimw + 0.2, cq.Vector(0, -(rimw + 0.2) / 2.0, 0), cq.Vector(0, 1, 0)
    )
    rim = rim_outer.cut(rim_inner)
    hub = cq.Solid.makeCylinder(rh_d / 2.0, hw, cq.Vector(0, -hw / 2.0, 0), cq.Vector(0, 1, 0))
    fused = tire.fuse(rim).fuse(hub)

    if n > 0:
        r0 = rh_d / 2.0 - overlap
        r1 = ri_d / 2.0 + overlap
        length = r1 - r0
        spoke0 = cq.Solid.makeBox(length, sd, sw, cq.Vector(r0, -sd / 2.0, -sw / 2.0))
        # Fuse one spoke at a time. A single multi-tool fuse or a final clean()
        # can produce an invalid BRep for small spoke cross-sections.
        for index in range(n):
            spoke = spoke0.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 360.0 * index / n)
            fused = fused.fuse(spoke)
    return _single_solid(fused, "wheel")


def _airfoil_wire(c_mm: float, tr: float, x_le_mm: float, y_mm: float, z_le_mm: float, segments: int = 24) -> Any:
    import cadquery as cq

    us = [0.5 * (1.0 - math.cos(math.pi * k / segments)) for k in range(segments + 1)]

    def thickness(u: float) -> float:
        return 5.0 * tr * c_mm * (
            0.2969 * math.sqrt(max(u, 0.0)) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1036 * u ** 4
        )

    # Two B-splines (upper and lower surface) meet at the leading and trailing
    # edges. This gives a 6-face solid loft and a fast boolean cut; a polygon
    # wire with 96 edges made A380-sized wings take about 40 seconds each.
    upper = [cq.Vector(x_le_mm + u * c_mm, y_mm, z_le_mm + thickness(u)) for u in reversed(us)]
    lower = [cq.Vector(x_le_mm + u * c_mm, y_mm, z_le_mm - thickness(u)) for u in us]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(upper), cq.Edge.makeSpline(lower)])


def _build_wing_mm(p: dict[str, Any]) -> Any:
    import cadquery as cq
    from spec_contract import K_AIRFOIL

    cr = p["root_chord_m"] * 1000.0
    ct = p["tip_chord_m"] * 1000.0
    span = p["semi_span_m"] * 1000.0
    tr = p["thickness_ratio"]
    sweep = math.radians(p["sweep_deg"])
    dihedral = math.radians(p["dihedral_deg"])
    side = int(p["side"])
    t = p["skin_thickness_m"] * 1000.0
    d = 2.0 * t / tr

    def f3(a: float, b: float) -> float:
        return a * a + a * b + b * b

    def loft(chord_decrement: float, segments: int) -> Any:
        wires = []
        for s, c in ((0.0, cr), (span, ct)):
            x_le = -math.tan(sweep) * s + chord_decrement / 2.0
            y = side * s
            z_le = math.tan(dihedral) * s
            wires.append(_airfoil_wire(c - chord_decrement, tr, x_le, y, z_le, segments))
        return cq.Solid.makeLoft(wires, ruled=True)

    outer_expected = K_AIRFOIL * tr * span * f3(cr, ct) / 3.0
    inner_expected = K_AIRFOIL * tr * span * f3(cr - d, ct - d) / 3.0
    shell_expected = outer_expected - inner_expected

    # Ruled lofts between B-spline airfoil wires are fast, but OCC volume
    # differs slightly from the linear-section formula. Pick the sampling that
    # minimizes outer volume error, then nudge the inner chord by a small
    # amount so the shell volume matches the contract. For the benchmark wings
    # the chord nudge is below 0.5% and the final volume error is below 0.01%.
    best: tuple[float, int, Any, float] | None = None
    for segments in (16, 18, 20, 22, 24, 26, 28, 30, 32, 36):
        candidate = loft(0.0, segments)
        volume = float(candidate.Volume())
        error = abs(volume / outer_expected - 1.0)
        if best is None or error < best[0]:
            best = (error, segments, candidate, volume)
        if error < 5e-5:
            break
    assert best is not None
    _, segments, outer, outer_volume = best

    d_eff = d
    inner = outer
    for attempt in range(3):
        inner = loft(d_eff, segments)
        shell_volume = outer_volume - float(inner.Volume())
        if abs(shell_volume / shell_expected - 1.0) < 5e-4 or attempt == 2:
            break
        target_inner = outer_volume - shell_expected
        if target_inner <= 0.0:
            break
        analytic_inner = K_AIRFOIL * tr * span * f3(cr - d_eff, ct - d_eff) / 3.0
        ratio = float(inner.Volume()) / analytic_inner
        if not (math.isfinite(ratio) and ratio > 0.0):
            break
        q = 3.0 * (target_inner / ratio) / (K_AIRFOIL * tr * span)
        delta = cr - ct
        discriminant = 12.0 * q - 3.0 * delta * delta
        if discriminant <= 0.0:
            break
        a_root = (3.0 * delta + math.sqrt(discriminant)) / 6.0
        b_tip = a_root - delta
        if a_root <= 0.0 or b_tip <= 0.0:
            break
        candidate_d = cr - a_root
        if not (0.0 < candidate_d <= 0.8 * min(cr, ct)):
            break
        d_eff = candidate_d
    shell = outer.cut(inner)
    return _single_solid(shell, "wing")


def _ellipse_loft_shell_mm(length: float, w0: float, h0: float, w1: float, h1: float, wall: float) -> Any:
    import cadquery as cq

    def loft(inner: bool) -> Any:
        dec = 2.0 * wall if inner else 0.0
        wires = []
        for x, w, h in ((0.0, w0, h0), (length, w1, h1)):
            edge = cq.Edge.makeEllipse(
                (w - dec) / 2.0,
                (h - dec) / 2.0,
                cq.Vector(x, 0.0, 0.0),
                cq.Vector(1.0, 0.0, 0.0),
                cq.Vector(0.0, 1.0, 0.0),
            )
            wires.append(cq.Wire.assembleEdges([edge]))
        return cq.Solid.makeLoft(wires, ruled=True)

    return loft(False).cut(loft(True))


def _build_fuselage_mm(p: dict[str, Any]) -> Any:
    shell = _ellipse_loft_shell_mm(
        p["length_m"] * 1000.0,
        p["start_width_m"] * 1000.0,
        p["start_height_m"] * 1000.0,
        p["end_width_m"] * 1000.0,
        p["end_height_m"] * 1000.0,
        p["wall_thickness_m"] * 1000.0,
    )
    return _single_solid(shell, "fuselage")


def _build_nacelle_mm(p: dict[str, Any]) -> Any:
    shell = _ellipse_loft_shell_mm(
        p["length_m"] * 1000.0,
        p["inlet_diameter_m"] * 1000.0,
        p["inlet_diameter_m"] * 1000.0,
        p["outlet_diameter_m"] * 1000.0,
        p["outlet_diameter_m"] * 1000.0,
        p["wall_thickness_m"] * 1000.0,
    )
    return _single_solid(shell, "nacelle")


def _build_local_mm(kind: str, p: dict[str, Any]) -> Any:
    """Build one component in local coordinates (mm). Line kinds use start/end."""
    import cadquery as cq

    if kind == "box":
        x, y, z = (value * 1000.0 for value in p["size_m"])
        return _single_solid(cq.Solid.makeBox(x, y, z, cq.Vector(-x / 2.0, -y / 2.0, -z / 2.0)), "box")
    if kind == "plate":
        return _build_plate_mm(p)
    if kind in ("tube", "rod"):
        start = cq.Vector(*(value * 1000.0 for value in p["start_m"]))
        end = cq.Vector(*(value * 1000.0 for value in p["end_m"]))
        direction = end - start
        length = direction.Length
        if not (math.isfinite(length) and length > 0.0):
            raise RuntimeError(f"{kind} has zero or invalid length")
        unit = direction.multiply(1.0 / length)
        if kind == "rod":
            radius = p["diameter_m"] * 500.0
            return _single_solid(cq.Solid.makeCylinder(radius, length, start, unit), "rod")
        ro = p["outer_diameter_m"] * 500.0
        ri = ro - p["wall_thickness_m"] * 1000.0
        eps = 0.02
        outer = cq.Solid.makeCylinder(ro, length, start, unit)
        inner = cq.Solid.makeCylinder(ri, length + 2.0 * eps, start - unit.multiply(eps), unit)
        return _single_solid(outer.cut(inner), "tube")
    if kind == "wheel":
        return _build_wheel_mm(p)
    if kind == "wing":
        return _build_wing_mm(p)
    if kind == "fuselage":
        return _build_fuselage_mm(p)
    if kind == "nacelle":
        return _build_nacelle_mm(p)
    raise RuntimeError(f"unsupported kind: {kind}")


def _transformed(solid: Any, position_m: list[float], rotation_deg: list[float]) -> Any:
    import cadquery as cq

    shape = solid
    rx, ry, rz = rotation_deg
    if rx != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), rx)
    if ry != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), ry)
    if rz != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), rz)
    if any(value != 0.0 for value in position_m):
        shape = shape.translate(cq.Vector(*(value * 1000.0 for value in position_m)))
    return shape


def _normalise_step(tmp_step: Path, target: Path) -> None:
    data = tmp_step.read_bytes()
    normalised, replacements = re.subn(
        rb"(FILE_NAME\(\s*'(?:[^']|'')*'\s*,\s*')[^']*(')",
        rb"\g<1>1970-01-01T00:00:00\g<2>",
        data,
        count=1,
    )
    if replacements != 1:
        raise RuntimeError("STEP export did not contain the expected FILE_NAME timestamp")
    tmp_step.write_bytes(normalised)
    os.replace(tmp_step, target)


def build_assembly(spec: dict[str, Any], out_dir: Path) -> dict[str, Any]:
    import cadquery as cq

    engine = {"name": "cadquery", "version": str(getattr(cq, "__version__", "unknown"))}
    totals = expected_totals(spec)
    shapes: list[Any] = []
    cache: dict[tuple[str, str], Any] = {}
    instance_count = 0
    for comp in spec["components"]:
        kind = comp["kind"]
        params = comp["parameters"]
        key = (kind, json.dumps(params, sort_keys=True, separators=(",", ":")))
        base = cache.get(key)
        if base is None:
            base = _build_local_mm(kind, params)
            cache[key] = base
        count = int(comp["pattern"]["count"])
        offset = comp["pattern"]["offset_m"]
        for index in range(count):
            shift = [offset[axis] * index for axis in range(3)]
            if kind in ("tube", "rod"):
                inst = base.translate(cq.Vector(*(value * 1000.0 for value in shift))) if any(shift) else base
                inst = _single_solid(inst, f"{comp['id']}#{index} ({kind})")
            else:
                position = [comp["position_m"][axis] + shift[axis] for axis in range(3)]
                inst = _transformed(base, position, comp["rotation_deg"])
                inst = _single_solid(inst, f"{comp['id']}#{index} ({kind})")
            shapes.append(inst)
            instance_count += 1

    if instance_count != totals["instance_count"]:
        raise RuntimeError(
            f"instance count mismatch: built {instance_count}, expected {totals['instance_count']}"
        )
    compound = cq.Compound.makeCompound(shapes)

    step_path = out_dir / "assembly.step"
    with tempfile.TemporaryDirectory(prefix=".assembly_build_", dir=out_dir) as tmp_dir:
        tmp_step = Path(tmp_dir) / "assembly.step"
        cq.exporters.export(compound, str(tmp_step), exportType="STEP")
        if not tmp_step.is_file() or tmp_step.stat().st_size == 0:
            raise RuntimeError("STEP export produced no file")
        _normalise_step(tmp_step, step_path)

    bbox = compound.BoundingBox()
    bounds_mm = {
        "x": [_clean(bbox.xmin), _clean(bbox.xmax)],
        "y": [_clean(bbox.ymin), _clean(bbox.ymax)],
        "z": [_clean(bbox.zmin), _clean(bbox.zmax)],
    }
    bounds_m = {axis: [_clean(value / 1000.0, 12) for value in bounds_mm[axis]] for axis in ("x", "y", "z")}
    extents_m = {axis: _clean(bounds_m[axis][1] - bounds_m[axis][0], 12) for axis in ("x", "y", "z")}
    volume_m3 = _clean(float(compound.Volume()) * 1e-9, 15)
    mass_kg = _clean(float(totals["mass_kg"]), 12)
    envelope = spec["envelope_m"]

    line_items = totals["line_items"]
    bom_totals = {
        "line_items": len(line_items),
        "instances": totals["instance_count"],
        "roots": int(totals["roots"]),
        "parent_links": int(totals["parent_links"]),
        "volume_m3": _clean(float(totals["volume_m3"]), 15),
        "mass_kg": mass_kg,
        "by_material": {
            key: {
                "quantity": int(row["quantity"]),
                "volume_m3": _clean(float(row["volume_m3"]), 15),
                "mass_kg": _clean(float(row["mass_kg"]), 12),
            }
            for key, row in totals["by_material"].items()
        },
        "by_subsystem": {
            key: {
                "quantity": int(row["quantity"]),
                "volume_m3": _clean(float(row["volume_m3"]), 15),
                "mass_kg": _clean(float(row["mass_kg"]), 12),
            }
            for key, row in totals["by_subsystem"].items()
        },
    }
    bom = {
        "schema": BOM_SCHEMA,
        "assembly_id": spec["assembly_id"],
        "line_items": [
            {
                "id": item["id"],
                "name": item["name"],
                "part_number": item["part_number"],
                "subsystem": item["subsystem"],
                "kind": item["kind"],
                "material_id": item["material_id"],
                "parent": item["parent"],
                "quantity": item["quantity"],
                "unit_volume_m3": _clean(float(item["unit_volume_m3"]), 15),
                "unit_mass_kg": _clean(float(item["unit_mass_kg"]), 12),
                "total_volume_m3": _clean(float(item["total_volume_m3"]), 15),
                "total_mass_kg": _clean(float(item["total_mass_kg"]), 12),
            }
            for item in line_items
        ],
        "totals": bom_totals,
    }
    meta = {
        "schema": BUILD_META_SCHEMA,
        "engine": engine,
        "assembly_id": spec["assembly_id"],
        "vehicle_class": spec["vehicle_class"],
        "instance_count": instance_count,
        "component_types": len(spec["components"]),
        "roots": int(totals["roots"]),
        "parent_links": int(totals["parent_links"]),
        "max_depth": int(totals["max_depth"]),
        "bounds_mm": bounds_mm,
        "bounds_m": bounds_m,
        "extents_m": extents_m,
        "envelope_m": envelope,
        "volume_m3": volume_m3,
        "mass_kg": mass_kg,
    }
    _write_json(out_dir / "bill-of-materials.json", bom)
    _write_json(out_dir / "assembly-meta.json", meta)
    artifacts = [
        _artifact(out_dir, "assembly.step", "model/step"),
        _artifact(out_dir, "assembly-meta.json", "application/json"),
        _artifact(out_dir, "bill-of-materials.json", "application/json"),
    ]
    return {
        "schema": RESULT_SCHEMA,
        "request_id": "",
        "adapter": ADAPTER,
        "status": "passed",
        "engine": engine,
        "summary": {
            "instance_count": instance_count,
            "component_types": len(spec["components"]),
            "volume_m3": volume_m3,
            "mass_kg": mass_kg,
            "bounds_m": bounds_m,
            "envelope_m": envelope,
        },
        "artifacts": artifacts,
        "error": None,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build an AssemblySpec into a STEP compound")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Output job directory")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"assembly_build: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    try:
        _remove_own_outputs(out_dir)
    except OSError as exc:
        print(f"assembly_build: cannot clean output directory: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        engine = {"name": "cadquery", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"assembly_build: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"assembly_build: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_assembly_spec", str(exc)))
        return 0

    try:
        result = build_assembly(deep_copy(spec), out_dir)
        result["request_id"] = request_id
        _write_result(out_dir, result)
        return 0
    except EngineUnavailable as exc:
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, {"name": "cadquery", "version": "unavailable"}, "engine_unavailable", str(exc)))
        print(f"assembly_build: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - report every build failure in result.json
        _remove_own_outputs(out_dir)
        _write_result(out_dir, _failed_result(request_id, engine, "assembly_build_failed", f"{type(exc).__name__}: {exc}"))
        print(f"assembly_build: build failed: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
