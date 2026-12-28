#!/usr/bin/env python3
"""General-arrangement drawing adapter for multi-part assemblies.

Reads ``assembly.step`` from --out, projects real hidden-line-removal views with
OpenCascade, and writes SVG, a one-page vector PDF, and an ``assembly_drawing.json``
report. The contract is ``docs/ASSEMBLY_PHASE2.md`` section 4. The drawing is a
concept general-arrangement sheet, not a manufacturing release.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from spec_contract import SpecError, expected_totals, validate_spec

ADAPTER = "assembly_draw"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
DRAWING_SCHEMA = "loop.assembly-drawing.v1"
INPUT_KEYS = {"assembly_spec", "drawing_spec"}

MAX_STEP_BYTES = 96_000_000
MAX_ARTIFACT_BYTES = 5_000_000
SHEETS: dict[str, tuple[float, float]] = {"A3": (420.0, 297.0), "A4": (297.0, 210.0)}
FOOTER_H: dict[str, float] = {"A3": 72.0, "A4": 60.0}
NOTES_H: dict[str, float] = {"A3": 22.0, "A4": 19.0}
BORDER = 10.0
COL_GAP = 34.0
ROW_GAP = 10.0
DIM_TOP_MARGIN = 9.0
LABEL_SPACE = 4.5
ISO_SPAN_LIMIT_MM = 12_000.0

# Concept-only position tolerance per hierarchy link (metres).
POSITION_TOLERANCE_M = 0.0005
ENVELOPE_STACK_LIMIT_FRACTION = 0.005
DATUM_LABELS = ("A", "B", "C")

DRAWING_LIMITS = {
    "title": 80,
    "drawing_number": 32,
    "revision": 8,
    "material": 40,
    "sheet_size": 2,
    "project": 40,
}
DRAWING_KEYS = set(DRAWING_LIMITS)

# (model mm per paper mm factor, label)
SCALE_CANDIDATES: tuple[tuple[float, str], ...] = (
    (1.0, "1:1"),
    (0.5, "1:2"),
    (0.2, "1:5"),
    (0.1, "1:10"),
    (0.05, "1:20"),
    (0.04, "1:25"),
    (0.02, "1:50"),
    (0.01, "1:100"),
    (0.005, "1:200"),
    (0.004, "1:250"),
    (0.002, "1:500"),
    (0.001, "1:1000"),
)

# Projection normal and paper-right direction. Paper Y = normal x x_direction,
# so TOP has +Y up, SIDE has +Z up, and FRONT (viewed from +X toward -X) has
# paper-right = -Y and +Z up.
VIEW_DEFS: tuple[tuple[str, str, tuple[float, float, float], tuple[float, float, float]], ...] = (
    ("top", "TOP VIEW (PLAN)", (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
    ("side", "SIDE VIEW (LONGITUDINAL)", (0.0, -1.0, 0.0), (1.0, 0.0, 0.0)),
    ("front", "FRONT VIEW (END)", (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)),
    ("isometric", "ISOMETRIC VIEW", (1.0, -1.0, 1.0), (1.0, 1.0, 0.0)),
)
REQUIRED_VIEWS = ("top", "side", "front")
WARNING_TEXT = "CONCEPT - NOT FOR MANUFACTURE"
OUTPUT_NAMES = ("assembly_drawing.svg", "assembly_drawing.pdf", "assembly_drawing.json")
WARNING_LONG = (
    "CONCEPT - NOT FOR MANUFACTURE. Preliminary concept general arrangement generated from STEP geometry. "
    "Not an OEM drawing and not certified."
)


class AdapterError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path: Path) -> str:
    return _sha256_bytes(path.read_bytes())


def _artifact(path: Path, out_dir: Path, media_type: str) -> dict[str, Any]:
    data = path.read_bytes()
    return {
        "path": path.relative_to(out_dir).as_posix(),
        "media_type": media_type,
        "bytes": len(data),
        "sha256": _sha256_bytes(data),
    }


def _write_json(path: Path, obj: Any) -> None:
    text = json.dumps(obj, indent=2, sort_keys=True, allow_nan=False) + "\n"
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _remove_own_outputs(out_dir: Path) -> None:
    for name in OUTPUT_NAMES:
        path = out_dir / name
        if path.is_file() or path.is_symlink():
            path.unlink()


def _check_keys(obj: dict[str, Any], label: str, allowed: set[str], required: set[str] | None = None) -> None:
    missing = sorted((required or set()) - set(obj))
    if missing:
        raise AdapterError("malformed_request", f"{label} is missing required field(s): {', '.join(missing)}")
    unknown = sorted(set(obj) - allowed)
    if unknown:
        raise AdapterError("malformed_request", f"{label} has unknown field(s): {', '.join(unknown)}")


def _fit_height(text: str, max_width_mm: float, base_height: float) -> float:
    if not text:
        return base_height
    estimated = len(text) * base_height * 0.56
    if estimated <= max_width_mm:
        return base_height
    return max(1.0, base_height * max_width_mm / estimated)


def _drawing_config(raw: Any, spec: dict[str, Any]) -> dict[str, str]:
    title = spec["designation"].strip().upper()[: DRAWING_LIMITS["title"]]
    if not title:
        title = spec["assembly_id"].upper()
    cfg = {
        "title": title,
        "drawing_number": spec["assembly_id"].upper()[: DRAWING_LIMITS["drawing_number"]],
        "revision": "A",
        "material": "AS ASSEMBLED",
        "sheet_size": "A3",
        "project": "LOOP ENGINE",
    }
    if raw is None:
        return cfg
    if not isinstance(raw, dict):
        raise AdapterError("invalid_drawing_spec", "drawing_spec must be a JSON object")
    unknown = sorted(set(raw) - DRAWING_KEYS)
    if unknown:
        raise AdapterError("invalid_drawing_spec", f"drawing_spec has unknown field(s): {', '.join(unknown)}")
    for key, value in raw.items():
        if not isinstance(value, str) or not value.strip():
            raise AdapterError("invalid_drawing_spec", f"drawing_spec.{key} must be a non-empty string")
        clean = value.strip()
        if len(clean) > DRAWING_LIMITS[key]:
            raise AdapterError("invalid_drawing_spec", f"drawing_spec.{key} is too long")
        if any(ord(ch) < 32 for ch in clean):
            raise AdapterError("invalid_drawing_spec", f"drawing_spec.{key} contains control characters")
        cfg[key] = clean
    if cfg["sheet_size"] not in SHEETS:
        raise AdapterError("invalid_drawing_spec", "drawing_spec.sheet_size must be A3 or A4")
    return cfg


def _validate_request(raw: Any) -> tuple[str, dict[str, Any], dict[str, str]]:
    if not isinstance(raw, dict):
        raise AdapterError("malformed_request", "request must be a JSON object")
    _check_keys(raw, "request", {"schema", "request_id", "adapter", "input"}, {"schema", "request_id", "adapter", "input"})
    if raw["schema"] != REQUEST_SCHEMA:
        raise AdapterError("malformed_request", f"request.schema must be {REQUEST_SCHEMA!r}")
    if raw["adapter"] != ADAPTER:
        raise AdapterError("malformed_request", f"request.adapter must be {ADAPTER!r}")
    request_id = raw["request_id"]
    if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
        raise AdapterError("malformed_request", "request.request_id must be a non-empty string")
    payload = raw["input"]
    if not isinstance(payload, dict):
        raise AdapterError("malformed_request", "request.input must be a JSON object")
    unknown = sorted(set(payload) - INPUT_KEYS)
    if unknown:
        raise AdapterError("malformed_request", f"input has unknown field(s): {', '.join(unknown)}")
    if "assembly_spec" not in payload:
        raise AdapterError("malformed_request", "input.assembly_spec is required")
    try:
        spec = validate_spec(payload["assembly_spec"])
    except SpecError as exc:
        raise AdapterError("invalid_assembly_spec", str(exc)) from exc
    cfg = _drawing_config(payload.get("drawing_spec"), spec)
    return request_id, spec, cfg


def _load_step_shape(step_path: Path) -> Any:
    if not step_path.is_file() or step_path.is_symlink():
        raise AdapterError("missing_step", "assembly.step is missing or is not a regular file")
    size = step_path.stat().st_size
    if size <= 0 or size > MAX_STEP_BYTES:
        raise AdapterError("invalid_step", "assembly.step is empty or too large")
    raw = step_path.read_bytes()
    head = raw[:2048].decode("ascii", errors="ignore")
    tail = raw[-2048:].decode("ascii", errors="ignore")
    if "ISO-10303-21;" not in head or not re.search(r"END-ISO-10303-21;\s*$", tail):
        raise AdapterError("invalid_step", "assembly.step is not an ISO-10303-21 STEP file")
    try:
        import cadquery as cq
    except Exception as exc:  # noqa: BLE001 - engine absence is a technical failure
        raise AdapterError("engine_missing", f"CadQuery/OpenCascade is not available: {exc}") from exc
    try:
        result = cq.importers.importStep(str(step_path))
        shape = result.val() if hasattr(result, "val") else result
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("invalid_step", f"STEP import failed: {exc}") from exc
    try:
        valid = bool(shape.isValid()) if hasattr(shape, "isValid") else True
        faces = len(shape.Faces())
        edges = len(shape.Edges())
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("invalid_step", f"STEP shape inspection failed: {exc}") from exc
    if not valid or faces == 0 or edges == 0:
        raise AdapterError("invalid_step", "assembly.step does not contain a valid projectable shape")
    return shape


# ---------------------------------------------------------------------------
# Hidden-line projection (adapted from adapters/draw, owner permission)
# ---------------------------------------------------------------------------
def _normalise(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    length = math.sqrt(sum(component * component for component in vector))
    if length <= 1e-15 or not math.isfinite(length):
        raise AdapterError("projection_failed", "projection direction must be finite and non-zero")
    return (vector[0] / length, vector[1] / length, vector[2] / length)


def _component_polylines(component: Any, deflection: float) -> list[list[tuple[float, float]]]:
    if component is None:
        return []
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GCPnts import GCPnts_QuasiUniformDeflection
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    polylines: list[list[tuple[float, float]]] = []
    edge_cast = getattr(TopoDS, "Edge_s", None) or getattr(TopoDS, "Edge", None)
    explorer = TopExp_Explorer(component, TopAbs_EDGE)
    while explorer.More():
        edge = edge_cast(explorer.Current())
        try:
            curve = BRepAdaptor_Curve(edge)
            discretizer = GCPnts_QuasiUniformDeflection(curve, deflection)
            if discretizer.IsDone():
                points: list[tuple[float, float]] = []
                for index in range(1, discretizer.NbPoints() + 1):
                    point = discretizer.Value(index)
                    x, y = float(point.X()), float(point.Y())
                    if not (math.isfinite(x) and math.isfinite(y)):
                        raise AdapterError("projection_failed", "projection produced a non-finite point")
                    if not points or math.hypot(x - points[-1][0], y - points[-1][1]) > 1e-12:
                        points.append((x, y))
                if len(points) >= 2:
                    polylines.append(points)
        except AdapterError:
            raise
        except Exception:  # noqa: BLE001 - skip one degenerate HLR edge
            pass
        explorer.Next()
    return polylines


def _polyline_key(points: list[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    forward = tuple((round(x, 6), round(y, 6)) for x, y in points)
    reverse = tuple(reversed(forward))
    return min(forward, reverse)


def _project_view(
    shape: Any,
    normal: tuple[float, float, float],
    x_direction: tuple[float, float, float],
    deflection: float,
) -> list[list[tuple[float, float]]]:
    from OCP.HLRAlgo import HLRAlgo_Projector
    from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    axis = gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*_normalise(normal)), gp_Dir(*_normalise(x_direction)))
    algorithm = HLRBRep_Algo()
    algorithm.Add(shape.wrapped)
    algorithm.Projector(HLRAlgo_Projector(axis))
    algorithm.Update()
    algorithm.Hide()
    projected = HLRBRep_HLRToShape(algorithm)

    def compound(method: str) -> Any:
        getter = getattr(projected, method, None)
        if getter is None:
            return None
        try:
            return getter()
        except Exception:  # noqa: BLE001 - empty HLR result sets can raise
            return None

    visible: list[list[tuple[float, float]]] = []
    seen: set[tuple[tuple[float, float], ...]] = set()
    for method in ("VCompound", "OutLineVCompound", "Rg1LineVCompound"):
        for polyline in _component_polylines(compound(method), deflection):
            key = _polyline_key(polyline)
            if key not in seen:
                seen.add(key)
                visible.append(polyline)
    return visible


def _project_views(shape: Any, include_iso: bool) -> dict[str, dict[str, Any]]:
    box = shape.BoundingBox()
    span = max(float(box.xlen), float(box.ylen), float(box.zlen), 1e-6)
    deflection = max(span * 5e-4, 1e-7)
    raw: dict[str, dict[str, Any]] = {}
    for name, label, normal, x_direction in VIEW_DEFS:
        if name == "isometric" and not include_iso:
            continue
        try:
            visible = _project_view(shape, normal, x_direction, deflection)
        except AdapterError:
            raise
        except Exception as exc:  # noqa: BLE001
            if name == "isometric":
                continue
            raise AdapterError("projection_failed", f"{label.lower()} projection failed: {exc}") from exc
        if not visible:
            if name == "isometric":
                continue
            raise AdapterError("projection_failed", f"no projectable geometry for {label.lower()}")
        xs = [x for line in visible for x, _ in line]
        ys = [y for line in visible for _, y in line]
        raw[name] = {
            "name": name,
            "label": label,
            "visible": visible,
            "bounds": (min(xs), min(ys), max(xs), max(ys)),
        }
    return raw


# ---------------------------------------------------------------------------
# Sheet layout
# ---------------------------------------------------------------------------
def _try_layout(
    raw: dict[str, dict[str, Any]],
    sheet_size: str,
    scale: float,
    scale_label: str,
    four: bool,
    region: tuple[float, float, float, float],
) -> dict[str, Any] | None:
    rx0, ry0, rw, rh = region
    if four and "isometric" not in raw:
        return None

    def dims(name: str) -> tuple[float, float]:
        minx, miny, maxx, maxy = raw[name]["bounds"]
        return (maxx - minx) * scale, (maxy - miny) * scale

    top_w, top_h = dims("top")
    side_w, side_h = dims("side")
    front_w, front_h = dims("front")
    if four:
        iso_w, iso_h = dims("isometric")
        col1 = max(top_w, front_w)
        col2 = max(side_w, iso_w)
        row_top = max(top_h, side_h)
        row_bottom = max(front_h, iso_h)
        names = ("top", "side", "front", "isometric")
    else:
        col1 = top_w
        col2 = max(side_w, front_w)
        row_top = max(top_h, side_h)
        row_bottom = front_h
        names = ("top", "side", "front")
    total_w = col1 + COL_GAP + col2
    content_h = row_top + ROW_GAP + row_bottom + LABEL_SPACE + DIM_TOP_MARGIN
    if total_w > rw + 1e-6 or content_h > rh + 1e-6:
        return None
    ox = rx0 + (rw - total_w) / 2.0
    oy = ry0 + (rh - content_h) / 2.0
    bottom_y = oy + LABEL_SPACE
    top_y = bottom_y + row_bottom + ROW_GAP
    col2_x = ox + col1 + COL_GAP
    cell: dict[str, tuple[float, float]] = {
        "top": (ox + (col1 - top_w) / 2.0, top_y + (row_top - top_h) / 2.0),
        "side": (col2_x + (col2 - side_w) / 2.0, top_y + (row_top - side_h) / 2.0),
        "front": (col2_x + (col2 - front_w) / 2.0, bottom_y + (row_bottom - front_h) / 2.0),
    }
    if four:
        cell["front"] = (ox + (col1 - front_w) / 2.0, bottom_y + (row_bottom - front_h) / 2.0)
        cell["isometric"] = (
            col2_x + (col2 - iso_w) / 2.0,
            bottom_y + (row_bottom - iso_h) / 2.0,
        )
    placed: dict[str, dict[str, Any]] = {}
    for name in names:
        view = raw[name]
        minx, miny, maxx, maxy = view["bounds"]
        cx, cy = cell[name]
        width = (maxx - minx) * scale
        height = (maxy - miny) * scale

        def mapper(point: tuple[float, float], _cx: float = cx, _cy: float = cy, _minx: float = minx, _miny: float = miny) -> tuple[float, float]:
            return (_cx + (point[0] - _minx) * scale, _cy + (point[1] - _miny) * scale)

        outline = [[mapper(p) for p in line] for line in view["visible"]]
        placed[name] = {
            "name": name,
            "label": view["label"],
            "outline": outline,
            "hidden": [],
            "bounds": (cx, cy, cx + width, cy + height),
        }
    return {
        "sheet_w": SHEETS[sheet_size][0],
        "sheet_h": SHEETS[sheet_size][1],
        "sheet_size": sheet_size,
        "scale": scale,
        "scale_label": scale_label,
        "footer_h": FOOTER_H[sheet_size],
        "border": BORDER,
        "views": placed,
        "view_order": list(names),
    }


def _layout_views(raw: dict[str, dict[str, Any]], sheet_size: str) -> dict[str, Any]:
    W, H = SHEETS[sheet_size]
    footer_h = FOOTER_H[sheet_size]
    region = (BORDER + 2.0, BORDER + footer_h + 4.0, W - 2.0 * BORDER - 4.0, H - BORDER - (BORDER + footer_h + 4.0))
    for scale, label in SCALE_CANDIDATES:
        if "isometric" in raw:
            layout = _try_layout(raw, sheet_size, scale, label, True, region)
            if layout is not None:
                return layout
        layout = _try_layout(raw, sheet_size, scale, label, False, region)
        if layout is not None:
            return layout
    raise AdapterError("layout_failed", "drawing views do not fit on the selected sheet at any standard scale")


# ---------------------------------------------------------------------------
# Sheet content
# ---------------------------------------------------------------------------
def _fit_text_record(
    texts: list[dict[str, Any]],
    text: str,
    x: float,
    y: float,
    max_w: float,
    base_h: float,
    *,
    anchor: str = "start",
    bold: bool = False,
    color: str = "#000000",
) -> float:
    height = _fit_height(text, max_w, base_h)
    texts.append({
        "text": text,
        "x": round(x, 4),
        "y": round(y, 4),
        "height": round(height, 4),
        "anchor": anchor,
        "bold": bold,
        "color": color,
    })
    return height


def _tolerance_stack(spec: dict[str, Any]) -> dict[str, Any]:
    """Deterministic concept tolerance stack from spec positions and hierarchy."""
    components = spec["components"]
    by_id = {component["id"]: component for component in components}
    depths: dict[str, int] = {}
    for component in components:
        depth = 0
        current = component
        while current["parent"] is not None:
            depth += 1
            current = by_id[current["parent"]]
        depths[component["id"]] = depth

    envelope = spec["envelope_m"]
    axis_defs = (("length", 0, "x"), ("width", 1, "y"), ("height", 2, "z"))
    axes: dict[str, Any] = {}
    all_passed = True

    def contributor(record: tuple[float, str, int, int]) -> dict[str, Any]:
        coord, cid, index, depth = record
        return {
            "component_id": cid,
            "index": index,
            "depth": depth,
            "position_m": round(coord, 9),
            "tolerance_m": round(POSITION_TOLERANCE_M * (depth + 1), 9),
        }

    for name, axis_index, axis_label in axis_defs:
        values: list[tuple[float, str, int, int]] = []
        for component in components:
            position = component["position_m"]
            offset = component["pattern"]["offset_m"]
            count = int(component["pattern"]["count"])
            depth = depths[component["id"]]
            for instance_index in range(count):
                coord = float(position[axis_index]) + instance_index * float(offset[axis_index])
                values.append((coord, component["id"], instance_index, depth))
        min_coord = min(value[0] for value in values)
        max_coord = max(value[0] for value in values)
        min_contributors = sorted(v for v in values if abs(v[0] - min_coord) <= 1e-12)
        max_contributors = sorted(v for v in values if abs(v[0] - max_coord) <= 1e-12)
        min_tolerance = max(POSITION_TOLERANCE_M * (v[3] + 1) for v in min_contributors)
        max_tolerance = max(POSITION_TOLERANCE_M * (v[3] + 1) for v in max_contributors)
        worst_case = min_tolerance + max_tolerance
        rss = math.hypot(min_tolerance, max_tolerance)
        limit = ENVELOPE_STACK_LIMIT_FRACTION * float(envelope[name])
        passed = bool(worst_case <= limit + 1e-12)
        all_passed = all_passed and passed
        axes[name] = {
            "axis": axis_label,
            "envelope_m": round(float(envelope[name]), 9),
            "min_position_m": round(min_coord, 9),
            "max_position_m": round(max_coord, 9),
            "min_contributor_count": len(min_contributors),
            "max_contributor_count": len(max_contributors),
            "min_contributors": [contributor(v) for v in min_contributors[:8]],
            "max_contributors": [contributor(v) for v in max_contributors[:8]],
            "contributors_truncated": len(min_contributors) > 8 or len(max_contributors) > 8,
            "min_contributor_max_depth": max(v[3] for v in min_contributors),
            "max_contributor_max_depth": max(v[3] for v in max_contributors),
            "worst_case_m": round(worst_case, 9),
            "rss_m": round(rss, 9),
            "limit_m": round(limit, 9),
            "passed": passed,
        }

    return {
        "reference_only": True,
        "method": (
            "Expand component patterns in spec order and take the min/max instance position on each axis. "
            "Each contributor has an assumed position tolerance of 0.5 mm per hierarchy link (depth + 1). "
            "Worst case is the sum of the two extreme-face tolerance magnitudes; RSS is their root-sum-square."
        ),
        "assumptions": {
            "position_tolerance_per_hierarchy_link_m": POSITION_TOLERANCE_M,
            "position_tolerance_per_hierarchy_link_mm": POSITION_TOLERANCE_M * 1000.0,
            "limit_fraction_of_envelope": ENVELOPE_STACK_LIMIT_FRACTION,
            "limit_mm_per_m_of_envelope": ENVELOPE_STACK_LIMIT_FRACTION * 1000.0,
            "axis_map": {"length": "x", "width": "y", "height": "z"},
            "concept_only": True,
        },
        "axes": axes,
        "passed": bool(all_passed),
        "note": (
            "REFERENCE ONLY - assumed concept tolerances, not measured production capability, "
            "not a tolerance analysis for manufacture, and not a GD&T standard compliance claim."
        ),
    }


def _gdt(extents: dict[str, float], tolerance_stack: dict[str, Any]) -> dict[str, Any]:
    worst_mm = round(max(float(axis["worst_case_m"]) for axis in tolerance_stack["axes"].values()) * 1000.0, 2)
    rss_mm = round(max(float(axis["rss_m"]) for axis in tolerance_stack["axes"].values()) * 1000.0, 2)
    return {
        "reference_only": True,
        "standard_compliance": "none - concept reference callouts only; not ASME Y14.5 or ISO 1101 certified",
        "datums": [
            {"label": "A", "axis": "x", "description": "X-normal reference plane at x = 0", "reference_plane_m": 0.0},
            {"label": "B", "axis": "y", "description": "Y-normal centre reference plane at y = 0", "reference_plane_m": 0.0},
            {"label": "C", "axis": "z", "description": "Z-normal ground reference plane at z = 0", "reference_plane_m": 0.0},
        ],
        "frames": [
            {
                "feature": "overall envelope profile",
                "control": "profile of a surface (reference)",
                "tolerance_mm": worst_mm,
                "datums": ["A", "B", "C"],
                "text": f"[PROFILE | {worst_mm:.2f} mm | A | B | C] REFERENCE ONLY",
                "reference_only": True,
            },
            {
                "feature": "datum C reference plane flatness",
                "control": "flatness (reference)",
                "tolerance_mm": rss_mm,
                "datums": [],
                "text": f"[FLATNESS | {rss_mm:.2f} mm | C] REFERENCE ONLY",
                "reference_only": True,
            },
        ],
        "note": "REFERENCE ONLY - not ASME Y14.5 or ISO 1101 compliant; not for manufacture.",
    }


def _review_record() -> dict[str, Any]:
    return {
        "checker_approval": "pending",
        "required": True,
        "fields": ["name", "date", "signature"],
        "note": (
            "No human checker has approved this sheet. Approval stays pending until a separate "
            "human sign-off workflow records reviewer identity, date, scope, and artifact hash."
        ),
    }


def _build_sheet(
    layout: dict[str, Any],
    spec: dict[str, Any],
    totals: dict[str, Any],
    cfg: dict[str, str],
    annotations: dict[str, Any],
) -> dict[str, Any]:
    W, H = layout["sheet_w"], layout["sheet_h"]
    border = layout["border"]
    footer_h = layout["footer_h"]
    notes_h = NOTES_H[layout["sheet_size"]]
    title_block_h = footer_h - notes_h
    title_top = border + title_block_h
    notes_top = border + footer_h
    title_x, title_y, title_w, title_h = border, border, (W - 2.0 * border) * 0.55, title_block_h
    split_x = title_x + title_w * 0.58
    bom_x = title_x + title_w + 3.0
    bom_x1 = W - border
    bom_w = bom_x1 - bom_x

    lines: list[dict[str, Any]] = [
        {"points": [(border, border), (W - border, border), (W - border, H - border), (border, H - border)], "layer": "BORDER", "closed": True},
    ]

    # Title block: seven rows.
    row_fracs = (0.18, 0.13, 0.13, 0.13, 0.13, 0.13, 0.17)
    ys = [title_top]
    for frac in row_fracs:
        ys.append(ys[-1] - title_h * frac)
    lines.append({"points": [(title_x, title_y), (title_x + title_w, title_y), (title_x + title_w, title_top), (title_x, title_top)], "layer": "TITLE", "closed": True})
    for yy in ys[1:-1]:
        lines.append({"points": [(title_x, yy), (title_x + title_w, yy)], "layer": "TITLE", "closed": False})
    for index in (1, 2, 3, 5):
        lines.append({"points": [(split_x, ys[index]), (split_x, ys[index + 1])], "layer": "TITLE", "closed": False})

    texts: list[dict[str, Any]] = []

    def row_text(index: int, text: str, x: float, max_w: float, base_h: float, *, anchor: str = "start", bold: bool = False, color: str = "#000000") -> None:
        row_h = ys[index] - ys[index + 1]
        height = _fit_height(text, max_w, min(base_h, row_h * 0.62))
        y = ys[index + 1] + (row_h - height) * 0.5 + height * 0.18
        _fit_text_record(texts, text, x, y, max_w, height, anchor=anchor, bold=bold, color=color)

    pad = 2.5
    full_w = title_w - 2.0 * pad
    left_w = split_x - title_x - 2.0 * pad
    right_x = split_x + pad
    right_w = title_x + title_w - split_x - 2.0 * pad
    env = spec["envelope_m"]
    row_text(0, cfg["title"], title_x + pad, full_w, 4.4, bold=True)
    row_text(1, f"DWG NO: {cfg['drawing_number']}", title_x + pad, left_w, 2.8)
    row_text(1, f"REV: {cfg['revision']}", right_x, right_w, 2.8)
    row_text(2, f"PROJECT: {cfg['project']}", title_x + pad, left_w, 2.8)
    row_text(2, f"SHEET: {cfg['sheet_size']} 1/1", right_x, right_w, 2.8)
    row_text(3, f"ASSEMBLY: {spec['assembly_id']}", title_x + pad, left_w, 2.8)
    row_text(3, f"CLASS: {spec['vehicle_class'].upper()}", right_x, right_w, 2.8)
    row_text(4, f"ENVELOPE L x W x H: {env['length']:.3f} x {env['width']:.3f} x {env['height']:.3f} m", title_x + pad, full_w, 2.8)
    row_text(5, f"NET MASS: {totals['mass_kg']:.2f} kg  INSTANCES: {totals['instance_count']}", title_x + pad, left_w, 2.8)
    row_text(5, f"SCALE: {layout['scale_label']}  UNITS: m", right_x, right_w, 2.8)
    row_text(6, WARNING_TEXT, title_x + pad, full_w, 3.0, bold=True, color="#8b0000")

    # BOM summary table: three columns, one row per subsystem plus header and total.
    subs = sorted(totals["by_subsystem"].items())
    n_rows = 1 + len(subs) + 1
    bom_row_h = title_h / (n_rows + 0.35)
    table_top = title_top - 0.175 * bom_row_h
    x_subs = bom_x
    x_qty = bom_x + 0.58 * bom_w
    x_mass = bom_x + 0.76 * bom_w
    table_bottom = table_top - n_rows * bom_row_h
    lines.append({"points": [(bom_x, table_bottom), (bom_x, table_top), (bom_x1, table_top), (bom_x1, table_bottom)], "layer": "TITLE", "closed": False})
    for i in range(n_rows + 1):
        yy = table_top - i * bom_row_h
        lines.append({"points": [(bom_x, yy), (bom_x1, yy)], "layer": "TITLE", "closed": False})
    for xx in (x_qty, x_mass):
        lines.append({"points": [(xx, table_bottom), (xx, table_top)], "layer": "TITLE", "closed": False})

    def bom_text(row_index: int, text: str, x: float, max_w: float, *, anchor: str = "start", bold: bool = False) -> None:
        row_bottom = table_top - (row_index + 1) * bom_row_h
        height = _fit_height(text, max_w, min(2.5, bom_row_h * 0.62))
        y = row_bottom + (bom_row_h - height) * 0.5 + height * 0.18
        _fit_text_record(texts, text, x, y, max_w, height, anchor=anchor, bold=bold)

    bom_pad = 1.4
    bom_text(0, "SUBSYSTEM", bom_x + bom_pad, x_qty - bom_x - 2.0 * bom_pad, bold=True)
    bom_text(0, "QTY", (x_qty + x_mass) / 2.0, x_mass - x_qty - 2.0 * bom_pad, anchor="middle", bold=True)
    bom_text(0, "MASS kg", bom_x1 - bom_pad, bom_w - 0.76 * bom_w - 2.0 * bom_pad, anchor="end", bold=True)
    for index, (name, row) in enumerate(subs, start=1):
        bom_text(index, name.upper(), bom_x + bom_pad, x_qty - bom_x - 2.0 * bom_pad)
        bom_text(index, str(int(row["quantity"])), (x_qty + x_mass) / 2.0, x_mass - x_qty - 2.0 * bom_pad, anchor="middle")
        bom_text(index, f"{row['mass_kg']:.1f}", bom_x1 - bom_pad, bom_w - 0.76 * bom_w - 2.0 * bom_pad, anchor="end")
    bom_text(n_rows - 1, "TOTAL", bom_x + bom_pad, x_qty - bom_x - 2.0 * bom_pad, bold=True)
    bom_text(n_rows - 1, str(int(totals["instance_count"])), (x_qty + x_mass) / 2.0, x_mass - x_qty - 2.0 * bom_pad, anchor="middle", bold=True)
    bom_text(n_rows - 1, f"{totals['mass_kg']:.1f}", bom_x1 - bom_pad, bom_w - 0.76 * bom_w - 2.0 * bom_pad, anchor="end", bold=True)

    placed_views: list[dict[str, Any]] = []
    for name in layout["view_order"]:
        view = layout["views"][name]
        xmin, ymin, xmax, ymax = view["bounds"]
        label = view["label"]
        _fit_text_record(texts, label, xmin, ymin - 3.1, max(xmax - xmin, 32.0), 2.7, bold=True)
        placed_views.append(view)

    # Overall reference dimensions from measured STEP extents, drawn outside views.
    extents = annotations["extents"]
    top = layout["views"]["top"]["bounds"]
    side = layout["views"]["side"]["bounds"]
    tx0, ty0, tx1, ty1 = top
    sx0, sy0, sx1, sy1 = side

    def add_arrow(x: float, y: float, dx: float, dy: float) -> None:
        length = 2.0
        half = 0.7
        if abs(dx) >= abs(dy):
            sign = 1.0 if dx >= 0 else -1.0
            for spread in (-half, half):
                lines.append({"points": [(x, y), (x + sign * length, y + spread)], "layer": "DIM", "closed": False})
        else:
            sign = 1.0 if dy >= 0 else -1.0
            for spread in (-half, half):
                lines.append({"points": [(x, y), (x + spread, y + sign * length)], "layer": "DIM", "closed": False})

    length_mm = float(extents["length"]) * 1000.0
    width_mm = float(extents["width"]) * 1000.0
    height_mm = float(extents["height"]) * 1000.0
    length_text = f"L = {length_mm:.1f} mm (REF)"
    width_text = f"W = {width_mm:.1f} mm (REF)"
    height_text = f"H = {height_mm:.1f} mm (REF)"

    # Overall length: above the TOP view.
    dim_y = ty1 + 5.0
    lines.append({"points": [(tx0, ty1 + 0.8), (tx0, dim_y + 1.3)], "layer": "DIM", "closed": False})
    lines.append({"points": [(tx1, ty1 + 0.8), (tx1, dim_y + 1.3)], "layer": "DIM", "closed": False})
    lines.append({"points": [(tx0, dim_y), (tx1, dim_y)], "layer": "DIM", "closed": False})
    add_arrow(tx0, dim_y, 1.0, 0.0)
    add_arrow(tx1, dim_y, -1.0, 0.0)
    _fit_text_record(texts, length_text, (tx0 + tx1) / 2.0, dim_y + 1.6, max(tx1 - tx0, 36.0), 2.4, anchor="middle")

    # Overall width: right of the TOP view, using the inter-column gap.
    dim_x = tx1 + 5.0
    lines.append({"points": [(tx1 + 0.8, ty0), (dim_x + 1.3, ty0)], "layer": "DIM", "closed": False})
    lines.append({"points": [(tx1 + 0.8, ty1), (dim_x + 1.3, ty1)], "layer": "DIM", "closed": False})
    lines.append({"points": [(dim_x, ty0), (dim_x, ty1)], "layer": "DIM", "closed": False})
    add_arrow(dim_x, ty0, 0.0, 1.0)
    add_arrow(dim_x, ty1, 0.0, -1.0)
    _fit_text_record(texts, width_text, dim_x + 1.6, ty1 - 3.0, max((sx0 - dim_x) - 2.2, 12.0), 2.4)

    # Overall height: left of the SIDE view, using the inter-column gap.
    hdim_x = sx0 - 5.0
    lines.append({"points": [(sx0 - 0.8, sy0), (hdim_x - 1.3, sy0)], "layer": "DIM", "closed": False})
    lines.append({"points": [(sx0 - 0.8, sy1), (hdim_x - 1.3, sy1)], "layer": "DIM", "closed": False})
    lines.append({"points": [(hdim_x, sy0), (hdim_x, sy1)], "layer": "DIM", "closed": False})
    add_arrow(hdim_x, sy0, 0.0, 1.0)
    add_arrow(hdim_x, sy1, 0.0, -1.0)
    _fit_text_record(texts, height_text, hdim_x - 1.6, sy0 + 3.0, max((hdim_x - tx1) - 2.2, 12.0), 2.4, anchor="end")

    dimensions = [
        {
            "name": "overall_length", "value_m": round(float(extents["length"]), 6),
            "value_mm": round(length_mm, 3), "view": "top", "placement": "above_top_view",
            "text": length_text, "unit": "mm", "reference_only": True,
        },
        {
            "name": "overall_width", "value_m": round(float(extents["width"]), 6),
            "value_mm": round(width_mm, 3), "view": "top", "placement": "right_of_top_view",
            "text": width_text, "unit": "mm", "reference_only": True,
        },
        {
            "name": "overall_height", "value_m": round(float(extents["height"]), 6),
            "value_mm": round(height_mm, 3), "view": "side", "placement": "left_of_side_view",
            "text": height_text, "unit": "mm", "reference_only": True,
        },
    ]

    # Notes strip: reference datum/GD&T, tolerance stack-up, and checker approval.
    notes_y0, notes_y1 = title_top, notes_top
    lines.append({"points": [(border, notes_y0), (border, notes_y1), (W - border, notes_y1), (W - border, notes_y0)], "layer": "NOTES", "closed": False})
    notes_w = W - 2.0 * border
    c1_w = notes_w * 0.38
    c2_w = notes_w * 0.32
    c3_w = notes_w - c1_w - c2_w
    c1_x, c2_x, c3_x = border, border + c1_w, border + c1_w + c2_w
    for xx in (c2_x, c3_x):
        lines.append({"points": [(xx, notes_y0), (xx, notes_y1)], "layer": "NOTES", "closed": False})
    npad = 2.2
    gdt = annotations["gdt"]
    stack = annotations["tolerance_stack"]
    review = annotations["review"]
    review_label = str(review["checker_approval"]).upper()
    top_line = notes_y1 - notes_h * 0.19
    mid_line = notes_y1 - notes_h * 0.40
    low_line = notes_y1 - notes_h * 0.62
    fine_line = notes_y1 - notes_h * 0.83

    def note_text(text: str, x: float, y: float, max_w: float, base_h: float, *, anchor: str = "start", bold: bool = False, color: str = "#000000") -> None:
        _fit_text_record(texts, text, x, y, max_w, base_h, anchor=anchor, bold=bold, color=color)

    # Column 1: datum reference frame and feature control frames.
    note_text("DATUM FRAME / GD&T (REFERENCE ONLY)", c1_x + npad, top_line, c1_w - 2.0 * npad, 2.3, bold=True)
    datums = gdt["datums"]
    note_text(
        "DATUMS: " + "  ".join(f"{d['label']}={d['axis'].upper()}-normal" for d in datums),
        c1_x + npad, mid_line, c1_w - 2.0 * npad, 2.1,
    )
    fcf_text = gdt["frames"][0]["text"]
    fcf_h = notes_h * 0.22
    fcf_y0 = notes_y1 - notes_h * 0.68
    lines.append({"points": [(c1_x + npad, fcf_y0), (c1_x + npad, fcf_y0 + fcf_h), (c1_x + c1_w - npad, fcf_y0 + fcf_h), (c1_x + c1_w - npad, fcf_y0)], "layer": "NOTES", "closed": False})
    note_text(fcf_text, c1_x + npad + 1.0, fcf_y0 + fcf_h * 0.31, c1_w - 2.0 * npad - 2.0, 2.0, bold=True)
    note_text(gdt["frames"][1]["text"], c1_x + npad, fine_line, c1_w - 2.0 * npad, 2.0)
    note_text("NOT ASME Y14.5 / ISO 1101 COMPLIANT", c1_x + npad, fine_line - notes_h * 0.13, c1_w - 2.0 * npad, 1.8, color="#8b0000")

    # Column 2: tolerance stack-up table (worst-case and RSS by axis).
    stack_top = notes_y1 - notes_h * 0.15
    stack_header = notes_y1 - notes_h * 0.33
    stack_note = notes_y1 - notes_h * 0.93
    note_text("TOLERANCE STACK-UP (REFERENCE ONLY)", c2_x + npad, stack_top, c2_w - 2.0 * npad, 2.3, bold=True)
    col_axis = c2_x + npad
    col_wc = c2_x + c2_w * 0.28
    col_rss = c2_x + c2_w * 0.52
    col_lim = c2_x + c2_w * 0.76
    note_text("AXIS", col_axis, stack_header, c2_w * 0.25, 2.0, bold=True)
    note_text("WC mm", col_wc, stack_header, c2_w * 0.23, 2.0, bold=True)
    note_text("RSS mm", col_rss, stack_header, c2_w * 0.23, 2.0, bold=True)
    note_text("LIMIT mm", col_lim, stack_header, c2_w - (col_lim - c2_x) - npad, 2.0, bold=True)
    axes_order = ("length", "width", "height")
    for row, axis_name in enumerate(axes_order):
        axis = stack["axes"][axis_name]
        yy = notes_y1 - notes_h * (0.47 + 0.15 * row)
        note_text(axis_name.upper(), col_axis, yy, c2_w * 0.25, 2.0)
        note_text(f"{float(axis['worst_case_m']) * 1000.0:.2f}", col_wc, yy, c2_w * 0.23, 2.0)
        note_text(f"{float(axis['rss_m']) * 1000.0:.2f}", col_rss, yy, c2_w * 0.23, 2.0)
        note_text(f"{float(axis['limit_m']) * 1000.0:.2f}", col_lim, yy, c2_w - (col_lim - c2_x) - npad, 2.0)
    note_text("ASSUMED +/-0.5 mm/LINK; LIMIT 0.5% ENVELOPE", c2_x + npad, stack_note, c2_w - 2.0 * npad, 1.75)

    # Column 3: checker approval block, always pending.
    note_text(f"CHECKER APPROVAL: {review_label}", c3_x + npad, top_line, c3_w - 2.0 * npad, 2.4, bold=True, color="#8b0000")
    note_text("NAME: ______________________", c3_x + npad, mid_line, c3_w - 2.0 * npad, 2.1)
    note_text("DATE: ______________________", c3_x + npad, low_line, c3_w - 2.0 * npad, 2.1)
    note_text("SIGNATURE: _________________", c3_x + npad, fine_line, c3_w - 2.0 * npad, 2.1)
    note_text("HUMAN SIGN-OFF REQUIRED - NOT FOR MANUFACTURE", c3_x + npad, fine_line - notes_h * 0.14, c3_w - 2.0 * npad, 1.75, bold=True, color="#8b0000")

    return {"lines": lines, "views": placed_views, "texts": texts, "dimensions": dimensions}


# ---------------------------------------------------------------------------
# Renderers
# ---------------------------------------------------------------------------
def _svg_escape(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace('"', "&quot;")


def _render_svg(sheet: dict[str, Any], layout: dict[str, Any], path: Path) -> None:
    W, H = layout["sheet_w"], layout["sheet_h"]
    styles = {
        "OUTLINE": 'stroke="#000000" stroke-width="0.22" fill="none" stroke-linejoin="round" stroke-linecap="round"',
        "BORDER": 'stroke="#000000" stroke-width="0.50" fill="none" stroke-linejoin="round"',
        "TITLE": 'stroke="#000000" stroke-width="0.22" fill="none" stroke-linejoin="round"',
        "NOTES": 'stroke="#000000" stroke-width="0.22" fill="none" stroke-linejoin="round"',
        "DIM": 'stroke="#000000" stroke-width="0.15" fill="none" stroke-linejoin="round" stroke-linecap="round"',
    }
    parts: list[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:g}mm" height="{H:g}mm" viewBox="0 0 {W:g} {H:g}">',
        f'<rect x="0" y="0" width="{W:g}" height="{H:g}" fill="#ffffff"/>',
    ]

    def polyline(points: list[tuple[float, float]], layer: str, closed: bool) -> None:
        if len(points) < 2:
            return
        coords = [f"{x:.4f} {H - y:.4f}" for x, y in points]
        d = "M " + " L ".join(coords) + (" Z" if closed else "")
        parts.append(f'<path d="{d}" {styles[layer]} />')

    for line in sheet["lines"]:
        polyline(line["points"], line["layer"], bool(line["closed"]))
    for view in sheet["views"]:
        for line in view["outline"]:
            polyline(line, "OUTLINE", False)
    for text in sheet["texts"]:
        weight = ' font-weight="bold"' if text.get("bold") else ""
        parts.append(
            f'<text x="{float(text["x"]):.4f}" y="{H - float(text["y"]):.4f}" '
            f'font-family="Helvetica, Arial, sans-serif" font-size="{float(text["height"]):g}"{weight} '
            f'text-anchor="{text.get("anchor", "start")}" fill="{text.get("color", "#000000")}" stroke="none">'
            f'{_svg_escape(text["text"])}</text>'
        )
    parts.append("</svg>")
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


def _pdf_safe(text: str) -> str:
    return text.encode("latin-1", errors="replace").decode("latin-1")


def _render_pdf(sheet: dict[str, Any], layout: dict[str, Any], cfg: dict[str, str], path: Path) -> None:
    from reportlab.lib.units import mm
    from reportlab.pdfgen import canvas as pdf_canvas

    W, H = layout["sheet_w"], layout["sheet_h"]
    c = pdf_canvas.Canvas(str(path), pagesize=(W * mm, H * mm), pageCompression=0, invariant=1)
    c.setTitle(_pdf_safe(f"{cfg['title']} {cfg['drawing_number']} rev {cfg['revision']}"))
    c.setAuthor("loop-engine assembly_draw adapter")
    c.setSubject("Concept assembly general-arrangement drawing from STEP geometry")
    c.setCreator("loop-engine assembly_draw")
    c.setFillColorRGB(1, 1, 1)
    c.rect(0, 0, W * mm, H * mm, stroke=0, fill=1)
    styles = {
        "OUTLINE": ((0, 0, 0), 0.22), "BORDER": ((0, 0, 0), 0.50), "TITLE": ((0, 0, 0), 0.22),
        "NOTES": ((0, 0, 0), 0.22), "DIM": ((0, 0, 0), 0.15),
    }

    def polyline(points: list[tuple[float, float]], layer: str, closed: bool) -> None:
        if len(points) < 2:
            return
        rgb, width = styles[layer]
        c.saveState()
        c.setStrokeColorRGB(*rgb)
        c.setLineWidth(width * mm)
        c.setLineJoin(1)
        c.setLineCap(1)
        p = c.beginPath()
        p.moveTo(points[0][0] * mm, points[0][1] * mm)
        for x, y in points[1:]:
            p.lineTo(x * mm, y * mm)
        if closed:
            p.close()
        c.drawPath(p, stroke=1, fill=0)
        c.restoreState()

    for line in sheet["lines"]:
        polyline(line["points"], line["layer"], bool(line["closed"]))
    for view in sheet["views"]:
        for line in view["outline"]:
            polyline(line, "OUTLINE", False)
    for text in sheet["texts"]:
        color = text.get("color", "#000000")
        try:
            rgb = tuple(int(color[i:i + 2], 16) / 255.0 for i in (1, 3, 5))
        except Exception:  # noqa: BLE001
            rgb = (0.0, 0.0, 0.0)
        c.saveState()
        c.setFillColorRGB(*rgb)
        font = "Helvetica-Bold" if text.get("bold") else "Helvetica"
        c.setFont(font, float(text["height"]) * mm)
        c.translate(float(text["x"]) * mm, float(text["y"]) * mm)
        anchor = text.get("anchor", "start")
        value = _pdf_safe(text["text"])
        if anchor == "middle":
            c.drawCentredString(0, 0, value)
        elif anchor == "end":
            c.drawRightString(0, 0, value)
        else:
            c.drawString(0, 0, value)
        c.restoreState()
    c.showPage()
    c.save()


def _validate_outputs(
    out_dir: Path,
    cfg: dict[str, str],
    spec: dict[str, Any],
    scale_label: str,
    dimensions: list[dict[str, Any]],
) -> dict[str, Any]:
    from pypdf import PdfReader

    svg_path = out_dir / "assembly_drawing.svg"
    pdf_path = out_dir / "assembly_drawing.pdf"
    for path in (svg_path, pdf_path):
        if not path.is_file() or path.stat().st_size == 0:
            raise AdapterError("output_invalid", f"{path.name} was not written")
        if path.stat().st_size > MAX_ARTIFACT_BYTES:
            raise AdapterError("output_too_large", f"{path.name} exceeds {MAX_ARTIFACT_BYTES} bytes")
    try:
        root = ET.fromstring(svg_path.read_bytes())
    except ET.ParseError as exc:
        raise AdapterError("output_invalid", f"assembly_drawing.svg is not valid XML: {exc}") from exc
    paths = sum(1 for element in root.iter() if element.tag.endswith("path"))
    if not root.tag.endswith("svg") or paths < 3:
        raise AdapterError("output_invalid", f"assembly_drawing.svg has only {paths} path element(s)")
    svg_texts = "\n".join((element.text or "") for element in root.iter() if element.tag.endswith("text")).upper()
    dimension_texts = [str(item["text"]) for item in dimensions]
    required_texts = [
        cfg["title"], cfg["drawing_number"], scale_label, WARNING_TEXT,
        spec["assembly_id"], spec["vehicle_class"], "REFERENCE ONLY",
        "CHECKER APPROVAL: PENDING", "TOLERANCE STACK-UP", "DATUM FRAME",
        "NOT ASME Y14.5 / ISO 1101 COMPLIANT", *dimension_texts,
    ]
    for needle in required_texts:
        if needle.upper() not in svg_texts:
            raise AdapterError("output_invalid", f"assembly_drawing.svg is missing text: {needle!r}")

    pdf_bytes = pdf_path.read_bytes()
    if not pdf_bytes.startswith(b"%PDF-"):
        raise AdapterError("output_invalid", "assembly_drawing.pdf does not have a PDF header")
    try:
        reader = PdfReader(str(pdf_path))
        pages = len(reader.pages)
        text = (reader.pages[0].extract_text() or "") if pages else ""
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("output_invalid", f"assembly_drawing.pdf could not be read: {exc}") from exc
    if pages != 1:
        raise AdapterError("output_invalid", f"assembly_drawing.pdf has {pages} pages, expected 1")
    upper = text.upper()
    for needle in required_texts:
        if needle.upper() not in upper:
            raise AdapterError("output_invalid", f"assembly_drawing.pdf is missing extractable text: {needle!r}")
    return {"pdf_pages": pages, "svg_paths": paths, "pdf_text_chars": len(text)}


# ---------------------------------------------------------------------------
# Orchestration
# ---------------------------------------------------------------------------
def _failure(request_id: str, code: str, message: str) -> dict[str, Any]:
    return {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": {"name": "cadquery-ocp+reportlab", "version": "unavailable"},
        "summary": {},
        "artifacts": [],
        "error": {"code": code, "message": message},
    }


def run_adapter(request_path: Path, out_dir: Path) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    _remove_own_outputs(out_dir)
    request_id = ""
    try:
        try:
            raw = json.loads(request_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeError, json.JSONDecodeError) as exc:
            raise AdapterError("malformed_request", f"cannot read request JSON: {exc}") from exc
        if isinstance(raw, dict) and isinstance(raw.get("request_id"), str):
            request_id = raw["request_id"][:128]
        request_id, spec, cfg = _validate_request(raw)
        totals = expected_totals(spec)
        try:
            import cadquery as cq
        except Exception as exc:  # noqa: BLE001
            raise AdapterError("engine_missing", f"CadQuery/OpenCascade is not available: {exc}") from exc
        try:
            import reportlab
        except Exception as exc:  # noqa: BLE001
            raise AdapterError("engine_missing", f"ReportLab is not available: {exc}") from exc

        shape = _load_step_shape(out_dir / "assembly.step")
        box = shape.BoundingBox()
        extents = {
            "length": round(float(box.xlen) / 1000.0, 6),
            "width": round(float(box.ylen) / 1000.0, 6),
            "height": round(float(box.zlen) / 1000.0, 6),
        }
        span_mm = max(float(box.xlen), float(box.ylen), float(box.zlen), 1e-6)
        raw_views = _project_views(shape, include_iso=span_mm <= ISO_SPAN_LIMIT_MM)
        layout = _layout_views(raw_views, cfg["sheet_size"])
        tolerance_stack = _tolerance_stack(spec)
        annotations = {
            "extents": extents,
            "gdt": _gdt(extents, tolerance_stack),
            "tolerance_stack": tolerance_stack,
            "review": _review_record(),
        }
        sheet = _build_sheet(layout, spec, totals, cfg, annotations)

        svg_path = out_dir / "assembly_drawing.svg"
        pdf_path = out_dir / "assembly_drawing.pdf"
        drawing_json_path = out_dir / "assembly_drawing.json"
        _render_svg(sheet, layout, svg_path)
        _render_pdf(sheet, layout, cfg, pdf_path)
        checks = _validate_outputs(out_dir, cfg, spec, layout["scale_label"], sheet["dimensions"])

        files = {
            "svg": _artifact(svg_path, out_dir, "image/svg+xml"),
            "pdf": _artifact(pdf_path, out_dir, "application/pdf"),
        }
        bom_summary = [
            {
                "subsystem": name,
                "quantity": int(row["quantity"]),
                "mass_kg": round(float(row["mass_kg"]), 6),
                "volume_m3": round(float(row["volume_m3"]), 9),
            }
            for name, row in sorted(totals["by_subsystem"].items())
        ]
        drawing_doc = {
            "schema": DRAWING_SCHEMA,
            "assembly_id": spec["assembly_id"],
            "vehicle_class": spec["vehicle_class"],
            "title_block": dict(cfg),
            "sheet_size": cfg["sheet_size"],
            "sheet": {
                "size": cfg["sheet_size"],
                "width_mm": layout["sheet_w"],
                "height_mm": layout["sheet_h"],
                "landscape": True,
                "units": "mm",
            },
            "scale": layout["scale_label"],
            "scale_factor": layout["scale"],
            "units": {"model": "m", "sheet": "mm", "step": "mm"},
            "extents_m": extents,
            "dimensions": sheet["dimensions"],
            "gdt": annotations["gdt"],
            "tolerance_stack": annotations["tolerance_stack"],
            "review": annotations["review"],
            "views": [
                {
                    "name": view["name"],
                    "label": view["label"],
                    "visible_paths": len(view["outline"]),
                    "hidden_paths": len(view["hidden"]),
                    "bounds_mm": [round(float(value), 4) for value in view["bounds"]],
                }
                for view in sheet["views"]
            ],
            "bom_summary": bom_summary,
            "totals": {
                "subsystems": len(bom_summary),
                "component_types": int(totals["component_types"]),
                "instances": int(totals["instance_count"]),
                "mass_kg": round(float(totals["mass_kg"]), 6),
            },
            "files": files,
            "checks": {
                "step_reimported": True,
                "hlr_views": len(sheet["views"]),
                "all_files_exist": True,
                "svg_xml_valid": True,
                "svg_paths": checks["svg_paths"],
                "pdf_pages": checks["pdf_pages"],
                "pdf_text_readable": True,
                "dimensions_annotated": len(sheet["dimensions"]) == 3,
                "tolerance_stack_computed": bool(annotations["tolerance_stack"]["axes"]),
                "checker_approval_pending": annotations["review"]["checker_approval"] == "pending",
            },
            "warning": WARNING_LONG,
            "limits": [
                "Concept general-arrangement drawing from simplified vehicle geometry; not an OEM drawing or manufacturing release.",
                "Overall L/W/H and tolerance values are REFERENCE ONLY. GD&T-style datum and feature control frames are concept callouts, not ASME Y14.5 or ISO 1101 compliant.",
                "Tolerance stack-up uses assumed concept position tolerances (0.5 mm per hierarchy link) and a 0.5% envelope limit; it is not measured production capability or a certified tolerance analysis.",
                "Visible-edge hidden-line-removal views only; no section views, welding symbols, assembly process instructions, or full GD&T definition.",
                "Checker approval is PENDING and requires separate human sign-off; no human checker or stress authority has approved this sheet.",
                "BOM summary and net mass come from the validated AssemblySpec component list and nominal material densities, not from weighed parts.",
            ],
        }
        _write_json(drawing_json_path, drawing_doc)

        artifacts = [
            _artifact(svg_path, out_dir, "image/svg+xml"),
            _artifact(pdf_path, out_dir, "application/pdf"),
            _artifact(drawing_json_path, out_dir, "application/json"),
        ]
        result = {
            "schema": RESULT_SCHEMA,
            "request_id": request_id,
            "adapter": ADAPTER,
            "status": "passed",
            "engine": {
                "name": "cadquery-ocp+reportlab",
                "version": f"{getattr(cq, '__version__', 'unknown')}+{getattr(reportlab, 'Version', 'unknown')}",
            },
            "summary": {
                "sheet_size": cfg["sheet_size"],
                "scale": layout["scale_label"],
                "view_count": len(sheet["views"]),
                "visible_paths": sum(len(view["outline"]) for view in sheet["views"]),
                "instance_count": int(totals["instance_count"]),
                "mass_kg": round(float(totals["mass_kg"]), 6),
                "dimensions": len(sheet["dimensions"]),
                "tolerance_stack_passed": annotations["tolerance_stack"]["passed"],
                "checker_approval": annotations["review"]["checker_approval"],
                "warning": WARNING_LONG,
            },
            "artifacts": artifacts,
            "error": None,
        }
        _write_json(out_dir / "result.json", result)
        return result
    except AdapterError as exc:
        _remove_own_outputs(out_dir)
        result = _failure(request_id, exc.code, exc.message)
        _write_json(out_dir / "result.json", result)
        return result
    except Exception as exc:  # noqa: BLE001 - fail closed with a stable error code
        _remove_own_outputs(out_dir)
        result = _failure(request_id, "internal_error", f"{type(exc).__name__}: {exc}")
        _write_json(out_dir / "result.json", result)
        return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate a concept assembly general-arrangement drawing from STEP geometry")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON file")
    parser.add_argument("--out", required=True, help="Job directory containing assembly.step")
    args = parser.parse_args(argv)
    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"assembly_draw: cannot create output directory: {exc}", file=sys.stderr)
        return 2
    result = run_adapter(Path(args.request), out_dir)
    if result["status"] == "passed":
        return 0
    code = (result.get("error") or {}).get("code", "")
    print(f"assembly_draw failed [{code}]: {(result.get('error') or {}).get('message', '')}", file=sys.stderr)
    return 2 if code in ("malformed_request", "engine_missing") else 0


if __name__ == "__main__":
    raise SystemExit(main())
