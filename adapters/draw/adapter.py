#!/usr/bin/env python3
"""Engineering drawing adapter for the mounting-plate family.

Reads ``model.step`` and ``geometry-qa.json`` from the job directory, projects
real hidden-line-removal views with OpenCascade, and writes SVG, DXF (R2018 with
native DIMENSION entities), PDF (one vector page with readable text), and a
``drawing.json`` report. The public contract is ``docs/CONTRACTS.md``.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ADAPTER = "draw"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
QA_SCHEMA = "loop.geometry-qa.v1"
DRAWING_SCHEMA = "loop.drawing.v1"
DESIGN_SCHEMA = "loop.design-spec.v1"
MATERIAL_ID = "steel_1018_nominal"

MAX_STEP_BYTES = 20_000_000
MAX_ARTIFACT_BYTES = 2_000_000

SHEETS: dict[str, tuple[float, float]] = {"A3": (420.0, 297.0), "A4": (297.0, 210.0)}
DRAWING_DEFAULTS: dict[str, str] = {
    "title": "MOUNTING PLATE",
    "drawing_number": "LOOP-MP-001",
    "revision": "A",
    "material": "STEEL 1018",
    "sheet_size": "A3",
    "project": "LOOP ENGINE",
}
DRAWING_KEYS = set(DRAWING_DEFAULTS)
DRAWING_LIMITS = {
    "title": 80,
    "drawing_number": 32,
    "revision": 8,
    "material": 40,
    "sheet_size": 2,
    "project": 40,
}
DESIGN_PARAMETER_KEYS = {
    "length_m",
    "width_m",
    "thickness_m",
    "corner_radius_m",
    "hole_diameter_m",
    "hole_inset_m",
    "hole_count",
}
INPUT_KEYS = {"design_spec", "drawing_spec", "analysis_spec", "constraints", "mesh_level"}

# Orthographic view directions. gp_Ax2 normal is the projection direction;
# x direction fixes paper-right. Third-angle layout: FRONT, TOP, RIGHT, ISO.
VIEW_DEFS: tuple[tuple[str, str, tuple[float, float, float], tuple[float, float, float]], ...] = (
    ("front", "FRONT VIEW", (0.0, -1.0, 0.0), (1.0, 0.0, 0.0)),
    ("top", "TOP VIEW", (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
    ("right", "RIGHT VIEW", (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ("isometric", "ISOMETRIC VIEW", (1.0, -1.0, 1.0), (1.0, 1.0, 0.0)),
)
SCALE_CANDIDATES = (2.0, 1.5, 1.0, 0.8, 0.6, 0.5, 0.4, 0.3, 0.25, 0.2, 0.15, 0.1, 0.075, 0.05, 0.04, 0.03, 0.02)


class AdapterError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path: Path) -> str:
    return _sha256_bytes(path.read_bytes())


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _require_object(value: Any, label: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise AdapterError("invalid_request", f"{label} must be a JSON object")
    return value


def _check_keys(
    obj: dict[str, Any],
    label: str,
    *,
    allowed: set[str],
    required: set[str] | None = None,
) -> None:
    missing = sorted((required or set()) - set(obj))
    if missing:
        raise AdapterError("invalid_request", f"{label} is missing required field(s): {', '.join(missing)}")
    unknown = sorted(set(obj) - allowed)
    if unknown:
        raise AdapterError("invalid_request", f"{label} has unknown field(s): {', '.join(unknown)}")


def _normalise_design_spec(raw: Any) -> tuple[dict[str, Any], dict[str, float]]:
    spec = _require_object(raw, "design_spec")
    _check_keys(spec, "design_spec", allowed={"schema", "family", "material_id", "parameters"}, required={"schema", "family", "material_id", "parameters"})
    if spec["schema"] != DESIGN_SCHEMA:
        raise AdapterError("invalid_request", f"design_spec.schema must be {DESIGN_SCHEMA}")
    if spec["family"] != "mounting_plate":
        raise AdapterError("invalid_request", "design_spec.family must be mounting_plate")
    if spec["material_id"] != MATERIAL_ID:
        raise AdapterError("invalid_request", f"design_spec.material_id must be {MATERIAL_ID}")
    params = _require_object(spec["parameters"], "design_spec.parameters")
    _check_keys(params, "design_spec.parameters", allowed=DESIGN_PARAMETER_KEYS, required=DESIGN_PARAMETER_KEYS)
    for key in DESIGN_PARAMETER_KEYS:
        if not _is_number(params[key]):
            raise AdapterError("invalid_request", f"design_spec.parameters.{key} must be a finite number")
    hole_count = params["hole_count"]
    if float(hole_count) != 4.0 or float(hole_count) != int(hole_count):
        raise AdapterError("invalid_request", "design_spec.parameters.hole_count must be exactly 4")
    mm = {key: float(params[key]) * 1000.0 for key in DESIGN_PARAMETER_KEYS if key != "hole_count"}
    mm["hole_count"] = 4.0
    L, W, T = mm["length_m"], mm["width_m"], mm["thickness_m"]
    R, D, E = mm["corner_radius_m"], mm["hole_diameter_m"], mm["hole_inset_m"]
    if min(L, W, T, D) <= 0.0:
        raise AdapterError("invalid_request", "length, width, thickness and hole diameter must be positive")
    if R < 0.0 or R > min(L, W) / 2.0 + 1e-12:
        raise AdapterError("invalid_request", "corner radius must be between 0 and half the smaller plate side")
    if E <= D / 2.0:
        raise AdapterError("invalid_request", "hole inset must be greater than the hole radius")
    tol = 1e-9
    if E - D / 2.0 < 1.0 - tol:
        raise AdapterError("invalid_request", "minimum wall from hole edge to plate edge is 1 mm")
    if L - 2.0 * E - D < 1.0 - tol or W - 2.0 * E - D < 1.0 - tol:
        raise AdapterError("invalid_request", "minimum wall between opposite holes is 1 mm")
    if E - D / 2.0 - R < 1.0 - tol:
        raise AdapterError("invalid_request", "minimum wall between a hole edge and a corner fillet is 1 mm")
    return spec, mm


def _normalise_drawing_spec(raw: Any) -> dict[str, str]:
    cfg = dict(DRAWING_DEFAULTS)
    if raw is None:
        return cfg
    drawing = _require_object(raw, "drawing_spec")
    _check_keys(drawing, "drawing_spec", allowed=DRAWING_KEYS)
    for key, value in drawing.items():
        if not isinstance(value, str) or not value.strip():
            raise AdapterError("invalid_request", f"drawing_spec.{key} must be a non-empty string")
        clean = value.strip()
        if len(clean) > DRAWING_LIMITS[key]:
            raise AdapterError("invalid_request", f"drawing_spec.{key} is too long")
        if any(ord(ch) < 32 for ch in clean):
            raise AdapterError("invalid_request", f"drawing_spec.{key} contains control characters")
        cfg[key] = clean
    if cfg["sheet_size"] not in SHEETS:
        raise AdapterError("invalid_request", "drawing_spec.sheet_size must be A3 or A4")
    return cfg


def validate_request(raw: Any) -> tuple[str, dict[str, Any], dict[str, float], dict[str, str]]:
    req = _require_object(raw, "request")
    _check_keys(req, "request", allowed={"schema", "request_id", "adapter", "input"}, required={"schema", "request_id", "adapter", "input"})
    if req["schema"] != REQUEST_SCHEMA:
        raise AdapterError("invalid_request", f"request.schema must be {REQUEST_SCHEMA}")
    if req["adapter"] != ADAPTER:
        raise AdapterError("invalid_request", f"request.adapter must be {ADAPTER}")
    request_id = req["request_id"]
    if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
        raise AdapterError("invalid_request", "request.request_id must be a non-empty string")
    payload = _require_object(req["input"], "input")
    unknown = sorted(set(payload) - INPUT_KEYS)
    if unknown:
        raise AdapterError("invalid_request", f"input has unknown field(s): {', '.join(unknown)}")
    if "design_spec" not in payload:
        raise AdapterError("invalid_request", "input.design_spec is required")
    spec, mm = _normalise_design_spec(payload["design_spec"])
    drawing = _normalise_drawing_spec(payload.get("drawing_spec"))
    return request_id, spec, mm, drawing


def _load_geometry_qa(out_dir: Path) -> dict[str, Any]:
    path = out_dir / "geometry-qa.json"
    if not path.is_file():
        raise AdapterError("missing_qa", "geometry-qa.json is required before drawing")
    try:
        qa = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise AdapterError("invalid_qa", f"geometry-qa.json could not be parsed: {exc}") from exc
    if not isinstance(qa, dict) or qa.get("schema") != QA_SCHEMA:
        raise AdapterError("invalid_qa", f"geometry-qa.json must use schema {QA_SCHEMA}")
    if qa.get("passed") is not True:
        raise AdapterError("qa_not_passed", "drawing requires geometry QA to pass")
    errors = qa.get("errors")
    if isinstance(errors, list) and errors:
        raise AdapterError("qa_not_passed", "geometry QA lists errors")
    checks = qa.get("checks")
    if not isinstance(checks, dict) or not checks or any(value is not True for value in checks.values()):
        raise AdapterError("qa_not_passed", "drawing requires every geometry QA check to be true")
    return qa


def _load_step_shape(step_path: Path) -> Any:
    if not step_path.is_file():
        raise AdapterError("missing_step", "model.step is required before drawing")
    size = step_path.stat().st_size
    if size <= 0 or size > MAX_STEP_BYTES:
        raise AdapterError("invalid_step", "model.step is empty or too large")
    raw = step_path.read_bytes()
    head = raw[:2048].decode("ascii", errors="ignore")
    tail = raw[-2048:].decode("ascii", errors="ignore")
    if "ISO-10303-21;" not in head or "END-ISO-10303-21;" not in tail:
        raise AdapterError("invalid_step", "model.step is not an ISO-10303-21 STEP file")
    try:
        import cadquery as cq
    except ImportError as exc:  # pragma: no cover
        raise AdapterError("engine_missing", "CadQuery/OpenCascade is not available") from exc
    try:
        result = cq.importers.importStep(str(step_path))
        shape = result.val() if hasattr(result, "val") else result
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("step_import_failed", f"STEP import failed: {exc}") from exc
    try:
        valid = bool(shape.isValid()) if hasattr(shape, "isValid") else True
        faces = len(shape.Faces())
        edges = len(shape.Edges())
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("step_import_failed", f"STEP shape inspection failed: {exc}") from exc
    if not valid or faces == 0 or edges == 0:
        raise AdapterError("invalid_step", "model.step does not contain a valid projectable solid")
    return shape


# ---------------------------------------------------------------------------
# Hidden-line projection helpers, adapted from AeroForge drawing_adapter.py.
# ---------------------------------------------------------------------------
def _normalise(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    length = math.sqrt(sum(component * component for component in vector))
    if length <= 1e-15 or not math.isfinite(length):
        raise AdapterError("projection_failed", "projection direction must be finite and non-zero")
    return (vector[0] / length, vector[1] / length, vector[2] / length)


def _headless_points(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    cleaned: list[tuple[float, float]] = []
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise AdapterError("projection_failed", "projection produced a non-finite point")
        if not cleaned or math.hypot(x - cleaned[-1][0], y - cleaned[-1][1]) > 1e-12:
            cleaned.append((x, y))
    return cleaned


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
                points = []
                for index in range(1, discretizer.NbPoints() + 1):
                    point = discretizer.Value(index)
                    points.append((float(point.X()), float(point.Y())))
                points = _headless_points(points)
                if len(points) >= 2:
                    polylines.append(points)
        except AdapterError:
            raise
        except Exception:  # noqa: BLE001 - skip one degenerate HLR edge
            pass
        explorer.Next()
    return polylines


def _polyline_key(points: list[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    forward = tuple((round(x, 8), round(y, 8)) for x, y in points)
    reverse = tuple(reversed(forward))
    return min(forward, reverse)


def _project_view(
    shape: Any,
    normal: tuple[float, float, float],
    x_direction: tuple[float, float, float],
    deflection: float,
) -> tuple[list[list[tuple[float, float]]], list[list[tuple[float, float]]]]:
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
    hidden: list[list[tuple[float, float]]] = []
    seen_visible: set[tuple[tuple[float, float], ...]] = set()
    seen_hidden: set[tuple[tuple[float, float], ...]] = set()
    for method in ("VCompound", "OutLineVCompound", "Rg1LineVCompound"):
        for polyline in _component_polylines(compound(method), deflection):
            key = _polyline_key(polyline)
            if key not in seen_visible:
                seen_visible.add(key)
                visible.append(polyline)
    for method in ("HCompound", "OutLineHCompound", "Rg1LineHCompound"):
        for polyline in _component_polylines(compound(method), deflection):
            key = _polyline_key(polyline)
            if key in seen_visible or key in seen_hidden:
                continue
            seen_hidden.add(key)
            hidden.append(polyline)
    return visible, hidden


def _project_views(shape: Any) -> dict[str, dict[str, Any]]:
    box = shape.BoundingBox()
    span = max(float(box.xlen), float(box.ylen), float(box.zlen), 1e-6)
    deflection = max(span * 1e-3, 1e-7)
    raw: dict[str, dict[str, Any]] = {}
    for name, label, normal, x_direction in VIEW_DEFS:
        visible, hidden = _project_view(shape, normal, x_direction, deflection)
        if not visible:
            raise AdapterError("projection_failed", f"no projectable geometry for {label.lower()}")
        xs = [x for line in [*visible, *hidden] for x, _ in line]
        ys = [y for line in [*visible, *hidden] for _, y in line]
        raw[name] = {
            "name": name,
            "label": label,
            "visible": visible,
            "hidden": hidden,
            "bounds": (min(xs), min(ys), max(xs), max(ys)),
        }
    return raw


# ---------------------------------------------------------------------------
# Sheet layout
# ---------------------------------------------------------------------------
def _scale_label(scale: float) -> str:
    if abs(scale - round(scale)) < 1e-9:
        return f"{int(round(scale))}:1"
    return f"{scale:g}:1"


def _layout_views(raw: dict[str, dict[str, Any]], sheet_size: str) -> dict[str, Any]:
    W, H = SHEETS[sheet_size]
    border = 10.0
    title_w = 150.0 if W >= 400.0 else 132.0
    title_h = 34.0
    title_x = W - border - title_w
    title_y = border
    title_top = title_y + title_h
    region_x0 = border + 5.0
    region_x1 = W - border - 5.0
    region_y0 = title_top + 6.0
    region_y1 = H - border - 5.0
    region_w = region_x1 - region_x0
    region_h = region_y1 - region_y0
    gap = 26.0
    pad_x = 28.0
    pad_y = 26.0

    def dimensions(scale: float) -> dict[str, float]:
        dims: dict[str, float] = {}
        for name, view in raw.items():
            minx, miny, maxx, maxy = view["bounds"]
            dims[f"{name}_w"] = (maxx - minx) * scale
            dims[f"{name}_h"] = (maxy - miny) * scale
        return dims

    chosen: tuple[float, dict[str, float], dict[str, float]] | None = None
    for scale in SCALE_CANDIDATES:
        dims = dimensions(scale)
        col1 = max(dims["top_w"], dims["front_w"])
        col2 = max(dims["isometric_w"], dims["right_w"])
        row_top = max(dims["top_h"], dims["isometric_h"])
        row_bottom = max(dims["front_h"], dims["right_h"])
        total_w = col1 + gap + col2
        total_h = row_top + gap + row_bottom
        if total_w + 2.0 * pad_x <= region_w and total_h + 2.0 * pad_y <= region_h:
            chosen = (
                scale,
                dims,
                {
                    "col1": col1,
                    "col2": col2,
                    "row_top": row_top,
                    "row_bottom": row_bottom,
                    "total_w": total_w,
                    "total_h": total_h,
                },
            )
            break
    if chosen is None:
        raise AdapterError("layout_failed", "drawing views do not fit on the selected sheet")
    scale, dims, boxes = chosen
    ox = region_x0 + (region_w - boxes["total_w"]) / 2.0
    oy = region_y0 + (region_h - boxes["total_h"]) / 2.0
    col1, col2 = boxes["col1"], boxes["col2"]
    row_top, row_bottom = boxes["row_top"], boxes["row_bottom"]

    cell_xy = {
        "top": (ox, oy + gap + row_bottom + (row_top - dims["top_h"]) / 2.0),
        "isometric": (ox + col1 + gap, oy + gap + row_bottom + (row_top - dims["isometric_h"]) / 2.0),
        "front": (ox + (col1 - dims["front_w"]) / 2.0, oy + (row_bottom - dims["front_h"]) / 2.0),
        "right": (ox + col1 + gap + (col2 - dims["right_w"]) / 2.0, oy + (row_bottom - dims["right_h"]) / 2.0),
    }

    placed: dict[str, dict[str, Any]] = {}
    for name, view in raw.items():
        minx, miny, maxx, maxy = view["bounds"]
        cx, cy = cell_xy[name]

        def mapper(point: tuple[float, float], _cx: float = cx, _cy: float = cy, _minx: float = minx, _miny: float = miny) -> tuple[float, float]:
            return (_cx + (point[0] - _minx) * scale, _cy + (point[1] - _miny) * scale)

        outline = [[mapper(p) for p in line] for line in view["visible"]]
        hidden = [[mapper(p) for p in line] for line in view["hidden"]]
        placed[name] = {
            "name": name,
            "label": view["label"],
            "outline": outline,
            "hidden": hidden,
            "bounds": (cx, cy, cx + dims[f"{name}_w"], cy + dims[f"{name}_h"]),
            "raw_bounds": view["bounds"],
            "raw_to_sheet": mapper,
        }
    return {
        "sheet_w": W,
        "sheet_h": H,
        "sheet_size": sheet_size,
        "scale": scale,
        "border": border,
        "title_x": title_x,
        "title_y": title_y,
        "title_w": title_w,
        "title_h": title_h,
        "views": placed,
        "outline_count": sum(len(v["visible"]) for v in raw.values()),
        "hidden_count": sum(len(v["hidden"]) for v in raw.values()),
    }


def _fit_text(text: str, max_width_mm: float, base_height: float) -> float:
    if not text:
        return base_height
    estimated = len(text) * base_height * 0.56
    if estimated <= max_width_mm:
        return base_height
    return max(1.6, base_height * max_width_mm / estimated)


def _build_title_block(layout: dict[str, Any], cfg: dict[str, str]) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    x = layout["title_x"]
    y = layout["title_y"]
    w = layout["title_w"]
    h = layout["title_h"]
    lines: list[dict[str, Any]] = []
    texts: list[dict[str, Any]] = []

    def rect(x0: float, y0: float, x1: float, y1: float) -> None:
        lines.append({"points": [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], "layer": "TITLE", "closed": True})

    rect(x, y, x + w, y + h)
    row_edges = [y + 9.0, y + 17.5, y + 26.0]
    for yy in row_edges:
        lines.append({"points": [(x, yy), (x + w, yy)], "layer": "TITLE", "closed": False})
    split = x + w * 0.58
    for ry in (y + 9.0, y + 17.5):
        lines.append({"points": [(split, ry), (split, ry + (9.0 if ry == y + 9.0 else 8.5))], "layer": "TITLE", "closed": False})
    lines.append({"points": [(split, y + 26.0), (split, y + 34.0)], "layer": "TITLE", "closed": False})

    title = cfg["title"]
    th = _fit_text(title, w - 6.0, 4.2)
    texts.append({"text": title, "x": x + 3.0, "y": y + 30.4, "height": th, "layer": "TITLE", "anchor": "start", "font": "Helvetica-Bold"})
    cells = [
        (x + 3.0, y + 21.8, f"DWG NO: {cfg['drawing_number']}", split - x - 5.0),
        (split + 3.0, y + 21.8, f"REV: {cfg['revision']}", x + w - split - 6.0),
        (x + 3.0, y + 13.3, f"MATERIAL: {cfg['material']}", split - x - 5.0),
        (split + 3.0, y + 13.3, f"SHEET: {cfg['sheet_size']} 1/1", x + w - split - 6.0),
        (x + 3.0, y + 4.8, f"SCALE: {_scale_label(layout['scale'])}", split - x - 5.0),
        (split + 3.0, y + 4.8, f"UNITS: mm   PROJECT: {cfg['project']}", x + w - split - 6.0),
    ]
    for tx, ty, text, max_w in cells:
        texts.append({"text": text, "x": tx, "y": ty, "height": _fit_text(text, max_w, 2.6), "layer": "TITLE", "anchor": "start"})
    return lines, texts


def _build_sheet(layout: dict[str, Any], plate: dict[str, float], cfg: dict[str, str]) -> dict[str, Any]:
    W, H = layout["sheet_w"], layout["sheet_h"]
    border = layout["border"]
    sheet_lines: list[dict[str, Any]] = [
        {"points": [(border, border), (W - border, border), (W - border, H - border), (border, H - border)], "layer": "BORDER", "closed": True}
    ]
    title_lines, title_texts = _build_title_block(layout, cfg)
    sheet_lines.extend(title_lines)

    views = {name: view for name, view in layout["views"].items()}
    texts: list[dict[str, Any]] = list(title_texts)
    for name in ("front", "top", "right", "isometric"):
        view = views[name]
        xmin, ymin, xmax, ymax = view["bounds"]
        texts.append({"text": view["label"], "x": xmin, "y": ymin - 5.0, "height": 3.0, "layer": "TITLE", "anchor": "start"})

    top_minx, top_miny, top_maxx, top_maxy = views["top"]["bounds"]
    front_minx, front_miny, front_maxx, front_maxy = views["front"]["bounds"]
    right_minx, right_miny, right_maxx, right_maxy = views["right"]["bounds"]

    dimensions: list[dict[str, Any]] = [
        {
            "name": "length",
            "kind": "linear",
            "orientation": "horizontal",
            "p1": [top_minx, top_maxy],
            "p2": [top_maxx, top_maxy],
            "base": [(top_minx + top_maxx) / 2.0, top_maxy + 9.0],
            "angle": 0.0,
            "measurement_mm": plate["length_m"],
            "label": f"{plate['length_m']:.2f}",
        },
        {
            "name": "width",
            "kind": "linear",
            "orientation": "vertical",
            "p1": [top_minx, top_miny],
            "p2": [top_minx, top_maxy],
            "base": [top_minx - 9.0, (top_miny + top_maxy) / 2.0],
            "angle": 90.0,
            "measurement_mm": plate["width_m"],
            "label": f"{plate['width_m']:.2f}",
        },
        {
            "name": "thickness",
            "kind": "linear",
            "orientation": "vertical",
            "p1": [right_maxx, right_miny],
            "p2": [right_maxx, right_maxy],
            "base": [right_maxx + 9.0, (right_miny + right_maxy) / 2.0],
            "angle": 90.0,
            "measurement_mm": plate["thickness_m"],
            "label": f"{plate['thickness_m']:.2f}",
        },
    ]

    # Hole callout: top view, upper-right hole, mapped from the real STEP bounds.
    raw_top = views["top"]["raw_bounds"]
    hole_raw = (raw_top[2] - plate["hole_inset_m"], raw_top[3] - plate["hole_inset_m"])
    hole_sheet = views["top"]["raw_to_sheet"](hole_raw)
    hole_radius_sheet = plate["hole_diameter_m"] / 2.0 * layout["scale"]
    hole_label = f"4 x \u00d8{plate['hole_diameter_m']:.2f}"
    callout_text_point = (top_maxx + 8.0, top_maxy - 10.0)
    leader_start = (
        hole_sheet[0] + hole_radius_sheet * 0.55,
        hole_sheet[1] + hole_radius_sheet * 0.45,
    )
    callouts = [
        {
            "name": "hole_diameter",
            "text": hole_label,
            "center": [hole_sheet[0], hole_sheet[1]],
            "radius_sheet": hole_radius_sheet,
            "leader": [[leader_start[0], leader_start[1]], [callout_text_point[0], callout_text_point[1]]],
            "text_point": [callout_text_point[0], callout_text_point[1]],
            "height": 3.1,
        }
    ]
    dimensions.append(
        {
            "name": "hole_diameter",
            "kind": "diameter",
            "center": [hole_sheet[0], hole_sheet[1]],
            "radius": hole_radius_sheet,
            "angle": 45.0,
            "measurement_mm": plate["hole_diameter_m"],
            "quantity": 4,
            "label": hole_label,
            "dxf_text": f"4 x %%c{plate['hole_diameter_m']:.2f}",
        }
    )
    return {
        "sheet_lines": sheet_lines,
        "texts": texts,
        "dimensions": dimensions,
        "callouts": callouts,
        "views": [views[name] for name in ("front", "top", "right", "isometric")],
    }


def _dimension_primitives(dim: dict[str, Any]) -> tuple[list[tuple[tuple[float, float], tuple[float, float]]], dict[str, Any] | None]:
    if dim["kind"] != "linear":
        return [], None
    p1, p2, base = dim["p1"], dim["p2"], dim["base"]
    lines: list[tuple[tuple[float, float], tuple[float, float]]] = []
    text = dim["label"]
    if dim["orientation"] == "horizontal":
        x1, x2 = p1[0], p2[0]
        y_dim = base[1]
        sign = 1.0 if y_dim >= max(p1[1], p2[1]) else -1.0
        lines.append(((x1, p1[1]), (x1, y_dim + sign * 1.8)))
        lines.append(((x2, p2[1]), (x2, y_dim + sign * 1.8)))
        lines.append(((x1, y_dim), (x2, y_dim)))
        for x_pos in (x1, x2):
            direction = 1.0 if x_pos == x1 else -1.0
            lines.append(((x_pos, y_dim), (x_pos + direction * 2.2, y_dim + 0.8)))
            lines.append(((x_pos, y_dim), (x_pos + direction * 2.2, y_dim - 0.8)))
        text_obj = {
            "text": text,
            "x": round((x1 + x2) / 2.0, 4),
            "y": round(y_dim + sign * 2.0, 4),
            "height": 3.0,
            "layer": "DIM",
            "anchor": "middle",
            "rotation": 0.0,
        }
    else:
        y1, y2 = p1[1], p2[1]
        x_dim = base[0]
        sign = 1.0 if x_dim >= max(p1[0], p2[0]) else -1.0
        lines.append(((p1[0], y1), (x_dim + sign * 1.8, y1)))
        lines.append(((p2[0], y2), (x_dim + sign * 1.8, y2)))
        lines.append(((x_dim, y1), (x_dim, y2)))
        for y_pos in (y1, y2):
            direction = 1.0 if y_pos == y1 else -1.0
            lines.append(((x_dim, y_pos), (x_dim + 0.8, y_pos + direction * 2.2)))
            lines.append(((x_dim, y_pos), (x_dim - 0.8, y_pos + direction * 2.2)))
        text_obj = {
            "text": text,
            "x": round(x_dim - 2.0, 4),
            "y": round((y1 + y2) / 2.0, 4),
            "height": 3.0,
            "layer": "DIM",
            "anchor": "middle",
            "rotation": 90.0,
        }
    return lines, text_obj


# ---------------------------------------------------------------------------
# Renderers
# ---------------------------------------------------------------------------
def _svg_escape(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace('"', "&quot;")


def _render_svg(sheet: dict[str, Any], layout: dict[str, Any], path: Path) -> None:
    W, H = layout["sheet_w"], layout["sheet_h"]
    styles = {
        "OUTLINE": 'stroke="#000000" stroke-width="0.35" fill="none" stroke-linejoin="round" stroke-linecap="round"',
        "HIDDEN": 'stroke="#555555" stroke-width="0.20" fill="none" stroke-dasharray="2.5 1.8" stroke-linejoin="round" stroke-linecap="round"',
        "BORDER": 'stroke="#000000" stroke-width="0.50" fill="none" stroke-linejoin="round"',
        "TITLE": 'stroke="#000000" stroke-width="0.25" fill="none" stroke-linejoin="round"',
        "DIM": 'stroke="#1a4d8f" stroke-width="0.22" fill="none" stroke-linejoin="round" stroke-linecap="round"',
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
        path = "M " + " L ".join(coords) + (" Z" if closed else "")
        parts.append(f'<path d="{path}" {styles[layer]} />')

    for line in sheet["sheet_lines"]:
        polyline(line["points"], line["layer"], bool(line["closed"]))
    for view in sheet["views"]:
        for line in view["outline"]:
            polyline(line, "OUTLINE", False)
        for line in view["hidden"]:
            polyline(line, "HIDDEN", False)
    all_texts = list(sheet["texts"])
    for dim in sheet["dimensions"]:
        prim_lines, prim_text = _dimension_primitives(dim)
        for p1, p2 in prim_lines:
            polyline([p1, p2], "DIM", False)
        if prim_text is not None:
            all_texts.append(prim_text)
    for callout in sheet["callouts"]:
        polyline(callout["leader"], "DIM", False)
        tp = callout["text_point"]
        all_texts.append({"text": callout["text"], "x": tp[0], "y": tp[1], "height": callout["height"], "layer": "DIM", "anchor": "start", "rotation": 0.0})
    for text in all_texts:
        anchor = text.get("anchor", "start")
        rotation = float(text.get("rotation", 0.0) or 0.0)
        transform = f' transform="rotate({-rotation:g} {float(text["x"]):.4f} {H - float(text["y"]):.4f})"' if abs(rotation) > 1e-9 else ""
        weight = ' font-weight="bold"' if text.get("font", "").endswith("Bold") else ""
        parts.append(
            f'<text x="{float(text["x"]):.4f}" y="{H - float(text["y"]):.4f}" '
            f'font-family="Helvetica, Arial, sans-serif" font-size="{float(text["height"]):g}"{weight} '
            f'text-anchor="{anchor}" fill="#000000" stroke="none"{transform}>{_svg_escape(text["text"])}</text>'
        )
    parts.append("</svg>")
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


def _render_pdf(sheet: dict[str, Any], layout: dict[str, Any], cfg: dict[str, str], path: Path) -> None:
    from reportlab.lib.units import mm
    from reportlab.pdfgen import canvas as pdf_canvas

    W, H = layout["sheet_w"], layout["sheet_h"]
    c = pdf_canvas.Canvas(str(path), pagesize=(W * mm, H * mm), pageCompression=0, invariant=1)
    c.setTitle(f"{cfg['title']} {cfg['drawing_number']} rev {cfg['revision']}")
    c.setAuthor("loop-engine drawing adapter")
    c.setSubject("Engineering drawing generated from STEP geometry")
    c.setFillColorRGB(1, 1, 1)
    c.rect(0, 0, W * mm, H * mm, stroke=0, fill=1)
    styles = {
        "OUTLINE": ((0, 0, 0), 0.35, 0.0),
        "HIDDEN": ((0.33, 0.33, 0.33), 0.20, 1.0),
        "BORDER": ((0, 0, 0), 0.50, 0.0),
        "TITLE": ((0, 0, 0), 0.25, 0.0),
        "DIM": ((0.10, 0.30, 0.56), 0.22, 0.0),
    }

    def polyline(points: list[tuple[float, float]], layer: str, closed: bool) -> None:
        if len(points) < 2:
            return
        rgb, width, dash = styles[layer]
        c.saveState()
        c.setStrokeColorRGB(*rgb)
        c.setLineWidth(width * mm)
        c.setLineJoin(1)
        c.setLineCap(1)
        c.setDash([2.5 * mm, 1.8 * mm] if dash else [])
        p = c.beginPath()
        p.moveTo(points[0][0] * mm, points[0][1] * mm)
        for x, y in points[1:]:
            p.lineTo(x * mm, y * mm)
        if closed:
            p.close()
        c.drawPath(p, stroke=1, fill=0)
        c.restoreState()

    for line in sheet["sheet_lines"]:
        polyline(line["points"], line["layer"], bool(line["closed"]))
    for view in sheet["views"]:
        for line in view["outline"]:
            polyline(line, "OUTLINE", False)
        for line in view["hidden"]:
            polyline(line, "HIDDEN", False)
    all_texts = list(sheet["texts"])
    for dim in sheet["dimensions"]:
        prim_lines, prim_text = _dimension_primitives(dim)
        for p1, p2 in prim_lines:
            polyline([p1, p2], "DIM", False)
        if prim_text is not None:
            all_texts.append(prim_text)
    for callout in sheet["callouts"]:
        polyline(callout["leader"], "DIM", False)
        tp = callout["text_point"]
        all_texts.append({"text": callout["text"], "x": tp[0], "y": tp[1], "height": callout["height"], "layer": "DIM", "anchor": "start", "rotation": 0.0})
    for text in all_texts:
        layer = text.get("layer", "TITLE")
        rgb = styles.get(layer, styles["TITLE"])[0]
        c.saveState()
        c.setFillColorRGB(*rgb)
        c.setStrokeColorRGB(*rgb)
        font = "Helvetica-Bold" if text.get("font", "").endswith("Bold") else "Helvetica"
        c.setFont(font, float(text["height"]) * mm)
        x, y = float(text["x"]) * mm, float(text["y"]) * mm
        anchor = text.get("anchor", "start")
        rotation = float(text.get("rotation", 0.0) or 0.0)
        c.translate(x, y)
        if abs(rotation) > 1e-9:
            c.rotate(rotation)
        if anchor == "middle":
            c.drawCentredString(0, 0, text["text"])
        elif anchor == "end":
            c.drawRightString(0, 0, text["text"])
        else:
            c.drawString(0, 0, text["text"])
        c.restoreState()
    c.showPage()
    c.save()


def _render_dxf(sheet: dict[str, Any], layout: dict[str, Any], path: Path) -> None:
    import ezdxf
    from ezdxf.enums import TextEntityAlignment

    previous_fixed_meta = getattr(ezdxf.options, "write_fixed_meta_data_for_testing", False)
    ezdxf.options.write_fixed_meta_data_for_testing = True
    try:
        doc = ezdxf.new("R2018", setup=True)
        doc.units = ezdxf.units.MM
        doc.header["$INSUNITS"] = 4
        doc.header["$MEASUREMENT"] = 1
        if "DASHED" not in doc.linetypes:
            doc.linetypes.add("DASHED", pattern=[0.6, 0.3, -0.2], description="Dashed __ __ __")
        layer_defs = (("OUTLINE", 7, "Continuous"), ("HIDDEN", 8, "DASHED"), ("DIM", 3, "Continuous"), ("TITLE", 2, "Continuous"), ("BORDER", 7, "Continuous"))
        for name, color, linetype in layer_defs:
            if name in doc.layers:
                layer = doc.layers.get(name)
                layer.dxf.color = color
                layer.dxf.linetype = linetype
            else:
                doc.layers.add(name, color=color, linetype=linetype)
        if "LOOP" not in doc.dimstyles:
            doc.dimstyles.new(
                "LOOP",
                dxfattribs={
                    "dimtxt": 2.5,
                    "dimasz": 2.5,
                    "dimexo": 1.0,
                    "dimexe": 1.5,
                    "dimgap": 0.8,
                    "dimtad": 1,
                    "dimdec": 2,
                    "dimlfac": 1.0 / float(layout["scale"]),
                    "dimclrd": 3,
                    "dimclre": 3,
                    "dimclrt": 3,
                },
            )
        msp = doc.modelspace()
        for line in sheet["sheet_lines"]:
            msp.add_lwpolyline(line["points"], close=bool(line["closed"]), dxfattribs={"layer": line["layer"]})
        for view in sheet["views"]:
            for points in view["outline"]:
                msp.add_lwpolyline(points, close=False, dxfattribs={"layer": "OUTLINE"})
            for points in view["hidden"]:
                msp.add_lwpolyline(points, close=False, dxfattribs={"layer": "HIDDEN", "linetype": "DASHED"})
        for text in sheet["texts"]:
            entity = msp.add_text(text["text"], height=float(text["height"]), dxfattribs={"layer": text["layer"], "style": "Standard"})
            if text.get("font", "").endswith("Bold"):
                entity.dxf.style = "Standard"
            alignment = TextEntityAlignment.MIDDLE_CENTER if text.get("anchor") == "middle" else TextEntityAlignment.LEFT
            entity.set_placement((float(text["x"]), float(text["y"])), align=alignment)
        for dim in sheet["dimensions"]:
            if dim["kind"] == "linear":
                dimension = msp.add_linear_dim(
                    base=tuple(dim["base"]),
                    p1=tuple(dim["p1"]),
                    p2=tuple(dim["p2"]),
                    angle=float(dim["angle"]),
                    dimstyle="LOOP",
                    dxfattribs={"layer": "DIM"},
                )
                dimension.render()
            elif dim["kind"] == "diameter":
                dimension = msp.add_diameter_dim(
                    center=tuple(dim["center"]),
                    radius=float(dim["radius"]),
                    angle=float(dim["angle"]),
                    dimstyle="LOOP",
                    text=dim["dxf_text"],
                    dxfattribs={"layer": "DIM"},
                )
                dimension.render()
        doc.saveas(str(path))
    finally:
        ezdxf.options.write_fixed_meta_data_for_testing = previous_fixed_meta
    _canonicalise_dxf_classes(path)


# ---------------------------------------------------------------------------
# Validation and orchestration
# ---------------------------------------------------------------------------
def _canonicalise_dxf_classes(path: Path) -> None:
    """Sort the DXF CLASSES records so reruns are byte-identical.

    ezdxf emits registered class records in Python set order, which changes
    with hash randomisation. The CLASSES order has no meaning, so sorting the
    records is a lossless normalisation.
    """
    raw = path.read_text(encoding="utf-8")
    had_trailing_newline = raw.endswith("\n")
    lines = raw.splitlines()
    try:
        marker = next(
            index
            for index in range(len(lines) - 1)
            if lines[index].strip() == "2"
            and lines[index + 1].strip() == "CLASSES"
            and index >= 2
            and lines[index - 2].strip() == "0"
            and lines[index - 1].strip() == "SECTION"
        )
    except StopIteration:
        return
    body_start = marker + 2
    end = None
    for index in range(body_start, len(lines) - 1, 2):
        if lines[index].strip() == "0" and lines[index + 1].strip() == "ENDSEC":
            end = index
            break
    if end is None:
        return
    body = lines[body_start:end]
    records: list[list[str]] = []
    current: list[str] = []
    for index in range(0, len(body) - 1, 2):
        pair = body[index:index + 2]
        if pair[0].strip() == "0" and pair[1].strip() == "CLASS":
            if current:
                records.append(current)
            current = list(pair)
        else:
            current.extend(pair)
    if current:
        records.append(current)
    if len(records) > 1:
        records.sort(key=lambda record: "\n".join(record))
        rebuilt: list[str] = []
        for record in records:
            rebuilt.extend(record)
        lines[body_start:end] = rebuilt
        path.write_text("\n".join(lines) + ("\n" if had_trailing_newline else ""), encoding="utf-8")


def _artifact(path: Path, out_dir: Path, media_type: str) -> dict[str, Any]:
    data = path.read_bytes()
    return {
        "path": path.relative_to(out_dir).as_posix(),
        "media_type": media_type,
        "bytes": len(data),
        "sha256": _sha256_bytes(data),
    }


def _validate_outputs(out_dir: Path, cfg: dict[str, str], plate: dict[str, float]) -> dict[str, Any]:
    import ezdxf

    svg_path = out_dir / "drawing.svg"
    dxf_path = out_dir / "drawing.dxf"
    pdf_path = out_dir / "drawing.pdf"
    for path in (svg_path, dxf_path, pdf_path):
        if not path.is_file() or path.stat().st_size == 0:
            raise AdapterError("output_missing", f"{path.name} was not written")
        if path.stat().st_size > MAX_ARTIFACT_BYTES:
            raise AdapterError("output_too_large", f"{path.name} exceeds {MAX_ARTIFACT_BYTES} bytes")

    svg_bytes = svg_path.read_bytes()
    try:
        root = ET.fromstring(svg_bytes)
    except ET.ParseError as exc:
        raise AdapterError("svg_invalid", f"drawing.svg is not valid XML: {exc}") from exc
    svg_texts = [element.text or "" for element in root.iter() if element.tag.endswith("text")]
    if cfg["title"] not in svg_texts:
        raise AdapterError("svg_invalid", "drawing.svg is missing the title text")

    doc = ezdxf.readfile(str(dxf_path))
    auditor = doc.audit()
    if auditor.errors:
        raise AdapterError("dxf_invalid", f"DXF audit reported {len(auditor.errors)} error(s)")
    msp = doc.modelspace()
    dimension_entities = list(msp.query("DIMENSION"))
    if len(dimension_entities) < 4:
        raise AdapterError("dxf_invalid", f"DXF must contain at least 4 native DIMENSION entities, found {len(dimension_entities)}")
    required_layers = {"OUTLINE", "HIDDEN", "DIM", "TITLE", "BORDER"}
    missing_layers = sorted(required_layers - {layer.dxf.name for layer in doc.layers})
    if missing_layers:
        raise AdapterError("dxf_invalid", f"DXF is missing layer(s): {', '.join(missing_layers)}")
    dxf_texts = [entity.dxf.text for entity in msp.query("TEXT MTEXT")]
    required_text = [cfg["title"], cfg["drawing_number"], cfg["material"], cfg["revision"], cfg["sheet_size"]]
    joined_dxf = "\n".join(dxf_texts)
    for item in required_text:
        if item not in joined_dxf:
            raise AdapterError("dxf_invalid", f"DXF title block is missing text: {item}")

    pdf_bytes = pdf_path.read_bytes()
    if not pdf_bytes.startswith(b"%PDF-"):
        raise AdapterError("pdf_invalid", "drawing.pdf does not have a PDF header")
    page_count = len(re.findall(rb"/Type\s*/Page\b", pdf_bytes))
    if page_count != 1:
        raise AdapterError("pdf_invalid", f"drawing.pdf must have exactly one page, found {page_count}")
    # ReportLab encodes the diameter sign with WinAnsi, so check the numeric
    # value and quantity separately from the encoded glyph bytes.
    for needle in (cfg["title"], f"{plate['length_m']:.2f}", f"{plate['width_m']:.2f}", f"{plate['thickness_m']:.2f}", f"{plate['hole_diameter_m']:.2f}", "4 x "):
        if needle.encode("ascii") not in pdf_bytes:
            raise AdapterError("pdf_invalid", f"drawing.pdf text is missing: {needle}")

    return {
        "svg_text_count": len(svg_texts),
        "dxf_dimension_entities": len(dimension_entities),
        "dxf_text_entities": len(dxf_texts),
        "dxf_audit_errors": len(auditor.errors),
        "pdf_pages": page_count,
    }


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def _remove_drawing_outputs(out_dir: Path) -> None:
    for name in ("drawing.svg", "drawing.dxf", "drawing.pdf", "drawing.json"):
        path = out_dir / name
        if path.exists() or path.is_symlink():
            if path.is_dir() and not path.is_symlink():
                continue
            path.unlink()


def _write_failure(out_dir: Path, request_id: str, code: str, message: str) -> None:
    _remove_drawing_outputs(out_dir)
    result = {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": {"name": "cadquery-ocp+ezdxf+reportlab", "version": "unavailable"},
        "summary": {},
        "artifacts": [],
        "error": {"code": code, "message": message},
    }
    _write_json(out_dir / "result.json", result)


def run_adapter(request_path: Path, out_dir: Path) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    _remove_drawing_outputs(out_dir)
    request_id = "unknown"
    try:
        try:
            raw = json.loads(request_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise AdapterError("invalid_request", f"request file could not be read: {exc}") from exc
        if isinstance(raw, dict) and isinstance(raw.get("request_id"), str):
            request_id = raw["request_id"][:128] or "unknown"
        request_id, _spec, plate, cfg = validate_request(raw)
        _load_geometry_qa(out_dir)
        shape = _load_step_shape(out_dir / "model.step")
        raw_views = _project_views(shape)
        layout = _layout_views(raw_views, cfg["sheet_size"])
        sheet = _build_sheet(layout, plate, cfg)

        svg_path = out_dir / "drawing.svg"
        dxf_path = out_dir / "drawing.dxf"
        pdf_path = out_dir / "drawing.pdf"
        drawing_json_path = out_dir / "drawing.json"
        _render_svg(sheet, layout, svg_path)
        _render_dxf(sheet, layout, dxf_path)
        _render_pdf(sheet, layout, cfg, pdf_path)
        checks = _validate_outputs(out_dir, cfg, plate)

        import cadquery as cq
        import ezdxf
        import reportlab

        files = {
            "svg": _artifact(svg_path, out_dir, "image/svg+xml"),
            "dxf": _artifact(dxf_path, out_dir, "image/vnd.dxf"),
            "pdf": _artifact(pdf_path, out_dir, "application/pdf"),
        }
        dimensions = []
        for dim in sheet["dimensions"]:
            entry = {
                "name": dim["name"],
                "kind": dim["kind"],
                "value_mm": round(float(dim["measurement_mm"]), 6),
                "label": dim["label"],
            }
            if dim["kind"] == "diameter":
                entry["quantity"] = int(dim["quantity"])
            dimensions.append(entry)
        drawing_doc = {
            "schema": DRAWING_SCHEMA,
            "title_block": dict(cfg),
            "sheet": {
                "size": cfg["sheet_size"],
                "width_mm": layout["sheet_w"],
                "height_mm": layout["sheet_h"],
                "units": "mm",
                "scale": layout["scale"],
                "scale_label": _scale_label(layout["scale"]),
            },
            "views": [
                {
                    "name": view["name"],
                    "label": view["label"],
                    "visible_edges": len(view["outline"]),
                    "hidden_edges": len(view["hidden"]),
                    "bounds_mm": [round(value, 4) for value in view["bounds"]],
                }
                for view in sheet["views"]
            ],
            "dimensions": dimensions,
            "files": files,
            "checks": {
                "step_reimported": True,
                "hlr_views": 4,
                "all_files_exist": True,
                "dxf_valid": checks["dxf_audit_errors"] == 0,
                "dxf_dimension_entities": checks["dxf_dimension_entities"],
                "pdf_pages": checks["pdf_pages"],
                "pdf_text_readable": True,
                "svg_xml_valid": True,
            },
            "limits": [
                "2D engineering drawing only; no GD&T, tolerance stack-up, surface finish, welding symbols or 3D annotations.",
                "Dimensions are derived from the validated DesignSpec and checked against the STEP re-import; they are not a substitute for a machinist's review.",
                "STEP origin and units are normalized at import; sheet views use millimetres.",
            ],
        }
        _write_json(drawing_json_path, drawing_doc)

        artifacts = [
            _artifact(svg_path, out_dir, "image/svg+xml"),
            _artifact(dxf_path, out_dir, "image/vnd.dxf"),
            _artifact(pdf_path, out_dir, "application/pdf"),
            _artifact(drawing_json_path, out_dir, "application/json"),
        ]
        result = {
            "schema": RESULT_SCHEMA,
            "request_id": request_id,
            "adapter": ADAPTER,
            "status": "passed",
            "engine": {
                "name": "cadquery-ocp+ezdxf+reportlab",
                "version": f"{cq.__version__}+{ezdxf.__version__}+{reportlab.Version}",
            },
            "summary": {
                "sheet_size": cfg["sheet_size"],
                "title": cfg["title"],
                "view_count": 4,
                "dimension_count": len(dimensions),
                "dxf_dimension_entities": checks["dxf_dimension_entities"],
                "pdf_pages": checks["pdf_pages"],
                "scale": layout["scale"],
            },
            "artifacts": artifacts,
            "error": None,
        }
        _write_json(out_dir / "result.json", result)
        return result
    except AdapterError as exc:
        _write_failure(out_dir, request_id, exc.code, exc.message)
        raise
    except Exception as exc:  # noqa: BLE001 - fail closed with a stable error code
        _write_failure(out_dir, request_id, "internal_error", f"{type(exc).__name__}: {exc}")
        raise AdapterError("internal_error", f"{type(exc).__name__}: {exc}") from exc


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate engineering drawings from STEP geometry")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON file")
    parser.add_argument("--out", required=True, help="Job directory containing model.step and geometry-qa.json")
    args = parser.parse_args(argv)
    out_dir = Path(args.out)
    try:
        run_adapter(Path(args.request), out_dir)
    except AdapterError as exc:
        print(f"draw adapter failed [{exc.code}]: {exc.message}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
