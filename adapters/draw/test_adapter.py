"""Tests for the engineering drawing adapter.

Run with:
  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python -m pytest adapters/draw/test_adapter.py -q
"""
from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ADAPTER_PATH = Path(__file__).resolve().parent / "adapter.py"
ROOT = ADAPTER_PATH.parents[2]
ARTIFACTS = ("drawing.svg", "drawing.dxf", "drawing.pdf", "drawing.json")


def _load_adapter():
    spec = importlib.util.spec_from_file_location("loop_draw_adapter", ADAPTER_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec and spec.loader
    spec.loader.exec_module(module)
    return module


def _design(
    length_m: float = 0.12,
    width_m: float = 0.08,
    thickness_m: float = 0.006,
    corner_radius_m: float = 0.004,
    hole_diameter_m: float = 0.008,
    hole_inset_m: float = 0.012,
    hole_count: int = 4,
) -> dict:
    return {
        "schema": "loop.design-spec.v1",
        "family": "mounting_plate",
        "material_id": "steel_1018_nominal",
        "parameters": {
            "length_m": length_m,
            "width_m": width_m,
            "thickness_m": thickness_m,
            "corner_radius_m": corner_radius_m,
            "hole_diameter_m": hole_diameter_m,
            "hole_inset_m": hole_inset_m,
            "hole_count": hole_count,
        },
    }


def _build_plate_step(step_path: Path, design: dict) -> None:
    import cadquery as cq

    p = design["parameters"]
    L = p["length_m"] * 1000.0
    W = p["width_m"] * 1000.0
    T = p["thickness_m"] * 1000.0
    R = p["corner_radius_m"] * 1000.0
    D = p["hole_diameter_m"] * 1000.0
    E = p["hole_inset_m"] * 1000.0
    wp = cq.Workplane("XY").box(L, W, T)
    if R > 0:
        wp = wp.edges("|Z").fillet(R)
    centers = [(L / 2 - E, W / 2 - E), (-L / 2 + E, W / 2 - E), (L / 2 - E, -W / 2 + E), (-L / 2 + E, -W / 2 + E)]
    wp = wp.faces(">Z").workplane().pushPoints(centers).hole(D)
    cq.exporters.export(wp, str(step_path))


def _qa(passed: bool = True, checks: dict | None = None, errors: list | None = None) -> dict:
    return {
        "schema": "loop.geometry-qa.v1",
        "passed": passed,
        "checks": checks if checks is not None else {"valid_solid": True, "holes_match": True},
        "errors": errors if errors is not None else [],
    }


def _request(design: dict, drawing_spec: dict | None = None, request_id: str = "draw-test-1") -> dict:
    payload: dict = {"design_spec": design}
    if drawing_spec is not None:
        payload["drawing_spec"] = drawing_spec
    return {"schema": "loop.adapter-request.v1", "request_id": request_id, "adapter": "draw", "input": payload}


def _env() -> dict[str, str]:
    env = dict(os.environ)
    lib = Path("/tmp/loop-tools/gate0-env/lib")
    if lib.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = f"{lib}:{current}" if current else str(lib)
    return env


def _prepare(tmp_path: Path, design: dict | None = None, drawing_spec: dict | None = None, *, qa: dict | None = None, write_step: bool = True) -> tuple[Path, Path]:
    out = tmp_path / "job"
    out.mkdir(parents=True, exist_ok=True)
    design = design or _design()
    if write_step:
        _build_plate_step(out / "model.step", design)
    if qa is not False:
        (out / "geometry-qa.json").write_text(json.dumps(qa or _qa()), encoding="utf-8")
    req = tmp_path / "request.json"
    req.write_text(json.dumps(_request(design, drawing_spec)), encoding="utf-8")
    return req, out


def _run(req: Path, out: Path) -> tuple[subprocess.CompletedProcess[str], float, dict]:
    start = time.perf_counter()
    proc = subprocess.run(
        [sys.executable, str(ADAPTER_PATH), "--request", str(req), "--out", str(out)],
        text=True,
        capture_output=True,
        env=_env(),
        timeout=120,
    )
    elapsed = time.perf_counter() - start
    result = json.loads((out / "result.json").read_text(encoding="utf-8")) if (out / "result.json").is_file() else {}
    return proc, elapsed, result


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_standard_plate_a3_all_outputs_and_hashes(tmp_path: Path) -> None:
    design = _design()
    drawing_spec = {
        "title": "EQUIPMENT MOUNTING PLATE",
        "drawing_number": "LOOP-MP-101",
        "revision": "C",
        "material": "STEEL 1018",
        "sheet_size": "A3",
        "project": "PUMP SKID",
    }
    req, out = _prepare(tmp_path, design, drawing_spec)
    proc, elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["schema"] == "loop.adapter-result.v1"
    assert result["request_id"] == "draw-test-1"
    assert result["adapter"] == "draw"
    assert result["status"] == "passed" and result["error"] is None
    assert "cadquery" in result["engine"]["name"]
    summary = result["summary"]
    assert summary["sheet_size"] == "A3"
    assert summary["view_count"] == 4
    assert summary["dimension_count"] == 4
    assert summary["dxf_dimension_entities"] >= 4
    assert summary["pdf_pages"] == 1
    assert summary["title"] == "EQUIPMENT MOUNTING PLATE"

    listed = {item["path"]: item for item in result["artifacts"]}
    assert set(listed) == set(ARTIFACTS)
    for name in ARTIFACTS:
        path = out / name
        assert path.is_file() and path.stat().st_size > 0
        assert path.stat().st_size < 2_000_000, f"{name} is too large"
        record = listed[name]
        assert record["bytes"] == path.stat().st_size
        assert record["sha256"] == _sha256(path)
        assert record["media_type"]

    drawing = json.loads((out / "drawing.json").read_text(encoding="utf-8"))
    assert drawing["schema"] == "loop.drawing.v1"
    assert drawing["sheet"]["size"] == "A3"
    assert drawing["sheet"]["width_mm"] == 420.0
    assert drawing["sheet"]["height_mm"] == 297.0
    assert drawing["sheet"]["units"] == "mm"
    assert drawing["title_block"]["title"] == "EQUIPMENT MOUNTING PLATE"
    assert drawing["title_block"]["drawing_number"] == "LOOP-MP-101"
    assert drawing["title_block"]["revision"] == "C"
    assert drawing["title_block"]["sheet_size"] == "A3"
    by_name = {d["name"]: d for d in drawing["dimensions"]}
    assert set(by_name) == {"length", "width", "thickness", "hole_diameter"}
    assert by_name["length"]["value_mm"] == 120.0
    assert by_name["width"]["value_mm"] == 80.0
    assert by_name["thickness"]["value_mm"] == 6.0
    assert by_name["hole_diameter"]["value_mm"] == 8.0
    assert by_name["hole_diameter"]["quantity"] == 4
    assert by_name["hole_diameter"]["label"] == "4 x \u00d88.00"
    assert drawing["checks"]["step_reimported"] is True
    assert drawing["checks"]["hlr_views"] == 4
    assert drawing["checks"]["dxf_valid"] is True
    assert drawing["checks"]["dxf_dimension_entities"] >= 4
    assert drawing["checks"]["pdf_pages"] == 1
    assert drawing["checks"]["all_files_exist"] is True
    for key in ("svg", "dxf", "pdf"):
        assert drawing["files"][key]["sha256"] == _sha256(out / f"drawing.{key}")
    assert elapsed < 30.0


def test_dxf_native_dimensions_layers_and_title_block(tmp_path: Path) -> None:
    import ezdxf

    drawing_spec = {
        "title": "THIN COVER PLATE",
        "drawing_number": "LOOP-A4-202",
        "revision": "D",
        "material": "ALUMINUM 6061",
        "sheet_size": "A4",
    }
    design = _design(0.22, 0.07, 0.008, 0.005, 0.009, 0.012)
    req, out = _prepare(tmp_path, design, drawing_spec)
    proc, elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed"
    assert result["summary"]["sheet_size"] == "A4"
    assert result["summary"]["scale"] < 1.0  # long plate must be scaled down

    doc = ezdxf.readfile(str(out / "drawing.dxf"))
    auditor = doc.audit()
    assert len(auditor.errors) == 0
    assert doc.dxfversion >= "AC1015"  # R2000 or newer
    layers = {layer.dxf.name for layer in doc.layers}
    assert {"OUTLINE", "HIDDEN", "DIM", "TITLE", "BORDER"} <= layers
    msp = doc.modelspace()
    dims = list(msp.query("DIMENSION"))
    assert len(dims) == 4
    assert all(dim.dxf.layer == "DIM" for dim in dims)
    types = sorted(dim.dimtype for dim in dims)
    assert types.count(0) >= 3  # linear dimensions
    assert any(dim.dxf.text and "4 x" in dim.dxf.text and "%%c9.00" in dim.dxf.text for dim in dims)
    texts = "\n".join(entity.dxf.text for entity in msp.query("TEXT MTEXT"))
    for expected in ("THIN COVER PLATE", "LOOP-A4-202", "REV: D", "MATERIAL: ALUMINUM 6061", "SHEET: A4 1/1"):
        assert expected in texts
    assert elapsed < 30.0

    drawing = json.loads((out / "drawing.json").read_text(encoding="utf-8"))
    assert drawing["sheet"]["size"] == "A4"
    assert drawing["sheet"]["width_mm"] == 297.0
    assert drawing["sheet"]["height_mm"] == 210.0
    assert drawing["title_block"]["drawing_number"] == "LOOP-A4-202"


def test_pdf_is_one_page_with_readable_title_and_dimensions(tmp_path: Path) -> None:
    from pypdf import PdfReader

    design = _design(0.16, 0.10, 0.010, 0.006, 0.010, 0.015)
    req, out = _prepare(tmp_path, design, {"title": "MOTOR ADAPTER PLATE", "drawing_number": "LOOP-PDF-303", "sheet_size": "A3"})
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed"
    pdf_bytes = (out / "drawing.pdf").read_bytes()
    assert pdf_bytes.startswith(b"%PDF-")
    assert len(pdf_bytes) < 2_000_000
    reader = PdfReader(str(out / "drawing.pdf"))
    assert len(reader.pages) == 1
    text = reader.pages[0].extract_text()
    for expected in ("MOTOR ADAPTER PLATE", "LOOP-PDF-303", "160.00", "100.00", "10.00", "4 x \u00d810.00"):
        assert expected in text, f"missing PDF text: {expected}"


def test_svg_is_valid_xml_with_real_view_paths_and_labels(tmp_path: Path) -> None:
    design = _design(0.08, 0.05, 0.005, 0.0025, 0.006, 0.009)
    req, out = _prepare(tmp_path, design, {"title": "COMPACT SENSOR PLATE", "sheet_size": "A4"})
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed"
    svg_bytes = (out / "drawing.svg").read_bytes()
    root = ET.fromstring(svg_bytes)
    assert root.tag.endswith("svg")
    assert root.attrib["width"] == "297mm" and root.attrib["height"] == "210mm"
    texts = [element.text or "" for element in root.iter() if element.tag.endswith("text")]
    for expected in ("COMPACT SENSOR PLATE", "FRONT VIEW", "TOP VIEW", "RIGHT VIEW", "ISOMETRIC VIEW", "80.00", "50.00", "5.00", "4 x \u00d86.00"):
        assert expected in texts, f"missing SVG text: {expected}"
    paths = [element for element in root.iter() if element.tag.endswith("path")]
    # Real HLR output: outline and hidden paths in four views, not one bounding box.
    assert len(paths) > 40
    # Hidden lines are dashed real HLR paths, not absent from the SVG.
    assert any("stroke-dasharray" in path.attrib for path in paths)
    assert len(svg_bytes) < 2_000_000


def test_large_plate_auto_scales_and_keeps_views_clear_of_title_block(tmp_path: Path) -> None:
    module = _load_adapter()
    design = _design(0.30, 0.20, 0.012, 0.010, 0.012, 0.024)
    req, out = _prepare(tmp_path, design, {"title": "LARGE MACHINE BASE", "sheet_size": "A3"})
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed"
    assert result["summary"]["scale"] < 1.0
    drawing = json.loads((out / "drawing.json").read_text(encoding="utf-8"))
    assert drawing["sheet"]["scale"] < 1.0

    raw = json.loads(req.read_text(encoding="utf-8"))
    _, _, plate, cfg = module.validate_request(raw)
    shape = module._load_step_shape(out / "model.step")
    layout = module._layout_views(module._project_views(shape), cfg["sheet_size"])
    tx0, ty0 = layout["title_x"], layout["title_y"]
    tx1, ty1 = tx0 + layout["title_w"], ty0 + layout["title_h"]
    for view in layout["views"].values():
        x0, y0, x1, y1 = view["bounds"]
        assert x0 >= 15.0 and x1 <= layout["sheet_w"] - 15.0
        assert y0 >= layout["title_y"] + layout["title_h"] + 5.0
        # No view rectangle intersects the title block rectangle.
        assert not (x0 < tx1 and x1 > tx0 and y0 < ty1 and y1 > ty0)


def test_deterministic_outputs_on_rerun(tmp_path: Path) -> None:
    req, out = _prepare(tmp_path, _design(), {"title": "DETERMINISTIC PLATE", "sheet_size": "A3"})
    proc1, _, result1 = _run(req, out)
    assert proc1.returncode == 0, proc1.stderr
    hashes1 = {item["path"]: item["sha256"] for item in result1["artifacts"]}
    proc2, _, result2 = _run(req, out)
    assert proc2.returncode == 0, proc2.stderr
    hashes2 = {item["path"]: item["sha256"] for item in result2["artifacts"]}
    assert hashes1 == hashes2


@pytest.mark.parametrize(
    "qa",
    [
        {"schema": "loop.geometry-qa.v1", "passed": False, "checks": {"valid_solid": False}, "errors": ["bad geometry"]},
        {"schema": "loop.geometry-qa.v1", "passed": True, "checks": {"valid_solid": False}, "errors": []},
        {"schema": "loop.geometry-qa.v1", "passed": True, "checks": {"valid_solid": True}, "errors": ["still bad"]},
    ],
)
def test_failed_or_unclean_qa_is_rejected(tmp_path: Path, qa: dict) -> None:
    req, out = _prepare(tmp_path, qa=qa)
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode != 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "qa_not_passed"
    assert result["artifacts"] == []
    for name in ARTIFACTS:
        assert not (out / name).exists()


def test_missing_qa_and_missing_step_are_rejected(tmp_path: Path) -> None:
    req, out = _prepare(tmp_path, qa=False)
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode != 0 and result["status"] == "failed"
    assert result["error"]["code"] == "missing_qa"

    req2, out2 = _prepare(tmp_path / "no-step", write_step=False)
    proc2, _elapsed2, result2 = _run(req2, out2)
    assert proc2.returncode != 0 and result2["status"] == "failed"
    assert result2["error"]["code"] == "missing_step"
    assert not (out2 / "drawing.pdf").exists()


@pytest.mark.parametrize(
    "mutate",
    [
        lambda raw: raw.__setitem__("schema", "loop.adapter-request.v0"),
        lambda raw: raw.__setitem__("adapter", "cad_build"),
        lambda raw: raw["input"].pop("design_spec"),
        lambda raw: raw["input"]["design_spec"]["parameters"].__setitem__("hole_count", 5),
        lambda raw: raw["input"]["design_spec"]["parameters"].__setitem__("thickness_m", float("nan")),
        lambda raw: raw["input"]["design_spec"]["parameters"].__setitem__("hole_inset_m", 0.003),
        lambda raw: raw["input"].__setitem__("drawing_spec", {"sheet_size": "A2"}),
        lambda raw: raw["input"].__setitem__("drawing_spec", {"title": "BAD", "unexpected": "field"}),
        lambda raw: raw["input"].__setitem__("unexpected_input", {}),
    ],
)
def test_malformed_requests_fail_closed(tmp_path: Path, mutate) -> None:
    req, out = _prepare(tmp_path)
    raw = json.loads(req.read_text(encoding="utf-8"))
    mutate(raw)
    req.write_text(json.dumps(raw), encoding="utf-8")
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode != 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_request"
    for name in ARTIFACTS:
        assert not (out / name).exists()


def test_defaults_apply_when_drawing_spec_is_omitted(tmp_path: Path) -> None:
    req, out = _prepare(tmp_path)
    proc, _elapsed, result = _run(req, out)
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed"
    drawing = json.loads((out / "drawing.json").read_text(encoding="utf-8"))
    assert drawing["title_block"] == {
        "title": "MOUNTING PLATE",
        "drawing_number": "LOOP-MP-001",
        "revision": "A",
        "material": "STEEL 1018",
        "sheet_size": "A3",
        "project": "LOOP ENGINE",
    }
    assert result["summary"]["dimension_count"] == 4
    assert result["summary"]["dxf_dimension_entities"] == 4
