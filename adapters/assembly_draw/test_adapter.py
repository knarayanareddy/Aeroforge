#!/usr/bin/env python3
"""Tests for the assembly_draw adapter.

Run from this folder with the pinned Python environment:

  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import pytest

HERE = Path(__file__).resolve().parent
ADAPTER = HERE / "adapter.py"
ROOT = HERE.parents[1]
ENV = dict(os.environ)
_LIB = ENV.get("LOOP_PYTHON_LIB") or "/tmp/loop-tools/gate0-env/lib"
ENV["LD_LIBRARY_PATH"] = _LIB if not ENV.get("LD_LIBRARY_PATH") else f"{_LIB}:{ENV['LD_LIBRARY_PATH']}"


def _box(size: list[float], position: list[float], part_number: str, subsystem: str, *, count: int = 6, offset: list[float] | None = None, parent: str | None = None) -> dict[str, Any]:
    comp: dict[str, Any] = {
        "id": f"{subsystem}.{part_number.lower()}",
        "name": f"{subsystem} fitting {part_number}",
        "part_number": part_number,
        "subsystem": subsystem,
        "kind": "box",
        "material_id": "aluminum_6061_t6",
        "parameters": {"size_m": size},
        "position_m": position,
        "rotation_deg": [0.0, 0.0, 0.0],
        "pattern": {"count": count, "offset_m": offset or [0.0, 0.0, 0.0]},
    }
    if parent is not None:
        comp["parent"] = parent
    return comp


def fixture_spec() -> dict[str, Any]:
    root = "frame.fix-001"
    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "fixture-bike-01",
        "vehicle_class": "bicycle",
        "designation": "Fixture bicycle for drawing tests",
        "description": "Synthetic 1.80 x 0.62 x 1.10 m fixture with all bicycle subsystems.",
        "envelope_m": {"length": 1.8, "width": 0.62, "height": 1.1},
        "mass_budget_kg": 300.0,
        "components": [
            _box([1.8, 0.05, 0.05], [0.9, 0.0, 0.4], "FIX-001", "frame", count=6, offset=[0.0, 0.0, 0.05]),
            _box([0.05, 0.05, 0.05], [0.1, 0.0, 0.1], "FIX-002", "frame", count=1, parent=root),
            _box([0.2, 0.1, 0.2], [0.2, -0.2, 0.2], "FIX-003", "wheels", count=6, offset=[0.2, 0.0, 0.0]),
            _box([0.2, 0.08, 0.12], [0.3, 0.1, 0.2], "FIX-004", "drivetrain", count=6, offset=[0.2, 0.0, 0.02]),
            _box([0.25, 0.12, 0.06], [0.3, -0.1, 0.7], "FIX-005", "cockpit", count=6, offset=[0.2, 0.0, 0.01]),
            _box([0.18, 0.06, 0.05], [0.35, 0.15, 0.25], "FIX-006", "brakes", count=6, offset=[0.2, 0.0, 0.01]),
        ],
    }


def _write_step(path: Path) -> None:
    import cadquery as cq

    base = cq.Workplane("XY").box(1800.0, 620.0, 100.0, centered=(False, True, False)).val()
    mast = cq.Workplane("XY").box(200.0, 100.0, 1000.0, centered=(False, True, False)).translate((800.0, 0.0, 100.0)).val()
    arm = cq.Workplane("XY").box(500.0, 400.0, 100.0, centered=(False, True, False)).translate((300.0, 0.0, 800.0)).val()
    compound = cq.Compound.makeCompound([base, mast, arm])
    cq.exporters.export(compound, str(path))


def _request(spec: dict[str, Any], *, drawing_spec: Any = None, adapter: str = "assembly_draw") -> dict[str, Any]:
    payload: dict[str, Any] = {"assembly_spec": spec}
    if drawing_spec is not None:
        payload["drawing_spec"] = drawing_spec
    return {
        "schema": "loop.adapter-request.v1",
        "request_id": "test-request-001",
        "adapter": adapter,
        "input": payload,
    }


def _run(job: Path, request: dict[str, Any], *, step: bool = True, step_bytes: bytes | None = None) -> tuple[subprocess.CompletedProcess[str], dict[str, Any]]:
    job.mkdir(parents=True, exist_ok=True)
    if step:
        _write_step(job / "assembly.step")
    if step_bytes is not None:
        (job / "assembly.step").write_bytes(step_bytes)
    (job / "request.json").write_text(json.dumps(request, indent=2), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(job / "request.json"), "--out", str(job)],
        cwd=str(ROOT), env=ENV, capture_output=True, text=True, timeout=120, check=False,
    )
    result: dict[str, Any] = {}
    if (job / "result.json").is_file():
        result = json.loads((job / "result.json").read_text(encoding="utf-8"))
    return proc, result


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _assert_artifact_hashes(result: dict[str, Any], job: Path, expected: set[str]) -> None:
    listed = {item["path"]: item for item in result["artifacts"]}
    assert set(listed) == expected
    for rel, item in listed.items():
        path = job / rel
        assert path.is_file() and not path.is_symlink()
        assert path.stat().st_size == item["bytes"]
        assert _sha(path) == item["sha256"]
        assert item["bytes"] > 0
        assert item["bytes"] <= 5_000_000


def test_valid_drawing_outputs_and_text(tmp_path: Path) -> None:
    from pypdf import PdfReader

    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec()))
    assert proc.returncode == 0, proc.stderr
    assert result["status"] == "passed", result.get("error")
    assert result["adapter"] == "assembly_draw"
    assert result["request_id"] == "test-request-001"
    assert result["error"] is None
    assert result["engine"]["name"] == "cadquery-ocp+reportlab"
    _assert_artifact_hashes(result, job, {"assembly_drawing.svg", "assembly_drawing.pdf", "assembly_drawing.json"})

    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))
    assert doc["schema"] == "loop.assembly-drawing.v1"
    assert doc["assembly_id"] == "fixture-bike-01"
    assert doc["sheet_size"] == "A3"
    assert doc["scale"].startswith("1:")
    assert doc["extents_m"] == {"length": 1.8, "width": 0.62, "height": 1.1}
    names = [view["name"] for view in doc["views"]]
    assert names[:3] == ["top", "side", "front"]
    assert "isometric" in names
    assert all(view["visible_paths"] > 0 for view in doc["views"])
    assert all(view["hidden_paths"] == 0 for view in doc["views"])
    assert len(doc["bom_summary"]) == 5
    assert doc["totals"]["instances"] == 31
    assert doc["totals"]["subsystems"] == 5
    assert 0 < doc["totals"]["mass_kg"] <= 300.0
    assert "NOT FOR MANUFACTURE" in doc["warning"]
    assert doc["title_block"]["title"] == "FIXTURE BICYCLE FOR DRAWING TESTS"
    assert doc["title_block"]["drawing_number"] == "FIXTURE-BIKE-01"
    assert doc["review"]["checker_approval"] == "pending"
    assert doc["review"]["required"] is True
    assert doc["gdt"]["reference_only"] is True
    assert doc["tolerance_stack"]["reference_only"] is True

    root = ET.fromstring((job / "assembly_drawing.svg").read_bytes())
    assert root.tag.endswith("svg")
    svg_paths = [element for element in root.iter() if element.tag.endswith("path")]
    assert len(svg_paths) >= 20
    svg_texts = "\n".join((element.text or "") for element in root.iter() if element.tag.endswith("text")).upper()
    for needle in ("FIXTURE BICYCLE FOR DRAWING TESTS", "FIXTURE-BIKE-01", doc["scale"], "CONCEPT - NOT FOR MANUFACTURE", "FIXTURE-BIKE-01", "BICYCLE"):
        assert needle.upper() in svg_texts

    reader = PdfReader(str(job / "assembly_drawing.pdf"))
    assert len(reader.pages) == 1
    pdf_text = (reader.pages[0].extract_text() or "").upper()
    assert len(pdf_text) > 100
    for needle in ("FIXTURE BICYCLE FOR DRAWING TESTS", "FIXTURE-BIKE-01", doc["scale"], "CONCEPT - NOT FOR MANUFACTURE", "BICYCLE", "NET MASS"):
        assert needle.upper() in pdf_text


def test_dimensions_gdt_tolerance_and_pending_review(tmp_path: Path) -> None:
    from pypdf import PdfReader

    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec()))
    assert proc.returncode == 0 and result["status"] == "passed", result.get("error")
    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))

    dims = {item["name"]: item for item in doc["dimensions"]}
    assert set(dims) == {"overall_length", "overall_width", "overall_height"}
    assert dims["overall_length"]["value_m"] == pytest.approx(1.8)
    assert dims["overall_width"]["value_m"] == pytest.approx(0.62)
    assert dims["overall_height"]["value_m"] == pytest.approx(1.1)
    assert dims["overall_length"]["value_mm"] == pytest.approx(1800.0)
    assert dims["overall_width"]["value_mm"] == pytest.approx(620.0)
    assert dims["overall_height"]["value_mm"] == pytest.approx(1100.0)
    assert dims["overall_length"]["view"] == "top"
    assert dims["overall_width"]["view"] == "top"
    assert dims["overall_height"]["view"] == "side"
    assert dims["overall_length"]["placement"] == "above_top_view"
    assert dims["overall_width"]["placement"] == "right_of_top_view"
    assert dims["overall_height"]["placement"] == "left_of_side_view"
    assert "1800.0 mm" in dims["overall_length"]["text"]
    assert all(item["reference_only"] is True for item in dims.values())

    gdt = doc["gdt"]
    assert gdt["reference_only"] is True
    assert "not ASME Y14.5 or ISO 1101" in gdt["standard_compliance"]
    assert [d["label"] for d in gdt["datums"]] == ["A", "B", "C"]
    assert [d["axis"] for d in gdt["datums"]] == ["x", "y", "z"]
    assert len(gdt["frames"]) == 2
    profile = gdt["frames"][0]
    assert profile["datums"] == ["A", "B", "C"]
    assert profile["reference_only"] is True
    assert profile["tolerance_mm"] == pytest.approx(1.5)
    assert "REFERENCE ONLY" in profile["text"]
    assert "PROFILE" in profile["text"]
    assert gdt["frames"][1]["reference_only"] is True
    assert gdt["frames"][1]["tolerance_mm"] == pytest.approx(1.12, abs=0.001)

    stack = doc["tolerance_stack"]
    assert stack["reference_only"] is True
    assert stack["passed"] is True
    assert stack["assumptions"]["position_tolerance_per_hierarchy_link_m"] == pytest.approx(0.0005)
    assert stack["assumptions"]["limit_fraction_of_envelope"] == pytest.approx(0.005)
    expected_axes = {
        "length": (1.8, 0.0015, 0.009, 0.1, 1.35),
        "width": (0.62, 0.001, 0.0031, -0.2, 0.15),
        "height": (1.1, 0.0015, 0.0055, 0.1, 0.75),
    }
    for axis, (envelope, worst, limit, min_pos, max_pos) in expected_axes.items():
        item = stack["axes"][axis]
        assert item["envelope_m"] == pytest.approx(envelope)
        assert item["worst_case_m"] == pytest.approx(worst)
        assert item["rss_m"] == pytest.approx(0.001118033989 if worst == 0.0015 else 0.000707106781, abs=1e-9)
        assert item["limit_m"] == pytest.approx(limit)
        assert item["passed"] is True
        assert item["min_contributor_count"] >= 1 and item["max_contributor_count"] >= 1
        assert item["min_contributors"] and item["max_contributors"]
        assert item["min_position_m"] == pytest.approx(min_pos)
        assert item["max_position_m"] == pytest.approx(max_pos)
    assert stack["axes"]["width"]["min_contributor_max_depth"] == 0
    assert stack["axes"]["length"]["min_contributor_max_depth"] == 1

    review = doc["review"]
    assert review["checker_approval"] == "pending"
    assert review["required"] is True
    assert review["fields"] == ["name", "date", "signature"]
    assert "No human checker" in review["note"]
    assert doc["checks"]["dimensions_annotated"] is True
    assert doc["checks"]["tolerance_stack_computed"] is True
    assert doc["checks"]["checker_approval_pending"] is True
    assert result["summary"]["dimensions"] == 3
    assert result["summary"]["checker_approval"] == "pending"
    assert result["summary"]["tolerance_stack_passed"] is True

    svg_text = "\n".join(
        (element.text or "") for element in ET.fromstring((job / "assembly_drawing.svg").read_bytes()).iter()
        if element.tag.endswith("text")
    ).upper()
    pdf_text = (PdfReader(str(job / "assembly_drawing.pdf")).pages[0].extract_text() or "").upper()
    needles = (
        "L = 1800.0 MM (REF)", "W = 620.0 MM (REF)", "H = 1100.0 MM (REF)",
        "REFERENCE ONLY", "CHECKER APPROVAL: PENDING", "TOLERANCE STACK-UP",
        "DATUM FRAME", "DATUMS: A=X-NORMAL", "[PROFILE | 1.50 MM | A | B | C]",
        "NOT ASME Y14.5 / ISO 1101 COMPLIANT", "HUMAN SIGN-OFF REQUIRED",
        "NAME:", "DATE:", "SIGNATURE:",
    )
    for needle in needles:
        assert needle in svg_text, f"SVG missing {needle!r}"
        assert needle in pdf_text, f"PDF missing {needle!r}"


def test_tolerance_stack_uses_spec_positions_and_patterns(tmp_path: Path) -> None:
    spec = fixture_spec()
    spec["components"][0]["pattern"]["count"] = 10  # z max moves from 0.65 to 0.85
    job = tmp_path / "job"
    proc, result = _run(job, _request(spec))
    assert proc.returncode == 0 and result["status"] == "passed", result.get("error")
    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))
    height = doc["tolerance_stack"]["axes"]["height"]
    assert height["max_position_m"] == pytest.approx(0.85)
    assert height["max_contributor_max_depth"] == 0
    assert height["min_contributor_max_depth"] == 1
    assert height["worst_case_m"] == pytest.approx(0.0015)
    assert height["rss_m"] == pytest.approx(0.001118033989, abs=1e-9)
    assert height["passed"] is True
    assert doc["gdt"]["frames"][0]["tolerance_mm"] == pytest.approx(1.5)


def test_tolerance_stack_reports_failed_reference_stack(tmp_path: Path) -> None:
    spec = fixture_spec()
    root = spec["components"][0]["id"]
    child = spec["components"][1]["id"]
    spec["components"].extend([
        _box([0.05, 0.05, 0.05], [0.1, -0.25, 0.1], "FIX-007", "frame", count=1, parent=child),
        _box([0.05, 0.05, 0.05], [0.1, 0.25, 0.1], "FIX-008", "frame", count=1, parent="frame.fix-007"),
    ])
    assert root == "frame.fix-001"
    job = tmp_path / "job"
    proc, result = _run(job, _request(spec))
    assert proc.returncode == 0 and result["status"] == "passed", result.get("error")
    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))
    width = doc["tolerance_stack"]["axes"]["width"]
    assert width["min_position_m"] == pytest.approx(-0.25)
    assert width["max_position_m"] == pytest.approx(0.25)
    assert width["worst_case_m"] == pytest.approx(0.0035)
    assert width["limit_m"] == pytest.approx(0.0031)
    assert width["passed"] is False
    assert doc["tolerance_stack"]["passed"] is False
    assert result["summary"]["tolerance_stack_passed"] is False
    assert doc["review"]["checker_approval"] == "pending"
    assert doc["checks"]["tolerance_stack_computed"] is True


def test_rebuild_is_byte_identical(tmp_path: Path) -> None:
    job_a, job_b = tmp_path / "a", tmp_path / "b"
    req = _request(fixture_spec())
    proc_a, res_a = _run(job_a, req)
    proc_b, res_b = _run(job_b, req)
    assert proc_a.returncode == 0 and proc_b.returncode == 0
    assert res_a["status"] == "passed" and res_b["status"] == "passed"
    for name in ("assembly_drawing.svg", "assembly_drawing.pdf", "assembly_drawing.json"):
        assert _sha(job_a / name) == _sha(job_b / name), name
    assert res_a["artifacts"] == res_b["artifacts"]


def test_views_come_from_step_extents(tmp_path: Path) -> None:
    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec()))
    assert proc.returncode == 0 and result["status"] == "passed", result.get("error")
    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))
    views = {view["name"]: view for view in doc["views"]}
    scale = doc["scale_factor"]
    bounds = {name: view["bounds_mm"] for name, view in views.items()}
    top_w = bounds["top"][2] - bounds["top"][0]
    top_h = bounds["top"][3] - bounds["top"][1]
    side_w = bounds["side"][2] - bounds["side"][0]
    side_h = bounds["side"][3] - bounds["side"][1]
    front_w = bounds["front"][2] - bounds["front"][0]
    front_h = bounds["front"][3] - bounds["front"][1]
    assert top_w == pytest.approx(1800.0 * scale, abs=1e-3)
    assert top_h == pytest.approx(620.0 * scale, abs=1e-3)
    assert side_w == pytest.approx(1800.0 * scale, abs=1e-3)
    assert side_h == pytest.approx(1100.0 * scale, abs=1e-3)
    assert front_w == pytest.approx(620.0 * scale, abs=1e-3)
    assert front_h == pytest.approx(1100.0 * scale, abs=1e-3)


def test_a4_custom_title_block(tmp_path: Path) -> None:
    from pypdf import PdfReader

    job = tmp_path / "job"
    drawing_spec = {
        "title": "FIXTURE GA SHEET",
        "drawing_number": "FIX-GA-002",
        "revision": "C",
        "sheet_size": "A4",
        "project": "LOOP TEST",
    }
    proc, result = _run(job, _request(fixture_spec(), drawing_spec=drawing_spec))
    assert proc.returncode == 0 and result["status"] == "passed", result.get("error")
    assert result["summary"]["sheet_size"] == "A4"
    doc = json.loads((job / "assembly_drawing.json").read_text(encoding="utf-8"))
    assert doc["sheet_size"] == "A4"
    assert doc["sheet"]["width_mm"] == 297.0
    assert doc["title_block"]["title"] == "FIXTURE GA SHEET"
    assert doc["title_block"]["drawing_number"] == "FIX-GA-002"
    assert doc["title_block"]["revision"] == "C"
    text = (PdfReader(str(job / "assembly_drawing.pdf")).pages[0].extract_text() or "").upper()
    for needle in ("FIXTURE GA SHEET", "FIX-GA-002", "REV: C", "LOOP TEST", "A4", "L = 1800.0 MM (REF)", "CHECKER APPROVAL: PENDING", "TOLERANCE STACK-UP"):
        assert needle in text
    assert doc["review"]["checker_approval"] == "pending"
    assert doc["tolerance_stack"]["passed"] is True
    assert doc["dimensions"][0]["value_m"] == pytest.approx(1.8)


def test_missing_step_fails_closed(tmp_path: Path) -> None:
    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec()), step=False)
    assert proc.returncode == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "missing_step"
    assert result["artifacts"] == []
    for name in ("assembly_drawing.svg", "assembly_drawing.pdf", "assembly_drawing.json"):
        assert not (job / name).exists()


def test_corrupt_step_fails_closed(tmp_path: Path) -> None:
    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec()), step=False, step_bytes=b"this is not a STEP file\n")
    assert proc.returncode == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_step"
    assert not (job / "assembly_drawing.pdf").exists()


def test_invalid_assembly_spec_rejected(tmp_path: Path) -> None:
    spec = fixture_spec()
    spec["envelope_m"]["length"] = 0.5  # outside bicycle class limits
    job = tmp_path / "job"
    proc, result = _run(job, _request(spec), step=False)
    assert proc.returncode == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec"
    assert not (job / "assembly_drawing.svg").exists()


def test_parent_cycle_rejected(tmp_path: Path) -> None:
    spec = fixture_spec()
    spec["components"][1]["parent"] = spec["components"][1]["id"]  # self-parent
    job = tmp_path / "job"
    proc, result = _run(job, _request(spec), step=False)
    assert proc.returncode == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec"


def test_bad_drawing_spec_rejected(tmp_path: Path) -> None:
    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec(), drawing_spec={"sheet_size": "B5"}))
    assert proc.returncode == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_drawing_spec"
    assert result["artifacts"] == []

    job2 = tmp_path / "job2"
    proc2, result2 = _run(job2, _request(fixture_spec(), drawing_spec={"unknown": "x"}))
    assert proc2.returncode == 0
    assert result2["status"] == "failed"
    assert result2["error"]["code"] == "invalid_drawing_spec"


def test_wrong_adapter_and_malformed_request(tmp_path: Path) -> None:
    job = tmp_path / "job"
    proc, result = _run(job, _request(fixture_spec(), adapter="draw"))
    assert proc.returncode == 2
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request"

    job_bad = tmp_path / "job_bad"
    job_bad.mkdir()
    (job_bad / "request.json").write_text("{not json", encoding="utf-8")
    proc_bad = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(job_bad / "request.json"), "--out", str(job_bad)],
        cwd=str(ROOT), env=ENV, capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc_bad.returncode == 2
    bad_result = json.loads((job_bad / "result.json").read_text(encoding="utf-8"))
    assert bad_result["status"] == "failed"
    assert bad_result["error"]["code"] == "malformed_request"
