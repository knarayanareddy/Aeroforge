"""Tamper and edge-case tests for the independent cad_check adapter."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
BUILD = REPO_ROOT / "adapters" / "cad_build" / "adapter.py"
CHECK = Path(__file__).resolve().parent / "adapter.py"
EXAMPLES = REPO_ROOT / "gate0" / "examples.json"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")


def child_env() -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    return env


def examples() -> list[dict]:
    return json.loads(EXAMPLES.read_text(encoding="utf-8"))["examples"]


def spec_from(example: dict) -> dict:
    return {
        "schema": "loop.design-spec.v1",
        "family": "mounting_plate",
        "material_id": "steel_1018_nominal",
        "parameters": {
            key: example[key]
            for key in (
                "length_m",
                "width_m",
                "thickness_m",
                "corner_radius_m",
                "hole_diameter_m",
                "hole_inset_m",
                "hole_count",
            )
        },
    }


def write_request(path: Path, adapter: str, spec: dict, *, request_id: str = "check-test") -> Path:
    path.write_text(
        json.dumps(
            {
                "schema": "loop.adapter-request.v1",
                "request_id": request_id,
                "adapter": adapter,
                "input": {"design_spec": spec},
            }
        ),
        encoding="utf-8",
    )
    return path


def run_adapter(adapter: Path, request: Path, out_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(adapter), "--request", str(request), "--out", str(out_dir)],
        env=child_env(),
        text=True,
        capture_output=True,
        timeout=180,
    )


def build_valid(tmp_path: Path, example: dict) -> tuple[Path, Path]:
    out_dir = tmp_path / example["id"]
    req = write_request(tmp_path / f"{example['id']}-build.json", "cad_build", spec_from(example))
    proc = run_adapter(BUILD, req, out_dir)
    assert proc.returncode == 0, proc.stderr
    assert json.loads((out_dir / "result.json").read_text())["status"] == "passed"
    return out_dir, req


def check(out_dir: Path, example: dict, tmp_path: Path, *, spec: dict | None = None) -> tuple[int, dict, dict]:
    req = write_request(tmp_path / f"{example['id']}-check.json", "cad_check", spec if spec is not None else spec_from(example))
    proc = run_adapter(CHECK, req, out_dir)
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    qa = json.loads((out_dir / "geometry-qa.json").read_text(encoding="utf-8"))
    return proc.returncode, result, qa


def test_missing_model_step_fails_closed_but_writes_qa(tmp_path: Path) -> None:
    example = examples()[0]
    out_dir = tmp_path / "empty"
    out_dir.mkdir()
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "geometry_qa_failed"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solid"] is False
    assert any("model.step is missing" in error for error in qa["errors"])
    assert [a["path"] for a in result["artifacts"]] == ["geometry-qa.json"]


def test_swapped_step_from_another_plate_fails_bounds_and_volume(tmp_path: Path) -> None:
    first, second = examples()[0], examples()[1]
    out_a, _ = build_valid(tmp_path, first)
    out_b, _ = build_valid(tmp_path, second)
    shutil.copyfile(out_b / "model.step", out_a / "model.step")
    code, result, qa = check(out_a, first, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["bounds_match"] is False
    assert qa["checks"]["volume_match"] is False
    assert qa["checks"]["holes_match"] is False  # second plate has different hole diameter/centers


def test_plate_without_holes_fails_hole_check_even_with_valid_solid(tmp_path: Path) -> None:
    import cadquery as cq

    example = examples()[0]
    out_dir, _ = build_valid(tmp_path, example)
    l_mm, w_mm, t_mm = example["length_m"] * 1000, example["width_m"] * 1000, example["thickness_m"] * 1000
    r_mm = example["corner_radius_m"] * 1000
    body = cq.Workplane("XY").box(l_mm, w_mm, t_mm, centered=(False, False, False)).edges("|Z").fillet(r_mm)
    cq.exporters.export(body, str(out_dir / "model.step"), exportType="STEP")
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["checks"]["valid_solid"] is True
    assert qa["checks"]["single_solid"] is True
    assert qa["checks"]["holes_match"] is False
    assert qa["checks"]["volume_match"] is False
    assert qa["measured"]["hole_count"] == 0


def test_moved_hole_fails_even_when_volume_and_count_match(tmp_path: Path) -> None:
    import cadquery as cq

    example = examples()[0]
    out_dir, _ = build_valid(tmp_path, example)
    l_mm, w_mm, t_mm = example["length_m"] * 1000, example["width_m"] * 1000, example["thickness_m"] * 1000
    r_mm = example["corner_radius_m"] * 1000
    d_mm, e_mm = example["hole_diameter_m"] * 1000, example["hole_inset_m"] * 1000
    centers = [(e_mm + 2.0, e_mm), (l_mm - e_mm, e_mm), (l_mm - e_mm, w_mm - e_mm), (e_mm, w_mm - e_mm)]
    body = (
        cq.Workplane("XY")
        .box(l_mm, w_mm, t_mm, centered=(False, False, False))
        .edges("|Z")
        .fillet(r_mm)
        .faces(">Z")
        .workplane()
        .pushPoints(centers)
        .hole(d_mm)
    )
    cq.exporters.export(body, str(out_dir / "model.step"), exportType="STEP")
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["checks"]["volume_match"] is True
    assert qa["checks"]["holes_match"] is False
    assert any("hole mismatch" in error for error in qa["errors"])


def test_corrupt_step_fails_without_crashing(tmp_path: Path) -> None:
    example = examples()[0]
    out_dir = tmp_path / "corrupt"
    out_dir.mkdir()
    (out_dir / "model.step").write_text("this is not a STEP file\n", encoding="utf-8")
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solid"] is False
    assert any("STEP import failed" in error for error in qa["errors"])


def test_zero_fillet_plate_passes(tmp_path: Path) -> None:
    example = dict(examples()[0])
    example["id"] = "zero-fillet"
    example["corner_radius_m"] = 0.0
    out_dir, _ = build_valid(tmp_path, example)
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0, result
    assert result["status"] == "passed", qa
    assert qa["passed"] is True
    assert qa["measured"]["corner_fillet_count"] == 0
    assert qa["checks"]["fillets_match"] is True


def test_plate_with_an_extra_fillet_when_radius_is_zero_fails(tmp_path: Path) -> None:
    import cadquery as cq

    example = dict(examples()[0])
    example["id"] = "unexpected-fillet"
    example["corner_radius_m"] = 0.0
    out_dir, _ = build_valid(tmp_path, example)
    l_mm, w_mm, t_mm = example["length_m"] * 1000, example["width_m"] * 1000, example["thickness_m"] * 1000
    d_mm, e_mm = example["hole_diameter_m"] * 1000, example["hole_inset_m"] * 1000
    centers = [(e_mm, e_mm), (l_mm - e_mm, e_mm), (l_mm - e_mm, w_mm - e_mm), (e_mm, w_mm - e_mm)]
    body = (
        cq.Workplane("XY")
        .box(l_mm, w_mm, t_mm, centered=(False, False, False))
        .edges("|Z")
        .fillet(4.0)
        .faces(">Z")
        .workplane()
        .pushPoints(centers)
        .hole(d_mm)
    )
    cq.exporters.export(body, str(out_dir / "model.step"), exportType="STEP")
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["checks"]["fillets_match"] is False
    assert qa["measured"]["corner_fillet_count"] == 4


def test_invalid_spec_is_rejected_before_reading_step(tmp_path: Path) -> None:
    example = examples()[0]
    spec = spec_from(example)
    spec["parameters"]["thickness_m"] = -1.0
    out_dir = tmp_path / "bad-spec"
    out_dir.mkdir()
    req = write_request(tmp_path / "bad-spec-check.json", "cad_check", spec)
    proc = run_adapter(CHECK, req, out_dir)
    assert proc.returncode == 0
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_design_spec"
    assert result["artifacts"] == []
    assert not (out_dir / "geometry-qa.json").exists()


def test_check_ignores_a_forged_build_meta(tmp_path: Path) -> None:
    import cadquery as cq

    example = examples()[0]
    out_dir, _ = build_valid(tmp_path, example)
    # Replace the model with a plain solid and lie in build-meta.json.
    l_mm, w_mm, t_mm = example["length_m"] * 1000, example["width_m"] * 1000, example["thickness_m"] * 1000
    body = cq.Workplane("XY").box(l_mm, w_mm, t_mm, centered=(False, False, False))
    cq.exporters.export(body, str(out_dir / "model.step"), exportType="STEP")
    (out_dir / "build-meta.json").write_text(
        json.dumps({"schema": "loop.build-meta.v1", "note": "forged, must be ignored"}), encoding="utf-8"
    )
    code, result, qa = check(out_dir, example, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["checks"]["holes_match"] is False
    assert qa["checks"]["volume_match"] is False
