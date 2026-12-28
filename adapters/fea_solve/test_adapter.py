"""Gate tests for the Gmsh + CalculiX FEA adapter.

Run with:
  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python -m pytest adapters/fea_solve/test_adapter.py -q
"""
from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import sys
from pathlib import Path

import cadquery as cq
import pytest

ADAPTER = Path(__file__).resolve().with_name("adapter.py")
PLATE_SPEC = {
    "schema": "loop.design-spec.v1",
    "family": "mounting_plate",
    "material_id": "steel_1018_nominal",
    "parameters": {
        "length_m": 0.120,
        "width_m": 0.080,
        "thickness_m": 0.006,
        "corner_radius_m": 0.004,
        "hole_diameter_m": 0.008,
        "hole_inset_m": 0.012,
        "hole_count": 4,
    },
}
ANALYSIS = {
    "schema": "loop.analysis-spec.v1",
    "load_case": "tip_load",
    "description": "Clamp x=0. Apply force at the centre of x=L.",
    "fixed_face": "x_min",
    "force_vector_n": [0.0, 0.0, -500.0],
    "mesh_levels": ["coarse", "fine"],
}


def _plate_step(path: Path, *, length: float, width: float, thickness: float, radius: float, hole: float, inset: float, holes: bool = True) -> None:
    part = cq.Workplane("XY").box(length, width, thickness, centered=(False, False, False))
    if holes and radius > 0:
        part = part.edges("|Z").fillet(radius)
    if holes:
        part = (
            part.faces(">Z")
            .workplane()
            .pushPoints([(inset, inset), (length - inset, inset), (length - inset, width - inset), (inset, width - inset)])
            .hole(hole)
        )
    cq.exporters.export(part, str(path))


def _qa(length: float, width: float, thickness: float, *, passed: bool = True) -> dict:
    return {
        "schema": "loop.geometry-qa.v1",
        "passed": passed,
        "checks": {
            "valid_solid": passed,
            "single_solid": passed,
            "bounds_match": passed,
            "volume_match": passed,
            "mass_match": passed,
            "holes_match": passed,
            "fillets_match": passed,
        },
        "measured": {"bounds_mm": {"x": [0.0, length], "y": [0.0, width], "z": [0.0, thickness]}},
        "errors": [] if passed else ["synthetic QA failure"],
    }


def _request(request_id: str, mesh_level: str, *, spec: dict | None = None) -> dict:
    return {
        "schema": "loop.adapter-request.v1",
        "request_id": request_id,
        "adapter": "fea_solve",
        "input": {
            "design_spec": spec or PLATE_SPEC,
            "analysis_spec": ANALYSIS,
            "mesh_level": mesh_level,
        },
    }


def _run(job: Path, level: str = "coarse") -> subprocess.CompletedProcess[str]:
    req = job / f"request-{level}.json"
    req.write_text(json.dumps(_request(f"test-{level}", level)), encoding="utf-8")
    return subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req), "--out", str(job)],
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )


@pytest.fixture(scope="module")
def plate_job(tmp_path_factory: pytest.TempPathFactory) -> Path:
    job = tmp_path_factory.mktemp("plate-job")
    L, W, T, R, D, E = 120.0, 80.0, 6.0, 4.0, 8.0, 12.0
    _plate_step(job / "model.step", length=L, width=W, thickness=T, radius=R, hole=D, inset=E)
    (job / "geometry-qa.json").write_text(json.dumps(_qa(L, W, T)), encoding="utf-8")
    return job


def _results_for_level(job: Path, level: str, *, keep: bool = True) -> tuple[dict, dict]:
    proc = _run(job, level)
    assert proc.returncode == 0, proc.stdout + "\n" + proc.stderr
    result = json.loads((job / "result.json").read_text(encoding="utf-8"))
    fea = json.loads((job / "fea-result.json").read_text(encoding="utf-8"))
    if keep:
        shutil.copy(job / "fea-result.json", job / f"fea-result-{level}.json")
    return result, fea


def test_plate_coarse_and_fine_solve_and_converge(plate_job: Path) -> None:
    coarse_result, coarse = _results_for_level(plate_job, "coarse")
    fine_result, fine = _results_for_level(plate_job, "fine")

    for result, level in ((coarse_result, "coarse"), (fine_result, "fine")):
        assert result["schema"] == "loop.adapter-result.v1"
        assert result["adapter"] == "fea_solve"
        assert result["request_id"] == f"test-{level}"
        assert result["status"] == "passed"
        assert result["error"] is None
        assert result["engine"]["name"] == "calculix"
        assert len(result["artifacts"]) == 1
        artifact = result["artifacts"][0]
        saved = plate_job / f"fea-result-{level}.json"
        assert artifact["path"] == "fea-result.json"
        assert artifact["bytes"] == saved.stat().st_size
        assert artifact["sha256"] == hashlib.sha256(saved.read_bytes()).hexdigest()
        assert result["summary"]["mesh_level"] == level

    for payload, level in ((coarse, "coarse"), (fine, "fine")):
        assert payload["schema"] == "loop.fea-result.v1"
        assert payload["solver"] == "calculix"
        assert payload["mesh_level"] == level
        assert payload["status"] == "solved"
        assert payload["converged"] is True
        assert payload["mesh"]["element_type"] == "C3D10"
        assert payload["mesh"]["nodes"] > 1000
        assert payload["mesh"]["elements"] > 1000
        assert 1.0 < payload["mesh"]["target_size_mm"] < 10.0
        assert 100e6 < payload["max_von_mises_pa"] < 400e6
        assert 0.0005 < payload["max_deflection_m"] < 0.002
        assert payload["safety_factor"] == pytest.approx(370e6 / payload["max_von_mises_pa"], rel=1e-9)
        assert payload["applied_force_n"] == pytest.approx(500.0, rel=1e-9)
        assert payload["reaction_force_n"] == pytest.approx(500.0, rel=0.02)
        assert payload["reaction_balance_error_pct"] <= 2.0
        assert isinstance(payload["warnings"], list) and payload["warnings"]

    assert fine["mesh"]["target_size_mm"] < coarse["mesh"]["target_size_mm"]
    assert fine["mesh"]["nodes"] > coarse["mesh"]["nodes"]
    assert fine["mesh"]["elements"] > coarse["mesh"]["elements"]

    stress_change = abs(fine["max_von_mises_pa"] - coarse["max_von_mises_pa"]) / abs(fine["max_von_mises_pa"]) * 100.0
    deflection_change = abs(fine["max_deflection_m"] - coarse["max_deflection_m"]) / abs(fine["max_deflection_m"]) * 100.0
    assert stress_change <= 5.0, f"stress mesh change {stress_change:.2f}%"
    assert deflection_change <= 5.0, f"deflection mesh change {deflection_change:.2f}%"


def test_plain_coupon_matches_beam_theory(tmp_path: Path) -> None:
    L, W, T, R, D, E = 120.0, 20.0, 6.0, 2.0, 6.0, 6.0
    _plate_step(tmp_path / "model.step", length=L, width=W, thickness=T, radius=R, hole=D, inset=E, holes=False)
    (tmp_path / "geometry-qa.json").write_text(json.dumps(_qa(L, W, T)), encoding="utf-8")
    spec = {
        **PLATE_SPEC,
        "parameters": {
            "length_m": L / 1000,
            "width_m": W / 1000,
            "thickness_m": T / 1000,
            "corner_radius_m": R / 1000,
            "hole_diameter_m": D / 1000,
            "hole_inset_m": E / 1000,
            "hole_count": 4,
        },
    }
    req = {
        "schema": "loop.adapter-request.v1",
        "request_id": "coupon",
        "adapter": "fea_solve",
        "input": {"design_spec": spec, "analysis_spec": ANALYSIS, "mesh_level": "coarse"},
    }
    req_path = tmp_path / "request.json"
    req_path.write_text(json.dumps(req), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + "\n" + proc.stderr
    fea = json.loads((tmp_path / "fea-result.json").read_text(encoding="utf-8"))
    # Euler-Bernoulli cantilever with a solid rectangular section:
    # delta = P L^3 / (3 E I), I = W T^3 / 12.
    second_moment = W * T**3 / 12.0
    expected_mm = 500.0 * L**3 / (3.0 * 205000.0 * second_moment)
    measured_mm = fea["max_deflection_m"] * 1000.0
    error_pct = abs(measured_mm - expected_mm) / expected_mm * 100.0
    assert error_pct <= 5.0, f"beam theory error {error_pct:.2f}% ({measured_mm:.4f} vs {expected_mm:.4f} mm)"
    assert fea["reaction_force_n"] == pytest.approx(500.0, rel=0.02)


def _negative_job(tmp_path: Path, plate_job: Path, *, qa: dict | None, level: str = "coarse") -> tuple[Path, dict]:
    shutil.copy(plate_job / "model.step", tmp_path / "model.step")
    if qa is not None:
        (tmp_path / "geometry-qa.json").write_text(json.dumps(qa), encoding="utf-8")
    req = _request("negative", level)
    (tmp_path / "request.json").write_text(json.dumps(req), encoding="utf-8")
    return tmp_path / "request.json", req


def test_missing_qa_fails_closed(tmp_path: Path, plate_job: Path) -> None:
    req_path, _ = _negative_job(tmp_path, plate_job, qa=None)
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc.returncode != 0
    result = json.loads((tmp_path / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "missing_geometry_qa"
    assert not (tmp_path / "fea-result.json").exists()


def test_failed_qa_fails_closed(tmp_path: Path, plate_job: Path) -> None:
    req_path, _ = _negative_job(tmp_path, plate_job, qa=_qa(120.0, 80.0, 6.0, passed=False))
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc.returncode != 0
    result = json.loads((tmp_path / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "geometry_qa_failed"


def test_bad_mesh_level_rejected(tmp_path: Path, plate_job: Path) -> None:
    req_path, _ = _negative_job(tmp_path, plate_job, qa=_qa(120.0, 80.0, 6.0), level="medium")
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc.returncode != 0
    result = json.loads((tmp_path / "result.json").read_text(encoding="utf-8"))
    assert result["error"]["code"] == "invalid_request"


def test_qa_bounds_mismatch_rejected(tmp_path: Path, plate_job: Path) -> None:
    qa = _qa(120.0, 80.0, 6.0)
    qa["measured"]["bounds_mm"]["x"] = [-60.0, 60.0]
    req_path, _ = _negative_job(tmp_path, plate_job, qa=qa)
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc.returncode != 0
    result = json.loads((tmp_path / "result.json").read_text(encoding="utf-8"))
    assert result["error"]["code"] == "geometry_qa_mismatch"


def test_wrong_adapter_name_rejected(tmp_path: Path, plate_job: Path) -> None:
    req_path, req = _negative_job(tmp_path, plate_job, qa=_qa(120.0, 80.0, 6.0))
    req["adapter"] = "cad_build"
    req_path.write_text(json.dumps(req), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(req_path), "--out", str(tmp_path)],
        capture_output=True, text=True, timeout=60, check=False,
    )
    assert proc.returncode != 0
    result = json.loads((tmp_path / "result.json").read_text(encoding="utf-8"))
    assert result["error"]["code"] == "invalid_request"
