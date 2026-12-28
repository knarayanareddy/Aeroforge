"""Gate tests for the cad_build and cad_check adapters on the ten Gate 0 plates."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
BUILD = Path(__file__).resolve().parent / "adapter.py"
CHECK = REPO_ROOT / "adapters" / "cad_check" / "adapter.py"
EXAMPLES = REPO_ROOT / "gate0" / "examples.json"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")


def child_env() -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    return env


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


def write_request(path: Path, adapter: str, spec: object | None, *, request_id: str = "test-req", schema: str = "loop.adapter-request.v1") -> Path:
    body = {
        "schema": schema,
        "request_id": request_id,
        "adapter": adapter,
        "input": {} if spec is None else {"design_spec": spec},
    }
    path.write_text(json.dumps(body), encoding="utf-8")
    return path


def run_adapter(adapter: Path, request: Path, out_dir: Path, *, cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(adapter), "--request", str(request), "--out", str(out_dir)],
        cwd=str(cwd) if cwd else None,
        env=child_env(),
        text=True,
        capture_output=True,
        timeout=180,
    )


def load_examples() -> list[dict]:
    return json.loads(EXAMPLES.read_text(encoding="utf-8"))["examples"]


def expected_volume_m3(example: dict) -> float:
    length = example["length_m"] * 1000.0
    width = example["width_m"] * 1000.0
    thickness = example["thickness_m"] * 1000.0
    radius = example["corner_radius_m"] * 1000.0
    diameter = example["hole_diameter_m"] * 1000.0
    area = length * width - (4.0 - math.pi) * radius**2
    hole_area = 4.0 * math.pi * (diameter / 2.0) ** 2
    return (area - hole_area) * thickness * 1e-9


def verify_artifact(out_dir: Path, entry: dict) -> None:
    path = out_dir / entry["path"]
    assert path.is_file(), entry
    data = path.read_bytes()
    assert entry["bytes"] == len(data)
    assert entry["sha256"] == hashlib.sha256(data).hexdigest()


@pytest.mark.parametrize("example", load_examples(), ids=lambda e: e["id"])
def test_build_then_independent_check_passes_for_all_gate0_plates(tmp_path: Path, example: dict) -> None:
    out_dir = tmp_path / example["id"]
    request = write_request(tmp_path / "build.json", "cad_build", spec_from(example), request_id=example["id"])
    started = time.perf_counter()
    built = run_adapter(BUILD, request, out_dir)
    build_seconds = time.perf_counter() - started
    assert built.returncode == 0, built.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["schema"] == "loop.adapter-result.v1"
    assert result["adapter"] == "cad_build"
    assert result["request_id"] == example["id"]
    assert result["status"] == "passed", result
    assert result["error"] is None
    assert result["engine"]["name"] == "cadquery"
    assert (out_dir / "model.step").is_file()
    assert (out_dir / "build-meta.json").is_file()
    listed = {entry["path"]: entry for entry in result["artifacts"]}
    assert set(listed) == {"model.step", "build-meta.json"}
    for entry in result["artifacts"]:
        verify_artifact(out_dir, entry)

    expected_v = expected_volume_m3(example)
    assert result["summary"]["volume_m3"] == pytest.approx(expected_v, rel=1e-9)
    assert result["summary"]["mass_kg"] == pytest.approx(expected_v * 7850.0, rel=1e-9)
    assert result["summary"]["hole_count"] == 4
    assert result["summary"]["corner_radius_m"] == pytest.approx(example["corner_radius_m"])

    meta = json.loads((out_dir / "build-meta.json").read_text(encoding="utf-8"))
    assert meta["schema"] == "loop.build-meta.v1"
    assert meta["design"]["hole_count"] == 4
    assert len(meta["design"]["hole_centers_mm"]) == 4

    check_request = write_request(tmp_path / "check.json", "cad_check", spec_from(example), request_id=example["id"])
    checked = run_adapter(CHECK, check_request, out_dir)
    assert checked.returncode == 0, checked.stderr
    qa_result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert qa_result["adapter"] == "cad_check"
    assert qa_result["status"] == "passed", qa_result
    assert qa_result["error"] is None
    assert [entry["path"] for entry in qa_result["artifacts"]] == ["geometry-qa.json"]
    verify_artifact(out_dir, qa_result["artifacts"][0])
    qa = json.loads((out_dir / "geometry-qa.json").read_text(encoding="utf-8"))
    assert qa["schema"] == "loop.geometry-qa.v1"
    assert qa["passed"] is True, qa
    assert set(qa["checks"]) == {
        "valid_solid",
        "single_solid",
        "bounds_match",
        "volume_match",
        "mass_match",
        "holes_match",
        "fillets_match",
    }
    assert all(qa["checks"].values())
    assert qa["errors"] == []
    assert qa["measured"]["hole_count"] == 4
    assert len(qa["measured"]["hole_diameters_m"]) == 4
    assert all(d == pytest.approx(example["hole_diameter_m"], abs=1e-9) for d in qa["measured"]["hole_diameters_m"])
    assert len(qa["measured"]["hole_centers_mm"]) == 4
    assert qa["measured"]["corner_fillet_count"] == 4
    assert qa["measured"]["volume_m3"] == pytest.approx(expected_v, rel=1e-9)
    assert qa["measured"]["bounds_mm"]["x"] == pytest.approx([0.0, example["length_m"] * 1000.0], abs=0.01)
    assert qa["measured"]["bounds_mm"]["y"] == pytest.approx([0.0, example["width_m"] * 1000.0], abs=0.01)
    assert qa["measured"]["bounds_mm"]["z"] == pytest.approx([0.0, example["thickness_m"] * 1000.0], abs=0.01)
    # The build must be independent of the current working directory.
    cwd_out = tmp_path / f"{example['id']}-cwd"
    cwd_built = run_adapter(BUILD, request, cwd_out, cwd=Path("/tmp"))
    assert cwd_built.returncode == 0, cwd_built.stderr
    assert json.loads((cwd_out / "result.json").read_text())["status"] == "passed"
    assert build_seconds < 30.0, build_seconds


def test_rebuild_in_same_directory_is_deterministic_and_replaces_model(tmp_path: Path) -> None:
    example = load_examples()[0]
    out_dir = tmp_path / "same"
    request = write_request(tmp_path / "build.json", "cad_build", spec_from(example))
    first = run_adapter(BUILD, request, out_dir)
    assert first.returncode == 0
    first_meta = (out_dir / "build-meta.json").read_bytes()
    first_hashes = {a["path"]: a["sha256"] for a in json.loads((out_dir / "result.json").read_text())["artifacts"]}
    second = run_adapter(BUILD, request, out_dir)
    assert second.returncode == 0
    second_meta = (out_dir / "build-meta.json").read_bytes()
    second_hashes = {a["path"]: a["sha256"] for a in json.loads((out_dir / "result.json").read_text())["artifacts"]}
    assert first_meta == second_meta
    assert first_hashes == second_hashes


@pytest.mark.parametrize(
    "mutate",
    [
        pytest.param(lambda s: s["parameters"].__setitem__("length_m", 0.0), id="zero-length"),
        pytest.param(lambda s: s["parameters"].__setitem__("thickness_m", -0.006), id="negative-thickness"),
        pytest.param(lambda s: s["parameters"].__setitem__("corner_radius_m", -0.001), id="negative-fillet"),
        pytest.param(lambda s: s["parameters"].__setitem__("hole_count", 3), id="wrong-hole-count"),
        pytest.param(lambda s: s["parameters"].__setitem__("hole_inset_m", 0.004), id="hole-inset-too-small"),
        pytest.param(lambda s: s["parameters"].__setitem__("corner_radius_m", 0.05), id="fillet-too-large"),
        pytest.param(lambda s: s["parameters"].__setitem__("hole_inset_m", 0.007), id="hole-fillet-clearance"),
        pytest.param(lambda s: s["parameters"].__setitem__("length_m", float("nan")), id="nan-dimension"),
        pytest.param(lambda s: s["parameters"].__setitem__("width_m", True), id="bool-dimension"),
        pytest.param(lambda s: s["parameters"].__setitem__("extra_m", 0.1), id="unknown-parameter"),
        pytest.param(lambda s: s.pop("parameters"), id="missing-parameters"),
        pytest.param(lambda s: s.__setitem__("family", "bracket"), id="wrong-family"),
        pytest.param(lambda s: s.__setitem__("material_id", "aluminium"), id="wrong-material"),
        pytest.param(lambda s: s.__setitem__("schema", "loop.design-spec.v0"), id="wrong-spec-schema"),
    ],
)
def test_invalid_design_spec_is_rejected_without_model(tmp_path: Path, mutate) -> None:
    spec = spec_from(load_examples()[0])
    mutate(spec)
    out_dir = tmp_path / "bad"
    # Seed stale outputs to prove a failed rebuild does not leave a usable old model.
    out_dir.mkdir()
    (out_dir / "model.step").write_text("stale", encoding="utf-8")
    (out_dir / "build-meta.json").write_text("{}", encoding="utf-8")
    request = write_request(tmp_path / "build.json", "cad_build", spec)
    proc = run_adapter(BUILD, request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_design_spec", result
    assert result["artifacts"] == []
    assert not (out_dir / "model.step").exists()
    assert not (out_dir / "build-meta.json").exists()


def test_malformed_envelope_is_nonzero_and_writes_failed_result(tmp_path: Path) -> None:
    request = write_request(tmp_path / "bad-envelope.json", "cad_build", spec_from(load_examples()[0]), schema="loop.unknown.v1")
    out_dir = tmp_path / "out"
    proc = run_adapter(BUILD, request, out_dir)
    assert proc.returncode == 2
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request"
    assert "schema" in result["error"]["message"]
