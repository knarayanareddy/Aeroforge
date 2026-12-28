"""Independent-check tests for the assembly_check adapter.

The checker must never trust build metadata. These tests build one real fixture
with the assembly_build adapter (as a subprocess) and then tamper with copies.
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
CHECK = HERE / "adapter.py"
BUILD = HERE.parent / "assembly_build" / "adapter.py"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")
CHECK_NAMES = {
    "valid_solids", "solid_count_match", "bounds_within_envelope", "scale_match",
    "volume_match", "mass_budget", "materials_resolved", "subsystems_present", "instance_budget",
}


def child_env() -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    return env


def fixture_spec() -> dict:
    """Same valid 30-instance bicycle-sized fixture that covers every kind."""
    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "fixture-bicycle-01",
        "vehicle_class": "bicycle",
        "designation": "Fixture bicycle covering every component kind",
        "description": "Test fixture with one instance of each kind and a valid 30-instance detail count.",
        "envelope_m": {"length": 1.8, "width": 0.65, "height": 1.1},
        "mass_budget_kg": 300.0,
        "components": [
            {"id": "frame.shell", "name": "Envelope proof block", "part_number": "FIX-FRM-001", "subsystem": "frame", "kind": "box", "material_id": "seat_foam", "parameters": {"size_m": [1.8, 0.65, 1.1]}, "position_m": [0.9, 0.0, 0.55]},
            {"id": "brakes.mount", "name": "Brake mount plate", "part_number": "FIX-BRK-001", "subsystem": "brakes", "kind": "plate", "material_id": "steel_1018_nominal", "parameters": {"length_m": 0.08, "width_m": 0.06, "thickness_m": 0.005, "corner_radius_m": 0.004, "hole_diameter_m": 0.004, "hole_inset_m": 0.008, "hole_count": 4}, "position_m": [0.1, -0.1, 0.1]},
            {"id": "frame.tube", "name": "Frame tube", "part_number": "FIX-FRM-002", "subsystem": "frame", "kind": "tube", "material_id": "aluminum_6061_t6", "parameters": {"start_m": [0.2, 0.0, 0.2], "end_m": [0.5, 0.0, 0.2], "outer_diameter_m": 0.02, "wall_thickness_m": 0.002}},
            {"id": "frame.rod", "name": "Frame rod", "part_number": "FIX-FRM-003", "subsystem": "frame", "kind": "rod", "material_id": "steel_1018_nominal", "parameters": {"start_m": [0.2, 0.1, 0.3], "end_m": [0.5, 0.1, 0.3], "diameter_m": 0.01}},
            {"id": "wheels.wheel", "name": "Wheel", "part_number": "FIX-WHL-001", "subsystem": "wheels", "kind": "wheel", "material_id": "rubber_tire", "parameters": {"outer_diameter_m": 0.66, "width_m": 0.08, "rim_diameter_m": 0.50, "tire_thickness_m": 0.008, "rim_width_m": 0.06, "rim_inner_diameter_m": 0.42, "hub_diameter_m": 0.08, "hub_width_m": 0.05, "spoke_count": 5, "spoke_width_m": 0.012, "spoke_depth_m": 0.04}, "position_m": [0.9, -0.2, 0.34]},
            {"id": "drivetrain.fin", "name": "Aero fin test wing", "part_number": "FIX-DRV-001", "subsystem": "drivetrain", "kind": "wing", "material_id": "carbon_fiber_epoxy", "parameters": {"root_chord_m": 0.2, "tip_chord_m": 0.1, "semi_span_m": 0.15, "thickness_ratio": 0.12, "sweep_deg": 10.0, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": 0.003}, "position_m": [0.2, 0.0, 0.75]},
            {"id": "drivetrain.body", "name": "Fuselage test shell", "part_number": "FIX-DRV-002", "subsystem": "drivetrain", "kind": "fuselage", "material_id": "carbon_fiber_epoxy", "parameters": {"length_m": 0.3, "start_width_m": 0.12, "start_height_m": 0.12, "end_width_m": 0.08, "end_height_m": 0.08, "wall_thickness_m": 0.004}, "position_m": [0.3, 0.0, 0.5]},
            {"id": "cockpit.duct", "name": "Nacelle test duct", "part_number": "FIX-CKP-001", "subsystem": "cockpit", "kind": "nacelle", "material_id": "aluminum_6061_t6", "parameters": {"length_m": 0.15, "inlet_diameter_m": 0.12, "outlet_diameter_m": 0.10, "wall_thickness_m": 0.004}, "position_m": [0.7, 0.05, 0.7]},
            {"id": "frame.pins", "name": "Frame pin", "part_number": "FIX-FRM-004", "subsystem": "frame", "kind": "box", "material_id": "steel_1018_nominal", "parameters": {"size_m": [0.01, 0.01, 0.01]}, "position_m": [0.05, 0.0, 0.05], "pattern": {"count": 22, "offset_m": [0.005, 0.0, 0.0]}},
        ],
    }


def write_request(path: Path, spec: object | None, *, adapter: str = "assembly_check",
                  schema: str = "loop.adapter-request.v1", request_id: str = "check-test") -> Path:
    payload = {} if spec is None else {"assembly_spec": spec}
    path.write_text(
        json.dumps({"schema": schema, "request_id": request_id, "adapter": adapter, "input": payload}),
        encoding="utf-8",
    )
    return path


def run_adapter(script: Path, request: Path, out_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(script), "--request", str(request), "--out", str(out_dir)],
        env=child_env(),
        text=True,
        capture_output=True,
        timeout=180,
    )


def verify_artifact(out_dir: Path, entry: dict) -> None:
    path = out_dir / entry["path"]
    assert path.is_file(), entry
    data = path.read_bytes()
    assert entry["bytes"] == len(data)
    assert entry["sha256"] == hashlib.sha256(data).hexdigest()


@pytest.fixture(scope="session")
def built_job(tmp_path_factory: pytest.TempPathFactory) -> Path:
    root = tmp_path_factory.mktemp("built")
    out_dir = root / "job"
    request = write_request(root / "build.json", fixture_spec(), adapter="assembly_build", request_id="seed")
    proc = run_adapter(BUILD, request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "passed", result
    return out_dir


def fresh_job(built_job: Path, tmp_path: Path) -> Path:
    out_dir = tmp_path / "job"
    shutil.copytree(built_job, out_dir)
    return out_dir


def run_check(out_dir: Path, spec: dict, tmp_path: Path, *, tag: str = "check") -> tuple[int, dict, dict]:
    request = write_request(tmp_path / f"{tag}.json", spec)
    proc = run_adapter(CHECK, request, out_dir)
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    qa = json.loads((out_dir / "assembly-qa.json").read_text(encoding="utf-8"))
    return proc.returncode, result, qa


def test_build_then_independent_check_passes_without_build_metadata(tmp_path: Path, built_job: Path) -> None:
    out_dir = fresh_job(built_job, tmp_path)
    # The checker must work from assembly.step and the spec alone.
    (out_dir / "assembly-meta.json").unlink()
    (out_dir / "bill-of-materials.json").unlink()
    code, result, qa = run_check(out_dir, fixture_spec(), tmp_path)
    assert code == 0, result
    assert result["schema"] == "loop.adapter-result.v1"
    assert result["adapter"] == "assembly_check"
    assert result["request_id"] == "check-test"
    assert result["status"] == "passed", result
    assert result["error"] is None
    assert result["engine"]["name"] == "cadquery"
    listed = result["artifacts"]
    assert [entry["path"] for entry in listed] == ["assembly-qa.json"]
    verify_artifact(out_dir, listed[0])

    assert qa["schema"] == "loop.assembly-qa.v1"
    assert qa["passed"] is True, qa
    assert set(qa["checks"]) == CHECK_NAMES
    assert all(value is True for value in qa["checks"].values())
    assert qa["errors"] == []
    expected, measured = qa["expected"], qa["measured"]
    assert expected["instance_count"] == 30
    assert expected["component_types"] == 9
    assert expected["mass_budget_kg"] == 300.0
    assert expected["subsystems"] == ["brakes", "cockpit", "drivetrain", "frame", "wheels"]
    assert expected["envelope_m"] == {"length": 1.8, "width": 0.65, "height": 1.1}
    assert measured["solid_count"] == 30
    assert measured["valid_solids"] == 30
    assert measured["bounds_m"]["x"] == pytest.approx([0.0, 1.8], abs=1e-6)
    assert measured["bounds_m"]["y"] == pytest.approx([-0.325, 0.325], abs=1e-6)
    assert measured["bounds_m"]["z"] == pytest.approx([0.0, 1.1], abs=1e-6)
    assert measured["extents_m"] == pytest.approx({"length": 1.8, "width": 0.65, "height": 1.1}, abs=1e-6)
    assert measured["scale_ratio"] == pytest.approx({"length": 1.0, "width": 1.0, "height": 1.0}, abs=1e-5)
    assert measured["volume_m3"] == pytest.approx(expected["volume_m3"], rel=0.005)
    assert measured["surface_area_m2"] > 0.0
    assert result["summary"]["qa_passed"] is True
    assert result["summary"]["failed_checks"] == []
    assert result["summary"]["solid_count"] == 30
    assert result["summary"]["mass_kg"] == pytest.approx(expected["mass_kg"], rel=1e-12)


def test_missing_step_fails_closed_but_still_writes_hashed_qa(tmp_path: Path) -> None:
    out_dir = tmp_path / "empty"
    out_dir.mkdir()
    code, result, qa = run_check(out_dir, fixture_spec(), tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_qa_failed", result
    assert qa["schema"] == "loop.assembly-qa.v1"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solids"] is False
    assert qa["checks"]["solid_count_match"] is False
    assert any("assembly.step is missing" in error for error in qa["errors"])
    assert [entry["path"] for entry in result["artifacts"]] == ["assembly-qa.json"]
    verify_artifact(out_dir, result["artifacts"][0])
    assert qa["measured"]["solid_count"] == 0
    assert qa["expected"]["instance_count"] == 30


def test_parented_spec_builds_and_passes_independent_check(tmp_path: Path, built_job: Path) -> None:
    spec = fixture_spec()
    spec["components"][2]["parent"] = "frame.shell"
    spec["components"][3]["parent"] = "frame.tube"
    out_dir = tmp_path / "parented"
    request = write_request(tmp_path / "parented_build.json", spec, adapter="assembly_build", request_id="parented")
    build_proc = run_adapter(BUILD, request, out_dir)
    assert build_proc.returncode == 0, build_proc.stderr
    build_result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert build_result["status"] == "passed", build_result
    # The independent checker validates the same parent forest from the spec.
    (out_dir / "bill-of-materials.json").unlink()
    (out_dir / "assembly-meta.json").unlink()
    code, result, qa = run_check(out_dir, spec, tmp_path, tag="parented_check")
    assert code == 0, result
    assert result["status"] == "passed", result
    assert qa["passed"] is True, qa
    assert qa["measured"]["solid_count"] == 30


def test_corrupt_step_fails_without_crashing(tmp_path: Path, built_job: Path) -> None:
    out_dir = fresh_job(built_job, tmp_path)
    (out_dir / "assembly.step").write_text("this is not a STEP file\n", encoding="utf-8")
    code, result, qa = run_check(out_dir, fixture_spec(), tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_qa_failed"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solids"] is False
    assert any("STEP import failed" in error for error in qa["errors"])
    verify_artifact(out_dir, result["artifacts"][0])


def test_wrong_solid_count_fails_even_with_valid_solids(tmp_path: Path, built_job: Path) -> None:
    import cadquery as cq

    out_dir = fresh_job(built_job, tmp_path)
    solids = [cq.Solid.makeBox(10, 10, 10, cq.Vector(0, 0, 0)) for _ in range(4)]
    cq.exporters.export(cq.Compound.makeCompound(solids), str(out_dir / "assembly.step"), exportType="STEP")
    code, result, qa = run_check(out_dir, fixture_spec(), tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solids"] is True
    assert qa["checks"]["solid_count_match"] is False
    assert qa["checks"]["scale_match"] is False
    assert qa["checks"]["volume_match"] is False
    assert qa["measured"]["solid_count"] == 4
    assert qa["measured"]["valid_solids"] == 4
    verify_artifact(out_dir, result["artifacts"][0])


def test_half_scale_step_fails_scale_and_volume(tmp_path: Path, built_job: Path) -> None:
    import cadquery as cq

    out_dir = fresh_job(built_job, tmp_path)
    shape = cq.importers.importStep(str(out_dir / "assembly.step")).val()
    scaled = cq.Compound.makeCompound([solid.scale(0.5) for solid in shape.Solids()])
    cq.exporters.export(scaled, str(out_dir / "assembly.step"), exportType="STEP")
    code, result, qa = run_check(out_dir, fixture_spec(), tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["valid_solids"] is True
    assert qa["checks"]["solid_count_match"] is True
    assert qa["checks"]["scale_match"] is False
    assert qa["checks"]["volume_match"] is False
    assert qa["checks"]["bounds_within_envelope"] is True  # half size still fits
    assert qa["measured"]["scale_ratio"] == pytest.approx({"length": 0.5, "width": 0.5, "height": 0.5}, abs=1e-5)
    assert any("scale mismatch" in error for error in qa["errors"])
    verify_artifact(out_dir, result["artifacts"][0])


def test_wrong_envelope_spec_fails_bounds_and_scale_but_not_count_or_volume(tmp_path: Path, built_job: Path) -> None:
    out_dir = fresh_job(built_job, tmp_path)
    spec = copy.deepcopy(fixture_spec())
    spec["envelope_m"] = {"length": 1.5, "width": 0.5, "height": 0.9}
    code, result, qa = run_check(out_dir, spec, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["solid_count_match"] is True
    assert qa["checks"]["volume_match"] is True
    assert qa["checks"]["bounds_within_envelope"] is False
    assert qa["checks"]["scale_match"] is False
    assert qa["measured"]["scale_ratio"]["length"] == pytest.approx(1.2, abs=1e-5)
    assert qa["measured"]["scale_ratio"]["width"] == pytest.approx(1.3, abs=1e-5)
    assert qa["measured"]["scale_ratio"]["height"] == pytest.approx(1.1 / 0.9, abs=1e-5)


def test_mass_budget_failure_is_reported_separately(tmp_path: Path, built_job: Path) -> None:
    out_dir = fresh_job(built_job, tmp_path)
    spec = copy.deepcopy(fixture_spec())
    spec["mass_budget_kg"] = 10.0
    code, result, qa = run_check(out_dir, spec, tmp_path)
    assert code == 0
    assert result["status"] == "failed"
    assert qa["passed"] is False
    assert qa["checks"]["mass_budget"] is False
    assert qa["checks"]["scale_match"] is True
    assert qa["checks"]["volume_match"] is True
    assert qa["checks"]["solid_count_match"] is True
    assert any("exceeds mass budget" in error for error in qa["errors"])


def test_parent_hierarchy_shared_spec_contract() -> None:
    sys.path.insert(0, str(HERE))
    import spec_contract  # noqa: PLC0415

    spec = fixture_spec()
    spec["components"][2]["parent"] = "frame.shell"
    spec["components"][3]["parent"] = "frame.tube"
    normalized = spec_contract.validate_spec(spec)
    assert normalized["components"][2]["parent"] == "frame.shell"
    assert normalized["components"][3]["parent"] == "frame.tube"
    totals = spec_contract.expected_totals(normalized)
    assert totals["roots"] == 7
    assert totals["parent_links"] == 2
    assert totals["max_depth"] == 2
    assert {item["id"]: item["parent"] for item in totals["line_items"]}["frame.tube"] == "frame.shell"

    for bad_parent in ("frame.missing", "frame.tube", "brakes.mount"):
        bad = copy.deepcopy(spec)
        bad["components"][2]["parent"] = bad_parent
        with pytest.raises(spec_contract.SpecError):
            spec_contract.validate_spec(bad)
    cycle = copy.deepcopy(spec)
    cycle["components"][2]["parent"] = "frame.rod"
    cycle["components"][3]["parent"] = "frame.tube"
    with pytest.raises(spec_contract.SpecError):
        spec_contract.validate_spec(cycle)


def test_stale_qa_is_removed_and_invalid_spec_is_rejected_before_step(tmp_path: Path) -> None:
    out_dir = tmp_path / "bad-spec"
    out_dir.mkdir()
    (out_dir / "assembly-qa.json").write_text('{"stale": true}', encoding="utf-8")
    spec = fixture_spec()
    spec["components"][0]["material_id"] = "unobtainium"
    request = write_request(tmp_path / "bad.json", spec)
    proc = run_adapter(CHECK, request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec", result
    assert result["artifacts"] == []
    assert not (out_dir / "assembly-qa.json").exists()


@pytest.mark.parametrize(
    "request_kwargs",
    [
        pytest.param({"schema": "loop.unknown.v1"}, id="wrong-request-schema"),
        pytest.param({"adapter": "assembly_build"}, id="wrong-adapter"),
        pytest.param({"spec": None}, id="missing-assembly-spec"),
    ],
)
def test_malformed_envelope_is_nonzero_and_writes_failed_result(tmp_path: Path, request_kwargs) -> None:
    kwargs = dict(request_kwargs)
    spec = fixture_spec() if "spec" not in kwargs else kwargs.pop("spec")
    request = write_request(tmp_path / "bad-envelope.json", spec, **kwargs)
    out_dir = tmp_path / "out"
    proc = run_adapter(CHECK, request, out_dir)
    assert proc.returncode == 2, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request", result
    assert result["artifacts"] == []
    assert not (out_dir / "assembly-qa.json").exists()
