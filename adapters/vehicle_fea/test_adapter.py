#!/usr/bin/env python3
"""Tests for the reduced-order whole-vehicle frame FEA adapter."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import adapter  # noqa: E402

ADAPTER_SCRIPT = HERE / "adapter.py"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"

WHEEL_PARAMS = {
    "outer_diameter_m": 0.68,
    "width_m": 0.035,
    "rim_diameter_m": 0.6,
    "tire_thickness_m": 0.004,
    "rim_width_m": 0.012,
    "rim_inner_diameter_m": 0.585,
    "hub_diameter_m": 0.055,
    "hub_width_m": 0.01,
    "spoke_count": 8,
    "spoke_width_m": 0.003,
    "spoke_depth_m": 0.003,
}


def fixture_spec() -> dict:
    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "vehicle-fea-fixture-01",
        "vehicle_class": "bicycle",
        "designation": "Frame FEA fixture",
        "description": "Small valid bicycle fixture for reduced frame FEA tests.",
        "envelope_m": {"length": 1.8, "width": 0.62, "height": 1.1},
        "mass_budget_kg": 20.0,
        "components": [
            {
                "id": "frame.tube", "name": "Main tube", "part_number": "FIX-FRM-001",
                "subsystem": "frame", "kind": "tube", "material_id": "aluminum_6061_t6",
                "parameters": {"start_m": [0.7, 0.0, 0.3], "end_m": [1.2, 0.0, 0.55],
                               "outer_diameter_m": 0.04, "wall_thickness_m": 0.003},
            },
            {
                "id": "frame.low_tube", "name": "Lower tube", "part_number": "FIX-FRM-002",
                "subsystem": "frame", "kind": "tube", "material_id": "aluminum_6061_t6",
                "parent": "frame.tube",
                "parameters": {"start_m": [0.7, 0.0, 0.3], "end_m": [1.1, 0.0, 0.32],
                               "outer_diameter_m": 0.035, "wall_thickness_m": 0.003},
            },
            {
                "id": "wheels.rear", "name": "Rear wheel", "part_number": "FIX-WHL-001",
                "subsystem": "wheels", "kind": "wheel", "material_id": "rubber_tire",
                "position_m": [0.3, 0.0, 0.34], "parameters": dict(WHEEL_PARAMS),
            },
            {
                "id": "wheels.front", "name": "Front wheel", "part_number": "FIX-WHL-002",
                "subsystem": "wheels", "kind": "wheel", "material_id": "rubber_tire",
                "position_m": [1.46, 0.0, 0.34], "parent": "wheels.rear",
                "parameters": dict(WHEEL_PARAMS),
            },
            {
                "id": "drivetrain.mass", "name": "Drivetrain mass", "part_number": "FIX-DRV-001",
                "subsystem": "drivetrain", "kind": "box", "material_id": "steel_1018_nominal",
                "position_m": [0.8, 0.0, 0.3], "parameters": {"size_m": [0.1, 0.08, 0.04]},
                "pattern": {"count": 10, "offset_m": [0.004, 0.0, 0.0]},
            },
            {
                "id": "cockpit.mass", "name": "Cockpit mass", "part_number": "FIX-CKP-001",
                "subsystem": "cockpit", "kind": "box", "material_id": "seat_foam",
                "position_m": [0.7, 0.0, 0.95], "parameters": {"size_m": [0.25, 0.14, 0.05]},
                "pattern": {"count": 10, "offset_m": [0.004, 0.0, 0.0]},
            },
            {
                "id": "brakes.mass", "name": "Brake mass", "part_number": "FIX-BRK-001",
                "subsystem": "brakes", "kind": "box", "material_id": "steel_1018_nominal",
                "position_m": [1.4, 0.0, 0.4], "parameters": {"size_m": [0.05, 0.03, 0.1]},
                "pattern": {"count": 10, "offset_m": [0.0, 0.01, 0.0]},
            },
        ],
    }


def wheel_section(E: float = 210.0e9, G: float = 80.0e9, radius: float = 0.05, yield_pa: float = 250.0e6) -> adapter.BeamSection:
    A = math.pi * radius * radius
    I = math.pi * radius ** 4 / 4.0
    J = 2.0 * I
    return adapter.BeamSection(A, I, I, J, radius, radius, radius, E, G, yield_pa, "test", 2 * radius, 2 * radius, "test")


def beam(n1: int, n2: int, sec: adapter.BeamSection, label: str = "beam") -> dict:
    return {"n1": n1, "n2": n2, "section": sec, "label": label, "ckey": None,
            "kind": "rod", "subsystem": "test", "is_connector": False, "length_m": 1.0}


def test_cantilever_beam_matches_analytic_deflection_and_stress() -> None:
    adapter._engine()
    E, r, L = 210.0e9, 0.05, 2.0
    sec = wheel_section(E=E, radius=r)
    coords = np.array([[0.0, 0.0, 0.0], [L, 0.0, 0.0]])
    beams = [beam(0, 1, sec)]
    K, cache = adapter.assemble_stiffness(coords, beams)
    P = -1500.0
    F = np.zeros(12)
    F[6 + 2] = P  # tip force in global -Z
    fixed = {i: 0.0 for i in range(6)}
    result = adapter.solve_static_case(K, cache, 12, fixed, F)
    I = math.pi * r ** 4 / 4.0
    analytic_w = P * L ** 3 / (3.0 * E * I)
    analytic_sigma = abs(P * L) * r / I
    assert result["displacements_m"][1, 2] == pytest.approx(analytic_w, rel=1e-9)
    assert result["max_stress_pa"] == pytest.approx(analytic_sigma, rel=1e-9)
    assert result["reaction_force_sum_n"] == pytest.approx([0.0, 0.0, -P], abs=1e-6)
    assert result["reaction_balance_error_pct"] <= 1e-6
    assert result["residual_relative"] <= 1e-12


def test_two_element_cantilever_and_vertical_beam_match_analytic() -> None:
    adapter._engine()
    E, r, L = 200.0e9, 0.04, 2.0
    sec = wheel_section(E=E, radius=r)
    I = math.pi * r ** 4 / 4.0
    # Two-element horizontal cantilever.
    coords = np.array([[0.0, 0.0, 0.0], [L / 2.0, 0.0, 0.0], [L, 0.0, 0.0]])
    beams = [beam(0, 1, sec, "e0"), beam(1, 2, sec, "e1")]
    K, cache = adapter.assemble_stiffness(coords, beams)
    P = -1000.0
    F = np.zeros(18)
    F[12 + 2] = P
    fixed = {i: 0.0 for i in range(6)}
    result = adapter.solve_static_case(K, cache, 18, fixed, F)
    analytic = P * L ** 3 / (3.0 * E * I)
    assert result["displacements_m"][2, 2] == pytest.approx(analytic, rel=1e-9)
    # Beam along global Z with tip load in global X: same bending magnitude.
    coords_z = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, L]])
    Kz, cache_z = adapter.assemble_stiffness(coords_z, [beam(0, 1, sec, "z")])
    Fz = np.zeros(12)
    Fz[6 + 0] = P
    rz = adapter.solve_static_case(Kz, cache_z, 12, fixed, Fz)
    assert rz["displacements_m"][1, 0] == pytest.approx(analytic, rel=1e-9)


def test_rigid_body_mode_or_unsupported_frame_is_rejected() -> None:
    adapter._engine()
    sec = wheel_section()
    coords = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    K, cache = adapter.assemble_stiffness(coords, [beam(0, 1, sec)])
    F = np.zeros(12)
    F[6 + 2] = -10.0
    with pytest.raises(adapter.ModelError, match="singular stiffness matrix"):
        adapter.solve_static_case(K, cache, 12, {}, F)


def write_request(path: Path, spec: object | None, *, adapter_name: str = "vehicle_fea", request_id: str = "req-1", source_step: str | None = None) -> None:
    payload: dict[str, object] = {"assembly_spec": spec}
    if source_step is not None:
        payload["source_step"] = source_step
    path.write_text(json.dumps({
        "schema": REQUEST_SCHEMA, "request_id": request_id, "adapter": adapter_name, "input": payload,
    }), encoding="utf-8")


def run_adapter(request_path: Path, out_dir: Path, cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ADAPTER_SCRIPT), "--request", str(request_path), "--out", str(out_dir)],
        capture_output=True, text=True, timeout=120, check=False, cwd=str(cwd) if cwd else None,
    )


def build_fixture_step(spec: dict, directory: Path) -> Path:
    """Build fixture STEP through the real assembly_build adapter (test fixture)."""
    builder = HERE.parent / "assembly_build" / "adapter.py"
    request = directory / "build-request.json"
    out = directory / "build-out"
    request.write_text(json.dumps({
        "schema": REQUEST_SCHEMA, "request_id": "build-1", "adapter": "assembly_build",
        "input": {"assembly_spec": spec},
    }), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(builder), "--request", str(request), "--out", str(out)],
        capture_output=True, text=True, timeout=120, check=False,
    )
    assert proc.returncode == 0, proc.stderr
    source = out / "assembly.step"
    assert source.is_file()
    target = directory / "assembly.step"
    shutil.copyfile(source, target)
    return target


def test_fixture_end_to_end_passes_and_is_deterministic(tmp_path: Path) -> None:
    spec = fixture_spec()
    build_fixture_step(spec, tmp_path)
    request = tmp_path / "request.json"
    write_request(request, spec, source_step="assembly.step")
    out1 = tmp_path / "run1"
    proc = run_adapter(request, out1, cwd=tmp_path)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out1 / "result.json").read_text())
    artifact = json.loads((out1 / "vehicle-fea.json").read_text())
    assert result["schema"] == RESULT_SCHEMA
    assert result["adapter"] == "vehicle_fea"
    assert result["status"] == "passed"
    assert result["error"] is None
    assert artifact["schema"] == "loop.vehicle-fea.v1"
    assert artifact["passed"] is True
    assert artifact["checks"] == {name: True for name in adapter.CHECK_NAMES}
    assert set(artifact["checks"]) == {
        "model_valid", "solved_all_cases", "reaction_balance", "finite_results",
        "stress_screen", "buckling_screen", "modal_results",
    }
    assert artifact["errors"] == []
    assert artifact["summary"]["geometry_source"] == "step"
    assert artifact["summary"]["selection"]["kept"] >= 1
    assert all(v > 0 for v in artifact["summary"]["support_springs_n_per_m"].values())
    assert artifact["summary"]["modal"]["mode_count"] >= 1
    assert all(math.isfinite(f) and f > 0 for f in artifact["summary"]["modal"]["frequencies_hz"])
    assert artifact["summary"]["node_count"] > 0
    assert artifact["summary"]["beam_count"] > 0
    assert artifact["summary"]["support_node_count"] == 2
    assert artifact["summary"]["total_mass_kg"] == pytest.approx(artifact["summary"]["bom_mass_kg"], rel=1e-9)
    names = [c["name"] for c in artifact["load_cases"]]
    assert names == ["vertical_1g", "vertical_2g", "lateral_1g", "cornering_1g", "braking_1g", "one_wheel_bump"]
    for case in artifact["load_cases"]:
        for key in ("name", "description", "max_displacement_m", "max_stress_pa", "max_stress_element",
                    "reaction_balance_error_pct", "min_buckling_safety_factor", "buckling_screen_ok",
                    "max_buckling_element", "solver"):
            assert key in case
        assert case["buckling_screen_ok"] is True
        assert case["min_buckling_safety_factor"] >= 1.0
        assert case["solver"]["support_springs"]
        assert math.isfinite(case["max_displacement_m"])
        assert math.isfinite(case["max_stress_pa"])
        assert case["max_stress_element"]
        assert case["reaction_balance_error_pct"] <= 2.0
        assert case["solver"]["residual_relative"] <= 1e-6
        assert case["min_yield_safety_factor"] >= 1.0
    assert len(result["artifacts"]) == 1
    entry = result["artifacts"][0]
    data = (out1 / entry["path"]).read_bytes()
    assert entry["path"] == "vehicle-fea.json"
    assert entry["bytes"] == len(data)
    assert entry["sha256"] == hashlib.sha256(data).hexdigest()
    # Deterministic rebuild.
    out2 = tmp_path / "run2"
    proc2 = run_adapter(request, out2, cwd=tmp_path)
    assert proc2.returncode == 0
    assert (out1 / "vehicle-fea.json").read_bytes() == (out2 / "vehicle-fea.json").read_bytes()


def test_malformed_request_exits_2(tmp_path: Path) -> None:
    out = tmp_path / "out"
    request = tmp_path / "request.json"
    write_request(request, fixture_spec(), adapter_name="wrong_adapter")
    proc = run_adapter(request, out)
    assert proc.returncode == 2
    result = json.loads((out / "result.json").read_text())
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request"
    assert not (out / "vehicle-fea.json").exists()


def test_invalid_spec_exits_0_failed_without_artifact(tmp_path: Path) -> None:
    spec = fixture_spec()
    spec["components"] = [c for c in spec["components"] if c["subsystem"] != "brakes"]
    out = tmp_path / "out"
    request = tmp_path / "request.json"
    write_request(request, spec)
    proc = run_adapter(request, out)
    assert proc.returncode == 0
    result = json.loads((out / "result.json").read_text())
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec"
    assert result["artifacts"] == []
    assert not (out / "vehicle-fea.json").exists()


def test_model_without_component_beams_fails_closed(tmp_path: Path) -> None:
    spec = fixture_spec()
    # Replace the two frame tubes with boxes. The frame/subsystem rules stay
    # valid, but no structural component beams remain (boxes are excluded for
    # the bicycle class), so the model must fail closed with an artifact.
    tubes = [c for c in spec["components"] if c["subsystem"] == "frame"]
    for comp in tubes:
        comp["kind"] = "box"
        comp["material_id"] = "aluminum_6061_t6"
        comp["parent"] = None
        comp["parameters"] = {"size_m": [0.1, 0.05, 0.05]}
        comp["position_m"] = [0.7, 0.0, 0.4]
        comp["pattern"] = {"count": 15, "offset_m": [0.005, 0.0, 0.0]}
    out = tmp_path / "out"
    request = tmp_path / "request.json"
    write_request(request, spec)
    proc = run_adapter(request, out)
    assert proc.returncode == 0
    result = json.loads((out / "result.json").read_text())
    artifact = json.loads((out / "vehicle-fea.json").read_text())
    assert result["status"] == "failed"
    assert result["error"]["code"] == "vehicle_fea_failed"
    assert artifact["passed"] is False
    assert artifact["checks"]["model_valid"] is False
    assert artifact["load_cases"] == []
    assert artifact["errors"]
    assert len(result["artifacts"]) == 1


def test_airliner_wing_lift_case_exists_for_757_pack() -> None:
    """Use the checked-in 757 spec's primitive model for load-case construction."""
    adapter._engine()
    pack = HERE.parents[1] / "schemas" / "examples" / "assemblies" / "boeing_757_200.json"
    if not pack.is_file():
        pytest.skip("pack not present")
    spec = adapter.validate_spec(json.loads(pack.read_text()))
    model = adapter._build_model(spec)
    cases = adapter.build_load_cases(spec, model)
    names = [c["name"] for c in cases]
    assert names == [
        "ground_1g", "ground_2g", "landing_hard_2p5g", "lateral_1g",
        "ground_handling_1g", "braking_0p6g", "wing_lift_1g", "gust_wing_lift_1p5g",
    ]
    assert model["node_coords"].shape[0] <= adapter.MAX_NODES
    lifting = next(c for c in cases if c["name"] == "wing_lift_1g")
    assert "chord" in lifting["description"] and "torsion" in lifting["description"]
    station = next(s for s in model["wing_stations"] if s["t"] > 0.0)
    assert abs(math.sqrt(sum(v * v for v in station["axis"])) - 1.0) < 1e-9


def test_wing_sweep_positive_moves_tip_aft_in_frame_model() -> None:
    comp = {
        "id": "wing.r", "kind": "wing", "subsystem": "wing",
        "position_m": [2.0, 1.0, 0.5],
        "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
        "parameters": {
            "root_chord_m": 2.0, "tip_chord_m": 0.6, "semi_span_m": 4.0,
            "thickness_ratio": 0.12, "sweep_deg": 25.0, "dihedral_deg": 5.0,
            "side": 1, "skin_thickness_m": 0.012,
        },
    }
    root, tip = adapter._wing_endpoints(comp, 0)
    assert tip[0] > root[0]
    assert tip[0] - root[0] == pytest.approx(math.tan(math.radians(25.0)) * 4.0)
    comp["parameters"]["sweep_deg"] = -25.0
    root, tip = adapter._wing_endpoints(comp, 0)
    assert tip[0] < root[0]


def test_primary_beams_exclude_propulsion_spinner_and_accessories() -> None:
    spec = fixture_spec()
    for comp in spec["components"]:
        if comp["id"] == "wheels.wheel":
            comp["parent"] = None
    # Add a propulsion spinner (fuselage kind) beside the fixture nacelle.
    spec["components"].append({
        "id": "cockpit.spinner", "name": "Test spinner", "part_number": "FIX-CKP-002",
        "subsystem": "cockpit", "kind": "fuselage", "material_id": "carbon_fiber_epoxy",
        "parameters": {"length_m": 0.05, "start_width_m": 0.08, "start_height_m": 0.08,
                       "end_width_m": 0.04, "end_height_m": 0.04, "wall_thickness_m": 0.002},
        "position_m": [0.58, 0.05, 0.7],
    })
    for comp in spec["components"]:
        comp.setdefault("pattern", {"count": 1, "offset_m": [0.0, 0.0, 0.0]})
    model = adapter._build_model(spec)
    labels = {b.get("label") for b in model["beams"]}
    assert "cockpit.spinner" not in labels
    assert "frame.tube" in labels


def test_member_selection_does_not_depend_on_ids_or_subsystem_names() -> None:
    baseline = adapter.validate_spec(copy.deepcopy(fixture_spec()))
    model_a = adapter._build_model(baseline)
    sections_a = sorted(
        (round(b["section"].A, 12), round(b["section"].Iy, 12), round(b["section"].Iz, 12))
        for b in model_a["beams"] if b["label"] in ("frame.tube", "frame.low_tube")
    )
    assert len(sections_a) == 2
    renamed = copy.deepcopy(baseline)
    id_map = {"frame.tube": "alpha", "frame.low_tube": "beta"}
    for comp in renamed["components"]:
        comp["id"] = id_map.get(comp["id"], comp["id"])
        if comp.get("parent") in id_map:
            comp["parent"] = id_map[comp["parent"]]
    # Move the second structural tube into another subsystem; geometry alone
    # must still select it. The frame subsystem stays present via alpha.
    for comp in renamed["components"]:
        if comp["id"] == "beta":
            comp["subsystem"] = "cockpit"
            comp["parent"] = None
    renamed = adapter.validate_spec(renamed)
    model_b = adapter._build_model(renamed)
    sections_b = sorted(
        (round(b["section"].A, 12), round(b["section"].Iy, 12), round(b["section"].Iz, 12))
        for b in model_b["beams"] if b["label"] in ("alpha", "beta")
    )
    assert sections_b == sections_a


def test_absent_source_step_cannot_pass() -> None:
    adapter._engine()
    spec = adapter.validate_spec(fixture_spec())
    record = adapter.evaluate_vehicle(spec, None)
    assert record["passed"] is False
    assert record["checks"]["model_valid"] is False
    assert any("source_step is required" in error for error in record["errors"])


def test_missing_source_step_fails_closed_with_artifact(tmp_path: Path) -> None:
    request = tmp_path / "request.json"
    spec = fixture_spec()
    payload = {"assembly_spec": spec, "source_step": "missing.step"}
    request.write_text(json.dumps({
        "schema": REQUEST_SCHEMA, "request_id": "req-step", "adapter": "vehicle_fea", "input": payload,
    }), encoding="utf-8")
    out = tmp_path / "out"
    proc = run_adapter(request, out)
    assert proc.returncode == 0
    result = json.loads((out / "result.json").read_text())
    artifact = json.loads((out / "vehicle-fea.json").read_text())
    assert result["status"] == "failed"
    assert result["error"]["code"] == "vehicle_fea_failed"
    assert artifact["passed"] is False
    assert artifact["checks"]["model_valid"] is False
    assert any("missing.step" in str(err) for err in artifact["errors"])


def test_source_step_path_traversal_is_rejected(tmp_path: Path) -> None:
    request = tmp_path / "request.json"
    payload = {"assembly_spec": fixture_spec(), "source_step": "../assembly.step"}
    request.write_text(json.dumps({
        "schema": REQUEST_SCHEMA, "request_id": "req-bad-step", "adapter": "vehicle_fea", "input": payload,
    }), encoding="utf-8")
    out = tmp_path / "out"
    proc = run_adapter(request, out)
    assert proc.returncode == 2
    result = json.loads((out / "result.json").read_text())
    assert result["error"]["code"] == "malformed_request"


def test_axial_compression_buckling_utilization_and_failure() -> None:
    adapter._engine()
    E, r, L = 210.0e9, 0.05, 2.0
    sec = wheel_section(E=E, radius=r)
    coords = np.array([[0.0, 0.0, 0.0], [L, 0.0, 0.0]])
    K, cache = adapter.assemble_stiffness(coords, [beam(0, 1, sec)])
    compression = 10.0e6
    F = np.zeros(12)
    F[6 + 0] = -compression
    fixed = {i: 0.0 for i in range(6)}
    result = adapter.solve_static_case(K, cache, 12, fixed, F)
    pcr = math.pi ** 2 * E * (math.pi * r ** 4 / 4.0) / L ** 2
    assert result["buckling_no_compression"] is False
    assert result["max_buckling_utilization"] == pytest.approx(compression / pcr, rel=1e-9)
    assert result["min_buckling_safety_factor"] == pytest.approx(pcr / compression, rel=1e-9)
    assert result["min_buckling_safety_factor"] < 1.0
    assert result["min_buckling_safety_factor"] >= 0.0


def test_no_compression_buckling_passes_with_note() -> None:
    adapter._engine()
    E, r, L = 210.0e9, 0.05, 2.0
    sec = wheel_section(E=E, radius=r)
    coords = np.array([[0.0, 0.0, 0.0], [L, 0.0, 0.0]])
    K, cache = adapter.assemble_stiffness(coords, [beam(0, 1, sec)])
    F = np.zeros(12)
    F[6 + 2] = -1500.0  # transverse load only -> zero axial compression
    fixed = {i: 0.0 for i in range(6)}
    result = adapter.solve_static_case(K, cache, 12, fixed, F)
    assert result["buckling_no_compression"] is True
    assert result["max_buckling_utilization"] == 0.0
    assert result["min_buckling_safety_factor"] == adapter.NO_COMPRESSION_BUCKLING_SF
    assert result["min_buckling_safety_factor"] >= adapter.BUCKLING_SF_LIMIT


def test_single_mass_spring_modal_frequency_matches_analytic() -> None:
    adapter._engine()
    k, m = 45_000.0, 12.5
    freqs = adapter.eigen_frequencies_hz(np.array([[k]]), np.array([[m]]), 1)
    assert freqs == [pytest.approx(math.sqrt(k / m) / (2.0 * math.pi), rel=1e-12)]
    # Two uncoupled oscillators are returned lowest first.
    K = np.diag([4.0 * k, k])
    M = np.diag([m, m])
    two = adapter.eigen_frequencies_hz(K, M, 2)
    assert two[0] == pytest.approx(math.sqrt(k / m) / (2.0 * math.pi), rel=1e-12)
    assert two[1] == pytest.approx(2.0 * math.sqrt(k / m) / (2.0 * math.pi), rel=1e-12)


def test_wing_torsion_follows_measured_span_axis() -> None:
    adapter._engine()
    n = 2
    model = {
        "node_coords": np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]]),
        "node_mass": np.array([1.0, 1.0]),
        "support_nodes": [0, 1],
        "lumped_mass_kg": 2.0,
        "wing_stations": [
            {"node": 0, "t": 0.0, "chord_m": 1.0, "axis": [1.0, 0.0, 0.0]},
            {"node": 1, "t": 1.0, "chord_m": 1.0, "axis": [math.cos(0.5), math.sin(0.5), 0.0]},
        ],
    }
    F = adapter._add_wing_lift(model, np.zeros(12), 1.0, True).reshape((n, 6))
    lift = 2.0 * adapter.G0
    eccentricity = 0.25 * 1.0
    assert F[1, 2] == pytest.approx(lift, rel=1e-12)
    # Explicit r x F reference: r = (-e, 0, 0) (25%-chord point is forward of
    # the mid-chord beam axis), F = (0, 0, lift), so r x F = (0, e*lift, 0).
    r = np.array([-eccentricity, 0.0, 0.0])
    force_vec = np.array([0.0, 0.0, lift])
    torque_vec = np.cross(r, force_vec)
    axis = np.array([math.cos(0.5), math.sin(0.5), 0.0])
    expected_torque = float(np.dot(torque_vec, axis)) * axis
    assert expected_torque[1] > 0.0
    for local in range(3):
        assert F[1, 3 + local] == pytest.approx(expected_torque[local], rel=1e-12)
    # Moment is parallel to the local span axis, so it has no component normal to it.
    normal = np.array([-axis[1], axis[0], 0.0])
    assert float(np.dot(F[1, 3:6], normal)) == pytest.approx(0.0, abs=1e-12)
    # The r x F torque vector is the same for both wings; resolving it on the
    # opposite (left-wing) span axis flips the scalar axis torque, so the
    # spatial torque vector is unchanged and the scalar sign is opposite.
    model["wing_stations"][1]["axis"] = [-axis[0], -axis[1], 0.0]
    F_left = adapter._add_wing_lift(model, np.zeros(12), 1.0, True).reshape((n, 6))
    for local in range(3):
        assert F_left[1, 3 + local] == pytest.approx(expected_torque[local], rel=1e-12)
    scalar_right = float(np.dot(F[1, 3:6], axis))
    scalar_left = float(np.dot(F_left[1, 3:6], -axis))
    assert scalar_left == pytest.approx(-scalar_right, rel=1e-12)


def test_pack_member_selection_excludes_nonstructural_examples() -> None:
    """Regression on checked-in packs at spec-primitive geometry (no STEP needed)."""
    adapter._engine()
    expected = {
        "car": ({"body.front_bumper", "body.grille", "cabin.dashboard", "fuel.tank",
                 "powertrain.crankshaft", "powertrain.camshaft", "powertrain.driveshaft"},
                {"body.a_pillar_left", "body.roof_rail_left", "suspension.front_subframe_rail_left"}),
        "truck": ({"cab.front_bumper", "cabin.dashboard", "fuel.air_tank_0", "exhaust.stack",
                   "powertrain.crankshaft", "powertrain.camshaft"},
                  {"chassis.rail_left", "chassis.crossmember", "cab.roof_header"}),
        "boeing_757_200": ({"fuselage.belly_fairing", "fuselage.dorsal_fairing"},
                           {"wing.l", "wing.r", "fuselage.cabin", "empennage.hstab.l"}),
    }
    for pack, (excluded, included) in expected.items():
        path = HERE.parents[1] / "schemas" / "examples" / "assemblies" / f"{pack}.json"
        spec = adapter.validate_spec(json.loads(path.read_text()))
        model = adapter._build_model(spec)
        labels = {b["label"].split(":")[0].split("#")[0] for b in model["beams"] if not b["is_connector"]}
        assert excluded.isdisjoint(labels), f"{pack}: unexpected nonstructural beams {excluded & labels}"
        assert included <= labels, f"{pack}: missing structural beams {included - labels}"


def test_towing_is_hitch_point_load_and_transfer_is_axle_level() -> None:
    adapter._engine()
    pack = HERE.parents[1] / "schemas" / "examples" / "assemblies" / "car.json"
    if not pack.is_file():
        pytest.skip("car pack not present")
    car_spec = adapter.validate_spec(json.loads(pack.read_text()))
    car_model = adapter._build_model(car_spec)
    car_cases = {c["name"]: c for c in adapter.build_load_cases(car_spec, car_model)}
    car_gravity = adapter._gravity_force(car_model, 1.0).reshape((-1, 6))
    tow_f = car_cases["towing_0p3g"]["F"].reshape((-1, 6))
    diff = tow_f - car_gravity
    lateral_diff = [i for i in range(len(diff)) if abs(diff[i, 0]) > 1e-9]
    assert len(lateral_diff) == 1
    assert diff[lateral_diff[0], 0] == pytest.approx(-0.3 * car_model["lumped_mass_kg"] * adapter.G0, rel=1e-12)
    assert np.allclose(diff[:, 1:], 0.0)
    # Braking adds a vertical pitch couple (front up, rear down) with zero net
    # vertical force and the expected magnitude F_long * h / wheelbase split
    # between the front and rear axle groups.
    braking = car_cases["braking_1g"]["F"].reshape((-1, 6))
    pure = adapter._add_longitudinal(car_model, adapter._gravity_force(car_model, 1.0), 0.8).reshape((-1, 6))
    transfer = braking[:, 2] - pure[:, 2]
    coords = car_model["node_coords"]
    supports = car_model["support_nodes"]
    ground_z = min(float(coords[s][2]) for s in supports)
    cg_z = adapter._mass_cg_z(car_model)
    mass = float(np.sum(car_model["node_mass"]))
    wheelbase = adapter._wheelbase_m(car_model)
    expected_pitch = mass * adapter.G0 * 0.8 * max(cg_z - ground_z, 0.0) / wheelbase
    front, rear, pos_y, neg_y = adapter._support_axes(car_model)
    assert front and rear and pos_y and neg_y
    assert not (set(front) & set(rear)) and not (set(pos_y) & set(neg_y))
    assert abs(float(np.sum(transfer))) < 1e-6
    front_sum = sum(float(transfer[n]) for n in front)
    rear_sum = sum(float(transfer[n]) for n in rear)
    assert front_sum == pytest.approx(expected_pitch, rel=1e-9)
    assert rear_sum == pytest.approx(-expected_pitch, rel=1e-9)
    for n in supports:
        assert transfer[n] == pytest.approx(0.0, abs=1e-9) or n in front or n in rear
    # Cornering roll transfer has expected magnitude F_lat * h / track and puts
    # opposite signs on the left/right support groups.
    corner = car_cases["cornering_1g"]["F"].reshape((-1, 6))
    lateral_g = adapter.CORNERING_G["car"]
    pure_lat = adapter._add_lateral(car_model, adapter._gravity_force(car_model, 1.0), lateral_g).reshape((-1, 6))
    roll = corner[:, 2] - pure_lat[:, 2]
    track = adapter._track_m(car_model)
    expected_roll = mass * adapter.G0 * abs(lateral_g) * max(cg_z - ground_z, 0.0) / track
    assert abs(float(np.sum(roll))) < 1e-6
    pos_sum = sum(float(roll[n]) for n in pos_y)
    neg_sum = sum(float(roll[n]) for n in neg_y)
    assert pos_sum == pytest.approx(expected_roll, rel=1e-9)
    assert neg_sum == pytest.approx(-expected_roll, rel=1e-9)


def test_support_springs_are_per_node_from_tire_geometry() -> None:
    adapter._engine()
    spec = adapter.validate_spec(copy.deepcopy(fixture_spec()))
    front = next(c for c in spec["components"] if c["id"] == "wheels.front")
    rear = next(c for c in spec["components"] if c["id"] == "wheels.rear")
    front["parameters"] = dict(front["parameters"], tire_thickness_m=0.010)
    rear["parameters"] = dict(rear["parameters"], tire_thickness_m=0.004)
    model = adapter._build_model(spec)
    springs = model["support_springs"]
    assert len(springs) == 2
    assert len(set(round(v, 6) for v in springs.values())) == 2
    assert all(v > 0 for v in springs.values())


def test_small_frame_matches_full_solid_calculix_solve() -> None:
    import crosscheck_solid
    try:
        report = crosscheck_solid.run_check()
    except RuntimeError as exc:
        pytest.skip(str(exc))
    comparison = report["comparison"]
    assert comparison["passed"] is True
    assert comparison["relative_error_pct"] <= 5.0
    assert comparison["stress_relative_error_pct"] <= 20.0
    assert comparison["reaction_relative_error_pct"] <= 2.0
    assert comparison["spring_support_check_passed"] is True
    assert report["solid_fea"]["element_type"] == "C3D8I"
    assert report["reduced_frame"]["beam_count"] == 2
