#!/usr/bin/env python3
"""Tests for the reduced-order whole-vehicle frame FEA adapter."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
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
                "parameters": {"start_m": [0.3, 0.0, 0.3], "end_m": [1.2, 0.0, 0.55],
                               "outer_diameter_m": 0.04, "wall_thickness_m": 0.003},
            },
            {
                "id": "frame.low_tube", "name": "Lower tube", "part_number": "FIX-FRM-002",
                "subsystem": "frame", "kind": "tube", "material_id": "aluminum_6061_t6",
                "parent": "frame.tube",
                "parameters": {"start_m": [0.3, 0.0, 0.3], "end_m": [1.1, 0.0, 0.32],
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


def write_request(path: Path, spec: object | None, *, adapter_name: str = "vehicle_fea", request_id: str = "req-1") -> None:
    payload = {"assembly_spec": spec}
    path.write_text(json.dumps({
        "schema": REQUEST_SCHEMA, "request_id": request_id, "adapter": adapter_name, "input": payload,
    }), encoding="utf-8")


def run_adapter(request_path: Path, out_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ADAPTER_SCRIPT), "--request", str(request_path), "--out", str(out_dir)],
        capture_output=True, text=True, timeout=120, check=False,
    )


def test_fixture_end_to_end_passes_and_is_deterministic(tmp_path: Path) -> None:
    spec = fixture_spec()
    request = tmp_path / "request.json"
    write_request(request, spec)
    out1 = tmp_path / "run1"
    proc = run_adapter(request, out1)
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
    assert set(artifact["checks"]) == {"model_valid", "solved_all_cases", "reaction_balance", "finite_results", "stress_screen"}
    assert artifact["errors"] == []
    assert artifact["summary"]["node_count"] > 0
    assert artifact["summary"]["beam_count"] > 0
    assert artifact["summary"]["support_node_count"] == 2
    assert artifact["summary"]["total_mass_kg"] == pytest.approx(artifact["summary"]["bom_mass_kg"], rel=1e-9)
    names = [c["name"] for c in artifact["load_cases"]]
    assert names == ["vertical_1g", "vertical_2g", "lateral_1g", "one_wheel_bump"]
    for case in artifact["load_cases"]:
        for key in ("name", "description", "max_displacement_m", "max_stress_pa", "max_stress_element",
                    "reaction_balance_error_pct", "solver"):
            assert key in case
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
    proc2 = run_adapter(request, out2)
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
    """Use the checked-in 757 pack when the repository is present."""
    adapter._engine()
    pack = HERE.parents[1] / "schemas" / "examples" / "assemblies" / "boeing_757_200.json"
    if not pack.is_file():
        pytest.skip("pack not present")
    spec = adapter.validate_spec(json.loads(pack.read_text()))
    record = adapter.evaluate_vehicle(spec)
    names = [c["name"] for c in record["load_cases"]]
    assert names == ["ground_1g", "ground_2g", "lateral_1g", "wing_lift_1g"]
    assert record["summary"]["node_count"] <= adapter.MAX_NODES
    assert record["summary"]["node_count"] < 200
    assert record["summary"]["mass_relative_error"] <= 1e-6
    lifting = next(c for c in record["load_cases"] if c["name"] == "wing_lift_1g")
    assert "chord" in lifting["description"] and "torsion" in lifting["description"]
    assert lifting["max_stress_pa"] > 0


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
