#!/usr/bin/env python3
"""Tests for the assembly_kinematics adapter."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

ADAPTER = Path(__file__).resolve().parent / "adapter.py"
SUBSYSTEMS = ("frame", "wheels", "drivetrain", "cockpit", "brakes")


def box(component_id: str, subsystem: str, parent: str | None, *, count: int = 1,
        position: list[float] | None = None, offset: list[float] | None = None,
        size: float = 0.01) -> dict:
    item = {
        "id": component_id,
        "name": f"Test {component_id}",
        "part_number": component_id.upper().replace(".", "-"),
        "subsystem": subsystem,
        "kind": "box",
        "material_id": "aluminum_6061_t6",
        "parameters": {"size_m": [size, size, size]},
        "position_m": position or [0.0, 0.0, 0.0],
        "rotation_deg": [0.0, 0.0, 0.0],
        "pattern": {"count": count, "offset_m": offset or [0.0, 0.0, 0.0]},
    }
    if parent is not None:
        item["parent"] = parent
    return item


def make_spec(with_joints: bool = True) -> dict:
    components = [
        box(f"root-{sub}", sub, None, count=6, offset=[0.0, 0.0, 0.01])
        for sub in SUBSYSTEMS
    ]
    components += [
        box("wheel-hub", "wheels", "root-wheels", count=2,
            position=[0.5, 0.2, 0.3], offset=[0.0, 0.05, 0.0], size=0.02),
        box("wheel-lug", "wheels", "wheel-hub", count=2,
            position=[0.6, 0.2, 0.3], offset=[0.0, 0.05, 0.0]),
        box("steering-slider", "wheels", "root-wheels",
            position=[0.4, 0.1, 0.3], offset=[0.0, 0.0, 0.01]),
        box("frame-ball", "frame", "root-frame",
            position=[0.1, 0.0, 0.2], offset=[0.0, 0.0, 0.01]),
        box("frame-lift", "frame", "root-frame",
            position=[0.2, 0.05, 0.2], offset=[0.0, 0.0, 0.01]),
        box("lift-arm", "frame", "frame-lift",
            position=[0.35, 0.05, 0.2], offset=[0.0, 0.0, 0.01]),
        box("frame-fixed", "frame", "root-frame",
            position=[0.05, 0.0, 0.1], offset=[0.0, 0.0, 0.01]),
    ]
    spec = {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "test-kinematics-01",
        "vehicle_class": "bicycle",
        "designation": "Kinematics test fixture",
        "description": "Small bicycle fixture for joint and ROM tests",
        "envelope_m": {"length": 1.8, "width": 0.6, "height": 1.1},
        "mass_budget_kg": 100.0,
        "components": components,
    }
    if with_joints:
        spec["joints"] = [
            {
                "id": "wheel-spin", "type": "revolute", "component_id": "wheel-hub",
                "component_index": 1, "axis": [0.0, 1.0, 0.0],
                "lower_limit": -math.pi, "upper_limit": math.pi,
            },
            {
                "id": "slider-move", "type": "prismatic", "component_id": "steering-slider",
                "axis": [1.0, 0.0, 0.0], "lower_limit": -0.05, "upper_limit": 0.05,
            },
            {
                "id": "ball-joint", "type": "spherical", "component_id": "frame-ball",
            },
            {
                "id": "lift-cyl", "type": "cylindrical", "component_id": "frame-lift",
                "axis": [0.0, 0.0, 1.0], "lower_limit": -1.0, "upper_limit": 1.0,
            },
            {
                "id": "frame-fixed", "type": "fixed", "component_id": "frame-fixed",
                "parent_id": "root-frame", "parent_index": 0,
            },
            {
                "id": "brake-root-ground", "type": "fixed", "component_id": "root-brakes",
            },
        ]
    return spec


def run_adapter(spec: dict, tmp_path: Path, request_id: str = "req-kin-001") -> tuple[int, dict, dict | None, bytes | None]:
    out = tmp_path / "out"
    out.mkdir(parents=True, exist_ok=True)
    request = {
        "schema": "loop.adapter-request.v1",
        "request_id": request_id,
        "adapter": "assembly_kinematics",
        "input": {"assembly_spec": spec},
    }
    request_path = tmp_path / "request.json"
    request_path.write_text(json.dumps(request), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(request_path), "--out", str(out)],
        capture_output=True, text=True, check=False, timeout=60,
    )
    result = json.loads((out / "result.json").read_text(encoding="utf-8")) if (out / "result.json").is_file() else {}
    record = json.loads((out / "assembly-kinematics.json").read_text(encoding="utf-8")) if (out / "assembly-kinematics.json").is_file() else None
    raw = (out / "assembly-kinematics.json").read_bytes() if (out / "assembly-kinematics.json").is_file() else None
    return proc.returncode, result, record, raw


def test_full_kinematics_pass_and_rom(tmp_path: Path):
    spec = make_spec()
    code, result, record, raw = run_adapter(spec, tmp_path)
    assert code == 0, result
    assert result["status"] == "passed", result
    assert result["error"] is None
    assert len(result["artifacts"]) == 1
    artifact = result["artifacts"][0]
    assert artifact["path"] == "assembly-kinematics.json"
    assert artifact["sha256"] == hashlib.sha256(raw).hexdigest()
    assert record is not None and record["schema"] == "loop.assembly-kinematics.v1"
    assert record["passed"] is True
    assert record["checks"] == {
        "spec_valid": True, "connected": True, "acyclic": True,
        "mobility_nonnegative": True, "joints_mapped": True, "rom_finite": True,
    }
    expected = record["expected"]
    assert expected["instance_count"] == 30 + 2 + 2 + 5
    assert expected["joint_links"] == expected["instance_count"]
    assert expected["explicit_joints"] == 6
    assert expected["moving_joints"] == 4
    assert expected["mobility"] == 1 + 1 + 3 + 2
    assert expected["max_depth"] == 2  # root-wheels#? -> wheel-hub#1 -> wheel-lug#1
    joints = {item["id"]: item for item in record["joints"]}
    assert set(joints) == {
        "wheel-spin", "slider-move", "ball-joint", "lift-cyl", "frame-fixed", "brake-root-ground",
    }
    spin = joints["wheel-spin"]
    assert spin["parent_id"] == "root-wheels"
    assert spin["parent_index"] == 1  # 1 % 6, default parent anchor
    assert spin["dof"] == 1 and spin["sample_count"] == 5
    assert math.isclose(spin["sample_values"][0], -math.pi, abs_tol=1e-11)
    assert math.isclose(spin["sample_values"][-1], math.pi, abs_tol=1e-11)
    assert spin["finite"] is True
    assert spin["max_displacement_m"] > 0.19  # lug at 0.1 m radius rotates by pi
    slider = joints["slider-move"]
    assert slider["dof"] == 1 and slider["sample_count"] == 5
    assert abs(slider["max_displacement_m"] - 0.05) < 1e-9
    ball = joints["ball-joint"]
    assert ball["dof"] == 3 and ball["sample_count"] == 1
    assert "not specified" in ball["note"]
    lift = joints["lift-cyl"]
    assert lift["dof"] == 2 and lift["sample_count"] == 5
    assert lift["max_displacement_m"] > 0.1
    assert "not sampled" in lift["note"]
    fixed = joints["frame-fixed"]
    assert fixed["dof"] == 0 and fixed["sample_count"] == 0 and fixed["finite"] is True
    assert fixed["parent_id"] == "root-frame" and fixed["parent_index"] == 0
    ground = joints["brake-root-ground"]
    assert ground["parent_id"] is None and ground["parent_index"] is None
    assert ground["sample_count"] == 0
    summary = result["summary"]
    assert summary["kinematics_passed"] is True
    assert summary["mobility"] == 7
    assert summary["max_depth"] == 2


def test_rigid_assembly_without_joints_passes(tmp_path: Path):
    spec = make_spec(with_joints=False)
    code, result, record, _ = run_adapter(spec, tmp_path)
    assert code == 0 and result["status"] == "passed", result
    assert record is not None and record["passed"] is True
    assert record["expected"]["explicit_joints"] == 0
    assert record["expected"]["moving_joints"] == 0
    assert record["expected"]["mobility"] == 0
    assert record["joints"] == []
    assert all(record["checks"].values())


def test_artifact_is_deterministic(tmp_path: Path):
    spec = make_spec()
    code1, result1, _, raw1 = run_adapter(spec, tmp_path / "a", "same-id")
    code2, result2, _, raw2 = run_adapter(spec, tmp_path / "b", "same-id")
    assert code1 == 0 and code2 == 0
    assert raw1 == raw2
    assert result1 == result2


def test_invalid_joint_specs_fail_closed(tmp_path: Path):
    cases = []

    bad_type = make_spec()
    bad_type["joints"][0]["type"] = "ball"
    cases.append(("bad-type", bad_type, "type must be one of"))

    zero_axis = make_spec()
    zero_axis["joints"][0]["axis"] = [0.0, 0.0, 0.0]
    cases.append(("zero-axis", zero_axis, "non-zero finite 3-vector"))

    missing_limits = make_spec()
    missing_limits["joints"][0].pop("lower_limit")
    cases.append(("missing-limits", missing_limits, "lower_limit and upper_limit are required"))

    duplicate_child = make_spec()
    duplicate_child["joints"].append(copy.deepcopy(duplicate_child["joints"][0]))
    duplicate_child["joints"][-1]["id"] = "wheel-spin-2"
    cases.append(("duplicate-child", duplicate_child, "already has explicit joint"))

    cross_subsystem = make_spec()
    cross_subsystem["joints"].append({
        "id": "cross-link", "type": "fixed", "component_id": "wheel-lug",
        "parent_id": "root-frame", "parent_index": 0,
    })
    cases.append(("cross-subsystem", cross_subsystem, "different subsystem"))

    cycle = make_spec()
    cycle["joints"].append({
        "id": "hub-to-lug", "type": "fixed", "component_id": "wheel-hub",
        "component_index": 1, "parent_id": "wheel-lug", "parent_index": 1,
    })
    # wheel-hub#1 already has wheel-spin, so remove it first and let the
    # implicit wheel-hub#1 -> root-wheels#1 link be overridden above. Make a
    # cycle by pointing the lug's parent link back at wheel-hub (already true)
    # and hub at lug.
    cycle["joints"] = [cycle["joints"][-1]]
    cases.append(("cycle", cycle, "kinematic parent cycle detected"))

    for name, spec, expected_error in cases:
        code, result, record, raw = run_adapter(spec, tmp_path / name)
        assert code == 0, f"{name}: exit {code} {result}"
        assert result["status"] == "failed", f"{name}: {result}"
        assert result["error"]["code"] == "invalid_assembly_spec", f"{name}: {result}"
        assert expected_error in result["error"]["message"], f"{name}: {result['error']}"
        assert record is None and raw is None, f"{name}: invalid spec wrote an artifact"
        assert result["artifacts"] == [], name


def test_malformed_request_exits_2(tmp_path: Path):
    out = tmp_path / "out"
    out.mkdir(parents=True, exist_ok=True)
    request_path = tmp_path / "request.json"
    cases = [
        {"schema": "loop.adapter-request.v1", "request_id": "x", "adapter": "wrong", "input": {"assembly_spec": make_spec()}},
        {"schema": "loop.adapter-request.v1", "request_id": "x", "adapter": "assembly_kinematics", "input": {}},
        {"schema": "loop.adapter-request.v1", "request_id": "x", "adapter": "assembly_kinematics", "input": {"assembly_spec": make_spec(), "extra": 1}},
    ]
    for index, request in enumerate(cases):
        request_path.write_text(json.dumps(request), encoding="utf-8")
        proc = subprocess.run(
            [sys.executable, str(ADAPTER), "--request", str(request_path), "--out", str(out)],
            capture_output=True, text=True, check=False, timeout=60,
        )
        assert proc.returncode == 2, (index, proc.returncode, proc.stderr)
        result = json.loads((out / "result.json").read_text(encoding="utf-8"))
        assert result["status"] == "failed" and result["error"]["code"] == "bad_request"
        assert result["artifacts"] == []


def test_unknown_field_in_joint_is_rejected(tmp_path: Path):
    spec = make_spec()
    spec["joints"][0]["wobble"] = 1
    code, result, record, _ = run_adapter(spec, tmp_path)
    assert code == 0 and result["status"] == "failed"
    assert "unexpected keys" in result["error"]["message"]
    assert record is None


def test_extra_action_ignored_for_fixed_joint_but_axis_is_checked(tmp_path: Path):
    spec = make_spec()
    spec["joints"].append({
        "id": "frame-fixed-2", "type": "fixed", "component_id": "frame-fixed",
    })
    code, result, _, _ = run_adapter(spec, tmp_path)
    # frame-fixed already has a joint.
    assert result["status"] == "failed"
    assert "already has explicit joint" in result["error"]["message"]

    spec = make_spec()
    spec["joints"] = [{
        "id": "fixed-bad-axis", "type": "fixed", "component_id": "frame-fixed",
        "axis": [0.0, 0.0, 0.0],
    }]
    code, result, _, _ = run_adapter(spec, tmp_path / "second")
    assert result["status"] == "failed"
    assert "axis must be a non-zero finite 3-vector" in result["error"]["message"]
