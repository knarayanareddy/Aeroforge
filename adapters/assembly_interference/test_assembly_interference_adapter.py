"""Contract and geometry tests for the assembly_interference adapter.

The fixture is built locally with CadQuery in this file. It does not import the
builder adapter. The spec is a valid 30-instance bicycle-sized pack with five
required subsystems, one root per subsystem, boxes with exact analytic volumes,
one overlapping pair, one touching pair, one separated pair, and a 19-instance
separated filler pattern.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ADAPTER = HERE / "adapter.py"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")
ARTIFACT = "assembly-interference.json"
CHECK_NAMES = {
    "mapped_solids",
    "no_interference",
    "prefilter_complete",
    "contacts_classified",
    "required_mates_present",
}
EXPECTED_OVERLAP_M3 = 0.02 * 0.04 * 0.04

sys.path.insert(0, str(HERE))
from spec_contract import validate_spec  # noqa: E402


def child_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    if extra:
        env.update(extra)
    return env


def box(component_id: str, part_number: str, subsystem: str, size: list[float],
        position: list[float], *, parent: str | None = None,
        pattern: dict | None = None) -> dict:
    item = {
        "id": component_id,
        "name": component_id.replace(".", " ").title(),
        "part_number": part_number,
        "subsystem": subsystem,
        "kind": "box",
        "material_id": "steel_1018_nominal",
        "parameters": {"size_m": size},
        "position_m": position,
    }
    if parent is not None:
        item["parent"] = parent
    if pattern is not None:
        item["pattern"] = pattern
    return item


def fixture_spec(*, overlap: bool = True) -> dict:
    overlap_b_position = [0.32, 0.0, 0.3] if overlap else [0.30, 0.08, 0.3]
    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "fixture-interference-01",
        "vehicle_class": "bicycle",
        "designation": "Interference test bicycle",
        "description": "Box-only fixture for exact overlap, face touch, separation, and pattern tests.",
        "envelope_m": {"length": 1.8, "width": 0.65, "height": 1.1},
        "mass_budget_kg": 300.0,
        "components": [
            box("frame.anchor", "FIX-INT-001", "frame", [0.02, 0.02, 0.02], [0.10, 0.0, 0.10]),
            box("frame.overlap_a", "FIX-INT-002", "frame", [0.04, 0.04, 0.04], [0.30, 0.0, 0.30], parent="frame.anchor"),
            box("frame.overlap_b", "FIX-INT-003", "frame", [0.04, 0.04, 0.04], overlap_b_position, parent="frame.anchor"),
            box("frame.touch_a", "FIX-INT-004", "frame", [0.04, 0.04, 0.04], [0.50, 0.0, 0.30], parent="frame.anchor"),
            box("frame.touch_b", "FIX-INT-005", "frame", [0.04, 0.04, 0.04], [0.54, 0.0, 0.30], parent="frame.anchor"),
            box("frame.sep_a", "FIX-INT-006", "frame", [0.04, 0.04, 0.04], [0.70, 0.0, 0.30], parent="frame.anchor"),
            box("frame.sep_b", "FIX-INT-007", "frame", [0.04, 0.04, 0.04], [0.77, 0.0, 0.30], parent="frame.anchor"),
            box("frame.fillers", "FIX-INT-008", "frame", [0.01, 0.01, 0.01], [0.05, -0.20, 0.80],
                parent="frame.anchor", pattern={"count": 19, "offset_m": [0.03, 0.0, 0.0]}),
            box("wheels.root", "FIX-INT-009", "wheels", [0.02, 0.02, 0.02], [1.20, 0.0, 0.10]),
            box("drivetrain.root", "FIX-INT-010", "drivetrain", [0.02, 0.02, 0.02], [1.30, 0.0, 0.10]),
            box("cockpit.root", "FIX-INT-011", "cockpit", [0.02, 0.02, 0.02], [1.40, 0.0, 0.10]),
            box("brakes.root", "FIX-INT-012", "brakes", [0.02, 0.02, 0.02], [1.50, 0.0, 0.10]),
        ],
    }


def build_fixture_step(raw_spec: dict, out_dir: Path, *, rod_rotation_deg: float = 0.0) -> None:
    """Build the fixture STEP in spec/pattern order without importing the builder.

    ``rod_rotation_deg`` rotates cylindrical rods about their own axis. The solid
    shape is unchanged; only the tessellation seam moves. It is used by the
    shallow-overlap strict-mode test so the default mesh prefilter has a
    facet-facing gap and cannot see the small true overlap.
    """
    import cadquery as cq

    spec = validate_spec(copy.deepcopy(raw_spec))
    shapes = []
    for comp in spec["components"]:
        count = int(comp["pattern"]["count"])
        offset = comp["pattern"]["offset_m"]
        kind = comp["kind"]
        for index in range(count):
            x = (comp["position_m"][0] + offset[0] * index) * 1000.0
            y = (comp["position_m"][1] + offset[1] * index) * 1000.0
            z = (comp["position_m"][2] + offset[2] * index) * 1000.0
            if kind == "box":
                sx, sy, sz = (value * 1000.0 for value in comp["parameters"]["size_m"])
                solid = cq.Solid.makeBox(sx, sy, sz, cq.Vector(x - sx / 2.0, y - sy / 2.0, z - sz / 2.0))
            elif kind == "rod":
                params = comp["parameters"]
                radius = params["diameter_m"] * 500.0
                start = cq.Vector(
                    (params["start_m"][0] + offset[0] * index) * 1000.0,
                    (params["start_m"][1] + offset[1] * index) * 1000.0,
                    (params["start_m"][2] + offset[2] * index) * 1000.0,
                )
                end = cq.Vector(
                    (params["end_m"][0] + offset[0] * index) * 1000.0,
                    (params["end_m"][1] + offset[1] * index) * 1000.0,
                    (params["end_m"][2] + offset[2] * index) * 1000.0,
                )
                direction = end - start
                length = direction.Length
                middle = (start + end) / 2.0
                axial = cq.Vector(direction.x / length, direction.y / length, direction.z / length)
                solid = cq.Solid.makeCylinder(radius, length, middle, axial)
                if rod_rotation_deg:
                    solid = solid.rotate(middle, middle + axial, rod_rotation_deg)
            else:
                raise AssertionError(f"fixture builder does not support kind {kind!r}")
            assert solid.isValid()
            shapes.append(solid)
    out_dir.mkdir(parents=True, exist_ok=True)
    compound = cq.Compound.makeCompound(shapes)
    cq.exporters.export(compound, str(out_dir / "assembly.step"), exportType="STEP")


def write_request(path: Path, spec: object | None, *, adapter: str = "assembly_interference",
                  schema: str = "loop.adapter-request.v1", request_id: str = "interference-test") -> Path:
    payload = {} if spec is None else {"assembly_spec": spec}
    path.write_text(
        json.dumps({"schema": schema, "request_id": request_id, "adapter": adapter, "input": payload}),
        encoding="utf-8",
    )
    return path


def run_adapter(request: Path, out_dir: Path, *, env_extra: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(request), "--out", str(out_dir)],
        env=child_env(env_extra),
        text=True,
        capture_output=True,
        timeout=240,
    )


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def setup_case(tmp_path: Path, spec: dict | None, *, build: bool = True,
               env_extra: dict[str, str] | None = None) -> tuple[subprocess.CompletedProcess[str], Path, Path]:
    tmp_path.mkdir(parents=True, exist_ok=True)
    out_dir = tmp_path / "job"
    out_dir.mkdir(parents=True, exist_ok=True)
    request = write_request(tmp_path / "request.json", spec)
    if build and spec is not None:
        build_fixture_step(spec, out_dir)
    proc = run_adapter(request, out_dir, env_extra=env_extra)
    return proc, out_dir, request


def artifact_digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_overlap_and_touch_are_detected_exactly(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=True)
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    result = read_json(out_dir / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_interference_failed"
    artifact_path = out_dir / ARTIFACT
    assert artifact_path.is_file()
    record = read_json(artifact_path)
    assert record["schema"] == "loop.assembly-interference.v1"
    assert record["passed"] is False
    assert set(record["checks"]) == CHECK_NAMES
    assert record["checks"] == {
        "mapped_solids": True,
        "no_interference": False,
        "prefilter_complete": True,
        "contacts_classified": True,
        "required_mates_present": True,
    }
    assert record["errors"] == []
    summary = record["summary"]
    assert summary["solid_count"] == 30
    assert summary["mapped_count"] == 30
    assert summary["instance_count"] == 30
    assert summary["interference_pairs"] == 1
    assert summary["touching_pairs"] == 1
    assert summary["aabb_candidate_pairs"] >= 2
    assert summary["obb_candidate_pairs"] >= 2
    assert summary["pair_count_tested"] == summary["obb_candidate_pairs"]
    assert summary["mesh_flagged_pairs"] == 2
    assert summary["exact_boolean_pairs"] == 2
    assert summary["distance_checked_pairs"] >= 1
    assert summary["clearance_checked_pairs"] == 0
    assert summary["minimum_clearance_m"] is None
    assert summary["full_exact_scan"] is False
    assert math.isclose(summary["total_overlap_volume_m3"], EXPECTED_OVERLAP_M3, rel_tol=1e-6)
    assert math.isclose(summary["max_overlap_fraction"], 0.5, rel_tol=1e-6)

    pairs = record["pairs"]
    assert len(pairs) == 1
    pair = pairs[0]
    assert (pair["component_a"], pair["component_b"]) == ("frame.overlap_a", "frame.overlap_b")
    assert math.isclose(pair["overlap_volume_m3"], EXPECTED_OVERLAP_M3, rel_tol=1e-6)
    assert math.isclose(pair["overlap_fraction_of_smaller"], 0.5, rel_tol=1e-6)
    assert pair["subsystem_a"] == pair["subsystem_b"] == "frame"
    assert pair["kind_a"] == pair["kind_b"] == "box"
    assert pair["aabb_overlap_m"] == [0.02, 0.04, 0.04] or all(
        math.isclose(a, b, abs_tol=1e-6) for a, b in zip(pair["aabb_overlap_m"], [0.02, 0.04, 0.04])
    )
    touching = record["touching_pairs"]
    assert len(touching) == 1
    touch = touching[0]
    assert (touch["component_a"], touch["component_b"]) == ("frame.touch_b", "frame.touch_a") or (
        touch["component_a"], touch["component_b"]
    ) == ("frame.touch_a", "frame.touch_b")
    assert touch["distance_m"] <= 1e-6

    names = {name for pair_ in [pair, touch] for name in (pair_["component_a"], pair_["component_b"])}
    assert "frame.sep_a" not in names and "frame.sep_b" not in names
    assert record["by_component_pair"] == [
        {
            "component_a": "frame.overlap_a",
            "component_b": "frame.overlap_b",
            "count": 1,
            "max_overlap_fraction": 0.5,
            "overlap_volume_m3": record["by_component_pair"][0]["overlap_volume_m3"],
        }
    ]
    assert math.isclose(record["by_component_pair"][0]["overlap_volume_m3"], EXPECTED_OVERLAP_M3, rel_tol=1e-6)

    artifact = result["artifacts"][0]
    assert artifact["path"] == ARTIFACT
    assert artifact["bytes"] == artifact_path.stat().st_size
    assert artifact["sha256"] == artifact_digest(artifact_path)
    assert result["summary"]["interference_passed"] is False


def test_touching_only_pack_passes_and_is_deterministic(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    proc, out_dir, _request = setup_case(tmp_path / "first", spec)
    assert proc.returncode == 0, proc.stderr
    result = read_json(out_dir / "result.json")
    assert result["status"] == "passed"
    assert result["error"] is None
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is True
    assert record["checks"] == {
        "mapped_solids": True,
        "no_interference": True,
        "prefilter_complete": True,
        "contacts_classified": True,
        "required_mates_present": True,
    }
    assert record["pairs"] == []
    assert record["touching_pairs"] and len(record["touching_pairs"]) == 1
    assert record["summary"]["interference_pairs"] == 0
    assert record["summary"]["total_overlap_volume_m3"] == 0.0
    assert record["summary"]["max_overlap_fraction"] == 0.0
    assert record["summary"]["touching_pairs"] == 1
    assert "frame.overlap_b" not in {p["component_a"] for p in record["pairs"]}

    first = (out_dir / ARTIFACT).read_bytes()
    proc2, out_dir2, _request2 = setup_case(tmp_path / "second", spec)
    assert proc2.returncode == 0, proc2.stderr
    assert (out_dir2 / ARTIFACT).read_bytes() == first


def test_strict_mode_is_exact_for_all_candidates(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=True)
    proc, out_dir, _request = setup_case(tmp_path, spec, env_extra={"LOOP_INTERFERENCE_STRICT": "1"})
    assert proc.returncode == 0, proc.stderr
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is False
    assert record["summary"]["full_exact_scan"] is True
    assert record["summary"]["interference_pairs"] == 1
    assert record["summary"]["touching_pairs"] == 1
    assert record["summary"]["distance_checked_pairs"] >= record["summary"]["obb_candidate_pairs"] - 1
    assert record["summary"]["clearance_checked_pairs"] == 0
    assert record["summary"]["minimum_clearance_m"] is None
    assert record["checks"]["prefilter_complete"] is True
    assert record["checks"]["no_interference"] is False
    assert math.isclose(record["pairs"][0]["overlap_volume_m3"], EXPECTED_OVERLAP_M3, rel_tol=1e-6)


def test_missing_step_fails_closed_with_artifact(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=True)
    proc, out_dir, _request = setup_case(tmp_path, spec, build=False)
    assert proc.returncode == 0
    result = read_json(out_dir / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_interference_failed"
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    assert record["checks"]["no_interference"] is False
    assert record["pairs"] == []
    assert any("missing" in item for item in record["errors"])
    assert result["artifacts"][0]["sha256"] == artifact_digest(out_dir / ARTIFACT)


def test_corrupt_step_fails_closed(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=True)
    proc, out_dir, _request = setup_case(tmp_path, spec, build=False)
    (out_dir / "assembly.step").write_text("not a STEP file\n", encoding="utf-8")
    # Re-run with corrupt file in a fresh output directory.
    out2 = tmp_path / "job2"
    out2.mkdir()
    (out2 / "assembly.step").write_text("not a STEP file\n", encoding="utf-8")
    request = write_request(tmp_path / "request2.json", spec)
    proc = run_adapter(request, out2)
    assert proc.returncode == 0
    result = read_json(out2 / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_interference_failed"
    record = read_json(out2 / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    assert record["pairs"] == []
    assert record["errors"]


def test_wrong_spec_vs_step_mapping_fails_closed(tmp_path: Path) -> None:
    built_spec = fixture_spec(overlap=True)
    wrong_spec = fixture_spec(overlap=True)
    wrong_spec["components"][0]["parameters"]["size_m"] = [0.024, 0.024, 0.024]
    proc, out_dir, _request = setup_case(tmp_path, built_spec, build=False)
    build_fixture_step(built_spec, out_dir)
    request = write_request(tmp_path / "wrong-request.json", wrong_spec)
    out2 = tmp_path / "job-wrong"
    out2.mkdir()
    (out2 / "assembly.step").write_bytes((out_dir / "assembly.step").read_bytes())
    proc = run_adapter(request, out2)
    assert proc.returncode == 0
    result = read_json(out2 / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_interference_failed"
    record = read_json(out2 / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    assert record["checks"]["no_interference"] is False
    assert record["pairs"] == []
    assert record["touching_pairs"] == []
    assert any("volume" in item for item in record["errors"])
    assert result["artifacts"][0]["sha256"] == artifact_digest(out2 / ARTIFACT)


def test_invalid_spec_exits_zero_without_artifact(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=True)
    spec["components"] = spec["components"][:1]
    proc, out_dir, _request = setup_case(tmp_path, spec, build=False)
    assert proc.returncode == 0
    result = read_json(out_dir / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec"
    assert not (out_dir / ARTIFACT).exists()
    assert result["artifacts"] == []


def test_malformed_request_exits_two(tmp_path: Path) -> None:
    out_dir = tmp_path / "job"
    out_dir.mkdir()
    request = write_request(tmp_path / "bad-request.json", None, adapter="assembly_integrity")
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 2
    result = read_json(out_dir / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request"
    assert not (out_dir / ARTIFACT).exists()


def curved_shallow_fixture_spec() -> dict:
    """Fixture with two parallel 40 mm rods overlapping by 0.1 mm.

    The true overlap volume is about 7.5e-9 m^3, above the 1e-9 m^3 interference
    threshold. The rod tessellation seams are rotated so the default
    mesh prefilter and first-vertex containment cannot see the overlap; strict
    mode must find it with exact OCC distance.
    """
    spec = fixture_spec(overlap=True)
    components = {item["id"]: item for item in spec["components"]}
    for component_id, x in (("frame.overlap_a", 0.30), ("frame.overlap_b", 0.3399)):
        comp = components[component_id]
        comp["kind"] = "rod"
        comp["position_m"] = [0.0, 0.0, 0.0]
        comp["parameters"] = {
            "start_m": [x, 0.0, 0.30],
            "end_m": [x, 0.0, 0.34],
            "diameter_m": 0.04,
        }
    return spec


def test_strict_mode_catches_shallow_curved_overlap_missed_by_default(tmp_path: Path) -> None:
    spec = curved_shallow_fixture_spec()

    default_dir = tmp_path / "default"
    default_dir.mkdir()
    build_fixture_step(spec, default_dir, rod_rotation_deg=12.0)
    request = write_request(tmp_path / "request.json", spec)
    proc = run_adapter(request, default_dir)
    assert proc.returncode == 0, proc.stderr
    default_record = read_json(default_dir / ARTIFACT)
    assert default_record["passed"] is True
    assert default_record["summary"]["full_exact_scan"] is False
    assert default_record["summary"]["interference_pairs"] == 0
    assert default_record["summary"]["total_overlap_volume_m3"] == 0.0
    assert default_record["pairs"] == []

    strict_dir = tmp_path / "strict"
    strict_dir.mkdir()
    build_fixture_step(spec, strict_dir, rod_rotation_deg=12.0)
    proc = run_adapter(request, strict_dir, env_extra={"LOOP_INTERFERENCE_STRICT": "1"})
    assert proc.returncode == 0, proc.stderr
    strict_record = read_json(strict_dir / ARTIFACT)
    assert strict_record["passed"] is False
    assert strict_record["summary"]["full_exact_scan"] is True
    assert strict_record["checks"] == {
        "mapped_solids": True,
        "no_interference": False,
        "prefilter_complete": True,
        "contacts_classified": True,
        "required_mates_present": True,
    }
    assert strict_record["summary"]["interference_pairs"] == 1
    assert len(strict_record["pairs"]) == 1
    pair = strict_record["pairs"][0]
    assert (pair["component_a"], pair["component_b"]) == ("frame.overlap_a", "frame.overlap_b")
    assert 1e-9 < pair["overlap_volume_m3"] < 1e-8
    assert strict_record["summary"]["total_overlap_volume_m3"] > 1e-9
    assert strict_record["summary"]["distance_checked_pairs"] > default_record["summary"]["distance_checked_pairs"]
    assert strict_record["errors"] == []


def test_strict_mode_rejects_wrong_spec_mapping(tmp_path: Path) -> None:
    built_spec = fixture_spec(overlap=False)
    wrong_spec = copy.deepcopy(built_spec)
    wrong_spec["components"][1]["parameters"]["size_m"] = [0.044, 0.04, 0.04]
    out_dir = tmp_path / "job"
    out_dir.mkdir()
    build_fixture_step(built_spec, out_dir)
    request = write_request(tmp_path / "request.json", wrong_spec)
    proc = run_adapter(request, out_dir, env_extra={"LOOP_INTERFERENCE_STRICT": "1"})
    assert proc.returncode == 0
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    assert record["summary"]["full_exact_scan"] is True


def test_contacts_classified_and_required_joint_mate_present(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    spec["components"].append(
        box("frame.joint_parent", "FIX-INT-020", "frame", [0.02, 0.02, 0.02], [1.55, 0.18, 0.90], parent="frame.anchor")
    )
    spec["components"].append(
        box("frame.joint_child", "FIX-INT-021", "frame", [0.02, 0.02, 0.02], [1.57, 0.18, 0.90], parent="frame.joint_parent")
    )
    # Make touch_b a direct hierarchy child of touch_a so that pair is a
    # relation-based mount mate rather than an unrelated sibling touch.
    for component in spec["components"]:
        if component["id"] == "frame.touch_b":
            component["parent"] = "frame.touch_a"
    spec["joints"] = [{
        "id": "joint_fixture",
        "type": "fixed",
        "component_id": "frame.joint_child",
        "parent_id": "frame.joint_parent",
    }]
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    result = read_json(out_dir / "result.json")
    assert result["status"] == "passed"
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is True
    assert record["checks"]["contacts_classified"] is True
    assert record["checks"]["required_mates_present"] is True
    assert record["summary"]["required_mate_count"] == 1
    assert record["summary"]["missing_required_mates"] == 0
    assert record["required_mates"][0]["present"] is True
    assert record["required_mates"][0]["joint_id"] == "joint_fixture"
    by_pair = {
        frozenset((p["component_a"], p["component_b"])): p for p in record["touching_pairs"]
    }
    assert by_pair[frozenset(("frame.joint_parent", "frame.joint_child"))]["mate_type"] == "joint_mate"
    assert by_pair[frozenset(("frame.touch_a", "frame.touch_b"))]["mate_type"] == "hierarchy_mate"
    assert by_pair[frozenset(("frame.touch_a", "frame.touch_b"))]["classification"] == "intended_mate"
    assert record["summary"]["unexpected_contact_pairs"] == len(record["unexpected_contacts"])


def test_unrelated_sibling_touch_is_flagged_unexpected(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    record = read_json(out_dir / ARTIFACT)
    by_pair = {
        frozenset((p["component_a"], p["component_b"])): p for p in record["touching_pairs"]
    }
    sibling = by_pair[frozenset(("frame.touch_a", "frame.touch_b"))]
    assert sibling["classification"] == "unexpected_contact"
    assert sibling["mate_type"] == "unexpected_contact"
    assert any(
        frozenset((item["component_a"], item["component_b"])) == frozenset(("frame.touch_a", "frame.touch_b"))
        for item in record["unexpected_contacts"]
    )
    assert record["checks"]["contacts_classified"] is True


def test_detached_joint_child_near_unrelated_part_fails_required_mate(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    spec["components"].append(
        box("frame.neighbor", "FIX-INT-025", "frame", [0.02, 0.02, 0.02], [1.75, -0.25, 0.95], parent="frame.anchor")
    )
    spec["components"].append(
        box("frame.detached_child2", "FIX-INT-026", "frame", [0.02, 0.02, 0.02], [1.77, -0.25, 0.95], parent="frame.anchor")
    )
    spec["joints"] = [{
        "id": "joint_detached2",
        "type": "fixed",
        "component_id": "frame.detached_child2",
        "parent_id": "frame.anchor",
    }]
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["required_mates_present"] is False
    assert record["summary"]["missing_required_mates"] == 1
    missing = record["missing_required_mates"][0]
    assert missing["parent_component"] == "frame.anchor"
    assert missing["nearest_mate_component"] == "frame.anchor"
    assert missing["nearest_gap_m"] > missing["tolerance_m"]
    # The nearby unrelated sibling touch is still reported separately.
    assert any(
        frozenset((item["component_a"], item["component_b"])) == frozenset(("frame.neighbor", "frame.detached_child2"))
        for item in record["unexpected_contacts"]
    )


def test_missing_required_joint_mate_fails_closed(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    spec["components"].append(
        box("frame.detached_child", "FIX-INT-022", "frame", [0.02, 0.02, 0.02], [1.75, -0.25, 0.95], parent="frame.anchor")
    )
    spec["joints"] = [{
        "id": "joint_detached",
        "type": "fixed",
        "component_id": "frame.detached_child",
        "parent_id": "frame.anchor",
    }]
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    result = read_json(out_dir / "result.json")
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_interference_failed"
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is False
    assert record["checks"]["no_interference"] is True
    assert record["checks"]["prefilter_complete"] is True
    assert record["checks"]["contacts_classified"] is True
    assert record["checks"]["required_mates_present"] is False
    assert record["errors"] == []
    assert record["summary"]["missing_required_mates"] == 1
    missing = record["missing_required_mates"]
    assert len(missing) == 1
    assert missing[0]["joint_id"] == "joint_detached"
    assert missing[0]["child_component"] == "frame.detached_child"
    assert missing[0]["parent_component"] == "frame.anchor"
    assert missing[0]["nearest_mate_component"] == "frame.anchor"
    assert missing[0]["nearest_gap_m"] > missing[0]["tolerance_m"]
    assert missing[0]["gap_basis"] in ("aabb_lower_bound", "exact_occ_distance")


def test_unexpected_cross_subsystem_contact_is_flagged(tmp_path: Path) -> None:
    spec = fixture_spec(overlap=False)
    spec["components"].append(
        box("wheels.widget", "FIX-INT-023", "wheels", [0.02, 0.02, 0.02], [1.10, -0.28, 0.90], parent="wheels.root")
    )
    spec["components"].append(
        box("brakes.widget", "FIX-INT-024", "brakes", [0.02, 0.02, 0.02], [1.12, -0.28, 0.90], parent="brakes.root")
    )
    proc, out_dir, _request = setup_case(tmp_path, spec)
    assert proc.returncode == 0, proc.stderr
    result = read_json(out_dir / "result.json")
    assert result["status"] == "passed"
    record = read_json(out_dir / ARTIFACT)
    assert record["passed"] is True
    target = frozenset(("wheels.widget", "brakes.widget"))
    matches = [
        item for item in record["unexpected_contacts"]
        if frozenset((item["component_a"], item["component_b"])) == target
    ]
    assert len(matches) == 1
    unexpected = matches[0]
    assert unexpected["classification"] == "unexpected_contact"
    assert unexpected["mate_type"] == "unexpected_contact"
    assert any("unexpected contact" in warning and "wheels.widget" in warning for warning in record["warnings"])
    assert record["summary"]["unexpected_contact_pairs"] == len(record["unexpected_contacts"])
    assert record["checks"]["contacts_classified"] is True


def test_sweep_and_prune_matches_bruteforce_aabb_pairs() -> None:
    sys.path.insert(0, str(HERE))
    from adapter import _sweep_aabb_pairs
    import numpy as np

    rng = np.random.default_rng(20261230)
    for count in (1, 5, 30, 80):
        centers = rng.uniform(0.0, 2.0, size=(count, 3))
        sizes = rng.uniform(0.01, 0.6, size=(count, 3))
        lo = centers - sizes / 2.0
        hi = centers + sizes / 2.0
        brute = []
        for i in range(count):
            for j in range(i + 1, count):
                if np.all(lo[i] <= hi[j]) and np.all(lo[j] <= hi[i]):
                    brute.append((i, j))
        assert _sweep_aabb_pairs(lo, hi) == brute
