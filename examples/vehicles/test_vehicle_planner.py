"""Tests for the deterministic starter vehicle planner."""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import vehicle_planner as vp  # noqa: E402
import generate_road_vehicles as road  # noqa: E402
from detail_placement import (  # noqa: E402
    build_fastener_schedule,
    validate_fastener_schedule,
    validate_fastener_schedule_against_build,
)

CONTRACT = vp.load_contract()
CLASSES = ("bicycle", "car", "truck", "airliner")


def _bounds(spec):
    if spec["vehicle_class"] == "airliner":
        import generate_airliners as air

        los, his = [], []
        for comp in spec["components"]:
            b = air.component_bounds(comp)
            los.append((b[0], b[2], b[4]))
            his.append((b[1], b[3], b[5]))
        lo = [min(v[i] for v in los) for i in range(3)]
        hi = [max(v[i] for v in his) for i in range(3)]
        return lo, hi
    lo = [float("inf")] * 3
    hi = [float("-inf")] * 3
    for comp in spec["components"]:
        for index in range(comp["pattern"]["count"]):
            a, b = road.component_aabb(comp, index)
            lo = [min(lo[k], a[k]) for k in range(3)]
            hi = [max(hi[k], b[k]) for k in range(3)]
    return lo, hi


@pytest.mark.parametrize("cls", CLASSES)
def test_plan_validates_and_fills_envelope(cls):
    spec = vp.plan(cls)
    CONTRACT.validate_spec(spec)
    template = vp.load_template()["classes"][cls]
    subs = {comp["subsystem"] for comp in spec["components"]}
    assert set(template["required_subsystems"]) <= subs
    assert sum(comp["pattern"]["count"] for comp in spec["components"]) >= template["min_instances"]
    plates = [comp for comp in spec["components"] if comp["kind"] == "plate"]
    assert len(plates) == 1
    assert plates[0]["material_id"] == "steel_1018_nominal"
    assert plates[0]["parameters"] == road.PLATE_BRACKET_PARAMS
    assert plates[0]["name"] == "Mounting plate bracket"
    assert plates[0]["pattern"]["count"] == 1
    assert spec["joints"], "planner output must include explicit joints"
    roots = {}
    for comp in spec["components"]:
        if comp.get("parent") is None:
            assert comp["subsystem"] not in roots
            roots[comp["subsystem"]] = comp["id"]
        else:
            assert comp["parent"] in {c["id"] for c in spec["components"] if c["subsystem"] == comp["subsystem"]}
    assert set(roots) == subs
    lo, hi = _bounds(spec)
    env = spec["envelope_m"]
    assert abs((hi[0] - lo[0]) - env["length"]) < 1e-6
    assert abs((hi[1] - lo[1]) - env["width"]) < 1e-6
    assert abs((hi[2] - lo[2]) - env["height"]) < 1e-6
    assert abs(lo[0]) < 1e-6 and abs(hi[0] - env["length"]) < 1e-6
    assert abs(lo[1] + env["width"] / 2.0) < 1e-6 and abs(hi[1] - env["width"] / 2.0) < 1e-6
    assert abs(lo[2]) < 1e-6 and abs(hi[2] - env["height"]) < 1e-6


def test_custom_envelope_and_extra_subsystem():
    env = {"length": 5.2, "width": 2.0, "height": 1.6}
    spec = vp.plan("car", env, ["body", "wheels", "suspension", "steering", "powertrain",
                                "cabin", "electrical", "thermal", "fuel"], "planned-car-custom", 2600.0)
    CONTRACT.validate_spec(spec)
    assert spec["envelope_m"] == env
    assert spec["mass_budget_kg"] == 2600.0
    assert any(c["subsystem"] == "fuel" for c in spec["components"])
    lo, hi = _bounds(spec)
    assert abs((hi[0] - lo[0]) - 5.2) < 1e-6
    assert abs((hi[1] - lo[1]) - 2.0) < 1e-6
    assert abs((hi[2] - lo[2]) - 1.6) < 1e-6


def test_rejects_bad_requests():
    with pytest.raises(ValueError, match="missing required subsystems"):
        vp.plan("bicycle", subsystems=["frame", "wheels"])
    with pytest.raises(ValueError, match="airliner subsystem list"):
        vp.plan("airliner", subsystems=vp.load_template()["classes"]["airliner"]["required_subsystems"] + ["extra"])
    with pytest.raises(ValueError, match="envelope"):
        vp.plan("car", {"length": 1.0, "width": 1.85, "height": 1.45})
    with pytest.raises(ValueError, match="unknown vehicle_class"):
        vp.plan("submarine")


def test_deterministic_and_cli(tmp_path):
    first = vp.plan("bicycle")
    second = vp.plan("bicycle")
    assert first == second
    out = tmp_path / "bike.json"
    result = subprocess.run(
        [sys.executable, str(HERE / "vehicle_planner.py"), "--class", "bicycle", "--out", str(out)],
        capture_output=True, text=True, check=False,
    )
    assert result.returncode == 0, result.stderr
    written = json.loads(out.read_text(encoding="utf-8"))
    assert written == first
    CONTRACT.validate_spec(written)
    assert json.loads(json.dumps(written, sort_keys=True)) == written


def test_checked_in_fastener_schedules_match_packs():
    road_schedules = json.loads((HERE / "road_fastener_schedules.json").read_text(encoding="utf-8"))
    air_schedules = json.loads((HERE / "air_fastener_schedules.json").read_text(encoding="utf-8"))
    pairs = [("bicycle", road_schedules["bicycle"]), ("car", road_schedules["car"]),
             ("truck", road_schedules["truck"]),
             ("boeing_757_200", air_schedules["boeing_757_200.json"]),
             ("airbus_a380_800", air_schedules["airbus_a380_800.json"])]
    for name, schedule in pairs:
        spec = json.loads((ROOT / "schemas" / "examples" / "assemblies" / f"{name}.json").read_text(encoding="utf-8"))
        assert schedule == build_fastener_schedule(spec)
        assert validate_fastener_schedule(spec, schedule) == []


def test_planner_bicycle_builds_real_step(tmp_path):
    spec = vp.plan("bicycle")
    request = {
        "schema": "loop.adapter-request.v1",
        "request_id": "planner-bicycle-build",
        "adapter": "assembly_build",
        "input": {"assembly_spec": spec},
    }
    request_path = tmp_path / "request.json"
    request_path.write_text(json.dumps(request), encoding="utf-8")
    out_dir = tmp_path / "out"
    out_dir.mkdir()
    env = os.environ.copy()
    lib = env.get("LOOP_PYTHON_LIB")
    if lib:
        env["LD_LIBRARY_PATH"] = lib + ((":" + env["LD_LIBRARY_PATH"]) if env.get("LD_LIBRARY_PATH") else "")
    adapter_dir = ROOT / "adapters" / "assembly_build"
    result = subprocess.run(
        [sys.executable, str(adapter_dir / "adapter.py"), "--request", str(request_path), "--out", str(out_dir)],
        cwd=str(adapter_dir), env=env, capture_output=True, text=True, check=False,
    )
    assert result.returncode == 0, result.stderr
    record = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert record["status"] == "passed", record.get("error")
    step = out_dir / "assembly.step"
    assert step.is_file() and step.stat().st_size > 1000
    names = {item["path"] for item in record["artifacts"]}
    assert {"assembly.step", "assembly-meta.json", "bill-of-materials.json"} <= names


def _build_with_real_adapter(spec, tmp_path):
    tmp_path.mkdir(parents=True, exist_ok=True)
    request = {
        "schema": "loop.adapter-request.v1",
        "request_id": f"schedule-build-{spec['assembly_id']}",
        "adapter": "assembly_build",
        "input": {"assembly_spec": spec},
    }
    request_path = tmp_path / "request.json"
    request_path.write_text(json.dumps(request), encoding="utf-8")
    out_dir = tmp_path / "out"
    out_dir.mkdir()
    env = os.environ.copy()
    lib = env.get("LOOP_PYTHON_LIB")
    if lib:
        env["LD_LIBRARY_PATH"] = lib + ((":" + env["LD_LIBRARY_PATH"]) if env.get("LD_LIBRARY_PATH") else "")
    adapter_dir = ROOT / "adapters" / "assembly_build"
    result = subprocess.run(
        [sys.executable, str(adapter_dir / "adapter.py"), "--request", str(request_path), "--out", str(out_dir)],
        cwd=str(adapter_dir), env=env, capture_output=True, text=True, check=False,
    )
    assert result.returncode == 0, result.stderr
    record = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert record["status"] == "passed", record.get("error")
    bom = json.loads((out_dir / "bill-of-materials.json").read_text(encoding="utf-8"))
    meta = json.loads((out_dir / "assembly-meta.json").read_text(encoding="utf-8"))
    return bom, meta


def test_checked_in_fastener_schedules_match_real_builder_bom(tmp_path):
    road_schedules = json.loads((HERE / "road_fastener_schedules.json").read_text(encoding="utf-8"))
    air_schedules = json.loads((HERE / "air_fastener_schedules.json").read_text(encoding="utf-8"))
    pairs = [
        ("bicycle", road_schedules["bicycle"]),
        ("car", road_schedules["car"]),
        ("truck", road_schedules["truck"]),
        ("boeing_757_200", air_schedules["boeing_757_200.json"]),
        ("airbus_a380_800", air_schedules["airbus_a380_800.json"]),
    ]
    for name, schedule in pairs:
        spec = json.loads((ROOT / "schemas" / "examples" / "assemblies" / f"{name}.json").read_text(encoding="utf-8"))
        bom, meta = _build_with_real_adapter(spec, tmp_path / name)
        assert validate_fastener_schedule_against_build(schedule, bom, meta) == []
        assert meta["instance_count"] == schedule["total_component_instances"]


def _run_full_engine(spec, tmp_path):
    tmp_path.mkdir(parents=True, exist_ok=True)
    spec_path = tmp_path / "spec.json"
    spec_path.write_text(json.dumps(spec), encoding="utf-8")
    out_dir = tmp_path / "run"
    binary = ROOT / "target" / "release" / "loop-engine"
    assert binary.is_file(), f"missing release engine {binary}"
    env = os.environ.copy()
    lib = env.get("LOOP_PYTHON_LIB")
    if lib:
        env["LD_LIBRARY_PATH"] = lib + ((":" + env["LD_LIBRARY_PATH"]) if env.get("LD_LIBRARY_PATH") else "")
    env["LOOP_ADAPTER_ROOT"] = str(ROOT / "adapters")
    env.setdefault("LOOP_PYTHON", sys.executable)
    if lib:
        env["LOOP_PYTHON_LIB"] = lib
    result = subprocess.run(
        [str(binary), "evaluate-assembly", "--spec", str(spec_path), "--out", str(out_dir)],
        cwd=str(ROOT), env=env, capture_output=True, text=True, check=False,
    )
    manifest_path = out_dir / "assembly-manifest.json"
    assert manifest_path.is_file(), result.stderr[-2000:]
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    return result.returncode, manifest


@pytest.mark.parametrize("cls", CLASSES)
def test_planner_output_passes_full_engine(cls, tmp_path):
    spec = vp.plan(cls)
    returncode, manifest = _run_full_engine(spec, tmp_path)
    assert manifest["passed"] is True, manifest.get("violations")
    assert returncode == 0
    assert [stage["status"] for stage in manifest["stages"]] == ["passed"] * 7
    assert manifest["kinematics"]["motion"]["collision_pairs"] == 0
    assert manifest["vehicle_fea"]["summary"]["geometry_source"] == "step"
    assert manifest["drawing"]["checks"]["section_views"] is True
    assert manifest["drawing"]["checks"]["checker_approval_pending"] is True
