"""Contract and geometry tests for the assembly_build adapter."""
from __future__ import annotations

import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ADAPTER = HERE / "adapter.py"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")
ARTIFACTS = {"assembly.step", "assembly-meta.json", "bill-of-materials.json"}


def child_env() -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    return env


def fixture_spec() -> dict:
    """A valid 30-instance bicycle-sized fixture that exercises every kind.

    The large seat-foam block spans the exact envelope; all other parts sit
    inside it. This isolates scale and volume checks from the part kinds.
    """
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


def write_request(path: Path, spec: object | None, *, adapter: str = "assembly_build",
                  schema: str = "loop.adapter-request.v1", request_id: str = "build-test") -> Path:
    payload = {} if spec is None else {"assembly_spec": spec}
    path.write_text(
        json.dumps({"schema": schema, "request_id": request_id, "adapter": adapter, "input": payload}),
        encoding="utf-8",
    )
    return path


def run_adapter(request: Path, out_dir: Path, *, cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(request), "--out", str(out_dir)],
        cwd=str(cwd) if cwd else None,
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


def test_build_passes_with_exact_artifacts_metadata_and_bom(tmp_path: Path) -> None:
    out_dir = tmp_path / "job"
    request = write_request(tmp_path / "request.json", fixture_spec())
    proc = run_adapter(request, out_dir, cwd=Path("/tmp"))
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["schema"] == "loop.adapter-result.v1"
    assert result["adapter"] == "assembly_build"
    assert result["request_id"] == "build-test"
    assert result["status"] == "passed", result
    assert result["error"] is None
    assert result["engine"]["name"] == "cadquery"
    assert set(result["summary"]) >= {"instance_count", "component_types", "volume_m3", "mass_kg", "bounds_m", "envelope_m"}
    assert result["summary"]["instance_count"] == 30
    assert result["summary"]["component_types"] == 9

    listed = {entry["path"]: entry for entry in result["artifacts"]}
    assert set(listed) == ARTIFACTS
    for entry in result["artifacts"]:
        verify_artifact(out_dir, entry)
    # No temporary files or undeclared outputs stay in the job directory.
    assert {path.name for path in out_dir.iterdir()} == ARTIFACTS | {"result.json"}

    step = (out_dir / "assembly.step").read_bytes()
    assert step.startswith(b"ISO-10303-21;")
    assert b"END-ISO-10303-21;" in step[-4096:]
    assert b"1970-01-01T00:00:00" in step[:4096]

    meta = json.loads((out_dir / "assembly-meta.json").read_text(encoding="utf-8"))
    assert meta["schema"] == "loop.assembly-build-meta.v1"
    assert meta["assembly_id"] == "fixture-bicycle-01"
    assert meta["vehicle_class"] == "bicycle"
    assert meta["instance_count"] == 30
    assert meta["component_types"] == 9
    assert meta["envelope_m"] == {"length": 1.8, "width": 0.65, "height": 1.1}
    assert meta["bounds_m"]["x"] == pytest.approx([0.0, 1.8], abs=1e-9)
    assert meta["bounds_m"]["y"] == pytest.approx([-0.325, 0.325], abs=1e-9)
    assert meta["bounds_m"]["z"] == pytest.approx([0.0, 1.1], abs=1e-9)
    for axis in ("x", "y", "z"):
        assert meta["bounds_mm"][axis] == pytest.approx([value * 1000.0 for value in meta["bounds_m"][axis]], abs=1e-4)
    assert meta["extents_m"] == pytest.approx({"x": 1.8, "y": 0.65, "z": 1.1}, abs=1e-9)
    assert meta["mass_kg"] == pytest.approx(result["summary"]["mass_kg"], rel=1e-12)

    bom = json.loads((out_dir / "bill-of-materials.json").read_text(encoding="utf-8"))
    assert bom["schema"] == "loop.bill-of-materials.v1"
    assert bom["assembly_id"] == "fixture-bicycle-01"
    items = bom["line_items"]
    assert len(items) == 9
    assert [item["id"] for item in items] == sorted(item["id"] for item in items)
    assert sum(item["quantity"] for item in items) == 30
    totals = bom["totals"]
    assert totals["line_items"] == 9
    assert totals["instances"] == 30
    assert totals["volume_m3"] == pytest.approx(sum(item["total_volume_m3"] for item in items), rel=1e-9)
    assert totals["mass_kg"] == pytest.approx(sum(item["total_mass_kg"] for item in items), rel=1e-9)
    assert totals["mass_kg"] == pytest.approx(meta["mass_kg"], rel=1e-9)
    assert totals["volume_m3"] == pytest.approx(meta["volume_m3"], rel=0.005)
    assert totals["by_subsystem"]["frame"]["quantity"] == 25
    assert set(totals["by_material"]) >= {"seat_foam", "rubber_tire", "carbon_fiber_epoxy"}
    pins = next(item for item in items if item["id"] == "frame.pins")
    assert pins["quantity"] == 22
    assert pins["total_mass_kg"] == pytest.approx(pins["unit_mass_kg"] * 22, rel=1e-12)
    assert totals["mass_kg"] < 300.0
    assert all("parent" in item and item["parent"] is None for item in items)
    assert totals["roots"] == 9
    assert totals["parent_links"] == 0
    assert meta["roots"] == 9
    assert meta["parent_links"] == 0
    assert meta["max_depth"] == 0


def parented_spec() -> dict:
    """Fixture with a valid parent forest (one root per subsystem, depth 2)."""
    spec = fixture_spec()
    by_id = {component["id"]: component for component in spec["components"]}
    by_id["frame.tube"]["parent"] = "frame.shell"
    by_id["frame.rod"]["parent"] = "frame.tube"
    by_id["frame.pins"]["parent"] = "frame.shell"
    by_id["drivetrain.body"]["parent"] = "drivetrain.fin"
    return spec


def test_valid_parent_tree_is_reported_in_bom_and_meta(tmp_path: Path) -> None:
    out_dir = tmp_path / "job"
    request = write_request(tmp_path / "request.json", parented_spec())
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "passed", result

    bom = json.loads((out_dir / "bill-of-materials.json").read_text(encoding="utf-8"))
    parents = {item["id"]: item["parent"] for item in bom["line_items"]}
    assert parents == {
        "brakes.mount": None,
        "cockpit.duct": None,
        "drivetrain.body": "drivetrain.fin",
        "drivetrain.fin": None,
        "frame.pins": "frame.shell",
        "frame.rod": "frame.tube",
        "frame.shell": None,
        "frame.tube": "frame.shell",
        "wheels.wheel": None,
    }
    assert bom["totals"]["roots"] == 5
    assert bom["totals"]["parent_links"] == 4

    meta = json.loads((out_dir / "assembly-meta.json").read_text(encoding="utf-8"))
    assert meta["roots"] == 5
    assert meta["parent_links"] == 4
    assert meta["max_depth"] == 2


def test_rebuild_in_fresh_directories_is_byte_deterministic(tmp_path: Path) -> None:
    first_dir, second_dir = tmp_path / "first", tmp_path / "second"
    request = write_request(tmp_path / "request.json", fixture_spec())
    for out_dir in (first_dir, second_dir):
        proc = run_adapter(request, out_dir)
        assert proc.returncode == 0, proc.stderr
        assert json.loads((out_dir / "result.json").read_text(encoding="utf-8"))["status"] == "passed"
    first_result = json.loads((first_dir / "result.json").read_text(encoding="utf-8"))
    second_result = json.loads((second_dir / "result.json").read_text(encoding="utf-8"))
    first_hashes = {entry["path"]: entry["sha256"] for entry in first_result["artifacts"]}
    second_hashes = {entry["path"]: entry["sha256"] for entry in second_result["artifacts"]}
    assert first_hashes == second_hashes
    for name in ("assembly.step", "assembly-meta.json", "bill-of-materials.json"):
        assert (first_dir / name).read_bytes() == (second_dir / name).read_bytes(), name


@pytest.mark.parametrize(
    "mutate",
    [
        pytest.param(lambda s: s["components"][8].__setitem__("id", "frame.shell"), id="duplicate-id"),
        pytest.param(lambda s: s["components"][7].__setitem__("subsystem", "frame"), id="missing-subsystem"),
        pytest.param(lambda s: s["components"][0].__setitem__("material_id", "unobtainium"), id="unknown-material"),
        pytest.param(lambda s: s["components"][4]["parameters"].__setitem__("spoke_width_m", 0.2), id="wheel-spoke-too-wide"),
        pytest.param(lambda s: s["components"][5]["parameters"].__setitem__("skin_thickness_m", 0.02), id="wing-skin-too-thick"),
        pytest.param(lambda s: s["components"][1]["parameters"].__setitem__("hole_count", 3), id="plate-three-holes"),
        pytest.param(lambda s: s["components"][0]["parameters"].__setitem__("edge_radius_m", 0.01), id="unknown-parameter"),
        pytest.param(lambda s: s["components"][0].__setitem__("position_m", [float("nan"), 0.0, 0.0]), id="nan-position"),
        pytest.param(lambda s: s["components"][0].__setitem__("notes", "extra"), id="unknown-component-field"),
        pytest.param(lambda s: s["components"][2].__setitem__("parent", "frame.missing"), id="parent-unknown-id"),
        pytest.param(lambda s: s["components"][2].__setitem__("parent", "frame.tube"), id="parent-self"),
        pytest.param(lambda s: s["components"][2].__setitem__("parent", "brakes.mount"), id="parent-cross-subsystem"),
        pytest.param(lambda s: (s["components"][2].__setitem__("parent", "frame.rod"), s["components"][3].__setitem__("parent", "frame.tube")), id="parent-cycle"),
        pytest.param(lambda s: s["components"][2].__setitem__("parent", ""), id="parent-empty"),
        pytest.param(lambda s: s["components"][2].__setitem__("parent", 7), id="parent-not-a-string"),
        pytest.param(lambda s: s.__setitem__("schema", "loop.assembly-spec.v0"), id="wrong-schema"),
        pytest.param(lambda s: s.pop("description"), id="missing-description"),
        pytest.param(lambda s: s.pop("components"), id="missing-components"),
        pytest.param(lambda s: s.__setitem__("mass_budget_kg", 0.0), id="zero-mass-budget"),
    ],
)
def test_invalid_spec_is_rejected_and_stale_outputs_are_removed(tmp_path: Path, mutate) -> None:
    spec = copy.deepcopy(fixture_spec())
    mutate(spec)
    out_dir = tmp_path / "bad"
    out_dir.mkdir()
    for name in ARTIFACTS:
        (out_dir / name).write_text("stale", encoding="utf-8")
    request = write_request(tmp_path / "request.json", spec)
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec", result
    assert result["artifacts"] == []
    for name in ARTIFACTS:
        assert not (out_dir / name).exists(), name


@pytest.mark.parametrize(
    "request_kwargs",
    [
        pytest.param({"schema": "loop.unknown.v1"}, id="wrong-request-schema"),
        pytest.param({"adapter": "assembly_check"}, id="wrong-adapter"),
        pytest.param({"spec": None}, id="missing-assembly-spec"),
    ],
)
def test_malformed_envelope_is_nonzero_and_writes_failed_result(tmp_path: Path, request_kwargs) -> None:
    kwargs = dict(request_kwargs)
    spec = fixture_spec() if "spec" not in kwargs else kwargs.pop("spec")
    request = write_request(tmp_path / "bad-envelope.json", spec, **kwargs)
    out_dir = tmp_path / "out"
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 2
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request", result
    assert result["artifacts"] == []


def test_unknown_input_key_is_a_malformed_request(tmp_path: Path) -> None:
    body = {
        "schema": "loop.adapter-request.v1",
        "request_id": "x",
        "adapter": "assembly_build",
        "input": {"assembly_spec": fixture_spec(), "design_spec": {}},
    }
    request = tmp_path / "request.json"
    request.write_text(json.dumps(body), encoding="utf-8")
    out_dir = tmp_path / "out"
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 2
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["error"]["code"] == "malformed_request"
    assert "unknown" in result["error"]["message"]


def test_rotated_box_uses_rz_ry_rx_order_and_translation(tmp_path: Path) -> None:
    """A 2.0 x 0.2 x 0.4 m box rotated 90 degrees about X then Z.

    Rx(90) swaps Y and Z (Y extent 0.4, Z extent 0.2); Rz(90) then swaps X and Y
    (X extent 0.4, Y extent 2.0, Z extent 0.2). The opposite Euler order would
    give a different box, so this pins the Rz*Ry*Rx contract.
    """
    import cadquery as cq

    # Only this one component is used; validation needs a complete class, so
    # inspect the builder's transform helper directly instead of a full spec.
    sys.path.insert(0, str(HERE))
    import adapter as build_module  # noqa: PLC0415

    box = cq.Solid.makeBox(2000.0, 200.0, 400.0, cq.Vector(-1000.0, -100.0, -200.0))
    moved = build_module._transformed(box, [1.0, 0.0, 0.0], [90.0, 0.0, 90.0])
    bbox = moved.BoundingBox()
    assert bbox.xlen == pytest.approx(400.0, abs=1e-6)
    assert bbox.ylen == pytest.approx(2000.0, abs=1e-6)
    assert bbox.zlen == pytest.approx(200.0, abs=1e-6)
    assert (bbox.xmin + bbox.xmax) / 2.0 == pytest.approx(1000.0, abs=1e-6)


def test_positive_wing_sweep_moves_tip_aft_of_root() -> None:
    """A positive sweep angle must sweep the wing aft, not forward."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("build_adapter_sweep_test", ADAPTER)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    base = {
        "root_chord_m": 0.30, "tip_chord_m": 0.12, "semi_span_m": 0.20,
        "thickness_ratio": 0.12, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": 0.003,
    }
    aft = mod._build_wing_mm({**base, "sweep_deg": 15.0}).BoundingBox()
    fwd = mod._build_wing_mm({**base, "sweep_deg": -15.0}).BoundingBox()
    # Root leading edge is at x = 0. A positive sweep keeps the tip aft of it;
    # a negative sweep moves the tip forward of the root leading edge.
    assert aft.xmin >= -1e-6
    assert fwd.xmin < -1.0
    assert (aft.xmin + aft.xmax) / 2.0 > (fwd.xmin + fwd.xmax) / 2.0
