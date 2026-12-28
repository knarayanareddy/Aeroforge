"""Contract and geometry tests for the assembly_integrity adapter.

The test fixture is built locally with CadQuery in this file. It does not import
the builder adapter. The fixture covers all eight component kinds, a pattern,
and a valid one-root-per-subsystem hierarchy.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ADAPTER = HERE / "adapter.py"
LIBS = Path("/tmp/loop-tools/gate0-env/lib")
ARTIFACTS = {"assembly-integrity.json"}
CHECK_NAMES = {
    "mapped_solids",
    "mass_match",
    "cog_inside_envelope",
    "inertia_positive",
    "hierarchy_valid",
}
sys.path.insert(0, str(HERE))
from spec_contract import K_AIRFOIL, expected_totals, validate_spec  # noqa: E402


def child_env() -> dict[str, str]:
    env = os.environ.copy()
    if LIBS.is_dir():
        current = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = str(LIBS) + ((":" + current) if current else "")
    return env


def fixture_spec() -> dict:
    """A valid 30-instance bicycle-sized fixture with all eight kinds.

    Every subsystem has exactly one root; other components point to that root.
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
            {"id": "frame.tube", "name": "Frame tube", "part_number": "FIX-FRM-002", "subsystem": "frame", "parent": "frame.shell", "kind": "tube", "material_id": "aluminum_6061_t6", "parameters": {"start_m": [0.2, 0.0, 0.2], "end_m": [0.5, 0.0, 0.2], "outer_diameter_m": 0.02, "wall_thickness_m": 0.002}},
            {"id": "frame.rod", "name": "Frame rod", "part_number": "FIX-FRM-003", "subsystem": "frame", "parent": "frame.shell", "kind": "rod", "material_id": "steel_1018_nominal", "parameters": {"start_m": [0.2, 0.1, 0.3], "end_m": [0.5, 0.1, 0.3], "diameter_m": 0.01}},
            {"id": "wheels.wheel", "name": "Wheel", "part_number": "FIX-WHL-001", "subsystem": "wheels", "kind": "wheel", "material_id": "rubber_tire", "parameters": {"outer_diameter_m": 0.66, "width_m": 0.08, "rim_diameter_m": 0.50, "tire_thickness_m": 0.008, "rim_width_m": 0.06, "rim_inner_diameter_m": 0.42, "hub_diameter_m": 0.08, "hub_width_m": 0.05, "spoke_count": 5, "spoke_width_m": 0.012, "spoke_depth_m": 0.04}, "position_m": [0.9, -0.2, 0.34]},
            {"id": "drivetrain.fin", "name": "Aero fin test wing", "part_number": "FIX-DRV-001", "subsystem": "drivetrain", "kind": "wing", "material_id": "carbon_fiber_epoxy", "parameters": {"root_chord_m": 0.2, "tip_chord_m": 0.1, "semi_span_m": 0.15, "thickness_ratio": 0.12, "sweep_deg": 10.0, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": 0.003}, "position_m": [0.2, 0.0, 0.75]},
            {"id": "drivetrain.body", "name": "Fuselage test shell", "part_number": "FIX-DRV-002", "subsystem": "drivetrain", "parent": "drivetrain.fin", "kind": "fuselage", "material_id": "carbon_fiber_epoxy", "parameters": {"length_m": 0.3, "start_width_m": 0.12, "start_height_m": 0.12, "end_width_m": 0.08, "end_height_m": 0.08, "wall_thickness_m": 0.004}, "position_m": [0.3, 0.0, 0.5]},
            {"id": "cockpit.duct", "name": "Nacelle test duct", "part_number": "FIX-CKP-001", "subsystem": "cockpit", "kind": "nacelle", "material_id": "aluminum_6061_t6", "parameters": {"length_m": 0.15, "inlet_diameter_m": 0.12, "outlet_diameter_m": 0.10, "wall_thickness_m": 0.004}, "position_m": [0.7, 0.05, 0.7]},
            {"id": "frame.pins", "name": "Frame pin", "part_number": "FIX-FRM-004", "subsystem": "frame", "parent": "frame.shell", "kind": "box", "material_id": "steel_1018_nominal", "parameters": {"size_m": [0.01, 0.01, 0.01]}, "position_m": [0.05, 0.0, 0.05], "pattern": {"count": 22, "offset_m": [0.005, 0.0, 0.0]}},
        ],
    }


# ---------------------------------------------------------------------------
# Local fixture geometry builder (copied from the public builder geometry
# conventions so this adapter's tests never import assembly_build).
# ---------------------------------------------------------------------------


def _single_solid(shape, label: str):
    solids = shape.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"{label} produced {len(solids)} solids, expected 1")
    solid = solids[0]
    if not solid.isValid():
        raise RuntimeError(f"{label} produced an invalid solid")
    return solid


def _build_plate_mm(p: dict):
    import cadquery as cq

    L, W, T = p["length_m"] * 1000.0, p["width_m"] * 1000.0, p["thickness_m"] * 1000.0
    R, D, E = p["corner_radius_m"] * 1000.0, p["hole_diameter_m"] * 1000.0, p["hole_inset_m"] * 1000.0
    centers = [(E, E), (L - E, E), (L - E, W - E), (E, W - E)]
    body = cq.Workplane("XY").box(L, W, T, centered=(False, False, False))
    if R > 0.0:
        body = body.edges("|Z").fillet(R)
    body = body.faces(">Z").workplane().pushPoints(centers).hole(D)
    return _single_solid(body.val(), "plate")


def _build_wheel_mm(p: dict):
    import cadquery as cq

    D, W, Dr = p["outer_diameter_m"] * 1000.0, p["width_m"] * 1000.0, p["rim_diameter_m"] * 1000.0
    t, rimw = p["tire_thickness_m"] * 1000.0, p["rim_width_m"] * 1000.0
    ri_d, rh_d = p["rim_inner_diameter_m"] * 1000.0, p["hub_diameter_m"] * 1000.0
    hw, n = p["hub_width_m"] * 1000.0, int(p["spoke_count"])
    sw, sd = p["spoke_width_m"] * 1000.0, p["spoke_depth_m"] * 1000.0
    Rm, a, b = (D + Dr) / 4.0, (D - Dr) / 4.0, W / 2.0

    def torus(ra: float, rb: float):
        return (
            cq.Workplane("XY")
            .center(Rm, 0.0)
            .ellipse(ra, rb)
            .revolve(360.0, (-Rm, 0.0, 0.0), (-Rm, 1.0, 0.0))
            .val()
        )

    tire = torus(a, b).cut(torus(a - t, b - t))
    overlap = 0.02
    rim_outer = cq.Solid.makeCylinder(Dr / 2.0 + overlap, rimw, cq.Vector(0, -rimw / 2.0, 0), cq.Vector(0, 1, 0))
    rim_inner = cq.Solid.makeCylinder(ri_d / 2.0, rimw + 0.2, cq.Vector(0, -(rimw + 0.2) / 2.0, 0), cq.Vector(0, 1, 0))
    rim = rim_outer.cut(rim_inner)
    hub = cq.Solid.makeCylinder(rh_d / 2.0, hw, cq.Vector(0, -hw / 2.0, 0), cq.Vector(0, 1, 0))
    fused = tire.fuse(rim).fuse(hub)
    r0, r1 = rh_d / 2.0 - overlap, ri_d / 2.0 + overlap
    spoke0 = cq.Solid.makeBox(r1 - r0, sd, sw, cq.Vector(r0, -sd / 2.0, -sw / 2.0))
    for index in range(n):
        spoke = spoke0.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 360.0 * index / n)
        fused = fused.fuse(spoke)
    return _single_solid(fused, "wheel")


def _airfoil_wire(c_mm: float, tr: float, x_le_mm: float, y_mm: float, z_le_mm: float, segments: int = 24):
    import cadquery as cq

    us = [0.5 * (1.0 - math.cos(math.pi * k / segments)) for k in range(segments + 1)]

    def thickness(u: float) -> float:
        return 5.0 * tr * c_mm * (
            0.2969 * math.sqrt(max(u, 0.0)) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1036 * u ** 4
        )

    upper = [cq.Vector(x_le_mm + u * c_mm, y_mm, z_le_mm + thickness(u)) for u in reversed(us)]
    lower = [cq.Vector(x_le_mm + u * c_mm, y_mm, z_le_mm - thickness(u)) for u in us]
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(upper), cq.Edge.makeSpline(lower)])


def _build_wing_mm(p: dict):
    import cadquery as cq

    cr, ct, span = p["root_chord_m"] * 1000.0, p["tip_chord_m"] * 1000.0, p["semi_span_m"] * 1000.0
    tr = p["thickness_ratio"]
    sweep, dihedral = math.radians(p["sweep_deg"]), math.radians(p["dihedral_deg"])
    side, t = int(p["side"]), p["skin_thickness_m"] * 1000.0
    d = 2.0 * t / tr

    def f3(a: float, b: float) -> float:
        return a * a + a * b + b * b

    def loft(chord_decrement: float, segments: int):
        wires = []
        for s, c in ((0.0, cr), (span, ct)):
            x_le = -math.tan(sweep) * s + chord_decrement / 2.0
            wires.append(_airfoil_wire(c - chord_decrement, tr, x_le, side * s, math.tan(dihedral) * s, segments))
        return cq.Solid.makeLoft(wires, ruled=True)

    outer_expected = K_AIRFOIL * tr * span * f3(cr, ct) / 3.0
    inner_expected = K_AIRFOIL * tr * span * f3(cr - d, ct - d) / 3.0
    shell_expected = outer_expected - inner_expected
    best = None
    for segments in (16, 18, 20, 22, 24, 26, 28, 30, 32, 36):
        candidate = loft(0.0, segments)
        error = abs(float(candidate.Volume()) / outer_expected - 1.0)
        if best is None or error < best[0]:
            best = (error, segments, candidate, float(candidate.Volume()))
        if error < 5e-5:
            break
    assert best is not None
    _, segments, outer, outer_volume = best
    d_eff = d
    inner = outer
    for attempt in range(3):
        inner = loft(d_eff, segments)
        shell_volume = outer_volume - float(inner.Volume())
        if abs(shell_volume / shell_expected - 1.0) < 5e-4 or attempt == 2:
            break
        target_inner = outer_volume - shell_expected
        analytic_inner = K_AIRFOIL * tr * span * f3(cr - d_eff, ct - d_eff) / 3.0
        ratio = float(inner.Volume()) / analytic_inner
        if not (math.isfinite(ratio) and ratio > 0.0) or target_inner <= 0.0:
            break
        q = 3.0 * (target_inner / ratio) / (K_AIRFOIL * tr * span)
        delta = cr - ct
        discriminant = 12.0 * q - 3.0 * delta * delta
        if discriminant <= 0.0:
            break
        a_root = (3.0 * delta + math.sqrt(discriminant)) / 6.0
        if a_root <= 0.0 or a_root - delta <= 0.0:
            break
        candidate_d = cr - a_root
        if not (0.0 < candidate_d <= 0.8 * min(cr, ct)):
            break
        d_eff = candidate_d
    return _single_solid(outer.cut(inner), "wing")


def _ellipse_loft_shell_mm(length: float, w0: float, h0: float, w1: float, h1: float, wall: float):
    import cadquery as cq

    def loft(inner: bool):
        dec = 2.0 * wall if inner else 0.0
        wires = []
        for x, w, h in ((0.0, w0, h0), (length, w1, h1)):
            edge = cq.Edge.makeEllipse(
                (w - dec) / 2.0, (h - dec) / 2.0, cq.Vector(x, 0.0, 0.0), cq.Vector(1.0, 0.0, 0.0), cq.Vector(0.0, 1.0, 0.0)
            )
            wires.append(cq.Wire.assembleEdges([edge]))
        return cq.Solid.makeLoft(wires, ruled=True)

    return loft(False).cut(loft(True))


def _build_local_mm(kind: str, p: dict):
    import cadquery as cq

    if kind == "box":
        x, y, z = (value * 1000.0 for value in p["size_m"])
        return _single_solid(cq.Solid.makeBox(x, y, z, cq.Vector(-x / 2.0, -y / 2.0, -z / 2.0)), "box")
    if kind == "plate":
        return _build_plate_mm(p)
    if kind in ("tube", "rod"):
        start = cq.Vector(*(value * 1000.0 for value in p["start_m"]))
        end = cq.Vector(*(value * 1000.0 for value in p["end_m"]))
        direction = end - start
        length = direction.Length
        unit = direction.multiply(1.0 / length)
        if kind == "rod":
            return _single_solid(cq.Solid.makeCylinder(p["diameter_m"] * 500.0, length, start, unit), "rod")
        ro = p["outer_diameter_m"] * 500.0
        ri = ro - p["wall_thickness_m"] * 1000.0
        eps = 0.02
        outer = cq.Solid.makeCylinder(ro, length, start, unit)
        inner = cq.Solid.makeCylinder(ri, length + 2.0 * eps, start - unit.multiply(eps), unit)
        return _single_solid(outer.cut(inner), "tube")
    if kind == "wheel":
        return _build_wheel_mm(p)
    if kind == "wing":
        return _build_wing_mm(p)
    if kind == "fuselage":
        return _single_solid(
            _ellipse_loft_shell_mm(
                p["length_m"] * 1000.0, p["start_width_m"] * 1000.0, p["start_height_m"] * 1000.0,
                p["end_width_m"] * 1000.0, p["end_height_m"] * 1000.0, p["wall_thickness_m"] * 1000.0,
            ),
            "fuselage",
        )
    if kind == "nacelle":
        return _single_solid(
            _ellipse_loft_shell_mm(
                p["length_m"] * 1000.0, p["inlet_diameter_m"] * 1000.0, p["inlet_diameter_m"] * 1000.0,
                p["outlet_diameter_m"] * 1000.0, p["outlet_diameter_m"] * 1000.0, p["wall_thickness_m"] * 1000.0,
            ),
            "nacelle",
        )
    raise RuntimeError(f"unsupported kind: {kind}")


def _transformed(solid, position_m: list[float], rotation_deg: list[float]):
    import cadquery as cq

    shape = solid
    rx, ry, rz = rotation_deg
    if rx != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), rx)
    if ry != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), ry)
    if rz != 0.0:
        shape = shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), rz)
    if any(value != 0.0 for value in position_m):
        shape = shape.translate(cq.Vector(*(value * 1000.0 for value in position_m)))
    return shape


def build_fixture_step(raw_spec: dict, out_dir: Path) -> None:
    """Build the fixture STEP in spec/pattern order without importing the builder."""
    import cadquery as cq

    spec = validate_spec(copy.deepcopy(raw_spec))
    shapes = []
    cache = {}
    for comp in spec["components"]:
        kind, params = comp["kind"], comp["parameters"]
        key = (kind, json.dumps(params, sort_keys=True, separators=(",", ":")))
        if key not in cache:
            cache[key] = _build_local_mm(kind, params)
        base = cache[key]
        count = int(comp["pattern"]["count"])
        offset = comp["pattern"]["offset_m"]
        for index in range(count):
            shift = [offset[axis] * index for axis in range(3)]
            if kind in ("tube", "rod"):
                inst = base.translate(cq.Vector(*(value * 1000.0 for value in shift))) if any(shift) else base
            else:
                position = [comp["position_m"][axis] + shift[axis] for axis in range(3)]
                inst = _transformed(base, position, comp["rotation_deg"])
            shapes.append(_single_solid(inst, f"{comp['id']}#{index}"))
    out_dir.mkdir(parents=True, exist_ok=True)
    compound = cq.Compound.makeCompound(shapes)
    cq.exporters.export(compound, str(out_dir / "assembly.step"), exportType="STEP")


def write_request(path: Path, spec: object | None, *, adapter: str = "assembly_integrity",
                  schema: str = "loop.adapter-request.v1", request_id: str = "integrity-test") -> Path:
    payload = {} if spec is None else {"assembly_spec": spec}
    path.write_text(
        json.dumps({"schema": schema, "request_id": request_id, "adapter": adapter, "input": payload}),
        encoding="utf-8",
    )
    return path


def run_adapter(request: Path, out_dir: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(ADAPTER), "--request", str(request), "--out", str(out_dir)],
        env=child_env(),
        text=True,
        capture_output=True,
        timeout=240,
    )


def verify_artifact(out_dir: Path, entry: dict) -> None:
    path = out_dir / entry["path"]
    assert path.is_file(), entry
    data = path.read_bytes()
    assert entry["bytes"] == len(data)
    assert entry["sha256"] == hashlib.sha256(data).hexdigest()


@pytest.fixture(scope="session")
def built_step(tmp_path_factory: pytest.TempPathFactory) -> Path:
    root = tmp_path_factory.mktemp("built")
    out_dir = root / "job"
    build_fixture_step(fixture_spec(), out_dir)
    return out_dir / "assembly.step"


def fresh_job(step_path: Path, tmp_path: Path) -> Path:
    out_dir = tmp_path / "job"
    out_dir.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(step_path, out_dir / "assembly.step")
    return out_dir


def run_integrity(out_dir: Path, spec: dict, tmp_path: Path, *, tag: str = "request") -> tuple[dict, dict]:
    request = write_request(tmp_path / f"{tag}.json", spec)
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 0, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    record_path = out_dir / "assembly-integrity.json"
    record = json.loads(record_path.read_text(encoding="utf-8")) if record_path.is_file() else {}
    return result, record


def test_valid_fixture_passes_with_mass_properties_and_hierarchy(tmp_path: Path, built_step: Path) -> None:
    out_dir = fresh_job(built_step, tmp_path)
    spec = fixture_spec()
    result, record = run_integrity(out_dir, spec, tmp_path)

    assert result["schema"] == "loop.adapter-result.v1"
    assert result["adapter"] == "assembly_integrity"
    assert result["request_id"] == "integrity-test"
    assert result["status"] == "passed", result
    assert result["error"] is None
    assert result["engine"]["name"] == "cadquery"
    assert [entry["path"] for entry in result["artifacts"]] == ["assembly-integrity.json"]
    verify_artifact(out_dir, result["artifacts"][0])
    assert {path.name for path in out_dir.iterdir()} == {"assembly.step", "assembly-integrity.json", "result.json"}

    assert record["schema"] == "loop.assembly-integrity.v1"
    assert record["passed"] is True, record
    assert set(record["checks"]) == CHECK_NAMES
    assert all(value is True for value in record["checks"].values())
    assert record["errors"] == []

    totals = expected_totals(validate_spec(copy.deepcopy(spec)))
    expected, measured, hierarchy = record["expected"], record["measured"], record["hierarchy"]
    assert expected["instance_count"] == 30
    assert expected["mass_kg"] == pytest.approx(totals["mass_kg"], rel=1e-9)
    assert expected["one_root_per_subsystem"] is True
    assert measured["solid_count"] == 30
    assert measured["mapped_count"] == 30
    assert measured["mass_kg"] == pytest.approx(totals["mass_kg"], rel=0.005)
    assert 0.0 <= measured["center_of_mass_m"][0] <= 1.8
    assert -0.325 <= measured["center_of_mass_m"][1] <= 0.325
    assert 0.0 <= measured["center_of_mass_m"][2] <= 1.1
    # The large centred seat-foam block dominates, so the CoG sits near the centre.
    assert measured["center_of_mass_m"][0] == pytest.approx(0.9, abs=0.1)
    assert measured["center_of_mass_m"][1] == pytest.approx(0.0, abs=0.05)
    assert measured["center_of_mass_m"][2] == pytest.approx(0.55, abs=0.1)
    assert all(value >= 0.0 for value in measured["envelope_margins_m"].values())

    inertia = measured["inertia_kg_m2"]
    assert len(inertia) == 3 and all(len(row) == 3 for row in inertia)
    for row in range(3):
        for col in range(3):
            assert inertia[row][col] == pytest.approx(inertia[col][row], rel=1e-9, abs=1e-9)
    principal = measured["principal_moments_kg_m2"]
    assert len(principal) == 3
    assert all(math.isfinite(value) and value > 0.0 for value in principal)
    assert principal == sorted(principal)

    assert hierarchy["roots"] == ["brakes.mount", "cockpit.duct", "drivetrain.fin", "frame.shell", "wheels.wheel"]
    assert hierarchy["parent_links"] == 4
    assert hierarchy["max_depth"] == 1
    assert hierarchy["roots_per_subsystem"] == {
        "brakes": "brakes.mount",
        "cockpit": "cockpit.duct",
        "drivetrain": "drivetrain.fin",
        "frame": "frame.shell",
        "wheels": "wheels.wheel",
    }


def test_artifact_is_deterministic_and_does_not_need_build_metadata(tmp_path: Path, built_step: Path) -> None:
    spec = fixture_spec()
    hashes = []
    for name in ("first", "second"):
        dir_path = tmp_path / name
        out_dir = fresh_job(built_step, dir_path)
        result, _record = run_integrity(out_dir, spec, tmp_path, tag=name)
        assert result["status"] == "passed"
        hashes.append(result["artifacts"][0]["sha256"])
    assert hashes[0] == hashes[1]


def test_missing_step_reports_failed_record(tmp_path: Path) -> None:
    out_dir = tmp_path / "job"
    out_dir.mkdir()
    result, record = run_integrity(out_dir, fixture_spec(), tmp_path)
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_integrity_failed"
    assert [entry["path"] for entry in result["artifacts"]] == ["assembly-integrity.json"]
    verify_artifact(out_dir, result["artifacts"][0])
    assert record["passed"] is False
    assert record["checks"]["hierarchy_valid"] is True
    assert record["checks"]["mapped_solids"] is False
    assert record["checks"]["mass_match"] is False
    assert any("assembly.step is missing" in error for error in record["errors"])


def test_corrupt_step_reports_failed_record(tmp_path: Path) -> None:
    out_dir = tmp_path / "job"
    out_dir.mkdir()
    (out_dir / "assembly.step").write_text("not a STEP file\n", encoding="utf-8")
    result, record = run_integrity(out_dir, fixture_spec(), tmp_path)
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_integrity_failed"
    verify_artifact(out_dir, result["artifacts"][0])
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    assert any("STEP import failed" in error for error in record["errors"])


def test_wrong_step_volume_mapping_fails(tmp_path: Path, built_step: Path) -> None:
    out_dir = fresh_job(built_step, tmp_path)
    spec = fixture_spec()
    # Change only the spec; keep the original STEP. Instance 0 is frame.shell.
    spec["components"][0]["parameters"]["size_m"][2] = 1.0
    result, record = run_integrity(out_dir, spec, tmp_path)
    assert result["status"] == "failed"
    assert result["error"]["code"] == "assembly_integrity_failed"
    assert record["passed"] is False
    assert record["checks"]["mapped_solids"] is False
    # The mismatched solid is excluded from the mass sum, so mass_match also fails closed.
    assert record["checks"]["mass_match"] is False
    assert record["measured"]["solid_count"] == 30
    assert record["measured"]["mapped_count"] == 29
    assert any("volume" in error and "frame.shell#0" in error for error in record["errors"])


def test_missing_or_extra_solids_fail_mapping(tmp_path: Path, built_step: Path) -> None:
    out_dir = fresh_job(built_step, tmp_path)
    import cadquery as cq

    workplane = cq.importers.importStep(str(built_step))
    solids = workplane.solids().vals()
    # Drop the final pin solid, then export a smaller compound.
    cq.exporters.export(cq.Compound.makeCompound(solids[:-1]), str(out_dir / "assembly.step"), exportType="STEP")
    result, record = run_integrity(out_dir, fixture_spec(), tmp_path)
    assert result["status"] == "failed"
    assert record["checks"]["mapped_solids"] is False
    assert record["measured"]["solid_count"] == 29
    assert any("solid count mismatch" in error for error in record["errors"])


def test_structural_hierarchy_failures_are_caught(tmp_path: Path, built_step: Path) -> None:
    # No parents: structural spec is valid, but every subsystem has many roots.
    out_dir = fresh_job(built_step, tmp_path / "no-roots")
    spec = fixture_spec()
    for comp in spec["components"]:
        comp.pop("parent", None)
    result, record = run_integrity(out_dir, spec, tmp_path, tag="no-roots")
    assert result["status"] == "failed"
    assert record["checks"]["hierarchy_valid"] is False
    assert record["checks"]["mapped_solids"] is True
    assert record["hierarchy"]["parent_links"] == 0
    assert record["hierarchy"]["max_depth"] == 0
    assert any("roots_per_subsystem" in error or "one root per subsystem" in error for error in record["errors"])

    # Duplicate root in one subsystem: frame.tube has no parent.
    out_dir = fresh_job(built_step, tmp_path / "duplicate-root")
    spec = fixture_spec()
    next(comp for comp in spec["components"] if comp["id"] == "frame.tube").pop("parent")
    result, record = run_integrity(out_dir, spec, tmp_path, tag="duplicate-root")
    assert result["status"] == "failed"
    assert record["checks"]["hierarchy_valid"] is False
    assert record["hierarchy"]["roots_per_subsystem"]["frame"].startswith("MULTIPLE:")
    assert any("one root per subsystem" in error for error in record["errors"])


@pytest.mark.parametrize(
    ("mutate", "needle"),
    [
        (lambda s: next(c for c in s["components"] if c["id"] == "frame.tube").__setitem__("parent", "brakes.mount"), "different subsystem"),
        (
            lambda s: (
                next(c for c in s["components"] if c["id"] == "frame.tube").__setitem__("parent", "frame.rod"),
                next(c for c in s["components"] if c["id"] == "frame.rod").__setitem__("parent", "frame.tube"),
            ),
            "cycle",
        ),
        (lambda s: next(c for c in s["components"] if c["id"] == "frame.tube").__setitem__("parent", "frame.tube"), "own parent"),
        (lambda s: next(c for c in s["components"] if c["id"] == "frame.tube").__setitem__("parent", "missing.component"), "does not exist"),
        (lambda s: next(c for c in s["components"] if c["id"] == "frame.tube").__setitem__("parent", ""), "non-empty"),
    ],
)
def test_invalid_parent_links_are_rejected_as_invalid_spec(tmp_path: Path, built_step: Path, mutate, needle: str) -> None:
    out_dir = fresh_job(built_step, tmp_path)
    spec = fixture_spec()
    mutate(spec)
    result, _record = run_integrity(out_dir, spec, tmp_path)
    assert result["status"] == "failed"
    assert result["error"]["code"] == "invalid_assembly_spec"
    assert needle in result["error"]["message"]
    assert result["artifacts"] == []
    assert not (out_dir / "assembly-integrity.json").exists()


@pytest.mark.parametrize(
    ("adapter", "schema", "spec", "request_id", "needle"),
    [
        ("assembly_check", "loop.adapter-request.v1", fixture_spec(), "r1", "adapter"),
        ("assembly_integrity", "loop.adapter-request.v1", fixture_spec(), "", "request_id"),
        ("assembly_integrity", "loop.adapter-request.v1", None, "r1", "assembly_spec"),
    ],
)
def test_malformed_request_exits_2(tmp_path: Path, built_step: Path, adapter: str, schema: str, spec, request_id: str, needle: str) -> None:
    out_dir = fresh_job(built_step, tmp_path)
    request = write_request(tmp_path / "bad.json", spec, adapter=adapter, schema=schema, request_id=request_id)
    proc = run_adapter(request, out_dir)
    assert proc.returncode == 2, proc.stderr
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "failed"
    assert result["error"]["code"] == "malformed_request"
    assert needle in result["error"]["message"]
    assert not (out_dir / "assembly-integrity.json").exists()
