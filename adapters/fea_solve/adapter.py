#!/usr/bin/env python3
"""Real 3-D linear-elastic FEA adapter: Gmsh C3D10 mesh -> CalculiX solve.

Reads <out>/model.step and <out>/geometry-qa.json, writes <out>/fea-result.json
and <out>/result.json. All public JSON values use SI units. Mesh and CalculiX
deck use mm, N, MPa, and tonne/mm^3.

The solver is run as a separate process. This adapter never approves a design
against the loop limits; it only reports solved and finite results. The Rust
control layer applies safety-factor, deflection, and mesh-convergence limits.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

ADAPTER = "fea_solve"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
FEA_RESULT_SCHEMA = "loop.fea-result.v1"
QA_SCHEMA = "loop.geometry-qa.v1"

MATERIAL_ID = "steel_1018_nominal"
E_MODULUS_MPA = 205_000.0
POISSON = 0.29
DENSITY_TONNE_MM3 = 7.85e-9
YIELD_MPA = 370.0

DEFAULT_GMSH = "/tmp/loop-tools/gate0-env/bin/gmsh"
DEFAULT_CCX = "/tmp/loop-tools/gate0-env/bin/ccx"
DEFAULT_LIB_DIR = "/tmp/loop-tools/gate0-env/lib"

PLATE_PARAMETERS = (
    "length_m",
    "width_m",
    "thickness_m",
    "corner_radius_m",
    "hole_diameter_m",
    "hole_inset_m",
    "hole_count",
)


class AdapterError(Exception):
    """Fail-closed adapter error with a stable code."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


def _is_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _require_keys(obj: Any, required: tuple[str, ...], label: str) -> None:
    if not isinstance(obj, dict):
        raise AdapterError("invalid_request", f"{label} must be a JSON object")
    missing = [key for key in required if key not in obj]
    if missing:
        raise AdapterError("invalid_request", f"{label} is missing: {', '.join(missing)}")


def _validate_design_spec(spec: Any) -> dict[str, float]:
    _require_keys(spec, ("schema", "family", "material_id", "parameters"), "design_spec")
    if spec["schema"] != "loop.design-spec.v1":
        raise AdapterError("invalid_request", "design_spec.schema must be loop.design-spec.v1")
    if spec["family"] != "mounting_plate":
        raise AdapterError("unsupported_family", "only family=mounting_plate is supported")
    if spec["material_id"] != MATERIAL_ID:
        raise AdapterError("unsupported_material", f"material_id must be {MATERIAL_ID}")
    params = spec["parameters"]
    if not isinstance(params, dict):
        raise AdapterError("invalid_request", "design_spec.parameters must be an object")
    missing = [key for key in PLATE_PARAMETERS if key not in params]
    if missing:
        raise AdapterError("invalid_request", f"design_spec.parameters is missing: {', '.join(missing)}")
    extra = sorted(set(params) - set(PLATE_PARAMETERS))
    if extra:
        raise AdapterError("invalid_request", f"design_spec.parameters has unknown keys: {', '.join(extra)}")
    for key in PLATE_PARAMETERS:
        if key == "hole_count":
            continue
        if not _is_number(params[key]):
            raise AdapterError("invalid_request", f"parameters.{key} must be a finite number")
    count = params["hole_count"]
    if isinstance(count, bool) or not isinstance(count, (int, float)) or float(count) != 4.0:
        raise AdapterError("invalid_request", "parameters.hole_count must be exactly 4")

    length_m = float(params["length_m"])
    width_m = float(params["width_m"])
    thickness_m = float(params["thickness_m"])
    radius_m = float(params["corner_radius_m"])
    hole_m = float(params["hole_diameter_m"])
    inset_m = float(params["hole_inset_m"])
    if length_m <= 0 or width_m <= 0 or thickness_m <= 0 or hole_m <= 0:
        raise AdapterError("invalid_request", "plate length, width, thickness, and hole diameter must be positive")
    if radius_m < 0:
        raise AdapterError("invalid_request", "corner radius must not be negative")
    minimum = 0.001  # 1 mm minimum wall, in metres
    checks = [
        (radius_m <= min(length_m, width_m) / 2.0, "corner radius must fit inside the plate"),
        (inset_m > hole_m / 2.0, "hole inset must place the hole inside the plate"),
        (length_m - 2.0 * inset_m > hole_m, "holes overlap across the plate length"),
        (width_m - 2.0 * inset_m > hole_m, "holes overlap across the plate width"),
        (inset_m - hole_m / 2.0 >= minimum, "hole wall at the edge is below 1 mm"),
        (length_m - 2.0 * inset_m - hole_m >= minimum, "wall between lengthwise holes is below 1 mm"),
        (width_m - 2.0 * inset_m - hole_m >= minimum, "wall between widthwise holes is below 1 mm"),
        (inset_m - hole_m / 2.0 - radius_m >= minimum, "hole and corner fillet clearance is below 1 mm"),
    ]
    for ok, message in checks:
        if not ok:
            raise AdapterError("invalid_request", message)
    return {
        "length_mm": length_m * 1000.0,
        "width_mm": width_m * 1000.0,
        "thickness_mm": thickness_m * 1000.0,
        "corner_radius_mm": radius_m * 1000.0,
        "hole_diameter_mm": hole_m * 1000.0,
        "hole_inset_mm": inset_m * 1000.0,
        "hole_count": 4,
    }


def _validate_analysis_spec(spec: Any) -> list[float]:
    _require_keys(spec, ("schema", "fixed_face", "force_vector_n"), "analysis_spec")
    if spec["schema"] != "loop.analysis-spec.v1":
        raise AdapterError("invalid_request", "analysis_spec.schema must be loop.analysis-spec.v1")
    if spec["fixed_face"] != "x_min":
        raise AdapterError("unsupported_support", "only fixed_face=x_min is supported")
    if "load_case" in spec and (not isinstance(spec["load_case"], str) or not spec["load_case"]):
        raise AdapterError("invalid_request", "analysis_spec.load_case must be a non-empty string")
    force = spec["force_vector_n"]
    if not isinstance(force, list) or len(force) != 3 or not all(_is_number(v) for v in force):
        raise AdapterError("invalid_request", "analysis_spec.force_vector_n must be three finite numbers")
    vector = [float(v) for v in force]
    if math.sqrt(sum(v * v for v in vector)) <= 0.0:
        raise AdapterError("invalid_request", "analysis_spec.force_vector_n must not be zero")
    return vector


def _validate_qa(out_dir: Path, plate: dict[str, float]) -> None:
    qa_path = out_dir / "geometry-qa.json"
    if not qa_path.is_file():
        raise AdapterError("missing_geometry_qa", "geometry-qa.json is missing from the job directory")
    try:
        qa = json.loads(qa_path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise AdapterError("invalid_geometry_qa", f"cannot parse geometry-qa.json: {exc}") from exc
    _require_keys(qa, ("schema", "passed"), "geometry-qa.json")
    if qa["schema"] != QA_SCHEMA:
        raise AdapterError("invalid_geometry_qa", f"geometry-qa.json schema must be {QA_SCHEMA}")
    if qa["passed"] is not True:
        raise AdapterError("geometry_qa_failed", "geometry QA did not pass; refusing to run FEA")
    checks = qa.get("checks")
    if isinstance(checks, dict):
        failed = sorted(key for key, value in checks.items() if value is not True)
        if failed:
            raise AdapterError("geometry_qa_failed", f"geometry QA checks failed: {', '.join(failed)}")
    errors = qa.get("errors")
    if errors:
        raise AdapterError("geometry_qa_failed", "geometry QA contains errors")
    measured = qa.get("measured")
    if isinstance(measured, dict) and isinstance(measured.get("bounds_mm"), dict):
        bounds = measured["bounds_mm"]
        expected = {
            "x": [0.0, plate["length_mm"]],
            "y": [0.0, plate["width_mm"]],
            "z": [0.0, plate["thickness_mm"]],
        }
        for axis, want in expected.items():
            got = bounds.get(axis)
            if (
                not isinstance(got, list)
                or len(got) != 2
                or not all(_is_number(v) for v in got)
                or abs(float(got[0]) - want[0]) > 0.25
                or abs(float(got[1]) - want[1]) > 0.25
            ):
                raise AdapterError(
                    "geometry_qa_mismatch",
                    f"geometry QA bounds.{axis} does not match the design spec",
                )


def _tool_paths() -> tuple[str, str, dict[str, str]]:
    gmsh = os.environ.get("LOOP_GMSH_BIN", DEFAULT_GMSH)
    ccx = os.environ.get("LOOP_CCX_BIN", DEFAULT_CCX)
    if not Path(gmsh).is_file():
        raise AdapterError("solver_missing", f"gmsh binary not found: {gmsh}")
    if not Path(ccx).is_file():
        raise AdapterError("solver_missing", f"ccx binary not found: {ccx}")
    env = dict(os.environ)
    lib_dir = os.environ.get("LOOP_FEA_LIB_DIR", DEFAULT_LIB_DIR)
    if Path(lib_dir).is_dir():
        existing = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = lib_dir + (":" + existing if existing else "")
    return gmsh, ccx, env


def _run_command(cmd: list[str], *, cwd: Path, env: dict[str, str], timeout: float) -> subprocess.CompletedProcess[str]:
    try:
        return subprocess.run(
            cmd,
            cwd=str(cwd),
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise AdapterError("solver_timeout", f"command timed out after {timeout:g} s: {Path(cmd[0]).name}") from exc


def _version_of(command: str, env: dict[str, str]) -> str:
    try:
        result = subprocess.run(
            [command, "--version"] if command.endswith("gmsh") else [command, "-v"],
            capture_output=True,
            text=True,
            env=env,
            timeout=15,
            check=False,
        )
    except Exception:  # noqa: BLE001
        return "unknown"
    text = (result.stdout or "") + "\n" + (result.stderr or "")
    match = re.search(r"Version\s+([0-9]+(?:\.[0-9]+)*)", text)
    if match:
        return match.group(1)
    match = re.search(r"([0-9]+\.[0-9]+(?:\.[0-9]+)*)", text)
    return match.group(1) if match else "unknown"


def _mesh_targets(plate: dict[str, float], level: str) -> tuple[float, float]:
    """Choose global mesh sizes in mm.

    Coarse is about 0.75 * thickness, clamped to 4.0..8.0 mm. Fine is 0.78 of
    coarse, clamped to 3.0..6.0 mm. This keeps the reference 120x80x6 plate at
    4.5 / 3.5 mm and limits very large plates to a practical solve size.
    """
    coarse = max(4.0, min(8.0, 0.75 * plate["thickness_mm"]))
    fine = max(3.0, min(6.0, 0.78 * coarse))
    return (coarse, coarse) if level == "coarse" else (fine, coarse)


def _parse_msh2(path: Path) -> tuple[dict[int, tuple[float, float, float]], list[tuple[int, list[int]]]]:
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    try:
        node_start = lines.index("$Nodes")
        element_start = lines.index("$Elements")
    except ValueError as exc:
        raise AdapterError("mesh_invalid", "Gmsh MSH file is missing $Nodes or $Elements") from exc
    node_count = int(lines[node_start + 1])
    nodes: dict[int, tuple[float, float, float]] = {}
    for line in lines[node_start + 2 : node_start + 2 + node_count]:
        parts = line.split()
        if len(parts) < 4:
            raise AdapterError("mesh_invalid", "malformed node line in Gmsh mesh")
        nodes[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
    element_count = int(lines[element_start + 1])
    tets: list[tuple[int, list[int]]] = []
    for line in lines[element_start + 2 : element_start + 2 + element_count]:
        parts = line.split()
        if len(parts) < 4:
            continue
        element_type = int(parts[1])
        if element_type != 11:  # 10-node tetrahedron (C3D10)
            continue
        tag_count = int(parts[2])
        node_ids = [int(v) for v in parts[3 + tag_count :]]
        if len(node_ids) != 10:
            raise AdapterError("mesh_invalid", "C3D10 element does not have 10 nodes")
        # Gmsh type 11 ordering becomes Abaqus/CalculiX C3D10 ordering by
        # swapping the last two mid-side nodes (verified against Gmsh's INP writer).
        node_ids = node_ids[:8] + [node_ids[9], node_ids[8]]
        tets.append((int(parts[0]), node_ids))
    if not nodes or not tets:
        raise AdapterError("mesh_invalid", "Gmsh mesh has no C3D10 volume elements")
    missing = {nid for _, ns in tets for nid in ns if nid not in nodes}
    if missing:
        raise AdapterError("mesh_invalid", "C3D10 element references an unknown node")
    return nodes, tets


def _mesh_plate(
    step_path: Path,
    workdir: Path,
    plate: dict[str, float],
    target_mm: float,
    gmsh: str,
    env: dict[str, str],
) -> tuple[dict[int, tuple[float, float, float]], list[tuple[int, list[int]]]]:
    geo_path = workdir / "mesh.geo"
    msh_path = workdir / "mesh.msh"
    geo_path.write_text(
        "\n".join(
            [
                'SetFactory("OpenCASCADE");',
                f'Merge "{step_path.as_posix()}";',
                f"Mesh.CharacteristicLengthMin = {target_mm * 0.45:.9g};",
                f"Mesh.CharacteristicLengthMax = {target_mm:.9g};",
                "Mesh.ElementOrder = 2;",
                "Mesh.SecondOrderIncomplete = 0;",
                "Mesh.MshFileVersion = 2.2;",
                "Mesh.SaveAll = 1;",
                "Mesh.Algorithm3D = 1;",
                # Curved C3D10 tets near holes/fillets can invert on some mesh
                # sizes. High-order optimisation repaired every such mesh in
                # the robustness tests (for example plate-06 at 8 mm).
                "Mesh.HighOrderOptimize = 2;",
                "Mesh 3;",
                "",
            ]
        ),
        encoding="utf-8",
    )
    result = _run_command(
        [gmsh, "-3", str(geo_path), "-o", str(msh_path), "-format", "msh2", "-v", "2"],
        cwd=workdir,
        env=env,
        timeout=180.0,
    )
    if result.returncode != 0 or not msh_path.is_file() or msh_path.stat().st_size == 0:
        tail = (result.stdout or "")[-600:] + "\n" + (result.stderr or "")[-300:]
        raise AdapterError("mesh_failed", f"Gmsh failed (exit {result.returncode}): {tail.strip()[-700:]}")
    return _parse_msh2(msh_path)


def _check_mesh_bounds(nodes: dict[int, tuple[float, float, float]], plate: dict[str, float]) -> None:
    xs = [p[0] for p in nodes.values()]
    ys = [p[1] for p in nodes.values()]
    zs = [p[2] for p in nodes.values()]
    expected = (
        (min(xs), 0.0, "x min"),
        (max(xs), plate["length_mm"], "x max"),
        (min(ys), 0.0, "y min"),
        (max(ys), plate["width_mm"], "y max"),
        (min(zs), 0.0, "z min"),
        (max(zs), plate["thickness_mm"], "z max"),
    )
    tol = max(0.05, 1e-3 * max(plate["length_mm"], plate["width_mm"], plate["thickness_mm"]))
    for actual, want, label in expected:
        if abs(actual - want) > tol:
            raise AdapterError(
                "geometry_mismatch",
                f"STEP mesh bounds do not match design spec: {label}={actual:.4f} mm, expected {want:.4f} mm",
            )


def _write_deck(
    deck_path: Path,
    nodes: dict[int, tuple[float, float, float]],
    tets: list[tuple[int, list[int]]],
    fixed_ids: list[int],
    load_ids: list[int],
    force: list[float],
) -> None:
    total_force = math.sqrt(sum(v * v for v in force))
    unit = [v / total_force for v in force]
    per_node = [unit[axis] * total_force / len(load_ids) for axis in range(3)]
    with deck_path.open("w", encoding="utf-8") as f:
        f.write("*HEADING\n")
        f.write("loop-engine mounting_plate linear static FEA\n")
        f.write("*NODE\n")
        for nid in sorted(nodes):
            x, y, z = nodes[nid]
            f.write(f"{nid}, {x:.12g}, {y:.12g}, {z:.12g}\n")
        f.write("*ELEMENT, TYPE=C3D10, ELSET=EALL\n")
        for eid, ns in sorted(tets, key=lambda item: item[0]):
            f.write(f"{eid}, " + ", ".join(str(n) for n in ns) + "\n")

        def write_nset(name: str, ids: list[int]) -> None:
            f.write(f"*NSET, NSET={name}\n")
            for start in range(0, len(ids), 16):
                f.write(", ".join(str(n) for n in ids[start : start + 16]) + "\n")

        write_nset("FIXED", sorted(fixed_ids))
        write_nset("LOAD", sorted(load_ids))
        f.write("*MATERIAL, NAME=STEEL_1018\n")
        f.write("*ELASTIC\n")
        f.write(f"{E_MODULUS_MPA:.9g}, {POISSON:.9g}\n")
        f.write("*DENSITY\n")
        f.write(f"{DENSITY_TONNE_MM3:.9g}\n")
        f.write("*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL_1018\n")
        f.write("*BOUNDARY\n")
        f.write("FIXED, 1, 3, 0.0\n")
        f.write("*STEP, NLGEOM=NO\n")
        f.write("*STATIC\n")
        f.write("*CLOAD\n")
        for nid in sorted(load_ids):
            f.write(f"{nid}, 1, {per_node[0]:.12g}\n")
            f.write(f"{nid}, 2, {per_node[1]:.12g}\n")
            f.write(f"{nid}, 3, {per_node[2]:.12g}\n")
        f.write("*NODE PRINT, NSET=LOAD\n")
        f.write("U\n")
        f.write("*NODE PRINT, NSET=FIXED, TOTALS=YES\n")
        f.write("RF\n")
        f.write("*EL PRINT, ELSET=EALL\n")
        f.write("S\n")
        f.write("*END STEP\n")


def _numeric_rows(lines: list[str], header_index: int, columns: int) -> list[list[float]]:
    rows: list[list[float]] = []
    for line in lines[header_index + 1 :]:
        parts = line.split()
        if not parts:
            continue
        if len(parts) != columns:
            break
        try:
            rows.append([float(value) for value in parts])
        except ValueError:
            break
    return rows


def _parse_dat(
    dat_path: Path,
    load_ids: list[int],
    force: list[float],
) -> dict[str, Any]:
    lines = dat_path.read_text(encoding="utf-8", errors="replace").splitlines()
    disp_headers = [i for i, line in enumerate(lines) if line.startswith(" displacements ")]
    stress_headers = [i for i, line in enumerate(lines) if line.startswith(" stresses ")]
    total_headers = [i for i, line in enumerate(lines) if line.startswith(" total force ")]
    if not disp_headers or not stress_headers or not total_headers:
        raise AdapterError(
            "parse_failed",
            "CalculiX .dat is missing displacements, stresses, or reaction totals",
        )
    disp = _numeric_rows(lines, disp_headers[0], 4)
    if not disp:
        raise AdapterError("parse_failed", "CalculiX .dat has no displacement rows")
    disp_map = {int(row[0]): row[1:] for row in disp}
    missing_load = [nid for nid in load_ids if nid not in disp_map]
    if missing_load:
        raise AdapterError("parse_failed", "loaded nodes are missing from displacement output")
    magnitude = math.sqrt(sum(v * v for v in force))
    unit = [v / magnitude for v in force]
    projections = [
        sum(disp_map[nid][axis] * unit[axis] for axis in range(3))
        for nid in load_ids
    ]
    tip_mm = max(projections)
    if not math.isfinite(tip_mm) or tip_mm <= 0.0:
        raise AdapterError("parse_failed", f"non-positive or non-finite tip deflection: {tip_mm}")

    stress = _numeric_rows(lines, stress_headers[0], 8)
    if not stress:
        raise AdapterError("parse_failed", "CalculiX .dat has no stress rows")
    max_vm_mpa = 0.0
    for row in stress:
        sxx, syy, szz, sxy, sxz, syz = row[2:8]
        vm = math.sqrt(
            0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
            + 3.0 * (sxy ** 2 + sxz ** 2 + syz ** 2)
        )
        if not math.isfinite(vm):
            raise AdapterError("parse_failed", "CalculiX produced a non-finite stress")
        max_vm_mpa = max(max_vm_mpa, vm)
    if max_vm_mpa <= 0.0:
        raise AdapterError("parse_failed", "CalculiX produced zero peak von Mises stress")

    # `TOTALS=YES` prints a "total force" header followed by one blank line and
    # one row with the summed reaction force components for the FIXED node set.
    reaction: list[float] | None = None
    for header in total_headers:
        for line in lines[header + 1 :]:
            parts = line.split()
            if not parts:
                continue
            if len(parts) == 3:
                try:
                    reaction = [float(v) for v in parts]
                except ValueError:
                    reaction = None
            break
        if reaction is not None:
            break
    if reaction is None or not all(math.isfinite(v) for v in reaction):
        raise AdapterError("parse_failed", "CalculiX did not report a finite total reaction force")
    return {
        "tip_mm": tip_mm,
        "max_vm_mpa": max_vm_mpa,
        "safety_factor": YIELD_MPA / max_vm_mpa,
        "reaction": reaction,
    }


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _artifact(path: Path, out_dir: Path, media_type: str) -> dict[str, Any]:
    return {
        "path": path.relative_to(out_dir).as_posix(),
        "media_type": media_type,
        "bytes": path.stat().st_size,
        "sha256": _sha256(path),
    }


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")


def _write_failure(out_dir: Path, request_id: str, error: AdapterError) -> None:
    result = {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": {"name": "calculix", "version": "unknown"},
        "summary": {},
        "artifacts": [],
        "error": {"code": error.code, "message": error.message},
    }
    _write_json(out_dir / "result.json", result)


def run(request_path: Path, out_dir: Path) -> int:
    out_dir = out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    request_id = "unknown"
    try:
        try:
            request = json.loads(request_path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            raise AdapterError("invalid_request", f"cannot parse request JSON: {exc}") from exc
        if isinstance(request, dict) and isinstance(request.get("request_id"), str):
            request_id = request["request_id"]
        _require_keys(request, ("schema", "request_id", "adapter", "input"), "request")
        if request["schema"] != REQUEST_SCHEMA:
            raise AdapterError("invalid_request", f"request.schema must be {REQUEST_SCHEMA}")
        if request["adapter"] != ADAPTER:
            raise AdapterError("invalid_request", f"request.adapter must be {ADAPTER}")
        if not isinstance(request["request_id"], str) or not request["request_id"]:
            raise AdapterError("invalid_request", "request.request_id must be a non-empty string")
        inputs = request["input"]
        if not isinstance(inputs, dict):
            raise AdapterError("invalid_request", "request.input must be an object")
        _require_keys(inputs, ("design_spec", "analysis_spec", "mesh_level"), "request.input")
        level = inputs["mesh_level"]
        if level not in ("coarse", "fine"):
            raise AdapterError("invalid_request", "input.mesh_level must be coarse or fine")
        plate = _validate_design_spec(inputs["design_spec"])
        force = _validate_analysis_spec(inputs["analysis_spec"])
        _validate_qa(out_dir, plate)
        step_path = out_dir / "model.step"
        if not step_path.is_file() or step_path.stat().st_size == 0:
            raise AdapterError("missing_model", "model.step is missing from the job directory")
        try:
            header = step_path.read_bytes()[:64]
        except Exception as exc:  # noqa: BLE001
            raise AdapterError("missing_model", f"cannot read model.step: {exc}") from exc
        if b"ISO-10303-21" not in header:
            raise AdapterError("invalid_model", "model.step does not have an ISO-10303-21 header")

        gmsh, ccx, env = _tool_paths()
        gmsh_version = _version_of(gmsh, env)
        ccx_version = _version_of(ccx, env)
        target_mm, coarse_mm = _mesh_targets(plate, level)
        started = time.monotonic()
        with tempfile.TemporaryDirectory(prefix=".fea-", dir=str(out_dir)) as tmp:
            workdir = Path(tmp)
            nodes, tets = _mesh_plate(step_path, workdir, plate, target_mm, gmsh, env)
            _check_mesh_bounds(nodes, plate)
            xs = [p[0] for p in nodes.values()]
            ys = [p[1] for p in nodes.values()]
            xmin, xmax = min(xs), max(xs)
            ymin, ymax = min(ys), max(ys)
            face_tol = max(1e-4, 1e-4 * max(plate["length_mm"], plate["width_mm"]))
            fixed_ids = [nid for nid, (x, _, _) in nodes.items() if x <= xmin + face_tol]
            load_band = min(0.10 * (ymax - ymin), 10.0)
            load_ids = [
                nid
                for nid, (x, y, _) in nodes.items()
                if x >= xmax - face_tol and abs(y - 0.5 * (ymin + ymax)) <= load_band + face_tol
            ]
            if not fixed_ids:
                raise AdapterError("mesh_invalid", "no nodes were found on the fixed face x=min")
            if not load_ids:
                raise AdapterError("mesh_invalid", "no nodes were found near the load point at x=max")
            deck_path = workdir / "fea.inp"
            _write_deck(deck_path, nodes, tets, fixed_ids, load_ids, force)
            solved = _run_command(
                [ccx, "-i", "fea"],
                cwd=workdir,
                env=env,
                timeout=240.0,
            )
            dat_path = workdir / "fea.dat"
            if solved.returncode != 0 or not dat_path.is_file() or dat_path.stat().st_size == 0:
                tail = (solved.stdout or "")[-700:] + "\n" + (solved.stderr or "")[-300:]
                raise AdapterError("solver_failed", f"CalculiX failed (exit {solved.returncode}): {tail.strip()[-900:]}")
            if "Job finished" not in (solved.stdout or ""):
                raise AdapterError("solver_failed", "CalculiX did not report 'Job finished'")
            parsed = _parse_dat(dat_path, load_ids, force)
            elapsed = time.monotonic() - started

        applied_n = math.sqrt(sum(v * v for v in force))
        reaction_n = math.sqrt(sum(v * v for v in parsed["reaction"]))
        balance_pct = abs(reaction_n - applied_n) / applied_n * 100.0
        max_stress_pa = parsed["max_vm_mpa"] * 1.0e6
        max_deflection_m = parsed["tip_mm"] / 1000.0
        fea_result = {
            "schema": FEA_RESULT_SCHEMA,
            "solver": "calculix",
            "solver_version": ccx_version,
            "mesh_level": level,
            "status": "solved",
            "converged": True,
            "max_von_mises_pa": max_stress_pa,
            "max_deflection_m": max_deflection_m,
            "safety_factor": parsed["safety_factor"],
            "applied_force_n": applied_n,
            "reaction_force_n": reaction_n,
            "reaction_balance_error_pct": balance_pct,
            "mesh": {
                "nodes": len(nodes),
                "elements": len(tets),
                "element_type": "C3D10",
                "target_size_mm": target_mm,
            },
            "warnings": [
                "Linear static small-strain screening only; peak stress is the maximum integration-point von Mises value and includes clamp-edge concentration.",
                "Fixed support: all nodes on x=min. Load: total force vector distributed equally over nodes on x=max within a "
                f"{load_band:.2f} mm band around mid-width; measured deflection is the maximum projection along the force at those nodes.",
                "Coarse reference target size for this plate was "
                f"{coarse_mm:.3f} mm; this request used the {level} target of {target_mm:.3f} mm.",
            ],
        }
        fea_path = out_dir / "fea-result.json"
        _write_json(fea_path, fea_result)
        result = {
            "schema": RESULT_SCHEMA,
            "request_id": request_id,
            "adapter": ADAPTER,
            "status": "passed",
            "engine": {"name": "calculix", "version": ccx_version},
            "summary": {
                "mesh_level": level,
                "max_von_mises_pa": max_stress_pa,
                "max_deflection_m": max_deflection_m,
                "safety_factor": parsed["safety_factor"],
                "applied_force_n": applied_n,
                "reaction_force_n": reaction_n,
                "reaction_balance_error_pct": balance_pct,
                "nodes": len(nodes),
                "elements": len(tets),
                "gmsh_version": gmsh_version,
                "solve_seconds": round(elapsed, 3),
            },
            "artifacts": [_artifact(fea_path, out_dir, "application/json")],
            "error": None,
        }
        _write_json(out_dir / "result.json", result)
        return 0
    except AdapterError as error:
        _write_failure(out_dir, request_id, error)
        return 1
    except Exception as exc:  # noqa: BLE001 - fail closed on any unexpected error
        _write_failure(out_dir, request_id, AdapterError("internal_error", f"{type(exc).__name__}: {exc}"))
        return 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run Gmsh + CalculiX FEA for one mounting plate")
    parser.add_argument("--request", required=True, type=Path, help="adapter request JSON")
    parser.add_argument("--out", required=True, type=Path, help="job directory with model.step and geometry-qa.json")
    args = parser.parse_args(argv)
    return run(args.request, args.out)


if __name__ == "__main__":
    sys.exit(main())
