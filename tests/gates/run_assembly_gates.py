#!/usr/bin/env python3
"""Real Gate G6 harness for the multi-part assembly layer.

Runs the five scale vehicle packs through the real CLI, checks artifact hashes,
independent QA, mass properties and hierarchy, assembly drawing, BOM
arithmetic, scale, mass and subsystem coverage, runs five negative tests
(including a deliberately overlapping variant that must fail closed), and
drives the real MCP assembly loop. G6 asserts default interference mode;
strict-mode evidence is produced separately by
`tests/gates/run_strict_interference.py`. No mocks are used. Component qualification
on a plate from each pack is the separate G7 gate
(`tests/gates/run_qualification_gate.py`).

  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py

Results: tests/gates/assembly_results.json and tests/gates/ASSEMBLY_GATE.md.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
import uuid
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
BINARY = ROOT / "target" / "release" / "loop-engine"
PYTHON = "/tmp/loop-tools/gate0-env/bin/python"
PYTHON_LIB = "/tmp/loop-tools/gate0-env/lib"
RUN_ROOT = ROOT / ".runs" / "gates" / "g6"
RESULTS_PATH = ROOT / "tests" / "gates" / "assembly_results.json"
REPORT_PATH = ROOT / "tests" / "gates" / "ASSEMBLY_GATE.md"
PACK_FILES = {
    "bicycle": "bicycle.json",
    "car": "car.json",
    "truck": "truck.json",
    "boeing_757_200": "boeing_757_200.json",
    "airbus_a380_800": "airbus_a380_800.json",
}
ALL_PACKS = list(PACK_FILES)
REQUIRED_SUBSYSTEMS = {
    "bicycle": {"frame", "wheels", "drivetrain", "cockpit", "brakes"},
    "car": {"body", "wheels", "suspension", "steering", "powertrain", "cabin", "electrical", "thermal"},
    "truck": {"chassis", "cab", "cargo", "wheels", "suspension", "powertrain", "cabin", "brakes", "thermal"},
    "airliner": {"fuselage", "wing", "empennage", "propulsion", "landing_gear", "cabin", "systems", "payload"},
}
CHECK_NAMES = {
    "valid_solids", "solid_count_match", "bounds_within_envelope", "scale_match",
    "volume_match", "mass_budget", "materials_resolved", "subsystems_present", "instance_budget",
}
INTEGRITY_CHECKS = {
    "mapped_solids", "mass_match", "cog_inside_envelope", "inertia_positive", "hierarchy_valid",
}
STAGES = [
    "assembly_build", "assembly_check", "assembly_integrity", "assembly_interference",
    "assembly_kinematics", "vehicle_fea", "assembly_draw",
]
NON_INTERFERENCE_STAGES = [name for name in STAGES if name != "assembly_interference"]
REQUIRED_ARTIFACTS = {
    "assembly.step", "assembly-meta.json", "bill-of-materials.json", "assembly-qa.json",
    "assembly-integrity.json", "assembly-interference.json", "assembly-kinematics.json",
    "vehicle-fea.json", "assembly_drawing.svg", "assembly_drawing.pdf", "assembly_drawing.json",
}
REQUIRED_DRAWING_VIEWS = {"top", "side", "front"}
KINEMATICS_CHECKS = {
    "spec_valid", "connected", "acyclic", "mobility_nonnegative", "joints_mapped", "rom_finite",
    "motion_geometry_checked", "motion_collision_free",
}
INTERFERENCE_CHECKS = {
    "mapped_solids", "no_interference", "prefilter_complete",
    "contacts_classified", "required_mates_present",
}
KINEMATICS_DOF = {"fixed": 0, "revolute": 1, "prismatic": 1, "cylindrical": 2, "spherical": 3}
VEHICLE_FEA_CHECKS = {
    "model_valid", "solved_all_cases", "reaction_balance", "finite_results", "stress_screen",
    "buckling_screen", "modal_results",
}
LIMITS = [
    "The five packs are preliminary concept geometry, not OEM drawings, certified stress models, or manufacturing releases.",
    "All five packs now pass assembly_interference in the default mode with zero interference pairs and zero overlap volume (touching contacts are reported separately). G6 asserts default fast mode (full_exact_scan=false) and proves that a deliberately overlapping pack variant still FAILS CLOSED at assembly_interference. Default mode does not compute full pairwise clearance; strict mode (LOOP_INTERFERENCE_STRICT=1) adds exact distance for every unflagged OBB candidate and is recorded separately by tests/gates/run_strict_interference.py (see STRICT_INTERFERENCE.md).",
    "assembly_integrity checks mapped solid mass, centre of mass, inertia, and hierarchy only; assembly_interference separately reports exact-common-volume overlaps for flagged pairs and touching contacts, while default fast mode does not compute full pairwise clearance or prove every shallow unflagged overlap.",
    "assembly_draw produces concept general-arrangement sheets from real STEP hidden-line views. It adds reference-only overall dimensions, reference-only datum/GD&T-style callouts, and a deterministic reference tolerance stack-up (assumed 0.5 mm per hierarchy link); these are not ASME/ISO-compliant manufacturing annotations. Checker approval is always PENDING and no human checker reviewed the sheets.",
    "assembly_kinematics checks joint topology, mobility, range-of-motion sampling, and travel collision/clearance on re-imported STEP solids; it is not dynamics, contact-stress, or occupant-clearance analysis. Hierarchy depth is multi-level in the packs.",
    "vehicle_fea is a coarse reduced-order 3-D Euler-Bernoulli frame screening model derived from STEP geometry and the spec, with class-appropriate static load cases, Euler buckling and modal screening. It is not detailed shell/solid FEA, not a certification model, and not a design-allowable analysis. No full-vehicle CAM planning is part of Gate G6; G7 qualifies one plate bracket per pack under the generic plate load case only.",
    "Fastener families, wiring, hydraulic routing, brackets, and other small hardware are representative or coarse; fasteners are not a complete OEM fastener schedule.",
    "Mass from STEP is measured solid volume x mapped nominal material density; the analytic BOM mass is the screening roll-up. STEP carries geometry, not material assignments.",
    "Airliner geometry and masses have no airworthiness, certification, or OEM-data value; car and truck packs are not road-legal designs.",
    "A wheel needs at least three spokes to make one connected solid; the schema enforces spoke_count in [3, 60].",
]


def base_env() -> dict[str, str]:
    env = dict(os.environ)
    # G6 asserts default fast interference mode. Never inherit strict mode from
    # the caller's shell; strict mode has its own committed harness.
    env.pop("LOOP_INTERFERENCE_STRICT", None)
    old_lib = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = f"{PYTHON_LIB}:{old_lib}" if old_lib else PYTHON_LIB
    env["LOOP_ADAPTER_ROOT"] = str(ROOT / "adapters")
    env["LOOP_PYTHON"] = PYTHON
    env["LOOP_PYTHON_LIB"] = PYTHON_LIB
    env["PATH"] = f"/tmp/loop-tools/gate0-env/bin:{Path.home() / '.cargo/bin'}:{env.get('PATH', '')}"
    return env


def read_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        value = json.load(handle)
    if not isinstance(value, dict):
        raise ValueError(f"{path} did not contain a JSON object")
    return value


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def fresh_dir(path: Path) -> Path:
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)
    return path


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def close(a: Any, b: Any, *, rel: float = 1e-6, abs_tol: float = 1e-12) -> bool:
    if not finite(a) or not finite(b):
        return False
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b)), 1.0))


def json_close(a: Any, b: Any) -> bool:
    """Compare JSON values, allowing one-ULP float drift from a parse/serialize round trip."""
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a) == set(b) and all(json_close(a[key], b[key]) for key in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(json_close(x, y) for x, y in zip(a, b))
    if finite(a) and finite(b):
        return close(a, b, rel=1e-9, abs_tol=1e-12)
    return a == b


def run_cli(spec_path: Path, out_dir: Path, log_dir: Path, tag: str, timeout: float) -> dict[str, Any]:
    out_dir = fresh_dir(out_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    proc = subprocess.run(
        [str(BINARY), "evaluate-assembly", "--spec", str(spec_path), "--out", str(out_dir)],
        cwd=str(ROOT), env=base_env(), capture_output=True, text=True, timeout=timeout, check=False,
    )
    elapsed = time.perf_counter() - started
    stdout_log = log_dir / f"{tag}.stdout.log"
    stderr_log = log_dir / f"{tag}.stderr.log"
    stdout_log.write_text(proc.stdout, encoding="utf-8")
    stderr_log.write_text(proc.stderr, encoding="utf-8")
    return {
        "returncode": proc.returncode,
        "stdout": proc.stdout,
        "stderr": proc.stderr,
        "elapsed_s": round(elapsed, 3),
        "stdout_log": str(stdout_log.relative_to(ROOT)),
        "stderr_log": str(stderr_log.relative_to(ROOT)),
    }


def find_artifact(run_dir: Path, manifest: dict[str, Any], suffix: str) -> Path | None:
    for item in manifest.get("artifacts", []):
        rel = str(item.get("path", "")) if isinstance(item, dict) else ""
        if rel == suffix or rel.endswith("/" + suffix):
            target = (run_dir / rel).resolve()
            try:
                target.relative_to(run_dir.resolve())
            except ValueError:
                return None
            return target if target.is_file() else None
    return None


def verify_artifacts(run_dir: Path, manifest: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, list) or not artifacts:
        return ["manifest artifacts is missing or empty"]
    seen: set[str] = set()
    root = run_dir.resolve()
    for item in artifacts:
        if not isinstance(item, dict):
            errors.append(f"bad artifact record: {item!r}")
            continue
        rel = str(item.get("path", ""))
        if not rel or rel.startswith("/") or "\\" in rel or ".." in Path(rel).parts:
            errors.append(f"unsafe artifact path: {rel!r}")
            continue
        if rel in seen:
            errors.append(f"duplicate artifact path: {rel}")
        seen.add(rel)
        target = (run_dir / rel).resolve()
        try:
            target.relative_to(root)
        except ValueError:
            errors.append(f"artifact escapes run directory: {rel}")
            continue
        if target.is_symlink() or not target.is_file():
            errors.append(f"missing or non-regular artifact: {rel}")
            continue
        if target.stat().st_size != item.get("bytes"):
            errors.append(f"byte size mismatch: {rel}")
        if sha256_file(target) != str(item.get("sha256", "")).lower():
            errors.append(f"sha256 mismatch: {rel}")
    return errors


def stage_by_name(manifest: dict[str, Any], name: str) -> dict[str, Any]:
    for stage in manifest.get("stages", []):
        if isinstance(stage, dict) and stage.get("name") == name:
            return stage
    return {}


def axis_value(mapping: Any, axis: str) -> Any:
    """Accept length/width/height or x/y/z keys for metric extent maps."""
    if not isinstance(mapping, dict):
        return None
    if axis in mapping:
        return mapping[axis]
    return mapping.get({"length": "x", "width": "y", "height": "z"}[axis])


def validate_pack(name: str, spec: dict[str, Any], run_dir: Path, run: dict[str, Any]) -> dict[str, Any]:
    errors: list[str] = []
    record: dict[str, Any] = {
        "pack": name,
        "ok": False,
        "exit_code": run["returncode"],
        "elapsed_s": run["elapsed_s"],
        "job": str(run_dir.relative_to(ROOT)),
        "errors": errors,
    }
    if run["returncode"] != 0:
        errors.append(f"CLI exit code {run['returncode']} (expected 0 for a passed completed evaluation)")
    manifest_path = run_dir / "assembly-manifest.json"
    if not manifest_path.is_file():
        errors.append("assembly-manifest.json is missing")
        return record
    try:
        manifest = read_json(manifest_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"manifest unreadable: {exc}")
        return record

    if manifest.get("schema") != "loop.assembly-manifest.v2":
        errors.append(f"manifest schema {manifest.get('schema')!r} != loop.assembly-manifest.v2")
    # Clash-free packs must pass all seven stages, including interference.
    if manifest.get("passed") is not True or manifest.get("overall_status") != "passed":
        errors.append(f"manifest must be passed for a clash-free pack: status={manifest.get('overall_status')!r} passed={manifest.get('passed')!r}")
    if manifest.get("assembly_id") != spec.get("assembly_id"):
        errors.append("manifest assembly_id mismatch")
    if manifest.get("vehicle_class") != spec.get("vehicle_class"):
        errors.append("manifest vehicle_class mismatch")
    violations = manifest.get("violations") if isinstance(manifest.get("violations"), list) else []
    if violations:
        errors.append(f"manifest has violations for a clash-free pack: {violations}")
    if manifest.get("skipped_stages"):
        errors.append(f"manifest has skipped stages: {manifest.get('skipped_stages')}")
    style_stages = [(s.get("name"), s.get("status")) for s in manifest.get("stages", []) if isinstance(s, dict)]
    if [s[0] for s in style_stages] != STAGES:
        errors.append(f"stage order/names {style_stages} != {STAGES}")
    status_by_stage = {s[0]: s[1] for s in style_stages}
    for stage_name in STAGES:
        if status_by_stage.get(stage_name) != "passed":
            errors.append(f"stage {stage_name} did not pass: {status_by_stage.get(stage_name)!r}")
    record["stage_statuses"] = status_by_stage

    errors.extend(verify_artifacts(run_dir, manifest))
    artifact_count = len(manifest.get("artifacts", [])) if isinstance(manifest.get("artifacts"), list) else 0
    record["artifact_count"] = artifact_count

    step_path = find_artifact(run_dir, manifest, "assembly.step")
    bom_path = find_artifact(run_dir, manifest, "bill-of-materials.json")
    qa_path = find_artifact(run_dir, manifest, "assembly-qa.json")
    meta_path = find_artifact(run_dir, manifest, "assembly-meta.json")
    integrity_path = find_artifact(run_dir, manifest, "assembly-integrity.json")
    interference_path = find_artifact(run_dir, manifest, "assembly-interference.json")
    kinematics_path = find_artifact(run_dir, manifest, "assembly-kinematics.json")
    fea_path = find_artifact(run_dir, manifest, "vehicle-fea.json")
    drawing_svg = find_artifact(run_dir, manifest, "assembly_drawing.svg")
    drawing_pdf = find_artifact(run_dir, manifest, "assembly_drawing.pdf")
    drawing_json = find_artifact(run_dir, manifest, "assembly_drawing.json")
    for label, path in (("assembly.step", step_path), ("bill-of-materials.json", bom_path),
                        ("assembly-qa.json", qa_path), ("assembly-meta.json", meta_path),
                        ("assembly-integrity.json", integrity_path),
                        ("assembly-interference.json", interference_path),
                        ("assembly-kinematics.json", kinematics_path),
                        ("vehicle-fea.json", fea_path),
                        ("assembly_drawing.svg", drawing_svg), ("assembly_drawing.pdf", drawing_pdf),
                        ("assembly_drawing.json", drawing_json)):
        if path is None:
            errors.append(f"required artifact {label} not found")
    if artifact_count != len(REQUIRED_ARTIFACTS):
        errors.append(f"artifact count {artifact_count} != {len(REQUIRED_ARTIFACTS)}")
    artifact_suffixes = {
        str(item.get("path", "")).split("/")[-1]
        for item in manifest.get("artifacts", []) if isinstance(item, dict)
    }
    if artifact_suffixes != REQUIRED_ARTIFACTS:
        errors.append(f"artifact file set {sorted(artifact_suffixes)} != {sorted(REQUIRED_ARTIFACTS)}")
    if step_path is not None:
        record["step_bytes"] = step_path.stat().st_size
        if step_path.stat().st_size <= 0:
            errors.append("assembly.step is empty")
    if qa_path is None or bom_path is None:
        return record

    try:
        qa = read_json(qa_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"QA unreadable: {exc}")
        return record
    if not json_close(manifest.get("qa"), qa):
        errors.append("manifest qa differs from assembly-qa.json on disk beyond float round-trip tolerance")
    if qa.get("schema") != "loop.assembly-qa.v1" or qa.get("passed") is not True:
        errors.append(f"QA not passed/schema wrong: schema={qa.get('schema')!r} passed={qa.get('passed')!r}")
    qa_checks = qa.get("checks") if isinstance(qa.get("checks"), dict) else {}
    if set(qa_checks) != CHECK_NAMES or any(value is not True for value in qa_checks.values()):
        errors.append(f"QA checks not all true/complete: {qa_checks}")
    if qa.get("errors"):
        errors.append(f"QA errors: {qa.get('errors')}")

    # Expected hierarchy from the spec, checked independently of the adapters.
    components = spec.get("components", [])
    expected_instances = sum(int(c.get("pattern", {}).get("count", 1)) for c in components if isinstance(c, dict))
    expected_qa_now = qa.get("expected", {}) if isinstance(qa.get("expected"), dict) else {}
    exp_mass = expected_qa_now.get("mass_kg")
    metrics_now = manifest.get("metrics") if isinstance(manifest.get("metrics"), dict) else {}
    extents = {axis: axis_value(metrics_now.get("extents_m"), axis) for axis in ("length", "width", "height")}
    component_by_id = {str(c.get("id")): c for c in components if isinstance(c, dict)}
    if len(component_by_id) != len(components):
        errors.append("spec component ids are not unique")
    expected_roots_per_subsystem: dict[str, list[str]] = {}
    expected_parents: dict[str, Any] = {}
    expected_subsystems = sorted({str(c.get("subsystem")) for c in components if isinstance(c, dict)})
    for c in components:
        if not isinstance(c, dict):
            continue
        cid = str(c.get("id"))
        parent = c.get("parent")
        expected_parents[cid] = parent
        if parent is None:
            expected_roots_per_subsystem.setdefault(str(c.get("subsystem")), []).append(cid)
        elif parent not in component_by_id:
            errors.append(f"spec component {cid} has unknown parent {parent!r}")
        elif component_by_id[parent].get("subsystem") != c.get("subsystem"):
            errors.append(f"spec component {cid} parent {parent} is in a different subsystem")
        elif parent == cid:
            errors.append(f"spec component {cid} is its own parent")
    for subsystem, roots in expected_roots_per_subsystem.items():
        if len(roots) != 1:
            errors.append(f"subsystem {subsystem} has {len(roots)} roots; expected 1")
    if set(expected_roots_per_subsystem) != set(expected_subsystems):
        errors.append("some subsystems have no root")
    expected_root_ids = sorted(cid for cid, parent in expected_parents.items() if parent is None)
    expected_parent_links = sum(1 for parent in expected_parents.values() if parent is not None)
    expected_max_depth = 0
    for cid in expected_parents:
        depth, seen, cursor = 0, set(), cid
        while expected_parents.get(cursor) is not None:
            if cursor in seen:
                errors.append(f"spec parent cycle at {cursor}")
                break
            seen.add(cursor)
            cursor = str(expected_parents[cursor])
            depth += 1
        expected_max_depth = max(expected_max_depth, depth)
    if expected_max_depth < 1:
        errors.append("spec hierarchy has no parent links")
    if expected_max_depth < 3:
        errors.append(f"spec hierarchy max depth {expected_max_depth} < 3")

    # Expected kinematic summary from the spec, checked independently.
    components_by_id = {str(c.get("id")): c for c in components if isinstance(c, dict)}
    raw_joints = spec.get("joints", []) if isinstance(spec.get("joints"), list) else []
    expected_explicit_joints = len(raw_joints)
    expected_moving_joints = 0
    expected_mobility = 0
    for joint in raw_joints:
        if not isinstance(joint, dict):
            continue
        jtype = str(joint.get("type"))
        dof = KINEMATICS_DOF.get(jtype)
        if dof is None:
            errors.append(f"spec joint {joint.get('id')!r} has unknown type {jtype!r}")
            continue
        expected_mobility += dof
        if jtype != "fixed":
            expected_moving_joints += 1
    if expected_explicit_joints < 6:
        errors.append(f"spec has only {expected_explicit_joints} explicit joints; expected phase-3 joint coverage")

    # Integrity artifact: mass properties and hierarchy.
    integrity = None
    if integrity_path is not None:
        try:
            integrity = read_json(integrity_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"integrity unreadable: {exc}")
    if isinstance(integrity, dict):
        if not json_close(manifest.get("integrity"), integrity):
            errors.append("manifest integrity differs from assembly-integrity.json beyond float round-trip tolerance")
        if integrity.get("schema") != "loop.assembly-integrity.v1" or integrity.get("passed") is not True:
            errors.append(f"integrity not passed/schema wrong: schema={integrity.get('schema')!r} passed={integrity.get('passed')!r}")
        int_checks = integrity.get("checks") if isinstance(integrity.get("checks"), dict) else {}
        if set(int_checks) != INTEGRITY_CHECKS or any(value is not True for value in int_checks.values()):
            errors.append(f"integrity checks not all true/complete: {int_checks}")
        if integrity.get("errors"):
            errors.append(f"integrity errors: {integrity.get('errors')}")
        int_expected = integrity.get("expected") if isinstance(integrity.get("expected"), dict) else {}
        int_measured = integrity.get("measured") if isinstance(integrity.get("measured"), dict) else {}
        int_hierarchy = integrity.get("hierarchy") if isinstance(integrity.get("hierarchy"), dict) else {}
        if int_expected.get("instance_count") != expected_instances:
            errors.append(f"integrity expected instance_count {int_expected.get('instance_count')} != {expected_instances}")
        if int_expected.get("one_root_per_subsystem") is not True:
            errors.append("integrity expected.one_root_per_subsystem != true")
        if int_measured.get("solid_count") != expected_instances or int_measured.get("mapped_count") != expected_instances:
            errors.append(f"integrity solid/mapped count {int_measured.get('solid_count')}/{int_measured.get('mapped_count')} != {expected_instances}")
        int_mass = int_measured.get("mass_kg")
        if not finite(int_mass) or float(int_mass) <= 0 or not finite(exp_mass):
            errors.append("integrity measured mass is not positive finite")
            mass_rel = 999.0
        else:
            mass_rel = abs(float(int_mass) - float(exp_mass)) / abs(float(exp_mass))
            if mass_rel > 0.005:
                errors.append(f"integrity mass rel error {mass_rel:.6g} > 0.005")
        record["integrity_mass_kg"] = int_mass
        record["integrity_mass_relative_error"] = round(mass_rel, 8) if math.isfinite(mass_rel) else None
        cog = int_measured.get("center_of_mass_m")
        env_spec = spec.get("envelope_m", {})
        cog_ok = isinstance(cog, list) and len(cog) == 3 and all(finite(v) for v in cog)
        if cog_ok:
            tol = 1e-6
            cog_ok = (
                -tol <= float(cog[0]) <= float(env_spec["length"]) + tol
                and -float(env_spec["width"]) / 2 - tol <= float(cog[1]) <= float(env_spec["width"]) / 2 + tol
                and -tol <= float(cog[2]) <= float(env_spec["height"]) + tol
            )
        if not cog_ok:
            errors.append(f"centre of mass {cog!r} is outside envelope or invalid")
        record["center_of_mass_m"] = cog
        inertia = int_measured.get("inertia_kg_m2")
        inertia_ok = (
            isinstance(inertia, list) and len(inertia) == 3
            and all(isinstance(row, list) and len(row) == 3 and all(finite(v) for v in row) for row in inertia)
        )
        if inertia_ok:
            inertia_ok = all(
                abs(float(inertia[r][c]) - float(inertia[c][r])) <= 1e-9 * max(1.0, abs(float(inertia[r][c])), abs(float(inertia[c][r])))
                for r in range(3) for c in range(3)
            )
        if not inertia_ok:
            errors.append("inertia tensor is not a finite symmetric 3x3")
        principal = int_measured.get("principal_moments_kg_m2")
        principal_ok = isinstance(principal, list) and len(principal) == 3 and all(finite(v) and float(v) > 0 for v in principal)
        if not principal_ok:
            errors.append(f"principal moments {principal!r} are not positive finite")
        record["principal_moments_kg_m2"] = principal
        if int_hierarchy.get("roots") != expected_root_ids:
            errors.append(f"integrity roots {int_hierarchy.get('roots')!r} != {expected_root_ids!r}")
        if int_hierarchy.get("parent_links") != expected_parent_links:
            errors.append(f"integrity parent_links {int_hierarchy.get('parent_links')!r} != {expected_parent_links}")
        if int_hierarchy.get("max_depth") != expected_max_depth:
            errors.append(f"integrity max_depth {int_hierarchy.get('max_depth')!r} != {expected_max_depth}")
        rps = int_hierarchy.get("roots_per_subsystem")
        expected_rps = {s: roots[0] for s, roots in expected_roots_per_subsystem.items() if len(roots) == 1}
        if rps != expected_rps:
            errors.append(f"integrity roots_per_subsystem {rps!r} != {expected_rps!r}")
        metrics_integrity = metrics_now.get("hierarchy") if isinstance(metrics_now.get("hierarchy"), dict) else {}
        if metrics_integrity.get("roots") != expected_root_ids or metrics_integrity.get("parent_links") != expected_parent_links or metrics_integrity.get("max_depth") != expected_max_depth:
            errors.append(f"manifest metrics.hierarchy {metrics_integrity!r} does not match spec")
        if not (isinstance(cog, list) and isinstance(metrics_now.get("center_of_mass_m"), list) and all(close(a, b) for a, b in zip(metrics_now["center_of_mass_m"], cog))):
            errors.append("manifest metrics.center_of_mass_m differs from integrity artifact")
        if not (isinstance(principal, list) and isinstance(metrics_now.get("principal_moments_kg_m2"), list) and all(close(a, b) for a, b in zip(metrics_now["principal_moments_kg_m2"], principal))):
            errors.append("manifest metrics.principal_moments_kg_m2 differs from integrity artifact")
        if inertia_ok and isinstance(metrics_now.get("inertia_kg_m2"), list) and all(close(a, b) for row_a, row_b in zip(metrics_now["inertia_kg_m2"], inertia) for a, b in zip(row_a, row_b)):
            pass
        else:
            errors.append("manifest metrics.inertia_kg_m2 differs from integrity artifact")
        record["hierarchy"] = {"roots": expected_root_ids, "parent_links": expected_parent_links, "max_depth": expected_max_depth}
    else:
        record["hierarchy"] = None

    # Interference artifact: clash-free packs must report zero overlaps.
    if interference_path is not None:
        try:
            interference = read_json(interference_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"interference JSON unreadable: {exc}")
            interference = None
        if isinstance(interference, dict):
            if not json_close(manifest.get("interference"), interference):
                errors.append("manifest interference differs from assembly-interference.json beyond float round-trip tolerance")
            if interference.get("schema") != "loop.assembly-interference.v1":
                errors.append(f"interference schema {interference.get('schema')!r} != loop.assembly-interference.v1")
            if interference.get("passed") is not True:
                errors.append(f"interference passed must be true for a clash-free pack, got {interference.get('passed')!r}")
            intf_checks = interference.get("checks") if isinstance(interference.get("checks"), dict) else {}
            if set(intf_checks) != INTERFERENCE_CHECKS or any(value is not True for value in intf_checks.values()):
                errors.append(f"interference checks must be all required checks true, got {intf_checks}")
            unexpected = interference.get("unexpected_contacts")
            missing_mates = interference.get("missing_required_mates")
            if not isinstance(unexpected, list):
                errors.append("interference must report an unexpected_contacts list (flagged, not hidden)")
            if not isinstance(missing_mates, list):
                errors.append("interference must report a missing_required_mates list")
            elif missing_mates:
                errors.append(f"interference reports missing required mates: {missing_mates[:5]}")
            if interference.get("errors"):
                errors.append(f"interference errors: {interference.get('errors')}")
            intf_summary = interference.get("summary") if isinstance(interference.get("summary"), dict) else {}
            intf_pairs = intf_summary.get("interference_pairs")
            intf_overlap = intf_summary.get("total_overlap_volume_m3")
            intf_touching = intf_summary.get("touching_pairs")
            intf_pairs_list = interference.get("pairs") if isinstance(interference.get("pairs"), list) else []
            if not isinstance(intf_pairs, int) or isinstance(intf_pairs, bool) or intf_pairs != 0:
                errors.append(f"interference summary.interference_pairs must be integer 0, got {intf_pairs!r}")
            if not finite(intf_overlap) or abs(float(intf_overlap)) > 1e-12:
                errors.append(f"interference total_overlap_volume_m3 must be zero, got {intf_overlap!r}")
            if not isinstance(intf_touching, int) or isinstance(intf_touching, bool) or intf_touching < 0:
                errors.append(f"interference summary.touching_pairs must be a non-negative integer, got {intf_touching!r}")
            if intf_pairs_list:
                errors.append(f"interference pairs list is not empty ({len(intf_pairs_list)} pairs)")
            if metrics_now.get("interference_pairs") != 0:
                errors.append(f"manifest metrics.interference_pairs must be 0, got {metrics_now.get('interference_pairs')!r}")
            if not close(metrics_now.get("total_overlap_volume_m3"), 0.0, abs_tol=1e-12):
                errors.append(f"manifest metrics.total_overlap_volume_m3 must be zero, got {metrics_now.get('total_overlap_volume_m3')!r}")
            if not isinstance(intf_summary.get("full_exact_scan"), bool):
                errors.append("interference summary.full_exact_scan must be boolean")
            elif intf_summary.get("full_exact_scan") is not False:
                errors.append("G6 requires default interference mode (full_exact_scan=false); run tests/gates/run_strict_interference.py for strict mode")
            if metrics_now.get("interference_full_exact_scan") != intf_summary.get("full_exact_scan"):
                errors.append("manifest metrics.interference_full_exact_scan differs from interference summary")
            intf_touching_list = interference.get("touching_pairs") if isinstance(interference.get("touching_pairs"), list) else []
            intf_touching_truncated = interference.get("touching_truncated")
            intf_pairs_truncated = interference.get("pairs_truncated")
            if not isinstance(intf_touching_truncated, bool):
                errors.append("interference touching_truncated must be boolean")
            elif isinstance(intf_touching, int) and not intf_touching_truncated and len(intf_touching_list) != intf_touching:
                errors.append(f"interference touching_pairs list length {len(intf_touching_list)} != summary {intf_touching}")
            elif isinstance(intf_touching, int) and intf_touching_truncated and len(intf_touching_list) > intf_touching:
                errors.append(f"interference touching_pairs list length {len(intf_touching_list)} > summary {intf_touching}")
            if intf_pairs_truncated is not False:
                errors.append(f"interference pairs_truncated must be false, got {intf_pairs_truncated!r}")
            intf_stage = stage_by_name(manifest, "assembly_interference")
            intf_stage_checks = intf_stage.get("checks") if isinstance(intf_stage.get("checks"), list) else []
            stage_checks_by_name = {c.get("name"): c for c in intf_stage_checks if isinstance(c, dict)}
            for check_name in ("control_no_interference", "control_interference_consistency"):
                check = stage_checks_by_name.get(check_name)
                if not isinstance(check, dict) or check.get("passed") is not True:
                    errors.append(f"assembly_interference stage has no passed {check_name} check")
            record["interference"] = {
                "mode": "default",
                "interference_pairs": 0,
                "total_overlap_volume_m3": intf_overlap,
                "touching_pairs": intf_touching,
                "full_exact_scan": intf_summary.get("full_exact_scan"),
                "interference_passed": True,
            }
        else:
            record["interference"] = None
    else:
        record["interference"] = None

    # Kinematics artifact: topology and ROM summary.
    if kinematics_path is not None:
        try:
            kinematics = read_json(kinematics_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"kinematics JSON unreadable: {exc}")
            kinematics = None
        if isinstance(kinematics, dict):
            if not json_close(manifest.get("kinematics"), kinematics):
                errors.append("manifest kinematics differs from assembly-kinematics.json beyond float round-trip tolerance")
            if kinematics.get("schema") != "loop.assembly-kinematics.v1" or kinematics.get("passed") is not True:
                errors.append(f"kinematics not passed/schema wrong: schema={kinematics.get('schema')!r} passed={kinematics.get('passed')!r}")
            kin_checks = kinematics.get("checks") if isinstance(kinematics.get("checks"), dict) else {}
            if set(kin_checks) != KINEMATICS_CHECKS or any(value is not True for value in kin_checks.values()):
                errors.append(f"kinematics checks not all true/complete: {kin_checks}")
            if kinematics.get("errors"):
                errors.append(f"kinematics errors: {kinematics.get('errors')}")
            motion = kinematics.get("motion") if isinstance(kinematics.get("motion"), dict) else {}
            if motion.get("geometry_checked") is not True:
                errors.append(f"kinematics motion geometry_checked must be true, got {motion.get('geometry_checked')!r}")
            if motion.get("collision_pairs") != 0:
                errors.append(f"kinematics motion collision_pairs must be 0, got {motion.get('collision_pairs')!r}")
            min_clear = motion.get("min_clearance_m")
            at_least = motion.get("min_clearance_at_least_m")
            clearance_ok = (
                isinstance(min_clear, (int, float)) and not isinstance(min_clear, bool) and float(min_clear) >= 0.0
            ) or (
                min_clear is None and isinstance(at_least, (int, float)) and not isinstance(at_least, bool) and float(at_least) > 0
            )
            if not clearance_ok:
                errors.append(f"kinematics motion clearance must be finite non-negative or a positive horizon lower bound, got {min_clear!r}/{at_least!r}")
            kin_expected = kinematics.get("expected") if isinstance(kinematics.get("expected"), dict) else {}
            expected_kin = {
                "instance_count": expected_instances,
                "joint_links": expected_instances,
                "explicit_joints": expected_explicit_joints,
                "moving_joints": expected_moving_joints,
                "mobility": expected_mobility,
                "max_depth": expected_max_depth,
            }
            for key, value in expected_kin.items():
                if kin_expected.get(key) != value:
                    errors.append(f"kinematics expected.{key} {kin_expected.get(key)!r} != {value!r}")
            for key in ("explicit_joints", "moving_joints", "mobility"):
                if metrics_now.get(key) != expected_kin[key]:
                    errors.append(f"manifest metrics.{key} {metrics_now.get(key)!r} != {expected_kin[key]!r}")
            record["kinematics"] = {
                "expected": expected_kin,
                "joints": kinematics.get("joints") if isinstance(kinematics.get("joints"), list) else [],
                "motion": {
                    "geometry_checked": motion.get("geometry_checked"),
                    "collision_pairs": motion.get("collision_pairs"),
                    "samples_checked": motion.get("samples_checked"),
                    "min_clearance_m": motion.get("min_clearance_m"),
                },
            }
        else:
            record["kinematics"] = None
    else:
        record["kinematics"] = None

    # Full-vehicle reduced-order FEA artifact.
    if fea_path is not None:
        try:
            fea = read_json(fea_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"vehicle FEA JSON unreadable: {exc}")
            fea = None
        if isinstance(fea, dict):
            if not json_close(manifest.get("vehicle_fea"), fea):
                errors.append("manifest vehicle_fea differs from vehicle-fea.json beyond float round-trip tolerance")
            if fea.get("schema") != "loop.vehicle-fea.v1" or fea.get("passed") is not True:
                errors.append(f"vehicle FEA not passed/schema wrong: schema={fea.get('schema')!r} passed={fea.get('passed')!r}")
            fea_checks = fea.get("checks") if isinstance(fea.get("checks"), dict) else {}
            if set(fea_checks) != VEHICLE_FEA_CHECKS or any(value is not True for value in fea_checks.values()):
                errors.append(f"vehicle FEA checks not all true/complete: {fea_checks}")
            if fea.get("errors"):
                errors.append(f"vehicle FEA errors: {fea.get('errors')}")
            fea_summary = fea.get("summary") if isinstance(fea.get("summary"), dict) else {}
            fea_mass = fea_summary.get("total_mass_kg")
            fea_bom_mass = fea_summary.get("bom_mass_kg")
            if not finite(fea_mass) or float(fea_mass) <= 0 or not finite(exp_mass) or abs(float(fea_mass) - float(exp_mass)) / abs(float(exp_mass)) > 0.005:
                errors.append(f"vehicle FEA total_mass_kg {fea_mass!r} differs from BOM mass {exp_mass!r}")
            if not finite(fea_bom_mass) or not finite(fea_mass) or not close(fea_bom_mass, fea_mass):
                errors.append(f"vehicle FEA bom_mass_kg {fea_bom_mass!r} differs from total_mass_kg {fea_mass!r}")
            if fea_summary.get("geometry_source") != "step":
                errors.append(f"vehicle FEA geometry_source must be step, got {fea_summary.get('geometry_source')!r}")
            modal = fea_summary.get("modal") if isinstance(fea_summary.get("modal"), dict) else {}
            freqs = modal.get("frequencies_hz") if isinstance(modal.get("frequencies_hz"), list) else []
            if not freqs or not all(finite(value) and float(value) > 0 for value in freqs):
                errors.append(f"vehicle FEA modal frequencies are missing or non-positive: {freqs[:5]}")
            load_cases = fea.get("load_cases") if isinstance(fea.get("load_cases"), list) else []
            if not load_cases:
                errors.append("vehicle FEA has no load cases")
            buckling_sfs = [case.get("min_buckling_safety_factor") for case in load_cases if isinstance(case, dict)]
            if not all(finite(v) and float(v) >= 1.0 for v in buckling_sfs):
                errors.append(f"vehicle FEA buckling safety factors must be finite and >= 1: {buckling_sfs}")
            sfs = [case.get("min_yield_safety_factor") for case in load_cases if isinstance(case, dict)]
            disps = [case.get("max_displacement_m") for case in load_cases if isinstance(case, dict)]
            if not all(finite(v) for v in sfs) or not all(finite(v) for v in disps):
                errors.append("vehicle FEA load-case safety factors or displacements are not finite")
            else:
                min_sf = min(float(v) for v in sfs)
                max_disp = max(float(v) for v in disps)
                if not finite(metrics_now.get("vehicle_fea_min_safety_factor")) or abs(float(metrics_now["vehicle_fea_min_safety_factor"]) - min_sf) > 1e-6 * max(1.0, abs(min_sf)):
                    errors.append("manifest metrics.vehicle_fea_min_safety_factor differs from load cases")
                if not finite(metrics_now.get("vehicle_fea_max_displacement_m")) or abs(float(metrics_now["vehicle_fea_max_displacement_m"]) - max_disp) > 1e-6 * max(1.0, abs(max_disp)):
                    errors.append("manifest metrics.vehicle_fea_max_displacement_m differs from load cases")
                record["vehicle_fea"] = {
                    "node_count": fea_summary.get("node_count"),
                    "beam_count": fea_summary.get("beam_count"),
                    "load_case_count": len(load_cases),
                    "geometry_source": fea_summary.get("geometry_source"),
                    "min_buckling_safety_factor": min(float(v) for v in buckling_sfs),
                    "modal_mode_count": len(freqs),
                    "min_yield_safety_factor": min_sf,
                    "max_displacement_m": max_disp,
                }
        else:
            record["vehicle_fea"] = None
    else:
        record["vehicle_fea"] = None

    # Drawing artifact: real views, BOM summary, title block warning.
    if drawing_json is not None:
        try:
            drawing = read_json(drawing_json)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"drawing JSON unreadable: {exc}")
            drawing = None
        if isinstance(drawing, dict):
            if not json_close(manifest.get("drawing"), drawing):
                errors.append("manifest drawing differs from assembly_drawing.json beyond float round-trip tolerance")
            if drawing.get("schema") != "loop.assembly-drawing.v1":
                errors.append(f"drawing schema {drawing.get('schema')!r} != loop.assembly-drawing.v1")
            scale = drawing.get("scale")
            if not isinstance(scale, str) or not scale.startswith("1:"):
                errors.append(f"drawing scale {scale!r} is invalid")
            title_block = drawing.get("title_block") if isinstance(drawing.get("title_block"), dict) else {}
            for key in ("title", "drawing_number", "revision", "sheet_size", "project"):
                if not isinstance(title_block.get(key), str) or not title_block.get(key):
                    errors.append(f"drawing title_block.{key} is missing")
            warning = drawing.get("warning")
            if not isinstance(warning, str) or "NOT FOR MANUFACTURE" not in warning:
                errors.append("drawing warning does not contain NOT FOR MANUFACTURE")
            doc_views = drawing.get("views") if isinstance(drawing.get("views"), list) else []
            view_map = {v.get("name"): v for v in doc_views if isinstance(v, dict)}
            if not REQUIRED_DRAWING_VIEWS <= set(view_map):
                errors.append(f"drawing views {sorted(view_map)} missing required {sorted(REQUIRED_DRAWING_VIEWS)}")
            for view_name in REQUIRED_DRAWING_VIEWS & set(view_map):
                if not isinstance(view_map[view_name].get("visible_paths"), int) or view_map[view_name].get("visible_paths") <= 0:
                    errors.append(f"drawing view {view_name} has no visible paths")
            record["drawing"] = {"scale": scale, "views": sorted(view_map), "visible_paths": sum(int(v.get("visible_paths", 0)) for v in view_map.values() if isinstance(v.get("visible_paths"), int))}
            doc_totals = drawing.get("totals") if isinstance(drawing.get("totals"), dict) else {}
            if doc_totals.get("instances") != expected_instances:
                errors.append(f"drawing totals.instances {doc_totals.get('instances')} != {expected_instances}")
            if doc_totals.get("subsystems") != len(expected_subsystems):
                errors.append(f"drawing totals.subsystems {doc_totals.get('subsystems')} != {len(expected_subsystems)}")
            if not finite(doc_totals.get("mass_kg")) or not finite(exp_mass) or abs(float(doc_totals["mass_kg"]) - float(exp_mass)) / abs(float(exp_mass)) > 0.005:
                errors.append(f"drawing totals.mass_kg {doc_totals.get('mass_kg')!r} differs from BOM mass {exp_mass!r}")
            bom_summary = drawing.get("bom_summary") if isinstance(drawing.get("bom_summary"), list) else []
            summary_names = {row.get("subsystem") for row in bom_summary if isinstance(row, dict)}
            summary_qty = sum(row.get("quantity", 0) for row in bom_summary if isinstance(row, dict) and isinstance(row.get("quantity"), int))
            if summary_names != set(expected_subsystems):
                errors.append(f"drawing bom_summary subsystems {sorted(str(n) for n in summary_names)} != {expected_subsystems}")
            if summary_qty != expected_instances or len(bom_summary) != len(expected_subsystems):
                errors.append(f"drawing bom_summary quantity {summary_qty} / rows {len(bom_summary)} inconsistent")
            draw_ext = drawing.get("extents_m") if isinstance(drawing.get("extents_m"), dict) else {}
            for axis in ("length", "width", "height"):
                if not finite(draw_ext.get(axis)) or not finite(extents.get(axis)) or abs(float(draw_ext[axis]) - float(extents[axis])) > 0.005 * max(abs(float(extents[axis])), 1e-9):
                    errors.append(f"drawing extents_m.{axis} {draw_ext.get(axis)!r} differs from QA extents {extents.get(axis)!r}")
            draw_checks = drawing.get("checks") if isinstance(drawing.get("checks"), dict) else {}
            for check in ("dimensions_annotated", "tolerance_stack_computed", "checker_approval_pending", "section_views", "step_reimported", "dimension_remeasurement"):
                if draw_checks.get(check) is not True:
                    errors.append(f"drawing checks.{check} must be true, got {draw_checks.get(check)!r}")
            if not isinstance(draw_checks.get("datum_symbols"), int) or draw_checks.get("datum_symbols", 0) < 1:
                errors.append(f"drawing datum_symbols must be >= 1, got {draw_checks.get('datum_symbols')!r}")
            if not isinstance(draw_checks.get("gdt_frame_count"), int) or draw_checks.get("gdt_frame_count", 0) < 1:
                errors.append(f"drawing gdt_frame_count must be >= 1, got {draw_checks.get('gdt_frame_count')!r}")
            dimensions = drawing.get("dimensions") if isinstance(drawing.get("dimensions"), list) else []
            dim_by_name = {str(d.get("name")): d for d in dimensions if isinstance(d, dict)}
            expected_dim_names = {"overall_length": "length", "overall_width": "width", "overall_height": "height"}
            if len(dimensions) != 3 or set(dim_by_name) != set(expected_dim_names):
                errors.append(f"drawing dimensions {sorted(dim_by_name)} != {sorted(expected_dim_names)}")
            for dim_name, axis in expected_dim_names.items():
                dim = dim_by_name.get(dim_name)
                if not isinstance(dim, dict):
                    continue
                if dim.get("reference_only") is not True or dim.get("unit") != "mm":
                    errors.append(f"drawing dimension {dim_name} must be reference_only mm")
                if not finite(dim.get("value_m")) or not finite(dim.get("value_mm")) or not finite(extents.get(axis)):
                    errors.append(f"drawing dimension {dim_name} is not finite")
                    continue
                if abs(float(dim["value_mm"]) - 1000.0 * float(extents[axis])) > 0.5 + 1e-6 * 1000.0 * abs(float(extents[axis])):
                    errors.append(f"drawing dimension {dim_name} {dim['value_mm']} mm differs from QA extent {float(extents[axis]) * 1000:.3f} mm")
                if abs(float(dim["value_m"]) * 1000.0 - float(dim["value_mm"])) > 1e-6 * max(1.0, abs(float(dim["value_mm"]))):
                    errors.append(f"drawing dimension {dim_name} m/mm values disagree")
            gdt = drawing.get("gdt") if isinstance(drawing.get("gdt"), dict) else {}
            if gdt.get("reference_only") is not True:
                errors.append("drawing gdt.reference_only must be true")
            if not isinstance(gdt.get("datums"), list) or len(gdt.get("datums", [])) < 3 or not isinstance(gdt.get("frames"), list) or not gdt.get("frames"):
                errors.append("drawing gdt must carry reference datums and feature-control frames")
            if any(isinstance(frame, dict) and frame.get("reference_only") is not True for frame in gdt.get("frames", [])):
                errors.append("drawing gdt frame is not marked reference_only")
            tolerance_stack = drawing.get("tolerance_stack") if isinstance(drawing.get("tolerance_stack"), dict) else {}
            if tolerance_stack.get("reference_only") is not True or not isinstance(tolerance_stack.get("passed"), bool):
                errors.append("drawing tolerance_stack must be reference_only with boolean passed")
            ts_axes = tolerance_stack.get("axes") if isinstance(tolerance_stack.get("axes"), dict) else {}
            for axis in ("length", "width", "height"):
                axis_row = ts_axes.get(axis)
                if not isinstance(axis_row, dict) or not all(finite(axis_row.get(k)) and float(axis_row[k]) > 0 for k in ("worst_case_m", "rss_m", "limit_m")):
                    errors.append(f"drawing tolerance_stack.axes.{axis} lacks positive finite worst_case/rss/limit")
                elif float(axis_row["worst_case_m"]) > float(axis_row["limit_m"]) + 1e-12 or float(axis_row["rss_m"]) > float(axis_row["limit_m"]) + 1e-12:
                    errors.append(f"drawing tolerance_stack.axes.{axis} exceeds limit but tolerance_stack.passed={tolerance_stack.get('passed')}")
            review = drawing.get("review") if isinstance(drawing.get("review"), dict) else {}
            if review.get("checker_approval") != "pending":
                errors.append(f"drawing review.checker_approval must be pending, got {review.get('checker_approval')!r}")
            if review.get("required") is not True:
                errors.append("drawing review.required must be true")
            record["drawing"].update({
                "dimensions": {name: dim_by_name[name].get("value_mm") for name in expected_dim_names if name in dim_by_name},
                "gdt_reference_only": gdt.get("reference_only"),
                "tolerance_stack_passed": tolerance_stack.get("passed"),
                "checker_approval": review.get("checker_approval"),
            })
        else:
            record["drawing"] = None
        for label, path in (("assembly_drawing.svg", drawing_svg), ("assembly_drawing.pdf", drawing_pdf), ("assembly_drawing.json", drawing_json)):
            if path is not None:
                size = path.stat().st_size
                if size <= 0:
                    errors.append(f"{label} is empty")
                if size > 5_000_000:
                    errors.append(f"{label} is {size} bytes > 5 MB")
    else:
        record["drawing"] = None

    components = spec.get("components", [])
    expected_types = len(components)
    expected_instances = sum(int(c.get("pattern", {}).get("count", 1)) for c in components)
    record["component_types"] = expected_types
    record["instance_count"] = expected_instances
    expected_qa = qa.get("expected", {})
    measured = qa.get("measured", {})
    if expected_qa.get("instance_count") != expected_instances:
        errors.append(f"QA expected instance_count {expected_qa.get('instance_count')} != {expected_instances}")
    if expected_qa.get("component_types") != expected_types:
        errors.append(f"QA expected component_types {expected_qa.get('component_types')} != {expected_types}")
    if measured.get("solid_count") != expected_instances:
        errors.append(f"measured solid_count {measured.get('solid_count')} != {expected_instances}")
    if measured.get("valid_solids") != expected_instances:
        errors.append(f"valid_solids {measured.get('valid_solids')} != {expected_instances}")

    exp_vol, got_vol, exp_mass = expected_qa.get("volume_m3"), measured.get("volume_m3"), expected_qa.get("mass_kg")
    if not (finite(exp_vol) and float(exp_vol) > 0 and finite(got_vol)) or float(exp_vol) <= 0:
        errors.append("volume fields are not positive finite numbers")
        volume_rel = 999.0
    else:
        volume_rel = abs(float(got_vol) - float(exp_vol)) / abs(float(exp_vol))
        if volume_rel > 0.005:
            errors.append(f"volume rel error {volume_rel:.6g} > 0.005")
    record["volume_m3"] = got_vol
    record["volume_relative_error"] = round(volume_rel, 8) if math.isfinite(volume_rel) else None

    budget = float(spec.get("mass_budget_kg", 0.0))
    record["mass_kg"] = exp_mass
    record["mass_budget_kg"] = budget
    if not finite(exp_mass) or float(exp_mass) <= 0 or float(exp_mass) > budget + 1e-9:
        errors.append(f"BOM mass {exp_mass!r} exceeds budget {budget} or is not positive finite")

    envelope = spec.get("envelope_m", {})
    metrics = manifest.get("metrics") if isinstance(manifest.get("metrics"), dict) else {}
    normalized_envelope = {axis: axis_value(envelope, axis) for axis in ("length", "width", "height")}
    normalized_extents = {axis: axis_value(metrics.get("extents_m"), axis) for axis in ("length", "width", "height")}
    normalized_ratios = {axis: axis_value(metrics.get("scale_ratio"), axis) for axis in ("length", "width", "height")}
    record["envelope_m"] = normalized_envelope
    record["extents_m"] = normalized_extents
    record["scale_ratio"] = normalized_ratios
    if metrics.get("instance_count") != expected_instances or metrics.get("component_types") != expected_types:
        errors.append("manifest metrics instance/type count mismatch")
    if not close(metrics.get("volume_m3"), got_vol):
        errors.append(f"metrics.volume_m3 {metrics.get('volume_m3')!r} != QA measured volume {got_vol!r}")
    if not close(metrics.get("mass_kg"), exp_mass):
        errors.append(f"metrics.mass_kg {metrics.get('mass_kg')!r} != QA BOM mass {exp_mass!r}")
    if not close(metrics.get("mass_budget_kg"), budget):
        errors.append("metrics.mass_budget_kg mismatch")
    extents = normalized_extents
    scale_ratios = normalized_ratios
    for axis in ("length", "width", "height"):
        env_value = normalized_envelope.get(axis)
        if not (finite(env_value) and float(env_value) > 0):
            errors.append(f"invalid envelope axis {axis}")
            continue
        if not finite(extents.get(axis)) or not finite(scale_ratios.get(axis)):
            errors.append(f"missing numeric extents/scale for {axis}")
            continue
        ratio = float(extents[axis]) / float(env_value)
        if not (0.98 <= ratio <= 1.002) or abs(ratio - float(scale_ratios[axis])) > 1e-6:
            errors.append(f"scale axis {axis}: extent {extents[axis]} / envelope {env_value} = {ratio:.9f}, reported {scale_ratios[axis]}")
        if abs(float(env_value) - float(spec["envelope_m"][axis])) > 1e-12:
            errors.append(f"metrics envelope axis {axis} differs from spec")
    metrics_envelope = metrics.get("envelope_m")
    if not all(close(axis_value(metrics_envelope, axis), spec["envelope_m"][axis]) for axis in ("length", "width", "height")):
        errors.append("metrics.envelope_m differs from spec")

    vehicle_class = spec.get("vehicle_class", "")
    required = REQUIRED_SUBSYSTEMS.get(str(vehicle_class), set())
    metrics_subsystems = metrics.get("subsystems", [])
    subsystems = set(metrics_subsystems) if isinstance(metrics_subsystems, (list, dict)) else set()
    if not required <= subsystems:
        errors.append(f"missing required subsystems: {sorted(required - subsystems)}")
    if not required <= set(expected_qa.get("subsystems", [])):
        errors.append("QA expected subsystems missing required set")

    try:
        bom = read_json(bom_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"BOM unreadable: {exc}")
        return record
    if bom.get("schema") != "loop.bill-of-materials.v1" or bom.get("assembly_id") != spec.get("assembly_id"):
        errors.append("BOM schema or assembly_id mismatch")
    items = bom.get("line_items")
    totals = bom.get("totals") if isinstance(bom.get("totals"), dict) else {}
    if not isinstance(items, list) or not items:
        errors.append("BOM line_items is missing or empty")
        return record
    ids = [str(item.get("id")) for item in items if isinstance(item, dict)]
    if ids != sorted(ids) or len(ids) != len(set(ids)):
        errors.append("BOM line_items are not sorted by unique id")
    if len(items) != expected_types:
        errors.append(f"BOM line item count {len(items)} != component types {expected_types}")
    sum_qty = sum_vol = sum_mass = 0.0
    agg_material: dict[str, dict[str, float]] = {}
    agg_subsystem: dict[str, dict[str, float]] = {}
    for item in items:
        if not isinstance(item, dict):
            errors.append("non-object BOM line item")
            continue
        cid = str(item.get("id"))
        qty, uv, um = item.get("quantity"), item.get("unit_volume_m3"), item.get("unit_mass_kg")
        tv, tm = item.get("total_volume_m3"), item.get("total_mass_kg")
        if not isinstance(qty, int) or isinstance(qty, bool) or not (1 <= qty <= 200):
            errors.append(f"BOM {cid}: bad quantity {qty!r}")
            continue
        if not all(finite(v) for v in (uv, um, tv, tm)):
            errors.append(f"BOM {cid}: non-finite volume/mass")
            continue
        if not close(tv, qty * float(uv)) or not close(tm, qty * float(um)):
            errors.append(f"BOM {cid}: line totals do not equal quantity x unit values")
        if item.get("parent") != expected_parents.get(cid):
            errors.append(f"BOM {cid}: parent {item.get('parent')!r} != spec parent {expected_parents.get(cid)!r}")
        sum_qty += qty
        sum_vol += float(tv)
        sum_mass += float(tm)
        for agg, key in ((agg_material, item.get("material_id")), (agg_subsystem, item.get("subsystem"))):
            bucket = agg.setdefault(str(key), {"quantity": 0, "volume_m3": 0.0, "mass_kg": 0.0})
            bucket["quantity"] += qty
            bucket["volume_m3"] += float(tv)
            bucket["mass_kg"] += float(tm)
    if sum_qty != expected_instances or totals.get("instances") != expected_instances:
        errors.append(f"BOM instance totals {sum_qty}/{totals.get('instances')} != {expected_instances}")
    if totals.get("line_items") != expected_types or totals.get("line_items") != len(items):
        errors.append("BOM totals.line_items mismatch")
    if totals.get("roots") != len(expected_root_ids) or totals.get("parent_links") != expected_parent_links:
        errors.append(f"BOM totals hierarchy roots/parent_links {totals.get('roots')}/{totals.get('parent_links')} != {len(expected_root_ids)}/{expected_parent_links}")
    if not close(totals.get("volume_m3"), sum_vol) or not close(sum_vol, got_vol, rel=0.005):
        errors.append("BOM total volume mismatch")
    if not close(totals.get("mass_kg"), sum_mass) or not close(sum_mass, exp_mass):
        errors.append("BOM total mass mismatch")
    for label, aggregate, reported in (
        ("by_material", agg_material, totals.get("by_material")),
        ("by_subsystem", agg_subsystem, totals.get("by_subsystem")),
    ):
        if not isinstance(reported, dict) or set(reported) != set(aggregate):
            errors.append(f"BOM totals.{label} keys mismatch")
            continue
        for key, expected in aggregate.items():
            actual = reported.get(key, {})
            if actual.get("quantity") != expected["quantity"] or not close(actual.get("volume_m3"), expected["volume_m3"]) or not close(actual.get("mass_kg"), expected["mass_kg"]):
                errors.append(f"BOM totals.{label}.{key} mismatch")
    material_mass = metrics.get("material_mass_kg")
    if not isinstance(material_mass, dict) or set(material_mass) != set(agg_material):
        errors.append("metrics.material_mass_kg keys mismatch")
    else:
        for key, expected in agg_material.items():
            if not close(material_mass.get(key), expected["mass_kg"], rel=1e-6):
                errors.append(f"metrics.material_mass_kg.{key} mismatch")
    metrics_materials = metrics.get("materials")
    material_ids = set(metrics_materials) if isinstance(metrics_materials, (dict, list)) else set()
    if material_ids != set(agg_material):
        errors.append("metrics.materials does not match BOM materials")
    subsystem_counts = metrics.get("subsystem_counts")
    if not isinstance(subsystem_counts, dict):
        errors.append("metrics.subsystem_counts is not an object")
    else:
        if sum(int(v) for v in subsystem_counts.values()) != expected_instances:
            errors.append("metrics.subsystem_counts sum != instance count")
        for key, expected in agg_subsystem.items():
            if subsystem_counts.get(key) != expected["quantity"]:
                errors.append(f"metrics.subsystem_counts.{key} mismatch")

    record["subsystems"] = sorted(subsystems)
    record["bom_mass_kg"] = round(sum_mass, 9)
    meta = None
    if meta_path is not None:
        try:
            meta = read_json(meta_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"assembly-meta.json unreadable: {exc}")
    if isinstance(meta, dict):
        if meta.get("roots") != len(expected_root_ids) or meta.get("parent_links") != expected_parent_links or meta.get("max_depth") != expected_max_depth:
            errors.append(f"assembly-meta.json hierarchy roots/parent_links/max_depth {meta.get('roots')}/{meta.get('parent_links')}/{meta.get('max_depth')} != {len(expected_root_ids)}/{expected_parent_links}/{expected_max_depth}")
    record["ok"] = not errors
    return record


def run_negative_envelope(gate_dir: Path, timeout: float) -> dict[str, Any]:
    errors: list[str] = []
    record: dict[str, Any] = {"name": "A_envelope_scale_cheat", "ok": False, "errors": errors}
    spec = read_json(ROOT / "schemas/examples/assemblies/car.json")
    spec["envelope_m"]["length"] = 4.0
    spec_path = gate_dir / "negative" / "car_short_envelope.json"
    write_json(spec_path, spec)
    out_dir = gate_dir / "negative" / "envelope_scale_cheat"
    run = run_cli(spec_path, out_dir, gate_dir / "logs", "negative_a", timeout)
    record.update({"exit_code": run["returncode"], "elapsed_s": run["elapsed_s"],
                   "stderr_log": run["stderr_log"], "job": str(out_dir.relative_to(ROOT))})
    if run["returncode"] != 2:
        errors.append(f"CLI exit code {run['returncode']} (expected 2 for a failed completed evaluation)")
    manifest_path = out_dir / "assembly-manifest.json"
    if not manifest_path.is_file():
        errors.append("failed run did not write assembly-manifest.json")
        return record
    try:
        manifest = read_json(manifest_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"manifest unreadable: {exc}")
        return record
    record["overall_status"] = manifest.get("overall_status")
    record["passed"] = manifest.get("passed")
    if manifest.get("passed") is not False or manifest.get("overall_status") != "failed":
        errors.append("manifest is not a failed evaluation")
    check_stage = stage_by_name(manifest, "assembly_check")
    record["assembly_check_status"] = check_stage.get("status")
    if check_stage.get("status") != "failed":
        errors.append("assembly_check stage did not fail")
    for blocked_name in ("assembly_integrity", "assembly_interference", "assembly_kinematics", "vehicle_fea", "assembly_draw"):
        blocked = stage_by_name(manifest, blocked_name)
        if blocked.get("status") != "failed":
            errors.append(f"{blocked_name} stage was not blocked/failed after QA failure")
        blocked_checks = blocked.get("checks") if isinstance(blocked.get("checks"), list) else []
        if not any(isinstance(c, dict) and c.get("name") == "prerequisite" and c.get("passed") is False for c in blocked_checks):
            errors.append(f"{blocked_name} stage has no failed prerequisite check")
    for field in ("integrity", "interference", "kinematics", "vehicle_fea", "drawing"):
        if manifest.get(field) is not None:
            errors.append(f"failed QA run must leave {field} null")
    qa = manifest.get("qa") if isinstance(manifest.get("qa"), dict) else {}
    checks = qa.get("checks") if isinstance(qa.get("checks"), dict) else {}
    failed = sorted(k for k, v in checks.items() if v is not True)
    record["failed_checks"] = failed
    record["qa_passed"] = qa.get("passed")
    if qa.get("passed") is not False:
        errors.append("QA passed != false")
    if not ({"bounds_within_envelope", "scale_match"} & set(failed)):
        errors.append("neither bounds_within_envelope nor scale_match failed")
    record["ok"] = not errors
    return record


def run_negative_validation(gate_dir: Path, timeout: float, label: str, mutate) -> dict[str, Any]:
    errors: list[str] = []
    record: dict[str, Any] = {"name": label, "ok": False, "errors": errors}
    spec = read_json(ROOT / "schemas/examples/assemblies/car.json")
    mutate(spec)
    spec_path = gate_dir / "negative" / f"{label}.json"
    write_json(spec_path, spec)
    out_dir = gate_dir / "negative" / label
    run = run_cli(spec_path, out_dir, gate_dir / "logs", label, timeout)
    record.update({"exit_code": run["returncode"], "elapsed_s": run["elapsed_s"],
                   "stderr_log": run["stderr_log"], "job": str(out_dir.relative_to(ROOT))})
    if run["returncode"] != 1:
        errors.append(f"CLI exit code {run['returncode']} (expected 1 for invalid input)")
    if (out_dir / "assembly-manifest.json").exists():
        errors.append("invalid input wrote a manifest; must fail before evaluation")
    code = None
    try:
        error = json.loads(run["stderr"].strip())
        code = (error.get("error") or {}).get("code")
    except Exception:  # noqa: BLE001
        errors.append("stderr did not contain a JSON error object")
    record["error_code"] = code
    if not isinstance(code, str) or not code:
        errors.append("stderr JSON error has no error.code")
    record["ok"] = not errors
    return record


def run_negative_check(gate_dir: Path, timeout: float, pack_records: list[dict[str, Any]]) -> dict[str, Any]:
    errors: list[str] = []
    record: dict[str, Any] = {"name": "D_independent_check_rejects_mismatched_step", "ok": False, "errors": errors}
    source_pack = next((r["pack"] for r in pack_records if r.get("pack") == "bicycle" and r.get("ok")), None)
    if source_pack is None:
        source_pack = next((r["pack"] for r in pack_records if r.get("ok")), None)
    if source_pack is None:
        errors.append("no passing pack STEP is available for the mismatch test")
        return record
    source_job = RUN_ROOT / source_pack
    source_manifest = read_json(source_job / "assembly-manifest.json")
    step_path = find_artifact(source_job, source_manifest, "assembly.step")
    if step_path is None:
        errors.append(f"cannot locate assembly.step in {source_pack} job")
        return record
    bad_spec = read_json(ROOT / "schemas/examples/assemblies/car.json")
    if source_pack == "car":
        bad_spec["envelope_m"]["length"] = 4.0
    job = fresh_dir(gate_dir / "negative" / "check_mismatch")
    shutil.copyfile(step_path, job / "assembly.step")
    request = {
        "schema": "loop.adapter-request.v1",
        "request_id": str(uuid.uuid4()),
        "adapter": "assembly_check",
        "input": {"assembly_spec": bad_spec},
    }
    request_path = job / "request.json"
    write_json(request_path, request)
    script = ROOT / "adapters" / "assembly_check" / "adapter.py"
    started = time.perf_counter()
    proc = subprocess.run(
        [PYTHON, str(script), "--request", str(request_path), "--out", str(job)],
        cwd=str(ROOT), env=base_env(), capture_output=True, text=True, timeout=timeout, check=False,
    )
    elapsed = time.perf_counter() - started
    (gate_dir / "logs" / "negative_d.stderr.log").write_text(proc.stderr, encoding="utf-8")
    record.update({"source_pack": source_pack, "checked_against_spec": "car.json (mismatched)",
                   "returncode": proc.returncode, "elapsed_s": round(elapsed, 3),
                   "job": str(job.relative_to(ROOT))})
    if proc.returncode != 0:
        errors.append(f"assembly_check process exited {proc.returncode}; expected 0 with failed result.json")
    try:
        result = read_json(job / "result.json")
    except Exception as exc:  # noqa: BLE001
        errors.append(f"result.json unreadable: {exc}")
        return record
    record["adapter_status"] = result.get("status")
    record["adapter_error_code"] = (result.get("error") or {}).get("code")
    if result.get("status") != "failed":
        errors.append("assembly_check did not return status=failed")
    if record["adapter_error_code"] != "assembly_qa_failed":
        errors.append(f"error code {record['adapter_error_code']!r} != assembly_qa_failed")
    try:
        qa = read_json(job / "assembly-qa.json")
    except Exception as exc:  # noqa: BLE001
        errors.append(f"assembly-qa.json unreadable: {exc}")
        return record
    checks = qa.get("checks") if isinstance(qa.get("checks"), dict) else {}
    failed = sorted(k for k, v in checks.items() if v is not True)
    record["qa_passed"] = qa.get("passed")
    record["failed_checks"] = failed
    if qa.get("passed") is not False:
        errors.append("QA passed != false for mismatched STEP/spec")
    if not ({"solid_count_match", "bounds_within_envelope", "scale_match", "volume_match"} & set(failed)):
        errors.append("mismatch did not fail solid count, bounds, scale, or volume")
    record["ok"] = not errors
    return record


def run_negative_overlap(gate_dir: Path, timeout: float) -> dict[str, Any]:
    """A deliberately overlapping pack variant must fail closed at interference."""
    errors: list[str] = []
    record: dict[str, Any] = {"name": "E_overlap_fails_closed", "ok": False, "errors": errors}
    spec = read_json(ROOT / "schemas/examples/assemblies/bicycle.json")
    target = next(c for c in spec["components"] if c.get("id") == "brakes.caliper_front")
    target["position_m"] = [1.46, 0.0, 0.34]
    target["rotation_deg"] = [0.0, 0.0, 0.0]
    spec_path = gate_dir / "negative" / "overlap_fails_closed.json"
    write_json(spec_path, spec)
    out_dir = gate_dir / "negative" / "overlap_fails_closed"
    run = run_cli(spec_path, out_dir, gate_dir / "logs", "negative_e", timeout)
    record.update({"exit_code": run["returncode"], "elapsed_s": run["elapsed_s"],
                   "stderr_log": run["stderr_log"], "job": str(out_dir.relative_to(ROOT))})
    if run["returncode"] != 2:
        errors.append(f"CLI exit code {run['returncode']} (expected 2 for a failed completed evaluation)")
    manifest_path = out_dir / "assembly-manifest.json"
    if not manifest_path.is_file():
        errors.append("failed run did not write assembly-manifest.json")
        return record
    try:
        manifest = read_json(manifest_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"manifest unreadable: {exc}")
        return record
    record["overall_status"] = manifest.get("overall_status")
    record["passed"] = manifest.get("passed")
    if manifest.get("passed") is not False or manifest.get("overall_status") != "failed":
        errors.append("manifest is not a failed evaluation")
    violations = manifest.get("violations") if isinstance(manifest.get("violations"), list) else []
    if not any("assembly_interference" in str(v) for v in violations):
        errors.append(f"manifest violations do not mention assembly_interference: {violations}")
    statuses = {s.get("name"): s.get("status") for s in manifest.get("stages", []) if isinstance(s, dict)}
    record["stage_statuses"] = statuses
    for stage_name in ("assembly_build", "assembly_check", "assembly_integrity"):
        if statuses.get(stage_name) != "passed":
            errors.append(f"stage {stage_name} did not pass before interference: {statuses.get(stage_name)!r}")
    if statuses.get("assembly_interference") != "failed":
        errors.append(f"assembly_interference did not fail closed: {statuses.get('assembly_interference')!r}")
    interference = manifest.get("interference") if isinstance(manifest.get("interference"), dict) else {}
    checks = interference.get("checks") if isinstance(interference.get("checks"), dict) else {}
    summary = interference.get("summary") if isinstance(interference.get("summary"), dict) else {}
    pairs = interference.get("pairs") if isinstance(interference.get("pairs"), list) else []
    record["failed_checks"] = sorted(k for k, v in checks.items() if v is not True)
    record["interference_pairs"] = summary.get("interference_pairs")
    record["total_overlap_volume_m3"] = summary.get("total_overlap_volume_m3")
    if interference.get("passed") is not False:
        errors.append(f"interference passed must be false, got {interference.get('passed')!r}")
    if checks.get("mapped_solids") is not True or checks.get("prefilter_complete") is not True or checks.get("no_interference") is not False:
        errors.append(f"interference checks wrong: {checks}")
    if not isinstance(summary.get("interference_pairs"), int) or isinstance(summary.get("interference_pairs"), bool) or summary.get("interference_pairs", 0) <= 0:
        errors.append(f"interference_pairs must be positive, got {summary.get('interference_pairs')!r}")
    if not finite(summary.get("total_overlap_volume_m3")) or float(summary.get("total_overlap_volume_m3", 0.0)) <= 0.0:
        errors.append(f"total_overlap_volume_m3 must be positive, got {summary.get('total_overlap_volume_m3')!r}")
    if not pairs:
        errors.append("interference pairs list is empty despite positive overlap")
    record["ok"] = not errors
    return record


def collision_free_fixture() -> dict[str, Any]:
    """Small collision-free car-class pack for the MCP repair loop.

    The five benchmark packs are also clash-free; this synthetic fixture stays
    small and fast for the too-short-envelope -> repair sequence. All solids are
    separated by gap.
    """
    wheel_params = {
        "hub_diameter_m": 0.12, "hub_width_m": 0.14, "outer_diameter_m": 0.66,
        "rim_diameter_m": 0.43, "rim_inner_diameter_m": 0.38, "rim_width_m": 0.19,
        "spoke_count": 5, "spoke_depth_m": 0.05, "spoke_width_m": 0.035,
        "tire_thickness_m": 0.012, "width_m": 0.22,
    }
    components: list[dict[str, Any]] = [
        {
            "id": "body.lower_shell", "name": "Lower reference plate", "part_number": "FIX-0001",
            "subsystem": "body", "kind": "box", "material_id": "aluminum_6061_t6",
            "parameters": {"size_m": [4.6, 1.8, 0.02]},
            "position_m": [2.31, 0.0, 0.02], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
        },
        {
            "id": "body.upper_shell", "name": "Upper reference plate", "part_number": "FIX-0002",
            "subsystem": "body", "kind": "box", "material_id": "aluminum_6061_t6",
            "parameters": {"size_m": [4.6, 1.8, 0.02]},
            "position_m": [2.31, 0.0, 1.39], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
            "parent": "body.lower_shell",
        },
        {
            "id": "body.crossmember", "name": "Reference crossmember", "part_number": "FIX-0003",
            "subsystem": "body", "kind": "rod", "material_id": "steel_1018_nominal",
            "parameters": {"start_m": [0.2, 0.0, 0.2], "end_m": [4.4, 0.0, 0.2], "diameter_m": 0.04},
            "position_m": [0.0, 0.0, 0.0], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
            "parent": "body.lower_shell",
        },
    ]
    # Beam-like structural rails and crossmembers so the car-class STEP FEA
    # model has a real load path. They sit above the floor plate and below the
    # roof plate, with small gaps from other solids (collision-free).
    for side, y in (("left", -0.50), ("right", 0.50)):
        components.append({
            "id": f"body.rail_{side}", "name": f"Reference frame rail {side}",
            "part_number": f"FIX-100{0 if side == 'left' else 1}", "subsystem": "body",
            "kind": "box", "material_id": "aluminum_6061_t6",
            "parameters": {"size_m": [3.8, 0.08, 0.12]},
            "position_m": [2.3, y, 0.35], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
            "parent": "body.lower_shell",
        })
    for index, x in enumerate((0.925, 2.275, 3.625)):
        components.append({
            "id": f"body.crossmember_{index}", "name": f"Reference frame crossmember {index}",
            "part_number": f"FIX-110{index}", "subsystem": "body",
            "kind": "box", "material_id": "aluminum_6061_t6",
            "parameters": {"size_m": [0.08, 1.10, 0.08]},
            "position_m": [x, 0.0, 0.46], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
            "parent": "body.lower_shell",
        })
    for index, (x, y) in enumerate(((1.1, -0.72), (3.4, -0.72), (1.1, 0.72), (3.4, 0.72))):
        wheel = {
            "id": f"wheels.wheel_{index}", "name": f"Reference wheel {index}",
            "part_number": f"FIX-01{index:02d}", "subsystem": "wheels", "kind": "wheel",
            "material_id": "rubber_tire", "parameters": dict(wheel_params),
            "position_m": [x, y, 0.37], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 1, "offset_m": [0.0, 0.0, 0.0]},
        }
        if index > 0:
            wheel["parent"] = "wheels.wheel_0"
        components.append(wheel)
    rows = {
        "suspension": (-0.45, 0.20), "steering": (-0.27, 0.35),
        "powertrain": (-0.09, 0.50), "cabin": (0.09, 0.65),
        "electrical": (0.27, 0.80), "thermal": (0.45, 0.95),
    }
    part_number = 200
    for subsystem, (y, z) in rows.items():
        components.append({
            "id": f"{subsystem}.reference_blocks", "name": f"Reference {subsystem} blocks",
            "part_number": f"FIX-{part_number:04d}", "subsystem": subsystem,
            "kind": "box", "material_id": "aluminum_6061_t6",
            "parameters": {"size_m": [0.18, 0.12, 0.08]},
            "position_m": [0.25, y, z], "rotation_deg": [0.0, 0.0, 0.0],
            "pattern": {"count": 10, "offset_m": [0.45, 0.0, 0.0]},
        })
        part_number += 1
    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "fixture-clash-free-01",
        "vehicle_class": "car",
        "designation": "Clash-free MCP loop fixture",
        "description": "Synthetic collision-free car-class fixture used only to exercise the real MCP repair loop.",
        "envelope_m": {"length": 4.62, "width": 1.81, "height": 1.41},
        "mass_budget_kg": 2000.0,
        "components": components,
    }


def run_mcp_loop(gate_dir: Path, timeout: float, require_revision: bool = True) -> dict[str, Any]:
    errors: list[str] = []
    summary_path = gate_dir / "mcp_loop_summary.json"
    fixture_path = gate_dir / "fixture_collision_free_car.json"
    fixture = collision_free_fixture()
    write_json(fixture_path, fixture)
    record: dict[str, Any] = {"name": "E_mcp_assembly_loop", "ok": False, "errors": errors,
                              "summary_path": str(summary_path.relative_to(ROOT)),
                              "fixture": str(fixture_path.relative_to(ROOT))}
    cmd = [
        PYTHON, str(ROOT / "examples/assembly_loop_agent.py"),
        "--spec", str(fixture_path),
        "--sessions-dir", str(gate_dir / "sessions"),
        "--summary-out", str(summary_path),
        "--timeout", "420",
    ]
    if require_revision:
        cmd.append("--require-revision")
    started = time.perf_counter()
    proc = subprocess.run(cmd, cwd=str(ROOT), env=base_env(), capture_output=True, text=True,
                          timeout=max(480.0, timeout + 180.0), check=False)
    elapsed = time.perf_counter() - started
    (gate_dir / "logs" / "mcp_loop.stdout.log").write_text(proc.stdout, encoding="utf-8")
    (gate_dir / "logs" / "mcp_loop.stderr.log").write_text(proc.stderr, encoding="utf-8")
    record.update({"returncode": proc.returncode, "elapsed_s": round(elapsed, 3)})
    if proc.returncode != 0:
        errors.append(f"assembly_loop_agent exit code {proc.returncode}")
    if not summary_path.is_file():
        errors.append("assembly_loop_agent summary is missing")
        return record
    try:
        summary = read_json(summary_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"summary unreadable: {exc}")
        return record
    attempts = summary.get("attempts") if isinstance(summary.get("attempts"), list) else []
    record["attempt_count"] = len(attempts)
    record["attempt_statuses"] = [a.get("manifest_status") for a in attempts if isinstance(a, dict)]
    record["attempt_labels"] = [a.get("label") for a in attempts if isinstance(a, dict)]
    record["final_manifest_path"] = summary.get("final_manifest_path")
    record["error"] = summary.get("error")
    if summary.get("ok") is not True:
        errors.append(f"agent did not succeed: {summary.get('error')}")
    if summary.get("failed_cache_verified") is not True:
        errors.append("the repeated failed spec did not return a verified cached failed manifest")
    if int(summary.get("completed_evaluations", 0)) < 2:
        errors.append(
            f"expected at least two real evaluations, got {summary.get('completed_evaluations')!r}"
        )
    if attempts:
        first = attempts[0] if isinstance(attempts[0], dict) else {}
        last = attempts[-1] if isinstance(attempts[-1], dict) else {}
        if first.get("passed") is not False or first.get("manifest_status") != "failed":
            errors.append("first evaluation was not a failed manifest")
        if last.get("passed") is not True or last.get("manifest_status") != "passed":
            errors.append("last evaluation was not a passed manifest")
    final_manifest = summary.get("final_manifest") if isinstance(summary.get("final_manifest"), dict) else {}
    if final_manifest.get("passed") is not True or final_manifest.get("overall_status") != "passed":
        errors.append("final manifest is not passed")
    if final_manifest.get("violations"):
        errors.append(f"final manifest has violations: {final_manifest.get('violations')}")
    manifest_path = summary.get("final_manifest_path")
    if not manifest_path or not Path(manifest_path).is_file():
        errors.append(f"final manifest path missing on disk: {manifest_path!r}")
    else:
        try:
            on_disk = read_json(Path(manifest_path))
        except Exception as exc:  # noqa: BLE001
            errors.append(f"final manifest unreadable: {exc}")
        else:
            if on_disk.get("passed") is not True or on_disk.get("overall_status") != "passed":
                errors.append("final manifest on disk is not passing")
            errors.extend(verify_artifacts(Path(manifest_path).parent, on_disk))
    record["ok"] = not errors
    return record


def write_report(results: dict[str, Any]) -> None:
    overall = results["overall"]
    lines = [
        "# Assembly gate results (G6)", "",
        f"Generated: {results['generated_at']}  ",
        f"Overall: **{'PASS' if overall['passed'] else 'FAIL'}** "
        f"({overall['packs_passed']}/{overall['packs_total']} packs, "
        f"{overall['negatives_passed']}/{overall['negatives_total']} negatives, "
        f"MCP loop = {overall['mcp_loop']}).", "",
        "## Commands", "", "```bash",
        "LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \\",
        "  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py",
        "/tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py --report-only",
        "```", "",
        "## Vehicle packs (real CLI; all seven stages including interference must pass)", "",
        "| Pack | Result | Types / inst. | Extents L x W x H (m) | Mass / budget (kg) | Vol rel err | Integrity mass rel err | CoG x,y,z (m) | Hierarchy roots/links/depth | Joints/mobility | Interference pairs / overlap m^3 | Drawing | STEP MB | Time (s) |",
        "| --- | --- | ---: | --- | --- | ---: | ---: | --- | --- | --- | --- | --- | ---: | ---: |",
    ]
    for pack in results.get("packs", []):
        ext = pack.get("extents_m") or {}
        ext_text = " x ".join(f"{float(ext[k]):.3f}" for k in ("length", "width", "height") if finite(ext.get(k))) or "-"
        mass_text = "-"
        if finite(pack.get("mass_kg")) and finite(pack.get("mass_budget_kg")):
            mass_text = f"{float(pack['mass_kg']):.1f} / {float(pack['mass_budget_kg']):.1f}"
        vol = pack.get("volume_relative_error")
        step_mb = f"{float(pack['step_bytes']) / 1e6:.2f}" if finite(pack.get("step_bytes")) else "-"
        int_vol = pack.get("integrity_mass_relative_error")
        cog = pack.get("center_of_mass_m")
        cog_text = ", ".join(f"{float(v):.3f}" for v in cog) if isinstance(cog, list) and all(finite(v) for v in cog) else "-"
        hierarchy = pack.get("hierarchy") or {}
        hierarchy_text = f"{len(hierarchy.get('roots', []))}/{hierarchy.get('parent_links', '-')}/{hierarchy.get('max_depth', '-')}" if hierarchy else "-"
        drawing = pack.get("drawing") or {}
        drawing_text = f"{drawing.get('scale', '-')}, {len(drawing.get('views', []))} views, {drawing.get('visible_paths', '-')} paths, checker={drawing.get('checker_approval', '-')}" if drawing else "-"
        kin = pack.get("kinematics") or {}
        kin_exp = kin.get("expected") if isinstance(kin.get("expected"), dict) else {}
        kin_text = f"{kin_exp.get('explicit_joints', '-')}/{kin_exp.get('mobility', '-')}" if kin_exp else "-"
        intf = pack.get("interference") or {}
        intf_text = f"{intf.get('interference_pairs', '-')} / {float(intf['total_overlap_volume_m3']):.6f}" if finite(intf.get("total_overlap_volume_m3")) else "-"
        result_text = "accepted (all seven stages passed)" if pack.get("ok") else "FAIL"
        lines.append(
            f"| `{pack.get('pack')}` | {result_text} | {pack.get('component_types', '-')} / "
            f"{pack.get('instance_count', '-')} | {ext_text} | {mass_text} | "
            f"{f'{float(vol)*100:.3f}%' if finite(vol) else '-'} | "
            f"{f'{float(int_vol)*100:.3f}%' if finite(int_vol) else '-'} | {cog_text} | {hierarchy_text} | "
            f"{kin_text} | {intf_text} | {drawing_text} | {step_mb} | {pack.get('elapsed_s', '-')} |"
        )
    lines += ["", "## Negative tests", "", "| Test | Result | Evidence |", "| --- | --- | --- |"]
    for item in results.get("negative_tests", []):
        evidence = (
            f"exit {item.get('exit_code')}; status {item.get('overall_status')}; "
            f"failed checks {item.get('failed_checks')}; error {item.get('error_code') or item.get('adapter_error_code')}"
        )
        lines.append(f"| `{item.get('name')}` | {'pass' if item.get('ok') else 'FAIL'} | {evidence} |")
    mcp = results.get("mcp_loop") or {}
    lines += [
        "", "## MCP assembly loop", "",
        f"- Result: **{'pass' if mcp.get('ok') else 'FAIL'}**" + (f" ({mcp.get('status')})" if mcp.get("status") else ""),
        f"- Evaluations: {mcp.get('attempt_count', '-')}; manifest statuses: {mcp.get('attempt_statuses', '-')}",
        f"- Fixture: `{mcp.get('fixture', '-')}` (collision-free car-class fixture).",
        f"- Rail: too-short fixture envelope -> failed QA -> repaired envelope -> passing seven-stage manifest.",
        f"- Error: {mcp.get('error') or 'none'}", "",
        "## Criteria", "",
    ]
    for gate, text in results.get("criteria", {}).items():
        lines.append(f"- **{gate}**: {text}")
    lines += ["", "## Limits and honest notes", ""]
    for limit in results.get("limits", []):
        lines.append(f"- {limit}")
    lines.append("")
    REPORT_PATH.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-only", action="store_true")
    parser.add_argument("--packs", default=",".join(ALL_PACKS))
    parser.add_argument("--skip-mcp", action="store_true")
    parser.add_argument("--timeout", type=float, default=2400.0, help="per-CLI-run timeout in seconds (A380 motion/FEA/drawing scans are slow)")
    args = parser.parse_args()

    if args.report_only:
        results = read_json(RESULTS_PATH)
        write_report(results)
        print(json.dumps(results["overall"], indent=2))
        return 0

    selected = [name.strip() for name in args.packs.split(",") if name.strip()]
    unknown = [name for name in selected if name not in PACK_FILES]
    if unknown:
        print(f"unknown packs: {', '.join(unknown)}", file=sys.stderr)
        return 2
    if not BINARY.is_file():
        print(f"missing CLI binary: {BINARY}; run scripts/setup_toolchain.sh and rebuild", file=sys.stderr)
        return 1
    help_proc = subprocess.run([str(BINARY), "evaluate-assembly", "--help"], cwd=str(ROOT),
                               capture_output=True, text=True, timeout=30, check=False)
    if help_proc.returncode != 0:
        print("loop-engine does not support evaluate-assembly yet; rebuild after integration", file=sys.stderr)
        return 1

    gate_dir = fresh_dir(RUN_ROOT)
    (gate_dir / "logs").mkdir(parents=True, exist_ok=True)
    pack_results: list[dict[str, Any]] = []
    for name in selected:
        spec_path = ROOT / "schemas" / "examples" / "assemblies" / PACK_FILES[name]
        out_dir = gate_dir / name
        try:
            spec = read_json(spec_path)
            run = run_cli(spec_path, out_dir, gate_dir / "logs", name, args.timeout)
            record = validate_pack(name, spec, out_dir, run)
        except subprocess.TimeoutExpired:
            record = {"pack": name, "ok": False, "errors": [f"CLI timed out after {args.timeout} s"]}
        except Exception as exc:  # noqa: BLE001
            record = {"pack": name, "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
        pack_results.append(record)
        write_json(out_dir / "gate6-record.json", record)
        print(f"[G6] pack {name}: {'pass' if record.get('ok') else 'FAIL'} "
              f"({record.get('elapsed_s', '?')} s) {record.get('errors') or ''}", flush=True)

    negatives: list[dict[str, Any]] = []
    for fn, label in (
        (lambda: run_negative_envelope(gate_dir, args.timeout), "A_envelope_scale_cheat"),
        (lambda: run_negative_validation(gate_dir, args.timeout, "B_missing_subsystem",
                                         lambda s: s.__setitem__("components", [c for c in s["components"] if c.get("subsystem") != "thermal"])), "B_missing_subsystem"),
        (lambda: run_negative_validation(gate_dir, args.timeout, "C_duplicate_id",
                                         lambda s: s["components"][1].__setitem__("id", s["components"][0]["id"])), "C_duplicate_id"),
    ):
        try:
            record = fn()
        except subprocess.TimeoutExpired:
            record = {"name": label, "ok": False, "errors": [f"CLI timed out after {args.timeout} s"]}
        except Exception as exc:  # noqa: BLE001
            record = {"name": label, "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
        negatives.append(record)
        print(f"[G6] negative {label}: {'pass' if record.get('ok') else 'FAIL'} {record.get('errors') or ''}", flush=True)
    try:
        record = run_negative_check(gate_dir, args.timeout, pack_results)
    except subprocess.TimeoutExpired:
        record = {"name": "D_independent_check_rejects_mismatched_step", "ok": False, "errors": ["adapter timed out"]}
    except Exception as exc:  # noqa: BLE001
        record = {"name": "D_independent_check_rejects_mismatched_step", "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
    negatives.append(record)
    print(f"[G6] negative D: {'pass' if record.get('ok') else 'FAIL'} {record.get('errors') or ''}", flush=True)
    try:
        record = run_negative_overlap(gate_dir, args.timeout)
    except subprocess.TimeoutExpired:
        record = {"name": "E_overlap_fails_closed", "ok": False, "errors": [f"CLI timed out after {args.timeout} s"]}
    except Exception as exc:  # noqa: BLE001
        record = {"name": "E_overlap_fails_closed", "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
    negatives.append(record)
    print(f"[G6] negative E: {'pass' if record.get('ok') else 'FAIL'} {record.get('errors') or ''}", flush=True)

    if args.skip_mcp:
        mcp = {"name": "E_mcp_assembly_loop", "ok": False, "status": "skipped",
               "error": "--skip-mcp was used; the gate is incomplete", "errors": ["skipped by --skip-mcp"]}
    else:
        try:
            mcp = run_mcp_loop(gate_dir, args.timeout)
        except subprocess.TimeoutExpired:
            mcp = {"name": "E_mcp_assembly_loop", "ok": False, "errors": ["MCP loop timed out"]}
        except Exception as exc:  # noqa: BLE001
            mcp = {"name": "E_mcp_assembly_loop", "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
    print(f"[G6] MCP loop: {'pass' if mcp.get('ok') else 'FAIL'} {mcp.get('errors') or ''}", flush=True)

    full_pack_set = set(selected) == set(ALL_PACKS)
    packs_ok = all(r.get("ok") for r in pack_results)
    negatives_ok = all(r.get("ok") for r in negatives)
    mcp_ok = bool(mcp.get("ok"))
    overall_passed = bool(full_pack_set and len(pack_results) == len(ALL_PACKS) and packs_ok and negatives_ok and mcp_ok)
    generated_at = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    results = {
        "schema": "loop.assembly-gate-results.v2",
        "generated_at": generated_at,
        "overall": {
            "passed": overall_passed,
            "packs_passed": sum(1 for r in pack_results if r.get("ok")),
            "packs_total": len(pack_results),
            "all_five_packs_run": full_pack_set,
            "negatives_passed": sum(1 for r in negatives if r.get("ok")),
            "negatives_total": len(negatives),
            "mcp_loop": "passed" if mcp_ok else ("skipped" if mcp.get("status") == "skipped" else "failed"),
            "packs_ok": packs_ok,
            "negatives_ok": negatives_ok,
            "mcp_loop_ok": mcp_ok,
        },
        "criteria": {
            "G6.1": "Five to-scale vehicle packs (bicycle, car, truck, Boeing 757-200, Airbus A380-800) build through the real CLI. All seven stages pass, including assembly_interference with zero interference pairs, zero overlap volume, zero missing required mates, and classified contacts; every manifest is passed with no violations; all 11 artifacts exist and every hash verifies. This gate asserts default interference mode (full_exact_scan=false) and does not claim full pairwise clearance or human approval; strict-mode evidence is recorded separately by tests/gates/run_strict_interference.py.",
            "G6.2": "Independent STEP re-import QA passes all 9 checks; extents match envelope within [0.98, 1.002]; total volume within 0.5%; BOM mass within budget; BOM/meta hierarchy (parent, roots, parent_links, max_depth) and subsystem arithmetic agree with the spec and manifest.",
            "G6.3": "A valid spec with a too-short envelope fails QA (exit 2), blocks integrity/interference/kinematics/vehicle_fea/draw and leaves their records null; missing-subsystem and duplicate-id specs fail closed (exit 1, no manifest); independent check rejects a STEP/spec mismatch; a deliberately overlapping bicycle variant fails closed at assembly_interference with positive pairs and overlap volume, and the manifest is failed with an interference violation.",
            "G6.4": "Independent assembly_integrity maps every solid in order, checks five integrity checks (all true), measured/BOM mass within 0.5%, CoG inside envelope, finite symmetric positive inertia, exactly one root per subsystem and exact hierarchy counts; manifest metrics agree with the artifact. Spec hierarchy depth is at least three.",
            "G6.5": "assembly_draw emits SVG, PDF, and JSON from real STEP hidden-line TOP/SIDE/FRONT views plus a real centre-plane section view; drawing schema, title block, BOM summary, extents, instance/subsystem totals, three reference-only overall dimensions matching step extents and independently re-measured in a fresh subprocess (SHA and solid-count checks), reference-only datum/GD&T frames, deterministic reference tolerance stack-up, checker approval PENDING, NOT FOR MANUFACTURE warning, and file sizes pass; manifest drawing agrees with the artifact.",
            "G6.6": "assembly_kinematics passes topology and ROM checks for all explicit joints, matches independently computed instance count, joint counts, mobility, and hierarchy depth, and reports STEP motion geometry checked, zero collision pairs, and a finite non-negative clearance estimate.",
            "G6.7": "vehicle_fea passes model_valid, solved_all_cases, reaction_balance, finite_results, stress_screen, buckling_screen, and modal_results from STEP-derived members; summary masses agree with BOM within 0.5%; manifest metrics match worst load-case safety factor and maximum displacement. This is coarse frame screening, not certification FEA.",
            "G6.8": "A real MCP client opens a bounded assembly session, sends the collision-free fixture with a too-short envelope, receives a failed manifest, repairs the envelope, receives a passing seven-stage manifest, repeats the repaired spec for a cache hit without spending an attempt, and finalizes the verified manifest.",
        },
        "packs": pack_results,
        "negative_tests": negatives,
        "mcp_loop": mcp,
        "limits": LIMITS,
    }
    write_json(RESULTS_PATH, results)
    write_report(results)
    print(json.dumps(results["overall"], indent=2))
    return 0 if overall_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
