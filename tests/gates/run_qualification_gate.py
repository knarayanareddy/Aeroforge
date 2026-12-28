#!/usr/bin/env python3
"""Real Gate G7 harness: qualify one plate component from each vehicle pack.

For each of the five packs, find the `mounting_plate` component and run the
real `loop-engine qualify-component` CLI, which executes the full eight-stage
plate loop (CAD build, independent QA, coarse/fine FEA, mesh convergence,
constraints, drawing, CAM) on that component. All artifacts are hashed and
checked. This is component screening under the generic plate load case, not a
vehicle load case and not a human-approved manufacturing release.

  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py

Results: tests/gates/qualification_results.json and
tests/gates/QUALIFICATION_GATE.md.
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
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
BINARY = ROOT / "target" / "release" / "loop-engine"
PYTHON = "/tmp/loop-tools/gate0-env/bin/python"
PYTHON_LIB = "/tmp/loop-tools/gate0-env/lib"
RUN_ROOT = ROOT / ".runs" / "gates" / "g7"
RESULTS_PATH = ROOT / "tests" / "gates" / "qualification_results.json"
REPORT_PATH = ROOT / "tests" / "gates" / "QUALIFICATION_GATE.md"
PACK_FILES = {
    "bicycle": "bicycle.json",
    "car": "car.json",
    "truck": "truck.json",
    "boeing_757_200": "boeing_757_200.json",
    "airbus_a380_800": "airbus_a380_800.json",
}
ALL_PACKS = list(PACK_FILES)
STAGES = [
    "cad_build", "cad_check", "fea_coarse", "fea_fine",
    "mesh_convergence", "constraints", "draw", "cam",
]
PLATE_PARAMETERS = {
    "length_m": 0.12,
    "width_m": 0.08,
    "thickness_m": 0.012,
    "corner_radius_m": 0.006,
    "hole_diameter_m": 0.008,
    "hole_inset_m": 0.014,
    "hole_count": 4,
}
REQUIRED_ARTIFACTS = {
    "build-meta.json", "model.step", "geometry-qa.json", "fea-result.json",
    "cam-plan.json", "part.gcode", "stock-simulation.json", "drawing.dxf",
    "drawing.json", "drawing.pdf", "drawing.svg",
}
REQUIRED_ARTIFACT_COUNT = 12
QA_CHECKS = {
    "bounds_match", "fillets_match", "holes_match", "mass_match",
    "single_solid", "valid_solid", "volume_match",
}
ARTIFACT_STAGES = {
    "cad_build", "cad_check", "fea_coarse", "fea_fine", "draw", "cam",
}
CAM_CHECKS = {
    "cam_passed", "collision_free", "cutting_moves_within_stock",
    "finite_coordinates", "gcode_markers", "gcode_matches_plan",
    "holes_cleared", "rapid_clearance", "stock_cleared",
    "stock_removal_simulation",
}
LIMITS = [
    "Component qualification screens one plate bracket per pack under the generic plate load case (500 N tip load, nominal steel 1018 screening values). It is not a vehicle load-case analysis.",
    "Passing FEA, convergence, and constraints here does not qualify the full vehicle, the bracket's installed boundary conditions, fasteners, fatigue, buckling, or crash behavior.",
    "CAM output is not safe to cut until stock-removal and collision checks pass and a human reviews tooling, work holding, feeds, speeds, and the machine post. No human review is implied by this gate.",
    "The 12 artifacts are hashed and checked locally; the drawing and CAM apply to the selected plate component only.",
    "No pass/fail decision is made by an LLM; every gate is deterministic code.",
]


def base_env() -> dict[str, str]:
    env = dict(os.environ)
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


def close(a: Any, b: Any, *, rel: float = 1e-9, abs_tol: float = 1e-12) -> bool:
    if not finite(a) or not finite(b):
        return False
    return abs(float(a) - float(b)) <= max(abs_tol, rel * max(abs(float(a)), abs(float(b)), 1.0))


def run_qualify(spec_path: Path, out_dir: Path, log_dir: Path, tag: str, component_id: str, timeout: float) -> dict[str, Any]:
    out_dir = fresh_dir(out_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    proc = subprocess.run(
        [
            str(BINARY), "qualify-component",
            "--assembly", str(spec_path),
            "--component", component_id,
            "--out", str(out_dir),
        ],
        cwd=str(ROOT), env=base_env(), capture_output=True, text=True,
        timeout=timeout, check=False,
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


def find_artifact(run_dir: Path, manifest: dict[str, Any], suffix: str, stage: str | None = None) -> Path | None:
    for item in manifest.get("artifacts", []):
        if not isinstance(item, dict):
            continue
        rel = str(item.get("path", ""))
        if rel == suffix or rel.endswith("/" + suffix):
            if stage is not None and item.get("stage") != stage:
                continue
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
        if int(item.get("bytes", 0)) <= 0:
            errors.append(f"empty artifact: {rel}")
    return errors


def stage_by_name(manifest: dict[str, Any], name: str) -> dict[str, Any]:
    for stage in manifest.get("stages", []):
        if isinstance(stage, dict) and stage.get("name") == name:
            return stage
    return {}


def validate_qualification(name: str, spec: dict[str, Any], component: dict[str, Any], run_dir: Path, run: dict[str, Any]) -> dict[str, Any]:
    errors: list[str] = []
    record: dict[str, Any] = {
        "pack": name,
        "ok": False,
        "component_id": component.get("id"),
        "part_number": component.get("part_number"),
        "subsystem": component.get("subsystem"),
        "exit_code": run["returncode"],
        "elapsed_s": run["elapsed_s"],
        "job": str(run_dir.relative_to(ROOT)),
        "errors": errors,
    }
    if run["returncode"] != 0:
        errors.append(f"CLI exit code {run['returncode']} (expected 0)")
    manifest_path = run_dir / "manifest.json"
    if not manifest_path.is_file():
        errors.append("manifest.json is missing")
        return record
    try:
        manifest = read_json(manifest_path)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"manifest unreadable: {exc}")
        return record
    if manifest.get("schema") != "loop.manifest.v1":
        errors.append(f"manifest schema {manifest.get('schema')!r} != loop.manifest.v1")
    if manifest.get("passed") is not True or manifest.get("overall_status") != "passed":
        errors.append(f"manifest not passed: status={manifest.get('overall_status')!r} passed={manifest.get('passed')!r}")
    if manifest.get("violations"):
        errors.append(f"manifest has violations: {manifest.get('violations')}")
    if manifest.get("skipped_stages"):
        errors.append(f"manifest has skipped stages: {manifest.get('skipped_stages')}")
    style_stages = [(s.get("name"), s.get("status")) for s in manifest.get("stages", []) if isinstance(s, dict)]
    if [s[0] for s in style_stages] != STAGES:
        errors.append(f"stage order/names {style_stages} != {STAGES}")
    if any(s[1] != "passed" for s in style_stages):
        errors.append(f"not every stage passed: {style_stages}")

    errors.extend(verify_artifacts(run_dir, manifest))
    artifact_count = len(manifest.get("artifacts", [])) if isinstance(manifest.get("artifacts"), list) else 0
    record["artifact_count"] = artifact_count
    if artifact_count != REQUIRED_ARTIFACT_COUNT:
        errors.append(f"artifact count {artifact_count} != {REQUIRED_ARTIFACT_COUNT}")
    suffix_set = {
        str(item.get("path", "")).split("/")[-1]
        for item in manifest.get("artifacts", []) if isinstance(item, dict)
    }
    if suffix_set != REQUIRED_ARTIFACTS:
        errors.append(f"artifact file set {sorted(suffix_set)} != {sorted(REQUIRED_ARTIFACTS)}")
    stage_set = {
        item.get("stage") for item in manifest.get("artifacts", [])
        if isinstance(item, dict) and item.get("stage")
    }
    if stage_set != ARTIFACT_STAGES:
        errors.append(f"artifact stage set {sorted(str(s) for s in stage_set)} != {sorted(ARTIFACT_STAGES)}")

    design = manifest.get("design") if isinstance(manifest.get("design"), dict) else {}
    if design.get("schema") != "loop.design-spec.v1" or design.get("family") != "mounting_plate":
        errors.append("manifest design is not the mounting_plate design spec")
    if design.get("material_id") != "steel_1018_nominal":
        errors.append(f"manifest design material {design.get('material_id')!r} != steel_1018_nominal")
    design_params = design.get("parameters") if isinstance(design.get("parameters"), dict) else {}
    for key, expected in PLATE_PARAMETERS.items():
        actual = design_params.get(key)
        if key == "hole_count":
            if actual != expected:
                errors.append(f"design parameters.{key} {actual!r} != {expected}")
        elif not close(actual, expected, rel=0.0, abs_tol=1e-12):
            errors.append(f"design parameters.{key} {actual!r} != {expected}")

    # Independent geometry QA artifact.
    qa_path = find_artifact(run_dir, manifest, "geometry-qa.json")
    if qa_path is None:
        errors.append("geometry-qa.json artifact not found")
    else:
        try:
            qa = read_json(qa_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"geometry-qa.json unreadable: {exc}")
        else:
            if qa.get("schema") != "loop.geometry-qa.v1" or qa.get("passed") is not True:
                errors.append(f"geometry QA not passed/schema wrong: schema={qa.get('schema')!r} passed={qa.get('passed')!r}")
            qa_checks = qa.get("checks") if isinstance(qa.get("checks"), dict) else {}
            if set(qa_checks) != QA_CHECKS or any(value is not True for value in qa_checks.values()):
                errors.append(f"geometry QA checks not all true/complete: {qa_checks}")
            if qa.get("errors"):
                errors.append(f"geometry QA errors: {qa.get('errors')}")

    metrics = manifest.get("metrics") if isinstance(manifest.get("metrics"), dict) else {}
    constraints = manifest.get("constraints") if isinstance(manifest.get("constraints"), dict) else {}
    constraint_checks = manifest.get("constraint_checks") if isinstance(manifest.get("constraint_checks"), list) else []
    if not constraint_checks or any(not (isinstance(c, dict) and c.get("passed") is True) for c in constraint_checks):
        errors.append(f"constraint checks not all true: {constraint_checks}")
    constraint_stage = stage_by_name(manifest, "constraints")
    if constraint_stage.get("status") != "passed":
        errors.append("constraints stage not passed")

    sf = metrics.get("safety_factor")
    min_sf = constraints.get("min_safety_factor")
    if not finite(sf) or not finite(min_sf) or float(sf) < float(min_sf):
        errors.append(f"safety factor {sf!r} < minimum {min_sf!r} or invalid")
    max_defl = metrics.get("max_deflection_fine_m")
    defl_limit = constraints.get("max_deflection_m")
    if not finite(max_defl) or not finite(defl_limit) or float(max_defl) > float(defl_limit):
        errors.append(f"fine-mesh deflection {max_defl!r} > limit {defl_limit!r} or invalid")
    record["min_safety_factor"] = min_sf
    record["safety_factor"] = sf
    record["max_deflection_m"] = max_defl
    record["max_deflection_limit_m"] = defl_limit
    if finite(constraints.get("max_mass_kg")) and finite(metrics.get("mass_kg")) and float(metrics["mass_kg"]) > float(constraints["max_mass_kg"]):
        errors.append(f"mass {metrics.get('mass_kg')!r} exceeds limit {constraints.get('max_mass_kg')!r}")
    record["fea_max_von_mises_pa"] = metrics.get("max_von_mises_pa")
    record["reaction_balance_error_pct"] = metrics.get("reaction_balance_error_pct")

    mesh = manifest.get("mesh_convergence") if isinstance(manifest.get("mesh_convergence"), dict) else {}
    mesh_stage = stage_by_name(manifest, "mesh_convergence")
    mesh_threshold = constraints.get("max_mesh_change_pct")
    if mesh_stage.get("status") != "passed" or mesh.get("passed") is not True:
        errors.append("mesh convergence did not pass")
    for key in ("deflection_change_pct", "stress_change_pct"):
        value = mesh.get(key)
        if not finite(value) or not finite(mesh_threshold) or float(value) > float(mesh_threshold):
            errors.append(f"mesh {key} {value!r} > threshold {mesh_threshold!r} or invalid")
        record[f"mesh_{key}"] = value
    record["mesh_threshold_pct"] = mesh_threshold

    # Drawing and CAM stages: real artifacts and all stage checks true.
    draw_stage = stage_by_name(manifest, "draw")
    cam_stage = stage_by_name(manifest, "cam")
    for label, stage in (("draw", draw_stage), ("cam", cam_stage)):
        checks = stage.get("checks") if isinstance(stage.get("checks"), list) else []
        if stage.get("status") != "passed" or not checks or any(not (isinstance(c, dict) and c.get("passed") is True) for c in checks):
            errors.append(f"{label} stage failed or has failed checks: {stage.get('checks')}")
    cam_checks = {
        c.get("name"): c.get("passed") for c in (cam_stage.get("checks") or [])
        if isinstance(c, dict)
    }
    if not CAM_CHECKS <= set(cam_checks) or any(cam_checks.get(key) is not True for key in CAM_CHECKS):
        errors.append(f"CAM checks missing or not all true: {cam_checks}")
    cam_sim_path = find_artifact(run_dir, manifest, "stock-simulation.json")
    if cam_sim_path is not None:
        try:
            cam_sim = read_json(cam_sim_path)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"stock-simulation.json unreadable: {exc}")
        else:
            if cam_sim.get("passed") is not True:
                errors.append(f"stock simulation not passed: {cam_sim.get('passed')!r}")
    if metrics.get("cam_passed") is not True:
        errors.append("manifest metrics.cam_passed != true")
    record["cam_passed"] = metrics.get("cam_passed")
    record["safety_factor_ok"] = finite(sf) and finite(min_sf) and float(sf) >= float(min_sf)
    record["deflection_ok"] = finite(max_defl) and finite(defl_limit) and float(max_defl) <= float(defl_limit)
    record["mass_kg"] = metrics.get("mass_kg")
    record["ok"] = not errors
    return record


def write_report(results: dict[str, Any]) -> None:
    overall = results["overall"]
    lines = [
        "# Qualification gate results (G7)", "",
        f"Generated: {results['generated_at']}  ",
        f"Overall: **{'PASS' if overall['passed'] else 'FAIL'}** "
        f"({overall['packs_passed']}/{overall['packs_total']} packs).", "",
        "## Commands", "", "```bash",
        "LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \\",
        "  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py",
        "/tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py --report-only",
        "```", "",
        "## Component qualification (real CLI -> full eight-stage plate loop)", "",
        "| Pack | Result | Component / part | Subsystem | Stages | Artifacts | Mass (kg) | Safety factor (min) | Fine deflection mm (limit) | Mesh change defl/stress % (limit) | CAM | Time (s) |",
        "| --- | --- | --- | --- | ---: | ---: | ---: | --- | --- | --- | --- | ---: |",
    ]
    for pack in results.get("packs", []):
        sf_text = f"{float(pack['safety_factor']):.3f} (min {float(pack['min_safety_factor']):.3f})" if finite(pack.get("safety_factor")) and finite(pack.get("min_safety_factor")) else "-"
        defl_text = f"{float(pack['max_deflection_m']) * 1000:.4f} ({float(pack['max_deflection_limit_m']) * 1000:.4f})" if finite(pack.get("max_deflection_m")) and finite(pack.get("max_deflection_limit_m")) else "-"
        mesh_text = f"{float(pack['mesh_deflection_change_pct']):.3f} / {float(pack['mesh_stress_change_pct']):.3f} ({float(pack['mesh_threshold_pct']):.3f})" if finite(pack.get("mesh_deflection_change_pct")) and finite(pack.get("mesh_stress_change_pct")) and finite(pack.get("mesh_threshold_pct")) else "-"
        mass_text = f"{float(pack['mass_kg']):.3f}" if finite(pack.get("mass_kg")) else "-"
        lines.append(
            f"| `{pack.get('pack')}` | {'pass' if pack.get('ok') else 'FAIL'} | "
            f"`{pack.get('component_id', '-')}` / {pack.get('part_number', '-')} | {pack.get('subsystem', '-')} | "
            f"{len(STAGES) if pack.get('ok') else '-'} | {pack.get('artifact_count', '-')} | "
            f"{mass_text} | "
            f"{sf_text} | {defl_text} | {mesh_text} | {'pass' if pack.get('cam_passed') is True else 'FAIL'} | {pack.get('elapsed_s', '-')} |"
        )
    lines += ["", "## Criteria", ""]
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
    parser.add_argument("--timeout", type=float, default=300.0)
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
        print(f"missing CLI binary: {BINARY}", file=sys.stderr)
        return 1
    help_proc = subprocess.run(
        [str(BINARY), "qualify-component", "--help"], cwd=str(ROOT),
        capture_output=True, text=True, timeout=30, check=False,
    )
    if help_proc.returncode != 0:
        print("loop-engine does not support qualify-component; rebuild after integration", file=sys.stderr)
        return 1

    gate_dir = fresh_dir(RUN_ROOT)
    (gate_dir / "logs").mkdir(parents=True, exist_ok=True)
    pack_results: list[dict[str, Any]] = []
    for name in selected:
        spec_path = ROOT / "schemas" / "examples" / "assemblies" / PACK_FILES[name]
        out_dir = gate_dir / name
        try:
            spec = read_json(spec_path)
            plates = [
                c for c in spec.get("components", [])
                if isinstance(c, dict) and c.get("kind") == "plate"
            ]
            if len(plates) != 1:
                record = {"pack": name, "ok": False, "errors": [f"expected exactly one plate component, found {len(plates)}"]}
            else:
                component = plates[0]
                component_id = str(component.get("id"))
                record = {
                    "pack": name, "ok": False, "component_id": component_id,
                    "part_number": component.get("part_number"), "subsystem": component.get("subsystem"),
                    "errors": [],
                }
                errors: list[str] = record["errors"]
                if component.get("material_id") != "steel_1018_nominal":
                    errors.append(f"plate material {component.get('material_id')!r} != steel_1018_nominal")
                if component.get("pattern", {}).get("count", 1) != 1:
                    errors.append(f"plate pattern count {component.get('pattern', {}).get('count', 1)!r} != 1")
                params = component.get("parameters") if isinstance(component.get("parameters"), dict) else {}
                for key, expected in PLATE_PARAMETERS.items():
                    actual = params.get(key)
                    if key == "hole_count":
                        if actual != expected:
                            errors.append(f"plate parameters.{key} {actual!r} != {expected}")
                    elif not close(actual, expected, rel=0.0, abs_tol=1e-12):
                        errors.append(f"plate parameters.{key} {actual!r} != {expected}")
                if errors:
                    record["ok"] = False
                else:
                    run = run_qualify(spec_path, out_dir, gate_dir / "logs", name, component_id, args.timeout)
                    record = validate_qualification(name, spec, component, out_dir, run)
        except subprocess.TimeoutExpired:
            record = {"pack": name, "ok": False, "errors": [f"CLI timed out after {args.timeout} s"]}
        except Exception as exc:  # noqa: BLE001
            record = {"pack": name, "ok": False, "errors": [f"{type(exc).__name__}: {exc}"]}
        pack_results.append(record)
        write_json(out_dir / "gate7-record.json", record)
        print(f"[G7] pack {name}: {'pass' if record.get('ok') else 'FAIL'} "
              f"({record.get('elapsed_s', '?')} s) {record.get('errors') or ''}", flush=True)

    full_pack_set = set(selected) == set(ALL_PACKS)
    packs_ok = all(r.get("ok") for r in pack_results)
    overall_passed = bool(full_pack_set and len(pack_results) == len(ALL_PACKS) and packs_ok)
    generated_at = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    results = {
        "schema": "loop.qualification-gate-results.v1",
        "generated_at": generated_at,
        "overall": {
            "passed": overall_passed,
            "packs_passed": sum(1 for r in pack_results if r.get("ok")),
            "packs_total": len(pack_results),
            "all_five_packs_run": full_pack_set,
            "packs_ok": packs_ok,
        },
        "criteria": {
            "G7.1": "Each of the five packs exposes exactly one steel_1018_nominal mounting_plate component with the contract parameters and count 1.",
            "G7.2": "qualify-component exits 0 with a passed loop.manifest.v1; the eight plate stages run in order and pass; exactly 12 artifacts exist and every hash verifies.",
            "G7.3": "Independent geometry QA reports schema loop.geometry-qa.v1, passed=true, and all seven QA checks true; the manifest design is the exact mounting_plate design spec.",
            "G7.4": "FEA and constraints pass: safety factor >= min_safety_factor, fine-mesh deflection <= max_deflection_m, reaction balance passes, and mesh convergence change is <= max_mesh_change_pct for deflection and stress.",
            "G7.5": "Drawing and CAM stages pass; CAM checks include collision_free, stock_removal_simulation, holes_cleared, rapid_clearance, and finite coordinates; stock-simulation.json reports passed; metrics.cam_passed is true.",
        },
        "packs": pack_results,
        "limits": LIMITS,
    }
    write_json(RESULTS_PATH, results)
    write_report(results)
    print(json.dumps(results["overall"], indent=2))
    return 0 if overall_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
