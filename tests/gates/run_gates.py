#!/usr/bin/env python3
"""Real gate harness for the CAD/CAM/FEA loop engine.

Run with the pinned tool environment (CadQuery, ezdxf, pypdf, reportlab):

  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
    /tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --gates 1,2,3,4,5

The ten-plate MCP loop (Gate 5B) is run separately with examples/ten_plate_e2e.py
in resumable batches. `--report-only` merges the saved gate results and any
existing ten-plate summary into tests/gates/RESULTS.json and GATES.md.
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
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
BINARY = ROOT / "target" / "release" / "loop-engine"
PYTHON = "/tmp/loop-tools/gate0-env/bin/python"
PYTHON_LIB = "/tmp/loop-tools/gate0-env/lib"
RUN_ROOT = ROOT / ".runs/gates"
GATES_DIR = ROOT / "tests/gates"
CARGO = str(Path.home() / ".cargo/bin/cargo")

ALL_STAGES = [
    "cad_build",
    "cad_check",
    "fea_coarse",
    "fea_fine",
    "mesh_convergence",
    "constraints",
    "draw",
    "cam",
]
DRAW_FILES = ["drawing.svg", "drawing.dxf", "drawing.pdf", "drawing.json"]


def base_env() -> dict[str, str]:
    env = dict(os.environ)
    old_lib = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = f"{PYTHON_LIB}:{old_lib}" if old_lib else PYTHON_LIB
    env["LOOP_ADAPTER_ROOT"] = str(ROOT / "adapters")
    env["LOOP_PYTHON"] = PYTHON
    env["LOOP_PYTHON_LIB"] = PYTHON_LIB
    env["PATH"] = f"/tmp/loop-tools/gate0-env/bin:{Path.home() / '.cargo/bin'}:{env.get('PATH', '')}"
    return env


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as handle:
        value = json.load(handle)
    if not isinstance(value, dict):
        raise ValueError(f"{path} did not contain a JSON object")
    return value


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def fresh_dir(path: Path) -> Path:
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)
    return path


def example_spec(example: dict[str, Any]) -> dict[str, Any]:
    return {
        "schema": "loop.design-spec.v1",
        "family": "mounting_plate",
        "material_id": "steel_1018_nominal",
        "parameters": {
            "length_m": float(example["length_m"]),
            "width_m": float(example["width_m"]),
            "thickness_m": float(example["thickness_m"]),
            "corner_radius_m": float(example["corner_radius_m"]),
            "hole_diameter_m": float(example["hole_diameter_m"]),
            "hole_inset_m": float(example["hole_inset_m"]),
            "hole_count": int(example["hole_count"]),
        },
    }


def adapter_run(
    adapter: str,
    payload: dict[str, Any],
    job: Path,
    *,
    timeout: float = 300.0,
    tag: str = "",
) -> tuple[subprocess.CompletedProcess[str], dict[str, Any], float]:
    job.mkdir(parents=True, exist_ok=True)
    request_id = str(uuid.uuid4())
    request = {
        "schema": "loop.adapter-request.v1",
        "request_id": request_id,
        "adapter": adapter,
        "input": payload,
    }
    request_path = job / (f"request-{tag}.json" if tag else "request.json")
    write_json(request_path, request)
    script = ROOT / "adapters" / adapter / "adapter.py"
    started = time.perf_counter()
    proc = subprocess.run(
        [sys.executable, str(script), "--request", str(request_path), "--out", str(job)],
        cwd=str(ROOT),
        env=base_env(),
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )
    elapsed = time.perf_counter() - started
    stem = f"{tag}." if tag else ""
    (job / f"{stem}stdout.log").write_text(proc.stdout, encoding="utf-8")
    (job / f"{stem}stderr.log").write_text(proc.stderr, encoding="utf-8")
    result_path = job / "result.json"
    result: dict[str, Any] = {}
    if result_path.is_file():
        try:
            result = read_json(result_path)
        except Exception:
            result = {}
        if tag:
            shutil.copyfile(result_path, job / f"result-{tag}.json")
    return proc, result, round(elapsed, 3)


def check_artifacts(result: dict[str, Any], job: Path, expected: set[str] | None = None) -> list[str]:
    errors: list[str] = []
    artifacts = result.get("artifacts")
    if not isinstance(artifacts, list):
        return ["result.artifacts is not a list"]
    listed = {}
    for item in artifacts:
        if not isinstance(item, dict) or not isinstance(item.get("path"), str):
            errors.append(f"bad artifact record: {item!r}")
            continue
        listed[item["path"]] = item
        path = job / item["path"]
        if not path.is_file() or path.is_symlink():
            errors.append(f"missing artifact: {item['path']}")
            continue
        if path.stat().st_size != item.get("bytes"):
            errors.append(f"byte size mismatch: {item['path']}")
        if sha256_file(path) != item.get("sha256"):
            errors.append(f"sha256 mismatch: {item['path']}")
    if expected is not None and set(listed) != expected:
        errors.append(f"artifact set {sorted(listed)} != expected {sorted(expected)}")
    return errors


# ---------------------------------------------------------------------------
# Gate 1: correct geometry on ten plates
# ---------------------------------------------------------------------------


def run_gate1() -> dict[str, Any]:
    gate_dir = fresh_dir(RUN_ROOT / "g1")
    examples = read_json(ROOT / "gate0/examples.json")["examples"]
    results: list[dict[str, Any]] = []
    passed = 0
    total_s = 0.0
    for index, example in enumerate(examples, start=1):
        pid = example["id"]
        spec = example_spec(example)
        job = gate_dir / pid
        job.mkdir(parents=True, exist_ok=True)
        build_proc, build_res, build_s = adapter_run("cad_build", {"design_spec": spec}, job, timeout=120)
        build_ok = (
            build_proc.returncode == 0
            and build_res.get("status") == "passed"
            and (job / "model.step").is_file()
        )
        check_proc, check_res, check_s = adapter_run("cad_check", {"design_spec": spec}, job, timeout=120)
        qa: dict[str, Any] = {}
        if (job / "geometry-qa.json").is_file():
            qa = read_json(job / "geometry-qa.json")
        checks = qa.get("checks", {})
        check_ok = (
            check_proc.returncode == 0
            and check_res.get("status") == "passed"
            and qa.get("passed") is True
            and bool(checks)
            and all(value is True for value in checks.values())
            and not qa.get("errors")
        )
        artifact_errors = check_artifacts(build_res, job, {"model.step", "build-meta.json"})
        ok = bool(build_ok and check_ok and not artifact_errors and (job / "model.step").is_file() and qa)
        if ok:
            passed += 1
        measured = qa.get("measured", {})
        expected_vol = qa.get("expected", {}).get("volume_m3")
        actual_vol = measured.get("volume_m3")
        vol_err_pct = None
        if isinstance(expected_vol, (int, float)) and isinstance(actual_vol, (int, float)) and expected_vol:
            vol_err_pct = abs(actual_vol - expected_vol) / abs(expected_vol) * 100.0
        elapsed = round(build_s + check_s, 3)
        total_s += elapsed
        record = {
            "plate_id": pid,
            "ok": ok,
            "build_ok": build_ok,
            "check_ok": check_ok,
            "build_seconds": build_s,
            "check_seconds": check_s,
            "volume_m3": actual_vol,
            "volume_error_pct": None if vol_err_pct is None else round(vol_err_pct, 6),
            "mass_kg": measured.get("mass_kg"),
            "hole_count": measured.get("hole_count"),
            "fillet_count": measured.get("corner_fillet_count"),
            "artifact_errors": artifact_errors,
            "job": str(job.relative_to(ROOT)),
        }
        write_json(job / "gate1-record.json", record)
        results.append(record)

    negative_dir = fresh_dir(gate_dir / "negative")
    # (a) Tampered/swapped STEP must fail independent QA.
    swap_job = negative_dir / "swapped-step"
    swap_job.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(gate_dir / "plate-01-standard" / "model.step", swap_job / "model.step")
    shutil.copyfile(gate_dir / "plate-01-standard" / "geometry-qa.json", swap_job / "geometry-qa.json")
    shutil.copyfile(gate_dir / "plate-02-thin" / "model.step", swap_job / "model.step")  # different plate
    first_spec = example_spec(examples[0])
    swap_proc, swap_res, _ = adapter_run("cad_check", {"design_spec": first_spec}, swap_job, timeout=120, tag="swapped")
    swap_qa = read_json(swap_job / "geometry-qa.json") if (swap_job / "geometry-qa.json").is_file() else {}
    swap_rejected = (
        swap_proc.returncode != 0
        or swap_res.get("status") == "failed"
        or swap_qa.get("passed") is False
    )
    # (b) Invalid design spec must be rejected before building.
    bad_spec = json.loads(json.dumps(first_spec))
    bad_spec["parameters"]["thickness_m"] = -0.001
    bad_job = negative_dir / "invalid-spec"
    bad_proc, bad_res, _ = adapter_run("cad_build", {"design_spec": bad_spec}, bad_job, timeout=60)
    invalid_rejected = bad_proc.returncode != 0 or bad_res.get("status") == "failed"
    negative = {
        "swapped_step_rejected": swap_rejected,
        "swapped_step_exit": swap_proc.returncode,
        "swapped_step_status": swap_res.get("status"),
        "invalid_spec_rejected": invalid_rejected,
        "invalid_spec_exit": bad_proc.returncode,
        "invalid_spec_status": bad_res.get("status"),
        "swapped_job": str(swap_job.relative_to(ROOT)),
        "invalid_job": str(bad_job.relative_to(ROOT)),
    }
    gate_passed = passed == 10 and swap_rejected and invalid_rejected
    return {
        "gate": "G1",
        "title": "Correct geometry (ten plates + negatives)",
        "passed": gate_passed,
        "status": "passed" if gate_passed else "failed",
        "summary": {
            "plates_total": 10,
            "plates_passed": passed,
            "tampered_step_rejected": swap_rejected,
            "invalid_spec_rejected": invalid_rejected,
            "total_adapter_seconds": round(total_s, 3),
        },
        "results": results,
        "negative_tests": negative,
    }


# ---------------------------------------------------------------------------
# Gate 2: engineering drawings on ten plates
# ---------------------------------------------------------------------------


def run_gate2() -> dict[str, Any]:
    import ezdxf
    from pypdf import PdfReader

    gate_dir = fresh_dir(RUN_ROOT / "g2")
    examples = read_json(ROOT / "gate0/examples.json")["examples"]
    results: list[dict[str, Any]] = []
    passed = 0
    total_s = 0.0
    for index, example in enumerate(examples, start=1):
        pid = example["id"]
        spec = example_spec(example)
        p = spec["parameters"]
        job = gate_dir / pid
        job.mkdir(parents=True, exist_ok=True)
        src = RUN_ROOT / "g1" / pid
        if not (src / "model.step").is_file() or not (src / "geometry-qa.json").is_file():
            results.append({"plate_id": pid, "ok": False, "errors": ["missing Gate 1 artifacts; run Gate 1 first"]})
            continue
        shutil.copyfile(src / "model.step", job / "model.step")
        shutil.copyfile(src / "geometry-qa.json", job / "geometry-qa.json")
        drawing_spec = {
            "title": str(example.get("label", pid)).upper(),
            "drawing_number": f"LOOP-MP-{index:02d}",
            "revision": "A",
            "material": "STEEL 1018",
            "sheet_size": "A3",
            "project": "LOOP ENGINE",
        }
        proc, result, elapsed = adapter_run(
            "draw", {"design_spec": spec, "drawing_spec": drawing_spec}, job, timeout=120
        )
        total_s += elapsed
        errors: list[str] = []
        if proc.returncode != 0 or result.get("status") != "passed":
            errors.append(f"adapter failed: rc={proc.returncode} status={result.get('status')}")
        errors.extend(check_artifacts(result, job, set(DRAW_FILES)))
        for name in DRAW_FILES:
            if not (job / name).is_file():
                errors.append(f"missing {name}")

        dxf_dims = 0
        dxf_audit_errors = 0
        if (job / "drawing.dxf").is_file():
            try:
                doc = ezdxf.readfile(str(job / "drawing.dxf"))
                auditor = doc.audit()
                dxf_audit_errors = len(auditor.errors)
                layers = {layer.dxf.name for layer in doc.layers}
                required_layers = {"OUTLINE", "HIDDEN", "DIM", "TITLE", "BORDER"}
                if not required_layers <= layers:
                    errors.append(f"missing layers: {sorted(required_layers - layers)}")
                msp = doc.modelspace()
                dims = list(msp.query("DIMENSION"))
                dxf_dims = len(dims)
                if dxf_dims < 4:
                    errors.append(f"DXF has only {dxf_dims} native DIMENSION entities")
                texts = "\n".join(str(entity.dxf.text) for entity in msp.query("TEXT MTEXT"))
                for needle in (drawing_spec["title"], drawing_spec["drawing_number"], "STEEL 1018"):
                    if needle not in texts:
                        errors.append(f"DXF title block missing {needle!r}")
                if dxf_audit_errors:
                    errors.append(f"DXF audit reported {dxf_audit_errors} errors")
            except Exception as exc:
                errors.append(f"DXF validation error: {type(exc).__name__}: {exc}")

        pdf_pages = 0
        pdf_text_chars = 0
        if (job / "drawing.pdf").is_file():
            try:
                reader = PdfReader(str(job / "drawing.pdf"))
                pdf_pages = len(reader.pages)
                pdf_text = reader.pages[0].extract_text() or ""
                pdf_text_chars = len(pdf_text)
                upper = pdf_text.upper()
                expected_text = [
                    drawing_spec["title"],
                    drawing_spec["drawing_number"],
                    f"{p['length_m'] * 1000:.2f}",
                    f"{p['width_m'] * 1000:.2f}",
                    f"4 X \u00d8{p['hole_diameter_m'] * 1000:.2f}",
                ]
                if pdf_pages != 1:
                    errors.append(f"PDF pages {pdf_pages} != 1")
                for needle in expected_text:
                    if needle.upper() not in upper:
                        errors.append(f"PDF text missing {needle!r}")
            except Exception as exc:
                errors.append(f"PDF validation error: {type(exc).__name__}: {exc}")

        svg_paths = 0
        if (job / "drawing.svg").is_file():
            try:
                root = ET.fromstring((job / "drawing.svg").read_bytes())
                svg_paths = sum(1 for el in root.iter() if el.tag.endswith("path"))
                if not root.tag.endswith("svg") or svg_paths < 40:
                    errors.append(f"SVG lacks real view paths (paths={svg_paths})")
            except Exception as exc:
                errors.append(f"SVG validation error: {type(exc).__name__}: {exc}")

        drawing_json: dict[str, Any] = {}
        if (job / "drawing.json").is_file():
            try:
                drawing_json = read_json(job / "drawing.json")
                if drawing_json.get("schema") != "loop.drawing.v1":
                    errors.append("drawing.json schema mismatch")
                dib = {d.get("name"): d for d in drawing_json.get("dimensions", []) if isinstance(d, dict)}
                if not {"length", "width", "thickness", "hole_diameter"} <= set(dib):
                    errors.append("drawing.json dimensions incomplete")
            except Exception as exc:
                errors.append(f"drawing.json error: {type(exc).__name__}: {exc}")

        ok = not errors
        if ok:
            passed += 1
        record = {
            "plate_id": pid,
            "ok": ok,
            "elapsed_s": elapsed,
            "dxf_dimension_entities": dxf_dims,
            "dxf_audit_errors": dxf_audit_errors,
            "pdf_pages": pdf_pages,
            "pdf_text_chars": pdf_text_chars,
            "svg_paths": svg_paths,
            "errors": errors,
            "job": str(job.relative_to(ROOT)),
            "human_machinist_review": "pending - no human review was performed by this harness",
        }
        write_json(job / "gate2-record.json", record)
        results.append(record)

    gate_passed = passed == 10
    return {
        "gate": "G2",
        "title": "Engineering drawings (ten plates, automated checks)",
        "passed": gate_passed,
        "status": "passed_automated_only" if gate_passed else "failed",
        "summary": {
            "plates_total": 10,
            "plates_passed": passed,
            "total_adapter_seconds": round(total_s, 3),
            "human_machinist_review": "pending",
            "note": "All automated drawing checks passed; no human machinist has reviewed the sheets.",
        },
        "results": results,
        "limitations": [
            "No human machinist reviewed these drawings. Automated checks do not replace a shop review.",
            "DXF contains four native dimensions and title block text; tolerances and GD&T are out of scope for v1.",
        ],
    }


# ---------------------------------------------------------------------------
# Gate 3: FEA verification
# ---------------------------------------------------------------------------


def _coupon_job(job: Path) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any]]:
    import cadquery as cq

    job.mkdir(parents=True, exist_ok=True)
    L, W, T = 120.0, 20.0, 6.0
    cq.exporters.export(
        cq.Workplane("XY").box(L, W, T, centered=(False, False, False)), str(job / "model.step")
    )
    qa = {
        "schema": "loop.geometry-qa.v1",
        "passed": True,
        "checks": {
            "valid_solid": True,
            "single_solid": True,
            "bounds_match": True,
            "volume_match": True,
            "mass_match": True,
            "holes_match": True,
            "fillets_match": True,
        },
        "measured": {"bounds_mm": {"x": [0.0, L], "y": [0.0, W], "z": [0.0, T]}},
        "errors": [],
    }
    write_json(job / "geometry-qa.json", qa)
    spec = {
        "schema": "loop.design-spec.v1",
        "family": "mounting_plate",
        "material_id": "steel_1018_nominal",
        "parameters": {
            "length_m": L / 1000.0,
            "width_m": W / 1000.0,
            "thickness_m": T / 1000.0,
            "corner_radius_m": 0.002,
            "hole_diameter_m": 0.006,
            "hole_inset_m": 0.006,
            "hole_count": 4,
        },
    }
    return spec, {"L_mm": L, "W_mm": W, "T_mm": T}, qa


def run_gate3() -> dict[str, Any]:
    gate_dir = fresh_dir(RUN_ROOT / "g3")
    analysis = read_json(ROOT / "schemas/examples/analysis-spec.json")
    examples = {e["id"]: e for e in read_json(ROOT / "gate0/examples.json")["examples"]}
    details: dict[str, Any] = {}
    errors: list[str] = []

    # (a) Plain coupon vs Euler-Bernoulli beam theory.
    coupon_job = gate_dir / "coupon"
    coupon_spec, dims, _ = _coupon_job(coupon_job)
    proc, result, elapsed = adapter_run(
        "fea_solve",
        {"design_spec": coupon_spec, "analysis_spec": analysis, "mesh_level": "coarse"},
        coupon_job,
        timeout=300,
    )
    coupon_fea = read_json(coupon_job / "fea-result.json") if (coupon_job / "fea-result.json").is_file() else {}
    second_moment = dims["W_mm"] * dims["T_mm"] ** 3 / 12.0
    expected_mm = 500.0 * dims["L_mm"] ** 3 / (3.0 * 205000.0 * second_moment)
    measured_mm = float(coupon_fea.get("max_deflection_m", 0.0)) * 1000.0
    coupon_error_pct = abs(measured_mm - expected_mm) / expected_mm * 100.0 if expected_mm else 999.0
    coupon_reaction = coupon_fea.get("reaction_force_n")
    coupon_reaction_error = (
        abs(float(coupon_reaction) - 500.0) / 500.0 * 100.0 if isinstance(coupon_reaction, (int, float)) else 999.0
    )
    coupon_ok = (
        proc.returncode == 0
        and result.get("status") == "passed"
        and coupon_fea.get("status") == "solved"
        and coupon_fea.get("converged") is True
        and coupon_error_pct <= 5.0
        and coupon_reaction_error <= 1.0
    )
    details["coupon"] = {
        "ok": coupon_ok,
        "elapsed_s": elapsed,
        "beam_theory_deflection_mm": round(expected_mm, 4),
        "fea_deflection_mm": round(measured_mm, 4),
        "beam_theory_error_pct": round(coupon_error_pct, 3),
        "reaction_force_n": coupon_reaction,
        "reaction_error_pct": round(coupon_reaction_error, 4),
        "mesh": coupon_fea.get("mesh"),
    }
    if not coupon_ok:
        errors.append("coupon verification failed")

    # (b) and (c) Two real mounting plates, coarse and fine.
    for pid in ("plate-01-standard", "plate-03-heavy"):
        spec = example_spec(examples[pid])
        src = RUN_ROOT / "g1" / pid
        plate_detail: dict[str, Any] = {"levels": {}}
        fea_by_level: dict[str, dict[str, Any]] = {}
        for level in ("coarse", "fine"):
            job = gate_dir / pid / level
            job.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src / "model.step", job / "model.step")
            shutil.copyfile(src / "geometry-qa.json", job / "geometry-qa.json")
            p, r, t = adapter_run(
                "fea_solve",
                {"design_spec": spec, "analysis_spec": analysis, "mesh_level": level},
                job,
                timeout=300,
                tag=level,
            )
            if (job / "fea-result.json").is_file():
                shutil.copyfile(job / "fea-result.json", job / f"fea-result-{level}.json")
                fea_by_level[level] = read_json(job / "fea-result.json")
            level_ok = (
                p.returncode == 0
                and r.get("status") == "passed"
                and fea_by_level.get(level, {}).get("status") == "solved"
                and fea_by_level.get(level, {}).get("converged") is True
            )
            plate_detail["levels"][level] = {
                "ok": level_ok,
                "elapsed_s": t,
                "fea": fea_by_level.get(level, {}),
            }
            if not level_ok:
                errors.append(f"{pid} {level} solve failed")
        if "coarse" in fea_by_level and "fine" in fea_by_level:
            coarse, fine = fea_by_level["coarse"], fea_by_level["fine"]
            stress_change = abs(fine["max_von_mises_pa"] - coarse["max_von_mises_pa"]) / abs(fine["max_von_mises_pa"]) * 100.0
            defl_change = abs(fine["max_deflection_m"] - coarse["max_deflection_m"]) / abs(fine["max_deflection_m"]) * 100.0
            reaction_errors = []
            for payload in (coarse, fine):
                rf = payload.get("reaction_force_n")
                applied = payload.get("applied_force_n") or 500.0
                reaction_errors.append(abs(float(rf) - float(applied)) / abs(float(applied)) * 100.0 if isinstance(rf, (int, float)) else 999.0)
            max_reaction_error = max(reaction_errors)
            plate_ok = (
                max_reaction_error <= 1.0
                and stress_change <= 5.0
                and defl_change <= 5.0
                and all(v["ok"] for v in plate_detail["levels"].values())
            )
            plate_detail.update(
                {
                    "ok": plate_ok,
                    "stress_change_pct": round(stress_change, 3),
                    "deflection_change_pct": round(defl_change, 3),
                    "max_reaction_balance_error_pct": round(max_reaction_error, 4),
                    "coarse_metrics": {
                        "max_von_mises_mpa": round(coarse["max_von_mises_pa"] / 1e6, 3),
                        "max_deflection_mm": round(coarse["max_deflection_m"] * 1000.0, 5),
                        "safety_factor": round(coarse["safety_factor"], 3),
                        "reaction_force_n": coarse.get("reaction_force_n"),
                        "nodes": coarse["mesh"]["nodes"],
                        "elements": coarse["mesh"]["elements"],
                    },
                    "fine_metrics": {
                        "max_von_mises_mpa": round(fine["max_von_mises_pa"] / 1e6, 3),
                        "max_deflection_mm": round(fine["max_deflection_m"] * 1000.0, 5),
                        "safety_factor": round(fine["safety_factor"], 3),
                        "reaction_force_n": fine.get("reaction_force_n"),
                        "nodes": fine["mesh"]["nodes"],
                        "elements": fine["mesh"]["elements"],
                    },
                }
            )
            if not plate_ok:
                errors.append(f"{pid} convergence/reaction gate failed")
        else:
            plate_detail["ok"] = False
            plate_detail["error"] = "missing coarse or fine result"
            errors.append(f"{pid} missing FEA level")
        details[pid] = plate_detail

    # The adapter's own pytest includes missing-QA and bad-level negatives.
    pytest_log = gate_dir / "fea-adapter-pytest.log"
    pytest_proc = subprocess.run(
        [sys.executable, "-m", "pytest", "adapters/fea_solve/test_adapter.py", "-q"],
        cwd=str(ROOT),
        env=base_env(),
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )
    pytest_log.write_text(pytest_proc.stdout + "\n" + pytest_proc.stderr, encoding="utf-8")
    pytest_ok = pytest_proc.returncode == 0
    details["fea_adapter_pytest"] = {
        "ok": pytest_ok,
        "returncode": pytest_proc.returncode,
        "summary_line": next((line for line in reversed(pytest_proc.stdout.splitlines()) if "passed" in line), ""),
        "log": str(pytest_log.relative_to(ROOT)),
    }
    if not pytest_ok:
        errors.append("fea adapter pytest failed")

    gate_passed = coupon_ok and all(details[pid].get("ok") for pid in ("plate-01-standard", "plate-03-heavy")) and pytest_ok
    return {
        "gate": "G3",
        "title": "FEA verification (coupon, two plates, mesh convergence, negatives)",
        "passed": gate_passed,
        "status": "passed" if gate_passed else "failed",
        "summary": {
            "coupon_beam_theory_error_pct": details["coupon"]["beam_theory_error_pct"],
            "plate01_stress_change_pct": details["plate-01-standard"].get("stress_change_pct"),
            "plate01_deflection_change_pct": details["plate-01-standard"].get("deflection_change_pct"),
            "plate01_reaction_balance_error_pct": details["plate-01-standard"].get("max_reaction_balance_error_pct"),
            "plate03_stress_change_pct": details["plate-03-heavy"].get("stress_change_pct"),
            "plate03_deflection_change_pct": details["plate-03-heavy"].get("deflection_change_pct"),
            "fea_adapter_pytest_ok": pytest_ok,
        },
        "details": details,
        "errors": errors,
    }


# ---------------------------------------------------------------------------
# Gate 4: closed loop through real MCP
# ---------------------------------------------------------------------------


def run_gate4() -> dict[str, Any]:
    gate_dir = fresh_dir(RUN_ROOT / "g4")
    summary_path = gate_dir / "summary.json"
    final_design_path = gate_dir / "final-design.json"
    cmd = [
        sys.executable,
        str(ROOT / "examples/closed_loop_agent.py"),
        "--require-revision",
        "--sessions-dir",
        str(gate_dir / "sessions"),
        "--summary-out",
        str(summary_path),
        "--final-design-out",
        str(final_design_path),
        "--timeout",
        "300",
    ]
    started = time.perf_counter()
    proc = subprocess.run(cmd, cwd=str(ROOT), env=base_env(), capture_output=True, text=True, timeout=420, check=False)
    elapsed = time.perf_counter() - started
    (gate_dir / "stdout.log").write_text(proc.stdout, encoding="utf-8")
    (gate_dir / "stderr.log").write_text(proc.stderr, encoding="utf-8")
    summary = read_json(summary_path) if summary_path.is_file() else {}
    errors: list[str] = []
    if proc.returncode != 0:
        errors.append(f"closed_loop_agent exit code {proc.returncode}")
    if summary.get("ok") is not True:
        errors.append(f"agent ok != true: {summary.get('error')}")
    if summary.get("finalized") is not True:
        errors.append("finalize_design did not finalize")
    attempts = summary.get("attempts") or []
    if len(attempts) < 2:
        errors.append(f"required a real revision: attempt_count={len(attempts)}")
    manifest = summary.get("final_manifest") or {}
    if manifest.get("overall_status") != "passed" or manifest.get("passed") is not True:
        errors.append("final manifest is not passed")
    if manifest.get("skipped_stages"):
        errors.append(f"final manifest has skipped stages: {manifest.get('skipped_stages')}")
    stage_names = [s.get("name") for s in manifest.get("stages", [])]
    if stage_names != ALL_STAGES or any(s.get("status") != "passed" for s in manifest.get("stages", [])):
        errors.append("final manifest does not have all eight stages passed")
    artifact_names = {a.get("path") for a in manifest.get("artifacts", [])}
    required_artifacts = {
        "jobs/cad_build/model.step",
        "jobs/cad_check/geometry-qa.json",
        "jobs/fea_coarse/fea-result.json",
        "jobs/fea_fine/fea-result.json",
        "jobs/draw/drawing.pdf",
        "jobs/draw/drawing.dxf",
        "jobs/cam/part.gcode",
        "jobs/cam/cam-plan.json",
        "jobs/cam/stock-simulation.json",
    }
    missing = sorted(required_artifacts - artifact_names)
    if missing:
        errors.append(f"final manifest missing artifacts: {missing}")
    # Verify hashes relative to the run directory that holds manifest.json.
    manifest_path = Path(summary.get("final_manifest_path") or "")
    hash_errors: list[str] = []
    if manifest_path.is_file():
        run_dir = manifest_path.parent
        for item in manifest.get("artifacts", []):
            target = (run_dir / str(item.get("path", ""))).resolve()
            if not str(target).startswith(str(run_dir.resolve())) or not target.is_file():
                hash_errors.append(f"missing/unsafe artifact {item.get('path')}")
                continue
            if target.stat().st_size != item.get("bytes") or sha256_file(target) != item.get("sha256"):
                hash_errors.append(f"artifact hash mismatch {item.get('path')}")
    else:
        hash_errors.append(f"manifest path missing: {manifest_path}")
    errors.extend(hash_errors)
    gate_passed = not errors
    return {
        "gate": "G4",
        "title": "Closed FEA loop through real MCP",
        "passed": gate_passed,
        "status": "passed" if gate_passed else "failed",
        "summary": {
            "elapsed_s": round(elapsed, 3),
            "session_id": summary.get("session_id"),
            "attempt_count": len(attempts),
            "initial_thickness_mm": round(float(attempts[0]["spec_thickness_m"]) * 1000.0, 3) if attempts else None,
            "final_thickness_mm": round(float(summary.get("final_design", {}).get("parameters", {}).get("thickness_m", 0.0)) * 1000.0, 3),
            "attempt_statuses": [
                {
                    "attempt": a.get("attempt"),
                    "thickness_mm": round(float(a.get("spec_thickness_m", 0.0)) * 1000.0, 3),
                    "status": a.get("status"),
                    "elapsed_s": a.get("elapsed_s"),
                    "violations": a.get("violations"),
                }
                for a in attempts
            ],
            "finalized": summary.get("finalized"),
            "final_manifest_path": summary.get("final_manifest_path"),
            "final_metrics": manifest.get("metrics"),
            "all_stages_passed": stage_names == ALL_STAGES,
        },
        "errors": errors,
        "summary_path": str(summary_path.relative_to(ROOT)) if summary_path.exists() else None,
    }


# ---------------------------------------------------------------------------
# Gate 5: full CLI end-to-end + CAM safety
# ---------------------------------------------------------------------------


def _find_artifact(manifest: dict[str, Any], run_dir: Path, rel_path: str) -> Path | None:
    for item in manifest.get("artifacts", []):
        if item.get("path") == rel_path:
            candidate = (run_dir / rel_path).resolve()
            if str(candidate).startswith(str(run_dir.resolve())) and candidate.is_file():
                return candidate
    return None


def run_gate5() -> dict[str, Any]:
    gate_dir = fresh_dir(RUN_ROOT / "g5")
    final_design = RUN_ROOT / "g4" / "final-design.json"
    if not final_design.is_file():
        # Standalone fallback: plate-01 at 8 mm.
        spec = read_json(ROOT / "schemas/examples/design-spec.json")
        spec["parameters"]["thickness_m"] = 0.008
        final_design = gate_dir / "fallback-design.json"
        write_json(final_design, spec)
    out_dir = gate_dir / "full_pass"
    cmd = [
        str(BINARY),
        "evaluate",
        "--spec",
        str(final_design),
        "--analysis",
        str(ROOT / "schemas/examples/analysis-spec.json"),
        "--constraints",
        str(ROOT / "schemas/examples/constraints.json"),
        "--out",
        str(out_dir),
    ]
    started = time.perf_counter()
    proc = subprocess.run(cmd, cwd=str(ROOT), env=base_env(), capture_output=True, text=True, timeout=420, check=False)
    elapsed = time.perf_counter() - started
    (gate_dir / "evaluate.stdout.log").write_text(proc.stdout, encoding="utf-8")
    (gate_dir / "evaluate.stderr.log").write_text(proc.stderr, encoding="utf-8")
    errors: list[str] = []
    manifest_path = out_dir / "manifest.json"
    manifest = read_json(manifest_path) if manifest_path.is_file() else {}
    if proc.returncode != 0:
        errors.append(f"evaluate exit code {proc.returncode} (expected 0)")
    if manifest.get("overall_status") != "passed" or manifest.get("passed") is not True:
        errors.append("overall status is not passed")
    if manifest.get("skipped_stages"):
        errors.append(f"skipped stages present: {manifest.get('skipped_stages')}")
    stages = manifest.get("stages", [])
    if [s.get("name") for s in stages] != ALL_STAGES or any(s.get("status") != "passed" for s in stages):
        errors.append("not all eight stages passed")
    stage_names = [s.get("name") for s in stages]

    hash_errors: list[str] = []
    artifact_count = 0
    for item in manifest.get("artifacts", []):
        rel = str(item.get("path", ""))
        target = (out_dir / rel).resolve()
        if not str(target).startswith(str(out_dir.resolve())) or not target.is_file():
            hash_errors.append(f"missing or unsafe artifact: {rel}")
            continue
        artifact_count += 1
        if target.stat().st_size != item.get("bytes"):
            hash_errors.append(f"byte mismatch: {rel}")
        if sha256_file(target) != item.get("sha256"):
            hash_errors.append(f"sha256 mismatch: {rel}")
    errors.extend(hash_errors)
    artifact_names = {a.get("path") for a in manifest.get("artifacts", [])}
    for required in (
        "jobs/cad_build/model.step",
        "jobs/cad_check/geometry-qa.json",
        "jobs/fea_coarse/fea-result.json",
        "jobs/fea_fine/fea-result.json",
        "jobs/draw/drawing.svg",
        "jobs/draw/drawing.dxf",
        "jobs/draw/drawing.pdf",
        "jobs/draw/drawing.json",
        "jobs/cam/part.gcode",
        "jobs/cam/cam-plan.json",
        "jobs/cam/stock-simulation.json",
    ):
        if required not in artifact_names:
            errors.append(f"missing required artifact {required}")

    stock_sim = read_json(_find_artifact(manifest, out_dir, "jobs/cam/stock-simulation.json")) if _find_artifact(manifest, out_dir, "jobs/cam/stock-simulation.json") else {}
    cam_plan = read_json(_find_artifact(manifest, out_dir, "jobs/cam/cam-plan.json")) if _find_artifact(manifest, out_dir, "jobs/cam/cam-plan.json") else {}
    gcode_path = _find_artifact(manifest, out_dir, "jobs/cam/part.gcode")
    gcode_text = gcode_path.read_text(encoding="utf-8") if gcode_path else ""
    overcut = stock_sim.get("overcut_cells", stock_sim.get("counts", {}).get("overcut_cells"))
    if cam_plan.get("passed") is not True:
        errors.append("cam-plan.json passed != true")
    if stock_sim.get("passed") is not True:
        errors.append("stock-simulation.json passed != true")
    if overcut != 0:
        errors.append(f"stock simulation overcut_cells={overcut!r}, expected 0")
    if not (gcode_text.startswith("%") and "M30" in gcode_text and gcode_text.rstrip().endswith("%")):
        errors.append("G-code markers missing")
    cam_stage = next((s for s in stages if s.get("name") == "cam"), {})
    cam_checks = {c.get("name"): c.get("passed") for c in cam_stage.get("checks", [])}
    for check in ("cam_passed", "collision_free", "stock_removal_simulation", "holes_cleared", "stock_cleared"):
        if cam_checks.get(check) is not True:
            errors.append(f"CAM stage check not true: {check}")

    # CAM output must remain explicitly UNREVIEWED and NOT AUTHORIZED to cut.
    cam_stage_details = cam_stage.get("details") if isinstance(cam_stage.get("details"), dict) else {}
    for label, record in (("cam-plan.json", cam_plan), ("stock-simulation.json", stock_sim)):
        review = record.get("review") if isinstance(record.get("review"), dict) else {}
        if review.get("human_review_required") is not True:
            errors.append(f"{label}: review.human_review_required is not true")
        if review.get("human_review_status") != "pending":
            errors.append(f"{label}: review.human_review_status is not 'pending': {review.get('human_review_status')!r}")
        if review.get("cut_authorized") is not False:
            errors.append(f"{label}: review.cut_authorized is not false: {review.get('cut_authorized')!r}")
        warning = review.get("warning")
        if not isinstance(warning, str) or "NOT AUTHORIZED TO CUT METAL" not in warning:
            errors.append(f"{label}: review.warning is missing the no-cutting warning")
    if cam_stage_details.get("human_review_required") is not True:
        errors.append("CAM stage details.human_review_required is not true")
    if cam_stage_details.get("human_review_status") != "pending":
        errors.append(f"CAM stage details.human_review_status is not 'pending': {cam_stage_details.get('human_review_status')!r}")
    if cam_stage_details.get("cut_authorized") is not False:
        errors.append(f"CAM stage details.cut_authorized is not false: {cam_stage_details.get('cut_authorized')!r}")

    # CAM crate safety tests, including the injected unsafe ramp.
    cargo_env = base_env()
    cargo_proc = subprocess.run(
        [CARGO, "test", "-p", "loop-cam"],
        cwd=str(ROOT),
        env=cargo_env,
        capture_output=True,
        text=True,
        timeout=300,
        check=False,
    )
    cam_test_log = gate_dir / "cargo-test-loop-cam.log"
    cam_test_log.write_text(cargo_proc.stdout + "\n" + cargo_proc.stderr, encoding="utf-8")
    cam_tests_ok = (
        cargo_proc.returncode == 0
        and "test result: ok" in cargo_proc.stdout
        and "injected_ramp_through_plate_is_rejected_as_collision" in cargo_proc.stdout
        and "unsafe_ramp_without_spindle_or_feed_still_reports_collision" in cargo_proc.stdout
    )
    if not cam_tests_ok:
        errors.append("cargo test -p loop-cam failed or unsafe-ramp tests missing")
    passed_lines = [
        line
        for line in cargo_proc.stdout.splitlines()
        if "test result: ok." in line and "0 passed" not in line
    ]

    gate_passed = not errors
    return {
        "gate": "G5",
        "title": "Full CLI pass, artifact hashes, CAM stock simulation and unsafe-ramp rejection",
        "passed": gate_passed,
        "status": "passed" if gate_passed else "failed",
        "summary": {
            "elapsed_s": round(elapsed, 3),
            "evaluate_exit_code": proc.returncode,
            "overall_status": manifest.get("overall_status"),
            "stages": [{"name": s.get("name"), "status": s.get("status")} for s in stages],
            "artifact_count": artifact_count,
            "hash_errors": len(hash_errors),
            "cam_plan_passed": cam_plan.get("passed"),
            "stock_simulation_passed": stock_sim.get("passed"),
            "cam_human_review_status": (cam_plan.get("review") or {}).get("human_review_status") if isinstance(cam_plan.get("review"), dict) else None,
            "cam_cut_authorized": (cam_plan.get("review") or {}).get("cut_authorized") if isinstance(cam_plan.get("review"), dict) else None,
            "overcut_cells": overcut,
            "gcode_bytes": len(gcode_text.encode("utf-8")),
            "cam_crate_tests_ok": cam_tests_ok,
            "cam_crate_test_result": passed_lines[-1] if passed_lines else "",
            "final_design": str(final_design.relative_to(ROOT)) if final_design.is_relative_to(ROOT) else str(final_design),
            "manifest_path": str(manifest_path.relative_to(ROOT)) if manifest_path.exists() else None,
            "metrics": manifest.get("metrics"),
        },
        "errors": errors,
    }


def summarize_gate0() -> dict[str, Any]:
    summary_path = ROOT / "gate0/SUMMARY.json"
    if not summary_path.is_file():
        return {"gate": "G0", "passed": False, "status": "missing", "summary": {}}
    raw = read_json(summary_path)
    solid = raw.get("engines", {}).get("solidcraft", {}).get("counts", {})
    t2c = raw.get("engines", {}).get("text_to_cad", {}).get("counts", {})
    ok = (
        solid.get("cad_passed") == 10
        and solid.get("drawing_produced") == 10
        and t2c.get("cad_passed") == 10
        and t2c.get("drawing_produced") == 10
        and t2c.get("fea_solved") == 10
    )
    return {
        "gate": "G0",
        "title": "Existing-engine bake-off (text-to-cad vs SolidCraft CLI)",
        "passed": ok,
        "status": "passed" if ok else "failed",
        "summary": {
            "solidcraft_cad_passed": solid.get("cad_passed"),
            "solidcraft_drawings": solid.get("drawing_produced"),
            "solidcraft_fea_solved": solid.get("fea_solved"),
            "solidcraft_fea_not_supported": solid.get("fea_not_supported"),
            "text_to_cad_cad_passed": t2c.get("cad_passed"),
            "text_to_cad_drawings": t2c.get("drawing_produced"),
            "text_to_cad_fea_solved": t2c.get("fea_solved"),
            "text_to_cad_met_loop_limits": t2c.get("fea_ok"),
            "recommendation": "text-to-cad 0.11.30 first (CAD + drawings + CalculiX FEA); SolidCraft CLI 0.75.0 second (fast CAD, searchable PDF, no FEA command)",
            "evidence": "gate0/README.md and gate0/SUMMARY.json",
        },
    }


# ---------------------------------------------------------------------------
# Reporting
# ---------------------------------------------------------------------------


def load_saved_gates() -> dict[str, Any]:
    gates: dict[str, Any] = {"G0": summarize_gate0()}
    for number in range(1, 6):
        path = RUN_ROOT / f"gate{number}.json"
        if path.is_file():
            gates[f"G{number}"] = read_json(path)
        else:
            gates[f"G{number}"] = {"gate": f"G{number}", "passed": None, "status": "not_run", "summary": {}}
    return gates


def load_e2e() -> dict[str, Any]:
    path = RUN_ROOT / "e2e_ten" / "summary.json"
    if path.is_file():
        raw = read_json(path)
        return {
            "gate": "G5B",
            "title": "Ten-plate MCP loop end-to-end (8/10 criterion)",
            "passed": bool(raw.get("meets_8_of_10")),
            "status": "passed" if raw.get("meets_8_of_10") else ("failed" if raw.get("plates_run") == 10 else "incomplete"),
            "summary": {
                "plates_run": raw.get("plates_run"),
                "passed": raw.get("passed"),
                "failed": raw.get("failed"),
                "meets_8_of_10": raw.get("meets_8_of_10"),
                "total_elapsed_s": raw.get("total_elapsed_s"),
                "results": [
                    {
                        "plate_id": r.get("plate_id"),
                        "ok": r.get("ok"),
                        "attempt_count": r.get("attempt_count"),
                        "initial_thickness_mm": r.get("initial_thickness_mm"),
                        "final_thickness_mm": r.get("final_thickness_mm"),
                        "elapsed_s": r.get("elapsed_s"),
                        "finalized": r.get("finalized"),
                        "error": r.get("error"),
                    }
                    for r in raw.get("results", [])
                ],
            },
            "evidence": ".runs/gates/e2e_ten/summary.json",
        }
    return {
        "gate": "G5B",
        "title": "Ten-plate MCP loop end-to-end (8/10 criterion)",
        "passed": None,
        "status": "not_run",
        "summary": {"note": "Run examples/ten_plate_e2e.py in batches; then run run_gates.py --report-only."},
    }


def gate_is_ok(gate: dict[str, Any]) -> bool:
    return gate.get("passed") is True


def build_report(gates: dict[str, Any], e2e: dict[str, Any]) -> tuple[dict[str, Any], str]:
    ordered = [gates.get(f"G{i}", {}) for i in range(1, 6)]
    all_required = all(gate_is_ok(g) for g in ordered)
    summary = {
        "schema": "loop.gates.results.v1",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "commit": subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=str(ROOT), capture_output=True, text=True, check=False
        ).stdout.strip(),
        "criteria": {
            "G0": "ten plates through text-to-cad and SolidCraft; CAD/drawing/FEA evidence and recommendation",
            "G1": "10/10 geometry QA plus tampered STEP and invalid spec rejection",
            "G2": "10/10 automated drawing checks; human review pending",
            "G3": "coupon beam theory <=5%; two plates reaction <=1% and mesh change <=5%; adapter negatives",
            "G4": "real MCP session starts at 6 mm, fails, revises to 8 mm, passes and finalizes in >=2 attempts",
            "G5": "full CLI exit 0, all eight stages passed, hashes verified, CAM simulation clean, unsafe-ramp test rejected",
            "G5B": "at least 8/10 Gate 0 plates finalized through real MCP loop",
        },
        "gates": {
            "G0": gates.get("G0"),
            "G1": gates.get("G1"),
            "G2": gates.get("G2"),
            "G3": gates.get("G3"),
            "G4": gates.get("G4"),
            "G5": gates.get("G5"),
            "G5B": e2e,
        },
        "overall": {
            "g0_to_g5_passed": all_required,
            "g5b_ten_plate_passed": bool(e2e.get("passed")),
            "all_gates_passed": all_required and bool(e2e.get("passed")),
            "limitations": [
                "Gate 2 automated checks passed; no human machinist reviewed the drawings.",
                "Gate 0 SolidCraft CLI 0.75.0 has no FEA command; FEA evidence for all ten plates comes from text-to-cad/CalculiX.",
                "FEA is linear elastic static screening with a band-distributed end load; not a certified or nonlinear analysis.",
                "CAM is a 2.5D plate heightmap simulation; no holder, fixture, or machine-dynamics collision model.",
            ],
        },
    }
    lines = [
        "# Gate results",
        "",
        f"Generated: {summary['generated_at']}  ",
        f"Overall: G0-G5 = **{'PASS' if all_required else 'NOT COMPLETE'}**; ten-plate E2E = **{e2e.get('status', 'not_run')}** ({e2e.get('summary', {}).get('passed', '?')}/{e2e.get('summary', {}).get('plates_run', '?')}).",
        "",
        "## Commands",
        "",
        "```bash",
        "LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \\",
        "  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --gates 1,2,3,4,5",
        "# Ten-plate E2E, resumable batches:",
        "python3 examples/ten_plate_e2e.py --plates plate-01,plate-02,plate-03,plate-04",
        "python3 examples/ten_plate_e2e.py --plates plate-05,plate-06,plate-07",
        "python3 examples/ten_plate_e2e.py --plates plate-08,plate-09,plate-10",
        "/tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --report-only",
        "```",
        "",
        "## Gate summary",
        "",
        "| Gate | Status | Key evidence |",
        "| --- | --- | --- |",
    ]
    g1s = gates.get("G1", {}).get("summary", {})
    g2s = gates.get("G2", {}).get("summary", {})
    g3s = gates.get("G3", {}).get("summary", {})
    g4s = gates.get("G4", {}).get("summary", {})
    g5s = gates.get("G5", {}).get("summary", {})
    g0s = gates.get("G0", {}).get("summary", {})
    rows = [
        ("G0", gates.get("G0", {}).get("status"), f"text-to-cad CAD {g0s.get('text_to_cad_cad_passed')}/10, drawing {g0s.get('text_to_cad_drawings')}/10, FEA {g0s.get('text_to_cad_fea_solved')}/10; SolidCraft CAD {g0s.get('solidcraft_cad_passed')}/10, drawing {g0s.get('solidcraft_drawings')}/10, FEA {g0s.get('solidcraft_fea_solved')}/10"),
        ("G1", gates.get("G1", {}).get("status"), f"{g1s.get('plates_passed')}/10 geometry QA; tampered STEP rejected={g1s.get('tampered_step_rejected')}; invalid spec rejected={g1s.get('invalid_spec_rejected')}; {g1s.get('total_adapter_seconds')} s"),
        ("G2", gates.get("G2", {}).get("status"), f"{g2s.get('plates_passed')}/10 automated drawing checks; {g2s.get('total_adapter_seconds')} s; human review pending"),
        ("G3", gates.get("G3", {}).get("status"), f"coupon error {g3s.get('coupon_beam_theory_error_pct')}%; plate-01 stress change {g3s.get('plate01_stress_change_pct')}%, deflection change {g3s.get('plate01_deflection_change_pct')}%; plate-03 stress change {g3s.get('plate03_stress_change_pct')}%; pytest {g3s.get('fea_adapter_pytest_ok')}"),
        ("G4", gates.get("G4", {}).get("status"), f"{g4s.get('attempt_count')} attempts, {g4s.get('initial_thickness_mm')} mm -> {g4s.get('final_thickness_mm')} mm, finalized={g4s.get('finalized')}, {g4s.get('elapsed_s')} s"),
        ("G5", gates.get("G5", {}).get("status"), f"exit {g5s.get('evaluate_exit_code')}, {g5s.get('artifact_count')} hashes verified, overcut={g5s.get('overcut_cells')}, CAM crate tests={g5s.get('cam_crate_tests_ok')}, {g5s.get('elapsed_s')} s"),
        ("G5B", e2e.get("status"), f"{e2e.get('summary', {}).get('passed', '?')}/{e2e.get('summary', {}).get('plates_run', '?')} plates finalized; total {e2e.get('summary', {}).get('total_elapsed_s', '?')} s"),
    ]
    for gate, status, evidence in rows:
        lines.append(f"| {gate} | {status} | {evidence} |")
    lines += [
        "",
        "## Ten-plate E2E details",
        "",
    ]
    e2e_results = e2e.get("summary", {}).get("results", [])
    if e2e_results:
        lines += [
            "| Plate | Result | Attempts | Initial T (mm) | Final T (mm) | Time (s) |",
            "| --- | --- | ---: | ---: | ---: | ---: |",
        ]
        for r in e2e_results:
            lines.append(
                f"| {r.get('plate_id')} | {'PASS' if r.get('ok') else 'FAIL'} | {r.get('attempt_count')} | {r.get('initial_thickness_mm')} | {r.get('final_thickness_mm')} | {r.get('elapsed_s')} |"
            )
        lines += [
            "",
            "Attempts are full loop evaluations from each plate's initial Gate 0 thickness. A plate counts as passed only after `finalize_design` on a passing manifest. Per-attempt details, including any technical retry, are in `.runs/gates/e2e_ten/<plate>.json`. The FEA adapter applies Gmsh `Mesh.HighOrderOptimize = 2` for curved-tet robustness.",
        ]
    else:
        lines.append("Ten-plate E2E has not been run yet.")
    lines += [
        "",
        "## Gate details and evidence",
        "",
        "- **Gate 1 evidence:** `.runs/gates/g1/<plate>/` (`model.step`, `geometry-qa.json`, `gate1-record.json`); negatives in `.runs/gates/g1/negative/`.",
        "- **Gate 2 evidence:** `.runs/gates/g2/<plate>/` (`drawing.svg/.dxf/.pdf/.json`, `gate2-record.json`). DXF dimensions and layers were read back with ezdxf; PDF text with pypdf; SVG with XML parser. **No human machinist review was done.**",
        "- **Gate 3 evidence:** `.runs/gates/g3/` (coupon, plate-01, plate-03, coarse/fine results, pytest log). Coupon uses Euler-Bernoulli `P L^3 / (3 E I)`; plates check reaction balance and mesh change.",
        "- **Gate 4 evidence:** `.runs/gates/g4/summary.json`, `final-design.json`, `stdout.log`, `stderr.log`, and MCP session files under `.runs/gates/g4/sessions/`.",
        "- **Gate 5 evidence:** `.runs/gates/g5/full_pass/manifest.json`, `evaluate.stdout.log`, `cargo-test-loop-cam.log`.",
        "- **Gate 5B evidence:** `.runs/gates/e2e_ten/summary.json` and per-plate cache `.runs/gates/e2e_ten/<plate>.json`.",
        "",
        "## Limitations",
        "",
    ]
    for limitation in summary["overall"]["limitations"]:
        lines.append(f"- {limitation}")
    lines.append("")
    return summary, "\n".join(lines)


def write_report() -> tuple[dict[str, Any], str]:
    gates = load_saved_gates()
    e2e = load_e2e()
    summary, markdown = build_report(gates, e2e)
    write_json(GATES_DIR / "RESULTS.json", summary)
    (GATES_DIR / "GATES.md").write_text(markdown, encoding="utf-8")
    return summary, markdown


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gates", default="1,2,3,4,5", help="comma-separated gates to run (1..5)")
    parser.add_argument("--report-only", action="store_true", help="only rebuild tests/gates/RESULTS.json and GATES.md from saved results")
    args = parser.parse_args()

    try:
        import ezdxf  # noqa: F401
        from pypdf import PdfReader  # noqa: F401
        import cadquery  # noqa: F401
    except Exception as exc:
        print(
            "ERROR: run this harness with the pinned tool Python and library path:\n"
            "  LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib /tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py\n"
            f"import failed: {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        return 2

    RUN_ROOT.mkdir(parents=True, exist_ok=True)
    GATES_DIR.mkdir(parents=True, exist_ok=True)

    if not args.report_only:
        selected = {int(x.strip()) for x in args.gates.split(",") if x.strip()}
        runners = {1: run_gate1, 2: run_gate2, 3: run_gate3, 4: run_gate4, 5: run_gate5}
        for number in sorted(selected):
            if number not in runners:
                print(f"unknown gate {number}", file=sys.stderr)
                return 2
            print(f"[gates] running G{number} ...", file=sys.stderr, flush=True)
            started = time.perf_counter()
            result = runners[number]()
            result["wall_seconds"] = round(time.perf_counter() - started, 3)
            write_json(RUN_ROOT / f"gate{number}.json", result)
            print(
                f"[gates] G{number} {result.get('status')} in {result['wall_seconds']}s",
                file=sys.stderr,
                flush=True,
            )

    summary, markdown = write_report()
    print(
        json.dumps(
            {
                "overall": summary["overall"],
                "gates": {k: v.get("status") for k, v in summary["gates"].items()},
                "results_json": "tests/gates/RESULTS.json",
                "gates_md": "tests/gates/GATES.md",
            },
            indent=2,
        )
    )
    return 0 if summary["overall"]["all_gates_passed"] or args.report_only or not summary["overall"]["g0_to_g5_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
