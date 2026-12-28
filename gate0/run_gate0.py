#!/usr/bin/env python3
"""Reproducible Gate 0 runner.

Runs ten mounting-plate examples through:
  1. SolidCraft CLI v0.75.0 (CAD + drawing; no FEA command in this build)
  2. text-to-cad v0.11.30 (CAD + drawing + CalculiX FEA)

Usage (with the Gate 0 inspection environment):
    /tmp/loop-tools/gate0-env/bin/python gate0/run_gate0.py
    /tmp/loop-tools/gate0-env/bin/python gate0/run_gate0.py --engine text_to_cad --only plate-01-standard

Paths for the tool installs can be changed with environment variables:
    SOLIDCRAFT_BIN, SOLIDCRAFT_SHA256, T2C_CAD_BIN, T2C_REPO.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GATE = ROOT / "gate0"
EXAMPLES_PATH = GATE / "examples.json"
RESULTS = GATE / "results"
ARTIFACTS = GATE / "artifacts"
WORK = Path(os.environ.get("GATE0_WORK", "/tmp/loop-tools/gate0-work"))
SC_BIN = Path(os.environ.get("SOLIDCRAFT_BIN", "/tmp/loop-tools/solidcraft/solidcraft-cli-0.75.0-linux-x86_64/solidcraft-cli"))
SC_SHA = os.environ.get("SOLIDCRAFT_SHA256", "958562d0abc017656ba40feeff3d001ae7eaf769f72542215eda43d373886565")
T2C_BIN = Path(os.environ.get("T2C_CAD_BIN", "/tmp/loop-tools/t2c-venv/bin/cad"))
T2C_REPO = Path(os.environ.get("T2C_REPO", "/tmp/loop-tools/text-to-cad"))
LIB_DIR = os.environ.get("GATE0_LIB_DIR", "/tmp/loop-tools/gate0-env/lib")

BASE_ENV = os.environ.copy()
if LIB_DIR and Path(LIB_DIR).is_dir():
    BASE_ENV["LD_LIBRARY_PATH"] = LIB_DIR + (":" + BASE_ENV["LD_LIBRARY_PATH"] if BASE_ENV.get("LD_LIBRARY_PATH") else "")
BASE_ENV.setdefault("HOME", str(Path.home()))


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def run(cmd: list[str], cwd: Path, timeout: int, stdout_path: Path | None = None, stderr_path: Path | None = None) -> dict:
    started = time.perf_counter()
    try:
        proc = subprocess.run(cmd, cwd=str(cwd), env=BASE_ENV, capture_output=True, text=True, timeout=timeout)
        code, out, err = proc.returncode, proc.stdout, proc.stderr
        timed_out = False
    except subprocess.TimeoutExpired as exc:
        code, out, err, timed_out = 124, (exc.stdout or "") if isinstance(exc.stdout, str) else "", (exc.stderr or "") if isinstance(exc.stderr, str) else "", True
    elapsed = round(time.perf_counter() - started, 3)
    if stdout_path:
        stdout_path.write_text(out, encoding="utf-8")
    if stderr_path:
        stderr_path.write_text(err, encoding="utf-8")
    return {"code": code, "seconds": elapsed, "stdout": out, "stderr": err, "timed_out": timed_out, "cmd": cmd}


def expected_volume_mm3(ex: dict) -> float:
    L, W, T = ex["length_m"] * 1000, ex["width_m"] * 1000, ex["thickness_m"] * 1000
    r, d = ex["corner_radius_m"] * 1000, ex["hole_diameter_m"] * 1000
    area = L * W - (4.0 - math.pi) * r * r - 4.0 * math.pi * (d / 2.0) ** 2
    return area * T


def pdf_info(path: Path) -> dict:
    try:
        from pypdf import PdfReader
        reader = PdfReader(str(path))
        text = "\n".join((page.extract_text() or "") for page in reader.pages)
        return {"pages": len(reader.pages), "text_chars": len(text), "searchable_text": len(text.strip()) > 0, "bytes": path.stat().st_size}
    except Exception as exc:  # noqa: BLE001
        return {"error": f"{type(exc).__name__}: {exc}", "bytes": path.stat().st_size if path.exists() else 0}


def dxf_info(path: Path) -> dict:
    try:
        import ezdxf
        doc = ezdxf.readfile(str(path))
        counts: Counter[str] = Counter()
        for layout in doc.layouts:
            for entity in layout:
                counts[entity.dxftype()] += 1
        return {"bytes": path.stat().st_size, "dimension_entities": counts.get("DIMENSION", 0), "text_entities": counts.get("TEXT", 0) + counts.get("MTEXT", 0), "entity_counts": dict(counts.most_common(8))}
    except Exception as exc:  # noqa: BLE001
        return {"error": f"{type(exc).__name__}: {exc}", "bytes": path.stat().st_size if path.exists() else 0}


# ---------------------------------------------------------------------------
# SolidCraft
# ---------------------------------------------------------------------------

def solidcraft_script(ex: dict, out_dir: Path, dxf_path: Path) -> dict:
    L, W, T, R, D, E = (ex[k] * 1000 for k in ("length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m"))
    hx, hy = L / 2 - E, W / 2 - E
    pitch_x, pitch_y = L - 2 * E, W - 2 * E
    return {"commands": [
        {"command": "parameters.add", "params": {"name": "L", "expression": f"{L} mm"}},
        {"command": "parameters.add", "params": {"name": "W", "expression": f"{W} mm"}},
        {"command": "parameters.add", "params": {"name": "T", "expression": f"{T} mm"}},
        {"command": "parameters.add", "params": {"name": "corner_r", "expression": f"{R} mm"}},
        {"command": "parameters.add", "params": {"name": "inset", "expression": f"{E} mm"}},
        {"command": "parameters.add", "params": {"name": "hole_d", "expression": f"{D} mm"}},
        {"command": "sketch.create", "params": {"plane": "XY", "name": "PlateSketch"}},
        {"command": "sketch.draw.dimensioned", "params": {"command": "sketch.rectangle.center", "params": {"center": [0, 0], "corner": [L / 2, W / 2]}, "dimensions": {"width": "L", "height": "W"}}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.extrude", "params": {"distance": "T", "name": "Plate", "body_name": "Plate"}},
        {"command": "solid.fillet", "params": {"edges": [[L / 2, W / 2, T / 2], [-L / 2, W / 2, T / 2], [L / 2, -W / 2, T / 2], [-L / 2, -W / 2, T / 2]], "radius": "corner_r", "name": "Corners"}},
        {"command": "sketch.create", "params": {"plane": "XY", "name": "HolePts", "offset": "T"}},
        {"command": "sketch.point", "params": {"point": [hx, hy]}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.hole", "params": {"sketch": "HolePts", "diameter": "hole_d", "name": "Hole"}},
        {"command": "solid.pattern.rectangular", "params": {"features": ["Hole"], "dir1": [-1, 0, 0], "count1": 2, "spacing1": pitch_x, "dir2": [0, -1, 0], "count2": 2, "spacing2": pitch_y, "name": "Holes"}},
        {"command": "drawing.create", "params": {"name": "PlateDrawing", "standard_views": True, "reply": "short"}},
        {"command": "drawing.dimension.from_model", "params": {"view": "Front"}},
        {"command": "drawing.dimension.from_model", "params": {"view": "Above Front"}},
        {"command": "drawing.dimension.from_model", "params": {"view": "Right of Front"}},
        {"command": "drawing.export", "params": {"sheet": "Sheet 1", "format": "pdf", "path": str(out_dir / "drawing.pdf")}},
        {"command": "drawing.export", "params": {"sheet": "Sheet 1", "format": "dxf", "path": str(dxf_path)}},
    ]}


def run_solidcraft(ex: dict) -> dict:
    eid = ex["id"]
    res_dir = RESULTS / "solidcraft" / eid
    art_dir = ARTIFACTS / "solidcraft" / eid
    work_dir = WORK / "solidcraft" / eid
    for d in (res_dir, art_dir, work_dir):
        d.mkdir(parents=True, exist_ok=True)
    exp_vol = expected_volume_mm3(ex)
    record = {
        "example": eid, "engine": "solidcraft", "version": "0.75.0",
        "expected_volume_mm3": round(exp_vol, 3),
        "cad": {"status": "failed"}, "drawing": {"status": "failed"},
        "fea": {"status": "not_supported", "note": "solidcraft-cli 0.75.0 command registry has no structural FEA/stress solve command. FieldCraft is a separate application and was not part of this comparison."},
    }
    try:
        if not SC_BIN.exists():
            raise FileNotFoundError(f"SolidCraft CLI not found at {SC_BIN}")
        if sha256_file(SC_BIN) != SC_SHA:
            record["binary_sha256_note"] = f"binary hash {sha256_file(SC_BIN)} differs from archive hash {SC_SHA}"
        script = solidcraft_script(ex, art_dir, art_dir / "drawing.dxf" if eid == "plate-01-standard" else work_dir / "drawing.dxf")
        script_path = res_dir / "script.json"
        script_path.write_text(json.dumps(script, indent=2) + "\n", encoding="utf-8")
        step_path, design_path = art_dir / "part.step", work_dir / "part.sc"
        run_json = res_dir / "run-results.json"
        cmd = [str(SC_BIN), "run", str(script_path), "--out", str(step_path), "--save", str(design_path), "--results", "--quiet", "--json-out", str(run_json)]
        r = run(cmd, work_dir, 180, res_dir / "run.stdout.log", res_dir / "run.stderr.log")
        record["cad"]["run_seconds"] = r["seconds"]
        record["cad"]["exit_code"] = r["code"]
        if r["code"] != 0 or not step_path.exists() or step_path.stat().st_size == 0:
            record["cad"]["error"] = (r["stderr"] or r["stdout"] or "no STEP produced").strip()[-1200:]
            return record
        # Measure the saved design separately. (Do not trust a build flag alone.)
        measure_json = res_dir / "measure.json"
        ev = run([str(SC_BIN), "eval", str(design_path), "--quiet", "--json-out", str(measure_json)], work_dir, 120, res_dir / "eval.stdout.log", res_dir / "eval.stderr.log")
        if ev["code"] != 0 or not measure_json.exists():
            record["cad"]["error"] = "build produced STEP but eval failed: " + (ev["stderr"] or "")[-800:]
            return record
        measure = json.loads(measure_json.read_text(encoding="utf-8"))
        total = measure.get("total", {})
        vol = float(total.get("volume_mm3", 0.0))
        record["cad"].update({
            "status": "passed" if abs(vol - exp_vol) / exp_vol <= 0.001 else "failed",
            "step": str(step_path.relative_to(ROOT)),
            "step_bytes": step_path.stat().st_size,
            "step_sha256": sha256_file(step_path),
            "volume_mm3": round(vol, 3),
            "volume_error_pct": round(100.0 * (vol - exp_vol) / exp_vol, 4),
            "faces": total.get("faces"), "edges": total.get("edges"),
            "bbox_mm": total.get("bbox_mm") or total.get("bounds_mm"),
            "default_mass_g": total.get("mass_g"),
            "note": "Default SolidCraft material was not set to steel; mass_g is not compared to steel. Volume and face counts are the CAD checks.",
        })
        if record["cad"]["status"] != "passed":
            record["cad"]["error"] = "measured volume differs from analytic plate volume by more than 0.1%"
        # Drawing checks. Keep the ~1.2 MB DXF only for the representative example; the runner writes all of them under WORK.
        pdf, dxf = art_dir / "drawing.pdf", art_dir / "drawing.dxf"
        rec_results = json.loads(run_json.read_text(encoding="utf-8")) if run_json.exists() else []
        dim_added = 0
        for item in rec_results if isinstance(rec_results, list) else []:
            if isinstance(item, dict) and isinstance(item.get("added"), list):
                dim_added += len(item["added"])
        record["drawing"] = {
            "status": "passed" if pdf.exists() and pdf.stat().st_size > 10000 else "failed",
            "pdf": str(pdf.relative_to(ROOT)) if pdf.exists() else None,
            "pdf_info": pdf_info(pdf) if pdf.exists() else None,
            "dxf": str(dxf.relative_to(ROOT)) if dxf.exists() else None,
            "dxf_info": dxf_info(dxf) if dxf.exists() else {"not_kept": "DXF is about 1.2 MB per part; only plate-01-standard is kept in the repo. The runner writes every DXF under WORK."},
            "dimensions_added_from_model": dim_added,
            "note": "Standard three-view + isometric drawing with model dimensions imported where supported. DXF is line geometry; dimensions are not DIMENSION entities (see dxf_info).",
        }
        if not record["drawing"]["status"] == "passed":
            record["drawing"]["error"] = "PDF missing or too small"
    except Exception as exc:  # noqa: BLE001
        record["error"] = f"{type(exc).__name__}: {exc}"
    return record


# ---------------------------------------------------------------------------
# text-to-cad
# ---------------------------------------------------------------------------

def t2c_model_source(ex: dict) -> str:
    L, W, T, R, D, E = (ex[k] * 1000 for k in ("length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m"))
    return f'''import build123d as bd
from cad import model

L, W, T, R, D, E = {L!r}, {W!r}, {T!r}, {R!r}, {D!r}, {E!r}

@model
def mounting_plate():
    with bd.BuildPart() as part:
        with bd.BuildSketch() as outline:
            bd.RectangleRounded(L, W, R)
        bd.extrude(amount=T)
        hx, hy = L / 2 - E, W / 2 - E
        with bd.BuildSketch(bd.Plane.XY.offset(T)) as holes:
            with bd.Locations((hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy)):
                bd.Circle(D / 2)
        bd.extrude(amount=-T, mode=bd.Mode.SUBTRACT)
    return part.part

if __name__ == "__main__":
    mounting_plate()
'''


def t2c_drawing_source(ex: dict) -> tuple[str, float]:
    L, W, T, R, D, E = (ex[k] * 1000 for k in ("length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m"))
    scale = 1.0 if max(L, W) <= 130 and min(L, W) <= 90 else 0.5
    title = ex["label"].upper()
    part_number = "G0-" + ex["id"].upper().replace("PLATE-", "PLATE-")
    src = f'''from cad.eng_drawing import Sheet, eng_drawing
from model import mounting_plate, L, W, T, R, D, E

@eng_drawing(out="drawing.pdf")
def mounting_plate_drawing():
    part = mounting_plate().shape
    sheet = Sheet("A3", scale={scale!r}, title={title!r}, part_number={part_number!r}, material="STEEL 1018", revision="A", general_tolerance="ISO 2768-m")
    top, front, right, iso = sheet.three_views(part, iso=True)
    top.overall()
    front.overall()
    top.hole((L / 2 - E, W / 2 - E, T / 2), D, thru=True, count=4)
    front.dim((-L / 2, -W / 2, 0), (-L / 2, -W / 2, T), text="THK <>")
    return sheet

if __name__ == "__main__":
    mounting_plate_drawing()
'''
    return src, scale


def parse_t2c_faces(setup_text: str) -> list[dict]:
    faces = []
    for line in setup_text.splitlines():
        m = re.match(r"\s+(\S+)\s+([0-9.]+) mm\^2\s+at \(([^)]+)\)\s+(.*)", line)
        if m:
            faces.append({"ref": m.group(1), "area_mm2": float(m.group(2)), "at_mm": m.group(3), "description": m.group(4).strip()})
    return faces


def run_t2c(ex: dict) -> dict:
    eid = ex["id"]
    res_dir = RESULTS / "text_to_cad" / eid
    art_dir = ARTIFACTS / "text_to_cad" / eid
    work_dir = WORK / "text_to_cad" / eid
    for d in (res_dir, art_dir, work_dir):
        d.mkdir(parents=True, exist_ok=True)
    exp_vol = expected_volume_mm3(ex)
    record = {
        "example": eid, "engine": "text_to_cad", "version": "0.11.30",
        "expected_volume_mm3": round(exp_vol, 3),
        "cad": {"status": "failed"}, "drawing": {"status": "failed"}, "fea": {"status": "failed"},
    }
    try:
        if not T2C_BIN.exists():
            raise FileNotFoundError(f"cad binary not found at {T2C_BIN}")
        model_src = t2c_model_source(ex)
        drawing_src, scale = t2c_drawing_source(ex)
        (work_dir / "model.py").write_text(model_src, encoding="utf-8")
        (work_dir / "drawing.py").write_text(drawing_src, encoding="utf-8")
        (res_dir / "model.py").write_text(model_src, encoding="utf-8")
        (res_dir / "drawing.py").write_text(drawing_src, encoding="utf-8")
        # 1. Build model
        r = run([str(T2C_BIN), "run", "model.py"], work_dir, 180, res_dir / "build.stdout.log", res_dir / "build.stderr.log")
        m = re.search(r"^\s*id:\s*(\S+)", r["stdout"], re.MULTILINE)
        if r["code"] != 0 or not m:
            record["cad"]["error"] = (r["stderr"] or r["stdout"] or "no model id")[-1200:]
            record["cad"]["exit_code"] = r["code"]
            return record
        model_id = m.group(1)
        build_line = next((ln.strip() for ln in r["stdout"].splitlines() if ln.startswith("built ")), "")
        record["cad"].update({"model_id": model_id, "run_seconds": r["seconds"], "build_line": build_line})
        step_path = art_dir / "model.step"
        exp = run([str(T2C_BIN), "model", "export", model_id, str(step_path), str(work_dir / "model.stl")], work_dir, 120, res_dir / "export.stdout.log", res_dir / "export.stderr.log")
        if exp["code"] != 0 or not step_path.exists() or step_path.stat().st_size == 0:
            record["cad"]["error"] = (exp["stderr"] or exp["stdout"] or "export failed")[-1200:]
            return record
        # 2. Independent-ish check with the other kernel: use cadquery in the gate0 env.
        qa = cadquery_measure_step(step_path, ex)
        record["cad"].update({
            "status": "passed" if qa.get("passed") else "failed",
            "step": str(step_path.relative_to(ROOT)),
            "step_bytes": step_path.stat().st_size,
            "step_sha256": sha256_file(step_path),
            **qa,
        })
        # 3. Drawing
        dr = run([str(T2C_BIN), "run", "drawing.py"], work_dir, 180, res_dir / "drawing.stdout.log", res_dir / "drawing.stderr.log")
        pdf_src = work_dir / "drawing.pdf"
        pdf_dst = art_dir / "drawing.pdf"
        if dr["code"] == 0 and pdf_src.exists():
            shutil.copy2(pdf_src, pdf_dst)
            record["drawing"] = {
                "status": "passed" if pdf_dst.stat().st_size > 10000 else "failed",
                "pdf": str(pdf_dst.relative_to(ROOT)), "pdf_info": pdf_info(pdf_dst),
                "draw_seconds": dr["seconds"], "scale": scale,
                "note": "Dimensioned A3 PDF with overall dimensions, 4x hole callout and thickness dimension. Text is drawn as outlines, so PDF has no extractable text.",
            }
            if "no fonts available" in (dr["stderr"] or ""):
                record["drawing"]["note"] += " Font cache was empty; rerun after installing DejaVu fonts in ~/.fonts and deleting ~/.cache/ezdxf/font_manager_cache.json."
        else:
            record["drawing"] = {"status": "failed", "exit_code": dr["code"], "error": (dr["stderr"] or dr["stdout"] or "drawing missing")[-1200:], "draw_seconds": dr["seconds"]}
        # 4. FEA: list faces, write study, solve.
        setup = run([str(T2C_BIN), "step", "solve", str(step_path)], work_dir, 180, res_dir / "fea-setup.stdout.log", res_dir / "fea-setup.stderr.log")
        (res_dir / "fea-setup.stderr.log").write_text(setup["stderr"], encoding="utf-8")
        faces = parse_t2c_faces(setup["stdout"])
        fixed = next((f["ref"] for f in faces if "normal -X" in f.get("description", "")), None)
        load = next((f["ref"] for f in faces if "normal +X" in f.get("description", "")), None)
        (res_dir / "faces.json").write_text(json.dumps(faces, indent=2) + "\n", encoding="utf-8")
        if setup["code"] != 0 or not fixed or not load:
            record["fea"] = {"status": "failed", "setup_exit_code": setup["code"], "error": "could not identify -X fixed face and +X load face from setup output: " + (setup["stderr"] or setup["stdout"] or "")[-900:]}
            return record
        analysis = json.loads(EXAMPLES_PATH.read_text(encoding="utf-8"))["analysis"]
        material = json.loads(EXAMPLES_PATH.read_text(encoding="utf-8"))["material"]
        study = {
            "fixtures": [{"faces": [fixed], "type": "fixed"}],
            "loads": [{"faces": [load], "type": "force", "vector_N": analysis["force"]["vector_n"]}],
            "material": {"name": material["id"], "E_MPa": material["elastic_modulus_pa"] / 1e6, "nu": material["poisson_ratio"], "yield_MPa": material["yield_strength_pa"] / 1e6, "density_t_per_mm3": material["density_kg_m3"] / 1e12},
            "margin": analysis["limits"]["min_safety_factor"],
            "checks": [{"kind": "displacement", "limit_mm": analysis["limits"]["max_deflection_m"] * 1000.0, "faces": [load], "label": "tip deflection"}],
        }
        (res_dir / "study.json").write_text(json.dumps(study, indent=2) + "\n", encoding="utf-8")
        fea_dir = work_dir / "fea"
        fr = run([str(T2C_BIN), "step", "solve", str(step_path), "--study", str(res_dir / "study.json"), "--out", str(fea_dir), "--json"], work_dir, 300, res_dir / "fea.stdout.log", res_dir / "fea.stderr.log")
        result_path = fea_dir / "result.json"
        if not result_path.exists():
            record["fea"] = {"status": "failed", "exit_code": fr["code"], "seconds": fr["seconds"], "error": (fr["stderr"] or fr["stdout"] or "no result.json")[-1200:]}
            return record
        result = json.loads(result_path.read_text(encoding="utf-8"))
        shutil.copy2(result_path, art_dir / "fea-result.json")
        meas = result.get("measurements") or {}
        limits = json.loads(EXAMPLES_PATH.read_text(encoding="utf-8"))["analysis"]["limits"]
        sf = meas.get("safety_factor")
        umax = meas.get("max_displacement_mm")
        within_limits = bool(meas) and sf is not None and umax is not None and float(sf) >= float(limits["min_safety_factor"]) and float(umax) <= float(limits["max_deflection_m"]) * 1000.0
        engine_ok = result.get("ok") is True
        record["fea"] = {
            "status": "passed" if engine_ok and within_limits else "solved_with_findings",
            "solved": bool(meas),
            "ok": result.get("ok"),
            "engine_ok": engine_ok,
            "within_loop_limits": within_limits,
            "limits": {"min_safety_factor": limits["min_safety_factor"], "max_deflection_mm": float(limits["max_deflection_m"]) * 1000.0},
            "exit_code": fr["code"], "seconds": fr["seconds"],
            "result_json": str((art_dir / "fea-result.json").relative_to(ROOT)),
            "max_von_mises_MPa": meas.get("max_von_mises_MPa"),
            "yield_MPa": meas.get("yield_MPa"),
            "safety_factor": meas.get("safety_factor"),
            "max_displacement_mm": meas.get("max_displacement_mm"),
            "applied_force_N": meas.get("applied_force_N"),
            "reaction_force_N": meas.get("reaction_force_N"),
            "mesh": meas.get("mesh"),
            "checks": meas.get("checks"),
            "findings": [{"severity": f.get("severity"), "code": f.get("code"), "message": f.get("message")} for f in result.get("findings", [])],
            "note": "Linear static FEA solved by text-to-cad's pinned CalculiX (C3D10, netgen). Exit 1 means a finding failed a check; results are still written and recorded.",
        }
    except Exception as exc:  # noqa: BLE001
        record["error"] = f"{type(exc).__name__}: {exc}"
    return record


def cadquery_measure_step(step_path: Path, ex: dict) -> dict:
    """Measure the exported STEP in a second process/kernel (CadQuery in the shared env)."""
    code = r'''
import json, sys
import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
step, L, W, T, r, d, e, expected = sys.argv[1], *map(float, sys.argv[2:9])
shape = cq.importers.importStep(step)
solids = shape.solids().vals()
bb = shape.val().BoundingBox()
out = {"solid_count": len(solids), "is_valid": bool(shape.val().isValid()), "volume_mm3": float(shape.val().Volume()),
       "bbox_mm": {"x": [bb.xmin, bb.xmax], "y": [bb.ymin, bb.ymax], "z": [bb.zmin, bb.zmax]},
       "cylinders": []}
for f in shape.faces().vals():
    surf = BRepAdaptor_Surface(f.wrapped)
    if surf.GetType() == GeomAbs_Cylinder:
        c = f.Center()
        out["cylinders"].append({"radius_mm": round(float(surf.Cylinder().Radius()), 4), "center_mm": [round(c.x, 3), round(c.y, 3), round(c.z, 3)], "area_mm2": round(float(f.Area()), 3)})
holes = [c for c in out["cylinders"] if abs(c["radius_mm"] - d / 2.0) < 0.01 and abs(c["area_mm2"] - 2.0 * 3.141592653589793 * (d / 2.0) * T) <= 0.05 * (2.0 * 3.141592653589793 * (d / 2.0) * T)]
fillets = [c for c in out["cylinders"] if abs(c["radius_mm"] - r) < 0.01 and abs(c["area_mm2"] - (3.141592653589793 / 2.0) * r * T) <= 0.10 * ((3.141592653589793 / 2.0) * r * T)]
hx, hy = L / 2.0 - e, W / 2.0 - e
expected_hole_xy = [(hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy)]
holes_match = len(holes) == 4 and all(any(abs(c["center_mm"][0] - x) <= 0.05 and abs(c["center_mm"][1] - y) <= 0.05 for x, y in expected_hole_xy) for c in holes)
out["hole_count"] = len(holes); out["fillet_count"] = len(fillets); out["holes_match"] = bool(holes_match)
out["volume_error_pct"] = round(100.0 * (out["volume_mm3"] - expected) / expected, 4)
out["bounds_ok"] = abs(bb.xmin + L / 2) < 0.05 and abs(bb.xmax - L / 2) < 0.05 and abs(bb.ymin + W / 2) < 0.05 and abs(bb.ymax - W / 2) < 0.05 and abs(bb.zmin) < 0.05 and abs(bb.zmax - T) < 0.05
out["passed"] = bool(out["solid_count"] == 1 and out["is_valid"] and abs(out["volume_error_pct"]) <= 0.5 and out["holes_match"] and out["fillet_count"] == 4 and out["bounds_ok"])
print(json.dumps(out))
'''
    L, W, T, r, d, e = (ex[k] * 1000 for k in ("length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m"))
    exp = expected_volume_mm3(ex)
    env = os.environ.copy()
    py = "/tmp/loop-tools/gate0-env/bin/python" if Path("/tmp/loop-tools/gate0-env/bin/python").exists() else sys.executable
    proc = subprocess.run([py, "-c", code, str(step_path), repr(L), repr(W), repr(T), repr(r), repr(d), repr(e), repr(exp)], env=env, capture_output=True, text=True, timeout=120)
    if proc.returncode != 0:
        return {"passed": False, "qa_error": (proc.stderr or proc.stdout)[-1000:]}
    try:
        return json.loads(proc.stdout.strip().splitlines()[-1])
    except Exception as exc:  # noqa: BLE001
        return {"passed": False, "qa_error": f"parse error {exc}: {proc.stdout[-800:]}"}


# ---------------------------------------------------------------------------
# Versions, counts, summary
# ---------------------------------------------------------------------------

def tool_versions() -> dict:
    versions = {
        "solidcraft_cli": {"version": "0.75.0", "archive_sha256": SC_SHA, "asset": "solidcraft-cli-0.75.0-linux-x86_64.tar.gz", "binary": str(SC_BIN)},
        "text_to_cad": {"version": "0.11.30", "repo": str(T2C_REPO), "cad_bin": str(T2C_BIN)},
    }
    for label, cmd in (("solidcraft_version", [str(SC_BIN), "--version"]), ("cad_version", [str(T2C_BIN), "--version"]), ("ccx_version", ["/tmp/loop-tools/gate0-env/bin/ccx", "-v"]), ("gmsh_version", ["/tmp/loop-tools/gate0-env/bin/gmsh", "--version"])):
        try:
            p = subprocess.run(cmd, env=BASE_ENV, capture_output=True, text=True, timeout=30)
            versions[label] = (p.stdout + p.stderr).strip().splitlines()[:2]
        except Exception as exc:  # noqa: BLE001
            versions[label] = f"error: {exc}"
    try:
        import cadquery, ezdxf
        versions["gate0_env"] = {"python": sys.version.split()[0], "cadquery": cadquery.__version__, "ezdxf": ezdxf.__version__}
    except Exception as exc:  # noqa: BLE001
        versions["gate0_env"] = f"error: {exc}"
    try:
        if T2C_REPO.exists():
            versions["text_to_cad"]["git_head"] = subprocess.run(["git", "-C", str(T2C_REPO), "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception:  # noqa: BLE001
        pass
    return versions


def counts_for(engine: str, results: list[dict]) -> dict:
    return {
        "total": len(results),
        "cad_passed": sum(1 for r in results if r["cad"].get("status") == "passed"),
        "drawing_produced": sum(1 for r in results if r["drawing"].get("status") == "passed"),
        "fea_solved": sum(1 for r in results if r["fea"].get("solved") is True),
        "fea_engine_ok": sum(1 for r in results if r["fea"].get("engine_ok") is True),
        "fea_ok": sum(1 for r in results if r["fea"].get("status") == "passed"),
        "fea_not_supported": sum(1 for r in results if r["fea"].get("status") == "not_supported"),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--engine", choices=["solidcraft", "text_to_cad", "all"], default="all")
    ap.add_argument("--only", help="run one example id")
    ap.add_argument("--summary-only", action="store_true")
    args = ap.parse_args()
    data = json.loads(EXAMPLES_PATH.read_text(encoding="utf-8"))
    examples = data["examples"]
    if args.only:
        examples = [e for e in examples if e["id"] == args.only]
    if not examples:
        print("no examples match", file=sys.stderr)
        return 2
    RESULTS.mkdir(parents=True, exist_ok=True)
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    engines = ["solidcraft", "text_to_cad"] if args.engine == "all" else [args.engine]
    if not args.summary_only:
        for engine in engines:
            for ex in examples:
                print(f"[{engine}] {ex['id']} ...", flush=True)
                rec = run_solidcraft(ex) if engine == "solidcraft" else run_t2c(ex)
                p = RESULTS / engine / ex["id"] / "result.json"
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(json.dumps(rec, indent=2) + "\n", encoding="utf-8")
                print(f"  cad={rec['cad'].get('status')} drawing={rec['drawing'].get('status')} fea={rec['fea'].get('status')}", flush=True)
    # Build summary from whatever per-example results exist.
    summary = {
        "schema": "loop.gate0.summary.v1",
        "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "examples_file": str(EXAMPLES_PATH.relative_to(ROOT)),
        "tool_versions": tool_versions(),
        "engines": {},
    }
    for engine in ("solidcraft", "text_to_cad"):
        recs = []
        for ex in data["examples"]:
            p = RESULTS / engine / ex["id"] / "result.json"
            if p.exists():
                recs.append(json.loads(p.read_text(encoding="utf-8")))
        summary["engines"][engine] = {"counts": counts_for(engine, recs), "results": recs}
    summary["recommendation"] = build_recommendation(summary)
    (GATE / "SUMMARY.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({k: v["counts"] for k, v in summary["engines"].items()}, indent=2))
    return 0


def build_recommendation(summary: dict) -> dict:
    sc = summary["engines"].get("solidcraft", {}).get("counts", {})
    t2c = summary["engines"].get("text_to_cad", {}).get("counts", {})
    if sc.get("total") == 10 and t2c.get("total") == 10:
        text = (
            "Use text-to-cad (cad 0.11.30) first as the CAD + drawing + FEA engine for the loop. "
            f"It built and passed the independent STEP check on {t2c.get('cad_passed')}/10 parts, produced {t2c.get('drawing_produced')}/10 dimensioned PDFs, and solved CalculiX FEA on {t2c.get('fea_solved')}/10 parts "
            f"({t2c.get('fea_ok')}/10 met both the 1 mm deflection and 2.0 safety-factor limits at 500 N). "
            "Use SolidCraft v0.75.0 as the second CAD/editor engine and optional drawing path: "
            f"it matched the analytic volume on {sc.get('cad_passed')}/10 parts and exported PDF/DXF on {sc.get('drawing_produced')}/10, but this CLI has no FEA solve command. "
            "Keep the independent STEP re-import check and the loop's own limits/gates; do not rely on either engine's 'built' message as approval."
        )
    else:
        text = "Gate 0 is incomplete: at least one engine does not yet have ten recorded results. Re-run gate0/run_gate0.py before choosing the engine."
    return {
        "primary_engine": "text-to-cad (cad 0.11.30, build123d + CalculiX)" if sc.get("total") == 10 and t2c.get("total") == 10 else "undecided",
        "secondary_engine": "SolidCraft CLI v0.75.0 (CAD/editor and drawing; no FEA in CLI)",
        "summary": text,
        "gates_before_production": [
            "Independent STEP re-import QA in our loop (not the builder's own claim)",
            "Two-mesh FEA refinement check on our parts, not only text-to-cad's automatic finer run",
            "Drawing review by a machinist; SolidCraft DXF dimensions are not DIMENSION entities and text-to-cad PDF text is outlines",
            "CAM toolpaths derived from the verified model plus stock-removal and collision simulation (not part of Gate 0)",
            "Deterministic loop gate: agent proposes, Rust code decides pass/fail",
        ],
    }


if __name__ == "__main__":
    raise SystemExit(main())
