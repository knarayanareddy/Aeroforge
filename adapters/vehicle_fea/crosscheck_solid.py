#!/usr/bin/env python3
"""Independent small-frame cross-check: reduced beam model vs 3-D solid FEA.

Builds a two-element rectangular cantilever (two STEP box solids), derives its
frame sections from the STEP through ``frame_model`` (including the structural
member selector), solves the reduced frame, and solves the same two-element
beam as a 3-D C3D8I solid mesh with CalculiX. It compares tip deflection,
peak root stress, root vertical reaction, and a spring-supported tip case
against its closed-form solution. Prints a JSON summary and exits nonzero on
failure. This is a solver/geometry verification harness, not a vehicle pack.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import adapter  # noqa: E402
import frame_model  # noqa: E402

LENGTH = 1.0
WIDTH = 0.06
DEPTH = 0.04
E_MOD = 68.9e9
NU = 0.33
TIP_LOAD_N = -100.0
ACCEPT_PCT = 5.0
ACCEPT_STRESS_PCT = 20.0
ACCEPT_REACTION_PCT = 2.0
SPRING_K_N_PER_M = 25_000.0


def _spec() -> dict:
    def box(cid: str, subsystem: str, material: str, size: list[float], pos: list[float],
            count: int = 1, offset: list[float] | None = None) -> dict:
        return {
            "id": cid, "name": cid, "part_number": cid.upper().replace(".", "-"),
            "subsystem": subsystem, "kind": "box", "material_id": material,
            "position_m": pos, "parameters": {"size_m": size},
            "pattern": {"count": count, "offset_m": offset or [0.0, 0.0, 0.0]},
        }

    return {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": "vehicle-fea-crosscheck-01",
        "vehicle_class": "bicycle",
        "designation": "Solid FEA cross-check cantilever",
        "description": "Two-element box cantilever for reduced-frame vs solid FEA verification.",
        "envelope_m": {"length": 1.2, "width": 0.30, "height": 0.70},
        "mass_budget_kg": 20.0,
        "components": [
            box("frame.beam_left", "frame", "aluminum_6061_t6", [0.5, WIDTH, DEPTH], [0.25, 0.0, 0.0]),
            box("frame.beam_right", "frame", "aluminum_6061_t6", [0.5, WIDTH, DEPTH], [0.75, 0.0, 0.0]),
            box("wheels.dummy", "wheels", "glass_laminated", [0.05, 0.05, 0.05], [0.2, 0.0, 0.2], 8, [0.005, 0.0, 0.0]),
            box("drivetrain.dummy", "drivetrain", "glass_laminated", [0.05, 0.05, 0.05], [0.2, 0.05, 0.2], 8, [0.005, 0.0, 0.0]),
            box("cockpit.dummy", "cockpit", "seat_foam", [0.05, 0.05, 0.05], [0.2, 0.0, 0.3], 6, [0.005, 0.0, 0.0]),
            box("brakes.dummy", "brakes", "rubber_tire", [0.05, 0.05, 0.05], [0.2, -0.05, 0.3], 6, [0.005, 0.0, 0.0]),
        ],
    }


def _write_step(spec: dict, path: Path) -> None:
    import cadquery as cq

    solids = []
    for comp in spec["components"]:
        size = comp["parameters"]["size_m"]
        pat = comp["pattern"]
        for idx in range(int(pat["count"])):
            center = [comp["position_m"][k] + pat["offset_m"][k] * idx for k in range(3)]
            solid = cq.Solid.makeBox(size[0] * 1000.0, size[1] * 1000.0, size[2] * 1000.0, cq.Vector(
                (center[0] - size[0] / 2.0) * 1000.0,
                (center[1] - size[1] / 2.0) * 1000.0,
                (center[2] - size[2] / 2.0) * 1000.0))
            solids.append(solid)
    cq.Compound.makeCompound(solids).exportStep(str(path))


def _reduced_model(spec: dict, workdir: Path) -> dict:
    old = os.getcwd()
    os.chdir(workdir)
    try:
        expanded = frame_model._expand(spec)
        geometry = frame_model._step_geometry(spec, "assembly.step", expanded)
        env = spec["envelope_m"]
        diag = math.sqrt(sum(float(env[k]) ** 2 for k in ("length", "width", "height")))
        raw_candidates = []
        for (comp, idx), rec in zip(expanded, geometry):
            cand = frame_model._beam_candidate(adapter, comp, idx, rec, "step", 0.0, 0.0)
            if cand is not None:
                raw_candidates.append(cand)
        candidates, _selection = frame_model.select_structural_candidates(spec, raw_candidates, diag)
        if len(candidates) != 2:
            raise RuntimeError(f"expected 2 structural beams from STEP, got {len(candidates)}")
        candidates.sort(key=lambda c: 0.5 * (c["p1"][0] + c["p2"][0]))
        points = []
        for cand in candidates:
            for p in (cand["p1"], cand["p2"]):
                if not any(math.dist(p, q) <= 0.01 for q in points):
                    points.append(p)
        coords = adapter.np.asarray(points, dtype=float)
        beams = []
        for cand in candidates:
            n1 = min(range(len(points)), key=lambda i: math.dist(points[i], cand["p1"]))
            n2 = min(range(len(points)), key=lambda i: math.dist(points[i], cand["p2"]))
            beams.append({"n1": n1, "n2": n2, "section": cand["section"],
                          "label": cand["cid"], "ckey": None, "kind": "box",
                          "subsystem": "frame", "is_connector": False,
                          "length_m": math.dist(points[n1], points[n2])})
        K, cache = adapter.assemble_stiffness(coords, beams)
        tip_index = max(range(len(points)), key=lambda i: points[i][0])
        root_index = min(range(len(points)), key=lambda i: points[i][0])
        F = adapter.np.zeros(6 * len(points), dtype=float)
        F[6 * tip_index + 2] = TIP_LOAD_N
        fixed = {6 * root_index + k: 0.0 for k in range(6)}
        result = adapter.solve_static_case(K, cache, 6 * len(points), fixed, F)
        # Spring-supported variant: grounded vertical spring at the tip.
        spring_result = adapter.solve_static_case(
            K, cache, 6 * len(points), fixed, F, {6 * tip_index + 2: SPRING_K_N_PER_M}
        )
        I = min(c["section"].Iy for c in candidates)
        E = candidates[0]["section"].E
        beam_w = TIP_LOAD_N / (3.0 * E * I / LENGTH ** 3 + SPRING_K_N_PER_M)
        return {
            "node_count": len(points),
            "beam_count": len(beams),
            "sections": [{"A": c["section"].A, "Iy": c["section"].Iy, "Iz": c["section"].Iz,
                          "E": c["section"].E, "b": c["section"].b, "h": c["section"].h}
                         for c in candidates],
            "tip_deflection_m": float(result["displacements_m"][tip_index, 2]),
            "max_bending_stress_pa": float(result["max_stress_pa"]),
            "reaction_force_sum_n": [float(v) for v in result["reaction_force_sum_n"]],
            "spring_tip_deflection_m": float(spring_result["displacements_m"][tip_index, 2]),
            "spring_analytic_deflection_m": beam_w,
            "spring_relative_error_pct": abs(float(spring_result["displacements_m"][tip_index, 2]) - beam_w) / max(abs(beam_w), 1e-15) * 100.0,
        }
    finally:
        os.chdir(old)


def _ccx_binary() -> str | None:
    env = os.environ.get("CCX")
    if env and os.path.isfile(env) and os.access(env, os.X_OK):
        return env
    candidate = Path("/tmp/loop-tools/gate0-env/bin/ccx")
    if candidate.is_file() and os.access(candidate, os.X_OK):
        return str(candidate)
    for directory in os.environ.get("PATH", "").split(os.pathsep):
        p = Path(directory) / "ccx"
        if p.is_file() and os.access(p, os.X_OK):
            return str(p)
    return None


def _solid_deflection(ccx: str, workdir: Path) -> dict:
    nx, ny, nz = 24, 6, 4
    xs = [LENGTH * i / nx for i in range(nx + 1)]
    ys = [-WIDTH / 2.0 + WIDTH * j / ny for j in range(ny + 1)]
    zs = [-DEPTH / 2.0 + DEPTH * k / nz for k in range(nz + 1)]

    def nid(i: int, j: int, k: int) -> int:
        return (i * (ny + 1) + j) * (nz + 1) + k + 1

    lines = ["*HEADING", "reduced-frame cross-check solid cantilever", "*NODE"]
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            for k, z in enumerate(zs):
                lines.append(f"{nid(i,j,k)}, {x:.9f}, {y:.9f}, {z:.9f}")
    lines.append("*ELEMENT, TYPE=C3D8I, ELSET=EALL")
    eid = 0
    root_elements = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                eid += 1
                n = [nid(i, j, k), nid(i + 1, j, k), nid(i + 1, j + 1, k), nid(i, j + 1, k),
                     nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1), nid(i, j + 1, k + 1)]
                lines.append(f"{eid}, " + ", ".join(map(str, n)))
                if i == 0:
                    root_elements.append(eid)
    lines += [
        "*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1",
        "*MATERIAL, NAME=MAT1",
        "*ELASTIC",
        f"{E_MOD:.6e}, {NU}",
        "*DENSITY",
        "2700.0",
        "*BOUNDARY",
    ]
    for j in range(ny + 1):
        for k in range(nz + 1):
            lines.append(f"{nid(0, j, k)}, 1, 3, 0.0")
    tip_nodes = [nid(nx, j, k) for j in range(ny + 1) for k in range(nz + 1)]
    root_nodes = [nid(0, j, k) for j in range(ny + 1) for k in range(nz + 1)]
    for name, nodes in (("NALL", tip_nodes), ("NROOT", root_nodes), ("EROOT", root_elements)):
        ids = [str(n) for n in nodes]
        for start in range(0, len(ids), 16):
            if start == 0:
                lines.append(f"*NSET, NSET={name}" if name != "EROOT" else f"*ELSET, ELSET={name}")
            else:
                lines.append(f"*NSET, NSET={name}" if name != "EROOT" else f"*ELSET, ELSET={name}")
            lines.append(",".join(ids[start:start + 16]))
    lines += ["*STEP", "*STATIC", "*CLOAD"]
    fz = TIP_LOAD_N / len(tip_nodes)
    for node in tip_nodes:
        lines.append(f"{node}, 3, {fz:.9f}")
    lines += [
        "*NODE PRINT, NSET=NALL", "U",
        "*NODE PRINT, NSET=NROOT", "RF",
        "*EL PRINT, ELSET=EROOT", "S",
        "*END STEP",
    ]
    inp = workdir / "solid.inp"
    inp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    proc = subprocess.run([ccx, "-i", "solid"], cwd=workdir, capture_output=True, text=True, timeout=120)
    if proc.returncode != 0:
        raise RuntimeError(f"ccx failed rc={proc.returncode}: {proc.stdout[-400:]} {proc.stderr[-400:]}")
    dat = (workdir / "solid.dat").read_text(encoding="utf-8", errors="replace")
    marker = "displacements (vx,vy,vz)"
    pos = dat.find(marker)
    if pos < 0:
        raise RuntimeError("ccx .dat has no displacement block")
    vals = {}
    for line in dat[pos:].splitlines()[1:]:
        parts = line.split()
        if len(parts) == 4:
            try:
                vals[int(parts[0])] = float(parts[3])
            except ValueError:
                continue
        elif vals:
            break
    if not all(n in vals for n in tip_nodes):
        raise RuntimeError("ccx .dat is missing tip node displacements")
    uz = sum(vals[n] for n in tip_nodes) / len(tip_nodes)

    # Root reaction force (sum of vertical reactions over the clamped face).
    reaction_marker = "forces (fx,fy,fz)"
    rpos = dat.find(reaction_marker)
    if rpos < 0:
        raise RuntimeError("ccx .dat has no reaction-force block")
    reaction_fz = 0.0
    reaction_rows = 0
    for line in dat[rpos:].splitlines()[1:]:
        parts = line.split()
        if len(parts) == 4:
            try:
                node = int(parts[0])
                fz_value = float(parts[3])
            except ValueError:
                if reaction_rows:
                    break
                continue
            if node in root_nodes:
                reaction_fz += fz_value
                reaction_rows += 1
        elif reaction_rows:
            break
    if reaction_rows != len(root_nodes):
        raise RuntimeError(f"ccx reaction block has {reaction_rows} root rows, expected {len(root_nodes)}")

    # Peak von Mises stress over root elements from printed integration-point stresses.
    stress_marker = "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
    spos = dat.find(stress_marker)
    if spos < 0:
        raise RuntimeError("ccx .dat has no stress block")
    peak_vm = 0.0
    stress_rows = 0
    for line in dat[spos:].splitlines()[1:]:
        parts = line.split()
        if len(parts) == 8:
            try:
                int(parts[0]); int(parts[1])
                sxx, syy, szz, sxy, sxz, syz = (float(v) for v in parts[2:8])
            except ValueError:
                if stress_rows:
                    break
                continue
            vm = math.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2)
                           + 3.0 * (sxy ** 2 + sxz ** 2 + syz ** 2))
            peak_vm = max(peak_vm, vm)
            stress_rows += 1
        elif stress_rows:
            break
    if stress_rows == 0:
        raise RuntimeError("ccx stress block has no integration-point rows")
    return {"node_count": (nx + 1) * (ny + 1) * (nz + 1), "element_count": nx * ny * nz,
            "element_type": "C3D8I", "tip_deflection_m": uz,
            "reaction_force_sum_n": [0.0, 0.0, reaction_fz],
            "peak_von_mises_pa": peak_vm, "root_stress_rows": stress_rows}


def run_check() -> dict:
    adapter._engine()
    ccx = _ccx_binary()
    if ccx is None:
        raise RuntimeError("CalculiX ccx binary not found (set CCX or install the pinned environment)")
    with tempfile.TemporaryDirectory(prefix="vehicle-fea-crosscheck-") as tmp:
        workdir = Path(tmp)
        spec = adapter.validate_spec(_spec())
        _write_step(spec, workdir / "assembly.step")
        reduced = _reduced_model(spec, workdir)
        solid = _solid_deflection(ccx, workdir)
    red = reduced["tip_deflection_m"]
    sol = solid["tip_deflection_m"]
    error_pct = abs(red - sol) / max(abs(sol), 1e-15) * 100.0
    red_stress = reduced["max_bending_stress_pa"]
    sol_stress = solid["peak_von_mises_pa"]
    stress_error_pct = abs(red_stress - sol_stress) / max(abs(sol_stress), 1e-15) * 100.0
    red_reaction = reduced["reaction_force_sum_n"][2]
    sol_reaction = solid["reaction_force_sum_n"][2]
    reaction_error_pct = abs(red_reaction - sol_reaction) / max(abs(sol_reaction), 1e-15) * 100.0
    spring_ok = reduced["spring_relative_error_pct"] <= 1e-6
    passed = (
        error_pct <= ACCEPT_PCT
        and stress_error_pct <= ACCEPT_STRESS_PCT
        and reaction_error_pct <= ACCEPT_REACTION_PCT
        and spring_ok
    )
    return {
        "reduced_frame": reduced,
        "solid_fea": solid,
        "comparison": {
            "reduced_tip_deflection_m": red,
            "solid_tip_deflection_m": sol,
            "relative_error_pct": error_pct,
            "accept_limit_pct": ACCEPT_PCT,
            "reduced_max_stress_pa": red_stress,
            "solid_peak_von_mises_pa": sol_stress,
            "stress_relative_error_pct": stress_error_pct,
            "stress_accept_limit_pct": ACCEPT_STRESS_PCT,
            "reduced_reaction_fz_n": red_reaction,
            "solid_reaction_fz_n": sol_reaction,
            "reaction_relative_error_pct": reaction_error_pct,
            "reaction_accept_limit_pct": ACCEPT_REACTION_PCT,
            "spring_reduced_tip_deflection_m": reduced["spring_tip_deflection_m"],
            "spring_analytic_tip_deflection_m": reduced["spring_analytic_deflection_m"],
            "spring_relative_error_pct": reduced["spring_relative_error_pct"],
            "spring_support_check_passed": spring_ok,
            "passed": passed,
        },
    }


def main() -> int:
    try:
        report = run_check()
    except Exception as exc:  # noqa: BLE001
        print(json.dumps({"passed": False, "error": f"{type(exc).__name__}: {exc}"}, indent=2, sort_keys=True))
        return 1
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0 if report["comparison"]["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
