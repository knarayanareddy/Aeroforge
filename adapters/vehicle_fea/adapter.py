#!/usr/bin/env python3
"""Reduced-order whole-vehicle 3-D frame screening adapter.

Builds a small 3-D Euler-Bernoulli frame model from an ``AssemblySpec`` and
solves linear-elastic static load cases with a dense direct solver. The model
is a global stick/frame screening model derived from selected component
geometry and lumped masses; it is not a detailed shell/solid FEA, a
certification model, or a design-allowable analysis.

Contract: docs/ASSEMBLY_PHASE2.md and adapters/vehicle_fea/README.md.
All public JSON uses SI units. No network, no STEP read, no builder metadata,
no BOM read. Deterministic.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Any

try:  # NumPy is checked at runtime so a missing engine is a clean exit 2.
    import numpy as np
except Exception:  # noqa: BLE001
    np = None  # type: ignore[assignment]

from spec_contract import (
    MATERIALS,
    SpecError,
    deep_copy,
    expected_totals,
    unit_volume_m3,
    validate_spec,
)
import frame_model

ADAPTER = "vehicle_fea"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
FEA_SCHEMA = "loop.vehicle-fea.v1"
FEA_FILE = "vehicle-fea.json"

G0 = 9.80665
MAX_NODES = 200
MERGE_TOL_M = 0.05
REACTION_BALANCE_LIMIT_PCT = 2.0
STRESS_SCREEN_FACTOR = 1.0
ROAD_BUMP_M = 0.02
BICYCLE_BUMP_M = 0.01
BUCKLING_SF_LIMIT = 1.0
NO_COMPRESSION_BUCKLING_SF = 1.0e12
MODAL_MODE_COUNT = 6
CHECK_NAMES = (
    "model_valid",
    "solved_all_cases",
    "reaction_balance",
    "finite_results",
    "stress_screen",
    "buckling_screen",
    "modal_results",
)
# Load-path coefficients for the class-appropriate screening cases.
LONGITUDINAL_BRAKING_G = {"bicycle": 0.5, "car": 0.8, "truck": 0.6, "airliner": 0.6}
CORNERING_G = {"bicycle": 0.3, "car": 0.7, "truck": 0.5, "airliner": 0.0}
TOWING_G = {"bicycle": 0.0, "car": 0.3, "truck": 0.3, "airliner": 0.0}
HARD_LANDING_G = 2.5
HARD_LANDING_SPINUP_G = 0.5
HARD_LANDING_SPRING_FACTOR = 1.5


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


class EngineUnavailable(RuntimeError):
    """NumPy cannot be loaded."""


class ModelError(ValueError):
    """The reduced frame model cannot be built or solved."""


@dataclass(frozen=True)
class BeamSection:
    A: float
    Iy: float
    Iz: float
    J: float
    cy: float
    cz: float
    rt: float
    E: float
    G: float
    yield_pa: float
    material_id: str
    b: float
    h: float
    description: str

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


class UnionFind:
    def __init__(self, n: int) -> None:
        self.parent = list(range(n))

    def find(self, x: int) -> int:
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def union(self, a: int, b: int) -> bool:
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return False
        if ra < rb:
            self.parent[rb] = ra
        else:
            self.parent[ra] = rb
        return True


def _clean(value: float, digits: int = 12) -> float:
    rounded = round(float(value), digits)
    return 0.0 if abs(rounded) < 1e-15 else rounded


def _write_json(path: Path, obj: Any) -> None:
    text = json.dumps(obj, indent=2, sort_keys=True, allow_nan=False) + "\n"
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _artifact(out_dir: Path, relative: str, media_type: str) -> dict[str, Any]:
    target = (out_dir / relative).resolve()
    root = out_dir.resolve()
    if root not in target.parents:
        raise RuntimeError(f"artifact path escapes output directory: {relative}")
    if not target.is_file() or target.is_symlink():
        raise RuntimeError(f"artifact is missing or not a regular file: {relative}")
    data = target.read_bytes()
    return {
        "path": relative,
        "media_type": media_type,
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    }


def _engine() -> dict[str, str]:
    if np is None:
        raise EngineUnavailable("cannot import numpy")
    return {"name": "numpy-frame-fea", "version": str(getattr(np, "__version__", "unknown"))}


def _failed_result(
    request_id: str,
    engine: dict[str, str],
    code: str,
    message: str,
    artifacts: list[dict[str, Any]] | None = None,
    summary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        "schema": RESULT_SCHEMA,
        "request_id": request_id,
        "adapter": ADAPTER,
        "status": "failed",
        "engine": engine,
        "summary": summary or {},
        "artifacts": artifacts or [],
        "error": {"code": code, "message": message},
    }


def _write_result(out_dir: Path, result: dict[str, Any]) -> None:
    _write_json(out_dir / "result.json", result)


def _load_envelope(request_path: Path) -> tuple[dict[str, Any], str]:
    try:
        raw = json.loads(request_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise EnvelopeError(f"cannot read request JSON: {exc}") from exc
    if not isinstance(raw, dict):
        raise EnvelopeError("request must be a JSON object")
    expected = {"schema", "request_id", "adapter", "input"}
    missing = sorted(expected - set(raw))
    extra = sorted(set(raw) - expected)
    if missing:
        raise EnvelopeError(f"request is missing keys: {', '.join(missing)}")
    if extra:
        raise EnvelopeError(f"request has unexpected keys: {', '.join(extra)}")
    if raw.get("schema") != REQUEST_SCHEMA:
        raise EnvelopeError(f"request.schema must be {REQUEST_SCHEMA!r}")
    if raw.get("adapter") != ADAPTER:
        raise EnvelopeError(f"request.adapter must be {ADAPTER!r}")
    request_id = raw.get("request_id")
    if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
        raise EnvelopeError("request.request_id must be a non-empty string")
    payload = raw.get("input")
    if not isinstance(payload, dict):
        raise EnvelopeError("request.input must be a JSON object")
    unknown = sorted(set(payload) - {"assembly_spec", "source_step"})
    if unknown:
        raise EnvelopeError(f"request.input has unknown fields: {', '.join(unknown)}")
    if "assembly_spec" not in payload:
        raise EnvelopeError("request.input.assembly_spec is required")
    source_step = payload.get("source_step")
    if source_step is not None:
        if not isinstance(source_step, str) or not source_step or len(source_step) > 128 or "/" in source_step or "\\" in source_step:
            raise EnvelopeError("request.input.source_step must be a plain file name")
    return raw, request_id


# ---------------------------------------------------------------------------
# Geometry and section derivation


def _norm(v: list[float] | tuple[float, ...]) -> float:
    return math.sqrt(sum(float(x) * float(x) for x in v))


def _unit(v: list[float] | tuple[float, ...]) -> list[float]:
    n = _norm(v)
    if n <= 1e-15:
        raise ModelError("zero-length direction vector")
    return [float(x) / n for x in v]


def _material(mid: str) -> dict[str, float]:
    m = MATERIALS[mid]
    nu = m["poisson_ratio"]
    E = m["elastic_modulus_pa"]
    return {
        "E": E,
        "G": E / (2.0 * (1.0 + nu)),
        "yield": m["yield_strength_pa"],
        "density": m["density_kg_m3"],
    }


def _local_axes(p1: tuple[float, ...], p2: tuple[float, ...]) -> tuple[list[float], list[float], list[float]]:
    d = [p2[k] - p1[k] for k in range(3)]
    ex = _unit(d)
    ref = [0.0, 0.0, 1.0] if abs(ex[2]) <= 0.9 else [1.0, 0.0, 0.0]
    # ey = normalize(ref x ex)
    ey = [
        ref[1] * ex[2] - ref[2] * ex[1],
        ref[2] * ex[0] - ref[0] * ex[2],
        ref[0] * ex[1] - ref[1] * ex[0],
    ]
    ey = _unit(ey)
    ez = [
        ex[1] * ey[2] - ex[2] * ey[1],
        ex[2] * ey[0] - ex[0] * ey[2],
        ex[0] * ey[1] - ex[1] * ey[0],
    ]
    return ex, ey, ez


def _instance_offset(comp: dict[str, Any], index: int) -> list[float]:
    off = comp["pattern"]["offset_m"]
    return [float(off[k]) * index for k in range(3)]


def _wing_endpoints(comp: dict[str, Any], index: int) -> tuple[tuple[float, ...], tuple[float, ...]]:
    p = comp["parameters"]
    pos = comp["position_m"]
    off = _instance_offset(comp, index)
    span = float(p["semi_span_m"])
    sweep = math.radians(float(p["sweep_deg"]))
    dihedral = math.radians(float(p["dihedral_deg"]))
    side = float(p["side"])
    root = (float(pos[0]) + off[0], float(pos[1]) + off[1], float(pos[2]) + off[2])
    tip = (
        root[0] + math.tan(sweep) * span,
        root[1] + side * span,
        root[2] + math.tan(dihedral) * span,
    )
    return root, tip


def _shell_endpoints(comp: dict[str, Any], index: int) -> tuple[tuple[float, ...], tuple[float, ...]]:
    p = comp["parameters"]
    pos = comp["position_m"]
    off = _instance_offset(comp, index)
    start = (float(pos[0]) + off[0], float(pos[1]) + off[1], float(pos[2]) + off[2])
    end = (start[0] + float(p["length_m"]), start[1], start[2])
    return start, end


def _line_endpoints(comp: dict[str, Any], index: int) -> tuple[tuple[float, ...], tuple[float, ...]]:
    p = comp["parameters"]
    off = _instance_offset(comp, index)
    start = tuple(float(p["start_m"][k]) + off[k] for k in range(3))
    end = tuple(float(p["end_m"][k]) + off[k] for k in range(3))
    return start, end  # type: ignore[return-value]


def _instance_center(comp: dict[str, Any], index: int) -> tuple[float, float, float]:
    kind = comp["kind"]
    if kind in ("tube", "rod"):
        a, b = _line_endpoints(comp, index)
    elif kind == "wing":
        a, b = _wing_endpoints(comp, index)
    elif kind in ("fuselage", "nacelle"):
        a, b = _shell_endpoints(comp, index)
    else:
        p = comp["position_m"]
        off = _instance_offset(comp, index)
        return (float(p[0]) + off[0], float(p[1]) + off[1], float(p[2]) + off[2])
    return ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, (a[2] + b[2]) / 2.0)


def _unit_mass(comp: dict[str, Any]) -> float:
    volume = unit_volume_m3(comp["kind"], comp["parameters"])
    density = MATERIALS[comp["material_id"]]["density_kg_m3"]
    return volume * density


def _combine_sections(secs: list[BeamSection], fallback: BeamSection | None) -> BeamSection:
    pool = secs if secs else ([fallback] if fallback is not None else [])
    if not pool:
        raise ModelError("cannot derive connector section from empty section pool")
    n = float(len(pool))
    return BeamSection(
        A=sum(s.A for s in pool) / n,
        Iy=sum(s.Iy for s in pool) / n,
        Iz=sum(s.Iz for s in pool) / n,
        J=sum(s.J for s in pool) / n,
        cy=sum(s.cy for s in pool) / n,
        cz=sum(s.cz for s in pool) / n,
        rt=max(s.rt for s in pool),
        E=max(s.E for s in pool),
        G=max(s.G for s in pool),
        yield_pa=min(s.yield_pa for s in pool),
        material_id="connector_link",
        b=sum(s.b for s in pool) / n,
        h=sum(s.h for s in pool) / n,
        description="numerical rigid-link connector beam (excluded from stress screening)",
    )


# ---------------------------------------------------------------------------
# Model building


def _cluster_points(points: list[tuple[float, float, float]], tol: float) -> tuple[list[list[float]], dict[int, int]]:
    n = len(points)
    uf = UnionFind(n)
    for i in range(n):
        for j in range(i + 1, n):
            dx = points[i][0] - points[j][0]
            dy = points[i][1] - points[j][1]
            dz = points[i][2] - points[j][2]
            if dx * dx + dy * dy + dz * dz <= tol * tol:
                uf.union(i, j)
    groups: dict[int, list[int]] = {}
    for i in range(n):
        groups.setdefault(uf.find(i), []).append(i)
    ordered = []
    for indices in groups.values():
        cx = sum(points[i][0] for i in indices) / len(indices)
        cy = sum(points[i][1] for i in indices) / len(indices)
        cz = sum(points[i][2] for i in indices) / len(indices)
        ordered.append(((cx, cy, cz), indices))
    ordered.sort(key=lambda item: (round(item[0][0], 9), round(item[0][1], 9), round(item[0][2], 9)))
    coords: list[list[float]] = []
    point_to_node: dict[int, int] = {}
    for node_id, (coord, indices) in enumerate(ordered):
        coords.append([coord[0], coord[1], coord[2]])
        for idx in indices:
            point_to_node[idx] = node_id
    return coords, point_to_node


def _build_model(spec: dict[str, Any], source_step: str | None = None) -> dict[str, Any]:
    return frame_model.build_model(sys.modules[__name__], spec, source_step)


# ---------------------------------------------------------------------------
# Frame finite-element solver


def _element_stiffness(sec: BeamSection, L: float) -> "np.ndarray":
    """12x12 local 3-D Euler-Bernoulli frame stiffness matrix."""
    assert np is not None
    k = np.zeros((12, 12), dtype=float)
    EA = sec.E * sec.A
    EJ = sec.G * sec.J
    EIz = sec.E * sec.Iz
    EIy = sec.E * sec.Iy
    L2 = L * L
    L3 = L2 * L
    # axial
    k[0, 0] = k[6, 6] = EA / L
    k[0, 6] = k[6, 0] = -EA / L
    # torsion
    k[3, 3] = k[9, 9] = EJ / L
    k[3, 9] = k[9, 3] = -EJ / L
    # bending in local x-y plane: v, theta_z (EIz)
    k[1, 1] = k[7, 7] = 12.0 * EIz / L3
    k[1, 7] = k[7, 1] = -12.0 * EIz / L3
    k[1, 5] = k[5, 1] = 6.0 * EIz / L2
    k[1, 11] = k[11, 1] = 6.0 * EIz / L2
    k[5, 7] = k[7, 5] = -6.0 * EIz / L2
    k[7, 11] = k[11, 7] = -6.0 * EIz / L2
    k[5, 5] = k[11, 11] = 4.0 * EIz / L
    k[5, 11] = k[11, 5] = 2.0 * EIz / L
    # bending in local x-z plane: w, theta_y (EIy)
    k[2, 2] = k[8, 8] = 12.0 * EIy / L3
    k[2, 8] = k[8, 2] = -12.0 * EIy / L3
    k[2, 4] = k[4, 2] = -6.0 * EIy / L2
    k[2, 10] = k[10, 2] = -6.0 * EIy / L2
    k[4, 8] = k[8, 4] = 6.0 * EIy / L2
    k[8, 10] = k[10, 8] = 6.0 * EIy / L2
    k[4, 4] = k[10, 10] = 4.0 * EIy / L
    k[4, 10] = k[10, 4] = 2.0 * EIy / L
    return k


def _element_transform(p1: "np.ndarray", p2: "np.ndarray", L: float) -> tuple["np.ndarray", "np.ndarray", "np.ndarray", "np.ndarray"]:
    assert np is not None
    ex = (p2 - p1) / L
    ref = np.array([0.0, 0.0, 1.0]) if abs(ex[2]) <= 0.9 else np.array([1.0, 0.0, 0.0])
    ey = np.cross(ref, ex)
    ey = ey / np.linalg.norm(ey)
    ez = np.cross(ex, ey)
    R = np.vstack((ex, ey, ez))
    T = np.zeros((12, 12), dtype=float)
    for block in range(4):
        T[block * 3:(block + 1) * 3, block * 3:(block + 1) * 3] = R
    return ex, ey, ez, T


def assemble_stiffness(node_coords: "np.ndarray", beams: list[dict[str, Any]]) -> tuple["np.ndarray", list[dict[str, Any]]]:
    """Assemble global K and cache per-element data."""
    assert np is not None
    n = len(node_coords)
    ndof = 6 * n
    K = np.zeros((ndof, ndof), dtype=float)
    cache: list[dict[str, Any]] = []
    for index, b in enumerate(beams):
        p1 = node_coords[b["n1"]]
        p2 = node_coords[b["n2"]]
        L = float(np.linalg.norm(p2 - p1))
        if not (math.isfinite(L) and L > 1e-9):
            raise ModelError(f"beam {b['label']} has zero or invalid length")
        ex, ey, ez, T = _element_transform(p1, p2, L)
        k_local = _element_stiffness(b["section"], L)
        k_global = T.T @ k_local @ T
        dofs = np.array([6 * b["n1"] + i for i in range(6)] + [6 * b["n2"] + i for i in range(6)], dtype=int)
        K[np.ix_(dofs, dofs)] += k_global
        cache.append({
            "label": b["label"], "n1": b["n1"], "n2": b["n2"], "dofs": dofs,
            "T": T, "k_local": k_local, "L": L, "section": b["section"],
            "is_connector": bool(b.get("is_connector", False)),
            "kind": b.get("kind", ""),
        })
    return K, cache


def _stress_at_end(force_local: "np.ndarray", sec: BeamSection, end: int) -> tuple[float, float, float]:
    """Return (normal stress, torsional shear, von Mises) at a beam end."""
    # End 1 local DOFs 0..5, end 2 local DOFs 6..11.
    base = 0 if end == 0 else 6
    N = abs(float(force_local[base + 0]))
    T = abs(float(force_local[base + 3]))
    My = abs(float(force_local[base + 4]))
    Mz = abs(float(force_local[base + 5]))
    normal = N / sec.A + My * sec.cz / sec.Iy + Mz * sec.cy / sec.Iz
    tau = T * sec.rt / sec.J if sec.J > 0 else 0.0
    vm = math.sqrt(normal * normal + 3.0 * tau * tau)
    return normal, tau, vm


def solve_static_case(
    K: "np.ndarray",
    cache: list[dict[str, Any]],
    ndof: int,
    fixed: dict[int, float],
    F: "np.ndarray",
    spring_dofs: dict[int, float] | None = None,
) -> dict[str, Any]:
    """Solve one linear static case with prescribed DOF values (zero default).

    ``spring_dofs`` adds grounded translational springs (N/m) for equivalent
    suspension/landing-gear vertical compliance. Spring reactions are included
    in the reaction balance.
    """
    assert np is not None
    spring_dofs = spring_dofs or {}
    K_total = K.copy()
    for dof, stiffness in spring_dofs.items():
        K_total[int(dof), int(dof)] += float(stiffness)
    fixed_idx = np.array(sorted(fixed), dtype=int)
    free_mask = np.ones(ndof, dtype=bool)
    free_mask[fixed_idx] = False
    free_idx = np.flatnonzero(free_mask)
    u = np.zeros(ndof, dtype=float)
    for dof, value in fixed.items():
        u[int(dof)] = float(value)
    Kff = K_total[np.ix_(free_idx, free_idx)]
    Kfc = K[np.ix_(free_idx, fixed_idx)]
    rhs = F[free_idx] - Kfc @ u[fixed_idx]
    try:
        u_f = np.linalg.solve(Kff, rhs) if len(free_idx) else np.zeros(0, dtype=float)
    except np.linalg.LinAlgError as exc:
        raise ModelError(f"singular stiffness matrix: {exc}") from exc
    if not np.all(np.isfinite(u_f)):
        raise ModelError("non-finite displacement solution")
    u[free_idx] = u_f
    residual = K_total @ u - F
    residual_rel = float(np.linalg.norm(residual[free_idx]) / max(float(np.linalg.norm(rhs)), 1e-12))
    reactions = np.zeros(ndof, dtype=float)
    reactions[fixed_idx] = residual[fixed_idx]
    for dof, stiffness in spring_dofs.items():
        reactions[int(dof)] = -float(stiffness) * u[int(dof)]

    n = ndof // 6
    disp = u.reshape((n, 6))
    translations = disp[:, :3]
    disp_norms = np.linalg.norm(translations, axis=1)
    max_node = int(np.argmax(disp_norms))
    max_disp = float(disp_norms[max_node])

    max_normal = 0.0
    max_tau = 0.0
    max_vm = 0.0
    max_element = ""
    min_sf: float | None = None
    min_buckling_sf: float | None = None
    max_buckling_util = 0.0
    max_buckling_element = ""
    connector_peak_vm = 0.0
    connector_energy = 0.0
    total_energy = 0.0
    for elem in cache:
        u_e = u[elem["dofs"]]
        u_l = elem["T"] @ u_e
        f_l = elem["k_local"] @ u_l
        sec: BeamSection = elem["section"]
        n1, t1, vm1 = _stress_at_end(f_l, sec, 0)
        n2, t2, vm2 = _stress_at_end(f_l, sec, 1)
        normal = max(n1, n2)
        tau = max(t1, t2)
        vm = max(vm1, vm2)
        energy = 0.5 * float(u_l @ (elem["k_local"] @ u_l))
        if math.isfinite(energy) and energy > 0.0:
            total_energy += energy
        if elem["is_connector"]:
            connector_peak_vm = max(connector_peak_vm, vm)
            if math.isfinite(energy) and energy > 0.0:
                connector_energy += energy
            continue
        if vm > max_vm:
            max_vm = vm
            max_element = elem["label"]
        max_normal = max(max_normal, normal)
        max_tau = max(max_tau, tau)
        if vm > 0:
            sf = sec.yield_pa / vm
            min_sf = sf if min_sf is None else min(min_sf, sf)
        # Euler buckling screen for axial compression, pinned-pinned length.
        L = float(elem["L"])
        compression = max(0.0, float(f_l[0]), -float(f_l[6]))
        i_min = min(sec.Iy, sec.Iz)
        p_cr = math.pi ** 2 * sec.E * i_min / max(L * L, 1e-12)
        util = compression / p_cr if p_cr > 0.0 else 0.0
        if util > max_buckling_util:
            max_buckling_util = util
            max_buckling_element = elem["label"]
        if util > 0.0:
            sf_b = 1.0 / util
            min_buckling_sf = sf_b if min_buckling_sf is None else min(min_buckling_sf, sf_b)

    no_compression = min_buckling_sf is None
    if no_compression:
        min_buckling_sf = NO_COMPRESSION_BUCKLING_SF

    reaction_vec = reactions.reshape((n, 6))[:, :3]
    R_sum = reaction_vec.sum(axis=0)
    external = F.reshape((n, 6))[:, :3]
    F_sum = external.sum(axis=0)
    F_abs_sum = float(np.linalg.norm(external, axis=1).sum())
    residual_force = R_sum + F_sum
    reaction_error_pct = 100.0 * float(np.linalg.norm(residual_force)) / max(F_abs_sum, 1e-9)

    return {
        "max_displacement_m": max_disp,
        "max_displacement_node": max_node,
        "max_stress_pa": max_vm,
        "max_normal_stress_pa": max_normal,
        "max_torsional_shear_pa": max_tau,
        "max_stress_element": max_element,
        "min_yield_safety_factor": min_sf,
        "min_buckling_safety_factor": min_buckling_sf,
        "max_buckling_utilization": max_buckling_util,
        "max_buckling_element": max_buckling_element,
        "buckling_no_compression": no_compression,
        "connector_peak_von_mises_pa": connector_peak_vm,
        "connector_strain_energy_share": connector_energy / max(total_energy, 1e-18),
        "reaction_balance_error_pct": reaction_error_pct,
        "reaction_force_sum_n": [float(v) for v in R_sum],
        "applied_force_sum_n": [float(v) for v in F_sum],
        "residual_relative": residual_rel,
        "displacements_m": disp,  # internal only; removed before writing JSON
    }


# ---------------------------------------------------------------------------
# Load cases


def _spring_supports(model: dict[str, Any], cls: str) -> tuple[dict[int, float], dict[int, float]]:
    """Wheel supports with geometry-derived vertical tire/gear springs.

    UX, UY and RX remain restrained; UZ is carried by a grounded spring. The
    per-node stiffness comes from the wheel/tire geometry and rubber material
    measured in the model (``model['support_springs']``). RX restrains wheel
    spin. ``cls`` is kept for call compatibility; no class stiffness table is
    used.
    """
    del cls
    fixed: dict[int, float] = {}
    springs: dict[int, float] = {}
    table = model.get("support_springs") or {}
    for node in model["support_nodes"]:
        for local in (0, 1, 3):  # UX, UY, RX
            fixed[6 * node + local] = 0.0
        stiffness = float(table.get(node, 0.0))
        if not (math.isfinite(stiffness) and stiffness > 0.0):
            raise ModelError(f"support node {node} has no positive geometry-derived spring stiffness")
        springs[6 * node + 2] = stiffness
    return fixed, springs


def _support_axes(model: dict[str, Any]) -> tuple[list[int], list[int], list[int], list[int]]:
    """Return front/rear and +Y/-Y support node sets by geometry."""
    supports = list(model["support_nodes"])
    coords = model["node_coords"]
    xs = [float(coords[n][0]) for n in supports]
    ys = [float(coords[n][1]) for n in supports]
    if not xs:
        return [], [], [], []
    # Split at the axle-spacing mid-point, not the mean support position: a
    # multi-wheel main gear group must not be split into "front" and "rear".
    x_mid = 0.5 * (min(xs) + max(xs))
    y_mid = 0.5 * (min(ys) + max(ys))
    tol = 1e-9 * max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
    front = [n for n in supports if float(coords[n][0]) <= x_mid]
    rear = [n for n in supports if float(coords[n][0]) > x_mid]
    pos_y = [n for n in supports if float(coords[n][1]) > y_mid + tol]
    neg_y = [n for n in supports if float(coords[n][1]) < y_mid - tol]
    return front, rear, pos_y, neg_y


def _mass_cg_z(model: dict[str, Any]) -> float:
    coords = model["node_coords"]
    masses = model["node_mass"]
    total = float(np.sum(masses))
    if total <= 0.0:
        return 0.0
    return float(np.sum(masses * coords[:, 2]) / total)


def _wheelbase_m(model: dict[str, Any]) -> float:
    coords = model["node_coords"]
    xs = [float(coords[n][0]) for n in model["support_nodes"]]
    return max(xs) - min(xs) if xs else 0.0


def _track_m(model: dict[str, Any]) -> float:
    coords = model["node_coords"]
    ys = [float(coords[n][1]) for n in model["support_nodes"]]
    return max(ys) - min(ys) if ys else 0.0


def _base_fixed(model: dict[str, Any]) -> dict[int, float]:
    """Rigid support fallback retained for callers/tests that need it."""
    fixed: dict[int, float] = {}
    for node in model["support_nodes"]:
        for local in (0, 1, 2, 3):
            fixed[6 * node + local] = 0.0
    return fixed


def _gravity_force(model: dict[str, Any], factor: float) -> "np.ndarray":
    assert np is not None
    n = len(model["node_coords"])
    F = np.zeros((n, 6), dtype=float)
    F[:, 2] = -model["node_mass"] * G0 * factor
    return F.reshape(-1)


def _add_lateral(model: dict[str, Any], F: "np.ndarray", factor_g: float) -> "np.ndarray":
    assert np is not None
    n = len(model["node_coords"])
    out = F.reshape((n, 6)).copy()
    out[:, 1] += model["node_mass"] * G0 * factor_g
    return out.reshape(-1)


def _add_longitudinal(model: dict[str, Any], F: "np.ndarray", factor_g: float) -> "np.ndarray":
    assert np is not None
    n = len(model["node_coords"])
    out = F.reshape((n, 6)).copy()
    out[:, 0] += model["node_mass"] * G0 * factor_g
    return out.reshape(-1)


def _add_axle_load_transfer(model: dict[str, Any], F: "np.ndarray", longitudinal_g: float) -> "np.ndarray":
    """Add braking/traction pitch load transfer as vertical axle forces."""
    assert np is not None
    if abs(longitudinal_g) <= 0.0:
        return F
    n = len(model["node_coords"])
    out = F.reshape((n, 6)).copy()
    wheelbase = _wheelbase_m(model)
    if wheelbase <= 1e-9:
        return out.reshape(-1)
    ground_z = min(float(model["node_coords"][s][2]) for s in model["support_nodes"])
    cg_z = _mass_cg_z(model)
    height = max(cg_z - ground_z, 0.0)
    total_force = float(np.sum(model["node_mass"])) * G0 * abs(longitudinal_g)
    transfer = total_force * height / wheelbase
    front, rear, _, _ = _support_axes(model)
    sign = 1.0 if longitudinal_g >= 0.0 else -1.0
    for node in front:
        out[node, 2] += sign * transfer / max(len(front), 1)
    for node in rear:
        out[node, 2] -= sign * transfer / max(len(rear), 1)
    return out.reshape(-1)


def _add_roll_load_transfer(model: dict[str, Any], F: "np.ndarray", lateral_g: float) -> "np.ndarray":
    """Add cornering/lateral roll load transfer as vertical left/right forces."""
    assert np is not None
    if abs(lateral_g) <= 0.0:
        return F
    n = len(model["node_coords"])
    out = F.reshape((n, 6)).copy()
    track = _track_m(model)
    if track <= 1e-9:
        return out.reshape(-1)
    ground_z = min(float(model["node_coords"][s][2]) for s in model["support_nodes"])
    cg_z = _mass_cg_z(model)
    height = max(cg_z - ground_z, 0.0)
    total_force = float(np.sum(model["node_mass"])) * G0 * abs(lateral_g)
    transfer = total_force * height / track
    _, _, pos_y, neg_y = _support_axes(model)
    sign = 1.0 if lateral_g >= 0.0 else -1.0
    for node in pos_y:
        out[node, 2] += sign * transfer / max(len(pos_y), 1)
    for node in neg_y:
        out[node, 2] -= sign * transfer / max(len(neg_y), 1)
    return out.reshape(-1)


def _rear_hitch_node(model: dict[str, Any]) -> int:
    """Rear-most structural node for a drawbar/hitch point load."""
    supports = set(model["support_nodes"])
    coords = model["node_coords"]
    candidates = [n for n in range(len(coords)) if n not in supports]
    if not candidates:
        candidates = list(range(len(coords)))
    max_x = max(float(coords[n][0]) for n in candidates)
    near_rear = [n for n in candidates if float(coords[n][0]) >= max_x - 1e-6]
    return min(near_rear, key=lambda n: (float(coords[n][2]), n))


def _add_wing_lift(model: dict[str, Any], F: "np.ndarray", lift_factor: float = 1.0, torsion: bool = True) -> "np.ndarray":
    assert np is not None
    n = len(model["node_coords"])
    out = F.reshape((n, 6)).copy()
    stations = model["wing_stations"]
    weighted = [(s, max(float(s["chord_m"]), 0.0)) for s in stations if float(s["t"]) > 1e-6]
    total_w = sum(w for _, w in weighted)
    if not weighted or total_w <= 0:
        raise ModelError("airliner wing lift case requires non-root wing stations")
    total_weight = model["lumped_mass_kg"] * G0
    total_lift = total_weight * lift_factor
    for s, w in weighted:
        lift = total_lift * (w / total_w)
        node = int(s["node"])
        out[node, 2] += lift
        if torsion:
            eccentricity = 0.25 * float(s["chord_m"])
            axis = s.get("axis") or [0.0, 1.0, 0.0]
            norm = math.sqrt(sum(float(v) * float(v) for v in axis))
            if norm <= 1e-15:
                raise ModelError("wing station has a zero span axis")
            # Wing solids extend from the leading edge toward +X. The beam axis
            # is near mid-chord, so the 25%-chord lift point has r = (-e, 0, 0).
            # Lift is +Z, so r x F = (0, +e*lift, 0); project it on the span axis.
            moment_vec = (0.0, eccentricity * lift, 0.0)
            along_axis = sum(moment_vec[k] * float(axis[k]) / norm for k in range(3))
            for local in range(3):
                out[node, 3 + local] += along_axis * float(axis[local])
    return out.reshape(-1)


def build_load_cases(spec: dict[str, Any], model: dict[str, Any]) -> list[dict[str, Any]]:
    assert np is not None
    cls = spec["vehicle_class"]
    fixed, springs = _spring_supports(model, cls)
    stiffness_values = sorted(set(float(v) for v in springs.values()))
    support_desc = (
        "wheel nodes restrain UX, UY, RX; UZ is carried by per-node vertical tire/gear springs "
        f"derived from wheel geometry and rubber properties ({min(stiffness_values):.0f} to "
        f"{max(stiffness_values):.0f} N/m)"
    )
    braking = LONGITUDINAL_BRAKING_G[cls]
    cornering = CORNERING_G[cls]
    towing = TOWING_G[cls]
    cases: list[dict[str, Any]] = []
    if cls != "airliner":
        gravity = _gravity_force(model, 1.0)
        cases.append({
            "name": "vertical_1g", "description": f"1g vertical gravity on all lumped masses; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs), "F": gravity,
        })
        cases.append({
            "name": "vertical_2g", "description": f"2g vertical gravity on all lumped masses; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs), "F": _gravity_force(model, 2.0),
        })
        cases.append({
            "name": "lateral_1g", "description": f"1g vertical gravity plus 1g lateral (+Y) body inertia and roll load transfer between left/right support nodes; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_roll_load_transfer(model, _add_lateral(model, gravity, 1.0), 1.0),
        })
        cases.append({
            "name": "cornering_1g", "description": f"1g vertical gravity plus {cornering:g}g lateral (+Y) body inertia and roll load transfer between left/right support nodes; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_roll_load_transfer(model, _add_lateral(model, gravity, cornering), cornering),
        })
        cases.append({
            "name": "braking_1g", "description": f"1g vertical gravity plus {braking:g}g longitudinal (+X) braking body inertia and pitch load transfer between front/rear support nodes; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_axle_load_transfer(model, _add_longitudinal(model, gravity, braking), braking),
        })
        if towing > 0.0:
            hitch = _rear_hitch_node(model)
            F_tow = gravity.reshape((-1, 6)).copy()
            F_tow[hitch, 0] -= model["lumped_mass_kg"] * G0 * towing
            cases.append({
                "name": "towing_0p3g", "description": f"1g vertical gravity plus a {towing:g}g drawbar pull applied at the rear-most structural node {hitch} in -X (no uniform body inertia); {support_desc}.",
                "fixed": dict(fixed), "springs": dict(springs), "F": F_tow.reshape(-1),
            })
        bump_fixed = dict(fixed)
        bump_springs = dict(springs)
        front = min(model["support_nodes"], key=lambda node: (float(model["node_coords"][node][0]), float(model["node_coords"][node][1]), node))
        bump_m = BICYCLE_BUMP_M if cls == "bicycle" else ROAD_BUMP_M
        bump_fixed[6 * front + 2] = bump_m
        bump_springs.pop(6 * front + 2, None)
        cases.append({
            "name": "one_wheel_bump", "description": f"1g gravity plus prescribed +{bump_m:.3f} m vertical bump at the front-left support node {front} (torsion case); other supports use vertical springs.",
            "fixed": bump_fixed, "springs": bump_springs, "F": gravity,
        })
    else:
        gravity = _gravity_force(model, 1.0)
        cases.append({
            "name": "ground_1g", "description": f"1g vertical gravity on all lumped masses; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs), "F": gravity,
        })
        cases.append({
            "name": "ground_2g", "description": f"2g vertical gravity on all lumped masses; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs), "F": _gravity_force(model, 2.0),
        })
        hard_springs = {dof: stiffness * HARD_LANDING_SPRING_FACTOR for dof, stiffness in springs.items()}
        cases.append({
            "name": "landing_hard_2p5g", "description": f"{HARD_LANDING_G:g}g vertical hard-landing body inertia plus {HARD_LANDING_SPINUP_G:g}g longitudinal wheel spin-up inertia with pitch load transfer, using a {HARD_LANDING_SPRING_FACTOR:g}x firmed gear spring model; {support_desc}.",
            "fixed": dict(fixed), "springs": hard_springs,
            "F": _add_axle_load_transfer(model, _add_longitudinal(model, _gravity_force(model, HARD_LANDING_G), HARD_LANDING_SPINUP_G), HARD_LANDING_SPINUP_G),
        })
        cases.append({
            "name": "lateral_1g", "description": f"1g vertical gravity plus 1g lateral (+Y) body inertia and roll load transfer between left/right support nodes; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_roll_load_transfer(model, _add_lateral(model, gravity, 1.0), 1.0),
        })
        gh_lat, gh_lon = 0.5, 0.3
        cases.append({
            "name": "ground_handling_1g", "description": f"1g vertical gravity plus {gh_lat:g}g lateral (+Y) and {gh_lon:g}g longitudinal (+X) body inertia with roll and pitch load transfer; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_axle_load_transfer(model, _add_longitudinal(model, _add_roll_load_transfer(model, _add_lateral(model, gravity, gh_lat), gh_lat), gh_lon), gh_lon),
        })
        cases.append({
            "name": "braking_0p6g", "description": f"1g vertical gravity plus {braking:g}g longitudinal (+X) braking body inertia and pitch load transfer between front/rear support nodes; {support_desc}.",
            "fixed": dict(fixed), "springs": dict(springs),
            "F": _add_axle_load_transfer(model, _add_longitudinal(model, gravity, braking), braking),
        })
        cases.append({
            "name": "wing_lift_1g", "description": "1g gravity on all lumped masses plus 1g total-weight lift distributed to non-root lifting-surface stations by local chord; lift is offset by 25% local chord to apply torsion about the measured wing span axis.",
            "fixed": dict(fixed), "springs": dict(springs), "F": _add_wing_lift(model, gravity, 1.0, True),
        })
        cases.append({
            "name": "gust_wing_lift_1p5g", "description": "1g gravity plus 1.5g total-weight gust lift distributed to non-root lifting-surface stations by local chord, with 25% chord torsion about the measured wing span axis.",
            "fixed": dict(fixed), "springs": dict(springs), "F": _add_wing_lift(model, _gravity_force(model, 1.0), 1.5, True),
        })
    for c in cases:
        if not np.all(np.isfinite(c["F"])):
            raise ModelError(f"load case {c['name']} contains non-finite loads")
    return cases


# ---------------------------------------------------------------------------
# Full evaluation


def eigen_frequencies_hz(Kff: "np.ndarray", Mff: "np.ndarray", count: int = MODAL_MODE_COUNT) -> list[float]:
    """Lowest undamped frequencies from symmetric K and SPD mass M."""
    assert np is not None
    L = np.linalg.cholesky(Kff)
    X = np.linalg.solve(L, Mff)
    Y = np.linalg.solve(L, X.T)
    A = 0.5 * (Y.T + Y)
    mu = np.linalg.eigvalsh(A)
    positive = [float(v) for v in mu if math.isfinite(float(v)) and float(v) > 0.0]
    positive.sort(reverse=True)
    return [math.sqrt(1.0 / v) / (2.0 * math.pi) for v in positive[:count]]


def modal_analysis(K: "np.ndarray", model: dict[str, Any], cls: str) -> dict[str, Any]:
    """Lowest undamped natural frequencies with grounded support springs.

    Uses a lumped diagonal mass matrix (translational mass plus a small rotary
    inertia from the median beam length) and a Cholesky reduction of the
    generalized eigenproblem. Screening only; not a flutter/aeroelastic or
    certification model.
    """
    assert np is not None
    fixed, springs = _spring_supports(model, cls)
    n = len(model["node_coords"])
    ndof = 6 * n
    K_total = K.copy()
    for dof, stiffness in springs.items():
        K_total[int(dof), int(dof)] += float(stiffness)
    fixed_idx = np.array(sorted(fixed), dtype=int)
    free_mask = np.ones(ndof, dtype=bool)
    free_mask[fixed_idx] = False
    free_idx = np.flatnonzero(free_mask)
    Kff = K_total[np.ix_(free_idx, free_idx)]
    Kff = 0.5 * (Kff + Kff.T)
    lengths = sorted(float(b["length_m"]) for b in model["beams"] if not b.get("is_connector", False))
    l_char = lengths[len(lengths) // 2] if lengths else 1.0
    mass_diag = np.zeros(ndof, dtype=float)
    node_mass = model["node_mass"]
    for node in range(n):
        m = max(float(node_mass[node]), 0.0)
        if m <= 0.0:
            m = 1e-9
        for local in (0, 1, 2):
            mass_diag[6 * node + local] = m
        rot_inertia = m * l_char * l_char / 12.0
        for local in (3, 4, 5):
            mass_diag[6 * node + local] = rot_inertia
    Mff = np.diag(mass_diag[free_idx])
    frequencies = eigen_frequencies_hz(Kff, Mff, MODAL_MODE_COUNT)
    return {
        "method": "lumped diagonal mass matrix, grounded vertical support springs, Cholesky generalized eigen reduction",
        "mode_count": len(frequencies),
        "frequencies_hz": [_clean(f) for f in frequencies],
        "characteristic_length_m": _clean(l_char),
        "mass_matrix": "diagonal: translational nodal mass plus rotary inertia m*L_char^2/12",
        "limits": "undamped linear modes of the reduced frame only; no aerodynamics, contact, damping, or certification use",
    }


LIMITS = [
    "Reduced-order global frame screening only, not detailed shell/solid FEA, not a certification model, and not a design-allowable analysis.",
    "Passing requires re-imported STEP geometry (source_step); the spec-primitive fallback is test-only and cannot pass. Geometry is derived from STEP OBB extents, volume and measured centres plus spec material/kind; no component-id tokens or subsystem whitelists select members.",
    "Primary member selection uses mechanism and load-path rules: moving joint subtrees and solid rods are excluded; thin-walled large cans and low-density composite panels are excluded; remaining secondary members must frame into a connected load-path group with at least two members; lifting/shell surfaces define the frame when present. This is a screening idealization, not a full load-path optimization.",
    "Sections are equivalent beam sections from measured solid volume/extents, not exact thin-walled cross-section integration; local details, joints, contacts, panels, holes, and stress concentrations are not modelled.",
    "Lumped masses use the pack's analytic component mass estimates multiplied by G0. Payload/cabin mass is already part of the pack total; no extra payload factor is added.",
    "Connector beams are numerical links added to connect otherwise disjoint members; they carry load but are excluded from stress and buckling screening. The connector peak stress and strain-energy share are reported so connector-dominated results are visible.",
    "Stress screening compares maximum combined axial+bending normal stress and torsional shear (von Mises) against nominal material yield with a coarse factor of 1.0; it ignores transverse shear, fatigue, and interactions. Euler buckling is screened separately with pinned-pinned length and minimum I; lateral-torsional, local and inelastic buckling are not checked. Cases with no compression pass with utilization 0 and a large finite sentinel SF.",
    "Supports restrain rubber-tired wheel-node UX, UY, and RX; UZ is carried by per-node vertical springs derived from wheel/tire geometry and rubber material using a documented thin-ring screening factor. This is not a validated tire, suspension, or landing-gear model.",
    "Road braking/cornering/towing cases apply body inertia plus axle pitch or left/right roll load transfer, or a drawbar point load at the rear-most structural node; they are static screening idealizations, not multibody dynamics or tire-contact models. Hard landing adds spin-up inertia and firmer gear springs but is not a drop or oleo-stroke simulation.",
    "Airliner wing lift and gust cases are equivalent chord-weighted distributions with a 25%-chord torsional offset about the measured wing span axis; they are not aeroelastic loads or certified flight-envelope cases.",
    "Thin body panels, secondary links, landing-gear struts, and parts inside the wheel attachment zone are treated as support compliance or lumped mass rather than primary beams. For the car class only, an equivalent closed-box body beam derived from the STEP extent is added and included in stress screening.",
    "Modal results are undamped linear modes of the reduced frame with a lumped diagonal mass matrix and grounded support springs; no aerodynamics, damping, contact, or certification use.",
]


def _empty_record(spec: dict[str, Any], totals: dict[str, Any], error: str) -> dict[str, Any]:
    return {
        "schema": FEA_SCHEMA,
        "passed": False,
        "checks": {name: False for name in CHECK_NAMES},
        "load_cases": [],
        "summary": {
            "assembly_id": spec["assembly_id"],
            "vehicle_class": spec["vehicle_class"],
            "node_count": 0,
            "beam_count": 0,
            "component_beam_count": 0,
            "connector_beam_count": 0,
            "support_node_count": 0,
            "total_mass_kg": 0.0,
            "bom_mass_kg": _clean(totals["mass_kg"]),
            "boundary_conditions": "none (model build failed)",
            "material_assumptions": "nominal pack material E, G, yield from spec_contract.MATERIALS",
            "geometry_m": G0,
            "stress_screen_factor": STRESS_SCREEN_FACTOR,
            "method": "reduced-order 3-D Euler-Bernoulli frame model, dense direct solve",
            "limits": LIMITS,
        },
        "errors": [error],
    }


def evaluate_vehicle(spec: dict[str, Any], source_step: str | None = None) -> dict[str, Any]:
    assert np is not None
    totals = expected_totals(spec)
    if not source_step:
        return _empty_record(
            spec, totals,
            "source_step is required for a passing vehicle_fea result; spec-primitive fallback is test-only",
        )
    try:
        model = _build_model(deep_copy(spec), source_step)
    except ModelError as exc:
        return _empty_record(spec, totals, f"model build failed: {exc}")
    coords = model["node_coords"]
    node_count = int(len(coords))
    beams = model["beams"]
    beam_count = len(beams)
    errors: list[str] = []
    model_ok = True
    if node_count <= 0 or node_count > MAX_NODES:
        errors.append(f"node count {node_count} is outside [1, {MAX_NODES}]")
        model_ok = False
    if beam_count <= 0 or model["component_beam_count"] <= 0:
        errors.append("no component beams were generated")
        model_ok = False
    if len(model["support_nodes"]) < 2:
        errors.append("fewer than two wheel support nodes")
        model_ok = False
    if model["mass_relative_error"] > 1e-6:
        errors.append(f"lumped mass {model['lumped_mass_kg']:.9g} kg differs from BOM {model['bom_mass_kg']:.9g} kg")
        model_ok = False
    finite_sections = True
    for b in beams:
        sec: BeamSection = b["section"]
        vals = (sec.A, sec.Iy, sec.Iz, sec.J, sec.cy, sec.cz, sec.rt, sec.E, sec.G, sec.yield_pa, sec.b, sec.h)
        if not all(math.isfinite(float(v)) for v in vals) or sec.A <= 0 or sec.Iy <= 0 or sec.Iz <= 0 or sec.J <= 0:
            finite_sections = False
            errors.append(f"invalid section properties on {b['label']}")
            break
    if not finite_sections:
        model_ok = False
    try:
        K, cache = assemble_stiffness(coords, beams)
    except (ModelError, np.linalg.LinAlgError) as exc:
        errors.append(f"stiffness assembly failed: {exc}")
        K, cache = None, []
        model_ok = False

    load_cases_out: list[dict[str, Any]] = []
    modal: dict[str, Any] | None = None
    checks = {name: False for name in CHECK_NAMES}
    checks["model_valid"] = bool(model_ok and K is not None)
    if checks["model_valid"] and K is not None:
        try:
            cases = build_load_cases(spec, model)
        except ModelError as exc:
            errors.append(f"load case build failed: {exc}")
            cases = []
        solved = 0
        reaction_ok = True
        finite_ok = True
        stress_ok = True
        buckling_ok = True
        ndof = 6 * node_count
        for case in cases:
            try:
                result = solve_static_case(K, cache, ndof, case["fixed"], case["F"], case.get("springs"))
            except (ModelError, np.linalg.LinAlgError) as exc:
                errors.append(f"{case['name']}: {exc}")
                finite_ok = False
                reaction_ok = False
                stress_ok = False
                buckling_ok = False
                continue
            solved += 1
            vals = [result["max_displacement_m"], result["max_stress_pa"], result["reaction_balance_error_pct"], result["residual_relative"]]
            is_finite = all(math.isfinite(float(v)) for v in vals) and math.isfinite(float(result["max_normal_stress_pa"])) and math.isfinite(float(result["max_torsional_shear_pa"]))
            residual_ok = float(result["residual_relative"]) <= 1e-6
            finite_ok = finite_ok and is_finite
            reaction_ok = reaction_ok and float(result["reaction_balance_error_pct"]) <= REACTION_BALANCE_LIMIT_PCT
            sf = result["min_yield_safety_factor"]
            case_stress_ok = bool(is_finite and sf is not None and float(sf) >= STRESS_SCREEN_FACTOR)
            stress_ok = stress_ok and case_stress_ok
            bsf = result["min_buckling_safety_factor"]
            no_compression = bool(result.get("buckling_no_compression"))
            case_buckling_ok = bool(is_finite and bsf is not None and float(bsf) >= BUCKLING_SF_LIMIT)
            buckling_ok = buckling_ok and case_buckling_ok
            if not is_finite or not residual_ok:
                errors.append(f"{case['name']}: non-finite result or linear-solve residual above 1e-6")
            if not case_stress_ok and is_finite:
                errors.append(f"{case['name']}: coarse stress screen below factor {STRESS_SCREEN_FACTOR} (min yield SF {sf})")
            if not case_buckling_ok and is_finite:
                errors.append(f"{case['name']}: linear Euler buckling screen below SF {BUCKLING_SF_LIMIT} (min SF {bsf}, element {result['max_buckling_element']})")
            load_cases_out.append({
                "name": case["name"],
                "description": case["description"],
                "max_displacement_m": _clean(result["max_displacement_m"]),
                "max_displacement_node": result["max_displacement_node"],
                "max_stress_pa": _clean(result["max_stress_pa"]),
                "max_normal_stress_pa": _clean(result["max_normal_stress_pa"]),
                "max_torsional_shear_pa": _clean(result["max_torsional_shear_pa"]),
                "max_stress_element": result["max_stress_element"],
                "min_yield_safety_factor": _clean(result["min_yield_safety_factor"]) if result["min_yield_safety_factor"] is not None else None,
                "stress_screen_ok": case_stress_ok,
                "min_buckling_safety_factor": _clean(result["min_buckling_safety_factor"]) if result["min_buckling_safety_factor"] is not None else None,
                "max_buckling_utilization": _clean(result["max_buckling_utilization"]),
                "max_buckling_element": result["max_buckling_element"],
                "buckling_no_compression": no_compression,
                "buckling_note": "no non-connector element is in axial compression; utilization 0, SF reported as large finite sentinel" if no_compression else "Euler pinned-pinned compression screen",
                "buckling_screen_ok": case_buckling_ok,
                "connector_peak_von_mises_pa": _clean(result.get("connector_peak_von_mises_pa", 0.0)),
                "connector_strain_energy_share": _clean(result.get("connector_strain_energy_share", 0.0)),
                "reaction_balance_error_pct": _clean(result["reaction_balance_error_pct"]),
                "reaction_force_sum_n": [_clean(v) for v in result["reaction_force_sum_n"]],
                "applied_force_sum_n": [_clean(v) for v in result["applied_force_sum_n"]],
                "solver": {
                    "method": "3D Euler-Bernoulli frame, dense direct solve",
                    "dof_count": ndof,
                    "free_dof_count": ndof - len(case["fixed"]),
                    "residual_relative": _clean(result["residual_relative"]),
                    "support_springs": {str(k): _clean(v) for k, v in sorted(case.get("springs", {}).items())},
                },
            })
        checks["solved_all_cases"] = bool(cases and solved == len(cases) and all(c.get("solver", {}).get("residual_relative", 1.0) <= 1e-6 for c in load_cases_out))
        checks["reaction_balance"] = bool(cases and solved == len(cases) and reaction_ok)
        checks["finite_results"] = bool(cases and solved == len(cases) and finite_ok)
        checks["stress_screen"] = bool(cases and solved == len(cases) and stress_ok)
        checks["buckling_screen"] = bool(cases and solved == len(cases) and buckling_ok)
        modal: dict[str, Any] | None = None
        try:
            modal = modal_analysis(K, model, spec["vehicle_class"])
            checks["modal_results"] = bool(modal["mode_count"] > 0 and all(math.isfinite(f) and f > 0.0 for f in modal["frequencies_hz"]))
            if not checks["modal_results"]:
                errors.append("modal analysis returned no positive finite modes")
        except Exception as exc:  # noqa: BLE001
            modal = {"method": "failed", "mode_count": 0, "frequencies_hz": [], "error": f"{type(exc).__name__}: {exc}"}
            checks["modal_results"] = False
            errors.append(f"modal analysis failed: {type(exc).__name__}: {exc}")
    else:
        errors.append("model is not valid; static cases were not solved")

    checks = {name: bool(checks.get(name, False)) for name in CHECK_NAMES}
    passed = bool(all(checks.values()) and not errors)
    summary = {
        "assembly_id": spec["assembly_id"],
        "vehicle_class": spec["vehicle_class"],
        "node_count": node_count,
        "beam_count": beam_count,
        "component_beam_count": model["component_beam_count"],
        "connector_beam_count": model["connector_beam_count"],
        "support_node_count": len(model["support_nodes"]),
        "support_nodes": model["support_nodes"],
        "support_springs_n_per_m": {str(k): _clean(v) for k, v in sorted(model.get("support_springs", {}).items())},
        "selected_counts": model["selected_counts"],
        "selection": model.get("selection", {}),
        "geometry_source": model.get("geometry_source", "spec_primitives"),
        "geometry_method": "STEP re-import OBB extents/volume and measured solid centers" if model.get("geometry_source") == "step" else "spec primitive dimensions (test-only fallback; not passable)",
        "candidate_count": model.get("candidate_count", 0),
        "selected_component_count": model.get("selected_component_count", 0),
        "total_mass_kg": _clean(model["lumped_mass_kg"]),
        "bom_mass_kg": _clean(model["bom_mass_kg"]),
        "mass_relative_error": _clean(model["mass_relative_error"]),
        "boundary_conditions": f"Rubber-tired wheel support nodes: UX=UY=0, RX=0; UZ carried by per-node geometry-derived vertical springs ({min(float(v) for v in model.get('support_springs', {0: 0}).values()):.0f} to {max(float(v) for v in model.get('support_springs', {0: 0}).values()):.0f} N/m); one-wheel-bump prescribes UZ at one support.",
        "connector_report": {
            "max_connector_strain_energy_share": _clean(max((float(c.get("connector_strain_energy_share", 0.0)) for c in load_cases_out), default=0.0)),
            "max_connector_peak_von_mises_pa": _clean(max((float(c.get("connector_peak_von_mises_pa", 0.0)) for c in load_cases_out), default=0.0)),
            "screened": False,
            "note": "connector links are numerical load paths; their demand share is reported but they are not stress/buckling screened",
        },
        "material_assumptions": "Nominal pack material E, G and yield from spec_contract.MATERIALS; no design allowables or factors beyond the documented screening factor.",
        "gravity_m_s2": G0,
        "stress_screen_factor": STRESS_SCREEN_FACTOR,
        "buckling_sf_limit": BUCKLING_SF_LIMIT,
        "stress_metric": "maximum combined axial + biaxial bending normal stress and torsional shear, compared as von Mises; transverse shear ignored",
        "buckling_metric": "Euler pinned-pinned Pcr = pi^2 E I_min / L^2 against axial compression at beam ends; lateral-torsional, local and inelastic buckling ignored",
        "method": "Reduced-order 3-D Euler-Bernoulli frame model built from geometry-derived beams and lumped component masses; dense direct static solve; Euler buckling and lumped-mass modal screening.",
        "modal": modal if modal is not None else {"method": "not run", "mode_count": 0, "frequencies_hz": []},
        "node_selection": {
            "geometry": "beam-like and shell-like solids are identified from STEP OBB extents/volume plus spec material/kind and envelope-relative length and cross-section thresholds; no component-id tokens or subsystem whitelists are used",
            "load_path_filter": "moving joint subtrees and solid rods are excluded; tubes need aspect >= 5.5 and section fill >= 0.12; low-density composite boxes are excluded; remaining members must form a connected load-path group (endpoint-to-segment reach, 2D XY projection for horizontal pairs) with at least two members; lifting/shell surfaces define the frame when present",
            "segmenting": "wing solids split into 4 segments, fuselage into 2, nacelle into 1; measured solid volume gives section area; OBB extents projected on solver local axes give cross-section dimensions",
            "family_filter": "thin secondary members are dropped when their area is below 25% (tube/rod) or 15% (box) of the largest area in the same geometry family; members inside the rubber-tired wheel attachment zone are treated as support compliance",
            "wheel_and_mass_routing": "wheel supports and unbounded component masses attach to strong nearby nodes by distance / (length*sqrt(area)); selected member mass is split over its beam nodes",
            "car_equivalent_body": "the car class adds a 4-segment equivalent closed-box body beam whose width/height come from the STEP extent (0.8*width x 0.3*height, 12 mm aluminum wall) and whose stations include measured axle positions; it carries no extra mass and is included in stress screening",
            "merge_tolerance_m": MERGE_TOL_M,
            "node_cap": MAX_NODES,
        },
        "limits": LIMITS,
    }
    return {
        "schema": FEA_SCHEMA,
        "passed": passed,
        "checks": checks,
        "load_cases": load_cases_out,
        "summary": summary,
        "errors": errors,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Reduced-order whole-vehicle frame FEA screening")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Job directory for outputs")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"vehicle_fea: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    record_path = out_dir / FEA_FILE
    try:
        if record_path.is_file() or record_path.is_symlink():
            record_path.unlink()
    except OSError as exc:
        print(f"vehicle_fea: cannot clean output: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        engine = {"name": "numpy-frame-fea", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"vehicle_fea: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(
            out_dir,
            _failed_result(request_id, {"name": "numpy-frame-fea", "version": "unavailable"}, "engine_unavailable", str(exc)),
        )
        print(f"vehicle_fea: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_assembly_spec", str(exc)))
        return 0

    try:
        record = evaluate_vehicle(deep_copy(spec), envelope["input"].get("source_step"))
    except Exception as exc:  # noqa: BLE001 - unexpected solver failure becomes a failed record
        record = _empty_record(spec, expected_totals(spec), f"vehicle_fea internal error: {type(exc).__name__}: {exc}")

    try:
        _write_json(record_path, record)
        artifacts = [_artifact(out_dir, FEA_FILE, "application/json")]
        failed_checks = sorted(name for name, value in record["checks"].items() if not value)
        summary = {
            "vehicle_fea_passed": record["passed"],
            "failed_checks": failed_checks,
            "node_count": record["summary"]["node_count"],
            "beam_count": record["summary"]["beam_count"],
            "connector_beam_count": record["summary"]["connector_beam_count"],
            "total_mass_kg": record["summary"]["total_mass_kg"],
            "load_case_count": len(record["load_cases"]),
            "load_cases": [
                {
                    "name": c["name"],
                    "max_displacement_m": c["max_displacement_m"],
                    "max_stress_pa": c["max_stress_pa"],
                    "max_stress_element": c["max_stress_element"],
                    "min_yield_safety_factor": c["min_yield_safety_factor"],
                    "reaction_balance_error_pct": c["reaction_balance_error_pct"],
                }
                for c in record["load_cases"]
            ],
        }
        if record["passed"]:
            result = {
                "schema": RESULT_SCHEMA,
                "request_id": request_id,
                "adapter": ADAPTER,
                "status": "passed",
                "engine": engine,
                "summary": summary,
                "artifacts": artifacts,
                "error": None,
            }
        else:
            message = "vehicle FEA failed: " + (", ".join(failed_checks) if failed_checks else "unknown")
            if record["errors"]:
                message += "; " + "; ".join(str(item) for item in record["errors"][:3])
            result = _failed_result(
                request_id, engine, "vehicle_fea_failed", message, artifacts=artifacts, summary=summary
            )
        _write_result(out_dir, result)
        return 0
    except OSError as exc:
        print(f"vehicle_fea: cannot write result: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
