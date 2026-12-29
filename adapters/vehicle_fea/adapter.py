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

ADAPTER = "vehicle_fea"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
FEA_SCHEMA = "loop.vehicle-fea.v1"
FEA_FILE = "vehicle-fea.json"

G0 = 9.80665
MAX_NODES = 200
MAX_LINE_BEAMS = 30
LINE_BEAM_LIMITS = {"bicycle": 10, "car": 30, "truck": 30, "airliner": 24}
MAX_BOX_BEAMS = 10
MIN_LINE_LENGTH_M = 0.15
FRAGILE_BOX_MATERIALS = {"glass_laminated", "seat_foam", "rubber_tire"}
NON_STRUCTURAL_BOX_IDS = (
    "bumper", "grille", "mirror", "handle", "hinge", "latch", "wiper", "light",
    "window", "headlight", "taillight", "filler", "gearbox", "flap", "aileron",
    "elevator", "rudder", "door", "seat", "cushion", "fender", "fairing",
    "slat", "spoiler", "trim_tab", "radar", "brake", "caliper", "pylon",
    "reverser", "exhaust", "spinner", "fan_blade",
)
NON_STRUCTURAL_LINE_IDS = (
    "bolt", "screw", "stud", "nut", "washer", "rivet", "clip", "spar",
    "spring", "shock", "anti_roll", "sway", "arm", "link", "bump_stop", "tie_rod",
    "fairing", "stringer", "hydraulic", "fuel_line", "wiring", "harness",
    "cable", "hose", "pipe", "line",
)
BOX_MIN_CROSS_DIM_M = 0.08
MERGE_TOL_M = 0.05
REACTION_BALANCE_LIMIT_PCT = 2.0
STRESS_SCREEN_FACTOR = 1.0
ROAD_BUMP_M = 0.02
BICYCLE_BUMP_M = 0.01
CHECK_NAMES = (
    "model_valid",
    "solved_all_cases",
    "reaction_balance",
    "finite_results",
    "stress_screen",
)

STRUCTURAL_LINE_SUBSYSTEMS = {
    # Car: body tubes and suspension subframe tubes; suspension arms/springs/
    # shocks/links are omitted and wheels attach to strong primary nodes.
    "bicycle": {"frame", "wheels", "cockpit"},
    "car": {"body", "suspension", "wheels"},
    # Truck: chassis boxes plus wheel axle tubes; suspension/steering links and
    # landing gear are omitted from the global frame (rigid support idealization).
    "truck": {"chassis", "wheels"},
    "airliner": set(),
}
STRUCTURAL_BOX_SUBSYSTEMS = {
    "bicycle": {"frame"},
    "car": {"body"},
    "truck": {"chassis", "cab", "cargo"},
    "airliner": {"fuselage", "wing", "empennage", "propulsion"},
}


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
    unknown = sorted(set(payload) - {"assembly_spec"})
    if unknown:
        raise EnvelopeError(f"request.input has unknown fields: {', '.join(unknown)}")
    if "assembly_spec" not in payload:
        raise EnvelopeError("request.input.assembly_spec is required")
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


def _line_section(comp: dict[str, Any]) -> BeamSection:
    p = comp["parameters"]
    mat = _material(comp["material_id"])
    if comp["kind"] == "rod":
        r = float(p["diameter_m"]) / 2.0
        A = math.pi * r * r
        I = math.pi * r ** 4 / 4.0
        J = 2.0 * I
        cy = cz = rt = r
        desc = f"solid circular rod d={float(p['diameter_m']):.4g} m"
    else:
        ro = float(p["outer_diameter_m"]) / 2.0
        ri = ro - float(p["wall_thickness_m"])
        if ri <= 0:
            raise ModelError(f"{comp['id']}: tube wall thickness leaves no bore")
        A = math.pi * (ro * ro - ri * ri)
        I = math.pi * (ro ** 4 - ri ** 4) / 4.0
        J = 2.0 * I
        cy = cz = rt = ro
        desc = f"hollow circular tube OD={2 * ro:.4g} m, t={float(p['wall_thickness_m']):.4g} m"
    return BeamSection(A, I, I, J, cy, cz, rt, mat["E"], mat["G"], mat["yield"], comp["material_id"], 2 * cy, 2 * cz, desc)


def _rect_torsion_constant(b: float, h: float) -> float:
    short, long = (b, h) if b <= h else (h, b)
    ratio = short / long
    return (1.0 / 3.0 - 0.21 * ratio * (1.0 - ratio ** 4 / 12.0)) * long * short ** 3


def _box_section(comp: dict[str, Any], ey: list[float], ez: list[float]) -> BeamSection:
    p = comp["parameters"]
    size = [float(v) for v in p["size_m"]]
    b = 2.0 * 0.5 * sum(abs(ey[k]) * size[k] for k in range(3))
    h = 2.0 * 0.5 * sum(abs(ez[k]) * size[k] for k in range(3))
    b = max(b, 1e-4)
    h = max(h, 1e-4)
    mat = _material(comp["material_id"])
    A = b * h
    Iy = b * h ** 3 / 12.0
    Iz = h * b ** 3 / 12.0
    J = _rect_torsion_constant(b, h)
    return BeamSection(A, Iy, Iz, J, b / 2.0, h / 2.0, max(b, h) / 2.0, mat["E"], mat["G"], mat["yield"], comp["material_id"], b, h, f"solid rectangular box beam {b:.4g} x {h:.4g} m")


def _wing_section(comp: dict[str, Any]) -> BeamSection:
    p = comp["parameters"]
    mat = _material(comp["material_id"])
    span = float(p["semi_span_m"])
    cr, ct = float(p["root_chord_m"]), float(p["tip_chord_m"])
    chord = 0.5 * (cr + ct)
    h = max(float(p["thickness_ratio"]) * chord, 0.01)
    b = max(chord, 0.01)
    shell_volume = unit_volume_m3("wing", p)
    A = shell_volume / span
    if not (A > 0):
        raise ModelError(f"{comp['id']}: wing shell area is not positive")
    Iy = A * h * h / 4.0
    Iz = A * b * b / 4.0
    J = (b * h) ** 2 * A / (b + h) ** 2
    return BeamSection(A, Iy, Iz, J, b / 2.0, h / 2.0, max(b, h) / 2.0, mat["E"], mat["G"], mat["yield"], comp["material_id"], b, h, f"equivalent thin-walled wing box, mean chord {b:.3g} m, depth {h:.3g} m")


def _shell_section(comp: dict[str, Any]) -> BeamSection:
    p = comp["parameters"]
    mat = _material(comp["material_id"])
    length = float(p["length_m"])
    if comp["kind"] == "fuselage":
        w = 0.5 * (float(p["start_width_m"]) + float(p["end_width_m"]))
        h = 0.5 * (float(p["start_height_m"]) + float(p["end_height_m"]))
        t = float(p["wall_thickness_m"])
        label = "fuselage shell"
    else:
        w = h = 0.5 * (float(p["inlet_diameter_m"]) + float(p["outlet_diameter_m"]))
        t = float(p["wall_thickness_m"])
        label = "nacelle shell"
    w = max(w, 1e-3)
    h = max(h, 1e-3)
    volume = unit_volume_m3(comp["kind"], p)
    A = volume / length
    if not (A > 0):
        raise ModelError(f"{comp['id']}: shell area is not positive")
    Iy = A * (h / 2.0) ** 2 / 2.0
    Iz = A * (w / 2.0) ** 2 / 2.0
    Am = math.pi * w * h / 4.0
    perim = math.pi * math.sqrt(2.0 * (w * w + h * h))
    J = 4.0 * Am * Am * t / perim
    return BeamSection(A, Iy, Iz, J, w / 2.0, h / 2.0, max(w, h) / 2.0, mat["E"], mat["G"], mat["yield"], comp["material_id"], w, h, f"equivalent thin-walled elliptical {label}, mean width {w:.3g} m, mean height {h:.3g} m")


def _is_structural_box(comp: dict[str, Any]) -> bool:
    if comp["material_id"] in FRAGILE_BOX_MATERIALS:
        return False
    cid = str(comp["id"]).lower()
    if any(token in cid for token in NON_STRUCTURAL_BOX_IDS):
        return False
    dims = sorted((float(v) for v in comp["parameters"]["size_m"]), reverse=True)
    # Thin panels are poor Euler-Bernoulli beams (weak out-of-plane bending);
    # omit them from the global frame and lump their mass to strong members.
    # Closed sill-like body members with a deep cross-section are allowed.
    if dims[1] >= BOX_MIN_CROSS_DIM_M and dims[2] >= BOX_MIN_CROSS_DIM_M:
        return True
    return "sill" in cid and dims[1] >= BOX_MIN_CROSS_DIM_M


def _is_structural_line(comp: dict[str, Any]) -> bool:
    cid = str(comp["id"]).lower()
    return not any(token in cid for token in NON_STRUCTURAL_LINE_IDS)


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


def _build_model(spec: dict[str, Any]) -> dict[str, Any]:
    cls = spec["vehicle_class"]
    line_subs = STRUCTURAL_LINE_SUBSYSTEMS[cls]
    box_subs = STRUCTURAL_BOX_SUBSYSTEMS[cls]
    points: list[tuple[float, float, float]] = []
    raw_beams: list[dict[str, Any]] = []
    wheel_points: list[tuple[str, int, int]] = []  # component id, index, point index
    wing_chains: list[dict[str, Any]] = []

    def reg(p: tuple[float, float, float]) -> int:
        points.append((float(p[0]), float(p[1]), float(p[2])))
        return len(points) - 1

    def add_beam_idx(n1p: int, n2p: int, section: BeamSection, label: str,
                     ckey: tuple[str, int] | None, kind: str, subsystem: str, removable: bool) -> None:
        length = math.dist(points[n1p], points[n2p])
        if length <= 1e-9:
            return
        raw_beams.append({
            "n1p": n1p, "n2p": n2p, "section": section, "label": label,
            "ckey": ckey, "kind": kind, "subsystem": subsystem, "removable": removable,
            "length_m": length,
        })

    def add_beam(p1: tuple[float, float, float], p2: tuple[float, float, float], section: BeamSection, label: str,
                 ckey: tuple[str, int] | None, kind: str, subsystem: str, removable: bool) -> None:
        add_beam_idx(reg(p1), reg(p2), section, label, ckey, kind, subsystem, removable)

    # 1. Mandatory primary shell and lifting-surface members.
    for comp in spec["components"]:
        kind = comp["kind"]
        if kind not in ("wing", "fuselage", "nacelle"):
            continue
        # Only the airframe shell is a primary fuselage beam. Other fuselage-kind
        # parts such as engine spinners are engine accessories, not fuselage.
        if kind == "fuselage" and comp["subsystem"] != "fuselage":
            continue
        if kind == "wing" and comp["subsystem"] != "wing":
            continue
        if kind == "nacelle" and comp["subsystem"] != "propulsion":
            continue
        for idx in range(int(comp["pattern"]["count"])):
            ckey = (comp["id"], idx)
            base_label = f"{comp['id']}#{idx}" if comp["pattern"]["count"] > 1 else comp["id"]
            if kind == "wing":
                root, tip = _wing_endpoints(comp, idx)
                sec = _wing_section(comp)
                segs = 4
                station_ids = []
                station_ts = []
                for s in range(segs + 1):
                    t = s / segs
                    p = tuple(root[k] + t * (tip[k] - root[k]) for k in range(3))
                    station_ts.append(t)
                    station_ids.append(reg(p))
                for s in range(segs):
                    add_beam_idx(station_ids[s], station_ids[s + 1], sec, f"{base_label}:seg{s}", ckey, kind, comp["subsystem"], False)
                p = comp["parameters"]
                chord_r, chord_t = float(p["root_chord_m"]), float(p["tip_chord_m"])
                wing_chains.append({
                    "component_id": comp["id"], "index": idx, "subsystem": comp["subsystem"],
                    "stations": [(pidx, t, chord_r + (chord_t - chord_r) * t) for pidx, t in zip(station_ids, station_ts)],
                })
            elif kind == "fuselage":
                start, end = _shell_endpoints(comp, idx)
                sec = _shell_section(comp)
                mid = tuple((start[k] + end[k]) / 2.0 for k in range(3))
                add_beam(start, mid, sec, f"{base_label}:seg0", ckey, kind, comp["subsystem"], False)
                add_beam(mid, end, sec, f"{base_label}:seg1", ckey, kind, comp["subsystem"], False)
            else:
                start, end = _shell_endpoints(comp, idx)
                sec = _shell_section(comp)
                add_beam(start, end, sec, base_label, ckey, kind, comp["subsystem"], False)

    # 2. Wheel support points (one node per wheel instance; close centres merge later).
    for comp in spec["components"]:
        if comp["kind"] != "wheel":
            continue
        for idx in range(int(comp["pattern"]["count"])):
            center = _instance_center(comp, idx)
            wheel_points.append((comp["id"], idx, reg(center)))

    # 2b. Equivalent unibody beam for the car class. The car pack has no ladder
    # frame; its body is thin sheet and tubes, which are too flexible as beam
    # elements. Represent the global body-in-white by a closed-box beam derived
    # from the envelope, split at the axle stations, and document it as a
    # modelling assumption. This is not a pack component; its stress is reported.
    if cls == "car":
        env = spec["envelope_m"]
        L_env, W_env, H_env = float(env["length"]), float(env["width"]), float(env["height"])
        wheel_x = [_instance_center(comp, i)[0] for comp in spec["components"] if comp["kind"] == "wheel" for i in range(int(comp["pattern"]["count"]))]
        front_x, rear_x = (min(wheel_x), max(wheel_x)) if wheel_x else (0.2 * L_env, 0.8 * L_env)
        xs = sorted({0.08 * L_env, front_x, 0.5 * (front_x + rear_x), rear_x, 0.92 * L_env})
        b_body = 0.80 * W_env
        h_body = 0.30 * H_env
        t_body = 0.012
        mat = _material("aluminum_6061_t6")
        A_body = 2.0 * t_body * (b_body + h_body)
        Iy_body = b_body * t_body * h_body * h_body / 2.0 + h_body * t_body ** 3 / 6.0
        Iz_body = h_body * t_body * b_body * b_body / 2.0 + b_body * t_body ** 3 / 6.0
        J_body = 2.0 * b_body * b_body * h_body * h_body * t_body / (b_body + h_body)
        sec_body = BeamSection(A_body, Iy_body, Iz_body, J_body, b_body / 2.0, h_body / 2.0, max(b_body, h_body) / 2.0,
                               mat["E"], mat["G"], mat["yield"], "aluminum_6061_t6", b_body, h_body,
                               f"equivalent car unibody closed box {b_body:.3g} x {h_body:.3g} m, t={t_body:.3g} m (not a pack component)")
        z_body = 0.38 * H_env
        body_ids = [reg((x, 0.0, z_body)) for x in xs]
        for s in range(len(xs) - 1):
            add_beam_idx(body_ids[s], body_ids[s + 1], sec_body, f"equivalent:unibody:seg{s}", None, "equivalent_body", "body", False)

    # 3. Line members in structural subsystems, longest first.
    line_limit = LINE_BEAM_LIMITS[cls]
    line_candidates: list[tuple[float, float, str, int, dict[str, Any]]] = []
    for comp in spec["components"]:
        if comp["kind"] not in ("tube", "rod") or comp["subsystem"] not in line_subs:
            continue
        if not _is_structural_line(comp):
            continue
        length = _norm([comp["parameters"]["end_m"][k] - comp["parameters"]["start_m"][k] for k in range(3)])
        if length < MIN_LINE_LENGTH_M:
            continue
        try:
            sec_probe = _line_section(comp)
        except ModelError:
            continue
        score = length * math.sqrt(max(sec_probe.A, 0.0))
        for idx in range(int(comp["pattern"]["count"])):
            line_candidates.append((score, length, comp["id"], idx, comp))
    line_candidates.sort(key=lambda item: (-item[0], -item[1], item[2], item[3]))
    for _, length, cid, idx, comp in line_candidates[:line_limit]:
        start, end = _line_endpoints(comp, idx)
        try:
            sec = _line_section(comp)
        except ModelError:
            continue
        label = f"{cid}#{idx}" if comp["pattern"]["count"] > 1 else cid
        add_beam(start, end, sec, label, (cid, idx), comp["kind"], comp["subsystem"], True)

    # 4. Major box members in structural subsystems (one instance per selected type).
    box_candidates: list[tuple[float, str, dict[str, Any]]] = []
    for comp in spec["components"]:
        if comp["kind"] == "box" and comp["subsystem"] in box_subs and _is_structural_box(comp):
            box_candidates.append((_unit_mass(comp), comp["id"], comp))
    box_candidates.sort(key=lambda item: (-item[0], item[1]))
    for _, cid, comp in box_candidates[:MAX_BOX_BEAMS]:
        size = [float(v) for v in comp["parameters"]["size_m"]]
        axis = max(range(3), key=lambda k: size[k])
        center = list(_instance_center(comp, 0))
        p1 = list(center)
        p2 = list(center)
        p1[axis] -= size[axis] / 2.0
        p2[axis] += size[axis] / 2.0
        p1t, p2t = tuple(p1), tuple(p2)
        ex, ey, ez = _local_axes(p1t, p2t)  # type: ignore[arg-type]
        sec = _box_section(comp, ey, ez)
        add_beam(p1t, p2t, sec, comp["id"], (cid, 0), "box", comp["subsystem"], True)  # type: ignore[arg-type]

    # Cluster shared endpoints. All active points come from beams and wheel supports.
    active = sorted({p for b in raw_beams for p in (b["n1p"], b["n2p"])} | {w[2] for w in wheel_points})
    active_points = [points[i] for i in active]
    coords, active_map = _cluster_points(active_points, MERGE_TOL_M)
    point_to_node = {orig: active_map[pos] for pos, orig in enumerate(active)}
    if len(coords) > MAX_NODES:
        raise ModelError(f"reduced model has {len(coords)} nodes, above cap {MAX_NODES}")

    node_support = [False] * len(coords)
    for cid, idx, pidx in wheel_points:
        node_support[point_to_node[pidx]] = True
    support_nodes = sorted(i for i, flag in enumerate(node_support) if flag)

    mesh_beams: list[dict[str, Any]] = []
    for rb in raw_beams:
        n1, n2 = point_to_node.get(rb["n1p"]), point_to_node.get(rb["n2p"])
        if n1 is None or n2 is None or n1 == n2:
            continue
        mesh_beams.append({
            "n1": n1, "n2": n2, "section": rb["section"], "label": rb["label"],
            "ckey": rb["ckey"], "kind": rb["kind"], "subsystem": rb["subsystem"],
            "is_connector": False, "length_m": math.dist(coords[n1], coords[n2]),
        })
    component_beam_count = len(mesh_beams)

    # Component beam groups, used for mass lumping and wing stations.
    comp_nodes: dict[tuple[str, int], set[int]] = {}
    for b in mesh_beams:
        if b["ckey"] is not None:
            comp_nodes.setdefault(b["ckey"], set()).update((b["n1"], b["n2"]))

    # Node strength: largest component-beam area attached to each node. Used to
    # route wheel reactions and lumped masses to primary members instead of
    # thin brackets, bolts, or local trim parts.
    node_area = [0.0] * len(coords)
    for b in mesh_beams:
        area = b["section"].A
        node_area[b["n1"]] = max(node_area[b["n1"]], area)
        node_area[b["n2"]] = max(node_area[b["n2"]], area)

    # Connect disconnected parts with short rigid-link connector beams.
    uf = UnionFind(len(coords))
    for b in mesh_beams:
        uf.union(b["n1"], b["n2"])
    node_sections: list[list[BeamSection]] = [[] for _ in coords]
    for b in mesh_beams:
        node_sections[b["n1"]].append(b["section"])
        node_sections[b["n2"]].append(b["section"])
    all_sections = [b["section"] for b in mesh_beams]
    sorted_secs = sorted(all_sections, key=lambda s: (s.A, s.Iy, s.Iz))
    fallback = sorted_secs[len(sorted_secs) // 2] if sorted_secs else None
    connectors = 0

    def add_connector(i: int, j: int) -> None:
        nonlocal connectors
        d = math.dist(coords[i], coords[j])
        sec = _combine_sections(node_sections[i] + node_sections[j], fallback)
        mesh_beams.append({
            "n1": i, "n2": j, "section": sec, "label": f"connector:{i}-{j}",
            "ckey": None, "kind": "connector", "subsystem": "connector",
            "is_connector": True, "length_m": d,
        })
        node_sections[i].append(sec)
        node_sections[j].append(sec)
        uf.union(i, j)
        connectors += 1

    # First attach each pure wheel support node to a nearby strong member.
    for support in support_nodes:
        if node_area[support] > 0.0:
            continue
        candidates = [j for j in range(len(coords)) if node_area[j] > 0.0]
        if not candidates:
            candidates = [j for j in range(len(coords)) if j != support]
        if not candidates:
            raise ModelError("no structural node available for wheel support")
        target = min(candidates, key=lambda j: (math.dist(coords[support], coords[j]) / max(node_area[j], 1e-9) ** 0.25, j))
        if uf.find(support) != uf.find(target):
            add_connector(support, target)

    while True:
        roots = {uf.find(i) for i in range(len(coords))}
        if len(roots) <= 1:
            break
        best: tuple[float, int, int] | None = None
        for i in range(len(coords)):
            for j in range(i + 1, len(coords)):
                if uf.find(i) == uf.find(j):
                    continue
                d = math.dist(coords[i], coords[j])
                strength = (max(node_area[i], 1e-9) + max(node_area[j], 1e-9)) ** 0.25
                cost = d / strength
                cand = (cost, i, j)
                if best is None or cand < best:
                    best = cand
        if best is None:
            raise ModelError("cannot connect frame nodes")
        _, i, j = best
        add_connector(i, j)

    # Rebuild a final node count (connectors add no nodes).
    if connectors + component_beam_count == 0:
        raise ModelError("no beams were generated")
    if len(support_nodes) < 2:
        raise ModelError(f"reduced model has {len(support_nodes)} wheel support nodes; at least 2 are required")

    # Wing stations for lift/torsion loads.
    wing_stations: list[dict[str, Any]] = []
    for chain in wing_chains:
        if chain["subsystem"] != "wing":
            continue
        for pidx, t, chord in chain["stations"]:
            if pidx not in point_to_node:
                continue
            wing_stations.append({
                "node": point_to_node[pidx], "t": t, "chord_m": chord,
                "component_id": chain["component_id"], "index": chain["index"],
            })

    # Lumped masses from all expanded instances.
    totals = expected_totals(spec)
    node_mass = [0.0] * len(coords)
    wheel_lookup = {(cid, idx): point_to_node[pidx] for cid, idx, pidx in wheel_points}
    for comp in spec["components"]:
        unit_mass = _unit_mass(comp)
        for idx in range(int(comp["pattern"]["count"])):
            ckey = (comp["id"], idx)
            if comp["kind"] == "wheel" and ckey in wheel_lookup:
                node_mass[wheel_lookup[ckey]] += unit_mass
                continue
            nodes = comp_nodes.get(ckey)
            if nodes:
                share = unit_mass / len(nodes)
                for node in nodes:
                    node_mass[node] += share
                continue
            center = _instance_center(comp, idx)
            nearest = min(
                range(len(coords)),
                key=lambda n: (math.dist(center, coords[n]) / max(node_area[n], 1e-9) ** 0.25, n),
            )
            node_mass[nearest] += unit_mass
    lumped_mass = math.fsum(node_mass)
    bom_mass = float(totals["mass_kg"])
    mass_error = abs(lumped_mass - bom_mass) / max(abs(bom_mass), 1e-9)

    if support_nodes:
        node_coords = np.asarray(coords, dtype=float)
    else:
        node_coords = np.zeros((0, 3), dtype=float)

    return {
        "node_coords": node_coords,
        "node_mass": np.asarray(node_mass, dtype=float),
        "support_nodes": support_nodes,
        "beams": mesh_beams,
        "component_beam_count": component_beam_count,
        "connector_beam_count": connectors,
        "wing_stations": wing_stations,
        "totals": totals,
        "lumped_mass_kg": lumped_mass,
        "bom_mass_kg": bom_mass,
        "mass_relative_error": mass_error,
        "max_nodes": MAX_NODES,
        "max_line_beams": LINE_BEAM_LIMITS[cls],
        "max_box_beams": MAX_BOX_BEAMS,
        "merge_tol_m": MERGE_TOL_M,
        "selected_counts": {
            "wing_fuselage_nacelle_members": sum(1 for b in mesh_beams if b["kind"] in ("wing", "fuselage", "nacelle")),
            "line_members": sum(1 for b in mesh_beams if b["kind"] in ("tube", "rod")),
            "box_members": sum(1 for b in mesh_beams if b["kind"] == "box"),
            "equivalent_body_members": sum(1 for b in mesh_beams if b["kind"] == "equivalent_body"),
            "connector_links": connectors,
        },
    }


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
) -> dict[str, Any]:
    """Solve one linear static case with prescribed DOF values (zero default)."""
    assert np is not None
    fixed_idx = np.array(sorted(fixed), dtype=int)
    free_mask = np.ones(ndof, dtype=bool)
    free_mask[fixed_idx] = False
    free_idx = np.flatnonzero(free_mask)
    u = np.zeros(ndof, dtype=float)
    for dof, value in fixed.items():
        u[int(dof)] = float(value)
    Kff = K[np.ix_(free_idx, free_idx)]
    Kfc = K[np.ix_(free_idx, fixed_idx)]
    rhs = F[free_idx] - Kfc @ u[fixed_idx]
    try:
        u_f = np.linalg.solve(Kff, rhs) if len(free_idx) else np.zeros(0, dtype=float)
    except np.linalg.LinAlgError as exc:
        raise ModelError(f"singular stiffness matrix: {exc}") from exc
    if not np.all(np.isfinite(u_f)):
        raise ModelError("non-finite displacement solution")
    u[free_idx] = u_f
    residual = K @ u - F
    residual_rel = float(np.linalg.norm(residual[free_idx]) / max(float(np.linalg.norm(rhs)), 1e-12))
    reactions = np.zeros(ndof, dtype=float)
    reactions[fixed_idx] = residual[fixed_idx]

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
        if elem["is_connector"]:
            continue
        if vm > max_vm:
            max_vm = vm
            max_element = elem["label"]
        max_normal = max(max_normal, normal)
        max_tau = max(max_tau, tau)
        if vm > 0:
            sf = sec.yield_pa / vm
            min_sf = sf if min_sf is None else min(min_sf, sf)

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
        "reaction_balance_error_pct": reaction_error_pct,
        "reaction_force_sum_n": [float(v) for v in R_sum],
        "applied_force_sum_n": [float(v) for v in F_sum],
        "residual_relative": residual_rel,
        "displacements_m": disp,  # internal only; removed before writing JSON
    }


# ---------------------------------------------------------------------------
# Load cases


def _base_fixed(model: dict[str, Any]) -> dict[int, float]:
    fixed: dict[int, float] = {}
    for node in model["support_nodes"]:
        for local in (0, 1, 2, 3):  # UX, UY, UZ, RX (anti-roll restraint)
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
            out[node, 4] += -lift * eccentricity  # moment about global Y
    return out.reshape(-1)


def build_load_cases(spec: dict[str, Any], model: dict[str, Any]) -> list[dict[str, Any]]:
    assert np is not None
    cls = spec["vehicle_class"]
    base = _base_fixed(model)
    cases: list[dict[str, Any]] = []
    if cls != "airliner":
        cases.append({
            "name": "vertical_1g", "description": "1g vertical gravity on all lumped masses; wheel nodes restrained in UX/UY/UZ/RX.",
            "fixed": dict(base), "F": _gravity_force(model, 1.0),
        })
        cases.append({
            "name": "vertical_2g", "description": "2g vertical gravity on all lumped masses; same supports.",
            "fixed": dict(base), "F": _gravity_force(model, 2.0),
        })
        cases.append({
            "name": "lateral_1g", "description": "1g vertical gravity plus 1g lateral (+Y) inertial load on all lumped masses; same supports.",
            "fixed": dict(base), "F": _add_lateral(model, _gravity_force(model, 1.0), 1.0),
        })
        bump_fixed = dict(base)
        front = min(model["support_nodes"], key=lambda node: (float(model["node_coords"][node][0]), float(model["node_coords"][node][1]), node))
        bump_m = BICYCLE_BUMP_M if cls == "bicycle" else ROAD_BUMP_M
        bump_fixed[6 * front + 2] = bump_m
        cases.append({
            "name": "one_wheel_bump", "description": f"1g gravity plus prescribed +{bump_m:.3f} m vertical bump at the front-left support node {front} (torsion case).",
            "fixed": bump_fixed, "F": _gravity_force(model, 1.0),
        })
    else:
        cases.append({
            "name": "ground_1g", "description": "1g vertical gravity on all lumped masses; landing-gear wheel nodes restrained in UX/UY/UZ/RX.",
            "fixed": dict(base), "F": _gravity_force(model, 1.0),
        })
        cases.append({
            "name": "ground_2g", "description": "2g vertical gravity on all lumped masses; same landing-gear supports.",
            "fixed": dict(base), "F": _gravity_force(model, 2.0),
        })
        cases.append({
            "name": "lateral_1g", "description": "1g vertical gravity plus 1g lateral (+Y) inertial load on all lumped masses; same supports.",
            "fixed": dict(base), "F": _add_lateral(model, _gravity_force(model, 1.0), 1.0),
        })
        F_lift = _gravity_force(model, 1.0)
        cases.append({
            "name": "wing_lift_1g", "description": "1g gravity on all lumped masses plus 1g total-weight lift distributed to non-root wing stations by local chord; lift is offset by 25% local chord to apply wing torsion about the spanwise axis.",
            "fixed": dict(base), "F": _add_wing_lift(model, F_lift, 1.0, True),
        })
    for c in cases:
        if not np.all(np.isfinite(c["F"])):
            raise ModelError(f"load case {c['name']} contains non-finite loads")
    return cases


# ---------------------------------------------------------------------------
# Full evaluation


LIMITS = [
    "Reduced-order global frame screening only, not detailed shell/solid FEA, not a certification model, and not a design-allowable analysis.",
    "Nodes and beam sections come from a deterministic reduced selection of pack components (capped) with equivalent sections; local details, joints, contacts, panels, and stress concentrations are not modelled.",
    "Lumped masses use the pack's analytic component mass estimates multiplied by G0. Payload/cabin mass is already part of the pack total; no extra payload factor is added.",
    "Connector beams are numerical rigid links added only to connect otherwise disjoint members; they are excluded from stress screening but carry load in the model.",
    "Stress screening compares maximum combined axial+bending normal stress and torsional shear (von Mises) against nominal material yield with a coarse factor of 1.0; it ignores shear from transverse forces, buckling, fatigue, and interactions.",
    "Supports fix wheel-node UX, UY, UZ, and RX (anti-roll restraint); this is a statically indeterminate conservative idealization of tyre/ground contact.",
    "Airliner wing lift is an equivalent chord-weighted distribution with a 25%-chord torsional offset; it is not an aeroelastic load or a certified flight-envelope case.",
    "Thin body panels, suspension/steering links, landing-gear struts, and wing/empennage spars are omitted as beam members; wheel supports attach to strong primary nodes (rigid suspension/gear idealization). For the car only, an equivalent closed-box unibody beam derived from the envelope is added and included in stress screening.",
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


def evaluate_vehicle(spec: dict[str, Any]) -> dict[str, Any]:
    assert np is not None
    totals = expected_totals(spec)
    try:
        model = _build_model(deep_copy(spec))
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
        ndof = 6 * node_count
        for case in cases:
            try:
                result = solve_static_case(K, cache, ndof, case["fixed"], case["F"])
            except (ModelError, np.linalg.LinAlgError) as exc:
                errors.append(f"{case['name']}: {exc}")
                finite_ok = False
                reaction_ok = False
                stress_ok = False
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
            if not is_finite or not residual_ok:
                errors.append(f"{case['name']}: non-finite result or linear-solve residual above 1e-6")
            if not case_stress_ok and is_finite:
                errors.append(f"{case['name']}: coarse stress screen below factor {STRESS_SCREEN_FACTOR} (min yield SF {sf})")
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
                "reaction_balance_error_pct": _clean(result["reaction_balance_error_pct"]),
                "reaction_force_sum_n": [_clean(v) for v in result["reaction_force_sum_n"]],
                "applied_force_sum_n": [_clean(v) for v in result["applied_force_sum_n"]],
                "solver": {
                    "method": "3D Euler-Bernoulli frame, dense direct solve",
                    "dof_count": ndof,
                    "free_dof_count": ndof - len(case["fixed"]),
                    "residual_relative": _clean(result["residual_relative"]),
                },
            })
        checks["solved_all_cases"] = bool(cases and solved == len(cases) and all(c.get("solver", {}).get("residual_relative", 1.0) <= 1e-6 for c in load_cases_out))
        checks["reaction_balance"] = bool(cases and solved == len(cases) and reaction_ok)
        checks["finite_results"] = bool(cases and solved == len(cases) and finite_ok)
        checks["stress_screen"] = bool(cases and solved == len(cases) and stress_ok)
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
        "selected_counts": model["selected_counts"],
        "total_mass_kg": _clean(model["lumped_mass_kg"]),
        "bom_mass_kg": _clean(model["bom_mass_kg"]),
        "mass_relative_error": _clean(model["mass_relative_error"]),
        "boundary_conditions": "All wheel support nodes: UX=UY=UZ=0 and RX=0 (rotation about global X is restrained); one-wheel-bump cases prescribe UZ at one support.",
        "material_assumptions": "Nominal pack material E, G and yield from spec_contract.MATERIALS; no design allowables or factors beyond the documented screening factor.",
        "gravity_m_s2": G0,
        "stress_screen_factor": STRESS_SCREEN_FACTOR,
        "stress_metric": "maximum combined axial + biaxial bending normal stress and torsional shear, compared as von Mises; transverse shear ignored",
        "method": "Reduced-order 3-D Euler-Bernoulli frame model built from selected pack beams and lumped component masses; dense direct static solve.",
        "node_selection": {
            "mandatory": "all airframe wing, fuselage and propulsion nacelle shell members in their own subsystems (wing split into 4 segments, fuselage into 2); engine accessories are non-primary; one support node per wheel instance",
            "line_members": f"top {LINE_BEAM_LIMITS[spec['vehicle_class']]} tube/rod instances in structural subsystems by length*sqrt(area), length >= {MIN_LINE_LENGTH_M} m; excludes fastener-like ids, suspension/steering links, and thin spars/landing-gear struts (primary beams already represent the wing/fuselage box and gear supports are rigid)",
            "box_members": f"top {MAX_BOX_BEAMS} unit-mass ductile box types in structural subsystems, first instance each; excludes glass/foam/rubber, trim/fastener-like ids, and thin panels with a cross-section dimension below {BOX_MIN_CROSS_DIM_M} m",
            "wheel_and_mass_routing": "wheel support nodes and unbounded component masses attach to strong nearby nodes by distance / area^0.25; selected member mass is split over its beam nodes",
            "car_equivalent_body": "the car class adds a 5-station equivalent closed-box unibody beam derived from the envelope (0.8*width x 0.3*height, 12 mm aluminum wall, z=0.38*height); it is not a pack component and its stress is screened",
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
        record = evaluate_vehicle(deep_copy(spec))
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
