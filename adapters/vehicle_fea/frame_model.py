#!/usr/bin/env python3
"""Geometry-derived reduced frame model builder for the vehicle_fea adapter.

Structural members are selected and their sections are computed from the
actual STEP solids (when ``source_step`` is supplied by the controller) plus
the AssemblySpec material/kind mapping. No component-id tokens or subsystem
whitelists are used to classify members.

When no STEP file is supplied (standalone adapter requests and unit tests), the
same geometry rules run on primitive dimensions derived from the spec. The
summary records which geometry source was used; the adapter does not pass a
spec-primitive-only model (source_step is required for a passing artifact).
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any

MAX_COMPONENT_BEAMS = 160
MIN_MEMBER_LENGTH_M = 0.15
STRUCTURAL_MIN_E_PA = 20.0e9
STRUCTURAL_MIN_YIELD_PA = 100.0e6
SHELL_KINDS = ("wing", "fuselage", "nacelle")
BEAM_KINDS = ("tube", "rod", "wing", "fuselage", "nacelle", "box")
MIN_ASPECT = {"tube": 3.0, "rod": 3.0, "box": 2.0, "wing": 1.5, "fuselage": 1.5, "nacelle": 1.5}
MIN_CROSS_DIM_M = {"tube": 0.012, "rod": 0.012, "box": 0.02, "wing": 0.01, "fuselage": 0.01, "nacelle": 0.01}
MAX_BEAM_SPLIT = {"wing": 4, "fuselage": 2, "nacelle": 1}
MIN_TUBE_ASPECT = 5.5
MIN_TUBE_FILL = 0.12
MIN_BOX_MATERIAL_DENSITY_KG_M3 = 2000.0
TIRE_GEOMETRY_STIFFNESS_SCALE = 0.001
MIN_LOAD_PATH_GROUP_SIZE = 2


def _moving_component_ids(spec: dict[str, Any]) -> set[str]:
    """Components moved by an explicit joint plus all their descendants."""
    moved = {
        str(joint.get("component_id"))
        for joint in spec.get("joints", [])
        if joint.get("type") != "fixed"
    }
    changed = True
    while changed:
        changed = False
        for comp in spec["components"]:
            if comp.get("parent") in moved and comp["id"] not in moved:
                moved.add(comp["id"])
                changed = True
    return moved


def _point_segment_distance(p: tuple[float, float, float], a: tuple[float, float, float],
                           b: tuple[float, float, float], dims: int = 3) -> float:
    ab = [b[k] - a[k] for k in range(dims)]
    ap = [p[k] - a[k] for k in range(dims)]
    den = sum(value * value for value in ab)
    t = 0.0 if den <= 1e-18 else max(0.0, min(1.0, sum(ap[k] * ab[k] for k in range(dims)) / den))
    q = [a[k] + t * ab[k] for k in range(dims)]
    return math.sqrt(sum((p[k] - q[k]) ** 2 for k in range(dims)))


def _candidate_distance(a: dict[str, Any], b: dict[str, Any], dims: int = 3) -> float:
    return min(
        _point_segment_distance(a["p1"], b["p1"], b["p2"], dims),
        _point_segment_distance(a["p2"], b["p1"], b["p2"], dims),
        _point_segment_distance(b["p1"], a["p1"], a["p2"], dims),
        _point_segment_distance(b["p2"], a["p1"], a["p2"], dims),
    )


def _is_horizontal(cand: dict[str, Any]) -> bool:
    return abs(cand["p1"][2] - cand["p2"][2]) < 0.3 * max(cand["L"], 1e-9)


def _load_path_groups(candidates: list[dict[str, Any]], tolerance_m: float) -> list[list[dict[str, Any]]]:
    """Connected clusters of secondary members using endpoint-to-segment reach."""
    n = len(candidates)
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    for i in range(n):
        for j in range(i + 1, n):
            dims = 2 if _is_horizontal(candidates[i]) and _is_horizontal(candidates[j]) else 3
            if _candidate_distance(candidates[i], candidates[j], dims) <= tolerance_m:
                union(i, j)
    groups: dict[int, list[dict[str, Any]]] = {}
    for i, cand in enumerate(candidates):
        groups.setdefault(find(i), []).append(cand)
    return list(groups.values())


def select_structural_candidates(
    spec: dict[str, Any], candidates: list[dict[str, Any]], diag_m: float
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Apply mechanism, geometry, material and load-path rules to candidates.

    No component-id tokens or subsystem whitelists are used. Primary lifting /
    shell surfaces (wing, fuselage, nacelle) define the frame when present.
    Otherwise moving joint subtrees and solid rods are treated as mechanisms,
    thin-walled cans and low-density composite panels are treated as
    non-structural attachments, and remaining members must frame into a
    connected load-path group with at least two members.
    """
    from spec_contract import MATERIALS

    moved = _moving_component_ids(spec)
    kept = [cand for cand in candidates if cand["cid"] not in moved]
    dropped_moving = len(candidates) - len(kept)
    shells = [cand for cand in kept if cand["kind"] in SHELL_KINDS]
    details: dict[str, Any] = {
        "moving_mechanism_removed": dropped_moving,
        "shell_dominant": bool(shells),
        "rod_removed": 0,
        "thin_can_removed": 0,
        "composite_panel_removed": 0,
        "isolated_member_removed": 0,
        "load_path_tolerance_m": 0.0,
        "load_path_groups": 0,
    }
    if shells:
        details["kept"] = len(shells)
        return shells, details
    secondary: list[dict[str, Any]] = []
    for cand in kept:
        if cand["kind"] == "rod":
            details["rod_removed"] += 1
            continue
        cross_area = cand["b"] * cand["h"]
        fill = cand["section"].A / cross_area if cross_area > 0.0 else 0.0
        aspect = cand["L"] / max(cand["b"], cand["h"], 1e-9)
        if cand["kind"] == "tube" and (aspect < MIN_TUBE_ASPECT or fill < MIN_TUBE_FILL):
            details["thin_can_removed"] += 1
            continue
        if cand["kind"] == "box":
            density = float(MATERIALS[cand["comp"]["material_id"]]["density_kg_m3"])
            if density < MIN_BOX_MATERIAL_DENSITY_KG_M3:
                details["composite_panel_removed"] += 1
                continue
        secondary.append(cand)
    tolerance = max(0.02 * diag_m, 0.05)
    groups = _load_path_groups(secondary, tolerance)
    selected = [
        cand for group in groups if len(group) >= MIN_LOAD_PATH_GROUP_SIZE for cand in group
    ]
    details["isolated_member_removed"] = len(secondary) - len(selected)
    details["load_path_tolerance_m"] = round(tolerance, 6)
    details["load_path_groups"] = sum(1 for group in groups if len(group) >= MIN_LOAD_PATH_GROUP_SIZE)
    details["kept"] = len(selected)
    return selected, details


def tire_vertical_stiffness_n_per_m(comp: dict[str, Any]) -> float:
    """Screening vertical tire stiffness from wheel geometry and rubber material."""
    from spec_contract import MATERIALS

    p = comp["parameters"]
    mat = MATERIALS[comp["material_id"]]
    D = float(p.get("outer_diameter_m", 0.0))
    width = float(p.get("width_m", 0.0))
    t = float(p.get("tire_thickness_m", 0.0))
    if not (D > 0.0 and width > 0.0 and t > 0.0):
        return 0.0
    # Thin-ring radial compliance screening relation: k = scale * E * contact
    # area / sidewall thickness, where contact area ~ pi*D*width. The 0.001
    # scale is a documented screening idealization of ring/contact compliance.
    return float(mat["elastic_modulus_pa"]) * math.pi * D * width / t * TIRE_GEOMETRY_STIFFNESS_SCALE


def _dot(a: list[float], b: list[float]) -> float:
    return sum(float(a[k]) * float(b[k]) for k in range(3))


def _sub(a: tuple[float, float, float], b: tuple[float, float, float]) -> list[float]:
    return [a[k] - b[k] for k in range(3)]


def _pattern(comp: dict[str, Any]) -> dict[str, Any]:
    return comp.get("pattern") or {"count": 1, "offset_m": [0.0, 0.0, 0.0]}


def _expand(spec: dict[str, Any]) -> list[tuple[dict[str, Any], int]]:
    out = []
    for comp in spec["components"]:
        for idx in range(int(_pattern(comp)["count"])):
            out.append((comp, idx))
    return out


def _step_geometry(spec: dict[str, Any], source_step: str, expanded: list[tuple[dict[str, Any], int]]) -> list[dict[str, Any]]:
    """Re-import the copied STEP and measure every solid in contract order."""
    try:
        import cadquery as cq
        from OCP.BRepBndLib import BRepBndLib
        from OCP.Bnd import Bnd_OBB
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"STEP geometry requires CadQuery/OCP: {exc}") from exc
    if not isinstance(source_step, str) or not source_step or Path(source_step).name != source_step:
        raise ValueError("source_step must be a plain file name in the job directory")
    path = Path(source_step)
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"source_step is missing or not a regular file: {source_step}")
    try:
        shape = cq.importers.importStep(str(path.resolve()))
        solids = shape.solids().vals()
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"cannot re-import STEP {source_step}: {exc}") from exc
    if len(solids) != len(expanded):
        raise ValueError(f"STEP solid count {len(solids)} does not match spec instances {len(expanded)}")
    from spec_contract import unit_volume_m3

    records: list[dict[str, Any]] = []
    for i, ((comp, idx), solid) in enumerate(zip(expanded, solids)):
        try:
            obb = Bnd_OBB()
            BRepBndLib.AddOBB_s(solid.wrapped, obb, True, False)
            c = obb.Center()
            axes = [
                [obb.XDirection().X(), obb.XDirection().Y(), obb.XDirection().Z()],
                [obb.YDirection().X(), obb.YDirection().Y(), obb.YDirection().Z()],
                [obb.ZDirection().X(), obb.ZDirection().Y(), obb.ZDirection().Z()],
            ]
            half = [obb.XHSize() * 1e-3, obb.YHSize() * 1e-3, obb.ZHSize() * 1e-3]
            center = [c.X() * 1e-3, c.Y() * 1e-3, c.Z() * 1e-3]
            volume = float(solid.Volume()) * 1e-9
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"cannot measure STEP solid {i} ({comp['id']}#{idx}): {exc}") from exc
        order = sorted(range(3), key=lambda k: (-half[k], k))
        axes = [axes[k] for k in order]
        half = [half[k] for k in order]
        if not (all(math.isfinite(v) for v in center + half + [volume]) and volume > 0.0 and half[0] > 0.0):
            raise ValueError(f"invalid STEP geometry for {comp['id']}#{idx}")
        expected = unit_volume_m3(comp["kind"], comp["parameters"])
        if expected <= 0.0 or abs(volume - expected) / expected > 0.005:
            raise ValueError(
                f"STEP solid {comp['id']}#{idx} volume {volume:.9g} m^3 does not match analytic {expected:.9g} m^3"
            )
        records.append({
            "center": center,
            "axes": axes,
            "half": half,
            "volume_m3": volume,
            "source": "step",
        })
    return records


def _primitive_geometry(spec: dict[str, Any], ad: Any, expanded: list[tuple[dict[str, Any], int]]) -> list[dict[str, Any]]:
    """Spec-primitive fallback geometry used only when no STEP file is supplied."""
    from spec_contract import unit_volume_m3

    def axes_from(p1: tuple[float, ...], p2: tuple[float, ...]) -> tuple[list[float], list[list[float]], float]:
        ex, ey, ez = ad._local_axes(p1, p2)
        length = math.dist(p1, p2)
        return ex, [ey, ez], length

    records = []
    for comp, idx in expanded:
        kind = comp["kind"]
        p = comp["parameters"]
        pos = comp.get("position_m", [0.0, 0.0, 0.0])
        pat = _pattern(comp)
        off = [float(pat["offset_m"][k]) * idx for k in range(3)]
        offset = [pos[k] + off[k] for k in range(3)]
        if kind in ("tube", "rod"):
            # Raw test specs may omit the normalized pattern default.
            patched = dict(comp)
            patched["pattern"] = pat
            start, end = ad._line_endpoints(patched, idx)
            ex, cross_axes, length = axes_from(start, end)
            center = [(start[k] + end[k]) / 2.0 for k in range(3)]
            od = float(p["outer_diameter_m"] if kind == "tube" else p["diameter_m"])
            rec = {
                "center": center,
                "axes": [ex] + cross_axes,
                "half": [length / 2.0, od / 2.0, od / 2.0],
                "volume_m3": unit_volume_m3(kind, p),
                "source": "spec_primitives",
            }
        elif kind == "box":
            size = [float(v) for v in p["size_m"]]
            order = sorted(range(3), key=lambda k: (-size[k], k))
            axes = []
            for k in order:
                v = [0.0, 0.0, 0.0]
                v[k] = 1.0
                axes.append(v)
            rec = {
                "center": offset,
                "axes": axes,
                "half": [size[k] / 2.0 for k in order],
                "volume_m3": unit_volume_m3(kind, p),
                "source": "spec_primitives",
            }
        elif kind == "wing":
            patched = dict(comp)
            patched["pattern"] = pat
            root, tip = ad._wing_endpoints(patched, idx)
            ex, cross_axes, length = axes_from(root, tip)
            center = [(root[k] + tip[k]) / 2.0 for k in range(3)]
            chord = 0.5 * (float(p["root_chord_m"]) + float(p["tip_chord_m"]))
            depth = max(float(p["thickness_ratio"]) * chord, 0.01)
            rec = {
                "center": center,
                "axes": [ex] + cross_axes,
                "half": [length / 2.0, chord / 2.0, depth / 2.0],
                "volume_m3": unit_volume_m3(kind, p),
                "source": "spec_primitives",
            }
        elif kind in ("fuselage", "nacelle"):
            patched = dict(comp)
            patched["pattern"] = pat
            start, end = ad._shell_endpoints(patched, idx)
            ex, cross_axes, length = axes_from(start, end)
            center = [(start[k] + end[k]) / 2.0 for k in range(3)]
            if kind == "fuselage":
                width = 0.5 * (float(p["start_width_m"]) + float(p["end_width_m"]))
                height = 0.5 * (float(p["start_height_m"]) + float(p["end_height_m"]))
            else:
                width = height = 0.5 * (float(p["inlet_diameter_m"]) + float(p["outlet_diameter_m"]))
            rec = {
                "center": center,
                "axes": [ex] + cross_axes,
                "half": [length / 2.0, width / 2.0, height / 2.0],
                "volume_m3": unit_volume_m3(kind, p),
                "source": "spec_primitives",
            }
        else:
            patched = dict(comp)
            patched["pattern"] = pat
            rec = {
                "center": ad._instance_center(patched, idx),
                "axes": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                "half": [0.0, 0.0, 0.0],
                "volume_m3": unit_volume_m3(kind, p),
                "source": "spec_primitives",
            }
        records.append(rec)
    return records


def _rect_torsion_constant(b: float, h: float) -> float:
    short, long = (b, h) if b <= h else (h, b)
    ratio = short / long
    return (1.0 / 3.0 - 0.21 * ratio * (1.0 - ratio ** 4 / 12.0)) * long * short ** 3


def _section_from_geometry(ad: Any, comp: dict[str, Any], rec: dict[str, Any], b: float, h: float, A: float) -> Any:
    from spec_contract import MATERIALS

    kind = comp["kind"]
    mat_raw = MATERIALS[comp["material_id"]]
    nu = mat_raw["poisson_ratio"]
    E = mat_raw["elastic_modulus_pa"]
    G = E / (2.0 * (1.0 + nu))
    yield_pa = mat_raw["yield_strength_pa"]
    if kind in ("tube", "rod"):
        ro = max(b, h) / 2.0
        if ro <= 0.0:
            raise ValueError(f"{comp['id']}: non-positive tube outer radius")
        outer = math.pi * ro * ro
        if A >= outer * 0.999:
            I = math.pi * ro ** 4 / 4.0
        else:
            ri = math.sqrt(max(ro * ro - A / math.pi, 0.0))
            I = math.pi * (ro ** 4 - ri ** 4) / 4.0
        Iy = Iz = I
        J = 2.0 * I
        cy = cz = rt = ro
        desc = f"STEP-measured circular section A={A:.4g} m^2, OD={2 * ro:.4g} m"
    elif kind == "wing":
        depth = max(min(b, h), 0.01) if min(b, h) > 0 else max(h, 0.01)
        chord = max(max(b, h), 0.01)
        Iy = A * depth * depth / 4.0
        Iz = A * chord * chord / 4.0
        J = (chord * depth) ** 2 * A / (chord + depth) ** 2
        cy, cz, rt = chord / 2.0, depth / 2.0, max(chord, depth) / 2.0
        b, h = chord, depth
        desc = f"STEP-measured equivalent thin-walled lifting surface, mean chord {chord:.3g} m, depth {depth:.3g} m"
    elif kind in ("fuselage", "nacelle"):
        width = max(b, 1e-3)
        height = max(h, 1e-3)
        Iy = A * height * height / 8.0
        Iz = A * width * width / 8.0
        area_encl = math.pi * width * height / 4.0
        perim = math.pi * math.sqrt(2.0 * (width * width + height * height))
        wall = max(A / max(perim, 1e-9), 1e-6)
        J = 4.0 * area_encl * area_encl * wall / perim
        cy, cz, rt = width / 2.0, height / 2.0, max(width, height) / 2.0
        b, h = width, height
        desc = f"STEP-measured equivalent thin-walled shell, mean width {width:.3g} m, mean height {height:.3g} m"
    else:
        width = max(b, 1e-4)
        depth = max(h, 1e-4)
        fill = min(max(A / (width * depth), 0.0), 1.0)
        Iy = width * depth ** 3 / 12.0 * fill
        Iz = depth * width ** 3 / 12.0 * fill
        J = _rect_torsion_constant(width, depth) * fill
        cy, cz, rt = width / 2.0, depth / 2.0, max(width, depth) / 2.0
        b, h = width, depth
        desc = f"STEP-measured equivalent rectangular beam {width:.4g} x {depth:.4g} m, fill {fill:.3g}"
    if not (A > 0.0 and Iy > 0.0 and Iz > 0.0 and J > 0.0 and all(math.isfinite(v) for v in (A, Iy, Iz, J))):
        raise ValueError(f"{comp['id']}: invalid section from geometry")
    return ad.BeamSection(A, Iy, Iz, J, cy, cz, rt, E, G, yield_pa, comp["material_id"], b, h, desc)


def _beam_candidate(ad: Any, comp: dict[str, Any], idx: int, rec: dict[str, Any], geom_source: str,
                    min_length: float, min_cross: float) -> dict[str, Any] | None:
    from spec_contract import MATERIALS

    kind = comp["kind"]
    if kind not in BEAM_KINDS:
        return None
    mat = MATERIALS[comp["material_id"]]
    if mat["elastic_modulus_pa"] < STRUCTURAL_MIN_E_PA or mat["yield_strength_pa"] < STRUCTURAL_MIN_YIELD_PA:
        return None
    center = rec["center"]
    axes = rec["axes"]
    half = rec["half"]
    L = 2.0 * half[0]
    threshold_length = max(MIN_MEMBER_LENGTH_M, min_length)
    if L < threshold_length or not math.isfinite(L):
        return None
    long_axis = axes[0]
    p1 = tuple(center[k] - long_axis[k] * half[0] for k in range(3))
    p2 = tuple(center[k] + long_axis[k] * half[0] for k in range(3))
    ex, ey, ez = ad._local_axes(p1, p2)
    # Project the two cross-section OBB axes onto the solver's local y/z axes.
    b = 2.0 * sum(abs(_dot(ey, axes[k])) * half[k] for k in (1, 2))
    h = 2.0 * sum(abs(_dot(ez, axes[k])) * half[k] for k in (1, 2))
    b = max(b, 0.0)
    h = max(h, 0.0)
    if b <= 0.0 or h <= 0.0:
        return None
    aspect = L / max(b, h)
    cross_threshold = max(MIN_CROSS_DIM_M[kind], min_cross)
    min_aspect = 4.0 if kind == "box" else MIN_ASPECT[kind]
    if aspect < min_aspect or min(b, h) < cross_threshold:
        return None
    A = rec["volume_m3"] / L
    if not (A > 0.0 and math.isfinite(A)):
        return None
    try:
        sec = _section_from_geometry(ad, comp, rec, b, h, A)
    except ValueError:
        return None
    score = sec.E * max(sec.Iy, sec.Iz) / max(L, 0.1) ** 2
    return {
        "comp": comp, "idx": idx, "p1": p1, "p2": p2, "section": sec,
        "L": L, "b": b, "h": h, "score": score, "kind": kind,
        "cid": comp["id"], "subsystem": comp["subsystem"],
        "geometry_source": geom_source,
    }


def _clustered_count(points: list[tuple[float, float, float]], tol: float) -> int:
    centers: list[tuple[float, float, float]] = []
    for p in points:
        hit = False
        for c in centers:
            if math.dist(p, c) <= tol:
                hit = True
                break
        if not hit:
            centers.append(p)
    return len(centers)


def build_model(ad: Any, spec: dict[str, Any], source_step: str | None = None) -> dict[str, Any]:
    expanded = _expand(spec)
    if source_step:
        try:
            geometry = _step_geometry(spec, source_step, expanded)
            geom_source = "step"
        except ValueError as exc:
            raise ad.ModelError(str(exc)) from exc
    else:
        geometry = _primitive_geometry(spec, ad, expanded)
        geom_source = "spec_primitives"

    env = spec["envelope_m"]
    diag = math.sqrt(sum(float(env[k]) ** 2 for k in ("length", "width", "height")))
    min_length = 0.06 * diag
    min_cross = max(0.02, 0.012 * float(env["height"]))
    wheel_zones: list[tuple[list[float], float]] = []
    for (comp, idx), rec in zip(expanded, geometry):
        if comp["kind"] == "wheel" and comp["material_id"] == "rubber_tire":
            # Rubber-tired wheel solids act as ground supports; engine fans are
            # wheel-kind geometry but not ground supports. The largest half-extent
            # is the wheel radius. Members inside the attachment zone are treated
            # as support/suspension compliance, not primary frame members.
            wheel_zones.append((list(rec["center"]), float(rec["half"][0])))
    candidates: list[dict[str, Any]] = []
    for (comp, idx), rec in zip(expanded, geometry):
        cand = _beam_candidate(ad, comp, idx, rec, geom_source, min_length, min_cross)
        if cand is None:
            continue
        if any(math.dist(pt, center) <= 0.95 * radius for center, radius in wheel_zones for pt in (cand["p1"], cand["p2"])):
            continue
        candidates.append(cand)
    raw_candidate_count = len(candidates)
    candidates, selection_details = select_structural_candidates(spec, candidates, diag)
    # Secondary small-section members: keep only members with a meaningful share
    # of the largest section area in their own geometric family. This removes
    # thin pipes, harnesses and brackets without using names or subsystems.
    family_max: dict[str, float] = {}
    for cand in candidates:
        family_max[cand["kind"]] = max(family_max.get(cand["kind"], 0.0), cand["section"].A)
    filtered: list[dict[str, Any]] = []
    for cand in candidates:
        kind = cand["kind"]
        if kind in ("tube", "rod"):
            share = 0.25
        elif kind == "box":
            share = 0.15
        else:
            share = 0.0
        if cand["section"].A + 1e-15 < share * family_max[kind]:
            continue
        filtered.append(cand)
    selection_details["family_area_removed"] = len(candidates) - len(filtered)
    candidates = filtered
    # Deterministic geometric ranking: global bending stiffness of the member.
    candidates.sort(key=lambda c: (-c["score"], -c["L"], c["cid"], c["idx"]))

    # Select beams greedily under a node budget. Endpoints closer than the
    # merge tolerance share a cluster, so count clusters incrementally.
    max_nodes = ad.MAX_NODES
    selected: list[dict[str, Any]] = []
    cluster_centers: list[tuple[float, float, float]] = []
    beam_budget = min(MAX_COMPONENT_BEAMS, max(20, 2 * max_nodes))
    node_budget = max(8, max_nodes - 24)

    def clusters_for(point: tuple[float, float, float]) -> int:
        return 0 if any(math.dist(point, c) <= ad.MERGE_TOL_M for c in cluster_centers) else 1

    for cand in candidates:
        if len(selected) >= beam_budget:
            break
        segs = MAX_BEAM_SPLIT.get(cand["kind"], 1)
        # Nodes added by splitting in-place along the member plus two endpoints.
        new_points = [cand["p1"], cand["p2"]]
        for s in range(1, segs):
            t = s / segs
            new_points.append(tuple(cand["p1"][k] + t * (cand["p2"][k] - cand["p1"][k]) for k in range(3)))
        tentative_centers = list(cluster_centers)
        added = 0
        for pt in new_points:
            if any(math.dist(pt, c) <= ad.MERGE_TOL_M for c in tentative_centers):
                continue
            tentative_centers.append(pt)
            added += 1
        if len(cluster_centers) + added > node_budget:
            continue
        cluster_centers = tentative_centers
        selected.append(cand)
    if not selected:
        raise ad.ModelError("no beam-like structural solids were found in the geometry")

    # Identify primary lifting surfaces by span, not by name or subsystem.
    wing_spans = [c["L"] for c in selected if c["kind"] == "wing"]
    max_wing_span = max(wing_spans) if wing_spans else 0.0

    points: list[tuple[float, float, float]] = []
    raw_beams: list[dict[str, Any]] = []
    wheel_points: list[tuple[str, int, int]] = []
    wing_chains: list[dict[str, Any]] = []

    def reg(p: tuple[float, float, float]) -> int:
        points.append((float(p[0]), float(p[1]), float(p[2])))
        return len(points) - 1

    def add_beam_idx(n1p: int, n2p: int, section: Any, label: str,
                     ckey: tuple[str, int], kind: str, subsystem: str) -> None:
        length = math.dist(points[n1p], points[n2p])
        if length <= 1e-9:
            return
        raw_beams.append({
            "n1p": n1p, "n2p": n2p, "section": section, "label": label,
            "ckey": ckey, "kind": kind, "subsystem": subsystem, "removable": False,
            "length_m": length,
        })

    for cand in selected:
        comp = cand["comp"]
        idx = cand["idx"]
        kind = cand["kind"]
        ckey = (comp["id"], idx)
        base = f"{comp['id']}#{idx}" if _pattern(comp)["count"] > 1 else comp["id"]
        segs = MAX_BEAM_SPLIT.get(kind, 1)
        station_ids = []
        for s in range(segs + 1):
            t = s / segs
            station_ids.append(reg(tuple(cand["p1"][k] + t * (cand["p2"][k] - cand["p1"][k]) for k in range(3))))
        for s in range(segs):
            label = f"{base}:seg{s}" if segs > 1 else base
            add_beam_idx(station_ids[s], station_ids[s + 1], cand["section"], label, ckey, kind, comp["subsystem"])
        if kind == "wing" and max_wing_span > 0.0 and cand["L"] >= 0.5 * max_wing_span:
            p = comp["parameters"]
            if "root_chord_m" in p and "tip_chord_m" in p:
                chord_r, chord_t = float(p["root_chord_m"]), float(p["tip_chord_m"])
            else:
                mean_chord = max(cand["b"], cand["h"])
                chord_r, chord_t = 1.25 * mean_chord, 0.75 * mean_chord
            axis = [cand["p2"][k] - cand["p1"][k] for k in range(3)]
            axis_norm = math.sqrt(sum(value * value for value in axis))
            axis = [value / max(axis_norm, 1e-15) for value in axis]
            wing_chains.append({
                "component_id": comp["id"], "index": idx, "subsystem": comp["subsystem"],
                "span_m": cand["L"], "axis": axis,
                "stations": [(pidx, s / segs, chord_r + (chord_t - chord_r) * (s / segs)) for s, pidx in enumerate(station_ids)],
            })

    # Car class: thin body panels cannot be represented as Euler-Bernoulli
    # beams. Add a documented equivalent closed-box body beam whose overall
    # width/height are measured from the STEP solid extent and whose stations
    # are the measured wheel-axle positions. It carries no lumped mass because
    # all component masses already sum to the BOM; it is included in stress
    # screening like the legacy model.
    if spec["vehicle_class"] == "car":
        xs_all: list[float] = []
        ys_all: list[float] = []
        zs_all: list[float] = []
        for rec in geometry:
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    for sz in (-1.0, 1.0):
                        pt = list(rec["center"])
                        for a, h in zip(rec["axes"], rec["half"]):
                            pt[0] += sx * a[0] * h
                            pt[1] += sy * a[1] * h
                            pt[2] += sz * a[2] * h
                        xs_all.append(pt[0]); ys_all.append(pt[1]); zs_all.append(pt[2])
        width = max(ys_all) - min(ys_all)
        height = max(zs_all) - min(zs_all)
        z_mid = 0.5 * (min(zs_all) + max(zs_all))
        wheel_x = [rec["center"][0] for (comp, _), rec in zip(expanded, geometry) if comp["kind"] == "wheel"]
        front_x, rear_x = (min(wheel_x), max(wheel_x)) if wheel_x else (0.2 * (max(xs_all) - min(xs_all)), 0.8 * (max(xs_all) - min(xs_all)))
        x_min, x_max = min(xs_all), max(xs_all)
        xs = sorted({x_min + 0.08 * (x_max - x_min), front_x, 0.5 * (front_x + rear_x), rear_x, x_max - 0.08 * (x_max - x_min)})
        b_body = 0.80 * width
        h_body = 0.30 * height
        t_body = 0.012
        from spec_contract import MATERIALS
        mat = MATERIALS["aluminum_6061_t6"]
        E = mat["elastic_modulus_pa"]
        G = E / (2.0 * (1.0 + mat["poisson_ratio"]))
        A_body = 2.0 * t_body * (b_body + h_body)
        Iy_body = b_body * t_body * h_body * h_body / 2.0 + h_body * t_body ** 3 / 6.0
        Iz_body = h_body * t_body * b_body * b_body / 2.0 + b_body * t_body ** 3 / 6.0
        J_body = 2.0 * b_body * b_body * h_body * h_body * t_body / (b_body + h_body)
        sec_body = ad.BeamSection(A_body, Iy_body, Iz_body, J_body, b_body / 2.0, h_body / 2.0, max(b_body, h_body) / 2.0,
                                  E, G, mat["yield_strength_pa"], "aluminum_6061_t6", b_body, h_body,
                                  f"equivalent closed-box car body from STEP extent {b_body:.3g} x {h_body:.3g} m, t={t_body:.3g} m (not a pack component)")
        body_ids = [reg((x, 0.0, z_mid)) for x in xs]
        for s in range(len(xs) - 1):
            add_beam_idx(body_ids[s], body_ids[s + 1], sec_body, f"equivalent:body:seg{s}", ("__equivalent_body__", 0), "equivalent_body", "equivalent")

    # Wheel support points from measured solid centers (or spec fallback).
    # Only rubber-tired wheels are ground supports; wheel-kind fans are lumped mass.
    support_wheel_comp: dict[tuple[str, int], dict[str, Any]] = {}
    for (comp, idx), rec in zip(expanded, geometry):
        if comp["kind"] != "wheel" or comp["material_id"] != "rubber_tire":
            continue
        wheel_points.append((comp["id"], idx, reg(tuple(rec["center"]))))
        support_wheel_comp[(comp["id"], idx)] = comp

    # Cluster shared endpoints. All active points come from beams and wheel supports.
    active = sorted({p for b in raw_beams for p in (b["n1p"], b["n2p"])} | {w[2] for w in wheel_points})
    active_points = [points[i] for i in active]
    coords, active_map = ad._cluster_points(active_points, ad.MERGE_TOL_M)
    point_to_node = {orig: active_map[pos] for pos, orig in enumerate(active)}
    if len(coords) > max_nodes:
        raise ad.ModelError(f"reduced model has {len(coords)} nodes, above cap {max_nodes}")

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

    comp_nodes: dict[tuple[str, int], set[int]] = {}
    for b in mesh_beams:
        if b["ckey"] is not None:
            comp_nodes.setdefault(b["ckey"], set()).update((b["n1"], b["n2"]))

    node_area = [0.0] * len(coords)
    for b in mesh_beams:
        # Node strength = geometric member rank L*sqrt(A), so long primary
        # members (rails, wings, fuselage, pillars) attract supports and masses
        # ahead of short deep boxes or thin shafts.
        strength = b["length_m"] * math.sqrt(max(b["section"].A, 0.0))
        node_area[b["n1"]] = max(node_area[b["n1"]], strength)
        node_area[b["n2"]] = max(node_area[b["n2"]], strength)

    uf = ad.UnionFind(len(coords))
    for b in mesh_beams:
        uf.union(b["n1"], b["n2"])
    node_sections: list[list[Any]] = [[] for _ in coords]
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
        sec = ad._combine_sections(node_sections[i] + node_sections[j], fallback)
        mesh_beams.append({
            "n1": i, "n2": j, "section": sec, "label": f"connector:{i}-{j}",
            "ckey": None, "kind": "connector", "subsystem": "connector",
            "is_connector": True, "length_m": d,
        })
        node_sections[i].append(sec)
        node_sections[j].append(sec)
        uf.union(i, j)
        connectors += 1

    for support in support_nodes:
        if node_area[support] > 0.0:
            continue
        cand_nodes = [j for j in range(len(coords)) if node_area[j] > 0.0]
        if not cand_nodes:
            cand_nodes = [j for j in range(len(coords)) if j != support]
        if not cand_nodes:
            raise ad.ModelError("no structural node available for wheel support")
        target = min(cand_nodes, key=lambda j: (math.dist(coords[support], coords[j]) / max(node_area[j], 1e-9), j))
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
                strength = max(node_area[i], 1e-9) + max(node_area[j], 1e-9)
                cost = d / strength
                c = (cost, i, j)
                if best is None or c < best:
                    best = c
        if best is None:
            raise ad.ModelError("cannot connect frame nodes")
        _, i, j = best
        add_connector(i, j)

    if connectors + component_beam_count == 0:
        raise ad.ModelError("no beams were generated")
    if len(support_nodes) < 2:
        raise ad.ModelError(f"reduced model has {len(support_nodes)} wheel support nodes; at least 2 are required")

    wing_stations: list[dict[str, Any]] = []
    for chain in wing_chains:
        for pidx, t, chord in chain["stations"]:
            if pidx not in point_to_node:
                continue
            wing_stations.append({
                "node": point_to_node[pidx], "t": t, "chord_m": chord,
                "axis": chain["axis"],
                "component_id": chain["component_id"], "index": chain["index"],
            })

    # Per-node vertical support stiffness from wheel/tire geometry and material.
    support_springs: dict[int, float] = {}
    for cid, idx, pidx in wheel_points:
        node = point_to_node[pidx]
        comp = support_wheel_comp[(cid, idx)]
        stiffness = tire_vertical_stiffness_n_per_m(comp)
        if stiffness > 0.0:
            support_springs[node] = support_springs.get(node, 0.0) + stiffness
        else:
            support_springs.setdefault(node, 0.0)

    from spec_contract import expected_totals

    totals = expected_totals(spec)
    node_mass = [0.0] * len(coords)
    wheel_lookup = {(cid, idx): point_to_node[pidx] for cid, idx, pidx in wheel_points}
    for (comp, idx), rec in zip(expanded, geometry):
        unit_mass = ad._unit_mass(comp)
        ckey = (comp["id"], idx)
        if ckey in wheel_lookup:
            node_mass[wheel_lookup[ckey]] += unit_mass
            continue
        nodes = comp_nodes.get(ckey)
        if nodes:
            share = unit_mass / len(nodes)
            for node in nodes:
                node_mass[node] += share
            continue
        center = rec["center"]
        nearest = min(
            range(len(coords)),
            key=lambda n: (math.dist(center, coords[n]) / max(node_area[n], 1e-9), n),
        )
        node_mass[nearest] += unit_mass
    lumped_mass = math.fsum(node_mass)
    bom_mass = float(totals["mass_kg"])
    mass_error = abs(lumped_mass - bom_mass) / max(abs(bom_mass), 1e-9)

    if support_nodes:
        node_coords = ad.np.asarray(coords, dtype=float)
    else:
        node_coords = ad.np.zeros((0, 3), dtype=float)

    selected_counts = {
        "wing_fuselage_nacelle_members": sum(1 for b in mesh_beams if b["kind"] in SHELL_KINDS),
        "line_members": sum(1 for b in mesh_beams if b["kind"] in ("tube", "rod")),
        "box_members": sum(1 for b in mesh_beams if b["kind"] == "box"),
        "equivalent_body_members": sum(1 for b in mesh_beams if b["kind"] == "equivalent_body"),
        "connector_links": connectors,
    }
    return {
        "node_coords": node_coords,
        "node_mass": ad.np.asarray(node_mass, dtype=float),
        "support_nodes": support_nodes,
        "support_springs": support_springs,
        "beams": mesh_beams,
        "component_beam_count": component_beam_count,
        "connector_beam_count": connectors,
        "wing_stations": wing_stations,
        "totals": totals,
        "lumped_mass_kg": lumped_mass,
        "bom_mass_kg": bom_mass,
        "mass_relative_error": mass_error,
        "max_nodes": max_nodes,
        "max_component_beams": beam_budget,
        "merge_tol_m": ad.MERGE_TOL_M,
        "geometry_source": geom_source,
        "candidate_count": raw_candidate_count,
        "selected_component_count": len(selected),
        "selected_counts": selected_counts,
        "selection": selection_details,
    }
