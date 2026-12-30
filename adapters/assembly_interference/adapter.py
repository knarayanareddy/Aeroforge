#!/usr/bin/env python3
"""Independent part-to-part interference and contact check for an assembly STEP.

Reads ``assembly.step`` from --out and the AssemblySpec from the request. It
never imports ``assembly_build`` and never reads build metadata or the BOM.
The contract is ``docs/ASSEMBLY_INTERFERENCE.md`` and the phase 2 contract
conventions in ``docs/ASSEMBLY_PHASE2.md``.

Method (deterministic, fail closed):
1. Map imported solids to spec instances in compound/spec order by volume
   (0.5% relative tolerance), the same assumption as ``assembly_integrity``.
2. AABB + OBB prefilter, then a VTK triangle-collision prefilter on a
   tessellated copy. Unflagged pairs are still tested for containment with an
   exact OCC solid classifier.
3. Every flagged pair is confirmed with an exact OCC boolean common volume.
   Touching pairs (common volume <= 1e-9 m^3 and exact OCC distance <= 1e-6 m)
   are reported separately from interference.

Set ``LOOP_INTERFERENCE_STRICT=1`` to run exact OCC distance on every OBB
candidate that the tessellated prefilter did not flag. That mode is exact for
all candidates, but it is very slow on large packs (see README).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import multiprocessing
import os
from pathlib import Path
import sys
from typing import Any

from spec_contract import (
    SpecError,
    deep_copy,
    expected_totals,
    unit_volume_m3,
    validate_spec,
)

ADAPTER = "assembly_interference"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
INTERFERENCE_SCHEMA = "loop.assembly-interference.v1"
INTERFERENCE_FILE = "assembly-interference.json"

VOLUME_REL_TOL = 0.005
INTERFERENCE_VOLUME_TOL_M3 = 1e-9
TOUCH_DISTANCE_TOL_M = 1e-6
MAPPING_VERTEX_TOL = 1e-7
TESSELLATION_TOL_MM = 0.5
ANGULAR_TOLERANCE_RAD = 0.3
MAX_REPORTED_PAIRS = 10_000
# Concept assemblies place parts with small assembly gaps. A jointed child is
# required to sit within this exact solid distance of its resolved joint parent
# component (all pattern instances unless parent_index is explicit). A detached
# child fails the required-mate check even if an unrelated same-subsystem part
# is nearby.
MATE_CONNECT_TOL_M = 0.15
CHECK_NAMES = (
    "mapped_solids",
    "no_interference",
    "prefilter_complete",
    "contacts_classified",
    "required_mates_present",
)
PREFILTER_SUMMARY = {
    "method": "aabb_obb_vtk_triangle_collision_plus_occ_containment",
    "spatial_index": "sweep_and_prune_x_with_obb_and_triangle_prefilters",
    "tessellation_tolerance_mm": TESSELLATION_TOL_MM,
    "angular_tolerance_rad": ANGULAR_TOLERANCE_RAD,
    "note": "Flagged pairs use exact OCC boolean common volume. Touching uses exact OCC minimum distance. Unflagged pairs use exact OCC containment; strict mode adds exact distance for every unflagged OBB candidate. Exact pair results are cached by unordered solid index pair.",
}


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


class EngineUnavailable(RuntimeError):
    """CadQuery/OCP/VTK/NumPy cannot be loaded."""


class PairCheckError(RuntimeError):
    """An exact OCC operation failed for one candidate pair."""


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
    try:
        import cadquery as cq
        import numpy as np
        import vtk
    except Exception as exc:  # noqa: BLE001 - keep the failure explicit
        raise EngineUnavailable(
            f"cannot import cadquery/vtk/numpy: {type(exc).__name__}: {exc}"
        ) from exc
    return {
        "name": "cadquery+ocp+vtk",
        "version": (
            f"cadquery {getattr(cq, '__version__', 'unknown')}, "
            f"vtk {vtk.vtkVersion.GetVTKVersion()}, numpy {np.__version__}"
        ),
    }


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


def _strict_enabled() -> bool:
    value = os.environ.get("LOOP_INTERFERENCE_STRICT", "").strip().lower()
    return value in {"1", "true", "yes", "on"}


def expanded_instances(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Expand component types in spec order with pattern counts."""
    instances: list[dict[str, Any]] = []
    for comp in spec["components"]:
        unit_volume = unit_volume_m3(comp["kind"], comp["parameters"])
        for index in range(int(comp["pattern"]["count"])):
            instances.append(
                {
                    "id": comp["id"],
                    "index": index,
                    "subsystem": comp["subsystem"],
                    "kind": comp["kind"],
                    "volume_m3": unit_volume,
                }
            )
    return instances


def _empty_record(spec: dict[str, Any], instances: list[dict[str, Any]]) -> dict[str, Any]:
    strict = _strict_enabled()
    return {
        "schema": INTERFERENCE_SCHEMA,
        "passed": False,
        "checks": {name: False for name in CHECK_NAMES},
        "summary": {
            "solid_count": 0,
            "mapped_count": 0,
            "instance_count": len(instances),
            "aabb_candidate_pairs": 0,
            "obb_candidate_pairs": 0,
            "pair_count_tested": 0,
            "mesh_flagged_pairs": 0,
            "exact_boolean_pairs": 0,
            "distance_checked_pairs": 0,
            "clearance_checked_pairs": 0,
            "interference_pairs": 0,
            "total_overlap_volume_m3": 0.0,
            "max_overlap_fraction": 0.0,
            "touching_pairs": 0,
            "minimum_clearance_m": None,
            "clearance_note": "Minimum clearance is measured only for non-touching pairs that get an exact OCC distance check: strict mode checks every unflagged OBB candidate; default mode checks zero-volume flagged pairs. Full pairwise clearance is not computed.",
            "full_exact_scan": strict,
            "tessellation_triangles": 0,
            "intended_contact_pairs": 0,
            "unexpected_contact_pairs": 0,
            "required_mate_count": 0,
            "missing_required_mates": 0,
            "mate_connect_tol_m": MATE_CONNECT_TOL_M,
            "exact_cache_hits": 0,
            "prefilter": dict(PREFILTER_SUMMARY),
        },
        "pairs": [],
        "touching_pairs": [],
        "intended_mates": [],
        "unexpected_contacts": [],
        "required_mates": [],
        "missing_required_mates": [],
        "warnings": [],
        "by_component_pair": [],
        "truncated": False,
        "pairs_truncated": False,
        "touching_truncated": False,
        "errors": [],
    }


# ---------------------------------------------------------------------------
# Exact OCC helpers (also used in forked worker processes)
# ---------------------------------------------------------------------------

_WORKER_SOLIDS: list[Any] | None = None
_WORKER_FIRST_VERTICES: list[tuple[float, float, float]] | None = None
_WORKER_PAIR_CACHE: dict[tuple[int, int, int], dict[str, Any]] = {}
_PROCESS_PAIR_CACHE: dict[tuple[int, int, int], dict[str, Any]] = {}


def _shape_volume_m3(shape: Any) -> float:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, props)
    volume = float(props.Mass()) * 1e-9
    if not math.isfinite(volume) or volume < 0.0:
        raise PairCheckError(f"non-finite or negative volume {volume!r}")
    return volume


def _common_volume_m3(solid_a: Any, solid_b: Any) -> float:
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common

    op = BRepAlgoAPI_Common(solid_a.wrapped, solid_b.wrapped)
    op.SetUseOBB(True)
    op.SetNonDestructive(True)
    op.SetToFillHistory(False)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise PairCheckError("OCC boolean common did not finish")
    shape = cq.Shape.cast(op.Shape())
    if shape is None or shape.wrapped.IsNull():
        return 0.0
    solids = shape.Solids()
    if not solids:
        return 0.0
    return math.fsum(_shape_volume_m3(item) for item in solids)


def _distance_m(solid_a: Any, solid_b: Any) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    calc = BRepExtrema_DistShapeShape(solid_a.wrapped, solid_b.wrapped)
    calc.Perform()
    if not calc.IsDone():
        raise PairCheckError("OCC minimum-distance calculation did not finish")
    value = float(calc.Value()) * 1e-3
    if not math.isfinite(value):
        raise PairCheckError("OCC minimum distance is not finite")
    return max(0.0, value)


def _classify_vertex(vertex: tuple[float, float, float], solid: Any) -> int:
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt

    classifier = BRepClass3d_SolidClassifier(
        solid.wrapped, gp_Pnt(vertex[0], vertex[1], vertex[2]), MAPPING_VERTEX_TOL
    )
    return classifier.State()


def _in_or_on(state: Any) -> bool:
    from OCP.TopAbs import TopAbs_IN, TopAbs_ON

    return state in (TopAbs_IN, TopAbs_ON)


def _exact_pair(task: tuple[int, int, int]) -> dict[str, Any]:
    """Classify one OBB candidate pair.

    mode 1: tessellated prefilter flagged contact (always exact boolean first)
    mode 0: unflagged, fast mode (exact containment classifier; distance only if
            a vertex is inside or on the other solid)
    mode 2: unflagged, strict mode (exact distance for every pair)
    """
    i, j, mode = task
    cache_key = (min(i, j), max(i, j), mode)
    cache = _WORKER_PAIR_CACHE if _WORKER_SOLIDS is not None else _PROCESS_PAIR_CACHE
    cached = cache.get(cache_key)
    if cached is not None:
        copy = dict(cached)
        copy["cache_hit"] = True
        return copy
    result: dict[str, Any] = {
        "i": i,
        "j": j,
        "relation": "separated",
        "overlap_volume_m3": 0.0,
        "distance_m": None,
        "used_boolean": False,
        "used_distance": False,
        "cache_hit": False,
        "error": None,
    }
    try:
        assert _WORKER_SOLIDS is not None and _WORKER_FIRST_VERTICES is not None
        solid_a = _WORKER_SOLIDS[i]
        solid_b = _WORKER_SOLIDS[j]
        if mode == 1:
            result["used_boolean"] = True
            overlap = _common_volume_m3(solid_a, solid_b)
            if overlap > INTERFERENCE_VOLUME_TOL_M3:
                result["overlap_volume_m3"] = overlap
                result["relation"] = "interference"
                cache[cache_key] = dict(result)
                return result
            result["used_distance"] = True
            distance = _distance_m(solid_a, solid_b)
            result["distance_m"] = distance
            result["relation"] = "touching" if distance <= TOUCH_DISTANCE_TOL_M else "separated"
            cache[cache_key] = dict(result)
            return result

        vertex_a = _WORKER_FIRST_VERTICES[i]
        vertex_b = _WORKER_FIRST_VERTICES[j]
        a_in_b = _in_or_on(_classify_vertex(vertex_a, solid_b))
        b_in_a = _in_or_on(_classify_vertex(vertex_b, solid_a))
        if mode == 0:
            if not (a_in_b or b_in_a):
                cache[cache_key] = dict(result)
                return result
            result["used_boolean"] = True
            overlap = _common_volume_m3(solid_a, solid_b)
            if overlap > INTERFERENCE_VOLUME_TOL_M3:
                result["overlap_volume_m3"] = overlap
                result["relation"] = "interference"
                cache[cache_key] = dict(result)
                return result
            result["used_distance"] = True
            distance = _distance_m(solid_a, solid_b)
            result["distance_m"] = distance
            result["relation"] = "touching" if distance <= TOUCH_DISTANCE_TOL_M else "separated"
            cache[cache_key] = dict(result)
            return result

        # mode 2: strict mode, exact distance first, then containment.
        result["used_distance"] = True
        distance = _distance_m(solid_a, solid_b)
        result["distance_m"] = distance
        if distance <= TOUCH_DISTANCE_TOL_M:
            result["used_boolean"] = True
            overlap = _common_volume_m3(solid_a, solid_b)
            if overlap > INTERFERENCE_VOLUME_TOL_M3:
                result["overlap_volume_m3"] = overlap
                result["relation"] = "interference"
            else:
                result["relation"] = "touching"
            cache[cache_key] = dict(result)
            return result
        if a_in_b or b_in_a:
            result["used_boolean"] = True
            overlap = _common_volume_m3(solid_a, solid_b)
            if overlap > INTERFERENCE_VOLUME_TOL_M3:
                result["overlap_volume_m3"] = overlap
                result["relation"] = "interference"
                cache[cache_key] = dict(result)
                return result
        result["relation"] = "separated"
        cache[cache_key] = dict(result)
        return result
    except Exception as exc:  # noqa: BLE001 - reported as a failed pair check
        result["error"] = f"{type(exc).__name__}: {exc}"
        return result


def _run_exact_tasks(
    tasks: list[tuple[int, int, int]],
    solids: list[Any],
    first_vertices: list[tuple[float, float, float]],
) -> list[dict[str, Any]]:
    global _WORKER_SOLIDS, _WORKER_FIRST_VERTICES
    global _WORKER_PAIR_CACHE, _PROCESS_PAIR_CACHE
    _WORKER_SOLIDS = solids
    _WORKER_FIRST_VERTICES = first_vertices
    _WORKER_PAIR_CACHE = {}
    try:
        workers_env = int(os.environ.get("LOOP_INTERFERENCE_WORKERS", "0") or 0)
    except ValueError:
        workers_env = 0
    default_workers = min(4, os.cpu_count() or 1)
    workers = workers_env if workers_env > 0 else default_workers
    workers = max(1, min(workers, os.cpu_count() or 1))
    if len(tasks) < 8 or workers == 1:
        # In-process tasks share the cache; repeats never re-run OCC.
        return [_exact_pair(task) for task in tasks]
    try:
        context = multiprocessing.get_context("fork")
    except ValueError:
        return [_exact_pair(task) for task in tasks]
    # Give each worker its own cached slice; results are returned in task order.
    with context.Pool(processes=workers) as pool:
        results = pool.map(_exact_pair, tasks, chunksize=8)
    _WORKER_SOLIDS = None
    _WORKER_FIRST_VERTICES = None
    _WORKER_PAIR_CACHE = {}
    return results


# ---------------------------------------------------------------------------
# Main check
# ---------------------------------------------------------------------------


def _aabb(solid: Any) -> tuple[list[float], list[float]]:
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib

    box = Bnd_Box()
    BRepBndLib.Add_s(solid.wrapped, box, False)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    return [xmin * 1e-3, ymin * 1e-3, zmin * 1e-3], [xmax * 1e-3, ymax * 1e-3, zmax * 1e-3]


def _pair_record(
    i: int,
    j: int,
    instances: list[dict[str, Any]],
    aabb_lo: list[list[float]],
    aabb_hi: list[list[float]],
) -> dict[str, Any]:
    lo_i, hi_i = aabb_lo[i], aabb_hi[i]
    lo_j, hi_j = aabb_lo[j], aabb_hi[j]
    overlap = [
        max(0.0, min(hi_i[axis], hi_j[axis]) - max(lo_i[axis], lo_j[axis]))
        for axis in range(3)
    ]
    return {
        "solid_a": i,
        "solid_b": j,
        "component_a": instances[i]["id"],
        "instance_a": instances[i]["index"],
        "component_b": instances[j]["id"],
        "instance_b": instances[j]["index"],
        "subsystem_a": instances[i]["subsystem"],
        "subsystem_b": instances[j]["subsystem"],
        "kind_a": instances[i]["kind"],
        "kind_b": instances[j]["kind"],
        "aabb_overlap_m": [_clean(value) for value in overlap],
    }


def _sweep_aabb_pairs(lo_arr: Any, hi_arr: Any) -> list[tuple[int, int]]:
    """Return all inclusive AABB-overlap pairs via sweep-and-prune on X.

    The output is sorted and identical to the brute-force O(n^2) pair list.
    """
    n = len(lo_arr)
    order = sorted(range(n), key=lambda i: (float(lo_arr[i, 0]), i))
    active: list[int] = []
    pairs: list[tuple[int, int]] = []
    for i in order:
        xmin = float(lo_arr[i, 0])
        active = [j for j in active if float(hi_arr[j, 0]) >= xmin]
        for j in active:
            if (
                lo_arr[i, 1] <= hi_arr[j, 1]
                and lo_arr[j, 1] <= hi_arr[i, 1]
                and lo_arr[i, 2] <= hi_arr[j, 2]
                and lo_arr[j, 2] <= hi_arr[i, 2]
            ):
                pairs.append((min(i, j), max(i, j)))
        active.append(i)
    pairs.sort()
    return pairs


def _joint_links(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Resolve explicit joints to solid instance indices using spec defaults."""
    comps = {comp["id"]: comp for comp in spec["components"]}
    solid_index: dict[tuple[str, int], int] = {}
    order = 0
    for comp in spec["components"]:
        count = int(comp["pattern"]["count"])
        for index in range(count):
            solid_index[(comp["id"], index)] = order
            order += 1
    links: list[dict[str, Any]] = []
    for joint in spec.get("joints", []):
        child_id = joint["component_id"]
        parent_id = joint.get("parent_id") or comps[child_id].get("parent")
        if parent_id is None or parent_id not in comps:
            continue
        child_index = int(joint.get("component_index", 0))
        parent_count = int(comps[parent_id]["pattern"]["count"])
        parent_index = int(joint.get("parent_index", child_index % parent_count))
        child_solid = solid_index.get((child_id, child_index))
        parent_solid = solid_index.get((parent_id, parent_index))
        if child_solid is None or parent_solid is None:
            continue
        parent_candidates = (
            [int(joint["parent_index"])]
            if joint.get("parent_index") is not None
            else list(range(parent_count))
        )
        links.append({
            "joint_id": joint["id"],
            "joint_type": joint["type"],
            "child_component": child_id,
            "child_index": child_index,
            "child_solid": child_solid,
            "parent_component": parent_id,
            "parent_index": parent_index,
            "parent_index_explicit": joint.get("parent_index") is not None,
            "parent_candidates": parent_candidates,
            "parent_solid": parent_solid,
        })
    return links


def _aabb_gap(lo_arr: Any, hi_arr: Any, i: int, j: int) -> float:
    dx = max(0.0, float(lo_arr[i, 0] - hi_arr[j, 0]), float(lo_arr[j, 0] - hi_arr[i, 0]))
    dy = max(0.0, float(lo_arr[i, 1] - hi_arr[j, 1]), float(lo_arr[j, 1] - hi_arr[i, 1]))
    dz = max(0.0, float(lo_arr[i, 2] - hi_arr[j, 2]), float(lo_arr[j, 2] - hi_arr[i, 2]))
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _classify_contact(
    instances: list[dict[str, Any]],
    joint_pairs: set[tuple[int, int]],
    parent_links: set[tuple[int, int]],
    i: int,
    j: int,
) -> tuple[str, str]:
    """Return (classification, mate_type) for one touching pair.

    Only declared kinematic or hierarchy relations make a touch an intended
    mate. Same-subsystem membership and part-name tokens are not relations; a
    touch between unrelated siblings is flagged as an unexpected contact.
    """
    key = (min(i, j), max(i, j))
    if key in joint_pairs:
        return "intended_mate", "joint_mate"
    if key in parent_links:
        return "intended_mate", "hierarchy_mate"
    return "unexpected_contact", "unexpected_contact"


def check_interference(spec: dict[str, Any], step_path: Path) -> dict[str, Any]:
    """Re-import STEP and return the complete loop.assembly-interference.v1 record."""
    global _PROCESS_PAIR_CACHE
    _PROCESS_PAIR_CACHE = {}
    instances = expanded_instances(spec)
    record = _empty_record(spec, instances)
    checks = record["checks"]
    summary = record["summary"]
    errors: list[str] = record["errors"]
    strict = bool(summary["full_exact_scan"])

    if not step_path.is_file() or step_path.is_symlink():
        errors.append("assembly.step is missing or is not a regular file")
        return record

    try:
        import cadquery as cq
        import numpy as np
        import vtk
    except Exception as exc:  # noqa: BLE001
        raise EngineUnavailable(
            f"cannot import cadquery/vtk/numpy: {type(exc).__name__}: {exc}"
        ) from exc

    try:
        workplane = cq.importers.importStep(str(step_path))
        solids = workplane.solids().vals()
    except Exception as exc:  # noqa: BLE001 - corrupt STEP is a failed check
        errors.append(f"STEP import failed: {type(exc).__name__}: {exc}")
        return record

    summary["solid_count"] = len(solids)
    if len(solids) != len(instances):
        errors.append(
            f"solid count mismatch: imported {len(solids)} solids, expected "
            f"{len(instances)} expanded instances in spec order"
        )
        return record
    if not solids:
        errors.append("no solids in assembly.step")
        return record

    # 1. Map solids to spec instances by volume in compound/spec order.
    mapped_ok = True
    mapped_count = 0
    mapping_error_count = 0
    for index, (solid, instance) in enumerate(zip(solids, instances)):
        try:
            measured_volume = _shape_volume_m3(solid)
        except Exception as exc:  # noqa: BLE001
            mapped_ok = False
            mapping_error_count += 1
            if mapping_error_count <= 5:
                errors.append(f"solid {index} ({instance['id']}#{instance['index']}): {exc}")
            continue
        relative_error = abs(measured_volume - instance["volume_m3"]) / max(
            instance["volume_m3"], 1e-12
        )
        if not (math.isfinite(relative_error) and relative_error <= VOLUME_REL_TOL):
            mapped_ok = False
            mapping_error_count += 1
            if mapping_error_count <= 5:
                errors.append(
                    f"solid {index} ({instance['id']}#{instance['index']}): volume "
                    f"{measured_volume:.12g} m^3 vs expected {instance['volume_m3']:.12g} m^3 "
                    f"(relative error {relative_error:.6g}, limit {VOLUME_REL_TOL})"
                )
            continue
        mapped_count += 1
    summary["mapped_count"] = mapped_count
    checks["mapped_solids"] = bool(mapped_ok and mapped_count == len(instances))
    if not checks["mapped_solids"]:
        if mapping_error_count > 5:
            errors.append(f"{mapping_error_count} total solids failed mapping checks")
        return record

    # 2. AABB and OBB prefilter. OBBs are computed before tessellation so the
    #    bounding boxes do not depend on mesh state.
    from OCP.Bnd import Bnd_OBB
    from OCP.BRepBndLib import BRepBndLib

    aabb_lo: list[list[float]] = []
    aabb_hi: list[list[float]] = []
    obbs: list[Any] = []
    for solid in solids:
        lo, hi = _aabb(solid)
        aabb_lo.append(lo)
        aabb_hi.append(hi)
        obb = Bnd_OBB()
        BRepBndLib.AddOBB_s(solid.wrapped, obb, True, False, True)
        obbs.append(obb)

    lo_arr = np.asarray(aabb_lo, dtype=float)
    hi_arr = np.asarray(aabb_hi, dtype=float)
    aabb_pairs = _sweep_aabb_pairs(lo_arr, hi_arr)
    summary["aabb_candidate_pairs"] = len(aabb_pairs)

    obb_pairs = [
        (i, j) for i, j in aabb_pairs if not obbs[i].IsOut(obbs[j])
    ]
    summary["obb_candidate_pairs"] = len(obb_pairs)
    summary["pair_count_tested"] = len(obb_pairs)

    # 2b. Required mates from explicit joints. Concept hierarchy parent links are
    # semantic buckets, so required mates are tied to the resolved joint parent
    # component: every jointed child must be within MATE_CONNECT_TOL_M (exact
    # solid distance) of a solid of that parent component. All parent pattern
    # instances are allowed unless parent_index is explicit. Same-subsystem
    # proximity does not satisfy a required mate.
    joint_links = _joint_links(spec)
    joint_pairs: set[tuple[int, int]] = set()
    parent_links: set[tuple[int, int]] = set()
    comps_by_id = {comp["id"]: comp for comp in spec["components"]}
    solid_lookup: dict[tuple[str, int], int] = {}
    cursor = 0
    for comp in spec["components"]:
        for index in range(int(comp["pattern"]["count"])):
            solid_lookup[(comp["id"], index)] = cursor
            cursor += 1
    for link in joint_links:
        child_solid = int(link["child_solid"])
        parent_id = str(link["parent_component"])
        # Every declared candidate parent instance counts as an intended mate,
        # matching the required-mate acceptance rule (all pattern instances
        # unless parent_index is explicit).
        for pi in link["parent_candidates"]:
            parent_solid = solid_lookup[(parent_id, int(pi))]
            if parent_solid != child_solid:
                joint_pairs.add((min(child_solid, parent_solid), max(child_solid, parent_solid)))
    # Direct hierarchy parent-child instance links (index modulo parent count)
    # also count as intended mates.
    for comp in spec["components"]:
        parent_id = comp.get("parent")
        if parent_id is None or parent_id not in comps_by_id:
            continue
        parent_count = int(comps_by_id[parent_id]["pattern"]["count"])
        for index in range(int(comp["pattern"]["count"])):
            child_solid = solid_lookup[(comp["id"], index)]
            parent_solid = solid_lookup[(parent_id, index % parent_count)]
            parent_links.add((min(child_solid, parent_solid), max(child_solid, parent_solid)))

    required_mates: list[dict[str, Any]] = []
    missing_required: list[dict[str, Any]] = []
    for link in joint_links:
        child_solid = int(link["child_solid"])
        parent_id = str(link["parent_component"])
        candidate_solids = [
            solid_lookup[(parent_id, int(pi))]
            for pi in link["parent_candidates"]
            if solid_lookup[(parent_id, int(pi))] != child_solid
        ]
        # Ties the required mate to the resolved joint parent component (all
        # pattern instances unless parent_index is explicit). AABB gaps are a
        # lower bound; any candidate within tolerance is checked with exact OCC
        # distance, never hidden behind a same-subsystem proximity rule.
        nearest_gap: float | None = None
        nearest_index: int | None = None
        gap_basis = "aabb_lower_bound"
        if candidate_solids:
            aabb_min = min(_aabb_gap(lo_arr, hi_arr, child_solid, ps) for ps in candidate_solids)
            if aabb_min <= MATE_CONNECT_TOL_M:
                for ps in candidate_solids:
                    if _aabb_gap(lo_arr, hi_arr, child_solid, ps) > MATE_CONNECT_TOL_M:
                        continue
                    gap = _distance_m(solids[child_solid], solids[ps])
                    if nearest_gap is None or gap < nearest_gap:
                        nearest_gap = gap
                        nearest_index = ps
                gap_basis = "exact_occ_distance"
            else:
                nearest_gap = aabb_min
                nearest_index = min(
                    candidate_solids,
                    key=lambda ps: (_aabb_gap(lo_arr, hi_arr, child_solid, ps), ps),
                )
        present = nearest_gap is not None and nearest_gap <= MATE_CONNECT_TOL_M
        if not link["parent_index_explicit"] and nearest_index is not None:
            resolved_parent_index = int(instances[nearest_index]["index"])
        else:
            resolved_parent_index = int(link["parent_index"])
        entry = {
            "joint_id": link["joint_id"],
            "joint_type": link["joint_type"],
            "child_component": link["child_component"],
            "child_instance": link["child_index"],
            "parent_component": link["parent_component"],
            "parent_instance": resolved_parent_index,
            "parent_index_explicit": bool(link["parent_index_explicit"]),
            "present": present,
            "nearest_mate_component": instances[nearest_index]["id"] if nearest_index is not None else None,
            "nearest_mate_instance": instances[nearest_index]["index"] if nearest_index is not None else None,
            "nearest_gap_m": _clean(nearest_gap) if nearest_gap is not None else None,
            "gap_basis": gap_basis,
            "criterion": "exact_solid_distance_to_joint_parent_component",
            "tolerance_m": MATE_CONNECT_TOL_M,
        }
        required_mates.append(entry)
        if not present:
            missing_required.append(entry)
    summary["required_mate_count"] = len(required_mates)
    summary["missing_required_mates"] = len(missing_required)
    record["required_mates"] = required_mates
    record["missing_required_mates"] = missing_required
    checks["required_mates_present"] = len(missing_required) == 0

    if not obb_pairs:
        checks["no_interference"] = True
        checks["prefilter_complete"] = True
        checks["contacts_classified"] = True
        record["passed"] = bool(all(checks.values()) and not errors)
        return record

    # 3. Tessellated triangle-collision prefilter (VTK). This is a fast
    #    conservative contact detector; every flagged pair gets exact OCC tests.
    polydata: list[Any] = []
    first_vertices: list[tuple[float, float, float]] = []
    triangle_count = 0
    try:
        for index, solid in enumerate(solids):
            vertices, faces = solid.tessellate(TESSELLATION_TOL_MM, ANGULAR_TOLERANCE_RAD)
            if not vertices:
                raise PairCheckError(f"solid {index} tessellation returned no vertices")
            if not faces:
                raise PairCheckError(f"solid {index} tessellation returned no faces")
            first = vertices[0]
            first_vertices.append((float(first.x), float(first.y), float(first.z)))
            points = vtk.vtkPoints()
            for vertex in vertices:
                points.InsertNextPoint(float(vertex.x), float(vertex.y), float(vertex.z))
            cells = vtk.vtkCellArray()
            for face in faces:
                cells.InsertNextCell(3)
                cells.InsertCellPoint(int(face[0]))
                cells.InsertCellPoint(int(face[1]))
                cells.InsertCellPoint(int(face[2]))
            data = vtk.vtkPolyData()
            data.SetPoints(points)
            data.SetPolys(cells)
            polydata.append(data)
            triangle_count += len(faces)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"tessellated prefilter could not be built: {type(exc).__name__}: {exc}")
        return record
    summary["tessellation_triangles"] = triangle_count

    try:
        identity = vtk.vtkMatrix4x4()
        collision = vtk.vtkCollisionDetectionFilter()
        collision.SetCollisionModeToAllContacts()
        flagged: list[tuple[int, int]] = []
        unflagged: list[tuple[int, int]] = []
        for i, j in obb_pairs:
            collision.SetInputData(0, polydata[i])
            collision.SetInputData(1, polydata[j])
            collision.SetMatrix(0, identity)
            collision.SetMatrix(1, identity)
            collision.Update()
            if collision.GetNumberOfContacts() > 0:
                flagged.append((i, j))
            else:
                unflagged.append((i, j))
    except Exception as exc:  # noqa: BLE001
        errors.append(f"tessellated prefilter failed: {type(exc).__name__}: {exc}")
        return record
    summary["mesh_flagged_pairs"] = len(flagged)

    # 4. Exact pair classification. Flagged pairs use OCC boolean common;
    #    unflagged pairs use OCC containment (or exact distance in strict mode).
    flagged_set = set(flagged)
    tasks: list[tuple[int, int, int]] = []
    for i, j in obb_pairs:
        if (i, j) in flagged_set:
            tasks.append((i, j, 1))
        else:
            tasks.append((i, j, 2 if strict else 0))
    try:
        results = _run_exact_tasks(tasks, solids, first_vertices)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"exact pair checks failed: {type(exc).__name__}: {exc}")
        return record

    pair_errors = sum(1 for item in results if item.get("error"))
    if pair_errors:
        shown = 0
        for item in results:
            if item.get("error") and shown < 5:
                errors.append(
                    f"pair solids {item['i']},{item['j']}: {item['error']}"
                )
                shown += 1
        if pair_errors > shown:
            errors.append(f"{pair_errors} total candidate pairs failed exact checks")

    summary["exact_boolean_pairs"] = sum(1 for item in results if item.get("used_boolean"))
    summary["distance_checked_pairs"] = sum(1 for item in results if item.get("used_distance"))

    interference_entries: list[dict[str, Any]] = []
    touching_entries: list[dict[str, Any]] = []
    intended_entries: list[dict[str, Any]] = []
    unexpected_entries: list[dict[str, Any]] = []
    component_aggregate: dict[tuple[str, str], dict[str, Any]] = {}
    total_overlap_volume = 0.0
    max_fraction = 0.0
    clearance_checked = 0
    minimum_clearance: float | None = None

    for item in results:
        if item.get("error"):
            continue
        i, j = int(item["i"]), int(item["j"])
        relation = item["relation"]
        if relation == "interference":
            volume = float(item["overlap_volume_m3"])
            smaller = min(instances[i]["volume_m3"], instances[j]["volume_m3"])
            fraction = volume / smaller if smaller > 0.0 else 0.0
            total_overlap_volume += volume
            max_fraction = max(max_fraction, fraction)
            entry = _pair_record(i, j, instances, aabb_lo, aabb_hi)
            entry["overlap_volume_m3"] = _clean(volume)
            entry["overlap_fraction_of_smaller"] = _clean(fraction, 9)
            interference_entries.append(entry)
            name_a, name_b = sorted((instances[i]["id"], instances[j]["id"]))
            bucket = component_aggregate.setdefault(
                (name_a, name_b),
                {"component_a": name_a, "component_b": name_b, "count": 0, "overlap_volume_m3": 0.0, "max_overlap_fraction": 0.0},
            )
            bucket["count"] += 1
            bucket["overlap_volume_m3"] += volume
            bucket["max_overlap_fraction"] = max(bucket["max_overlap_fraction"], fraction)
        elif relation == "touching":
            distance = item.get("distance_m")
            if distance is None:
                distance = _distance_m(solids[i], solids[j])
                summary["distance_checked_pairs"] += 1
            distance = float(distance)
            entry = _pair_record(i, j, instances, aabb_lo, aabb_hi)
            entry["distance_m"] = _clean(distance)
            classification, mate_type = _classify_contact(
                instances, joint_pairs, parent_links, i, j
            )
            entry["classification"] = classification
            entry["mate_type"] = mate_type
            touching_entries.append(entry)
            if classification == "intended_mate":
                intended_entries.append(entry)
            else:
                unexpected_entries.append(entry)
        elif relation == "separated" and item.get("distance_m") is not None:
            clearance_checked += 1
            distance = float(item["distance_m"])
            minimum_clearance = distance if minimum_clearance is None else min(minimum_clearance, distance)

    interference_entries.sort(key=lambda item: (item["solid_a"], item["solid_b"]))
    touching_entries.sort(key=lambda item: (item["solid_a"], item["solid_b"]))
    intended_entries.sort(key=lambda item: (item["solid_a"], item["solid_b"]))
    unexpected_entries.sort(key=lambda item: (item["solid_a"], item["solid_b"]))
    summary["exact_cache_hits"] = sum(1 for item in results if item.get("cache_hit"))
    summary["intended_contact_pairs"] = len(intended_entries)
    summary["unexpected_contact_pairs"] = len(unexpected_entries)
    summary["interference_pairs"] = len(interference_entries)
    summary["touching_pairs"] = len(touching_entries)
    summary["total_overlap_volume_m3"] = _clean(math.fsum(item["overlap_volume_m3"] for item in interference_entries))
    summary["max_overlap_fraction"] = _clean(max_fraction, 9)
    summary["clearance_checked_pairs"] = clearance_checked
    summary["minimum_clearance_m"] = (
        _clean(minimum_clearance) if minimum_clearance is not None else None
    )

    pairs_truncated = len(interference_entries) > MAX_REPORTED_PAIRS
    touching_truncated = len(touching_entries) > MAX_REPORTED_PAIRS
    record["pairs"] = interference_entries[:MAX_REPORTED_PAIRS]
    record["touching_pairs"] = touching_entries[:MAX_REPORTED_PAIRS]
    record["intended_mates"] = intended_entries[:MAX_REPORTED_PAIRS]
    record["unexpected_contacts"] = unexpected_entries[:MAX_REPORTED_PAIRS]
    record["warnings"] = [
        "unexpected contact: {}#{} <-> {}#{} ({:.6g} m); no explicit joint or direct hierarchy-parent relation".format(
            entry["component_a"], entry["instance_a"], entry["component_b"], entry["instance_b"], entry["distance_m"]
        )
        for entry in unexpected_entries[:MAX_REPORTED_PAIRS]
    ]
    record["truncated"] = bool(pairs_truncated or touching_truncated)
    record["pairs_truncated"] = pairs_truncated
    record["touching_truncated"] = touching_truncated
    record["by_component_pair"] = [
        {
            "component_a": bucket["component_a"],
            "component_b": bucket["component_b"],
            "count": bucket["count"],
            "overlap_volume_m3": _clean(bucket["overlap_volume_m3"]),
            "max_overlap_fraction": _clean(bucket["max_overlap_fraction"], 9),
        }
        for bucket in sorted(
            component_aggregate.values(),
            key=lambda item: (-item["count"], item["component_a"], item["component_b"]),
        )
    ]

    checks["no_interference"] = len(interference_entries) == 0
    checks["prefilter_complete"] = bool(not pair_errors and not errors)
    checks["contacts_classified"] = bool(
        len(intended_entries) + len(unexpected_entries) == len(touching_entries)
    )
    record["errors"] = errors
    record["passed"] = bool(all(checks.values()) and not errors)
    return record


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check assembly interference and contacts")
    parser.add_argument("--request", required=True, help="Path to loop.adapter-request.v1 JSON")
    parser.add_argument("--out", required=True, help="Job directory containing assembly.step and outputs")
    args = parser.parse_args(argv)

    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"assembly_interference: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    record_path = out_dir / INTERFERENCE_FILE
    try:
        if record_path.is_file() or record_path.is_symlink():
            record_path.unlink()
    except OSError as exc:
        print(f"assembly_interference: cannot clean output: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        engine = {"name": "cadquery+ocp+vtk", "version": "unavailable"}
        try:
            _write_result(out_dir, _failed_result("", engine, "malformed_request", str(exc)))
        except OSError:
            pass
        print(f"assembly_interference: malformed request: {exc}", file=sys.stderr)
        return 2

    try:
        engine = _engine()
    except EngineUnavailable as exc:
        _write_result(
            out_dir,
            _failed_result(
                request_id, {"name": "cadquery+ocp+vtk", "version": "unavailable"}, "engine_unavailable", str(exc)
            ),
        )
        print(f"assembly_interference: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _write_result(out_dir, _failed_result(request_id, engine, "invalid_assembly_spec", str(exc)))
        return 0

    step_path = out_dir / "assembly.step"
    try:
        record = check_interference(deep_copy(spec), step_path)
    except EngineUnavailable as exc:
        _write_result(
            out_dir,
            _failed_result(
                request_id, {"name": "cadquery+ocp+vtk", "version": "unavailable"}, "engine_unavailable", str(exc)
            ),
        )
        print(f"assembly_interference: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:  # noqa: BLE001 - unexpected engine failure becomes a failed record
        record = _empty_record(spec, expanded_instances(spec))
        record["errors"].append(f"interference internal error: {type(exc).__name__}: {exc}")

    try:
        _write_json(record_path, record)
        artifacts = [_artifact(out_dir, INTERFERENCE_FILE, "application/json")]
        failed_checks = sorted(name for name, value in record["checks"].items() if not value)
        summary = dict(record["summary"])
        summary["interference_passed"] = record["passed"]
        summary["failed_checks"] = failed_checks
        summary["top_component_pairs"] = record["by_component_pair"][:20]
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
            message = "interference failed: " + (
                ", ".join(failed_checks) if failed_checks else "unknown"
            )
            if record["errors"]:
                message += "; " + "; ".join(str(item) for item in record["errors"][:3])
            result = _failed_result(
                request_id,
                engine,
                "assembly_interference_failed",
                message,
                artifacts=artifacts,
                summary=summary,
            )
        _write_result(out_dir, result)
        return 0
    except OSError as exc:
        print(f"assembly_interference: cannot write result: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
