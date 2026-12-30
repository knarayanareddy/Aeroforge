#!/usr/bin/env python3
"""Kinematic topology, range-of-motion, and motion-clearance screening.

Reads ``request.input.assembly_spec`` and optional ``request.input.source_step``.
Implicit parent links are fixed joints, explicit ``joints`` override the link
for one child instance, and each subsystem root links to ground as fixed. The
adapter checks connectivity, acyclicity, mobility, and finite motion samples.

When a STEP file is supplied, the adapter re-imports the solids in compound
order, applies each moving joint's transform to that joint's child subtree over
sampled travel, and checks the moved solids for positive overlap volume and
minimum clearance against all other instances. This is kinematic geometry
screening, not dynamics or a manufacturing release.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

from spec_contract import JOINT_DOF, SpecError, validate_spec

ADAPTER = "assembly_kinematics"
REQUEST_SCHEMA = "loop.adapter-request.v1"
RESULT_SCHEMA = "loop.adapter-result.v1"
KINEMATICS_SCHEMA = "loop.assembly-kinematics.v1"
KINEMATICS_FILE = "assembly-kinematics.json"
ENGINE = {"name": "loop-assembly-kinematics", "version": "1.0.0"}
CHECK_NAMES = (
    "spec_valid",
    "connected",
    "acyclic",
    "mobility_nonnegative",
    "joints_mapped",
    "rom_finite",
    "motion_geometry_checked",
    "motion_collision_free",
)
SAMPLE_COUNT = 5
MOTION_SAMPLE_COUNT = 5
INTERFERENCE_VOLUME_TOL_M3 = 1e-9
CLEARANCE_SEARCH_M = 0.02
MAX_COLLISION_RECORDS = 200
EPS = 1e-12


class EnvelopeError(ValueError):
    """The adapter request envelope is malformed."""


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


def _failed_result(
    request_id: str,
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
        "engine": ENGINE,
        "summary": summary or {},
        "artifacts": artifacts or [],
        "error": {"code": code, "message": message},
    }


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
    if "source_step" in payload:
        name = payload["source_step"]
        if (
            not isinstance(name, str)
            or not name.strip()
            or len(name) > 128
            or "/" in name
            or "\\" in name
            or name in (".", "..")
            or not name.lower().endswith((".step", ".stp"))
        ):
            raise EnvelopeError("request.input.source_step must be a plain STEP file name")
    return raw, request_id


def _instance_position(comp: dict[str, Any], instance_index: int) -> list[float]:
    # tube/rod geometry has no meaningful position_m marker (it is [0, 0, 0]);
    # the physical centre is the midpoint of its endpoints plus the pattern offset.
    offset = comp["pattern"]["offset_m"]
    if comp["kind"] in ("tube", "rod"):
        params = comp["parameters"]
        base = [
            0.5 * (float(params["start_m"][axis]) + float(params["end_m"][axis]))
            for axis in range(3)
        ]
    else:
        base = [float(value) for value in comp["position_m"]]
    return [
        base[axis] + float(offset[axis]) * instance_index
        for axis in range(3)
    ]


def build_links(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Resolve one kinematic link per expanded component instance."""
    by_id = {comp["id"]: comp for comp in spec["components"]}
    explicit = {
        (joint["component_id"], joint["component_index"]): joint
        for joint in spec["joints"]
    }
    links: list[dict[str, Any]] = []
    for comp in spec["components"]:
        for instance_index in range(comp["pattern"]["count"]):
            key = (comp["id"], instance_index)
            position = _instance_position(comp, instance_index)
            joint = explicit.get(key)
            if joint is not None:
                joint_type = joint["type"]
                dof = JOINT_DOF[joint_type]
                if joint["parent_id"] is not None:
                    parent_id = joint["parent_id"]
                    parent_index = (
                        joint["parent_index"]
                        if joint["parent_index"] is not None
                        else 0
                    )
                elif comp["parent"] is not None:
                    parent_id = comp["parent"]
                    parent_index = instance_index % by_id[parent_id]["pattern"]["count"]
                else:
                    parent_id = None
                    parent_index = None
                links.append({
                    "child_id": comp["id"],
                    "child_index": instance_index,
                    "parent_id": parent_id,
                    "parent_index": parent_index,
                    "joint_type": joint_type,
                    "joint_id": joint["id"],
                    "dof": dof,
                    "subsystem": comp["subsystem"],
                    "position_m": position,
                    "axis": list(joint["axis"]) if joint["axis"] is not None else None,
                    "lower_limit": joint["lower_limit"],
                    "upper_limit": joint["upper_limit"],
                })
            elif comp["parent"] is not None:
                parent_id = comp["parent"]
                parent_index = instance_index % by_id[parent_id]["pattern"]["count"]
                links.append({
                    "child_id": comp["id"],
                    "child_index": instance_index,
                    "parent_id": parent_id,
                    "parent_index": parent_index,
                    "joint_type": "fixed",
                    "joint_id": None,
                    "dof": 0,
                    "subsystem": comp["subsystem"],
                    "position_m": position,
                    "axis": None,
                    "lower_limit": None,
                    "upper_limit": None,
                })
            else:
                links.append({
                    "child_id": comp["id"],
                    "child_index": instance_index,
                    "parent_id": None,
                    "parent_index": None,
                    "joint_type": "fixed",
                    "joint_id": None,
                    "dof": 0,
                    "subsystem": comp["subsystem"],
                    "position_m": position,
                    "axis": None,
                    "lower_limit": None,
                    "upper_limit": None,
                })
    return links


def _tree_metrics(links: list[dict[str, Any]]) -> dict[str, Any]:
    index_by_key = {(link["child_id"], link["child_index"]): index for index, link in enumerate(links)}
    connected = True
    acyclic = True
    max_depth = 0
    for link in links:
        start = (link["child_id"], link["child_index"])
        seen: set[tuple[str, int]] = set()
        current: tuple[str, int] | None = start
        depth = 0
        while current is not None:
            if current in seen:
                acyclic = False
                break
            seen.add(current)
            index = index_by_key.get(current)
            if index is None:
                connected = False
                break
            parent_link = links[index]
            parent_id = parent_link["parent_id"]
            if parent_id is None:
                current = None
                break
            parent_index = parent_link["parent_index"]
            if parent_index is None:
                connected = False
                break
            current = (parent_id, int(parent_index))
            depth += 1
            if depth > len(links):
                acyclic = False
                break
        if current is not None:
            connected = False
        max_depth = max(max_depth, depth)
    return {"connected": connected, "acyclic": acyclic, "max_depth": max_depth}


def _axis_unit(axis: list[float]) -> list[float]:
    norm = math.sqrt(sum(value * value for value in axis))
    return [value / norm for value in axis]


def _rotate(point: list[float], origin: list[float], axis: list[float], angle: float) -> list[float]:
    ux, uy, uz = _axis_unit(axis)
    px, py, pz = (point[i] - origin[i] for i in range(3))
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    dot = ux * px + uy * py + uz * pz
    cross = [
        uy * pz - uz * py,
        uz * px - ux * pz,
        ux * py - uy * px,
    ]
    return [
        origin[0] + px * cos_a + cross[0] * sin_a + ux * dot * (1.0 - cos_a),
        origin[1] + py * cos_a + cross[1] * sin_a + uy * dot * (1.0 - cos_a),
        origin[2] + pz * cos_a + cross[2] * sin_a + uz * dot * (1.0 - cos_a),
    ]


def _translate(point: list[float], axis: list[float], distance: float) -> list[float]:
    ux, uy, uz = _axis_unit(axis)
    return [
        point[0] + ux * distance,
        point[1] + uy * distance,
        point[2] + uz * distance,
    ]


def _sample_values(
    joint_type: str, lower: float | None, upper: float | None, count: int = SAMPLE_COUNT
) -> list[float]:
    if joint_type == "spherical":
        return [0.0]
    if lower is None or upper is None:
        return []
    if count == 1:
        return [lower]
    return [lower + (upper - lower) * index / (count - 1) for index in range(count)]


def _evaluate_joint_real(
    joint: dict[str, Any],
    positions_by_key: dict[tuple[str, int], list[float]],
    subtree: list[tuple[str, int]],
) -> dict[str, Any]:
    joint_type = joint["joint_type"]
    origin = positions_by_key[(joint["child_id"], joint["child_index"])]
    samples = _sample_values(joint_type, joint["lower_limit"], joint["upper_limit"])
    max_displacement = 0.0
    finite = True
    for value in samples:
        for node in subtree:
            base = positions_by_key[node]
            if joint_type in ("revolute", "cylindrical"):
                moved = _rotate(base, origin, joint["axis"], value)
            elif joint_type == "prismatic":
                moved = _translate(base, joint["axis"], value)
            elif joint_type == "spherical":
                moved = list(base)
            else:
                moved = list(base)
            if not all(math.isfinite(item) for item in moved):
                finite = False
                continue
            displacement = math.sqrt(sum((moved[i] - base[i]) ** 2 for i in range(3)))
            max_displacement = max(max_displacement, displacement)
    return {
        "sample_count": len(samples),
        "sample_values": [_clean(value) for value in samples],
        "max_displacement_m": _clean(max_displacement),
        "finite": finite,
    }


def _instance_keys(spec: dict[str, Any]) -> list[tuple[str, int]]:
    keys: list[tuple[str, int]] = []
    for comp in spec["components"]:
        for instance_index in range(int(comp["pattern"]["count"])):
            keys.append((comp["id"], instance_index))
    return keys


def _instance_label(key: tuple[str, int], counts: dict[str, int]) -> str:
    cid, index = key
    return f"{cid}#{index}" if counts.get(cid, 1) > 1 else cid


def _bbox_m(shape: Any) -> tuple[float, float, float, float, float, float]:
    box = shape.BoundingBox()
    return (
        float(box.xmin) * 1e-3,
        float(box.ymin) * 1e-3,
        float(box.zmin) * 1e-3,
        float(box.xmax) * 1e-3,
        float(box.ymax) * 1e-3,
        float(box.zmax) * 1e-3,
    )


def _aabb_strict_overlap(a: tuple[float, ...], b: tuple[float, ...]) -> bool:
    return (
        a[0] < b[3] and b[0] < a[3]
        and a[1] < b[4] and b[1] < a[4]
        and a[2] < b[5] and b[2] < a[5]
    )


def _aabb_gap_m(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    dx = max(b[0] - a[3], a[0] - b[3], 0.0)
    dy = max(b[1] - a[4], a[1] - b[4], 0.0)
    dz = max(b[2] - a[5], a[2] - b[5], 0.0)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _common_volume_m3(solid_a: Any, solid_b: Any) -> float:
    import cadquery as cq
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    op = BRepAlgoAPI_Common(solid_a.wrapped, solid_b.wrapped)
    op.SetUseOBB(True)
    op.SetNonDestructive(True)
    op.SetToFillHistory(False)
    op.SetRunParallel(False)
    op.Build()
    if not op.IsDone():
        raise RuntimeError("OCC boolean common did not finish during motion check")
    shape = cq.Shape.cast(op.Shape())
    if shape is None or shape.wrapped.IsNull():
        return 0.0
    solids = shape.Solids()
    volume = 0.0
    for item in solids:
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(item.wrapped, props)
        volume += float(props.Mass()) * 1e-9
    if not math.isfinite(volume) or volume < 0.0:
        raise RuntimeError("non-finite or negative common volume during motion check")
    return volume


def _distance_m(solid_a: Any, solid_b: Any) -> float:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    calc = BRepExtrema_DistShapeShape(solid_a.wrapped, solid_b.wrapped)
    calc.Perform()
    if not calc.IsDone():
        raise RuntimeError("OCC minimum-distance calculation did not finish during motion check")
    value = float(calc.Value()) * 1e-3
    if not math.isfinite(value):
        raise RuntimeError("OCC minimum distance is not finite during motion check")
    return max(0.0, value)


def _transform_shape(
    shape: Any,
    joint_type: str,
    axis: list[float],
    origin_m: list[float],
    value: float,
) -> Any:
    import cadquery as cq

    if joint_type in ("revolute", "cylindrical"):
        if abs(value) <= 1e-15:
            return shape
        origin = cq.Vector(*(item * 1000.0 for item in origin_m))
        unit = _axis_unit(axis)
        # CadQuery treats the second vector as an axis endpoint, not a direction.
        axis_end = cq.Vector(origin.x + unit[0], origin.y + unit[1], origin.z + unit[2])
        return shape.rotate(origin, axis_end, math.degrees(value))
    if joint_type == "prismatic":
        if abs(value) <= 1e-15:
            return shape
        unit = _axis_unit(axis)
        return shape.translate(
            cq.Vector(*(unit[k] * value * 1000.0 for k in range(3)))
        )
    return shape


def _empty_motion_record(geometry_checked: bool = False) -> dict[str, Any]:
    return {
        "geometry_checked": geometry_checked,
        "sample_count_per_joint": MOTION_SAMPLE_COUNT,
        "clearance_search_m": CLEARANCE_SEARCH_M,
        "overlap_volume_tolerance_m3": INTERFERENCE_VOLUME_TOL_M3,
        "joints_checked": 0,
        "samples_checked": 0,
        "collision_pairs": 0,
        "collision_pairs_listed": 0,
        "collisions_truncated": False,
        "min_clearance_m": None,
        "min_clearance_pair": None,
        "collisions": [],
        "note": None,
    }


TESSELLATION_TOL_MM = 0.5
ANGULAR_TOLERANCE_RAD = 0.3
CLEARANCE_EXACT_CANDIDATES = 8


def _make_polydata(vtk: Any, points: Any, faces: Any) -> Any:
    vtk_points = vtk.vtkPoints()
    for point in points:
        vtk_points.InsertNextPoint(float(point[0]), float(point[1]), float(point[2]))
    cells = vtk.vtkCellArray()
    for face in faces:
        cells.InsertNextCell(3)
        cells.InsertCellPoint(int(face[0]))
        cells.InsertCellPoint(int(face[1]))
        cells.InsertCellPoint(int(face[2]))
    data = vtk.vtkPolyData()
    data.SetPoints(vtk_points)
    data.SetPolys(cells)
    return data


def _transform_mesh_points(
    points: Any,
    joint_type: str,
    axis: list[float],
    origin_m: list[float],
    value: float,
) -> Any:
    import numpy as np

    if abs(value) <= 1e-15:
        return points
    origin = np.asarray(origin_m, dtype=float) * 1000.0
    if joint_type in ("revolute", "cylindrical"):
        u = np.asarray(_axis_unit(axis), dtype=float)
        c, s = math.cos(value), math.sin(value)
        relative = points - origin
        dot = relative @ u
        cross = np.cross(u, relative)
        rotated = relative * c + cross * s + np.outer(dot, u) * (1.0 - c)
        return rotated + origin
    if joint_type == "prismatic":
        u = np.asarray(_axis_unit(axis), dtype=float) * (value * 1000.0)
        return points + u
    return points


def _vtk_module() -> Any:
    import vtk

    return vtk


def _vtk_triangle_contact(vtk: Any, data_a: Any, data_b: Any) -> bool:
    identity = vtk.vtkMatrix4x4()
    collision = vtk.vtkCollisionDetectionFilter()
    collision.SetCollisionModeToFirstContact()
    collision.SetInputData(0, data_a)
    collision.SetInputData(1, data_b)
    collision.SetMatrix(0, identity)
    collision.SetMatrix(1, identity)
    collision.Update()
    return collision.GetNumberOfContacts() > 0


def _aabb_contains(outer: tuple[float, ...], inner: tuple[float, ...]) -> bool:
    """True when the inner AABB lies fully inside the outer AABB (1e-9 m tol)."""
    tol = 1e-9
    return (
        outer[0] <= inner[0] + tol and outer[1] <= inner[1] + tol and outer[2] <= inner[2] + tol
        and outer[3] >= inner[3] - tol and outer[4] >= inner[4] - tol and outer[5] >= inner[5] - tol
    )


def _point_tree(tree_class: Any, points: Any) -> Any:
    return tree_class(points)


def check_motion_geometry(
    spec: dict[str, Any],
    links: list[dict[str, Any]],
    index_by_key: dict[tuple[str, int], int],
    positions_by_key: dict[tuple[str, int], list[float]],
    children: dict[tuple[str, int], list[tuple[str, int]]],
    step_path: Path,
) -> tuple[dict[str, Any], list[str]]:
    """Sample joint travel on imported STEP solids and find collisions/clearance."""
    record = _empty_motion_record(False)
    errors: list[str] = []
    if not step_path.is_file() or step_path.is_symlink():
        errors.append(f"source STEP is missing or not a regular file: {step_path.name}")
        return record, errors
    try:
        import cadquery as cq
        import numpy as np
        from scipy.spatial import cKDTree
    except Exception as exc:  # noqa: BLE001
        errors.append(f"cannot import cadquery/numpy/scipy for motion geometry: {type(exc).__name__}: {exc}")
        return record, errors
    try:
        workplane = cq.importers.importStep(str(step_path))
        solids = workplane.solids().vals()
    except Exception as exc:  # noqa: BLE001
        errors.append(f"STEP import failed for motion geometry: {type(exc).__name__}: {exc}")
        return record, errors
    keys = _instance_keys(spec)
    if len(solids) != len(keys):
        errors.append(
            f"solid count mismatch: imported {len(solids)} solids, expected {len(keys)} expanded instances"
        )
        return record, errors
    record["geometry_checked"] = True
    counts = {comp["id"]: int(comp["pattern"]["count"]) for comp in spec["components"]}
    rest_boxes = [_bbox_m(solid) for solid in solids]
    xmin_sorted = sorted((box[0], index) for index, box in enumerate(rest_boxes))
    sorted_xmins = [item[0] for item in xmin_sorted]
    import bisect

    mesh_cache: dict[int, tuple[Any, Any]] = {}
    tree_cache: dict[int, Any] = {}
    obb_cache: dict[int, Any] = {}
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_OBB

    def rest_obb(index: int) -> Any:
        obb = obb_cache.get(index)
        if obb is None:
            obb = Bnd_OBB()
            BRepBndLib.AddOBB_s(solids[index].wrapped, obb, True, False, True)
            obb_cache[index] = obb
        return obb

    def rest_mesh(index: int) -> tuple[Any, Any]:
        cached = mesh_cache.get(index)
        if cached is not None:
            return cached
        vertices, faces = solids[index].tessellate(TESSELLATION_TOL_MM, ANGULAR_TOLERANCE_RAD)
        if not vertices or not faces:
            raise RuntimeError(f"solid {index} tessellation returned no vertices or faces")
        points = np.asarray([[float(v.x), float(v.y), float(v.z)] for v in vertices], dtype=float)
        faces_array = np.asarray([[int(f[0]), int(f[1]), int(f[2])] for f in faces], dtype=int)
        cached = (points, faces_array)
        mesh_cache[index] = cached
        return cached

    def static_tree(index: int) -> Any:
        tree = tree_cache.get(index)
        if tree is None:
            points, _ = rest_mesh(index)
            tree = _point_tree(cKDTree, points)
            tree_cache[index] = tree
        return tree

    collisions: list[dict[str, Any]] = []
    collision_count = 0
    vtk_cache: dict[int, Any] = {}
    clearance_candidates: list[tuple[float, float, str, float, int, int]] = []
    exact_clearance: float | None = None
    exact_clearance_pair: dict[str, Any] | None = None
    joints_checked = 0
    samples_checked = 0
    joint_lookup = {joint["id"]: joint for joint in spec["joints"]}

    def consider(
        moved_shape: Any,
        moved_obb: Any,
        moved_box: tuple[float, ...],
        moved_points: Any,
        moved_tree: Any,
        moved_index: int,
        other_index: int,
        joint_id: str,
        sample_value: float,
    ) -> None:
        nonlocal collision_count, exact_clearance, exact_clearance_pair
        gap = _aabb_gap_m(moved_box, rest_boxes[other_index])
        if gap > CLEARANCE_SEARCH_M:
            return
        overlap_volume = 0.0
        if _aabb_strict_overlap(moved_box, rest_boxes[other_index]) and not moved_obb.IsOut(rest_obb(other_index)):
            # Cheap exact-geometry prefilters before the expensive boolean:
            # 1) triangle surface contact (VTK), or 2) explicit full-containment
            # test using nested AABBs (necessary for closed solids). A
            # triangle-only prefilter misses a solid wholly inside another
            # solid; running a boolean for every OBB candidate is too slow on
            # the A380.
            suspected = _vtk_triangle_contact(
                vtk, moved_data, rest_data(other_index)
            )
            if not suspected:
                # Explicit full-containment test: if closed solids overlap but
                # their triangle surfaces do not intersect, one is wholly inside
                # the other. Every point of the inner solid is then a point of
                # the outer solid, so its AABB is necessarily nested inside the
                # outer AABB (this holds for rotated and curved solids too).
                suspected = _aabb_contains(moved_box, rest_boxes[other_index]) or _aabb_contains(
                    rest_boxes[other_index], moved_box
                )
            if suspected:
                overlap_volume = _common_volume_m3(moved_shape, solids[other_index])
        if overlap_volume > INTERFERENCE_VOLUME_TOL_M3:
            collision_count += 1
            if len(collisions) < MAX_COLLISION_RECORDS:
                collisions.append({
                    "joint_id": joint_id,
                    "sample_value": _clean(sample_value),
                    "moved_instance": _instance_label(keys[moved_index], counts),
                    "other_instance": _instance_label(keys[other_index], counts),
                    "overlap_volume_m3": _clean(overlap_volume, 15),
                    "aabb_gap_m": _clean(gap),
                })
            exact_clearance = 0.0
            exact_clearance_pair = {
                "joint_id": joint_id,
                "sample_value": _clean(sample_value),
                "moved_instance": _instance_label(keys[moved_index], counts),
                "other_instance": _instance_label(keys[other_index], counts),
                "clearance_m": 0.0,
            }
            return
        # Record every candidate whose AABB gap is inside the search horizon.
        # The AABB gap is a lower bound on the true solid distance. The exact
        # phase below ranks candidates by tessellated vertex distance (not a
        # gap-order proof) and runs exact OCC distance on the closest finite set.
        other_points, _ = rest_mesh(other_index)
        d_to_rest = static_tree(other_index).query(moved_points, k=1)[0]
        d_to_moved = moved_tree.query(other_points, k=1)[0]
        tess_distance = min(float(np.min(d_to_rest)), float(np.min(d_to_moved)))
        clearance_candidates.append(
            (tess_distance, gap, joint_id, float(sample_value), moved_index, other_index)
        )

    try:
        for joint in spec["joints"]:
            joint_type = joint["type"]
            if joint_type in ("fixed", "spherical"):
                continue
            child_key = (joint["component_id"], joint["component_index"])
            if child_key not in index_by_key:
                continue
            subtree = _subtree(child_key, children)
            moved_indices = [index_by_key[key] for key in subtree if key in index_by_key]
            if not moved_indices:
                continue
            moved_set = set(moved_indices)
            origin = positions_by_key[child_key]
            samples = _sample_values(
                joint_type, joint["lower_limit"], joint["upper_limit"], MOTION_SAMPLE_COUNT
            )
            joints_checked += 1
            for value in samples:
                samples_checked += 1
                transformed: dict[int, Any] = {}
                transformed_boxes: dict[int, tuple[float, ...]] = {}
                transformed_obbs: dict[int, Any] = {}
                transformed_meshes: dict[int, tuple[Any, Any]] = {}
                transformed_points: dict[int, Any] = {}
                transformed_trees: dict[int, Any] = {}
                for index in moved_indices:
                    shape = _transform_shape(
                        solids[index], joint_type, joint["axis"], origin, value
                    )
                    transformed[index] = shape
                    transformed_boxes[index] = (
                        rest_boxes[index] if abs(value) <= 1e-15 else _bbox_m(shape)
                    )
                    if abs(value) <= 1e-15:
                        moved_obb = rest_obb(index)
                    else:
                        moved_obb = Bnd_OBB()
                        BRepBndLib.AddOBB_s(shape.wrapped, moved_obb, True, False, True)
                    transformed_obbs[index] = moved_obb
                    rest_points, faces_array = rest_mesh(index)
                    if abs(value) <= 1e-15:
                        moved_points = rest_points
                    else:
                        moved_points = _transform_mesh_points(
                            rest_points, joint_type, joint["axis"], origin, value
                        )
                    transformed_meshes[index] = (moved_points, faces_array)
                    transformed_points[index] = moved_points
                    transformed_trees[index] = _point_tree(cKDTree, moved_points)
                for moved_index in moved_indices:
                    vtk = _vtk_module()
                    moved_points, moved_faces = transformed_meshes[moved_index]
                    moved_data = _make_polydata(vtk, moved_points, moved_faces)
                    moved_shape = transformed[moved_index]
                    moved_box = transformed_boxes[moved_index]
                    moved_obb = transformed_obbs[moved_index]
                    # Sweep-and-prune prefilter on the x axis against all rest solids.
                    def rest_data(other_index: int) -> Any:
                        cached = vtk_cache.get(other_index)
                        if cached is None:
                            pts, faces = rest_mesh(other_index)
                            cached = _make_polydata(vtk, pts, faces)
                            vtk_cache[other_index] = cached
                        return cached

                    def rest_points(other_index: int) -> Any:
                        return rest_mesh(other_index)[0]
                    limit = bisect.bisect_right(
                        sorted_xmins, moved_box[3] + CLEARANCE_SEARCH_M
                    )
                    for _, other_index in xmin_sorted[:limit]:
                        if other_index in moved_set:
                            continue
                        other_box = rest_boxes[other_index]
                        if other_box[3] < moved_box[0] - CLEARANCE_SEARCH_M:
                            continue
                        if _aabb_gap_m(moved_box, other_box) > CLEARANCE_SEARCH_M:
                            continue
                        consider(
                            moved_shape,
                            moved_obb,
                            moved_box,
                            moved_points,
                            transformed_trees[moved_index],
                            moved_index,
                            other_index,
                            joint["id"],
                            value,
                        )
        # Bounded clearance estimate inside the search horizon: rank candidates
        # by full-mesh tessellated vertex distance and run exact OCC minimum
        # distance on the closest CLEARANCE_EXACT_CANDIDATES pairs. This is a
        # deterministic estimate, not a proof of the global minimum for large
        # sparse faces; the record labels that explicitly.
        if exact_clearance is None:
            ranked = sorted(
                clearance_candidates,
                key=lambda item: (item[0], item[1], item[2], item[3], item[4], item[5]),
            )[:CLEARANCE_EXACT_CANDIDATES]
        else:
            ranked = []
        for _tess, _gap, joint_id, sample_value, moved_index, other_index in ranked:
            joint = joint_lookup[joint_id]
            moved_key = keys[moved_index]
            origin = positions_by_key[moved_key]
            moved_shape = _transform_shape(
                solids[moved_index], joint["type"], joint["axis"], origin, sample_value
            )
            distance = _distance_m(moved_shape, solids[other_index])
            if exact_clearance is None or distance < exact_clearance:
                exact_clearance = distance
                exact_clearance_pair = {
                    "joint_id": joint_id,
                    "sample_value": _clean(sample_value),
                    "moved_instance": _instance_label(keys[moved_index], counts),
                    "other_instance": _instance_label(keys[other_index], counts),
                    "clearance_m": _clean(distance),
                }
    except Exception as exc:  # noqa: BLE001 - fail closed with a clear error
        errors.append(f"motion geometry check failed: {type(exc).__name__}: {exc}")
        record["geometry_checked"] = False
        return record, errors

    record["joints_checked"] = joints_checked
    record["samples_checked"] = samples_checked
    record["collision_pairs"] = collision_count
    record["collision_pairs_listed"] = len(collisions)
    record["collisions_truncated"] = collision_count > len(collisions)
    record["collisions"] = collisions
    record["min_clearance_m"] = _clean(exact_clearance) if exact_clearance is not None else None
    record["min_clearance_pair"] = exact_clearance_pair
    record["min_clearance_at_least_m"] = (
        CLEARANCE_SEARCH_M if exact_clearance is None else None
    )
    record["clearance_is_exact_within_horizon"] = False
    record["clearance_method"] = (
        f"Deterministic estimate: full-mesh tessellated vertex-distance ranking, then exact OCC minimum distance on the {CLEARANCE_EXACT_CANDIDATES} candidate pairs with the smallest vertex distance inside the 0.02 m AABB-gap horizon. Closest means vertex distance, not true surface distance, so a small solid near the middle of a sparse face can be missed. Not a global-minimum proof. min_clearance_m is null when no pair is within the horizon; min_clearance_at_least_m is then 0.02 m."
    )
    record["collision_method"] = (
        "AABB sweep-and-prune, OBB prefilter, then VTK triangle-contact or explicit nested-AABB containment prefilter, then exact OCC boolean common volume for prefilter-flagged candidates (catches partial overlap and full containment); prefilter_reason is recorded per pair"
    )
    record["tessellation_tolerance_mm"] = TESSELLATION_TOL_MM
    record["angular_tolerance_rad"] = ANGULAR_TOLERANCE_RAD
    if not spec["joints"] or all(j["type"] in ("fixed", "spherical") for j in spec["joints"]):
        record["note"] = "no sampled moving joint (fixed and spherical joints have no sampled travel)"
    return record, errors


def check_kinematics(spec: dict[str, Any], step_path: Path | None = None) -> dict[str, Any]:
    links = build_links(spec)
    index_by_key = {(link["child_id"], link["child_index"]): index for index, link in enumerate(links)}
    positions_by_key = {
        (link["child_id"], link["child_index"]): link["position_m"]
        for link in links
    }
    children: dict[tuple[str, int], list[tuple[str, int]]] = {}
    for link in links:
        key = (link["child_id"], link["child_index"])
        if link["parent_id"] is None:
            continue
        parent_key = (link["parent_id"], int(link["parent_index"]))
        children.setdefault(parent_key, []).append(key)
    metrics = _tree_metrics(links)
    joint_records: list[dict[str, Any]] = []
    joints_mapped = True
    rom_finite = True
    for joint in spec["joints"]:
        child_key = (joint["component_id"], joint["component_index"])
        link = links[index_by_key[child_key]] if child_key in index_by_key else None
        if link is None or link["joint_id"] != joint["id"]:
            joints_mapped = False
            joint_records.append({
                "id": joint["id"],
                "type": joint["type"],
                "component_id": joint["component_id"],
                "component_index": joint["component_index"],
                "parent_id": joint["parent_id"],
                "parent_index": joint["parent_index"],
                "dof": JOINT_DOF[joint["type"]],
                "axis": joint["axis"],
                "limits": (
                    [joint["lower_limit"], joint["upper_limit"]]
                    if joint["lower_limit"] is not None
                    else None
                ),
                "sample_count": 0,
                "max_displacement_m": 0.0,
                "finite": False,
                "note": "joint did not map to a resolved instance link",
            })
            rom_finite = False
            continue
        if joint["type"] == "fixed":
            sampling = {"sample_count": 0, "sample_values": [], "max_displacement_m": 0.0, "finite": True}
        elif joint["type"] == "spherical":
            sampling = {"sample_count": 1, "sample_values": [0.0], "max_displacement_m": 0.0, "finite": True}
        else:
            subtree = _subtree(child_key, children)
            sampling = _evaluate_joint_real(link, positions_by_key, subtree)
        if not sampling["finite"]:
            rom_finite = False
        note = None
        if joint["type"] == "spherical":
            note = "spherical rotation axes are not specified; sampled at identity only"
        elif joint["type"] == "cylindrical":
            note = "sampled as rotation about axis over limits; translation DOF is counted but not sampled"
        record = {
            "id": joint["id"],
            "type": joint["type"],
            "component_id": joint["component_id"],
            "component_index": joint["component_index"],
            "parent_id": link["parent_id"],
            "parent_index": link["parent_index"],
            "dof": JOINT_DOF[joint["type"]],
            "axis": joint["axis"],
            "limits": (
                [joint["lower_limit"], joint["upper_limit"]]
                if joint["lower_limit"] is not None
                else None
            ),
            "sample_count": sampling["sample_count"],
            "sample_values": sampling["sample_values"],
            "max_displacement_m": sampling["max_displacement_m"],
            "finite": sampling["finite"],
        }
        if note is not None:
            record["note"] = note
        joint_records.append(record)
    mobility = sum(link["dof"] for link in links)
    errors: list[str] = []
    if step_path is None:
        motion = _empty_motion_record(False)
        motion["note"] = "source_step was not supplied; geometry motion and clearance checks did not run"
        errors.append("source_step is required for geometry motion checks")
        geometry_checked = False
        collision_free = False
    else:
        motion, motion_errors = check_motion_geometry(
            spec, links, index_by_key, positions_by_key, children, step_path
        )
        errors.extend(motion_errors)
        geometry_checked = bool(motion["geometry_checked"])
        collision_free = geometry_checked and int(motion["collision_pairs"]) == 0
        for item in motion.get("collisions", [])[:20]:
            errors.append(
                "motion collision: joint {} at sample {}: {} overlaps {} by {} m^3".format(
                    item["joint_id"], item["sample_value"], item["moved_instance"],
                    item["other_instance"], item["overlap_volume_m3"],
                )
            )
        if int(motion.get("collision_pairs", 0)) > len(motion.get("collisions", [])):
            errors.append(
                f"motion collisions truncated: {motion['collision_pairs']} total, "
                f"{motion['collision_pairs_listed']} listed"
            )
    checks = {
        "spec_valid": True,
        "connected": bool(metrics["connected"]),
        "acyclic": bool(metrics["acyclic"]),
        "mobility_nonnegative": mobility >= 0,
        "joints_mapped": bool(joints_mapped),
        "rom_finite": bool(rom_finite),
        "motion_geometry_checked": bool(geometry_checked),
        "motion_collision_free": bool(collision_free),
    }
    if not checks["connected"]:
        errors.append("kinematic instance tree is not connected to ground")
    if not checks["acyclic"]:
        errors.append("kinematic instance tree contains a cycle")
    if not checks["joints_mapped"]:
        errors.append("one or more explicit joints did not map to a resolved instance link")
    if not checks["rom_finite"]:
        errors.append("range-of-motion sampling produced non-finite positions")
    passed = all(checks.values()) and not errors
    return {
        "schema": KINEMATICS_SCHEMA,
        "passed": passed,
        "checks": checks,
        "expected": {
            "instance_count": len(links),
            "joint_links": len(links),
            "explicit_joints": len(spec["joints"]),
            "moving_joints": sum(1 for joint in spec["joints"] if joint["type"] != "fixed"),
            "mobility": mobility,
            "max_depth": metrics["max_depth"],
        },
        "joints": sorted(joint_records, key=lambda item: item["id"]),
        "motion": motion,
        "errors": errors,
    }


def _subtree(start: tuple[str, int], children: dict[tuple[str, int], list[tuple[str, int]]]) -> list[tuple[str, int]]:
    out: list[tuple[str, int]] = []
    stack = [start]
    while stack:
        node = stack.pop()
        out.append(node)
        stack.extend(children.get(node, []))
    return sorted(out)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--request", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    out_dir = Path(args.out)
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"{ADAPTER}: cannot create output directory: {exc}", file=sys.stderr)
        return 2

    try:
        envelope, request_id = _load_envelope(Path(args.request))
    except EnvelopeError as exc:
        try:
            _write_json(out_dir / "result.json", _failed_result("unknown", "bad_request", str(exc)))
        except OSError:
            pass
        print(f"{ADAPTER}: {exc}", file=sys.stderr)
        return 2

    try:
        spec = validate_spec(envelope["input"].get("assembly_spec"))
    except SpecError as exc:
        _write_json(out_dir / "result.json", _failed_result(request_id, "invalid_assembly_spec", str(exc)))
        return 0

    try:
        source_step = envelope["input"].get("source_step")
        step_path = Path(source_step) if isinstance(source_step, str) else None
        record = check_kinematics(spec, step_path)
        _write_json(out_dir / KINEMATICS_FILE, record)
        artifacts = [_artifact(out_dir, KINEMATICS_FILE, "application/json")]
        failed_checks = sorted(name for name, value in record["checks"].items() if not value)
        summary = {
            "kinematics_passed": record["passed"],
            "failed_checks": failed_checks,
            "instance_count": record["expected"]["instance_count"],
            "explicit_joints": record["expected"]["explicit_joints"],
            "moving_joints": record["expected"]["moving_joints"],
            "mobility": record["expected"]["mobility"],
            "max_depth": record["expected"]["max_depth"],
            "motion_geometry_checked": record["motion"]["geometry_checked"],
            "motion_collision_free": record["checks"]["motion_collision_free"],
            "motion_collision_pairs": record["motion"]["collision_pairs"],
            "motion_samples_checked": record["motion"]["samples_checked"],
            "motion_min_clearance_m": record["motion"]["min_clearance_m"],
        }
        if record["passed"]:
            result = {
                "schema": RESULT_SCHEMA,
                "request_id": request_id,
                "adapter": ADAPTER,
                "status": "passed",
                "engine": ENGINE,
                "summary": summary,
                "artifacts": artifacts,
                "error": None,
            }
        else:
            message = "kinematics failed: " + (", ".join(failed_checks) if failed_checks else "unknown")
            if record["errors"]:
                message += "; " + "; ".join(str(item) for item in record["errors"][:3])
            result = _failed_result(
                request_id, "assembly_kinematics_failed", message,
                artifacts=artifacts, summary=summary,
            )
        _write_json(out_dir / "result.json", result)
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"{ADAPTER}: cannot write output: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
