#!/usr/bin/env python3
"""Kinematic topology and range-of-motion screening for an AssemblySpec.

Reads only ``request.input.assembly_spec``; no STEP import is needed. Implicit
parent links are fixed joints, explicit ``joints`` override the link for one
child instance, and each subsystem root links to ground as fixed. The adapter
checks connectivity, acyclicity, mobility, and finite motion samples.

This is topology and range-of-motion screening, not dynamics, collision
checking, or a manufacturing release.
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
)
SAMPLE_COUNT = 5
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
    unknown = sorted(set(payload) - {"assembly_spec"})
    if unknown:
        raise EnvelopeError(f"request.input has unknown fields: {', '.join(unknown)}")
    if "assembly_spec" not in payload:
        raise EnvelopeError("request.input.assembly_spec is required")
    return raw, request_id


def _instance_position(comp: dict[str, Any], instance_index: int) -> list[float]:
    base = comp["position_m"]
    offset = comp["pattern"]["offset_m"]
    return [
        base[axis] + offset[axis] * instance_index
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


def _sample_values(joint_type: str, lower: float | None, upper: float | None) -> list[float]:
    if joint_type == "spherical":
        return [0.0]
    if lower is None or upper is None:
        return []
    if SAMPLE_COUNT == 1:
        return [lower]
    return [lower + (upper - lower) * index / (SAMPLE_COUNT - 1) for index in range(SAMPLE_COUNT)]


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


def check_kinematics(spec: dict[str, Any]) -> dict[str, Any]:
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
    checks = {
        "spec_valid": True,
        "connected": bool(metrics["connected"]),
        "acyclic": bool(metrics["acyclic"]),
        "mobility_nonnegative": mobility >= 0,
        "joints_mapped": bool(joints_mapped),
        "rom_finite": bool(rom_finite),
    }
    errors: list[str] = []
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
        record = check_kinematics(spec)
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
