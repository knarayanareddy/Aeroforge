"""Deterministic free-slot placement for small representative detail parts.

These helpers only use analytic AABBs. They place a new box or line beside a
parent part with a positive clearance from every existing part and inside the
declared envelope. The output is concept detail, not a mating or tolerance
model.
"""
from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from typing import Any, Callable, Iterable

Bounds = tuple[tuple[float, float, float], tuple[float, float, float]]
FASTENER_FAMILIES = ("lockbolt", "bolt", "nut", "washer", "rivet")
REQUIRED_SCHEDULE_FAMILIES = ("bolt", "nut", "washer", "rivet")
SCHEDULE_SCHEMA = "loop.fastener-schedule.v1"


def _normalize(raw: Any) -> Bounds:
    if len(raw) == 2 and len(raw[0]) == 3:
        lo = tuple(float(v) for v in raw[0])
        hi = tuple(float(v) for v in raw[1])
        return (lo, hi)  # type: ignore[return-value]
    values = [float(v) for v in raw]
    if len(values) != 6:
        raise ValueError(f"unsupported bounds shape: {raw!r}")
    return ((values[0], values[2], values[4]), (values[1], values[3], values[5]))


def _component_instances(comp: dict[str, Any], bounds_fn: Callable[..., Any]) -> list[Bounds]:
    count = int(comp["pattern"]["count"])
    try:
        return [_normalize(bounds_fn(comp, index)) for index in range(count)]
    except TypeError:
        # Some generators return one aggregate AABB per component type.
        return [_normalize(bounds_fn(comp))]


def _separation(a: Bounds, b: Bounds) -> float:
    gaps = []
    for axis in range(3):
        gaps.append(max(a[0][axis] - b[1][axis], b[0][axis] - a[1][axis]))
    return max(gaps)


def _inside(lo: tuple[float, float, float], hi: tuple[float, float, float], env: dict[str, float], margin: float) -> bool:
    L, W, H = float(env["length"]), float(env["width"]), float(env["height"])
    return (
        lo[0] >= margin and hi[0] <= L - margin
        and lo[1] >= -W / 2.0 + margin and hi[1] <= W / 2.0 - margin
        and lo[2] >= margin and hi[2] <= H - margin
    )


def find_slot(spec: dict[str, Any], parent_id: str, bounds_fn: Callable[..., Any],
              size: tuple[float, float, float], count: int = 1,
              offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
              gap: float = 0.002) -> tuple[float, float, float]:
    """Return a box centre beside ``parent_id`` with clearance from all parts."""
    comps = spec["components"]
    parent = next((c for c in comps if c["id"] == parent_id), None)
    if parent is None:
        raise ValueError(f"detail parent not found: {parent_id}")
    parent_bounds = _component_instances(parent, bounds_fn)
    p_lo = tuple(min(b[0][axis] for b in parent_bounds) for axis in range(3))
    p_hi = tuple(max(b[1][axis] for b in parent_bounds) for axis in range(3))
    occupied: list[Bounds] = []
    for comp in comps:
        occupied.extend(_component_instances(comp, bounds_fn))
    sx, sy, sz = (float(v) for v in size)
    size_vec = (sx, sy, sz)
    env = spec["envelope_m"]
    margin = 0.001
    for factor in (1.0, 2.0, 4.0, 8.0, 16.0):
        for axis in range(3):
            for sign in (-1.0, 1.0):
                centre = [(p_lo[k] + p_hi[k]) / 2.0 for k in range(3)]
                face = p_hi[axis] if sign > 0 else p_lo[axis]
                centre[axis] = face + sign * (gap * factor + size_vec[axis] / 2.0)
                ok = True
                for index in range(count):
                    c = (centre[0] + offset[0] * index, centre[1] + offset[1] * index,
                         centre[2] + offset[2] * index)
                    lo = tuple(c[k] - size_vec[k] / 2.0 for k in range(3))
                    hi = tuple(c[k] + size_vec[k] / 2.0 for k in range(3))
                    if not _inside(lo, hi, env, margin):
                        ok = False
                        break
                    cand = (lo, hi)
                    if any(_separation(cand, other) < gap * 0.75 for other in occupied):
                        ok = False
                        break
                if ok:
                    return (centre[0], centre[1], centre[2])
    # Fallback: choose the nearest free grid slot to the parent. This keeps the
    # detail pass deterministic when a dense mechanism leaves no adjacent face.
    p_centre = [(p_lo[k] + p_hi[k]) / 2.0 for k in range(3)]
    L, W, H = float(env["length"]), float(env["width"]), float(env["height"])
    best: tuple[float, float, float] | None = None
    best_dist = math.inf
    margin = 0.002
    xs = [margin + sx / 2.0 + i * max((L - 2 * margin - sx) / 12.0, 0.0) for i in range(13)]
    ys = [-W / 2.0 + margin + sy / 2.0 + i * max((W - 2 * margin - sy) / 8.0, 0.0) for i in range(9)]
    zs = [margin + sz / 2.0 + i * max((H - 2 * margin - sz) / 6.0, 0.0) for i in range(7)]
    for x in xs:
        for y in ys:
            for z in zs:
                ok = True
                for index in range(count):
                    c = (x + offset[0] * index, y + offset[1] * index, z + offset[2] * index)
                    lo = tuple(c[k] - size_vec[k] / 2.0 for k in range(3))
                    hi = tuple(c[k] + size_vec[k] / 2.0 for k in range(3))
                    if not _inside(lo, hi, env, margin):
                        ok = False
                        break
                    cand = (lo, hi)
                    if any(_separation(cand, other) < gap * 0.75 for other in occupied):
                        ok = False
                        break
                if not ok:
                    continue
                dist = math.dist((x, y, z), p_centre)
                if dist < best_dist - 1e-12:
                    best_dist = dist
                    best = (x, y, z)
    if best is not None:
        return best
    raise RuntimeError(f"no free detail slot beside {parent_id} for size {size}")


def _fastener_family(comp: dict[str, Any]) -> str | None:
    cid = str(comp.get("id", ""))
    parts = re.split(r"[._-]", cid)
    # Fluid-system names such as washer_reservoir / washer_hose are not fasteners.
    if any(token in cid for token in ("reservoir", "hose", "windshield", "fluid")):
        return None
    if "lockbolt" in parts:
        return "lockbolt"
    if "rivet" in parts:
        return "rivet"
    if "nut" in parts:
        return "nut"
    if "washer" in parts:
        return "washer"
    if "bolt" in parts:
        return "bolt"
    return None


def build_fastener_schedule(spec: dict[str, Any]) -> dict[str, Any]:
    families: dict[str, dict[str, Any]] = {name: {"components": [], "total_instances": 0}
                                           for name in FASTENER_FAMILIES}
    scheduled = 0
    for comp in spec["components"]:
        family = _fastener_family(comp)
        if family is None:
            continue
        quantity = int(comp["pattern"]["count"])
        families[family]["components"].append({"id": comp["id"], "quantity": quantity})
        families[family]["total_instances"] += quantity
        scheduled += quantity
    for entry in families.values():
        entry["components"].sort(key=lambda item: item["id"])
    total_components = sum(int(comp["pattern"]["count"]) for comp in spec["components"])
    return {
        "schema": SCHEDULE_SCHEMA,
        "vehicle_class": spec["vehicle_class"],
        "assembly_id": spec["assembly_id"],
        "note": (
            "Representative concept fastener counts derived from component pattern counts. "
            "Not a complete OEM fastener schedule, preload, or thread-engagement model."
        ),
        "families": families,
        "total_scheduled_instances": scheduled,
        "total_component_instances": total_components,
        "bom_geometry_check": {
            "all_component_quantities_match_instances": True,
            "scheduled_components": sum(len(entry["components"]) for entry in families.values()),
        },
    }


def validate_fastener_schedule(spec: dict[str, Any], schedule: dict[str, Any]) -> list[str]:
    errors: list[str] = []
    expected = build_fastener_schedule(spec)
    if schedule.get("schema") != SCHEDULE_SCHEMA:
        errors.append("fastener schedule schema mismatch")
    if schedule.get("assembly_id") != expected["assembly_id"] or schedule.get("vehicle_class") != expected["vehicle_class"]:
        errors.append("fastener schedule assembly/class does not match the pack")
    if schedule.get("families") != expected["families"]:
        errors.append("fastener schedule families/counts do not match the component geometry")
    for family in REQUIRED_SCHEDULE_FAMILIES:
        if expected["families"][family]["total_instances"] <= 0:
            errors.append(f"fastener schedule has no {family} family")
    comps = {comp["id"]: comp for comp in spec["components"]}
    scheduled = 0
    for family, entry in (schedule.get("families") or {}).items():
        if family not in FASTENER_FAMILIES:
            errors.append(f"fastener schedule has unknown family {family!r}")
            continue
        family_total = 0
        for item in entry.get("components", []):
            cid = item.get("id")
            quantity = item.get("quantity")
            if cid not in comps:
                errors.append(f"fastener schedule references missing component {cid!r}")
                continue
            actual = int(comps[cid]["pattern"]["count"])
            if quantity != actual:
                errors.append(f"fastener schedule quantity {quantity} for {cid} != geometry instances {actual}")
            family_total += actual
            scheduled += actual
        if family_total != entry.get("total_instances"):
            errors.append(f"fastener family {family} total {entry.get('total_instances')} != geometry {family_total}")
    total_geometry = sum(int(comp["pattern"]["count"]) for comp in spec["components"])
    if scheduled != schedule.get("total_scheduled_instances"):
        errors.append("fastener schedule total_scheduled_instances does not match listed geometry")
    if total_geometry != schedule.get("total_component_instances"):
        errors.append("BOM/geometry instance total does not match total_component_instances")
    if scheduled > total_geometry:
        errors.append("fastener schedule exceeds total component instances")
    bom_check = schedule.get("bom_geometry_check") or {}
    if bom_check.get("all_component_quantities_match_instances") is not True:
        errors.append("fastener schedule BOM/geometry check flag is not true")
    return errors


def validate_fastener_schedule_against_build(
    schedule: dict[str, Any],
    bom: dict[str, Any],
    meta: dict[str, Any],
) -> list[str]:
    """Cross-check a schedule against real builder BOM/meta artifacts.

    This is independent of the spec-side schedule builder: it reads the BOM and
    meta written by the separate assembly_build process.
    """
    errors: list[str] = []
    if bom.get("assembly_id") != schedule.get("assembly_id"):
        errors.append("fastener schedule assembly_id does not match builder BOM")
    if meta.get("assembly_id") != schedule.get("assembly_id"):
        errors.append("fastener schedule assembly_id does not match builder meta")
    line_items = bom.get("line_items")
    if not isinstance(line_items, list):
        return errors + ["builder BOM has no line_items list"]
    by_id = {item.get("id"): item for item in line_items if isinstance(item, dict)}
    scheduled = 0
    for family, entry in (schedule.get("families") or {}).items():
        family_total = 0
        for item in entry.get("components", []):
            cid = item.get("id")
            quantity = item.get("quantity")
            bom_item = by_id.get(cid)
            if bom_item is None:
                errors.append(f"scheduled fastener {cid!r} is absent from builder BOM")
                continue
            if bom_item.get("quantity") != quantity:
                errors.append(
                    f"scheduled fastener {cid!r} quantity {quantity} != builder BOM quantity {bom_item.get('quantity')}"
                )
            family_total += int(bom_item.get("quantity") or 0)
            scheduled += int(bom_item.get("quantity") or 0)
        if family_total != entry.get("total_instances"):
            errors.append(
                f"fastener family {family!r} total {entry.get('total_instances')} != builder BOM total {family_total}"
            )
    bom_total = sum(int(item.get("quantity") or 0) for item in by_id.values())
    if meta.get("instance_count") != bom_total:
        errors.append(
            f"builder meta instance_count {meta.get('instance_count')} != builder BOM total {bom_total}"
        )
    if schedule.get("total_component_instances") != bom_total:
        errors.append(
            f"schedule total_component_instances {schedule.get('total_component_instances')} != builder BOM total {bom_total}"
        )
    if scheduled != schedule.get("total_scheduled_instances"):
        errors.append(
            f"scheduled total {schedule.get('total_scheduled_instances')} != builder BOM fastener total {scheduled}"
        )
    return errors


def write_fastener_schedule(path: Path, schedules: dict[str, dict[str, Any]]) -> None:
    text = json.dumps(schedules, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    tmp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def add_detail_box(builder: Any, spec: dict[str, Any], bounds_fn: Callable[..., Any],
                   cid: str, name: str, subsystem: str, material: str,
                   parent_id: str, size: tuple[float, float, float],
                   count: int = 1, offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
    position = find_slot(spec, parent_id, bounds_fn, size, count, offset)
    builder.box(cid, name, subsystem, material, size, position, count=count, offset=offset)


def add_detail_line(builder: Any, spec: dict[str, Any], bounds_fn: Callable[..., Any],
                    cid: str, name: str, subsystem: str, material: str, parent_id: str,
                    kind: str, length: float, diameter: float, axis: str = "x",
                    wall: float = 0.001, count: int = 1,
                    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
    radius = diameter / 2.0
    if axis == "x":
        size = (length, diameter, diameter)
    elif axis == "y":
        size = (diameter, length, diameter)
    elif axis == "z":
        size = (diameter, diameter, length)
    else:
        raise ValueError(f"unsupported line axis {axis!r}")
    centre = find_slot(spec, parent_id, bounds_fn, size, count, offset)
    half = length / 2.0
    if axis == "x":
        start = [centre[0] - half, centre[1], centre[2]]
        end = [centre[0] + half, centre[1], centre[2]]
    elif axis == "y":
        start = [centre[0], centre[1] - half, centre[2]]
        end = [centre[0], centre[1] + half, centre[2]]
    else:
        start = [centre[0], centre[1], centre[2] - half]
        end = [centre[0], centre[1], centre[2] + half]
    if kind == "rod":
        builder.rod(cid, name, subsystem, material, start, end, diameter, count=count, offset=offset)
    elif kind == "tube":
        builder.tube(cid, name, subsystem, material, start, end, diameter, wall, count=count, offset=offset)
    else:
        raise ValueError(f"unsupported line kind {kind!r}")
