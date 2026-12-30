#!/usr/bin/env python3
"""Deterministic starter vehicle planner.

Turns a vehicle class, envelope, and subsystem list into a minimal valid
``loop.assembly-spec.v1`` starter pack. The output is concept geometry only.
It is a starting point for the real seven-stage assembly loop, not a release.

Usage:
  python3 examples/vehicles/vehicle_planner.py \
    --class bicycle --envelope 1.8 0.62 1.1 \
    --subsystems frame,wheels,drivetrain,cockpit,brakes \
    --out .runs/planner/bicycle.json

If --envelope is omitted the class default from the template is used. Extra
subsystems are allowed only for road classes. The planner validates its output
against the repository's strict AssemblySpec contract before writing.
"""
from __future__ import annotations

import argparse
import copy
import importlib.util
import json
import math
import sys
from pathlib import Path
from typing import Any

try:  # script use and package import (examples.vehicles.vehicle_planner)
    from .detail_placement import add_detail_box
except ImportError:
    from detail_placement import add_detail_box

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE_PATH = Path(__file__).with_name("vehicle_planner_template.json")
CONTRACT_PATH = ROOT / "adapters" / "assembly_build" / "spec_contract.py"

PLATE_PARAMS = {
    "length_m": 0.12,
    "width_m": 0.08,
    "thickness_m": 0.012,
    "corner_radius_m": 0.006,
    "hole_diameter_m": 0.008,
    "hole_inset_m": 0.014,
    "hole_count": 4,
}
STEEL = "steel_1018_nominal"
ALUMINUM = "aluminum_6061_t6"
RUBBER = "rubber_tire"
GLASS = "glass_laminated"


def load_template() -> dict[str, Any]:
    return json.loads(TEMPLATE_PATH.read_text(encoding="utf-8"))



def _planner_bounds(comp: dict[str, Any], index: int = 0) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Analytic AABB for planner components; rotations are zero in planner packs."""
    kind = comp["kind"]
    p = comp["parameters"]
    off = comp["pattern"]["offset_m"]
    shift = [float(off[k]) * index for k in range(3)]
    pos = [float(comp["position_m"][k]) + shift[k] for k in range(3)]
    if kind in ("tube", "rod"):
        r = (float(p["outer_diameter_m"]) if kind == "tube" else float(p["diameter_m"])) / 2.0
        a = [float(p["start_m"][k]) + shift[k] for k in range(3)]
        b = [float(p["end_m"][k]) + shift[k] for k in range(3)]
        lo = [min(a[k], b[k]) - r for k in range(3)]
        hi = [max(a[k], b[k]) + r for k in range(3)]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    if kind == "box":
        half = [float(v) / 2.0 for v in p["size_m"]]
        return (tuple(pos[k] - half[k] for k in range(3)), tuple(pos[k] + half[k] for k in range(3)))  # type: ignore[return-value]
    if kind == "plate":
        lo = [pos[0], pos[1], pos[2]]
        hi = [pos[0] + float(p["length_m"]), pos[1] + float(p["width_m"]), pos[2] + float(p["thickness_m"])]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    if kind == "wheel":
        d = float(p["outer_diameter_m"]) / 2.0
        w = float(p["width_m"]) / 2.0
        lo = [pos[0] - d, pos[1] - w, pos[2] - d]
        hi = [pos[0] + d, pos[1] + w, pos[2] + d]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    if kind == "wing":
        cr, ct = float(p["root_chord_m"]), float(p["tip_chord_m"])
        span = float(p["semi_span_m"])
        tr = float(p["thickness_ratio"])
        sweep = math.radians(float(p["sweep_deg"]))
        dih = math.radians(float(p["dihedral_deg"]))
        side = int(float(p["side"]))
        tip_le = math.tan(sweep) * span
        x0, x1 = min(0.0, tip_le), max(cr, tip_le + ct)
        y0, y1 = sorted((0.0, side * span))
        z_root = 0.5 * tr * cr
        z_tip = math.tan(dih) * span
        z0, z1 = min(-z_root, z_tip - 0.5 * tr * ct), max(z_root, z_tip + 0.5 * tr * ct)
        lo = [pos[0] + x0, pos[1] + y0, pos[2] + z0]
        hi = [pos[0] + x1, pos[1] + y1, pos[2] + z1]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    if kind == "fuselage":
        length = float(p["length_m"])
        w = max(float(p["start_width_m"]), float(p["end_width_m"])) / 2.0
        h = max(float(p["start_height_m"]), float(p["end_height_m"])) / 2.0
        lo = [pos[0], pos[1] - w, pos[2] - h]
        hi = [pos[0] + length, pos[1] + w, pos[2] + h]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    if kind == "nacelle":
        length = float(p["length_m"])
        d = max(float(p["inlet_diameter_m"]), float(p["outlet_diameter_m"])) / 2.0
        lo = [pos[0], pos[1] - d, pos[2] - d]
        hi = [pos[0] + length, pos[1] + d, pos[2] + d]
        return (tuple(lo), tuple(hi))  # type: ignore[return-value]
    raise ValueError(f"unsupported planner kind {kind!r}")


def load_contract() -> Any:
    spec = importlib.util.spec_from_file_location("planner_spec_contract", CONTRACT_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load contract validator at {CONTRACT_PATH}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class PlanBuilder:
    """Tiny component writer with deterministic part numbers."""

    def __init__(self, prefix: str, spec: dict[str, Any]) -> None:
        self.prefix = prefix
        self.spec = spec
        self.counter = 0

    def add(self, cid: str, name: str, subsystem: str, kind: str, material: str,
            params: dict[str, Any], position: tuple[float, float, float] = (0.0, 0.0, 0.0),
            rotation: tuple[float, float, float] = (0.0, 0.0, 0.0),
            count: int = 1, offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        self.counter += 1
        self.spec["components"].append({
            "id": cid,
            "name": name,
            "part_number": f"{self.prefix}-{self.counter:04d}",
            "subsystem": subsystem,
            "kind": kind,
            "material_id": material,
            "parameters": {key: copy.deepcopy(value) for key, value in params.items()},
            "position_m": [float(v) for v in position],
            "rotation_deg": [float(v) for v in rotation],
            "pattern": {"count": int(count), "offset_m": [float(v) for v in offset]},
        })

    def box(self, cid: str, name: str, subsystem: str, material: str,
            size: tuple[float, float, float], position: tuple[float, float, float],
            count: int = 1, offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "box", material, {"size_m": list(size)}, position,
                 count=count, offset=offset)

    def rod(self, cid: str, name: str, subsystem: str, material: str,
            start: tuple[float, float, float], end: tuple[float, float, float],
            diameter: float, count: int = 1,
            offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "rod", material,
                 {"start_m": list(start), "end_m": list(end), "diameter_m": float(diameter)},
                 count=count, offset=offset)

    def tube(self, cid: str, name: str, subsystem: str, material: str,
             start: tuple[float, float, float], end: tuple[float, float, float],
             outer_diameter: float, wall: float) -> None:
        self.add(cid, name, subsystem, "tube", material,
                 {"start_m": list(start), "end_m": list(end),
                  "outer_diameter_m": float(outer_diameter), "wall_thickness_m": float(wall)})

    def plate(self, cid: str, name: str, subsystem: str, material: str,
              params: dict[str, Any], position: tuple[float, float, float]) -> None:
        self.add(cid, name, subsystem, "plate", material, params, position)


def wheel_parameters(diameter: float, width: float) -> dict[str, Any]:
    d = float(diameter)
    w = float(width)
    return {
        "outer_diameter_m": d,
        "width_m": w,
        "rim_diameter_m": 0.60 * d,
        "tire_thickness_m": 0.08 * d,
        "rim_width_m": 0.45 * w,
        "rim_inner_diameter_m": 0.50 * d,
        "hub_diameter_m": 0.20 * d,
        "hub_width_m": 0.30 * w,
        "spoke_count": 5,
        "spoke_width_m": 0.04 * d,
        "spoke_depth_m": 0.02 * d,
    }


def envelope_datums(b: PlanBuilder, structural: str, L: float, W: float, H: float) -> None:
    """Six tiny boxes on the envelope faces so measured extents equal the envelope."""
    s = 0.02
    prefix = structural
    items = [
        ("x_min", (0.01, 0.0, H * 0.10)),
        ("x_max", (L - 0.01, 0.0, H * 0.10)),
        ("y_min", (L * 0.50, -W * 0.5 + 0.01, H * 0.90)),
        ("y_max", (L * 0.50, W * 0.5 - 0.01, H * 0.90)),
        ("z_min", (L * 0.50, W * 0.30, 0.01)),
        ("z_max", (L * 0.50, W * 0.30, H - 0.01)),
    ]
    for suffix, position in items:
        b.box(f"{prefix}.envelope_datum_{suffix}", f"Envelope datum {suffix}", structural,
              STEEL, (s, s, s), position)


def wheel_sets(cls: str, b: PlanBuilder, L: float, W: float, H: float) -> list[str]:
    """Add road wheels and return ids in root-first order."""
    subsystem = "wheels"
    radius = min(H * 0.16, W * 0.14, L * 0.08)
    width = max(min(W * 0.07, radius * 0.8), 0.02)
    params = wheel_parameters(2.0 * radius, width)
    if cls == "bicycle":
        positions = [
            ("wheels.rear_wheel", (L * 0.25, 0.0, radius + H * 0.04)),
            ("wheels.front_wheel", (L * 0.75, 0.0, radius + H * 0.04)),
        ]
    elif cls == "car":
        y = W * 0.32
        positions = [
            ("wheels.front_left", (L * 0.22, -y, radius + H * 0.02)),
            ("wheels.front_right", (L * 0.22, y, radius + H * 0.02)),
            ("wheels.rear_left", (L * 0.78, -y, radius + H * 0.02)),
            ("wheels.rear_right", (L * 0.78, y, radius + H * 0.02)),
        ]
    else:
        y = W * 0.32
        positions = [
            ("wheels.front_left", (L * 0.16, -y, radius + H * 0.02)),
            ("wheels.front_right", (L * 0.16, y, radius + H * 0.02)),
            ("wheels.mid_left", (L * 0.66, -y, radius + H * 0.02)),
            ("wheels.mid_right", (L * 0.66, y, radius + H * 0.02)),
            ("wheels.rear_left", (L * 0.84, -y, radius + H * 0.02)),
            ("wheels.rear_right", (L * 0.84, y, radius + H * 0.02)),
        ]
    ids = []
    stub_size = (max(L * 0.012, 0.02), max(W * 0.012, 0.02), max(H * 0.02, 0.02))
    for index, (cid, position) in enumerate(positions):
        b.add(cid, f"Starter wheel {index + 1}", subsystem, "wheel", RUBBER, params, position)
        ids.append(cid)
        # An axle-stub neighbor gives every wheel a nearby physical mate.
        add_detail_box(b, b.spec, _planner_bounds, f"{cid}_axle_stub", "Starter axle stub",
                       subsystem, STEEL, cid, stub_size)
    return ids


def road_subsystem_markers(cls: str, b: PlanBuilder, structural: str, extras: list[str],
                           L: float, W: float, H: float) -> None:
    """One small separated marker part for each required/extra subsystem."""
    required = {
        "bicycle": ["frame", "wheels", "drivetrain", "cockpit", "brakes"],
        "car": ["body", "wheels", "suspension", "steering", "powertrain", "cabin", "electrical", "thermal"],
        "truck": ["chassis", "cab", "cargo", "wheels", "suspension", "powertrain", "cabin", "brakes", "thermal"],
    }[cls]
    markers = [s for s in required + extras if s not in (structural, "wheels")]
    size = (L * 0.04, max(W * 0.025, 0.02), max(H * 0.035, 0.02))
    rows = [H * 0.78, H * 0.25, H * 0.40]
    xs = [L * 0.42, L * 0.50, L * 0.58]
    index = 0
    for row_z in rows:
        for x in xs:
            if index >= len(markers):
                return
            sub = markers[index]
            # IDs include the subsystem so hierarchy and joints are unambiguous.
            b.box(f"{sub}.starter_marker", f"{sub} starter component", sub, ALUMINUM,
                  size, (x, 0.0, row_z))
            index += 1


def add_road_plan(cls: str, template: dict[str, Any], blocks: dict[str, Any],
                  L: float, W: float, H: float, assembly_id: str, subsystems: list[str],
                  mass_budget: float) -> dict[str, Any]:
    prefix = template["prefix"]
    required = list(template["required_subsystems"])
    extra = [s for s in subsystems if s not in required]
    structural = template["structural_subsystem"]
    spec: dict[str, Any] = {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": assembly_id,
        "vehicle_class": cls,
        "designation": f"Planned {cls} starter concept ({L:.2f} x {W:.2f} x {H:.2f} m)",
        "description": (
            "Deterministic planner starter pack: minimal concept geometry with required "
            "subsystems, hierarchy, joints, and one qualification plate. Not a release."
        ),
        "envelope_m": {"length": L, "width": W, "height": H},
        "mass_budget_kg": mass_budget,
        "components": [],
        "joints": [],
    }
    b = PlanBuilder(prefix, spec)
    envelope_datums(b, structural, L, W, H)
    # Two connected structural box members in the structural subsystem: a
    # longitudinal beam and a crossmember 2 mm beyond its end. The geometry-based
    # frame model keeps connected load-path groups and drops isolated members.
    beam_size = (L * 0.55, max(W * 0.08, 0.1), max(H * 0.08, 0.1))
    b.box(f"{structural}.starter_beam", "Starter structural beam", structural, ALUMINUM,
          beam_size, (L * 0.50, 0.0, H * 0.55))
    cross_size = (max(W * 0.04, 0.05), W * 0.50, max(H * 0.06, 0.05))
    beam_end_x = L * 0.50 + beam_size[0] / 2.0
    b.box(f"{structural}.starter_crossbeam", "Starter structural crossmember", structural, ALUMINUM,
          cross_size, (beam_end_x + 0.002 + cross_size[0] / 2.0, 0.0, H * 0.55))
    wheels = wheel_sets(cls, b, L, W, H)
    road_subsystem_markers(cls, b, structural, extra, L, W, H)
    b.plate(template["plate_id"], "Mounting plate bracket", structural, STEEL,
            PLATE_PARAMS, (L * 0.36, -W * 0.02, H * 0.33))

    # Fill the class instance minimum with a clear, isolated fastener row.
    current = sum(c["pattern"]["count"] for c in spec["components"])
    need = max(blocks["min_instances"] - current, 0)
    if need > 0:
        if need > 200:
            raise ValueError(f"class {cls} needs {need} extra instances, above pattern cap 200")
        start_x = L * 0.36
        end_x = L * 0.64
        diameter = max(min(H * 0.006, W * 0.006), 0.004)
        b.rod(f"{structural}.fastener_row", "Representative fastener row", structural, STEEL,
              (start_x, W * 0.15, H * 0.95 - diameter),
              (start_x, W * 0.15, H * 0.95),
              diameter, count=need, offset=((end_x - start_x) / max(need - 1, 1), 0.0, 0.0))
    assign_hierarchy(spec)
    # Jointed wheels must sit on their own physical axle stub; each stub hangs
    # from the previous wheel so the subsystem keeps exactly one root.
    comps = {c["id"]: c for c in spec["components"]}
    previous: str | None = None
    for cid in wheels:
        stub = f"{cid}_axle_stub"
        if stub not in comps:
            continue
        if previous is None:
            comps[stub].pop("parent", None)
        else:
            comps[stub]["parent"] = previous
        comps[cid]["parent"] = stub
        previous = cid
    spec["joints"] = make_road_joints(spec, wheels, template)
    return spec


def assign_hierarchy(spec: dict[str, Any]) -> None:
    """Linear per-subsystem parent chain: exactly one root, no cycles."""
    by_sub: dict[str, list[dict[str, Any]]] = {}
    for comp in spec["components"]:
        by_sub.setdefault(comp["subsystem"], []).append(comp)
    for comps in by_sub.values():
        for index, comp in enumerate(comps):
            if index == 0:
                comp.pop("parent", None)
            else:
                comp["parent"] = comps[index - 1]["id"]


def make_road_joints(spec: dict[str, Any], wheels: list[str], template: dict[str, Any]) -> list[dict[str, Any]]:
    """Small-travel joints on non-root wheels and marker parts."""
    comps = {c["id"]: c for c in spec["components"]}
    joints: list[dict[str, Any]] = []
    for index, cid in enumerate(wheels[1:], start=1):
        parent = comps[cid]["parent"]
        joints.append({
            "id": f"j.wheel.{index}", "type": "revolute", "component_id": cid,
            "parent_id": parent, "axis": [0.0, 1.0, 0.0],
            "lower_limit": -0.02, "upper_limit": 0.02,
        })
    # One small sliding joint on each non-structural marker keeps mechanisms visible.
    seen = set()
    for comp in spec["components"]:
        if not comp["id"].endswith(".starter_marker") or "parent" not in comp:
            continue
        sub = comp["subsystem"]
        if sub in seen:
            continue
        seen.add(sub)
        joints.append({
            "id": f"j.{sub}.slide", "type": "prismatic", "component_id": comp["id"],
            "parent_id": comp["parent"], "axis": [1.0, 0.0, 0.0],
            "lower_limit": -0.001, "upper_limit": 0.001,
        })
    return joints


def add_airliner_plan(template: dict[str, Any], blocks: dict[str, Any],
                      L: float, W: float, H: float, assembly_id: str,
                      subsystems: list[str], mass_budget: float) -> dict[str, Any]:
    prefix = template["prefix"]
    structural = template["structural_subsystem"]
    if subsystems != list(template["required_subsystems"]):
        raise ValueError(
            "airliner subsystem list must be exactly: " + ",".join(template["required_subsystems"])
        )
    spec: dict[str, Any] = {
        "schema": "loop.assembly-spec.v1",
        "assembly_id": assembly_id,
        "vehicle_class": "airliner",
        "designation": f"Planned airliner starter concept ({L:.2f} x {W:.2f} x {H:.2f} m)",
        "description": (
            "Deterministic planner starter pack: minimal concept fuselage, wings, nacelle, "
            "gear, hierarchy and joints, with one qualification plate. Not airworthy data."
        ),
        "envelope_m": {"length": L, "width": W, "height": H},
        "mass_budget_kg": mass_budget,
        "components": [],
        "joints": [],
    }
    b = PlanBuilder(prefix, spec)
    envelope_datums(b, structural, L, W, H)
    # Hollow elliptical fuselage shell.
    fuselage_ok = min(W * 0.08, H * 0.12)
    b.add("fuselage.starter_shell", "Starter fuselage shell", "fuselage", "fuselage",
          ALUMINUM, {
              "length_m": L * 0.50, "start_width_m": fuselage_ok, "start_height_m": fuselage_ok,
              "end_width_m": fuselage_ok * 0.80, "end_height_m": fuselage_ok * 0.80,
              "wall_thickness_m": 0.012,
          }, (L * 0.25, 0.0, H * 0.45))
    # Two aft-swept wings with clearance from the fuselage side. The span/chord
    # ratio must be high enough for the geometry-derived frame model to accept
    # the wing as a lifting-surface member and build non-root lift stations.
    span = min(W * 0.40, (L * 0.25) / math.tan(math.radians(20.0)))
    root_chord = L * 0.13
    tip_chord = L * 0.04
    for side, suffix in ((-1, "l"), (1, "r")):
        b.add(f"wing.starter_{suffix}", f"Starter wing {suffix.upper()}", "wing", "wing",
              ALUMINUM, {
                  "root_chord_m": root_chord, "tip_chord_m": tip_chord, "semi_span_m": span,
                  "thickness_ratio": 0.15, "sweep_deg": 20.0, "dihedral_deg": 3.0,
                  "side": float(side), "skin_thickness_m": 0.008,
              }, (L * 0.35, side * (fuselage_ok * 0.5 + W * 0.03), H * 0.55))
    # A small hinge neighbor at the right wing root gives the jointed wing a
    # real physical mate. It is placed from the known root geometry rather than
    # a bounding box, because the swept wing's AABB is mostly empty near the tip.
    hinge_size = (max(L * 0.018, 0.03), max(W * 0.006, 0.02), max(H * 0.012, 0.02))
    root_y = fuselage_ok * 0.5 + W * 0.03
    b.box("wing.starter_hinge", "Starter wing hinge", "wing", ALUMINUM, hinge_size,
          (L * 0.35 - hinge_size[0] / 2.0 - 0.005, root_y + hinge_size[1] / 2.0, H * 0.55))
    # One nacelle in its own propulsion subsystem.
    b.add("propulsion.starter_nacelle", "Starter nacelle", "propulsion", "nacelle",
          ALUMINUM, {
              "length_m": L * 0.14, "inlet_diameter_m": max(H * 0.05, 0.05),
              "outlet_diameter_m": max(H * 0.05, 0.05), "wall_thickness_m": 0.002,
          }, (L * 0.55, W * 0.30, H * 0.76))
    # Landing gear wheels: one nose wheel and two main wheels.
    radius = min(H * 0.06, W * 0.05, L * 0.04)
    wheel_w = max(radius * 0.5, 0.02)
    params = wheel_parameters(2.0 * radius, wheel_w)
    b.add("landing_gear.nose_wheel", "Starter nose wheel", "landing_gear", "wheel", RUBBER,
          params, (L * 0.10, 0.0, radius))
    b.add("landing_gear.main_wheels", "Starter main wheels", "landing_gear", "wheel", RUBBER,
          params, (L * 0.72, -W * 0.10, radius), count=2, offset=(0.0, W * 0.20, 0.0))
    # Small separated markers for the remaining required subsystems.
    marker_size = (L * 0.04, max(W * 0.018, 0.02), max(H * 0.025, 0.02))
    for cid, sub, position in (
        ("empennage.starter_marker", "empennage", (L * 0.42, -W * 0.15, H * 0.68)),
        ("cabin.starter_marker", "cabin", (L * 0.50, -W * 0.15, H * 0.68)),
        ("payload.starter_marker", "payload", (L * 0.58, -W * 0.15, H * 0.68)),
    ):
        b.box(cid, f"{sub} starter component", sub, ALUMINUM, marker_size, position)
    # Systems controller root, then 12 separated tiny sliders that make mechanisms visible.
    actuator_size = (L * 0.012, max(W * 0.006, 0.01), max(H * 0.012, 0.01))
    b.box("systems.starter_controller", "Starter systems controller", "systems", ALUMINUM,
          marker_size, (L * 0.65, -W * 0.15, H * 0.68))
    for index in range(12):
        x = L * (0.35 + 0.025 * index)
        cid = f"systems.starter_actuator_{index:02d}"
        b.box(cid, f"Starter actuator {index + 1}",
              "systems", ALUMINUM, actuator_size, (x, W * 0.18, H * 0.15))
        add_detail_box(b, spec, _planner_bounds, f"{cid}_hinge", "Starter actuator hinge",
                       "systems", ALUMINUM, cid,
                       (max(L * 0.006, 0.02), max(W * 0.004, 0.015), max(H * 0.008, 0.015)))
    b.plate(template["plate_id"], "Mounting plate bracket", structural, STEEL,
            PLATE_PARAMS, (L * 0.36, -W * 0.02, H * 0.32))

    current = sum(c["pattern"]["count"] for c in spec["components"])
    need = max(blocks["min_instances"] - current, 0)
    if need > 200:
        raise ValueError(f"airliner needs {need} extra instances, above pattern cap 200")
    if need > 0:
        start_x = L * 0.30
        end_x = L * 0.70
        diameter = max(min(H * 0.004, W * 0.004), 0.006)
        b.rod("fuselage.starter_fastener_row", "Representative fastener row", "fuselage", STEEL,
              (start_x, -W * 0.15, H * 0.95 - diameter),
              (start_x, -W * 0.15, H * 0.95),
              diameter, count=need, offset=((end_x - start_x) / max(need - 1, 1), 0.0, 0.0))
    assign_hierarchy(spec)
    # 2 wing + 12 actuator joints = 14 explicit joints. Every moving child is
    # tied to the small hinge/mount component placed physically beside it, so
    # required-mate checks use a real solid mate instead of a distant chain
    # neighbor.
    comps = {c["id"]: c for c in spec["components"]}
    wing_root = comps["wing.starter_l"]
    wing_mount = comps["wing.starter_hinge"]
    wing_mount["parent"] = wing_root["id"]
    comps["wing.starter_r"]["parent"] = wing_mount["id"]
    joints: list[dict[str, Any]] = []
    joints.append({
        "id": "j.wing.sweep", "type": "prismatic", "component_id": "wing.starter_r",
        "parent_id": wing_mount["id"], "axis": [1.0, 0.0, 0.0],
        "lower_limit": -0.001, "upper_limit": 0.001,
    })
    controller = comps["systems.starter_controller"]
    for index in range(12):
        cid = f"systems.starter_actuator_{index:02d}"
        mount = comps[f"{cid}_hinge"]
        mount["parent"] = controller["id"]
        comps[cid]["parent"] = mount["id"]
        joints.append({
            "id": f"j.actuator.{index:02d}", "type": "prismatic", "component_id": cid,
            "parent_id": mount["id"], "axis": [1.0, 0.0, 0.0],
            "lower_limit": -0.001, "upper_limit": 0.001,
        })
    spec["joints"] = joints
    return spec


def plan(vehicle_class: str, envelope: dict[str, float] | None = None,
         subsystems: list[str] | None = None, assembly_id: str | None = None,
         mass_budget_kg: float | None = None) -> dict[str, Any]:
    templates = load_template()
    if vehicle_class not in templates["classes"]:
        raise ValueError(f"unknown vehicle_class {vehicle_class!r}")
    template = templates["classes"][vehicle_class]
    blocks = template
    env = dict(template["default_envelope_m"])
    if envelope is not None:
        env = {key: float(envelope[key]) for key in ("length", "width", "height")}
    L, W, H = env["length"], env["width"], env["height"]
    if not all(math.isfinite(v) and v > 0 for v in (L, W, H)):
        raise ValueError("envelope values must be finite and positive")
    required = list(template["required_subsystems"])
    chosen = list(subsystems) if subsystems is not None else required
    if len(set(chosen)) != len(chosen):
        raise ValueError("subsystem list contains duplicates")
    missing = [s for s in required if s not in chosen]
    if missing:
        raise ValueError(f"missing required subsystems for {vehicle_class}: {missing}")
    extra = [s for s in chosen if s not in required]
    if vehicle_class == "airliner" and extra:
        raise ValueError("airliner subsystem list must contain only required subsystems")
    if len(extra) > int(template["max_extra_subsystems"]):
        raise ValueError(f"too many extra subsystems for {vehicle_class}")
    for sub in chosen:
        if not isinstance(sub, str) or len(sub) < 2 or len(sub) > 32:
            raise ValueError(f"invalid subsystem name {sub!r}")
    if assembly_id is None:
        assembly_id = f"planned-{vehicle_class}-01"
    budget = float(mass_budget_kg if mass_budget_kg is not None else template["default_mass_budget_kg"])
    if vehicle_class == "airliner":
        spec = add_airliner_plan(template, blocks, L, W, H, assembly_id, chosen, budget)
    else:
        spec = add_road_plan(vehicle_class, template, blocks, L, W, H, assembly_id, chosen, budget)
    spec["components"].sort(key=lambda c: c["id"])
    load_contract().validate_spec(spec)
    return spec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate a deterministic starter vehicle AssemblySpec")
    parser.add_argument("--class", dest="vehicle_class", required=True,
                        choices=("bicycle", "car", "truck", "airliner"))
    parser.add_argument("--envelope", nargs=3, type=float, metavar=("LENGTH", "WIDTH", "HEIGHT"),
                        help="Envelope in metres; default comes from the template")
    parser.add_argument("--subsystems", help="Comma-separated subsystem list; must include required subsystems")
    parser.add_argument("--assembly-id", help="Assembly id; default planned-<class>-01")
    parser.add_argument("--mass-budget", type=float, help="Mass budget in kg")
    parser.add_argument("--out", help="Output JSON path; omit to print to stdout")
    args = parser.parse_args(argv)
    envelope = None
    if args.envelope:
        envelope = {"length": args.envelope[0], "width": args.envelope[1], "height": args.envelope[2]}
    subsystems = None
    if args.subsystems:
        subsystems = [part.strip() for part in args.subsystems.split(",") if part.strip()]
    try:
        spec = plan(args.vehicle_class, envelope, subsystems, args.assembly_id, args.mass_budget)
    except Exception as exc:  # noqa: BLE001
        print(f"planner error: {exc}", file=sys.stderr)
        return 1
    text = json.dumps(spec, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text, encoding="utf-8")
        print(json.dumps({
            "out": str(out),
            "vehicle_class": spec["vehicle_class"],
            "assembly_id": spec["assembly_id"],
            "components": len(spec["components"]),
            "instances": sum(c["pattern"]["count"] for c in spec["components"]),
            "joints": len(spec["joints"]),
        }, sort_keys=True))
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
