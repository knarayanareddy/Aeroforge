#!/usr/bin/env python3
"""Generate three scale road-vehicle concept assemblies and self-check them.

Outputs (deterministic, sorted keys, indent 2):
  schemas/examples/assemblies/bicycle.json
  schemas/examples/assemblies/car.json
  schemas/examples/assemblies/truck.json

The contract is docs/ASSEMBLY_CONTRACTS.md. These are concept models for the
CAD/CAM/FEA loop, not OEM drawings or manufacturing data.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

from detail_placement import (
    add_detail_box, add_detail_line, build_fastener_schedule, validate_fastener_schedule,
    write_fastener_schedule,
)

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "schemas" / "examples" / "assemblies"
SCHEDULE_PATH = ROOT / "examples" / "vehicles" / "road_fastener_schedules.json"

SPEC_SCHEMA = "loop.assembly-spec.v1"
DENSITY = {
    "steel_1018_nominal": 7850.0,
    "aluminum_6061_t6": 2700.0,
    "aviation_aluminum_2024_t3": 2780.0,
    "aviation_aluminum_7075_t6": 2810.0,
    "titanium_ti6al4v": 4430.0,
    "carbon_fiber_epoxy": 1600.0,
    "glass_laminated": 2500.0,
    "rubber_tire": 1100.0,
    "seat_foam": 60.0,
    "copper_wire": 8960.0,
    "lithium_ion_cell": 2400.0,
}
FAMILY = {
    "bicycle": {
        "limits": {"length": (1.2, 2.5), "width": (0.3, 0.9), "height": (0.7, 1.5)},
        "min_instances": 30,
        "subsystems": ["frame", "wheels", "drivetrain", "cockpit", "brakes"],
    },
    "car": {
        "limits": {"length": (2.5, 6.5), "width": (1.2, 2.6), "height": (0.9, 2.3)},
        "min_instances": 60,
        "subsystems": ["body", "wheels", "suspension", "steering", "powertrain", "cabin", "electrical", "thermal"],
    },
    "truck": {
        "limits": {"length": (4.0, 18.0), "width": (1.8, 3.0), "height": (2.0, 4.5)},
        "min_instances": 80,
        "subsystems": ["chassis", "cab", "cargo", "wheels", "suspension", "powertrain", "cabin", "brakes", "thermal"],
    },
}
PLATE_BRACKET_PARAMS = {
    "length_m": 0.12, "width_m": 0.08, "thickness_m": 0.012, "corner_radius_m": 0.006,
    "hole_diameter_m": 0.008, "hole_inset_m": 0.014, "hole_count": 4,
}
PLATE_BRACKET_PART_NUMBERS = {
    "bicycle": "BIKE-PLT-001",
    "car": "CAR-PLT-001",
    "truck": "TRK-PLT-001",
}
KIND_KEYS = {
    "box": {"size_m"},
    "plate": {"length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m", "hole_count"},
    "tube": {"start_m", "end_m", "outer_diameter_m", "wall_thickness_m"},
    "rod": {"start_m", "end_m", "diameter_m"},
    "wheel": {"outer_diameter_m", "width_m", "rim_diameter_m", "tire_thickness_m", "rim_width_m",
              "rim_inner_diameter_m", "hub_diameter_m", "hub_width_m", "spoke_count", "spoke_width_m", "spoke_depth_m"},
    "wing": {"root_chord_m", "tip_chord_m", "semi_span_m", "thickness_ratio", "sweep_deg", "dihedral_deg", "side", "skin_thickness_m"},
    "fuselage": {"length_m", "start_width_m", "start_height_m", "end_width_m", "end_height_m", "wall_thickness_m"},
    "nacelle": {"length_m", "inlet_diameter_m", "outlet_diameter_m", "wall_thickness_m"},
}
ID_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,95}$")
PN_RE = re.compile(r"^[A-Z0-9][A-Z0-9_-]{1,63}$")
SUB_RE = re.compile(r"^[a-z][a-z0-9_]{1,31}$")
ASSY_RE = re.compile(r"^[a-z0-9][a-z0-9._-]{2,79}$")
JOINT_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,63}$")
JOINT_TYPES = {"fixed", "revolute", "prismatic", "spherical", "cylindrical"}
JOINT_KEYS_REQUIRED = {"id", "type", "component_id"}
JOINT_KEYS_OPTIONAL = {"component_index", "parent_id", "parent_index", "axis", "lower_limit", "upper_limit"}
TWO_PI = 2.0 * math.pi


def is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))


def is_vec3(v):
    return isinstance(v, list) and len(v) == 3 and all(is_num(x) for x in v)


def vec_add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def vec_mul(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]


def norm(a):
    return math.sqrt(sum(x * x for x in a))


def rotate(v, rot_deg):
    """R = Rz * Ry * Rx (fixed X, then Y, then Z)."""
    x, y, z = [float(q) for q in v]
    rx, ry, rz = [math.radians(float(a)) for a in rot_deg]
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    y, z = y * cx - z * sx, y * sx + z * cx
    x, z = x * cy + z * sy, -x * sy + z * cy
    x, y = x * cz - y * sz, x * sz + y * cz
    return [x, y, z]


def wheel_params(D, W, Dr, t, rim_w, rim_in_d, hub_d, hub_w, spokes, spoke_w, spoke_d):
    return {
        "outer_diameter_m": D, "width_m": W, "rim_diameter_m": Dr, "tire_thickness_m": t,
        "rim_width_m": rim_w, "rim_inner_diameter_m": rim_in_d, "hub_diameter_m": hub_d,
        "hub_width_m": hub_w, "spoke_count": spokes, "spoke_width_m": spoke_w, "spoke_depth_m": spoke_d,
    }


class Builder:
    def __init__(self, prefix, assembly_id, vehicle_class, designation, description, envelope, mass_budget_kg):
        self.prefix = prefix
        self.spec = {
            "schema": SPEC_SCHEMA,
            "assembly_id": assembly_id,
            "vehicle_class": vehicle_class,
            "designation": designation,
            "description": description,
            "envelope_m": {"length": envelope[0], "width": envelope[1], "height": envelope[2]},
            "mass_budget_kg": mass_budget_kg,
            "components": [],
            "joints": [],
        }
        self.n = 0

    def add(self, cid, name, subsystem, kind, material, params, position=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0), count=1, offset=(0.0, 0.0, 0.0)):
        self.n += 1
        self.spec["components"].append({
            "id": cid,
            "name": name,
            "part_number": f"{self.prefix}-{self.n:04d}",
            "subsystem": subsystem,
            "kind": kind,
            "material_id": material,
            "parameters": params,
            "position_m": [float(v) for v in position],
            "rotation_deg": [float(v) for v in rotation],
            "pattern": {"count": int(count), "offset_m": [float(v) for v in offset]},
        })

    def box(self, cid, name, subsystem, material, size, position, rotation=(0.0, 0.0, 0.0), count=1, offset=(0.0, 0.0, 0.0)):
        self.add(cid, name, subsystem, "box", material, {"size_m": [float(v) for v in size]}, position, rotation, count, offset)

    def tube(self, cid, name, subsystem, material, start, end, outer_d, wall, count=1, offset=(0.0, 0.0, 0.0)):
        self.add(cid, name, subsystem, "tube", material, {
            "start_m": [float(v) for v in start], "end_m": [float(v) for v in end],
            "outer_diameter_m": float(outer_d), "wall_thickness_m": float(wall),
        }, count=count, offset=offset)

    def rod(self, cid, name, subsystem, material, start, end, diameter, count=1, offset=(0.0, 0.0, 0.0)):
        self.add(cid, name, subsystem, "rod", material, {
            "start_m": [float(v) for v in start], "end_m": [float(v) for v in end], "diameter_m": float(diameter),
        }, count=count, offset=offset)

    def wheel(self, cid, name, subsystem, material, params, position, rotation=(0.0, 0.0, 0.0), count=1, offset=(0.0, 0.0, 0.0)):
        self.add(cid, name, subsystem, "wheel", material, params, position, rotation, count, offset)

    def plate(self, cid, name, subsystem, material, L, W, T, R, D, E, position, rotation=(0.0, 0.0, 0.0), count=1, offset=(0.0, 0.0, 0.0)):
        self.add(cid, name, subsystem, "plate", material, {
            "length_m": L, "width_m": W, "thickness_m": T, "corner_radius_m": R,
            "hole_diameter_m": D, "hole_inset_m": E, "hole_count": 4,
        }, position, rotation, count, offset)


def assign_hierarchy(spec, roots=None, parents=None):
    """Assign a deterministic multi-level tree per subsystem.

    ``roots`` overrides the root component id for a subsystem. ``parents`` maps
    child component ids to explicit same-subsystem parent ids; any unlisted
    component is parented to its subsystem root. The self-check verifies one
    root per subsystem, same-subsystem links, and no cycles.
    """
    roots = dict(roots or {})
    parents = dict(parents or {})
    root_by_sub = {}
    for c in spec["components"]:
        sub = c["subsystem"]
        if sub not in root_by_sub:
            root_by_sub[sub] = roots.get(sub, c["id"])
    if set(roots) - set(root_by_sub):
        raise ValueError(f"root override for unknown subsystem: {sorted(set(roots) - set(root_by_sub))}")
    for c in spec["components"]:
        if c["id"] == root_by_sub[c["subsystem"]]:
            c.pop("parent", None)
        else:
            c["parent"] = parents.get(c["id"], root_by_sub[c["subsystem"]])


def joint_spec(jid, jtype, component_id, *, component_index=0, parent_id=None,
               parent_index=None, axis=None, lower=None, upper=None):
    """Build one explicit joint in the strict loop.assembly-spec.v1 shape."""
    joint = {"id": jid, "type": jtype, "component_id": component_id}
    if component_index:
        joint["component_index"] = int(component_index)
    if parent_id is not None:
        joint["parent_id"] = parent_id
    if parent_index is not None:
        joint["parent_index"] = int(parent_index)
    if axis is not None:
        joint["axis"] = [float(v) for v in axis]
    if lower is not None:
        joint["lower_limit"] = float(lower)
    if upper is not None:
        joint["upper_limit"] = float(upper)
    return joint


def add_joint(spec, *args, **kwargs):
    """Append one explicit joint in the strict loop.assembly-spec.v1 shape."""
    spec["joints"].append(joint_spec(*args, **kwargs))


def revolute(jid, component_id, parent_id, axis, lower, upper, component_index=0, parent_index=None):
    return joint_spec(jid, "revolute", component_id, component_index=component_index,
                      parent_id=parent_id, parent_index=parent_index,
                      axis=axis, lower=lower, upper=upper)


def prismatic(jid, component_id, parent_id, axis, lower, upper, component_index=0):
    return joint_spec(jid, "prismatic", component_id, component_index=component_index,
                      parent_id=parent_id, axis=axis, lower=lower, upper=upper)


def finish_builder(builder, plate_id, subsystem, position, part_number, roots=None, parents=None, joints=None):
    """Add the qualification plate bracket, assign hierarchy, add joints and return the spec."""
    builder.plate(
        plate_id, "Mounting plate bracket", subsystem, "steel_1018_nominal",
        PLATE_BRACKET_PARAMS["length_m"], PLATE_BRACKET_PARAMS["width_m"],
        PLATE_BRACKET_PARAMS["thickness_m"], PLATE_BRACKET_PARAMS["corner_radius_m"],
        PLATE_BRACKET_PARAMS["hole_diameter_m"], PLATE_BRACKET_PARAMS["hole_inset_m"],
        position,
    )
    builder.spec["components"][-1]["part_number"] = part_number
    assign_hierarchy(builder.spec, roots=roots, parents=parents)
    builder.spec["joints"] = list(joints or [])
    return builder.spec


# ---------------------------------------------------------------------------
# Contract validation, analytic volume/mass, and bounds
# ---------------------------------------------------------------------------

def unit_volume(kind, p):
    pi = math.pi
    if kind == "box":
        x, y, z = p["size_m"]
        return x * y * z
    if kind == "plate":
        L, W, T, R, D = p["length_m"], p["width_m"], p["thickness_m"], p["corner_radius_m"], p["hole_diameter_m"]
        return (L * W - (4.0 - pi) * R * R - 4.0 * pi * (D / 2.0) ** 2) * T
    if kind in ("tube", "rod"):
        length = norm(vec_add(p["end_m"], vec_mul(p["start_m"], -1.0)))
        if kind == "tube":
            ro = p["outer_diameter_m"] / 2.0
            ri = ro - p["wall_thickness_m"]
            return pi * (ro * ro - ri * ri) * length
        return pi * (p["diameter_m"] / 2.0) ** 2 * length
    if kind == "wheel":
        D, W, Dr = p["outer_diameter_m"], p["width_m"], p["rim_diameter_m"]
        t, rim_w, ri_d = p["tire_thickness_m"], p["rim_width_m"], p["rim_inner_diameter_m"]
        rh_d, hub_w = p["hub_diameter_m"], p["hub_width_m"]
        n, sw, sd = p["spoke_count"], p["spoke_width_m"], p["spoke_depth_m"]
        Rm, a, b = (D + Dr) / 4.0, (D - Dr) / 4.0, W / 2.0
        tire = 2.0 * pi * pi * Rm * (a * b - (a - t) * (b - t))
        rim = pi * ((Dr / 2.0) ** 2 - (ri_d / 2.0) ** 2) * rim_w
        hub = pi * (rh_d / 2.0) ** 2 * hub_w
        spokes = n * (ri_d - rh_d) / 2.0 * sw * sd
        return tire + rim + hub + spokes
    if kind == "wing":
        K = 0.6808833333333333
        cr, ct, span, tr = p["root_chord_m"], p["tip_chord_m"], p["semi_span_m"], p["thickness_ratio"]
        d = 2.0 * p["skin_thickness_m"] / tr
        F = lambda a, b: a * a + a * b + b * b
        return K * tr * span * (F(cr, ct) - F(cr - d, ct - d)) / 3.0
    if kind == "fuselage":
        L, w0, h0, w1, h1, t = (p["length_m"], p["start_width_m"], p["start_height_m"],
                                p["end_width_m"], p["end_height_m"], p["wall_thickness_m"])
        G = lambda a, b, c, d: 2 * a * b + a * d + c * b + 2 * c * d
        return pi * L / 24.0 * (G(w0, h0, w1, h1) - G(w0 - 2 * t, h0 - 2 * t, w1 - 2 * t, h1 - 2 * t))
    if kind == "nacelle":
        L, d0, d1, t = p["length_m"], p["inlet_diameter_m"], p["outlet_diameter_m"], p["wall_thickness_m"]
        outer = d0 * d0 + d0 * d1 + d1 * d1
        a, b = d0 - 2 * t, d1 - 2 * t
        inner = a * a + a * b + b * b
        return pi * L / 12.0 * (outer - inner)
    raise ValueError(f"unknown kind {kind}")


def validate_component(c, errors):
    def err(msg):
        errors.append(f"{c.get('id', '?')}: {msg}")

    exact = {"id", "name", "part_number", "subsystem", "kind", "material_id", "parameters", "position_m", "rotation_deg", "pattern", "parent"}
    required = {"id", "name", "part_number", "subsystem", "kind", "material_id", "parameters"}
    if set(c) - exact:
        err(f"unknown component fields {sorted(set(c) - exact)}")
    if required - set(c):
        err(f"missing component fields {sorted(required - set(c))}")
        return
    if "parent" in c and (not isinstance(c["parent"], str) or not ID_RE.match(c["parent"])):
        err("parent must be a valid component id string when present")
    cid, kind, mat = c["id"], c["kind"], c["material_id"]
    if not isinstance(cid, str) or not ID_RE.match(cid):
        err("bad id")
    if not isinstance(c["name"], str) or not (1 <= len(c["name"]) <= 120) or any(ord(ch) < 32 for ch in c["name"]):
        err("bad name")
    if not isinstance(c["part_number"], str) or not PN_RE.match(c["part_number"]):
        err("bad part_number")
    if not isinstance(c["subsystem"], str) or not SUB_RE.match(c["subsystem"]):
        err("bad subsystem")
    if kind not in KIND_KEYS:
        err(f"unknown kind {kind}")
        return
    if mat not in DENSITY:
        err(f"unknown material {mat}")
    pos, rot, pat = c.get("position_m"), c.get("rotation_deg"), c.get("pattern")
    if not is_vec3(pos) or not is_vec3(rot):
        err("position_m and rotation_deg must be finite 3-vectors")
    if not isinstance(pat, dict) or set(pat) != {"count", "offset_m"}:
        err("pattern must have exactly count and offset_m")
        return
    count, off = pat["count"], pat["offset_m"]
    if isinstance(count, bool) or not isinstance(count, int) or not (1 <= count <= 200):
        err("pattern.count must be an integer in 1..200")
    if not is_vec3(off):
        err("pattern.offset_m must be a finite 3-vector")
    elif count > 1 and not (1e-6 <= norm(off) <= 100.0):
        err("pattern offset norm must be in [1e-6, 100] for count > 1")
    p = c["parameters"]
    if not isinstance(p, dict):
        err("parameters must be an object")
        return
    keys = KIND_KEYS[kind]
    if set(p) != keys:
        err(f"{kind} parameters must be exactly {sorted(keys)}")
        return
    for k, v in p.items():
        if k in ("size_m", "start_m", "end_m"):
            if not is_vec3(v):
                err(f"{k} must be a finite 3-vector")
        elif k in ("hole_count", "spoke_count"):
            if isinstance(v, bool) or not isinstance(v, int):
                err(f"{k} must be an integer")
        elif not is_num(v):
            err(f"{k} must be finite")
    if errors and errors[-1].startswith(f"{cid}:"):
        return
    if kind in ("tube", "rod") and (any(abs(v) > 1e-12 for v in pos) or any(abs(v) > 1e-12 for v in rot)):
        err("position_m and rotation_deg must be zero for tube and rod")
    if kind == "box":
        sx, sy, sz = p["size_m"]
        if not all(0 < v <= 100 for v in (sx, sy, sz)):
            err("size_m components must be in (0, 100] m")
    elif kind == "plate":
        L, W, T, R, D, E = (p["length_m"], p["width_m"], p["thickness_m"], p["corner_radius_m"],
                            p["hole_diameter_m"], p["hole_inset_m"])
        if p["hole_count"] != 4:
            err("hole_count must be 4")
        if not all(v > 0 for v in (L, W, T, D)):
            err("length, width, thickness and hole diameter must be positive")
        if not (0 <= R <= min(L, W) / 2.0 + 1e-9):
            err("corner radius out of range")
        if not (E > D / 2.0):
            err("hole inset must exceed hole radius")
        for label, wall in (("edge", E - D / 2.0), ("length wall", L - 2 * E - D), ("width wall", W - 2 * E - D),
                            ("fillet clearance", E - D / 2.0 - R)):
            if wall + 1e-9 < 0.001:
                err(f"minimum wall violated: {label}")
    elif kind in ("tube", "rod"):
        length = norm(vec_add(p["end_m"], vec_mul(p["start_m"], -1.0)))
        if not (LENGTH_MIN := 0.0) < length <= 100.0:
            err("start_m and end_m must define a length in (0, 100] m")
        if kind == "tube":
            od, wall = p["outer_diameter_m"], p["wall_thickness_m"]
            if not (0 < od <= 100.0) or not (0.0005 <= wall) or not (od > 2.0 * wall):
                err("tube requires 0.0005 <= wall < outer_diameter/2")
        else:
            if not (0 < p["diameter_m"] <= 100.0):
                err("rod diameter must be in (0, 100] m")
    elif kind == "wheel":
        D, W, Dr, t = (p["outer_diameter_m"], p["width_m"], p["rim_diameter_m"], p["tire_thickness_m"])
        ri_d, rh_d = p["rim_inner_diameter_m"], p["hub_diameter_m"]
        rim_w, hub_w, sd = p["rim_width_m"], p["hub_width_m"], p["spoke_depth_m"]
        n, sw = p["spoke_count"], p["spoke_width_m"]
        if not (D > Dr > ri_d > rh_d > 0 and W > 0):
            err("wheel diameters must satisfy D > rim > rim_inner > hub > 0 and width > 0")
        elif not (t > 0 and t <= 0.8 * min((D - Dr) / 4.0, W / 2.0)):
            err("tire_thickness_m exceeds 0.8*min((D-Dr)/4, W/2)")
        if not (0 < rim_w <= W and 0 < hub_w <= rim_w and 0 < sd <= hub_w):
            err("wheel widths must satisfy 0 < spoke_depth <= hub_width <= rim_width <= width")
        if not (3 <= n <= 60) or not (sw > 0):
            err("spoke_count must be 3..60 and spoke_width_m > 0")
        if (ri_d - rh_d) / 2.0 + 1e-12 < max(sw, 0.002):
            err("spoke radial room is too small")
        if n >= 3 and 2.0 * math.pi * ((ri_d + rh_d) / 4.0) / n + 1e-12 < 1.1 * sw:
            err("spokes are too wide for their angular spacing")
    elif kind == "wing":
        cr, ct, span, tr = p["root_chord_m"], p["tip_chord_m"], p["semi_span_m"], p["thickness_ratio"]
        if not all(0 < v <= 100 for v in (cr, ct, span)):
            err("chords and span must be in (0, 100] m")
        if not (-15 <= p["sweep_deg"] <= 75 and -15 <= p["dihedral_deg"] <= 15):
            err("sweep or dihedral out of range")
        if p["side"] not in (-1, 1):
            err("side must be -1 or 1")
        if not (0.03 <= tr <= 0.30):
            err("thickness_ratio out of range")
        if not (0.0005 <= p["skin_thickness_m"]):
            err("skin_thickness_m must be at least 0.0005")
        elif 2.0 * p["skin_thickness_m"] / tr > 0.8 * min(cr, ct) + 1e-12:
            err("wing skin leaves no inner section at tip")
    elif kind == "fuselage":
        L, w0, h0, w1, h1, t = (p["length_m"], p["start_width_m"], p["start_height_m"],
                                p["end_width_m"], p["end_height_m"], p["wall_thickness_m"])
        if not all(v > 0 for v in (L, w0, h0, w1, h1)):
            err("fuselage dimensions must be positive")
        if not (0.0005 <= t) or L > 100.0:
            err("fuselage wall must be >= 0.0005 and length <= 100")
        if min(w0, h0, w1, h1) <= 2 * t + 0.002 + 1e-12:
            err("fuselage section is too small for wall thickness")
    elif kind == "nacelle":
        L, d0, d1, t = p["length_m"], p["inlet_diameter_m"], p["outlet_diameter_m"], p["wall_thickness_m"]
        if not all(v > 0 for v in (L, d0, d1)) or L > 100.0:
            err("nacelle dimensions must be positive and length <= 100")
        if not (0.0005 <= t) or min(d0, d1) <= 2 * t + 0.002 + 1e-12:
            err("nacelle wall or diameter invalid")


def local_corners(kind, p):
    if kind == "box":
        sx, sy, sz = p["size_m"]
        xs, ys, zs = (-sx / 2.0, sx / 2.0), (-sy / 2.0, sy / 2.0), (-sz / 2.0, sz / 2.0)
    elif kind == "wheel":
        D, W = p["outer_diameter_m"], p["width_m"]
        xs, ys, zs = (-D / 2.0, D / 2.0), (-W / 2.0, W / 2.0), (-D / 2.0, D / 2.0)
    elif kind == "plate":
        L, W, T = p["length_m"], p["width_m"], p["thickness_m"]
        xs, ys, zs = (0.0, L), (0.0, W), (0.0, T)
    else:
        raise ValueError(f"no corner bounds for {kind}")
    return [(x, y, z) for x in xs for y in ys for z in zs]


def assembly_bounds(spec):
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    low_owner = [""] * 3
    high_owner = [""] * 3
    for c in spec["components"]:
        kind, p, cid = c["kind"], c["parameters"], c["id"]
        pos, rot, pat = c["position_m"], c["rotation_deg"], c["pattern"]
        for i in range(pat["count"]):
            shift = vec_mul(pat["offset_m"], i)
            owner = cid if pat["count"] == 1 else f"{cid}#{i}"
            if kind in ("tube", "rod"):
                s = vec_add(p["start_m"], shift)
                e = vec_add(p["end_m"], shift)
                d = vec_add(e, vec_mul(s, -1.0))
                L = norm(d)
                u = [q / L for q in d]
                mid = [(s[a] + e[a]) / 2.0 for a in range(3)]
                r = p["outer_diameter_m"] / 2.0 if kind == "tube" else p["diameter_m"] / 2.0
                half = [abs(u[a]) * L / 2.0 + r * math.sqrt(max(0.0, 1.0 - u[a] * u[a])) for a in range(3)]
                c_lo = [mid[a] - half[a] for a in range(3)]
                c_hi = [mid[a] + half[a] for a in range(3)]
            else:
                corners = local_corners(kind, p)
                pos_i = vec_add(pos, shift)
                pts = [vec_add(rotate(v, rot), pos_i) for v in corners]
                c_lo = [min(q[a] for q in pts) for a in range(3)]
                c_hi = [max(q[a] for q in pts) for a in range(3)]
            for a in range(3):
                if c_lo[a] < lo[a]:
                    lo[a], low_owner[a] = c_lo[a], owner
                if c_hi[a] > hi[a]:
                    hi[a], high_owner[a] = c_hi[a], owner
    return lo, hi, low_owner, high_owner


def component_aabb(c, index=0):
    """Return the axis-aligned bounds of one component instance."""
    kind, p = c["kind"], c["parameters"]
    shift = vec_mul(c["pattern"]["offset_m"], index)
    if kind in ("tube", "rod"):
        s = vec_add(p["start_m"], shift)
        e = vec_add(p["end_m"], shift)
        d = vec_add(e, vec_mul(s, -1.0))
        L = norm(d)
        u = [q / L for q in d]
        mid = [(s[a] + e[a]) / 2.0 for a in range(3)]
        r = p["outer_diameter_m"] / 2.0 if kind == "tube" else p["diameter_m"] / 2.0
        half = [abs(u[a]) * L / 2.0 + r * math.sqrt(max(0.0, 1.0 - u[a] * u[a])) for a in range(3)]
        return [mid[a] - half[a] for a in range(3)], [mid[a] + half[a] for a in range(3)]
    corners = local_corners(kind, p)
    pos_i = vec_add(c["position_m"], shift)
    pts = [vec_add(rotate(v, c["rotation_deg"]), pos_i) for v in corners]
    return [min(q[a] for q in pts) for a in range(3)], [max(q[a] for q in pts) for a in range(3)]


def aabb_gap(a, b):
    """Euclidean gap between two axis-aligned boxes; zero when they overlap or touch."""
    a_lo, a_hi = a
    b_lo, b_hi = b
    total = 0.0
    for axis in range(3):
        gap = max(0.0, a_lo[axis] - b_hi[axis], b_lo[axis] - a_hi[axis])
        total += gap * gap
    return math.sqrt(total)


def validate_joints(spec, comps, errors):
    """Validate optional joints against the Rust JointSpec contract and tree."""
    joints = spec.get("joints", [])
    if not isinstance(joints, list):
        errors.append("joints must be a list")
        return
    if len(joints) > 2000:
        errors.append("joints count must be at most 2000")
    by_id = {c["id"]: c for c in comps if isinstance(c, dict) and isinstance(c.get("id"), str)}
    seen_ids = set()
    seen_children = {}
    overrides = {}
    for index, joint in enumerate(joints):
        label = f"joints[{index}]"
        if not isinstance(joint, dict):
            errors.append(f"{label}: must be an object")
            continue
        jid = joint.get("id")
        if isinstance(jid, str):
            label = f"joints[{index}] '{jid}'"
        keys = set(joint)
        missing = JOINT_KEYS_REQUIRED - keys
        extra = keys - JOINT_KEYS_REQUIRED - JOINT_KEYS_OPTIONAL
        if missing:
            errors.append(f"{label}: missing keys {sorted(missing)}")
        if extra:
            errors.append(f"{label}: unknown keys {sorted(extra)}")
        if not isinstance(jid, str) or not JOINT_RE.match(jid):
            errors.append(f"{label}: id must match 2..64 lowercase ASCII letters/digits/._-")
        elif jid in seen_ids:
            errors.append(f"{label}: duplicate joint id")
        else:
            seen_ids.add(jid)
        jtype = joint.get("type")
        if jtype not in JOINT_TYPES:
            errors.append(f"{label}: invalid type {jtype!r}")
            continue
        moving = jtype != "fixed"
        axis = joint.get("axis")
        lower, upper = joint.get("lower_limit"), joint.get("upper_limit")
        if jtype in ("revolute", "prismatic", "cylindrical"):
            if not is_vec3(axis) or norm(axis) <= 1e-12:
                errors.append(f"{label}: axis must be a non-zero finite 3-vector")
            if not is_num(lower) or not is_num(upper):
                errors.append(f"{label}: lower_limit and upper_limit are required finite numbers")
            elif not lower < upper:
                errors.append(f"{label}: lower_limit must be less than upper_limit")
            elif jtype == "prismatic":
                if abs(lower) > 100.0 or abs(upper) > 100.0 or upper - lower > 100.0:
                    errors.append(f"{label}: prismatic limits must be within [-100, 100] m and range at most 100 m")
            elif abs(lower) > TWO_PI or abs(upper) > TWO_PI or upper - lower > TWO_PI + 1e-12:
                errors.append(f"{label}: {jtype} limits must be within [-2*pi, 2*pi] and range at most 2*pi")
        else:
            if lower is not None or upper is not None:
                errors.append(f"{label}: limits are not allowed for {jtype} joints")
            if axis is not None and (not is_vec3(axis) or norm(axis) <= 1e-12):
                errors.append(f"{label}: axis must be a non-zero finite 3-vector when present")
        cid = joint.get("component_id")
        if cid not in by_id:
            errors.append(f"{label}: component_id {cid!r} does not exist")
            continue
        child = by_id[cid]
        child_count = child["pattern"]["count"]
        cidx = joint.get("component_index", 0)
        if isinstance(cidx, bool) or not isinstance(cidx, int) or not (0 <= cidx < child_count):
            errors.append(f"{label}: component_index {cidx!r} out of range for {cid} (count {child_count})")
            continue
        child_key = (cid, cidx)
        if child_key in seen_children:
            errors.append(f"{label}: child instance {cid}#{cidx} already has joint {seen_children[child_key]!r}")
        else:
            seen_children[child_key] = jid
        parent_id = joint.get("parent_id")
        parent_index = joint.get("parent_index")
        if parent_id is not None:
            if parent_id not in by_id:
                errors.append(f"{label}: parent_id {parent_id!r} does not exist")
                continue
            pcomp = by_id[parent_id]
            if pcomp.get("subsystem") != child.get("subsystem"):
                errors.append(f"{label}: parent {parent_id} is in a different subsystem")
                continue
            pidx = 0 if parent_index is None else parent_index
            if isinstance(pidx, bool) or not isinstance(pidx, int) or not (0 <= pidx < pcomp["pattern"]["count"]):
                errors.append(f"{label}: parent_index {pidx!r} out of range for {parent_id}")
                continue
            pnode = (parent_id, pidx)
        else:
            if parent_index is not None:
                errors.append(f"{label}: parent_index requires parent_id")
                continue
            hparent = child.get("parent")
            if hparent is None:
                if moving:
                    errors.append(f"{label}: moving joint on root component {cid!r} requires parent_id")
                    continue
                pnode = None
            else:
                if hparent not in by_id:
                    errors.append(f"{label}: hierarchy parent {hparent!r} does not exist")
                    continue
                pnode = (hparent, cidx % by_id[hparent]["pattern"]["count"])
        if pnode == child_key:
            errors.append(f"{label}: joint must not parent {cid}#{cidx} to itself")
            continue
        overrides[child_key] = pnode
    # Resolve the complete instance tree and reject cycles.
    nodes = [(c["id"], i) for c in comps if isinstance(c, dict) and isinstance(c.get("id"), str)
             for i in range(c["pattern"]["count"])]
    parent_map = {}
    for cid, idx in nodes:
        if (cid, idx) in overrides:
            parent_map[(cid, idx)] = overrides[(cid, idx)]
        else:
            c = by_id[cid]
            hparent = c.get("parent")
            parent_map[(cid, idx)] = None if hparent is None else (hparent, idx % by_id[hparent]["pattern"]["count"])
    reported = set()
    for start in nodes:
        path, seen = [], set()
        cur = start
        while cur is not None and cur not in seen:
            seen.add(cur)
            path.append(cur)
            cur = parent_map.get(cur)
        if cur is not None:
            cycle = path[path.index(cur):] + [cur]
            key = tuple(sorted(cycle))
            if key not in reported:
                reported.add(key)
                errors.append("joints: kinematic parent cycle detected (" + " -> ".join(f"{c}#{i}" for c, i in cycle) + ")")


ATTACHMENT_CHECKS = {
    "bicycle": [
        ("drivetrain.pedal_reflector_right", "drivetrain.pedal_right", 0.01),
        ("drivetrain.pedal_reflector_left", "drivetrain.pedal_left", 0.01),
        ("brakes.brake_pad_front", "brakes.caliper_front", 0.01),
        ("brakes.brake_pad_rear", "brakes.caliper_rear", 0.01),
        ("frame.headset_upper", "frame.head_tube", 0.01),
        ("frame.headset_lower", "frame.head_tube", 0.01),
    ],
    "car": [
        ("steering.wheel_ring", "steering.column", 0.01),
        ("steering.wheel_spoke_0", "steering.wheel_ring", 0.01),
        ("steering.wheel_spoke_1", "steering.wheel_ring", 0.01),
        ("steering.wheel_spoke_2", "steering.wheel_ring", 0.01),
        ("suspension.rear_anti_roll_bar", "suspension.rear_link_left", 0.01),
        ("suspension.rear_anti_roll_bar", "suspension.rear_link_right", 0.01),
        ("brakes.rear_left_caliper", "brakes.rear_left_rotor", 0.01),
        ("brakes.rear_right_caliper", "brakes.rear_right_rotor", 0.01),
        ("brakes.front_left_wheel_speed_sensor", "brakes.front_left_rotor", 0.01),
        ("brakes.rear_right_wheel_speed_sensor", "brakes.rear_right_rotor", 0.01),
        ("body.brake_booster", "body.brake_master_cylinder", 0.01),
        ("body.brake_fluid_reservoir", "body.brake_master_cylinder", 0.01),
    ],
    "truck": [
        ("exhaust.connector", "exhaust.muffler", 0.01),
        ("exhaust.connector", "exhaust.stack", 0.06),
        ("powertrain.dipstick", "powertrain.engine_block", 0.01),
        ("electrical.battery_cable_left", "electrical.battery_left", 0.02),
        ("brakes.rear_outer_left_caliper", "brakes.rear_outer_left_rotor", 0.01),
        ("brakes.rear_outer_right_caliper", "brakes.rear_outer_right_rotor", 0.01),
        ("brakes.rear_inner_left_caliper", "brakes.rear_inner_left_rotor", 0.01),
        ("brakes.rear_inner_right_caliper", "brakes.rear_inner_right_rotor", 0.01),
    ],
}


def check_spec(spec):
    errors = []
    top_required = {"schema", "assembly_id", "vehicle_class", "designation", "description", "envelope_m", "mass_budget_kg", "components"}
    top_allowed = top_required | {"joints"}
    if (top_required - set(spec)) or (set(spec) - top_allowed):
        errors.append(f"top-level keys mismatch: missing {sorted(top_required - set(spec))}, extra {sorted(set(spec) - top_allowed)}")
        return errors, {}
    if spec["schema"] != SPEC_SCHEMA:
        errors.append("bad schema")
    cls = spec["vehicle_class"]
    if cls not in FAMILY:
        errors.append("bad vehicle_class")
        return errors, {}
    if not isinstance(spec["assembly_id"], str) or not ASSY_RE.match(spec["assembly_id"]):
        errors.append("bad assembly_id")
    if not isinstance(spec["designation"], str) or not (1 <= len(spec["designation"]) <= 120):
        errors.append("bad designation")
    if not isinstance(spec["description"], str) or not (1 <= len(spec["description"]) <= 500):
        errors.append("bad description")
    env = spec["envelope_m"]
    if not isinstance(env, dict) or set(env) != {"length", "width", "height"} or not all(is_num(v) for v in env.values()):
        errors.append("envelope_m must have finite length, width, height")
        return errors, {}
    for axis, (lo, hi) in FAMILY[cls]["limits"].items():
        if not (lo <= env[axis] <= hi):
            errors.append(f"envelope {axis}={env[axis]} outside class limits [{lo}, {hi}]")
    if not is_num(spec["mass_budget_kg"]) or not (0 < spec["mass_budget_kg"] <= 700000):
        errors.append("mass_budget_kg out of range")
    comps = spec["components"]
    if not isinstance(comps, list) or not comps or len(comps) > 5000:
        errors.append("components must be a list with 1..5000 base entries")
        return errors, {}
    seen = set()
    for c in comps:
        validate_component(c, errors)
        if isinstance(c, dict) and c.get("id") in seen:
            errors.append(f"duplicate component id {c.get('id')}")
        if isinstance(c, dict) and isinstance(c.get("id"), str):
            seen.add(c["id"])
    ids = {c["id"]: c for c in comps if isinstance(c, dict) and isinstance(c.get("id"), str)}
    roots_by_sub = {}
    parent_links = 0
    max_depth = 0
    for c in comps:
        if not isinstance(c, dict) or not isinstance(c.get("id"), str):
            continue
        sub = c.get("subsystem")
        parent = c.get("parent")
        if parent is None:
            if sub in roots_by_sub:
                errors.append(f"subsystem {sub!r} has multiple roots: {roots_by_sub[sub]} and {c['id']}")
            else:
                roots_by_sub[sub] = c["id"]
        else:
            if parent == c["id"]:
                errors.append(f"{c['id']}: parent cannot be itself")
            elif parent not in ids:
                errors.append(f"{c['id']}: parent {parent!r} does not exist")
            elif ids[parent].get("subsystem") != sub:
                errors.append(f"{c['id']}: parent {parent!r} is in a different subsystem")
            else:
                parent_links += 1
    for sub in sorted({c.get("subsystem") for c in comps if isinstance(c, dict)}):
        if sub and sub not in roots_by_sub:
            errors.append(f"subsystem {sub!r} has no root component")
    for c in comps:
        if not isinstance(c, dict) or not isinstance(c.get("id"), str):
            continue
        path = set()
        cur = c
        depth = 0
        while True:
            if cur["id"] in path:
                errors.append(f"parent cycle involving {cur['id']}")
                break
            path.add(cur["id"])
            parent = cur.get("parent")
            if parent is None or parent not in ids:
                break
            cur = ids[parent]
            depth += 1
        max_depth = max(max_depth, depth)
    plates = [c for c in comps if isinstance(c, dict) and c.get("kind") == "plate"]
    if len(plates) != 1:
        errors.append(f"expected exactly one plate qualification bracket, found {len(plates)}")
    else:
        plate = plates[0]
        if plate.get("material_id") != "steel_1018_nominal":
            errors.append("plate bracket material_id must be steel_1018_nominal")
        if plate.get("parameters") != PLATE_BRACKET_PARAMS:
            errors.append("plate bracket parameters do not match the qualification plate contract")
        if plate.get("name") != "Mounting plate bracket":
            errors.append("plate bracket name must be 'Mounting plate bracket'")
        if "mounting_plate" not in str(plate.get("id", "")):
            errors.append("plate bracket id must include 'mounting_plate'")
        if plate.get("part_number") != PLATE_BRACKET_PART_NUMBERS[cls]:
            errors.append(f"plate bracket part_number must be {PLATE_BRACKET_PART_NUMBERS[cls]}")
        if plate.get("pattern", {}).get("count") != 1:
            errors.append("plate bracket pattern count must be 1")
        if any(abs(v) > 1e-12 for v in plate.get("rotation_deg", [0, 0, 0])):
            errors.append("plate bracket rotation_deg must be zero")
        if not plate.get("parent"):
            errors.append("plate bracket must have a parent in an existing subsystem")
    if not errors:
        validate_joints(spec, comps, errors)
    if errors:
        return errors, {}
    instances = sum(c["pattern"]["count"] for c in comps)
    fam = FAMILY[cls]
    if not (fam["min_instances"] <= instances <= 5000):
        errors.append(f"expanded instance count {instances} outside [{fam['min_instances']}, 5000]")
    subs = {c["subsystem"] for c in comps}
    missing = [s for s in fam["subsystems"] if s not in subs]
    if missing:
        errors.append(f"missing required subsystems {missing}")
    volume = 0.0
    mass = 0.0
    for c in comps:
        v = unit_volume(c["kind"], c["parameters"])
        if not math.isfinite(v) or v <= 0:
            errors.append(f"{c['id']}: non-positive unit volume {v}")
            continue
        v *= c["pattern"]["count"]
        volume += v
        mass += v * DENSITY[c["material_id"]]
    if mass > spec["mass_budget_kg"]:
        errors.append(f"mass {mass:.3f} kg exceeds budget {spec['mass_budget_kg']} kg")
    lo, hi, low_owner, high_owner = assembly_bounds(spec)
    ext = [hi[a] - lo[a] for a in range(3)]
    names = ["length", "width", "height"]
    targets = [env["length"], env["width"], env["height"]]
    tol_inside = 1e-6
    if abs(lo[0]) > tol_inside or abs(lo[2]) > tol_inside:
        errors.append(f"assembly leaves envelope at x/z min: xmin={lo[0]:.6f} ({low_owner[0]}), zmin={lo[2]:.6f} ({low_owner[2]})")
    if abs(lo[1] + env["width"] / 2.0) > tol_inside:
        errors.append(f"y min {lo[1]:.6f} ({low_owner[1]}) != -W/2 {-env['width']/2:.6f}")
    if abs(hi[0] - env["length"]) > tol_inside:
        errors.append(f"x max {hi[0]:.6f} ({high_owner[0]}) != length {env['length']}")
    if abs(hi[1] - env["width"] / 2.0) > tol_inside:
        errors.append(f"y max {hi[1]:.6f} ({high_owner[1]}) != W/2 {env['width']/2:.6f}")
    if abs(hi[2] - env["height"]) > tol_inside:
        errors.append(f"z max {hi[2]:.6f} ({high_owner[2]}) != height {env['height']}")
    for a in range(3):
        if abs(ext[a] - targets[a]) / targets[a] > 0.005:
            errors.append(f"extent {names[a]}={ext[a]:.6f} differs from envelope {targets[a]} by more than 0.5%")
    for child_id, parent_id, tolerance in ATTACHMENT_CHECKS.get(cls, []):
        if child_id not in ids or parent_id not in ids:
            errors.append(f"attachment check missing component: {child_id} or {parent_id}")
            continue
        gap = aabb_gap(component_aabb(ids[child_id]), component_aabb(ids[parent_id]))
        if gap > tolerance + 1e-12:
            errors.append(f"attachment check {child_id} to {parent_id}: gap {gap:.4f} m exceeds {tolerance:.4f} m")
    errors.extend(validate_fastener_schedule(spec, build_fastener_schedule(spec)))
    summary = {
        "component_types": len(comps), "instances": instances, "volume_m3": volume, "mass_kg": mass,
        "bounds_m": {"x": [lo[0], hi[0]], "y": [lo[1], hi[1]], "z": [lo[2], hi[2]]},
        "extents_m": {names[a]: ext[a] for a in range(3)}, "subsystems": sorted(subs),
        "subsystem_counts": {s: sum(c["pattern"]["count"] for c in comps if c["subsystem"] == s) for s in sorted(subs)},
        "hierarchy": {"roots": len(roots_by_sub), "parent_links": parent_links, "max_depth": max_depth},
        "joints": len(spec.get("joints", [])),
        "joint_types": {t: sum(1 for j in spec.get("joints", []) if j.get("type") == t)
                        for t in sorted({j.get("type") for j in spec.get("joints", [])})},
        "plate_component": plates[0]["id"] if plates else None,
    }
    return errors, summary


# ---------------------------------------------------------------------------
# Bicycle
# ---------------------------------------------------------------------------

BICYCLE_ROOTS = {"wheels": "wheels.rear_axle"}
BICYCLE_PARENTS = {
    "frame.stem": "frame.fork_crown",
    "frame.fork_crown": "frame.head_tube",
    "frame.fork_blade_left": "frame.fork_crown",
    "frame.fork_blade_right": "frame.fork_crown",
    "frame.fender_stay_front_left": "frame.fork_blade_left",
    "frame.fender_stay_front_right": "frame.fork_blade_right",
    "frame.fender_stay_bolt_left": "frame.fork_blade_left",
    "frame.fender_stay_bolt_right": "frame.fork_blade_right",
    "frame.top_tube": "frame.head_tube",
    "frame.down_tube": "frame.head_tube",
    "frame.seat_tube": "frame.down_tube",
    "frame.seat_post": "frame.seat_tube",
    "frame.bottom_bracket": "frame.down_tube",
    "frame.kickstand": "frame.bottom_bracket",
    "frame.chain_stay_left": "frame.bottom_bracket",
    "frame.chain_stay_right": "frame.bottom_bracket",
    "frame.seat_stay_left": "frame.seat_tube",
    "frame.seat_stay_right": "frame.seat_tube",
    "frame.rear_dropout_left": "frame.chain_stay_left",
    "frame.rear_dropout_right": "frame.chain_stay_right",
    "frame.rack_strut_left": "frame.rear_dropout_left",
    "frame.rack_strut_right": "frame.rear_dropout_right",
    "frame.rack_platform": "frame.rack_strut_left",
    "frame.rack_bolt_0": "frame.rack_platform",
    "frame.rack_bolt_washer": "frame.rack_platform",
    "frame.fender_rear_top": "frame.rack_platform",
    "frame.fender_rear_front": "frame.fender_rear_top",
    "frame.fender_rear_back": "frame.fender_rear_top",
    "frame.fender_stay_rear_left": "frame.fender_rear_top",
    "frame.fender_stay_rear_right": "frame.fender_rear_top",
    "frame.fender_front_top": "frame.fork_crown",
    "frame.fender_front_rear": "frame.fender_front_top",
    "frame.fender_front_front": "frame.fender_front_top",
    "frame.mounting_plate": "frame.bottom_bracket",
    "wheels.rear_wheel": "wheels.rear_axle",
    "wheels.front_axle": "wheels.rear_axle",
    "wheels.front_wheel": "wheels.front_axle",
    "cockpit.grip_left": "cockpit.handlebar",
    "cockpit.grip_right": "cockpit.handlebar",
    "cockpit.bell": "cockpit.handlebar",
    "cockpit.reflector_left": "cockpit.grip_left",
    "cockpit.reflector_right": "cockpit.grip_right",
    "cockpit.seat_clamp": "cockpit.handlebar",
    "cockpit.seat_clamp_bolt": "cockpit.seat_clamp",
    "cockpit.saddle": "cockpit.seat_clamp",
    "cockpit.saddle_nose": "cockpit.saddle",
    "cockpit.saddle_rail_left": "cockpit.saddle",
    "cockpit.saddle_rail_right": "cockpit.saddle",
    "cockpit.headlight_housing": "cockpit.handlebar",
    "cockpit.headlight_lens": "cockpit.headlight_housing",
    "cockpit.taillight_housing": "cockpit.handlebar",
    "cockpit.taillight_lens": "cockpit.taillight_housing",
    "drivetrain.chainring_bolt_0": "drivetrain.chainring",
    "drivetrain.chainring_bolt_1": "drivetrain.chainring",
    "drivetrain.chainring_bolt_2": "drivetrain.chainring",
    "drivetrain.chainring_bolt_3": "drivetrain.chainring",
    "drivetrain.crank_left": "drivetrain.chainring",
    "drivetrain.crank_right": "drivetrain.chainring",
    "drivetrain.pedal_left": "drivetrain.crank_left",
    "drivetrain.pedal_right": "drivetrain.crank_right",
    "drivetrain.cassette": "drivetrain.derailleur_hanger",
    "drivetrain.rear_derailleur": "drivetrain.chainring",
    "drivetrain.jockey_upper": "drivetrain.rear_derailleur",
    "drivetrain.jockey_lower": "drivetrain.rear_derailleur",
    "drivetrain.derailleur_hanger": "drivetrain.rear_derailleur",
    "drivetrain.front_derailleur": "drivetrain.chainring",
    "drivetrain.chain_top": "drivetrain.front_derailleur",
    "drivetrain.chain_bottom": "drivetrain.front_derailleur",
    "wheels.front_brake_disc": "wheels.rear_brake_disc",
    "brakes.caliper_rear": "wheels.rear_brake_disc",
    "brakes.caliper_front": "wheels.front_brake_disc",
    "brakes.lever_left": "wheels.rear_brake_disc",
    "brakes.lever_right": "wheels.rear_brake_disc",
    "brakes.cable_front": "brakes.caliper_front",
    "brakes.cable_rear_upper": "brakes.caliper_rear",
    "brakes.cable_rear_lower": "brakes.cable_rear_upper",
    "brakes.caliper_bolt_front": "brakes.caliper_front",
    "brakes.caliper_bolt_rear": "brakes.caliper_rear",
    "brakes.brake_pad_front": "brakes.caliper_front",
    "brakes.brake_pad_rear": "brakes.caliper_rear",
    "frame.headset_upper": "frame.head_tube",
    "frame.headset_lower": "frame.head_tube",
    "drivetrain.pedal_reflector_right": "drivetrain.pedal_right",
    "drivetrain.pedal_reflector_left": "drivetrain.pedal_left",
}
BICYCLE_JOINTS = [
    revolute("wheel_rear_spin", "wheels.rear_wheel", "wheels.rear_axle", [0, 1, 0], -3.14, 3.14),
    revolute("wheel_front_spin", "wheels.front_wheel", "wheels.front_axle", [0, 1, 0], -3.14, 3.14),
    revolute("fork_steer", "frame.fork_crown", "frame.head_tube", [0, 0, 1], -0.4, 0.4),
    revolute("crank_right_spin", "drivetrain.crank_right", "drivetrain.chainring", [0, 1, 0], -3.14, 3.14),
    revolute("pedal_left_tilt", "drivetrain.pedal_left", "drivetrain.crank_left", [0, 1, 0], -0.8, 0.8),
    revolute("pedal_right_tilt", "drivetrain.pedal_right", "drivetrain.crank_right", [0, 1, 0], -0.8, 0.8),
    revolute("cassette_spin", "drivetrain.cassette", "drivetrain.derailleur_hanger", [0, 1, 0], -3.14, 3.14),
    revolute("jockey_upper_spin", "drivetrain.jockey_upper", "drivetrain.rear_derailleur", [0, 1, 0], -3.14, 3.14),
    revolute("kickstand_fold", "frame.kickstand", "frame.bottom_bracket", [1, 0, 0], -1.5, 0.0),
]


def build_bicycle():
    b = Builder(
        "BIKE", "bicycle-city-01", "bicycle",
        "City bicycle concept, 1.80 m long",
        "Diamond-frame city bicycle with 700c wheels, 24 spokes per wheel, drivetrain, brakes, lights, rack, and fenders.",
        (1.80, 0.62, 1.10), 20.0,
    )
    AL, ST, CF, GL, RB, FO, CU = (
        "aluminum_6061_t6", "steel_1018_nominal", "carbon_fiber_epoxy", "glass_laminated",
        "rubber_tire", "seat_foam", "copper_wire",
    )
    # Wheels and axles. Outer tire envelopes set x=[0,1.80] and z min=0.
    # Parts that share the wheel axis use disjoint y bands so no solid passes
    # through another: the axle stubs stop 1 mm short of the hub, rotor and
    # cassette, and every frame member lands short of the axle.
    wp = wheel_params(0.68, 0.035, 0.60, 0.004, 0.012, 0.585, 0.055, 0.010, 24, 0.003, 0.003)
    for tag, x in (("rear", 0.34), ("front", 1.46)):
        b.wheel(f"wheels.{tag}_wheel", f"{tag.title()} wheel, 700c, 24 spokes", "wheels", RB, wp, (x, 0.0, 0.34))
        b.rod(f"wheels.{tag}_axle", f"{tag.title()} axle stub", "wheels", ST,
              (x, 0.011, 0.34), (x, 0.082, 0.34), 0.014, count=2, offset=(0, -0.093, 0))
        b.rod(f"wheels.{tag}_brake_disc", f"{tag.title()} brake rotor", "brakes", ST,
              (x, -0.010, 0.34), (x, -0.008, 0.34), 0.16)
    # Frame (all tubes in assembly coordinates). Every tube ends short of the
    # member it meets so tube ends never enter another solid.
    b.tube("frame.head_tube", "Head tube", "frame", AL, (1.34, 0, 0.78), (1.30, 0, 0.92), 0.040, 0.003)
    b.tube("frame.top_tube", "Top tube", "frame", AL, (0.66, 0, 0.858), (1.27, 0, 0.880), 0.035, 0.002)
    b.tube("frame.down_tube", "Down tube", "frame", AL, (0.756, 0, 0.328), (1.304, 0, 0.747), 0.040, 0.002)
    b.tube("frame.seat_tube", "Seat tube", "frame", AL, (0.712, 0, 0.344), (0.625, 0, 0.84), 0.036, 0.002)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.tube(f"frame.chain_stay_{side}", f"Chain stay, {side}", "frame", AL,
               (0.72, s * 0.045, 0.30), (0.375, s * 0.056, 0.320), 0.022, 0.002)
        b.tube(f"frame.seat_stay_{side}", f"Seat stay, {side}", "frame", AL,
               (0.62, s * 0.035, 0.845), (0.375, s * 0.052, 0.356), 0.018, 0.002)
        b.tube(f"frame.fork_blade_{side}", f"Fork blade, {side}", "frame", AL,
               (1.37, s * 0.055, 0.735), (1.425, s * 0.055, 0.375), 0.024, 0.002)
        b.box(f"frame.rear_dropout_{side}", f"Rear dropout, {side}", "frame", AL,
              (0.060, 0.012, 0.070), (0.34, s * 0.088, 0.34))
        b.rod(f"frame.rack_strut_{side}", f"Rack stay, {side}", "frame", ST,
              (0.12, s * 0.060, 0.690), (0.34, s * 0.070, 0.37), 0.010)
    b.box("frame.fork_crown", "Fork crown", "frame", AL, (0.055, 0.135, 0.012), (1.362, 0, 0.76))
    b.tube("frame.seat_post", "Seat post", "frame", AL, (0.618, 0, 0.878), (0.58, 0, 1.045), 0.026, 0.002)
    b.tube("frame.stem", "Handlebar stem", "frame", AL, (1.296, 0, 0.945), (1.285, 0, 0.986), 0.028, 0.003)
    b.rod("frame.bottom_bracket", "Bottom bracket shell", "frame", ST, (0.72, -0.034, 0.30), (0.72, 0.034, 0.30), 0.036)
    b.rod("frame.kickstand", "Kickstand", "frame", ST, (0.67, 0.075, 0.30), (0.58, 0.17, 0.13), 0.014)
    # Cockpit. Saddle top = 1.10 m; grip ends = +/-0.31 m width.
    b.tube("cockpit.handlebar", "Handlebar", "cockpit", AL, (1.28, -0.24, 1.02), (1.28, 0.24, 1.02), 0.028, 0.003)
    b.tube("cockpit.grip_left", "Left grip", "cockpit", RB, (1.28, -0.31, 1.02), (1.28, -0.242, 1.02), 0.032, 0.003)
    b.tube("cockpit.grip_right", "Right grip", "cockpit", RB, (1.28, 0.31, 1.02), (1.28, 0.242, 1.02), 0.032, 0.003)
    b.box("cockpit.saddle", "Saddle", "cockpit", FO, (0.25, 0.14, 0.030), (0.58, 0, 1.085))
    b.box("cockpit.saddle_nose", "Saddle nose", "cockpit", FO, (0.14, 0.055, 0.028), (0.776, 0, 1.082))
    b.box("cockpit.seat_clamp", "Seat clamp", "cockpit", AL, (0.04, 0.05, 0.010), (0.58, 0, 1.060))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"cockpit.saddle_rail_{side}", f"Saddle rail, {side}", "cockpit", ST,
              (0.50, s * 0.036, 1.066), (0.66, s * 0.036, 1.066), 0.007)
        b.box(f"cockpit.reflector_{side}", f"Fork reflector, {side}", "cockpit", GL,
              (0.012, 0.035, 0.025), (1.365, s * 0.13, 0.60))
    b.rod("cockpit.bell", "Bell", "cockpit", AL, (1.24, 0.15, 1.045), (1.24, 0.18, 1.045), 0.035)
    b.box("cockpit.headlight_housing", "Headlight housing", "cockpit", AL, (0.030, 0.06, 0.04), (1.745, 0, 0.80))
    b.box("cockpit.headlight_lens", "Headlight lens", "cockpit", GL, (0.020, 0.05, 0.035), (1.79, 0, 0.80))
    b.box("cockpit.taillight_housing", "Tail light housing", "cockpit", AL, (0.030, 0.06, 0.04), (0.063, 0, 0.74))
    b.box("cockpit.taillight_lens", "Tail light lens", "cockpit", GL, (0.012, 0.045, 0.03), (0.039, 0, 0.74))
    # Drivetrain. The chainring, chain runs, cranks, cassette and derailleur
    # sit in separate y bands with clearance between them.
    b.rod("drivetrain.chainring", "Chainring", "drivetrain", ST, (0.72, -0.075, 0.30), (0.72, -0.072, 0.30), 0.20)
    for i, angle in enumerate((0, 90, 180, 270)):
        a = math.radians(angle)
        x, z = 0.72 + 0.075 * math.cos(a), 0.30 + 0.075 * math.sin(a)
        b.rod(f"drivetrain.chainring_bolt_{i}", f"Chainring bolt {i}", "drivetrain", ST,
              (x, -0.081, z), (x, -0.077, z), 0.008)
    b.rod("drivetrain.crank_right", "Right crank arm", "drivetrain", AL, (0.72, 0.068, 0.30), (0.80, 0.068, 0.45), 0.018)
    b.rod("drivetrain.crank_left", "Left crank arm", "drivetrain", AL, (0.72, -0.088, 0.30), (0.64, -0.088, 0.15), 0.018)
    b.box("drivetrain.pedal_right", "Right pedal", "drivetrain", RB, (0.09, 0.075, 0.018), (0.80, 0.13, 0.45))
    b.box("drivetrain.pedal_left", "Left pedal", "drivetrain", RB, (0.09, 0.075, 0.018), (0.64, -0.14, 0.15))
    b.rod("drivetrain.cassette", "Cassette", "drivetrain", ST, (0.34, 0.008, 0.34), (0.34, 0.010, 0.34), 0.11)
    b.tube("drivetrain.chain_top", "Chain, upper run", "drivetrain", ST,
           (0.72, -0.066, 0.406), (0.36, -0.066, 0.406), 0.008, 0.001)
    b.tube("drivetrain.chain_bottom", "Chain, lower run", "drivetrain", ST,
           (0.72, -0.066, 0.20), (0.36, -0.066, 0.28), 0.008, 0.001)
    b.box("drivetrain.rear_derailleur", "Rear derailleur body", "drivetrain", AL,
          (0.025, 0.022, 0.08), (0.40, -0.094, 0.27))
    b.box("drivetrain.derailleur_hanger", "Derailleur hanger", "drivetrain", AL,
          (0.015, 0.006, 0.04), (0.36, -0.064, 0.31))
    b.rod("drivetrain.jockey_upper", "Upper jockey wheel", "drivetrain", RB,
          (0.43, -0.128, 0.31), (0.43, -0.112, 0.31), 0.04)
    b.rod("drivetrain.jockey_lower", "Lower jockey wheel", "drivetrain", RB,
          (0.38, -0.128, 0.24), (0.38, -0.112, 0.24), 0.04)
    b.box("drivetrain.front_derailleur", "Front derailleur", "drivetrain", AL,
          (0.04, 0.035, 0.06), (0.70, -0.100, 0.40))
    # Brakes. Each rotor and caliper pair is on the same side as its cable;
    # calipers sit just outside the rotor rim, and bolts sit just outside the
    # caliper, so no caliper or bolt overlaps a rotor or a wheel spoke.
    b.box("brakes.caliper_front", "Front disc caliper", "brakes", AL, (0.06, 0.028, 0.05), (1.572, 0.018, 0.34))
    b.box("brakes.caliper_rear", "Rear disc caliper", "brakes", AL, (0.06, 0.028, 0.05), (0.452, -0.018, 0.34))
    b.box("brakes.lever_left", "Left brake lever", "brakes", AL, (0.035, 0.018, 0.045), (1.305, -0.215, 0.982))
    b.box("brakes.lever_right", "Right brake lever", "brakes", AL, (0.035, 0.018, 0.045), (1.305, 0.215, 0.982))
    b.tube("brakes.cable_front", "Front brake cable", "brakes", ST,
           (1.305, 0.235, 0.982), (1.58, 0.022, 0.378), 0.006, 0.001)
    b.tube("brakes.cable_rear_upper", "Rear brake cable, upper", "brakes", ST,
           (1.305, -0.235, 0.982), (0.70, -0.10, 0.875), 0.006, 0.001)
    b.tube("brakes.cable_rear_lower", "Rear brake cable, lower", "brakes", ST,
           (0.70, -0.10, 0.860), (0.452, -0.022, 0.378), 0.006, 0.001)
    # Rack, fenders, fasteners.
    b.box("frame.rack_platform", "Rear rack platform", "frame", AL, (0.34, 0.14, 0.004), (0.25, 0, 0.72))
    b.rod("frame.rack_bolt_0", "Rack mounting bolt", "frame", ST,
          (0.10, 0.02, 0.735), (0.10, 0.05, 0.735), 0.008, count=4, offset=(0.09, 0, 0))
    # Fender panels follow the tire at a 0.36 m radius (20 mm radial clearance)
    # with short straight panels and clear gaps at each joint.
    fender_r = 0.36
    fender_angle = math.radians(36.0)
    dx = fender_r * math.sin(fender_angle)
    dz = fender_r * math.cos(fender_angle)
    for tag, xc in (("rear", 0.34), ("front", 1.46)):
        b.box(f"frame.fender_{tag}_top", f"{tag.title()} fender, top", "frame", AL,
              (0.18, 0.060, 0.006), (xc, 0, 0.34 + fender_r))
    b.box("frame.fender_rear_front", "Rear fender, front slope", "frame", AL,
          (0.16, 0.060, 0.006), (0.34 + dx, 0, 0.34 + dz), rotation=(0, 36, 0))
    b.box("frame.fender_rear_back", "Rear fender, rear slope", "frame", AL,
          (0.16, 0.060, 0.006), (0.34 - dx, 0, 0.34 + dz), rotation=(0, -36, 0))
    b.box("frame.fender_front_rear", "Front fender, rear slope", "frame", AL,
          (0.16, 0.060, 0.006), (1.46 - dx, 0, 0.34 + dz), rotation=(0, -36, 0))
    b.box("frame.fender_front_front", "Front fender, front slope", "frame", AL,
          (0.16, 0.060, 0.006), (1.46 + dx, 0, 0.34 + dz), rotation=(0, 36, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"frame.fender_stay_rear_{side}", f"Rear fender stay, {side}", "frame", ST,
              (0.22, s * 0.045, 0.680), (0.34, s * 0.040, 0.37), 0.005)
        b.rod(f"frame.fender_stay_front_{side}", f"Front fender stay, {side}", "frame", ST,
              (1.25, s * 0.075, 0.680), (1.46, s * 0.075, 0.37), 0.005)
    # Additional typical components: disc brake pads, headset cups, pedal reflectors.
    b.box("brakes.brake_pad_front", "Front brake pad", "brakes", ST, (0.040, 0.0015, 0.040), (1.572, 0.00325, 0.34))
    b.box("brakes.brake_pad_rear", "Rear brake pad", "brakes", ST, (0.040, 0.001, 0.040), (0.452, -0.0035, 0.34))
    b.box("frame.headset_upper", "Headset upper bearing cup", "frame", ST, (0.025, 0.016, 0.030), (1.302, 0.032, 0.905), count=2, offset=(0, -0.064, 0))
    b.box("frame.headset_lower", "Headset lower bearing cup", "frame", ST, (0.025, 0.016, 0.030), (1.336, 0.032, 0.800), count=2, offset=(0, -0.064, 0))
    b.box("drivetrain.pedal_reflector_right", "Right pedal reflector", "drivetrain", GL, (0.040, 0.008, 0.012), (0.80, 0.174, 0.45))
    b.box("drivetrain.pedal_reflector_left", "Left pedal reflector", "drivetrain", GL, (0.040, 0.008, 0.012), (0.64, -0.185, 0.15))
    # Representative fastener families (bolts and washers, not a complete set).
    b.rod("brakes.caliper_bolt_front", "Front caliper mounting bolt", "brakes", ST,
          (1.606, 0.018, 0.355), (1.612, 0.018, 0.355), 0.006, count=2, offset=(0, 0, -0.03))
    b.rod("brakes.caliper_bolt_rear", "Rear caliper mounting bolt", "brakes", ST,
          (0.486, -0.018, 0.355), (0.492, -0.018, 0.355), 0.006, count=2, offset=(0, 0, -0.03))
    b.rod("cockpit.seat_clamp_bolt", "Seat clamp pinch bolt", "cockpit", ST,
          (0.58, 0.030, 1.058), (0.58, 0.060, 1.058), 0.006)
    b.rod("frame.rack_bolt_washer", "Rack mounting washer", "frame", ST,
          (0.10, 0.02, 0.724), (0.10, 0.02, 0.728), 0.016, count=4, offset=(0.09, 0, 0))
    b.rod("frame.fender_stay_bolt_left", "Front fender stay bolt, left", "frame", ST,
          (1.25, -0.070, 0.665), (1.25, -0.050, 0.665), 0.006)
    b.rod("frame.fender_stay_bolt_right", "Front fender stay bolt, right", "frame", ST,
          (1.25, 0.050, 0.665), (1.25, 0.070, 0.665), 0.006)
    add_road_detail_components(b, "bicycle")
    return finish_builder(b, "frame.mounting_plate", "frame", (0.84, -0.04, 0.32), "BIKE-PLT-001",
                          roots=BICYCLE_ROOTS, parents=BICYCLE_PARENTS, joints=BICYCLE_JOINTS)


# ---------------------------------------------------------------------------
# Car
# ---------------------------------------------------------------------------

CAR_WHEEL_POSITIONS = [("front_left", 0.95, -0.815), ("front_right", 0.95, 0.815),
                       ("rear_left", 3.75, -0.815), ("rear_right", 3.75, 0.815)]
CAR_AXLES = {"front_left": "wheels.front_axle", "front_right": "wheels.front_axle",
             "rear_left": "wheels.rear_axle", "rear_right": "wheels.rear_axle"}


def add_car_fasteners(b, ST):
    """Add representative lug, brake, hinge, subframe, seat and engine fasteners."""
    b.rod("wheels.front_axle", "Front axle beam", "wheels", ST, (0.95, -0.688, 0.33), (0.95, -0.50, 0.33), 0.05, count=2, offset=(0, 1.188, 0))
    b.rod("wheels.rear_axle", "Rear axle beam", "wheels", ST, (3.75, -0.688, 0.33), (3.75, -0.50, 0.33), 0.05, count=2, offset=(0, 1.188, 0))
    for tag, x, yw in CAR_WHEEL_POSITIONS:
        s = 1.0 if yw > 0 else -1.0
        for i in range(5):
            a = 2.0 * math.pi * i / 5.0 + math.pi / 10.0
            px, pz = x + 0.07 * math.cos(a), 0.33 + 0.07 * math.sin(a)
            b.rod(f"wheels.lug_bolt_{tag}_{i}", f"Wheel lug bolt, {tag.replace('_', ' ')} {i}", "wheels", ST,
                  (px, yw + s * 0.06, pz), (px, yw + s * 0.085, pz), 0.014)
        b.rod(f"brakes.caliper_bolt_{tag}", f"Caliper bolt set, {tag.replace('_', ' ')}", "brakes", ST,
              (x + 0.13, s * 0.6725, 0.487), (x + 0.13, s * 0.6725, 0.495), 0.006, count=2, offset=(0, 0, -0.17))
    b.rod("suspension.subframe_bolt_front", "Front subframe bolt", "suspension", ST,
          (1.45, -0.60, 0.26), (1.45, -0.60, 0.29), 0.012, count=2, offset=(0, 1.20, 0))
    b.rod("suspension.subframe_nut_front", "Front subframe nut", "suspension", ST,
          (1.40, -0.60, 0.295), (1.46, -0.60, 0.295), 0.020, count=2, offset=(0, 1.20, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"suspension.shock_bolt_rear_{side}", f"Rear shock bolt, {side}", "suspension", ST,
              (3.80, s * 0.66, 0.45), (3.80, s * 0.60, 0.45), 0.012)
        b.rod(f"cabin.seat_mount_bolt_front_{side}", f"Front seat mount bolt, {side}", "cabin", ST,
              (1.90, s * 0.62, 1.02), (1.90, s * 0.62, 1.06), 0.010)
        b.rod(f"body.hinge_bolt_front_{side}", f"Front door hinge bolt, {side}", "body", ST,
              (1.58, s * 0.891, 0.86), (1.58, s * 0.909, 0.86), 0.008, count=2, offset=(0, 0, -0.31))
        b.rod(f"body.hinge_bolt_rear_{side}", f"Rear door hinge bolt, {side}", "body", ST,
              (2.36, s * 0.891, 0.86), (2.36, s * 0.909, 0.86), 0.008, count=2, offset=(0, 0, -0.31))
        b.rod(f"powertrain.engine_mount_bolt_{side}", f"Engine mount bolt, {side}", "powertrain", ST,
              (1.20, s * 0.35, 0.46), (1.20, s * 0.35, 0.52), 0.012, count=2, offset=(0.20, 0, 0))


def car_hierarchy():
    roots = {"wheels": "wheels.front_axle"}
    p = {
        "body.floor_pan": "body.front_bumper",
        "body.rear_bumper": "body.floor_pan",
        "body.hood": "body.floor_pan",
        "body.trunk_lid": "body.floor_pan",
        "body.roof": "body.floor_pan",
        "body.sunroof_glass": "body.roof",
        "body.rear_window": "body.roof",
        "body.windshield": "body.roof",
        "body.wiper_left": "body.windshield",
        "body.wiper_right": "body.windshield",
        "body.roof_rail_left": "body.roof",
        "body.roof_rail_right": "body.roof",
        "body.a_pillar_left": "body.roof",
        "body.a_pillar_right": "body.roof",
        "body.b_pillar_left": "body.roof",
        "body.b_pillar_right": "body.roof",
        "body.c_pillar_left": "body.roof",
        "body.c_pillar_right": "body.roof",
        "body.sill_left": "body.floor_pan",
        "body.sill_right": "body.floor_pan",
        "body.front_fender_left": "body.floor_pan",
        "body.front_fender_right": "body.floor_pan",
        "body.rear_quarter_left": "body.floor_pan",
        "body.rear_quarter_right": "body.floor_pan",
        "body.front_door_left": "body.floor_pan",
        "body.front_door_right": "body.floor_pan",
        "body.rear_door_left": "body.floor_pan",
        "body.rear_door_right": "body.floor_pan",
        "body.grille": "body.front_bumper",
        "body.headlight_left": "body.front_bumper",
        "body.headlight_right": "body.front_bumper",
        "body.taillight_left": "body.rear_bumper",
        "body.taillight_right": "body.rear_bumper",
        "body.fuel_filler_door": "body.rear_quarter_right",
        "body.mounting_plate": "body.floor_pan",
        "wheels.front_left_wheel": "wheels.front_axle",
        "wheels.front_right_wheel": "wheels.front_axle",
        "wheels.rear_axle": "wheels.front_axle",
        "wheels.rear_left_wheel": "wheels.rear_axle",
        "wheels.rear_right_wheel": "wheels.rear_axle",
        "brakes.front_right_rotor": "brakes.front_left_rotor",
        "brakes.rear_left_rotor": "brakes.front_left_rotor",
        "brakes.rear_right_rotor": "brakes.front_left_rotor",
        "steering.tie_rod_left": "steering.rack",
        "steering.tie_rod_right": "steering.rack",
        "steering.column": "steering.rack",
        "steering.wheel_ring": "steering.column",
        "steering.wheel_spoke_0": "steering.wheel_ring",
        "steering.wheel_spoke_1": "steering.wheel_ring",
        "steering.wheel_spoke_2": "steering.wheel_ring",
        "body.brake_booster": "body.floor_pan",
        "body.brake_master_cylinder": "body.brake_booster",
        "body.brake_fluid_reservoir": "body.brake_master_cylinder",
        "cabin.brake_pedal": "cabin.dashboard",
        "cabin.brake_pedal_pad": "cabin.brake_pedal",
        "cabin.accelerator_pedal": "cabin.dashboard",
        "cabin.accelerator_pedal_pad": "cabin.accelerator_pedal",
        "cabin.gear_shifter": "cabin.center_console",
        "cabin.gear_shifter_knob": "cabin.gear_shifter",
        "cabin.shift_cable": "cabin.gear_shifter",
        "exhaust.oxygen_sensor": "exhaust.catalytic_converter",
        "thermal.washer_reservoir": "thermal.radiator",
        "thermal.washer_hose": "thermal.washer_reservoir",
        "thermal.washer_hose_mid": "thermal.washer_hose",
        "thermal.washer_hose_front": "thermal.washer_hose_mid",
        "body.lug_wrench": "body.trunk_lid",
        "powertrain.flywheel": "powertrain.engine_block",
        "powertrain.cylinder_head": "powertrain.engine_block",
        "powertrain.valve_cover": "powertrain.cylinder_head",
        "powertrain.oil_pan": "powertrain.engine_block",
        "powertrain.intake_manifold": "powertrain.cylinder_head",
        "powertrain.exhaust_manifold": "powertrain.cylinder_head",
        "powertrain.throttle_body": "powertrain.intake_manifold",
        "powertrain.alternator": "powertrain.engine_block",
        "powertrain.starter": "powertrain.engine_block",
        "powertrain.ignition_coil": "powertrain.cylinder_head",
        "powertrain.timing_cover": "powertrain.engine_block",
        "powertrain.piston": "powertrain.engine_block",
        "powertrain.connecting_rod": "powertrain.piston",
        "powertrain.crankshaft": "powertrain.connecting_rod",
        "powertrain.camshaft": "powertrain.cylinder_head",
        "powertrain.spark_plug": "powertrain.cylinder_head",
        "powertrain.injector": "powertrain.cylinder_head",
        "powertrain.fuel_rail": "powertrain.cylinder_head",
        "powertrain.dipstick": "powertrain.engine_block",
        "powertrain.accessory_belt": "powertrain.engine_block",
        "powertrain.engine_mount_left": "powertrain.engine_block",
        "powertrain.engine_mount_right": "powertrain.engine_block",
        "powertrain.transmission": "powertrain.engine_block",
        "powertrain.bellhousing": "powertrain.transmission",
        "powertrain.transmission_mount": "powertrain.transmission",
        "powertrain.driveshaft": "powertrain.transmission",
        "powertrain.center_bearing": "powertrain.transmission",
        "powertrain.differential": "powertrain.differential_mount",
        "powertrain.differential_mount": "powertrain.half_shaft_right",
        "powertrain.half_shaft_left": "powertrain.transmission",
        "powertrain.cv_axle_left": "powertrain.half_shaft_left",
        "powertrain.half_shaft_right": "powertrain.transmission",
        "powertrain.cv_axle_right": "powertrain.half_shaft_right",
        "powertrain.gear": "powertrain.transmission",
        "powertrain.input_shaft": "powertrain.transmission",
        "powertrain.output_shaft": "powertrain.transmission",
        "exhaust.catalytic_converter": "exhaust.front_pipe",
        "exhaust.mid_pipe": "exhaust.catalytic_converter",
        "exhaust.resonator": "exhaust.mid_pipe",
        "exhaust.muffler": "exhaust.resonator",
        "exhaust.tailpipe": "exhaust.muffler",
        "exhaust.hanger": "exhaust.muffler",
        "thermal.ac_condenser": "thermal.radiator",
        "thermal.fan_shroud": "thermal.radiator",
        "thermal.fan_motor": "thermal.fan_shroud",
        "thermal.fan_blade_0": "thermal.fan_motor",
        "thermal.fan_blade_1": "thermal.fan_motor",
        "thermal.fan_blade_2": "thermal.fan_motor",
        "thermal.fan_blade_3": "thermal.fan_motor",
        "thermal.upper_hose": "thermal.radiator",
        "thermal.lower_hose": "thermal.radiator",
        "thermal.coolant_reservoir": "thermal.radiator",
        "thermal.heater_core": "thermal.radiator",
        "thermal.thermostat_housing": "thermal.radiator",
        "thermal.heater_hose_supply": "thermal.heater_core",
        "thermal.heater_hose_return": "thermal.heater_core",
        "thermal.radiator_cap": "thermal.radiator",
        "electrical.battery_tray": "electrical.battery",
        "cabin.front_seat_cushion_left": "cabin.front_seat_base_left",
        "cabin.front_seat_back_left": "cabin.front_seat_base_left",
        "cabin.front_headrest_left": "cabin.front_seat_back_left",
        "cabin.front_seat_belt_left": "cabin.front_seat_base_left",
        "cabin.front_seat_base_right": "cabin.front_seat_base_left",
        "cabin.front_seat_cushion_right": "cabin.front_seat_base_right",
        "cabin.front_seat_back_right": "cabin.front_seat_base_right",
        "cabin.front_headrest_right": "cabin.front_seat_back_right",
        "cabin.front_seat_belt_right": "cabin.front_seat_base_right",
        "cabin.rear_bench_base": "cabin.front_seat_base_left",
        "cabin.rear_cushion": "cabin.rear_bench_base",
        "cabin.rear_backrest": "cabin.rear_bench_base",
        "cabin.rear_headrest": "cabin.rear_backrest",
        "cabin.dashboard": "cabin.front_seat_base_left",
        "cabin.instrument_cluster": "cabin.dashboard",
        "cabin.center_console": "cabin.dashboard",
        "cabin.glovebox": "cabin.dashboard",
        "cabin.interior_mirror": "cabin.dashboard",
        "cabin.parcel_shelf": "cabin.rear_bench_base",
        "cabin.armrest_front_left": "cabin.front_seat_base_left",
        "cabin.map_pocket_front_left": "cabin.front_seat_base_left",
        "cabin.floor_mat_front_left": "cabin.front_seat_base_left",
        "cabin.armrest_rear_left": "cabin.rear_bench_base",
        "cabin.map_pocket_rear_left": "cabin.rear_bench_base",
        "cabin.floor_mat_rear_left": "cabin.rear_bench_base",
        "cabin.rear_seat_belt_left": "cabin.rear_bench_base",
        "cabin.sun_visor_left": "cabin.dashboard",
        "cabin.air_vent_inner_left": "cabin.dashboard",
        "cabin.air_vent_outer_left": "cabin.dashboard",
        "cabin.armrest_front_right": "cabin.front_seat_base_right",
        "cabin.map_pocket_front_right": "cabin.front_seat_base_right",
        "cabin.floor_mat_front_right": "cabin.front_seat_base_right",
        "cabin.armrest_rear_right": "cabin.rear_bench_base",
        "cabin.map_pocket_rear_right": "cabin.rear_bench_base",
        "cabin.floor_mat_rear_right": "cabin.rear_bench_base",
        "cabin.rear_seat_belt_right": "cabin.rear_bench_base",
        "cabin.sun_visor_right": "cabin.dashboard",
        "cabin.air_vent_inner_right": "cabin.dashboard",
        "cabin.air_vent_outer_right": "cabin.dashboard",
    }
    for side in ("left", "right"):
        p[f"body.door_handle_front_{side}"] = f"body.front_door_{side}"
        p[f"body.front_door_{side}"] = f"body.door_hinge_front_upper_{side}"
        p[f"body.door_hinge_front_upper_{side}"] = f"body.a_pillar_{side}"
        p[f"body.door_hinge_front_lower_{side}"] = f"body.door_hinge_front_upper_{side}"
        p[f"body.door_latch_front_{side}"] = f"body.front_door_{side}"
        p[f"body.side_window_front_{side}"] = f"body.front_door_{side}"
        p[f"body.mirror_{side}"] = f"body.front_door_{side}"
        p[f"body.hinge_bolt_front_{side}"] = f"body.front_door_{side}"
        p[f"body.door_handle_rear_{side}"] = f"body.rear_door_{side}"
        p[f"body.rear_door_{side}"] = f"body.door_hinge_rear_upper_{side}"
        p[f"body.door_hinge_rear_upper_{side}"] = f"body.b_pillar_{side}"
        p[f"body.door_hinge_rear_lower_{side}"] = f"body.door_hinge_rear_upper_{side}"
        p[f"body.door_latch_rear_{side}"] = f"body.rear_door_{side}"
        p[f"body.side_window_rear_{side}"] = f"body.rear_door_{side}"
        p[f"body.hinge_bolt_rear_{side}"] = f"body.rear_door_{side}"
        p[f"cabin.armrest_front_{side}"] = f"body.front_door_{side}"
        p[f"cabin.map_pocket_front_{side}"] = f"body.front_door_{side}"
        p[f"cabin.armrest_rear_{side}"] = f"body.rear_door_{side}"
        p[f"cabin.map_pocket_rear_{side}"] = f"body.rear_door_{side}"
        p[f"electrical.door_speaker_front_{side}"] = f"body.front_door_{side}"
        p[f"electrical.door_speaker_rear_{side}"] = f"body.rear_door_{side}"
        p[f"electrical.window_motor_front_{side}"] = f"body.front_door_{side}"
        p[f"electrical.window_motor_rear_{side}"] = f"body.rear_door_{side}"
        p[f"cabin.seat_mount_bolt_front_{side}"] = f"cabin.front_seat_base_{side}"
        p[f"powertrain.engine_mount_bolt_{side}"] = f"powertrain.engine_mount_{side}"
        p[f"suspension.shock_bolt_rear_{side}"] = f"suspension.rear_{side}_lower_arm"
    for tag, x, s in (("front_left", 0.95, -1.0), ("front_right", 0.95, 1.0),
                      ("rear_left", 3.75, -1.0), ("rear_right", 3.75, 1.0)):
        if tag != "front_left":
            p[f"brakes.{tag}_rotor"] = "brakes.front_left_rotor"
        p[f"brakes.{tag}_caliper"] = f"brakes.{tag}_rotor"
        p[f"brakes.{tag}_hose"] = f"brakes.{tag}_rotor"
        p[f"brakes.{tag}_wheel_speed_sensor"] = f"brakes.{tag}_rotor"
        p[f"brakes.caliper_bolt_{tag}"] = f"brakes.{tag}_caliper"
        axle = CAR_AXLES[tag]
        p[f"wheels.{tag}_wheel"] = axle
        for i in range(5):
            p[f"wheels.lug_bolt_{tag}_{i}"] = f"wheels.{tag}_wheel"
    for tag in ("front_left", "front_right", "rear_left", "rear_right"):
        lower = f"suspension.{tag}_lower_arm"
        if tag != "front_left":
            p[lower] = "suspension.front_left_lower_arm"
        p[f"suspension.{tag}_upper_arm"] = lower
        p[f"suspension.{tag}_shock"] = lower
        p[f"suspension.{tag}_spring"] = f"suspension.{tag}_shock"
        p[f"suspension.{tag}_bump_stop"] = f"suspension.{tag}_spring"
    p["suspension.front_subframe_rail_left"] = "suspension.front_left_lower_arm"
    p["suspension.front_subframe_rail_right"] = "suspension.front_subframe_rail_left"
    p["suspension.front_subframe_cross"] = "suspension.front_subframe_rail_left"
    p["suspension.rear_subframe_rail_left"] = "suspension.front_left_lower_arm"
    p["suspension.rear_subframe_rail_right"] = "suspension.rear_subframe_rail_left"
    p["suspension.rear_subframe_cross"] = "suspension.rear_subframe_rail_left"
    p["suspension.front_anti_roll_bar"] = "suspension.front_subframe_cross"
    p["suspension.rear_anti_roll_bar"] = "suspension.rear_subframe_cross"
    p["suspension.front_link_left"] = "suspension.front_left_lower_arm"
    p["suspension.front_link_right"] = "suspension.front_right_lower_arm"
    p["suspension.rear_link_left"] = "suspension.rear_left_lower_arm"
    p["suspension.rear_link_right"] = "suspension.rear_right_lower_arm"
    p["suspension.subframe_bolt_front"] = "suspension.front_subframe_cross"
    p["suspension.subframe_nut_front"] = "suspension.subframe_bolt_front"
    return roots, p


CAR_JOINTS = (
    [revolute(f"wheel_spin_{tag}", f"wheels.{tag}_wheel", CAR_AXLES[tag], [0, 1, 0], -3.14, 3.14,
              parent_index=1 if tag.endswith("right") else 0)
     for tag, _, _ in CAR_WHEEL_POSITIONS]
    + [revolute("steering_wheel_spin", "steering.wheel_ring", "steering.column", [1, 0, 0], -3.14, 3.14)]
    + [revolute("door_hinge_front_left", "body.door_hinge_front_upper_left", "body.a_pillar_left", [0, 0, 1], -1.15, 0.0),
       revolute("door_hinge_rear_left", "body.door_hinge_rear_upper_left", "body.b_pillar_left", [0, 0, 1], -1.15, 0.0),
       revolute("door_hinge_front_right", "body.door_hinge_front_upper_right", "body.a_pillar_right", [0, 0, 1], 0.0, 1.15),
       revolute("door_hinge_rear_right", "body.door_hinge_rear_upper_right", "body.b_pillar_right", [0, 0, 1], 0.0, 1.15)]
    + [prismatic(f"suspension_travel_{tag}", f"suspension.{tag}_shock", f"suspension.{tag}_lower_arm", [0, 0, 1], -0.02, 0.02)
       for tag in ("front_left", "front_right", "rear_left", "rear_right")]
    + [revolute("driveshaft_spin", "powertrain.driveshaft", "powertrain.transmission", [1, 0, 0], -3.14, 3.14),
       revolute("differential_spin", "powertrain.differential", "powertrain.differential_mount", [0, 1, 0], -3.14, 3.14),
       revolute("input_shaft_spin", "powertrain.input_shaft", "powertrain.transmission", [1, 0, 0], -3.14, 3.14),
       revolute("fan_spin", "thermal.fan_motor", "thermal.fan_shroud", [1, 0, 0], -3.14, 3.14)]
)




def apply_clearance_shifts(builder, shifts):
    shifts = {k: v for k, v in shifts.items() if not k.startswith("wheels.lug_bolt_")}
    """Apply deterministic clash-free placement translations to named components.

    Each shift moves a whole component (all pattern instances) along the three
    axes. Tube and rod kinds carry their position in start_m/end_m; every other
    kind uses position_m. The shifts keep parts inside the declared envelope and
    preserve all component volumes and hierarchy links.
    """
    by_id = {c["id"]: c for c in builder.spec["components"]}
    for cid, vec in shifts.items():
        c = by_id[cid]
        if c["kind"] in ("tube", "rod"):
            for key in ("start_m", "end_m"):
                for axis in range(3):
                    c["parameters"][key][axis] += vec[axis]
        else:
            for axis in range(3):
                c["position_m"][axis] += vec[axis]


CAR_CLEARANCE_SHIFTS = {'body.a_pillar_left': [0.0, -0.065978871, 0.0],
 'body.a_pillar_right': [0.0, 0.065978871, 0.0],
 'body.c_pillar_left': [0.0, 0.0, -0.021940019],
 'body.c_pillar_right': [0.0, 0.0, -0.021940019],
 'body.door_handle_front_left': [0.0, 0.0135, 0.0],
 'body.door_handle_front_right': [0.0, -0.0135, 0.0],
 'body.door_handle_rear_left': [0.0, 0.0135, 0.0],
 'body.door_handle_rear_right': [0.0, -0.0135, 0.0],
 'body.door_hinge_front_lower_left': [0.0, 0.0035, 0.0],
 'body.door_hinge_front_lower_right': [0.0, -0.0035, 0.0],
 'body.door_hinge_front_upper_left': [0.0, 0.0035, 0.0],
 'body.door_hinge_front_upper_right': [0.0, -0.0035, 0.0],
 'body.door_hinge_rear_lower_left': [0.0, 0.0035, 0.0],
 'body.door_hinge_rear_lower_right': [0.0, -0.0035, 0.0],
 'body.door_hinge_rear_upper_left': [0.0, 0.0035, 0.0165],
 'body.door_hinge_rear_upper_right': [0.0, -0.0035, 0.0165],
 'body.fuel_filler_door': [0.0, -0.0125, 0.0],
 'body.headlight_left': [0.0315, 0.0, 0.0],
 'body.headlight_right': [0.0315, 0.0, 0.0],
 'body.hinge_bolt_front_left': [0.0, 0.019, 0.0],
 'body.hinge_bolt_front_right': [0.0, -0.019, 0.0],
 'body.hinge_bolt_rear_left': [0.0, 0.019, -0.0045],
 'body.hinge_bolt_rear_right': [0.0, -0.019, -0.0045],
 'brakes.caliper_bolt_rear_left': [0.013242597, 0.0, 0.0],
 'brakes.caliper_bolt_rear_right': [0.013242597, 0.0, 0.0],
 'brakes.front_left_hose': [0.140202921, 0.0, 0.027365905],
 'brakes.front_right_hose': [0.140202921, 0.0, 0.027365905],
 'brakes.rear_left_hose': [0.003847002, 0.0, 0.027365905],
 'brakes.rear_right_hose': [0.003847002, 0.0, 0.027365905],
 'cabin.air_vent_inner_left': [-0.0115, 0.0, 0.0],
 'cabin.air_vent_inner_right': [-0.0115, 0.0, 0.0],
 'cabin.air_vent_outer_left': [-0.0115, 0.0, 0.0],
 'cabin.air_vent_outer_right': [-0.0115, 0.0, 0.0],
 'cabin.floor_mat_front_left': [0.0, 0.0, -0.01175],
 'cabin.floor_mat_front_right': [0.0, 0.0, -0.01175],
 'cabin.floor_mat_rear_left': [0.0, 0.0, 0.00175],
 'cabin.floor_mat_rear_right': [0.0, 0.0, 0.00175],
 'cabin.front_seat_belt_left': [0.0, -0.2815, 0.0],
 'cabin.front_seat_belt_right': [0.0, 0.2815, 0.0],
 'cabin.glovebox': [-0.0365, 0.0, -0.01075],
 'cabin.interior_mirror': [0.101180738, 0.0, 0.0],
 'cabin.rear_seat_belt_left': [0.200736991, 0.0, -0.009],
 'cabin.rear_seat_belt_right': [0.200736991, 0.0, -0.009],
 'cabin.seat_mount_bolt_front_left': [0.0, -0.0065, 0.0],
 'cabin.seat_mount_bolt_front_right': [0.0, 0.0065, 0.0],
 'cabin.sun_visor_left': [-0.196180738, 0.0, 0.0],
 'cabin.sun_visor_right': [-0.196180738, 0.0, 0.0],
 'electrical.battery_tray': [0.0, 0.0, 0.0215],
 'electrical.door_speaker_front_left': [0.0, -0.0125, 0.0],
 'electrical.door_speaker_front_right': [0.0, 0.0125, 0.0],
 'electrical.door_speaker_rear_left': [0.0, -0.0125, 0.0],
 'electrical.door_speaker_rear_right': [0.0, 0.0125, 0.0],
 'electrical.ecu': [0.048341714, 0.0, 0.0],
 'electrical.ground_strap': [0.0, -0.069, 0.090292905],
 'electrical.harness_battery_starter': [0.232763025, 0.0, -0.0705],
 'electrical.harness_ecu_engine': [0.0, 0.13163429, -0.151741023],
 'electrical.harness_front': [0.0, 0.126305824, -0.029747187],
 'electrical.window_motor_front_left': [0.0, 0.0, 0.0215],
 'electrical.window_motor_front_right': [0.0, 0.0, 0.0215],
 'electrical.window_motor_rear_left': [0.0, 0.0, 0.0215],
 'electrical.window_motor_rear_right': [0.0, 0.0, 0.0215],
 'exhaust.catalytic_converter': [0.0, 0.1915, 0.05275],
 'exhaust.front_pipe': [-0.121431019, -0.178704714, 0.034005786],
 'exhaust.hanger': [0.0, 0.0, 0.02225],
 'exhaust.mid_pipe': [0.0, 0.0, -0.109738113],
 'exhaust.muffler': [0.0, -0.2815, -0.12275],
 'exhaust.resonator': [0.0, 0.0, -0.188726226],
 'exhaust.tailpipe': [0.0, 0.0, -0.057748561],
 'fuel.evap_canister': [0.0, 0.0, 0.01225],
 'fuel.filler_neck': [0.0, -0.29268109, 0.0],
 'fuel.filter': [0.0, 0.0, 0.02775],
 'fuel.pump': [0.0, 0.0, 0.136499855],
 'fuel.return_line': [0.0, 0.0, -0.088241859],
 'fuel.supply_line': [0.0, 0.137473046, -0.194718086],
 'fuel.tank_strap_front': [0.0, 0.0, -0.0115],
 'powertrain.accessory_belt': [0.0, -0.0065, 0.0],
 'powertrain.camshaft': [0.0, 0.069, 0.089],
 'powertrain.center_bearing': [-0.0915, 0.0, 0.0],
 'powertrain.connecting_rod': [-0.0015, 0.205561385, -0.175638115],
 'powertrain.crankshaft': [0.0, 0.229, 0.0],
 'powertrain.cv_axle_right': [0.0, 0.132707253, 0.0],
 'powertrain.dipstick': [0.0165, 0.0, 0.0],
 'powertrain.engine_mount_bolt_left': [0.0, 0.0, 0.019],
 'powertrain.engine_mount_bolt_right': [0.0, 0.0, 0.019],
 'powertrain.fuel_rail': [0.0, -0.1325, 0.0],
 'powertrain.gear': [0.0, 0.2215, 0.0],
 'powertrain.half_shaft_left': [0.041451407, 0.0, 0.033956183],
 'powertrain.half_shaft_right': [0.041451407, 0.0, 0.033956183],
 'powertrain.injector': [-0.0685, 0.0, 0.08475],
 'powertrain.input_shaft': [0.0, 0.0, 0.139],
 'powertrain.output_shaft': [0.0, -0.139, -0.039],
 'powertrain.piston': [0.044, 0.234, 0.0],
 'powertrain.spark_plug': [-0.0875, 0.026, 0.06475],
 'powertrain.transmission_mount': [0.0, 0.0, -0.0165],
 'steering.tie_rod_left': [0.028681877, 0.0, -0.062768487],
 'steering.tie_rod_right': [0.028681877, 0.0, -0.062768487],
 'suspension.front_anti_roll_bar': [-0.1155, 0.0, 0.0255],
 'suspension.front_left_bump_stop': [-0.120362039, 0.006305824, 0.0],
 'suspension.front_left_lower_arm': [0.0415, -0.013219362, -0.146401134],
 'suspension.front_left_shock': [0.1013491, 0.0, 0.0],
 'suspension.front_left_upper_arm': [-0.18438392, 0.0, 0.0],
 'suspension.front_link_left': [0.020492302, -0.017805824, 0.022125242],
 'suspension.front_link_right': [0.020492302, 0.017805824, 0.022125242],
 'suspension.front_right_bump_stop': [0.0, -0.006305824, 0.0],
 'suspension.front_right_lower_arm': [0.0415, 0.013219362, -0.146401134],
 'suspension.front_right_shock': [0.1013491, 0.0, 0.0],
 'suspension.front_right_upper_arm': [0.0, -0.15445869, 0.0],
 'suspension.rear_anti_roll_bar': [0.0, 0.0, 0.047],
 'suspension.rear_left_bump_stop': [0.066390874, 0.1375, 0.0],
 'suspension.rear_left_lower_arm': [-0.032717858, -0.004782476, -0.077654626],
 'suspension.rear_left_shock': [-0.091432812, 0.0, 0.0],
 'suspension.rear_left_upper_arm': [0.061353023, 0.0, 0.0],
 'suspension.rear_right_bump_stop': [0.0, -0.042805824, 0.0],
 'suspension.rear_right_lower_arm': [-0.032717858, 0.004782476, -0.077654626],
 'suspension.rear_right_shock': [-0.091432812, 0.0, 0.0],
 'suspension.rear_right_upper_arm': [-0.27339449, 0.0, 0.0],
 'suspension.subframe_bolt_front': [0.0, 0.0, -0.0065],
 'thermal.fan_blade_1': [0.0215, 0.0, 0.0],
 'thermal.fan_blade_2': [0.0, 0.0, 0.1665],
 'thermal.fan_blade_3': [0.0, 0.0, -0.143172619],
 'thermal.fan_motor': [0.063, 0.0, 0.0],
 'thermal.heater_hose_return': [-0.10900716, 0.0, 0.0],
 'thermal.heater_hose_supply': [-0.072165446, 0.0275, 0.0],
 'thermal.lower_hose': [0.019998371, -0.019, 0.0],
 'thermal.thermostat_housing': [0.0, 0.1615, 0.02925],
 'thermal.upper_hose': [0.019, -0.019, 0.08225],
 'wheels.front_axle': [0.0, 0.0, -0.02186321],
 'wheels.lug_bolt_front_left_0': [0.0, -0.018805824, 0.0],
 'wheels.lug_bolt_front_left_1': [0.033984604, -0.018805824, 0.0],
 'wheels.lug_bolt_front_left_2': [0.0, 0.002694176, 0.0],
 'wheels.lug_bolt_front_left_4': [0.0, 0.0, -0.013621726],
 'wheels.lug_bolt_front_right_0': [0.0, 0.018805824, 0.0],
 'wheels.lug_bolt_front_right_1': [0.033984604, 0.018805824, 0.0],
 'wheels.lug_bolt_front_right_2': [0.0, -0.002694176, 0.0],
 'wheels.lug_bolt_front_right_4': [0.0, 0.0, -0.013621726],
 'wheels.lug_bolt_rear_left_0': [0.00587745, -0.01, 0.0],
 'wheels.lug_bolt_rear_left_1': [0.0, -0.018805327, 0.0],
 'wheels.lug_bolt_rear_left_2': [0.0, -0.018805327, 0.0],
 'wheels.lug_bolt_rear_right_0': [0.00587745, 0.01, 0.0],
 'wheels.lug_bolt_rear_right_1': [0.0, 0.018805327, 0.0],
 'wheels.lug_bolt_rear_right_2': [0.0, 0.018805327, 0.0],
 'wheels.rear_axle': [0.0, 0.0, -0.048956183]}
def build_car():
    b = Builder(
        "CAR", "car-sedan-01", "car",
        "4.70 m four-door sedan concept",
        "Four-door sedan with body panels, four detailed wheels, suspension, steering, engine and transmissions, exhaust, cooling, electrical, and cabin parts.",
        (4.70, 1.85, 1.45), 2000.0,
    )
    AL, ST, CF, GL, RB, FO, CU, LI = (
        "aluminum_6061_t6", "steel_1018_nominal", "carbon_fiber_epoxy", "glass_laminated",
        "rubber_tire", "seat_foam", "copper_wire", "lithium_ion_cell",
    )
    L, W, H = 4.70, 1.85, 1.45
    # Body shell. Bumpers set x=[0,4.70]; roof sets z=1.45; side skins set y=+/-0.925.
    b.box("body.front_bumper", "Front bumper beam", "body", AL, (0.04, 1.74, 0.12), (0.02, 0, 0.50))
    b.box("body.rear_bumper", "Rear bumper beam", "body", AL, (0.04, 1.74, 0.12), (4.68, 0, 0.52))
    b.box("body.floor_pan", "Floor pan", "body", AL, (3.90, 1.30, 0.0025), (2.35, 0, 0.25))
    b.box("body.hood", "Hood panel", "body", AL, (1.20, 1.55, 0.0025), (1.08, 0, 0.862))
    b.box("body.trunk_lid", "Trunk lid", "body", AL, (0.95, 1.55, 0.0025), (4.04, 0, 0.86))
    b.box("body.roof", "Roof panel", "body", AL, (1.70, 1.40, 0.0025), (2.35, 0, 1.44875))
    b.box("body.sunroof_glass", "Sunroof glass", "body", GL, (0.82, 0.58, 0.006), (2.35, 0, 1.438))
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.919
        b.box(f"body.sill_{side}", f"Rocker panel, {side}", "body", AL, (1.50, 0.012, 0.14), (2.35, y, 0.40))
        b.box(f"body.front_fender_{side}", f"Front fender skin, {side}", "body", AL, (1.30, 0.012, 0.20), (0.85, y, 0.80))
        b.box(f"body.front_door_{side}", f"Front door skin, {side}", "body", AL, (0.75, 0.012, 0.45), (1.975, y, 0.695))
        b.box(f"body.rear_door_{side}", f"Rear door skin, {side}", "body", AL, (0.68, 0.012, 0.45), (2.735, y, 0.695))
        b.box(f"body.rear_quarter_{side}", f"Rear quarter panel, {side}", "body", AL, (1.42, 0.012, 0.20), (3.81, y, 0.80))
        b.box(f"body.door_handle_front_{side}", f"Front door handle, {side}", "body", AL, (0.14, 0.014, 0.025), (2.25, s * 0.918, 0.83))
        b.box(f"body.door_handle_rear_{side}", f"Rear door handle, {side}", "body", AL, (0.14, 0.014, 0.025), (3.00, s * 0.918, 0.83))
        b.tube(f"body.roof_rail_{side}", f"Roof rail, {side}", "body", AL, (1.58, s * 0.712, 1.41), (3.12, s * 0.712, 1.41), 0.050, 0.004)
        b.tube(f"body.a_pillar_{side}", f"A pillar, {side}", "body", AL, (1.66, s * 0.72, 0.90), (1.56, s * 0.70, 1.40), 0.055, 0.004)
        b.tube(f"body.b_pillar_{side}", f"B pillar, {side}", "body", AL, (2.35, s * 0.74, 0.88), (2.35, s * 0.74, 1.38), 0.060, 0.005)
        b.tube(f"body.c_pillar_{side}", f"C pillar, {side}", "body", AL, (3.05, s * 0.72, 0.90), (3.14, s * 0.70, 1.40), 0.060, 0.005)
        b.box(f"body.side_window_front_{side}", f"Front side glass, {side}", "body", GL, (0.63, 0.006, 0.38), (1.995, s * 0.912, 1.15))
        b.box(f"body.side_window_rear_{side}", f"Rear side glass, {side}", "body", GL, (0.63, 0.006, 0.38), (2.705, s * 0.912, 1.15))
        b.box(f"body.mirror_{side}", f"Door mirror, {side}", "body", AL, (0.12, 0.08, 0.10), (1.58, s * 0.88, 0.98))
        b.box(f"body.wiper_{side}", f"Windshield wiper, {side}", "body", AL, (0.26, 0.014, 0.012), (1.15, s * 0.24, 0.965))
        b.box(f"body.door_hinge_front_upper_{side}", f"Front door upper hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (1.58, s * 0.905, 0.86))
        b.box(f"body.door_hinge_front_lower_{side}", f"Front door lower hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (1.58, s * 0.905, 0.55))
        b.box(f"body.door_hinge_rear_upper_{side}", f"Rear door upper hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (2.36, s * 0.905, 0.86))
        b.box(f"body.door_hinge_rear_lower_{side}", f"Rear door lower hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (2.36, s * 0.905, 0.55))
        b.box(f"body.door_latch_front_{side}", f"Front door latch, {side}", "body", ST, (0.08, 0.04, 0.10), (2.36, s * 0.870, 0.80))
        b.box(f"body.door_latch_rear_{side}", f"Rear door latch, {side}", "body", ST, (0.08, 0.04, 0.10), (3.11, s * 0.870, 0.80))
    b.box("body.windshield", "Windshield glass", "body", GL, (0.006, 1.36, 0.74), (1.54, 0, 1.13), rotation=(0, -35, 0))
    b.box("body.rear_window", "Rear window glass", "body", GL, (0.006, 1.34, 0.62), (3.08, 0, 1.14), rotation=(0, 30, 0))
    b.box("body.grille", "Front grille", "body", CF, (0.03, 1.10, 0.22), (0.19, 0, 0.62))
    b.box("body.headlight_left", "Left headlight", "body", GL, (0.03, 0.34, 0.12), (0.19, -0.63, 0.70))
    b.box("body.headlight_right", "Right headlight", "body", GL, (0.03, 0.34, 0.12), (0.19, 0.63, 0.70))
    b.box("body.taillight_left", "Left tail light", "body", GL, (0.03, 0.32, 0.12), (4.53, -0.65, 0.78))
    b.box("body.taillight_right", "Right tail light", "body", GL, (0.03, 0.32, 0.12), (4.53, 0.65, 0.78))
    b.box("body.fuel_filler_door", "Fuel filler door", "body", AL, (0.08, 0.006, 0.08), (4.33, 0.921, 0.72))
    # Wheels, rotors, calipers, hoses. Outer tire faces set y=+/-0.925.
    wp = wheel_params(0.66, 0.22, 0.43, 0.012, 0.19, 0.38, 0.12, 0.14, 5, 0.035, 0.05)
    for tag, x, s in (("front_left", 0.95, -1.0), ("front_right", 0.95, 1.0), ("rear_left", 3.75, -1.0), ("rear_right", 3.75, 1.0)):
        yw = s * 0.815
        b.wheel(f"wheels.{tag}_wheel", f"Wheel, {tag.replace('_', ' ')}", "wheels", RB, wp, (x, yw, 0.33))
        b.rod(f"brakes.{tag}_rotor", f"Brake rotor, {tag.replace('_', ' ')}", "brakes", ST, (x, s * 0.69, 0.33), (x, s * 0.705, 0.33), 0.30)
        b.box(f"brakes.{tag}_caliper", f"Brake caliper, {tag.replace('_', ' ')}", "brakes", AL, (0.10, 0.025, 0.14), (x + 0.13, s * 0.6725, 0.41))
        b.tube(f"brakes.{tag}_hose", f"Brake hose, {tag.replace('_', ' ')}", "brakes", RB, (x + 0.13, s * 0.70, 0.50), (x + 0.02, s * 0.55, 0.46), 0.012, 0.002)
        b.rod(f"suspension.{tag}_lower_arm", f"Lower control arm, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.70, s * 0.42, 0.31), (x, s * 0.68, 0.28), 0.030)
        b.rod(f"suspension.{tag}_upper_arm", f"Upper control arm, {tag.replace('_', ' ')}", "suspension", ST, (1.05 if x < 2.0 else 3.72, s * 0.45, 0.62), (x, s * 0.68, 0.56), 0.025)
        b.tube(f"suspension.{tag}_shock", f"Shock absorber, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.72, s * 0.62, 0.28 if x < 2.0 else 0.31), (0.98 if x < 2.0 else 3.70, s * 0.58, 0.80), 0.045, 0.006)
        b.tube(f"suspension.{tag}_spring", f"Coil spring, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.72, s * 0.62, 0.40 if x < 2.0 else 0.34), (0.98 if x < 2.0 else 3.70, s * 0.58, 0.78), 0.095, 0.008)
        b.rod(f"suspension.{tag}_bump_stop", f"Bump stop, {tag.replace('_', ' ')}", "suspension", RB, (0.98, s * 0.52, 0.42), (0.98, s * 0.52, 0.52), 0.035)
    b.tube("suspension.front_subframe_rail_left", "Front subframe rail, left", "suspension", ST, (0.72, -0.40, 0.30), (1.38, -0.40, 0.30), 0.070, 0.008)
    b.tube("suspension.front_subframe_rail_right", "Front subframe rail, right", "suspension", ST, (0.72, 0.40, 0.30), (1.38, 0.40, 0.30), 0.070, 0.008)
    b.tube("suspension.front_subframe_cross", "Front subframe crossmember", "suspension", ST, (1.05, -0.36, 0.30), (1.05, 0.36, 0.30), 0.060, 0.008)
    b.tube("suspension.rear_subframe_rail_left", "Rear subframe rail, left", "suspension", ST, (3.40, -0.42, 0.31), (4.00, -0.42, 0.31), 0.070, 0.008)
    b.tube("suspension.rear_subframe_rail_right", "Rear subframe rail, right", "suspension", ST, (3.40, 0.42, 0.31), (4.00, 0.42, 0.31), 0.070, 0.008)
    b.tube("suspension.rear_subframe_cross", "Rear subframe crossmember", "suspension", ST, (3.72, -0.38, 0.31), (3.72, 0.38, 0.31), 0.070, 0.012)
    b.tube("suspension.front_anti_roll_bar", "Front anti-roll bar", "suspension", ST, (0.80, -0.68, 0.32), (0.80, 0.68, 0.32), 0.028, 0.003)
    b.tube("suspension.rear_anti_roll_bar", "Rear anti-roll bar", "suspension", ST, (3.92, -0.656, 0.32), (3.92, 0.656, 0.32), 0.026, 0.003)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"suspension.front_link_{side}", f"Front sway bar link, {side}", "suspension", ST, (0.80, s * 0.66, 0.32), (0.95, s * 0.66, 0.42), 0.018)
        b.rod(f"suspension.rear_link_{side}", f"Rear sway bar link, {side}", "suspension", ST, (3.92, s * 0.646, 0.341), (3.76, s * 0.646, 0.4423), 0.018)
    # Steering.
    b.box("steering.rack", "Steering rack", "steering", AL, (0.03, 1.30, 0.06), (1.28, 0, 0.37))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"steering.tie_rod_{side}", f"Tie rod, {side}", "steering", ST, (1.28, s * 0.60, 0.36), (0.95, s * 0.68, 0.34), 0.018)
    b.tube("steering.column", "Steering column", "steering", ST, (1.701, -0.38, 1.085), (1.779, -0.38, 1.085), 0.030, 0.004)
    b.tube("steering.wheel_ring", "Steering wheel rim", "steering", AL, (1.781, -0.38, 1.085), (1.809, -0.38, 1.085), 0.27, 0.03)
    for i, ang in enumerate((90, 210, 330)):
        a = math.radians(ang)
        b.rod(f"steering.wheel_spoke_{i}", f"Steering wheel spoke {i}", "steering", AL,
              (1.775, -0.38 + 0.0225 * math.cos(a), 1.085 + 0.0225 * math.sin(a)),
              (1.775, -0.38 + 0.127 * math.cos(a), 1.085 + 0.127 * math.sin(a)), 0.012)
    # Powertrain: engine internals, transmission, and drive axles.
    b.box("powertrain.engine_block", "Engine block", "powertrain", AL, (0.46, 0.40, 0.33), (1.02, 0, 0.56))
    b.box("powertrain.cylinder_head", "Cylinder head", "powertrain", AL, (0.44, 0.34, 0.10), (1.02, 0, 0.78))
    b.box("powertrain.valve_cover", "Valve cover", "powertrain", AL, (0.40, 0.26, 0.02), (1.02, 0, 0.845))
    b.box("powertrain.oil_pan", "Oil pan", "powertrain", AL, (0.32, 0.30, 0.10), (0.86, 0, 0.338))
    b.box("powertrain.intake_manifold", "Intake manifold", "powertrain", AL, (0.34, 0.12, 0.10), (1.02, 0.26, 0.76))
    b.box("powertrain.exhaust_manifold", "Exhaust manifold", "powertrain", ST, (0.36, 0.10, 0.10), (1.02, -0.25, 0.72))
    b.rod("powertrain.throttle_body", "Throttle body", "powertrain", AL, (1.25, 0, 0.74), (1.30, 0, 0.74), 0.06)
    b.rod("powertrain.alternator", "Alternator", "powertrain", AL, (0.77, 0.30, 0.62), (0.89, 0.30, 0.62), 0.15)
    b.rod("powertrain.starter", "Starter motor", "powertrain", ST, (0.77, -0.25, 0.50), (0.89, -0.25, 0.50), 0.10)
    b.box("powertrain.ignition_coil", "Ignition coil pack", "powertrain", AL, (0.12, 0.10, 0.08), (1.32, 0.18, 0.72))
    b.box("powertrain.timing_cover", "Timing cover", "powertrain", AL, (0.04, 0.30, 0.36), (0.768, 0, 0.58))
    b.rod("powertrain.piston", "Piston", "powertrain", AL, (0.88, 0, 0.55), (0.88, 0, 0.71), 0.065, count=4, offset=(0.09, 0, 0))
    b.rod("powertrain.connecting_rod", "Connecting rod", "powertrain", ST, (0.88, 0, 0.56), (0.88, 0.09, 0.52), 0.020, count=4, offset=(0.09, 0, 0))
    b.rod("powertrain.crankshaft", "Crankshaft", "powertrain", ST, (0.83, 0, 0.50), (1.21, 0, 0.50), 0.055)
    b.rod("powertrain.camshaft", "Camshaft", "powertrain", ST, (0.83, 0.12, 0.74), (1.21, 0.12, 0.74), 0.035)
    b.rod("powertrain.spark_plug", "Spark plug", "powertrain", ST, (0.88, 0.13, 0.80), (0.88, 0.13, 0.84), 0.012, count=4, offset=(0.09, 0, 0))
    b.rod("powertrain.injector", "Fuel injector", "powertrain", ST, (0.88, -0.05, 0.78), (0.88, -0.05, 0.82), 0.014, count=4, offset=(0.09, 0, 0))
    b.tube("powertrain.fuel_rail", "Fuel rail", "powertrain", ST, (0.86, -0.05, 0.82), (1.18, -0.05, 0.82), 0.022, 0.003)
    b.tube("powertrain.dipstick", "Oil dipstick tube", "powertrain", ST, (0.88, 0.28, 0.40), (0.88, 0.30, 0.70), 0.010, 0.001)
    b.tube("powertrain.accessory_belt", "Accessory drive belt", "powertrain", RB, (0.78, 0.22, 0.70), (0.78, 0.22, 0.42), 0.020, 0.004)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"powertrain.engine_mount_{side}", f"Engine mount, {side}", "powertrain", RB, (0.08, 0.08, 0.05), (1.02, s * 0.28, 0.42))
    b.box("powertrain.transmission", "Transmission case", "powertrain", AL, (0.48, 0.24, 0.30), (1.545, 0, 0.50))
    b.tube("powertrain.bellhousing", "Bellhousing", "powertrain", AL, (1.252, 0, 0.54), (1.303, 0, 0.54), 0.22, 0.010)
    b.rod("powertrain.flywheel", "Flywheel", "powertrain", ST, (1.258, 0, 0.54), (1.265, 0, 0.54), 0.18)
    b.box("powertrain.transmission_mount", "Transmission mount", "powertrain", RB, (0.12, 0.18, 0.05), (1.80, 0, 0.34))
    b.tube("powertrain.driveshaft", "Driveshaft", "powertrain", ST, (1.88, 0, 0.30), (3.62, 0, 0.30), 0.070, 0.006)
    b.box("powertrain.center_bearing", "Driveshaft center bearing", "powertrain", ST, (0.06, 0.12, 0.10), (2.75, 0, 0.43))
    b.box("powertrain.differential", "Rear differential", "powertrain", ST, (0.20, 0.24, 0.12), (3.75, 0, 0.12))
    b.box("powertrain.differential_mount", "Differential mount bracket", "powertrain", ST, (0.10, 0.04, 0.055), (3.75, 0.25, 0.2175))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"powertrain.half_shaft_{side}", f"Rear half shaft, {side}", "powertrain", ST, (3.75, s * 0.20, 0.36), (3.75, s * 0.68, 0.33), 0.045)
        b.rod(f"powertrain.cv_axle_{side}", f"Front CV axle, {side}", "powertrain", ST, (1.58, s * 0.20, 0.46), (1.30, s * 0.62, 0.46), 0.035)
    b.rod("powertrain.gear", "Transmission gear", "powertrain", ST, (1.40, 0, 0.49), (1.418, 0, 0.49), 0.20, count=6, offset=(0.07, 0, 0))
    b.rod("powertrain.input_shaft", "Transmission input shaft", "powertrain", ST, (1.38, 0, 0.53), (1.88, 0, 0.53), 0.035)
    b.rod("powertrain.output_shaft", "Transmission output shaft", "powertrain", ST, (1.38, 0, 0.46), (1.88, 0, 0.46), 0.035)
    # Exhaust.
    b.tube("exhaust.front_pipe", "Exhaust front pipe", "exhaust", ST, (1.02, -0.25, 0.66), (1.35, -0.32, 0.32), 0.055, 0.003)
    b.tube("exhaust.mid_pipe", "Exhaust mid pipe", "exhaust", ST, (1.35, -0.32, 0.32), (3.05, -0.32, 0.27), 0.055, 0.003)
    b.tube("exhaust.catalytic_converter", "Catalytic converter", "exhaust", ST, (2.10, -0.32, 0.27), (2.45, -0.32, 0.27), 0.14, 0.004)
    b.tube("exhaust.resonator", "Exhaust resonator", "exhaust", ST, (2.90, -0.32, 0.27), (3.10, -0.32, 0.27), 0.10, 0.003)
    b.tube("exhaust.muffler", "Exhaust muffler", "exhaust", ST, (3.05, -0.32, 0.27), (3.55, -0.32, 0.27), 0.20, 0.005)
    b.tube("exhaust.tailpipe", "Exhaust tailpipe", "exhaust", ST, (3.55, -0.32, 0.27), (4.48, -0.38, 0.28), 0.050, 0.003)
    b.rod("exhaust.hanger", "Exhaust hanger", "exhaust", ST, (2.60, -0.32, 0.24), (2.60, -0.32, 0.30), 0.015, count=3, offset=(0.45, 0, 0))
    # Thermal: radiator, condenser, fan, hoses, heater.
    b.box("thermal.radiator", "Radiator core", "thermal", AL, (0.035, 0.92, 0.42), (0.32, 0, 0.58))
    b.box("thermal.ac_condenser", "A/C condenser", "thermal", AL, (0.020, 0.80, 0.28), (0.28, 0, 0.56))
    b.tube("thermal.fan_shroud", "Fan shroud", "thermal", AL, (0.345, 0, 0.58), (0.385, 0, 0.58), 0.36, 0.03)
    for i, angle in enumerate((0, 45, 90, 135)):
        b.box(f"thermal.fan_blade_{i}", f"Cooling fan blade {i}", "thermal", AL, (0.020, 0.28, 0.05), (0.40, 0, 0.58), rotation=(angle, 0, 0))
    b.rod("thermal.fan_motor", "Cooling fan motor", "thermal", ST, (0.37, 0, 0.58), (0.42, 0, 0.58), 0.06)
    b.tube("thermal.upper_hose", "Radiator upper hose", "thermal", RB, (0.32, 0.20, 0.80), (1.02, 0.20, 0.80), 0.035, 0.004)
    b.tube("thermal.lower_hose", "Radiator lower hose", "thermal", RB, (0.32, -0.20, 0.38), (1.02, -0.20, 0.42), 0.035, 0.004)
    b.box("thermal.coolant_reservoir", "Coolant reservoir", "thermal", AL, (0.20, 0.16, 0.18), (1.50, 0.55, 0.72))
    b.box("thermal.heater_core", "Heater core", "thermal", AL, (0.20, 0.24, 0.16), (2.06, 0.0, 0.72))
    b.box("thermal.thermostat_housing", "Thermostat housing", "thermal", AL, (0.08, 0.08, 0.06), (1.05, 0.20, 0.80))
    b.tube("thermal.heater_hose_supply", "Heater supply hose", "thermal", RB, (1.95, 0.10, 0.78), (1.62, 0.10, 0.80), 0.022, 0.003)
    b.tube("thermal.heater_hose_return", "Heater return hose", "thermal", RB, (1.95, 0.20, 0.76), (1.62, 0.20, 0.78), 0.022, 0.003)
    b.rod("thermal.radiator_cap", "Radiator cap", "thermal", ST, (0.32, 0.25, 0.80), (0.32, 0.25, 0.84), 0.04)
    # Electrical.
    b.box("electrical.battery", "12 V battery", "electrical", LI, (0.28, 0.20, 0.20), (4.00, -0.35, 0.60))
    b.box("electrical.battery_tray", "Battery tray", "electrical", ST, (0.32, 0.24, 0.02), (1.95, -0.55, 0.31))
    b.box("electrical.ecu", "Engine control unit", "electrical", AL, (0.18, 0.16, 0.06), (2.10, 0.45, 0.74))
    b.box("electrical.fuse_box", "Fuse and relay box", "electrical", AL, (0.14, 0.20, 0.08), (1.70, 0.55, 0.74))
    b.tube("electrical.harness_battery_starter", "Battery-to-starter cable", "electrical", CU, (1.95, -0.55, 0.50), (1.02, -0.25, 0.50), 0.018, 0.002)
    b.tube("electrical.harness_ecu_engine", "ECU-to-engine harness", "electrical", CU, (2.10, 0.45, 0.74), (1.25, 0.20, 0.74), 0.018, 0.002)
    b.tube("electrical.harness_front", "Front lighting harness", "electrical", CU, (1.86, 0.55, 0.74), (0.40, 0.55, 0.70), 0.015, 0.002)
    b.rod("electrical.horn", "Horn", "electrical", AL, (0.38, -0.45, 0.45), (0.45, -0.45, 0.45), 0.08)
    b.rod("electrical.parking_sensor", "Parking sensor", "electrical", AL, (4.52, -0.30, 0.54), (4.54, -0.30, 0.54), 0.03, count=4, offset=(0, 0.20, 0))
    b.tube("electrical.ground_strap", "Ground strap", "electrical", CU, (1.95, -0.50, 0.32), (2.20, -0.50, 0.26), 0.015, 0.002)
    b.tube("electrical.door_speaker_front_left", "Front left door speaker", "body", AL, (2.02, -0.900, 0.60), (2.02, -0.884, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_front_right", "Front right door speaker", "body", AL, (2.02, 0.884, 0.60), (2.02, 0.900, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_rear_left", "Rear left door speaker", "body", AL, (2.72, -0.900, 0.60), (2.72, -0.884, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_rear_right", "Rear right door speaker", "body", AL, (2.72, 0.884, 0.60), (2.72, 0.900, 0.60), 0.16, 0.02)
    for tag, x in (("front", 2.02), ("rear", 2.72)):
        for side, s in (("left", -1.0), ("right", 1.0)):
            b.box(f"electrical.window_motor_{tag}_{side}", f"{tag.title()} {side} window motor", "body", AL, (0.08, 0.03, 0.08), (x, s * 0.885, 0.75))
    b.box("electrical.amplifier", "Audio amplifier", "electrical", AL, (0.25, 0.18, 0.06), (3.50, -0.45, 0.47))
    # Cabin.
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.38
        b.box(f"cabin.front_seat_base_{side}", f"Front seat base, {side}", "cabin", AL, (0.40, 0.36, 0.06), (2.05, y, 0.29))
        b.box(f"cabin.front_seat_cushion_{side}", f"Front seat cushion, {side}", "cabin", FO, (0.50, 0.50, 0.12), (2.05, y, 0.50))
        b.box(f"cabin.front_seat_back_{side}", f"Front seat backrest, {side}", "cabin", FO, (0.12, 0.48, 0.55), (1.95, y, 0.88), rotation=(0, 10, 0))
        b.box(f"cabin.front_headrest_{side}", f"Front headrest, {side}", "cabin", FO, (0.10, 0.24, 0.16), (1.88, y, 1.26))
        b.box(f"cabin.front_seat_belt_{side}", f"Front seat belt, {side}", "cabin", RB, (0.03, 0.06, 0.65), (1.93, y, 0.80))
    b.box("cabin.rear_cushion", "Rear seat cushion", "cabin", FO, (0.52, 0.40, 0.12), (2.95, -0.42, 0.48), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_backrest", "Rear seat backrest", "cabin", FO, (0.12, 0.40, 0.52), (3.23, -0.42, 0.86), rotation=(0, 10, 0), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_headrest", "Rear headrest", "cabin", FO, (0.09, 0.24, 0.14), (3.27, -0.42, 1.21), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_bench_base", "Rear bench base", "cabin", AL, (0.50, 1.30, 0.04), (2.95, 0, 0.357))
    b.box("cabin.dashboard", "Dashboard", "cabin", CF, (0.22, 1.45, 0.10), (1.52, 0, 0.92))
    b.box("cabin.instrument_cluster", "Instrument cluster", "cabin", CF, (0.06, 0.36, 0.14), (1.34, -0.38, 0.98))
    b.box("cabin.center_console", "Center console", "cabin", CF, (0.55, 0.22, 0.16), (2.09, 0, 0.54))
    b.box("cabin.glovebox", "Glovebox door", "cabin", CF, (0.03, 0.35, 0.14), (1.42, 0.50, 0.80))
    b.box("cabin.interior_mirror", "Interior mirror", "cabin", AL, (0.03, 0.24, 0.07), (1.78, 0, 1.28))
    b.box("cabin.parcel_shelf", "Rear parcel shelf", "cabin", AL, (0.28, 1.30, 0.015), (3.50, 0, 1.10))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"cabin.armrest_front_{side}", f"Front door armrest, {side}", "body", FO, (0.40, 0.06, 0.06), (1.975, s * 0.872, 0.86))
        b.box(f"cabin.armrest_rear_{side}", f"Rear door armrest, {side}", "body", FO, (0.40, 0.06, 0.06), (2.725, s * 0.872, 0.86))
        b.box(f"cabin.map_pocket_front_{side}", f"Front door map pocket, {side}", "body", CF, (0.35, 0.020, 0.10), (1.975, s * 0.885, 0.68))
        b.box(f"cabin.map_pocket_rear_{side}", f"Rear door map pocket, {side}", "body", CF, (0.35, 0.020, 0.10), (2.725, s * 0.885, 0.68))
        b.box(f"cabin.floor_mat_front_{side}", f"Front floor mat, {side}", "cabin", RB, (0.42, 0.40, 0.008), (2.05, s * 0.40, 0.255))
        b.box(f"cabin.floor_mat_rear_{side}", f"Rear floor mat, {side}", "cabin", RB, (0.42, 0.40, 0.008), (2.95, s * 0.40, 0.255))
        b.box(f"cabin.rear_seat_belt_{side}", f"Rear seat belt, {side}", "cabin", RB, (0.03, 0.06, 0.60), (3.15, s * 0.38, 0.80))
        b.box(f"cabin.sun_visor_{side}", f"Sun visor, {side}", "cabin", FO, (0.02, 0.35, 0.14), (1.70, s * 0.35, 1.37))
        b.box(f"cabin.air_vent_inner_{side}", f"Inner dashboard vent, {side}", "cabin", CF, (0.03, 0.16, 0.06), (1.405, s * 0.28, 0.95))
        b.box(f"cabin.air_vent_outer_{side}", f"Outer dashboard vent, {side}", "cabin", CF, (0.03, 0.16, 0.06), (1.405, s * 0.60, 0.95))
    # Fuel system.
    b.tube("fuel.tank", "Fuel tank", "fuel", AL, (3.40, -0.50, 0.15), (3.40, 0.50, 0.15), 0.18, 0.004)
    b.box("fuel.tank_strap_front", "Fuel tank strap, front", "fuel", AL, (0.04, 1.04, 0.02), (3.20, 0, 0.42))
    b.box("fuel.tank_strap_rear", "Fuel tank strap, rear", "fuel", AL, (0.04, 1.04, 0.02), (3.60, 0, 0.42))
    b.tube("fuel.filler_neck", "Fuel filler neck", "fuel", RB, (3.50, 0.55, 0.60), (4.28, 0.80, 0.80), 0.05, 0.003)
    b.rod("fuel.pump", "Fuel pump", "fuel", AL, (3.40, 0, 0.20), (3.40, 0, 0.30), 0.10)
    b.rod("fuel.filter", "Fuel filter", "fuel", AL, (3.40, 0.20, 0.26), (3.55, 0.20, 0.26), 0.07)
    b.rod("fuel.evap_canister", "EVAP canister", "fuel", AL, (3.00, 0.50, 0.28), (3.15, 0.50, 0.28), 0.06)
    b.tube("fuel.supply_line", "Fuel supply line", "fuel", ST, (3.20, -0.40, 0.21), (1.10, -0.20, 0.32), 0.012, 0.002)
    b.tube("fuel.return_line", "Fuel return line", "fuel", ST, (3.20, 0.40, 0.21), (1.10, 0.20, 0.32), 0.012, 0.002)
    # Additional typical components: brake hydraulics and pedals, shifter, sensors, washer.
    b.tube("body.brake_booster", "Brake booster", "body", ST, (1.26, -0.48, 0.75), (1.35, -0.48, 0.75), 0.16, 0.010)
    b.rod("body.brake_master_cylinder", "Brake master cylinder", "body", AL, (1.355, -0.48, 0.75), (1.43, -0.48, 0.75), 0.07)
    b.box("body.brake_fluid_reservoir", "Brake fluid reservoir", "body", AL, (0.05, 0.10, 0.06), (1.38, -0.48, 0.82))
    for tag, x, s in (("front_left", 0.95, -1.0), ("front_right", 0.95, 1.0),
                      ("rear_left", 3.75, -1.0), ("rear_right", 3.75, 1.0)):
        b.rod(f"brakes.{tag}_wheel_speed_sensor", f"Wheel speed sensor, {tag.replace('_', ' ')}", "brakes", ST,
              (x - 0.155, s * 0.685, 0.45), (x - 0.155, s * 0.675, 0.45), 0.015)
    b.rod("cabin.brake_pedal", "Brake pedal", "cabin", ST, (1.44, -0.18, 0.30), (1.47, -0.18, 0.63), 0.018)
    b.box("cabin.brake_pedal_pad", "Brake pedal pad", "cabin", RB, (0.020, 0.09, 0.11), (1.462, -0.18, 0.70))
    b.rod("cabin.accelerator_pedal", "Accelerator pedal arm", "cabin", ST, (1.47, -0.68, 0.32), (1.445, -0.68, 0.38), 0.015)
    b.box("cabin.accelerator_pedal_pad", "Accelerator pedal pad", "cabin", RB, (0.020, 0.08, 0.16), (1.43, -0.68, 0.47))
    b.rod("cabin.gear_shifter", "Gear shifter lever", "cabin", ST, (2.20, 0, 0.625), (2.20, 0, 0.80), 0.022)
    b.box("cabin.gear_shifter_knob", "Gear shifter knob", "cabin", RB, (0.055, 0.055, 0.055), (2.20, 0, 0.835))
    b.tube("cabin.shift_cable", "Shift cable", "cabin", ST, (2.19, 0.03, 0.632), (1.80, 0.03, 0.628), 0.008, 0.001)
    b.rod("exhaust.oxygen_sensor", "Exhaust oxygen sensor", "exhaust", ST, (2.25, -0.08, 0.395), (2.25, -0.08, 0.445), 0.018)
    b.box("thermal.washer_reservoir", "Windshield washer reservoir", "thermal", AL, (0.14, 0.12, 0.18), (0.55, 0.72, 0.45))
    b.tube("thermal.washer_hose", "Windshield washer hose", "thermal", RB, (0.55, 0.72, 0.56), (0.78, 0.86, 0.68), 0.014, 0.002)
    b.tube("thermal.washer_hose_mid", "Windshield washer hose, middle section", "thermal", RB, (0.79, 0.86, 0.68), (1.32, 0.86, 0.78), 0.014, 0.002)
    b.tube("thermal.washer_hose_front", "Windshield washer hose, front section", "thermal", RB, (1.3325, 0.84625, 0.7875), (1.42, 0.75, 0.84), 0.014, 0.002)
    b.rod("body.lug_wrench", "Lug wrench", "body", ST, (4.05, 0.0, 0.75), (4.42, 0.0, 0.75), 0.020)
    add_car_fasteners(b, ST)
    apply_clearance_shifts(b, CAR_CLEARANCE_SHIFTS)
    add_road_detail_components(b, "car")
    car_roots, car_parents = car_hierarchy()
    return finish_builder(b, "body.mounting_plate", "body", (2.29, -0.04, 0.42), "CAR-PLT-001",
                          roots=car_roots, parents=car_parents, joints=CAR_JOINTS)


# ---------------------------------------------------------------------------
# Truck
# ---------------------------------------------------------------------------

TRUCK_WHEEL_POSITIONS = [("front_left", 1.35, -1.11), ("front_right", 1.35, 1.11),
                        ("rear_inner_left", 6.30, -0.81), ("rear_inner_right", 6.30, 0.81),
                        ("rear_outer_left", 6.30, -1.11), ("rear_outer_right", 6.30, 1.11)]
TRUCK_AXLES = {tag: ("wheels.front_axle" if tag.startswith("front") else "wheels.rear_axle")
               for tag, _, _ in TRUCK_WHEEL_POSITIONS}
TRUCK_BRAKE_TAGS = [tag for tag, _, _ in TRUCK_WHEEL_POSITIONS]


def add_truck_fasteners(b, ST):
    """Add representative lug, chassis, cargo, suspension, hinge and seat fasteners."""
    for tag, x, yw in TRUCK_WHEEL_POSITIONS:
        s = 1.0 if yw > 0 else -1.0
        for i in range(5):
            a = 2.0 * math.pi * i / 5.0 + math.pi / 10.0
            px, pz = x + 0.09 * math.cos(a), 0.475 + 0.09 * math.sin(a)
            b.rod(f"wheels.lug_bolt_{tag}_{i}", f"Wheel lug bolt, {tag.replace('_', ' ')} {i}", "wheels", ST,
                  (px, yw + s * 0.10, pz), (px, yw + s * 0.12, pz), 0.018)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"suspension.u_bolt_nut_front_{side}", f"Front U-bolt nut pair, {side}", "suspension", ST,
              (0.035, 0.035, 0.020), (1.20, s * 0.62, 0.675), count=2, offset=(0.30, 0, 0))
        b.box(f"suspension.u_bolt_nut_rear_{side}", f"Rear U-bolt nut pair, {side}", "suspension", ST,
              (0.035, 0.035, 0.020), (6.10, s * 0.62, 0.675), count=2, offset=(0.40, 0, 0))
        b.rod(f"chassis.crossmember_nut_{side}", f"Crossmember nut, {side}", "chassis", ST,
              (1.00, s * 0.51, 0.78), (1.00, s * 0.57, 0.78), 0.032, count=7, offset=(1.05, 0, 0))
        b.rod(f"cargo.roof_bow_washer_{side}", f"Roof bow washer, {side}", "cargo", ST,
              (3.30, s * 1.15, 3.34), (3.30, s * 1.18, 3.34), 0.026, count=5, offset=(1.05, 0, 0))
        b.rod(f"cargo.door_hinge_bolt_{side}", f"Rear door hinge bolt, {side}", "cargo", ST,
              (8.45, s * 1.13, 1.30), (8.50, s * 1.13, 1.30), 0.012, count=3, offset=(0, 0, 0.80))
        b.box(f"cab.door_hinge_bolt_{side}", f"Cab door hinge bolt, {side}", "cab", ST,
              (0.035, 0.035, 0.035), (0.72, s * 1.15, 1.70), count=2, offset=(0, 0, -0.45))
        b.rod(f"suspension.shock_bolt_front_{side}", f"Front shock bolt, {side}", "suspension", ST,
              (1.20, s * 0.76, 0.90), (1.20, s * 0.70, 0.90), 0.015)
        b.rod(f"suspension.shock_bolt_rear_{side}", f"Rear shock bolt, {side}", "suspension", ST,
              (6.10, s * 0.76, 0.90), (6.10, s * 0.70, 0.90), 0.015)
        b.rod(f"cabin.seat_mount_bolt_{side}", f"Seat mount bolt, {side}", "cabin", ST,
              (1.65, s * 0.58, 1.08), (1.65, s * 0.58, 1.12), 0.010, count=2, offset=(0.35, 0, 0))
    b.rod("chassis.cab_mount_washer", "Cab mount washer", "chassis", ST,
          (0.95, -0.45, 0.86), (0.95, -0.45, 0.87), 0.050, count=2, offset=(1.60, 0, 0))


def truck_hierarchy():
    roots = {"wheels": "wheels.front_axle"}
    p = {
        "wheels.front_left_wheel": "wheels.front_axle",
        "wheels.front_right_wheel": "wheels.front_axle",
        "wheels.rear_axle": "wheels.front_axle",
        "wheels.rear_inner_left_wheel": "wheels.rear_axle",
        "wheels.rear_inner_right_wheel": "wheels.rear_axle",
        "wheels.rear_outer_left_wheel": "wheels.rear_inner_left_wheel",
        "wheels.rear_outer_right_wheel": "wheels.rear_inner_right_wheel",
        "chassis.rail_right": "chassis.rail_left",
        "chassis.crossmember": "chassis.rail_left",
        "chassis.gusset_left": "chassis.crossmember",
        "chassis.gusset_right": "chassis.crossmember",
        "chassis.crossmember_bolt_left": "chassis.crossmember",
        "chassis.crossmember_bolt_right": "chassis.crossmember",
        "chassis.crossmember_nut_left": "chassis.crossmember_bolt_left",
        "chassis.crossmember_nut_right": "chassis.crossmember_bolt_right",
        "chassis.cargo_mount_bolt_left": "chassis.rail_left",
        "chassis.cargo_mount_bolt_right": "chassis.rail_right",
        "chassis.rear_underride_bar": "chassis.rail_left",
        "chassis.underride_support_left": "chassis.rear_underride_bar",
        "chassis.underride_support_right": "chassis.rear_underride_bar",
        "chassis.cab_mount_left": "chassis.rail_left",
        "chassis.cab_mount_right": "chassis.rail_right",
        "chassis.cab_mount_bolt": "chassis.cab_mount_left",
        "chassis.cab_mount_washer": "chassis.cab_mount_bolt",
        "chassis.mudflap_outer_left": "chassis.rail_left",
        "chassis.mudflap_outer_right": "chassis.rail_right",
        "chassis.mudflap_inner_left": "chassis.rail_left",
        "chassis.mudflap_inner_right": "chassis.rail_right",
        "chassis.mudflap_front_left": "chassis.rail_left",
        "chassis.mudflap_front_right": "chassis.rail_right",
        "chassis.side_guard_left": "chassis.rail_left",
        "chassis.side_guard_right": "chassis.rail_right",
        "chassis.side_guard_bracket_left": "chassis.side_guard_left",
        "chassis.side_guard_bracket_right": "chassis.side_guard_right",
        "chassis.mounting_plate": "chassis.crossmember",
        "cargo.side_left": "cargo.floor",
        "cargo.side_right": "cargo.floor",
        "cargo.roof": "cargo.side_left",
        "cargo.roof_bow": "cargo.roof",
        "cargo.roof_bow_bolt_left": "cargo.roof_bow",
        "cargo.roof_bow_bolt_right": "cargo.roof_bow",
        "cargo.roof_bow_washer_left": "cargo.roof_bow_bolt_left",
        "cargo.roof_bow_washer_right": "cargo.roof_bow_bolt_right",
        "cargo.front_wall": "cargo.floor",
        "cargo.rear_door_left": "cargo.floor",
        "cargo.rear_door_right": "cargo.floor",
        "cargo.lock_rod_left": "cargo.rear_door_left",
        "cargo.lock_rod_right": "cargo.rear_door_right",
        "cargo.door_handle_left": "cargo.rear_door_left",
        "cargo.door_handle_right": "cargo.rear_door_right",
        "cargo.door_hinge_left": "cargo.rear_door_left",
        "cargo.door_hinge_right": "cargo.rear_door_right",
        "cargo.door_hinge_bolt_left": "cargo.door_hinge_left",
        "cargo.door_hinge_bolt_right": "cargo.door_hinge_right",
        "cargo.corner_post_front_left": "cargo.floor",
        "cargo.corner_post_front_right": "cargo.floor",
        "cargo.corner_post_rear_left": "cargo.floor",
        "cargo.corner_post_rear_right": "cargo.floor",
        "cargo.side_rib_left": "cargo.side_left",
        "cargo.side_rib_right": "cargo.side_right",
        "cargo.tie_rail_left_low": "cargo.side_left",
        "cargo.tie_rail_left_high": "cargo.side_left",
        "cargo.tie_rail_right_low": "cargo.side_right",
        "cargo.tie_rail_right_high": "cargo.side_right",
        "cargo.tie_down_ring_left": "cargo.side_left",
        "cargo.tie_down_ring_right": "cargo.side_right",
        "cargo.interior_light_front": "cargo.roof",
        "cargo.interior_light_rear": "cargo.roof",
        "cargo.work_light": "cargo.rear_door_left",
        "cargo.rear_step": "cargo.floor",
        "cab.roof": "cab.floor",
        "cab.roof_header": "cab.roof",
        "cab.back_wall": "cab.floor",
        "cab.front_lower_panel": "cab.floor",
        "cab.front_apron": "cab.front_lower_panel",
        "cab.windshield": "cab.roof",
        "cab.a_pillar_left": "cab.floor",
        "cab.a_pillar_right": "cab.floor",
        "cab.roof_side_rail_left": "cab.roof",
        "cab.roof_side_rail_right": "cab.roof",
        "cab.front_bumper": "cab.front_lower_panel",
        "cab.grille": "cab.front_apron",
        "suspension.front_leaf_right": "suspension.front_leaf_left",
        "suspension.rear_leaf_left": "suspension.front_leaf_left",
        "suspension.rear_leaf_right": "suspension.front_leaf_left",
        "suspension.front_hanger_front_left": "suspension.front_leaf_left",
        "suspension.front_hanger_rear_left": "suspension.front_leaf_left",
        "suspension.rear_hanger_front_left": "suspension.rear_leaf_left",
        "suspension.rear_hanger_rear_left": "suspension.rear_leaf_left",
        "suspension.front_hanger_front_right": "suspension.front_leaf_right",
        "suspension.front_hanger_rear_right": "suspension.front_leaf_right",
        "suspension.rear_hanger_front_right": "suspension.rear_leaf_right",
        "suspension.rear_hanger_rear_right": "suspension.rear_leaf_right",
        "suspension.torque_rod_left": "suspension.rear_leaf_left",
        "suspension.torque_rod_right": "suspension.rear_leaf_right",
        "suspension.front_sway_bar": "suspension.front_leaf_left",
        "suspension.sway_link_left": "suspension.front_sway_bar",
        "suspension.sway_link_right": "suspension.front_sway_bar",
        "steering.pitman_arm": "steering.gearbox",
        "steering.drag_link": "steering.pitman_arm",
        "steering.tie_rod": "steering.drag_link",
        "steering.kingpin_left": "steering.tie_rod",
        "steering.kingpin_right": "steering.tie_rod",
        "steering.column": "steering.gearbox",
        "steering.u_joint_lower": "steering.column",
        "steering.u_joint_upper": "steering.u_joint_lower",
        "steering.wheel_ring": "steering.column",
        "steering.wheel_spoke_0": "steering.wheel_ring",
        "steering.wheel_spoke_1": "steering.wheel_ring",
        "steering.wheel_spoke_2": "steering.wheel_ring",
        "powertrain.cylinder_head": "powertrain.engine_block",
        "powertrain.valve_cover": "powertrain.cylinder_head",
        "powertrain.oil_pan": "powertrain.engine_block",
        "powertrain.intake_manifold": "powertrain.cylinder_head",
        "powertrain.exhaust_manifold": "powertrain.cylinder_head",
        "powertrain.turbocharger": "powertrain.exhaust_manifold",
        "powertrain.injector": "powertrain.cylinder_head",
        "powertrain.alternator": "powertrain.engine_block",
        "powertrain.starter": "powertrain.engine_block",
        "powertrain.air_compressor": "powertrain.engine_block",
        "powertrain.power_steering_pump": "powertrain.engine_block",
        "powertrain.timing_cover": "powertrain.engine_block",
        "powertrain.accessory_belt": "powertrain.engine_block",
        "powertrain.dipstick": "powertrain.engine_block",
        "powertrain.piston": "powertrain.engine_block",
        "powertrain.connecting_rod": "powertrain.piston",
        "powertrain.crankshaft": "powertrain.connecting_rod",
        "powertrain.camshaft": "powertrain.cylinder_head",
        "powertrain.cylinder_liner": "powertrain.engine_block",
        "powertrain.engine_mount_left": "powertrain.engine_block",
        "powertrain.engine_mount_right": "powertrain.engine_block",
        "powertrain.transmission_case": "powertrain.engine_block",
        "powertrain.clutch_housing": "powertrain.transmission_case",
        "powertrain.transmission_mount": "powertrain.transmission_case",
        "powertrain.input_shaft": "powertrain.transmission_case",
        "powertrain.output_shaft": "powertrain.transmission_case",
        "powertrain.gear": "powertrain.transmission_case",
        "powertrain.driveshaft_front": "powertrain.transmission_case",
        "powertrain.center_bearing": "powertrain.transmission_case",
        "powertrain.driveshaft_rear": "powertrain.center_bearing",
        "powertrain.differential": "powertrain.half_shaft_left",
        "powertrain.half_shaft_left": "powertrain.transmission_case",
        "powertrain.half_shaft_right": "powertrain.transmission_case",
        "exhaust.connector": "exhaust.downpipe",
        "exhaust.muffler": "exhaust.connector",
        "exhaust.stack": "exhaust.muffler",
        "exhaust.stack_shield": "exhaust.stack",
        "exhaust.hanger": "exhaust.muffler",
        "thermal.fan_shroud": "thermal.radiator",
        "thermal.fan_hub": "thermal.radiator",
        "thermal.fan_blade_0": "thermal.fan_hub",
        "thermal.fan_blade_1": "thermal.fan_hub",
        "thermal.fan_blade_2": "thermal.fan_hub",
        "thermal.fan_blade_3": "thermal.fan_hub",
        "thermal.fan_blade_4": "thermal.fan_hub",
        "thermal.fan_blade_5": "thermal.fan_hub",
        "thermal.intercooler": "thermal.radiator",
        "thermal.upper_hose": "thermal.radiator",
        "thermal.lower_hose": "thermal.radiator",
        "thermal.coolant_reservoir": "thermal.radiator",
        "thermal.air_filter_housing": "thermal.radiator",
        "thermal.air_intake_tube": "thermal.air_filter_housing",
        "thermal.heater_core": "thermal.radiator",
        "thermal.radiator_mount": "thermal.radiator",
        "electrical.battery_right": "electrical.battery_left",
        "electrical.battery_tray_left": "electrical.battery_left",
        "electrical.battery_tray_right": "electrical.battery_right",
        "electrical.battery_cable_left": "electrical.battery_left",
        "electrical.battery_cable_right": "electrical.battery_right",
        "cabin.seat_base_right": "cabin.seat_base_left",
        "cabin.sleeper_base": "cabin.seat_base_left",
        "cabin.sleeper_mattress": "cabin.sleeper_base",
        "cabin.dashboard": "cabin.seat_base_left",
        "cabin.instrument_cluster": "cabin.dashboard",
        "cabin.center_console": "cabin.dashboard",
        "cabin.glovebox": "cabin.dashboard",
        "cabin.dome_light": "cabin.dashboard",
        "lighting.headlight_right": "lighting.headlight_left",
        "lighting.turn_signal_left": "lighting.headlight_left",
        "lighting.turn_signal_right": "lighting.headlight_right",
        "lighting.roof_marker": "lighting.headlight_left",
        "lighting.side_marker_left": "lighting.headlight_left",
        "lighting.side_marker_right": "lighting.headlight_right",
        "lighting.tail_left": "lighting.headlight_left",
        "lighting.tail_right": "lighting.headlight_right",
        "lighting.reverse_left": "lighting.tail_left",
        "lighting.reverse_right": "lighting.tail_right",
        "lighting.plate_front": "lighting.headlight_left",
        "lighting.plate_rear": "lighting.tail_left",
        "lighting.plate_lamp": "lighting.plate_rear",
    }
    for tag, x, yw in TRUCK_WHEEL_POSITIONS:
        p[f"wheels.{tag}_wheel"] = TRUCK_AXLES[tag]
        for i in range(5):
            p[f"wheels.lug_bolt_{tag}_{i}"] = f"wheels.{tag}_wheel"
    for side in ("left", "right"):
        p[f"cab.door_hinge_mount_{side}"] = "cab.front_lower_panel"
        p[f"cab.door_hinge_upper_{side}"] = f"cab.door_hinge_mount_{side}"
        p[f"cab.door_hinge_lower_{side}"] = f"cab.door_hinge_upper_{side}"
        p[f"cab.door_lower_{side}"] = f"cab.door_hinge_upper_{side}"
        p[f"cab.side_window_{side}"] = f"cab.door_lower_{side}"
        p[f"cab.window_top_rail_{side}"] = f"cab.side_window_{side}"
        p[f"cab.b_pillar_{side}"] = f"cab.side_window_{side}"
        p[f"cab.door_handle_{side}"] = f"cab.door_lower_{side}"
        p[f"cab.mirror_arm_{side}"] = f"cab.door_lower_{side}"
        p[f"cab.mirror_{side}"] = f"cab.mirror_arm_{side}"
        p[f"cab.door_hinge_bolt_{side}"] = f"cab.door_hinge_upper_{side}"
        p[f"cab.door_latch_{side}"] = f"cab.door_lower_{side}"
        p[f"cab.door_check_strap_{side}"] = f"cab.door_lower_{side}"
        p[f"cab.step_{side}"] = "cab.floor"
        p[f"cab.step_bracket_front_{side}"] = f"cab.step_{side}"
        p[f"cab.step_bracket_rear_{side}"] = f"cab.step_{side}"
        p[f"cab.grab_handle_{side}"] = f"cab.b_pillar_{side}"
        p[f"cab.wiper_{side}"] = "cab.windshield"
        p[f"cab.sun_visor_{side}"] = "cab.windshield"
        p[f"cab.air_horn_{side}"] = "cab.roof"
        p[f"suspension.front_shock_{side}"] = f"suspension.front_leaf_{side}"
        p[f"suspension.rear_shock_{side}"] = f"suspension.rear_leaf_{side}"
        p[f"suspension.front_bump_stop_{side}"] = f"suspension.front_leaf_{side}"
        p[f"suspension.rear_bump_stop_{side}"] = f"suspension.rear_leaf_{side}"
        p[f"suspension.u_bolt_front_{side}"] = f"suspension.front_leaf_{side}"
        p[f"suspension.u_bolt_rear_{side}"] = f"suspension.rear_leaf_{side}"
        p[f"suspension.u_bolt_nut_front_{side}"] = f"suspension.u_bolt_front_{side}"
        p[f"suspension.u_bolt_nut_rear_{side}"] = f"suspension.u_bolt_rear_{side}"
        p[f"suspension.shock_bolt_front_{side}"] = f"suspension.front_shock_{side}"
        p[f"suspension.shock_bolt_rear_{side}"] = f"suspension.rear_shock_{side}"
        p[f"cabin.seat_mount_bolt_{side}"] = f"cabin.seat_base_{side}"
        for part in ("seat_cushion", "seat_backrest", "headrest", "armrest_inner", "armrest_outer",
                     "seat_belt", "grab_handle", "floor_mat", "air_vent"):
            p[f"cabin.{part}_{side}"] = f"cabin.seat_base_{side}"
        p[f"cabin.door_armrest_{side}"] = f"cab.door_lower_{side}"
    for tag in TRUCK_BRAKE_TAGS:
        if tag != "front_left":
            p[f"brakes.{tag}_rotor"] = "brakes.front_left_rotor"
        p[f"brakes.{tag}_caliper"] = f"brakes.{tag}_rotor"
        p[f"brakes.{tag}_chamber"] = f"brakes.{tag}_caliper"
        p[f"brakes.{tag}_slack_adjuster"] = f"brakes.{tag}_caliper"
    for name, rotor in (("front_left", "brakes.front_left_rotor"), ("front_right", "brakes.front_right_rotor"),
                        ("rear_left", "brakes.rear_inner_left_rotor"), ("rear_right", "brakes.rear_outer_right_rotor")):
        p[f"brakes.{name}_axle_hose"] = rotor
    for i in range(3):
        p[f"fuel.air_tank_{i}"] = "fuel.tank"
        p[f"fuel.air_tank_bracket_{i}"] = "fuel.tank"
    p["fuel.cap"] = "fuel.filler_neck"
    p["fuel.filler_neck"] = "fuel.tank"
    p["fuel.water_separator"] = "fuel.tank"
    p["chassis.air_dryer"] = "chassis.rail_left"
    p["cabin.brake_pedal"] = "cabin.dashboard"
    p["cabin.brake_pedal_pad"] = "cabin.brake_pedal"
    p["cabin.clutch_pedal"] = "cabin.dashboard"
    p["cabin.clutch_pedal_pad"] = "cabin.clutch_pedal"
    p["cabin.accelerator_pedal"] = "cabin.dashboard"
    p["cabin.accelerator_pedal_pad"] = "cabin.accelerator_pedal"
    p["cabin.gear_shifter"] = "cabin.center_console"
    p["cabin.gear_shifter_knob"] = "cabin.gear_shifter"
    p["electrical.battery_disconnect"] = "electrical.battery_left"
    p["fuel.tank_strap_front"] = "fuel.tank"
    p["fuel.tank_strap_rear"] = "fuel.tank"
    p["fuel.supply_line"] = "fuel.tank"
    p["fuel.return_line"] = "fuel.tank"
    p["fuel.air_line_primary"] = "fuel.air_tank_0"
    p["fuel.air_line_secondary"] = "fuel.air_tank_1"
    return roots, p


TRUCK_JOINTS = (
    [revolute(f"wheel_spin_{tag}", f"wheels.{tag}_wheel",
              f"wheels.rear_inner_{tag.split('_')[-1]}_wheel" if tag.startswith("rear_outer") else TRUCK_AXLES[tag],
              [0, 1, 0], -3.14, 3.14,
              parent_index=1 if tag == "rear_inner_left" else 0)
     for tag, _, _ in TRUCK_WHEEL_POSITIONS]
    + [revolute("steering_wheel_spin", "steering.wheel_ring", "steering.column", [1, 0, 0], -3.14, 3.14)]
    + [revolute("cab_door_hinge_left", "cab.door_hinge_upper_left", "cab.door_hinge_mount_left", [0, 0, 1], -1.2, 0.0),
       revolute("cab_door_hinge_right", "cab.door_hinge_upper_right", "cab.door_hinge_mount_right", [0, 0, 1], 0.0, 1.2)]
    + [prismatic(f"suspension_travel_{axle}_{side}", f"suspension.{axle}_shock_{side}",
                 f"suspension.{axle}_leaf_{side}", [0, 0, 1], -0.015, 0.015)
       for side in ("left", "right") for axle in ("front", "rear")]
    + [revolute("driveshaft_front_spin", "powertrain.driveshaft_front", "powertrain.transmission_case", [1, 0, 0], -3.14, 3.14),
       revolute("driveshaft_rear_spin", "powertrain.driveshaft_rear", "powertrain.center_bearing", [1, 0, 0], -3.14, 3.14),
       revolute("differential_spin", "powertrain.differential", "powertrain.half_shaft_left", [0, 1, 0], -3.14, 3.14),
       revolute("fan_spin", "thermal.fan_hub", "thermal.radiator", [1, 0, 0], -3.14, 3.14)]
)




TRUCK_CLEARANCE_SHIFTS = {'brakes.front_left_axle_hose': [0.056112237, 0.021112237, -0.059427204],
 'brakes.front_left_chamber': [0.0, -0.0115, 0.0],
 'brakes.rear_inner_left_chamber': [0.0, 0.1515, 0.0],
 'brakes.rear_inner_left_slack_adjuster': [0.0, 0.0365, 0.018913151],
 'brakes.rear_inner_right_chamber': [0.0, -0.1515, 0.0],
 'brakes.rear_inner_right_slack_adjuster': [0.0, -0.0365, 0.018913151],
 'brakes.rear_outer_left_chamber': [0.0, -0.0115, 0.0465],
 'brakes.rear_outer_left_slack_adjuster': [0.0, 0.078, 0.018913151],
 'brakes.rear_outer_right_chamber': [0.0, 0.0115, 0.0465],
 'brakes.rear_outer_right_slack_adjuster': [0.0, -0.078, 0.018913151],
 'brakes.front_right_axle_hose': [0.056112237, -0.021112237, -0.026927204],
 'brakes.front_right_chamber': [0.0, 0.0115, 0.0],
 'brakes.rear_left_axle_hose': [0.016112237, 0.186112237, 0.0],
 'brakes.rear_right_axle_hose': [0.016112237, -0.186112237, 0.0],
 'cab.a_pillar_left': [-0.260058512, -0.054, 0.007013266],
 'cab.a_pillar_right': [-0.260058512, 0.054, 0.007013266],
 'cab.door_handle_left': [0.0, -0.0135, 0.0],
 'cab.door_handle_right': [0.0, 0.0135, 0.0],
 'cab.door_hinge_bolt_left': [0.0, 0.049, 0.0],
 'cab.door_hinge_bolt_right': [0.0, -0.049, 0.0],
 'cab.door_hinge_lower_left': [0.0, -0.0265, 0.0],
 'cab.door_hinge_lower_right': [0.0, 0.0265, 0.0],
 'cab.door_hinge_upper_left': [0.0, -0.0265, 0.0],
 'cab.door_hinge_upper_right': [0.0, 0.0265, 0.0],
 'cab.door_latch_left': [0.0, 0.0115, 0.0],
 'cab.door_latch_right': [0.0, -0.0115, 0.0],
 'cab.mirror_arm_left': [-0.011850042, 0.0, 0.183654056],
 'cab.mirror_arm_right': [-0.011850042, 0.0, 0.183654056],
 'cab.step_bracket_front_left': [-0.1065, 0.0, 0.0],
 'cab.step_bracket_front_right': [-0.1065, 0.0, 0.0],
 'cab.step_bracket_rear_left': [0.0, 0.1515, 0.0165],
 'cab.step_bracket_rear_right': [0.0, -0.1515, 0.0165],
 'cab.sun_visor_left': [0.101566695, 0.0, 0.0],
 'cab.sun_visor_right': [0.101566695, 0.0, 0.0],
 'cab.wiper_left': [-0.112695161, 0.0, 0.0],
 'cab.wiper_right': [-0.112695161, 0.0, 0.0],
 'cabin.air_vent_left': [0.0115, 0.0, 0.0],
 'cabin.air_vent_right': [0.1515, 0.033896246, 0.0],
 'cabin.door_armrest_left': [0.0, 0.0115, 0.0],
 'cabin.door_armrest_right': [0.0, -0.0115, 0.0],
 'cabin.glovebox': [0.0165, 0.0, 0.0],
 'cabin.seat_belt_left': [-0.1765, 0.0, 0.0],
 'cabin.seat_belt_right': [-0.1765, 0.0, 0.0],
 'cabin.seat_mount_bolt_left': [0.0, -0.1565, 0.0885],
 'cabin.seat_mount_bolt_right': [0.0, 0.1565, 0.0885],
 'cargo.door_handle_left': [-0.027, 0.0, 0.0],
 'cargo.door_handle_right': [-0.027, 0.0, 0.0],
 'cargo.door_hinge_bolt_left': [-0.0165, -0.0225, 0.0475],
 'cargo.door_hinge_bolt_right': [-0.0165, 0.0225, 0.0475],
 'cargo.door_hinge_left': [-0.0165, 0.0215, 0.0],
 'cargo.door_hinge_right': [-0.0165, -0.0215, 0.0],
 'cargo.interior_light_rear': [-0.0065, 0.0, 0.0],
 'cargo.roof_bow_bolt_left': [0.0325, 0.0, 0.0],
 'cargo.roof_bow_bolt_right': [0.0325, 0.0, 0.0],
 'cargo.roof_bow_washer_left': [0.0, 0.0, -0.0345],
 'cargo.roof_bow_washer_right': [0.0, 0.0, -0.0345],
 'cargo.work_light': [-0.0265, 0.0, 0.0],
 'chassis.cab_mount_bolt': [-0.0325, 0.0, 0.0015],
 'chassis.cab_mount_left': [0.0, 0.0915, 0.0],
 'chassis.cab_mount_right': [0.0, 0.0915, 0.0],
 'chassis.cab_mount_washer': [0.005, -0.0565, 0.0185],
 'chassis.cargo_mount_bolt_right': [0.025885944, 0.0, 0.0],
 'chassis.crossmember_bolt_left': [0.0, 0.0, 0.0265],
 'chassis.crossmember_bolt_right': [0.0, 0.0, 0.0265],
 'chassis.crossmember_nut_right': [0.0, -0.0015, 0.0],
 'chassis.mudflap_inner_left': [0.0, 0.0, -0.0655],
 'chassis.mudflap_inner_right': [0.0, 0.0, -0.0655],
 'chassis.side_guard_bracket_left': [-0.0915, 0.0, 0.0],
 'chassis.side_guard_bracket_right': [0.0, -0.009, 0.0],
 'exhaust.downpipe': [0.0, 0.0, -0.155651942],
 'exhaust.hanger': [0.0, 0.0, 0.1115],
 'exhaust.stack_shield': [0.1765, 0.0, 0.0],
 'fuel.air_line_primary': [0.0, 0.0, 0.04899693],
 'fuel.air_line_secondary': [0.0, 0.0, 0.048999531],
 'fuel.air_tank_bracket_0': [0.0, 0.0, 0.0065],
 'fuel.air_tank_bracket_1': [0.0, 0.0, 0.0065],
 'fuel.air_tank_bracket_2': [0.0, 0.0, 0.0065],
 'fuel.cap': [0.0, -0.054038076, 0.0],
 'fuel.filler_neck': [0.0, 0.0, 0.232318277],
 'fuel.tank_strap_front': [0.0, 0.0, 0.0115],
 'fuel.tank_strap_rear': [0.0, 0.0, 0.0115],
 'lighting.plate_rear': [-0.002, 0.0, 0.0],
 'lighting.side_marker_left': [0.0, 0.0095, 0.0],
 'lighting.side_marker_right': [0.0, -0.0095, 0.0],
 'powertrain.accessory_belt': [-0.0115, 0.0, 0.0],
 'powertrain.camshaft': [-0.0285, 0.016, 0.224],
 'powertrain.center_bearing': [-0.001768289, 0.0, -0.126491074],
 'powertrain.connecting_rod': [0.0165, 0.0, -0.081846154],
 'powertrain.injector': [-0.001950309, -0.003825646, 0.0715],
 'powertrain.power_steering_pump': [-0.0215, -0.0115, 0.0615],
 'powertrain.starter': [0.0, -0.2315, 0.0],
 'powertrain.timing_cover': [0.0, 0.0, -0.0715],
 'steering.drag_link': [0.0, -0.010056045, -0.103963427],
 'steering.kingpin_left': [0.1965, 0.0465, 0.0],
 'steering.kingpin_right': [0.1965, -0.0465, 0.0],
 'steering.pitman_arm': [0.0, 0.0665, 0.0],
 'steering.tie_rod': [0.069, -0.0185, -0.194],
 'steering.u_joint_lower': [0.0, 0.033896246, 0.0],
 'steering.u_joint_upper': [0.0, 0.053896246, 0.0],
 'steering.wheel_ring': [0.01, 0.0, 0.0],
 'steering.wheel_spoke_0': [0.0305, 0.009294229, 0.0],
 'steering.wheel_spoke_1': [0.0305, 0.0, 0.0],
 'steering.wheel_spoke_2': [0.0305, 0.0, -0.0105],
 'suspension.front_hanger_front_left': [-0.0215, -0.023, 0.0],
 'suspension.front_hanger_front_right': [0.0, 0.1315, 0.0],
 'suspension.front_hanger_rear_left': [0.0, 0.0, 0.064],
 'suspension.front_hanger_rear_right': [0.0215, 0.0, 0.0],
 'suspension.front_shock_right': [0.0, 0.018, 0.0],
 'suspension.rear_hanger_front_left': [-0.0215, 0.0, 0.0],
 'suspension.rear_hanger_front_right': [-0.0215, 0.0, 0.0],
 'suspension.rear_hanger_rear_left': [0.0215, 0.0, 0.0],
 'suspension.rear_hanger_rear_right': [0.0215, 0.0, 0.0],
 'suspension.rear_shock_left': [0.0, 0.0715, 0.0],
 'suspension.rear_shock_right': [0.0, -0.0715, 0.0],
 'suspension.shock_bolt_front_left': [0.029, 0.0, 0.0],
 'suspension.shock_bolt_front_right': [0.029, 0.0, 0.0],
 'suspension.shock_bolt_rear_left': [0.0, 0.0, 0.059],
 'suspension.shock_bolt_rear_right': [0.0, 0.0, 0.059],
 'suspension.sway_link_left': [0.0, 0.0125, 0.0],
 'suspension.sway_link_right': [-0.062093728, 0.029, -0.032483965],
 'suspension.torque_rod_left': [-0.083241315, 0.0, 0.0],
 'suspension.torque_rod_right': [-0.083241315, 0.0, 0.0],
 'suspension.u_bolt_front_left': [0.0, -0.0455, 0.0],
 'suspension.u_bolt_front_right': [0.0, -0.0455, -0.0615],
 'suspension.u_bolt_nut_front_left': [0.0, 0.0, 0.009],
 'suspension.u_bolt_nut_front_right': [0.0, 0.0, 0.009],
 'suspension.u_bolt_nut_rear_left': [0.039, -0.014, 0.0],
 'suspension.u_bolt_nut_rear_right': [0.039, 0.014, 0.0],
 'suspension.u_bolt_rear_left': [0.0305, -0.0405, -0.0625],
 'suspension.u_bolt_rear_right': [0.0305, 0.0405, -0.0625],
 'thermal.air_intake_tube': [0.0, -0.170079955, 0.168742763],
 'thermal.fan_blade_0': [0.0535, 0.0, -0.1465],
 'thermal.fan_blade_1': [0.0, 0.293820508, 0.0],
 'thermal.fan_blade_2': [0.0, -0.293820508, 0.0],
 'thermal.fan_blade_3': [0.0535, 0.0, -0.1465],
 'thermal.fan_blade_4': [0.0, 0.0, -0.260878222],
 'thermal.fan_blade_5': [0.0, 0.0, -0.260878222],
 'thermal.fan_hub': [0.0635, 0.0, -0.1865],
 'thermal.lower_hose': [-0.012805795, -0.091236194, 0.0],
 'thermal.radiator_mount': [0.0515, 0.0, 0.0],
 'thermal.upper_hose': [0.0, -0.209992778, 0.171393143],
 'wheels.lug_bolt_front_right_3': [0.0, 0.0685, -0.107688471],
 'wheels.lug_bolt_rear_inner_left_0': [0.004904914, 0.0, 0.0],
 'wheels.lug_bolt_rear_inner_left_1': [0.0, -0.0685, 0.0905],
 'wheels.lug_bolt_rear_inner_left_2': [-0.004904914, 0.0, 0.0],
 'wheels.lug_bolt_rear_inner_left_3': [0.0, 0.0, -0.017688471],
 'wheels.lug_bolt_rear_inner_left_4': [0.0, 0.0, -0.017688471],
 'wheels.lug_bolt_rear_inner_right_0': [0.004904914, 0.0, 0.0],
 'wheels.lug_bolt_rear_inner_right_1': [0.0, 0.0685, 0.0905],
 'wheels.lug_bolt_rear_inner_right_2': [-0.004904914, 0.0, 0.0],
 'wheels.lug_bolt_rear_inner_right_3': [0.0, 0.0, -0.017688471],
 'wheels.lug_bolt_rear_inner_right_4': [0.0, 0.0, -0.017688471]}

def build_truck():
    b = Builder(
        "TRUCK", "truck-box-01", "truck",
        "8.50 m Class 6 box truck concept",
        "Cab-over box truck with ladder frame, 2.50 m wide cargo body, six wheels, suspension, powertrain, air brakes, fuel and air systems, thermal, cab, and lighting.",
        (8.50, 2.50, 3.40), 12000.0,
    )
    AL, ST, CF, GL, RB, FO, CU, LI = (
        "aluminum_6061_t6", "steel_1018_nominal", "carbon_fiber_epoxy", "glass_laminated",
        "rubber_tire", "seat_foam", "copper_wire", "lithium_ion_cell",
    )
    L, W, H = 8.50, 2.50, 3.40
    # Wheels and brakes. Six wheel positions: 2 front, 4 rear duals.
    wp = wheel_params(0.95, 0.28, 0.55, 0.025, 0.23, 0.45, 0.16, 0.16, 8, 0.04, 0.06)
    wheel_positions = [
        ("front_left", 1.35, -1.11), ("front_right", 1.35, 1.11),
        ("rear_inner_left", 6.30, -0.81), ("rear_inner_right", 6.30, 0.81),
        ("rear_outer_left", 6.30, -1.11), ("rear_outer_right", 6.30, 1.11),
    ]
    for tag, x, yw in wheel_positions:
        s = 1.0 if yw > 0 else -1.0
        name = tag.replace("_", " ")
        b.wheel(f"wheels.{tag}_wheel", f"Wheel, {name}", "wheels", RB, wp, (x, yw, 0.475))
        if tag == "rear_inner_left" or tag == "rear_inner_right":
            rotor_inner, rotor_outer = 0.085, 0.115
            caliper_y = s * (abs(yw) - 0.155)
            caliper_depth = 0.07
        elif tag.startswith("rear_outer"):
            rotor_inner, rotor_outer = 0.105, 0.135
            caliper_y = s * (abs(yw) - 0.16)
            caliper_depth = 0.04
        else:
            rotor_inner, rotor_outer = 0.16, 0.19
            caliper_y = s * (abs(yw) - 0.235)
            caliper_depth = 0.08
        b.rod(f"brakes.{tag}_rotor", f"Brake rotor, {name}", "brakes", ST,
              (x, s * (abs(yw) - rotor_inner), 0.475), (x, s * (abs(yw) - rotor_outer), 0.475), 0.34)
        b.box(f"brakes.{tag}_caliper", f"Brake caliper, {name}", "brakes", AL, (0.14, caliper_depth, 0.16), (x + 0.14, caliper_y, 0.595))
        b.rod(f"brakes.{tag}_chamber", f"Brake chamber, {name}", "brakes", ST, (x - 0.28, s * 0.52, 0.70), (x - 0.14, s * 0.52, 0.70), 0.10)
    b.tube("wheels.front_axle", "Front axle beam", "wheels", ST, (1.35, -0.90, 0.475), (1.35, 0.90, 0.475), 0.12, 0.02)
    b.tube("wheels.rear_axle", "Rear axle housing", "wheels", ST, (6.30, 0.17, 0.475), (6.30, 0.61, 0.475), 0.16, 0.02, count=2, offset=(0, -0.78, 0))
    # Chassis.
    b.box("chassis.rail_left", "Chassis rail, left", "chassis", ST, (7.60, 0.06, 0.20), (4.55, -0.45, 0.78))
    b.box("chassis.rail_right", "Chassis rail, right", "chassis", ST, (7.60, 0.06, 0.20), (4.55, 0.45, 0.78))
    b.box("chassis.crossmember", "Chassis crossmember", "chassis", ST, (0.08, 0.80, 0.14), (1.00, 0, 0.27), count=7, offset=(1.05, 0, 0))
    b.box("chassis.gusset_left", "Frame gusset, left", "chassis", ST, (0.14, 0.06, 0.08), (1.00, -0.45, 0.93), count=4, offset=(1.05, 0, 0))
    b.box("chassis.gusset_right", "Frame gusset, right", "chassis", ST, (0.14, 0.06, 0.08), (1.00, 0.45, 0.93), count=4, offset=(1.05, 0, 0))
    b.box("chassis.rear_underride_bar", "Rear underride bar", "chassis", ST, (0.06, 2.20, 0.12), (8.46, 0, 0.42))
    b.box("chassis.underride_support_left", "Underride support, left", "chassis", ST, (0.10, 0.08, 0.45), (8.40, -0.55, 0.71))
    b.box("chassis.underride_support_right", "Underride support, right", "chassis", ST, (0.10, 0.08, 0.45), (8.40, 0.55, 0.71))
    b.box("chassis.cab_mount_left", "Cab mount, left", "chassis", RB, (0.16, 0.12, 0.08), (0.95, -0.45, 0.94))
    b.box("chassis.cab_mount_right", "Cab mount, right", "chassis", RB, (0.16, 0.12, 0.08), (0.95, 0.45, 0.94))
    b.box("chassis.mudflap_outer_left", "Rear mudflap, outer left", "chassis", RB, (0.02, 0.34, 0.42), (6.93, -1.06, 0.42))
    b.box("chassis.mudflap_outer_right", "Rear mudflap, outer right", "chassis", RB, (0.02, 0.34, 0.42), (6.93, 1.06, 0.42))
    b.box("chassis.mudflap_inner_left", "Rear mudflap, inner left", "chassis", RB, (0.02, 0.22, 0.42), (6.93, -0.58, 0.42))
    b.box("chassis.mudflap_inner_right", "Rear mudflap, inner right", "chassis", RB, (0.02, 0.22, 0.42), (6.93, 0.58, 0.42))
    b.box("chassis.side_guard_left", "Side underrun guard, left", "chassis", AL, (2.40, 0.012, 0.12), (4.00, -1.241, 0.55))
    b.box("chassis.side_guard_right", "Side underrun guard, right", "chassis", AL, (2.40, 0.025, 0.12), (4.00, 1.195, 0.55))
    b.box("chassis.side_guard_bracket_left", "Side guard bracket, left", "chassis", ST, (0.08, 0.06, 0.16), (3.00, -1.16, 0.65), count=2, offset=(2.0, 0, 0))
    b.box("chassis.side_guard_bracket_right", "Side guard bracket, right", "chassis", ST, (0.08, 0.06, 0.16), (3.00, 1.16, 0.65), count=2, offset=(2.0, 0, 0))
    b.rod("chassis.crossmember_bolt_left", "Crossmember bolt, left", "chassis", ST, (1.00, -0.56, 0.78), (1.00, -0.50, 0.78), 0.018, count=7, offset=(1.05, 0, 0))
    b.rod("chassis.crossmember_bolt_right", "Crossmember bolt, right", "chassis", ST, (1.00, 0.50, 0.78), (1.00, 0.56, 0.78), 0.018, count=7, offset=(1.05, 0, 0))
    b.rod("chassis.cargo_mount_bolt_left", "Cargo body mounting bolt, left", "chassis", ST, (3.05, -0.65, 0.90), (3.05, -0.65, 1.00), 0.022, count=8, offset=(0.65, 0, 0))
    b.rod("chassis.cargo_mount_bolt_right", "Cargo body mounting bolt, right", "chassis", ST, (3.05, 0.65, 0.90), (3.05, 0.65, 1.00), 0.022, count=8, offset=(0.65, 0, 0))
    b.rod("chassis.cab_mount_bolt", "Cab mounting bolt", "chassis", ST, (0.95, -0.45, 0.88), (0.95, -0.45, 0.96), 0.022, count=2, offset=(1.60, 0, 0))
    # Cargo box. Outer sides and roof set width and height.
    b.box("cargo.floor", "Cargo floor", "cargo", AL, (5.55, 2.40, 0.012), (5.675, 0, 1.014))
    b.box("cargo.side_left", "Cargo side wall, left", "cargo", AL, (5.55, 0.010, 2.32), (5.675, -1.245, 2.22))
    b.box("cargo.side_right", "Cargo side wall, right", "cargo", AL, (5.55, 0.010, 2.32), (5.675, 1.245, 2.22))
    b.box("cargo.roof", "Cargo roof", "cargo", AL, (5.55, 2.48, 0.012), (5.675, 0, 3.394))
    b.box("cargo.front_wall", "Cargo front wall", "cargo", AL, (0.020, 2.40, 2.32), (2.90, 0, 2.22))
    b.box("cargo.rear_door_left", "Cargo rear door, left", "cargo", AL, (0.015, 1.18, 2.22), (8.4925, -0.605, 2.19))
    b.box("cargo.rear_door_right", "Cargo rear door, right", "cargo", AL, (0.015, 1.18, 2.22), (8.4925, 0.605, 2.19))
    b.tube("cargo.lock_rod_left", "Rear door lock rod, left", "cargo", ST, (8.47, -0.30, 1.10), (8.47, -0.30, 3.25), 0.025, 0.004)
    b.tube("cargo.lock_rod_right", "Rear door lock rod, right", "cargo", ST, (8.47, 0.30, 1.10), (8.47, 0.30, 3.25), 0.025, 0.004)
    b.box("cargo.door_handle_left", "Rear door handle, left", "cargo", ST, (0.04, 0.18, 0.04), (8.463, -0.30, 1.90))
    b.box("cargo.door_handle_right", "Rear door handle, right", "cargo", ST, (0.04, 0.18, 0.04), (8.463, 0.30, 1.90))
    for tag, x in (("front", 2.95), ("rear", 8.40)):
        for side, s in (("left", -1.0), ("right", 1.0)):
            b.box(f"cargo.corner_post_{tag}_{side}", f"Cargo corner post, {tag} {side}", "cargo", AL, (0.08, 0.08, 2.32), (x, s * 1.20, 2.22))
            if tag == "rear":
                b.box(f"cargo.door_hinge_{side}", f"Rear door hinge, {side}", "cargo", ST, (0.05, 0.10, 0.08), (8.475, s * 1.13, 1.30), count=3, offset=(0, 0, 0.80))
    b.box("cargo.roof_bow", "Cargo roof bow", "cargo", AL, (0.05, 2.40, 0.06), (3.30, 0, 3.35), count=5, offset=(1.05, 0, 0))
    b.box("cargo.side_rib_left", "Cargo side rib, left", "cargo", AL, (0.05, 0.012, 2.20), (3.25, -1.224, 2.22), count=6, offset=(0.95, 0, 0))
    b.box("cargo.side_rib_right", "Cargo side rib, right", "cargo", AL, (0.05, 0.012, 2.20), (3.25, 1.224, 2.22), count=6, offset=(0.95, 0, 0))
    b.box("cargo.tie_rail_left_low", "Cargo tie rail, left low", "cargo", AL, (5.30, 0.02, 0.04), (5.675, -1.200, 1.75))
    b.box("cargo.tie_rail_left_high", "Cargo tie rail, left high", "cargo", AL, (5.30, 0.02, 0.04), (5.675, -1.200, 2.55))
    b.box("cargo.tie_rail_right_low", "Cargo tie rail, right low", "cargo", AL, (5.30, 0.02, 0.04), (5.675, 1.200, 1.75))
    b.box("cargo.tie_rail_right_high", "Cargo tie rail, right high", "cargo", AL, (5.30, 0.02, 0.04), (5.675, 1.200, 2.55))
    b.rod("cargo.roof_bow_bolt_left", "Roof bow bolt, left", "cargo", ST, (3.30, -1.17, 3.34), (3.30, -1.12, 3.34), 0.012, count=5, offset=(1.05, 0, 0))
    b.rod("cargo.roof_bow_bolt_right", "Roof bow bolt, right", "cargo", ST, (3.30, 1.12, 3.34), (3.30, 1.17, 3.34), 0.012, count=5, offset=(1.05, 0, 0))
    b.box("cargo.tie_down_ring_left", "Cargo tie-down ring, left", "cargo", AL, (0.04, 0.02, 0.06), (3.50, -1.22, 1.55), count=6, offset=(0.80, 0, 0))
    b.box("cargo.tie_down_ring_right", "Cargo tie-down ring, right", "cargo", AL, (0.04, 0.02, 0.06), (3.50, 1.22, 1.55), count=6, offset=(0.80, 0, 0))
    b.box("cargo.interior_light_front", "Cargo interior light, front", "cargo", GL, (0.06, 0.12, 0.03), (4.20, 0, 3.36))
    b.box("cargo.interior_light_rear", "Cargo interior light, rear", "cargo", GL, (0.06, 0.12, 0.03), (6.40, 0, 3.36))
    b.box("cargo.work_light", "Rear work light", "cargo", GL, (0.04, 0.12, 0.08), (8.445, 0.90, 2.95))
    b.box("cargo.rear_step", "Rear step", "cargo", AL, (0.12, 1.00, 0.05), (8.42, 0, 0.55))
    # Cab shell. Roof is below the cargo roof, which sets overall height.
    b.box("cab.floor", "Cab floor", "cab", AL, (2.42, 2.18, 0.02), (1.54, 0, 0.99))
    b.box("cab.roof", "Cab roof", "cab", AL, (1.92, 2.20, 0.02), (1.74, 0, 2.73))
    b.box("cab.roof_header", "Cab roof header", "cab", AL, (0.10, 2.10, 0.14), (0.675, 0, 2.645))
    b.box("cab.back_wall", "Cab back wall", "cab", AL, (0.020, 2.18, 1.72), (2.76, 0, 1.86))
    b.box("cab.front_lower_panel", "Cab front lower panel", "cab", AL, (0.04, 2.15, 0.82), (0.33, 0, 1.41))
    b.box("cab.front_apron", "Cab front apron", "cab", AL, (0.04, 2.12, 0.68), (0.28, 0, 1.22))
    b.box("cab.windshield", "Cab windshield", "cab", GL, (0.025, 2.04, 0.904), (0.56, 0, 2.235), rotation=(0, 29, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.tube(f"cab.a_pillar_{side}", f"Cab A pillar, {side}", "cab", AL, (0.36, s * 1.03, 1.83), (0.80, s * 1.03, 2.64), 0.065, 0.006)
        b.box(f"cab.door_lower_{side}", f"Cab door lower panel, {side}", "cab", AL, (1.40, 0.03, 0.80), (1.32, s * 1.135, 1.40))
        b.box(f"cab.side_window_{side}", f"Cab door glass, {side}", "cab", GL, (1.20, 0.006, 0.74), (1.35, s * 1.132, 2.20))
        b.box(f"cab.window_top_rail_{side}", f"Cab window top rail, {side}", "cab", AL, (1.40, 0.03, 0.04), (1.32, s * 1.135, 2.61))
        b.box(f"cab.b_pillar_{side}", f"Cab B pillar, {side}", "cab", AL, (0.06, 0.03, 0.80), (2.06, s * 1.135, 2.20))
        b.box(f"cab.door_handle_{side}", f"Cab door handle, {side}", "cab", AL, (0.14, 0.02, 0.05), (1.85, s * 1.148, 1.68))
        b.box(f"cab.roof_side_rail_{side}", f"Cab roof side rail, {side}", "cab", AL, (1.92, 0.05, 0.05), (1.74, s * 1.075, 2.68))
        b.box(f"cab.mirror_{side}", f"Cab mirror, {side}", "cab", AL, (0.06, 0.20, 0.34), (0.60, s * 1.13, 2.00))
        b.tube(f"cab.mirror_arm_{side}", f"Cab mirror arm, {side}", "cab", AL, (0.75, s * 1.05, 2.05), (0.63, s * 1.22, 2.00), 0.025, 0.003)
        b.box(f"cab.step_{side}", f"Cab step, {side}", "cab", AL, (0.50, 0.12, 0.04), (1.15, s * 0.85, 0.62))
        b.box(f"cab.step_bracket_front_{side}", f"Cab step bracket, front {side}", "cab", ST, (0.06, 0.06, 0.10), (0.95, s * 1.09, 0.68))
        b.box(f"cab.step_bracket_rear_{side}", f"Cab step bracket, rear {side}", "cab", ST, (0.06, 0.06, 0.10), (1.35, s * 1.09, 0.68))
        b.tube(f"cab.grab_handle_{side}", f"Cab grab handle, {side}", "cab", AL, (2.15, s * 1.12, 1.45), (2.15, s * 1.12, 2.20), 0.022, 0.003)
        b.box(f"cab.wiper_{side}", f"Cab wiper, {side}", "cab", AL, (0.04, 0.55, 0.015), (0.42, s * 0.35, 1.98), rotation=(0, 29, 0))
        b.box(f"cab.sun_visor_{side}", f"Cab sun visor, {side}", "cab", FO, (0.02, 0.45, 0.20), (0.70, s * 0.40, 2.46))
        b.box(f"cab.door_hinge_upper_{side}", f"Cab door upper hinge, {side}", "cab", ST, (0.07, 0.03, 0.12), (0.72, s * 1.14, 1.70))
        b.box(f"cab.door_hinge_lower_{side}", f"Cab door lower hinge, {side}", "cab", ST, (0.07, 0.03, 0.12), (0.72, s * 1.14, 1.25))
        b.box(f"cab.door_hinge_mount_{side}", f"Cab door hinge mount, {side}", "cab", ST, (0.15, 0.025, 0.06), (0.525, s * 1.145, 1.70))
        b.box(f"cab.door_latch_{side}", f"Cab door latch, {side}", "cab", ST, (0.08, 0.04, 0.10), (2.02, s * 1.11, 1.45))
        b.tube(f"cab.door_check_strap_{side}", f"Cab door check strap, {side}", "cab", RB, (0.75, s * 1.08, 1.55), (1.45, s * 1.10, 1.55), 0.012, 0.002)
        b.tube(f"cab.air_horn_{side}", f"Cab air horn, {side}", "cab", ST, (1.30, s * 0.62, 2.80), (1.75, s * 0.62, 2.80), 0.06, 0.004)
    b.box("cab.front_bumper", "Front bumper", "cab", AL, (0.16, 2.30, 0.22), (0.08, 0, 0.55))
    b.box("cab.grille", "Front grille", "cab", CF, (0.025, 1.20, 0.34), (0.245, 0, 1.28))
    # Suspension: multi-leaf springs, hangers, shocks, sway bar, U-bolts, stops, torque rods.
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"suspension.front_leaf_{side}", f"Front leaf spring, {side}", "suspension", ST, (1.20, 0.07, 0.025), (1.35, s * 0.62, 0.66), count=4, offset=(0, 0, -0.028))
        b.box(f"suspension.rear_leaf_{side}", f"Rear leaf spring, {side}", "suspension", ST, (1.50, 0.08, 0.030), (6.30, s * 0.575, 0.68), count=4, offset=(0, 0, -0.033))
        b.box(f"suspension.front_hanger_front_{side}", f"Front spring front hanger, {side}", "suspension", ST, (0.10, 0.10, 0.18), (0.72, s * 0.62, 0.70))
        b.box(f"suspension.front_hanger_rear_{side}", f"Front spring rear hanger, {side}", "suspension", ST, (0.10, 0.10, 0.18), (1.98, s * 0.62, 0.70))
        b.box(f"suspension.rear_hanger_front_{side}", f"Rear spring front hanger, {side}", "suspension", ST, (0.10, 0.10, 0.18), (5.52, s * 0.62, 0.70))
        b.box(f"suspension.rear_hanger_rear_{side}", f"Rear spring rear hanger, {side}", "suspension", ST, (0.10, 0.10, 0.18), (7.08, s * 0.62, 0.70))
        b.rod(f"suspension.front_shock_{side}", f"Front shock absorber, {side}", "suspension", ST, (1.20, s * 0.72, 0.56), (1.20, s * 0.72, 0.95), 0.040)
        b.rod(f"suspension.rear_shock_{side}", f"Rear shock absorber, {side}", "suspension", ST, (6.10, s * 0.72, 0.56), (6.10, s * 0.72, 0.95), 0.040)
        b.rod(f"suspension.u_bolt_front_{side}", f"Front U-bolt, {side}", "suspension", ST, (1.20, s * 0.62, 0.50), (1.20, s * 0.62, 0.66), 0.018, count=2, offset=(0.30, 0, 0))
        b.rod(f"suspension.u_bolt_rear_{side}", f"Rear U-bolt, {side}", "suspension", ST, (6.10, s * 0.62, 0.50), (6.10, s * 0.62, 0.66), 0.018, count=2, offset=(0.40, 0, 0))
        b.box(f"suspension.front_bump_stop_{side}", f"Front bump stop, {side}", "suspension", RB, (0.08, 0.08, 0.10), (1.35, s * 0.62, 0.84))
        b.box(f"suspension.rear_bump_stop_{side}", f"Rear bump stop, {side}", "suspension", RB, (0.08, 0.08, 0.10), (6.30, s * 0.62, 0.84))
        b.rod(f"suspension.torque_rod_{side}", f"Rear torque rod, {side}", "suspension", ST, (6.30, s * 0.48, 0.50), (5.30, s * 0.48, 0.60), 0.035)
        b.rod(f"suspension.sway_link_{side}", f"Front sway bar link, {side}", "suspension", ST, (0.98, s * 0.70, 0.58), (1.35, s * 0.70, 0.56), 0.022)
    b.tube("suspension.front_sway_bar", "Front anti-roll bar", "suspension", ST, (1.20, -0.72, 0.30), (1.20, 0.72, 0.30), 0.040, 0.004)
    # Steering.
    b.box("steering.gearbox", "Steering gearbox", "steering", ST, (0.16, 0.12, 0.18), (1.32, -0.355, 0.72))
    b.box("steering.pitman_arm", "Pitman arm", "steering", ST, (0.06, 0.06, 0.22), (1.20, 0.62, 0.60))
    b.tube("steering.drag_link", "Drag link", "steering", ST, (1.20, 0.65, 0.50), (1.35, 0.92, 0.48), 0.035, 0.004)
    b.tube("steering.tie_rod", "Tie rod", "steering", ST, (1.36, -0.95, 0.48), (1.36, 0.95, 0.48), 0.035, 0.004)
    b.rod("steering.kingpin_left", "Kingpin, left", "steering", ST, (1.35, -0.99, 0.40), (1.35, -0.99, 0.56), 0.050)
    b.rod("steering.kingpin_right", "Kingpin, right", "steering", ST, (1.35, 0.99, 0.40), (1.35, 0.99, 0.56), 0.050)
    b.tube("steering.column", "Steering column", "steering", ST, (1.20, 0.30, 1.03), (1.68, 0.40, 1.95), 0.045, 0.005)
    b.tube("steering.wheel_ring", "Steering wheel rim", "steering", AL, (1.68, 0.40, 1.95), (1.70, 0.40, 1.95), 0.46, 0.04)
    for i, ang in enumerate((0, 120, 240)):
        a = math.radians(ang)
        b.rod(f"steering.wheel_spoke_{i}", f"Steering wheel spoke {i}", "steering", ST,
              (1.69, 0.40, 1.95), (1.69, 0.40 + 0.21 * math.cos(a), 1.95 + 0.21 * math.sin(a)), 0.018)
    b.box("steering.u_joint_lower", "Steering lower U-joint", "steering", ST, (0.08, 0.08, 0.08), (1.40, 0.43, 1.25))
    b.box("steering.u_joint_upper", "Steering upper U-joint", "steering", ST, (0.08, 0.08, 0.08), (1.55, 0.41, 1.60))
    # Powertrain: engine internals, transmission, driveshaft, and rear axle.
    b.box("powertrain.engine_block", "Engine block", "powertrain", AL, (0.75, 0.55, 0.35), (0.90, 0, 0.65))
    b.box("powertrain.cylinder_head", "Cylinder head", "powertrain", AL, (0.72, 0.48, 0.08), (0.90, 0, 0.87))
    b.box("powertrain.valve_cover", "Valve cover", "powertrain", AL, (0.68, 0.42, 0.04), (0.90, 0, 0.935))
    b.box("powertrain.oil_pan", "Oil pan", "powertrain", AL, (0.66, 0.40, 0.10), (0.93, 0, 0.40))
    b.box("powertrain.intake_manifold", "Intake manifold", "powertrain", AL, (0.52, 0.14, 0.10), (0.90, 0.32, 0.90))
    b.box("powertrain.exhaust_manifold", "Exhaust manifold", "powertrain", ST, (0.52, 0.12, 0.10), (0.90, -0.35, 0.84))
    b.rod("powertrain.turbocharger", "Turbocharger", "powertrain", ST, (1.30, 0.30, 0.86), (1.38, 0.30, 0.86), 0.22)
    b.rod("powertrain.injector", "Fuel injector", "powertrain", ST, (0.58, 0, 0.93), (0.58, 0, 0.97), 0.025, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.alternator", "Alternator", "powertrain", AL, (0.50, -0.39, 0.58), (0.66, -0.39, 0.58), 0.16)
    b.rod("powertrain.starter", "Starter motor", "powertrain", ST, (0.50, -0.30, 0.58), (0.66, -0.30, 0.58), 0.12)
    b.box("powertrain.air_compressor", "Air compressor", "powertrain", ST, (0.22, 0.20, 0.20), (0.70, 0.60, 0.80))
    b.rod("powertrain.power_steering_pump", "Power steering pump", "powertrain", AL, (0.55, 0.45, 0.82), (0.66, 0.45, 0.82), 0.12)
    b.box("powertrain.timing_cover", "Timing gear cover", "powertrain", AL, (0.02, 0.12, 0.12), (0.54, 0.34, 0.56))
    b.tube("powertrain.accessory_belt", "Accessory drive belt", "powertrain", RB, (0.52, 0.34, 0.84), (0.52, 0.34, 0.48), 0.03, 0.005)
    b.tube("powertrain.dipstick", "Oil dipstick tube", "powertrain", ST, (1.20, -0.282, 0.47), (1.20, -0.300, 0.82), 0.010, 0.001)
    b.rod("powertrain.piston", "Piston", "powertrain", AL, (0.58, 0.36, 0.62), (0.58, 0.36, 0.80), 0.085, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.connecting_rod", "Connecting rod", "powertrain", ST, (0.58, 0.56, 0.63), (0.58, 0.68, 0.58), 0.030, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.crankshaft", "Crankshaft", "powertrain", ST, (0.50, 0.46, 0.56), (1.24, 0.46, 0.56), 0.080)
    b.rod("powertrain.camshaft", "Camshaft", "powertrain", ST, (0.48, 0.15, 0.80), (1.42, 0.15, 0.80), 0.045)
    b.tube("powertrain.cylinder_liner", "Cylinder liner", "powertrain", ST, (0.58, 0.36, 0.55), (0.58, 0.36, 0.82), 0.11, 0.008, count=6, offset=(0.13, 0, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"powertrain.engine_mount_{side}", f"Engine mount, {side}", "powertrain", RB, (0.10, 0.12, 0.08), (0.95, s * 0.34, 0.50))
    b.box("powertrain.transmission_case", "Transmission case", "powertrain", AL, (0.72, 0.42, 0.42), (1.81, 0, 0.66))
    b.tube("powertrain.clutch_housing", "Clutch housing", "powertrain", AL, (1.285, 0, 0.75), (1.43, 0, 0.75), 0.36, 0.015)
    b.box("powertrain.transmission_mount", "Transmission mount", "powertrain", RB, (0.16, 0.22, 0.08), (1.81, 0, 0.40))
    b.rod("powertrain.input_shaft", "Transmission input shaft", "powertrain", ST, (1.50, -0.26, 0.66), (1.95, -0.26, 0.66), 0.050)
    b.rod("powertrain.output_shaft", "Transmission output shaft", "powertrain", ST, (1.50, -0.26, 0.58), (1.95, -0.26, 0.58), 0.055)
    b.rod("powertrain.gear", "Transmission gear", "powertrain", ST, (1.50, 0.36, 0.52), (1.525, 0.36, 0.52), 0.26, count=6, offset=(0.08, 0, 0))
    b.tube("powertrain.driveshaft_front", "Front driveshaft", "powertrain", ST, (2.185, 0, 0.52), (3.85, 0, 0.49), 0.11, 0.008)
    b.box("powertrain.center_bearing", "Driveshaft center bearing", "powertrain", RB, (0.10, 0.16, 0.12), (3.85, 0, 0.50))
    b.tube("powertrain.driveshaft_rear", "Rear driveshaft", "powertrain", ST, (3.90, 0, 0.49), (5.95, 0, 0.48), 0.11, 0.008)
    b.box("powertrain.differential", "Differential carrier", "powertrain", ST, (0.26, 0.26, 0.24), (6.30, 0, 0.50))
    b.rod("powertrain.half_shaft_left", "Rear half shaft, left", "powertrain", ST, (6.30, -0.18, 0.475), (6.30, -0.60, 0.475), 0.080)
    b.rod("powertrain.half_shaft_right", "Rear half shaft, right", "powertrain", ST, (6.30, 0.18, 0.475), (6.30, 0.60, 0.475), 0.080)
    # Exhaust.
    b.tube("exhaust.downpipe", "Exhaust downpipe", "exhaust", ST, (1.50, -0.34, 0.80), (1.90, -0.42, 0.45), 0.09, 0.004)
    b.tube("exhaust.muffler", "Exhaust muffler", "exhaust", ST, (2.00, -0.50, 0.52), (2.80, -0.50, 0.52), 0.28, 0.005)
    b.tube("exhaust.connector", "Exhaust connector pipe", "exhaust", ST, (2.86, -0.50, 0.60), (2.83, 0.84, 1.08), 0.09, 0.004)
    b.tube("exhaust.stack", "Vertical exhaust stack", "exhaust", ST, (2.83, 0.95, 0.75), (2.83, 0.95, 2.95), 0.11, 0.004)
    b.tube("exhaust.stack_shield", "Exhaust stack heat shield", "exhaust", AL, (2.83, 0.95, 1.30), (2.83, 0.95, 2.50), 0.19, 0.002)
    b.rod("exhaust.hanger", "Exhaust hanger", "exhaust", ST, (2.10, -0.50, 0.55), (2.10, -0.50, 0.60), 0.015, count=3, offset=(0.25, 0, 0))
    # Thermal: radiator, fan, hoses, intercooler, air filter, heater.
    b.box("thermal.radiator", "Radiator", "thermal", AL, (0.06, 1.20, 0.70), (0.42, 0, 0.60))
    b.tube("thermal.fan_shroud", "Fan shroud", "thermal", AL, (0.452, 0, 0.60), (0.522, 0, 0.60), 0.62, 0.03)
    for i, angle in enumerate((0, 60, 120, 180, 240, 300)):
        a = math.radians(angle)
        b.box(f"thermal.fan_blade_{i}", f"Cooling fan blade {i}", "thermal", AL, (0.02, 0.10, 0.04),
              (0.48, 0.16 * math.cos(a), 0.60 + 0.16 * math.sin(a)), rotation=(angle, 0, 0))
    b.rod("thermal.fan_hub", "Cooling fan hub", "thermal", ST, (0.46, 0, 0.60), (0.50, 0, 0.60), 0.12)
    b.box("thermal.intercooler", "Charge-air intercooler", "thermal", AL, (0.05, 1.00, 0.50), (0.362, 0, 0.70))
    b.tube("thermal.upper_hose", "Radiator upper hose", "thermal", RB, (0.48, 0.25, 0.90), (0.95, 0.30, 0.86), 0.06, 0.005)
    b.tube("thermal.lower_hose", "Radiator lower hose", "thermal", RB, (0.48, -0.25, 0.30), (0.90, -0.31, 0.46), 0.06, 0.005)
    b.box("thermal.coolant_reservoir", "Coolant reservoir", "thermal", AL, (0.26, 0.20, 0.26), (2.55, 0, 1.42))
    b.tube("thermal.air_filter_housing", "Air filter housing", "thermal", AL, (0.45, 0.75, 1.50), (0.85, 0.75, 1.50), 0.28, 0.006)
    b.tube("thermal.air_intake_tube", "Engine air intake tube", "thermal", RB, (0.85, 0.75, 1.50), (0.95, 0.32, 0.90), 0.07, 0.005)
    b.box("thermal.heater_core", "Cab heater core", "thermal", AL, (0.25, 0.50, 0.20), (2.35, -0.70, 1.45))
    b.rod("thermal.radiator_mount", "Radiator mount", "thermal", RB, (0.42, -0.55, 0.80), (0.42, -0.55, 0.84), 0.040, count=2, offset=(0, 1.10, 0))
    # Fuel, air, and electrical.
    b.tube("fuel.tank", "Fuel tank", "fuel", AL, (2.95, -1.05, 0.65), (3.85, -1.05, 0.65), 0.36, 0.006)
    b.box("fuel.tank_strap_front", "Fuel tank strap, front", "fuel", ST, (0.05, 0.38, 0.03), (3.10, -1.05, 0.835))
    b.box("fuel.tank_strap_rear", "Fuel tank strap, rear", "fuel", ST, (0.05, 0.38, 0.03), (3.70, -1.05, 0.835))
    b.tube("fuel.filler_neck", "Fuel filler neck", "fuel", RB, (3.70, -1.00, 0.80), (3.70, -1.12, 1.05), 0.05, 0.004)
    b.rod("fuel.cap", "Fuel filler cap", "fuel", ST, (3.70, -1.12, 1.05), (3.70, -1.12, 1.08), 0.06)
    b.tube("fuel.supply_line", "Fuel supply line", "fuel", ST, (3.20, -0.395, 0.90), (1.42, -0.395, 0.90), 0.012, 0.002)
    b.tube("fuel.return_line", "Fuel return line", "fuel", ST, (3.20, -0.375, 0.92), (1.42, -0.375, 0.92), 0.012, 0.002)
    for i, x0 in enumerate((3.05, 3.75, 4.45)):
        b.tube(f"fuel.air_tank_{i}", f"Air tank {i + 1}", "fuel", ST, (x0, 0.55, 0.55), (x0 + 0.65, 0.55, 0.55), 0.14, 0.006)
        b.box(f"fuel.air_tank_bracket_{i}", f"Air tank bracket {i + 1}", "fuel", ST, (0.05, 0.20, 0.04), (x0 + 0.325, 0.55, 0.635))
    b.tube("fuel.air_line_primary", "Compressed air line, primary", "fuel", CU, (4.00, 0.55, 0.62), (1.50, 0.55, 0.70), 0.012, 0.002)
    b.tube("fuel.air_line_secondary", "Compressed air line, secondary", "fuel", CU, (4.70, 0.50, 0.62), (1.50, 0.50, 0.66), 0.012, 0.002)
    b.box("electrical.battery_left", "Battery box, left", "electrical", LI, (0.38, 0.26, 0.28), (3.25, -0.70, 0.60))
    b.box("electrical.battery_right", "Battery box, right", "electrical", LI, (0.38, 0.26, 0.28), (3.25, 0.98, 0.60))
    b.box("electrical.battery_tray_left", "Battery tray, left", "electrical", ST, (0.42, 0.30, 0.02), (3.25, -0.70, 0.44))
    b.box("electrical.battery_tray_right", "Battery tray, right", "electrical", ST, (0.42, 0.30, 0.02), (3.25, 0.98, 0.44))
    b.tube("electrical.battery_cable_left", "Battery cable, left", "electrical", CU, (3.06, -0.652, 0.76), (1.60, -0.45, 0.93), 0.020, 0.003)
    b.tube("electrical.battery_cable_right", "Battery cable, right", "electrical", CU, (3.06, 0.92, 0.90), (1.60, 0.395, 0.92), 0.020, 0.003)
    for tag, x, s in (("front_left", 1.35, -1.0), ("front_right", 1.35, 1.0), ("rear_left", 6.30, -1.0), ("rear_right", 6.30, 1.0)):
        b.tube(f"brakes.{tag}_axle_hose", f"Axle brake hose, {tag.replace('_', ' ')}", "brakes", RB, (x, s * 0.60, 0.60), (x - 0.15, s * 0.45, 0.70), 0.012, 0.002)
    for tag, x, yw in wheel_positions:
        s = 1.0 if yw > 0 else -1.0
        b.rod(f"brakes.{tag}_slack_adjuster", f"Slack adjuster, {tag.replace('_', ' ')}", "brakes", ST,
              (x - 0.25, s * 0.55, 0.62), (x - 0.10, s * 0.55, 0.62), 0.040)
    # Cabin.
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.48
        b.box(f"cabin.seat_base_{side}", f"Seat base, {side}", "cabin", FO, (0.52, 0.50, 0.20), (1.95, y, 1.11))
        b.box(f"cabin.seat_cushion_{side}", f"Seat cushion, {side}", "cabin", FO, (0.52, 0.50, 0.14), (1.95, y, 1.28))
        b.box(f"cabin.seat_backrest_{side}", f"Seat backrest, {side}", "cabin", FO, (0.15, 0.50, 0.62), (1.87, y, 1.67), rotation=(0, -10, 0))
        b.box(f"cabin.headrest_{side}", f"Headrest, {side}", "cabin", FO, (0.12, 0.28, 0.22), (1.83, y, 2.12))
        b.box(f"cabin.armrest_inner_{side}", f"Seat armrest inner, {side}", "cabin", FO, (0.38, 0.07, 0.08), (1.95, y - s * 0.32, 1.47))
        b.box(f"cabin.armrest_outer_{side}", f"Seat armrest outer, {side}", "cabin", FO, (0.38, 0.07, 0.08), (1.95, y + s * 0.32, 1.47))
        b.box(f"cabin.seat_belt_{side}", f"Seat belt, {side}", "cabin", RB, (0.03, 0.08, 0.75), (1.85, y, 1.70))
        b.tube(f"cabin.grab_handle_{side}", f"Interior grab handle, {side}", "cabin", AL, (1.50, s * 1.02, 2.45), (1.90, s * 1.02, 2.45), 0.022, 0.003)
        b.box(f"cabin.door_armrest_{side}", f"Cab door armrest, {side}", "cab", FO, (0.40, 0.06, 0.06), (1.30, s * 1.10, 1.60))
        b.box(f"cabin.floor_mat_{side}", f"Cab floor mat, {side}", "cabin", RB, (0.45, 0.55, 0.005), (1.75, y, 1.006))
        b.box(f"cabin.air_vent_{side}", f"Cab air vent, {side}", "cabin", CF, (0.04, 0.18, 0.06), (1.31, y, 1.60))
    b.box("cabin.sleeper_base", "Sleeper bunk base", "cabin", FO, (0.42, 1.70, 0.08), (2.52, 0, 1.07))
    b.box("cabin.sleeper_mattress", "Sleeper bunk mattress", "cabin", FO, (0.42, 1.65, 0.14), (2.52, 0, 1.18))
    b.box("cabin.dashboard", "Dashboard", "cabin", CF, (0.30, 1.90, 0.20), (1.15, 0, 1.55))
    b.box("cabin.instrument_cluster", "Instrument cluster", "cabin", CF, (0.12, 0.50, 0.22), (1.38, 0.35, 1.68))
    b.box("cabin.center_console", "Center console", "cabin", CF, (0.50, 0.25, 0.25), (1.85, 0, 1.40))
    b.box("cabin.glovebox", "Glovebox door", "cabin", CF, (0.03, 0.35, 0.16), (1.30, -0.55, 1.45))
    b.box("cabin.dome_light", "Cab dome light", "cabin", GL, (0.08, 0.25, 0.03), (1.80, 0, 2.70))
    # Lighting.
    b.box("lighting.headlight_left", "Headlight, left", "lighting", GL, (0.025, 0.30, 0.16), (0.245, -0.82, 1.08))
    b.box("lighting.headlight_right", "Headlight, right", "lighting", GL, (0.025, 0.30, 0.16), (0.245, 0.82, 1.08))
    b.box("lighting.turn_signal_left", "Front turn signal, left", "lighting", GL, (0.025, 0.16, 0.08), (0.245, -0.58, 0.98))
    b.box("lighting.turn_signal_right", "Front turn signal, right", "lighting", GL, (0.025, 0.16, 0.08), (0.245, 0.58, 0.98))
    b.box("lighting.roof_marker", "Cab roof marker light", "lighting", GL, (0.06, 0.12, 0.03), (0.82, -0.60, 2.755), count=5, offset=(0, 0.30, 0))
    b.box("lighting.side_marker_left", "Side marker light, left", "lighting", GL, (0.05, 0.012, 0.05), (3.60, -1.242, 1.14), count=5, offset=(1.0, 0, 0))
    b.box("lighting.side_marker_right", "Side marker light, right", "lighting", GL, (0.05, 0.012, 0.05), (3.60, 1.242, 1.14), count=5, offset=(1.0, 0, 0))
    b.box("lighting.tail_left", "Tail light, left", "lighting", GL, (0.03, 0.20, 0.28), (8.455, -0.95, 2.85))
    b.box("lighting.tail_right", "Tail light, right", "lighting", GL, (0.03, 0.20, 0.28), (8.455, 0.95, 2.85))
    b.box("lighting.reverse_left", "Reverse light, left", "lighting", GL, (0.03, 0.14, 0.14), (8.455, -0.70, 1.25))
    b.box("lighting.reverse_right", "Reverse light, right", "lighting", GL, (0.03, 0.14, 0.14), (8.455, 0.70, 1.25))
    b.box("lighting.plate_front", "Front license plate", "lighting", AL, (0.015, 0.50, 0.15), (0.17, 0, 0.55))
    b.box("lighting.plate_rear", "Rear license plate", "lighting", AL, (0.015, 0.50, 0.15), (8.478, 0, 1.50))
    b.box("lighting.plate_lamp", "License plate lamp", "lighting", GL, (0.04, 0.20, 0.04), (8.45, 0, 1.64))
    # Additional typical components: air dryer, separator, pedals, shifter, front mudflaps, cut-off.
    b.rod("chassis.air_dryer", "Air dryer", "chassis", ST, (2.50, -0.22, 0.30), (2.50, -0.22, 0.58), 0.08)
    b.rod("fuel.water_separator", "Fuel water separator", "fuel", AL, (2.90, -0.95, 0.40), (2.90, -0.95, 0.58), 0.06)
    b.rod("cabin.brake_pedal", "Brake pedal arm", "cabin", ST, (1.45, 0.32, 1.32), (1.42, 0.32, 1.17), 0.022)
    b.box("cabin.brake_pedal_pad", "Brake pedal pad", "cabin", RB, (0.025, 0.10, 0.14), (1.41, 0.32, 1.09))
    b.rod("cabin.clutch_pedal", "Clutch pedal arm", "cabin", ST, (1.45, 0.20, 1.32), (1.42, 0.20, 1.17), 0.022)
    b.box("cabin.clutch_pedal_pad", "Clutch pedal pad", "cabin", RB, (0.025, 0.10, 0.14), (1.41, 0.20, 1.09))
    b.rod("cabin.accelerator_pedal", "Accelerator pedal arm", "cabin", ST, (1.48, 0.58, 1.20), (1.43, 0.58, 1.17), 0.018)
    b.box("cabin.accelerator_pedal_pad", "Accelerator pedal pad", "cabin", RB, (0.020, 0.08, 0.12), (1.42, 0.58, 1.10))
    b.rod("cabin.gear_shifter", "Gear shifter lever", "cabin", ST, (1.85, 0, 1.53), (1.85, 0, 1.78), 0.025)
    b.box("cabin.gear_shifter_knob", "Gear shifter knob", "cabin", RB, (0.06, 0.06, 0.06), (1.85, 0, 1.81))
    b.box("chassis.mudflap_front_left", "Front mudflap, left", "chassis", RB, (0.02, 0.30, 0.42), (1.88, -1.02, 0.42))
    b.box("chassis.mudflap_front_right", "Front mudflap, right", "chassis", RB, (0.02, 0.30, 0.42), (1.88, 1.02, 0.42))
    b.box("electrical.battery_disconnect", "Battery disconnect switch", "electrical", ST, (0.07, 0.07, 0.05), (3.30, -0.70, 0.765))
    add_truck_fasteners(b, ST)
    apply_clearance_shifts(b, {k: v for k, v in TRUCK_CLEARANCE_SHIFTS.items() if not k.startswith("thermal.fan_")})
    add_road_detail_components(b, "truck")
    truck_roots, truck_parents = truck_hierarchy()
    return finish_builder(b, "chassis.mounting_plate", "chassis", (4.19, -0.04, 0.82), "TRK-PLT-001",
                          roots=truck_roots, parents=truck_parents, joints=TRUCK_JOINTS)


def _road_bounds(comp, index):
    return component_aabb(comp, index)


def add_road_detail_components(b, cls):
    """Add representative bearings, seals, gaskets, wiring and fastener detail.

    Every new part is placed by analytic AABB free-slot search beside its parent
    with positive clearance, so the detail stays deterministic and clash-free.
    """
    spec = b.spec
    ST, AL, CU = "steel_1018_nominal", "aluminum_6061_t6", "copper_wire"
    if cls == "bicycle":
        add_detail_line(b, spec, _road_bounds, "wheels.rear_hub_bearing", "Rear hub sealed bearing",
                        "wheels", ST, "wheels.rear_wheel", "rod", 0.008, 0.026, axis="y")
        add_detail_line(b, spec, _road_bounds, "wheels.front_hub_bearing", "Front hub sealed bearing",
                        "wheels", ST, "wheels.front_wheel", "rod", 0.008, 0.026, axis="y")
        add_detail_line(b, spec, _road_bounds, "frame.headset_upper_seal", "Headset upper seal",
                        "frame", ST, "frame.headset_upper", "rod", 0.004, 0.022, axis="z")
        add_detail_line(b, spec, _road_bounds, "drivetrain.bottom_bracket_seal", "Bottom bracket seal",
                        "drivetrain", ST, "frame.bottom_bracket", "rod", 0.006, 0.030, axis="y")
        add_detail_line(b, spec, _road_bounds, "electrical.headlight_wire", "Headlight wiring branch",
                        "electrical", CU, "cockpit.headlight_housing", "tube", 0.050, 0.006, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "electrical.taillight_wire", "Taillight wiring branch",
                        "electrical", CU, "cockpit.taillight_housing", "tube", 0.045, 0.006, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "frame.rack_bolt_nut", "Rack mounting nut",
                        "frame", ST, "frame.rack_bolt_washer", "rod", 0.006, 0.010, axis="z",
                        count=4, offset=(0.09, 0.0, 0.0))
        add_detail_line(b, spec, _road_bounds, "frame.fender_rivet_row", "Fender rivet row",
                        "frame", ST, "frame.fender_rear_top", "rod", 0.004, 0.008, axis="z",
                        count=4, offset=(0.08, 0.0, 0.0))
    elif cls == "car":
        for tag in ("front_left", "front_right", "rear_left", "rear_right"):
            add_detail_line(b, spec, _road_bounds, f"wheels.{tag}_hub_bearing",
                            f"{tag.replace('_', ' ').title()} hub sealed bearing", "wheels", ST,
                            f"wheels.{tag}_wheel", "rod", 0.012, 0.050, axis="y")
        add_detail_box(b, spec, _road_bounds, "powertrain.oil_pan_gasket", "Oil pan gasket",
                       "powertrain", AL, "powertrain.engine_block", (0.24, 0.16, 0.006))
        add_detail_line(b, spec, _road_bounds, "powertrain.rear_main_seal", "Rear main crankshaft seal",
                        "powertrain", ST, "powertrain.engine_block", "rod", 0.012, 0.055, axis="y")
        add_detail_box(b, spec, _road_bounds, "thermal.water_pump", "Coolant water pump",
                       "thermal", AL, "thermal.radiator", (0.09, 0.08, 0.09))
        add_detail_line(b, spec, _road_bounds, "electrical.harness_rear", "Rear body wiring branch",
                        "electrical", CU, "electrical.battery", "tube", 0.080, 0.008, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "powertrain.engine_mount_washer_left", "Left engine mount washer",
                        "powertrain", ST, "powertrain.engine_mount_bolt_left", "rod", 0.005, 0.026, axis="z")
        add_detail_line(b, spec, _road_bounds, "powertrain.engine_mount_washer_right", "Right engine mount washer",
                        "powertrain", ST, "powertrain.engine_mount_bolt_right", "rod", 0.005, 0.026, axis="z")
        add_detail_line(b, spec, _road_bounds, "brakes.rear_brake_line", "Rear brake hydraulic line",
                        "brakes", ST, "brakes.rear_left_hose", "tube", 0.070, 0.008, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "body.sill_rivet_row", "Sill panel rivet row",
                        "body", ST, "body.sill_left", "rod", 0.004, 0.010, axis="z",
                        count=8, offset=(0.055, 0.0, 0.0))
    else:
        for tag in ("front_left", "front_right", "rear_outer_left", "rear_outer_right"):
            add_detail_line(b, spec, _road_bounds, f"wheels.{tag}_hub_bearing",
                            f"{tag.replace('_', ' ').title()} hub sealed bearing", "wheels", ST,
                            f"wheels.{tag}_wheel", "rod", 0.018, 0.060, axis="y")
        add_detail_line(b, spec, _road_bounds, "powertrain.rear_main_seal", "Rear main crankshaft seal",
                        "powertrain", ST, "powertrain.engine_block", "rod", 0.014, 0.080, axis="y")
        add_detail_box(b, spec, _road_bounds, "powertrain.transmission_gasket", "Transmission case gasket",
                       "powertrain", AL, "powertrain.transmission_case", (0.016, 0.18, 0.14))
        add_detail_line(b, spec, _road_bounds, "electrical.harness_chassis", "Chassis wiring harness branch",
                        "electrical", CU, "electrical.battery_disconnect", "tube", 0.12, 0.010, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "brakes.rear_brake_line", "Rear brake hydraulic line",
                        "brakes", ST, "brakes.rear_left_axle_hose", "tube", 0.10, 0.010, axis="x", wall=0.001)
        add_detail_line(b, spec, _road_bounds, "cargo.side_rivet_row", "Cargo side panel rivet row",
                        "cargo", ST, "cargo.side_left", "rod", 0.004, 0.010, axis="z",
                        count=10, offset=(0.08, 0.0, 0.0))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    vehicles = [("bicycle", build_bicycle), ("car", build_car), ("truck", build_truck)]
    ok = True
    schedules = {}
    for cls, function in vehicles:
        spec = function()
        errors, summary = check_spec(spec)
        if errors:
            ok = False
            print(f"{cls}: FAILED self-check ({len(errors)} errors)", file=sys.stderr)
            for line in errors:
                print(f"  - {line}", file=sys.stderr)
            continue
        path = OUT_DIR / f"{cls}.json"
        path.write_text(json.dumps(spec, indent=2, sort_keys=True, ensure_ascii=True) + "\n", encoding="utf-8")
        schedules[cls] = build_fastener_schedule(spec)
        report = {
            "vehicle_class": cls,
            "file": str(path.relative_to(ROOT)),
            "component_types": summary["component_types"],
            "instances": summary["instances"],
            "mass_kg": round(summary["mass_kg"], 3),
            "mass_budget_kg": spec["mass_budget_kg"],
            "volume_m3": round(summary["volume_m3"], 6),
            "envelope_m": spec["envelope_m"],
            "extents_m": {k: round(v, 6) for k, v in summary["extents_m"].items()},
            "subsystems": summary["subsystem_counts"],
            "hierarchy": summary["hierarchy"],
            "joints": summary["joints"],
            "joint_types": summary["joint_types"],
            "plate_component": summary["plate_component"],
        }
        print(json.dumps(report, sort_keys=True))
    if ok:
        write_fastener_schedule(SCHEDULE_PATH, schedules)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
