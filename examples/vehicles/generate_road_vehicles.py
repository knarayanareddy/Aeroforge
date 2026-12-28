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

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "schemas" / "examples" / "assemblies"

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


def assign_hierarchy(spec):
    """Make the first component of each subsystem the root; parent the rest to it."""
    roots = {}
    for c in spec["components"]:
        sub = c["subsystem"]
        if sub not in roots:
            roots[sub] = c["id"]
            c.pop("parent", None)
        else:
            c["parent"] = roots[sub]


def finish_builder(builder, plate_id, subsystem, position, part_number):
    """Add the qualification plate bracket, assign parents, and return the spec."""
    builder.plate(
        plate_id, "Mounting plate bracket", subsystem, "steel_1018_nominal",
        PLATE_BRACKET_PARAMS["length_m"], PLATE_BRACKET_PARAMS["width_m"],
        PLATE_BRACKET_PARAMS["thickness_m"], PLATE_BRACKET_PARAMS["corner_radius_m"],
        PLATE_BRACKET_PARAMS["hole_diameter_m"], PLATE_BRACKET_PARAMS["hole_inset_m"],
        position,
    )
    builder.spec["components"][-1]["part_number"] = part_number
    assign_hierarchy(builder.spec)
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


def check_spec(spec):
    errors = []
    top = {"schema", "assembly_id", "vehicle_class", "designation", "description", "envelope_m", "mass_budget_kg", "components"}
    if set(spec) != top:
        errors.append(f"top-level keys mismatch: missing {sorted(top - set(spec))}, extra {sorted(set(spec) - top)}")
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
    summary = {
        "component_types": len(comps), "instances": instances, "volume_m3": volume, "mass_kg": mass,
        "bounds_m": {"x": [lo[0], hi[0]], "y": [lo[1], hi[1]], "z": [lo[2], hi[2]]},
        "extents_m": {names[a]: ext[a] for a in range(3)}, "subsystems": sorted(subs),
        "subsystem_counts": {s: sum(c["pattern"]["count"] for c in comps if c["subsystem"] == s) for s in sorted(subs)},
        "hierarchy": {"roots": len(roots_by_sub), "parent_links": parent_links, "max_depth": max_depth},
        "plate_component": plates[0]["id"] if plates else None,
    }
    return errors, summary


# ---------------------------------------------------------------------------
# Bicycle
# ---------------------------------------------------------------------------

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
    wp = wheel_params(0.68, 0.035, 0.60, 0.004, 0.012, 0.585, 0.055, 0.010, 24, 0.003, 0.003)
    for tag, x in (("rear", 0.34), ("front", 1.46)):
        b.wheel(f"wheels.{tag}_wheel", f"{tag.title()} wheel, 700c, 24 spokes", "wheels", RB, wp, (x, 0.0, 0.34))
        b.rod(f"wheels.{tag}_axle", f"{tag.title()} through axle", "wheels", ST, (x, -0.06, 0.34), (x, 0.06, 0.34), 0.014)
        b.rod(f"wheels.{tag}_brake_disc", f"{tag.title()} brake rotor", "brakes", ST, (x, -0.001, 0.34), (x, 0.001, 0.34), 0.16)
    # Frame (all tubes in assembly coordinates).
    b.tube("frame.head_tube", "Head tube", "frame", AL, (1.34, 0, 0.78), (1.30, 0, 0.92), 0.040, 0.003)
    b.tube("frame.top_tube", "Top tube", "frame", AL, (0.62, 0, 0.855), (1.30, 0, 0.885), 0.035, 0.002)
    b.tube("frame.down_tube", "Down tube", "frame", AL, (0.72, 0, 0.30), (1.34, 0, 0.775), 0.040, 0.002)
    b.tube("frame.seat_tube", "Seat tube", "frame", AL, (0.72, 0, 0.30), (0.62, 0, 0.86), 0.036, 0.002)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.tube(f"frame.chain_stay_{side}", f"Chain stay, {side}", "frame", AL,
               (0.72, s * 0.045, 0.30), (0.34, s * 0.055, 0.34), 0.022, 0.002)
        b.tube(f"frame.seat_stay_{side}", f"Seat stay, {side}", "frame", AL,
               (0.62, s * 0.035, 0.845), (0.34, s * 0.055, 0.34), 0.018, 0.002)
        b.tube(f"frame.fork_blade_{side}", f"Fork blade, {side}", "frame", AL,
               (1.365, s * 0.055, 0.755), (1.46, s * 0.055, 0.34), 0.024, 0.002)
        b.box(f"frame.rear_dropout_{side}", f"Rear dropout, {side}", "frame", AL, (0.060, 0.012, 0.070), (0.34, s * 0.066, 0.34))
        b.rod(f"frame.rack_strut_{side}", f"Rack stay, {side}", "frame", ST, (0.12, s * 0.060, 0.705), (0.34, s * 0.066, 0.36), 0.010)
    b.box("frame.fork_crown", "Fork crown", "frame", AL, (0.055, 0.135, 0.012), (1.362, 0, 0.76))
    b.tube("frame.seat_post", "Seat post", "frame", AL, (0.62, 0, 0.86), (0.58, 0, 1.06), 0.026, 0.002)
    b.tube("frame.stem", "Handlebar stem", "frame", AL, (1.30, 0, 0.92), (1.28, 0, 1.015), 0.028, 0.003)
    b.rod("frame.bottom_bracket", "Bottom bracket shell", "frame", ST, (0.72, -0.034, 0.30), (0.72, 0.034, 0.30), 0.036)
    b.rod("frame.kickstand", "Kickstand", "frame", ST, (0.66, 0.06, 0.30), (0.58, 0.17, 0.13), 0.014)
    # Cockpit. Saddle top = 1.10 m; grip ends = +/-0.31 m width.
    b.tube("cockpit.handlebar", "Handlebar", "cockpit", AL, (1.28, -0.24, 1.02), (1.28, 0.24, 1.02), 0.028, 0.003)
    b.tube("cockpit.grip_left", "Left grip", "cockpit", RB, (1.28, -0.31, 1.02), (1.28, -0.24, 1.02), 0.032, 0.003)
    b.tube("cockpit.grip_right", "Right grip", "cockpit", RB, (1.28, 0.24, 1.02), (1.28, 0.31, 1.02), 0.032, 0.003)
    b.box("cockpit.saddle", "Saddle", "cockpit", FO, (0.25, 0.14, 0.030), (0.58, 0, 1.085))
    b.box("cockpit.saddle_nose", "Saddle nose", "cockpit", FO, (0.14, 0.055, 0.028), (0.73, 0, 1.082))
    b.box("cockpit.seat_clamp", "Seat clamp", "cockpit", AL, (0.04, 0.055, 0.035), (0.58, 0, 1.052))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"cockpit.saddle_rail_{side}", f"Saddle rail, {side}", "cockpit", ST,
              (0.50, s * 0.03, 1.062), (0.66, s * 0.03, 1.062), 0.007)
        b.box(f"cockpit.reflector_{side}", f"Fork reflector, {side}", "cockpit", GL, (0.012, 0.035, 0.025), (1.37, s * 0.078, 0.60))
    b.rod("cockpit.bell", "Bell", "cockpit", AL, (1.24, 0.15, 1.045), (1.24, 0.18, 1.045), 0.035)
    b.box("cockpit.headlight_housing", "Headlight housing", "cockpit", AL, (0.030, 0.06, 0.04), (1.745, 0, 0.80))
    b.box("cockpit.headlight_lens", "Headlight lens", "cockpit", GL, (0.020, 0.05, 0.035), (1.79, 0, 0.80))
    b.box("cockpit.taillight_housing", "Tail light housing", "cockpit", AL, (0.030, 0.06, 0.04), (0.065, 0, 0.74))
    b.box("cockpit.taillight_lens", "Tail light lens", "cockpit", GL, (0.012, 0.045, 0.03), (0.041, 0, 0.74))
    # Drivetrain.
    b.rod("drivetrain.chainring", "Chainring", "drivetrain", ST, (0.72, -0.054, 0.30), (0.72, -0.051, 0.30), 0.20)
    for i, angle in enumerate((0, 90, 180, 270)):
        a = math.radians(angle)
        x, z = 0.72 + 0.075 * math.cos(a), 0.30 + 0.075 * math.sin(a)
        b.rod(f"drivetrain.chainring_bolt_{i}", f"Chainring bolt {i}", "drivetrain", ST, (x, -0.064, z), (x, -0.046, z), 0.008)
    b.rod("drivetrain.crank_right", "Right crank arm", "drivetrain", AL, (0.72, 0.06, 0.30), (0.80, 0.06, 0.45), 0.018)
    b.rod("drivetrain.crank_left", "Left crank arm", "drivetrain", AL, (0.72, -0.06, 0.30), (0.64, -0.06, 0.15), 0.018)
    b.box("drivetrain.pedal_right", "Right pedal", "drivetrain", RB, (0.09, 0.075, 0.018), (0.80, 0.10, 0.45))
    b.box("drivetrain.pedal_left", "Left pedal", "drivetrain", RB, (0.09, 0.075, 0.018), (0.64, -0.10, 0.15))
    b.rod("drivetrain.cassette", "Cassette", "drivetrain", ST, (0.34, -0.058, 0.34), (0.34, -0.052, 0.34), 0.11)
    b.tube("drivetrain.chain_top", "Chain, upper run", "drivetrain", ST, (0.72, -0.05, 0.40), (0.34, -0.045, 0.40), 0.008, 0.001)
    b.tube("drivetrain.chain_bottom", "Chain, lower run", "drivetrain", ST, (0.72, -0.05, 0.20), (0.34, -0.045, 0.28), 0.008, 0.001)
    b.box("drivetrain.rear_derailleur", "Rear derailleur body", "drivetrain", AL, (0.025, 0.022, 0.08), (0.40, -0.075, 0.27))
    b.box("drivetrain.derailleur_hanger", "Derailleur hanger", "drivetrain", AL, (0.015, 0.006, 0.04), (0.36, -0.064, 0.31))
    b.rod("drivetrain.jockey_upper", "Upper jockey wheel", "drivetrain", RB, (0.43, -0.098, 0.31), (0.43, -0.082, 0.31), 0.04)
    b.rod("drivetrain.jockey_lower", "Lower jockey wheel", "drivetrain", RB, (0.38, -0.098, 0.24), (0.38, -0.082, 0.24), 0.04)
    b.box("drivetrain.front_derailleur", "Front derailleur", "drivetrain", AL, (0.04, 0.035, 0.06), (0.70, -0.05, 0.40))
    # Brakes.
    b.box("brakes.caliper_front", "Front disc caliper", "brakes", AL, (0.06, 0.045, 0.05), (1.42, 0.03, 0.42))
    b.box("brakes.caliper_rear", "Rear disc caliper", "brakes", AL, (0.06, 0.045, 0.05), (0.38, -0.03, 0.42))
    b.box("brakes.lever_left", "Left brake lever", "brakes", AL, (0.035, 0.018, 0.045), (1.305, -0.215, 0.992))
    b.box("brakes.lever_right", "Right brake lever", "brakes", AL, (0.035, 0.018, 0.045), (1.305, 0.215, 0.992))
    b.tube("brakes.cable_front", "Front brake cable", "brakes", ST, (1.305, 0.215, 0.992), (1.42, 0.05, 0.43), 0.006, 0.001)
    b.tube("brakes.cable_rear_upper", "Rear brake cable, upper", "brakes", ST, (1.305, -0.215, 0.992), (0.70, -0.06, 0.86), 0.006, 0.001)
    b.tube("brakes.cable_rear_lower", "Rear brake cable, lower", "brakes", ST, (0.70, -0.06, 0.86), (0.38, -0.05, 0.43), 0.006, 0.001)
    # Rack, fenders, fasteners.
    b.box("frame.rack_platform", "Rear rack platform", "frame", AL, (0.34, 0.14, 0.004), (0.25, 0, 0.72))
    b.rod("frame.rack_bolt_0", "Rack mounting bolt", "frame", ST, (0.10, 0.02, 0.735), (0.10, 0.05, 0.735), 0.008, count=4, offset=(0.09, 0, 0))
    b.box("frame.fender_rear_top", "Rear fender, top", "frame", AL, (0.36, 0.060, 0.006), (0.34, 0, 0.688))
    b.box("frame.fender_rear_front", "Rear fender, front slope", "frame", AL, (0.16, 0.060, 0.006), (0.57, 0, 0.645), rotation=(0, -35, 0))
    b.box("frame.fender_rear_back", "Rear fender, rear slope", "frame", AL, (0.16, 0.060, 0.006), (0.11, 0, 0.645), rotation=(0, 35, 0))
    b.box("frame.fender_front_top", "Front fender, top", "frame", AL, (0.36, 0.060, 0.006), (1.46, 0, 0.688))
    b.box("frame.fender_front_rear", "Front fender, rear slope", "frame", AL, (0.16, 0.060, 0.006), (1.23, 0, 0.645), rotation=(0, -35, 0))
    b.box("frame.fender_front_front", "Front fender, front slope", "frame", AL, (0.16, 0.060, 0.006), (1.69, 0, 0.645), rotation=(0, 35, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"frame.fender_stay_rear_{side}", f"Rear fender stay, {side}", "frame", ST,
              (0.22, s * 0.04, 0.665), (0.34, s * 0.066, 0.36), 0.005)
        b.rod(f"frame.fender_stay_front_{side}", f"Front fender stay, {side}", "frame", ST,
              (1.25, s * 0.04, 0.665), (1.46, s * 0.066, 0.36), 0.005)
    return finish_builder(b, "frame.mounting_plate", "frame", (0.84, -0.04, 0.32), "BIKE-PLT-001")


# ---------------------------------------------------------------------------
# Car
# ---------------------------------------------------------------------------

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
    b.box("body.floor_pan", "Floor pan", "body", AL, (3.90, 1.55, 0.0025), (2.35, 0, 0.25))
    b.box("body.hood", "Hood panel", "body", AL, (1.20, 1.55, 0.0025), (1.08, 0, 0.84))
    b.box("body.trunk_lid", "Trunk lid", "body", AL, (0.95, 1.55, 0.0025), (4.04, 0, 0.86))
    b.box("body.roof", "Roof panel", "body", AL, (1.70, 1.40, 0.0025), (2.35, 0, 1.44875))
    b.box("body.sunroof_glass", "Sunroof glass", "body", GL, (0.82, 0.58, 0.006), (2.35, 0, 1.438))
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.919
        b.box(f"body.sill_{side}", f"Rocker panel, {side}", "body", AL, (1.50, 0.012, 0.14), (2.35, y, 0.40))
        b.box(f"body.front_fender_{side}", f"Front fender skin, {side}", "body", AL, (1.40, 0.012, 0.20), (0.90, y, 0.80))
        b.box(f"body.front_door_{side}", f"Front door skin, {side}", "body", AL, (0.75, 0.012, 0.45), (1.975, y, 0.695))
        b.box(f"body.rear_door_{side}", f"Rear door skin, {side}", "body", AL, (0.75, 0.012, 0.45), (2.725, y, 0.695))
        b.box(f"body.rear_quarter_{side}", f"Rear quarter panel, {side}", "body", AL, (1.42, 0.012, 0.20), (3.81, y, 0.80))
        b.box(f"body.door_handle_front_{side}", f"Front door handle, {side}", "body", AL, (0.14, 0.014, 0.025), (2.25, s * 0.918, 0.83))
        b.box(f"body.door_handle_rear_{side}", f"Rear door handle, {side}", "body", AL, (0.14, 0.014, 0.025), (3.00, s * 0.918, 0.83))
        b.tube(f"body.roof_rail_{side}", f"Roof rail, {side}", "body", AL, (1.58, s * 0.712, 1.41), (3.12, s * 0.712, 1.41), 0.050, 0.004)
        b.tube(f"body.a_pillar_{side}", f"A pillar, {side}", "body", AL, (1.66, s * 0.72, 0.90), (1.56, s * 0.70, 1.40), 0.055, 0.004)
        b.tube(f"body.b_pillar_{side}", f"B pillar, {side}", "body", AL, (2.35, s * 0.70, 0.88), (2.35, s * 0.70, 1.38), 0.060, 0.005)
        b.tube(f"body.c_pillar_{side}", f"C pillar, {side}", "body", AL, (3.05, s * 0.72, 0.90), (3.14, s * 0.70, 1.40), 0.060, 0.005)
        b.box(f"body.side_window_front_{side}", f"Front side glass, {side}", "body", GL, (0.63, 0.006, 0.38), (1.995, s * 0.912, 1.15))
        b.box(f"body.side_window_rear_{side}", f"Rear side glass, {side}", "body", GL, (0.63, 0.006, 0.38), (2.705, s * 0.912, 1.15))
        b.box(f"body.mirror_{side}", f"Door mirror, {side}", "body", AL, (0.16, 0.12, 0.10), (1.42, s * 0.84, 0.98))
        b.box(f"body.wiper_{side}", f"Windshield wiper, {side}", "body", AL, (0.32, 0.014, 0.012), (1.60, s * 0.24, 0.965))
        b.box(f"body.door_hinge_front_upper_{side}", f"Front door upper hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (1.58, s * 0.905, 0.86))
        b.box(f"body.door_hinge_front_lower_{side}", f"Front door lower hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (1.58, s * 0.905, 0.55))
        b.box(f"body.door_hinge_rear_upper_{side}", f"Rear door upper hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (2.36, s * 0.905, 0.86))
        b.box(f"body.door_hinge_rear_lower_{side}", f"Rear door lower hinge, {side}", "body", ST, (0.07, 0.020, 0.05), (2.36, s * 0.905, 0.55))
        b.box(f"body.door_latch_front_{side}", f"Front door latch, {side}", "body", ST, (0.08, 0.04, 0.10), (2.36, s * 0.89, 0.80))
        b.box(f"body.door_latch_rear_{side}", f"Rear door latch, {side}", "body", ST, (0.08, 0.04, 0.10), (3.11, s * 0.89, 0.80))
    b.box("body.windshield", "Windshield glass", "body", GL, (0.006, 1.36, 0.74), (1.65, 0, 1.13), rotation=(0, -35, 0))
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
        b.box(f"brakes.{tag}_caliper", f"Brake caliper, {tag.replace('_', ' ')}", "brakes", AL, (0.10, 0.05, 0.14), (x + 0.13, s * 0.72, 0.41))
        b.tube(f"brakes.{tag}_hose", f"Brake hose, {tag.replace('_', ' ')}", "brakes", RB, (x + 0.10, s * 0.70, 0.46), (x + 0.02, s * 0.55, 0.46), 0.012, 0.002)
        b.rod(f"suspension.{tag}_lower_arm", f"Lower control arm, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.70, s * 0.42, 0.31), (x, s * 0.68, 0.28), 0.030)
        b.rod(f"suspension.{tag}_upper_arm", f"Upper control arm, {tag.replace('_', ' ')}", "suspension", ST, (1.05 if x < 2.0 else 3.72, s * 0.45, 0.62), (x, s * 0.68, 0.56), 0.025)
        b.tube(f"suspension.{tag}_shock", f"Shock absorber, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.72, s * 0.62, 0.31), (0.98 if x < 2.0 else 3.70, s * 0.58, 0.96), 0.045, 0.006)
        b.tube(f"suspension.{tag}_spring", f"Coil spring, {tag.replace('_', ' ')}", "suspension", ST, (0.95 if x < 2.0 else 3.72, s * 0.60, 0.34), (0.98 if x < 2.0 else 3.70, s * 0.58, 0.84), 0.095, 0.008)
        b.rod(f"suspension.{tag}_bump_stop", f"Bump stop, {tag.replace('_', ' ')}", "suspension", RB, (0.98, s * 0.52, 0.42), (0.98, s * 0.52, 0.52), 0.035)
    b.tube("suspension.front_subframe_rail_left", "Front subframe rail, left", "suspension", ST, (0.72, -0.40, 0.30), (1.38, -0.40, 0.30), 0.060, 0.006)
    b.tube("suspension.front_subframe_rail_right", "Front subframe rail, right", "suspension", ST, (0.72, 0.40, 0.30), (1.38, 0.40, 0.30), 0.060, 0.006)
    b.tube("suspension.front_subframe_cross", "Front subframe crossmember", "suspension", ST, (1.05, -0.40, 0.30), (1.05, 0.40, 0.30), 0.050, 0.005)
    b.tube("suspension.rear_subframe_rail_left", "Rear subframe rail, left", "suspension", ST, (3.40, -0.42, 0.31), (4.00, -0.42, 0.31), 0.060, 0.006)
    b.tube("suspension.rear_subframe_rail_right", "Rear subframe rail, right", "suspension", ST, (3.40, 0.42, 0.31), (4.00, 0.42, 0.31), 0.060, 0.006)
    b.tube("suspension.rear_subframe_cross", "Rear subframe crossmember", "suspension", ST, (3.72, -0.42, 0.31), (3.72, 0.42, 0.31), 0.050, 0.005)
    b.tube("suspension.front_anti_roll_bar", "Front anti-roll bar", "suspension", ST, (0.80, -0.68, 0.32), (0.80, 0.68, 0.32), 0.028, 0.003)
    b.tube("suspension.rear_anti_roll_bar", "Rear anti-roll bar", "suspension", ST, (3.92, -0.68, 0.32), (3.92, 0.68, 0.32), 0.026, 0.003)
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"suspension.front_link_{side}", f"Front sway bar link, {side}", "suspension", ST, (0.80, s * 0.66, 0.32), (0.95, s * 0.66, 0.42), 0.018)
        b.rod(f"suspension.rear_link_{side}", f"Rear sway bar link, {side}", "suspension", ST, (3.92, s * 0.66, 0.32), (3.75, s * 0.66, 0.42), 0.018)
    # Steering.
    b.box("steering.rack", "Steering rack", "steering", AL, (0.06, 1.30, 0.06), (1.08, 0, 0.36))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"steering.tie_rod_{side}", f"Tie rod, {side}", "steering", ST, (1.08, s * 0.60, 0.36), (0.95, s * 0.68, 0.34), 0.018)
    b.tube("steering.column", "Steering column", "steering", ST, (1.08, 0.05, 0.38), (1.41, -0.38, 1.00), 0.040, 0.004)
    b.tube("steering.wheel_ring", "Steering wheel rim", "steering", AL, (1.40, -0.38, 1.00), (1.43, -0.38, 1.00), 0.34, 0.03)
    for i, ang in enumerate((90, 210, 330)):
        a = math.radians(ang)
        b.rod(f"steering.wheel_spoke_{i}", f"Steering wheel spoke {i}", "steering", AL,
              (1.415, -0.38, 1.00), (1.415, -0.38 + 0.155 * math.cos(a), 1.00 + 0.155 * math.sin(a)), 0.012)
    # Powertrain: engine internals, transmission, and drive axles.
    b.box("powertrain.engine_block", "Engine block", "powertrain", AL, (0.46, 0.40, 0.33), (1.02, 0, 0.56))
    b.box("powertrain.cylinder_head", "Cylinder head", "powertrain", AL, (0.44, 0.34, 0.10), (1.02, 0, 0.78))
    b.box("powertrain.valve_cover", "Valve cover", "powertrain", AL, (0.40, 0.26, 0.04), (1.02, 0, 0.82))
    b.box("powertrain.oil_pan", "Oil pan", "powertrain", AL, (0.40, 0.30, 0.10), (1.02, 0, 0.35))
    b.box("powertrain.intake_manifold", "Intake manifold", "powertrain", AL, (0.34, 0.12, 0.10), (1.02, 0.26, 0.76))
    b.box("powertrain.exhaust_manifold", "Exhaust manifold", "powertrain", ST, (0.36, 0.10, 0.10), (1.02, -0.25, 0.72))
    b.rod("powertrain.throttle_body", "Throttle body", "powertrain", AL, (1.25, 0, 0.74), (1.30, 0, 0.74), 0.06)
    b.rod("powertrain.alternator", "Alternator", "powertrain", AL, (0.77, 0.24, 0.62), (0.89, 0.24, 0.62), 0.15)
    b.rod("powertrain.starter", "Starter motor", "powertrain", ST, (0.77, -0.25, 0.50), (0.89, -0.25, 0.50), 0.10)
    b.box("powertrain.ignition_coil", "Ignition coil pack", "powertrain", AL, (0.12, 0.10, 0.08), (1.32, 0.18, 0.72))
    b.box("powertrain.timing_cover", "Timing cover", "powertrain", AL, (0.04, 0.30, 0.36), (0.775, 0, 0.58))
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
    b.box("powertrain.transmission", "Transmission case", "powertrain", AL, (0.50, 0.32, 0.30), (1.62, 0, 0.50))
    b.tube("powertrain.bellhousing", "Bellhousing", "powertrain", AL, (1.25, 0, 0.53), (1.38, 0, 0.53), 0.32, 0.010)
    b.box("powertrain.transmission_mount", "Transmission mount", "powertrain", RB, (0.12, 0.18, 0.05), (1.80, 0, 0.34))
    b.tube("powertrain.driveshaft", "Driveshaft", "powertrain", ST, (1.88, 0, 0.42), (3.62, 0, 0.40), 0.070, 0.006)
    b.box("powertrain.center_bearing", "Driveshaft center bearing", "powertrain", ST, (0.06, 0.12, 0.10), (2.75, 0, 0.43))
    b.box("powertrain.differential", "Rear differential", "powertrain", ST, (0.26, 0.24, 0.24), (3.75, 0, 0.36))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.rod(f"powertrain.half_shaft_{side}", f"Rear half shaft, {side}", "powertrain", ST, (3.75, s * 0.20, 0.36), (3.75, s * 0.68, 0.33), 0.045)
        b.rod(f"powertrain.cv_axle_{side}", f"Front CV axle, {side}", "powertrain", ST, (1.58, s * 0.22, 0.46), (0.98, s * 0.68, 0.34), 0.035)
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
    b.box("thermal.heater_core", "Heater core", "thermal", AL, (0.20, 0.30, 0.16), (1.95, 0.10, 0.75))
    b.box("thermal.thermostat_housing", "Thermostat housing", "thermal", AL, (0.08, 0.08, 0.06), (1.05, 0.20, 0.80))
    b.tube("thermal.heater_hose_supply", "Heater supply hose", "thermal", RB, (1.95, 0.10, 0.78), (1.62, 0.10, 0.80), 0.022, 0.003)
    b.tube("thermal.heater_hose_return", "Heater return hose", "thermal", RB, (1.95, 0.20, 0.76), (1.62, 0.20, 0.78), 0.022, 0.003)
    b.rod("thermal.radiator_cap", "Radiator cap", "thermal", ST, (0.32, 0.25, 0.80), (0.32, 0.25, 0.84), 0.04)
    # Electrical.
    b.box("electrical.battery", "12 V battery", "electrical", LI, (0.28, 0.20, 0.20), (1.95, -0.55, 0.42))
    b.box("electrical.battery_tray", "Battery tray", "electrical", ST, (0.32, 0.24, 0.02), (1.95, -0.55, 0.31))
    b.box("electrical.ecu", "Engine control unit", "electrical", AL, (0.18, 0.16, 0.06), (2.10, 0.45, 0.74))
    b.box("electrical.fuse_box", "Fuse and relay box", "electrical", AL, (0.14, 0.20, 0.08), (1.86, 0.55, 0.74))
    b.tube("electrical.harness_battery_starter", "Battery-to-starter cable", "electrical", CU, (1.95, -0.55, 0.50), (1.02, -0.25, 0.50), 0.018, 0.002)
    b.tube("electrical.harness_ecu_engine", "ECU-to-engine harness", "electrical", CU, (2.10, 0.45, 0.74), (1.25, 0.20, 0.74), 0.018, 0.002)
    b.tube("electrical.harness_front", "Front lighting harness", "electrical", CU, (1.86, 0.55, 0.74), (0.40, 0.55, 0.70), 0.015, 0.002)
    b.rod("electrical.horn", "Horn", "electrical", AL, (0.38, -0.45, 0.45), (0.45, -0.45, 0.45), 0.08)
    b.rod("electrical.parking_sensor", "Parking sensor", "electrical", AL, (4.52, -0.30, 0.54), (4.54, -0.30, 0.54), 0.03, count=4, offset=(0, 0.20, 0))
    b.tube("electrical.ground_strap", "Ground strap", "electrical", CU, (1.95, -0.50, 0.32), (2.20, -0.50, 0.26), 0.015, 0.002)
    b.tube("electrical.door_speaker_front_left", "Front left door speaker", "electrical", AL, (2.02, -0.900, 0.60), (2.02, -0.884, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_front_right", "Front right door speaker", "electrical", AL, (2.02, 0.884, 0.60), (2.02, 0.900, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_rear_left", "Rear left door speaker", "electrical", AL, (2.72, -0.900, 0.60), (2.72, -0.884, 0.60), 0.16, 0.02)
    b.tube("electrical.door_speaker_rear_right", "Rear right door speaker", "electrical", AL, (2.72, 0.884, 0.60), (2.72, 0.900, 0.60), 0.16, 0.02)
    for tag, x in (("front", 2.02), ("rear", 2.72)):
        for side, s in (("left", -1.0), ("right", 1.0)):
            b.box(f"electrical.window_motor_{tag}_{side}", f"{tag.title()} {side} window motor", "electrical", AL, (0.08, 0.03, 0.08), (x, s * 0.885, 0.75))
    b.box("electrical.amplifier", "Audio amplifier", "electrical", AL, (0.25, 0.18, 0.06), (3.50, -0.45, 0.30))
    # Cabin.
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.38
        b.box(f"cabin.front_seat_base_{side}", f"Front seat base, {side}", "cabin", AL, (0.40, 0.36, 0.06), (2.05, y, 0.29))
        b.box(f"cabin.front_seat_cushion_{side}", f"Front seat cushion, {side}", "cabin", FO, (0.50, 0.50, 0.12), (2.05, y, 0.50))
        b.box(f"cabin.front_seat_back_{side}", f"Front seat backrest, {side}", "cabin", FO, (0.12, 0.48, 0.55), (1.82, y, 0.88), rotation=(0, -10, 0))
        b.box(f"cabin.front_headrest_{side}", f"Front headrest, {side}", "cabin", FO, (0.10, 0.24, 0.16), (1.80, y, 1.22))
        b.box(f"cabin.front_seat_belt_{side}", f"Front seat belt, {side}", "cabin", RB, (0.03, 0.06, 0.65), (1.93, y, 0.80))
    b.box("cabin.rear_cushion", "Rear seat cushion", "cabin", FO, (0.52, 0.40, 0.12), (2.95, -0.42, 0.48), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_backrest", "Rear seat backrest", "cabin", FO, (0.12, 0.40, 0.52), (3.23, -0.42, 0.86), rotation=(0, 10, 0), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_headrest", "Rear headrest", "cabin", FO, (0.09, 0.24, 0.14), (3.27, -0.42, 1.18), count=3, offset=(0, 0.42, 0))
    b.box("cabin.rear_bench_base", "Rear bench base", "cabin", AL, (0.50, 1.30, 0.04), (2.95, 0, 0.34))
    b.box("cabin.dashboard", "Dashboard", "cabin", CF, (0.22, 1.45, 0.10), (1.52, 0, 0.92))
    b.box("cabin.instrument_cluster", "Instrument cluster", "cabin", CF, (0.06, 0.36, 0.14), (1.40, -0.38, 0.98))
    b.box("cabin.center_console", "Center console", "cabin", CF, (0.55, 0.22, 0.16), (2.05, 0, 0.42))
    b.box("cabin.glovebox", "Glovebox door", "cabin", CF, (0.03, 0.35, 0.14), (1.42, 0.50, 0.80))
    b.box("cabin.interior_mirror", "Interior mirror", "cabin", AL, (0.03, 0.24, 0.07), (1.78, 0, 1.28))
    b.box("cabin.parcel_shelf", "Rear parcel shelf", "cabin", AL, (0.28, 1.30, 0.015), (3.45, 0, 1.10))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"cabin.armrest_front_{side}", f"Front door armrest, {side}", "cabin", FO, (0.40, 0.06, 0.06), (1.975, s * 0.872, 0.86))
        b.box(f"cabin.armrest_rear_{side}", f"Rear door armrest, {side}", "cabin", FO, (0.40, 0.06, 0.06), (2.725, s * 0.872, 0.86))
        b.box(f"cabin.map_pocket_front_{side}", f"Front door map pocket, {side}", "cabin", CF, (0.35, 0.020, 0.10), (1.975, s * 0.885, 0.68))
        b.box(f"cabin.map_pocket_rear_{side}", f"Rear door map pocket, {side}", "cabin", CF, (0.35, 0.020, 0.10), (2.725, s * 0.885, 0.68))
        b.box(f"cabin.floor_mat_front_{side}", f"Front floor mat, {side}", "cabin", RB, (0.42, 0.40, 0.008), (2.05, s * 0.40, 0.255))
        b.box(f"cabin.floor_mat_rear_{side}", f"Rear floor mat, {side}", "cabin", RB, (0.42, 0.40, 0.008), (2.95, s * 0.40, 0.255))
        b.box(f"cabin.rear_seat_belt_{side}", f"Rear seat belt, {side}", "cabin", RB, (0.03, 0.06, 0.60), (3.15, s * 0.38, 0.80))
        b.box(f"cabin.sun_visor_{side}", f"Sun visor, {side}", "cabin", FO, (0.02, 0.35, 0.14), (1.62, s * 0.35, 1.37))
        b.box(f"cabin.air_vent_inner_{side}", f"Inner dashboard vent, {side}", "cabin", CF, (0.03, 0.16, 0.06), (1.405, s * 0.28, 0.95))
        b.box(f"cabin.air_vent_outer_{side}", f"Outer dashboard vent, {side}", "cabin", CF, (0.03, 0.16, 0.06), (1.405, s * 0.60, 0.95))
    # Fuel system.
    b.tube("fuel.tank", "Fuel tank", "fuel", AL, (3.40, -0.50, 0.30), (3.40, 0.50, 0.30), 0.24, 0.004)
    b.box("fuel.tank_strap_front", "Fuel tank strap, front", "fuel", AL, (0.04, 1.04, 0.02), (3.20, 0, 0.42))
    b.box("fuel.tank_strap_rear", "Fuel tank strap, rear", "fuel", AL, (0.04, 1.04, 0.02), (3.60, 0, 0.42))
    b.tube("fuel.filler_neck", "Fuel filler neck", "fuel", RB, (3.60, 0.45, 0.40), (4.20, 0.80, 0.80), 0.05, 0.003)
    b.rod("fuel.pump", "Fuel pump", "fuel", AL, (3.40, 0, 0.20), (3.40, 0, 0.30), 0.10)
    b.rod("fuel.filter", "Fuel filter", "fuel", AL, (3.40, 0.20, 0.26), (3.55, 0.20, 0.26), 0.07)
    b.rod("fuel.evap_canister", "EVAP canister", "fuel", AL, (3.00, 0.50, 0.28), (3.15, 0.50, 0.28), 0.06)
    b.tube("fuel.supply_line", "Fuel supply line", "fuel", ST, (3.20, -0.40, 0.21), (1.10, -0.20, 0.32), 0.012, 0.002)
    b.tube("fuel.return_line", "Fuel return line", "fuel", ST, (3.20, 0.40, 0.21), (1.10, 0.20, 0.32), 0.012, 0.002)
    return finish_builder(b, "body.mounting_plate", "body", (2.29, -0.04, 0.42), "CAR-PLT-001")


# ---------------------------------------------------------------------------
# Truck
# ---------------------------------------------------------------------------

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
        b.rod(f"brakes.{tag}_rotor", f"Brake rotor, {name}", "brakes", ST,
              (x, s * (abs(yw) - 0.14), 0.475), (x, s * (abs(yw) - 0.17), 0.475), 0.34)
        b.box(f"brakes.{tag}_caliper", f"Brake caliper, {name}", "brakes", AL, (0.14, 0.08, 0.16), (x + 0.14, s * (abs(yw) - 0.10), 0.595))
        b.rod(f"brakes.{tag}_chamber", f"Brake chamber, {name}", "brakes", ST, (x - 0.28, s * 0.52, 0.70), (x - 0.14, s * 0.52, 0.70), 0.10)
    b.tube("wheels.front_axle", "Front axle beam", "wheels", ST, (1.35, -1.04, 0.475), (1.35, 1.04, 0.475), 0.12, 0.02)
    b.tube("wheels.rear_axle", "Rear axle housing", "wheels", ST, (6.30, -1.06, 0.475), (6.30, 1.06, 0.475), 0.16, 0.02)
    # Chassis.
    b.box("chassis.rail_left", "Chassis rail, left", "chassis", ST, (7.60, 0.06, 0.20), (4.55, -0.45, 0.78))
    b.box("chassis.rail_right", "Chassis rail, right", "chassis", ST, (7.60, 0.06, 0.20), (4.55, 0.45, 0.78))
    b.box("chassis.crossmember", "Chassis crossmember", "chassis", ST, (0.08, 0.98, 0.14), (1.00, 0, 0.78), count=7, offset=(1.05, 0, 0))
    b.box("chassis.gusset_left", "Frame gusset, left", "chassis", ST, (0.14, 0.06, 0.16), (1.00, -0.45, 0.94), count=4, offset=(1.05, 0, 0))
    b.box("chassis.gusset_right", "Frame gusset, right", "chassis", ST, (0.14, 0.06, 0.16), (1.00, 0.45, 0.94), count=4, offset=(1.05, 0, 0))
    b.box("chassis.rear_underride_bar", "Rear underride bar", "chassis", ST, (0.06, 2.20, 0.12), (8.46, 0, 0.42))
    b.box("chassis.underride_support_left", "Underride support, left", "chassis", ST, (0.10, 0.08, 0.45), (8.40, -0.55, 0.65))
    b.box("chassis.underride_support_right", "Underride support, right", "chassis", ST, (0.10, 0.08, 0.45), (8.40, 0.55, 0.65))
    b.box("chassis.cab_mount_left", "Cab mount, left", "chassis", RB, (0.16, 0.12, 0.08), (0.95, -0.45, 0.94))
    b.box("chassis.cab_mount_right", "Cab mount, right", "chassis", RB, (0.16, 0.12, 0.08), (0.95, 0.45, 0.94))
    b.box("chassis.mudflap_outer_left", "Rear mudflap, outer left", "chassis", RB, (0.02, 0.34, 0.42), (6.93, -1.06, 0.42))
    b.box("chassis.mudflap_outer_right", "Rear mudflap, outer right", "chassis", RB, (0.02, 0.34, 0.42), (6.93, 1.06, 0.42))
    b.box("chassis.mudflap_inner_left", "Rear mudflap, inner left", "chassis", RB, (0.02, 0.22, 0.42), (6.93, -0.58, 0.42))
    b.box("chassis.mudflap_inner_right", "Rear mudflap, inner right", "chassis", RB, (0.02, 0.22, 0.42), (6.93, 0.58, 0.42))
    b.box("chassis.side_guard_left", "Side underrun guard, left", "chassis", AL, (2.40, 0.025, 0.12), (4.00, -1.195, 0.55))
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
    b.box("cargo.side_rib_left", "Cargo side rib, left", "cargo", AL, (0.05, 0.012, 2.20), (3.25, -1.238, 2.22), count=6, offset=(0.95, 0, 0))
    b.box("cargo.side_rib_right", "Cargo side rib, right", "cargo", AL, (0.05, 0.012, 2.20), (3.25, 1.238, 2.22), count=6, offset=(0.95, 0, 0))
    b.box("cargo.tie_rail_left_low", "Cargo tie rail, left low", "cargo", AL, (5.30, 0.02, 0.04), (5.675, -1.225, 1.75))
    b.box("cargo.tie_rail_left_high", "Cargo tie rail, left high", "cargo", AL, (5.30, 0.02, 0.04), (5.675, -1.225, 2.55))
    b.box("cargo.tie_rail_right_low", "Cargo tie rail, right low", "cargo", AL, (5.30, 0.02, 0.04), (5.675, 1.225, 1.75))
    b.box("cargo.tie_rail_right_high", "Cargo tie rail, right high", "cargo", AL, (5.30, 0.02, 0.04), (5.675, 1.225, 2.55))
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
    b.box("cab.roof_header", "Cab roof header", "cab", AL, (0.10, 2.10, 0.14), (0.80, 0, 2.66))
    b.box("cab.back_wall", "Cab back wall", "cab", AL, (0.020, 2.18, 1.72), (2.76, 0, 1.86))
    b.box("cab.front_lower_panel", "Cab front lower panel", "cab", AL, (0.04, 2.15, 0.84), (0.32, 0, 1.42))
    b.box("cab.front_apron", "Cab front apron", "cab", AL, (0.04, 2.12, 0.68), (0.30, 0, 1.22))
    b.box("cab.windshield", "Cab windshield", "cab", GL, (0.025, 2.04, 0.904), (0.56, 0, 2.235), rotation=(0, 29, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.tube(f"cab.a_pillar_{side}", f"Cab A pillar, {side}", "cab", AL, (0.36, s * 1.03, 1.83), (0.80, s * 1.03, 2.64), 0.065, 0.006)
        b.box(f"cab.door_lower_{side}", f"Cab door lower panel, {side}", "cab", AL, (1.40, 0.03, 0.80), (1.32, s * 1.135, 1.40))
        b.box(f"cab.side_window_{side}", f"Cab door glass, {side}", "cab", GL, (1.20, 0.006, 0.74), (1.35, s * 1.132, 2.20))
        b.box(f"cab.window_top_rail_{side}", f"Cab window top rail, {side}", "cab", AL, (1.40, 0.03, 0.06), (1.32, s * 1.135, 2.59))
        b.box(f"cab.b_pillar_{side}", f"Cab B pillar, {side}", "cab", AL, (0.06, 0.03, 0.80), (2.06, s * 1.135, 2.20))
        b.box(f"cab.door_handle_{side}", f"Cab door handle, {side}", "cab", AL, (0.14, 0.02, 0.05), (1.85, s * 1.148, 1.68))
        b.box(f"cab.roof_side_rail_{side}", f"Cab roof side rail, {side}", "cab", AL, (1.92, 0.05, 0.05), (1.74, s * 1.075, 2.71))
        b.box(f"cab.mirror_{side}", f"Cab mirror, {side}", "cab", AL, (0.06, 0.20, 0.34), (0.60, s * 1.13, 2.00))
        b.tube(f"cab.mirror_arm_{side}", f"Cab mirror arm, {side}", "cab", AL, (0.75, s * 1.05, 2.05), (0.63, s * 1.22, 2.00), 0.025, 0.003)
        b.box(f"cab.step_{side}", f"Cab step, {side}", "cab", AL, (0.50, 0.14, 0.04), (1.15, s * 1.18, 0.62))
        b.box(f"cab.step_bracket_front_{side}", f"Cab step bracket, front {side}", "cab", ST, (0.06, 0.06, 0.10), (0.95, s * 1.09, 0.68))
        b.box(f"cab.step_bracket_rear_{side}", f"Cab step bracket, rear {side}", "cab", ST, (0.06, 0.06, 0.10), (1.35, s * 1.09, 0.68))
        b.tube(f"cab.grab_handle_{side}", f"Cab grab handle, {side}", "cab", AL, (2.15, s * 1.12, 1.45), (2.15, s * 1.12, 2.20), 0.022, 0.003)
        b.box(f"cab.wiper_{side}", f"Cab wiper, {side}", "cab", AL, (0.04, 0.55, 0.015), (0.42, s * 0.35, 1.98), rotation=(0, 29, 0))
        b.box(f"cab.sun_visor_{side}", f"Cab sun visor, {side}", "cab", FO, (0.02, 0.45, 0.20), (0.70, s * 0.40, 2.46))
        b.box(f"cab.door_hinge_upper_{side}", f"Cab door upper hinge, {side}", "cab", ST, (0.07, 0.03, 0.12), (0.72, s * 1.14, 1.70))
        b.box(f"cab.door_hinge_lower_{side}", f"Cab door lower hinge, {side}", "cab", ST, (0.07, 0.03, 0.12), (0.72, s * 1.14, 1.25))
        b.box(f"cab.door_latch_{side}", f"Cab door latch, {side}", "cab", ST, (0.08, 0.04, 0.10), (2.02, s * 1.11, 1.45))
        b.tube(f"cab.door_check_strap_{side}", f"Cab door check strap, {side}", "cab", RB, (0.75, s * 1.08, 1.55), (1.45, s * 1.10, 1.55), 0.012, 0.002)
        b.tube(f"cab.air_horn_{side}", f"Cab air horn, {side}", "cab", ST, (1.30, s * 0.62, 2.80), (1.75, s * 0.62, 2.80), 0.06, 0.004)
    b.box("cab.front_bumper", "Front bumper", "cab", AL, (0.16, 2.30, 0.22), (0.08, 0, 0.55))
    b.box("cab.grille", "Front grille", "cab", CF, (0.025, 1.20, 0.34), (0.285, 0, 1.28))
    # Suspension: multi-leaf springs, hangers, shocks, sway bar, U-bolts, stops, torque rods.
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"suspension.front_leaf_{side}", f"Front leaf spring, {side}", "suspension", ST, (1.20, 0.07, 0.025), (1.35, s * 0.62, 0.62), count=4, offset=(0, 0, -0.022))
        b.box(f"suspension.rear_leaf_{side}", f"Rear leaf spring, {side}", "suspension", ST, (1.50, 0.08, 0.030), (6.30, s * 0.62, 0.62), count=4, offset=(0, 0, -0.025))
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
    b.tube("suspension.front_sway_bar", "Front anti-roll bar", "suspension", ST, (0.98, -0.72, 0.58), (0.98, 0.72, 0.58), 0.040, 0.004)
    # Steering.
    b.box("steering.gearbox", "Steering gearbox", "steering", ST, (0.16, 0.14, 0.18), (1.20, 0.50, 0.72))
    b.box("steering.pitman_arm", "Pitman arm", "steering", ST, (0.06, 0.06, 0.22), (1.20, 0.62, 0.60))
    b.tube("steering.drag_link", "Drag link", "steering", ST, (1.20, 0.65, 0.50), (1.35, 0.92, 0.48), 0.035, 0.004)
    b.tube("steering.tie_rod", "Tie rod", "steering", ST, (1.36, -0.95, 0.48), (1.36, 0.95, 0.48), 0.035, 0.004)
    b.rod("steering.kingpin_left", "Kingpin, left", "steering", ST, (1.35, -1.00, 0.40), (1.35, -1.00, 0.56), 0.050)
    b.rod("steering.kingpin_right", "Kingpin, right", "steering", ST, (1.35, 1.00, 0.40), (1.35, 1.00, 0.56), 0.050)
    b.tube("steering.column", "Steering column", "steering", ST, (1.20, 0.45, 0.80), (1.68, 0.40, 1.90), 0.045, 0.005)
    b.tube("steering.wheel_ring", "Steering wheel rim", "steering", AL, (1.68, 0.40, 1.95), (1.70, 0.40, 1.95), 0.46, 0.04)
    for i, ang in enumerate((0, 120, 240)):
        a = math.radians(ang)
        b.rod(f"steering.wheel_spoke_{i}", f"Steering wheel spoke {i}", "steering", ST,
              (1.69, 0.40, 1.95), (1.69, 0.40 + 0.21 * math.cos(a), 1.95 + 0.21 * math.sin(a)), 0.018)
    b.box("steering.u_joint_lower", "Steering lower U-joint", "steering", ST, (0.08, 0.08, 0.08), (1.40, 0.43, 1.25))
    b.box("steering.u_joint_upper", "Steering upper U-joint", "steering", ST, (0.08, 0.08, 0.08), (1.55, 0.41, 1.60))
    # Powertrain: engine internals, transmission, driveshaft, and rear axle.
    b.box("powertrain.engine_block", "Engine block", "powertrain", AL, (0.85, 0.55, 0.35), (0.95, 0, 0.65))
    b.box("powertrain.cylinder_head", "Cylinder head", "powertrain", AL, (0.82, 0.48, 0.08), (0.95, 0, 0.86))
    b.box("powertrain.valve_cover", "Valve cover", "powertrain", AL, (0.78, 0.42, 0.04), (0.95, 0, 0.92))
    b.box("powertrain.oil_pan", "Oil pan", "powertrain", AL, (0.70, 0.40, 0.10), (0.95, 0, 0.40))
    b.box("powertrain.intake_manifold", "Intake manifold", "powertrain", AL, (0.60, 0.14, 0.10), (0.95, 0.32, 0.90))
    b.box("powertrain.exhaust_manifold", "Exhaust manifold", "powertrain", ST, (0.60, 0.12, 0.10), (0.95, -0.32, 0.84))
    b.rod("powertrain.turbocharger", "Turbocharger", "powertrain", ST, (1.42, -0.32, 0.86), (1.58, -0.32, 0.86), 0.22)
    b.rod("powertrain.injector", "Fuel injector", "powertrain", ST, (0.58, 0, 0.93), (0.58, 0, 0.97), 0.025, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.alternator", "Alternator", "powertrain", AL, (0.50, 0.30, 0.72), (0.66, 0.30, 0.72), 0.16)
    b.rod("powertrain.starter", "Starter motor", "powertrain", ST, (0.50, -0.30, 0.58), (0.66, -0.30, 0.58), 0.12)
    b.box("powertrain.air_compressor", "Air compressor", "powertrain", ST, (0.22, 0.20, 0.20), (0.70, 0.42, 0.76))
    b.rod("powertrain.power_steering_pump", "Power steering pump", "powertrain", AL, (0.55, 0.45, 0.82), (0.66, 0.45, 0.82), 0.12)
    b.box("powertrain.timing_cover", "Timing gear cover", "powertrain", AL, (0.05, 0.40, 0.38), (0.50, 0, 0.65))
    b.tube("powertrain.accessory_belt", "Accessory drive belt", "powertrain", RB, (0.52, 0.34, 0.84), (0.52, 0.34, 0.48), 0.03, 0.005)
    b.tube("powertrain.dipstick", "Oil dipstick tube", "powertrain", ST, (0.95, 0.29, 0.45), (0.95, 0.31, 0.80), 0.010, 0.001)
    b.rod("powertrain.piston", "Piston", "powertrain", AL, (0.58, 0, 0.62), (0.58, 0, 0.80), 0.10, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.connecting_rod", "Connecting rod", "powertrain", ST, (0.58, 0, 0.63), (0.58, 0.12, 0.58), 0.030, count=6, offset=(0.13, 0, 0))
    b.rod("powertrain.crankshaft", "Crankshaft", "powertrain", ST, (0.45, 0, 0.56), (1.45, 0, 0.56), 0.080)
    b.rod("powertrain.camshaft", "Camshaft", "powertrain", ST, (0.48, 0.15, 0.80), (1.42, 0.15, 0.80), 0.045)
    b.tube("powertrain.cylinder_liner", "Cylinder liner", "powertrain", ST, (0.58, 0, 0.55), (0.58, 0, 0.82), 0.11, 0.008, count=6, offset=(0.13, 0, 0))
    for side, s in (("left", -1.0), ("right", 1.0)):
        b.box(f"powertrain.engine_mount_{side}", f"Engine mount, {side}", "powertrain", RB, (0.10, 0.12, 0.08), (0.95, s * 0.34, 0.50))
    b.box("powertrain.transmission_case", "Transmission case", "powertrain", AL, (0.72, 0.42, 0.42), (1.58, 0, 0.66))
    b.tube("powertrain.clutch_housing", "Clutch housing", "powertrain", AL, (1.12, 0, 0.66), (1.25, 0, 0.66), 0.50, 0.015)
    b.box("powertrain.transmission_mount", "Transmission mount", "powertrain", RB, (0.16, 0.22, 0.08), (1.80, 0, 0.48))
    b.rod("powertrain.input_shaft", "Transmission input shaft", "powertrain", ST, (1.25, 0, 0.66), (1.94, 0, 0.66), 0.050)
    b.rod("powertrain.output_shaft", "Transmission output shaft", "powertrain", ST, (1.25, 0, 0.58), (1.94, 0, 0.58), 0.055)
    b.rod("powertrain.gear", "Transmission gear", "powertrain", ST, (1.32, 0, 0.64), (1.345, 0, 0.64), 0.26, count=6, offset=(0.08, 0, 0))
    b.tube("powertrain.driveshaft_front", "Front driveshaft", "powertrain", ST, (1.95, 0, 0.52), (3.85, 0, 0.49), 0.11, 0.008)
    b.box("powertrain.center_bearing", "Driveshaft center bearing", "powertrain", RB, (0.10, 0.16, 0.12), (3.85, 0, 0.50))
    b.tube("powertrain.driveshaft_rear", "Rear driveshaft", "powertrain", ST, (3.90, 0, 0.49), (5.95, 0, 0.48), 0.11, 0.008)
    b.box("powertrain.differential", "Differential carrier", "powertrain", ST, (0.32, 0.30, 0.30), (6.30, 0, 0.48))
    b.rod("powertrain.half_shaft_left", "Rear half shaft, left", "powertrain", ST, (6.30, -0.18, 0.475), (6.30, -0.72, 0.475), 0.080)
    b.rod("powertrain.half_shaft_right", "Rear half shaft, right", "powertrain", ST, (6.30, 0.18, 0.475), (6.30, 0.72, 0.475), 0.080)
    # Exhaust.
    b.tube("exhaust.downpipe", "Exhaust downpipe", "exhaust", ST, (1.50, -0.34, 0.80), (1.90, -0.42, 0.45), 0.09, 0.004)
    b.tube("exhaust.muffler", "Exhaust muffler", "exhaust", ST, (2.00, -0.50, 0.58), (2.80, -0.50, 0.58), 0.28, 0.005)
    b.tube("exhaust.connector", "Exhaust connector pipe", "exhaust", ST, (2.80, -0.50, 0.58), (2.70, 0.90, 0.75), 0.09, 0.004)
    b.tube("exhaust.stack", "Vertical exhaust stack", "exhaust", ST, (2.70, 0.95, 0.75), (2.70, 0.95, 2.95), 0.11, 0.004)
    b.tube("exhaust.stack_shield", "Exhaust stack heat shield", "exhaust", AL, (2.70, 0.95, 1.30), (2.70, 0.95, 2.50), 0.19, 0.002)
    b.rod("exhaust.hanger", "Exhaust hanger", "exhaust", ST, (2.10, -0.50, 0.55), (2.10, -0.50, 0.60), 0.015, count=3, offset=(0.25, 0, 0))
    # Thermal: radiator, fan, hoses, intercooler, air filter, heater.
    b.box("thermal.radiator", "Radiator", "thermal", AL, (0.06, 1.20, 0.70), (0.42, 0, 1.15))
    b.tube("thermal.fan_shroud", "Fan shroud", "thermal", AL, (0.48, 0, 1.12), (0.55, 0, 1.12), 0.62, 0.03)
    for i, angle in enumerate((0, 30, 60, 90, 120, 150)):
        b.box(f"thermal.fan_blade_{i}", f"Cooling fan blade {i}", "thermal", AL, (0.02, 0.42, 0.08), (0.61, 0, 1.12), rotation=(angle, 0, 0))
    b.rod("thermal.fan_hub", "Cooling fan hub", "thermal", ST, (0.58, 0, 1.12), (0.65, 0, 1.12), 0.12)
    b.box("thermal.intercooler", "Charge-air intercooler", "thermal", AL, (0.05, 1.00, 0.50), (0.38, 0, 1.55))
    b.tube("thermal.upper_hose", "Radiator upper hose", "thermal", RB, (0.42, 0.25, 1.55), (0.95, 0.30, 0.92), 0.06, 0.005)
    b.tube("thermal.lower_hose", "Radiator lower hose", "thermal", RB, (0.42, -0.25, 0.95), (0.95, -0.28, 0.60), 0.06, 0.005)
    b.box("thermal.coolant_reservoir", "Coolant reservoir", "thermal", AL, (0.26, 0.20, 0.26), (2.25, 0.65, 1.25))
    b.tube("thermal.air_filter_housing", "Air filter housing", "thermal", AL, (0.45, 0.75, 1.50), (0.85, 0.75, 1.50), 0.28, 0.006)
    b.tube("thermal.air_intake_tube", "Engine air intake tube", "thermal", RB, (0.85, 0.75, 1.50), (0.95, 0.32, 0.90), 0.07, 0.005)
    b.box("thermal.heater_core", "Cab heater core", "thermal", AL, (0.25, 0.50, 0.20), (2.30, -0.70, 1.45))
    b.rod("thermal.radiator_mount", "Radiator mount", "thermal", RB, (0.42, -0.55, 0.80), (0.42, -0.55, 0.84), 0.040, count=2, offset=(0, 1.10, 0))
    # Fuel, air, and electrical.
    b.tube("fuel.tank", "Fuel tank", "fuel", AL, (2.95, -1.05, 0.65), (3.85, -1.05, 0.65), 0.36, 0.006)
    b.box("fuel.tank_strap_front", "Fuel tank strap, front", "fuel", ST, (0.05, 0.38, 0.03), (3.10, -1.05, 0.835))
    b.box("fuel.tank_strap_rear", "Fuel tank strap, rear", "fuel", ST, (0.05, 0.38, 0.03), (3.70, -1.05, 0.835))
    b.tube("fuel.filler_neck", "Fuel filler neck", "fuel", RB, (3.70, -1.00, 0.80), (3.70, -1.12, 1.05), 0.05, 0.004)
    b.rod("fuel.cap", "Fuel filler cap", "fuel", ST, (3.70, -1.12, 1.05), (3.70, -1.12, 1.08), 0.06)
    b.tube("fuel.supply_line", "Fuel supply line", "fuel", ST, (2.95, -0.90, 0.60), (1.42, -0.36, 0.55), 0.012, 0.002)
    b.tube("fuel.return_line", "Fuel return line", "fuel", ST, (2.95, -0.88, 0.66), (1.42, -0.34, 0.60), 0.012, 0.002)
    for i, x0 in enumerate((3.05, 3.75, 4.45)):
        b.tube(f"fuel.air_tank_{i}", f"Air tank {i + 1}", "fuel", ST, (x0, 0.55, 0.55), (x0 + 0.65, 0.55, 0.55), 0.14, 0.006)
        b.box(f"fuel.air_tank_bracket_{i}", f"Air tank bracket {i + 1}", "fuel", ST, (0.05, 0.20, 0.04), (x0 + 0.325, 0.55, 0.635))
    b.tube("fuel.air_line_primary", "Compressed air line, primary", "fuel", CU, (4.00, 0.55, 0.62), (1.50, 0.55, 0.70), 0.012, 0.002)
    b.tube("fuel.air_line_secondary", "Compressed air line, secondary", "fuel", CU, (4.70, 0.50, 0.62), (1.50, 0.50, 0.66), 0.012, 0.002)
    b.box("electrical.battery_left", "Battery box, left", "electrical", LI, (0.38, 0.26, 0.28), (3.25, -0.98, 0.60))
    b.box("electrical.battery_right", "Battery box, right", "electrical", LI, (0.38, 0.26, 0.28), (3.25, 0.98, 0.60))
    b.box("electrical.battery_tray_left", "Battery tray, left", "electrical", ST, (0.42, 0.30, 0.02), (3.25, -0.98, 0.455))
    b.box("electrical.battery_tray_right", "Battery tray, right", "electrical", ST, (0.42, 0.30, 0.02), (3.25, 0.98, 0.455))
    b.tube("electrical.battery_cable_left", "Battery cable, left", "electrical", CU, (3.06, -0.92, 0.56), (1.60, -0.40, 0.60), 0.020, 0.003)
    b.tube("electrical.battery_cable_right", "Battery cable, right", "electrical", CU, (3.06, 0.92, 0.56), (1.60, 0.40, 0.60), 0.020, 0.003)
    for tag, x, s in (("front_left", 1.35, -1.0), ("front_right", 1.35, 1.0), ("rear_left", 6.30, -1.0), ("rear_right", 6.30, 1.0)):
        b.tube(f"brakes.{tag}_axle_hose", f"Axle brake hose, {tag.replace('_', ' ')}", "brakes", RB, (x, s * 0.60, 0.60), (x - 0.15, s * 0.45, 0.70), 0.012, 0.002)
    for tag, x, yw in wheel_positions:
        s = 1.0 if yw > 0 else -1.0
        b.rod(f"brakes.{tag}_slack_adjuster", f"Slack adjuster, {tag.replace('_', ' ')}", "brakes", ST,
              (x - 0.25, s * (abs(yw) - 0.05), 0.62), (x - 0.10, s * (abs(yw) - 0.05), 0.62), 0.040)
    # Cabin.
    for side, s in (("left", -1.0), ("right", 1.0)):
        y = s * 0.48
        b.box(f"cabin.seat_base_{side}", f"Seat base, {side}", "cabin", FO, (0.52, 0.50, 0.20), (1.95, y, 1.11))
        b.box(f"cabin.seat_cushion_{side}", f"Seat cushion, {side}", "cabin", FO, (0.52, 0.50, 0.14), (1.95, y, 1.28))
        b.box(f"cabin.seat_backrest_{side}", f"Seat backrest, {side}", "cabin", FO, (0.15, 0.50, 0.62), (1.72, y, 1.67), rotation=(0, -10, 0))
        b.box(f"cabin.headrest_{side}", f"Headrest, {side}", "cabin", FO, (0.12, 0.28, 0.22), (1.68, y, 2.08))
        b.box(f"cabin.armrest_inner_{side}", f"Seat armrest inner, {side}", "cabin", FO, (0.38, 0.07, 0.08), (1.95, y - s * 0.32, 1.47))
        b.box(f"cabin.armrest_outer_{side}", f"Seat armrest outer, {side}", "cabin", FO, (0.38, 0.07, 0.08), (1.95, y + s * 0.32, 1.47))
        b.box(f"cabin.seat_belt_{side}", f"Seat belt, {side}", "cabin", RB, (0.03, 0.08, 0.75), (1.85, y, 1.70))
        b.tube(f"cabin.grab_handle_{side}", f"Interior grab handle, {side}", "cabin", AL, (1.50, s * 1.02, 2.45), (1.90, s * 1.02, 2.45), 0.022, 0.003)
        b.box(f"cabin.door_armrest_{side}", f"Cab door armrest, {side}", "cabin", FO, (0.40, 0.06, 0.06), (1.30, s * 1.10, 1.60))
        b.box(f"cabin.floor_mat_{side}", f"Cab floor mat, {side}", "cabin", RB, (0.45, 0.55, 0.010), (1.75, y, 1.008))
        b.box(f"cabin.air_vent_{side}", f"Cab air vent, {side}", "cabin", CF, (0.04, 0.18, 0.06), (1.31, y, 1.60))
    b.box("cabin.sleeper_base", "Sleeper bunk base", "cabin", FO, (0.65, 1.70, 0.08), (2.35, 0, 1.07))
    b.box("cabin.sleeper_mattress", "Sleeper bunk mattress", "cabin", FO, (0.65, 1.65, 0.14), (2.35, 0, 1.18))
    b.box("cabin.dashboard", "Dashboard", "cabin", CF, (0.30, 1.90, 0.20), (1.15, 0, 1.55))
    b.box("cabin.instrument_cluster", "Instrument cluster", "cabin", CF, (0.12, 0.50, 0.22), (1.42, 0.35, 1.62))
    b.box("cabin.center_console", "Center console", "cabin", CF, (0.50, 0.25, 0.25), (1.85, 0, 1.40))
    b.box("cabin.glovebox", "Glovebox door", "cabin", CF, (0.03, 0.35, 0.16), (1.30, -0.55, 1.45))
    b.box("cabin.dome_light", "Cab dome light", "cabin", GL, (0.08, 0.25, 0.03), (1.80, 0, 2.70))
    # Lighting.
    b.box("lighting.headlight_left", "Headlight, left", "lighting", GL, (0.025, 0.30, 0.16), (0.285, -0.82, 1.08))
    b.box("lighting.headlight_right", "Headlight, right", "lighting", GL, (0.025, 0.30, 0.16), (0.285, 0.82, 1.08))
    b.box("lighting.turn_signal_left", "Front turn signal, left", "lighting", GL, (0.025, 0.16, 0.08), (0.285, -0.58, 0.98))
    b.box("lighting.turn_signal_right", "Front turn signal, right", "lighting", GL, (0.025, 0.16, 0.08), (0.285, 0.58, 0.98))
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
    return finish_builder(b, "chassis.mounting_plate", "chassis", (4.19, -0.04, 0.82), "TRK-PLT-001")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    vehicles = [("bicycle", build_bicycle), ("car", build_car), ("truck", build_truck)]
    ok = True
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
            "plate_component": summary["plate_component"],
        }
        print(json.dumps(report, sort_keys=True))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
