#!/usr/bin/env python3
"""Generate the Boeing 757-200 and Airbus A380-800 assembly specs.

The packs are preliminary, public-data concept geometry for the loop engine's
multi-part assembly layer. They are not OEM drawings, not airworthy, and have
no certification value. Run with the standard library only:

    python3 examples/vehicles/generate_airliners.py

The script writes deterministic JSON plus a self-check report. It validates the
contract rules in docs/ASSEMBLY_CONTRACTS.md, computes analytic volume, mass,
instance counts, and bounds, and fails if the geometry misses the target
envelope by more than 0.5 percent on any axis.
"""
from __future__ import annotations

import copy
import json
import math
import re
from pathlib import Path
from typing import Any, Iterable

from detail_placement import (
    add_detail_box, add_detail_line, build_fastener_schedule, validate_fastener_schedule,
    write_fastener_schedule,
)

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "schemas" / "examples" / "assemblies"
SCHEDULE_PATH = ROOT / "examples" / "vehicles" / "air_fastener_schedules.json"

SCHEMA = "loop.assembly-spec.v1"
K_AIRFOIL = 0.6808833333333333  # NACA 4-digit 00xx with closed trailing edge.

MATERIALS: dict[str, dict[str, float]] = {
    "steel_1018_nominal": {"density_kg_m3": 7850.0, "e_pa": 205.0e9, "poisson": 0.29, "yield_pa": 370.0e6},
    "aluminum_6061_t6": {"density_kg_m3": 2700.0, "e_pa": 68.9e9, "poisson": 0.33, "yield_pa": 276.0e6},
    "aviation_aluminum_2024_t3": {"density_kg_m3": 2780.0, "e_pa": 73.1e9, "poisson": 0.33, "yield_pa": 345.0e6},
    "aviation_aluminum_7075_t6": {"density_kg_m3": 2810.0, "e_pa": 71.7e9, "poisson": 0.33, "yield_pa": 503.0e6},
    "titanium_ti6al4v": {"density_kg_m3": 4430.0, "e_pa": 113.8e9, "poisson": 0.342, "yield_pa": 880.0e6},
    "carbon_fiber_epoxy": {"density_kg_m3": 1600.0, "e_pa": 70.0e9, "poisson": 0.30, "yield_pa": 600.0e6},
    "glass_laminated": {"density_kg_m3": 2500.0, "e_pa": 70.0e9, "poisson": 0.22, "yield_pa": 70.0e6},
    "rubber_tire": {"density_kg_m3": 1100.0, "e_pa": 0.01e9, "poisson": 0.49, "yield_pa": 15.0e6},
    "seat_foam": {"density_kg_m3": 60.0, "e_pa": 0.005e9, "poisson": 0.30, "yield_pa": 0.2e6},
    "copper_wire": {"density_kg_m3": 8960.0, "e_pa": 110.0e9, "poisson": 0.34, "yield_pa": 200.0e6},
    "lithium_ion_cell": {"density_kg_m3": 2400.0, "e_pa": 10.0e9, "poisson": 0.30, "yield_pa": 100.0e6},
}

ALLOWED_KINDS = {"box", "plate", "tube", "rod", "wheel", "wing", "fuselage", "nacelle"}
REQUIRED_SUBSYSTEMS = {
    "airliner": {"fuselage", "wing", "empennage", "propulsion", "landing_gear", "cabin", "systems", "payload"}
}
CLASS_LIMITS = {"airliner": {"length": (20.0, 90.0), "width": (20.0, 90.0), "height": (8.0, 30.0), "min_instances": 150}}
TOP_KEYS = {"schema", "assembly_id", "vehicle_class", "designation", "description", "envelope_m", "mass_budget_kg", "components", "joints"}
COMPONENT_KEYS = {"id", "name", "part_number", "subsystem", "kind", "material_id", "parameters", "position_m", "rotation_deg", "pattern"}
COMPONENT_KEYS_ALLOWED = COMPONENT_KEYS | {"parent"}
JOINT_KEYS_REQUIRED = {"id", "type", "component_id"}
JOINT_KEYS_ALLOWED = JOINT_KEYS_REQUIRED | {"component_index", "parent_id", "parent_index", "axis", "lower_limit", "upper_limit"}
JOINT_TYPES = ("fixed", "revolute", "prismatic", "spherical", "cylindrical")
JOINT_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,63}$")
TWO_PI = 2.0 * math.pi
MIN_HIERARCHY_DEPTH = 3
PLATE_BRACKET_PARAMS = {
    "length_m": 0.12,
    "width_m": 0.08,
    "thickness_m": 0.012,
    "corner_radius_m": 0.006,
    "hole_diameter_m": 0.008,
    "hole_inset_m": 0.014,
    "hole_count": 4,
}
ID_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,95}$")
SUBSYSTEM_RE = re.compile(r"^[a-z][a-z0-9_]{1,31}$")
PART_RE = re.compile(r"^[A-Z0-9][A-Z0-9_-]{1,63}$")
ENVELOPE_EDGE_TOL_M = 0.003
SCALE_TOL_FRACTION = 0.005


def _finite(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _vec3(value: Any, label: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{label} must be a 3-vector")
    return tuple(_finite(item, f"{label}[{i}]") for i, item in enumerate(value))  # type: ignore[return-value]


def _dist(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def _rotate(p: tuple[float, float, float], rot_deg: tuple[float, float, float]) -> tuple[float, float, float]:
    """R = Rz(rz) * Ry(ry) * Rx(rx), angles in degrees."""
    rx, ry, rz = (math.radians(angle) for angle in rot_deg)
    x, y, z = p
    cx, sx = math.cos(rx), math.sin(rx)
    y1 = y * cx - z * sx
    z1 = y * sx + z * cx
    x = x
    cy, sy = math.cos(ry), math.sin(ry)
    x2 = x * cy + z1 * sy
    z2 = -x * sy + z1 * cy
    y2 = y1
    cz, sz = math.cos(rz), math.sin(rz)
    x3 = x2 * cz - y2 * sz
    y3 = x2 * sz + y2 * cz
    return x3, y3, z2


def validate_parameters(kind: str, p: dict[str, Any]) -> None:
    if kind not in ALLOWED_KINDS:
        raise ValueError(f"unknown kind {kind!r}")
    if kind == "box":
        if set(p) != {"size_m"}:
            raise ValueError("box keys must be exactly {'size_m'}")
        size = _vec3(p["size_m"], "box.size_m")
        if any(v <= 0.0 or v > 100.0 for v in size):
            raise ValueError("box.size_m entries must be in (0, 100]")
        return
    if kind == "plate":
        keys = {"length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m", "hole_count"}
        if set(p) != keys:
            raise ValueError("plate keys do not match the contract")
        L, W, T, R, D, E = (_finite(p[k], k) for k in ("length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m"))
        if isinstance(p["hole_count"], bool) or p["hole_count"] != 4:
            raise ValueError("plate.hole_count must be exactly 4")
        if min(L, W, T, D) <= 0.0 or R < 0.0 or R > min(L, W) / 2.0 + 1e-12:
            raise ValueError("plate dimensions are invalid")
        if E <= D / 2.0 or L - 2 * E <= D or W - 2 * E <= D:
            raise ValueError("plate holes are invalid")
        if min(E - D / 2.0, L - 2 * E - D, W - 2 * E - D, E - D / 2.0 - R) < 0.001 - 1e-9:
            raise ValueError("plate minimum wall is invalid")
        return
    if kind in ("tube", "rod"):
        required = {"start_m", "end_m", "outer_diameter_m", "wall_thickness_m"} if kind == "tube" else {"start_m", "end_m", "diameter_m"}
        if set(p) != required:
            raise ValueError(f"{kind} parameters do not match the contract")
        a = _vec3(p["start_m"], f"{kind}.start_m")
        b = _vec3(p["end_m"], f"{kind}.end_m")
        length = _dist(a, b)
        if length <= 0.0 or length > 100.0:
            raise ValueError(f"{kind} length must be in (0, 100]")
        if kind == "tube":
            od = _finite(p["outer_diameter_m"], "outer_diameter_m")
            wall = _finite(p["wall_thickness_m"], "wall_thickness_m")
            if od <= 0.0 or od > 100.0 or wall < 0.0005 or od <= 2 * wall:
                raise ValueError("tube wall or diameter is invalid")
        else:
            od = _finite(p["diameter_m"], "diameter_m")
            if od <= 0.0 or od > 100.0:
                raise ValueError("rod diameter is invalid")
        return
    if kind == "wheel":
        keys = {"outer_diameter_m", "width_m", "rim_diameter_m", "tire_thickness_m", "rim_width_m", "rim_inner_diameter_m",
                "hub_diameter_m", "hub_width_m", "spoke_count", "spoke_width_m", "spoke_depth_m"}
        if set(p) != keys:
            raise ValueError("wheel keys do not match the contract")
        D = _finite(p["outer_diameter_m"], "outer_diameter_m")
        W = _finite(p["width_m"], "width_m")
        Dr = _finite(p["rim_diameter_m"], "rim_diameter_m")
        t = _finite(p["tire_thickness_m"], "tire_thickness_m")
        rim_w = _finite(p["rim_width_m"], "rim_width_m")
        ri = _finite(p["rim_inner_diameter_m"], "rim_inner_diameter_m")
        rh = _finite(p["hub_diameter_m"], "hub_diameter_m")
        hub_w = _finite(p["hub_width_m"], "hub_width_m")
        sc = p["spoke_count"]
        sw = _finite(p["spoke_width_m"], "spoke_width_m")
        sd = _finite(p["spoke_depth_m"], "spoke_depth_m")
        if not (D > Dr > ri > rh > 0.0) or W <= 0.0:
            raise ValueError("wheel diameters/width are invalid")
        if t <= 0.0 or t > 0.8 * min((D - Dr) / 4.0, W / 2.0) + 1e-12:
            raise ValueError("wheel tire thickness is invalid")
        if not (0.0 < rim_w <= W and 0.0 < hub_w <= rim_w and 0.0 < sd <= hub_w):
            raise ValueError("wheel widths are invalid")
        if isinstance(sc, bool) or not isinstance(sc, int) or not (0 <= sc <= 60):
            raise ValueError("wheel spoke_count must be an integer in [0, 60]")
        if sw <= 0.0 or (ri - rh) / 2.0 < max(sw, 0.002) - 1e-12:
            raise ValueError("wheel spoke width is invalid")
        if sc > 0:
            if sc < 3:
                raise ValueError("wheel spoke_count must be zero or at least 3")
            if 2.0 * math.pi * ((ri + rh) / 4.0) / sc < 1.1 * sw - 1e-12:
                raise ValueError("wheel spokes overlap or are too wide")
        return
    if kind == "wing":
        keys = {"root_chord_m", "tip_chord_m", "semi_span_m", "thickness_ratio", "sweep_deg", "dihedral_deg", "side", "skin_thickness_m"}
        if set(p) != keys:
            raise ValueError("wing keys do not match the contract")
        cr = _finite(p["root_chord_m"], "root_chord_m")
        ct = _finite(p["tip_chord_m"], "tip_chord_m")
        span = _finite(p["semi_span_m"], "semi_span_m")
        tr = _finite(p["thickness_ratio"], "thickness_ratio")
        sweep = _finite(p["sweep_deg"], "sweep_deg")
        dih = _finite(p["dihedral_deg"], "dihedral_deg")
        side = p["side"]
        skin = _finite(p["skin_thickness_m"], "skin_thickness_m")
        if isinstance(side, bool) or side not in (-1, 1):
            raise ValueError("wing.side must be -1 or 1")
        if not (0.0 < cr <= 100.0 and 0.0 < ct <= 100.0 and 0.0 < span <= 100.0):
            raise ValueError("wing dimensions are invalid")
        if not (-15.0 <= sweep <= 75.0 and -15.0 <= dih <= 15.0):
            raise ValueError("wing sweep or dihedral is out of range")
        if not (0.03 <= tr <= 0.30) or skin < 0.0005:
            raise ValueError("wing thickness ratio or skin is invalid")
        if 2.0 * skin / tr > 0.8 * min(cr, ct) + 1e-12:
            raise ValueError("wing skin is too thick for the chord")
        return
    if kind == "fuselage":
        keys = {"length_m", "start_width_m", "start_height_m", "end_width_m", "end_height_m", "wall_thickness_m"}
        if set(p) != keys:
            raise ValueError("fuselage keys do not match the contract")
        vals = {k: _finite(p[k], k) for k in keys}
        if any(v <= 0.0 for v in vals.values()) or vals["length_m"] > 100.0:
            raise ValueError("fuselage dimensions are invalid")
        wall = vals["wall_thickness_m"]
        if wall < 0.0005:
            raise ValueError("fuselage wall must be at least 0.0005 m")
        for key in ("start_width_m", "start_height_m", "end_width_m", "end_height_m"):
            if vals[key] <= 2.0 * wall + 0.002:
                raise ValueError("fuselage section is too small for the wall")
        return
    if kind == "nacelle":
        keys = {"length_m", "inlet_diameter_m", "outlet_diameter_m", "wall_thickness_m"}
        if set(p) != keys:
            raise ValueError("nacelle keys do not match the contract")
        vals = {k: _finite(p[k], k) for k in keys}
        if any(v <= 0.0 for v in vals.values()) or vals["length_m"] > 100.0:
            raise ValueError("nacelle dimensions are invalid")
        wall = vals["wall_thickness_m"]
        if wall < 0.0005:
            raise ValueError("nacelle wall must be at least 0.0005 m")
        if min(vals["inlet_diameter_m"], vals["outlet_diameter_m"]) <= 2.0 * wall + 0.002:
            raise ValueError("nacelle diameter is too small for the wall")
        return


def unit_volume(kind: str, p: dict[str, Any]) -> float:
    validate_parameters(kind, p)
    if kind == "box":
        x, y, z = _vec3(p["size_m"], "size_m")
        return x * y * z
    if kind == "plate":
        L, W, T = (_finite(p[k], k) for k in ("length_m", "width_m", "thickness_m"))
        R, D, E = (_finite(p[k], k) for k in ("corner_radius_m", "hole_diameter_m", "hole_inset_m"))
        return (L * W - (4.0 - math.pi) * R * R - 4.0 * math.pi * (D / 2.0) ** 2) * T
    if kind in ("tube", "rod"):
        length = _dist(_vec3(p["start_m"], "start_m"), _vec3(p["end_m"], "end_m"))
        if kind == "tube":
            ro = _finite(p["outer_diameter_m"], "outer_diameter_m") / 2.0
            wall = _finite(p["wall_thickness_m"], "wall_thickness_m")
            return math.pi * (ro * ro - (ro - wall) ** 2) * length
        radius = _finite(p["diameter_m"], "diameter_m") / 2.0
        return math.pi * radius * radius * length
    if kind == "wheel":
        D = _finite(p["outer_diameter_m"], "outer_diameter_m")
        W = _finite(p["width_m"], "width_m")
        Dr = _finite(p["rim_diameter_m"], "rim_diameter_m")
        t = _finite(p["tire_thickness_m"], "tire_thickness_m")
        rim_w = _finite(p["rim_width_m"], "rim_width_m")
        ri = _finite(p["rim_inner_diameter_m"], "rim_inner_diameter_m")
        rh = _finite(p["hub_diameter_m"], "hub_diameter_m")
        hub_w = _finite(p["hub_width_m"], "hub_width_m")
        sw = _finite(p["spoke_width_m"], "spoke_width_m")
        sd = _finite(p["spoke_depth_m"], "spoke_depth_m")
        sc = int(p["spoke_count"])
        rm = (D + Dr) / 4.0
        a = (D - Dr) / 4.0
        b = W / 2.0
        tire = 2.0 * math.pi**2 * rm * (a * b - (a - t) * (b - t))
        rim = math.pi * ((Dr / 2.0) ** 2 - (ri / 2.0) ** 2) * rim_w
        hub = math.pi * (rh / 2.0) ** 2 * hub_w
        spokes = sc * (ri - rh) / 2.0 * sw * sd
        return tire + rim + hub + spokes
    if kind == "wing":
        cr = _finite(p["root_chord_m"], "root_chord_m")
        ct = _finite(p["tip_chord_m"], "tip_chord_m")
        span = _finite(p["semi_span_m"], "semi_span_m")
        tr = _finite(p["thickness_ratio"], "thickness_ratio")
        skin = _finite(p["skin_thickness_m"], "skin_thickness_m")
        d = 2.0 * skin / tr
        f = lambda a, b: a * a + a * b + b * b  # noqa: E731
        return K_AIRFOIL * tr * span * (f(cr, ct) - f(cr - d, ct - d)) / 3.0
    if kind == "fuselage":
        L = _finite(p["length_m"], "length_m")
        w0, h0, w1, h1 = (_finite(p[k], k) for k in ("start_width_m", "start_height_m", "end_width_m", "end_height_m"))
        t = _finite(p["wall_thickness_m"], "wall_thickness_m")
        g = lambda a, b, c, d: 2 * a * b + a * d + c * b + 2 * c * d  # noqa: E731
        return math.pi * L / 24.0 * (g(w0, h0, w1, h1) - g(w0 - 2 * t, h0 - 2 * t, w1 - 2 * t, h1 - 2 * t))
    if kind == "nacelle":
        L = _finite(p["length_m"], "length_m")
        d0 = _finite(p["inlet_diameter_m"], "inlet_diameter_m")
        d1 = _finite(p["outlet_diameter_m"], "outlet_diameter_m")
        t = _finite(p["wall_thickness_m"], "wall_thickness_m")
        return math.pi * L / 12.0 * (d0 * d0 + d0 * d1 + d1 * d1 - ((d0 - 2 * t) ** 2 + (d0 - 2 * t) * (d1 - 2 * t) + (d1 - 2 * t) ** 2))
    raise AssertionError(kind)


def _local_bounds(comp: dict[str, Any]) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Local AABB before rotation/translation for non-line kinds."""
    kind = comp["kind"]
    p = comp["parameters"]
    if kind == "box":
        sx, sy, sz = _vec3(p["size_m"], "size_m")
        return (-sx / 2.0, -sy / 2.0, -sz / 2.0), (sx / 2.0, sy / 2.0, sz / 2.0)
    if kind == "plate":
        return (0.0, 0.0, 0.0), (float(p["length_m"]), float(p["width_m"]), float(p["thickness_m"]))
    if kind == "wheel":
        d = float(p["outer_diameter_m"]) / 2.0
        w = float(p["width_m"]) / 2.0
        return (-d, -w, -d), (d, w, d)
    if kind == "wing":
        cr = float(p["root_chord_m"])
        ct = float(p["tip_chord_m"])
        span = float(p["semi_span_m"])
        tr = float(p["thickness_ratio"])
        sweep = math.radians(float(p["sweep_deg"]))
        dih = math.radians(float(p["dihedral_deg"]))
        side = int(p["side"])
        tip_le_x = math.tan(sweep) * span
        xmin = min(0.0, tip_le_x)
        xmax = max(cr, tip_le_x + ct)
        ymin, ymax = sorted((0.0, side * span))
        z_root = 0.5 * tr * cr
        z_tip = math.tan(dih) * span
        zmin = min(-z_root, z_tip - 0.5 * tr * ct)
        zmax = max(z_root, z_tip + 0.5 * tr * ct)
        return (xmin, ymin, zmin), (xmax, ymax, zmax)
    if kind == "fuselage":
        L = float(p["length_m"])
        w = max(float(p["start_width_m"]), float(p["end_width_m"])) / 2.0
        h = max(float(p["start_height_m"]), float(p["end_height_m"])) / 2.0
        return (0.0, -w, -h), (L, w, h)
    if kind == "nacelle":
        L = float(p["length_m"])
        d = max(float(p["inlet_diameter_m"]), float(p["outlet_diameter_m"])) / 2.0
        return (0.0, -d, -d), (L, d, d)
    raise ValueError(f"no AABB for kind {kind!r}")


def component_bounds(comp: dict[str, Any]) -> list[float]:
    """Conservative AABB [xmin, xmax, ymin, ymax, zmin, zmax] in assembly metres."""
    kind = comp["kind"]
    p = comp["parameters"]
    pos = tuple(comp["position_m"])
    rot = tuple(comp["rotation_deg"])
    pattern = comp["pattern"]
    count = int(pattern["count"])
    offset = tuple(pattern["offset_m"])
    xmin = ymin = zmin = math.inf
    xmax = ymax = zmax = -math.inf
    for index in range(count):
        shift = tuple(index * offset[i] for i in range(3))
        if kind in ("tube", "rod"):
            radius = (float(p["outer_diameter_m"]) / 2.0) if kind == "tube" else (float(p["diameter_m"]) / 2.0)
            for key in ("start_m", "end_m"):
                point = tuple(float(p[key][i]) + shift[i] for i in range(3))
                xmin, xmax = min(xmin, point[0] - radius), max(xmax, point[0] + radius)
                ymin, ymax = min(ymin, point[1] - radius), max(ymax, point[1] + radius)
                zmin, zmax = min(zmin, point[2] - radius), max(zmax, point[2] + radius)
            continue
        (lx0, ly0, lz0), (lx1, ly1, lz1) = _local_bounds(comp)
        for lx in (lx0, lx1):
            for ly in (ly0, ly1):
                for lz in (lz0, lz1):
                    rx, ry, rz = _rotate((lx, ly, lz), rot)
                    wx, wy, wz = rx + pos[0] + shift[0], ry + pos[1] + shift[1], rz + pos[2] + shift[2]
                    xmin, xmax = min(xmin, wx), max(xmax, wx)
                    ymin, ymax = min(ymin, wy), max(ymax, wy)
                    zmin, zmax = min(zmin, wz), max(zmax, wz)
    return [xmin, xmax, ymin, ymax, zmin, zmax]


class AssemblyBuilder:
    def __init__(self, prefix: str, assembly_id: str, designation: str, description: str,
                 envelope: tuple[float, float, float], mass_budget_kg: float) -> None:
        self.prefix = prefix
        self.assembly_id = assembly_id
        self.designation = designation
        self.description = description
        self.envelope = envelope
        self.mass_budget_kg = mass_budget_kg
        self.components: list[dict[str, Any]] = []
        self.joints: list[dict[str, Any]] = []
        self.ids: set[str] = set()
        self.part_numbers: set[str] = set()
        self.counters: dict[str, int] = {}

    def add(self, cid: str, name: str, subsystem: str, kind: str, material_id: str, parameters: dict[str, Any],
            position: Iterable[float] = (0.0, 0.0, 0.0), rotation: Iterable[float] = (0.0, 0.0, 0.0),
            count: int = 1, offset: Iterable[float] = (0.0, 0.0, 0.0),
            part_number: str | None = None) -> None:
        if not ID_RE.match(cid) or cid in self.ids:
            raise ValueError(f"duplicate or invalid component id {cid!r}")
        if not SUBSYSTEM_RE.match(subsystem) or subsystem not in REQUIRED_SUBSYSTEMS["airliner"]:
            raise ValueError(f"invalid airliner subsystem {subsystem!r} on {cid}")
        if not name or len(name) > 120 or any(ord(ch) < 32 for ch in name):
            raise ValueError(f"invalid component name on {cid}")
        if kind not in ALLOWED_KINDS or material_id not in MATERIALS:
            raise ValueError(f"invalid kind/material on {cid}")
        if isinstance(count, bool) or not isinstance(count, int) or not (1 <= count <= 200):
            raise ValueError(f"invalid pattern count on {cid}")
        pos = tuple(float(v) for v in position)
        rot = tuple(float(v) for v in rotation)
        off = tuple(float(v) for v in offset)
        if len(pos) != 3 or len(rot) != 3 or len(off) != 3:
            raise ValueError(f"vectors must be 3D on {cid}")
        if any(not math.isfinite(v) for v in (*pos, *rot, *off)):
            raise ValueError(f"non-finite transform on {cid}")
        if count > 1:
            norm = math.sqrt(sum(v * v for v in off))
            if not (1e-6 <= norm <= 100.0):
                raise ValueError(f"pattern offset norm invalid on {cid}")
        if off != (0.0, 0.0, 0.0) and count == 1:
            raise ValueError(f"pattern offset must be zero when count is 1 on {cid}")
        if kind in ("tube", "rod"):
            if pos != (0.0, 0.0, 0.0) or rot != (0.0, 0.0, 0.0):
                raise ValueError(f"{kind} {cid} must have zero position and rotation")
        validate_parameters(kind, parameters)
        self.counters[subsystem] = self.counters.get(subsystem, 0) + 1
        if part_number is None:
            part_number = f"{self.prefix}-{subsystem[:3].upper()}-{self.counters[subsystem]:04d}"
        if not PART_RE.match(part_number) or part_number in self.part_numbers:
            raise ValueError(f"duplicate or invalid part number {part_number!r} on {cid}")
        self.part_numbers.add(part_number)
        self.ids.add(cid)
        self.components.append({
            "id": cid,
            "name": name,
            "part_number": part_number,
            "subsystem": subsystem,
            "kind": kind,
            "material_id": material_id,
            "parameters": parameters,
            "position_m": list(pos),
            "rotation_deg": list(rot),
            "pattern": {"count": count, "offset_m": list(off)},
        })

    def box(self, cid: str, name: str, subsystem: str, material_id: str, size: Iterable[float],
            position: Iterable[float], *, rotation: Iterable[float] = (0.0, 0.0, 0.0),
            count: int = 1, offset: Iterable[float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "box", material_id, {"size_m": [float(v) for v in size]}, position, rotation, count, offset)

    def tube(self, cid: str, name: str, subsystem: str, material_id: str, start: Iterable[float], end: Iterable[float],
             outer_diameter_m: float, wall_thickness_m: float, *, count: int = 1, offset: Iterable[float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "tube", material_id,
                 {"start_m": [float(v) for v in start], "end_m": [float(v) for v in end],
                  "outer_diameter_m": float(outer_diameter_m), "wall_thickness_m": float(wall_thickness_m)},
                 count=count, offset=offset)

    def rod(self, cid: str, name: str, subsystem: str, material_id: str, start: Iterable[float], end: Iterable[float],
            diameter_m: float, *, count: int = 1, offset: Iterable[float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "rod", material_id,
                 {"start_m": [float(v) for v in start], "end_m": [float(v) for v in end], "diameter_m": float(diameter_m)},
                 count=count, offset=offset)

    def wheel(self, cid: str, name: str, subsystem: str, params: dict[str, Any], position: Iterable[float],
              *, count: int = 1, offset: Iterable[float] = (0.0, 0.0, 0.0), material_id: str = "rubber_tire") -> None:
        self.add(cid, name, subsystem, "wheel", material_id, params, position, count=count, offset=offset)

    def wing(self, cid: str, name: str, subsystem: str, material_id: str, params: dict[str, Any],
             position: Iterable[float], *, rotation: Iterable[float] = (0.0, 0.0, 0.0)) -> None:
        self.add(cid, name, subsystem, "wing", material_id, params, position, rotation)

    def fuselage(self, cid: str, name: str, subsystem: str, material_id: str, params: dict[str, Any],
                 position: Iterable[float]) -> None:
        self.add(cid, name, subsystem, "fuselage", material_id, params, position)

    def nacelle(self, cid: str, name: str, subsystem: str, material_id: str, params: dict[str, Any],
                position: Iterable[float]) -> None:
        self.add(cid, name, subsystem, "nacelle", material_id, params, position)

    def joint(self, jid: str, joint_type: str, component_id: str, *, component_index: int = 0,
              parent_id: str | None = None, parent_index: int | None = None,
              axis: Iterable[float] | None = None, lower_limit: float | None = None,
              upper_limit: float | None = None) -> None:
        if joint_type not in JOINT_TYPES:
            raise ValueError(f"invalid joint type {joint_type!r} on {jid}")
        entry: dict[str, Any] = {
            "id": jid,
            "type": joint_type,
            "component_id": component_id,
            "component_index": int(component_index),
        }
        if parent_id is not None:
            entry["parent_id"] = parent_id
            if parent_index is not None:
                entry["parent_index"] = int(parent_index)
        if axis is not None:
            entry["axis"] = [float(v) for v in axis]
        if lower_limit is not None:
            entry["lower_limit"] = float(lower_limit)
        if upper_limit is not None:
            entry["upper_limit"] = float(upper_limit)
        self.joints.append(entry)

    def assign_hierarchy(self) -> None:
        """Build a deterministic multi-level hierarchy inside each subsystem.

        One component per subsystem is the root; all other components form an
        acyclic same-subsystem parent tree at least three links deep.  Detail
        fasteners are attached below the assembly or subassembly they represent.
        """
        comps = self.components
        by_id = {component["id"]: component for component in comps}
        for component in comps:
            component.pop("parent", None)
        roots: dict[str, str] = {}
        for component in comps:
            roots.setdefault(component["subsystem"], component["id"])

        def has(cid: str | None) -> bool:
            return isinstance(cid, str) and cid in by_id

        def set_parent(cid: str, parent: str | None) -> None:
            if cid not in by_id or not has(parent) or cid == parent:
                return
            if by_id[cid]["subsystem"] != by_id[parent]["subsystem"]:
                return
            by_id[cid]["parent"] = parent

        def side_of(cid: str) -> str | None:
            if cid.endswith((".r", "_r")) or ".r." in cid or "_r." in cid:
                return "r"
            if cid.endswith((".l", "_l")) or ".l." in cid or "_l." in cid:
                return "l"
            return None

        def members(subsystem: str) -> list[dict[str, Any]]:
            return [component for component in comps if component["subsystem"] == subsystem]

        # Default: every non-root component is a direct child of its subsystem root.
        for component in comps:
            root = roots[component["subsystem"]]
            if component["id"] != root:
                component["parent"] = root

        # Wing: root -> side wing -> spar -> rib -> rivet/bolt.  Flap track
        # fairings hang from the outboard flap.
        if "wing" in roots:
            root = roots["wing"]
            for suffix in ("l", "r"):
                if has(f"wing.{suffix}") and f"wing.{suffix}" != root:
                    set_parent(f"wing.{suffix}", root)
            for component in members("wing"):
                cid = component["id"]
                if cid == root or cid == "wing.r":
                    continue
                suffix = side_of(cid)
                side_root = f"wing.{suffix}" if suffix and has(f"wing.{suffix}") else root
                if "spar_flange" in cid:
                    m = re.match(r"wing\.spar_flange\.(757|a380)\.([lr])\.(s\d)_(?:upper|lower)$", cid)
                    spar = f"wing.spar.{m.group(1)}.{m.group(2)}.{m.group(3)}" if m else None
                    set_parent(cid, spar if spar and has(spar) else side_root)
                elif "rib" in cid:
                    spar = next((cand for cand in (
                        f"wing.spar.757.{suffix}.s0", f"wing.spar.a380.{suffix}.s0"
                    ) if has(cand)), None)
                    set_parent(cid, spar if spar and spar != cid else side_root)
                elif any(token in cid for token in ("rivet", "lockbolt", "bolt")):
                    rib = next((item["id"] for item in members("wing")
                                if "rib" in item["id"] and side_of(item["id"]) == suffix), None)
                    set_parent(cid, rib if rib and rib != cid else side_root)
                elif "flap_fairing" in cid or "flap_track_fairing" in cid:
                    # Track fairings are fixed to the wing torsion box, not to
                    # the moving flap panel.
                    set_parent(cid, side_root)
                elif "flap" in cid or "spar" in cid or "aileron" in cid:
                    set_parent(cid, side_root)
                else:
                    set_parent(cid, side_root)

        # Empennage: root -> stabiliser/fin -> spar/rib -> fastener.
        if "empennage" in roots:
            root = roots["empennage"]
            if has("empennage.hstab.r"):
                set_parent("empennage.hstab.r", root)
            if has("empennage.fin"):
                set_parent("empennage.fin", root)
            for component in members("empennage"):
                cid = component["id"]
                if cid in (root, "empennage.hstab.r", "empennage.fin"):
                    continue
                suffix = side_of(cid)
                stab = "empennage.hstab.r" if suffix == "r" else root
                if "trim_tab" in cid:
                    if "elevator_trim_tab" in cid:
                        parent = f"empennage.elevator.{suffix}" if suffix else "empennage.elevator.r"
                    else:
                        parent = "empennage.rudder"
                    set_parent(cid, parent if has(parent) else root)
                elif "fin" in cid or "rudder" in cid:
                    if any(token in cid for token in ("rivet", "lockbolt", "bolt")):
                        set_parent(cid, "empennage.fin_spar.0" if has("empennage.fin_spar.0") else "empennage.fin")
                    else:
                        set_parent(cid, "empennage.fin")
                elif "elevator" in cid:
                    set_parent(cid, stab)
                elif "hstab" in cid:
                    set_parent(cid, stab)
                elif any(token in cid for token in ("rivet", "lockbolt", "bolt")):
                    rib = f"empennage.hstab_rib_in.{suffix}.0" if suffix else None
                    set_parent(cid, rib if has(rib) else stab)
                else:
                    set_parent(cid, root)

        # Fuselage: root -> barrel(s) -> tail/fairing -> details.
        if "fuselage" in roots:
            root = roots["fuselage"]
            cabin = next((cid for cid in ("fuselage.cabin_forward", "fuselage.cabin") if has(cid)), root)
            tail = "fuselage.tail" if has("fuselage.tail") else cabin
            for component in members("fuselage"):
                cid = component["id"]
                if cid == root:
                    continue
                suffix = side_of(cid)
                if cid in ("fuselage.cabin", "fuselage.cabin_forward"):
                    set_parent(cid, root)
                elif cid.startswith("fuselage.nose."):
                    # Chain adjacent nose station shells so seam contacts are intended parent-child pairs.
                    try:
                        idx = int(cid.rsplit(".", 1)[1])
                    except ValueError:
                        idx = 0
                    prev = "fuselage.nose" if idx <= 1 else f"fuselage.nose.{idx - 1:02d}"
                    set_parent(cid, prev if has(prev) else root)
                elif cid == "fuselage.cabin_aft":
                    set_parent(cid, cabin)
                elif cid == "fuselage.tail":
                    last_prev = "fuselage.tail.08" if has("fuselage.tail.08") else ("fuselage.tail.07" if has("fuselage.tail.07") else cabin)
                    set_parent(cid, last_prev)
                elif cid.startswith("fuselage.tail."):
                    try:
                        idx = int(cid.rsplit(".", 1)[1])
                    except ValueError:
                        idx = 0
                    prev = cabin if idx == 0 else f"fuselage.tail.{idx - 1:02d}"
                    set_parent(cid, prev if has(prev) else cabin)
                elif cid in ("fuselage.belly_fairing", "fuselage.wing_body_fairing"):
                    set_parent(cid, cabin)
                elif cid.startswith(("fuselage.belly_fairing.", "fuselage.wing_body_fairing.")):
                    try:
                        idx = int(cid.rsplit(".", 1)[1])
                    except ValueError:
                        idx = 0
                    base = cid.rsplit(".", 1)[0]
                    prev = base if idx <= 1 else f"{base}.{idx - 1:02d}"
                    set_parent(cid, prev if has(prev) else cabin)
                elif cid in ("fuselage.dorsal_fairing", "fuselage.dorsal_fin_fairing"):
                    set_parent(cid, tail)
                elif "window_plug" in cid or "window_lockbolt" in cid:
                    if "upper_deck" in cid:
                        parent = f"fuselage.upper_deck_window.{suffix}"
                    elif "main_deck" in cid:
                        parent = f"fuselage.main_deck_window.{suffix}"
                    else:
                        parent = f"fuselage.cabin_window.{suffix}"
                    set_parent(cid, parent if has(parent) else cabin)
                elif "hinge_pin" in cid:
                    # Hinge pins are fixed to the fuselage frame; the door
                    # translates outward from them rather than carrying them.
                    set_parent(cid, cabin)
                elif "window" in cid and "cockpit" not in cid and "windshield" not in cid:
                    set_parent(cid, cabin)
                elif cid == "fuselage.door_1l":
                    set_parent(cid, "fuselage.passenger_door.l" if has("fuselage.passenger_door.l") else root)
                elif "stringer" in cid:
                    set_parent(cid, cabin)
                elif "nav_light" in cid:
                    set_parent(cid, cabin)
                elif "tail_light" in cid:
                    set_parent(cid, tail)
                elif "beacon" in cid:
                    set_parent(cid, cabin)
                elif any(token in cid for token in ("pitot", "static_port", "aoa_vane")):
                    nose = "fuselage.nose" if has("fuselage.nose") else root
                    set_parent(cid, nose)
                elif "crew_rest_door" in cid:
                    set_parent(cid, cabin)
                elif any(token in cid for token in ("passenger_door", "main_deck_door", "upper_deck_door", "cockpit", "windshield")):
                    set_parent(cid, root)
                else:
                    set_parent(cid, root)

        # Landing gear: root -> strut -> wheel/bogie/brace -> axle/torque link.
        if "landing_gear" in roots:
            root = roots["landing_gear"]
            for component in members("landing_gear"):
                cid = component["id"]
                if cid == root:
                    continue
                suffix = side_of(cid)
                if "nose" in cid:
                    if cid == "landing_gear.nose_strut":
                        set_parent(cid, root)
                    elif cid in ("landing_gear.nose_axle", "landing_gear.nose_torque_link", "landing_gear.nose_drag_brace",
                                 "landing_gear.nose_shimmy_damper", "landing_gear.nose_steering_actuator"):
                        set_parent(cid, "landing_gear.nose_strut" if has("landing_gear.nose_strut") else root)
                    elif "door" in cid:
                        # Nose gear doors are fixed to the airframe/gear root, not
                        # carried by the retracting strut or drag brace. Attaching
                        # them to the brace swung the doors into the nose shell.
                        set_parent(cid, root)
                    else:
                        set_parent(cid, root)
                    continue
                if "body_" in cid:
                    strut = f"landing_gear.body_strut.{suffix}"
                    bogie = f"landing_gear.body_bogie.{suffix}"
                    prefix = "body"
                elif "wing_" in cid:
                    strut = f"landing_gear.wing_strut.{suffix}"
                    bogie = f"landing_gear.wing_bogie.{suffix}"
                    prefix = "wing"
                else:
                    strut = f"landing_gear.main_strut.{suffix}"
                    bogie = f"landing_gear.main_bogie.{suffix}"
                    prefix = "main"
                if cid == strut:
                    set_parent(cid, root)
                elif "trunnion" in cid:
                    set_parent(cid, root)
                elif "bogie" in cid:
                    set_parent(cid, strut if has(strut) else root)
                elif "axle" in cid or "torque_link" in cid:
                    set_parent(cid, bogie if has(bogie) else (strut if has(strut) else root))
                elif "brake" in cid:
                    set_parent(cid, bogie if has(bogie) else (strut if has(strut) else root))
                elif any(token in cid for token in ("wheels", "door", "brace")):
                    set_parent(cid, strut if has(strut) else root)
                else:
                    set_parent(cid, strut if has(strut) else root)

        # Propulsion: root nacelle -> other nacelles -> pylon -> mount -> bolt.
        if "propulsion" in roots:
            root = roots["propulsion"]
            nacelles = sorted(
                (cid for cid in by_id if cid.startswith("propulsion.") and cid.endswith(".nacelle")),
                key=lambda cid: (-len(cid), cid),
            )
            groups = [(cid[: -len(".nacelle")], cid) for cid in nacelles]
            for component in members("propulsion"):
                cid = component["id"]
                if cid == root:
                    continue
                group = next((prefix for prefix, _ in groups if cid == f"{prefix}.nacelle" or cid.startswith(f"{prefix}.")), None)
                if group is None:
                    set_parent(cid, root)
                    continue
                nacelle = f"{group}.nacelle"
                if cid == nacelle:
                    set_parent(cid, root)
                    continue
                part = cid[len(group) + 1 :]
                if "mount_bolt" in part or "mount_nut" in part or "pylon_bolt" in part:
                    parent = f"{group}.mount_front" if has(f"{group}.mount_front") else (
                        f"{group}.pylon" if has(f"{group}.pylon") else nacelle)
                elif part.startswith("mount") or "pylon" in part:
                    parent = f"{group}.pylon" if has(f"{group}.pylon") else nacelle
                else:
                    parent = nacelle
                set_parent(cid, parent if has(parent) else root)

        # Payload: root -> floor beam -> containers/barriers -> tie-down detail.
        if "payload" in roots:
            root = roots["payload"]
            beam = "payload.cargo_floor_beam" if has("payload.cargo_floor_beam") else root
            for component in members("payload"):
                cid = component["id"]
                if cid == root:
                    continue
                suffix = side_of(cid)
                if cid == "payload.cargo_door.r":
                    set_parent(cid, root)
                elif "cargo_floor_beam" in cid:
                    set_parent(cid, root)
                elif "container" in cid and "tie_down" not in cid:
                    set_parent(cid, beam)
                elif "barrier" in cid:
                    set_parent(cid, beam)
                elif "container_tie_down" in cid:
                    parent = f"payload.cargo_container_{suffix}"
                    set_parent(cid, parent if has(parent) else beam)
                elif "floor_bolt" in cid or "fastener" in cid:
                    set_parent(cid, beam)
                else:
                    set_parent(cid, root)

        # Cabin: seat column cushions -> backs -> heads; floor -> frame -> bin -> bolt.
        if "cabin" in roots:
            root = roots["cabin"]
            main_beam = next((cid for cid in ("cabin.main_floor_beam", "cabin.floor_beam") if has(cid)), root)
            upper_beam = "cabin.upper_floor_beam" if has("cabin.upper_floor_beam") else main_beam
            for component in members("cabin"):
                cid = component["id"]
                if cid == root:
                    continue
                if cid.startswith("cabin.seat."):
                    parts = cid.split(".")
                    if len(parts) == 5 and parts[3] in ("cushion", "back", "head"):
                        seat_class, part, col = parts[2], parts[3], parts[4]
                        if part == "cushion" and col == "c0":
                            set_parent(cid, root)
                        elif part == "cushion":
                            set_parent(cid, f"cabin.seat.{seat_class}.cushion.c0" if has(f"cabin.seat.{seat_class}.cushion.c0") else root)
                        elif part == "back":
                            set_parent(cid, f"cabin.seat.{seat_class}.cushion.{col}" if has(f"cabin.seat.{seat_class}.cushion.{col}") else root)
                        else:
                            set_parent(cid, f"cabin.seat.{seat_class}.back.{col}" if has(f"cabin.seat.{seat_class}.back.{col}") else root)
                    else:
                        set_parent(cid, root)
                    continue
                suffix = side_of(cid)
                if "main_floor_beam" in cid or cid == "cabin.floor_beam" or "upper_floor_beam" in cid:
                    set_parent(cid, root)
                elif "main_frame" in cid or cid.startswith("cabin.frame."):
                    set_parent(cid, main_beam)
                elif "upper_frame" in cid:
                    set_parent(cid, upper_beam)
                elif "main_overhead_bin" in cid:
                    parent = f"cabin.main_frame.{suffix}"
                    set_parent(cid, parent if has(parent) else main_beam)
                elif "upper_overhead_bin" in cid:
                    parent = f"cabin.upper_frame.{suffix}"
                    set_parent(cid, parent if has(parent) else upper_beam)
                elif "overhead_bin" in cid and "bin_bolt" not in cid:
                    parent = f"cabin.frame.{suffix}"
                    set_parent(cid, parent if has(parent) else main_beam)
                elif "bin_bolt" in cid:
                    if "main" in cid:
                        parent = f"cabin.main_overhead_bin.{suffix}"
                    elif "upper" in cid:
                        parent = f"cabin.upper_overhead_bin.{suffix}"
                    else:
                        parent = f"cabin.overhead_bin.{suffix}"
                    set_parent(cid, parent if has(parent) else main_beam)
                elif cid == "cabin.ceiling":
                    parent = "cabin.overhead_bin.l" if has("cabin.overhead_bin.l") else main_beam
                    set_parent(cid, parent)
                elif "mounting_plate" in cid:
                    set_parent(cid, root)
                else:
                    set_parent(cid, root)

        # Systems: rack chain -> packs -> lines/trays -> wiring/actuators -> clamps.
        if "systems" in roots:
            root = roots["systems"]
            racks = sorted(cid for cid in by_id if cid.startswith("systems.avionics_rack."))
            for index in range(1, len(racks)):
                set_parent(racks[index], racks[index - 1])
            anchor = racks[-1] if racks else root
            pack_l = "systems.air_conditioning_pack_l"
            pack_r = "systems.air_conditioning_pack_r"
            if has(pack_l):
                set_parent(pack_l, anchor)
            if has(pack_r):
                set_parent(pack_r, pack_l if has(pack_l) else anchor)
            for component in members("systems"):
                cid = component["id"]
                if cid == root or cid in racks:
                    continue
                suffix = side_of(cid)
                pack = (pack_r if suffix == "r" else pack_l) if suffix else pack_l
                if not has(pack):
                    pack = anchor
                if cid in (pack_l, pack_r):
                    continue
                if "oxygen_bottle" in cid or "air_conditioning_duct" in cid:
                    set_parent(cid, pack)
                elif "hydraulic_line" in cid:
                    if "_center" in cid:
                        parent = pack_l if has(pack_l) else anchor
                    else:
                        parent = f"systems.hydraulic_line.{suffix}"
                    set_parent(cid, parent if has(parent) else pack)
                elif "clamp_bolt" in cid:
                    parent = f"systems.hydraulic_line.{suffix}"
                    set_parent(cid, parent if has(parent) else pack)
                elif "electrical_tray" in cid:
                    set_parent(cid, pack)
                elif "wiring" in cid:
                    parent = f"systems.electrical_tray.{suffix}"
                    set_parent(cid, parent if has(parent) else pack)
                elif "fuel_tank" in cid:
                    set_parent(cid, pack)
                elif "fuel_line" in cid or "fuel_vent" in cid or "flight_control_actuator" in cid:
                    parent = f"systems.fuel_tank.{suffix}"
                    set_parent(cid, parent if has(parent) else pack)
                elif "lithium_battery" in cid:
                    set_parent(cid, pack)
                elif "electrical_bus" in cid:
                    parent = f"systems.lithium_battery_{suffix}" if suffix and has(f"systems.lithium_battery_{suffix}") else pack
                    set_parent(cid, parent)
                elif "apu" in cid:
                    if cid == "systems.apu":
                        set_parent(cid, anchor)
                    elif "apu_bolt" in cid or "apu_exhaust" in cid:
                        set_parent(cid, "systems.apu" if has("systems.apu") else anchor)
                    else:
                        set_parent(cid, "systems.apu" if has("systems.apu") else anchor)
                elif cid == "systems.weather_radar":
                    set_parent(cid, racks[0] if racks else root)
                elif cid == "systems.ram_air_inlet":
                    set_parent(cid, "systems.apu" if has("systems.apu") else anchor)
                elif cid.startswith("systems.antenna."):
                    index = int(cid.split(".")[-1])
                    parent = f"systems.antenna.{index - 1}" if index > 0 else ("systems.apu" if has("systems.apu") else anchor)
                    set_parent(cid, parent if has(parent) else anchor)
                else:
                    set_parent(cid, pack if has(pack) else anchor)

    def to_spec(self) -> dict[str, Any]:
        self.assign_hierarchy()
        length, width, height = self.envelope
        return {
            "schema": SCHEMA,
            "assembly_id": self.assembly_id,
            "vehicle_class": "airliner",
            "designation": self.designation,
            "description": self.description,
            "envelope_m": {"length": length, "width": width, "height": height},
            "mass_budget_kg": self.mass_budget_kg,
            "components": self.components,
            "joints": self.joints,
        }


# ---------------------------------------------------------------------------
# Shared detail builders
# ---------------------------------------------------------------------------

def add_seat_block(b: AssemblyBuilder, sid: str, x_start: float, y_positions: list[float], rows: int, pitch: float,
                   floor_z: float, seat_width: float, cushion_material: str = "seat_foam") -> None:
    """Add cushion, backrest, and headrest patterns for a block of seat columns."""
    cushion = [0.48, seat_width, 0.12]
    back = [0.11, seat_width, 0.64]
    head = [0.10, seat_width * 0.72, 0.16]
    for index, y in enumerate(y_positions):
        suffix = f"c{index}"
        b.box(f"cabin.seat.{sid}.cushion.{suffix}", f"{sid} seat cushion column {index + 1}", "cabin", cushion_material,
              cushion, [x_start, y, floor_z + 0.06], count=rows, offset=[pitch, 0.0, 0.0])
        b.box(f"cabin.seat.{sid}.back.{suffix}", f"{sid} seat backrest column {index + 1}", "cabin", cushion_material,
              back, [x_start + 0.195, y, floor_z + 0.46], count=rows, offset=[pitch, 0.0, 0.0])
        b.box(f"cabin.seat.{sid}.head.{suffix}", f"{sid} seat headrest column {index + 1}", "cabin", cushion_material,
              head, [x_start + 0.195, y, floor_z + 0.87], count=rows, offset=[pitch, 0.0, 0.0])


def wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg):
    s_rel = abs(y_abs) - root_y
    chord = cr + (ct - cr) * s_rel / span
    x_le = root_x + math.tan(math.radians(sweep_deg)) * s_rel
    z_le = root_z + math.tan(math.radians(dihedral_deg)) * s_rel
    return s_rel, chord, x_le, z_le


def wing_aft_shift(y_abs, root_y, sweep_deg):
    """x shift of a wing point when sweep changes from forward to aft."""
    return 2.0 * math.tan(math.radians(sweep_deg)) * (abs(y_abs) - root_y)


def fuselage_side_mount(hw, hh, zc, z_abs, side, gap, thickness):
    """Place a thin plate tangent to an elliptical fuselage side with a small gap."""
    dz = z_abs - zc
    q = max(1e-6, 1.0 - (dz / hh) ** 2)
    y_abs = hw * math.sqrt(q)
    dydz = -(hw * dz) / (hh * hh * math.sqrt(q))
    nx = side * y_abs / (hw * hw)
    nz = dz / (hh * hh)
    norm = math.hypot(nx, nz)
    nx /= norm
    nz /= norm
    off = gap + thickness / 2.0
    y = side * y_abs + nx * off
    z = z_abs + nz * off
    theta = -side * math.degrees(math.atan(dydz))
    return [y, z], [theta, 0.0, 0.0]


def nose_profile_wh(t: float, tip_w: float, tip_h: float, hw: float, hh: float,
                    exponent: float = 1.35) -> tuple[float, float]:
    """Rounded ogive nose: full width/height at t=1, small radome at t=0."""
    f = 1.0 - (1.0 - t) ** exponent
    return tip_w + (2.0 * hw - tip_w) * f, tip_h + (2.0 * hh - tip_h) * f


def tail_profile_wh(t: float, tip_w: float, tip_h: float, hw: float, hh: float) -> tuple[float, float]:
    """Smooth tail cone: full width/height at t=0, slimmer than a straight cone."""
    f = max(0.0, 1.0 - t) ** 1.15
    return tip_w + (2.0 * hw - tip_w) * f, tip_h + (2.0 * hh - tip_h) * f


def nose_half_at(x: float, nose_len: float, tip_w: float, tip_h: float, hw: float, hh: float,
                 exponent: float = 1.35) -> tuple[float, float]:
    t = max(0.0, min(1.0, x / nose_len))
    w, h = nose_profile_wh(t, tip_w, tip_h, hw, hh, exponent)
    return w / 2.0, h / 2.0


def add_stationed_fuselage(b: AssemblyBuilder, base_id: str, label: str, x0: float, length: float, zc: float,
                           stations: list[tuple[float, float, float]], wall: float, *, mode: str) -> None:
    """Build a smooth shell from elliptical stations; mode 'first' or 'last' names the base id."""
    count = len(stations) - 1
    for i in range(count):
        t0, w0, h0 = stations[i]
        t1, w1, h1 = stations[i + 1]
        seg_len = (t1 - t0) * length
        if mode == "first":
            cid = base_id if i == 0 else f"{base_id}.{i:02d}"
        else:
            cid = base_id if i == count - 1 else f"{base_id}.{i:02d}"
        b.fuselage(cid, f"{label} station {i + 1}", "fuselage", "carbon_fiber_epoxy",
                   {"length_m": seg_len, "start_width_m": w0, "start_height_m": h0,
                    "end_width_m": w1, "end_height_m": h1, "wall_thickness_m": wall},
                   [x0 + t0 * length, 0.0, zc])


def add_wing_root_fairings(b: AssemblyBuilder, root_x: float, root_z: float, root_y: float, cr: float,
                           hw: float, hh: float, zc: float, z_span: float, layers: int) -> None:
    """Stepped fairing boxes that bridge the elliptical fuselage side to the flat wing root."""
    xc = root_x + 0.45 * cr
    layer_h = z_span / layers
    for side, suffix in ((1, "r"), (-1, "l")):
        for i in range(layers):
            z_center = root_z - 0.5 * z_span + (i + 0.5) * layer_h
            z_lo = z_center - 0.5 * layer_h
            z_hi = z_center + 0.5 * layer_h
            z_near = z_lo if abs(z_lo - zc) < abs(z_hi - zc) else z_hi
            q = max(0.0, 1.0 - ((z_near - zc) / hh) ** 2)
            y_shell = hw * math.sqrt(q)
            y0 = y_shell + 0.015
            y1 = root_y - 0.015
            if y1 - y0 < 0.025:
                continue
            b.box(f"wing.root_fairing.{suffix}.{i}", f"{suffix.upper()} wing root fairing layer {i + 1}", "wing",
                  "carbon_fiber_epoxy", [0.42 * cr, y1 - y0, layer_h - 0.01],
                  [xc, side * 0.5 * (y0 + y1), z_center])


def naca_half_thickness(u, chord, tr):
    u = max(0.0, min(1.0, u))
    return 5.0 * tr * chord * (0.2969 * math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u ** 3 - 0.1036 * u ** 4)


def main_wing_ribs(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, cr: float, ct: float, span: float,
                   sweep_deg: float, dihedral_deg: float, groups: list[tuple[float, float, int, list[float]]], *,
                   root_y: float = 0.0, thickness_ratio: float = 0.12, skin: float = 0.012) -> None:
    """Add ribs that stay inside the wing cavity and between the two spars."""
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    u0, u1 = 0.27, 0.63
    for side, suffix in ((1, "r"), (-1, "l")):
        for g_index, (y_start, step_y, count, size) in enumerate(groups):
            y_first = max(y_start, root_y + 0.45)
            ys = [y_first + step_y * i for i in range(count) if y_first + step_y * i <= root_y + span - 0.15]
            if not ys:
                continue
            count = len(ys)
            c_min = min(wing_section(y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)[1] for y in ys)
            half = naca_half_thickness(u1, c_min, thickness_ratio) - 2.0 * skin - 0.025
            half = max(0.02, min(size[2] / 2.0, half))
            size_x = (u1 - u0) * c_min
            s_rel, chord, x_le, z_le = wing_section(ys[0], root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            x_center = x_le + 0.5 * (u0 + u1) * chord
            offset = [sweep * step_y + 0.5 * (u0 + u1) * (ct - cr) * step_y / span, side * step_y, dihedral * step_y]
            b.box(f"wing.rib.{prefix}.{suffix}.g{g_index}", f"{prefix.upper()} {suffix.upper()} wing rib group {g_index + 1}",
                  "wing", "carbon_fiber_epoxy", [size_x, min(size[1], 0.06), 2.0 * half],
                  [x_center, side * ys[0], z_le], count=count, offset=offset)


def main_wing_spars(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, cr: float, ct: float, span: float,
                    sweep_deg: float, dihedral_deg: float, start_span: float, end_span: float,
                    chord_fractions: tuple[float, float], diameter: float, wall: float, *, root_y: float = 0.0) -> None:
    for side, suffix in ((1, "r"), (-1, "l")):
        for s_index, frac in enumerate(chord_fractions):
            start_y = max(start_span, root_y + 0.30)
            end_y = min(end_span, root_y + span - 0.30)
            s0, c0, xle0, zle0 = wing_section(start_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            s1, c1, xle1, zle1 = wing_section(end_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            start = (xle0 + frac * c0, side * start_y, zle0)
            end = (xle1 + frac * c1, side * end_y, zle1)
            b.tube(f"wing.spar.{prefix}.{suffix}.s{s_index}", f"{prefix.upper()} {suffix.upper()} wing spar {s_index + 1}",
                   "wing", "carbon_fiber_epoxy", start, end, diameter, wall)


def add_te_surface(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str, root_x: float, root_z: float,
                   root_y: float, cr: float, ct: float, span: float, sweep_deg: float, dihedral_deg: float,
                   edge_start: float, edge_end: float, lx: float, lz: float,
                   seg_len: float = 0.44, step: float = 0.50, gap: float = 0.08) -> None:
    """Add a segmented trailing-edge box that follows the wing trailing edge with a gap."""
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    slope = sweep + (ct - cr) / span
    centers = []
    y = edge_start + seg_len / 2.0
    while y + seg_len / 2.0 <= edge_end + 1e-9 and len(centers) < 200:
        centers.append(y)
        y += step
    if not centers:
        centers = [0.5 * (edge_start + edge_end)]
    for side, suffix in ((1, "r"), (-1, "l")):
        y_abs = centers[0]
        s_rel, chord, x_le, z_le = wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
        x_center = x_le + chord + abs(slope) * seg_len / 2.0 + gap + lx / 2.0
        b.box(f"{cid}.{suffix}", f"{name}, {suffix.upper()}", subsystem, material, [lx, seg_len, lz],
              [x_center, side * y_abs, z_le], count=len(centers),
              offset=[slope * step, side * step, dihedral * step])


def add_vertical_te_surface(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str, root_x: float,
                            root_z: float, cr: float, ct: float, span: float, sweep_deg: float,
                            edge_start: float, edge_end: float, lx: float, ly: float,
                            seg_len: float = 0.40, step: float = 0.44, gap: float = 0.08) -> None:
    """Add a segmented vertical trailing-edge box (rudder) following the fin trailing edge."""
    sweep = math.tan(math.radians(sweep_deg))
    slope = sweep + (ct - cr) / span
    centers = []
    z = root_z + edge_start + seg_len / 2.0
    while z + seg_len / 2.0 <= root_z + edge_end + 1e-9 and len(centers) < 200:
        centers.append(z)
        z += step
    if not centers:
        centers = [root_z + 0.5 * (edge_start + edge_end)]
    z_abs = centers[0]
    s_rel = z_abs - root_z
    chord = cr + (ct - cr) * s_rel / span
    x_le = root_x + sweep * s_rel
    x_center = x_le + chord + abs(slope) * seg_len / 2.0 + gap + lx / 2.0
    b.box(cid, name, subsystem, material, [lx, ly, seg_len], [x_center, 0.0, z_abs], count=len(centers),
          offset=[slope * step, 0.0, step])


def add_leading_edge_surfaces(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str,
                              root_x: float, root_z: float, root_y: float, cr: float, ct: float, span: float,
                              sweep_deg: float, dihedral_deg: float, edge_start: float, edge_end: float,
                              lx: float, lz: float, seg_len: float = 0.44, step: float = 0.50,
                              gap: float = 0.08) -> None:
    """Add segmented leading-edge slat boxes just ahead of the wing leading edge."""
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    centers = []
    y = edge_start + seg_len / 2.0
    while y + seg_len / 2.0 <= edge_end + 1e-9 and len(centers) < 200:
        centers.append(y)
        y += step
    if not centers:
        centers = [0.5 * (edge_start + edge_end)]
    gap = max(gap, sweep * seg_len / 2.0 + 0.045)
    for side, suffix in ((1, "r"), (-1, "l")):
        y_abs = centers[0]
        _s, _chord, x_le, z_le = wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
        b.box(f"{cid}.{suffix}", f"{name}, {suffix.upper()}", subsystem, material, [lx, seg_len, lz],
              [x_le - gap - lx / 2.0, side * y_abs, z_le], count=len(centers),
              offset=[sweep * step, side * step, dihedral * step])


def add_upper_wing_panels(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str,
                          root_x: float, root_z: float, root_y: float, cr: float, ct: float, span: float,
                          sweep_deg: float, dihedral_deg: float, thickness_ratio: float,
                          edge_start: float, edge_end: float, u_center: float, lx: float, lz: float,
                          seg_len: float = 0.44, step: float = 0.50, gap: float = 0.04) -> None:
    """Add segmented upper-surface spoiler boxes with a small gap above the skin."""
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    chord_slope = (ct - cr) / span
    centers = []
    y = edge_start + seg_len / 2.0
    while y + seg_len / 2.0 <= edge_end + 1e-9 and len(centers) < 200:
        centers.append(y)
        y += step
    if not centers:
        centers = [0.5 * (edge_start + edge_end)]
    gap = max(gap, dihedral * seg_len / 2.0 + 0.02)
    y_abs = centers[0]
    _s, chord0, _x0, _z0 = wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
    u_lo = max(0.0, u_center - lx / (2.0 * chord0))
    u_hi = min(1.0, u_center + lx / (2.0 * chord0))
    unit_half = max(naca_half_thickness(u, 1.0, thickness_ratio) for u in (u_lo, u_center, u_hi))
    for side, suffix in ((1, "r"), (-1, "l")):
        _s, chord, x_le, z_le = wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
        x_center = x_le + u_center * chord
        z_center = z_le + unit_half * chord + gap + lz / 2.0
        b.box(f"{cid}.{suffix}", f"{name}, {suffix.upper()}", subsystem, material, [lx, seg_len, lz],
              [x_center, side * y_abs, z_center], count=len(centers),
              offset=[sweep * step + u_center * chord_slope * step, side * step,
                      dihedral * step + unit_half * chord_slope * step])


def add_wing_spar_flanges(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, cr: float, ct: float,
                          span: float, sweep_deg: float, dihedral_deg: float, start_span: float, end_span: float,
                          chord_fractions: tuple[float, float], diameter: float, *, root_y: float = 0.0,
                          flange_d: float = 0.036, gap: float = 0.012) -> None:
    """Add upper and lower flange caps beside each wing spar tube."""
    for side, suffix in ((1, "r"), (-1, "l")):
        for s_index, frac in enumerate(chord_fractions):
            start_y = max(start_span, root_y + 0.30)
            end_y = min(end_span, root_y + span - 0.30)
            s0, c0, xle0, zle0 = wing_section(start_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            s1, c1, xle1, zle1 = wing_section(end_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            for label, sign in (("upper", 1.0), ("lower", -1.0)):
                dz = sign * (diameter / 2.0 + gap + flange_d / 2.0)
                b.rod(f"wing.spar_flange.{prefix}.{suffix}.s{s_index}_{label}",
                      f"{prefix.upper()} {suffix.upper()} wing spar {s_index + 1} {label} flange cap", "wing",
                      "carbon_fiber_epoxy",
                      [xle0 + frac * c0, side * start_y, zle0 + dz],
                      [xle1 + frac * c1, side * end_y, zle1 + dz], flange_d)


def add_wing_le_stringers(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, root_y: float,
                          cr: float, ct: float, span: float, sweep_deg: float, dihedral_deg: float,
                          *, frac: float = 0.12, diameter: float = 0.040, start_extra: float = 0.55,
                          end_margin: float = 0.55) -> None:
    """Add one continuous leading-edge stringer per wing inside the wing cavity."""
    for side, suffix in ((1, "r"), (-1, "l")):
        ys = root_y + start_extra
        ye = root_y + span - end_margin
        s0, c0, x0, z0 = wing_section(ys, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
        s1, c1, x1, z1 = wing_section(ye, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
        b.rod(f"wing.le_stringer.{prefix}.{suffix}", f"{prefix.upper()} {suffix.upper()} leading-edge stringer", "wing",
              "carbon_fiber_epoxy", [x0 + frac * c0, side * ys, z0], [x1 + frac * c1, side * ye, z1], diameter)


def add_stab_spars(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, root_y: float, cr: float, ct: float,
                   span: float, sweep_deg: float, dihedral_deg: float, chord_fractions: tuple[float, float],
                   diameter: float, wall: float) -> None:
    """Add horizontal stabiliser spars along the span at fixed chord fractions."""
    for side, suffix in ((1, "r"), (-1, "l")):
        for s_index, frac in enumerate(chord_fractions):
            start_y = root_y + 0.50
            end_y = root_y + span - 0.35
            _s0, c0, xle0, zle0 = wing_section(start_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            _s1, c1, xle1, zle1 = wing_section(end_y, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
            b.tube(f"empennage.hstab_spar.{prefix}.{suffix}.s{s_index}",
                   f"{prefix.upper()} {suffix.upper()} stabiliser spar {s_index + 1}", "empennage",
                   "carbon_fiber_epoxy",
                   [xle0 + frac * c0, side * start_y, zle0],
                   [xle1 + frac * c1, side * end_y, zle1], diameter, wall)


def add_te_trim_tabs(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str,
                     root_x: float, root_z: float, root_y: float, cr: float, ct: float, span: float,
                     sweep_deg: float, dihedral_deg: float, edge_start: float, lx: float,
                     seg_len: float, gap: float, tab_lx: float, tab_lz: float, tab_gap: float = 0.04) -> None:
    """Add one small trim tab behind the first trailing-edge surface segment per side."""
    sweep = math.tan(math.radians(sweep_deg))
    slope = sweep + (ct - cr) / span
    y_abs = edge_start + seg_len / 2.0
    _s, chord, x_le, z_le = wing_section(y_abs, root_x, root_z, root_y, cr, ct, span, sweep_deg, dihedral_deg)
    x_center = x_le + chord + abs(slope) * seg_len / 2.0 + gap + lx / 2.0
    x_tab = x_center + lx / 2.0 + tab_gap + tab_lx / 2.0
    for side, suffix in ((1, "r"), (-1, "l")):
        b.box(f"{cid}.{suffix}", f"{name}, {suffix.upper()}", subsystem, material,
              [tab_lx, seg_len * 0.78, tab_lz], [x_tab, side * y_abs, z_le])


def add_vertical_te_trim_tab(b: AssemblyBuilder, cid: str, name: str, subsystem: str, material: str,
                             root_x: float, root_z: float, cr: float, ct: float, span: float, sweep_deg: float,
                             edge_start: float, lx: float, seg_len: float, gap: float,
                             tab_lx: float, tab_ly: float, tab_gap: float = 0.04) -> None:
    """Add one small trim tab behind the first vertical trailing-edge segment."""
    sweep = math.tan(math.radians(sweep_deg))
    slope = sweep + (ct - cr) / span
    z_abs = root_z + edge_start + seg_len / 2.0
    s_rel = z_abs - root_z
    chord = cr + (ct - cr) * s_rel / span
    x_le = root_x + sweep * s_rel
    x_center = x_le + chord + abs(slope) * seg_len / 2.0 + gap + lx / 2.0
    x_tab = x_center + lx / 2.0 + tab_gap + tab_lx / 2.0
    b.box(cid, name, subsystem, material, [tab_lx, tab_ly, seg_len * 0.78], [x_tab, 0.0, z_abs])


def engine_common(b: AssemblyBuilder, sid: str, subsystem: str, y: float, x_inlet: float, z_center: float,
                  length: float, inlet_d: float, outlet_d: float, wall: float, fan_d: float, fan_x: float,
                  fan_thickness: float, spinner_length: float, spinner_end_d: float, exhaust_length: float,
                  exhaust_end_d: float, pylon_x: float, pylon_size: tuple[float, float, float],
                  pylon_y: float, pylon_z: float, gearbox_size: tuple[float, float, float]) -> None:
    """Nacelle, fan, spinner, exhaust, pylon, reverser, gearbox, and fuel line.

    The accessory gearbox sits tangent to the nacelle outer bottom at its
    station, and the fuel line starts on the inboard gearbox face. Engine
    mounts meet the pylon faces with a 1 mm clearance.
    """
    side = -1.0 if y < 0.0 else 1.0
    gearbox_x = x_inlet + 1.6
    # Use the forward face of the gearbox: the nacelle is widest there, so
    # clearing the shell at that station clears it along the full gearbox.
    gearbox_front_frac = (gearbox_x - gearbox_size[0] / 2.0 - x_inlet) / length
    r_nacelle = 0.5 * (inlet_d + (outlet_d - inlet_d) * gearbox_front_frac)
    gearbox_center_z = z_center - r_nacelle - 0.005 - gearbox_size[2] / 2.0
    b.nacelle(f"propulsion.{sid}.nacelle", f"{sid} nacelle", subsystem, "carbon_fiber_epoxy",
              {"length_m": length, "inlet_diameter_m": inlet_d, "outlet_diameter_m": outlet_d,
               "wall_thickness_m": wall}, [x_inlet, y, z_center])
    # Fan rotor as a wheel-kind disk centred on the engine axis so the revolute
    # joint rotates about the real shaft axis (rod Kinds have a zero position
    # marker and are not valid rotating joint children).
    b.add(f"propulsion.{sid}.fan", f"{sid} fan disk", subsystem, "wheel", "titanium_ti6al4v",
          {"outer_diameter_m": fan_d, "width_m": fan_thickness,
           "rim_diameter_m": 0.84 * fan_d, "tire_thickness_m": 0.35 * fan_thickness,
           "rim_width_m": 0.90 * fan_thickness, "rim_inner_diameter_m": 0.78 * fan_d,
           "hub_diameter_m": 0.28 * fan_d, "hub_width_m": 0.85 * fan_thickness,
           "spoke_count": 14, "spoke_width_m": 0.04 * fan_d,
           "spoke_depth_m": 0.50 * fan_thickness},
          [fan_x + fan_thickness / 2.0, y, z_center], rotation=[0.0, 0.0, 90.0])
    b.fuselage(f"propulsion.{sid}.spinner", f"{sid} spinner", subsystem, "carbon_fiber_epoxy",
               {"length_m": spinner_length, "start_width_m": 0.18, "start_height_m": 0.18,
                "end_width_m": spinner_end_d, "end_height_m": spinner_end_d,
                "wall_thickness_m": max(0.008, spinner_end_d * 0.04)}, [fan_x - spinner_length - fan_thickness, y, z_center])
    b.fuselage(f"propulsion.{sid}.exhaust", f"{sid} exhaust nozzle", subsystem, "titanium_ti6al4v",
               {"length_m": exhaust_length, "start_width_m": outlet_d * 0.86, "start_height_m": outlet_d * 0.86,
                "end_width_m": exhaust_end_d, "end_height_m": exhaust_end_d,
                "wall_thickness_m": 0.012}, [x_inlet + length, y, z_center])
    b.box(f"propulsion.{sid}.pylon", f"{sid} pylon", subsystem, "aviation_aluminum_2024_t3",
          list(pylon_size), [pylon_x, y + pylon_y, pylon_z])
    b.box(f"propulsion.{sid}.gearbox", f"{sid} accessory gearbox", subsystem, "titanium_ti6al4v",
          list(gearbox_size), [gearbox_x, y + pylon_y, gearbox_center_z])
    b.box(f"propulsion.{sid}.reverser_r", f"{sid} thrust reverser cascade right", subsystem, "aluminum_6061_t6",
          [length * 0.45, 0.08, inlet_d * 0.34], [x_inlet + length * 0.42, y + inlet_d * 0.50, z_center])
    b.box(f"propulsion.{sid}.reverser_l", f"{sid} thrust reverser cascade left", subsystem, "aluminum_6061_t6",
          [length * 0.45, 0.08, inlet_d * 0.34], [x_inlet + length * 0.42, y - inlet_d * 0.50, z_center])
    fuel_start = (gearbox_x, y + pylon_y - side * gearbox_size[1] / 2.0, gearbox_center_z)
    fuel_end = (gearbox_x, y * 0.90, gearbox_center_z)
    b.tube(f"propulsion.{sid}.fuel_line", f"{sid} fuel feed line", subsystem, "titanium_ti6al4v",
           fuel_start, fuel_end, 0.06, 0.010)
    half_py = pylon_size[1] / 2.0
    mount_x_front = pylon_x - 0.30 * pylon_size[0]
    mount_x_aft = pylon_x + 0.30 * pylon_size[0]
    b.rod(f"propulsion.{sid}.mount_front", f"{sid} forward engine mount", subsystem, "titanium_ti6al4v",
          [mount_x_front, y + pylon_y - half_py - 0.12, pylon_z],
          [mount_x_front, y + pylon_y - half_py - 0.001, pylon_z], 0.05)
    b.rod(f"propulsion.{sid}.mount_aft", f"{sid} aft engine mount", subsystem, "titanium_ti6al4v",
          [mount_x_aft, y + pylon_y + half_py + 0.001, pylon_z],
          [mount_x_aft, y + pylon_y + half_py + 0.12, pylon_z], 0.05)


def wheel_params(D: float, W: float, Dr: float, ri: float, rh: float, t: float, rim_w: float, hub_w: float,
                 spokes: int, spoke_w: float, spoke_d: float) -> dict[str, Any]:
    return {"outer_diameter_m": D, "width_m": W, "rim_diameter_m": Dr, "tire_thickness_m": t,
            "rim_width_m": rim_w, "rim_inner_diameter_m": ri, "hub_diameter_m": rh, "hub_width_m": hub_w,
            "spoke_count": spokes, "spoke_width_m": spoke_w, "spoke_depth_m": spoke_d}


# ---------------------------------------------------------------------------
# Boeing 757-200 concept
# ---------------------------------------------------------------------------

def add_757_phase3(b: AssemblyBuilder) -> None:
    """Add phase-3 moving surfaces, representative fastener families, and joints."""
    for side, suffix in ((-1, "l"), (1, "r")):
        b.rod(f"wing.skin_rivet_row.{suffix}", f"{suffix.upper()} wing lower-skin rivet row", "wing",
              "titanium_ti6al4v", [15.852, side * 3.2, 4.98], [15.852, side * 3.2, 5.04], 0.012,
              count=8, offset=[0.42, 0.0, 0.0])
        b.rod(f"wing.upper_lockbolt_row.{suffix}", f"{suffix.upper()} wing upper-skin lockbolt row", "wing",
              "titanium_ti6al4v", [17.464, side * 6.0, 5.35], [17.464, side * 6.0, 5.41], 0.016,
              count=8, offset=[0.0, side * 0.90, 0.0])
        b.rod(f"wing.flap_hinge_bolt.{suffix}", f"{suffix.upper()} outboard flap hinge bolt row", "wing",
              "steel_1018_nominal", [19.271, side * 10.4, 5.24], [19.271, side * 10.4, 5.31], 0.020,
              count=6, offset=[0.0, side * 0.42, 0.0])
        b.rod(f"empennage.stab_rivet_row.{suffix}", f"{suffix.upper()} stabiliser skin rivet row", "empennage",
              "titanium_ti6al4v", [42.331, side * 2.4, 6.36], [42.331, side * 2.4, 6.38], 0.014,
              count=8, offset=[0.0, side * 0.55, 0.0481])
        b.rod(f"fuselage.window_plug_lockbolt.{suffix}", f"{suffix.upper()} cabin window plug lockbolt row",
              "fuselage", "titanium_ti6al4v",
              [7.5, side * 1.700, 6.36], [7.5, side * 1.730, 6.36], 0.010,
              count=20, offset=[1.45, 0.0, 0.0])
        pin_a, _ = fuselage_side_mount(1.85, 2.005, 5.5, 5.10, side, 0.15, 0.0)
        pin_b, _ = fuselage_side_mount(1.85, 2.005, 5.5, 6.30, side, 0.15, 0.0)
        b.rod(f"fuselage.passenger_door_hinge_pin.{suffix}", f"{suffix.upper()} passenger door hinge pin row",
              "fuselage", "steel_1018_nominal",
              [5.72, pin_a[0], 5.10], [5.72, pin_b[0], 6.30], 0.025,
              count=4, offset=[11.0, 0.0, 0.0])
        b.rod(f"cabin.overhead_bin_bolt.{suffix}", f"{suffix.upper()} overhead bin attachment bolt row", "cabin",
              "steel_1018_nominal", [8.5, side * 1.12, 6.65], [8.5, side * 1.12, 6.72], 0.012,
              count=8, offset=[3.0, 0.0, 0.0])
        b.rod(f"payload.container_tie_down_bolt.{suffix}", f"{suffix.upper()} cargo container tie-down bolt row",
              "payload", "steel_1018_nominal",
              [9.5, side * 0.70, 4.46], [9.5, side * 0.70, 4.53], 0.014,
              count=10, offset=[2.5, 0.0, 0.0])
        b.rod(f"propulsion.b752_{suffix}.pylon_mount_bolt", f"{suffix.upper()} pylon mount bolt row", "propulsion",
              "titanium_ti6al4v", [15.484, side * 5.95, 4.14], [15.484, side * 5.95, 4.17], 0.022,
              count=4, offset=[0.60, 0.0, 0.0])
        b.box(f"propulsion.b752_{suffix}.pylon_mount_nut", f"{suffix.upper()} pylon mount locknut row", "propulsion",
              "steel_1018_nominal", [0.045, 0.045, 0.025], [15.484, side * 5.95, 4.10], count=4, offset=[0.60, 0.0, 0.0])
        b.rod(f"systems.hydraulic_clamp_bolt.{suffix}", f"{suffix.upper()} hydraulic line clamp bolt row", "systems",
              "steel_1018_nominal", [10.5, side * 0.45, 4.38], [10.5, side * 0.45, 4.44], 0.012,
              count=10, offset=[2.0, 0.0, 0.0])
    b.rod("empennage.fin_rivet_row", "Fin spar rivet row", "empennage", "titanium_ti6al4v",
          [41.869, -0.04, 7.7], [41.869, 0.04, 7.7], 0.012, count=10, offset=[0.348, 0.0, 0.55])

    for suffix, wing in (("l", "wing.l"), ("r", "wing.r")):
        side = -1.0 if suffix == "l" else 1.0
        # Static wing-mounted trunnion that carries the main gear strut. The
        # retract joint parent must stay in the landing_gear subsystem.
        b.rod(f"landing_gear.main_trunnion.{suffix}", f"{suffix.upper()} main gear wing trunnion",
              "landing_gear", "steel_1018_nominal",
              [21.7, side * 3.25, 3.42], [21.55, side * 3.25, 4.30], 0.10)
        b.joint(f"j.aileron.{suffix}", "revolute", f"wing.aileron.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=-0.35, upper_limit=0.35)
        b.joint(f"j.flap_inboard.{suffix}", "revolute", f"wing.flap_inboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.70)
        b.joint(f"j.flap_outboard.{suffix}", "revolute", f"wing.flap_outboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.70)
        b.joint(f"j.slat_inboard.{suffix}", "revolute", f"wing.slat_inboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)
        b.joint(f"j.slat_outboard.{suffix}", "revolute", f"wing.slat_outboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)
        b.joint(f"j.spoiler.{suffix}", "prismatic", f"wing.spoiler.{suffix}",
                parent_id=wing, axis=[0.0, 0.0, 1.0], lower_limit=0.0, upper_limit=0.12)
        b.joint(f"j.elevator.{suffix}", "revolute", f"empennage.elevator.{suffix}",
                parent_id=f"empennage.hstab.{suffix}", axis=[0.0, 1.0, 0.0], lower_limit=-0.40, upper_limit=0.40)
        b.joint(f"j.elevator_trim_tab.{suffix}", "revolute", f"empennage.elevator_trim_tab.{suffix}",
                parent_id=f"empennage.elevator.{suffix}", axis=[0.0, 1.0, 0.0], lower_limit=-0.35, upper_limit=0.35)
        b.joint(f"j.main_gear_retract.{suffix}", "revolute", f"landing_gear.main_strut.{suffix}",
                parent_id=f"landing_gear.main_trunnion.{suffix}", axis=[0.0, 1.0, 0.0],
                lower_limit=0.0, upper_limit=1.45)
        b.joint(f"j.engine_fan.{suffix}", "revolute", f"propulsion.b752_{suffix}.fan",
                parent_id=f"propulsion.b752_{suffix}.nacelle", axis=[1.0, 0.0, 0.0],
                lower_limit=-math.pi, upper_limit=math.pi)
        for door_index in range(4):
            b.joint(f"j.passenger_door.{suffix}.{door_index}", "prismatic",
                    f"fuselage.passenger_door.{suffix}", component_index=door_index,
                    parent_id="fuselage.cabin", axis=[0.0, -1.0 if suffix == "l" else 1.0, 0.0],
                    lower_limit=0.0, upper_limit=0.30)
    b.joint("j.rudder", "revolute", "empennage.rudder", parent_id="empennage.fin",
            axis=[0.0, 0.0, 1.0], lower_limit=-0.50, upper_limit=0.50)
    b.joint("j.rudder_trim_tab", "revolute", "empennage.rudder_trim_tab", parent_id="empennage.rudder",
            axis=[0.0, 0.0, 1.0], lower_limit=-0.30, upper_limit=0.30)
    # Revolute pivots use the strut midpoint, so the full 83-degree retract
    # swept the drag brace into the nose shell. Screen the collision-free
    # partial retract range instead; full stowage needs a multi-link gear model.
    b.joint("j.nose_gear_retract", "revolute", "landing_gear.nose_strut",
            parent_id="landing_gear.nose_wheel", axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)


def add_a380_phase3(b: AssemblyBuilder) -> None:
    """Add phase-3 moving surfaces, representative fastener families, and joints."""
    for side, suffix in ((-1, "l"), (1, "r")):
        # Static trunnions that carry the body and wing gear struts. Joint
        # parents must stay in the landing_gear subsystem.
        b.rod(f"landing_gear.body_trunnion.{suffix}", f"{suffix.upper()} body gear fuselage trunnion",
              "landing_gear", "steel_1018_nominal",
              [23.0, side * 3.1, 5.98], [23.0, side * 3.1, 7.68], 0.24)
        b.rod(f"landing_gear.wing_trunnion.{suffix}", f"{suffix.upper()} wing gear trunnion",
              "landing_gear", "steel_1018_nominal",
              [32.28, side * 6.2, 6.30], [32.28, side * 6.2, 6.60], 0.12)
        b.rod(f"wing.skin_rivet_row.{suffix}", f"{suffix.upper()} wing lower-skin rivet row", "wing",
              "titanium_ti6al4v", [31.903, side * 6.0, 8.80], [31.903, side * 6.0, 8.86], 0.014,
              count=10, offset=[0.62, 0.0, 0.0])
        b.rod(f"wing.upper_lockbolt_row.{suffix}", f"{suffix.upper()} wing upper-skin lockbolt row", "wing",
              "titanium_ti6al4v", [37.793, side * 14.0, 10.00], [37.793, side * 14.0, 10.06], 0.018,
              count=10, offset=[0.0, side * 0.85, 0.0])
        b.rod(f"wing.flap_hinge_bolt.{suffix}", f"{suffix.upper()} inboard flap hinge bolt row", "wing",
              "steel_1018_nominal", [38.848, side * 10.5, 9.16], [38.848, side * 10.5, 9.24], 0.022,
              count=6, offset=[0.0, side * 0.60, 0.0578])
        b.rod(f"empennage.stab_rivet_row.{suffix}", f"{suffix.upper()} stabiliser skin rivet row", "empennage",
              "titanium_ti6al4v", [62.462, side * 2.6, 12.05], [62.462, side * 2.6, 12.11], 0.014,
              count=8, offset=[0.0, side * 1.05, 0.0])
        b.rod(f"fuselage.main_deck_window_plug.{suffix}", f"{suffix.upper()} main-deck window plug lockbolt row",
              "fuselage", "titanium_ti6al4v",
              [13.0, side * 3.548, 10.48], [13.0, side * 3.578, 10.48], 0.012,
              count=20, offset=[1.80, 0.0, 0.0])
        b.rod(f"fuselage.upper_deck_window_plug.{suffix}", f"{suffix.upper()} upper-deck window plug lockbolt row",
              "fuselage", "titanium_ti6al4v",
              [13.0, side * 2.480, 13.04], [13.0, side * 2.510, 13.04], 0.012,
              count=20, offset=[1.40, 0.0, 0.0])
        mdp_a, _ = fuselage_side_mount(3.57, 4.205, 10.0, 9.35, side, 0.19, 0.0)
        mdp_b, _ = fuselage_side_mount(3.57, 4.205, 10.0, 10.85, side, 0.19, 0.0)
        b.rod(f"fuselage.main_deck_door_hinge_pin.{suffix}", f"{suffix.upper()} main-deck door hinge pin row",
              "fuselage", "steel_1018_nominal",
              [10.35, mdp_a[0], 9.35], [10.35, mdp_b[0], 10.85], 0.030,
              count=5, offset=[10.2, 0.0, 0.0])
        udp_a, _ = fuselage_side_mount(3.57, 4.205, 10.0, 12.00, side, 0.19, 0.0)
        udp_b, _ = fuselage_side_mount(3.57, 4.205, 10.0, 13.20, side, 0.19, 0.0)
        b.rod(f"fuselage.upper_deck_door_hinge_pin.{suffix}", f"{suffix.upper()} upper-deck door hinge pin row",
              "fuselage", "steel_1018_nominal",
              [11.35, udp_a[0], 12.00], [11.35, udp_b[0], 13.20], 0.030,
              count=4, offset=[10.5, 0.0, 0.0])
        b.rod(f"cabin.main_bin_bolt.{suffix}", f"{suffix.upper()} main-deck overhead bin bolt row", "cabin",
              "steel_1018_nominal", [13.0, side * 2.90, 11.36], [13.0, side * 2.90, 11.43], 0.014,
              count=10, offset=[2.80, 0.0, 0.0])
        b.rod(f"cabin.upper_bin_bolt.{suffix}", f"{suffix.upper()} upper-deck overhead bin bolt row", "cabin",
              "steel_1018_nominal", [13.5, side * 2.02, 13.02], [13.5, side * 2.02, 13.09], 0.012,
              count=8, offset=[3.00, 0.0, 0.0])
        b.rod(f"payload.cargo_floor_bolt.{suffix}", f"{suffix.upper()} cargo floor beam bolt row", "payload",
              "steel_1018_nominal", [13.5, side * 1.50, 6.86], [13.5, side * 1.50, 6.94], 0.016,
              count=12, offset=[2.80, 0.0, 0.0])
        b.rod(f"payload.container_tie_down_bolt.{suffix}", f"{suffix.upper()} cargo container tie-down bolt row",
              "payload", "steel_1018_nominal",
              [14.0, side * 0.90, 7.06], [14.0, side * 0.90, 7.15], 0.014,
              count=10, offset=[2.90, 0.0, 0.0])
        b.rod(f"systems.hydraulic_clamp_bolt.{suffix}", f"{suffix.upper()} hydraulic line clamp bolt row", "systems",
              "steel_1018_nominal", [11.0, side * 1.85, 8.66], [11.0, side * 1.85, 8.73], 0.014,
              count=14, offset=[3.00, 0.0, 0.0])
    b.rod("empennage.fin_rivet_row", "Fin spar rivet row", "empennage", "titanium_ti6al4v",
          [62.564, -0.05, 15.6], [62.564, 0.05, 15.6], 0.012, count=10, offset=[0.4639, 0.0, 0.75])
    engine_specs = [("inboard_l", -12.5), ("inboard_r", 12.5), ("outboard_l", -24.5), ("outboard_r", 24.5)]
    for sid, y_engine, z_engine in [("inboard_l", -12.5, 7.45), ("inboard_r", 12.5, 7.45),
                                    ("outboard_l", -24.5, 7.00), ("outboard_r", 24.5, 7.00)]:
        z_pylon = z_engine + 1.63
        y_bolt = y_engine + (-0.17 if y_engine < 0 else 0.17)
        x_bolt = 15.0 + wing_aft_shift(y_engine, 3.38, 33.0)
        b.rod(f"propulsion.a388_{sid}.pylon_mount_bolt", f"{sid.replace('_', ' ').title()} pylon mount bolt row",
              "propulsion", "titanium_ti6al4v",
              [x_bolt, y_bolt, z_pylon + 0.02], [x_bolt, y_bolt, z_pylon + 0.07], 0.022,
              count=4, offset=[0.62, 0.0, 0.0])
        b.box(f"propulsion.a388_{sid}.pylon_mount_nut", f"{sid.replace('_', ' ').title()} pylon mount locknut row",
              "propulsion", "steel_1018_nominal", [0.045, 0.045, 0.025],
              [x_bolt, y_bolt, z_pylon - 0.01], count=4, offset=[0.62, 0.0, 0.0])

    for suffix, wing in (("l", "wing.l"), ("r", "wing.r")):
        for surface in ("aileron_inboard", "aileron_outboard", "flap_inboard", "flap_outboard"):
            limits = (-0.35, 0.35) if "aileron" in surface else (0.0, 0.70)
            b.joint(f"j.{surface}.{suffix}", "revolute", f"wing.{surface}.{suffix}",
                    parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=limits[0], upper_limit=limits[1])
        b.joint(f"j.slat_inboard.{suffix}", "revolute", f"wing.slat_inboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)
        b.joint(f"j.slat_outboard.{suffix}", "revolute", f"wing.slat_outboard.{suffix}",
                parent_id=wing, axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)
        b.joint(f"j.spoiler.{suffix}", "prismatic", f"wing.spoiler.{suffix}",
                parent_id=wing, axis=[0.0, 0.0, 1.0], lower_limit=0.0, upper_limit=0.15)
        b.joint(f"j.elevator.{suffix}", "revolute", f"empennage.elevator.{suffix}",
                parent_id=f"empennage.hstab.{suffix}", axis=[0.0, 1.0, 0.0], lower_limit=-0.40, upper_limit=0.40)
        b.joint(f"j.elevator_trim_tab.{suffix}", "revolute", f"empennage.elevator_trim_tab.{suffix}",
                parent_id=f"empennage.elevator.{suffix}", axis=[0.0, 1.0, 0.0], lower_limit=-0.35, upper_limit=0.35)
        b.joint(f"j.body_gear_retract.{suffix}", "revolute", f"landing_gear.body_strut.{suffix}",
                parent_id=f"landing_gear.body_trunnion.{suffix}", axis=[0.0, 1.0, 0.0],
                lower_limit=0.0, upper_limit=1.45)
        b.joint(f"j.wing_gear_retract.{suffix}", "revolute", f"landing_gear.wing_strut.{suffix}",
                parent_id=f"landing_gear.wing_trunnion.{suffix}", axis=[0.0, 1.0, 0.0],
                lower_limit=0.0, upper_limit=1.45)
        outboard = -1.0 if suffix == "l" else 1.0
        b.joint(f"j.body_shock.{suffix}", "prismatic", f"landing_gear.body_bogie.{suffix}",
                parent_id=f"landing_gear.body_strut.{suffix}", axis=[0.0, 0.0, -1.0],
                lower_limit=0.0, upper_limit=0.25)
        b.joint(f"j.wing_shock.{suffix}", "prismatic", f"landing_gear.wing_bogie.{suffix}",
                parent_id=f"landing_gear.wing_strut.{suffix}", axis=[0.0, 0.0, -1.0],
                lower_limit=0.0, upper_limit=0.25)
        for door_index in range(5):
            b.joint(f"j.main_deck_door.{suffix}.{door_index}", "prismatic",
                    f"fuselage.main_deck_door.{suffix}", component_index=door_index,
                    parent_id="fuselage.cabin_forward" if door_index < 3 else "fuselage.cabin_aft",
                    axis=[0.0, outboard, 0.0], lower_limit=0.0, upper_limit=0.35)
        for door_index in range(4):
            b.joint(f"j.upper_deck_door.{suffix}.{door_index}", "prismatic",
                    f"fuselage.upper_deck_door.{suffix}", component_index=door_index,
                    parent_id="fuselage.cabin_forward" if door_index < 2 else "fuselage.cabin_aft",
                    axis=[0.0, outboard, 0.0], lower_limit=0.0, upper_limit=0.30)
    for sid, _y in engine_specs:
        b.joint(f"j.engine_fan.{sid}", "revolute", f"propulsion.a388_{sid}.fan",
                parent_id=f"propulsion.a388_{sid}.nacelle", axis=[1.0, 0.0, 0.0],
                lower_limit=-math.pi, upper_limit=math.pi)
    b.joint("j.rudder", "revolute", "empennage.rudder", parent_id="empennage.fin",
            axis=[0.0, 0.0, 1.0], lower_limit=-0.50, upper_limit=0.50)
    b.joint("j.rudder_trim_tab", "revolute", "empennage.rudder_trim_tab", parent_id="empennage.rudder",
            axis=[0.0, 0.0, 1.0], lower_limit=-0.30, upper_limit=0.30)
    # See the 757 nose-gear note: screen the collision-free partial retract range.
    b.joint("j.nose_gear_retract", "revolute", "landing_gear.nose_strut",
            parent_id="landing_gear.nose_wheels", axis=[0.0, 1.0, 0.0], lower_limit=0.0, upper_limit=0.45)


def build_757() -> dict[str, Any]:
    L, W, H = 47.32, 38.05, 13.56
    b = AssemblyBuilder("B752", "boeing-757-200-concept", "Boeing 757-200 concept assembly",
                        "Preliminary, to-scale 2-engine narrow-body airliner concept: fuselage shells, swept wings, "
                        "empennage, engines, landing gear, windows, doors, 200 seats, cargo, and systems. "
                        "Concept geometry for the loop engine; not OEM data and not airworthy.", (L, W, H), 115680.0)

    # Fuselage (z centreline = 5.5 m, nose at x = 0, tail at x = 47.32 m).
    # Nose and tail are built from smooth elliptical stations instead of one
    # straight cone. Cabin stays constant so window and door mounts stay true.
    zc = 5.5
    hw, hh = 1.85, 2.005
    nose_len, tail_len = 5.4, 6.82
    nose_stations = [(i / 7.0, *nose_profile_wh(i / 7.0, 0.30, 0.30, hw, hh)) for i in range(8)]
    add_stationed_fuselage(b, "fuselage.nose", "Rounded nose and radome shell", 0.0, nose_len, zc,
                           nose_stations, 0.020, mode="first")
    b.fuselage("fuselage.cabin", "Constant-section cabin barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 35.1, "start_width_m": 3.70, "start_height_m": 4.01,
                "end_width_m": 3.70, "end_height_m": 4.01, "wall_thickness_m": 0.020}, [5.4, 0.0, zc])
    tail_stations = [(i / 8.0, *tail_profile_wh(i / 8.0, 0.30, 0.45, hw, hh)) for i in range(9)]
    add_stationed_fuselage(b, "fuselage.tail", "Smooth tail cone and APU bay shell", 40.5, tail_len, zc,
                           tail_stations, 0.018, mode="last")
    fairing_stations = [(0.0, 0.25, 0.07), (0.18, 1.55, 0.38), (0.50, 1.70, 0.44),
                        (0.82, 1.55, 0.38), (1.0, 0.25, 0.07)]
    add_stationed_fuselage(b, "fuselage.belly_fairing", "Streamlined wing-body belly fairing", 11.5, 9.0,
                           3.25, fairing_stations, 0.020, mode="first")
    b.box("fuselage.dorsal_fairing", "Dorsal fin fairing", "fuselage", "carbon_fiber_epoxy",
          [4.2, 0.45, 0.65], [36.5, 0.0, 7.84])

    # Wings. The root starts outboard of the cabin shell and the tip keeps the
    # 38.05 m envelope; ribs, spars, and trailing-edge surfaces stay clear.
    wing_root = (14.0, 0.0, 4.30)
    wing_root_y = 1.75
    cr, ct = 8.0, 2.5
    sweep, dihedral, tr, skin = 25.0, 5.0, 0.12, 0.012
    # Blended winglet is a tapered airfoil surface, not a box. Shorten the main
    # wing tip so the canted winglet outer face lands on the 38.05 m envelope.
    wl_cr, wl_ct, wl_tr, wl_span = 1.80, 0.75, 0.08, 1.55
    wl_sweep, wl_cant = 45.0, 8.0
    wl_half_y = 0.5 * wl_tr * wl_cr
    wl_shift = math.tan(math.radians(wl_cant)) * wl_span
    # Keep the winglet root and the nav light on the 19.025 m half-envelope,
    # and stop the main wing at the winglet root inner face plus a 12 mm gap
    # (the wing tip is thicker than the winglet root, so a fixed winglet
    # position needs the wing shortened by half the tip thickness).
    wing_tip_y = 19.025 - wl_shift - 2.0 * wl_half_y - 0.5 * tr * ct - 0.012
    span = wing_tip_y - wing_root_y
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"wing.{suffix}", f"{suffix.upper()} wing torsion box", "wing", "carbon_fiber_epoxy",
               {"root_chord_m": cr, "tip_chord_m": ct, "semi_span_m": span, "thickness_ratio": tr,
                "sweep_deg": sweep, "dihedral_deg": dihedral, "side": side, "skin_thickness_m": skin},
               [wing_root[0], side * wing_root_y, wing_root[2]])
        _, tip_c, tip_x, tip_z = wing_section(span, wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral)
        wl_x = tip_x + tip_c - wl_cr
        wl_y = 19.025 - wl_half_y - wl_shift
        wl_z = tip_z + 0.5 * tr * tip_c
        b.wing(f"wing.winglet.{suffix}", f"{suffix.upper()} blended winglet", "wing", "carbon_fiber_epoxy",
               {"root_chord_m": wl_cr, "tip_chord_m": wl_ct, "semi_span_m": wl_span, "thickness_ratio": wl_tr,
                "sweep_deg": wl_sweep, "dihedral_deg": -wl_cant, "side": 1, "skin_thickness_m": 0.010},
               [wl_x, side * wl_y, wl_z], rotation=[90.0, 0.0, 0.0])
        winglet_tip_z = wl_z + wl_span
        winglet_tip_x = wl_x + math.tan(math.radians(wl_sweep)) * wl_span + wl_ct + 0.15
        for f_index, y in enumerate((8.0, 12.5, 16.5)):
            s_rel, chord, x_le, z_le = wing_section(y, wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral)
            frac_center, half_x = 0.62, 1.05
            u_a = max(0.0, (frac_center * chord - half_x) / chord)
            u_b = min(1.0, (frac_center * chord + half_x) / chord)
            max_half = max(naca_half_thickness(u, chord, tr) for u in (u_a, u_b, 0.3))
            b.box(f"wing.flap_fairing.{suffix}.{f_index}", f"{suffix.upper()} flap track fairing {f_index + 1}", "wing",
                  "carbon_fiber_epoxy", [2.1, 0.20, 0.38],
                  [x_le + frac_center * chord, side * y, z_le - max_half - 0.04 - 0.19])
    add_te_surface(b, "wing.aileron", "aileron", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 13.8, span - 0.20, 0.70, 0.06,
                   seg_len=0.42, step=0.50)
    add_te_surface(b, "wing.flap_inboard", "inboard flap", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 4.35, 7.65, 1.20, 0.07,
                   seg_len=0.44, step=0.50)
    add_te_surface(b, "wing.flap_outboard", "outboard flap", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 9.0, 11.8, 0.90, 0.06,
                   seg_len=0.42, step=0.50)
    main_wing_ribs(b, "757", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral,
                   [(3.0, 1.50, 4, [3.8, 0.08, 0.42]), (9.2, 1.60, 4, [2.6, 0.07, 0.30]),
                    (15.2, 1.25, 4, [1.5, 0.06, 0.20])], root_y=wing_root_y, thickness_ratio=tr, skin=skin)
    main_wing_spars(b, "757", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.0, span - 0.20, (0.22, 0.68), 0.10, 0.012,
                    root_y=wing_root_y)
    add_wing_spar_flanges(b, "757", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.0, 13.0,
                          (0.22, 0.68), 0.10, root_y=wing_root_y, flange_d=0.036, gap=0.012)
    add_wing_le_stringers(b, "757", wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral,
                          frac=0.12, diameter=0.040)
    add_leading_edge_surfaces(b, "wing.slat_inboard", "inboard leading-edge slat", "wing",
                              "aviation_aluminum_2024_t3", wing_root[0], wing_root[2], wing_root_y, cr, ct, span,
                              sweep, dihedral, 2.8, 7.6, 0.55, 0.10, seg_len=0.44, step=0.50, gap=0.08)
    add_leading_edge_surfaces(b, "wing.slat_outboard", "outboard leading-edge slat", "wing",
                              "aviation_aluminum_2024_t3", wing_root[0], wing_root[2], wing_root_y, cr, ct, span,
                              sweep, dihedral, 8.2, 13.0, 0.55, 0.10, seg_len=0.44, step=0.50, gap=0.08)
    add_upper_wing_panels(b, "wing.spoiler", "upper-surface spoiler", "wing", "aviation_aluminum_2024_t3",
                          wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, tr,
                          5.8, 11.4, 0.80, 0.95, 0.055, seg_len=0.42, step=0.48, gap=0.04)
    add_wing_root_fairings(b, wing_root[0], wing_root[2], wing_root_y, cr, 1.85, 2.005, 5.5, 0.72, 4)

    # Empennage: stabiliser roots start outside the tail shell; the fin root
    # sits above the fuselage and its tip keeps the 13.56 m height envelope.
    stab_root = (41.2, 0.0, 6.10)
    stab_root_y = 1.68
    stab_cr, stab_ct, stab_span, stab_sweep, stab_dih, stab_tr, stab_skin = 4.2, 1.5, 7.2 - stab_root_y, 30.0, 5.0, 0.10, 0.010
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"empennage.hstab.{suffix}", f"{suffix.upper()} horizontal stabiliser", "empennage", "carbon_fiber_epoxy",
               {"root_chord_m": stab_cr, "tip_chord_m": stab_ct, "semi_span_m": stab_span, "thickness_ratio": stab_tr,
                "sweep_deg": stab_sweep, "dihedral_deg": stab_dih, "side": side, "skin_thickness_m": stab_skin},
               [stab_root[0], side * stab_root_y, stab_root[2]])
        for group, ys, zmax, xmax in (("in", (2.2, 3.0, 3.8), 0.22, 1.6), ("out", (4.8, 5.6, 6.4), 0.14, 1.0)):
            for r_index, y in enumerate(ys):
                s_rel, chord, x_le, z_le = wing_section(y, stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct,
                                                        stab_span, stab_sweep, stab_dih)
                half = max(0.02, naca_half_thickness(0.64, chord, stab_tr) - 2.0 * stab_skin - 0.02)
                b.box(f"empennage.hstab_rib_{group}.{suffix}.{r_index}", f"{suffix.upper()} stabiliser {group}board rib {r_index + 1}",
                      "empennage", "carbon_fiber_epoxy", [min(xmax, 0.38 * chord), 0.05, min(zmax, 2.0 * half)],
                      [x_le + 0.45 * chord, side * y, z_le])
    add_te_surface(b, "empennage.elevator", "elevator", "empennage", "aviation_aluminum_2024_t3",
                   stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct, stab_span, stab_sweep, stab_dih,
                   3.2, 6.6, 0.55, 0.09, seg_len=0.42, step=0.46)
    add_stab_spars(b, "757", stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct, stab_span, stab_sweep,
                   stab_dih, (0.18, 0.72), 0.06, 0.010)
    add_te_trim_tabs(b, "empennage.elevator_trim_tab", "elevator trim tab", "empennage",
                     "aviation_aluminum_2024_t3", stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct,
                     stab_span, stab_sweep, stab_dih, 3.2, 0.55, 0.42, 0.08, 0.18, 0.045, tab_gap=0.04)
    fin_root = (39.5, 0.0, 7.52)
    fin_cr, fin_ct, fin_span, fin_sweep, fin_tr, fin_skin = 5.0, 2.2, 13.56 - 7.52 - 0.12, 40.0, 0.08, 0.012
    b.wing("empennage.fin", "Vertical fin torsion box", "empennage", "carbon_fiber_epoxy",
           {"root_chord_m": fin_cr, "tip_chord_m": fin_ct, "semi_span_m": fin_span, "thickness_ratio": fin_tr,
            "sweep_deg": fin_sweep, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": fin_skin},
           fin_root, rotation=[90.0, 0.0, 0.0])
    fin_sweep_t = math.tan(math.radians(fin_sweep))
    for s_index, frac in enumerate((0.24, 0.62)):
        s0, s1 = 0.4, fin_span - 0.45
        p0 = (fin_root[0] + fin_sweep_t * s0 + frac * (fin_cr + (fin_ct - fin_cr) * s0 / fin_span),
              fin_root[1], fin_root[2] + s0)
        p1 = (fin_root[0] + fin_sweep_t * s1 + frac * (fin_cr + (fin_ct - fin_cr) * s1 / fin_span),
              fin_root[1], fin_root[2] + s1)
        b.tube(f"empennage.fin_spar.{s_index}", f"Fin spar {s_index + 1}", "empennage", "carbon_fiber_epoxy",
               p0, p1, 0.08, 0.010)
    b.box("empennage.fin_tip", "Fin tip fairing", "empennage", "carbon_fiber_epoxy",
          [1.4, 0.12, 0.10], [45.55, 0.0, 13.51])
    b.rod("empennage.rudder_actuator", "Rudder actuator", "empennage", "titanium_ti6al4v",
          [43.3, 0.0, 7.2], [44.0, 0.0, 7.2], 0.14)
    add_vertical_te_surface(b, "empennage.rudder", "Rudder", "empennage", "aviation_aluminum_2024_t3",
                            fin_root[0], fin_root[2], fin_cr, fin_ct, fin_span, fin_sweep,
                            0.10, fin_span - 0.45, 0.55, 0.10, seg_len=0.40, step=0.44)
    add_vertical_te_trim_tab(b, "empennage.rudder_trim_tab", "Rudder trim tab", "empennage",
                             "aviation_aluminum_2024_t3", fin_root[0], fin_root[2], fin_cr, fin_ct, fin_span,
                             fin_sweep, 0.10, 0.55, 0.40, 0.08, 0.12, 0.05, tab_gap=0.03)

    # Engines: two underwing turbofans.
    for side, suffix in ((-1, "l"), (1, "r")):
        y_engine = side * 5.70
        z_engine = 2.95
        inlet_x = 13.8838
        engine_common(
            b, f"b752_{suffix}", "propulsion", y_engine, inlet_x, z_engine,
            length=4.8, inlet_d=2.20, outlet_d=1.75, wall=0.020, fan_d=2.02, fan_x=inlet_x + 1.20,
            fan_thickness=0.06, spinner_length=0.85, spinner_end_d=0.52, exhaust_length=2.0, exhaust_end_d=0.55,
            pylon_x=16.6838, pylon_size=(3.2, 0.20, 0.16), pylon_y=0.0, pylon_z=4.10,
            gearbox_size=(0.9, 0.45, 0.42))
        sid = f"b752_{suffix}"
        b.rod(f"propulsion.{sid}.compressor_disk", f"{suffix.upper()} engine compressor disk", "propulsion",
              "titanium_ti6al4v", [16.2838, y_engine, z_engine], [16.5838, y_engine, z_engine], 1.00)
        b.rod(f"propulsion.{sid}.turbine_disk", f"{suffix.upper()} engine turbine disk", "propulsion",
              "titanium_ti6al4v", [17.4838, y_engine, z_engine], [17.7838, y_engine, z_engine], 0.90)
        b.rod(f"propulsion.{sid}.compressor_stage_2", f"{suffix.upper()} engine second compressor stage", "propulsion",
              "titanium_ti6al4v", [16.7838, y_engine, z_engine], [17.0838, y_engine, z_engine], 0.94)
        b.rod(f"propulsion.{sid}.turbine_stage_2", f"{suffix.upper()} engine second turbine stage", "propulsion",
              "titanium_ti6al4v", [17.9838, y_engine, z_engine], [18.2338, y_engine, z_engine], 0.84)

    # Landing gear: nose gear (2 wheels), two main legs (2 wheels each).
    nose_wheel = wheel_params(0.92, 0.30, 0.52, 0.36, 0.16, 0.035, 0.24, 0.18, 8, 0.035, 0.06)
    b.wheel("landing_gear.nose_wheel", "Nose gear wheel pair", "landing_gear", nose_wheel,
            [4.5, -0.27, 0.46], count=2, offset=[0.0, 0.54, 0.0], material_id="rubber_tire")
    b.rod("landing_gear.nose_strut", "Nose gear strut", "landing_gear", "aviation_aluminum_7075_t6",
          [4.5, 0.0, 2.75], [4.5, 0.0, 0.62], 0.22)
    b.rod("landing_gear.nose_axle", "Nose gear axle stubs", "landing_gear", "steel_1018_nominal",
          [4.5, -0.60, 0.46], [4.5, -0.44, 0.46], 0.12, count=2, offset=[0.0, 1.04, 0.0])
    b.box("landing_gear.nose_torque_link", "Nose gear torque link", "landing_gear", "aviation_aluminum_7075_t6",
          [0.12, 0.10, 0.62], [4.325, 0.0, 1.42])
    b.tube("landing_gear.nose_drag_brace", "Nose gear drag brace", "landing_gear", "aviation_aluminum_7075_t6",
           [4.346, 0.0, 2.397], [3.30, 0.0, 3.05], 0.11, 0.014)
    b.box("landing_gear.nose_door_l", "Nose gear door left", "landing_gear", "carbon_fiber_epoxy",
          [1.7, 0.52, 0.05], [4.1, -0.85, 3.45])
    b.box("landing_gear.nose_door_r", "Nose gear door right", "landing_gear", "carbon_fiber_epoxy",
          [1.7, 0.52, 0.05], [4.1, 0.85, 3.45])
    main_wheel = wheel_params(1.10, 0.36, 0.60, 0.42, 0.18, 0.040, 0.30, 0.22, 10, 0.040, 0.08)
    for side, suffix in ((-1, "l"), (1, "r")):
        y_gear = side * 3.25
        b.wheel(f"landing_gear.main_wheels.{suffix}", f"{suffix.upper()} main gear wheel pair", "landing_gear",
                main_wheel, [21.0, y_gear, 0.55], count=2, offset=[1.4, 0.0, 0.0], material_id="rubber_tire")
        b.rod(f"landing_gear.main_strut.{suffix}", f"{suffix.upper()} main gear strut", "landing_gear",
              "aviation_aluminum_7075_t6", [21.7, y_gear, 3.35], [21.7, y_gear, 0.90], 0.28)
        b.box(f"landing_gear.main_bogie.{suffix}", f"{suffix.upper()} main gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [2.05, 0.26, 0.22], [21.7, side * 3.60, 0.55])
        b.rod(f"landing_gear.main_axle.{suffix}", f"{suffix.upper()} main gear axle stubs", "landing_gear",
              "steel_1018_nominal", [21.0, side * 3.05, 0.55], [21.0, side * 2.85, 0.55], 0.14,
              count=2, offset=[1.4, 0.0, 0.0])
        b.tube(f"landing_gear.main_drag_brace.{suffix}", f"{suffix.upper()} main gear drag brace", "landing_gear",
               "aviation_aluminum_7075_t6", [21.94, y_gear, 3.03], [22.9, y_gear, 3.75], 0.13, 0.016)
        b.tube(f"landing_gear.main_side_brace.{suffix}", f"{suffix.upper()} main gear side brace", "landing_gear",
               "aviation_aluminum_7075_t6", [21.7, side * 3.03, 2.668], [21.7, side * 1.75, 3.35], 0.12, 0.016)
        b.box(f"landing_gear.main_torque_link.{suffix}", f"{suffix.upper()} main gear torque link", "landing_gear",
              "aviation_aluminum_7075_t6", [0.14, 0.12, 0.78], [21.485, y_gear, 1.55])
        b.box(f"landing_gear.main_door.{suffix}", f"{suffix.upper()} main gear door", "landing_gear",
              "carbon_fiber_epoxy", [2.6, 0.62, 0.05], [21.7, side * 2.15, 3.42])
        b.box(f"landing_gear.main_brake.{suffix}", f"{suffix.upper()} main gear brake assembly", "landing_gear",
              "steel_1018_nominal", [0.20, 0.14, 0.24], [21.7, y_gear, 0.55])
    b.rod("landing_gear.nose_shimmy_damper", "Nose gear shimmy damper", "landing_gear",
          "titanium_ti6al4v", [4.5, 0.115, 1.85], [4.5, 0.65, 1.85], 0.06)
    b.rod("landing_gear.nose_steering_actuator", "Nose gear steering actuator", "landing_gear",
          "titanium_ti6al4v", [4.5, -0.55, 2.40], [4.5, -0.115, 2.40], 0.07)

    # Windows, doors, and cockpit glazing: thin plates tangent to the elliptical shell.
    for side, suffix in ((-1, "l"), (1, "r")):
        p_win, r_win = fuselage_side_mount(1.85, 2.005, 5.5, 6.15, side, 0.02, 0.025)
        b.box(f"fuselage.cabin_window.{suffix}", f"{suffix.upper()} cabin window row", "fuselage", "glass_laminated",
              [0.27, 0.025, 0.36], [7.0, p_win[0], p_win[1]], rotation=r_win, count=36, offset=[0.82, 0.0, 0.0])
        p_door, r_door = fuselage_side_mount(1.85, 2.005, 5.5, 5.76, side, 0.08, 0.05)
        b.box(f"fuselage.passenger_door.{suffix}", f"{suffix.upper()} passenger doors", "fuselage", "aluminum_6061_t6",
              [0.95, 0.05, 1.50], [6.3, p_door[0], p_door[1]], rotation=r_door, count=4, offset=[11.0, 0.0, 0.0])
        p_cargo, r_cargo = fuselage_side_mount(1.85, 2.005, 5.5, 4.30, side, 0.08, 0.05)
        b.box(f"payload.cargo_door.{suffix}", f"{suffix.upper()} cargo doors", "payload", "aluminum_6061_t6",
              [1.30, 0.05, 0.85], [9.0, p_cargo[0], p_cargo[1]], rotation=r_cargo, count=2, offset=[18.0, 0.0, 0.0])
        # Six-pane flight-deck glazing follows the rounded nose surface.
        for pane_id, pane_name, px, pz, pane_size in (
            ("cockpit_side_window", "forward side window", 4.35, 6.30, [0.64, 0.04, 0.46]),
            ("cockpit_window_aft", "aft side window", 5.00, 6.30, [0.46, 0.04, 0.38]),
            ("windshield", "windshield", 3.75, 6.95, [0.52, 0.04, 0.42]),
        ):
            local_hw, local_hh = nose_half_at(px, nose_len, 0.30, 0.30, hw, hh)
            p_g, r_g = fuselage_side_mount(local_hw, local_hh, zc, pz, side, 0.14, 0.04)
            b.box(f"fuselage.{pane_id}.{suffix}", f"{suffix.upper()} cockpit {pane_name}", "fuselage",
                  "glass_laminated", pane_size, [px, p_g[0], p_g[1]], rotation=r_g)
    p_svc, r_svc = fuselage_side_mount(1.85, 2.005, 5.5, 5.76, -1, 0.08, 0.05)
    b.box("fuselage.door_1l", "Forward left service door", "fuselage", "aluminum_6061_t6", [0.86, 0.05, 1.30],
          [7.4, p_svc[0], p_svc[1]], rotation=r_svc)

    # Cabin: 200 seats (32 premium + 168 economy), floor beams, frames, bins, galleys, lavatories.
    floor_z = 5.0
    add_seat_block(b, "premium", 7.2, [-1.05, -0.50, 0.50, 1.05], 8, 1.05, floor_z, 0.52, "seat_foam")
    add_seat_block(b, "economy", 17.0, [-1.19, -0.72, -0.25, 0.25, 0.72, 1.19], 28, 0.78, floor_z, 0.44, "seat_foam")
    b.box("cabin.floor_beam", "Cabin floor beam", "cabin", "carbon_fiber_epoxy", [0.10, 3.30, 0.14],
          [6.0, 0.0, 4.93], count=41, offset=[0.85, 0.0, 0.0])
    for side, suffix in ((-1, "l"), (1, "r")):
        b.box(f"cabin.frame.{suffix}", f"{suffix.upper()} cabin frame", "cabin", "aviation_aluminum_2024_t3",
              [0.08, 0.08, 0.80], [6.6, side * 1.50, 5.45], count=20, offset=[1.72, 0.0, 0.0])
        b.box(f"cabin.overhead_bin.{suffix}", f"{suffix.upper()} overhead bin", "cabin", "carbon_fiber_epoxy",
              [1.40, 0.20, 0.22], [8.0, side * 1.12, 6.86], count=14, offset=[2.20, 0.0, 0.0])
    b.box("cabin.galley_fwd_l", "Forward galley left", "cabin", "carbon_fiber_epoxy", [0.8, 0.7, 1.55],
          [6.15, -0.85, 5.95])
    b.box("cabin.galley_fwd_r", "Forward galley right", "cabin", "carbon_fiber_epoxy", [0.8, 0.7, 1.55],
          [6.15, 0.85, 5.95])
    b.box("cabin.lavatory_aft_l", "Aft lavatory left", "cabin", "carbon_fiber_epoxy", [0.85, 0.7, 1.50],
          [39.35, -1.05, 5.92])
    b.box("cabin.lavatory_aft_r", "Aft lavatory right", "cabin", "carbon_fiber_epoxy", [0.85, 0.7, 1.50],
          [39.35, 1.05, 5.92])
    b.box("cabin.ceiling", "Cabin ceiling panel", "cabin", "carbon_fiber_epoxy", [30.0, 1.2, 0.03],
          [23.0, 0.0, 7.10])

    # Payload: 24 loaded cargo containers and barriers.
    b.box("payload.cargo_container_l", "Lower-hold loaded container left", "payload", "aluminum_6061_t6",
          [0.55, 0.42, 0.34], [9.5, -0.70, 4.25], count=12, offset=[2.50, 0.0, 0.0])
    b.box("payload.cargo_container_r", "Lower-hold loaded container right", "payload", "aluminum_6061_t6",
          [0.55, 0.42, 0.34], [9.5, 0.70, 4.25], count=12, offset=[2.50, 0.0, 0.0])
    b.box("payload.cargo_barrier_fwd", "Forward cargo barrier", "payload", "carbon_fiber_epoxy",
          [0.08, 2.10, 0.10], [8.75, 0.0, 4.32])
    b.box("payload.cargo_barrier_aft", "Aft cargo barrier", "payload", "carbon_fiber_epoxy",
          [0.08, 2.10, 0.10], [38.45, 0.0, 4.32])

    # Systems: avionics, packs, oxygen, hydraulics, electrics, actuators, fuel, APU, antennas.
    for i, x in enumerate((2.3, 2.9, 3.5)):
        b.box(f"systems.avionics_rack.{i}", f"Avionics rack {i + 1}", "systems", "aluminum_6061_t6",
              [0.42, 0.72, 0.72], [x, 0.0, 5.65])
    b.box("systems.air_conditioning_pack_l", "Air-conditioning pack left", "systems", "aluminum_6061_t6",
          [0.85, 0.62, 0.50], [8.2, -0.55, 4.15])
    b.box("systems.air_conditioning_pack_r", "Air-conditioning pack right", "systems", "aluminum_6061_t6",
          [0.85, 0.62, 0.50], [8.2, 0.55, 4.15])
    for side, suffix in ((-1, "l"), (1, "r")):
        b.rod(f"systems.oxygen_bottle.{suffix}", f"{suffix.upper()} oxygen bottle", "systems", "titanium_ti6al4v",
              [10.5, side * 0.72, 4.50], [11.6, side * 0.72, 4.50], 0.22)
        b.tube(f"systems.hydraulic_line.{suffix}", f"{suffix.upper()} hydraulic line", "systems", "titanium_ti6al4v",
               [6.5, side * 0.45, 4.50], [22.0, side * 0.45, 4.50], 0.05, 0.008)
        b.box(f"systems.electrical_tray.{suffix}", f"{suffix.upper()} electrical tray", "systems", "aluminum_6061_t6",
              [12.0, 0.35, 0.08], [18.0, side * 1.05, 4.58])
        b.tube(f"systems.wiring.{suffix}", f"{suffix.upper()} wiring harness", "systems", "copper_wire",
               [8.0, side * 0.90, 4.66], [30.0, side * 0.90, 4.66], 0.028, 0.006)
        b.tube(f"systems.fuel_line.{suffix}", f"{suffix.upper()} wing fuel line", "systems", "titanium_ti6al4v",
               [19.555, side * 8.4, 4.00], [19.555, side * 8.4, 4.45], 0.045, 0.008)
        b.tube(f"systems.fuel_vent.{suffix}", f"{suffix.upper()} wing fuel vent", "systems", "titanium_ti6al4v",
               [23.559, side * 12.0, 5.20], [24.359, side * 12.0, 5.20], 0.032, 0.006)
        b.tube(f"systems.fuel_tank.{suffix}", f"{suffix.upper()} wing fuel tank bladder", "systems", "carbon_fiber_epoxy",
               [18.954, side * 7.75, 4.878], [20.073, side * 8.95, 4.878], 0.36, 0.008)
        b.rod(f"systems.flight_control_actuator_wing.{suffix}", f"{suffix.upper()} wing flight-control actuator",
              "systems", "titanium_ti6al4v", [20.430, side * 6.5, 4.35], [21.230, side * 6.5, 4.35], 0.12)
        b.rod(f"systems.flight_control_actuator_stab.{suffix}", f"{suffix.upper()} stabiliser actuator",
              "systems", "titanium_ti6al4v", [41.5, side * 2.50, 5.75], [42.2, side * 2.50, 5.75], 0.10)
    b.fuselage("systems.apu", "Auxiliary power unit shell", "systems", "titanium_ti6al4v",
               {"length_m": 1.2, "start_width_m": 0.75, "start_height_m": 0.75,
                "end_width_m": 0.56, "end_height_m": 0.56, "wall_thickness_m": 0.015}, [45.2, 0.0, 5.5])
    b.tube("systems.apu_exhaust", "APU exhaust tube", "systems", "titanium_ti6al4v",
           [46.7, 0.0, 5.0], [47.2, 0.0, 5.0], 0.18, 0.012)
    for i, x in enumerate((12.0, 25.5, 33.0)):
        b.box(f"systems.antenna.{i}", f"Fuselage antenna {i + 1}", "systems", "aluminum_6061_t6",
              [0.26, 0.04, 0.24], [x, 0.0, 7.635])
    b.box("systems.lithium_battery", "Main aircraft battery", "systems", "lithium_ion_cell",
          [0.55, 0.40, 0.30], [3.75, 0.0, 4.95])
    b.box("systems.electrical_bus_l", "Left main electrical bus", "systems", "copper_wire",
          [0.35, 0.12, 0.08], [10.8, -0.90, 4.56])
    b.box("systems.electrical_bus_r", "Right main electrical bus", "systems", "copper_wire",
          [0.35, 0.12, 0.08], [10.8, 0.90, 4.56])

    # Fuselage stringers, exterior lights, probes, and weather radar.
    for suffix, side in (("l", -1), ("r", 1)):
        for row, (yoff, zrow) in enumerate(((0.35, 7.40), (0.65, 7.325))):
            b.rod(f"fuselage.stringer.{suffix}.{row}", f"{suffix.upper()} crown stringer {row + 1}", "fuselage",
                  "aviation_aluminum_2024_t3", [6.0, side * yoff, zrow], [39.5, side * yoff, zrow], 0.035)
        b.box(f"fuselage.nav_light.{suffix}", f"{suffix.upper()} wingtip navigation light", "fuselage",
              "glass_laminated", [0.18, 0.12, 0.14], [winglet_tip_x, side * (19.025 - 0.06), winglet_tip_z - 0.04])
        p_pitot, _ = fuselage_side_mount(*nose_half_at(4.0, nose_len, 0.30, 0.30, hw, hh), zc, 5.40, side, 0.0, 0.0)
        b.rod(f"fuselage.pitot.{suffix}", f"{suffix.upper()} pitot probe", "fuselage", "titanium_ti6al4v",
              [4.0, p_pitot[0] + side * 0.03, 5.40], [4.0, p_pitot[0] + side * 0.28, 5.40], 0.025)
        p_static, r_static = fuselage_side_mount(*nose_half_at(3.2, nose_len, 0.30, 0.30, hw, hh), zc, 5.50, side, 0.06, 0.03)
        b.box(f"fuselage.static_port.{suffix}", f"{suffix.upper()} static pressure port", "fuselage",
              "aluminum_6061_t6", [0.10, 0.03, 0.10], [3.2, p_static[0], p_static[1]], rotation=r_static)
        p_aoa, _ = fuselage_side_mount(*nose_half_at(2.7, nose_len, 0.30, 0.30, hw, hh), zc, 5.90, side, 0.04, 0.0)
        b.rod(f"fuselage.aoa_vane.{suffix}", f"{suffix.upper()} angle-of-attack vane", "fuselage",
              "titanium_ti6al4v", [2.7, p_aoa[0], 5.90], [2.7, p_aoa[0] + side * 0.18, 5.90], 0.022)
    tail_t = (45.0 - 40.5) / tail_len
    tail_top = zc + tail_profile_wh(tail_t, 0.30, 0.45, hw, hh)[1] / 2.0
    b.box("fuselage.tail_light", "White tail navigation light", "fuselage", "glass_laminated",
          [0.16, 0.12, 0.08], [45.0, 0.0, tail_top + 0.12])
    b.box("fuselage.beacon_top", "Upper anti-collision beacon", "fuselage", "glass_laminated",
          [0.22, 0.14, 0.10], [14.0, 0.0, 7.57])
    b.box("fuselage.beacon_bottom", "Lower anti-collision beacon", "fuselage", "glass_laminated",
          [0.20, 0.14, 0.10], [30.0, 0.0, 3.43])
    b.box("systems.weather_radar", "Nose weather radar", "systems", "aluminum_6061_t6",
          [0.50, 0.44, 0.36], [1.48, 0.0, 5.50])

    # Phase 2 qualification bracket: a real mounting plate inside the cabin floor region.
    b.add("cabin.mounting_plate", "Mounting plate bracket", "cabin", "plate", "steel_1018_nominal",
          dict(PLATE_BRACKET_PARAMS), position=[20.0, -0.04, 4.94], part_number="B752-PLT-001")
    add_757_phase3(b)
    add_air_detail_components(b, ["propulsion.b752_l", "propulsion.b752_r"],
                              [("landing_gear.nose_hub_bearing", "landing_gear.nose_wheel"),
                               ("landing_gear.main_hub_bearing.l", "landing_gear.main_wheels.l"),
                               ("landing_gear.main_hub_bearing.r", "landing_gear.main_wheels.r")])

    return b.to_spec()


# ---------------------------------------------------------------------------
# Airbus A380-800 concept
# ---------------------------------------------------------------------------

def build_a380() -> dict[str, Any]:
    L, W, H = 72.72, 79.75, 24.09
    b = AssemblyBuilder("A388", "airbus-a380-800-concept", "Airbus A380-800 concept assembly",
                        "Preliminary, to-scale 4-engine double-deck wide-body airliner concept: fuselage shells, swept "
                        "wings, empennage, four engines, 22-wheel landing gear, two-deck windows, doors, 555 seats, "
                        "cargo, and systems. Concept geometry for the loop engine; not OEM data and not airworthy.",
                        (L, W, H), 575000.0)

    # Fuselage: z centreline = 10.0 m; nose x = 0, tail x = 72.72 m.
    # Rounded ogive nose and smooth tail cone replace the old straight cones.
    zc = 10.0
    hw, hh = 3.57, 4.205  # half-width and half-height
    nose_len, tail_len = 10.0, 16.72
    nose_stations = [(i / 8.0, *nose_profile_wh(i / 8.0, 0.50, 0.60, hw, hh, 1.55)) for i in range(9)]
    add_stationed_fuselage(b, "fuselage.nose", "Rounded nose and radome shell", 0.0, nose_len, zc,
                           nose_stations, 0.035, mode="first")
    b.fuselage("fuselage.cabin_forward", "Forward double-deck barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 23.0, "start_width_m": 2.0 * hw, "start_height_m": 2.0 * hh,
                "end_width_m": 2.0 * hw, "end_height_m": 2.0 * hh, "wall_thickness_m": 0.035}, [10.0, 0.0, zc])
    b.fuselage("fuselage.cabin_aft", "Aft double-deck barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 23.0, "start_width_m": 2.0 * hw, "start_height_m": 2.0 * hh,
                "end_width_m": 2.0 * hw * 0.985, "end_height_m": 2.0 * hh * 0.985, "wall_thickness_m": 0.035}, [33.0, 0.0, zc])
    tail_stations = [(i / 9.0, *tail_profile_wh(i / 9.0, 0.60, 0.80, hw * 0.985, hh * 0.985)) for i in range(10)]
    add_stationed_fuselage(b, "fuselage.tail", "Smooth tail cone and APU bay shell", 56.0, tail_len, zc,
                           tail_stations, 0.030, mode="last")
    fairing_stations = [(0.0, 0.40, 0.10), (0.18, 2.60, 0.46), (0.50, 3.00, 0.56),
                        (0.82, 2.60, 0.46), (1.0, 0.40, 0.10)]
    add_stationed_fuselage(b, "fuselage.wing_body_fairing", "Streamlined wing-body fairing", 21.0, 12.0,
                           5.49, fairing_stations, 0.030, mode="first")
    b.box("fuselage.dorsal_fin_fairing", "Dorsal fin fairing", "fuselage", "carbon_fiber_epoxy",
          [5.0, 0.4, 0.45], [54.0, 0.0, 14.44])

    # Wings. The root starts outboard of the fuselage shell and the tip keeps
    # the 79.75 m envelope; ribs, spars, and trailing-edge surfaces stay clear.
    wing_root = (27.0, 0.0, 7.60)
    wing_root_y = 3.38
    cr, ct = 16.5, 4.0
    sweep, dihedral, tr, skin = 33.0, 5.5, 0.12, 0.018
    # Upper and lower tapered wingtip fences replace the old tip boxes. The main
    # wing tip stops just short of the 79.75 m envelope to leave room for fence thickness.
    wf_cr, wf_ct, wf_tr, wf_up, wf_dn, wf_sweep = 1.20, 0.50, 0.07, 0.80, 0.65, 38.0
    wf_half_y = 0.5 * wf_tr * wf_cr
    wing_tip_y = 39.875 - 2.0 * wf_half_y - 0.012
    span = wing_tip_y - wing_root_y
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"wing.{suffix}", f"{suffix.upper()} wing torsion box", "wing", "carbon_fiber_epoxy",
               {"root_chord_m": cr, "tip_chord_m": ct, "semi_span_m": span, "thickness_ratio": tr,
                "sweep_deg": sweep, "dihedral_deg": dihedral, "side": side, "skin_thickness_m": skin},
               [wing_root[0], side * wing_root_y, wing_root[2]])
        _, tip_c, tip_x, tip_z = wing_section(span, wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral)
        wf_x = tip_x + tip_c - wf_cr
        wf_y = wing_tip_y + wf_half_y + 0.012
        wf_z = tip_z + 0.5 * tr * tip_c
        for part, z_part, span_part, rot_x in (("wingtip_fairing", wf_z, wf_up, 90.0), ("wingtip_lower", wf_z - tr * tip_c, wf_dn, -90.0)):
            b.wing(f"wing.{part}.{suffix}", f"{suffix.upper()} {'upper' if rot_x > 0 else 'lower'} wingtip fence", "wing",
                   "carbon_fiber_epoxy", {"root_chord_m": wf_cr, "tip_chord_m": wf_ct, "semi_span_m": span_part,
                    "thickness_ratio": wf_tr, "sweep_deg": wf_sweep, "dihedral_deg": 0.0, "side": 1,
                    "skin_thickness_m": 0.010}, [wf_x, side * wf_y, z_part], rotation=[rot_x, 0.0, 0.0])
        wingtip_x = wf_x + math.tan(math.radians(wf_sweep)) * wf_up + wf_ct + 0.20
        wingtip_z = wf_z + wf_up
        for f_index, y in enumerate((10.0, 16.5, 23.0, 29.0)):
            s_rel, chord, x_le, z_le = wing_section(y, wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral)
            frac_center, half_x = 0.62, 1.50
            u_a = max(0.0, (frac_center * chord - half_x) / chord)
            u_b = min(1.0, (frac_center * chord + half_x) / chord)
            max_half = max(naca_half_thickness(u, chord, tr) for u in (u_a, u_b, 0.3))
            b.box(f"wing.flap_track_fairing.{suffix}.{f_index}", f"{suffix.upper()} flap track fairing {f_index + 1}",
                  "wing", "carbon_fiber_epoxy", [3.0, 0.26, 0.48],
                  [x_le + frac_center * chord, side * y, z_le - max_half - 0.05 - 0.24])
    add_te_surface(b, "wing.aileron_inboard", "inboard aileron", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 29.5, 32.5, 0.90, 0.08,
                   seg_len=0.46, step=0.52)
    add_te_surface(b, "wing.aileron_outboard", "outboard aileron", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 33.3, span - 0.20, 0.70, 0.06,
                   seg_len=0.44, step=0.50)
    add_te_surface(b, "wing.flap_inboard", "inboard flap", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 9.2, 14.8, 1.90, 0.08,
                   seg_len=0.48, step=0.54)
    add_te_surface(b, "wing.flap_outboard", "outboard flap", "wing", "aviation_aluminum_2024_t3",
                   wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, 23.5, 28.5, 1.30, 0.07,
                   seg_len=0.46, step=0.52)
    main_wing_ribs(b, "a380", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral,
                   [(6.0, 2.80, 4, [6.8, 0.10, 0.72]), (17.0, 2.80, 4, [4.8, 0.10, 0.48]),
                    (28.0, 2.80, 4, [3.2, 0.08, 0.30])], root_y=wing_root_y, thickness_ratio=tr, skin=skin)
    main_wing_spars(b, "a380", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.5, span - 0.20, (0.22, 0.68), 0.10, 0.012,
                    root_y=wing_root_y)
    add_wing_spar_flanges(b, "a380", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.5, 24.0,
                          (0.22, 0.68), 0.10, root_y=wing_root_y, flange_d=0.040, gap=0.012)
    add_wing_le_stringers(b, "a380", wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral,
                          frac=0.12, diameter=0.046)
    add_leading_edge_surfaces(b, "wing.slat_inboard", "inboard leading-edge slat", "wing",
                              "aviation_aluminum_2024_t3", wing_root[0], wing_root[2], wing_root_y, cr, ct, span,
                              sweep, dihedral, 4.8, 13.5, 0.75, 0.12, seg_len=0.48, step=0.54, gap=0.10)
    add_leading_edge_surfaces(b, "wing.slat_outboard", "outboard leading-edge slat", "wing",
                              "aviation_aluminum_2024_t3", wing_root[0], wing_root[2], wing_root_y, cr, ct, span,
                              sweep, dihedral, 14.2, 28.5, 0.75, 0.12, seg_len=0.48, step=0.54, gap=0.10)
    add_upper_wing_panels(b, "wing.spoiler", "upper-surface spoiler", "wing", "aviation_aluminum_2024_t3",
                          wing_root[0], wing_root[2], wing_root_y, cr, ct, span, sweep, dihedral, tr,
                          15.2, 28.0, 0.80, 1.20, 0.06, seg_len=0.48, step=0.54, gap=0.08)
    add_wing_root_fairings(b, wing_root[0], wing_root[2], wing_root_y, cr, 3.57, 4.205, 10.0, 1.40, 5)

    # Empennage: stabiliser roots start outside the tail shell; the fin root
    # sits above the fuselage and its tip keeps the 24.09 m height envelope.
    stab_root = (61.0, 0.0, 11.90)
    stab_root_y = 2.23
    stab_cr, stab_ct, stab_span, stab_sweep, stab_dih, stab_tr, stab_skin = 5.6, 2.0, 14.8 - stab_root_y, 32.0, 6.0, 0.10, 0.012
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"empennage.hstab.{suffix}", f"{suffix.upper()} horizontal stabiliser", "empennage", "carbon_fiber_epoxy",
               {"root_chord_m": stab_cr, "tip_chord_m": stab_ct, "semi_span_m": stab_span, "thickness_ratio": stab_tr,
                "sweep_deg": stab_sweep, "dihedral_deg": stab_dih, "side": side, "skin_thickness_m": stab_skin},
               [stab_root[0], side * stab_root_y, stab_root[2]])
        for group, ys, zmax, xmax in (("in", (2.8, 3.6, 4.4), 0.30, 2.2), ("out", (8.5, 10.3, 12.1), 0.20, 1.4)):
            for r_index, y in enumerate(ys):
                s_rel, chord, x_le, z_le = wing_section(y, stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct,
                                                        stab_span, stab_sweep, stab_dih)
                half = max(0.02, naca_half_thickness(0.64, chord, stab_tr) - 2.0 * stab_skin - 0.02)
                b.box(f"empennage.hstab_rib_{group}.{suffix}.{r_index}", f"{suffix.upper()} stabiliser {group}board rib {r_index + 1}",
                      "empennage", "carbon_fiber_epoxy", [min(xmax, 0.38 * chord), 0.07, min(zmax, 2.0 * half)],
                      [x_le + 0.45 * chord, side * y, z_le])
    add_te_surface(b, "empennage.elevator", "elevator", "empennage", "aviation_aluminum_2024_t3",
                   stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct, stab_span, stab_sweep, stab_dih,
                   6.5, 13.1, 0.50, 0.06, seg_len=0.48, step=0.54)
    add_stab_spars(b, "a380", stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct, stab_span, stab_sweep,
                   stab_dih, (0.18, 0.72), 0.08, 0.012)
    add_te_trim_tabs(b, "empennage.elevator_trim_tab", "elevator trim tab", "empennage",
                     "aviation_aluminum_2024_t3", stab_root[0], stab_root[2], stab_root_y, stab_cr, stab_ct,
                     stab_span, stab_sweep, stab_dih, 6.5, 0.50, 0.48, 0.10, 0.22, 0.05, tab_gap=0.05)
    fin_root = (58.0, 0.0, 13.75)
    fin_cr, fin_ct, fin_span, fin_sweep, fin_tr, fin_skin = 7.6, 2.6, 24.09 - 13.75 - 0.14, 40.0, 0.08, 0.016
    b.wing("empennage.fin", "Vertical fin torsion box", "empennage", "carbon_fiber_epoxy",
           {"root_chord_m": fin_cr, "tip_chord_m": fin_ct, "semi_span_m": fin_span, "thickness_ratio": fin_tr,
            "sweep_deg": fin_sweep, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": fin_skin},
           fin_root, rotation=[90.0, 0.0, 0.0])
    fin_sweep_t = math.tan(math.radians(fin_sweep))
    for s_index, frac in enumerate((0.24, 0.62)):
        s0, s1 = 0.5, fin_span - 0.50
        p0 = (fin_root[0] + fin_sweep_t * s0 + frac * (fin_cr + (fin_ct - fin_cr) * s0 / fin_span),
              fin_root[1], fin_root[2] + s0)
        p1 = (fin_root[0] + fin_sweep_t * s1 + frac * (fin_cr + (fin_ct - fin_cr) * s1 / fin_span),
              fin_root[1], fin_root[2] + s1)
        b.tube(f"empennage.fin_spar.{s_index}", f"Fin spar {s_index + 1}", "empennage", "carbon_fiber_epoxy",
               p0, p1, 0.12, 0.015)
    b.box("empennage.fin_tip", "Fin tip fairing", "empennage", "carbon_fiber_epoxy",
          [1.6, 0.16, 0.12], [67.86, 0.0, 24.03])
    b.rod("empennage.rudder_actuator", "Rudder actuator", "empennage", "titanium_ti6al4v",
          [63.8, 0.0, 13.40], [64.8, 0.0, 13.40], 0.18)
    add_vertical_te_surface(b, "empennage.rudder", "Rudder", "empennage", "aviation_aluminum_2024_t3",
                            fin_root[0], fin_root[2], fin_cr, fin_ct, fin_span, fin_sweep,
                            0.10, fin_span - 0.50, 0.65, 0.12, seg_len=0.48, step=0.54, gap=0.10)
    add_vertical_te_trim_tab(b, "empennage.rudder_trim_tab", "Rudder trim tab", "empennage",
                             "aviation_aluminum_2024_t3", fin_root[0], fin_root[2], fin_cr, fin_ct, fin_span,
                             fin_sweep, 0.10, 0.65, 0.48, 0.10, 0.12, 0.06, tab_gap=0.03)

    # Engines: four underwing turbofans.
    engine_specs = [("inboard_l", -12.5, 7.45), ("inboard_r", 12.5, 7.45), ("outboard_l", -24.5, 7.00), ("outboard_r", 24.5, 7.00)]
    for sid, y_engine, z_engine in engine_specs:
        side = -1 if y_engine < 0 else 1
        eng_dx = wing_aft_shift(y_engine, 3.38, 33.0)
        inlet_x = 8.80 + eng_dx
        engine_common(
            b, f"a388_{sid}", "propulsion", y_engine, inlet_x, z_engine,
            length=7.0, inlet_d=3.10, outlet_d=2.60, wall=0.025, fan_d=2.80, fan_x=9.90 + eng_dx,
            fan_thickness=0.04, spinner_length=0.95, spinner_end_d=0.62, exhaust_length=2.4, exhaust_end_d=0.80,
            pylon_x=16.0 + eng_dx, pylon_size=(6.0, 0.22, 0.40), pylon_y=0.0,
            pylon_z=z_engine + 1.63,
            gearbox_size=(1.10, 0.55, 0.48))
        sid = f"a388_{sid}"
        b.rod(f"propulsion.{sid}.compressor_disk", f"{sid.replace('_', ' ').title()} compressor disk", "propulsion",
              "titanium_ti6al4v", [11.50 + eng_dx, y_engine, z_engine], [11.90 + eng_dx, y_engine, z_engine], 1.50)
        b.rod(f"propulsion.{sid}.turbine_disk", f"{sid.replace('_', ' ').title()} turbine disk", "propulsion",
              "titanium_ti6al4v", [13.60 + eng_dx, y_engine, z_engine], [14.00 + eng_dx, y_engine, z_engine], 1.35)
        b.rod(f"propulsion.{sid}.compressor_stage_2", f"{sid.replace('_', ' ').title()} second compressor stage", "propulsion",
              "titanium_ti6al4v", [12.10 + eng_dx, y_engine, z_engine], [12.50 + eng_dx, y_engine, z_engine], 1.42)
        b.rod(f"propulsion.{sid}.turbine_stage_2", f"{sid.replace('_', ' ').title()} second turbine stage", "propulsion",
              "titanium_ti6al4v", [14.20 + eng_dx, y_engine, z_engine], [14.60 + eng_dx, y_engine, z_engine], 1.26)

    # Landing gear: 22 wheels = 2 nose + 8 wing + 12 body.
    nose_wheel = wheel_params(1.12, 0.42, 0.60, 0.40, 0.18, 0.035, 0.34, 0.24, 10, 0.05, 0.10)
    b.wheel("landing_gear.nose_wheels", "Nose gear wheel pair", "landing_gear", nose_wheel,
            [5.5, -0.39, 0.56], count=2, offset=[0.0, 0.78, 0.0], material_id="rubber_tire")
    b.rod("landing_gear.nose_strut", "Nose gear strut", "landing_gear", "aviation_aluminum_7075_t6",
          [5.5, 0.0, 4.30], [5.5, 0.0, 0.74], 0.28)
    b.rod("landing_gear.nose_axle", "Nose gear axle stubs", "landing_gear", "steel_1018_nominal",
          [5.5, 0.62, 0.56], [5.5, 0.80, 0.56], 0.15, count=2, offset=[0.0, -1.42, 0.0])
    b.box("landing_gear.nose_torque_link", "Nose gear torque link", "landing_gear", "aviation_aluminum_7075_t6",
          [0.15, 0.12, 0.85], [5.28, 0.0, 2.05])
    b.tube("landing_gear.nose_drag_brace", "Nose gear drag brace", "landing_gear", "aviation_aluminum_7075_t6",
           [5.251, 0.0, 3.713], [4.15, 0.0, 5.10], 0.14, 0.018)
    b.box("landing_gear.nose_door_l", "Nose gear door left", "landing_gear", "carbon_fiber_epoxy",
          [2.0, 0.72, 0.06], [5.0, -1.15, 5.72])
    b.box("landing_gear.nose_door_r", "Nose gear door right", "landing_gear", "carbon_fiber_epoxy",
          [2.0, 0.72, 0.06], [5.0, 1.15, 5.72])
    main_wheel = wheel_params(1.40, 0.50, 0.75, 0.50, 0.22, 0.040, 0.42, 0.30, 12, 0.06, 0.12)
    # Body gear: two legs, each with 3 axles x 2 wheels = 6 wheels.
    for side, suffix in ((-1, "l"), (1, "r")):
        y0 = side * 3.1
        y_pair_start = y0 - 0.50
        for axle_index, axle_x in enumerate((21.55, 23.0, 24.45)):
            b.wheel(f"landing_gear.body_wheels.{suffix}.{axle_index}", f"{suffix.upper()} body gear wheel pair {axle_index + 1}",
                    "landing_gear", main_wheel, [axle_x, y_pair_start, 0.70], count=2, offset=[0.0, 1.0, 0.0],
                    material_id="rubber_tire")
            b.rod(f"landing_gear.body_axle.{suffix}.{axle_index}", f"{suffix.upper()} body gear axle {axle_index + 1}",
                  "landing_gear", "steel_1018_nominal", [axle_x, y0 + 0.77, 0.70], [axle_x, y0 + 0.95, 0.70], 0.17,
                  count=2, offset=[0.0, -1.72, 0.0])
        b.rod(f"landing_gear.body_strut.{suffix}", f"{suffix.upper()} body gear strut", "landing_gear",
              "aviation_aluminum_7075_t6", [23.0, y0, 5.85], [23.0, y0, 1.20], 0.36)
        b.box(f"landing_gear.body_bogie.{suffix}", f"{suffix.upper()} body gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [3.1, 0.30, 0.26], [23.0, y0, 0.93])
        b.tube(f"landing_gear.body_side_brace.{suffix}", f"{suffix.upper()} body gear side brace", "landing_gear",
               "aviation_aluminum_7075_t6", [23.0, y0 - side * 0.30, 5.03], [23.0, side * 2.25, 5.75], 0.15, 0.020)
        b.box(f"landing_gear.body_door.{suffix}", f"{suffix.upper()} body gear door", "landing_gear",
              "carbon_fiber_epoxy", [3.2, 0.08, 1.05], [23.0, side * 3.34, 5.45])
        b.box(f"landing_gear.body_brake.{suffix}", f"{suffix.upper()} body gear brake assembly", "landing_gear",
              "steel_1018_nominal", [0.35, 0.12, 0.35], [21.55, side * 4.23, 0.70])
        # Wing gear: two legs, each with 2 axles x 2 wheels = 4 wheels.
        y_wing = side * 6.2
        y_wing_pair_start = y_wing - 0.50
        for axle_index, axle_x in enumerate((31.2, 32.8)):
            b.wheel(f"landing_gear.wing_wheels.{suffix}.{axle_index}", f"{suffix.upper()} wing gear wheel pair {axle_index + 1}",
                    "landing_gear", main_wheel, [axle_x, y_wing_pair_start, 0.70], count=2, offset=[0.0, 1.0, 0.0],
                    material_id="rubber_tire")
            b.rod(f"landing_gear.wing_axle.{suffix}.{axle_index}", f"{suffix.upper()} wing gear axle {axle_index + 1}",
                  "landing_gear", "steel_1018_nominal", [axle_x, y_wing + 0.77, 0.70], [axle_x, y_wing + 0.95, 0.70], 0.16,
                  count=2, offset=[0.0, -1.72, 0.0])
        b.rod(f"landing_gear.wing_strut.{suffix}", f"{suffix.upper()} wing gear strut", "landing_gear",
              "aviation_aluminum_7075_t6", [32.0, y_wing, 6.72], [32.0, y_wing, 1.20], 0.32)
        b.box(f"landing_gear.wing_bogie.{suffix}", f"{suffix.upper()} wing gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [2.1, 0.28, 0.24], [32.0, y_wing, 0.93])
        b.tube(f"landing_gear.wing_drag_brace.{suffix}", f"{suffix.upper()} wing gear drag brace", "landing_gear",
               "aviation_aluminum_7075_t6", [31.894, side * 6.009, 5.808], [31.0, side * 4.40, 6.60], 0.15, 0.020)
        b.box(f"landing_gear.wing_door.{suffix}", f"{suffix.upper()} wing gear door", "landing_gear",
              "carbon_fiber_epoxy", [2.6, 0.08, 0.95], [32.0, side * 7.10, 6.35])
        b.box(f"landing_gear.wing_brake.{suffix}", f"{suffix.upper()} wing gear brake assembly", "landing_gear",
              "steel_1018_nominal", [0.35, 0.12, 0.35], [31.2, side * 7.25, 0.70])
    b.rod("landing_gear.nose_shimmy_damper", "Nose gear shimmy damper", "landing_gear",
          "titanium_ti6al4v", [5.5, 0.145, 2.80], [5.5, 0.85, 2.80], 0.08)
    b.rod("landing_gear.nose_steering_actuator", "Nose gear steering actuator", "landing_gear",
          "titanium_ti6al4v", [5.5, -0.70, 3.20], [5.5, -0.145, 3.20], 0.08)

    # Windows, doors, cockpit glazing: thin plates tangent to the elliptical shell.
    for side, suffix in ((-1, "l"), (1, "r")):
        p_mw, r_mw = fuselage_side_mount(3.57, 4.205, 10.0, 10.25, side, 0.02, 0.025)
        b.box(f"fuselage.main_deck_window.{suffix}", f"{suffix.upper()} main-deck window row", "fuselage", "glass_laminated",
              [0.28, 0.025, 0.38], [12.8, p_mw[0], p_mw[1]], rotation=r_mw, count=48, offset=[0.90, 0.0, 0.0])
        p_uw, r_uw = fuselage_side_mount(3.57, 4.205, 10.0, 12.85, side, 0.02, 0.025)
        b.box(f"fuselage.upper_deck_window.{suffix}", f"{suffix.upper()} upper-deck window row", "fuselage", "glass_laminated",
              [0.26, 0.025, 0.34], [12.9, p_uw[0], p_uw[1]], rotation=r_uw, count=34, offset=[0.86, 0.0, 0.0])
        p_md, r_md = fuselage_side_mount(3.57, 4.205, 10.0, 10.15, side, 0.10, 0.05)
        b.box(f"fuselage.main_deck_door.{suffix}", f"{suffix.upper()} main-deck passenger doors", "fuselage", "aluminum_6061_t6",
              [1.05, 0.05, 1.75], [11.0, p_md[0], p_md[1]], rotation=r_md, count=5, offset=[10.2, 0.0, 0.0])
        p_ud, r_ud = fuselage_side_mount(3.57, 4.205, 10.0, 12.65, side, 0.10, 0.05)
        b.box(f"fuselage.upper_deck_door.{suffix}", f"{suffix.upper()} upper-deck passenger doors", "fuselage", "aluminum_6061_t6",
              [0.95, 0.05, 1.45], [12.0, p_ud[0], p_ud[1]], rotation=r_ud, count=4, offset=[10.5, 0.0, 0.0])
        p_cd, r_cd = fuselage_side_mount(3.57, 4.205, 10.0, 8.10, side, 0.10, 0.05)
        b.box(f"payload.cargo_door.{suffix}", f"{suffix.upper()} cargo doors", "payload", "aluminum_6061_t6",
              [1.50, 0.05, 1.15], [14.0, p_cd[0], p_cd[1]], rotation=r_cd, count=2, offset=[10.0, 0.0, 0.0])
        # Multi-pane flight-deck glazing follows the rounded double-deck nose.
        for pane_id, pane_name, px, pz, pane_size in (
            ("cockpit_side_window", "forward side window", 6.10, 10.90, [0.84, 0.05, 0.56]),
            ("cockpit_window_aft", "aft side window", 7.35, 10.90, [0.62, 0.05, 0.46]),
            ("windshield", "windshield", 5.20, 11.35, [0.78, 0.05, 0.58]),
        ):
            local_hw, local_hh = nose_half_at(px, nose_len, 0.50, 0.60, hw, hh, 1.55)
            p_g, r_g = fuselage_side_mount(local_hw, local_hh, zc, pz, side, 0.16, 0.05)
            b.box(f"fuselage.{pane_id}.{suffix}", f"{suffix.upper()} cockpit {pane_name}", "fuselage",
                  "glass_laminated", pane_size, [px, p_g[0], p_g[1]], rotation=r_g)
    b.box("fuselage.crew_rest_door", "Crew rest access door", "fuselage", "aluminum_6061_t6",
          [0.85, 0.05, 1.20], [12.2, -1.90, 12.85])

    # Cabin seats: 555 total (12 first + 60 business + 56 premium economy + 280 economy on main deck;
    # 84 business + 63 premium economy on upper deck).
    main_floor = 9.35
    upper_floor = 12.05
    add_seat_block(b, "first", 12.0, [-1.55, -0.45, 0.45, 1.55], 3, 1.30, main_floor, 0.62)
    add_seat_block(b, "business_main", 16.3, [-1.95, -1.40, -0.45, 0.45, 1.40, 1.95], 10, 1.05, main_floor, 0.55)
    add_seat_block(b, "premium_main", 27.6, [-2.35, -1.80, -0.60, 0.0, 0.60, 1.80, 2.35], 8, 0.92, main_floor, 0.50)
    add_seat_block(b, "economy_main", 35.0, [-2.75, -2.25, -1.75, -0.75, -0.25, 0.25, 0.75, 1.75, 2.25, 2.75],
                   28, 0.76, main_floor, 0.46)
    add_seat_block(b, "business_upper", 13.0, [-1.85, -1.30, -0.35, 0.35, 1.30, 1.85], 14, 1.05, upper_floor, 0.55)
    add_seat_block(b, "premium_upper", 28.8, [-2.25, -1.70, -0.575, 0.0, 0.575, 1.70, 2.25], 9, 0.92, upper_floor, 0.50)

    # Floors, frames, overhead bins, galleys, lavatories.
    b.box("cabin.main_floor_beam", "Main-deck floor beam", "cabin", "carbon_fiber_epoxy", [0.12, 6.20, 0.16],
          [11.5, 0.0, 9.27], count=30, offset=[1.45, 0.0, 0.0])
    b.box("cabin.upper_floor_beam", "Upper-deck floor beam", "cabin", "carbon_fiber_epoxy", [0.10, 4.90, 0.12],
          [12.0, 0.0, 11.99], count=24, offset=[1.50, 0.0, 0.0])
    for side, suffix in ((-1, "l"), (1, "r")):
        b.box(f"cabin.main_frame.{suffix}", f"{suffix.upper()} main-deck frame", "cabin", "aviation_aluminum_2024_t3",
              [0.10, 0.10, 2.60], [11.2, side * 3.25, 10.00], count=24, offset=[1.85, 0.0, 0.0])
        b.box(f"cabin.upper_frame.{suffix}", f"{suffix.upper()} upper-deck frame", "cabin", "aviation_aluminum_2024_t3",
              [0.08, 0.08, 0.26], [12.2, side * 2.02, 13.18], count=18, offset=[1.95, 0.0, 0.0])
        b.box(f"cabin.main_overhead_bin.{suffix}", f"{suffix.upper()} main-deck overhead bin", "cabin", "carbon_fiber_epoxy",
              [1.60, 0.26, 0.22], [12.0, side * 2.90, 11.58], count=17, offset=[2.40, 0.0, 0.0])
        b.box(f"cabin.upper_overhead_bin.{suffix}", f"{suffix.upper()} upper-deck overhead bin", "cabin", "carbon_fiber_epoxy",
              [1.40, 0.20, 0.18], [12.5, side * 1.75, 13.15], count=14, offset=[2.40, 0.0, 0.0])
    b.box("cabin.main_galley_l", "Main-deck forward galley left", "cabin", "carbon_fiber_epoxy", [0.9, 1.0, 1.75],
          [10.9, -1.10, 10.30])
    b.box("cabin.main_galley_r", "Main-deck forward galley right", "cabin", "carbon_fiber_epoxy", [0.9, 1.0, 1.75],
          [10.9, 1.10, 10.30])
    b.box("cabin.main_lavatory_l", "Main-deck forward lavatory left", "cabin", "carbon_fiber_epoxy", [0.8, 0.8, 1.60],
          [10.9, -2.55, 10.25])
    b.box("cabin.main_lavatory_r", "Main-deck forward lavatory right", "cabin", "carbon_fiber_epoxy", [0.8, 0.8, 1.60],
          [10.9, 2.55, 10.25])
    b.box("cabin.upper_galley_l", "Upper-deck forward galley left", "cabin", "carbon_fiber_epoxy", [0.8, 0.9, 1.30],
          [10.7, -1.05, 12.82])
    b.box("cabin.upper_galley_r", "Upper-deck forward galley right", "cabin", "carbon_fiber_epoxy", [0.8, 0.9, 1.30],
          [10.7, 1.05, 12.82])
    b.box("cabin.upper_lavatory_l", "Upper-deck lavatory left", "cabin", "carbon_fiber_epoxy", [0.7, 0.7, 1.20],
          [11.75, -1.30, 12.78])
    b.box("cabin.upper_lavatory_r", "Upper-deck lavatory right", "cabin", "carbon_fiber_epoxy", [0.7, 0.7, 1.20],
          [11.75, 1.30, 12.78])
    b.box("cabin.aft_lounge", "Aft upper-deck lounge divider", "cabin", "carbon_fiber_epoxy", [0.12, 3.0, 1.6],
          [38.6, 0.0, 12.9])

    # Payload: 24 loaded lower-hold containers, cargo floor beams and barriers.
    b.box("payload.cargo_container_l", "Lower-hold loaded container left", "payload", "aluminum_6061_t6",
          [0.85, 0.58, 0.62], [13.5, -0.90, 7.45], count=12, offset=[2.90, 0.0, 0.0])
    b.box("payload.cargo_container_r", "Lower-hold loaded container right", "payload", "aluminum_6061_t6",
          [0.85, 0.58, 0.62], [13.5, 0.90, 7.45], count=12, offset=[2.90, 0.0, 0.0])
    b.box("payload.cargo_floor_beam", "Lower-hold cargo floor beam", "payload", "carbon_fiber_epoxy",
          [0.12, 3.20, 0.12], [13.0, 0.0, 6.94], count=16, offset=[2.20, 0.0, 0.0])
    b.box("payload.cargo_barrier_fwd", "Forward cargo barrier", "payload", "carbon_fiber_epoxy",
          [0.08, 2.60, 0.10], [12.75, 0.0, 7.95])
    b.box("payload.cargo_barrier_aft", "Aft cargo barrier", "payload", "carbon_fiber_epoxy",
          [0.08, 2.60, 0.10], [46.85, 0.0, 7.95])

    # Systems.
    for i, (x, y) in enumerate(((6.2, -0.70), (6.2, 0.70), (7.2, -0.70), (7.2, 0.70))):
        b.box(f"systems.avionics_rack.{i}", f"Avionics rack {i + 1}", "systems", "aluminum_6061_t6",
              [0.50, 0.80, 0.70], [x, y, 8.20])
    b.box("systems.air_conditioning_pack_l", "Air-conditioning pack left", "systems", "aluminum_6061_t6",
          [1.40, 1.00, 0.80], [11.2, -0.55, 8.75])
    b.box("systems.air_conditioning_pack_r", "Air-conditioning pack right", "systems", "aluminum_6061_t6",
          [1.40, 1.00, 0.80], [12.6, 0.55, 8.75])
    for side, suffix in ((-1, "l"), (1, "r")):
        for o_index, x in enumerate((10.5, 11.9)):
            b.rod(f"systems.oxygen_bottle.{suffix}.{o_index}", f"{suffix.upper()} oxygen bottle {o_index + 1}", "systems",
                  "titanium_ti6al4v", [x, side * 1.35, 8.55], [x + 0.0, side * 1.35, 9.18], 0.24)
        b.tube(f"systems.hydraulic_line.{suffix}", f"{suffix.upper()} hydraulic line", "systems", "titanium_ti6al4v",
               [10.5, side * 1.85, 8.80], [54.0, side * 1.85, 8.80], 0.06, 0.010)
        b.box(f"systems.electrical_tray.{suffix}", f"{suffix.upper()} electrical tray", "systems", "aluminum_6061_t6",
              [20.0, 0.40, 0.08], [28.0, side * 1.60, 8.95])
        b.tube(f"systems.wiring.{suffix}", f"{suffix.upper()} wiring harness", "systems", "copper_wire",
               [10.5, side * 1.75, 8.70], [54.0, side * 1.75, 8.70], 0.032, 0.008)
        b.tube(f"systems.fuel_line.{suffix}", f"{suffix.upper()} wing fuel line", "systems", "titanium_ti6al4v",
               [38.391, side * 16.0, 7.85], [38.391, side * 16.0, 8.20], 0.060, 0.010)
        b.tube(f"systems.fuel_vent.{suffix}", f"{suffix.upper()} wing fuel vent", "systems", "titanium_ti6al4v",
               [47.586, side * 20.0, 9.65], [48.586, side * 20.0, 9.65], 0.040, 0.008)
        b.tube(f"systems.fuel_tank.{suffix}", f"{suffix.upper()} wing fuel tank bladder", "systems", "carbon_fiber_epoxy",
               [38.578, side * 14.75, 8.787], [41.045, side * 16.65, 8.787], 0.52, 0.010)
        b.rod(f"systems.flight_control_actuator_wing.{suffix}", f"{suffix.upper()} inboard wing actuator", "systems",
              "titanium_ti6al4v", [25.955, side * 4.5, 7.50], [26.955, side * 4.5, 7.50], 0.14)
        b.rod(f"systems.flight_control_actuator_wing_out.{suffix}", f"{suffix.upper()} outboard wing actuator", "systems",
              "titanium_ti6al4v", [39.086, side * 20.0, 9.00], [40.086, side * 20.0, 9.00], 0.13)
        b.rod(f"systems.flight_control_actuator_stab.{suffix}", f"{suffix.upper()} stabiliser actuator", "systems",
              "titanium_ti6al4v", [61.0, side * 3.00, 11.50], [61.8, side * 3.00, 11.50], 0.12)
        b.box(f"systems.air_conditioning_duct.{suffix}", f"{suffix.upper()} cabin air duct", "systems", "aluminum_6061_t6",
              [0.25, 0.25, 1.10], [12.0, side * 2.20, 9.65])
    b.tube("systems.hydraulic_line_center", "Centre hydraulic line", "systems", "titanium_ti6al4v",
           [10.5, 0.0, 8.65], [54.0, 0.0, 8.65], 0.055, 0.010)
    b.box("systems.lithium_battery_l", "Main aircraft battery left", "systems", "lithium_ion_cell",
          [0.90, 0.65, 0.34], [9.6, -0.80, 8.35])
    b.box("systems.lithium_battery_r", "Main aircraft battery right", "systems", "lithium_ion_cell",
          [0.90, 0.65, 0.34], [9.6, 0.80, 8.35])
    b.box("systems.electrical_bus_l", "Left main electrical bus", "systems", "copper_wire",
          [0.45, 0.16, 0.10], [10.8, -1.95, 8.90])
    b.box("systems.electrical_bus_r", "Right main electrical bus", "systems", "copper_wire",
          [0.45, 0.16, 0.10], [10.8, 1.95, 8.90])
    b.fuselage("systems.apu", "Auxiliary power unit shell", "systems", "titanium_ti6al4v",
               {"length_m": 2.0, "start_width_m": 0.95, "start_height_m": 0.95,
                "end_width_m": 0.68, "end_height_m": 0.68, "wall_thickness_m": 0.020}, [69.0, 0.0, 10.0])
    b.tube("systems.apu_exhaust", "APU exhaust tube", "systems", "titanium_ti6al4v",
           [70.8, 0.0, 9.0], [72.3, 0.0, 9.0], 0.30, 0.015)
    for i, x in enumerate((14.0, 29.0, 44.0, 47.0)):
        b.box(f"systems.antenna.{i}", f"Fuselage antenna {i + 1}", "systems", "aluminum_6061_t6",
              [0.32, 0.05, 0.26], [x, 0.0, 14.36])
    b.fuselage("systems.ram_air_inlet", "Ram-air inlet shell", "systems", "titanium_ti6al4v",
               {"length_m": 0.9, "start_width_m": 0.22, "start_height_m": 0.18,
                "end_width_m": 0.45, "end_height_m": 0.38, "wall_thickness_m": 0.010}, [31.0, 0.0, 10.8])

    # Fuselage stringers, exterior lights, probes, and weather radar.
    for suffix, side in (("l", -1), ("r", 1)):
        for row, (yoff, zrow) in enumerate(((0.50, 14.06), (1.00, 13.93))):
            b.rod(f"fuselage.stringer.{suffix}.{row}", f"{suffix.upper()} crown stringer {row + 1}", "fuselage",
                  "aviation_aluminum_2024_t3", [11.0, side * yoff, zrow], [43.0, side * yoff, zrow], 0.040)
        b.box(f"fuselage.nav_light.{suffix}", f"{suffix.upper()} wingtip navigation light", "fuselage",
              "glass_laminated", [0.24, 0.14, 0.18], [wingtip_x, side * (39.875 - 0.07), wingtip_z - 0.05])
        p_pitot, _ = fuselage_side_mount(*nose_half_at(8.0, nose_len, 0.50, 0.60, hw, hh, 1.55), zc, 9.60, side, 0.0, 0.0)
        b.rod(f"fuselage.pitot.{suffix}", f"{suffix.upper()} pitot probe", "fuselage", "titanium_ti6al4v",
              [8.0, p_pitot[0] + side * 0.04, 9.60], [8.0, p_pitot[0] + side * 0.30, 9.60], 0.028)
        p_static, r_static = fuselage_side_mount(*nose_half_at(7.0, nose_len, 0.50, 0.60, hw, hh, 1.55), zc, 10.20, side, 0.07, 0.04)
        b.box(f"fuselage.static_port.{suffix}", f"{suffix.upper()} static pressure port", "fuselage",
              "aluminum_6061_t6", [0.12, 0.04, 0.12], [7.0, p_static[0], p_static[1]], rotation=r_static)
        p_aoa, _ = fuselage_side_mount(*nose_half_at(4.2, nose_len, 0.50, 0.60, hw, hh, 1.55), zc, 10.30, side, 0.04, 0.0)
        b.rod(f"fuselage.aoa_vane.{suffix}", f"{suffix.upper()} angle-of-attack vane", "fuselage",
              "titanium_ti6al4v", [4.2, p_aoa[0], 10.30], [4.2, p_aoa[0] + side * 0.24, 10.30], 0.026)
    tail_t = (66.0 - 56.0) / tail_len
    tail_top = zc + tail_profile_wh(tail_t, 0.60, 0.80, hw * 0.985, hh * 0.985)[1] / 2.0
    b.box("fuselage.tail_light", "White tail navigation light", "fuselage", "glass_laminated",
          [0.22, 0.14, 0.10], [66.0, 0.0, tail_top + 0.12])
    b.box("fuselage.beacon_top", "Upper anti-collision beacon", "fuselage", "glass_laminated",
          [0.25, 0.16, 0.10], [22.0, 0.0, 14.27])
    b.box("fuselage.beacon_bottom", "Lower anti-collision beacon", "fuselage", "glass_laminated",
          [0.24, 0.16, 0.10], [40.0, 0.0, 5.73])
    b.box("systems.weather_radar", "Nose weather radar", "systems", "aluminum_6061_t6",
          [0.55, 0.50, 0.40], [1.60, 0.0, 10.0])

    # Phase 2 qualification bracket: a real mounting plate inside the main-deck floor region.
    b.add("cabin.mounting_plate", "Mounting plate bracket", "cabin", "plate", "steel_1018_nominal",
          dict(PLATE_BRACKET_PARAMS), position=[34.0, -0.04, 9.0], part_number="A388-PLT-001")
    add_a380_phase3(b)
    add_air_detail_components(
        b,
        ["propulsion.a388_inboard_l", "propulsion.a388_inboard_r",
         "propulsion.a388_outboard_l", "propulsion.a388_outboard_r"],
        [("landing_gear.nose_hub_bearing", "landing_gear.nose_wheels"),
         ("landing_gear.body_hub_bearing.l", "landing_gear.body_wheels.l.0"),
         ("landing_gear.body_hub_bearing.r", "landing_gear.body_wheels.r.0"),
         ("landing_gear.wing_hub_bearing.l", "landing_gear.wing_wheels.l.0"),
         ("landing_gear.wing_hub_bearing.r", "landing_gear.wing_wheels.r.0")])

    return b.to_spec()


def _air_bounds(comp):
    bounds = component_bounds(comp)
    return ([bounds[0], bounds[2], bounds[4]], [bounds[1], bounds[3], bounds[5]])


def add_air_detail_components(b: AssemblyBuilder, engines: list[str], gear_bearings: list[tuple[str, str]]) -> None:
    """Add representative seals, gaskets, washers, wiring and hydraulic branches.

    Placement uses analytic AABB free-slot search with positive clearance, so
    the detail stays deterministic and clash-free.
    """
    spec_view = {"components": b.components,
                 "envelope_m": {"length": b.envelope[0], "width": b.envelope[1], "height": b.envelope[2]}}
    ST, AL, CU = "steel_1018_nominal", "aluminum_6061_t6", "copper_wire"
    for engine in engines:
        add_detail_line(b, spec_view, _air_bounds, f"{engine}.gearbox_input_seal",
                        f"{engine} gearbox input seal", "propulsion", ST,
                        f"{engine}.gearbox", "rod", 0.014, 0.032, axis="x")
        add_detail_box(b, spec_view, _air_bounds, f"{engine}.gearbox_housing_gasket",
                       f"{engine} gearbox housing gasket", "propulsion", AL,
                       f"{engine}.gearbox", (0.012, 0.12, 0.12))
        add_detail_line(b, spec_view, _air_bounds, f"{engine}.pylon_mount_washer",
                        f"{engine} pylon mount washer row", "propulsion", ST,
                        f"{engine}.pylon_mount_nut", "rod", 0.005, 0.034, axis="z",
                        count=4, offset=(0.60, 0.0, 0.0))
        add_detail_box(b, spec_view, _air_bounds, f"{engine}.fuel_boost_pump",
                       f"{engine} fuel boost pump", "propulsion", AL,
                       f"{engine}.nacelle", (0.18, 0.14, 0.14))
    ids = {comp["id"] for comp in b.components}
    for suffix in ("l", "r"):
        door = f"fuselage.passenger_door.{suffix}"
        if door not in ids:
            door = f"fuselage.main_deck_door.{suffix}"
        add_detail_line(b, spec_view, _air_bounds, f"{door}_seal.{suffix}",
                        f"{suffix.upper()} cabin door seal", "fuselage", ST,
                        door, "rod", 0.60, 0.020, axis="z")
        cargo = f"payload.cargo_door.{suffix}"
        if cargo in ids:
            add_detail_line(b, spec_view, _air_bounds, f"payload.cargo_door_gasket.{suffix}",
                            f"{suffix.upper()} cargo door gasket", "payload", ST,
                            cargo, "rod", 0.50, 0.018, axis="z")
        wiring = f"systems.wiring.{suffix}"
        if wiring in ids:
            add_detail_line(b, spec_view, _air_bounds, f"systems.wiring_branch.{suffix}",
                            f"{suffix.upper()} wiring branch", "systems", CU,
                            wiring, "tube", 0.60, 0.024, axis="x", wall=0.002)
        hydraulic = f"systems.hydraulic_line.{suffix}"
        if hydraulic in ids:
            add_detail_line(b, spec_view, _air_bounds, f"systems.hydraulic_branch.{suffix}",
                            f"{suffix.upper()} hydraulic branch", "systems", "titanium_ti6al4v",
                            hydraulic, "tube", 0.45, 0.030, axis="x", wall=0.003)
    for cid, parent in gear_bearings:
        if parent not in ids:
            continue
        add_detail_line(b, spec_view, _air_bounds, cid, f"{cid.split('.')[-1].replace('_', ' ').title()} bearing",
                        "landing_gear", ST, parent, "rod", 0.020, 0.080, axis="y")


# ---------------------------------------------------------------------------
# Contract self-check
# ---------------------------------------------------------------------------

def check_spec(spec: dict[str, Any], min_instances_required: int) -> dict[str, Any]:
    errors: list[str] = []
    if set(spec) != TOP_KEYS:
        errors.append(f"top-level keys mismatch: {sorted(set(spec) ^ TOP_KEYS)}")
    if spec.get("schema") != SCHEMA:
        errors.append("schema mismatch")
    if spec.get("vehicle_class") != "airliner":
        errors.append("vehicle_class must be airliner")
    if not re.match(r"^[a-z0-9][a-z0-9._-]{2,79}$", spec.get("assembly_id", "")):
        errors.append("assembly_id is invalid")
    if not (1 <= len(spec.get("designation", "")) <= 120):
        errors.append("designation is invalid")
    if not (1 <= len(spec.get("description", "")) <= 500):
        errors.append("description is invalid")
    env = spec["envelope_m"]
    if set(env) != {"length", "width", "height"}:
        errors.append("envelope_m keys mismatch")
    limits = CLASS_LIMITS["airliner"]
    for axis in ("length", "width", "height"):
        lo, hi = limits[axis]
        if not (lo <= env[axis] <= hi):
            errors.append(f"envelope {axis}={env[axis]} outside [{lo}, {hi}]")
    if not (0.0 < spec["mass_budget_kg"] <= 700000.0):
        errors.append("mass_budget_kg is invalid")

    ids: set[str] = set()
    part_numbers: set[str] = set()
    component_by_id: dict[str, dict[str, Any]] = {}
    instances = 0
    unit_count = 0
    subsystems: set[str] = set()
    subsystem_counts: dict[str, int] = {}
    material_mass: dict[str, float] = {}
    volume = 0.0
    mass = 0.0
    comp_bounds = []
    for comp in spec["components"]:
        cid = comp["id"]
        unit_count += 1
        if not (COMPONENT_KEYS <= set(comp)) or set(comp) - COMPONENT_KEYS_ALLOWED:
            errors.append(f"{cid}: component keys mismatch")
        if not ID_RE.match(cid) or cid in ids:
            errors.append(f"{cid}: duplicate or invalid id")
        if isinstance(cid, str):
            component_by_id[cid] = comp
        ids.add(cid)
        pn = comp.get("part_number")
        if not isinstance(pn, str) or not PART_RE.match(pn):
            errors.append(f"{cid}: invalid part_number")
        elif pn in part_numbers:
            errors.append(f"{cid}: duplicate part_number {pn}")
        else:
            part_numbers.add(pn)
        if not SUBSYSTEM_RE.match(comp["subsystem"]):
            errors.append(f"{cid}: invalid subsystem")
        if comp["subsystem"] not in REQUIRED_SUBSYSTEMS["airliner"]:
            errors.append(f"{cid}: subsystem {comp['subsystem']} is not an airliner subsystem")
        if comp["kind"] not in ALLOWED_KINDS or comp["material_id"] not in MATERIALS:
            errors.append(f"{cid}: invalid kind or material")
            continue
        if comp["material_id"] not in MATERIALS:
            continue
        try:
            uvol = unit_volume(comp["kind"], comp["parameters"])
        except Exception as exc:  # noqa: BLE001
            errors.append(f"{cid}: {exc}")
            continue
        pattern = comp["pattern"]
        if set(pattern) != {"count", "offset_m"}:
            errors.append(f"{cid}: pattern keys mismatch")
        count = pattern["count"]
        if isinstance(count, bool) or not isinstance(count, int) or not (1 <= count <= 200):
            errors.append(f"{cid}: pattern.count invalid")
            count = 0
        off = _vec3(pattern["offset_m"], f"{cid}.pattern.offset_m")
        if count > 1 and not (1e-6 <= _dist((0.0, 0.0, 0.0), off) <= 100.0):
            errors.append(f"{cid}: pattern offset norm invalid")
        if count == 1 and off != (0.0, 0.0, 0.0):
            errors.append(f"{cid}: single count needs zero offset")
        pos = _vec3(comp["position_m"], f"{cid}.position_m")
        rot = _vec3(comp["rotation_deg"], f"{cid}.rotation_deg")
        if comp["kind"] in ("tube", "rod") and (pos != (0.0, 0.0, 0.0) or rot != (0.0, 0.0, 0.0)):
            errors.append(f"{cid}: tube/rod must have zero position and rotation")
        if count == 0:
            continue
        umass = uvol * MATERIALS[comp["material_id"]]["density_kg_m3"]
        instances += count
        volume += uvol * count
        mass += umass * count
        subsystem_counts[comp["subsystem"]] = subsystem_counts.get(comp["subsystem"], 0) + count
        subsystems.add(comp["subsystem"])
        material_mass[comp["material_id"]] = material_mass.get(comp["material_id"], 0.0) + umass * count
        comp_bounds.append(component_bounds(comp))

    missing_subsystems = sorted(REQUIRED_SUBSYSTEMS["airliner"] - subsystems)
    if missing_subsystems:
        errors.append(f"missing subsystems: {missing_subsystems}")

    # Phase 2 hierarchy: one root per subsystem, same-subsystem acyclic parents.
    roots_per_subsystem: dict[str, str] = {}
    for subsystem in sorted(subsystems):
        members = [c for c in spec["components"] if c.get("subsystem") == subsystem]
        roots = [c for c in members if c.get("parent") is None]
        if len(roots) != 1:
            errors.append(f"subsystem {subsystem}: expected exactly one root, found {len(roots)}")
        else:
            roots_per_subsystem[subsystem] = roots[0]["id"]
    parent_links = 0
    for comp in spec["components"]:
        cid = comp["id"]
        parent = comp.get("parent")
        if parent is None:
            continue
        if not isinstance(parent, str) or not parent.strip():
            errors.append(f"{cid}: parent must be a non-empty string when present")
            continue
        if parent == cid:
            errors.append(f"{cid}: component cannot parent itself")
            continue
        if parent not in component_by_id:
            errors.append(f"{cid}: parent {parent!r} does not exist")
            continue
        if component_by_id[parent].get("subsystem") != comp.get("subsystem"):
            errors.append(f"{cid}: parent {parent!r} is in a different subsystem")
            continue
        parent_links += 1

    depth_cache: dict[str, int] = {}
    visiting: set[str] = set()
    cycle_reported: set[str] = set()

    def parent_depth(cid: str) -> int:
        if cid in depth_cache:
            return depth_cache[cid]
        if cid in visiting:
            if cid not in cycle_reported:
                errors.append(f"{cid}: parent hierarchy contains a cycle")
                cycle_reported.add(cid)
            return 0
        visiting.add(cid)
        parent = component_by_id[cid].get("parent")
        depth = 0 if parent is None or parent not in component_by_id else parent_depth(parent) + 1
        visiting.discard(cid)
        depth_cache[cid] = depth
        return depth

    max_depth = max((parent_depth(cid) for cid in component_by_id), default=0)
    if subsystem_counts and parent_links != unit_count - len(subsystems):
        errors.append(
            f"hierarchy parent_links {parent_links} != component types {unit_count} - subsystems {len(subsystems)}"
        )
    if len(roots_per_subsystem) != len(subsystems):
        errors.append(f"hierarchy roots {len(roots_per_subsystem)} != subsystems {len(subsystems)}")
    if max_depth < MIN_HIERARCHY_DEPTH:
        errors.append(f"hierarchy max_depth {max_depth} must be at least {MIN_HIERARCHY_DEPTH}")

    # Phase 3 joints: strict JointSpec validation and resolved instance tree.
    raw_joints = spec.get("joints")
    joints: list[dict[str, Any]] = []
    overrides: dict[tuple[str, int], tuple[str | None, int | None]] = {}
    if not isinstance(raw_joints, list):
        errors.append("joints must be an array")
        raw_joints = []
    if len(raw_joints) < 10:
        errors.append(f"expected at least 10 explicit joints, found {len(raw_joints)}")
    seen_joint_ids: set[str] = set()
    seen_joint_children: dict[tuple[str, int], str] = {}
    for j_index, joint in enumerate(raw_joints):
        label = f"joints[{j_index}]"
        if not isinstance(joint, dict):
            errors.append(f"{label}: must be an object")
            continue
        keys = set(joint)
        if not JOINT_KEYS_REQUIRED <= keys or keys - JOINT_KEYS_ALLOWED:
            errors.append(f"{label}: joint keys mismatch: {sorted(keys ^ JOINT_KEYS_ALLOWED)}")
            continue
        jid = joint.get("id")
        if not isinstance(jid, str) or not JOINT_ID_RE.fullmatch(jid):
            errors.append(f"{label}: id must match [a-z0-9][a-z0-9_.-] and have length 2 to 64")
            continue
        label = f"joints[{j_index}] '{jid}'"
        if jid in seen_joint_ids:
            errors.append(f"{label}: duplicate joint id")
            continue
        seen_joint_ids.add(jid)
        jtype = joint.get("type")
        if jtype not in JOINT_TYPES:
            errors.append(f"{label}: type must be one of {list(JOINT_TYPES)}")
        moving = jtype != "fixed"
        axis_raw = joint.get("axis")
        axis: tuple[float, float, float] | None = None
        if axis_raw is not None:
            try:
                axis = _vec3(axis_raw, f"{label}.axis")
                if sum(value * value for value in axis) <= 1e-18:
                    errors.append(f"{label}.axis must be a non-zero finite 3-vector")
                    axis = None
            except ValueError:
                errors.append(f"{label}.axis must be a finite non-zero 3-vector")
                axis = None
        lower_raw, upper_raw = joint.get("lower_limit"), joint.get("upper_limit")
        if jtype in ("revolute", "prismatic", "cylindrical"):
            if axis is None:
                errors.append(f"{label}.axis is required for {jtype} joints")
            if lower_raw is None or upper_raw is None:
                errors.append(f"{label}: lower_limit and upper_limit are required for {jtype} joints")
            else:
                try:
                    lower = _finite(float(lower_raw), f"{label}.lower_limit")
                    upper = _finite(float(upper_raw), f"{label}.upper_limit")
                    if not lower < upper:
                        errors.append(f"{label}: lower_limit must be less than upper_limit")
                    elif jtype == "prismatic":
                        if abs(lower) > 100.0 or abs(upper) > 100.0 or upper - lower > 100.0:
                            errors.append(f"{label}: prismatic limits must be within [-100, 100] m and range at most 100 m")
                    elif abs(lower) > TWO_PI or abs(upper) > TWO_PI or upper - lower > TWO_PI + 1e-12:
                        errors.append(f"{label}: {jtype} limits must be within [-2*pi, 2*pi] and range at most 2*pi")
                except (TypeError, ValueError):
                    errors.append(f"{label}: limits must be finite numbers")
        else:
            if lower_raw is not None or upper_raw is not None:
                errors.append(f"{label}: limits are not allowed for {jtype} joints")
        child_id = joint.get("component_id")
        if not isinstance(child_id, str) or child_id not in component_by_id:
            errors.append(f"{label}.component_id {child_id!r} does not match any component id")
            continue
        child = component_by_id[child_id]
        raw_child_index = joint.get("component_index", 0)
        if isinstance(raw_child_index, bool) or not isinstance(raw_child_index, int) or not (0 <= raw_child_index <= 200):
            errors.append(f"{label}.component_index must be an integer in 0..200")
            continue
        child_index = raw_child_index
        child_count = child.get("pattern", {}).get("count", 0)
        if child_index >= child_count:
            errors.append(f"{label}: component_index {child_index} is out of range for {child_id!r} pattern count {child_count}")
            continue
        child_key = (child_id, child_index)
        if child_key in seen_joint_children:
            errors.append(f"{label}: child instance {child_id}#{child_index} already has joint {seen_joint_children[child_key]!r}")
            continue
        seen_joint_children[child_key] = jid
        parent_raw, parent_index_raw = joint.get("parent_id"), joint.get("parent_index")
        parent_id: str | None
        parent_index: int | None
        if parent_raw is not None:
            if not isinstance(parent_raw, str) or parent_raw not in component_by_id:
                errors.append(f"{label}.parent_id {parent_raw!r} does not match any component id")
                continue
            parent = component_by_id[parent_raw]
            if parent.get("subsystem") != child.get("subsystem"):
                errors.append(f"{label}: parent {parent_raw!r} is in a different subsystem")
                continue
            raw_parent_index = parent_index_raw if parent_index_raw is not None else 0
            if isinstance(raw_parent_index, bool) or not isinstance(raw_parent_index, int) or not (0 <= raw_parent_index <= 200):
                errors.append(f"{label}.parent_index must be an integer in 0..200")
                continue
            parent_count = parent.get("pattern", {}).get("count", 0)
            if raw_parent_index >= parent_count:
                errors.append(f"{label}: parent_index {raw_parent_index} is out of range for {parent_raw!r} pattern count {parent_count}")
                continue
            parent_id, parent_index = str(parent_raw), int(raw_parent_index)
            if (parent_id, parent_index) == child_key:
                errors.append(f"{label}: joint must not parent instance {child_id}#{child_index} to itself")
                continue
        else:
            if parent_index_raw is not None:
                errors.append(f"{label}: parent_index requires parent_id")
                continue
            if child.get("parent") is None:
                if moving:
                    errors.append(f"{label}: moving joint on root component {child_id!r} requires parent_id")
                    continue
                parent_id, parent_index = None, None
            else:
                parent_id = child["parent"]
                parent_entry = component_by_id.get(parent_id)
                if parent_entry is None:
                    errors.append(f"{label}: hierarchy parent {parent_id!r} does not exist")
                    continue
                parent_index = child_index % parent_entry["pattern"]["count"]
                if (parent_id, parent_index) == child_key:
                    errors.append(f"{label}: joint must not parent instance {child_id}#{child_index} to itself")
                    continue
        overrides[child_key] = (parent_id, parent_index)
        joints.append({"id": jid, "type": jtype, "component_id": child_id, "component_index": child_index})

    parent_map: dict[tuple[str, int], tuple[str, int] | None] = {}
    for comp in spec["components"]:
        for instance_index in range(comp["pattern"]["count"]):
            node = (comp["id"], instance_index)
            if node in overrides:
                parent_id, parent_index = overrides[node]
                if parent_id is None:
                    parent_map[node] = None
                else:
                    if parent_index is None:
                        parent_index = instance_index % component_by_id[parent_id]["pattern"]["count"]
                    parent_map[node] = (parent_id, parent_index)
            elif comp.get("parent") is not None:
                parent_id = comp["parent"]
                parent_map[node] = (parent_id, instance_index % component_by_id[parent_id]["pattern"]["count"])
            else:
                parent_map[node] = None
    cycle_reported: set[tuple[str, int]] = set()
    for start in list(parent_map):
        seen_nodes: set[tuple[str, int]] = set()
        current: tuple[str, int] | None = start
        while current is not None:
            if current in seen_nodes:
                if current not in cycle_reported:
                    errors.append(f"joints: kinematic parent cycle involves {current[0]}#{current[1]}")
                    cycle_reported.add(current)
                break
            seen_nodes.add(current)
            current = parent_map.get(current)
    joint_types_report = {name: sum(1 for joint in joints if joint["type"] == name) for name in JOINT_TYPES}

    # Attachment regression checks: catch detached parts even when overlap is zero.
    def x_gap(a: dict[str, Any], b: dict[str, Any]) -> float:
        ba, bb = component_bounds(a), component_bounds(b)
        return max(bb[0] - ba[1], ba[0] - bb[1], 0.0)

    def point_segment_distance(p: tuple[float, float, float], a: tuple[float, float, float],
                               b: tuple[float, float, float]) -> float:
        vx, vy, vz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        denom = vx * vx + vy * vy + vz * vz
        t = 0.0 if denom <= 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy + (p[2] - a[2]) * vz) / denom))
        return math.dist(p, (a[0] + t * vx, a[1] + t * vy, a[2] + t * vz))

    is_757 = "757" in spec["assembly_id"]
    hw, hh, zc = (1.85, 2.005, 5.5) if is_757 else (3.57, 4.205, 10.0)

    # 1. Wing root fairings bridge the shell side to the wing root without a large gap.
    root_y = abs(component_by_id["wing.r"]["position_m"][1]) if "wing.r" in component_by_id else 0.0
    fairing_ids = [c["id"] for c in spec["components"] if c["id"].startswith("wing.root_fairing.")]
    if not fairing_ids:
        errors.append("attachment: no wing root fairing layers found")
    for cid in fairing_ids:
        fb = component_bounds(component_by_id[cid])
        z_layer = component_by_id[cid]["position_m"][2]
        y_shell = hw * math.sqrt(max(0.0, 1.0 - ((z_layer - zc) / hh) ** 2))
        y_inner = min(abs(fb[2]), abs(fb[3]))
        y_outer = max(abs(fb[2]), abs(fb[3]))
        if not (y_shell - 0.02 <= y_inner <= y_shell + 0.30):
            errors.append(f"attachment: {cid} inner edge {y_inner:.3f} m is detached from shell side {y_shell:.3f} m")
        if root_y and not (root_y - 0.03 <= y_outer <= root_y - 0.005):
            errors.append(f"attachment: {cid} outer edge {y_outer:.3f} m does not meet wing root {root_y:.3f} m")

    # 2. Windows, doors, and cargo doors sit tangent to the shell at their expected mount.
    mount_specs: list[tuple[str, float, float, float, float, float]] = []
    for suffix, side in (("l", -1), ("r", 1)):
        if is_757:
            mount_specs += [
                (f"fuselage.cabin_window.{suffix}", 6.15, 0.02, 0.025, hw, hh),
                (f"fuselage.passenger_door.{suffix}", 5.76, 0.08, 0.05, hw, hh),
                (f"payload.cargo_door.{suffix}", 4.30, 0.08, 0.05, hw, hh),
                (f"fuselage.cockpit_side_window.{suffix}", 6.30, 0.14, 0.04, 0.0, 0.0),
                (f"fuselage.cockpit_window_aft.{suffix}", 6.30, 0.14, 0.04, 0.0, 0.0),
                (f"fuselage.windshield.{suffix}", 6.95, 0.14, 0.04, 0.0, 0.0),
            ]
        else:
            mount_specs += [
                (f"fuselage.main_deck_window.{suffix}", 10.25, 0.02, 0.025, hw, hh),
                (f"fuselage.upper_deck_window.{suffix}", 12.85, 0.02, 0.025, hw, hh),
                (f"fuselage.main_deck_door.{suffix}", 10.15, 0.10, 0.05, hw, hh),
                (f"fuselage.upper_deck_door.{suffix}", 12.65, 0.10, 0.05, hw, hh),
                (f"payload.cargo_door.{suffix}", 8.10, 0.10, 0.05, hw, hh),
                (f"fuselage.cockpit_side_window.{suffix}", 10.90, 0.16, 0.05, 0.0, 0.0),
                (f"fuselage.cockpit_window_aft.{suffix}", 10.90, 0.16, 0.05, 0.0, 0.0),
                (f"fuselage.windshield.{suffix}", 11.35, 0.16, 0.05, 0.0, 0.0),
            ]
    if is_757:
        mount_specs.append(("fuselage.door_1l", 5.76, 0.08, 0.05, hw, hh))
    for cid, z_abs, gap_m, thick_m, hw_use, hh_use in mount_specs:
        comp = component_by_id.get(cid)
        if comp is None:
            errors.append(f"attachment: expected mount component {cid} is missing")
            continue
        if "cockpit" in cid or "windshield" in cid:
            if is_757:
                hw_use, hh_use = nose_half_at(comp["position_m"][0], 5.4, 0.30, 0.30, hw, hh)
            else:
                hw_use, hh_use = nose_half_at(comp["position_m"][0], 10.0, 0.50, 0.60, hw, hh, 1.55)
        side = -1 if cid.endswith((".l", "_l", "1l")) else 1
        expected, rot_expected = fuselage_side_mount(hw_use, hh_use, zc, z_abs, side, gap_m, thick_m)
        pos = comp["position_m"]
        delta = max(abs(pos[1] - expected[0]), abs(pos[2] - expected[1]))
        if delta > 0.02:
            errors.append(f"attachment: {cid} is {delta:.3f} m off its shell mount")
        rot = comp.get("rotation_deg", [0.0, 0.0, 0.0])
        if abs(rot[0] - rot_expected[0]) > 1.0 or abs(rot[1]) > 1e-6 or abs(rot[2]) > 1e-6:
            errors.append(f"attachment: {cid} rotation {rot} does not match shell tangent {rot_expected}")
        pat = comp.get("pattern", {"count": 1, "offset_m": [0.0, 0.0, 0.0]})
        off = pat.get("offset_m", [0.0, 0.0, 0.0])
        if pat.get("count", 1) > 1 and (abs(off[1]) > 1e-9 or abs(off[2]) > 1e-9 or off[0] <= 0.0):
            errors.append(f"attachment: {cid} pattern offset {off} leaves the shell row")

    # 2b. Engine accessories meet the nacelle, gearbox, and pylon; landing-gear
    # mechanisms meet their struts; body gear doors meet their struts.
    def aabb_gap(a_id: str, b_id: str) -> float:
        a, b = component_by_id.get(a_id), component_by_id.get(b_id)
        if a is None or b is None:
            return float("inf")
        ba, bb = component_bounds(a), component_bounds(b)
        return math.sqrt(sum(max(ba[2 * i] - bb[2 * i + 1], bb[2 * i] - ba[2 * i + 1], 0.0) ** 2
                             for i in range(3)))
    for suffix in ("l", "r"):
        if is_757:
            prop_ids = [f"propulsion.b752_{suffix}"]
            gear_pairs = [("landing_gear.nose_steering_actuator", "landing_gear.nose_strut"),
                          ("landing_gear.nose_shimmy_damper", "landing_gear.nose_strut"),
                          ("landing_gear.nose_torque_link", "landing_gear.nose_strut"),
                          (f"landing_gear.main_torque_link.{suffix}", f"landing_gear.main_strut.{suffix}")]
        else:
            prop_ids = [f"propulsion.a388_{k}_{suffix}" for k in ("inboard", "outboard")]
            gear_pairs = [("landing_gear.nose_steering_actuator", "landing_gear.nose_strut"),
                          ("landing_gear.nose_shimmy_damper", "landing_gear.nose_strut"),
                          ("landing_gear.nose_torque_link", "landing_gear.nose_strut"),
                          (f"landing_gear.body_door.{suffix}", f"landing_gear.body_strut.{suffix}")]
        for pid in prop_ids:
            gearbox = f"{pid}.gearbox"
            gc, gb = component_by_id.get(gearbox), component_by_id.get(f"{pid}.nacelle")
            if gc is None or gb is None:
                errors.append(f"attachment: missing {gearbox} or its nacelle")
                continue
            front_frac = (1.6 - gc["parameters"]["size_m"][0] / 2.0) / gb["parameters"]["length_m"]
            r_nac = 0.5 * (gb["parameters"]["inlet_diameter_m"] +
                           (gb["parameters"]["outlet_diameter_m"] - gb["parameters"]["inlet_diameter_m"]) *
                           front_frac)
            expected_top = gb["position_m"][2] - r_nac - 0.005
            actual_top = gc["position_m"][2] + gc["parameters"]["size_m"][2] / 2.0
            if abs(actual_top - expected_top) > 0.01:
                errors.append(f"attachment: {gearbox} top is {actual_top - expected_top:.3f} m off nacelle bottom")
            for child in ("fuel_line", "mount_front", "mount_aft"):
                cid = f"{pid}.{child}"
                gap = aabb_gap(cid, gearbox if child == "fuel_line" else f"{pid}.pylon")
                if gap > 0.02:
                    errors.append(f"attachment: {cid} has {gap:.3f} m gap to its mount")
        for child, parent in gear_pairs:
            gap = aabb_gap(child, parent)
            if gap > 0.03:
                errors.append(f"attachment: {child} has {gap:.3f} m gap to {parent}")

    # 2c. A380 window plug lockbolt rows start just outside the shell skin.
    for suffix in (("l", "r") if not is_757 else ()):
        for prefix, z_plug in (("main_deck", 10.48), ("upper_deck", 13.04)):
            cid = f"fuselage.{prefix}_window_plug.{suffix}"
            comp = component_by_id.get(cid)
            if comp is None:
                errors.append(f"attachment: missing {cid}")
                continue
            y_shell = hw * math.sqrt(max(0.0, 1.0 - ((z_plug - zc) / hh) ** 2))
            start_y = abs(comp["parameters"]["start_m"][1])
            gap = start_y - y_shell
            if not (0.0 < gap <= 0.02):
                errors.append(f"attachment: {cid} starts {gap:.4f} m from shell skin (expected 0-0.02 m outside)")

    # 3. Trim tabs stay just behind their elevator/rudder parents.
    for cid, parent in (("empennage.elevator_trim_tab.l", "empennage.elevator.l"),
                        ("empennage.elevator_trim_tab.r", "empennage.elevator.r"),
                        ("empennage.rudder_trim_tab", "empennage.rudder")):
        if cid not in component_by_id or parent not in component_by_id:
            errors.append(f"attachment: missing {cid} or parent {parent}")
            continue
        if component_by_id[cid].get("parent") != parent:
            errors.append(f"attachment: {cid} parent is {component_by_id[cid].get('parent')!r}, expected {parent!r}")
        g = x_gap(component_by_id[cid], component_by_id[parent])
        if g > 0.12:
            errors.append(f"attachment: {cid} is {g:.3f} m behind parent {parent}")

    # 4. Wing spar flange caps stay attached to the matching spar and use the same material.
    for comp in spec["components"]:
        cid = comp["id"]
        m = re.match(r"wing\.spar_flange\.(757|a380)\.([lr])\.(s\d)_(?:upper|lower)$", cid)
        if not m:
            continue
        spar_id = f"wing.spar.{m.group(1)}.{m.group(2)}.{m.group(3)}"
        spar = component_by_id.get(spar_id)
        if spar is None:
            errors.append(f"attachment: {cid} has no matching spar {spar_id}")
            continue
        if comp.get("parent") != spar_id:
            errors.append(f"attachment: {cid} parent is {comp.get('parent')!r}, expected {spar_id!r}")
        if comp.get("material_id") != spar.get("material_id"):
            errors.append(f"attachment: {cid} material {comp.get('material_id')} differs from spar {spar.get('material_id')}")
        p_params, s_params = comp["parameters"], spar["parameters"]
        for key in ("start_m", "end_m"):
            dist = point_segment_distance(tuple(p_params[key]), tuple(s_params["start_m"]), tuple(s_params["end_m"]))
            if dist > 0.16:
                errors.append(f"attachment: {cid} {key} is {dist:.3f} m from spar {spar_id}")

    # 5. Wingtip navigation lights stay at the wing tip.
    for suffix in ("l", "r"):
        light = component_by_id.get(f"fuselage.nav_light.{suffix}")
        tip_id = f"wing.winglet.{suffix}" if is_757 else f"wing.wingtip_fairing.{suffix}"
        tip = component_by_id.get(tip_id)
        if light is None or tip is None:
            errors.append(f"attachment: missing wingtip light or {tip_id}")
            continue
        ba, bb = component_bounds(light), component_bounds(tip)
        gap = math.sqrt(sum(max(ba[2 * i] - bb[2 * i + 1], bb[2 * i] - ba[2 * i + 1], 0.0) ** 2 for i in range(3)))
        if gap > 0.25:
            errors.append(f"attachment: fuselage.nav_light.{suffix} is {gap:.3f} m from {tip_id}")

    # Phase 2 qualification bracket: exactly one plate component with the fixed parameters.
    plate_components = [c for c in spec["components"] if c.get("kind") == "plate"]
    if len(plate_components) != 1:
        errors.append(f"expected exactly one plate qualification bracket, found {len(plate_components)}")
    else:
        plate = plate_components[0]
        pid = plate.get("id", "")
        if "mounting_plate" not in pid:
            errors.append("qualification plate id must include 'mounting_plate'")
        if plate.get("name") != "Mounting plate bracket":
            errors.append("qualification plate name must be 'Mounting plate bracket'")
        if plate.get("material_id") != "steel_1018_nominal":
            errors.append("qualification plate material_id must be steel_1018_nominal")
        if plate.get("parameters") != PLATE_BRACKET_PARAMS:
            errors.append("qualification plate parameters do not match the phase 2 bracket contract")
        if plate.get("pattern", {}).get("count") != 1:
            errors.append("qualification plate pattern count must be 1")
        if _vec3(plate.get("rotation_deg"), "plate.rotation_deg") != (0.0, 0.0, 0.0):
            errors.append("qualification plate rotation must be zero")
        try:
            pb = component_bounds(plate)
            inside = (
                pb[0] > 0.0 and pb[1] < env["length"] and pb[2] > -env["width"] / 2.0
                and pb[3] < env["width"] / 2.0 and pb[4] > 0.0 and pb[5] < env["height"]
            )
            if not inside:
                errors.append(f"qualification plate is not inside the envelope: bounds {pb}")
        except Exception as exc:  # noqa: BLE001
            errors.append(f"qualification plate bounds failed: {exc}")

    if unit_count > 5000 or instances > 5000:
        errors.append(f"instance budget exceeded: types={unit_count}, instances={instances}")
    if instances < max(limits["min_instances"], min_instances_required):
        errors.append(f"too few instances: {instances} < {max(limits['min_instances'], min_instances_required)}")
    if mass > spec["mass_budget_kg"]:
        errors.append(f"mass {mass:.1f} kg exceeds budget {spec['mass_budget_kg']:.1f} kg")

    if comp_bounds:
        xmin = min(bb[0] for bb in comp_bounds)
        xmax = max(bb[1] for bb in comp_bounds)
        ymin = min(bb[2] for bb in comp_bounds)
        ymax = max(bb[3] for bb in comp_bounds)
        zmin = min(bb[4] for bb in comp_bounds)
        zmax = max(bb[5] for bb in comp_bounds)
    else:
        xmin = xmax = ymin = ymax = zmin = zmax = 0.0
    extents = {"length": xmax - xmin, "width": ymax - ymin, "height": zmax - zmin}
    for axis in ("length", "width", "height"):
        target = env[axis]
        if abs(extents[axis] - target) > SCALE_TOL_FRACTION * target:
            errors.append(f"{axis} extent {extents[axis]:.4f} differs from envelope {target} by more than 0.5%")
    edge_checks = {
        "x_min_at_0": abs(xmin - 0.0) <= ENVELOPE_EDGE_TOL_M,
        "x_max_at_length": abs(xmax - env["length"]) <= ENVELOPE_EDGE_TOL_M,
        "y_min_at_half_width": abs(ymin + env["width"] / 2.0) <= ENVELOPE_EDGE_TOL_M,
        "y_max_at_half_width": abs(ymax - env["width"] / 2.0) <= ENVELOPE_EDGE_TOL_M,
        "z_min_at_0": abs(zmin - 0.0) <= ENVELOPE_EDGE_TOL_M,
        "z_max_at_height": abs(zmax - env["height"]) <= ENVELOPE_EDGE_TOL_M,
    }
    for name, ok in edge_checks.items():
        if not ok:
            errors.append(f"envelope boundary check failed: {name} (bounds x[{xmin:.4f},{xmax:.4f}] y[{ymin:.4f},{ymax:.4f}] z[{zmin:.4f},{zmax:.4f}])")
    bounds_m = {"x": [xmin, xmax], "y": [ymin, ymax], "z": [zmin, zmax]}
    scale_ratio = {axis: extents[axis] / env[axis] for axis in extents}
    errors.extend(validate_fastener_schedule(spec, build_fastener_schedule(spec)))
    return {
        "assembly_id": spec["assembly_id"],
        "ok": not errors,
        "errors": errors,
        "component_types": unit_count,
        "instance_count": instances,
        "volume_m3": round(volume, 6),
        "mass_kg": round(mass, 3),
        "mass_budget_kg": spec["mass_budget_kg"],
        "mass_margin_kg": round(spec["mass_budget_kg"] - mass, 3),
        "envelope_m": env,
        "bounds_m": {axis: [round(v, 5) for v in values] for axis, values in bounds_m.items()},
        "extents_m": {axis: round(v, 5) for axis, v in extents.items()},
        "scale_ratio": {axis: round(v, 6) for axis, v in scale_ratio.items()},
        "subsystems": {name: subsystem_counts.get(name, 0) for name in sorted(REQUIRED_SUBSYSTEMS["airliner"])},
        "material_mass_kg": {name: round(value, 1) for name, value in sorted(material_mass.items())},
        "hierarchy": {
            "roots": len(roots_per_subsystem),
            "parent_links": parent_links,
            "max_depth": max_depth,
            "roots_per_subsystem": roots_per_subsystem,
        },
        "joints": {
            "count": len(joints),
            "moving": sum(1 for joint in joints if joint["type"] != "fixed"),
            "types": joint_types_report,
        },
        "plate_component_id": plate_components[0]["id"] if len(plate_components) == 1 else None,
    }


def main() -> int:
    specs = [
        ("boeing_757_200.json", build_757(), 400),
        ("airbus_a380_800.json", build_a380(), 700),
    ]
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    ok = True
    schedules = {}
    for name, spec, min_instances in specs:
        report = check_spec(spec, min_instances)
        if not report["ok"]:
            ok = False
        # Negative regression: a gearbox pulled 0.25 m below its nacelle must
        # fail the attachment self-check instead of passing silently.
        detached = copy.deepcopy(spec)
        moved = False
        for comp in detached["components"]:
            if comp["id"].startswith("propulsion.") and comp["id"].endswith(".gearbox"):
                comp["position_m"][2] -= 0.25
                moved = True
                break
        bad_report = check_spec(detached, min_instances)
        if not moved or bad_report["ok"] or not any("attachment:" in e for e in bad_report["errors"]):
            ok = False
            print(f"NEGATIVE ATTACHMENT SELF-CHECK FAILED for {name}", flush=True)
        else:
            print(f"negative attachment self-check passed for {name}", flush=True)
        path = OUT_DIR / name
        path.write_text(json.dumps(spec, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
        schedules[name] = build_fastener_schedule(spec)
        print(json.dumps(report, indent=2, sort_keys=True))
    if not ok:
        print("SELF-CHECK FAILED", flush=True)
        return 1
    write_fastener_schedule(SCHEDULE_PATH, schedules)
    print("SELF-CHECK PASSED", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
