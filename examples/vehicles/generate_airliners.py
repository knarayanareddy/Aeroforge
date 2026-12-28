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

import json
import math
import re
from pathlib import Path
from typing import Any, Iterable

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "schemas" / "examples" / "assemblies"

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
TOP_KEYS = {"schema", "assembly_id", "vehicle_class", "designation", "description", "envelope_m", "mass_budget_kg", "components"}
COMPONENT_KEYS = {"id", "name", "part_number", "subsystem", "kind", "material_id", "parameters", "position_m", "rotation_deg", "pattern"}
COMPONENT_KEYS_ALLOWED = COMPONENT_KEYS | {"parent"}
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
        tip_le_x = -math.tan(sweep) * span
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

    def assign_hierarchy(self) -> None:
        """Make the first component of each subsystem the root; parent the rest to it."""
        roots: dict[str, str] = {}
        for component in self.components:
            subsystem = component["subsystem"]
            if subsystem not in roots:
                roots[subsystem] = component["id"]
                component.pop("parent", None)
            else:
                component["parent"] = roots[subsystem]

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


def main_wing_ribs(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, cr: float, ct: float, span: float,
                   sweep_deg: float, dihedral_deg: float, groups: list[tuple[float, float, int, list[float]]]) -> None:
    """Add axis-aligned rib boxes that follow the wing sweep and dihedral."""
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    for side, suffix in ((1, "r"), (-1, "l")):
        for g_index, (y_start, step_y, count, size) in enumerate(groups):
            y = side * y_start
            chord = cr + (ct - cr) * (y_start / span)
            x_center = root_x - sweep * y_start + 0.50 * chord
            z_center = root_z + dihedral * y_start
            offset = [-sweep * step_y, side * step_y, dihedral * step_y]
            b.box(f"wing.rib.{prefix}.{suffix}.g{g_index}", f"{prefix.upper()} {suffix.upper()} wing rib group {g_index + 1}",
                  "wing", "carbon_fiber_epoxy", size, [x_center, y, z_center], count=count, offset=offset)


def main_wing_spars(b: AssemblyBuilder, prefix: str, root_x: float, root_z: float, cr: float, ct: float, span: float,
                    sweep_deg: float, dihedral_deg: float, start_span: float, end_span: float,
                    chord_fractions: tuple[float, float], diameter: float, wall: float) -> None:
    sweep = math.tan(math.radians(sweep_deg))
    dihedral = math.tan(math.radians(dihedral_deg))
    for side, suffix in ((1, "r"), (-1, "l")):
        for s_index, frac in enumerate(chord_fractions):
            start = (root_x - sweep * start_span + frac * (cr + (ct - cr) * start_span / span),
                     side * start_span, root_z + dihedral * start_span)
            end = (root_x - sweep * end_span + frac * (cr + (ct - cr) * end_span / span),
                   side * end_span, root_z + dihedral * end_span)
            b.tube(f"wing.spar.{prefix}.{suffix}.s{s_index}", f"{prefix.upper()} {suffix.upper()} wing spar {s_index + 1}",
                   "wing", "carbon_fiber_epoxy", start, end, diameter, wall)


def engine_common(b: AssemblyBuilder, sid: str, subsystem: str, y: float, x_inlet: float, z_center: float,
                  length: float, inlet_d: float, outlet_d: float, wall: float, fan_d: float, fan_x: float,
                  fan_thickness: float, spinner_length: float, spinner_end_d: float, exhaust_length: float,
                  exhaust_end_d: float, pylon_x: float, pylon_size: tuple[float, float, float],
                  pylon_y: float, pylon_z: float, gearbox_size: tuple[float, float, float],
                  gearbox_z: float, fuel_start: tuple[float, float, float], fuel_end: tuple[float, float, float]) -> None:
    """Nacelle, fan, spinner, exhaust, pylon, reverser, gearbox, and fuel line."""
    b.nacelle(f"propulsion.{sid}.nacelle", f"{sid} nacelle", subsystem, "carbon_fiber_epoxy",
              {"length_m": length, "inlet_diameter_m": inlet_d, "outlet_diameter_m": outlet_d,
               "wall_thickness_m": wall}, [x_inlet, y, z_center])
    b.rod(f"propulsion.{sid}.fan", f"{sid} fan disk", subsystem, "titanium_ti6al4v",
          [fan_x, y, z_center], [fan_x + fan_thickness, y, z_center], fan_d)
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
          list(gearbox_size), [x_inlet + 1.6, y + pylon_y, gearbox_z])
    b.box(f"propulsion.{sid}.reverser_r", f"{sid} thrust reverser cascade right", subsystem, "aluminum_6061_t6",
          [length * 0.45, 0.08, inlet_d * 0.34], [x_inlet + length * 0.42, y + inlet_d * 0.50, z_center])
    b.box(f"propulsion.{sid}.reverser_l", f"{sid} thrust reverser cascade left", subsystem, "aluminum_6061_t6",
          [length * 0.45, 0.08, inlet_d * 0.34], [x_inlet + length * 0.42, y - inlet_d * 0.50, z_center])
    b.tube(f"propulsion.{sid}.fuel_line", f"{sid} fuel feed line", subsystem, "titanium_ti6al4v",
           fuel_start, fuel_end, 0.06, 0.010)
    b.rod(f"propulsion.{sid}.mount_front", f"{sid} forward engine mount", subsystem, "titanium_ti6al4v",
          [x_inlet + 0.35 * length, y, z_center + inlet_d * 0.45],
          [x_inlet + 0.35 * length, y, z_center + inlet_d * 0.62], 0.20)
    b.rod(f"propulsion.{sid}.mount_aft", f"{sid} aft engine mount", subsystem, "titanium_ti6al4v",
          [x_inlet + 0.72 * length, y, z_center + outlet_d * 0.40],
          [x_inlet + 0.72 * length, y, z_center + inlet_d * 0.58], 0.18)


def wheel_params(D: float, W: float, Dr: float, ri: float, rh: float, t: float, rim_w: float, hub_w: float,
                 spokes: int, spoke_w: float, spoke_d: float) -> dict[str, Any]:
    return {"outer_diameter_m": D, "width_m": W, "rim_diameter_m": Dr, "tire_thickness_m": t,
            "rim_width_m": rim_w, "rim_inner_diameter_m": ri, "hub_diameter_m": rh, "hub_width_m": hub_w,
            "spoke_count": spokes, "spoke_width_m": spoke_w, "spoke_depth_m": spoke_d}


# ---------------------------------------------------------------------------
# Boeing 757-200 concept
# ---------------------------------------------------------------------------

def build_757() -> dict[str, Any]:
    L, W, H = 47.32, 38.05, 13.56
    b = AssemblyBuilder("B752", "boeing-757-200-concept", "Boeing 757-200 concept assembly",
                        "Preliminary, to-scale 2-engine narrow-body airliner concept: fuselage shells, swept wings, "
                        "empennage, engines, landing gear, windows, doors, 200 seats, cargo, and systems. "
                        "Concept geometry for the loop engine; not OEM data and not airworthy.", (L, W, H), 115680.0)

    # Fuselage (z centreline = 5.5 m, nose at x = 0, tail at x = 47.32 m).
    zc = 5.5
    b.fuselage("fuselage.nose", "Nose and radome shell", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 5.4, "start_width_m": 0.24, "start_height_m": 0.24,
                "end_width_m": 3.70, "end_height_m": 4.01, "wall_thickness_m": 0.020}, [0.0, 0.0, zc])
    b.fuselage("fuselage.cabin", "Constant-section cabin barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 35.1, "start_width_m": 3.70, "start_height_m": 4.01,
                "end_width_m": 3.70, "end_height_m": 4.01, "wall_thickness_m": 0.020}, [5.4, 0.0, zc])
    b.fuselage("fuselage.tail", "Tail cone and APU bay shell", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 6.82, "start_width_m": 3.70, "start_height_m": 4.01,
                "end_width_m": 0.30, "end_height_m": 0.45, "wall_thickness_m": 0.018}, [40.5, 0.0, zc])
    b.box("fuselage.belly_fairing", "Wing-body belly fairing", "fuselage", "carbon_fiber_epoxy",
          [9.0, 1.3, 0.30], [16.0, 0.0, 4.10])
    b.box("fuselage.dorsal_fairing", "Dorsal fin fairing", "fuselage", "carbon_fiber_epoxy",
          [4.2, 0.45, 0.65], [41.3, 0.0, 7.15])

    # Wings.
    wing_root = (14.0, 0.0, 4.30)
    cr, ct, span, sweep, dihedral, tr, skin = 7.4, 2.2, 19.025, 25.0, 5.0, 0.12, 0.012
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"wing.{suffix}", f"{suffix.upper()} wing torsion box", "wing", "carbon_fiber_epoxy",
               {"root_chord_m": cr, "tip_chord_m": ct, "semi_span_m": span, "thickness_ratio": tr,
                "sweep_deg": sweep, "dihedral_deg": dihedral, "side": side, "skin_thickness_m": skin}, wing_root)
        b.box(f"wing.winglet.{suffix}", f"{suffix.upper()} wingtip fairing", "wing", "carbon_fiber_epoxy",
              [1.4, 0.10, 0.55], [5.55, side * 18.55, 6.02], rotation=[0.0, 55.0, 0.0])
        b.box(f"wing.aileron.{suffix}", f"{suffix.upper()} aileron", "wing", "aviation_aluminum_2024_t3",
              [0.70, 3.2, 0.06], [7.0, side * 15.7, 5.58])
        b.box(f"wing.flap_inboard.{suffix}", f"{suffix.upper()} inboard flap", "wing", "aviation_aluminum_2024_t3",
              [1.2, 3.3, 0.07], [15.9, side * 6.0, 4.78])
        b.box(f"wing.flap_outboard.{suffix}", f"{suffix.upper()} outboard flap", "wing", "aviation_aluminum_2024_t3",
              [0.9, 2.8, 0.06], [11.1, side * 10.4, 5.20])
        for f_index, y in enumerate((8.0, 12.5, 16.5)):
            b.box(f"wing.flap_fairing.{suffix}.{f_index}", f"{suffix.upper()} flap track fairing {f_index + 1}", "wing",
                  "carbon_fiber_epoxy", [2.1, 0.20, 0.38],
                  [wing_root[0] - math.tan(math.radians(sweep)) * y + 0.60 * (cr + (ct - cr) * y / span),
                   side * y, wing_root[2] + math.tan(math.radians(dihedral)) * y - 0.58])
    main_wing_ribs(b, "757", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral,
                   [(3.0, 1.50, 4, [3.8, 0.08, 0.42]), (9.2, 1.60, 4, [2.6, 0.07, 0.30]),
                    (15.2, 1.25, 4, [1.5, 0.06, 0.20])])
    main_wing_spars(b, "757", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.0, 18.6, (0.22, 0.68), 0.10, 0.012)

    # Empennage: horizontal stabiliser (two panels) and vertical fin (wing rotated 90 deg about X).
    stab_root = (41.2, 0.0, 6.10)
    stab_cr, stab_ct, stab_span, stab_sweep, stab_dih, stab_tr, stab_skin = 4.2, 1.5, 7.2, 30.0, 5.0, 0.10, 0.010
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"empennage.hstab.{suffix}", f"{suffix.upper()} horizontal stabiliser", "empennage", "carbon_fiber_epoxy",
               {"root_chord_m": stab_cr, "tip_chord_m": stab_ct, "semi_span_m": stab_span, "thickness_ratio": stab_tr,
                "sweep_deg": stab_sweep, "dihedral_deg": stab_dih, "side": side, "skin_thickness_m": stab_skin}, stab_root)
        b.box(f"empennage.elevator.{suffix}", f"{suffix.upper()} elevator", "empennage", "aviation_aluminum_2024_t3",
              [0.55, 3.6, 0.09], [44.35, side * 4.9, 6.95])
        for r_index in range(3):
            y = 1.4 + 1.2 * r_index
            chord = stab_cr + (stab_ct - stab_cr) * y / stab_span
            b.box(f"empennage.hstab_rib_in.{suffix}.{r_index}", f"{suffix.upper()} stabiliser inboard rib {r_index + 1}",
                  "empennage", "carbon_fiber_epoxy", [1.6, 0.05, 0.22],
                  [stab_root[0] - math.tan(math.radians(stab_sweep)) * y + 0.5 * chord,
                   side * y, stab_root[2] + math.tan(math.radians(stab_dih)) * y])
        for r_index in range(3):
            y = 4.6 + 0.8 * r_index
            chord = stab_cr + (stab_ct - stab_cr) * y / stab_span
            b.box(f"empennage.hstab_rib_out.{suffix}.{r_index}", f"{suffix.upper()} stabiliser outboard rib {r_index + 1}",
                  "empennage", "carbon_fiber_epoxy", [1.0, 0.05, 0.14],
                  [stab_root[0] - math.tan(math.radians(stab_sweep)) * y + 0.5 * chord,
                   side * y, stab_root[2] + math.tan(math.radians(stab_dih)) * y])
    fin_root = (39.5, 0.0, 6.40)
    fin_cr, fin_ct, fin_span, fin_sweep, fin_tr, fin_skin = 5.0, 2.2, 7.16, 40.0, 0.08, 0.012
    b.wing("empennage.fin", "Vertical fin torsion box", "empennage", "carbon_fiber_epoxy",
           {"root_chord_m": fin_cr, "tip_chord_m": fin_ct, "semi_span_m": fin_span, "thickness_ratio": fin_tr,
            "sweep_deg": fin_sweep, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": fin_skin},
           fin_root, rotation=[90.0, 0.0, 0.0])
    fin_sweep_t = math.tan(math.radians(fin_sweep))
    for s_index, frac in enumerate((0.24, 0.70)):
        s0, s1 = 0.4, 6.8
        p0 = (fin_root[0] - fin_sweep_t * s0 + frac * (fin_cr + (fin_ct - fin_cr) * s0 / fin_span),
              fin_root[1], fin_root[2] + s0)
        p1 = (fin_root[0] - fin_sweep_t * s1 + frac * (fin_cr + (fin_ct - fin_cr) * s1 / fin_span),
              fin_root[1], fin_root[2] + s1)
        b.tube(f"empennage.fin_spar.{s_index}", f"Fin spar {s_index + 1}", "empennage", "carbon_fiber_epoxy",
               p0, p1, 0.08, 0.010)
    b.box("empennage.fin_tip", "Fin tip fairing", "empennage", "carbon_fiber_epoxy",
          [1.3, 0.12, 0.35], [36.3, 0.0, 13.37])
    b.rod("empennage.rudder_actuator", "Rudder actuator", "empennage", "titanium_ti6al4v",
          [43.3, 0.0, 7.2], [44.0, 0.0, 7.2], 0.14)

    # Engines: two underwing turbofans.
    for side, suffix in ((-1, "l"), (1, "r")):
        y_engine = side * 5.70
        z_engine = 3.75
        inlet_x = 10.20
        engine_common(
            b, f"b752_{suffix}", "propulsion", y_engine, inlet_x, z_engine,
            length=4.8, inlet_d=2.20, outlet_d=1.75, wall=0.020, fan_d=2.02, fan_x=inlet_x + 1.20,
            fan_thickness=0.06, spinner_length=0.85, spinner_end_d=0.52, exhaust_length=2.0, exhaust_end_d=0.55,
            pylon_x=13.0, pylon_size=(3.2, 0.20, 0.55), pylon_y=0.0, pylon_z=5.05,
            gearbox_size=(0.9, 0.45, 0.42), gearbox_z=z_engine - 1.52,
            fuel_start=(13.8, y_engine, z_engine - 1.28), fuel_end=(13.8, side * 2.2, 4.45))

    # Landing gear: nose gear (2 wheels), two main legs (2 wheels each).
    nose_wheel = wheel_params(0.92, 0.30, 0.52, 0.36, 0.16, 0.035, 0.24, 0.18, 8, 0.035, 0.06)
    b.wheel("landing_gear.nose_wheel", "Nose gear wheel pair", "landing_gear", nose_wheel,
            [4.5, -0.27, 0.46], count=2, offset=[0.0, 0.54, 0.0], material_id="rubber_tire")
    b.rod("landing_gear.nose_strut", "Nose gear strut", "landing_gear", "aviation_aluminum_7075_t6",
          [4.5, 0.0, 2.75], [4.5, 0.0, 0.62], 0.22)
    b.rod("landing_gear.nose_axle", "Nose gear axle", "landing_gear", "steel_1018_nominal",
          [4.5, -0.46, 0.46], [4.5, 0.46, 0.46], 0.12)
    b.box("landing_gear.nose_torque_link", "Nose gear torque link", "landing_gear", "aviation_aluminum_7075_t6",
          [0.12, 0.10, 0.62], [4.40, 0.0, 1.42])
    b.tube("landing_gear.nose_drag_brace", "Nose gear drag brace", "landing_gear", "aviation_aluminum_7075_t6",
           [4.5, 0.0, 2.20], [3.45, 0.0, 3.55], 0.11, 0.014)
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
              "aviation_aluminum_7075_t6", [21.7, y_gear, 3.35], [21.7, y_gear, 0.72], 0.28)
        b.box(f"landing_gear.main_bogie.{suffix}", f"{suffix.upper()} main gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [2.05, 0.26, 0.22], [21.7, y_gear, 0.72])
        b.rod(f"landing_gear.main_axle.{suffix}", f"{suffix.upper()} main gear axle", "landing_gear",
              "steel_1018_nominal", [20.7, y_gear, 0.55], [22.7, y_gear, 0.55], 0.14)
        b.tube(f"landing_gear.main_drag_brace.{suffix}", f"{suffix.upper()} main gear drag brace", "landing_gear",
               "aviation_aluminum_7075_t6", [21.7, y_gear, 2.85], [22.9, y_gear, 3.75], 0.13, 0.016)
        b.tube(f"landing_gear.main_side_brace.{suffix}", f"{suffix.upper()} main gear side brace", "landing_gear",
               "aviation_aluminum_7075_t6", [21.7, y_gear, 2.55], [21.7, side * 1.75, 3.35], 0.12, 0.016)
        b.box(f"landing_gear.main_torque_link.{suffix}", f"{suffix.upper()} main gear torque link", "landing_gear",
              "aviation_aluminum_7075_t6", [0.14, 0.12, 0.78], [21.55, y_gear, 1.55])
        b.box(f"landing_gear.main_door.{suffix}", f"{suffix.upper()} main gear door", "landing_gear",
              "carbon_fiber_epoxy", [2.6, 0.62, 0.05], [21.7, side * 2.15, 3.42])

    # Windows, doors, and cockpit glazing.
    for side, suffix in ((-1, "l"), (1, "r")):
        b.box(f"fuselage.cabin_window.{suffix}", f"{suffix.upper()} cabin window row", "fuselage", "glass_laminated",
              [0.27, 0.025, 0.36], [7.0, side * 1.765, 6.15], count=36, offset=[0.82, 0.0, 0.0])
        b.box(f"fuselage.passenger_door.{suffix}", f"{suffix.upper()} passenger doors", "fuselage", "aluminum_6061_t6",
              [0.95, 0.05, 1.50], [6.3, side * 1.70, 5.70], count=4, offset=[11.0, 0.0, 0.0])
        b.box(f"payload.cargo_door.{suffix}", f"{suffix.upper()} cargo doors", "payload", "aluminum_6061_t6",
              [1.30, 0.05, 0.85], [9.0, side * 1.50, 4.30], count=2, offset=[18.0, 0.0, 0.0])
        b.box(f"fuselage.cockpit_side_window.{suffix}", f"{suffix.upper()} cockpit side window", "fuselage",
              "glass_laminated", [0.58, 0.04, 0.42], [4.45, side * 1.28, 5.95])
        b.box(f"fuselage.windshield.{suffix}", f"{suffix.upper()} cockpit windshield", "fuselage",
              "glass_laminated", [0.06, 0.82, 0.56], [3.80, side * 0.55, 6.12])
    b.box("fuselage.door_1l", "Forward left service door", "fuselage", "aluminum_6061_t6", [0.86, 0.05, 1.30],
          [7.4, -1.70, 5.70])

    # Cabin: 200 seats (32 premium + 168 economy), floor beams, frames, bins, galleys, lavatories.
    floor_z = 5.0
    add_seat_block(b, "premium", 7.2, [-1.05, -0.50, 0.50, 1.05], 8, 1.05, floor_z, 0.52, "seat_foam")
    add_seat_block(b, "economy", 17.0, [-1.19, -0.72, -0.25, 0.25, 0.72, 1.19], 28, 0.78, floor_z, 0.44, "seat_foam")
    b.box("cabin.floor_beam", "Cabin floor beam", "cabin", "carbon_fiber_epoxy", [0.10, 3.30, 0.14],
          [6.0, 0.0, 4.93], count=41, offset=[0.85, 0.0, 0.0])
    for side, suffix in ((-1, "l"), (1, "r")):
        b.box(f"cabin.frame.{suffix}", f"{suffix.upper()} cabin frame", "cabin", "aviation_aluminum_2024_t3",
              [0.08, 0.08, 1.80], [6.6, side * 1.25, 5.85], count=20, offset=[1.72, 0.0, 0.0])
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
          [0.08, 2.10, 0.10], [8.75, 0.0, 4.52])
    b.box("payload.cargo_barrier_aft", "Aft cargo barrier", "payload", "carbon_fiber_epoxy",
          [0.08, 2.10, 0.10], [38.45, 0.0, 4.52])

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
               [14.0, side * 2.5, 4.62], [13.0, side * 6.5, 4.42], 0.045, 0.008)
        b.tube(f"systems.fuel_vent.{suffix}", f"{suffix.upper()} wing fuel vent", "systems", "titanium_ti6al4v",
               [15.5, side * 4.0, 4.75], [13.9, side * 9.0, 5.10], 0.032, 0.006)
        b.tube(f"systems.fuel_tank.{suffix}", f"{suffix.upper()} wing fuel tank bladder", "systems", "carbon_fiber_epoxy",
               [16.192, side * 2.5, 4.52], [12.875, side * 8.0, 5.02], 0.45, 0.010)
        b.rod(f"systems.flight_control_actuator_wing.{suffix}", f"{suffix.upper()} wing flight-control actuator",
              "systems", "titanium_ti6al4v", [15.0, side * 3.0, 4.52], [15.8, side * 3.0, 4.52], 0.12)
        b.rod(f"systems.flight_control_actuator_stab.{suffix}", f"{suffix.upper()} stabiliser actuator",
              "systems", "titanium_ti6al4v", [41.5, side * 1.05, 6.32], [42.2, side * 1.05, 6.32], 0.10)
    b.fuselage("systems.apu", "Auxiliary power unit shell", "systems", "titanium_ti6al4v",
               {"length_m": 1.2, "start_width_m": 0.75, "start_height_m": 0.75,
                "end_width_m": 0.56, "end_height_m": 0.56, "wall_thickness_m": 0.015}, [45.2, 0.0, 5.5])
    b.tube("systems.apu_exhaust", "APU exhaust tube", "systems", "titanium_ti6al4v",
           [46.6, 0.0, 5.1], [47.2, 0.0, 5.1], 0.18, 0.012)
    for i, x in enumerate((12.0, 25.5, 37.5)):
        b.box(f"systems.antenna.{i}", f"Fuselage antenna {i + 1}", "systems", "aluminum_6061_t6",
              [0.26, 0.04, 0.24], [x, 0.0, 7.61])
    b.box("systems.lithium_battery", "Main aircraft battery", "systems", "lithium_ion_cell",
          [0.55, 0.40, 0.30], [3.75, 0.0, 4.95])
    b.box("systems.electrical_bus_l", "Left main electrical bus", "systems", "copper_wire",
          [0.35, 0.12, 0.08], [10.8, -0.90, 4.62])
    b.box("systems.electrical_bus_r", "Right main electrical bus", "systems", "copper_wire",
          [0.35, 0.12, 0.08], [10.8, 0.90, 4.62])

    # Phase 2 qualification bracket: a real mounting plate inside the cabin floor region.
    b.add("cabin.mounting_plate", "Mounting plate bracket", "cabin", "plate", "steel_1018_nominal",
          dict(PLATE_BRACKET_PARAMS), position=[20.0, -0.04, 4.94], part_number="B752-PLT-001")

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
    zc = 10.0
    hw, hh = 7.14, 8.41
    b.fuselage("fuselage.nose", "Nose and radome shell", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 10.0, "start_width_m": 0.40, "start_height_m": 0.50,
                "end_width_m": hw, "end_height_m": hh, "wall_thickness_m": 0.035}, [0.0, 0.0, zc])
    b.fuselage("fuselage.cabin_forward", "Forward double-deck barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 23.0, "start_width_m": hw, "start_height_m": hh,
                "end_width_m": hw, "end_height_m": hh, "wall_thickness_m": 0.035}, [10.0, 0.0, zc])
    b.fuselage("fuselage.cabin_aft", "Aft double-deck barrel", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 23.0, "start_width_m": hw, "start_height_m": hh,
                "end_width_m": hw * 0.985, "end_height_m": hh * 0.985, "wall_thickness_m": 0.035}, [33.0, 0.0, zc])
    b.fuselage("fuselage.tail", "Tail cone and APU bay shell", "fuselage", "carbon_fiber_epoxy",
               {"length_m": 16.72, "start_width_m": hw * 0.985, "start_height_m": hh * 0.985,
                "end_width_m": 0.60, "end_height_m": 0.80, "wall_thickness_m": 0.030}, [56.0, 0.0, zc])
    b.box("fuselage.wing_body_fairing", "Wing-body fairing", "fuselage", "carbon_fiber_epoxy",
          [12.0, 2.0, 0.40], [28.0, 0.0, 7.70])
    b.box("fuselage.dorsal_fin_fairing", "Dorsal fin fairing", "fuselage", "carbon_fiber_epoxy",
          [5.0, 0.4, 0.45], [59.8, 0.0, 12.75])

    # Wings.
    wing_root = (27.0, 0.0, 7.60)
    cr, ct, span, sweep, dihedral, tr, skin = 14.5, 3.2, 39.875, 33.0, 5.5, 0.12, 0.018
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"wing.{suffix}", f"{suffix.upper()} wing torsion box", "wing", "carbon_fiber_epoxy",
               {"root_chord_m": cr, "tip_chord_m": ct, "semi_span_m": span, "thickness_ratio": tr,
                "sweep_deg": sweep, "dihedral_deg": dihedral, "side": side, "skin_thickness_m": skin}, wing_root)
        b.box(f"wing.wingtip_fairing.{suffix}", f"{suffix.upper()} wingtip fairing", "wing", "carbon_fiber_epoxy",
              [2.4, 0.12, 0.55], [2.45, side * 39.25, 11.55], rotation=[0.0, 45.0, 0.0])
        b.box(f"wing.aileron_inboard.{suffix}", f"{suffix.upper()} inboard aileron", "wing", "aviation_aluminum_2024_t3",
              [0.9, 4.0, 0.08], [19.5, side * 32.0, 10.65])
        b.box(f"wing.aileron_outboard.{suffix}", f"{suffix.upper()} outboard aileron", "wing", "aviation_aluminum_2024_t3",
              [0.7, 2.8, 0.06], [11.5, side * 36.8, 11.20])
        for f_index, y in enumerate((10.0, 16.5, 23.0, 29.0)):
            b.box(f"wing.flap_track_fairing.{suffix}.{f_index}", f"{suffix.upper()} flap track fairing {f_index + 1}",
                  "wing", "carbon_fiber_epoxy", [3.0, 0.26, 0.48],
                  [wing_root[0] - math.tan(math.radians(sweep)) * y + 0.62 * (cr + (ct - cr) * y / span),
                   side * y, wing_root[2] + math.tan(math.radians(dihedral)) * y - 0.78])
    main_wing_ribs(b, "a380", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral,
                   [(6.0, 2.80, 4, [6.8, 0.10, 0.72]), (17.0, 2.80, 4, [4.8, 0.10, 0.48]),
                    (28.0, 2.80, 4, [3.2, 0.08, 0.30])])
    main_wing_spars(b, "a380", wing_root[0], wing_root[2], cr, ct, span, sweep, dihedral, 2.5, 38.6, (0.22, 0.68), 0.10, 0.012)

    # Empennage.
    stab_root = (61.0, 0.0, 11.90)
    stab_cr, stab_ct, stab_span, stab_sweep, stab_dih, stab_tr, stab_skin = 5.6, 2.0, 14.8, 32.0, 6.0, 0.10, 0.012
    for side, suffix in ((-1, "l"), (1, "r")):
        b.wing(f"empennage.hstab.{suffix}", f"{suffix.upper()} horizontal stabiliser", "empennage", "carbon_fiber_epoxy",
               {"root_chord_m": stab_cr, "tip_chord_m": stab_ct, "semi_span_m": stab_span, "thickness_ratio": stab_tr,
                "sweep_deg": stab_sweep, "dihedral_deg": stab_dih, "side": side, "skin_thickness_m": stab_skin}, stab_root)
        b.box(f"empennage.elevator.{suffix}", f"{suffix.upper()} elevator", "empennage", "aviation_aluminum_2024_t3",
              [0.50, 6.8, 0.06], [66.0, side * 9.8, 13.08])
        for r_index in range(3):
            y = 1.8 + 1.3 * r_index
            chord = stab_cr + (stab_ct - stab_cr) * y / stab_span
            b.box(f"empennage.hstab_rib_in.{suffix}.{r_index}", f"{suffix.upper()} stabiliser inboard rib {r_index + 1}",
                  "empennage", "carbon_fiber_epoxy", [2.2, 0.07, 0.30],
                  [stab_root[0] - math.tan(math.radians(stab_sweep)) * y + 0.5 * chord,
                   side * y, stab_root[2] + math.tan(math.radians(stab_dih)) * y])
        for r_index in range(3):
            y = 8.5 + 1.8 * r_index
            chord = stab_cr + (stab_ct - stab_cr) * y / stab_span
            b.box(f"empennage.hstab_rib_out.{suffix}.{r_index}", f"{suffix.upper()} stabiliser outboard rib {r_index + 1}",
                  "empennage", "carbon_fiber_epoxy", [1.4, 0.06, 0.20],
                  [stab_root[0] - math.tan(math.radians(stab_sweep)) * y + 0.5 * chord,
                   side * y, stab_root[2] + math.tan(math.radians(stab_dih)) * y])
    fin_root = (58.0, 0.0, 13.80)
    fin_cr, fin_ct, fin_span, fin_sweep, fin_tr, fin_skin = 7.6, 2.6, 10.29, 40.0, 0.08, 0.016
    b.wing("empennage.fin", "Vertical fin torsion box", "empennage", "carbon_fiber_epoxy",
           {"root_chord_m": fin_cr, "tip_chord_m": fin_ct, "semi_span_m": fin_span, "thickness_ratio": fin_tr,
            "sweep_deg": fin_sweep, "dihedral_deg": 0.0, "side": 1, "skin_thickness_m": fin_skin},
           fin_root, rotation=[90.0, 0.0, 0.0])
    fin_sweep_t = math.tan(math.radians(fin_sweep))
    for s_index, frac in enumerate((0.24, 0.70)):
        s0, s1 = 0.5, 9.8
        p0 = (fin_root[0] - fin_sweep_t * s0 + frac * (fin_cr + (fin_ct - fin_cr) * s0 / fin_span),
              fin_root[1], fin_root[2] + s0)
        p1 = (fin_root[0] - fin_sweep_t * s1 + frac * (fin_cr + (fin_ct - fin_cr) * s1 / fin_span),
              fin_root[1], fin_root[2] + s1)
        b.tube(f"empennage.fin_spar.{s_index}", f"Fin spar {s_index + 1}", "empennage", "carbon_fiber_epoxy",
               p0, p1, 0.12, 0.015)
    b.box("empennage.fin_tip", "Fin tip fairing", "empennage", "carbon_fiber_epoxy",
          [1.7, 0.16, 0.45], [53.0, 0.0, 23.86])
    b.rod("empennage.rudder_actuator", "Rudder actuator", "empennage", "titanium_ti6al4v",
          [63.8, 0.0, 14.9], [64.8, 0.0, 14.9], 0.18)

    # Engines: four underwing turbofans.
    engine_specs = [("inboard_l", -12.5, 7.45), ("inboard_r", 12.5, 7.45), ("outboard_l", -24.5, 8.60), ("outboard_r", 24.5, 8.60)]
    for sid, y_engine, z_engine in engine_specs:
        side = -1 if y_engine < 0 else 1
        engine_common(
            b, f"a388_{sid}", "propulsion", y_engine, 8.80, z_engine,
            length=7.0, inlet_d=3.10, outlet_d=2.60, wall=0.025, fan_d=2.80, fan_x=9.90,
            fan_thickness=0.04, spinner_length=0.95, spinner_end_d=0.62, exhaust_length=2.4, exhaust_end_d=0.80,
            pylon_x=16.0, pylon_size=(6.0, 0.22, 0.55), pylon_y=0.0,
            pylon_z=wing_root[2] + math.tan(math.radians(dihedral)) * abs(y_engine) + 0.10,
            gearbox_size=(1.10, 0.55, 0.48), gearbox_z=z_engine - 1.67,
            fuel_start=(13.6, y_engine, z_engine - 1.48), fuel_end=(14.0, side * 18.0, 9.10))

    # Landing gear: 22 wheels = 2 nose + 8 wing + 12 body.
    nose_wheel = wheel_params(1.12, 0.42, 0.60, 0.40, 0.18, 0.035, 0.34, 0.24, 10, 0.05, 0.10)
    b.wheel("landing_gear.nose_wheels", "Nose gear wheel pair", "landing_gear", nose_wheel,
            [5.5, -0.39, 0.56], count=2, offset=[0.0, 0.78, 0.0], material_id="rubber_tire")
    b.rod("landing_gear.nose_strut", "Nose gear strut", "landing_gear", "aviation_aluminum_7075_t6",
          [5.5, 0.0, 4.30], [5.5, 0.0, 0.74], 0.28)
    b.rod("landing_gear.nose_axle", "Nose gear axle", "landing_gear", "steel_1018_nominal",
          [5.5, -0.60, 0.56], [5.5, 0.60, 0.56], 0.15)
    b.box("landing_gear.nose_torque_link", "Nose gear torque link", "landing_gear", "aviation_aluminum_7075_t6",
          [0.15, 0.12, 0.85], [5.36, 0.0, 2.05])
    b.tube("landing_gear.nose_drag_brace", "Nose gear drag brace", "landing_gear", "aviation_aluminum_7075_t6",
           [5.5, 0.0, 3.40], [4.15, 0.0, 5.10], 0.14, 0.018)
    b.box("landing_gear.nose_door_l", "Nose gear door left", "landing_gear", "carbon_fiber_epoxy",
          [2.0, 0.72, 0.06], [5.0, -1.15, 5.72])
    b.box("landing_gear.nose_door_r", "Nose gear door right", "landing_gear", "carbon_fiber_epoxy",
          [2.0, 0.72, 0.06], [5.0, 1.15, 5.72])
    main_wheel = wheel_params(1.40, 0.50, 0.75, 0.50, 0.22, 0.040, 0.42, 0.30, 12, 0.06, 0.12)
    # Body gear: two legs, each with 3 axles x 2 wheels = 6 wheels.
    for side, suffix in ((-1, "l"), (1, "r")):
        y0 = side * 3.1
        y_pair_start = y0 - 0.36
        for axle_index, axle_x in enumerate((21.8, 23.0, 24.2)):
            b.wheel(f"landing_gear.body_wheels.{suffix}.{axle_index}", f"{suffix.upper()} body gear wheel pair {axle_index + 1}",
                    "landing_gear", main_wheel, [axle_x, y_pair_start, 0.70], count=2, offset=[0.0, 0.72, 0.0],
                    material_id="rubber_tire")
            b.rod(f"landing_gear.body_axle.{suffix}.{axle_index}", f"{suffix.upper()} body gear axle {axle_index + 1}",
                  "landing_gear", "steel_1018_nominal", [axle_x, y0 - 0.55, 0.70], [axle_x, y0 + 0.55, 0.70], 0.17)
        b.rod(f"landing_gear.body_strut.{suffix}", f"{suffix.upper()} body gear strut", "landing_gear",
              "aviation_aluminum_7075_t6", [23.0, y0, 5.85], [23.0, y0, 0.95], 0.36)
        b.box(f"landing_gear.body_bogie.{suffix}", f"{suffix.upper()} body gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [3.1, 0.30, 0.26], [23.0, y0, 0.93])
        b.tube(f"landing_gear.body_side_brace.{suffix}", f"{suffix.upper()} body gear side brace", "landing_gear",
               "aviation_aluminum_7075_t6", [23.0, y0, 4.65], [23.0, side * 2.25, 5.75], 0.15, 0.020)
        b.box(f"landing_gear.body_door.{suffix}", f"{suffix.upper()} body gear door", "landing_gear",
              "carbon_fiber_epoxy", [3.2, 0.08, 1.05], [23.0, side * 4.25, 5.45])
        # Wing gear: two legs, each with 2 axles x 2 wheels = 4 wheels.
        y_wing = side * 6.2
        y_wing_pair_start = y_wing - 0.36
        for axle_index, axle_x in enumerate((31.2, 32.8)):
            b.wheel(f"landing_gear.wing_wheels.{suffix}.{axle_index}", f"{suffix.upper()} wing gear wheel pair {axle_index + 1}",
                    "landing_gear", main_wheel, [axle_x, y_wing_pair_start, 0.70], count=2, offset=[0.0, 0.72, 0.0],
                    material_id="rubber_tire")
            b.rod(f"landing_gear.wing_axle.{suffix}.{axle_index}", f"{suffix.upper()} wing gear axle {axle_index + 1}",
                  "landing_gear", "steel_1018_nominal", [axle_x, y_wing - 0.55, 0.70], [axle_x, y_wing + 0.55, 0.70], 0.16)
        b.rod(f"landing_gear.wing_strut.{suffix}", f"{suffix.upper()} wing gear strut", "landing_gear",
              "aviation_aluminum_7075_t6", [32.0, y_wing, 7.25], [32.0, y_wing, 0.95], 0.32)
        b.box(f"landing_gear.wing_bogie.{suffix}", f"{suffix.upper()} wing gear bogie beam", "landing_gear",
              "titanium_ti6al4v", [2.1, 0.28, 0.24], [32.0, y_wing, 0.93])
        b.tube(f"landing_gear.wing_drag_brace.{suffix}", f"{suffix.upper()} wing gear drag brace", "landing_gear",
               "aviation_aluminum_7075_t6", [32.0, y_wing, 5.60], [31.0, side * 4.40, 7.55], 0.15, 0.020)
        b.box(f"landing_gear.wing_door.{suffix}", f"{suffix.upper()} wing gear door", "landing_gear",
              "carbon_fiber_epoxy", [2.6, 0.08, 0.95], [32.0, side * 7.10, 6.95])

    # Windows, doors, cockpit glazing.
    for side, suffix in ((-1, "l"), (1, "r")):
        b.box(f"fuselage.main_deck_window.{suffix}", f"{suffix.upper()} main-deck window row", "fuselage", "glass_laminated",
              [0.28, 0.025, 0.38], [12.8, side * 3.535, 10.25], count=48, offset=[0.90, 0.0, 0.0])
        b.box(f"fuselage.upper_deck_window.{suffix}", f"{suffix.upper()} upper-deck window row", "fuselage", "glass_laminated",
              [0.26, 0.025, 0.34], [12.9, side * 2.625, 12.85], count=34, offset=[0.86, 0.0, 0.0])
        b.box(f"fuselage.main_deck_door.{suffix}", f"{suffix.upper()} main-deck passenger doors", "fuselage", "aluminum_6061_t6",
              [1.05, 0.05, 1.75], [11.0, side * 3.48, 10.15], count=5, offset=[10.2, 0.0, 0.0])
        b.box(f"fuselage.upper_deck_door.{suffix}", f"{suffix.upper()} upper-deck passenger doors", "fuselage", "aluminum_6061_t6",
              [0.95, 0.05, 1.45], [12.0, side * 2.55, 12.65], count=4, offset=[10.5, 0.0, 0.0])
        b.box(f"payload.cargo_door.{suffix}", f"{suffix.upper()} cargo doors", "payload", "aluminum_6061_t6",
              [1.50, 0.05, 1.15], [14.0, side * 3.15, 8.10], count=2, offset=[24.0, 0.0, 0.0])
        b.box(f"fuselage.cockpit_side_window.{suffix}", f"{suffix.upper()} cockpit side window", "fuselage",
              "glass_laminated", [0.80, 0.05, 0.55], [7.2, side * 2.10, 10.70])
        b.box(f"fuselage.windshield.{suffix}", f"{suffix.upper()} cockpit windshield", "fuselage",
              "glass_laminated", [0.07, 1.15, 0.75], [6.3, side * 0.85, 10.95])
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
              [0.10, 0.10, 2.80], [11.2, side * 3.25, 10.15], count=24, offset=[1.85, 0.0, 0.0])
        b.box(f"cabin.upper_frame.{suffix}", f"{suffix.upper()} upper-deck frame", "cabin", "aviation_aluminum_2024_t3",
              [0.08, 0.08, 1.50], [12.2, side * 2.10, 12.55], count=18, offset=[1.95, 0.0, 0.0])
        b.box(f"cabin.main_overhead_bin.{suffix}", f"{suffix.upper()} main-deck overhead bin", "cabin", "carbon_fiber_epoxy",
              [1.60, 0.26, 0.22], [12.0, side * 2.90, 11.58], count=17, offset=[2.40, 0.0, 0.0])
        b.box(f"cabin.upper_overhead_bin.{suffix}", f"{suffix.upper()} upper-deck overhead bin", "cabin", "carbon_fiber_epoxy",
              [1.40, 0.20, 0.18], [12.5, side * 2.02, 13.15], count=14, offset=[2.40, 0.0, 0.0])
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
          [11.75, -1.55, 12.78])
    b.box("cabin.upper_lavatory_r", "Upper-deck lavatory right", "cabin", "carbon_fiber_epoxy", [0.7, 0.7, 1.20],
          [11.75, 1.55, 12.78])
    b.box("cabin.aft_lounge", "Aft upper-deck lounge divider", "cabin", "carbon_fiber_epoxy", [0.12, 3.8, 1.6],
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
              [0.50, 0.80, 0.70], [x, y, 7.80])
    b.box("systems.air_conditioning_pack_l", "Air-conditioning pack left", "systems", "aluminum_6061_t6",
          [1.40, 1.00, 0.80], [11.2, -0.55, 8.40])
    b.box("systems.air_conditioning_pack_r", "Air-conditioning pack right", "systems", "aluminum_6061_t6",
          [1.40, 1.00, 0.80], [12.6, 0.55, 8.40])
    for side, suffix in ((-1, "l"), (1, "r")):
        for o_index, x in enumerate((10.5, 11.9)):
            b.rod(f"systems.oxygen_bottle.{suffix}.{o_index}", f"{suffix.upper()} oxygen bottle {o_index + 1}", "systems",
                  "titanium_ti6al4v", [x, side * 1.35, 8.55], [x + 0.0, side * 1.35, 9.35], 0.24)
        b.tube(f"systems.hydraulic_line.{suffix}", f"{suffix.upper()} hydraulic line", "systems", "titanium_ti6al4v",
               [10.5, side * 1.85, 8.80], [54.0, side * 1.85, 8.80], 0.06, 0.010)
        b.box(f"systems.electrical_tray.{suffix}", f"{suffix.upper()} electrical tray", "systems", "aluminum_6061_t6",
              [20.0, 0.40, 0.08], [28.0, side * 1.60, 8.95])
        b.tube(f"systems.wiring.{suffix}", f"{suffix.upper()} wiring harness", "systems", "copper_wire",
               [10.5, side * 1.25, 8.70], [54.0, side * 1.25, 8.70], 0.032, 0.008)
        b.tube(f"systems.fuel_line.{suffix}", f"{suffix.upper()} wing fuel line", "systems", "titanium_ti6al4v",
               [24.0, side * 6.0, 7.75], [16.5, side * 18.0, 9.10], 0.060, 0.010)
        b.tube(f"systems.fuel_vent.{suffix}", f"{suffix.upper()} wing fuel vent", "systems", "titanium_ti6al4v",
               [33.0, side * 5.0, 8.00], [27.0, side * 12.0, 8.80], 0.040, 0.008)
        b.tube(f"systems.fuel_tank.{suffix}", f"{suffix.upper()} wing fuel tank bladder", "systems", "carbon_fiber_epoxy",
               [29.504, side * 6.0, 8.727], [18.431, side * 20.0, 10.076], 0.60, 0.012)
        b.rod(f"systems.flight_control_actuator_wing.{suffix}", f"{suffix.upper()} inboard wing actuator", "systems",
              "titanium_ti6al4v", [24.5, side * 4.5, 7.50], [25.5, side * 4.5, 7.50], 0.14)
        b.rod(f"systems.flight_control_actuator_wing_out.{suffix}", f"{suffix.upper()} outboard wing actuator", "systems",
              "titanium_ti6al4v", [17.5, side * 20.0, 9.00], [18.5, side * 20.0, 9.00], 0.13)
        b.rod(f"systems.flight_control_actuator_stab.{suffix}", f"{suffix.upper()} stabiliser actuator", "systems",
              "titanium_ti6al4v", [61.0, side * 1.20, 11.70], [61.8, side * 1.20, 11.70], 0.12)
        b.box(f"systems.air_conditioning_duct.{suffix}", f"{suffix.upper()} cabin air duct", "systems", "aluminum_6061_t6",
              [0.25, 0.25, 1.10], [12.0, side * 2.20, 9.65])
    b.tube("systems.hydraulic_line_center", "Centre hydraulic line", "systems", "titanium_ti6al4v",
           [10.5, 0.0, 8.65], [54.0, 0.0, 8.65], 0.055, 0.010)
    b.box("systems.lithium_battery_l", "Main aircraft battery left", "systems", "lithium_ion_cell",
          [0.90, 0.65, 0.34], [9.6, -0.80, 8.35])
    b.box("systems.lithium_battery_r", "Main aircraft battery right", "systems", "lithium_ion_cell",
          [0.90, 0.65, 0.34], [9.6, 0.80, 8.35])
    b.box("systems.electrical_bus_l", "Left main electrical bus", "systems", "copper_wire",
          [0.45, 0.16, 0.10], [10.8, -1.40, 8.90])
    b.box("systems.electrical_bus_r", "Right main electrical bus", "systems", "copper_wire",
          [0.45, 0.16, 0.10], [10.8, 1.40, 8.90])
    b.fuselage("systems.apu", "Auxiliary power unit shell", "systems", "titanium_ti6al4v",
               {"length_m": 2.0, "start_width_m": 0.95, "start_height_m": 0.95,
                "end_width_m": 0.68, "end_height_m": 0.68, "wall_thickness_m": 0.020}, [69.0, 0.0, 10.0])
    b.tube("systems.apu_exhaust", "APU exhaust tube", "systems", "titanium_ti6al4v",
           [70.8, 0.0, 9.6], [72.3, 0.0, 9.6], 0.30, 0.015)
    for i, x in enumerate((14.0, 29.0, 44.0, 53.0)):
        b.box(f"systems.antenna.{i}", f"Fuselage antenna {i + 1}", "systems", "aluminum_6061_t6",
              [0.32, 0.05, 0.26], [x, 0.0, 14.30])
    b.fuselage("systems.ram_air_inlet", "Ram-air inlet shell", "systems", "titanium_ti6al4v",
               {"length_m": 0.9, "start_width_m": 0.22, "start_height_m": 0.18,
                "end_width_m": 0.45, "end_height_m": 0.38, "wall_thickness_m": 0.010}, [31.0, 0.0, 10.8])

    # Phase 2 qualification bracket: a real mounting plate inside the main-deck floor region.
    b.add("cabin.mounting_plate", "Mounting plate bracket", "cabin", "plate", "steel_1018_nominal",
          dict(PLATE_BRACKET_PARAMS), position=[34.0, -0.04, 9.0], part_number="A388-PLT-001")

    return b.to_spec()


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
    if max_depth < 1:
        errors.append("hierarchy max_depth must be at least 1")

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
        "plate_component_id": plate_components[0]["id"] if len(plate_components) == 1 else None,
    }


def main() -> int:
    specs = [
        ("boeing_757_200.json", build_757(), 400),
        ("airbus_a380_800.json", build_a380(), 700),
    ]
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    ok = True
    for name, spec, min_instances in specs:
        report = check_spec(spec, min_instances)
        if not report["ok"]:
            ok = False
        path = OUT_DIR / name
        path.write_text(json.dumps(spec, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
        print(json.dumps(report, indent=2, sort_keys=True))
    if not ok:
        print("SELF-CHECK FAILED", flush=True)
        return 1
    print("SELF-CHECK PASSED", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
