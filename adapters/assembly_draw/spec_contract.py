"""AssemblySpec v1 validation and analytic estimates.

This module is intentionally self-contained and lives inside this adapter so
it never imports the builder or another adapter. It is based on the
``assembly_check`` contract copy and adds optional ``parent`` links, phase-3
``joints``, and kinematic tree validation. The contracts are
``docs/ASSEMBLY_CONTRACTS.md`` and ``docs/ASSEMBLY_PHASE2.md``.
"""
from __future__ import annotations

import copy
import math
import re
from typing import Any

SPEC_SCHEMA = "loop.assembly-spec.v1"
K_AIRFOIL = 0.6808833333333333
EPS = 1e-9
MIN_WALL_M = 0.001
MIN_SHELL_M = 0.0005
MAX_DIM_M = 100.0
MAX_INSTANCES = 5000

# density kg/m3, E Pa, Poisson, yield Pa (nominal screening values only)
MATERIALS: dict[str, dict[str, float]] = {
    "steel_1018_nominal": {"density_kg_m3": 7850.0, "elastic_modulus_pa": 205.0e9, "poisson_ratio": 0.29, "yield_strength_pa": 370.0e6},
    "aluminum_6061_t6": {"density_kg_m3": 2700.0, "elastic_modulus_pa": 68.9e9, "poisson_ratio": 0.33, "yield_strength_pa": 276.0e6},
    "aviation_aluminum_2024_t3": {"density_kg_m3": 2780.0, "elastic_modulus_pa": 73.1e9, "poisson_ratio": 0.33, "yield_strength_pa": 345.0e6},
    "aviation_aluminum_7075_t6": {"density_kg_m3": 2810.0, "elastic_modulus_pa": 71.7e9, "poisson_ratio": 0.33, "yield_strength_pa": 503.0e6},
    "titanium_ti6al4v": {"density_kg_m3": 4430.0, "elastic_modulus_pa": 113.8e9, "poisson_ratio": 0.342, "yield_strength_pa": 880.0e6},
    "carbon_fiber_epoxy": {"density_kg_m3": 1600.0, "elastic_modulus_pa": 70.0e9, "poisson_ratio": 0.30, "yield_strength_pa": 600.0e6},
    "glass_laminated": {"density_kg_m3": 2500.0, "elastic_modulus_pa": 70.0e9, "poisson_ratio": 0.22, "yield_strength_pa": 70.0e6},
    "rubber_tire": {"density_kg_m3": 1100.0, "elastic_modulus_pa": 0.01e9, "poisson_ratio": 0.49, "yield_strength_pa": 15.0e6},
    "seat_foam": {"density_kg_m3": 60.0, "elastic_modulus_pa": 0.005e9, "poisson_ratio": 0.30, "yield_strength_pa": 0.2e6},
    "copper_wire": {"density_kg_m3": 8960.0, "elastic_modulus_pa": 110.0e9, "poisson_ratio": 0.34, "yield_strength_pa": 200.0e6},
    "lithium_ion_cell": {"density_kg_m3": 2400.0, "elastic_modulus_pa": 10.0e9, "poisson_ratio": 0.30, "yield_strength_pa": 100.0e6},
}

# length min/max, width min/max, height min/max, min instances, required subsystems
CLASS_RULES: dict[str, dict[str, Any]] = {
    "bicycle": {
        "length": (1.2, 2.5), "width": (0.3, 0.9), "height": (0.7, 1.5), "min_instances": 30,
        "subsystems": ["frame", "wheels", "drivetrain", "cockpit", "brakes"],
    },
    "car": {
        "length": (2.5, 6.5), "width": (1.2, 2.6), "height": (0.9, 2.3), "min_instances": 60,
        "subsystems": ["body", "wheels", "suspension", "steering", "powertrain", "cabin", "electrical", "thermal"],
    },
    "truck": {
        "length": (4.0, 18.0), "width": (1.8, 3.0), "height": (2.0, 4.5), "min_instances": 80,
        "subsystems": ["chassis", "cab", "cargo", "wheels", "suspension", "powertrain", "cabin", "brakes", "thermal"],
    },
    "airliner": {
        "length": (20.0, 90.0), "width": (20.0, 90.0), "height": (8.0, 30.0), "min_instances": 150,
        "subsystems": ["fuselage", "wing", "empennage", "propulsion", "landing_gear", "cabin", "systems", "payload"],
    },
}

KINDS = ("box", "plate", "tube", "rod", "wheel", "wing", "fuselage", "nacelle")
LINE_KINDS = ("tube", "rod")

PARAM_KEYS: dict[str, set[str]] = {
    "box": {"size_m"},
    "plate": {"length_m", "width_m", "thickness_m", "corner_radius_m", "hole_diameter_m", "hole_inset_m", "hole_count"},
    "tube": {"start_m", "end_m", "outer_diameter_m", "wall_thickness_m"},
    "rod": {"start_m", "end_m", "diameter_m"},
    "wheel": {
        "outer_diameter_m", "width_m", "rim_diameter_m", "tire_thickness_m", "rim_width_m",
        "rim_inner_diameter_m", "hub_diameter_m", "hub_width_m", "spoke_count",
        "spoke_width_m", "spoke_depth_m",
    },
    "wing": {
        "root_chord_m", "tip_chord_m", "semi_span_m", "thickness_ratio", "sweep_deg",
        "dihedral_deg", "side", "skin_thickness_m",
    },
    "fuselage": {"length_m", "start_width_m", "start_height_m", "end_width_m", "end_height_m", "wall_thickness_m"},
    "nacelle": {"length_m", "inlet_diameter_m", "outlet_diameter_m", "wall_thickness_m"},
}

ID_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,95}$")
ASSEMBLY_ID_RE = re.compile(r"^[a-z0-9][a-z0-9._-]{2,79}$")
PART_RE = re.compile(r"^[A-Z0-9][A-Z0-9_-]{1,63}$")
SUBSYSTEM_RE = re.compile(r"^[a-z][a-z0-9_]{1,31}$")
JOINT_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_.-]{1,63}$")
JOINT_TYPES = ("fixed", "revolute", "prismatic", "spherical", "cylindrical")
JOINT_DOF = {"fixed": 0, "revolute": 1, "prismatic": 1, "cylindrical": 2, "spherical": 3}
MAX_JOINTS = 10000
TWO_PI = 2.0 * math.pi


class SpecError(ValueError):
    """The AssemblySpec violates docs/ASSEMBLY_CONTRACTS.md."""


def _fail(message: str) -> None:
    raise SpecError(message)


def _is_num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _num(value: Any, label: str, *, gt: float | None = None, ge: float | None = None,
         le: float | None = None, lt: float | None = None) -> float:
    if not _is_num(value):
        _fail(f"{label} must be a finite number")
    result = float(value)
    if gt is not None and not result > gt:
        _fail(f"{label} must be greater than {gt:g}")
    if ge is not None and not result >= ge - EPS:
        _fail(f"{label} must be at least {ge:g}")
    if le is not None and not result <= le + EPS:
        _fail(f"{label} must be at most {le:g}")
    if lt is not None and not result < lt:
        _fail(f"{label} must be less than {lt:g}")
    return result


def _integer(value: Any, label: str, *, minimum: int, maximum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        _fail(f"{label} must be an integer")
    if isinstance(value, float) and (not math.isfinite(value) or not value.is_integer()):
        _fail(f"{label} must be an integer")
    result = int(value)
    if result < minimum or result > maximum:
        _fail(f"{label} must be between {minimum} and {maximum}")
    return result


def _vec3(value: Any, label: str) -> list[float]:
    if not isinstance(value, list) or len(value) != 3:
        _fail(f"{label} must be an array of three finite numbers")
    return [_num(item, f"{label}[{index}]") for index, item in enumerate(value)]


def _keys(obj: Any, label: str, required: set[str], optional: set[str] | None = None) -> dict[str, Any]:
    if not isinstance(obj, dict):
        _fail(f"{label} must be a JSON object")
    optional = optional or set()
    missing = sorted(required - set(obj))
    extra = sorted(set(obj) - required - optional)
    if missing:
        _fail(f"{label} is missing keys: {', '.join(missing)}")
    if extra:
        _fail(f"{label} has unexpected keys: {', '.join(extra)}")
    return obj


def _text(value: Any, label: str, *, minimum: int, maximum: int) -> str:
    if not isinstance(value, str):
        _fail(f"{label} must be a string")
    if not value.strip() or not value.isprintable():
        _fail(f"{label} must be a non-empty printable string")
    if len(value) < minimum or len(value) > maximum:
        _fail(f"{label} must have length between {minimum} and {maximum}")
    return value


def _zero(vec: list[float]) -> bool:
    return all(item == 0.0 for item in vec)


def _validate_plate(params: dict[str, Any], label: str) -> dict[str, Any]:
    p = _keys(params, label, PARAM_KEYS["plate"])
    out: dict[str, Any] = {}
    for key in ("length_m", "width_m", "thickness_m", "hole_diameter_m"):
        out[key] = _num(p[key], f"{label}.{key}", gt=0.0, le=MAX_DIM_M)
    out["corner_radius_m"] = _num(p["corner_radius_m"], f"{label}.corner_radius_m", ge=0.0, le=MAX_DIM_M)
    out["hole_inset_m"] = _num(p["hole_inset_m"], f"{label}.hole_inset_m", gt=0.0, le=MAX_DIM_M)
    out["hole_count"] = _integer(p["hole_count"], f"{label}.hole_count", minimum=4, maximum=4)
    L, W, T = out["length_m"], out["width_m"], out["thickness_m"]
    R, D, E = out["corner_radius_m"], out["hole_diameter_m"], out["hole_inset_m"]
    if R > min(L, W) / 2.0 + EPS:
        _fail(f"{label}.corner_radius_m must be at most min(length, width)/2")
    if not E > D / 2.0:
        _fail(f"{label}.hole_inset_m must be greater than hole_diameter_m/2")
    if not L - 2.0 * E > D:
        _fail(f"{label}: length_m - 2*hole_inset_m must be greater than hole_diameter_m")
    if not W - 2.0 * E > D:
        _fail(f"{label}: width_m - 2*hole_inset_m must be greater than hole_diameter_m")
    if E - D / 2.0 < MIN_WALL_M - EPS:
        _fail(f"{label}: edge wall (hole_inset_m - hole_diameter_m/2) must be at least {MIN_WALL_M} m")
    if L - 2.0 * E - D < MIN_WALL_M - EPS:
        _fail(f"{label}: wall between holes along X must be at least {MIN_WALL_M} m")
    if W - 2.0 * E - D < MIN_WALL_M - EPS:
        _fail(f"{label}: wall between holes along Y must be at least {MIN_WALL_M} m")
    if E - D / 2.0 - R < MIN_WALL_M - EPS:
        _fail(f"{label}: hole-to-fillet clearance must be at least {MIN_WALL_M} m")
    return out


def _validate_parameters(kind: str, raw: Any, label: str) -> dict[str, Any]:
    params = _keys(raw, label, PARAM_KEYS[kind]) if isinstance(raw, dict) else None
    if params is None:
        _fail(f"{label} must be a JSON object")
    if kind == "plate":
        return _validate_plate(params, label)
    if kind == "box":
        size = _vec3(params["size_m"], f"{label}.size_m")
        for index, value in enumerate(size):
            if not (0.0 < value <= MAX_DIM_M + EPS):
                _fail(f"{label}.size_m[{index}] must be greater than 0 and at most {MAX_DIM_M:g}")
        return {"size_m": size}
    if kind in ("tube", "rod"):
        out = {
            "start_m": _vec3(params["start_m"], f"{label}.start_m"),
            "end_m": _vec3(params["end_m"], f"{label}.end_m"),
        }
        dx = out["end_m"][0] - out["start_m"][0]
        dy = out["end_m"][1] - out["start_m"][1]
        dz = out["end_m"][2] - out["start_m"][2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if not (0.0 < length <= MAX_DIM_M + EPS):
            _fail(f"{label}: distance between start_m and end_m must be greater than 0 and at most {MAX_DIM_M:g} m")
        if kind == "tube":
            outer = _num(params["outer_diameter_m"], f"{label}.outer_diameter_m", gt=0.0, le=MAX_DIM_M)
            wall = _num(params["wall_thickness_m"], f"{label}.wall_thickness_m", ge=MIN_SHELL_M, le=MAX_DIM_M)
            if not outer > 2.0 * wall:
                _fail(f"{label}: outer_diameter_m must be greater than 2*wall_thickness_m")
            out.update({"outer_diameter_m": outer, "wall_thickness_m": wall})
        else:
            out["diameter_m"] = _num(params["diameter_m"], f"{label}.diameter_m", gt=0.0, le=MAX_DIM_M)
        return out
    if kind == "wheel":
        out = {}
        for key in ("outer_diameter_m", "width_m", "rim_diameter_m", "tire_thickness_m",
                    "rim_width_m", "rim_inner_diameter_m", "hub_diameter_m", "hub_width_m",
                    "spoke_width_m", "spoke_depth_m"):
            out[key] = _num(params[key], f"{label}.{key}", gt=0.0, le=MAX_DIM_M)
        out["spoke_count"] = _integer(params["spoke_count"], f"{label}.spoke_count", minimum=3, maximum=60)
        D, W, Dr = out["outer_diameter_m"], out["width_m"], out["rim_diameter_m"]
        t, ri_d, rh_d = out["tire_thickness_m"], out["rim_inner_diameter_m"], out["hub_diameter_m"]
        if not (D > Dr > ri_d > rh_d):
            _fail(f"{label}: diameters must satisfy outer_diameter_m > rim_diameter_m > rim_inner_diameter_m > hub_diameter_m > 0")
        if t > 0.8 * min((D - Dr) / 4.0, W / 2.0) + EPS:
            _fail(f"{label}.tire_thickness_m is too large for the tire cross-section")
        if out["rim_width_m"] > W + EPS:
            _fail(f"{label}.rim_width_m must not exceed width_m")
        if out["hub_width_m"] > out["rim_width_m"] + EPS:
            _fail(f"{label}.hub_width_m must not exceed rim_width_m")
        if out["spoke_depth_m"] > out["hub_width_m"] + EPS:
            _fail(f"{label}.spoke_depth_m must not exceed hub_width_m")
        if (ri_d - rh_d) / 2.0 < max(out["spoke_width_m"], 0.002) - EPS:
            _fail(f"{label}: radial space between hub and rim is too small for the spoke width")
        n = out["spoke_count"]
        if 2.0 * math.pi * ((ri_d + rh_d) / 4.0) / n < 1.1 * out["spoke_width_m"] - EPS:
            _fail(f"{label}: spokes are too wide for their angular spacing")
        return out
    if kind == "wing":
        out = {
            "root_chord_m": _num(params["root_chord_m"], f"{label}.root_chord_m", gt=0.0, le=MAX_DIM_M),
            "tip_chord_m": _num(params["tip_chord_m"], f"{label}.tip_chord_m", gt=0.0, le=MAX_DIM_M),
            "semi_span_m": _num(params["semi_span_m"], f"{label}.semi_span_m", gt=0.0, le=MAX_DIM_M),
            "thickness_ratio": _num(params["thickness_ratio"], f"{label}.thickness_ratio", ge=0.03, le=0.30),
            "sweep_deg": _num(params["sweep_deg"], f"{label}.sweep_deg", ge=-15.0, le=75.0),
            "dihedral_deg": _num(params["dihedral_deg"], f"{label}.dihedral_deg", ge=-15.0, le=15.0),
            "skin_thickness_m": _num(params["skin_thickness_m"], f"{label}.skin_thickness_m", ge=MIN_SHELL_M, le=MAX_DIM_M),
        }
        side = params["side"]
        if isinstance(side, bool) or not isinstance(side, (int, float)) or not math.isfinite(float(side)) or float(side) not in (-1.0, 1.0):
            _fail(f"{label}.side must be -1 or 1")
        out["side"] = int(side)
        d = 2.0 * out["skin_thickness_m"] / out["thickness_ratio"]
        if d > 0.8 * min(out["root_chord_m"], out["tip_chord_m"]) + EPS:
            _fail(f"{label}: 2*skin_thickness_m/thickness_ratio must not exceed 0.8*min(root_chord_m, tip_chord_m)")
        return out
    if kind == "fuselage":
        out = {}
        for key in ("length_m", "start_width_m", "start_height_m", "end_width_m", "end_height_m"):
            out[key] = _num(params[key], f"{label}.{key}", gt=0.0, le=MAX_DIM_M)
        out["wall_thickness_m"] = _num(params["wall_thickness_m"], f"{label}.wall_thickness_m", ge=MIN_SHELL_M, le=MAX_DIM_M)
        t = out["wall_thickness_m"]
        for key in ("start_width_m", "start_height_m", "end_width_m", "end_height_m"):
            if out[key] <= 2.0 * t + 0.002 + EPS:
                _fail(f"{label}.{key} must be greater than 2*wall_thickness_m + 0.002")
        return out
    if kind == "nacelle":
        out = {
            "length_m": _num(params["length_m"], f"{label}.length_m", gt=0.0, le=MAX_DIM_M),
            "inlet_diameter_m": _num(params["inlet_diameter_m"], f"{label}.inlet_diameter_m", gt=0.0, le=MAX_DIM_M),
            "outlet_diameter_m": _num(params["outlet_diameter_m"], f"{label}.outlet_diameter_m", gt=0.0, le=MAX_DIM_M),
            "wall_thickness_m": _num(params["wall_thickness_m"], f"{label}.wall_thickness_m", ge=MIN_SHELL_M, le=MAX_DIM_M),
        }
        t = out["wall_thickness_m"]
        for key in ("inlet_diameter_m", "outlet_diameter_m"):
            if out[key] <= 2.0 * t + 0.002 + EPS:
                _fail(f"{label}.{key} must be greater than 2*wall_thickness_m + 0.002")
        return out
    _fail(f"{label}: unsupported kind {kind!r}")
    raise AssertionError("unreachable")


def validate_spec(raw: Any) -> dict[str, Any]:
    """Validate an AssemblySpec and return a normalized deep copy.

    Optional fields are filled with their defaults. Numeric parameters are
    converted to floats (integer counts stay integers).
    """
    spec = _keys(
        raw, "assembly_spec",
        {"schema", "assembly_id", "vehicle_class", "designation", "description",
         "envelope_m", "mass_budget_kg", "components"},
        {"joints"},
    )
    if spec["schema"] != SPEC_SCHEMA:
        _fail(f"assembly_spec.schema must be {SPEC_SCHEMA!r}")
    assembly_id = spec["assembly_id"]
    if not isinstance(assembly_id, str) or not ASSEMBLY_ID_RE.fullmatch(assembly_id):
        _fail("assembly_spec.assembly_id must match [a-z0-9][a-z0-9._-]{2,79}")
    vehicle_class = spec["vehicle_class"]
    if vehicle_class not in CLASS_RULES:
        _fail(f"assembly_spec.vehicle_class must be one of {sorted(CLASS_RULES)}")
    designation = _text(spec["designation"], "assembly_spec.designation", minimum=1, maximum=120)
    description = _text(spec["description"], "assembly_spec.description", minimum=1, maximum=500)

    envelope = _keys(spec["envelope_m"], "assembly_spec.envelope_m", {"length", "width", "height"})
    env = {axis: _num(envelope[axis], f"assembly_spec.envelope_m.{axis}", gt=0.0, le=MAX_DIM_M) for axis in ("length", "width", "height")}
    rules = CLASS_RULES[vehicle_class]
    for axis, key in (("length", "length"), ("width", "width"), ("height", "height")):
        low, high = rules[axis]
        if not (low - EPS <= env[key] <= high + EPS):
            _fail(f"assembly_spec.envelope_m.{key} for {vehicle_class} must be between {low:g} and {high:g} m")
    mass_budget = _num(spec["mass_budget_kg"], "assembly_spec.mass_budget_kg", gt=0.0, le=700000.0)

    raw_components = spec["components"]
    if not isinstance(raw_components, list) or not raw_components:
        _fail("assembly_spec.components must be a non-empty array")
    if len(raw_components) > MAX_INSTANCES:
        _fail(f"assembly_spec.components must contain at most {MAX_INSTANCES} base components")

    components: list[dict[str, Any]] = []
    seen_ids: set[str] = set()
    total_instances = 0
    subsystems: set[str] = set()
    for index, raw_component in enumerate(raw_components):
        label = f"components[{index}]"
        comp = _keys(
            raw_component, label,
            {"id", "name", "part_number", "subsystem", "kind", "material_id", "parameters"},
            {"position_m", "rotation_deg", "pattern", "parent"},
        )
        cid = comp["id"]
        if not isinstance(cid, str) or not ID_RE.fullmatch(cid):
            _fail(f"{label}.id must match [a-z0-9][a-z0-9_.-] and have length 2 to 96")
        if cid in seen_ids:
            _fail(f"{label}.id is duplicated: {cid}")
        seen_ids.add(cid)
        name = _text(comp["name"], f"{label}.name", minimum=1, maximum=120)
        part_number = comp["part_number"]
        if not isinstance(part_number, str) or not PART_RE.fullmatch(part_number):
            _fail(f"{label}.part_number must match [A-Z0-9][A-Z0-9_-]{{1,63}}")
        subsystem = comp["subsystem"]
        if not isinstance(subsystem, str) or not SUBSYSTEM_RE.fullmatch(subsystem):
            _fail(f"{label}.subsystem must match [a-z][a-z0-9_]{{1,31}}")
        kind = comp["kind"]
        if kind not in KINDS:
            _fail(f"{label}.kind must be one of {list(KINDS)}")
        material_id = comp["material_id"]
        if material_id not in MATERIALS:
            _fail(f"{label}.material_id is not a known material: {material_id!r}")
        parent = comp.get("parent")
        if parent is not None and (not isinstance(parent, str) or not parent.strip()):
            _fail(f"{label}.parent must be a non-empty string or null")
        position = _vec3(comp.get("position_m", [0.0, 0.0, 0.0]), f"{label}.position_m")
        rotation = _vec3(comp.get("rotation_deg", [0.0, 0.0, 0.0]), f"{label}.rotation_deg")
        if kind in LINE_KINDS:
            if not _zero(position):
                _fail(f"{label}.position_m must be [0,0,0] for kind {kind}")
            if not _zero(rotation):
                _fail(f"{label}.rotation_deg must be [0,0,0] for kind {kind}")
        raw_pattern = comp.get("pattern")
        if raw_pattern is None:
            count, offset = 1, [0.0, 0.0, 0.0]
        else:
            pattern = _keys(raw_pattern, f"{label}.pattern", set(), {"count", "offset_m"})
            count = _integer(pattern.get("count", 1), f"{label}.pattern.count", minimum=1, maximum=200)
            offset = _vec3(pattern.get("offset_m", [0.0, 0.0, 0.0]), f"{label}.pattern.offset_m")
        norm = math.sqrt(sum(item * item for item in offset))
        if count > 1:
            if not (1e-6 <= norm <= MAX_DIM_M + EPS):
                _fail(f"{label}.pattern.offset_m norm must be between 1e-6 and {MAX_DIM_M:g} m when count > 1")
        elif norm > MAX_DIM_M + EPS:
            _fail(f"{label}.pattern.offset_m norm must be at most {MAX_DIM_M:g} m")
        total_instances += count
        subsystems.add(subsystem)
        parameters = _validate_parameters(kind, comp["parameters"], f"{label}.parameters")
        components.append({
            "id": cid, "name": name, "part_number": part_number, "subsystem": subsystem,
            "kind": kind, "material_id": material_id, "parameters": parameters,
            "position_m": position, "rotation_deg": rotation,
            "pattern": {"count": count, "offset_m": offset}, "parent": parent,
        })

    if total_instances > MAX_INSTANCES:
        _fail(f"expanded instance count {total_instances} exceeds {MAX_INSTANCES}")
    if total_instances < rules["min_instances"]:
        _fail(f"{vehicle_class} needs at least {rules['min_instances']} instances, got {total_instances}")
    missing_subsystems = sorted(set(rules["subsystems"]) - subsystems)
    if missing_subsystems:
        _fail(f"{vehicle_class} is missing required subsystems: {', '.join(missing_subsystems)}")

    by_id = {comp["id"]: comp for comp in components}
    for comp in components:
        parent = comp["parent"]
        if parent is None:
            continue
        if parent == comp["id"]:
            _fail(f"component {comp['id']} cannot be its own parent")
        target = by_id.get(parent)
        if target is None:
            _fail(f"component {comp['id']} parent {parent!r} does not exist")
        if target["subsystem"] != comp["subsystem"]:
            _fail(f"component {comp['id']} parent {parent!r} is in a different subsystem")
    for comp in components:
        seen: set[str] = set()
        current = comp
        while current["parent"] is not None:
            if current["id"] in seen:
                _fail(f"component parent links contain a cycle at {current['id']}")
            seen.add(current["id"])
            current = by_id[current["parent"]]

    raw_joints = spec.get("joints", [])
    if not isinstance(raw_joints, list):
        _fail("assembly_spec.joints must be an array")
    if len(raw_joints) > MAX_JOINTS:
        _fail(f"assembly_spec.joints must contain at most {MAX_JOINTS} joints")
    joints = _validate_joints(raw_joints, components, by_id)

    return {
        "schema": SPEC_SCHEMA,
        "assembly_id": assembly_id,
        "vehicle_class": vehicle_class,
        "designation": designation,
        "description": description,
        "envelope_m": env,
        "mass_budget_kg": mass_budget,
        "components": components,
        "joints": joints,
    }


def _validate_joints(raw_joints: list[Any], components: list[dict[str, Any]],
                     by_id: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    """Validate explicit joints and the resolved instance tree."""
    joints: list[dict[str, Any]] = []
    seen_ids: set[str] = set()
    seen_children: dict[tuple[str, int], str] = {}
    overrides: dict[tuple[str, int], tuple[str | None, int | None]] = {}
    for index, raw_joint in enumerate(raw_joints):
        label = f"joints[{index}]"
        raw = _keys(
            raw_joint, label,
            {"id", "type", "component_id"},
            {"component_index", "parent_id", "parent_index", "axis", "lower_limit", "upper_limit"},
        )
        jid = raw["id"]
        if not isinstance(jid, str) or not JOINT_ID_RE.fullmatch(jid):
            _fail(f"{label}.id must match [a-z0-9][a-z0-9_.-] and have length 2 to 64")
        if jid in seen_ids:
            _fail(f"{label}.id is duplicated: {jid}")
        seen_ids.add(jid)
        label = f"joints[{index}] '{jid}'"
        joint_type = raw["type"]
        if joint_type not in JOINT_TYPES:
            _fail(f"{label}.type must be one of {list(JOINT_TYPES)}, got {joint_type!r}")
        moving = joint_type != "fixed"

        axis_raw = raw.get("axis")
        axis: list[float] | None = None
        if axis_raw is not None:
            axis = _vec3(axis_raw, f"{label}.axis")
            if sum(v * v for v in axis) <= EPS * EPS:
                _fail(f"{label}.axis must be a non-zero finite 3-vector")
        lower_raw, upper_raw = raw.get("lower_limit"), raw.get("upper_limit")
        lower = upper = None
        if joint_type in ("revolute", "prismatic", "cylindrical"):
            if axis is None:
                _fail(f"{label}.axis is required for {joint_type} joints")
            if lower_raw is None or upper_raw is None:
                _fail(f"{label}: lower_limit and upper_limit are required for {joint_type} joints")
            lower = _num(lower_raw, f"{label}.lower_limit")
            upper = _num(upper_raw, f"{label}.upper_limit")
            if not lower < upper:
                _fail(f"{label}: lower_limit {lower:g} must be less than upper_limit {upper:g}")
            if joint_type == "prismatic":
                if abs(lower) > 100.0 or abs(upper) > 100.0 or upper - lower > 100.0:
                    _fail(f"{label}: prismatic limits must be within [-100, 100] m and range at most 100 m")
            elif abs(lower) > TWO_PI or abs(upper) > TWO_PI or upper - lower > TWO_PI + EPS:
                _fail(f"{label}: {joint_type} limits must be within [-2*pi, 2*pi] and range at most 2*pi")
        else:
            if lower_raw is not None or upper_raw is not None:
                _fail(f"{label}: limits are not allowed for {joint_type} joints")

        child_id = raw["component_id"]
        if not isinstance(child_id, str) or child_id not in by_id:
            _fail(f"{label}.component_id {child_id!r} does not match any component id")
        child = by_id[child_id]
        child_index = _integer(raw.get("component_index", 0), f"{label}.component_index", minimum=0, maximum=200)
        if child_index >= child["pattern"]["count"]:
            _fail(f"{label}: component_index {child_index} is out of range for component {child_id!r} with pattern count {child['pattern']['count']}")
        child_key = (child_id, child_index)
        if child_key in seen_children:
            _fail(f"{label}: child instance {child_id}#{child_index} already has explicit joint {seen_children[child_key]!r}")
        seen_children[child_key] = jid

        parent_raw = raw.get("parent_id")
        parent_index_raw = raw.get("parent_index")
        if parent_raw is not None:
            if not isinstance(parent_raw, str) or not parent_raw.strip():
                _fail(f"{label}.parent_id must be a non-empty string or null")
            if parent_raw not in by_id:
                _fail(f"{label}.parent_id {parent_raw!r} does not match any component id")
            parent = by_id[parent_raw]
            if parent["subsystem"] != child["subsystem"]:
                _fail(f"{label}: parent component {parent_raw!r} is in a different subsystem")
            parent_index = _integer(parent_index_raw if parent_index_raw is not None else 0, f"{label}.parent_index", minimum=0, maximum=200)
            if parent_index >= parent["pattern"]["count"]:
                _fail(f"{label}: parent_index {parent_index} is out of range for parent component {parent_raw!r} with pattern count {parent['pattern']['count']}")
            parent_id: str | None = parent_raw
            if (parent_id, parent_index) == child_key:
                _fail(f"{label}: joint must not parent instance {child_id}#{child_index} to itself")
        else:
            if parent_index_raw is not None:
                _fail(f"{label}: parent_index requires parent_id")
            if child["parent"] is None:
                if moving:
                    _fail(f"{label}: moving joint on root component {child_id!r} requires parent_id")
                parent_id, parent_index = None, None
            else:
                parent_id = child["parent"]
                parent_index = child_index % by_id[parent_id]["pattern"]["count"]
                if (parent_id, parent_index) == child_key:
                    _fail(f"{label}: joint must not parent instance {child_id}#{child_index} to itself")
        overrides[child_key] = (parent_id, parent_index)
        joints.append({
            "id": jid, "type": joint_type, "component_id": child_id,
            "component_index": child_index, "parent_id": parent_id,
            "parent_index": parent_index, "axis": axis,
            "lower_limit": lower, "upper_limit": upper,
        })

    # Resolved instance tree: implicit hierarchy links are fixed; explicit
    # joints override the link for that child instance. Roots link to ground.
    parent_map: dict[tuple[str, int], tuple[str, int] | None] = {}
    for comp in components:
        for instance_index in range(comp["pattern"]["count"]):
            node = (comp["id"], instance_index)
            if node in overrides:
                parent_id, parent_index = overrides[node]
                if parent_id is None:
                    parent_map[node] = None
                else:
                    if parent_index is None:
                        parent_index = instance_index % by_id[parent_id]["pattern"]["count"]
                    parent_map[node] = (parent_id, parent_index)
            elif comp["parent"] is not None:
                parent_id = comp["parent"]
                parent_map[node] = (parent_id, instance_index % by_id[parent_id]["pattern"]["count"])
            else:
                parent_map[node] = None
    for start in list(parent_map):
        seen: set[tuple[str, int]] = set()
        chain: list[str] = []
        current: tuple[str, int] | None = start
        while current is not None:
            if current in seen:
                cycle_start = chain.index(f"{current[0]}#{current[1]}") if f"{current[0]}#{current[1]}" in chain else 0
                cycle = chain[cycle_start:] + [f"{current[0]}#{current[1]}"]
                _fail(f"joints: kinematic parent cycle detected ({' -> '.join(cycle)})")
            seen.add(current)
            chain.append(f"{current[0]}#{current[1]}")
            current = parent_map.get(current)
    return joints


def _vec_distance(start: list[float], end: list[float]) -> float:
    dx, dy, dz = (end[i] - start[i] for i in range(3))
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def unit_volume_m3(kind: str, p: dict[str, Any]) -> float:
    """Analytic unit volume in m^3 for one validated component."""
    if kind == "box":
        x, y, z = p["size_m"]
        return x * y * z
    if kind == "plate":
        L, W, T = p["length_m"], p["width_m"], p["thickness_m"]
        R, D = p["corner_radius_m"], p["hole_diameter_m"]
        return (L * W - (4.0 - math.pi) * R * R - 4.0 * math.pi * (D / 2.0) ** 2) * T
    if kind == "tube":
        ro = p["outer_diameter_m"] / 2.0
        ri = ro - p["wall_thickness_m"]
        return math.pi * (ro * ro - ri * ri) * _vec_distance(p["start_m"], p["end_m"])
    if kind == "rod":
        return math.pi * (p["diameter_m"] / 2.0) ** 2 * _vec_distance(p["start_m"], p["end_m"])
    if kind == "wheel":
        D, W, Dr = p["outer_diameter_m"], p["width_m"], p["rim_diameter_m"]
        t = p["tire_thickness_m"]
        Rm = (D + Dr) / 4.0
        a = (D - Dr) / 4.0
        b = W / 2.0
        tire = 2.0 * math.pi ** 2 * Rm * (a * b - (a - t) * (b - t))
        rim = math.pi * ((Dr / 2.0) ** 2 - (p["rim_inner_diameter_m"] / 2.0) ** 2) * p["rim_width_m"]
        hub = math.pi * (p["hub_diameter_m"] / 2.0) ** 2 * p["hub_width_m"]
        spokes = p["spoke_count"] * (p["rim_inner_diameter_m"] - p["hub_diameter_m"]) / 2.0 * p["spoke_width_m"] * p["spoke_depth_m"]
        return tire + rim + hub + spokes
    if kind == "wing":
        tr = p["thickness_ratio"]
        d = 2.0 * p["skin_thickness_m"] / tr
        cr, ct = p["root_chord_m"], p["tip_chord_m"]

        def f(a: float, b: float) -> float:
            return a * a + a * b + b * b

        return K_AIRFOIL * tr * p["semi_span_m"] * (f(cr, ct) - f(cr - d, ct - d)) / 3.0
    if kind == "fuselage":
        t = p["wall_thickness_m"]

        def g(a: float, b: float, c: float, d: float) -> float:
            return 2.0 * a * b + a * d + c * b + 2.0 * c * d

        w0, h0, w1, h1 = p["start_width_m"], p["start_height_m"], p["end_width_m"], p["end_height_m"]
        return math.pi * p["length_m"] / 24.0 * (g(w0, h0, w1, h1) - g(w0 - 2.0 * t, h0 - 2.0 * t, w1 - 2.0 * t, h1 - 2.0 * t))
    if kind == "nacelle":
        t = p["wall_thickness_m"]
        d0, d1 = p["inlet_diameter_m"], p["outlet_diameter_m"]

        def f2(a: float, b: float) -> float:
            return a * a + a * b + b * b

        return math.pi * p["length_m"] / 12.0 * (f2(d0, d1) - f2(d0 - 2.0 * t, d1 - 2.0 * t))
    raise SpecError(f"unsupported kind {kind!r}")


def line_items(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Return BOM line items sorted by component id. Assumes validated spec."""
    items: list[dict[str, Any]] = []
    for comp in spec["components"]:
        quantity = int(comp["pattern"]["count"])
        unit_volume = unit_volume_m3(comp["kind"], comp["parameters"])
        density = MATERIALS[comp["material_id"]]["density_kg_m3"]
        unit_mass = unit_volume * density
        items.append({
            "id": comp["id"],
            "name": comp["name"],
            "part_number": comp["part_number"],
            "subsystem": comp["subsystem"],
            "kind": comp["kind"],
            "material_id": comp["material_id"],
            "quantity": quantity,
            "unit_volume_m3": unit_volume,
            "unit_mass_kg": unit_mass,
            "total_volume_m3": unit_volume * quantity,
            "total_mass_kg": unit_mass * quantity,
            "parent": comp["parent"],
        })
    items.sort(key=lambda item: item["id"])
    return items


def hierarchy_stats(spec: dict[str, Any]) -> dict[str, int]:
    """Return root count, parent-link count, and forest depth. Assumes a validated spec."""
    components = spec["components"]
    by_id = {component["id"]: component for component in components}
    roots = sum(1 for component in components if component["parent"] is None)
    max_depth = 0
    for component in components:
        depth = 0
        current = component
        while current["parent"] is not None:
            depth += 1
            current = by_id[current["parent"]]
        max_depth = max(max_depth, depth)
    return {
        "roots": roots,
        "parent_links": len(components) - roots,
        "max_depth": max_depth,
    }


def expected_totals(spec: dict[str, Any]) -> dict[str, Any]:
    """Return analytic totals, knowledge-based coverage, and subsystem counts."""
    items = line_items(spec)
    by_material: dict[str, dict[str, float]] = {}
    by_subsystem: dict[str, dict[str, float]] = {}
    for item in items:
        for bucket, key in ((by_material, item["material_id"]), (by_subsystem, item["subsystem"])):
            row = bucket.setdefault(key, {"quantity": 0.0, "volume_m3": 0.0, "mass_kg": 0.0})
            row["quantity"] += item["quantity"]
            row["volume_m3"] += item["total_volume_m3"]
            row["mass_kg"] += item["total_mass_kg"]
    instance_count = sum(item["quantity"] for item in items)
    rules = CLASS_RULES[spec["vehicle_class"]]
    present_subsystems = sorted(by_subsystem)
    hierarchy = hierarchy_stats(spec)
    return {
        "line_items": items,
        "instance_count": instance_count,
        "component_types": len(items),
        "roots": hierarchy["roots"],
        "parent_links": hierarchy["parent_links"],
        "max_depth": hierarchy["max_depth"],
        "volume_m3": math.fsum(item["total_volume_m3"] for item in items),
        "mass_kg": math.fsum(item["total_mass_kg"] for item in items),
        "by_material": dict(sorted(by_material.items())),
        "by_subsystem": dict(sorted(by_subsystem.items())),
        "subsystems": present_subsystems,
        "missing_subsystems": sorted(set(rules["subsystems"]) - set(present_subsystems)),
        "min_instances": int(rules["min_instances"]),
    }


def deep_copy(spec: dict[str, Any]) -> dict[str, Any]:
    return copy.deepcopy(spec)
