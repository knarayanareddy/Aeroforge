//! Multi-part assembly and vehicle concept contracts for the loop engine.
//!
//! The crate is deterministic and has no engine or I/O side effects. It owns
//! validation, analytic unit volumes, BOM mass roll-up, and hashing for
//! `loop.assembly-spec.v1`. The source of truth is
//! `docs/ASSEMBLY_CONTRACTS.md`.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};

pub const ASSEMBLY_SPEC_SCHEMA: &str = "loop.assembly-spec.v1";
pub const VEHICLE_CLASSES: [&str; 4] = ["bicycle", "car", "truck", "airliner"];
pub const KINDS: [&str; 8] = [
    "box", "plate", "tube", "rod", "wheel", "wing", "fuselage", "nacelle",
];

/// Airfoil area factor for a closed-trailing-edge NACA 4-digit 00xx section:
/// section area = K * thickness_ratio * chord^2.
pub const K_AIRFOIL: f64 = 0.680_883_333_333_333_3;

const EPS: f64 = 1e-12;
const MIN_WALL_M: f64 = 0.0005;
const MIN_PLATE_WALL_M: f64 = 0.001;
const MAX_DIM_M: f64 = 100.0;
const MAX_BASE_COMPONENTS: usize = 5000;
const MAX_INSTANCES: u64 = 5000;
const MAX_PATTERN_COUNT: u32 = 200;
const MAX_JOINTS: usize = 10_000;
const TWO_PI: f64 = std::f64::consts::TAU;
pub const JOINT_TYPES: [&str; 5] = ["fixed", "revolute", "prismatic", "spherical", "cylindrical"];

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Material {
    pub id: &'static str,
    pub name: &'static str,
    pub elastic_modulus_pa: f64,
    pub poisson_ratio: f64,
    pub yield_strength_pa: f64,
    pub density_kg_m3: f64,
}

const MATERIALS: [Material; 11] = [
    Material {
        id: "steel_1018_nominal",
        name: "Steel 1018 (nominal screening values)",
        elastic_modulus_pa: 205.0e9,
        poisson_ratio: 0.29,
        yield_strength_pa: 370.0e6,
        density_kg_m3: 7850.0,
    },
    Material {
        id: "aluminum_6061_t6",
        name: "Aluminum 6061-T6 (nominal screening values)",
        elastic_modulus_pa: 68.9e9,
        poisson_ratio: 0.33,
        yield_strength_pa: 276.0e6,
        density_kg_m3: 2700.0,
    },
    Material {
        id: "aviation_aluminum_2024_t3",
        name: "Aluminum 2024-T3 (nominal screening values)",
        elastic_modulus_pa: 73.1e9,
        poisson_ratio: 0.33,
        yield_strength_pa: 345.0e6,
        density_kg_m3: 2780.0,
    },
    Material {
        id: "aviation_aluminum_7075_t6",
        name: "Aluminum 7075-T6 (nominal screening values)",
        elastic_modulus_pa: 71.7e9,
        poisson_ratio: 0.33,
        yield_strength_pa: 503.0e6,
        density_kg_m3: 2810.0,
    },
    Material {
        id: "titanium_ti6al4v",
        name: "Titanium Ti-6Al-4V (nominal screening values)",
        elastic_modulus_pa: 113.8e9,
        poisson_ratio: 0.342,
        yield_strength_pa: 880.0e6,
        density_kg_m3: 4430.0,
    },
    Material {
        id: "carbon_fiber_epoxy",
        name: "Carbon fiber / epoxy laminate (nominal screening values)",
        elastic_modulus_pa: 70.0e9,
        poisson_ratio: 0.30,
        yield_strength_pa: 600.0e6,
        density_kg_m3: 1600.0,
    },
    Material {
        id: "glass_laminated",
        name: "Laminated glass (nominal screening values)",
        elastic_modulus_pa: 70.0e9,
        poisson_ratio: 0.22,
        yield_strength_pa: 70.0e6,
        density_kg_m3: 2500.0,
    },
    Material {
        id: "rubber_tire",
        name: "Tire rubber (nominal screening values)",
        elastic_modulus_pa: 0.01e9,
        poisson_ratio: 0.49,
        yield_strength_pa: 15.0e6,
        density_kg_m3: 1100.0,
    },
    Material {
        id: "seat_foam",
        name: "Seat foam (nominal screening values)",
        elastic_modulus_pa: 0.005e9,
        poisson_ratio: 0.30,
        yield_strength_pa: 0.2e6,
        density_kg_m3: 60.0,
    },
    Material {
        id: "copper_wire",
        name: "Copper conductor (nominal screening values)",
        elastic_modulus_pa: 110.0e9,
        poisson_ratio: 0.34,
        yield_strength_pa: 200.0e6,
        density_kg_m3: 8960.0,
    },
    Material {
        id: "lithium_ion_cell",
        name: "Lithium-ion cell (nominal screening values)",
        elastic_modulus_pa: 10.0e9,
        poisson_ratio: 0.30,
        yield_strength_pa: 100.0e6,
        density_kg_m3: 2400.0,
    },
];

pub fn material_by_id(id: &str) -> Option<Material> {
    MATERIALS.iter().copied().find(|material| material.id == id)
}

// ---------------------------------------------------------------------------
// Spec types
// ---------------------------------------------------------------------------

fn zero3() -> [f64; 3] {
    [0.0, 0.0, 0.0]
}

fn default_count() -> u32 {
    1
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Envelope {
    pub length: f64,
    pub width: f64,
    pub height: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Pattern {
    #[serde(default = "default_count")]
    pub count: u32,
    #[serde(default = "zero3")]
    pub offset_m: [f64; 3],
}

impl Default for Pattern {
    fn default() -> Self {
        Self {
            count: 1,
            offset_m: [0.0, 0.0, 0.0],
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ComponentSpec {
    pub id: String,
    pub name: String,
    pub part_number: String,
    pub subsystem: String,
    pub kind: String,
    pub material_id: String,
    pub parameters: BTreeMap<String, Value>,
    #[serde(default = "zero3")]
    pub position_m: [f64; 3],
    #[serde(default = "zero3")]
    pub rotation_deg: [f64; 3],
    #[serde(default)]
    pub pattern: Pattern,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JointSpec {
    pub id: String,
    #[serde(rename = "type")]
    pub joint_type: String,
    pub component_id: String,
    #[serde(default)]
    pub component_index: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent_index: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_limit: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_limit: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AssemblySpec {
    pub schema: String,
    pub assembly_id: String,
    pub vehicle_class: String,
    pub designation: String,
    pub description: String,
    pub envelope_m: Envelope,
    pub mass_budget_kg: f64,
    pub components: Vec<ComponentSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<JointSpec>,
}

/// One resolved kinematic link for a single component instance. Ground links
/// have no parent component and zero DOF.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicLink {
    pub child_id: String,
    pub child_index: u32,
    pub parent_id: Option<String>,
    pub parent_index: Option<u32>,
    pub joint_type: String,
    pub joint_id: Option<String>,
    pub dof: u32,
    pub subsystem: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicSummary {
    pub instance_count: usize,
    pub link_count: usize,
    pub explicit_joints: usize,
    pub moving_joints: usize,
    pub mobility: u32,
    pub max_depth: usize,
    pub joint_types: BTreeMap<String, u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComponentEstimate {
    pub id: String,
    pub subsystem: String,
    pub kind: String,
    pub material_id: String,
    pub quantity: u32,
    pub unit_volume_m3: f64,
    pub unit_mass_kg: f64,
    pub total_volume_m3: f64,
    pub total_mass_kg: f64,
}

// ---------------------------------------------------------------------------
// Class rules
// ---------------------------------------------------------------------------

struct ClassRule {
    length: (f64, f64),
    width: (f64, f64),
    height: (f64, f64),
    min_instances: u32,
    required_subsystems: &'static [&'static str],
}

fn class_rule(vehicle_class: &str) -> Option<ClassRule> {
    match vehicle_class {
        "bicycle" => Some(ClassRule {
            length: (1.2, 2.5),
            width: (0.3, 0.9),
            height: (0.7, 1.5),
            min_instances: 30,
            required_subsystems: &["frame", "wheels", "drivetrain", "cockpit", "brakes"],
        }),
        "car" => Some(ClassRule {
            length: (2.5, 6.5),
            width: (1.2, 2.6),
            height: (0.9, 2.3),
            min_instances: 60,
            required_subsystems: &[
                "body",
                "wheels",
                "suspension",
                "steering",
                "powertrain",
                "cabin",
                "electrical",
                "thermal",
            ],
        }),
        "truck" => Some(ClassRule {
            length: (4.0, 18.0),
            width: (1.8, 3.0),
            height: (2.0, 4.5),
            min_instances: 80,
            required_subsystems: &[
                "chassis",
                "cab",
                "cargo",
                "wheels",
                "suspension",
                "powertrain",
                "cabin",
                "brakes",
                "thermal",
            ],
        }),
        "airliner" => Some(ClassRule {
            length: (20.0, 90.0),
            width: (20.0, 90.0),
            height: (8.0, 30.0),
            min_instances: 150,
            required_subsystems: &[
                "fuselage",
                "wing",
                "empennage",
                "propulsion",
                "landing_gear",
                "cabin",
                "systems",
                "payload",
            ],
        }),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Small validation helpers
// ---------------------------------------------------------------------------

fn finite(value: f64) -> bool {
    value.is_finite()
}

fn is_printable(text: &str, min_len: usize, max_len: usize) -> bool {
    let len = text.chars().count();
    len >= min_len && len <= max_len && text.chars().all(|ch| !ch.is_control())
}

fn valid_assembly_id(text: &str) -> bool {
    let chars: Vec<char> = text.chars().collect();
    if chars.len() < 3 || chars.len() > 80 || !text.is_ascii() {
        return false;
    }
    let first_ok = chars[0].is_ascii_lowercase() || chars[0].is_ascii_digit();
    first_ok
        && chars[1..]
            .iter()
            .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || matches!(ch, '_' | '.' | '-'))
}

fn valid_component_id(text: &str) -> bool {
    let chars: Vec<char> = text.chars().collect();
    if chars.len() < 2 || chars.len() > 96 || !text.is_ascii() {
        return false;
    }
    let first_ok = chars[0].is_ascii_lowercase() || chars[0].is_ascii_digit();
    first_ok
        && chars[1..]
            .iter()
            .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || matches!(ch, '_' | '.' | '-'))
}

fn valid_joint_id(text: &str) -> bool {
    let len = text.chars().count();
    (2..=64).contains(&len) && valid_component_id(text)
}

/// Degrees of freedom removed by one joint, or `None` for an unknown type.
pub fn joint_type_dof(joint_type: &str) -> Option<u32> {
    match joint_type {
        "fixed" => Some(0),
        "revolute" | "prismatic" => Some(1),
        "cylindrical" => Some(2),
        "spherical" => Some(3),
        _ => None,
    }
}

fn axis_norm(axis: [f64; 3]) -> f64 {
    (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt()
}

fn instance_label(spec: &AssemblySpec, node: (usize, u32)) -> String {
    format!("{}#{}", spec.components[node.0].id, node.1)
}

fn valid_part_number(text: &str) -> bool {
    let chars: Vec<char> = text.chars().collect();
    if chars.len() < 2 || chars.len() > 64 || !text.is_ascii() {
        return false;
    }
    let first_ok = chars[0].is_ascii_uppercase() || chars[0].is_ascii_digit();
    first_ok
        && chars[1..]
            .iter()
            .all(|ch| ch.is_ascii_uppercase() || ch.is_ascii_digit() || matches!(ch, '_' | '-'))
}

fn valid_subsystem(text: &str) -> bool {
    let chars: Vec<char> = text.chars().collect();
    if chars.len() < 2 || chars.len() > 32 || !text.is_ascii() {
        return false;
    }
    chars[0].is_ascii_lowercase()
        && chars[1..]
            .iter()
            .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || *ch == '_')
}

fn vector_is_zero(vector: [f64; 3]) -> bool {
    vector.iter().all(|value| value.abs() <= EPS)
}

fn number_from(
    params: &BTreeMap<String, Value>,
    key: &str,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    match params.get(key) {
        None => {
            errors.push(format!("{context}.parameters.{key}: missing"));
            None
        }
        Some(Value::Number(number)) => match number.as_f64() {
            Some(value) if finite(value) => Some(value),
            _ => {
                errors.push(format!("{context}.parameters.{key}: must be a finite number"));
                None
            }
        },
        Some(_) => {
            errors.push(format!("{context}.parameters.{key}: must be a finite number"));
            None
        }
    }
}

fn integer_from(
    params: &BTreeMap<String, Value>,
    key: &str,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<u64> {
    match params.get(key) {
        None => {
            errors.push(format!("{context}.parameters.{key}: missing"));
            None
        }
        Some(Value::Number(number)) => match number.as_u64() {
            Some(value) => Some(value),
            None => {
                errors.push(format!("{context}.parameters.{key}: must be a non-negative integer"));
                None
            }
        },
        Some(_) => {
            errors.push(format!("{context}.parameters.{key}: must be a non-negative integer"));
            None
        }
    }
}

fn vec3_from(
    params: &BTreeMap<String, Value>,
    key: &str,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<[f64; 3]> {
    let Some(Value::Array(items)) = params.get(key) else {
        errors.push(format!("{context}.parameters.{key}: must be an array of 3 finite numbers"));
        return None;
    };
    if items.len() != 3 {
        errors.push(format!("{context}.parameters.{key}: must have exactly 3 entries"));
        return None;
    }
    let mut out = [0.0; 3];
    for (index, item) in items.iter().enumerate() {
        match item {
            Value::Number(number) => match number.as_f64() {
                Some(value) if finite(value) => out[index] = value,
                _ => {
                    errors.push(format!(
                        "{context}.parameters.{key}[{index}]: must be a finite number"
                    ));
                    return None;
                }
            },
            _ => {
                errors.push(format!(
                    "{context}.parameters.{key}[{index}]: must be a finite number"
                ));
                return None;
            }
        }
    }
    Some(out)
}

/// Check exact parameter keys. Returns true only when there are no missing or
/// extra keys. Missing/extra keys are reported once here.
fn check_keys(
    params: &BTreeMap<String, Value>,
    required: &[&str],
    context: &str,
    errors: &mut Vec<String>,
) -> bool {
    let allowed: BTreeSet<&str> = required.iter().copied().collect();
    let before = errors.len();
    for key in required {
        if !params.contains_key(*key) {
            errors.push(format!("{context}.parameters.{key}: missing"));
        }
    }
    for key in params.keys() {
        if !allowed.contains(key.as_str()) {
            errors.push(format!("{context}.parameters.{key}: unexpected parameter for this kind"));
        }
    }
    errors.len() == before
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn vec3_is_finite(v: [f64; 3]) -> bool {
    v.iter().all(|value| finite(*value))
}

fn ellipse_volume_term(w0: f64, h0: f64, w1: f64, h1: f64) -> f64 {
    2.0 * w0 * h0 + w0 * h1 + w1 * h0 + 2.0 * w1 * h1
}

fn f_wing(a: f64, b: f64) -> f64 {
    a * a + a * b + b * b
}

// ---------------------------------------------------------------------------
// Kind validation and analytic volume
// ---------------------------------------------------------------------------

fn validate_box(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    if !check_keys(params, &["size_m"], context, errors) {
        return None;
    }
    let size = vec3_from(params, "size_m", context, errors)?;
    let before = errors.len();
    for value in size {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.size_m: each entry must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.size_m: each entry must be at most {MAX_DIM_M} m"));
        }
    }
    if errors.len() > before {
        return None;
    }
    Some(size[0] * size[1] * size[2])
}

fn validate_plate(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    let keys = [
        "length_m",
        "width_m",
        "thickness_m",
        "corner_radius_m",
        "hole_diameter_m",
        "hole_inset_m",
        "hole_count",
    ];
    if !check_keys(params, &keys, context, errors) {
        return None;
    }
    let before = errors.len();
    let length = number_from(params, "length_m", context, errors);
    let width = number_from(params, "width_m", context, errors);
    let thickness = number_from(params, "thickness_m", context, errors);
    let radius = number_from(params, "corner_radius_m", context, errors);
    let diameter = number_from(params, "hole_diameter_m", context, errors);
    let inset = number_from(params, "hole_inset_m", context, errors);
    let hole_count = integer_from(params, "hole_count", context, errors);

    let (Some(l), Some(w), Some(t), Some(r), Some(d), Some(e), Some(count)) =
        (length, width, thickness, radius, diameter, inset, hole_count)
    else {
        return None;
    };

    if count != 4 {
        errors.push(format!("{context}.parameters.hole_count: must be exactly 4"));
    }
    for (name, value) in [
        ("length_m", l),
        ("width_m", w),
        ("thickness_m", t),
        ("hole_diameter_m", d),
        ("hole_inset_m", e),
    ] {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.{name}: must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.{name}: must be at most {MAX_DIM_M} m"));
        }
    }
    if r < 0.0 {
        errors.push(format!("{context}.parameters.corner_radius_m: must be zero or greater"));
    } else if r > MAX_DIM_M {
        errors.push(format!("{context}.parameters.corner_radius_m: must be at most {MAX_DIM_M} m"));
    }

    if l > 0.0 && w > 0.0 && t > 0.0 && d > 0.0 && e > 0.0 && r >= 0.0 {
        let min_lw = l.min(w);
        if r > min_lw / 2.0 + EPS {
            errors.push(format!(
                "{context}.parameters.corner_radius_m: must not exceed min(length_m, width_m)/2"
            ));
        }
        if e - d / 2.0 + EPS < MIN_PLATE_WALL_M {
            errors.push(format!(
                "{context}.parameters.hole_inset_m: edge wall (hole_inset_m - hole_diameter_m/2) must be at least {MIN_PLATE_WALL_M} m"
            ));
        }
        if l - 2.0 * e - d + EPS < MIN_PLATE_WALL_M {
            errors.push(format!(
                "{context}.parameters.length_m: wall between holes along X (length_m - 2*hole_inset_m - hole_diameter_m) must be at least {MIN_PLATE_WALL_M} m"
            ));
        }
        if w - 2.0 * e - d + EPS < MIN_PLATE_WALL_M {
            errors.push(format!(
                "{context}.parameters.width_m: wall between holes along Y (width_m - 2*hole_inset_m - hole_diameter_m) must be at least {MIN_PLATE_WALL_M} m"
            ));
        }
        if e - d / 2.0 - r + EPS < MIN_PLATE_WALL_M {
            errors.push(format!(
                "{context}.parameters: hole-to-fillet clearance (hole_inset_m - hole_diameter_m/2 - corner_radius_m) must be at least {MIN_PLATE_WALL_M} m"
            ));
        }
    }
    if errors.len() > before {
        return None;
    }

    let area = l * w
        - (4.0 - std::f64::consts::PI) * r * r
        - 4.0 * std::f64::consts::PI * (d / 2.0) * (d / 2.0);
    Some(area * t)
}

fn validate_line_ends(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<([f64; 3], [f64; 3], f64)> {
    let start = vec3_from(params, "start_m", context, errors);
    let end = vec3_from(params, "end_m", context, errors);
    let (Some(start), Some(end)) = (start, end) else {
        return None;
    };
    let length = distance(start, end);
    if !finite(length) || length <= 0.0 {
        errors.push(format!("{context}.parameters: start_m and end_m must be distinct finite points"));
        return None;
    }
    if length > MAX_DIM_M {
        errors.push(format!("{context}.parameters: start-to-end length must be at most {MAX_DIM_M} m"));
        return None;
    }
    Some((start, end, length))
}

fn validate_tube(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    if !check_keys(params, &["start_m", "end_m", "outer_diameter_m", "wall_thickness_m"], context, errors) {
        return None;
    }
    let before = errors.len();
    let (_, _, length) = validate_line_ends(params, context, errors)?;
    let outer = number_from(params, "outer_diameter_m", context, errors)?;
    let wall = number_from(params, "wall_thickness_m", context, errors)?;

    if outer <= 0.0 {
        errors.push(format!("{context}.parameters.outer_diameter_m: must be greater than zero"));
    } else if outer > MAX_DIM_M {
        errors.push(format!("{context}.parameters.outer_diameter_m: must be at most {MAX_DIM_M} m"));
    }
    if wall < MIN_WALL_M - EPS {
        errors.push(format!("{context}.parameters.wall_thickness_m: must be at least {MIN_WALL_M} m"));
    }
    if outer > 0.0 && wall > 0.0 && !(outer > 2.0 * wall + EPS) {
        errors.push(format!(
            "{context}.parameters.outer_diameter_m: must be greater than 2 * wall_thickness_m"
        ));
    }
    if errors.len() > before {
        return None;
    }
    let outer_radius = outer / 2.0;
    let inner_radius = outer_radius - wall;
    Some(std::f64::consts::PI * (outer_radius * outer_radius - inner_radius * inner_radius) * length)
}

fn validate_rod(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    if !check_keys(params, &["start_m", "end_m", "diameter_m"], context, errors) {
        return None;
    }
    let before = errors.len();
    let (_, _, length) = validate_line_ends(params, context, errors)?;
    let diameter = number_from(params, "diameter_m", context, errors)?;
    if diameter <= 0.0 {
        errors.push(format!("{context}.parameters.diameter_m: must be greater than zero"));
    } else if diameter > MAX_DIM_M {
        errors.push(format!("{context}.parameters.diameter_m: must be at most {MAX_DIM_M} m"));
    }
    if errors.len() > before {
        return None;
    }
    let radius = diameter / 2.0;
    Some(std::f64::consts::PI * radius * radius * length)
}

fn validate_wheel(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    let keys = [
        "outer_diameter_m",
        "width_m",
        "rim_diameter_m",
        "tire_thickness_m",
        "rim_width_m",
        "rim_inner_diameter_m",
        "hub_diameter_m",
        "hub_width_m",
        "spoke_count",
        "spoke_width_m",
        "spoke_depth_m",
    ];
    if !check_keys(params, &keys, context, errors) {
        return None;
    }
    let before = errors.len();
    let outer_d = number_from(params, "outer_diameter_m", context, errors);
    let width = number_from(params, "width_m", context, errors);
    let rim_d = number_from(params, "rim_diameter_m", context, errors);
    let tire_t = number_from(params, "tire_thickness_m", context, errors);
    let rim_width = number_from(params, "rim_width_m", context, errors);
    let rim_inner_d = number_from(params, "rim_inner_diameter_m", context, errors);
    let hub_d = number_from(params, "hub_diameter_m", context, errors);
    let hub_width = number_from(params, "hub_width_m", context, errors);
    let spoke_count = integer_from(params, "spoke_count", context, errors);
    let spoke_width = number_from(params, "spoke_width_m", context, errors);
    let spoke_depth = number_from(params, "spoke_depth_m", context, errors);

    let (
        Some(outer_d),
        Some(width),
        Some(rim_d),
        Some(tire_t),
        Some(rim_width),
        Some(rim_inner_d),
        Some(hub_d),
        Some(hub_width),
        Some(spoke_count),
        Some(spoke_width),
        Some(spoke_depth),
    ) = (
        outer_d,
        width,
        rim_d,
        tire_t,
        rim_width,
        rim_inner_d,
        hub_d,
        hub_width,
        spoke_count,
        spoke_width,
        spoke_depth,
    )
    else {
        return None;
    };

    let dims = [
        ("outer_diameter_m", outer_d),
        ("width_m", width),
        ("rim_diameter_m", rim_d),
        ("tire_thickness_m", tire_t),
        ("rim_width_m", rim_width),
        ("rim_inner_diameter_m", rim_inner_d),
        ("hub_diameter_m", hub_d),
        ("hub_width_m", hub_width),
        ("spoke_width_m", spoke_width),
        ("spoke_depth_m", spoke_depth),
    ];
    for (name, value) in dims {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.{name}: must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.{name}: must be at most {MAX_DIM_M} m"));
        }
    }
    if spoke_count < 3 || spoke_count > 60 {
        errors.push(format!(
            "{context}.parameters.spoke_count: must be between 3 and 60"
        ));
    }
    if outer_d > 0.0 && rim_d > 0.0 && rim_inner_d > 0.0 && hub_d > 0.0 {
        if !(outer_d > rim_d + EPS) {
            errors.push(format!(
                "{context}.parameters.rim_diameter_m: must be smaller than outer_diameter_m"
            ));
        }
        if !(rim_d > rim_inner_d + EPS) {
            errors.push(format!(
                "{context}.parameters.rim_inner_diameter_m: must be smaller than rim_diameter_m"
            ));
        }
        if !(rim_inner_d > hub_d + EPS) {
            errors.push(format!(
                "{context}.parameters.hub_diameter_m: must be smaller than rim_inner_diameter_m"
            ));
        }
        let a = (outer_d - rim_d) / 4.0;
        let b = width / 2.0;
        if tire_t > 0.8 * a.min(b) + EPS {
            errors.push(format!(
                "{context}.parameters.tire_thickness_m: must be at most 0.8 * min((outer_diameter_m - rim_diameter_m)/4, width_m/2)"
            ));
        }
        let gap = (rim_inner_d - hub_d) / 2.0;
        if spoke_width > 0.0 && gap + EPS < spoke_width.max(0.002) {
            errors.push(format!(
                "{context}.parameters: (rim_inner_diameter_m - hub_diameter_m)/2 must be at least max(spoke_width_m, 0.002)"
            ));
        }
        if spoke_count >= 3 && spoke_width > 0.0 {
            let mean_radius = (rim_inner_d + hub_d) / 4.0;
            let pitch = 2.0 * std::f64::consts::PI * mean_radius / spoke_count as f64;
            if pitch + EPS < 1.1 * spoke_width {
                errors.push(format!(
                    "{context}.parameters.spoke_width_m: too wide for spoke_count at the mean rim radius"
                ));
            }
        }
    }
    if width > 0.0 && rim_width > 0.0 && hub_width > 0.0 && spoke_depth > 0.0 {
        if rim_width > width + EPS {
            errors.push(format!("{context}.parameters.rim_width_m: must not exceed width_m"));
        }
        if hub_width > rim_width + EPS {
            errors.push(format!("{context}.parameters.hub_width_m: must not exceed rim_width_m"));
        }
        if spoke_depth > hub_width + EPS {
            errors.push(format!(
                "{context}.parameters.spoke_depth_m: must not exceed hub_width_m"
            ));
        }
    }
    if errors.len() > before {
        return None;
    }

    let rim_outer_radius = rim_d / 2.0;
    let rim_inner_radius = rim_inner_d / 2.0;
    let hub_radius = hub_d / 2.0;
    let major_radius = (outer_d + rim_d) / 4.0;
    let radial_semi = (outer_d - rim_d) / 4.0;
    let axial_semi = width / 2.0;
    let tire = 2.0
        * std::f64::consts::PI
        * std::f64::consts::PI
        * major_radius
        * (radial_semi * axial_semi
            - (radial_semi - tire_t) * (axial_semi - tire_t));
    let rim = std::f64::consts::PI
        * (rim_outer_radius * rim_outer_radius - rim_inner_radius * rim_inner_radius)
        * rim_width;
    let hub = std::f64::consts::PI * hub_radius * hub_radius * hub_width;
    let spokes = spoke_count as f64
        * ((rim_inner_d - hub_d) / 2.0)
        * spoke_width
        * spoke_depth;
    Some(tire + rim + hub + spokes)
}

fn validate_wing(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    let keys = [
        "root_chord_m",
        "tip_chord_m",
        "semi_span_m",
        "thickness_ratio",
        "sweep_deg",
        "dihedral_deg",
        "side",
        "skin_thickness_m",
    ];
    if !check_keys(params, &keys, context, errors) {
        return None;
    }
    let before = errors.len();
    let root_chord = number_from(params, "root_chord_m", context, errors);
    let tip_chord = number_from(params, "tip_chord_m", context, errors);
    let span = number_from(params, "semi_span_m", context, errors);
    let thickness_ratio = number_from(params, "thickness_ratio", context, errors);
    let sweep = number_from(params, "sweep_deg", context, errors);
    let dihedral = number_from(params, "dihedral_deg", context, errors);
    let side = number_from(params, "side", context, errors);
    let skin = number_from(params, "skin_thickness_m", context, errors);

    let (
        Some(root_chord),
        Some(tip_chord),
        Some(span),
        Some(thickness_ratio),
        Some(sweep),
        Some(dihedral),
        Some(side),
        Some(skin),
    ) = (
        root_chord,
        tip_chord,
        span,
        thickness_ratio,
        sweep,
        dihedral,
        side,
        skin,
    )
    else {
        return None;
    };

    for (name, value) in [
        ("root_chord_m", root_chord),
        ("tip_chord_m", tip_chord),
        ("semi_span_m", span),
    ] {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.{name}: must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.{name}: must be at most {MAX_DIM_M} m"));
        }
    }
    if !(0.03 - EPS..=0.30 + EPS).contains(&thickness_ratio) {
        errors.push(format!(
            "{context}.parameters.thickness_ratio: must be between 0.03 and 0.30"
        ));
    }
    if !(-15.0 - EPS..=75.0 + EPS).contains(&sweep) {
        errors.push(format!("{context}.parameters.sweep_deg: must be between -15 and 75"));
    }
    if !(-15.0 - EPS..=15.0 + EPS).contains(&dihedral) {
        errors.push(format!(
            "{context}.parameters.dihedral_deg: must be between -15 and 15"
        ));
    }
    if !((side + 1.0).abs() <= EPS || (side - 1.0).abs() <= EPS) {
        errors.push(format!("{context}.parameters.side: must be -1 or 1"));
    }
    if skin < MIN_WALL_M - EPS {
        errors.push(format!(
            "{context}.parameters.skin_thickness_m: must be at least {MIN_WALL_M} m"
        ));
    }
    if thickness_ratio > 0.0
        && root_chord > 0.0
        && tip_chord > 0.0
        && skin > 0.0
    {
        let reduction = 2.0 * skin / thickness_ratio;
        if reduction > 0.8 * root_chord.min(tip_chord) + EPS {
            errors.push(format!(
                "{context}.parameters.skin_thickness_m: 2*skin_thickness_m/thickness_ratio must not exceed 0.8*min(root_chord_m, tip_chord_m)"
            ));
        }
    }
    if errors.len() > before {
        return None;
    }

    let reduction = 2.0 * skin / thickness_ratio;
    let outer = f_wing(root_chord, tip_chord);
    let inner = f_wing(root_chord - reduction, tip_chord - reduction);
    Some(K_AIRFOIL * thickness_ratio * span * (outer - inner) / 3.0)
}

fn validate_fuselage(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    let keys = [
        "length_m",
        "start_width_m",
        "start_height_m",
        "end_width_m",
        "end_height_m",
        "wall_thickness_m",
    ];
    if !check_keys(params, &keys, context, errors) {
        return None;
    }
    let before = errors.len();
    let length = number_from(params, "length_m", context, errors);
    let w0 = number_from(params, "start_width_m", context, errors);
    let h0 = number_from(params, "start_height_m", context, errors);
    let w1 = number_from(params, "end_width_m", context, errors);
    let h1 = number_from(params, "end_height_m", context, errors);
    let wall = number_from(params, "wall_thickness_m", context, errors);
    let (Some(length), Some(w0), Some(h0), Some(w1), Some(h1), Some(wall)) =
        (length, w0, h0, w1, h1, wall)
    else {
        return None;
    };

    for (name, value) in [
        ("length_m", length),
        ("start_width_m", w0),
        ("start_height_m", h0),
        ("end_width_m", w1),
        ("end_height_m", h1),
    ] {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.{name}: must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.{name}: must be at most {MAX_DIM_M} m"));
        }
    }
    if wall < MIN_WALL_M - EPS {
        errors.push(format!(
            "{context}.parameters.wall_thickness_m: must be at least {MIN_WALL_M} m"
        ));
    }
    for (name, value) in [
        ("start_width_m", w0),
        ("start_height_m", h0),
        ("end_width_m", w1),
        ("end_height_m", h1),
    ] {
        if value > 0.0 && !(value > 2.0 * wall + 0.002) {
            errors.push(format!(
                "{context}.parameters.{name}: must be greater than 2*wall_thickness_m + 0.002 m"
            ));
        }
    }
    if errors.len() > before {
        return None;
    }

    let outer = ellipse_volume_term(w0, h0, w1, h1);
    let inner = ellipse_volume_term(
        w0 - 2.0 * wall,
        h0 - 2.0 * wall,
        w1 - 2.0 * wall,
        h1 - 2.0 * wall,
    );
    Some(std::f64::consts::PI * length / 24.0 * (outer - inner))
}

fn validate_nacelle(
    params: &BTreeMap<String, Value>,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    if !check_keys(
        params,
        &["length_m", "inlet_diameter_m", "outlet_diameter_m", "wall_thickness_m"],
        context,
        errors,
    ) {
        return None;
    }
    let before = errors.len();
    let length = number_from(params, "length_m", context, errors);
    let d0 = number_from(params, "inlet_diameter_m", context, errors);
    let d1 = number_from(params, "outlet_diameter_m", context, errors);
    let wall = number_from(params, "wall_thickness_m", context, errors);
    let (Some(length), Some(d0), Some(d1), Some(wall)) = (length, d0, d1, wall) else {
        return None;
    };

    for (name, value) in [
        ("length_m", length),
        ("inlet_diameter_m", d0),
        ("outlet_diameter_m", d1),
    ] {
        if value <= 0.0 {
            errors.push(format!("{context}.parameters.{name}: must be greater than zero"));
        } else if value > MAX_DIM_M {
            errors.push(format!("{context}.parameters.{name}: must be at most {MAX_DIM_M} m"));
        }
    }
    if wall < MIN_WALL_M - EPS {
        errors.push(format!(
            "{context}.parameters.wall_thickness_m: must be at least {MIN_WALL_M} m"
        ));
    }
    for (name, value) in [
        ("inlet_diameter_m", d0),
        ("outlet_diameter_m", d1),
    ] {
        if value > 0.0 && !(value > 2.0 * wall + 0.002) {
            errors.push(format!(
                "{context}.parameters.{name}: must be greater than 2*wall_thickness_m + 0.002 m"
            ));
        }
    }
    if errors.len() > before {
        return None;
    }

    let i0 = d0 - 2.0 * wall;
    let i1 = d1 - 2.0 * wall;
    let outer = d0 * d0 + d0 * d1 + d1 * d1;
    let inner = i0 * i0 + i0 * i1 + i1 * i1;
    Some(std::f64::consts::PI * length / 12.0 * (outer - inner))
}

fn validate_kind(
    component: &ComponentSpec,
    context: &str,
    errors: &mut Vec<String>,
) -> Option<f64> {
    match component.kind.as_str() {
        "box" => validate_box(&component.parameters, context, errors),
        "plate" => validate_plate(&component.parameters, context, errors),
        "tube" => validate_tube(&component.parameters, context, errors),
        "rod" => validate_rod(&component.parameters, context, errors),
        "wheel" => validate_wheel(&component.parameters, context, errors),
        "wing" => validate_wing(&component.parameters, context, errors),
        "fuselage" => validate_fuselage(&component.parameters, context, errors),
        "nacelle" => validate_nacelle(&component.parameters, context, errors),
        other => {
            errors.push(format!(
                "{context}.kind: unsupported component kind '{other}'"
            ));
            None
        }
    }
}

fn validate_component(component: &ComponentSpec) -> Result<f64, Vec<String>> {
    let mut errors: Vec<String> = Vec::new();
    let label = if component.id.is_empty() {
        "<empty id>".to_string()
    } else {
        component.id.clone()
    };
    let context = format!("component '{label}'");

    if !valid_component_id(&component.id) {
        errors.push(format!(
            "{context}.id: must be 2 to 96 lowercase ASCII letters, digits, '_', '.', or '-', starting with a letter or digit"
        ));
    }
    if !is_printable(&component.name, 1, 120) {
        errors.push(format!(
            "{context}.name: must be 1 to 120 printable characters"
        ));
    }
    if !valid_part_number(&component.part_number) {
        errors.push(format!(
            "{context}.part_number: must be 2 to 64 uppercase ASCII letters, digits, '_', or '-', starting with an uppercase letter or digit"
        ));
    }
    if !valid_subsystem(&component.subsystem) {
        errors.push(format!(
            "{context}.subsystem: must be 2 to 32 lowercase ASCII letters, digits, or '_', starting with a letter"
        ));
    }
    if !KINDS.contains(&component.kind.as_str()) {
        errors.push(format!(
            "{context}.kind: must be one of {}",
            KINDS.join(", ")
        ));
    }
    if material_by_id(&component.material_id).is_none() {
        errors.push(format!(
            "{context}.material_id: unknown material '{}'",
            component.material_id
        ));
    }
    if !vec3_is_finite(component.position_m) {
        errors.push(format!("{context}.position_m: must contain 3 finite numbers"));
    }
    if !vec3_is_finite(component.rotation_deg) {
        errors.push(format!("{context}.rotation_deg: must contain 3 finite numbers"));
    }

    let count = component.pattern.count;
    if !(1..=MAX_PATTERN_COUNT).contains(&count) {
        errors.push(format!(
            "{context}.pattern.count: must be between 1 and {MAX_PATTERN_COUNT}"
        ));
    }
    if !vec3_is_finite(component.pattern.offset_m) {
        errors.push(format!("{context}.pattern.offset_m: must contain 3 finite numbers"));
    } else if count > 1 {
        let offset = component.pattern.offset_m;
        let norm = (offset[0] * offset[0] + offset[1] * offset[1] + offset[2] * offset[2]).sqrt();
        if !finite(norm) || norm < 1e-6 {
            errors.push(format!(
                "{context}.pattern.offset_m: offset norm must be at least 1e-6 m when count is greater than 1"
            ));
        } else if norm > MAX_DIM_M {
            errors.push(format!(
                "{context}.pattern.offset_m: offset norm must be at most {MAX_DIM_M} m"
            ));
        }
    }

    if matches!(component.kind.as_str(), "tube" | "rod")
        && (!vector_is_zero(component.position_m) || !vector_is_zero(component.rotation_deg))
    {
        errors.push(format!(
            "{context}: tube and rod use start_m/end_m, so position_m and rotation_deg must be zero"
        ));
    }

    let volume = if KINDS.contains(&component.kind.as_str()) {
        validate_kind(component, &context, &mut errors)
    } else {
        None
    };

    // If the kind was unknown, validate_kind was not called; if it was known
    // but parameters failed, its errors are already present.
    if errors.is_empty() {
        match volume {
            Some(value) if finite(value) && value > 0.0 => Ok(value),
            _ => Err(vec![format!(
                "{context}: component volume must be finite and greater than zero"
            )]),
        }
    } else {
        Err(errors)
    }
}

/// Validate one component and return its analytic unit volume in cubic metres.
/// This checks all component-level fields, including id, material, pattern, and
/// kind-specific parameter rules.
pub fn component_unit_volume_m3(component: &ComponentSpec) -> Result<f64, String> {
    validate_component(component).map_err(|errors| errors.join("; "))
}

// ---------------------------------------------------------------------------
// AssemblySpec methods
// ---------------------------------------------------------------------------

impl AssemblySpec {
    /// Validate the complete assembly contract. Returns every problem found.
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors: Vec<String> = Vec::new();

        if self.schema != ASSEMBLY_SPEC_SCHEMA {
            errors.push(format!(
                "schema must be {ASSEMBLY_SPEC_SCHEMA}, got {}",
                self.schema
            ));
        }
        if !valid_assembly_id(&self.assembly_id) {
            errors.push(
                "assembly_id: must be 3 to 80 lowercase ASCII letters, digits, '_', '.', or '-', starting with a letter or digit"
                    .to_string(),
            );
        }
        let rule = class_rule(&self.vehicle_class);
        if rule.is_none() {
            errors.push(format!(
                "vehicle_class: must be one of {}, got {}",
                VEHICLE_CLASSES.join(", "),
                self.vehicle_class
            ));
        }
        if !is_printable(&self.designation, 1, 120) {
            errors.push("designation: must be 1 to 120 printable characters".to_string());
        }
        if !is_printable(&self.description, 1, 500) {
            errors.push("description: must be 1 to 500 printable characters".to_string());
        }

        let envelope = self.envelope_m;
        for (axis, value) in [
            ("length", envelope.length),
            ("width", envelope.width),
            ("height", envelope.height),
        ] {
            if !finite(value) {
                errors.push(format!("envelope_m.{axis}: must be finite"));
                continue;
            }
            if value <= 0.0 {
                errors.push(format!("envelope_m.{axis}: must be greater than zero"));
                continue;
            }
            if let Some(rule) = &rule {
                let (low, high) = match axis {
                    "length" => rule.length,
                    "width" => rule.width,
                    _ => rule.height,
                };
                if value < low || value > high {
                    errors.push(format!(
                        "envelope_m.{axis}: must be between {low} and {high} m for vehicle_class {}",
                        self.vehicle_class
                    ));
                }
            }
        }

        if !finite(self.mass_budget_kg) || self.mass_budget_kg <= 0.0 {
            errors.push("mass_budget_kg: must be a finite number greater than zero".to_string());
        } else if self.mass_budget_kg > 700_000.0 {
            errors.push("mass_budget_kg: must be at most 700000 kg".to_string());
        }

        if self.components.is_empty() {
            errors.push("components: must contain at least one component".to_string());
        }
        if self.components.len() > MAX_BASE_COMPONENTS {
            errors.push(format!(
                "components: base component count must be at most {MAX_BASE_COMPONENTS}"
            ));
        }
        if self.joints.len() > MAX_JOINTS {
            errors.push(format!(
                "joints: joint count must be at most {MAX_JOINTS}, got {}",
                self.joints.len()
            ));
        }

        self.validate_hierarchy(&mut errors);

        let mut seen_ids: BTreeSet<String> = BTreeSet::new();
        let mut present_subsystems: BTreeSet<String> = BTreeSet::new();
        let mut expanded: u64 = 0;

        for component in &self.components {
            if !seen_ids.insert(component.id.clone()) {
                errors.push(format!("component '{}': duplicate id", component.id));
            }
            if valid_subsystem(&component.subsystem) {
                present_subsystems.insert(component.subsystem.clone());
            }
            if (1..=MAX_PATTERN_COUNT).contains(&component.pattern.count) {
                expanded += component.pattern.count as u64;
            }
            if let Err(mut component_errors) = validate_component(component) {
                errors.append(&mut component_errors);
            }
        }

        if expanded > MAX_INSTANCES {
            errors.push(format!(
                "components: expanded instance count {expanded} exceeds {MAX_INSTANCES}"
            ));
        }
        if let Some(rule) = &rule {
            if expanded < rule.min_instances as u64 {
                errors.push(format!(
                    "components: vehicle_class {} requires at least {} expanded instances, got {expanded}",
                    self.vehicle_class, rule.min_instances
                ));
            }
            for required in rule.required_subsystems {
                if !present_subsystems.contains(*required) {
                    errors.push(format!(
                        "components: vehicle_class {} requires subsystem '{required}'",
                        self.vehicle_class
                    ));
                }
            }
        }

        self.validate_joints(&mut errors);

        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Validate optional explicit joints and the derived instance tree.
    fn validate_joints(&self, errors: &mut Vec<String>) {
        let mut by_id: BTreeMap<&str, usize> = BTreeMap::new();
        let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
        for (index, component) in self.components.iter().enumerate() {
            *counts.entry(component.id.as_str()).or_insert(0) += 1;
            by_id.entry(component.id.as_str()).or_insert(index);
        }
        let unique_ids = counts.values().all(|count| *count == 1);

        let mut seen_joint_ids: BTreeSet<&str> = BTreeSet::new();
        let mut seen_children: BTreeMap<(String, u32), String> = BTreeMap::new();
        let mut overrides: BTreeMap<(usize, u32), (Option<(usize, u32)>, String, String, u32)> =
            BTreeMap::new();
        let mut tree_references_ok = unique_ids;

        for (index, joint) in self.joints.iter().enumerate() {
            let label = format!("joints[{index}] '{}'", joint.id);
            if !valid_joint_id(&joint.id) {
                errors.push(format!(
                    "{label}: id must be 2 to 64 lowercase ASCII letters, digits, '_', '.', or '-', starting with a letter or digit"
                ));
            }
            if !seen_joint_ids.insert(joint.id.as_str()) {
                errors.push(format!("{label}: duplicate joint id"));
            }
            let Some(dof) = joint_type_dof(&joint.joint_type) else {
                errors.push(format!(
                    "{label}: type must be one of {}, got '{}'",
                    JOINT_TYPES.join(", "),
                    joint.joint_type
                ));
                tree_references_ok = false;
                continue;
            };
            let moving = joint.joint_type != "fixed";

            // Axis and limit rules.
            match joint.joint_type.as_str() {
                "revolute" | "prismatic" | "cylindrical" => {
                    match joint.axis {
                        Some(axis) if axis.iter().all(|value| finite(*value)) && axis_norm(axis) > EPS => {}
                        Some(_) => errors.push(format!(
                            "{label}: axis must be a non-zero finite 3-vector"
                        )),
                        None => errors.push(format!(
                            "{label}: axis is required for {} joints",
                            joint.joint_type
                        )),
                    }
                    match (joint.lower_limit, joint.upper_limit) {
                        (Some(lower), Some(upper)) => {
                            if !finite(lower) || !finite(upper) {
                                errors.push(format!(
                                    "{label}: lower_limit and upper_limit must be finite"
                                ));
                            } else if !(lower < upper) {
                                errors.push(format!(
                                    "{label}: lower_limit {lower} must be less than upper_limit {upper}"
                                ));
                            } else if joint.joint_type == "prismatic" {
                                if lower.abs() > 100.0 || upper.abs() > 100.0 || upper - lower > 100.0 {
                                    errors.push(format!(
                                        "{label}: prismatic limits must be within [-100, 100] m and range at most 100 m"
                                    ));
                                }
                            } else if lower.abs() > TWO_PI || upper.abs() > TWO_PI || upper - lower > TWO_PI + EPS {
                                errors.push(format!(
                                    "{label}: {} limits must be within [-2*pi, 2*pi] and range at most 2*pi",
                                    joint.joint_type
                                ));
                            }
                        }
                        _ => errors.push(format!(
                            "{label}: lower_limit and upper_limit are required for {} joints",
                            joint.joint_type
                        )),
                    }
                }
                _ => {
                    // fixed and spherical do not use limits. If an axis is
                    // supplied, it must still be a valid non-zero vector.
                    if joint.lower_limit.is_some() || joint.upper_limit.is_some() {
                        errors.push(format!(
                            "{label}: limits are not allowed for {} joints",
                            joint.joint_type
                        ));
                    }
                    if let Some(axis) = joint.axis {
                        if !axis.iter().all(|value| finite(*value)) || axis_norm(axis) <= EPS {
                            errors.push(format!(
                                "{label}: axis must be a non-zero finite 3-vector when present"
                            ));
                        }
                    }
                }
            }

            let Some(child_component_index) = by_id.get(joint.component_id.as_str()).copied() else {
                if unique_ids {
                    errors.push(format!(
                        "{label}: component_id '{}' does not match any component id",
                        joint.component_id
                    ));
                }
                tree_references_ok = false;
                continue;
            };
            let child_component = &self.components[child_component_index];
            let child_count = child_component.pattern.count;
            if joint.component_index >= child_count {
                errors.push(format!(
                    "{label}: component_index {} is out of range for component '{}' with pattern count {}",
                    joint.component_index, child_component.id, child_count
                ));
                tree_references_ok = false;
                continue;
            }
            let child_key = (joint.component_id.clone(), joint.component_index);
            if let Some(existing) = seen_children.get(&child_key) {
                errors.push(format!(
                    "{label}: child instance '{}#{}' already has explicit joint '{}';",
                    joint.component_id, joint.component_index, existing
                ));
            } else {
                seen_children.insert(child_key, joint.id.clone());
            }

            // Resolve the parent component and instance.
            let (parent_component_index, parent_instance_index) = if let Some(parent_id) = &joint.parent_id {
                let Some(parent_idx) = by_id.get(parent_id.as_str()).copied() else {
                    if unique_ids {
                        errors.push(format!(
                            "{label}: parent_id '{}' does not match any component id",
                            parent_id
                        ));
                    }
                    tree_references_ok = false;
                    continue;
                };
                let parent_component = &self.components[parent_idx];
                if parent_component.subsystem != child_component.subsystem {
                    errors.push(format!(
                        "{label}: parent component '{}' is in a different subsystem ('{}' vs '{}')",
                        parent_id, parent_component.subsystem, child_component.subsystem
                    ));
                    tree_references_ok = false;
                    continue;
                }
                let parent_index = joint.parent_index.unwrap_or(0);
                if parent_index >= parent_component.pattern.count {
                    errors.push(format!(
                        "{label}: parent_index {} is out of range for parent component '{}' with pattern count {}",
                        parent_index, parent_component.id, parent_component.pattern.count
                    ));
                    tree_references_ok = false;
                    continue;
                }
                (parent_idx, parent_index)
            } else {
                if joint.parent_index.is_some() {
                    errors.push(format!(
                        "{label}: parent_index requires parent_id"
                    ));
                    tree_references_ok = false;
                    continue;
                }
                let Some(parent_id) = &child_component.parent else {
                    if moving {
                        errors.push(format!(
                            "{label}: moving joint on root component '{}' requires parent_id",
                            child_component.id
                        ));
                        tree_references_ok = false;
                        continue;
                    }
                    // Fixed root joint links the root instance to ground.
                    overrides.insert(
                        (child_component_index, joint.component_index),
                        (None, joint.joint_type.clone(), joint.id.clone(), dof),
                    );
                    continue;
                };
                let Some(parent_idx) = by_id.get(parent_id.as_str()).copied() else {
                    tree_references_ok = false;
                    continue;
                };
                let parent_component = &self.components[parent_idx];
                let parent_index = joint.component_index % parent_component.pattern.count;
                (parent_idx, parent_index)
            };

            let parent_node = (parent_component_index, parent_instance_index);
            let child_node = (child_component_index, joint.component_index);
            if parent_node == child_node {
                errors.push(format!(
                    "{label}: joint must not parent instance '{}#{}' to itself",
                    joint.component_id, joint.component_index
                ));
                tree_references_ok = false;
                continue;
            }
            overrides.insert(
                child_node,
                (Some(parent_node), joint.joint_type.clone(), joint.id.clone(), dof),
            );
        }

        if !tree_references_ok {
            return;
        }

        // Build the resolved instance-parent map. Implicit links from `parent`
        // are fixed; explicit joints override the link for that child instance.
        let mut parent_map: BTreeMap<(usize, u32), Option<(usize, u32)>> = BTreeMap::new();
        for (component_index, component) in self.components.iter().enumerate() {
            for instance_index in 0..component.pattern.count {
                let node = (component_index, instance_index);
                if let Some((parent_node, _, _, _)) = overrides.get(&node) {
                    parent_map.insert(node, *parent_node);
                } else if let Some(parent_id) = &component.parent {
                    let Some(parent_index) = by_id.get(parent_id.as_str()).copied() else {
                        return;
                    };
                    let parent_component = &self.components[parent_index];
                    let anchor = instance_index % parent_component.pattern.count;
                    parent_map.insert(node, Some((parent_index, anchor)));
                } else {
                    parent_map.insert(node, None);
                }
            }
        }

        // Every node follows at most one parent. A cycle means the overrides
        // closed a loop; because roots are linked to ground, a cycle also means
        // some instances are not connected to ground.
        for start in parent_map.keys().copied().collect::<Vec<_>>() {
            let mut seen: BTreeSet<(usize, u32)> = BTreeSet::new();
            let mut current = Some(start);
            let mut chain: Vec<String> = Vec::new();
            while let Some(node) = current {
                if !seen.insert(node) {
                    let cycle_start = chain.iter().position(|item| item == &instance_label(self, node)).unwrap_or(0);
                    let mut cycle = chain[cycle_start..].to_vec();
                    cycle.push(instance_label(self, node));
                    errors.push(format!(
                        "joints: kinematic parent cycle detected ({})",
                        cycle.join(" -> ")
                    ));
                    break;
                }
                chain.push(instance_label(self, node));
                current = parent_map.get(&node).copied().flatten();
            }
        }
    }

    /// Validate optional parent links: non-empty, known id, not self, same
    /// subsystem, and acyclic. One root per subsystem is NOT required here;
    /// use `hierarchy_is_single_root_per_subsystem` for that strict rule.
    fn validate_hierarchy(&self, errors: &mut Vec<String>) {
        let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
        let mut by_id: BTreeMap<&str, usize> = BTreeMap::new();
        for (index, component) in self.components.iter().enumerate() {
            *counts.entry(component.id.as_str()).or_insert(0) += 1;
            by_id.entry(component.id.as_str()).or_insert(index);
        }
        let unique_ids = counts.values().all(|count| *count == 1);

        for component in &self.components {
            let Some(parent) = &component.parent else {
                continue;
            };
            if parent.trim().is_empty() {
                errors.push(format!(
                    "component '{}': parent must be a non-empty component id",
                    component.id
                ));
                continue;
            }
            if parent == &component.id {
                errors.push(format!(
                    "component '{}': parent must not reference the component itself",
                    component.id
                ));
                continue;
            }
            if !unique_ids {
                continue;
            }
            match by_id.get(parent.as_str()) {
                None => errors.push(format!(
                    "component '{}': parent '{parent}' does not match any component id",
                    component.id
                )),
                Some(parent_index) => {
                    let parent_component = &self.components[*parent_index];
                    if parent_component.subsystem != component.subsystem {
                        errors.push(format!(
                            "component '{}': parent '{}' is in a different subsystem ('{}' vs '{}'); parent and child must share a subsystem",
                            component.id, parent, parent_component.subsystem, component.subsystem
                        ));
                    }
                }
            }
        }

        if !unique_ids {
            return;
        }

        // Walk child -> parent chains. A node already on the current path
        // closes a cycle. Every node is finished once, so this is linear.
        let mut state = vec![0u8; self.components.len()];
        for start in 0..self.components.len() {
            if state[start] != 0 {
                continue;
            }
            let mut path: Vec<usize> = Vec::new();
            let mut current = Some(start);
            while let Some(index) = current {
                if state[index] == 1 {
                    let cycle_start = path.iter().position(|item| *item == index).unwrap_or(0);
                    let mut chain: Vec<&str> = path[cycle_start..]
                        .iter()
                        .map(|item| self.components[*item].id.as_str())
                        .collect();
                    chain.push(self.components[index].id.as_str());
                    errors.push(format!(
                        "component '{}': parent cycle detected ({})",
                        self.components[index].id,
                        chain.join(" -> ")
                    ));
                    break;
                }
                if state[index] == 2 {
                    break;
                }
                state[index] = 1;
                path.push(index);
                current = self.components[index]
                    .parent
                    .as_ref()
                    .and_then(|parent| by_id.get(parent.as_str()).copied());
            }
            for index in path {
                state[index] = 2;
            }
        }
    }

    pub fn validated(&self) -> Result<Self, Vec<String>> {
        self.validate()?;
        Ok(self.clone())
    }

    /// Number of component types with a parent link. Returns the raw count for
    /// invalid specs so callers can report it.
    pub fn parent_links(&self) -> usize {
        self.components
            .iter()
            .filter(|component| component.parent.is_some())
            .count()
    }

    /// Sorted ids of components with no parent. Deterministic for any spec.
    pub fn roots(&self) -> Vec<String> {
        self.components
            .iter()
            .filter(|component| component.parent.is_none())
            .map(|component| component.id.clone())
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect()
    }

    /// Maximum parent-chain depth, with root depth 0. Guarded against unknown
    /// parents and cycles so invalid specs still return a finite value.
    pub fn max_depth(&self) -> usize {
        let mut by_id: BTreeMap<&str, usize> = BTreeMap::new();
        for (index, component) in self.components.iter().enumerate() {
            by_id.entry(component.id.as_str()).or_insert(index);
        }
        let mut maximum = 0usize;
        for start in 0..self.components.len() {
            let mut depth = 0usize;
            let mut seen: BTreeSet<usize> = BTreeSet::new();
            seen.insert(start);
            let mut current = start;
            while let Some(parent) = &self.components[current].parent {
                let Some(parent_index) = by_id.get(parent.as_str()).copied() else {
                    break;
                };
                if !seen.insert(parent_index) {
                    break;
                }
                depth += 1;
                if depth > self.components.len() {
                    break;
                }
                current = parent_index;
            }
            maximum = maximum.max(depth);
        }
        maximum
    }

    /// Root ids grouped by subsystem, sorted. Every subsystem present in the
    /// spec gets an entry, even when it has no roots.
    pub fn roots_per_subsystem(&self) -> BTreeMap<String, Vec<String>> {
        let mut roots: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for component in &self.components {
            let entry = roots.entry(component.subsystem.clone()).or_default();
            if component.parent.is_none() {
                entry.insert(component.id.clone());
            }
        }
        roots
            .into_iter()
            .map(|(subsystem, ids)| (subsystem, ids.into_iter().collect()))
            .collect()
    }

    /// Strict hierarchy rule for benchmark packs: the spec must be valid and
    /// every subsystem must have exactly one root.
    pub fn hierarchy_is_single_root_per_subsystem(&self) -> bool {
        if self.validate().is_err() {
            return false;
        }
        let roots = self.roots_per_subsystem();
        !roots.is_empty() && roots.values().all(|ids| ids.len() == 1)
    }

    /// Validate the spec and return one resolved kinematic link per instance in
    /// component/pattern order. Implicit hierarchy links are fixed joints;
    /// explicit joints override the link for that child instance.
    pub fn derived_kinematic_links(&self) -> Result<Vec<KinematicLink>, Vec<String>> {
        self.validate()?;
        let mut by_id: BTreeMap<&str, usize> = BTreeMap::new();
        for (index, component) in self.components.iter().enumerate() {
            by_id.insert(component.id.as_str(), index);
        }
        let mut overrides: BTreeMap<(usize, u32), &JointSpec> = BTreeMap::new();
        for joint in &self.joints {
            let child_index = by_id[joint.component_id.as_str()];
            overrides.insert((child_index, joint.component_index), joint);
        }
        let mut links = Vec::with_capacity(self.expanded_instance_count());
        for (component_index, component) in self.components.iter().enumerate() {
            for instance_index in 0..component.pattern.count {
                let node = (component_index, instance_index);
                if let Some(joint) = overrides.get(&node) {
                    let dof = joint_type_dof(&joint.joint_type).unwrap_or(0);
                    let (parent_id, parent_index) = if let Some(parent_id) = &joint.parent_id {
                        (
                            Some(parent_id.clone()),
                            Some(joint.parent_index.unwrap_or(0)),
                        )
                    } else if let Some(parent_id) = &component.parent {
                        let parent_idx = by_id[parent_id.as_str()];
                        let parent_component = &self.components[parent_idx];
                        (
                            Some(parent_id.clone()),
                            Some(instance_index % parent_component.pattern.count),
                        )
                    } else {
                        (None, None)
                    };
                    links.push(KinematicLink {
                        child_id: component.id.clone(),
                        child_index: instance_index,
                        parent_id,
                        parent_index,
                        joint_type: joint.joint_type.clone(),
                        joint_id: Some(joint.id.clone()),
                        dof,
                        subsystem: component.subsystem.clone(),
                    });
                } else if let Some(parent_id) = &component.parent {
                    let parent_idx = by_id[parent_id.as_str()];
                    let parent_component = &self.components[parent_idx];
                    links.push(KinematicLink {
                        child_id: component.id.clone(),
                        child_index: instance_index,
                        parent_id: Some(parent_id.clone()),
                        parent_index: Some(instance_index % parent_component.pattern.count),
                        joint_type: "fixed".to_string(),
                        joint_id: None,
                        dof: 0,
                        subsystem: component.subsystem.clone(),
                    });
                } else {
                    links.push(KinematicLink {
                        child_id: component.id.clone(),
                        child_index: instance_index,
                        parent_id: None,
                        parent_index: None,
                        joint_type: "fixed".to_string(),
                        joint_id: None,
                        dof: 0,
                        subsystem: component.subsystem.clone(),
                    });
                }
            }
        }
        Ok(links)
    }

    /// Deterministic topology summary for the resolved instance tree.
    pub fn kinematic_summary(&self) -> Result<KinematicSummary, Vec<String>> {
        let links = self.derived_kinematic_links()?;
        let mut index_by_key: BTreeMap<(String, u32), usize> = BTreeMap::new();
        for (index, link) in links.iter().enumerate() {
            index_by_key.insert((link.child_id.clone(), link.child_index), index);
        }
        let mut max_depth = 0usize;
        for link in &links {
            let key = (link.child_id.clone(), link.child_index);
            let mut depth = 0usize;
            let mut current = key.clone();
            let mut seen: BTreeSet<(String, u32)> = BTreeSet::new();
            while seen.insert(current.clone()) {
                let Some(index) = index_by_key.get(&current).copied() else {
                    break;
                };
                let parent = &links[index];
                let Some(parent_id) = &parent.parent_id else {
                    break;
                };
                let parent_index = parent.parent_index.unwrap_or(0);
                depth += 1;
                current = (parent_id.clone(), parent_index);
                if depth > links.len() {
                    break;
                }
            }
            max_depth = max_depth.max(depth);
        }
        let mut joint_types: BTreeMap<String, u32> = BTreeMap::new();
        for joint in &self.joints {
            *joint_types.entry(joint.joint_type.clone()).or_insert(0) += 1;
        }
        let moving_joints = links.iter().filter(|link| link.dof > 0).count();
        let mobility = links.iter().map(|link| link.dof).sum();
        Ok(KinematicSummary {
            instance_count: links.len(),
            link_count: links.len(),
            explicit_joints: self.joints.len(),
            moving_joints,
            mobility,
            max_depth,
            joint_types,
        })
    }

    /// Expanded instance count: sum of pattern counts. Not validated; returns
    /// the raw sum so callers can report it for invalid specs.
    pub fn expanded_instance_count(&self) -> usize {
        self.components
            .iter()
            .map(|component| component.pattern.count as usize)
            .sum()
    }

    pub fn component_type_count(&self) -> usize {
        self.components.len()
    }

    /// Per-component BOM roll-up. Validates the full spec first.
    pub fn component_estimates(&self) -> Result<Vec<ComponentEstimate>, Vec<String>> {
        self.validate()?;
        let mut estimates = Vec::with_capacity(self.components.len());
        for component in &self.components {
            let unit_volume_m3 = validate_component(component).map_err(|errors| errors)?;
            let material = material_by_id(&component.material_id).ok_or_else(|| {
                vec![format!(
                    "component '{}': unknown material '{}'",
                    component.id, component.material_id
                )]
            })?;
            let unit_mass_kg = unit_volume_m3 * material.density_kg_m3;
            let quantity = component.pattern.count;
            estimates.push(ComponentEstimate {
                id: component.id.clone(),
                subsystem: component.subsystem.clone(),
                kind: component.kind.clone(),
                material_id: component.material_id.clone(),
                quantity,
                unit_volume_m3,
                unit_mass_kg,
                total_volume_m3: unit_volume_m3 * quantity as f64,
                total_mass_kg: unit_mass_kg * quantity as f64,
            });
        }
        Ok(estimates)
    }

    pub fn expected_volume_m3(&self) -> Result<f64, Vec<String>> {
        Ok(self
            .component_estimates()?
            .iter()
            .map(|estimate| estimate.total_volume_m3)
            .sum())
    }

    pub fn expected_mass_kg(&self) -> Result<f64, Vec<String>> {
        Ok(self
            .component_estimates()?
            .iter()
            .map(|estimate| estimate.total_mass_kg)
            .sum())
    }

    pub fn mass_by_material(&self) -> Result<BTreeMap<String, f64>, Vec<String>> {
        let mut masses: BTreeMap<String, f64> = BTreeMap::new();
        for estimate in self.component_estimates()? {
            *masses.entry(estimate.material_id).or_insert(0.0) += estimate.total_mass_kg;
        }
        Ok(masses)
    }

    /// Expanded instance count per subsystem. Not validated; useful for
    /// summaries of candidate specs.
    pub fn subsystem_counts(&self) -> BTreeMap<String, u32> {
        let mut counts: BTreeMap<String, u32> = BTreeMap::new();
        for component in &self.components {
            *counts.entry(component.subsystem.clone()).or_insert(0) += component.pattern.count;
        }
        counts
    }

    /// Deterministic compact JSON used for hashing.
    pub fn canonical_json(&self) -> Result<String, String> {
        serde_json::to_string(self).map_err(|err| format!("canonical JSON failed: {err}"))
    }

    /// SHA-256 of the canonical spec JSON.
    pub fn assembly_hash(&self) -> Result<String, String> {
        let json = self.canonical_json()?;
        let digest = Sha256::digest(json.as_bytes());
        Ok(digest.iter().map(|byte| format!("{byte:02x}")).collect())
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn params(pairs: &[(&str, Value)]) -> BTreeMap<String, Value> {
        pairs
            .iter()
            .map(|(key, value)| (key.to_string(), value.clone()))
            .collect()
    }

    fn component(id: &str, kind: &str, parameters: BTreeMap<String, Value>) -> ComponentSpec {
        ComponentSpec {
            id: id.to_string(),
            name: format!("Test {kind} part"),
            part_number: format!("TST-{kind}").to_uppercase(),
            subsystem: "body".to_string(),
            kind: kind.to_string(),
            material_id: "aluminum_6061_t6".to_string(),
            parameters,
            position_m: [0.0, 0.0, 0.0],
            rotation_deg: [0.0, 0.0, 0.0],
            pattern: Pattern::default(),
            parent: None,
        }
    }

    fn required_subsystems(vehicle_class: &str) -> Vec<&'static str> {
        class_rule(vehicle_class).unwrap().required_subsystems.to_vec()
    }

    fn class_spec(vehicle_class: &str) -> AssemblySpec {
        let rule = class_rule(vehicle_class).unwrap();
        let envelope = match vehicle_class {
            "bicycle" => Envelope { length: 1.8, width: 0.6, height: 1.1 },
            "car" => Envelope { length: 4.7, width: 1.85, height: 1.45 },
            "truck" => Envelope { length: 8.5, width: 2.5, height: 3.4 },
            "airliner" => Envelope { length: 47.0, width: 60.0, height: 15.0 },
            _ => unreachable!(),
        };
        let required = rule.required_subsystems;
        let per_component = ((rule.min_instances as f64) / required.len() as f64).ceil() as u32;
        let components = required
            .iter()
            .enumerate()
            .map(|(index, subsystem)| {
                let mut item = component(
                    &format!("part-{index:02}"),
                    "box",
                    params(&[("size_m", json!([0.01, 0.01, 0.01]))]),
                );
                item.subsystem = subsystem.to_string();
                item.pattern = Pattern {
                    count: per_component,
                    offset_m: [0.0, 0.0, 0.001],
                };
                item
            })
            .collect();
        AssemblySpec {
            schema: ASSEMBLY_SPEC_SCHEMA.to_string(),
            assembly_id: format!("test-{vehicle_class}-01"),
            vehicle_class: vehicle_class.to_string(),
            designation: format!("Test {vehicle_class}"),
            description: "Deterministic test assembly".to_string(),
            envelope_m: envelope,
            mass_budget_kg: 100_000.0,
            components,
            joints: Vec::new(),
        }
    }

    fn assert_close(actual: f64, expected: f64, tolerance: f64) {
        let scale = expected.abs().max(1.0);
        assert!(
            (actual - expected).abs() <= tolerance * scale,
            "actual {actual} vs expected {expected} (tol {tolerance})"
        );
    }

    #[test]
    fn materials_table_has_all_11_and_lookup_rejects_unknown() {
        assert_eq!(MATERIALS.len(), 11);
        for material in MATERIALS {
            let found = material_by_id(material.id).unwrap();
            assert_eq!(found.id, material.id);
            assert!(found.density_kg_m3 > 0.0);
            assert!(found.elastic_modulus_pa > 0.0);
            assert!(found.yield_strength_pa > 0.0);
            assert!(found.poisson_ratio > 0.0 && found.poisson_ratio < 0.5);
        }
        assert!(material_by_id("unobtainium").is_none());
        assert_eq!(material_by_id("steel_1018_nominal").unwrap().density_kg_m3, 7850.0);
        assert_eq!(material_by_id("carbon_fiber_epoxy").unwrap().density_kg_m3, 1600.0);
    }

    #[test]
    fn valid_specs_for_every_vehicle_class_pass_validation() {
        for vehicle_class in VEHICLE_CLASSES {
            let spec = class_spec(vehicle_class);
            spec.validate().unwrap_or_else(|errors| panic!("{vehicle_class}: {errors:?}"));
            assert!(spec.expanded_instance_count() as u32 >= class_rule(vehicle_class).unwrap().min_instances);
            assert_eq!(spec.component_type_count(), required_subsystems(vehicle_class).len());
        }
    }

    #[test]
    fn unknown_fields_are_rejected() {
        let spec = class_spec("bicycle");
        let mut value = serde_json::to_value(&spec).unwrap();
        value["unexpected"] = json!(1);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());

        let mut value = serde_json::to_value(&spec).unwrap();
        value["components"][0]["unexpected"] = json!(true);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());

        let mut value = serde_json::to_value(&spec).unwrap();
        value["components"][0]["parameters"]["extra"] = json!(1.0);
        let parsed: AssemblySpec = serde_json::from_value(value).unwrap();
        let errors = parsed.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("unexpected parameter")), "{errors:?}");

        let mut value = serde_json::to_value(&spec).unwrap();
        value["envelope_m"]["extra"] = json!(1.0);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());

        let mut value = serde_json::to_value(&spec).unwrap();
        value["components"][0]["pattern"]["extra"] = json!(1);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());
    }

    #[test]
    fn optional_fields_have_zero_and_single_defaults() {
        let value = json!({
            "schema": "loop.assembly-spec.v1",
            "assembly_id": "optional-defaults",
            "vehicle_class": "bicycle",
            "designation": "Defaults",
            "description": "Optional position, rotation, and pattern fields.",
            "envelope_m": {"length": 1.8, "width": 0.6, "height": 1.1},
            "mass_budget_kg": 20.0,
            "components": [{
                "id": "box-01",
                "name": "Box",
                "part_number": "BOX-01",
                "subsystem": "frame",
                "kind": "box",
                "material_id": "aluminum_6061_t6",
                "parameters": {"size_m": [0.1, 0.1, 0.1]}
            }]
        });
        let spec: AssemblySpec = serde_json::from_value(value).unwrap();
        let item = &spec.components[0];
        assert_eq!(item.position_m, [0.0, 0.0, 0.0]);
        assert_eq!(item.rotation_deg, [0.0, 0.0, 0.0]);
        assert_eq!(item.pattern.count, 1);
        assert_eq!(item.pattern.offset_m, [0.0, 0.0, 0.0]);
        assert_eq!(item.parent, None);
        assert_eq!(spec.expanded_instance_count(), 1);
    }

    #[test]
    fn duplicate_component_ids_are_rejected() {
        let mut spec = class_spec("bicycle");
        spec.components[1].id = spec.components[0].id.clone();
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("duplicate id")), "{errors:?}");
    }

    #[test]
    fn invalid_top_level_fields_are_rejected() {
        let mut spec = class_spec("car");
        spec.schema = "loop.assembly-spec.v2".into();
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("schema")));

        let mut spec = class_spec("car");
        spec.assembly_id = "Bad ID".into();
        assert!(spec.validate().is_err());

        let mut spec = class_spec("car");
        spec.vehicle_class = "spaceship".into();
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("vehicle_class")));

        let mut spec = class_spec("car");
        spec.designation = "bad\nline".into();
        assert!(spec.validate().is_err());

        let mut spec = class_spec("car");
        spec.description = String::new();
        assert!(spec.validate().is_err());

        let mut spec = class_spec("car");
        spec.mass_budget_kg = 0.0;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("mass_budget_kg")));

        let mut spec = class_spec("car");
        spec.mass_budget_kg = 700_001.0;
        assert!(spec.validate().is_err());

        let mut spec = class_spec("car");
        spec.components.clear();
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("components")));
    }

    #[test]
    fn envelope_scale_limits_are_enforced_per_class() {
        let mut spec = class_spec("bicycle");
        spec.envelope_m.length = 3.0;
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("envelope_m.length")), "{errors:?}");

        let mut spec = class_spec("car");
        spec.envelope_m.width = 1.0;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("envelope_m.width")));

        let mut spec = class_spec("truck");
        spec.envelope_m.height = 4.9;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("envelope_m.height")));

        let mut spec = class_spec("airliner");
        spec.envelope_m.length = 12.0;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("envelope_m.length")));

        let mut spec = class_spec("car");
        spec.envelope_m.length = f64::NAN;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("finite")));
    }

    #[test]
    fn required_subsystems_are_enforced() {
        let mut spec = class_spec("car");
        spec.components[0].subsystem = "misc".into();
        let removed = spec.components[0].subsystem.clone();
        assert_eq!(removed, "misc");
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("requires subsystem")), "{errors:?}");

        let mut spec = class_spec("airliner");
        spec.components.retain(|component| component.subsystem != "payload");
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("'payload'")), "{errors:?}");
    }

    #[test]
    fn minimum_instance_count_is_enforced_for_each_class() {
        for vehicle_class in VEHICLE_CLASSES {
            let mut spec = class_spec(vehicle_class);
            for component in &mut spec.components {
                component.pattern.count = 1;
            }
            let errors = spec.validate().unwrap_err();
            assert!(
                errors.iter().any(|e| e.contains("requires at least")),
                "{vehicle_class}: {errors:?}"
            );
        }
    }

    #[test]
    fn pattern_count_offset_and_total_limit_are_checked() {
        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 0;
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("pattern.count")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 201;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("pattern.count")));

        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 2;
        spec.components[0].pattern.offset_m = [0.0, 0.0, 0.0];
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("offset norm")));

        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 2;
        spec.components[0].pattern.offset_m = [101.0, 0.0, 0.0];
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("offset norm")));

        let mut spec = class_spec("airliner");
        for component in &mut spec.components {
            component.pattern = Pattern { count: 200, offset_m: [0.0, 0.0, 0.001] };
        }
        // 8 x 200 = 1600 is valid; a second large base list pushes it past 5000.
        spec.components.extend((0..20).map(|index| {
            let mut item = component(
                &format!("extra-{index:02}"),
                "box",
                params(&[("size_m", json!([0.01, 0.01, 0.01]))]),
            );
            item.subsystem = "cabin".into();
            item.pattern = Pattern { count: 200, offset_m: [0.0, 0.0, 0.001] };
            item
        }));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("exceeds 5000")), "{errors:?}");
    }

    #[test]
    fn line_kinds_reject_position_and_rotation() {
        let mut tube = component(
            "tube-01",
            "tube",
            params(&[
                ("start_m", json!([0.0, 0.0, 0.0])),
                ("end_m", json!([1.0, 0.0, 0.0])),
                ("outer_diameter_m", json!(0.05)),
                ("wall_thickness_m", json!(0.002)),
            ]),
        );
        tube.position_m = [0.1, 0.0, 0.0];
        let error = component_unit_volume_m3(&tube).unwrap_err();
        assert!(error.contains("position_m and rotation_deg must be zero"), "{error}");

        let mut rod = component(
            "rod-01",
            "rod",
            params(&[
                ("start_m", json!([0.0, 0.0, 0.0])),
                ("end_m", json!([1.0, 0.0, 0.0])),
                ("diameter_m", json!(0.05)),
            ]),
        );
        rod.rotation_deg = [0.0, 10.0, 0.0];
        assert!(component_unit_volume_m3(&rod).unwrap_err().contains("must be zero"));

        // Other kinds may use transforms.
        let mut plate = component("plate-01", "plate", params(&[("size_m", json!([0.1, 0.1, 0.1]))]));
        plate.kind = "box".into();
        plate.position_m = [1.0, 2.0, 3.0];
        plate.rotation_deg = [10.0, 20.0, 30.0];
        component_unit_volume_m3(&plate).unwrap();
    }

    #[test]
    fn param_keys_must_match_kind_exactly() {
        let mut box_component = component("box-01", "box", params(&[("size_m", json!([0.1, 0.1, 0.1]))]));
        box_component.parameters.insert("diameter_m".into(), json!(0.01));
        assert!(component_unit_volume_m3(&box_component).unwrap_err().contains("unexpected parameter"));

        let missing = component("tube-01", "tube", params(&[("start_m", json!([0.0, 0.0, 0.0]))]));
        let error = component_unit_volume_m3(&missing).unwrap_err();
        assert!(error.contains("missing"), "{error}");
    }

    #[test]
    fn box_volume_and_invalid_sizes() {
        let good = component("box-01", "box", params(&[("size_m", json!([2.0, 3.0, 4.0]))]));
        assert_close(component_unit_volume_m3(&good).unwrap(), 24.0, 1e-12);

        for size in [json!([0.0, 1.0, 1.0]), json!([-1.0, 1.0, 1.0]), json!([101.0, 1.0, 1.0])] {
            let bad = component("box-01", "box", params(&[("size_m", size)]));
            assert!(component_unit_volume_m3(&bad).is_err());
        }
        let bad = component("box-01", "box", params(&[("size_m", json!([1.0, 1.0]))]));
        assert!(component_unit_volume_m3(&bad).is_err());
        let bad = component("box-01", "box", params(&[("size_m", json!([1.0, true, 1.0]))]));
        assert!(component_unit_volume_m3(&bad).is_err());
    }

    #[test]
    fn plate_volume_and_geometric_rules() {
        let good = component(
            "plate-01",
            "plate",
            params(&[
                ("length_m", json!(0.12)),
                ("width_m", json!(0.08)),
                ("thickness_m", json!(0.006)),
                ("corner_radius_m", json!(0.004)),
                ("hole_diameter_m", json!(0.008)),
                ("hole_inset_m", json!(0.012)),
                ("hole_count", json!(4)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 5.631_122_131_576_613e-5, 1e-12);

        let mut bad = good.clone();
        bad.parameters.insert("hole_count".into(), json!(5));
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.parameters.insert("hole_count".into(), json!(4.0));
        assert!(component_unit_volume_m3(&bad).unwrap_err().contains("integer"));

        let mut bad = good.clone();
        bad.parameters.insert("hole_inset_m".into(), json!(0.004));
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.parameters.insert("corner_radius_m".into(), json!(0.05));
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.parameters.insert("corner_radius_m".into(), json!(-0.001));
        assert!(component_unit_volume_m3(&bad).is_err());

        // Zero corner radius is valid when wall clearance still holds.
        let mut zero_radius = good.clone();
        zero_radius.parameters.insert("corner_radius_m".into(), json!(0.0));
        assert!(component_unit_volume_m3(&zero_radius).unwrap() > 0.0);
    }

    #[test]
    fn tube_volume_and_wall_rules() {
        let good = component(
            "tube-01",
            "tube",
            params(&[
                ("start_m", json!([0.0, 0.0, 0.0])),
                ("end_m", json!([0.1, 0.0, 0.0])),
                ("outer_diameter_m", json!(0.04)),
                ("wall_thickness_m", json!(0.003)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 3.487_167_845_484_67e-5, 1e-12);

        for (outer, wall) in [(0.04, 0.02), (0.04, 0.0001), (0.0, 0.001), (101.0, 0.001)] {
            let mut bad = good.clone();
            bad.parameters.insert("outer_diameter_m".into(), json!(outer));
            bad.parameters.insert("wall_thickness_m".into(), json!(wall));
            assert!(component_unit_volume_m3(&bad).is_err(), "outer={outer} wall={wall}");
        }
        let mut bad = good.clone();
        bad.parameters.insert("end_m".into(), json!([0.0, 0.0, 0.0]));
        assert!(component_unit_volume_m3(&bad).unwrap_err().contains("distinct"));
    }

    #[test]
    fn rod_volume_and_diameter_rules() {
        let good = component(
            "rod-01",
            "rod",
            params(&[
                ("start_m", json!([0.0, 0.0, 0.0])),
                ("end_m", json!([0.0, 0.0, 0.3])),
                ("diameter_m", json!(0.02)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 9.424_777_960_769_378e-5, 1e-12);

        let mut bad = good.clone();
        bad.parameters.insert("diameter_m".into(), json!(0.0));
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.parameters.insert("end_m".into(), json!([0.0, 0.0, 0.3 + 101.0]));
        assert!(component_unit_volume_m3(&bad).unwrap_err().contains("length"));
    }

    #[test]
    fn wheel_volume_and_geometric_rules() {
        let good = component(
            "wheel-01",
            "wheel",
            params(&[
                ("outer_diameter_m", json!(1.0)),
                ("width_m", json!(0.2)),
                ("rim_diameter_m", json!(0.6)),
                ("tire_thickness_m", json!(0.01)),
                ("rim_width_m", json!(0.16)),
                ("rim_inner_diameter_m", json!(0.2)),
                ("hub_diameter_m", json!(0.08)),
                ("hub_width_m", json!(0.1)),
                ("spoke_count", json!(6)),
                ("spoke_width_m", json!(0.02)),
                ("spoke_depth_m", json!(0.02)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 0.055_860_839_480_179_54, 1e-12);

        // Zero-spoke wheels cannot connect hub to rim in one solid, so they are invalid.
        let mut no_spokes = good.clone();
        no_spokes.parameters.insert("spoke_count".into(), json!(0));
        assert!(component_unit_volume_m3(&no_spokes).is_err());

        for (key, value) in [
            ("rim_diameter_m", json!(1.0)),
            ("rim_inner_diameter_m", json!(0.7)),
            ("hub_diameter_m", json!(0.25)),
            ("tire_thickness_m", json!(0.09)),
            ("rim_width_m", json!(0.21)),
            ("hub_width_m", json!(0.17)),
            ("spoke_depth_m", json!(0.11)),
            ("spoke_count", json!(2)),
            ("spoke_count", json!(61)),
            ("spoke_count", json!(3.0)),
            ("spoke_width_m", json!(0.08)),
        ] {
            let mut bad = good.clone();
            bad.parameters.insert(key.into(), value.clone());
            assert!(component_unit_volume_m3(&bad).is_err(), "key={key} value={value}");
        }
    }

    #[test]
    fn wing_volume_and_geometric_rules() {
        let good = component(
            "wing-01",
            "wing",
            params(&[
                ("root_chord_m", json!(2.0)),
                ("tip_chord_m", json!(1.0)),
                ("semi_span_m", json!(3.0)),
                ("thickness_ratio", json!(0.12)),
                ("sweep_deg", json!(25.0)),
                ("dihedral_deg", json!(5.0)),
                ("side", json!(1)),
                ("skin_thickness_m", json!(0.01)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 0.115_750_166_666_666_67, 1e-12);

        let mut left = good.clone();
        left.parameters.insert("side".into(), json!(-1));
        assert_close(component_unit_volume_m3(&left).unwrap(), 0.115_750_166_666_666_67, 1e-12);

        for (key, value) in [
            ("root_chord_m", json!(0.0)),
            ("tip_chord_m", json!(101.0)),
            ("semi_span_m", json!(-1.0)),
            ("thickness_ratio", json!(0.02)),
            ("thickness_ratio", json!(0.31)),
            ("sweep_deg", json!(80.0)),
            ("dihedral_deg", json!(-16.0)),
            ("side", json!(0)),
            ("side", json!(2)),
            ("skin_thickness_m", json!(0.0001)),
            ("skin_thickness_m", json!(0.5)),
        ] {
            let mut bad = good.clone();
            bad.parameters.insert(key.into(), value.clone());
            assert!(component_unit_volume_m3(&bad).is_err(), "key={key} value={value}");
        }
    }

    #[test]
    fn fuselage_volume_and_wall_rules() {
        let good = component(
            "fuselage-01",
            "fuselage",
            params(&[
                ("length_m", json!(2.0)),
                ("start_width_m", json!(1.0)),
                ("start_height_m", json!(1.0)),
                ("end_width_m", json!(0.5)),
                ("end_height_m", json!(0.5)),
                ("wall_thickness_m", json!(0.02)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 0.091_734_505_484_821_97, 1e-12);

        for (key, value) in [
            ("wall_thickness_m", json!(0.0001)),
            ("wall_thickness_m", json!(0.26)),
            ("start_width_m", json!(0.0)),
            ("end_height_m", json!(-0.5)),
            ("length_m", json!(101.0)),
        ] {
            let mut bad = good.clone();
            bad.parameters.insert(key.into(), value.clone());
            assert!(component_unit_volume_m3(&bad).is_err(), "key={key} value={value}");
        }

        // A 2 mm margin above 2*wall is not enough if wall change leaves no skin.
        let mut bad = good.clone();
        bad.parameters.insert("end_width_m".into(), json!(0.042));
        bad.parameters.insert("end_height_m".into(), json!(0.042));
        assert!(component_unit_volume_m3(&bad).is_err());
    }

    #[test]
    fn nacelle_volume_and_wall_rules() {
        let good = component(
            "nacelle-01",
            "nacelle",
            params(&[
                ("length_m", json!(1.0)),
                ("inlet_diameter_m", json!(1.0)),
                ("outlet_diameter_m", json!(0.8)),
                ("wall_thickness_m", json!(0.02)),
            ]),
        );
        assert_close(component_unit_volume_m3(&good).unwrap(), 0.055_292_030_703_180_43, 1e-12);

        for (key, value) in [
            ("wall_thickness_m", json!(0.0001)),
            ("inlet_diameter_m", json!(0.041)),
            ("outlet_diameter_m", json!(0.0)),
            ("length_m", json!(101.0)),
        ] {
            let mut bad = good.clone();
            bad.parameters.insert(key.into(), value.clone());
            assert!(component_unit_volume_m3(&bad).is_err(), "key={key} value={value}");
        }
    }

    #[test]
    fn component_estimates_mass_rollup_and_maps() {
        let mut spec = class_spec("bicycle");
        let plate_volume = 5.631_122_131_576_613e-5;
        spec.components[0].kind = "plate".into();
        spec.components[0].parameters = params(&[
            ("length_m", json!(0.12)),
            ("width_m", json!(0.08)),
            ("thickness_m", json!(0.006)),
            ("corner_radius_m", json!(0.004)),
            ("hole_diameter_m", json!(0.008)),
            ("hole_inset_m", json!(0.012)),
            ("hole_count", json!(4)),
        ]);
        spec.components[0].pattern = Pattern { count: 6, offset_m: [0.0, 0.0, 0.01] };
        spec.components[1].material_id = "carbon_fiber_epoxy".into();

        let estimates = spec.component_estimates().unwrap();
        assert_eq!(estimates.len(), spec.components.len());
        assert_eq!(estimates[0].quantity, 6);
        assert_close(estimates[0].unit_volume_m3, plate_volume, 1e-12);
        assert_close(estimates[0].unit_mass_kg, plate_volume * 2700.0, 1e-12);
        assert_close(estimates[0].total_mass_kg, plate_volume * 2700.0 * 6.0, 1e-12);

        let total_mass: f64 = estimates.iter().map(|estimate| estimate.total_mass_kg).sum();
        let total_volume: f64 = estimates.iter().map(|estimate| estimate.total_volume_m3).sum();
        assert_close(spec.expected_mass_kg().unwrap(), total_mass, 1e-12);
        assert_close(spec.expected_volume_m3().unwrap(), total_volume, 1e-12);

        let by_material = spec.mass_by_material().unwrap();
        assert!(by_material.contains_key("aluminum_6061_t6"));
        assert!(by_material.contains_key("carbon_fiber_epoxy"));
        assert!(!by_material.contains_key("steel_1018_nominal"));
        let material_total: f64 = by_material.values().sum();
        assert_close(material_total, total_mass, 1e-12);
        let carbon_quantity = spec.components[1].pattern.count as f64;
        assert_close(
            by_material["carbon_fiber_epoxy"],
            carbon_quantity * 0.01_f64.powi(3) * 1600.0,
            1e-12,
        );

        let counts = spec.subsystem_counts();
        let required = required_subsystems("bicycle");
        let per_component = ((class_rule("bicycle").unwrap().min_instances as f64) / required.len() as f64).ceil() as u32;
        assert_eq!(counts.len(), required.len());
        assert!(counts.values().all(|count| *count == per_component));
        assert_eq!(counts.values().sum::<u32>() as usize, spec.expanded_instance_count());
    }

    #[test]
    fn mass_budget_can_reject_before_build() {
        // Mass-budget enforcement lives in assembly_check and the Rust
        // orchestrator. The library exposes the roll-up that drives it.
        let spec = class_spec("bicycle");
        let mass = spec.expected_mass_kg().unwrap();
        assert!(mass < spec.mass_budget_kg);
        assert!(mass > 0.0);
    }

    #[test]
    fn hash_is_deterministic_and_sensitive() {
        let spec = class_spec("car");
        let a = spec.assembly_hash().unwrap();
        let b = spec.assembly_hash().unwrap();
        assert_eq!(a, b);
        assert_eq!(a.len(), 64);
        assert!(a.chars().all(|ch| ch.is_ascii_hexdigit() && !ch.is_ascii_uppercase()));

        let mut other = spec.clone();
        other.components[0].pattern.offset_m[0] += 0.001;
        assert_ne!(a, other.assembly_hash().unwrap());

        let mut reverse = spec.clone();
        reverse.components.reverse();
        let mut forward_reordered = spec.clone();
        forward_reordered.schema = "loop.assembly-spec.v2".into();
        assert_ne!(a, forward_reordered.assembly_hash().unwrap());
        // Changing component order is a different canonical spec.
        assert_ne!(a, reverse.assembly_hash().unwrap());
    }

    #[test]
    fn malformed_numbers_booleans_and_unknown_material_are_rejected() {
        let mut spec = class_spec("bicycle");
        spec.components[0].parameters.insert("size_m".into(), json!([0.01, 0.01, true]));
        assert!(spec.validate().is_err());

        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 1;
        let mut value = serde_json::to_value(&spec).unwrap();
        value["components"][0]["pattern"]["count"] = json!(true);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());

        let mut spec = class_spec("bicycle");
        spec.components[0].pattern.count = 2;
        value = serde_json::to_value(&spec).unwrap();
        value["components"][0]["pattern"]["count"] = json!(2.5);
        assert!(serde_json::from_value::<AssemblySpec>(value).is_err());

        let mut spec = class_spec("bicycle");
        spec.components[0].material_id = "unobtainium".into();
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("unknown material")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        spec.components[0].position_m = [0.0, f64::INFINITY, 0.0];
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("position_m")), "{errors:?}");
    }

    #[test]
    fn component_identifier_patterns_are_enforced() {
        let good = component("box-01", "box", params(&[("size_m", json!([0.1, 0.1, 0.1]))]));
        component_unit_volume_m3(&good).unwrap();

        for id in ["a", "Box-01", "-box", "box 01", "box/01"] {
            let mut bad = good.clone();
            bad.id = id.into();
            assert!(component_unit_volume_m3(&bad).is_err(), "id={id}");
        }

        let mut bad = good.clone();
        bad.part_number = "lower-01".into();
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.subsystem = "Body".into();
        assert!(component_unit_volume_m3(&bad).is_err());

        let mut bad = good.clone();
        bad.name = String::new();
        assert!(component_unit_volume_m3(&bad).is_err());
    }

    #[test]
    fn invalid_vehicle_class_envelope_is_not_skipped() {
        let mut spec = class_spec("car");
        spec.vehicle_class = "boat".into();
        spec.envelope_m = Envelope { length: -1.0, width: 0.0, height: f64::NAN };
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|e| e.contains("vehicle_class")));
        assert!(errors.iter().any(|e| e.contains("envelope_m.length")));
        assert!(errors.iter().any(|e| e.contains("envelope_m.width")));
        assert!(errors.iter().any(|e| e.contains("envelope_m.height")));
    }

    #[test]
    fn validated_returns_a_clone_only_for_valid_specs() {
        let spec = class_spec("truck");
        assert_eq!(spec.validated().unwrap(), spec);
        let mut bad = spec;
        bad.components[0].pattern.count = 0;
        assert!(bad.validated().is_err());
    }

    fn add_child(spec: &mut AssemblySpec, id: &str, subsystem: &str, parent: Option<String>) {
        let mut child = component(id, "box", params(&[("size_m", json!([0.01, 0.01, 0.01]))]));
        child.subsystem = subsystem.to_string();
        child.parent = parent;
        spec.components.push(child);
    }

    #[test]
    fn valid_parent_tree_has_deterministic_helpers_and_strict_rule() {
        let mut spec = class_spec("bicycle");
        let root_id = spec.components[0].id.clone();
        assert_eq!(spec.components[0].subsystem, "frame");
        add_child(&mut spec, "frame-child", "frame", Some(root_id.clone()));
        spec.validate().unwrap();

        assert_eq!(spec.parent_links(), 1);
        let roots = spec.roots();
        assert_eq!(roots.len(), 5);
        assert!(!roots.contains(&"frame-child".to_string()));
        assert!(roots.contains(&root_id));
        assert!(roots.windows(2).all(|pair| pair[0] < pair[1]));
        assert_eq!(spec.max_depth(), 1);

        let by_subsystem = spec.roots_per_subsystem();
        assert_eq!(by_subsystem.len(), 5);
        assert_eq!(by_subsystem["frame"], vec![root_id.clone()]);
        assert!(by_subsystem["wheels"].len() == 1);
        assert!(spec.hierarchy_is_single_root_per_subsystem());
    }

    #[test]
    fn unparented_second_root_keeps_validation_but_fails_strict_rule() {
        let mut spec = class_spec("bicycle");
        add_child(&mut spec, "frame-extra", "frame", None);
        spec.validate().unwrap();
        assert_eq!(spec.parent_links(), 0);
        assert_eq!(spec.max_depth(), 0);
        assert_eq!(spec.roots_per_subsystem()["frame"].len(), 2);
        assert!(!spec.hierarchy_is_single_root_per_subsystem());

        // Adding the missing link makes the subsystem a one-root tree again.
        let root_id = spec.components[0].id.clone();
        spec.components.last_mut().unwrap().parent = Some(root_id);
        spec.validate().unwrap();
        assert!(spec.hierarchy_is_single_root_per_subsystem());
    }

    #[test]
    fn absent_and_null_parent_parse_as_none() {
        let spec = class_spec("bicycle");
        let value = serde_json::to_value(&spec).unwrap();
        assert!(value["components"][0].get("parent").is_none());
        let parsed: AssemblySpec = serde_json::from_value(value.clone()).unwrap();
        assert!(parsed.components.iter().all(|item| item.parent.is_none()));

        let mut with_null = value;
        with_null["components"][0]["parent"] = Value::Null;
        let parsed: AssemblySpec = serde_json::from_value(with_null).unwrap();
        assert_eq!(parsed.components[0].parent, None);
        parsed.validate().unwrap();

        let mut with_parent = serde_json::to_value(&spec).unwrap();
        with_parent["components"][1]["parent"] = json!("part-00");
        with_parent["components"][1]["subsystem"] = json!("frame");
        with_parent["components"][1]["id"] = json!("frame-child");
        let parsed: AssemblySpec = serde_json::from_value(with_parent).unwrap();
        assert_eq!(parsed.components[1].parent.as_deref(), Some("part-00"));
    }

    #[test]
    fn self_parent_is_rejected() {
        let mut spec = class_spec("bicycle");
        let id = spec.components[0].id.clone();
        spec.components[0].parent = Some(id.clone());
        let errors = spec.validate().unwrap_err();
        assert!(
            errors.iter().any(|error| error.contains(&id) && error.contains("itself")),
            "{errors:?}"
        );
        assert_eq!(spec.parent_links(), 1);
        assert!(!spec.hierarchy_is_single_root_per_subsystem());
    }

    #[test]
    fn unknown_parent_is_rejected() {
        let mut spec = class_spec("bicycle");
        spec.components[0].parent = Some("missing-parent".into());
        let errors = spec.validate().unwrap_err();
        assert!(
            errors.iter().any(|error| error.contains("missing-parent") && error.contains("does not match")),
            "{errors:?}"
        );
        // Unknown parents are not roots.
        assert_eq!(spec.roots().len(), 4);
        assert_eq!(spec.roots_per_subsystem()["frame"], Vec::<String>::new());
    }

    #[test]
    fn whitespace_parent_is_rejected() {
        let mut spec = class_spec("bicycle");
        spec.components[0].parent = Some("   ".into());
        let errors = spec.validate().unwrap_err();
        assert!(
            errors.iter().any(|error| error.contains("non-empty component id")),
            "{errors:?}"
        );
    }

    #[test]
    fn cross_subsystem_parent_is_rejected() {
        let mut spec = class_spec("car");
        assert_eq!(spec.components[0].subsystem, "body");
        assert_eq!(spec.components[1].subsystem, "wheels");
        spec.components[0].parent = Some(spec.components[1].id.clone());
        let errors = spec.validate().unwrap_err();
        assert!(
            errors.iter().any(|error| error.contains("different subsystem")),
            "{errors:?}"
        );
    }

    #[test]
    fn parent_cycles_are_rejected_with_the_chain() {
        let mut spec = class_spec("bicycle");
        add_child(&mut spec, "chain-a", "frame", Some("chain-b".into()));
        add_child(&mut spec, "chain-b", "frame", Some("chain-c".into()));
        add_child(&mut spec, "chain-c", "frame", Some("chain-a".into()));
        let errors = spec.validate().unwrap_err();
        assert!(
            errors.iter().any(|error| {
                error.contains("parent cycle detected")
                    && error.contains("chain-a -> chain-b -> chain-c -> chain-a")
            }),
            "{errors:?}"
        );
        assert!(!spec.hierarchy_is_single_root_per_subsystem());
        assert!(spec.max_depth() <= spec.components.len());
    }

    #[test]
    fn hash_changes_when_a_parent_link_is_added() {
        let mut spec = class_spec("bicycle");
        let root_id = spec.components[0].id.clone();
        add_child(&mut spec, "frame-child", "frame", None);
        let unparented = spec.assembly_hash().unwrap();
        spec.components.last_mut().unwrap().parent = Some(root_id);
        let parented = spec.assembly_hash().unwrap();
        assert_ne!(unparented, parented);
        assert_eq!(parented, spec.assembly_hash().unwrap());
    }

    fn frame_child(spec: &mut AssemblySpec, id: &str, count: u32) {
        let root_id = spec.components[0].id.clone();
        add_child(spec, id, "frame", Some(root_id));
        let child = spec.components.last_mut().unwrap();
        child.pattern = Pattern {
            count,
            offset_m: if count > 1 { [0.0, 0.0, 0.01] } else { [0.0, 0.0, 0.0] },
        };
    }

    fn joint(
        id: &str,
        joint_type: &str,
        component_id: &str,
        component_index: u32,
        parent_id: Option<&str>,
        parent_index: Option<u32>,
    ) -> JointSpec {
        let (axis, lower_limit, upper_limit) = match joint_type {
            "revolute" => (Some([0.0, 1.0, 0.0]), Some(-1.0), Some(1.0)),
            "prismatic" => (Some([1.0, 0.0, 0.0]), Some(-0.1), Some(0.1)),
            "cylindrical" => (Some([0.0, 0.0, 1.0]), Some(-1.0), Some(1.0)),
            _ => (None, None, None),
        };
        JointSpec {
            id: id.to_string(),
            joint_type: joint_type.to_string(),
            component_id: component_id.to_string(),
            component_index,
            parent_id: parent_id.map(str::to_string),
            parent_index,
            axis,
            lower_limit,
            upper_limit,
        }
    }

    #[test]
    fn valid_revolute_joint_derives_parent_and_summary() {
        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 3);
        let root_id = spec.components[0].id.clone();
        spec.joints.push(joint("chain-a-spin", "revolute", "chain-a", 2, None, None));
        spec.validate().unwrap();
        let summary = spec.kinematic_summary().unwrap();
        assert_eq!(summary.instance_count, 33);
        assert_eq!(summary.link_count, 33);
        assert_eq!(summary.explicit_joints, 1);
        assert_eq!(summary.moving_joints, 1);
        assert_eq!(summary.mobility, 1);
        assert_eq!(summary.max_depth, 1);
        assert_eq!(summary.joint_types["revolute"], 1);
        let links = spec.derived_kinematic_links().unwrap();
        let link = links
            .iter()
            .find(|link| link.child_id == "chain-a" && link.child_index == 2)
            .unwrap();
        assert_eq!(link.parent_id.as_deref(), Some(root_id.as_str()));
        assert_eq!(link.parent_index, Some(2));
        assert_eq!(link.joint_type, "revolute");
        assert_eq!(link.joint_id.as_deref(), Some("chain-a-spin"));
        assert_eq!(link.dof, 1);
        // Root links are fixed ground links and have zero DOF.
        assert!(links.iter().filter(|link| link.parent_id.is_none()).all(|link| link.dof == 0));
        assert_eq!(links, spec.derived_kinematic_links().unwrap());
    }

    #[test]
    fn all_joint_types_validate_and_report_dof() {
        let mut spec = class_spec("bicycle");
        let root_id = spec.components[0].id.clone();
        for name in ["j-fixed", "j-rev", "j-pris", "j-sph", "j-cyl"] {
            frame_child(&mut spec, name, 1);
        }
        spec.joints.push(joint("fixed-1", "fixed", "j-fixed", 0, Some(&root_id), Some(0)));
        spec.joints.push(joint("rev-1", "revolute", "j-rev", 0, Some(&root_id), Some(0)));
        spec.joints.push(joint("pris-1", "prismatic", "j-pris", 0, Some(&root_id), Some(0)));
        spec.joints.push(joint("sph-1", "spherical", "j-sph", 0, Some(&root_id), Some(0)));
        spec.joints.push(joint("cyl-1", "cylindrical", "j-cyl", 0, Some(&root_id), Some(0)));
        spec.validate().unwrap();
        let summary = spec.kinematic_summary().unwrap();
        assert_eq!(summary.explicit_joints, 5);
        assert_eq!(summary.moving_joints, 4);
        assert_eq!(summary.mobility, 1 + 1 + 3 + 2);
        assert_eq!(summary.joint_types["fixed"], 1);
        assert_eq!(summary.joint_types["revolute"], 1);
        assert_eq!(summary.joint_types["prismatic"], 1);
        assert_eq!(summary.joint_types["spherical"], 1);
        assert_eq!(summary.joint_types["cylindrical"], 1);
        let links = spec.derived_kinematic_links().unwrap();
        let dof = |id: &str| {
            links
                .iter()
                .find(|link| link.joint_id.as_deref() == Some(id))
                .map(|link| link.dof)
                .unwrap()
        };
        assert_eq!(dof("fixed-1"), 0);
        assert_eq!(dof("rev-1"), 1);
        assert_eq!(dof("pris-1"), 1);
        assert_eq!(dof("sph-1"), 3);
        assert_eq!(dof("cyl-1"), 2);
        assert_eq!(joint_type_dof("nope"), None);
    }

    #[test]
    fn bad_joint_type_and_indices_are_rejected() {
        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        spec.joints.push(joint("bad-type", "ball", "chain-a", 0, None, None));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("type must be one of")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        spec.joints.push(joint("bad-child-index", "revolute", "chain-a", 1, None, None));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("component_index 1 is out of range")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let root_id = spec.components[0].id.clone();
        spec.joints.push(joint("bad-parent-index", "fixed", "chain-a", 0, Some(&root_id), Some(99)));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("parent_index 99 is out of range")), "{errors:?}");
    }

    #[test]
    fn joint_self_parent_and_cross_subsystem_parent_are_rejected() {
        let mut spec = class_spec("bicycle");
        let root_id = spec.components[0].id.clone();
        spec.joints.push(joint("self-fixed", "fixed", &root_id, 0, Some(&root_id), Some(0)));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("must not parent instance") && error.contains("itself")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let other_subsystem = spec.components[1].id.clone();
        assert_eq!(spec.components[1].subsystem, "wheels");
        spec.joints.push(joint("cross", "fixed", "chain-a", 0, Some(&other_subsystem), Some(0)));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("different subsystem")), "{errors:?}");
    }

    #[test]
    fn duplicate_child_joint_is_rejected() {
        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        spec.joints.push(joint("first", "revolute", "chain-a", 0, None, None));
        spec.joints.push(joint("second", "revolute", "chain-a", 0, None, None));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("already has explicit joint")), "{errors:?}");
    }

    #[test]
    fn joint_axis_and_limit_rules_are_enforced() {
        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let mut bad_axis = joint("zero-axis", "revolute", "chain-a", 0, None, None);
        bad_axis.axis = Some([0.0, 0.0, 0.0]);
        spec.joints.push(bad_axis);
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("axis must be a non-zero finite 3-vector")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let mut missing_limits = joint("no-limits", "revolute", "chain-a", 0, None, None);
        missing_limits.lower_limit = None;
        missing_limits.upper_limit = None;
        spec.joints.push(missing_limits);
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("lower_limit and upper_limit are required")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let mut wide = joint("wide", "revolute", "chain-a", 0, None, None);
        wide.lower_limit = Some(-4.0);
        wide.upper_limit = Some(4.0);
        spec.joints.push(wide);
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("limits must be within [-2*pi, 2*pi]")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let mut fixed_limits = joint("fixed-limits", "fixed", "chain-a", 0, None, None);
        fixed_limits.upper_limit = Some(1.0);
        spec.joints.push(fixed_limits);
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("limits are not allowed for fixed")), "{errors:?}");

        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        let mut nan_axis = joint("nan-axis", "revolute", "chain-a", 0, None, None);
        nan_axis.axis = Some([f64::NAN, 1.0, 0.0]);
        spec.joints.push(nan_axis);
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("axis must be a non-zero finite 3-vector")), "{errors:?}");
    }

    #[test]
    fn moving_joint_on_root_requires_parent_id() {
        let mut spec = class_spec("bicycle");
        let root_id = spec.components[0].id.clone();
        spec.joints.push(joint("root-spin", "revolute", &root_id, 0, None, None));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("moving joint on root component")), "{errors:?}");
        // A fixed root link to ground is allowed.
        spec.joints.clear();
        spec.joints.push(joint("root-fixed", "fixed", &root_id, 0, None, None));
        spec.validate().unwrap();
        let summary = spec.kinematic_summary().unwrap();
        assert_eq!(summary.moving_joints, 0);
        assert_eq!(summary.mobility, 0);
    }

    #[test]
    fn kinematic_cycle_is_rejected() {
        let mut spec = class_spec("bicycle");
        frame_child(&mut spec, "chain-a", 1);
        frame_child(&mut spec, "chain-b", 1);
        spec.components.iter_mut().find(|c| c.id == "chain-b").unwrap().parent = Some("chain-a".into());
        // Override chain-a so it points at its own child chain-b: a cycle.
        spec.joints.push(joint("a-to-b", "fixed", "chain-a", 0, Some("chain-b"), Some(0)));
        let errors = spec.validate().unwrap_err();
        assert!(errors.iter().any(|error| error.contains("kinematic parent cycle detected")), "{errors:?}");
    }

    #[test]
    fn joints_are_optional_and_change_the_hash() {
        let mut spec = class_spec("bicycle");
        let without_joints = spec.assembly_hash().unwrap();
        let value = serde_json::to_value(&spec).unwrap();
        assert!(value.get("joints").is_none());
        frame_child(&mut spec, "chain-a", 1);
        spec.joints.push(joint("chain-a-spin", "revolute", "chain-a", 0, None, None));
        spec.validate().unwrap();
        assert_ne!(without_joints, spec.assembly_hash().unwrap());
        let round_trip: AssemblySpec = serde_json::from_value(serde_json::to_value(&spec).unwrap()).unwrap();
        assert_eq!(round_trip, spec);
    }
}
