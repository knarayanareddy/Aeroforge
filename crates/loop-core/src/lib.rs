//! Core contracts for the CAD/CAM/FEA loop engine (schema v1).
//!
//! Everything in this crate is deterministic. It does not run engines or touch
//! the network. The engine process orchestrates adapters and uses these types
//! for validation, hashing, manifests, and agent sessions.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::time::{SystemTime, UNIX_EPOCH};

pub const DESIGN_SPEC_SCHEMA: &str = "loop.design-spec.v1";
pub const ANALYSIS_SPEC_SCHEMA: &str = "loop.analysis-spec.v1";
pub const CONSTRAINTS_SCHEMA: &str = "loop.constraints.v1";
pub const ADAPTER_REQUEST_SCHEMA: &str = "loop.adapter-request.v1";
pub const ADAPTER_RESULT_SCHEMA: &str = "loop.adapter-result.v1";
pub const GEOMETRY_QA_SCHEMA: &str = "loop.geometry-qa.v1";
pub const FEA_RESULT_SCHEMA: &str = "loop.fea-result.v1";
pub const MANIFEST_SCHEMA: &str = "loop.manifest.v1";
pub const SESSION_SCHEMA: &str = "loop.session.v1";

pub const MATERIAL_STEEL_1018: &str = "steel_1018_nominal";
pub const MIN_WALL_M: f64 = 0.001;
const GEOM_EPS: f64 = 1e-12;

// ---------------------------------------------------------------------------
// Materials and part family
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

pub const STEEL_1018: Material = Material {
    id: MATERIAL_STEEL_1018,
    name: "Steel 1018 (nominal screening values, not design allowables)",
    elastic_modulus_pa: 205_000_000_000.0,
    poisson_ratio: 0.29,
    yield_strength_pa: 370_000_000.0,
    density_kg_m3: 7850.0,
};

pub fn material_by_id(id: &str) -> Option<Material> {
    match id {
        MATERIAL_STEEL_1018 => Some(STEEL_1018),
        _ => None,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PlateParameters {
    pub length_m: f64,
    pub width_m: f64,
    pub thickness_m: f64,
    pub corner_radius_m: f64,
    pub hole_diameter_m: f64,
    pub hole_inset_m: f64,
    pub hole_count: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DesignSpec {
    pub schema: String,
    pub family: String,
    pub material_id: String,
    pub parameters: PlateParameters,
}

impl DesignSpec {
    /// Validate the complete design contract. Returns every problem found.
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if self.schema != DESIGN_SPEC_SCHEMA {
            errors.push(format!(
                "schema must be {DESIGN_SPEC_SCHEMA}, got {}",
                self.schema
            ));
        }
        if self.family != "mounting_plate" {
            errors.push(format!(
                "family must be mounting_plate, got {}",
                self.family
            ));
        }
        if material_by_id(&self.material_id).is_none() {
            errors.push(format!(
                "material_id must be {MATERIAL_STEEL_1018}, got {}",
                self.material_id
            ));
        }

        let p = &self.parameters;
        for (name, value) in [
            ("length_m", p.length_m),
            ("width_m", p.width_m),
            ("thickness_m", p.thickness_m),
            ("corner_radius_m", p.corner_radius_m),
            ("hole_diameter_m", p.hole_diameter_m),
            ("hole_inset_m", p.hole_inset_m),
        ] {
            if !value.is_finite() {
                errors.push(format!("parameters.{name} must be finite"));
            }
        }
        if p.hole_count != 4 {
            errors.push(format!("parameters.hole_count must be 4, got {}", p.hole_count));
        }

        // Skip derived checks if any base value is not finite; comparisons with
        // NaN are meaningless and would only add noise.
        let finite = p.length_m.is_finite()
            && p.width_m.is_finite()
            && p.thickness_m.is_finite()
            && p.corner_radius_m.is_finite()
            && p.hole_diameter_m.is_finite()
            && p.hole_inset_m.is_finite();
        if !finite {
            return Err(errors);
        }

        let l = p.length_m;
        let w = p.width_m;
        let t = p.thickness_m;
        let r = p.corner_radius_m;
        let d = p.hole_diameter_m;
        let e = p.hole_inset_m;
        let min_lw = l.min(w);

        if !(l > 0.0) {
            errors.push("parameters.length_m must be greater than zero".into());
        }
        if !(w > 0.0) {
            errors.push("parameters.width_m must be greater than zero".into());
        }
        if !(t > 0.0) {
            errors.push("parameters.thickness_m must be greater than zero".into());
        }
        if !(d > 0.0) {
            errors.push("parameters.hole_diameter_m must be greater than zero".into());
        }
        if r < 0.0 {
            errors.push("parameters.corner_radius_m must be zero or greater".into());
        }
        if r > min_lw / 2.0 + GEOM_EPS {
            errors.push(format!(
                "parameters.corner_radius_m must be at most min(length, width)/2 = {}",
                min_lw / 2.0
            ));
        }
        if !(e > d / 2.0) {
            errors.push("parameters.hole_inset_m must be greater than hole_diameter_m/2".into());
        }
        if !(l - 2.0 * e > d) {
            errors.push("length_m - 2*hole_inset_m must be greater than hole_diameter_m".into());
        }
        if !(w - 2.0 * e > d) {
            errors.push("width_m - 2*hole_inset_m must be greater than hole_diameter_m".into());
        }
        if e - d / 2.0 + GEOM_EPS < MIN_WALL_M {
            errors.push(format!(
                "edge wall (hole_inset_m - hole_diameter_m/2) must be at least {MIN_WALL_M} m"
            ));
        }
        if l - 2.0 * e - d + GEOM_EPS < MIN_WALL_M {
            errors.push(format!(
                "wall between holes along X (length_m - 2*hole_inset_m - hole_diameter_m) must be at least {MIN_WALL_M} m"
            ));
        }
        if w - 2.0 * e - d + GEOM_EPS < MIN_WALL_M {
            errors.push(format!(
                "wall between holes along Y (width_m - 2*hole_inset_m - hole_diameter_m) must be at least {MIN_WALL_M} m"
            ));
        }
        if e - d / 2.0 - r + GEOM_EPS < MIN_WALL_M {
            errors.push(format!(
                "hole-to-fillet clearance (hole_inset_m - hole_diameter_m/2 - corner_radius_m) must be at least {MIN_WALL_M} m"
            ));
        }

        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    pub fn validated(&self) -> Result<Self, Vec<String>> {
        self.validate()?;
        Ok(self.clone())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoundsMm {
    pub x: [f64; 2],
    pub y: [f64; 2],
    pub z: [f64; 2],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExpectedGeometry {
    pub bounds_mm: BoundsMm,
    pub volume_m3: f64,
    pub mass_kg: f64,
    pub hole_count: u32,
    pub hole_diameter_m: f64,
    pub corner_radius_m: f64,
    pub hole_center_mm: Vec<[f64; 2]>,
}

impl ExpectedGeometry {
    pub fn bounds_m(&self) -> [[f64; 2]; 3] {
        [
            [self.bounds_mm.x[0] / 1000.0, self.bounds_mm.x[1] / 1000.0],
            [self.bounds_mm.y[0] / 1000.0, self.bounds_mm.y[1] / 1000.0],
            [self.bounds_mm.z[0] / 1000.0, self.bounds_mm.z[1] / 1000.0],
        ]
    }
}

/// Analytic rounded-rectangle plate minus four through holes.
pub fn expected_geometry(spec: &DesignSpec) -> Result<ExpectedGeometry, Vec<String>> {
    spec.validate()?;
    let material = material_by_id(&spec.material_id).expect("validated material");
    let p = &spec.parameters;
    let rounded_area = p.length_m * p.width_m - (4.0 - std::f64::consts::PI) * p.corner_radius_m.powi(2);
    let hole_area = 4.0 * std::f64::consts::PI * (p.hole_diameter_m / 2.0).powi(2);
    let volume_m3 = (rounded_area - hole_area) * p.thickness_m;
    let mass_kg = volume_m3 * material.density_kg_m3;
    let l = p.length_m * 1000.0;
    let w = p.width_m * 1000.0;
    let t = p.thickness_m * 1000.0;
    let e = p.hole_inset_m * 1000.0;
    Ok(ExpectedGeometry {
        bounds_mm: BoundsMm {
            x: [0.0, l],
            y: [0.0, w],
            z: [0.0, t],
        },
        volume_m3,
        mass_kg,
        hole_count: 4,
        hole_diameter_m: p.hole_diameter_m,
        corner_radius_m: p.corner_radius_m,
        hole_center_mm: vec![
            [e, e],
            [l - e, e],
            [l - e, w - e],
            [e, w - e],
        ],
    })
}

// ---------------------------------------------------------------------------
// Analysis and limits
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AnalysisSpec {
    pub schema: String,
    pub load_case: String,
    pub description: String,
    pub fixed_face: String,
    pub force_vector_n: [f64; 3],
    pub mesh_levels: Vec<String>,
}

impl AnalysisSpec {
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if self.schema != ANALYSIS_SPEC_SCHEMA {
            errors.push(format!(
                "analysis schema must be {ANALYSIS_SPEC_SCHEMA}, got {}",
                self.schema
            ));
        }
        if self.load_case != "tip_load" {
            errors.push(format!("load_case must be tip_load, got {}", self.load_case));
        }
        if self.fixed_face != "x_min" {
            errors.push(format!("fixed_face must be x_min, got {}", self.fixed_face));
        }
        if self.force_vector_n.iter().any(|v| !v.is_finite()) {
            errors.push("force_vector_n must contain finite numbers".into());
        } else {
            let [fx, fy, fz] = self.force_vector_n;
            if fx.abs() > 1e-12 || fy.abs() > 1e-12 {
                errors.push("force_vector_n must be vertical: x and y must be zero".into());
            }
            if !(fz < 0.0) {
                errors.push("force_vector_n z component must be negative (downward)".into());
            }
            if fz.abs() > 1e8 {
                errors.push("force_vector_n magnitude must not exceed 1e8 N".into());
            }
        }
        if self.mesh_levels.len() != 2
            || !self.mesh_levels.iter().any(|m| m == "coarse")
            || !self.mesh_levels.iter().any(|m| m == "fine")
        {
            errors.push("mesh_levels must contain exactly coarse and fine".into());
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    pub fn validated(&self) -> Result<Self, Vec<String>> {
        self.validate()?;
        Ok(self.clone())
    }

    pub fn force_n(&self) -> f64 {
        let [fx, fy, fz] = self.force_vector_n;
        (fx * fx + fy * fy + fz * fz).sqrt()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Constraints {
    pub schema: String,
    pub min_safety_factor: f64,
    pub max_deflection_m: f64,
    pub max_mass_kg: Option<f64>,
    pub max_mesh_change_pct: f64,
    pub max_iterations: u32,
}

impl Constraints {
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if self.schema != CONSTRAINTS_SCHEMA {
            errors.push(format!(
                "constraints schema must be {CONSTRAINTS_SCHEMA}, got {}",
                self.schema
            ));
        }
        if !self.min_safety_factor.is_finite() || self.min_safety_factor <= 0.0 {
            errors.push("min_safety_factor must be a finite number greater than zero".into());
        }
        if !self.max_deflection_m.is_finite() || self.max_deflection_m <= 0.0 {
            errors.push("max_deflection_m must be a finite number greater than zero".into());
        }
        if let Some(mass) = self.max_mass_kg {
            if !mass.is_finite() || mass <= 0.0 {
                errors.push("max_mass_kg must be null or a finite number greater than zero".into());
            }
        }
        if !self.max_mesh_change_pct.is_finite()
            || self.max_mesh_change_pct <= 0.0
            || self.max_mesh_change_pct > 100.0
        {
            errors.push("max_mesh_change_pct must be greater than zero and at most 100".into());
        }
        if self.max_iterations == 0 || self.max_iterations > 1000 {
            errors.push("max_iterations must be between 1 and 1000".into());
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    pub fn validated(&self) -> Result<Self, Vec<String>> {
        self.validate()?;
        Ok(self.clone())
    }
}

// ---------------------------------------------------------------------------
// Adapter protocol
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AdapterInput {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub design_spec: Option<DesignSpec>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub analysis_spec: Option<AnalysisSpec>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub constraints: Option<Constraints>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh_level: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drawing_spec: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub assembly_spec: Option<Value>,
    /// Optional plain file name of a copied STEP input in the job directory.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_step: Option<String>,
}

impl Default for AdapterInput {
    fn default() -> Self {
        Self {
            design_spec: None,
            analysis_spec: None,
            constraints: None,
            mesh_level: None,
            drawing_spec: None,
            assembly_spec: None,
            source_step: None,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AdapterRequest {
    pub schema: String,
    pub request_id: String,
    pub adapter: String,
    pub input: AdapterInput,
}

impl AdapterRequest {
    pub fn new(request_id: impl Into<String>, adapter: impl Into<String>, input: AdapterInput) -> Self {
        Self {
            schema: ADAPTER_REQUEST_SCHEMA.to_string(),
            request_id: request_id.into(),
            adapter: adapter.into(),
            input,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum AdapterStatus {
    Passed,
    Failed,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EngineInfo {
    pub name: String,
    pub version: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ArtifactDescriptor {
    pub path: String,
    pub media_type: String,
    pub bytes: u64,
    pub sha256: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct AdapterError {
    pub code: String,
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AdapterResult {
    pub schema: String,
    pub request_id: String,
    pub adapter: String,
    pub status: AdapterStatus,
    pub engine: EngineInfo,
    pub summary: Value,
    pub artifacts: Vec<ArtifactDescriptor>,
    pub error: Option<AdapterError>,
}

impl AdapterResult {
    /// Check envelope identity only. Artifact byte and hash checks belong to the
    /// engine, which owns the job directory.
    pub fn validate_envelope(&self, request_id: &str, adapter: &str) -> Result<(), String> {
        if self.schema != ADAPTER_RESULT_SCHEMA {
            return Err(format!(
                "result schema must be {ADAPTER_RESULT_SCHEMA}, got {}",
                self.schema
            ));
        }
        if self.request_id != request_id {
            return Err(format!(
                "result request_id mismatch: expected {request_id}, got {}",
                self.request_id
            ));
        }
        if self.adapter != adapter {
            return Err(format!(
                "result adapter mismatch: expected {adapter}, got {}",
                self.adapter
            ));
        }
        if self.engine.name.trim().is_empty() || self.engine.version.trim().is_empty() {
            return Err("result engine name and version must be non-empty".into());
        }
        match self.status {
            AdapterStatus::Passed => {
                if self.error.is_some() {
                    return Err("passed result must not contain an error object".into());
                }
            }
            AdapterStatus::Failed => {
                if self.error.is_none() {
                    return Err("failed result must contain an error object".into());
                }
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Adapter domain outputs
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GeometryMeasured {
    pub bounds_mm: BoundsMm,
    pub volume_m3: f64,
    pub mass_kg: f64,
    #[serde(default)]
    pub surface_area_m2: f64,
    pub hole_count: u32,
    #[serde(default)]
    pub hole_diameters_m: Vec<f64>,
    #[serde(default)]
    pub hole_centers_mm: Vec<Vec<f64>>,
    #[serde(default)]
    pub corner_fillet_count: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GeometryQa {
    pub schema: String,
    pub passed: bool,
    #[serde(default)]
    pub checks: BTreeMap<String, bool>,
    pub measured: GeometryMeasured,
    #[serde(default)]
    pub errors: Vec<String>,
}

impl GeometryQa {
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if self.schema != GEOMETRY_QA_SCHEMA {
            errors.push(format!(
                "geometry QA schema must be {GEOMETRY_QA_SCHEMA}, got {}",
                self.schema
            ));
        }
        if !self.measured.volume_m3.is_finite() || self.measured.volume_m3 <= 0.0 {
            errors.push("measured.volume_m3 must be finite and greater than zero".into());
        }
        if !self.measured.mass_kg.is_finite() || self.measured.mass_kg <= 0.0 {
            errors.push("measured.mass_kg must be finite and greater than zero".into());
        }
        for (axis, pair) in [
            ("x", self.measured.bounds_mm.x),
            ("y", self.measured.bounds_mm.y),
            ("z", self.measured.bounds_mm.z),
        ] {
            if pair.iter().any(|v| !v.is_finite()) || pair[0] > pair[1] {
                errors.push(format!("measured.bounds_mm.{axis} must be finite and ordered"));
            }
        }
        if self.passed && self.checks.values().any(|passed| !passed) {
            errors.push("geometry QA says passed=true while a check is false".into());
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaMeshInfo {
    pub nodes: u64,
    pub elements: u64,
    pub element_type: String,
    pub target_size_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaResult {
    pub schema: String,
    pub solver: String,
    pub solver_version: String,
    pub mesh_level: String,
    pub status: String,
    pub converged: bool,
    pub max_von_mises_pa: f64,
    pub max_deflection_m: f64,
    pub safety_factor: f64,
    pub applied_force_n: f64,
    pub reaction_force_n: f64,
    pub reaction_balance_error_pct: f64,
    pub mesh: FeaMeshInfo,
    #[serde(default)]
    pub warnings: Vec<String>,
}

impl FeaResult {
    pub fn validate(&self, expected_mesh_level: &str) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if self.schema != FEA_RESULT_SCHEMA {
            errors.push(format!(
                "FEA schema must be {FEA_RESULT_SCHEMA}, got {}",
                self.schema
            ));
        }
        if self.mesh_level != expected_mesh_level {
            errors.push(format!(
                "FEA mesh_level mismatch: expected {expected_mesh_level}, got {}",
                self.mesh_level
            ));
        }
        if self.status != "solved" {
            errors.push(format!("FEA status must be solved, got {}", self.status));
        }
        if !self.converged {
            errors.push("FEA result is not converged".into());
        }
        for (name, value) in [
            ("max_von_mises_pa", self.max_von_mises_pa),
            ("max_deflection_m", self.max_deflection_m),
            ("safety_factor", self.safety_factor),
            ("applied_force_n", self.applied_force_n),
            ("reaction_force_n", self.reaction_force_n),
            ("reaction_balance_error_pct", self.reaction_balance_error_pct),
            ("mesh.target_size_mm", self.mesh.target_size_mm),
        ] {
            if !value.is_finite() {
                errors.push(format!("{name} must be finite"));
            }
        }
        if self.max_von_mises_pa <= 0.0 {
            errors.push("max_von_mises_pa must be greater than zero".into());
        }
        if self.max_deflection_m < 0.0 {
            errors.push("max_deflection_m must not be negative".into());
        }
        if self.applied_force_n <= 0.0 {
            errors.push("applied_force_n must be greater than zero".into());
        }
        if self.reaction_balance_error_pct < 0.0 {
            errors.push("reaction_balance_error_pct must not be negative".into());
        }
        if self.mesh.nodes == 0 || self.mesh.elements == 0 {
            errors.push("mesh nodes and elements must be greater than zero".into());
        }
        if self.mesh.element_type.trim().is_empty() {
            errors.push("mesh.element_type must be non-empty".into());
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }
}

// ---------------------------------------------------------------------------
// Manifest and evaluation
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum StageStatus {
    Passed,
    Failed,
    Skipped,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum OverallStatus {
    Passed,
    Failed,
    Incomplete,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CheckResult {
    pub name: String,
    pub passed: bool,
    pub detail: String,
}

impl CheckResult {
    pub fn new(name: impl Into<String>, passed: bool, detail: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            passed,
            detail: detail.into(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StageResult {
    pub name: String,
    pub status: StageStatus,
    pub checks: Vec<CheckResult>,
    pub details: Value,
    pub engine: Option<EngineInfo>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ManifestArtifact {
    pub path: String,
    pub media_type: String,
    pub bytes: u64,
    pub sha256: String,
    pub stage: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshConvergence {
    pub threshold_pct: f64,
    pub deflection_change_pct: f64,
    pub stress_change_pct: f64,
    pub passed: bool,
    pub coarse_max_deflection_m: f64,
    pub fine_max_deflection_m: f64,
    pub coarse_max_von_mises_pa: f64,
    pub fine_max_von_mises_pa: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct EvaluationMetrics {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_von_mises_pa: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_deflection_coarse_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_deflection_fine_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub safety_factor: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reaction_force_n: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reaction_balance_error_pct: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh_change_deflection_pct: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mesh_change_stress_pct: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cam_passed: Option<bool>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Manifest {
    pub schema: String,
    pub run_id: String,
    pub created_at: String,
    pub input_hash: String,
    pub overall_status: OverallStatus,
    pub passed: bool,
    pub design: DesignSpec,
    pub analysis: AnalysisSpec,
    pub constraints: Constraints,
    pub stages: Vec<StageResult>,
    pub artifacts: Vec<ManifestArtifact>,
    pub engines: Vec<EngineInfo>,
    pub mesh_convergence: Option<MeshConvergence>,
    pub constraint_checks: Vec<CheckResult>,
    pub metrics: EvaluationMetrics,
    pub violations: Vec<String>,
    pub skipped_stages: Vec<String>,
    pub notes: Vec<String>,
}

/// Percent change from coarse to fine, using the formula in CONTRACTS.md.
pub fn mesh_change_pct(coarse: f64, fine: f64) -> f64 {
    (fine - coarse).abs() / fine.abs().max(1e-12) * 100.0
}

// ---------------------------------------------------------------------------
// Sessions for agent loops
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum SessionStatus {
    Open,
    Passed,
    Exhausted,
    Finalized,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SessionAttempt {
    pub attempt: u32,
    pub design_hash: String,
    pub design: DesignSpec,
    pub passed: bool,
    pub status: OverallStatus,
    pub violations: Vec<String>,
    pub metrics: EvaluationMetrics,
    pub run_id: String,
    pub manifest_path: String,
    pub evaluated_at: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Session {
    pub schema: String,
    pub session_id: String,
    pub created_at: String,
    pub updated_at: String,
    pub status: SessionStatus,
    pub analysis: AnalysisSpec,
    pub constraints: Constraints,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drawing_spec: Option<Value>,
    pub max_iterations: u32,
    pub remaining_attempts: u32,
    pub history: Vec<SessionAttempt>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_design: Option<DesignSpec>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_manifest_path: Option<String>,
}

impl Session {
    pub fn new(
        session_id: impl Into<String>,
        analysis: AnalysisSpec,
        constraints: Constraints,
        drawing_spec: Option<Value>,
    ) -> Self {
        let now = now_rfc3339();
        let max_iterations = constraints.max_iterations;
        Self {
            schema: SESSION_SCHEMA.to_string(),
            session_id: session_id.into(),
            created_at: now.clone(),
            updated_at: now,
            status: SessionStatus::Open,
            analysis,
            constraints,
            drawing_spec,
            max_iterations,
            remaining_attempts: max_iterations,
            history: Vec::new(),
            best_design: None,
            best_manifest_path: None,
        }
    }
}

// ---------------------------------------------------------------------------
// Hashing, canonical JSON, timestamps
// ---------------------------------------------------------------------------

pub fn hex_encode(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        out.push(HEX[(byte >> 4) as usize] as char);
        out.push(HEX[(byte & 0x0f) as usize] as char);
    }
    out
}

pub fn sha256_hex(bytes: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    hex_encode(&hasher.finalize())
}

/// Deterministic compact JSON. Serde JSON maps are ordered (BTreeMap by
/// default), so equal values produce equal strings without a custom sorter.
pub fn canonical_json<T: Serialize>(value: &T) -> Result<String, String> {
    serde_json::to_string(value).map_err(|err| format!("canonical JSON failed: {err}"))
}

pub fn hash_value<T: Serialize>(value: &T) -> Result<String, String> {
    Ok(sha256_hex(canonical_json(value)?.as_bytes()))
}

pub fn design_hash(spec: &DesignSpec) -> Result<String, String> {
    hash_value(spec)
}

#[derive(Serialize)]
struct InputHash<'a> {
    design: &'a DesignSpec,
    analysis: &'a AnalysisSpec,
    constraints: &'a Constraints,
    drawing_spec: &'a Option<Value>,
}

pub fn input_hash(
    design: &DesignSpec,
    analysis: &AnalysisSpec,
    constraints: &Constraints,
    drawing_spec: &Option<Value>,
) -> Result<String, String> {
    hash_value(&InputHash {
        design,
        analysis,
        constraints,
        drawing_spec,
    })
}

pub fn now_rfc3339() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let days = secs.div_euclid(86_400);
    let sod = secs.rem_euclid(86_400);
    let (year, month, day) = civil_from_days(days);
    format!(
        "{year:04}-{month:02}-{day:02}T{:02}:{:02}:{:02}Z",
        sod / 3600,
        (sod % 3600) / 60,
        sod % 60
    )
}

fn civil_from_days(z: i64) -> (i64, u32, u32) {
    // Howard Hinnant's civil-from-days algorithm.
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (y + if m <= 2 { 1 } else { 0 }, m as u32, d as u32)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn good_design() -> DesignSpec {
        DesignSpec {
            schema: DESIGN_SPEC_SCHEMA.into(),
            family: "mounting_plate".into(),
            material_id: MATERIAL_STEEL_1018.into(),
            parameters: PlateParameters {
                length_m: 0.12,
                width_m: 0.08,
                thickness_m: 0.006,
                corner_radius_m: 0.004,
                hole_diameter_m: 0.008,
                hole_inset_m: 0.012,
                hole_count: 4,
            },
        }
    }

    fn good_analysis() -> AnalysisSpec {
        AnalysisSpec {
            schema: ANALYSIS_SPEC_SCHEMA.into(),
            load_case: "tip_load".into(),
            description: "Clamp x=0. Load the far end.".into(),
            fixed_face: "x_min".into(),
            force_vector_n: [0.0, 0.0, -500.0],
            mesh_levels: vec!["coarse".into(), "fine".into()],
        }
    }

    fn good_constraints() -> Constraints {
        Constraints {
            schema: CONSTRAINTS_SCHEMA.into(),
            min_safety_factor: 2.0,
            max_deflection_m: 0.001,
            max_mass_kg: None,
            max_mesh_change_pct: 5.0,
            max_iterations: 6,
        }
    }

    #[test]
    fn valid_design_and_gate0_plate_volume() {
        let spec = good_design();
        spec.validate().unwrap();
        let geom = expected_geometry(&spec).unwrap();
        // Gate 0 plate-01: 56,311.221 mm^3.
        assert!((geom.volume_m3 * 1e9 - 56_311.221).abs() < 0.01, "{}", geom.volume_m3 * 1e9);
        assert!((geom.mass_kg - geom.volume_m3 * 7850.0).abs() < 1e-12);
        assert_eq!(geom.bounds_mm.x, [0.0, 120.0]);
        assert_eq!(geom.bounds_mm.z, [0.0, 6.0]);
        assert_eq!(geom.hole_center_mm[2], [108.0, 68.0]);
    }

    #[test]
    fn rejects_unknown_fields_and_bad_schema() {
        let mut value = serde_json::to_value(good_design()).unwrap();
        value["parameters"]["extra"] = serde_json::json!(1);
        assert!(serde_json::from_value::<DesignSpec>(value).is_err());

        let mut spec = good_design();
        spec.schema = "loop.design-spec.v2".into();
        assert!(spec.validate().is_err());

        let mut analysis = good_analysis();
        analysis.force_vector_n = [1.0, 0.0, -500.0];
        assert!(analysis.validate().is_err());
    }

    #[test]
    fn rejects_non_finite_and_bad_geometry() {
        let mut spec = good_design();
        spec.parameters.thickness_m = f64::NAN;
        assert!(spec.validate().unwrap_err().iter().any(|e| e.contains("finite")));

        let mut spec = good_design();
        spec.parameters.hole_inset_m = 0.004;
        assert!(spec.validate().is_err());

        let mut spec = good_design();
        spec.parameters.corner_radius_m = 0.03;
        assert!(spec.validate().is_err());

        let mut spec = good_design();
        spec.parameters.hole_count = 6;
        assert!(spec.validate().is_err());

        let mut spec = good_design();
        spec.material_id = "aluminum".into();
        assert!(spec.validate().is_err());
    }

    #[test]
    fn constraints_validation_allows_null_mass_and_checks_bounds() {
        good_constraints().validate().unwrap();
        let mut c = good_constraints();
        c.max_mass_kg = Some(0.5);
        c.validate().unwrap();
        c.max_iterations = 0;
        assert!(c.validate().is_err());
        c = good_constraints();
        c.max_mesh_change_pct = 101.0;
        assert!(c.validate().is_err());
    }

    #[test]
    fn hashing_is_deterministic_and_sensitive() {
        let spec = good_design();
        let a = design_hash(&spec).unwrap();
        let b = design_hash(&spec).unwrap();
        assert_eq!(a, b);
        assert_eq!(a.len(), 64);
        let mut other = spec.clone();
        other.parameters.thickness_m += 1e-6;
        assert_ne!(a, design_hash(&other).unwrap());
    }

    #[test]
    fn adapter_result_envelope_checks_identity_and_error_rules() {
        let result = AdapterResult {
            schema: ADAPTER_RESULT_SCHEMA.into(),
            request_id: "r1".into(),
            adapter: "cad_build".into(),
            status: AdapterStatus::Passed,
            engine: EngineInfo { name: "fake".into(), version: "1".into() },
            summary: serde_json::json!({}),
            artifacts: vec![],
            error: None,
        };
        result.validate_envelope("r1", "cad_build").unwrap();
        assert!(result.validate_envelope("r2", "cad_build").is_err());
        let mut bad = result.clone();
        bad.adapter = "cad_check".into();
        assert!(bad.validate_envelope("r1", "cad_build").is_err());
        let mut bad = result;
        bad.error = Some(AdapterError { code: "x".into(), message: "y".into() });
        assert!(bad.validate_envelope("r1", "cad_build").is_err());
    }

    #[test]
    fn mesh_change_uses_fine_value_as_denominator() {
        assert!((mesh_change_pct(0.95, 1.0) - 5.0).abs() < 1e-12);
        assert!((mesh_change_pct(1.05, 1.0) - 5.0).abs() < 1e-12);
        assert_eq!(mesh_change_pct(0.0, 0.0), 0.0);
    }

    #[test]
    fn geometry_qa_and_fea_result_validation() {
        let qa = GeometryQa {
            schema: GEOMETRY_QA_SCHEMA.into(),
            passed: true,
            checks: BTreeMap::from([("valid_solid".into(), true)]),
            measured: GeometryMeasured {
                bounds_mm: BoundsMm { x: [0.0, 1.0], y: [0.0, 1.0], z: [0.0, 1.0] },
                volume_m3: 1e-6,
                mass_kg: 0.01,
                surface_area_m2: 1e-4,
                hole_count: 4,
                hole_diameters_m: vec![],
                hole_centers_mm: vec![],
                corner_fillet_count: 4,
            },
            errors: vec![],
        };
        qa.validate().unwrap();

        let fea = FeaResult {
            schema: FEA_RESULT_SCHEMA.into(),
            solver: "calculix".into(),
            solver_version: "2.24".into(),
            mesh_level: "coarse".into(),
            status: "solved".into(),
            converged: true,
            max_von_mises_pa: 100e6,
            max_deflection_m: 5e-4,
            safety_factor: 3.7,
            applied_force_n: 500.0,
            reaction_force_n: 500.0,
            reaction_balance_error_pct: 0.0,
            mesh: FeaMeshInfo { nodes: 10, elements: 20, element_type: "C3D10".into(), target_size_mm: 5.0 },
            warnings: vec![],
        };
        fea.validate("coarse").unwrap();
        assert!(fea.validate("fine").is_err());
    }

    #[test]
    fn timestamp_format_is_utc_rfc3339() {
        let now = now_rfc3339();
        assert_eq!(now.len(), 20);
        assert!(now.ends_with('Z'));
        assert_eq!(&now[4..5], "-");
        assert_eq!(&now[10..11], "T");
    }
}
