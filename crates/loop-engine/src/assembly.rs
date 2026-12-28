//! Multi-part assembly evaluation: build -> independent QA -> mass properties
//! and hierarchy -> general-arrangement drawing -> manifest.
//!
//! This module is separate from the single-part plate pipeline. It calls the
//! assembly adapters through the same strict process runner, then adds
//! deterministic control-layer checks that do not trust adapter pass flags.

use crate::adapters::{run_adapter, AdapterOutcome, EngineConfig};
use loop_assembly::AssemblySpec;
use loop_core::{
    now_rfc3339, AdapterInput, AdapterRequest, AdapterStatus, CheckResult, EngineInfo,
    ManifestArtifact, OverallStatus, StageResult, StageStatus,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use thiserror::Error;
use uuid::Uuid;

use crate::orchestrator::EngineError;

pub const ASSEMBLY_MANIFEST_SCHEMA: &str = "loop.assembly-manifest.v1";
pub const ASSEMBLY_QA_SCHEMA: &str = "loop.assembly-qa.v1";
pub const ASSEMBLY_INTEGRITY_SCHEMA: &str = "loop.assembly-integrity.v1";
pub const ASSEMBLY_DRAWING_SCHEMA: &str = "loop.assembly-drawing.v1";
const VOLUME_REL_TOL: f64 = 0.005;
const MASS_REL_TOL: f64 = 0.005;
const COG_TOL_M: f64 = 1e-6;
const SCALE_MIN: f64 = 0.98;
const SCALE_MAX: f64 = 1.002;
const REQUIRED_INTEGRITY_CHECKS: [&str; 5] = [
    "mapped_solids",
    "mass_match",
    "cog_inside_envelope",
    "inertia_positive",
    "hierarchy_valid",
];
const REQUIRED_DRAWING_VIEWS: [&str; 3] = ["top", "side", "front"];
const REQUIRED_DRAWING_ARTIFACTS: [&str; 3] = [
    "assembly_drawing.svg",
    "assembly_drawing.pdf",
    "assembly_drawing.json",
];
const REQUIRED_QA_CHECKS: [&str; 9] = [
    "valid_solids",
    "solid_count_match",
    "bounds_within_envelope",
    "scale_match",
    "volume_match",
    "mass_budget",
    "materials_resolved",
    "subsystems_present",
    "instance_budget",
];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExtentMetrics {
    pub length: f64,
    pub width: f64,
    pub height: f64,
}

impl ExtentMetrics {
    fn from_envelope(envelope: &loop_assembly::Envelope) -> Self {
        Self {
            length: envelope.length,
            width: envelope.width,
            height: envelope.height,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct HierarchyMetrics {
    pub roots: Vec<String>,
    pub parent_links: usize,
    pub max_depth: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblyMetrics {
    pub component_types: usize,
    pub instance_count: u64,
    pub volume_m3: f64,
    pub mass_kg: f64,
    pub mass_budget_kg: f64,
    pub extents_m: ExtentMetrics,
    pub envelope_m: ExtentMetrics,
    pub scale_ratio: ExtentMetrics,
    pub subsystems: Vec<String>,
    pub subsystem_counts: BTreeMap<String, u32>,
    pub materials: Vec<String>,
    pub material_mass_kg: BTreeMap<String, f64>,
    pub center_of_mass_m: Option<[f64; 3]>,
    pub inertia_kg_m2: Option<[[f64; 3]; 3]>,
    pub principal_moments_kg_m2: Option<[f64; 3]>,
    pub hierarchy: HierarchyMetrics,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblyManifest {
    pub schema: String,
    pub run_id: String,
    pub created_at: String,
    pub input_hash: String,
    pub overall_status: OverallStatus,
    pub passed: bool,
    pub assembly_id: String,
    pub vehicle_class: String,
    pub stages: Vec<StageResult>,
    pub artifacts: Vec<ManifestArtifact>,
    pub engines: Vec<EngineInfo>,
    pub qa: Value,
    pub integrity: Value,
    pub drawing: Value,
    pub metrics: AssemblyMetrics,
    pub violations: Vec<String>,
    pub skipped_stages: Vec<String>,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct AssemblyOutcome {
    pub manifest: AssemblyManifest,
    pub manifest_path: PathBuf,
}

impl AssemblyOutcome {
    pub fn summary(&self) -> Value {
        let stages: Vec<Value> = self
            .manifest
            .stages
            .iter()
            .map(|stage| {
                json!({
                    "name": stage.name,
                    "status": stage.status,
                    "checks": stage.checks,
                    "engine": stage.engine,
                })
            })
            .collect();
        json!({
            "schema": "loop.assembly-evaluation-summary.v1",
            "run_id": self.manifest.run_id,
            "assembly_id": self.manifest.assembly_id,
            "vehicle_class": self.manifest.vehicle_class,
            "status": self.manifest.overall_status,
            "passed": self.manifest.passed,
            "manifest_path": self.manifest_path,
            "stages": stages,
            "metrics": self.manifest.metrics,
            "violations": self.manifest.violations,
            "skipped_stages": self.manifest.skipped_stages,
            "notes": self.manifest.notes,
        })
    }
}

#[derive(Debug, Error)]
enum AssemblyContractError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

impl From<AssemblyContractError> for EngineError {
    fn from(err: AssemblyContractError) -> Self {
        match err {
            AssemblyContractError::Io(io) => EngineError::Io(io),
            AssemblyContractError::Json(json) => EngineError::Json(json),
        }
    }
}

fn controller_error(message: impl Into<String>) -> EngineError {
    EngineError::Contract(message.into())
}

fn declared_names(outcome: &AdapterOutcome) -> BTreeSet<String> {
    outcome
        .result
        .artifacts
        .iter()
        .map(|artifact| artifact.path.clone())
        .collect()
}

fn record_engine(engines: &mut Vec<EngineInfo>, engine: &EngineInfo) {
    if !engines.iter().any(|existing| existing == engine) {
        engines.push(engine.clone());
    }
}

fn outcome_artifacts(outcome: &AdapterOutcome) -> Vec<ManifestArtifact> {
    outcome
        .artifacts
        .iter()
        .map(|artifact| ManifestArtifact {
            path: artifact.rel_path.clone(),
            media_type: artifact.media_type.clone(),
            bytes: artifact.bytes,
            sha256: artifact.sha256.clone(),
            stage: artifact.stage.clone(),
        })
        .collect()
}

fn adapter_stage_result(name: &str, outcome: &AdapterOutcome) -> StageResult {
    let passed = outcome.result.status == AdapterStatus::Passed;
    let detail = if passed {
        "adapter returned status=passed".to_string()
    } else {
        outcome
            .result
            .error
            .as_ref()
            .map(|err| format!("{}: {}", err.code, err.message))
            .unwrap_or_else(|| "adapter returned status=failed".to_string())
    };
    StageResult {
        name: name.to_string(),
        status: if passed {
            StageStatus::Passed
        } else {
            StageStatus::Failed
        },
        checks: vec![CheckResult::new("adapter_passed", passed, detail)],
        details: json!({
            "summary": outcome.result.summary,
            "error": outcome.result.error,
        }),
        engine: Some(outcome.result.engine.clone()),
    }
}

fn blocked_stage(name: &str, prerequisite: &str) -> StageResult {
    StageResult {
        name: name.to_string(),
        status: StageStatus::Failed,
        checks: vec![CheckResult::new(
            "prerequisite",
            false,
            format!("not run because {prerequisite} did not pass"),
        )],
        details: json!({ "blocked_by": prerequisite }),
        engine: None,
    }
}

fn number_field(value: &Value, pointer: &str, context: &str) -> Result<f64, EngineError> {
    value
        .pointer(pointer)
        .and_then(Value::as_f64)
        .filter(|number| number.is_finite())
        .ok_or_else(|| controller_error(format!("{context}: {pointer} must be a finite number")))
}

fn extent_from_qa(extents: &Value, context: &str) -> Result<ExtentMetrics, EngineError> {
    Ok(ExtentMetrics {
        length: number_field(extents, "/length", context)?,
        width: number_field(extents, "/width", context)?,
        height: number_field(extents, "/height", context)?,
    })
}

fn scale_ratio(extents: &ExtentMetrics, envelope: &loop_assembly::Envelope) -> ExtentMetrics {
    ExtentMetrics {
        length: extents.length / envelope.length,
        width: extents.width / envelope.width,
        height: extents.height / envelope.height,
    }
}

fn ratio_in_range(value: f64) -> bool {
    value.is_finite() && value >= SCALE_MIN && value <= SCALE_MAX
}

fn write_json_atomic<T: Serialize>(path: &Path, value: &T) -> Result<(), EngineError> {
    let bytes = format!("{}\n", serde_json::to_string_pretty(value)?);
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, bytes)?;
    fs::rename(&tmp, path)?;
    Ok(())
}

/// Run build -> independent QA -> integrity -> drawing -> manifest for one AssemblySpec.
pub fn run_assembly_evaluation(
    config: &EngineConfig,
    spec: &AssemblySpec,
    out_dir: &Path,
    drawing_spec: Option<Value>,
) -> Result<AssemblyOutcome, EngineError> {
    spec.validate()
        .map_err(|errors| EngineError::Input(format!("assembly_spec: {}", errors.join("; "))))?;
    let expected_volume = spec
        .expected_volume_m3()
        .map_err(|errors| EngineError::Input(errors.join("; ")))?;
    let expected_mass = spec
        .expected_mass_kg()
        .map_err(|errors| EngineError::Input(errors.join("; ")))?;
    let material_mass = spec
        .mass_by_material()
        .map_err(|errors| EngineError::Input(errors.join("; ")))?;
    let instance_count = spec.expanded_instance_count() as u64;
    let component_types = spec.component_type_count();
    let subsystem_counts = spec.subsystem_counts();
    let subsystems: Vec<String> = subsystem_counts.keys().cloned().collect();
    let materials: Vec<String> = material_mass.keys().cloned().collect();
    let envelope = ExtentMetrics::from_envelope(&spec.envelope_m);
    let input_hash = spec
        .assembly_hash()
        .map_err(|err| controller_error(format!("cannot hash assembly spec: {err}")))?;
    let spec_value = serde_json::to_value(spec)?;

    fs::create_dir_all(out_dir)?;
    let run_dir = fs::canonicalize(out_dir)?;
    let run_id = Uuid::new_v4().to_string();
    let created_at = now_rfc3339();

    let mut stages: Vec<StageResult> = Vec::new();
    let mut artifacts: Vec<ManifestArtifact> = Vec::new();
    let mut engines: Vec<EngineInfo> = Vec::new();
    let mut qa_value = Value::Null;
    let mut integrity_value = Value::Null;
    let mut drawing_value = Value::Null;
    let mut check_passed = false;
    let mut center_of_mass_m: Option<[f64; 3]> = None;
    let mut inertia_kg_m2: Option<[[f64; 3]; 3]> = None;
    let mut principal_moments_kg_m2: Option<[f64; 3]> = None;
    let hierarchy = HierarchyMetrics {
        roots: spec.roots(),
        parent_links: spec.parent_links(),
        max_depth: spec.max_depth(),
    };
    let mut measured_extents = ExtentMetrics {
        length: 0.0,
        width: 0.0,
        height: 0.0,
    };
    let mut measured_volume = expected_volume;

    // 1. CAD assembly build.
    let build_request = AdapterRequest::new(
        Uuid::new_v4().to_string(),
        "assembly_build",
        AdapterInput {
            assembly_spec: Some(spec_value.clone()),
            ..Default::default()
        },
    );
    let build = run_adapter(
        config,
        &run_dir,
        "assembly_build",
        "assembly_build",
        &build_request,
        &[],
        config.assembly_timeout,
    )?;
    let build_passed = build.result.status == AdapterStatus::Passed;
    let build_engine = Some(build.result.engine.clone());
    let build_declared = declared_names(&build);
    if build_passed {
        let missing: Vec<&str> = ["assembly.step", "assembly-meta.json", "bill-of-materials.json"]
            .iter()
            .copied()
            .filter(|name| !build_declared.contains(*name))
            .collect();
        if !missing.is_empty() {
            return Err(controller_error(format!(
                "assembly_build returned passed but did not declare required artifacts: {}",
                missing.join(", ")
            )));
        }
    }
    stages.push(adapter_stage_result("assembly_build", &build));
    artifacts.extend(outcome_artifacts(&build));
    if let Some(engine) = &build_engine {
        record_engine(&mut engines, engine);
    }

    // 2. Independent assembly QA.
    if !build_passed {
        stages.push(blocked_stage("assembly_check", "assembly_build"));
    } else {
        let model_step = build.job_dir.join("assembly.step");
        let check_request = AdapterRequest::new(
            Uuid::new_v4().to_string(),
            "assembly_check",
            AdapterInput {
                assembly_spec: Some(spec_value.clone()),
                ..Default::default()
            },
        );
        let check = run_adapter(
            config,
            &run_dir,
            "assembly_check",
            "assembly_check",
            &check_request,
            &[("assembly.step", &model_step)],
            config.assembly_timeout,
        )?;
        let check_engine = Some(check.result.engine.clone());
        artifacts.extend(outcome_artifacts(&check));
        if let Some(engine) = &check_engine {
            record_engine(&mut engines, engine);
        }
        let check_declared = declared_names(&check);
        if check.result.status == AdapterStatus::Passed
            && !check_declared.contains("assembly-qa.json")
        {
            return Err(controller_error(
                "assembly_check returned passed but did not declare assembly-qa.json",
            ));
        }

        let qa_path = check.job_dir.join("assembly-qa.json");
        if qa_path.is_file() {
            let text = fs::read_to_string(&qa_path).map_err(|err| {
                controller_error(format!("assembly-qa.json is unreadable: {err}"))
            })?;
            qa_value = serde_json::from_str(&text).map_err(|err| {
                controller_error(format!("assembly-qa.json is malformed: {err}"))
            })?;
        }

        let qa_valid = if qa_value.is_object() {
            validate_qa_shape(&qa_value)?
        } else {
            false
        };

        let qa_passed = qa_valid && qa_value["passed"].as_bool() == Some(true);
        let qa_errors_empty = qa_value
            .get("errors")
            .and_then(Value::as_array)
            .map(|errors| errors.is_empty())
            .unwrap_or(false);
        let checks_object = qa_value.get("checks").and_then(Value::as_object);
        let all_qa_checks_true = checks_object
            .map(|checks| {
                REQUIRED_QA_CHECKS
                    .iter()
                    .all(|name| checks.get(*name).and_then(Value::as_bool) == Some(true))
            })
            .unwrap_or(false);
        let qa_passed_final = qa_passed && qa_errors_empty && all_qa_checks_true;

        let measured = qa_value.get("measured");
        let qa_solid_count = measured
            .and_then(|m| m.get("solid_count"))
            .and_then(Value::as_u64);
        let qa_volume = measured
            .and_then(|m| m.get("volume_m3"))
            .and_then(Value::as_f64)
            .filter(|value| value.is_finite());
        let parsed_extents = measured
            .and_then(|m| m.get("extents_m"))
            .filter(|value| value.is_object());
        let qa_extents = match parsed_extents {
            Some(value) => Some(extent_from_qa(value, "assembly-qa.json measured.extents_m")?),
            None => None,
        };
        if let (Some(volume), Some(extents)) = (qa_volume, qa_extents.as_ref()) {
            measured_volume = volume;
            measured_extents = extents.clone();
        }
        let ratios = scale_ratio(&measured_extents, &spec.envelope_m);

        let control_instance_count = qa_solid_count == Some(instance_count);
        let control_scale_match = qa_extents.is_some()
            && ratio_in_range(ratios.length)
            && ratio_in_range(ratios.width)
            && ratio_in_range(ratios.height);
        let control_volume_match = qa_volume
            .map(|volume| {
                expected_volume > 0.0
                    && (volume - expected_volume).abs() / expected_volume <= VOLUME_REL_TOL
            })
            .unwrap_or(false);
        let control_mass_budget = expected_mass <= spec.mass_budget_kg + 1e-9;

        let mut checks: Vec<CheckResult> = Vec::new();
        checks.push(CheckResult::new(
            "adapter_passed",
            check.result.status == AdapterStatus::Passed,
            if check.result.status == AdapterStatus::Passed {
                "assembly_check returned status=passed".to_string()
            } else {
                check
                    .result
                    .error
                    .as_ref()
                    .map(|err| format!("{}: {}", err.code, err.message))
                    .unwrap_or_else(|| "assembly_check returned status=failed".to_string())
            },
        ));
        checks.push(CheckResult::new(
            "qa_passed",
            qa_passed_final,
            if qa_passed_final {
                "QA reports passed=true, every required check is true, and errors is empty"
                    .to_string()
            } else {
                "QA did not report a clean pass".to_string()
            },
        ));
        for name in REQUIRED_QA_CHECKS {
            let passed = checks_object
                .and_then(|checks| checks.get(name))
                .and_then(Value::as_bool)
                == Some(true);
            checks.push(CheckResult::new(name, passed, "reported by assembly_check"));
        }
        checks.push(CheckResult::new(
            "control_instance_count",
            control_instance_count,
            format!(
                "QA solid count {:?}, spec expanded instances {instance_count}",
                qa_solid_count
            ),
        ));
        checks.push(CheckResult::new(
            "control_scale_match",
            control_scale_match,
            format!(
                "measured/envelope ratios length {:.6}, width {:.6}, height {:.6}; allowed [{SCALE_MIN}, {SCALE_MAX}]",
                ratios.length, ratios.width, ratios.height
            ),
        ));
        checks.push(CheckResult::new(
            "control_volume_match",
            control_volume_match,
            format!(
                "QA volume {:?} m^3, analytic expected {expected_volume:.12} m^3, allowed relative error {VOLUME_REL_TOL}",
                qa_volume
            ),
        ));
        checks.push(CheckResult::new(
            "control_mass_budget",
            control_mass_budget,
            format!(
                "BOM mass {expected_mass:.6} kg, budget {:.6} kg",
                spec.mass_budget_kg
            ),
        ));
        let passed = checks.iter().all(|check| check.passed);
        stages.push(StageResult {
            name: "assembly_check".into(),
            status: if passed {
                StageStatus::Passed
            } else {
                StageStatus::Failed
            },
            checks,
            details: json!({
                "summary": check.result.summary,
                "error": check.result.error,
                "control": {
                    "instance_count": instance_count,
                    "expected_volume_m3": expected_volume,
                    "expected_mass_kg": expected_mass,
                    "mass_budget_kg": spec.mass_budget_kg,
                    "measured_volume_m3": qa_volume,
                    "measured_extents_m": qa_extents,
                    "scale_ratio": ratios,
                },
            }),
            engine: check_engine,
        });
        check_passed = passed;
    }

    let model_step = run_dir.join("jobs/assembly_build/assembly.step");

    // 3. Independent mass properties and hierarchy.
    if !check_passed {
        stages.push(blocked_stage("assembly_integrity", "assembly_check"));
    } else {
        let integrity_request = AdapterRequest::new(
            Uuid::new_v4().to_string(),
            "assembly_integrity",
            AdapterInput {
                assembly_spec: Some(spec_value.clone()),
                ..Default::default()
            },
        );
        let integrity = run_adapter(
            config,
            &run_dir,
            "assembly_integrity",
            "assembly_integrity",
            &integrity_request,
            &[("assembly.step", &model_step)],
            config.assembly_timeout,
        )?;
        let integrity_engine = Some(integrity.result.engine.clone());
        let integrity_declared = declared_names(&integrity);
        if integrity.result.status == AdapterStatus::Passed
            && !integrity_declared.contains("assembly-integrity.json")
        {
            return Err(controller_error(
                "assembly_integrity returned passed but did not declare assembly-integrity.json",
            ));
        }
        artifacts.extend(outcome_artifacts(&integrity));
        if let Some(engine) = &integrity_engine {
            record_engine(&mut engines, engine);
        }
        integrity_value = read_job_json(
            &integrity.job_dir,
            "assembly-integrity.json",
            "assembly_integrity",
        )?;
        let shape_ok = validate_integrity_shape(&integrity_value)?;
        let adapter_passed = integrity.result.status == AdapterStatus::Passed;
        let checks_object = integrity_value.get("checks").and_then(Value::as_object);
        let all_reported_checks = checks_object
            .map(|checks| {
                REQUIRED_INTEGRITY_CHECKS
                    .iter()
                    .all(|name| checks.get(*name).and_then(Value::as_bool) == Some(true))
            })
            .unwrap_or(false);
        let errors_empty = integrity_value
            .get("errors")
            .and_then(Value::as_array)
            .map(|errors| errors.is_empty())
            .unwrap_or(false);
        let record_passed = shape_ok
            && integrity_value.get("passed").and_then(Value::as_bool) == Some(true)
            && errors_empty
            && all_reported_checks;

        let (solid_count, mapped_count, expected_instances, adapter_mass, expected_mass_adapter) =
            if shape_ok {
                (
                    integrity_value
                        .pointer("/measured/solid_count")
                        .and_then(Value::as_u64),
                    integrity_value
                        .pointer("/measured/mapped_count")
                        .and_then(Value::as_u64),
                    integrity_value
                        .pointer("/expected/instance_count")
                        .and_then(Value::as_u64),
                    finite_pointer(
                        &integrity_value,
                        "/measured/mass_kg",
                        "assembly-integrity.json measured.mass_kg",
                    )?,
                    finite_pointer(
                        &integrity_value,
                        "/expected/mass_kg",
                        "assembly-integrity.json expected.mass_kg",
                    )?,
                )
            } else {
                (None, None, None, 0.0, 0.0)
            };
        let (cog, inertia, principal) = if shape_ok {
            let cog = arr3_from(&integrity_value, "/measured/center_of_mass_m", "assembly-integrity.json measured.center_of_mass_m")?;
            let inertia = matrix3_from(&integrity_value, "/measured/inertia_kg_m2", "assembly-integrity.json measured.inertia_kg_m2")?;
            let principal = arr3_from(&integrity_value, "/measured/principal_moments_kg_m2", "assembly-integrity.json measured.principal_moments_kg_m2")?;
            center_of_mass_m = Some(cog);
            inertia_kg_m2 = Some(inertia);
            principal_moments_kg_m2 = Some(principal);
            (cog, inertia, principal)
        } else {
            ([0.0; 3], [[0.0; 3]; 3], [0.0; 3])
        };
        let control_solid_count = solid_count.is_some()
            && solid_count == Some(instance_count)
            && mapped_count == Some(instance_count);
        let control_expected_count = expected_instances == Some(instance_count);
        let control_mass_match = expected_mass_adapter > 0.0
            && adapter_mass > 0.0
            && (adapter_mass - expected_mass_adapter).abs() / expected_mass_adapter
                <= MASS_REL_TOL
            && (adapter_mass - expected_mass).abs() / expected_mass <= MASS_REL_TOL;
        let control_cog_inside = cog.iter().all(|value| value.is_finite())
            && cog[0] >= -COG_TOL_M
            && cog[0] <= spec.envelope_m.length + COG_TOL_M
            && cog[1] >= -spec.envelope_m.width / 2.0 - COG_TOL_M
            && cog[1] <= spec.envelope_m.width / 2.0 + COG_TOL_M
            && cog[2] >= -COG_TOL_M
            && cog[2] <= spec.envelope_m.height + COG_TOL_M;
        let inertia_finite = inertia.iter().flatten().all(|value| value.is_finite());
        let inertia_symmetric = (0..3).all(|row| {
            (0..3).all(|col| {
                let scale = 1.0_f64.max(inertia[row][col].abs()).max(inertia[col][row].abs());
                (inertia[row][col] - inertia[col][row]).abs() <= 1e-9 * scale
            })
        });
        let control_inertia = inertia_finite
            && inertia_symmetric
            && principal.iter().all(|value| value.is_finite() && *value > 0.0);
        let adapter_roots: Vec<String> = integrity_value
            .pointer("/hierarchy/roots")
            .and_then(Value::as_array)
            .map(|items| {
                items
                    .iter()
                    .filter_map(Value::as_str)
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default();
        let adapter_parent_links = integrity_value
            .pointer("/hierarchy/parent_links")
            .and_then(Value::as_u64);
        let adapter_max_depth = integrity_value
            .pointer("/hierarchy/max_depth")
            .and_then(Value::as_u64);
        let adapter_one_root = integrity_value
            .pointer("/expected/one_root_per_subsystem")
            .and_then(Value::as_bool)
            == Some(true);
        let control_hierarchy = spec.hierarchy_is_single_root_per_subsystem()
            && adapter_one_root
            && adapter_roots == spec.roots()
            && adapter_parent_links == Some(spec.parent_links() as u64)
            && adapter_max_depth == Some(spec.max_depth() as u64);

        let mut checks: Vec<CheckResult> = Vec::new();
        checks.push(CheckResult::new(
            "adapter_passed",
            adapter_passed,
            if adapter_passed {
                "assembly_integrity returned status=passed".to_string()
            } else {
                integrity
                    .result
                    .error
                    .as_ref()
                    .map(|err| format!("{}: {}", err.code, err.message))
                    .unwrap_or_else(|| "assembly_integrity returned status=failed".to_string())
            },
        ));
        checks.push(CheckResult::new(
            "integrity_shape",
            shape_ok,
            if shape_ok {
                "assembly-integrity.json has the required schema and fields".to_string()
            } else {
                "assembly-integrity.json is missing or has no object payload".to_string()
            },
        ));
        checks.push(CheckResult::new(
            "integrity_passed",
            record_passed,
            "integrity record reports passed=true, all five checks true, and no errors"
                .to_string(),
        ));
        for name in REQUIRED_INTEGRITY_CHECKS {
            let passed = checks_object
                .and_then(|checks| checks.get(name))
                .and_then(Value::as_bool)
                == Some(true);
            checks.push(CheckResult::new(name, passed, "reported by assembly_integrity"));
        }
        checks.push(CheckResult::new(
            "control_solid_count",
            control_solid_count && control_expected_count,
            format!(
                "integrity solids {:?}, mapped {:?}, expected {:?}; spec expanded instances {instance_count}",
                solid_count, mapped_count, expected_instances
            ),
        ));
        checks.push(CheckResult::new(
            "control_mass_match",
            control_mass_match,
            format!(
                "integrity mass {:.6} kg, integrity expected {:.6} kg, BOM {:.6} kg, allowed relative error {MASS_REL_TOL}",
                adapter_mass, expected_mass_adapter, expected_mass
            ),
        ));
        checks.push(CheckResult::new(
            "control_cog_inside",
            control_cog_inside,
            format!(
                "CoG [{:.6}, {:.6}, {:.6}] m, envelope x [0, {:.6}], y [{:.6}, {:.6}], z [0, {:.6}]",
                cog[0], cog[1], cog[2], spec.envelope_m.length, -spec.envelope_m.width / 2.0, spec.envelope_m.width / 2.0, spec.envelope_m.height
            ),
        ));
        checks.push(CheckResult::new(
            "control_inertia_positive",
            control_inertia,
            format!(
                "principal moments [{:.9e}, {:.9e}, {:.9e}] kg m^2; symmetric={inertia_symmetric}, finite={inertia_finite}",
                principal[0], principal[1], principal[2]
            ),
        ));
        checks.push(CheckResult::new(
            "control_hierarchy",
            control_hierarchy,
            format!(
                "adapter roots {:?}, parent_links {:?}, max_depth {:?}; spec roots {:?}, parent_links {}, max_depth {}",
                adapter_roots, adapter_parent_links, adapter_max_depth, hierarchy.roots, hierarchy.parent_links, hierarchy.max_depth
            ),
        ));
        let passed = checks.iter().all(|check| check.passed);
        stages.push(StageResult {
            name: "assembly_integrity".into(),
            status: if passed {
                StageStatus::Passed
            } else {
                StageStatus::Failed
            },
            checks,
            details: json!({
                "summary": integrity.result.summary,
                "error": integrity.result.error,
                "control": {
                    "expected_mass_kg": expected_mass,
                    "adapter_expected_mass_kg": expected_mass_adapter,
                    "measured_mass_kg": adapter_mass,
                    "center_of_mass_m": cog,
                    "principal_moments_kg_m2": principal,
                    "hierarchy": hierarchy,
                },
            }),
            engine: integrity_engine,
        });
    }

    // 4. General-arrangement drawing from the real STEP.
    if !check_passed {
        stages.push(blocked_stage("assembly_draw", "assembly_check"));
    } else {
        let draw_request = AdapterRequest::new(
            Uuid::new_v4().to_string(),
            "assembly_draw",
            AdapterInput {
                assembly_spec: Some(spec_value.clone()),
                drawing_spec: drawing_spec.clone(),
                ..Default::default()
            },
        );
        let draw = run_adapter(
            config,
            &run_dir,
            "assembly_draw",
            "assembly_draw",
            &draw_request,
            &[("assembly.step", &model_step)],
            config.assembly_timeout,
        )?;
        let draw_engine = Some(draw.result.engine.clone());
        let draw_declared = declared_names(&draw);
        let missing_draw: Vec<&str> = REQUIRED_DRAWING_ARTIFACTS
            .iter()
            .copied()
            .filter(|name| !draw_declared.contains(*name))
            .collect();
        if draw.result.status == AdapterStatus::Passed && !missing_draw.is_empty() {
            return Err(controller_error(format!(
                "assembly_draw returned passed but did not declare required artifacts: {}",
                missing_draw.join(", ")
            )));
        }
        artifacts.extend(outcome_artifacts(&draw));
        if let Some(engine) = &draw_engine {
            record_engine(&mut engines, engine);
        }
        drawing_value = read_job_json(&draw.job_dir, "assembly_drawing.json", "assembly_draw")?;
        let shape_ok = validate_drawing_shape(&drawing_value)?;
        let adapter_passed = draw.result.status == AdapterStatus::Passed;
        let artifact_ok = REQUIRED_DRAWING_ARTIFACTS
            .iter()
            .all(|name| draw_declared.contains(*name))
            && draw_declared.len() == REQUIRED_DRAWING_ARTIFACTS.len();
        let views = drawing_value
            .get("views")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let view_names: BTreeSet<String> = views
            .iter()
            .filter_map(|view| view.get("name").and_then(Value::as_str))
            .map(str::to_string)
            .collect();
        let views_ok = REQUIRED_DRAWING_VIEWS
            .iter()
            .all(|name| view_names.contains(*name))
            && views
                .iter()
                .filter(|view| {
                    REQUIRED_DRAWING_VIEWS
                        .iter()
                        .any(|name| view.get("name").and_then(Value::as_str) == Some(*name))
                })
                .all(|view| {
                    view.get("visible_paths").and_then(Value::as_u64).unwrap_or(0) > 0
                });
        let totals = drawing_value.get("totals");
        let drawn_instances = totals.and_then(|t| t.get("instances")).and_then(Value::as_u64);
        let drawn_subsystems = totals
            .and_then(|t| t.get("subsystems"))
            .and_then(Value::as_u64);
        let drawn_mass = totals
            .and_then(|t| t.get("mass_kg"))
            .and_then(Value::as_f64)
            .filter(|value| value.is_finite());
        let bom_rows = drawing_value
            .get("bom_summary")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let mut bom_names: BTreeSet<String> = BTreeSet::new();
        let mut bom_quantity: u64 = 0;
        let mut bom_valid = !bom_rows.is_empty();
        for row in &bom_rows {
            match row.get("subsystem").and_then(Value::as_str) {
                Some(name) => {
                    bom_names.insert(name.to_string());
                }
                None => bom_valid = false,
            }
            match row.get("quantity").and_then(Value::as_u64) {
                Some(quantity) if quantity > 0 => bom_quantity += quantity,
                _ => bom_valid = false,
            }
        }
        let expected_subsystems: BTreeSet<String> = subsystem_counts.keys().cloned().collect();
        let bom_ok = bom_valid
            && bom_names == expected_subsystems
            && bom_quantity == instance_count
            && bom_rows.len() == expected_subsystems.len();
        let control_mass = drawn_mass
            .map(|mass| {
                expected_mass > 0.0 && (mass - expected_mass).abs() / expected_mass <= MASS_REL_TOL
            })
            .unwrap_or(false);
        let control_counts = drawn_instances == Some(instance_count)
            && drawn_subsystems == Some(expected_subsystems.len() as u64);
        let drawn_extents = drawing_value.get("extents_m").cloned().unwrap_or(Value::Null);
        let extent_ok = if drawn_extents.is_object() {
            ["length", "width", "height"].iter().all(|axis| {
                let drawn = drawn_extents.get(*axis).and_then(Value::as_f64);
                let measured = match *axis {
                    "length" => measured_extents.length,
                    "width" => measured_extents.width,
                    _ => measured_extents.height,
                };
                drawn
                    .map(|value| {
                        value.is_finite()
                            && (value - measured).abs() <= 0.005 * measured.max(1e-9)
                    })
                    .unwrap_or(false)
            })
        } else {
            false
        };
        let warning_ok = drawing_value
            .get("warning")
            .and_then(Value::as_str)
            .map(|warning| warning.contains("NOT FOR MANUFACTURE"))
            .unwrap_or(false);

        let mut checks: Vec<CheckResult> = Vec::new();
        checks.push(CheckResult::new(
            "adapter_passed",
            adapter_passed,
            if adapter_passed {
                "assembly_draw returned status=passed".to_string()
            } else {
                draw.result
                    .error
                    .as_ref()
                    .map(|err| format!("{}: {}", err.code, err.message))
                    .unwrap_or_else(|| "assembly_draw returned status=failed".to_string())
            },
        ));
        checks.push(CheckResult::new(
            "drawing_shape",
            shape_ok,
            if shape_ok {
                "assembly_drawing.json has the required schema and fields".to_string()
            } else {
                "assembly_drawing.json is missing or has no object payload".to_string()
            },
        ));
        checks.push(CheckResult::new(
            "drawing_artifact_set",
            artifact_ok,
            format!("assembly_draw declared artifacts: {:?}", draw_declared),
        ));
        checks.push(CheckResult::new(
            "drawing_views",
            views_ok,
            format!("drawing views: {:?}", view_names),
        ));
        checks.push(CheckResult::new(
            "drawing_bom",
            bom_ok,
            format!(
                "BOM rows {}, quantity {bom_quantity}, expected subsystems {:?} and {instance_count} instances",
                bom_rows.len(), expected_subsystems
            ),
        ));
        checks.push(CheckResult::new(
            "control_bom_mass",
            control_mass,
            format!("drawing mass {:?} kg, BOM {:.6} kg, allowed relative error {MASS_REL_TOL}", drawn_mass, expected_mass),
        ));
        checks.push(CheckResult::new(
            "control_instance_count",
            control_counts,
            format!("drawing instances {drawn_instances:?}, subsystems {drawn_subsystems:?}, expected {instance_count} and {}", expected_subsystems.len()),
        ));
        checks.push(CheckResult::new(
            "control_extents_match",
            extent_ok,
            format!("drawing extents {} vs QA extents length {:.6}, width {:.6}, height {:.6}", drawn_extents, measured_extents.length, measured_extents.width, measured_extents.height),
        ));
        checks.push(CheckResult::new(
            "control_not_for_manufacture_warning",
            warning_ok,
            "drawing must carry the CONCEPT / NOT FOR MANUFACTURE warning".to_string(),
        ));
        let passed = checks.iter().all(|check| check.passed);
        stages.push(StageResult {
            name: "assembly_draw".into(),
            status: if passed {
                StageStatus::Passed
            } else {
                StageStatus::Failed
            },
            checks,
            details: json!({
                "summary": draw.result.summary,
                "error": draw.result.error,
                "control": {
                    "expected_mass_kg": expected_mass,
                    "drawn_mass_kg": drawn_mass,
                    "expected_instances": instance_count,
                    "expected_subsystems": expected_subsystems,
                },
            }),
            engine: draw_engine,
        });
    }

    // Overall status, artifacts, violations.
    let any_failed = stages
        .iter()
        .any(|stage| stage.status == StageStatus::Failed);
    let skipped_stages: Vec<String> = stages
        .iter()
        .filter(|stage| stage.status == StageStatus::Skipped)
        .map(|stage| stage.name.clone())
        .collect();
    let overall_status = if any_failed {
        OverallStatus::Failed
    } else if !skipped_stages.is_empty() {
        OverallStatus::Incomplete
    } else {
        OverallStatus::Passed
    };
    let passed = overall_status == OverallStatus::Passed;

    let mut violations = Vec::new();
    for stage in &stages {
        match stage.status {
            StageStatus::Passed => {}
            StageStatus::Skipped => violations.push(format!("{}: skipped", stage.name)),
            StageStatus::Failed => {
                let mut recorded = false;
                for check in &stage.checks {
                    if !check.passed {
                        violations.push(format!("{}: {} — {}", stage.name, check.name, check.detail));
                        recorded = true;
                    }
                }
                if !recorded {
                    violations.push(format!("{}: failed", stage.name));
                }
            }
        }
    }

    artifacts.sort_by(|a, b| a.path.cmp(&b.path));
    let mut seen = BTreeSet::new();
    for artifact in &artifacts {
        if !seen.insert(artifact.path.clone()) {
            return Err(controller_error(format!(
                "duplicate manifest artifact path: {}",
                artifact.path
            )));
        }
    }

    let metrics = AssemblyMetrics {
        component_types,
        instance_count,
        volume_m3: measured_volume,
        mass_kg: expected_mass,
        mass_budget_kg: spec.mass_budget_kg,
        extents_m: measured_extents.clone(),
        envelope_m: envelope.clone(),
        scale_ratio: scale_ratio(&measured_extents, &spec.envelope_m),
        subsystems,
        subsystem_counts,
        materials,
        material_mass_kg: material_mass,
        center_of_mass_m,
        inertia_kg_m2,
        principal_moments_kg_m2,
        hierarchy,
    };

    let manifest = AssemblyManifest {
        schema: ASSEMBLY_MANIFEST_SCHEMA.to_string(),
        run_id,
        created_at,
        input_hash,
        overall_status,
        passed,
        assembly_id: spec.assembly_id.clone(),
        vehicle_class: spec.vehicle_class.clone(),
        stages,
        artifacts,
        engines,
        qa: qa_value,
        integrity: integrity_value,
        drawing: drawing_value,
        metrics,
        violations,
        skipped_stages,
        notes: vec![
            "Multi-part concept geometry only. This is not an OEM drawing, a certified stress model, or a manufacturing release.".to_string(),
            "Mass is a BOM screening roll-up of analytic component volume times nominal material density. STEP carries geometry, not material assignments.".to_string(),
            "assembly_integrity reports mapped solid mass, centre of mass, inertia, and hierarchy. It does not check part-to-part interference, clearance, or contacts; concept packs can contain overlapping solids.".to_string(),
            "assembly_draw produces a concept general-arrangement sheet from real STEP hidden-line views. It is not a manufacturing drawing and has no dimensions, GD&T, or human checker approval.".to_string(),
            "Full-vehicle FEA, full-vehicle CAM planning, zero-interference validation, and airworthiness or road-legal approval are not part of this assembly run.".to_string(),
            "No pass/fail decision is made by an LLM; every gate is deterministic code.".to_string(),
        ],
    };

    let manifest_path = run_dir.join("assembly-manifest.json");
    write_json_atomic(&manifest_path, &manifest)?;
    Ok(AssemblyOutcome {
        manifest,
        manifest_path,
    })
}

fn validate_qa_shape(qa: &Value) -> Result<bool, EngineError> {
    if qa.get("schema").and_then(Value::as_str) != Some(ASSEMBLY_QA_SCHEMA) {
        return Err(controller_error(format!(
            "assembly-qa.json schema must be {ASSEMBLY_QA_SCHEMA}"
        )));
    }
    if !qa.get("passed").map(Value::is_boolean).unwrap_or(false) {
        return Err(controller_error(
            "assembly-qa.json passed must be a boolean",
        ));
    }
    let checks = qa
        .get("checks")
        .and_then(Value::as_object)
        .ok_or_else(|| controller_error("assembly-qa.json checks must be an object"))?;
    for name in REQUIRED_QA_CHECKS {
        if !checks.get(name).map(Value::is_boolean).unwrap_or(false) {
            return Err(controller_error(format!(
                "assembly-qa.json checks.{name} must be a boolean"
            )));
        }
    }
    if !qa.get("errors").map(Value::is_array).unwrap_or(false) {
        return Err(controller_error(
            "assembly-qa.json errors must be an array",
        ));
    }
    Ok(true)
}

fn read_job_json(job_dir: &Path, name: &str, adapter: &str) -> Result<Value, EngineError> {
    let path = job_dir.join(name);
    if !path.exists() {
        return Ok(Value::Null);
    }
    let metadata = fs::symlink_metadata(&path)?;
    if metadata.file_type().is_symlink() {
        return Err(controller_error(format!(
            "{adapter}: {name} must not be a symlink"
        )));
    }
    let text = fs::read_to_string(&path)
        .map_err(|err| controller_error(format!("{adapter}: {name} is unreadable: {err}")))?;
    serde_json::from_str(&text)
        .map_err(|err| controller_error(format!("{adapter}: {name} is malformed: {err}")))
}

fn finite_pointer(value: &Value, pointer: &str, context: &str) -> Result<f64, EngineError> {
    value
        .pointer(pointer)
        .and_then(Value::as_f64)
        .filter(|number| number.is_finite())
        .ok_or_else(|| controller_error(format!("{context}: {pointer} must be a finite number")))
}

fn arr3_from(value: &Value, pointer: &str, context: &str) -> Result<[f64; 3], EngineError> {
    let mut out = [0.0; 3];
    for (index, item) in out.iter_mut().enumerate() {
        *item = finite_pointer(value, &format!("{pointer}/{index}"), context)?;
    }
    Ok(out)
}

fn matrix3_from(
    value: &Value,
    pointer: &str,
    context: &str,
) -> Result<[[f64; 3]; 3], EngineError> {
    let mut out = [[0.0; 3]; 3];
    for (row_index, row) in out.iter_mut().enumerate() {
        for (col_index, cell) in row.iter_mut().enumerate() {
            *cell = finite_pointer(
                value,
                &format!("{pointer}/{row_index}/{col_index}"),
                context,
            )?;
        }
    }
    Ok(out)
}

fn validate_integrity_shape(record: &Value) -> Result<bool, EngineError> {
    if record.is_null() {
        return Ok(false);
    }
    if record.get("schema").and_then(Value::as_str) != Some(ASSEMBLY_INTEGRITY_SCHEMA) {
        return Err(controller_error(format!(
            "assembly-integrity.json schema must be {ASSEMBLY_INTEGRITY_SCHEMA}"
        )));
    }
    if !record.get("passed").map(Value::is_boolean).unwrap_or(false) {
        return Err(controller_error(
            "assembly-integrity.json passed must be a boolean",
        ));
    }
    let checks = record
        .get("checks")
        .and_then(Value::as_object)
        .ok_or_else(|| controller_error("assembly-integrity.json checks must be an object"))?;
    for name in REQUIRED_INTEGRITY_CHECKS {
        if !checks.get(name).map(Value::is_boolean).unwrap_or(false) {
            return Err(controller_error(format!(
                "assembly-integrity.json checks.{name} must be a boolean"
            )));
        }
    }
    for field in ["expected", "measured", "hierarchy"] {
        if !record.get(field).map(Value::is_object).unwrap_or(false) {
            return Err(controller_error(format!(
                "assembly-integrity.json {field} must be an object"
            )));
        }
    }
    if !record.get("errors").map(Value::is_array).unwrap_or(false) {
        return Err(controller_error(
            "assembly-integrity.json errors must be an array",
        ));
    }
    Ok(true)
}

fn validate_drawing_shape(record: &Value) -> Result<bool, EngineError> {
    if record.is_null() {
        return Ok(false);
    }
    if record.get("schema").and_then(Value::as_str) != Some(ASSEMBLY_DRAWING_SCHEMA) {
        return Err(controller_error(format!(
            "assembly_drawing.json schema must be {ASSEMBLY_DRAWING_SCHEMA}"
        )));
    }
    for field in ["views", "bom_summary"] {
        if !record.get(field).map(Value::is_array).unwrap_or(false) {
            return Err(controller_error(format!(
                "assembly_drawing.json {field} must be an array"
            )));
        }
    }
    for field in ["totals", "files", "title_block", "extents_m"] {
        if !record.get(field).map(Value::is_object).unwrap_or(false) {
            return Err(controller_error(format!(
                "assembly_drawing.json {field} must be an object"
            )));
        }
    }
    if !record.get("warning").map(Value::is_string).unwrap_or(false) {
        return Err(controller_error(
            "assembly_drawing.json warning must be a string",
        ));
    }
    Ok(true)
}
