//! Evaluation pipeline: CAD build -> independent QA -> FEA coarse/fine ->
//! mesh convergence -> constraints -> drawing -> CAM -> manifest.

use crate::adapters::{
    manifest_artifact_from_file, run_adapter, AdapterError, AdapterOutcome, EngineConfig,
};
use loop_cam::{plan_plate_cam, CamArtifacts, CamSettings, PlateDimensions};
use loop_core::{
    design_hash, input_hash, material_by_id, mesh_change_pct, now_rfc3339,
    AdapterInput, AdapterRequest, AdapterResult, AdapterStatus, AnalysisSpec, CheckResult,
    Constraints, DesignSpec, EngineInfo, EvaluationMetrics, FeaResult, GeometryQa, Manifest,
    ManifestArtifact, MeshConvergence, OverallStatus, StageResult, StageStatus, MANIFEST_SCHEMA,
};
use serde_json::{json, Value};
use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use thiserror::Error;
use uuid::Uuid;

const REACTION_BALANCE_LIMIT_PCT: f64 = 2.0;

#[derive(Debug, Error)]
pub enum EngineError {
    #[error("invalid input: {0}")]
    Input(String),
    #[error("adapter error: {0}")]
    Adapter(#[from] AdapterError),
    #[error("contract error: {0}")]
    Contract(String),
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

#[derive(Debug, Clone)]
pub struct EvaluationInput {
    pub design: DesignSpec,
    pub analysis: AnalysisSpec,
    pub constraints: Constraints,
    pub drawing_spec: Option<Value>,
}

impl EvaluationInput {
    pub fn validate(&self) -> Result<(), EngineError> {
        self.design
            .validate()
            .map_err(|errors| EngineError::Input(format!("design_spec: {}", errors.join("; "))))?;
        self.analysis.validate().map_err(|errors| {
            EngineError::Input(format!("analysis_spec: {}", errors.join("; ")))
        })?;
        self.constraints.validate().map_err(|errors| {
            EngineError::Input(format!("constraints: {}", errors.join("; ")))
        })?;
        if let Some(drawing) = &self.drawing_spec {
            if !drawing.is_object() {
                return Err(EngineError::Input(
                    "drawing_spec must be a JSON object when provided".into(),
                ));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct EvaluationOptions {
    pub skip_fea: bool,
    pub skip_draw: bool,
    pub skip_cam: bool,
}

/// CAM planning backend. Production uses `RealCamPlanner`; tests can inject a
/// deterministic fake so the control layer is tested without the real planner.
pub trait CamPlanner: Send + Sync {
    fn plan(
        &self,
        plate: &PlateDimensions,
        settings: &CamSettings,
    ) -> Result<CamArtifacts, String>;
}

#[derive(Debug, Default)]
pub struct RealCamPlanner;

impl CamPlanner for RealCamPlanner {
    fn plan(
        &self,
        plate: &PlateDimensions,
        settings: &CamSettings,
    ) -> Result<CamArtifacts, String> {
        plan_plate_cam(plate, settings).map_err(|err| err.to_string())
    }
}

#[derive(Debug, Clone)]
pub struct EvaluationOutcome {
    pub manifest: Manifest,
    pub manifest_path: PathBuf,
}

impl EvaluationOutcome {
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
            "schema": "loop.evaluation-summary.v1",
            "run_id": self.manifest.run_id,
            "status": self.manifest.overall_status,
            "passed": self.manifest.passed,
            "manifest_path": self.manifest_path,
            "stages": stages,
            "metrics": self.manifest.metrics,
            "violations": self.manifest.violations,
            "skipped_stages": self.manifest.skipped_stages,
        })
    }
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

fn skipped_stage(name: &str) -> StageResult {
    StageResult {
        name: name.to_string(),
        status: StageStatus::Skipped,
        checks: vec![],
        details: json!({ "reason": "skipped by CLI flag" }),
        engine: None,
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

fn declared_names(outcome: &AdapterOutcome) -> BTreeSet<String> {
    outcome
        .result
        .artifacts
        .iter()
        .map(|artifact| artifact.path.clone())
        .collect()
}

fn run_cad_build(
    config: &EngineConfig,
    run_dir: &Path,
    input: &EvaluationInput,
) -> Result<
    (
        StageResult,
        Option<AdapterResult>,
        Vec<ManifestArtifact>,
        Option<EngineInfo>,
        Option<PathBuf>,
    ),
    EngineError,
> {
    let request = AdapterRequest::new(
        Uuid::new_v4().to_string(),
        "cad_build",
        AdapterInput {
            design_spec: Some(input.design.clone()),
            ..Default::default()
        },
    );
    let outcome = run_adapter(
        config,
        run_dir,
        "cad_build",
        "cad_build",
        &request,
        &[],
        config.cad_timeout,
    )?;
    let passed = outcome.result.status == AdapterStatus::Passed;
    let engine = Some(outcome.result.engine.clone());
    if passed && !declared_names(&outcome).contains("model.step") {
        return Err(EngineError::Contract(
            "cad_build returned passed but did not declare model.step".into(),
        ));
    }
    let stage = adapter_stage_result("cad_build", &outcome);
    let artifacts = outcome_artifacts(&outcome);
    let result = outcome.result.clone();
    let model = if passed {
        Some(outcome.job_dir.join("model.step"))
    } else {
        None
    };
    Ok((stage, Some(result), artifacts, engine, model))
}

fn run_cad_check(
    config: &EngineConfig,
    run_dir: &Path,
    input: &EvaluationInput,
    model_step: &Path,
) -> Result<
    (
        StageResult,
        Vec<ManifestArtifact>,
        Option<EngineInfo>,
        Option<GeometryQa>,
        Option<PathBuf>,
    ),
    EngineError,
> {
    let request = AdapterRequest::new(
        Uuid::new_v4().to_string(),
        "cad_check",
        AdapterInput {
            design_spec: Some(input.design.clone()),
            ..Default::default()
        },
    );
    let outcome = run_adapter(
        config,
        run_dir,
        "cad_check",
        "cad_check",
        &request,
        &[("model.step", model_step)],
        config.cad_timeout,
    )?;
    let engine = Some(outcome.result.engine.clone());
    let artifacts = outcome_artifacts(&outcome);
    if outcome.result.status != AdapterStatus::Passed {
        let stage = adapter_stage_result("cad_check", &outcome);
        return Ok((stage, artifacts, engine, None, None));
    }

    if !declared_names(&outcome).contains("geometry-qa.json") {
        return Err(EngineError::Contract(
            "cad_check returned passed but did not declare geometry-qa.json".into(),
        ));
    }
    let qa_path = outcome.job_dir.join("geometry-qa.json");
    let qa_text = fs::read_to_string(&qa_path).map_err(|err| {
        EngineError::Contract(format!("geometry-qa.json is unreadable: {err}"))
    })?;
    let qa: GeometryQa = serde_json::from_str(&qa_text).map_err(|err| {
        EngineError::Contract(format!("geometry-qa.json is malformed: {err}"))
    })?;
    qa.validate().map_err(|errors| {
        EngineError::Contract(format!("geometry-qa.json contract error: {}", errors.join("; ")))
    })?;

    let mut checks: Vec<CheckResult> = qa
        .checks
        .iter()
        .map(|(name, passed)| {
            CheckResult::new(name.clone(), *passed, if *passed { "passed" } else { "failed" })
        })
        .collect();
    checks.push(CheckResult::new(
        "qa_passed",
        qa.passed,
        if qa.passed {
            "geometry QA reports passed=true"
        } else {
            "geometry QA reports passed=false"
        },
    ));
    let stage_passed = qa.passed && qa.checks.values().all(|passed| *passed);
    let stage = StageResult {
        name: "cad_check".into(),
        status: if stage_passed {
            StageStatus::Passed
        } else {
            StageStatus::Failed
        },
        checks,
        details: json!({
            "passed": qa.passed,
            "checks": qa.checks,
            "errors": qa.errors,
            "measured": qa.measured,
            "summary": outcome.result.summary,
        }),
        engine: engine.clone(),
    };
    Ok((
        stage,
        artifacts,
        engine,
        Some(qa),
        Some(qa_path),
    ))
}

struct FeaStage {
    stage: StageResult,
    fea: Option<FeaResult>,
    artifacts: Vec<ManifestArtifact>,
    engine: Option<EngineInfo>,
}

fn run_fea_stage(
    config: &EngineConfig,
    run_dir: &Path,
    stage_name: &str,
    mesh_level: &str,
    input: &EvaluationInput,
    model_step: &Path,
    qa_path: &Path,
) -> Result<FeaStage, EngineError> {
    let request = AdapterRequest::new(
        Uuid::new_v4().to_string(),
        "fea_solve",
        AdapterInput {
            design_spec: Some(input.design.clone()),
            analysis_spec: Some(input.analysis.clone()),
            mesh_level: Some(mesh_level.to_string()),
            ..Default::default()
        },
    );
    let outcome = run_adapter(
        config,
        run_dir,
        stage_name,
        "fea_solve",
        &request,
        &[("model.step", model_step), ("geometry-qa.json", qa_path)],
        config.fea_timeout,
    )?;
    let engine = Some(outcome.result.engine.clone());
    let artifacts = outcome_artifacts(&outcome);
    if outcome.result.status != AdapterStatus::Passed {
        return Ok(FeaStage {
            stage: adapter_stage_result(stage_name, &outcome),
            fea: None,
            artifacts,
            engine,
        });
    }
    if !declared_names(&outcome).contains("fea-result.json") {
        return Err(EngineError::Contract(format!(
            "{stage_name} returned passed but did not declare fea-result.json"
        )));
    }
    let fea_path = outcome.job_dir.join("fea-result.json");
    let fea_text = fs::read_to_string(&fea_path).map_err(|err| {
        EngineError::Contract(format!("{stage_name}: fea-result.json is unreadable: {err}"))
    })?;
    let fea: FeaResult = serde_json::from_str(&fea_text).map_err(|err| {
        EngineError::Contract(format!("{stage_name}: fea-result.json is malformed: {err}"))
    })?;
    fea.validate(mesh_level).map_err(|errors| {
        EngineError::Contract(format!(
            "{stage_name}: fea-result.json contract error: {}",
            errors.join("; ")
        ))
    })?;

    let computed_sf = material_by_id(&input.design.material_id)
        .map(|material| material.yield_strength_pa / fea.max_von_mises_pa)
        .unwrap_or(f64::NAN);
    let checks = vec![
        CheckResult::new("solver_status", true, "solver status=solved"),
        CheckResult::new("converged", true, "solver reported converged=true"),
        CheckResult::new(
            "mesh_present",
            fea.mesh.nodes > 0 && fea.mesh.elements > 0,
            format!(
                "{} nodes, {} {} elements",
                fea.mesh.nodes, fea.mesh.elements, fea.mesh.element_type
            ),
        ),
        CheckResult::new(
            "positive_strength",
            fea.max_von_mises_pa > 0.0 && fea.max_deflection_m >= 0.0,
            format!(
                "max von Mises {:.3} MPa, max deflection {:.6} m",
                fea.max_von_mises_pa / 1e6,
                fea.max_deflection_m
            ),
        ),
    ];
    let stage = StageResult {
        name: stage_name.to_string(),
        status: StageStatus::Passed,
        checks,
        details: json!({
            "solver": fea.solver,
            "solver_version": fea.solver_version,
            "mesh_level": fea.mesh_level,
            "max_von_mises_pa": fea.max_von_mises_pa,
            "max_deflection_m": fea.max_deflection_m,
            "safety_factor_reported": fea.safety_factor,
            "safety_factor_computed": computed_sf,
            "applied_force_n": fea.applied_force_n,
            "reaction_force_n": fea.reaction_force_n,
            "reaction_balance_error_pct": fea.reaction_balance_error_pct,
            "mesh": fea.mesh,
            "warnings": fea.warnings,
            "summary": outcome.result.summary,
        }),
        engine: engine.clone(),
    };
    Ok(FeaStage {
        stage,
        fea: Some(fea),
        artifacts,
        engine,
    })
}

fn convergence_stage(
    threshold_pct: f64,
    coarse: &FeaResult,
    fine: &FeaResult,
) -> (StageResult, MeshConvergence) {
    let deflection_change_pct = mesh_change_pct(coarse.max_deflection_m, fine.max_deflection_m);
    let stress_change_pct =
        mesh_change_pct(coarse.max_von_mises_pa, fine.max_von_mises_pa);
    let passed = deflection_change_pct <= threshold_pct + 1e-9
        && stress_change_pct <= threshold_pct + 1e-9;
    let convergence = MeshConvergence {
        threshold_pct,
        deflection_change_pct,
        stress_change_pct,
        passed,
        coarse_max_deflection_m: coarse.max_deflection_m,
        fine_max_deflection_m: fine.max_deflection_m,
        coarse_max_von_mises_pa: coarse.max_von_mises_pa,
        fine_max_von_mises_pa: fine.max_von_mises_pa,
    };
    let checks = vec![
        CheckResult::new(
            "deflection_change",
            deflection_change_pct <= threshold_pct + 1e-9,
            format!(
                "coarse {:.9} m -> fine {:.9} m: change {:.3}% (limit {:.3}%)",
                coarse.max_deflection_m, fine.max_deflection_m, deflection_change_pct, threshold_pct
            ),
        ),
        CheckResult::new(
            "stress_change",
            stress_change_pct <= threshold_pct + 1e-9,
            format!(
                "coarse {:.3} MPa -> fine {:.3} MPa: change {:.3}% (limit {:.3}%)",
                coarse.max_von_mises_pa / 1e6,
                fine.max_von_mises_pa / 1e6,
                stress_change_pct,
                threshold_pct
            ),
        ),
    ];
    let stage = StageResult {
        name: "mesh_convergence".into(),
        status: if passed {
            StageStatus::Passed
        } else {
            StageStatus::Failed
        },
        checks,
        details: json!(convergence),
        engine: None,
    };
    (stage, convergence)
}

fn constraints_stage(
    constraints: &Constraints,
    design: &DesignSpec,
    coarse: &FeaResult,
    fine: &FeaResult,
    measured_mass_kg: Option<f64>,
) -> (StageResult, Vec<CheckResult>, f64) {
    let yield_strength = material_by_id(&design.material_id)
        .map(|material| material.yield_strength_pa)
        .unwrap_or(f64::NAN);
    let computed_sf = yield_strength / fine.max_von_mises_pa;
    let mut checks = vec![
        CheckResult::new(
            "safety_factor",
            computed_sf + 1e-9 >= constraints.min_safety_factor,
            format!(
                "computed safety factor {:.3} (yield {:.1} MPa / max von Mises {:.3} MPa), minimum {:.3}",
                computed_sf,
                yield_strength / 1e6,
                fine.max_von_mises_pa / 1e6,
                constraints.min_safety_factor
            ),
        ),
        CheckResult::new(
            "deflection",
            fine.max_deflection_m <= constraints.max_deflection_m + 1e-12,
            format!(
                "fine-mesh max deflection {:.6} m (coarse {:.6} m), limit {:.6} m",
                fine.max_deflection_m, coarse.max_deflection_m, constraints.max_deflection_m
            ),
        ),
    ];
    match (constraints.max_mass_kg, measured_mass_kg) {
        (Some(limit), Some(mass)) => checks.push(CheckResult::new(
            "mass",
            mass <= limit + 1e-12,
            format!("measured mass {mass:.6} kg, limit {limit:.6} kg"),
        )),
        (Some(limit), None) => checks.push(CheckResult::new(
            "mass",
            false,
            format!("no measured mass from geometry QA; limit {limit:.6} kg"),
        )),
        (None, _) => checks.push(CheckResult::new(
            "mass",
            true,
            "no mass limit configured",
        )),
    }
    for (label, result) in [("coarse", coarse), ("fine", fine)] {
        checks.push(CheckResult::new(
            format!("{label}_reaction_balance"),
            result.reaction_balance_error_pct <= REACTION_BALANCE_LIMIT_PCT + 1e-9,
            format!(
                "{label} reaction force {:.3} N, applied {:.3} N, balance error {:.3}% (limit {:.1}%)",
                result.reaction_force_n,
                result.applied_force_n,
                result.reaction_balance_error_pct,
                REACTION_BALANCE_LIMIT_PCT
            ),
        ));
    }
    let passed = checks.iter().all(|check| check.passed);
    let details = json!({
        "safety_factor": computed_sf,
        "safety_factor_reported": fine.safety_factor,
        "max_von_mises_pa": fine.max_von_mises_pa,
        "max_deflection_m": fine.max_deflection_m,
        "coarse_max_deflection_m": coarse.max_deflection_m,
        "mass_kg": measured_mass_kg,
        "reaction_force_n": fine.reaction_force_n,
        "reaction_balance_error_pct": fine.reaction_balance_error_pct,
        "thresholds": {
            "min_safety_factor": constraints.min_safety_factor,
            "max_deflection_m": constraints.max_deflection_m,
            "max_mass_kg": constraints.max_mass_kg,
            "reaction_balance_limit_pct": REACTION_BALANCE_LIMIT_PCT,
        }
    });
    let stage = StageResult {
        name: "constraints".into(),
        status: if passed {
            StageStatus::Passed
        } else {
            StageStatus::Failed
        },
        checks: checks.clone(),
        details,
        engine: None,
    };
    (stage, checks, computed_sf)
}

fn run_draw_stage(
    config: &EngineConfig,
    run_dir: &Path,
    input: &EvaluationInput,
    model_step: &Path,
    qa_path: &Path,
) -> Result<(StageResult, Vec<ManifestArtifact>, Option<EngineInfo>), EngineError> {
    let request = AdapterRequest::new(
        Uuid::new_v4().to_string(),
        "draw",
        AdapterInput {
            design_spec: Some(input.design.clone()),
            drawing_spec: input.drawing_spec.clone(),
            ..Default::default()
        },
    );
    let outcome = run_adapter(
        config,
        run_dir,
        "draw",
        "draw",
        &request,
        &[("model.step", model_step), ("geometry-qa.json", qa_path)],
        config.draw_timeout,
    )?;
    let engine = Some(outcome.result.engine.clone());
    let artifacts = outcome_artifacts(&outcome);
    if outcome.result.status != AdapterStatus::Passed {
        return Ok((adapter_stage_result("draw", &outcome), artifacts, engine));
    }
    let declared = declared_names(&outcome);
    let required = [
        "drawing.svg",
        "drawing.dxf",
        "drawing.pdf",
        "drawing.json",
    ];
    let missing: Vec<&str> = required
        .iter()
        .copied()
        .filter(|name| !declared.contains(*name))
        .collect();
    if !missing.is_empty() {
        return Err(EngineError::Contract(format!(
            "draw returned passed but did not declare required artifacts: {}",
            missing.join(", ")
        )));
    }
    let stage = StageResult {
        name: "draw".into(),
        status: StageStatus::Passed,
        checks: vec![
            CheckResult::new("adapter_passed", true, "adapter returned status=passed"),
            CheckResult::new(
                "required_artifacts",
                true,
                "drawing.svg, drawing.dxf, drawing.pdf, drawing.json are declared and verified",
            ),
        ],
        details: json!({ "summary": outcome.result.summary }),
        engine: engine.clone(),
    };
    Ok((stage, artifacts, engine))
}

fn run_cam_stage(
    run_dir: &Path,
    input: &EvaluationInput,
    planner: &dyn CamPlanner,
) -> Result<(StageResult, Vec<ManifestArtifact>, Option<EngineInfo>), EngineError> {
    let p = &input.design.parameters;
    let plate = PlateDimensions {
        length_mm: p.length_m * 1000.0,
        width_mm: p.width_m * 1000.0,
        thickness_mm: p.thickness_m * 1000.0,
        corner_radius_mm: p.corner_radius_m * 1000.0,
        hole_diameter_mm: p.hole_diameter_m * 1000.0,
        hole_inset_mm: p.hole_inset_m * 1000.0,
        hole_count: p.hole_count,
    };
    let settings = CamSettings::default();
    let engine = Some(EngineInfo {
        name: "loop-cam".into(),
        version: env!("CARGO_PKG_VERSION").into(),
    });
    let cam = match planner.plan(&plate, &settings) {
        Ok(cam) => cam,
        Err(message) => {
            let stage = StageResult {
                name: "cam".into(),
                status: StageStatus::Failed,
                checks: vec![CheckResult::new("cam_planner", false, message.clone())],
                details: json!({ "error": message }),
                engine: engine.clone(),
            };
            return Ok((stage, vec![], engine));
        }
    };

    let job_dir = run_dir.join("jobs").join("cam");
    if job_dir.exists() {
        if fs::symlink_metadata(&job_dir)?.file_type().is_symlink() {
            return Err(EngineError::Contract(
                "CAM job directory is a symlink".into(),
            ));
        }
        fs::remove_dir_all(&job_dir)?;
    }
    fs::create_dir_all(&job_dir)?;

    let gcode_path = job_dir.join("part.gcode");
    let plan_path = job_dir.join("cam-plan.json");
    let sim_path = job_dir.join("stock-simulation.json");
    fs::write(&gcode_path, cam.gcode.as_bytes())?;
    fs::write(
        &plan_path,
        format!("{}\n", serde_json::to_string_pretty(&cam.plan)?),
    )?;
    fs::write(
        &sim_path,
        format!("{}\n", serde_json::to_string_pretty(&cam.simulation)?),
    )?;

    let mut artifacts = vec![
        manifest_artifact_from_file(run_dir, &gcode_path, "cam", "text/x-gcode")?,
        manifest_artifact_from_file(run_dir, &plan_path, "cam", "application/json")?,
        manifest_artifact_from_file(run_dir, &sim_path, "cam", "application/json")?,
    ];
    artifacts.sort_by(|a, b| a.path.cmp(&b.path));

    let mut checks = vec![CheckResult::new(
        "cam_passed",
        cam.passed,
        if cam.passed {
            format!(
                "loop-cam passed: {} operations, {} tools, {:.1} mm cut length",
                cam.operations, cam.tools, cam.estimated_cut_length_mm
            )
        } else {
            format!(
                "loop-cam failed: {}",
                if cam.violations.is_empty() {
                    "no violations reported".to_string()
                } else {
                    cam.violations.join("; ")
                }
            )
        },
    )];
    if let Some(plan_checks) = cam.plan.get("checks").and_then(Value::as_object) {
        for (name, value) in plan_checks {
            if let Some(passed) = value.as_bool() {
                checks.push(CheckResult::new(
                    name.clone(),
                    passed,
                    if passed {
                        "reported by loop-cam"
                    } else {
                        "failed in loop-cam plan"
                    },
                ));
            }
        }
    }
    let all_checks = checks.iter().all(|check| check.passed);
    let stage_passed = cam.passed && all_checks;
    let stage = StageResult {
        name: "cam".into(),
        status: if stage_passed {
            StageStatus::Passed
        } else {
            StageStatus::Failed
        },
        checks,
        details: json!({
            "operations": cam.operations,
            "tools": cam.tools,
            "estimated_cut_length_mm": cam.estimated_cut_length_mm,
            "violations": cam.violations,
            "human_review_required": true,
            "human_review_status": "pending",
            "cut_authorized": false,
            "safety_note": "CAM output is not safe to cut until stock-removal and collision checks pass and a human reviews tooling, work holding, feeds, speeds, and the machine post. Engine pass is not cutting authorization.",
        }),
        engine: engine.clone(),
    };
    Ok((stage, artifacts, engine))
}

struct CadState {
    cad_build_passed: bool,
    qa_passed: bool,
    model_step: Option<PathBuf>,
    qa_path: Option<PathBuf>,
    measured_mass_kg: Option<f64>,
}

fn evaluate_inner(
    config: &EngineConfig,
    input: &EvaluationInput,
    out_dir: &Path,
    options: EvaluationOptions,
    cam_planner: &dyn CamPlanner,
) -> Result<EvaluationOutcome, EngineError> {
    input.validate()?;
    fs::create_dir_all(out_dir)?;
    let run_dir = fs::canonicalize(out_dir)?;
    let run_id = Uuid::new_v4().to_string();
    let created_at = now_rfc3339();
    let in_hash = input_hash(
        &input.design,
        &input.analysis,
        &input.constraints,
        &input.drawing_spec,
    )
    .map_err(EngineError::Contract)?;

    let mut stages: Vec<StageResult> = Vec::new();
    let mut artifacts: Vec<ManifestArtifact> = Vec::new();
    let mut engines: Vec<EngineInfo> = Vec::new();
    let mut metrics = EvaluationMetrics::default();
    let mut mesh_convergence: Option<MeshConvergence> = None;
    let mut constraint_checks: Vec<CheckResult> = Vec::new();

    // 1. CAD build
    let (build_stage, _build_result, build_artifacts, build_engine, model_step) =
        run_cad_build(config, &run_dir, input)?;
    let cad_build_passed = build_stage.status == StageStatus::Passed;
    stages.push(build_stage);
    artifacts.extend(build_artifacts);
    if let Some(engine) = build_engine {
        record_engine(&mut engines, &engine);
    }

    // 2. Independent geometry QA
    let mut cad = CadState {
        cad_build_passed,
        qa_passed: false,
        model_step,
        qa_path: None,
        measured_mass_kg: None,
    };
    if cad.cad_build_passed {
        let model = cad.model_step.clone().expect("model.step when cad_build passed");
        let (check_stage, check_artifacts, check_engine, qa, qa_path) =
            run_cad_check(config, &run_dir, input, &model)?;
        cad.qa_passed = check_stage.status == StageStatus::Passed;
        cad.qa_path = qa_path;
        if let Some(qa) = qa {
            cad.measured_mass_kg = Some(qa.measured.mass_kg);
            metrics.mass_kg = Some(qa.measured.mass_kg);
        }
        stages.push(check_stage);
        artifacts.extend(check_artifacts);
        if let Some(engine) = check_engine {
            record_engine(&mut engines, &engine);
        }
    } else {
        stages.push(blocked_stage("cad_check", "cad_build"));
    }

    // 3-6. FEA, mesh convergence, constraints
    if options.skip_fea {
        stages.push(skipped_stage("fea_coarse"));
        stages.push(skipped_stage("fea_fine"));
        stages.push(skipped_stage("mesh_convergence"));
        stages.push(skipped_stage("constraints"));
    } else if !cad.qa_passed {
        stages.push(blocked_stage("fea_coarse", "cad_check"));
        stages.push(blocked_stage("fea_fine", "cad_check"));
        stages.push(blocked_stage("mesh_convergence", "cad_check"));
        stages.push(blocked_stage("constraints", "cad_check"));
    } else {
        let model = cad.model_step.clone().expect("model.step");
        let qa_path = cad.qa_path.clone().expect("geometry-qa.json");

        let coarse = run_fea_stage(
            config, &run_dir, "fea_coarse", "coarse", input, &model, &qa_path,
        )?;
        let coarse_passed = coarse.stage.status == StageStatus::Passed;
        stages.push(coarse.stage);
        artifacts.extend(coarse.artifacts.iter().cloned());
        if let Some(engine) = &coarse.engine {
            record_engine(&mut engines, engine);
        }

        let fine = if coarse_passed {
            let fine = run_fea_stage(
                config, &run_dir, "fea_fine", "fine", input, &model, &qa_path,
            )?;
            stages.push(fine.stage.clone());
            artifacts.extend(fine.artifacts.iter().cloned());
            if let Some(engine) = &fine.engine {
                record_engine(&mut engines, engine);
            }
            fine
        } else {
            stages.push(blocked_stage("fea_fine", "fea_coarse"));
            FeaStage {
                stage: blocked_stage("fea_fine", "fea_coarse"),
                fea: None,
                artifacts: vec![],
                engine: None,
            }
        };

        if let Some(coarse_fea) = &coarse.fea {
            metrics.max_deflection_coarse_m = Some(coarse_fea.max_deflection_m);
            metrics.reaction_force_n = Some(coarse_fea.reaction_force_n);
            metrics.reaction_balance_error_pct = Some(coarse_fea.reaction_balance_error_pct);
        }
        if let Some(fine_fea) = &fine.fea {
            metrics.max_von_mises_pa = Some(fine_fea.max_von_mises_pa);
            metrics.max_deflection_fine_m = Some(fine_fea.max_deflection_m);
            metrics.reaction_force_n = Some(fine_fea.reaction_force_n);
            metrics.reaction_balance_error_pct = Some(fine_fea.reaction_balance_error_pct);
            metrics.safety_factor = material_by_id(&input.design.material_id)
                .map(|material| material.yield_strength_pa / fine_fea.max_von_mises_pa);
        }

        match (&coarse.fea, &fine.fea) {
            (Some(coarse_fea), Some(fine_fea)) => {
                let (stage, convergence) = convergence_stage(
                    input.constraints.max_mesh_change_pct,
                    coarse_fea,
                    fine_fea,
                );
                metrics.mesh_change_deflection_pct = Some(convergence.deflection_change_pct);
                metrics.mesh_change_stress_pct = Some(convergence.stress_change_pct);
                mesh_convergence = Some(convergence);
                stages.push(stage);
                let (stage, checks, _sf) = constraints_stage(
                    &input.constraints,
                    &input.design,
                    coarse_fea,
                    fine_fea,
                    cad.measured_mass_kg,
                );
                constraint_checks = checks;
                stages.push(stage);
            }
            _ => {
                stages.push(blocked_stage("mesh_convergence", "fea_solve"));
                stages.push(blocked_stage("constraints", "fea_solve"));
            }
        }
    }

    // 7. Engineering drawing
    if options.skip_draw {
        stages.push(skipped_stage("draw"));
    } else if !cad.qa_passed {
        stages.push(blocked_stage("draw", "cad_check"));
    } else {
        let model = cad.model_step.clone().expect("model.step");
        let qa_path = cad.qa_path.clone().expect("geometry-qa.json");
        let (stage, draw_artifacts, draw_engine) =
            run_draw_stage(config, &run_dir, input, &model, &qa_path)?;
        stages.push(stage);
        artifacts.extend(draw_artifacts);
        if let Some(engine) = draw_engine {
            record_engine(&mut engines, &engine);
        }
    }

    // 8. CAM
    if options.skip_cam {
        stages.push(skipped_stage("cam"));
    } else if !cad.qa_passed {
        stages.push(blocked_stage("cam", "cad_check"));
    } else {
        let (stage, cam_artifacts, cam_engine) = run_cam_stage(&run_dir, input, cam_planner)?;
        metrics.cam_passed = Some(stage.status == StageStatus::Passed);
        stages.push(stage);
        artifacts.extend(cam_artifacts);
        if let Some(engine) = cam_engine {
            record_engine(&mut engines, &engine);
        }
    }

    // Overall status and manifest.
    let any_failed = stages.iter().any(|stage| stage.status == StageStatus::Failed);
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
    let mut seen_artifacts = BTreeSet::new();
    for artifact in &artifacts {
        if !seen_artifacts.insert(artifact.path.clone()) {
            return Err(EngineError::Contract(format!(
                "duplicate manifest artifact path: {}",
                artifact.path
            )));
        }
    }

    let manifest = Manifest {
        schema: MANIFEST_SCHEMA.to_string(),
        run_id,
        created_at,
        input_hash: in_hash,
        overall_status,
        passed,
        design: input.design.clone(),
        analysis: input.analysis.clone(),
        constraints: input.constraints.clone(),
        stages,
        artifacts,
        engines,
        mesh_convergence,
        constraint_checks,
        metrics,
        violations,
        skipped_stages,
        notes: vec![
            "Nominal steel 1018 screening values, not design allowables.".to_string(),
            "An LLM does not decide pass or fail; every gate is deterministic code.".to_string(),
            "CAM output is not safe to cut until stock-removal and collision checks pass and a human reviews tooling, work holding, feeds, speeds, and the machine post.".to_string(),
        ],
    };

    let manifest_path = run_dir.join("manifest.json");
    write_json_atomic(&manifest_path, &manifest)?;
    Ok(EvaluationOutcome {
        manifest,
        manifest_path,
    })
}

fn write_json_atomic<T: serde::Serialize>(path: &Path, value: &T) -> Result<(), EngineError> {
    let bytes = format!("{}\n", serde_json::to_string_pretty(value)?);
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, bytes)?;
    fs::rename(&tmp, path)?;
    Ok(())
}

/// Run the full evaluation with the real CAM planner.
pub fn run_evaluation(
    config: &EngineConfig,
    input: &EvaluationInput,
    out_dir: &Path,
    options: EvaluationOptions,
) -> Result<EvaluationOutcome, EngineError> {
    evaluate_inner(config, input, out_dir, options, &RealCamPlanner)
}

/// Run the evaluation with an injected CAM planner (used by deterministic tests).
pub fn run_evaluation_with_cam(
    config: &EngineConfig,
    input: &EvaluationInput,
    out_dir: &Path,
    options: EvaluationOptions,
    cam_planner: &dyn CamPlanner,
) -> Result<EvaluationOutcome, EngineError> {
    evaluate_inner(config, input, out_dir, options, cam_planner)
}

/// Re-verify a manifest on disk before finalizing an agent session.
pub fn verify_passing_manifest(path: &Path, expected_design_hash: &str) -> Result<Manifest, EngineError> {
    let text = fs::read_to_string(path)?;
    let manifest: Manifest = serde_json::from_str(&text)?;
    if manifest.schema != MANIFEST_SCHEMA {
        return Err(EngineError::Contract(format!(
            "manifest schema must be {MANIFEST_SCHEMA}, got {}",
            manifest.schema
        )));
    }
    if !manifest.passed || manifest.overall_status != OverallStatus::Passed {
        return Err(EngineError::Contract(
            "manifest is not a passing full-chain evaluation".into(),
        ));
    }
    if !manifest.skipped_stages.is_empty() {
        return Err(EngineError::Contract(
            "manifest with skipped stages cannot be finalized".into(),
        ));
    }
    let actual_hash = design_hash(&manifest.design).map_err(EngineError::Contract)?;
    if actual_hash != expected_design_hash {
        return Err(EngineError::Contract(
            "manifest design hash does not match the requested design".into(),
        ));
    }
    Ok(manifest)
}

/// Convert CAM output to the manifest artifact list. Exposed for tests/tools.
pub fn cam_artifact_paths() -> [&'static str; 3] {
    ["part.gcode", "cam-plan.json", "stock-simulation.json"]
}

/// Helper for callers that want a canonical summary of any manifest.
pub fn manifest_summary(manifest: &Manifest, manifest_path: &Path) -> Value {
    EvaluationOutcome {
        manifest: manifest.clone(),
        manifest_path: manifest_path.to_path_buf(),
    }
    .summary()
}

#[allow(dead_code)]
fn _assert_cam_planner_object_safe(_: Arc<dyn CamPlanner>) {}
