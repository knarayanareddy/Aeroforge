//! Agent session persistence and loop tools.
//!
//! The Rust layer owns evaluation budgets, caching, and finalization rules.
//! The agent can propose designs and read results, but it cannot mark a failed
//! design as final.

use crate::adapters::EngineConfig;
use crate::assembly::{run_assembly_evaluation, AssemblyMetrics, ASSEMBLY_MANIFEST_SCHEMA};
use crate::orchestrator::{
    run_evaluation_with_cam, verify_passing_manifest, CamPlanner, EngineError, EvaluationInput,
    EvaluationOptions,
};
use loop_assembly::AssemblySpec;
use loop_core::{
    design_hash, now_rfc3339, sha256_hex, AnalysisSpec, Constraints, DesignSpec, OverallStatus,
    Session, SessionAttempt, SessionStatus, SESSION_SCHEMA,
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use thiserror::Error;
use uuid::Uuid;

#[derive(Debug, Error)]
#[error("{message}")]
pub struct ToolError {
    pub code: String,
    pub message: String,
    pub details: Option<Value>,
}

impl ToolError {
    pub fn new(code: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            message: message.into(),
            details: None,
        }
    }

    pub fn with_details(mut self, details: Value) -> Self {
        self.details = Some(details);
        self
    }

    pub fn to_json(&self) -> Value {
        let mut value = json!({ "code": self.code, "message": self.message });
        if let Some(details) = &self.details {
            value["details"] = details.clone();
        }
        value
    }
}

const ASSEMBLY_SESSION_SCHEMA: &str = "loop.assembly-session.v1";
const REQUIRED_ASSEMBLY_ARTIFACTS: [&str; 11] = [
    "jobs/assembly_build/assembly-meta.json",
    "jobs/assembly_build/assembly.step",
    "jobs/assembly_build/bill-of-materials.json",
    "jobs/assembly_check/assembly-qa.json",
    "jobs/assembly_draw/assembly_drawing.json",
    "jobs/assembly_draw/assembly_drawing.pdf",
    "jobs/assembly_draw/assembly_drawing.svg",
    "jobs/assembly_integrity/assembly-integrity.json",
    "jobs/assembly_interference/assembly-interference.json",
    "jobs/assembly_kinematics/assembly-kinematics.json",
    "jobs/vehicle_fea/vehicle-fea.json",
];

fn required_assembly_stage_checks(stage: &str) -> Option<Vec<&'static str>> {
    use crate::assembly::{
        REQUIRED_INTEGRITY_CHECKS, REQUIRED_INTERFERENCE_CHECKS, REQUIRED_KINEMATICS_CHECKS,
        REQUIRED_QA_CHECKS, REQUIRED_VEHICLE_FEA_CHECKS,
    };
    let mut names: Vec<&'static str> = match stage {
        "assembly_build" => vec!["adapter_passed"],
        "assembly_check" => vec!["adapter_passed", "qa_passed"],
        "assembly_integrity" => vec!["adapter_passed", "integrity_shape", "integrity_passed"],
        "assembly_interference" => {
            vec!["adapter_passed", "interference_shape", "interference_passed"]
        }
        "assembly_kinematics" => vec!["adapter_passed", "kinematics_shape", "kinematics_passed"],
        "vehicle_fea" => vec!["adapter_passed", "vehicle_fea_shape", "vehicle_fea_passed"],
        "assembly_draw" => vec![
            "adapter_passed",
            "drawing_shape",
            "drawing_artifact_set",
            "drawing_views",
            "drawing_bom",
            "drawing_annotation_checks",
        ],
        _ => return None,
    };
    names.extend(match stage {
        "assembly_check" => REQUIRED_QA_CHECKS.to_vec(),
        "assembly_integrity" => REQUIRED_INTEGRITY_CHECKS.to_vec(),
        "assembly_interference" => REQUIRED_INTERFERENCE_CHECKS.to_vec(),
        "assembly_kinematics" => REQUIRED_KINEMATICS_CHECKS.to_vec(),
        "vehicle_fea" => REQUIRED_VEHICLE_FEA_CHECKS.to_vec(),
        _ => Vec::new(),
    });
    Some(names)
}

#[derive(Debug, Clone, Deserialize, serde::Serialize)]
struct AssemblySessionAttempt {
    attempt: u32,
    assembly_hash: String,
    passed: bool,
    status: OverallStatus,
    violations: Vec<String>,
    metrics: AssemblyMetrics,
    run_id: String,
    manifest_path: String,
    evaluated_at: String,
}

#[derive(Debug, Clone, Deserialize, serde::Serialize)]
struct AssemblySession {
    schema: String,
    session_id: String,
    created_at: String,
    updated_at: String,
    status: SessionStatus,
    #[serde(skip_serializing_if = "Option::is_none")]
    drawing_spec: Option<Value>,
    max_iterations: u32,
    remaining_attempts: u32,
    history: Vec<AssemblySessionAttempt>,
    #[serde(skip_serializing_if = "Option::is_none")]
    best_assembly_hash: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    best_manifest_path: Option<String>,
}

pub struct ToolServer {
    pub config: EngineConfig,
    pub cam: Arc<dyn CamPlanner>,
}

impl ToolServer {
    pub fn new(config: EngineConfig, cam: Arc<dyn CamPlanner>) -> Self {
        Self { config, cam }
    }

    fn sessions_root(&self) -> &Path {
        &self.config.sessions_dir
    }

    fn session_path(&self, session_id: &str) -> Result<PathBuf, ToolError> {
        if Uuid::parse_str(session_id).is_err() {
            return Err(ToolError::new(
                "invalid_session_id",
                "session_id must be a UUID returned by start_session",
            ));
        }
        Ok(self.sessions_root().join(format!("{session_id}.json")))
    }

    fn load_session(&self, session_id: &str) -> Result<Session, ToolError> {
        let path = self.session_path(session_id)?;
        let text = fs::read_to_string(&path).map_err(|_| {
            ToolError::new(
                "session_not_found",
                format!("no session file for {session_id}"),
            )
        })?;
        let session: Session = serde_json::from_str(&text).map_err(|err| {
            ToolError::new(
                "session_corrupt",
                format!("session file is malformed: {err}"),
            )
        })?;
        if session.schema != SESSION_SCHEMA || session.session_id != session_id {
            return Err(ToolError::new(
                "session_corrupt",
                "session file schema or id does not match",
            ));
        }
        Ok(session)
    }

    fn save_session(&self, session: &Session) -> Result<(), ToolError> {
        fs::create_dir_all(self.sessions_root()).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot create sessions directory: {err}"),
            )
        })?;
        let path = self.session_path(&session.session_id)?;
        let bytes = format!(
            "{}\n",
            serde_json::to_string_pretty(session).map_err(|err| {
                ToolError::new(
                    "session_storage_error",
                    format!("cannot serialize session: {err}"),
                )
            })?
        );
        let tmp = path.with_extension(format!("json.tmp-{}", Uuid::new_v4()));
        fs::write(&tmp, bytes).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot write session: {err}"),
            )
        })?;
        fs::rename(&tmp, &path).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot replace session file: {err}"),
            )
        })?;
        Ok(())
    }

    /// `start_session`: validate the fixed analysis/limits, create an empty
    /// session, and return it.
    pub fn start_session(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct StartArgs {
            constraints: Constraints,
            analysis_spec: AnalysisSpec,
            #[serde(default)]
            drawing_spec: Option<Value>,
        }
        let args: StartArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new("invalid_arguments", format!("start_session: {err}"))
        })?;
        args.constraints.validate().map_err(|errors| {
            ToolError::new("invalid_constraints", errors.join("; "))
        })?;
        args.analysis_spec.validate().map_err(|errors| {
            ToolError::new("invalid_analysis_spec", errors.join("; "))
        })?;
        if let Some(drawing) = &args.drawing_spec {
            if !drawing.is_object() {
                return Err(ToolError::new(
                    "invalid_drawing_spec",
                    "drawing_spec must be a JSON object when provided",
                ));
            }
        }
        let session_id = Uuid::new_v4().to_string();
        let session = Session::new(
            session_id,
            args.analysis_spec,
            args.constraints,
            args.drawing_spec,
        );
        self.save_session(&session)?;
        serde_json::to_value(&session).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot serialize session: {err}"),
            )
        })
    }

    /// `evaluate_design`: run the full chain (no skips) for one design. Cached
    /// designs return the earlier manifest without spending an attempt.
    pub fn evaluate_design(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct EvaluateArgs {
            session_id: String,
            design_spec: DesignSpec,
        }
        let args: EvaluateArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new("invalid_arguments", format!("evaluate_design: {err}"))
        })?;
        args.design_spec.validate().map_err(|errors| {
            ToolError::new("invalid_design", errors.join("; "))
        })?;
        let hash = design_hash(&args.design_spec)
            .map_err(|err| ToolError::new("hashing_error", err))?;
        let mut session = self.load_session(&args.session_id)?;

        if let Some(attempt) = session
            .history
            .iter()
            .find(|attempt| attempt.design_hash == hash)
            .cloned()
        {
            let manifest_text = fs::read_to_string(&attempt.manifest_path).map_err(|err| {
                ToolError::new(
                    "manifest_missing",
                    format!(
                        "cached manifest is missing at {}: {err}",
                        attempt.manifest_path
                    ),
                )
            })?;
            let manifest: Value = serde_json::from_str(&manifest_text).map_err(|err| {
                ToolError::new(
                    "manifest_corrupt",
                    format!("cached manifest is malformed: {err}"),
                )
            })?;
            return Ok(json!({
                "session_id": session.session_id,
                "attempt": attempt.attempt,
                "cached": true,
                "session_status": session.status,
                "remaining_attempts": session.remaining_attempts,
                "manifest_path": attempt.manifest_path,
                "manifest": manifest,
            }));
        }

        if session.status == SessionStatus::Finalized {
            return Err(ToolError::new(
                "session_finalized",
                "session is finalized; start a new session for another design",
            ));
        }
        if session.remaining_attempts == 0 {
            return Err(ToolError::new(
                "iteration_budget_exhausted",
                format!(
                    "session has no attempts left ({} used of {})",
                    session.history.len(),
                    session.max_iterations
                ),
            ));
        }

        let attempt_no = session.history.len() as u32 + 1;
        let run_dir: PathBuf = self
            .sessions_root()
            .join(&session.session_id)
            .join("runs")
            .join(format!("attempt-{attempt_no:02}"));
        let input = EvaluationInput {
            design: args.design_spec.clone(),
            analysis: session.analysis.clone(),
            constraints: session.constraints.clone(),
            drawing_spec: session.drawing_spec.clone(),
        };
        let outcome = run_evaluation_with_cam(
            &self.config,
            &input,
            &run_dir,
            EvaluationOptions::default(),
            self.cam.as_ref(),
        )
        .map_err(|err| {
            let message = match &err {
                EngineError::Input(message) => format!("invalid evaluation input: {message}"),
                other => other.to_string(),
            };
            ToolError::new("evaluation_failed", message)
        })?;
        let manifest_path = outcome.manifest_path.to_string_lossy().into_owned();
        let attempt = SessionAttempt {
            attempt: attempt_no,
            design_hash: hash.clone(),
            design: args.design_spec.clone(),
            passed: outcome.manifest.passed,
            status: outcome.manifest.overall_status,
            violations: outcome.manifest.violations.clone(),
            metrics: outcome.manifest.metrics.clone(),
            run_id: outcome.manifest.run_id.clone(),
            manifest_path: manifest_path.clone(),
            evaluated_at: now_rfc3339(),
        };

        session.history.push(attempt);
        session.remaining_attempts = session.remaining_attempts.saturating_sub(1);
        session.updated_at = now_rfc3339();
        if outcome.manifest.passed {
            session.status = SessionStatus::Passed;
            session.best_design = Some(args.design_spec.clone());
            session.best_manifest_path = Some(manifest_path.clone());
        } else if session.status != SessionStatus::Passed {
            session.status = if session.remaining_attempts == 0 {
                SessionStatus::Exhausted
            } else {
                SessionStatus::Open
            };
        }
        self.save_session(&session)?;

        Ok(json!({
            "session_id": session.session_id,
            "attempt": attempt_no,
            "cached": false,
            "session_status": session.status,
            "remaining_attempts": session.remaining_attempts,
            "manifest_path": manifest_path,
            "manifest": outcome.manifest,
        }))
    }

    /// `get_session`: return the durable session record.
    pub fn get_session(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct GetArgs {
            session_id: String,
        }
        let args: GetArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new("invalid_arguments", format!("get_session: {err}"))
        })?;
        let session = self.load_session(&args.session_id)?;
        serde_json::to_value(&session)
            .map_err(|err| ToolError::new("session_storage_error", err.to_string()))
    }

    /// `finalize_design`: accept only a design with a passing full-chain
    /// manifest on disk. Re-verify the manifest before returning it.
    pub fn finalize_design(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct FinalizeArgs {
            session_id: String,
            design_spec: DesignSpec,
        }
        let args: FinalizeArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new("invalid_arguments", format!("finalize_design: {err}"))
        })?;
        args.design_spec.validate().map_err(|errors| {
            ToolError::new("invalid_design", errors.join("; "))
        })?;
        let hash = design_hash(&args.design_spec)
            .map_err(|err| ToolError::new("hashing_error", err))?;
        let mut session = self.load_session(&args.session_id)?;
        let attempt = session
            .history
            .iter()
            .rev()
            .find(|attempt| attempt.design_hash == hash && attempt.passed)
            .cloned()
            .ok_or_else(|| {
                ToolError::new(
                    "no_passing_evaluation",
                    "this exact design has no passing full-chain evaluation in the session",
                )
            })?;
        let manifest = verify_passing_manifest(Path::new(&attempt.manifest_path), &hash)
            .map_err(|err| {
                ToolError::new(
                    "manifest_verification_failed",
                    format!("cannot finalize: {err}"),
                )
            })?;
        let manifest_value = serde_json::to_value(&manifest).map_err(|err| {
            ToolError::new("manifest_corrupt", format!("cannot serialize manifest: {err}"))
        })?;
        session.status = SessionStatus::Finalized;
        session.best_design = Some(args.design_spec.clone());
        session.best_manifest_path = Some(attempt.manifest_path.clone());
        session.updated_at = now_rfc3339();
        self.save_session(&session)?;
        Ok(json!({
            "session_id": session.session_id,
            "finalized": true,
            "design_hash": hash,
            "manifest_path": attempt.manifest_path,
            "manifest": manifest_value,
        }))
    }

    /// `evaluate_assembly`: stateless multi-part vehicle assembly run. Each
    /// call gets a fresh run directory under `<sessions_dir>/assemblies`. The
    /// agent cannot set the path, and pass/fail comes only from deterministic
    /// adapters plus Rust control checks.
    pub fn evaluate_assembly(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct EvaluateAssemblyArgs {
            assembly_spec: AssemblySpec,
        }
        let args: EvaluateAssemblyArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new(
                "invalid_arguments",
                format!("evaluate_assembly: {err}"),
            )
        })?;
        args.assembly_spec.validate().map_err(|errors| {
            ToolError::new("invalid_assembly", errors.join("; "))
        })?;
        let run_id = Uuid::new_v4().to_string();
        let out_dir = self
            .sessions_root()
            .join("assemblies")
            .join(&run_id);
        let outcome = run_assembly_evaluation(&self.config, &args.assembly_spec, &out_dir, None)
            .map_err(|err| {
                let message = match &err {
                    EngineError::Input(message) => {
                        format!("invalid assembly input: {message}")
                    }
                    other => other.to_string(),
                };
                ToolError::new("assembly_evaluation_failed", message)
            })?;
        let manifest_path = outcome.manifest_path.to_string_lossy().into_owned();
        Ok(json!({
            "manifest_path": manifest_path,
            "manifest": outcome.manifest,
        }))
    }

    fn assembly_session_path(&self, session_id: &str) -> Result<PathBuf, ToolError> {
        if Uuid::parse_str(session_id).is_err() {
            return Err(ToolError::new(
                "invalid_session_id",
                "session_id must be a UUID returned by start_assembly_session",
            ));
        }
        Ok(self
            .sessions_root()
            .join(format!("assembly-session-{session_id}.json")))
    }

    fn load_assembly_session(&self, session_id: &str) -> Result<AssemblySession, ToolError> {
        let path = self.assembly_session_path(session_id)?;
        let text = fs::read_to_string(&path).map_err(|_| {
            ToolError::new(
                "session_not_found",
                format!("no assembly session file for {session_id}"),
            )
        })?;
        let session: AssemblySession = serde_json::from_str(&text).map_err(|err| {
            ToolError::new(
                "session_corrupt",
                format!("assembly session file is malformed: {err}"),
            )
        })?;
        if session.schema != ASSEMBLY_SESSION_SCHEMA || session.session_id != session_id {
            return Err(ToolError::new(
                "session_corrupt",
                "assembly session file schema or id does not match",
            ));
        }
        Ok(session)
    }

    fn save_assembly_session(&self, session: &AssemblySession) -> Result<(), ToolError> {
        fs::create_dir_all(self.sessions_root()).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot create sessions directory: {err}"),
            )
        })?;
        let path = self.assembly_session_path(&session.session_id)?;
        let bytes = format!(
            "{}\n",
            serde_json::to_string_pretty(session).map_err(|err| {
                ToolError::new(
                    "session_storage_error",
                    format!("cannot serialize assembly session: {err}"),
                )
            })?
        );
        let tmp = path.with_extension(format!("json.tmp-{}", Uuid::new_v4()));
        fs::write(&tmp, bytes).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot write assembly session: {err}"),
            )
        })?;
        fs::rename(&tmp, &path).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot replace assembly session file: {err}"),
            )
        })?;
        Ok(())
    }

    /// `start_assembly_session`: create a bounded multi-part assembly loop with
    /// one fixed drawing spec and an attempt budget.
    pub fn start_assembly_session(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct StartAssemblyArgs {
            #[serde(default)]
            max_iterations: Option<u32>,
            #[serde(default)]
            drawing_spec: Option<Value>,
        }
        let args: StartAssemblyArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new(
                "invalid_arguments",
                format!("start_assembly_session: {err}"),
            )
        })?;
        let max_iterations = args.max_iterations.unwrap_or(3);
        if !(1..=100).contains(&max_iterations) {
            return Err(ToolError::new(
                "invalid_arguments",
                "max_iterations must be an integer from 1 to 100",
            ));
        }
        if let Some(drawing) = &args.drawing_spec {
            if !drawing.is_object() {
                return Err(ToolError::new(
                    "invalid_drawing_spec",
                    "drawing_spec must be a JSON object when provided",
                ));
            }
        }
        let now = now_rfc3339();
        let session = AssemblySession {
            schema: ASSEMBLY_SESSION_SCHEMA.to_string(),
            session_id: Uuid::new_v4().to_string(),
            created_at: now.clone(),
            updated_at: now,
            status: SessionStatus::Open,
            drawing_spec: args.drawing_spec,
            max_iterations,
            remaining_attempts: max_iterations,
            history: Vec::new(),
            best_assembly_hash: None,
            best_manifest_path: None,
        };
        self.save_assembly_session(&session)?;
        serde_json::to_value(&session).map_err(|err| {
            ToolError::new(
                "session_storage_error",
                format!("cannot serialize assembly session: {err}"),
            )
        })
    }

    /// `evaluate_assembly_design`: run the seven-stage assembly chain inside a
    /// bounded session. Repeated identical specs are served from cache and do
    /// not spend an attempt.
    pub fn evaluate_assembly_design(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct EvaluateAssemblyArgs {
            session_id: String,
            assembly_spec: AssemblySpec,
        }
        let args: EvaluateAssemblyArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new(
                "invalid_arguments",
                format!("evaluate_assembly_design: {err}"),
            )
        })?;
        args.assembly_spec.validate().map_err(|errors| {
            ToolError::new("invalid_assembly", errors.join("; "))
        })?;
        let hash = args
            .assembly_spec
            .assembly_hash()
            .map_err(|err| ToolError::new("hashing_error", err))?;
        let mut session = self.load_assembly_session(&args.session_id)?;
        if let Some(attempt) = session
            .history
            .iter()
            .find(|attempt| attempt.assembly_hash == hash)
            .cloned()
        {
            let manifest = verify_cached_assembly_manifest(
                Path::new(&attempt.manifest_path),
                &hash,
                attempt.passed,
            )
            .map_err(|message| {
                ToolError::new(
                    "manifest_verification_failed",
                    format!("cached assembly manifest failed verification: {message}"),
                )
            })?;
            return Ok(json!({
                "session_id": session.session_id,
                "attempt": attempt.attempt,
                "cached": true,
                "session_status": session.status,
                "remaining_attempts": session.remaining_attempts,
                "manifest_path": attempt.manifest_path,
                "manifest": manifest,
            }));
        }
        if session.status == SessionStatus::Finalized {
            return Err(ToolError::new(
                "session_finalized",
                "assembly session is finalized; start a new session for another design",
            ));
        }
        if session.remaining_attempts == 0 {
            return Err(ToolError::new(
                "iteration_budget_exhausted",
                format!(
                    "assembly session has no attempts left ({} used of {})",
                    session.history.len(),
                    session.max_iterations
                ),
            ));
        }
        let attempt_no = session.history.len() as u32 + 1;
        let run_dir = self
            .sessions_root()
            .join("assembly-sessions")
            .join(&session.session_id)
            .join("runs")
            .join(format!("attempt-{attempt_no:02}"));
        let outcome = run_assembly_evaluation(
            &self.config,
            &args.assembly_spec,
            &run_dir,
            session.drawing_spec.clone(),
        )
        .map_err(|err| {
            let message = match &err {
                EngineError::Input(message) => {
                    format!("invalid assembly input: {message}")
                }
                other => other.to_string(),
            };
            ToolError::new("assembly_evaluation_failed", message)
        })?;
        let manifest_path = outcome.manifest_path.to_string_lossy().into_owned();
        let attempt = AssemblySessionAttempt {
            attempt: attempt_no,
            assembly_hash: hash.clone(),
            passed: outcome.manifest.passed,
            status: outcome.manifest.overall_status,
            violations: outcome.manifest.violations.clone(),
            metrics: outcome.manifest.metrics.clone(),
            run_id: outcome.manifest.run_id.clone(),
            manifest_path: manifest_path.clone(),
            evaluated_at: now_rfc3339(),
        };
        session.history.push(attempt);
        session.remaining_attempts = session.remaining_attempts.saturating_sub(1);
        session.updated_at = now_rfc3339();
        if outcome.manifest.passed {
            session.status = SessionStatus::Passed;
            session.best_assembly_hash = Some(hash.clone());
            session.best_manifest_path = Some(manifest_path.clone());
        } else if session.status != SessionStatus::Passed {
            session.status = if session.remaining_attempts == 0 {
                SessionStatus::Exhausted
            } else {
                SessionStatus::Open
            };
        }
        self.save_assembly_session(&session)?;
        Ok(json!({
            "session_id": session.session_id,
            "attempt": attempt_no,
            "cached": false,
            "session_status": session.status,
            "remaining_attempts": session.remaining_attempts,
            "manifest_path": manifest_path,
            "manifest": outcome.manifest,
        }))
    }

    /// `get_assembly_session`: return the durable assembly session record.
    pub fn get_assembly_session(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct GetArgs {
            session_id: String,
        }
        let args: GetArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new(
                "invalid_arguments",
                format!("get_assembly_session: {err}"),
            )
        })?;
        let session = self.load_assembly_session(&args.session_id)?;
        serde_json::to_value(&session)
            .map_err(|err| ToolError::new("session_storage_error", err.to_string()))
    }

    /// `finalize_assembly`: accept only a passing assembly manifest from this
    /// session whose input hash and hashed artifacts still verify on disk.
    pub fn finalize_assembly(&self, args: Value) -> Result<Value, ToolError> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct FinalizeArgs {
            session_id: String,
            assembly_spec: AssemblySpec,
        }
        let args: FinalizeArgs = serde_json::from_value(args).map_err(|err| {
            ToolError::new(
                "invalid_arguments",
                format!("finalize_assembly: {err}"),
            )
        })?;
        args.assembly_spec.validate().map_err(|errors| {
            ToolError::new("invalid_assembly", errors.join("; "))
        })?;
        let hash = args
            .assembly_spec
            .assembly_hash()
            .map_err(|err| ToolError::new("hashing_error", err))?;
        let mut session = self.load_assembly_session(&args.session_id)?;
        let attempt = session
            .history
            .iter()
            .rev()
            .find(|attempt| attempt.assembly_hash == hash && attempt.passed)
            .cloned()
            .ok_or_else(|| {
                ToolError::new(
                    "no_passing_evaluation",
                    "this exact assembly has no passing evaluation in the session",
                )
            })?;
        let manifest = verify_passing_assembly_manifest(Path::new(&attempt.manifest_path), &hash)
            .map_err(|message| {
                ToolError::new(
                    "manifest_verification_failed",
                    format!("cannot finalize assembly: {message}"),
                )
            })?;
        session.status = SessionStatus::Finalized;
        session.best_assembly_hash = Some(hash.clone());
        session.best_manifest_path = Some(attempt.manifest_path.clone());
        session.updated_at = now_rfc3339();
        self.save_assembly_session(&session)?;
        Ok(json!({
            "session_id": session.session_id,
            "finalized": true,
            "assembly_hash": hash,
            "manifest_path": attempt.manifest_path,
            "manifest": manifest,
        }))
    }
}

/// Verify a cached assembly manifest. Passing attempts get the full finalize
/// verification; failed attempts return their original failed manifest (with
/// violations for repair) only when schema, failed status, and input hash match.
fn verify_cached_assembly_manifest(
    manifest_path: &Path,
    expected_hash: &str,
    passed: bool,
) -> Result<Value, String> {
    if passed {
        return verify_passing_assembly_manifest(manifest_path, expected_hash);
    }
    let meta = fs::symlink_metadata(manifest_path)
        .map_err(|err| format!("cached failed manifest is missing: {err}"))?;
    if meta.file_type().is_symlink() || !meta.is_file() {
        return Err("cached failed manifest is not a regular file".to_string());
    }
    let text = fs::read_to_string(manifest_path)
        .map_err(|err| format!("cannot read cached failed manifest: {err}"))?;
    let manifest: Value = serde_json::from_str(&text)
        .map_err(|err| format!("cached failed manifest is malformed: {err}"))?;
    if manifest.get("schema").and_then(Value::as_str) != Some(ASSEMBLY_MANIFEST_SCHEMA)
        || manifest.get("passed").and_then(Value::as_bool) != Some(false)
        || manifest.get("input_hash").and_then(Value::as_str) != Some(expected_hash)
    {
        return Err("cached failed manifest does not match the requested design".to_string());
    }
    Ok(manifest)
}

/// Verify a passing assembly manifest, its input hash, and every hashed
/// artifact on disk before finalization.
fn verify_passing_assembly_manifest(
    manifest_path: &Path,
    expected_hash: &str,
) -> Result<Value, String> {
    let meta = fs::symlink_metadata(manifest_path)
        .map_err(|err| format!("manifest is missing: {err}"))?;
    if meta.file_type().is_symlink() || !meta.is_file() {
        return Err("manifest is not a regular file".to_string());
    }
    let text = fs::read_to_string(manifest_path)
        .map_err(|err| format!("cannot read manifest: {err}"))?;
    let manifest: Value = serde_json::from_str(&text)
        .map_err(|err| format!("manifest is malformed: {err}"))?;
    if manifest.get("schema").and_then(Value::as_str) != Some(ASSEMBLY_MANIFEST_SCHEMA) {
        return Err(format!("manifest schema must be {ASSEMBLY_MANIFEST_SCHEMA}"));
    }
    if manifest.get("passed").and_then(Value::as_bool) != Some(true)
        || manifest.get("overall_status").and_then(Value::as_str) != Some("passed")
    {
        return Err("manifest is not a passing full-chain assembly evaluation".to_string());
    }
    if manifest
        .get("skipped_stages")
        .and_then(Value::as_array)
        .map(|stages| !stages.is_empty())
        .unwrap_or(true)
    {
        return Err("manifest has skipped stages or no skipped_stages list".to_string());
    }
    if manifest.get("input_hash").and_then(Value::as_str) != Some(expected_hash) {
        return Err("manifest input_hash does not match the requested assembly".to_string());
    }
    let expected_stages = [
        "assembly_build",
        "assembly_check",
        "assembly_integrity",
        "assembly_interference",
        "assembly_kinematics",
        "vehicle_fea",
        "assembly_draw",
    ];
    let stages = manifest
        .get("stages")
        .and_then(Value::as_array)
        .filter(|items| items.len() == expected_stages.len())
        .ok_or_else(|| "manifest must contain exactly seven stage records".to_string())?;
    let mut seen_stages = std::collections::BTreeSet::new();
    for (index, stage) in stages.iter().enumerate() {
        let name = stage
            .get("name")
            .and_then(Value::as_str)
            .ok_or_else(|| format!("stage {index} has no name"))?;
        if name != expected_stages[index] {
            return Err(format!(
                "stage {index} is {name}, expected {}",
                expected_stages[index]
            ));
        }
        if !seen_stages.insert(name.to_string()) {
            return Err(format!("duplicate stage name: {name}"));
        }
        if stage.get("status").and_then(Value::as_str) != Some("passed") {
            return Err(format!("stage {name} is not passed"));
        }
        let checks = stage
            .get("checks")
            .and_then(Value::as_array)
            .filter(|items| !items.is_empty())
            .ok_or_else(|| format!("stage {name} has no checks"))?;
        let mut seen_checks = std::collections::BTreeSet::new();
        for check in checks {
            if check.get("passed").and_then(Value::as_bool) != Some(true) {
                return Err(format!("stage {name} has a failed or malformed check"));
            }
            let check_name = check
                .get("name")
                .and_then(Value::as_str)
                .ok_or_else(|| format!("stage {name} has a check without a name"))?;
            seen_checks.insert(check_name.to_string());
        }
        let required = required_assembly_stage_checks(name)
            .ok_or_else(|| format!("stage {name} is not a known assembly stage"))?;
        for required_check in required {
            if !seen_checks.contains(required_check) {
                return Err(format!(
                    "stage {name} is missing required check {required_check}"
                ));
            }
        }
    }
    if manifest
        .get("violations")
        .and_then(Value::as_array)
        .map(|items| !items.is_empty())
        .unwrap_or(true)
    {
        return Err("manifest has violations or no violations list".to_string());
    }
    let root = manifest_path
        .parent()
        .ok_or_else(|| "manifest has no parent directory".to_string())?;
    let root = fs::canonicalize(root).map_err(|err| format!("cannot resolve run directory: {err}"))?;
    let artifacts = manifest
        .get("artifacts")
        .and_then(Value::as_array)
        .filter(|items| !items.is_empty())
        .ok_or_else(|| "manifest has no hashed artifacts".to_string())?;
    let mut seen = std::collections::BTreeSet::new();
    for (index, artifact) in artifacts.iter().enumerate() {
        let path_text = artifact
            .get("path")
            .and_then(Value::as_str)
            .ok_or_else(|| format!("artifact {index} has no path"))?;
        let rel = Path::new(path_text);
        if rel.is_absolute()
            || rel.components().any(|part| {
                !matches!(part, std::path::Component::Normal(_))
            })
        {
            return Err(format!("artifact path is not a safe relative path: {path_text}"));
        }
        if !seen.insert(path_text.to_string()) {
            return Err(format!("duplicate artifact path: {path_text}"));
        }
        let bytes_expected = artifact
            .get("bytes")
            .and_then(Value::as_u64)
            .ok_or_else(|| format!("artifact {path_text} has no byte count"))?;
        let sha_expected = artifact
            .get("sha256")
            .and_then(Value::as_str)
            .ok_or_else(|| format!("artifact {path_text} has no sha256"))?;
        let target = root.join(rel);
        let meta = fs::symlink_metadata(&target)
            .map_err(|err| format!("artifact {path_text} is missing: {err}"))?;
        if meta.file_type().is_symlink() || !meta.is_file() {
            return Err(format!("artifact {path_text} is not a regular file"));
        }
        let resolved = fs::canonicalize(&target)
            .map_err(|err| format!("cannot resolve artifact {path_text}: {err}"))?;
        if !resolved.starts_with(&root) {
            return Err(format!("artifact {path_text} escapes the run directory"));
        }
        let bytes = fs::read(&resolved)
            .map_err(|err| format!("cannot read artifact {path_text}: {err}"))?;
        if bytes.len() as u64 != bytes_expected {
            return Err(format!("artifact {path_text} byte count does not match"));
        }
        if sha256_hex(&bytes) != sha_expected {
            return Err(format!("artifact {path_text} sha256 does not match"));
        }
    }
    let expected_artifacts: std::collections::BTreeSet<&str> =
        REQUIRED_ASSEMBLY_ARTIFACTS.iter().copied().collect();
    let actual_artifacts: std::collections::BTreeSet<&str> =
        seen.iter().map(String::as_str).collect();
    if actual_artifacts != expected_artifacts {
        let missing: Vec<&str> = expected_artifacts
            .difference(&actual_artifacts)
            .copied()
            .collect();
        let extra: Vec<&str> = actual_artifacts
            .difference(&expected_artifacts)
            .copied()
            .collect();
        return Err(format!(
            "manifest artifact set mismatch (missing: {missing:?}, extra: {extra:?})"
        ));
    }
    Ok(manifest)
}

#[cfg(test)]
mod tests {
    use super::{
        required_assembly_stage_checks, verify_cached_assembly_manifest,
        verify_passing_assembly_manifest, REQUIRED_ASSEMBLY_ARTIFACTS,
    };
    use loop_core::sha256_hex;
    use serde_json::json;
    use std::fs;

    fn write_manifest(dir: &std::path::Path, hash: &str) -> std::path::PathBuf {
        let stages: Vec<serde_json::Value> = [
            "assembly_build",
            "assembly_check",
            "assembly_integrity",
            "assembly_interference",
            "assembly_kinematics",
            "vehicle_fea",
            "assembly_draw",
        ]
        .iter()
        .map(|name| {
            let checks: Vec<serde_json::Value> = required_assembly_stage_checks(name)
                .unwrap()
                .into_iter()
                .map(|check| json!({"name": check, "passed": true, "detail": "ok"}))
                .collect();
            json!({"name": name, "status": "passed", "checks": checks})
        })
        .collect();
        let artifacts: Vec<serde_json::Value> = REQUIRED_ASSEMBLY_ARTIFACTS
            .iter()
            .map(|rel| {
                let target = dir.join(rel);
                fs::create_dir_all(target.parent().unwrap()).unwrap();
                let bytes = format!("artifact {rel}").into_bytes();
                fs::write(&target, &bytes).unwrap();
                json!({
                    "path": rel,
                    "media_type": "application/octet-stream",
                    "bytes": bytes.len(),
                    "sha256": sha256_hex(&bytes),
                    "stage": "test"
                })
            })
            .collect();
        let manifest = json!({
            "schema": "loop.assembly-manifest.v2",
            "passed": true,
            "overall_status": "passed",
            "skipped_stages": [],
            "violations": [],
            "input_hash": hash,
            "stages": stages,
            "artifacts": artifacts
        });
        let path = dir.join("assembly-manifest.json");
        fs::write(&path, serde_json::to_vec_pretty(&manifest).unwrap()).unwrap();
        path
    }

    #[test]
    fn finalize_verification_rejects_tampered_or_wrong_manifest() {
        let tmp = tempfile::tempdir().unwrap();
        let path = write_manifest(tmp.path(), "hash-a");
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_ok());
        assert!(verify_passing_assembly_manifest(&path, "hash-b").is_err());
        fs::write(tmp.path().join(REQUIRED_ASSEMBLY_ARTIFACTS[1]), b"tampered").unwrap();
        let err = verify_passing_assembly_manifest(&path, "hash-a").unwrap_err();
        assert!(err.contains("byte count") || err.contains("sha256"), "{err}");
    }

    #[test]
    fn finalize_verification_rejects_dropped_artifact_or_check() {
        let tmp = tempfile::tempdir().unwrap();
        let path = write_manifest(tmp.path(), "hash-a");
        let original: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&path).unwrap()).unwrap();
        let mut dropped_artifact = original.clone();
        dropped_artifact["artifacts"].as_array_mut().unwrap().pop();
        fs::write(&path, serde_json::to_vec_pretty(&dropped_artifact).unwrap()).unwrap();
        let err = verify_passing_assembly_manifest(&path, "hash-a").unwrap_err();
        assert!(err.contains("artifact set mismatch"), "{err}");
        let mut dropped_check = original.clone();
        dropped_check["stages"][3]["checks"].as_array_mut().unwrap().pop();
        fs::write(&path, serde_json::to_vec_pretty(&dropped_check).unwrap()).unwrap();
        let err = verify_passing_assembly_manifest(&path, "hash-a").unwrap_err();
        assert!(err.contains("missing required check"), "{err}");
        // A single synthetic passing check per stage is not enough.
        let mut synthetic = original.clone();
        for stage in synthetic["stages"].as_array_mut().unwrap() {
            stage["checks"] = json!([{"name": "test_check", "passed": true, "detail": "ok"}]);
        }
        fs::write(&path, serde_json::to_vec_pretty(&synthetic).unwrap()).unwrap();
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_err());
    }

    #[test]
    fn cache_returns_failed_manifest_with_violations_and_rejects_mismatch() {
        let tmp = tempfile::tempdir().unwrap();
        let path = write_manifest(tmp.path(), "hash-a");
        let mut value: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&path).unwrap()).unwrap();
        value["passed"] = json!(false);
        value["overall_status"] = json!("failed");
        value["violations"] = json!(["assembly_build: envelope too short"]);
        fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
        let cached = verify_cached_assembly_manifest(&path, "hash-a", false).unwrap();
        assert_eq!(cached["passed"], json!(false));
        assert_eq!(cached["violations"][0], json!("assembly_build: envelope too short"));
        assert!(verify_cached_assembly_manifest(&path, "hash-b", false).is_err());
        // A passing attempt can never use the weaker failed-manifest path.
        assert!(verify_cached_assembly_manifest(&path, "hash-a", true).is_err());
    }

    #[test]
    fn finalize_verification_rejects_failed_or_skipped_manifest() {
        let tmp = tempfile::tempdir().unwrap();
        let path = write_manifest(tmp.path(), "hash-a");
        let mut value: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&path).unwrap()).unwrap();
        value["passed"] = json!(false);
        fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_err());
        value["passed"] = json!(true);
        value["skipped_stages"] = json!(["vehicle_fea"]);
        fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_err());
        value["skipped_stages"] = json!([]);
        value["stages"][3]["status"] = json!("failed");
        fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_err());
        value["stages"][3]["status"] = json!("passed");
        value["stages"][3]["checks"][0]["passed"] = json!(false);
        fs::write(&path, serde_json::to_vec_pretty(&value).unwrap()).unwrap();
        assert!(verify_passing_assembly_manifest(&path, "hash-a").is_err());
    }
}
