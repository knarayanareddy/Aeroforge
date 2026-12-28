//! Agent session persistence and loop tools.
//!
//! The Rust layer owns evaluation budgets, caching, and finalization rules.
//! The agent can propose designs and read results, but it cannot mark a failed
//! design as final.

use crate::adapters::EngineConfig;
use crate::assembly::run_assembly_evaluation;
use crate::orchestrator::{
    run_evaluation_with_cam, verify_passing_manifest, CamPlanner, EngineError, EvaluationInput,
    EvaluationOptions,
};
use loop_assembly::AssemblySpec;
use loop_core::{
    design_hash, now_rfc3339, AnalysisSpec, Constraints, DesignSpec, Session, SessionAttempt,
    SessionStatus, SESSION_SCHEMA,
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
        let tmp = path.with_extension("json.tmp");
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
}
