//! Adapter process runner and artifact verifier.
//!
//! Each adapter runs as a separate process in its own job directory. The
//! runner enforces timeouts, non-zero exit failure, envelope identity, path
//! containment, symlink rejection, byte/SHA-256 checks, and a strict rule that
//! every file in the job directory is either an engine file, a copied input,
//! or an artifact declared in `result.json`.

use loop_core::{hex_encode, AdapterRequest, AdapterResult, ArtifactDescriptor};
use sha2::{Digest, Sha256};
use std::collections::{BTreeSet, HashSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};
use thiserror::Error;

pub const DEFAULT_PYTHON: &str = "/tmp/loop-tools/gate0-env/bin/python";
pub const DEFAULT_PYTHON_LIB: &str = "/tmp/loop-tools/gate0-env/lib";

#[derive(Debug, Clone)]
pub struct EngineConfig {
    pub adapter_root: PathBuf,
    pub python: PathBuf,
    pub python_lib: Option<PathBuf>,
    pub sessions_dir: PathBuf,
    pub cad_timeout: Duration,
    pub fea_timeout: Duration,
    pub draw_timeout: Duration,
    pub assembly_timeout: Duration,
    pub interference_timeout: Duration,
}

impl EngineConfig {
    /// Resolve defaults from the repository and environment.
    ///
    /// `LOOP_ADAPTER_ROOT`, `LOOP_PYTHON`, and `LOOP_PYTHON_LIB` override the
    /// adapter root and interpreter. Sessions default to
    /// `<repository>/.runs/sessions`.
    pub fn from_env() -> Self {
        let repo_root = repo_root();
        let adapter_root = std::env::var_os("LOOP_ADAPTER_ROOT")
            .map(PathBuf::from)
            .unwrap_or_else(|| repo_root.join("adapters"));
        let python = std::env::var_os("LOOP_PYTHON")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_PYTHON));
        let python_lib = match std::env::var_os("LOOP_PYTHON_LIB") {
            Some(value) if value.is_empty() => None,
            Some(value) => Some(PathBuf::from(value)),
            None => Some(PathBuf::from(DEFAULT_PYTHON_LIB)),
        };
        Self {
            adapter_root,
            python,
            python_lib,
            sessions_dir: repo_root.join(".runs").join("sessions"),
            cad_timeout: Duration::from_secs(120),
            fea_timeout: Duration::from_secs(300),
            draw_timeout: Duration::from_secs(120),
            assembly_timeout: Duration::from_secs(1800),
            interference_timeout: Duration::from_secs(1800),
        }
    }

    pub fn with_sessions_dir(&self, dir: PathBuf) -> Self {
        let mut next = self.clone();
        next.sessions_dir = dir;
        next
    }
}

pub fn repo_root() -> PathBuf {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .unwrap_or_else(|| manifest_dir.to_path_buf())
}

#[derive(Debug, Error)]
pub enum AdapterError {
    #[error("adapter {adapter} script not found: {path}")]
    ScriptMissing { adapter: String, path: PathBuf },
    #[error("adapter {adapter} timed out after {seconds:.1}s")]
    Timeout { adapter: String, seconds: f64 },
    #[error("adapter {adapter} failed to start: {message}")]
    Spawn { adapter: String, message: String },
    #[error("adapter {adapter} exited with non-zero status: {status}")]
    NonZeroExit { adapter: String, status: String },
    #[error("adapter {adapter} contract error: {message}")]
    Contract { adapter: String, message: String },
    #[error("adapter {adapter} artifact error: {message}")]
    Artifact { adapter: String, message: String },
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

impl AdapterError {
    fn contract(adapter: &str, message: impl Into<String>) -> Self {
        Self::Contract {
            adapter: adapter.to_string(),
            message: message.into(),
        }
    }

    fn artifact(adapter: &str, message: impl Into<String>) -> Self {
        Self::Artifact {
            adapter: adapter.to_string(),
            message: message.into(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct OutputArtifact {
    /// Path relative to the run directory, using forward slashes.
    pub rel_path: String,
    pub media_type: String,
    pub bytes: u64,
    pub sha256: String,
    pub stage: String,
}

#[derive(Debug, Clone)]
pub struct AdapterOutcome {
    pub result: AdapterResult,
    pub artifacts: Vec<OutputArtifact>,
    pub job_dir: PathBuf,
}

fn path_to_slash(path: &Path) -> String {
    path.components()
        .map(|component| component.as_os_str().to_string_lossy().into_owned())
        .collect::<Vec<_>>()
        .join("/")
}

/// Parse a declared artifact path. Only plain relative paths are allowed.
fn parse_relative_artifact_path(raw: &str) -> Result<PathBuf, String> {
    if raw.is_empty() || raw.len() > 512 {
        return Err("artifact path is empty or too long".into());
    }
    if raw.contains('\\') || raw.contains('\0') || raw.contains(':') {
        return Err(format!("artifact path contains an unsafe character: {raw}"));
    }
    let path = Path::new(raw);
    if path.is_absolute() {
        return Err(format!("artifact path must be relative: {raw}"));
    }
    let mut clean = PathBuf::new();
    for component in path.components() {
        match component {
            Component::Normal(part) if !part.is_empty() => clean.push(part),
            _ => return Err(format!("artifact path escapes the job directory: {raw}")),
        }
    }
    if clean.as_os_str().is_empty() {
        return Err(format!("artifact path is empty: {raw}"));
    }
    Ok(clean)
}

fn is_forbidden_root_file(rel: &Path) -> bool {
    rel.components().count() == 1
        && matches!(
            rel.to_str(),
            Some("result.json" | "request.json" | "adapter.stdout.log" | "adapter.stderr.log")
        )
}

fn sha256_file(path: &Path) -> Result<String, std::io::Error> {
    let mut file = File::open(path)?;
    let mut hasher = Sha256::new();
    let mut buffer = [0u8; 64 * 1024];
    loop {
        let read = file.read(&mut buffer)?;
        if read == 0 {
            break;
        }
        hasher.update(&buffer[..read]);
    }
    Ok(hex_encode(&hasher.finalize()))
}

/// Check every path component below `root` is a real directory/file, not a
/// symlink. Returns metadata for the final file.
fn checked_regular_file(root: &Path, rel: &Path) -> Result<fs::Metadata, String> {
    let mut current = root.to_path_buf();
    for component in rel.components() {
        current.push(component.as_os_str());
        let md = fs::symlink_metadata(&current)
            .map_err(|_| format!("artifact does not exist: {}", path_to_slash(rel)))?;
        if md.file_type().is_symlink() {
            return Err(format!(
                "artifact path uses a symlink: {}",
                path_to_slash(rel)
            ));
        }
    }
    let md = fs::symlink_metadata(&current)
        .map_err(|_| format!("artifact does not exist: {}", path_to_slash(rel)))?;
    if !md.file_type().is_file() {
        return Err(format!(
            "artifact is not a regular file: {}",
            path_to_slash(rel)
        ));
    }
    Ok(md)
}

fn collect_files(root: &Path, current: &Path, out: &mut Vec<String>) -> Result<(), String> {
    let entries = fs::read_dir(current).map_err(|err| format!("cannot read job directory: {err}"))?;
    for entry in entries {
        let entry = entry.map_err(|err| format!("cannot read job directory entry: {err}"))?;
        let file_type = entry
            .file_type()
            .map_err(|err| format!("cannot inspect job directory entry: {err}"))?;
        if file_type.is_symlink() {
            return Err(format!(
                "job directory contains a symlink: {}",
                path_to_slash(&entry.path().strip_prefix(root).unwrap_or(&entry.path()))
            ));
        }
        if file_type.is_dir() {
            collect_files(root, &entry.path(), out)?;
        } else if file_type.is_file() {
            let rel = entry
                .path()
                .strip_prefix(root)
                .map_err(|_| "job directory path escaped its root".to_string())?
                .to_path_buf();
            out.push(path_to_slash(&rel));
        }
    }
    Ok(())
}

fn validate_and_collect_artifacts(
    job_dir: &Path,
    adapter: &str,
    descriptors: &[ArtifactDescriptor],
    allowed_inputs: &HashSet<String>,
    stage: &str,
) -> Result<Vec<OutputArtifact>, AdapterError> {
    let canonical_job = fs::canonicalize(job_dir).map_err(|err| {
        AdapterError::artifact(adapter, format!("cannot canonicalize job dir: {err}"))
    })?;
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut outputs = Vec::with_capacity(descriptors.len());

    for descriptor in descriptors {
        let rel = parse_relative_artifact_path(&descriptor.path)
            .map_err(|err| AdapterError::artifact(adapter, err))?;
        let rel_slash = path_to_slash(&rel);
        if !seen.insert(rel_slash.clone()) {
            return Err(AdapterError::artifact(
                adapter,
                format!("duplicate artifact path: {rel_slash}"),
            ));
        }
        if is_forbidden_root_file(&rel) {
            return Err(AdapterError::artifact(
                adapter,
                format!("artifact path is reserved: {rel_slash}"),
            ));
        }
        if allowed_inputs.contains(&rel_slash) {
            return Err(AdapterError::artifact(
                adapter,
                format!("adapter must not re-declare a copied input as an artifact: {rel_slash}"),
            ));
        }
        if descriptor.media_type.trim().is_empty() {
            return Err(AdapterError::artifact(
                adapter,
                format!("artifact has empty media_type: {rel_slash}"),
            ));
        }
        let md = checked_regular_file(job_dir, &rel)
            .map_err(|err| AdapterError::artifact(adapter, err))?;
        let full_path = job_dir.join(&rel);
        let canonical = fs::canonicalize(&full_path).map_err(|err| {
            AdapterError::artifact(adapter, format!("cannot canonicalize {rel_slash}: {err}"))
        })?;
        if !canonical.starts_with(&canonical_job) {
            return Err(AdapterError::artifact(
                adapter,
                format!("artifact escapes job directory: {rel_slash}"),
            ));
        }
        if md.len() != descriptor.bytes {
            return Err(AdapterError::artifact(
                adapter,
                format!(
                    "artifact byte size mismatch for {rel_slash}: declared {}, actual {}",
                    descriptor.bytes,
                    md.len()
                ),
            ));
        }
        let actual_hash = sha256_file(&full_path).map_err(|err| {
            AdapterError::artifact(adapter, format!("cannot hash {rel_slash}: {err}"))
        })?;
        if actual_hash != descriptor.sha256.to_ascii_lowercase() {
            return Err(AdapterError::artifact(
                adapter,
                format!(
                    "artifact SHA-256 mismatch for {rel_slash}: declared {}, actual {actual_hash}",
                    descriptor.sha256
                ),
            ));
        }
        outputs.push(OutputArtifact {
            rel_path: format!("jobs/{stage}/{rel_slash}"),
            media_type: descriptor.media_type.clone(),
            bytes: md.len(),
            sha256: actual_hash,
            stage: stage.to_string(),
        });
    }

    // Strict job directory allowlist: engine files, copied inputs, and declared
    // artifacts only. This rejects undeclared extra files.
    let mut allowed: HashSet<String> = HashSet::from([
        "request.json".to_string(),
        "result.json".to_string(),
        "adapter.stdout.log".to_string(),
        "adapter.stderr.log".to_string(),
    ]);
    allowed.extend(allowed_inputs.iter().cloned());
    allowed.extend(seen.iter().cloned());
    let mut found = Vec::new();
    collect_files(job_dir, job_dir, &mut found)
        .map_err(|err| AdapterError::artifact(adapter, err))?;
    for rel in found {
        if !allowed.contains(&rel) {
            return Err(AdapterError::artifact(
                adapter,
                format!("undeclared extra file in job directory: {rel}"),
            ));
        }
    }
    Ok(outputs)
}

/// Run one adapter process and verify its complete result.
///
/// `copy_inputs` lists `(file_name, source_path)` pairs copied into the job
/// directory before the adapter starts. The file name must be a plain name.
pub fn run_adapter(
    config: &EngineConfig,
    run_dir: &Path,
    stage_name: &str,
    adapter: &str,
    request: &AdapterRequest,
    copy_inputs: &[(&str, &Path)],
    timeout: Duration,
) -> Result<AdapterOutcome, AdapterError> {
    if !adapter
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err(AdapterError::contract(
            adapter,
            "adapter name contains unsafe characters",
        ));
    }
    let script = config
        .adapter_root
        .join(adapter)
        .join("adapter.py");
    if !script.is_file() {
        return Err(AdapterError::ScriptMissing {
            adapter: adapter.to_string(),
            path: script,
        });
    }

    let jobs_root = run_dir.join("jobs");
    fs::create_dir_all(&jobs_root)?;
    let job_dir = jobs_root.join(stage_name);
    if job_dir.exists() {
        if fs::symlink_metadata(&job_dir)?.file_type().is_symlink() {
            return Err(AdapterError::artifact(
                adapter,
                format!("job directory is a symlink: {}", job_dir.display()),
            ));
        }
        fs::remove_dir_all(&job_dir)?;
    }
    fs::create_dir_all(&job_dir)?;

    let mut allowed_inputs = HashSet::new();
    for (name, source) in copy_inputs {
        let clean = parse_relative_artifact_path(name)
            .map_err(|err| AdapterError::contract(adapter, format!("bad input name: {err}")))?;
        if clean.components().count() != 1 {
            return Err(AdapterError::contract(
                adapter,
                format!("copied input name must be a plain file name: {name}"),
            ));
        }
        let name_str = path_to_slash(&clean);
        if allowed_inputs.contains(&name_str) {
            return Err(AdapterError::contract(
                adapter,
                format!("duplicate copied input name: {name_str}"),
            ));
        }
        if !source.is_file() {
            return Err(AdapterError::artifact(
                adapter,
                format!("input file does not exist: {}", source.display()),
            ));
        }
        fs::copy(source, job_dir.join(&clean))?;
        allowed_inputs.insert(name_str);
    }

    let request_path = job_dir.join("request.json");
    let request_bytes = serde_json::to_vec_pretty(request)?;
    fs::write(&request_path, &request_bytes)?;
    let stdout_path = job_dir.join("adapter.stdout.log");
    let stderr_path = job_dir.join("adapter.stderr.log");

    let mut command = Command::new(&config.python);
    command
        .arg(&script)
        .arg("--request")
        .arg(&request_path)
        .arg("--out")
        .arg(&job_dir)
        .current_dir(&job_dir)
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .stdin(Stdio::null())
        .stdout(Stdio::from(File::create(&stdout_path)?))
        .stderr(Stdio::from(File::create(&stderr_path)?));
    if let Some(lib) = &config.python_lib {
        if lib.exists() {
            command.env("LD_LIBRARY_PATH", lib);
        }
    }

    let mut child = command.spawn().map_err(|err| AdapterError::Spawn {
        adapter: adapter.to_string(),
        message: err.to_string(),
    })?;
    let started = Instant::now();
    let status = loop {
        match child.try_wait()? {
            Some(status) => break status,
            None => {
                if started.elapsed() >= timeout {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(AdapterError::Timeout {
                        adapter: adapter.to_string(),
                        seconds: timeout.as_secs_f64(),
                    });
                }
                thread::sleep(Duration::from_millis(25));
            }
        }
    };
    if !status.success() {
        return Err(AdapterError::NonZeroExit {
            adapter: adapter.to_string(),
            status: status.to_string(),
        });
    }

    let result_path = job_dir.join("result.json");
    let result_text = fs::read_to_string(&result_path).map_err(|err| {
        AdapterError::contract(
            adapter,
            format!("result.json is missing or unreadable after exit 0: {err}"),
        )
    })?;
    let result: AdapterResult = serde_json::from_str(&result_text).map_err(|err| {
        AdapterError::contract(adapter, format!("result.json is malformed: {err}"))
    })?;
    result
        .validate_envelope(&request.request_id, adapter)
        .map_err(|err| AdapterError::contract(adapter, err))?;

    let artifacts = validate_and_collect_artifacts(
        &job_dir,
        adapter,
        &result.artifacts,
        &allowed_inputs,
        stage_name,
    )?;

    // For a failed adapter result, a declared artifact must still be real and
    // hash-verified above. Nothing else is inferred.
    Ok(AdapterOutcome {
        result,
        artifacts,
        job_dir,
    })
}

/// Build a manifest artifact from a path on disk.
pub fn manifest_artifact_from_file(
    run_dir: &Path,
    path: &Path,
    stage: &str,
    media_type: &str,
) -> Result<loop_core::ManifestArtifact, AdapterError> {
    let md = fs::symlink_metadata(path)?;
    if md.file_type().is_symlink() || !md.file_type().is_file() {
        return Err(AdapterError::artifact(
            "manifest",
            format!("artifact is not a regular file: {}", path.display()),
        ));
    }
    let rel = path
        .strip_prefix(run_dir)
        .map_err(|_| AdapterError::artifact("manifest", "artifact is outside the run directory"))?;
    let hash = sha256_file(path)?;
    Ok(loop_core::ManifestArtifact {
        path: path_to_slash(rel),
        media_type: media_type.to_string(),
        bytes: md.len(),
        sha256: hash,
        stage: stage.to_string(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn artifact_paths_must_be_plain_relative_paths() {
        assert!(parse_relative_artifact_path("model.step").is_ok());
        assert!(parse_relative_artifact_path("raw/mesh.inp").is_ok());
        for bad in [
            "",
            "/etc/passwd",
            "../escape",
            "a/../../escape",
            "./model.step",
            "a\\b",
            "C:/x",
        ] {
            assert!(parse_relative_artifact_path(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn forbidden_root_files_are_rejected() {
        assert!(is_forbidden_root_file(Path::new("result.json")));
        assert!(is_forbidden_root_file(Path::new("request.json")));
        assert!(!is_forbidden_root_file(Path::new("raw/result.json")));
        assert!(!is_forbidden_root_file(Path::new("model.step")));
    }
}
