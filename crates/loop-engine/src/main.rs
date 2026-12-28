//! `loop-engine` CLI: evaluate one design or serve agent tools over MCP stdio.

use clap::{Parser, Subcommand};
use loop_engine::adapters::EngineConfig;
use loop_engine::mcp::{real_cam, serve_stdio};
use loop_engine::orchestrator::{
    run_evaluation, EngineError, EvaluationInput, EvaluationOptions,
};
use loop_assembly::AssemblySpec;
use loop_core::{AnalysisSpec, Constraints, DesignSpec};
use loop_engine::assembly::run_assembly_evaluation;
use loop_engine::qualification::{load_drawing_spec, run_component_qualification};
use serde::de::DeserializeOwned;
use serde_json::{json, Value};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Debug, Parser)]
#[command(
    name = "loop-engine",
    version,
    about = "Deterministic CAD/CAM/FEA loop engine for AI agents"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Subcommand)]
enum Commands {
    /// Evaluate one design through every gate and write a manifest.
    Evaluate {
        /// DesignSpec JSON file.
        #[arg(long)]
        spec: PathBuf,
        /// AnalysisSpec JSON file.
        #[arg(long)]
        analysis: PathBuf,
        /// Constraints JSON file.
        #[arg(long)]
        constraints: PathBuf,
        /// Output run directory. All artifacts and manifest.json go here.
        #[arg(long)]
        out: PathBuf,
        /// Optional drawing specification JSON file.
        #[arg(long = "drawing-spec")]
        drawing_spec: Option<PathBuf>,
        /// Skip both FEA solves, mesh convergence, and constraint checks. Result is incomplete.
        #[arg(long = "skip-fea")]
        skip_fea: bool,
        /// Skip engineering drawing generation. Result is incomplete.
        #[arg(long = "skip-draw")]
        skip_draw: bool,
        /// Skip CAM planning and simulation. Result is incomplete.
        #[arg(long = "skip-cam")]
        skip_cam: bool,
    },
    /// Evaluate one multi-part assembly through build, QA, integrity, interference, kinematics, vehicle FEA, and drawing.
    EvaluateAssembly {
        /// AssemblySpec JSON file (loop.assembly-spec.v1).
        #[arg(long)]
        spec: PathBuf,
        /// Output run directory. Artifacts and assembly-manifest.json go here.
        #[arg(long)]
        out: PathBuf,
        /// Optional assembly drawing specification JSON file.
        #[arg(long = "drawing-spec")]
        drawing_spec: Option<PathBuf>,
    },
    /// Qualify one plate component from an assembly through the full plate loop.
    QualifyComponent {
        /// AssemblySpec JSON file (loop.assembly-spec.v1).
        #[arg(long)]
        assembly: PathBuf,
        /// Plate component id inside the assembly.
        #[arg(long)]
        component: String,
        /// Output run directory. Plate manifest.json and artifacts go here.
        #[arg(long)]
        out: PathBuf,
        /// AnalysisSpec JSON file (default: schemas/examples/analysis-spec.json).
        #[arg(long)]
        analysis: Option<PathBuf>,
        /// Constraints JSON file (default: schemas/examples/constraints.json).
        #[arg(long)]
        constraints: Option<PathBuf>,
        /// Optional drawing specification JSON file.
        #[arg(long = "drawing-spec")]
        drawing_spec: Option<PathBuf>,
    },
    /// Serve newline-delimited JSON-RPC 2.0 MCP tools on stdin/stdout.
    Mcp {
        /// Session storage directory (default: <repo>/.runs/sessions).
        #[arg(long = "sessions-dir")]
        sessions_dir: Option<PathBuf>,
    },
}

fn read_json<T: DeserializeOwned>(path: &Path, label: &str) -> Result<T, String> {
    let text = fs::read_to_string(path)
        .map_err(|err| format!("cannot read {label} file {}: {err}", path.display()))?;
    serde_json::from_str(&text)
        .map_err(|err| format!("{label} file {} is not valid JSON: {err}", path.display()))
}

fn error_json(code: &str, message: &str) -> Value {
    json!({ "schema": "loop.cli-error.v1", "error": { "code": code, "message": message } })
}

fn run() -> ExitCode {
    let cli = Cli::parse();
    match cli.command {
        Commands::Evaluate {
            spec,
            analysis,
            constraints,
            out,
            drawing_spec,
            skip_fea,
            skip_draw,
            skip_cam,
        } => {
            let design: DesignSpec = match read_json(&spec, "design spec") {
                Ok(value) => value,
                Err(message) => {
                    eprintln!("{}", error_json("invalid_input", &message));
                    return ExitCode::from(1);
                }
            };
            let analysis: AnalysisSpec = match read_json(&analysis, "analysis spec") {
                Ok(value) => value,
                Err(message) => {
                    eprintln!("{}", error_json("invalid_input", &message));
                    return ExitCode::from(1);
                }
            };
            let constraints: Constraints = match read_json(&constraints, "constraints") {
                Ok(value) => value,
                Err(message) => {
                    eprintln!("{}", error_json("invalid_input", &message));
                    return ExitCode::from(1);
                }
            };
            let drawing_spec = match drawing_spec {
                Some(path) => match read_json::<Value>(&path, "drawing spec") {
                    Ok(value) => Some(value),
                    Err(message) => {
                        eprintln!("{}", error_json("invalid_input", &message));
                        return ExitCode::from(1);
                    }
                },
                None => None,
            };

            let input = EvaluationInput {
                design,
                analysis,
                constraints,
                drawing_spec,
            };
            let options = EvaluationOptions {
                skip_fea,
                skip_draw,
                skip_cam,
            };
            let config = EngineConfig::from_env();
            match run_evaluation(&config, &input, &out, options) {
                Ok(outcome) => {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&outcome.summary())
                            .unwrap_or_else(|_| "{\"error\":\"summary serialization failed\"}".into())
                    );
                    if outcome.manifest.passed {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::from(2)
                    }
                }
                Err(err) => {
                    let (code, message) = match &err {
                        EngineError::Input(message) => ("invalid_input", message.clone()),
                        EngineError::Adapter(adapter_err) => {
                            ("adapter_failure", adapter_err.to_string())
                        }
                        EngineError::Contract(message) => ("contract_violation", message.clone()),
                        EngineError::Io(io_err) => ("io_error", io_err.to_string()),
                        EngineError::Json(json_err) => ("json_error", json_err.to_string()),
                    };
                    eprintln!("{}", error_json(code, &message));
                    ExitCode::from(1)
                }
            }
        }
        Commands::EvaluateAssembly {
            spec,
            out,
            drawing_spec,
        } => {
            let spec: AssemblySpec = match read_json(&spec, "assembly spec") {
                Ok(value) => value,
                Err(message) => {
                    eprintln!("{}", error_json("invalid_input", &message));
                    return ExitCode::from(1);
                }
            };
            let drawing_spec = match drawing_spec {
                Some(path) => match load_drawing_spec(&path) {
                    Ok(value) => Some(value),
                    Err(err) => {
                        eprintln!("{}", error_json("invalid_input", &err.to_string()));
                        return ExitCode::from(1);
                    }
                },
                None => None,
            };
            let config = EngineConfig::from_env();
            match run_assembly_evaluation(&config, &spec, &out, drawing_spec) {
                Ok(outcome) => {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&outcome.summary())
                            .unwrap_or_else(|_| "{\"error\":\"summary serialization failed\"}".into())
                    );
                    if outcome.manifest.passed {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::from(2)
                    }
                }
                Err(err) => {
                    let (code, message) = match &err {
                        EngineError::Input(message) => ("invalid_input", message.clone()),
                        EngineError::Adapter(adapter_err) => {
                            ("adapter_failure", adapter_err.to_string())
                        }
                        EngineError::Contract(message) => ("contract_violation", message.clone()),
                        EngineError::Io(io_err) => ("io_error", io_err.to_string()),
                        EngineError::Json(json_err) => ("json_error", json_err.to_string()),
                    };
                    eprintln!("{}", error_json(code, &message));
                    ExitCode::from(1)
                }
            }
        }
        Commands::QualifyComponent {
            assembly,
            component,
            out,
            analysis,
            constraints,
            drawing_spec,
        } => {
            let spec: AssemblySpec = match read_json(&assembly, "assembly spec") {
                Ok(value) => value,
                Err(message) => {
                    eprintln!("{}", error_json("invalid_input", &message));
                    return ExitCode::from(1);
                }
            };
            let drawing_spec = match drawing_spec {
                Some(path) => match load_drawing_spec(&path) {
                    Ok(value) => Some(value),
                    Err(err) => {
                        eprintln!("{}", error_json("invalid_input", &err.to_string()));
                        return ExitCode::from(1);
                    }
                },
                None => None,
            };
            let config = EngineConfig::from_env();
            match run_component_qualification(
                &config,
                &spec,
                &component,
                &out,
                analysis.as_deref(),
                constraints.as_deref(),
                drawing_spec,
            ) {
                Ok(result) => {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&result.summary())
                            .unwrap_or_else(|_| "{\"error\":\"summary serialization failed\"}".into())
                    );
                    if result.outcome.manifest.passed {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::from(2)
                    }
                }
                Err(err) => {
                    let (code, message) = match &err {
                        EngineError::Input(message) => ("invalid_input", message.clone()),
                        EngineError::Adapter(adapter_err) => {
                            ("adapter_failure", adapter_err.to_string())
                        }
                        EngineError::Contract(message) => ("contract_violation", message.clone()),
                        EngineError::Io(io_err) => ("io_error", io_err.to_string()),
                        EngineError::Json(json_err) => ("json_error", json_err.to_string()),
                    };
                    eprintln!("{}", error_json(code, &message));
                    ExitCode::from(1)
                }
            }
        }
        Commands::Mcp { sessions_dir } => {
            let mut config = EngineConfig::from_env();
            if let Some(dir) = sessions_dir {
                config = config.with_sessions_dir(dir);
            }
            match serve_stdio(config, real_cam()) {
                Ok(()) => ExitCode::SUCCESS,
                Err(err) => {
                    eprintln!(
                        "{}",
                        error_json("mcp_server_error", &err.to_string())
                    );
                    ExitCode::from(1)
                }
            }
        }
    }
}

fn main() -> ExitCode {
    run()
}
