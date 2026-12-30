//! Control-layer tests with fake adapters and an injected deterministic CAM
//! planner. Real adapters are verified separately by the gate/e2e suite.

use loop_cam::{CamArtifacts, CamSettings, PlateDimensions};
use loop_core::{
    AnalysisSpec, Constraints, DesignSpec, OverallStatus, PlateParameters, StageStatus,
    ANALYSIS_SPEC_SCHEMA, CONSTRAINTS_SCHEMA, DESIGN_SPEC_SCHEMA, MATERIAL_STEEL_1018,
};
use loop_engine::adapters::{AdapterError, EngineConfig};
use loop_engine::mcp::{handle_jsonrpc, tool_definitions};
use loop_engine::orchestrator::{
    run_evaluation_with_cam, CamPlanner, EngineError, EvaluationInput, EvaluationOptions,
};
use loop_engine::session::ToolServer;
use serde_json::{json, Value};
use std::collections::BTreeSet;
use std::fs;
use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tempfile::tempdir;

const FAKE_ADAPTER: &str = r#"#!/usr/bin/env python3
import argparse, hashlib, json, math, pathlib, sys, time

parser = argparse.ArgumentParser()
parser.add_argument("--request", required=True)
parser.add_argument("--out", required=True)
args = parser.parse_args()

req = json.loads(pathlib.Path(args.request).read_text())
out = pathlib.Path(args.out)
out.mkdir(parents=True, exist_ok=True)
adapter = req["adapter"]
inp = req.get("input", {})
behavior_path = pathlib.Path(__file__).resolve().parents[1] / "behavior.json"
behavior = json.loads(behavior_path.read_text()) if behavior_path.exists() else {}

if behavior.get("sleep") and behavior.get("sleep_adapter", adapter) == adapter:
    time.sleep(float(behavior["sleep"]))
if behavior.get("crash_adapter") == adapter:
    sys.exit(3)

arts = []

def add_art(name, data, media):
    p = out / name
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(data)
    arts.append({
        "path": name,
        "media_type": media,
        "bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
    })

def finish(status, engine, summary):
    if behavior.get("missing_artifact_adapter") == adapter:
        arts.append({"path": "missing.bin", "media_type": "application/octet-stream", "bytes": 10, "sha256": "0" * 64})
    if behavior.get("hash_mismatch_adapter") == adapter and arts:
        arts[0]["sha256"] = "0" * 64
    if behavior.get("path_escape_adapter") == adapter:
        arts.append({"path": "../escape.txt", "media_type": "text/plain", "bytes": 0, "sha256": "0" * 64})
    err = None
    if status == "failed":
        err = {"code": "fake_failure", "message": behavior.get("fail_message", "simulated stage failure")}
    result = {
        "schema": "loop.adapter-result.v1",
        "request_id": req["request_id"],
        "adapter": adapter,
        "status": status,
        "engine": engine,
        "summary": summary,
        "artifacts": arts,
        "error": err,
    }
    (out / "result.json").write_text(json.dumps(result, indent=2))
    if behavior.get("extra_undeclared_adapter") == adapter:
        (out / "extra-undeclared.txt").write_text("not declared")

if adapter == "cad_build":
    add_art("model.step", b"ISO-10303-21;\nFAKE STEP FOR CONTROL TESTS;\nEND-ISO-10303-21;\n", "model/step")
    add_art("build-meta.json", json.dumps({"schema": "loop.build-meta.v1", "template": "mounting_plate"}).encode(), "application/json")
    finish("failed" if behavior.get("cad_build_fail") else "passed",
           {"name": "fake-cad", "version": "1.0"}, {"note": "fake build"})

elif adapter == "cad_check":
    spec = inp["design_spec"]
    p = spec["parameters"]
    L, W, T = p["length_m"], p["width_m"], p["thickness_m"]
    R, D, E = p["corner_radius_m"], p["hole_diameter_m"], p["hole_inset_m"]
    rounded_area = L * W - (4.0 - math.pi) * R * R
    hole_area = 4.0 * math.pi * (D / 2.0) ** 2
    vol = (rounded_area - hole_area) * T
    mass = vol * 7850.0
    fail = bool(behavior.get("cad_check_fail"))
    qa = {
        "schema": "loop.geometry-qa.v1",
        "passed": not fail,
        "checks": {
            "valid_solid": not fail,
            "single_solid": not fail,
            "bounds_match": not fail,
            "volume_match": not fail,
            "mass_match": not fail,
            "holes_match": not fail,
            "fillets_match": not fail,
        },
        "expected": {"bounds_mm": {"x": [0, L * 1000], "y": [0, W * 1000], "z": [0, T * 1000]},
                     "volume_m3": vol, "mass_kg": mass, "hole_count": 4,
                     "hole_diameter_m": D, "corner_radius_m": R},
        "measured": {
            "bounds_mm": {"x": [0, L * 1000], "y": [0, W * 1000], "z": [0, T * 1000]},
            "volume_m3": vol, "mass_kg": mass, "surface_area_m2": 0.0,
            "hole_count": 4,
            "hole_diameters_m": [D, D, D, D],
            "hole_centers_mm": [[E * 1000, E * 1000], [(L - E) * 1000, E * 1000],
                                [(L - E) * 1000, (W - E) * 1000], [E * 1000, (W - E) * 1000]],
            "corner_fillet_count": 4,
        },
        "errors": [] if not fail else ["fake geometry failure"],
    }
    add_art("geometry-qa.json", json.dumps(qa, indent=2).encode(), "application/json")
    finish("failed" if fail else "passed", {"name": "fake-cad-check", "version": "1.0"},
           {"passed": not fail, "volume_m3": vol, "mass_kg": mass})

elif adapter == "fea_solve":
    level = inp["mesh_level"]
    stress = float(behavior.get("stress_pa", 100.0e6 if level == "coarse" else 101.0e6))
    defl = float(behavior.get("coarse_deflection_m", 0.0005)) if level == "coarse" else float(behavior.get("fine_deflection_m", 0.000505))
    if behavior.get("mesh_diverge"):
        defl = 0.00065 if level == "fine" else 0.0005
    reaction_error = float(behavior.get("reaction_error_pct", 0.0))
    yield_pa = 370.0e6
    fea = {
        "schema": "loop.fea-result.v1",
        "solver": "fake-fea",
        "solver_version": "1.0",
        "mesh_level": level,
        "status": "solved",
        "converged": True,
        "max_von_mises_pa": stress,
        "max_deflection_m": defl,
        "safety_factor": yield_pa / stress,
        "applied_force_n": 500.0,
        "reaction_force_n": 500.0 * (1.0 - reaction_error / 100.0),
        "reaction_balance_error_pct": reaction_error,
        "mesh": {"nodes": 1000 if level == "coarse" else 4000, "elements": 500 if level == "coarse" else 2000,
                 "element_type": "C3D10", "target_size_mm": 8.0 if level == "coarse" else 5.0},
        "warnings": [],
    }
    add_art("fea-result.json", json.dumps(fea, indent=2).encode(), "application/json")
    finish("failed" if behavior.get("fea_fail") else "passed", {"name": "fake-fea", "version": "1.0"},
           {"max_von_mises_pa": stress, "max_deflection_m": defl, "safety_factor": yield_pa / stress})

elif adapter == "draw":
    add_art("drawing.svg", b"<svg xmlns='http://www.w3.org/2000/svg'><text>fake</text></svg>", "image/svg+xml")
    add_art("drawing.dxf", b"0\nSECTION\n2\nHEADER\n0\nENDSEC\n0\nEOF\n", "application/dxf")
    add_art("drawing.pdf", b"%PDF-1.4\n% fake drawing for control tests\n%%EOF\n", "application/pdf")
    add_art("drawing.json", json.dumps({"schema": "loop.drawing.v1", "title": "FAKE"}).encode(), "application/json")
    finish("failed" if behavior.get("draw_fail") else "passed", {"name": "fake-draw", "version": "1.0"},
           {"dimension_count": 4})

else:
    sys.exit(5)
"#;

struct FakeCam {
    passed: bool,
}

impl CamPlanner for FakeCam {
    fn plan(
        &self,
        _plate: &PlateDimensions,
        _settings: &CamSettings,
    ) -> Result<CamArtifacts, String> {
        Ok(CamArtifacts {
            passed: self.passed,
            gcode: "%\nG21\nG90\nG94\nG0 Z5.000\nM5\nM30\n%\n".to_string(),
            plan: json!({
                "schema": "loop.cam-plan.v1",
                "passed": self.passed,
                "checks": {"stock_removal": self.passed, "collision_free": self.passed},
                "review": {
                    "human_review_required": true,
                    "human_review_status": "pending",
                    "cut_authorized": false
                }
            }),
            simulation: json!({
                "schema": "loop.stock-simulation.v1",
                "passed": self.passed,
                "review": {
                    "human_review_required": true,
                    "human_review_status": "pending",
                    "cut_authorized": false
                }
            }),
            violations: if self.passed {
                vec![]
            } else {
                vec!["simulated collision".to_string()]
            },
            operations: 2,
            tools: 2,
            estimated_cut_length_mm: 100.0,
        })
    }
}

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
        description: "Clamp the x=0 short face and load the centre of the x=L short end.".into(),
        fixed_face: "x_min".into(),
        force_vector_n: [0.0, 0.0, -500.0],
        mesh_levels: vec!["coarse".into(), "fine".into()],
    }
}

fn good_constraints(max_iterations: u32) -> Constraints {
    Constraints {
        schema: CONSTRAINTS_SCHEMA.into(),
        min_safety_factor: 2.0,
        max_deflection_m: 0.001,
        max_mass_kg: None,
        max_mesh_change_pct: 5.0,
        max_iterations,
    }
}

fn good_input() -> EvaluationInput {
    EvaluationInput {
        design: good_design(),
        analysis: good_analysis(),
        constraints: good_constraints(6),
        drawing_spec: None,
    }
}

fn config_for(root: &Path, behavior: Value) -> EngineConfig {
    let adapters = root.join("adapters");
    for name in ["cad_build", "cad_check", "fea_solve", "draw"] {
        let dir = adapters.join(name);
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("adapter.py"), FAKE_ADAPTER).unwrap();
    }
    fs::write(
        adapters.join("behavior.json"),
        serde_json::to_vec_pretty(&behavior).unwrap(),
    )
    .unwrap();
    EngineConfig {
        adapter_root: adapters,
        python: PathBuf::from("/usr/bin/python3"),
        python_lib: None,
        sessions_dir: root.join("sessions"),
        cad_timeout: Duration::from_secs(5),
        fea_timeout: Duration::from_secs(5),
        draw_timeout: Duration::from_secs(5),
        assembly_timeout: Duration::from_secs(60),
        interference_timeout: Duration::from_secs(600),
    }
}

use std::path::PathBuf;

fn stage<'a>(
    outcome: &'a loop_engine::orchestrator::EvaluationOutcome,
    name: &str,
) -> &'a loop_core::StageResult {
    outcome
        .manifest
        .stages
        .iter()
        .find(|stage| stage.name == name)
        .unwrap_or_else(|| panic!("missing stage {name}"))
}

#[test]
fn full_chain_passes_and_manifest_hashes_all_artifacts() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let out = tmp.path().join("run");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();

    assert!(outcome.manifest.passed);
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Passed);
    assert_eq!(outcome.manifest.schema, "loop.manifest.v1");
    assert!(outcome.manifest.violations.is_empty());
    assert!(outcome.manifest.skipped_stages.is_empty());
    let names: Vec<&str> = outcome
        .manifest
        .stages
        .iter()
        .map(|stage| stage.name.as_str())
        .collect();
    assert_eq!(
        names,
        vec![
            "cad_build",
            "cad_check",
            "fea_coarse",
            "fea_fine",
            "mesh_convergence",
            "constraints",
            "draw",
            "cam"
        ]
    );
    assert!(outcome
        .manifest
        .stages
        .iter()
        .all(|stage| stage.status == StageStatus::Passed));

    let convergence = outcome.manifest.mesh_convergence.as_ref().unwrap();
    assert!(convergence.passed);
    assert!(convergence.deflection_change_pct <= 5.0);
    assert!(convergence.stress_change_pct <= 5.0);
    assert!(outcome.manifest.metrics.safety_factor.unwrap() > 3.6);
    assert_eq!(outcome.manifest.metrics.cam_passed, Some(true));
    assert_eq!(outcome.manifest.constraint_checks.len(), 5);

    let paths: BTreeSet<&str> = outcome
        .manifest
        .artifacts
        .iter()
        .map(|artifact| artifact.path.as_str())
        .collect();
    for required in [
        "jobs/cad_build/model.step",
        "jobs/cad_check/geometry-qa.json",
        "jobs/fea_coarse/fea-result.json",
        "jobs/fea_fine/fea-result.json",
        "jobs/draw/drawing.svg",
        "jobs/draw/drawing.dxf",
        "jobs/draw/drawing.pdf",
        "jobs/draw/drawing.json",
        "jobs/cam/part.gcode",
        "jobs/cam/cam-plan.json",
        "jobs/cam/stock-simulation.json",
    ] {
        assert!(paths.contains(required), "missing artifact {required}");
    }
    for artifact in &outcome.manifest.artifacts {
        let file = out.join(&artifact.path);
        assert!(file.is_file(), "artifact missing on disk: {}", artifact.path);
        assert_eq!(
            fs::metadata(&file).unwrap().len(),
            artifact.bytes,
            "byte size mismatch for {}",
            artifact.path
        );
    }
    assert!(outcome.manifest_path.is_file());
    let on_disk: Value =
        serde_json::from_str(&fs::read_to_string(&outcome.manifest_path).unwrap()).unwrap();
    assert_eq!(on_disk["schema"], "loop.manifest.v1");
    assert_eq!(on_disk["passed"], true);
    assert_eq!(on_disk["overall_status"], "passed");
    assert!(on_disk["engines"]
        .as_array()
        .unwrap()
        .iter()
        .any(|engine| engine["name"] == "fake-cad"));
    let summary = outcome.summary();
    assert_eq!(summary["passed"], true);
    assert_eq!(summary["status"], "passed");
}

#[test]
fn constraint_failure_still_writes_full_manifest_and_runs_later_stages() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"stress_pa": 250_000_000.0}));
    let out = tmp.path().join("run");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();

    assert!(!outcome.manifest.passed);
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Failed);
    assert_eq!(stage(&outcome, "constraints").status, StageStatus::Failed);
    assert_eq!(stage(&outcome, "fea_coarse").status, StageStatus::Passed);
    assert_eq!(stage(&outcome, "fea_fine").status, StageStatus::Passed);
    assert_eq!(stage(&outcome, "draw").status, StageStatus::Passed);
    assert_eq!(stage(&outcome, "cam").status, StageStatus::Passed);
    assert!(outcome
        .manifest
        .violations
        .iter()
        .any(|violation| violation.contains("constraints: safety_factor")));
    assert!(outcome.manifest.metrics.safety_factor.unwrap() < 2.0);
    assert!(outcome.manifest_path.is_file());
    assert!(out.join("jobs/cam/part.gcode").is_file());
}

#[test]
fn mesh_divergence_fails_convergence_gate() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"mesh_diverge": true}));
    let out = tmp.path().join("run");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();

    assert!(!outcome.manifest.passed);
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Failed);
    let convergence_stage = stage(&outcome, "mesh_convergence");
    assert_eq!(convergence_stage.status, StageStatus::Failed);
    assert!(convergence_stage
        .checks
        .iter()
        .any(|check| check.name == "deflection_change" && !check.passed));
    let convergence = outcome.manifest.mesh_convergence.as_ref().unwrap();
    assert!(!convergence.passed);
    assert!(convergence.deflection_change_pct > 5.0);
    assert_eq!(stage(&outcome, "constraints").status, StageStatus::Passed);
    assert!(outcome
        .manifest
        .violations
        .iter()
        .any(|violation| violation.contains("mesh_convergence")));
}

#[test]
fn reaction_balance_failure_and_mass_limit_are_constraint_failures() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"reaction_error_pct": 3.0}));
    let out = tmp.path().join("reaction");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    let constraints = stage(&outcome, "constraints");
    assert_eq!(constraints.status, StageStatus::Failed);
    assert!(constraints
        .checks
        .iter()
        .any(|check| check.name == "coarse_reaction_balance" && !check.passed));
    assert!(constraints
        .checks
        .iter()
        .any(|check| check.name == "fine_reaction_balance" && !check.passed));

    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let mut input = good_input();
    input.constraints.max_mass_kg = Some(0.01);
    let out = tmp.path().join("mass");
    let outcome = run_evaluation_with_cam(
        &config,
        &input,
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    let constraints = stage(&outcome, "constraints");
    assert_eq!(constraints.status, StageStatus::Failed);
    assert!(constraints
        .checks
        .iter()
        .any(|check| check.name == "mass" && !check.passed));
}

#[test]
fn skip_flags_produce_incomplete_not_passed() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let out = tmp.path().join("skip-fea");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions {
            skip_fea: true,
            skip_draw: false,
            skip_cam: false,
        },
        &FakeCam { passed: true },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Incomplete);
    assert_eq!(
        outcome.manifest.skipped_stages,
        vec!["fea_coarse", "fea_fine", "mesh_convergence", "constraints"]
    );
    assert!(outcome.manifest.constraint_checks.is_empty());
    assert_eq!(stage(&outcome, "draw").status, StageStatus::Passed);
    assert_eq!(stage(&outcome, "cam").status, StageStatus::Passed);
    assert!(outcome.manifest_path.is_file());

    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let out = tmp.path().join("skip-all-later");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions {
            skip_fea: true,
            skip_draw: true,
            skip_cam: true,
        },
        &FakeCam { passed: true },
    )
    .unwrap();
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Incomplete);
    assert!(!outcome.manifest.passed);
    assert_eq!(outcome.manifest.skipped_stages.len(), 6);
    assert!(outcome
        .manifest
        .artifacts
        .iter()
        .all(|artifact| !artifact.path.starts_with("jobs/cam/")));
}

#[test]
fn cad_check_failure_blocks_downstream_stages_without_running_them() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"cad_check_fail": true}));
    let out = tmp.path().join("run");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    assert_eq!(outcome.manifest.overall_status, OverallStatus::Failed);
    assert_eq!(stage(&outcome, "cad_build").status, StageStatus::Passed);
    assert_eq!(stage(&outcome, "cad_check").status, StageStatus::Failed);
    for name in [
        "fea_coarse",
        "fea_fine",
        "mesh_convergence",
        "constraints",
        "draw",
        "cam",
    ] {
        let blocked = stage(&outcome, name);
        assert_eq!(blocked.status, StageStatus::Failed, "{name}");
        assert!(blocked
            .checks
            .iter()
            .any(|check| check.name == "prerequisite" && !check.passed));
    }
    assert!(!out.join("jobs/fea_coarse").exists());
    assert!(!out.join("jobs/draw").exists());
    assert!(!out.join("jobs/cam").exists());
}

#[test]
fn adapter_contract_failures_are_technical_errors() {
    let cases = [
        ("crash_adapter", "cad_build"),
        ("missing_artifact_adapter", "cad_build"),
        ("hash_mismatch_adapter", "cad_build"),
        ("extra_undeclared_adapter", "cad_build"),
        ("path_escape_adapter", "cad_build"),
        ("missing_artifact_adapter", "fea_solve"),
        ("extra_undeclared_adapter", "draw"),
    ];
    for (key, adapter) in cases {
        let tmp = tempdir().unwrap();
        let config = config_for(tmp.path(), json!({ key: adapter }));
        let out = tmp.path().join("run");
        let result = run_evaluation_with_cam(
            &config,
            &good_input(),
            &out,
            EvaluationOptions::default(),
            &FakeCam { passed: true },
        );
        match result {
            Err(EngineError::Adapter(_)) => {}
            Err(other) => panic!("{key}/{adapter}: expected adapter error, got {other:?}"),
            Ok(_) => panic!("{key}/{adapter}: expected technical error, got success"),
        }
        assert!(!out.join("manifest.json").exists(), "{key}/{adapter}");
    }
}

#[test]
fn missing_result_and_nonzero_exit_are_technical_errors() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"crash_adapter": "cad_check"}));
    let out = tmp.path().join("run");
    let err = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap_err();
    match err {
        EngineError::Adapter(AdapterError::NonZeroExit { adapter, .. }) => {
            assert_eq!(adapter, "cad_check");
        }
        other => panic!("unexpected error: {other:?}"),
    }
}

#[test]
fn timeout_kills_the_adapter_and_returns_technical_error() {
    let tmp = tempdir().unwrap();
    let mut config = config_for(
        tmp.path(),
        json!({"sleep": 2.0, "sleep_adapter": "cad_build"}),
    );
    config.cad_timeout = Duration::from_millis(250);
    let out = tmp.path().join("run");
    let started = Instant::now();
    let err = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap_err();
    let elapsed = started.elapsed();
    assert!(elapsed < Duration::from_secs(2), "timeout took {elapsed:?}");
    match err {
        EngineError::Adapter(AdapterError::Timeout { adapter, .. }) => {
            assert_eq!(adapter, "cad_build");
        }
        other => panic!("unexpected error: {other:?}"),
    }
    assert!(!out.join("manifest.json").exists());
}

#[test]
fn adapter_failed_status_is_a_gate_failure_and_cam_failure_is_a_manifest_failure() {
    // cad_build returning status=failed is a completed gate failure (exit 2
    // semantics), not a technical error.
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"cad_build_fail": true}));
    let out = tmp.path().join("build-fail");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    assert_eq!(stage(&outcome, "cad_build").status, StageStatus::Failed);
    assert!(outcome.manifest_path.is_file());

    // CAM checks failing is also a completed failed manifest, with CAM audit
    // files present but the overall result failed.
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let out = tmp.path().join("cam-fail");
    let outcome = run_evaluation_with_cam(
        &config,
        &good_input(),
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: false },
    )
    .unwrap();
    assert!(!outcome.manifest.passed);
    assert_eq!(stage(&outcome, "cam").status, StageStatus::Failed);
    assert_eq!(outcome.manifest.metrics.cam_passed, Some(false));
    assert!(outcome.manifest_path.is_file());
    assert!(outcome
        .manifest
        .artifacts
        .iter()
        .any(|artifact| artifact.path == "jobs/cam/cam-plan.json"));
}

#[test]
fn invalid_inputs_are_rejected_before_any_adapter_runs() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let out = tmp.path().join("run");
    let mut input = good_input();
    input.design.parameters.hole_count = 5;
    let err = run_evaluation_with_cam(
        &config,
        &input,
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap_err();
    assert!(matches!(err, EngineError::Input(_)));
    assert!(!out.exists());

    let mut input = good_input();
    input.analysis.force_vector_n = [0.0, 0.0, 500.0];
    let err = run_evaluation_with_cam(
        &config,
        &input,
        &out,
        EvaluationOptions::default(),
        &FakeCam { passed: true },
    )
    .unwrap_err();
    assert!(matches!(err, EngineError::Input(_)));
}

fn tool_call(server: &ToolServer, name: &str, arguments: Value) -> (Value, bool) {
    let request = json!({
        "jsonrpc": "2.0",
        "id": 7,
        "method": "tools/call",
        "params": {"name": name, "arguments": arguments}
    });
    let response = handle_jsonrpc(server, &request).expect("tool call must respond");
    let result = &response["result"];
    let is_error = result["isError"].as_bool().expect("isError");
    let text = result["content"][0]["text"].as_str().expect("content text");
    (serde_json::from_str(text).expect("tool result JSON"), is_error)
}

fn start_args(max_iterations: u32) -> Value {
    json!({
        "constraints": good_constraints(max_iterations),
        "analysis_spec": good_analysis(),
    })
}

#[test]
fn mcp_protocol_lists_tools_and_handles_notifications_and_errors() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let server = ToolServer::new(config, Arc::new(FakeCam { passed: true }));

    let init = handle_jsonrpc(
        &server,
        &json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-03-26"}}),
    )
    .unwrap();
    assert_eq!(init["result"]["protocolVersion"], "2025-03-26");
    assert_eq!(init["result"]["serverInfo"]["name"], "loop-engine");
    assert!(init["result"]["capabilities"]["tools"].is_object());

    assert!(handle_jsonrpc(
        &server,
        &json!({"jsonrpc": "2.0", "method": "notifications/initialized"})
    )
    .is_none());

    let list = handle_jsonrpc(&server, &json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})).unwrap();
    let names: BTreeSet<String> = list["result"]["tools"]
        .as_array()
        .unwrap()
        .iter()
        .map(|tool| tool["name"].as_str().unwrap().to_string())
        .collect();
    assert_eq!(
        names,
        BTreeSet::from([
            "start_session".to_string(),
            "evaluate_design".to_string(),
            "get_session".to_string(),
            "finalize_design".to_string(),
            "start_assembly_session".to_string(),
            "evaluate_assembly_design".to_string(),
            "get_assembly_session".to_string(),
            "finalize_assembly".to_string(),
            "evaluate_assembly".to_string()
        ])
    );
    assert_eq!(tool_definitions().as_array().unwrap().len(), 9);

    let unknown = handle_jsonrpc(
        &server,
        &json!({"jsonrpc": "2.0", "id": 3, "method": "no/such/method"}),
    )
    .unwrap();
    assert_eq!(unknown["error"]["code"], -32601);

    let (error_body, is_error) = tool_call(&server, "start_session", json!({"constraints": good_constraints(2)}));
    assert!(is_error);
    assert_eq!(error_body["error"]["code"], "invalid_arguments");
}

#[test]
fn mcp_session_lifecycle_cache_and_finalize_rules() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let server = ToolServer::new(config.clone(), Arc::new(FakeCam { passed: true }));

    let (session, is_error) = tool_call(&server, "start_session", start_args(2));
    assert!(!is_error, "{session}");
    let session_id = session["session_id"].as_str().unwrap().to_string();
    assert_eq!(session["status"], "open");
    assert_eq!(session["remaining_attempts"], 2);

    let (first, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error, "{first}");
    assert_eq!(first["cached"], false);
    assert_eq!(first["attempt"], 1);
    assert_eq!(first["session_status"], "passed");
    assert_eq!(first["remaining_attempts"], 1);
    assert_eq!(first["manifest"]["passed"], true);
    let manifest_path = first["manifest_path"].as_str().unwrap().to_string();
    assert!(Path::new(&manifest_path).is_file());

    // Repeating the exact design hits cache: no attempt spent, no second run.
    let (second, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error, "{second}");
    assert_eq!(second["cached"], true);
    assert_eq!(second["attempt"], 1);
    assert_eq!(second["remaining_attempts"], 1);
    assert_eq!(second["manifest"]["passed"], true);
    let runs_dir = config.sessions_dir.join(&session_id).join("runs");
    assert!(runs_dir.join("attempt-01").is_dir());
    assert!(!runs_dir.join("attempt-02").exists());

    let (record, is_error) = tool_call(&server, "get_session", json!({"session_id": session_id}));
    assert!(!is_error);
    assert_eq!(record["history"].as_array().unwrap().len(), 1);
    assert_eq!(record["status"], "passed");

    let (finalized, is_error) = tool_call(
        &server,
        "finalize_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error, "{finalized}");
    assert_eq!(finalized["finalized"], true);
    assert_eq!(finalized["manifest"]["passed"], true);
    assert_eq!(finalized["manifest"]["schema"], "loop.manifest.v1");

    // A different, never-evaluated design cannot be finalized.
    let mut other = good_design();
    other.parameters.thickness_m = 0.007;
    let (bad, is_error) = tool_call(
        &server,
        "finalize_design",
        json!({"session_id": session_id, "design_spec": other}),
    );
    assert!(is_error);
    assert_eq!(bad["error"]["code"], "no_passing_evaluation");

    // A finalized session accepts cached reads of the same design but rejects
    // a new design.
    let (cached_after_final, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error);
    assert_eq!(cached_after_final["cached"], true);
    let (new_after_final, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": other}),
    );
    assert!(is_error);
    assert_eq!(new_after_final["error"]["code"], "session_finalized");
}

#[test]
fn mcp_budget_exhaustion_cache_and_invalid_design_do_not_burn_attempts() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({"stress_pa": 250_000_000.0}));
    let server = ToolServer::new(config, Arc::new(FakeCam { passed: true }));

    let (session, _) = tool_call(&server, "start_session", start_args(1));
    let session_id = session["session_id"].as_str().unwrap().to_string();

    // Invalid design returns an error and leaves the attempt budget untouched.
    let mut invalid = good_design();
    invalid.parameters.hole_count = 5;
    let (error_body, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": invalid}),
    );
    assert!(is_error);
    assert_eq!(error_body["error"]["code"], "invalid_design");
    let (record, _) = tool_call(&server, "get_session", json!({"session_id": session_id}));
    assert_eq!(record["remaining_attempts"], 1);
    assert_eq!(record["history"].as_array().unwrap().len(), 0);

    // One real evaluation fails constraints and exhausts the one-attempt budget.
    let (first, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error, "{first}");
    assert_eq!(first["manifest"]["passed"], false);
    assert_eq!(first["session_status"], "exhausted");
    assert_eq!(first["remaining_attempts"], 0);
    assert!(first["manifest"]["violations"]
        .as_array()
        .unwrap()
        .iter()
        .any(|violation| violation.as_str().unwrap().contains("constraints")));

    // Repeating the failed design still returns cache even at zero budget.
    let (cached, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(!is_error);
    assert_eq!(cached["cached"], true);
    assert_eq!(cached["session_status"], "exhausted");

    // A new design is denied; a failed design cannot be finalized.
    let mut other = good_design();
    other.parameters.thickness_m = 0.007;
    let (budget_error, is_error) = tool_call(
        &server,
        "evaluate_design",
        json!({"session_id": session_id, "design_spec": other}),
    );
    assert!(is_error);
    assert_eq!(budget_error["error"]["code"], "iteration_budget_exhausted");
    let (finalize_error, is_error) = tool_call(
        &server,
        "finalize_design",
        json!({"session_id": session_id, "design_spec": good_design()}),
    );
    assert!(is_error);
    assert_eq!(finalize_error["error"]["code"], "no_passing_evaluation");

    // Unknown session id is a tool error, not a panic.
    let (missing, is_error) = tool_call(
        &server,
        "get_session",
        json!({"session_id": "00000000-0000-4000-8000-000000000000"}),
    );
    assert!(is_error);
    assert_eq!(missing["error"]["code"], "session_not_found");
    let (bad_id, is_error) = tool_call(&server, "get_session", json!({"session_id": "../etc"}));
    assert!(is_error);
    assert_eq!(bad_id["error"]["code"], "invalid_session_id");
}

#[test]
fn mcp_binary_serves_initialize_and_tools_list_over_stdio() {
    let tmp = tempdir().unwrap();
    let sessions = tmp.path().join("sessions");
    let mut child = Command::new(env!("CARGO_BIN_EXE_loop-engine"))
        .arg("mcp")
        .arg("--sessions-dir")
        .arg(&sessions)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let stdin = child.stdin.as_mut().unwrap();
        writeln!(
            stdin,
            "{}",
            json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-03-26"}})
        )
        .unwrap();
        writeln!(
            stdin,
            "{}",
            json!({"jsonrpc": "2.0", "method": "notifications/initialized"})
        )
        .unwrap();
        writeln!(
            stdin,
            "{}",
            json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        )
        .unwrap();
    }
    drop(child.stdin.take());
    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let lines: Vec<Value> = String::from_utf8(output.stdout)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    assert_eq!(lines.len(), 2);
    assert_eq!(lines[0]["id"], 1);
    assert_eq!(lines[0]["result"]["serverInfo"]["name"], "loop-engine");
    assert_eq!(lines[1]["id"], 2);
    assert_eq!(lines[1]["result"]["tools"].as_array().unwrap().len(), 9);
}

#[test]
fn mcp_assembly_session_start_get_and_unpassable_finalize() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let server = ToolServer::new(config, Arc::new(FakeCam { passed: true }));
    let spec_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../schemas/examples/assemblies/bicycle.json");
    let spec: Value = serde_json::from_str(&fs::read_to_string(spec_path).unwrap()).unwrap();

    // Bad budget and extra arguments fail closed before creating a session.
    let (bad_budget, is_error) = tool_call(
        &server,
        "start_assembly_session",
        json!({"max_iterations": 0}),
    );
    assert!(is_error);
    assert_eq!(bad_budget["error"]["code"], "invalid_arguments");
    let (bad_extra, is_error) = tool_call(
        &server,
        "start_assembly_session",
        json!({"assembly_spec": spec}),
    );
    assert!(is_error);
    assert_eq!(bad_extra["error"]["code"], "invalid_arguments");

    let (session, is_error) = tool_call(
        &server,
        "start_assembly_session",
        json!({"max_iterations": 2}),
    );
    assert!(!is_error, "{session}");
    assert_eq!(session["schema"], "loop.assembly-session.v1");
    assert_eq!(session["status"], "open");
    assert_eq!(session["remaining_attempts"], 2);
    let session_id = session["session_id"].as_str().unwrap().to_string();

    let (record, is_error) = tool_call(
        &server,
        "get_assembly_session",
        json!({"session_id": session_id}),
    );
    assert!(!is_error, "{record}");
    assert_eq!(record["history"].as_array().unwrap().len(), 0);

    let (finalize_error, is_error) = tool_call(
        &server,
        "finalize_assembly",
        json!({"session_id": session_id, "assembly_spec": spec}),
    );
    assert!(is_error);
    assert_eq!(finalize_error["error"]["code"], "no_passing_evaluation");

    let (bad_id, is_error) = tool_call(
        &server,
        "get_assembly_session",
        json!({"session_id": "../etc"}),
    );
    assert!(is_error);
    assert_eq!(bad_id["error"]["code"], "invalid_session_id");
}

#[test]
fn cli_incomplete_is_exit_2_and_invalid_input_is_exit_1() {
    let tmp = tempdir().unwrap();
    let config = config_for(tmp.path(), json!({}));
    let spec = tmp.path().join("design.json");
    let analysis = tmp.path().join("analysis.json");
    let constraints = tmp.path().join("constraints.json");
    fs::write(&spec, serde_json::to_vec_pretty(&good_design()).unwrap()).unwrap();
    fs::write(&analysis, serde_json::to_vec_pretty(&good_analysis()).unwrap()).unwrap();
    fs::write(&constraints, serde_json::to_vec_pretty(&good_constraints(6)).unwrap()).unwrap();
    let out = tmp.path().join("run-incomplete");
    let output = Command::new(env!("CARGO_BIN_EXE_loop-engine"))
        .arg("evaluate")
        .arg("--spec")
        .arg(&spec)
        .arg("--analysis")
        .arg(&analysis)
        .arg("--constraints")
        .arg(&constraints)
        .arg("--out")
        .arg(&out)
        .arg("--skip-fea")
        .arg("--skip-draw")
        .arg("--skip-cam")
        .env("LOOP_ADAPTER_ROOT", &config.adapter_root)
        .env("LOOP_PYTHON", "/usr/bin/python3")
        .env("LOOP_PYTHON_LIB", "")
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(2), "stderr: {}", String::from_utf8_lossy(&output.stderr));
    let summary: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(summary["status"], "incomplete");
    assert_eq!(summary["passed"], false);
    assert!(out.join("manifest.json").is_file());

    // Invalid design input is a technical/input error: exit 1, no manifest.
    let mut bad = good_design();
    bad.parameters.hole_count = 5;
    fs::write(&spec, serde_json::to_vec_pretty(&bad).unwrap()).unwrap();
    let out_bad = tmp.path().join("run-bad");
    let output = Command::new(env!("CARGO_BIN_EXE_loop-engine"))
        .arg("evaluate")
        .arg("--spec")
        .arg(&spec)
        .arg("--analysis")
        .arg(&analysis)
        .arg("--constraints")
        .arg(&constraints)
        .arg("--out")
        .arg(&out_bad)
        .env("LOOP_ADAPTER_ROOT", &config.adapter_root)
        .env("LOOP_PYTHON", "/usr/bin/python3")
        .env("LOOP_PYTHON_LIB", "")
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
    assert!(!out_bad.join("manifest.json").exists());
    let error: Value = serde_json::from_slice(&output.stderr).unwrap();
    assert_eq!(error["error"]["code"], "invalid_input");
}
