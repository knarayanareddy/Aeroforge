//! Qualify one plate component from an assembly with the existing plate loop.
//!
//! The plate component is screened under the generic plate load case. This is
//! not a vehicle load-case analysis, a full-vehicle FEA, or a manufacturing
//! release.

use crate::adapters::{repo_root, EngineConfig};
use crate::orchestrator::{
    run_evaluation, EngineError, EvaluationInput, EvaluationOptions, EvaluationOutcome,
};
use loop_assembly::AssemblySpec;
use loop_core::{
    AnalysisSpec, Constraints, DesignSpec, PlateParameters, DESIGN_SPEC_SCHEMA,
    MATERIAL_STEEL_1018,
};
use serde_json::{json, Value};
use std::fs;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone)]
pub struct ComponentQualification {
    pub component_id: String,
    pub component_name: String,
    pub part_number: String,
    pub subsystem: String,
    pub outcome: EvaluationOutcome,
}

impl ComponentQualification {
    pub fn summary(&self) -> Value {
        let base = self.outcome.summary();
        json!({
            "schema": "loop.component-qualification-summary.v1",
            "component_id": self.component_id,
            "component_name": self.component_name,
            "part_number": self.part_number,
            "subsystem": self.subsystem,
            "component_kind": "plate",
            "analysis_scope": "generic plate load case (component screening, not a vehicle load case)",
            "plate": base,
            "notes": [
                "Component screening uses the generic mounting_plate load case from the provided analysis/constraints. It is not a vehicle load-case analysis.",
                "Full-plate CAD, QA, FEA, convergence, constraints, drawing, and CAM all apply to this one component only.",
                "CAM output still requires human review before machining; no human approval is implied.",
                "No pass/fail decision is made by an LLM; every gate is deterministic code."
            ],
        })
    }
}

fn parameter_f64(
    component: &loop_assembly::ComponentSpec,
    key: &str,
) -> Result<f64, EngineError> {
    component
        .parameters
        .get(key)
        .and_then(Value::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| {
            EngineError::Input(format!(
                "component {} parameters.{key} must be a finite number",
                component.id
            ))
        })
}

fn drawing_defaults(component: &loop_assembly::ComponentSpec) -> Value {
    let raw_pn: String = component
        .part_number
        .chars()
        .filter(|ch| ch.is_ascii_alphanumeric() || *ch == '-')
        .collect::<String>()
        .to_ascii_uppercase();
    let base: String = if raw_pn.is_empty() {
        "PART".to_string()
    } else {
        raw_pn.chars().take(28).collect()
    };
    let drawing_number = format!("{base}-Q");
    let title = format!("{} QUALIFICATION", component.name)
        .chars()
        .take(80)
        .collect::<String>();
    json!({
        "title": title,
        "drawing_number": drawing_number,
        "revision": "A",
        "material": "STEEL 1018",
        "sheet_size": "A3",
        "project": "LOOP ENGINE"
    })
}

fn read_optional_json<T: serde::de::DeserializeOwned>(
    path: &Path,
    label: &str,
) -> Result<T, EngineError> {
    let text = fs::read_to_string(path).map_err(|err| {
        EngineError::Input(format!("cannot read {label} file {}: {err}", path.display()))
    })?;
    serde_json::from_str(&text)
        .map_err(|err| EngineError::Input(format!("{label} file {} is not valid JSON: {err}", path.display())))
}

/// Build the plate DesignSpec for one plate component of an assembly.
pub fn plate_design_for_component(
    spec: &AssemblySpec,
    component_id: &str,
) -> Result<(DesignSpec, loop_assembly::ComponentSpec), EngineError> {
    spec.validate()
        .map_err(|errors| EngineError::Input(format!("assembly_spec: {}", errors.join("; "))))?;
    let component = spec
        .components
        .iter()
        .find(|component| component.id == component_id)
        .cloned()
        .ok_or_else(|| {
            EngineError::Input(format!(
                "component id {component_id} is not in assembly {}",
                spec.assembly_id
            ))
        })?;
    if component.kind != "plate" {
        return Err(EngineError::Input(format!(
            "component {} has kind {}; qualify-component requires kind=plate",
            component.id, component.kind
        )));
    }
    if component.material_id != MATERIAL_STEEL_1018 {
        return Err(EngineError::Input(format!(
            "component {} has material {}; qualify-component requires material {}",
            component.id, component.material_id, MATERIAL_STEEL_1018
        )));
    }
    let hole_count_u64 = component
        .parameters
        .get("hole_count")
        .and_then(Value::as_u64)
        .ok_or_else(|| {
            EngineError::Input(format!(
                "component {} parameters.hole_count must be a non-negative integer",
                component.id
            ))
        })?;
    let hole_count = u32::try_from(hole_count_u64).map_err(|_| {
        EngineError::Input(format!(
            "component {} parameters.hole_count is out of range",
            component.id
        ))
    })?;
    let design = DesignSpec {
        schema: DESIGN_SPEC_SCHEMA.to_string(),
        family: "mounting_plate".to_string(),
        material_id: MATERIAL_STEEL_1018.to_string(),
        parameters: PlateParameters {
            length_m: parameter_f64(&component, "length_m")?,
            width_m: parameter_f64(&component, "width_m")?,
            thickness_m: parameter_f64(&component, "thickness_m")?,
            corner_radius_m: parameter_f64(&component, "corner_radius_m")?,
            hole_diameter_m: parameter_f64(&component, "hole_diameter_m")?,
            hole_inset_m: parameter_f64(&component, "hole_inset_m")?,
            hole_count,
        },
    };
    design
        .validate()
        .map_err(|errors| EngineError::Input(format!("component plate spec: {}", errors.join("; "))))?;
    Ok((design, component))
}

/// Run the full plate loop for one plate component in an assembly.
pub fn run_component_qualification(
    config: &EngineConfig,
    spec: &AssemblySpec,
    component_id: &str,
    out_dir: &Path,
    analysis_path: Option<&Path>,
    constraints_path: Option<&Path>,
    drawing_spec: Option<Value>,
) -> Result<ComponentQualification, EngineError> {
    let (design, component) = plate_design_for_component(spec, component_id)?;
    let root = repo_root();
    let analysis_file = analysis_path
        .map(Path::to_path_buf)
        .unwrap_or_else(|| root.join("schemas/examples/analysis-spec.json"));
    let constraints_file = constraints_path
        .map(Path::to_path_buf)
        .unwrap_or_else(|| root.join("schemas/examples/constraints.json"));
    let analysis: AnalysisSpec = read_optional_json(&analysis_file, "analysis spec")?;
    let constraints: Constraints = read_optional_json(&constraints_file, "constraints")?;

    let input = EvaluationInput {
        design,
        analysis,
        constraints,
        drawing_spec: Some(drawing_spec.unwrap_or_else(|| drawing_defaults(&component))),
    };
    let outcome = run_evaluation(config, &input, out_dir, EvaluationOptions::default())?;
    Ok(ComponentQualification {
        component_id: component.id.clone(),
        component_name: component.name.clone(),
        part_number: component.part_number.clone(),
        subsystem: component.subsystem.clone(),
        outcome,
    })
}

/// Resolve an optional user drawing spec file.
pub fn load_drawing_spec(path: &Path) -> Result<Value, EngineError> {
    let value: Value = read_optional_json(path, "drawing spec")?;
    if !value.is_object() {
        return Err(EngineError::Input(
            "drawing_spec must be a JSON object when provided".to_string(),
        ));
    }
    Ok(value)
}

/// Default paths helper used by the CLI and tests.
pub fn default_analysis_path() -> PathBuf {
    repo_root().join("schemas/examples/analysis-spec.json")
}

pub fn default_constraints_path() -> PathBuf {
    repo_root().join("schemas/examples/constraints.json")
}
