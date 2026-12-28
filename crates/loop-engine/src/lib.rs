pub mod adapters;
pub mod assembly;
pub mod mcp;
pub mod orchestrator;
pub mod qualification;
pub mod session;

pub use adapters::{run_adapter, AdapterError, EngineConfig};
pub use assembly::{
    run_assembly_evaluation, AssemblyManifest, AssemblyMetrics, AssemblyOutcome, ExtentMetrics,
    HierarchyMetrics, ASSEMBLY_DRAWING_SCHEMA, ASSEMBLY_INTEGRITY_SCHEMA,
    ASSEMBLY_INTERFERENCE_SCHEMA, ASSEMBLY_KINEMATICS_SCHEMA, ASSEMBLY_MANIFEST_SCHEMA,
    VEHICLE_FEA_SCHEMA,
};
pub use qualification::{
    plate_design_for_component, run_component_qualification, ComponentQualification,
};
pub use mcp::{handle_jsonrpc, serve_stdio, tool_definitions};
pub use orchestrator::{
    run_evaluation, run_evaluation_with_cam, verify_passing_manifest, CamPlanner, EngineError,
    EvaluationInput, EvaluationOptions, EvaluationOutcome, RealCamPlanner,
};
pub use session::{ToolError, ToolServer};
