//! Minimal newline-delimited JSON-RPC 2.0 MCP server.
//!
//! Supported methods: `initialize`, `notifications/initialized`, `ping`,
//! `tools/list`, and `tools/call`. Tool failures are returned as MCP tool
//! results with `isError: true`; protocol failures use JSON-RPC error objects.

use crate::adapters::{EngineConfig, DEFAULT_PYTHON_LIB};
use crate::orchestrator::{CamPlanner, EngineError, RealCamPlanner};
use crate::session::{ToolError, ToolServer};
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};
use std::sync::Arc;

fn design_spec_schema() -> Value {
    json!({
        "type": "object",
        "additionalProperties": false,
        "required": ["schema", "family", "material_id", "parameters"],
        "properties": {
            "schema": { "type": "string", "const": "loop.design-spec.v1" },
            "family": { "type": "string", "const": "mounting_plate" },
            "material_id": { "type": "string", "const": "steel_1018_nominal" },
            "parameters": {
                "type": "object",
                "additionalProperties": false,
                "required": [
                    "length_m", "width_m", "thickness_m", "corner_radius_m",
                    "hole_diameter_m", "hole_inset_m", "hole_count"
                ],
                "properties": {
                    "length_m": { "type": "number", "exclusiveMinimum": 0 },
                    "width_m": { "type": "number", "exclusiveMinimum": 0 },
                    "thickness_m": { "type": "number", "exclusiveMinimum": 0 },
                    "corner_radius_m": { "type": "number", "minimum": 0 },
                    "hole_diameter_m": { "type": "number", "exclusiveMinimum": 0 },
                    "hole_inset_m": { "type": "number", "exclusiveMinimum": 0 },
                    "hole_count": { "type": "integer", "const": 4 }
                }
            }
        }
    })
}

fn analysis_spec_schema() -> Value {
    json!({
        "type": "object",
        "additionalProperties": false,
        "required": ["schema", "load_case", "description", "fixed_face", "force_vector_n", "mesh_levels"],
        "properties": {
            "schema": { "type": "string", "const": "loop.analysis-spec.v1" },
            "load_case": { "type": "string", "const": "tip_load" },
            "description": { "type": "string" },
            "fixed_face": { "type": "string", "const": "x_min" },
            "force_vector_n": {
                "type": "array", "minItems": 3, "maxItems": 3,
                "items": { "type": "number" }
            },
            "mesh_levels": {
                "type": "array", "minItems": 2, "maxItems": 2,
                "items": { "type": "string", "enum": ["coarse", "fine"] }
            }
        }
    })
}

fn constraints_schema() -> Value {
    json!({
        "type": "object",
        "additionalProperties": false,
        "required": [
            "schema", "min_safety_factor", "max_deflection_m",
            "max_mass_kg", "max_mesh_change_pct", "max_iterations"
        ],
        "properties": {
            "schema": { "type": "string", "const": "loop.constraints.v1" },
            "min_safety_factor": { "type": "number", "exclusiveMinimum": 0 },
            "max_deflection_m": { "type": "number", "exclusiveMinimum": 0 },
            "max_mass_kg": { "type": ["number", "null"], "exclusiveMinimum": 0 },
            "max_mesh_change_pct": { "type": "number", "exclusiveMinimum": 0, "maximum": 100 },
            "max_iterations": { "type": "integer", "minimum": 1, "maximum": 1000 }
        }
    })
}

pub fn tool_definitions() -> Value {
    json!([
        {
            "name": "start_session",
            "description": "Start a CAD -> QA -> FEA -> drawing -> CAM loop session for one mounting plate family, one analysis case, and one limit set.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["constraints", "analysis_spec"],
                "properties": {
                    "constraints": constraints_schema(),
                    "analysis_spec": analysis_spec_schema(),
                    "drawing_spec": { "type": "object", "description": "Optional title block and sheet settings." }
                }
            }
        },
        {
            "name": "evaluate_design",
            "description": "Run the full deterministic chain for one mounting-plate design. Returns metrics, gate checks, artifact paths, and violations. Repeated designs are served from cache without spending an attempt. The agent must revise the design when a gate fails.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id", "design_spec"],
                "properties": {
                    "session_id": { "type": "string" },
                    "design_spec": design_spec_schema()
                }
            }
        },
        {
            "name": "get_session",
            "description": "Return the durable session record: history, best passing design, remaining attempts, and status.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id"],
                "properties": { "session_id": { "type": "string" } }
            }
        },
        {
            "name": "finalize_design",
            "description": "Finalize a design only when this exact design has a passing full-chain manifest on disk. Re-verifies the manifest and returns it. Fails for skipped stages or failed gates.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id", "design_spec"],
                "properties": {
                    "session_id": { "type": "string" },
                    "design_spec": design_spec_schema()
                }
            }
        },
        {
            "name": "start_assembly_session",
            "description": "Start a bounded multi-part assembly loop session. Each evaluate_assembly_design call supplies a complete loop.assembly-spec.v1 vehicle concept; the session fixes an optional drawing spec and an attempt budget (default 3, maximum 100).",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "properties": {
                    "max_iterations": { "type": "integer", "minimum": 1, "maximum": 100 },
                    "drawing_spec": { "type": "object", "description": "Optional assembly drawing settings." }
                }
            }
        },
        {
            "name": "evaluate_assembly_design",
            "description": "Run the seven-stage assembly chain inside a session. Repeated identical specs are served from cache without spending an attempt. Failed gates return violations that the agent can repair; a failed design cannot be finalized.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id", "assembly_spec"],
                "properties": {
                    "session_id": { "type": "string" },
                    "assembly_spec": { "type": "object", "description": "A loop.assembly-spec.v1 object." }
                }
            }
        },
        {
            "name": "get_assembly_session",
            "description": "Return the durable assembly session record: history, best passing manifest, remaining attempts, and status.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id"],
                "properties": { "session_id": { "type": "string" } }
            }
        },
        {
            "name": "finalize_assembly",
            "description": "Finalize an assembly only when this exact assembly spec has a passing seven-stage manifest in the session. Re-verifies the input hash and every hashed artifact on disk. Fails for skipped stages, failed gates, or tampered artifacts.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["session_id", "assembly_spec"],
                "properties": {
                    "session_id": { "type": "string" },
                    "assembly_spec": { "type": "object", "description": "A loop.assembly-spec.v1 object." }
                }
            }
        },
        {
            "name": "evaluate_assembly",
            "description": "Stateless one-shot form of the deterministic multi-part assembly chain (assembly_build -> independent assembly_check -> assembly_integrity -> assembly_interference -> assembly_kinematics -> vehicle_fea -> assembly_draw -> manifest) for one loop.assembly-spec.v1 vehicle concept. Any positive part-to-part overlap or motion collision fails the run. Geometry, mass, kinematics, and coarse frame FEA are preliminary screening data, never an airworthiness, road-legality, or manufacturing release.",
            "inputSchema": {
                "type": "object",
                "additionalProperties": false,
                "required": ["assembly_spec"],
                "properties": {
                    "assembly_spec": {
                        "type": "object",
                        "description": "A loop.assembly-spec.v1 object. See docs/ASSEMBLY_CONTRACTS.md."
                    }
                }
            }
        }
    ])
}

fn tool_success(value: Value) -> Value {
    let text = serde_json::to_string_pretty(&value)
        .unwrap_or_else(|_| "{\"error\":\"failed to serialize tool result\"}".to_string());
    json!({
        "content": [{ "type": "text", "text": text }],
        "isError": false
    })
}

fn tool_failure(error: &ToolError) -> Value {
    let payload = json!({ "error": error.to_json() });
    let text = serde_json::to_string_pretty(&payload)
        .unwrap_or_else(|_| "{\"error\":{\"code\":\"serialization_error\"}}".to_string());
    json!({
        "content": [{ "type": "text", "text": text }],
        "isError": true
    })
}

fn rpc_error(id: Value, code: i64, message: &str, data: Option<Value>) -> Value {
    let mut error = json!({ "code": code, "message": message });
    if let Some(data) = data {
        error["data"] = data;
    }
    json!({ "jsonrpc": "2.0", "id": id, "error": error })
}

fn rpc_result(id: Value, result: Value) -> Value {
    json!({ "jsonrpc": "2.0", "id": id, "result": result })
}

/// Handle one JSON-RPC request/notification. Returns `None` for notifications.
pub fn handle_jsonrpc(server: &ToolServer, request: &Value) -> Option<Value> {
    let Some(object) = request.as_object() else {
        return Some(rpc_error(
            Value::Null,
            -32600,
            "Invalid Request",
            Some(json!("request must be a JSON object")),
        ));
    };
    let has_id = object.contains_key("id");
    let id = object.get("id").cloned().unwrap_or(Value::Null);
    let Some(method) = object.get("method").and_then(Value::as_str) else {
        return if has_id {
            Some(rpc_error(id, -32600, "Invalid Request", Some(json!("missing method"))))
        } else {
            None
        };
    };
    let params = object.get("params").cloned().unwrap_or_else(|| json!({}));

    if method.starts_with("notifications/") {
        return None;
    }

    let response = match method {
        "initialize" => {
            let protocol = params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or("2025-03-26");
            rpc_result(
                id,
                json!({
                    "protocolVersion": protocol,
                    "capabilities": { "tools": {} },
                    "serverInfo": {
                        "name": "loop-engine",
                        "version": env!("CARGO_PKG_VERSION")
                    },
                    "instructions": "Use start_session, evaluate_design, get_session, and finalize_design for mounting plates. Use start_assembly_session, evaluate_assembly_design, get_assembly_session, and finalize_assembly for bounded vehicle assembly loops, or evaluate_assembly for a stateless run. Pass/fail is decided only by deterministic gates."
                }),
            )
        }
        "ping" => rpc_result(id, json!({})),
        "tools/list" => rpc_result(id, json!({ "tools": tool_definitions() })),
        "tools/call" => {
            let Some(name) = params.get("name").and_then(Value::as_str) else {
                return if has_id {
                    Some(rpc_error(id, -32602, "Invalid params", Some(json!("missing tool name"))))
                } else {
                    None
                };
            };
            let arguments = params.get("arguments").cloned().unwrap_or_else(|| json!({}));
            let result = if !arguments.is_object() {
                Err(ToolError::new(
                    "invalid_arguments",
                    "tool arguments must be a JSON object",
                ))
            } else {
                match name {
                    "start_session" => server.start_session(arguments),
                    "evaluate_design" => server.evaluate_design(arguments),
                    "get_session" => server.get_session(arguments),
                    "finalize_design" => server.finalize_design(arguments),
                    "start_assembly_session" => server.start_assembly_session(arguments),
                    "evaluate_assembly_design" => server.evaluate_assembly_design(arguments),
                    "get_assembly_session" => server.get_assembly_session(arguments),
                    "finalize_assembly" => server.finalize_assembly(arguments),
                    "evaluate_assembly" => server.evaluate_assembly(arguments),
                    other => Err(ToolError::new(
                        "unknown_tool",
                        format!("unknown tool: {other}"),
                    )),
                }
            };
            let tool_result = match result {
                Ok(value) => tool_success(value),
                Err(error) => tool_failure(&error),
            };
            rpc_result(id, tool_result)
        }
        other => rpc_error(
            id,
            -32601,
            "Method not found",
            Some(json!({ "method": other })),
        ),
    };
    if has_id {
        Some(response)
    } else {
        None
    }
}

/// Serve MCP on stdin/stdout until EOF. One JSON message per line.
pub fn serve_stdio(config: EngineConfig, cam: Arc<dyn CamPlanner>) -> Result<(), EngineError> {
    let server = ToolServer::new(config, cam);
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = io::BufWriter::new(stdout.lock());
    for line in stdin.lock().lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let response = match serde_json::from_str::<Value>(&line) {
            Ok(request) => handle_jsonrpc(&server, &request),
            Err(err) => Some(rpc_error(
                Value::Null,
                -32700,
                "Parse error",
                Some(json!(err.to_string())),
            )),
        };
        if let Some(response) = response {
            writeln!(out, "{}", serde_json::to_string(&response)?)?;
            out.flush()?;
        }
    }
    Ok(())
}

/// Convenience for the CLI.
pub fn real_cam() -> Arc<dyn CamPlanner> {
    Arc::new(RealCamPlanner)
}

/// Default interpreter path shown in help/docs.
pub fn default_python_hint() -> &'static str {
    DEFAULT_PYTHON_LIB
}
