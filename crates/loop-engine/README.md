# loop-engine

Rust control layer for the CAD/CAM/FEA loop. It validates inputs, runs the adapter chain, enforces every gate, verifies artifacts, writes a manifest, and serves agent tools over MCP stdio.

## Commands

```bash
# Evaluate one design through every gate.
cargo run -p loop-engine -- evaluate \
  --spec schemas/examples/design-spec.json \
  --analysis schemas/examples/analysis-spec.json \
  --constraints schemas/examples/constraints.json \
  --out .runs/plate-01

# Focused debugging (skips make the result incomplete, never passed):
cargo run -p loop-engine -- evaluate ... --skip-fea --skip-draw --skip-cam

# Serve MCP tools on stdin/stdout.
cargo run -p loop-engine -- mcp --sessions-dir .runs/sessions
```

Exit codes for `evaluate`:

- `0`: every enabled stage passed and no stage was skipped (`overall_status=passed`, `passed=true`).
- `2`: evaluation completed with a full manifest, but the design failed a gate or a stage was skipped (`overall_status=failed|incomplete`, `passed=false`).
- `1`: technical/input error before a completed evaluation (invalid input, missing adapter, non-zero process exit, timeout, hash mismatch, contract violation). No manifest is claimed.

`evaluate` prints a JSON summary to stdout. The complete record is `<out>/manifest.json`; job files are under `<out>/jobs/<stage>/`.

## Environment

- `LOOP_ADAPTER_ROOT`: adapter directory (default: `<repo>/adapters`).
- `LOOP_PYTHON`: adapter interpreter (default: `/tmp/loop-tools/gate0-env/bin/python`).
- `LOOP_PYTHON_LIB`: library directory set as `LD_LIBRARY_PATH` for child adapters when it exists (default: `/tmp/loop-tools/gate0-env/lib`; set empty to disable).
- `mcp --sessions-dir`: session folder (default: `<repo>/.runs/sessions`).

Each adapter is invoked as:

```bash
<LOOP_PYTHON> <LOOP_ADAPTER_ROOT>/<adapter>/adapter.py --request <job>/request.json --out <job>
```

The runner rejects non-zero exit, missing/malformed `result.json`, wrong schema/request id/adapter name, missing files, byte/SHA-256 mismatch, path traversal, symlinks, and any undeclared extra file in the job directory. Timeouts: CAD 120 s per adapter, FEA 300 s per mesh level, drawing 120 s.

## Evaluation stages and manifest

Order: `cad_build` -> `cad_check` -> `fea_coarse` -> `fea_fine` -> `mesh_convergence` -> `constraints` -> `draw` -> `cam`.

- A failed CAD build/check blocks FEA, drawing, and CAM with explicit `prerequisite` failures.
- FEA metrics come from `fea-result.json`. The engine computes safety factor itself as `yield_strength_pa / max_von_mises_pa`, checks deflection, optional mass, and both coarse/fine reaction balance errors (`<= 2%`).
- Mesh convergence uses `abs(fine - coarse) / max(abs(fine), 1e-12) * 100` for both deflection and maximum von Mises stress, compared with `constraints.max_mesh_change_pct`.
- Drawing must be passed by the adapter and declare and verify all four artifacts: `drawing.svg`, `drawing.dxf`, `drawing.pdf`, `drawing.json`.
- CAM is planned in Rust through `loop_cam::plan_plate_cam`; the engine writes `part.gcode`, `cam-plan.json`, and `stock-simulation.json`. The CAM stage passes only when `CamArtifacts.passed` is true and every plan check is true.
- CAM stage pass is not cutting authorization. Both CAM JSON artifacts carry `review` with `human_review_required: true`, `human_review_status: "pending"`, and `cut_authorized: false`; the stage details repeat the pending status. Human machinist review is still required before cutting metal.
- Constraint/convergence/CAM failures still produce a full `manifest.json` and exit 2. Missing adapters, process crashes, timeouts, and contract violations are technical errors (exit 1).
- Skipped stages are recorded as `status: "skipped"`; overall status is `incomplete` unless another stage failed.

Manifest (`loop.manifest.v1`) shape:

```json
{
  "schema": "loop.manifest.v1",
  "run_id": "uuid",
  "created_at": "2026-12-27T22:00:00Z",
  "input_hash": "sha256-hex",
  "overall_status": "passed | failed | incomplete",
  "passed": true,
  "design": { "schema": "loop.design-spec.v1", "family": "mounting_plate", "material_id": "steel_1018_nominal", "parameters": {} },
  "analysis": { "schema": "loop.analysis-spec.v1" },
  "constraints": { "schema": "loop.constraints.v1" },
  "stages": [
    {
      "name": "cad_build",
      "status": "passed | failed | skipped",
      "checks": [{ "name": "adapter_passed", "passed": true, "detail": "..." }],
      "details": {},
      "engine": { "name": "cadquery", "version": "2.8.0" }
    }
  ],
  "artifacts": [
    { "path": "jobs/cad_build/model.step", "media_type": "model/step", "bytes": 123, "sha256": "hex", "stage": "cad_build" }
  ],
  "engines": [{ "name": "cadquery", "version": "2.8.0" }],
  "mesh_convergence": {
    "threshold_pct": 5.0,
    "deflection_change_pct": 1.0,
    "stress_change_pct": 1.0,
    "passed": true,
    "coarse_max_deflection_m": 0.0005,
    "fine_max_deflection_m": 0.000505,
    "coarse_max_von_mises_pa": 100000000.0,
    "fine_max_von_mises_pa": 101000000.0
  },
  "constraint_checks": [],
  "metrics": {
    "mass_kg": 0.442,
    "max_von_mises_pa": 101000000.0,
    "max_deflection_coarse_m": 0.0005,
    "max_deflection_fine_m": 0.000505,
    "safety_factor": 3.66,
    "reaction_force_n": 500.0,
    "reaction_balance_error_pct": 0.0,
    "mesh_change_deflection_pct": 1.0,
    "mesh_change_stress_pct": 1.0,
    "cam_passed": true
  },
  "violations": [],
  "skipped_stages": [],
  "notes": []
}
```

`artifacts[].path` is relative to the run directory. `engines` contains unique engine name/version pairs from executed adapters plus `loop-cam`.

## MCP tools

`mcp` serves newline-delimited JSON-RPC 2.0. Supported methods: `initialize`, `notifications/initialized`, `ping`, `tools/list`, `tools/call`.

Tools:

- `start_session` with `constraints`, `analysis_spec`, optional `drawing_spec`: returns a durable session (`remaining_attempts = max_iterations`, `status = open`).
- `evaluate_design` with `session_id`, `design_spec`: runs the full chain with no skips. Returns `manifest`, `manifest_path`, `attempt`, `cached`, `session_status`, `remaining_attempts`. Repeated identical designs return the cached manifest without spending an attempt. Invalid designs and technical failures do not spend an attempt. A completed failed evaluation spends one attempt and records violations.
- `get_session` with `session_id`: returns history, best passing design, remaining attempts, and status.
- `finalize_design` with `session_id`, `design_spec`: succeeds only if that exact design has a passing full-chain manifest on disk. It re-reads and re-verifies the manifest, sets the session to `finalized`, and returns the manifest. It rejects skipped or failed manifests.

`sessions` are stored as `<sessions-dir>/<session_id>.json`; run outputs are under `<sessions-dir>/<session_id>/runs/attempt-NN/`.

### Complete MCP exchange (abbreviated outputs)

Client to server, one JSON object per line:

```json
{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-03-26"}}
{"jsonrpc":"2.0","method":"notifications/initialized"}
{"jsonrpc":"2.0","id":2,"method":"tools/list"}
{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"start_session","arguments":{"constraints":{"schema":"loop.constraints.v1","min_safety_factor":2.0,"max_deflection_m":0.001,"max_mass_kg":null,"max_mesh_change_pct":5.0,"max_iterations":6},"analysis_spec":{"schema":"loop.analysis-spec.v1","load_case":"tip_load","description":"Clamp x=0. Load the far end.","fixed_face":"x_min","force_vector_n":[0.0,0.0,-500.0],"mesh_levels":["coarse","fine"]}}}}
{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"evaluate_design","arguments":{"session_id":"<session_id>","design_spec":{"schema":"loop.design-spec.v1","family":"mounting_plate","material_id":"steel_1018_nominal","parameters":{"length_m":0.12,"width_m":0.08,"thickness_m":0.006,"corner_radius_m":0.004,"hole_diameter_m":0.008,"hole_inset_m":0.012,"hole_count":4}}}}}
{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"get_session","arguments":{"session_id":"<session_id>"}}}
{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"finalize_design","arguments":{"session_id":"<session_id>","design_spec":{"schema":"loop.design-spec.v1","family":"mounting_plate","material_id":"steel_1018_nominal","parameters":{"length_m":0.12,"width_m":0.08,"thickness_m":0.006,"corner_radius_m":0.004,"hole_diameter_m":0.008,"hole_inset_m":0.012,"hole_count":4}}}}}
```

Server replies:

```json
{"jsonrpc":"2.0","id":1,"result":{"protocolVersion":"2025-03-26","capabilities":{"tools":{}},"serverInfo":{"name":"loop-engine","version":"0.1.0"},"instructions":"Use start_session, evaluate_design, get_session, and finalize_design. Pass/fail is decided only by deterministic gates."}}
{"jsonrpc":"2.0","id":2,"result":{"tools":[{"name":"start_session"},{"name":"evaluate_design"},{"name":"get_session"},{"name":"finalize_design"}]}}
{"jsonrpc":"2.0","id":3,"result":{"content":[{"type":"text","text":"{\"schema\":\"loop.session.v1\",\"session_id\":\"<session_id>\",\"status\":\"open\",\"remaining_attempts\":6,\"history\":[]}"}],"isError":false}}
{"jsonrpc":"2.0","id":4,"result":{"content":[{"type":"text","text":"{\"session_id\":\"<session_id>\",\"attempt\":1,\"cached\":false,\"session_status\":\"passed\",\"remaining_attempts\":5,\"manifest_path\":\"/abs/runs/attempt-01/manifest.json\",\"manifest\":{\"schema\":\"loop.manifest.v1\",\"passed\":true,\"overall_status\":\"passed\"}}"}],"isError":false}}
{"jsonrpc":"2.0","id":5,"result":{"content":[{"type":"text","text":"{\"schema\":\"loop.session.v1\",\"session_id\":\"<session_id>\",\"status\":\"passed\",\"remaining_attempts\":5,\"history\":[{\"attempt\":1,\"passed\":true}]}"}],"isError":false}}
{"jsonrpc":"2.0","id":6,"result":{"content":[{"type":"text","text":"{\"session_id\":\"<session_id>\",\"finalized\":true,\"manifest_path\":\"/abs/runs/attempt-01/manifest.json\",\"manifest\":{\"schema\":\"loop.manifest.v1\",\"passed\":true,\"overall_status\":\"passed\"}}"}],"isError":false}}
```

Tool errors keep the JSON-RPC response valid and set `isError: true`:

```json
{"jsonrpc":"2.0","id":8,"result":{"content":[{"type":"text","text":"{\"error\":{\"code\":\"iteration_budget_exhausted\",\"message\":\"session has no attempts left (1 used of 1)\"}}"}],"isError":true}}
```

Common tool error codes: `invalid_arguments`, `invalid_design`, `invalid_constraints`, `invalid_analysis_spec`, `session_not_found`, `invalid_session_id`, `iteration_budget_exhausted`, `session_finalized`, `evaluation_failed`, `no_passing_evaluation`, `manifest_verification_failed`.

## Tests

```bash
cargo test -p loop-core -p loop-engine
cargo build -p loop-engine
```

The control tests use fake Python adapters in temporary directories and an injected deterministic CAM planner. They cover full pass, constraint failure, mesh divergence, reaction balance, mass limit, skip flags, blocked stages, missing artifacts, hash mismatch, undeclared files, path escape, crash, timeout, CAM failure, session budget/caching/finalize rules, CLI exit codes, and MCP stdio.
