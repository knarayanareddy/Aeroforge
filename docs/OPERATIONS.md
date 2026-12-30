# Operations

## Install

Requirements on the reference platform: Linux x86-64, `bash`, `curl`, Rust
(tested with 1.101.0), and network access for first-time setup.

```bash
scripts/setup_toolchain.sh        # creates /tmp/loop-tools/gate0-env + builds release binary
bash scripts/smoke_test.sh        # fast environment/wiring check
bash scripts/verify_all.sh --quick
```

`scripts/setup_toolchain.sh` downloads micromamba, creates a Python 3.11
environment with pinned CAD/FEA/drawing tools, and builds
`target/release/loop-engine`. Tool binaries live outside the repository. For
custom locations, set:

| Variable | Default | Purpose |
| --- | --- | --- |
| `LOOP_TOOLS_DIR` | `/tmp/loop-tools` | Tool root used by setup/smoke/verify scripts |
| `LOOP_ENV_DIR` | `<LOOP_TOOLS_DIR>/gate0-env` | Python environment directory |
| `LOOP_PYTHON` | `<env>/bin/python` | Python interpreter used for adapters |
| `LOOP_PYTHON_LIB` | `<env>/lib` | Library directory added to `LD_LIBRARY_PATH` |
| `LOOP_ADAPTER_ROOT` | `<repo>/adapters` | Adapter scripts directory |
| `LOOP_GATE_TIMEOUT` | `1200` | Seconds allowed per heavy gate in `verify_all.sh` |

The engine resolves its own defaults from these variables. Shell commands that
load native Python libraries need `LD_LIBRARY_PATH="$LOOP_PYTHON_LIB"` (the
scripts export it for child processes).

## Commands

### `loop-engine evaluate` (single plate)

```bash
LOOP_PYTHON=/tmp/loop-tools/gate0-env/bin/python \
LOOP_PYTHON_LIB=/tmp/loop-tools/gate0-env/lib \
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
target/release/loop-engine evaluate \
  --spec schemas/examples/design-spec-passing.json \
  --analysis schemas/examples/analysis-spec.json \
  --constraints schemas/examples/constraints.json \
  --out .runs/demo [--drawing-spec file.json] \
  [--skip-fea] [--skip-draw] [--skip-cam]
```

Stages: `cad_build`, `cad_check`, `fea_coarse`, `fea_fine`,
`mesh_convergence`, `constraints`, `draw`, `cam`. Output: `manifest.json` plus
12 hashed artifacts under `jobs/`. Skipping stages marks the run `incomplete`,
never `passed`.

### `loop-engine evaluate-assembly` (vehicle concept)

```bash
target/release/loop-engine evaluate-assembly \
  --spec schemas/examples/assemblies/bicycle.json \
  --out .runs/bicycle [--drawing-spec file.json]
```

Stages: `assembly_build`, `assembly_check`, `assembly_integrity`,
`assembly_interference`, `assembly_kinematics`, `vehicle_fea`, and
`assembly_draw`. Output: `assembly-manifest.json` (schema
`loop.assembly-manifest.v2`) plus 11 hashed artifacts: `assembly.step` (mm),
`assembly-meta.json`, `bill-of-materials.json`, `assembly-qa.json`,
`assembly-integrity.json`, `assembly-interference.json`,
`assembly-kinematics.json`, `vehicle-fea.json`, and
`assembly_drawing.{svg,pdf,json}` under `jobs/`.

A positive solid overlap fails `assembly_interference` and fails the manifest.
All five 2026-12-30 packs pass all seven stages with zero interference pairs,
zero overlap volume, and zero missing required mates in default mode; touching
contacts are classified and reported separately.
Strict mode also passed on all five final packs, with zero interference pairs
and zero overlap volume. `assembly_draw` is still produced after a failed interference
stage when QA passed. Drawing is a concept general-arrangement
sheet generated from real STEP hidden-line views, marked
`CONCEPT - NOT FOR MANUFACTURE`; its dimensions/GD&T/tolerance stack are
reference-only and checker approval stays `PENDING`. `vehicle_fea` is coarse
reduced-order frame screening, not certification FEA.

### `loop-engine qualify-component` (plate inside a pack)

```bash
target/release/loop-engine qualify-component \
  --assembly schemas/examples/assemblies/car.json \
  --component body.mounting_plate \
  --out .runs/qual-car [--analysis file.json] [--constraints file.json] [--drawing-spec file.json]
```

Finds a `plate` component with material `steel_1018_nominal`, converts its seven
plate parameters to the plate `DesignSpec`, and runs the full eight-stage plate
loop. Default analysis/constraints are the generic example specs. This is
component screening under the generic plate load case, **not** a vehicle load
case. Output is the normal plate `manifest.json` with 12 artifacts.

### `loop-engine mcp`

```bash
target/release/loop-engine mcp [--sessions-dir DIR]
```

Serves newline-delimited JSON-RPC 2.0 over stdin/stdout (`initialize`, `ping`,
`tools/list`, `tools/call`). Tools: `start_session`, `evaluate_design`,
`get_session`, `finalize_design`, `start_assembly_session`,
`evaluate_assembly_design`, `get_assembly_session`, `finalize_assembly`, and
`evaluate_assembly` (the one-shot stateless form). Plate and assembly runs use
durable sessions with cache and attempt budgets; `finalize_design` and
`finalize_assembly` re-verify a passing manifest on disk (the assembly finalize
checks all seven stages, checks, input hash, and every hashed artifact).
Stateless `evaluate_assembly` writes under `sessions/assemblies/<uuid>`. See
`examples/closed_loop_agent.py` and `examples/assembly_loop_agent.py`.

### Verification scripts

- `bash scripts/smoke_test.sh` — under ~30 s: binary help, imports, `gmsh`/`ccx`
  presence, and five fast fail-closed adapter tests.
- `bash scripts/verify_all.sh --quick` — smoke, Rust tests, release build, all
  11 adapter suites, and `examples/vehicles` planner/BOM tests. Does **not** run
  G6/G7; not a release sign-off.
- `bash scripts/verify_all.sh` — the above plus G6 (`run_assembly_gates.py`) and
  G7 (`run_qualification_gate.py`). Add `--with-generators` to confirm pack
  generators reproduce checked-in JSON byte-for-byte.
- Plate gates: `/tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --gates 1,2,3,4,5`
  (and `examples/ten_plate_e2e.py` for the 10-plate MCP loop). These are separate
  from `verify_all.sh`.

## Outputs, logs, and timeouts

- Gate harnesses log to `.runs/gates/g6/logs/` and `.runs/gates/g7/logs/`, with
  per-pack jobs, `result.json` traces, and saved gate reports in `tests/gates/`.
  `.runs/` is gitignored and safe to delete.
- Adapter defaults: CAD 120 s, FEA 300 s, plate drawing 120 s, assembly stages
  1800 s (A380 motion/FEA/drawing screening is slow), and assembly interference
  1800 s. A timeout is a hard failure; the process is killed. Full G6 takes
  about 25-40 minutes on a 2-CPU host; `verify_all.sh` allows 3600 s per heavy
  gate (`LOOP_GATE_TIMEOUT`).
- Reference timing on the authoring VM: a plate qualification is roughly 10–25 s;
  full assembly packs range from under a minute (bicycle/car/truck) to several
  minutes (A380 interference scan), so full G6 + G7 can take roughly 10 minutes.
  Timings are not guarantees.
- Manifests include `run_id` and `created_at`, so manifest bytes are not stable
  across runs. Core geometry, drawings, and generated packs are deterministic;
  artifact sizes and SHA-256 are recorded in each manifest.

## Exit codes

| Code | Meaning |
| ---: | --- |
| `0` | Command completed and every required stage passed; manifest/artifacts written. `--quick` also exits 0 after printing that heavy gates were not run. |
| `2` | A manifest was written but evaluation failed (QA, constraints, integrity, interference, kinematics, vehicle FEA, drawing, CAM, or skipped stage). CLI error JSON is not used; read `violations`/stages. A failed overlap variant exits `2`; the five benchmark packs now pass and exit `0`. |
| `1` | Invalid input, missing environment, adapter/contract failure, or I/O error. A JSON error goes to stderr for CLI commands. |
| `124` | Shell `timeout` expired in a verification script (gate or smoke wrapper). |

Fail closed: a missing artifact, malformed JSON, hash/size mismatch, symlink,
unknown field, or non-finite number is never treated as a pass.

## Secrets and network

No secrets or credentials are required. Adapters are local processes and do not
call the network. Network access is needed only for first-time toolchain setup
(and Docker/CI package downloads). Do not put API keys in specs, environment
files, or logs.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `Python environment not found` | Run `scripts/setup_toolchain.sh`, or export `LOOP_PYTHON`/`LOOP_PYTHON_LIB`. |
| `libGL.so.1` / OCCT import failure | Install OS GL/X libraries (`libgl1`, `libglu1-mesa`, `libxrender1`, `libxext6`, `libsm6`, `libx11-6`) and ensure `LD_LIBRARY_PATH` has the env `lib` directory. |
| Adapter module mix-up in pytest | Run one adapter folder per pytest process, as `verify_all.sh` does (each has a module named `adapter`). |
| Adapter timeout | Inspect `.runs/.../logs` and the job `result.json`; rerun on a less loaded machine. Do not raise a check tolerance to hide slowness. |
| G7 missing in full verification | The harness `tests/gates/run_qualification_gate.py` is required in full mode; use `--quick` only for a non-release check. |
| G6/G7 failed after a change | Read `tests/gates/ASSEMBLY_GATE.md`, `QUALIFICATION_GATE.md`, and saved JSON; fix geometry/spec/contract, never widen tolerances. |
| Docker build fails | The Dockerfile is unverified on the authoring host; check base-image availability, network access in `setup_toolchain.sh`, and OS runtime libraries. |
