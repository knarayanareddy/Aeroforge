# Loop Engine

Deterministic CAD / CAM / FEA loop engine for AI agents. It has two layers:

1. **Single-part plate loop:** builds a `mounting_plate`, checks the geometry independently, runs a real 3-D finite-element solve, checks constraints, makes an engineering drawing, plans and simulates CAM, and returns a hash-verified manifest. An agent revises the design until the deterministic gates pass.
2. **Multi-part assembly layer:** builds full-scale vehicle concepts as one STEP compound from a `loop.assembly-spec.v1` contract, then runs seven real stages: build, independent QA, independent mass properties/hierarchy, interference detection, kinematics/range-of-motion screening, reduced-order whole-vehicle frame FEA, and a concept general-arrangement drawing from STEP hidden-line views. Five benchmark packs are included: bicycle, car, box truck, Boeing 757-200, and Airbus A380-800. Each pack has a multi-level parent hierarchy, explicit joints, representative fastener families, and one steel `mounting_plate` bracket that can be qualified through the full eight-stage plate loop with `qualify-component`.

**Current status (2026-12-30):** Gates 0–5, the ten-plate MCP loop (10/10), **G6** (5/5 packs pass all seven stages with zero interference pairs, zero overlap volume, zero missing required mates, and zero motion collisions in asserted default mode; 11 hashed artifacts per pack; 5/5 negatives including a deliberately overlapping variant that fails closed; bounded MCP session fails, caches, repairs, caches the pass, and finalizes), **G7** (5/5 pack plate qualifications, 12 hashed artifacts each), and `bash scripts/verify_all.sh --quick --with-generators` passed (86 Rust tests, smoke, 11 adapter suites, 201 Python tests including 14 planner/detail tests, deterministic generators). **All five packs are clash-free under default and strict `assembly_interference` (strict: 0 pairs, 0 overlap; touching contacts 5, 18, 22, 140, 310; `full_exact_scan=true` on all five; 1,917 s total; evidence in `tests/gates/STRICT_INTERFERENCE.md`). Default contacts are classified into intended and unexpected-warning sets (unexpected warnings 3 / 13 / 15 / 138 / 281; no waiver). The packs include typical parts such as slats, spoilers, spar flange caps, trim tabs, lights, pitot/static ports, compressor/turbine disks, and gear brakes; wing sweep, detached parts, joint mates, and motion clearances were fixed with regression checks.** Gate 2 and drawing gates are automated-only: no human machinist or checker reviewed the sheets. GitHub Actions run `52828665763` for commit `56ddb9e` passed Rust, pinned quick verification, and full G6/G7. Its Docker job failed because `gate0/examples.json` was excluded from the image; `.dockerignore` and `Dockerfile` were fixed in commit `26d9837`, and the next run verifies the Docker image, non-root runtime smoke tests, adapter tests, and planner tests. The authoring host has no Docker engine. Details: [`tests/gates/GATES.md`](tests/gates/GATES.md), [`tests/gates/RESULTS.json`](tests/gates/RESULTS.json), [`tests/gates/ASSEMBLY_GATE.md`](tests/gates/ASSEMBLY_GATE.md), [`tests/gates/QUALIFICATION_GATE.md`](tests/gates/QUALIFICATION_GATE.md), and [`docs/PRODUCTION_READINESS.md`](docs/PRODUCTION_READINESS.md).

The plate loop is a working v1 for one family. The assembly layer is a working concept-geometry v3 across five vehicle classes with multi-level hierarchy, joints, interference detection, kinematics screening, coarse whole-vehicle frame FEA, annotated GA drawings, and one qualified plate per pack. It is a verified clash-free concept assembly, but **not** a complete OEM-level detail design or a production/certification tool. **The ultimate goal (production-ready detailed vehicles, 9 on every rubric dimension) is not reached.** Read the limits before treating any pack as engineering data.

## Why this stack

Gate 0 ran ten mounting plates through two existing engines. See [`gate0/README.md`](gate0/README.md) for all artifacts and per-plate results.

| Engine | CAD verified | Drawing | FEA solved | Recommendation |
| --- | ---: | ---: | ---: | --- |
| text-to-cad `cad 0.11.30` | 10/10 | 10/10 PDF | 10/10 (CalculiX) | First choice in Gate 0: full CAD + drawing + FEA chain |
| SolidCraft CLI `0.75.0` | 10/10 | 10/10 PDF + DXF | 0/10 (no FEA command) | Second: fast CAD and searchable PDF; DXF has no native dimensions |

The loop engine keeps the control layer and CAM in Rust and calls the proven engines as separate-process adapters: CadQuery 2.8.0 for CAD, Gmsh 4.15.2 + CalculiX 2.24 for FEA, and ezdxf + ReportLab for drawings. Every adapter is replaceable behind the same JSON contract.

## Architecture

```text
Agent (CLI script, LLM, or any MCP client)
        |
        v
loop-engine  (Rust)
  CLI: evaluate (plate) | evaluate-assembly (vehicle) | qualify-component
       MCP: loop-engine mcp (stdio JSON-RPC)
        |
        +-- Plate loop ---------------------------------------------------------+
        |   +--> cad_build  (Python / CadQuery)  -> model.step                 |
        |   +--> cad_check  (Python / CadQuery)  -> independent geometry-qa    |
        |   +--> fea_solve  (Gmsh + CalculiX)    -> coarse + fine fea-result   |
        |   +--> mesh convergence + constraints  (Rust, deterministic)         |
        |   +--> draw       (OCP + ezdxf + ReportLab) -> SVG, DXF, PDF, JSON   |
        |   +--> CAM        (Rust loop-cam)      -> G-code + stock simulation  |
        |
        +-- Assembly loop (seven stages) --------------------------------------+
        |   +--> assembly_build       (CadQuery) -> STEP, meta, BOM            |
        |   +--> assembly_check       (CadQuery) -> independent assembly-qa     |
        |   +--> assembly_integrity   (CadQuery/OCP) -> mass, CoG, inertia, tree|
        |   +--> assembly_interference(CadQuery/OCP) -> overlap, touch, mates   |
        |   +--> assembly_kinematics  (OCC/VTK) -> joint ROM + STEP collisions  |
        |   +--> vehicle_fea          (NumPy) -> STEP-derived frame FEA         |
        |   +--> assembly_draw        (OCP + ReportLab) -> GA sheet + section   |
        |   +--> Rust control checks (counts, scale, mass, interference, joints|
        |                             FEA checks, drawing annotations)           |
        |
        +-- qualify-component: plate component -> full plate loop ------------+
        |
        v
manifest.json / assembly-manifest.json with stages, metrics, violations, hashed artifacts
```

| Path | Role |
| --- | --- |
| `crates/loop-core` | Contracts, validation, session records, manifest, hashing |
| `crates/loop-assembly` | Multi-part assembly contracts, 11 materials, 8 component kinds, analytic volume/mass roll-up |
| `crates/loop-cam` | 2.5D plate CAM planner, heightmap stock-removal and collision simulation |
| `crates/loop-engine` | CLI, MCP server, plates + assemblies orchestrators, strict adapter runner, session store |
| `adapters/cad_build` | Parametric STEP builder |
| `adapters/cad_check` | Independent STEP re-import and measurement (never trusts builder metadata) |
| `adapters/fea_solve` | Gmsh mesh + CalculiX C3D10 linear static solve |
| `adapters/draw` | Four-view drawing: SVG, annotated R2018 DXF, vector PDF, JSON |
| `adapters/assembly_build` | CadQuery multi-part STEP compound builder, assembly metadata, hierarchy/BOM |
| `adapters/assembly_check` | Independent STEP re-import QA for solids, scale, bounds, volume, mass, subsystems |
| `adapters/assembly_integrity` | Independent STEP re-import mass properties (CoG, inertia, principal moments) and hierarchy check |
| `adapters/assembly_interference` | Independent STEP re-import overlap, contact classification, required-mate, and clearance-check adapter; fails on any positive common volume or missing mate |
| `adapters/assembly_kinematics` | Kinematic topology, 5-sample travel screening, STEP collision/clearance estimate |
| `adapters/vehicle_fea` | STEP-derived reduced-order 3-D Euler-Bernoulli frame FEA with buckling and modal screening |
| `adapters/assembly_draw` | Real STEP hidden-line-removal views plus section view, title block, BOM summary, independently re-measured reference dimensions, datum/GD&T frames, tolerance stack, pending checker block |
| `crates/loop-engine/src/qualification.rs` | `qualify-component`: one pack plate through the full plate loop |
| `docs/CONTRACTS.md` | Source of truth for the plate loop, units, stage order, fail-closed rules |
| `docs/ASSEMBLY_CONTRACTS.md` | Source of truth for the assembly layer, kinds, formulas, QA checks, vehicle classes |
| `docs/ASSEMBLY_PHASE2.md` | Phase 2 addendum: hierarchy, integrity, GA drawings, four-stage pipeline, component qualification |
| `docs/ASSEMBLY_PHASE3.md` | Phase 3 addendum: interference, joints/kinematics, whole-vehicle frame FEA, drawing annotations, pack updates, environment lock, CAM review |
| `docs/CAM_HUMAN_REVIEW.md` | CAM human-review fields and the no-cutting-authorization rule |
| `docs/PRODUCTION_READINESS.md` | Honest readiness status, verified items, and open gaps |
| `docs/OPERATIONS.md`, `docs/SECURITY.md`, `docs/RELEASE_CHECKLIST.md` | Operations, trust model, and release checklist |
| `scripts/verify_all.sh`, `scripts/smoke_test.sh` | All-in-one verification (quick subset or full G6+G7) and fast smoke test |
| `Dockerfile`, `.github/workflows/ci.yml`, `scripts/environment.lock.txt` | Packaging/CI/lock files. GitHub Actions run `52828665763` for commit `56ddb9e` passed Rust, quick, and heavy G6/G7. Docker failed on missing `gate0/examples.json`; the Docker context fix is in commit `26d9837` and the next run verifies the image and non-root runtime tests. The authoring host has no Docker engine. |
| `schemas/examples/` | Ready-to-run plate and analysis JSON |
| `schemas/examples/assemblies/` | Five to-scale vehicle concept packs with parents and one qualification bracket each |
| `examples/` | Real MCP plate agent, ten-plate runner, assembly MCP repair agent |
| `examples/vehicles/` | Deterministic generators, reference sources, and explicit assumptions for the five packs |
| `tests/gates/` | Reproducible gate harnesses and saved results (G0–G7) |
| `gate0/` | Ten-part engine bake-off evidence and recommendation |

## Quick start

Requirements: Linux x86-64, `bash`, `curl`, and Rust. The script creates `/tmp/loop-tools/gate0-env` with the pinned Python 3.11 CAD/FEA/drawing tools and builds the release binary. Tool binaries are installed outside the repository.

```bash
scripts/setup_toolchain.sh

# 1) The 6 mm plate fails the default limits. Exit code 2 means "evaluated, constraints failed".
target/release/loop-engine evaluate \
  --spec schemas/examples/design-spec.json \
  --analysis schemas/examples/analysis-spec.json \
  --constraints schemas/examples/constraints.json \
  --out .runs/demo-6mm; echo "exit=$?"

# 2) The 8 mm variant passes all eight stages. Exit code 0, 12 artifacts.
target/release/loop-engine evaluate \
  --spec schemas/examples/design-spec-passing.json \
  --analysis schemas/examples/analysis-spec.json \
  --constraints schemas/examples/constraints.json \
  --out .runs/demo-8mm; echo "exit=$?"

# 3) Close the loop over the real MCP server: 6 mm -> fails -> revise to 8 mm -> finalize.
python3 examples/closed_loop_agent.py --require-revision

# 4) Ten Gate 0 plates through the same MCP loop (about 5 minutes; resumable).
python3 examples/ten_plate_e2e.py --all

# 5) Run the seven-stage assembly pipeline on one pack. All five 2026-12-30 packs pass all seven stages.
target/release/loop-engine evaluate-assembly \
  --spec schemas/examples/assemblies/bicycle.json \
  --out .runs/bicycle; echo "exit=$?"

# 6) Qualify the bicycle's plate bracket through the full plate loop.
target/release/loop-engine qualify-component \
  --assembly schemas/examples/assemblies/bicycle.json \
  --component frame.mounting_plate \
  --out .runs/bicycle-plate; echo "exit=$?"

# 7) Gate G6: five packs (all seven stages pass, default interference), five negatives, and the MCP repair loop.
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py

# 8) Gate G7: qualify one plate from each pack (about 1 minute).
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py

# 9) Close the bounded assembly session over MCP: too-short car envelope -> fails -> repair -> cache -> finalize.
python3 examples/assembly_loop_agent.py --require-revision

# 10) Generate a valid starter spec for a class/envelope/subsystem list.
python3 examples/vehicles/vehicle_planner.py --class car --out .runs/planner/car.json

# 11) All-in-one verification. --quick skips G6/G7 (not a release sign-off).
bash scripts/verify_all.sh                 # Rust, smoke, 11 adapter suites, planner/BOM tests, G6, G7
bash scripts/verify_all.sh --quick --with-generators
```

If you install the tools somewhere else, set `LOOP_PYTHON`, `LOOP_PYTHON_LIB`, and `LOOP_ADAPTER_ROOT`. The engine defaults to `/tmp/loop-tools/gate0-env/bin/python`, `/tmp/loop-tools/gate0-env/lib`, and `<repo>/adapters`.

### CLI behavior

- Exit `0`: full chain passed, all eight stages passed, manifest written.
- Exit `2`: manifest written, but at least one stage failed or was skipped. Constraints failure and incomplete runs use this code.
- Exit `1`: invalid input, adapter failure, contract violation, or I/O error; JSON error is printed to stderr.
- `--skip-fea`, `--skip-draw`, and `--skip-cam` support focused tests. The manifest marks skipped stages and sets `overall_status = "incomplete"`, never `"passed"`.
- `evaluate-assembly --spec <file> --out <dir> [--drawing-spec <file>]` runs seven stages (`assembly_build`, `assembly_check`, `assembly_integrity`, `assembly_interference`, `assembly_kinematics`, `vehicle_fea`, `assembly_draw`) and writes `assembly-manifest.json` (schema `loop.assembly-manifest.v2`) plus 11 hashed artifacts. Exit `0`: all seven stages passed; exit `2`: manifest written but a stage failed or was blocked; exit `1`: invalid input or adapter/contract error. A failed QA stage blocks all later stages. A failed interference stage fails the manifest but still lets the independent drawing run.
- `qualify-component --assembly <file> --component <id> --out <dir>` runs the full plate loop on one `kind=plate`, `steel_1018_nominal` component. Exit codes mirror `evaluate`: `0` passed, `2` plate manifest written but constraints/solver/CAM failed, `1` invalid input. It is component screening under the generic plate load case, not a vehicle load case.

### MCP tools

`target/release/loop-engine mcp` serves newline-delimited JSON-RPC 2.0 over stdin/stdout. It supports `initialize`, `ping`, `tools/list`, and `tools/call` with nine tools:

1. `start_session` — create a durable plate session with one constraint set, one analysis spec, and optional drawing metadata.
2. `evaluate_design` — run the full plate chain for one design. Returns metrics, stage checks, violations, and manifest path. Repeated identical designs use the cache and do not spend an attempt.
3. `get_session` — read plate history, best passing design, and remaining attempts.
4. `finalize_design` — succeed only when that exact design has a passing full-chain manifest on disk. The manifest is re-verified. Skipped or failed stages are rejected.
5. `start_assembly_session` — create a bounded assembly session with one optional drawing spec and an attempt budget (default 3, maximum 100).
6. `evaluate_assembly_design` — run the seven-stage assembly chain for one spec inside a session. Repeated identical specs hit the cache without spending an attempt; failed gates return violations for repair.
7. `get_assembly_session` — read assembly history, best passing manifest, and remaining attempts.
8. `finalize_assembly` — succeed only when this exact spec has a passing seven-stage manifest in the session; re-verify the input hash, all seven passed stages/checks, no violations, and every hashed artifact on disk.
9. `evaluate_assembly` — stateless one-shot seven-stage run for one `loop.assembly-spec.v1` vehicle concept. Each call gets a fresh run directory under the session store and returns the manifest and path. It does not accept a caller-chosen path.

The example clients in `examples/closed_loop_agent.py` and `examples/assembly_loop_agent.py` are rule-based agents, not LLMs. They prove the agent-facing interfaces. Any MCP-capable LLM agent can drive the same server.

## What the loop checks

Default case: clamp the short face at `x = 0`; apply 500 N in −Z at the far end (`x = L`); nominal steel 1018 (E = 205 GPa, ν = 0.29, yield = 370 MPa, density 7850 kg/m³). Limits: safety factor ≥ 2.0, tip deflection ≤ 1.0 mm, mesh change ≤ 5%, optional mass limit. All public JSON uses SI units; STEP is in millimetres.

| Stage | Real check |
| --- | --- |
| `cad_build` | CadQuery builds STEP from the validated design spec |
| `cad_check` | Fresh process re-imports STEP; checks one valid solid, bounds, analytic volume/mass, four holes at expected centres, four fillets |
| `fea_coarse`, `fea_fine` | Gmsh curved C3D10 mesh (`Mesh.HighOrderOptimize = 2`), CalculiX static solve, reaction force and reaction balance |
| `mesh_convergence` | Fine-vs-coarse stress and deflection change must be ≤ limit |
| `constraints` | Safety factor, deflection, mass, convergence from deterministic code |
| `draw` | Four views with hidden-line removal; 4 native DXF dimensions; one-page vector PDF; SVG; title block |
| `cam` | 6 mm tool, 3 mm stock margin, 1 mm heightmap grid; G-code plus stock-removal simulation; zero overcut; injected unsafe ramp test rejects collision |

### Measured reference results

6 mm plate-01 (fails limits): peak stress 196.26 MPa, safety factor 1.885, tip deflection 1.0077 mm. Exit 2.

8 mm plate-01 (passes all gates):

| Metric | Value |
| --- | ---: |
| Mass | 0.58939 kg |
| Peak von Mises stress | 116.60 MPa |
| Safety factor | 3.173 |
| Tip deflection (fine) | 0.42733 mm |
| Mesh change, stress | 1.793% |
| Mesh change, deflection | 0.0823% |
| Reaction force | 500.0 N (0.0% balance error) |
| CAM overcut cells | 0 |
| Artifacts with verified size + SHA-256 | 12 |

FEA verification: beam-theory coupon error **1.131%** (CalculiX 3.8583 mm vs Euler–Bernoulli 3.9024 mm); plate-01 mesh change 0.899% stress / 0.130% deflection; plate-03 mesh change 1.736% / 0.121%; reaction balance 0.0%.

## Multi-part assembly layer

Contracts: [`docs/ASSEMBLY_CONTRACTS.md`](docs/ASSEMBLY_CONTRACTS.md), the phase 2 addendum [`docs/ASSEMBLY_PHASE2.md`](docs/ASSEMBLY_PHASE2.md), and the phase 3 addendum [`docs/ASSEMBLY_PHASE3.md`](docs/ASSEMBLY_PHASE3.md). The layer uses eight generic solid kinds (`box`, `plate`, `tube`, `rod`, `wheel`, `wing`, `fuselage`, `nacelle`) and 11 nominal materials. A pack is a component list with repeat patterns, optional `parent` links, and optional top-level `joints`. Every benchmark pack has exactly one root per subsystem, multi-level parent chains (reported `max_depth` 6 to 8), explicit joints, and representative fastener families.

`evaluate-assembly` runs seven stages (manifest schema `loop.assembly-manifest.v2`, 11 hashed artifacts):

1. **`assembly_build`** — CadQuery expands every instance into real B-rep geometry, fuses each wheel into one solid, builds hollow airfoil/ellipse lofts for wings and fuselages, and exports one STEP compound, metadata, and BOM (with `parent`, `roots`, `parent_links`).
2. **`assembly_check`** — independent STEP re-import verifies nine checks: valid solids, exact solid count, bounds inside the envelope, scale ratio in `[0.98, 1.002]`, volume within 0.5% of analytic, BOM mass within budget, materials resolved, required subsystems present, and instance budget.
3. **`assembly_integrity`** — independent STEP re-import maps solids in contract order, checks volume mapping, measured mass vs BOM (≤0.5%), CoG inside the envelope, finite symmetric positive inertia (parallel-axis roll-up and principal moments), and strict hierarchy (one root per subsystem).
4. **`assembly_interference`** — independent STEP re-import checks part-to-part interference with sweep-and-prune AABB indexing and cached exact checks. It uses AABB/OBB and tessellated prefilters, exact OCC boolean common volume for flagged pairs, exact containment checks for unflagged OBB candidates, and exact minimum distance for touching pairs. **Any positive overlap or missing required mate fails the stage and the manifest.** Contact pairs are classified as intended (explicit joint endpoints or direct hierarchy parent/child) or unexpected warnings; required mates are checked against the resolved joint parent by exact solid distance. All five packs pass with zero interference pairs, zero overlap volume, and zero missing required mates; touching contacts and flagged unexpected contacts are reported separately. Default fast mode does not compute full pairwise clearance; strict mode is available with `LOOP_INTERFERENCE_STRICT=1` and passed on all five final packs (0 pairs, 0 overlap).
5. **`assembly_kinematics`** — validates the joint tree, counts mobility, samples five positions per moving joint, and checks STEP motion collision/clearance against non-descendant parts. VTK triangle contact plus explicit nested-AABB containment precede exact OCC boolean common volume; clearance inside the 0.02 m horizon is a deterministic estimate from the closest eight tessellated candidates with exact OCC distance. It is 5-sample travel screening, not dynamics, contact stress, or continuous swept-volume proof.
6. **`vehicle_fea`** — re-imports STEP geometry and builds a reduced-order 3-D Euler-Bernoulli frame from measured solid geometry plus the spec. Members/sections use geometry, connectivity, and mechanism exclusion instead of part-name tokens. It solves class-appropriate static cases (vertical/bump/cornering/braking/towing for road; ground/hard landing/lateral/braking/wing lift/gust for airliners), per-node tire/gear spring compliance, reaction balance, residuals, nominal-yield stress, Euler buckling, and lumped-mass modal screening, plus connector-load reporting. A small-frame versus CalculiX solid cross-check is included. This is coarse global screening, not detailed or certification FEA.
7. **`assembly_draw`** — real OCP hidden-line-removal TOP/SIDE/FRONT views and a real STEP centre-plane section view; auto scale; title block with `CONCEPT - NOT FOR MANUFACTURE`; BOM summary; three measured reference dimensions re-measured by a separate fresh Python subprocess that re-imports the STEP and fails closed on mismatch; boxed reference-only datum and feature-control frames; deterministic reference tolerance stack-up (assumed 0.5 mm per hierarchy link); checker approval block always `PENDING`; outputs SVG, one-page deterministic PDF, and JSON.

The five final packs build and pass all seven stages, including `assembly_interference`, with zero interference pairs and zero overlap volume. The pack table below is from the final phase-3 rerun; overlap counts and timings are in [`tests/gates/ASSEMBLY_GATE.md`](tests/gates/ASSEMBLY_GATE.md):

| Pack | File | Types | Instances | Extents L x W x H (m) | BOM mass / budget (kg) | CoG x,y,z (m) | GA scale / views | STEP MB | Time (s) |
| --- | --- | ---: | ---: | --- | --- | --- | --- | ---: | ---: |
| City bicycle | `bicycle.json` | 97 | 115 | 1.800 x 0.620 x 1.100 | 14.5 / 20.0 | 0.834, -0.005, 0.503 | 1:25 / 5 | 2.53 | 36.0 |
| Four-door sedan | `car.json` | 312 | 361 | 4.700 x 1.850 x 1.450 | 1,588.5 / 2,000.0 | 1.982, -0.006, 0.556 | 1:50 / 5 | 4.90 | 37.1 |
| Class 6 box truck | `truck.json` | 377 | 553 | 8.500 x 2.500 x 3.400 | 10,422.5 / 12,000.0 | 3.566, 0.009, 1.220 | 1:100 / 5 | 8.53 | 78.5 |
| Boeing 757-200 | `boeing_757_200.json` | 288 | 1360 | 47.320 x 38.050 x 13.560 | 94,128.9 / 115,680.0 | 21.194, -0.003, 4.827 | 1:500 / 4 | 24.63 | 333.9 |
| Airbus A380-800 | `airbus_a380_800.json` | 486 | 2983 | 72.720 x 79.750 x 24.090 | 375,957.2 / 575,000.0 | 33.594, -0.001, 8.675 | 1:1000 / 4 | 62.58 | 641.7 |
All five packs pass all seven stages, including `assembly_interference`, with 0 interference pairs, 0.000000 m³ overlap volume, 0 missing required mates, and 0 motion collision pairs. Default-mode touching contacts are 5, 14, 22, 140, and 308 pairs; contacts are classified as intended or flagged unexpected warnings (3, 13, 15, 138, and 281 unexpected warnings). Required mates (9, 17, 17, 31, and 51) all pass. Motion screening checks 45, 85, 85, 155, and 255 samples with reported clearance estimates 0.002986, 0.000000, 0.002010, 0.010000, and 0.060000 m. Each manifest is `passed` with no violations and lists 11 hashed artifacts. Strict-mode interference passed on all five packs; exact strict counts and timings are in [`tests/gates/STRICT_INTERFERENCE.md`](tests/gates/STRICT_INTERFERENCE.md). Vehicle FEA worst yield safety factors are 10.54, 27.04, 1.21, 6.41, and 4.65 for the five packs, with worst Euler buckling safety factors 1100.7, 2631.9, 4.89, 12106.7, and 5348.3; these are coarse frame-screening values, not design allowables.

What the packs contain, at component level:

- **Bicycle:** frame and fork tubes, stays, 24-spoke wheels, rotors, chainring, cranks, pedals, pedal reflectors, chain, cassette, derailleurs, brake calipers/levers/cables/pads, headset bearing cups, saddle, grips, lights, reflectors, rack, fenders, and bolts.
- **Car:** body panels, roof, pillars, glass, lights, mirrors, bumpers, four 5-spoke wheels, rotors/calipers, brake booster/master cylinder/reservoir, control arms, springs, shocks, steering, wheel-speed sensors, brake and accelerator pedals, gear shifter and cable, engine, flywheel, transmission, driveshaft, exhaust with oxygen sensor, cooling with washer reservoir, battery, fuel tank, and cabin parts.
- **Truck:** ladder frame, crossmembers, cargo box panels/floor/doors/ribs, cab, glass, mirrors, steps, six wheels, axles, leaf springs, shocks, steering, engine, transmission, exhaust stack, cooling, fuel/air tanks with air dryer and water separator, batteries, brake/clutch/accelerator pedals, gear shifter, seats, mud flaps, and brake chambers.
- **757-200:** fuselage sections/nose/tail with stringers, lights, pitot/static ports and AOA vanes, aft-swept dihedral wings with spars and flange caps, leading-edge stringers, ribs, slats, flaps, spoilers, ailerons, winglets and root fairings, empennage with stabiliser spars/trim tabs, two engine nacelles/fans/pylons/compressor/turbine disks, landing gear with six wheels, brakes, shimmy damper and steering actuator, windows, doors, floor beams, frames, 200 seats, cargo containers, weather radar, and systems. Overall envelope matches public 757-200 dimensions.
- **A380-800:** double-deck fuselage barrel, nose/tail, stringers, lights, pitot/static ports and AOA vanes, aft-swept wings with spars and flange caps, leading-edge stringers, ribs, slats, flaps, spoilers, ailerons, wingtip fairings and root fairings, empennage with stabiliser spars/trim tabs, four engines with compressor/turbine disks, 22-wheel landing gear with brakes, shimmy damper and steering actuator, windows, doors, frames, 555 seats, cargo, weather radar, and systems. Overall envelope matches public A380-800 dimensions.

Each pack also has one steel `mounting_plate` bracket (`frame.mounting_plate`, `body.mounting_plate`, `chassis.mounting_plate`, `cabin.mounting_plate` in both airliners). Gate G7 runs `qualify-component` on those five brackets through the full plate loop. All five pass: 12 hashed artifacts, 8 stages, mass 0.882 kg, safety factor 6.729 (min 2.0), fine-mesh deflection 0.1296 mm (limit 1.0 mm), mesh change 0.226%/2.275% (limit 5%), CAM passed, 118.8 s summed on the 2026-12-30 rerun. The same bracket geometry is used in each pack; it is a real pack component screened under the **generic plate load case**, not a vehicle load case. Results: [`tests/gates/QUALIFICATION_GATE.md`](tests/gates/QUALIFICATION_GATE.md).

Generate or verify the packs with `python3 examples/vehicles/generate_road_vehicles.py`, `python3 examples/vehicles/generate_airliners.py`, and the gate harness. Sources and assumptions: [`examples/vehicles/road_sources.md`](examples/vehicles/road_sources.md) and [`examples/vehicles/air_sources.md`](examples/vehicles/air_sources.md).

These are **concept geometry packs**. They are not OEM drawings, not airworthy, not road-legal, and not manufacturing releases. See the limits section below.

### What phase 3 added and what still blocks the ultimate goal

Phase 3 added: an interference adapter that fails on any positive overlap or missing required mate and classifies contacts, multi-level hierarchy and explicit joints in all five packs, a kinematics/ROM adapter with STEP travel collision/clearance screening, a STEP-derived whole-vehicle frame FEA adapter with class load cases, spring compliance, buckling and modal screening, a drawing adapter with section view, datum/tolerance frames and separate-process dimension re-measurement with checker approval `PENDING`, explicit pending human-review fields on CAM output, an environment lock file with pinned micromamba, representative fastener families plus detail parts, a reusable vehicle planner, and a bounded MCP assembly session/cache/finalize loop.

The ultimate goal is still **not** met:

1. **Clearance depth and layout realism:** all five packs pass default `assembly_interference` with zero overlap, and G6 proves a deliberately overlapping variant fails closed. Clearance came from moving, resizing, or segmenting parts (some families moved up to about 0.45 m). Default mode is not a full pairwise clearance proof; strict mode checks every unflagged OBB candidate and passed on all five final packs (0 pairs, 0 overlap). No contact-stress or clearance-envelope acceptance exists.
2. **Part realism and OEM detail:** parts are still generic kinds. Fastener schedules are representative, and detail parts such as hub bearings, seals, gaskets, wiring and hydraulic branches are coarse rather than OEM detail. Joints exist, but kinematics is 5-sample travel screening with collision/clearance checks, no dynamics, contact stress, or continuous swept-volume proof.
3. **Vehicle-level physics:** `vehicle_fea` gives coarse reduced-order STEP-derived frame screening with spring compliance, static load cases, Euler buckling and lumped-mass modal results only. No detailed shell/solid FEA, fatigue, crash, thermal, aerodynamic, or multibody analysis exists, and connector links carry load without full stress screening. G7 still screens one bracket per pack under the generic plate load case only. The FEA result is not a certification model.
4. **Manufacturing data:** no full-vehicle CAM, full GD&T, production tolerance stack-up, assembly instructions, or human checker/machinist approval. Assembly sheets are concept GA drawings with reference annotations, clearly marked `CONCEPT - NOT FOR MANUFACTURE`; checker approval is `PENDING`.
5. **Certification and operations:** no road-legal or airworthiness evidence, no type approval, no OEM data. No Docker engine exists on the authoring host; the Docker build and smoke/adapter/planner checks are wired into GitHub Actions. GitHub Actions current-tree results are recorded in the release notes and `SECURITY.md`.

The self-assessment below reflects these gaps; it is not 9 on every dimension.

## Gate results

Plate results below are from the gate rerun after the FEA mesh-robustness fix; Gate G4 was re-run on 2026-12-28 after the MCP tool list changed. Assembly results are from the final 2026-12-30 G6 rerun after planner/detail, mate, motion, FEA, and MCP changes (`2026-12-30T19:21:03Z`); strict interference was rerun on 2026-12-30. Harnesses: `tests/gates/run_gates.py`, `tests/gates/run_assembly_gates.py`, and `tests/gates/run_qualification_gate.py`; evidence under `.runs/gates/` (ignored by git, regenerated by the harnesses).

| Gate | Status | Result |
| --- | --- | --- |
| G0 | passed | Ten-plate engine bake-off; text-to-cad CAD/drawing/FEA 10/10/10, SolidCraft 10/10/0 |
| G1 | passed | 10/10 geometry QA; tampered STEP rejected; invalid spec rejected |
| G2 | passed automated only | 10/10 drawing checks: DXF audit, 4 native dimensions, layers, title, one-page PDF, SVG; **no human machinist review** |
| G3 | passed | Coupon 1.131%; mesh convergence on two plates; reaction 0%; adapter negatives pass |
| G4 | passed | Real MCP session: 6 mm fails, revises to 8 mm, passes, finalizes after 2 evaluations |
| G5 | passed | Full CLI exit 0; eight stages; 12 hashes; CAM clean; unsafe ramp rejected |
| G5B | passed | 10/10 plates finalized through real MCP; no manual edits; 300.3 s summed per-plate time |
| G6 | passed | 5/5 packs pass all seven stages with 0 interference pairs, 0 overlap, 0 missing required mates, 0 motion collisions, and classified contacts; 11 hashed artifacts per pack; 5/5 negatives including an overlapping variant that fails closed; bounded MCP fixture fails, caches the failed manifest, repairs, caches the passing manifest, and finalizes in 2 real evaluations. Strict mode passed on all five packs with 0 pairs and 0 overlap. |
| G7 | passed | 5/5 pack plate brackets through all eight plate stages; 12 hashed artifacts each; SF 6.729, deflection 0.1296 mm, mesh 0.226%/2.275%, CAM clean; 118.8 s summed on 2026-12-30 final rerun |
| Quick verification | passed | `verify_all.sh --quick --with-generators`: 86 Rust tests, smoke, 11 adapter suites (187 Python tests), 14 planner/detail tests (201 Python total), deterministic generators; G6/G7 not run by this mode |

Ten-plate MCP run:

| Plate | Attempts | Initial T (mm) | Final T (mm) | Time (s) |
| --- | ---: | ---: | ---: | ---: |
| plate-01-standard | 2 | 6.0 | 8.0 | 42.1 |
| plate-02-thin | 2 | 3.0 | 7.0 | 25.4 |
| plate-03-heavy | 1 | 10.0 | 10.0 | 16.6 |
| plate-04-compact | 2 | 5.0 | 7.0 | 23.4 |
| plate-05-long | 2 | 8.0 | 12.5 | 37.1 |
| plate-06-wide | 2 | 6.0 | 8.0 | 48.1 |
| plate-07-thick-small | 1 | 16.0 | 16.0 | 14.5 |
| plate-08-large | 1 | 12.0 | 12.0 | 34.4 |
| plate-09-narrow | 3 | 5.0 | 17.0 | 41.2 |
| plate-10-custom | 1 | 7.5 | 7.5 | 17.4 |

The loop starts at each plate's original Gate 0 thickness. It revises thickness when constraints fail. Each revision is a full evaluation, not a mesh-only nudge. In this run, no attempt had a solver failure.

## Tests

| Suite | Tests | Command |
| --- | ---: | --- |
| Rust workspace | 86 | `cargo test --workspace` |
| CAD build adapter | 26 | `cd adapters/cad_build && pytest test_adapter.py -q` |
| CAD check adapter | 9 | `cd adapters/cad_check && pytest test_cad_check_adapter.py -q` |
| Drawing adapter | 20 | `cd adapters/draw && pytest test_adapter.py -q` |
| FEA adapter | 7 | `cd adapters/fea_solve && pytest test_adapter.py -q` |
| Assembly build adapter | 28 | `cd adapters/assembly_build && pytest test_adapter.py -q` |
| Assembly check adapter | 13 | `cd adapters/assembly_check && pytest test_assembly_check_adapter.py -q` |
| Assembly integrity adapter | 15 | `cd adapters/assembly_integrity && pytest test_assembly_integrity_adapter.py -q` |
| Assembly interference adapter | 16 | `cd adapters/assembly_interference && pytest test_assembly_interference_adapter.py -q` |
| Assembly kinematics adapter | 14 | `cd adapters/assembly_kinematics && pytest test_adapter.py -q` |
| Vehicle FEA adapter | 22 | `cd adapters/vehicle_fea && pytest test_adapter.py -q` |
| Assembly draw adapter | 17 | `cd adapters/assembly_draw && pytest test_adapter.py -q` |
| Vehicle planner/detail | 14 | `cd examples/vehicles && pytest test_vehicle_planner.py -q` |
| Gate harness | G0–G5 + G5B + G6 + G7 | `tests/gates/run_gates.py --gates 1,2,3,4,5`, `examples/ten_plate_e2e.py`, `tests/gates/run_assembly_gates.py`, and `tests/gates/run_qualification_gate.py` |

For Python commands, use `LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib /tmp/loop-tools/gate0-env/bin/python -m pytest ...` and run each adapter suite from its own folder (all adapters have a module named `adapter`). `bash scripts/verify_all.sh --quick` does this in one command.

The Rust count is `loop-assembly` 45 + `loop-core` 9 + `loop-cam` 9 + engine unit 6 + engine control integration 17 = 86. Python is 62 plate-loop tests + 125 assembly adapter tests (28 build, 13 check, 15 integrity, 16 interference, 14 kinematics, 22 vehicle FEA, 17 draw) + 14 planner/detail tests = 201. The gate harnesses run the real binaries and adapters; they use no mocks. `verify_all.sh --quick --with-generators` passed on 2026-12-30, including the 11 adapter suites, planner tests, and deterministic generator comparison.

## Self-assessment against the rubric

Scores are a self-assessment from the evidence in this repository, not an external audit. **The board is not all 9s:** the average is 9.3 and the minimum is 8.8. One dimension remains below 9.0 (CAM 8.8); vehicle designs are not production-ready.

| Dimension | Score | Evidence | Main gap |
| --- | ---: | --- | --- |
| Gate 0 bake-off and engine choice | 9.5 | Ten real plates, two engines, saved artifacts, clear recommendation | Older SolidCraft split; no FEA in SolidCraft |
| CAD build and independent QA | 9.3 | 10/10 plate QA; 5/5 vehicle packs, 5,372 instances; independent QA and solid-mapping checks; tamper and scale negatives | Assembly parts use generic kinds, not feature-tree CAD; concept detail |
| Engineering drawings | 9.1 | Plate DXF/PDF/SVG checks plus five real STEP-HLR assembly GA sheets with title block, BOM summary, auto scale, deterministic output, one real centre-plane section view, three reference dimensions independently re-measured in a fresh subprocess (SHA and solid-count checks), boxed datum/GD&T frames, reference tolerance stack, and pending checker block | Reference annotations only, not ASME/ISO manufacturing GD&T; one section per sheet; checker approval PENDING; no human review |
| FEA correctness and mesh robustness | 9.2 | Coupon error 1.13%, mesh change <2%, reaction balance 0%, curved-tet fix verified; G7 bracket passes SF 6.729 and 0.1296 mm deflection; STEP-derived whole-vehicle frame FEA with class load cases, spring compliance, buckling, modal screening and a 3-D solid cross-check passes all five packs | Plate FEA is one family; whole-vehicle FEA remains reduced-order frame screening, the solid cross-check covers one cantilever, and connector links are not fully stress-screened |
| CAM planning and simulation | 8.8 | 2.5D G-code, heightmap stock removal, zero overcut, unsafe-ramp test rejected; G7 runs the plate CAM chain on a real pack bracket; review fields force human_review_status pending and cut_authorized false | Plate family only; no holder, fixture, or machine dynamics; human review still required; not full-vehicle CAM |
| Vehicle scope and scale fidelity | 9.3 | Bicycle to A380: five real STEP packs, 0.62 m to 79.75 m, exact envelopes, multi-level hierarchy, one root per subsystem, 9-51 explicit joints, CoG/inertia from STEP, five GA drawings with sections, BOM checks, scale-cheat rejected, attachment regression checks, aft-swept wings, all seven stages pass with zero overlap/missing mates/zero travel collisions, a negative overlap variant fails closed, strict interference passes all five packs, and the reusable planner builds all four classes through the real engine | Concept geometry; clearance moved some part families up to about 0.45 m; default interference mode is not a full pairwise clearance proof; representative fasteners and coarse detail parts; no OEM detail |
| Agent-facing closed loop | 9.5 | Real MCP server with nine tools; plate and bounded assembly sessions with cache, attempt budgets, and manifest/artifact-verifying finalize; real assembly loop fails, caches the failure, repairs, caches the pass, and finalizes; 10/10 plates | Examples are rule-based agents, not LLMs; local stdio only |
| Fail-closed contracts and safety | 9.6 | Strict schemas, parent/joint validation, hash/size/path checks, symlink rejection, timeouts, interference fails on positive overlap or missing required mate, assembly finalize requires the exact 11-artifact set and required stage checks, 5 G6 negatives, control-layer checks for all seven stages, 86 Rust tests, CAM pending-review fields | Local stdio only; no multi-user auth; manifest is not signed |
| Test depth and evidence | 9.5 | 86 Rust + 201 Python tests, real G0–G7 harnesses, machine-readable results; quick all-in-one verify with planner tests and deterministic generators | Adapter suites run one folder at a time; no fuzzing; no visual review of every part |
| Reproducibility | 9.3 | Setup script, 340-URL environment lock with pinned micromamba SHA-256, deterministic generators, rerunnable default and strict gates with preserved failure pairs and partial-run protection, quick verify script; fresh local lock-built env imported the required tools; GitHub Actions passes Rust, quick, and full G6/G7; Docker context fix `26d9837` is verified in the next Actions run | Conda package files not individually digest-verified; strict worker loads build and interference in one process; A380 STEP is 62.58 MB; Docker base images tag-pinned, no local Docker engine |
| Documentation and reuse record | 9.3 | README, phase 2/3 contracts and addenda, CAM review doc, AGENTS, gate history, vehicle sources, third-party notices, production/operations/security/release docs, explicit limits | Review snapshot is ignored and not shipped; Docker run status is recorded from Actions, not a local build |
| **Average** | **9.3** | Minimum **8.8** | |

## Limits and honest notes

- **Plate loop scope:** one `mounting_plate` family with four holes, four corner fillets, and material `steel_1018_nominal`. The full FEA, drawing, and CAM chain applies only to this family.
- **Assembly scope:** five concept packs use eight generic solid kinds. They are not OEM-level detail definitions. Fastener schedules and detail parts (hub bearings, seals, gaskets, wiring and hydraulic branches, pumps) are representative and coarse, not complete OEM detail. Packs have multi-level parent chains and explicit joints; a reusable planner creates starter specs. Kinematics is 5-sample travel screening, not dynamics or continuous swept-volume proof.
- **Interference and mates:** `assembly_interference` detects positive overlaps and missing required mates, and classifies contact pairs as intended (explicit joint or direct hierarchy parent/child) or unexpected warnings. All five final packs pass default mode with zero overlap, zero missing required mates, and flagged unexpected contacts reported separately; a deliberately overlapping variant fails closed in G6. Default fast mode does not compute full pairwise clearance and is not a fully exact proof for unflagged shallow overlaps; strict mode passed on all five final packs with `full_exact_scan=true` and 0 pairs/0 overlap. No contact-stress or clearance-envelope acceptance is modelled.
- **Vehicle physics:** `vehicle_fea` is coarse STEP-derived 3-D frame screening with equivalent sections, lumped masses, per-node tire/gear spring compliance, class static load cases (including braking/traction, cornering roll transfer, hitch towing, landing/hard landing, wing lift/gust), Euler buckling, and lumped-mass modal screening. It is not detailed, certification, or design-allowable FEA. No detailed shell/solid FEA, fatigue, crash, thermal, aerodynamic, or multibody analysis exists. Connector links carry load and their demand is reported, not fully stress-screened. Kinematics checks 5 travel samples per joint and estimates clearance from the closest eight tessellated candidates; it is not a global-minimum or continuous swept proof. No full-vehicle CAM, production tolerance stack-up, or manufacturing release exists. G7 screens one plate bracket per pack under the generic plate load case only. Bicycle, car, and truck packs are not road-legal or type-approved. Airliner packs have no airworthiness, certification, or OEM-data value.
- **Assembly mass and inertia:** the BOM is an analytic screening roll-up; `assembly_integrity` independently measures STEP solid volumes with nominal densities and computes CoG, inertia, and principal moments using the parallel-axis theorem. Mapping assumes compound solid order matches spec order and checks each volume within 0.5%. It is not weighed data, includes no fuel, fluids, cargo, or people, counts overlapping solids, uses one material for whole wheels, and STEP carries geometry, not material assignments.
- **Assembly planning and scale:** the five packs describe the current vehicle coverage. `examples/vehicles/vehicle_planner.py` is a deterministic starter planner (class, envelope, subsystem list, optional detail placement) that produces a valid `AssemblySpec`; it is not an LLM or OEM layout generator. Other designs in those classes need edited/new specs. Large assemblies are checked by counts, bounds, volume, mass properties, hierarchy, and BOM arithmetic, not by visual inspection of every part.
- **FEA:** linear elastic, small-strain, static only. The end load is spread over a narrow band, not a true point load. Peak stress includes clamp-edge concentration. No contact, plasticity, buckling, fatigue, thermal, or dynamic analysis. Not a certified design allowable.
- **Mesh robustness:** high-order optimization fixed the tested curved-tet inversions (plate-06 at 8.0 mm, plate-09 at 17.0 mm), but it is not a proof for every shape. A solver failure still fails closed.
- **Drawings:** automated checks only. Plate sheets have four DXF dimensions. Assembly sheets are concept GA views from real STEP HLR plus one real centre-plane section view, three reference-only overall dimensions independently re-measured in a separate fresh subprocess (SHA and solid-count checked), boxed reference datum/feature-control frames, and an assumed-tolerance stack-up; they are not ASME/ISO manufacturing drawings. Checker approval is `PENDING`; no machinist or drawing checker has reviewed them.
- **CAM:** 2.5D heightmap simulation for the plate family only. G7 runs it on one bracket per pack under the generic load case. No holder, clamp, fixture, or machine-dynamics collision model. Do not cut metal without human review.
- **Packaging and CI:** `Dockerfile`, `.github/workflows/ci.yml`, and `scripts/environment.lock.txt` exist. The lock pins 340 package URLs and a micromamba SHA-256. CI runs Rust, quick verification, a Docker build with smoke/adapter/planner tests in the runtime image, and heavy G6/G7 on pushes to `main`; strict interference is manual dispatch. GitHub Actions references are SHA-pinned; base images are tag-pinned. Docker was not installed on the authoring host, so local Docker is unverified; the current tree's Actions run is reported in the release notes.
- **Gate 0:** text-to-cad used its own CalculiX 2.23 pin; the loop uses CalculiX 2.24. SolidCraft has no FEA command. Gate 0 tools are not installed by `scripts/setup_toolchain.sh`.
- **Environment:** tool binaries live under `/tmp/loop-tools/` and are not committed. Re-run `scripts/setup_toolchain.sh` on a fresh machine. Generated evidence under `.runs/` is ignored; `tests/gates/RESULTS.json`, `tests/gates/assembly_results.json`, `tests/gates/qualification_results.json`, `gate0/`, and the generated vehicle JSON packs keep the recorded results.
- **`review/`:** older AeroForge review material is ignored by git. Reuse is recorded in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md), and the owner's reuse-permission note is in [`AGENTS.md`](AGENTS.md).

## License and reuse

Project code is Apache-2.0 (`LICENSE`). Third-party tools, reference code, versions, and the owner's reuse-permission note are recorded in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). The drawing projection helpers adapted from AeroForge are documented in [`adapters/draw/README.md`](adapters/draw/README.md).
