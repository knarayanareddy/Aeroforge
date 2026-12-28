# Loop Engine

Deterministic CAD / CAM / FEA loop engine for AI agents. It has two layers:

1. **Single-part plate loop:** builds a `mounting_plate`, checks the geometry independently, runs a real 3-D finite-element solve, checks constraints, makes an engineering drawing, plans and simulates CAM, and returns a hash-verified manifest. An agent revises the design until the deterministic gates pass.
2. **Multi-part assembly layer:** builds full-scale vehicle concepts as one STEP compound from a `loop.assembly-spec.v1` contract, then runs four real stages: build, independent QA, independent mass properties/hierarchy, and a concept general-arrangement drawing from STEP hidden-line views. Five benchmark packs are included: bicycle, car, box truck, Boeing 757-200, and Airbus A380-800. Each pack has a parent hierarchy and one steel `mounting_plate` bracket that can be qualified through the full eight-stage plate loop with `qualify-component`.

**Current status (2026-12-28):** Gates 0–5, the ten-plate MCP loop (10/10), **G6** (5/5 four-stage packs, 4/4 negatives, MCP repair loop), and **G7** (5/5 pack plate qualifications, 12 hashed artifacts each) passed. `bash scripts/verify_all.sh --quick --with-generators` also passed (72 Rust tests, smoke, 8 adapter suites, deterministic generators). Gate 2 and all drawing gates are automated-only: no human machinist or checker reviewed the sheets. Docker and GitHub Actions were **not** run here. Details: [`tests/gates/GATES.md`](tests/gates/GATES.md), [`tests/gates/RESULTS.json`](tests/gates/RESULTS.json), [`tests/gates/ASSEMBLY_GATE.md`](tests/gates/ASSEMBLY_GATE.md), [`tests/gates/QUALIFICATION_GATE.md`](tests/gates/QUALIFICATION_GATE.md), and [`docs/PRODUCTION_READINESS.md`](docs/PRODUCTION_READINESS.md).

The plate loop is a working v1 for one family. The assembly layer is a working concept-geometry v2 across five vehicle classes with hierarchy, mass properties, GA drawings, and one qualified plate per pack. It is **not** a complete OEM-level detail design, a clash-free assembly, or a production/certification tool. **The ultimate goal (production-ready detailed vehicles, 9 on every rubric dimension) is not reached.** Read the limits before treating any pack as engineering data.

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
        +-- Assembly loop (four stages) ---------------------------------------+
        |   +--> assembly_build     (CadQuery) -> STEP, meta, BOM              |
        |   +--> assembly_check     (CadQuery) -> independent assembly-qa       |
        |   +--> assembly_integrity (CadQuery/OCP) -> mass, CoG, inertia, tree  |
        |   +--> assembly_draw      (OCP + ReportLab) -> SVG, PDF, JSON GA      |
        |   +--> Rust control checks (counts, scale, mass, CoG, inertia, tree)  |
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
| `adapters/assembly_draw` | Real STEP hidden-line-removal views, title block, BOM summary -> SVG, PDF, JSON |
| `crates/loop-engine/src/qualification.rs` | `qualify-component`: one pack plate through the full plate loop |
| `docs/CONTRACTS.md` | Source of truth for the plate loop, units, stage order, fail-closed rules |
| `docs/ASSEMBLY_CONTRACTS.md` | Source of truth for the assembly layer, kinds, formulas, QA checks, vehicle classes |
| `docs/ASSEMBLY_PHASE2.md` | Phase 2 addendum: hierarchy, integrity, GA drawings, four-stage pipeline, component qualification |
| `docs/PRODUCTION_READINESS.md` | Honest readiness status, verified items, and open gaps |
| `docs/OPERATIONS.md`, `docs/SECURITY.md`, `docs/RELEASE_CHECKLIST.md` | Operations, trust model, and release checklist |
| `scripts/verify_all.sh`, `scripts/smoke_test.sh` | All-in-one verification (quick subset or full G6+G7) and fast smoke test |
| `Dockerfile`, `.github/workflows/ci.yml` | Packaging/CI files, **unverified on this host** (no Docker engine; workflow not run on GitHub) |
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

# 5) Run the four-stage assembly pipeline on one pack, e.g. the bicycle.
target/release/loop-engine evaluate-assembly \
  --spec schemas/examples/assemblies/bicycle.json \
  --out .runs/bicycle; echo "exit=$?"

# 6) Qualify the bicycle's plate bracket through the full plate loop.
target/release/loop-engine qualify-component \
  --assembly schemas/examples/assemblies/bicycle.json \
  --component frame.mounting_plate \
  --out .runs/bicycle-plate; echo "exit=$?"

# 7) Gate G6: five packs, four negatives, and the MCP repair loop (about 4.5 minutes here).
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py

# 8) Gate G7: qualify one plate from each pack (about 42 seconds).
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_qualification_gate.py

# 9) Close the assembly loop over MCP: too-short car envelope -> fails -> repair -> passes.
python3 examples/assembly_loop_agent.py --require-revision

# 10) All-in-one verification. --quick skips G6/G7 (not a release sign-off).
bash scripts/verify_all.sh                 # Rust, smoke, 8 adapter suites, G6, G7
bash scripts/verify_all.sh --quick --with-generators
```

If you install the tools somewhere else, set `LOOP_PYTHON`, `LOOP_PYTHON_LIB`, and `LOOP_ADAPTER_ROOT`. The engine defaults to `/tmp/loop-tools/gate0-env/bin/python`, `/tmp/loop-tools/gate0-env/lib`, and `<repo>/adapters`.

### CLI behavior

- Exit `0`: full chain passed, all eight stages passed, manifest written.
- Exit `2`: manifest written, but at least one stage failed or was skipped. Constraints failure and incomplete runs use this code.
- Exit `1`: invalid input, adapter failure, contract violation, or I/O error; JSON error is printed to stderr.
- `--skip-fea`, `--skip-draw`, and `--skip-cam` support focused tests. The manifest marks skipped stages and sets `overall_status = "incomplete"`, never `"passed"`.
- `evaluate-assembly --spec <file> --out <dir> [--drawing-spec <file>]` runs four stages (`assembly_build`, `assembly_check`, `assembly_integrity`, `assembly_draw`) and writes `assembly-manifest.json` plus eight hashed artifacts. Exit `0`: all four stages passed; exit `2`: manifest written but a stage failed or was blocked; exit `1`: invalid input or adapter/contract error. A failed QA stage blocks integrity and drawing.
- `qualify-component --assembly <file> --component <id> --out <dir>` runs the full plate loop on one `kind=plate`, `steel_1018_nominal` component. Exit codes mirror `evaluate`: `0` passed, `2` plate manifest written but constraints/solver/CAM failed, `1` invalid input. It is component screening under the generic plate load case, not a vehicle load case.

### MCP tools

`target/release/loop-engine mcp` serves newline-delimited JSON-RPC 2.0 over stdin/stdout. It supports `initialize`, `ping`, `tools/list`, and `tools/call` with five tools:

1. `start_session` — create a durable session with one constraint set, one analysis spec, and optional drawing metadata.
2. `evaluate_design` — run the full chain for one design. Returns metrics, stage checks, violations, and manifest path. Repeated identical designs use the cache and do not spend an attempt.
3. `get_session` — read history, best passing design, and remaining attempts.
4. `finalize_design` — succeed only when that exact design has a passing full-chain manifest on disk. The manifest is re-verified. Skipped or failed stages are rejected.
5. `evaluate_assembly` — stateless four-stage build -> QA -> integrity -> drawing run for one `loop.assembly-spec.v1` vehicle concept. Each call gets a fresh run directory under the session store and returns the manifest and path. It does not accept a caller-chosen path.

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

Contracts: [`docs/ASSEMBLY_CONTRACTS.md`](docs/ASSEMBLY_CONTRACTS.md) and the phase 2 addendum [`docs/ASSEMBLY_PHASE2.md`](docs/ASSEMBLY_PHASE2.md). The layer uses eight generic solid kinds (`box`, `plate`, `tube`, `rod`, `wheel`, `wing`, `fuselage`, `nacelle`) and 11 nominal materials. A pack is a component list with repeat patterns and optional `parent` links. Every benchmark pack has exactly one root per subsystem and one level of parent links.

`evaluate-assembly` runs four stages:

1. **`assembly_build`** — CadQuery expands every instance into real B-rep geometry, fuses each wheel into one solid, builds hollow airfoil/ellipse lofts for wings and fuselages, and exports one STEP compound, metadata, and BOM (with `parent`, `roots`, `parent_links`).
2. **`assembly_check`** — independent STEP re-import verifies nine checks: valid solids, exact solid count, bounds inside the envelope, scale ratio in `[0.98, 1.002]`, volume within 0.5% of analytic, BOM mass within budget, materials resolved, required subsystems present, and instance budget.
3. **`assembly_integrity`** — independent STEP re-import maps solids in contract order, checks volume mapping, measured mass vs BOM (≤0.5%), CoG inside the envelope, finite symmetric positive inertia (parallel-axis roll-up and principal moments), and strict hierarchy (one root per subsystem). It does **not** check interference or clearance.
4. **`assembly_draw`** — real OCP hidden-line-removal TOP/SIDE/FRONT views from STEP; auto scale; title block with `CONCEPT - NOT FOR MANUFACTURE`; BOM summary; outputs SVG, one-page deterministic PDF, and JSON.

Five benchmarks pass the full four-stage pipeline and Gate G6 (measured 2026-12-28):

| Pack | File | Types | Instances | Extents L x W x H (m) | BOM mass / budget (kg) | CoG x,y,z (m) | GA scale / views | STEP MB | Time (s) |
| --- | --- | ---: | ---: | --- | --- | --- | --- | ---: | ---: |
| City bicycle | `bicycle.json` | 77 | 80 | 1.800 x 0.620 x 1.100 | 15.2 / 20.0 | 0.809, -0.004, 0.504 | 1:20 / 4 | 2.21 | 16.7 |
| Four-door sedan | `car.json` | 240 | 268 | 4.700 x 1.850 x 1.450 | 1,702.5 / 2,000.0 | 2.006, -0.013, 0.555 | 1:25 / 4 | 4.17 | 16.0 |
| Class 6 box truck | `truck.json` | 304 | 437 | 8.500 x 2.500 x 3.400 | 10,951.3 / 12,000.0 | 3.569, 0.003, 1.227 | 1:50 / 4 | 7.47 | 27.9 |
| Boeing 757-200 | `boeing_757_200.json` | 184 | 979 | 47.320 x 38.050 x 13.560 | 88,640.5 / 115,680.0 | 19.540, -0.003, 5.044 | 1:250 / 3 | 19.37 | 55.1 |
| Airbus A380-800 | `airbus_a380_800.json` | 342 | 2,319 | 72.720 x 79.750 x 24.090 | 321,021.0 / 575,000.0 | 26.354, -0.001, 9.051 | 1:500 / 3 | 52.37 | 104.6 |

What the packs contain, at component level:

- **Bicycle:** frame and fork tubes, stays, 24-spoke wheels, rotors, chainring, cranks, pedals, chain, cassette, derailleurs, brake calipers/levers/cables, saddle, grips, lights, reflectors, rack, fenders, and bolts.
- **Car:** body panels, roof, pillars, glass, lights, mirrors, bumpers, four 5-spoke wheels, rotors/calipers, control arms, springs, shocks, steering, engine, transmission, driveshaft, exhaust, cooling, battery, fuel tank, and cabin parts.
- **Truck:** ladder frame, crossmembers, cargo box panels/floor/doors/ribs, cab, glass, mirrors, steps, six wheels, axles, leaf springs, shocks, steering, engine, transmission, exhaust stack, cooling, fuel/air tanks, batteries, seats, and brake chambers.
- **757-200:** fuselage sections/nose/tail, swept dihedral wings and empennage, two engine nacelles/fans/pylons, landing gear with six wheels, windows, doors, floor beams, frames, 200 seats, cargo containers, and systems. Overall envelope matches public 757-200 dimensions.
- **A380-800:** double-deck fuselage barrel, nose/tail, swept wings and empennage, four engines, 22-wheel landing gear, windows, doors, frames, 555 seats, cargo, and systems. Overall envelope matches public A380-800 dimensions.

Each pack also has one steel `mounting_plate` bracket (`frame.mounting_plate`, `body.mounting_plate`, `chassis.mounting_plate`, `cabin.mounting_plate` in both airliners). Gate G7 runs `qualify-component` on those five brackets through the full plate loop. All five pass: 12 hashed artifacts, 8 stages, mass 0.882 kg, safety factor 6.729 (min 2.0), fine-mesh deflection 0.1296 mm (limit 1.0 mm), mesh change 0.226%/2.275% (limit 5%), CAM passed. The same bracket geometry is used in each pack; it is a real pack component screened under the **generic plate load case**, not a vehicle load case. Results: [`tests/gates/QUALIFICATION_GATE.md`](tests/gates/QUALIFICATION_GATE.md).

Generate or verify the packs with `python3 examples/vehicles/generate_road_vehicles.py`, `python3 examples/vehicles/generate_airliners.py`, and the gate harness. Sources and assumptions: [`examples/vehicles/road_sources.md`](examples/vehicles/road_sources.md) and [`examples/vehicles/air_sources.md`](examples/vehicles/air_sources.md).

These are **concept geometry packs**. They are not OEM drawings, not airworthy, not road-legal, and not manufacturing releases. See the limits section below.

### What phase 2 added and what still blocks the ultimate goal

Phase 2 added: optional parent hierarchy (validated in Rust and adapters, one root per subsystem in packs), independent mass/CoG/inertia roll-up from STEP, independent strict hierarchy checks, real STEP-based assembly GA drawings, a four-stage assembly manifest, a plate bracket in every pack, and `qualify-component` with Gate G7.

The ultimate goal is still **not** met:

1. **No clash-free assembly evidence:** `assembly_integrity` does not check part-to-part interference, clearance, or contacts. Earlier probing found many overlapping solids in the bicycle pack; the packs are not clash-free.
2. **Part realism and OEM detail:** parts are still generic kinds; fasteners, seals, wiring branches, bearings, hydraulic routing, and many brackets are absent or coarse. Hierarchy is one level in the packs; there are no mates, joints, or kinematics.
3. **Vehicle-level physics:** no whole-vehicle FEA, multiple load cases, buckling, modal, fatigue, crash, thermal, aerodynamic, or multibody analysis. G7 screens one bracket per pack under the generic plate load case only.
4. **Manufacturing data:** no full-vehicle CAM, GD&T, tolerance stack-up, assembly instructions, or human checker/machinist approval. Assembly sheets are concept GA drawings, clearly marked `CONCEPT - NOT FOR MANUFACTURE`.
5. **Certification and operations:** no road-legal or airworthiness evidence, no type approval, no OEM data. Docker and GitHub Actions packaging are present but unverified on this host.

The self-assessment below reflects these gaps; it is not 9 on every dimension.

## Gate results

Plate results below are from the gate rerun after the FEA mesh-robustness fix; Gate G4 was re-run on 2026-12-28 after the MCP tool list changed. Assembly results are from the full 2026-12-28 rerun after the wheel rule, phase 2, and hierarchy changes. Harnesses: `tests/gates/run_gates.py`, `tests/gates/run_assembly_gates.py`, and `tests/gates/run_qualification_gate.py`; evidence under `.runs/gates/` (ignored by git, regenerated by the harnesses).

| Gate | Status | Result |
| --- | --- | --- |
| G0 | passed | Ten-plate engine bake-off; text-to-cad CAD/drawing/FEA 10/10/10, SolidCraft 10/10/0 |
| G1 | passed | 10/10 geometry QA; tampered STEP rejected; invalid spec rejected |
| G2 | passed automated only | 10/10 drawing checks: DXF audit, 4 native dimensions, layers, title, one-page PDF, SVG; **no human machinist review** |
| G3 | passed | Coupon 1.131%; mesh convergence on two plates; reaction 0%; adapter negatives pass |
| G4 | passed | Real MCP session: 6 mm fails, revises to 8 mm, passes, finalizes after 2 evaluations |
| G5 | passed | Full CLI exit 0; eight stages; 12 hashes; CAM clean; unsafe ramp rejected |
| G5B | passed | 10/10 plates finalized through real MCP; no manual edits; 300.3 s summed per-plate time |
| G6 | passed | 5/5 packs through build, QA, integrity, and drawing; 8 hashed artifacts per pack; 4/4 negatives; MCP repair loop fails then passes |
| G7 | passed | 5/5 pack plate brackets through all eight plate stages; 12 hashed artifacts each; SF 6.729, deflection 0.1296 mm, mesh 0.226%/2.275%, CAM clean |
| Quick verification | passed | `verify_all.sh --quick --with-generators`: 72 Rust tests, smoke, 8 adapter suites, deterministic generators; G6/G7 not run by this mode |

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
| Rust workspace | 72 | `cargo test --workspace` |
| CAD build adapter | 26 | `cd adapters/cad_build && pytest test_adapter.py -q` |
| CAD check adapter | 9 | `cd adapters/cad_check && pytest test_cad_check_adapter.py -q` |
| Drawing adapter | 20 | `cd adapters/draw && pytest test_adapter.py -q` |
| FEA adapter | 7 | `cd adapters/fea_solve && pytest test_adapter.py -q` |
| Assembly build adapter | 27 | `cd adapters/assembly_build && pytest test_adapter.py -q` |
| Assembly check adapter | 13 | `cd adapters/assembly_check && pytest test_assembly_check_adapter.py -q` |
| Assembly integrity adapter | 15 | `cd adapters/assembly_integrity && pytest test_assembly_integrity_adapter.py -q` |
| Assembly draw adapter | 10 | `cd adapters/assembly_draw && pytest test_adapter.py -q` |
| Gate harness | G0–G5 + G5B + G6 + G7 | `tests/gates/run_gates.py --gates 1,2,3,4,5`, `examples/ten_plate_e2e.py`, `tests/gates/run_assembly_gates.py`, and `tests/gates/run_qualification_gate.py` |

For Python commands, use `LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib /tmp/loop-tools/gate0-env/bin/python -m pytest ...` and run each adapter suite from its own folder (all adapters have a module named `adapter`). `bash scripts/verify_all.sh --quick` does this in one command.

The Rust count is `loop-assembly` 36 + `loop-core` 9 + `loop-cam` 9 + engine unit 2 + engine control integration 16 = 72. Python is 62 plate-loop tests + 65 assembly adapter tests (27 build, 13 check, 15 integrity, 10 draw) = 127. The gate harnesses run the real binaries and adapters; they use no mocks. `verify_all.sh --quick --with-generators` passed on 2026-12-28, including the 8 adapter suites and deterministic generator comparison.

## Self-assessment against the rubric

Scores are a self-assessment from the evidence in this repository, not an external audit. **The board is not all 9s:** the average is 9.2 and the minimum is 8.7. Two dimensions remain below 9.0 (CAM 8.8, reproducibility 8.7); vehicle designs are not production-ready.

| Dimension | Score | Evidence | Main gap |
| --- | ---: | --- | --- |
| Gate 0 bake-off and engine choice | 9.5 | Ten real plates, two engines, saved artifacts, clear recommendation | Older SolidCraft split; no FEA in SolidCraft |
| CAD build and independent QA | 9.4 | 10/10 plate QA; 5/5 vehicle packs, 4,083 instances; independent QA and solid-mapping checks; tamper and scale negatives | Assembly parts use generic kinds, not feature-tree CAD; concept detail |
| Engineering drawings | 9.0 | Plate DXF/PDF/SVG checks plus five real STEP-HLR assembly GA sheets with title block, BOM summary, auto scale, deterministic output, and automated gates | No dimensions/GD&T/sections on GA sheets; no human machinist or checker review; GA sheets are concept only |
| FEA correctness and mesh robustness | 9.0 | Coupon error 1.13%, mesh change <2%, reaction balance 0%, curved-tet fix verified; G7 real pack bracket passes SF 6.729 and 0.1296 mm deflection | Plate family only; G7 uses the generic load case, not a vehicle load case; no full-vehicle FEA |
| CAM planning and simulation | 8.8 | 2.5D G-code, heightmap stock removal, zero overcut, unsafe-ramp test rejected; G7 runs the plate CAM chain on a real pack bracket | Plate family only; no holder, fixture, or machine dynamics; human review still required; not full-vehicle CAM |
| Vehicle scope and scale fidelity | 9.0 | Bicycle to A380: five real STEP packs, 0.62 m to 79.75 m, exact envelopes, parent hierarchy, one root per subsystem, CoG/inertia from STEP, five GA drawings, BOM and subassembly checks, scale-cheat rejected | Concept geometry; no interference/clearance gate, no mates/kinematics, no OEM detail or fasteners completeness, no vehicle-load physics |
| Agent-facing closed loop | 9.4 | Real MCP server, five tools, sessions/caching/finalize for plates, failed-then-repaired four-stage assembly loop, 10/10 plates | Assembly tool is stateless and has no attempt budget; examples are rule-based |
| Fail-closed contracts and safety | 9.4 | Strict schemas, parent validation, hash/size/path checks, symlink rejection, timeouts, 4 G6 negatives, control-layer checks for all four stages, 72 Rust tests | Local stdio only; no multi-user auth |
| Test depth and evidence | 9.4 | 72 Rust + 127 Python tests, real G0–G7 harnesses, machine-readable results; quick all-in-one verify passed | Adapter suites run one folder at a time; no fuzzing; no visual review of every part |
| Reproducibility | 8.7 | Setup script, pinned tool versions, lockfile, deterministic generators, rerunnable gates, quick verify script | Dockerfile and CI workflow are unverified; conda/micromamba downloads are not digest-verified; A380 STEP is 52 MB |
| Documentation and reuse record | 9.4 | README, phase 2 contract/addendum, AGENTS, gate history, vehicle sources, third-party notices, production/operations/security/release docs, explicit limits | Review snapshot is ignored and not shipped; Docker/CI claims are marked unverified |
| **Average** | **9.2** | Minimum **8.7** | |

## Limits and honest notes

- **Plate loop scope:** one `mounting_plate` family with four holes, four corner fillets, and material `steel_1018_nominal`. The full FEA, drawing, and CAM chain applies only to this family.
- **Assembly scope:** five concept packs use eight generic solid kinds. They are not OEM-level detail definitions. Fasteners, seals, wiring branches, bearings, hydraulic routing, and many brackets are absent or coarse. Packs have a one-level parent forest with no mates, joints, or kinematic motion.
- **Interference and clearance:** `assembly_integrity` checks mapped mass, CoG, inertia, and hierarchy only. It does **not** check part-to-part interference, clearance, or contacts. Earlier probing found many overlapping solids in the bicycle pack; the packs are not clash-free.
- **Vehicle physics:** no full-vehicle FEA, crash, fatigue, buckling, modal, thermal, aerodynamic, or multibody analysis. No full-vehicle CAM plan, tolerance stack-up, or manufacturing release. G7 screens one plate bracket per pack under the generic plate load case only. Bicycle, car, and truck packs are not road-legal or type-approved. Airliner packs have no airworthiness, certification, or OEM-data value.
- **Assembly mass and inertia:** the BOM is an analytic screening roll-up; `assembly_integrity` independently measures STEP solid volumes with nominal densities and computes CoG, inertia, and principal moments using the parallel-axis theorem. Mapping assumes compound solid order matches spec order and checks each volume within 0.5%. It is not weighed data, includes no fuel, fluids, cargo, or people, counts overlapping solids, uses one material for whole wheels, and STEP carries geometry, not material assignments.
- **Assembly planning and scale:** the five packs describe the current vehicle coverage. Other designs in those classes need new `AssemblySpec` files; there is no automatic text-to-vehicle planner. Large assemblies are checked by counts, bounds, volume, mass properties, hierarchy, and BOM arithmetic, not by visual inspection of every part.
- **FEA:** linear elastic, small-strain, static only. The end load is spread over a narrow band, not a true point load. Peak stress includes clamp-edge concentration. No contact, plasticity, buckling, fatigue, thermal, or dynamic analysis. Not a certified design allowable.
- **Mesh robustness:** high-order optimization fixed the tested curved-tet inversions (plate-06 at 8.0 mm, plate-09 at 17.0 mm), but it is not a proof for every shape. A solver failure still fails closed.
- **Drawings:** automated checks only. Plate sheets have four DXF dimensions; assembly sheets are concept GA views from real STEP HLR with no dimensions, GD&T, sections, or tolerance stack-up, and every sheet carries `CONCEPT - NOT FOR MANUFACTURE`. No machinist or drawing checker has reviewed them.
- **CAM:** 2.5D heightmap simulation for the plate family only. G7 runs it on one bracket per pack under the generic load case. No holder, clamp, fixture, or machine-dynamics collision model. Do not cut metal without human review.
- **Packaging and CI:** `Dockerfile` and `.github/workflows/ci.yml` exist, were syntax-checked, and are marked unverified. Docker was not installed here and GitHub Actions was not run. Base images/actions and tool download URLs are not digest-pinned.
- **Gate 0:** text-to-cad used its own CalculiX 2.23 pin; the loop uses CalculiX 2.24. SolidCraft has no FEA command. Gate 0 tools are not installed by `scripts/setup_toolchain.sh`.
- **Environment:** tool binaries live under `/tmp/loop-tools/` and are not committed. Re-run `scripts/setup_toolchain.sh` on a fresh machine. Generated evidence under `.runs/` is ignored; `tests/gates/RESULTS.json`, `tests/gates/assembly_results.json`, `tests/gates/qualification_results.json`, `gate0/`, and the generated vehicle JSON packs keep the recorded results.
- **`review/`:** older AeroForge review material is ignored by git. Reuse is recorded in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md), and the owner's reuse-permission note is in [`AGENTS.md`](AGENTS.md).

## License and reuse

Project code is Apache-2.0 (`LICENSE`). Third-party tools, reference code, versions, and the owner's reuse-permission note are recorded in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). The drawing projection helpers adapted from AeroForge are documented in [`adapters/draw/README.md`](adapters/draw/README.md).
