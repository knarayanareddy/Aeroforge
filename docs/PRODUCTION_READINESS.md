# Production readiness

## Status

Loop Engine is a **production-oriented engineering loop for concept screening**.
It is not a certified design tool, and the vehicle packs are **not production-ready,
road-legal, airworthy, or manufacturing-release designs**.

Software readiness and design readiness are different:

- The control layer, contracts, adapter isolation, hash verification, and gates
  are built to fail closed and are exercised by real tests.
- The five vehicle packs are concept geometry. They intentionally simplify parts
  and do not contain the detail, analysis, or approval evidence a real product
  release needs.

A gate is verified only by a fresh run on the revision being released. Check
`tests/gates/` for the current recorded results and limits; do not rely on an
old README table or this document as gate evidence.

## What is verified by repository tests and gates

Run `bash scripts/verify_all.sh` for the full current check (Rust, all 11
adapter suites, smoke, G6, G7), or `bash scripts/verify_all.sh --quick` for the
fast subset. Saved gate outputs live under `tests/gates/`.

| Area | Evidence / meaning |
| --- | --- |
| Plate loop | Real CAD -> independent QA -> coarse/fine FEA -> mesh convergence -> constraints -> drawing -> CAM, with 12 hashed artifacts; G0–G5 and MCP plate loops are recorded in `tests/gates/RESULTS.json` and `GATES.md`. CAM now carries explicit pending human-review fields. |
| Assembly loop | Seven stages: build, independent QA, integrity (mapped mass, CoG, inertia, hierarchy), interference detection, kinematics/ROM, coarse whole-vehicle frame FEA, and concept GA drawing. G6 verifies all seven stages pass with zero interference pairs and zero overlap volume, and a deliberately overlapping variant fails closed at interference. G6 also runs negatives and an MCP repair loop on a collision-free fixture. |
| Component qualification | G7 runs `qualify-component` on one steel plate bracket from each pack through the full eight-stage plate loop under the generic plate load case. This is component screening, not a vehicle load case. |
| Fail-closed control | Strict schemas, SI units, mm STEP, unknown-field/NaN rejection, separate-process adapters, timeouts, symlink/path rejection, artifact size/SHA-256 checks, and deterministic Rust pass/fail logic. |
| Environment lock | `scripts/environment.lock.txt` pins 340 package URLs; micromamba 2.10.0 is pinned by URL and SHA-256. A fresh local environment imported CadQuery, ezdxf, ReportLab, pypdf, NumPy, pytest, Gmsh, and CalculiX. |
| MCP | Local stdio JSON-RPC with five tools; plate sessions have cache/finalize; `evaluate_assembly` is stateless. See `examples/closed_loop_agent.py` and `examples/assembly_loop_agent.py`. |

## Verified locally, not on the target platform

- **Docker:** `Dockerfile` is provided, but no Docker engine was available on
  the authoring host. Build it and run `scripts/smoke_test.sh` (or full
  `scripts/verify_all.sh`) inside the image before use.
- **GitHub Actions:** run `52284974468` for commit `7e87d51` completed with all
  required jobs successful; the optional heavy-gate job was skipped. This
  current phase-3 tree is committed and merged to `main` locally, but has not run in Actions.
- **Running as a service:** the MCP server is local stdio and has no
  authentication, multi-user isolation, or network hardening.

## Known gaps (do not describe these as done)

| Gap | Current state |
| --- | --- |
| Part-to-part interference and clearance | `assembly_interference` detects overlaps and fails closed on any positive common volume. All five packs pass in default mode with zero interference pairs and zero overlap volume, and G6 negative E proves a deliberately overlapping variant still fails closed. Touching contacts are reported separately. Default mode does not compute full pairwise clearance; strict mode is available and passed on all five final packs with zero pairs and zero overlap (`full_exact_scan=true`, recorded in `tests/gates/STRICT_INTERFERENCE.md`). |
| Contacts and clearance acceptance | Touching pairs are reported separately. There is no contact-stress or clearance-envelope acceptance model. |
| Mates, joints, kinematics | Multi-level hierarchy (depth 5-8) and explicit revolute/prismatic/fixed/spherical/cylindrical joints exist. Kinematics is topology plus single-joint range-of-motion sampling only: no dynamics, collision, swept volume, or occupant-clearance proof. |
| Full-vehicle FEA | Coarse reduced-order frame screening only. It has equivalent beam sections, lumped masses, rigid wheel supports, and four static cases. No detailed shell/solid FEA, suspension or landing-gear flexibility, buckling, fatigue, modal, crash, thermal, or aerodynamic analysis. Not a certification model. |
| Full-vehicle CAM | None. CAM is 2.5D heightmap planning for the plate family only; no holder/fixture/machine-dynamics model. CAM artifacts carry `review.human_review_status: "pending"` and `review.cut_authorized: false`; the engine never authorizes cutting metal. Human machinist review is required before any cut. |
| Drawings | Plate drawings have automated checks only. Assembly sheets are concept GA views from STEP HLR with measured reference dimensions, reference-only GD&T-style callouts, and an assumed-tolerance stack-up. They are not manufacturing drawings. Checker approval is always `PENDING`; no human checker reviewed them. |
| OEM detail | Generic solid kinds, representative fastener families, coarse or missing seals, wiring branches, bearings, hydraulic routing, and many brackets. Not OEM data and not a complete fastener schedule. |
| Mass properties | Mass and inertia use measured STEP volume with nominal material densities; no weighed parts, fluids, fuel, cargo, or people; wheels use one material. |
| Airworthiness / road legality | No certification, type approval, or engineering sign-off. |
| Assurance breadth | No fuzzing, formal verification, or multi-platform benchmark. Tests are strong but finite. |
| Environment portability | Setup downloads micromamba and conda packages from the network; binaries live outside git. Packages are pinned in `scripts/environment.lock.txt`, but Docker image build and a new Actions run on this worktree are unverified. |

## Release gate

Do not call a build production-ready while any item above that affects the
intended use remains open. Use [`RELEASE_CHECKLIST.md`](RELEASE_CHECKLIST.md)
and report exactly which commands were run, with exit codes, and which were not.

For safe operation and limits, read [`OPERATIONS.md`](OPERATIONS.md) and
[`SECURITY.md`](SECURITY.md). For contract detail, read
[`CONTRACTS.md`](CONTRACTS.md), [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md),
[`ASSEMBLY_PHASE2.md`](ASSEMBLY_PHASE2.md), and
[`ASSEMBLY_PHASE3.md`](ASSEMBLY_PHASE3.md).
