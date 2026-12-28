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

Run `bash scripts/verify_all.sh` for the full current check (Rust, all eight
adapter suites, smoke, G6, G7), or `bash scripts/verify_all.sh --quick` for the
fast subset. Saved gate outputs live under `tests/gates/`.

| Area | Evidence / meaning |
| --- | --- |
| Plate loop | Real CAD -> independent QA -> coarse/fine FEA -> mesh convergence -> constraints -> drawing -> CAM, with 12 hashed artifacts; G0–G5 and MCP plate loops are recorded in `tests/gates/RESULTS.json` and `GATES.md`. |
| Assembly loop | Five packs (bicycle, car, box truck, Boeing 757-200, A380-800) go through build, independent QA, integrity (mapped mass, CoG, inertia, hierarchy), and a concept GA drawing. G6 also runs negatives and an MCP repair loop. |
| Component qualification | G7 runs `qualify-component` on one steel plate bracket from each pack through the full eight-stage plate loop under the generic plate load case. This is component screening, not a vehicle load case. |
| Fail-closed control | Strict schemas, SI units, mm STEP, unknown-field/NaN rejection, separate-process adapters, timeouts, symlink/path rejection, artifact size/SHA-256 checks, and deterministic Rust pass/fail logic. |
| MCP | Local stdio JSON-RPC with five tools; plate sessions have cache/finalize; `evaluate_assembly` is stateless. See `examples/closed_loop_agent.py` and `examples/assembly_loop_agent.py`. |

## Verified locally, not on the target platform

- **Docker:** `Dockerfile` is provided, but no Docker engine was available on
  the authoring host. Build it and run `scripts/smoke_test.sh` (or full
  `scripts/verify_all.sh`) inside the image before use. Base tags and the
  micromamba/conda downloads in `scripts/setup_toolchain.sh` are not pinned by
  digest.
- **GitHub Actions:** `.github/workflows/ci.yml` was syntax-checked locally but
  not executed on GitHub. The heavy G6/G7 job is manual-only
  (`workflow_dispatch` input `run_heavy_gates`).
- **Running as a service:** the MCP server is local stdio and has no
  authentication, multi-user isolation, or network hardening.

## Known gaps (do not describe these as done)

| Gap | Current state |
| --- | --- |
| Part-to-part interference and clearance | `assembly_integrity` does not check it. Concept packs can contain overlapping solids; do not treat them as clash-free. |
| Mates, joints, kinematics | No assembly mates, kinematic joints, or motion study. Hierarchy is a simple parent forest (one level in the benchmark packs). |
| Full-vehicle FEA | None. Only one plate per pack is screened under the generic plate load case. No crash, fatigue, buckling, modal, thermal, aerodynamic, or multibody analysis. |
| Full-vehicle CAM | None. CAM is 2.5D heightmap planning for the plate family only; no holder/fixture/machine-dynamics model. Human review is required before cutting metal. |
| Drawings | Plate drawings have automated checks only. Assembly sheets are concept GA views from STEP HLR with no dimensions, GD&T, sections, tolerance stack-up, or human checker approval. |
| OEM detail | Generic solid kinds, coarse or missing fasteners, seals, wiring branches, bearings, hydraulic routing, and many brackets. Not OEM data. |
| Mass properties | Mass and inertia use measured STEP volume with nominal material densities; no weighed parts, fluids, fuel, cargo, or people; wheels use one material. |
| Airworthiness / road legality | No certification, type approval, or engineering sign-off. |
| Assurance breadth | No fuzzing, formal verification, or multi-platform benchmark. Tests are strong but finite. |
| Environment portability | Setup downloads micromamba and conda packages from the network; binaries live outside git. Conda package versions are partly pinned (CadQuery 2.8.0, Gmsh 4.15.2, CalculiX 2.24, Python 3.11); some supporting packages are not. |

## Release gate

Do not call a build production-ready while any item above that affects the
intended use remains open. Use [`RELEASE_CHECKLIST.md`](RELEASE_CHECKLIST.md)
and report exactly which commands were run, with exit codes, and which were not.

For safe operation and limits, read [`OPERATIONS.md`](OPERATIONS.md) and
[`SECURITY.md`](SECURITY.md). For contract detail, read
[`CONTRACTS.md`](CONTRACTS.md), [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md),
and [`ASSEMBLY_PHASE2.md`](ASSEMBLY_PHASE2.md).
