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
| Assembly loop | Seven stages: build, independent QA, integrity (mapped mass, CoG, inertia, hierarchy), interference with mate classification, kinematics/ROM plus STEP motion collision/clearance screening, STEP-derived coarse whole-vehicle frame FEA with buckling/modal screening, and concept GA drawing with section view and independent STEP re-measurement. G6 verifies all seven stages pass with zero interference pairs, zero overlap volume, zero missing required mates, and zero motion collisions; a deliberately overlapping variant fails closed at interference. G6 also runs negatives and a bounded MCP repair/cache/finalize loop on a collision-free fixture. |
| Component qualification | G7 runs `qualify-component` on one steel plate bracket from each pack through the full eight-stage plate loop under the generic plate load case. This is component screening, not a vehicle load case. |
| Fail-closed control | Strict schemas, SI units, mm STEP, unknown-field/NaN rejection, separate-process adapters, timeouts, symlink/path rejection, artifact size/SHA-256 checks, and deterministic Rust pass/fail logic. |
| Environment lock | `scripts/environment.lock.txt` pins 340 package URLs; micromamba 2.10.0 is pinned by URL and SHA-256. A fresh local environment imported CadQuery, ezdxf, ReportLab, pypdf, NumPy, pytest, Gmsh, and CalculiX. |
| MCP | Local stdio JSON-RPC with nine tools; plate and assembly sessions have cache, attempt budgets, and manifest/artifact-verifying finalize; `evaluate_assembly` remains the stateless one-shot form. See `examples/closed_loop_agent.py` and `examples/assembly_loop_agent.py`. |

## Verified locally, not on the target platform

- **Docker:** no Docker engine was available on the authoring host. GitHub
  Actions run `52833780416` for commit `dd9697b` built `Dockerfile` and passed
  the non-root runtime smoke, adapter, and planner tests; run `52828665763`
  had failed because `gate0/examples.json` was excluded, fixed in commit
  `26d9837`. The base images remain tag-pinned, not digest-pinned.
- **GitHub Actions:** run `52833780416` for commit `dd9697b` passed all jobs:
  Rust workspace, pinned quick verification, full G6/G7, and Docker build plus
  non-root runtime tests. The authoring host has no Docker engine. The
  documentation-only follow-up commit is checked by the next run.
- **Running as a service:** the MCP server is local stdio and has no
  authentication, multi-user isolation, or network hardening.

## Known gaps (do not describe these as done)

| Gap | Current state |
| --- | --- |
| Part-to-part interference and clearance | `assembly_interference` detects overlaps and missing required mates, and fails closed on any positive common volume or missing mate. All five packs pass in default mode with zero interference pairs, zero overlap volume, and zero missing required mates; G6 negative E proves a deliberately overlapping variant still fails closed. Touching contacts are reported separately and classified. Default mode does not compute full pairwise clearance; strict mode is available and passed on all five final packs with zero pairs and zero overlap (`full_exact_scan=true`, recorded in `tests/gates/STRICT_INTERFERENCE.md`). |
| Contacts and clearance acceptance | Touching pairs are reported separately and classified as intended (explicit joint or direct hierarchy parent/child) or unexpected contacts (warnings, not hidden). Required mates are checked against the resolved joint parent with exact solid distance. There is no contact-stress or clearance-envelope acceptance model. |
| Mates, joints, kinematics | Multi-level hierarchy and explicit revolute/prismatic/fixed/spherical/cylindrical joints exist. Kinematics is topology plus 5-sample travel screening with STEP collision and an 8-candidate clearance estimate; joint origins are child centres, not modelled hinge lines. No dynamics, contact stress, continuous swept-volume, or occupant-clearance proof. |
| Full-vehicle FEA | Coarse reduced-order frame screening derived from re-imported STEP solids and the spec. It has geometry-derived members/sections, lumped masses, per-node tire/gear spring compliance, class-appropriate static load cases (including braking/traction, cornering roll transfer, hitch towing, landing/hard landing, wing lift/gust), Euler buckling screening, and lumped-mass modal screening. It is not detailed shell/solid FEA and has no fatigue, crash, thermal, aerodynamic, or multibody analysis. Not a certification model. |
| Full-vehicle CAM | None. CAM is 2.5D heightmap planning for the plate family only; no holder/fixture/machine-dynamics model. CAM artifacts carry `review.human_review_status: "pending"` and `review.cut_authorized: false`; the engine never authorizes cutting metal. Human machinist review is required before any cut. |
| Drawings | Plate drawings have automated checks only. Assembly sheets are concept GA views from STEP HLR plus one real centre-plane section view, three measured reference dimensions independently re-measured in a fresh subprocess (SHA and solid-count checks), reference-only datum/GD&T-style callouts, and an assumed-tolerance stack-up. They are not ASME/ISO manufacturing drawings. Checker approval is always `PENDING`; no human checker reviewed them. |
| OEM detail | Generic solid kinds, representative fastener schedules, and coarse detail parts (hub bearings, seals, gaskets, wiring and hydraulic branches, pumps). Not OEM data and not a complete fastener schedule. |
| Mass properties | Mass and inertia use measured STEP volume with nominal material densities; no weighed parts, fluids, fuel, cargo, or people; wheels use one material. |
| Airworthiness / road legality | No certification, type approval, or engineering sign-off. |
| Assurance breadth | No fuzzing, formal verification, or multi-platform benchmark. Tests are strong but finite. |
| Environment portability | Setup downloads micromamba and conda packages from the network; binaries live outside git. Packages are pinned in `scripts/environment.lock.txt`. CI includes Docker build/smoke/adapter/planner checks and full G6/G7; see `SECURITY.md` and the release notes for the latest observed Actions run. |

## Release gate

Do not call a build production-ready while any item above that affects the
intended use remains open. Use [`RELEASE_CHECKLIST.md`](RELEASE_CHECKLIST.md)
and report exactly which commands were run, with exit codes, and which were not.

For safe operation and limits, read [`OPERATIONS.md`](OPERATIONS.md) and
[`SECURITY.md`](SECURITY.md). For contract detail, read
[`CONTRACTS.md`](CONTRACTS.md), [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md),
[`ASSEMBLY_PHASE2.md`](ASSEMBLY_PHASE2.md), and
[`ASSEMBLY_PHASE3.md`](ASSEMBLY_PHASE3.md).
