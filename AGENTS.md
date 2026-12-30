# Agent instructions

This repository is the CAD/CAM/FEA loop engine for AI agents. It has two layers:
the single-part plate loop and the multi-part vehicle assembly loop. The original
AeroForge review and Gate 0 study are in `review/` and `gate0/`.

## Owner permission and reuse

- The owner states that the license or permission needed to copy, reuse, and adapt any project referenced in the review and Gate 0 materials has been obtained.
- Do not reject a useful part of a referenced project only because of its license type. Take the parts that make this the best CAD/CAM/FEA loop engine for AI agents.
- Record the source project, commit or release, and what was reused in `THIRD_PARTY_NOTICES.md`.
- Never copy secrets, credentials, private data, or code that is unrelated to the engineering loop.

## Engineering rules

- Keep the agent-facing control layer in Rust.
- Keep native or Python engines behind a separate-process adapter with version checks, timeouts, and hash-checked output.
- The CAD builder must not approve its own geometry. Run an independent STEP re-import check. For assemblies, `assembly_check` must not import `assembly_build`, read its metadata, or trust its BOM.
- Every pass/fail result must come from deterministic code, not from an LLM.
- All contracts use SI units. Reject NaN, infinity, unknown fields, and mismatched schema versions.
- Fail closed. A timeout, missing file, malformed result, hash mismatch, or failed gate is a failure.
- CAM output is not safe to cut until stock-removal and collision checks pass. Keep this warning visible.
- Keep the plate loop working: one `mounting_plate` family with four holes, four corner fillets, and the full CAD -> QA -> FEA -> drawing -> CAM chain.
- Keep the assembly layer on `docs/ASSEMBLY_CONTRACTS.md` plus the phase 2 addendum `docs/ASSEMBLY_PHASE2.md` and phase 3 addendum `docs/ASSEMBLY_PHASE3.md`. It covers five to-scale concept packs (bicycle, car, box truck, Boeing 757-200, Airbus A380-800) with eight generic solid kinds and 11 materials.
- Component `parent` links are optional and structurally validated (existing parent, same subsystem, no self-parent, no cycles). Benchmark packs must have exactly one root per subsystem and a valid parent for every other component. `assembly_integrity` enforces that strict rule.
- `assembly_integrity`, `assembly_interference`, and `assembly_draw` must not import `assembly_build` or read its metadata/BOM. `assembly_draw` must project the real imported STEP, not bounding boxes or build metadata. All are separate-process adapters. `assembly_interference` fails on any positive common volume; default fast mode is not a full pairwise clearance or fully exact claim.
- Each benchmark pack must keep exactly one `steel_1018_nominal` `plate` mounting bracket with the phase 2 parameters, count 1, and an in-envelope position so `qualify-component` can run the full plate loop on a real pack part.
- `qualify-component` is generic plate component screening, not a vehicle load case. Never describe G7 as full-vehicle FEA, full-vehicle CAM, or a manufacturing release.
- The five benchmark packs pass `assembly_interference` in default mode with zero interference pairs and zero overlap volume. Strict mode (`LOOP_INTERFERENCE_STRICT=1`) also passed on all five final packs with zero pairs and zero overlap. Touching contacts are reported separately. Do not hide overlaps behind a waiver; keep the deliberate-overlap negative test in G6. Never describe assembly drawings as manufacturing drawings or as human-reviewed; dimensions/GD&T/tolerance stack are reference-only and checker approval stays `PENDING`.
- Do not claim Docker, GitHub Actions, or any unrun gate is verified. GitHub Actions run `52833780416` for commit `dd9697b` passed all jobs, including the Docker image build and non-root runtime smoke, adapter, and planner tests. The run before it, `52828665763`, failed on missing `gate0/examples.json`; commit `26d9837` fixed the Docker context and runtime copy. Docker is still unverified on this host (no container engine). Report what was actually run.
- To add a vehicle, add or generate a valid `AssemblySpec`, include every required subsystem for its class, reach the declared envelope on all three axes, and run the real assembly gate. Do not call a pack OEM data, airworthy, road-legal, or a manufacturing release.
- Never widen the scale window, volume tolerance, or solid-count check to make a pack pass. Fix the geometry, envelope, or spec instead.
- Run the gate tests before claiming a gate is complete. Record what passed and what could not be checked.

## Multi-agent work split

Use parallel agents only on disjoint files. The integration lead owns the root `Cargo.toml`, `crates/loop-core`, `crates/loop-engine`, cross-cutting docs, and the final gate rerun.

- **Hierarchy/contracts agent:** owns `crates/loop-assembly/**` (optional `parent`, validation, hierarchy helpers, analytic volumes, mass roll-up, hashing).
- **Base adapter agent:** owns `adapters/assembly_build/**` and `adapters/assembly_check/**`. Their two `spec_contract.py` copies must stay byte-identical. The checker never imports the builder.
- **Integrity adapter agent:** owns `adapters/assembly_integrity/**` only. Its self-contained `spec_contract.py` includes parent and joint support; it must not import the builder or read builder metadata/BOM.
- **Interference adapter agent:** owns `adapters/assembly_interference/**` only. Separate-process STEP re-import interference/contact/clearance detection; never imports the builder or reads metadata/BOM.
- **Kinematics and vehicle FEA agents:** own `adapters/assembly_kinematics/**` and `adapters/vehicle_fea/**` only. Each keeps a self-contained spec contract copy. Kinematics is topology/ROM screening; vehicle FEA is coarse frame screening, not certification analysis.
- **Drawing adapter agent:** owns `adapters/assembly_draw/**` only. Real STEP HLR views plus title block, BOM summary, reference dimensions/GD&T/tolerance stack, and pending checker block; self-contained validator copy.
- **Road vehicle pack agent:** owns `generate_road_vehicles.py`, `road_sources.md`, and `bicycle.json`, `car.json`, `truck.json` (parents plus one mounting-plate bracket each).
- **Airliner pack agent:** owns `generate_airliners.py`, `air_sources.md`, and `boeing_757_200.json`, `airbus_a380_800.json` (parents plus one mounting-plate bracket each).
- **Production packaging agent:** owns new `Dockerfile`, `.dockerignore`, `.github/workflows/**`, `scripts/verify_all.sh`, `scripts/smoke_test.sh`, `docs/PRODUCTION_READINESS.md`, `docs/OPERATIONS.md`, `docs/SECURITY.md`, `docs/RELEASE_CHECKLIST.md`. Must not edit existing files.
- **Lead / gate owner:** owns `crates/loop-engine/**` wiring, `tests/gates/run_assembly_gates.py`, `tests/gates/run_qualification_gate.py`, saved gate results, `examples/assembly_loop_agent.py`, and root docs. Runs Rust + Python + G6 + G7 and reports only measured results. Agents report commands and results; the lead re-runs before any final claim.

## Layout

- `crates/loop-core`: plate contracts, validation, sessions, manifests, hashing.
- `crates/loop-assembly`: assembly contracts, materials, component-kind validation, analytic volume and BOM mass.
- `crates/loop-cam`: CAM planning, stock-removal simulation, collision checks.
- `crates/loop-engine`: CLI and MCP server for agents; plate and assembly orchestrators; strict adapter runner.
- `adapters/cad_build`: parametric plate STEP builder.
- `adapters/cad_check`: independent plate STEP re-import and measurement.
- `adapters/fea_solve`: meshing and 3D linear FEA.
- `adapters/draw`: engineering drawing output.
- `adapters/assembly_build`: multi-part STEP compound builder, assembly metadata, bill of materials.
- `adapters/assembly_check`: independent assembly QA.
- `adapters/assembly_integrity`: independent mass properties, CoG, inertia, and hierarchy check.
- `adapters/assembly_interference`: independent overlap, contact, and clearance-check adapter.
- `adapters/assembly_kinematics`: kinematic topology and single-joint range-of-motion screening.
- `adapters/vehicle_fea`: reduced-order 3-D Euler-Bernoulli frame FEA for whole-vehicle screening.
- `adapters/assembly_draw`: concept general-arrangement SVG/PDF/JSON from real STEP HLR views with reference-only annotations and pending checker approval.
- `schemas/examples/assemblies`: five vehicle concept packs (parents plus one qualification bracket each).
- `examples/vehicles`: deterministic pack generators and source notes.
- `examples`: real MCP closed-loop agents for plates and assemblies.
- `scripts/`: toolchain setup, smoke test, and all-in-one verification; packaging files are at the repo root and `.github/workflows/`.
- `tests/gates`: real gate harnesses G0-G7 and saved results. G6 requires all seven stages to pass with zero interference pairs on the five packs, and proves a deliberately overlapping variant still fails closed at `assembly_interference`.
- `gate0`: ten-part engine bake-off evidence and recommendation.
