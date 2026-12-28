# Schemas and examples

The executable contracts are the Rust types in [`crates/loop-core/src/lib.rs`](../crates/loop-core/src/lib.rs). The authoritative prose contract is [`docs/CONTRACTS.md`](../docs/CONTRACTS.md).

Example request files for `loop-engine evaluate`:

- [`design-spec.json`](examples/design-spec.json) — 6 mm plate-01; fails the default constraints (SF 1.885, deflection 1.0077 mm).
- [`design-spec-passing.json`](examples/design-spec-passing.json) — 8 mm plate-01 variant; passes all default constraints (SF 3.173, deflection 0.4273 mm).
- [`analysis-spec.json`](examples/analysis-spec.json)
- [`constraints.json`](examples/constraints.json)

Multi-part vehicle concept packs for `loop-engine evaluate-assembly` and
`loop-engine qualify-component` (contracts:
[`docs/ASSEMBLY_CONTRACTS.md`](../docs/ASSEMBLY_CONTRACTS.md) and
[`docs/ASSEMBLY_PHASE2.md`](../docs/ASSEMBLY_PHASE2.md)):

- [`assemblies/bicycle.json`](examples/assemblies/bicycle.json) — 1.80 x 0.62 x 1.10 m; 77 types, 80 instances.
- [`assemblies/car.json`](examples/assemblies/car.json) — 4.70 x 1.85 x 1.45 m; 240 types, 268 instances.
- [`assemblies/truck.json`](examples/assemblies/truck.json) — 8.50 x 2.50 x 3.40 m; 304 types, 437 instances.
- [`assemblies/boeing_757_200.json`](examples/assemblies/boeing_757_200.json) — 47.32 x 38.05 x 13.56 m; 184 types, 979 instances.
- [`assemblies/airbus_a380_800.json`](examples/assemblies/airbus_a380_800.json) — 72.72 x 79.75 x 24.09 m; 342 types, 2,319 instances.

Every pack has optional `parent` links (one root per subsystem) and one
`steel_1018_nominal` plate mounting bracket for component qualification.

These packs are preliminary concept geometry, not OEM drawings, certified
stress models, airworthy designs, road-legal designs, or manufacturing data.
Regenerate them with `python3 examples/vehicles/generate_road_vehicles.py` and
`python3 examples/vehicles/generate_airliners.py`; sources and limits are in
[`examples/vehicles/road_sources.md`](../examples/vehicles/road_sources.md) and
[`examples/vehicles/air_sources.md`](../examples/vehicles/air_sources.md).

Adapter outputs are JSON objects with `schema` fields:

- `loop.adapter-request.v1` / `loop.adapter-result.v1`
- `loop.geometry-qa.v1` (`geometry-qa.json`)
- `loop.fea-result.v1` (`fea-result.json`)
- `loop.drawing.v1` (`drawing.json`, adapter-owned)
- `loop.cam-plan.v1` (`cam-plan.json`, from `loop-cam`)
- `loop.stock-simulation.v1` (`stock-simulation.json`, from `loop-cam`)
- `loop.manifest.v1` (`manifest.json`)
- `loop.session.v1` (session files)
- `loop.assembly-spec.v1` (vehicle input spec)
- `loop.assembly-build-meta.v1` (`assembly-meta.json`, adapter-owned)
- `loop.bill-of-materials.v1` (`bill-of-materials.json`, adapter-owned)
- `loop.assembly-qa.v1` (`assembly-qa.json`)
- `loop.assembly-integrity.v1` (`assembly-integrity.json`)
- `loop.assembly-drawing.v1` (`assembly_drawing.json`)
- `loop.assembly-manifest.v1` (`assembly-manifest.json`, now with `integrity` and `drawing` records plus CoG/inertia/hierarchy metrics)

All inputs use `deny_unknown_fields` and reject NaN/infinity or schema mismatches. Example files are kept small and valid; mutate them only in tests.
