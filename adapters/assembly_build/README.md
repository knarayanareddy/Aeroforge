# assembly_build adapter

Builds a `loop.assembly-spec.v1` multi-part vehicle concept into one
deterministic STEP compound. The contract is
[`docs/ASSEMBLY_CONTRACTS.md`](../../docs/ASSEMBLY_CONTRACTS.md).

This is a concept layout builder, not an OEM drawing or manufacturing release.
The builder never approves its own geometry; [`../assembly_check`](../assembly_check)
re-imports `assembly.step` in a separate process.

## Input and outputs

`request.input.assembly_spec` is required. The adapter validates the whole spec
independently through `spec_contract.py` (a copy of the same pure-Python module
in `assembly_check`). It rejects unknown fields, wrong schemas, unsafe
patterns, bad component geometry, missing subsystems, class-scale errors, and
optional `parent` hierarchy errors (unknown id, self-parent, cross-subsystem,
or cycle). General validation allows roots; a benchmark pack's one-root-per-
subsystem rule is enforced by the integrity stage and gate.

Artifacts (exact set):

- `assembly.step`: one solid per expanded instance in a single compound,
  millimetres, normalized `FILE_NAME` timestamp `1970-01-01T00:00:00`.
- `assembly-meta.json` (`loop.assembly-build-meta.v1`): counts, hierarchy
  counts (`roots`, `parent_links`, `max_depth`), `bounds_mm`, `bounds_m`,
  `extents_m`, envelope, measured STEP volume, and BOM mass.
- `bill-of-materials.json` (`loop.bill-of-materials.v1`): one sorted line per
  component type with `parent` (id or null), quantity, unit/total volume and
  mass, plus totals grouped by material and subsystem and hierarchy counts
  (`roots`, `parent_links`).

`result.summary` carries instance count, component type count, measured volume,
BOM mass, bounds, and envelope. On a build or spec failure, stale own outputs
are removed and `result.json` reports the error (`invalid_assembly_spec` exits
0; a malformed request or missing engine exits 2; an internal build error exits
0 with `assembly_build_failed`).

## Geometry notes

- Internal geometry is built in millimetres from validated SI parameters. STEP
  output is millimetres.
- Transforms for non-line kinds use `R = Rz(rz) * Ry(ry) * Rx(rx)` then
  translation. `tube` and `rod` use absolute `start_m`/`end_m` and reject
  non-zero position/rotation.
- `wheel`: elliptical torus tire (elliptical profile revolved around local Y),
  rim annulus, hub, and radial spoke boxes fused sequentially into one solid.
  A 0.02 mm overlap makes the tire/rim/hub/spoke joints valid; expected volumes
  differ by well under 0.1%. A final `clean()` is deliberately skipped because
  it can invalidate small-spoke BReps.
- `wing`: symmetric NACA 4-digit `00xx` closed-trailing-edge airfoils built
  from two B-spline edges per section, ruled loft of outer minus inner. The
  builder picks the B-spline sampling (16 to 36 cosine-spaced points per side)
  that minimizes outer-volume error, then nudges only the inner chord by a
  small amount (below 0.5% for the benchmark wings) so the actual shell volume
  matches the contract formula to under 0.01%. This avoids OCC loft volume
  drift and keeps A380-sized wings under one second each.
- `fuselage` and `nacelle`: exact ellipse wires from `Edge.makeEllipse`, ruled
  loft of outer minus inner, both ends capped. Measured volume matches the
  contract formula to numerical precision.
- Identical parameter sets are built once and copied/transformed for pattern
  instances.
- `spoke_count` is validated from 3 to 60. Three or more spokes are needed to
  connect the hub to the rim in one solid. Vehicle packs use 3 to 24 spokes.

## Tests

Run from this folder with the pinned Python environment:

```bash
cd adapters/assembly_build
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

20 tests cover a valid 30-instance fixture with all eight component kinds,
artifact hashes and schema, BOM arithmetic, deterministic STEP bytes, invalid
specs, malformed envelopes, and the Euler rotation order.
