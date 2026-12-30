# assembly_integrity adapter

Independent mass-properties and hierarchy check for a multi-part assembly. It
re-imports `assembly.step` from `--out` and never imports `assembly_build`, and
never reads `assembly-meta.json` or `bill-of-materials.json`. The contract is
[`docs/ASSEMBLY_PHASE2.md`](../../docs/ASSEMBLY_PHASE2.md) section 3.

> Scope note: this adapter checks mapping, mass, centre of mass, inertia, and
> hierarchy. It does **not** check part-to-part interference, clearance, or
> contacts. Concept packs can contain overlapping component solids.

## Input and output

Request: `request.input.assembly_spec` (a `loop.assembly-spec.v1` object with
optional `parent` links). `spec_contract.py` is a self-contained validation and
analytic-volume copy extended for the optional `parent` field.

Output artifact (exact set): `assembly-integrity.json`, schema
`loop.assembly-integrity.v1`.

```json
{
  "schema": "loop.assembly-integrity.v1",
  "passed": true,
  "checks": {
    "mapped_solids": true,
    "mass_match": true,
    "cog_inside_envelope": true,
    "inertia_positive": true,
    "hierarchy_valid": true
  },
  "expected": {
    "instance_count": 80,
    "mass_kg": 15.245646843565,
    "envelope_m": {"length": 1.8, "width": 0.62, "height": 1.1},
    "one_root_per_subsystem": true
  },
  "measured": {
    "solid_count": 80,
    "mapped_count": 80,
    "mass_kg": 15.246560062162,
    "center_of_mass_m": [0.808580692084, -0.0036802837, 0.503917845795],
    "inertia_kg_m2": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
    "principal_moments_kg_m2": [0.95883316205, 3.542195616742, 4.412563242615],
    "envelope_margins_m": {"x_min": 0.0, "x_max": 0.0, "y_min": 0.0, "y_max": 0.0, "z_min": 0.0, "z_max": 0.0}
  },
  "hierarchy": {
    "roots": ["id"],
    "parent_links": 72,
    "max_depth": 1,
    "roots_per_subsystem": {"subsystem": "root-id"}
  },
  "errors": []
}
```

The example numbers are illustrative; the real values are in the JSON artifact
written by a run.

## Method

1. Validate the request envelope and the AssemblySpec independently. Wrong
   schema, unknown fields, bad parent links, cycles, and unknown materials fail
   closed as `invalid_assembly_spec` (exit 0, failed `result.json`, no artifact).
2. Import `assembly.step` with CadQuery/OpenCascade and enumerate solids in
   compound order. Expand component patterns in spec order. This relies on the
   builder emitting one solid per expanded instance in that order; it is an
   explicit contract assumption, not a geometric matching algorithm.
3. For each solid use `BRepGProp.VolumeProperties_s` with `GProp_GProps`:
   - volume (mm^3) x 1e-9 = m^3; compare with the analytic unit volume for that
     instance within 0.5% relative (`mapped_solids`); a mismatched solid is
     excluded from the mass sum, so `mass_match` also fails closed;
   - mass = measured volume x mapped material density;
   - centre of mass from mm to m;
   - inertia tensor about the solid centre from mm^5 x 1e-15 x density.
4. `mass_match`: measured mass vs analytic BOM mass within 0.5% relative.
5. Assembly centre of mass is mass-weighted. It must lie in `x:[0,L]`,
   `y:[-W/2,W/2]`, `z:[0,H]` within 1e-6 m (`cog_inside_envelope`).
   `envelope_margins_m` gives the signed distance to each envelope face; positive
   is inside.
6. The assembly inertia tensor about its centre of mass uses the parallel axis
   theorem, `I = sum(I_i + m_i*((r_i.r_i)*Identity - r_i outer r_i))`. Principal
   moments are `numpy.linalg.eigvalsh` eigenvalues of the symmetrised tensor.
   The tensor must be symmetric within a relative/absolute tolerance and all
   principal moments must be finite and positive (`inertia_positive`).
7. `hierarchy_valid`: parent references exist, are in the same subsystem, are
   acyclic, and each subsystem has exactly one root. `roots`, `parent_links`,
   `max_depth`, and `roots_per_subsystem` are derived from the spec.

`passed` is true only when all five checks are true and `errors` is empty.

## Failure semantics

- Valid STEP with failed checks: exit 0, `result.json` status `failed`, error
  code `assembly_integrity_failed`, and `assembly-integrity.json` is still
  declared and SHA-256 hashed.
- Missing, symlinked, corrupt, or unreadable `assembly.step`: exit 0 and a
  failed integrity record with errors; the artifact is still written.
- Invalid spec or malformed request: exit 0 (invalid spec, no artifact) or exit
  2 (malformed envelope, missing engine, I/O error while writing results).

The adapter writes deterministic, sorted JSON with atomic replacement and no
network access.

## Tests

```bash
cd adapters/assembly_integrity
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_assembly_integrity_adapter.py -q
```

15 tests pass. The fixture STEP is built locally in the test file with CadQuery
and covers box, plate, tube, rod, wheel, wing, fuselage, nacelle, a 22-instance
pattern, and a valid hierarchy. Tests cover the clean pass (mass, CoG near the
dominant centre block, symmetric/positive inertia, hierarchy counts),
determinism, missing/corrupt STEP, wrong spec vs STEP mapping, missing solid,
no-root and duplicate-root hierarchy, invalid parent links (cross-subsystem,
cycle, self, missing, empty), and malformed request envelopes.

## Earlier real-pack checks (2026-12-28; historical, before detail parts)

The current pack counts, mapped mass, and hierarchy are verified on every G6
run (see `tests/gates/ASSEMBLY_GATE.md`); the table below is an earlier
smaller-pack snapshot kept for comparison. The packs at that time were built
with the real `assembly_build` adapter
into `/tmp`, then only `assembly.step` was copied into a clean job for this
adapter:

| Pack | Solids mapped | Mass vs BOM (kg) | CoG (x, y, z) m | Principal moments (kg m^2) | Hierarchy | Time |
| --- | ---: | --- | --- | --- | --- | ---: |
| bicycle | 80 / 80 | 15.2466 vs 15.2456 | 0.8086, -0.0037, 0.5039 | 0.959, 3.542, 4.413 | 5 roots, 72 links, depth 1 | 2.2 s |
| A380-800 | 2319 / 2319 | 321,021.95 vs 321,021.01 | 26.354, -0.0008, 9.051 | 46,956,739 / 77,661,360 / 119,323,230 | 8 roots, 334 links, depth 1 | 15.3 s |

Both passed all five checks.

## Limits

- Compound order is assumed; a valid STEP whose solids are reordered will fail
  mapping even if geometry is unchanged.
- Mass uses measured solid volume x material density, not a scale or weight.
  Materials are still single-valued per component (e.g. one `rubber_tire`
  density for a whole wheel).
- No interference, clearance, contacts, load path, stress, or stability check.
- Hierarchy is a parent forest, not a kinematic joint/mate model.
- Concept data only. Never use this record as certification evidence.
