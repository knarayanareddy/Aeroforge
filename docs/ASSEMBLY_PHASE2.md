# Assembly phase 2 contract (v1 addendum)

This addendum extends [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md). The
existing build and check contracts stay valid. Phase 2 adds hierarchy, mass
properties, assembly general-arrangement drawings, a four-stage full pipeline,
and single-plate qualification inside vehicle packs. **Phase 3**
([`ASSEMBLY_PHASE3.md`](ASSEMBLY_PHASE3.md)) extends the pipeline to seven
stages, adds interference, joints/kinematics, whole-vehicle frame FEA, drawing
reference annotations, explicit CAM review fields, and the environment lock.

All phase 2 data is still preliminary concept data. It is not a certification,
airworthiness, road-legal, or manufacturing release.

## 1. Component hierarchy

`ComponentSpec` gets one optional field: `parent` (string or absent/null).

- If `parent` is present it must be a non-empty string naming another component
  id in the same spec.
- The parent must be in the same `subsystem`. Self-parenting is invalid.
- Parent links must be acyclic (a forest).
- Small fixtures may have roots. Benchmark packs must have **exactly one root
  per subsystem** (parent absent), and every other component in that subsystem
  must name a parent in that subsystem. The resulting forest has
  `parent_links = component_types - number_of_subsystems`, `roots =
  number_of_subsystems`, and `max_depth >= 1`.

Required in `loop-assembly` (`AssemblySpec::validate`), in both
`spec_contract.py` copies, in `assembly_build` BOM output, and in
`assembly_integrity`.

BOM changes for `assembly_build`:

- each `line_items` entry adds `"parent": "<id>"` or `"parent": null`;
- `totals` adds `"roots": <int>` and `"parent_links": <int>`.

`assembly-meta.json` adds `"parent_links"`, `"roots"`, `"max_depth"`.

## 2. Benchmark pack updates

Each of the five packs gets:

1. `parent` on every component except one root per subsystem. Use the first
   component created for that subsystem as the root and parent all other
   components in that subsystem to that root (one level is enough).
2. Exactly one new `plate` component per pack for component qualification:
   - `material_id`: `steel_1018_nominal`
   - `parameters`: `length_m=0.12`, `width_m=0.08`, `thickness_m=0.012`,
     `corner_radius_m=0.006`, `hole_diameter_m=0.008`, `hole_inset_m=0.014`,
     `hole_count=4`
   - pattern count 1; position inside the existing envelope so the pack
     extents and scale ratio do not change; no rotation.
   - id includes `mounting_plate`; name "Mounting plate bracket"; part number
     unique for the pack; `subsystem` must be an existing subsystem of the pack
     and the component needs a valid `parent` (or be the subsystem root).
3. Regenerate JSON, update source notes if counts/mass change, and keep the
   generator self-check passing.

## 3. `assembly_integrity` adapter

Request: `request.input.assembly_spec`; reads `assembly.step` from `--out`.
Artifacts (exact set): `assembly-integrity.json` (schema
`loop.assembly-integrity.v1`). Do not import `assembly_build`; do not read
`assembly-meta.json` or the BOM.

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
    "instance_count": 0,
    "mass_kg": 0.0,
    "envelope_m": {"length": 0.0, "width": 0.0, "height": 0.0},
    "one_root_per_subsystem": true
  },
  "measured": {
    "solid_count": 0,
    "mapped_count": 0,
    "mass_kg": 0.0,
    "center_of_mass_m": [0.0, 0.0, 0.0],
    "inertia_kg_m2": [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
    "principal_moments_kg_m2": [0.0, 0.0, 0.0],
    "envelope_margins_m": {"x_min": 0.0, "x_max": 0.0, "y_min": 0.0, "y_max": 0.0, "z_min": 0.0, "z_max": 0.0}
  },
  "hierarchy": {
    "roots": ["id"],
    "parent_links": 0,
    "max_depth": 0,
    "roots_per_subsystem": {"subsystem": "root-id"}
  },
  "errors": []
}
```

Rules:

- Import STEP and enumerate solids in compound order. Expand the spec in list
  order, applying each pattern. Compare solid `i` volume with expected instance
  `i` unit volume within 0.5% relative. `mapped_solids` requires equal solid
  count and every volume match. Use the component material density for instance
  `i`.
- Compute per-solid volume, centre of mass, and inertia tensor with OCC volume
  properties. `mass_kg` uses **measured** solid volume times the mapped
  material density. `mass_match` requires relative error at most 0.5% against
  the analytic BOM mass.
- `center_of_mass_m` is the mass-weighted centre in assembly metres.
  `cog_inside_envelope` requires `x in [0,L]`, `y in [-W/2,W/2]`, `z in [0,H]`
  within a small tolerance (`1e-6` m). Margins are distance from the centre of
  mass to each envelope face; positive is inside.
- `inertia_kg_m2` is the 3x3 tensor about the assembly centre of mass (parallel
  axis theorem). `principal_moments_kg_m2` are its eigenvalues. They must be
  finite and positive; the tensor must be symmetric within 1e-9.
- `hierarchy_valid`: parent references exist, are in the same subsystem, and
  are acyclic; for the benchmark and integrity gate, exactly one root per
  subsystem. The adapter must enforce one root per subsystem. `roots`,
  `parent_links`, `max_depth`, `roots_per_subsystem` are derived from the spec.
- `passed` is true only when all five checks are true and `errors` is empty.
  Failed checks are a valid result with `status: "failed"`, error code
  `assembly_integrity_failed`, and the artifact still declared and hashed.
- Deterministic, no network, strict validation, fail closed.

## 4. `assembly_draw` adapter

Request: `request.input.assembly_spec` plus optional `drawing_spec` with the
same string keys as the plate draw adapter (`title`, `drawing_number`,
`revision`, `material` optional/ignored, `sheet_size` A3 or A4, `project`).
Reads `assembly.step`; never trusts build metadata or the BOM.

Artifacts (exact set): `assembly_drawing.svg`, `assembly_drawing.pdf`,
`assembly_drawing.json` (schema `loop.assembly-drawing.v1`).

- Real hidden-line-removal orthographic views from the imported STEP compound:
  TOP (plan), SIDE (longitudinal elevation), and FRONT (end elevation), plus an
  isometric view when it fits. Visible edges only are acceptable; hidden edges
  may be omitted for clarity. Use the exact STEP geometry, not bounding boxes.
- Auto-select a standard scale (for example 1:5, 1:10, 1:20, 1:50, 1:100,
  1:200, 1:250, 1:500) so all views fit on one landscape A3/A4 sheet with a
  title block and a BOM summary table (subsystem, quantity for every subsystem;
  total instances; total BOM mass). View labels must show the scale.
- Title block must include: drawing title, drawing number, revision, project,
  assembly id, vehicle class, "CONCEPT - NOT FOR MANUFACTURE", units (m / mm),
  sheet size, net mass from BOM, instance count, and a note that this is not a
  certified/manufacturing drawing.
- `assembly_drawing.pdf`: one-page vector PDF with extractable text for the
  title, drawing number, scale, vehicle class, and "NOT FOR MANUFACTURE".
- `assembly_drawing.svg`: valid SVG with real projected view paths and text.
- `assembly_drawing.json`: schema, assembly_id, title_block, sheet_size,
  scale (string like "1:100"), extents_m, views (name, visible_paths,
  hidden_paths), bom_summary, files, and a warning.
- Performance: bicycle through A380 must finish in at most 240 s each and use
  at most 5 MB per artifact unless the contract is amended. Test the A380.
  Deterministic output; remove timestamp variance from PDF/SVG metadata.
- `result.summary`: sheet_size, scale, view count, entities/instances count,
  mass_kg, warning.

## 5. Full assembly pipeline

`loop-engine evaluate-assembly --spec <file> --out <dir> [--drawing-spec <file>]`
runs four stages in order:

1. `assembly_build`
2. `assembly_check` (blocked if build failed)
3. `assembly_integrity` (blocked if check failed)
4. `assembly_draw` (blocked if check failed; still runs if integrity failed, so
   the manifest keeps the failed integrity stage and any drawing evidence)

Manifest schema stays `loop.assembly-manifest.v1` with added fields:
`integrity` (the integrity JSON object or null), `drawing` (drawing JSON object
or null), and metrics add `center_of_mass_m`, `inertia_kg_m2`,
`principal_moments_kg_m2`, `hierarchy` (`roots`, `parent_links`, `max_depth`).
`stages` now has four entries. Artifacts include:
`jobs/assembly_integrity/assembly-integrity.json`,
`jobs/assembly_draw/assembly_drawing.svg`,
`jobs/assembly_draw/assembly_drawing.pdf`,
`jobs/assembly_draw/assembly_drawing.json` in addition to the build/check
artifacts.

Rust control checks must recompute, not trust: expected instance count, expected
BOM mass, integrity mapped count, mass match, CoG inside envelope, positive
principal moments, hierarchy roots/parent links, and drawing artifact set.

## 6. Component qualification (`qualify-component`)

`loop-engine qualify-component --assembly <assembly.json> --component <id> --out <dir> [--analysis <file>] [--constraints <file>] [--drawing-spec <file>]`

- Loads and validates the AssemblySpec; finds the component by id. The component
  must be `kind=plate`, `material_id=steel_1018_nominal`, pattern count may be
  any positive count (the part geometry is qualified once).
- Converts its seven plate parameters to a `loop.design-spec.v1` with
  `family=mounting_plate` and runs the existing full plate loop unchanged.
- Defaults: `schemas/examples/analysis-spec.json` and
  `schemas/examples/constraints.json`. Default drawing title is
  `"<name> QUALIFICATION"`, drawing number `"<part_number>-Q"` (sanitised to
  the draw adapter limits), revision "A", material "STEEL 1018", sheet A3,
  project "LOOP ENGINE".
- Exit codes mirror `evaluate`: 0 full plate chain passed, 2 plate manifest
  written but failed, 1 invalid input or technical error. Writes the normal
  plate manifest under `<out>/manifest.json` with 12 artifacts.
- This is component screening under the generic plate load case, not a vehicle
  load-case analysis. State that in the CLI output notes/summary.

## 7. Gates and evidence

- G6 becomes the full-pipeline gate: all five packs must pass all four stages,
  all artifacts/hashes, QA checks, integrity checks, drawing checks, scale, mass,
  BOM/hierarchy, negatives, and the MCP repair loop (this phase-2 note predates the fifth overlap negative added in phase 3).
- G7 (qualification gate): for each pack, pick its `plate` component and run
  `qualify-component`; require exit 0, eight plate stages passed, 12 hashed
  artifacts, FEA safety factor and deflection limits passed, Mesh convergence,
  drawing and CAM passed. Record real metrics. No human review is implied.
- No gate may claim OEM-level completeness, zero interference, full-vehicle
  FEA/CAM, or production certification. Those remain open work.
