# assembly_interference adapter

Independent part-to-part interference, contact, and clearance-check adapter for
multi-part assemblies. It re-imports `assembly.step` from `--out` and never
imports `assembly_build`, never reads `assembly-meta.json` or
`bill-of-materials.json`, and uses the same compound-order mapping assumption
as `assembly_integrity`.

> Scope note: this adapter **reports** existing geometry. It does not fix,
> trim, or move parts. The five current concept packs pass with zero overlap in
> default mode (touching contacts reported separately); see the measured results
> below. A pack with any positive overlap volume fails.

## Contract

Input: `request.input.assembly_spec` (validated independently by a
self-contained `spec_contract.py` copy with optional `parent`). Output artifact
(exact set): `assembly-interference.json`, schema
`loop.assembly-interference.v1`.

```json
{
  "schema": "loop.assembly-interference.v1",
  "passed": false,
  "checks": {
    "mapped_solids": true,
    "no_interference": false,
    "prefilter_complete": true
  },
  "summary": {
    "solid_count": 80,
    "mapped_count": 80,
    "instance_count": 80,
    "aabb_candidate_pairs": 132,
    "obb_candidate_pairs": 96,
    "pair_count_tested": 96,
    "mesh_flagged_pairs": 85,
    "exact_boolean_pairs": 85,
    "distance_checked_pairs": 3,
    "clearance_checked_pairs": 0,
    "interference_pairs": 82,
    "total_overlap_volume_m3": 0.000157,
    "max_overlap_fraction": 0.625,
    "touching_pairs": 3,
    "minimum_clearance_m": null,
    "full_exact_scan": false,
    "prefilter": {"method": "aabb_obb_vtk_triangle_collision_plus_occ_containment"},
    "tessellation_triangles": 49620
  },
  "pairs": [
    {
      "solid_a": 0,
      "solid_b": 1,
      "component_a": "wheels.rear_wheel",
      "instance_a": 0,
      "component_b": "wheels.rear_axle",
      "instance_b": 0,
      "subsystem_a": "wheels",
      "subsystem_b": "wheels",
      "kind_a": "wheel",
      "kind_b": "rod",
      "aabb_overlap_m": [0.014, 0.0349, 0.014],
      "overlap_volume_m3": 1.53938e-06,
      "overlap_fraction_of_smaller": 0.083333333
    }
  ],
  "touching_pairs": [
    {
      "solid_a": 1,
      "solid_b": 18,
      "component_a": "wheels.rear_axle",
      "component_b": "frame.rear_dropout_right",
      "distance_m": 0.0
    }
  ],
  "by_component_pair": [],
  "truncated": false,
  "pairs_truncated": false,
  "touching_truncated": false,
  "errors": []
}
```

The example numbers are illustrative; real values are in the artifact. Check
definitions:

- `mapped_solids`: equal solid/instance count and every solid volume matches
  its spec instance within 0.5% relative error. If false, pairwise detection is
  not trusted and no pairs are reported.
- `no_interference`: the interference-pair list is empty. A positive overlap
  is `overlap_volume_m3 > 1e-9 m^3`. Touching pairs do not fail this check.
- `prefilter_complete`: the tessellated prefilter, exact containment checks,
  and all required exact OCC operations finished without error.
- `passed` is true only when all three checks are true and `errors` is empty.

Each `pairs` entry is an interference pair, sorted by `(solid_a, solid_b)`.
`overlap_fraction_of_smaller = overlap_volume / min(analytic volume of the two
instances)`. `aabb_overlap_m` is the overlap length along X, Y, Z. `touching_pairs`
holds non-positive-volume pairs whose exact OCC minimum distance is <= 1e-6 m;
they are sorted the same way. `by_component_pair` aggregates interference by
unordered component-id pair, sorted by descending count then names. A list is
capped at 10,000 entries with `pairs_truncated` / `touching_truncated` and
`truncated` flags; `summary` counts always use the full result.

## Method

1. **Map** imported solids in compound order to expanded spec instances
   (components in spec order, then pattern instances). Volumes come from OCC
   `BRepGProp.VolumeProperties_s` and must match analytic unit volume within
   0.5%.
2. **AABB + OBB prefilter**: `BRepBndLib.Add_s` for axis-aligned boxes, then
   `Bnd_OBB` + `Bnd_OBB.IsOut` for oriented boxes. OBBs are computed before
   tessellation. This removes most non-near pairs without approximations in
   the final result.
3. **Tessellated contact prefilter**: every solid is tessellated with CadQuery
   (0.5 mm chord tolerance, 0.3 rad angular tolerance) and tested with
   `vtkCollisionDetectionFilter` (triangle-triangle contacts). This is fast
   and conservative for contact detection; it is a prefilter, not the
   pass/fail test.
4. **Exact confirmation**:
   - Every prefilter-flagged pair gets an exact OCC boolean common volume
     (`BRepAlgoAPI_Common`, OBB and non-destructive options). If the common
     volume is > 1e-9 m^3 it is interference. If the common volume is zero, an
     exact OCC minimum distance (`BRepExtrema_DistShapeShape`) separates
     touching (<= 1e-6 m) from a prefilter false positive.
   - Every unflagged OBB pair gets an exact OCC point-in-solid containment
     check (`BRepClass3d_SolidClassifier`) using a tessellation vertex of each
     solid. If a vertex is inside or on the other solid, the pair gets exact
     boolean/distance confirmation. Otherwise it is separated in fast mode.
5. **Strict mode**: set `LOOP_INTERFERENCE_STRICT=1` to run the exact OCC
   minimum distance on every unflagged OBB candidate too, then exact boolean
   where distance <= 1e-6 m or containment holds. Shared-memory `fork` workers
   (up to 2) run the exact pair checks; output order and content are
   deterministic.

### Exactness and prefilter limits

The public contract asks for exact interference volumes. In fast mode, pairs
that the tessellated prefilter does not flag are proven separated only by the
mesh prefilter plus exact containment. A shallow overlap smaller than the
tessellation deviation could be missed by the mesh prefilter; strict mode
removes that approximation for every OBB candidate. The adapter records
`summary.full_exact_scan` so callers can tell which mode ran. Use strict mode
for a fully exact claim; use fast mode for routine screening on large packs.

The default mode does **not** compute full pairwise clearance. Clearance is
measured only for non-touching pairs that get an exact distance check: every
unflagged OBB candidate in strict mode and zero-volume prefilter-flagged pairs
in default mode. `clearance_checked_pairs` says how many pairs were measured;
`minimum_clearance_m` is null when none were measured and excludes touching
pairs (which are listed with `distance_m`). Touching pairs are also not
counted as interference.

## Measured results on the five committed packs

Measured 2026-12-28 from the saved Gate G6 `assembly.step` files on this VM
(2 CPUs), default fast mode, two `fork` workers where used. All five packs
pass `no_interference` with zero interference pairs and zero overlap volume.
Touching contacts are reported separately and do not fail. Pack rows report
counts from completed artifacts, not from partial runs. All five packs also passed strict mode (`LOOP_INTERFERENCE_STRICT=1`), each with 0
pairs and 0 overlap volume (touching contacts 5, 24, 23, 138, and 309). Interference-stage timings were not
re-timed separately;
full seven-stage pack times are in `tests/gates/ASSEMBLY_GATE.md`.

| Pack | Solids | AABB cand. | OBB cand. | Mesh flagged | Exact boolean | Interference pairs | Touching pairs | Total overlap (m^3) | Max overlap fraction |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| bicycle | 101 | 61 | 24 | 5 | 5 | 0 | 5 | 0.0 | 0.0 |
| car | 341 | 59 | 36 | 25 | 25 | 0 | 25 | 0.0 | 0.0 |
| truck | 533 | 83 | 54 | 22 | 23 | 0 | 23 | 0.0 | 0.0 |
| Boeing 757-200 | 1333 | 2176 | 1399 | 140 | 140 | 0 | 140 | 0.0 | 0.0 |
| Airbus A380-800 | 2938 | 4854 | 3160 | 312 | 312 | 0 | 311 | 0.0 | 0.0 |

All remaining close pairs are zero-volume contacts (distance 0 or within
1e-6 m). They are retained as contacts between mating parts and are listed in
`touching_pairs`. Any pair reported in `pairs` would still fail the check.

### How the packs were made clash-free

The previous revision had 1,891 positive-overlap pairs across the five packs.
The pack generators (`examples/vehicles/generate_road_vehicles.py` and
`examples/vehicles/generate_airliners.py`) were changed to move, trim, resize,
or segment the overlapping families into clear positions, with small gaps in
most cases and larger concept-level relocations (up to about 0.45 m) for some
internal/accessory families. Overlaps were not waived or hidden, and the
interference threshold was not changed. G6 negative E deliberately overlaps a
bicycle part again and confirms the adapter still fails closed. This adapter
gives the deterministic pair list and volumes; the geometry changes live in
the generators and regenerated pack JSON.

## Tests

```bash
cd adapters/assembly_interference
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_assembly_interference_adapter.py -q
```

10 tests pass (about 35 s). The local CadQuery fixture is a valid 30-instance
bicycle-sized box pack with one overlapping pair (exact common volume
3.2e-5 m^3, 50% of each box), one face-touching pair, one separated pair, and a
19-instance filler pattern. Tests cover exact overlap/fraction detection,
touching-only pass, deterministic artifact bytes, strict mode, missing STEP,
corrupt STEP, wrong spec/STEP mapping, invalid spec (exit 0, no artifact), and
malformed request (exit 2). A curved-rod fixture also proves that strict mode
reports a 0.1 mm true overlap (about 7.5e-9 m^3) that the default mesh prefilter
and first-vertex containment miss; strict mode reports `full_exact_scan: true`
and the positive overlap. No test imports `assembly_build`.

## Failure semantics

- Valid STEP with interference: exit 0, `result.json` status `failed`, error
  code `assembly_interference_failed`; `assembly-interference.json` is still
  written and hashed.
- Missing, symlinked, corrupt, or unmappable STEP: exit 0, failed record with
  checks false and errors; artifact still written and hashed.
- Invalid spec: exit 0, failed result code `invalid_assembly_spec`, no
  artifact.
- Malformed request, missing engine, or cannot write result: exit 2.
- Any OCC pair operation that does not finish fails `prefilter_complete` and
  `passed`; the adapter never turns an error into a clean result.
