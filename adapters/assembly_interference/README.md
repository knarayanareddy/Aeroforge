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
    "prefilter_complete": true,
    "contacts_classified": true,
    "required_mates_present": true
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
    "intended_contact_pairs": 3,
    "unexpected_contact_pairs": 0,
    "required_mate_count": 0,
    "missing_required_mates": 0,
    "mate_connect_tol_m": 0.15,
    "exact_cache_hits": 0,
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
- `contacts_classified`: every touching pair has an intended/unexpected
  classification (and a mate type).
- `required_mates_present`: every explicit jointed child is within
  `MATE_CONNECT_TOL_M = 0.15 m` of its resolved joint parent component, using
  exact OCC solid distance (all parent pattern instances are allowed unless
  `parent_index` is explicit). Detached children are listed in
  `missing_required_mates` and fail closed.
- `passed` is true only when all five checks are true and `errors` is empty.

### Pass rule for contacts and mates

- **Required mates fail closed and are tied to the joint parent.** A jointed
  child must be within 0.15 m exact solid distance of a solid of the resolved
  joint parent component (all parent pattern instances unless `parent_index`
  is explicit). AABB gaps are only a conservative lower-bound prefilter. A
  detached child fails even when an unrelated same-subsystem part is nearby.
  Missing required mates fail `required_mates_present`.
- **Touching pairs are classified by declared relation only.** `intended_mate`
  with `mate_type` `joint_mate` (child/parent pair of an explicit joint) or
  `hierarchy_mate` (direct hierarchy parent/child instance). Same-subsystem
  membership and part-name tokens do not create an intended mate. Every other
  touching pair is `unexpected_contact` and is listed in `unexpected_contacts`
  plus `warnings`, including unrelated sibling touches. Unexpected contacts are
  flagged but do not by themselves fail the adapter; positive overlaps and
  missing required mates do. This makes accidental touches measurable without
  hiding any overlap.
- `intended_mates` mirrors the intended subset of `touching_pairs`; summary
  counts `intended_contact_pairs`, `unexpected_contact_pairs`,
  `required_mate_count`, and `missing_required_mates` always use the full
  result. `required_mates` records joint id, child/parent component and
  resolved instance, nearest parent mate, exact or lower-bound gap,
  `gap_basis`, criterion, tolerance, and `present`.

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
2. **Spatial index + OBB prefilter**: AABB candidates come from a
   sweep-and-prune pass sorted on X (inclusive Y/Z tests), which produces the
   same sorted pair list as the brute-force all-pairs check. `BRepBndLib.Add_s`
   gives axis-aligned boxes; `Bnd_OBB` + `Bnd_OBB.IsOut` filters oriented
   boxes. OBBs are computed before tessellation. This removes most non-near
   pairs without approximations in the final result.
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
   (default up to 4, override with `LOOP_INTERFERENCE_WORKERS`) run the exact
   pair checks, OCC distance uses its multithreaded traversal, and exact pair
   results are cached by unordered solid-index pair so a pair is not re-run in
   another phase. Output order and values stay deterministic.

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

Measured 2026-12-30 from the refreshed Gate G6 `assembly.step` files on this VM
(2 CPUs), default fast mode. All five packs pass `no_interference` with zero
interference pairs, zero overlap volume, and zero missing required mates.
Touching contacts are reported separately and do not fail; each contact is
classified as intended (explicit joint candidate or direct hierarchy parent
link) or as a flagged unexpected contact (a warning, not waived). Missing
required mates fail closed. Pack rows report counts from completed artifacts,
not from partial runs. Strict-mode results are regenerated by
`tests/gates/run_strict_interference.py` and recorded in
`tests/gates/STRICT_INTERFERENCE.md`; timings below are for the interference
adapter stage only.

| Pack | Solids | AABB cand. | OBB cand. | Mesh flagged | Exact boolean | Interference pairs | Touching pairs | Intended contacts | Unexpected contacts | Required mates | Missing mates | Total overlap (m^3) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| bicycle | 115 | 58 | 23 | 5 | 5 | 0 | 5 | 2 | 3 | 9 | 0 | 0.000000 |
| car | 361 | 72 | 45 | 14 | 14 | 0 | 14 | 1 | 13 | 17 | 0 | 0.000000 |
| truck | 553 | 109 | 80 | 21 | 22 | 0 | 22 | 7 | 15 | 17 | 0 | 0.000000 |
| Boeing 757-200 | 1360 | 2188 | 1405 | 140 | 140 | 0 | 140 | 2 | 138 | 31 | 0 | 0.000000 |
| Airbus A380-800 | 2983 | 4861 | 3167 | 309 | 309 | 0 | 308 | 27 | 281 | 51 | 0 | 0.000000 |

All remaining close pairs are zero-volume contacts (distance 0 or within
1e-6 m). They are listed in `touching_pairs`. Any pair reported in `pairs`
would still fail the check. Unexpected contacts are relation gaps in the
concept hierarchy (for example a seat cushion touching a floor beam or an
engine accessory touching the block); they are reported in full and are not
hidden by the intended-contact label. Direct hierarchy parent/child pairing
uses index modulo the parent pattern count, so other pattern-instance contacts
are flagged unless a joint declares them.

Strict-mode timing on the bicycle pack (shared 4 CPU host): in a paired
back-to-back run the previous 2-worker adapter took 46.3 s and the new
sweep-and-prune, up-to-4-worker adapter took 39.3 s. The full five-pack strict
timing and counts are in `tests/gates/STRICT_INTERFERENCE.md`.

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

16 tests pass (about 30 s). The local CadQuery fixture is a valid 30-instance
bicycle-sized box pack with one overlapping pair (exact common volume
3.2e-5 m^3, 50% of each box), one face-touching pair, one separated pair, and a
19-instance filler pattern. Tests cover exact overlap/fraction detection,
touching-only pass, deterministic artifact bytes, strict mode, missing STEP,
corrupt STEP, wrong spec/STEP mapping, invalid spec (exit 0, no artifact), and
malformed request (exit 2). Added tests cover joint-mate classification and
required-mate pass, missing required mate failure, unexpected cross-subsystem
contact flagging, and sweep-and-prune equality with the brute-force AABB pair
list. A curved-rod fixture also proves that strict mode reports a 0.1 mm true
overlap (about 7.5e-9 m^3) that the default mesh prefilter and first-vertex
containment miss; strict mode reports `full_exact_scan: true` and the positive
overlap. No test imports `assembly_build`.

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
