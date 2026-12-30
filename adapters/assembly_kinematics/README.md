# assembly_kinematics adapter

Kinematic topology, range-of-motion (ROM), and geometry motion screening for an
`AssemblySpec`. The adapter reads `request.input.assembly_spec` and the copied
STEP file `request.input.source_step` (for example `assembly.step`). It
re-imports the STEP solids and checks part travel for collisions and clearance.
This is kinematic screening, not dynamics, and not a manufacturing release.

## Input and output

Request: `request.input.assembly_spec` with optional `parent` links and optional
`joints`, and `request.input.source_step` naming a plain STEP file copied into
the job directory. The current Rust gate always supplies the STEP file. A
missing `source_step` fails closed with `motion_geometry_checked = false`.
Artifact (exact set): `assembly-kinematics.json`
(`loop.assembly-kinematics.v1`). `spec_contract.py` is a self-contained
validator copy with parent and joint validation; it never imports another
adapter.

```json
{
  "schema": "loop.assembly-kinematics.v1",
  "passed": true,
  "checks": {
    "spec_valid": true, "connected": true, "acyclic": true,
    "mobility_nonnegative": true, "joints_mapped": true, "rom_finite": true,
    "motion_geometry_checked": true, "motion_collision_free": true
  },
  "expected": {
    "instance_count": 39, "joint_links": 39, "explicit_joints": 6,
    "moving_joints": 4, "mobility": 7, "max_depth": 2
  },
  "joints": [
    {
      "id": "wheel-spin", "type": "revolute",
      "component_id": "wheel-hub", "component_index": 1,
      "parent_id": "root-wheels", "parent_index": 1, "dof": 1,
      "axis": [0.0, 1.0, 0.0], "limits": [-3.141592653589793, 3.141592653589793],
      "sample_count": 5, "sample_values": ["..."],
      "max_displacement_m": 0.2, "finite": true
    }
  ],
  "motion": {
    "geometry_checked": true, "sample_count_per_joint": 5,
    "clearance_search_m": 0.02, "joints_checked": 4, "samples_checked": 20,
    "collision_pairs": 0, "min_clearance_m": 0.015,
    "clearance_is_exact_within_horizon": false,
    "clearance_method": "Deterministic estimate: full-mesh tessellated vertex-distance ranking, then exact OCC minimum distance on the 8 candidate pairs with the smallest vertex distance inside the 0.02 m AABB-gap horizon. Closest is vertex distance, not true surface distance.",
    "collision_method": "AABB sweep-and-prune, OBB prefilter, VTK triangle-contact or explicit nested-AABB containment prefilter, then exact OCC boolean common volume",
    "collisions": []
  },
  "errors": []
}
```

Numbers above are illustrative; real values come from a run.

## Joint schema

`joints` is optional and defaults to an empty list. Each joint:

- `id`: unique, 2 to 64 lowercase ASCII letters/digits/`_`/`.`/`-`, starting
  with a letter or digit.
- `type`: `fixed`, `revolute`, `prismatic`, `spherical`, or `cylindrical`.
- `component_id`: existing component type; `component_index` defaults 0 and
  must be less than that component's pattern count. This is the moving child
  instance.
- `parent_id`: optional. If given, it must be another component in the same
  subsystem; `parent_index` defaults 0 and must be less than its pattern count.
  If omitted, the child's hierarchy `parent` is used with anchor instance
  `component_index % parent_pattern_count`. `parent_index` without `parent_id`
  is invalid. A joint may not parent an instance to itself.
- `axis`: non-zero finite 3-vector required for `revolute`, `prismatic`, and
  `cylindrical`; optional for `fixed` and `spherical` (if present it must still
  be a valid non-zero finite vector).
- `lower_limit` / `upper_limit`: required finite numbers for `revolute`,
  `prismatic`, and `cylindrical`, with `lower < upper`. Prismatic limits must be
  in `[-100, 100]` m with range at most 100 m. Revolute and cylindrical limits
  must be in `[-2*pi, 2*pi]` with range at most `2*pi`. Limits are not allowed
  on `fixed` or `spherical`.

A child instance may have at most one explicit joint. A moving joint cannot be
placed on a root component without `parent_id`; a fixed root joint links that
root to ground. The complete resolved instance tree must be acyclic and
connected.

## Tree abstraction and mobility

- Expand components in spec order, applying patterns.
- Every non-root instance has an implicit fixed link to its hierarchy parent
  instance `(index mod parent_pattern_count)`.
- An explicit joint replaces the implicit link for that exact child instance.
- Every subsystem root instance links to a virtual ground node as a fixed link.
- Degrees of freedom: `fixed` 0, `revolute` 1, `prismatic` 1, `cylindrical` 2,
  `spherical` 3. Because each instance has exactly one parent link, mobility is
  the sum of link DOFs (implicit links are fixed, so only explicit moving
  joints add DOF).

## Range-of-motion sampling

For each explicit moving joint, the adapter sets that joint alone to 5 evenly
spaced values across `[lower_limit, upper_limit]` (endpoints included). It
applies the rigid transform to the joint's child instance and all descendant
instances in the resolved tree:

- `revolute` and `cylindrical`: rotation about the axis through the child
  instance position.
- `prismatic`: translation along the axis.
- `spherical`: sampled once at identity (the three axes are not specified);
  DOF 3 is still counted.
- `fixed`: no samples, `max_displacement_m = 0`.

A cylindrical joint is counted as 2 DOF, but only rotation over its limits is
sampled; translation is not sampled. All transformed positions must be finite.
Each record reports sample count, sample values, finite flag, and maximum
Euclidean displacement from the rest position.

## Geometry motion checks

When `source_step` is present, the adapter imports the STEP solids in compound
order. The solid count must match the expanded instance count. For each
explicit moving joint (`revolute`, `prismatic`, `cylindrical`), it samples 5
evenly spaced values across the joint limits, applies the same rigid transform
as the ROM sampler to the joint's child and descendant solids, and checks those
solids against every non-descendant instance:

- An x-sweep-and-prune AABB prefilter limits candidate pairs to a 0.02 m
  clearance horizon. Pairs with overlapping AABBs also pass an OBB prefilter.
- Every candidate pair overlapping in AABB and OBB goes through a VTK
triangle-contact test and, when that is false, an explicit nested-AABB
containment test (a solid wholly inside another has nested AABBs and no
triangle-surface intersection). Suspected pairs get an exact OCC boolean
common volume. A common volume above `1e-9 m^3` is a collision and fails the
check. The triangle prefilter uses 0.5 mm tessellation; a very shallow overlap
below that prefilter resolution could still be missed.
- Clearance inside the 0.02 m search horizon is a deterministic estimate:
candidates are ranked by full-mesh tessellated vertex distance, then exact OCC
minimum distance runs on the closest 8 pairs. This is not a global-minimum
proof for large sparse faces. Touching (zero clearance) is allowed; only
positive overlap volume is a collision. `min_clearance_m` is null when no pair
is within the horizon; `min_clearance_at_least_m` is then 0.020 m.
- Rod and tube joint children pivot at the member midpoint `(start_m + end_m)/2`
plus the pattern offset, not at their zero `position_m` marker.
- The joint transform model matches the ROM sampler: rotations use the child
  instance position as the origin, and spherical/fixed joints are not sampled.
- Collision records list joint, sample value, moved instance, other instance,
  and exact overlap volume (up to 200 listed; the total count is complete).

The result also includes `motion.geometry_checked`, `motion.collision_pairs`,
`motion.min_clearance_m`, `motion.min_clearance_at_least_m`,
`motion.clearance_is_exact_within_horizon`, `motion.min_clearance_pair`,
`motion.samples_checked`, and method/tolerance fields. The Rust controller
requires the two checks `motion_geometry_checked` and `motion_collision_free`
in addition to the original six checks.

## Failure semantics

- Malformed request envelope: exit 2, `result.json` with `bad_request`, no
  artifact.
- Invalid AssemblySpec (including joint rules, duplicate child joint, cycles):
  exit 0, `result.json` failed with `invalid_assembly_spec`, no artifact.
- Valid spec with failed checks, missing/corrupt STEP, or motion collisions:
  exit 0, artifact still written and hashed, result failed with
  `assembly_kinematics_failed`.
- Unsafe `source_step` names (path separators, parent paths, non-STEP names):
  exit 2, `bad_request`, no artifact.

Deterministic sorted JSON; no network access.

## Tests

```bash
cd adapters/assembly_kinematics
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

14 tests pass. The fixture covers fixed hierarchy only, revolute, prismatic,
spherical and cylindrical joints, a fixed root ground link, default parent
anchor modulo mapping, finite ROM samples, deterministic artifact bytes,
invalid type/axis/limits/duplicate child/cross-subsystem/cycle specs, unknown
joint fields, malformed request envelopes, a deliberate prismatic collision
negative, a fully contained moving solid negative, a clear-motion positive with
reported clearance, a tube/rod midpoint pivot regression, missing/corrupt
STEP failure, unsafe STEP names, and missing `source_step` failure.

The tests build the STEP fixtures with the real `assembly_build` adapter.

## Limits

- Motion is sampled at 5 values per moving joint, not a continuous swept-volume
  proof. It does not check two joints moving at the same time, dynamics,
  inertia loads, or contact stress.
- Five samples per joint can miss a collision that exists only between sample
  poses. Clearance is a deterministic estimate inside the 0.02 m horizon (top
  8 candidates by tessellated distance); pairs farther away are reported as at
  least 0.02 m, not as a global minimum. OCC booleans and distances use the
  model tolerance.
- Motion is 5-sample travel screening, not a continuous swept-volume proof.
- Repeated pattern instances use the documented modulo parent mapping; it is
  not a geometric mate finder.
- Spherical axes and cylindrical translation are not sampled.
- Joint origins are not modelled: revolute/cylindrical joints rotate about the
  child instance solid centre (tube/rod midpoint for those kinds), not a
  separately specified hinge line or bearing axis. Control surfaces and doors
  represented by one solid therefore pivot at their centre; treat travel
  collision/clearance results for those parts as a coarse screen.
- This adapter does not prove occupant clearance, airworthiness, or road
  legality.
