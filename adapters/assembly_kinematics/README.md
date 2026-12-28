# assembly_kinematics adapter

Kinematic topology and range-of-motion (ROM) screening for an
`AssemblySpec`. The adapter reads only `request.input.assembly_spec`; it does
not import STEP or CadQuery. This is topology and finite-motion screening, not
dynamics, collision checking, or a manufacturing release.

## Input and output

Request: `request.input.assembly_spec` with optional `parent` links and optional
`joints`. Artifact (exact set): `assembly-kinematics.json`
(`loop.assembly-kinematics.v1`). `spec_contract.py` is a self-contained
validator copy with parent and joint validation; it never imports another
adapter.

```json
{
  "schema": "loop.assembly-kinematics.v1",
  "passed": true,
  "checks": {
    "spec_valid": true, "connected": true, "acyclic": true,
    "mobility_nonnegative": true, "joints_mapped": true, "rom_finite": true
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

## Failure semantics

- Malformed request envelope: exit 2, `result.json` with `bad_request`, no
  artifact.
- Invalid AssemblySpec (including joint rules, duplicate child joint, cycles):
  exit 0, `result.json` failed with `invalid_assembly_spec`, no artifact.
- Valid spec with failed checks: exit 0, artifact still written and hashed,
  result failed with `assembly_kinematics_failed`.

Deterministic sorted JSON; no network access.

## Tests

```bash
cd adapters/assembly_kinematics
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

7 tests pass. The fixture covers fixed hierarchy only, revolute, prismatic,
spherical and cylindrical joints, a fixed root ground link, default parent
anchor modulo mapping, finite ROM samples, deterministic artifact bytes,
invalid type/axis/limits/duplicate child/cross-subsystem/cycle specs, unknown
joint fields, and malformed request envelopes.

The five checked-in packs (no explicit joints yet) pass with zero mobility,
`max_depth = 1`, and 80 / 268 / 437 / 979 / 2,319 instances.

## Limits

- Topology and single-joint ROM sampling only. No dynamics, inertia loads,
  contact, collision, or swept-volume checks.
- Repeated pattern instances use the documented modulo parent mapping; it is
  not a geometric mate finder.
- Spherical axes and cylindrical translation are not sampled.
- This adapter does not prove occupant clearance, suspension travel, steering
  clearance, or airworthiness.
