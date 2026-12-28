# Loop engine assembly contracts (v1)

This file is the source of truth for the multi-part assembly layer: `AssemblySpec`,
`assembly_build`, `assembly_check`, the assembly QA record, and the assembly
manifest. It extends the single-part plate loop in [`CONTRACTS.md`](CONTRACTS.md).
Phase 2 adds optional `parent` hierarchy, `assembly_integrity`, `assembly_draw`,
the four-stage pipeline, and `qualify-component`; read
[`ASSEMBLY_PHASE2.md`](ASSEMBLY_PHASE2.md) together with this file. Phase 3 adds
optional `joints`, `assembly_interference`, `assembly_kinematics`, `vehicle_fea`,
drawing reference annotations, and the seven-stage manifest v2; read
[`ASSEMBLY_PHASE3.md`](ASSEMBLY_PHASE3.md) together with this file.
All public JSON uses SI units. STEP files use millimetres.

The assembly layer is for scale concept models. Five benchmark packs cover a
bicycle, a car, a box truck, a Boeing 757-200, and an Airbus A380-800. A pack is
not an OEM drawing, a certified stress model, or a manufacturing release.

## Design intent

- One `AssemblySpec` describes a complete vehicle concept as a flat list of
  component types, each with a repeat pattern. Every instance is real CAD
  geometry in one assembly STEP.
- Kinds are generic mechanical shapes: `box`, `plate`, `tube`, `rod`, `wheel`,
  `wing`, `fuselage`, and `nacelle`. Complex parts are built from these kinds.
- The builder never approves its own geometry. `assembly_check` re-imports
  `assembly.step` and checks solids, bounds, scale, volume, material coverage,
  subsystem coverage, mass budget, and instance budget.
- `loop-engine evaluate-assembly` runs build -> independent check -> manifest.
  Exit codes follow the plate loop: `0` passed, `2` evaluated but failed, `1`
  invalid input or adapter/contract error.
- Mass is a BOM roll-up: analytic unit volume x material density x pattern
  count. STEP carries geometry, not material assignments. The BOM carries the
  material map. Because the independent check verifies total volume against the
  same geometry contract, the mass roll-up is tied to real CAD volume.

## AssemblySpec

```json
{
  "schema": "loop.assembly-spec.v1",
  "assembly_id": "car-sedan-01",
  "vehicle_class": "car",
  "designation": "4.70 m sedan concept",
  "description": "Four-door sedan with body, wheels, powertrain, cabin, and thermal parts.",
  "envelope_m": { "length": 4.70, "width": 1.85, "height": 1.45 },
  "mass_budget_kg": 1900.0,
  "components": [{
    "id": "body.floor_pan",
    "name": "Floor pan",
    "part_number": "CAR-BODY-001",
    "subsystem": "body",
    "kind": "box",
    "material_id": "aluminum_6061_t6",
    "parameters": { "size_m": [4.10, 1.55, 0.03] },
    "position_m": [2.35, 0.0, 0.26],
    "rotation_deg": [0.0, 0.0, 0.0],
    "pattern": { "count": 1, "offset_m": [0.0, 0.0, 0.0] }
  }]
}
```

Top-level rules:

- `schema` must be `loop.assembly-spec.v1`. Unknown fields anywhere are rejected.
- `assembly_id` has 3 to 80 characters from `[a-z0-9][a-z0-9._-]*`.
- `vehicle_class` is `bicycle`, `car`, `truck`, or `airliner`.
- `designation` has 1 to 120 printable characters. `description` has 1 to 500.
- `envelope_m` is `{length, width, height}` in metres and must be inside the
  class envelope limits below.
- `mass_budget_kg` is finite, greater than zero, and at most `700000`.
- `components` is a non-empty list. Base component count is at most 5000. The
  expanded instance count is at most 5000 and must meet the class minimum.

### Component fields

Required: `id`, `name`, `part_number`, `subsystem`, `kind`, `material_id`,
`parameters`. Optional: `position_m` (default `[0,0,0]`), `rotation_deg`
(default `[0,0,0]`), `pattern` (default `{count: 1, offset_m: [0,0,0]}`).

- `id` has 2 to 96 characters from `[a-z0-9][a-z0-9_.-]*` and is unique.
- `name` has 1 to 120 printable characters.
- `part_number` has 2 to 64 characters from `[A-Z0-9][A-Z0-9_-]*`.
- `subsystem` has 2 to 32 characters from `[a-z][a-z0-9_]*`.
- `kind` is one of `box`, `plate`, `tube`, `rod`, `wheel`, `wing`, `fuselage`,
  `nacelle`.
- `material_id` is one of the materials in this file.
- `position_m`, `rotation_deg`, and `pattern.offset_m` are finite 3-vectors.
- `pattern.count` is an integer from 1 to 200. When count is greater than 1,
  the offset norm is at least `1e-6` m and at most `100` m.
- For `tube` and `rod`, `position_m` and `rotation_deg` must be zero. Their
  start and end points are in assembly coordinates. A pattern offsets both
  points. For every other kind, the pattern offsets `position_m`.

Expanded instance `i` uses `i * pattern.offset_m`, with `i` from `0` to
`count - 1`. Its internal instance id is `<component id>#<i>`.

### Transforms (all kinds except tube and rod)

Local geometry is rotated by Euler angles `rotation_deg = [rx, ry, rz]` in
degrees using `R = Rz(rz) * Ry(ry) * Rx(rx)` (rotate about fixed X, then Y,
then Z), then translated by `position_m`. For tube and rod, `start_m` and
`end_m` are already in assembly coordinates.

### Class envelope, detail minimum, and required subsystems

| Class | Length m | Width m | Height m | Min instances | Required subsystems |
| --- | --- | --- | --- | ---: | --- |
| `bicycle` | 1.2 to 2.5 | 0.3 to 0.9 | 0.7 to 1.5 | 30 | `frame`, `wheels`, `drivetrain`, `cockpit`, `brakes` |
| `car` | 2.5 to 6.5 | 1.2 to 2.6 | 0.9 to 2.3 | 60 | `body`, `wheels`, `suspension`, `steering`, `powertrain`, `cabin`, `electrical`, `thermal` |
| `truck` | 4.0 to 18.0 | 1.8 to 3.0 | 2.0 to 4.5 | 80 | `chassis`, `cab`, `cargo`, `wheels`, `suspension`, `powertrain`, `cabin`, `brakes`, `thermal` |
| `airliner` | 20.0 to 90.0 | 20.0 to 90.0 | 8.0 to 30.0 | 150 | `fuselage`, `wing`, `empennage`, `propulsion`, `landing_gear`, `cabin`, `systems`, `payload` |

Additional subsystems are allowed if the name follows the subsystem pattern.

## Materials

All values are nominal screening values, not design allowables.

| `material_id` | Density kg/m3 | E Pa | Poisson | Yield Pa |
| --- | ---: | ---: | ---: | ---: |
| `steel_1018_nominal` | 7850 | 205.0e9 | 0.29 | 370.0e6 |
| `aluminum_6061_t6` | 2700 | 68.9e9 | 0.33 | 276.0e6 |
| `aviation_aluminum_2024_t3` | 2780 | 73.1e9 | 0.33 | 345.0e6 |
| `aviation_aluminum_7075_t6` | 2810 | 71.7e9 | 0.33 | 503.0e6 |
| `titanium_ti6al4v` | 4430 | 113.8e9 | 0.342 | 880.0e6 |
| `carbon_fiber_epoxy` | 1600 | 70.0e9 | 0.30 | 600.0e6 |
| `glass_laminated` | 2500 | 70.0e9 | 0.22 | 70.0e6 |
| `rubber_tire` | 1100 | 0.01e9 | 0.49 | 15.0e6 |
| `seat_foam` | 60 | 0.005e9 | 0.30 | 0.2e6 |
| `copper_wire` | 8960 | 110.0e9 | 0.34 | 200.0e6 |
| `lithium_ion_cell` | 2400 | 10.0e9 | 0.30 | 100.0e6 |

## Component kinds

Every kind has an exact parameter key set. Missing or extra keys are rejected.
All dimensions are metres. `semi_span_m` and lengths are bounded at 100 m.
Wall thickness is at least `0.0005` m where a wall exists. All numeric values
must be finite.

Geometry coordinates are assembly metres; STEP output is metres x 1000.

### `box`

Parameters: `size_m` (`[x, y, z]`).

Local solid: axis-aligned box centred at the origin. `x`, `y`, `z` are greater
than zero and at most 100 m.

Unit volume: `x * y * z`.

### `plate`

Parameters: `length_m`, `width_m`, `thickness_m`, `corner_radius_m`,
`hole_diameter_m`, `hole_inset_m`, `hole_count`.

Same rules as the `mounting_plate` family in `CONTRACTS.md`: `hole_count` is
exactly 4, four vertical corner fillets of radius `R`, four vertical through
holes at `(E,E)`, `(L-E,E)`, `(L-E,W-E)`, `(E,W-E)`, and minimum wall 1 mm for
edge, opposite holes, and fillet clearance. Local solid occupies
`x in [0,L]`, `y in [0,W]`, `z in [0,T]`.

Unit volume: `(L*W - (4 - pi)*R^2 - 4*pi*(D/2)^2) * T`.

### `tube`

Parameters: `start_m`, `end_m`, `outer_diameter_m`, `wall_thickness_m`.

Local solid: hollow circular cylinder from `start_m` to `end_m`, closed annular
ends. Distance `L` must be greater than zero; outer diameter must be greater
than `2 * wall_thickness_m`; wall must be at least `0.0005` m. A pattern
offsets both endpoints.

Unit volume: `pi * ((outer_diameter_m/2)^2 - (outer_diameter_m/2 - wall_thickness_m)^2) * L`.

### `rod`

Parameters: `start_m`, `end_m`, `diameter_m`.

Local solid: solid circular cylinder from `start_m` to `end_m`. `diameter_m`
is greater than zero. A pattern offsets both endpoints.

Unit volume: `pi * (diameter_m/2)^2 * L`.

### `wheel`

Parameters: `outer_diameter_m`, `width_m`, `rim_diameter_m`,
`tire_thickness_m`, `rim_width_m`, `rim_inner_diameter_m`, `hub_diameter_m`,
`hub_width_m`, `spoke_count`, `spoke_width_m`, `spoke_depth_m`.

Local geometry is centred at the origin with the wheel axis along local `+Y`.

Let `D`, `W`, `Dr`, `t`, `ri_d`, `rh_d` be outer, width, rim, tire thickness,
rim inner, and hub diameters. Rules:

- `D > Dr > ri_d > rh_d > 0`; `W > 0`.
- `t > 0`; `t <= 0.8 * min((D - Dr)/4, W/2)`. This keeps the inner tire ellipse
  positive.
- `0 < rim_width_m <= W`; `0 < hub_width_m <= rim_width_m`;
  `0 < spoke_depth_m <= hub_width_m`.
- `spoke_count` is an integer from 3 to 60. Three or more spokes are required
  so the hub connects to the rim in one solid.
- `spoke_width_m > 0`.
- `(ri_d - rh_d)/2 >= max(spoke_width_m, 0.002)`.
- `2*pi * ((ri_d + rh_d)/4) / spoke_count >= 1.1 * spoke_width_m`.

Geometry, fused into one solid:

1. Tire: elliptical torus with outer radial semi-axis `a=(D-Dr)/4`, axial
   semi-axis `b=W/2`, and major radius `Rm=(D+Dr)/4`, minus the concentric
   elliptical torus with semi-axes `a-t` and `b-t` and the same `Rm`.
2. Rim: annular cylinder along Y, outer radius `Dr/2`, inner radius `ri_d/2`,
   width `rim_width_m`, centred at the origin.
3. Hub: solid cylinder along Y, radius `rh_d/2`, width `hub_width_m`.
4. Spokes: `spoke_count` radial rectangular bars, each spanning radius
   `rh_d/2` to `ri_d/2`, tangential width `spoke_width_m`, axial depth
   `spoke_depth_m`, spaced evenly around Y.

Unit volume: `2*pi^2*Rm*(a*b - (a-t)*(b-t)) + pi*((Dr/2)^2 - (ri_d/2)^2)*rim_width_m
+ pi*(rh_d/2)^2*hub_width_m + spoke_count*(ri_d - rh_d)/2*spoke_width_m*spoke_depth_m`.

The fuse may use a tiny overlap to make one valid solid; expected volume uses
this formula and the 0.5% total assembly volume tolerance absorbs the overlap.

### `wing`

Parameters: `root_chord_m`, `tip_chord_m`, `semi_span_m`, `thickness_ratio`,
`sweep_deg`, `dihedral_deg`, `side`, `skin_thickness_m`.

Local geometry: taper wing panel from the root leading edge at the origin.
Chord runs along `+X`; span runs along `side * Y` where `side` is `-1` (left)
or `+1` (right). Each section is a symmetric NACA 4-digit `00xx` airfoil with
closed trailing edge:

`z/c = 5*tr*(0.2969*sqrt(u) - 0.1260*u - 0.3516*u^2 + 0.2843*u^3 - 0.1036*u^4)`

for `u` in `[0,1]`. The leading edge of a section at span distance `s` is at
`x = -tan(sweep_deg) * s`, `y = side * s`, `z = tan(dihedral_deg) * s`.
The trailing edge is at `x + chord`. Section chord varies linearly from
`root_chord_m` at the root to `tip_chord_m` at the tip.

Rules: chords and span greater than zero; chords and span at most 100 m;
`sweep_deg` in `[-15, 75]`; `dihedral_deg` in `[-15, 15]`; `side` is -1 or 1;
`thickness_ratio` in `[0.03, 0.30]`; `skin_thickness_m >= 0.0005`;
`2*skin_thickness_m/thickness_ratio <= 0.8*min(root_chord_m, tip_chord_m)`.

The solid is a hollow shell: outer loft minus inner loft. The inner section at
each span station has chord `c - 2*skin_thickness_m/thickness_ratio`, same
thickness ratio, and is centred on the outer section's mid-chord.

Airfoil area factor: `K = 0.6808833333333333`, so a section area is
`K * thickness_ratio * chord^2`.

Unit volume: `K * tr * semi_span_m * [F(cr, ct) - F(cr - d, ct - d)] / 3`,
where `d = 2*skin_thickness_m/tr` and `F(a,b) = a^2 + a*b + b^2`.

### `fuselage`

Parameters: `length_m`, `start_width_m`, `start_height_m`, `end_width_m`,
`end_height_m`, `wall_thickness_m`.

Local geometry starts with the centre of the start section at the origin and
extends along `+X`. Outer shape: ruled loft between a vertical ellipse at
`x=0` with width/height `start_width_m`/`start_height_m` and an ellipse at
`x=length_m` with `end_width_m`/`end_height_m`. Inner loft uses both widths and
heights reduced by `2*wall_thickness_m`. Solid is outer minus inner. Both
lofts are capped at their ends, so the shell has end walls.

Rules: all dimensions positive; every width/height at both ends is greater
than `2*wall_thickness_m + 0.002`; wall at least `0.0005` m; length at most
100 m.

Unit volume: `pi*length_m/24 * G(w0,h0,w1,h1) - pi*length_m/24 * G(w0-2t,h0-2t,w1-2t,h1-2t)`,
where `G(a,b,c,d) = 2*a*b + a*d + c*b + 2*c*d`.

### `nacelle`

Parameters: `length_m`, `inlet_diameter_m`, `outlet_diameter_m`,
`wall_thickness_m`.

Local geometry starts at the centre of the inlet at the origin and extends
along `+X`. It is a circular hollow duct equivalent to `fuselage` with
`width = height = diameter`.

Rules: all dimensions positive; both diameters greater than
`2*wall_thickness_m + 0.002`; wall at least `0.0005` m; length at most 100 m.

Unit volume: `pi*length_m/12 * [d0^2 + d0*d1 + d1^2 - ((d0-2t)^2 + (d0-2t)*(d1-2t) + (d1-2t)^2)]`.

## Adapters

Both adapters use the common envelope from `CONTRACTS.md` and are called as
`<python> adapters/<name>/adapter.py --request <request.json> --out <job_dir>`.
`request.input.assembly_spec` carries the AssemblySpec. Both adapters must
validate the spec independently, reject unknown fields, fail closed, write
deterministic JSON with sorted keys, and report `cadquery` as the engine.

### `assembly_build`

Output artifacts (exact set): `assembly.step`, `assembly-meta.json`,
`bill-of-materials.json`.

- `assembly.step`: one STEP compound containing one solid per expanded instance.
  Normalise the STEP `FILE_NAME` timestamp to `1970-01-01T00:00:00` for
  deterministic output.
- `assembly-meta.json`: schema `loop.assembly-build-meta.v1`; engine,
  assembly_id, vehicle_class, instance_count, component_types, bounds_mm,
  bounds_m, extents_m, envelope_m, volume_m3, mass_kg.
- `bill-of-materials.json`: schema `loop.bill-of-materials.v1`; assembly_id,
  line_items sorted by component id, each with id, name, part_number,
  subsystem, kind, material_id, quantity, unit_volume_m3, unit_mass_kg,
  total_volume_m3, total_mass_kg; totals with line_items, instances,
  volume_m3, mass_kg, by_material, by_subsystem.
- `result.summary`: instance_count, component_types, volume_m3, mass_kg,
  bounds_m, envelope_m.

### `assembly_check`

Reads `assembly.step`. Input: `assembly_spec`. Output artifact (exact set):
`assembly-qa.json`, schema `loop.assembly-qa.v1`.

```json
{
  "schema": "loop.assembly-qa.v1",
  "passed": true,
  "checks": {
    "valid_solids": true,
    "solid_count_match": true,
    "bounds_within_envelope": true,
    "scale_match": true,
    "volume_match": true,
    "mass_budget": true,
    "materials_resolved": true,
    "subsystems_present": true,
    "instance_budget": true
  },
  "expected": {
    "instance_count": 0,
    "component_types": 0,
    "volume_m3": 0.0,
    "mass_kg": 0.0,
    "mass_budget_kg": 0.0,
    "subsystems": [],
    "envelope_m": {"length": 0.0, "width": 0.0, "height": 0.0}
  },
  "measured": {
    "solid_count": 0,
    "valid_solids": 0,
    "volume_m3": 0.0,
    "surface_area_m2": 0.0,
    "bounds_m": {"x": [0.0, 0.0], "y": [0.0, 0.0], "z": [0.0, 0.0]},
    "extents_m": {"length": 0.0, "width": 0.0, "height": 0.0},
    "scale_ratio": {"length": 0.0, "width": 0.0, "height": 0.0}
  },
  "errors": []
}
```

Checks, all mandatory:

- `valid_solids`: every solid imports and `isValid()` is true.
- `solid_count_match`: imported solid count equals expected instance count.
- `bounds_within_envelope`: assembly bounds lie within `x in [0, L]`,
  `y in [-W/2, W/2]`, `z in [0, H]` with tolerance `max(0.005 m, 0.001*max(L,W,H))`.
- `scale_match`: each measured extent divided by the matching envelope
  dimension is in `[0.98, 1.002]`. This is the to-scale gate.
- `volume_match`: relative error between measured STEP volume and expected
  analytic volume is at most `0.005` (0.5%).
- `mass_budget`: expected BOM mass is less than or equal to `mass_budget_kg`.
- `materials_resolved`: every component material exists in the table above.
- `subsystems_present`: every required subsystem for the vehicle class appears.
- `instance_budget`: expanded instance count is between the class minimum and
  5000 inclusive.
- `passed` is true only when every check is true and `errors` is empty.

Bounds in QA use metres with the same shape convention as plate QA:
`{"x":[min,max],"y":[min,max],"z":[min,max]}`. All adapters must use the metre
bounds in assembly QA; `bounds_mm` appears only in build metadata.

## Manifest and CLI

`loop-engine evaluate-assembly --spec <file> --out <dir>` runs:

1. `assembly_build` (adapter `assembly_build`)
2. `assembly_check` (adapter `assembly_check`, receives `assembly.step`)

`assembly-manifest.json` has schema `loop.assembly-manifest.v1` and fields:
schema, run_id, created_at, input_hash, overall_status, passed, assembly_id,
vehicle_class, stages (using the common stage shape), artifacts (hashes and
sizes from the strict adapter runner), engines, qa, metrics, violations, notes.
`metrics` contains at least: component_types, instance_count, volume_m3,
mass_kg, mass_budget_kg, extents_m, envelope_m, scale_ratio, subsystems,
subsystem_counts, materials, material_mass_kg.
Incomplete or failed runs are not passing. If `assembly_build` fails, the
`assembly_check` stage is blocked and marked failed, not skipped.
The pipeline never labels a concept vehicle pack as airworthy, road-legal, or
release-ready. Notes must say the mass and geometry are preliminary screening
values and that drawings, detailed stress, and manufacturing checks remain
required.
