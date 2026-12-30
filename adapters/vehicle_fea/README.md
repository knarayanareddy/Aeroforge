# vehicle_fea adapter

Reduced-order whole-vehicle structural screening with a real 3-D
Euler-Bernoulli frame finite-element solve. It reads an `AssemblySpec` and
optional STEP geometry, and writes `vehicle-fea.json` (`loop.vehicle-fea.v1`).

> **Scope:** coarse global screening from a geometry-derived reduced frame
> model. It is not detailed shell/solid FEA, not a certification model, and not
> a design-allowable analysis. See the limits below.

## Input and output

Request: `request.input.assembly_spec` (a `loop.assembly-spec.v1` object; the
self-contained `spec_contract.py` copy validates it and accepts the optional
phase-3 `joints` array). The Rust controller passes the optional
`request.input.source_step` plain filename (for example `"assembly.step"`) and
copies the built STEP into the job directory. A passing artifact requires
`source_step`: the adapter re-imports the STEP solids and derives member
geometry and sections from them.
When it is absent (standalone adapter requests and unit tests), the adapter
uses the same geometric rules on spec primitive dimensions and records
`summary.geometry_source = "spec_primitives"`, but that fallback is test-only
and cannot pass: `model_valid` stays false because a passing artifact requires
re-imported STEP geometry.

The adapter does not import the builder and never reads builder metadata or
the BOM. No network.

Artifact (exact set): `vehicle-fea.json`, schema `loop.vehicle-fea.v1`.

```json
{
  "schema": "loop.vehicle-fea.v1",
  "passed": true,
  "checks": {
    "model_valid": true,
    "solved_all_cases": true,
    "reaction_balance": true,
    "finite_results": true,
    "stress_screen": true,
    "buckling_screen": true,
    "modal_results": true
  },
  "load_cases": [
    {
      "name": "vertical_1g",
      "description": "...",
      "max_displacement_m": 0.0,
      "max_displacement_node": 0,
      "max_stress_pa": 0.0,
      "max_normal_stress_pa": 0.0,
      "max_torsional_shear_pa": 0.0,
      "max_stress_element": "id",
      "min_yield_safety_factor": 0.0,
      "stress_screen_ok": true,
      "min_buckling_safety_factor": 0.0,
      "max_buckling_utilization": 0.0,
      "max_buckling_element": "id",
      "buckling_screen_ok": true,
      "reaction_balance_error_pct": 0.0,
      "reaction_force_sum_n": [0.0, 0.0, 0.0],
      "applied_force_sum_n": [0.0, 0.0, 0.0],
      "solver": {"method": "...", "dof_count": 0, "free_dof_count": 0, "residual_relative": 0.0, "support_springs": {}}
    }
  ],
  "summary": {
    "assembly_id": "...",
    "vehicle_class": "...",
    "geometry_source": "step",
    "node_count": 0,
    "beam_count": 0,
    "component_beam_count": 0,
    "connector_beam_count": 0,
    "support_node_count": 0,
    "total_mass_kg": 0.0,
    "bom_mass_kg": 0.0,
    "mass_relative_error": 0.0,
    "boundary_conditions": "...",
    "material_assumptions": "...",
    "gravity_m_s2": 9.80665,
    "stress_screen_factor": 1.0,
    "buckling_sf_limit": 1.0,
    "stress_metric": "...",
    "buckling_metric": "...",
    "modal": {"method": "...", "mode_count": 6, "frequencies_hz": [], "limits": "..."},
    "node_selection": {},
    "limits": []
  },
  "errors": []
}
```

`result.json` follows `loop.adapter-result.v1`. `summary` in the result
contains `vehicle_fea_passed`, `failed_checks`, counts, mass and each load
case's compact metrics. Valid domain failures (failed checks) exit 0 with
`status: "failed"`, error code `vehicle_fea_failed`, and the artifact still
declared and hashed. Invalid AssemblySpec exits 0 with
`invalid_assembly_spec`, failed result, and no artifact. Malformed request
envelope (including a path-like `source_step`) or missing NumPy exits 2 with
`malformed_request` or `engine_unavailable`. A missing or mismatched STEP file
is a domain model-build failure: exit 0, failed artifact. JSON is
deterministic, sorted, finite-only, and written atomically.

## Method

### Frame element and solver

- Two-node 3-D Euler-Bernoulli frame element, 6 DOF per node
  (`ux, uy, uz, rx, ry, rz`): axial, torsion, and bending in two local planes
  (12x12 local stiffness; 3-D direction-cosine transformation; assembled into
  a dense global stiffness matrix).
- A dense direct solve (`numpy.linalg.solve`) with constrained DOFs eliminated
  and prescribed values moved to the right-hand side. Reaction forces are
  recovered from `K u - F`, plus grounded spring reactions. Residual relative
  is `||K u - F||_free / ||rhs||` and must be <= 1e-6.
- Section properties: `A`, `Iy`, `Iz`, `J`, extreme-fibre distances `cy`, `cz`,
  torsion radius `rt`, `E`, `G`, and nominal yield. `G = E / (2(1 + nu))`.
  Material values come from the pack's material ids and `spec_contract.py`.
- Stress recovery per element: axial force, end moments and torque from local
  end forces. Normal stress = `|N|/A + |My|*cz/Iy + |Mz|*cy/Iz` (conservative
  extreme-fibre sum). Torsional shear = `|T|*rt/J`. Combined stress uses
  `sigma_vm = sqrt(sigma^2 + 3*tau^2)`. Transverse shear is ignored.
- Euler buckling: pinned-pinned critical load
  `Pcr = pi^2 * E * min(Iy, Iz) / L^2` against the axial compression at each
  beam end; the minimum buckling safety factor must be >= 1.0.
- Modal screening: lumped diagonal mass matrix (nodal translational mass plus
  rotary inertia `m * L_char^2 / 12` using the median component-beam length),
  grounded vertical support springs, Cholesky reduction of the generalized
  eigenproblem. The six lowest undamped frequencies are reported.
- The same closed-form element is validated against the analytic cantilever
  beam for tip deflection and bending stress, and for horizontal and vertical
  beam orientations, including a two-element cantilever.
- `crosscheck_solid.py` builds a two-element rectangular cantilever as STEP
  solids, runs the structural member selector on the STEP, solves the reduced
  frame, and compares tip deflection, root reaction and peak root stress with
  a full 3-D C3D8I CalculiX solid mesh. It also checks a spring-supported tip
  against the closed-form beam-plus-spring deflection. Measured: deflection
  **1.214%** difference (reduced -1.5119 mm vs solid -1.4937 mm, limit 5%),
  reaction **0.0007%** (100.000 N vs 100.001 N, limit 2%), peak von Mises
  stress **15.4%** (6.250 MPa extreme-fibre vs 5.415 MPa solid, limit 20%),
  and spring-supported deflection error **<1e-6%**. The pytest suite runs this
  check when `ccx` is available.

### Geometry-derived nodes, members, and masses

The reduction is deterministic and documented in `summary.node_selection`:

1. **Geometry source:** with `source_step`, CadQuery/OCP re-imports the STEP
   compound, checks the solid count equals the expanded spec instance count,
   checks each solid volume against the analytic spec volume within 0.5%, and
   measures each solid's oriented bounding box (OBB), volume, and centre. Solid
   order is mapped to spec component instances. The adapter never reads builder
   metadata or BOM.
2. **Beam-like solids:** only ductile materials (`E >= 20 GPa`,
   `yield >= 100 MPa`) and beam/shell kinds (`tube`, `rod`, `box`, `wing`,
   `fuselage`, `nacelle`) are candidates. A candidate needs a minimum length
   `0.06 * envelope diagonal`, axis aspect ratio at least 3 for tubes/rods, 4
   for boxes, and 1.5 for shells, and a minimum cross-section dimension
   `max(0.02 m, 0.012 * envelope height)`. No component-id tokens or subsystem
   whitelists are used.
3. **Mechanism and load-path filter:** components moved by an explicit
   non-fixed joint and all their descendants are treated as mechanisms, not
   primary frame members. Lifting/shell surfaces (`wing`, `fuselage`,
   `nacelle`) define the frame when present. Otherwise solid rods are excluded
   as mechanism links/axles, tubes need aspect ratio >= 5.5 and measured
   section fill >= 0.12 (excluding thin-walled tanks, cans and exhaust
   shields), low-density composite boxes are excluded as panels, and the
   remaining members must frame into connected endpoint-to-segment load-path
   groups of at least two members (using XY projection for horizontal pairs).
   Bumpers, grilles, dashboards, tanks, exhaust stacks, shafts and fairings
   are excluded by these geometric/topological rules.
4. **Family filter:** thin secondary members are dropped when their area is
   below 25% (tube/rod) or 15% (box) of the largest area in the same geometry
   family. Members with an endpoint inside a rubber-tired wheel attachment
   zone (`0.95 * measured wheel radius`) are treated as suspension/landing-gear
   compliance instead of primary frame members. Wheel-kind solids that are not
   rubber-tired (for example engine fans) are lumped mass, not supports.
5. **Sections from measured geometry:** section area is measured solid volume
   divided by member length. OBB extents projected on the solver's local axes
   give cross-section dimensions. Tubes/rods use exact annulus properties from
   measured outer radius and area; wings use an equivalent thin-walled box;
   fuselage/nacelle use an equivalent thin-walled elliptical shell; boxes use a
   rectangular section scaled by measured fill. Wing solids split into 4
   segments, fuselage into 2, nacelle into 1. A node budget of 200 and a
   component-beam budget of 160 cap the model.
6. **Lifting surfaces:** wing-like solids whose span is at least half the
   largest wing-like span become lifting-surface stations for lift/gust loads.
   This includes the horizontal stabilizer when its span passes that threshold;
   the shell-dominant rule can also keep nacelles as primary beams. All such
   solids enter the frame and, where applicable, the lift cases. Chord
   distribution uses spec chord parameters when present, otherwise the measured
   OBB mean chord with an assumed taper. It weights stations by local chord and
   drops the root station, so it is a coarse trapezoidal approximation. Each
   station carries the measured beam span axis; lift acts at 25% chord forward
   of the beam axis, so the applied torque is the `r x F` component along that
   axis (`r = (-0.25 c, 0, 0)`, `F = (0, 0, lift)`).
7. **Wheel supports:** one support node per rubber-tired wheel instance at its
   measured solid centre. Close centres (within 0.05 m) merge. Each support
   gets a vertical spring stiffness derived from its wheel geometry and rubber
   material (`k = 0.001 * E_rubber * pi * D * width / tire_thickness`).
8. **Car equivalent body:** the car class adds a 4-segment equivalent
   closed-box body beam whose width/height come from the STEP extent
   (`0.8*width x 0.3*height`, 12 mm aluminum wall) and whose stations include
   the measured axle positions. It carries no lumped mass and is included in
   stress screening.
9. **Connectors and routing:** all nodes are joined into one connected graph by
   numerical connector beams. Pure wheel nodes first attach to the strongest
   nearby member node. Remaining disconnected parts attach by minimum
   `distance / (strength_i + strength_j)`. Node strength is the largest
   incident geometric member rank `L*sqrt(A)`, so long primary members attract
   supports and lumped masses ahead of short deep boxes or thin shafts.
   Connector sections average incident component sections; connectors carry
   load and are **not stress or buckling screened**, but each case reports the
   connector peak von Mises stress and strain-energy share so connector-
   dominated results are visible.
10. **Mass lumping:** every expanded component instance's analytic mass is
   assigned once, preserving total BOM mass exactly:
   - wheel mass -> its support node;
   - selected beam component mass -> split equally over that component's beam
     nodes;
   - all other components -> nearest strong node by `distance / strength`.
   The lumped total is checked against the BOM mass within 1e-6 relative.

The node cap is 200. Actual node counts are 9 (bicycle), 35 (car), 38 (truck),
40 (757-200), and 62 (A380-800).

## Boundary conditions and load cases

Rubber-tired wheel support nodes restrain `UX = UY = 0` and `RX = 0` (wheel
spin). Vertical `UZ` is carried by a grounded spring per support, derived from
that wheel's tire geometry and rubber material. Built packs measure 186,925
N/m (bicycle), 380,133 N/m (car), 334,265 N/m (truck), 247,737–311,018 N/m
(757-200), and 422,230–549,779 N/m (A380-800). This is a thin-ring screening
idealization, not measured tire or strut stiffness.

All loads use `g = 9.80665 m/s^2` and the pack's lumped mass. Payload/cabin
mass is already inside the pack total; no extra payload factor is added.
Cornering and lateral cases add left/right roll load transfer
(`F_lat * CG_height / track`); braking adds front/rear pitch load transfer
(`F_long * CG_height / wheelbase`). Front/rear groups split at the mid-point of
support x extent, left/right groups at the mid-point of support y extent;
centerline supports get no roll transfer. Transfer is shared equally among
supports in each group, so multi-wheel bogies are treated as equal-load nodes.
Towing is a point drawbar force at the rear-most structural node, not a uniform
body load.

**Bicycle, car, truck:**

| Case | Load |
| --- | --- |
| `vertical_1g` | 1g downward (-Z) gravity on all nodes |
| `vertical_2g` | 2g downward gravity |
| `lateral_1g` | 1g downward gravity + 1g lateral (+Y) body inertia + roll load transfer |
| `cornering_1g` | 1g downward gravity + 0.3g/0.7g/0.5g lateral (+Y) body inertia + roll load transfer (bicycle/car/truck) |
| `braking_1g` | 1g downward gravity + 0.5g/0.8g/0.6g longitudinal (+X) body inertia + pitch load transfer (bicycle/car/truck) |
| `towing_0p3g` (car, truck only) | 1g downward gravity + 0.3g drawbar pull at the rear-most structural node in -X; no uniform body inertia |
| `one_wheel_bump` | 1g gravity + prescribed `UZ = +0.02 m` (road) or `+0.01 m` (bicycle) at the front-left support; other supports keep vertical springs |

**Airliner:**

| Case | Load |
| --- | --- |
| `ground_1g` | 1g downward gravity on all nodes |
| `ground_2g` | 2g downward gravity |
| `landing_hard_2p5g` | 2.5g vertical hard-landing inertia + 0.5g longitudinal wheel spin-up inertia with pitch load transfer, using 1.5x firmed gear springs |
| `lateral_1g` | 1g downward gravity + 1g lateral (+Y) body inertia + roll load transfer |
| `ground_handling_1g` | 1g gravity + 0.5g lateral (+Y) and 0.3g longitudinal (+X) body inertia + roll and pitch load transfer |
| `braking_0p6g` | 1g gravity + 0.6g longitudinal (+X) body inertia + pitch load transfer |
| `wing_lift_1g` | 1g gravity + total-weight lift distributed to non-root lifting-surface stations weighted by local chord; lift offset by `0.25 * local_chord` for torsion about the measured wing span axis |
| `gust_wing_lift_1p5g` | 1g gravity + 1.5g total-weight gust lift with the same chord distribution and span-axis torsion |

The lift, gust, braking, towing, cornering, and hard-landing cases are
equivalent static screening loads, not multibody dynamics, tire-contact,
drop/oleo-stroke, certified flight-envelope, or manoeuvre-envelope calculations.

## Checks and pass criteria

`passed` is true only when all seven checks are true and `errors` is empty:

- `model_valid`: `source_step` is present and maps to the spec; nodes in
  `[1, 200]`; at least one component beam; at least two rubber-tired wheel
  support nodes; finite positive section properties; lumped mass matches the
  analytic BOM roll-up within 1e-6 relative (an internal consistency check;
  `assembly_integrity` independently measures STEP mass). Spec-primitive
  fallback is test-only and fails.
- `solved_all_cases`: every load case has a finite solution with linear-solve
  residual <= 1e-6.
- `reaction_balance`: every load case has
  `100 * ||sum(reaction forces) + sum(applied forces)|| / sum(||applied nodal forces||) <= 2%`,
  including spring support reactions.
- `finite_results`: all displacements, stresses, reactions and solver residuals
  are finite.
- `stress_screen`: for every case, the minimum over component beams of
  `nominal material yield / combined von Mises stress` is >= 1.0.
- `buckling_screen`: for every case, the minimum Euler buckling safety factor
  over component beams is >= 1.0. A case with no axial compression passes with
  utilization 0 and a large finite sentinel SF plus an explicit
  `buckling_no_compression` note.
- `modal_results`: at least one positive finite modal frequency from the
  reduced-frame eigenproblem.

The yield factor 1.0, nominal yields, buckling limit 1.0, support springs, and
modal mass assumptions are **coarse screening only**; they are not design
allowables. Connector beams are excluded from stress and buckling checks; the
reported connector peak stress and strain-energy share expose when they carry
substantial load. Failures add descriptive errors, so the artifact fails closed.

## Real pack results (2026-12-30, current packs with STEP)

Measured with the pinned environment from the 2026-12-30 G6 STEP artifacts.
All five packs pass all seven checks.

| Pack | Nodes | Beams / connectors | Supports | Worst yield SF (case) | Max displacement (m, case) | Peak stress MPa (element) | Worst buckling SF | First mode Hz |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| bicycle | 9 | 5 / 3 | 2 | 10.54 (`lateral_1g`) | 0.011 (`one_wheel_bump`) | 26.2 (`frame.down_tube`) | 1100.7 | 7.57 |
| car | 35 | 18 / 16 | 4 | 27.04 (`lateral_1g`) | 0.031 (`vertical_2g`) | 10.2 (`body.roof_rail_left`) | 2631.9 | 4.40 |
| truck | 38 | 16 / 21 | 6 | 1.21 (`vertical_2g`) | 0.459 (`vertical_2g`) | 304.9 (`chassis.rail_left`) | 4.9 | 1.10 |
| Boeing 757-200 | 40 | 26 / 13 | 6 | 6.41 (`gust_wing_lift_1p5g`) | 4.595 (`landing_hard_2p5g`) | 93.7 (`wing.r:seg0`) | 12106.7 | 0.38 |
| Airbus A380-800 | 62 | 30 / 31 | 22 | 4.65 (`gust_wing_lift_1p5g`) | 7.281 (`landing_hard_2p5g`) | 129.0 (`wing.r:seg0`) | 5348.3 | 0.31 |

The flexible airliner displacements reflect the coarse thin-wing equivalent
sections and soft equivalent landing-gear springs; treat them as a relative
screening indication, not a validated stiffness prediction.

Cross-check (`crosscheck_solid.py`, C3D8I solid mesh, 576 elements):
reduced tip deflection -1.5119 mm vs solid -1.4937 mm, **1.214% difference**;
root vertical reaction 100.000 N vs 100.001 N (**0.0007%**); peak root von
Mises stress 6.250 MPa extreme-fibre vs 5.415 MPa solid (**15.4%**);
spring-supported tip deflection error **<1e-6%**. Connector strain-energy share
peaks at 0.34 (bicycle), 0.64 (car), 0.39 (truck), 0.15 (757), 0.09 (A380).

## Cross-check and model caveats

The separate `crosscheck_solid.py` compares one rectangular cantilever frame
model with a full 3-D CalculiX solid solve (one mesh, one geometry); deflection
agreement is about 1.2%, while the stress comparison tolerance is coarse (20%).
It does not validate torsion, buckling, modal behavior, or other geometries.
STEP mapping is assumed to follow solid order plus volume checks; a correctly
sized solid in a wrong position is not independently detected here.

## Tests

```bash
cd adapters/vehicle_fea
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python crosscheck_solid.py
```

22 tests pass: analytic cantilever deflection/stress (1 and 2 elements,
horizontal and vertical beams), rigid-body rejection, end-to-end STEP fixture
pass with all seven checks, artifact hash, deterministic rebuild, malformed
request exit 2, invalid spec exit 0 with no artifact, no-component-beam failure
with artifact, 757 airliner load cases, wing-sweep sign, short spinner
exclusion, geometry selection independent of component ids and subsystem names,
nonstructural member exclusion on real packs, no-compression buckling pass, axial-compression buckling utilization/failure,
single-mass-spring modal frequency, local wing-span torsion, hitch-point
towing and axle-level pitch/roll transfer, per-node tire-geometry spring
stiffness, missing STEP fail-closed, path-traversal rejection, and the solid
CalculiX cross-check with deflection, reaction, stress and spring verification.

## Limits and honest notes

- **Not detailed FEA:** equivalent beam sections and lumped masses; no shell or
  solid elements, no local stress concentrations, joints, welds, cutouts,
  contact, preload, or load introduction details.
- **Equivalent sections:** wing, fuselage, nacelle, tube, and box stiffnesses
  use equivalent sections from measured STEP volume/OBB extents. The car body
  beam is an extent-derived equivalent, not a real body section. 1-3 m airliner
  displacements show the model is flexible and useful for screening, not for
  stiffness sign-off.
- **Omitted members:** thin body panels, secondary links, landing-gear struts,
  and parts inside the rubber-tired wheel attachment zone are not primary
  beams. Moving joint subtrees, solid rods, thin cans and composite panels are
  lumped mass. Selection is a transparent geometric/topological screening rule,
  not a full load-path optimization. Wheel supports use tire-geometry-derived
  vertical springs; suspension/landing-gear compliance is not a measured or
  validated model.
- **Loads:** only the listed static equivalent cases with body inertia plus
  axle/lateral load transfer and a hitch point load. No manoeuvre envelope,
  multibody dynamics, tire-contact model, drop/oleo-stroke simulation,
  aeroelasticity, thermal, fatigue, crash, contact, or nonlinear analysis.
- **Stress and buckling checks:** coarse factor 1.0 against nominal yield and
  Euler pinned-pinned buckling only; ignore transverse shear, stress
  concentrations, lateral-torsional/local buckling, and material factors of
  safety. They are not certification or design-allowable checks.
- **Modal results:** undamped linear modes of the reduced frame with a lumped
  diagonal mass matrix and grounded springs; no aerodynamic, damping, or
  certification use.
- **Connectors:** numerical links carry load but are excluded from stress and
  buckling; their peak stress and strain-energy share are reported, and their
  stiffness is an averaging choice. Connector-dominated stress results are a
  known screening limitation, not a validated local stress prediction.
- **Not a full-vehicle CAM or certification tool;** results have no
  airworthiness, road-legality, or certification value.
