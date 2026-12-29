# vehicle_fea adapter

Reduced-order whole-vehicle global structural screening with a real 3-D
Euler-Bernoulli frame finite-element solve. It reads an `AssemblySpec` and
writes `vehicle-fea.json` (`loop.vehicle-fea.v1`).

> **Scope:** this is coarse global screening from a reduced stick/frame model.
> It is not detailed shell/solid FEA, not a certification model, and not a
> design-allowable analysis. See the limits below.

## Input and output

Request: `request.input.assembly_spec` (a `loop.assembly-spec.v1` object; the
self-contained `spec_contract.py` copy validates it and accepts the optional
phase-3 `joints` array). The adapter does not need STEP, does not import the
builder, and never reads builder metadata or the BOM. No network.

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
    "stress_screen": true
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
      "reaction_balance_error_pct": 0.0,
      "reaction_force_sum_n": [0.0, 0.0, 0.0],
      "applied_force_sum_n": [0.0, 0.0, 0.0],
      "solver": {"method": "...", "dof_count": 0, "free_dof_count": 0, "residual_relative": 0.0}
    }
  ],
  "summary": {
    "assembly_id": "...",
    "vehicle_class": "...",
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
envelope or missing NumPy exits 2 with `malformed_request` or
`engine_unavailable`. JSON is deterministic, sorted, finite-only, and written
atomically.

## Method

### Frame element and solver

- Two-node 3-D Euler-Bernoulli frame element, 6 DOF per node
  (`ux, uy, uz, rx, ry, rz`): axial, torsion, and bending in two local planes
  (12x12 local stiffness; 3-D direction-cosine transformation; assembled into
  a dense global stiffness matrix).
- A dense direct solve (`numpy.linalg.solve`) with constrained DOFs eliminated
  and prescribed values moved to the right-hand side. Reaction forces are
  recovered from `K u - F`. Residual relative is
  `||K u - F||_free / ||rhs||` and must be <= 1e-6.
- Section properties: `A`, `Iy`, `Iz`, `J`, extreme-fibre distances `cy`, `cz`,
  torsion radius `rt`, `E`, `G`, and nominal yield. `G = E / (2(1 + nu))`.
  Material values come from the pack's material ids and `spec_contract.py`.
- Stress recovery per element: axial force, end moments and torque from local
  end forces. Normal stress = `|N|/A + |My|*cz/Iy + |Mz|*cy/Iz` (conservative
  extreme-fibre sum). Torsional shear = `|T|*rt/J`. Combined stress uses
  `sigma_vm = sqrt(sigma^2 + 3*tau^2)`. Transverse shear is ignored.
- The same closed-form element is validated against the analytic cantilever
  beam for tip deflection and bending stress, and for horizontal and vertical
  beam orientations, including a two-element cantilever.

### Node, beam and mass selection

The reduction is deterministic and documented in `summary.node_selection`:

1. **Mandatory primary members:** all airframe `wing`, `fuselage` and `nacelle`
   instances in the wing, fuselage and propulsion subsystems respectively
   (wings split into 4 segments, fuselage into 2, nacelle into 1). Engine
   accessories such as spinners, pylons, reversers, fairings and exhausts are
   not primary beams; their mass is lumped and connected to the frame.
   `wing` uses a thin-walled equivalent box section from chord, thickness
   ratio and shell area derived from the analytic wing volume. `fuselage` and
   `nacelle` use thin-walled equivalent elliptical tube sections from mean
   dimensions, wall thickness, analytic shell area, and a closed-cell torsion
   constant. A `wing` beam also records root..tip stations for lift loading.
2. **Wheel supports:** one support node per wheel instance at its centre. Close
   centres (within 0.05 m) merge. Every pure wheel node attaches to a strong
   nearby structural node (minimum `distance / area^0.25`).
3. **Line members:** top `length * sqrt(area)` tube/rod instances in selected
   structural subsystems, with length >= 0.15 m. Caps: bicycle 10, car 30,
   truck 30, airliner 24. Fastener-like ids (`bolt`, `screw`, `stud`, `nut`,
   `washer`, `rivet`, `clip`), suspension/steering links and springs/shocks,
   thin wing/empennage spars, and landing-gear members are excluded. Line
   sections are exact rods (solid circle) or tubes (hollow circle).
4. **Box members:** top unit-mass ductile boxes in structural subsystems (first
   instance of each type; cap 10). Glass, foam, rubber, trim-like ids, and thin
   panels with a cross-section dimension below 0.08 m are excluded. A closed
   deep sill-like member is allowed. Boxes use solid rectangular sections
   aligned to the local beam axes.
5. **Car equivalent unibody:** the car pack has no ladder frame and relies on
   thin sheet body panels that are very poor beam elements. For the car class
   only, a documented equivalent closed-box unibody beam is added from the
   envelope: width `0.8*W`, height `0.3*H`, 12 mm aluminum 6061 wall,
   `z = 0.38*H`, five stations along X including the axle stations. It is not
   a pack component; its mass is not added (component masses already sum to
   the BOM), and it is included in stress screening.
6. **Connectors:** all nodes are joined into one connected graph by rigid-link
   connector beams. Pure wheel nodes first attach to the best strong node.
   Remaining disconnected parts attach by minimum
   `distance / (area_i + area_j)^0.25`. Connector sections are the average of
   incident component sections with E/G taken from the stiffer side. Connectors
   carry load but are **excluded from stress screening** because they are
   numerical links, not pack parts.
7. **Mass lumping:** every expanded component instance's analytic mass is
   assigned once, preserving total BOM mass exactly:
   - wheel mass -> its support node;
   - selected beam component mass -> split equally over that component's beam
     nodes;
   - all other components -> nearest strong node by `distance / area^0.25`.
   The lumped total is checked against the BOM mass within 1e-6 relative.

The node cap is 200. Actual node counts are 14 (bicycle), 37 (car), 26
(truck), 73 (757-200), 108 (A380-800).

## Boundary conditions and load cases

All wheel support nodes are restrained: `UX = UY = UZ = 0` and `RX = 0`
(rotation about global X, an anti-roll restraint). This avoids rigid-body
mechanisms and gives a statically indeterminate conservative wheel/ground
idealization. No suspension compliance, tyre stiffness, or landing-gear
flexibility is modelled; wheels attach to strong primary nodes.

All loads use `g = 9.80665 m/s^2` and the pack's lumped mass. Payload/cabin
mass is already inside the pack total; no extra payload factor is added.

**Bicycle, car, truck:**

| Case | Load |
| --- | --- |
| `vertical_1g` | 1g downward (-Z) gravity on all nodes |
| `vertical_2g` | 2g downward gravity |
| `lateral_1g` | 1g downward gravity + 1g lateral (+Y) inertial load |
| `one_wheel_bump` | 1g gravity + prescribed `UZ = +0.02 m` (road) or `+0.01 m` (bicycle) at the front-left support node |

**Airliner:**

| Case | Load |
| --- | --- |
| `ground_1g` | 1g downward gravity on all nodes |
| `ground_2g` | 2g downward gravity |
| `lateral_1g` | 1g downward gravity + 1g lateral (+Y) inertial load |
| `wing_lift_1g` | 1g downward gravity + total-weight lift distributed to non-root wing stations weighted by local chord; lift is offset by `0.25 * local_chord` to apply torsion about global Y |

The wing-lift case is an equivalent load, not an aeroelastic or certified
flight-envelope calculation.

## Checks and pass criteria

`passed` is true only when all five checks are true and `errors` is empty:

- `model_valid`: nodes in `[1, 200]`; at least one component beam; at least two
  wheel support nodes; connected frame; finite positive section properties;
  lumped mass matches BOM mass within 1e-6 relative.
- `solved_all_cases`: every load case has a finite solution with linear-solve
  residual <= 1e-6.
- `reaction_balance`: every load case has
  `100 * ||sum(reaction forces) + sum(applied forces)|| / sum(||applied nodal forces||) <= 2%`.
- `finite_results`: all displacements, stresses, reactions and solver residuals
  are finite.
- `stress_screen`: for every case, the minimum over component beams of
  `nominal material yield / combined von Mises stress` is >= 1.0.
  The factor 1.0 and nominal yields are **coarse screening only**; they are not
  design allowables. Connector beams are excluded from this stress check.
  Failure adds a descriptive error, so the artifact fails closed.

## Real pack results (2026-12-28)

Measured with the pinned environment; command line adapter runs. All five
packs pass all five checks. Times include Python/NumPy startup.

| Pack | Nodes | Beams / connectors | Supports | Mass (kg) | 1g max disp (m) | 2g max stress (MPa) | Worst SF (all cases) | Worst stress element | Time (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| bicycle | 14 | 15 / 5 | 2 | 15.25 | 0.00416 | 19.63 | 8.06 | `frame.chain_stay_left` | 0.15 |
| car | 37 | 36 / 16 | 4 | 1,702.55 | 0.0166 | 41.75 | 1.34 | `equivalent:unibody:seg1` | 0.20 |
| truck | 26 | 25 / 15 | 6 | 10,951.28 | 0.0355 | 74.55 | 1.36 | `wheels.front_axle` | 0.31 |
| Boeing 757-200 | 73 | 72 / 24 | 6 | 88,640.51 | 1.039 | 330.13 | 1.82 | `fuselage.belly_fairing` | 0.49 |
| Airbus A380-800 | 108 | 107 / 45 | 22 | 321,021.01 | 1.019 | 109.58 | 2.25 | `wing.l:seg0` | 0.44 |

Per-case details for the 757-200: `ground_1g` 165.1 MPa, disp 1.039 m;
`ground_2g` 330.1 MPa, disp 2.077 m; `lateral_1g` 204.1 MPa, disp 1.167 m;
`wing_lift_1g` 281.2 MPa, disp 2.175 m. For the A380-800: `ground_1g`
54.8 MPa, disp 1.019 m; `ground_2g` 109.6 MPa, disp 2.039 m; `lateral_1g`
153.4 MPa, disp 1.139 m; `wing_lift_1g` 122.2 MPa, disp 1.790 m. Reaction
balance error is <= 5.3e-7% on every case. The 1-2 m airliner displacements are
large and reflect the coarse thin-wing equivalent section; treat them as a
relative screening indication, not a validated wing-stiffness prediction.

## Tests

```bash
cd adapters/vehicle_fea
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_adapter.py -q
```

8 tests pass: cantilever deflection/stress against analytic values (1 and 2
elements, horizontal and vertical beams), singular rigid-body rejection,
end-to-end fixture pass with all checks and artifact hash, deterministic
rebuild, malformed request exit 2, invalid spec exit 0 with no artifact,
no-component-beam model fails closed with artifact, and the checked-in
Boeing 757 pack exercises the airliner load cases, node cap and wing-lift
description.

## Limits and honest notes

- **Not detailed FEA:** equivalent beam sections and lumped masses; no shell or
  solid elements, no local stress concentrations, joints, welds, cutouts,
  contact, preload, or load introduction details.
- **Coarse section assumptions:** wing, fuselage and nacelle stiffness use
  equivalent thin-walled sections derived from pack dimensions and analytic
  shell volumes. The car unibody beam is an envelope-derived equivalent, not
  a real body section. 1-2 m airliner tip displacements show the model is
  flexible and useful for screening, not for stiffness sign-off.
- **Omitted members:** thin body panels, suspension/steering links, landing
  gear struts, wing/empennage spars, fasteners, and trim are not beams. Wheel
  supports are effectively rigid; suspension and landing-gear compliance are
  not modelled.
- **Loads:** only the listed static cases. No braking-specific longitudinal
  case, manoeuvre envelope, gusts, aeroelasticity, thermal, modal, buckling,
  fatigue, crash, or nonlinear analysis. The 1g lateral case is an extreme
  inertial idealization.
- **Stress check:** coarse factor 1.0 against nominal yield; ignores
  transverse shear, stress concentrations, stability, and material factors of
  safety. It is not a certification or design-allowable check.
- **Connectors:** numerical rigid links carry load but are excluded from
  reported stress; their stiffness is an averaging choice.
- **Not a full-vehicle CAM or certification tool;** results have no
  airworthiness, road-legality, or certification value.
