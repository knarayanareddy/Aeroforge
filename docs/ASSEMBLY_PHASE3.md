# Assembly phase 3 addendum

Status date: 2026-12-30. This addendum extends
[`ASSEMBLY_PHASE2.md`](ASSEMBLY_PHASE2.md) and does not replace the base
contract in [`ASSEMBLY_CONTRACTS.md`](ASSEMBLY_CONTRACTS.md).

## Pipeline and manifest

`evaluate-assembly` now runs seven real stages in this order:

1. `assembly_build`
2. `assembly_check`
3. `assembly_integrity`
4. `assembly_interference`
5. `assembly_kinematics`
6. `vehicle_fea`
7. `assembly_draw`

The manifest schema is `loop.assembly-manifest.v2`. It adds the records
`interference`, `kinematics`, and `vehicle_fea`, and adds these metrics:
`explicit_joints`, `moving_joints`, `mobility`, `interference_pairs`,
`total_overlap_volume_m3`, `interference_full_exact_scan`,
`vehicle_fea_min_safety_factor`, and `vehicle_fea_max_displacement_m`.

A passing run declares 11 artifacts: the previous eight plus
`assembly-interference.json`, `assembly-kinematics.json`, and
`vehicle-fea.json`. Failed-stage artifacts are still hashed and listed so the
evidence is auditable.

The overall manifest passes only when every stage passes. A positive solid
overlap fails `assembly_interference` and therefore fails the manifest.
`assembly_draw` still runs after a failed interference stage when QA passed, so
the drawing evidence is available.

## Interference, clearance, and contacts

`adapters/assembly_interference` re-imports `assembly.step` and maps solids in
compound order. It uses AABB/OBB and tessellated triangle prefilters, then
exact OCC boolean common volume for flagged pairs and exact containment checks
for unflagged OBB candidates. Touching pairs use exact minimum distance.

The default fast mode records `summary.full_exact_scan: false`. It does not
compute full pairwise clearance and can miss a shallow overlap below the mesh
tessellation tolerance. Set `LOOP_INTERFERENCE_STRICT=1` to run the exact OCC
minimum distance on every unflagged OBB candidate. A zero-interference claim
needs strict or equivalent fully exact evidence.

Measured on the current packs: all five pass default fast mode with zero
interference pairs and zero overlap volume; touching contacts are reported
separately. The gate rejects any positive overlap and does not waive or hide
it. Strict mode also passed on all five final packs. See
`tests/gates/ASSEMBLY_GATE.md` for the fresh counts, contacts, and timings.

## Joints and kinematics

`joints` is an optional top-level array in the assembly spec. Each joint has
`id`, `type` (`fixed`, `revolute`, `prismatic`, `spherical`, `cylindrical`),
`component_id`, optional `component_index`, optional `parent_id`/`parent_index`,
optional `axis`, and optional `lower_limit`/`upper_limit` as allowed by type.

Implicit hierarchy links are fixed. An explicit joint replaces the link for
one exact child instance. Roots link to ground. A moving joint on a root needs
`parent_id`. The resolved instance tree must be connected and acyclic.

`adapters/assembly_kinematics` is a separate-process topology and
range-of-motion screen. It samples five positions for each moving joint,
transforms descendant instances, and re-imports the STEP solids to check travel
collisions and clearance against non-descendant parts. VTK triangle contact plus
explicit nested-AABB containment precede exact OCC boolean common volume on
suspected overlaps; clearance inside the 0.02 m horizon is a deterministic
estimate from the eight closest tessellated candidates with exact OCC distance.
It is 5-sample travel screening, not dynamics, contact stress, continuous
swept-volume proof, or occupant-clearance analysis. Cylindrical translation and
spherical axes are not sampled.

All five packs now have multi-level hierarchy (reported `max_depth` 6 to 8) and explicit
revolute/prismatic joints for wheels, steering, doors, pedals, control
surfaces, landing gear, engine fans, and related mechanisms. Exact counts are
in each manifest and in the pack source notes.

## Whole-vehicle FEA

`adapters/vehicle_fea` builds a reduced-order 3-D Euler-Bernoulli frame model
from re-imported STEP solids plus the assembly spec and solves class-appropriate
static load cases per pack (road: vertical, bump, cornering, braking/traction,
towing at the rear hitch node; airliner: ground, hard landing with firmer gear
springs and spin-up, lateral, braking, wing lift, gust). Members and sections
come from measured solid geometry and connectivity; moving-mechanism parts and
non-frame solids are excluded by topology/dimension/material rules, not by part
names. Per-node support springs come from wheel/tire geometry and material.
The adapter checks reaction balance, residuals, finite results, nominal-yield
stress, Euler buckling (no-compression cases pass with utilization 0), and
lumped-mass modal frequencies, and reports connector load/stress share. A
separate cross-check script compares a small beam frame against a full 3-D
CalculiX solid solve.

This is **coarse global screening only**. It uses equivalent beam sections and
lumped masses. It omits detailed panels, spars, fasteners, local stress
concentrations, contact, fatigue, crash, thermal, and aerodynamic behavior, and
its spring/load cases are static screening idealizations, not multibody
dynamics or tire-contact models. The reported 1-2 m airliner displacements
reflect the coarse thin-wing equivalent sections and are not a validated
stiffness prediction. The result is not a certification or design-allowable
analysis.

## Drawing annotations and approval

`adapters/assembly_draw` still emits a concept GA sheet marked
`CONCEPT - NOT FOR MANUFACTURE`. It now adds:

- three measured STEP reference dimensions (overall L/W/H in mm) with dimension
  lines on the sheet, re-measured by a separate fresh Python subprocess that
  re-imports the STEP and fails closed on mismatch or hash change;
- a real centre-plane section view generated from STEP/plane intersection;
- boxed datum feature symbols and structured reference-only feature-control
  frames;
- a deterministic reference tolerance stack-up using an assumed 0.5 mm per
  hierarchy link and a 0.5% envelope limit;
- a checker approval block that always says `PENDING`.

The GD&T-style frames are not ASME Y14.5 or ISO 1101 compliant, and there is
one section plane per sheet. The tolerance stack is not a production tolerance
analysis. No human checker reviewed the sheets, and `drawing_spec` cannot mark
approval.

## Pack updates

The road and airliner generators now add multi-level parent chains,
representative fastener families (bolts, nuts, washers, rivets, lockbolts,
hinge pins, clamps), detail parts (hub bearings, seals, gaskets, wiring and
hydraulic branches, pumps), and explicit joints. Fastener schedules are
written next to the generators and tested against the real builder metadata/BOM
and solid counts. Fasteners are representative, not a complete OEM fastener
schedule. The deterministic generator self-checks validate joints, fastener
counts, volume, mass budget, envelope, and hierarchy. A reusable
`vehicle_planner.py` builds a valid starter spec from class, envelope, and
subsystem list; all four classes pass the real seven-stage engine in tests.

## Environment lock and packaging

`scripts/environment.lock.txt` pins 340 package URLs. `setup_toolchain.sh`
pins micromamba 2.10.0 by URL and SHA-256 and installs from the lock file.
A fresh environment built this way imported CadQuery 2.8.0, ezdxf 1.4.2,
ReportLab 5.2.0, pypdf, NumPy, pytest, Gmsh 4.15.2, and CalculiX 2.24.

The GitHub Actions `ci` run `52833780416` for commit `dd9697b` completed all
jobs successfully: Rust workspace tests, pinned quick verification, full
G6/G7, and the Docker image build with non-root runtime smoke, adapter, and
planner tests. The earlier run `52828665763` had exposed that
`gate0/examples.json`, which the `cad_build` and `cad_check` tests read, was
excluded from the Docker build context; commit `26d9837` fixed `.dockerignore`
and `Dockerfile`. The authoring host has no Docker engine. This documentation
follow-up commit is checked by the next Actions run.

## CAM human review

CAM outputs now include a `review` object:

```json
{
  "human_review_required": true,
  "human_review_status": "pending",
  "cut_authorized": false
}
```

Gate 5 requires these fields and still requires stock-removal and collision
checks. A passing simulation does not authorize cutting metal. No human
machinist reviewed the output. See [`CAM_HUMAN_REVIEW.md`](CAM_HUMAN_REVIEW.md).

## Known limits after phase 3

- The five benchmark packs pass default and strict `assembly_interference`
  with zero interference pairs, zero overlap volume, and zero missing required
  mates. Touching contacts are reported and classified as intended or flagged
  unexpected warnings; direct hierarchy pairing uses index modulo parent count.
  Strict mode (`LOOP_INTERFERENCE_STRICT=1`) passed on all five packs with
  `full_exact_scan=true`; see `tests/gates/STRICT_INTERFERENCE.md`. Clearance
  came from moving, resizing, or segmenting parts; some concept families moved
  by up to about 0.45 m. Default mode is not a full pairwise clearance proof.
- Motion screening checks five samples per moving joint for STEP collisions and
  estimates clearance from the eight closest tessellated candidates inside a
  0.02 m horizon. Joint origins are child solid centres, not modelled hinge
  lines, and the estimate is not a global-minimum proof.
- Whole-vehicle FEA is STEP-derived reduced-order frame screening with class
  load cases, spring compliance, Euler buckling and lumped-mass modal results.
  The solid cross-check covers one rectangular cantilever; connector links are
  not fully stress-screened. It is not detailed, fatigue, crash, thermal,
  aerodynamic, or certification analysis.
- No full-vehicle CAM plan or post-processor exists. CAM remains 2.5D plate
  planning with simulation checks.
- No OEM-level detail, complete fastener schedule, certification, road
  legality, or airworthiness evidence exists.
- No human checker or machinist approval exists. The automation cannot give
  that approval.
- Docker remains unverified on the authoring host (no engine). GitHub Actions
  run `52833780416` built the image and passed the non-root runtime smoke,
  adapter, and planner tests; see `README.md` and the Actions history.
