# Assembly gate results (G6)

Generated: 2026-12-31T14:59:03Z  
Overall: **PASS** (5/5 packs, 5/5 negatives, MCP loop = passed).

## Commands

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py
/tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py --report-only
```

## Vehicle packs (real CLI; all seven stages including interference must pass)

| Pack | Result | Types / inst. | Extents L x W x H (m) | Mass / budget (kg) | Vol rel err | Integrity mass rel err | CoG x,y,z (m) | Hierarchy roots/links/depth | Joints/mobility | Interference pairs / overlap m^3 | Drawing | STEP MB | Time (s) |
| --- | --- | ---: | --- | --- | ---: | ---: | --- | --- | --- | --- | --- | ---: | ---: |
| `bicycle` | accepted (all seven stages passed) | 97 / 115 | 1.800 x 0.620 x 1.100 | 14.5 / 20.0 | 0.012% | 0.006% | 0.834, -0.005, 0.503 | 6/91/8 | 9/9 | 0 / 0.000000 | 1:25, 5 views, 3088 paths, checker=pending | 2.53 | 63.821 |
| `car` | accepted (all seven stages passed) | 312 / 361 | 4.700 x 1.850 x 1.450 | 1588.5 / 2000.0 | 0.001% | 0.001% | 1.982, -0.006, 0.556 | 11/301/6 | 17/17 | 0 / 0.000000 | 1:50, 5 views, 2986 paths, checker=pending | 4.90 | 51.62 |
| `truck` | accepted (all seven stages passed) | 377 / 553 | 8.500 x 2.500 x 3.400 | 10422.5 / 12000.0 | 0.000% | 0.000% | 3.566, 0.009, 1.220 | 14/363/7 | 17/17 | 0 / 0.000000 | 1:100, 5 views, 2994 paths, checker=pending | 8.53 | 90.727 |
| `boeing_757_200` | accepted (all seven stages passed) | 306 / 1376 | 47.320 x 38.050 x 13.560 | 89852.3 / 115680.0 | 0.000% | 0.000% | 21.449, -0.003, 4.902 | 8/298/8 | 31/31 | 0 / 0.000000 | 1:500, 4 views, 4646 paths, checker=pending | 25.07 | 482.577 |
| `airbus_a380_800` | accepted (all seven stages passed) | 508 / 3001 | 72.720 x 79.750 x 24.090 | 372693.9 / 575000.0 | 0.000% | 0.000% | 33.928, -0.001, 8.781 | 8/500/11 | 51/51 | 0 / 0.000000 | 1:1000, 4 views, 8245 paths, checker=pending | 63.17 | 939.348 |

## Negative tests

| Test | Result | Evidence |
| --- | --- | --- |
| `A_envelope_scale_cheat` | pass | exit 2; status failed; failed checks ['bounds_within_envelope', 'scale_match']; error None |
| `B_missing_subsystem` | pass | exit 1; status None; failed checks None; error invalid_input |
| `C_duplicate_id` | pass | exit 1; status None; failed checks None; error invalid_input |
| `D_independent_check_rejects_mismatched_step` | pass | exit None; status None; failed checks ['scale_match', 'solid_count_match', 'volume_match']; error assembly_qa_failed |
| `E_overlap_fails_closed` | pass | exit 2; status failed; failed checks ['no_interference']; error None |

## MCP assembly loop

- Result: **pass**
- Evaluations: 3; manifest statuses: ['failed', 'failed', 'passed']
- Fixture: `.runs/gates/g6/fixture_collision_free_car.json` (collision-free car-class fixture).
- Rail: too-short fixture envelope -> failed QA -> repaired envelope -> passing seven-stage manifest.
- Error: none

## Criteria

- **G6.1**: Five to-scale vehicle packs (bicycle, car, truck, Boeing 757-200, Airbus A380-800) build through the real CLI. All seven stages pass, including assembly_interference with zero interference pairs, zero overlap volume, zero missing required mates, and classified contacts; every manifest is passed with no violations; all 11 artifacts exist and every hash verifies. This gate asserts default interference mode (full_exact_scan=false) and does not claim full pairwise clearance or human approval; strict-mode evidence is recorded separately by tests/gates/run_strict_interference.py.
- **G6.2**: Independent STEP re-import QA passes all 9 checks; extents match envelope within [0.98, 1.002]; total volume within 0.5%; BOM mass within budget; BOM/meta hierarchy (parent, roots, parent_links, max_depth) and subsystem arithmetic agree with the spec and manifest.
- **G6.3**: A valid spec with a too-short envelope fails QA (exit 2), blocks integrity/interference/kinematics/vehicle_fea/draw and leaves their records null; missing-subsystem and duplicate-id specs fail closed (exit 1, no manifest); independent check rejects a STEP/spec mismatch; a deliberately overlapping bicycle variant fails closed at assembly_interference with positive pairs and overlap volume, and the manifest is failed with an interference violation.
- **G6.4**: Independent assembly_integrity maps every solid in order, checks five integrity checks (all true), measured/BOM mass within 0.5%, CoG inside envelope, finite symmetric positive inertia, exactly one root per subsystem and exact hierarchy counts; manifest metrics agree with the artifact. Spec hierarchy depth is at least three.
- **G6.5**: assembly_draw emits SVG, PDF, and JSON from real STEP hidden-line TOP/SIDE/FRONT views plus a real centre-plane section view; drawing schema, title block, BOM summary, extents, instance/subsystem totals, three reference-only overall dimensions matching step extents and independently re-measured in a fresh subprocess (SHA and solid-count checks), reference-only datum/GD&T frames, deterministic reference tolerance stack-up, checker approval PENDING, NOT FOR MANUFACTURE warning, and file sizes pass; manifest drawing agrees with the artifact.
- **G6.6**: assembly_kinematics passes topology and ROM checks for all explicit joints, matches independently computed instance count, joint counts, mobility, and hierarchy depth, and reports STEP motion geometry checked, zero collision pairs, and a finite non-negative clearance estimate.
- **G6.7**: vehicle_fea passes model_valid, solved_all_cases, reaction_balance, finite_results, stress_screen, buckling_screen, and modal_results from STEP-derived members; summary masses agree with BOM within 0.5%; manifest metrics match worst load-case safety factor and maximum displacement. This is coarse frame screening, not certification FEA.
- **G6.8**: A real MCP client opens a bounded assembly session, sends the collision-free fixture with a too-short envelope, receives a failed manifest, repairs the envelope, receives a passing seven-stage manifest, repeats the repaired spec for a cache hit without spending an attempt, and finalizes the verified manifest.

## Limits and honest notes

- The five packs are preliminary concept geometry, not OEM drawings, certified stress models, or manufacturing releases.
- All five packs now pass assembly_interference in the default mode with zero interference pairs and zero overlap volume (touching contacts are reported separately). G6 asserts default fast mode (full_exact_scan=false) and proves that a deliberately overlapping pack variant still FAILS CLOSED at assembly_interference. Default mode does not compute full pairwise clearance; strict mode (LOOP_INTERFERENCE_STRICT=1) adds exact distance for every unflagged OBB candidate and is recorded separately by tests/gates/run_strict_interference.py (see STRICT_INTERFERENCE.md).
- assembly_integrity checks mapped solid mass, centre of mass, inertia, and hierarchy only; assembly_interference separately reports exact-common-volume overlaps for flagged pairs and touching contacts, while default fast mode does not compute full pairwise clearance or prove every shallow unflagged overlap.
- assembly_draw produces concept general-arrangement sheets from real STEP hidden-line views. It adds reference-only overall dimensions, reference-only datum/GD&T-style callouts, and a deterministic reference tolerance stack-up (assumed 0.5 mm per hierarchy link); these are not ASME/ISO-compliant manufacturing annotations. Checker approval is always PENDING and no human checker reviewed the sheets.
- assembly_kinematics checks joint topology, mobility, range-of-motion sampling, and travel collision/clearance on re-imported STEP solids; it is not dynamics, contact-stress, or occupant-clearance analysis. Hierarchy depth is multi-level in the packs.
- vehicle_fea is a coarse reduced-order 3-D Euler-Bernoulli frame screening model derived from STEP geometry and the spec, with class-appropriate static load cases, Euler buckling and modal screening. It is not detailed shell/solid FEA, not a certification model, and not a design-allowable analysis. No full-vehicle CAM planning is part of Gate G6; G7 qualifies one plate bracket per pack under the generic plate load case only.
- Fastener families, wiring, hydraulic routing, brackets, and other small hardware are representative or coarse; fasteners are not a complete OEM fastener schedule.
- Mass from STEP is measured solid volume x mapped nominal material density; the analytic BOM mass is the screening roll-up. STEP carries geometry, not material assignments.
- Airliner geometry and masses have no airworthiness, certification, or OEM-data value; car and truck packs are not road-legal designs.
- A wheel needs at least three spokes to make one connected solid; the schema enforces spoke_count in [3, 60].
