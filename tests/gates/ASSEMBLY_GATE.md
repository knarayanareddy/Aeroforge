# Assembly gate results (G6)

Generated: 2026-12-28T11:03:16Z  
Overall: **PASS** (5/5 packs, 4/4 negatives, MCP loop = passed).

## Commands

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py
/tmp/loop-tools/gate0-env/bin/python tests/gates/run_assembly_gates.py --report-only
```

## Vehicle packs (real CLI -> independent STEP re-import, integrity, drawing)

| Pack | Result | Types / inst. | Extents L x W x H (m) | Mass / budget (kg) | Vol rel err | Integrity mass rel err | CoG x,y,z (m) | Hierarchy roots/links/depth | Drawing | STEP MB | Time (s) |
| --- | --- | ---: | --- | --- | ---: | ---: | --- | --- | --- | ---: | ---: |
| `bicycle` | pass | 77 / 80 | 1.800 x 0.620 x 1.100 | 15.2 / 20.0 | 0.012% | 0.006% | 0.809, -0.004, 0.504 | 5/72/1 | 1:20, 4 views, 2113 paths | 2.21 | 16.664 |
| `car` | pass | 240 / 268 | 4.700 x 1.850 x 1.450 | 1702.5 / 2000.0 | 0.001% | 0.001% | 2.006, -0.013, 0.555 | 11/229/1 | 1:25, 4 views, 2106 paths | 4.17 | 16.027 |
| `truck` | pass | 304 / 437 | 8.500 x 2.500 x 3.400 | 10951.3 / 12000.0 | 0.000% | 0.000% | 3.569, 0.003, 1.227 | 14/290/1 | 1:50, 4 views, 2154 paths | 7.47 | 27.933 |
| `boeing_757_200` | pass | 184 / 979 | 47.320 x 38.050 x 13.560 | 88640.5 / 115680.0 | 0.000% | 0.000% | 19.540, -0.003, 5.044 | 8/176/1 | 1:250, 3 views, 1325 paths | 19.37 | 55.111 |
| `airbus_a380_800` | pass | 342 / 2319 | 72.720 x 79.750 x 24.090 | 321021.0 / 575000.0 | 0.000% | 0.000% | 26.354, -0.001, 9.051 | 8/334/1 | 1:500, 3 views, 2210 paths | 52.37 | 104.602 |

## Negative tests

| Test | Result | Evidence |
| --- | --- | --- |
| `A_envelope_scale_cheat` | pass | exit 2; status failed; failed checks ['bounds_within_envelope', 'scale_match']; error None |
| `B_missing_subsystem` | pass | exit 1; status None; failed checks None; error invalid_input |
| `C_duplicate_id` | pass | exit 1; status None; failed checks None; error invalid_input |
| `D_independent_check_rejects_mismatched_step` | pass | exit None; status None; failed checks ['scale_match', 'solid_count_match', 'volume_match']; error assembly_qa_failed |

## MCP assembly loop

- Result: **pass**
- Evaluations: 2; manifest statuses: ['failed', 'passed']
- Rail: too-short car envelope -> failed QA -> repaired envelope -> passed manifest.
- Error: none

## Criteria

- **G6.1**: Five to-scale vehicle packs (bicycle, car, truck, Boeing 757-200, Airbus A380-800) build through the real CLI; all four stages pass; the eight required artifacts exist and every hash verifies.
- **G6.2**: Independent STEP re-import QA passes all 9 checks; extents match envelope within [0.98, 1.002]; total volume within 0.5%; BOM mass within budget; BOM/meta hierarchy (parent, roots, parent_links, max_depth) and subsystem arithmetic agree with the spec and manifest.
- **G6.3**: A valid spec with a too-short envelope fails QA (exit 2), blocks integrity/draw, and leaves both null; missing-subsystem and duplicate-id specs fail closed (exit 1, no manifest); independent check rejects a STEP/spec mismatch.
- **G6.4**: Independent assembly_integrity maps every solid in order, checks five integrity checks (all true), measured/BOM mass within 0.5%, CoG inside envelope, finite symmetric positive inertia, exactly one root per subsystem and exact hierarchy counts; manifest metrics agree with the artifact.
- **G6.5**: assembly_draw emits SVG, PDF, and JSON from real STEP hidden-line TOP/SIDE/FRONT views; drawing schema, title block, BOM summary, extents, instance/subsystem totals, NOT FOR MANUFACTURE warning, and file sizes pass; manifest drawing agrees with the artifact.
- **G6.6**: A real MCP client sends a too-short car, receives a failed manifest, repairs the envelope, and receives a passing four-stage manifest in two real evaluations.

## Limits and honest notes

- The five packs are preliminary concept geometry, not OEM drawings, certified stress models, or manufacturing releases.
- assembly_draw produces concept general-arrangement sheets from real STEP hidden-line views; they have no dimensions, GD&T, sections, tolerance stack-up, or human checker approval.
- assembly_integrity checks mapped solid mass, centre of mass, inertia, and hierarchy only; it does not check part-to-part interference, clearance, or contacts, and concept packs can contain overlapping solids.
- No full-vehicle FEA or full-vehicle CAM planning is part of Gate G6. G7 qualifies one plate bracket per pack under the generic plate load case only.
- Fasteners, wiring, hydraulic routing, brackets, and other small hardware are represented coarsely or not individually modelled.
- Mass from STEP is measured solid volume x mapped nominal material density; the analytic BOM mass is the screening roll-up. STEP carries geometry, not material assignments.
- Hierarchy is one optional parent link per component, one level deep in the benchmark packs; there are no assembly mates, joints, or kinematic constraints.
- Airliner geometry and masses have no airworthiness, certification, or OEM-data value; car and truck packs are not road-legal designs.
- A wheel needs at least three spokes to make one connected solid; the schema enforces spoke_count in [3, 60].
