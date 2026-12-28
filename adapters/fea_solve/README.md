# FEA adapter: Gmsh + CalculiX

`adapter.py` runs a real 3-D linear-elastic static finite-element solve for the `mounting_plate` family. It meshes the verified STEP file with Gmsh and solves it with CalculiX. It does not decide whether the design passes the loop limits.

## Command

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python adapters/fea_solve/adapter.py \
  --request <job_dir>/request.json --out <job_dir>
```

Inside `<job_dir>` the adapter reads `model.step` and `geometry-qa.json` and writes `fea-result.json` and `result.json`.

Binaries and libraries can be overridden with:

- `LOOP_GMSH_BIN` (default `/tmp/loop-tools/gate0-env/bin/gmsh`)
- `LOOP_CCX_BIN` (default `/tmp/loop-tools/gate0-env/bin/ccx`)
- `LOOP_FEA_LIB_DIR` (default `/tmp/loop-tools/gate0-env/lib`)

The adapter uses only local programs and files. It has no network calls.

## Inputs and fail-closed checks

- The request must be schema `loop.adapter-request.v1`, adapter `fea_solve`, with `design_spec`, `analysis_spec`, and `mesh_level` in `{coarse, fine}`.
- The design spec must satisfy the mounting-plate rules in `docs/CONTRACTS.md` and use `steel_1018_nominal`.
- Only `fixed_face = x_min` is supported in v1.
- `geometry-qa.json` must exist, use `loop.geometry-qa.v1`, have `passed = true`, no failed checks, no errors, and measured bounds that match the design spec.
- `model.step` must exist and have an ISO-10303-21 header.
- The mesh bounds must match `[0, L] x [0, W] x [0, T]` in mm within a small tolerance.
- A Gmsh failure, missing C3D10 elements, a CalculiX non-zero exit, missing `Job finished` message, missing displacement/stress/reaction output, or non-finite value makes the adapter write `result.json` with `status = failed` and exit 1.

## Units and material

- Public JSON values use SI: metres, newtons, pascals, seconds.
- Mesh and CalculiX deck use mm, N, MPa, and tonne/mm^3.
- `steel_1018_nominal`: E = 205,000 MPa, Poisson ratio = 0.29, density = 7.85e-9 tonne/mm^3, yield = 370 MPa. These are nominal screening values, not design allowables.

## Mesh

Gmsh reads the STEP through OpenCASCADE and writes MSH 2.2 with second-order elements. The adapter parses 10-node tetrahedra (Gmsh type 11) and converts the last two mid-side nodes to Abaqus/CalculiX C3D10 order. This swap was checked against Gmsh's own `.inp` writer. Gmsh high-order optimization is enabled (`Mesh.HighOrderOptimize = 2`). It repairs curved C3D10 tetrahedra that would otherwise invert near holes or fillets at some thickness and mesh-size combinations.

Global target size in mm:

- coarse: `clamp(0.75 * thickness, 4.0, 8.0)`
- fine: `clamp(0.78 * coarse, 3.0, 6.0)`

Examples: 120 x 80 x 6 mm plate -> 4.5 mm coarse / 3.51 mm fine. 300 x 200 x 12 mm plate -> 8.0 mm coarse / 6.0 mm fine. Gmsh minimum size is 45% of the target. The mesh is not locally refined at holes or fillets in v1.

## Supports and load

- **Fixed support:** every node on the short face at `x = min` is fixed in all three translations.
- **Load:** the total `analysis_spec.force_vector_n` is split equally across nodes on the short face at `x = max` inside a band of half-width `min(0.10 * W, 10 mm)` around mid-width. This is a distributed approximation of a centre point load and avoids element-face numbering.
- **Tip deflection:** the maximum displacement projection along the force direction at the loaded nodes, reported in metres. For the usual -Z load this is the largest downward displacement.
- **Stress:** maximum von Mises stress at CalculiX element integration points, reported in pascals. It includes clamp-edge stress concentration.
- **Reaction:** the summed reaction force from `*NODE PRINT, NSET=FIXED, TOTALS=YES` with `RF`. `reaction_balance_error_pct = | |R| - |F| | / |F| * 100`.

## Verification

Run the tests:

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest adapters/fea_solve/test_adapter.py -q
```

Result on 2026-12-27 after the mesh-robustness fix: **7 passed** in 22.20 s (G3 rerun; the earlier run was 8.55 s). The warnings are from ezdxf/parsy, not the adapter.

### Reference plate (120 x 80 x 6 mm, 4 x 8 mm holes, 4 mm fillets, 500 N)

| Level | Target (mm) | Nodes | C3D10 elements | Peak von Mises (MPa) | Tip deflection (mm) | Safety factor | Reaction (N) | Balance error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| coarse | 4.50 | 9,693 | 4,727 | 194.49 | 1.00643 | 1.902 | 500.0 | 0.0% |
| fine | 3.51 | 17,060 | 9,159 | 196.26 | 1.00774 | 1.885 | 500.0 | 0.0% |

Fine-vs-coarse change: **0.899% stress**, **0.13% deflection**. Both are inside the 5% mesh gate. Solver time was about 4 s coarse and 11 s fine in the G3 rerun on this sandbox.

### Beam-theory coupon (120 x 20 x 6 mm solid strip, 500 N)

The plain strip is meshed and solved with the same load and support model. Euler-Bernoulli tip deflection is `P L^3 / (3 E I)` with `I = W T^3 / 12` = 3.9024 mm. CalculiX gave **3.8583 mm** (coarse), a **1.13%** difference. This checks the deck, units, C3D10 ordering, support, and load path.

### Large plate sanity check (300 x 200 x 12 mm)

Coarse and fine solved in about 13 s and 21 s wall time. Both had reaction 500 N and convergence under 1% (0.5% stress, 0.1% deflection).

## Mesh robustness regression

CalculiX initially rejected two intermediate meshes with `nonpositive jacobian` in `e_c3d`: plate-06 at 8.0 mm and plate-09 at 17.0/17.5 mm. The adapter now sets `Mesh.HighOrderOptimize = 2`. After this change, plate-06 at 8.0 mm and plate-09 at 17.0 mm both solve coarse and fine, and pass constraints. Gate 3 and the full ten-plate Gate 5B loop were rerun with the fixed adapter. No thickness nudge for mesh repair was needed; thickness revisions in that run came only from engineering constraints.

## Limits

- Linear elastic, small-strain, static analysis only. No contact, plasticity, buckling, fatigue, dynamics, thermal load, or nonlinear geometry.
- The load is a band-distributed approximation, not a pressure on the exact end face or a true point force.
- Clamp-edge stress concentration is included in peak stress. The maximum depends on mesh near the fixed face; use mesh convergence before passing a design.
- Global mesh size only. Small holes, thin walls, or stress gradients may need local refinement in a later version.
- High-order optimization repairs the tested curved-tet inversions, but it is not a proof for every possible shape. A solver failure still fails closed and is reported as an adapter error.
- Reaction balance checks global force magnitude, not moment equilibrium.
- Raw `.frd`, `.dat`, and mesh files are deleted after parsing. Only `fea-result.json` is kept.
