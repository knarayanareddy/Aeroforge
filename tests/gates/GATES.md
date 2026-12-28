# Gate results

Generated: 2026-12-28T10:08:55Z  
Overall: G0-G5 = **PASS**; ten-plate E2E = **passed** (10/10).

## Commands

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --gates 1,2,3,4,5
# Ten-plate E2E, resumable batches:
python3 examples/ten_plate_e2e.py --plates plate-01,plate-02,plate-03,plate-04
python3 examples/ten_plate_e2e.py --plates plate-05,plate-06,plate-07
python3 examples/ten_plate_e2e.py --plates plate-08,plate-09,plate-10
/tmp/loop-tools/gate0-env/bin/python tests/gates/run_gates.py --report-only
```

## Gate summary

| Gate | Status | Key evidence |
| --- | --- | --- |
| G0 | passed | text-to-cad CAD 10/10, drawing 10/10, FEA 10/10; SolidCraft CAD 10/10, drawing 10/10, FEA 0/10 |
| G1 | passed | 10/10 geometry QA; tampered STEP rejected=True; invalid spec rejected=True; 48.862 s |
| G2 | passed_automated_only | 10/10 automated drawing checks; 29.252 s; human review pending |
| G3 | passed | coupon error 1.131%; plate-01 stress change 0.899%, deflection change 0.13%; plate-03 stress change 1.736%; pytest True |
| G4 | passed | 2 attempts, 6.0 mm -> 8.0 mm, finalized=True, 16.674 s |
| G5 | passed | exit 0, 12 hashes verified, overcut=0, CAM crate tests=True, human review pending / cut_authorized=false, 19.981 s |
| G5B | passed | 10/10 plates finalized; total 300.309 s |

## Ten-plate E2E details

| Plate | Result | Attempts | Initial T (mm) | Final T (mm) | Time (s) |
| --- | --- | ---: | ---: | ---: | ---: |
| plate-01-standard | PASS | 2 | 6.0 | 8.0 | 42.12 |
| plate-02-thin | PASS | 2 | 3.0 | 7.0 | 25.405 |
| plate-03-heavy | PASS | 1 | 10.0 | 10.0 | 16.589 |
| plate-04-compact | PASS | 2 | 5.0 | 7.0 | 23.414 |
| plate-05-long | PASS | 2 | 8.0 | 12.5 | 37.079 |
| plate-06-wide | PASS | 2 | 6.0 | 8.0 | 48.131 |
| plate-07-thick-small | PASS | 1 | 16.0 | 16.0 | 14.492 |
| plate-08-large | PASS | 1 | 12.0 | 12.0 | 34.446 |
| plate-09-narrow | PASS | 3 | 5.0 | 17.0 | 41.205 |
| plate-10-custom | PASS | 1 | 7.5 | 7.5 | 17.428 |

Attempts are full loop evaluations from each plate's initial Gate 0 thickness. A plate counts as passed only after `finalize_design` on a passing manifest. Per-attempt details, including any technical retry, are in `.runs/gates/e2e_ten/<plate>.json`. The FEA adapter applies Gmsh `Mesh.HighOrderOptimize = 2` for curved-tet robustness.

## Gate details and evidence

- **Gate 1 evidence:** `.runs/gates/g1/<plate>/` (`model.step`, `geometry-qa.json`, `gate1-record.json`); negatives in `.runs/gates/g1/negative/`.
- **Gate 2 evidence:** `.runs/gates/g2/<plate>/` (`drawing.svg/.dxf/.pdf/.json`, `gate2-record.json`). DXF dimensions and layers were read back with ezdxf; PDF text with pypdf; SVG with XML parser. **No human machinist review was done.**
- **Gate 3 evidence:** `.runs/gates/g3/` (coupon, plate-01, plate-03, coarse/fine results, pytest log). Coupon uses Euler-Bernoulli `P L^3 / (3 E I)`; plates check reaction balance and mesh change.
- **Gate 4 evidence:** `.runs/gates/g4/summary.json`, `final-design.json`, `stdout.log`, `stderr.log`, and MCP session files under `.runs/gates/g4/sessions/`.
- **Gate 5 evidence:** `.runs/gates/g5/full_pass/manifest.json`, `evaluate.stdout.log`, `cargo-test-loop-cam.log`.
- **Gate 5B evidence:** `.runs/gates/e2e_ten/summary.json` and per-plate cache `.runs/gates/e2e_ten/<plate>.json`.

## Limitations

- Gate 2 automated checks passed; no human machinist reviewed the drawings.
- Gate 0 SolidCraft CLI 0.75.0 has no FEA command; FEA evidence for all ten plates comes from text-to-cad/CalculiX.
- FEA is linear elastic static screening with a band-distributed end load; not a certified or nonlinear analysis.
- CAM is a 2.5D plate heightmap simulation; no holder, fixture, or machine-dynamics collision model.
