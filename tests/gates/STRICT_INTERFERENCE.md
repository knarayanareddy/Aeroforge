# Strict interference gate results

Generated: 2026-12-31T14:29:24Z  
Overall: **PASS** (5/5 packs passed).  
Mode: `strict` (adapter env `LOOP_INTERFERENCE_STRICT=1`; `summary.full_exact_scan` must be true).

Note: The bicycle, car, and truck records are from the 2026-12-30T20:25:18Z full run (their specs did not change). The airbus_a380_800 record is from the strict run at 2026-12-31T14:20Z against the final geometry. The boeing_757_200 record is from the strict rerun at 2026-12-31T14:29Z after the wing-tip/winglet clearance fix.

This harness runs the real `assembly_build` adapter and then the independent `assembly_interference` adapter for each pack. It does not waive overlaps and does not change the overlap threshold. It is a separate recorded run from G6, which asserts default fast mode.

## Command

```bash
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python tests/gates/run_strict_interference.py
```

## Packs

| Pack | Result | Pairs | Overlap m^3 | Touching | Solids | OBB cand. | Distance-checked | Exact boolean | Time (s) | Errors |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `bicycle` | pass | 0 | 0.0 | 5 | 115 | 23 | 23 | 5 | 48.065 | none |
| `car` | pass | 0 | 0.0 | 18 | 361 | 45 | 45 | 18 | 32.643 | none |
| `truck` | pass | 0 | 0.0 | 22 | 553 | 80 | 80 | 22 | 36.229 | none |
| `boeing_757_200` | pass | 0 | 0.0 | 156 | 1376 | 1426 | 1426 | 156 | 379.075 | none |
| `airbus_a380_800` | pass | 0 | 0.0 | 329 | 3001 | 3226 | 3226 | 330 | 1120.459 | none |

## Limits

- Strict mode removes the tessellated-prefilter approximation for every OBB candidate. It still uses the same compound-order mapping assumption as `assembly_integrity`.
- Each pack runs in a subprocess, but the worker loads `assembly_build` and `assembly_interference` as separate modules in that one process; the normal CLI runs them as separate adapter processes.
- Touching contacts are zero-volume contacts reported separately; they do not fail the check.
- A pass is not a full pairwise clearance or contact-stress acceptance claim, and it is not a certification, airworthiness, road-legality, or manufacturing release.
- Strict mode is slow on large packs; see the per-pack times above.
