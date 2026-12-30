# Strict interference gate results

Generated: 2026-12-30T20:25:18Z  
Overall: **PASS** (5/5 packs passed).  
Mode: `strict` (adapter env `LOOP_INTERFERENCE_STRICT=1`; `summary.full_exact_scan` must be true).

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
| `boeing_757_200` | pass | 0 | 0.0 | 140 | 1360 | 1405 | 1405 | 140 | 675.72 | none |
| `airbus_a380_800` | pass | 0 | 0.0 | 310 | 2983 | 3167 | 3167 | 311 | 1124.596 | none |

## Limits

- Strict mode removes the tessellated-prefilter approximation for every OBB candidate. It still uses the same compound-order mapping assumption as `assembly_integrity`.
- Each pack runs in a subprocess, but the worker loads `assembly_build` and `assembly_interference` as separate modules in that one process; the normal CLI runs them as separate adapter processes.
- Touching contacts are zero-volume contacts reported separately; they do not fail the check.
- A pass is not a full pairwise clearance or contact-stress acceptance claim, and it is not a certification, airworthiness, road-legality, or manufacturing release.
- Strict mode is slow on large packs; see the per-pack times above.
