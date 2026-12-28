# assembly_check adapter

Independent QA for a multi-part assembly. It re-imports `assembly.step` from
`--out` with CadQuery/OpenCascade and checks it against
`request.input.assembly_spec`. It never imports `assembly_build` and never
reads `assembly-meta.json` or `bill-of-materials.json`. The contract is
[`docs/ASSEMBLY_CONTRACTS.md`](../../docs/ASSEMBLY_CONTRACTS.md).

## Input and outputs

`request.input.assembly_spec` is required. The adapter validates the spec with
its own copy of `spec_contract.py` and computes analytic expectations:

- expanded instance count and component type count;
- analytic unit volume per kind and total BOM mass (material density x volume x
  pattern count);
- material resolution, required subsystems, instance budget;
- envelope and mass budget;
- structural `parent` forest validity (unknown id, self-parent, cross-subsystem,
  or cycle). Parent data does not change the geometry or the nine QA checks.

It then imports `assembly.step`, validates every solid, counts solids, and
measures total volume, total surface area, bounds, extents, and scale ratios.

Output artifact (exact set): `assembly-qa.json` (`loop.assembly-qa.v1`).

## Checks

All nine checks are mandatory for `passed: true`; `errors` must also be empty.

| Check | Rule |
| --- | --- |
| `valid_solids` | At least one solid, every imported solid `isValid()`. |
| `solid_count_match` | Imported solid count equals expected expanded instances. |
| `bounds_within_envelope` | Bounds inside `x:[0,L]`, `y:[-W/2,W/2]`, `z:[0,H]` within `max(0.005 m, 0.001*max(L,W,H))`. |
| `scale_match` | Each `measured extent / envelope dimension` is in `[0.98, 1.002]`. |
| `volume_match` | Measured STEP volume vs analytic total volume within 0.5% relative. |
| `mass_budget` | Analytic BOM mass at most `mass_budget_kg`. |
| `materials_resolved` | Every component material is in the contract table. |
| `subsystems_present` | All required subsystems for the vehicle class exist. |
| `instance_budget` | Expanded instances between class minimum and 5000. |

`assembly-qa.json` holds `expected`, `measured` (solid counts, valid count,
volume, surface area, `bounds_m`, `extents_m`, `scale_ratio`), failed check
detail in `errors`, and `passed`.

## Failure semantics

- Spec validation failure: exit 0, `result.json` status `failed`, error
  `invalid_assembly_spec`, no QA file, artifacts empty. A stale QA file is
  removed first.
- Missing, symlinked, corrupt, or non-STEP `assembly.step`: exit 0,
  `assembly-qa.json` is written with `passed: false`, `result.json` status
  `failed`, error `assembly_qa_failed`; the QA file is still declared and
  hashed.
- Malformed request envelope or missing CadQuery: exit 2, error
  `malformed_request` or `engine_unavailable`.

## Tests

```bash
cd adapters/assembly_check
LD_LIBRARY_PATH=/tmp/loop-tools/gate0-env/lib \
  /tmp/loop-tools/gate0-env/bin/python -m pytest test_assembly_check_adapter.py -q
```

11 tests cover: valid fixture pass after deleting build metadata; missing
STEP; corrupt STEP; wrong solid count; half-scale STEP; wrong-envelope spec;
mass budget failure; invalid spec cleanup; and malformed request envelopes.
