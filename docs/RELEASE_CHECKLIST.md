# Release checklist

Copy this checklist into the release record. Mark an item only after running
the command on the exact revision being released. Do not commit, push, tag, or
publish unless the owner asks.

## Engineering checks

- [ ] Working tree understood; no stray generated caches (`__pycache__`,
      `.pytest_cache`) or secrets staged.
- [ ] `scripts/setup_toolchain.sh` completed on a clean environment (or the
      target container was built and started).
- [ ] `bash scripts/smoke_test.sh` passes.
- [ ] `bash scripts/verify_all.sh --quick` passes (Rust workspace, release
      build, 11 adapter suites, smoke).
- [ ] `bash scripts/verify_all.sh --with-generators` passes; generators match
      checked-in pack JSON byte-for-byte.
- [ ] `bash scripts/verify_all.sh` (full G6 + G7) passes, or the release record
      states exactly which heavy gate could not run and why.
- [ ] Plate loop gates G0–G5 and the 10-plate MCP loop are current if those
      layers changed (`tests/gates/run_gates.py --gates 1,2,3,4,5`;
      `examples/ten_plate_e2e.py --all`).
- [ ] `tests/gates/RESULTS.json`, `assembly_results.json`, `qualification_results.json`
      (when present), and the matching Markdown reports are fresh and attached
      to the release evidence.
- [ ] Rust unit/integration counts and adapter test counts in the docs match the
      run output.

## Contract, docs, and claims

- [ ] `docs/CONTRACTS.md`, `docs/ASSEMBLY_CONTRACTS.md`,
      `docs/ASSEMBLY_PHASE2.md`, and `docs/ASSEMBLY_PHASE3.md` match the
      implemented fields, stages, artifacts, and exit codes.
- [ ] `README.md`, gates, and release notes state what was verified and what was
      not; no claim of OEM data, certification, airworthiness, road legality,
      full pairwise clearance, or manufacturing release.
- [ ] Limits remain visible: all five packs pass interference in default mode
      (zero pairs/zero volume; no full pairwise clearance in default mode;
      deliberate-overlap negative still fails closed); strict mode passed on all
      five final packs (zero pairs/zero volume, `full_exact_scan=true`);
      evidence is in `tests/gates/STRICT_INTERFERENCE.md`;
      kinematics is topology/ROM only; whole-vehicle FEA is coarse frame
      screening only; no full-vehicle CAM; representative fasteners only; concept
      GA drawings with reference annotations; no human checker approval and no
      certification; CAM requires human review before cutting metal.
- [ ] `.runs/` evidence is not committed; saved gate JSON/Markdown in
      `tests/gates/` is.
- [ ] Third-party reuse is recorded in `THIRD_PARTY_NOTICES.md`.

## Packaging (only mark after testing)

- [ ] `docker build -t loop-engine:release .` succeeds on the target platform.
- [ ] `docker run --rm loop-engine:release --help` succeeds as UID 10001.
- [ ] `docker run --rm loop-engine:release` smoke/full verification was run and
      recorded (at minimum `verify_all.sh --quick`; full G6/G7 if claiming it).
- [ ] `.github/workflows/ci.yml` ran green for Rust and quick Python adapter
      jobs on GitHub; heavy-gate job was exercised via `workflow_dispatch` if
      claiming it works.
- [ ] Base images/actions/tool downloads are pinned by digest or checksum, or
      the remaining unpinned supply-chain risk is accepted and recorded.

## Release decision

- [ ] Every unchecked item above is listed as a known gap in the release notes.
- [ ] A human has reviewed CAM/machining output before any metal is cut.
- [ ] No commit or push was made unless the owner explicitly requested it.
