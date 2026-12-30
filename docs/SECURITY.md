# Security and trust model

## Trust boundaries

| Layer | Trusted? | Role |
| --- | --- | --- |
| Agent / MCP client | No | Proposes specs and revisions; never decides pass/fail. |
| Rust `loop-engine` | Yes | Validates contracts, runs adapters as separate processes, recomputes control checks, writes manifests, enforces timeouts and budgets. |
| Python/native adapters | Limited | Build, measure, solve, draw, and plan CAM behind strict JSON request/result envelopes. Treated as replaceable and untrusted for pass/fail. |
| Input JSON (`DesignSpec`, `AssemblySpec`, analysis, constraints, drawing spec) | No | Untrusted data; strict schema, unknown fields rejected, finite numbers only, size/count limits. |
| Generated STEP/artifacts | No | Re-imported/checked independently; hashed with size and SHA-256 in the manifest. |

Every pass/fail comes from deterministic code in Rust, adapters' deterministic
checks, or the independent checker; never from an LLM.

## Controls in place

- **Process isolation:** adapters run as child processes with explicit argv (no
  shell), bounded timeouts, captured output, and a clean per-job directory.
- **Builder/checker separation:** `cad_check` and `assembly_check` re-import
  STEP and never trust builder metadata. `assembly_integrity` reads STEP and the
  spec only. `assembly_draw` projects STEP views independently.
- **Strict contracts:** schema versions, `deny_unknown_fields`, SI units, mm
  STEP, NaN/infinity rejection, component/subsystem/instance budgets, class
  envelope checks, parent acyclicity and one-root-per-subsystem in benchmark
  gates.
- **Manifest integrity:** every declared artifact is checked for safe relative
  path, regular file (no symlinks), byte size, and SHA-256. Duplicate artifact
  paths are rejected. Manifest JSON is checked against on-disk artifacts.
- **Path handling:** adapter output paths must stay inside the run directory;
  session storage is owned by the engine; callers do not choose output paths for
  the MCP assembly tool.
- **MCP sessions (plate and assembly):** attempt budgets, deterministic cache
  reuse (including failed assembly manifests for repair), and
  `finalize_design` / `finalize_assembly` re-verification of a passing manifest
  on disk. Assembly finalize requires the exact 11-artifact set, required stage
  checks, passed stages, no violations, input hash match, and SHA/size match
  for every artifact. It does not sign the manifest; a local attacker who can
  rewrite both the manifest and artifacts consistently is outside this model,
  and session files have no inter-process lock (run one MCP server per
  session directory).
- **No network:** adapters do not make network calls. Network is used only by
  setup/container/CI package installation.
- **CAM safety:** stock-removal and collision simulation must pass, and output
  still carries `review.human_review_required: true`,
  `review.human_review_status: "pending"`, and `review.cut_authorized: false`.
  Automated CAM pass is not permission to cut metal.

## Untrusted specs and deployment

- Run untrusted proposals in a container or isolated VM as a non-root user
  (the provided image uses UID 10001) with CPU/memory/disk limits and no secrets.
- Do not expose the stdio MCP server directly to a network. If remote access is
  needed, put it behind an authenticated, resource-limited broker you control.
  The server has no authentication or multi-user authorization.
- Treat `.step`, `.gcode`, `.pdf`, and generated artifacts as untrusted until
  downloaded/opened in a sandboxed viewer.
- Keep `LOOP_ADAPTER_ROOT` pointed at the repository adapters or another trusted
  directory; do not point it at user-writable content.

## Supply chain

- Rust dependencies are locked by `Cargo.lock`.
- Python packages are installed by `scripts/setup_toolchain.sh` from
  `scripts/environment.lock.txt`, which pins 340 package URLs; micromamba 2.10.0
  is pinned by URL and SHA-256. The conda package files themselves are not
  individually digest-verified by this repository. A fresh local environment
  built from the lock file imported the required CAD/FEA/drawing packages.
- Docker base images (`rust:1.101-bookworm`, `debian:bookworm-slim`) are pinned
  by tag, not digest. GitHub Actions are pinned by full commit SHA. Pin base
  image digests and verify checksums before regulated or high-assurance use.
  GitHub Actions run `52833780416` for commit `dd9697b` passed all jobs,
  including Docker image build and non-root smoke, adapter, and planner tests.
  The earlier run `52828665763` failed on the missing `gate0/examples.json`
  context file; commit `26d9837` fixed the context and runtime copy. The Docker
  image is not built on the authoring host; the documentation-only follow-up
  commit is checked by the next run.
- Report suspected vulnerabilities privately to the repository owner (for
  example through the repository's private security advisory channel). Do not
  include exploit details in a public issue. No bug-bounty or response SLA is
  promised.
