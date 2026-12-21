# QA Runbook

**Audience**: dora developers (human or agent) running QA locally.
**Purpose**: tell you which command to run, how to read the output, and what to do when something fails.
**Deep dives**: see [`plan-agentic-qa-strategy.md`](plan-agentic-qa-strategy.md) for the strategy and rationale; this document is the operational reference.
**Coverage by capability**: see [`testing-capabilities.md`](testing-capabilities.md) (#1633) when you need to know *which* tests cover a feature before touching it.
**Validation bar by change class**: see [`agentic-qa-policy.md`](agentic-qa-policy.md) (#1634) to know *how much* validation a change needs.

---

## 1. TL;DR

```bash
# Before every commit (~15 seconds)
make qa-fast

# Before every push (~5-10 minutes)
make qa-full

# Target Tier 1 gate -- stronger than today's CI (~15 minutes)
make qa-deep

# Overnight run on a beefy machine -- Tier 2 equivalent (~30-60 min)
make qa-nightly

# Before tagging a release
make qa-release-gate

# Deliberate test-quality audit (NOT every nightly; takes 10-18 hrs)
make qa-mutation-audit

# Run all smoke-eligible example dataflows end-to-end (~15-20 min, orthogonal to ladder)
# Skips CUDA/ROS2/webcam/C++/interactive examples -- run `scripts/smoke-all.sh -h` for the SKIP list
make qa-examples
# or scope it: make qa-examples ARGS="--rust-only"
```

If you only remember one command: **`make qa-fast`**.

First-time setup on a fresh clone:

```bash
make qa-install     # installs cargo-audit, cargo-deny, cargo-llvm-cov, cargo-mutants, cargo-semver-checks
pip install diff-cover   # optional; enables diff coverage gate
rustup component add miri --toolchain nightly   # optional; for unsafe-code analysis
```

---

## 2. What each target runs

| Target | Runs | Budget | When to use |
|---|---|---|---|
| `make qa-fast` | fmt + clippy + audit + unwrap-budget + secret-files + typos + publish-graph + package-includes + lockfile + breaking-changes + ci-reporting | ~15 s | Pre-commit |
| `make qa-full` | `qa-fast` + full test suite + coverage | ~5-10 min | Pre-push |
| `make qa-deep` | `qa-full` + mutation testing on diff + semver | ~15 min | Target Tier 1 local gate (stronger than today's CI: adds coverage, adversarial, mutants, semver) |
| `make qa-tier1` | alias for `qa-deep` | — | Back-compat; prefer `qa-deep` |
| `make qa-nightly` | `qa-deep` + proptest@1000 + miri (if installed) + example-smoke (in scratch venv with `-e apis/python/node`) + hub-smoke + ci-nightly-jobs | ~3-4 hours | Full parity with `.github/workflows/nightly.yml` after the #1716 rebalance: **27 test jobs total** (source of truth is `nightly.yml`; see the "Nightly CI" section of `CLAUDE.md` for the running tally). example-smoke covers the **4 example-backed** GHA jobs (smoke-suite, log-sinks, service-action, streaming); hub-smoke covers the **Hub e2e** job (tests/hub-smoke.rs); `scripts/qa/ci-nightly-jobs.sh` drives **21 more** with platform-aware dispatch (record-replay, cluster-smoke, cluster-e2e [Linux], cluster-record-replay [Linux], topic-and-top, cpu-affinity [Linux], redb-backend, daemon-reconnect [Linux], state-reconstruction, multi-daemon-late-subscriber [Linux], test-cross-platform [macOS+Windows], examples, cli-tests (+cli-tests-python), bench-example, cross-check, ros2-bridge [Linux], ros2-zenoh-humble, ros2-zenoh-kilted, msrv, kani-proofs); **wheel-smoke** has no local driver at all (needs maturin plus two interpreters — build the wheels by hand if you need it). Requires **both `uv` and Python 3.12** — both preflighted; fails fast with a specific install hint for whichever is missing (`curl -LsSf https://astral.sh/uv/install.sh \| sh` for uv, `uv python install 3.12` for the interpreter). example-smoke installs workspace Python bindings into the scratch venv to match the GHA Python setup (avoids PyPI drift, #1710). Green local run on platform X predicts a green CI nightly for platform X's jobs; jobs that can't run on the dev's OS SKIP cleanly. Does NOT include full-repo mutation testing (see `qa-mutation-audit`). |
| `make qa-release-gate` | `qa-deep` + semver | ~15 min | The automatable subset of Tier 3. Non-automatable: security audit + dogfood + migration validation (see strategy doc §7) |
| `make qa-mutation-audit` | `cargo-mutants --full` on 6 critical crates | ~10-18 hrs | Deliberate test-quality audit, not every nightly |
| `make qa-examples` | `scripts/smoke-all.sh` -- all smoke-eligible example dataflows end-to-end (skips CUDA/ROS2/webcam/C++/interactive) | ~15-20 min | When you want actual dataflows exercised. Orthogonal to ladder -- qa-fast/full/deep all `--exclude dora-examples`. Pass `ARGS="--rust-only"` etc. |
| `make qa-fmt` | `cargo fmt --all -- --check` | ~2 s | Spot-check |
| `make qa-clippy` | `cargo clippy --all --all-targets -- -D warnings` (excluding Python) | ~1 min | After mechanical edits |
| `make qa-audit` | `cargo audit` + `cargo deny check` | ~10 s | After bumping deps |
| `make qa-unwrap` | count `.unwrap()` / `.expect(` in production code | ~2 s | After adding unwraps |
| `make qa-lockfile` | `Cargo.lock` already satisfies every manifest (`--locked` resolve, no build) | ~1 s | After a workspace version bump, adding a crate, or a rebase that touched manifests |
| `make qa-test` | `cargo test --all` (excluding Python) | ~3-5 min | After code changes |
| `make qa-coverage` | `cargo llvm-cov` (writes `lcov.info`) | ~5 min | To see coverage locally |
| `make qa-mutants` | `cargo mutants --in-diff origin/main` on critical crates | ~5-30 min | To verify tests actually detect bugs |
| `make qa-semver` | `cargo semver-checks` vs last tag | ~1-2 min | Before bumping published crate versions |
| `make qa-breaking` | every surface dora 1.x freezes, vs the last release tag | ~2 s (`ARGS="--fast"`) / ~2-5 min (full) | The `--fast` half runs in `qa-fast` and in PR CI; run the full one when you touched the CLI, the descriptor, `dora-message`, or a node API |
| `make qa-breaking-update` | re-record the CLI snapshot and the JSON schemas | ~1-2 min | After *adding* a command, flag or descriptor field — commit the diff |

All targets call scripts under `scripts/qa/`. The scripts are the source of truth — if something looks wrong, read the script.

---

## 3. Reading failures and fixing them

### 3.1 `fmt` failed

**Cause**: your edits don't match `rustfmt`.
**Fix**: `cargo fmt --all`. Re-run `make qa-fast`.

### 3.2 `clippy` failed

**Cause**: a clippy lint fires on your code. Common ones in dora:
- `collapsible_if` — nested `if let`s can use `&&` chain syntax (Rust 2024).
- `let-and-return`
- Needless `.clone()`

**Fix**:
1. Read the error — clippy points at file:line.
2. Try `cargo clippy --fix --allow-dirty --allow-staged` for mechanical fixes.
3. Re-run. If it still fails, address manually.
4. **Do not** add `#[allow(...)]` without a comment explaining why.

### 3.3 `audit` failed (cargo-audit)

**Cause**: one of our transitive dependencies has a new RustSec advisory.

**Step 1 — classify the advisory:**

- **Real vulnerability (Severity: Medium/High/Critical)**: must fix before merging. Follow step 2.
- **Unmaintained crate warning** (most common): can be waived if fixing is expensive. Follow step 3.

**Step 2 — fix a real vulnerability:**

```bash
# Often cargo update alone resolves it:
cargo update -p <crate> --precise <fixed-version>

# If the vulnerable crate is a transitive dep of something else that pins it,
# you may need to upgrade the parent crate. Read the "Dependency tree" in
# the cargo-audit output to find the path.
```

Verify: `make qa-audit` returns exit 0.

**Step 3 — waive an unmaintained warning:**

Open `deny.toml`, add the advisory ID to `advisories.ignore` with a comment and review date:

```toml
[advisories]
ignore = [
    "RUSTSEC-2025-XXXX",  # foo-crate unmaintained; transitive via bar; review 2026-10
]
```

Run `make qa-audit` again — should pass.

### 3.4 `unwrap-budget` failed

**Cause**: your changes added a `.unwrap()` or `.expect(` in non-test code.

**Step 1 — identify the new unwraps:**

```bash
rg --type rust '\.unwrap\(\)|\.expect\(' libraries/ binaries/ apis/ \
  -g '!**/tests/**' -g '!**/benches/**' -g '!**/examples/**'
```

Compare against `git diff` to see which ones are yours.

**Step 2 — decide:**

- **Replace with proper error handling**: the preferred fix. Use `?` on `Result`, or `ok_or()` / `ok_or_else()` on `Option`.
- **Replace with `.expect("reason")`** if genuinely infallible: still counts toward the budget but at least documents the invariant.
- **Bump the budget**: acceptable only when (a) the unwrap is genuinely infallible by construction (e.g., writing to a `String`) AND (b) you justify it in the commit message. Update `.unwrap-budget` in the same commit.

Note: the budget ratchet is intentionally asymmetric. You can reduce the number freely; any increase needs justification.

### 3.5 `secret-files` failed

**Cause**: git is tracking a file that either matches a `.gitignore` rule or carries a name that claims to hold a credential.

**If it is a real credential**: deleting the file is not the fix. The value stays readable in history (`git show <commit>^:<path>`) and in every clone and fork that already pulled — which is why `.adora-token` (#2194) needed rotation, not just removal. Rotate the credential first, then remove the file.

**If it is a fixture or a template**: rename it so the name no longer claims to be live — `.env.example`, `test-key.pem.template`. The gate anchors its patterns at the end of the name, so those suffixed forms pass.

**If the `.gitignore` half is what flagged it**: a tracked file matching an ignore rule is worth a human look even when it holds no secret. It means the file was force-added or arrived through an import that bypassed the ignore rules — exactly how `.adora-token` got in.

Reproduce locally with `make qa-secret-files`; the rationale is documented at the top of [`scripts/qa/secret-files.sh`](../scripts/qa/secret-files.sh).

### 3.6 `publish-graph` failed

**Cause**: a change to the publish graph that `cargo publish` would reject — but only at release time, once crates.io already holds whatever the release uploaded before the failure. The gate reports one of three things.

**"X depends on Y, which is `publish = false`"**: cargo resolves every dependency of a published crate against the registry, so Y has to be on crates.io for X to publish. Either publish Y (drop `publish = false`, add it to both publish lists, and place it in a tier in [`api-rust.md`](api-rust.md#stability-scope-at-10)), or stop X from naming it. Optional dependencies are not an escape: they are in the published manifest whether or not the feature is on. That is #3304, and it is why `dora-tensor-pool` is published.

**"which the publish lists publish after it" / "missing from the publish lists"**: the lists are consumed in order, and a crate cannot publish before its dependencies exist in the index. Move the dependency earlier, or add it.

Reproduce locally with `make qa-publish-graph`; the rules and what each protects are documented at the top of [`scripts/qa/publish-graph.sh`](../scripts/qa/publish-graph.sh).

### 3.7 `package-includes` failed

**Cause**: a publishable crate reads a file at build time that its published `.crate` would not contain. `cargo package` ships the git-tracked files under one crate directory and nothing else, so the workspace build stays green and the failure lands on whoever runs `cargo install` — after the version is on crates.io and can no longer be replaced.

**"resolves to X, outside crate Y"**: the path leaves the crate directory, usually a `../` into a sibling crate. Keep a crate-local copy of the file and include that; if two crates need the same file, add a test that keeps the copies identical, as [`tests/cmake-template-sync.rs`](../tests/cmake-template-sync.rs) does for the cmake templates. That test lives in `dora-examples`, which every bulk `cargo test` excludes, so no `make qa-*` target runs it — drift in the copies is caught by the `contract-tests` CI job, or locally by naming it: `cargo test -p dora-examples --test cmake-template-sync`. This is #3400: `dora-operator-api-c/build.rs` read `../node/cmake/*.cmake.in`, and `cargo install dora-cli` failed for every 1.0.0 user.

**"which git does not track"**: the path is inside the crate but the file is generated or ignored, so packaging drops it. Commit the file, or have the build script write it into `OUT_DIR` and include it from there.

Reproduce locally with `make qa-package-includes`, and confirm a fix end to end with `cargo package -p <crate>` — that builds the crate from its own tarball, which is exactly what the gate approximates statically.

### 3.8 `lockfile` failed

**Cause**: the committed `Cargo.lock` is not a solution for the workspace manifests, so any `--locked` build fails. The error cargo prints is "the lock file needs to be updated but --locked was passed" (or, with no network, "cannot update the lock file ... because --locked was passed").

Nothing in the normal edit loop shows you this: `cargo build`, `cargo check` and `cargo test` update the lock in place and carry on. Only builds that pass `--locked` object, and until #3512 every one of those lived in the nightly — the `msrv` job, and the `cargo install --path binaries/cli --locked` in the cluster jobs. They report 3-4 hours later, file a `nightly-regression` issue, and name neither the crate nor the commit responsible.

**Fix**: `cargo metadata --format-version 1 >/dev/null` (any cargo command works) refreshes the lock; commit the diff with the manifest change that caused it. The gate names the offending packages for you — it resolves into a scratch copy and prints the committed and resolved versions side by side, then puts your lock back untouched.

**The shape that actually happens**: a workspace version bump. Almost every crate here uses `version.workspace = true`, so bumping `[workspace.package] version` moves all of their manifests at once — including test-only fixtures under `tests/` and `examples/` that you never build directly. A branch that pinned its own new entry before the bump keeps that entry through the rebase or squash, and nothing local complains.

That is #3512: #3360 added the `hang-before-init-node` fixture as a brand-new `[[package]]` block pinned at `1.0.0`, landing on a main already bumped to `1.0.1` by #3405. New text conflicts with nothing, so the merge was clean and the result was a lock no branch had ever validated. This is why the gate runs in the `Check` job and not only in `qa-fast`: `Check` is a `.trunk/trunk.yaml` required status and `ci.yml` triggers on `push: trunk-merge/**`, so it sees the merged batch tree rather than a PR head alone.

### 3.9 `test` failed

**Cause**: you broke a test.

**Fix**: run the failing test in isolation for clearer output:

```bash
cargo test -p <crate> <test_name> -- --nocapture
```

If the test was wrong and the code is right, fix the test. If the code was wrong, fix the code. Don't fix the test to match broken code.

### 3.10 `coverage` (soft) flagged

**Cause**: the diff coverage gate (if running on a PR) found less than 70% of your new/changed lines are covered by tests.

**Fix**: add tests that exercise the new code paths. The gate is soft on `main` — it only fails on PRs. Locally you can see the uncovered lines via:

```bash
make qa-coverage
open target/llvm-cov/html/index.html   # if you also run `cargo llvm-cov --html`
```

### 3.11 `mutation` escaped

**Cause**: `cargo-mutants` found a mutation that no test detected — meaning your tests are incomplete for the mutated code path.

**Step 1 — understand what the mutation is:**

The output shows lines like:
```
libraries/core/src/types.rs:168:18: replace == with != in types_match
```

Read: "cargo-mutants changed `==` to `!=` on line 168, re-ran the tests, and they all still passed."

**Step 2 — write a test that catches it:**

Construct an input where the mutated version produces a different output from the original. For the example above: a test that asserts `types_match("a", "b") == false` would catch the `==→!=` mutation (unmutated returns false, mutated returns true).

**Step 3 — if it's a genuine equivalent mutant**: document it in `.cargo/mutants.toml` with a detailed comment explaining why the mutation produces semantically identical behavior. See the `types_match` `||→&&` example already in the file.

**Do not** waive mutations just to make the gate pass. The point of the gate is to surface weak tests.

### 3.12 `semver` flagged

**Cause**: `cargo-semver-checks` found a breaking change in a publishable crate's public API since the last tag.

**Fix**:
- If unintentional: revert the breaking change.
- If intentional: it needs a 2.0. Inside 1.x there is no version bump that makes it acceptable — that is what the 1.0 guarantee says (`docs/api-rust.md`).
- If the item is in a covered crate but outside the 1.x guarantee (`docs/api-rust.md`, "Stability scope at 1.0"), for example a `dora-message` control-plane type or the `ros2:` descriptor structs, add it to `ACCEPTED_SEMVER` in `scripts/qa/semver_accept.py`. An entry names the lint, the item as the report prints it (`struct Ros2QosConfig`) and the file relative to the repo root, under the baseline tag, with a one-line reason. A maintainer has to agree in review. This is a different bar from `ACCEPTED_FINDINGS` in 3.13: the change does break user code that names the item, and is accepted because the guarantee never covered it.

`cargo-semver-checks` can only switch a lint off for a whole crate, which would hide every other instance of that lint as well, so `semver.sh` pipes a failing run through `semver_accept.py` instead. The run passes only if every failure is listed for the current baseline and the output contains no `error` line: a crate whose rustdoc did not build reports an error and no lint failure, and is then not checked at all. Entries for any other baseline are ignored without a warning, so once the change has shipped and that release is the baseline, delete the old key.

Soft during 0.x, hard from 1.0 on. It runs as a step of the `breaking-changes` gate below, which passes `--release-type minor` so the lints run whatever the version numbers say.

### 3.13 `breaking-changes` failed

**Cause**: a surface dora 1.x freezes changed. The report names the surface and the item — a removed `dora` flag, a reordered postcard field, a JSON key that a component no longer writes or reads, a YAML property that became required, a raised `requires-python`.

**Fix**, in the order worth trying:

1. **Unintentional** (the common case): revert that part. The report quotes the old and new form, so the diff to undo is usually one line.
2. **You added something, and the gate is complaining that a generated snapshot is stale.** Run `make qa-breaking-update` and commit the result. Additions are fine; the snapshot diff is how they get reviewed.
3. **The change is genuinely needed and genuinely breaking.** Keep the old surface working alongside the new one — a deprecated alias, an added variant rather than a changed one, a new optional field rather than a required one. Removing the old form waits for 2.0.
4. **The finding cannot affect anything that works today.** Some removals only take away something that never worked: #3707 drops object forms of `InputMapping` from the schema that dora's string-only `Deserialize` has rejected since 1.0, so no dataflow that loads can depend on them. Add the exact finding text to `ACCEPTED_FINDINGS` in `scripts/qa/breaking_changes.py`, under the baseline tag it was reported against, with the surface name and a one-line reason. The gate then prints it as `accept` with the reason and does not fail on it. The bar is that no dataflow, peer or user code that works today can notice the change, and a maintainer has to agree in review; anything short of that belongs under (3). Entries are keyed by baseline, so they stop applying once a newer release becomes the baseline, and an entry that matches nothing is listed at the end of the report so a stale one stays visible. A baseline given as a commit hash matches no entry. A failure from the `cargo-semver-checks` step goes in `scripts/qa/semver_accept.py` instead (3.12).

Failures that read oddly:

- **"... by hand at `<file>:<line>`, but (file, key) is in neither JSON_WIRE_WRITES nor NOT_WIRE_JSON"** (or `JSON_WIRE_READS`) — a key went into a JSON value outside any serde type, where the postcard surface cannot see it, or a key that is on the wire is now read by hand somewhere new. If a dora component of another release reads it (a key beside a control request, a capability flag in a reply), add `(file, key)` to `JSON_WIRE_WRITES` (or `JSON_WIRE_READS`) in `scripts/qa/breaking_changes.py` with a note on where it travels. If it never leaves one component or one release (an export file format, a value passed between tasks of one process, a dataflow YAML field the schema surface already covers), add it to `NOT_WIRE_JSON` with the reason. Classification is per file, so moving a write to another file means moving its entry too.
- **"`<key>`: `<crate>` writes (reads) this JSON key at N place(s), the baseline at M"** — sites are counted per crate and key against the last release, so a pure refactor that merges two writes into one helper, or reads the key through a serde struct instead of `.get`, reads as a removal. Check that every message the release wrote (read) the key in still does, then accept the exact finding text under (4) above, with the PR that made the change. This surface compares only with the release, not with `--fallback-baseline`: a key added and removed between two releases was never seen by a released peer.

- **"major version bump ..."** — a 2.0 withdraws the promises the gate measures against, so it stops there rather than reporting a green or a red that means nothing. When the bump is deliberate, `ALLOW_MAJOR_BUMP=1 make qa-breaking` (and set the same variable on the `breaking-changes` job for the PR that carries it).
- **"the generated surface files are stale"** — regenerating changed the tree, so the comparison ran against an out-of-date snapshot and its "ok" meant nothing. Commit the regenerated files and read the report again.

### 3.14 `ci-reporting` failed

**Cause**: a change to `.github/workflows/nightly.yml` left one of its jobs outside the failure-reporting wiring. Both reporter jobs read `needs.<job>.result`, so a job missing from a `needs` list — or carrying job-level `continue-on-error: true` — can never be named in the `nightly-regression` issue. The gate reports one of three things.

**"job-level `continue-on-error` on jobs listed in `file-issue-on-failure` needs"**: `needs.<job>.result` reads `success` for such a job even when it failed, so it is listed as reported while being unreportable — how the two `ros2-zenoh-*` jobs failed silently for two weeks across thirteen nightly issues (#2742). Drop the flag, or, if the job has to stay advisory while it earns trust, add it to [`.nightly-advisory-jobs`](../.nightly-advisory-jobs) with a reason and the issue tracking its removal. Any value but `false` counts — `True`, a quoted `"true"`, a value with a trailing comment, and a `${{ }}` expression, which is a flag whenever it evaluates true. Step-level `continue-on-error` is not flagged and needs no exemption — it does not touch `needs.<job>.result`.

**"nightly jobs missing from `file-issue-on-failure` needs"**: add the job to that list. Omission leaves it unmonitored in exactly the same way a flag does; `hub-smoke` sat unreported like this from the day it was added.

**"jobs watched by `file-issue-on-failure` but not by `close-issue-on-success`"**: add it to the closer as well. A job only the reporter watches produces a *flapping* issue — filed by one nightly, closed by the next while the job is still red, so the tracker asserts the problem is fixed.

**"unreadable job header"** (exit 2, not 1): the parser found a line where a job name belongs that it cannot read — a quoted name, say. It stops rather than skipping the job, because a skipped job is missing from the second check *and* has its `needs` and `continue-on-error` read as the job above it, which is the silent pass this gate exists to prevent. Write the name as `  <job>:`, with a trailing comment if you want one, or teach the parser.

Reproduce locally with `make qa-ci-reporting`; the three invariants and the failure each one is named after are documented at the top of [`scripts/qa/ci-nightly-reporting.sh`](../scripts/qa/ci-nightly-reporting.sh).

### 3.15 `Docker Image CI/CD` failed

**Cause**: `.github/workflows/docker-image.yml` builds `docker/slim/Dockerfile` and runs a dataflow inside the image (`docker/slim/smoke.sh`). It only fires on `docker/**` and on the workflow file itself.

Read the failure carefully before assuming your diff caused it. The Dockerfile installs `dora-rs-cli` from **PyPI**, not from this workspace, so the subject is the published CLI plus the image — what `docker pull` gives a user. It can go red for a bad `dora-rs-cli` release, a moved `python:3.12-slim` base, or a PyPI outage, none of which any PR here introduced.

**Fix**, by which half failed:

- **`docker build`** — a layer stopped resolving. Check whether `python:3.12-slim` moved or an apt/PyPI package disappeared. Reproduce with `make qa-docker-slim`.
- **`Smoke -- documented entry point`** — `docker run --rm <image> dora --help` no longer works, i.e. the image's own entry point is broken. That is a real user-facing break.
- **`Smoke -- run a dataflow inside the image`** — the CLI is present but cannot host a dataflow. The step prints the shipped `dora-rs-cli` / `dora-rs` pair first; if those two versions differ, suspect a 1.x compatibility break between the CLI and the Python bindings, which the smoke deliberately does not paper over.
- **A platform you did not touch** — the published set is `linux/amd64,linux/arm64` (see `docker/slim/README.md`). 32-bit arm is absent because it cannot be built, not because it was forgotten; re-adding it needs an armv7l `pyarrow` wheel to exist first.

---

## 4. Running the adversarial LLM review (local only today)

**Prerequisites**: either `codex` (OpenAI Codex CLI) or `claude` (Claude Code CLI) installed and logged in.

```bash
# Auto: detects backend, diffs vs origin/main
./scripts/qa/adversarial.sh

# Explicit backend
./scripts/qa/adversarial.sh --backend claude
./scripts/qa/adversarial.sh --backend codex

# Review a specific diff file
./scripts/qa/adversarial.sh --diff my-patch.diff

# Review against a different base
./scripts/qa/adversarial.sh --base HEAD~5
```

Output goes to stdout and `/tmp/adversarial-review-<short-sha>.md`. Read the review, respond to each flagged issue.

The prompt template is at `scripts/qa/adversarial-prompt.md`. Tune it if the review is too noisy or too lax.

**CI integration** is pending — requires `ANTHROPIC_API_KEY` or equivalent set as a repo secret.

---

## 5. Running miri on the unsafe hotspots

**Prerequisites**:

```bash
rustup component add miri --toolchain nightly
```

**Run**:

```bash
make qa-miri   # = scripts/qa/miri.sh
```

The script runs a curated set of tests that exercise `unsafe` code and are
known to run clean under Miri: the C node API's unit tests (`dora-node-api-c`,
with `-Zmiri-disable-isolation` because the testing node reads the clock) and
`dora-arrow-convert`'s `ffi_bridge` tests (`--features arrow-v58`). `qa-nightly`
runs it as its miri step, and the nightly CI `miri` job runs it on a pinned
nightly. Crates that link zenoh or shared-memory-server (e.g. `dora-node-api`)
can't run under Miri wholesale; add a new target to the script only after a
verified clean run.

**Do NOT** run miri on `shared-memory-server` — its tests call libc's `shm_open` which miri does not support. Every test aborts with "unsupported operation". See `plan-agentic-qa-strategy.md` Section T2.3 for the explanation and the long-term fix (Zenoh SHM migration).

---

## 6. Running property tests

Proptest strategies live inside `#[cfg(test)] mod tests` in the target source files. They run automatically under `cargo test`.

```bash
cargo test -p dora-message ws_protocol::tests::prop_
```

To increase the case count for a focused hunt:

```bash
PROPTEST_CASES=20000 cargo test -p dora-message ws_protocol::tests::prop_
```

Failed proptest cases are saved in `libraries/message/proptest-regressions/` and **should be committed** to source control — they re-run as fast regression checks on every test run.

---

## 7. Running focused mutation tests (when investigating a file)

```bash
# Mutation test a single file
# (Timeout 45s mirrors scripts/qa/mutants.sh default. Was 120s until the
# qa-nightly split; real passing tests fit comfortably under 45s and the
# shorter cap prevents broken-channel mutations from burning 2m each.)
cargo mutants --package <pkg> --file <path/to/file.rs> --jobs 4 --timeout 45

# List mutations without running (fast)
cargo mutants --package <pkg> --file <path/to/file.rs> --list

# Only mutations in the current diff (fast, for PR checks)
cargo mutants --in-diff origin/main --package <pkg>
```

**Tip**: mutation runs are expensive. When investigating a specific bug hypothesis, scope to a single file.

**Tip**: the full critical-crate chain takes about 17 hours (`dora-core`, `dora-message`, `dora-coordinator-store`, `dora-coordinator`, `dora-daemon`) with workspace-scoped tests. Budget accordingly.

---

## 8. The unwrap budget ratchet explained

`.unwrap-budget` contains a single integer: the maximum allowed count of `.unwrap()` and `.expect(` in production code.

- The number can only go **down** over time.
- Your PR's unwrap count must be ≤ the stored budget.
- If your PR **reduces** the count, commit the smaller number in the same PR.
- If your PR **increases** the count, either (a) fix the new unwraps or (b) bump the number **with justification in the commit message**.

The script counts everything under `libraries/`, `binaries/`, `apis/` **except**:
- Files inside `tests/`, `benches/`, `examples/` directories
- Files named `tests.rs` (submodule test files)
- Lines after the first `#[cfg(test)]` in any source file

See the KNOWN LIMITATION notes in `scripts/qa/unwrap-budget.sh` for edge cases.

---

## 9. Where to look when something is weird

| Symptom | Look here |
|---|---|
| Local run differs from CI | `.github/workflows/ci.yml` vs `scripts/qa/*.sh` — they should call the same commands |
| Tool not installed | `make qa-install` |
| CI cache stale | Clear cache in GitHub Actions UI, or bump `Swatinem/rust-cache` key |
| Mutation score looks wrong | Check `.cargo/mutants.toml` `test_workspace = true` is set |
| `coverage.sh` hangs | Usually one test is stuck — run with `cargo test` directly to find it |
| Unwrap budget counts test code | The script should exclude test code; if it doesn't, report a bug in the script |

---

## 10. Adding a new gate

If you want to add a new QA check:

1. Write the check as a shell script under `scripts/qa/<name>.sh`.
2. Make it executable, runnable standalone, and fail-fast.
3. Add a target to `Makefile` (`qa-<name>`).
4. Add it to `scripts/qa/all.sh` in the appropriate tier (fast / full / tier1) — unless it needs infrastructure the ladder cannot assume (a Docker daemon, an sshd), in which case leave it out and say so in the Makefile target, as `qa-docker-slim` and `qa-cluster-e2e` do.
5. Add a CI job to `.github/workflows/ci.yml` that calls `make qa-<name>`.
6. Document it in this runbook (Section 3).
7. If the gate should be able to block a merge, add its **check name** — the
   job's `name:`, spelled exactly — to `merge.required_statuses` in
   `.trunk/trunk.yaml`. Branch protection only gates entry to the queue;
   that list is what Trunk waits on while it tests a batch, so a gate
   missing from it can go red without holding the batch it is red on. Only
   add a check that is produced on *every* batch branch — the header of
   that file explains which ones are not.

---

## 11. Related documents

- [`qa-followups.md`](qa-followups.md) — **open items tracker**: everything the POC deferred, organized by effort and trigger. Check here for "what's left to do"
- [`plan-agentic-qa-strategy.md`](plan-agentic-qa-strategy.md) — the full strategy, including the three-tier model, case studies, and meta-findings
- [`qa-baseline-2026-04-07.md`](qa-baseline-2026-04-07.md) — metrics snapshot as of the POC session
- [`plan-dogfood-campaign.md`](plan-dogfood-campaign.md) — pre-release dogfood campaign spec
- [`plan-fault-injection.md`](plan-fault-injection.md) — chaos scenarios queued for implementation
- [`qa-poc-report-2026-04-09.md`](qa-poc-report-2026-04-09.md) — comprehensive POC report for outside readers
