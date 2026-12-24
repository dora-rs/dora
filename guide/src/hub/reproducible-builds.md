# Reproducible Builds

A `hub:` requirement like `^0.5` is a *range*. Without pinning, each `dora build`
re-resolves it to the latest matching version, so two builds can differ. A
**lockfile** records the exact commit (and, for binary nodes, the exact
artifact) each node resolved to, so a build is reproducible across machines and
over time — the same model as `Cargo.lock` or `package-lock.json`.

## Writing a lockfile

```bash
dora build dataflow.yml --write-lockfile
```

This resolves every `hub:` (and `git:`) node, builds the dataflow, and writes a
lockfile next to the dataflow named `<dataflow-stem>.dora-lock.yaml`. Commit it
alongside the dataflow.

The lockfile stores, per node:

- the resolved **git source** — repo, exact `commit_hash`, and `subdir`; plus
  the hub **provenance** (package `name`, resolved `version`, and
  `manifest_digest`), or
- the resolved **binary source** — `platform`, `url`, and `sha256` — for a node
  that shipped a prebuilt artifact.

For registry-resolved hub nodes it also records a per-node
`hub_archive_sha256` map, used to verify the registry archive fallback while
keeping the frozen wire `HubProvenance` shape unchanged.

It also records a `descriptor_fingerprint` of the dataflow's source graph, used
to detect when the YAML changed out from under the lockfile.

## Building from the lockfile

```bash
dora build dataflow.yml --locked
```

`--locked` is **strict**: every `hub:` node must be present in the lockfile and
still valid, or the build fails rather than resolving live. It rebuilds the exact
pinned commits/artifacts. Use it in CI and on deploy targets so what you ship is
what you tested.

`--locked` also re-checks integrity:

- the dataflow's fingerprint must match the lockfile (the YAML hasn't drifted);
- a binary node's artifact is re-verified against its `sha256`;
- if a published index entry's manifest was rewritten since you locked
  (its `manifest_digest` no longer matches), `--locked` **fails** — the
  contract you locked against changed. (A rewritten *source pin* warns and
  uses the lockfile pin.)
- for registry-resolved nodes, the archive fallback is used only when its bytes
  match the lockfile-pinned `hub_archive_sha256` (or the live registry entry's
  `cksum` in unlocked builds); a missing or mismatched checksum disables the
  fallback (fail closed). Nodes resolved from a bound git/path index never
  trigger a registry fallback.

> `dora validate` is **best-effort**, not strict: when a lockfile exists it uses
> its pins, but a missing or stale pin falls back to live resolution with a note
> instead of failing — so validating a half-updated dataflow never fails harder
> than building it without `--locked`. Reproducibility is enforced by
> `build --locked`, not by `validate`.

## Registry fallback limitations

- The fallback archive is built from the published package subtree. A monorepo
  package that relies on its parent Cargo workspace (`workspace = true`,
  `../` path dependencies) builds from the hosting repository but may not
  build from the fallback archive; the failure is explicit.
- A warm checkout under `<dataflow>/git` is reused without a network probe. If
  the hosting repository is unavailable while a checkout is already cached, the
  build continues from that checkout instead of downloading the fallback archive.
- The fallback is only attempted when `DORA_HUB_REGISTRY_URL` is set, the node
  resolved through the registry, and an archive SHA-256 is available; builds
  without a configured registry do not run the source probe.

## Inspecting and updating pins

### What's pinned

```bash
dora hub list dataflow.yml
```

Lists each hub package pinned in the lockfile with its version and short commit
(or `binary <platform>` for a binary pin). Errors if there is no lockfile,
pointing you at `--write-lockfile`.

### What's outdated

```bash
dora hub outdated dataflow.yml
```

Compares each locked pin against the latest **non-yanked** version in the index
(ignoring the YAML range) and reports `node: ns/name <pinned> -> <latest>
(newer available)`. It exits non-zero if any package couldn't be checked, so it
composes in CI.

### Apply updates

```bash
dora hub update dataflow.yml            # re-resolve + rewrite the lockfile
dora hub update dataflow.yml --dry-run  # show what would change, write nothing
```

`update` re-resolves every node within its YAML requirement and rewrites the
lockfile — but compiles nothing. It produces a lockfile byte-identical to
`dora build --write-lockfile` (it re-resolves non-hub git refs and runs the
contract/type checks too), just without the build. Review the lockfile diff and
commit it.

`outdated` and `update` accept `--offline` to use only the cached index; `list`
reads the local lockfile and needs no network.

## Offline builds and source mirroring

Two independent mechanisms for working with limited or no network:

- **`--offline`** (on `dora build`, `dora validate`, and `dora hub
  search`/`info`/`outdated`/`update`) skips the network index refresh and uses
  the local cache, failing loudly on a cache miss instead of silently going
  stale. For `hub:` builds it also skips the hosting-source probe and the
  registry archive fallback; the build uses the existing source checkout or
  fails. Registry search has no offline index, so `dora hub search --offline`
  errors instead of silently contacting the network.

- **`dora hub fetch`** mirrors the pinned *sources* into a directory — a
  verifiable local copy of each pinned commit, for inspection, auditing, CI
  source-caching, or manual transfer to another machine:

  ```bash
  dora hub fetch dataflow.yml                      # mirror the lockfile's pins
  dora hub fetch dataflow.yml --target-dir vendor  # into ./vendor
  dora hub fetch dora-yolo@0.5.2                    # mirror one package, live-resolved
  ```

  A dataflow target reads pins from the lockfile (validated against the current
  YAML, like `--locked`); a bare `name@version` resolves live against the index.
  Sources are blobless-cloned at their pinned commit into `<dir>/<commit>`.

  > **Not yet a turnkey air-gapped build.** `dora build` still fetches git
  > sources through its own build cache and does **not** reuse this mirror yet
  > (full air-gapped source reuse is a follow-up). Today `fetch` guarantees a
  > verifiable local copy; consuming it from a fully offline build is manual.
  > `fetch` also mirrors **git** sources only — binary-node artifacts are
  > fetched and sha256-verified by the daemon at spawn time, so host a binary
  > node's `url` somewhere the target can reach.

## Recommended workflow

1. Develop with plain `dora build` (live resolution within your `^`/`~` ranges).
2. Before sharing or deploying: `dora build --write-lockfile`, commit the
   `*.dora-lock.yaml`.
3. In CI and on deploy targets: `dora build --locked` (and `--offline` if the
   index cache is pre-warmed).
4. Periodically: `dora hub outdated`, then `dora hub update` + review the diff.
