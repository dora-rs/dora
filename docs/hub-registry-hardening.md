# Hub Registry Hardening

This document records the decisions and limitations from the Hub registry review
(PR #4137). It is the reference for the follow-up implementation so the code,
guide, and PR description stay aligned.

## Decisions

- **Registry resolution is opt-in, and there is no default registry.** Without
  `DORA_HUB_REGISTRY_URL` (unset or blank), unbound namespaces keep using the
  configured/default git index, and nothing talks to an HTTP registry —
  including the archive fallback. Setting the variable to a registry's base URL
  opts into registry resolution for `dora build/run/validate` and the `dora hub`
  discovery commands (`search`, `info`, `outdated`, `fetch`), using the single
  predicate `ResolvedConfig::registry_enabled_for`. Shipping a project-wide
  default registry is a separate maintainer decision.
- **Read path only.** Registry account (`login`/`logout`/`token`) and write
  (`publish`/`yank`) commands are deferred to a follow-up PR; `dora hub
  publish` and `dora hub yank` keep their existing git/local index behavior.
- **Hub checkout caches are project-keyed.** Hub sources live under
  `<cache>/sources/<project-key>/...`, outside the dataflow directory to avoid
  Cargo workspace inference. Plain `git:` nodes keep their historical
  `<dataflow>/git` location.
- **The frozen wire `HubProvenance` is unchanged.** The registry archive
  checksum is stored in a separate top-level `hub_archive_sha256` lockfile map,
  not in the dora-message wire type.

## Security and reliability behavior

- Registry archive fallback is accepted only when its SHA-256 matches the
  checksum pinned in the lockfile; a missing checksum disables the fallback.
- Lockfile source URLs are revalidated before git; strict `--locked` fails when
  the index source no longer matches the pin.
- `--offline` skips the hosting-source probe and archive fallback.
- Registry responses have size limits and HTTPS registries reject downgrade
  redirects.
- Archive extraction accepts only normal/current-dir paths and regular
  files/directories, rejects unsafe entry types, limits entry count, and caps
  expanded size.
- Registry cache refreshes are serialized per package and installed through a
  staging directory, so readers see a complete old or new view.
- `source_available` verifies the pinned commit with a temporary shallow fetch,
  not `ls-remote` ref tips; quiet/null stdio avoids the pipe-buffer deadlock,
  warm project-keyed checkouts skip the network probe entirely, and builds
  without a configured registry or pinned archive checksum skip the probe.
- Artifact entries without a `platforms` list are rejected instead of matching
  every host.

## Known limitations

- The archive fallback is built from the published package subtree. A monorepo
  package that depends on its parent Cargo workspace may build from the hosting
  repository but not from the fallback archive; the failure is explicit.
- A warm cached checkout is trusted without a fresh hosting probe; this is
  intentional for availability and offline builds.
- Cross-process clone reuse of the same project remains protected by the
  project-keyed path, not a repository-wide interprocess lock.
- Windows-specific path behavior is covered by code paths and unit tests where
  possible; full Windows CI remains a nightly responsibility.

## Verification

The follow-up is validated locally with:

- `cargo fmt --all -- --check`
- clippy for `dora-cli`, `dora-hub-client`, `dora-core`, and `dora-daemon`
- `cargo test -p dora-hub-client`
- `cargo test -p dora-cli --lib`
- `dora-cli` hub-login and CLI-surface tests
- `dora-examples` hub-smoke
- an opt-in registry build, checksum-verified archive fallback, and offline
  reuse against a live package

CI PR runs intentionally skip the workspace-wide Test/E2E/contract jobs; those
remain merge-queue/nightly responsibilities. The PR description must state this
and include the local evidence.
