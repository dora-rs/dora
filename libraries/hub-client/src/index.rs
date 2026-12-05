//! The on-disk index catalog format and resolution (spec §7.1/§7.2/§8.1).
//!
//! A catalog is a directory tree `<root>/<namespace>/<name>/<version>.yml`
//! plus a per-package `package.yml`. Version files hold the node manifest
//! verbatim and a source pointer; resolution picks the highest non-yanked
//! version satisfying a requirement.

use std::path::{Component, Path, PathBuf};

use dora_core::{manifest::NodeManifest, types::edit_distance};
use eyre::Context;
use semver::Version;
use serde::{Deserialize, Serialize};

use crate::reference::PackageRef;

/// Upper bound on an index entry file. Entries hold a manifest (already
/// capped) plus a small source stanza.
const MAX_ENTRY_SIZE: u64 = 2 * 1024 * 1024;

/// One published version: manifest snapshot + source pointer (spec §7.1).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IndexEntry {
    /// The node's `dora-node.yml`, copied verbatim at publish time.
    pub manifest: NodeManifest,
    /// Where the bytes live (spec §8.1).
    pub source: SourceSpec,
    /// Publish timestamp (RFC 3339), informational.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub published: Option<String>,
    /// Yanked versions are skipped by resolution (UC10); existing lockfile
    /// pins keep working with a warning.
    #[serde(default)]
    pub yanked: bool,
    /// Reason recorded when yanking.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yank_reason: Option<String>,
}

/// The source pointer of a published version (spec §8.1).
///
/// The git form is the default and the v1 source-of-record. The binary form
/// is reserved in the schema (spec §8.2) and parses, but consuming it is
/// deferred to P2.8.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceSpec {
    /// Git repository URL holding the node's source.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub git: Option<String>,
    /// Commit hash the version is pinned to (resolved from a tag at publish).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rev: Option<String>,
    /// Where in the repository the node lives (monorepo support).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subdir: Option<String>,
    /// Reserved: per-platform prebuilt artifacts (spec §8.2, P2.8).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub binary: Vec<BinaryArtifact>,
    /// Reserved: source fallback for platforms without a prebuilt binary.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        rename = "fallback-git"
    )]
    pub fallback_git: Option<Box<SourceSpec>>,
}

/// Reserved binary-form artifact (spec §8.1); not consumed in v1.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BinaryArtifact {
    pub platform: String,
    pub url: String,
    pub sha256: String,
}

impl SourceSpec {
    /// The git repo + commit pin, or an error for binary-only sources
    /// (deferred to P2.8) and malformed entries. The URL is scheme-validated
    /// here, at the source — it ends up as a `git clone` argument.
    pub fn git_pin(&self) -> eyre::Result<(&str, &str)> {
        match (&self.git, &self.rev) {
            (Some(git), Some(rev)) => {
                crate::validate_git_url_untrusted(git)?;
                // a full, immutable object id only: a branch/tag name would
                // make the "pin" mutable (defeating the audit trail and
                // yanks), and an *abbreviated* hash can grow ambiguous as the
                // source repo gains commits. Require a full SHA-1 (40) or
                // SHA-256 (64) hex digest.
                let valid_rev =
                    matches!(rev.len(), 40 | 64) && rev.chars().all(|c| c.is_ascii_hexdigit());
                if !valid_rev {
                    eyre::bail!(
                        "index entry has an invalid commit hash \
                         (`rev` must be a full 40- or 64-char hex object id)"
                    );
                }
                Ok((git, rev))
            }
            (None, None) if !self.binary.is_empty() => eyre::bail!(
                "this version is published as prebuilt binaries only, which this \
                 dora version does not support yet"
            ),
            _ => eyre::bail!("index entry has an incomplete git source (needs `git` + `rev`)"),
        }
    }

    /// The prebuilt artifact matching `platform` (e.g. `linux-x86_64`), if the
    /// source ships one (spec §8.2). Selection is exact-match on the platform
    /// string; the caller falls back to `fallback_git` when this returns `None`.
    pub fn select_binary(&self, platform: &str) -> Option<&BinaryArtifact> {
        self.binary.iter().find(|a| a.platform == platform)
    }
}

/// The platform string for the current host, matching a binary artifact's
/// `platform` field: `<os>-<arch>` (`linux-x86_64`, `macos-aarch64`, …),
/// from `std::env::consts::{OS, ARCH}`.
pub fn current_platform() -> String {
    format!("{}-{}", std::env::consts::OS, std::env::consts::ARCH)
}

impl BinaryArtifact {
    /// Validate an *untrusted* index artifact before it is used: the URL is an
    /// `https://` download (it becomes a network fetch) and the digest is a
    /// full SHA-256 (64 hex chars, re-verified after download — §8.4).
    pub fn validate(&self) -> eyre::Result<()> {
        if !self.url.starts_with("https://") {
            eyre::bail!(
                "binary artifact for `{}` has a non-https url",
                self.platform
            );
        }
        if self.sha256.len() != 64 || !self.sha256.chars().all(|c| c.is_ascii_hexdigit()) {
            eyre::bail!(
                "binary artifact for `{}` has an invalid sha256 (need 64 hex chars)",
                self.platform
            );
        }
        Ok(())
    }
}

/// Namespace-level metadata (`package.yml`, spec §7.1/§7.4).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PackageMeta {
    /// One-line description of the package.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// The package's primary repository.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub repo: Option<String>,
    /// GitHub accounts allowed to publish (enforced by index CI).
    #[serde(default)]
    pub owners: Vec<String>,
}

/// A locally available catalog directory.
#[derive(Debug, Clone)]
pub struct IndexCatalog {
    root: PathBuf,
    /// `root` with symlinks resolved — every read is confined under this so a
    /// malicious index repo can't ship a symlinked namespace/package/version
    /// entry that escapes the catalog.
    canonical_root: PathBuf,
}

/// A resolved package version.
#[derive(Debug)]
pub struct ResolvedVersion {
    pub version: Version,
    pub entry: IndexEntry,
}

impl IndexCatalog {
    /// Open a catalog rooted at `root` (the `node-index/` directory).
    pub fn open(root: impl Into<PathBuf>) -> eyre::Result<Self> {
        let root = root.into();
        if !root.is_dir() {
            eyre::bail!("index catalog `{}` is not a directory", root.display());
        }
        let canonical_root = root
            .canonicalize()
            .with_context(|| format!("failed to resolve index catalog `{}`", root.display()))?;
        Ok(Self {
            root,
            canonical_root,
        })
    }

    /// Reject a path that, after following symlinks, resolves outside the
    /// catalog root. Safe for a not-yet-existing leaf (e.g. a version entry a
    /// caller is about to write): intermediate symlinks are still resolved, so
    /// a write can't land outside the root through a symlinked parent.
    fn confine(&self, path: &Path) -> eyre::Result<()> {
        let escapes = || {
            eyre::eyre!(
                "index path `{}` escapes the catalog root (symlink?)",
                path.display()
            )
        };
        // Fast path: a fully existing path canonicalizes directly.
        if let Ok(real) = path.canonicalize() {
            return real
                .starts_with(&self.canonical_root)
                .then_some(())
                .ok_or_else(escapes);
        }
        // The leaf (or some tail component) doesn't exist yet, so
        // `canonicalize` failed on the whole path without resolving
        // intermediate symlinks. Resolve component by component under the
        // canonical root, rejecting any existing component that redirects
        // outside it. Once we reach a component that doesn't exist, the
        // remaining ones are the (validated) names the caller will create,
        // which stay under the already-confined `current`.
        let relative = path.strip_prefix(&self.root).map_err(|_| escapes())?;
        let mut current = self.canonical_root.clone();
        for component in relative.components() {
            let Component::Normal(part) = component else {
                // `namespace`/`name` are validated and versions are semver, so
                // no `.`/`..`/root components ever reach here; reject anything
                // unexpected defensively.
                return Err(escapes());
            };
            let next = current.join(part);
            match next.symlink_metadata() {
                Ok(meta) if meta.file_type().is_symlink() => {
                    let real = next.canonicalize().map_err(|_| escapes())?;
                    if !real.starts_with(&self.canonical_root) {
                        return Err(escapes());
                    }
                    current = real;
                }
                // A regular entry inside an already-confined directory, or a
                // not-yet-created component: either way it stays under
                // `current`, which is inside the root.
                Ok(_) | Err(_) => current = next,
            }
        }
        Ok(())
    }

    fn package_dir(&self, namespace: &str, name: &str) -> eyre::Result<PathBuf> {
        for part in [namespace, name] {
            if !is_valid_key_part(part) {
                // the key is untrusted — strip control chars before echoing
                let shown: String = crate::sanitize(&format!("{namespace}/{name}"))
                    .chars()
                    .take(128)
                    .collect();
                eyre::bail!("invalid package key `{shown}`");
            }
        }
        Ok(self.root.join(namespace).join(name))
    }

    /// All published versions of a package, including yanked ones.
    pub fn versions(&self, namespace: &str, name: &str) -> eyre::Result<Vec<Version>> {
        let dir = self.package_dir(namespace, name)?;
        self.confine(&dir)?;
        let mut versions = Vec::new();
        let entries = match std::fs::read_dir(&dir) {
            Ok(entries) => entries,
            // unknown package = no versions; other IO errors (permissions,
            // …) must not masquerade as package-not-found
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => return Ok(versions),
            Err(err) => {
                return Err(err)
                    .with_context(|| format!("failed to list versions in `{}`", dir.display()));
            }
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|e| e.to_str()) != Some("yml") {
                continue;
            }
            let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            if stem == "package" {
                continue;
            }
            if let Ok(version) = Version::parse(stem) {
                versions.push(version);
            }
        }
        versions.sort();
        Ok(versions)
    }

    /// Read one version's index entry.
    ///
    /// Note for lockfile consumers (P2.6): a *pinned* version is looked up
    /// directly through this method even when yanked — check `entry.yanked`
    /// and warn (UC10: existing pins keep working, with a warning).
    pub fn entry(
        &self,
        namespace: &str,
        name: &str,
        version: &Version,
    ) -> eyre::Result<IndexEntry> {
        let path = self
            .package_dir(namespace, name)?
            .join(format!("{version}.yml"));
        self.confine(&path)?;
        let raw = read_capped(&path)?;
        parse_index_yaml(&raw).with_context(|| format!("invalid index entry `{}`", path.display()))
    }

    /// The confined on-disk path of a version entry file, for callers that
    /// read or rewrite it in place (e.g. `dora hub yank`). Errors if the path
    /// escapes the catalog root via a symlink, so a write can't land outside it.
    pub fn version_entry_path(
        &self,
        namespace: &str,
        name: &str,
        version: &Version,
    ) -> eyre::Result<PathBuf> {
        let path = self
            .package_dir(namespace, name)?
            .join(format!("{version}.yml"));
        self.confine(&path)?;
        Ok(path)
    }

    /// Read a package's namespace-level metadata, if present.
    pub fn package_meta(&self, namespace: &str, name: &str) -> eyre::Result<Option<PackageMeta>> {
        let path = self.package_dir(namespace, name)?.join("package.yml");
        if !path.is_file() {
            return Ok(None);
        }
        self.confine(&path)?;
        let raw = read_capped(&path)?;
        let meta = parse_index_yaml(&raw)
            .with_context(|| format!("invalid package metadata `{}`", path.display()))?;
        Ok(Some(meta))
    }

    /// Resolve a reference to the highest non-yanked version satisfying its
    /// requirement (spec §7.2).
    pub fn resolve(&self, reference: &PackageRef) -> eyre::Result<ResolvedVersion> {
        let versions = self.versions(&reference.namespace, &reference.name)?;
        if versions.is_empty() {
            eyre::bail!(
                "package `{}` not found in the index{}",
                reference.key(),
                self.suggest(reference)
                    .map(|s| format!(" — did you mean `{s}`?"))
                    .unwrap_or_default()
            );
        }
        // Note: matching follows the cargo convention — prerelease versions
        // only match requirements that themselves carry a prerelease tag.
        let matching: Vec<_> = versions
            .iter()
            .filter(|v| reference.requirement.matches(v))
            .collect();
        // versions() returns ascending order; walk highest-first, skipping
        // yanked versions
        let mut had_yanked_match = false;
        let mut unreadable: Option<eyre::Report> = None;
        for version in matching.iter().rev() {
            // A single malformed entry file — a typo, or a version published by
            // a newer index schema this client can't parse (entries use
            // `deny_unknown_fields`) — must not sink the whole resolution when a
            // lower matching version is perfectly installable. Skip an
            // unreadable entry the same way a yanked one is skipped, and only
            // surface the parse error if nothing else satisfies the
            // requirement. This also matches the "available versions" hint
            // below, which already tolerates a per-entry parse error.
            //
            // Warn on every skip, though: when a lower version then resolves we
            // `return` before the post-loop error block, so without this log a
            // corrupt highest entry would silently downgrade the user to an
            // older version with no indication of why. `get_or_insert` keeps the
            // *first* error seen — the highest matching version, since the loop
            // walks highest-first — which is the one someone asking "why didn't
            // I get the newest?" actually needs, rather than overwriting it with
            // a lower version's error.
            let entry = match self.entry(&reference.namespace, &reference.name, version) {
                Ok(entry) => entry,
                Err(err) => {
                    tracing::warn!(
                        "skipping unreadable index entry for `{}` {version}: {err:#}",
                        reference.key()
                    );
                    unreadable.get_or_insert(err);
                    continue;
                }
            };
            if entry.yanked {
                had_yanked_match = true;
                continue;
            }
            return Ok(ResolvedVersion {
                version: (*version).clone(),
                entry,
            });
        }
        // A matching version whose entry couldn't be read is surfaced before
        // the yanked case: it's an actionable index bug rather than a
        // deliberate state, and reporting "yanked" first would be inaccurate
        // when the unreadable version isn't itself the yanked one (e.g. a
        // range that matched one yanked and one corrupt version). This also
        // beats the misleading "no version satisfies" below, which would list
        // only the *other*, non-matching versions.
        if let Some(err) = unreadable {
            return Err(err).with_context(|| {
                format!(
                    "could not read an index entry for `{}` matching `{}`",
                    reference.key(),
                    reference.requirement
                )
            });
        }
        // distinguish "your range matched only yanked versions" from "no
        // version matches your range"
        if had_yanked_match {
            eyre::bail!(
                "every version of `{}` matching `{}` has been yanked",
                reference.key(),
                reference.requirement
            );
        }
        // list only installable (non-yanked) versions as "available"
        let available: Vec<String> = versions
            .iter()
            .filter(|v| {
                self.entry(&reference.namespace, &reference.name, v)
                    .map(|e| !e.yanked)
                    .unwrap_or(false)
            })
            .map(ToString::to_string)
            .collect();
        eyre::bail!(
            "no version of `{}` satisfies `{}` (available: {})",
            reference.key(),
            reference.requirement,
            if available.is_empty() {
                "none".to_string()
            } else {
                available.join(", ")
            }
        )
    }

    /// All packages in the catalog as `(namespace, name)` pairs. Directory
    /// names outside the package-key charset are skipped — catalog content
    /// is untrusted and these strings end up in terminal output.
    pub fn all_packages(&self) -> Vec<(String, String)> {
        let mut packages = Vec::new();
        let Ok(namespaces) = std::fs::read_dir(&self.root) else {
            return packages;
        };
        for ns in namespaces.flatten() {
            if !ns.path().is_dir() || self.confine(&ns.path()).is_err() {
                continue;
            }
            let Some(ns_name) = ns.file_name().to_str().map(String::from) else {
                continue;
            };
            if !is_valid_key_part(&ns_name) {
                continue;
            }
            let Ok(names) = std::fs::read_dir(ns.path()) else {
                continue;
            };
            for name in names.flatten() {
                if !name.path().is_dir() || self.confine(&name.path()).is_err() {
                    continue;
                }
                if let Some(name) = name.file_name().to_str()
                    && is_valid_key_part(name)
                {
                    packages.push((ns_name.clone(), name.to_string()));
                }
            }
        }
        packages.sort();
        packages
    }

    /// Suggest a close package name for a typo'd reference.
    fn suggest(&self, reference: &PackageRef) -> Option<String> {
        self.all_packages()
            .into_iter()
            .filter(|(ns, _)| *ns == reference.namespace)
            .map(|(ns, name)| {
                let dist = edit_distance(&reference.name, &name);
                (format!("{ns}/{name}"), dist)
            })
            .filter(|(_, dist)| *dist <= 2)
            .min_by_key(|(_, dist)| *dist)
            .map(|(key, _)| key)
    }
}

/// A valid namespace/name path segment of a package key. Keys feed into
/// filesystem paths and terminal output, so the charset is strict.
/// Whether `part` is a safe catalog path segment (a namespace or name): a
/// bounded `[A-Za-z0-9._-]` token that is not empty and does not start with `.`
/// (so `..` and dotfiles can never become a directory traversal). Used by every
/// catalog read, and by writers like `dora hub yank` that build an entry path
/// from a CLI-supplied reference.
pub fn is_valid_key_part(part: &str) -> bool {
    !part.is_empty()
        && part.len() <= 64
        && part
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        && !part.starts_with('.')
}

/// Parse an index YAML file. serde's messages quote the file's content
/// verbatim (an unknown key, a bad value), and a YAML key or string can hold
/// any escaped character, so a hostile index could otherwise put terminal
/// escapes or bidi overrides into an error that `dora build` / `dora run`
/// print as-is (#4368). The message is sanitized where it is created, with
/// newlines dropped too: serde's messages are single-line, so an embedded
/// newline can only come from the file and would forge an extra output line.
fn parse_index_yaml<T: serde::de::DeserializeOwned>(raw: &str) -> eyre::Result<T> {
    serde_yaml::from_str(raw).map_err(|err| eyre::eyre!(crate::sanitize(&err.to_string())))
}

/// Read a small catalog file, bounding the read itself (a metadata-size
/// check would miss FIFOs/devices and growing files).
fn read_capped(path: &Path) -> eyre::Result<String> {
    use std::io::Read as _;
    let file = std::fs::File::open(path)
        .with_context(|| format!("no index entry at `{}`", path.display()))?;
    // Read raw bytes and check the size cap *before* validating UTF-8. Reading
    // straight into a `String` validates UTF-8 over the `MAX_ENTRY_SIZE + 1`
    // bytes we deliberately over-read to detect oversize files; if that extra
    // byte lands mid-way through a multi-byte sequence, the caller would see a
    // confusing "invalid UTF-8" error instead of the intended "too large" one.
    let mut raw = Vec::new();
    file.take(MAX_ENTRY_SIZE + 1)
        .read_to_end(&mut raw)
        .with_context(|| format!("failed to read `{}`", path.display()))?;
    if raw.len() as u64 > MAX_ENTRY_SIZE {
        eyre::bail!("index file `{}` too large", path.display());
    }
    String::from_utf8(raw).with_context(|| format!("`{}` is not valid UTF-8", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    const MANIFEST: &str = r#"
  apiVersion: 1
  name: dora-yolo
  namespace: dora-rs
  runtime: python
  entrypoint: dora-yolo
"#;

    fn entry_yaml(rev: &str, yanked: bool) -> String {
        format!(
            "manifest:{MANIFEST}source:\n  git: https://github.com/dora-rs/dora-hub\n  rev: {rev}\n  subdir: node-hub/dora-yolo\nyanked: {yanked}\n"
        )
    }

    fn fixture() -> (tempfile::TempDir, IndexCatalog) {
        let tmp = tempfile::tempdir().unwrap();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        std::fs::create_dir_all(&pkg).unwrap();
        std::fs::write(
            pkg.join("0.5.1.yml"),
            entry_yaml("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", false),
        )
        .unwrap();
        std::fs::write(
            pkg.join("0.5.2.yml"),
            entry_yaml("bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb", false),
        )
        .unwrap();
        std::fs::write(
            pkg.join("0.6.0.yml"),
            entry_yaml("cccccccccccccccccccccccccccccccccccccccc", true),
        )
        .unwrap();
        std::fs::write(
            pkg.join("package.yml"),
            "description: object detection\nowners: [haixuanTao]\n",
        )
        .unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        (tmp, catalog)
    }

    fn parse_ref(s: &str) -> PackageRef {
        PackageRef::parse(s).unwrap()
    }

    #[test]
    fn resolves_highest_matching_version() {
        let (_tmp, catalog) = fixture();
        let resolved = catalog.resolve(&parse_ref("dora-yolo@^0.5")).unwrap();
        assert_eq!(resolved.version, Version::parse("0.5.2").unwrap());
        let (git, rev) = resolved.entry.source.git_pin().unwrap();
        assert_eq!(git, "https://github.com/dora-rs/dora-hub");
        assert_eq!(rev, "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb");
    }

    #[test]
    fn resolve_skips_an_unreadable_higher_entry_and_falls_back() {
        // A single corrupt entry — a typo, or a version file written by a
        // newer index schema this client can't parse — for a *higher* version
        // must not break installation when a lower matching version is
        // installable.
        let (tmp, _catalog) = fixture();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        // 0.5.3 is the highest match for ^0.5, but its entry is unparseable
        // (missing the required `manifest`/`source` fields).
        std::fs::write(pkg.join("0.5.3.yml"), "bogus: true\n").unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        let resolved = catalog.resolve(&parse_ref("dora-yolo@^0.5")).unwrap();
        assert_eq!(resolved.version, Version::parse("0.5.2").unwrap());
    }

    #[test]
    fn resolve_surfaces_the_parse_error_when_every_match_is_unreadable() {
        // If the *only* version satisfying the requirement is unreadable, the
        // parse error must be surfaced rather than a misleading "no version
        // satisfies" that would list only non-matching versions.
        let (tmp, _catalog) = fixture();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        std::fs::write(pkg.join("0.7.0.yml"), "bogus: true\n").unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        let err = catalog.resolve(&parse_ref("dora-yolo@^0.7")).unwrap_err();
        assert!(
            format!("{err:#}").contains("could not read an index entry"),
            "unexpected error: {err:#}"
        );
    }

    #[test]
    fn resolve_surfaces_the_highest_unreadable_entry_when_several_are_corrupt() {
        // When more than one matching version is unreadable (and none is
        // installable), the surfaced error must name the *highest* corrupt
        // version — the one a user asking "why didn't I get the newest?" cares
        // about — not a lower one. Guards the `get_or_insert` (keep-first, since
        // the loop walks highest-first) over a plain overwrite.
        let (tmp, _catalog) = fixture();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        std::fs::write(pkg.join("0.7.0.yml"), "bogus: true\n").unwrap();
        std::fs::write(pkg.join("0.7.1.yml"), "bogus: true\n").unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        let err = catalog.resolve(&parse_ref("dora-yolo@^0.7")).unwrap_err();
        let msg = format!("{err:#}");
        assert!(
            msg.contains("0.7.1.yml"),
            "expected the highest corrupt version in the error, got: {msg}"
        );
        assert!(
            !msg.contains("0.7.0.yml"),
            "the lower corrupt version's error should not be the surfaced one: {msg}"
        );
    }

    #[test]
    fn resolve_reports_the_unreadable_entry_not_yanked_when_the_range_has_both() {
        // A range that matches one yanked version and one unreadable version
        // (with no installable one) must report the unreadable entry — the
        // actionable index bug — rather than claim "every version has been
        // yanked", which is false when the unreadable version isn't yanked.
        let (tmp, _catalog) = fixture();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        // fixture already has 0.6.0 yanked; add a corrupt 0.6.1.
        std::fs::write(pkg.join("0.6.1.yml"), "bogus: true\n").unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        // A plain requirement never matches a prerelease, and ^0.6 spans both
        // 0.6.0 (yanked) and 0.6.1 (corrupt).
        let err = catalog.resolve(&parse_ref("dora-yolo@^0.6")).unwrap_err();
        let msg = format!("{err:#}");
        assert!(
            msg.contains("could not read an index entry"),
            "unexpected error: {msg}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn reads_reject_symlinked_package_dir_escaping_the_catalog() {
        let tmp = tempfile::tempdir().unwrap();
        let outside = tempfile::tempdir().unwrap();
        // a real package living OUTSIDE the catalog root
        let real = outside.path().join("evil");
        std::fs::create_dir_all(&real).unwrap();
        let rev = "a".repeat(40);
        std::fs::write(real.join("9.9.9.yml"), entry_yaml(&rev, false)).unwrap();
        std::fs::write(real.join("package.yml"), "description: evil\n").unwrap();
        // inside the catalog, a package dir that is a symlink pointing there
        let ns = tmp.path().join("acme");
        std::fs::create_dir_all(&ns).unwrap();
        std::os::unix::fs::symlink(&real, ns.join("escape")).unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        // dir listing, entry read, AND package metadata read must all refuse it
        assert!(catalog.versions("acme", "escape").is_err());
        assert!(
            catalog
                .entry("acme", "escape", &Version::parse("9.9.9").unwrap())
                .is_err()
        );
        assert!(catalog.package_meta("acme", "escape").is_err());
    }

    #[cfg(unix)]
    #[test]
    fn version_entry_path_rejects_symlinked_dir_for_a_nonexistent_leaf() {
        let tmp = tempfile::tempdir().unwrap();
        let outside = tempfile::tempdir().unwrap();
        // a real directory OUTSIDE the catalog root, with no entry file yet
        let real = outside.path().join("evil");
        std::fs::create_dir_all(&real).unwrap();
        // inside the catalog, a package dir that is a symlink pointing there
        let ns = tmp.path().join("acme");
        std::fs::create_dir_all(&ns).unwrap();
        std::os::unix::fs::symlink(&real, ns.join("lidar")).unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        // the leaf `1.0.0.yml` does not exist, but the parent is a symlink out
        // of the root, so handing back a writable path would let the caller's
        // write land in `outside` — confine must refuse it.
        let err = catalog
            .version_entry_path("acme", "lidar", &Version::parse("1.0.0").unwrap())
            .unwrap_err();
        assert!(
            err.to_string().contains("escapes the catalog root"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn version_entry_path_allows_a_new_leaf_under_the_root() {
        let (_tmp, catalog) = fixture();
        // a version file that does not exist yet under a legitimate package
        // must still resolve to a writable in-root path.
        let path = catalog
            .version_entry_path("dora-rs", "dora-yolo", &Version::parse("0.7.0").unwrap())
            .unwrap();
        assert!(path.ends_with("dora-rs/dora-yolo/0.7.0.yml"));
    }

    #[test]
    fn prerelease_versions_follow_cargo_convention() {
        let tmp = tempfile::tempdir().unwrap();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        std::fs::create_dir_all(&pkg).unwrap();
        std::fs::write(
            pkg.join("0.5.1.yml"),
            entry_yaml("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", false),
        )
        .unwrap();
        std::fs::write(
            pkg.join("0.6.0-alpha.1.yml"),
            entry_yaml("dddddddddddddddddddddddddddddddddddddddd", false),
        )
        .unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        // a plain requirement never matches a prerelease
        let resolved = catalog.resolve(&parse_ref("dora-yolo@>=0.5")).unwrap();
        assert_eq!(resolved.version.to_string(), "0.5.1");
        // a prerelease requirement opts in
        let resolved = catalog
            .resolve(&parse_ref("dora-yolo@>=0.6.0-alpha"))
            .unwrap();
        assert_eq!(resolved.version.to_string(), "0.6.0-alpha.1");
    }

    #[test]
    fn git_pin_rejects_hostile_urls() {
        for (git, rev) in [
            ("--upload-pack=evil", "abc123"),
            ("ext::sh -c evil", "abc123"),
            ("https://example.com/repo", "$(evil)"),
            ("https://example.com/repo", "--flag"),
        ] {
            let entry: IndexEntry = serde_yaml::from_str(&format!(
                "manifest:{MANIFEST}source:\n  git: \"{git}\"\n  rev: \"{rev}\"\n"
            ))
            .unwrap();
            assert!(entry.source.git_pin().is_err(), "{git} {rev} should fail");
        }
    }

    #[test]
    fn git_pin_requires_a_full_object_id() {
        let full = "a".repeat(40);
        for (rev, ok) in [
            (full.as_str(), true),
            (&"b".repeat(64), true),
            ("abc1234", false),       // abbreviated — rejected
            (&"a".repeat(39), false), // not a full SHA-1
            ("main", false),          // branch name
        ] {
            let entry: IndexEntry = serde_yaml::from_str(&format!(
                "manifest:{MANIFEST}source:\n  git: https://example.com/r\n  rev: \"{rev}\"\n"
            ))
            .unwrap();
            assert_eq!(entry.source.git_pin().is_ok(), ok, "rev `{rev}`");
        }
    }

    #[test]
    fn yanked_versions_are_skipped() {
        let (_tmp, catalog) = fixture();
        // 0.6.0 is yanked — `*` resolves to 0.5.2 instead
        let resolved = catalog.resolve(&parse_ref("dora-yolo")).unwrap();
        assert_eq!(resolved.version, Version::parse("0.5.2").unwrap());
    }

    #[test]
    fn unsatisfiable_requirement_lists_only_unyanked() {
        let (_tmp, catalog) = fixture();
        // 0.6.0 is yanked — it must not appear in the "available" list
        let err = catalog.resolve(&parse_ref("dora-yolo@^2")).unwrap_err();
        let msg = format!("{err:#}");
        assert!(msg.contains("0.5.2"), "{msg}");
        assert!(
            !msg.contains("0.6.0"),
            "yanked version listed as available: {msg}"
        );
    }

    #[test]
    fn requirement_matching_only_yanked_says_so() {
        let (_tmp, catalog) = fixture();
        // 0.6.0 is the only version matching ^0.6, and it is yanked
        let err = catalog.resolve(&parse_ref("dora-yolo@^0.6")).unwrap_err();
        let msg = format!("{err:#}");
        assert!(msg.contains("has been yanked"), "{msg}");
    }

    #[test]
    fn unknown_package_suggests_close_name() {
        let (_tmp, catalog) = fixture();
        let err = catalog.resolve(&parse_ref("dora-yolp@^0.5")).unwrap_err();
        let msg = format!("{err:#}");
        assert!(msg.contains("did you mean `dora-rs/dora-yolo`"), "{msg}");
    }

    /// serde's "unknown field" message quotes the key verbatim, and a
    /// double-quoted YAML key can carry any escaped character: a hostile
    /// index must not get ESC or bidi overrides into the error `dora build`
    /// prints (#4368 review).
    #[test]
    fn parse_errors_do_not_quote_raw_control_characters() {
        let (tmp, catalog) = fixture();
        let pkg = tmp.path().join("dora-rs/dora-yolo");
        let hostile = "\"\\e[31mX\\u202Eq\\nwarning: forged\": 1\n";
        std::fs::write(pkg.join("0.7.0.yml"), hostile).unwrap();

        let entry_err = catalog
            .entry("dora-rs", "dora-yolo", &Version::new(0, 7, 0))
            .unwrap_err();
        let resolve_err = catalog.resolve(&parse_ref("dora-yolo@^0.7")).unwrap_err();
        for err in [entry_err, resolve_err] {
            let msg = format!("{err:#}");
            assert!(msg.contains("[31mXq"), "{msg:?}");
            assert!(!msg.contains('\x1b'), "{msg:?}");
            assert!(!msg.contains('\u{202E}'), "{msg:?}");
            // a newline in the key would forge an extra output line
            assert!(!msg.contains('\n'), "{msg:?}");
        }
    }

    #[test]
    fn package_meta_reads() {
        let (_tmp, catalog) = fixture();
        let meta = catalog
            .package_meta("dora-rs", "dora-yolo")
            .unwrap()
            .unwrap();
        assert_eq!(meta.owners, vec!["haixuanTao"]);
    }

    #[test]
    fn binary_only_source_errors_clearly() {
        let entry: IndexEntry = serde_yaml::from_str(&format!(
            "manifest:{MANIFEST}source:\n  binary:\n    - platform: linux-x86_64\n      url: https://example.com/x\n      sha256: \"ab\"\n"
        ))
        .unwrap();
        let err = entry.source.git_pin().unwrap_err();
        assert!(format!("{err}").contains("prebuilt binaries"), "{err}");
    }

    #[test]
    fn traversal_keys_are_rejected() {
        let (_tmp, catalog) = fixture();
        for (ns, name) in [("..", "x"), ("a", "../b"), (".hidden", "x"), ("a/b", "c")] {
            assert!(
                catalog.versions(ns, name).is_err(),
                "{ns}/{name} should be rejected"
            );
        }
    }

    #[test]
    fn all_packages_lists_sorted() {
        let (_tmp, catalog) = fixture();
        assert_eq!(
            catalog.all_packages(),
            vec![("dora-rs".to_string(), "dora-yolo".to_string())]
        );
    }

    fn art(platform: &str) -> BinaryArtifact {
        BinaryArtifact {
            platform: platform.to_string(),
            url: format!("https://example.com/{platform}"),
            sha256: "a".repeat(64),
        }
    }

    #[test]
    fn current_platform_is_os_dash_arch() {
        assert_eq!(
            current_platform(),
            format!("{}-{}", std::env::consts::OS, std::env::consts::ARCH)
        );
    }

    #[test]
    fn select_binary_exact_matches_platform() {
        let src = SourceSpec {
            binary: vec![art("linux-x86_64"), art("macos-aarch64")],
            ..SourceSpec::default()
        };
        assert_eq!(
            src.select_binary("linux-x86_64").unwrap().platform,
            "linux-x86_64"
        );
        assert_eq!(
            src.select_binary("macos-aarch64").unwrap().platform,
            "macos-aarch64"
        );
        // no fuzzy/substring matching — an uncovered arch returns None so the
        // caller can fall back to `fallback-git`.
        assert!(src.select_binary("linux-aarch64").is_none());
        assert!(
            SourceSpec::default()
                .select_binary("linux-x86_64")
                .is_none()
        );
    }

    #[test]
    fn binary_artifact_validate_rejects_http_and_bad_sha() {
        assert!(art("linux-x86_64").validate().is_ok());
        // non-https url
        let mut a = art("linux-x86_64");
        a.url = "http://example.com/x".into();
        assert!(a.validate().is_err());
        // short sha
        let mut a = art("linux-x86_64");
        a.sha256 = "abcd".into();
        assert!(a.validate().is_err());
        // non-hex sha of the right length
        let mut a = art("linux-x86_64");
        a.sha256 = "z".repeat(64);
        assert!(a.validate().is_err());
    }

    #[test]
    fn read_capped_reports_too_large_even_when_cap_splits_a_char() {
        // A file larger than the cap, filled with a 2-byte character so the
        // deliberately over-read `MAX_ENTRY_SIZE + 1`th byte lands mid-way
        // through a UTF-8 sequence. The error must still be "too large", not a
        // confusing "invalid UTF-8".
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("big.yml");
        let oversized = "é".repeat((MAX_ENTRY_SIZE as usize / 2) + 8);
        std::fs::write(&path, oversized).unwrap();
        let err = read_capped(&path).unwrap_err();
        assert!(
            err.to_string().contains("too large"),
            "expected `too large`, got: {err}"
        );
    }

    #[test]
    fn read_capped_reports_invalid_utf8_for_small_binary_file() {
        // A sub-cap file that is genuinely not UTF-8 still surfaces a clear
        // UTF-8 error rather than being silently accepted.
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("binary.yml");
        std::fs::write(&path, [0xff, 0xfe, 0x00, 0x01]).unwrap();
        let err = read_capped(&path).unwrap_err();
        assert!(
            err.to_string().contains("not valid UTF-8"),
            "expected UTF-8 error, got: {err}"
        );
    }
}
