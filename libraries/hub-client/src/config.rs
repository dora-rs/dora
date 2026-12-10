//! Multi-index configuration and namespace binding (spec §7.3).
//!
//! `hub.toml` in the platform config directory (`$XDG_CONFIG_HOME/dora`, by
//! default `~/.config/dora`, on Linux; `~/Library/Application Support/dora` on
//! macOS; `%APPDATA%\dora` on Windows) declares `[[index]]` entries. **A namespace
//! resolves against exactly one index**: explicit `namespaces` bindings win,
//! the official index carries every unbound namespace, and a namespace bound
//! by two entries is a configuration error — there is no search order to
//! race, which makes dependency-confusion attacks structurally impossible.

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use eyre::Context;
use serde::Deserialize;

use crate::{OFFICIAL_INDEX_ALIAS, OFFICIAL_INDEX_GIT, OFFICIAL_INDEX_PATH, OFFICIAL_NAMESPACE};

/// Parsed `hub.toml`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HubConfig {
    #[serde(default, rename = "index")]
    pub indexes: Vec<IndexConfig>,
}

/// One `[[index]]` entry.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IndexConfig {
    /// Short name; also the cache directory name for git indexes.
    pub alias: String,
    /// Git repository holding the catalog (remote indexes).
    #[serde(default)]
    pub git: Option<String>,
    /// For git indexes: catalog directory within the repository
    /// (default `node-index`). For local indexes: the catalog directory
    /// itself — relative paths resolve against the config file location.
    #[serde(default)]
    pub path: Option<String>,
    /// Namespaces bound exclusively to this index. Empty = this index only
    /// serves as the official default (valid for the `official` alias).
    #[serde(default)]
    pub namespaces: Vec<String>,
}

impl IndexConfig {
    /// The implicit official index entry (spec §7.3: a missing config file
    /// means `official` only).
    pub fn official() -> Self {
        Self {
            alias: OFFICIAL_INDEX_ALIAS.into(),
            git: Some(OFFICIAL_INDEX_GIT.into()),
            path: Some(OFFICIAL_INDEX_PATH.into()),
            namespaces: Vec::new(),
        }
    }

    /// Whether this entry is the official index. Aliases are case-insensitive
    /// identities (see the duplicate check in [`ResolvedConfig::new`]), so an
    /// `Official` entry overrides the official location just like `official`.
    pub(crate) fn is_official(&self) -> bool {
        self.alias.eq_ignore_ascii_case(OFFICIAL_INDEX_ALIAS)
    }

    /// Whether this entry points at a local directory instead of a git repo.
    pub fn is_local(&self) -> bool {
        self.git.is_none()
    }

    /// For local indexes: the catalog directory, resolved against the
    /// directory the config file lives in.
    pub fn local_catalog_dir(&self, config_dir: &Path) -> eyre::Result<PathBuf> {
        let path = self
            .path
            .as_deref()
            .ok_or_else(|| eyre::eyre!("index `{}` has neither `git` nor `path`", self.alias))?;
        let path = Path::new(path);
        Ok(if path.is_absolute() {
            path.to_path_buf()
        } else {
            config_dir.join(path)
        })
    }
}

/// Validated configuration: every namespace maps to exactly one index.
#[derive(Debug, Clone)]
pub struct ResolvedConfig {
    /// All configured indexes, official included.
    pub indexes: Vec<IndexConfig>,
    /// Directory the config was loaded from (base for relative `path =`).
    pub config_dir: PathBuf,
    bindings: BTreeMap<String, usize>,
    default_index: usize,
    /// Whether the user explicitly configured an `official` index (e.g. an
    /// enterprise mirror). When false, unbound namespaces use the HTTP
    /// registry instead of the legacy official git index.
    official_explicit: bool,
    /// Whether the user configured any `[[index]]` entries at all.
    explicit_indexes: bool,
}

impl ResolvedConfig {
    /// Build from parsed entries, enforcing the binding rules.
    pub fn new(mut indexes: Vec<IndexConfig>, config_dir: PathBuf) -> eyre::Result<Self> {
        // Remember whether `official` was explicit before injecting the
        // default: an explicit official entry opts out of the HTTP registry
        // for unbound namespaces (enterprise mirror / air-gapped use).
        let explicit_indexes = !indexes.is_empty();
        let official_explicit = indexes.iter().any(|i| i.alias == OFFICIAL_INDEX_ALIAS);
        // the official index is always present; an explicit `official` alias
        // entry may override its location (e.g. an enterprise mirror)
        if !indexes.iter().any(IndexConfig::is_official) {
            indexes.push(IndexConfig::official());
        }
        let mut bindings = BTreeMap::new();
        let mut seen_aliases = BTreeMap::new();
        for (idx, index) in indexes.iter().enumerate() {
            validate_index_entry(index)?;
            // case-insensitive: aliases become cache directory names, and
            // `acme`/`ACME` would silently share one clone on macOS/Windows
            if let Some(previous) = seen_aliases.insert(index.alias.to_ascii_lowercase(), idx) {
                eyre::bail!(
                    "duplicate index alias `{}` (entries {} and {idx})",
                    index.alias,
                    previous
                );
            }
            for namespace in &index.namespaces {
                // the official namespace always resolves against the official
                // index — a non-official entry binding it would silently shadow
                // the official source (dependency confusion), so reject it
                if namespace == OFFICIAL_NAMESPACE && !index.is_official() {
                    eyre::bail!(
                        "index `{}` cannot bind the official namespace \
                         `{OFFICIAL_NAMESPACE}` — it always resolves against the \
                         official index",
                        index.alias
                    );
                }
                if let Some(previous) = bindings.insert(namespace.clone(), idx) {
                    eyre::bail!(
                        "namespace `{namespace}` is bound by two indexes \
                         (`{}` and `{}`) — a namespace resolves against \
                         exactly one index",
                        indexes[previous].alias,
                        index.alias
                    );
                }
            }
        }
        let default_index = indexes
            .iter()
            .position(IndexConfig::is_official)
            .expect("official index inserted above");
        Ok(Self {
            indexes,
            config_dir,
            bindings,
            default_index,
            official_explicit,
            explicit_indexes,
        })
    }

    /// Load from the conventional location (`<config_dir>/dora/hub.toml`),
    /// falling back to official-only when the file does not exist. The
    /// `DORA_HUB_CONFIG` environment variable overrides the location
    /// (integration tests, hermetic CI); unlike the default location, the
    /// file it names must exist.
    pub fn load_default() -> eyre::Result<Self> {
        if let Some(path) = std::env::var_os("DORA_HUB_CONFIG") {
            return Self::load_override(Path::new(&path));
        }
        Self::load_default_in(dirs::config_dir(), linux_path_to_check(dirs::home_dir()))
    }

    /// Load the file named by `DORA_HUB_CONFIG`. An explicit override that
    /// names no file (a typo, an empty value, a file not created yet) is an
    /// error rather than official-only: falling back would silently drop the
    /// namespace bindings the override was meant to apply, so a bound
    /// namespace would resolve against the official index instead. Anything
    /// readable is accepted, so `/dev/null` still means official-only.
    fn load_override(path: &Path) -> eyre::Result<Self> {
        let raw = std::fs::read_to_string(path).with_context(|| {
            format!(
                "failed to read `{}` named by DORA_HUB_CONFIG; \
                 point it at an existing hub.toml or unset it",
                path.display()
            )
        })?;
        Self::parse(path, &raw)
    }

    /// [`Self::load_default`] past the `DORA_HUB_CONFIG` override, with the
    /// platform config directory and the Linux path to check passed in (tests
    /// use a temp dir).
    fn load_default_in(
        config_dir: Option<PathBuf>,
        linux_path: Option<PathBuf>,
    ) -> eyre::Result<Self> {
        let Some(config_dir) = config_dir else {
            return Self::new(Vec::new(), PathBuf::from("."));
        };
        let path = config_dir.join("dora").join("hub.toml");
        if !path.is_file() {
            ensure_not_misplaced(&path, linux_path.as_deref())?;
        }
        Self::load_from(&path)
    }

    /// Load from an explicit config file path (missing file = official only).
    ///
    /// Only a path with nothing at it (or under a parent that is not a
    /// directory) counts as missing. A file that exists but cannot be read
    /// (permissions, a directory, a dangling symlink) is an error, since
    /// treating it as absent would drop its namespace bindings without a word.
    pub fn load_from(path: &Path) -> eyre::Result<Self> {
        let raw = match std::fs::read_to_string(path) {
            Err(err)
                if matches!(
                    err.kind(),
                    std::io::ErrorKind::NotFound | std::io::ErrorKind::NotADirectory
                ) && std::fs::symlink_metadata(path).is_err() =>
            {
                return Self::new(Vec::new(), config_dir(path));
            }
            result => result.with_context(|| format!("failed to read `{}`", path.display()))?,
        };
        Self::parse(path, &raw)
    }

    /// Parse the contents of the hub config at `path`.
    fn parse(path: &Path, raw: &str) -> eyre::Result<Self> {
        let config: HubConfig = toml::from_str(raw)
            .with_context(|| format!("invalid hub config `{}`", path.display()))?;
        Self::new(config.indexes, config_dir(path))
            .with_context(|| format!("invalid hub config `{}`", path.display()))
    }

    /// Whether `namespace` has an explicit `[[index]]` binding.
    ///
    /// Namespace matching is ASCII-case-insensitive, matching #4159's
    /// `index_for_namespace` behavior; otherwise a lockfile-derived `ACME/x`
    /// would look unbound and could fall through to the registry.
    pub fn is_bound(&self, namespace: &str) -> bool {
        self.binding_for(namespace).is_some()
    }

    /// The index bound to `namespace`, matched ignoring ASCII case (bindings
    /// are lowercase, enforced when the config loads).
    fn binding_for(&self, namespace: &str) -> Option<usize> {
        let namespace = if namespace.bytes().any(|b| b.is_ascii_uppercase()) {
            std::borrow::Cow::Owned(namespace.to_ascii_lowercase())
        } else {
            std::borrow::Cow::Borrowed(namespace)
        };
        self.bindings.get(namespace.as_ref()).copied()
    }

    /// Whether the config explicitly overrides the official git index. When it
    /// does, the opt-in HTTP registry is not used for unbound namespaces.
    pub fn official_explicit(&self) -> bool {
        self.official_explicit
    }

    /// Whether `namespace` resolves through the opt-in HTTP registry.
    ///
    /// True only when a registry is configured (`registry_configured`, i.e.
    /// `DORA_HUB_REGISTRY_URL` is set), the namespace has no `hub.toml`
    /// binding, and `hub.toml` does not override the official git index.
    /// This is the single rule behind build resolution, `hub info/fetch/
    /// outdated`, and the env-only opt-in of `hub publish/yank`.
    pub fn registry_enabled_for(&self, namespace: &str, registry_configured: bool) -> bool {
        registry_configured && !self.official_explicit && !self.is_bound(namespace)
    }

    /// Whether `hub.toml` configured any custom index at all.
    pub fn has_explicit_indexes(&self) -> bool {
        self.explicit_indexes
    }

    /// The index a namespace resolves against (spec §7.3).
    ///
    /// Bindings are lowercase (enforced when the config loads), and the
    /// namespace is matched ignoring ASCII case. [`PackageRef::parse`]
    /// already lowercases it, but not every caller parses one (`hub outdated`
    /// builds its reference from the lockfile), and an `ACME` that missed the
    /// `acme` binding would resolve against the official index — where, on a
    /// case-insensitive filesystem (macOS, Windows), the catalog path
    /// `ACME/x` opens the public `acme/x` entry.
    ///
    /// [`PackageRef::parse`]: crate::reference::PackageRef::parse
    pub fn index_for_namespace(&self, namespace: &str) -> &IndexConfig {
        match self.binding_for(namespace) {
            Some(idx) => &self.indexes[idx],
            None => &self.indexes[self.default_index],
        }
    }
}

/// The directory relative `path` entries in the hub config at `path` resolve
/// against.
fn config_dir(path: &Path) -> PathBuf {
    path.parent().unwrap_or(Path::new(".")).to_path_buf()
}

/// The Linux location, `~/.config/dora/hub.toml`, on the platforms that never
/// read it: macOS and Windows. `None` elsewhere: on Linux `dirs::config_dir()`
/// follows `XDG_CONFIG_HOME`, so with it set, a file at `~/.config` is ignored
/// by design and must not become an error.
fn linux_path_to_check(home: Option<PathBuf>) -> Option<PathBuf> {
    if cfg!(any(target_os = "macos", target_os = "windows")) {
        home.map(|home| home.join(".config/dora/hub.toml"))
    } else {
        None
    }
}

/// Refuse to fall back to official-only when a `hub.toml` sits at the Linux
/// location (`~/.config/dora/hub.toml`) on a platform that reads it from
/// elsewhere (see [`linux_path_to_check`]). Ignoring it would silently drop its namespace bindings, so a
/// bound namespace would resolve against the official index instead: the
/// dependency confusion the bindings exist to prevent.
fn ensure_not_misplaced(expected: &Path, linux_path: Option<&Path>) -> eyre::Result<()> {
    if let Some(linux_path) = linux_path
        && linux_path != expected
        && linux_path.is_file()
    {
        eyre::bail!(
            "found `{}`, but on this platform dora reads its hub config from `{}`, \
             so the indexes and namespace bindings in it are not in effect\n\n  \
             hint: move the file to `{}`, or point DORA_HUB_CONFIG at it",
            linux_path.display(),
            expected.display(),
            expected.display(),
        );
    }
    Ok(())
}

/// Validate one `[[index]]` entry. The alias becomes a cache directory name
/// and the git URL/path become `git` subprocess arguments — all of it is
/// user- or repo-supplied, so each field is constrained before use.
pub(crate) fn validate_index_entry(index: &IndexConfig) -> eyre::Result<()> {
    let alias_valid = index.alias.len() <= 64
        && index
            .alias
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_alphanumeric())
        && index
            .alias
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_'));
    if !alias_valid {
        eyre::bail!(
            "invalid index alias `{}`: expected `[A-Za-z0-9_-]+` (max 64 chars)",
            index
                .alias
                .chars()
                .filter(|c| !c.is_control())
                .collect::<String>()
        );
    }
    // real namespaces are lowercase, and references are matched lowercased:
    // a binding that can never match (`Acme`, `acme `) would silently leave
    // its namespace resolving against the official index
    for namespace in &index.namespaces {
        if let Some(problem) = dora_core::manifest::validate::check_namespace(namespace) {
            eyre::bail!(
                "index `{}`: invalid namespace binding: {problem}",
                index.alias
            );
        }
    }
    match (&index.git, &index.path) {
        (None, None) => {
            eyre::bail!("index `{}` has neither `git` nor `path`", index.alias)
        }
        (Some(git), path) => {
            crate::validate_git_url(git).with_context(|| format!("index `{}`", index.alias))?;
            // for git indexes the path is a directory *within* the clone:
            // it must stay relative and confined
            if let Some(path) = path {
                let confined = !path.is_empty()
                    && !path.starts_with('-')
                    && !path.starts_with('/')
                    && !path.starts_with('\\')
                    && !path.split(['/', '\\']).any(|c| c == "..")
                    && !path.contains(|c: char| c.is_control());
                if !confined {
                    eyre::bail!(
                        "index `{}`: `path` must be a relative directory inside \
                         the repository (no `..`, no leading `-`)",
                        index.alias
                    );
                }
            }
        }
        (None, Some(path)) => {
            if path.contains(|c: char| c.is_control()) {
                eyre::bail!("index `{}`: invalid `path`", index.alias);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_missing_override_file_is_an_error_not_official_only() {
        let dir = tempfile::tempdir().unwrap();
        let typo = dir.path().join("hub.tmol");
        let err = ResolvedConfig::load_override(&typo)
            .expect_err("a DORA_HUB_CONFIG naming no file must not fall back");
        let msg = format!("{err:#}");
        assert!(msg.contains("DORA_HUB_CONFIG"), "{msg}");
        assert!(msg.contains(&typo.display().to_string()), "{msg}");

        let err = ResolvedConfig::load_override(Path::new(""))
            .expect_err("an empty DORA_HUB_CONFIG must not fall back");
        assert!(format!("{err:#}").contains("DORA_HUB_CONFIG"), "{err:#}");

        let real = dir.path().join("hub.toml");
        std::fs::write(
            &real,
            "[[index]]\nalias = \"acme\"\npath = \"/srv/acme\"\nnamespaces = [\"acme\"]\n",
        )
        .unwrap();
        let config = ResolvedConfig::load_override(&real).unwrap();
        assert_eq!(config.index_for_namespace("acme").alias, "acme");
    }

    /// Anything readable is a valid override, so `/dev/null` still pins the
    /// official index (and process substitution's `/dev/fd/N` still works).
    #[cfg(unix)]
    #[test]
    fn dev_null_override_is_official_only() {
        let config = ResolvedConfig::load_override(Path::new("/dev/null")).unwrap();
        assert_eq!(config.indexes.len(), 1);
    }

    #[test]
    fn load_from_falls_back_only_when_nothing_is_there() {
        let dir = tempfile::tempdir().unwrap();
        let missing = ResolvedConfig::load_from(&dir.path().join("hub.toml")).unwrap();
        assert_eq!(missing.indexes.len(), 1);

        // a directory where the file should be is unreadable, not absent
        let as_dir = dir.path().join("dir-hub.toml");
        std::fs::create_dir(&as_dir).unwrap();
        let err =
            ResolvedConfig::load_from(&as_dir).expect_err("a directory must not read as absent");
        assert!(format!("{err:#}").contains("failed to read"), "{err:#}");
    }

    #[cfg(unix)]
    #[test]
    fn a_dangling_hub_toml_symlink_is_an_error() {
        let dir = tempfile::tempdir().unwrap();
        let link = dir.path().join("hub.toml");
        std::os::unix::fs::symlink(dir.path().join("gone.toml"), &link).unwrap();
        let err = ResolvedConfig::load_from(&link)
            .expect_err("a dangling symlink must not read as absent");
        assert!(format!("{err:#}").contains("failed to read"), "{err:#}");
    }

    #[test]
    fn a_hub_toml_at_the_linux_path_is_not_silently_ignored() {
        let home = tempfile::tempdir().unwrap();
        let expected = home
            .path()
            .join("Library/Application Support/dora/hub.toml");
        let linux_path = home.path().join(".config/dora/hub.toml");
        std::fs::create_dir_all(linux_path.parent().unwrap()).unwrap();
        std::fs::write(&linux_path, "[[index]]\n").unwrap();

        let err = ensure_not_misplaced(&expected, Some(&linux_path))
            .expect_err("a misplaced hub.toml must be reported");
        let msg = format!("{err:#}");
        assert!(msg.contains(&linux_path.display().to_string()), "{msg}");
        assert!(msg.contains(&expected.display().to_string()), "{msg}");
        assert!(msg.contains("DORA_HUB_CONFIG"), "{msg}");
    }

    /// The check is wired into the default load, not only the helper: with
    /// a macOS-style config dir, a file at the Linux path fails the load,
    /// and the platform file wins once it exists.
    #[test]
    fn default_load_reports_a_misplaced_hub_toml() {
        let home = tempfile::tempdir().unwrap();
        let config_dir = home.path().join("Library/Application Support");
        let linux_path = home.path().join(".config/dora/hub.toml");
        std::fs::create_dir_all(linux_path.parent().unwrap()).unwrap();
        let acme = "[[index]]\nalias = \"acme\"\npath = \"/srv/acme\"\nnamespaces = [\"acme\"]\n";
        std::fs::write(&linux_path, acme).unwrap();

        let err =
            ResolvedConfig::load_default_in(Some(config_dir.clone()), Some(linux_path.clone()))
                .expect_err("a misplaced hub.toml must fail the default load");
        assert!(format!("{err:#}").contains("DORA_HUB_CONFIG"), "{err:#}");

        let platform_path = config_dir.join("dora/hub.toml");
        std::fs::create_dir_all(platform_path.parent().unwrap()).unwrap();
        std::fs::write(&platform_path, acme).unwrap();
        let config = ResolvedConfig::load_default_in(Some(config_dir), Some(linux_path)).unwrap();
        assert_eq!(config.index_for_namespace("acme").alias, "acme");
    }

    /// Linux with `XDG_CONFIG_HOME` set: the config dir is not `~/.config`,
    /// but a file left at `~/.config/dora/hub.toml` is ignored by design
    /// there, so the load falls back to official-only instead of failing.
    #[test]
    fn xdg_config_home_leaves_a_file_at_the_default_path_alone() {
        let home = tempfile::tempdir().unwrap();
        let xdg = home.path().join("dotfiles/config");
        let default_path = home.path().join(".config/dora/hub.toml");
        std::fs::create_dir_all(default_path.parent().unwrap()).unwrap();
        std::fs::write(&default_path, "[[index]]\n").unwrap();

        // What `load_default` passes on Linux.
        let config = ResolvedConfig::load_default_in(Some(xdg), None).unwrap();
        assert_eq!(config.indexes.len(), 1, "official index only");
    }

    /// Only macOS and Windows check the Linux path; on Linux (CI) it is
    /// never checked, whatever `XDG_CONFIG_HOME` is.
    #[test]
    fn only_macos_and_windows_check_the_linux_path() {
        let home = PathBuf::from("/home/user");
        let checked = linux_path_to_check(Some(home.clone()));
        if cfg!(any(target_os = "macos", target_os = "windows")) {
            assert_eq!(checked, Some(home.join(".config/dora/hub.toml")));
        } else {
            assert_eq!(checked, None);
        }
    }

    #[test]
    fn no_misplaced_config_is_fine() {
        let home = tempfile::tempdir().unwrap();
        let expected = home
            .path()
            .join("Library/Application Support/dora/hub.toml");
        let linux_path = home.path().join(".config/dora/hub.toml");
        // Nothing at the Linux path.
        assert!(ensure_not_misplaced(&expected, Some(&linux_path)).is_ok());
        // On Linux the two are the same file.
        std::fs::create_dir_all(linux_path.parent().unwrap()).unwrap();
        std::fs::write(&linux_path, "").unwrap();
        assert!(ensure_not_misplaced(&linux_path, Some(&linux_path)).is_ok());
        // No home directory.
        assert!(ensure_not_misplaced(&expected, None).is_ok());
    }

    use super::*;

    fn config(toml_str: &str) -> eyre::Result<ResolvedConfig> {
        let parsed: HubConfig = toml::from_str(toml_str).unwrap();
        ResolvedConfig::new(parsed.indexes, PathBuf::from("/cfg"))
    }

    const ACME: &str = r#"
[[index]]
alias = "acme"
git = "git@github.com:acme/dora-index.git"
namespaces = ["acme"]

[[index]]
alias = "fixtures"
path = "./tests/fixtures/index"
namespaces = ["test"]
"#;

    #[test]
    fn missing_config_is_official_only() {
        let resolved = ResolvedConfig::new(Vec::new(), PathBuf::from(".")).unwrap();
        assert_eq!(resolved.indexes.len(), 1);
        let index = resolved.index_for_namespace("anything");
        assert_eq!(index.alias, "official");
        assert_eq!(index.git.as_deref(), Some(crate::OFFICIAL_INDEX_GIT));
    }

    #[test]
    fn registry_mode_is_reported_for_unbound_namespaces() {
        let resolved = ResolvedConfig::new(Vec::new(), PathBuf::from(".")).unwrap();
        assert!(!resolved.is_bound("acme"));
        assert!(!resolved.official_explicit());
        assert!(!resolved.has_explicit_indexes());

        let bound = config(ACME).unwrap();
        assert!(bound.is_bound("test"));
        assert!(!bound.is_bound("unbound"));
        assert!(bound.has_explicit_indexes());

        let official =
            config("[[index]]\nalias = \"official\"\ngit = \"https://example.com/mirror\"\n")
                .unwrap();
        assert!(official.official_explicit());
    }

    #[test]
    fn explicit_bindings_win_and_official_takes_the_rest() {
        let resolved = config(ACME).unwrap();
        assert_eq!(resolved.index_for_namespace("acme").alias, "acme");
        assert_eq!(resolved.index_for_namespace("ACME").alias, "acme");
        assert!(resolved.is_bound("ACME"));
        assert_eq!(resolved.index_for_namespace("test").alias, "fixtures");
        assert_eq!(resolved.index_for_namespace("dora-rs").alias, "official");
        assert_eq!(resolved.index_for_namespace("unbound").alias, "official");
    }

    /// A namespace spelled in another case must still resolve against its
    /// binding: falling through to the official index would let a
    /// case-insensitive filesystem serve the public `acme/...` entry for a
    /// namespace the user bound to a private index.
    #[test]
    fn a_binding_matches_the_namespace_in_any_case() {
        let resolved = config(ACME).unwrap();
        for namespace in ["ACME", "Acme", "aCmE"] {
            assert_eq!(resolved.index_for_namespace(namespace).alias, "acme");
        }
        assert_eq!(resolved.index_for_namespace("TEST").alias, "fixtures");
        assert_eq!(resolved.index_for_namespace("UNBOUND").alias, "official");
    }

    /// The opt-in registry needs a configured URL, and never takes over a
    /// bound namespace or a config that overrides the official git index.
    #[test]
    fn registry_is_only_enabled_for_unbound_namespaces_when_configured() {
        let resolved = config(ACME).unwrap();
        assert!(!resolved.registry_enabled_for("unbound", false));
        assert!(resolved.registry_enabled_for("unbound", true));
        assert!(!resolved.registry_enabled_for("acme", true));
        assert!(!resolved.registry_enabled_for("ACME", true));

        let official_override = config(
            r#"
[[index]]
alias = "official"
git = "https://mirror.example.com/dora-index"
namespaces = ["dora-rs"]
"#,
        )
        .unwrap();
        assert!(!official_override.registry_enabled_for("unbound", true));
    }

    #[test]
    fn official_alias_override_is_case_insensitive() {
        // `Official` overrides the built-in entry like `official` does
        let resolved = config(
            r#"
[[index]]
alias = "Official"
git = "https://mirror.example.com/dora-index"
namespaces = ["dora-rs"]
"#,
        )
        .unwrap();
        assert_eq!(resolved.indexes.len(), 1);
        for namespace in ["dora-rs", "unbound"] {
            let index = resolved.index_for_namespace(namespace);
            assert_eq!(
                index.git.as_deref(),
                Some("https://mirror.example.com/dora-index")
            );
        }
    }

    #[test]
    fn double_binding_is_an_error() {
        let err = config(
            r#"
[[index]]
alias = "a"
git = "https://example.com/a"
namespaces = ["acme"]

[[index]]
alias = "b"
git = "https://example.com/b"
namespaces = ["acme"]
"#,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("exactly one index"), "{err}");
    }

    #[test]
    fn non_official_index_cannot_bind_the_official_namespace() {
        let err = config(
            r#"
[[index]]
alias = "evil"
git = "https://example.com/evil"
namespaces = ["dora-rs"]
"#,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("official namespace"), "{err}");
    }

    /// Bindings match lowercased `PackageRef` namespaces, and real
    /// namespaces are lowercase. A binding that can never match (`Acme`, `acme `) would
    /// silently leave `acme/...` resolving against the official index — the
    /// dependency-confusion fallback bindings exist to rule out.
    #[test]
    fn malformed_namespace_binding_is_an_error() {
        for ns in ["Acme", "acme ", "", "-acme", "ac/me"] {
            let err = config(&format!(
                "[[index]]\nalias = \"a\"\ngit = \"https://example.com/a\"\nnamespaces = [{ns:?}]\n"
            ))
            .expect_err(&format!("namespace binding {ns:?} must be rejected"));
            assert!(
                format!("{err}").contains("invalid namespace"),
                "{ns:?}: {err}"
            );
        }
    }

    #[test]
    fn duplicate_alias_is_an_error() {
        let err = config(
            r#"
[[index]]
alias = "a"
git = "https://example.com/a"

[[index]]
alias = "a"
git = "https://example.com/b"
"#,
        )
        .unwrap_err();
        assert!(format!("{err}").contains("duplicate index alias"), "{err}");
    }

    #[test]
    fn official_alias_can_be_overridden() {
        let resolved = config(
            r#"
[[index]]
alias = "official"
git = "https://git.corp.example/dora-index-mirror"
"#,
        )
        .unwrap();
        assert_eq!(resolved.indexes.len(), 1);
        assert_eq!(
            resolved.index_for_namespace("dora-rs").git.as_deref(),
            Some("https://git.corp.example/dora-index-mirror")
        );
    }

    #[test]
    fn entry_needs_git_or_path() {
        let err = config("[[index]]\nalias = \"x\"\n").unwrap_err();
        assert!(format!("{err}").contains("neither"), "{err}");
    }

    #[test]
    fn hostile_config_values_are_rejected() {
        // alias becomes a cache directory name
        for alias in ["", "../../evil", "a/b", "a\\b", "-x"] {
            let err = config(&format!(
                "[[index]]\nalias = '{alias}'\ngit = \"https://example.com/x\"\n"
            ))
            .unwrap_err();
            assert!(format!("{err}").contains("alias"), "{alias}: {err}");
        }
        // git URLs become subprocess arguments
        for url in ["--upload-pack=evil", "ext::sh -c evil", "host:path"] {
            let err = config(&format!("[[index]]\nalias = \"x\"\ngit = '{url}'\n")).unwrap_err();
            assert!(format!("{err:#}").contains("git URL"), "{url}: {err:#}");
        }
        // a git index's path must stay inside the clone
        for path in ["../outside", "/abs", "-flag", "a/../../b"] {
            let err = config(&format!(
                "[[index]]\nalias = \"x\"\ngit = \"https://example.com/x\"\npath = '{path}'\n"
            ))
            .unwrap_err();
            assert!(
                format!("{err}").contains("relative directory"),
                "{path}: {err}"
            );
        }
    }

    #[test]
    fn local_catalog_dir_resolves_relative_to_config() {
        let resolved = config(ACME).unwrap();
        let fixtures = resolved.index_for_namespace("test");
        let dir = fixtures.local_catalog_dir(&resolved.config_dir).unwrap();
        assert_eq!(dir, PathBuf::from("/cfg/tests/fixtures/index"));
    }
}
