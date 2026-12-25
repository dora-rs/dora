//! HTTP registry read transport (opt-in; there is no built-in registry).
//!
//! The registry base URL comes from `DORA_HUB_REGISTRY_URL`. Without it,
//! nothing talks to an HTTP registry and unbound namespaces keep resolving
//! through the git index. The registry speaks the same sparse-index protocol as
//! the static catalogs: `<base>/index/<namespace>/<prefix>/<name>` returns JSON
//! lines, one per version, each embedding the node manifest.
//!
//! To keep the existing resolver, lockfile and build pipeline unchanged, the
//! transport **materializes a dora index catalog** under the user cache:
//!
//! ```text
//! ~/.cache/dora/registry/<registry-key>/snapshots/<ns>/<name>/<hash>/<ns>/<name>/<version>.yml
//! ~/.cache/dora/registry/<registry-key>/pointers/<ns>/<name>.snapshot
//! ```
//!
//! Each refresh installs an immutable snapshot directory and atomically updates
//! the pointer file, so concurrent readers keep reading their snapshot without
//! seeing a renamed or deleted directory. `IndexCatalog` then resolves/yanks/
//! pins exactly as it does for git/path indexes. The cache is refreshed once
//! per package per CLI invocation; with `--offline` the latest pointer is used
//! as-is and a cache miss is a hard error.

use std::{
    collections::BTreeMap,
    fs,
    io::Read,
    path::{Path, PathBuf},
    time::Duration,
};

use dora_core::manifest::NodeManifest;
use eyre::{Context, bail};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use sha2::{Digest, Sha256};
use url::Url;

use crate::{
    index::{BinaryArtifact, IndexEntry, SourceSpec},
    transport::git_command,
};

/// Registry base URL. There is no built-in default: setting it (to a non-blank
/// value) opts unbound namespaces into the HTTP registry.
pub const REGISTRY_URL_ENV: &str = "DORA_HUB_REGISTRY_URL";
/// Explicit opt-in for cleartext HTTP to a non-loopback registry (LAN mirror).
pub const ALLOW_INSECURE_REGISTRY_ENV: &str = "DORA_HUB_ALLOW_INSECURE_REGISTRY";

const CONNECT_TIMEOUT: Duration = Duration::from_secs(15);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(30);
/// Upper bound for a sparse-index response.
const MAX_INDEX_BYTES: u64 = 4 * 1024 * 1024;
/// Upper bound for small JSON responses (search replies).
const MAX_JSON_BYTES: u64 = 1024 * 1024;
/// Upper bound for the registry's source archive download.
const MAX_ARCHIVE_BYTES: u64 = 64 * 1024 * 1024;
/// Upper bound for an error body kept for diagnostics.
const MAX_ERROR_BYTES: u64 = 64 * 1024;
/// Upper bound on archive entries, in addition to the expanded-size limit.
const MAX_ARCHIVE_ENTRIES: usize = 100_000;
/// Upper bound on total bytes written when extracting a fallback archive.
const MAX_ARCHIVE_EXPANDED_BYTES: u64 = 200 * 1024 * 1024;
/// Fixed author/committer identity and timestamp for fallback git commits so
/// identical archives yield the exact same commit hash across runs on the same
/// host, regardless of inherited `GIT_AUTHOR_*`/`GIT_COMMITTER_*` variables.
const FALLBACK_COMMIT_NAME: &str = "Dora registry fallback";
const FALLBACK_COMMIT_EMAIL: &str = "fallback@dora.local";
const FALLBACK_COMMIT_DATE: &str = "1970-01-01T00:00:00Z";

/// The registry configured through `DORA_HUB_REGISTRY_URL`, if any. An unset
/// or blank value means "no registry": there is no built-in default.
pub fn configured_registry_url() -> Option<String> {
    registry_url_from(std::env::var(REGISTRY_URL_ENV).ok().as_deref())
}

fn registry_url_from(value: Option<&str>) -> Option<String> {
    value
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .map(|value| value.trim_end_matches('/').to_string())
}

/// Interpret a boolean opt-in environment variable fail-closed: only `"1"` or
/// `"true"` (ignoring surrounding whitespace and ASCII case) enables the flag.
/// Empty strings, `"0"`, `"false"`, or non-UTF-8 values all keep it off.
fn env_flag_enabled(value: Option<&str>) -> bool {
    value.is_some_and(|raw| {
        let trimmed = raw.trim();
        trimmed == "1" || trimmed.eq_ignore_ascii_case("true")
    })
}

/// Validate a registry base URL before it is used for network requests.
/// Cleartext HTTP is accepted only for loopback hosts unless the operator
/// explicitly opts in.
pub fn validate_registry_url(raw: &str) -> eyre::Result<Url> {
    let allow_insecure = std::env::var(ALLOW_INSECURE_REGISTRY_ENV).ok();
    validate_registry_url_with(raw, allow_insecure.as_deref())
}

fn validate_registry_url_with(raw: &str, allow_insecure: Option<&str>) -> eyre::Result<Url> {
    let url = Url::parse(raw).with_context(|| format!("invalid registry URL `{raw}`"))?;
    if url.username() != "" || url.password().is_some() {
        bail!("registry URL must not contain credentials");
    }
    if url.query().is_some() || url.fragment().is_some() {
        bail!("registry URL must not contain a query or fragment");
    }
    match url.scheme() {
        "https" => {}
        "http" => {
            let host = url.host_str().unwrap_or_default();
            let loopback =
                host == "localhost" || host == "127.0.0.1" || host == "::1" || host == "[::1]";
            if !loopback && !env_flag_enabled(allow_insecure) {
                bail!(
                    "refusing cleartext registry URL `{raw}`; use https, a loopback host, \
                     or set {ALLOW_INSECURE_REGISTRY_ENV}=1 for a trusted LAN mirror"
                );
            }
        }
        other => bail!("registry URL scheme `{other}` is not supported (use https)"),
    }
    if url.host_str().is_none() {
        bail!("registry URL must contain a host");
    }
    let path = url.path().trim_end_matches('/').to_string();
    let mut normalized = url;
    normalized.set_path(&format!("{path}/"));
    Ok(normalized)
}

/// A registry client with a per-invocation package cache.
pub struct RegistryClient {
    base: String,
    cache_root: PathBuf,
    offline: bool,
    fetched: BTreeMap<(String, String), PathBuf>,
    client: reqwest::blocking::Client,
}

impl RegistryClient {
    /// Client for the registry named by `DORA_HUB_REGISTRY_URL`. Errors when
    /// no registry is configured; there is no built-in default.
    pub fn new(offline: bool) -> eyre::Result<Self> {
        let base = configured_registry_url().ok_or_else(|| {
            eyre::eyre!("no Hub registry is configured: set {REGISTRY_URL_ENV}=<url>")
        })?;
        let cache_root = default_cache_root(&base)?;
        Self::with_base(&base, cache_root, offline)
    }

    /// Explicit base URL (used by tests and `RegistryClient::new`).
    pub fn with_base(base: &str, cache_root: PathBuf, offline: bool) -> eyre::Result<Self> {
        let normalized = validate_registry_url(base)?;
        let client = reqwest::blocking::Client::builder()
            .connect_timeout(CONNECT_TIMEOUT)
            .timeout(REQUEST_TIMEOUT)
            .user_agent(format!("dora-hub-client/{}", env!("CARGO_PKG_VERSION")))
            // Never let an https:// registry redirect to plaintext.
            // Loopback test servers stay usable over http.
            .https_only(normalized.scheme() == "https")
            .build()
            .context("failed to build registry HTTP client")?;
        Ok(Self {
            base: normalized.as_str().trim_end_matches('/').to_string(),
            cache_root,
            offline,
            fetched: BTreeMap::new(),
            client,
        })
    }

    pub fn base_url(&self) -> &str {
        &self.base
    }

    /// Materialize `namespace/name` and return an immutable snapshot catalog
    /// root for this package.
    pub fn catalog_dir(&mut self, namespace: &str, name: &str) -> eyre::Result<PathBuf> {
        self.ensure_package(namespace, name)
    }

    fn ensure_package(&mut self, namespace: &str, name: &str) -> eyre::Result<PathBuf> {
        validate_component("namespace", namespace)?;
        validate_component("package name", name)?;
        let key = (namespace.to_string(), name.to_string());
        if let Some(snapshot_root) = self.fetched.get(&key) {
            return Ok(snapshot_root.clone());
        }
        // Serialize pointer updates and snapshot installs per package. Once
        // installed, a snapshot directory is immutable and never moved or
        // deleted out from under concurrent readers, so releasing this lock
        // before `IndexCatalog::open`/`resolve` is safe across processes.
        let _cache_lock = lock_package_cache(&self.cache_root, namespace, name)?;
        if self.offline {
            let snapshot_root = self.read_offline_snapshot(namespace, name)?;
            self.fetched.insert(key, snapshot_root.clone());
            return Ok(snapshot_root);
        }

        let snapshot_root = self
            .fetch_package(namespace, name)
            .with_context(|| format!("failed to fetch `{namespace}/{name}` from {}", self.base))?;
        self.fetched.insert(key, snapshot_root.clone());
        Ok(snapshot_root)
    }

    fn pointer_path(&self, namespace: &str, name: &str) -> PathBuf {
        self.cache_root
            .join("pointers")
            .join(namespace)
            .join(format!("{name}.snapshot"))
    }

    fn snapshot_root(&self, namespace: &str, name: &str, snapshot_id: &str) -> PathBuf {
        self.cache_root
            .join("snapshots")
            .join(namespace)
            .join(name)
            .join(snapshot_id)
    }

    fn read_offline_snapshot(&self, namespace: &str, name: &str) -> eyre::Result<PathBuf> {
        let pointer = self.pointer_path(namespace, name);
        let snapshot_id = fs::read_to_string(&pointer)
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|id| !id.is_empty() && id.chars().all(|c| c.is_ascii_hexdigit()));
        if let Some(id) = snapshot_id {
            let root = self.snapshot_root(namespace, name, &id);
            if root.join(namespace).join(name).is_dir() {
                return Ok(root);
            }
        }
        bail!(
            "`{namespace}/{name}` is not in the registry cache and `--offline` is set\n  \
             hint: run once with network access (registry: {})",
            self.base
        );
    }

    fn fetch_package(&self, namespace: &str, name: &str) -> eyre::Result<PathBuf> {
        let url = self.sparse_index_url(namespace, name);
        let response = self
            .client
            .get(&url)
            .send()
            .with_context(|| format!("registry request failed: {url}"))?;
        let status = response.status();
        if status == reqwest::StatusCode::NOT_FOUND {
            bail!("package `{namespace}/{name}` was not found in the registry");
        }
        if !status.is_success() {
            let detail = read_limited(response, MAX_ERROR_BYTES, "registry error body")
                .map(|bytes| registry_error_detail(&String::from_utf8_lossy(&bytes)))
                .unwrap_or_default();
            bail!("registry returned {status} for `{namespace}/{name}`{detail}");
        }
        let body = read_limited(response, MAX_INDEX_BYTES, "sparse index response")
            .with_context(|| format!("failed to read registry response from {url}"))?;
        let body = String::from_utf8(body).with_context(|| {
            format!("registry returned non-UTF-8 data for `{namespace}/{name}`")
        })?;
        let mut entries = Vec::new();
        let mut first_error: Option<eyre::Report> = None;
        for (line_no, line) in body.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            let raw: SparseEntry = match serde_json::from_str(line) {
                Ok(raw) => raw,
                Err(error) => {
                    let err = eyre::Report::new(error).wrap_err(format!(
                        "invalid sparse-index line {} for `{namespace}/{name}`",
                        line_no + 1
                    ));
                    tracing::warn!(
                        "skipping malformed sparse-index line {} for `{namespace}/{name}`: {}",
                        line_no + 1,
                        sanitize_registry_text(&format!("{err:#}"))
                    );
                    if first_error.is_none() {
                        first_error = Some(err);
                    }
                    continue;
                }
            };
            if raw.namespace != namespace || raw.name != name {
                let err = eyre::eyre!(
                    "registry index entry for `{namespace}/{name}` declares `{}/{}` — \
                     refusing a mismatched entry",
                    sanitize_registry_text(&raw.namespace),
                    sanitize_registry_text(&raw.name)
                );
                tracing::warn!("{err:#}");
                if first_error.is_none() {
                    first_error = Some(err);
                }
                continue;
            }
            match raw.into_index_entry(namespace, name) {
                Ok(entry) => entries.push(entry),
                Err(err) => {
                    tracing::warn!(
                        "skipping invalid sparse-index entry at line {} for `{namespace}/{name}`: {}",
                        line_no + 1,
                        sanitize_registry_text(&format!("{err:#}"))
                    );
                    if first_error.is_none() {
                        first_error = Some(err);
                    }
                }
            }
        }
        if entries.is_empty() {
            if let Some(err) = first_error {
                return Err(err);
            }
            bail!("package `{namespace}/{name}` has no versions in the registry");
        }

        // Content-address the immutable snapshot directory by the response body.
        // Because installed snapshots are never renamed or deleted while
        // concurrent processes may be resolving from them, readers never race
        // with a refresh on Unix or Windows.
        let snapshot_id = &sha256_hex(body.as_bytes())[..16];
        let snapshots_parent = self.cache_root.join("snapshots").join(namespace).join(name);
        let snapshot_root = self.snapshot_root(namespace, name, snapshot_id);
        let package_dir = snapshot_root.join(namespace).join(name);
        if !package_dir.is_dir() {
            fs::create_dir_all(&snapshots_parent)
                .with_context(|| format!("failed to create `{}`", snapshots_parent.display()))?;
            let staging = tempfile::Builder::new()
                .prefix(&format!(".{snapshot_id}~"))
                .tempdir_in(&snapshots_parent)
                .with_context(|| {
                    format!(
                        "failed to create snapshot staging dir in `{}`",
                        snapshots_parent.display()
                    )
                })?;
            let staged_pkg = staging.path().join(namespace).join(name);
            fs::create_dir_all(&staged_pkg)
                .with_context(|| format!("failed to create `{}`", staged_pkg.display()))?;
            for (version, entry) in entries {
                let path = staged_pkg.join(format!("{version}.yml"));
                let yaml = serde_yaml::to_string(&entry)
                    .with_context(|| format!("failed to serialize registry entry `{version}`"))?;
                fs::write(&path, yaml)
                    .with_context(|| format!("failed to cache `{}`", path.display()))?;
            }
            let staging_path = staging.keep();
            if let Err(error) = fs::rename(&staging_path, &snapshot_root) {
                let _ = fs::remove_dir_all(&staging_path);
                if !package_dir.is_dir() {
                    return Err(error).with_context(|| {
                        format!("failed to install `{}`", snapshot_root.display())
                    });
                }
            }
        }

        // Atomically update the offline pointer to this snapshot.
        let pointer = self.pointer_path(namespace, name);
        let pointer_parent = pointer
            .parent()
            .ok_or_else(|| eyre::eyre!("invalid pointer path `{}`", pointer.display()))?;
        fs::create_dir_all(pointer_parent)
            .with_context(|| format!("failed to create `{}`", pointer_parent.display()))?;
        let mut pointer_tmp = tempfile::Builder::new()
            .prefix(&format!(".{name}~"))
            .tempfile_in(pointer_parent)
            .with_context(|| {
                format!(
                    "failed to stage snapshot pointer in `{}`",
                    pointer_parent.display()
                )
            })?;
        std::io::Write::write_all(&mut pointer_tmp, format!("{snapshot_id}\n").as_bytes())
            .with_context(|| format!("failed to write pointer `{}`", pointer.display()))?;
        pointer_tmp
            .persist(&pointer)
            .map_err(|err| err.error)
            .with_context(|| format!("failed to update pointer `{}`", pointer.display()))?;

        Ok(snapshot_root)
    }

    fn sparse_index_url(&self, namespace: &str, name: &str) -> String {
        format!(
            "{}/index/{}/{}/{}",
            self.base,
            namespace,
            sparse_prefix(name),
            name
        )
    }

    /// Search packages through the registry's read API.
    pub fn search(&self, query: &str) -> eyre::Result<Vec<RegistryPackage>> {
        if self.offline {
            bail!(
                "registry search requires network access; remove `--offline` or use a \
                 configured index"
            );
        }
        let mut url = Url::parse(&format!("{}/api/v1/packages", self.base))
            .with_context(|| format!("invalid search URL for registry {}", self.base))?;
        if !query.trim().is_empty() {
            url.query_pairs_mut().append_pair("q", query.trim());
        }
        let response = self
            .client
            .get(url)
            .send()
            .with_context(|| format!("failed to reach registry {}", self.base))?;
        let value = json_response(response)?;
        let packages = value
            .get("packages")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new()));
        serde_json::from_value(packages).context("invalid package search response from registry")
    }
}

/// A package summary returned by the registry's search API.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegistryPackage {
    pub namespace: String,
    pub name: String,
    #[serde(default)]
    pub description: Option<String>,
    #[serde(default)]
    pub latest_version: Option<String>,
    #[serde(default)]
    pub downloads_total: Option<i64>,
}

#[derive(Debug, Deserialize)]
struct SparseEntry {
    name: String,
    namespace: String,
    vers: String,
    manifest: Value,
    source: Value,
    /// SHA-256 of the uploaded source archive (the registry's `cksum`).
    /// Optional for compatibility with older registry builds, but a missing or
    /// malformed value disables the fallback rather than trusting the bytes.
    #[serde(default)]
    cksum: Option<String>,
    #[serde(default)]
    yanked: bool,
    #[serde(default)]
    yank_reason: Option<String>,
    #[serde(default)]
    published: Option<String>,
    #[serde(default)]
    pubtime: Option<String>,
}

impl SparseEntry {
    fn into_index_entry(
        self,
        namespace: &str,
        name: &str,
    ) -> eyre::Result<(semver::Version, IndexEntry)> {
        if self.namespace != namespace || self.name != name {
            bail!("sparse-index entry identity mismatch");
        }
        let version = semver::Version::parse(&self.vers)
            .with_context(|| format!("invalid version `{}` for `{namespace}/{name}`", self.vers))?;
        let manifest: NodeManifest = serde_json::from_value(self.manifest)
            .with_context(|| format!("invalid manifest for `{namespace}/{name}@{version}`"))?;
        let source = source_spec(&self.source)
            .with_context(|| format!("invalid source for `{namespace}/{name}@{version}`"))?;
        let archive_sha256 = match self.cksum {
            Some(cksum) => {
                if cksum.len() == 64 && cksum.chars().all(|c| c.is_ascii_hexdigit()) {
                    Some(cksum.to_ascii_lowercase())
                } else {
                    tracing::warn!(
                        "ignoring malformed archive checksum for `{namespace}/{name}@{version}`; \
                         archive fallback disabled for this version"
                    );
                    None
                }
            }
            None => None,
        };
        Ok((
            version,
            IndexEntry {
                manifest,
                source,
                published: self.published.or(self.pubtime),
                yanked: self.yanked,
                yank_reason: self.yank_reason,
                archive_sha256,
            },
        ))
    }
}

fn source_spec(source: &Value) -> eyre::Result<SourceSpec> {
    if let Some(git) = source.get("git") {
        let (repo, rev, subdir) = if let Some(object) = git.as_object() {
            (
                object.get("repo").and_then(Value::as_str),
                object.get("rev").and_then(Value::as_str),
                object.get("subdir").and_then(Value::as_str),
            )
        } else {
            (
                git.as_str(),
                source.get("rev").and_then(Value::as_str),
                source.get("subdir").and_then(Value::as_str),
            )
        };
        let (Some(repo), Some(rev)) = (repo, rev) else {
            bail!("git source needs `repo` and `rev`");
        };
        return Ok(SourceSpec {
            git: Some(repo.to_string()),
            rev: Some(rev.to_string()),
            subdir: subdir.map(str::to_string),
            ..SourceSpec::default()
        });
    }

    // Hosted artifacts: map to the existing per-platform binary source so the
    // resolver/lockfile use the same pinned-artifact path.
    let artifact = source.get("artifact").or_else(|| source.get("hosted"));
    let Some(artifact) = artifact else {
        bail!("source has neither `git` nor `artifact`");
    };
    let url = artifact
        .get("url")
        .and_then(Value::as_str)
        .ok_or_else(|| eyre::eyre!("artifact source has no `url`"))?;
    let sha256 = artifact
        .get("sha256")
        .or_else(|| artifact.get("cksum"))
        .and_then(Value::as_str)
        .ok_or_else(|| eyre::eyre!("artifact source has no `sha256`"))?;
    let platforms = artifact
        .get("platforms")
        .or_else(|| source.get("platforms"))
        .and_then(Value::as_array)
        .ok_or_else(|| {
            eyre::eyre!(
                "artifact source has no `platforms` list; refusing to use one binary on every host"
            )
        })?
        .iter()
        .filter_map(Value::as_str)
        .map(str::to_string)
        .collect::<Vec<_>>();
    if platforms.is_empty() {
        bail!("artifact source has an empty `platforms` list");
    }
    let binary = platforms
        .into_iter()
        .map(|platform| BinaryArtifact {
            platform,
            url: url.to_string(),
            sha256: sha256.to_string(),
        })
        .collect();
    Ok(SourceSpec {
        binary,
        ..SourceSpec::default()
    })
}

/// Cargo-style sparse prefix for a package name (directory part only).
fn sparse_prefix(name: &str) -> String {
    let name = name.to_ascii_lowercase();
    match name.len() {
        0 | 1 => "1".to_string(),
        2 => "2".to_string(),
        3 => format!("3/{}", &name[..1]),
        _ => format!("{}/{}", &name[..2], &name[2..4]),
    }
}

fn validate_component(kind: &str, value: &str) -> eyre::Result<()> {
    let valid = !value.is_empty()
        && value.len() <= 128
        && value != "."
        && value != ".."
        && value
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.' | '+'));
    if !valid {
        bail!("invalid {kind} `{value}` in registry reference");
    }
    Ok(())
}

fn default_cache_root(base: &str) -> eyre::Result<PathBuf> {
    Ok(dirs::cache_dir()
        .ok_or_else(|| eyre::eyre!("could not determine the user cache directory"))?
        .join("dora")
        .join("registry")
        .join(cache_key(base)))
}

fn cache_key(base: &str) -> String {
    // Hash the full URL. Sanitizing characters can collide
    // (`https://hub.example` vs `https://hubex.ample`); an offline cache hit from the
    // wrong host would then feed manifests and git pins across trust domains.
    let digest = sha256_hex(base.as_bytes());
    format!("registry-{}", &digest[..32])
}

fn sanitize_registry_text(text: &str) -> String {
    text.chars()
        .filter(|c| {
            !c.is_control()
                && !matches!(
                    *c,
                    '\u{061c}'
                        | '\u{200b}'..='\u{200f}'
                        | '\u{202a}'..='\u{202e}'
                        | '\u{2060}'..='\u{2069}'
                )
        })
        .take(1000)
        .collect()
}

fn registry_error_detail(body: &str) -> String {
    if let Ok(value) = serde_json::from_str::<Value>(body)
        && let Some(detail) = value["errors"][0]["detail"].as_str()
    {
        return format!(": {}", sanitize_registry_text(detail));
    }
    String::new()
}

fn json_response(response: reqwest::blocking::Response) -> eyre::Result<Value> {
    let status = response.status();
    let bytes = read_limited(response, MAX_JSON_BYTES, "registry JSON response")?;
    let body = String::from_utf8(bytes).context("registry returned non-UTF-8 JSON")?;
    if !status.is_success() {
        bail!("registry returned {status}{}", registry_error_detail(&body));
    }
    serde_json::from_str(&body).with_context(|| {
        format!(
            "invalid registry JSON response: {}",
            sanitize_registry_text(&body)
        )
    })
}

/// A source materialized from the registry's fallback archive.
#[derive(Debug, Clone)]
pub struct FallbackSource {
    /// `file://` repository URL of the cached fallback repo.
    pub repo: String,
    /// Local filesystem directory of the cached fallback git repo.
    pub repo_dir: PathBuf,
    /// Commit created from the archive contents.
    pub commit_hash: String,
}

/// Clone/checkout a cached fallback repo into a short per-dataflow working
/// directory `<dest_parent>/hub-fb/<16-hex-key>` so build outputs stay
/// isolated per project while keeping paths short on Windows (avoiding
/// `GitManager`'s deep `localhost/C_/Users/.../fallback/...` layout).
pub fn materialize_fallback_checkout(
    source_repo_dir: &Path,
    commit_hash: &str,
    dest_parent: &Path,
    key_seed: &str,
) -> eyre::Result<PathBuf> {
    let key = &sha256_hex(format!("{key_seed}@{commit_hash}").as_bytes())[..16];
    let fb_root = dest_parent.join("hub-fb");
    fs::create_dir_all(&fb_root)
        .with_context(|| format!("failed to create `{}`", fb_root.display()))?;
    let target = fb_root.join(key);
    if target.join(".git").is_dir()
        && let Ok(head) = git(&target, &["rev-parse", "HEAD"])
        && head == commit_hash
    {
        return Ok(target);
    }

    let staging = tempfile::Builder::new()
        .prefix(&format!(".{key}~"))
        .tempdir_in(&fb_root)
        .with_context(|| format!("failed to create staging dir in `{}`", fb_root.display()))?;
    let source_str = source_repo_dir.to_string_lossy();
    let target_str = staging.path().to_string_lossy();
    git(
        &fb_root,
        &[
            "-c",
            "core.hooksPath=",
            "clone",
            "--quiet",
            "--no-tags",
            "--",
            &source_str,
            &target_str,
        ],
    )
    .with_context(|| {
        format!(
            "failed to clone verified fallback repo `{}`",
            source_repo_dir.display()
        )
    })?;
    git(
        staging.path(),
        &[
            "-c",
            "core.hooksPath=",
            "checkout",
            "--quiet",
            "--detach",
            commit_hash,
        ],
    )
    .with_context(|| format!("failed to checkout fallback commit `{commit_hash}`"))?;

    if target.exists() {
        fs::remove_dir_all(&target)
            .with_context(|| format!("failed to clear `{}`", target.display()))?;
    }
    let staging_path = staging.keep();
    if let Err(error) = fs::rename(&staging_path, &target) {
        let _ = fs::remove_dir_all(&staging_path);
        return Err(error).with_context(|| format!("failed to install `{}`", target.display()));
    }
    Ok(target)
}

/// Fetch the registry's fallback archive for `hub_name@version` and turn it
/// into a local git repository that the existing GitManager can build from.
///
/// This is the *last resort* after the package's hosting repository failed:
/// the registry archive is the source-of-last-resort, not the primary source.
pub fn registry_fallback_source(
    hub_name: &str,
    version: &str,
    expected_archive_sha256: Option<&str>,
    offline: bool,
) -> eyre::Result<Option<FallbackSource>> {
    if offline {
        eyre::bail!("registry archive fallback is disabled by `--offline`");
    }
    let (namespace, name) = hub_name
        .split_once('/')
        .ok_or_else(|| eyre::eyre!("invalid hub package name `{hub_name}`"))?;
    let client = RegistryClient::new(offline)?;
    client.fallback_source(namespace, name, version, expected_archive_sha256)
}

impl RegistryClient {
    /// Materialize the registry archive as a local git repo (cached per
    /// registry/package/version). Returns `None` when the registry has no
    /// archive for that version.
    ///
    /// The archive is only accepted when its SHA-256 matches the checksum
    /// pinned at resolution time. A missing checksum is a hard error: the
    /// fallback executes build scripts, so "we could not verify it" must not
    /// silently degrade to "trust the network".
    pub fn fallback_source(
        &self,
        namespace: &str,
        name: &str,
        version: &str,
        expected_archive_sha256: Option<&str>,
    ) -> eyre::Result<Option<FallbackSource>> {
        validate_component("namespace", namespace)?;
        validate_component("package name", name)?;
        validate_component("version", version)?;
        let expected = expected_archive_sha256
            .filter(|value| !value.trim().is_empty())
            .ok_or_else(|| {
                eyre::eyre!(
                    "`{namespace}/{name}@{version}` has no pinned archive checksum; \
                     refusing the unverified registry fallback\n  hint: regenerate the \
                     lockfile with `dora build --write-lockfile`"
                )
            })?
            .to_ascii_lowercase();
        if expected.len() != 64 || !expected.chars().all(|c| c.is_ascii_hexdigit()) {
            eyre::bail!("`{namespace}/{name}@{version}` has a malformed pinned archive checksum");
        }

        let fallback_dir = self.cache_root.join("fallback").join(namespace).join(name);
        let repo_dir = fallback_dir.join(version);
        let marker = fallback_dir.join(format!("{version}.sha256"));

        // Serialize concurrent fallback builds for the same package version.
        // Holding this exclusive lock from cache-hit inspection through atomic
        // installation guarantees that parallel `dora build` processes sharing
        // `~/.cache` never delete each other's half-built checkout and only
        // download the archive once.
        let _fallback_lock = lock_fallback_cache(&self.cache_root, namespace, name, version)?;

        if repo_dir.join(".git").is_dir() {
            let marker_matches = fs::read_to_string(&marker)
                .map(|cached| cached.trim().eq_ignore_ascii_case(&expected))
                .unwrap_or(false);
            if marker_matches {
                let rev = git(&repo_dir, &["rev-parse", "HEAD"])?;
                return Ok(Some(FallbackSource {
                    repo: file_url(&repo_dir)?,
                    repo_dir,
                    commit_hash: rev,
                }));
            }
        }

        let url = format!(
            "{}/api/v1/packages/{namespace}/{name}/{version}/download",
            self.base
        );
        let response = self
            .client
            .get(&url)
            .send()
            .with_context(|| format!("failed to reach registry archive `{url}`"))?;
        let status = response.status();
        if status == reqwest::StatusCode::NOT_FOUND {
            return Ok(None);
        }
        if !status.is_success() {
            let detail = read_limited(response, MAX_ERROR_BYTES, "registry error body")
                .map(|bytes| sanitize_registry_text(String::from_utf8_lossy(&bytes).trim()))
                .unwrap_or_default();
            bail!(
                "registry archive returned {status} for `{namespace}/{name}@{version}`{}",
                if detail.is_empty() {
                    String::new()
                } else {
                    format!(": {detail}")
                }
            );
        }
        let bytes = read_limited(response, MAX_ARCHIVE_BYTES, "registry archive")?;
        let actual = sha256_hex(&bytes);
        if actual != expected {
            bail!(
                "registry archive checksum mismatch for `{namespace}/{name}@{version}`: \
                 pinned {expected}, downloaded {actual}"
            );
        }

        // Stage extraction and git commit in a sibling temp directory on the
        // same filesystem as `repo_dir` so the final `fs::rename` is atomic
        // and never fails with cross-device link errors (EXDEV). If anything
        // fails before `staging.keep()`, `TempDir` cleans up automatically.
        fs::create_dir_all(&fallback_dir)
            .with_context(|| format!("failed to create `{}`", fallback_dir.display()))?;
        // Reclaim any staging/marker leftovers from a previous hard crash
        // (SIGKILL / panic=abort) for this exact version while we hold its
        // exclusive lock. The trailing `~` separator is forbidden by
        // `validate_component` (which permits `-` for prereleases), so cleaning
        // `1.0.0` can never match a concurrent `1.0.0-rc.1` build's temp dirs.
        cleanup_stale_fallback_temps(&fallback_dir, version);
        let staging_prefix = format!(".staging-{version}~");
        let staging = tempfile::Builder::new()
            .prefix(&staging_prefix)
            .tempdir_in(&fallback_dir)
            .with_context(|| {
                format!(
                    "failed to create fallback staging dir in `{}`",
                    fallback_dir.display()
                )
            })?;
        extract_archive(&bytes, staging.path())?;
        // Defense-in-depth catch-all: refuse to initialize over an archive that
        // somehow materialized `.git` (e.g. via OS-specific path aliasing).
        if fs::symlink_metadata(staging.path().join(".git")).is_ok() {
            bail!("registry archive attempted to populate `.git`");
        }
        // `--template=` avoids copying user-configured `init.templateDir` hooks
        // into the fallback repository.
        git(
            staging.path(),
            &[
                "-c",
                "core.hooksPath=",
                "-c",
                "core.attributesFile=",
                "init",
                "--quiet",
                "--template=",
            ],
        )?;
        let commit_hash = commit_fallback_tree(staging.path(), namespace, name, version)?;

        // Drop any stale/unverified previous checkout (and its marker) before
        // renaming into place; on Windows `fs::rename` fails if the target
        // directory already exists.
        let _ = fs::remove_file(&marker);
        if repo_dir.exists() {
            fs::remove_dir_all(&repo_dir)
                .with_context(|| format!("failed to clear `{}`", repo_dir.display()))?;
        }
        let staging_path = staging.keep();
        if let Err(error) = fs::rename(&staging_path, &repo_dir) {
            let _ = fs::remove_dir_all(&staging_path);
            return Err(error)
                .with_context(|| format!("failed to install `{}`", repo_dir.display()));
        }

        // Persist the checksum marker atomically so a crash mid-write cannot
        // leave a partial marker behind.
        let marker_prefix = format!(".marker-{version}~");
        let mut marker_tmp = tempfile::Builder::new()
            .prefix(&marker_prefix)
            .tempfile_in(&fallback_dir)
            .with_context(|| format!("failed to stage marker in `{}`", fallback_dir.display()))?;
        std::io::Write::write_all(&mut marker_tmp, format!("{expected}\n").as_bytes())
            .with_context(|| format!("failed to write marker for `{}`", marker.display()))?;
        marker_tmp
            .persist(&marker)
            .map_err(|err| err.error)
            .with_context(|| format!("failed to record `{}`", marker.display()))?;

        Ok(Some(FallbackSource {
            repo: file_url(&repo_dir)?,
            repo_dir,
            commit_hash,
        }))
    }
}

fn lock_package_cache(
    cache_root: &Path,
    namespace: &str,
    name: &str,
) -> eyre::Result<std::fs::File> {
    lock_cache_file(cache_root, &format!("{namespace}--{name}.lock"))
}

fn lock_fallback_cache(
    cache_root: &Path,
    namespace: &str,
    name: &str,
    version: &str,
) -> eyre::Result<std::fs::File> {
    lock_cache_file(
        cache_root,
        &format!("fallback--{namespace}--{name}--{version}.lock"),
    )
}

fn lock_cache_file(cache_root: &Path, filename: &str) -> eyre::Result<std::fs::File> {
    let lock_dir = cache_root.join(".locks");
    fs::create_dir_all(&lock_dir)
        .with_context(|| format!("failed to create `{}`", lock_dir.display()))?;
    let path = lock_dir.join(filename);
    let file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .open(&path)
        .with_context(|| format!("failed to open cache lock `{}`", path.display()))?;
    file.lock()
        .with_context(|| format!("failed to lock `{}`", path.display()))?;
    Ok(file)
}

fn sha256_hex(bytes: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(bytes);
    hasher
        .finalize()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

fn read_limited(
    mut response: reqwest::blocking::Response,
    limit: u64,
    what: &str,
) -> eyre::Result<Vec<u8>> {
    if let Some(length) = response.content_length()
        && length > limit
    {
        bail!("{what} is {length} bytes, above the {limit}-byte limit");
    }
    let mut bytes = Vec::new();
    response
        .by_ref()
        .take(limit.saturating_add(1))
        .read_to_end(&mut bytes)
        .with_context(|| format!("failed to read {what}"))?;
    if bytes.len() as u64 > limit {
        bail!("{what} exceeds the {limit}-byte limit");
    }
    Ok(bytes)
}

fn file_url(path: &Path) -> eyre::Result<String> {
    let canonical = path
        .canonicalize()
        .with_context(|| format!("failed to canonicalize `{}`", path.display()))?;
    // `format!("file://{}", ...)` breaks on Windows, where canonicalize
    // returns a `\\?\C:\...` path. Let the URL crate build a valid file URL.
    Url::from_file_path(&canonical)
        .map(|url| url.to_string())
        .map_err(|_| eyre::eyre!("failed to build a file URL for `{}`", canonical.display()))
}

fn cleanup_stale_fallback_temps(fallback_dir: &Path, version: &str) {
    // `~` cannot appear in `version` (enforced by `validate_component`), so
    // `1.0.0~` is strictly prefix-disjoint from `1.0.0-rc.1~`.
    let staging_prefix = format!(".staging-{version}~");
    let marker_prefix = format!(".marker-{version}~");
    let Ok(entries) = fs::read_dir(fallback_dir) else {
        return;
    };
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else {
            continue;
        };
        let path = entry.path();
        if name.starts_with(&staging_prefix) {
            let _ = fs::remove_dir_all(&path);
        } else if name.starts_with(&marker_prefix) {
            let _ = fs::remove_file(&path);
        }
    }
}

fn git(dir: &Path, args: &[&str]) -> eyre::Result<String> {
    git_with_env(dir, args, &[])
}

fn git_with_env(dir: &Path, args: &[&str], envs: &[(&str, &str)]) -> eyre::Result<String> {
    let mut command = git_command(Some(dir));
    // Isolate fallback repo operations from system and user global git config
    // (`commit.gpgsign`, `core.hooksPath`, `core.attributesFile`, git-lfs
    // filter drivers, `core.excludesFile`, `core.autocrlf`). Pointing
    // `GIT_CONFIG_GLOBAL` at a nonexistent path inside `.git/` works on
    // Linux, macOS, and Windows without touching the working tree.
    command.env("GIT_CONFIG_NOSYSTEM", "1");
    command.env(
        "GIT_CONFIG_GLOBAL",
        dir.join(".git").join("dora-no-global-gitconfig"),
    );
    // Keep Windows long-path support and ownership-less volumes (FAT/exFAT,
    // some network drives) working even with global git config isolated.
    command.args(["-c", "core.longpaths=true", "-c", "safe.directory=*"]);
    command.args(args);
    for (key, value) in envs {
        command.env(key, value);
    }
    let output = command
        .output()
        .context("failed to run git for registry fallback")?;
    if !output.status.success() {
        bail!(
            "git {} failed: {}",
            args.join(" "),
            String::from_utf8_lossy(&output.stderr).trim()
        );
    }
    Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
}

/// Stage and commit every extracted file in a fallback repository faithfully:
///
/// - `.git/info/attributes` overrides every in-tree `.gitattributes` so line
///   endings, smudge/clean filters, keyword expansion, and working-tree
///   encodings never alter verified archive bytes or fail `git add`.
/// - `core.excludesFile=` + `add -A --force` ensures neither a package's own
///   `.gitignore` nor global excludes silently drop verified files.
/// - `core.hooksPath=`, `core.attributesFile=`, `commit.gpgsign=false`,
///   `--no-gpg-sign`, and `--no-verify` insulate the commit from hooks (in
///   particular `prepare-commit-msg`, which `--no-verify` alone does not skip)
///   and GPG signing configuration.
/// - Explicit `GIT_AUTHOR_*` / `GIT_COMMITTER_*` env vars override any
///   inherited CI/devcontainer identity variables and fix epoch-0 dates so the
///   commit hash is deterministic across runs on the same host.
fn commit_fallback_tree(
    repo_dir: &Path,
    namespace: &str,
    name: &str,
    version: &str,
) -> eyre::Result<String> {
    let info_dir = repo_dir.join(".git").join("info");
    fs::create_dir_all(&info_dir)
        .with_context(|| format!("failed to create `{}`", info_dir.display()))?;
    fs::write(
        info_dir.join("attributes"),
        "* -text -eol -filter -ident -working-tree-encoding\n",
    )
    .with_context(|| {
        format!(
            "failed to write `{}`",
            info_dir.join("attributes").display()
        )
    })?;

    git(
        repo_dir,
        &[
            "-c",
            "core.hooksPath=",
            "-c",
            "core.attributesFile=",
            "-c",
            "core.excludesFile=",
            "-c",
            "core.autocrlf=false",
            "add",
            "-A",
            "--force",
        ],
    )?;
    let message = format!("registry fallback {namespace}/{name}@{version}");
    git_with_env(
        repo_dir,
        &[
            "-c",
            "core.hooksPath=",
            "-c",
            "core.attributesFile=",
            "-c",
            "commit.gpgsign=false",
            "-c",
            "core.autocrlf=false",
            "commit",
            "-q",
            "--no-gpg-sign",
            "--no-verify",
            "-m",
            &message,
        ],
        &[
            ("GIT_AUTHOR_NAME", FALLBACK_COMMIT_NAME),
            ("GIT_AUTHOR_EMAIL", FALLBACK_COMMIT_EMAIL),
            ("GIT_AUTHOR_DATE", FALLBACK_COMMIT_DATE),
            ("GIT_COMMITTER_NAME", FALLBACK_COMMIT_NAME),
            ("GIT_COMMITTER_EMAIL", FALLBACK_COMMIT_EMAIL),
            ("GIT_COMMITTER_DATE", FALLBACK_COMMIT_DATE),
        ],
    )?;
    git(repo_dir, &["rev-parse", "HEAD"])
}

fn extract_archive(archive: &[u8], dest: &Path) -> eyre::Result<()> {
    extract_archive_with_limit(archive, dest, MAX_ARCHIVE_EXPANDED_BYTES)
}

/// Extract a checksum-verified `.tar.gz` package archive into `dest`.
///
/// Enforces:
/// - entry count cap (`MAX_ARCHIVE_ENTRIES`);
/// - expanded byte cap (`max_expanded_bytes`) checked both up front via
///   `entry.size()` (which resolves PAX `size` extensions) and while copying
///   via `.take(remaining + 1)` so a crafted PAX header can never exceed the cap;
/// - regular files and directories only (rejects symlinks, hard links, devices,
///   FIFOs, and GNU sparse files);
/// - path containment (`Normal` and `CurDir` components only, preventing `..`
///   and Windows rooted-path escapes) while skipping `.git` directories at any
///   depth (case-insensitively for macOS/Windows) so archive entries cannot
///   clobber git metadata or create nested gitlinks;
/// - Unix executable bit preservation mapped safely to `0o755` / `0o644`
///   (matching git's file modes without ever setting setuid/setgid/read-only).
fn extract_archive_with_limit(
    archive: &[u8],
    dest: &Path,
    max_expanded_bytes: u64,
) -> eyre::Result<()> {
    let decoder = flate2::read::GzDecoder::new(std::io::Cursor::new(archive));
    let mut archive = tar::Archive::new(decoder);
    let mut total = 0u64;
    let mut entry_count = 0usize;
    for entry in archive.entries().context("invalid registry archive")? {
        entry_count += 1;
        if entry_count > MAX_ARCHIVE_ENTRIES {
            bail!("registry archive has more than {MAX_ARCHIVE_ENTRIES} entries");
        }
        let mut entry = entry.context("invalid registry archive entry")?;
        let entry_type = entry.header().entry_type();
        // tar metadata records (PAX/GNU long names) are not files to extract;
        // the tar crate already resolves their payloads for the real entries.
        if entry_type.is_pax_global_extensions()
            || entry_type.is_pax_local_extensions()
            || entry_type.is_gnu_longname()
            || entry_type.is_gnu_longlink()
        {
            continue;
        }
        if entry_type.is_symlink()
            || entry_type.is_hard_link()
            || entry_type.is_fifo()
            || entry_type.is_character_special()
            || entry_type.is_block_special()
            || entry_type.is_gnu_sparse()
        {
            bail!("registry archive contains an unsupported entry type");
        }
        if !(entry_type.is_file() || entry_type.is_dir()) {
            bail!("registry archive contains a non-file, non-directory entry");
        }
        let path = entry
            .path()
            .context("invalid registry archive path")?
            .into_owned();
        let relative = path.as_path();
        // Accept only relative normal/current-dir components. On Windows a
        // rooted path without a drive prefix (e.g. `/Users/...`) is not
        // `is_absolute()`, and joining it can escape the extraction root.
        if relative.components().any(|component| {
            !matches!(
                component,
                std::path::Component::Normal(_) | std::path::Component::CurDir
            )
        }) {
            bail!("registry archive path escapes its root");
        }
        // Reject Windows/NTFS `.git` aliases (`.git.`, `.git `, `GIT~1`) and
        // NTFS alternate data stream / drive-letter colons (`:`), which would
        // either alias `.git` on Windows or make `git add` fail under
        // `protectNTFS` on all platforms.
        if relative.components().any(|component| {
            matches!(
                component,
                std::path::Component::Normal(name) if is_unsafe_git_or_ntfs_component(name)
            )
        }) {
            bail!("registry archive contains an unsafe path component");
        }
        // Skip `.git` directories (case-insensitively for macOS/Windows): the
        // fallback is initialized as a fresh git repo and must never inherit
        // archive git metadata or nested gitlinks. Note `.gitignore`/`.github`
        // are distinct names and are preserved.
        if relative.components().any(|component| {
            matches!(
                component,
                std::path::Component::Normal(name)
                    if name.to_str().is_some_and(|s| s.eq_ignore_ascii_case(".git"))
            )
        }) {
            continue;
        }
        let target = dest.join(relative);
        if entry_type.is_dir() {
            fs::create_dir_all(&target)?;
            continue;
        }
        // Check `entry.size()` (not `entry.header().size()`, which ignores PAX
        // `size` extensions) to fail fast before touching disk, then bound the
        // actual copy to `remaining + 1` bytes as defense-in-depth.
        let remaining = max_expanded_bytes.saturating_sub(total);
        if entry.size() > remaining {
            bail!(
                "registry archive expands to more than {max_expanded_bytes} bytes ({} MiB)",
                max_expanded_bytes / (1024 * 1024)
            );
        }
        if let Some(parent) = target.parent() {
            fs::create_dir_all(parent)?;
        }
        let mut out = fs::File::create(&target)?;
        let written = std::io::copy(
            &mut entry.by_ref().take(remaining.saturating_add(1)),
            &mut out,
        )?;
        total = total.saturating_add(written);
        if total > max_expanded_bytes {
            bail!(
                "registry archive expands to more than {max_expanded_bytes} bytes ({} MiB)",
                max_expanded_bytes / (1024 * 1024)
            );
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            if let Ok(mode) = entry.header().mode() {
                // Mirror git's regular-file permission model (100755 vs 100644)
                // so executable scripts remain runnable without ever applying
                // setuid/setgid/sticky/world-writable or read-only modes.
                let perms = if mode & 0o111 != 0 { 0o755 } else { 0o644 };
                fs::set_permissions(&target, fs::Permissions::from_mode(perms))?;
            }
        }
    }
    Ok(())
}

/// True for path components that alias `.git` under Win32/NTFS normalization
/// (`.git.`, `.git `, `GIT~1`, `.git::$INDEX_ALLOCATION`, `GIT~1:$DATA`) or,
/// on Windows, carry any colon (`:` — NTFS alternate data streams / drive
/// syntax). Exact `.git` (case-insensitive) returns `false` because callers
/// explicitly skip it; regular Unix filenames containing colons (e.g. ISO
/// timestamps) are allowed on non-Windows platforms.
fn is_unsafe_git_or_ntfs_component(name: &std::ffi::OsStr) -> bool {
    let Some(s) = name.to_str() else {
        return false;
    };
    #[cfg(windows)]
    if s.contains(':') {
        return true;
    }
    let base = s.split(':').next().unwrap_or(s);
    let trimmed = base.trim_end_matches(['.', ' ']);
    if trimmed.eq_ignore_ascii_case(".git") && !s.eq_ignore_ascii_case(".git") {
        return true;
    }
    // NTFS 8.3 short-name aliases for `.git` (`GIT~1`, `git~12`, etc.).
    let lower = trimmed.to_ascii_lowercase();
    if let Some(digits) = lower.strip_prefix("git~")
        && !digits.is_empty()
        && digits.bytes().all(|b| b.is_ascii_digit())
    {
        return true;
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::io::Write;

    #[test]
    fn there_is_no_default_registry() {
        assert_eq!(registry_url_from(None), None);
        assert_eq!(registry_url_from(Some("")), None);
        assert_eq!(registry_url_from(Some("  ")), None);
        assert_eq!(
            registry_url_from(Some("http://127.0.0.1:8080/")).as_deref(),
            Some("http://127.0.0.1:8080")
        );
    }

    #[test]
    fn validates_https_and_loopback_http() {
        assert!(validate_registry_url_with("https://hub.example.com", None).is_ok());
        assert!(validate_registry_url_with("http://127.0.0.1:8080", None).is_ok());
        assert!(validate_registry_url_with("http://localhost:8080", None).is_ok());
        assert!(validate_registry_url_with("http://example.com", None).is_err());
        assert!(validate_registry_url_with("ftp://hub.example.com", None).is_err());
    }

    #[test]
    fn sparse_prefix_matches_cargo_layout() {
        assert_eq!(sparse_prefix("a"), "1");
        assert_eq!(sparse_prefix("ab"), "2");
        assert_eq!(sparse_prefix("abc"), "3/a");
        assert_eq!(sparse_prefix("hello-world"), "he/ll");
    }

    #[test]
    fn parses_git_source_objects() {
        let source = json!({"kind":"git","git":{"repo":"https://example.com/repo","rev":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"}});
        let spec = source_spec(&source).unwrap();
        assert_eq!(spec.git.as_deref(), Some("https://example.com/repo"));
        assert_eq!(
            spec.rev.as_deref(),
            Some("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa")
        );
    }

    #[test]
    fn parses_hosted_artifacts() {
        let source = json!({
            "kind": "hosted",
            "artifact": {
                "url": "https://hub.example.com/api/v1/packages/acme/hello/1.0.0/download",
                "sha256": "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb",
                "platforms": ["linux-x86_64"]
            }
        });
        let spec = source_spec(&source).unwrap();
        assert_eq!(spec.binary.len(), 1);
        assert_eq!(spec.binary[0].platform, "linux-x86_64");
    }

    #[test]
    fn fetches_and_materializes_a_sparse_index() {
        use std::{io::Read, net::TcpListener, thread};

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind test server");
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept request");
            let mut request = [0u8; 4096];
            let _ = stream.read(&mut request);
            let entry = json!({
                "name": "hello-world",
                "namespace": "acme",
                "vers": "0.1.0",
                "manifest": {
                    "apiVersion": 1,
                    "name": "hello-world",
                    "namespace": "acme",
                    "runtime": "python",
                    "entrypoint": "hello.py"
                },
                "source": {
                    "kind": "git",
                    "git": {
                        "repo": "https://example.com/acme/hello-world",
                        "rev": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
                    }
                },
                "yanked": false
            });
            let body = format!("{entry}\n");
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            stream.write_all(response.as_bytes()).unwrap();
        });

        let cache = tempfile::tempdir().unwrap();
        let mut client = RegistryClient::with_base(
            &format!("http://{address}"),
            cache.path().to_path_buf(),
            false,
        )
        .unwrap();
        let dir = client.catalog_dir("acme", "hello-world").unwrap();
        let catalog = crate::index::IndexCatalog::open(dir).unwrap();
        let reference = crate::reference::PackageRef::parse("acme/hello-world@^0.1").unwrap();
        let resolved = catalog.resolve(&reference).unwrap();
        assert_eq!(resolved.version.to_string(), "0.1.0");
        assert_eq!(resolved.entry.manifest.entrypoint, "hello.py".to_string());
        server.join().unwrap();
    }

    fn test_archive() -> Vec<u8> {
        use std::io::Write;

        let body = b"print('hi')\n";
        let mut builder = tar::Builder::new(Vec::new());
        let mut header = tar::Header::new_gnu();
        header.set_path("hello.py").unwrap();
        header.set_size(body.len() as u64);
        header.set_mode(0o644);
        header.set_cksum();
        builder.append(&header, &body[..]).unwrap();
        let tar = builder.into_inner().unwrap();
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        gz.write_all(&tar).unwrap();
        gz.finish().unwrap()
    }

    fn serve_archive_once(body: Vec<u8>) -> (String, std::thread::JoinHandle<()>) {
        use std::{io::Read, net::TcpListener, thread};

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind test server");
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept request");
            let mut request = [0u8; 4096];
            let _ = stream.read(&mut request);
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            stream.write_all(response.as_bytes()).unwrap();
            stream.write_all(&body).unwrap();
        });
        (format!("http://{address}"), server)
    }

    #[test]
    fn extraction_rejects_symlink_entries() {
        use std::io::Write;

        let mut builder = tar::Builder::new(Vec::new());
        let mut header = tar::Header::new_gnu();
        header.set_entry_type(tar::EntryType::Symlink);
        header.set_path("escape").unwrap();
        header.set_link_name("/etc/passwd").unwrap();
        header.set_size(0);
        header.set_mode(0o777);
        header.set_cksum();
        builder.append(&header, &[][..]).unwrap();
        let tar = builder.into_inner().unwrap();
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        gz.write_all(&tar).unwrap();
        let archive = gz.finish().unwrap();

        let dest = tempfile::tempdir().unwrap();
        let err = extract_archive(&archive, dest.path()).unwrap_err();
        assert!(
            format!("{err:#}").contains("unsupported entry type"),
            "unexpected error: {err:#}"
        );
        assert!(!dest.path().join("escape").exists());
    }

    #[test]
    fn offline_registry_search_refuses_network() {
        let cache = tempfile::tempdir().unwrap();
        let client =
            RegistryClient::with_base("http://127.0.0.1:1", cache.path().to_path_buf(), true)
                .unwrap();
        let err = client.search("hello").unwrap_err();
        assert!(
            format!("{err:#}").contains("requires network access"),
            "unexpected error: {err:#}"
        );
    }

    #[test]
    fn fallback_verifies_archive_checksum_and_reuses_cache() {
        let archive = test_archive();
        let expected = sha256_hex(&archive);
        let (base, server) = serve_archive_once(archive);
        let cache = tempfile::tempdir().unwrap();
        let client = RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();

        let first = client
            .fallback_source("acme", "hello", "0.1.0", Some(&expected))
            .unwrap()
            .expect("fallback archive");
        // the second call must use the checksum marker instead of the network;
        // the test server only accepts one request.
        let second = client
            .fallback_source("acme", "hello", "0.1.0", Some(&expected))
            .unwrap()
            .expect("cached fallback");
        assert_eq!(first.commit_hash, second.commit_hash);
        server.join().unwrap();
    }

    #[test]
    fn fallback_rejects_archive_checksum_mismatch() {
        let archive = test_archive();
        let (base, server) = serve_archive_once(archive);
        let cache = tempfile::tempdir().unwrap();
        let client = RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();
        let err = client
            .fallback_source("acme", "hello", "0.1.0", Some(&"0".repeat(64)))
            .unwrap_err();
        assert!(
            format!("{err:#}").contains("checksum mismatch"),
            "unexpected error: {err:#}"
        );
        server.join().unwrap();
    }

    #[test]
    fn fallback_refuses_a_pin_without_checksum() {
        let cache = tempfile::tempdir().unwrap();
        let client =
            RegistryClient::with_base("http://127.0.0.1:1", cache.path().to_path_buf(), false)
                .unwrap();
        let err = client
            .fallback_source("acme", "hello", "0.1.0", None)
            .unwrap_err();
        assert!(
            format!("{err:#}").contains("no pinned archive checksum"),
            "unexpected error: {err:#}"
        );
    }

    #[test]
    fn rejects_hosted_artifacts_without_platforms() {
        let source = json!({
            "kind": "hosted",
            "artifact": {
                "url": "https://example.com/node",
                "sha256": "a".repeat(64)
            }
        });
        let err = source_spec(&source).unwrap_err();
        assert!(
            format!("{err:#}").contains("no `platforms` list"),
            "unexpected error: {err:#}"
        );
    }

    #[test]
    fn cache_keys_do_not_collide_on_punctuation() {
        assert_ne!(
            cache_key("https://hub.example"),
            cache_key("https://hubex.ample")
        );
    }

    #[test]
    fn rejects_unsafe_components() {
        assert!(validate_component("name", "../etc").is_err());
        assert!(validate_component("name", "ok-name").is_ok());
    }

    fn build_pax_oversized_archive(pax_size: u64) -> Vec<u8> {
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());

        // Format a PAX extended header record: `<len> size=<pax_size>\n`.
        let suffix = format!(" size={pax_size}\n");
        let mut len = suffix.len() + 1;
        while format!("{len}{suffix}").len() != len {
            len = format!("{len}{suffix}").len();
        }
        let pax_record = format!("{len}{suffix}");

        let mut pax_header = tar::Header::new_ustar();
        pax_header.set_entry_type(tar::EntryType::XHeader);
        pax_header.set_path("PaxHeaders/big.bin").unwrap();
        pax_header.set_size(pax_record.len() as u64);
        pax_header.set_mode(0o644);
        pax_header.set_cksum();
        gz.write_all(pax_header.as_bytes()).unwrap();
        gz.write_all(pax_record.as_bytes()).unwrap();
        let pax_pad = (512 - (pax_record.len() % 512)) % 512;
        if pax_pad > 0 {
            gz.write_all(&vec![0u8; pax_pad]).unwrap();
        }

        // Ustar header advertises size 0 while the PAX record declares `pax_size`.
        let mut file_header = tar::Header::new_ustar();
        file_header.set_entry_type(tar::EntryType::Regular);
        file_header.set_path("big.bin").unwrap();
        file_header.set_size(0);
        file_header.set_mode(0o644);
        file_header.set_cksum();
        gz.write_all(file_header.as_bytes()).unwrap();

        let zeros = [0u8; 64 * 1024];
        let mut remaining = pax_size;
        while remaining > 0 {
            let chunk = remaining.min(zeros.len() as u64) as usize;
            gz.write_all(&zeros[..chunk]).unwrap();
            remaining -= chunk as u64;
        }
        let data_pad = (512 - ((pax_size % 512) as usize)) % 512;
        if data_pad > 0 {
            gz.write_all(&vec![0u8; data_pad]).unwrap();
        }
        // Two 512-byte zero blocks terminate a tar stream.
        gz.write_all(&[0u8; 1024]).unwrap();
        gz.finish().unwrap()
    }

    #[test]
    fn extraction_rejects_pax_size_bypassing_limit() {
        // 201 MiB declared via PAX `size` with ustar header size = 0.
        let archive = build_pax_oversized_archive(201 * 1024 * 1024);
        let dest = tempfile::tempdir().unwrap();
        let err = extract_archive(&archive, dest.path()).unwrap_err();
        assert!(
            format!("{err:#}").contains("200 MiB"),
            "expected 200 MiB expansion error, got: {err:#}"
        );
    }

    #[test]
    fn insecure_registry_flag_rejects_falsy_values() {
        let url = "http://registry.example.com";
        for falsy in [
            None,
            Some(""),
            Some("  "),
            Some("0"),
            Some("false"),
            Some("FALSE"),
            Some("no"),
        ] {
            assert!(
                validate_registry_url_with(url, falsy).is_err(),
                "cleartext URL must be rejected when env is {falsy:?}"
            );
        }
        for truthy in [Some("1"), Some(" 1 "), Some("true"), Some("TRUE")] {
            assert!(
                validate_registry_url_with(url, truthy).is_ok(),
                "cleartext URL should be allowed when env is {truthy:?}"
            );
        }
    }

    fn build_fidelity_archive() -> Vec<u8> {
        let mut builder = tar::Builder::new(Vec::new());
        for (path, mode, body) in [
            (".gitignore", 0o644u32, b"*.so\n".as_slice()),
            ("libfoo.so", 0o644u32, b"shared-object-bytes\n".as_slice()),
            ("run.sh", 0o755u32, b"#!/bin/sh\necho hi\n".as_slice()),
        ] {
            let mut header = tar::Header::new_gnu();
            header.set_path(path).unwrap();
            header.set_size(body.len() as u64);
            header.set_mode(mode);
            header.set_cksum();
            builder.append(&header, body).unwrap();
        }
        let tar = builder.into_inner().unwrap();
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        gz.write_all(&tar).unwrap();
        gz.finish().unwrap()
    }

    fn serve_archive_until_stopped(
        body: Vec<u8>,
    ) -> (
        String,
        std::sync::Arc<std::sync::atomic::AtomicBool>,
        std::thread::JoinHandle<()>,
    ) {
        use std::{
            io::Read,
            net::TcpListener,
            sync::{
                Arc,
                atomic::{AtomicBool, Ordering},
            },
            thread,
        };

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind test server");
        listener.set_nonblocking(true).unwrap();
        let address = listener.local_addr().unwrap();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_flag = Arc::clone(&stop);
        let server = thread::spawn(move || {
            while !stop_flag.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((mut stream, _)) => {
                        let _ = stream.set_nonblocking(false);
                        let mut request = [0u8; 4096];
                        let _ = stream.read(&mut request);
                        let response = format!(
                            "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                            body.len()
                        );
                        let _ = stream.write_all(response.as_bytes());
                        let _ = stream.write_all(&body);
                    }
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(5));
                    }
                    Err(_) => break,
                }
            }
        });
        (format!("http://{address}"), stop, server)
    }

    #[test]
    fn fallback_preserves_ignored_files_exec_bit_and_deterministic_commit() {
        use std::sync::atomic::Ordering;

        let archive = build_fidelity_archive();
        let expected = sha256_hex(&archive);
        let (base, stop, server) = serve_archive_until_stopped(archive);

        let cache_a = tempfile::tempdir().unwrap();
        let client_a =
            RegistryClient::with_base(&base, cache_a.path().to_path_buf(), false).unwrap();
        let first = client_a
            .fallback_source("acme", "fid", "1.0.0", Some(&expected))
            .unwrap()
            .expect("first fallback");

        let repo_a = cache_a.path().join("fallback/acme/fid/1.0.0");
        let tree = git(&repo_a, &["ls-tree", "-r", "HEAD"]).unwrap();
        assert!(tree.contains(".gitignore"), "missing .gitignore: {tree}");
        assert!(
            tree.contains("libfoo.so"),
            "gitignored file was dropped from fallback commit: {tree}"
        );
        #[cfg(unix)]
        assert!(
            tree.lines()
                .any(|line| line.starts_with("100755 blob ") && line.ends_with("\trun.sh")),
            "executable bit was lost in fallback commit: {tree}"
        );
        let author_ts = git(&repo_a, &["show", "-s", "--format=%at", "HEAD"]).unwrap();
        assert_eq!(
            author_ts, "0",
            "fallback commit timestamp should be deterministic epoch 0"
        );

        let cache_b = tempfile::tempdir().unwrap();
        let client_b =
            RegistryClient::with_base(&base, cache_b.path().to_path_buf(), false).unwrap();
        let second = client_b
            .fallback_source("acme", "fid", "1.0.0", Some(&expected))
            .unwrap()
            .expect("second fallback");
        assert_eq!(
            first.commit_hash, second.commit_hash,
            "identical archive should yield identical fallback commit hash"
        );

        stop.store(true, Ordering::Relaxed);
        server.join().unwrap();
    }

    #[test]
    fn concurrent_fallbacks_for_same_package_succeed() {
        use std::sync::atomic::Ordering;

        let archive = test_archive();
        let expected = sha256_hex(&archive);
        let (base, stop, server) = serve_archive_until_stopped(archive);

        for round in 0..5 {
            let cache = tempfile::tempdir().unwrap();
            let cache_root = cache.path().to_path_buf();
            let mut handles = Vec::new();
            for _ in 0..8 {
                let base = base.clone();
                let cache_root = cache_root.clone();
                let expected = expected.clone();
                handles.push(std::thread::spawn(move || {
                    let client = RegistryClient::with_base(&base, cache_root, false).unwrap();
                    client.fallback_source("acme", "race", "1.0.0", Some(&expected))
                }));
            }
            let mut commits = Vec::new();
            for handle in handles {
                let res = handle
                    .join()
                    .expect("worker thread panicked")
                    .unwrap_or_else(|err| panic!("round {round} fallback failed: {err:#}"))
                    .expect("fallback archive");
                commits.push(res.commit_hash);
            }
            assert!(
                commits.windows(2).all(|w| w[0] == w[1]),
                "concurrent fallbacks returned mismatched commits in round {round}: {commits:?}"
            );
        }

        stop.store(true, Ordering::Relaxed);
        server.join().unwrap();
    }

    #[test]
    fn fallback_commit_ignores_repo_gpgsign_and_excludes() {
        let dir = tempfile::tempdir().unwrap();
        git(dir.path(), &["init", "--quiet", "--template="]).unwrap();
        // Simulate a user's global git config enabling GPG signing with an
        // unreachable signer and a global excludes file matching `*.so`.
        let global_ignore = dir.path().join(".global-ignore-outside");
        fs::write(&global_ignore, "*.so\n").unwrap();
        git(dir.path(), &["config", "commit.gpgsign", "true"]).unwrap();
        git(dir.path(), &["config", "gpg.program", "/nonexistent-gpg"]).unwrap();
        git(
            dir.path(),
            &[
                "config",
                "core.excludesFile",
                &global_ignore.to_string_lossy(),
            ],
        )
        .unwrap();

        fs::write(dir.path().join("libfoo.so"), b"binary\n").unwrap();
        let commit = commit_fallback_tree(dir.path(), "acme", "signed", "1.0.0")
            .expect("commit_fallback_tree must bypass commit.gpgsign and excludes");
        assert_eq!(commit.len(), 40);
        let tree = git(dir.path(), &["ls-tree", "-r", "HEAD"]).unwrap();
        assert!(tree.contains("libfoo.so"), "excluded file missing: {tree}");
    }

    #[test]
    fn extraction_skips_git_metadata_case_insensitively_but_keeps_gitignore() {
        let mut builder = tar::Builder::new(Vec::new());
        for (path, body) in [
            (".git/config", b"[core]\n".as_slice()),
            (".GIT/hooks/pre-commit", b"#!/bin/sh\n".as_slice()),
            ("sub/.git/HEAD", b"ref: refs/heads/main\n".as_slice()),
            (".gitignore", b"*.log\n".as_slice()),
            ("src/main.rs", b"fn main() {}\n".as_slice()),
        ] {
            let mut header = tar::Header::new_gnu();
            header.set_path(path).unwrap();
            header.set_size(body.len() as u64);
            header.set_mode(0o644);
            header.set_cksum();
            builder.append(&header, body).unwrap();
        }
        let tar = builder.into_inner().unwrap();
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        gz.write_all(&tar).unwrap();
        let archive = gz.finish().unwrap();

        let dest = tempfile::tempdir().unwrap();
        extract_archive(&archive, dest.path()).unwrap();
        assert!(!dest.path().join(".git").exists());
        assert!(!dest.path().join(".GIT").exists());
        assert!(!dest.path().join("sub/.git").exists());
        assert!(dest.path().join(".gitignore").is_file());
        assert!(dest.path().join("src/main.rs").is_file());
    }

    #[test]
    fn fallback_commit_ignores_hooks_and_gitattributes_rewrites() {
        let dir = tempfile::tempdir().unwrap();
        git(dir.path(), &["init", "--quiet", "--template="]).unwrap();

        // Configure a `prepare-commit-msg` hook (which `--no-verify` alone does
        // NOT bypass) that always fails if invoked.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let repo_hooks = dir.path().join(".git/test-hooks");
            fs::create_dir_all(&repo_hooks).unwrap();
            let repo_hook = repo_hooks.join("prepare-commit-msg");
            fs::write(&repo_hook, "#!/bin/sh\nexit 1\n").unwrap();
            fs::set_permissions(&repo_hook, fs::Permissions::from_mode(0o755)).unwrap();
            git(
                dir.path(),
                &["config", "core.hooksPath", &repo_hooks.to_string_lossy()],
            )
            .unwrap();
        }

        // In-tree `.gitattributes` attempting both CRLF normalization and a
        // working-tree encoding conversion must not alter blobs or fail `add`.
        fs::write(
            dir.path().join(".gitattributes"),
            "*.txt text=auto\n*.enc working-tree-encoding=UTF-16\n",
        )
        .unwrap();
        fs::write(dir.path().join("data.txt"), b"line1\r\nline2\r\n").unwrap();
        fs::write(dir.path().join("raw.enc"), b"plain-ascii\n").unwrap();

        commit_fallback_tree(dir.path(), "acme", "attrs", "1.0.0")
            .expect("commit_fallback_tree must bypass hooks and .gitattributes");

        let blob = git_command(Some(dir.path()))
            .args(["cat-file", "blob", "HEAD:data.txt"])
            .output()
            .unwrap();
        assert!(blob.status.success());
        assert_eq!(
            blob.stdout, b"line1\r\nline2\r\n",
            "CRLF bytes were rewritten by .gitattributes"
        );
        let ident = git(
            dir.path(),
            &["show", "-s", "--format=%an <%ae>|%cn <%ce>", "HEAD"],
        )
        .unwrap();
        assert_eq!(
            ident,
            format!(
                "{FALLBACK_COMMIT_NAME} <{FALLBACK_COMMIT_EMAIL}>|{FALLBACK_COMMIT_NAME} <{FALLBACK_COMMIT_EMAIL}>"
            )
        );
    }

    #[test]
    fn extraction_rejects_windows_git_aliases_and_ntfs_streams() {
        for bad_path in [
            ".git./config",
            ".git /config",
            ".git::$INDEX_ALLOCATION/config",
            "GIT~1/config",
            "GIT~1:$DATA/config",
        ] {
            let mut builder = tar::Builder::new(Vec::new());
            let mut header = tar::Header::new_gnu();
            header.set_path(bad_path).unwrap();
            header.set_size(1);
            header.set_mode(0o644);
            header.set_cksum();
            builder.append(&header, b"x".as_slice()).unwrap();
            let tar = builder.into_inner().unwrap();
            let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
            gz.write_all(&tar).unwrap();
            let archive = gz.finish().unwrap();

            let dest = tempfile::tempdir().unwrap();
            assert!(
                extract_archive(&archive, dest.path()).is_err(),
                "expected `{bad_path}` to be rejected"
            );
        }

        // Regular filenames containing `:` (e.g. ISO timestamps) are legal on
        // Linux/macOS and must not be rejected there; on Windows `:` denotes
        // NTFS alternate data streams / drive prefixes and is rejected.
        let mut builder = tar::Builder::new(Vec::new());
        let mut header = tar::Header::new_gnu();
        header.set_path("logs/2024-01-01T00:00:00.log").unwrap();
        header.set_size(2);
        header.set_mode(0o644);
        header.set_cksum();
        builder.append(&header, b"ok".as_slice()).unwrap();
        let tar = builder.into_inner().unwrap();
        let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        gz.write_all(&tar).unwrap();
        let archive = gz.finish().unwrap();
        let dest = tempfile::tempdir().unwrap();
        let res = extract_archive(&archive, dest.path());
        #[cfg(windows)]
        assert!(res.is_err(), "colon filenames must be rejected on Windows");
        #[cfg(not(windows))]
        {
            res.expect("colon filenames are legal on Unix and must extract");
            assert!(dest.path().join("logs/2024-01-01T00:00:00.log").is_file());
        }
    }

    #[test]
    fn fallback_cleans_stale_version_staging_but_keeps_other_versions() {
        let archive = test_archive();
        let expected = sha256_hex(&archive);
        let (base, server) = serve_archive_once(archive);
        let cache = tempfile::tempdir().unwrap();
        let fallback_dir = cache.path().join("fallback/acme/hello");
        let stale_staging = fallback_dir.join(".staging-0.1.0~crashed");
        let stale_marker = fallback_dir.join(".marker-0.1.0~crashed");
        let other_staging = fallback_dir.join(".staging-0.2.0~active");
        // Prerelease version sharing the `0.1.0-` prefix must NOT be touched
        // when cleaning up `0.1.0`!
        let prerelease_staging = fallback_dir.join(".staging-0.1.0-rc.1~active");
        let prerelease_marker = fallback_dir.join(".marker-0.1.0-rc.1~active");
        fs::create_dir_all(&stale_staging).unwrap();
        fs::write(stale_staging.join("partial"), b"junk").unwrap();
        fs::write(&stale_marker, b"half").unwrap();
        fs::create_dir_all(&other_staging).unwrap();
        fs::write(other_staging.join("keep"), b"ok").unwrap();
        fs::create_dir_all(&prerelease_staging).unwrap();
        fs::write(prerelease_staging.join("keep"), b"ok").unwrap();
        fs::write(&prerelease_marker, b"live").unwrap();

        let client = RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();
        client
            .fallback_source("acme", "hello", "0.1.0", Some(&expected))
            .unwrap()
            .expect("fallback archive");
        server.join().unwrap();

        assert!(
            !stale_staging.exists(),
            "stale staging dir for 0.1.0 should be cleaned up"
        );
        assert!(
            !stale_marker.exists(),
            "stale marker temp file for 0.1.0 should be cleaned up"
        );
        assert!(
            other_staging.join("keep").is_file(),
            "staging dir for another version must not be touched"
        );
        assert!(
            prerelease_staging.join("keep").is_file(),
            "staging dir for prerelease `0.1.0-rc.1` must not be touched by `0.1.0` cleanup"
        );
        assert!(
            prerelease_marker.is_file(),
            "marker temp file for prerelease `0.1.0-rc.1` must not be touched by `0.1.0` cleanup"
        );
    }

    #[test]
    fn sparse_index_skips_bad_lines_and_degrades_malformed_cksum() {
        use std::{io::Read, net::TcpListener, thread};

        let valid_good = json!({
            "name": "hello-world",
            "namespace": "acme",
            "vers": "0.1.0",
            "manifest": {
                "apiVersion": 1,
                "namespace": "acme",
                "name": "hello-world",
                "runtime": "python",
                "entrypoint": "hello.py"
            },
            "source": {
                "kind": "git",
                "git": "https://github.com/acme/hello-world.git",
                "rev": "a".repeat(40)
            },
            "cksum": "not-a-valid-sha256",
            "yanked": false
        });
        let wrong_ns = json!({
            "name": "hello-world",
            "namespace": "other",
            "vers": "0.2.0",
            "manifest": {
                "apiVersion": 1,
                "namespace": "other",
                "name": "hello-world",
                "runtime": "python",
                "entrypoint": "hello.py"
            },
            "source": {
                "kind": "git",
                "git": "https://github.com/other/hello-world.git",
                "rev": "b".repeat(40)
            },
            "yanked": false
        });
        let body = format!("{{not json}}\n{wrong_ns}\n{valid_good}\n");

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind test server");
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept request");
            let mut request = [0u8; 4096];
            let _ = stream.read(&mut request);
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                body.len(),
                body
            );
            stream.write_all(response.as_bytes()).unwrap();
        });

        let cache = tempfile::tempdir().unwrap();
        let mut client = RegistryClient::with_base(
            &format!("http://{address}"),
            cache.path().to_path_buf(),
            false,
        )
        .unwrap();
        let dir = client.catalog_dir("acme", "hello-world").unwrap();
        server.join().unwrap();

        let catalog = crate::index::IndexCatalog::open(dir).unwrap();
        let reference = crate::reference::PackageRef::parse("acme/hello-world@^0.1").unwrap();
        let resolved = catalog.resolve(&reference).unwrap();
        assert_eq!(resolved.version.to_string(), "0.1.0");
        assert!(
            resolved.entry.archive_sha256.is_none(),
            "malformed cksum must degrade archive_sha256 to None rather than failing resolution"
        );
    }

    #[test]
    fn catalog_snapshots_stay_readable_across_refresh_and_offline() {
        use std::{io::Read, net::TcpListener, thread};

        let make_line = |vers: &str| {
            json!({
                "name": "hello-world",
                "namespace": "acme",
                "vers": vers,
                "manifest": {
                    "apiVersion": 1,
                    "namespace": "acme",
                    "name": "hello-world",
                    "runtime": "python",
                    "entrypoint": "hello.py"
                },
                "source": {
                    "kind": "git",
                    "git": "https://github.com/acme/hello-world.git",
                    "rev": "a".repeat(40)
                },
                "yanked": false
            })
            .to_string()
        };
        let body_v1 = format!("{}\n", make_line("0.1.0"));
        let body_v2 = format!("{}\n{}\n", make_line("0.1.0"), make_line("0.2.0"));

        let listener = TcpListener::bind("127.0.0.1:0").expect("bind test server");
        let address = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            for body in [body_v1, body_v2] {
                let (mut stream, _) = listener.accept().expect("accept request");
                let mut request = [0u8; 4096];
                let _ = stream.read(&mut request);
                let response = format!(
                    "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                    body.len(),
                    body
                );
                stream.write_all(response.as_bytes()).unwrap();
            }
        });

        let cache = tempfile::tempdir().unwrap();
        let base = format!("http://{address}");

        // Client A fetches snapshot 1 (0.1.0 only) and holds its catalog path.
        let mut client_a =
            RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();
        let snapshot_a = client_a.catalog_dir("acme", "hello-world").unwrap();

        // Client B refreshes the same package to snapshot 2 (0.1.0 + 0.2.0).
        let mut client_b =
            RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();
        let snapshot_b = client_b.catalog_dir("acme", "hello-world").unwrap();
        server.join().unwrap();

        assert_ne!(
            snapshot_a, snapshot_b,
            "distinct sparse-index bodies must install distinct immutable snapshots"
        );

        // Client A's earlier snapshot is untouched and still readable.
        let catalog_a = crate::index::IndexCatalog::open(&snapshot_a).unwrap();
        let req_any = crate::reference::PackageRef::parse("acme/hello-world@>=0.1").unwrap();
        assert_eq!(
            catalog_a.resolve(&req_any).unwrap().version.to_string(),
            "0.1.0"
        );

        // An offline client reads the latest pointer (snapshot 2: 0.2.0).
        let mut offline =
            RegistryClient::with_base(&base, cache.path().to_path_buf(), true).unwrap();
        let offline_dir = offline.catalog_dir("acme", "hello-world").unwrap();
        assert_eq!(offline_dir, snapshot_b);
        let catalog_off = crate::index::IndexCatalog::open(&offline_dir).unwrap();
        assert_eq!(
            catalog_off.resolve(&req_any).unwrap().version.to_string(),
            "0.2.0"
        );
    }

    #[test]
    fn materialize_fallback_checkout_uses_short_path_and_reuses() {
        let archive = test_archive();
        let expected = sha256_hex(&archive);
        let (base, server) = serve_archive_once(archive);
        let cache = tempfile::tempdir().unwrap();
        let client = RegistryClient::with_base(&base, cache.path().to_path_buf(), false).unwrap();
        let fallback = client
            .fallback_source("acme", "hello", "0.1.0", Some(&expected))
            .unwrap()
            .expect("fallback archive");
        server.join().unwrap();

        let work_root = tempfile::tempdir().unwrap();
        let first = materialize_fallback_checkout(
            &fallback.repo_dir,
            &fallback.commit_hash,
            work_root.path(),
            "acme/hello@0.1.0",
        )
        .unwrap();
        assert_eq!(
            first.parent(),
            Some(work_root.path().join("hub-fb").as_path())
        );
        assert_eq!(
            fs::read_to_string(first.join("hello.py")).unwrap(),
            "print('hi')\n"
        );

        let second = materialize_fallback_checkout(
            &fallback.repo_dir,
            &fallback.commit_hash,
            work_root.path(),
            "acme/hello@0.1.0",
        )
        .unwrap();
        assert_eq!(first, second);
    }
}
