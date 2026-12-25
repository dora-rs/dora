//! `hub:` reference resolution — the desugar step (spec §10.1, P2.5/P2.7).
//!
//! The CLI rewrites every `hub:` node into a concrete git-sourced node
//! *before dispatch*: the index entry supplies the pinned commit (and
//! optional `subdir`), the package manifest supplies the entrypoint, build
//! command, and typed contracts. Downstream — coordinator, daemons, the
//! lockfile — sees an ordinary git node carrying the optional `subdir` and
//! hub provenance marker on its [`GitSource`].

use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
};

use dora_core::{
    build::validate_subdir,
    manifest::{
        MANIFEST_FILENAME, NodeManifest,
        inject::{InjectionResult, apply_manifest_contracts},
    },
    types::{FieldDef, MetadataDef, TypeDef, TypeParam, TypeRegistry},
};
use dora_hub_client::{
    config::ResolvedConfig,
    index::{IndexCatalog, current_platform},
    reference::PackageRef,
    registry::{REGISTRY_URL_ENV, RegistryClient, configured_registry_url},
    transport::IndexFetcher,
};
use dora_message::{
    common::{BinaryPin, GitSource, HubProvenance},
    descriptor::Descriptor,
    id::NodeId,
};
use eyre::{Context, ContextCompat};

/// Outcome of resolving the `hub:` nodes of a dataflow.
#[derive(Debug, Default)]
pub struct HubResolution {
    /// Progress/info lines for the user.
    pub notes: Vec<String>,
    /// Non-fatal problems (yanked pins, index rollback warnings).
    pub warnings: Vec<String>,
    /// Per-node resolved git source (with subdir + hub provenance) — merged
    /// into the build's `git_sources` map and the lockfile.
    pub sources: BTreeMap<NodeId, GitSource>,
    /// Per-node resolved prebuilt-binary pin (url + sha256 + provenance) for
    /// nodes that resolved to a `binary` artifact — written to the lockfile so
    /// `--locked` reproduces the exact artifact (spec §8.2).
    pub binary_sources: BTreeMap<NodeId, BinaryPin>,
    /// Per-node SHA-256 of the registry source archive, kept out of the
    /// frozen `HubProvenance` wire type. Populated **only** for nodes resolved
    /// through the opt-in HTTP registry so a bound private git/path index
    /// entry carrying `archive_sha256` can never trigger a request to
    /// `DORA_HUB_REGISTRY_URL`.
    pub archive_sha256: BTreeMap<NodeId, String>,
    /// Nodes resolved through the opt-in HTTP registry (`via_registry == true`).
    /// Used under `--locked` to ensure lockfile `hub_archive_sha256` entries
    /// only authorize fallbacks for nodes that still resolve via the registry.
    pub registry_nodes: BTreeSet<NodeId>,
    /// Per-node local working dir for `--hub-override` substitutions (UC11):
    /// the node builds and runs from this checkout instead of a cloned commit.
    /// Threaded into the local builder so build + spawn root there.
    pub override_dirs: BTreeMap<NodeId, PathBuf>,
}

impl HubResolution {
    pub fn is_empty(&self) -> bool {
        self.sources.is_empty() && self.binary_sources.is_empty() && self.override_dirs.is_empty()
    }
}

/// Normalize an index `source.git` into a form the build's `GitManager` can
/// consume. `validate_git_url` accepts two scheme-less forms — scp-style
/// `git@host:path` and absolute local paths (Unix `/repo` and Windows
/// `C:\repo`) — but `GitManager::choose_clone_dir` parses the URL with
/// `url::Url`, which rejects `/repo` and misreads `C:\repo` as a `c:` URL.
/// Rewrite them into the equivalent `ssh://` / `file://` URLs git treats
/// identically, so a source that resolves also clones instead of failing late
/// during the build. The local-path rewrite is shared with the validators so
/// every path they accept is one the build can normalize.
fn normalize_git_source_url(url: &str) -> String {
    if url.contains("://") {
        return url.to_string();
    }
    if let Some(rest) = url.strip_prefix("git@")
        && let Some((host, path)) = rest.split_once(':')
    {
        return format!("ssh://git@{host}/{}", path.trim_start_matches('/'));
    }
    if let Some(file_url) = dora_hub_client::local_path_to_file_url(url) {
        return file_url;
    }
    url.to_string()
}

/// A stable SHA-256 digest of an index entry's manifest, recorded in the
/// lockfile so `--locked` can detect a rewritten index entry (entrypoint,
/// build command, or typed contract). `serde_json` sorts the manifest's
/// `BTreeMap` fields, so the serialization — and the digest — is canonical.
fn manifest_digest(manifest: &NodeManifest) -> eyre::Result<String> {
    use sha2::{Digest, Sha256};
    let bytes = serde_json::to_vec(manifest).context("failed to serialize node manifest")?;
    Ok(Sha256::digest(&bytes)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect())
}

/// "Should this namespace use the HTTP registry?" — delegates to the shared
/// rule in `ResolvedConfig::registry_enabled_for` (also used by the `dora hub`
/// discovery, publish and yank commands).
fn registry_resolution_enabled(
    namespace: &str,
    config: &dora_hub_client::config::ResolvedConfig,
    registry_configured: bool,
) -> bool {
    config.registry_enabled_for(namespace, registry_configured)
}

/// Resolve and desugar every `hub:` node in `dataflow`.
///
/// With `pins` (from a lockfile, `--locked`), no index resolution happens:
/// the pinned commit is used verbatim and the index entry of the pinned
/// version supplies the manifest. Without pins, each reference resolves to
/// the highest non-yanked matching version.
/// Where a resolved hub node's bytes come from: a git source (built from
/// source, the default) or a prebuilt per-platform binary artifact (spec §8.2).
enum NodeBytes {
    Git(GitSource),
    Binary {
        url: String,
        sha256: String,
        platform: String,
    },
}

/// Decide where a freshly-resolved entry's bytes come from (spec §8.1/§8.2):
/// a prebuilt artifact for this platform if the entry ships one, else the
/// `fallback-git` source build, else the plain git source.
fn resolve_node_bytes(
    source: &dora_hub_client::index::SourceSpec,
    manifest: &dora_core::manifest::NodeManifest,
    reference: &PackageRef,
    version: &dora_hub_client::semver::Version,
) -> eyre::Result<NodeBytes> {
    let provenance = || -> eyre::Result<HubProvenance> {
        Ok(HubProvenance {
            name: reference.key(),
            version: version.to_string(),
            manifest_digest: Some(manifest_digest(manifest)?),
        })
    };
    let git_bytes = |git: &str, rev: &str, subdir: Option<String>| -> eyre::Result<NodeBytes> {
        Ok(NodeBytes::Git(GitSource {
            repo: normalize_git_source_url(git),
            commit_hash: rev.to_string(),
            subdir,
            hub: Some(provenance()?),
        }))
    };
    if !source.binary.is_empty() {
        let platform = current_platform();
        if let Some(art) = source.select_binary(&platform) {
            art.validate()?;
            return Ok(NodeBytes::Binary {
                url: art.url.clone(),
                sha256: art.sha256.clone(),
                platform,
            });
        }
    }
    // no binary entry, or no artifact for this platform: build from source,
    // degrading a binary entry to its `fallback-git` (cargo-binstall model)
    let Some(git_source) = git_build_source(source) else {
        eyre::bail!(
            "no prebuilt binary for platform `{}` and no `fallback-git` to build from",
            current_platform()
        );
    };
    let (git, rev) = git_source.git_pin()?;
    git_bytes(git, rev, git_source.subdir.clone())
}

/// The git source a node builds from when no prebuilt binary is used: the
/// entry's own source, or the `fallback-git` of a binary entry (`None` when a
/// binary entry has none).
fn git_build_source(
    source: &dora_hub_client::index::SourceSpec,
) -> Option<&dora_hub_client::index::SourceSpec> {
    if source.binary.is_empty() {
        Some(source)
    } else {
        source.fallback_git.as_deref()
    }
}

/// Resolve a node whose lockfile entry is a binary pin (`--locked`): the
/// pinned `url`+`sha256` are used verbatim, but the manifest (entrypoint,
/// build, contract) still comes from the mutable index entry — so the entry's
/// artifact is cross-checked (warn on rewrite) and its manifest digest is
/// hard-checked, mirroring the git locked path.
fn resolve_locked_binary(
    bpin: &BinaryPin,
    catalog: &IndexCatalog,
    reference: &PackageRef,
    node_id: &NodeId,
    resolution: &mut HubResolution,
) -> eyre::Result<(
    dora_hub_client::semver::Version,
    dora_hub_client::index::IndexEntry,
    NodeBytes,
)> {
    if bpin.hub.name != reference.key() {
        eyre::bail!(
            "node `{node_id}`: lockfile pins `{}` but the dataflow now references `{}` — \
             regenerate with `dora build --write-lockfile`",
            bpin.hub.name,
            reference.key()
        );
    }
    // the lockfile holds one binary pin per node, for the platform it was
    // generated on — a Linux pin must not download its artifact on macOS.
    let host = current_platform();
    if bpin.platform != host {
        eyre::bail!(
            "node `{node_id}`: the lockfile pins the binary artifact for `{}`, but this host is \
             `{host}` — regenerate the lockfile on this platform (`dora build --write-lockfile`)",
            bpin.platform
        );
    }
    let version: dora_hub_client::semver::Version = bpin
        .hub
        .version
        .parse()
        .with_context(|| format!("node `{node_id}`: invalid version in lockfile"))?;
    if !reference.requirement.matches(&version) {
        eyre::bail!(
            "node `{node_id}`: locked version {version} no longer satisfies `{}` — \
             regenerate with `dora build --write-lockfile`",
            reference.requirement
        );
    }
    let entry = catalog
        .entry(&reference.namespace, &reference.name, &version)
        .with_context(|| {
            format!(
                "node `{node_id}`: pinned version {version} of `{}` is missing from the index",
                reference.key()
            )
        })?;
    if entry.yanked {
        resolution.warnings.push(format!(
            "node `{node_id}`: pinned version {version} of `{}` has been yanked — \
             the pin keeps working, but consider updating",
            reference.key()
        ));
    }
    // the locked artifact should still match the (append-only) index entry
    let agrees = matches!(
        entry.source.select_binary(&bpin.platform),
        Some(art) if art.url == bpin.url && art.sha256 == bpin.sha256
    );
    if !agrees {
        resolution.warnings.push(format!(
            "node `{node_id}`: the index entry for `{}@{version}` no longer matches the \
             locked binary artifact for `{}` — the index may have been rewritten; \
             the lockfile pin is used",
            reference.key(),
            bpin.platform
        ));
    }
    if let Some(locked_digest) = &bpin.hub.manifest_digest
        && *locked_digest != manifest_digest(&entry.manifest)?
    {
        eyre::bail!(
            "node `{node_id}`: the locked index entry for `{}@{version}` changed its manifest \
             (entrypoint, build, or contract) since the lockfile was written — \
             regenerate with `dora build --write-lockfile`",
            reference.key()
        );
    }
    // re-validate the pin's artifact shape, mirroring the git path's commit-hash
    // re-check: a tampered lockfile must not smuggle a non-https url (which would
    // slip past the daemon's `source_is_url` gate and skip sha256 verification)
    // or a malformed digest.
    if !bpin.url.starts_with("https://") {
        eyre::bail!(
            "node `{node_id}`: lockfile binary url for `{}` is not https",
            bpin.platform
        );
    }
    if bpin.sha256.len() != 64 || !bpin.sha256.chars().all(|c| c.is_ascii_hexdigit()) {
        eyre::bail!(
            "node `{node_id}`: lockfile binary sha256 for `{}` is malformed (need 64 hex chars)",
            bpin.platform
        );
    }
    let bytes = NodeBytes::Binary {
        url: bpin.url.clone(),
        sha256: bpin.sha256.clone(),
        platform: bpin.platform.clone(),
    };
    Ok((version, entry, bytes))
}

type Resolved = (
    dora_hub_client::semver::Version,
    dora_hub_client::index::IndexEntry,
    NodeBytes,
);

/// Resolve a node from its git lockfile pin (`--locked`): the pinned commit is
/// used verbatim, but the manifest comes from the (mutable) index entry, so the
/// entry is cross-checked (warn on rewrite) and its manifest digest hard-checked.
/// Returns an error when the pin is unusable (stale version, rewritten manifest,
/// missing from the index); the caller decides whether that is fatal (strict
/// `--locked`) or a cue to resolve live (best-effort, e.g. `validate`).
fn resolve_locked_git(
    pin: &GitSource,
    catalog: &IndexCatalog,
    reference: &PackageRef,
    node_id: &NodeId,
    resolution: &mut HubResolution,
) -> eyre::Result<Resolved> {
    let valid_hash = matches!(pin.commit_hash.len(), 40 | 64)
        && pin.commit_hash.chars().all(|c| c.is_ascii_hexdigit());
    if !valid_hash {
        eyre::bail!("node `{node_id}`: lockfile commit hash is not a valid hex hash");
    }
    let provenance = pin.hub.as_ref().with_context(|| {
        format!(
            "node `{node_id}`: lockfile entry has no hub provenance — \
             regenerate with `dora build --write-lockfile`"
        )
    })?;
    if provenance.name != reference.key() {
        eyre::bail!(
            "node `{node_id}`: lockfile pins `{}` but the dataflow now references `{}` — \
             regenerate with `dora build --write-lockfile`",
            provenance.name,
            reference.key()
        );
    }
    let version: dora_hub_client::semver::Version = provenance
        .version
        .parse()
        .with_context(|| format!("node `{node_id}`: invalid version in lockfile"))?;
    if !reference.requirement.matches(&version) {
        eyre::bail!(
            "node `{node_id}`: locked version {version} no longer satisfies `{}` — \
             regenerate with `dora build --write-lockfile`",
            reference.requirement
        );
    }
    let entry = catalog
        .entry(&reference.namespace, &reference.name, &version)
        .with_context(|| {
            format!(
                "node `{node_id}`: pinned version {version} of `{}` is missing from the index",
                reference.key()
            )
        })?;
    if entry.yanked {
        resolution.warnings.push(format!(
            "node `{node_id}`: pinned version {version} of `{}` has been yanked{} — \
             the pin keeps working, but consider updating",
            reference.key(),
            entry
                .yank_reason
                .as_deref()
                .map(|r| format!(
                    " ({})",
                    r.chars()
                        .filter(|c| !c.is_control())
                        .take(200)
                        .collect::<String>()
                ))
                .unwrap_or_default()
        ));
    }
    // compare against the source `resolve_node_bytes` pinned (for a binary
    // entry, its `fallback-git`: a binary-only top level has no git pin)
    let stale =
        match git_build_source(&entry.source).map(|source| (source.git_pin(), &source.subdir)) {
            // a binary entry without `fallback-git`: the pinned git source is gone
            None => Ok(true),
            Some((Ok((git, rev)), subdir)) => Ok(normalize_git_source_url(git) != pin.repo
                || rev != pin.commit_hash
                || *subdir != pin.subdir),
            Some((Err(err), _)) => Err(err),
        };
    match stale {
        Ok(true) => {
            resolution.warnings.push(format!(
                "node `{node_id}`: the index entry for `{}@{version}` no longer matches the \
                 lockfile pin — the index may have been rewritten; the lockfile pin is used",
                reference.key()
            ));
        }
        Err(_) => {
            resolution.warnings.push(format!(
                "node `{node_id}`: the index entry for `{}@{version}` has a malformed source — \
                 the index may have been rewritten; the lockfile pin is used",
                reference.key()
            ));
        }
        _ => {}
    }
    if let Some(provenance) = &pin.hub
        && let Some(locked_digest) = &provenance.manifest_digest
        && *locked_digest != manifest_digest(&entry.manifest)?
    {
        eyre::bail!(
            "node `{node_id}`: the locked index entry for `{}@{version}` changed its manifest \
             (entrypoint, build, or contract) since the lockfile was written — \
             regenerate with `dora build --write-lockfile`",
            reference.key()
        );
    }
    Ok((version, entry, NodeBytes::Git(pin.clone())))
}

/// Resolve a node live against the index: the highest non-yanked version
/// matching the reference's requirement, desugared via [`resolve_node_bytes`].
fn resolve_live(
    catalog: &IndexCatalog,
    reference: &PackageRef,
    node_id: &NodeId,
    raw_reference: &str,
) -> eyre::Result<Resolved> {
    let resolved = catalog
        .resolve(reference)
        .with_context(|| format!("node `{node_id}`: failed to resolve `{raw_reference}`"))?;
    let bytes = resolve_node_bytes(
        &resolved.entry.source,
        &resolved.entry.manifest,
        reference,
        &resolved.version,
    )
    .with_context(|| {
        format!(
            "node `{node_id}`: invalid source for `{}@{}`",
            reference.key(),
            resolved.version
        )
    })?;
    Ok((resolved.version, resolved.entry, bytes))
}

/// Whether two definitions of one URN describe the same contract. Descriptions
/// are documentation, so two package versions that only reword one agree.
/// The destructuring is exhaustive so a field added to these types has to be
/// classified here.
fn same_type_contract(a: &TypeDef, b: &TypeDef) -> bool {
    let TypeDef {
        arrow,
        description: _,
        params,
        fields,
        metadata,
    } = a;
    *arrow == b.arrow
        && fields.len() == b.fields.len()
        && fields.iter().zip(&b.fields).all(|(x, y)| {
            let FieldDef {
                name,
                r#type,
                nullable,
            } = x;
            *name == y.name && *r#type == y.r#type && *nullable == y.nullable
        })
        && params.len() == b.params.len()
        && params.iter().zip(&b.params).all(|(x, y)| {
            let TypeParam { name, default } = x;
            *name == y.name && *default == y.default
        })
        && metadata.len() == b.metadata.len()
        && metadata.iter().zip(&b.metadata).all(|(x, y)| {
            let MetadataDef {
                key,
                description: _,
            } = x;
            *key == y.key
        })
}

/// Apply a hub package manifest's port/type and `config_schema` contracts to
/// `node`, turning any contract error or warning into a hard failure (spec §10.1).
fn enforce_hub_manifest_contracts(
    node: &mut dora_message::descriptor::Node,
    manifest: &NodeManifest,
    label: &str,
    registry: &TypeRegistry,
    resolution: &mut HubResolution,
) -> eyre::Result<()> {
    let mut contracts = InjectionResult::default();
    apply_manifest_contracts(node, manifest, label, registry, &mut contracts);
    let mut problems = contracts.errors;
    problems.extend(contracts.warnings);
    if !problems.is_empty() {
        eyre::bail!(
            "node `{}`: does not match the `{label}` package contract:\n  - {}",
            node.id,
            problems.join("\n  - ")
        );
    }
    resolution.notes.extend(contracts.notes);
    Ok(())
}

/// Register a hub package's shipped types into the shared registry.
///
/// A URN that is already registered with the same contract (the same package
/// used by two nodes) is skipped. `shipped_by` maps each URN a hub package
/// registered to that package's label; a URN missing from it was loaded from
/// the dataflow's `types/` directory.
///
/// A different body from another hub package is an error: neither definition
/// was chosen by the user, and the package's ports would otherwise be
/// contract-checked against the earlier one. A different body in `types/` is
/// the user's own override, so it wins (as it does for `path:` manifests,
/// see `inject_adjacent_manifests`), with a note that the package ships
/// something else. A note, not a warning: `dora validate --strict` counts hub
/// warnings, and a deliberate override must not fail it.
fn register_shipped_types(
    node_id: &NodeId,
    label: &str,
    manifest: &NodeManifest,
    registry: &mut TypeRegistry,
    shipped_by: &mut BTreeMap<String, String>,
    notes: &mut Vec<String>,
) -> eyre::Result<()> {
    for (urn, def) in &manifest.types {
        if let Some(existing) = registry.resolve(urn) {
            if same_type_contract(existing, def) {
                continue;
            }
            match shipped_by.get(urn) {
                Some(other) => eyre::bail!(
                    "node `{node_id}`: the `{label}` package ships type `{urn}` with a \
                     different definition than `{other}` — one URN must have one \
                     definition per dataflow"
                ),
                None => {
                    notes.push(format!(
                        "node `{node_id}`: the `{label}` package ships type `{urn}` with a \
                         different definition than the dataflow's `types/` directory — \
                         using the `types/` definition"
                    ));
                    continue;
                }
            }
        }
        registry
            .add_user_type(urn, def.clone())
            .map_err(|e| eyre::eyre!("node `{node_id}`: the `{label}` package: {e}"))?;
        shipped_by.insert(urn.clone(), label.to_string());
    }
    Ok(())
}

pub fn resolve_hub_nodes(
    dataflow: &mut Descriptor,
    registry: &mut TypeRegistry,
    offline: bool,
    pins: Option<&BTreeMap<NodeId, GitSource>>,
    binary_pins: Option<&BTreeMap<NodeId, BinaryPin>>,
    // `true` for the strict `dora build --locked` path: every hub node must be
    // pinned and each pin must still be valid, else hard-fail. `false` for
    // best-effort use (e.g. `dora validate`): a pin is used when valid, and a
    // missing or stale pin falls back to live resolution with a warning.
    locked: bool,
    overrides: &BTreeMap<String, PathBuf>,
) -> eyre::Result<HubResolution> {
    if !dataflow.nodes.iter().any(|n| n.hub.is_some()) {
        // No hub nodes — but if `--hub-override`s were given they match nothing,
        // so surface that rather than silently ignoring the flags.
        let mut resolution = HubResolution::default();
        for key in overrides.keys() {
            resolution.warnings.push(format!(
                "--hub-override `{key}` did not match any hub node in the dataflow"
            ));
        }
        return Ok(resolution);
    }
    let config = ResolvedConfig::load_default().context("failed to load hub configuration")?;
    // Registry resolution is opt-in and there is no built-in registry: only a
    // non-blank `DORA_HUB_REGISTRY_URL` enables the HTTP transport for
    // unbound namespaces. Without it the configured default git index remains
    // the source, matching `registry_mode_for` in the discovery commands.
    // Explicit `[[index]]` bindings always win.
    let registry_configured = configured_registry_url().is_some();
    resolve_hub_nodes_with_config(
        dataflow,
        registry,
        offline,
        pins,
        binary_pins,
        locked,
        overrides,
        &config,
        registry_configured,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
fn resolve_hub_nodes_with_config(
    dataflow: &mut Descriptor,
    registry: &mut TypeRegistry,
    offline: bool,
    pins: Option<&BTreeMap<NodeId, GitSource>>,
    binary_pins: Option<&BTreeMap<NodeId, BinaryPin>>,
    locked: bool,
    overrides: &BTreeMap<String, PathBuf>,
    config: &ResolvedConfig,
    registry_configured: bool,
    mut registry_client: Option<RegistryClient>,
) -> eyre::Result<HubResolution> {
    let mut resolution = HubResolution::default();
    let mut used_overrides = BTreeSet::new();
    let mut shipped_by = BTreeMap::new();
    resolution
        .notes
        .push("`hub:` is an unstable feature — its behavior may change in future releases".into());

    let mut fetcher = IndexFetcher::new(offline)?;
    let mut registry_noted = false;

    for node in &mut dataflow.nodes {
        let Some(raw_reference) = node.hub.clone() else {
            continue;
        };
        // the index entry supplies source and build (spec §10.1)
        if node.path.is_some()
            || node.path_fallback.is_some()
            || node.git.is_some()
            || node.build.is_some()
            || node.branch.is_some()
            || node.tag.is_some()
            || node.rev.is_some()
            || node.operators.is_some()
            || node.operator.is_some()
            || node.ros2.is_some()
        {
            eyre::bail!(
                "node `{}`: `hub:` is mutually exclusive with `path`, `path_fallback`, \
                 `git`, `build`, and operator fields — the hub package supplies them",
                node.id
            );
        }

        let reference = PackageRef::parse(&raw_reference)
            .with_context(|| format!("node `{}`: invalid `hub:` reference", node.id))?;

        // `--hub-override`: substitute a local checkout for this package (UC11
        // inner loop). The manifest is read from the checkout, contracts are
        // still validated, and the node builds + runs from local source — no
        // index resolution, no lockfile pin (it's an ephemeral dev override).
        if let Some(local_dir) = overrides.get(&reference.key()) {
            used_overrides.insert(reference.key());
            let manifest_path = local_dir.join(MANIFEST_FILENAME);
            let manifest = NodeManifest::read(&manifest_path).with_context(|| {
                format!(
                    "node `{}`: --hub-override for `{}` has no readable {MANIFEST_FILENAME} at `{}`",
                    node.id,
                    reference.key(),
                    manifest_path.display()
                )
            })?;
            // the local manifest is the developer's own input — validate it in
            // full (this includes the shipped-type namespace rule, §6.3)
            let issues = manifest.validate(registry);
            if !issues.is_empty() {
                eyre::bail!(
                    "node `{}`: overridden manifest `{}` is invalid:\n  - {}",
                    node.id,
                    manifest_path.display(),
                    issues
                        .iter()
                        .map(|i| format!("{}: {}", i.field, i.message))
                        .collect::<Vec<_>>()
                        .join("\n  - ")
                );
            }
            // hold the checkout to the same identity rule as an index entry:
            // the shipped-type namespace gate above runs against the manifest's
            // own `namespace`, so a checkout of another package (or a fork that
            // renamed its namespace) must not stand in for this reference
            let manifest_name = manifest.name.as_deref().unwrap_or_default();
            if manifest.namespace != reference.namespace || manifest_name != reference.name {
                eyre::bail!(
                    "node `{}`: --hub-override for `{}` points at `{}`, whose \
                     {MANIFEST_FILENAME} declares package `{}/{manifest_name}`",
                    node.id,
                    reference.key(),
                    local_dir.display(),
                    manifest.namespace,
                );
            }
            let label = format!("{} (local override)", reference.key());
            register_shipped_types(
                &node.id,
                &label,
                &manifest,
                registry,
                &mut shipped_by,
                &mut resolution.notes,
            )?;
            enforce_hub_manifest_contracts(node, &manifest, &label, registry, &mut resolution)?;
            // desugar to a local path node; the checkout is the build/run dir
            node.path = Some(manifest.entrypoint.replace('\\', "/"));
            node.build = manifest.build.clone();
            node.hub = None;
            resolution.notes.push(format!(
                "node `{}`: overriding hub package {} with local checkout `{}` \
                 (local source is trusted: spawned without hub `$PATH` confinement)",
                node.id,
                reference.key(),
                local_dir.display()
            ));
            resolution
                .override_dirs
                .insert(node.id.clone(), local_dir.clone());
            continue;
        }

        // under `--locked` (pins present), a node with no lockfile entry must
        // fail fast — *before* any index fetch — rather than hitting the
        // network (or an offline cache miss) only to bail afterwards.
        let pin = pins.and_then(|p| p.get(&node.id));
        let binary_pin = binary_pins.and_then(|p| p.get(&node.id));
        if locked && pin.is_none() && binary_pin.is_none() {
            eyre::bail!(
                "node `{}`: `hub:` reference is not in the lockfile — \
                 regenerate with `dora build --write-lockfile`",
                node.id
            );
        }

        let via_registry =
            registry_resolution_enabled(&reference.namespace, config, registry_configured);
        let catalog_dir = if via_registry {
            let registry = match registry_client.take() {
                Some(registry) => registry,
                None => RegistryClient::new(offline)?,
            };
            let registry = registry_client.insert(registry);
            if !registry_noted {
                resolution.notes.push(format!(
                    "using registry {} (from {REGISTRY_URL_ENV})",
                    registry.base_url()
                ));
                registry_noted = true;
            }
            registry
                .catalog_dir(&reference.namespace, &reference.name)
                .with_context(|| {
                    format!("node `{}`: failed to fetch from the hub registry", node.id)
                })?
        } else {
            let index_config = config.index_for_namespace(&reference.namespace);
            fetcher
                .catalog_dir(index_config, &config.config_dir)
                .with_context(|| format!("node `{}`: failed to fetch the hub index", node.id))?
        };
        let catalog = IndexCatalog::open(&catalog_dir)?;

        // a pinned-resolution helper may push warnings (yank, index-rewrite)
        // before it bails — in best-effort mode we discard the pin and resolve
        // live, so those warnings describe an entry we throw away. Snapshot the
        // warning count and truncate back on the fallback so they don't leak
        // (and don't inflate `validate --strict`'s warning count).
        // the best-effort fallback is advisory: its diagnostics are *notes*, not
        // *warnings*, so they don't fail `validate --strict-types` (a lockfile
        // that's merely stale is not a type error).
        let warns_before = resolution.warnings.len();
        let lockfile_present = pins.is_some() || binary_pins.is_some();
        let (version, entry, bytes) = if let Some(bpin) = binary_pin {
            match resolve_locked_binary(bpin, &catalog, &reference, &node.id, &mut resolution) {
                Ok(resolved) => resolved,
                // strict `--locked`: an unusable pin is fatal.
                Err(e) if locked => return Err(e),
                // best-effort: a stale/rewritten pin notes and resolves live.
                Err(e) => {
                    resolution.warnings.truncate(warns_before);
                    resolution.notes.push(format!(
                        "node `{}`: lockfile binary pin unusable ({e:#}) — resolving live instead",
                        node.id
                    ));
                    resolve_live(&catalog, &reference, &node.id, &raw_reference)?
                }
            }
        } else if let Some(pin) = pin {
            match resolve_locked_git(pin, &catalog, &reference, &node.id, &mut resolution) {
                Ok(resolved) => resolved,
                Err(e) if locked => return Err(e),
                Err(e) => {
                    resolution.warnings.truncate(warns_before);
                    resolution.notes.push(format!(
                        "node `{}`: lockfile pin unusable ({e:#}) — resolving live instead",
                        node.id
                    ));
                    resolve_live(&catalog, &reference, &node.id, &raw_reference)?
                }
            }
        } else {
            // no pin for this node. If a lockfile was provided it just doesn't
            // cover this node (added since it was written) — note it so a stale
            // lockfile isn't silently hidden until `build --locked` fails.
            if lockfile_present {
                resolution.notes.push(format!(
                    "node `{}`: not in the lockfile — resolving live; \
                     regenerate with `dora build --write-lockfile` to pin it",
                    node.id
                ));
            }
            resolve_live(&catalog, &reference, &node.id, &raw_reference)?
        };

        // Only nodes resolved through the opt-in HTTP registry may record an
        // archive checksum or trigger a registry archive fallback. A bound
        // private git/path index entry that happens to carry `archive_sha256`
        // must never leak private package coordinates to `DORA_HUB_REGISTRY_URL`.
        if via_registry {
            resolution.registry_nodes.insert(node.id.clone());
            if let Some(archive_sha256) = entry.archive_sha256.clone() {
                resolution
                    .archive_sha256
                    .insert(node.id.clone(), archive_sha256);
            }
        }

        if let NodeBytes::Git(git) = &bytes
            && let Some(subdir) = &git.subdir
        {
            validate_subdir(subdir)
                .with_context(|| format!("node `{}`: invalid index entry", node.id))?;
        }

        let manifest = &entry.manifest;
        let label = format!("{}@{version}", reference.key());

        // The index entry is untrusted. Its self-declared `namespace` must
        // match the namespace the entry was actually fetched under
        // (`reference.namespace`): `shipped_type_issues` gates URNs against
        // `manifest.namespace`, so an entry that sets `namespace: victim` and
        // ships `victim/...` types would bypass the cross-namespace guard if we
        // didn't bind it to the requested namespace first (spec §6.3, P2.12).
        if manifest.namespace != reference.namespace {
            eyre::bail!(
                "node `{}`: the index entry for `{}` declares namespace `{}` \
                 but was fetched under namespace `{}` — the index may have been tampered with",
                node.id,
                reference.key(),
                manifest
                    .namespace
                    .chars()
                    .filter(|c| !c.is_control())
                    .collect::<String>(),
                reference.namespace
            );
        }

        // With the namespace now verified, validate shipped types
        // (materializable bodies, no `std/` override, no cross-namespace URN).
        let type_issues = manifest.shipped_type_issues(registry);
        if !type_issues.is_empty() {
            eyre::bail!(
                "node `{}`: the `{label}` package ships invalid custom types — \
                 the index entry may be malformed or rewritten:\n  - {}",
                node.id,
                type_issues
                    .iter()
                    // route through `ManifestIssue`'s Display, which strips
                    // control chars — `i.message` can embed an unvalidated
                    // field `type:` string from a hostile manifest
                    .map(|i| i.to_string())
                    .collect::<Vec<_>>()
                    .join("\n  - ")
            );
        }
        // register the package's shipped types, then inject contracts and
        // check the dataflow's wiring against the declared ports and config_schema
        register_shipped_types(
            &node.id,
            &label,
            manifest,
            registry,
            &mut shipped_by,
            &mut resolution.notes,
        )?;
        enforce_hub_manifest_contracts(node, manifest, &label, registry, &mut resolution)?;

        // desugar into a concrete node
        match bytes {
            NodeBytes::Git(source) => {
                node.path = Some(manifest.entrypoint.replace('\\', "/"));
                node.build = manifest.build.clone();
                node.git = Some(source.repo.clone());
                node.rev = Some(source.commit_hash.clone());
                node.path_sha256 = None;
                node.hub = None;
                let short_hash: String = source.commit_hash.chars().take(12).collect();
                resolution.notes.push(format!(
                    "node `{}`: resolved hub package {label} -> {short_hash}",
                    node.id
                ));
                resolution.sources.insert(node.id.clone(), source);
            }
            NodeBytes::Binary {
                url,
                sha256,
                platform,
            } => {
                // a prebuilt artifact: a sha256-verified URL download, no clone
                // or build (spec §8.2). Recorded in the lockfile so `--locked`
                // reproduces this exact artifact.
                let pin = BinaryPin {
                    platform: platform.clone(),
                    url: url.clone(),
                    sha256: sha256.clone(),
                    hub: HubProvenance {
                        name: reference.key(),
                        version: version.to_string(),
                        manifest_digest: Some(manifest_digest(manifest)?),
                    },
                };
                node.path = Some(url);
                node.path_sha256 = Some(sha256);
                node.build = None;
                node.git = None;
                node.rev = None;
                node.hub = None;
                resolution.notes.push(format!(
                    "node `{}`: resolved hub package {label} -> prebuilt binary for {platform}",
                    node.id
                ));
                resolution.binary_sources.insert(node.id.clone(), pin);
            }
        }
    }

    for key in overrides.keys() {
        if !used_overrides.contains(key) {
            resolution.warnings.push(format!(
                "--hub-override `{key}` did not match any hub node in the dataflow"
            ));
        }
    }

    resolution.warnings.append(&mut fetcher.warnings);
    Ok(resolution)
}

#[cfg(test)]
mod tests {
    use super::normalize_git_source_url;

    #[test]
    fn bound_index_archive_sha256_is_not_recorded_for_registry_fallback() {
        use dora_core::descriptor::DescriptorExt;
        use dora_hub_client::config::ResolvedConfig;

        let tmp = tempfile::tempdir().unwrap();
        let catalog = tmp.path().join("private-index");
        let pkg_dir = catalog.join("acme/sensor");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("1.0.0.yml"),
            format!(
                "manifest:\n  apiVersion: 1\n  name: sensor\n  namespace: acme\n  \
                 runtime: python\n  entrypoint: sensor.py\n\
                 source:\n  git: https://git.internal.example/acme/sensor.git\n  \
                 rev: {}\n\
                 archive_sha256: {}\n",
                "a".repeat(40),
                "b".repeat(64),
            ),
        )
        .unwrap();
        let hub_toml = tmp.path().join("hub.toml");
        std::fs::write(
            &hub_toml,
            format!(
                "[[index]]\nalias = \"acme\"\npath = {:?}\nnamespaces = [\"acme\"]\n",
                catalog.display().to_string()
            ),
        )
        .unwrap();
        let config = ResolvedConfig::load_from(&hub_toml).unwrap();

        let mut dataflow = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: sensor\n    hub: acme/sensor@^1\n".to_vec(),
        )
        .unwrap();
        let mut type_registry = dora_core::types::TypeRegistry::new();

        // Even with a registry configured globally for unbound namespaces, a
        // package resolved from a bound private index must never record an
        // archive_sha256 that would later query the public/env registry.
        let resolution = super::resolve_hub_nodes_with_config(
            &mut dataflow,
            &mut type_registry,
            true,
            None,
            None,
            false,
            &std::collections::BTreeMap::new(),
            &config,
            true,
            None,
        )
        .unwrap();
        assert!(
            resolution.archive_sha256.is_empty(),
            "bound index node must not populate archive_sha256: {:?}",
            resolution.archive_sha256
        );
        assert!(
            resolution.registry_nodes.is_empty(),
            "bound index node must not be marked as a registry node: {:?}",
            resolution.registry_nodes
        );
    }

    #[test]
    fn mixed_dataflow_records_archive_sha256_only_for_registry_nodes() {
        use std::{
            io::{Read, Write},
            net::TcpListener,
            thread,
        };

        use dora_core::descriptor::DescriptorExt;
        use dora_hub_client::{config::ResolvedConfig, registry::RegistryClient};

        let tmp = tempfile::tempdir().unwrap();
        let catalog = tmp.path().join("private-index");
        let pkg_dir = catalog.join("acme/sensor");
        std::fs::create_dir_all(&pkg_dir).unwrap();
        std::fs::write(
            pkg_dir.join("1.0.0.yml"),
            format!(
                "manifest:\n  apiVersion: 1\n  name: sensor\n  namespace: acme\n  \
                 runtime: python\n  entrypoint: sensor.py\n\
                 source:\n  git: https://git.internal.example/acme/sensor.git\n  \
                 rev: {}\n\
                 archive_sha256: {}\n",
                "a".repeat(40),
                "b".repeat(64),
            ),
        )
        .unwrap();
        let hub_toml = tmp.path().join("hub.toml");
        std::fs::write(
            &hub_toml,
            format!(
                "[[index]]\nalias = \"acme\"\npath = {:?}\nnamespaces = [\"acme\"]\n",
                catalog.display().to_string()
            ),
        )
        .unwrap();
        let config = ResolvedConfig::load_from(&hub_toml).unwrap();

        let registry_cksum = "c".repeat(64);
        let sparse_line = serde_json::json!({
            "name": "detector",
            "namespace": "dora-rs",
            "vers": "1.2.0",
            "manifest": {
                "apiVersion": 1,
                "name": "detector",
                "namespace": "dora-rs",
                "runtime": "python",
                "entrypoint": "detector.py"
            },
            "source": {
                "git": "https://github.com/dora-rs/detector.git",
                "rev": "d".repeat(40)
            },
            "cksum": registry_cksum,
            "yanked": false
        })
        .to_string();

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut req = [0u8; 4096];
            let _ = stream.read(&mut req);
            let body = format!("{sparse_line}\n");
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            stream.write_all(resp.as_bytes()).unwrap();
        });

        let reg_cache = tmp.path().join("reg-cache");
        let reg_client =
            RegistryClient::with_base(&format!("http://{addr}"), reg_cache, false).unwrap();

        let mut dataflow = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: sensor\n    hub: acme/sensor@^1\n  - id: detector\n    hub: dora-rs/detector@^1\n".to_vec(),
        )
        .unwrap();
        let mut type_registry = dora_core::types::TypeRegistry::new();

        let resolution = super::resolve_hub_nodes_with_config(
            &mut dataflow,
            &mut type_registry,
            false,
            None,
            None,
            false,
            &std::collections::BTreeMap::new(),
            &config,
            true,
            Some(reg_client),
        )
        .unwrap();
        server.join().unwrap();

        let sensor_id: dora_message::id::NodeId = "sensor".parse().unwrap();
        let detector_id: dora_message::id::NodeId = "detector".parse().unwrap();
        assert!(resolution.registry_nodes.contains(&detector_id));
        assert!(!resolution.registry_nodes.contains(&sensor_id));
        assert_eq!(
            resolution
                .archive_sha256
                .get(&detector_id)
                .map(String::as_str),
            Some(registry_cksum.as_str())
        );
        assert!(
            !resolution.archive_sha256.contains_key(&sensor_id),
            "bound index node must not populate archive_sha256"
        );
    }

    #[test]
    fn registry_resolution_requires_an_explicit_opt_in() {
        use dora_hub_client::config::ResolvedConfig;
        use tempfile::tempdir;

        let tmp = tempdir().unwrap();
        let config = ResolvedConfig::load_from(&tmp.path().join("hub.toml")).unwrap();
        assert!(!super::registry_resolution_enabled(
            "dora-rs", &config, false
        ));
        assert!(super::registry_resolution_enabled("dora-rs", &config, true));
    }

    #[test]
    fn normalizes_scp_and_path_sources_to_parseable_urls() {
        // every `expected` is a scheme-prefixed URL `url::Url::parse` accepts,
        // which is exactly what GitManager::choose_clone_dir needs.
        let cases = [
            // scp-style → ssh://
            (
                "git@github.com:org/repo.git",
                "ssh://git@github.com/org/repo.git",
            ),
            ("/srv/mirrors/repo", "file:///srv/mirrors/repo"),
            // Windows absolute paths → file:///C:/... (url::Url would read
            // `C:\repo` as a `c:` scheme and drop the drive from `C:/repo`)
            ("C:\\mirrors\\repo", "file:///C:/mirrors/repo"),
            ("C:/mirrors/repo", "file:///C:/mirrors/repo"),
            // already-parseable forms are left untouched
            (
                "https://github.com/org/repo.git",
                "https://github.com/org/repo.git",
            ),
            ("ssh://git@host/org/repo", "ssh://git@host/org/repo"),
            ("file:///local/repo", "file:///local/repo"),
        ];
        for (input, expected) in cases {
            assert_eq!(normalize_git_source_url(input), expected, "input `{input}`");
        }
    }

    #[test]
    fn binary_source_selects_falls_back_or_errors() {
        use dora_core::manifest::NodeManifest;
        use dora_hub_client::index::{BinaryArtifact, SourceSpec, current_platform};

        use super::{NodeBytes, PackageRef, resolve_node_bytes};

        let manifest = NodeManifest::parse(
            "apiVersion: 1\nname: dora-yolo\nnamespace: dora-rs\nruntime: python\nentrypoint: dora-yolo\n",
        )
        .unwrap();
        let reference = PackageRef::parse("dora-yolo@^0.5").unwrap();
        let version = dora_hub_client::semver::Version::parse("0.5.0").unwrap();
        let art = |p: &str| BinaryArtifact {
            platform: p.to_string(),
            url: format!("https://example.com/{p}"),
            sha256: "a".repeat(64),
        };

        // covered platform -> a prebuilt binary
        let covered = SourceSpec {
            binary: vec![art(&current_platform())],
            ..Default::default()
        };
        assert!(matches!(
            resolve_node_bytes(&covered, &manifest, &reference, &version).unwrap(),
            NodeBytes::Binary { .. }
        ));

        // uncovered platform + fallback-git -> degrade to a source build
        let fallback = SourceSpec {
            binary: vec![art("nonexistent-arch")],
            fallback_git: Some(Box::new(SourceSpec {
                git: Some("https://github.com/acme/lidar".into()),
                rev: Some("a".repeat(40)),
                ..Default::default()
            })),
            ..Default::default()
        };
        assert!(matches!(
            resolve_node_bytes(&fallback, &manifest, &reference, &version).unwrap(),
            NodeBytes::Git(_)
        ));

        // uncovered platform + no fallback -> hard error
        let uncovered = SourceSpec {
            binary: vec![art("nonexistent-arch")],
            ..Default::default()
        };
        assert!(resolve_node_bytes(&uncovered, &manifest, &reference, &version).is_err());

        // plain git source (no binary) -> git
        let git = SourceSpec {
            git: Some("https://github.com/dora-rs/dora-hub".into()),
            rev: Some("b".repeat(40)),
            ..Default::default()
        };
        assert!(matches!(
            resolve_node_bytes(&git, &manifest, &reference, &version).unwrap(),
            NodeBytes::Git(_)
        ));
    }

    #[test]
    fn locked_binary_rejects_platform_mismatch() {
        use dora_hub_client::index::IndexCatalog;
        use dora_message::common::{BinaryPin, HubProvenance};

        use super::{HubResolution, PackageRef, resolve_locked_binary};

        // an empty catalog is fine: the platform check fails before any lookup
        let tmp = tempfile::tempdir().unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        let reference = PackageRef::parse("dora-rs/lidar@^2").unwrap();
        let bpin = BinaryPin {
            platform: "some-other-platform-not-this-host".into(),
            url: "https://example.com/x".into(),
            sha256: "a".repeat(64),
            hub: HubProvenance {
                name: reference.key(),
                version: "2.1.0".into(),
                manifest_digest: None,
            },
        };
        let mut resolution = HubResolution::default();
        let Err(err) = resolve_locked_binary(
            &bpin,
            &catalog,
            &reference,
            &"lidar".parse().unwrap(),
            &mut resolution,
        ) else {
            panic!("expected a platform-mismatch error");
        };
        assert!(err.to_string().contains("this host"), "{err}");
    }

    use super::{NodeManifest, register_shipped_types, resolve_hub_nodes};

    const POSE_URN: &str = "acme/common/v1/Pose";

    /// A package manifest in the `acme` namespace shipping `acme/common/v1/Pose`
    /// with one field of the given name.
    fn pose_manifest_yaml(name: &str, field: &str, description: &str) -> String {
        format!(
            "apiVersion: 1\nname: {name}\nnamespace: acme\nruntime: rust\n\
             entrypoint: target/release/{name}\ntypes:\n  {POSE_URN}:\n    \
             arrow: Struct\n    description: {description}\n    fields:\n      \
             - name: {field}\n        type: Float32\n"
        )
    }

    fn pose_manifest(name: &str, field: &str, description: &str) -> NodeManifest {
        NodeManifest::parse(&pose_manifest_yaml(name, field, description)).unwrap()
    }

    #[test]
    fn shipped_type_with_a_conflicting_body_is_rejected() {
        let node: dora_message::id::NodeId = "b".to_string().into();
        let mut registry = dora_core::types::TypeRegistry::new();
        let mut shipped_by = std::collections::BTreeMap::new();
        let mut notes = Vec::new();

        register_shipped_types(
            &node,
            "acme/a@1.0.0",
            &pose_manifest("a", "x", "first"),
            &mut registry,
            &mut shipped_by,
            &mut notes,
        )
        .unwrap();
        // same contract, only the description differs: the same type
        register_shipped_types(
            &node,
            "acme/a@1.1.0",
            &pose_manifest("a", "x", "reworded"),
            &mut registry,
            &mut shipped_by,
            &mut notes,
        )
        .unwrap();
        // a different field: rejected, naming both packages
        let err = register_shipped_types(
            &node,
            "acme/b@2.0.0",
            &pose_manifest("b", "y", "first"),
            &mut registry,
            &mut shipped_by,
            &mut notes,
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("`acme/b@2.0.0`"), "{err}");
        assert!(err.contains("`acme/a@1.0.0`"), "{err}");
        assert!(err.contains(POSE_URN), "{err}");
        assert!(notes.is_empty(), "{notes:?}");
        // the first definition is kept
        let def = registry.resolve(POSE_URN).unwrap();
        assert_eq!(def.fields[0].name, "x");
    }

    #[test]
    fn local_types_dir_definition_wins_over_a_shipped_type() {
        let node: dora_message::id::NodeId = "a".to_string().into();
        let mut registry = dora_core::types::TypeRegistry::new();
        // stands in for a definition `TypeRegistry::load_from_dir` read from `types/`
        registry
            .add_user_type(
                POSE_URN,
                pose_manifest("local", "z", "local").types[POSE_URN].clone(),
            )
            .unwrap();
        let mut notes = Vec::new();
        register_shipped_types(
            &node,
            "acme/a@1.0.0",
            &pose_manifest("a", "x", "first"),
            &mut registry,
            &mut std::collections::BTreeMap::new(),
            &mut notes,
        )
        .unwrap();
        assert_eq!(registry.resolve(POSE_URN).unwrap().fields[0].name, "z");
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("`types/` directory"), "{}", notes[0]);
    }

    /// End to end through `resolve_hub_nodes`: two hub packages (here both
    /// `--hub-override` checkouts, so no index or network is involved) ship the
    /// same URN with different bodies, and resolution fails (#3847).
    #[test]
    fn resolve_hub_nodes_rejects_packages_shipping_conflicting_types() {
        let tmp = tempfile::tempdir().unwrap();
        let mut overrides = std::collections::BTreeMap::new();
        for (name, field) in [("a", "x"), ("b", "y")] {
            let dir = tmp.path().join(name);
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(
                dir.join(super::MANIFEST_FILENAME),
                pose_manifest_yaml(name, field, "pose"),
            )
            .unwrap();
            overrides.insert(format!("acme/{name}"), dir);
        }
        use dora_core::descriptor::DescriptorExt;

        let mut dataflow = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: a\n    hub: acme/a@^1\n  - id: b\n    hub: acme/b@^1\n".to_vec(),
        )
        .unwrap();
        let mut registry = dora_core::types::TypeRegistry::new();

        let err = resolve_hub_nodes(
            &mut dataflow,
            &mut registry,
            true,
            None,
            None,
            false,
            &overrides,
        )
        .unwrap_err()
        .to_string();
        assert!(
            err.contains(
                "ships type `acme/common/v1/Pose` with a different definition than \
                 `acme/a (local override)`"
            ),
            "{err}"
        );
    }

    /// A `types/` override of a hub package's type is reported as a note, not
    /// a warning: `dora validate` counts hub warnings in `--strict` mode, and a
    /// deliberate override must not fail it.
    #[test]
    fn resolve_hub_nodes_notes_a_types_dir_override() {
        use dora_core::descriptor::DescriptorExt;

        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("a");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(
            dir.join(super::MANIFEST_FILENAME),
            pose_manifest_yaml("a", "x", "pose"),
        )
        .unwrap();
        let overrides = std::collections::BTreeMap::from([("acme/a".to_string(), dir)]);
        let mut dataflow = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: a\n    hub: acme/a@^1\n".to_vec(),
        )
        .unwrap();
        let mut registry = dora_core::types::TypeRegistry::new();
        // stands in for a definition `TypeRegistry::load_from_dir` read from `types/`
        registry
            .add_user_type(
                POSE_URN,
                pose_manifest("local", "z", "local").types[POSE_URN].clone(),
            )
            .unwrap();

        let resolution = resolve_hub_nodes(
            &mut dataflow,
            &mut registry,
            true,
            None,
            None,
            false,
            &overrides,
        )
        .unwrap();
        assert!(resolution.warnings.is_empty(), "{:?}", resolution.warnings);
        assert!(
            resolution
                .notes
                .iter()
                .any(|n| n.contains("using the `types/` definition")),
            "{:?}",
            resolution.notes
        );
        assert_eq!(registry.resolve(POSE_URN).unwrap().fields[0].name, "z");
    }

    #[test]
    fn locked_fallback_git_pin_matches_its_entry() {
        use dora_hub_client::index::IndexCatalog;

        use super::{HubResolution, NodeBytes, PackageRef, resolve_locked_git, resolve_node_bytes};

        // a binary entry with no artifact for this host, built from `fallback-git`
        let tmp = tempfile::tempdir().unwrap();
        let pkg = tmp.path().join("dora-rs/lidar");
        std::fs::create_dir_all(&pkg).unwrap();
        std::fs::write(
            pkg.join("2.1.0.yml"),
            format!(
                "manifest:\n  apiVersion: 1\n  name: lidar\n  namespace: dora-rs\n  \
                 runtime: python\n  entrypoint: lidar\n\
                 source:\n  binary:\n    - platform: nonexistent-arch\n      \
                 url: https://example.com/lidar\n      sha256: {}\n  \
                 fallback-git:\n    git: https://github.com/acme/lidar\n    \
                 rev: {}\n    subdir: node\n",
                "a".repeat(64),
                "b".repeat(40),
            ),
        )
        .unwrap();
        let catalog = IndexCatalog::open(tmp.path()).unwrap();
        let reference = PackageRef::parse("dora-rs/lidar@^2").unwrap();
        let resolved = catalog.resolve(&reference).unwrap();
        let NodeBytes::Git(pin) = resolve_node_bytes(
            &resolved.entry.source,
            &resolved.entry.manifest,
            &reference,
            &resolved.version,
        )
        .unwrap() else {
            panic!("expected the fallback-git source");
        };

        let node_id = "lidar".parse().unwrap();
        let warnings = |pin| {
            let mut resolution = HubResolution::default();
            resolve_locked_git(pin, &catalog, &reference, &node_id, &mut resolution).unwrap();
            resolution.warnings
        };
        assert_eq!(warnings(&pin), Vec::<String>::new());

        // a pin that no longer matches the fallback is still reported
        let mut stale = pin.clone();
        stale.commit_hash = "c".repeat(40);
        let stale_warnings = warnings(&stale);
        assert!(
            stale_warnings[0].contains("no longer matches the lockfile pin"),
            "{stale_warnings:?}"
        );
    }

    #[test]
    fn resolve_hub_nodes_rejects_config_schema_violations() {
        use dora_core::descriptor::DescriptorExt;
        use dora_hub_client::index::IndexCatalog;

        let manifest_yaml = r#"
apiVersion: 2
name: bridge
namespace: acme
runtime: rust
entrypoint: bridge
outputs:
  status:
    type: std/core/v1/String
config_schema:
  type: object
  required: [device]
  additionalProperties: false
  properties:
    device:
      type: string
    rate_hz:
      type: integer
      minimum: 1
"#;

        // 1. `--hub-override` path through `resolve_hub_nodes`.
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("bridge");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(super::MANIFEST_FILENAME), manifest_yaml).unwrap();
        let overrides = std::collections::BTreeMap::from([("acme/bridge".to_string(), dir)]);

        let mut bad_df = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: bridge\n    hub: acme/bridge@^1\n    outputs: [status]\n    config:\n      rate_hz: 0\n"
                .to_vec(),
        )
        .unwrap();
        let mut registry = dora_core::types::TypeRegistry::new();
        let err = resolve_hub_nodes(
            &mut bad_df,
            &mut registry,
            true,
            None,
            None,
            false,
            &overrides,
        )
        .unwrap_err()
        .to_string();
        assert!(
            err.contains("device") && err.contains("rate_hz"),
            "expected config_schema errors for missing device and invalid rate_hz, got: {err}"
        );

        let mut good_df = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: bridge\n    hub: acme/bridge@^1\n    outputs: [status]\n    config:\n      device: /dev/rpmsg0\n      rate_hz: 50\n"
                .to_vec(),
        )
        .unwrap();
        let mut registry = dora_core::types::TypeRegistry::new();
        resolve_hub_nodes(
            &mut good_df,
            &mut registry,
            true,
            None,
            None,
            false,
            &overrides,
        )
        .expect("valid hub node config must pass resolve_hub_nodes");

        // 2. Index-resolved manifest enforced via the shared hub contract helper.
        let index_dir = tmp.path().join("index");
        let pkg = index_dir.join("acme/bridge");
        std::fs::create_dir_all(&pkg).unwrap();
        std::fs::write(
            pkg.join("1.0.0.yml"),
            format!(
                "manifest:\n  apiVersion: 2\n  name: bridge\n  namespace: acme\n  \
                 runtime: rust\n  entrypoint: bridge\n  outputs:\n    status:\n      \
                 type: std/core/v1/String\n  config_schema:\n    type: object\n    \
                 required: [device]\n    properties:\n      device:\n        type: string\n\
                 source:\n  git: https://github.com/acme/bridge\n  rev: {}\n",
                "b".repeat(40),
            ),
        )
        .unwrap();
        let catalog = IndexCatalog::open(&index_dir).unwrap();
        let reference = super::PackageRef::parse("acme/bridge@^1").unwrap();
        let resolved = catalog.resolve(&reference).unwrap();

        let mut index_df = dora_message::descriptor::Descriptor::parse(
            b"nodes:\n  - id: bridge\n    hub: acme/bridge@^1\n    outputs: [status]\n".to_vec(),
        )
        .unwrap();
        let mut resolution = super::HubResolution::default();
        let err = super::enforce_hub_manifest_contracts(
            &mut index_df.nodes[0],
            &resolved.entry.manifest,
            "acme/bridge@1.0.0",
            &dora_core::types::TypeRegistry::new(),
            &mut resolution,
        )
        .unwrap_err()
        .to_string();
        assert!(
            err.contains("device"),
            "index-resolved hub node missing required config key must fail: {err}"
        );
    }
}
