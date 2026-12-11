use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use dora_message::{
    common::{BinaryPin, GitSource},
    descriptor::{GitRepoRev, NodeSource},
    id::NodeId,
};
use eyre::{Context, ContextCompat};

const LOCKFILE_VERSION: u32 = 3;
const MIN_SUPPORTED_LOCKFILE_VERSION: u32 = 1;
/// Version written when no entry carries hub provenance or a subdir. Writing
/// the lower version keeps plain-git lockfiles byte-compatible with older
/// dora; hub-carrying lockfiles get v3 so an older dora fails loudly instead
/// of silently ignoring the extra fields (and rooting the build in the wrong directory).
const BASE_LOCKFILE_VERSION: u32 = 2;
/// Schema tag hashed into the descriptor fingerprint. Deliberately decoupled
/// from `LOCKFILE_VERSION`: bumping the file version for hub support must not
/// invalidate every existing v2 lockfile.
const FINGERPRINT_SCHEMA_VERSION: u32 = 2;

#[derive(serde::Serialize)]
struct BuildLockfileView<'a> {
    version: u32,
    descriptor_fingerprint: &'a str,
    git_sources: &'a BTreeMap<NodeId, GitSource>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    binary_sources: &'a BTreeMap<NodeId, BinaryPin>,
    /// Registry archive SHA-256 per hub node. Kept outside `HubProvenance`
    /// because that type is part of the frozen 1.x wire format.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    hub_archive_sha256: &'a BTreeMap<NodeId, String>,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct BuildLockfile {
    version: u32,
    #[serde(default)]
    descriptor_fingerprint: Option<String>,
    pub git_sources: BTreeMap<NodeId, GitSource>,
    /// Per-node prebuilt-binary pins (spec §8.2). Empty/absent for plain-git
    /// and pre-P2.8 lockfiles.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub binary_sources: BTreeMap<NodeId, BinaryPin>,
    /// Pinned registry archive checksums for hub nodes (optional, v3).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub hub_archive_sha256: BTreeMap<NodeId, String>,
}

impl BuildLockfile {
    pub fn path_for_dataflow(dataflow_path: &Path, override_path: Option<PathBuf>) -> PathBuf {
        override_path.unwrap_or_else(|| {
            let file_stem = dataflow_path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("dataflow");
            dataflow_path.with_file_name(format!("{file_stem}.dora-lock.yaml"))
        })
    }

    pub fn read_from(path: &Path) -> eyre::Result<Self> {
        let contents = std::fs::read_to_string(path).context("failed to read lockfile")?;
        let lockfile: BuildLockfile =
            serde_yaml::from_str(&contents).context("failed to parse lockfile")?;
        if !(MIN_SUPPORTED_LOCKFILE_VERSION..=LOCKFILE_VERSION).contains(&lockfile.version) {
            eyre::bail!(
                "unsupported lockfile version {}, expected {}..={}",
                lockfile.version,
                MIN_SUPPORTED_LOCKFILE_VERSION,
                LOCKFILE_VERSION
            );
        }
        Ok(lockfile)
    }

    pub(crate) fn fingerprint_descriptor_git_sources(
        descriptor_git_sources: &BTreeMap<NodeId, NodeSource>,
    ) -> String {
        let mut canonical = String::new();
        // Intentional: include schema version in canonical content so fingerprint
        // schema bumps force regeneration even if descriptor sources are unchanged.
        canonical.push_str(&format!("dora-lockfile-v{FINGERPRINT_SCHEMA_VERSION}\n"));

        for (node_id, source) in descriptor_git_sources {
            let NodeSource::GitBranch { repo, rev } = source else {
                continue;
            };
            canonical.push_str(node_id.as_ref());
            canonical.push('\n');
            canonical.push_str(repo);
            canonical.push('\n');
            let (kind, value) = match rev {
                Some(GitRepoRev::Branch(v)) => ("branch", v.as_str()),
                Some(GitRepoRev::Tag(v)) => ("tag", v.as_str()),
                Some(GitRepoRev::Rev(v)) => ("rev", v.as_str()),
                None => ("head", ""),
            };
            canonical.push_str(kind);
            canonical.push(':');
            canonical.push_str(value);
            canonical.push('\n');
        }

        // Deterministic compact digest (FNV-1a 64-bit). This is for reproducibility
        // drift detection, not cryptographic integrity.
        crate::session::fnv1a_64_hex(canonical.as_bytes())
    }

    pub(crate) fn ensure_descriptor_fingerprint_matches(&self, expected: &str) -> eyre::Result<()> {
        let Some(actual) = self.descriptor_fingerprint.as_deref() else {
            eyre::bail!(
                "lockfile is missing `descriptor_fingerprint` (v1 format). \
                 regenerate with `dora build --write-lockfile` before using `--locked`"
            );
        };
        if actual != expected {
            eyre::bail!(
                "lockfile descriptor/source fingerprint mismatch. \
                 the dataflow git source graph changed since lockfile generation; \
                 regenerate with `dora build --write-lockfile`"
            );
        }
        Ok(())
    }

    pub fn write_git_sources(
        path: &Path,
        git_sources: &BTreeMap<NodeId, GitSource>,
        binary_sources: &BTreeMap<NodeId, BinaryPin>,
        hub_archive_sha256: &BTreeMap<NodeId, String>,
        descriptor_fingerprint: &str,
    ) -> eyre::Result<()> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).context("failed to create lockfile directory")?;
        }
        // hub-form entries (subdir, provenance, or any binary pin) use the v3
        // schema so an older dora fails loudly instead of dropping the fields.
        let has_hub_entries = !binary_sources.is_empty()
            || !hub_archive_sha256.is_empty()
            || git_sources
                .values()
                .any(|s| s.hub.is_some() || s.subdir.is_some());
        let view = BuildLockfileView {
            version: if has_hub_entries {
                LOCKFILE_VERSION
            } else {
                BASE_LOCKFILE_VERSION
            },
            descriptor_fingerprint,
            git_sources,
            binary_sources,
            hub_archive_sha256,
        };
        let serialized = serde_yaml::to_string(&view).context("failed to serialize lockfile")?;
        // Write atomically (temp + rename in the same dir) so an interrupted
        // write can't truncate or corrupt an existing valid lockfile — matters
        // most for `dora hub update`, which rewrites it often without a build.
        let mut tmp = path.to_path_buf().into_os_string();
        tmp.push(".tmp");
        let tmp = PathBuf::from(tmp);
        std::fs::write(&tmp, serialized).context("failed to write lockfile")?;
        std::fs::rename(&tmp, path).context("failed to replace lockfile")?;
        Ok(())
    }

    /// Look up the locked source for a plain `git:` node. Rejects entries with
    /// hub provenance or a `subdir`: they were written while the node was a hub
    /// node, a switch the descriptor fingerprint can't detect (#4182).
    pub fn get_source(&self, node_id: &NodeId, repo: &str) -> eyre::Result<GitSource> {
        let source = self
            .git_sources
            .get(node_id)
            .with_context(|| format!("no lockfile entry found for node `{node_id}`"))?;
        if source.repo != repo {
            eyre::bail!(
                "lockfile repo mismatch for node `{node_id}`: expected `{repo}`, found `{}`",
                source.repo
            );
        }
        if source.hub.is_some() || source.subdir.is_some() {
            eyre::bail!(
                "lockfile entry for node `{node_id}` was written for a hub node, \
                 but the node is now a plain `git:` node. \
                 regenerate with `dora build --write-lockfile`"
            );
        }
        Ok(source.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn source(repo: &str, commit_hash: &str) -> GitSource {
        GitSource {
            repo: repo.to_owned(),
            commit_hash: commit_hash.to_owned(),
            subdir: None,
            hub: None,
        }
    }

    #[test]
    fn default_lockfile_path_uses_dataflow_stem() {
        let path = BuildLockfile::path_for_dataflow(Path::new("examples/demo.yml"), None);
        assert_eq!(path, PathBuf::from("examples/demo.dora-lock.yaml"));
    }

    #[test]
    fn read_write_roundtrip() {
        let tmp = tempfile::tempdir().unwrap();
        let lockfile_path = tmp.path().join("demo.dora-lock.yaml");
        let mut git_sources = BTreeMap::new();
        let mut descriptor_git_sources = BTreeMap::new();
        git_sources.insert(
            "node-a".parse().unwrap(),
            source("https://example.com/repo", "abc123"),
        );
        descriptor_git_sources.insert(
            "node-a".parse().unwrap(),
            NodeSource::GitBranch {
                repo: "https://example.com/repo".to_string(),
                rev: Some(GitRepoRev::Branch("main".to_string())),
            },
        );
        let fingerprint =
            BuildLockfile::fingerprint_descriptor_git_sources(&descriptor_git_sources);

        BuildLockfile::write_git_sources(
            &lockfile_path,
            &git_sources,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &fingerprint,
        )
        .unwrap();
        let loaded = BuildLockfile::read_from(&lockfile_path).unwrap();

        assert_eq!(loaded.version, BASE_LOCKFILE_VERSION);
        assert_eq!(loaded.git_sources, git_sources);
        loaded
            .ensure_descriptor_fingerprint_matches(&fingerprint)
            .unwrap();
    }

    #[test]
    fn hub_entries_bump_lockfile_version() {
        let tmp = tempfile::tempdir().unwrap();
        let lockfile_path = tmp.path().join("hub.dora-lock.yaml");
        let mut git_sources = BTreeMap::new();
        git_sources.insert("detector".parse().unwrap(), {
            let mut s = source("https://example.com/hub", "abc1234");
            s.subdir = Some("node-hub/dora-yolo".into());
            s.hub = Some(dora_message::common::HubProvenance {
                name: "dora-rs/dora-yolo".into(),
                version: "0.5.2".into(),
                manifest_digest: Some("deadbeef".into()),
            });
            s
        });
        BuildLockfile::write_git_sources(
            &lockfile_path,
            &git_sources,
            &BTreeMap::new(),
            &BTreeMap::new(),
            "fp",
        )
        .unwrap();
        let loaded = BuildLockfile::read_from(&lockfile_path).unwrap();
        assert_eq!(loaded.version, LOCKFILE_VERSION);
        let node_id: NodeId = "detector".parse().unwrap();
        assert_eq!(
            loaded.git_sources[&node_id].hub.as_ref().unwrap().version,
            "0.5.2"
        );
        // plain-git lockfiles keep the old version for compatibility
        let plain: BTreeMap<NodeId, GitSource> = BTreeMap::from([(
            "node-a".parse().unwrap(),
            source("https://example.com/repo", "abc123"),
        )]);
        BuildLockfile::write_git_sources(
            &lockfile_path,
            &plain,
            &BTreeMap::new(),
            &BTreeMap::new(),
            "fp",
        )
        .unwrap();
        let loaded = BuildLockfile::read_from(&lockfile_path).unwrap();
        assert_eq!(loaded.version, BASE_LOCKFILE_VERSION);
    }

    #[test]
    fn get_source_rejects_repo_mismatch() {
        let mut git_sources = BTreeMap::new();
        git_sources.insert(
            "node-a".parse().unwrap(),
            source("https://example.com/repo", "abc123"),
        );
        let lockfile = BuildLockfile {
            version: LOCKFILE_VERSION,
            descriptor_fingerprint: Some("abc".into()),
            git_sources,
            binary_sources: BTreeMap::new(),
            hub_archive_sha256: BTreeMap::new(),
        };

        let err = lockfile
            .get_source(&"node-a".parse().unwrap(), "https://example.com/other")
            .unwrap_err();
        assert!(err.to_string().contains("lockfile repo mismatch"));
    }

    #[test]
    fn get_source_rejects_hub_entry_for_plain_git_node() {
        use dora_message::common::HubProvenance;

        let repo = "https://example.com/repo";
        let hub = Some(HubProvenance {
            name: "dora-rs/dora-yolo".into(),
            version: "0.5.0".into(),
            manifest_digest: None,
        });
        let subdir_only = GitSource {
            subdir: Some("node-hub/dora-yolo".into()),
            ..source(repo, "abc123")
        };
        let hub_only = GitSource {
            hub: hub.clone(),
            ..source(repo, "abc123")
        };
        let hub_entry = GitSource {
            hub,
            ..subdir_only.clone()
        };
        for entry in [hub_entry, subdir_only, hub_only] {
            let lockfile = BuildLockfile {
                version: LOCKFILE_VERSION,
                descriptor_fingerprint: Some("abc".into()),
                git_sources: BTreeMap::from([("detector".parse().unwrap(), entry)]),
                binary_sources: BTreeMap::new(),
                hub_archive_sha256: BTreeMap::new(),
            };
            let err = lockfile
                .get_source(&"detector".parse().unwrap(), repo)
                .unwrap_err()
                .to_string();
            assert!(err.contains("hub node"), "{err}");
            assert!(err.contains("--write-lockfile"), "{err}");
        }
    }

    #[test]
    fn fingerprint_detects_source_graph_drift() {
        let mut before = BTreeMap::new();
        before.insert(
            "node-a".parse().unwrap(),
            NodeSource::GitBranch {
                repo: "https://example.com/repo".to_string(),
                rev: Some(GitRepoRev::Branch("main".to_string())),
            },
        );
        let mut after = before.clone();
        after.insert(
            "node-b".parse().unwrap(),
            NodeSource::GitBranch {
                repo: "https://example.com/repo2".to_string(),
                rev: Some(GitRepoRev::Tag("v1.2.3".to_string())),
            },
        );

        let before_fp = BuildLockfile::fingerprint_descriptor_git_sources(&before);
        let after_fp = BuildLockfile::fingerprint_descriptor_git_sources(&after);
        assert_ne!(before_fp, after_fp);
    }

    /// The fingerprint is persisted in lockfiles: pin its exact value so a
    /// change to the digest shows up as a test failure, not as spurious
    /// "descriptor drift" in every existing lockfile.
    #[test]
    fn fingerprint_digest_is_stable() {
        assert_eq!(
            BuildLockfile::fingerprint_descriptor_git_sources(&BTreeMap::new()),
            "3519056b2efa671e"
        );
    }

    #[test]
    fn rejects_v1_lockfile_without_fingerprint_in_locked_mode() {
        let lockfile = BuildLockfile {
            version: 1,
            descriptor_fingerprint: None,
            git_sources: BTreeMap::new(),
            binary_sources: BTreeMap::new(),
            hub_archive_sha256: BTreeMap::new(),
        };
        let err = lockfile
            .ensure_descriptor_fingerprint_matches("expected")
            .unwrap_err();
        assert!(err.to_string().contains("missing `descriptor_fingerprint`"));
    }

    #[test]
    fn binary_sources_roundtrip_and_bump_version() {
        use dora_message::common::HubProvenance;

        let tmp = tempfile::tempdir().unwrap();
        let lockfile_path = tmp.path().join("bin.dora-lock.yaml");
        let mut binary_sources = BTreeMap::new();
        binary_sources.insert(
            "lidar".parse().unwrap(),
            BinaryPin {
                platform: "linux-x86_64".into(),
                url: "https://example.com/lidar-linux-x86_64".into(),
                sha256: "a".repeat(64),
                hub: HubProvenance {
                    name: "acme/lidar".into(),
                    version: "2.1.0".into(),
                    manifest_digest: Some("deadbeef".into()),
                },
            },
        );
        BuildLockfile::write_git_sources(
            &lockfile_path,
            &BTreeMap::new(),
            &binary_sources,
            &BTreeMap::new(),
            "fp",
        )
        .unwrap();
        let loaded = BuildLockfile::read_from(&lockfile_path).unwrap();
        // a binary pin is a hub entry -> the v3 schema, so older dora fails loud
        assert_eq!(loaded.version, LOCKFILE_VERSION);
        assert_eq!(loaded.binary_sources, binary_sources);
        let node_id: NodeId = "lidar".parse().unwrap();
        assert_eq!(
            loaded.binary_sources[&node_id].url,
            binary_sources[&node_id].url
        );
    }
}
