use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use colored::Colorize;
use dora_core::{
    build::{BuildInfo, BuildLogger, Builder, GitManager, LogLevelOrStdout, PrevGitSource},
    descriptor::{Descriptor, DescriptorExt},
};
use dora_hub_client::registry::{
    FallbackSource, configured_registry_url, materialize_fallback_checkout,
    registry_fallback_source,
};
use dora_message::{SessionId, common::GitSource, id::NodeId};
use eyre::Context;

use crate::session::DataflowSession;

/// Build layout and opt-in registry fallback inputs for one local build.
#[derive(Clone, Debug)]
pub struct BuildLayout {
    pub working_dir: PathBuf,
    /// `--offline`: do not probe the hosting source or fetch a registry
    /// archive fallback.
    pub offline: bool,
    /// Pinned registry archive checksums for registry-resolved nodes in this
    /// build (kept out of the frozen wire `HubProvenance`).
    pub hub_archive_sha256: BTreeMap<NodeId, String>,
}

pub fn build_dataflow_locally(
    dataflow: Descriptor,
    git_sources: &BTreeMap<NodeId, GitSource>,
    dataflow_session: &DataflowSession,
    layout: BuildLayout,
    uv: bool,
    parallel: bool,
    node_working_dir_overrides: &BTreeMap<NodeId, PathBuf>,
) -> eyre::Result<BuildInfo> {
    let runtime = tokio::runtime::Runtime::new()?;

    runtime.block_on(build_dataflow(
        dataflow,
        git_sources,
        dataflow_session,
        layout,
        uv,
        parallel,
        node_working_dir_overrides,
    ))
}

async fn build_dataflow(
    dataflow: Descriptor,
    git_sources: &BTreeMap<NodeId, GitSource>,
    dataflow_session: &DataflowSession,
    layout: BuildLayout,
    uv: bool,
    parallel: bool,
    node_working_dir_overrides: &BTreeMap<NodeId, PathBuf>,
) -> eyre::Result<BuildInfo> {
    let offline = layout.offline;
    let registry_configured = configured_registry_url().is_some();
    let hub_archive_sha256 = layout.hub_archive_sha256.clone();
    // Matches `Builder::build_node`'s clone target (`base_working_dir.join("git")`).
    let git_clone_root = layout.working_dir.join("git");
    let builder = Builder {
        session_id: dataflow_session.session_id,
        base_working_dir: layout.working_dir,
        uv,
    };
    let nodes = dataflow.resolve_aliases_and_set_defaults()?;

    let mut git_manager = GitManager::default();
    let prev_git_sources = &dataflow_session.git_sources;
    // Reuse already-materialized fallback dirs when multiple nodes in the same
    // dataflow share a hub package whose primary hosting source failed.
    let mut fallback_dirs: BTreeMap<(String, String, String, String, String), PathBuf> =
        BTreeMap::new();

    let mut tasks = Vec::new();

    // Resolve git sources and prepare build tasks (sequential due to &mut git_manager)
    for node in nodes.into_values() {
        let node_id = node.id.clone();
        let mut git_source = git_sources.get(&node_id).cloned();
        let prev_git_source = prev_git_sources.get(&node_id).cloned();
        let mut prev_git = prev_git_source.map(|prev_source| PrevGitSource {
            // compare clone identity (repo + commit) only: hub provenance and
            // subdir don't change which directory the clone occupies
            still_needed_for_this_build: git_sources
                .values()
                .any(|s| s.repo == prev_source.repo && s.commit_hash == prev_source.commit_hash),
            git_source: prev_source,
        });

        // `--hub-override` roots this node's build (and, via the recorded
        // working dir, its spawn) at a local checkout instead of the dataflow
        // dir or a git clone.
        let mut node_builder = builder.clone();
        if let Some(override_dir) = node_working_dir_overrides.get(&node_id) {
            node_builder.base_working_dir = override_dir.clone();
        }

        // Trigger the checksum-verified registry archive fallback only when
        // the real `GitManager` clone/checkout actually fails — never via a
        // separate throwaway probe that would double-download healthy repos or
        // misfire on slow links / force-pushed commits.
        if !offline
            && registry_configured
            && let Some(source) = git_source.as_ref()
            && let Some(hub) = source.hub.as_ref()
            && let Some(expected_archive_sha256) = hub_archive_sha256.get(&node_id).cloned()
        {
            let fallback_key = (
                source.repo.clone(),
                source.commit_hash.clone(),
                hub.name.clone(),
                hub.version.clone(),
                expected_archive_sha256.clone(),
            );
            if let Some(short_dir) = fallback_dirs.get(&fallback_key) {
                node_builder.base_working_dir = short_dir.clone();
                git_source = None;
                prev_git = None;
            } else {
                let hub_name = hub.name.clone();
                let hub_version = hub.version.clone();
                let mut prepare_logger = LocalBuildLogger {
                    node_id: node_id.clone(),
                };
                match prepare_hub_source_or_fallback(
                    dataflow_session.session_id,
                    &node_id,
                    source,
                    prev_git.take(),
                    &git_clone_root,
                    &mut git_manager,
                    &mut prepare_logger,
                    move || {
                        registry_fallback_source(
                            &hub_name,
                            &hub_version,
                            Some(&expected_archive_sha256),
                            false,
                        )
                    },
                )
                .await?
                {
                    PreparedHubSource::PrimaryReady => {
                        // `clone_dir` is already checked out on disk; `build_node`
                        // will reuse it directly with no network access and still
                        // apply `subdir` validation/confinement.
                    }
                    PreparedHubSource::FallbackDir(short_dir) => {
                        fallback_dirs.insert(fallback_key, short_dir.clone());
                        node_builder.base_working_dir = short_dir;
                        git_source = None;
                    }
                }
            }
        }

        let task = node_builder
            .build_node(
                node,
                git_source,
                prev_git,
                LocalBuildLogger {
                    node_id: node_id.clone(),
                },
                &mut git_manager,
            )
            .await
            .wrap_err_with(|| format!("failed to build node `{node_id}`"))?;
        tasks.push((node_id, task));
    }

    let mut info = BuildInfo {
        node_working_dirs: Default::default(),
        python_env_dirs: Default::default(),
        // hub-sourced nodes are spawned with confined path resolution
        confined_nodes: git_sources
            .iter()
            .filter(|(_, source)| source.hub.is_some())
            .map(|(node_id, _)| node_id.clone())
            .collect(),
    };

    if parallel && tasks.len() > 1 {
        tracing::info!("Building {} nodes in parallel", tasks.len());
        let mut join_set = tokio::task::JoinSet::new();
        for (node_id, task) in tasks {
            join_set.spawn(async move {
                let node = task
                    .await
                    .with_context(|| format!("failed to build node `{node_id}`"))?;
                Ok::<_, eyre::Report>((node_id, node))
            });
        }
        while let Some(result) = join_set.join_next().await {
            let (node_id, node) = result.context("build task panicked")??;
            info.node_working_dirs
                .insert(node_id.clone(), node.node_working_dir);
            if let Some(python_env_dir) = node.python_env_dir {
                info.python_env_dirs.insert(node_id, python_env_dir);
            }
        }
    } else {
        for (node_id, task) in tasks {
            let node = task
                .await
                .with_context(|| format!("failed to build node `{node_id}`"))?;
            info.node_working_dirs
                .insert(node_id.clone(), node.node_working_dir);
            if let Some(python_env_dir) = node.python_env_dir {
                info.python_env_dirs.insert(node_id, python_env_dir);
            }
        }
    }

    Ok(info)
}

struct LocalBuildLogger {
    node_id: NodeId,
}

#[derive(Debug, PartialEq, Eq)]
enum PreparedHubSource {
    /// The primary hosting clone/checkout succeeded and is ready on disk.
    PrimaryReady,
    /// The primary hosting clone/checkout failed; use this short per-dataflow
    /// working directory materialized from the checksum-verified fallback.
    FallbackDir(PathBuf),
}

#[allow(clippy::too_many_arguments)]
async fn prepare_hub_source_or_fallback<L, F>(
    session_id: SessionId,
    node_id: &NodeId,
    source: &GitSource,
    prev_git: Option<PrevGitSource>,
    git_clone_root: &Path,
    git_manager: &mut GitManager,
    logger: &mut L,
    fallback_fn: F,
) -> eyre::Result<PreparedHubSource>
where
    L: BuildLogger,
    F: FnOnce() -> eyre::Result<Option<FallbackSource>> + Send + 'static,
{
    let primary_err = match git_manager.choose_clone_dir(
        session_id,
        source.repo.clone(),
        source.commit_hash.clone(),
        prev_git,
        git_clone_root,
    ) {
        Ok(git_folder) => match git_folder.prepare(logger).await {
            // `GitManager::choose_clone_dir` records `clone_dir` in the
            // session's `planned_clone_dirs` before `prepare()` runs. If an
            // earlier node's clone failed, a second node for the same source
            // takes the `Reuse` arm and gets back the non-existent path as
            // `Ok`. Verify the directory actually exists before treating the
            // primary checkout as ready.
            Ok(dir) if dir.is_dir() => return Ok(PreparedHubSource::PrimaryReady),
            Ok(dir) => eyre::eyre!(
                "primary git clone directory `{}` is missing after prepare",
                dir.display()
            ),
            Err(err) => err,
        },
        Err(err) => err,
    };

    let hub_key = source
        .hub
        .as_ref()
        .map(|h| format!("{}@{}", h.name, h.version))
        .unwrap_or_else(|| node_id.to_string());
    let clone_root = git_clone_root.to_path_buf();
    let fallback = tokio::task::spawn_blocking(move || {
        let Some(fallback) = fallback_fn()? else {
            return Ok(None);
        };
        let work_dir = materialize_fallback_checkout(
            &fallback.repo_dir,
            &fallback.commit_hash,
            &clone_root,
            &hub_key,
        )?;
        Ok::<_, eyre::Report>(Some(work_dir))
    })
    .await;

    match fallback {
        Ok(Ok(Some(work_dir))) => {
            eprintln!(
                "  warning: hosting source for `{node_id}` failed ({primary_err}); \
                 using the checksum-verified registry archive fallback"
            );
            Ok(PreparedHubSource::FallbackDir(work_dir))
        }
        Ok(Ok(None)) => {
            eprintln!(
                "  warning: hosting source for `{node_id}` failed and \
                 the registry has no fallback archive"
            );
            Err(primary_err).wrap_err_with(|| format!("failed to build node `{node_id}`"))
        }
        Ok(Err(error)) => {
            eprintln!("  warning: registry fallback for `{node_id}` failed: {error:#}");
            Err(primary_err).wrap_err_with(|| format!("failed to build node `{node_id}`"))
        }
        Err(error) => {
            eprintln!("  warning: registry fallback task for `{node_id}` failed: {error}");
            Err(primary_err).wrap_err_with(|| format!("failed to build node `{node_id}`"))
        }
    }
}

impl BuildLogger for LocalBuildLogger {
    type Clone = Self;

    async fn log_message(
        &mut self,
        level: impl Into<LogLevelOrStdout> + Send,
        message: impl Into<String> + Send,
    ) {
        let level = match level.into() {
            LogLevelOrStdout::LogLevel(level) => match level {
                log::Level::Error => "ERROR ".red(),
                log::Level::Warn => "WARN  ".yellow(),
                log::Level::Info => "INFO  ".green(),
                log::Level::Debug => "DEBUG ".bright_blue(),
                log::Level::Trace => "TRACE ".dimmed(),
            },
            LogLevelOrStdout::Stdout => "stdout".italic().dimmed(),
        };
        let node = self.node_id.to_string().bold().bright_black();
        let message: String = message.into();
        println!("{node}: {level}   {message}");
    }

    async fn try_clone(&self) -> eyre::Result<Self::Clone> {
        Ok(LocalBuildLogger {
            node_id: self.node_id.clone(),
        })
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    /// A failing node build must name the node in both build modes; the
    /// parallel path used to report only "node build failed".
    #[test]
    fn failed_build_names_the_node_in_both_modes() {
        let tmp = tempfile::tempdir().unwrap();
        let yaml = "nodes:\n  \
             - id: ok-node\n    path: ok\n    build: \"true\"\n  \
             - id: broken-node\n    path: broken\n    build: \"false\"\n";
        let descriptor = Descriptor::parse(yaml.as_bytes().to_vec()).unwrap();
        for parallel in [false, true] {
            let err = build_dataflow_locally(
                descriptor.clone(),
                &BTreeMap::new(),
                &DataflowSession::default(),
                BuildLayout {
                    working_dir: tmp.path().to_owned(),
                    offline: false,
                    hub_archive_sha256: BTreeMap::new(),
                },
                false,
                parallel,
                &BTreeMap::new(),
            )
            .unwrap_err();
            assert!(
                format!("{err:?}").contains("failed to build node `broken-node`"),
                "parallel={parallel}: {err:?}"
            );
        }
    }
}

#[cfg(test)]
mod fallback_tests {
    use super::*;

    fn init_local_git_repo(dir: &Path, filename: &str, content: &str) -> String {
        let run = |args: &[&str]| {
            let status = dora_hub_client::transport::git_command(Some(dir))
                .args(args)
                .status()
                .unwrap();
            assert!(status.success(), "git {args:?} failed");
        };
        run(&["init", "-q"]);
        run(&["config", "user.email", "test@example.com"]);
        run(&["config", "user.name", "Test"]);
        run(&["config", "commit.gpgsign", "false"]);
        std::fs::write(dir.join(filename), content).unwrap();
        run(&["add", "-A"]);
        run(&["commit", "-q", "-m", "init"]);
        let out = dora_hub_client::transport::git_command(Some(dir))
            .args(["rev-parse", "HEAD"])
            .output()
            .unwrap();
        assert!(out.status.success());
        String::from_utf8(out.stdout).unwrap().trim().to_string()
    }

    fn file_repo_url(dir: &Path) -> String {
        dora_hub_client::local_path_to_file_url(&dir.to_string_lossy()).unwrap()
    }

    #[tokio::test]
    async fn primary_clone_success_never_invokes_registry_fallback() {
        let tmp = tempfile::tempdir().unwrap();
        let repo_dir = tmp.path().join("primary");
        std::fs::create_dir_all(&repo_dir).unwrap();
        let commit = init_local_git_repo(&repo_dir, "node.py", "print('primary')\n");

        let source = GitSource {
            repo: file_repo_url(&repo_dir),
            commit_hash: commit,
            subdir: None,
            hub: Some(dora_message::common::HubProvenance {
                name: "acme/node".into(),
                version: "1.0.0".into(),
                manifest_digest: None,
            }),
        };
        let node_id: NodeId = "hub-node".parse().unwrap();
        let clone_root = tmp.path().join("flow").join("git");
        let mut git_manager = GitManager::default();
        let mut logger = LocalBuildLogger {
            node_id: node_id.clone(),
        };
        let called = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let called_clone = called.clone();

        let result = prepare_hub_source_or_fallback(
            SessionId::generate(),
            &node_id,
            &source,
            None,
            &clone_root,
            &mut git_manager,
            &mut logger,
            move || {
                called_clone.store(true, std::sync::atomic::Ordering::SeqCst);
                Ok(None)
            },
        )
        .await
        .unwrap();

        assert_eq!(result, PreparedHubSource::PrimaryReady);
        assert!(
            !called.load(std::sync::atomic::Ordering::SeqCst),
            "fallback must not be called when primary clone succeeds"
        );
    }

    #[tokio::test]
    async fn failed_primary_clone_triggers_short_path_fallback() {
        let tmp = tempfile::tempdir().unwrap();
        let fallback_repo = tmp.path().join("cached-fallback");
        std::fs::create_dir_all(&fallback_repo).unwrap();
        let fb_commit = init_local_git_repo(&fallback_repo, "node.py", "print('fallback')\n");

        let missing_repo = tmp.path().join("missing-primary");
        let source = GitSource {
            repo: file_repo_url(&missing_repo),
            commit_hash: "a".repeat(40),
            subdir: None,
            hub: Some(dora_message::common::HubProvenance {
                name: "acme/node".into(),
                version: "1.0.0".into(),
                manifest_digest: None,
            }),
        };
        let node_id: NodeId = "hub-node".parse().unwrap();
        let clone_root = tmp.path().join("flow").join("git");
        let mut git_manager = GitManager::default();
        let mut logger = LocalBuildLogger {
            node_id: node_id.clone(),
        };
        let fb_repo_url = file_repo_url(&fallback_repo);
        let fb_repo_dir = fallback_repo.clone();
        let fb_commit_clone = fb_commit.clone();

        let result = prepare_hub_source_or_fallback(
            SessionId::generate(),
            &node_id,
            &source,
            None,
            &clone_root,
            &mut git_manager,
            &mut logger,
            move || {
                Ok(Some(FallbackSource {
                    repo: fb_repo_url,
                    repo_dir: fb_repo_dir,
                    commit_hash: fb_commit_clone,
                }))
            },
        )
        .await
        .unwrap();

        let PreparedHubSource::FallbackDir(work_dir) = result else {
            panic!("expected FallbackDir, got {result:?}");
        };
        assert_eq!(
            work_dir.parent(),
            Some(clone_root.join("hub-fb").as_path()),
            "fallback working dir should live directly under <git>/hub-fb/<hash>: {}",
            work_dir.display()
        );
        assert_eq!(
            std::fs::read_to_string(work_dir.join("node.py")).unwrap(),
            "print('fallback')\n"
        );
    }

    #[tokio::test]
    async fn missing_fallback_propagates_primary_clone_error() {
        let tmp = tempfile::tempdir().unwrap();
        let missing_repo = tmp.path().join("missing-primary");
        let source = GitSource {
            repo: file_repo_url(&missing_repo),
            commit_hash: "b".repeat(40),
            subdir: None,
            hub: Some(dora_message::common::HubProvenance {
                name: "acme/node".into(),
                version: "1.0.0".into(),
                manifest_digest: None,
            }),
        };
        let node_id: NodeId = "hub-node".parse().unwrap();
        let clone_root = tmp.path().join("flow").join("git");
        let mut git_manager = GitManager::default();
        let mut logger = LocalBuildLogger {
            node_id: node_id.clone(),
        };

        let err = prepare_hub_source_or_fallback(
            SessionId::generate(),
            &node_id,
            &source,
            None,
            &clone_root,
            &mut git_manager,
            &mut logger,
            || Ok(None),
        )
        .await
        .unwrap_err();
        assert!(
            format!("{err:?}").contains("failed to build node `hub-node`"),
            "unexpected error: {err:?}"
        );
    }

    #[tokio::test]
    async fn duplicate_hub_source_falls_back_for_both_nodes() {
        let tmp = tempfile::tempdir().unwrap();
        let fallback_repo = tmp.path().join("cached-fallback");
        std::fs::create_dir_all(&fallback_repo).unwrap();
        let fb_commit = init_local_git_repo(&fallback_repo, "node.py", "print('fallback')\n");

        let missing_repo = tmp.path().join("missing-primary");
        let source = GitSource {
            repo: file_repo_url(&missing_repo),
            commit_hash: "c".repeat(40),
            subdir: None,
            hub: Some(dora_message::common::HubProvenance {
                name: "acme/node".into(),
                version: "1.0.0".into(),
                manifest_digest: None,
            }),
        };
        let session_id = SessionId::generate();
        let clone_root = tmp.path().join("flow").join("git");
        let mut git_manager = GitManager::default();
        let fb_repo_url = file_repo_url(&fallback_repo);

        let mut dirs = Vec::new();
        for id in ["hub-node-a", "hub-node-b"] {
            let node_id: NodeId = id.parse().unwrap();
            let mut logger = LocalBuildLogger {
                node_id: node_id.clone(),
            };
            let url = fb_repo_url.clone();
            let repo_dir = fallback_repo.clone();
            let commit = fb_commit.clone();
            let result = prepare_hub_source_or_fallback(
                session_id,
                &node_id,
                &source,
                None,
                &clone_root,
                &mut git_manager,
                &mut logger,
                move || {
                    Ok(Some(FallbackSource {
                        repo: url,
                        repo_dir,
                        commit_hash: commit,
                    }))
                },
            )
            .await
            .unwrap();
            let PreparedHubSource::FallbackDir(work_dir) = result else {
                panic!("node `{id}` should fall back, got {result:?}");
            };
            assert_eq!(
                std::fs::read_to_string(work_dir.join("node.py")).unwrap(),
                "print('fallback')\n"
            );
            dirs.push(work_dir);
        }
        assert_eq!(dirs[0], dirs[1]);
    }
}
