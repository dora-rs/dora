use crate::build::{BuildLogger, PrevGitSource};
use dora_message::{DataflowId, SessionId, common::LogLevel};
use eyre::{ContextCompat, WrapErr, bail};
use git2::FetchOptions;
use itertools::Itertools;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
};
use url::Url;

#[derive(Default)]
pub struct GitManager {
    /// Directories that are currently in use by running dataflows.
    pub clones_in_use: BTreeMap<PathBuf, BTreeSet<DataflowId>>,
    /// Builds that are prepared, but not done yet.
    prepared_builds: BTreeMap<SessionId, PreparedBuild>,
    /// Clone dirs that some `GitFolder` is actively writing into right now,
    /// process-wide, across every build session, with a count of how many
    /// writers claimed each dir. A `NewClone`/`CopyAndFetch`/`RenameAndFetch`
    /// claims its target dir here as soon as it's chosen and releases it once
    /// that `GitFolder` is dropped (its clone/fetch task finished, failed, or
    /// got cancelled). `prepared_builds` alone can't answer "is anyone
    /// writing to this dir right now": it's scoped by SessionId and a
    /// session's entries linger until that same session happens to build
    /// again, which for a one-shot session never happens. Gating the Reuse
    /// HEAD-check on that instead would let a stale dir shed verification
    /// forever the moment any session had ever planned it (#2711).
    ///
    /// This counts instead of tracking membership because two sessions can
    /// both choose a writing arm for the same dir before it exists on disk;
    /// with a plain set the first claim to drop would strip the protection
    /// while the second writer is still going.
    clones_in_progress: Arc<Mutex<BTreeMap<PathBuf, DirWriters>>>,
}

/// The writers currently claiming one clone dir (see
/// `GitManager::clones_in_progress`).
struct DirWriters {
    count: usize,
    /// Never sent on; dropped together with this entry once the last writer
    /// releases its claim. A `Reuse` of the dir subscribes to it and waits for
    /// that before using the dir: `dora build --parallel` runs every node's
    /// `prepare` at once, and a reuse that ran ahead of a sibling node's clone
    /// found no directory.
    done: tokio::sync::watch::Sender<()>,
}

/// Releases a `clones_in_progress` claim when the owning `GitFolder` is
/// dropped, whatever the reason (clone finished, failed, or was cancelled).
struct InProgressClaim {
    dir: PathBuf,
    claims: Arc<Mutex<BTreeMap<PathBuf, DirWriters>>>,
}

impl Drop for InProgressClaim {
    fn drop(&mut self) {
        let mut claims = lock_in_progress(&self.claims);
        if let Some(writers) = claims.get_mut(&self.dir) {
            writers.count -= 1;
            if writers.count == 0 {
                claims.remove(&self.dir);
            }
        }
    }
}

/// Locks `clones_in_progress`, recovering from poisoning instead of
/// panicking. A panic elsewhere while this lock was held must not leave the
/// map stuck: `InProgressClaim::drop` runs during unwinding, where a panic
/// here would abort the process, and any panic-on-poison here would also
/// leave the dir's claim permanently unreleased, exempting it from
/// verification forever.
fn lock_in_progress(
    claims: &Mutex<BTreeMap<PathBuf, DirWriters>>,
) -> std::sync::MutexGuard<'_, BTreeMap<PathBuf, DirWriters>> {
    claims
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[derive(Default)]
struct PreparedBuild {
    /// Clone dirs that will be created during the build process.
    ///
    /// This allows subsequent nodes to reuse the dirs.
    planned_clone_dirs: BTreeSet<PathBuf>,
    /// Previous clone dirs that a node of this build will rename away.
    ///
    /// A later node with the same previous clone can't rename or copy it, as
    /// it will be gone by then (#4000).
    renamed_prev_clone_dirs: BTreeSet<PathBuf>,
}

impl GitManager {
    pub fn choose_clone_dir(
        &mut self,
        session_id: SessionId,
        repo: String,
        commit_hash: String,
        prev_git: Option<PrevGitSource>,
        target_dir: &Path,
    ) -> eyre::Result<GitFolder> {
        let repo_url = Url::parse(&repo).context("failed to parse git repository URL")?;
        let clone_dir = Self::clone_dir_path(target_dir, &repo_url, &commit_hash)?;

        let prev_commit_hash = prev_git
            .as_ref()
            .filter(|p| p.git_source.repo == repo)
            .map(|p| &p.git_source.commit_hash);

        if let Some(using) = self.clones_in_use.get(&clone_dir)
            && !using.is_empty()
        {
            // The directory is currently in use by another dataflow. Rebuilding
            // while a dataflow is running could lead to unintended behavior.
            eyre::bail!(
                "the build directory is still in use by the following \
                    dataflows, please stop them before rebuilding: {}",
                using.iter().join(", ")
            )
        }

        let reuse = if self.clone_dir_ready(session_id, &clone_dir) {
            // The directory already contains a checkout of the commit we're interested in.
            // So we can simply reuse the directory without doing any additional git
            // operations.
            //
            // Only hand down a commit to verify (see the Reuse arm) when nobody is
            // actively writing to this dir right now. A dir that's still being
            // cloned into -- by a sibling node in this session, or by an entirely
            // different, concurrently-running session sharing this daemon's
            // GitManager -- must never have its HEAD checked or be deleted, so I
            // skip verification and just reuse it, same as before this change.
            // Instead, wait for those writers to finish before using it.
            let writers = lock_in_progress(&self.clones_in_progress)
                .get(&clone_dir)
                .map(|writers| writers.done.subscribe());
            ReuseOptions::Reuse {
                dir: clone_dir.clone(),
                verify_commit: writers.is_none().then_some(commit_hash),
                wait_for: writers,
            }
        } else if let Some(previous_commit_hash) = prev_commit_hash {
            // we might be able to update a previous clone
            let prev_clone_dir = Self::clone_dir_path(target_dir, &repo_url, previous_commit_hash)?;

            if prev_clone_dir.exists() {
                let still_needed = prev_git
                    .map(|g| g.still_needed_for_this_build)
                    .unwrap_or(false);
                let used_by_others = self
                    .clones_in_use
                    .get(&prev_clone_dir)
                    .map(|ids| !ids.is_empty())
                    .unwrap_or(false);
                let renamed_by_earlier_node = self
                    .prepared_builds
                    .get(&session_id)
                    .is_some_and(|p| p.renamed_prev_clone_dirs.contains(&prev_clone_dir));
                if renamed_by_earlier_node {
                    // an earlier node of this build moves the previous clone
                    // away -> it won't be there to rename or copy, clone anew
                    ReuseOptions::NewClone {
                        target_dir: clone_dir.clone(),
                        repo_url,
                        commit_hash,
                    }
                } else if still_needed || used_by_others {
                    // previous clone is still in use -> we cannot rename it, but we can copy it
                    ReuseOptions::CopyAndFetch {
                        from: prev_clone_dir,
                        target_dir: clone_dir.clone(),
                        commit_hash,
                    }
                } else {
                    // there is an unused previous clone that is no longer needed -> rename it
                    self.prepared_builds
                        .entry(session_id)
                        .or_default()
                        .renamed_prev_clone_dirs
                        .insert(prev_clone_dir.clone());
                    ReuseOptions::RenameAndFetch {
                        from: prev_clone_dir,
                        target_dir: clone_dir.clone(),
                        commit_hash,
                    }
                }
            } else {
                // no existing clone associated with previous build id
                ReuseOptions::NewClone {
                    target_dir: clone_dir.clone(),
                    repo_url,
                    commit_hash,
                }
            }
        } else {
            // no previous build that we can reuse
            ReuseOptions::NewClone {
                target_dir: clone_dir.clone(),
                repo_url,
                commit_hash,
            }
        };
        self.register_ready_clone_dir(session_id, clone_dir.clone());

        // Claim the dir as in-progress for every arm that's about to write
        // into it, so a concurrent Reuse elsewhere skips verification instead
        // of racing the write.
        let claim = matches!(
            reuse,
            ReuseOptions::NewClone { .. }
                | ReuseOptions::CopyAndFetch { .. }
                | ReuseOptions::RenameAndFetch { .. }
        )
        .then(|| {
            lock_in_progress(&self.clones_in_progress)
                .entry(clone_dir.clone())
                .or_insert_with(|| DirWriters {
                    count: 0,
                    done: tokio::sync::watch::Sender::new(()),
                })
                .count += 1;
            InProgressClaim {
                dir: clone_dir,
                claims: self.clones_in_progress.clone(),
            }
        });

        Ok(GitFolder {
            reuse,
            _claim: claim,
        })
    }

    pub fn clone_dir_ready(&self, session_id: SessionId, dir: &Path) -> bool {
        self.prepared_builds
            .get(&session_id)
            .map(|p| p.planned_clone_dirs.contains(dir))
            .unwrap_or(false)
            || dir.exists()
    }

    pub fn register_ready_clone_dir(&mut self, session_id: SessionId, dir: PathBuf) -> bool {
        self.prepared_builds
            .entry(session_id)
            .or_default()
            .planned_clone_dirs
            .insert(dir)
    }

    pub fn clone_dir_path(
        base_dir: &Path,
        repo_url: &Url,
        commit_hash: &String,
    ) -> eyre::Result<PathBuf> {
        // file:// URLs (local mirrors, air-gapped setups, tests) have no
        // hostname — group their clones under a "localhost" directory
        let host = repo_url.host_str().unwrap_or("localhost");
        let mut path = base_dir.join(sanitize_dir_component(host));
        // A `file:///C:/...` URL parses with the drive letter (`C:`) as its
        // first path segment; the colon makes that an unnameable directory on
        // Windows (#2742). Sanitize every component so the cache path is legal
        // on all platforms — a no-op for normal `https://host/owner/repo` URLs,
        // whose segments carry no reserved characters.
        path.extend(
            repo_url
                .path_segments()
                .context("no path in git URL")?
                .map(sanitize_dir_component),
        );
        // The commit hash becomes a path component, and on the `--locked` path
        // it comes verbatim from the lockfile (only its repo is compared). A
        // value such as `../../..` would escape `base_dir`: the node would be
        // built in an arbitrary existing directory, and a later update of the
        // same repo would rename (and, if the fetch then failed, delete) it.
        // Every legitimate source (`git rev-parse`, descriptor `rev:`, hub
        // pins) produces a (possibly abbreviated) hex hash.
        if !is_commit_hash_component(commit_hash) {
            eyre::bail!("invalid git commit hash `{commit_hash}`: expected 4 to 64 hex digits");
        }
        let path = path.join(commit_hash);
        Ok(dunce::simplified(&path).to_owned())
    }

    pub fn clear_planned_builds(&mut self, session_id: SessionId) {
        self.prepared_builds.remove(&session_id);
    }
}

pub struct GitFolder {
    /// Specifies whether an existing repo should be reused.
    reuse: ReuseOptions,
    /// Held for as long as this `GitFolder` is writing to its clone dir;
    /// releases the `clones_in_progress` claim on drop. `None` for the Reuse
    /// arm, which never writes.
    _claim: Option<InProgressClaim>,
}

impl GitFolder {
    pub async fn prepare(self, logger: &mut impl BuildLogger) -> eyre::Result<PathBuf> {
        let GitFolder { reuse, _claim } = self;

        tracing::info!("reuse: {reuse:?}");
        let clone_dir = match reuse {
            ReuseOptions::NewClone {
                target_dir,
                repo_url,
                commit_hash,
            } => {
                logger
                    .log_message(
                        LogLevel::Info,
                        format!(
                            "cloning {repo_url}#{commit_hash} into {}",
                            target_dir.display()
                        ),
                    )
                    .await;

                // Clone into a temporary sibling dir and only atomically
                // `rename` it into `target_dir` once the checkout has fully
                // succeeded (see `promote_clone`). A crash mid-clone then leaves
                // a half-written repo under the temp name, never at `target_dir`.
                let tmp_dir = partial_clone_path(&target_dir);

                let clone_target = tmp_dir.clone();
                let checkout_result = match tokio::task::spawn_blocking(move || {
                    let repository = clone_into(repo_url.clone(), &clone_target)
                        .with_context(|| format!("failed to clone git repo from `{repo_url}`"))?;
                    checkout_tree(&repository, &commit_hash)
                        .with_context(|| format!("failed to checkout commit `{commit_hash}`"))
                    // `repository` is dropped here, before the rename in
                    // `promote_clone`, so no git2 handles remain open on the temp
                    // dir (Windows refuses to rename a dir with open handles).
                })
                .await
                {
                    Ok(result) => result,
                    // A panic in the blocking clone/checkout task must not abort the
                    // whole build: route it through the same cleanup + `bail!` arm as
                    // an ordinary clone error so we don't leave a half-written clone
                    // behind for the next build to reuse (#2480).
                    Err(join_err) => {
                        Err(eyre::Report::new(join_err)).context("git clone/checkout task panicked")
                    }
                };

                match checkout_result {
                    Ok(()) => promote_clone(logger, &tmp_dir, &target_dir).await?,
                    Err(err) => {
                        logger
                            .log_message(LogLevel::Error, format!("{err:?}"))
                            .await;
                        cleanup_failed_clone(logger, &tmp_dir).await;
                        bail!(err)
                    }
                }
            }
            ReuseOptions::CopyAndFetch {
                from,
                target_dir,
                commit_hash,
            } => {
                // Copy + fetch + checkout into a temp sibling and promote it
                // into `target_dir` only once every step succeeds. That keeps
                // the whole operation all-or-nothing: a crash mid-copy (or a
                // failed fetch) leaves a half-copied dir under the temp name,
                // never a broken `.git` at `target_dir` that a later build would
                // reuse and build the wrong commit from (#2480) or wedge on
                // (#2808).
                let tmp_dir = partial_clone_path(&target_dir);
                let from_clone = from.clone();
                let to = tmp_dir.clone();

                let result: eyre::Result<()> = async {
                    tokio::task::spawn_blocking(move || {
                        std::fs::create_dir_all(&to)
                            .context("failed to create directory for copying git repo")?;
                        fs_extra::dir::copy(
                            &from_clone,
                            &to,
                            &fs_extra::dir::CopyOptions::new().content_only(true),
                        )
                        .with_context(|| {
                            format!(
                                "failed to copy repo clone from `{}` to `{}`",
                                from_clone.display(),
                                to.display()
                            )
                        })
                    })
                    .await??;

                    logger
                        .log_message(
                            LogLevel::Info,
                            format!("fetching changes after copying {}", from.display()),
                        )
                        .await;

                    let repository = fetch_changes(&tmp_dir, &commit_hash).await?;
                    checkout_tree(&repository, &commit_hash)?;
                    Ok(())
                    // `repository` is dropped at the end of this block, before
                    // the rename in `promote_clone` (Windows-safe).
                }
                .await;

                match result {
                    Ok(()) => promote_clone(logger, &tmp_dir, &target_dir).await?,
                    Err(err) => {
                        cleanup_failed_clone(logger, &tmp_dir).await;
                        bail!(err)
                    }
                }
            }
            ReuseOptions::RenameAndFetch {
                from,
                target_dir,
                commit_hash,
            } => {
                // Rename the old clone into a temp sibling (not straight onto
                // `target_dir`), fetch + checkout there, and promote it into
                // place only once both succeed. If the fetch or checkout fails
                // -- or the process is killed -- the half-updated repo sits at
                // the temp name, never at `target_dir`, so a later build never
                // reuses an old-commit or broken checkout (#2480, #2808).
                let tmp_dir = partial_clone_path(&target_dir);
                tokio::fs::rename(&from, &tmp_dir)
                    .await
                    .context("failed to rename repo clone")?;

                logger
                    .log_message(
                        LogLevel::Info,
                        format!("fetching changes after renaming {}", from.display()),
                    )
                    .await;

                let result: eyre::Result<()> = async {
                    let repository = fetch_changes(&tmp_dir, &commit_hash).await?;
                    checkout_tree(&repository, &commit_hash)?;
                    Ok(())
                    // `repository` is dropped at the end of this block, before
                    // the rename in `promote_clone` (Windows-safe).
                }
                .await;

                match result {
                    Ok(()) => promote_clone(logger, &tmp_dir, &target_dir).await?,
                    Err(err) => {
                        cleanup_failed_clone(logger, &tmp_dir).await;
                        bail!(err)
                    }
                }
            }
            ReuseOptions::Reuse {
                dir,
                verify_commit,
                wait_for,
            } => {
                if let Some(mut writers) = wait_for {
                    // Nothing is ever sent, so this returns once the last
                    // writer is done: finished, failed, or cancelled.
                    let _ = writers.changed().await;
                    if !dir.exists() {
                        bail!(
                            "the clone into {} that this node shares with another \
                             node failed; see that node's build error",
                            dir.display()
                        );
                    }
                }
                // Belt and braces for #2480: even with the cleanup above, a stale
                // dir could still slip through if remove_dir_all itself failed or
                // we got killed mid-checkout. So for a clone left by a prior build
                // (verify_commit is Some) that's pinned to a full commit hash, I
                // check that HEAD actually points there. verify_commit is None when
                // a sibling node in this build owns the dir and may still be cloning
                // into it, so I leave those completely untouched. Branch and tag
                // pins I can't verify offline, so those pass through too.
                if let Some(commit_hash) = verify_commit
                    && dir.exists()
                    && is_full_commit_hash(&commit_hash)
                {
                    let repo_dir = dir.clone();
                    let head = tokio::task::spawn_blocking(move || -> eyre::Result<String> {
                        let repo =
                            git2::Repository::open(&repo_dir).context("failed to open git repo")?;
                        let id = repo
                            .head()
                            .context("failed to read HEAD")?
                            .peel_to_commit()
                            .context("failed to resolve HEAD commit")?
                            .id()
                            .to_string();
                        Ok(id)
                    })
                    .await
                    .context("HEAD read task panicked")?;

                    match head {
                        // A valid repo sitting on the commit we asked for.
                        Ok(h) if h.eq_ignore_ascii_case(&commit_hash) => {}
                        // A valid repo concretely on some *other* commit, so a
                        // genuine stale leftover. Drop it so the next build
                        // re-clones from scratch, then fail loudly instead of
                        // quietly building the old source.
                        Ok(h) => {
                            cleanup_failed_clone(logger, &dir).await;
                            bail!(
                                "clone dir {} is not on the requested commit {commit_hash} \
                                 (found {h}); I removed it, please rebuild",
                                dir.display()
                            );
                        }
                        // HEAD didn't resolve, so I can't tell a broken leftover
                        // from a clone another process is still writing. My
                        // in-progress set only covers one GitManager and the CLI
                        // builds with its own, so deleting here is how #2711
                        // wipes out a live build. Fail loudly, leave the dir.
                        Err(err) => bail!(
                            "couldn't verify clone dir {} is on commit {commit_hash}: {err:?}; \
                             leaving it in place in case another build is writing it, \
                             please retry",
                            dir.display()
                        ),
                    }
                }

                logger
                    .log_message(
                        LogLevel::Info,
                        format!("reusing up-to-date {}", dir.display()),
                    )
                    .await;
                dir
            }
        };
        Ok(clone_dir)
    }
}

#[derive(Debug)]
enum ReuseOptions {
    /// Create a new clone of the repository.
    NewClone {
        target_dir: PathBuf,
        repo_url: Url,
        commit_hash: String,
    },
    /// Reuse an existing up-to-date clone of the repository.
    ///
    /// `verify_commit` is `Some(hash)` only for a clone left by a prior build,
    /// where it's safe to check HEAD against `hash`. It's `None` when a sibling
    /// node in this same build owns the dir (it may still be cloning into it),
    /// in which case the reuse is a plain read with no HEAD check.
    Reuse {
        dir: PathBuf,
        verify_commit: Option<String>,
        /// Set while other `GitFolder`s are still writing this dir (and then
        /// `verify_commit` is `None`). `prepare` waits until they have all
        /// finished before using it.
        wait_for: Option<tokio::sync::watch::Receiver<()>>,
    },
    /// Copy an older clone of the repository and fetch changes, then reuse it.
    CopyAndFetch {
        from: PathBuf,
        target_dir: PathBuf,
        commit_hash: String,
    },
    /// Rename an older clone of the repository and fetch changes, then reuse it.
    RenameAndFetch {
        from: PathBuf,
        target_dir: PathBuf,
        commit_hash: String,
    },
}

/// Wipe a half-prepared clone dir after a failed clone/fetch/checkout so a
/// later build doesn't pick it up and treat it as a good clone of the commit
/// it was meant to become (#2480). A dir that was never created is fine, I only
/// grumble if a real directory refuses to go away.
async fn cleanup_failed_clone(logger: &mut impl BuildLogger, dir: &Path) {
    match tokio::fs::remove_dir_all(dir).await {
        Ok(()) => {}
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {}
        Err(err) => {
            logger
                .log_message(
                    LogLevel::Error,
                    format!(
                        "couldn't remove clone dir after a failed build: {}",
                        err.kind()
                    ),
                )
                .await;
        }
    }
}

/// A unique temp path (a sibling of `target`) that a write arm clones, copies,
/// or renames into before atomically promoting it (see `promote_clone`). The
/// name is `.<basename-prefix>.partial-<pid>-<counter>`: it sits alongside
/// `target` so the promoting rename stays on one filesystem, begins with a dot
/// so it's visually distinct from real clone dirs, and can never collide with a
/// sibling commit-hash dir. The `pid` keeps it distinct across processes sharing
/// a working dir and the process-wide counter keeps concurrent operations on the
/// same commit apart. That uniqueness (rather than a fixed `.partial` name) is
/// what keeps this cross-process safe -- no build ever writes into, or reclaims,
/// another live build's temp dir.
///
/// The basename is cut so that the temp name is as long as the target name.
/// On Windows, libgit2 refuses to open a repo whose path is too long (#4689). A
/// longer temp name would reject clones that fit at `target`. A shorter one
/// would allow clones that can no longer be opened after the promoting rename.
/// The name keeps at least 8 characters of the basename, so it is longer than
/// the target name for an abbreviated commit hash.
fn partial_clone_path(target: &Path) -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let name = target
        .file_name()
        .map(|n| n.to_string_lossy())
        .unwrap_or_default();
    let suffix = format!(".partial-{pid}-{n}");
    let prefix_len = name.len().saturating_sub(1 + suffix.len()).max(8);
    target.with_file_name(format!(".{name:.prefix_len$}{suffix}"))
}

/// Atomically move a fully-prepared clone from `tmp` into `target`, so `target`
/// is only ever created by this single rename -- never written into in place.
///
/// This is the shared tail of every write arm (`NewClone`, `CopyAndFetch`,
/// `RenameAndFetch`). Because each arm does all of its fallible work (clone /
/// copy, fetch, checkout) in `tmp` first and only calls this once that work has
/// fully succeeded, a crash (SIGKILL / power loss) at any earlier point leaves a
/// half-written repo under the temp name, *never* at `target`. So any directory
/// that exists at `target` is, by construction, a complete checkout -- which is
/// what lets a later build's `clone_dir_ready` check (which trusts
/// `dir.exists()`) and the Reuse arm trust it, instead of wedging forever on an
/// un-resolvable HEAD (#2808) or silently reusing a broken checkout.
///
/// `tmp` must be a sibling of `target` (see `partial_clone_path`) so the rename
/// stays on one filesystem and is atomic. Callers must drop any open
/// `git2::Repository` on `tmp` before calling this (Windows refuses to rename a
/// directory with open handles).
///
/// On the concurrent-winner race -- another build already promoted a complete
/// clone to `target`, so the rename onto a populated dir fails -- the redundant
/// `tmp` is dropped and the existing `target` reused.
async fn promote_clone(
    logger: &mut impl BuildLogger,
    tmp: &Path,
    target: &Path,
) -> eyre::Result<PathBuf> {
    match tokio::fs::rename(tmp, target).await {
        Ok(()) => Ok(target.to_owned()),
        Err(_) if target.exists() => {
            cleanup_failed_clone(logger, tmp).await;
            Ok(target.to_owned())
        }
        Err(err) => {
            logger
                .log_message(LogLevel::Error, format!("{err:?}"))
                .await;
            cleanup_failed_clone(logger, tmp).await;
            bail!(
                "failed to move finished clone from {} into {}: {err}",
                tmp.display(),
                target.display()
            )
        }
    }
}

/// Whether `s` is a (possibly abbreviated) hex commit hash and therefore safe
/// to use as a single path component.
fn is_commit_hash_component(s: &str) -> bool {
    (4..=64).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_hexdigit())
}

/// True for a full-length hex commit id (40 chars for SHA-1, 64 for SHA-256).
/// Branch and tag names are shorter or non-hex, and I can't resolve those to a
/// commit without hitting the network, so those pins skip the HEAD check.
fn is_full_commit_hash(s: &str) -> bool {
    matches!(s.len(), 40 | 64) && s.bytes().all(|b| b.is_ascii_hexdigit())
}

/// Map one git-URL component (host or path segment) onto a single directory
/// name by replacing the characters Windows forbids in a path component with
/// `_`. The one that bites in practice is the `:` of a `file:///C:/...` drive
/// letter, which otherwise lands mid-path as an unnameable `C:` directory
/// (#2742). This is a no-op for normal `https://host/owner/repo` URLs, whose
/// components have no reserved characters; a collision here only means two
/// repos share a parent cache dir, and the commit hash still keeps their
/// clones apart. Not handled (they don't occur in real git URLs): reserved
/// device names like `CON`/`NUL` and trailing dot/space components.
fn sanitize_dir_component(component: &str) -> String {
    component
        .chars()
        .map(|c| {
            if c.is_control() || matches!(c, '<' | '>' | ':' | '"' | '|' | '?' | '*' | '\\' | '/') {
                '_'
            } else {
                c
            }
        })
        .collect()
}

fn clone_into(repo_addr: Url, clone_dir: &Path) -> eyre::Result<git2::Repository> {
    if let Some(parent) = clone_dir.parent() {
        std::fs::create_dir_all(parent)
            .context("failed to create parent directory for git clone")?;
    }

    let clone_dir = clone_dir.to_owned();

    let mut builder = git2::build::RepoBuilder::new();
    let mut fetch_options = git2::FetchOptions::new();
    fetch_options.download_tags(git2::AutotagOption::All);
    builder.fetch_options(fetch_options);
    builder
        .clone(repo_addr.as_str(), &clone_dir)
        .context("failed to clone repo")
}

/// Make sure an existing clone contains `commit_hash`, fetching from
/// `origin` if it does not.
///
/// The fetch must get what a fresh clone would (the remote's configured
/// refspecs, i.e. all of `refs/heads/*`), not only the default branch: the
/// commit being checked out may only be reachable from another branch (a
/// node with `branch: dev`, or a `rev:` on a feature branch), and a fetch of
/// the default branch alone would leave it missing.
async fn fetch_changes(
    repo_dir: &Path,
    commit_hash: &str,
) -> Result<git2::Repository, eyre::Error> {
    let repo_dir = repo_dir.to_owned();
    let commit_hash = commit_hash.to_owned();
    let fetch_changes = tokio::task::spawn_blocking(move || {
        let repository = git2::Repository::open(&repo_dir).context("failed to open git repo")?;

        let present = repository
            .revparse_single(&commit_hash)
            .and_then(|object| object.peel_to_commit())
            .is_ok();
        if !present {
            let mut remote = repository
                .find_remote("origin")
                .context("failed to find remote `origin` in repo")?;
            let mut fetch_options = FetchOptions::new();
            fetch_options.download_tags(git2::AutotagOption::All);
            // An empty refspec list makes libgit2 use the remote's configured
            // fetch refspecs.
            remote
                .fetch::<&str>(&[], Some(&mut fetch_options), None)
                .context("failed to fetch from git repo")?;
        }
        Result::<_, eyre::Error>::Ok(repository)
    });
    let repository = fetch_changes.await??;
    Ok(repository)
}

fn checkout_tree(repository: &git2::Repository, commit_hash: &str) -> eyre::Result<()> {
    // Reject arbitrary rev-spec expressions; only allow hex commit hashes and branch/tag names.
    // This must stay a denylist of every rev-spec operator `revparse_ext` understands, not just
    // the ones above: `~`/`@` enable ancestor/reflog/upstream navigation (e.g. `HEAD~3`,
    // `main@{upstream}`) just as much as `..`, `:`, and `^` do. We reject `@`/`{`/`}` wholesale
    // rather than only the `@{…}` sequence; that also turns away the rare valid ref name that
    // embeds one of these characters, but a hard error is the safe failure mode for this guard.
    if commit_hash.contains("..")
        || commit_hash.contains(':')
        || commit_hash.contains('^')
        || commit_hash.contains('~')
        || commit_hash.contains('@')
        || commit_hash.contains('{')
        || commit_hash.contains('}')
    {
        eyre::bail!(
            "invalid commit reference '{commit_hash}': rev-spec expressions are not allowed"
        );
    }
    let (object, reference) = repository
        .revparse_ext(commit_hash)
        .context("failed to parse ref")?;
    repository
        .checkout_tree(&object, None)
        .context("failed to checkout ref")?;
    match reference {
        Some(reference) => repository
            .set_head(reference.name().context("failed to get reference_name")?)
            .context("failed to set head")?,
        None => repository
            .set_head_detached(object.id())
            .context("failed to set detached head")?,
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_message::common::LogLevelOrStdout;

    // A logger that throws everything away. I don't care what gets logged in
    // these tests, only what happens to the files on disk.
    struct TestLogger;
    impl BuildLogger for TestLogger {
        type Clone = TestLogger;
        async fn log_message(
            &mut self,
            _level: impl Into<LogLevelOrStdout> + Send,
            _message: impl Into<String> + Send,
        ) {
        }
        async fn try_clone(&self) -> eyre::Result<Self::Clone> {
            Ok(TestLogger)
        }
    }

    // Spin up a real local git repo with a single commit and hand back the
    // commit id. There's deliberately no `origin` remote, so any fetch against
    // it fails right away and I can exercise the failure path without a network.
    fn init_repo_with_commit(path: &Path) -> String {
        let repo = git2::Repository::init(path).unwrap();
        std::fs::write(path.join("file.txt"), b"A").unwrap();
        let mut index = repo.index().unwrap();
        index.add_path(Path::new("file.txt")).unwrap();
        index.write().unwrap();
        let tree_id = index.write_tree().unwrap();
        let tree = repo.find_tree(tree_id).unwrap();
        let sig = git2::Signature::now("t", "t@t").unwrap();
        repo.commit(Some("HEAD"), &sig, &sig, "A", &tree, &[])
            .unwrap()
            .to_string()
    }

    // A `file://` URL for a local absolute path. `format!("file://{}", p.display())`
    // is not portable: on Windows it yields `file://C:\...`, which puts the drive
    // letter in the authority and leaves the backslashes as non-separators, so
    // libgit2 refuses to resolve it (#3137). `Url::from_file_path` emits the
    // well-formed `file:///C:/...` on every platform.
    fn file_url(path: &Path) -> Url {
        Url::from_file_path(path).expect("test repo path must be absolute")
    }

    #[test]
    fn clone_dir_path_rejects_a_commit_hash_that_is_not_hex() {
        let url = Url::parse("https://github.com/dora-rs/dora").unwrap();
        for bad in [
            "../../../../home/user/project",
            "..",
            "a/b",
            "abc\\def",
            "",
            "abc",
            "main",
            &"a".repeat(65),
        ] {
            let err = GitManager::clone_dir_path(Path::new("base"), &url, &bad.to_string())
                .expect_err(&format!("`{bad}` must be rejected"));
            assert!(
                err.to_string().contains("invalid git commit hash"),
                "unexpected error for `{bad}`: {err}"
            );
        }
        for good in [
            "abcd",
            "0123456789abcdefABCDEF",
            &"f".repeat(40),
            &"0".repeat(64),
        ] {
            let dir =
                GitManager::clone_dir_path(Path::new("base"), &url, &good.to_string()).unwrap();
            assert!(dir.starts_with("base"));
            assert!(dir.ends_with(good));
        }
    }

    #[test]
    fn clone_dir_path_keeps_a_file_url_drive_letter_out_of_the_on_disk_path() {
        // A `file://` URL to a Windows-style absolute path parses with the
        // drive letter as its first path segment (`C:`). Colon is illegal in a
        // Windows path component, so if it survives into the cache path the
        // clone destination can't be created on Windows -- exactly the failure
        // `reuse_still_verifies_a_dir_left_by_a_different_finished_session` hit
        // on the nightly Windows runner (#2742). The check is
        // platform-independent: `clone_dir_path` must never emit a component
        // carrying a colon, whatever OS builds it.
        let url = Url::parse("file:///C:/Users/runner/repo").unwrap();
        let dir = GitManager::clone_dir_path(Path::new("base"), &url, &"a".repeat(40)).unwrap();
        for component in dir.components() {
            let name = component.as_os_str().to_string_lossy();
            assert!(
                !name.contains(':'),
                "component `{name}` keeps a colon Windows rejects, in {}",
                dir.display()
            );
        }
    }

    #[tokio::test]
    async fn rename_and_fetch_removes_dir_when_fetch_fails() {
        let base = tempfile::tempdir().unwrap();
        let from = base.path().join("from");
        let target = base.path().join("target");
        init_repo_with_commit(&from);

        let folder = GitFolder {
            reuse: ReuseOptions::RenameAndFetch {
                from,
                target_dir: target.clone(),
                // 40 hex chars, but we never get that far: the fetch blows up first.
                commit_hash: "deadbeef".repeat(5),
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            !target.exists(),
            "a failed rename+fetch must not leave the dir behind"
        );
    }

    #[tokio::test]
    async fn copy_and_fetch_removes_dir_when_fetch_fails() {
        let base = tempfile::tempdir().unwrap();
        let from = base.path().join("from");
        let target = base.path().join("target");
        init_repo_with_commit(&from);

        let folder = GitFolder {
            reuse: ReuseOptions::CopyAndFetch {
                from,
                target_dir: target.clone(),
                commit_hash: "deadbeef".repeat(5),
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            !target.exists(),
            "a failed copy+fetch must not leave the dir behind"
        );
    }

    #[tokio::test]
    async fn reuse_bails_and_removes_dir_on_head_mismatch() {
        let base = tempfile::tempdir().unwrap();
        let dir = base.path().join("clone");
        init_repo_with_commit(&dir); // HEAD sits at commit A

        let folder = GitFolder {
            reuse: ReuseOptions::Reuse {
                dir: dir.clone(),
                // Well-formed full hash that is definitely not commit A.
                verify_commit: Some("0".repeat(40)),
                wait_for: None,
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            !dir.exists(),
            "a clone on the wrong commit must be removed so the next build re-clones"
        );
    }

    #[tokio::test]
    async fn reuse_ok_when_head_matches() {
        let base = tempfile::tempdir().unwrap();
        let dir = base.path().join("clone");
        let oid = init_repo_with_commit(&dir);

        let folder = GitFolder {
            reuse: ReuseOptions::Reuse {
                dir: dir.clone(),
                verify_commit: Some(oid),
                wait_for: None,
            },
            _claim: None,
        };
        assert_eq!(folder.prepare(&mut TestLogger).await.unwrap(), dir);
        assert!(dir.exists());
    }

    #[tokio::test]
    async fn reuse_leaves_the_dir_alone_when_head_wont_resolve() {
        // My in-progress set only covers one GitManager, and the CLI builds
        // with its own, so it can't see a clone another process is writing.
        // That clone isn't a valid repo yet, so HEAD won't resolve, and if I
        // treat that as a wrong commit I delete a live build's work all over
        // again (#2711). Only a HEAD that resolves to a different commit is
        // safe to delete.
        let base = tempfile::tempdir().unwrap();
        let dir = base.path().join("clone");
        // Exists but isn't a repo, so Repository::open fails the same way it
        // would against a half-written clone.
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("partial.txt"), b"mid-clone").unwrap();

        let folder = GitFolder {
            reuse: ReuseOptions::Reuse {
                dir: dir.clone(),
                verify_commit: Some("0".repeat(40)),
                wait_for: None,
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            dir.exists(),
            "an unresolvable HEAD must not delete the dir, another build may be writing it"
        );
    }

    #[tokio::test]
    async fn reuse_skips_verification_for_branch_ref() {
        let base = tempfile::tempdir().unwrap();
        let dir = base.path().join("clone");
        init_repo_with_commit(&dir);

        // "main" isn't a full hash, so I skip the HEAD check and just reuse.
        let folder = GitFolder {
            reuse: ReuseOptions::Reuse {
                dir: dir.clone(),
                verify_commit: Some("main".into()),
                wait_for: None,
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_ok());
    }

    #[tokio::test]
    async fn reuse_does_not_verify_a_dir_a_concurrent_session_is_cloning_into() {
        // Regression test for #2711. The daemon shares one GitManager across
        // concurrently-spawned build sessions (binaries/daemon/src/lib.rs:290,
        // :1562). The old guard only skipped verification for a dir *this
        // session's own* planned_clone_dirs contains, so it couldn't see a
        // different, concurrently-running session's in-flight NewClone. Two
        // sessions building the same repo@commit at the same time would let
        // the second session's HEAD check run against a directory the first
        // is still writing, fail to resolve HEAD, and delete it out from
        // under the first session's clone.
        let repo_dir = tempfile::tempdir().unwrap();
        let repo_path = repo_dir.path().join("repo");
        let commit = init_repo_with_commit(&repo_path);
        let repo_url = file_url(&repo_path);
        let repo_url_str = repo_url.to_string();
        let target_dir = tempfile::tempdir().unwrap();

        let mut manager = GitManager::default();

        // Session A picks NewClone for repo@commit; its GitFolder claims the
        // dir as in-progress even though it hasn't cloned into it yet.
        let session_a = SessionId::generate();
        let folder_a = manager
            .choose_clone_dir(
                session_a,
                repo_url_str.clone(),
                commit.clone(),
                None,
                target_dir.path(),
            )
            .unwrap();
        assert!(matches!(folder_a.reuse, ReuseOptions::NewClone { .. }));

        // The directory now exists on disk mid-clone (libgit2 creates it
        // before it's a valid, HEAD-resolvable repo). Session B must see
        // this as owned by an in-flight build, not as a finished clone to
        // verify.
        let clone_dir = GitManager::clone_dir_path(target_dir.path(), &repo_url, &commit).unwrap();
        std::fs::create_dir_all(&clone_dir).unwrap();

        let session_b = SessionId::generate();
        let folder_b = manager
            .choose_clone_dir(session_b, repo_url_str, commit, None, target_dir.path())
            .unwrap();
        assert!(
            matches!(
                &folder_b.reuse,
                ReuseOptions::Reuse {
                    verify_commit: None,
                    ..
                }
            ),
            "a dir a concurrent session is still cloning into must be reused without verification"
        );

        // folder_a is still alive, holding its in-progress claim. Dropping it
        // now releases the claim, same as when its real clone finishes.
        drop(folder_a);
    }

    /// `dora build --parallel` runs every node's `prepare` at once. A node
    /// that reuses the clone a sibling node of the same build is creating must
    /// wait for that clone, not hand back a directory that doesn't exist yet.
    #[tokio::test]
    async fn parallel_reuse_waits_for_the_sibling_clone() {
        let repo_dir = tempfile::tempdir().unwrap();
        let repo_path = repo_dir.path().join("repo");
        let commit = init_repo_with_commit(&repo_path);
        let repo_url = file_url(&repo_path).to_string();
        let target_dir = tempfile::tempdir().unwrap();

        let mut manager = GitManager::default();
        let session = SessionId::generate();
        let mut choose = || {
            manager
                .choose_clone_dir(
                    session,
                    repo_url.clone(),
                    commit.clone(),
                    None,
                    target_dir.path(),
                )
                .unwrap()
        };
        let writer = choose();
        let reuser = choose();
        assert!(matches!(writer.reuse, ReuseOptions::NewClone { .. }));
        assert!(matches!(reuser.reuse, ReuseOptions::Reuse { .. }));

        let (mut writer_logger, mut reuser_logger) = (TestLogger, TestLogger);
        let (written, reused) = tokio::join!(writer.prepare(&mut writer_logger), async {
            let dir = reuser.prepare(&mut reuser_logger).await.unwrap();
            assert!(
                dir.join("file.txt").exists(),
                "reuse returned before the sibling clone was in place"
            );
            dir
        });
        assert_eq!(written.unwrap(), reused);
    }

    #[tokio::test]
    async fn parallel_reuse_fails_when_the_sibling_clone_fails() {
        // No such repository, so the writer's clone fails.
        let missing = tempfile::tempdir().unwrap();
        let repo_url = file_url(&missing.path().join("missing")).to_string();
        let commit = "0123456789abcdef0123456789abcdef01234567".to_string();
        let target_dir = tempfile::tempdir().unwrap();

        let mut manager = GitManager::default();
        let session = SessionId::generate();
        let mut choose = || {
            manager
                .choose_clone_dir(
                    session,
                    repo_url.clone(),
                    commit.clone(),
                    None,
                    target_dir.path(),
                )
                .unwrap()
        };
        let writer = choose();
        let reuser = choose();

        let (mut writer_logger, mut reuser_logger) = (TestLogger, TestLogger);
        let (written, reused) = tokio::join!(
            writer.prepare(&mut writer_logger),
            reuser.prepare(&mut reuser_logger)
        );
        assert!(written.is_err());
        let err = format!("{:?}", reused.unwrap_err());
        assert!(err.contains("failed"), "{err}");
    }

    #[tokio::test]
    async fn a_dir_stays_protected_while_any_overlapping_claim_is_alive() {
        // Two sessions can both pick a writing arm for the same dir: the
        // daemon's choose phase is synchronous in the event loop while the
        // prepare tasks are spawned, so B's choose can run before A's clone
        // has created the dir on disk. With plain set membership the two
        // claims collapse into one entry, and whichever drops first strips
        // the protection while the other is still writing. The claims have
        // to count.
        let repo_dir = tempfile::tempdir().unwrap();
        let repo_path = repo_dir.path().join("repo");
        let commit = init_repo_with_commit(&repo_path);
        let repo_url = file_url(&repo_path);
        let repo_url_str = repo_url.to_string();
        let target_dir = tempfile::tempdir().unwrap();

        let mut manager = GitManager::default();

        // A and B both choose before the dir exists, so both get NewClone
        // and both claim it.
        let folder_a = manager
            .choose_clone_dir(
                SessionId::generate(),
                repo_url_str.clone(),
                commit.clone(),
                None,
                target_dir.path(),
            )
            .unwrap();
        let folder_b = manager
            .choose_clone_dir(
                SessionId::generate(),
                repo_url_str.clone(),
                commit.clone(),
                None,
                target_dir.path(),
            )
            .unwrap();
        assert!(matches!(folder_a.reuse, ReuseOptions::NewClone { .. }));
        assert!(matches!(folder_b.reuse, ReuseOptions::NewClone { .. }));

        // The dir shows up on disk, then A finishes and drops its claim.
        // B is still writing, so a third session must not get a commit to
        // verify.
        let clone_dir = GitManager::clone_dir_path(target_dir.path(), &repo_url, &commit).unwrap();
        std::fs::create_dir_all(&clone_dir).unwrap();
        drop(folder_a);

        let folder_c = manager
            .choose_clone_dir(
                SessionId::generate(),
                repo_url_str.clone(),
                commit.clone(),
                None,
                target_dir.path(),
            )
            .unwrap();
        assert!(
            matches!(
                &folder_c.reuse,
                ReuseOptions::Reuse {
                    verify_commit: None,
                    ..
                }
            ),
            "dropping one of two overlapping claims must not expose the dir to verification"
        );

        // Once B drops too, the next session verifies again as normal.
        drop(folder_b);
        drop(folder_c);
        let folder_d = manager
            .choose_clone_dir(
                SessionId::generate(),
                repo_url_str,
                commit,
                None,
                target_dir.path(),
            )
            .unwrap();
        assert!(
            matches!(
                &folder_d.reuse,
                ReuseOptions::Reuse {
                    verify_commit: Some(_),
                    ..
                }
            ),
            "once every claim is gone the dir must be verified again"
        );
    }

    #[tokio::test]
    async fn reuse_still_verifies_a_dir_left_by_a_different_finished_session() {
        // Regression test for #2711. `prepared_builds` entries are keyed by
        // SessionId and only ever get cleared at the top of *that same
        // session's* next build (see `clear_planned_builds`). A one-shot
        // session -- the normal case, one SessionId per `dora start` -- never
        // calls `build_dataflow` again, so its `planned_clone_dirs` entry
        // sits in `GitManager` forever. A verify_commit gate keyed on "did
        // any session ever plan this dir" would then permanently skip the
        // HEAD check for that dir the moment a second session touches it,
        // silently reusing a stale wrong-commit clone -- exactly what #2482
        // was written to stop. The gate has to track dirs that are actually
        // being written *right now*, not dirs some session once planned.
        let repo_dir = tempfile::tempdir().unwrap();
        let repo_path = repo_dir.path().join("repo");
        let old_commit = init_repo_with_commit(&repo_path);
        let repo_url = file_url(&repo_path).to_string();

        let target_dir = tempfile::tempdir().unwrap();
        let mut manager = GitManager::default();

        // Session A clones the repo and finishes. Nobody ever calls
        // clear_planned_builds(session_a) again, matching a real one-shot
        // daemon session.
        let session_a = SessionId::generate();
        let folder_a = manager
            .choose_clone_dir(
                session_a,
                repo_url.clone(),
                old_commit.clone(),
                None,
                target_dir.path(),
            )
            .unwrap();
        let clone_dir = folder_a.prepare(&mut TestLogger).await.unwrap();

        // The clone on disk drifts to a different commit -- a stale leftover,
        // exactly the case the #2482 HEAD check exists to catch. Scope every
        // git2 handle to this block so they're all dropped before prepare()
        // tries to delete the dir: on Windows an open repo handle keeps a lock
        // on the .git files and blocks remove_dir_all, leaving the stale clone
        // behind and failing the assertion below.
        std::fs::write(clone_dir.join("file.txt"), b"B").unwrap();
        {
            let repo = git2::Repository::open(&clone_dir).unwrap();
            let parent = repo.head().unwrap().peel_to_commit().unwrap();
            let mut index = repo.index().unwrap();
            index.add_path(Path::new("file.txt")).unwrap();
            index.write().unwrap();
            let tree_id = index.write_tree().unwrap();
            let tree = repo.find_tree(tree_id).unwrap();
            let sig = git2::Signature::now("t", "t@t").unwrap();
            repo.commit(Some("HEAD"), &sig, &sig, "B", &tree, &[&parent])
                .unwrap();
        }

        // Session B (a fresh SessionId -- a second, unrelated `dora start`)
        // asks for the same old commit and is handed the same dir. Session
        // A's planned entry is still sitting in `prepared_builds`, but
        // nothing is actively cloning into this dir right now, so
        // verification must still run and catch the mismatch.
        let session_b = SessionId::generate();
        let folder_b = manager
            .choose_clone_dir(session_b, repo_url, old_commit, None, target_dir.path())
            .unwrap();
        assert!(
            matches!(
                &folder_b.reuse,
                ReuseOptions::Reuse {
                    verify_commit: Some(_),
                    ..
                }
            ),
            "a dir left by a different, finished session must still be verified, not silently reused"
        );
        assert!(folder_b.prepare(&mut TestLogger).await.is_err());
        assert!(
            !clone_dir.exists(),
            "the stale wrong-commit clone must be removed"
        );
    }

    #[tokio::test]
    async fn reuse_without_verify_leaves_a_sibling_clone_alone() {
        // verify_commit = None models the case where a sibling node in this same
        // build owns the dir and might still be cloning into it. Even though HEAD
        // sits at commit A and not whatever the pin is, I must not read or delete
        // it — deleting a clone another thread is writing is exactly the race the
        // dir.exists() guard alone didn't cover.
        let base = tempfile::tempdir().unwrap();
        let dir = base.path().join("clone");
        init_repo_with_commit(&dir);

        let folder = GitFolder {
            reuse: ReuseOptions::Reuse {
                dir: dir.clone(),
                verify_commit: None,
                wait_for: None,
            },
            _claim: None,
        };
        assert_eq!(folder.prepare(&mut TestLogger).await.unwrap(), dir);
        assert!(dir.exists(), "a sibling-owned clone must never be deleted");
    }

    /// Repo with two commits, so `HEAD~1` / `HEAD^` resolve to a real (but
    /// forbidden) ancestor commit.
    fn repo_with_two_commits() -> (tempfile::TempDir, git2::Repository) {
        let dir = tempfile::tempdir().unwrap();
        let repository = git2::Repository::init(dir.path()).unwrap();
        let signature = git2::Signature::now("test", "test@dora.rs").unwrap();
        {
            let tree_id = repository.index().unwrap().write_tree().unwrap();
            let tree = repository.find_tree(tree_id).unwrap();
            let first = repository
                .commit(Some("HEAD"), &signature, &signature, "first", &tree, &[])
                .unwrap();
            let first_commit = repository.find_commit(first).unwrap();
            repository
                .commit(
                    Some("HEAD"),
                    &signature,
                    &signature,
                    "second",
                    &tree,
                    &[&first_commit],
                )
                .unwrap();
        }
        (dir, repository)
    }

    #[test]
    fn rejects_rev_spec_navigation_operators() {
        let (_dir, repository) = repo_with_two_commits();

        // These are genuine, resolvable rev-specs, not typos: without the guard
        // `revparse_ext` would happily walk them to the first commit. The guard
        // must reject them anyway.
        for resolvable in ["HEAD~1", "HEAD^"] {
            assert!(
                repository.revparse_ext(resolvable).is_ok(),
                "test setup: `{resolvable}` should resolve in a two-commit repo"
            );
        }

        for commit_hash in [
            "HEAD~1",
            "main~1",
            "HEAD@{1}",
            "main@{upstream}",
            "@",
            "HEAD^",
            "main..HEAD",
            "HEAD:foo",
        ] {
            let err = checkout_tree(&repository, commit_hash).unwrap_err();
            assert!(
                format!("{err:#}").contains("rev-spec expressions are not allowed"),
                "expected `{commit_hash}` to be rejected as a rev-spec, got: {err:#}"
            );
        }
    }

    #[test]
    fn accepts_branch_name_and_commit_hash() {
        let (_dir, repository) = repo_with_two_commits();
        let head = repository.head().unwrap();
        let branch_name = head.shorthand().unwrap().to_string();
        let head_commit = head.peel_to_commit().unwrap().id();
        checkout_tree(&repository, &branch_name).unwrap();
        checkout_tree(&repository, &head_commit.to_string()).unwrap();
    }

    fn is_partial_name(name: &str) -> bool {
        name.starts_with('.') && name.contains(".partial-")
    }

    // Whether a clone into `target` left a temp dir next to it.
    fn has_partial_leftover(target: &Path) -> bool {
        std::fs::read_dir(target.parent().unwrap())
            .unwrap()
            .filter_map(Result::ok)
            .any(|e| is_partial_name(&e.file_name().to_string_lossy()))
    }

    // Clone `origin` into `dest` so `dest` carries an `origin` remote that
    // `fetch_changes` can pull from — the shape the Copy/Rename arms expect.
    fn clone_from_origin(origin: &Path, dest: &Path) {
        git2::Repository::clone(file_url(origin).as_str(), dest).unwrap();
    }

    fn head_commit(dir: &Path) -> String {
        git2::Repository::open(dir)
            .unwrap()
            .head()
            .unwrap()
            .peel_to_commit()
            .unwrap()
            .id()
            .to_string()
    }

    // A partial-clone temp path is a sibling of the target (not the target
    // itself), is recognizable by its name, and every call is unique -- so it
    // is never picked up by `clone_dir_ready`/Reuse and never collides with a
    // concurrent clone of the same commit.
    #[test]
    fn partial_clone_path_is_a_unique_sibling() {
        let target = Path::new("/base/localhost/org/repo").join("a".repeat(40));
        let p1 = partial_clone_path(&target);
        let p2 = partial_clone_path(&target);

        assert_ne!(p1, target);
        assert_ne!(p1, p2, "each call must produce a distinct temp path");
        assert_eq!(p1.parent(), target.parent(), "temp must be a sibling");
        let name = p1.file_name().unwrap().to_string_lossy();
        assert!(is_partial_name(&name), "{name}");
    }

    // See `partial_clone_path` for why the lengths must match (#4689).
    #[test]
    fn partial_clone_path_is_as_long_as_the_target() {
        for hash_len in [40, 64] {
            let target = Path::new("/base/localhost/org/repo").join("a".repeat(hash_len));
            let tmp = partial_clone_path(&target);
            assert_eq!(tmp.as_os_str().len(), target.as_os_str().len(), "{tmp:?}");
        }
    }

    // An abbreviated commit hash is too short to hold the unique suffix. The
    // name must still contain the suffix and tell different commits apart.
    #[test]
    fn partial_clone_path_stays_unique_for_a_short_commit_hash() {
        let target = Path::new("/base/localhost/org/repo/abcd");
        let p1 = partial_clone_path(target);
        let p2 = partial_clone_path(target);
        assert_ne!(p1, p2);
        let name = p1.file_name().unwrap().to_string_lossy();
        assert!(name.starts_with(".abcd.partial-"), "{name}");
    }

    // `promote_clone` moves the temp dir onto an absent target with a single
    // rename. This is the atomic step that guarantees `target` is never written
    // in place, so a crash before it leaves only a temp dir.
    #[tokio::test]
    async fn promote_clone_moves_temp_into_absent_target() {
        let base = tempfile::tempdir().unwrap();
        let target = base.path().join("clone");
        let tmp = partial_clone_path(&target);
        std::fs::create_dir_all(&tmp).unwrap();
        std::fs::write(tmp.join("f"), b"data").unwrap();

        let out = promote_clone(&mut TestLogger, &tmp, &target).await.unwrap();
        assert_eq!(out, target);
        assert!(!tmp.exists(), "temp must be consumed by the rename");
        assert_eq!(std::fs::read(target.join("f")).unwrap(), b"data");
    }

    // On the concurrent-winner race — another build already promoted a complete
    // clone to `target` — `promote_clone` must drop our redundant temp and reuse
    // the winner's clone untouched, rather than clobbering it or erroring.
    #[tokio::test]
    async fn promote_clone_reuses_winner_and_drops_temp_on_race() {
        let base = tempfile::tempdir().unwrap();
        let target = base.path().join("clone");
        let tmp = partial_clone_path(&target);
        std::fs::create_dir_all(&tmp).unwrap();
        std::fs::write(tmp.join("mine"), b"mine").unwrap();
        // The winner's finished (non-empty) clone already sits at target.
        std::fs::create_dir_all(&target).unwrap();
        std::fs::write(target.join("winner"), b"winner").unwrap();

        let out = promote_clone(&mut TestLogger, &tmp, &target).await.unwrap();
        assert_eq!(out, target);
        assert!(!tmp.exists(), "our redundant temp must be dropped");
        assert!(
            target.join("winner").exists() && !target.join("mine").exists(),
            "the winner's clone must be reused untouched"
        );
    }

    // A `NewClone` must land at `target_dir` atomically and leave no temp dir
    // behind on success -- the property that stops a crashed build's half-clone
    // from ever sitting at `target_dir` and wedging future reuse (#2808).
    #[tokio::test]
    async fn new_clone_promotes_temp_into_target_and_cleans_up() {
        let repo_dir = tempfile::tempdir().unwrap();
        let repo_path = repo_dir.path().join("repo");
        let commit = init_repo_with_commit(&repo_path);
        let repo_url = file_url(&repo_path);

        let base = tempfile::tempdir().unwrap();
        let target = base.path().join("localhost").join(&commit);

        let folder = GitFolder {
            reuse: ReuseOptions::NewClone {
                target_dir: target.clone(),
                repo_url,
                commit_hash: commit.clone(),
            },
            _claim: None,
        };
        let out = folder.prepare(&mut TestLogger).await.unwrap();
        assert_eq!(out, target);
        assert_eq!(head_commit(&target), commit);
        assert!(
            !has_partial_leftover(&target),
            "temp dir must be gone after promotion"
        );
    }

    // A `NewClone` whose clone fails must leave *nothing* at `target_dir` (and
    // no temp sibling), so a later build never mistakes a failed attempt for a
    // reusable clone (#2808).
    #[tokio::test]
    async fn new_clone_failure_leaves_no_target_dir() {
        let base = tempfile::tempdir().unwrap();
        let target = base.path().join("localhost").join("a".repeat(40));
        std::fs::create_dir_all(target.parent().unwrap()).unwrap();
        // A file:// URL to a path that isn't a git repo -> clone fails.
        let missing = base.path().join("does-not-exist");
        let repo_url = file_url(&missing);

        let folder = GitFolder {
            reuse: ReuseOptions::NewClone {
                target_dir: target.clone(),
                repo_url,
                commit_hash: "a".repeat(40),
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            !target.exists(),
            "a failed clone must never leave a dir at the target path"
        );
        assert!(!has_partial_leftover(&target), "temp must be cleaned up");
    }

    // A `CopyAndFetch` must copy + fetch + checkout in a temp sibling and
    // promote it into `target_dir` only on full success — never write `.git`
    // into `target_dir` in place (#2808).
    #[tokio::test]
    async fn copy_and_fetch_promotes_into_target() {
        let base = tempfile::tempdir().unwrap();
        let origin = base.path().join("origin");
        let commit = init_repo_with_commit(&origin);
        // `from` is a prior clone (with an `origin` remote) to be copied.
        let from = base.path().join("localhost").join("prev");
        clone_from_origin(&origin, &from);

        let target = base.path().join("localhost").join(&commit);
        let folder = GitFolder {
            reuse: ReuseOptions::CopyAndFetch {
                from: from.clone(),
                target_dir: target.clone(),
                commit_hash: commit.clone(),
            },
            _claim: None,
        };
        let out = folder.prepare(&mut TestLogger).await.unwrap();
        assert_eq!(out, target);
        assert_eq!(head_commit(&target), commit);
        assert!(from.exists(), "the source clone must be left in place");
        assert!(!has_partial_leftover(&target), "temp must be gone");
    }

    // A `CopyAndFetch` whose fetch fails (no reachable `origin`) must leave
    // nothing at `target_dir` and no temp sibling behind.
    #[tokio::test]
    async fn copy_and_fetch_failure_leaves_no_target_dir() {
        let base = tempfile::tempdir().unwrap();
        // `from` has a commit but no `origin` remote, so the fetch fails.
        let from = base.path().join("localhost").join("prev");
        init_repo_with_commit(&from);

        let target = base.path().join("localhost").join("a".repeat(40));
        let folder = GitFolder {
            reuse: ReuseOptions::CopyAndFetch {
                from,
                target_dir: target.clone(),
                commit_hash: "deadbeef".repeat(5),
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(!target.exists(), "a failed copy+fetch must leave no target");
        assert!(!has_partial_leftover(&target), "temp must be cleaned up");
    }

    // A `RenameAndFetch` must rename the old clone into a temp sibling, fetch +
    // checkout there, and promote into `target_dir` only on success.
    #[tokio::test]
    async fn rename_and_fetch_promotes_into_target() {
        let base = tempfile::tempdir().unwrap();
        let origin = base.path().join("origin");
        let commit = init_repo_with_commit(&origin);
        let from = base.path().join("localhost").join("prev");
        clone_from_origin(&origin, &from);

        let target = base.path().join("localhost").join(&commit);
        let folder = GitFolder {
            reuse: ReuseOptions::RenameAndFetch {
                from: from.clone(),
                target_dir: target.clone(),
                commit_hash: commit.clone(),
            },
            _claim: None,
        };
        let out = folder.prepare(&mut TestLogger).await.unwrap();
        assert_eq!(out, target);
        assert_eq!(head_commit(&target), commit);
        assert!(!from.exists(), "the source clone is consumed by the rename");
        assert!(!has_partial_leftover(&target), "temp must be gone");
    }

    // Add a commit on top of `branch` in `repo` (creating the branch from HEAD
    // if needed) without moving HEAD, and return its hash.
    fn commit_on_branch(repo_path: &Path, branch: &str, content: &[u8]) -> String {
        let repo = git2::Repository::open(repo_path).unwrap();
        let parent = match repo.find_branch(branch, git2::BranchType::Local) {
            Ok(b) => b.get().peel_to_commit().unwrap(),
            Err(_) => repo.head().unwrap().peel_to_commit().unwrap(),
        };
        let blob = repo.blob(content).unwrap();
        let mut builder = repo.treebuilder(Some(&parent.tree().unwrap())).unwrap();
        builder.insert("file.txt", blob, 0o100644).unwrap();
        let tree = repo.find_tree(builder.write().unwrap()).unwrap();
        let sig = git2::Signature::now("t", "t@t").unwrap();
        repo.commit(
            Some(&format!("refs/heads/{branch}")),
            &sig,
            &sig,
            "on branch",
            &tree,
            &[&parent],
        )
        .unwrap()
        .to_string()
    }

    // Updating a clone of a node pinned to a non-default branch must fetch
    // that branch too: a fresh clone gets every branch, and the reuse arms
    // must see the same commits. They used to fetch only the remote's
    // default branch, so the checkout failed and (for `RenameAndFetch`) the
    // previous clone was deleted.
    #[tokio::test]
    async fn fetch_reuse_reaches_commits_on_non_default_branches() {
        for rename in [false, true] {
            let base = tempfile::tempdir().unwrap();
            let origin = base.path().join("origin");
            init_repo_with_commit(&origin);
            commit_on_branch(&origin, "dev", b"dev 1");
            let from = base.path().join("localhost").join("prev");
            clone_from_origin(&origin, &from);
            // A new commit lands on `dev` after the first build.
            let commit = commit_on_branch(&origin, "dev", b"dev 2");

            let target = base.path().join("localhost").join(&commit);
            let reuse = if rename {
                ReuseOptions::RenameAndFetch {
                    from,
                    target_dir: target.clone(),
                    commit_hash: commit.clone(),
                }
            } else {
                ReuseOptions::CopyAndFetch {
                    from,
                    target_dir: target.clone(),
                    commit_hash: commit.clone(),
                }
            };
            let folder = GitFolder {
                reuse,
                _claim: None,
            };
            let out = folder.prepare(&mut TestLogger).await.unwrap();
            assert_eq!(out, target);
            assert_eq!(head_commit(&target), commit, "rename = {rename}");
        }
    }

    // A `RenameAndFetch` whose fetch fails must leave nothing at `target_dir`
    // and no temp sibling behind (regression for the pre-fix in-place rename).
    #[tokio::test]
    async fn rename_and_fetch_failure_leaves_no_target_dir() {
        let base = tempfile::tempdir().unwrap();
        let from = base.path().join("localhost").join("prev");
        init_repo_with_commit(&from); // no `origin` remote -> fetch fails

        let target = base.path().join("localhost").join("a".repeat(40));
        let folder = GitFolder {
            reuse: ReuseOptions::RenameAndFetch {
                from,
                target_dir: target.clone(),
                commit_hash: "deadbeef".repeat(5),
            },
            _claim: None,
        };
        assert!(folder.prepare(&mut TestLogger).await.is_err());
        assert!(
            !target.exists(),
            "a failed rename+fetch must leave no target"
        );
        assert!(!has_partial_leftover(&target), "temp must be cleaned up");
    }

    // Two nodes built from the same previous clone that now move to different
    // commits must not both rename it: the second rename finds the source gone
    // (#4000).
    #[tokio::test]
    async fn two_nodes_do_not_both_rename_the_same_prev_clone() {
        use dora_message::common::GitSource;

        let base = tempfile::tempdir().unwrap();
        // The clone path contains the temp dir twice, so keep the names short to
        // stay below libgit2's path limit on Windows (#4689).
        let origin = base.path().join("o");
        let prev_commit = init_repo_with_commit(&origin);
        let commit_a = commit_on_branch(&origin, "a", b"a");
        let commit_b = commit_on_branch(&origin, "b", b"b");
        let repo = file_url(&origin).to_string();
        let target = base.path().join("git");

        let mut manager = GitManager::default();
        let session = SessionId::generate();
        manager
            .choose_clone_dir(session, repo.clone(), prev_commit.clone(), None, &target)
            .unwrap()
            .prepare(&mut TestLogger)
            .await
            .unwrap();
        manager.clear_planned_builds(session);

        let prev = || {
            Some(PrevGitSource {
                git_source: GitSource {
                    repo: repo.clone(),
                    commit_hash: prev_commit.clone(),
                    subdir: None,
                    hub: None,
                },
                still_needed_for_this_build: false,
            })
        };
        let folder_a = manager
            .choose_clone_dir(session, repo.clone(), commit_a.clone(), prev(), &target)
            .unwrap();
        let folder_b = manager
            .choose_clone_dir(session, repo.clone(), commit_b.clone(), prev(), &target)
            .unwrap();
        let dir_a = folder_a.prepare(&mut TestLogger).await.unwrap();
        let dir_b = folder_b.prepare(&mut TestLogger).await.unwrap();
        assert_eq!(head_commit(&dir_a), commit_a);
        assert_eq!(head_commit(&dir_b), commit_b);
    }
}
