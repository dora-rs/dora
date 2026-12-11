use crate::{
    CoreNodeKindExt, DoraEvent, Event, OutputId, ProcessOperation, RunningNode,
    log::{self, NodeLogger},
};
use aligned_vec::{AVec, ConstAlign};
use crossbeam::queue::ArrayQueue;
use dora_arrow_convert::IntoArrow;
use dora_core::{
    config::DataId,
    descriptor::{ResolvedNode, ResolvedNodeExt},
    uhlc::HLC,
};
use dora_message::{
    DataflowId,
    common::{LogLevel, LogMessage, LogMessageHelper},
    daemon_to_coordinator::{DataMessage, NodeExitStatus, Timestamped},
    daemon_to_node::NodeConfig,
    descriptor::RestartPolicy,
    id::NodeId,
};
use dora_node_api::{DoraArray, Metadata, arrow_utils::encode_arrow_ipc};
use eyre::{ContextCompat, WrapErr};
use process_wrap::tokio::CommandWrap;
use std::{
    path::{Path, PathBuf},
    sync::{
        Arc,
        atomic::{self, AtomicBool, AtomicU32, AtomicU64},
    },
    time::Duration,
};
use tokio::{
    fs::File,
    io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt},
    sync::{mpsc, oneshot},
};

/// Encode `array` as a self-describing Arrow IPC stream into a 128-byte-aligned
/// daemon `DataMessage`, paired with metadata carrying the `arrow-ipc` framing
/// parameter (so the node-side receive path decodes it). Returns `None` if
/// encoding fails (logged by the caller).
fn ipc_log_payload(
    array: &DoraArray,
    clock: &dora_core::uhlc::HLC,
) -> Option<(DataMessage, Metadata)> {
    let ipc_bytes = encode_arrow_ipc(array)
        .map_err(|e| tracing::warn!("failed to Arrow-IPC-encode log output: {e}"))
        .ok()?;
    let sample: AVec<u8, ConstAlign<128>> = AVec::from_slice(128, &ipc_bytes);
    let mut params = dora_message::metadata::MetadataParameters::new();
    params.insert(
        dora_message::metadata::FRAMING.to_string(),
        dora_message::metadata::Parameter::String(
            dora_message::metadata::FRAMING_ARROW_IPC.to_string(),
        ),
    );
    let metadata = Metadata::from_parameters(clock.new_timestamp(), params);
    Some((DataMessage::Vec(sample), metadata))
}

#[derive(Clone, Copy)]
enum LogStream {
    Stdout,
    Stderr,
}

struct LogLine {
    content: String,
    stream: LogStream,
}

/// Maximum length of a single log line before truncation (1 MB).
/// Prevents a malicious or buggy node from causing heap exhaustion via
/// a single multi-GB stdout/stderr line.
const MAX_LOG_LINE_BYTES: usize = 1024 * 1024;

/// Exponential restart backoff: `base_delay * 2^(window_count - 1)`, with the
/// exponent capped at 16 and the result capped at `max_delay`.
///
/// Saturating, so a huge (but descriptor-valid) `restart_delay` cannot panic
/// the restart loop: `Duration::mul_f64` panics once the product exceeds
/// `Duration::MAX`, which a `restart_delay` above ~2.8e14 s reached within the
/// first 16 restarts even when `max_restart_delay` would have capped it.
fn restart_backoff(
    base_delay: Duration,
    window_count: u32,
    max_delay: Option<Duration>,
) -> Duration {
    let exp = window_count.saturating_sub(1).min(16);
    let backoff = base_delay.saturating_mul(1u32 << exp);
    max_delay.map_or(backoff, |max| backoff.min(max))
}

/// How often a restart backoff re-checks whether the restart was cancelled.
const RESTART_CANCEL_POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Sleep out a restart backoff, returning early once `disable_restart` is set.
///
/// A stop sets the flag without waking anyone, and the daemon keeps the node
/// registered until the restart loop settles, so the flag is re-checked during
/// the sleep rather than only after it.
async fn sleep_restart_backoff(backoff: Duration, disable_restart: &AtomicBool) {
    let cancelled = async {
        let mut poll = tokio::time::interval(RESTART_CANCEL_POLL_INTERVAL);
        while !disable_restart.load(atomic::Ordering::Acquire) {
            poll.tick().await;
        }
    };
    // Elapsing is the normal outcome; either way the caller re-checks the flag.
    let _ = tokio::time::timeout(backoff, cancelled).await;
}

/// Truncate a log line to `MAX_LOG_LINE_BYTES`, respecting UTF-8 char boundaries.
///
/// The cut drops the line's `\n`, so the marker ends with one: otherwise the
/// stderr ring would join this line with the next when it builds a node's
/// error cause.
fn truncate_log_line(content: &mut String) {
    if content.len() > MAX_LOG_LINE_BYTES {
        // Truncate at the last valid UTF-8 char boundary at or before
        // MAX_LOG_LINE_BYTES so the retained prefix stays valid UTF-8.
        content.truncate(content.floor_char_boundary(MAX_LOG_LINE_BYTES));
        content.push_str("... [truncated]\n");
    }
}

/// Drop a single trailing line terminator (`\n`, or `\r\n`) from an owned
/// log line, in place. `content` holds one logical line (the reader stops at
/// the first `\n`), so this reproduces what `content.lines().next()` would
/// yield without allocating a new `String`.
fn strip_trailing_newline(mut content: String) -> String {
    if content.ends_with('\n') {
        content.pop();
        if content.ends_with('\r') {
            content.pop();
        }
    }
    content
}

/// Read a single log line from `reader`, buffering at most
/// `MAX_LOG_LINE_BYTES + 1` bytes into `raw`. Returns `Ok(true)` once the
/// stream reaches EOF (nothing more to read).
///
/// A plain `read_until(b'\n', ..)` is unbounded: a malicious or buggy node
/// that writes gigabytes without a newline would grow `raw` until the daemon
/// runs out of memory, defeating [`truncate_log_line`] (which only runs
/// *after* the whole line is materialized). This caps the read, and if the
/// line is longer than the cap it discards the remainder (without buffering
/// it) so the next call starts on a fresh line. The one extra byte lets
/// `truncate_log_line` observe that truncation happened and append its marker.
async fn read_capped_line<R>(
    reader: &mut tokio::io::Take<R>,
    raw: &mut Vec<u8>,
) -> std::io::Result<bool>
where
    R: tokio::io::AsyncBufRead + Unpin,
{
    const CAP: u64 = MAX_LOG_LINE_BYTES as u64 + 1;
    reader.set_limit(CAP);
    let n = reader.read_until(b'\n', raw).await?;
    if n == 0 {
        return Ok(true);
    }
    // If the cap was reached before a newline, drop the rest of this line so
    // the daemon never buffers an unbounded amount for a single line. The
    // remainder is skipped via the reader's own buffer (O(1) extra memory).
    if reader.limit() == 0 && raw.last() != Some(&b'\n') {
        reader.set_limit(u64::MAX);
        loop {
            let available = reader.fill_buf().await?;
            if available.is_empty() {
                break; // EOF mid-line
            }
            match available.iter().position(|&b| b == b'\n') {
                Some(pos) => {
                    reader.consume(pos + 1);
                    break;
                }
                None => {
                    let len = available.len();
                    reader.consume(len);
                }
            }
        }
    }
    Ok(false)
}

/// The forward-or-skip decision shared by the stdout/stderr reader tasks and
/// their tests: given the `raw` bytes [`read_capped_line`] just produced,
/// return the line to forward downstream, or `None` to skip it.
///
/// `read_capped_line` leaves `raw` empty **only** on the final EOF read — a
/// real blank line is `"\n"`, which is non-empty — so an empty `raw` is that
/// EOF marker and is dropped. Forwarding it would emit a spurious empty log
/// line, and under `send_stdout_as` a spurious empty-string Arrow output the
/// node never produced (dora-rs/dora#3228). Keeping this in one function means
/// the tasks and the regression test exercise the same guard.
fn line_to_forward(raw: Vec<u8>) -> Option<Vec<u8>> {
    (!raw.is_empty()).then_some(raw)
}

/// The value of the in-process `dora run` parent marker on `command`, if any.
///
/// `bind_nodes_to_parent` injects `DORA_RUN_PARENT_PID` only on the in-process
/// `dora run` / `Daemon::run_dataflow` spawn path, never on the
/// coordinator-attached `dora up` path. The Linux `PR_SET_PDEATHSIG` arm and the
/// Windows kill-on-close Job Object both key off it, so a daemon restart does
/// not take `dora up`'s nodes down (dora-rs/dora#2029, dora-rs/dora#3474).
#[cfg(any(target_os = "linux", windows, test))]
fn run_parent_marker(command: &std::process::Command) -> Option<&std::ffi::OsStr> {
    command
        .get_envs()
        .find(|(key, _)| *key == std::ffi::OsStr::new(dora_core::topics::DORA_RUN_PARENT_PID_ENV))
        .and_then(|(_, value)| value)
}

/// Waits for the node's own process to exit.
///
/// On Unix this deliberately skips `ProcessGroupChild::wait`, which after the
/// leader also waits for every process of the group that is a child of the
/// daemon. Leftovers become the daemon's children when it is pid 1 (a
/// container started with `dora run` or `dora daemon` as its entrypoint) or a
/// subreaper, and that wait would then last until they exited by themselves,
/// so the leftover cleanup after it would never run. The group is reaped
/// once the cleanup has ended it.
fn wait_for_node_process(
    child: &mut dyn process_wrap::tokio::ChildWrapper,
) -> std::pin::Pin<
    Box<dyn std::future::Future<Output = std::io::Result<std::process::ExitStatus>> + Send + '_>,
> {
    #[cfg(unix)]
    {
        child.inner_mut().wait()
    }
    #[cfg(not(unix))]
    {
        child.wait()
    }
}

#[derive(Clone, Default)]
struct RestartConfig {
    max_restarts: u32,
    restart_delay: Option<Duration>,
    max_restart_delay: Option<Duration>,
    restart_window: Option<Duration>,
}

#[derive(Clone)]
pub struct PreparedNode {
    pub(super) command: Option<clonable_command::Command>,
    pub(super) spawn_error_msg: String,
    pub(super) node_working_dir: PathBuf,
    pub(super) dataflow_id: DataflowId,
    pub(super) node: ResolvedNode,
    pub(super) generation: u64,
    /// Shared with this node's listener: each incoming CONNECTION snapshots
    /// the value at register time, so events are attributed to the
    /// incarnation that was current when the process connected. The restart
    /// loop advances it before each respawn (the listener socket is bound
    /// once per node and reused across incarnations).
    pub(super) generation_counter: Arc<AtomicU64>,
    /// Closing (or dropping every clone of) this sender shuts down the
    /// node's TCP listener; a clone is stored in the RunningNode entry so
    /// retiring the node retires its listener (dora-rs/dora#2988).
    pub(super) listener_shutdown: tokio::sync::watch::Sender<bool>,
    pub(super) node_config: NodeConfig,
    pub(super) clock: Arc<HLC>,
    pub(super) daemon_tx: mpsc::Sender<Timestamped<Event>>,
    pub(super) node_stderr_most_recent: Arc<ArrayQueue<String>>,
    pub(super) last_activity: Arc<AtomicU64>,
    pub(super) spawned_at: Arc<AtomicU64>,
    pub(super) startup_kill_sent: Arc<AtomicBool>,
    pub(super) ft_stats: Arc<crate::FaultToleranceStats>,
}

/// Number of cores a `cpu_set_t` can hold (`CPU_SETSIZE`).
#[cfg(target_os = "linux")]
const CPU_SET_CAPACITY: usize = std::mem::size_of::<libc::cpu_set_t>() * 8;

/// Rejects a `cpu_affinity` that can never be applied, before the spawn,
/// where the error can still name the node and the core (#4199).
#[cfg(target_os = "linux")]
fn check_cpu_affinity(node_id: &NodeId, cores: &[usize]) -> eyre::Result<()> {
    if cores.is_empty() {
        eyre::bail!("cpu_affinity of node {node_id} is empty: list at least one core");
    }
    if let Some(core) = cores.iter().find(|core| **core >= CPU_SET_CAPACITY) {
        eyre::bail!(
            "cpu_affinity core {core} of node {node_id} is out of range (max {})",
            CPU_SET_CAPACITY - 1
        );
    }
    Ok(())
}

/// Pins the calling process to exactly `cores`, or fails the spawn (#4199).
///
/// The kernel silently narrows a set that contains an offline core or one
/// outside the cpuset, so the applied set is read back. Runs in the forked
/// child before `exec`: must not allocate or panic.
#[cfg(target_os = "linux")]
fn apply_cpu_affinity(cores: &[usize]) -> std::io::Result<()> {
    // SAFETY: cpu_set_t is plain data, and the calls get its size.
    unsafe {
        let mut wanted: libc::cpu_set_t = std::mem::zeroed();
        libc::CPU_ZERO(&mut wanted);
        for &core in cores {
            // `CPU_SET` would panic past the end of the set.
            if core >= CPU_SET_CAPACITY {
                return Err(std::io::Error::from_raw_os_error(libc::EINVAL));
            }
            libc::CPU_SET(core, &mut wanted);
        }
        let size = std::mem::size_of::<libc::cpu_set_t>();
        if libc::sched_setaffinity(0, size, &wanted) != 0 {
            return Err(std::io::Error::last_os_error());
        }
        let mut applied: libc::cpu_set_t = std::mem::zeroed();
        if libc::sched_getaffinity(0, size, &mut applied) != 0 {
            return Err(std::io::Error::last_os_error());
        }
        if !libc::CPU_EQUAL(&wanted, &applied) {
            return Err(std::io::Error::from_raw_os_error(libc::EINVAL));
        }
    }
    Ok(())
}

impl PreparedNode {
    pub fn node_id(&self) -> &NodeId {
        &self.node.id
    }

    /// The context for a failed spawn. The `cpu_affinity` hook can only report
    /// an errno, so an `EINVAL` from a pinned node is attributed to it.
    fn spawn_error_context(&self, err: &std::io::Error) -> String {
        #[cfg(target_os = "linux")]
        if let Some(cores) = &self.node.cpu_affinity
            && err.raw_os_error() == Some(libc::EINVAL)
        {
            return format!(
                "{}: cpu_affinity {cores:?} of node {} could not be applied exactly \
                 (each core must exist, be online, and be in the cpuset the daemon runs in)",
                self.spawn_error_msg, self.node.id
            );
        }
        let _ = err;
        self.spawn_error_msg.clone()
    }

    pub fn dynamic(&self) -> bool {
        self.node.kind.dynamic()
    }

    pub async fn spawn(self, mut logger: NodeLogger<'static>) -> eyre::Result<RunningNode> {
        let (op_tx, op_rx) = flume::bounded(2);
        let process_state = Arc::new(crate::ProcessState::default());
        let (finished_tx, finished_rx) = oneshot::channel();
        let (registered_tx, registered_rx) = oneshot::channel();
        let pid = Arc::new(AtomicU32::new(0));
        let kind = self
            .clone()
            .spawn_inner(&mut logger, op_rx, process_state.clone(), finished_tx, &pid)
            .await?;

        let disable_restart = Arc::new(AtomicBool::new(false));
        let force_restart_next = Arc::new(AtomicBool::new(false));
        let restart_count = Arc::new(AtomicU32::new(0));
        let running_node = RunningNode {
            process: match &kind {
                NodeKind::Dynamic => None,
                NodeKind::Spawned => Some(crate::ProcessHandle::with_state(op_tx, process_state)),
            },
            restart_loop_start: Some(registered_tx),
            _listener_shutdown: Some(self.listener_shutdown.clone()),
            generation: self.generation,
            generation_counter: self.generation_counter.clone(),
            node_config: self.node_config.clone(),
            restart_policy: self.restart_policy(),
            disable_restart: disable_restart.clone(),
            force_restart_next: force_restart_next.clone(),
            restart_count: restart_count.clone(),
            // `spawn_inner` already published the PID.
            pid: match kind {
                NodeKind::Dynamic => None,
                NodeKind::Spawned => Some(pid.clone()),
            },
            last_activity: self.last_activity.clone(),
            spawned_at: self.spawned_at.clone(),
            startup_kill_sent: self.startup_kill_sent.clone(),
            health_check_timeout: self.health_check_timeout(),
            startup_timeout: self.startup_timeout(),
            finish_grace_secs: self.finish_grace_secs(),
        };

        tokio::spawn(self.restart_loop(
            logger,
            RestartLoopReceivers {
                finished: finished_rx,
                registered: registered_rx,
            },
            disable_restart,
            force_restart_next,
            pid,
            restart_count,
        ));

        Ok(running_node)
    }

    fn custom(&self) -> Option<&dora_core::descriptor::CustomNode> {
        match &self.node.kind {
            dora_core::descriptor::CoreNodeKind::Custom(n) => Some(n),
            dora_core::descriptor::CoreNodeKind::Runtime(_) => None,
        }
    }

    fn restart_policy(&self) -> RestartPolicy {
        self.custom()
            .map_or(RestartPolicy::Never, |n| n.restart_policy)
    }

    fn health_check_timeout(&self) -> Option<Duration> {
        self.custom()
            .and_then(|n| n.health_check_timeout.map(Duration::from_secs_f64))
    }

    fn startup_timeout(&self) -> Option<Duration> {
        self.custom()
            .and_then(|n| n.startup_timeout.map(Duration::from_secs_f64))
    }

    fn finish_grace_secs(&self) -> Option<Duration> {
        self.custom()
            .and_then(|n| n.finish_grace_secs.map(Duration::from_secs_f64))
    }

    fn restart_config(&self) -> RestartConfig {
        self.custom()
            .map_or_else(RestartConfig::default, |n| RestartConfig {
                max_restarts: n.max_restarts,
                restart_delay: n.restart_delay.map(Duration::from_secs_f64),
                max_restart_delay: n.max_restart_delay.map(Duration::from_secs_f64),
                restart_window: n.restart_window.map(Duration::from_secs_f64),
            })
    }

    /// Settle the daemon's restart debt when the loop aborts after having
    /// announced `restart: true`: the daemon's `SpawnedNodeResult` restart
    /// arm keeps the node's `running_nodes` entry registered awaiting a
    /// later terminal event, and only that terminal event removes the entry
    /// and lets the dataflow finish. Every abort path following a
    /// `restart: true` announcement must call this before returning.
    async fn send_terminal_exit(
        &self,
        generation: u64,
        exit_status: NodeExitStatus,
        restart_count: u32,
        pid: u32,
    ) {
        let event = DoraEvent::SpawnedNodeResult {
            dataflow_id: self.dataflow_id,
            node_id: self.node.id.clone(),
            generation,
            exit_status,
            dynamic_node: self.node.kind.dynamic(),
            restart: false,
            restart_count,
            pid,
        }
        .into();
        let event = Timestamped {
            inner: event,
            timestamp: self.clock.clone().new_timestamp(),
        };
        let _ = self.daemon_tx.clone().send(event).await;
    }

    async fn restart_loop(
        mut self,
        mut logger: NodeLogger<'static>,
        receivers: RestartLoopReceivers,
        disable_restart: Arc<AtomicBool>,
        force_restart_next: Arc<AtomicBool>,
        pid: Arc<AtomicU32>,
        shared_restart_count: Arc<AtomicU32>,
    ) {
        if receivers.registered.await.is_err() {
            return;
        }
        let mut finished_rx = receivers.finished;
        let mut generation = self.generation;
        let config = self.restart_config();
        let mut restart_count: u32 = 0;
        let mut window_start = tokio::time::Instant::now();
        let mut window_count: u32 = 0;

        loop {
            let Ok(NodeProcessFinished {
                exit_status,
                pid: exited_pid,
            }) = finished_rx.await
            else {
                logger
                    .log(
                        LogLevel::Error,
                        Some("daemon".into()),
                        "failed to receive finished signal".to_string(),
                    )
                    .await;
                break;
            };

            // Process has exited; reset spawn timestamp and kill latch for the backoff period.
            self.spawned_at.store(0, atomic::Ordering::Release);
            self.startup_kill_sent
                .store(false, atomic::Ordering::Release);

            // Consume the one-shot `force_restart_next` flag set by
            // `restart_single_node` (operator-requested `dora node
            // restart`). When set, override `restart_policy` for this
            // incarnation so the CLI's "re-spawns it" promise holds even
            // for default `restart_policy: Never` nodes.
            let force_restart = force_restart_next.swap(false, atomic::Ordering::AcqRel);

            let restart = force_restart
                || match self.restart_policy() {
                    RestartPolicy::Always => true,
                    RestartPolicy::OnFailure if exit_status.is_success() => false,
                    RestartPolicy::OnFailure => true,
                    RestartPolicy::Never => false,
                };

            let restart_disabled = disable_restart.load(atomic::Ordering::Acquire);
            if restart && restart_disabled {
                logger
                    .log(
                        LogLevel::Info,
                        Some("daemon".into()),
                        "not restarting node because all inputs are already closed".to_string(),
                    )
                    .await;
            }
            let restart = restart && !restart_disabled;
            let success = exit_status.is_success();

            if !success {
                let _span = tracing::error_span!(
                    "node_failure",
                    node_id = %self.node.id,
                    dataflow_id = %self.dataflow_id
                )
                .entered();
                tracing::error!("node exited with error: {:?}", exit_status);
            }

            // Check restart limits before committing to restart
            let restart = if restart {
                // Reset window if expired
                if let Some(window) = config.restart_window
                    && window_start.elapsed() > window
                {
                    window_count = 0;
                    window_start = tokio::time::Instant::now();
                }
                window_count += 1;

                // Check max restarts
                if config.max_restarts > 0 && window_count > config.max_restarts {
                    logger
                        .log(
                            LogLevel::Error,
                            Some("daemon".into()),
                            format!("max restarts ({}) exceeded, giving up", config.max_restarts,),
                        )
                        .await;
                    false
                } else {
                    true
                }
            } else {
                false
            };

            let event = DoraEvent::SpawnedNodeResult {
                dataflow_id: self.dataflow_id,
                node_id: self.node.id.clone(),
                generation,
                exit_status: exit_status.clone(),
                dynamic_node: self.node.kind.dynamic(),
                restart,
                restart_count,
                pid: exited_pid,
            }
            .into();
            let event = Timestamped {
                inner: event,
                timestamp: self.clock.clone().new_timestamp(),
            };
            let _ = self.daemon_tx.clone().send(event).await;

            if restart {
                // Exponential backoff
                if let Some(base_delay) = config.restart_delay {
                    let backoff =
                        restart_backoff(base_delay, window_count, config.max_restart_delay);
                    logger
                        .log(
                            LogLevel::Info,
                            Some("daemon".into()),
                            format!(
                                "waiting {backoff:?} before restart (attempt {})",
                                restart_count + 1,
                            ),
                        )
                        .await;
                    sleep_restart_backoff(backoff, &disable_restart).await;
                }

                // Re-check `disable_restart` before committing to a respawn. It
                // may have flipped to `true` after the `load` at the top of this
                // iteration: emitting the `SpawnedNodeResult` event and any
                // backoff sleep above are `.await` points, and a concurrent
                // `StopDataflow` (`RunningDataflow::stop_all`) sets
                // `disable_restart` on every node. Keeping this gate inside the
                // `restart_delay.is_some()` branch above meant that a node with
                // the default (unset) `restart_delay` had no final check, so a
                // stop racing an in-progress restart was ignored and the node
                // respawned *after* the stop — an orphan process that `stop_all`
                // has already passed over.
                if disable_restart.load(atomic::Ordering::Acquire) {
                    logger
                        .log(
                            LogLevel::Info,
                            Some("daemon".into()),
                            "restart cancelled: inputs closed before respawn".to_string(),
                        )
                        .await;
                    // The daemon was told `restart: true` above and kept this
                    // node registered awaiting a successor. Settle that debt
                    // before aborting, or the dataflow can never finish.
                    self.send_terminal_exit(generation, exit_status, restart_count, exited_pid)
                        .await;
                    break;
                }

                restart_count += 1;
                // `node_config.restart_count` is serialized into DORA_NODE_CONFIG
                // for the restarted child process. `shared_restart_count` is read by
                // the daemon's metrics reporting path in lib.rs. Both must stay in sync.
                self.node_config.restart_count = restart_count;
                shared_restart_count.store(restart_count, atomic::Ordering::Release);
                self.ft_stats
                    .restarts
                    .fetch_add(1, atomic::Ordering::Relaxed);

                if success {
                    logger
                        .log(
                            LogLevel::Info,
                            Some("daemon".into()),
                            format!(
                                "restarting node after successful exit (attempt {restart_count})",
                            ),
                        )
                        .await;
                } else {
                    logger
                        .log(
                            LogLevel::Warn,
                            Some("daemon".into()),
                            format!("restarting node after failure (attempt {restart_count})"),
                        )
                        .await;
                }
                // Reset the health-check clock for the new incarnation.
                // `last_activity` is a shared `Arc` reused across restarts, so
                // it still holds the pre-crash timestamp here; without this the
                // watchdog (`check_node_health`) can see a stale `last_activity`
                // and kill the freshly restarted process before it reconnects
                // and reports any activity. Matches the initial-spawn init in
                // `spawner.rs` (dora-rs/dora#2027).
                self.last_activity.store(
                    crate::node_communication::current_millis(),
                    atomic::Ordering::Release,
                );

                // Fresh `(op_tx, op_rx)` per incarnation so any
                // grace-kill task holding an older `op_tx` cannot
                // reach the new process — closes the race in
                // dora-rs/adora#152.
                let (op_tx_new, op_rx_new) = flume::bounded(2);
                let process_state_new = Arc::new(crate::ProcessState::default());
                let (finished_tx, finished_rx_new) = oneshot::channel();
                // Mint the successor's generation BEFORE the spawn and
                // publish it to the listener's shared counter: the new
                // process can connect (and subscribe) before our
                // `ProcessHandleReplaced` event is processed, and its
                // connection must be stamped with its own incarnation, not
                // its predecessor's. On spawn failure the advanced counter
                // is harmless — generations are monotonic and unused values
                // are never compared.
                let new_generation = crate::running_dataflow::next_node_generation();
                self.generation_counter
                    .store(new_generation, atomic::Ordering::Release);
                let result = self
                    .clone()
                    .spawn_inner(
                        &mut logger,
                        op_rx_new,
                        process_state_new.clone(),
                        finished_tx,
                        &pid,
                    )
                    .await;
                match result {
                    Ok(NodeKind::Spawned) => {
                        finished_rx = finished_rx_new;
                        let new_handle =
                            crate::ProcessHandle::with_state(op_tx_new, process_state_new);
                        // Install the new `ProcessHandle` in
                        // `running_nodes` so subsequent stop/kill
                        // operations target this incarnation.
                        let handle_replaced = DoraEvent::ProcessHandleReplaced {
                            dataflow_id: self.dataflow_id,
                            node_id: self.node.id.clone(),
                            previous_generation: generation,
                            new_generation,
                            new_handle,
                        }
                        .into();
                        let msg = Timestamped {
                            inner: handle_replaced,
                            timestamp: self.clock.clone().new_timestamp(),
                        };
                        let _ = self.daemon_tx.clone().send(msg).await;
                        generation = new_generation;
                    }
                    Ok(NodeKind::Dynamic) => {
                        logger
                            .log(
                                LogLevel::Error,
                                Some("daemon".into()),
                                "cannot restart dynamic node".to_string(),
                            )
                            .await;
                        // Same restart debt as the branches below and above:
                        // the respawn produced no process to hand back, so
                        // nothing else will ever settle the announcement.
                        self.send_terminal_exit(generation, exit_status, restart_count, exited_pid)
                            .await;
                        break;
                    }
                    Err(err) => {
                        logger
                            .log(
                                LogLevel::Error,
                                Some("daemon".into()),
                                format!("failed to restart node: {err:?}"),
                            )
                            .await;
                        // Same restart debt as the cancel branches above:
                        // without a terminal event the node stays registered.
                        self.send_terminal_exit(generation, exit_status, restart_count, exited_pid)
                            .await;
                        break;
                    }
                }
            } else {
                break;
            }
        }
    }

    async fn spawn_inner(
        mut self,
        logger: &mut NodeLogger<'_>,
        op_rx: flume::Receiver<ProcessOperation>,
        process_state: Arc<crate::ProcessState>,
        finished_tx: oneshot::Sender<NodeProcessFinished>,
        shared_pid: &AtomicU32,
    ) -> eyre::Result<NodeKind> {
        let mut child = match &mut self.command {
            Some(command) => {
                // Re-serialize DORA_NODE_CONFIG from the current
                // node_config. The command was built once at initial
                // spawn time with the initial config; the restart_loop
                // updates self.node_config.restart_count between
                // restarts but the command's baked-in env var was stale.
                // Without this, restarted nodes always see
                // restart_count=0 (pre-existing bug, first caught by
                // the restart_recovers_from_failure E2E test).
                if let Ok(config_yaml) = serde_yaml::to_string(&self.node_config) {
                    // Clone and update the command with the new env var
                    let mut updated_command = command.clone();
                    updated_command = updated_command.env("DORA_NODE_CONFIG", config_yaml);
                    *command = updated_command;
                }

                #[allow(unused_mut)]
                let mut std_command = super::command::to_std_command(command);
                logger
                    .log(
                        LogLevel::Info,
                        Some("spawner".into()),
                        format!(
                            "spawning `{}` in `{}`",
                            std_command.get_program().to_string_lossy(),
                            std_command
                                .get_current_dir()
                                .unwrap_or(Path::new("<unknown>"))
                                .display(),
                        ),
                    )
                    .await;

                #[cfg(target_os = "linux")]
                if let Some(ref cores) = self.node.cpu_affinity {
                    use std::os::unix::process::CommandExt;
                    check_cpu_affinity(&self.node.id, cores)?;
                    let cores = cores.clone();
                    // SAFETY: apply_cpu_affinity does not allocate and only
                    // calls async-signal-safe functions.
                    unsafe {
                        std_command.pre_exec(move || apply_cpu_affinity(&cores));
                    }
                }

                // Close the pre-`init` orphan window on Linux (dora-rs/dora#3473).
                //
                // The in-node orphan guard (`apis/rust/node/src/orphan_guard.rs`)
                // only arms once the node reaches `DoraNode::init`. A node
                // SIGKILL-orphaned before that — a Python node still in `import
                // torch`, a `path: shell` command that never runs any dora code
                // (dora-rs/dora#3472) — is stranded with `ppid 1` exactly as
                // before #3018. Ask the kernel to SIGKILL the child when its
                // parent (this in-process `dora run` daemon) dies, which needs no
                // dora code in the child and so covers that window.
                //
                // Gated on the same signal as the in-node guard: the presence of
                // `DORA_RUN_PARENT_PID`, set only on the in-process `dora run` /
                // `Daemon::run_dataflow` spawn path (`bind_nodes_to_parent`). The
                // coordinator-attached path (`dora up` + `dora start`) must inject
                // nothing, so a daemon restart does not take its nodes down
                // (dora-rs/dora#2029, `tests/daemon-reconnect-e2e.rs`).
                //
                // Bounded on purpose: `PR_SET_PDEATHSIG` keys off the parent
                // *thread*, and reaches only the direct child (under `--uv` that
                // is the `uv` wrapper, not the interpreter). It is a complement
                // for the startup window, never the post-`init` mechanism — the
                // node clears it and hands over to the poll guard at `init`.
                #[cfg(target_os = "linux")]
                {
                    use std::os::unix::process::CommandExt as _;

                    let run_parent_pid: Option<libc::pid_t> = run_parent_marker(&std_command)
                        .and_then(|value| value.to_str())
                        .and_then(|value| value.trim().parse::<libc::pid_t>().ok());

                    if let Some(parent) = run_parent_pid {
                        // SAFETY: `prctl`, `getppid` and `_exit` are all
                        // async-signal-safe, so they are sound to call in the
                        // forked child before `exec`; the closure allocates
                        // nothing and captures only a `Copy` pid.
                        unsafe {
                            std_command.pre_exec(move || {
                                let ret = libc::prctl(
                                    libc::PR_SET_PDEATHSIG,
                                    libc::SIGKILL as libc::c_ulong,
                                );
                                // Best effort: a failure here only loses the
                                // pre-`init` cover, and the in-node poll guard
                                // still contains the node once it reaches `init`.
                                if ret != 0 {
                                    return Ok(());
                                }
                                // Close the fork/prctl race: if the parent already
                                // died in the window between `fork` and the line
                                // above, `PDEATHSIG` will never fire (the death it
                                // waits for has passed), so this child would be the
                                // very orphan the signal exists to prevent. A
                                // reparented child reads a different `getppid`.
                                if libc::getppid() != parent {
                                    libc::_exit(0);
                                }
                                Ok(())
                            });
                        }
                    }
                }

                // The marker the spawner injects only on the in-process
                // `dora run` / `Daemon::run_dataflow` spawn path
                // (`bind_nodes_to_parent`), never on the coordinator-attached
                // `dora up` path. The Linux `PR_SET_PDEATHSIG` arm above reads
                // it too; the Windows Job Object limit below is gated on it so
                // a daemon restart does not take its nodes down (#2029).
                #[cfg(windows)]
                let bind_to_run_parent = run_parent_marker(&std_command).is_some();

                let mut command = CommandWrap::from(tokio::process::Command::from(std_command));

                #[cfg(unix)]
                {
                    // Set the process group to 0 to ensure that the spawned process does not exit immediately on CTRL-C
                    // command.process_group(0);

                    command.wrap(process_wrap::tokio::ProcessGroup::leader());
                }
                #[cfg(windows)]
                {
                    command
                        .wrap(process_wrap::tokio::CreationFlags(
                            windows::Win32::System::Threading::CREATE_NEW_PROCESS_GROUP,
                        ))
                        .wrap(process_wrap::tokio::JobObject);

                    // On the in-process `dora run` path, make the Job Object
                    // kill-on-close. Closing the daemon's job handle — which is
                    // what a hard kill (`taskkill /F`, Task Manager
                    // end-process, supervisor timeout) does — then terminates
                    // the whole tree, where `dora run` otherwise strands every
                    // node it spawned. `KillOnDrop` is what makes process-wrap
                    // set `JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`; it is added only
                    // under this gate, so the coordinator-attached `dora up`
                    // path keeps its nodes across a daemon restart (#2029,
                    // dora-rs/dora#3474).
                    if bind_to_run_parent {
                        command.wrap(process_wrap::tokio::KillOnDrop);
                    }
                }

                match command.spawn() {
                    Ok(child) => child,
                    Err(err) => {
                        let msg = self.spawn_error_context(&err);
                        return Err(eyre::Report::new(err).wrap_err(msg));
                    }
                }
            }
            None => {
                return Ok(NodeKind::Dynamic);
            }
        };

        let pid = child.id().context(
            "Could not get the pid for the just spawned node and indicate that there is an error",
        )?;
        // Publish the PID before `spawned_at`: the metrics sampler treats a
        // non-zero `spawned_at` as "`pid` names the live process", and
        // `spawn_inner` still awaits on the logger and the log file before
        // it returns. Storing the PID only after that return left a window
        // in which a restarted node was sampled under its predecessor's
        // (possibly recycled) PID (dora-rs/dora#4271).
        shared_pid.store(pid, atomic::Ordering::Release);
        let now = crate::node_communication::current_millis();
        self.spawned_at.store(now, atomic::Ordering::Release);
        self.startup_kill_sent
            .store(false, atomic::Ordering::Release);
        self.last_activity.store(now, atomic::Ordering::Release);
        logger
            .log(
                LogLevel::Debug,
                Some("spawner".into()),
                format!("spawned node with pid {pid}"),
            )
            .await;

        let dataflow_dir: PathBuf = self
            .node_working_dir
            .join("out")
            .join(self.dataflow_id.to_string());
        if !dataflow_dir.exists() {
            std::fs::create_dir_all(&dataflow_dir).context("could not create dataflow_dir")?;
        }
        let (tx, mut rx) = mpsc::channel::<LogLine>(100);
        // Append rather than truncate: on a restart this path holds the
        // previous incarnation's output, including why it crashed.
        let (mut file, mut bytes_written) = log::open_log_file_for_append(&log::log_path(
            &self.node_working_dir,
            &self.dataflow_id,
            &self.node.id,
        ))
        .await
        .context("failed to open log file")?;
        let mut child_stdout = tokio::io::BufReader::new(
            child
                .stdout()
                .take()
                .ok_or_else(|| eyre::eyre!("failed to take stdout"))?,
        )
        .take(MAX_LOG_LINE_BYTES as u64);
        let stdout_tx = tx.clone();
        let node_id = self.node.id.clone();
        let mut logger_c = logger.try_clone().await?;
        // Stdout listener stream
        tokio::spawn(async move {
            let mut finished = false;
            while !finished {
                let mut raw = Vec::new();
                finished = match read_capped_line(&mut child_stdout, &mut raw)
                    .await
                    .wrap_err_with(|| {
                        format!("failed to read stdout line from spawned node {node_id}")
                    }) {
                    Ok(eof) => eof,
                    Err(err) => {
                        logger_c
                            .log(LogLevel::Warn, Some("daemon".into()), format!("{err:?}"))
                            .await;
                        // Stop on a persistent read error instead of looping
                        // (which would busy-spin and flood the log channel).
                        true
                    }
                };

                // Drop the empty final EOF read rather than forwarding a
                // spurious empty log line — see `line_to_forward`.
                let Some(raw) = line_to_forward(raw) else {
                    continue;
                };

                let mut content = match String::from_utf8(raw) {
                    Ok(s) => s,
                    Err(err) => {
                        let lossy = String::from_utf8_lossy(err.as_bytes());
                        logger_c
                            .log(
                                LogLevel::Warn,
                                Some("daemon".into()),
                                format!(
                                    "stdout not valid UTF-8 string ({}: {lossy}",
                                    err.utf8_error()
                                ),
                            )
                            .await;
                        lossy.into_owned()
                    }
                };
                truncate_log_line(&mut content);
                // Move `content` into the `LogLine`; on the rare closed-channel
                // error, recover it from the returned `SendError` for the
                // warning instead of cloning on every line.
                if let Err(mpsc::error::SendError(unsent)) = stdout_tx
                    .send(LogLine {
                        content,
                        stream: LogStream::Stdout,
                    })
                    .await
                {
                    tracing::warn!("Could not log: {}", unsent.content);
                }
            }
        });

        let mut child_stderr = tokio::io::BufReader::new(
            child
                .stderr()
                .take()
                .ok_or_else(|| eyre::eyre!("failed to take stderr"))?,
        )
        .take(MAX_LOG_LINE_BYTES as u64);

        // Stderr listener stream
        let stderr_tx = tx.clone();
        let node_id = self.node.id.clone();
        let daemon_tx_log = self.daemon_tx.clone();
        tokio::spawn(async move {
            let mut finished = false;
            while !finished {
                let mut raw = Vec::new();
                finished = match read_capped_line(&mut child_stderr, &mut raw)
                    .await
                    .wrap_err_with(|| {
                        format!("failed to read stderr line from spawned node {node_id}")
                    }) {
                    Ok(eof) => eof,
                    Err(err) => {
                        tracing::warn!("{err:?}");
                        true
                    }
                };

                // Drop the empty final EOF read rather than forwarding a
                // spurious empty log line — see `line_to_forward`.
                let Some(raw) = line_to_forward(raw) else {
                    continue;
                };

                let mut content = match String::from_utf8(raw) {
                    Ok(s) => s,
                    Err(err) => {
                        let lossy = String::from_utf8_lossy(err.as_bytes());
                        tracing::warn!(
                            "stderr not valid UTF-8 string (node {node_id}): {}: {lossy}",
                            err.utf8_error()
                        );
                        lossy.into_owned()
                    }
                };

                truncate_log_line(&mut content);

                // Store the truncated line in the crash-diagnostics ring buffer
                // so a single over-long line cannot be retained in full here.
                self.node_stderr_most_recent.force_push(content.clone());
                // Move `content` into the `LogLine` (the ring-buffer clone above
                // is the only copy kept); recover it from `SendError` on the rare
                // closed-channel error rather than cloning again per line.
                if let Err(mpsc::error::SendError(unsent)) = stderr_tx
                    .send(LogLine {
                        content,
                        stream: LogStream::Stderr,
                    })
                    .await
                {
                    tracing::warn!("Could not log: {}", unsent.content);
                }
            }
        });

        let (log_finish_tx, log_finish_rx) = oneshot::channel();
        let dataflow_id = self.dataflow_id;
        #[cfg(unix)]
        let mut logger_w = logger.try_clone().await?;

        tokio::spawn(async move {
            // Whether the stop ladder has already signalled the node's group.
            #[cfg(unix)]
            let mut signalled = super::leftovers::Signalled::Nothing;
            let exit_status: NodeExitStatus = loop {
                tokio::select! {
                    status = wait_for_node_process(child.as_mut()) => {
                        break status.into();
                    }
                    result = op_rx.recv_async() => {
                        match result {
                            Ok(op) => {
                                #[cfg(unix)]
                                signalled.record(&op);
                                op.execute(child.as_mut());
                            }
                            Err(_) => {
                                // Sender dropped
                                break wait_for_node_process(child.as_mut()).await.into();
                            }
                        }
                    }
                }
            };

            // From here on, an operation that still arrives is no sign that
            // the daemon signalled a running node.
            process_state.mark_exited();

            // The node's own process has exited. End whatever it left running
            // in its process group before reporting it finished, so leftovers
            // neither outlive the node nor overlap a restarted incarnation.
            // This also has to come before waiting for the log readers: a
            // leftover that inherited the node's stdout or stderr keeps them
            // from reaching EOF.
            #[cfg(unix)]
            {
                if signalled == super::leftovers::Signalled::Nothing
                    && process_state.stop_requested()
                {
                    signalled = super::leftovers::Signalled::StopPending;
                }
                if let Some((level, what)) =
                    super::leftovers::end_leftover_group(pid, signalled, &op_rx)
                        .await
                        .report()
                {
                    logger_w
                        .log(
                            level,
                            Some("spawner".into()),
                            format!("node exited with processes still running in its process group; {what}"),
                        )
                        .await;
                }
                // Reap what is left of the group. When the daemon is pid 1 or
                // a subreaper, the leftovers were reparented to it, and this
                // collects their zombies. The group is empty or was sent
                // `SIGKILL` by now, so this returns quickly; the timeout only
                // covers members the daemon may not signal.
                let _ = tokio::time::timeout(Duration::from_secs(1), child.wait()).await;
            }

            let _ = log_finish_rx.await;
            // Drop `op_rx` here so any grace-kill task still holding
            // the paired `op_tx` sees a closed channel on the next
            // `submit()` instead of routing operations to the
            // subsequent incarnation (dora-rs/adora#152).
            drop(op_rx);
            let _ = finished_tx.send(NodeProcessFinished { exit_status, pid });
        });

        let node_id = self.node.id.clone();
        let daemon_id = logger.inner().inner().daemon_id().clone();
        let mut cloned_logger = logger
            .inner()
            .inner()
            .inner()
            .try_clone()
            .await
            .context("failed to clone logger")?;

        let send_stdout_to = self
            .node
            .send_stdout_as()
            .context("Could not resolve `send_stdout_as` configuration")?;
        let send_logs_to = self
            .node
            .send_logs_as()
            .context("Could not resolve `send_logs_as` configuration")?;
        let min_log_level = self
            .node
            .min_log_level()
            .context("Could not resolve `min_log_level` configuration")?;
        let max_log_size = self
            .node
            .max_log_size()
            .context("Could not resolve `max_log_size` configuration")?;
        let max_rotated_files = self
            .node
            .max_rotated_files()
            .context("Could not resolve `max_rotated_files` configuration")?
            .unwrap_or(log::DEFAULT_MAX_ROTATED_FILES);
        let daemon_tx_logs_as = if send_logs_to.is_some() {
            Some(self.daemon_tx.clone())
        } else {
            None
        };
        let daemon_tx_log_broadcast = self.daemon_tx.clone();
        let working_dir_c = self.node_working_dir.clone();
        let uhlc = self.clock.clone();
        let mut logger_c = logger.try_clone().await?;
        // Read `DORA_QUIET` once instead of on every log line: the env var
        // cannot change during this task's lifetime, and `std::env::var` takes
        // the process-global environment lock (and allocates) on each call.
        let quiet = std::env::var_os("DORA_QUIET").is_some();
        // Log to file stream.
        tokio::spawn(async move {
            while let Some(log_line) = rx.recv().await {
                let LogLine { content, stream } = log_line;
                let stream_str = match stream {
                    LogStream::Stdout => "stdout",
                    LogStream::Stderr => "stderr",
                };

                // If log is an output, we're sending the logs to the dataflow
                if let Some(stdout_output_name) = &send_stdout_to {
                    // Convert logs to a self-describing Arrow IPC DataMessage.
                    let array = content.as_str().into_arrow();
                    if let Some((message, metadata)) = ipc_log_payload(&array, &uhlc) {
                        let output_id = OutputId(
                            node_id.clone(),
                            DataId::from(stdout_output_name.to_string()),
                        );
                        let event = DoraEvent::Logs {
                            dataflow_id,
                            output_id,
                            metadata,
                            message,
                        }
                        .into();
                        let event = Timestamped {
                            inner: event,
                            timestamp: uhlc.new_timestamp(),
                        };
                        // Use try_send to avoid blocking the log task when the
                        // daemon event loop is busy (prevents deadlock chain:
                        // daemon_tx full -> log task blocks -> stdout pipe fills -> node blocks).
                        let _ = daemon_tx_log.try_send(event);
                    }
                }

                // `content` is a single logical line (the reader stops at the
                // first `\n`), so this only needs to drop the trailing line
                // terminator. Reuse the already-owned buffer instead of
                // allocating and copying a fresh String on every log line.
                let formatted = strip_trailing_newline(content);

                // Build a LogMessage for both file writing and channel forwarding
                let log_message = match serde_json::de::from_str::<LogMessageHelper>(&formatted) {
                    Ok(log_msg) => {
                        let mut message = LogMessage::from(log_msg);
                        message.dataflow_id = Some(dataflow_id);
                        message.node_id = Some(node_id.clone());
                        message.daemon_id = Some(daemon_id.clone());
                        message
                    }
                    Err(_) => LogMessage {
                        daemon_id: Some(daemon_id.clone()),
                        dataflow_id: Some(dataflow_id),
                        build_id: None,
                        level: dora_core::build::LogLevelOrStdout::Stdout,
                        node_id: Some(node_id.clone()),
                        target: None,
                        message: formatted,
                        file: None,
                        line: None,
                        module_path: None,
                        timestamp: uhlc.new_timestamp().get_time().to_system_time().into(),
                        fields: None,
                    },
                };

                // Apply min_log_level filter
                if let Some(min_level) = &min_log_level
                    && !log_message.level.passes(min_level)
                {
                    continue;
                }

                // Broadcast to dora/logs subscribers (try_send to avoid
                // blocking the log processing task if the daemon queue is full)
                {
                    let event = DoraEvent::LogBroadcast {
                        dataflow_id,
                        log_message: log_message.clone(),
                    }
                    .into();
                    let event = Timestamped {
                        inner: event,
                        timestamp: uhlc.new_timestamp(),
                    };
                    if daemon_tx_log_broadcast.try_send(event).is_err() {
                        tracing::debug!("dora/logs broadcast queue full, dropping log event");
                    }
                }

                // Route structured logs via send_logs_as
                if let (Some(logs_output_name), Some(daemon_tx)) =
                    (&send_logs_to, &daemon_tx_logs_as)
                    && let Ok(json) = serde_json::to_string(&log_message)
                {
                    let array = json.as_str().into_arrow();
                    if let Some((message, metadata)) = ipc_log_payload(&array, &uhlc) {
                        let output_id =
                            OutputId(node_id.clone(), DataId::from(logs_output_name.to_string()));
                        let event = DoraEvent::Logs {
                            dataflow_id,
                            output_id,
                            metadata,
                            message,
                        }
                        .into();
                        let event = Timestamped {
                            inner: event,
                            timestamp: uhlc.new_timestamp(),
                        };
                        let _ = daemon_tx.try_send(event);
                    }
                }

                // Write JSONL to log file
                let ts = log_message
                    .timestamp
                    .to_rfc3339_opts(chrono::SecondsFormat::Millis, true);
                let log_entry = serde_json::json!({
                    "ts": ts,
                    "level": match &log_message.level {
                        dora_core::build::LogLevelOrStdout::LogLevel(l) => match l {
                            LogLevel::Error => "error",
                            LogLevel::Warn => "warn",
                            LogLevel::Info => "info",
                            LogLevel::Debug => "debug",
                            LogLevel::Trace => "trace",
                        },
                        dora_core::build::LogLevelOrStdout::Stdout => "stdout",
                    },
                    "node": node_id.to_string(),
                    "stream": stream_str,
                    "msg": &log_message.message,
                    "target": &log_message.target,
                    "fields": &log_message.fields,
                });
                let mut json_bytes = serde_json::to_vec(&log_entry).unwrap_or_default();
                json_bytes.push(b'\n');
                let write_len = json_bytes.len() as u64;
                match file.write_all(&json_bytes).await {
                    Ok(_) => {
                        bytes_written += write_len;
                    }
                    Err(err) => {
                        logger_c
                            .log(
                                LogLevel::Error,
                                Some("daemon".into()),
                                format!("Could not write log to file: {err}"),
                            )
                            .await;
                    }
                }

                // Rotate if max_log_size exceeded
                if let Some(max_size) = max_log_size
                    && bytes_written >= max_size
                {
                    // Flush and drop the current file handle
                    let _ = file.flush().await;
                    drop(file);
                    if let Err(err) = log::rotate_log_files(
                        &working_dir_c,
                        &dataflow_id,
                        &node_id,
                        max_rotated_files,
                    ) {
                        logger_c
                            .log(
                                LogLevel::Error,
                                Some("daemon".into()),
                                format!("Could not rotate log files: {err}"),
                            )
                            .await;
                    }
                    // Create a fresh log file
                    file = match File::create(log::log_path(&working_dir_c, &dataflow_id, &node_id))
                        .await
                    {
                        Ok(f) => f,
                        Err(err) => {
                            logger_c
                                .log(
                                    LogLevel::Error,
                                    Some("daemon".into()),
                                    format!("Could not create new log file after rotation: {err}"),
                                )
                                .await;
                            // The old file was already flushed and dropped
                            // above, so there is nothing left to flush.
                            let _ = log_finish_tx.send(());
                            return;
                        }
                    };
                    bytes_written = 0;
                }

                // Forward to channel/coordinator for live display
                if !quiet {
                    cloned_logger.log(log_message).await;
                }

                // Note: no per-line sync_all() — OS write-back is sufficient
                // for log data. Avoids 1000+ fsync/s for high-frequency loggers.
            }
            // `tokio::fs::File::write_all` can return before the bytes reach
            // the OS (the last write may still be in flight on the blocking
            // pool), and dropping the handle does not wait for it. Flush before
            // signalling, so the log file is complete by the time the
            // exit-waiter reports the node as finished.
            if let Err(err) = file.flush().await {
                logger_c
                    .log(
                        LogLevel::Error,
                        Some("daemon".into()),
                        format!("Could not flush log file: {err}"),
                    )
                    .await;
            }
            if log_finish_tx.send(()).is_err() {
                logger_c
                    .log(
                        LogLevel::Error,
                        Some("daemon".into()),
                        "Could not inform that log file thread finished".to_string(),
                    )
                    .await;
            }
        });
        Ok(NodeKind::Spawned)
    }
}

#[must_use]
enum NodeKind {
    Dynamic,
    /// The PID is published through the `shared_pid` passed to
    /// `spawn_inner`.
    Spawned,
}

struct NodeProcessFinished {
    exit_status: NodeExitStatus,
    pid: u32,
    // Note: `op_rx` used to be returned here and recycled for the next
    // incarnation. That allowed a grace-kill task holding the old
    // `op_tx` to send SoftKill/Kill to the *new* process after a
    // restart, because both incarnations shared the same channel
    // (dora-rs/adora#152). The receiver is now dropped at the end of
    // the spawn_inner task and each restart creates a fresh channel
    // pair.
}

struct RestartLoopReceivers {
    finished: oneshot::Receiver<NodeProcessFinished>,
    registered: oneshot::Receiver<()>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn restart_backoff_doubles_and_caps() {
        let base = Duration::from_millis(100);
        assert_eq!(restart_backoff(base, 1, None), base);
        assert_eq!(restart_backoff(base, 2, None), base * 2);
        assert_eq!(restart_backoff(base, 4, None), base * 8);
        // Exponent is capped at 16.
        assert_eq!(restart_backoff(base, 17, None), base * 65536);
        assert_eq!(restart_backoff(base, 100, None), base * 65536);
        let max = Duration::from_secs(1);
        assert_eq!(restart_backoff(base, 5, Some(max)), max);
    }

    /// A `restart_delay` the descriptor validator accepts (anything up to
    /// `Duration::MAX`) must not panic once the backoff doubles it: this used
    /// to go through `Duration::mul_f64`, which panics on overflow, even with a
    /// `max_restart_delay` that would have capped the result.
    #[test]
    fn restart_backoff_saturates_on_huge_delay() {
        let base = Duration::from_secs_f64(1e15);
        let max = Duration::from_secs(1);
        assert_eq!(restart_backoff(base, 16, Some(max)), max);
        assert_eq!(restart_backoff(base, 16, None), Duration::MAX);
        assert_eq!(restart_backoff(Duration::MAX, 2, None), Duration::MAX);
    }

    #[test]
    fn truncated_log_line_keeps_a_line_terminator() {
        let mut long = "x".repeat(MAX_LOG_LINE_BYTES + 1);
        truncate_log_line(&mut long);
        assert!(long.ends_with("... [truncated]\n"));
        let next = "Error: boom\n".to_string();
        assert_eq!(
            crate::extract_err_from_stderr::extract_err_from_stderr(vec![long, next]),
            "Error: boom\n"
        );
    }

    #[test]
    fn strip_trailing_newline_matches_lines_for_single_line() {
        // The previous implementation was
        // `content.lines().fold(String::new(), |mut o, l| { o.push_str(l); o })`.
        // For the single-line inputs the reader produces, the in-place strip
        // must be byte-for-byte identical.
        let old = |content: &str| -> String {
            content.lines().fold(String::new(), |mut output, line| {
                output.push_str(line);
                output
            })
        };
        for case in [
            "hello",
            "hello\n",
            "hello\r\n",
            "hello\r",
            "",
            "\n",
            "\r\n",
            "a\rb\n",
            "trailing spaces  \n",
            "... [truncated]",
        ] {
            assert_eq!(
                strip_trailing_newline(case.to_string()),
                old(case),
                "mismatch for {case:?}"
            );
        }
    }

    #[test]
    fn run_parent_marker_reads_only_the_in_process_run_signal() {
        // `bind_nodes_to_parent` sets this marker; the coordinator-attached
        // path does not. Kept in one place so the Linux `PR_SET_PDEATHSIG` arm
        // and the Windows kill-on-close gate cannot drift apart.
        let mut absent = std::process::Command::new("noop");
        assert_eq!(run_parent_marker(&absent), None);

        absent.env(dora_core::topics::DORA_RUN_PARENT_PID_ENV, "4242");
        assert_eq!(
            run_parent_marker(&absent),
            Some(std::ffi::OsStr::new("4242"))
        );

        // A different env var must not be mistaken for the marker.
        let mut other = std::process::Command::new("noop");
        other.env("DORA_SOME_OTHER_MARKER", "4242");
        assert_eq!(run_parent_marker(&other), None);
    }

    /// Deserialize from YAML (mirroring `dora_core::build` tests) to avoid
    /// coupling this fixture to ResolvedNode's exact field list.
    fn test_resolved_node(restart_delay_secs: f64) -> dora_core::descriptor::ResolvedNode {
        serde_yaml::from_str(&format!(
            "id: test\n\
             custom:\n  \
             path: /nonexistent\n  \
             source: Local\n  \
             restart_policy: always\n  \
             restart_delay: {restart_delay_secs}\n"
        ))
        .expect("parse test node descriptor")
    }

    fn test_node_config() -> NodeConfig {
        NodeConfig {
            dataflow_id: uuid::Uuid::nil(),
            node_id: NodeId::from("test".to_string()),
            run_config: serde_yaml::from_str("inputs: {}\noutputs: []\n")
                .expect("parse empty run config"),
            daemon_communication: None,
            dataflow_descriptor: serde_yaml::Value::Null,
            dynamic: false,
            write_events_to: None,
            restart_count: 0,
            output_routing: None,
        }
    }

    fn test_prepared_node(
        daemon_tx: tokio::sync::mpsc::Sender<Timestamped<Event>>,
        generation: u64,
        restart_delay_secs: f64,
    ) -> PreparedNode {
        PreparedNode {
            command: None,
            spawn_error_msg: "test node has no spawnable command".into(),
            node_working_dir: PathBuf::from("."),
            dataflow_id: uuid::Uuid::nil(),
            node: test_resolved_node(restart_delay_secs),
            generation,
            generation_counter: Arc::new(AtomicU64::new(generation)),
            listener_shutdown: tokio::sync::watch::channel(false).0,
            node_config: test_node_config(),
            clock: Arc::new(HLC::default()),
            daemon_tx,
            node_stderr_most_recent: Arc::new(ArrayQueue::new(4)),
            last_activity: Arc::new(AtomicU64::new(0)),
            spawned_at: Arc::new(AtomicU64::new(0)),
            startup_kill_sent: Arc::new(AtomicBool::new(false)),
            ft_stats: Arc::new(crate::FaultToleranceStats::default()),
        }
    }

    async fn test_logger() -> NodeLogger<'static> {
        let logger = crate::log::Logger {
            destination: crate::log::LogDestination::Tracing,
            daemon_id: dora_message::common::DaemonId::new(None),
            clock: Arc::new(HLC::default()),
        };
        let mut daemon_logger = logger.for_daemon(dora_message::common::DaemonId::new(None));
        daemon_logger
            .for_dataflow(uuid::Uuid::nil())
            .try_clone()
            .await
            .expect("clone dataflow logger")
            .for_node(NodeId::from("test".to_string()))
    }

    /// The registered-gate abort path: a `RunningNode` dropped without
    /// `mark_registered` (its dataflow vanished before insertion) must
    /// cancel the restart loop outright — no events, no respawns.
    #[tokio::test]
    async fn restart_loop_aborts_when_registration_never_happens() {
        let (daemon_tx, mut daemon_rx) = tokio::sync::mpsc::channel(8);
        let node = test_prepared_node(daemon_tx, 7, 0.0);
        let (_finished_tx, finished_rx) = oneshot::channel();
        let (registered_tx, registered_rx) = oneshot::channel::<()>();
        drop(registered_tx);

        node.restart_loop(
            test_logger().await,
            RestartLoopReceivers {
                finished: finished_rx,
                registered: registered_rx,
            },
            Arc::new(AtomicBool::new(false)),
            Arc::new(AtomicBool::new(false)),
            Arc::new(AtomicU32::new(0)),
            Arc::new(AtomicU32::new(0)),
        )
        .await;

        assert!(
            daemon_rx.try_recv().is_err(),
            "an unregistered restart loop must terminate without emitting events"
        );
    }

    /// A respawn runs `spawn_inner` again on the same log path. It must
    /// append, not truncate: the previous incarnation's output is what
    /// explains why the node was restarted.
    #[cfg(unix)]
    #[tokio::test]
    async fn a_respawn_keeps_the_previous_incarnations_log() {
        use clonable_command::{Command, Stdio};

        let tmp = tempfile::tempdir().expect("create tempdir");
        for marker in ["first-incarnation", "second-incarnation"] {
            let (daemon_tx, _daemon_rx) = tokio::sync::mpsc::channel(64);
            let mut node = test_prepared_node(daemon_tx, 0, 0.0);
            node.node_working_dir = tmp.path().to_path_buf();
            node.command = Some(
                Command::new("sh")
                    .arg("-c")
                    .arg(format!("echo {marker}"))
                    .stdin(Stdio::Null)
                    .stdout(Stdio::Piped)
                    .stderr(Stdio::Piped),
            );
            let (_op_tx, op_rx) = flume::bounded(2);
            let (finished_tx, finished_rx) = oneshot::channel();
            let kind = node
                .spawn_inner(
                    &mut test_logger().await,
                    op_rx,
                    Arc::default(),
                    finished_tx,
                    &AtomicU32::new(0),
                )
                .await
                .expect("spawn test node");
            assert!(matches!(kind, NodeKind::Spawned));
            // Sent only after the log writer has flushed and finished.
            finished_rx.await.expect("node finished");
        }

        let log = std::fs::read_to_string(log::log_path(
            tmp.path(),
            &uuid::Uuid::nil(),
            &NodeId::from("test".to_string()),
        ))
        .expect("read node log");
        assert!(
            log.contains("first-incarnation"),
            "the respawn truncated the previous incarnation's log: {log}"
        );
        assert!(log.contains("second-incarnation"), "{log}");
    }

    /// The PID must be published before `spawned_at`: the metrics sampler
    /// reads a non-zero `spawned_at` as "`pid` names the live process", and
    /// `spawn_inner` still awaits on the logger and the log file after the
    /// spawn. A restart used to store the new PID only once `spawn_inner`
    /// had returned, so a sample in between read the predecessor's
    /// (possibly recycled) PID (dora-rs/dora#4271).
    #[cfg(unix)]
    #[tokio::test]
    async fn spawn_inner_publishes_the_pid_with_spawned_at() {
        use clonable_command::{Command, Stdio};

        let tmp = tempfile::tempdir().expect("create tempdir");
        let (daemon_tx, _daemon_rx) = tokio::sync::mpsc::channel(64);
        let mut node = test_prepared_node(daemon_tx, 0, 0.0);
        node.node_working_dir = tmp.path().to_path_buf();
        node.command = Some(
            Command::new("true")
                .stdin(Stdio::Null)
                .stdout(Stdio::Piped)
                .stderr(Stdio::Piped),
        );
        let spawned_at = node.spawned_at.clone();
        // The predecessor's PID, as `restart_loop` leaves it during backoff.
        let stale_pid = u32::MAX;
        let shared_pid = AtomicU32::new(stale_pid);
        let (_op_tx, op_rx) = flume::bounded(2);
        let (finished_tx, finished_rx) = oneshot::channel();
        let kind = node
            .spawn_inner(
                &mut test_logger().await,
                op_rx,
                Arc::default(),
                finished_tx,
                &shared_pid,
            )
            .await
            .expect("spawn test node");
        assert!(matches!(kind, NodeKind::Spawned));
        assert_ne!(spawned_at.load(atomic::Ordering::Acquire), 0);
        let pid = shared_pid.load(atomic::Ordering::Acquire);
        assert!(
            pid != stale_pid && pid != 0,
            "spawned_at was set while the shared pid still named the predecessor"
        );
        finished_rx.await.expect("node finished");
    }

    /// Runs `sh -c <script>` as a node through `spawn_inner`, in `dir`, and
    /// returns how long it took until the node was reported finished.
    #[cfg(unix)]
    async fn run_shell_node(dir: &Path, script: &str) -> Duration {
        use clonable_command::{Command, Stdio};

        let (daemon_tx, _daemon_rx) = tokio::sync::mpsc::channel(64);
        let mut node = test_prepared_node(daemon_tx, 0, 0.0);
        node.node_working_dir = dir.to_path_buf();
        node.command = Some(
            Command::new("sh")
                .arg("-c")
                .arg(script)
                .stdin(Stdio::Null)
                .stdout(Stdio::Piped)
                .stderr(Stdio::Piped),
        );
        let (_op_tx, op_rx) = flume::bounded(2);
        let (finished_tx, finished_rx) = oneshot::channel();
        let started = std::time::Instant::now();
        let kind = node
            .spawn_inner(
                &mut test_logger().await,
                op_rx,
                Arc::default(),
                finished_tx,
                &AtomicU32::new(0),
            )
            .await
            .expect("spawn test node");
        assert!(matches!(kind, NodeKind::Spawned));
        tokio::time::timeout(Duration::from_secs(30), finished_rx)
            .await
            .expect("the node was not reported finished within 30 s")
            .expect("node finished");
        started.elapsed()
    }

    /// A node script that starts a grandchild appending to `heartbeat` every
    /// 100 ms, waits until it has written once, and exits. `grandchild_prelude`
    /// runs in the grandchild first. The grandchild inherits the node's stdout
    /// and stderr.
    #[cfg(unix)]
    fn node_leaving_a_grandchild(heartbeat: &Path, grandchild_prelude: &str) -> String {
        let heartbeat = heartbeat.display();
        format!(
            "({grandchild_prelude} while :; do echo x >> '{heartbeat}'; sleep 0.1; done) & \
             while [ ! -s '{heartbeat}' ]; do sleep 0.05; done; exit 0"
        )
    }

    /// Fails if `heartbeat` keeps growing, which means its writer still runs.
    #[cfg(unix)]
    async fn assert_writer_stopped(heartbeat: &Path) {
        let len = || std::fs::metadata(heartbeat).map_or(0, |m| m.len());
        let before = len();
        assert!(before > 0, "the grandchild never wrote");
        tokio::time::sleep(Duration::from_millis(600)).await;
        assert_eq!(
            before,
            len(),
            "the grandchild the node left behind is still running"
        );
    }

    /// When a node's own process exits, the processes it left in its process
    /// group are ended before it is reported finished. The grandchild here
    /// also holds the node's stdout and stderr open, so before this the node
    /// was never reported finished at all: the log readers waited for EOF.
    #[cfg(unix)]
    #[tokio::test]
    async fn a_node_exit_ends_the_grandchild_it_left_behind() {
        let tmp = tempfile::tempdir().expect("create tempdir");
        let heartbeat = tmp.path().join("heartbeat");
        run_shell_node(tmp.path(), &node_leaving_a_grandchild(&heartbeat, "")).await;
        assert_writer_stopped(&heartbeat).await;
    }

    /// When the daemon is pid 1 or a subreaper, the leftovers are reparented
    /// to it. Waiting for the whole group before the cleanup then lasted
    /// until they exited by themselves, so the node was never reported
    /// finished. The scenario runs as a subreaper, which reparents the same
    /// way pid 1 does. That flag applies to a whole process and cannot be
    /// undone safely while other tests run, so the test re-runs itself alone
    /// in a child process and sets it there.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_node_exit_ends_its_leftovers_when_the_daemon_is_a_subreaper() {
        const CHILD_ENV: &str = "DORA_TEST_SUBREAPER_CHILD";
        if std::env::var_os(CHILD_ENV).is_none() {
            let status = tokio::process::Command::new(
                std::env::current_exe().expect("locate the test binary"),
            )
            .args([
                "--exact",
                "spawn::prepared::tests::a_node_exit_ends_its_leftovers_when_the_daemon_is_a_subreaper",
                "--test-threads=1",
            ])
            .env(CHILD_ENV, "1")
            .status()
            .await
            .expect("run the subreaper scenario in a child process");
            assert!(status.success(), "the subreaper scenario failed: {status}");
            return;
        }

        // SAFETY: `prctl` with `PR_SET_CHILD_SUBREAPER` takes no pointers.
        // This process runs only this test.
        assert_eq!(
            unsafe { libc::prctl(libc::PR_SET_CHILD_SUBREAPER, 1) },
            0,
            "make the test process a subreaper"
        );
        let tmp = tempfile::tempdir().expect("create tempdir");
        let heartbeat = tmp.path().join("heartbeat");
        run_shell_node(tmp.path(), &node_leaving_a_grandchild(&heartbeat, "")).await;
        assert_writer_stopped(&heartbeat).await;
    }

    /// A leftover that ignores SIGTERM is killed once the grace period ends.
    #[cfg(unix)]
    #[tokio::test]
    async fn a_node_exit_kills_a_leftover_that_ignores_sigterm() {
        let tmp = tempfile::tempdir().expect("create tempdir");
        let heartbeat = tmp.path().join("heartbeat");
        let elapsed = run_shell_node(
            tmp.path(),
            &node_leaving_a_grandchild(&heartbeat, "trap '' TERM;"),
        )
        .await;
        assert!(
            elapsed >= super::super::leftovers::LEFTOVER_TERM_GRACE,
            "finished after {elapsed:?}, before the SIGTERM grace period ended"
        );
        assert_writer_stopped(&heartbeat).await;
    }

    /// How a node in [`leftover_follows_the_stop_ladder`] leaves.
    #[cfg(unix)]
    #[derive(Clone, Copy)]
    enum StoppedNodeExit {
        /// On the cooperative `Stop` event, before the ladder signals
        /// anything; here simply right away, with the stop already marked.
        OnStopEvent,
        /// On the ladder's `SoftKill`, before the process it started.
        OnSoftKill,
    }

    /// Spawns a node that leaves a grandchild behind which records every
    /// SIGTERM it gets and keeps running, stops the node the way `exit` says,
    /// and checks that the grandchild follows the stop ladder: exactly one
    /// SIGTERM, never a second one (which makes many runtimes skip their
    /// cleanup), no SIGKILL after the fixed leftover grace period, and the end
    /// only with the ladder's `Kill`. Operations that reach the process task
    /// after the node's own process exited must not count as signalling it.
    #[cfg(unix)]
    async fn leftover_follows_the_stop_ladder(exit: StoppedNodeExit) {
        use clonable_command::{Command, Stdio};

        let tmp = tempfile::tempdir().expect("create tempdir");
        let heartbeat = tmp.path().join("heartbeat");
        let terms = tmp.path().join("terms");
        let (daemon_tx, _daemon_rx) = tokio::sync::mpsc::channel(64);
        let mut node = test_prepared_node(daemon_tx, 0, 0.0);
        node.node_working_dir = tmp.path().to_path_buf();
        let mut script = node_leaving_a_grandchild(
            &heartbeat,
            &format!("trap 'echo term >> {}' TERM;", terms.display()),
        );
        if let StoppedNodeExit::OnSoftKill = exit {
            // The leader waits on a foreground `sleep`, so the group's
            // SIGTERM ends it at once.
            script = script.replace("exit 0", "sleep 60");
        }
        node.command = Some(
            Command::new("sh")
                .arg("-c")
                .arg(script)
                .stdin(Stdio::Null)
                .stdout(Stdio::Piped)
                .stderr(Stdio::Piped),
        );
        let (op_tx, op_rx) = flume::bounded(2);
        let process_state = Arc::new(crate::ProcessState::default());
        let process = crate::ProcessHandle::with_state(op_tx, process_state.clone());
        if let StoppedNodeExit::OnStopEvent = exit {
            process.mark_stop_requested();
        }
        let (finished_tx, mut finished_rx) = oneshot::channel();
        let kind = node
            .spawn_inner(
                &mut test_logger().await,
                op_rx,
                process_state,
                finished_tx,
                &AtomicU32::new(0),
            )
            .await
            .expect("spawn test node");
        assert!(matches!(kind, NodeKind::Spawned));
        while std::fs::metadata(&heartbeat).map_or(0, |m| m.len()) == 0 {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        let terms_received = || std::fs::read_to_string(&terms).unwrap_or_default();
        let len = || std::fs::metadata(&heartbeat).map_or(0, |m| m.len());
        let leftover_grace = super::super::leftovers::LEFTOVER_TERM_GRACE;

        if let StoppedNodeExit::OnStopEvent = exit {
            // The leftover gets its SIGTERM right away, not with the SoftKill.
            tokio::time::sleep(leftover_grace + Duration::from_secs(1)).await;
            assert_eq!(terms_received(), "term\n");
            assert!(finished_rx.try_recv().is_err());
            assert!(!process.submit_to_running(ProcessOperation::SoftKill));
        } else {
            assert!(process.submit_to_running(ProcessOperation::SoftKill));
        }
        tokio::time::sleep(leftover_grace + Duration::from_secs(1)).await;
        assert!(
            finished_rx.try_recv().is_err(),
            "the node was reported finished before the ladder's Kill"
        );
        let before = len();
        tokio::time::sleep(Duration::from_millis(400)).await;
        assert!(
            len() > before,
            "the leftover was killed before the stop's grace period ended"
        );
        assert_eq!(
            terms_received(),
            "term\n",
            "the leftover should get exactly one SIGTERM"
        );

        // The node's own process has exited, so the ladder's Kill does not
        // count as the daemon killing it.
        assert!(!process.submit_to_running(ProcessOperation::Kill));
        tokio::time::timeout(Duration::from_secs(10), finished_rx)
            .await
            .expect("the node was not reported finished after Kill")
            .expect("node finished");
        assert_writer_stopped(&heartbeat).await;
    }

    #[cfg(unix)]
    #[tokio::test]
    async fn a_leftover_of_a_node_killed_by_the_stop_follows_the_ladder() {
        leftover_follows_the_stop_ladder(StoppedNodeExit::OnSoftKill).await;
    }

    /// A node that exits on the cooperative `Stop` event, before the ladder
    /// signals anything, must not cut its leftovers' grace down to the fixed
    /// leftover grace period either.
    #[cfg(unix)]
    #[tokio::test]
    async fn a_leftover_of_a_node_that_exits_on_stop_follows_the_ladder() {
        leftover_follows_the_stop_ladder(StoppedNodeExit::OnStopEvent).await;
    }

    /// The first core this test process may run on.
    #[cfg(target_os = "linux")]
    fn first_allowed_core() -> usize {
        // SAFETY: cpu_set_t is plain data, and the calls get its size.
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            let size = std::mem::size_of::<libc::cpu_set_t>();
            assert_eq!(libc::sched_getaffinity(0, size, &mut set), 0);
            (0..CPU_SET_CAPACITY)
                .find(|&core| libc::CPU_ISSET(core, &set))
                .expect("the test process may run on some core")
        }
    }

    /// Fits in a `cpu_set_t` but does not exist on the test machine.
    #[cfg(target_os = "linux")]
    const MISSING_CORE: usize = 1023;

    /// Runs `true` with `apply_cpu_affinity` as its `pre_exec` hook, so the
    /// affinity change lands on the child, not on the test thread.
    #[cfg(target_os = "linux")]
    fn run_true_pinned(cores: Vec<usize>) -> std::io::Result<std::process::ExitStatus> {
        use std::os::unix::process::CommandExt;
        let mut command = std::process::Command::new("true");
        // SAFETY: see the `pre_exec` call in `spawn_inner`.
        unsafe {
            command.pre_exec(move || apply_cpu_affinity(&cores));
        }
        command.status()
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn apply_cpu_affinity_pins_to_an_allowed_core() {
        let status = run_true_pinned(vec![first_allowed_core()]).expect("spawn pinned child");
        assert!(status.success());
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn apply_cpu_affinity_rejects_a_set_it_can_only_partly_apply() {
        // The kernel accepts this set and drops the missing core.
        let err = run_true_pinned(vec![first_allowed_core(), MISSING_CORE])
            .expect_err("a set with a missing core must fail the spawn");
        assert_eq!(err.raw_os_error(), Some(libc::EINVAL), "{err}");
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn apply_cpu_affinity_rejects_a_core_past_cpu_setsize() {
        let err = run_true_pinned(vec![CPU_SET_CAPACITY + 1])
            .expect_err("a core past CPU_SETSIZE must fail the spawn");
        assert_eq!(err.raw_os_error(), Some(libc::EINVAL), "{err}");
    }

    /// Spawns `sh -c <script>` with `cpu_affinity: cores` and returns the
    /// node's log, or the spawn error formatted as the daemon reports it.
    #[cfg(target_os = "linux")]
    async fn spawn_pinned_node(cores: Vec<usize>, script: &str) -> Result<String, String> {
        use clonable_command::{Command, Stdio};

        let tmp = tempfile::tempdir().expect("create tempdir");
        let (daemon_tx, _daemon_rx) = tokio::sync::mpsc::channel(64);
        let mut node = test_prepared_node(daemon_tx, 0, 0.0);
        node.node.cpu_affinity = Some(cores);
        node.node_working_dir = tmp.path().to_path_buf();
        node.command = Some(
            Command::new("sh")
                .arg("-c")
                .arg(script)
                .stdin(Stdio::Null)
                .stdout(Stdio::Piped)
                .stderr(Stdio::Piped),
        );
        let (_op_tx, op_rx) = flume::bounded(2);
        let (finished_tx, finished_rx) = oneshot::channel();
        if let Err(err) = node
            .spawn_inner(
                &mut test_logger().await,
                op_rx,
                Arc::default(),
                finished_tx,
                &AtomicU32::new(0),
            )
            .await
        {
            return Err(format!("{err:?}"));
        }
        finished_rx.await.expect("node finished");
        Ok(std::fs::read_to_string(log::log_path(
            tmp.path(),
            &uuid::Uuid::nil(),
            &NodeId::from("test".to_string()),
        ))
        .expect("read node log"))
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_pinned_node_runs_on_exactly_its_cores() {
        let core = first_allowed_core();
        // The log is JSON lines, so print a token that needs no escaping.
        let log = spawn_pinned_node(
            vec![core],
            "awk '/^Cpus_allowed_list/ { print \"ALLOWED=\" $2 \"=\" }' /proc/self/status",
        )
        .await
        .expect("a node pinned to an allowed core starts");
        assert!(
            log.contains(&format!("ALLOWED={core}=")),
            "expected the node on core {core} only: {log}"
        );
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_node_with_an_out_of_range_core_does_not_start() {
        let err = spawn_pinned_node(vec![0, 5000], "echo started")
            .await
            .expect_err("a core past CPU_SETSIZE must stop the node");
        assert!(
            err.contains("cpu_affinity core 5000 of node test is out of range"),
            "{err}"
        );
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_node_with_a_missing_core_does_not_start() {
        let core = first_allowed_core();
        let err = spawn_pinned_node(vec![core, MISSING_CORE], "echo started")
            .await
            .expect_err("a core the machine lacks must stop the node, not narrow its affinity");
        assert!(
            err.contains(&format!(
                "cpu_affinity [{core}, {MISSING_CORE}] of node test could not be applied exactly"
            )),
            "{err}"
        );
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_node_with_an_empty_cpu_affinity_does_not_start() {
        let err = spawn_pinned_node(vec![], "echo started")
            .await
            .expect_err("an empty cpu_affinity must stop the node");
        assert!(err.contains("cpu_affinity of node test is empty"), "{err}");
    }

    /// The incarnation that crashes in the abort-path tests below.
    const ANNOUNCING_GENERATION: u64 = 7;
    const EXITED_PID: u32 = 42;

    /// Drive a restart loop up to and including its `restart: true`
    /// announcement: start it, open the registration gate, report a failed
    /// exit, then consume and check the announcement. Returns the daemon
    /// receiver, the loop's handle, and the shared `disable_restart` flag so
    /// the caller can steer the abort path it exercises.
    async fn announce_restart(
        restart_delay_secs: f64,
    ) -> (
        tokio::sync::mpsc::Receiver<Timestamped<Event>>,
        tokio::task::JoinHandle<()>,
        Arc<AtomicBool>,
    ) {
        let (daemon_tx, mut daemon_rx) = tokio::sync::mpsc::channel(8);
        let node = test_prepared_node(daemon_tx, ANNOUNCING_GENERATION, restart_delay_secs);
        let (finished_tx, finished_rx) = oneshot::channel();
        let (registered_tx, registered_rx) = oneshot::channel();
        let disable_restart = Arc::new(AtomicBool::new(false));

        let loop_task = tokio::spawn(node.restart_loop(
            test_logger().await,
            RestartLoopReceivers {
                finished: finished_rx,
                registered: registered_rx,
            },
            disable_restart.clone(),
            Arc::new(AtomicBool::new(false)),
            Arc::new(AtomicU32::new(0)),
            Arc::new(AtomicU32::new(0)),
        ));

        registered_tx.send(()).expect("open registration gate");
        assert!(
            finished_tx
                .send(NodeProcessFinished {
                    exit_status: NodeExitStatus::ExitCode(1),
                    pid: EXITED_PID,
                })
                .is_ok(),
            "report node exit"
        );

        let first = daemon_rx.recv().await.expect("restart announcement");
        match first.inner {
            Event::Dora(DoraEvent::SpawnedNodeResult {
                generation,
                restart,
                ..
            }) => {
                assert_eq!(generation, ANNOUNCING_GENERATION);
                assert!(restart, "first event must announce the restart");
            }
            other => panic!("unexpected event: {other:?}"),
        }

        (daemon_rx, loop_task, disable_restart)
    }

    /// Assert that the announced restart was settled by exactly one terminal
    /// `SpawnedNodeResult`, and that the loop then exited. The terminal event
    /// must carry the announcing generation and the exited pid: no
    /// `ProcessHandleReplaced` was sent on these paths, so that is what the
    /// daemon's `running_nodes` entry still holds — anything else is dropped
    /// as a stale exit and the entry leaks.
    async fn expect_terminal_settlement(
        daemon_rx: &mut tokio::sync::mpsc::Receiver<Timestamped<Event>>,
        loop_task: tokio::task::JoinHandle<()>,
        what: &str,
    ) {
        let second = daemon_rx.recv().await.expect("terminal settlement");
        match second.inner {
            Event::Dora(DoraEvent::SpawnedNodeResult {
                generation,
                restart,
                pid,
                ..
            }) => {
                assert_eq!(
                    generation, ANNOUNCING_GENERATION,
                    "terminal event must match the entry"
                );
                assert!(!restart, "{what} must settle terminally");
                assert_eq!(pid, EXITED_PID, "terminal event must carry the exited pid");
            }
            other => panic!("unexpected event: {other:?}"),
        }

        loop_task.await.expect("restart loop must exit");
        assert!(
            daemon_rx.try_recv().is_err(),
            "no further events after the terminal settlement"
        );
    }

    /// A stop that lands during restart backoff (after `restart: true` was
    /// announced) must settle the daemon's restart debt with a terminal
    /// `SpawnedNodeResult` — otherwise the node entry is never removed and
    /// the dataflow can never finish (dora-rs/dora#2926 review).
    #[tokio::test]
    async fn cancelled_restart_settles_terminal_exit() {
        // Long backoff so the disable flag flips deterministically mid-sleep.
        let (mut daemon_rx, loop_task, disable_restart) = announce_restart(0.5).await;

        // Stop lands while the loop sleeps out its restart backoff.
        disable_restart.store(true, atomic::Ordering::Release);

        expect_terminal_settlement(&mut daemon_rx, loop_task, "a cancelled restart").await;
    }

    /// A stop must not wait out the rest of the backoff: with an unset
    /// `max_restart_delay` the backoff grows to `restart_delay * 2^16`, and
    /// the daemon holds the dataflow open until the loop settles.
    ///
    /// Runs on real time on purpose: with paused time tokio auto-advances an
    /// idle runtime past the backoff, so the test would pass without the fix.
    #[tokio::test]
    async fn cancelled_restart_does_not_wait_out_the_backoff() {
        // An hour-long backoff: settling must not depend on it elapsing.
        let (mut daemon_rx, loop_task, disable_restart) = announce_restart(3600.0).await;

        disable_restart.store(true, atomic::Ordering::Release);

        tokio::time::timeout(
            Duration::from_secs(10),
            expect_terminal_settlement(&mut daemon_rx, loop_task, "a cancelled restart"),
        )
        .await
        .expect("a stop during restart backoff must settle without waiting out the backoff");
    }

    /// The third abort-after-announcement path: the respawn returns
    /// `NodeKind::Dynamic`, so there is no successor process and no
    /// `ProcessHandleReplaced` to settle the announcement. Like the cancel
    /// and spawn-failure paths it must emit a terminal `SpawnedNodeResult`,
    /// or the node entry leaks in `running_nodes` (dora-rs/dora#2936).
    #[tokio::test]
    async fn dynamic_respawn_settles_terminal_exit() {
        // No backoff — nothing needs to race the respawn here, and
        // `test_prepared_node` carries no command, so the respawn's
        // `spawn_inner` takes the dynamic-node exit.
        let (mut daemon_rx, loop_task, _disable_restart) = announce_restart(0.0).await;

        expect_terminal_settlement(&mut daemon_rx, loop_task, "a dynamic respawn").await;
    }

    async fn read_all_lines(input: &[u8]) -> Vec<Vec<u8>> {
        let mut reader = tokio::io::BufReader::new(input).take(MAX_LOG_LINE_BYTES as u64);
        let mut lines = Vec::new();
        loop {
            let mut raw = Vec::new();
            let eof = read_capped_line(&mut reader, &mut raw).await.unwrap();
            if !raw.is_empty() {
                lines.push(raw);
            }
            if eof {
                break;
            }
        }
        lines
    }

    #[tokio::test]
    async fn reads_plain_lines() {
        assert_eq!(
            read_all_lines(b"hello\nworld\n").await,
            vec![b"hello\n".to_vec(), b"world\n".to_vec()]
        );
    }

    #[tokio::test]
    async fn reads_final_line_without_newline() {
        assert_eq!(
            read_all_lines(b"a\nno-newline").await,
            vec![b"a\n".to_vec(), b"no-newline".to_vec()]
        );
    }

    /// Drive the reader loop through the **same** `line_to_forward` guard the
    /// production stdout/stderr tasks use, collecting whatever it forwards.
    /// Because it calls the production function (not a private copy), removing
    /// the guard there fails the assertions below.
    async fn forwarded_lines(input: &[u8]) -> Vec<Vec<u8>> {
        let mut reader = tokio::io::BufReader::new(input).take(MAX_LOG_LINE_BYTES as u64);
        let mut forwarded = Vec::new();
        let mut finished = false;
        while !finished {
            let mut raw = Vec::new();
            finished = read_capped_line(&mut reader, &mut raw).await.unwrap();
            if let Some(raw) = super::line_to_forward(raw) {
                forwarded.push(raw);
            }
        }
        forwarded
    }

    #[tokio::test]
    async fn empty_eof_read_is_not_forwarded() {
        // Normal case: output ends in a newline. The trailing EOF read is
        // empty and must not be forwarded as a spurious empty log line
        // (dora-rs/dora#3228).
        assert_eq!(
            forwarded_lines(b"line1\nline2\n").await,
            vec![b"line1\n".to_vec(), b"line2\n".to_vec()]
        );
        // A node that prints nothing at all forwards no line.
        assert!(forwarded_lines(b"").await.is_empty());
        // A genuine blank line ("\n") is non-empty `raw`, so it is preserved.
        assert_eq!(forwarded_lines(b"\n").await, vec![b"\n".to_vec()]);
    }

    #[tokio::test]
    async fn caps_and_discards_overlong_line() {
        // One line longer than the cap, followed by a normal line.
        let mut input = vec![b'a'; MAX_LOG_LINE_BYTES + 4096];
        input.push(b'\n');
        input.extend_from_slice(b"next\n");

        let lines = read_all_lines(&input).await;
        assert_eq!(lines.len(), 2, "over-long line must not be split unbounded");
        // The over-long line is capped: at most MAX_LOG_LINE_BYTES + 1 bytes
        // are buffered, never the full multi-MB line.
        assert!(
            lines[0].len() <= MAX_LOG_LINE_BYTES + 1,
            "buffered {} bytes, expected <= {}",
            lines[0].len(),
            MAX_LOG_LINE_BYTES + 1
        );
        // The remainder of the over-long line is discarded, so the next line
        // is read intact rather than being merged with the overflow.
        assert_eq!(lines[1], b"next\n".to_vec());
    }
}
