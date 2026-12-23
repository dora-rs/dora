use std::{
    ops::{Deref, DerefMut},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
};

use dora_core::{
    build::{BuildLogger, LogLevelOrStdout},
    config::NodeId,
    uhlc,
};
use dora_message::{
    BuildId,
    common::{DaemonId, LogLevel, LogMessage, Timestamped},
    daemon_to_coordinator::{CoordinatorRequest, DaemonEvent},
};
use flume::Sender;
use uuid::Uuid;

use crate::coordinator::{CoordinatorSender, MAX_COORDINATOR_MESSAGE_BYTES, TrySendEventError};

pub fn log_path(working_dir: &Path, dataflow_id: &Uuid, node_id: &NodeId) -> PathBuf {
    let dataflow_dir = working_dir.join("out").join(dataflow_id.to_string());
    dataflow_dir.join(format!("log_{node_id}.jsonl"))
}

/// Path for a rotated log file: `log_<node>.1.jsonl`, `log_<node>.2.jsonl`, etc.
pub fn log_path_rotated(
    working_dir: &Path,
    dataflow_id: &Uuid,
    node_id: &NodeId,
    index: u32,
) -> PathBuf {
    let dataflow_dir = working_dir.join("out").join(dataflow_id.to_string());
    dataflow_dir.join(format!("log_{node_id}.{index}.jsonl"))
}

/// Open a node's current log file for appending, creating it if needed, and
/// return it with its current length.
///
/// A node restarted by its `restart_policy` (or `dora node restart`) is
/// spawned again under the same dataflow id, so the file may already hold the
/// previous incarnation's output — including the panic or traceback that
/// caused the restart. Appending keeps those lines, and returning the length
/// lets the caller count them toward `max_log_size`, so rotation keeps the
/// documented disk bound.
pub async fn open_log_file_for_append(path: &Path) -> std::io::Result<(tokio::fs::File, u64)> {
    let file = tokio::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
        .await?;
    let len = file.metadata().await?.len();
    Ok((file, len))
}

/// Default max rotated files (excluding the current file).
pub const DEFAULT_MAX_ROTATED_FILES: u32 = 5;

/// Rotate log files: current -> .1, .1 -> .2, ... delete oldest beyond max_files.
pub fn rotate_log_files(
    working_dir: &Path,
    dataflow_id: &Uuid,
    node_id: &NodeId,
    max_files: u32,
) -> std::io::Result<()> {
    // Delete the oldest if it exists
    let oldest = log_path_rotated(working_dir, dataflow_id, node_id, max_files);
    if oldest.exists() {
        std::fs::remove_file(&oldest)?;
    }

    // Prune anything above the current limit. Rotation only ever deletes index
    // `max_files`, so lowering `max_rotated_files` between runs of the same
    // dataflow id would otherwise strand every file above the new limit and
    // break the documented `max_log_size * (1 + max_rotated_files)` bound.
    // Indices are contiguous, so stopping at the first gap is sufficient.
    let mut stale = max_files + 1;
    loop {
        let path = log_path_rotated(working_dir, dataflow_id, node_id, stale);
        if !path.exists() {
            break;
        }
        std::fs::remove_file(&path)?;
        stale += 1;
    }

    // Shift .N -> .N+1 (from max_files-1 down to 1)
    for i in (1..max_files).rev() {
        let from = log_path_rotated(working_dir, dataflow_id, node_id, i);
        let to = log_path_rotated(working_dir, dataflow_id, node_id, i + 1);
        if from.exists() {
            std::fs::rename(&from, &to)?;
        }
    }

    // Rename current -> .1 (unless the config asked for zero rotated files)
    let current = log_path(working_dir, dataflow_id, node_id);
    if max_files >= 1 {
        let first = log_path_rotated(working_dir, dataflow_id, node_id, 1);
        if current.exists() {
            std::fs::rename(&current, &first)?;
        }
    } else if current.exists() {
        // max_files == 0: keep no rotated files — drop the current one
        // instead of renaming it to a .1 that would never get cleaned up.
        std::fs::remove_file(&current)?;
    }

    Ok(())
}

pub struct NodeLogger<'a> {
    node_id: NodeId,
    logger: DataflowLogger<'a>,
}

impl NodeLogger<'_> {
    pub fn inner(&self) -> &DataflowLogger<'_> {
        &self.logger
    }

    pub async fn log(
        &mut self,
        level: LogLevel,
        target: Option<String>,
        message: impl Into<String>,
    ) {
        self.logger
            .log(level, Some(self.node_id.clone()), target, message)
            .await
    }

    pub async fn try_clone(&self) -> eyre::Result<NodeLogger<'static>> {
        Ok(NodeLogger {
            node_id: self.node_id.clone(),
            logger: self.logger.try_clone().await?,
        })
    }
}

pub struct DataflowLogger<'a> {
    dataflow_id: Uuid,
    logger: CowMut<'a, DaemonLogger>,
}

impl<'a> DataflowLogger<'a> {
    pub fn for_node(self, node_id: NodeId) -> NodeLogger<'a> {
        NodeLogger {
            node_id,
            logger: self,
        }
    }

    pub fn reborrow(&mut self) -> DataflowLogger<'_> {
        DataflowLogger {
            dataflow_id: self.dataflow_id,
            logger: CowMut::Borrowed(&mut self.logger),
        }
    }

    pub fn inner(&self) -> &DaemonLogger {
        &self.logger
    }

    pub async fn log(
        &mut self,
        level: LogLevel,
        node_id: Option<NodeId>,
        target: Option<String>,
        message: impl Into<String>,
    ) {
        self.logger
            .log(level, Some(self.dataflow_id), node_id, target, message)
            .await
    }

    pub async fn try_clone(&self) -> eyre::Result<DataflowLogger<'static>> {
        Ok(DataflowLogger {
            dataflow_id: self.dataflow_id,
            logger: CowMut::Owned(self.logger.try_clone().await?),
        })
    }
}

pub struct NodeBuildLogger<'a> {
    build_id: BuildId,
    node_id: NodeId,
    logger: CowMut<'a, DaemonLogger>,
}

impl NodeBuildLogger<'_> {
    pub async fn log(
        &mut self,
        level: impl Into<LogLevelOrStdout> + Send,
        message: impl Into<String>,
    ) {
        self.logger
            .log_build(
                self.build_id,
                level.into(),
                None,
                Some(self.node_id.clone()),
                message,
            )
            .await
    }

    pub async fn try_clone_impl(&self) -> eyre::Result<NodeBuildLogger<'static>> {
        Ok(NodeBuildLogger {
            build_id: self.build_id,
            node_id: self.node_id.clone(),
            logger: CowMut::Owned(self.logger.try_clone().await?),
        })
    }
}

impl BuildLogger for NodeBuildLogger<'_> {
    type Clone = NodeBuildLogger<'static>;

    fn log_message(
        &mut self,
        level: impl Into<LogLevelOrStdout> + Send,
        message: impl Into<String> + Send,
    ) -> impl std::future::Future<Output = ()> + Send {
        self.log(level, message)
    }

    fn try_clone(&self) -> impl std::future::Future<Output = eyre::Result<Self::Clone>> + Send {
        self.try_clone_impl()
    }
}

pub struct DaemonLogger {
    daemon_id: DaemonId,
    logger: Logger,
}

impl DaemonLogger {
    pub fn for_dataflow(&mut self, dataflow_id: Uuid) -> DataflowLogger<'_> {
        DataflowLogger {
            dataflow_id,
            logger: CowMut::Borrowed(self),
        }
    }

    pub fn for_node_build(&mut self, build_id: BuildId, node_id: NodeId) -> NodeBuildLogger<'_> {
        NodeBuildLogger {
            build_id,
            node_id,
            logger: CowMut::Borrowed(self),
        }
    }

    pub fn inner(&self) -> &Logger {
        &self.logger
    }

    pub async fn log(
        &mut self,
        level: LogLevel,
        dataflow_id: Option<Uuid>,
        node_id: Option<NodeId>,
        target: Option<String>,
        message: impl Into<String>,
    ) {
        let message = LogMessage {
            build_id: None,
            daemon_id: Some(self.daemon_id.clone()),
            dataflow_id,
            node_id,
            level: level.into(),
            target,
            module_path: None,
            file: None,
            line: None,
            message: message.into(),
            timestamp: self
                .logger
                .clock
                .new_timestamp()
                .get_time()
                .to_system_time()
                .into(),

            fields: None,
        };
        self.logger.log(message).await
    }

    pub async fn log_build(
        &mut self,
        build_id: BuildId,
        level: LogLevelOrStdout,
        target: Option<String>,
        node_id: Option<NodeId>,
        message: impl Into<String>,
    ) {
        let message = LogMessage {
            build_id: Some(build_id),
            daemon_id: Some(self.daemon_id.clone()),
            dataflow_id: None,
            node_id,
            level,
            target,
            module_path: None,
            file: None,
            line: None,
            message: message.into(),
            timestamp: self
                .logger
                .clock
                .new_timestamp()
                .get_time()
                .to_system_time()
                .into(),
            fields: None,
        };
        self.logger.log(message).await
    }

    pub(crate) fn daemon_id(&self) -> &DaemonId {
        &self.daemon_id
    }

    /// Point the shared coordinator log target at a freshly-established
    /// connection. Mutates the `Arc<Mutex<…>>` **in place** rather than swapping
    /// the destination, so every per-node log-forwarding clone captured at spawn
    /// follows the reconnect and emits under the current sender + daemon id
    /// (dora-rs/dora#2029). No-op for non-coordinator destinations.
    pub(crate) fn update_coordinator_target(&self, sender: CoordinatorSender, daemon_id: DaemonId) {
        if let LogDestination::Coordinator { target } = &self.logger.destination
            && let Ok(mut guard) = target.lock()
        {
            guard.sender = Some(sender);
            guard.daemon_id = daemon_id;
        }
    }

    /// Stop forwarding logs over the connection that is being dropped for a
    /// reconnect. A send into the dead writer can wait forever on a half-open
    /// link, and log forwarding happens on the daemon's event loop as well as
    /// in per-node tasks, so during the outage logs fall back to `tracing`
    /// until a new connection is adopted (`update_coordinator_target`)
    /// (dora-rs/dora#4123 review).
    pub(crate) fn detach_coordinator_target(&self) {
        if let LogDestination::Coordinator { target } = &self.logger.destination
            && let Ok(mut guard) = target.lock()
        {
            guard.sender = None;
        }
    }

    /// Whether log forwarding has been detached from its coordinator
    /// connection, that is, whether it would fall back to `tracing`.
    #[cfg(test)]
    pub(crate) fn coordinator_target_is_detached(&self) -> bool {
        match &self.logger.destination {
            LogDestination::Coordinator { target } => target
                .lock()
                .map(|guard| guard.sender.is_none())
                .unwrap_or(false),
            _ => false,
        }
    }

    /// Adopt the daemon id the coordinator assigned on (re)registration. The
    /// coordinator rejects any event whose `daemon_id` differs from the one it
    /// handed out, so log payloads carry the current id after a reconnect
    /// (dora-rs/dora#2029). The validated wire id for coordinator log events
    /// comes from the shared target (`update_coordinator_target`).
    pub(crate) fn set_daemon_id(&mut self, daemon_id: DaemonId) {
        self.logger.daemon_id = daemon_id.clone();
        self.daemon_id = daemon_id;
    }

    pub async fn try_clone(&self) -> eyre::Result<Self> {
        Ok(Self {
            daemon_id: self.daemon_id.clone(),
            logger: self.logger.try_clone().await?,
        })
    }
}

pub struct Logger {
    pub(super) destination: LogDestination,
    pub(super) daemon_id: DaemonId,
    pub(super) clock: Arc<uhlc::HLC>,
}

impl Logger {
    pub fn for_daemon(self, daemon_id: DaemonId) -> DaemonLogger {
        DaemonLogger {
            daemon_id,
            logger: self,
        }
    }

    pub async fn log(&mut self, message: LogMessage) {
        match &mut self.destination {
            LogDestination::Coordinator { target } => {
                // Read the *current* sender + daemon id from the shared target,
                // so a clone captured before a reconnect still forwards over the
                // live connection with the freshly-assigned id (#2029). The guard
                // is confined to this block — it must not span the await below
                // (`MutexGuard` is `!Send`).
                let current = match target.lock() {
                    Ok(t) => t.sender.clone().map(|sender| (sender, t.daemon_id.clone())),
                    Err(_) => None,
                };
                let Some((sender, daemon_id)) = current else {
                    // Detached while reconnecting: don't wait on a writer that
                    // nobody is draining (dora-rs/dora#4123 review).
                    Self::log_to_tracing(message);
                    return;
                };
                let message = Timestamped {
                    inner: CoordinatorRequest::Event {
                        daemon_id,
                        event: DaemonEvent::Log(message),
                    },
                    timestamp: self.clock.new_timestamp(),
                };
                Self::log_to_coordinator(message, &sender)
            }
            LogDestination::Channel { sender } => {
                let _ = sender.send_async(message).await;
            }
            LogDestination::Tracing => Self::log_to_tracing(message),
        }
    }

    /// Emit a log line locally when it cannot be forwarded to the coordinator.
    fn log_to_tracing(message: LogMessage) {
        match message.level {
            LogLevelOrStdout::Stdout => {
                tracing::info!(
                    build_id = ?message.build_id.map(|id| id.to_string()),
                    dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                    node_id = ?message.node_id.map(|id| id.to_string()),
                    target = message.target,
                    module_path = message.module_path,
                    file = message.file,
                    line = message.line,
                    "{}",
                    Indent(&message.message)
                )
            }
            LogLevelOrStdout::LogLevel(level) => match level {
                LogLevel::Error => {
                    tracing::error!(
                        build_id = ?message.build_id.map(|id| id.to_string()),
                        dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                        node_id = ?message.node_id.map(|id| id.to_string()),
                        target = message.target,
                        module_path = message.module_path,
                        file = message.file,
                        line = message.line,
                        "{}",
                        Indent(&message.message)
                    );
                }
                LogLevel::Warn => {
                    tracing::warn!(
                        build_id = ?message.build_id.map(|id| id.to_string()),
                        dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                        node_id = ?message.node_id.map(|id| id.to_string()),
                        target = message.target,
                        module_path = message.module_path,
                        file = message.file,
                        line = message.line,
                        "{}",
                        Indent(&message.message)
                    );
                }
                LogLevel::Info => {
                    tracing::info!(
                        build_id = ?message.build_id.map(|id| id.to_string()),
                        dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                        node_id = ?message.node_id.map(|id| id.to_string()),
                        target = message.target,
                        module_path = message.module_path,
                        file = message.file,
                        line = message.line,
                        "{}",
                        Indent(&message.message)
                    );
                }
                LogLevel::Debug => {
                    tracing::debug!(
                        build_id = ?message.build_id.map(|id| id.to_string()),
                        dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                        node_id = ?message.node_id.map(|id| id.to_string()),
                        target = message.target,
                        module_path = message.module_path,
                        file = message.file,
                        line = message.line,
                        "{}",
                        Indent(&message.message)
                    );
                }
                // Exhaustive on purpose: without an explicit `Trace` arm
                // these messages fell through a `_ => {}` and were
                // silently dropped, while every other level (including
                // `Debug`) was forwarded (#3348). Keeping the match
                // exhaustive also turns any future `log::Level` addition
                // into a compile error here rather than another silent
                // drop.
                LogLevel::Trace => {
                    tracing::trace!(
                        build_id = ?message.build_id.map(|id| id.to_string()),
                        dataflow_id = ?message.dataflow_id.map(|id| id.to_string()),
                        node_id = ?message.node_id.map(|id| id.to_string()),
                        target = message.target,
                        module_path = message.module_path,
                        file = message.file,
                        line = message.line,
                        "{}",
                        Indent(&message.message)
                    );
                }
            },
        }
    }

    pub async fn try_clone(&self) -> eyre::Result<Self> {
        let destination = match &self.destination {
            LogDestination::Coordinator { target } => LogDestination::Coordinator {
                // Clone the `Arc`, NOT the contents: every clone must share the
                // same target so a reconnect update reaches them all (#2029).
                target: target.clone(),
            },
            LogDestination::Channel { sender } => LogDestination::Channel {
                sender: sender.clone(),
            },
            LogDestination::Tracing => LogDestination::Tracing,
        };

        Ok(Self {
            destination,
            daemon_id: self.daemon_id.clone(),
            clock: self.clock.clone(),
        })
    }

    fn log_to_coordinator(
        mut message: Timestamped<CoordinatorRequest>,
        sender: &CoordinatorSender,
    ) {
        let msg = match encode_log_event(&mut message) {
            Ok(msg) => msg,
            Err(err) => {
                tracing::warn!("failed to serialize log message: {err}");
                return;
            }
        };
        if msg.len() > MAX_COORDINATOR_MESSAGE_BYTES - EVENT_ENVELOPE_RESERVE {
            // Too large even after cutting its text: the coordinator would
            // close the daemon connection on it.
            tracing::warn!(
                "not forwarding a {}-byte log message to dora-coordinator: \
                 it exceeds the coordinator's message limit",
                msg.len()
            );
            return;
        }
        match sender.try_send_event(&msg) {
            Ok(()) => (),
            Err(err) => {
                if matches!(err, TrySendEventError::Full) {
                    // The writer is not draining, which is what a half-open
                    // link looks like before the heartbeat notices.
                    tracing::warn!(
                        "not forwarding a log message to dora-coordinator: WS send channel full"
                    );
                } else {
                    tracing::warn!("failed to send log message to dora-coordinator: {err}");
                }
                // Either way the line cannot go out now. Waiting for room
                // would pin the event loop (or a node's log task) on a stalled
                // link, so it stays local instead (dora-rs/dora#4123 review).
                if let CoordinatorRequest::Event {
                    event: DaemonEvent::Log(log),
                    ..
                } = message.inner
                {
                    Self::log_to_tracing(log);
                }
            }
        }
    }
}

/// Room left in a coordinator message for the `daemon_event` envelope that
/// [`CoordinatorSender::send_event`] wraps around the serialized event.
const EVENT_ENVELOPE_RESERVE: usize = 256;

/// Serialize a log event for the coordinator, cutting the end off its text
/// when the event would not fit in one coordinator message.
///
/// A node's output line may be up to 1 MiB, and JSON escaping can double it
/// or more, while the coordinator closes the daemon connection on any
/// message past [`MAX_COORDINATOR_MESSAGE_BYTES`]. When even an empty text
/// would not fit (the excess is elsewhere in the event), the event is left
/// as is and `log_to_coordinator` drops it.
fn encode_log_event(message: &mut Timestamped<CoordinatorRequest>) -> serde_json::Result<Vec<u8>> {
    const BUDGET: usize = MAX_COORDINATOR_MESSAGE_BYTES - EVENT_ENVELOPE_RESERVE;
    const NOTE_RESERVE: usize = 64;

    let msg = serde_json::to_vec(message)?;
    if msg.len() <= BUDGET {
        return Ok(msg);
    }
    let CoordinatorRequest::Event {
        event: DaemonEvent::Log(log),
        ..
    } = &mut message.inner
    else {
        return Ok(msg);
    };
    let text = &mut log.message;
    let text_json: usize = text.chars().map(json_escaped_len).sum();
    let Some(keep_json) = text_json.checked_sub(msg.len() - BUDGET + NOTE_RESERVE) else {
        return Ok(msg);
    };
    let mut used = 0;
    let keep = text
        .char_indices()
        .find(|&(_, c)| {
            used += json_escaped_len(c);
            used > keep_json
        })
        .map_or(text.len(), |(i, _)| i);
    let dropped = text.len() - keep;
    text.truncate(keep);
    text.push_str(&format!(" [... {dropped} bytes truncated]"));
    serde_json::to_vec(message)
}

/// The bytes `serde_json` writes for `c` inside a JSON string.
fn json_escaped_len(c: char) -> usize {
    match c {
        '"' | '\\' | '\u{8}' | '\u{c}' | '\n' | '\r' | '\t' => 2,
        c if c < ' ' => 6,
        c => c.len_utf8(),
    }
}

pub enum LogDestination {
    Coordinator {
        target: Arc<Mutex<CoordinatorLogTarget>>,
    },
    Channel {
        sender: Sender<LogMessage>,
    },
    Tracing,
}

/// The coordinator connection the daemon currently forwards logs over.
///
/// Shared (behind `Arc<Mutex<…>>`) by the daemon's logger and every per-node
/// log-forwarding clone, which capture it at spawn. On a reconnect the daemon
/// swaps the contents **in place** (`update_coordinator_target`), so a
/// surviving node's logs follow the new connection and carry the
/// freshly-assigned daemon id — the coordinator validates that id and would
/// reject a stale one (dora-rs/dora#2029).
pub struct CoordinatorLogTarget {
    /// `None` while the connection is being re-established; log forwarding then
    /// falls back to `tracing` instead of waiting on a dead writer.
    pub sender: Option<CoordinatorSender>,
    pub daemon_id: DaemonId,
}

impl CoordinatorLogTarget {
    pub fn shared(sender: CoordinatorSender, daemon_id: DaemonId) -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            sender: Some(sender),
            daemon_id,
        }))
    }
}

enum CowMut<'a, T> {
    Borrowed(&'a mut T),
    Owned(T),
}

impl<T> Deref for CowMut<'_, T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        match self {
            CowMut::Borrowed(v) => v,
            CowMut::Owned(v) => v,
        }
    }
}

impl<T> DerefMut for CowMut<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        match self {
            CowMut::Borrowed(v) => v,
            CowMut::Owned(v) => v,
        }
    }
}

struct Indent<'a>(&'a str);

impl std::fmt::Display for Indent<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut lines = self.0.lines().peekable();
        while let Some(line) = lines.next() {
            if lines.peek().is_some() {
                writeln!(f, "   {line}")?;
            } else {
                write!(f, "   {line}")?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coordinator::CoordinatorSender;
    use crate::test_tracing::LevelCapture;

    /// #2029 P2: a per-node log-forwarding clone captured at spawn must follow a
    /// later reconnect — after `update_coordinator_target`, the clone emits under
    /// the freshly-assigned daemon id (which the coordinator validates) and the
    /// new sender, instead of the stale ones captured when the node was spawned.
    #[tokio::test]
    async fn coordinator_log_target_update_reaches_spawn_time_clones() {
        let clock = Arc::new(uhlc::HLC::default());
        let id_a = DaemonId::new(Some("daemon-a".to_string()));
        let id_b = DaemonId::new(Some("daemon-b".to_string()));
        let (sender_a, _rx_a) = CoordinatorSender::for_test();
        let (sender_b, _rx_b) = CoordinatorSender::for_test();

        let daemon_logger = Logger {
            destination: LogDestination::Coordinator {
                target: CoordinatorLogTarget::shared(sender_a, id_a.clone()),
            },
            daemon_id: id_a.clone(),
            clock,
        }
        .for_daemon(id_a.clone());

        // The node log task captures a clone at spawn (before any reconnect).
        let node_clone = daemon_logger.try_clone().await.expect("clone logger");

        // Reconnect: the daemon adopts a new id + connection and swaps the
        // shared target in place.
        daemon_logger.update_coordinator_target(sender_b, id_b.clone());

        // The pre-reconnect clone must now read the new id (proves the shared
        // target is what every clone observes).
        let observed = match &node_clone.logger.destination {
            LogDestination::Coordinator { target } => target.lock().unwrap().daemon_id.clone(),
            _ => panic!("expected a coordinator log destination"),
        };
        assert_eq!(
            observed, id_b,
            "node log clone must follow the reconnect, not keep the spawn-time id"
        );
    }

    /// While reconnecting, a log line must not wait for room in a writer
    /// channel that nobody drains: that is what a half-open coordinator link
    /// looks like, and the daemon's event loop would stall behind it
    /// (dora-rs/dora#4123 review).
    #[tokio::test]
    async fn a_detached_coordinator_target_does_not_block_log_forwarding() {
        let clock = Arc::new(uhlc::HLC::default());
        let daemon_id = DaemonId::new(None);
        let (sender, mut rx) = CoordinatorSender::for_test();
        // Fill the writer channel and leave it undrained, so an `await`-based
        // send would have no room left.
        let filler = sender.clone();
        for _ in 0..8 {
            filler.send_event(b"{}").await.expect("room for the fill");
        }

        let mut logger = Logger {
            destination: LogDestination::Coordinator {
                target: CoordinatorLogTarget::shared(sender, daemon_id.clone()),
            },
            daemon_id: daemon_id.clone(),
            clock,
        }
        .for_daemon(daemon_id);

        logger.detach_coordinator_target();
        tokio::time::timeout(
            std::time::Duration::from_millis(100),
            logger.log(LogLevel::Info, None, None, None, "hello"),
        )
        .await
        .expect("log forwarding must not wait for room in the writer channel");

        assert_eq!(
            std::iter::from_fn(|| rx.try_recv().ok()).count(),
            8,
            "a detached connection must not queue anything new"
        );
    }

    /// A stalled writer fills the channel while the connection still looks
    /// alive, before the heartbeat notices. A log line must then be dropped to
    /// `tracing` rather than wait for room that only reconnecting can make:
    /// the send happens on the daemon's event loop, and blocking there stops
    /// the heartbeat from ever reaching its timeout check
    /// (dora-rs/dora#4123 review).
    #[tokio::test]
    async fn a_full_writer_channel_does_not_block_log_forwarding() {
        let clock = Arc::new(uhlc::HLC::default());
        let daemon_id = DaemonId::new(None);
        let (sender, mut rx) = CoordinatorSender::for_test();
        // Fill the writer channel and leave it undrained, as a half-open link
        // does once the coordinator stops reading.
        let filler = sender.clone();
        for _ in 0..8 {
            filler.send_event(b"{}").await.expect("room for the fill");
        }

        let mut logger = Logger {
            destination: LogDestination::Coordinator {
                target: CoordinatorLogTarget::shared(sender, daemon_id.clone()),
            },
            daemon_id: daemon_id.clone(),
            clock,
        }
        .for_daemon(daemon_id);

        tokio::time::timeout(
            std::time::Duration::from_millis(100),
            logger.log(LogLevel::Info, None, None, None, "hello"),
        )
        .await
        .expect("log forwarding must not wait for room in the writer channel");

        assert_eq!(
            std::iter::from_fn(|| rx.try_recv().ok()).count(),
            8,
            "a full channel must drop the line instead of queueing it"
        );
    }

    /// Adopting the next connection points forwarding back at it, so log lines
    /// resume after the outage.
    #[tokio::test]
    async fn adopting_a_connection_after_a_detach_resumes_log_forwarding() {
        let clock = Arc::new(uhlc::HLC::default());
        let daemon_id = DaemonId::new(None);
        let (sender_a, _rx_a) = CoordinatorSender::for_test();
        let mut logger = Logger {
            destination: LogDestination::Coordinator {
                target: CoordinatorLogTarget::shared(sender_a, daemon_id.clone()),
            },
            daemon_id: daemon_id.clone(),
            clock,
        }
        .for_daemon(daemon_id.clone());

        logger.detach_coordinator_target();
        let (sender_b, mut rx_b) = CoordinatorSender::for_test();
        logger.update_coordinator_target(sender_b, daemon_id);

        logger
            .log(LogLevel::Info, None, None, None, "hello after reconnect")
            .await;
        let sent = rx_b.try_recv().expect("the log line must be forwarded");
        assert!(sent.contains("hello after reconnect"), "{sent}");
    }

    fn log_event(text: String) -> Timestamped<CoordinatorRequest> {
        let clock = uhlc::HLC::default();
        Timestamped {
            inner: CoordinatorRequest::Event {
                daemon_id: DaemonId::new(None),
                event: DaemonEvent::Log(LogMessage {
                    build_id: None,
                    dataflow_id: Some(Uuid::nil()),
                    node_id: Some(NodeId::from("node".to_string())),
                    daemon_id: None,
                    level: LogLevelOrStdout::Stdout,
                    target: None,
                    module_path: None,
                    file: None,
                    line: None,
                    message: text,
                    timestamp: chrono::Utc::now(),
                    fields: None,
                }),
            },
            timestamp: clock.new_timestamp(),
        }
    }

    fn forwarded_text(message: &Timestamped<CoordinatorRequest>) -> &str {
        match &message.inner {
            CoordinatorRequest::Event {
                event: DaemonEvent::Log(log),
                ..
            } => &log.message,
            _ => unreachable!(),
        }
    }

    /// A node output line up to the 1 MiB capture cap, or a shorter one that
    /// JSON escaping blows up, must still fit in one coordinator message: the
    /// coordinator closes the daemon connection on a larger one.
    #[tokio::test]
    async fn an_oversized_log_line_is_truncated_to_fit_the_coordinator_limit() {
        for text in [
            "x".repeat(1024 * 1024),
            "\"".repeat(600 * 1024),
            "\u{1}".repeat(300 * 1024),
            "é".repeat(512 * 1024),
        ] {
            let (sender, mut rx) = CoordinatorSender::for_test();
            Logger::log_to_coordinator(log_event(text.clone()), &sender);
            let sent = rx.try_recv().expect("the log line must still be forwarded");
            assert!(
                sent.len() <= MAX_COORDINATOR_MESSAGE_BYTES,
                "{} bytes exceeds the coordinator limit",
                sent.len()
            );

            let mut event = log_event(text.clone());
            encode_log_event(&mut event).unwrap();
            let forwarded = forwarded_text(&event);
            let (kept, note) = forwarded.rsplit_once(" [... ").unwrap();
            assert!(text.starts_with(kept));
            // Only what doesn't fit is cut, however heavily the text escapes.
            assert!(
                sent.len() > MAX_COORDINATOR_MESSAGE_BYTES - 1024,
                "cut more than needed: {} bytes sent",
                sent.len()
            );
            assert_eq!(
                note,
                format!("{} bytes truncated]", text.len() - kept.len())
            );
        }
    }

    #[test]
    fn json_escaped_len_matches_serde_json() {
        for c in [
            'a', 'é', '😀', '"', '\\', '\n', '\t', '\u{1}', '\u{1f}', '\u{7f}', '/',
        ] {
            let encoded = serde_json::to_string(&c.to_string()).unwrap();
            assert_eq!(json_escaped_len(c), encoded.len() - 2, "{c:?}");
        }
    }

    /// When the excess is not in the text, cutting the text cannot help, so
    /// the event is left whole rather than stripped of its message.
    #[test]
    fn a_log_event_too_large_outside_its_text_is_left_unchanged() {
        let mut event = log_event("hello".to_string());
        if let CoordinatorRequest::Event {
            event: DaemonEvent::Log(log),
            ..
        } = &mut event.inner
        {
            log.fields = Some(std::collections::BTreeMap::from([(
                "payload".to_string(),
                "x".repeat(MAX_COORDINATOR_MESSAGE_BYTES),
            )]));
        }
        let encoded = encode_log_event(&mut event).unwrap();
        assert!(encoded.len() > MAX_COORDINATOR_MESSAGE_BYTES);
        assert_eq!(forwarded_text(&event), "hello");
    }

    #[test]
    fn a_log_line_that_fits_is_forwarded_unchanged() {
        let text = "x".repeat(512 * 1024);
        let mut event = log_event(text.clone());
        let encoded = encode_log_event(&mut event).unwrap();
        assert_eq!(forwarded_text(&event), text);
        assert!(encoded.len() < MAX_COORDINATOR_MESSAGE_BYTES);
    }

    #[test]
    fn log_path_format() {
        let dir = Path::new("/tmp/work");
        let uuid = Uuid::nil();
        let node = NodeId::from("sensor".to_string());
        let p = log_path(dir, &uuid, &node);
        assert_eq!(
            p,
            PathBuf::from("/tmp/work/out/00000000-0000-0000-0000-000000000000/log_sensor.jsonl")
        );
    }

    #[test]
    fn log_path_rotated_format() {
        let dir = Path::new("/tmp/work");
        let uuid = Uuid::nil();
        let node = NodeId::from("sensor".to_string());
        let p = log_path_rotated(dir, &uuid, &node, 3);
        assert_eq!(
            p,
            PathBuf::from("/tmp/work/out/00000000-0000-0000-0000-000000000000/log_sensor.3.jsonl")
        );
    }

    #[tokio::test]
    async fn reopening_a_log_file_keeps_the_previous_incarnation() {
        use tokio::io::AsyncWriteExt;

        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("log_n.jsonl");

        let (mut file, len) = open_log_file_for_append(&path).await.unwrap();
        assert_eq!(len, 0);
        file.write_all(b"panicked at main.rs\n").await.unwrap();
        file.flush().await.unwrap();
        drop(file);

        // The respawned incarnation opens the same path.
        let (mut file, len) = open_log_file_for_append(&path).await.unwrap();
        assert_eq!(len, "panicked at main.rs\n".len() as u64);
        file.write_all(b"restarted\n").await.unwrap();
        file.flush().await.unwrap();
        drop(file);

        assert_eq!(
            std::fs::read_to_string(&path).unwrap(),
            "panicked at main.rs\nrestarted\n"
        );
    }

    #[test]
    fn rotate_creates_dot_1_from_current() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        // Create the out/<uuid> directory and current log file
        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();
        let current = log_path(tmp.path(), &uuid, &node);
        std::fs::write(&current, "line1\n").unwrap();

        rotate_log_files(tmp.path(), &uuid, &node, 5).unwrap();

        // Current should be gone, .1 should exist
        assert!(!current.exists());
        let rotated = log_path_rotated(tmp.path(), &uuid, &node, 1);
        assert!(rotated.exists());
        assert_eq!(std::fs::read_to_string(&rotated).unwrap(), "line1\n");
    }

    #[test]
    fn rotate_shifts_existing_files() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();

        // Create current and .1
        std::fs::write(log_path(tmp.path(), &uuid, &node), "current\n").unwrap();
        std::fs::write(log_path_rotated(tmp.path(), &uuid, &node, 1), "old1\n").unwrap();

        rotate_log_files(tmp.path(), &uuid, &node, 5).unwrap();

        // .1 should be old current, .2 should be old .1
        assert_eq!(
            std::fs::read_to_string(log_path_rotated(tmp.path(), &uuid, &node, 1)).unwrap(),
            "current\n"
        );
        assert_eq!(
            std::fs::read_to_string(log_path_rotated(tmp.path(), &uuid, &node, 2)).unwrap(),
            "old1\n"
        );
    }

    #[test]
    fn rotate_deletes_oldest_beyond_max() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();

        let max = 2;
        // Create current, .1, .2 (at max)
        std::fs::write(log_path(tmp.path(), &uuid, &node), "current\n").unwrap();
        std::fs::write(log_path_rotated(tmp.path(), &uuid, &node, 1), "old1\n").unwrap();
        std::fs::write(log_path_rotated(tmp.path(), &uuid, &node, 2), "old2\n").unwrap();

        rotate_log_files(tmp.path(), &uuid, &node, max).unwrap();

        // .2 (the max) should now be what was .1, old .2 is deleted
        assert!(!log_path(tmp.path(), &uuid, &node).exists());
        assert_eq!(
            std::fs::read_to_string(log_path_rotated(tmp.path(), &uuid, &node, 1)).unwrap(),
            "current\n"
        );
        assert_eq!(
            std::fs::read_to_string(log_path_rotated(tmp.path(), &uuid, &node, 2)).unwrap(),
            "old1\n"
        );
    }

    #[test]
    fn rotate_keeps_no_files_when_max_zero() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();
        let current = log_path(tmp.path(), &uuid, &node);
        std::fs::write(&current, "line1\n").unwrap();

        rotate_log_files(tmp.path(), &uuid, &node, 0).unwrap();

        // max_rotated_files: 0 means "keep no rotated files" — the current
        // log must be gone, and no .1 should have been created in its place.
        assert!(!current.exists());
        let rotated = log_path_rotated(tmp.path(), &uuid, &node, 1);
        assert!(!rotated.exists());
    }

    #[test]
    fn rotate_prunes_down_to_a_lowered_limit() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();

        // A directory previously rotated under `max_rotated_files: 5`.
        std::fs::write(log_path(tmp.path(), &uuid, &node), "current\n").unwrap();
        for i in 1..=5 {
            std::fs::write(log_path_rotated(tmp.path(), &uuid, &node, i), "old\n").unwrap();
        }

        rotate_log_files(tmp.path(), &uuid, &node, 2).unwrap();

        // The documented bound is `max_log_size * (1 + max_rotated_files)`, so
        // files above the new limit must not be stranded.
        assert!(log_path_rotated(tmp.path(), &uuid, &node, 1).exists());
        assert!(log_path_rotated(tmp.path(), &uuid, &node, 2).exists());
        for i in 3..=5 {
            assert!(
                !log_path_rotated(tmp.path(), &uuid, &node, i).exists(),
                ".{i} should have been pruned"
            );
        }
    }

    #[test]
    fn rotate_at_zero_prunes_files_left_by_an_earlier_limit() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();

        std::fs::write(log_path(tmp.path(), &uuid, &node), "current\n").unwrap();
        for i in 1..=3 {
            std::fs::write(log_path_rotated(tmp.path(), &uuid, &node, i), "old\n").unwrap();
        }

        rotate_log_files(tmp.path(), &uuid, &node, 0).unwrap();

        // "keep no rotated files" has to mean none, including any left by an
        // earlier non-zero configuration.
        assert!(!log_path(tmp.path(), &uuid, &node).exists());
        for i in 1..=3 {
            assert!(
                !log_path_rotated(tmp.path(), &uuid, &node, i).exists(),
                ".{i} should have been pruned"
            );
        }
    }

    #[test]
    fn rotate_noop_when_no_files() {
        let tmp = tempfile::tempdir().unwrap();
        let uuid = Uuid::nil();
        let node = NodeId::from("n".to_string());

        let dataflow_dir = tmp.path().join("out").join(uuid.to_string());
        std::fs::create_dir_all(&dataflow_dir).unwrap();

        // Should not error even with no files
        rotate_log_files(tmp.path(), &uuid, &node, 5).unwrap();
    }

    #[test]
    fn indent_preserves_newlines_between_lines() {
        let out = Indent("line1\nline2\nline3").to_string();
        // No trailing newline: tracing adds its own per-event newline.
        assert_eq!(out, "   line1\n   line2\n   line3");
    }

    #[test]
    fn indent_single_line_no_trailing_newline() {
        let out = Indent("hello").to_string();
        // No trailing newline: tracing adds its own per-event newline.
        assert_eq!(out, "   hello");
    }

    #[test]
    fn indent_empty_string_produces_empty() {
        let out = Indent("").to_string();
        assert_eq!(out, "");
    }

    fn log_message_at(level: LogLevel, message: &str) -> LogMessage {
        LogMessage {
            build_id: None,
            dataflow_id: None,
            node_id: None,
            daemon_id: None,
            level: LogLevelOrStdout::LogLevel(level),
            target: None,
            module_path: None,
            file: None,
            line: None,
            message: message.to_string(),
            timestamp: chrono::Utc::now(),
            fields: None,
        }
    }

    /// Regression for #3348: the `Tracing` destination forwarded every level
    /// except `Trace`, which fell through a `_ => {}` wildcard and was silently
    /// dropped. Assert that a `Trace` message now reaches `tracing::trace!`,
    /// just like `Debug` and above.
    #[test]
    fn tracing_destination_forwards_trace_level() {
        let capture = LevelCapture::new();
        let rt = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();

        tracing::subscriber::with_default(capture.clone(), || {
            rt.block_on(async {
                let mut logger = Logger {
                    destination: LogDestination::Tracing,
                    daemon_id: DaemonId::new(None),
                    clock: Arc::new(uhlc::HLC::default()),
                };
                logger
                    .log(log_message_at(LogLevel::Trace, "trace line"))
                    .await;
                logger
                    .log(log_message_at(LogLevel::Debug, "debug line"))
                    .await;
            });
        });

        let levels = capture.levels.lock().unwrap();
        assert!(
            levels.contains(&tracing::Level::TRACE),
            "Trace-level message must be forwarded, got {levels:?}"
        );
        assert!(
            levels.contains(&tracing::Level::DEBUG),
            "Debug-level message must be forwarded, got {levels:?}"
        );
    }
}
