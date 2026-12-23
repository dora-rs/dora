use core::fmt;
use std::{borrow::Cow, collections::BTreeMap};

use aligned_vec::{AVec, ConstAlign};
use chrono::{DateTime, Utc};
use eyre::Context as _;
use serde::Deserialize;
use uuid::Uuid;

use crate::{BuildId, DataflowId, daemon_to_daemon::InterDaemonEvent, id::NodeId};

pub use log::Level as LogLevel;

/// [`LogMessage::fields`] key of the notice the coordinator sends a log
/// reader that fell behind; the value is how many lines it missed. Clients
/// show such a notice even when they filter the stream by node or pattern.
pub const DROPPED_LOG_LINES_FIELD: &str = "dora_dropped_log_lines";

/// A single log record delivered to `dora/logs` subscribers.
///
/// One of these is produced for every captured log line — a `tracing` event
/// from a dora component or a line a node wrote to stdout/stderr — and carries
/// both the message and the routing/provenance context a log consumer needs to
/// attribute it (which dataflow, node, and daemon it came from).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize, PartialEq)]
#[must_use]
pub struct LogMessage {
    /// The build this record belongs to, when it originated during a build.
    pub build_id: Option<BuildId>,
    /// The dataflow the emitting component was part of, if any.
    pub dataflow_id: Option<DataflowId>,
    /// The node that emitted the record, if it came from a node.
    pub node_id: Option<NodeId>,
    /// The daemon that captured and forwarded the record.
    pub daemon_id: Option<DaemonId>,
    /// The severity, or [`LogLevelOrStdout::Stdout`] for a captured stdout line.
    pub level: LogLevelOrStdout,
    /// The `tracing` target (typically the emitting module path), when known.
    pub target: Option<String>,
    /// Source module path of the emitting code, when known.
    pub module_path: Option<String>,
    /// Source file of the emitting code, when known.
    pub file: Option<String>,
    /// Line within [`file`](Self::file) of the emitting code, when known.
    pub line: Option<u32>,
    /// The log text itself.
    pub message: String,
    /// When the record was produced.
    pub timestamp: DateTime<Utc>,
    /// Structured key/value fields attached to a `tracing` event, if any.
    pub fields: Option<BTreeMap<String, String>>,
}

#[derive(Deserialize)]
pub struct LogMessageHelper {
    build_id: Option<BuildId>,
    dataflow_id: Option<DataflowId>,
    node_id: Option<NodeId>,
    daemon_id: Option<DaemonId>,
    level: LogLevelOrStdout,
    target: Option<String>,
    module_path: Option<String>,
    file: Option<String>,
    line: Option<u32>,
    message: Option<String>,
    timestamp: DateTime<Utc>,
    #[serde(default, deserialize_with = "deserialize_stringified_fields")]
    fields: Option<BTreeMap<String, String>>,
}

/// Read a `tracing` JSON `fields` object, turning every non-string value into
/// its JSON text.
///
/// `tracing-subscriber`'s JSON formatter writes a numeric or boolean field
/// (`info!(frame = 42, "got frame")`) as a JSON number or bool, not a string.
/// Requiring strings here made the whole line fail to parse, so the daemon
/// fell back to treating it as raw `stdout` text — which loses its level and
/// drops it entirely under any `min_log_level` or `dora/logs/<level>` filter.
fn deserialize_stringified_fields<'de, D>(
    deserializer: D,
) -> Result<Option<BTreeMap<String, String>>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let fields = Option::<BTreeMap<String, serde_json::Value>>::deserialize(deserializer)?;
    Ok(fields.map(|fields| {
        fields
            .into_iter()
            .map(|(key, value)| {
                let value = match value {
                    serde_json::Value::String(s) => s,
                    other => other.to_string(),
                };
                (key, value)
            })
            .collect()
    }))
}

impl From<LogMessageHelper> for LogMessage {
    fn from(helper: LogMessageHelper) -> Self {
        let fields = helper.fields.as_ref();
        // Use `or_else` throughout so each fallback (a `BTreeMap` lookup plus a
        // `String` clone, and sometimes a parse) is computed only when the
        // typed field is absent. `or` would evaluate every fallback eagerly and
        // discard it whenever the typed field is already `Some`.
        LogMessage {
            build_id: helper.build_id.or_else(|| {
                fields
                    .and_then(|f| f.get("build_id").cloned())
                    .and_then(|id| BuildId::from_display_str(&id))
            }),
            dataflow_id: helper.dataflow_id.or_else(|| {
                fields
                    .and_then(|f| f.get("dataflow_id").cloned())
                    .and_then(|id| Uuid::parse_str(&id).ok())
            }),
            node_id: helper.node_id.or_else(|| {
                fields
                    .and_then(|f| f.get("node_id").cloned())
                    .and_then(|id| id.parse::<NodeId>().ok())
            }),
            daemon_id: helper.daemon_id.or_else(|| {
                fields
                    .and_then(|f| f.get("daemon_id").cloned())
                    .and_then(|id| DaemonId::from_display_str(&id))
            }),
            level: helper.level,
            target: helper
                .target
                .or_else(|| fields.and_then(|f| f.get("target").cloned())),
            module_path: helper
                .module_path
                .or_else(|| fields.and_then(|f| f.get("module_path").cloned())),
            file: helper
                .file
                .or_else(|| fields.and_then(|f| f.get("file").cloned())),
            line: helper.line.or_else(|| {
                fields
                    .and_then(|f| f.get("line").cloned())
                    .and_then(|s| s.parse().ok())
            }),
            message: helper
                .message
                .or_else(|| fields.and_then(|f| f.get("message").cloned()))
                .unwrap_or_default(),
            fields: helper.fields,
            timestamp: helper.timestamp,
        }
    }
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "UPPERCASE")]
pub enum LogLevelOrStdout {
    #[serde(rename = "stdout")]
    Stdout,
    #[serde(untagged)]
    LogLevel(LogLevel),
}

impl LogLevelOrStdout {
    /// Returns true if a message at this level passes the given minimum level filter.
    ///
    /// `Stdout` is treated as a distinct channel rather than a severity, so it
    /// does not participate in the `Error < Warn < Info < Debug < Trace`
    /// ordering (where `Error` is the most severe and `Trace` the least):
    ///
    /// - A `Stdout` message passes only a `Stdout` filter; it is never
    ///   delivered to a severity filter.
    /// - A `LogLevel` message always passes a `Stdout` filter (the most
    ///   permissive), and passes a `LogLevel` filter `min` when its severity is
    ///   at least as severe as `min` (`msg <= min` in log-crate ordering).
    ///
    /// ```
    /// use dora_message::common::{LogLevel, LogLevelOrStdout};
    ///
    /// let stdout = LogLevelOrStdout::Stdout;
    /// let info = LogLevelOrStdout::LogLevel(LogLevel::Info);
    /// let error = LogLevelOrStdout::LogLevel(LogLevel::Error);
    ///
    /// // Severity: `Error` is more severe than `Info`, so it passes an `Info` filter...
    /// assert!(error.passes(&info));
    /// // ...while a less severe message is filtered out.
    /// assert!(!info.passes(&error));
    /// // A message passes a filter at its own level.
    /// assert!(info.passes(&info));
    ///
    /// // A `LogLevel` message always passes the (most permissive) `Stdout` filter,
    /// // but a `Stdout` message passes only a `Stdout` filter, never a severity one.
    /// assert!(info.passes(&stdout));
    /// assert!(stdout.passes(&stdout));
    /// assert!(!stdout.passes(&info));
    /// ```
    pub fn passes(&self, min: &LogLevelOrStdout) -> bool {
        match (self, min) {
            (LogLevelOrStdout::Stdout, LogLevelOrStdout::Stdout) => true,
            (LogLevelOrStdout::Stdout, _) => false,
            (LogLevelOrStdout::LogLevel(_), LogLevelOrStdout::Stdout) => true,
            (LogLevelOrStdout::LogLevel(msg), LogLevelOrStdout::LogLevel(max)) => msg <= max,
        }
    }
}

impl std::str::FromStr for LogLevelOrStdout {
    type Err = String;

    /// Parses `error`, `warn`, `info`, `debug`, `trace` or `stdout`, ignoring
    /// ASCII case. This is the one grammar for a log level the user writes: the
    /// descriptor's `min_log_level`, the CLI's `--log-level` / `--level` flags
    /// and the `logs/<level>` subscription filter all go through it.
    ///
    /// ```
    /// use dora_message::common::{LogLevel, LogLevelOrStdout};
    ///
    /// assert_eq!("INFO".parse(), Ok(LogLevelOrStdout::LogLevel(LogLevel::Info)));
    /// assert_eq!("stdout".parse(), Ok(LogLevelOrStdout::Stdout));
    ///
    /// let err = "verbose".parse::<LogLevelOrStdout>().unwrap_err();
    /// assert!(err.contains("'verbose'") && err.contains("stdout"));
    /// // `off` is a filter, not a level a message can have.
    /// assert!("off".parse::<LogLevelOrStdout>().is_err());
    /// ```
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if s.eq_ignore_ascii_case("stdout") {
            return Ok(Self::Stdout);
        }
        // `log::Level`'s own parser: the five severities, ASCII case-insensitive.
        s.parse().map(Self::LogLevel).map_err(|_| {
            format!(
                "invalid log level '{s}', expected one of: error, warn, info, debug, trace, stdout"
            )
        })
    }
}

impl From<LogLevel> for LogLevelOrStdout {
    fn from(level: LogLevel) -> Self {
        Self::LogLevel(level)
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct NodeError {
    pub timestamp: uhlc::Timestamp,
    pub cause: NodeErrorCause,
    pub exit_status: NodeExitStatus,
}

impl std::fmt::Display for NodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let NodeErrorCause::FailedToSpawn(err) = &self.cause {
            return write!(f, "failed to spawn node: {err}");
        }
        match &self.exit_status {
            NodeExitStatus::Success => write!(f, "<success>"),
            NodeExitStatus::IoError(err) => write!(f, "I/O error while reading exit status: {err}"),
            NodeExitStatus::ExitCode(code) => write!(f, "exited with code {code}"),
            NodeExitStatus::Signal(signal) => {
                let signal_str: Cow<_> = match signal {
                    1 => "SIGHUP".into(),
                    2 => "SIGINT".into(),
                    3 => "SIGQUIT".into(),
                    4 => "SIGILL".into(),
                    6 => "SIGABRT".into(),
                    8 => "SIGFPE".into(),
                    9 => "SIGKILL".into(),
                    11 => "SIGSEGV".into(),
                    13 => "SIGPIPE".into(),
                    14 => "SIGALRM".into(),
                    15 => "SIGTERM".into(),
                    22 => "SIGTTOU".into(),
                    23 => "SIGURG".into(),
                    other => other.to_string().into(),
                };
                if matches!(self.cause, NodeErrorCause::GraceDuration) {
                    write!(
                        f,
                        "node was killed by dora because it didn't react to a stop message in time ({signal_str})"
                    )
                } else {
                    write!(f, "exited because of signal {signal_str}")
                }
            }
            NodeExitStatus::Unknown => write!(f, "unknown exit status"),
        }?;

        match &self.cause {
            NodeErrorCause::GraceDuration => {} // handled above
            NodeErrorCause::Cascading { caused_by_node } => write!(
                f,
                ". This error occurred because node `{caused_by_node}` exited before connecting to dora."
            )?,
            // Rendered by the early return at the top of this function. Render
            // it here too rather than `unreachable!()`: a `Display` impl must
            // never panic (it runs implicitly on every log/`to_string()` of a
            // `NodeError`, including on shutdown paths), and nothing structural
            // ties this arm to that distant early return.
            NodeErrorCause::FailedToSpawn(err) => write!(f, "failed to spawn node: {err}")?,
            NodeErrorCause::Other { stderr } if stderr.is_empty() => {}
            NodeErrorCause::Other { stderr } => {
                let line: &str = "---------------------------------------------------------------------------------\n";
                let stderr = stderr.trim_end();
                write!(f, " with stderr output:\n{line}{stderr}\n{line}")?
            }
        }

        Ok(())
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub enum NodeErrorCause {
    /// Node was killed because it didn't react to a stop message in time.
    GraceDuration,
    /// Node failed because another node failed before,
    Cascading {
        caused_by_node: NodeId,
    },
    FailedToSpawn(String),
    Other {
        stderr: String,
    },
}

/// How a node process ended.
///
/// Built from the node process's [`ExitStatus`](std::process::ExitStatus) (see
/// the [`From`] impl), so it distinguishes a clean exit, a non-zero exit code,
/// a killing signal (Unix), and the case where the daemon could not even wait
/// on the process ([`IoError`](Self::IoError)).
#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub enum NodeExitStatus {
    /// The process exited successfully (exit code 0).
    Success,
    /// The daemon failed to launch or wait on the process.
    IoError(String),
    /// The process exited with this non-zero code.
    ExitCode(i32),
    /// The process was terminated by this signal (Unix only).
    Signal(i32),
    /// The process ended in a way that is neither a code nor a signal.
    Unknown,
}

impl NodeExitStatus {
    /// Whether the node exited cleanly (i.e. this is [`Success`](Self::Success)).
    ///
    /// ```
    /// use dora_message::common::NodeExitStatus;
    ///
    /// assert!(NodeExitStatus::Success.is_success());
    /// assert!(!NodeExitStatus::ExitCode(1).is_success());
    /// ```
    pub fn is_success(&self) -> bool {
        matches!(self, NodeExitStatus::Success)
    }
}

impl From<Result<std::process::ExitStatus, std::io::Error>> for NodeExitStatus {
    fn from(result: Result<std::process::ExitStatus, std::io::Error>) -> Self {
        match result {
            Ok(status) => {
                if status.success() {
                    NodeExitStatus::Success
                } else if let Some(code) = status.code() {
                    Self::ExitCode(code)
                } else {
                    #[cfg(unix)]
                    {
                        use std::os::unix::process::ExitStatusExt;
                        if let Some(signal) = status.signal() {
                            return Self::Signal(signal);
                        }
                    }
                    Self::Unknown
                }
            }
            Err(err) => Self::IoError(err.to_string()),
        }
    }
}

/// A message paired with the hybrid-logical-clock time it was created at.
///
/// This is the envelope for the messages dora components
/// exchange (node ↔ daemon, daemon ↔ daemon, coordinator ↔ daemon), so a
/// receiver can order events causally across machines.
///
/// ```
/// use dora_message::common::Timestamped;
///
/// let clock = dora_message::uhlc::HLC::default();
/// let sent = Timestamped { inner: 7u32, timestamp: clock.new_timestamp() };
/// let bytes = dora_message::encode(&sent).unwrap();
/// let received: Timestamped<u32> = dora_message::decode(&bytes).unwrap();
/// assert_eq!(received.inner, 7);
/// assert_eq!(received.timestamp, sent.timestamp);
/// ```
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Timestamped<T> {
    /// The wrapped message.
    pub inner: T,
    /// When the sender created the message, on its hybrid logical clock.
    pub timestamp: uhlc::Timestamp,
}

impl Timestamped<InterDaemonEvent> {
    /// Encode this event for the zenoh data plane and `dora record` files.
    pub fn serialize(&self) -> eyre::Result<Vec<u8>> {
        crate::encode_presized(self, self.inner.encode_size_hint())
            .wrap_err("failed to serialize timestamped message")
    }

    pub fn deserialize_inter_daemon_event(bytes: &[u8]) -> eyre::Result<Self> {
        crate::decode(bytes).wrap_err("failed to deserialize InterDaemonEvent")
    }
}

pub type SharedMemoryId = String;

/// The payload bytes of an output sent over the daemon's TCP path.
///
/// The buffer is 128-byte aligned, and stays so after a round-trip through
/// [`encode`](crate::encode) / [`decode`](crate::decode), so a receiver can
/// read Arrow data out of it in place. `Debug` prints only the length,
/// never the bytes.
///
/// ```
/// use dora_message::aligned_vec::{AVec, ConstAlign};
/// use dora_message::common::DataMessage;
///
/// let msg = DataMessage::Vec(AVec::<u8, ConstAlign<128>>::from_slice(128, &[1, 2, 3]));
/// assert_eq!(msg.len(), 3);
///
/// let back: DataMessage = dora_message::decode(&dora_message::encode(&msg).unwrap()).unwrap();
/// let DataMessage::Vec(bytes) = &back;
/// assert_eq!(bytes.as_slice(), &[1, 2, 3]);
/// assert_eq!(bytes.as_ptr() as usize % 128, 0);
/// assert_eq!(format!("{back:?}"), "Vec { len: 3, .. }");
/// ```
#[derive(serde::Serialize, serde::Deserialize, Clone)]
pub enum DataMessage {
    /// A heap buffer holding the payload bytes, 128-byte aligned.
    Vec(#[serde(with = "crate::bulk_bytes")] AVec<u8, ConstAlign<128>>),
}

impl DataMessage {
    /// Byte length of the carried payload.
    pub fn len(&self) -> usize {
        match self {
            Self::Vec(v) => v.len(),
        }
    }

    /// Whether the carried payload is empty (zero bytes).
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl fmt::Debug for DataMessage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Vec(_) => f
                .debug_struct("Vec")
                .field("len", &self.len())
                .finish_non_exhaustive(),
        }
    }
}

/// Identity of a running daemon: an optional operator-supplied machine id
/// paired with a per-process time-ordered UUIDv7.
///
/// The machine id (typically a hostname) makes the [`Display`](std::fmt::Display)
/// form human-readable and lets the coordinator route by machine, while the UUID
/// keeps the id unique even when two daemons share a machine id (or none is set).
/// The `Display` form is `"{machine_id}-{uuid}"`, or a bare `"{uuid}"` when there
/// is no machine id; [`from_display_str`](Self::from_display_str) is its inverse.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub struct DaemonId {
    machine_id: Option<String>,
    uuid: Uuid,
}

impl DaemonId {
    /// Create a fresh daemon id for the given machine, assigning a new
    /// time-ordered UUIDv7. Pass `None` when no machine id is configured.
    pub fn new(machine_id: Option<String>) -> Self {
        DaemonId {
            machine_id,
            uuid: Uuid::now_v7(),
        }
    }

    /// Whether this daemon was created with exactly the given machine id.
    ///
    /// Always `false` for a daemon created without a machine id.
    pub fn matches_machine_id(&self, machine_id: &str) -> bool {
        self.machine_id
            .as_ref()
            .map(|id| id == machine_id)
            .unwrap_or_default()
    }

    /// The machine id this daemon was created with, or `None` if none was set.
    pub fn machine_id(&self) -> Option<&str> {
        self.machine_id.as_deref()
    }

    /// Reverse of [`Display`](std::fmt::Display): parse `"{machine_id}-{uuid}"`, or a bare
    /// `"{uuid}"` when there is no machine id.
    ///
    /// Both the machine id (hostnames) and the canonical UUID contain `-`, so
    /// splitting on a hyphen drops or corrupts a hyphenated machine id. Split
    /// off the fixed-width 36-char canonical UUID suffix instead
    /// (dora-rs/dora#2027).
    ///
    /// Expects exact `Display` output (no surrounding whitespace). The
    /// machine-id path requires the canonical 36-char UUID suffix that
    /// `Display` emits; the bare path accepts any form `Uuid::parse_str`
    /// recognizes (canonical / simple / urn / braced).
    ///
    /// ```
    /// use dora_message::common::DaemonId;
    ///
    /// // A hyphenated machine id round-trips through `Display` (dora-rs/dora#2027)...
    /// let id = DaemonId::new(Some("my-host".to_string()));
    /// assert_eq!(DaemonId::from_display_str(&id.to_string()), Some(id.clone()));
    /// assert_eq!(id.machine_id(), Some("my-host"));
    /// assert!(id.matches_machine_id("my-host"));
    ///
    /// // ...as does a daemon with no machine id (a bare UUID).
    /// let anon = DaemonId::new(None);
    /// assert_eq!(DaemonId::from_display_str(&anon.to_string()), Some(anon.clone()));
    /// assert_eq!(anon.machine_id(), None);
    ///
    /// // Garbage does not parse to a bogus id.
    /// assert_eq!(DaemonId::from_display_str("not-a-daemon-id"), None);
    /// ```
    pub fn from_display_str(s: &str) -> Option<Self> {
        // No machine id: the whole string is the UUID.
        if let Ok(uuid) = Uuid::parse_str(s) {
            return Some(DaemonId {
                machine_id: None,
                uuid,
            });
        }
        // `Display` writes the UUID via `{}` (canonical 36-char hyphenated
        // form), preceded by `"{machine_id}-"`.
        const UUID_LEN: usize = 36;
        let split = s.len().checked_sub(UUID_LEN)?;
        let uuid = Uuid::parse_str(s.get(split..)?).ok()?;
        let machine_id = s.get(..split)?.strip_suffix('-')?;
        Some(DaemonId {
            machine_id: Some(machine_id.to_string()),
            uuid,
        })
    }
}

impl std::fmt::Display for DaemonId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(id) = &self.machine_id {
            write!(f, "{id}-")?;
        }
        write!(f, "{}", self.uuid)
    }
}

#[derive(Debug, serde::Deserialize, serde::Serialize, Clone, PartialEq, Eq)]
pub struct GitSource {
    pub repo: String,
    pub commit_hash: String,
    /// Subdirectory of the repository the node lives in (monorepo support).
    /// Build, env preparation, and spawn are rooted at `<clone>/<subdir>`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subdir: Option<String>,
    /// Hub provenance marker. Set when this git source was desugared from a
    /// `hub:` reference — it tells the daemon to use confined path
    /// resolution (no ambient `$PATH` fallback) for the node, and feeds the
    /// lockfile and `dora hub` commands.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hub: Option<HubProvenance>,
}

/// Identity of the hub package a git source was resolved from.
#[derive(Debug, serde::Deserialize, serde::Serialize, Clone, PartialEq, Eq)]
pub struct HubProvenance {
    /// Index key (`namespace/name`).
    pub name: String,
    /// Resolved version.
    pub version: String,
    /// Digest of the index entry's manifest at lock time. The commit hash pins
    /// the *source tree*, but the entrypoint, build command, and typed contract
    /// (inputs/outputs/types) all live in the (mutable) index entry — so a
    /// rewritten entry could change any of them for an already-pinned version.
    /// `--locked` hard-errors if this digest no longer matches. `Option` for
    /// back-compat with lockfiles written before this field existed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manifest_digest: Option<String>,
}

/// Lockfile pin for a `hub:` node resolved to a prebuilt binary artifact
/// (spec §8.2). Mirrors [`GitSource`] for the binary source form: the
/// `url`+`sha256` pin the bytes (re-verified on download), and `hub` records
/// the package/version/manifest provenance for `--locked` tamper detection.
#[derive(Debug, serde::Deserialize, serde::Serialize, Clone, PartialEq, Eq)]
pub struct BinaryPin {
    /// Platform the artifact was selected for at lock time (`<os>-<arch>`).
    pub platform: String,
    /// Download URL of the prebuilt artifact.
    pub url: String,
    /// SHA-256 the download must match.
    pub sha256: String,
    /// Hub provenance (index key, version, manifest digest).
    pub hub: HubProvenance,
}

// Test roundtrip serialization of LogMessage
#[cfg(test)]
mod tests {
    use super::*;

    fn node_error_with_signal(signal: i32) -> NodeError {
        NodeError {
            timestamp: uhlc::HLC::default().new_timestamp(),
            cause: NodeErrorCause::Other {
                stderr: String::new(),
            },
            exit_status: NodeExitStatus::Signal(signal),
        }
    }

    #[test]
    fn node_error_signal_display_uses_linux_signal_names() {
        for (signal, name) in [(6, "SIGABRT"), (22, "SIGTTOU"), (23, "SIGURG")] {
            assert_eq!(
                node_error_with_signal(signal).to_string(),
                format!("exited because of signal {name}")
            );
        }
    }

    #[test]
    fn node_error_signal_display_falls_back_to_signal_number() {
        assert_eq!(
            node_error_with_signal(40).to_string(),
            "exited because of signal 40"
        );
    }

    #[test]
    fn test_log_message_serialization() {
        let log_message = LogMessage {
            build_id: Some(BuildId(Uuid::new_v4())),
            dataflow_id: Some(DataflowId::from(Uuid::new_v4())),
            node_id: Some(NodeId("node-1".to_string())),
            daemon_id: Some(DaemonId::new(Some("machine-1".to_string()))),
            level: LogLevelOrStdout::LogLevel(LogLevel::Info),
            target: Some("target".to_string()),
            module_path: Some("module::path".to_string()),
            file: Some("file.rs".to_string()),
            line: Some(42),
            message: "This is a log message".to_string(),
            timestamp: Utc::now(),
            fields: Some(BTreeMap::from([("key".to_string(), "value".to_string())])),
        };
        let serialized = serde_yaml::to_string(&log_message).unwrap();
        let deserialized: LogMessageHelper = serde_yaml::from_str(&serialized).unwrap();
        assert_eq!(log_message, LogMessage::from(deserialized));
    }

    /// A `tracing` JSON line whose structured fields include numbers or bools
    /// must still parse, keeping its level, instead of falling back to raw
    /// `stdout` text that a level filter then drops.
    #[test]
    fn log_line_with_non_string_fields_keeps_its_level() {
        let line = r#"{"timestamp":"2024-01-01T00:00:00Z","level":"INFO","fields":{"message":"got frame","frame":42,"ok":true,"ratio":0.5,"tag":null},"target":"node"}"#;
        let helper: LogMessageHelper = serde_json::from_str(line).unwrap();
        let message = LogMessage::from(helper);
        assert_eq!(message.level, LogLevelOrStdout::LogLevel(LogLevel::Info));
        assert_eq!(message.message, "got frame");
        let fields = message.fields.unwrap();
        assert_eq!(fields["frame"], "42");
        assert_eq!(fields["ok"], "true");
        assert_eq!(fields["ratio"], "0.5");
        assert_eq!(fields["tag"], "null");
    }

    /// A line without a `fields` key still parses, with no fields.
    #[test]
    fn log_line_without_fields_parses() {
        let line = r#"{"timestamp":"2024-01-01T00:00:00Z","level":"WARN","message":"m"}"#;
        let helper: LogMessageHelper = serde_json::from_str(line).unwrap();
        assert!(LogMessage::from(helper).fields.is_none());
    }

    #[test]
    fn stdout_passes_stdout_filter() {
        let stdout = LogLevelOrStdout::Stdout;
        assert!(stdout.passes(&LogLevelOrStdout::Stdout));
    }

    /// A `node_id` recovered from the untrusted `fields` map must go through
    /// `NodeId` validation. It was previously wrapped via the raw tuple
    /// constructor (`.map(NodeId)`), bypassing `validate_node_id` and yielding
    /// a `NodeId` that could contain `/` or dot-segments -- the very
    /// path-traversal characters the newtype exists to forbid. Every other
    /// field recovered here (`build_id`, `dataflow_id`, `daemon_id`) already
    /// parses defensively; `node_id` was the odd one out.
    #[test]
    fn node_id_recovered_from_fields_is_validated() {
        let make = |node_id: &str| LogMessageHelper {
            build_id: None,
            dataflow_id: None,
            node_id: None,
            daemon_id: None,
            level: LogLevelOrStdout::Stdout,
            target: None,
            module_path: None,
            file: None,
            line: None,
            message: Some("m".to_string()),
            timestamp: Utc::now(),
            fields: Some(BTreeMap::from([(
                "node_id".to_string(),
                node_id.to_string(),
            )])),
        };

        // A valid id is promoted to the typed field.
        assert_eq!(
            LogMessage::from(make("sensor")).node_id,
            Some("sensor".parse().unwrap())
        );

        // Invalid ids (path separator / dot-segment) are rejected rather than
        // silently wrapped into an unvalidated NodeId.
        assert_eq!(LogMessage::from(make("a/b")).node_id, None);
        assert_eq!(LogMessage::from(make("../evil")).node_id, None);
    }

    /// A `build_id` back-filled from the `fields` map must survive a
    /// `Display` round trip. `BuildId`'s `Display` wraps the UUID as
    /// `BuildId(<uuid>)` -- the exact string emitted by the idiomatic
    /// `tracing::info!(build_id = %build_id, ...)` (e.g. the coordinator's
    /// build warnings). Recovery previously used `Uuid::parse_str`, which
    /// rejects that wrapper and silently dropped the id; it now goes through
    /// `BuildId::from_display_str`, matching how `daemon_id` is recovered.
    #[test]
    fn build_id_recovered_from_fields_survives_display_round_trip() {
        let build_id = BuildId(Uuid::new_v4());
        let make = |value: &str| LogMessageHelper {
            build_id: None,
            dataflow_id: None,
            node_id: None,
            daemon_id: None,
            level: LogLevelOrStdout::Stdout,
            target: None,
            module_path: None,
            file: None,
            line: None,
            message: Some("m".to_string()),
            timestamp: Utc::now(),
            fields: Some(BTreeMap::from([(
                "build_id".to_string(),
                value.to_string(),
            )])),
        };

        // The `Display` form (`BuildId(<uuid>)`) is recovered...
        assert_eq!(
            LogMessage::from(make(&build_id.to_string())).build_id,
            Some(build_id)
        );
        // ...and a bare UUID still works, for backward compatibility.
        assert_eq!(
            LogMessage::from(make(&build_id.uuid().to_string())).build_id,
            Some(build_id)
        );
        // Garbage is rejected rather than wrapped into a bogus id.
        assert_eq!(LogMessage::from(make("not-a-build-id")).build_id, None);
    }

    /// #2027: `DaemonId` must survive a `Display` -> `from_display_str` round
    /// trip even when the machine id contains `-` (hostnames do). The old
    /// `splitn(2, '-')` parse split on the first hyphen, which corrupted the
    /// UUID (itself hyphenated) and silently dropped the daemon id.
    #[test]
    fn daemon_id_display_roundtrips_through_parse() {
        let uuid = Uuid::new_v4();
        for machine in [None, Some("host"), Some("my-host"), Some("a-b-c-d")] {
            let id = DaemonId {
                machine_id: machine.map(str::to_string),
                uuid,
            };
            let parsed = DaemonId::from_display_str(&id.to_string())
                .unwrap_or_else(|| panic!("failed to parse {id}"));
            assert_eq!(parsed, id, "round-trip failed for machine_id={machine:?}");
        }
    }

    /// A bare (machine-id-less) daemon id round-trips, and garbage does not
    /// parse to a bogus id.
    #[test]
    fn daemon_id_parse_edge_cases() {
        let uuid = Uuid::new_v4();
        let bare = DaemonId {
            machine_id: None,
            uuid,
        };
        assert_eq!(DaemonId::from_display_str(&bare.to_string()), Some(bare));
        assert_eq!(DaemonId::from_display_str("not-a-daemon-id"), None);
        assert_eq!(DaemonId::from_display_str(""), None);
    }

    #[test]
    fn stdout_fails_non_stdout_filters() {
        let stdout = LogLevelOrStdout::Stdout;
        assert!(!stdout.passes(&LogLevelOrStdout::LogLevel(LogLevel::Info)));
        assert!(!stdout.passes(&LogLevelOrStdout::LogLevel(LogLevel::Warn)));
        assert!(!stdout.passes(&LogLevelOrStdout::LogLevel(LogLevel::Error)));
    }

    #[test]
    fn any_log_level_passes_stdout_filter() {
        let stdout_filter = LogLevelOrStdout::Stdout;
        for level in [
            LogLevel::Error,
            LogLevel::Warn,
            LogLevel::Info,
            LogLevel::Debug,
            LogLevel::Trace,
        ] {
            assert!(
                LogLevelOrStdout::LogLevel(level).passes(&stdout_filter),
                "{level:?} should pass stdout filter"
            );
        }
    }

    #[test]
    fn error_passes_less_verbose_filters() {
        let error = LogLevelOrStdout::LogLevel(LogLevel::Error);
        assert!(error.passes(&LogLevelOrStdout::LogLevel(LogLevel::Error)));
        assert!(error.passes(&LogLevelOrStdout::LogLevel(LogLevel::Warn)));
        assert!(error.passes(&LogLevelOrStdout::LogLevel(LogLevel::Info)));
    }

    #[test]
    fn debug_fails_info_filter() {
        let debug = LogLevelOrStdout::LogLevel(LogLevel::Debug);
        assert!(!debug.passes(&LogLevelOrStdout::LogLevel(LogLevel::Info)));
    }

    #[test]
    fn same_level_passes_itself() {
        for level in [
            LogLevel::Error,
            LogLevel::Warn,
            LogLevel::Info,
            LogLevel::Debug,
            LogLevel::Trace,
        ] {
            let l = LogLevelOrStdout::LogLevel(level);
            assert!(l.passes(&l), "{level:?} should pass itself");
        }
    }

    #[test]
    fn trace_passes_trace_fails_debug() {
        let trace = LogLevelOrStdout::LogLevel(LogLevel::Trace);
        assert!(trace.passes(&LogLevelOrStdout::LogLevel(LogLevel::Trace)));
        assert!(!trace.passes(&LogLevelOrStdout::LogLevel(LogLevel::Debug)));
    }

    #[test]
    fn daemon_id_uses_v7_uuid() {
        let id = DaemonId::new(None);
        // v7 UUIDs have version nibble = 7
        assert_eq!(id.uuid.get_version_num(), 7);
    }
}
