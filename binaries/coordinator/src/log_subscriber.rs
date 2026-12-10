use dora_message::{common::DROPPED_LOG_LINES_FIELD, coordinator_to_cli::LogMessage};
use eyre::{Context, ContextCompat};
use std::sync::{
    Arc,
    atomic::{AtomicUsize, Ordering},
};
use tokio::sync::mpsc;

/// How many bytes of encoded log lines one WS connection may have queued
/// before live lines to it are dropped.
///
/// The coordinator's event loop never waits on a log reader (#3794), so this
/// queue is what absorbs a reader that falls behind. It is bounded by bytes,
/// not by entries, because a single line can be up to 1 MiB.
pub(crate) const MAX_QUEUED_LOG_BYTES: usize = 16 * 1024 * 1024;

/// Most log lines kept for one dataflow or build while no subscriber is
/// attached (see [`LogBacklog`]).
pub(crate) const MAX_BUFFERED_LOG_MESSAGES: usize = 10_000;

/// Most bytes of log lines kept for one dataflow or build while no
/// subscriber is attached (see [`LogBacklog`]).
///
/// A line can be up to 1 MiB, so the line cap alone let one dataflow hold
/// about 10 GiB. Counted in raw text bytes, so the JSON replay a subscriber
/// gets on attach (which skips that connection's byte cap) is of the same
/// order as [`MAX_QUEUED_LOG_BYTES`], not strictly under it.
pub(crate) const MAX_BUFFERED_LOG_BYTES: usize = MAX_QUEUED_LOG_BYTES;

/// The log lines of a dataflow or build that arrived while no subscriber was
/// attached, replayed to the first one that attaches.
///
/// Bounded by both [`MAX_BUFFERED_LOG_MESSAGES`] and
/// [`MAX_BUFFERED_LOG_BYTES`]. Once either is reached, newer lines are
/// dropped; the older ones are kept, so a subscriber that attaches later
/// still sees the start of the run.
#[derive(Debug, Default)]
pub(crate) struct LogBacklog {
    messages: Vec<LogMessage>,
    bytes: usize,
    /// Whether a line was dropped since the backlog was last taken.
    dropped: bool,
}

impl LogBacklog {
    /// Keep `message`, or drop it if the backlog is full.
    ///
    /// Returns `true` exactly once per fill, on the first line dropped, so
    /// the caller logs a single "buffer full" warning.
    pub(crate) fn push(&mut self, message: LogMessage) -> bool {
        let size = approx_size(&message);
        // Once a line is dropped, drop every later one too, even one that
        // would still fit: the replay must stay an unbroken start of the run,
        // since nothing tells the subscriber where a gap was.
        if !self.dropped
            && self.messages.len() < MAX_BUFFERED_LOG_MESSAGES
            && self.bytes + size <= MAX_BUFFERED_LOG_BYTES
        {
            self.bytes += size;
            self.messages.push(message);
            false
        } else {
            !std::mem::replace(&mut self.dropped, true)
        }
    }

    /// Take every kept line, leaving the backlog empty.
    pub(crate) fn take(&mut self) -> Vec<LogMessage> {
        std::mem::take(self).messages
    }

    /// Keep `message` as [`Self::push`] does, warning once per fill that
    /// newer lines of `owner` (a dataflow or build) are being dropped.
    pub(crate) fn push_or_warn(&mut self, message: LogMessage, owner: std::fmt::Arguments<'_>) {
        if self.push(message) {
            tracing::warn!(
                "log buffer full for {owner} ({MAX_BUFFERED_LOG_MESSAGES} lines or {} MiB); \
                 dropping further messages until a log subscriber attaches",
                MAX_BUFFERED_LOG_BYTES >> 20,
            );
        }
    }
}

/// The heap bytes `message` holds in its text fields, which is what can be
/// large; the fixed-size fields are left out.
fn approx_size(message: &LogMessage) -> usize {
    let optional = [&message.target, &message.module_path, &message.file]
        .into_iter()
        .flatten()
        .map(String::len)
        .sum::<usize>();
    let fields = message
        .fields
        .iter()
        .flatten()
        .map(|(key, value)| key.len() + value.len())
        .sum::<usize>();
    message.message.len() + optional + fields
}

/// Create the log queue of one WS connection: the coordinator pushes into
/// the [`LogSink`] and the connection's task drains the [`LogQueue`].
pub(crate) fn log_queue() -> (LogSink, LogQueue) {
    let (tx, rx) = mpsc::unbounded_channel();
    let queued = Arc::new(AtomicUsize::new(0));
    (
        LogSink {
            tx,
            queued: queued.clone(),
        },
        LogQueue { rx, queued },
    )
}

/// The sending half of a connection's log queue.
#[derive(Debug, Clone)]
pub struct LogSink {
    tx: mpsc::UnboundedSender<String>,
    queued: Arc<AtomicUsize>,
}

impl LogSink {
    fn has_room_for(&self, line: &str) -> bool {
        self.queued.load(Ordering::Relaxed) + line.len() <= MAX_QUEUED_LOG_BYTES
    }

    pub(crate) fn push(&self, line: String) -> eyre::Result<()> {
        let len = line.len();
        self.queued.fetch_add(len, Ordering::Relaxed);
        self.tx.send(line).map_err(|_| {
            self.queued.fetch_sub(len, Ordering::Relaxed);
            eyre::eyre!("WS log subscriber channel closed")
        })
    }

    fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }
}

/// The receiving half of a connection's log queue.
pub(crate) struct LogQueue {
    rx: mpsc::UnboundedReceiver<String>,
    queued: Arc<AtomicUsize>,
}

impl LogQueue {
    pub(crate) async fn recv(&mut self) -> Option<String> {
        let line = self.rx.recv().await?;
        self.queued.fetch_sub(line.len(), Ordering::Relaxed);
        Some(line)
    }

    pub(crate) fn try_recv(&mut self) -> Option<String> {
        let line = self.rx.try_recv().ok()?;
        self.queued.fetch_sub(line.len(), Ordering::Relaxed);
        Some(line)
    }

    pub(crate) fn len(&self) -> usize {
        self.rx.len()
    }
}

/// Whether a line may be dropped when the connection's queue is over
/// [`MAX_QUEUED_LOG_BYTES`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Admission {
    /// A live line: dropped (and counted) when the queue is over its cap.
    Capped,
    /// Always queued: the backlog replayed on attach, which is already held
    /// in memory, and the last line a subscriber gets before it is dropped,
    /// which also carries any pending dropped-lines notice.
    Always,
}

pub struct LogSubscriber {
    pub level: log::LevelFilter,
    sink: Option<LogSink>,
    /// Live lines dropped over the byte cap since the last one that went out.
    dropped: u64,
}

/// Encode `message` as a `log` [`WsEvent`](dora_message::ws_protocol::WsEvent).
///
/// Serializes the message in place rather than building a `WsEvent`, whose
/// `serde_json::Value` payload would first copy every field of every log
/// line into a JSON tree on the coordinator's event loop.
fn encode(message: &LogMessage) -> eyre::Result<String> {
    #[derive(serde::Serialize)]
    struct LogEvent<'a> {
        event: &'static str,
        payload: &'a LogMessage,
    }
    serde_json::to_string(&LogEvent {
        event: "log",
        payload: message,
    })
    .context("failed to serialize log WsEvent")
}

/// The line a reader gets in place of the `dropped` lines it fell behind on.
///
/// It carries [`DROPPED_LOG_LINES_FIELD`] so the CLI shows it even when it
/// filters the stream by node or pattern.
fn dropped_lines_notice(next: &LogMessage, dropped: u64) -> LogMessage {
    LogMessage {
        build_id: next.build_id,
        dataflow_id: next.dataflow_id,
        node_id: None,
        daemon_id: None,
        level: dora_message::common::LogLevel::Warn.into(),
        target: Some("coordinator".into()),
        module_path: None,
        file: None,
        line: None,
        message: format!("dropped {dropped} log line(s) because this reader fell behind"),
        timestamp: next.timestamp,
        fields: Some([(DROPPED_LOG_LINES_FIELD.to_owned(), dropped.to_string())].into()),
    }
}

impl LogSubscriber {
    pub(crate) fn new(level: log::LevelFilter, sink: LogSink) -> Self {
        Self {
            level,
            sink: Some(sink),
            dropped: 0,
        }
    }

    /// Queue `message` for this subscriber without waiting.
    ///
    /// A [`Admission::Capped`] line is dropped and counted when the
    /// connection's queue is over [`MAX_QUEUED_LOG_BYTES`]. The next line
    /// that is queued goes out right after a notice of how many were
    /// dropped, so a reader that drains at all keeps getting real lines.
    pub(crate) fn send(&mut self, message: &LogMessage, admission: Admission) -> eyre::Result<()> {
        let sink = self.sink.as_ref().context("subscriber is closed")?;
        if !self.passes_filter(message) {
            // A last line below the filter still flushes the notice, since
            // no later line will.
            if admission == Admission::Always && self.dropped > 0 {
                sink.push(encode(&dropped_lines_notice(message, self.dropped))?)?;
                self.dropped = 0;
            }
            return Ok(());
        }
        let line = encode(message)?;
        if admission == Admission::Capped && !sink.has_room_for(&line) {
            self.dropped += 1;
            return Ok(());
        }
        if self.dropped > 0 {
            sink.push(encode(&dropped_lines_notice(message, self.dropped))?)?;
            self.dropped = 0;
        }
        sink.push(line)
    }

    fn passes_filter(&self, message: &LogMessage) -> bool {
        match message.level {
            dora_core::build::LogLevelOrStdout::LogLevel(level) => level <= self.level,
            dora_core::build::LogLevelOrStdout::Stdout => true,
        }
    }

    pub fn is_closed(&self) -> bool {
        match &self.sink {
            None => true,
            Some(sink) => sink.is_closed(),
        }
    }

    pub fn close(&mut self) {
        self.sink = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(text: String) -> LogMessage {
        LogMessage {
            build_id: None,
            dataflow_id: None,
            node_id: None,
            daemon_id: None,
            level: dora_message::common::LogLevel::Info.into(),
            target: None,
            module_path: None,
            file: None,
            line: None,
            message: text,
            timestamp: std::time::SystemTime::UNIX_EPOCH.into(),
            fields: None,
        }
    }

    /// Lines of up to 1 MiB each filled the backlog only at 10,000 of them,
    /// about 10 GiB per dataflow; the byte cap stops it at 16 MiB.
    #[test]
    fn backlog_is_bounded_by_bytes() {
        let mut backlog = LogBacklog::default();
        let mut warnings = 0;
        for _ in 0..100 {
            if backlog.push(line("x".repeat(1 << 20))) {
                warnings += 1;
            }
        }
        assert_eq!(warnings, 1, "the full warning fires once");
        let kept = backlog.take();
        assert_eq!(kept.len(), MAX_BUFFERED_LOG_BYTES >> 20);
        assert!(kept.iter().map(approx_size).sum::<usize>() <= MAX_BUFFERED_LOG_BYTES);
    }

    #[test]
    fn backlog_is_bounded_by_lines() {
        let mut backlog = LogBacklog::default();
        let warnings = (0..MAX_BUFFERED_LOG_MESSAGES + 5)
            .filter(|_| backlog.push(line("short".into())))
            .count();
        assert_eq!(warnings, 1, "the full warning fires once");
        assert_eq!(backlog.take().len(), MAX_BUFFERED_LOG_MESSAGES);
    }

    /// A short line after a dropped long one is dropped too, so the replay
    /// has no silent gap in the middle.
    #[test]
    fn backlog_keeps_no_line_after_a_dropped_one() {
        let mut backlog = LogBacklog::default();
        let almost_full = "x".repeat(MAX_BUFFERED_LOG_BYTES - 10);
        assert!(!backlog.push(line(almost_full)));
        assert!(backlog.push(line("y".repeat(100))), "does not fit: dropped");
        assert!(!backlog.push(line("z".into())), "warns only once");
        assert_eq!(backlog.take().len(), 1);
    }

    /// Taking the backlog for a subscriber empties it, so it can fill (and
    /// warn) again from scratch.
    #[test]
    fn take_resets_the_backlog() {
        let mut backlog = LogBacklog::default();
        while !backlog.push(line("x".repeat(1 << 20))) {}
        assert!(!backlog.take().is_empty());
        assert!(!backlog.push(line("x".repeat(1 << 20))));
        assert_eq!(backlog.take().len(), 1);
    }

    #[test]
    fn close_marks_subscriber_closed() {
        let (sink, _queue) = log_queue();
        let mut sub = LogSubscriber::new(log::LevelFilter::Info, sink);
        assert!(!sub.is_closed());
        sub.close();
        assert!(sub.is_closed());
    }

    #[test]
    fn dropping_the_queue_closes_the_subscriber() {
        let (sink, queue) = log_queue();
        let sub = LogSubscriber::new(log::LevelFilter::Info, sink);
        drop(queue);
        assert!(sub.is_closed());
    }

    /// `encode` skips the `WsEvent` it used to build, so pin that it still
    /// decodes as one carrying the same log message.
    #[test]
    fn encoded_line_is_a_log_ws_event() {
        let message = LogMessage {
            build_id: None,
            dataflow_id: None,
            node_id: Some("camera".to_string().into()),
            daemon_id: None,
            level: dora_message::common::LogLevel::Info.into(),
            target: Some("node".into()),
            module_path: None,
            file: None,
            line: Some(7),
            message: "hello \"world\"\n".into(),
            timestamp: Default::default(),
            fields: Some([("k".to_owned(), "v".to_owned())].into()),
        };
        let line = encode(&message).unwrap();
        let event: dora_message::ws_protocol::WsEvent = serde_json::from_str(&line).unwrap();
        assert_eq!(event.event, "log");
        assert_eq!(event.payload, serde_json::to_value(&message).unwrap());
    }

    #[test]
    fn queued_bytes_track_what_the_connection_has_not_drained() {
        let (sink, mut queue) = log_queue();
        sink.push("abc".into()).unwrap();
        sink.push("de".into()).unwrap();
        assert_eq!(sink.queued.load(Ordering::Relaxed), 5);
        assert_eq!(queue.try_recv().as_deref(), Some("abc"));
        assert_eq!(sink.queued.load(Ordering::Relaxed), 2);
        assert_eq!(queue.try_recv().as_deref(), Some("de"));
        assert_eq!(sink.queued.load(Ordering::Relaxed), 0);
        assert_eq!(queue.try_recv(), None);
    }
}
