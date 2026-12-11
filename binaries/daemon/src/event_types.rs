//! Event types and channel helpers for the daemon event loop.

use std::{
    collections::VecDeque,
    sync::{Arc, atomic::AtomicU64},
    time::Duration,
};

use dora_core::uhlc::HLC;
use dora_message::{
    BuildId, DataflowId, SessionId,
    common::{DaemonId, DataMessage, LogMessage},
    daemon_to_node::{DaemonReply, NodeEvent},
    id::{DataId, NodeId},
    metadata,
    node_to_daemon::Timestamped,
};
use tokio::sync::{mpsc, oneshot};

use dora_core::build::BuildInfo;
use dora_message::common::{NodeError, NodeExitStatus};
pub use dora_message::daemon_to_daemon::InterDaemonEvent;

use crate::{
    coordinator::CoordinatorEvent, local_listener::DynamicNodeEventWrapper,
    running_dataflow::RunningNode,
};

#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OutputId(pub NodeId, pub DataId);

#[allow(clippy::large_enum_variant)]
#[derive(Debug)]
pub enum Event {
    Node {
        dataflow_id: DataflowId,
        node_id: NodeId,
        /// The process incarnation this event's connection belongs to,
        /// stamped by the per-spawn listener. Events from a superseded
        /// incarnation (replaced or re-added id) must not mutate the
        /// current entry's state (dora-rs/dora#2926, #2927).
        generation: u64,
        event: DaemonNodeEvent,
    },
    Coordinator(CoordinatorEvent),
    Daemon(InterDaemonEvent),
    Dora(DoraEvent),
    DynamicNode(DynamicNodeEventWrapper),
    HeartbeatInterval,
    /// Re-check whether a pending `Destroy`'s nodes have exited (#2980).
    DestroyTick,
    MetricsInterval,
    NodeHealthCheckInterval,
    CtrlC,
    StopAfter(Duration),
    SecondCtrlC,
    DaemonError(eyre::Report),
    /// A background reconnect attempt established a new coordinator
    /// connection. The daemon adopts it from inside the event loop, so running
    /// dataflows keep ticking through the outage (dora-rs/dora#4123).
    CoordinatorConnected(CoordinatorHandshake),
    /// The background reconnect gave up: the coordinator stayed unreachable
    /// past `COORDINATOR_RECONNECT_RETRY_WINDOW`. The event loop exits rather
    /// than run on without a coordinator (dora-rs/dora#1996).
    CoordinatorReconnectFailed(eyre::Report),
    SpawnNodeResult {
        dataflow_id: DataflowId,
        node_id: NodeId,
        dynamic_node: bool,
        result: Result<RunningNode, NodeError>,
    },
    BuildDataflowResult {
        build_id: BuildId,
        session_id: SessionId,
        result: eyre::Result<BuildInfo>,
    },
    SpawnDataflowResult {
        dataflow_id: uuid::Uuid,
        result: eyre::Result<()>,
    },
    NodeStopped {
        dataflow_id: uuid::Uuid,
        node_id: NodeId,
    },
    /// A data-plane output observed by the daemon's debug subscriber.
    ///
    /// Only emitted when the dataflow has `enable_debug_inspection` set.
    /// Since #1787 routes node→node data directly over Zenoh (bypassing the
    /// daemon's `send_out`), the daemon subscribes to its local nodes' output
    /// topics so `dora topic info/echo/hz` can still observe live traffic.
    /// Forwarded only to coordinator debug watchers — never re-delivered to
    /// local receivers, which already got the payload directly via Zenoh.
    DebugTopicData {
        dataflow_id: DataflowId,
        output_id: OutputId,
        metadata: metadata::Metadata,
        data: Option<Vec<u8>>,
    },
}

impl From<DoraEvent> for Event {
    fn from(event: DoraEvent) -> Self {
        Event::Dora(event)
    }
}

impl Event {
    pub fn kind(&self) -> &'static str {
        match self {
            Event::Node { .. } => "Node",
            Event::Coordinator(_) => "Coordinator",
            Event::Daemon(_) => "Daemon",
            Event::Dora(_) => "Dora",
            Event::DynamicNode(_) => "DynamicNode",
            Event::HeartbeatInterval => "HeartbeatInterval",
            Event::DestroyTick => "DestroyTick",
            Event::MetricsInterval => "MetricsInterval",
            Event::NodeHealthCheckInterval => "NodeHealthCheckInterval",
            Event::CtrlC => "CtrlC",
            Event::StopAfter(_) => "StopAfter",
            Event::SecondCtrlC => "SecondCtrlC",
            Event::DaemonError(_) => "DaemonError",
            Event::CoordinatorConnected(_) => "CoordinatorConnected",
            Event::CoordinatorReconnectFailed(_) => "CoordinatorReconnectFailed",
            Event::SpawnNodeResult { .. } => "SpawnNodeResult",
            Event::BuildDataflowResult { .. } => "BuildDataflowResult",
            Event::SpawnDataflowResult { .. } => "SpawnDataflowResult",
            Event::NodeStopped { .. } => "NodeStopped",
            Event::DebugTopicData { .. } => "DebugTopicData",
        }
    }
}

/// The parts of a freshly re-established coordinator connection that the
/// daemon adopts from inside its event loop (dora-rs/dora#4123). The
/// connection's inbound event stream is pumped into the daemon's own event
/// channel by the reconnect task, so it is not part of this value.
#[derive(Debug)]
pub struct CoordinatorHandshake {
    /// The id the coordinator assigned to this connection. It differs from the
    /// previous one, and every event on the connection must carry it.
    pub daemon_id: DaemonId,
    pub sender: crate::coordinator::CoordinatorSender,
}

/// Point-in-time values for one subscription. Share the immutable payloads
/// until the listener builds the corresponding wire events.
pub(crate) type ParamReplay = VecDeque<Timestamped<(String, Arc<[u8]>)>>;

#[derive(Debug)]
#[allow(clippy::large_enum_variant)]
pub enum DaemonNodeEvent {
    OutputsDone {
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    Subscribe {
        event_sender: mpsc::Sender<Timestamped<NodeEvent>>,
        pending_counter: Arc<AtomicU64>,
        param_replay: oneshot::Sender<ParamReplay>,
        /// Notified whenever the subscribing listener takes an event out of
        /// `event_sender`'s channel (`RunningDataflow::drain_signals`).
        drained: Arc<crate::local_delivery::DrainSignal>,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    CloseOutputs {
        outputs: Vec<DataId>,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    SendOut {
        output_id: DataId,
        metadata: metadata::Metadata,
        data: Option<DataMessage>,
        /// Where the daemon loop hands back what it could not deliver on a
        /// backpressure edge (see `DeferredDelivery`); `None` for outputs
        /// without such a consumer.
        deferred_reply: Option<oneshot::Sender<Vec<crate::local_delivery::DeferredDelivery>>>,
    },
    OutputSent {
        output_id: DataId,
        metadata: metadata::Metadata,
    },
    EventStreamDropped {
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    ExtensionStore {
        namespace: String,
        key: String,
        value: Vec<u8>,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    ExtensionLoad {
        namespace: String,
        key: String,
        remove: bool,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    ExtensionDrop {
        namespace: String,
        key: String,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
    /// An opaque call from a node to the extension registered under
    /// `namespace`. The daemon routes the bytes and hands back whatever
    /// the extension returns; it interprets neither.
    ExtensionRequest {
        namespace: String,
        payload: Vec<u8>,
        reply_sender: oneshot::Sender<DaemonReply>,
    },
}

#[derive(Debug)]
pub enum DoraEvent {
    Timer {
        dataflow_id: DataflowId,
        interval: Duration,
        metadata: metadata::Metadata,
    },
    Logs {
        dataflow_id: DataflowId,
        output_id: OutputId,
        message: DataMessage,
        metadata: metadata::Metadata,
    },
    LogBroadcast {
        dataflow_id: DataflowId,
        log_message: LogMessage,
    },
    SpawnedNodeResult {
        dataflow_id: DataflowId,
        node_id: NodeId,
        generation: u64,
        dynamic_node: bool,
        exit_status: NodeExitStatus,
        restart: bool,
        restart_count: u32,
        pid: u32,
    },
    /// The per-node `restart_loop` spawned a fresh process after an exit
    /// and now wants the daemon to swap the tracked `ProcessHandle` in
    /// `running_nodes` so subsequent kill/stop operations reach the new
    /// incarnation rather than the dead predecessor.
    ///
    /// Restores per-incarnation isolation of the process-operation
    /// channel and closes the stale-kill race in dora-rs/adora#152.
    ProcessHandleReplaced {
        dataflow_id: DataflowId,
        node_id: NodeId,
        previous_generation: u64,
        new_generation: u64,
        new_handle: crate::ProcessHandle,
    },
}

#[must_use]
pub(crate) enum RunStatus {
    Continue,
    Exit,
}

/// Default capacity for per-node event channels.
pub(crate) const NODE_EVENT_CHANNEL_CAPACITY: usize = 1000;

/// Headroom reserved for control events (Stop, InputClosed, etc.).
pub(crate) const CONTROL_EVENT_HEADROOM: usize = 50;

/// Free slots a receiver must have again before the daemon holds its
/// backpressure producers for it after giving up on it (dora-rs/dora#3630).
/// Well above [`CONTROL_EVENT_HEADROOM`]: data never takes that headroom, so a
/// receiver marked `gave_up` has it free already and one take would clear the
/// mark and re-arm the hold that just ran into the stall limit.
pub(crate) const GAVE_UP_RECOVERY_ROOM: usize = NODE_EVENT_CHANNEL_CAPACITY / 2;

/// Send a node event with timestamp. Returns Ok(true) if delivered,
/// Ok(false) if dropped (channel full/headroom), Err if channel closed.
#[allow(clippy::result_large_err)]
pub(crate) fn send_with_timestamp(
    sender: &mpsc::Sender<Timestamped<NodeEvent>>,
    event: NodeEvent,
    clock: &HLC,
) -> Result<bool, mpsc::error::SendError<Timestamped<NodeEvent>>> {
    send_timestamped(
        sender,
        Timestamped {
            inner: event,
            timestamp: clock.new_timestamp(),
        },
    )
}

/// [`send_with_timestamp`] for an event that already has its timestamp.
#[allow(clippy::result_large_err)]
pub(crate) fn send_timestamped(
    sender: &mpsc::Sender<Timestamped<NodeEvent>>,
    msg: Timestamped<NodeEvent>,
) -> Result<bool, mpsc::error::SendError<Timestamped<NodeEvent>>> {
    let is_control = !matches!(msg.inner, NodeEvent::Input { .. });
    if !is_control && sender.capacity() < CONTROL_EVENT_HEADROOM {
        tracing::warn!(
            "event channel low on capacity, dropping data event to preserve control headroom"
        );
        return Ok(false);
    }

    match sender.try_send(msg) {
        Ok(()) => Ok(true),
        Err(mpsc::error::TrySendError::Closed(msg)) => Err(mpsc::error::SendError(msg)),
        Err(mpsc::error::TrySendError::Full(msg)) => {
            if is_control {
                tracing::error!(
                    "CRITICAL: control event dropped despite headroom reservation: {:?}",
                    msg.inner
                );
            } else {
                tracing::warn!("event channel full, dropping data event (slow receiver)");
            }
            Ok(false)
        }
    }
}

/// Outbound Zenoh message for the drain task.
pub(crate) struct ZenohOutbound {
    pub publisher: Arc<zenoh::pubsub::Publisher<'static>>,
    pub serialized: Vec<u8>,
    pub payload_len: u64,
    pub net_bytes_sent: Arc<AtomicU64>,
    pub net_messages_sent: Arc<AtomicU64>,
    pub net_publish_failures: Arc<AtomicU64>,
}
