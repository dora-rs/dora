use crate::control::ControlEvent;
use crate::state::DaemonConnection;
use dora_core::config::NodeId;
use dora_message::{
    BuildId, DataflowId,
    common::DaemonId,
    coordinator_to_cli::LogMessage,
    daemon_to_coordinator::{
        DataflowDaemonResult, FaultToleranceSnapshot, NetworkMetrics, NodeMetrics,
    },
};
use eyre::WrapErr;
use futures::Stream;
use std::collections::BTreeMap;
use tokio::sync::{mpsc, oneshot};
use tokio_stream::wrappers::ReceiverStream;
use uuid::Uuid;

#[derive(Debug)]
pub enum Event {
    DaemonHeartbeat {
        daemon_id: DaemonId,
        ft_stats: Option<FaultToleranceSnapshot>,
    },
    Dataflow {
        uuid: Uuid,
        event: DataflowEvent,
    },
    Control(ControlEvent),
    Daemon(DaemonRequest),
    DaemonHeartbeatInterval,
    /// A daemon reported the zenoh endpoint it bound, for the coordinator to
    /// hand to daemons registering later.
    DaemonZenohEndpoint {
        daemon_id: DaemonId,
        /// Connection-instance ID stamped at registration, checked the same way
        /// `DaemonExit` checks it (#2392): a report from a superseded
        /// connection must not overwrite the endpoint of the connection that
        /// replaced it, which for a restarted daemon is a different port.
        connection_id: Uuid,
        /// `Some` confirms the advertised endpoint, `None` withdraws it.
        endpoint: Option<String>,
    },
    CtrlC,
    Log(LogMessage),
    DaemonExit {
        daemon_id: DaemonId,
        /// Connection-instance ID stamped at registration time. Used to guard
        /// against a stale connection's exit evicting a freshly re-registered
        /// connection that reused the same `DaemonId` (#2392).
        connection_id: Uuid,
    },
    DataflowBuildResult {
        build_id: BuildId,
        daemon_id: DaemonId,
        result: eyre::Result<()>,
    },
    DataflowSpawnResult {
        dataflow_id: Uuid,
        daemon_id: DaemonId,
        result: eyre::Result<()>,
    },
    NodeMetrics {
        dataflow_id: Uuid,
        daemon_id: DaemonId,
        metrics: BTreeMap<NodeId, NodeMetrics>,
        network: Option<NetworkMetrics>,
    },
    TopicDebugData {
        dataflow_id: Uuid,
        subscription_ids: Vec<Uuid>,
        payload: Vec<u8>,
    },
    DaemonStatusReport {
        daemon_id: DaemonId,
        running_dataflows: Vec<dora_message::daemon_to_coordinator::DataflowStatusEntry>,
    },
    DaemonStateCatchUpAck {
        daemon_id: DaemonId,
        dataflow_id: DataflowId,
        ack_sequence: u64,
    },
    /// Daemon reports that a node has stopped and will not be restarted.
    /// Triggers an immediate update of cached `node_metrics` so
    /// `dora node list` shows status `Stopped` (or `Failed` for a
    /// non-clean exit) instead of the stale "Running" snapshot from
    /// before the exit. `daemon_id` is verified against
    /// `running_dataflows[df].node_to_daemon[node_id]` so a stale or
    /// foreign daemon cannot poison another daemon's node state.
    DaemonNodeStopped {
        daemon_id: DaemonId,
        dataflow_id: Uuid,
        node_id: NodeId,
        clean_stop: bool,
    },
    /// The daemon's answer (or the failure to get one) for the topology change
    /// in flight on a dataflow is ready, sent by the task that waited for it so
    /// the event loop does not (see `topology_lane`). The answer itself stays
    /// with the change, where a disconnect handled before this event can still
    /// commit it (#4161). `change_id` tells a stale answer from the current one.
    /// A daemon event tagged with the connection that produced it, so the
    /// coordinator main loop can drop events from a superseded WebSocket
    /// connection before dispatching them (dora-rs/dora#4721).
    DaemonScoped {
        daemon_id: DaemonId,
        connection_id: Uuid,
        event: Box<Event>,
    },
    TopologyReply {
        dataflow_id: Uuid,
        change_id: Uuid,
    },
}

impl Event {
    /// Whether this event should be logged.
    #[allow(clippy::match_like_matches_macro)]
    pub fn log(&self) -> bool {
        match self {
            Event::DaemonHeartbeatInterval => false,
            Event::DaemonScoped { event, .. } => event.log(),
            _ => true,
        }
    }

    pub(crate) fn kind(&self) -> &'static str {
        match self {
            Event::DaemonHeartbeat { .. } => "DaemonHeartbeat",
            Event::Dataflow { .. } => "Dataflow",
            Event::Control(_) => "Control",
            Event::Daemon(_) => "Daemon",
            Event::DaemonHeartbeatInterval => "DaemonHeartbeatInterval",
            Event::DaemonZenohEndpoint { .. } => "DaemonZenohEndpoint",
            Event::CtrlC => "CtrlC",
            Event::Log(_) => "Log",
            Event::DaemonExit { .. } => "DaemonExit",
            Event::DataflowBuildResult { .. } => "DataflowBuildResult",
            Event::DataflowSpawnResult { .. } => "DataflowSpawnResult",
            Event::NodeMetrics { .. } => "NodeMetrics",
            Event::TopicDebugData { .. } => "TopicDebugData",
            Event::DaemonStatusReport { .. } => "DaemonStatusReport",
            Event::DaemonStateCatchUpAck { .. } => "DaemonStateCatchUpAck",
            Event::DaemonNodeStopped { .. } => "DaemonNodeStopped",
            Event::DaemonScoped { event, .. } => event.kind(),
            Event::TopologyReply { .. } => "TopologyReply",
        }
    }
}

#[derive(Debug)]
pub enum DataflowEvent {
    DataflowFinishedOnDaemon {
        daemon_id: DaemonId,
        result: DataflowDaemonResult,
    },
    ReadyOnDaemon {
        daemon_id: DaemonId,
        exited_before_subscribe: Vec<NodeId>,
    },
}

#[allow(private_interfaces)]
pub enum DaemonRequest {
    Register {
        version_check_result: Result<(), String>,
        machine_id: Option<String>,
        labels: BTreeMap<String, String>,
        connection: DaemonConnection,
        /// Sends back the assigned DaemonId on successful registration.
        daemon_id_tx: oneshot::Sender<DaemonId>,
    },
}

// Manual Debug since DaemonConnection doesn't derive Debug
impl std::fmt::Debug for DaemonRequest {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DaemonRequest::Register {
                version_check_result,
                machine_id,
                labels,
                ..
            } => f
                .debug_struct("Register")
                .field("version_check_result", version_check_result)
                .field("machine_id", machine_id)
                .field("labels", labels)
                .finish_non_exhaustive(),
        }
    }
}

pub(crate) fn set_up_ctrlc_handler() -> Result<impl Stream<Item = Event>, eyre::ErrReport> {
    let (ctrlc_tx, ctrlc_rx) = mpsc::channel(1);

    let mut ctrlc_sent = false;
    ctrlc::set_handler(move || {
        if ctrlc_sent {
            tracing::warn!("received second ctrlc signal -> aborting immediately");
            std::process::abort();
        } else {
            tracing::info!("received ctrlc signal");
            if ctrlc_tx.blocking_send(Event::CtrlC).is_err() {
                tracing::error!("failed to report ctrl-c event to dora-coordinator");
            }

            ctrlc_sent = true;
        }
    })
    .wrap_err("failed to set ctrl-c handler")?;

    Ok(ReceiverStream::new(ctrlc_rx))
}
