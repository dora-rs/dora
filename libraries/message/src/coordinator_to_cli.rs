use std::{collections::BTreeMap, net::IpAddr};

use uuid::Uuid;

pub use crate::common::{LogLevel, LogMessage, NodeError, NodeErrorCause, NodeExitStatus};
use crate::{
    BuildId,
    common::DaemonId,
    descriptor::Descriptor,
    id::{DataId, NodeId},
};

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub enum ControlRequestReply {
    Error(String),
    CoordinatorStopped,
    /// Response to [`ControlRequest::Hello`][crate::cli_to_coordinator::ControlRequest::Hello].
    /// Carries the coordinator's own dora crate version so the CLI can
    /// display it on version mismatches and in debug output
    /// (dora-rs/adora#151).
    HelloOk {
        dora_version: semver::Version,
    },
    DataflowBuildTriggered {
        build_id: BuildId,
    },
    DataflowBuildFinished {
        build_id: BuildId,
        result: Result<(), String>,
    },
    DataflowStartTriggered {
        uuid: Uuid,
    },
    DataflowSpawned {
        uuid: Uuid,
    },
    DataflowReloaded {
        uuid: Uuid,
    },
    DataflowStopped {
        uuid: Uuid,
        result: DataflowResult,
    },
    DataflowRestarted {
        old_uuid: Uuid,
        new_uuid: Uuid,
    },
    DataflowList(DataflowList),
    /// Response to [`ControlRequest::Clean`][crate::cli_to_coordinator::ControlRequest::Clean].
    ///
    /// `cleaned` lists dataflows the coordinator successfully removed
    /// from both in-memory state and the persisted store (with the
    /// cascade-delete of associated `dora param` rows). `failed` lists
    /// dataflows that were eligible but whose persisted-store delete
    /// errored: their in-memory entries are preserved so a later
    /// `dora clean` can retry. The CLI needs both lists to tell
    /// "nothing eligible" apart from "all candidates failed to clean".
    CleanResult {
        cleaned: DataflowList,
        failed: Vec<CleanFailure>,
    },
    DataflowInfo {
        uuid: Uuid,
        name: Option<String>,
        descriptor: Descriptor,
    },
    DestroyOk,
    DaemonConnected(bool),
    ConnectedDaemons(Vec<DaemonInfo>),
    Logs(Vec<u8>),
    CliAndDefaultDaemonIps {
        default_daemon: Option<IpAddr>,
        cli: Option<IpAddr>,
    },
    NodeInfoList(Vec<NodeInfo>),
    TopicSubscribed {
        subscription_id: Uuid,
        /// Binary-frame encoding the coordinator will send, see
        /// [`TOPIC_DATA_PROTOCOL_VERSION`](crate::TOPIC_DATA_PROTOCOL_VERSION).
        ///
        /// `None` means the coordinator predates the handshake and therefore
        /// sends bincode frames; the client rejects the subscription rather
        /// than misparse them as postcard.
        #[serde(default)]
        protocol_version: Option<u16>,
    },
    TraceList(Vec<TraceSummary>),
    TraceSpans(Vec<TraceSpan>),
    NodeRestarted {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    NodeStopped {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    TopicPublished,
    // --- Dynamic Topology ---
    NodeAdded {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    NodeRemoved {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    NodeReplaced {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    MappingAdded {
        dataflow_id: Uuid,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    MappingRemoved {
        dataflow_id: Uuid,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    ParamList {
        params: Vec<(String, serde_json::Value)>,
    },
    ParamValue {
        key: String,
        value: serde_json::Value,
    },
    ParamSet,
    ParamDeleted,
}

/// What a coordinator can do beyond the 1.0 protocol, sent beside the
/// fields of [`ControlRequestReply::HelloOk`] in its JSON form.
///
/// An older coordinator sends none of these, so every one reads as `false`
/// there, and an older CLI ignores them.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub struct CoordinatorCapabilities {
    /// The coordinator delivers per-node `config:` blocks (the `user_configs`
    /// and `user_config` fields of the control requests). One that does not
    /// would silently drop them.
    #[serde(default)]
    pub supports_node_config: bool,
}

impl CoordinatorCapabilities {
    /// The capabilities of a coordinator built from this crate.
    pub fn current() -> Self {
        Self {
            supports_node_config: true,
        }
    }
}

impl ControlRequestReply {
    /// Encode a reply for the WebSocket boundary. A `HelloOk` also carries
    /// [`CoordinatorCapabilities::current`]; every other reply is its plain
    /// serde form.
    pub fn to_wire_value(&self) -> Result<serde_json::Value, serde_json::Error> {
        let mut value = serde_json::to_value(self)?;
        if let Self::HelloOk { .. } = self {
            crate::wire_fields::add(&mut value, &CoordinatorCapabilities::current())?;
        }
        Ok(value)
    }

    /// The capabilities a JSON `HelloOk` reply carries; all `false` for any
    /// other reply, and for the reply of a coordinator that predates them.
    pub fn hello_ok_capabilities(
        value: &serde_json::Value,
    ) -> Result<CoordinatorCapabilities, serde_json::Error> {
        if value.get("HelloOk").is_none() {
            return Ok(CoordinatorCapabilities::default());
        }
        crate::wire_fields::read(value)
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct NodeInfo {
    pub dataflow_id: Uuid,
    pub dataflow_name: Option<String>,
    pub node_id: NodeId,
    pub daemon_id: DaemonId,
    pub metrics: Option<NodeMetricsInfo>,
    /// Per-dataflow cross-daemon network I/O counters (shared across nodes in same dataflow)
    #[serde(default)]
    pub network: Option<crate::daemon_to_coordinator::NetworkMetrics>,
}

/// Resource metrics for a node (from daemon)
#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct NodeMetricsInfo {
    /// Process ID
    pub pid: u32,
    /// CPU usage percentage (0-100 per core)
    pub cpu_usage: f32,
    /// Memory usage in megabytes
    pub memory_mb: f64,
    /// Disk read MB/s (if available)
    pub disk_read_mb_s: Option<f64>,
    /// Disk write MB/s (if available)
    pub disk_write_mb_s: Option<f64>,
    /// Number of times this node has been restarted
    #[serde(default)]
    pub restart_count: u32,
    /// Input IDs that have timed out (circuit breaker open)
    #[serde(default)]
    pub broken_inputs: Vec<String>,
    /// Current health status
    #[serde(default)]
    pub status: crate::daemon_to_coordinator::NodeStatus,
    /// Number of pending messages in the node's input queue
    #[serde(default)]
    pub pending_messages: u64,
}

/// Health information about a connected daemon.
#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct DaemonInfo {
    pub daemon_id: DaemonId,
    pub last_heartbeat_ago_ms: u64,
    /// Fault tolerance stats from the daemon (if available).
    #[serde(default)]
    pub ft_stats: Option<crate::daemon_to_coordinator::FaultToleranceSnapshot>,
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct TraceSummary {
    pub trace_id: String,
    pub root_span_name: String,
    pub span_count: usize,
    pub start_time: u64,
    pub total_duration_us: u64,
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct TraceSpan {
    pub trace_id: String,
    pub span_id: u64,
    pub parent_span_id: Option<u64>,
    pub name: String,
    pub target: String,
    pub level: String,
    pub start_time: u64,
    pub duration_us: u64,
    pub fields: Vec<(String, String)>,
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct DataflowResult {
    pub uuid: Uuid,
    pub timestamp: uhlc::Timestamp,
    pub node_results: BTreeMap<NodeId, Result<(), NodeError>>,
}

impl DataflowResult {
    pub fn ok_empty(uuid: Uuid, timestamp: uhlc::Timestamp) -> Self {
        Self {
            uuid,
            timestamp,
            node_results: Default::default(),
        }
    }

    pub fn is_ok(&self) -> bool {
        self.node_results.values().all(|r| r.is_ok())
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct DataflowList(pub Vec<DataflowListEntry>);

impl DataflowList {
    pub fn get_active(&self) -> Vec<DataflowIdAndName> {
        self.0
            .iter()
            .filter(|d| d.status == DataflowStatus::Running)
            .map(|d| d.id.clone())
            .collect()
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct DataflowListEntry {
    pub id: DataflowIdAndName,
    pub status: DataflowStatus,
}

/// A dataflow that `dora clean` failed to remove from the persisted
/// store. Reported alongside the successful list so the CLI can show
/// the user what didn't get cleaned and exit non-zero.
#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct CleanFailure {
    pub id: DataflowIdAndName,
    /// Human-readable error from the persisted store (e.g. an
    /// underlying redb / I/O failure). The in-memory entry is
    /// preserved so a later `dora clean` can retry.
    pub error: String,
}

#[derive(Debug, Clone, Copy, serde::Deserialize, serde::Serialize, PartialEq, Eq)]
pub enum DataflowStatus {
    Running,
    Finished,
    Failed,
}

#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct DataflowIdAndName {
    pub uuid: Uuid,
    pub name: Option<String>,
}

impl std::fmt::Display for DataflowIdAndName {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if let Some(name) = &self.name {
            write!(f, "[{name}] {}", self.uuid)
        } else {
            write!(f, "[<unnamed>] {}", self.uuid)
        }
    }
}

#[cfg(test)]
mod capability_tests {
    use super::*;

    fn hello_ok() -> ControlRequestReply {
        ControlRequestReply::HelloOk {
            dora_version: "1.2.0".parse().unwrap(),
        }
    }

    #[test]
    fn hello_ok_carries_current_capabilities() {
        let value = hello_ok().to_wire_value().unwrap();
        assert_eq!(value["HelloOk"]["supports_node_config"], true);
        assert_eq!(
            ControlRequestReply::hello_ok_capabilities(&value).unwrap(),
            CoordinatorCapabilities::current()
        );
        // An older CLI reads the reply as the plain variant.
        let decoded: ControlRequestReply = serde_json::from_value(value).unwrap();
        assert!(matches!(decoded, ControlRequestReply::HelloOk { .. }));
    }

    #[test]
    fn older_coordinator_reply_has_no_capabilities() {
        let old = serde_json::to_value(hello_ok()).unwrap();
        assert_eq!(
            ControlRequestReply::hello_ok_capabilities(&old).unwrap(),
            CoordinatorCapabilities::default()
        );
        assert!(!CoordinatorCapabilities::default().supports_node_config);
    }

    #[test]
    fn other_replies_keep_their_json_shape() {
        for reply in [
            ControlRequestReply::ParamDeleted,
            ControlRequestReply::DataflowSpawned {
                uuid: Uuid::new_v4(),
            },
        ] {
            let value = reply.to_wire_value().unwrap();
            assert_eq!(value, serde_json::to_value(&reply).unwrap());
            assert_eq!(
                ControlRequestReply::hello_ok_capabilities(&value).unwrap(),
                CoordinatorCapabilities::default()
            );
        }
    }

    #[test]
    fn malformed_capabilities_are_an_error() {
        let mut value = hello_ok().to_wire_value().unwrap();
        value["HelloOk"]["supports_node_config"] = "yes".into();
        assert!(ControlRequestReply::hello_ok_capabilities(&value).is_err());
    }
}
