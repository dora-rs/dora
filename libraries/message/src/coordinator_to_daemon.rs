use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
    time::Duration,
};

use crate::{
    BuildId, DataflowId, SessionId,
    common::{DaemonId, GitSource},
    descriptor::{Descriptor, ResolvedNode},
    id::{DataId, NodeId, OperatorId},
};

// ---------------------------------------------------------------------------
// State catch-up types (incremental replay for reconnecting daemons)
// ---------------------------------------------------------------------------

/// A single state mutation that a reconnecting daemon may have missed.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct StateCatchUpEntry {
    pub sequence: u64,
    pub operation: StateCatchUpOperation,
}

/// The kind of state mutation recorded in the replication log.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub enum StateCatchUpOperation {
    SetParam {
        node_id: NodeId,
        key: String,
        value: serde_json::Value,
    },
    DeleteParam {
        node_id: NodeId,
        key: String,
    },
}

pub use crate::common::Timestamped;

#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub enum RegisterResult {
    /// Constructed through [`RegisterResult::ok`], not by literal: the variant
    /// is `#[non_exhaustive]` so that the *next* field added here is a minor
    /// change rather than a 2.0. Adding `peer_zenoh_endpoints` to an exhaustive
    /// variant was itself a major break (`enum_struct_variant_field_added`);
    /// paying it once, with the attribute, is what keeps it from recurring.
    #[non_exhaustive]
    Ok {
        /// unique ID assigned by the coordinator
        daemon_id: DaemonId,
        /// Zenoh listen endpoints of the daemons that were already registered
        /// when this one joined, for it to dial.
        ///
        /// The coordinator is the only component every daemon already talks
        /// to, which makes it the one place a daemon can learn where its peers
        /// are without anyone configuring an address twice. Without this a
        /// multi-machine deployment has to name every daemon's endpoint on
        /// every other daemon's command line (`--zenoh-connect`), or rely on
        /// multicast — which a mesh VPN does not carry.
        ///
        /// Only endpoints a daemon *verified as bound* appear here (see the
        /// `info().locators()` check in `open_zenoh_session_with_listen`), so a
        /// dial planned from this list has a listener behind it.
        ///
        /// Deliberately only the *earlier* daemons: zenoh reads
        /// `connect/endpoints` once at session open and never re-reads it, so a
        /// daemon cannot act on an endpoint that arrives later. It does not
        /// need to — a zenoh transport is bidirectional, so the joining
        /// daemon's dial carries traffic in both directions. Each daemon
        /// dialing everyone who came before it therefore builds the full
        /// clique, with no daemon ever needing to learn about a later one.
        ///
        /// Daemons may start simultaneously: each advertises its endpoint in
        /// its own registration (see
        /// [`crate::daemon_to_coordinator::DaemonRegisterRequest::zenoh_listen_endpoint`]),
        /// and the coordinator handles registrations one at a time, so the one
        /// that registers second always sees the first. That ordering is what
        /// removes the need for a daemon to ever act on a *later* report —
        /// which it could not do anyway, zenoh having no runtime equivalent of
        /// `connect/endpoints`.
        ///
        /// `#[serde(default)]` keeps a daemon built before this field existed
        /// decodable: it sees no peers and falls back to the multicast/explicit
        /// wiring it already had.
        #[serde(default)]
        peer_zenoh_endpoints: Vec<String>,
    },
    Err(String),
}

impl RegisterResult {
    /// A successful registration: the assigned id and the peers to dial.
    pub fn ok(daemon_id: DaemonId, peer_zenoh_endpoints: Vec<String>) -> Self {
        Self::Ok {
            daemon_id,
            peer_zenoh_endpoints,
        }
    }

    /// The assigned id alone, for callers that do not wire zenoh.
    pub fn to_result(self) -> eyre::Result<DaemonId> {
        self.into_parts().map(|(daemon_id, _)| daemon_id)
    }

    /// The assigned id plus the peer endpoints to dial; see
    /// [`RegisterResult::Ok::peer_zenoh_endpoints`].
    pub fn into_parts(self) -> eyre::Result<(DaemonId, Vec<String>)> {
        match self {
            RegisterResult::Ok {
                daemon_id,
                peer_zenoh_endpoints,
            } => Ok((daemon_id, peer_zenoh_endpoints)),
            RegisterResult::Err(err) => Err(eyre::eyre!(err)),
        }
    }
}

/// Reply to `CoordinatorRequest::ResolveMachine` — sent by the coordinator
/// to the requesting daemon over the same request/response channel used for
/// `RegisterResult`.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub enum ResolveMachineReply {
    /// Reply to `CoordinatorRequest::ResolveMachine`.
    ResolveMachineResult {
        found: bool,
        /// The target daemon's WS peer address as seen by the coordinator
        /// (set at registration). Used by the memory-pool direct-TCP data
        /// plane to reach the mirror daemon's data listener.
        address: Option<std::net::SocketAddr>,
    },
}

#[allow(clippy::large_enum_variant)]
#[derive(Debug, serde::Deserialize, serde::Serialize)]
pub enum DaemonCoordinatorEvent {
    Build(BuildDataflowNodes),
    Spawn(SpawnDataflowNodes),
    AllNodesReady {
        dataflow_id: DataflowId,
        exited_before_subscribe: Vec<NodeId>,
    },
    StopDataflow {
        dataflow_id: DataflowId,
        grace_duration: Option<Duration>,
        #[serde(default)]
        force: bool,
    },
    ReloadDataflow {
        dataflow_id: DataflowId,
        node_id: NodeId,
        operator_id: Option<OperatorId>,
    },
    Logs {
        dataflow_id: DataflowId,
        node_id: NodeId,
        tail: Option<usize>,
    },
    RestartNode {
        dataflow_id: DataflowId,
        node_id: NodeId,
        grace_duration: Option<Duration>,
    },
    StopNode {
        dataflow_id: DataflowId,
        node_id: NodeId,
        grace_duration: Option<Duration>,
    },
    SetParam {
        dataflow_id: DataflowId,
        node_id: NodeId,
        key: String,
        value: serde_json::Value,
    },
    DeleteParam {
        dataflow_id: DataflowId,
        node_id: NodeId,
        key: String,
    },
    Destroy,
    Heartbeat,
    PeerDaemonDisconnected {
        daemon_id: DaemonId,
    },
    // --- Dynamic Topology ---
    /// Add a node to a running dataflow on this daemon.
    AddNode {
        dataflow_id: DataflowId,
        node: crate::descriptor::ResolvedNode,
        uv: bool,
    },
    /// Remove a node from a running dataflow on this daemon.
    RemoveNode {
        dataflow_id: DataflowId,
        node_id: NodeId,
        grace_duration: Option<Duration>,
    },
    /// Atomically replace a running node on this daemon with a new
    /// definition under the same id (dora-rs/dora#2927): spawn the
    /// replacement first (a failure leaves the current incarnation
    /// untouched), then swap the entry and stop the outgoing incarnation.
    ///
    /// `unresolved_node` is the original YAML-shape [`crate::descriptor::Node`]
    /// (as `dora node replace` received it); the daemon assigns it wholesale
    /// onto the stored descriptor entry so the child's `DORA_NODE_CONFIG` /
    /// `DoraNode::dataflow_descriptor()` reflect the replacement's definition
    /// end-to-end. The field is separate from `node` because the two shapes
    /// differ (`Node` is the flat YAML surface; `ResolvedNode` is the nested
    /// resolved form used for spawning), and a hand-written back-conversion
    /// would silently drift as fields are added to either type
    /// (dora-rs/dora#2988 review, finding 2).
    ReplaceNode {
        dataflow_id: DataflowId,
        node: crate::descriptor::ResolvedNode,
        unresolved_node: crate::descriptor::Node,
        uv: bool,
        grace_duration: Option<Duration>,
    },
    /// Add a mapping (connection) in a running dataflow.
    AddMapping {
        dataflow_id: DataflowId,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    /// Remove a mapping (connection) in a running dataflow.
    RemoveMapping {
        dataflow_id: DataflowId,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    /// Start forwarding matching output frames back to the coordinator over
    /// the daemon control channel for CLI topic inspection.
    ///
    /// Built through [`DaemonCoordinatorEvent::start_topic_debug_stream`];
    /// `#[non_exhaustive]` for the reason given on [`RegisterResult::Ok`].
    #[non_exhaustive]
    StartTopicDebugStream {
        dataflow_id: DataflowId,
        outputs: Vec<(NodeId, DataId)>,
        subscription_id: uuid::Uuid,
    },
    /// Stop forwarding output frames for a previously registered CLI topic
    /// inspection subscription.
    StopTopicDebugStream {
        dataflow_id: DataflowId,
        subscription_id: uuid::Uuid,
    },
    /// Incremental state catch-up: replays missed state mutations to a
    /// reconnecting daemon.
    StateCatchUp {
        dataflow_id: DataflowId,
        /// The entries the daemon missed, ordered by sequence number.
        entries: Vec<StateCatchUpEntry>,
    },
}

impl DaemonCoordinatorEvent {
    /// Forward frames of `outputs` from `dataflow_id` to the coordinator under
    /// `subscription_id`.
    pub fn start_topic_debug_stream(
        dataflow_id: DataflowId,
        outputs: Vec<(NodeId, DataId)>,
        subscription_id: uuid::Uuid,
    ) -> Self {
        Self::StartTopicDebugStream {
            dataflow_id,
            outputs,
            subscription_id,
        }
    }
}

#[derive(Debug, serde::Deserialize, serde::Serialize)]
pub struct BuildDataflowNodes {
    pub build_id: BuildId,
    pub session_id: SessionId,
    /// Allows overwriting the base working dir when CLI and daemon are
    /// running on the same machine.
    ///
    /// Must not be used for multi-machine dataflows.
    ///
    /// Note that nodes with git sources still use a subdirectory of
    /// the base working dir.
    pub local_working_dir: Option<PathBuf>,
    pub git_sources: BTreeMap<NodeId, GitSource>,
    pub prev_git_sources: BTreeMap<NodeId, GitSource>,
    #[serde(serialize_with = "crate::descriptor::serialize_without_path_fallback")]
    pub dataflow_descriptor: Descriptor,
    pub nodes_on_machine: BTreeSet<NodeId>,
    pub uv: bool,
}

impl BuildDataflowNodes {
    /// Encode a `Timestamped<DaemonCoordinatorEvent::Build(self)>` JSON payload.
    ///
    /// When `include_user_configs` is `true`, per-node `config:` blocks for
    /// nodes in `self.nodes_on_machine` are attached as a YAML map alongside
    /// the stripped `dataflow_descriptor` so the target daemon can validate
    /// cloned `git:` manifests without exposing configs to other daemons or
    /// sending unknown `Node::config` fields to older 1.2 daemons.
    ///
    /// Serializes directly via `serde_json::to_vec` (never through
    /// `serde_json::Value`) to preserve `u128` fidelity for `uhlc::ID`.
    #[doc(hidden)]
    pub fn encode_timestamped_event(
        &self,
        timestamp: uhlc::Timestamp,
        include_user_configs: bool,
    ) -> Result<Vec<u8>, serde_json::Error> {
        let mut user_configs: BTreeMap<NodeId, String> = BTreeMap::new();
        if include_user_configs {
            for node in &self.dataflow_descriptor.nodes {
                if self.nodes_on_machine.contains(&node.id)
                    && let Some(config) = &node.config
                {
                    let yaml = config.to_yaml_text().map_err(serde::ser::Error::custom)?;
                    user_configs.insert(node.id.clone(), yaml);
                }
            }
        }
        if user_configs.is_empty() {
            #[derive(serde::Serialize)]
            enum PlainBuild<'a> {
                Build(&'a BuildDataflowNodes),
            }
            return serde_json::to_vec(&Timestamped {
                inner: PlainBuild::Build(self),
                timestamp,
            });
        }

        #[derive(serde::Serialize)]
        struct WireBuild<'a> {
            build_id: BuildId,
            session_id: SessionId,
            local_working_dir: &'a Option<PathBuf>,
            git_sources: &'a BTreeMap<NodeId, GitSource>,
            prev_git_sources: &'a BTreeMap<NodeId, GitSource>,
            #[serde(serialize_with = "crate::descriptor::serialize_without_path_fallback")]
            dataflow_descriptor: &'a Descriptor,
            nodes_on_machine: &'a BTreeSet<NodeId>,
            uv: bool,
            user_configs: BTreeMap<NodeId, String>,
        }
        #[derive(serde::Serialize)]
        enum WireBuildEvent<'a> {
            Build(WireBuild<'a>),
        }
        serde_json::to_vec(&Timestamped {
            inner: WireBuildEvent::Build(WireBuild {
                build_id: self.build_id,
                session_id: self.session_id,
                local_working_dir: &self.local_working_dir,
                git_sources: &self.git_sources,
                prev_git_sources: &self.prev_git_sources,
                dataflow_descriptor: &self.dataflow_descriptor,
                nodes_on_machine: &self.nodes_on_machine,
                uv: self.uv,
                user_configs,
            }),
            timestamp,
        })
    }

    /// Restore optional per-node `user_configs` sent alongside a `Build`
    /// command inside a raw coordinator WS envelope (`{"params": {"inner": {"Build": {"user_configs": ...}}}}`).
    ///
    /// Parses only the `user_configs` overlay so `u128` timestamps in the outer
    /// envelope are untouched.
    #[doc(hidden)]
    pub fn restore_user_configs_from_ws_json(&mut self, ws_json: &str) -> Result<(), String> {
        #[derive(serde::Deserialize)]
        struct BuildOverlay {
            #[serde(default)]
            user_configs: BTreeMap<NodeId, String>,
        }
        #[derive(serde::Deserialize)]
        struct InnerOverlay {
            #[serde(rename = "Build", default)]
            build: Option<BuildOverlay>,
        }
        #[derive(serde::Deserialize)]
        struct ParamsOverlay {
            inner: InnerOverlay,
        }
        #[derive(serde::Deserialize)]
        struct EnvelopeOverlay {
            params: ParamsOverlay,
        }

        let overlay: EnvelopeOverlay = serde_json::from_str(ws_json)
            .map_err(|err| format!("failed to parse build user_configs overlay: {err}"))?;
        let Some(build_overlay) = overlay.params.inner.build else {
            return Ok(());
        };
        self.apply_user_configs_yaml(&build_overlay.user_configs)
    }

    /// Decode a bare `Timestamped<DaemonCoordinatorEvent::Build(_)>` JSON
    /// payload produced by [`Self::encode_timestamped_event`], restoring any
    /// attached `user_configs` onto `dataflow_descriptor.nodes`.
    #[doc(hidden)]
    pub fn decode_timestamped_event(
        bytes: &[u8],
    ) -> Result<Timestamped<DaemonCoordinatorEvent>, serde_json::Error> {
        let mut event: Timestamped<DaemonCoordinatorEvent> = serde_json::from_slice(bytes)?;
        if let DaemonCoordinatorEvent::Build(ref mut build) = event.inner {
            #[derive(serde::Deserialize)]
            struct BuildOverlay {
                #[serde(default)]
                user_configs: BTreeMap<NodeId, String>,
            }
            #[derive(serde::Deserialize)]
            struct InnerOverlay {
                #[serde(rename = "Build", default)]
                build: Option<BuildOverlay>,
            }
            #[derive(serde::Deserialize)]
            struct TimestampedOverlay {
                inner: InnerOverlay,
            }
            let overlay: TimestampedOverlay = serde_json::from_slice(bytes)?;
            if let Some(build_overlay) = overlay.inner.build {
                build
                    .apply_user_configs_yaml(&build_overlay.user_configs)
                    .map_err(serde::de::Error::custom)?;
            }
        }
        Ok(event)
    }

    fn apply_user_configs_yaml(
        &mut self,
        user_configs: &BTreeMap<NodeId, String>,
    ) -> Result<(), String> {
        for (node_id, yaml) in user_configs {
            if !self.nodes_on_machine.contains(node_id) {
                continue;
            }
            if let Some(node) = self
                .dataflow_descriptor
                .nodes
                .iter_mut()
                .find(|n| &n.id == node_id)
            {
                let parsed =
                    crate::descriptor::NodeUserConfig::from_yaml_text(yaml).map_err(|err| {
                        format!("invalid user_config YAML for node `{node_id}`: {err}")
                    })?;
                node.config = Some(parsed);
            }
        }
        Ok(())
    }
}

#[derive(Debug, serde::Deserialize, serde::Serialize)]
pub struct SpawnDataflowNodes {
    pub build_id: Option<BuildId>,
    pub session_id: SessionId,
    pub dataflow_id: DataflowId,
    /// Allows overwriting the base working dir when CLI and daemon are
    /// running on the same machine.
    ///
    /// Must not be used for multi-machine dataflows.
    ///
    /// Note that nodes with git sources still use a subdirectory of
    /// the base working dir.
    pub local_working_dir: Option<PathBuf>,
    pub nodes: BTreeMap<NodeId, ResolvedNode>,
    #[serde(serialize_with = "crate::descriptor::serialize_without_path_fallback")]
    pub dataflow_descriptor: Descriptor,
    pub spawn_nodes: BTreeSet<NodeId>,
    pub uv: bool,
    pub write_events_to: Option<PathBuf>,
    /// Reserved for wire compatibility. Daemons currently build locally.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub artifact_base_url: Option<String>,
}

#[cfg(test)]
mod register_result_tests {
    use super::*;

    /// A daemon built before `peer_zenoh_endpoints` existed sends a reply
    /// without the field. It must still decode — into "no peers to dial" —
    /// rather than failing registration outright, which would take the whole
    /// daemon down over a field it does not need.
    #[test]
    fn a_reply_without_peer_endpoints_decodes_as_no_peers() {
        let legacy = r#"{"Ok":{"daemon_id":{"machine_id":"A","uuid":"00000000-0000-0000-0000-000000000001"}}}"#;
        let decoded: RegisterResult =
            serde_json::from_str(legacy).expect("legacy register reply must stay decodable");
        let (_, peers) = decoded.into_parts().expect("legacy reply is Ok");
        assert!(peers.is_empty());
    }

    #[test]
    fn peer_endpoints_round_trip() {
        let peers = vec!["tcp/10.0.2.100:5456".to_string()];
        let encoded = serde_json::to_string(&RegisterResult::Ok {
            daemon_id: DaemonId::new(Some("A".to_string())),
            peer_zenoh_endpoints: peers.clone(),
        })
        .expect("serialize");
        let decoded: RegisterResult = serde_json::from_str(&encoded).expect("deserialize");
        assert_eq!(decoded.into_parts().expect("ok").1, peers);
    }

    /// `to_result` is the id-only convenience over `into_parts`; an `Err` reply
    /// must stay an error through both.
    #[test]
    fn an_error_reply_is_an_error_through_both_accessors() {
        assert!(RegisterResult::Err("nope".into()).to_result().is_err());
        assert!(RegisterResult::Err("nope".into()).into_parts().is_err());
    }
}

#[cfg(test)]
mod path_fallback_tests {
    use super::*;
    use crate::descriptor::{CoreNodeKind, CustomNode, Node};

    #[test]
    fn daemon_wire_descriptor_stays_legacy_while_resolved_node_keeps_fallback() {
        let id: NodeId = "module.worker".parse().unwrap();
        let mut node = Node::new(id.clone());
        node.path = Some("modules/worker".into());
        node.path_fallback = Some("worker".into());
        let descriptor = Descriptor::new(vec![node]);
        let mut custom = CustomNode::new("modules/worker".into());
        custom.path_fallback = Some("worker".into());
        let resolved = ResolvedNode::new(id.clone(), CoreNodeKind::Custom(custom));
        let spawn = SpawnDataflowNodes {
            build_id: None,
            session_id: SessionId::generate(),
            dataflow_id: DataflowId::from(uuid::Uuid::new_v4()),
            local_working_dir: None,
            nodes: BTreeMap::from([(id.clone(), resolved)]),
            dataflow_descriptor: descriptor.clone(),
            spawn_nodes: BTreeSet::from([id]),
            uv: false,
            write_events_to: None,
            artifact_base_url: None,
        };
        let build = BuildDataflowNodes {
            build_id: BuildId::generate(),
            session_id: SessionId::generate(),
            local_working_dir: None,
            git_sources: BTreeMap::new(),
            prev_git_sources: BTreeMap::new(),
            dataflow_descriptor: descriptor.clone(),
            nodes_on_machine: BTreeSet::new(),
            uv: false,
        };
        let spawn_json = serde_json::to_value(&spawn).unwrap();
        let build_json = serde_json::to_value(&build).unwrap();
        let mut legacy = descriptor;
        legacy.nodes[0].path_fallback = None;
        let legacy = serde_json::to_value(legacy).unwrap();
        assert_eq!(spawn_json["dataflow_descriptor"], legacy);
        assert_eq!(build_json["dataflow_descriptor"], legacy);
        let decoded: SpawnDataflowNodes = serde_json::from_value(spawn_json).unwrap();
        let CoreNodeKind::Custom(custom) = &decoded.nodes.values().next().unwrap().kind else {
            panic!("expected a custom node");
        };
        assert_eq!(custom.path_fallback.as_deref(), Some("worker"));
    }

    #[test]
    fn daemon_wire_descriptor_strips_config_while_resolved_node_preserves_yaml() {
        let id: NodeId = "worker".parse().unwrap();
        let rich = crate::descriptor::NodeUserConfig::from_yaml_text(
            "{ gain: .nan, limit: -.inf, tagged: !secret abc, 1: numeric-key }",
        )
        .unwrap();
        let mut node = Node::new(id.clone());
        node.path = Some("./worker".into());
        node.config = Some(rich.clone());
        let descriptor = Descriptor::new(vec![node.clone()]);

        let custom = CustomNode::new("./worker".into());
        let mut resolved = ResolvedNode::new(id.clone(), CoreNodeKind::Custom(custom));
        resolved.config = Some(rich.clone());

        let spawn = SpawnDataflowNodes {
            build_id: None,
            session_id: SessionId::generate(),
            dataflow_id: DataflowId::from(uuid::Uuid::new_v4()),
            local_working_dir: None,
            nodes: BTreeMap::from([(id.clone(), resolved.clone())]),
            dataflow_descriptor: descriptor.clone(),
            spawn_nodes: BTreeSet::from([id.clone()]),
            uv: false,
            write_events_to: None,
            artifact_base_url: None,
        };
        let build = BuildDataflowNodes {
            build_id: BuildId::generate(),
            session_id: SessionId::generate(),
            local_working_dir: None,
            git_sources: BTreeMap::new(),
            prev_git_sources: BTreeMap::new(),
            dataflow_descriptor: descriptor.clone(),
            nodes_on_machine: BTreeSet::new(),
            uv: false,
        };
        let mut wire_unresolved_node = node;
        wire_unresolved_node.config = None;
        let replace = DaemonCoordinatorEvent::ReplaceNode {
            dataflow_id: DataflowId::from(uuid::Uuid::new_v4()),
            node: resolved.clone(),
            unresolved_node: wire_unresolved_node,
            uv: false,
            grace_duration: None,
        };

        let spawn_json = serde_json::to_value(&spawn).unwrap();
        let build_json = serde_json::to_value(&build).unwrap();
        let replace_json = serde_json::to_value(&replace).unwrap();

        assert!(
            spawn_json["dataflow_descriptor"]["nodes"][0]
                .get("config")
                .is_none()
        );
        assert!(
            build_json["dataflow_descriptor"]["nodes"][0]
                .get("config")
                .is_none()
        );
        assert!(
            replace_json["ReplaceNode"]["unresolved_node"]
                .get("config")
                .is_none()
        );

        let decoded_spawn: SpawnDataflowNodes = serde_json::from_value(spawn_json).unwrap();
        assert_eq!(decoded_spawn.nodes[&id].config.as_ref(), Some(&rich));

        let decoded_replace: DaemonCoordinatorEvent = serde_json::from_value(replace_json).unwrap();
        let DaemonCoordinatorEvent::ReplaceNode {
            node: decoded_node,
            unresolved_node,
            ..
        } = decoded_replace
        else {
            panic!("expected ReplaceNode");
        };
        assert_eq!(decoded_node.config.as_ref(), Some(&rich));
        assert_eq!(unresolved_node.config, None);
    }

    #[test]
    fn build_event_carries_local_machine_user_configs_and_preserves_u128_hlc() {
        let rich = crate::descriptor::NodeUserConfig::from_yaml_text(
            "{ rate_hz: 100, timeout_s: .inf, secret: !tag abc }",
        )
        .unwrap();
        let other_cfg =
            crate::descriptor::NodeUserConfig::from_yaml_text("{ secret: other-machine }").unwrap();
        let local_id: NodeId = "local_git".to_string().into();

        let mut descriptor: Descriptor = serde_yaml::from_str(
            "nodes:\n  - id: local_git\n    path: ./a\n  - id: remote_git\n    path: ./b\n",
        )
        .unwrap();
        descriptor.nodes[0].config = Some(rich.clone());
        descriptor.nodes[1].config = Some(other_cfg);

        let build = BuildDataflowNodes {
            build_id: BuildId::generate(),
            session_id: SessionId::generate(),
            local_working_dir: None,
            git_sources: BTreeMap::new(),
            prev_git_sources: BTreeMap::new(),
            dataflow_descriptor: descriptor,
            nodes_on_machine: BTreeSet::from([local_id.clone()]),
            uv: false,
        };

        let ts = uhlc::HLC::default().new_timestamp();

        // Legacy daemon (`include_user_configs = false`): no `user_configs` on wire.
        let legacy_bytes = build.encode_timestamped_event(ts, false).unwrap();
        let legacy_str = String::from_utf8(legacy_bytes).unwrap();
        assert!(!legacy_str.contains("user_configs"));
        assert!(!legacy_str.contains("other-machine"));

        // Capable daemon (`include_user_configs = true`): carries ONLY local
        // machine's node configs, keeps `dataflow_descriptor` stripped, and
        // preserves `uhlc::Timestamp`.
        let wire_bytes = build.encode_timestamped_event(ts, true).unwrap();
        let wire_str = String::from_utf8(wire_bytes.clone()).unwrap();
        assert!(wire_str.contains("user_configs"));
        assert!(!wire_str.contains("other-machine"));

        let decoded = BuildDataflowNodes::decode_timestamped_event(&wire_bytes).unwrap();
        assert_eq!(decoded.timestamp, ts);
        let DaemonCoordinatorEvent::Build(decoded_build) = decoded.inner else {
            panic!("expected Build event");
        };
        assert_eq!(
            decoded_build.dataflow_descriptor.nodes[0].config.as_ref(),
            Some(&rich)
        );
        assert_eq!(decoded_build.dataflow_descriptor.nodes[1].config, None);

        // WS envelope overlay path used by `binaries/daemon/src/coordinator.rs`.
        let ws_envelope = format!(
            r#"{{"id":"00000000-0000-0000-0000-000000000001","method":"daemon_command","params":{wire_str}}}"#
        );
        let mut plain: Timestamped<DaemonCoordinatorEvent> =
            serde_json::from_slice(&wire_bytes).unwrap();
        let DaemonCoordinatorEvent::Build(ref mut plain_build) = plain.inner else {
            panic!("expected Build");
        };
        assert_eq!(plain_build.dataflow_descriptor.nodes[0].config, None);
        plain_build
            .restore_user_configs_from_ws_json(&ws_envelope)
            .unwrap();
        assert_eq!(
            plain_build.dataflow_descriptor.nodes[0].config.as_ref(),
            Some(&rich)
        );
        assert_eq!(plain_build.dataflow_descriptor.nodes[1].config, None);
    }
}
