use std::{collections::BTreeMap, path::PathBuf, time::Duration};

use uuid::Uuid;

use crate::{
    BuildId, SessionId,
    common::GitSource,
    descriptor::Descriptor,
    id::{DataId, NodeId, OperatorId},
};

#[allow(clippy::large_enum_variant)]
#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub enum ControlRequest {
    Build {
        session_id: SessionId,
        #[serde(serialize_with = "crate::descriptor::serialize_without_path_fallback")]
        dataflow: Descriptor,
        git_sources: BTreeMap<NodeId, GitSource>,
        prev_git_sources: BTreeMap<NodeId, GitSource>,
        /// Allows overwriting the base working dir when CLI and daemon are
        /// running on the same machine.
        ///
        /// Must not be used for multi-machine dataflows.
        ///
        /// Note that nodes with git sources still use a subdirectory of
        /// the base working dir.
        local_working_dir: Option<PathBuf>,
        uv: bool,
    },
    WaitForBuild {
        build_id: BuildId,
    },
    Start {
        build_id: Option<BuildId>,
        session_id: SessionId,
        #[serde(serialize_with = "crate::descriptor::serialize_without_path_fallback")]
        dataflow: Descriptor,
        name: Option<String>,
        /// Allows overwriting the base working dir when CLI and daemon are
        /// running on the same machine.
        ///
        /// Must not be used for multi-machine dataflows.
        ///
        /// Note that nodes with git sources still use a subdirectory of
        /// the base working dir.
        local_working_dir: Option<PathBuf>,
        uv: bool,
        write_events_to: Option<PathBuf>,
    },
    WaitForSpawn {
        dataflow_id: Uuid,
    },
    Reload {
        dataflow_id: Uuid,
        node_id: NodeId,
        operator_id: Option<OperatorId>,
    },
    Check {
        dataflow_uuid: Uuid,
    },
    Stop {
        dataflow_uuid: Uuid,
        grace_duration: Option<Duration>,
        #[serde(default)]
        force: bool,
    },
    StopByName {
        name: String,
        grace_duration: Option<Duration>,
        #[serde(default)]
        force: bool,
    },
    Restart {
        dataflow_uuid: Uuid,
        grace_duration: Option<Duration>,
        #[serde(default)]
        force: bool,
    },
    RestartByName {
        name: String,
        grace_duration: Option<Duration>,
        #[serde(default)]
        force: bool,
    },
    Logs {
        uuid: Option<Uuid>,
        name: Option<String>,
        node: String,
        tail: Option<usize>,
    },
    Destroy,
    List,
    /// Remove fully-completed dataflows from the coordinator's state.
    ///
    /// A dataflow is considered fully completed when no daemon is still
    /// running it (i.e. it's no longer in `running_dataflows`). Multi-daemon
    /// dataflows that are still finishing — where some daemons have reported
    /// results but others haven't — are intentionally skipped so their final
    /// status is computed correctly when the last daemon completes.
    ///
    /// Candidates are enumerated from BOTH the in-memory
    /// `dataflow_results` map AND the persisted store
    /// (`Succeeded` / `Failed` records). This lets a restarted
    /// coordinator still reap historical rows that exist only on
    /// disk — the recovery loop intentionally does not reload them
    /// into memory, so without the persisted-store pass they would
    /// otherwise sit in redb forever and never become reachable for
    /// `dora clean`. If the persisted-store enumeration itself
    /// errors, the entire request fails with
    /// [`ControlRequestReply::Error`](crate::coordinator_to_cli::ControlRequestReply::Error) and no in-memory state is
    /// mutated — degrading silently to in-memory-only would let the
    /// CLI claim "nothing to clean" while historical rows are still
    /// sitting on disk.
    ///
    /// For each cleaned dataflow the coordinator removes its persisted
    /// record first and only then mutates in-memory state, so the reply
    /// reflects what was actually persisted. The response is
    /// [`ControlRequestReply::CleanResult`](crate::coordinator_to_cli::ControlRequestReply::CleanResult) carrying two separate
    /// lists: `cleaned` for dataflows whose redb row (and every
    /// `dora param` row owned by it — the persisted-store delete
    /// cascades) is gone, and `failed` for dataflows whose
    /// persisted-store delete errored. In-memory entries for failed
    /// candidates are preserved so a later `dora clean` can retry;
    /// they show up in `failed`, not `cleaned`, so the CLI can tell
    /// "nothing eligible" apart from "all candidates failed to
    /// clean". Logs and archived descriptors for successfully cleaned
    /// dataflows are no longer available afterward. Cached build
    /// results (`finished_builds`) are intentionally not touched —
    /// clearing them would break concurrent `dora build` calls with
    /// "unknown build id" errors.
    Clean,
    Info {
        dataflow_uuid: Uuid,
    },
    DaemonConnected,
    ConnectedMachines,
    LogSubscribe {
        dataflow_id: Uuid,
        level: log::LevelFilter,
    },
    BuildLogSubscribe {
        build_id: BuildId,
        level: log::LevelFilter,
    },
    CliAndDefaultDaemonOnSameMachine,
    GetNodeInfo,
    /// Constructed through [`ControlRequest::topic_subscribe`], not by
    /// literal: the variant is `#[non_exhaustive]` so that the *next* field
    /// added here is a minor change rather than a 2.0 (see
    /// [`RegisterResult::Ok`](crate::coordinator_to_daemon::RegisterResult::Ok)).
    #[non_exhaustive]
    TopicSubscribe {
        dataflow_id: Uuid,
        topics: Vec<(NodeId, DataId)>,
        /// Binary-frame encoding the client speaks, see
        /// [`TOPIC_DATA_PROTOCOL_VERSION`](crate::TOPIC_DATA_PROTOCOL_VERSION).
        ///
        /// `None` means the client predates the handshake and therefore speaks
        /// the bincode encoding; the coordinator rejects it rather than let it
        /// misparse postcard frames.
        #[serde(default)]
        protocol_version: Option<u16>,
    },
    TopicUnsubscribe {
        subscription_id: Uuid,
    },
    GetTraces,
    GetTraceSpans {
        trace_id: String,
    },
    /// Restart a specific node without stopping the entire dataflow.
    RestartNode {
        dataflow_id: Uuid,
        node_id: NodeId,
        grace_duration: Option<Duration>,
    },
    /// Stop a specific node without stopping the entire dataflow.
    StopNode {
        dataflow_id: Uuid,
        node_id: NodeId,
        grace_duration: Option<Duration>,
    },
    /// Publish a message to a topic (for debugging/testing).
    ///
    /// The coordinator serializes the JSON data into Arrow format and
    /// publishes it to Zenoh on the appropriate topic key.
    TopicPublish {
        dataflow_id: Uuid,
        node_id: NodeId,
        output_id: DataId,
        /// JSON data to publish (will be converted to Arrow UInt8 array)
        data_json: String,
    },
    /// List runtime parameters for a node.
    GetParams {
        dataflow_id: Uuid,
        node_id: NodeId,
    },
    /// Get a single runtime parameter value.
    GetParam {
        dataflow_id: Uuid,
        node_id: NodeId,
        key: String,
    },
    /// Set a runtime parameter on a node.
    SetParam {
        dataflow_id: Uuid,
        node_id: NodeId,
        key: String,
        value: serde_json::Value,
    },
    /// Delete a runtime parameter from a node.
    DeleteParam {
        dataflow_id: Uuid,
        node_id: NodeId,
        key: String,
    },
    // --- Dynamic Topology ---
    /// Add a node to a running dataflow.
    AddNode {
        dataflow_id: Uuid,
        node: crate::descriptor::Node,
    },
    /// Remove a node from a running dataflow.
    RemoveNode {
        dataflow_id: Uuid,
        node_id: NodeId,
        grace_duration: Option<std::time::Duration>,
    },
    /// Atomically replace a running node with a new definition under the
    /// same id (dora-rs/dora#2927). The replacement must keep the node's
    /// edges (same input mappings, outputs covering every mapped output);
    /// a spawn failure leaves the current incarnation running.
    ReplaceNode {
        dataflow_id: Uuid,
        node: crate::descriptor::Node,
        grace_duration: Option<std::time::Duration>,
    },
    /// Add a mapping (connection) between two nodes in a running dataflow.
    AddMapping {
        dataflow_id: Uuid,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    /// Remove a mapping (connection) between two nodes in a running dataflow.
    RemoveMapping {
        dataflow_id: Uuid,
        source_node: NodeId,
        source_output: DataId,
        target_node: NodeId,
        target_input: DataId,
    },
    /// Protocol version handshake. Sent by the CLI as its first request
    /// after connecting so the coordinator can reject version-mismatched
    /// clients before they exchange incompatible messages
    /// (dora-rs/adora#151).
    ///
    /// The coordinator replies with either
    /// [`ControlRequestReply::HelloOk`](crate::coordinator_to_cli::ControlRequestReply::HelloOk) carrying its own crate version,
    /// or [`ControlRequestReply::Error`](crate::coordinator_to_cli::ControlRequestReply::Error) with a human-readable mismatch
    /// message.
    Hello {
        dora_version: semver::Version,
    },
}

impl ControlRequest {
    /// Build a Hello request stamped with the current crate version of
    /// `dora-message` (the wire-protocol version).
    pub fn hello() -> Self {
        Self::Hello {
            dora_version: crate::current_crate_version(),
        }
    }

    /// Subscribe to `topics` of a running dataflow, stamped with the
    /// binary-frame encoding this crate speaks
    /// ([`TOPIC_DATA_PROTOCOL_VERSION`](crate::TOPIC_DATA_PROTOCOL_VERSION)).
    pub fn topic_subscribe(dataflow_id: Uuid, topics: Vec<(NodeId, DataId)>) -> Self {
        Self::TopicSubscribe {
            dataflow_id,
            topics,
            protocol_version: Some(crate::TOPIC_DATA_PROTOCOL_VERSION),
        }
    }
}

/// Check whether a CLI-reported dora version is compatible with this
/// coordinator's crate version. Returns `Ok(())` on success or a
/// human-readable error describing the mismatch.
pub fn check_cli_version(cli_version: &semver::Version) -> Result<(), String> {
    let crate_version = crate::current_crate_version();
    if crate::versions_compatible(&crate_version, cli_version)? {
        Ok(())
    } else {
        Err(format!(
            "dora version mismatch: CLI v{cli_version} is not compatible \
             with coordinator v{crate_version}. Upgrade the component that \
             is behind (usually the CLI) so both sides share a semver-compatible \
             version."
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ---- dora-rs/adora#151: CLI ↔ coordinator protocol version handshake ----

    #[test]
    fn hello_stamps_current_crate_version() {
        let req = ControlRequest::hello();
        match req {
            ControlRequest::Hello { dora_version } => {
                assert_eq!(dora_version, crate::current_crate_version());
            }
            other => panic!("expected Hello, got {other:?}"),
        }
    }

    #[test]
    fn topic_subscribe_stamps_current_protocol_version() {
        assert!(matches!(
            ControlRequest::topic_subscribe(Uuid::nil(), vec![]),
            ControlRequest::TopicSubscribe {
                protocol_version: Some(crate::TOPIC_DATA_PROTOCOL_VERSION),
                ..
            }
        ));
    }

    /// The wire property the `#[non_exhaustive]` on `TopicSubscribe` is there
    /// to let us rely on: a request from a *newer* CLI carrying a field this
    /// coordinator does not know still decodes, and one from an *older* CLI
    /// missing a `#[serde(default)]` field decodes too. Together they are what
    /// make appending such a field a minor change.
    #[test]
    fn topic_subscribe_tolerates_unknown_and_missing_fields() {
        let newer = r#"{"TopicSubscribe":{"dataflow_id":"00000000-0000-0000-0000-000000000000","topics":[],"protocol_version":2,"mode":"metadata-only"}}"#;
        let older = r#"{"TopicSubscribe":{"dataflow_id":"00000000-0000-0000-0000-000000000000","topics":[]}}"#;
        for (label, json, expected_version) in [("newer", newer, Some(2)), ("older", older, None)] {
            let req: ControlRequest = serde_json::from_str(json)
                .unwrap_or_else(|e| panic!("{label} peer's request must decode: {e}"));
            match req {
                ControlRequest::TopicSubscribe {
                    protocol_version, ..
                } => assert_eq!(protocol_version, expected_version, "{label}"),
                other => panic!("expected TopicSubscribe, got {other:?}"),
            }
        }
    }

    #[test]
    fn check_cli_version_accepts_matching_version() {
        let same = crate::current_crate_version();
        assert!(check_cli_version(&same).is_ok());
    }

    #[test]
    fn check_cli_version_rejects_incompatible_major_bump() {
        // Semver allows same-major patch bumps but not major jumps.
        let current = crate::current_crate_version();
        let incompatible = semver::Version::new(current.major + 1, 0, 0);
        let err = check_cli_version(&incompatible).expect_err("major bump should reject");
        assert!(
            err.contains("version mismatch"),
            "error must mention mismatch: {err}"
        );
        assert!(err.contains("CLI v"), "error must include CLI version");
    }

    #[test]
    fn check_cli_version_accepts_compatible_patch_bump() {
        // A patch bump on the same major is always semver-compatible.
        let current = crate::current_crate_version();
        let patched = semver::Version::new(current.major, current.minor, current.patch + 1);
        assert!(check_cli_version(&patched).is_ok());
    }

    #[test]
    fn hello_roundtrips_through_json() {
        // The handshake is sent as JSON over the WS control channel,
        // so the enum variant must survive a roundtrip with preserved
        // version fidelity.
        let req = ControlRequest::hello();
        let json = serde_json::to_string(&req).expect("serialize");
        let decoded: ControlRequest = serde_json::from_str(&json).expect("deserialize");
        match decoded {
            ControlRequest::Hello { dora_version } => {
                assert_eq!(dora_version, crate::current_crate_version());
            }
            other => panic!("expected Hello, got {other:?}"),
        }
    }
}

impl ControlRequest {
    /// Encode a JSON control request, keeping fallback commands and per-node
    /// `config:` blocks (as YAML text) beside the strict descriptor/node. Use
    /// this at the WebSocket boundary to preserve the stable Rust enum and its
    /// ordinary serde representation.
    pub fn to_wire_value(&self) -> Result<serde_json::Value, serde_json::Error> {
        match self {
            Self::Build { dataflow, .. } | Self::Start { dataflow, .. } => {
                let mut value = serde_json::to_value(self)?;
                let kind = match self {
                    Self::Build { .. } => "Build",
                    Self::Start { .. } => "Start",
                    _ => unreachable!(),
                };
                let fallbacks = dataflow.path_fallbacks();
                let user_configs = dataflow
                    .user_configs_yaml()
                    .map_err(serde::ser::Error::custom)?;
                if !fallbacks.is_empty() || !user_configs.is_empty() {
                    let payload = value
                        .get_mut(kind)
                        .and_then(serde_json::Value::as_object_mut)
                        .ok_or_else(|| {
                            <serde_json::Error as serde::ser::Error>::custom(
                                "invalid control request shape",
                            )
                        })?;
                    if !fallbacks.is_empty() {
                        payload.insert("path_fallbacks".into(), serde_json::to_value(fallbacks)?);
                    }
                    if !user_configs.is_empty() {
                        payload.insert("user_configs".into(), serde_json::to_value(user_configs)?);
                    }
                }
                Ok(value)
            }
            Self::AddNode { dataflow_id, node } => {
                let yaml = node
                    .config
                    .as_ref()
                    .map(|c| c.to_yaml_text().map_err(serde::ser::Error::custom))
                    .transpose()?;
                let mut stripped_node = node.clone();
                stripped_node.path_fallback = None;
                stripped_node.config = None;
                let mut value = serde_json::to_value(&Self::AddNode {
                    dataflow_id: *dataflow_id,
                    node: stripped_node,
                })?;
                if let Some(yaml) = yaml {
                    let payload = value
                        .get_mut("AddNode")
                        .and_then(serde_json::Value::as_object_mut)
                        .ok_or_else(|| {
                            <serde_json::Error as serde::ser::Error>::custom(
                                "invalid control request shape",
                            )
                        })?;
                    payload.insert("user_config".into(), serde_json::Value::String(yaml));
                }
                Ok(value)
            }
            Self::ReplaceNode {
                dataflow_id,
                node,
                grace_duration,
            } => {
                let yaml = node
                    .config
                    .as_ref()
                    .map(|c| c.to_yaml_text().map_err(serde::ser::Error::custom))
                    .transpose()?;
                let mut stripped_node = node.clone();
                stripped_node.path_fallback = None;
                stripped_node.config = None;
                let mut value = serde_json::to_value(&Self::ReplaceNode {
                    dataflow_id: *dataflow_id,
                    node: stripped_node,
                    grace_duration: *grace_duration,
                })?;
                if let Some(yaml) = yaml {
                    let payload = value
                        .get_mut("ReplaceNode")
                        .and_then(serde_json::Value::as_object_mut)
                        .ok_or_else(|| {
                            <serde_json::Error as serde::ser::Error>::custom(
                                "invalid control request shape",
                            )
                        })?;
                    payload.insert("user_config".into(), serde_json::Value::String(yaml));
                }
                Ok(value)
            }
            _ => serde_json::to_value(self),
        }
    }

    /// Decode a JSON control request and restore its optional fallback map and
    /// per-node `config:` YAML blocks. Unknown node ids, malformed maps and
    /// conflicting values are request errors; the coordinator's normal
    /// descriptor validation checks the names and node kinds before building or
    /// starting anything.
    pub fn from_wire_value(mut value: serde_json::Value) -> Result<Self, serde_json::Error> {
        let mut path_fallbacks_raw = None;
        let mut user_configs_raw = None;
        let mut single_user_config_raw = None;
        if let Some(map) = value.as_object_mut()
            && let Some((kind, payload)) = map.iter_mut().next()
            && let Some(payload) = payload.as_object_mut()
        {
            if kind == "Build" || kind == "Start" {
                path_fallbacks_raw = payload.remove("path_fallbacks");
                user_configs_raw = payload.remove("user_configs");
            } else if kind == "AddNode" || kind == "ReplaceNode" {
                single_user_config_raw = payload.remove("user_config");
            }
        }
        let fallbacks: BTreeMap<NodeId, String> = match path_fallbacks_raw {
            Some(metadata) => serde_json::from_value(metadata)?,
            None => BTreeMap::new(),
        };
        let user_configs: BTreeMap<NodeId, String> = match user_configs_raw {
            Some(metadata) => serde_json::from_value(metadata)?,
            None => BTreeMap::new(),
        };
        let single_user_config: Option<String> = match single_user_config_raw {
            Some(metadata) => Some(serde_json::from_value(metadata)?),
            None => None,
        };
        let mut request: Self =
            crate::descriptor::without_env_expansion(|| serde_json::from_value(value))?;
        match &mut request {
            Self::Build { dataflow, .. } | Self::Start { dataflow, .. } => {
                for (id, fallback) in fallbacks {
                    let node = dataflow
                        .nodes
                        .iter_mut()
                        .find(|node| node.id == id)
                        .ok_or_else(|| {
                            <serde_json::Error as serde::de::Error>::custom(format!(
                                "path fallback refers to unknown node `{id}`"
                            ))
                        })?;
                    if node
                        .path_fallback
                        .as_ref()
                        .is_some_and(|existing| existing != &fallback)
                    {
                        return Err(<serde_json::Error as serde::de::Error>::custom(format!(
                            "conflicting path fallbacks for node `{id}`"
                        )));
                    }
                    node.path_fallback = Some(fallback);
                }
                for (id, yaml) in user_configs {
                    let config = crate::descriptor::NodeUserConfig::from_yaml_text(&yaml)
                        .map_err(serde::de::Error::custom)?;
                    let node = dataflow
                        .nodes
                        .iter_mut()
                        .find(|node| node.id == id)
                        .ok_or_else(|| {
                            <serde_json::Error as serde::de::Error>::custom(format!(
                                "user config refers to unknown node `{id}`"
                            ))
                        })?;
                    if node
                        .config
                        .as_ref()
                        .is_some_and(|existing| existing != &config)
                    {
                        return Err(<serde_json::Error as serde::de::Error>::custom(format!(
                            "conflicting user configs for node `{id}`"
                        )));
                    }
                    node.config = Some(config);
                }
            }
            Self::AddNode { node, .. } | Self::ReplaceNode { node, .. } => {
                if let Some(yaml) = single_user_config {
                    let config = crate::descriptor::NodeUserConfig::from_yaml_text(&yaml)
                        .map_err(serde::de::Error::custom)?;
                    if node
                        .config
                        .as_ref()
                        .is_some_and(|existing| existing != &config)
                    {
                        return Err(<serde_json::Error as serde::de::Error>::custom(format!(
                            "conflicting user configs for node `{}`",
                            node.id
                        )));
                    }
                    node.config = Some(config);
                }
            }
            _ => {}
        }
        Ok(request)
    }
}

#[cfg(test)]
mod path_fallback_tests {
    use super::*;
    use crate::descriptor::{EnvValue, Node};

    fn requests() -> [ControlRequest; 2] {
        let mut node = Node::new("module.worker".parse().unwrap());
        node.path = Some("modules/worker".into());
        node.path_fallback = Some("worker".into());
        let dataflow = Descriptor::new(vec![node]);
        [
            ControlRequest::Build {
                session_id: SessionId::generate(),
                dataflow: dataflow.clone(),
                git_sources: BTreeMap::new(),
                prev_git_sources: BTreeMap::new(),
                local_working_dir: None,
                uv: false,
            },
            ControlRequest::Start {
                build_id: None,
                session_id: SessionId::generate(),
                dataflow,
                name: None,
                local_working_dir: None,
                uv: false,
                write_events_to: None,
            },
        ]
    }

    #[test]
    fn module_fallback_is_outside_the_control_request_descriptor() {
        for request in requests() {
            let value = request.to_wire_value().unwrap();
            let payload = value.as_object().unwrap().values().next().unwrap();
            let dataflow = match &request {
                ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } => {
                    dataflow
                }
                _ => unreachable!(),
            };
            let mut legacy = dataflow.clone();
            legacy.nodes[0].path_fallback = None;
            assert_eq!(payload["dataflow"], serde_json::to_value(&legacy).unwrap());
            assert_eq!(payload["path_fallbacks"]["module.worker"], "worker");
            let decoded: ControlRequest = ControlRequest::from_wire_value(value.clone()).unwrap();
            let restored = match decoded {
                ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } => {
                    dataflow
                }
                _ => unreachable!(),
            };
            assert_eq!(
                serde_json::to_value(&restored).unwrap(),
                serde_json::to_value(dataflow).unwrap()
            );
            let mut old_request = value;
            old_request
                .as_object_mut()
                .unwrap()
                .values_mut()
                .next()
                .unwrap()
                .as_object_mut()
                .unwrap()
                .remove("path_fallbacks");
            let old_request: ControlRequest = ControlRequest::from_wire_value(old_request).unwrap();
            let old_request = serde_json::to_value(old_request).unwrap();
            assert!(
                old_request
                    .as_object()
                    .unwrap()
                    .values()
                    .next()
                    .unwrap()
                    .get("path_fallbacks")
                    .is_none()
            );
        }
    }

    #[test]
    fn requests_without_fallback_keep_the_existing_json_shape() {
        for mut request in requests().into_iter().chain([ControlRequest::List]) {
            if let ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } =
                &mut request
            {
                dataflow.nodes[0].path_fallback = None;
            }
            let old = serde_json::to_value(&request).unwrap();
            assert_eq!(request.to_wire_value().unwrap(), old);
            let restored = ControlRequest::from_wire_value(old.clone()).unwrap();
            assert_eq!(serde_json::to_value(restored).unwrap(), old);
        }
    }

    /// An `env:` value whose CLI-side expansion contains `$` reaches the
    /// coordinator as the CLI expanded it, and still does after the
    /// coordinator forwards it, instead of being expanded again against the
    /// coordinator's environment (#3947). The variable is unset, so a second
    /// expansion would fail the decode.
    #[test]
    fn expanded_env_values_cross_the_wire_verbatim() {
        let expanded = EnvValue::String("${DORA_TEST_WIRE_SURELY_UNSET}/p$ss".into());
        for mut request in requests() {
            if let ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. } =
                &mut request
            {
                dataflow.env = Some(BTreeMap::from([("X".into(), expanded.clone())]));
                dataflow.nodes[0].env = Some(BTreeMap::from([("Y".into(), expanded.clone())]));
            }
            let wire = serde_json::to_vec(&request.to_wire_value().unwrap()).unwrap();
            let decoded =
                ControlRequest::from_wire_value(serde_json::from_slice(&wire).unwrap()).unwrap();
            let (ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. }) =
                decoded
            else {
                unreachable!()
            };
            // The coordinator -> daemon hop encodes the descriptor again.
            let forwarded: Descriptor =
                serde_json::from_str(&serde_json::to_string(&dataflow).unwrap()).unwrap();
            for d in [&dataflow, &forwarded] {
                assert_eq!(d.env.as_ref().unwrap()["X"], expanded);
                assert_eq!(d.nodes[0].env.as_ref().unwrap()["Y"], expanded);
            }
        }
    }

    /// A `$VAR` that a client puts on the wire itself is not resolved against
    /// the coordinator's environment, nor against the daemon's on the next hop,
    /// and `$$` is still a literal `$` (#4824). `PATH` is set in every process.
    #[test]
    fn env_references_on_the_wire_are_not_expanded() {
        let wire_env = serde_json::json!({
            "SET": "${PATH}",
            "BARE": "$PATH",
            "UNSET": "${DORA_TEST_WIRE_SURELY_UNSET}",
            "DEFAULT": "${DORA_TEST_WIRE_SURELY_UNSET:-x}",
            "ESCAPED": "p$$ss",
            "PORT": "8080",
        });
        let decoded_env = BTreeMap::from(
            [
                ("SET", EnvValue::String("${PATH}".into())),
                ("BARE", EnvValue::String("$PATH".into())),
                (
                    "UNSET",
                    EnvValue::String("${DORA_TEST_WIRE_SURELY_UNSET}".into()),
                ),
                (
                    "DEFAULT",
                    EnvValue::String("${DORA_TEST_WIRE_SURELY_UNSET:-x}".into()),
                ),
                ("ESCAPED", EnvValue::String("p$ss".into())),
                ("PORT", EnvValue::Integer(8080)),
            ]
            .map(|(key, value)| (key.to_owned(), value)),
        );
        for request in requests() {
            let mut wire = request.to_wire_value().unwrap();
            let payload = wire.as_object_mut().unwrap().values_mut().next().unwrap();
            payload["dataflow"]["env"] = wire_env.clone();
            payload["dataflow"]["nodes"][0]["env"] = wire_env.clone();
            let (ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. }) =
                ControlRequest::from_wire_value(wire).unwrap()
            else {
                unreachable!()
            };
            let forwarded: Descriptor =
                serde_json::from_str(&serde_json::to_string(&dataflow).unwrap()).unwrap();
            for d in [&dataflow, &forwarded] {
                assert_eq!(d.env.as_ref().unwrap(), &decoded_env);
                assert_eq!(d.nodes[0].env.as_ref().unwrap(), &decoded_env);
            }
        }
        // `dora node add` and `dora node replace` send a single node.
        for kind in ["AddNode", "ReplaceNode"] {
            let wire = serde_json::json!({kind: {
                "dataflow_id": Uuid::nil(),
                "node": {"id": "worker", "path": "worker", "env": wire_env.clone()},
            }});
            let (ControlRequest::AddNode { node, .. } | ControlRequest::ReplaceNode { node, .. }) =
                ControlRequest::from_wire_value(wire).unwrap()
            else {
                unreachable!()
            };
            assert_eq!(node.env.as_ref().unwrap(), &decoded_env);
        }
        // Only the control request decode is affected, not later ones.
        let expanded: EnvValue = serde_json::from_str("\"${PATH}\"").unwrap();
        assert_eq!(expanded.to_string(), std::env::var("PATH").unwrap());
    }

    #[test]
    fn malformed_path_fallback_metadata_is_a_decode_error() {
        for request in requests() {
            let original = request.to_wire_value().unwrap();
            for metadata in [
                serde_json::json!({"missing":"worker"}),
                serde_json::json!({"module.worker":42}),
                serde_json::Value::Null,
            ] {
                let mut value = original.clone();
                value.as_object_mut().unwrap().values_mut().next().unwrap()["path_fallbacks"] =
                    metadata;
                assert!(ControlRequest::from_wire_value(value).is_err());
            }
            let mut conflicting = original;
            conflicting
                .as_object_mut()
                .unwrap()
                .values_mut()
                .next()
                .unwrap()["dataflow"]["nodes"][0]["path_fallback"] = "other".into();
            assert!(ControlRequest::from_wire_value(conflicting).is_err());
        }
    }

    #[test]
    fn user_configs_are_outside_control_request_descriptor_and_keep_yaml_fidelity() {
        let rich_yaml = "{ gain: .nan, limit: -.inf, tagged: !secret abc, 1: numeric-key }";
        let config = crate::descriptor::NodeUserConfig::from_yaml_text(rich_yaml).unwrap();
        let mut node = Node::new("worker".parse().unwrap());
        node.path = Some("./worker".into());
        node.config = Some(config.clone());
        let dataflow = Descriptor::new(vec![node.clone()]);

        for request in [
            ControlRequest::Build {
                session_id: SessionId::generate(),
                dataflow: dataflow.clone(),
                git_sources: BTreeMap::new(),
                prev_git_sources: BTreeMap::new(),
                local_working_dir: None,
                uv: false,
            },
            ControlRequest::Start {
                build_id: None,
                session_id: SessionId::generate(),
                dataflow: dataflow.clone(),
                name: None,
                local_working_dir: None,
                uv: false,
                write_events_to: None,
            },
        ] {
            let value = request.to_wire_value().unwrap();
            let payload = value.as_object().unwrap().values().next().unwrap();
            assert!(
                payload["dataflow"]["nodes"][0].get("config").is_none(),
                "config must be stripped from wire dataflow: {payload}"
            );
            assert!(payload["user_configs"]["worker"].is_string());

            let wire = serde_json::to_vec(&value).unwrap();
            let decoded =
                ControlRequest::from_wire_value(serde_json::from_slice(&wire).unwrap()).unwrap();
            let (ControlRequest::Build { dataflow, .. } | ControlRequest::Start { dataflow, .. }) =
                decoded
            else {
                unreachable!()
            };
            assert_eq!(dataflow.nodes[0].config.as_ref(), Some(&config));
        }

        for request in [
            ControlRequest::AddNode {
                dataflow_id: Uuid::new_v4(),
                node: node.clone(),
            },
            ControlRequest::ReplaceNode {
                dataflow_id: Uuid::new_v4(),
                node: node.clone(),
                grace_duration: None,
            },
        ] {
            let value = request.to_wire_value().unwrap();
            let payload = value.as_object().unwrap().values().next().unwrap();
            assert!(
                payload["node"].get("config").is_none(),
                "config must be stripped from wire node: {payload}"
            );
            assert!(payload["user_config"].is_string());

            let wire = serde_json::to_vec(&value).unwrap();
            let decoded =
                ControlRequest::from_wire_value(serde_json::from_slice(&wire).unwrap()).unwrap();
            let (ControlRequest::AddNode { node, .. } | ControlRequest::ReplaceNode { node, .. }) =
                decoded
            else {
                unreachable!()
            };
            assert_eq!(node.config.as_ref(), Some(&config));
        }
    }

    #[test]
    fn malformed_user_config_metadata_is_a_decode_error() {
        let mut node = Node::new("worker".parse().unwrap());
        node.path = Some("./worker".into());
        node.config = Some(crate::descriptor::NodeUserConfig::from_yaml_text("rate: 10").unwrap());
        let start = ControlRequest::Start {
            build_id: None,
            session_id: SessionId::generate(),
            dataflow: Descriptor::new(vec![node.clone()]),
            name: None,
            local_working_dir: None,
            uv: false,
            write_events_to: None,
        };
        let original = start.to_wire_value().unwrap();
        for metadata in [
            serde_json::json!({"missing": "rate: 10"}),
            serde_json::json!({"worker": 42}),
            serde_json::Value::Null,
        ] {
            let mut value = original.clone();
            value["Start"]["user_configs"] = metadata;
            assert!(ControlRequest::from_wire_value(value).is_err());
        }
        let mut conflicting = original;
        conflicting["Start"]["dataflow"]["nodes"][0]["config"] = serde_json::json!({"rate": 20});
        assert!(ControlRequest::from_wire_value(conflicting).is_err());

        let add = ControlRequest::AddNode {
            dataflow_id: Uuid::new_v4(),
            node,
        };
        let mut add_conflict = add.to_wire_value().unwrap();
        add_conflict["AddNode"]["node"]["config"] = serde_json::json!({"rate": 20});
        assert!(ControlRequest::from_wire_value(add_conflict).is_err());
    }
}
