//! The configuration a daemon hands to the node or runtime it starts.
//!
//! These types never travel as positional postcard: a spawned node reads
//! [`NodeConfigV2`] as YAML from `DORA_NODE_CONFIG`, a runtime reads
//! [`RuntimeConfigV2`] as YAML from `DORA_RUNTIME_CONFIG`, and a dynamic node
//! receives it as JSON in
//! [`DynamicNodeConfigReplyV2`](crate::dynamic_node::DynamicNodeConfigReplyV2).
//! Their fields are named on the wire, so a field appended with
//! `#[serde(default)]` is compatible in both directions: an older peer
//! ignores the unknown key and a newer one fills in the default.
//!
//! They replace [`daemon_to_node::NodeConfig`](crate::daemon_to_node::NodeConfig)
//! and [`daemon_to_node::RuntimeConfig`](crate::daemon_to_node::RuntimeConfig),
//! which serialize to the same shape but are exhaustive structs, so adding a
//! field to them would break Rust code that builds or destructures them. The
//! old types stay unchanged for that code.

use std::{collections::BTreeMap, path::PathBuf};

use crate::{
    DataflowId,
    config::NodeRunConfig,
    daemon_to_node::{DaemonCommunication, OutputRouting},
    descriptor::OperatorDefinition,
    id::{DataId, NodeId},
};

/// The configuration of one node, passed from the daemon to the node.
///
/// Same serialized shape as
/// [`daemon_to_node::NodeConfig`](crate::daemon_to_node::NodeConfig), but
/// `#[non_exhaustive]` so that fields can be added in a minor release.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub struct NodeConfigV2 {
    pub dataflow_id: DataflowId,
    pub node_id: NodeId,
    pub run_config: NodeRunConfig,
    pub daemon_communication: Option<DaemonCommunication>,
    pub dataflow_descriptor: serde_yaml::Value,
    pub dynamic: bool,
    pub write_events_to: Option<PathBuf>,
    /// Number of times this node has been restarted. 0 on first run.
    #[serde(default)]
    pub restart_count: u32,
    /// Per-output data-plane routing for the startup handshake, computed by the
    /// daemon from the **actual** placement of the dataflow's nodes at spawn
    /// time (the descriptor's `deploy` section is intent, not placement — label
    /// scheduling can resolve differently).
    ///
    /// `None` means the node was spawned by an older daemon that doesn't
    /// provide routing; the node then keeps every output on the reliable daemon
    /// path (correct, just without the direct-zenoh fast path).
    #[serde(default)]
    pub output_routing: Option<BTreeMap<DataId, OutputRouting>>,
    /// Per-node `config:` block serialized as YAML text.
    ///
    /// Carried as a YAML string so YAML-only values (`.inf`, `.nan`, tags,
    /// non-string map keys) survive JSON dynamic-node handshakes unchanged,
    /// while older nodes ignore the unknown key and newer nodes default it to
    /// `None` when talking to an older daemon.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub user_config: Option<String>,
}

impl std::fmt::Debug for NodeConfigV2 {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NodeConfigV2")
            .field("dataflow_id", &self.dataflow_id)
            .field("node_id", &self.node_id)
            .field("run_config", &self.run_config)
            .field("daemon_communication", &self.daemon_communication)
            .field("dataflow_descriptor", &self.dataflow_descriptor)
            .field("dynamic", &self.dynamic)
            .field("write_events_to", &self.write_events_to)
            .field("restart_count", &self.restart_count)
            .field("output_routing", &self.output_routing)
            .field(
                "user_config",
                &self.user_config.as_ref().map(|_| "<redacted>"),
            )
            .finish()
    }
}

impl NodeConfigV2 {
    /// Creates a config from the fields every node needs; the optional ones
    /// start at their defaults (`write_events_to: None`, `restart_count: 0`,
    /// `output_routing: None`) and can be set on the returned value.
    ///
    /// Internal to dora: this signature only takes fields that every config
    /// must have, so that adding an optional field does not change it.
    #[doc(hidden)]
    pub fn new(
        dataflow_id: DataflowId,
        node_id: NodeId,
        run_config: NodeRunConfig,
        daemon_communication: Option<DaemonCommunication>,
        dataflow_descriptor: serde_yaml::Value,
        dynamic: bool,
    ) -> Self {
        Self {
            dataflow_id,
            node_id,
            run_config,
            daemon_communication,
            dataflow_descriptor,
            dynamic,
            write_events_to: None,
            restart_count: 0,
            output_routing: None,
            user_config: None,
        }
    }

    /// Moves the fields out into an exhaustive struct.
    ///
    /// Internal to dora: the code that consumes the config destructures the
    /// result without `..`, so a newly added field fails to compile there
    /// until it is handled.
    #[doc(hidden)]
    pub fn into_parts(self) -> NodeConfigV2Parts {
        let Self {
            dataflow_id,
            node_id,
            run_config,
            daemon_communication,
            dataflow_descriptor,
            dynamic,
            write_events_to,
            restart_count,
            output_routing,
            user_config,
        } = self;
        NodeConfigV2Parts {
            dataflow_id,
            node_id,
            run_config,
            daemon_communication,
            dataflow_descriptor,
            dynamic,
            write_events_to,
            restart_count,
            output_routing,
            user_config,
        }
    }
}

/// The fields of a [`NodeConfigV2`], from [`NodeConfigV2::into_parts`].
///
/// Exhaustive on purpose, and internal to dora: it gains every field that
/// `NodeConfigV2` gains.
#[doc(hidden)]
pub struct NodeConfigV2Parts {
    pub dataflow_id: DataflowId,
    pub node_id: NodeId,
    pub run_config: NodeRunConfig,
    pub daemon_communication: Option<DaemonCommunication>,
    pub dataflow_descriptor: serde_yaml::Value,
    pub dynamic: bool,
    pub write_events_to: Option<PathBuf>,
    pub restart_count: u32,
    pub output_routing: Option<BTreeMap<DataId, OutputRouting>>,
    pub user_config: Option<String>,
}

/// The configuration of a runtime node and its operators, passed from the
/// daemon to the runtime.
///
/// Same serialized shape as
/// [`daemon_to_node::RuntimeConfig`](crate::daemon_to_node::RuntimeConfig).
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub struct RuntimeConfigV2 {
    pub node: NodeConfigV2,
    pub operators: Vec<OperatorDefinition>,
}

impl RuntimeConfigV2 {
    #[doc(hidden)]
    pub fn new(node: NodeConfigV2, operators: Vec<OperatorDefinition>) -> Self {
        Self { node, operators }
    }

    /// Moves the fields out into an exhaustive struct; see
    /// [`NodeConfigV2::into_parts`].
    #[doc(hidden)]
    pub fn into_parts(self) -> RuntimeConfigV2Parts {
        let Self { node, operators } = self;
        RuntimeConfigV2Parts { node, operators }
    }
}

/// The fields of a [`RuntimeConfigV2`], from [`RuntimeConfigV2::into_parts`].
#[doc(hidden)]
pub struct RuntimeConfigV2Parts {
    pub node: NodeConfigV2,
    pub operators: Vec<OperatorDefinition>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::daemon_to_node::{NodeConfig, RequiredAcker, RuntimeConfig};

    /// A config with every field set to a non-default value.
    fn v2() -> NodeConfigV2 {
        let mut config = NodeConfigV2::new(
            uuid::Uuid::from_u128(7),
            "node".to_owned().into(),
            serde_yaml::from_str("inputs:\n  tick: dora/timer/millis/10\noutputs: [out]\n")
                .unwrap(),
            Some(DaemonCommunication::Tcp {
                socket_addr: "127.0.0.1:1234".parse().unwrap(),
            }),
            serde_yaml::Value::String("descriptor".into()),
            true,
        );
        config.write_events_to = Some("events.json".into());
        config.restart_count = 3;
        config.output_routing = Some(BTreeMap::from([(
            DataId::from("out".to_owned()),
            OutputRouting {
                daemon_only: true,
                required_ackers: [RequiredAcker {
                    node_id: "sink".to_owned().into(),
                    input_id: DataId::from("in".to_owned()),
                }]
                .into(),
            },
        )]));
        config
    }

    /// `T` decodes what `U` encodes, and encodes it again to the same text,
    /// in YAML (the env variables) and JSON (the dynamic-node reply).
    fn assert_same_shape<T, U>(value: &U)
    where
        T: serde::Serialize + serde::de::DeserializeOwned,
        U: serde::Serialize,
    {
        let yaml = serde_yaml::to_string(value).unwrap();
        let decoded: T = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(serde_yaml::to_string(&decoded).unwrap(), yaml);
        let json = serde_json::to_string(value).unwrap();
        let decoded: T = serde_json::from_str(&json).unwrap();
        assert_eq!(serde_json::to_string(&decoded).unwrap(), json);
    }

    #[test]
    fn node_config_has_the_legacy_shape_both_ways() {
        let new = v2();
        assert_same_shape::<NodeConfig, _>(&new);
        let old: NodeConfig = serde_json::from_str(&serde_json::to_string(&new).unwrap()).unwrap();
        assert_same_shape::<NodeConfigV2, _>(&old);
    }

    #[test]
    fn runtime_config_has_the_legacy_shape_both_ways() {
        let new = RuntimeConfigV2::new(v2(), Vec::new());
        assert_same_shape::<RuntimeConfig, _>(&new);
        let old: RuntimeConfig =
            serde_json::from_str(&serde_json::to_string(&new).unwrap()).unwrap();
        assert_same_shape::<RuntimeConfigV2, _>(&old);
    }

    #[test]
    fn unknown_keys_are_ignored_and_defaults_filled() {
        // What a field appended in a later release looks like to this one,
        // and what this release's output looks like to a later one.
        let mut value = serde_yaml::to_value(v2()).unwrap();
        let map = value.as_mapping_mut().unwrap();
        map.insert("field_from_the_future".into(), 1.into());
        for optional in ["restart_count", "output_routing", "write_events_to"] {
            map.remove(optional);
        }
        let config: NodeConfigV2 = serde_yaml::from_value(value).unwrap();
        assert_eq!(config.restart_count, 0);
        assert!(config.output_routing.is_none());
        assert!(config.write_events_to.is_none());
        assert!(config.user_config.is_none());
    }

    #[test]
    fn user_config_round_trips_yaml_and_json_with_tcp_and_legacy_compat() {
        let rich = crate::descriptor::NodeUserConfig::from_yaml_text(
            "{ gain: .nan, limit: -.inf, tagged: !secret abc, 1: numeric-key }",
        )
        .unwrap();
        let mut config = v2();
        config.user_config = Some(rich.to_yaml_text().unwrap());
        let debug_repr = format!("{config:?}");
        assert!(
            !debug_repr.contains("abc") && !debug_repr.contains("numeric-key"),
            "Debug formatting of NodeConfigV2 must redact user_config: {debug_repr}"
        );
        assert!(debug_repr.contains("<redacted>"), "{debug_repr}");

        // Spawned-node YAML path (includes externally tagged DaemonCommunication::Tcp).
        let yaml = serde_yaml::to_string(&config).unwrap();
        let old_yaml: NodeConfig = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(old_yaml.node_id, config.node_id);
        let new_yaml: NodeConfigV2 = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(
            crate::descriptor::NodeUserConfig::from_yaml_text(
                new_yaml.user_config.as_deref().unwrap()
            )
            .unwrap(),
            rich
        );

        // Dynamic-node JSON path.
        let json = serde_json::to_string(&config).unwrap();
        let old_json: NodeConfig = serde_json::from_str(&json).unwrap();
        assert_eq!(old_json.node_id, config.node_id);
        let new_json: NodeConfigV2 = serde_json::from_str(&json).unwrap();
        assert_eq!(
            crate::descriptor::NodeUserConfig::from_yaml_text(
                new_json.user_config.as_deref().unwrap()
            )
            .unwrap(),
            rich
        );
    }
}
