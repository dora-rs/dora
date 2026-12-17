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
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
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
    use crate::daemon_to_node::{NodeConfig, RuntimeConfig};

    fn v2() -> NodeConfigV2 {
        let mut config = NodeConfigV2::new(
            uuid::Uuid::from_u128(7),
            "node".to_owned().into(),
            Default::default(),
            Some(DaemonCommunication::Interactive),
            serde_yaml::Value::String("descriptor".into()),
            true,
        );
        config.write_events_to = Some("events.json".into());
        config.restart_count = 3;
        config.output_routing = Some(BTreeMap::from([(
            DataId::from("out".to_owned()),
            OutputRouting {
                daemon_only: true,
                ..Default::default()
            },
        )]));
        config
    }

    fn assert_same(old: &NodeConfig, new: &NodeConfigV2) {
        assert_eq!(old.dataflow_id, new.dataflow_id);
        assert_eq!(old.node_id, new.node_id);
        assert!(matches!(
            old.daemon_communication,
            Some(DaemonCommunication::Interactive)
        ));
        assert_eq!(old.dataflow_descriptor, new.dataflow_descriptor);
        assert_eq!(old.dynamic, new.dynamic);
        assert_eq!(old.write_events_to, new.write_events_to);
        assert_eq!(old.restart_count, new.restart_count);
        assert_eq!(old.output_routing, new.output_routing);
    }

    #[test]
    fn yaml_matches_node_config_both_ways() {
        let new = v2();
        let old: NodeConfig = serde_yaml::from_str(&serde_yaml::to_string(&new).unwrap()).unwrap();
        assert_same(&old, &new);
        let back: NodeConfigV2 =
            serde_yaml::from_str(&serde_yaml::to_string(&old).unwrap()).unwrap();
        assert_same(&old, &back);
    }

    #[test]
    fn yaml_matches_runtime_config_both_ways() {
        let new = RuntimeConfigV2::new(v2(), Vec::new());
        let old: RuntimeConfig =
            serde_yaml::from_str(&serde_yaml::to_string(&new).unwrap()).unwrap();
        assert_same(&old.node, &new.node);
        let back: RuntimeConfigV2 =
            serde_yaml::from_str(&serde_yaml::to_string(&old).unwrap()).unwrap();
        assert_same(&old.node, &back.node);
    }

    #[test]
    fn unknown_keys_are_ignored_and_defaults_filled() {
        // What a field appended in a later release looks like to this one,
        // and what this release's output looks like to a later one.
        let mut value = serde_yaml::to_value(v2()).unwrap();
        let map = value.as_mapping_mut().unwrap();
        map.insert("field_from_the_future".into(), 1.into());
        map.remove("restart_count");
        map.remove("output_routing");
        let config: NodeConfigV2 = serde_yaml::from_value(value).unwrap();
        assert_eq!(config.restart_count, 0);
        assert!(config.output_routing.is_none());
    }
}
