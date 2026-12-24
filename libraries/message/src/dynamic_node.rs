//! The dynamic-node configuration reply uses JSON, unlike ordinary node IPC.
//!
//! Keep its optional bootstrap information outside `DaemonReply` and
//! `NodeConfig`: their positional binary representations must not change.
//! The `NodeConfig` variant and `result` retain the legacy JSON shape. Old
//! clients ignore `zenoh`; new clients default it when an old daemon replies.

use crate::{daemon_to_node::NodeConfig, node_config::NodeConfigV2};

/// The legacy reply, carrying the exhaustive [`NodeConfig`].
///
/// Superseded by [`DynamicNodeConfigReplyV2`], which has the same JSON shape.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub enum DynamicNodeConfigReply {
    NodeConfig {
        result: Result<NodeConfig, String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        zenoh: Option<DynamicNodePeering>,
    },
}

/// The daemon's reply to a dynamic node's config request.
///
/// Same JSON shape as [`DynamicNodeConfigReply`], but carries a
/// [`NodeConfigV2`], which can gain fields in a minor release. The enum and
/// its variant are `#[non_exhaustive]`: outside this crate, match it with
/// `DynamicNodeConfigReplyV2::NodeConfig { result, zenoh, .. }` plus a `_`
/// arm.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
#[non_exhaustive]
pub enum DynamicNodeConfigReplyV2 {
    #[non_exhaustive]
    NodeConfig {
        result: Result<NodeConfigV2, String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        zenoh: Option<DynamicNodePeering>,
    },
}

impl DynamicNodeConfigReplyV2 {
    #[doc(hidden)]
    pub fn node_config(
        result: Result<NodeConfigV2, String>,
        zenoh: Option<DynamicNodePeering>,
    ) -> Self {
        Self::NodeConfig { result, zenoh }
    }
}

/// A dynamic node's listener and the local graph neighbours it must dial.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DynamicNodePeering {
    pub listen: String,
    pub connect: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{daemon_to_node::DaemonReply, node_config::DaemonCapabilities};

    fn config() -> NodeConfig {
        NodeConfig {
            dataflow_id: uuid::Uuid::nil(),
            node_id: "dynamic".to_owned().into(),
            run_config: Default::default(),
            daemon_communication: None,
            dataflow_descriptor: serde_yaml::Value::Null,
            dynamic: true,
            write_events_to: None,
            restart_count: 0,
            output_routing: None,
        }
    }

    #[test]
    fn old_client_accepts_reply_with_peering() {
        let mut cfg = to_v2(config());
        cfg.capabilities = DaemonCapabilities::current();
        let reply = DynamicNodeConfigReplyV2::node_config(
            Ok(cfg),
            Some(DynamicNodePeering {
                listen: "tcp/127.0.0.1:1234".into(),
                connect: vec!["tcp/127.0.0.1:1235".into()],
            }),
        );
        let encoded = serde_json::to_vec(&reply).unwrap();
        let old: DaemonReply = serde_json::from_slice(&encoded).unwrap();
        assert!(matches!(old, DaemonReply::NodeConfig { result: Ok(c) } if c.dynamic));
        let v1_reply: DynamicNodeConfigReply = serde_json::from_slice(&encoded).unwrap();
        assert!(matches!(
            v1_reply,
            DynamicNodeConfigReply::NodeConfig {
                result: Ok(c),
                zenoh: Some(p),
            } if c.dynamic && p.connect == ["tcp/127.0.0.1:1235"]
        ));
        let DynamicNodeConfigReplyV2::NodeConfig {
            result: Ok(decoded_cfg),
            zenoh,
            ..
        } = serde_json::from_slice(&encoded).unwrap()
        else {
            panic!("expected Ok v2 reply");
        };
        assert_eq!(zenoh.unwrap().connect, ["tcp/127.0.0.1:1235"]);
        assert_eq!(decoded_cfg.capabilities, DaemonCapabilities::current());
    }

    fn peering() -> DynamicNodePeering {
        DynamicNodePeering {
            listen: "tcp/127.0.0.1:1234".into(),
            connect: vec!["tcp/127.0.0.1:1235".into()],
        }
    }

    fn replies() -> Vec<(Result<NodeConfig, String>, Option<DynamicNodePeering>)> {
        let mut out = Vec::new();
        for zenoh in [None, Some(peering())] {
            out.push((Ok(config()), zenoh.clone()));
            out.push((Err("no node with ID `dynamic`".into()), zenoh));
        }
        out
    }

    fn to_v2(config: NodeConfig) -> NodeConfigV2 {
        serde_json::from_value(serde_json::to_value(config).unwrap()).unwrap()
    }

    #[test]
    fn v2_reply_has_the_legacy_json() {
        // Byte-identical JSON, so each side decodes the other's replies.
        for (result, zenoh) in replies() {
            let legacy = serde_json::to_string(&DynamicNodeConfigReply::NodeConfig {
                result: result.clone(),
                zenoh: zenoh.clone(),
            })
            .unwrap();
            let v2 = serde_json::to_string(&DynamicNodeConfigReplyV2::node_config(
                result.map(to_v2),
                zenoh,
            ))
            .unwrap();
            assert_eq!(v2, legacy);
            let decoded: DynamicNodeConfigReplyV2 = serde_json::from_str(&legacy).unwrap();
            assert_eq!(serde_json::to_string(&decoded).unwrap(), legacy);
        }
    }

    #[test]
    fn legacy_daemon_reply_and_v2_reply_decode_each_other() {
        for (result, zenoh) in replies() {
            let success = result.is_ok();
            let v2 = serde_json::to_vec(&DynamicNodeConfigReplyV2::node_config(
                result.clone().map(to_v2),
                zenoh,
            ))
            .unwrap();
            let old: DaemonReply = serde_json::from_slice(&v2).unwrap();
            assert!(matches!(old, DaemonReply::NodeConfig { result } if result.is_ok() == success));

            let old = serde_json::to_vec(&DaemonReply::NodeConfig { result }).unwrap();
            let DynamicNodeConfigReplyV2::NodeConfig { result, zenoh } =
                serde_json::from_slice(&old).unwrap();
            assert_eq!(result.is_ok(), success);
            assert!(zenoh.is_none());
            if let Ok(cfg) = result {
                assert_eq!(cfg.capabilities, DaemonCapabilities::default());
            }
        }
    }

    #[test]
    fn new_client_accepts_legacy_success_and_error() {
        for result in [Ok(config()), Err("no node with ID `dynamic`".into())] {
            let success = result.is_ok();
            let encoded = serde_json::to_vec(&DaemonReply::NodeConfig { result }).unwrap();
            let DynamicNodeConfigReplyV2::NodeConfig { result, zenoh } =
                serde_json::from_slice(&encoded).unwrap();
            assert_eq!(result.is_ok(), success);
            assert!(zenoh.is_none());
            if let Ok(cfg) = result {
                // An older daemon advertises nothing.
                assert_eq!(cfg.capabilities, DaemonCapabilities::default());
            }
        }
    }
}
