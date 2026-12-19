//! The dynamic-node configuration reply uses JSON, unlike ordinary node IPC.
//!
//! Keep its optional bootstrap information outside `DaemonReply` and
//! `NodeConfig`: their positional binary representations must not change.
//! The `NodeConfig` variant and `result` retain the legacy JSON shape. Old
//! clients ignore `zenoh` and `capabilities`; new clients default them when an
//! old daemon replies.
//!
//! [`DaemonCapabilities`] lives here for the same reason, and also reaches
//! spawned nodes, as JSON in an environment variable.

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
/// [`NodeConfigV2`], which can gain fields in a minor release, plus optional
/// [`DaemonCapabilities`]. The enum and its variant are `#[non_exhaustive]`:
/// outside this crate, match it with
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
        #[serde(default, skip_serializing_if = "DaemonCapabilities::is_empty")]
        capabilities: DaemonCapabilities,
    },
}

impl DynamicNodeConfigReplyV2 {
    #[doc(hidden)]
    pub fn node_config(
        result: Result<NodeConfigV2, String>,
        zenoh: Option<DynamicNodePeering>,
    ) -> Self {
        Self::NodeConfig {
            result,
            zenoh,
            capabilities: DaemonCapabilities::default(),
        }
    }

    #[doc(hidden)]
    pub fn with_capabilities(mut self, capabilities: DaemonCapabilities) -> Self {
        match &mut self {
            Self::NodeConfig {
                capabilities: slot, ..
            } => *slot = capabilities,
        }
        self
    }
}

/// Requests a daemon handles beyond those every 1.x daemon decodes.
///
/// A node checks this before sending such a request: a daemon older than 1.2
/// never replies to a request it cannot decode, so the node would block
/// forever. A daemon that predates a capability doesn't advertise it, so the
/// default is "none".
///
/// Spawned nodes get it as JSON in [`DaemonCapabilities::ENV`], dynamic nodes
/// via the JSON dynamic-node config reply (`capabilities` field alongside
/// `result` and `zenoh`).
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
#[non_exhaustive]
pub struct DaemonCapabilities {
    /// Handles [`DaemonRequest::ReportHealth`](crate::node_to_daemon::DaemonRequest::ReportHealth).
    pub report_health: bool,
}

impl DaemonCapabilities {
    /// The environment variable that carries the capabilities to spawned nodes.
    pub const ENV: &'static str = "DORA_DAEMON_CAPABILITIES";

    /// Everything a daemon built from this version supports.
    pub fn current() -> Self {
        Self {
            report_health: true,
        }
    }

    /// True when no optional capabilities are advertised (matches the legacy
    /// wire shape where the `capabilities` key is omitted).
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// The value for [`Self::ENV`].
    pub fn to_env_value(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }

    /// Reads [`Self::ENV`]. Unset (a daemon that predates it) or unparsable
    /// means "none".
    pub fn from_env() -> Self {
        std::env::var(Self::ENV)
            .map(|value| Self::from_env_value(&value))
            .unwrap_or_default()
    }

    fn from_env_value(value: &str) -> Self {
        serde_json::from_str(value).unwrap_or_default()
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
    use crate::daemon_to_node::DaemonReply;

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
        let reply = DynamicNodeConfigReplyV2::node_config(
            Ok(to_v2(config())),
            Some(DynamicNodePeering {
                listen: "tcp/127.0.0.1:1234".into(),
                connect: vec!["tcp/127.0.0.1:1235".into()],
            }),
        )
        .with_capabilities(DaemonCapabilities::current());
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
            zenoh,
            capabilities,
            ..
        } = serde_json::from_slice(&encoded).unwrap();
        assert_eq!(zenoh.unwrap().connect, ["tcp/127.0.0.1:1235"]);
        assert_eq!(capabilities, DaemonCapabilities::current());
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
            let DynamicNodeConfigReplyV2::NodeConfig {
                result,
                zenoh,
                capabilities,
            } = serde_json::from_slice(&old).unwrap();
            assert_eq!(result.is_ok(), success);
            assert!(zenoh.is_none());
            assert_eq!(capabilities, DaemonCapabilities::default());
        }
    }

    #[test]
    fn new_client_accepts_legacy_success_and_error() {
        for result in [Ok(config()), Err("no node with ID `dynamic`".into())] {
            let success = result.is_ok();
            let encoded = serde_json::to_vec(&DaemonReply::NodeConfig { result }).unwrap();
            let DynamicNodeConfigReplyV2::NodeConfig {
                result,
                zenoh,
                capabilities,
            } = serde_json::from_slice(&encoded).unwrap();
            assert_eq!(result.is_ok(), success);
            assert!(zenoh.is_none());
            // An older daemon advertises nothing.
            assert_eq!(capabilities, DaemonCapabilities::default());
        }
    }

    #[test]
    fn current_daemon_advertises_report_health() {
        assert!(DaemonCapabilities::current().report_health);
        assert!(!DaemonCapabilities::default().report_health);
    }

    #[test]
    fn env_value_round_trips() {
        let value = DaemonCapabilities::current().to_env_value();
        assert_eq!(
            DaemonCapabilities::from_env_value(&value),
            DaemonCapabilities::current()
        );
    }

    #[test]
    fn unparsable_or_unknown_env_values_mean_no_capabilities_or_are_ignored() {
        assert_eq!(
            DaemonCapabilities::from_env_value("not json"),
            DaemonCapabilities::default()
        );
        // A newer daemon may advertise capabilities this node predates.
        assert_eq!(
            DaemonCapabilities::from_env_value(r#"{"report_health":true,"later":true}"#),
            DaemonCapabilities::current()
        );
    }
}
