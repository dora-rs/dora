use std::{
    borrow::Cow,
    collections::{HashMap, HashSet, VecDeque},
    path::{Path, PathBuf},
    sync::Arc,
};

use ::dora_ros2_bridge::transport::zenoh::{
    compatibility::{TypeDescriptionResolver, resolve_action, resolve_message, resolve_service},
    keyexpr::{DataKey, TopicToken},
    parameters::{ParameterServer, ParameterTypes},
    pubsub::{NodePublisher, NodeSubscription, PubSubError},
    qos::ZenohQosMapping,
    service::{NodeServiceClient, NodeServiceServer, wait_for_service},
};
use ::dora_ros2_bridge::{
    ros2_client, rustdds,
    transport::action::{
        GoalSlots, MAX_CONCURRENT_GOALS,
        zenoh::{
            ActionClient as ZenohActionClient, ActionKeys, ActionServer as ZenohActionServer,
            ActionTokens, CancelableGoal, goal_accept_stamp, process_cancel_request,
            wait_for_server as wait_for_action_server,
        },
    },
    transport::{
        dds,
        diagnostics::{Role, Watched},
    },
};
use arrow::{
    array::{ArrayData, make_array},
    pyarrow::{FromPyArrow, ToPyArrow},
};
use dora_ros2_bridge_arrow::{
    deserialize_cdr, deserialize_raw_cdr, serialize_cdr, serialize_raw_cdr,
};
use dora_ros2_bridge_msg_gen::types::Message;
use eyre::{Context, ContextCompat, Result, eyre};
use futures::{Stream, StreamExt};
use pyo3::{
    Bound, Py, PyAny, PyResult, Python,
    prelude::{pyclass, pymethods},
    types::{
        PyAnyMethods, PyDict, PyDictMethods, PyList, PyListMethods, PyModule, PyModuleMethods,
    },
};
use std::time::{Duration, Instant};
use typed::{BridgeMessage, TypeInfo, TypeInfoGuard, TypedValue, deserialize::StructDeserializer};

pub mod qos;
pub mod typed;

#[derive(Clone)]
#[pyclass(from_py_object)]
pub struct Ros2Transport {
    config: dora_message::descriptor::Ros2TransportConfig,
}

#[pymethods]
impl Ros2Transport {
    #[staticmethod]
    pub fn dds() -> Self {
        Self {
            config: dora_message::descriptor::Ros2TransportConfig::Dds,
        }
    }

    #[staticmethod]
    #[pyo3(signature = (compatibility, config_uri=None))]
    pub fn zenoh(compatibility: &str, config_uri: Option<PathBuf>) -> PyResult<Self> {
        let compatibility = match compatibility {
            "humble" => dora_message::descriptor::RmwZenohCompatibility::Humble,
            "rep2016" => dora_message::descriptor::RmwZenohCompatibility::Rep2016,
            _ => {
                return Err(pyo3::exceptions::PyValueError::new_err(
                    "compatibility must be `humble` or `rep2016`",
                ));
            }
        };
        if config_uri
            .as_ref()
            .is_some_and(|path| path.as_os_str().is_empty())
        {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "Zenoh config_uri must not be empty",
            ));
        }
        Ok(Self {
            config: dora_message::descriptor::Ros2TransportConfig::Zenoh {
                compatibility,
                config_uri,
            },
        })
    }

    #[getter]
    pub fn kind(&self) -> &'static str {
        match self.config {
            dora_message::descriptor::Ros2TransportConfig::Dds => "dds",
            dora_message::descriptor::Ros2TransportConfig::Zenoh { .. } => "zenoh",
        }
    }
}

/// Drop a taken-but-unanswered service request after this long, so a server
/// whose handler skips `send_response` can't leak `pending` entries forever.
/// Matches the standalone bridge daemon.
const SERVICE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(30);
/// Hard cap on outstanding taken-but-unanswered requests. Matches the daemon.
const MAX_PENDING_REQUESTS: usize = 64;

/// ROS2 Context holding all messages definition for receiving and sending messages to ROS2.
///
/// By default, Ros2Context will use env `AMENT_PREFIX_PATH` to search for message definition.
///
/// AMENT_PREFIX_PATH folder structure should be the following:
///
/// - For messages: <namespace>/msg/<name>.msg
/// - For services: <namespace>/srv/<name>.srv
///
/// You can also use `ros_paths` if you don't want to use env variable.
///
/// The DDS domain id is taken from the `domain_id` argument; if omitted, from
/// the `ROS_DOMAIN_ID` environment variable; if neither is set, default to 0.
/// A `ROS_DOMAIN_ID` that is set but not a valid domain id raises an error.
///
/// warning::
///     dora Ros2 bridge functionality is considered **unstable**. It may be changed
///     at any point without it being considered a breaking change.
///
/// ```python
/// context = Ros2Context(domain_id=1)   # explicit domain
/// context = Ros2Context()              # domain from ROS_DOMAIN_ID, else 0
/// ```
///
/// :type ros_paths: typing.List[str], optional
/// :type domain_id: int, optional
///
#[pyclass]
pub struct Ros2Context {
    context: dora_ros2_bridge::transport::Context,
    transport: Ros2Transport,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
}

/// Resolve the DDS domain: explicit `domain_id` wins, else `ROS_DOMAIN_ID`, else 0.
/// A `ROS_DOMAIN_ID` that is set but unparsable is an error (as rcl treats it), not a
/// silent fall back to domain 0 — which would surface as "no ROS topics visible".
fn resolve_domain_id(
    explicit: Option<u16>,
    env: Result<String, std::env::VarError>,
) -> eyre::Result<u16> {
    match explicit {
        Some(id) => Ok(id),
        None => match env {
            // Empty/whitespace means unset (some setups export `ROS_DOMAIN_ID=`).
            Ok(s) if s.trim().is_empty() => Ok(0),
            Ok(s) => s
                .trim()
                .parse()
                .wrap_err_with(|| format!("invalid ROS_DOMAIN_ID {:?}", s.trim())),
            Err(std::env::VarError::NotPresent) => Ok(0),
            Err(std::env::VarError::NotUnicode(s)) => {
                eyre::bail!(
                    "ROS_DOMAIN_ID is not valid unicode: {}",
                    s.to_string_lossy()
                )
            }
        },
    }
}

#[cfg(test)]
mod domain_id_tests {
    use super::resolve_domain_id;
    use std::env::VarError;

    #[test]
    fn resolves_domain_id() {
        assert_eq!(resolve_domain_id(Some(5), Ok("9".into())).unwrap(), 5); // explicit wins
        assert_eq!(resolve_domain_id(None, Ok(" 7 ".into())).unwrap(), 7); // env, trimmed
        assert_eq!(resolve_domain_id(None, Ok("  ".into())).unwrap(), 0); // empty/ws -> unset
        assert_eq!(
            resolve_domain_id(None, Err(VarError::NotPresent)).unwrap(),
            0
        ); // unset -> 0
        assert!(resolve_domain_id(None, Ok("abc".into())).is_err()); // set-but-invalid -> error
        assert!(resolve_domain_id(None, Ok("70000".into())).is_err()); // out of u16 range -> error
    }
}

#[pymethods]
impl Ros2Context {
    /// Create a new context
    #[new]
    #[pyo3(signature = (ros_paths=None, transport=None, domain_id=None))]
    pub fn new(
        ros_paths: Option<Vec<PathBuf>>,
        transport: Option<Ros2Transport>,
        domain_id: Option<u16>,
    ) -> eyre::Result<Self> {
        Python::attach(|py| -> Result<()> {
            let warnings = py
                .import("warnings")
                .wrap_err("failed to import `warnings` module")?;
            warnings
            .call_method1("warn", ("dora-rs ROS2 Bridge is unstable and may change at any point without it being considered a breaking change",))
            .wrap_err("failed to call `warnings.warn` module")?;
            Ok(())
        })?;
        let ament_prefix_path = std::env::var("AMENT_PREFIX_PATH");
        let empty = String::new();

        let paths: Vec<_> = match &ros_paths {
            Some(paths) => paths.iter().map(|p| p.as_path()).collect(),
            None => {
                let ament_prefix_path_parsed = match &ament_prefix_path {
                    Ok(path) => path,
                    Err(std::env::VarError::NotPresent) => &empty,
                    Err(std::env::VarError::NotUnicode(s)) => {
                        eyre::bail!(
                            "AMENT_PREFIX_PATH is not valid unicode: `{}`",
                            s.to_string_lossy()
                        );
                    }
                };

                ament_prefix_path_parsed.split(':').map(Path::new).collect()
            }
        };

        let packages = dora_ros2_bridge_msg_gen::get_packages(&paths)
            .map_err(|err| eyre!(err))
            .context("failed to parse ROS2 message types")?;

        // Mirror the standalone bridge daemon's `load_messages`: index plain
        // messages plus the per-service and per-action request/response/goal/
        // result/feedback messages, so service and action types resolve too.
        let mut messages: HashMap<String, HashMap<String, Message>> = HashMap::new();
        for package in packages {
            let entry = messages.entry(package.name.clone()).or_default();
            for message in package.messages {
                entry.insert(message.name.clone(), message);
            }
            for service in package.services {
                entry.insert(service.request.name.clone(), service.request);
                entry.insert(service.response.name.clone(), service.response);
            }
            for action in package.actions {
                entry.insert(action.goal.name.clone(), action.goal);
                entry.insert(action.result.name.clone(), action.result);
                entry.insert(action.feedback.name.clone(), action.feedback);
            }
        }

        let domain_id = resolve_domain_id(domain_id, std::env::var("ROS_DOMAIN_ID"))?;
        let transport = transport.unwrap_or_else(Ros2Transport::dds);
        let context = futures::executor::block_on(dora_ros2_bridge::transport::Context::open(
            &transport.config,
            domain_id,
        ))?;
        Ok(Self {
            context,
            transport,
            messages: Arc::new(messages),
        })
    }

    #[getter]
    pub fn transport_kind(&self) -> &'static str {
        self.transport.kind()
    }

    /// Create a new ROS2 node
    ///
    /// ```python
    /// ros2_node = ros2_context.new_node(
    ///     "turtle_teleop",
    ///     "/ros2_demo",
    ///     Ros2NodeOptions(rosout=True),
    /// )
    /// ```
    ///
    /// warning::
    ///     dora Ros2 bridge functionality is considered **unstable**. It may be changed
    ///     at any point without it being considered a breaking change.
    ///
    /// :type name: str
    /// :type namespace: str
    /// :type options: dora.Ros2NodeOptions
    /// :type parameters: dict, optional   # initial ROS2 parameters to declare
    /// :rtype: dora.Ros2Node
    #[pyo3(signature = (name, namespace, options, parameters=None))]
    pub fn new_node(
        &self,
        name: &str,
        namespace: &str,
        options: Ros2NodeOptions,
        parameters: Option<Bound<'_, PyDict>>,
    ) -> eyre::Result<Ros2Node> {
        let rosout_requested = options.rosout;
        let name = ros2_client::NodeName::new(namespace, name)
            .map_err(|err| eyre!("invalid node name: {err}"))?;
        // ros2-client hosts the ROS2 parameter services natively (driven by the
        // spinner below); declare any initial parameters on the node options so
        // `ros2 param` / rclpy clients see them and `set_parameter` can update
        // them at runtime.
        let mut node_options: ros2_client::NodeOptions = options.into();
        let mut declared = Vec::new();
        if let Some(parameters) = parameters {
            for (key, value) in parameters.iter() {
                let key: String = key.extract().wrap_err("parameter name must be a str")?;
                // `use_sim_time` is a built-in: ros2-client re-declares it as
                // Boolean(false) after user declarations, silently dropping any
                // value set here. Reject so the footgun is loud; it can still be
                // changed at runtime via `set_parameter`.
                if key == "use_sim_time" {
                    eyre::bail!(
                        "`use_sim_time` is a built-in parameter and cannot be declared here; \
                         set it at runtime with `set_parameter` instead"
                    );
                }
                let value = py_to_parameter_value(&value)
                    .wrap_err_with(|| format!("invalid value for parameter `{key}`"))?;
                declared.push((key.clone(), value.clone()));
                node_options = node_options.declare_parameter(&key, value);
            }
        }
        // Type stability: a validator that rejects a set whose value type differs
        // from the declared one. ros2-client (DDS) and the Zenoh parameter server
        // apply it on *every* set path (the local `set_parameter` and the
        // `rcl_interfaces` services remote `ros2 param` / rclpy clients use). The
        // Zenoh server calls it while holding its parameter lock, so it must
        // touch only this private map, never the node's parameters.
        let declared_types: HashMap<_, _> = declared
            .iter()
            .map(|(name, value)| (name.clone(), std::mem::discriminant(value)))
            .collect();
        let type_stable = |types: HashMap<_, _>| {
            move |name: &str, value: &ros2_client::ParameterValue| match types.get(name) {
                Some(declared) if *declared != std::mem::discriminant(value) => Err(format!(
                    "parameter `{name}` is type-stable; cannot change its declared type"
                )),
                _ => Ok(()),
            }
        };
        node_options =
            node_options.parameter_validator(Box::new(type_stable(declared_types.clone())));
        // ros2-client declares a DDS node's `/rosout` publisher itself; a Zenoh
        // node gets it below. Its type is resolved before the node is created,
        // so a missing type leaves nothing in the ROS graph.
        let rosout_type = match &self.transport.config {
            dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. }
                if rosout_requested =>
            {
                Some(
                    resolve_message(
                        *compatibility,
                        "rcl_interfaces",
                        "Log",
                        &TypeDescriptionResolver::from_ament_prefix_path(),
                    )
                    .wrap_err("`rosout=True` needs the `rcl_interfaces/msg/Log` type")?,
                )
            }
            _ => None,
        };
        // ros2-client serves a DDS node's parameter services itself; a Zenoh
        // node that declares parameters gets them below. A Zenoh node without
        // parameters gets none, as before Zenoh parameters existed. Their types
        // are resolved before the node is created, so a missing type leaves
        // nothing in the ROS graph.
        let parameter_types = match &self.transport.config {
            dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. }
                if !declared.is_empty() =>
            {
                Some(
                    ParameterTypes::resolve(
                        *compatibility,
                        &TypeDescriptionResolver::from_ament_prefix_path(),
                    )
                    .wrap_err("ROS2 parameters on Zenoh need the `rcl_interfaces` types")?,
                )
            }
            _ => None,
        };
        let mut node = futures::executor::block_on(self.context.new_named_node(
            namespace,
            name.base_name(),
            node_options,
        ))?;
        let rosout = match (&node, &rosout_type) {
            (dora_ros2_bridge::transport::Node::Zenoh(node), Some(identity)) => {
                Some(declare_zenoh_rosout(node, identity)?)
            }
            _ => None,
        };
        let parameters = match (&node, &parameter_types) {
            (dora_ros2_bridge::transport::Node::Zenoh(node), Some(types)) => Some(
                futures::executor::block_on(ParameterServer::declare(
                    node,
                    &name,
                    types,
                    declared,
                    Some(Box::new(type_stable(declared_types))),
                ))
                .wrap_err("failed to serve the ROS2 parameter services")?,
            ),
            _ => None,
        };

        // Start a spinner so service/discovery status events are processed.
        // One worker thread is enough (the spinner is a single task); this keeps
        // the per-node thread cost at 1 instead of one-per-CPU-core.
        let spinner_pool = if let dora_ros2_bridge::transport::Node::Dds(dds) = &mut node {
            let spinner_pool = futures::executor::ThreadPool::builder()
                .pool_size(1)
                .create()
                .map_err(|e| eyre!("failed to create ros2 spinner pool: {e}"))?;
            let spinner = dds
                .as_inner_mut()
                .spinner()
                .map_err(|e| eyre!("failed to create ros2 spinner: {e:?}"))?;
            spinner_pool.spawn_ok(async move {
                if let Err(err) = spinner.spin().await {
                    eprintln!("ros2 spinner stopped: {err:?}");
                }
            });
            Some(spinner_pool)
        } else {
            None
        };

        Ok(Ros2Node {
            node,
            transport: self.transport.clone(),
            messages: self.messages.clone(),
            _spinner_pool: spinner_pool,
            _rosout: rosout,
            parameters,
        })
    }
}

/// Declares a Zenoh node's `/rosout` publisher (`rcl_interfaces/msg/Log`).
fn declare_zenoh_rosout(
    node: &dora_ros2_bridge::transport::zenoh::Node,
    identity: &dora_ros2_bridge::transport::zenoh::compatibility::RosTypeIdentity,
) -> eyre::Result<NodePublisher> {
    use dora_ros2_bridge::transport::{Durability, History, Liveliness, Reliability, Ros2Qos};
    // rcl's `rcl_qos_profile_rosout_default`. Its 10 s lifespan has no
    // `Ros2Qos` field and doesn't affect which subscribers match.
    let qos = Ros2Qos {
        reliability: Reliability::Reliable {
            max_blocking_time: Duration::ZERO,
        },
        durability: Durability::TransientLocal,
        history: History::KeepLast { depth: 1000 },
        liveliness: Liveliness::Automatic {
            lease_duration: None,
        },
    };
    let key = DataKey::new(node.domain(), "/rosout", identity)?;
    let token = TopicToken {
        name: "/rosout".into(),
        type_name: identity.dds_name.clone(),
        type_hash: identity.key_hash_component(),
        qos: ZenohQosMapping::from_ros_qos(&qos).to_string(),
    };
    Ok(futures::executor::block_on(NodePublisher::declare(
        node,
        key.as_str(),
        token,
        &qos,
    ))?)
}

/// ROS2 Node
///
/// warnings::
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
///
#[pyclass]
pub struct Ros2Node {
    node: dora_ros2_bridge::transport::Node,
    transport: Ros2Transport,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
    // Keeps the ROS2 spinner task alive for the node's lifetime. ros2-client
    // requires a running spinner for service/discovery status events
    // (`wait_for_service` panics otherwise).
    _spinner_pool: Option<futures::executor::ThreadPool>,
    // A Zenoh node's `/rosout` publisher, kept so it stays in the ROS graph.
    _rosout: Option<NodePublisher>,
    // A Zenoh node's parameters and their services (`None` on DDS, where the
    // ros2-client node has them, and on a Zenoh node without parameters).
    parameters: Option<ParameterServer>,
}

impl Ros2Node {
    /// The DDS node that holds the parameters when this node has no Zenoh
    /// parameter server.
    fn parameter_dds_node(&self) -> eyre::Result<&ros2_client::Node> {
        if let dora_ros2_bridge::transport::Node::Zenoh(_) = &self.node {
            eyre::bail!(
                "this Zenoh node has no ROS2 parameters (not even `use_sim_time`): on \
                 Zenoh, only a node created with at least one parameter in `parameters=` \
                 has them"
            );
        }
        self.dds_node()
    }

    fn dds_node(&self) -> eyre::Result<&ros2_client::Node> {
        match &self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => Ok(node.as_inner()),
            dora_ros2_bridge::transport::Node::Zenoh(_) => {
                eyre::bail!("this ROS2 node feature is not supported by the native Zenoh transport")
            }
        }
    }
}

#[pymethods]
impl Ros2Node {
    /// Create a ROS2 topic to connect to.
    ///
    /// ```python
    /// turtle_twist_topic = ros2_node.create_topic(
    ///     "/turtle1/cmd_vel", "geometry_msgs/Twist", topic_qos
    /// )
    /// ```
    ///
    /// :type name: str
    /// :type message_type: str
    /// :type qos: dora.Ros2QosPolicies
    /// :rtype: dora.Ros2Topic
    pub fn create_topic(
        &self,
        name: &str,
        message_type: String,
        qos: qos::Ros2QosPolicies,
    ) -> eyre::Result<Ros2Topic> {
        let (namespace_name, message_name) = match (
            message_type.split_once('/'),
            message_type.split_once("::"),
        ) {
            (Some(msg), None) => msg,
            (None, Some(msg)) => msg,
            _ => eyre::bail!(
                "Expected message type in the format `namespace/message` or `namespace::message`, such as `std_msgs/UInt8` but got: {}",
                message_type
            ),
        };

        let neutral_qos: dora_ros2_bridge::transport::Ros2Qos = qos.clone().into();
        let topic = match &self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => {
                let message_type_name =
                    ros2_client::MessageTypeName::new(namespace_name, message_name);
                let topic_name = ros2_client::Name::parse(name)
                    .map_err(|err| eyre!("failed to parse ROS2 topic name: {err}"))?;
                TopicBackend::Dds(node.as_inner().create_topic(
                    &topic_name,
                    message_type_name,
                    &dora_ros2_bridge::transport::dds::to_qos_profile(&neutral_qos),
                )?)
            }
            dora_ros2_bridge::transport::Node::Zenoh(node) => {
                let dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. } =
                    self.transport.config
                else {
                    unreachable!()
                };
                let identity = resolve_message(
                    compatibility,
                    namespace_name,
                    message_name,
                    &TypeDescriptionResolver::from_ament_prefix_path(),
                )?;
                let domain = std::env::var("ROS_DOMAIN_ID")
                    .ok()
                    .and_then(|value| value.parse().ok())
                    .unwrap_or(0);
                // A relative name is under the node's namespace, as on DDS
                // (ros2-client `Name::to_dds_name`) and in rcl; the same rule
                // as the generated C++ `zenoh_full_name` (msg-gen `lib.rs`).
                let name = if name.starts_with('/') {
                    name.to_owned()
                } else {
                    format!("{}/{}", node.namespace().trim_end_matches('/'), name)
                };
                let key = DataKey::new(domain, &name, &identity)?.as_str().to_owned();
                TopicBackend::Zenoh {
                    key,
                    token: TopicToken {
                        name,
                        type_name: identity.dds_name.clone(),
                        type_hash: identity.key_hash_component(),
                        qos: ZenohQosMapping::from_ros_qos(&neutral_qos).to_string(),
                    },
                    qos: neutral_qos,
                }
            }
        };
        let type_info = TypeInfo {
            package_name: namespace_name.to_owned().into(),
            message_name: message_name.to_owned().into(),
            messages: self.messages.clone(),
        };

        Ok(Ros2Topic {
            name: name.to_owned(),
            topic,
            type_info,
        })
    }

    /// Create a ROS2 publisher
    ///
    /// ```python
    /// pose_publisher = ros2_node.create_publisher(turtle_pose_topic)
    /// ```
    /// warnings:
    /// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
    ///   at any point without it being considered a breaking change.
    ///
    /// :type topic: dora.Ros2Topic
    /// :type qos: dora.Ros2QosPolicies, optional
    /// :rtype: dora.Ros2Publisher
    #[pyo3(signature = (topic, qos=None))]
    pub fn create_publisher(
        &mut self,
        topic: &Ros2Topic,
        qos: Option<qos::Ros2QosPolicies>,
    ) -> eyre::Result<Ros2Publisher> {
        let publisher = match (&mut self.node, &topic.topic) {
            (dora_ros2_bridge::transport::Node::Dds(node), TopicBackend::Dds(topic)) => {
                let qos: Option<ros2_client::QosProfile> = qos.map(Into::into);
                let publisher = node.as_inner_mut().create_publisher(topic, qos.clone())?;
                let watch = node
                    .diagnostics()
                    .watch_topic(topic, Role::Writer, qos.as_ref());
                PublisherBackend::Dds(watch.attach(publisher))
            }
            (
                dora_ros2_bridge::transport::Node::Zenoh(node),
                TopicBackend::Zenoh {
                    key,
                    token,
                    qos: topic_qos,
                },
            ) => {
                let qos = qos.map(Into::into).unwrap_or(*topic_qos);
                PublisherBackend::Zenoh(std::sync::Mutex::new(futures::executor::block_on(
                    NodePublisher::declare(node, key, token.clone(), &qos),
                )?))
            }
            _ => eyre::bail!("topic belongs to a different ROS2 transport"),
        };
        Ok(Ros2Publisher {
            publisher,
            type_info: topic.type_info.clone(),
        })
    }

    /// Create a ROS2 subscription
    ///
    /// ```python
    /// pose_reader = ros2_node.create_subscription(turtle_pose_topic)
    /// ```
    ///
    /// warnings:
    /// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
    ///   at any point without it being considered a breaking change.
    ///
    /// :type topic: dora.Ros2Topic
    /// :type qos: dora.Ros2QosPolicies, optional
    /// :rtype: dora.Ros2Subscription
    #[pyo3(signature = (topic, qos=None))]
    pub fn create_subscription(
        &mut self,
        topic: &Ros2Topic,
        qos: Option<qos::Ros2QosPolicies>,
    ) -> eyre::Result<Ros2Subscription> {
        let subscription = match (&mut self.node, &topic.topic) {
            (dora_ros2_bridge::transport::Node::Dds(node), TopicBackend::Dds(topic)) => {
                let qos: Option<ros2_client::QosProfile> = qos.map(Into::into);
                let subscription = node
                    .as_inner_mut()
                    .create_subscription(topic, qos.clone())?;
                let watch = node
                    .diagnostics()
                    .watch_topic(topic, Role::Reader, qos.as_ref());
                SubscriptionBackend::Dds(Some(watch.attach(subscription)))
            }
            (
                dora_ros2_bridge::transport::Node::Zenoh(node),
                TopicBackend::Zenoh {
                    key,
                    token,
                    qos: topic_qos,
                },
            ) => {
                let qos = qos.map(Into::into).unwrap_or(*topic_qos);
                let info = topic.type_info.clone();
                let decoder = Arc::new(move |bytes: &[u8]| {
                    deserialize_raw_cdr(bytes, info.clone(), 64 * 1024 * 1024)
                        .map_err(|error| PubSubError::Decode(error.to_string()))
                });
                SubscriptionBackend::Zenoh(Some(futures::executor::block_on(
                    NodeSubscription::declare(
                        node,
                        key,
                        token.clone(),
                        &qos,
                        64,
                        64 * 1024 * 1024,
                        decoder,
                    ),
                )?))
            }
            _ => eyre::bail!("topic belongs to a different ROS2 transport"),
        };
        Ok(Ros2Subscription {
            topic_name: topic.name.clone(),
            subscription,
            deserializer: StructDeserializer::new(Cow::Owned(topic.type_info.clone())),
        })
    }

    /// Create a ROS2 service client.
    ///
    /// Waits (bounded) for a matching service server to become available
    /// before returning. ROS2 services require **reliable** QoS.
    ///
    /// ```python
    /// client = ros2_node.create_service_client(
    ///     "/add_two_ints", "example_interfaces/AddTwoInts",
    ///     Ros2QosPolicies(reliable=True),
    /// )
    /// response = client.call(pa.array([{"a": 2, "b": 3}]))
    /// ```
    ///
    /// warnings:
    /// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
    ///   at any point without it being considered a breaking change.
    ///
    /// :type service_name: str
    /// :type service_type: str
    /// :type qos: dora.Ros2QosPolicies
    /// :rtype: dora.Ros2ServiceClient
    pub fn create_service_client(
        &mut self,
        py: Python<'_>,
        service_name: &str,
        service_type: String,
        qos: qos::Ros2QosPolicies,
    ) -> eyre::Result<Ros2ServiceClient> {
        let (package, type_name, request_type_info, response_type_info) =
            service_type_infos(&service_type, &self.messages)?;

        let neutral_qos: dora_ros2_bridge::transport::Ros2Qos = qos.into();
        let client = match &mut self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => {
                let qos = dora_ros2_bridge::transport::dds::to_qos_profile(&neutral_qos);
                let name = parse_ros2_name(service_name)?;
                let client = node
                    .as_inner_mut()
                    .create_client::<BridgeMessage, BridgeMessage>(
                        dora_ros2_bridge::detect_service_mapping(),
                        &name,
                        &ros2_client::ServiceTypeName::new(&package, &type_name),
                        qos.clone(),
                        qos.clone(),
                    )
                    .map_err(|e| eyre!("failed to create service client: {e:?}"))?;
                let watch = node
                    .diagnostics()
                    .watch_service(node.name(), &name, true, &qos, &qos);
                ServiceClientBackend::Dds(Box::new(watch.attach(client)))
            }
            dora_ros2_bridge::transport::Node::Zenoh(node) => {
                let dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. } =
                    self.transport.config
                else {
                    unreachable!()
                };
                let identity = resolve_service(
                    compatibility,
                    &package,
                    &type_name,
                    &TypeDescriptionResolver::from_ament_prefix_path(),
                )?;
                let domain = std::env::var("ROS_DOMAIN_ID")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(0);
                let key = DataKey::new(domain, service_name, &identity)?;
                let token = TopicToken {
                    name: service_name.into(),
                    type_name: identity.dds_name.clone(),
                    type_hash: identity.key_hash_component(),
                    qos: ZenohQosMapping::from_ros_qos(&neutral_qos).to_string(),
                };
                let client = futures::executor::block_on(NodeServiceClient::declare(
                    node,
                    key.as_str(),
                    token.clone(),
                    MAX_PENDING_REQUESTS,
                ))?;
                py.detach(|| {
                    futures::executor::block_on(wait_for_service(
                        node.graph(),
                        &token.name,
                        &token.type_name,
                        &token.type_hash,
                        &token.qos,
                        Instant::now() + Duration::from_secs(20),
                    ))
                })?;
                ServiceClientBackend::Zenoh(client)
            }
        };

        // Mirror the daemon: wait for the server before returning so the first
        // `call()` does not race service discovery. Release the GIL: this blocks
        // for up to 20s and must not freeze other Python threads.
        if let ServiceClientBackend::Dds(client) = &client {
            let node = self.dds_node()?;
            let ready = py.detach(|| {
                futures::executor::block_on(dds::wait_until_ready(
                    dds::SERVER_WAIT_TRIES,
                    dds::SERVER_WAIT_PERIOD,
                    || client.wait_for_service(node),
                ))
            });
            if !ready {
                eyre::bail!(
                    "service `{service_name}` not available after {} s",
                    dds::SERVER_WAIT_TRIES as u64 * dds::SERVER_WAIT_PERIOD.as_secs()
                );
            }
        }

        Ok(Ros2ServiceClient {
            client,
            request_type_info,
            response_type_info,
        })
    }

    /// Create a ROS2 service server.
    ///
    /// Drive it by polling [`Ros2ServiceServer::take_request`] and replying with
    /// [`Ros2ServiceServer::send_response`]. ROS2 services require **reliable** QoS.
    ///
    /// ```python
    /// server = ros2_node.create_service_server(
    ///     "/add_two_ints", "example_interfaces/AddTwoInts",
    ///     Ros2QosPolicies(reliable=True),
    /// )
    /// req = server.take_request(timeout_s=0.1)
    /// if req is not None:
    ///     request_id, value = req
    ///     args = value[0].as_py()
    ///     server.send_response(request_id, pa.array([{"sum": args["a"] + args["b"]}]))
    /// ```
    ///
    /// warnings:
    /// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
    ///   at any point without it being considered a breaking change.
    ///
    /// :type service_name: str
    /// :type service_type: str
    /// :type qos: dora.Ros2QosPolicies
    /// :rtype: dora.Ros2ServiceServer
    pub fn create_service_server(
        &mut self,
        service_name: &str,
        service_type: String,
        qos: qos::Ros2QosPolicies,
    ) -> eyre::Result<Ros2ServiceServer> {
        let (package, type_name, request_type_info, response_type_info) =
            service_type_infos(&service_type, &self.messages)?;

        let neutral_qos: dora_ros2_bridge::transport::Ros2Qos = qos.into();
        let server = match &mut self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => {
                let qos = dora_ros2_bridge::transport::dds::to_qos_profile(&neutral_qos);
                let name = parse_ros2_name(service_name)?;
                let server = node
                    .as_inner_mut()
                    .create_server::<BridgeMessage, BridgeMessage>(
                        dora_ros2_bridge::detect_service_mapping(),
                        &name,
                        &ros2_client::ServiceTypeName::new(&package, &type_name),
                        qos.clone(),
                        qos.clone(),
                    )
                    .map_err(|e| eyre!("failed to create service server: {e:?}"))?;
                let watch = node
                    .diagnostics()
                    .watch_service(node.name(), &name, false, &qos, &qos);
                ServiceServerBackend::Dds(Box::new(watch.attach(server)))
            }
            dora_ros2_bridge::transport::Node::Zenoh(node) => {
                let dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. } =
                    self.transport.config
                else {
                    unreachable!()
                };
                let identity = resolve_service(
                    compatibility,
                    &package,
                    &type_name,
                    &TypeDescriptionResolver::from_ament_prefix_path(),
                )?;
                let domain = std::env::var("ROS_DOMAIN_ID")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(0);
                let key = DataKey::new(domain, service_name, &identity)?;
                let token = TopicToken {
                    name: service_name.into(),
                    type_name: identity.dds_name.clone(),
                    type_hash: identity.key_hash_component(),
                    qos: ZenohQosMapping::from_ros_qos(&neutral_qos).to_string(),
                };
                ServiceServerBackend::Zenoh(futures::executor::block_on(
                    NodeServiceServer::declare(
                        node,
                        key.as_str(),
                        token,
                        MAX_PENDING_REQUESTS,
                        SERVICE_RESPONSE_TIMEOUT,
                    ),
                )?)
            }
        };

        Ok(Ros2ServiceServer {
            server,
            request_type_info,
            response_type_info,
            pending: HashMap::new(),
            next_id: 0,
        })
    }

    // ---- SPIKE: action constructors (issue #1170 Phase 2) ----
    pub fn create_action_client(
        &mut self,
        py: Python<'_>,
        action_name: &str,
        action_type: String,
        qos: qos::Ros2QosPolicies,
    ) -> eyre::Result<Ros2ActionClient> {
        let (package, type_name, goal_type_info, result_type_info, feedback_type_info) =
            action_type_infos(&action_type, &self.messages)?;
        let neutral_qos: dora_ros2_bridge::transport::Ros2Qos = qos.into();
        let client = match &mut self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => {
                let qos = dora_ros2_bridge::transport::dds::to_qos_profile(&neutral_qos);
                let name = parse_ros2_name(action_name)?;
                // Not `Clone`: built once for ros2-client and once for the diagnostics.
                let policies = || ros2_client::action::ActionClientQosPolicies {
                    goal_service: qos.clone(),
                    result_service: qos.clone(),
                    cancel_service: qos.clone(),
                    feedback_subscription: qos.clone(),
                    status_subscription: qos.clone(),
                };
                let client = node
                    .as_inner_mut()
                    .create_action_client::<BridgeMessage, BridgeMessage, BridgeMessage>(
                        dora_ros2_bridge::detect_service_mapping(),
                        &name,
                        &ros2_client::ActionTypeName::new(&package, &type_name),
                        policies(),
                    )
                    .map_err(|e| eyre!("failed to create action client: {e:?}"))?;
                let watch = node
                    .diagnostics()
                    .watch_action_client(node.name(), &name, &policies());
                ActionClientBackend::Dds(Box::new(watch.attach(client)))
            }
            dora_ros2_bridge::transport::Node::Zenoh(node) => {
                let dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. } =
                    self.transport.config
                else {
                    unreachable!()
                };
                let (keys, tokens) = zenoh_action_entities(
                    compatibility,
                    action_name,
                    &package,
                    &type_name,
                    &neutral_qos,
                )?;
                let readiness = tokens.clone();
                let client = futures::executor::block_on(ZenohActionClient::declare(
                    node,
                    &keys,
                    tokens,
                    &neutral_qos,
                    64 * 1024 * 1024,
                ))?;
                // Waits up to 20 s for the server: don't hold the GIL meanwhile.
                py.detach(|| {
                    futures::executor::block_on(wait_for_action_server(
                        node.graph(),
                        &readiness,
                        Instant::now() + Duration::from_secs(20),
                    ))
                })?;
                ActionClientBackend::Zenoh(Box::new(client))
            }
        };
        // As on Zenoh: wait for the server, on both sides of every match, so
        // the first goal is neither dropped nor its response lost (#4213).
        if let ActionClientBackend::Dds(client) = &client {
            let node = self.dds_node()?;
            let ready = py.detach(|| {
                futures::executor::block_on(dds::wait_until_ready(
                    dds::SERVER_WAIT_TRIES,
                    dds::SERVER_WAIT_PERIOD,
                    || client.wait_for_action_server(node),
                ))
            });
            if !ready {
                eyre::bail!(
                    "action server `{action_name}` not available after {} s",
                    dds::SERVER_WAIT_TRIES as u64 * dds::SERVER_WAIT_PERIOD.as_secs()
                );
            }
        }
        Ok(Ros2ActionClient {
            client,
            goal_type_info,
            result_type_info,
            feedback_type_info,
            goals: GoalSlots::new(MAX_CONCURRENT_GOALS),
            result_history: VecDeque::new(),
        })
    }

    pub fn create_action_server(
        &mut self,
        action_name: &str,
        action_type: String,
        qos: qos::Ros2QosPolicies,
    ) -> eyre::Result<Ros2ActionServer> {
        let (package, type_name, goal_type_info, result_type_info, feedback_type_info) =
            action_type_infos(&action_type, &self.messages)?;
        let neutral_qos: dora_ros2_bridge::transport::Ros2Qos = qos.into();
        let (server, zenoh_result_requests) =
            match &mut self.node {
                dora_ros2_bridge::transport::Node::Dds(node) => {
                    let qos = dora_ros2_bridge::transport::dds::to_qos_profile(&neutral_qos);
                    let status_qos = dora_ros2_bridge::transport::dds::to_qos_profile(
                        &dora_ros2_bridge::transport::action::action_status_qos(&neutral_qos),
                    );
                    let name = parse_ros2_name(action_name)?;
                    // Not `Clone`: built once for ros2-client and once for the diagnostics.
                    let policies = || ros2_client::action::ActionServerQosPolicies {
                        goal_service: qos.clone(),
                        result_service: qos.clone(),
                        cancel_service: qos.clone(),
                        feedback_publisher: qos.clone(),
                        status_publisher: status_qos.clone(),
                    };
                    let server = node
                        .as_inner_mut()
                        .create_action_server::<BridgeMessage, BridgeMessage, BridgeMessage>(
                            dora_ros2_bridge::detect_service_mapping(),
                            &name,
                            &ros2_client::ActionTypeName::new(&package, &type_name),
                            policies(),
                        )
                        .map_err(|e| eyre!("failed to create action server: {e:?}"))?;
                    let watch =
                        node.diagnostics()
                            .watch_action_server(node.name(), &name, &policies());
                    (
                        ActionServerBackend::Dds(Box::new(
                            watch.attach(ros2_client::action::AsyncActionServer::new(server)),
                        )),
                        None,
                    )
                }
                dora_ros2_bridge::transport::Node::Zenoh(node) => {
                    let dora_message::descriptor::Ros2TransportConfig::Zenoh {
                        compatibility, ..
                    } = self.transport.config
                    else {
                        unreachable!()
                    };
                    let (keys, tokens) = zenoh_action_entities(
                        compatibility,
                        action_name,
                        &package,
                        &type_name,
                        &neutral_qos,
                    )?;
                    let server = Arc::new(futures::executor::block_on(
                        ZenohActionServer::declare(node, &keys, tokens, &neutral_qos),
                    )?);
                    let (tx, rx) = flume::bounded(MAX_CONCURRENT_GOALS * 2);
                    let receiver = server.clone();
                    std::thread::spawn(move || {
                        futures::executor::block_on(async move {
                            while let Ok(request) = receiver.get_result.recv().await {
                                if tx.send(request).is_err() {
                                    break;
                                }
                            }
                        })
                    });
                    (ActionServerBackend::Zenoh(server), Some(rx))
                }
            };
        Ok(Ros2ActionServer {
            server,
            goal_type_info,
            result_type_info,
            feedback_type_info,
            executing: GoalSlots::new(MAX_CONCURRENT_GOALS),
            zenoh_cancel: Default::default(),
            zenoh_result_requests,
            pending_result_requests: HashMap::new(),
            pending_result_seq: 0,
        })
    }
    // ---- END SPIKE ----

    /// Set a ROS2 parameter. The parameter must have been declared (via the
    /// `parameters=` argument of `new_node`); the change is published on
    /// `/parameter_events` and visible to `ros2 param get` and rclpy clients.
    ///
    /// :type name: str
    /// :type value: bool | int | float | str | bytes | list
    pub fn set_parameter(&self, name: &str, value: Bound<'_, PyAny>) -> eyre::Result<()> {
        let py = value.py();
        let value = py_to_parameter_value(&value)
            .wrap_err_with(|| format!("invalid value for parameter `{name}`"))?;
        // Type stability is enforced by the validator registered in `new_node`,
        // which ros2-client and the Zenoh parameter server also apply to remote
        // `ros2 param set` calls.
        match &self.parameters {
            // Releases the GIL while it waits for earlier sets' events and
            // publishes its own, so other Python threads keep running.
            Some(parameters) => {
                py.detach(|| futures::executor::block_on(parameters.set(name, value)))
            }
            None => self.parameter_dds_node()?.set_parameter(name, value),
        }
        .map_err(|e| eyre!("failed to set parameter `{name}`: {e}"))
    }

    /// Get a ROS2 parameter value, or `None` if it is not set.
    ///
    /// :type name: str
    /// :rtype: bool | int | float | str | bytes | list | None
    pub fn get_parameter(&self, py: Python<'_>, name: &str) -> eyre::Result<Py<PyAny>> {
        let value = match &self.parameters {
            Some(parameters) => parameters.get(name),
            None => self.parameter_dds_node()?.get_parameter(name),
        };
        match value {
            Some(value) => parameter_value_to_py(py, &value),
            None => Ok(py.None()),
        }
    }

    /// List the names of all declared ROS2 parameters.
    ///
    /// :rtype: list[str]
    pub fn list_parameters(&self) -> Vec<String> {
        match &self.parameters {
            Some(parameters) => parameters.list(),
            None => self
                .dds_node()
                .map(|node| node.list_parameters())
                .unwrap_or_default(),
        }
    }

    /// Whether a ROS2 parameter with the given name is declared.
    ///
    /// :type name: str
    /// :rtype: bool
    pub fn has_parameter(&self, name: &str) -> bool {
        match &self.parameters {
            Some(parameters) => parameters.has(name),
            None => self.dds_node().is_ok_and(|node| node.has_parameter(name)),
        }
    }

    /// Create a client for the parameters of another ROS2 node, given its
    /// fully qualified name (e.g. `/robot/arm`). Waits until the node's
    /// parameter services are available, for up to `timeout_s` (default 20s).
    ///
    /// ```python
    /// arm = ros2_node.create_parameter_client("/robot/arm")
    /// arm.get(["speed"])           # {"speed": 1.5}
    /// arm.set({"speed": 2.0})      # [(True, "")]
    /// arm.take_event()             # {"new": {}, "changed": {"speed": 2.0}, "deleted": []}
    /// ```
    ///
    /// :type node: str
    /// :type timeout_s: float, optional
    /// :rtype: Ros2ParameterClient
    #[pyo3(signature = (node, timeout_s=None))]
    pub fn create_parameter_client(
        &mut self,
        py: Python<'_>,
        node: &str,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Ros2ParameterClient> {
        use dora_ros2_bridge::transport::{
            parameters::{DdsParameterClient, ParameterClient},
            zenoh::parameters::ParameterClient as ZenohParameterClient,
        };
        let timeout = timeout_or(timeout_s, 20.0);
        let target = node;
        let client = match &mut self.node {
            dora_ros2_bridge::transport::Node::Dds(node) => {
                let client = DdsParameterClient::new(node.as_inner_mut(), target)
                    .map_err(|error| eyre!(error))?;
                let node = node.as_inner();
                // Releases the GIL: this waits for discovery.
                py.detach(|| futures::executor::block_on(client.wait_for_services(node, timeout)))
                    .map_err(|error| eyre!(error))?;
                ParameterClient::Dds(Box::new(client))
            }
            dora_ros2_bridge::transport::Node::Zenoh(node) => {
                let dora_message::descriptor::Ros2TransportConfig::Zenoh { compatibility, .. } =
                    self.transport.config
                else {
                    unreachable!()
                };
                let types = ParameterTypes::resolve(
                    compatibility,
                    &TypeDescriptionResolver::from_ament_prefix_path(),
                )
                .wrap_err("a ROS2 parameter client on Zenoh needs the `rcl_interfaces` types")?;
                let node = &*node;
                let client = futures::executor::block_on(ZenohParameterClient::declare(
                    node, target, &types,
                ))
                .wrap_err_with(|| format!("failed to create a parameter client for `{target}`"))?;
                py.detach(|| futures::executor::block_on(client.wait_for_services(node, timeout)))
                    .wrap_err_with(|| {
                        format!("the parameter services of `{target}` are not available")
                    })?;
                ParameterClient::Zenoh(Box::new(client))
            }
        };
        Ok(Ros2ParameterClient { client })
    }
}

/// Parse a fully-qualified ROS2 name (e.g. `/ns/sub/base`) into a
/// `ros2_client::Name`. `ros2_client::Name` requires the base name to be a
/// single token (no slashes) while the namespace may be multi-component, so we
/// split at the last `/`: `/demo_params/get_parameters` -> namespace
/// `/demo_params`, base `get_parameters`. A single-segment name (`/base` or
/// `base`) keeps namespace `/`.
fn parse_ros2_name(full: &str) -> eyre::Result<ros2_client::Name> {
    let trimmed = full.trim_end_matches('/');
    let (namespace, base) = match trimmed.rsplit_once('/') {
        Some((ns, base)) => (if ns.is_empty() { "/" } else { ns }, base),
        None => ("/", trimmed),
    };
    ros2_client::Name::new(namespace, base)
        .map_err(|e| eyre!("failed to parse ROS2 name `{full}`: {e}"))
}

/// Convert a Python value into a `ros2_client::ParameterValue`, mirroring the
/// ROS2 ParameterValue variants. `bool` is checked before `int` (Python `bool`
/// is an `int` subclass); arrays must be homogeneous and non-empty (an empty
/// list is ambiguous).
fn py_to_parameter_value(v: &Bound<'_, PyAny>) -> eyre::Result<ros2_client::ParameterValue> {
    use ros2_client::ParameterValue as P;
    if v.is_instance_of::<pyo3::types::PyBytes>() {
        return Ok(P::ByteArray(v.extract::<Vec<u8>>()?));
    }
    if v.is_instance_of::<pyo3::types::PyBool>() {
        return Ok(P::Boolean(v.extract::<bool>()?));
    }
    // A Python `int` always maps to ROS Integer; never silently demote an
    // out-of-i64-range int to Double (ROS2 has no uint64 / bigint param type).
    if v.is_instance_of::<pyo3::types::PyInt>() {
        return v
            .extract::<i64>()
            .map(P::Integer)
            .map_err(|_| eyre!("integer parameter out of i64 range"));
    }
    // Gate float on the concrete `PyFloat` type rather than a permissive
    // `extract::<f64>()`, which would also accept anything with `__float__`
    // (e.g. `numpy.int64`) and silently demote an int-typed value to Double.
    if v.is_instance_of::<pyo3::types::PyFloat>() {
        return Ok(P::Double(v.extract::<f64>()?));
    }
    if v.is_instance_of::<pyo3::types::PyString>() {
        return Ok(P::String(v.extract::<String>()?));
    }
    if let Ok(list) = v.cast::<PyList>() {
        return py_list_to_parameter_value(list);
    }
    eyre::bail!(
        "unsupported parameter value (use bool/int/float/str/bytes or a non-empty homogeneous list)"
    )
}

/// Convert a Python `list` into a ROS2 array `ParameterValue`. The element type
/// is taken from the first item and *every* element must match it: classifying
/// by repeated `extract::<Vec<T>>()` instead would silently coerce a stray
/// `bool` into an integer array (`[True, 2]` -> `[1, 2]`), violating the
/// homogeneous-array contract. Empty lists are rejected (ambiguous type).
fn py_list_to_parameter_value(
    list: &Bound<'_, PyList>,
) -> eyre::Result<ros2_client::ParameterValue> {
    use pyo3::types::{PyBool, PyFloat, PyInt, PyString};
    use ros2_client::ParameterValue as P;
    let Some(first) = list.iter().next() else {
        eyre::bail!(
            "empty list is an ambiguous parameter type (cannot infer the array element type)"
        )
    };
    // `bool` before `int`: Python `bool` is an `int` subclass.
    if first.is_instance_of::<PyBool>() {
        let mut out = Vec::with_capacity(list.len());
        for item in list.iter() {
            if !item.is_instance_of::<PyBool>() {
                eyre::bail!("non-homogeneous list: expected every element to be a bool");
            }
            out.push(item.extract::<bool>()?);
        }
        return Ok(P::BooleanArray(out));
    }
    if first.is_instance_of::<PyInt>() {
        let mut out = Vec::with_capacity(list.len());
        for item in list.iter() {
            // `bool` is an `int` subclass, so exclude it explicitly: `[1, True]`
            // must be rejected, not coerced into `[1, 1]`.
            if item.is_instance_of::<PyBool>() || !item.is_instance_of::<PyInt>() {
                eyre::bail!("non-homogeneous list: expected every element to be an int");
            }
            out.push(
                item.extract::<i64>()
                    .map_err(|_| eyre!("integer list element out of i64 range"))?,
            );
        }
        return Ok(P::IntegerArray(out));
    }
    if first.is_instance_of::<PyFloat>() {
        let mut out = Vec::with_capacity(list.len());
        for item in list.iter() {
            if !item.is_instance_of::<PyFloat>() {
                eyre::bail!("non-homogeneous list: expected every element to be a float");
            }
            out.push(item.extract::<f64>()?);
        }
        return Ok(P::DoubleArray(out));
    }
    if first.is_instance_of::<PyString>() {
        let mut out = Vec::with_capacity(list.len());
        for item in list.iter() {
            if !item.is_instance_of::<PyString>() {
                eyre::bail!("non-homogeneous list: expected every element to be a str");
            }
            out.push(item.extract::<String>()?);
        }
        return Ok(P::StringArray(out));
    }
    eyre::bail!("unsupported list element type (use bool/int/float/str)")
}

/// Convert a `ros2_client::ParameterValue` into a Python object.
fn parameter_value_to_py(
    py: Python<'_>,
    v: &ros2_client::ParameterValue,
) -> eyre::Result<Py<PyAny>> {
    use pyo3::IntoPyObject;
    use ros2_client::ParameterValue as P;
    let obj = match v {
        P::NotSet => py.None(),
        P::Boolean(b) => b
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .to_owned()
            .into_any()
            .unbind(),
        P::Integer(i) => i
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::Double(d) => d
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::String(s) => s
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::ByteArray(b) => pyo3::types::PyBytes::new(py, b).into_any().unbind(),
        P::BooleanArray(a) => a
            .clone()
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::IntegerArray(a) => a
            .clone()
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::DoubleArray(a) => a
            .clone()
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
        P::StringArray(a) => a
            .clone()
            .into_pyobject(py)
            .map_err(|e| eyre!("{e:?}"))?
            .into_any()
            .unbind(),
    };
    Ok(obj)
}

/// Parse a `namespace/Service` (or `namespace::Service`) type string into its
/// package + type name and the `_Request`/`_Response` `TypeInfo`s the bridge
/// uses to (de)serialize each side. Shared by the service client and server.
fn service_type_infos(
    service_type: &str,
    messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<(String, String, TypeInfo<'static>, TypeInfo<'static>)> {
    let (package, type_name) = match (service_type.split_once('/'), service_type.split_once("::")) {
        (Some(t), None) => t,
        (None, Some(t)) => t,
        _ => eyre::bail!(
            "Expected service type in the format `namespace/service` or `namespace::service`, such as `example_interfaces/AddTwoInts` but got: {service_type}"
        ),
    };

    let request_type_info = TypeInfo {
        package_name: package.to_owned().into(),
        message_name: format!("{type_name}_Request").into(),
        messages: messages.clone(),
    };
    let response_type_info = TypeInfo {
        package_name: package.to_owned().into(),
        message_name: format!("{type_name}_Response").into(),
        messages: messages.clone(),
    };

    Ok((
        package.to_owned(),
        type_name.to_owned(),
        request_type_info,
        response_type_info,
    ))
}

/// ROS2 Node Options
/// :type rosout: bool, optional
///
#[derive(Clone, Default)]
#[pyclass(from_py_object)]
#[non_exhaustive]
pub struct Ros2NodeOptions {
    pub rosout: bool,
}

#[pymethods]
impl Ros2NodeOptions {
    #[pyo3(signature = (rosout=None))]
    #[new]
    pub fn new(rosout: Option<bool>) -> Self {
        Self {
            rosout: rosout.unwrap_or(false),
        }
    }
}

impl From<Ros2NodeOptions> for ros2_client::NodeOptions {
    fn from(value: Ros2NodeOptions) -> Self {
        ros2_client::NodeOptions::new().enable_rosout(value.rosout)
    }
}

/// ROS2 Topic
/// :type rosout: bool, optional
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
#[pyclass]
#[non_exhaustive]
pub struct Ros2Topic {
    /// The ROS2 topic name as passed to `create_topic`, e.g. `/turtle1/pose`.
    name: String,
    topic: TopicBackend,
    type_info: TypeInfo<'static>,
}

enum TopicBackend {
    Dds(rustdds::Topic),
    Zenoh {
        key: String,
        token: TopicToken,
        qos: dora_ros2_bridge::transport::Ros2Qos,
    },
}

/// ROS2 Publisher
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
#[pyclass]
#[non_exhaustive]
pub struct Ros2Publisher {
    publisher: PublisherBackend,
    type_info: TypeInfo<'static>,
}

enum PublisherBackend {
    Dds(Watched<ros2_client::Publisher<TypedValue<'static>>>),
    /// Locked for each publish: the attachment's sequence number is taken
    /// before the put, so two puts at once could go out of order, which
    /// rmw_zenoh counts as lost messages. rmw_zenoh locks each publisher too.
    Zenoh(std::sync::Mutex<NodePublisher>),
}

#[pymethods]
impl Ros2Publisher {
    /// Publish a message into ROS2 topic.
    ///
    /// Remember that the data format should respect the structure of the ROS2 message using an arrow Structure.
    ///
    /// ex:
    /// ```python
    /// gripper_command.publish(
    ///     pa.array(
    ///         [
    ///             {
    ///                 "name": "gripper",
    ///                 "cmd": np.float32(5),
    ///             }
    ///         ]
    ///     ),
    /// )
    /// ```
    ///
    /// :type data: pyarrow.Array
    /// :rtype: None
    ///
    pub fn publish(&self, data: Bound<'_, PyAny>) -> eyre::Result<()> {
        let value = pyarrow_to_array_data(&data)?;
        self.publish_array_data(data.py(), value)
    }
}

impl Ros2Publisher {
    /// `publish` once the pyarrow array is converted.
    fn publish_array_data(&self, py: Python<'_>, value: ArrayData) -> eyre::Result<()> {
        //// add type info to ensure correct serialization (e.g. struct types
        //// and map types need to be serialized differently)
        let typed_value = TypedValue {
            value: &make_array(value),
            type_info: &self.type_info,
        };

        match &self.publisher {
            PublisherBackend::Dds(publisher) => publisher
                .publish(typed_value)
                .map_err(|e| e.forget_data())
                .context("publish failed")?,
            PublisherBackend::Zenoh(publisher) => {
                let cdr = serialize_raw_cdr(&typed_value)?;
                // A reliable Zenoh publish can wait for the network: don't
                // hold the GIL meanwhile. Take the lock only after releasing
                // the GIL: a thread waiting for it while holding the GIL would
                // deadlock with the publish that holds it and needs the GIL back.
                py.detach(|| {
                    let publisher = publisher
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    futures::executor::block_on(publisher.publish(&cdr))
                })?;
            }
        }
        Ok(())
    }
}

/// ROS2 Subscription
///
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
#[pyclass]
#[non_exhaustive]
pub struct Ros2Subscription {
    /// Name of the subscribed ROS2 topic (see [`Ros2Subscription::topic_name`]).
    topic_name: String,
    deserializer: StructDeserializer<'static>,
    subscription: SubscriptionBackend,
}

// One per subscription; the size difference between the backends does not matter.
#[allow(clippy::large_enum_variant)]
enum SubscriptionBackend {
    Dds(Option<Watched<ros2_client::Subscription<ArrayData>>>),
    Zenoh(Option<NodeSubscription<ArrayData>>),
}

#[pymethods]
impl Ros2Subscription {
    pub fn next(&self, py: Python) -> eyre::Result<Option<Py<PyAny>>> {
        let value = match &self.subscription {
            SubscriptionBackend::Dds(subscription) => {
                let message = subscription
                    .as_ref()
                    .context("subscription was already used")?
                    .take_seed(self.deserializer.clone())
                    .context("failed to take next message from subscription")?;
                let Some((value, _)) = message else {
                    return Ok(None);
                };
                value
            }
            SubscriptionBackend::Zenoh(subscription) => {
                let Some((value, _)) = subscription
                    .as_ref()
                    .context("subscription was already used")?
                    .try_recv()?
                else {
                    return Ok(None);
                };
                value
            }
        };

        let message = value.to_pyarrow(py)?.unbind();
        // TODO: add `info`

        Ok(Some(message))
    }
}

impl Ros2Subscription {
    /// The name of the ROS2 topic this subscription reads, e.g. `/turtle1/pose`.
    ///
    /// Used as the default event `id` when the subscription is merged into a
    /// dora node's event loop (`Node.merge_external_events`).
    pub fn topic_name(&self) -> &str {
        &self.topic_name
    }

    pub fn into_stream(&mut self) -> eyre::Result<Ros2SubscriptionStream> {
        let subscription = match &mut self.subscription {
            SubscriptionBackend::Dds(value) => Ros2SubscriptionStreamBackend::Dds(
                value.take().context("subscription was already used")?,
            ),
            SubscriptionBackend::Zenoh(value) => Ros2SubscriptionStreamBackend::Zenoh(
                value.take().context("subscription was already used")?,
            ),
        };

        Ok(Ros2SubscriptionStream {
            deserializer: self.deserializer.clone(),
            subscription,
        })
    }
}

pub struct Ros2SubscriptionStream {
    deserializer: StructDeserializer<'static>,
    subscription: Ros2SubscriptionStreamBackend,
}

// One per subscription; the size difference between the backends does not matter.
#[allow(clippy::large_enum_variant)]
enum Ros2SubscriptionStreamBackend {
    Dds(Watched<ros2_client::Subscription<ArrayData>>),
    Zenoh(NodeSubscription<ArrayData>),
}

impl Ros2SubscriptionStream {
    pub fn as_stream(&self) -> std::pin::Pin<Box<dyn Stream<Item = eyre::Result<ArrayData>> + '_>> {
        match &self.subscription {
            Ros2SubscriptionStreamBackend::Dds(subscription) => Box::pin(
                subscription
                    .async_stream_seed(self.deserializer.clone())
                    .map(|result| result.map(|(data, _)| data).map_err(Into::into)),
            ),
            Ros2SubscriptionStreamBackend::Zenoh(subscription) => Box::pin(
                futures::stream::unfold(subscription, |subscription| async move {
                    Some((
                        subscription
                            .recv_async()
                            .await
                            .map(|(data, _)| data)
                            .map_err(Into::into),
                        subscription,
                    ))
                }),
            ),
        }
    }
}

impl Stream for Ros2SubscriptionStream {
    type Item = eyre::Result<ArrayData>;

    fn poll_next(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<Self::Item>> {
        let s = self.as_stream();
        futures::pin_mut!(s);
        s.poll_next_unpin(cx)
    }
}

/// ROS2 service client. Create via [`Ros2Node::create_service_client`].
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
// ---- SPIKE: action types + helper (issue #1170 Phase 2) ----
fn action_type_infos(
    action_type: &str,
    messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<(
    String,
    String,
    TypeInfo<'static>,
    TypeInfo<'static>,
    TypeInfo<'static>,
)> {
    let (package, type_name) = match (action_type.split_once('/'), action_type.split_once("::")) {
        (Some(t), None) => t,
        (None, Some(t)) => t,
        _ => eyre::bail!(
            "Expected action type `namespace/Action` or `namespace::Action`, got: {action_type}"
        ),
    };
    let mk = |suffix: &str| TypeInfo {
        package_name: package.to_owned().into(),
        message_name: format!("{type_name}_{suffix}").into(),
        messages: messages.clone(),
    };
    Ok((
        package.to_owned(),
        type_name.to_owned(),
        mk("Goal"),
        mk("Result"),
        mk("Feedback"),
    ))
}

fn zenoh_action_entities(
    compatibility: dora_message::descriptor::RmwZenohCompatibility,
    action_name: &str,
    package: &str,
    action_type: &str,
    qos: &dora_ros2_bridge::transport::Ros2Qos,
) -> eyre::Result<(ActionKeys, ActionTokens)> {
    let resolver = TypeDescriptionResolver::from_ament_prefix_path();
    let identities = resolve_action(compatibility, package, action_type, &resolver)?;
    let find = |suffix: &str| {
        identities
            .iter()
            .find(|identity| identity.ros_name.ends_with(suffix))
            .cloned()
            .with_context(|| format!("missing action identity {suffix}"))
    };
    let send_goal = find("_SendGoal")?;
    let get_result = find("_GetResult")?;
    let feedback = find("_FeedbackMessage")?;
    let cancel = resolve_service(compatibility, "action_msgs", "CancelGoal", &resolver)?;
    let status = resolve_message(compatibility, "action_msgs", "GoalStatusArray", &resolver)?;
    let endpoints = dora_ros2_bridge::transport::action::ActionEndpoints::new(
        action_name,
        package,
        action_type,
    );
    let domain = std::env::var("ROS_DOMAIN_ID")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0);
    let key = |name: &str, identity| -> eyre::Result<String> {
        Ok(DataKey::new(domain, name, identity)?.as_str().into())
    };
    let qos_string = ZenohQosMapping::from_ros_qos(qos).to_string();
    let status_qos = dora_ros2_bridge::transport::action::zenoh::action_status_qos(qos);
    let token =
        |name: &str,
         identity: &dora_ros2_bridge::transport::zenoh::compatibility::RosTypeIdentity| {
            TopicToken {
                name: name.into(),
                type_name: identity.dds_name.clone(),
                type_hash: identity.key_hash_component(),
                qos: qos_string.clone(),
            }
        };
    Ok((
        ActionKeys {
            send_goal: key(&endpoints.send_goal.name, &send_goal)?,
            get_result: key(&endpoints.get_result.name, &get_result)?,
            cancel_goal: key(&endpoints.cancel_goal.name, &cancel)?,
            feedback: key(&endpoints.feedback.name, &feedback)?,
            status: key(&endpoints.status.name, &status)?,
        },
        ActionTokens {
            send_goal: token(&endpoints.send_goal.name, &send_goal),
            get_result: token(&endpoints.get_result.name, &get_result),
            cancel_goal: token(&endpoints.cancel_goal.name, &cancel),
            feedback: token(&endpoints.feedback.name, &feedback),
            status: TopicToken {
                qos: ZenohQosMapping::from_ros_qos(&status_qos).to_string(),
                ..token(&endpoints.status.name, &status)
            },
        },
    ))
}

#[pyclass]
#[non_exhaustive]
pub struct Ros2ActionClient {
    client: ActionClientBackend,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
    goals: GoalSlots<String, ros2_client::action::GoalId>,
    // A cancel can free a slot before the client collects the result.
    result_history: VecDeque<(String, ros2_client::action::GoalId)>,
}

enum ActionClientBackend {
    Dds(
        Box<
            Watched<ros2_client::action::ActionClient<BridgeMessage, BridgeMessage, BridgeMessage>>,
        >,
    ),
    Zenoh(Box<ZenohActionClient>),
}

#[pyclass]
#[non_exhaustive]
pub struct Ros2ActionServer {
    server: ActionServerBackend,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
    executing: GoalSlots<String, PythonServerGoal>,
    /// What a native-Zenoh server's cancel requests have changed. It sits
    /// behind a lock so `take_cancel` keeps taking `&self`: a thread waiting
    /// for a cancel request must not block `send_feedback` on another thread.
    zenoh_cancel: std::sync::Mutex<ZenohCancelState>,
    zenoh_result_requests:
        Option<flume::Receiver<dora_ros2_bridge::transport::zenoh::service::ServiceRequest>>,
    pending_result_requests: HashMap<String, (dora_ros2_bridge::transport::RequestId, u64)>,
    /// Monotonic counter used to evict the oldest stashed request on overflow.
    pending_result_seq: u64,
}

enum ActionServerBackend {
    Dds(
        Box<
            Watched<
                ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
            >,
        >,
    ),
    Zenoh(Arc<ZenohActionServer>),
}

enum PythonServerGoal {
    Dds(
        ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
        Instant,
    ),
    Zenoh(ZenohServerGoal, Instant),
}

/// The cancel bookkeeping of a native-Zenoh action server.
#[derive(Default)]
struct ZenohCancelState {
    /// Keys of the executing goals a cancel request moved to canceling.
    canceling: HashSet<String>,
    /// The last [`MAX_CONCURRENT_GOALS`] goals the server finished, so a cancel
    /// naming one is answered `ERROR_GOAL_TERMINATED` like `rcl_action` does.
    finished: VecDeque<ZenohServerGoal>,
}

impl ZenohCancelState {
    fn lock(state: &std::sync::Mutex<Self>) -> std::sync::MutexGuard<'_, Self> {
        // The state stays consistent if a holder panicked: every update is a
        // single insert or remove.
        state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }
}

/// A goal of a native-Zenoh action server, as its `CancelGoal` and status
/// replies need it.
#[derive(Clone, Copy)]
struct ZenohServerGoal {
    id: ros2_client::action::GoalId,
    /// When the goal was accepted, as sent in the `SendGoal` response.
    stamp: ros2_client::builtin_interfaces::Time,
    status: ros2_client::action::GoalStatusEnum,
}

impl CancelableGoal for ZenohServerGoal {
    fn goal_info(&self) -> ros2_client::action::GoalInfo {
        ros2_client::action::GoalInfo {
            goal_id: self.id,
            stamp: self.stamp,
        }
    }

    fn status(&self) -> ros2_client::action::GoalStatusEnum {
        self.status
    }

    fn set_status(&mut self, status: ros2_client::action::GoalStatusEnum) {
        self.status = status;
    }
}

impl PythonServerGoal {
    fn created(&self) -> Instant {
        match self {
            Self::Dds(_, created) | Self::Zenoh(_, created) => *created,
        }
    }
}
const ACTION_GOAL_TIMEOUT_S: f64 = 30.0;
const ACTION_RESULT_TIMEOUT_S: f64 = 300.0;

#[pymethods]
impl Ros2ActionClient {
    // SPIKE: client block_on borrow proof — async_send_goal borrows &self.client
    // and is raced against Delay inside one block_on.
    #[pyo3(signature = (goal, timeout_s=None))]
    pub fn send_goal(
        &mut self,
        goal: Bound<'_, PyAny>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<String>> {
        if self.goals.len() >= MAX_CONCURRENT_GOALS {
            eyre::bail!("max concurrent goals ({MAX_CONCURRENT_GOALS}) reached");
        }
        let py = goal.py();
        let array_data = pyarrow_to_array_data(&goal)?;
        let timeout = timeout_or(timeout_s, ACTION_GOAL_TIMEOUT_S);
        let goal_type_info = self.goal_type_info.clone();
        let (goal_id, accepted) = py.detach(|| {
            let _guard = TypeInfoGuard::serialize(goal_type_info);
            match &self.client {
                ActionClientBackend::Dds(client) => futures::executor::block_on(async {
                    let send = client.async_send_goal(BridgeMessage(Some(array_data)));
                    futures::pin_mut!(send);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(send, delay).await {
                        futures::future::Either::Left((r, _)) => r
                            .map(|(id, response)| (id, response.accepted))
                            .map_err(|e| eyre!("failed to send action goal: {e:?}")),
                        futures::future::Either::Right(_) => {
                            eyre::bail!("action goal send timed out after {timeout:?}")
                        }
                    }
                }),
                ActionClientBackend::Zenoh(client) => {
                    let goal_id = ros2_client::action::GoalId::new_random();
                    let request = serialize_cdr(&ros2_client::action::SendGoalRequest {
                        goal_id,
                        goal: BridgeMessage(Some(array_data)),
                    })?;
                    let response =
                        futures::executor::block_on(client.send_goal.call(request, timeout))?;
                    let response: ros2_client::action::SendGoalResponse =
                        deserialize_cdr(&response)?;
                    Ok((goal_id, response.accepted))
                }
            }
        })?;
        if !accepted {
            return Ok(None);
        }
        let id = goal_id.uuid.to_string();
        self.goals.insert(id.clone(), goal_id)?;
        Ok(Some(id))
    }

    /// Poll up to `timeout_s` (default 1.0) for one feedback message for `goal_id`.
    #[pyo3(signature = (goal_id, timeout_s=None))]
    pub fn take_feedback(
        &self,
        py: Python<'_>,
        goal_id: &str,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<Py<PyAny>>> {
        let gid = *self
            .goals
            .get(goal_id)
            .with_context(|| format!("unknown goal_id {goal_id:?}"))?;
        let timeout = timeout_or(timeout_s, 1.0);
        let feedback_type_info = self.feedback_type_info.clone();
        let msg = py.detach(|| {
            let _guard = TypeInfoGuard::deserialize(feedback_type_info);
            match &self.client {
                ActionClientBackend::Dds(client) => futures::executor::block_on(async {
                    // feedback_stream is !Unpin (a FilterMap over async closures);
                    // pin the STREAM so `.next()` (which requires Self: Unpin) works.
                    let s = client.feedback_stream(gid);
                    futures::pin_mut!(s);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(s.next(), delay).await {
                        futures::future::Either::Left((Some(r), _)) => r
                            .map(|fb| fb.0)
                            .map_err(|e| eyre!("feedback read error: {e:?}")),
                        futures::future::Either::Left((None, _)) => Ok(None),
                        futures::future::Either::Right(_) => Ok(None),
                    }
                }),
                ActionClientBackend::Zenoh(client) => futures::executor::block_on(async {
                    let recv = client.feedback.recv_async();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => {
                            let (payload, _) = result?;
                            let message: ros2_client::action::FeedbackMessage<BridgeMessage> =
                                deserialize_cdr(&payload)?;
                            Ok(message.feedback.0.filter(|_| message.goal_id == gid))
                        }
                        futures::future::Either::Right(_) => Ok(None),
                    }
                }),
            }
        })?;
        match msg {
            Some(data) => Ok(Some(data.to_pyarrow(py)?.unbind())),
            None => Ok(None),
        }
    }

    /// Request and block for the terminal result of `goal_id`. Returns
    /// (status_str, result_array), or None on timeout (slot kept for retry).
    #[pyo3(signature = (goal_id, timeout_s=None))]
    pub fn take_result(
        &mut self,
        py: Python<'_>,
        goal_id: &str,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<(String, Py<PyAny>)>> {
        let gid = *self
            .goals
            .get(goal_id)
            .or_else(|| {
                self.result_history
                    .iter()
                    .find_map(|(key, id)| (key == goal_id).then_some(id))
            })
            .with_context(|| format!("unknown goal_id {goal_id:?}"))?;
        let timeout = timeout_or(timeout_s, ACTION_RESULT_TIMEOUT_S);
        let result_type_info = self.result_type_info.clone();
        let out = py.detach(|| {
            let _guard = TypeInfoGuard::deserialize(result_type_info);
            match &self.client {
                ActionClientBackend::Dds(client) => futures::executor::block_on(async {
                    let req = client.async_request_result(gid);
                    futures::pin_mut!(req);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(req, delay).await {
                        futures::future::Either::Left((r, _)) => {
                            r.map(Some).map_err(|e| eyre!("result error: {e:?}"))
                        }
                        futures::future::Either::Right(_) => Ok(None),
                    }
                }),
                ActionClientBackend::Zenoh(client) => {
                    let request =
                        serialize_cdr(&ros2_client::action::GetResultRequest { goal_id: gid })?;
                    let response =
                        futures::executor::block_on(client.get_result.call(request, timeout));
                    match response {
                        Ok(payload) => {
                            let response: ros2_client::action::GetResultResponse<BridgeMessage> =
                                deserialize_cdr(&payload)?;
                            Ok(Some((response.status, response.result)))
                        }
                        Err(dora_ros2_bridge::transport::zenoh::service::ServiceError::Timeout) => {
                            Ok(None)
                        }
                        Err(error) => Err(error.into()),
                    }
                }
            }
        })?;
        match out {
            Some((status, msg)) => {
                self.goals.remove(goal_id);
                self.result_history.retain(|(_, id)| *id != gid);
                let status_str = status_enum_to_str(status);
                let data = msg.0.context("action result contained no data")?;
                Ok(Some((status_str, data.to_pyarrow(py)?.unbind())))
            }
            None => Ok(None),
        }
    }

    /// Cancel a goal (`goal_id`) or all goals (`None`). Returns the
    /// CancelGoalResponse return_code as an int. A cancel-all reply frees all
    /// local slots, even for goals the server omits. By ID, accepted cancels
    /// and replies for terminated or unknown goals free the slot.
    /// `take_result` can use the last eight released IDs with uncollected
    /// results, except IDs reported unknown.
    #[pyo3(signature = (goal_id=None, timeout_s=None))]
    pub fn cancel(
        &mut self,
        py: Python<'_>,
        goal_id: Option<&str>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<i8> {
        let timeout = timeout_or(timeout_s, 10.0);
        let gid = match goal_id {
            Some(s) => *self
                .goals
                .get(s)
                .with_context(|| format!("unknown goal_id {s:?}"))?,
            None => ros2_client::action::GoalId::ZERO,
        };
        let stamp = ros2_client::builtin_interfaces::Time::ZERO;
        let response = py.detach(|| match &self.client {
            ActionClientBackend::Dds(client) => futures::executor::block_on(async {
                let fut = client.async_cancel_goal(gid, stamp);
                futures::pin_mut!(fut);
                let delay = futures_timer::Delay::new(timeout);
                match futures::future::select(fut, delay).await {
                    futures::future::Either::Left((r, _)) => {
                        r.map_err(|e| eyre!("cancel error: {e:?}"))
                    }
                    futures::future::Either::Right(_) => eyre::bail!("cancel timed out"),
                }
            }),
            ActionClientBackend::Zenoh(client) => {
                #[derive(serde::Serialize)]
                struct CancelRequest {
                    goal_info: ros2_client::action::GoalInfo,
                }
                let request = serialize_cdr(&CancelRequest {
                    goal_info: ros2_client::action::GoalInfo {
                        goal_id: gid,
                        stamp,
                    },
                })?;
                let response =
                    futures::executor::block_on(client.cancel_goal.call(request, timeout))?;
                deserialize_cdr(&response)
            }
        })?;
        apply_cancel_response(
            &mut self.goals,
            &mut self.result_history,
            goal_id,
            &response,
        );
        Ok(response.return_code as i8)
    }
}

fn apply_cancel_response(
    goals: &mut GoalSlots<String, ros2_client::action::GoalId>,
    history: &mut VecDeque<(String, ros2_client::action::GoalId)>,
    goal_id: Option<&str>,
    response: &ros2_client::action::CancelGoalResponse,
) {
    use ros2_client::action_msgs::CancelGoalResponseEnum;

    let mut keep_result = |key: String| {
        if let Some(id) = goals.remove(&key) {
            history.push_back((key, id));
        }
    };
    for info in &response.goals_canceling {
        keep_result(info.goal_id.uuid.to_string());
    }
    match (goal_id, response.return_code) {
        // Cancel-all resets every local slot, including goals already finished or evicted.
        (None, _) => {
            history.extend(goals.iter().map(|(key, &id)| (key.clone(), id)));
            goals.clear();
        }
        (Some(key), CancelGoalResponseEnum::GoalTerminated) => keep_result(key.to_owned()),
        (Some(key), CancelGoalResponseEnum::UnknownGoal) => {
            goals.remove(key);
        }
        _ => {}
    }
    history.drain(..history.len().saturating_sub(MAX_CONCURRENT_GOALS));
}

#[pymethods]
impl Ros2ActionServer {
    #[pyo3(signature = (timeout_s=None))]
    pub fn take_goal(
        &mut self,
        py: Python<'_>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<(String, Py<PyAny>)>> {
        let timeout = timeout_or(timeout_s, 1.0);
        let goal_type_info = self.goal_type_info.clone();
        let taken: Option<(PythonServerGoal, ArrayData)> = py.detach(|| {
            let _guard = TypeInfoGuard::deserialize(goal_type_info);
            match &self.server {
                ActionServerBackend::Dds(server) => futures::executor::block_on(async {
                    let recv = server.receive_new_goal();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    let handle = match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => {
                            result.map_err(|error| eyre!("receive_new_goal: {error:?}"))?
                        }
                        futures::future::Either::Right(_) => {
                            return Ok::<_, eyre::Report>(None);
                        }
                    };
                    let data = server.get_new_goal(handle.clone());
                    let accepted = server
                        .accept_goal(handle)
                        .await
                        .map_err(|error| eyre!("accept_goal: {error:?}"))?;
                    let executing = server
                        .start_executing_goal(accepted)
                        .await
                        .map_err(|error| eyre!("start_executing_goal: {error:?}"))?;
                    Ok(data
                        .and_then(|message| message.0)
                        .map(|data| (PythonServerGoal::Dds(executing, Instant::now()), data)))
                }),
                ActionServerBackend::Zenoh(server) => futures::executor::block_on(async {
                    let recv = server.send_goal.recv();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    let request = match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => result?,
                        futures::future::Either::Right(_) => {
                            return Ok::<_, eyre::Report>(None);
                        }
                    };
                    let decoded: ros2_client::action::SendGoalRequest<BridgeMessage> =
                        deserialize_cdr(&request.payload)?;
                    let accepted =
                        self.executing.len() < MAX_CONCURRENT_GOALS && decoded.goal.0.is_some();
                    let stamp = goal_accept_stamp();
                    let response =
                        serialize_cdr(&ros2_client::action::SendGoalResponse { accepted, stamp })?;
                    server.send_goal.reply(request.id, &response).await?;
                    Ok(decoded.goal.0.filter(|_| accepted).map(|data| {
                        let goal = ZenohServerGoal {
                            id: decoded.goal_id,
                            stamp,
                            status: ros2_client::action::GoalStatusEnum::Executing,
                        };
                        (PythonServerGoal::Zenoh(goal, Instant::now()), data)
                    }))
                }),
            }
        })?;
        let Some((executing, arr)) = taken else {
            return Ok(None);
        };
        let goal_id = match &executing {
            PythonServerGoal::Dds(handle, _) => handle.goal_id().uuid.to_string(),
            PythonServerGoal::Zenoh(goal, _) => goal.id.uuid.to_string(),
        };
        while self.executing.len() >= MAX_CONCURRENT_GOALS {
            let Some(oldest) = self
                .executing
                .iter()
                .min_by_key(|(_, goal)| goal.created())
                .map(|(k, _)| k.clone())
            else {
                break;
            };
            self.executing.remove(&oldest);
            ZenohCancelState::lock(&self.zenoh_cancel)
                .canceling
                .remove(&oldest);
        }
        self.executing.insert(goal_id.clone(), executing)?;
        publish_python_zenoh_status(py, &self.server, &self.executing, &self.zenoh_cancel)?;
        Ok(Some((goal_id, arr.to_pyarrow(py)?.unbind())))
    }

    pub fn send_feedback(&self, goal_id: &str, feedback: Bound<'_, PyAny>) -> eyre::Result<()> {
        let py = feedback.py();
        let goal = self
            .executing
            .get(goal_id)
            .with_context(|| format!("unknown/finished goal {goal_id}"))?;
        let array_data = pyarrow_to_array_data(&feedback)?;
        let feedback_type_info = self.feedback_type_info.clone();
        py.detach(|| {
            let _guard = TypeInfoGuard::serialize(feedback_type_info);
            match (&self.server, goal) {
                (ActionServerBackend::Dds(server), PythonServerGoal::Dds(handle, _)) => {
                    futures::executor::block_on(
                        server.publish_feedback(handle.clone(), BridgeMessage(Some(array_data))),
                    )
                    .map_err(|error| eyre!("publish_feedback: {error:?}"))
                }
                (ActionServerBackend::Zenoh(server), PythonServerGoal::Zenoh(goal, _)) => {
                    let payload = serialize_cdr(&ros2_client::action::FeedbackMessage {
                        goal_id: goal.id,
                        feedback: BridgeMessage(Some(array_data)),
                    })?;
                    futures::executor::block_on(server.feedback.publish(&payload))?;
                    Ok(())
                }
                _ => eyre::bail!("action goal belongs to a different transport"),
            }
        })?;
        Ok(())
    }

    /// Send the terminal result and retire the goal. `status`:
    /// succeeded/aborted/canceled/None(=succeeded)/other(=aborted).
    #[pyo3(signature = (goal_id, result, status=None, timeout_s=None))]
    pub fn send_result(
        &mut self,
        goal_id: &str,
        result: Bound<'_, PyAny>,
        status: Option<&str>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<()> {
        let py = result.py();
        let goal = self
            .executing
            .get(goal_id)
            .with_context(|| format!("unknown/finished goal {goal_id}"))?;
        let end = map_status(status);
        let array_data = pyarrow_to_array_data(&result)?;
        let timeout = timeout_or(timeout_s, ACTION_RESULT_TIMEOUT_S);
        let result_type_info = self.result_type_info.clone();
        py.detach(|| {
            let _guard = TypeInfoGuard::serialize(result_type_info);
            match (&self.server, goal) {
                (ActionServerBackend::Dds(server), PythonServerGoal::Dds(handle, _)) => {
                    futures::executor::block_on(async {
                        let send = server.send_result_response(
                            handle.clone(),
                            end,
                            BridgeMessage(Some(array_data)),
                        );
                        futures::pin_mut!(send);
                        let delay = futures_timer::Delay::new(timeout);
                        match futures::future::select(send, delay).await {
                            futures::future::Either::Left((result, _)) => {
                                result.map_err(|error| eyre!("send_result_response: {error:?}"))
                            }
                            futures::future::Either::Right(_) => {
                                eyre::bail!("send_result timed out after {timeout:?}")
                            }
                        }
                    })
                }
                (ActionServerBackend::Zenoh(server), PythonServerGoal::Zenoh(goal, _)) => {
                    let status = end_status_to_status(end);
                    let response = serialize_cdr(&ros2_client::action::GetResultResponse {
                        status,
                        result: BridgeMessage(Some(array_data)),
                    })?;
                    let request_id = self
                        .pending_result_requests
                        .remove(goal_id)
                        .map(|(id, _)| id)
                        .or_else(|| {
                            let receiver = self.zenoh_result_requests.as_ref()?;
                            let deadline = Instant::now() + timeout;
                            let mut malformed = 0u64;
                            loop {
                                let remaining = deadline.checked_duration_since(Instant::now())?;
                                let request = receiver.recv_timeout(remaining).ok()?;
                                // A malformed, peer-controlled payload must not abort a
                                // legitimate pending result: skip it and keep draining,
                                // exactly like the valid-but-non-matching branch below.
                                // Log only the first drop per call so a malformed flood
                                // can't spam stderr.
                                let decoded: ros2_client::action::GetResultRequest =
                                    match deserialize_cdr(&request.payload) {
                                        Ok(decoded) => decoded,
                                        Err(error) => {
                                            malformed += 1;
                                            if malformed == 1 {
                                                eprintln!(
                                                    "dropping malformed get-result request(s): {error:?}"
                                                );
                                            }
                                            continue;
                                        }
                                    };
                                let key = decoded.goal_id.uuid.to_string();
                                if decoded.goal_id == goal.id {
                                    return Some(request.id);
                                }
                                // The key is a peer-controlled goal UUID; a flood of
                                // non-matching get-result queries must not grow this
                                // stash without bound. Cap it and evict on overflow.
                                if self.pending_result_requests.len() >= MAX_PENDING_REQUESTS
                                    && !self.pending_result_requests.contains_key(&key)
                                {
                                    // Evict the OLDEST stash entry (lowest seq), not an
                                    // arbitrary HashMap entry, so a flood can't drop a
                                    // recently-stashed legitimate request.
                                    if let Some(evict) = self
                                        .pending_result_requests
                                        .iter()
                                        .min_by_key(|(_, (_, seq))| *seq)
                                        .map(|(evict_key, _)| evict_key.clone())
                                    {
                                        self.pending_result_requests.remove(&evict);
                                    }
                                }
                                let seq = self.pending_result_seq;
                                self.pending_result_seq = self.pending_result_seq.wrapping_add(1);
                                self.pending_result_requests.insert(key, (request.id, seq));
                            }
                        })
                        .context("get-result request timed out")?;
                    futures::executor::block_on(server.get_result.reply(request_id, &response))?;
                    Ok(())
                }
                _ => eyre::bail!("action goal belongs to a different transport"),
            }
        })?;
        if let Some(PythonServerGoal::Zenoh(mut goal, _)) = self.executing.remove(goal_id) {
            goal.status = end_status_to_status(end);
            let mut state = ZenohCancelState::lock(&self.zenoh_cancel);
            state.canceling.remove(goal_id);
            remember_finished_goal(&mut state.finished, goal);
        }
        publish_python_zenoh_status(py, &self.server, &self.executing, &self.zenoh_cancel)?;
        Ok(())
    }

    /// Poll up to `timeout_s` (default 1.0) for a cancel request. Returns the
    /// goal_id strings the client asked to cancel that we still track, or None.
    /// On native Zenoh, the request is answered like `rcl_action` does and only
    /// the goals it newly moves to canceling are returned: a goal that is
    /// already canceling is not returned again.
    #[pyo3(signature = (timeout_s=None))]
    pub fn take_cancel(
        &self,
        py: Python<'_>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<Vec<String>>> {
        let timeout = timeout_or(timeout_s, 1.0);
        let canceled: Option<Vec<String>> = py.detach(|| -> eyre::Result<_> {
            match &self.server {
                ActionServerBackend::Dds(server) => futures::executor::block_on(async {
                    let recv = server.receive_cancel_request();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    let cancel_handle = match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((r, _)) => {
                            r.map_err(|e| eyre!("receive_cancel_request: {e:?}"))?
                        }
                        futures::future::Either::Right(_) => return Ok(None),
                    };
                    let goals: Vec<_> = cancel_handle.goals().collect();
                    server
                        .respond_to_cancel_requests(&cancel_handle, goals.iter().copied())
                        .await
                        .map_err(|e| eyre!("respond_to_cancel_requests: {e:?}"))?;
                    let mine: Vec<String> = goals
                        .iter()
                        .map(|g| g.uuid.to_string())
                        .filter(|s| self.executing.contains_key(s))
                        .collect();
                    Ok(Some(mine))
                }),
                ActionServerBackend::Zenoh(server) => futures::executor::block_on(async {
                    let recv = server.cancel_goal.recv();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    let request = match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => result?,
                        futures::future::Either::Right(_) => return Ok(None),
                    };
                    #[derive(serde::Deserialize)]
                    struct CancelRequest {
                        goal_info: ros2_client::action::GoalInfo,
                    }
                    let decoded: CancelRequest = deserialize_cdr(&request.payload)?;
                    let (goals_canceling, return_code) = answer_zenoh_cancel(
                        &self.executing,
                        &mut ZenohCancelState::lock(&self.zenoh_cancel),
                        &decoded.goal_info,
                    );
                    let mine: Vec<String> = goals_canceling
                        .iter()
                        .map(|info| info.goal_id.uuid.to_string())
                        .collect();
                    let response = ros2_client::action::CancelGoalResponse {
                        return_code,
                        goals_canceling,
                    };
                    server
                        .cancel_goal
                        .reply(request.id, &serialize_cdr(&response)?)
                        .await?;
                    Ok(Some(mine))
                }),
            }
        })?;
        if canceled.is_some() {
            // Clients learn that goals are canceling from the status topic,
            // as with rclcpp and the YAML bridge. A no-op on DDS.
            publish_python_zenoh_status(py, &self.server, &self.executing, &self.zenoh_cancel)?;
        }
        Ok(canceled)
    }
}

/// Answers a native-Zenoh `CancelGoal` request with the shared, rcl-conformant
/// [`process_cancel_request`], recording the goals it moves to canceling in
/// `state`. Finished goals are offered too, so naming one is answered
/// `GoalTerminated`; they are never canceled again.
fn answer_zenoh_cancel(
    executing: &GoalSlots<String, PythonServerGoal>,
    state: &mut ZenohCancelState,
    requested: &ros2_client::action::GoalInfo,
) -> (
    Vec<ros2_client::action::GoalInfo>,
    ros2_client::action_msgs::CancelGoalResponseEnum,
) {
    use ros2_client::action::GoalStatusEnum;
    let ZenohCancelState {
        canceling,
        finished,
    } = state;
    let mut active: Vec<(&String, ZenohServerGoal)> = executing
        .iter()
        .filter_map(|(key, goal)| match goal {
            PythonServerGoal::Zenoh(goal, _) => {
                let mut goal = *goal;
                if canceling.contains(key) {
                    goal.status = GoalStatusEnum::Canceling;
                }
                Some((key, goal))
            }
            PythonServerGoal::Dds(..) => None,
        })
        .collect();
    let answer = process_cancel_request(
        active
            .iter_mut()
            .map(|(_, goal)| goal)
            .chain(finished.iter_mut()),
        requested,
    );
    for (key, goal) in &active {
        if goal.status == GoalStatusEnum::Canceling {
            canceling.insert((*key).clone());
        }
    }
    answer
}

/// Keep `goal` among the last [`MAX_CONCURRENT_GOALS`] finished goals.
fn remember_finished_goal(finished: &mut VecDeque<ZenohServerGoal>, goal: ZenohServerGoal) {
    if finished.len() >= MAX_CONCURRENT_GOALS {
        finished.pop_front();
    }
    finished.push_back(goal);
}

#[cfg(test)]
mod zenoh_cancel_tests {
    use super::ros2_client::action::{CancelGoalResponse, GoalId, GoalInfo, GoalStatusEnum};
    use super::ros2_client::action_msgs::CancelGoalResponseEnum;
    use super::ros2_client::builtin_interfaces::Time;
    use super::{
        CancelableGoal, GoalSlots, MAX_CONCURRENT_GOALS, PythonServerGoal, ZenohCancelState,
        ZenohServerGoal, answer_zenoh_cancel, apply_cancel_response, process_cancel_request,
        remember_finished_goal,
    };
    use std::collections::VecDeque;

    fn goal(status: GoalStatusEnum) -> ZenohServerGoal {
        ZenohServerGoal {
            id: GoalId::new_random(),
            stamp: Time::from_nanos(10),
            status,
        }
    }

    fn by_id(goal_id: GoalId) -> GoalInfo {
        GoalInfo {
            goal_id,
            stamp: Time::ZERO,
        }
    }

    /// A goal the server finished is still known: naming it is
    /// `ERROR_GOAL_TERMINATED`, as in rcl.
    #[test]
    fn cancelling_a_finished_goal_reports_goal_terminated() {
        let mut executing = [goal(GoalStatusEnum::Executing)];
        let mut finished = VecDeque::new();
        let done = goal(GoalStatusEnum::Succeeded);
        remember_finished_goal(&mut finished, done);
        let (canceling, code) = process_cancel_request(
            executing.iter_mut().chain(finished.iter_mut()),
            &by_id(done.id),
        );
        assert!(canceling.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::GoalTerminated);
        assert_eq!(finished[0].status(), GoalStatusEnum::Succeeded);
    }

    #[test]
    fn cancel_after_completion_frees_slots_and_keeps_results() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let mut history = VecDeque::new();
        for _ in 0..MAX_CONCURRENT_GOALS {
            let mut done = goal(GoalStatusEnum::Succeeded);
            let key = done.id.uuid.to_string();
            goals.insert(key.clone(), done.id).unwrap();
            let request = by_id(done.id);
            let (goals_canceling, return_code) = process_cancel_request([&mut done], &request);
            assert_eq!(return_code, CancelGoalResponseEnum::GoalTerminated);
            apply_cancel_response(
                &mut goals,
                &mut history,
                Some(&key),
                &CancelGoalResponse {
                    return_code,
                    goals_canceling,
                },
            );
            assert_eq!(history.back(), Some(&(key, done.id)));
        }
        assert!(goals.is_empty());
        let next = GoalId::new_random();
        goals.insert(next.uuid.to_string(), next).unwrap();
        assert_eq!(history.len(), MAX_CONCURRENT_GOALS);
    }

    #[test]
    fn cancel_all_frees_slots_even_when_finished_goals_are_omitted() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let mut history = VecDeque::new();
        let mut done = goal(GoalStatusEnum::Succeeded);
        let mut running = goal(GoalStatusEnum::Executing);
        let mut foreign = goal(GoalStatusEnum::Executing);
        for id in [done.id, running.id] {
            goals.insert(id.uuid.to_string(), id).unwrap();
        }
        let (goals_canceling, return_code) = process_cancel_request(
            [&mut done, &mut running, &mut foreign],
            &by_id(GoalId::ZERO),
        );
        assert_eq!(return_code, CancelGoalResponseEnum::None);
        apply_cancel_response(
            &mut goals,
            &mut history,
            None,
            &CancelGoalResponse {
                return_code,
                goals_canceling,
            },
        );
        for _ in 0..MAX_CONCURRENT_GOALS {
            let next = GoalId::new_random();
            goals.insert(next.uuid.to_string(), next).unwrap();
        }
        assert_eq!(history.len(), 2);
        for id in [done.id, running.id] {
            assert!(history.contains(&(id.uuid.to_string(), id)));
        }

        // DDS can reply Rejected when no goals are still cancelable.
        apply_cancel_response(
            &mut goals,
            &mut history,
            None,
            &CancelGoalResponse {
                return_code: CancelGoalResponseEnum::Rejected,
                goals_canceling: vec![],
            },
        );
        assert!(goals.is_empty());
        assert_eq!(history.len(), MAX_CONCURRENT_GOALS);
        assert!(!history.contains(&(done.id.uuid.to_string(), done.id)));
        assert!(!history.contains(&(running.id.uuid.to_string(), running.id)));
    }

    #[test]
    fn rejected_cancel_keeps_the_slot_but_unknown_goal_releases_it() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let mut history = VecDeque::new();
        let id = GoalId::new_random();
        let key = id.uuid.to_string();
        goals.insert(key.clone(), id).unwrap();
        let mut response = CancelGoalResponse {
            return_code: CancelGoalResponseEnum::Rejected,
            goals_canceling: vec![],
        };
        apply_cancel_response(&mut goals, &mut history, Some(&key), &response);
        assert_eq!(goals.get(&key), Some(&id));
        response.return_code = CancelGoalResponseEnum::UnknownGoal;
        apply_cancel_response(&mut goals, &mut history, Some(&key), &response);
        assert!(goals.is_empty());
        assert!(history.is_empty());
    }

    /// A second cancel of the same goal finds it canceling: rcl answers
    /// `ERROR_GOAL_TERMINATED` and does not list it again. The
    /// canceling state survives between requests in `ZenohCancelState`.
    #[test]
    fn a_canceling_goal_is_not_canceled_again() {
        let mut executing = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let running = goal(GoalStatusEnum::Executing);
        let key = running.id.uuid.to_string();
        executing
            .insert(
                key.clone(),
                PythonServerGoal::Zenoh(running, std::time::Instant::now()),
            )
            .unwrap();
        let mut state = ZenohCancelState::default();

        let (canceling, code) = answer_zenoh_cancel(&executing, &mut state, &by_id(running.id));
        assert_eq!(canceling.len(), 1);
        assert_eq!(code, CancelGoalResponseEnum::None);
        assert!(state.canceling.contains(&key));

        let (canceling, code) = answer_zenoh_cancel(&executing, &mut state, &by_id(running.id));
        assert!(canceling.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::GoalTerminated);
    }

    #[test]
    fn only_the_last_finished_goals_are_remembered() {
        let mut finished = VecDeque::new();
        let first = goal(GoalStatusEnum::Succeeded);
        remember_finished_goal(&mut finished, first);
        for _ in 0..MAX_CONCURRENT_GOALS {
            remember_finished_goal(&mut finished, goal(GoalStatusEnum::Aborted));
        }
        assert_eq!(finished.len(), MAX_CONCURRENT_GOALS);
        assert!(finished.iter().all(|goal| goal.id != first.id));
    }
}

fn end_status_to_status(
    status: ros2_client::action::GoalEndStatus,
) -> ros2_client::action::GoalStatusEnum {
    match status {
        ros2_client::action::GoalEndStatus::Succeeded => {
            ros2_client::action::GoalStatusEnum::Succeeded
        }
        ros2_client::action::GoalEndStatus::Canceled => {
            ros2_client::action::GoalStatusEnum::Canceled
        }
        ros2_client::action::GoalEndStatus::Aborted => ros2_client::action::GoalStatusEnum::Aborted,
    }
}

fn publish_python_zenoh_status(
    py: Python<'_>,
    server: &ActionServerBackend,
    goals: &GoalSlots<String, PythonServerGoal>,
    cancel: &std::sync::Mutex<ZenohCancelState>,
) -> eyre::Result<()> {
    let ActionServerBackend::Zenoh(server) = server else {
        return Ok(());
    };
    let status = {
        let cancel = ZenohCancelState::lock(cancel);
        ros2_client::action_msgs::GoalStatusArray {
            status_list: goals
                .iter()
                .filter_map(|(key, goal)| match goal {
                    PythonServerGoal::Zenoh(goal, _) => {
                        Some(ros2_client::action_msgs::GoalStatus {
                            goal_info: goal.goal_info(),
                            status: if cancel.canceling.contains(key) {
                                ros2_client::action::GoalStatusEnum::Canceling
                            } else {
                                goal.status
                            },
                        })
                    }
                    _ => None,
                })
                .collect(),
        }
    };
    let payload = serialize_cdr(&status)?;
    // A reliable Zenoh publish can wait for the network: don't hold the GIL.
    py.detach(|| futures::executor::block_on(server.status.publish(&payload)))?;
    Ok(())
}

/// A Zenoh publish can wait (reliable QoS uses `CongestionControl::Block`), and
/// so can `create_action_client` (for the server): neither may hold the GIL,
/// or every other Python thread stops until it returns.
#[cfg(test)]
mod publish_gil_tests {
    use super::*;
    use ::dora_ros2_bridge::transport::zenoh::pubsub::RawSubscription;
    use arrow::array::{Array, ArrayRef, Int32Array, StructArray};
    use arrow::datatypes::{DataType, Field};
    use pyo3::types::PyCFunction;
    use std::sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
        mpsc::{SyncSender, sync_channel},
    };

    /// A test that holds the GIL would also stop the other test's Python
    /// thread, so they run one at a time.
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

    /// Holds up each publish on a key until a Python thread has run, for at
    /// most 5 s. Zenoh calls the subscribers of its own session inside `put`,
    /// so the publish waits here like it waits on a stalled link.
    struct HoldUp {
        release: SyncSender<()>,
        thread_ran: Arc<AtomicBool>,
        _subscription: RawSubscription<()>,
    }

    impl HoldUp {
        fn declare(node: &Ros2Node, key: &str) -> Self {
            let dora_ros2_bridge::transport::Node::Zenoh(node) = &node.node else {
                panic!("expected a Zenoh node");
            };
            // A rendezvous channel: `try_send` only succeeds while the
            // subscriber is waiting in `recv_timeout`.
            let (release, released) = sync_channel(0);
            let released = Mutex::new(released);
            let thread_ran = Arc::new(AtomicBool::new(false));
            let ran = thread_ran.clone();
            let subscription = futures::executor::block_on(RawSubscription::declare(
                node.session(),
                key,
                16,
                1 << 20,
                Arc::new(move |_: &[u8]| -> Result<(), PubSubError> {
                    let received = released
                        .lock()
                        .unwrap()
                        .recv_timeout(Duration::from_secs(5));
                    ran.store(received.is_ok(), Ordering::SeqCst);
                    Ok(())
                }),
            ))
            .unwrap();
            Self {
                release,
                thread_ran,
                _subscription: subscription,
            }
        }

        /// Starts a Python thread that tries to release the held-up publish,
        /// and runs `call` while it does. The thread can only run while
        /// nothing holds the GIL.
        fn run_with_python_thread(&self, call: impl FnOnce(Python)) -> bool {
            // Taken before attaching: waiting for it while holding the GIL
            // could deadlock with the other test.
            let _one_at_a_time = ONE_AT_A_TIME
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            Python::attach(|py| {
                let release = self.release.clone();
                let thread = start_python_thread(py, move || release.try_send(()).is_ok());
                call(py);
                py.run(c"thread.join()", Some(&thread), None).unwrap();
            });
            self.thread_ran.load(Ordering::SeqCst)
        }
    }

    /// Starts a Python thread that calls `poll` every millisecond until it
    /// returns true (at most 10 s). Returns the globals holding `thread`.
    fn start_python_thread<'py>(
        py: Python<'py>,
        poll: impl Fn() -> bool + Send + Sync + 'static,
    ) -> Bound<'py, PyDict> {
        let poll = PyCFunction::new_closure(py, None, None, move |_, _| poll()).unwrap();
        let globals = PyDict::new(py);
        globals.set_item("poll", poll).unwrap();
        py.run(
            c"import threading, time\n\
              def spin():\n    \
                  for _ in range(10000):\n        \
                      if poll():\n            \
                          return\n        \
                      time.sleep(0.001)\n\
              thread = threading.Thread(target=spin, daemon=True)\n\
              thread.start()",
            Some(&globals),
            None,
        )
        .unwrap();
        globals
    }

    /// Peers on this machine (another run of these tests) see the same keys,
    /// so each process uses its own name.
    fn name() -> String {
        format!("/gil_count_{}", std::process::id())
    }

    fn reliable() -> qos::Ros2QosPolicies {
        qos::Ros2QosPolicies::new(None, None, Some(true), None, None, None, None)
    }

    /// A Zenoh node that knows `gil_test_msgs/Count`, a message and an action.
    /// Its session finds no peers (no multicast scouting, loopback only):
    /// the tests only need the node's own session.
    fn zenoh_test_node(node_name: &str, domain_id: u16) -> (Ros2Context, Ros2Node) {
        let packages = std::env::temp_dir().join(format!(
            "dora-publish-gil-{node_name}-{}",
            std::process::id()
        ));
        let package = packages.join("gil_test_msgs");
        std::fs::create_dir_all(package.join("msg")).unwrap();
        std::fs::create_dir_all(package.join("action")).unwrap();
        std::fs::write(
            package.join("package.xml"),
            "<package><name>gil_test_msgs</name></package>",
        )
        .unwrap();
        std::fs::write(package.join("msg/Count.msg"), "int32 data\n").unwrap();
        std::fs::write(
            package.join("action/Count.action"),
            "int32 goal\n---\nint32 result\n---\nint32 feedback\n",
        )
        .unwrap();
        let config = packages.join("zenoh.json5");
        std::fs::write(
            &config,
            r#"{ scouting: { multicast: { enabled: false } }, listen: { endpoints: ["tcp/127.0.0.1:0"] } }"#,
        )
        .unwrap();
        let context = Ros2Context::new(
            Some(vec![packages.clone()]),
            Some(Ros2Transport::zenoh("humble", Some(config)).unwrap()),
            Some(domain_id),
        );
        // The message definitions and the config are read in `new`.
        std::fs::remove_dir_all(&packages).unwrap();
        let context = context.unwrap();
        let node = context
            .new_node(node_name, "/", Ros2NodeOptions::new(Some(false)), None)
            .unwrap();
        (context, node)
    }

    /// A `gil_test_msgs/Count` message built in Rust: the publish tests start
    /// after the pyarrow conversion, so they need no pyarrow.
    fn count_data(data: i32) -> ArrayData {
        StructArray::from(vec![(
            Arc::new(Field::new("data", DataType::Int32, false)),
            Arc::new(Int32Array::from(vec![data])) as ArrayRef,
        )])
        .into_data()
    }

    #[test]
    fn zenoh_publish_lets_other_python_threads_run() {
        let (_context, mut node) = zenoh_test_node("gil_publisher", 81);
        let topic = node
            .create_topic(&name(), "gil_test_msgs/Count".into(), reliable())
            .unwrap();
        let publisher = node.create_publisher(&topic, None).unwrap();
        let TopicBackend::Zenoh { key, .. } = &topic.topic else {
            panic!("expected a Zenoh topic");
        };
        let hold_up = HoldUp::declare(&node, key);

        let thread_ran = hold_up.run_with_python_thread(|py| {
            publisher.publish_array_data(py, count_data(7)).unwrap();
        });
        assert!(thread_ran);
    }

    /// `take_goal` and `send_result` publish the goal status through
    /// `publish_python_zenoh_status`.
    #[test]
    fn zenoh_action_status_publish_lets_other_python_threads_run() {
        let (_context, mut node) = zenoh_test_node("gil_action", 82);
        let server = node
            .create_action_server(&name(), "gil_test_msgs/Count".into(), reliable())
            .unwrap();
        let (keys, _) = zenoh_action_entities(
            dora_message::descriptor::RmwZenohCompatibility::Humble,
            &name(),
            "gil_test_msgs",
            "Count",
            &reliable().into(),
        )
        .unwrap();
        let hold_up = HoldUp::declare(&node, &keys.status);

        let thread_ran = hold_up.run_with_python_thread(|py| {
            publish_python_zenoh_status(
                py,
                &server.server,
                &server.executing,
                &server.zenoh_cancel,
            )
            .unwrap();
        });
        assert!(thread_ran);
    }

    /// Two Python threads publishing on one publisher at once still send in
    /// sequence-number order (rmw_zenoh counts a jump of more than one as a
    /// lost message), and the second one waits without holding the GIL.
    #[test]
    fn concurrent_zenoh_publishes_keep_sequence_order() {
        let (_context, mut node) = zenoh_test_node("gil_order", 83);
        let topic = node
            .create_topic(&name(), "gil_test_msgs/Count".into(), reliable())
            .unwrap();
        let publisher = node.create_publisher(&topic, None).unwrap();
        let TopicBackend::Zenoh { key, .. } = &topic.topic else {
            panic!("expected a Zenoh topic");
        };
        let dora_ros2_bridge::transport::Node::Zenoh(zenoh_node) = &node.node else {
            panic!("expected a Zenoh node");
        };
        // The first sample waits until a Python thread has run, then up to
        // 1 s for the second sample, so a second publish that doesn't wait
        // for the first overtakes it. `received` lists the samples' `data`
        // in the order they were delivered.
        let (first_waiting, first_is_waiting) = sync_channel(1);
        let (release, released) = sync_channel(0);
        let (second_arrived, second_has_arrived) = sync_channel(1);
        let waits = Mutex::new((released, second_has_arrived));
        let thread_ran = Arc::new(AtomicBool::new(false));
        let received = Arc::new(Mutex::new(Vec::new()));
        let (ran, delivered) = (thread_ran.clone(), received.clone());
        let samples = std::sync::atomic::AtomicUsize::new(0);
        let _subscription = futures::executor::block_on(RawSubscription::declare(
            zenoh_node.session(),
            key,
            16,
            1 << 20,
            Arc::new(move |payload: &[u8]| -> Result<(), PubSubError> {
                if samples.fetch_add(1, Ordering::SeqCst) == 0 {
                    first_waiting.send(()).unwrap();
                    let waits = waits.lock().unwrap();
                    let released = waits.0.recv_timeout(Duration::from_secs(5));
                    ran.store(released.is_ok(), Ordering::SeqCst);
                    let _ = waits.1.recv_timeout(Duration::from_secs(1));
                    delivered.lock().unwrap().push(payload[4]);
                } else {
                    delivered.lock().unwrap().push(payload[4]);
                    let _ = second_arrived.try_send(());
                }
                Ok(())
            }),
        ))
        .unwrap();

        let _one_at_a_time = ONE_AT_A_TIME
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        // The Python thread releases the first sample only once the second
        // publish has started, so it can only run if that publish doesn't
        // hold the GIL while it waits.
        let second_started = Arc::new(AtomicBool::new(false));
        let started = second_started.clone();
        let thread = Python::attach(|py| {
            start_python_thread(py, move || {
                started.load(Ordering::SeqCst) && release.try_send(()).is_ok()
            })
            .unbind()
        });
        std::thread::scope(|scope| {
            let first = scope.spawn(|| {
                Python::attach(|py| publisher.publish_array_data(py, count_data(1)).unwrap())
            });
            first_is_waiting
                .recv_timeout(Duration::from_secs(5))
                .unwrap();
            let second = scope.spawn(|| {
                Python::attach(|py| {
                    second_started.store(true, Ordering::SeqCst);
                    publisher.publish_array_data(py, count_data(2)).unwrap()
                })
            });
            first.join().unwrap();
            second.join().unwrap();
        });
        Python::attach(|py| {
            py.run(c"thread.join()", Some(thread.bind(py)), None)
                .unwrap()
        });
        assert!(thread_ran.load(Ordering::SeqCst));
        assert_eq!(*received.lock().unwrap(), [1, 2]);
    }

    /// A Zenoh `create_action_client` waits up to 20 s for the server. The
    /// server here is only created by a Python thread, so the client finds it
    /// only if that thread can run while the client waits.
    #[test]
    fn zenoh_action_client_wait_lets_other_python_threads_run() {
        let (context, mut node) = zenoh_test_node("gil_action_client", 84);
        let server_node = Mutex::new(Some(
            context
                .new_node(
                    "gil_action_server",
                    "/",
                    Ros2NodeOptions::new(Some(false)),
                    None,
                )
                .unwrap(),
        ));
        let server = Arc::new(Mutex::new(None));
        let declared = server.clone();
        // Set under the GIL right before `create_action_client`, so the
        // thread sees it only once the client's wait has released the GIL.
        let client_waiting = Arc::new(AtomicBool::new(false));
        let waiting = client_waiting.clone();
        let _one_at_a_time = ONE_AT_A_TIME
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let client = Python::attach(|py| {
            let thread = start_python_thread(py, move || {
                if !waiting.load(Ordering::SeqCst) {
                    return false;
                }
                let mut node = server_node.lock().unwrap();
                *declared.lock().unwrap() = Some(
                    node.as_mut()
                        .unwrap()
                        .create_action_server(&name(), "gil_test_msgs/Count".into(), reliable())
                        .unwrap(),
                );
                true
            });
            client_waiting.store(true, Ordering::SeqCst);
            let client =
                node.create_action_client(py, &name(), "gil_test_msgs/Count".into(), reliable());
            py.run(c"thread.join()", Some(&thread), None).unwrap();
            client
        });
        assert!(client.is_ok(), "{:#}", client.err().unwrap());
        assert!(server.lock().unwrap().is_some());
    }

    /// On Zenoh a relative topic name is under the node's namespace, as on
    /// DDS: it gets the same key and graph token name as the absolute name.
    #[test]
    fn zenoh_relative_topic_name_is_under_the_node_namespace() {
        let (context, root) = zenoh_test_node("relative_topic", 85);
        let robot = context
            .new_node(
                "relative_topic",
                "/robot1",
                Ros2NodeOptions::new(Some(false)),
                None,
            )
            .unwrap();
        let key_and_name = |node: &Ros2Node, name: &str| {
            let topic = node
                .create_topic(name, "gil_test_msgs/Count".into(), reliable())
                .unwrap();
            let TopicBackend::Zenoh { key, token, .. } = topic.topic else {
                panic!("expected a Zenoh topic");
            };
            (key, token.name)
        };

        for (node, absolute) in [(&robot, "/robot1/chatter"), (&root, "/chatter")] {
            let relative = key_and_name(node, "chatter");
            assert_eq!(relative.1, absolute);
            assert_eq!(relative, key_and_name(node, absolute));
        }
    }
}

/// Upper bound on Python-supplied timeouts (100 years). Fits in
/// `Instant::now() + d` on every platform (Linux, macOS, Windows), so callers
/// of [`timeout_or`] never overflow the monotonic clock.
const MAX_TIMEOUT: Duration = Duration::from_secs(100 * 365 * 24 * 3600);

/// Convert an optional `timeout_s` (seconds) from Python into a `Duration`,
/// falling back to `default_s` for `None` and for any non-finite, negative, or
/// overflowing value, and clamping to [`MAX_TIMEOUT`]. Guards against
/// `Duration::from_secs_f64` panicking on a NaN/inf/negative argument and
/// `Instant::now() + timeout` overflowing on huge finite floats.
fn timeout_or(timeout_s: Option<f64>, default_s: f64) -> Duration {
    let secs = timeout_s.unwrap_or(default_s);
    Duration::try_from_secs_f64(secs)
        .unwrap_or_else(|_| Duration::from_secs_f64(default_s))
        .min(MAX_TIMEOUT)
}

#[cfg(test)]
mod timeout_tests {
    use super::*;

    #[test]
    fn timeout_or_clamps_huge_finite_timeouts_without_instant_overflow() {
        let now = Instant::now();
        for huge in [1e18, 1e19] {
            let timeout = timeout_or(Some(huge), ACTION_RESULT_TIMEOUT_S);
            assert_eq!(timeout, MAX_TIMEOUT);
            assert!(now + timeout >= now);
        }
    }
}

fn status_enum_to_str(status: ros2_client::action::GoalStatusEnum) -> String {
    use ros2_client::action::GoalStatusEnum as S;
    match status {
        S::Succeeded => "succeeded",
        S::Aborted => "aborted",
        S::Canceled => "canceled",
        S::Accepted => "accepted",
        S::Executing => "executing",
        S::Canceling => "canceling",
        S::Unknown => "unknown",
    }
    .to_string()
}

fn map_status(status: Option<&str>) -> ros2_client::action::GoalEndStatus {
    use ros2_client::action::GoalEndStatus as E;
    match status {
        None | Some("succeeded") => E::Succeeded,
        Some("aborted") => E::Aborted,
        Some("canceled") => E::Canceled,
        Some(_) => E::Aborted,
    }
}
// ---- END SPIKE ----

#[pyclass]
#[non_exhaustive]
pub struct Ros2ServiceClient {
    client: ServiceClientBackend,
    request_type_info: TypeInfo<'static>,
    response_type_info: TypeInfo<'static>,
}

enum ServiceClientBackend {
    Dds(Box<Watched<ros2_client::Client<BridgeMessage, BridgeMessage>>>),
    Zenoh(NodeServiceClient),
}

#[pymethods]
impl Ros2ServiceClient {
    /// Send a request and block until the response arrives.
    ///
    /// The request must match the service's `_Request` structure as an Arrow
    /// struct (e.g. `pa.array([{"a": 2, "b": 3}])`). Returns the `_Response`
    /// as a pyarrow array. Raises on timeout (default 30s).
    ///
    /// :type request: pyarrow.Array
    /// :type timeout_s: float, optional
    /// :rtype: pyarrow.Array
    #[pyo3(signature = (request, timeout_s=None))]
    pub fn call(
        &self,
        request: Bound<'_, PyAny>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Py<PyAny>> {
        let py = request.py();
        let array_data = pyarrow_to_array_data(&request)?;

        // Serialize the request under the request TypeInfo (guard clears the
        // thread-local on drop).
        if let ServiceClientBackend::Zenoh(client) = &self.client {
            let request_value = make_array(array_data.clone());
            let request = serialize_raw_cdr(&TypedValue {
                value: &request_value,
                type_info: &self.request_type_info,
            })?;
            let timeout = timeout_or(timeout_s, 30.0);
            let response =
                py.detach(|| futures::executor::block_on(client.call(request, timeout)))?;
            let data =
                deserialize_raw_cdr(&response, self.response_type_info.clone(), 64 * 1024 * 1024)?;
            return Ok(data.to_pyarrow(py)?.unbind());
        }
        let ServiceClientBackend::Dds(client) = &self.client else {
            unreachable!()
        };
        let req_id = {
            let _guard = TypeInfoGuard::serialize(self.request_type_info.clone());
            client
                .send_request(BridgeMessage(Some(array_data)))
                .map_err(|e| eyre!("failed to send service request: {e:?}"))?
        };

        // Release the GIL while blocking on the network so other Python threads
        // (e.g. a service server producing this very response) can run. The
        // TypeInfoGuard lives inside the closure, which runs on the same OS
        // thread, so the deserialize thread-local stays correct.
        let timeout = timeout_or(timeout_s, 30.0);
        let response_type_info = self.response_type_info.clone();
        let response = py.detach(|| {
            let _guard = TypeInfoGuard::deserialize(response_type_info);
            futures::executor::block_on(async {
                let recv = client.async_receive_response(req_id);
                futures::pin_mut!(recv);
                let delay = futures_timer::Delay::new(timeout);
                match futures::future::select(recv, delay).await {
                    futures::future::Either::Left((result, _)) => {
                        result.map_err(|e| eyre!("failed to receive service response: {e:?}"))
                    }
                    futures::future::Either::Right(_) => {
                        eyre::bail!("service response timed out after {timeout:?}")
                    }
                }
            })
        })?;

        let data = response.0.context("service response contained no data")?;
        Ok(data.to_pyarrow(py)?.unbind())
    }
}

/// A client for another ROS2 node's parameters. Create via
/// [`Ros2Node::create_parameter_client`].
///
/// Each call blocks, with the GIL released, until the target answers or
/// `timeout_s` (default 30s) passes. Values are `bool`, `int`, `float`,
/// `str`, `bytes` or homogeneous lists of them, as for `set_parameter`.
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
#[pyclass]
#[non_exhaustive]
pub struct Ros2ParameterClient {
    client: dora_ros2_bridge::transport::parameters::ParameterClient,
}

#[pymethods]
impl Ros2ParameterClient {
    /// The target node's fully qualified name.
    ///
    /// :rtype: str
    #[getter]
    pub fn target(&self) -> String {
        self.client.target().to_owned()
    }

    /// The values of `names`, as a dict; `None` for a name the target does
    /// not have.
    ///
    /// :type names: list[str]
    /// :type timeout_s: float, optional
    /// :rtype: dict
    #[pyo3(signature = (names, timeout_s=None))]
    pub fn get(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Py<PyDict>> {
        let timeout = timeout_or(timeout_s, 30.0);
        let values = py.detach(|| futures::executor::block_on(self.client.get(&names, timeout)))?;
        let dict = PyDict::new(py);
        for (name, value) in names.iter().zip(values) {
            let value = match value {
                Some(value) => parameter_value_to_py(py, &value)?,
                None => py.None(),
            };
            dict.set_item(name, value)?;
        }
        Ok(dict.unbind())
    }

    /// The type of each of `names` (`"bool"`, `"integer"`, `"double"`,
    /// `"string"`, `"byte_array"`, `"bool_array"`, `"integer_array"`,
    /// `"double_array"`, `"string_array"`, or `"not_set"` for a name the
    /// target does not have).
    ///
    /// :type names: list[str]
    /// :type timeout_s: float, optional
    /// :rtype: dict[str, str]
    #[pyo3(signature = (names, timeout_s=None))]
    pub fn get_types(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<HashMap<String, String>> {
        let timeout = timeout_or(timeout_s, 30.0);
        let types =
            py.detach(|| futures::executor::block_on(self.client.get_types(&names, timeout)))?;
        Ok(names
            .into_iter()
            .zip(types)
            .map(|(name, ty)| (name, parameter_type_name(ty).to_owned()))
            .collect())
    }

    /// Set each of `values` on its own. Returns one `(successful, reason)`
    /// per value, in order.
    ///
    /// :type values: dict
    /// :type timeout_s: float, optional
    /// :rtype: list[tuple[bool, str]]
    #[pyo3(signature = (values, timeout_s=None))]
    pub fn set(
        &self,
        values: Bound<'_, PyDict>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Vec<(bool, String)>> {
        let py = values.py();
        let values = parameter_values(&values)?;
        let timeout = timeout_or(timeout_s, 30.0);
        let results =
            py.detach(|| futures::executor::block_on(self.client.set(values, timeout)))?;
        Ok(results.into_iter().map(set_outcome).collect())
    }

    /// Set all of `values` or none of them. Returns `(successful, reason)`.
    ///
    /// :type values: dict
    /// :type timeout_s: float, optional
    /// :rtype: tuple[bool, str]
    #[pyo3(signature = (values, timeout_s=None))]
    pub fn set_atomically(
        &self,
        values: Bound<'_, PyDict>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<(bool, String)> {
        let py = values.py();
        let values = parameter_values(&values)?;
        let timeout = timeout_or(timeout_s, 30.0);
        let result =
            py.detach(|| futures::executor::block_on(self.client.set_atomically(values, timeout)))?;
        Ok(set_outcome(result))
    }

    /// The target's parameter names under `prefixes` (all if empty), to
    /// `depth` levels (0: no limit).
    ///
    /// :type prefixes: list[str], optional
    /// :type depth: int, optional
    /// :type timeout_s: float, optional
    /// :rtype: list[str]
    #[pyo3(signature = (prefixes=None, depth=0, timeout_s=None))]
    pub fn list(
        &self,
        py: Python<'_>,
        prefixes: Option<Vec<String>>,
        depth: u64,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Vec<String>> {
        let timeout = timeout_or(timeout_s, 30.0);
        let prefixes = prefixes.unwrap_or_default();
        let listed =
            py.detach(|| futures::executor::block_on(self.client.list(prefixes, depth, timeout)))?;
        Ok(listed.names)
    }

    /// The descriptor of each of `names`: a dict with `type`, `description`,
    /// `additional_constraints`, `read_only`, `dynamic_typing`,
    /// `integer_range` and `floating_point_range` (lists of
    /// `(from, to, step)`), or `None` for a name the target does not have.
    ///
    /// :type names: list[str]
    /// :type timeout_s: float, optional
    /// :rtype: dict[str, dict]
    #[pyo3(signature = (names, timeout_s=None))]
    pub fn describe(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Py<PyDict>> {
        let timeout = timeout_or(timeout_s, 30.0);
        let descriptors =
            py.detach(|| futures::executor::block_on(self.client.describe(&names, timeout)))?;
        let dict = PyDict::new(py);
        for (name, descriptor) in names.iter().zip(descriptors) {
            let Some(descriptor) = descriptor else {
                dict.set_item(name, py.None())?;
                continue;
            };
            let entry = PyDict::new(py);
            entry.set_item("type", parameter_type_name(descriptor.r#type))?;
            entry.set_item("description", descriptor.description)?;
            entry.set_item("additional_constraints", descriptor.additional_constraints)?;
            entry.set_item("read_only", descriptor.read_only)?;
            entry.set_item("dynamic_typing", descriptor.dynamic_typing)?;
            let integer_range: Vec<_> = descriptor
                .integer_range
                .iter()
                .map(|range| (range.from_value, range.to_value, range.step))
                .collect();
            entry.set_item("integer_range", integer_range)?;
            let floating_point_range: Vec<_> = descriptor
                .floating_point_range
                .iter()
                .map(|range| (range.from_value, range.to_value, range.step))
                .collect();
            entry.set_item("floating_point_range", floating_point_range)?;
            dict.set_item(name, entry)?;
        }
        Ok(dict.unbind())
    }

    /// The next change to the target's parameters, or `None` if none has
    /// arrived: a dict with `new` and `changed` (dicts of values) and
    /// `deleted` (a list of names). Changes are kept as they arrive, up to
    /// 1024. A change made right after the client was created can be missed;
    /// read current values with `get`.
    ///
    /// :rtype: dict | None
    pub fn take_event(&self, py: Python<'_>) -> eyre::Result<Option<Py<PyDict>>> {
        match self.client.try_next_change()? {
            Some(change) => Ok(Some(parameter_change_to_py(py, change)?)),
            None => Ok(None),
        }
    }

    /// Wait for the next change to the target's parameters, like
    /// `take_event`, for up to `timeout_s` (no limit if `None`). Returns
    /// `None` if none came in time. Releases the GIL while it waits.
    ///
    /// :type timeout_s: float, optional
    /// :rtype: dict | None
    #[pyo3(signature = (timeout_s=None))]
    pub fn next_event(
        &self,
        py: Python<'_>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<Py<PyDict>>> {
        let timeout = timeout_s.map(|secs| timeout_or(Some(secs), 0.0));
        let change = py.detach(|| {
            futures::executor::block_on(async {
                let next = self.client.next_change();
                futures::pin_mut!(next);
                match timeout {
                    None => next.await.map(Some),
                    Some(timeout) => {
                        match futures::future::select(next, futures_timer::Delay::new(timeout))
                            .await
                        {
                            futures::future::Either::Left((change, _)) => change.map(Some),
                            futures::future::Either::Right(_) => Ok(None),
                        }
                    }
                }
            })
        })?;
        change
            .map(|change| parameter_change_to_py(py, change))
            .transpose()
    }
}

/// A parameter change as the dict `take_event` and `next_event` return.
fn parameter_change_to_py(
    py: Python<'_>,
    change: dora_ros2_bridge::transport::parameters::ParameterChange,
) -> eyre::Result<Py<PyDict>> {
    let values = |values: Vec<(String, ros2_client::ParameterValue)>| -> eyre::Result<_> {
        let dict = PyDict::new(py);
        for (name, value) in values {
            dict.set_item(name, parameter_value_to_py(py, &value)?)?;
        }
        Ok(dict)
    };
    let event = PyDict::new(py);
    event.set_item("new", values(change.new)?)?;
    event.set_item("changed", values(change.changed)?)?;
    event.set_item("deleted", change.deleted)?;
    Ok(event.unbind())
}

/// The `rcl_interfaces/msg/ParameterType` constant as a Python-side name.
fn parameter_type_name(ty: u8) -> &'static str {
    match ty {
        0 => "not_set",
        1 => "bool",
        2 => "integer",
        3 => "double",
        4 => "string",
        5 => "byte_array",
        6 => "bool_array",
        7 => "integer_array",
        8 => "double_array",
        9 => "string_array",
        _ => "unknown",
    }
}

/// `values` as parameter values, in the dict's order.
fn parameter_values(
    values: &Bound<'_, PyDict>,
) -> eyre::Result<Vec<(String, ros2_client::ParameterValue)>> {
    values
        .iter()
        .map(|(name, value)| {
            let name: String = name
                .extract()
                .map_err(|e| eyre!("parameter names must be str: {e}"))?;
            let value = py_to_parameter_value(&value)
                .wrap_err_with(|| format!("invalid value for parameter `{name}`"))?;
            Ok((name, value))
        })
        .collect()
}

fn set_outcome(result: Result<(), String>) -> (bool, String) {
    match result {
        Ok(()) => (true, String::new()),
        Err(reason) => (false, reason),
    }
}

/// ROS2 service server. Create via [`Ros2Node::create_service_server`].
///
/// warnings:
/// - dora Ros2 bridge functionality is considered **unstable**. It may be changed
///   at any point without it being considered a breaking change.
#[pyclass]
#[non_exhaustive]
pub struct Ros2ServiceServer {
    server: ServiceServerBackend,
    request_type_info: TypeInfo<'static>,
    response_type_info: TypeInfo<'static>,
    // Maps the integer id handed to Python back to the ROS2 request id (plus the
    // time it was taken), so `send_response` can reply to the correct (possibly
    // out-of-order) request. The insertion time bounds the map: stale entries
    // from requests that never got a response are evicted in `take_request`.
    pending: HashMap<u64, (PendingServiceRequest, Instant)>,
    next_id: u64,
}

enum ServiceServerBackend {
    Dds(Box<Watched<ros2_client::Server<BridgeMessage, BridgeMessage>>>),
    Zenoh(NodeServiceServer),
}

enum PendingServiceRequest {
    Dds(ros2_client::service::RmwRequestId),
    Zenoh(dora_ros2_bridge::transport::RequestId),
}

#[pymethods]
impl Ros2ServiceServer {
    /// Wait up to `timeout_s` (default 1s) for the next request.
    ///
    /// Returns `(request_id, request_array)`, or `None` if no request arrived
    /// within the timeout. Pass `request_id` back to `send_response`.
    ///
    /// :type timeout_s: float, optional
    /// :rtype: tuple[int, pyarrow.Array] | None
    #[pyo3(signature = (timeout_s=None))]
    pub fn take_request(
        &mut self,
        py: Python<'_>,
        timeout_s: Option<f64>,
    ) -> eyre::Result<Option<(u64, Py<PyAny>)>> {
        let timeout = timeout_or(timeout_s, 1.0);

        // Deserialize the request under the request TypeInfo (guard clears the
        // thread-local on drop). Mirrors the daemon's `run_service_server`.
        // Release the GIL while waiting so other Python threads can run.
        let request_type_info = self.request_type_info.clone();
        let received: Option<(PendingServiceRequest, ArrayData)> = match &self.server {
            ServiceServerBackend::Dds(server) => py.detach(|| {
                let _guard = TypeInfoGuard::deserialize(request_type_info);
                futures::executor::block_on(async {
                    let recv = server.async_receive_request();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => result
                            .map(|(id, message)| {
                                message.0.map(|data| (PendingServiceRequest::Dds(id), data))
                            })
                            .map_err(|e| eyre!("failed to receive service request: {e:?}")),
                        futures::future::Either::Right(_) => Ok(None),
                    }
                })
            })?,
            ServiceServerBackend::Zenoh(server) => py.detach(|| {
                futures::executor::block_on(async {
                    let recv = server.recv();
                    futures::pin_mut!(recv);
                    let delay = futures_timer::Delay::new(timeout);
                    match futures::future::select(recv, delay).await {
                        futures::future::Either::Left((result, _)) => {
                            let request = result?;
                            let data = deserialize_raw_cdr(
                                &request.payload,
                                request_type_info,
                                64 * 1024 * 1024,
                            )?;
                            Ok::<_, eyre::Report>(Some((
                                PendingServiceRequest::Zenoh(request.id),
                                data,
                            )))
                        }
                        futures::future::Either::Right(_) => Ok(None),
                    }
                })
            })?,
        };

        let Some((request_id, data)) = received else {
            return Ok(None);
        };

        // Bound `pending`: drop entries whose response was never sent (timed
        // out), then enforce a hard cap by evicting the oldest. Without this a
        // handler that skips `send_response` would leak entries forever.
        let now = Instant::now();
        self.pending
            .retain(|_, (_, taken)| now.duration_since(*taken) < SERVICE_RESPONSE_TIMEOUT);
        while self.pending.len() >= MAX_PENDING_REQUESTS {
            if let Some(oldest) = self
                .pending
                .iter()
                .min_by_key(|(_, (_, taken))| *taken)
                .map(|(id, _)| *id)
            {
                self.pending.remove(&oldest);
            } else {
                break;
            }
        }

        let id = self.next_id;
        self.next_id = self.next_id.wrapping_add(1);
        self.pending.insert(id, (request_id, now));
        Ok(Some((id, data.to_pyarrow(py)?.unbind())))
    }

    /// Send the response for a request previously returned by `take_request`.
    ///
    /// :type request_id: int
    /// :type response: pyarrow.Array
    /// :rtype: None
    pub fn send_response(
        &mut self,
        request_id: u64,
        response: Bound<'_, PyAny>,
    ) -> eyre::Result<()> {
        let py = response.py();
        let (transport_id, _taken) = self.pending.remove(&request_id).with_context(|| {
            format!("unknown request_id {request_id} (already answered or never taken)")
        })?;
        let array_data = pyarrow_to_array_data(&response)?;

        // Release the GIL while sending; bound the send with a timeout so a
        // congested transport can't freeze the Python thread indefinitely.
        let response_type_info = self.response_type_info.clone();
        match (&self.server, transport_id) {
            (ServiceServerBackend::Dds(server), PendingServiceRequest::Dds(rmw_id)) => {
                py.detach(|| {
                    let _guard = TypeInfoGuard::serialize(response_type_info);
                    futures::executor::block_on(async {
                        let send =
                            server.async_send_response(rmw_id, BridgeMessage(Some(array_data)));
                        futures::pin_mut!(send);
                        let delay = futures_timer::Delay::new(SERVICE_RESPONSE_TIMEOUT);
                        match futures::future::select(send, delay).await {
                            futures::future::Either::Left((result, _)) => {
                                result.map_err(|e| eyre!("failed to send service response: {e:?}"))
                            }
                            futures::future::Either::Right(_) => {
                                eyre::bail!("service response send timed out")
                            }
                        }
                    })
                })?
            }
            (ServiceServerBackend::Zenoh(server), PendingServiceRequest::Zenoh(id)) => {
                let response_value = make_array(array_data);
                let payload = serialize_raw_cdr(&TypedValue {
                    value: &response_value,
                    type_info: &response_type_info,
                })?;
                py.detach(|| futures::executor::block_on(server.reply(id, &payload)))?;
            }
            _ => eyre::bail!("service request belongs to a different ROS2 transport"),
        }
        Ok(())
    }
}

/// Convert a pyarrow value (dict, StructScalar, or Array) into Arrow `ArrayData`.
/// Shared by [`Ros2Publisher::publish`] and [`Ros2ServiceClient::call`].
fn pyarrow_to_array_data(data: &Bound<'_, PyAny>) -> eyre::Result<ArrayData> {
    let pyarrow = PyModule::import(data.py(), "pyarrow")?;

    let data = if data.is_instance_of::<PyDict>() {
        // convert to arrow struct scalar
        pyarrow.getattr("scalar")?.call1((data,))?
    } else {
        data.clone()
    };

    let data = if data.is_instance(&pyarrow.getattr("StructScalar")?)? {
        // convert to arrow array
        let list = PyList::new(data.py(), [data]).context("Failed to create Py::List")?;
        pyarrow.getattr("array")?.call1((list,))?
    } else {
        data
    };

    Ok(ArrayData::from_pyarrow_bound(&data)?)
}

pub fn create_dora_ros2_bridge_module(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Ros2Transport>()?;
    m.add_class::<Ros2Context>()?;
    m.add_class::<Ros2Node>()?;
    m.add_class::<Ros2NodeOptions>()?;
    m.add_class::<Ros2Topic>()?;
    m.add_class::<Ros2Publisher>()?;
    m.add_class::<Ros2Subscription>()?;
    m.add_class::<Ros2ServiceClient>()?;
    m.add_class::<Ros2ParameterClient>()?;
    m.add_class::<Ros2ServiceServer>()?;
    m.add_class::<Ros2ActionClient>()?;
    m.add_class::<Ros2ActionServer>()?;
    m.add_class::<qos::Ros2QosPolicies>()?;
    m.add_class::<qos::Ros2Durability>()?;
    m.add_class::<qos::Ros2Liveliness>()?;

    Ok(())
}

#[pyo3::pymodule]
fn dora_ros2_bridge_python(m: &Bound<'_, PyModule>) -> PyResult<()> {
    create_dora_ros2_bridge_module(m)
}

#[cfg(test)]
mod transport_tests {
    use super::{Ros2NodeOptions, Ros2Transport};

    #[test]
    fn transport_defaults_and_profiles_are_explicit() {
        assert_eq!(Ros2Transport::dds().kind(), "dds");
        assert_eq!(
            Ros2Transport::zenoh("humble", None).unwrap().kind(),
            "zenoh"
        );
        assert!(Ros2Transport::zenoh("automatic", None).is_err());
    }

    #[test]
    fn node_options_do_not_own_transport_configuration() {
        let options = Ros2NodeOptions::new(Some(true));
        assert!(options.rosout);
        assert_eq!(
            std::mem::size_of::<Ros2NodeOptions>(),
            std::mem::size_of::<bool>()
        );
    }
}

#[cfg(test)]
mod zenoh_node_feature_tests {
    use std::time::Duration;

    use dora_ros2_bridge::transport::zenoh::keyexpr::{EntityKind, LivelinessKey};
    use futures::FutureExt;

    use super::{Ros2Context, Ros2NodeOptions, Ros2Transport};

    /// Waits until the context's graph holds an entity of its own session
    /// matching `predicate`. Another test process on this host can use the
    /// same domain and node names, so other sessions' entities don't count.
    fn wait_for_entity(
        context: &Ros2Context,
        predicate: impl Fn(&LivelinessKey) -> bool,
    ) -> LivelinessKey {
        let dora_ros2_bridge::transport::Context::Zenoh(zenoh) = &context.context else {
            panic!("expected a Zenoh context");
        };
        let zid = zenoh.zid();
        let found = async {
            loop {
                let snapshot = zenoh.graph.snapshot();
                if let Some(entity) = snapshot
                    .entities
                    .iter()
                    .find(|e| e.token.zid == zid && predicate(&e.token))
                {
                    return entity.token.clone();
                }
                zenoh
                    .graph
                    .wait_for_change(snapshot.generation)
                    .await
                    .expect("graph closed while waiting");
            }
        };
        futures::executor::block_on(async {
            futures::select! {
                token = found.fuse() => token,
                () = futures_timer::Delay::new(Duration::from_secs(10)).fuse() => {
                    panic!("timed out waiting for the graph entity")
                }
            }
        })
    }

    /// `rosout=True` gives a Zenoh node a `/rosout` publisher, as ros2-client
    /// does on DDS, instead of failing.
    #[test]
    fn a_zenoh_node_with_rosout_declares_a_rosout_publisher() {
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(71),
        )
        .unwrap();
        let node = context
            .new_node("rosout_test", "/", Ros2NodeOptions::new(Some(true)), None)
            .unwrap();
        // The node keeps the publisher, so it stays in the graph.
        assert!(node._rosout.is_some());

        let token = wait_for_entity(&context, |token| {
            token.kind == EntityKind::Publisher
                && token
                    .topic
                    .as_ref()
                    .is_some_and(|topic| topic.name == "/rosout")
        });
        assert_eq!(token.node_name, "rosout_test");
        let topic = token.topic.unwrap();
        assert_eq!(topic.type_name, "rcl_interfaces::msg::dds_::Log_");
        // rcl's `rosout` QoS: reliable, transient local, keep last 1000.
        assert_eq!(topic.qos, ":1:,1000:,:,:,,");

        let quiet = context
            .new_node("quiet_test", "/", Ros2NodeOptions::new(Some(false)), None)
            .unwrap();
        assert!(quiet._rosout.is_none());
    }

    /// `parameters=` works on a Zenoh node, as on DDS: the declared values
    /// are read back and set through the Python API, and a set that changes a
    /// declared type is rejected.
    #[test]
    fn a_zenoh_node_serves_its_declared_parameters() {
        use pyo3::IntoPyObject;
        use pyo3::types::{PyDict, PyDictMethods};
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(74),
        )
        .unwrap();
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.5).unwrap();
            let node = context
                .new_node(
                    "param_test",
                    "/",
                    Ros2NodeOptions::new(Some(false)),
                    Some(parameters),
                )
                .unwrap();

            assert!(node.has_parameter("speed"));
            let speed: f64 = node
                .get_parameter(py, "speed")
                .unwrap()
                .extract(py)
                .unwrap();
            assert_eq!(speed, 1.5);
            node.set_parameter("speed", 2.5_f64.into_pyobject(py).unwrap().into_any())
                .unwrap();
            let speed: f64 = node
                .get_parameter(py, "speed")
                .unwrap()
                .extract(py)
                .unwrap();
            assert_eq!(speed, 2.5);
            assert!(
                node.set_parameter("speed", "fast".into_pyobject(py).unwrap().into_any())
                    .is_err()
            );
            let mut names = node.list_parameters();
            names.sort();
            assert_eq!(names, ["speed", "use_sim_time"]);
        });
    }

    /// Only a Zenoh node that declares parameters gets the parameter services
    /// and `/parameter_events`. A node without them stays as it was before
    /// Zenoh parameters existed.
    #[test]
    fn only_a_zenoh_node_with_parameters_serves_them() {
        use pyo3::IntoPyObject;
        use pyo3::types::{PyDict, PyDictMethods};
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(77),
        )
        .unwrap();
        let dora_ros2_bridge::transport::Context::Zenoh(zenoh) = &context.context else {
            panic!("expected a Zenoh context");
        };
        // Local tokens update the graph synchronously, so the snapshot
        // already holds everything `new_node` declared. Only this session's
        // entities count: another test process on this host can use the same
        // domain and node names.
        let zid = zenoh.zid();
        let entities = |node_name: &str| -> Vec<(EntityKind, String)> {
            let mut entities: Vec<_> = zenoh
                .graph
                .snapshot()
                .entities
                .iter()
                .filter(|e| {
                    e.token.zid == zid
                        && e.token.node_name == node_name
                        && e.token.kind != EntityKind::Node
                })
                .map(|e| (e.token.kind, e.token.topic.as_ref().unwrap().name.clone()))
                .collect();
            entities.sort_by(|a, b| a.1.cmp(&b.1));
            entities
        };
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.5).unwrap();
            let _with = context
                .new_node(
                    "with_parameters",
                    "/",
                    Ros2NodeOptions::new(Some(false)),
                    Some(parameters),
                )
                .unwrap();
            let service = |name: &str| (EntityKind::Service, format!("/with_parameters/{name}"));
            assert_eq!(
                entities("with_parameters"),
                [
                    (EntityKind::Publisher, "/parameter_events".to_owned()),
                    service("describe_parameters"),
                    service("get_parameter_types"),
                    service("get_parameters"),
                    service("list_parameters"),
                    service("set_parameters"),
                    service("set_parameters_atomically"),
                ]
            );

            for (name, parameters) in [("no_parameters", None), ("empty", Some(PyDict::new(py)))] {
                let node = context
                    .new_node(name, "/", Ros2NodeOptions::new(Some(false)), parameters)
                    .unwrap();
                assert!(node.parameters.is_none());
                assert_eq!(entities(name), []);
                assert!(node.list_parameters().is_empty());
                assert!(!node.has_parameter("use_sim_time"));
                // Not even `use_sim_time`, which `parameters=` can't declare,
                // so the error mustn't send the user there for it.
                for error in [
                    node.get_parameter(py, "use_sim_time").unwrap_err(),
                    node.set_parameter(
                        "use_sim_time",
                        true.into_pyobject(py).unwrap().to_owned().into_any(),
                    )
                    .unwrap_err(),
                ] {
                    assert_eq!(
                        format!("{error:#}"),
                        "this Zenoh node has no ROS2 parameters (not even `use_sim_time`): on \
                         Zenoh, only a node created with at least one parameter in \
                         `parameters=` has them"
                    );
                }
            }
        });
    }

    /// If the `rcl_interfaces/msg/Log` type can't be resolved, `new_node`
    /// fails with an error naming `rosout=True` and declares nothing, so no
    /// half-built node shows up in the ROS graph.
    #[test]
    fn a_rosout_type_failure_declares_no_node() {
        if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
            eprintln!("skipped: AMENT_PREFIX_PATH is set, so rep2016 can resolve the type");
            return;
        }
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("rep2016", None).unwrap()),
            Some(72),
        )
        .unwrap();
        let dora_ros2_bridge::transport::Context::Zenoh(zenoh) = &context.context else {
            panic!("expected a Zenoh context");
        };
        // Local tokens update the graph synchronously: a node declared and
        // dropped inside `new_node` would bump the generation twice.
        let before = zenoh.graph.snapshot().generation;

        let Err(error) =
            context.new_node("ghost_test", "/", Ros2NodeOptions::new(Some(true)), None)
        else {
            panic!("expected `new_node` to fail without the Log type description");
        };

        assert!(format!("{error:#}").contains("rosout=True"), "{error:#}");
        assert_eq!(zenoh.graph.snapshot().generation, before);
    }

    /// Without the `rcl_interfaces` types, a node that declares parameters
    /// fails before anything is declared, and a node without parameters still
    /// starts, without a warning.
    #[test]
    fn missing_parameter_types_fail_only_a_node_with_parameters() {
        use pyo3::types::{PyDict, PyDictMethods};
        if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
            eprintln!("skipped: AMENT_PREFIX_PATH is set, so rep2016 can resolve the types");
            return;
        }
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("rep2016", None).unwrap()),
            Some(75),
        )
        .unwrap();
        let dora_ros2_bridge::transport::Context::Zenoh(zenoh) = &context.context else {
            panic!("expected a Zenoh context");
        };
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.5).unwrap();
            let before = zenoh.graph.snapshot().generation;
            let Err(error) = context.new_node(
                "with_parameters",
                "/",
                Ros2NodeOptions::new(Some(false)),
                Some(parameters),
            ) else {
                panic!("expected `new_node` to fail without the rcl_interfaces types");
            };
            assert_eq!(
                format!("{error:#}"),
                "ROS2 parameters on Zenoh need the `rcl_interfaces` types: type description \
                 for rcl_interfaces/srv/GetParameters was not found"
            );
            assert_eq!(zenoh.graph.snapshot().generation, before);

            // A node without parameters doesn't need the types, so it starts
            // as before, without a warning: an `error` filter for warnings
            // naming it doesn't fail it. (Python's filters are process-wide
            // and other tests warn in parallel, hence the narrow filter.)
            let warnings = PyDict::new(py);
            py.run(
                c"import warnings\n\
                  recorder = warnings.catch_warnings()\n\
                  recorder.__enter__()\n\
                  warnings.filterwarnings('error', message='.*without_parameters')",
                Some(&warnings),
                None,
            )
            .unwrap();
            let node = context.new_node(
                "without_parameters",
                "/",
                Ros2NodeOptions::new(Some(false)),
                None,
            );
            py.run(
                c"recorder.__exit__(None, None, None)",
                Some(&warnings),
                None,
            )
            .unwrap();
            let node = node.unwrap_or_else(|error| panic!("`new_node` failed: {error:#}"));
            assert!(node.parameters.is_none());
        });
    }

    /// `/a//b` is a valid ros2-client namespace but no valid Zenoh key, so the
    /// parameter services can't be declared under it. A node with parameters
    /// fails; a node without them still starts.
    #[test]
    fn undeclarable_parameter_services_fail_only_a_node_with_parameters() {
        use pyo3::types::{PyDict, PyDictMethods};
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(76),
        )
        .unwrap();
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.5).unwrap();
            let Err(error) = context.new_node(
                "with_parameters",
                "/a//b",
                Ros2NodeOptions::new(Some(false)),
                Some(parameters),
            ) else {
                panic!("expected `new_node` to fail for the `/a//b` namespace");
            };
            assert_eq!(
                format!("{error:#}"),
                "failed to serve the ROS2 parameter services: invalid Zenoh key for \
                 `/a//b/with_parameters/get_parameters`: invalid rmw_zenoh key expression"
            );

            // A node without parameters declares no services, so it starts
            // as before.
            let node = context
                .new_node(
                    "without_parameters",
                    "/a//b",
                    Ros2NodeOptions::new(Some(false)),
                    None,
                )
                .unwrap();
            assert!(node.parameters.is_none());
        });
    }

    /// `set_parameter` releases the GIL while it waits: here it waits ~1 s for
    /// another set, held up by a slow validator, to publish first, and a
    /// Python thread keeps running meanwhile.
    #[test]
    fn set_parameter_lets_other_python_threads_run() {
        use dora_ros2_bridge::ros2_client::{NodeName, ParameterValue};
        use dora_ros2_bridge::transport::zenoh::{
            compatibility::TypeDescriptionResolver,
            parameters::{ParameterServer, ParameterTypes},
        };
        use pyo3::IntoPyObject;
        use pyo3::types::{PyAnyMethods, PyDict, PyDictMethods};
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(78),
        )
        .unwrap();
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.0).unwrap();
            let mut node = context
                .new_node(
                    "gil_test",
                    "/",
                    Ros2NodeOptions::new(Some(false)),
                    Some(parameters),
                )
                .unwrap();
            // The same node, but with a validator that makes setting `slow`
            // take a second while it holds the event order.
            node.parameters = None;
            let dora_ros2_bridge::transport::Node::Zenoh(zenoh_node) = &node.node else {
                panic!("expected a Zenoh node");
            };
            let types = ParameterTypes::resolve(
                dora_message::descriptor::RmwZenohCompatibility::Humble,
                &TypeDescriptionResolver::from_ament_prefix_path(),
            )
            .unwrap();
            node.parameters = Some(
                futures::executor::block_on(ParameterServer::declare(
                    zenoh_node,
                    &NodeName::new("/", "gil_test").unwrap(),
                    &types,
                    vec![
                        ("speed".into(), ParameterValue::Double(1.0)),
                        ("slow".into(), ParameterValue::Double(1.0)),
                    ],
                    Some(Box::new(|name: &str, _: &ParameterValue| {
                        if name == "slow" {
                            std::thread::sleep(Duration::from_secs(1));
                        }
                        Ok(())
                    })),
                ))
                .unwrap(),
            );
            let globals = PyDict::new(py);
            py.run(
                c"import threading, time\n\
                  ticks = [0]\n\
                  stop = threading.Event()\n\
                  def tick():\n    \
                      while not stop.wait(0.01):\n        \
                          ticks[0] += 1\n\
                  thread = threading.Thread(target=tick)\n\
                  thread.start()",
                Some(&globals),
                None,
            )
            .unwrap();
            let ticks = || -> usize {
                py.eval(c"ticks[0]", Some(&globals), None)
                    .unwrap()
                    .extract()
                    .unwrap()
            };
            let server = node.parameters.as_ref().unwrap();
            let during = std::thread::scope(|scope| {
                let slow = scope.spawn(|| {
                    futures::executor::block_on(server.set("slow", ParameterValue::Double(2.0)))
                });
                // Let the slow set start first.
                py.detach(|| std::thread::sleep(Duration::from_millis(200)));
                let before = ticks();
                node.set_parameter("speed", 3.0_f64.into_pyobject(py).unwrap().into_any())
                    .unwrap();
                let during = ticks() - before;
                slow.join().unwrap().unwrap();
                during
            });
            py.run(c"stop.set()", Some(&globals), None).unwrap();
            py.detach(|| std::thread::sleep(Duration::from_millis(50)));
            py.run(c"thread.join()", Some(&globals), None).unwrap();
            // ~80 ticks when the GIL is free, ~1 when `set_parameter` holds it.
            assert!(during >= 10, "the Python thread ticked {during} times");
        });
    }
}

#[cfg(test)]
mod dds_action_status_tests {
    use super::*;
    use ::dora_ros2_bridge::rustdds::policy::{Durability, Reliability};

    /// A domain no other test in this crate uses.
    const DOMAIN_ID: u16 = 92;

    /// A DDS node that knows the action `status_test_msgs/Count`.
    fn dds_test_node(node_name: &str) -> (Ros2Context, Ros2Node) {
        let packages = std::env::temp_dir().join(format!(
            "dora-dds-status-{node_name}-{}",
            std::process::id()
        ));
        let package = packages.join("status_test_msgs");
        std::fs::create_dir_all(package.join("action")).unwrap();
        std::fs::write(
            package.join("package.xml"),
            "<package><name>status_test_msgs</name></package>",
        )
        .unwrap();
        std::fs::write(
            package.join("action/Count.action"),
            "int32 goal\n---\nint32 result\n---\nint32 feedback\n",
        )
        .unwrap();
        let context = Ros2Context::new(
            Some(vec![packages.clone()]),
            Some(Ros2Transport::dds()),
            Some(DOMAIN_ID),
        );
        std::fs::remove_dir_all(&packages).unwrap();
        let context = context.unwrap();
        let node = context
            .new_node(node_name, "/", Ros2NodeOptions::new(Some(false)), None)
            .unwrap();
        (context, node)
    }

    /// The QoS with which `observer` discovers the status writer of the
    /// action `name`.
    fn status_writer_qos(
        observer: &rustdds::DomainParticipant,
        name: &str,
    ) -> rustdds::QosPolicies {
        let topic = format!("rt{name}/_action/status");
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            let found = observer
                .discovered_writers()
                .into_iter()
                .find(|w| w.publication_topic_data.topic_name == topic);
            if let Some(writer) = found {
                return writer.publication_topic_data.qos();
            }
            assert!(Instant::now() < deadline, "{topic} was never discovered");
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    /// rcl action clients subscribe to the status topic transient-local, so a
    /// volatile status writer never matches them (#4214).
    #[test]
    fn a_dds_action_server_publishes_its_status_transient_local() {
        let name = format!("/status_server_{}", std::process::id());
        let (_context, mut node) = dds_test_node("status_server");
        let _server = node
            .create_action_server(
                &name,
                "status_test_msgs/Count".into(),
                // Reliable and, by default, volatile.
                qos::Ros2QosPolicies::new(None, None, Some(true), None, None, None, None),
            )
            .unwrap();
        let observer = rustdds::DomainParticipant::new(DOMAIN_ID).unwrap();
        let qos = status_writer_qos(&observer, &name);
        assert_eq!(qos.durability(), Some(Durability::TransientLocal));
        assert!(
            matches!(qos.reliability(), Some(Reliability::Reliable { .. })),
            "{qos:?}"
        );
    }
}

#[cfg(test)]
mod parameter_client_tests {
    use super::*;

    /// One Python node tunes another's parameters through
    /// `create_parameter_client` (#4297), on Zenoh.
    #[test]
    fn a_python_node_reads_and_sets_another_nodes_parameters() {
        use pyo3::types::{PyAnyMethods, PyDict, PyDictMethods, PyList};
        let context = Ros2Context::new(
            Some(Vec::new()),
            Some(Ros2Transport::zenoh("humble", None).unwrap()),
            Some(79),
        )
        .unwrap();
        pyo3::Python::attach(|py| {
            let parameters = PyDict::new(py);
            parameters.set_item("speed", 1.5).unwrap();
            parameters.set_item("gains", vec![1.0, 2.0]).unwrap();
            let _host = context
                .new_node(
                    "arm",
                    "/robot",
                    Ros2NodeOptions::new(Some(false)),
                    Some(parameters),
                )
                .unwrap();
            let mut tuner = context
                .new_node("tuner", "/tools", Ros2NodeOptions::new(Some(false)), None)
                .unwrap();
            let client = tuner
                .create_parameter_client(py, "/robot/arm", Some(10.0))
                .unwrap();
            assert_eq!(client.target(), "/robot/arm");

            let names = |names: &[&str]| {
                PyList::new(py, names)
                    .unwrap()
                    .extract::<Vec<String>>()
                    .unwrap()
            };
            let values = client.get(py, names(&["speed", "missing"]), None).unwrap();
            let values = values.bind(py);
            assert_eq!(
                values
                    .get_item("speed")
                    .unwrap()
                    .unwrap()
                    .extract::<f64>()
                    .unwrap(),
                1.5
            );
            assert!(values.get_item("missing").unwrap().unwrap().is_none());

            let types = client
                .get_types(py, names(&["speed", "gains"]), None)
                .unwrap();
            assert_eq!(types["speed"], "double");
            assert_eq!(types["gains"], "double_array");

            let mut listed = client.list(py, None, 0, None).unwrap();
            listed.sort();
            assert_eq!(listed, ["gains", "speed", "use_sim_time"]);

            let described = client.describe(py, names(&["speed"]), None).unwrap();
            let speed = described.bind(py).get_item("speed").unwrap().unwrap();
            assert_eq!(
                speed.get_item("type").unwrap().extract::<String>().unwrap(),
                "double"
            );

            let update = PyDict::new(py);
            update.set_item("speed", 2.0).unwrap();
            update.set_item("gains", "not a list").unwrap();
            let results = client.set(update, None).unwrap();
            assert_eq!(results[0], (true, String::new()));
            assert!(!results[1].0, "{results:?}");

            let change = client
                .next_event(py, Some(10.0))
                .unwrap()
                .expect("a parameter event within 10 s");
            let changed = change.bind(py).get_item("changed").unwrap().unwrap();
            assert_eq!(
                changed.get_item("speed").unwrap().extract::<f64>().unwrap(),
                2.0
            );

            let atomic = PyDict::new(py);
            atomic.set_item("speed", 3.0).unwrap();
            assert_eq!(
                client.set_atomically(atomic, None).unwrap(),
                (true, String::new())
            );
            // Nothing else changes: the wait ends empty-handed at its timeout.
            assert!(client.next_event(py, Some(10.0)).unwrap().is_some());
            let started = std::time::Instant::now();
            assert!(client.next_event(py, Some(0.2)).unwrap().is_none());
            assert!(started.elapsed() < Duration::from_secs(2));
        });
    }
}
