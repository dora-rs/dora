use std::{
    borrow::Cow,
    collections::{HashMap, HashSet},
    path::Path,
    sync::Arc,
    time::{Duration, Instant},
};

use arrow::array::{Array, ArrayData, StructArray};
use dora_message::{
    descriptor::{
        Ros2BridgeConfig, Ros2Direction, Ros2QosConfig, Ros2Role, Ros2TopicConfig,
        Ros2TransportConfig,
    },
    metadata::{Parameter, get_string_param},
};
use dora_node_api::{
    DoraArray, DoraNode, Event,
    merged::{MergeExternal, MergedEvent},
};
use dora_ros2_bridge::ros2_client;
use dora_ros2_bridge::transport::action::zenoh::{
    ActionClient as ZenohActionClient, ActionKeys, ActionServer as ZenohActionServer, ActionTokens,
    CancelableGoal, goal_accept_stamp, process_cancel_request,
};
use dora_ros2_bridge::transport::action::{ConcurrentGoalLimit, GoalSlots, MAX_CONCURRENT_GOALS};
use dora_ros2_bridge::transport::dds;
use dora_ros2_bridge::transport::diagnostics::{DdsDiagnostics, Role};
use dora_ros2_bridge::transport::zenoh::{
    Context as ZenohContext, ContextOptions as ZenohContextOptions,
    compatibility::{TypeDescriptionResolver, resolve_action, resolve_message, resolve_service},
    keyexpr::{DataKey, TopicToken},
    pubsub::{NodePublisher, NodeSubscription, PubSubError},
    qos::ZenohQosMapping,
    service::{NodeServiceClient, NodeServiceServer},
};
use dora_ros2_bridge::transport::{Durability, History, Liveliness, Reliability, Ros2Qos};
use dora_ros2_bridge_arrow::{
    BridgeMessage, TypeInfo, TypeInfoGuard, TypedValue, deserialize::StructDeserializer,
    deserialize_cdr, deserialize_raw_cdr, serialize_cdr, serialize_raw_cdr,
};
use dora_ros2_bridge_msg_gen::types::Message;
use eyre::{Context, ContextCompat, eyre};
use futures::{StreamExt, task::SpawnExt};

mod service_client;

/// Maximum pending service requests before dropping new ones.
const MAX_PENDING_REQUESTS: usize = 64;

/// Warn and return `None` for a failure that ends only this message or call:
/// a peer that misbehaves, or one message whose values cannot be encoded
/// (such as a null nested-message or sequence row).
fn value_or_warn<T, E: std::fmt::Display>(result: Result<T, E>, operation: &str) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(error) => {
            tracing::warn!("{operation}: {error}");
            None
        }
    }
}

/// Why one DDS service or action call failed.
#[derive(Debug)]
enum DdsCallFailure {
    Write(ros2_client::WriteError<()>),
    Read(ros2_client::ReadError),
    TimedOut(Duration),
    /// The thread that receives a service client's responses stopped on a
    /// fatal read error, given here.
    PumpStopped(String),
}

impl From<ros2_client::service::CallServiceError<()>> for DdsCallFailure {
    fn from(e: ros2_client::service::CallServiceError<()>) -> Self {
        match e {
            ros2_client::service::CallServiceError::WriteError(e) => Self::Write(e),
            ros2_client::service::CallServiceError::ReadError(e) => Self::Read(e),
        }
    }
}

impl std::fmt::Display for DdsCallFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Write(e) => write!(f, "{e}"),
            Self::Read(e) => write!(f, "{e}"),
            Self::TimedOut(after) => write!(f, "timed out after {after:?}"),
            Self::PumpStopped(error) => write!(f, "no longer receiving responses: {error}"),
        }
    }
}

impl DdsCallFailure {
    /// Whether this failure ends the bridge node rather than only the call.
    ///
    /// `Poisoned` and `Internal` mean the DDS participant itself is broken,
    /// which rustdds documents as not recoverable. Everything else only fails
    /// this call: a timeout, an I/O error, a blocked writer, an undecodable
    /// peer response, and a `Serialization` error. Serialization runs inside
    /// the DDS write and rejects the values of one message (such as a null
    /// nested-message or sequence row, #3678), so the next message of the
    /// same type may go out fine; it is dropped like on the Zenoh path.
    fn is_fatal(&self) -> bool {
        use ros2_client::{ReadError, WriteError};
        match self {
            Self::Write(e) => {
                matches!(e, WriteError::Poisoned { .. } | WriteError::Internal { .. })
            }
            Self::Read(e) => matches!(e, ReadError::Poisoned { .. } | ReadError::Internal { .. }),
            Self::TimedOut(_) => false,
            Self::PumpStopped(_) => true,
        }
    }
}

/// Warn about a recoverable DDS call failure, or return a fatal one as an
/// error that ends the bridge node.
fn dds_call_or_warn<T>(
    result: Result<T, DdsCallFailure>,
    operation: &str,
) -> eyre::Result<Option<T>> {
    match result {
        Ok(value) => Ok(Some(value)),
        Err(failure) if failure.is_fatal() => Err(eyre!("{operation}: {failure}")),
        Err(failure) => {
            tracing::warn!("{operation}: {failure}");
            Ok(None)
        }
    }
}

use dora_message::metadata::{
    GOAL_ID, GOAL_STATUS, GOAL_STATUS_ABORTED, GOAL_STATUS_CANCELED, GOAL_STATUS_SUCCEEDED,
    REQUEST_ID,
};

fn main() -> eyre::Result<()> {
    tracing_subscriber::fmt::init();

    let config_json = std::env::var("DORA_ROS2_BRIDGE_CONFIG")
        .context("missing DORA_ROS2_BRIDGE_CONFIG env var")?;
    let config: Ros2BridgeConfig =
        serde_json::from_str(&config_json).context("failed to parse ROS2 bridge config")?;

    let messages = load_messages()?;

    if matches!(config.transport, Ros2TransportConfig::Zenoh { .. }) {
        return run_zenoh_mode(config, messages);
    }

    if std::env::var("RMW_IMPLEMENTATION").ok().as_deref() == Some("rmw_zenoh_cpp") {
        tracing::warn!(
            "DDS transport selected while RMW_IMPLEMENTATION=rmw_zenoh_cpp; set transport.kind: zenoh explicitly"
        );
    }

    // Dispatch based on bridge mode
    if config.service.is_some() {
        return run_service_mode(config, messages);
    }
    if config.action.is_some() {
        return run_action_mode(config, messages);
    }

    // Topic mode (existing behavior)
    run_topic_mode(config, messages)
}

fn run_zenoh_mode(
    config: Ros2BridgeConfig,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let Ros2TransportConfig::Zenoh {
        compatibility,
        config_uri,
    } = &config.transport
    else {
        unreachable!()
    };
    tracing::info!(profile = ?compatibility, config_source = if config_uri.is_some() { "explicit" } else { "environment-or-default" }, "starting native ROS2 Zenoh transport");
    let domain_id = parse_ros_domain_id(std::env::var("ROS_DOMAIN_ID").ok().as_deref());
    let context = futures::executor::block_on(ZenohContext::open(ZenohContextOptions {
        domain_id,
        config_uri: config_uri
            .as_ref()
            .map(|path| path.to_string_lossy().into_owned()),
    }))
    .map_err(|error| eyre!(error))?;
    let node_name = config.node_name.as_deref().unwrap_or("dora_ros2_bridge");
    let node = futures::executor::block_on(context.create_node(
        &context.zid(),
        node_name,
        "/",
        &config.namespace,
        node_name,
    ))
    .map_err(|error| eyre!(error))?;
    if config.service.is_some() {
        return run_zenoh_service_mode(&config, &node, messages);
    }
    if config.action.is_some() {
        return run_zenoh_action_mode(&config, &node, messages);
    }
    run_zenoh_topic_mode(&config, &node, messages)
}

struct ZenohTopicPublisher {
    input: String,
    type_info: TypeInfo<'static>,
    publisher: NodePublisher,
}

fn run_zenoh_topic_mode(
    config: &Ros2BridgeConfig,
    zenoh_node: &dora_ros2_bridge::transport::zenoh::Node,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let Ros2TransportConfig::Zenoh { compatibility, .. } = config.transport else {
        unreachable!()
    };
    let resolver = TypeDescriptionResolver::from_ament_prefix_path();
    let domain_id = parse_ros_domain_id(std::env::var("ROS_DOMAIN_ID").ok().as_deref());
    let mut publishers = Vec::new();
    let mut subscribers = Vec::new();
    for topic in resolve_topics(config)? {
        let (package, message_name) = parse_type_str(&topic.message_type)?;
        let identity = resolve_message(compatibility, &package, &message_name, &resolver)?;
        let key = DataKey::new(domain_id, &topic.topic, &identity)?;
        let qos = topic.qos.as_ref().unwrap_or(&config.qos).to_neutral_qos();
        let token = TopicToken {
            name: topic.topic.clone(),
            type_name: identity.dds_name.clone(),
            type_hash: identity.key_hash_component(),
            qos: ZenohQosMapping::from_ros_qos(&qos).to_string(),
        };
        let type_info = TypeInfo {
            package_name: Cow::Owned(package),
            message_name: Cow::Owned(message_name),
            messages: messages.clone(),
        };
        match topic.direction {
            Ros2Direction::Publish => {
                let publisher = futures::executor::block_on(NodePublisher::declare(
                    zenoh_node,
                    key.as_str(),
                    token,
                    &qos,
                ))?;
                publishers.push(ZenohTopicPublisher {
                    input: topic.input_port_id(),
                    type_info,
                    publisher,
                });
            }
            Ros2Direction::Subscribe => {
                let decode_info = type_info.clone();
                let decoder = Arc::new(move |bytes: &[u8]| {
                    deserialize_raw_cdr(bytes, decode_info.clone(), 64 * 1024 * 1024)
                        .map_err(|error| PubSubError::Decode(error.to_string()))
                });
                let subscription = futures::executor::block_on(NodeSubscription::declare(
                    zenoh_node,
                    key.as_str(),
                    token,
                    &qos,
                    64,
                    64 * 1024 * 1024,
                    decoder,
                ))?;
                subscribers.push((topic.output_port_id(), subscription));
            }
        }
    }
    let (mut node, dora_events) = DoraNode::init_from_env()?;
    let (tx, rx) = flume::bounded(64);
    for (output, subscription) in subscribers {
        let tx = tx.clone();
        std::thread::spawn(move || {
            futures::executor::block_on(async move {
                while let Ok((data, _metadata)) = subscription.recv_async().await {
                    if tx.send((output.clone(), data)).is_err() {
                        break;
                    }
                }
            })
        });
    }
    drop(tx);
    let merged = dora_events.merge_external(Box::pin(rx.into_stream()));
    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input { id, data, .. }) => {
                for publisher in &publishers {
                    if publisher.input == id.as_str() {
                        let value = TypedValue {
                            value: data.as_array(),
                            type_info: &publisher.type_info,
                        };
                        let Some(cdr) = value_or_warn(
                            serialize_raw_cdr(&value),
                            "dropping ROS2 message that cannot be serialized",
                        ) else {
                            continue;
                        };
                        futures::executor::block_on(publisher.publisher.publish(&cdr))?;
                    }
                }
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External((output, data)) => {
                node.send_output(output.into(), Default::default(), StructArray::from(data))?
            }
        }
    }
    Ok(())
}

fn run_zenoh_service_mode(
    config: &Ros2BridgeConfig,
    zenoh_node: &dora_ros2_bridge::transport::zenoh::Node,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let Ros2TransportConfig::Zenoh { compatibility, .. } = config.transport else {
        unreachable!()
    };
    let name = config.service.as_deref().context("service name required")?;
    let (package, service_name) = parse_type_str(
        config
            .service_type
            .as_deref()
            .context("service_type required")?,
    )?;
    let identity = resolve_service(
        compatibility,
        &package,
        &service_name,
        &TypeDescriptionResolver::from_ament_prefix_path(),
    )?;
    let domain_id = parse_ros_domain_id(std::env::var("ROS_DOMAIN_ID").ok().as_deref());
    let key = DataKey::new(domain_id, name, &identity)?;
    let qos = config.qos.to_neutral_qos();
    let token = TopicToken {
        name: name.into(),
        type_name: identity.dds_name.clone(),
        type_hash: identity.key_hash_component(),
        qos: ZenohQosMapping::from_ros_qos(&qos).to_string(),
    };
    let request_info = TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(format!("{service_name}_Request")),
        messages: messages.clone(),
    };
    let response_info = TypeInfo {
        package_name: Cow::Owned(package),
        message_name: Cow::Owned(format!("{service_name}_Response")),
        messages,
    };
    match config.role.as_ref().context("role required for service")? {
        Ros2Role::Client => {
            let client = futures::executor::block_on(NodeServiceClient::declare(
                zenoh_node,
                key.as_str(),
                token,
                MAX_PENDING_REQUESTS,
            ))?;
            let (mut node, events) = DoraNode::init_from_env()?;
            let limit = service_client_in_flight_limit(&config.qos);
            // The driver gives up on unanswered calls; this only bounds a
            // query it no longer waits for.
            let backstop = SERVICE_RESPONSE_TIMEOUT
                .saturating_mul(u32::try_from(limit + 1).unwrap_or(u32::MAX));
            futures::executor::block_on(service_client::drive_service_calls(
                service_client::requests(events),
                limit,
                SERVICE_RESPONSE_TIMEOUT,
                |data| {
                    let request = serialize_raw_cdr(&TypedValue {
                        value: &data,
                        type_info: &request_info,
                    });
                    let client = &client;
                    async move {
                        let request = value_or_warn(
                            request,
                            "dropping Zenoh service request that cannot be serialized",
                        )?;
                        value_or_warn(
                            client.call(request, backstop).await,
                            "Zenoh service call failed",
                        )
                    }
                },
                |parameters, response| {
                    let Some(response) = response.unwrap_or_else(|| {
                        tracing::warn!(
                            "Zenoh service call failed: no response for {SERVICE_RESPONSE_TIMEOUT:?}"
                        );
                        None
                    }) else {
                        return Ok(());
                    };
                    let Some(data) = value_or_warn(
                        deserialize_raw_cdr(&response, response_info.clone(), 64 * 1024 * 1024),
                        "invalid Zenoh service response",
                    ) else {
                        return Ok(());
                    };
                    node.send_output("response".into(), parameters, StructArray::from(data))?;
                    Ok(())
                },
            ))?;
        }
        Ros2Role::Server => {
            let server = Arc::new(futures::executor::block_on(NodeServiceServer::declare(
                zenoh_node,
                key.as_str(),
                token,
                MAX_PENDING_REQUESTS,
                SERVICE_RESPONSE_TIMEOUT,
            ))?);
            let (mut node, events) = DoraNode::init_from_env()?;
            let (tx, rx) = flume::bounded(MAX_PENDING_REQUESTS);
            let receiver = server.clone();
            std::thread::spawn(move || {
                futures::executor::block_on(async move {
                    while let Ok(request) = receiver.recv().await {
                        if tx.send(request).is_err() {
                            break;
                        }
                    }
                })
            });
            // `request_key -> (RequestId, inserted_at)`. Bounded below (evict on
            // SERVICE_RESPONSE_TIMEOUT + cap) so a peer streaming requests the local
            // handler never answers cannot grow it without bound.
            let mut pending = HashMap::new();
            let mut oldest_insert: Option<std::time::Instant> = None;
            let merged = events.merge_external(Box::pin(rx.into_stream()));
            for event in futures::executor::block_on_stream(merged) {
                match event {
                    MergedEvent::External(request) => {
                        let request_key = format!(
                            "{}:{}",
                            request.id.sequence_number,
                            hex_gid(&request.id.client_gid)
                        );
                        let Some(data) = value_or_warn(
                            deserialize_raw_cdr(
                                &request.payload,
                                request_info.clone(),
                                64 * 1024 * 1024,
                            ),
                            "invalid Zenoh service request",
                        ) else {
                            if let Err(error) = futures::executor::block_on(
                                server.reject(request.id, "invalid request payload"),
                            ) {
                                tracing::warn!("failed to reject Zenoh service request: {error}");
                            }
                            continue;
                        };
                        // Evict timed-out entries, then cap, mirroring the DDS service
                        // path — the local handler may never answer some requests.
                        let now = std::time::Instant::now();
                        if oldest_insert
                            .is_some_and(|t| now.duration_since(t) >= SERVICE_RESPONSE_TIMEOUT)
                        {
                            pending.retain(|key, (_, t)| {
                                let keep = now.duration_since(*t) < SERVICE_RESPONSE_TIMEOUT;
                                if !keep {
                                    tracing::warn!(
                                        "evicting timed-out pending service request {key}"
                                    );
                                }
                                keep
                            });
                            oldest_insert = pending.values().map(|(_, t)| *t).min();
                        }
                        if pending.len() >= MAX_PENDING_REQUESTS {
                            tracing::warn!(
                                "pending service requests full ({MAX_PENDING_REQUESTS}), dropping request"
                            );
                            continue;
                        }
                        if oldest_insert.is_none() {
                            oldest_insert = Some(now);
                        }
                        pending.insert(request_key.clone(), (request.id, now));
                        let mut metadata = dora_message::metadata::MetadataParameters::default();
                        metadata.insert(REQUEST_ID.into(), Parameter::String(request_key));
                        node.send_output("request".into(), metadata, StructArray::from(data))?;
                    }
                    MergedEvent::Dora(Event::Input { metadata, data, .. }) => {
                        if let Some(key) = get_string_param(&metadata.parameters, REQUEST_ID)
                            && let Some((id, _)) = pending.remove(key)
                        {
                            let Some(response) = value_or_warn(
                                serialize_raw_cdr(&TypedValue {
                                    value: data.as_array(),
                                    type_info: &response_info,
                                }),
                                "Zenoh service response cannot be serialized",
                            ) else {
                                if let Err(error) = futures::executor::block_on(
                                    server.reject(id, "invalid response payload"),
                                ) {
                                    tracing::warn!(
                                        "failed to reject Zenoh service request: {error}"
                                    );
                                }
                                continue;
                            };
                            // A slow local handler can let the request expire before we
                            // reply; a RequestExpired/RequestAbsent here must not tear
                            // down the whole service bridge.
                            if let Err(error) =
                                futures::executor::block_on(server.reply(id, &response))
                            {
                                tracing::warn!("failed to reply to Zenoh service request: {error}");
                            }
                        }
                    }
                    MergedEvent::Dora(Event::Stop(_)) => break,
                    MergedEvent::Dora(_) => {}
                }
            }
        }
    }
    Ok(())
}

fn hex_gid(gid: &[u8; 16]) -> String {
    gid.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn run_zenoh_action_mode(
    config: &Ros2BridgeConfig,
    zenoh_node: &dora_ros2_bridge::transport::zenoh::Node,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let Ros2TransportConfig::Zenoh { compatibility, .. } = config.transport else {
        unreachable!()
    };
    let action_name = config.action.as_deref().context("action name required")?;
    let (package, action_type) = parse_type_str(
        config
            .action_type
            .as_deref()
            .context("action_type required")?,
    )?;
    let resolver = TypeDescriptionResolver::from_ament_prefix_path();
    let identities = resolve_action(compatibility, &package, &action_type, &resolver)?;
    let find = |suffix: &str| {
        identities
            .iter()
            .find(|identity| identity.ros_name.ends_with(suffix))
            .cloned()
            .with_context(|| format!("missing action identity {suffix}"))
    };
    let cancel = resolve_service(compatibility, "action_msgs", "CancelGoal", &resolver)?;
    let status = resolve_message(compatibility, "action_msgs", "GoalStatusArray", &resolver)?;
    let domain = parse_ros_domain_id(std::env::var("ROS_DOMAIN_ID").ok().as_deref());
    let endpoints = dora_ros2_bridge::transport::action::ActionEndpoints::new(
        action_name,
        &package,
        &action_type,
    );
    let send_goal_identity = find("_SendGoal")?;
    let get_result_identity = find("_GetResult")?;
    let feedback_identity = find("_FeedbackMessage")?;
    let keys = ActionKeys {
        send_goal: DataKey::new(domain, &endpoints.send_goal.name, &send_goal_identity)?
            .as_str()
            .into(),
        get_result: DataKey::new(domain, &endpoints.get_result.name, &get_result_identity)?
            .as_str()
            .into(),
        cancel_goal: DataKey::new(domain, &endpoints.cancel_goal.name, &cancel)?
            .as_str()
            .into(),
        feedback: DataKey::new(domain, &endpoints.feedback.name, &feedback_identity)?
            .as_str()
            .into(),
        status: DataKey::new(domain, &endpoints.status.name, &status)?
            .as_str()
            .into(),
    };
    let goal_info = TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(format!("{action_type}_Goal")),
        messages: messages.clone(),
    };
    let result_info = TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(format!("{action_type}_Result")),
        messages: messages.clone(),
    };
    let feedback_info = TypeInfo {
        package_name: Cow::Owned(package),
        message_name: Cow::Owned(format!("{action_type}_Feedback")),
        messages,
    };
    let qos = config.qos.to_neutral_qos();
    let qos_string = ZenohQosMapping::from_ros_qos(&qos).to_string();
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
    let tokens = ActionTokens {
        send_goal: token(&endpoints.send_goal.name, &send_goal_identity),
        get_result: token(&endpoints.get_result.name, &get_result_identity),
        cancel_goal: token(&endpoints.cancel_goal.name, &cancel),
        feedback: token(&endpoints.feedback.name, &feedback_identity),
        status: TopicToken {
            qos: ZenohQosMapping::from_ros_qos(
                &dora_ros2_bridge::transport::action::zenoh::action_status_qos(&qos),
            )
            .to_string(),
            ..token(&endpoints.status.name, &status)
        },
    };
    match config.role.as_ref().context("role required for action")? {
        Ros2Role::Client => {
            let readiness_tokens = tokens.clone();
            let client = futures::executor::block_on(ZenohActionClient::declare(
                zenoh_node,
                &keys,
                tokens,
                &qos,
                64 * 1024 * 1024,
            ))?;
            futures::executor::block_on(
                dora_ros2_bridge::transport::action::zenoh::wait_for_server(
                    zenoh_node.graph(),
                    &readiness_tokens,
                    std::time::Instant::now() + Duration::from_secs(20),
                ),
            )?;
            run_zenoh_action_client(client, goal_info, result_info, feedback_info)
        }
        Ros2Role::Server => run_zenoh_action_server(
            futures::executor::block_on(ZenohActionServer::declare(
                zenoh_node, &keys, tokens, &qos,
            ))?,
            goal_info,
            result_info,
            feedback_info,
        ),
    }
}

fn run_zenoh_action_client(
    client: ZenohActionClient,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    use ros2_client::action::{
        FeedbackMessage, GetResultRequest, GetResultResponse, SendGoalRequest, SendGoalResponse,
    };

    let (mut node, dora_events) = DoraNode::init_from_env()?;
    let client = Arc::new(client);
    let goal_limit = ConcurrentGoalLimit::new(MAX_CONCURRENT_GOALS);
    let (tx, rx) = flume::bounded::<ActionEvent>(MAX_CONCURRENT_GOALS * 2);
    let feedback_client = client.clone();
    let feedback_tx = tx.clone();
    let active_goals: Arc<std::sync::Mutex<std::collections::HashMap<String, String>>> =
        Arc::new(std::sync::Mutex::new(std::collections::HashMap::new()));
    let active_goals_fb = active_goals.clone();
    std::thread::spawn(move || {
        let _guard = TypeInfoGuard::deserialize(feedback_type_info);
        futures::executor::block_on(async move {
            while let Ok((payload, _)) = feedback_client.feedback.recv_async().await {
                match deserialize_cdr::<FeedbackMessage<BridgeMessage>>(&payload) {
                    Ok(message) => {
                        let ros_id = message.goal_id.uuid.to_string();
                        let goal_id = active_goals_fb
                            .lock()
                            .ok()
                            .and_then(|g| g.get(&ros_id).cloned())
                            .unwrap_or(ros_id);
                        if let Some(data) = message.feedback.0
                            && feedback_tx
                                .send(ActionEvent::Feedback { goal_id, data })
                                .is_err()
                        {
                            break;
                        }
                    }
                    Err(error) => tracing::warn!("invalid Zenoh action feedback: {error}"),
                }
            }
        });
    });
    let merged = dora_events.merge_external(Box::pin(rx.into_stream()));
    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input { metadata, data, .. }) => {
                let ros_goal_id = ros2_client::action::GoalId::new_random();
                let caller_goal_id = resolve_action_goal_id(&metadata.parameters, &ros_goal_id);
                let permit = match goal_limit.try_acquire() {
                    Ok(permit) => permit,
                    Err(error) => {
                        tracing::warn!("{error}");
                        emit_aborted_result(
                            &mut node,
                            &caller_goal_id,
                            "Zenoh goal dropped at concurrency limit",
                        );
                        continue;
                    }
                };
                // Fix 4: insert mapping BEFORE send_goal.call so that early
                // feedback arriving before the response carries caller_goal_id.
                if let Ok(mut g) = active_goals.lock() {
                    g.insert(ros_goal_id.uuid.to_string(), caller_goal_id.clone());
                }
                let request = {
                    let _guard = TypeInfoGuard::serialize(goal_type_info.clone());
                    serialize_cdr(&SendGoalRequest {
                        goal_id: ros_goal_id,
                        goal: BridgeMessage(Some(data.as_array().to_data())),
                    })
                };
                let Some(request) = value_or_warn(
                    request,
                    "dropping Zenoh action goal that cannot be serialized",
                ) else {
                    // Remove early mapping on serialisation failure.
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&ros_goal_id.uuid.to_string());
                    }
                    emit_aborted_result(&mut node, &caller_goal_id, "unserializable Zenoh goal");
                    continue;
                };
                let Some(response) = value_or_warn(
                    futures::executor::block_on(
                        client.send_goal.call(request, ACTION_GOAL_TIMEOUT),
                    ),
                    "Zenoh action send-goal failed",
                ) else {
                    // Fix 2 & 1: emit directly via node.send_output (avoids deadlock on
                    // bounded tx) and use GOAL_STATUS_ABORTED (a terminal status that
                    // recv_action_result recognises).
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&ros_goal_id.uuid.to_string());
                    }
                    // Best-effort cancel: a send-goal timeout does not guarantee the
                    // server never accepted the goal.
                    #[derive(serde::Serialize)]
                    struct CancelGoalRequest {
                        goal_info: ros2_client::action::GoalInfo,
                    }
                    if let Ok(cancel_req) = serialize_cdr(&CancelGoalRequest {
                        goal_info: ros2_client::action::GoalInfo {
                            goal_id: ros_goal_id,
                            stamp: ros2_client::builtin_interfaces::Time::ZERO,
                        },
                    }) {
                        let _ = futures::executor::block_on(
                            client.cancel_goal.call(cancel_req, Duration::from_secs(5)),
                        );
                    }
                    emit_aborted_result(&mut node, &caller_goal_id, "timed-out Zenoh goal");
                    continue;
                };
                let Some(response): Option<SendGoalResponse> = value_or_warn(
                    deserialize_cdr(&response),
                    "invalid Zenoh action send-goal response",
                ) else {
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&ros_goal_id.uuid.to_string());
                    }
                    emit_aborted_result(&mut node, &caller_goal_id, "undecodable Zenoh response");
                    continue;
                };
                if !response.accepted {
                    tracing::warn!("action goal was rejected by server");
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&ros_goal_id.uuid.to_string());
                    }
                    emit_aborted_result(&mut node, &caller_goal_id, "rejected Zenoh goal");
                    continue;
                }
                let result_client = client.clone();
                let result_tx = tx.clone();
                let result_info = result_type_info.clone();
                let active_goals_res = active_goals.clone();
                let res_goal_id = caller_goal_id;
                let ros_id_str = ros_goal_id.uuid.to_string();
                std::thread::spawn(move || {
                    let _permit = permit;
                    struct ActiveGoalGuard {
                        goals: Arc<std::sync::Mutex<std::collections::HashMap<String, String>>>,
                        id: String,
                    }
                    impl Drop for ActiveGoalGuard {
                        fn drop(&mut self) {
                            if let Ok(mut g) = self.goals.lock() {
                                g.remove(&self.id);
                            }
                        }
                    }
                    let _guard_active = ActiveGoalGuard {
                        goals: active_goals_res,
                        id: ros_id_str,
                    };

                    let request = match serialize_cdr(&GetResultRequest {
                        goal_id: ros_goal_id,
                    }) {
                        Ok(request) => request,
                        Err(error) => {
                            tracing::warn!("failed to encode get-result request: {error}");
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status: GOAL_STATUS_ABORTED,
                                data: None,
                            });
                            return;
                        }
                    };
                    let response = futures::executor::block_on(result_client.get_result.call(
                        request,
                        dora_ros2_bridge::transport::action::zenoh::GET_RESULT_TIMEOUT,
                    ));
                    let response = match response {
                        Ok(response) => response,
                        Err(error) => {
                            tracing::warn!("Zenoh action result error: {error}");
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status: GOAL_STATUS_ABORTED,
                                data: None,
                            });
                            return;
                        }
                    };
                    let _guard = TypeInfoGuard::deserialize(result_info);
                    match deserialize_cdr::<GetResultResponse<BridgeMessage>>(&response) {
                        Ok(response) => {
                            let status = goal_status_to_str(response.status);
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status,
                                data: response.result.0,
                            });
                        }
                        Err(error) => {
                            tracing::warn!("invalid Zenoh action result: {error}");
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status: GOAL_STATUS_ABORTED,
                                data: None,
                            });
                        }
                    }
                });
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External(ActionEvent::Feedback { goal_id, data }) => node.send_output(
                "feedback".into(),
                goal_parameters(&goal_id),
                StructArray::from(data),
            )?,
            MergedEvent::External(ActionEvent::Result {
                goal_id,
                status,
                data,
            }) => match data {
                Some(data) => node.send_output(
                    "result".into(),
                    action_result_parameters(&goal_id, status),
                    StructArray::from(data),
                )?,
                None => node.send_output(
                    "result".into(),
                    action_result_parameters(&goal_id, status),
                    arrow::array::NullArray::new(0),
                )?,
            },
        }
    }
    Ok(())
}

enum ZenohActionServerEvent {
    Goal(dora_ros2_bridge::transport::zenoh::service::ServiceRequest),
    ResultRequest(dora_ros2_bridge::transport::zenoh::service::ServiceRequest),
    Cancel(dora_ros2_bridge::transport::zenoh::service::ServiceRequest),
    /// Time to reject the goals the handler has not answered in time.
    Tick,
}

struct ZenohServerGoal {
    id: ros2_client::action::GoalId,
    /// When the goal was accepted, as sent in the `SendGoal` response. A cancel
    /// request with a non-zero stamp selects the goals accepted at or before it.
    stamp: ros2_client::builtin_interfaces::Time,
    status: ros2_client::action::GoalStatusEnum,
    result: Option<Vec<u8>>,
    /// Get-result requests received before the result was produced, each waiting
    /// for a reply. This is a queue rather than a single slot: a ROS2 action
    /// client (or several clients) can send more than one `GetResult` for the
    /// same goal before it finishes, and every waiter must be answered when the
    /// result arrives. A single `Option` here silently dropped all but the last
    /// waiter, leaving those callers to hang until their own client-side timeout.
    result_requests: Vec<dora_ros2_bridge::transport::RequestId>,
}

/// Whether a goal has finished. Finished goals are the ones evicted when the
/// goal table is full, and the ones a cancel request must leave alone; both
/// decisions have to agree or a slot can be held forever.
fn is_terminal_goal_status(status: ros2_client::action::GoalStatusEnum) -> bool {
    use ros2_client::action::GoalStatusEnum;
    matches!(
        status,
        GoalStatusEnum::Succeeded | GoalStatusEnum::Aborted | GoalStatusEnum::Canceled
    )
}

/// Decides whether a Zenoh `SendGoal` for goal `key` is accepted, making room
/// in `goals` first when it is full. Goals still awaiting the handler's
/// decision (`pending`) count toward the limit, and their
/// ids are taken.
///
/// Like `rcl_action`, a goal id that is already tracked is rejected and the
/// table is left untouched: accepting it would overwrite the live goal,
/// dropping its queued get-result waiters and any stored result, and hand the
/// dora handler a second `goal` for the same id. Otherwise, when the table is
/// full, finished goals the client never polled are retired so a burst of them
/// can't permanently reject all future work; running goals are always kept.
fn zenoh_accept_goal<R>(
    goals: &mut GoalSlots<String, ZenohServerGoal>,
    key: &str,
    has_payload: bool,
    pending: &PendingGoals<R>,
) -> bool {
    let reserved = pending.len();
    if goals.contains_key(key) || pending.contains(key) {
        return false;
    }
    if goals.len() + reserved >= MAX_CONCURRENT_GOALS {
        let finished: Vec<String> = goals
            .iter()
            .filter(|(_, goal)| is_terminal_goal_status(goal.status))
            .map(|(k, _)| k.clone())
            .collect();
        for k in finished {
            goals.remove(&k);
        }
    }
    has_payload && goals.len() + reserved < MAX_CONCURRENT_GOALS
}

/// Answer a Zenoh `SendGoal` request, accepting or rejecting the goal.
/// Returns the acceptance stamp.
fn reply_send_goal(
    server: &ZenohActionServer,
    request_id: dora_ros2_bridge::transport::RequestId,
    accepted: bool,
) -> eyre::Result<ros2_client::builtin_interfaces::Time> {
    let stamp = goal_accept_stamp();
    let response = serialize_cdr(&ros2_client::action::SendGoalResponse { accepted, stamp })?;
    if let Err(error) = futures::executor::block_on(server.send_goal.reply(request_id, &response)) {
        tracing::warn!("failed to reply to Zenoh send-goal request: {error}");
    }
    Ok(stamp)
}

impl ZenohServerGoal {
    /// A goal just accepted at `stamp`.
    fn executing(
        id: ros2_client::action::GoalId,
        stamp: ros2_client::builtin_interfaces::Time,
    ) -> Self {
        Self {
            id,
            stamp,
            status: ros2_client::action::GoalStatusEnum::Executing,
            result: None,
            result_requests: Vec::new(),
        }
    }
}

/// The input on which an action server's handler answers each goal: `goal_id`
/// in the metadata, a one-element boolean array as data. An action server that
/// declares it waits for the handler's answer; one that does not accepts every
/// goal on arrival.
const GOAL_RESPONSE_INPUT: &str = "goal_response";

/// How long a server with a [`GOAL_RESPONSE_INPUT`] waits for the handler's answer before
/// rejecting the goal, so that the ROS2 client is not left waiting.
const GOAL_RESPONSE_TIMEOUT: Duration = Duration::from_secs(10);

/// The handler's decision for `goal_id`, `true` to accept. A `goal_response`
/// that is not a one-element boolean array rejects the goal, with a warning.
fn handler_accepts(goal_id: &str, data: &DoraArray) -> bool {
    bool::try_from(data).unwrap_or_else(|error| {
        tracing::warn!("goal_response for goal {goal_id} is not a boolean: {error}; rejecting it");
        false
    })
}

/// Send `event()` to `tx` every second until the receiver is gone: the clock
/// that expires [`PendingGoals`]. A tick is skipped when the channel is full,
/// so ticks never hold up the goal and cancel events that share it.
fn spawn_ticker<E: Send + 'static>(tx: flume::Sender<E>, event: impl Fn() -> E + Send + 'static) {
    std::thread::spawn(move || {
        while !matches!(
            tx.try_send(event()),
            Err(flume::TrySendError::Disconnected(_))
        ) {
            std::thread::sleep(Duration::from_secs(1));
        }
    });
}

/// Goals of an action server with a [`GOAL_RESPONSE_INPUT`] that the handler has not
/// answered yet, with the request to answer the ROS2 client with (`R`).
struct PendingGoals<R> {
    goals: HashMap<String, (R, Instant)>,
}

impl<R> Default for PendingGoals<R> {
    fn default() -> Self {
        Self {
            goals: HashMap::new(),
        }
    }
}

impl<R> PendingGoals<R> {
    fn add(&mut self, goal_id: String, request: R, now: Instant) {
        self.goals.insert(goal_id, (request, now));
    }

    fn contains(&self, goal_id: &str) -> bool {
        self.goals.contains_key(goal_id)
    }

    fn len(&self) -> usize {
        self.goals.len()
    }

    /// The handler answered `goal_id`: its request, if it is still pending.
    fn decide(&mut self, goal_id: &str) -> Option<R> {
        self.goals.remove(goal_id).map(|(request, _)| request)
    }

    /// Remove and return every pending goal, e.g. to reject them on shutdown.
    fn drain(&mut self) -> Vec<(String, R)> {
        self.goals
            .drain()
            .map(|(goal_id, (request, _))| (goal_id, request))
            .collect()
    }

    /// Remove and return the goals that have waited [`GOAL_RESPONSE_TIMEOUT`]
    /// or longer.
    fn expired(&mut self, now: Instant) -> Vec<(String, R)> {
        self.goals
            .extract_if(|_, (_, since)| now.duration_since(*since) >= GOAL_RESPONSE_TIMEOUT)
            .map(|(goal_id, (request, _))| (goal_id, request))
            .collect()
    }
}

/// Reject the pending goals the handler has not answered in time, with
/// `reject`, then tell the handler through `cancel`, if declared, since it may
/// already be working on them. Shared by both transports.
fn expire_pending<R>(
    pending: &mut PendingGoals<R>,
    node: &mut DoraNode,
    cancel_output: bool,
    mut reject: impl FnMut(&str, R) -> eyre::Result<()>,
) -> eyre::Result<()> {
    for (goal_id, request) in pending.expired(Instant::now()) {
        tracing::warn!(
            "the handler did not answer goal {goal_id} within {}s, rejecting it",
            GOAL_RESPONSE_TIMEOUT.as_secs()
        );
        reject(&goal_id, request)?;
        if cancel_output {
            send_cancel(node, &goal_id);
        }
    }
    Ok(())
}

/// Cancel requests are answered by the shared, rcl-conformant
/// [`process_cancel_request`]. A goal only leaves `Accepted`/`Executing` for
/// `Canceling`, so a finished goal whose result the client has not polled yet
/// keeps its terminal status and stays evictable.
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

impl ZenohServerGoal {
    /// Queue a get-result request to answer once the result is produced.
    fn queue_result_request(&mut self, request_id: dora_ros2_bridge::transport::RequestId) {
        self.result_requests.push(request_id);
    }

    /// Take every queued get-result request so the caller can reply to each with
    /// the now-available result. Draining (rather than replacing an `Option`)
    /// guarantees no waiter is dropped.
    fn take_result_requests(&mut self) -> Vec<dora_ros2_bridge::transport::RequestId> {
        std::mem::take(&mut self.result_requests)
    }
}

#[derive(serde::Deserialize)]
struct CancelGoalRequestWire {
    goal_info: ros2_client::action::GoalInfo,
}

/// The output a YAML action server forwards cancel requests on, if the
/// dataflow declares it (#4234). Its events carry the goal's `goal_id`.
const CANCEL_OUTPUT: &str = "cancel";

/// Which goals each DDS cancel request cancels.
///
/// A goal is *pending* from just before the client is told it is accepted until
/// the handler gets it. A client may cancel as soon as the accept arrives,
/// before the main loop has seen the goal, so a request that names a pending
/// goal waits for it instead of being answered without it.
struct DdsCancels<H> {
    cancel_output: bool,
    pending: HashSet<String>,
    /// Goals the handler has been told to cancel, until they end: a goal is
    /// forwarded once even if several requests name it, as rcl skips goals
    /// that are already canceling.
    canceling: HashSet<String>,
    waiting: Vec<CancelAnswer<H>>,
}

/// A cancel request to answer now: the handle and the goals it cancels (none
/// means rejected).
type CancelAnswer<H> = (H, Vec<ros2_client::action::GoalId>);

impl<H> DdsCancels<H> {
    fn new(cancel_output: bool) -> Self {
        Self {
            cancel_output,
            pending: HashSet::new(),
            canceling: HashSet::new(),
            waiting: Vec::new(),
        }
    }

    /// The goal `goal_id` is about to be accepted.
    fn goal_pending(&mut self, goal_id: &str) {
        if self.cancel_output {
            self.pending.insert(goal_id.to_owned());
        }
    }

    /// A cancel request for `goals` (the goals ros2-client selected), or
    /// `None` while one of them is pending.
    fn request(
        &mut self,
        handle: H,
        goals: Vec<ros2_client::action::GoalId>,
        running: impl Fn(&str) -> bool,
    ) -> Option<CancelAnswer<H>> {
        if self.names_pending(&goals) {
            self.waiting.push((handle, goals));
            return None;
        }
        Some(self.answer(handle, goals, &running))
    }

    /// The pending goal `goal_id` reached the handler (`running` says so) or
    /// was dropped: the waiting requests that can be answered now.
    fn goal_settled(
        &mut self,
        goal_id: &str,
        running: impl Fn(&str) -> bool,
    ) -> Vec<CancelAnswer<H>> {
        if !self.pending.remove(goal_id) {
            return Vec::new();
        }
        let (waiting, ready): (Vec<_>, Vec<_>) = std::mem::take(&mut self.waiting)
            .into_iter()
            .partition(|(_, goals)| self.names_pending(goals));
        self.waiting = waiting;
        ready
            .into_iter()
            .map(|(handle, goals)| self.answer(handle, goals, &running))
            .collect()
    }

    fn names_pending(&self, goals: &[ros2_client::action::GoalId]) -> bool {
        goals
            .iter()
            .any(|goal| self.pending.contains(&goal.uuid.to_string()))
    }

    /// The goal `goal_id` ended (result sent or aborted).
    fn goal_ended(&mut self, goal_id: &str) {
        self.canceling.remove(goal_id);
    }

    /// Without a `cancel` output nothing could act on a cancel, so none;
    /// otherwise the running goals that are not canceling yet.
    fn answer(
        &mut self,
        handle: H,
        goals: Vec<ros2_client::action::GoalId>,
        running: &impl Fn(&str) -> bool,
    ) -> CancelAnswer<H> {
        if !self.cancel_output {
            return (handle, Vec::new());
        }
        let canceling = goals
            .into_iter()
            .filter(|goal| {
                let key = goal.uuid.to_string();
                running(&key) && self.canceling.insert(key)
            })
            .collect();
        (handle, canceling)
    }
}

/// The answer of a native-Zenoh action server to a cancel request. Without a
/// `cancel` output it is rejected and no goal changes, since nothing could act
/// on it; otherwise the goals are selected as rcl does.
fn zenoh_cancel<'a>(
    goals: impl IntoIterator<Item = &'a mut ZenohServerGoal>,
    requested: &ros2_client::action::GoalInfo,
    cancel_output: bool,
) -> (
    Vec<ros2_client::action::GoalInfo>,
    ros2_client::action_msgs::CancelGoalResponseEnum,
) {
    if !cancel_output {
        return (
            Vec::new(),
            ros2_client::action_msgs::CancelGoalResponseEnum::Rejected,
        );
    }
    process_cancel_request(goals, requested)
}

/// Whether the node declares the [`CANCEL_OUTPUT`].
fn declares_cancel_output(node: &DoraNode) -> bool {
    node.node_config().outputs.contains(CANCEL_OUTPUT)
}

/// Whether the node declares the [`GOAL_RESPONSE_INPUT`], which makes the
/// handler accept or reject each goal.
fn declares_goal_response_input(node: &DoraNode) -> bool {
    node.node_config().inputs.contains_key(GOAL_RESPONSE_INPUT)
}

/// Metadata naming the goal an action server output is about: the handler
/// correlates `goal`, `cancel`, `feedback` and `result` by it.
fn goal_parameters(goal_id: &str) -> dora_message::metadata::MetadataParameters {
    let mut parameters = dora_message::metadata::MetadataParameters::default();
    parameters.insert(GOAL_ID.to_string(), Parameter::String(goal_id.to_owned()));
    parameters
}

/// Metadata for an action result output: naming the `goal_id` and the terminal `goal_status`.
fn action_result_parameters(
    goal_id: &str,
    status: &str,
) -> dora_message::metadata::MetadataParameters {
    let mut parameters = goal_parameters(goal_id);
    parameters.insert(
        GOAL_STATUS.to_string(),
        Parameter::String(status.to_owned()),
    );
    parameters
}

/// Resolve the goal ID for an action client goal input.
///
/// If the caller provided a `goal_id` in `parameters`, preserve it so the caller
/// can correlate feedback and results to this specific goal. Otherwise, fall back
/// to the ROS UUID.
fn resolve_action_goal_id(
    parameters: &dora_message::metadata::MetadataParameters,
    ros_goal_id: &ros2_client::action::GoalId,
) -> String {
    get_string_param(parameters, GOAL_ID)
        .map(str::to_owned)
        .unwrap_or_else(|| ros_goal_id.uuid.to_string())
}

/// Map a [`GoalStatusEnum`](ros2_client::action::GoalStatusEnum) from a
/// `GetResult` response to a terminal `goal_status` string (`succeeded`,
/// `aborted`, or `canceled`) so `recv_action_result` never hangs on
/// `Unknown` or non-terminal statuses.
fn goal_status_to_str(status: ros2_client::action::GoalStatusEnum) -> &'static str {
    use ros2_client::action::GoalStatusEnum as S;
    match status {
        S::Succeeded => GOAL_STATUS_SUCCEEDED,
        S::Canceled => GOAL_STATUS_CANCELED,
        S::Aborted | S::Accepted | S::Executing | S::Canceling | S::Unknown => GOAL_STATUS_ABORTED,
    }
}

/// Emit an empty `result` message with `goal_status: "aborted"` directly from
/// the main event loop so callers waiting in `recv_action_result` unblock
/// without risking bounded-channel deadlock.
fn emit_aborted_result(node: &mut DoraNode, goal_id: &str, context: &str) {
    if let Err(e) = node.send_output(
        "result".into(),
        action_result_parameters(goal_id, GOAL_STATUS_ABORTED),
        arrow::array::NullArray::new(0),
    ) {
        tracing::warn!("failed to emit aborted result for {context}: {e}");
    }
}

/// Tell the handler that the goal `goal_id` is being canceled.
fn send_cancel(node: &mut DoraNode, goal_id: &str) {
    let parameters = goal_parameters(goal_id);
    if let Err(e) = node.send_output(
        CANCEL_OUTPUT.into(),
        parameters,
        arrow::array::NullArray::new(0),
    ) {
        tracing::warn!("failed to forward the cancel of goal {goal_id} to the handler: {e}");
    }
}

/// Map a result message's `goal_status` metadata parameter to a terminal
/// [`GoalStatusEnum`](ros2_client::action::GoalStatusEnum) for the Zenoh action
/// server.
///
/// This mirrors the DDS action server (see the `"result"` arm of
/// `run_action_server`): a missing status means the goal succeeded, an explicit
/// `SUCCEEDED`/`ABORTED`/`CANCELED` maps across, and any *unknown* status string
/// defaults to `Aborted` (with a warning). The previous Zenoh code mapped
/// everything except `ABORTED`/`CANCELED` to `Succeeded`, so a typo'd or
/// unsupported `goal_status` was silently reported as success — masking a
/// handler failure and diverging from the DDS path.
fn zenoh_result_goal_status(status: Option<&str>) -> ros2_client::action::GoalStatusEnum {
    use ros2_client::action::GoalStatusEnum;
    match status {
        None | Some(GOAL_STATUS_SUCCEEDED) => GoalStatusEnum::Succeeded,
        Some(GOAL_STATUS_ABORTED) => GoalStatusEnum::Aborted,
        Some(GOAL_STATUS_CANCELED) => GoalStatusEnum::Canceled,
        Some(other) => {
            tracing::warn!("unknown goal_status `{other}`, defaulting to Aborted");
            GoalStatusEnum::Aborted
        }
    }
}

fn run_zenoh_action_server(
    server: ZenohActionServer,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    use ros2_client::action::{
        CancelGoalResponse, FeedbackMessage, GetResultRequest, GetResultResponse, GoalStatusEnum,
        SendGoalRequest,
    };

    let server = Arc::new(server);
    let unknown_goal_response = {
        let _guard = TypeInfoGuard::serialize(result_type_info.clone());
        unknown_goal_result_response()?
    };
    let (mut node, events) = DoraNode::init_from_env()?;
    let cancel_output = declares_cancel_output(&node);
    let handler_decides = declares_goal_response_input(&node);
    let (tx, rx) = flume::bounded(MAX_CONCURRENT_GOALS * 4);
    for kind in 0..3 {
        let server = server.clone();
        let tx = tx.clone();
        std::thread::spawn(move || {
            futures::executor::block_on(async move {
                loop {
                    let request = match kind {
                        0 => server.send_goal.recv().await,
                        1 => server.get_result.recv().await,
                        _ => server.cancel_goal.recv().await,
                    };
                    let event = match (kind, request) {
                        (0, Ok(request)) => ZenohActionServerEvent::Goal(request),
                        (1, Ok(request)) => ZenohActionServerEvent::ResultRequest(request),
                        (_, Ok(request)) => ZenohActionServerEvent::Cancel(request),
                        (_, Err(_)) => break,
                    };
                    if tx.send(event).is_err() {
                        break;
                    }
                }
            });
        });
    }
    if handler_decides {
        spawn_ticker(tx.clone(), || ZenohActionServerEvent::Tick);
    }
    drop(tx);
    let mut goals: GoalSlots<String, ZenohServerGoal> = GoalSlots::new(MAX_CONCURRENT_GOALS);
    // Goals sent to the handler but not answered yet, with
    // the request to answer and the goal id.
    let mut pending: PendingGoals<(
        dora_ros2_bridge::transport::RequestId,
        ros2_client::action::GoalId,
    )> = PendingGoals::default();
    let merged = events.merge_external(Box::pin(rx.into_stream()));
    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::External(ZenohActionServerEvent::Goal(request)) => {
                let decoded = {
                    let _guard = TypeInfoGuard::deserialize(goal_type_info.clone());
                    deserialize_cdr::<SendGoalRequest<BridgeMessage>>(&request.payload)
                };
                let decoded = match decoded {
                    Ok(decoded) => decoded,
                    Err(error) => {
                        // `reject` can fail with RequestExpired/RequestAbsent (e.g. a
                        // peer replaying the same forged attachment); that must not
                        // tear down the bridge, so warn and continue like the reply
                        // paths rather than `?`-propagating out of the loop.
                        if let Err(reject_error) = futures::executor::block_on(
                            server.send_goal.reject(request.id, &error.to_string()),
                        ) {
                            tracing::warn!(
                                "failed to reject Zenoh send-goal request: {reject_error}"
                            );
                        }
                        continue;
                    }
                };
                let key = decoded.goal_id.uuid.to_string();
                let accepted =
                    zenoh_accept_goal(&mut goals, &key, decoded.goal.0.is_some(), &pending);
                if handler_decides
                    && accepted
                    && let Some(data) = decoded.goal.0
                {
                    // The handler decides; answer the client once it has.
                    pending.add(key.clone(), (request.id, decoded.goal_id), Instant::now());
                    node.send_output(
                        "goal".into(),
                        goal_parameters(&key),
                        StructArray::from(data),
                    )?;
                    continue;
                }
                let stamp = reply_send_goal(&server, request.id, accepted)?;
                if accepted && let Some(data) = decoded.goal.0 {
                    goals.insert(
                        key.clone(),
                        ZenohServerGoal::executing(decoded.goal_id, stamp),
                    )?;
                    node.send_output(
                        "goal".into(),
                        goal_parameters(&key),
                        StructArray::from(data),
                    )?;
                    publish_zenoh_status(&server, &goals)?;
                }
            }
            MergedEvent::External(ZenohActionServerEvent::ResultRequest(request)) => {
                let Some(decoded): Option<GetResultRequest> = value_or_warn(
                    deserialize_cdr(&request.payload),
                    "invalid Zenoh action get-result request",
                ) else {
                    if let Err(error) = futures::executor::block_on(
                        server
                            .get_result
                            .reject(request.id, "invalid request payload"),
                    ) {
                        tracing::warn!("failed to reject Zenoh get-result request: {error}");
                    }
                    continue;
                };
                let key = decoded.goal_id.uuid.to_string();
                let delivered = match goals.get_mut(&key) {
                    Some(goal) => match goal.result.as_ref() {
                        Some(response) => {
                            if let Err(error) = futures::executor::block_on(
                                server.get_result.reply(request.id, response),
                            ) {
                                tracing::warn!(
                                    "failed to reply to Zenoh get-result request: {error}"
                                );
                            }
                            true
                        }
                        None => {
                            goal.queue_result_request(request.id);
                            false
                        }
                    },
                    None => {
                        // A normal STATUS_UNKNOWN reply, as rclcpp and the typed
                        // server give: `rmw_zenoh_cpp` drops error replies
                        // unread, so a `reject` would leave the call hanging.
                        if let Err(error) = futures::executor::block_on(
                            server.get_result.reply(request.id, &unknown_goal_response),
                        ) {
                            tracing::warn!(
                                "failed to answer unknown-goal get-result request: {error}"
                            );
                        }
                        false
                    }
                };
                if delivered {
                    // The client has its result; retire the goal so completed goals
                    // don't accumulate in the slot table or the published status.
                    goals.remove(&key);
                    publish_zenoh_status(&server, &goals)?;
                }
            }
            MergedEvent::External(ZenohActionServerEvent::Tick) => {
                expire_pending(
                    &mut pending,
                    &mut node,
                    cancel_output,
                    |_, (request_id, _)| reply_send_goal(&server, request_id, false).map(drop),
                )?;
            }
            MergedEvent::External(ZenohActionServerEvent::Cancel(request)) => {
                let Some(decoded): Option<CancelGoalRequestWire> = value_or_warn(
                    deserialize_cdr(&request.payload),
                    "invalid Zenoh action cancel-goal request",
                ) else {
                    if let Err(error) = futures::executor::block_on(
                        server
                            .cancel_goal
                            .reject(request.id, "invalid request payload"),
                    ) {
                        tracing::warn!("failed to reject Zenoh cancel-goal request: {error}");
                    }
                    continue;
                };
                let (goals_canceling, return_code) = zenoh_cancel(
                    goals.iter_mut().map(|(_, goal)| goal),
                    &decoded.goal_info,
                    cancel_output,
                );
                let response = CancelGoalResponse {
                    return_code,
                    goals_canceling,
                };
                let payload = serialize_cdr(&response)?;
                if let Err(error) =
                    futures::executor::block_on(server.cancel_goal.reply(request.id, &payload))
                {
                    tracing::warn!("failed to reply to Zenoh cancel-goal request: {error}");
                }
                publish_zenoh_status(&server, &goals)?;
                for goal in &response.goals_canceling {
                    send_cancel(&mut node, &goal.goal_id.uuid.to_string());
                }
            }
            MergedEvent::Dora(Event::Input { id, metadata, data }) => {
                let Some(goal_key) =
                    get_string_param(&metadata.parameters, GOAL_ID).map(str::to_owned)
                else {
                    tracing::warn!("action server input `{id}` missing goal_id metadata");
                    continue;
                };
                if id.as_str() == GOAL_RESPONSE_INPUT {
                    let Some((request_id, goal_id)) = pending.decide(&goal_key) else {
                        tracing::warn!("goal_response for goal {goal_key}, which is not pending");
                        continue;
                    };
                    let accepted = handler_accepts(&goal_key, &data);
                    let stamp = reply_send_goal(&server, request_id, accepted)?;
                    if accepted {
                        goals.insert(goal_key, ZenohServerGoal::executing(goal_id, stamp))?;
                        publish_zenoh_status(&server, &goals)?;
                    }
                    continue;
                }
                let Some(goal) = goals.get_mut(&goal_key) else {
                    tracing::warn!("action input for unknown goal {goal_key}");
                    continue;
                };
                match id.as_str() {
                    "feedback" => {
                        let payload = {
                            let _guard = TypeInfoGuard::serialize(feedback_type_info.clone());
                            serialize_cdr(&FeedbackMessage {
                                goal_id: goal.id,
                                feedback: BridgeMessage(Some(data.as_array().to_data())),
                            })
                        };
                        let Some(payload) = value_or_warn(
                            payload,
                            "dropping Zenoh action feedback that cannot be serialized",
                        ) else {
                            continue;
                        };
                        futures::executor::block_on(server.feedback.publish(&payload))?;
                    }
                    "result" => {
                        let status_param = get_string_param(&metadata.parameters, GOAL_STATUS);
                        goal.status = zenoh_result_goal_status(status_param);
                        let response = {
                            let _guard = TypeInfoGuard::serialize(result_type_info.clone());
                            serialize_cdr(&GetResultResponse {
                                status: goal.status,
                                result: BridgeMessage(Some(data.as_array().to_data())),
                            })
                        };
                        // A result the handler sent but that cannot be encoded
                        // still ends the goal, as Aborted with a default result,
                        // so the client is not left waiting for one.
                        let response = match value_or_warn(
                            response,
                            "Zenoh action result cannot be serialized, aborting the goal",
                        ) {
                            Some(response) => response,
                            None => {
                                goal.status = GoalStatusEnum::Aborted;
                                let _guard = TypeInfoGuard::serialize(result_type_info.clone());
                                serialize_cdr(&GetResultResponse {
                                    status: goal.status,
                                    result: default_result_message(),
                                })?
                            }
                        };
                        let waiting = goal.take_result_requests();
                        let delivered = if waiting.is_empty() {
                            goal.result = Some(response);
                            false
                        } else {
                            // Answer every waiter, not just the most recent one.
                            for request_id in waiting {
                                if let Err(error) = futures::executor::block_on(
                                    server.get_result.reply(request_id, &response),
                                ) {
                                    tracing::warn!(
                                        "failed to reply to Zenoh get-result request: {error}"
                                    );
                                }
                            }
                            true
                        };
                        // If any get-result request was already waiting, the result
                        // is delivered now and the goal is retired; otherwise keep it
                        // (with the stored result) until the client polls.
                        if delivered {
                            goals.remove(&goal_key);
                        }
                        publish_zenoh_status(&server, &goals)?;
                    }
                    other => tracing::warn!("unexpected action server input `{other}`"),
                }
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
        }
    }
    // Answer the goals still waiting for the handler, so their clients are
    // not left waiting.
    for (_, (request_id, _)) in pending.drain() {
        reply_send_goal(&server, request_id, false)?;
    }
    Ok(())
}

fn publish_zenoh_status(
    server: &ZenohActionServer,
    goals: &GoalSlots<String, ZenohServerGoal>,
) -> eyre::Result<()> {
    let status = ros2_client::action_msgs::GoalStatusArray {
        status_list: goals
            .iter()
            .map(|(_, goal)| ros2_client::action_msgs::GoalStatus {
                goal_info: ros2_client::action::GoalInfo {
                    goal_id: goal.id,
                    stamp: ros2_client::builtin_interfaces::Time::ZERO,
                },
                status: goal.status,
            })
            .collect(),
    };
    futures::executor::block_on(server.status.publish(&serialize_cdr(&status)?))?;
    Ok(())
}

// ---------------------------------------------------------------------------
// Topic mode (existing)
// ---------------------------------------------------------------------------

fn run_topic_mode(
    config: Ros2BridgeConfig,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let topics = resolve_topics(&config)?;

    let (mut ros_node, _pool, diagnostics, _) = create_ros_node(&config)?;
    // The endpoints live until this function returns.
    let mut watches = Vec::new();

    let mut subscribers: Vec<(String, SubscriptionStream)> = Vec::new();
    let mut publishers: Vec<(
        String,
        TypeInfo<'static>,
        ros2_client::Publisher<TypedValue<'static>>,
    )> = Vec::new();

    for topic_config in &topics {
        let (package, msg_name) = parse_type_str(&topic_config.message_type)?;
        let qos = topic_config
            .qos
            .as_ref()
            .unwrap_or(&config.qos)
            .to_dds_qos();

        let ros_topic = ros_node
            .create_topic(
                &absolute_ros2_name(&topic_config.topic)?,
                ros2_client::MessageTypeName::new(&package, &msg_name),
                &qos,
            )
            .context("failed to create ROS2 topic")?;

        let type_info = TypeInfo {
            package_name: Cow::Owned(package.clone()),
            message_name: Cow::Owned(msg_name.clone()),
            messages: messages.clone(),
        };

        match &topic_config.direction {
            Ros2Direction::Subscribe => {
                let output_id = topic_config.output_port_id();
                let subscription: ros2_client::Subscription<ArrayData> = ros_node
                    .create_subscription(&ros_topic, None)
                    .context("failed to create ROS2 subscription")?;
                watches.push(diagnostics.watch_topic(&ros_topic, Role::Reader, None));
                let deserializer = StructDeserializer::new(Cow::Owned(type_info));
                subscribers.push((
                    output_id,
                    SubscriptionStream {
                        deserializer,
                        subscription,
                    },
                ));
            }
            Ros2Direction::Publish => {
                let input_id = topic_config.input_port_id();
                let publisher = ros_node
                    .create_publisher::<TypedValue<'static>>(&ros_topic, None)
                    .context("failed to create ROS2 publisher")?;
                watches.push(diagnostics.watch_topic(&ros_topic, Role::Writer, None));
                publishers.push((input_id, type_info, publisher));
            }
        }
    }

    let (node, dora_events) = DoraNode::init_from_env()?;

    if subscribers.is_empty() {
        run_publish_only(node, dora_events, publishers, &messages)?;
    } else if subscribers.len() == 1 {
        let (output_id, sub) = subscribers.into_iter().next().unwrap();
        run_single_subscriber(node, dora_events, output_id, sub, publishers, &messages)?;
    } else {
        run_multi_subscriber(node, dora_events, subscribers, publishers, &messages)?;
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// Service mode
// ---------------------------------------------------------------------------

fn run_service_mode(
    config: Ros2BridgeConfig,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let service_name = config
        .service
        .as_ref()
        .context("service name required for service mode")?;
    let service_type = config
        .service_type
        .as_ref()
        .context("service_type required")?;
    let role = config.role.as_ref().context("role required for service")?;
    let (package, type_name) = parse_type_str(service_type)?;

    let req_msg_name = format!("{type_name}_Request");
    let resp_msg_name = format!("{type_name}_Response");

    let request_type_info = TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(req_msg_name.clone()),
        messages: messages.clone(),
    };
    let response_type_info = TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(resp_msg_name.clone()),
        messages: messages.clone(),
    };

    let (mut ros_node, _pool, diagnostics, node_name) = create_ros_node(&config)?;

    let service_qos = bridge_endpoint_qos(&config);
    let service_ros2_name = absolute_ros2_name(service_name)?;
    let is_client = matches!(role, Ros2Role::Client);

    match role {
        Ros2Role::Client => {
            let client = ros_node
                .create_client::<BridgeMessage, BridgeMessage>(
                    dora_ros2_bridge::detect_service_mapping(),
                    &service_ros2_name,
                    &ros2_client::ServiceTypeName::new(&package, &type_name),
                    service_qos.clone(),
                    service_qos.clone(),
                )
                .map_err(|e| eyre!("failed to create service client: {e:?}"))?;
            let _watch = diagnostics.watch_service(
                &node_name,
                &service_ros2_name,
                is_client,
                &service_qos,
                &service_qos,
            );

            // Wait for service availability
            wait_for_service(&client, &ros_node)?;

            run_service_client(
                client,
                service_client_in_flight_limit(&config.qos),
                request_type_info,
                response_type_info,
            )
        }
        Ros2Role::Server => {
            let server = ros_node
                .create_server::<BridgeMessage, BridgeMessage>(
                    dora_ros2_bridge::detect_service_mapping(),
                    &service_ros2_name,
                    &ros2_client::ServiceTypeName::new(&package, &type_name),
                    service_qos.clone(),
                    service_qos.clone(),
                )
                .map_err(|e| eyre!("failed to create service server: {e:?}"))?;
            let _watch = diagnostics.watch_service(
                &node_name,
                &service_ros2_name,
                is_client,
                &service_qos,
                &service_qos,
            );

            run_service_server(server, request_type_info, response_type_info)
        }
    }
}

/// Timeout for service responses (30 seconds).
const SERVICE_RESPONSE_TIMEOUT: Duration = Duration::from_secs(30);

/// Timeout for action goal sends (30 seconds).
const ACTION_GOAL_TIMEOUT: Duration = Duration::from_secs(30);

/// Timeout for action result retrieval (5 minutes; used as an inactivity timeout
/// on the DDS action client and as a send timeout on the action server).
const ACTION_RESULT_TIMEOUT: Duration = Duration::from_secs(300);

fn run_service_client(
    client: ros2_client::Client<BridgeMessage, BridgeMessage>,
    limit: usize,
    request_type_info: TypeInfo<'static>,
    response_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    let (mut node, dora_events) = DoraNode::init_from_env()?;
    let calls =
        service_client::DdsServiceCalls::new(client, request_type_info, response_type_info)?;

    // A failed or unanswered call fails only this request, as on the Zenoh
    // transport: one slow or absent ROS2 server must not tear down the whole
    // bridge node.
    futures::executor::block_on(service_client::drive_service_calls(
        service_client::requests(dora_events),
        limit,
        SERVICE_RESPONSE_TIMEOUT,
        |data| calls.call(data.to_data()),
        |parameters, outcome| {
            // `None`: the server stopped answering and the call was given up.
            let outcome =
                outcome.unwrap_or(Err(DdsCallFailure::TimedOut(SERVICE_RESPONSE_TIMEOUT)));
            let Some(response) = dds_call_or_warn(outcome, "ROS2 service call failed")? else {
                return Ok(());
            };
            match response.0 {
                Some(data) => {
                    node.send_output("response".into(), parameters, StructArray::from(data))?
                }
                None => tracing::warn!("service response contained no data"),
            }
            Ok(())
        },
    ))
}

fn run_service_server(
    server: ros2_client::Server<BridgeMessage, BridgeMessage>,
    request_type_info: TypeInfo<'static>,
    response_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    let (mut node, dora_events) = DoraNode::init_from_env()?;

    // receive_request_stream() borrows &server immutably;
    // async_send_response() also takes &self. Both are shared borrows, so
    // they can coexist in the same scope.
    let _deser_guard = TypeInfoGuard::deserialize(request_type_info);
    let request_stream = server.receive_request_stream().filter_map(|result| async {
        match result {
            Ok((req_id, msg)) => msg.0.map(|data| (req_id, data)),
            Err(e) => {
                tracing::warn!("ROS2 service request error: {e:?}");
                None
            }
        }
    });
    let merged = dora_events.merge_external(Box::pin(request_stream));

    // Map from request_id -> (ROS2 RmwRequestId, insertion time).
    // Handler responses carry the request_id in metadata, allowing out-of-order replies.
    // Stale entries are evicted after SERVICE_RESPONSE_TIMEOUT.
    let mut pending_requests: HashMap<
        String,
        (ros2_client::service::RmwRequestId, std::time::Instant),
    > = HashMap::new();
    let mut oldest_insert: Option<std::time::Instant> = None;

    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input {
                id: _,
                metadata,
                data,
            }) => {
                let rid = get_string_param(&metadata.parameters, REQUEST_ID);
                if let Some(rid) = rid {
                    if let Some((rmw_id, _)) = pending_requests.remove(rid) {
                        let array_data = data.as_array().to_data();
                        let _ser_guard = TypeInfoGuard::serialize(response_type_info.clone());
                        dds_call_or_warn(
                            futures::executor::block_on(
                                server.async_send_response(rmw_id, BridgeMessage(Some(array_data))),
                            )
                            .map_err(DdsCallFailure::Write),
                            "failed to send ROS2 service response",
                        )?;
                    } else {
                        tracing::warn!(
                            "response has request_id={rid} but no matching pending request"
                        );
                    }
                } else {
                    tracing::warn!("response input missing request_id metadata parameter");
                }
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External((rmw_id, data)) => {
                // Evict stale entries that never received a response.
                // Skip the O(n) scan when no entry could have expired yet.
                let now = std::time::Instant::now();
                if oldest_insert.is_some_and(|t| now.duration_since(t) >= SERVICE_RESPONSE_TIMEOUT)
                {
                    pending_requests.retain(|id, (_, t)| {
                        let keep = now.duration_since(*t) < SERVICE_RESPONSE_TIMEOUT;
                        if !keep {
                            tracing::warn!("evicting timed-out pending request {id}");
                        }
                        keep
                    });
                    oldest_insert = pending_requests.values().map(|(_, t)| *t).min();
                }

                if pending_requests.len() >= MAX_PENDING_REQUESTS {
                    tracing::warn!(
                        "pending requests queue full ({MAX_PENDING_REQUESTS}), dropping request"
                    );
                    continue;
                }
                let request_id = DoraNode::new_request_id();
                if oldest_insert.is_none() {
                    oldest_insert = Some(now);
                }
                pending_requests.insert(request_id.clone(), (rmw_id, now));
                let mut params = dora_message::metadata::MetadataParameters::default();
                params.insert(REQUEST_ID.to_string(), Parameter::String(request_id));
                node.send_output("request".into(), params, StructArray::from(data))?;
            }
        }
    }

    Ok(())
}

// ---------------------------------------------------------------------------
// Action mode
// ---------------------------------------------------------------------------

fn run_action_mode(
    config: Ros2BridgeConfig,
    messages: Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let action_name = config
        .action
        .as_ref()
        .context("action name required for action mode")?;
    let action_type = config
        .action_type
        .as_ref()
        .context("action_type required")?;
    let role = config.role.as_ref().context("role required for action")?;
    let (package, type_name) = parse_type_str(action_type)?;

    let make_type_info = |suffix: &str| TypeInfo {
        package_name: Cow::Owned(package.clone()),
        message_name: Cow::Owned(format!("{type_name}_{suffix}")),
        messages: messages.clone(),
    };
    let goal_type_info = make_type_info("Goal");
    let result_type_info = make_type_info("Result");
    let feedback_type_info = make_type_info("Feedback");

    let (mut ros_node, _pool, diagnostics, node_name) = create_ros_node(&config)?;
    let qos = bridge_endpoint_qos(&config);
    let status_qos = action_status_qos(&config.qos);
    let action_ros2_name = absolute_ros2_name(action_name)?;
    let action_type_name = ros2_client::ActionTypeName::new(&package, &type_name);

    match role {
        Ros2Role::Client => {
            // Not `Clone`: built once for ros2-client and once for the diagnostics.
            let action_qos = || ros2_client::action::ActionClientQosPolicies {
                goal_service: qos.clone(),
                result_service: qos.clone(),
                cancel_service: qos.clone(),
                feedback_subscription: qos.clone(),
                status_subscription: status_qos.clone(),
            };

            let client = ros_node
                .create_action_client::<BridgeMessage, BridgeMessage, BridgeMessage>(
                    dora_ros2_bridge::detect_service_mapping(),
                    &action_ros2_name,
                    &action_type_name,
                    action_qos(),
                )
                .map_err(|e| eyre!("failed to create action client: {e:?}"))?;
            let _watch =
                diagnostics.watch_action_client(&node_name, &action_ros2_name, &action_qos());

            tracing::info!("action client created, waiting for goals from Dora inputs");

            run_action_client(
                client,
                &ros_node,
                &action_ros2_name,
                goal_type_info,
                result_type_info,
                feedback_type_info,
            )
        }
        Ros2Role::Server => {
            // Not `Clone`: built once for ros2-client and once for the diagnostics.
            let action_qos = || ros2_client::action::ActionServerQosPolicies {
                goal_service: qos.clone(),
                result_service: qos.clone(),
                cancel_service: qos.clone(),
                feedback_publisher: qos.clone(),
                status_publisher: status_qos.clone(),
            };

            let server = ros_node
                .create_action_server::<BridgeMessage, BridgeMessage, BridgeMessage>(
                    dora_ros2_bridge::detect_service_mapping(),
                    &action_ros2_name,
                    &action_type_name,
                    action_qos(),
                )
                .map_err(|e| eyre!("failed to create action server: {e:?}"))?;
            let _watch =
                diagnostics.watch_action_server(&node_name, &action_ros2_name, &action_qos());

            let async_server = ros2_client::action::AsyncActionServer::new(server);
            tracing::info!("action server created, waiting for goals from ROS2 clients");

            run_action_server(
                async_server,
                goal_type_info,
                result_type_info,
                feedback_type_info,
            )
        }
    }
}

fn run_action_client(
    client: ros2_client::action::ActionClient<BridgeMessage, BridgeMessage, BridgeMessage>,
    ros_node: &ros2_client::Node,
    action_name: &ros2_client::Name,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    let (mut node, dora_events) = DoraNode::init_from_env()?;
    let client = Arc::new(client);
    let goal_limit = ConcurrentGoalLimit::new(MAX_CONCURRENT_GOALS);

    // Channel for feedback and result from background threads.
    // Bounded at 2 * MAX_CONCURRENT_GOALS to provide backpressure — if the main
    // loop can't keep up, background threads will block rather than consume
    // unbounded memory. `tx` is cloned per-task; when the loop breaks on Stop,
    // background threads detect the closed channel and exit.
    let (tx, rx) = flume::bounded::<ActionEvent>(MAX_CONCURRENT_GOALS * 2);

    struct ActiveDdsGoal {
        caller_goal_id: String,
        activity: Arc<ActivityTracker>,
    }

    let active_goals: Arc<
        std::sync::Mutex<std::collections::BTreeMap<ros2_client::action::GoalId, ActiveDdsGoal>>,
    > = Arc::new(std::sync::Mutex::new(std::collections::BTreeMap::new()));

    // Single shared feedback reader thread: `feedback_subscription()` is a
    // shared DDS DataReader, so spawning one reader per goal would cause
    // earlier threads (which never exit) to steal samples from newer goals.
    let feedback_tx = tx.clone();
    let fb_type_info = feedback_type_info;
    let fb_client = client.clone();
    let active_goals_fb = active_goals.clone();
    std::thread::spawn(move || {
        let _guard = TypeInfoGuard::deserialize(fb_type_info);
        let stream = fb_client.feedback_subscription().async_stream();
        futures::pin_mut!(stream);
        futures::executor::block_on(async {
            while let Some(item) = stream.next().await {
                match item {
                    Ok((ros2_client::action::FeedbackMessage { goal_id, feedback }, _)) => {
                        let target = active_goals_fb.lock().ok().and_then(|g| {
                            g.get(&goal_id)
                                .map(|entry| (entry.caller_goal_id.clone(), entry.activity.clone()))
                        });
                        let Some((caller_goal_id, activity)) = target else {
                            continue;
                        };
                        activity.touch();
                        if let Some(data) = feedback.0 {
                            if feedback_tx
                                .send(ActionEvent::Feedback {
                                    goal_id: caller_goal_id,
                                    data,
                                })
                                .is_err()
                            {
                                break;
                            }
                        } else {
                            tracing::warn!("action feedback contained no data");
                        }
                    }
                    Err(e) => {
                        tracing::warn!("action feedback error: {e:?}");
                    }
                }
            }
        });
    });

    let rx_stream = rx.into_stream();
    let merged = dora_events.merge_external(Box::pin(rx_stream));
    let mut waited_for_server = false;

    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input {
                id: _,
                metadata,
                data,
            }) => {
                // Before the first goal, wait for the server, on both sides of
                // every match, so the goal is neither dropped nor its response
                // lost (#4213). The node is registered by now, so the dataflow
                // is not held up. Without a server the client still runs, as
                // before: each goal then times out (ACTION_GOAL_TIMEOUT).
                if !waited_for_server {
                    waited_for_server = true;
                    let ready = futures::executor::block_on(dds::wait_until_ready(
                        dds::SERVER_WAIT_TRIES,
                        dds::SERVER_WAIT_PERIOD,
                        || client.wait_for_action_server(ros_node),
                    ));
                    if !ready {
                        tracing::warn!(
                            "action server `{action_name}` not available after {} s; goals \
                             will time out until it is",
                            dds::SERVER_WAIT_TRIES as u64 * dds::SERVER_WAIT_PERIOD.as_secs()
                        );
                    }
                }

                // Cap concurrent in-flight goals
                let permit = match goal_limit.try_acquire() {
                    Ok(permit) => permit,
                    Err(_) => {
                        tracing::warn!(
                            "max concurrent goals ({MAX_CONCURRENT_GOALS}) reached, dropping goal"
                        );
                        let fallback_id = ros2_client::action::GoalId::new_random();
                        let dropped_goal_id =
                            resolve_action_goal_id(&metadata.parameters, &fallback_id);
                        emit_aborted_result(
                            &mut node,
                            &dropped_goal_id,
                            "DDS goal dropped at concurrency limit",
                        );
                        continue;
                    }
                };

                let array_data = data.as_array().to_data();

                let goal_id = ros2_client::action::GoalId::new_random();
                let caller_goal_id = resolve_action_goal_id(&metadata.parameters, &goal_id);
                let activity = Arc::new(ActivityTracker::new());

                // Register before send_goal so early feedback arriving before the
                // response still resets the inactivity timer and carries caller_goal_id.
                if let Ok(mut g) = active_goals.lock() {
                    g.insert(
                        goal_id,
                        ActiveDdsGoal {
                            caller_goal_id: caller_goal_id.clone(),
                            activity: activity.clone(),
                        },
                    );
                }

                // Send goal with timeout (guard clears thread-local on drop)
                let serialize_guard = TypeInfoGuard::serialize(goal_type_info.clone());
                // As for service calls, a goal the server does not answer in
                // time fails only that goal, not the whole action bridge.
                let send_result = futures::executor::block_on(async {
                    let send = client.goal_client().async_call_service(
                        ros2_client::action::SendGoalRequest {
                            goal_id,
                            goal: BridgeMessage(Some(array_data)),
                        },
                    );
                    futures::pin_mut!(send);
                    let timeout = futures_timer::Delay::new(ACTION_GOAL_TIMEOUT);
                    match futures::future::select(send, timeout).await {
                        futures::future::Either::Left((result, _)) => {
                            result.map_err(DdsCallFailure::from)
                        }
                        futures::future::Either::Right(_) => {
                            Err(DdsCallFailure::TimedOut(ACTION_GOAL_TIMEOUT))
                        }
                    }
                });
                drop(serialize_guard);
                let timed_out = matches!(send_result, Err(DdsCallFailure::TimedOut(_)));
                let Some(send_goal_response) =
                    dds_call_or_warn(send_result, "failed to send ROS2 action goal")?
                else {
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&goal_id);
                    }
                    if timed_out {
                        // Best-effort cancel: a send-goal timeout does not guarantee the
                        // server never accepted the goal.
                        futures::executor::block_on(async {
                            let cancel = client.async_cancel_goal(
                                goal_id,
                                ros2_client::builtin_interfaces::Time::ZERO,
                            );
                            futures::pin_mut!(cancel);
                            let cancel_timeout = futures_timer::Delay::new(Duration::from_secs(5));
                            let _ = futures::future::select(cancel, cancel_timeout).await;
                        });
                    }
                    // Emit directly via node.send_output (avoids deadlock on bounded tx).
                    emit_aborted_result(&mut node, &caller_goal_id, "DDS send-goal failure");
                    continue;
                };

                if !send_goal_response.accepted {
                    if let Ok(mut g) = active_goals.lock() {
                        g.remove(&goal_id);
                    }
                    tracing::warn!("action goal was rejected by server");
                    emit_aborted_result(&mut node, &caller_goal_id, "rejected DDS goal");
                    continue;
                }

                // Spawn result reader thread
                let result_tx = tx.clone();
                let res_type_info = result_type_info.clone();
                let client_ref = client.clone();
                let res_goal_id = caller_goal_id;
                let active_goals_res = active_goals.clone();
                std::thread::spawn(move || {
                    let _permit = permit;
                    struct ActiveDdsGoalGuard {
                        goals: Arc<
                            std::sync::Mutex<
                                std::collections::BTreeMap<
                                    ros2_client::action::GoalId,
                                    ActiveDdsGoal,
                                >,
                            >,
                        >,
                        id: ros2_client::action::GoalId,
                    }
                    impl Drop for ActiveDdsGoalGuard {
                        fn drop(&mut self) {
                            if let Ok(mut g) = self.goals.lock() {
                                g.remove(&self.id);
                            }
                        }
                    }
                    let _active_guard = ActiveDdsGoalGuard {
                        goals: active_goals_res,
                        id: goal_id,
                    };
                    let _guard = TypeInfoGuard::deserialize(res_type_info);
                    match futures::executor::block_on(wait_with_inactivity_timeout(
                        client_ref.async_request_result(goal_id),
                        &activity,
                        ACTION_RESULT_TIMEOUT,
                    )) {
                        Some(Ok((status, msg))) => {
                            let status = goal_status_to_str(status);
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status,
                                data: msg.0,
                            });
                        }
                        Some(Err(e)) => {
                            tracing::warn!("action result error: {e:?}");
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status: GOAL_STATUS_ABORTED,
                                data: None,
                            });
                        }
                        None => {
                            tracing::warn!(
                                "action result timed out after {:?} of inactivity",
                                ACTION_RESULT_TIMEOUT
                            );
                            let _ = result_tx.send(ActionEvent::Result {
                                goal_id: res_goal_id,
                                status: GOAL_STATUS_ABORTED,
                                data: None,
                            });
                        }
                    }
                });
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External(action_event) => match action_event {
                ActionEvent::Feedback { goal_id, data } => {
                    node.send_output(
                        "feedback".into(),
                        goal_parameters(&goal_id),
                        StructArray::from(data),
                    )?;
                }
                ActionEvent::Result {
                    goal_id,
                    status,
                    data,
                } => match data {
                    Some(data) => {
                        node.send_output(
                            "result".into(),
                            action_result_parameters(&goal_id, status),
                            StructArray::from(data),
                        )?;
                    }
                    None => {
                        node.send_output(
                            "result".into(),
                            action_result_parameters(&goal_id, status),
                            arrow::array::NullArray::new(0),
                        )?;
                    }
                },
            },
        }
    }

    Ok(())
}

enum ActionEvent {
    Feedback {
        goal_id: String,
        data: ArrayData,
    },
    Result {
        goal_id: String,
        status: &'static str,
        data: Option<ArrayData>,
    },
}

enum ServerEvent {
    NewGoal {
        goal_id: String,
        handle: ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
        data: ArrayData,
    },
    /// Goal accepted but contained no data; main loop should send Aborted.
    AbortGoal {
        goal_id: String,
        handle: ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
    },
    /// A ROS2 client asks to cancel goals.
    Cancel(ros2_client::action::CancelHandle),
    /// A goal is about to be accepted: sent before the client learns it is,
    /// so that its cancel requests come after this.
    Pending(String),
    /// A pending goal failed to start and will not reach the main loop.
    Dropped(String),
    /// With a [`GOAL_RESPONSE_INPUT`]: a new goal for the handler to accept or reject.
    GoalRequest {
        handle: ros2_client::action::NewGoalHandle<BridgeMessage>,
        data: Option<ArrayData>,
    },
    /// Time to reject the goals the handler has not answered in time.
    Tick,
}

fn run_action_server(
    server: ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    goal_type_info: TypeInfo<'static>,
    result_type_info: TypeInfo<'static>,
    feedback_type_info: TypeInfo<'static>,
) -> eyre::Result<()> {
    let (mut node, dora_events) = DoraNode::init_from_env()?;
    let cancel_output = declares_cancel_output(&node);
    let handler_decides = declares_goal_response_input(&node);
    let server = Arc::new(server);

    // Map goal_id -> ExecutingGoalHandle for dispatching feedback/result
    let mut executing_goals: GoalSlots<
        String,
        ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
    > = GoalSlots::new(MAX_CONCURRENT_GOALS);

    // Channel for new goals from the background receive thread.
    // Bounded to provide backpressure: if the main loop can't keep up,
    // the receive thread will block.
    let (tx, rx) = flume::bounded::<ServerEvent>(MAX_CONCURRENT_GOALS * 2);
    let cancel_tx = tx.clone();
    if handler_decides {
        spawn_ticker(tx.clone(), || ServerEvent::Tick);
    }

    // Background thread: receive goals from ROS2 clients, auto-accept and
    // start executing, then forward to the main loop.
    let server_ref = server.clone();
    std::thread::spawn(move || {
        let _deser_guard = TypeInfoGuard::deserialize(goal_type_info);
        futures::executor::block_on(async {
            loop {
                let new_goal_handle = match server_ref.receive_new_goal().await {
                    Ok(h) => h,
                    Err(e) => {
                        tracing::warn!("failed to receive new goal: {e:?}");
                        continue;
                    }
                };

                let goal_data = server_ref.get_new_goal(new_goal_handle.clone());
                if handler_decides {
                    // The main loop accepts or rejects it once the handler
                    // has decided.
                    let request = ServerEvent::GoalRequest {
                        handle: new_goal_handle,
                        data: goal_data.and_then(|goal| goal.0),
                    };
                    if tx.send(request).is_err() {
                        break;
                    }
                    continue;
                }
                let pending_id = new_goal_handle.goal_id().uuid.to_string();
                if tx.send(ServerEvent::Pending(pending_id.clone())).is_err() {
                    break;
                }

                let executing = match accept_and_start(&server_ref, new_goal_handle).await {
                    Ok(h) => h,
                    Err(e) => {
                        tracing::warn!("failed to accept goal {pending_id}: {e:?}");
                        let _ = tx.send(ServerEvent::Dropped(pending_id));
                        continue;
                    }
                };

                let goal_id = executing.goal_id().uuid.to_string();

                let data = match goal_data {
                    Some(BridgeMessage(Some(d))) => d,
                    _ => {
                        tracing::warn!("goal {goal_id} contained no data, aborting");
                        let _ = tx.send(ServerEvent::AbortGoal {
                            goal_id,
                            handle: executing,
                        });
                        continue;
                    }
                };

                if tx
                    .send(ServerEvent::NewGoal {
                        goal_id,
                        handle: executing,
                        data,
                    })
                    .is_err()
                {
                    break;
                }
            }
        });
    });

    // Background thread: receive cancel requests and pass them to the main
    // loop, which knows which goals the handler runs.
    let server_ref = server.clone();
    std::thread::spawn(move || {
        futures::executor::block_on(async {
            loop {
                match server_ref.receive_cancel_request().await {
                    Ok(handle) => {
                        if cancel_tx.send(ServerEvent::Cancel(handle)).is_err() {
                            break;
                        }
                    }
                    Err(e) => tracing::warn!("failed to receive cancel request: {e:?}"),
                }
            }
        });
    });

    let mut cancels = DdsCancels::new(cancel_output);
    // Goals sent to the handler but not answered yet.
    let mut pending: PendingGoals<ros2_client::action::NewGoalHandle<BridgeMessage>> =
        PendingGoals::default();

    let rx_stream = rx.into_stream();
    let merged = dora_events.merge_external(Box::pin(rx_stream));

    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input { id, metadata, data }) => {
                let goal_id = match get_string_param(&metadata.parameters, GOAL_ID) {
                    Some(s) => s.to_owned(),
                    None => {
                        tracing::warn!("action server input `{id}` missing goal_id in metadata");
                        continue;
                    }
                };

                match id.as_str() {
                    GOAL_RESPONSE_INPUT => {
                        let Some(handle) = pending.decide(&goal_id) else {
                            tracing::warn!(
                                "goal_response for goal {goal_id}, which is not pending"
                            );
                            continue;
                        };
                        if handler_accepts(&goal_id, &data) {
                            match start_accepted_goal(&server, handle, &goal_id) {
                                Some(executing) => {
                                    executing_goals.insert(goal_id, executing)?;
                                }
                                // The handler accepted a goal that will not run.
                                None if cancel_output => send_cancel(&mut node, &goal_id),
                                None => {}
                            }
                        } else {
                            reject_new_goal(&server, handle, &goal_id);
                        }
                    }
                    "feedback" => {
                        if let Some(handle) = executing_goals.get(&goal_id) {
                            let handle = handle.clone();
                            let array_data = data.as_array().to_data();
                            let _guard = TypeInfoGuard::serialize(feedback_type_info.clone());
                            if let Err(e) = futures::executor::block_on(
                                server.publish_feedback(handle, BridgeMessage(Some(array_data))),
                            ) {
                                tracing::warn!(
                                    "failed to publish feedback for goal {goal_id}: {e:?}"
                                );
                            }
                        } else {
                            tracing::warn!("feedback for unknown goal_id: {goal_id}");
                        }
                    }
                    "result" => {
                        if let Some(handle) = executing_goals.remove(&goal_id) {
                            cancels.goal_ended(&goal_id);
                            let array_data = data.as_array().to_data();
                            let status = match get_string_param(&metadata.parameters, GOAL_STATUS) {
                                Some(s) => match s {
                                    GOAL_STATUS_SUCCEEDED => {
                                        ros2_client::action::GoalEndStatus::Succeeded
                                    }
                                    GOAL_STATUS_ABORTED => {
                                        ros2_client::action::GoalEndStatus::Aborted
                                    }
                                    GOAL_STATUS_CANCELED => {
                                        ros2_client::action::GoalEndStatus::Canceled
                                    }
                                    other => {
                                        tracing::warn!(
                                            "unknown goal_status `{other}` for goal {goal_id}, \
                                             defaulting to Aborted"
                                        );
                                        ros2_client::action::GoalEndStatus::Aborted
                                    }
                                },
                                None => ros2_client::action::GoalEndStatus::Succeeded,
                            };
                            let _guard = TypeInfoGuard::serialize(result_type_info.clone());
                            let (status, result) = sendable_result_or_abort(
                                status,
                                BridgeMessage(Some(array_data)),
                                &goal_id,
                            );
                            let send_result = server.send_result_response(handle, status, result);
                            let result = block_on_result_timeout(send_result);
                            match result {
                                Some(Err(e)) => {
                                    tracing::warn!(
                                        "failed to send result for goal {goal_id}: {e:?}"
                                    );
                                }
                                None => {
                                    tracing::warn!("result response timed out for goal {goal_id}");
                                }
                                _ => {}
                            }
                        } else {
                            tracing::warn!("result for unknown goal_id: {goal_id}");
                        }
                    }
                    other => {
                        tracing::warn!("unexpected input `{other}` on action server");
                    }
                }
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External(server_event) => {
                // The pending goal that reached the handler or was dropped, if any.
                let settled = match server_event {
                    ServerEvent::GoalRequest { handle, data } => {
                        let goal_id = handle.goal_id().uuid.to_string();
                        let room = executing_goals.len() + pending.len() < MAX_CONCURRENT_GOALS;
                        match data {
                            // No duplicate-id check: ros2-client drops a new goal
                            // whose id it already tracks, so none reaches here.
                            Some(data) if room => {
                                if let Err(e) = node.send_output(
                                    "goal".into(),
                                    goal_parameters(&goal_id),
                                    StructArray::from(data),
                                ) {
                                    tracing::warn!("failed to send goal {goal_id} to handler: {e}");
                                    reject_new_goal(&server, handle, &goal_id);
                                } else {
                                    pending.add(goal_id, handle, Instant::now());
                                }
                            }
                            _ => {
                                tracing::warn!(
                                    "rejecting goal {goal_id}: it has no data, or \
                                     {MAX_CONCURRENT_GOALS} goals are running or pending"
                                );
                                reject_new_goal(&server, handle, &goal_id);
                            }
                        }
                        None
                    }
                    ServerEvent::Tick => {
                        expire_pending(
                            &mut pending,
                            &mut node,
                            cancel_output,
                            |goal_id, handle| {
                                reject_new_goal(&server, handle, goal_id);
                                Ok(())
                            },
                        )?;
                        None
                    }
                    ServerEvent::Pending(goal_id) => {
                        cancels.goal_pending(&goal_id);
                        None
                    }
                    ServerEvent::Dropped(goal_id) => Some(goal_id),
                    ServerEvent::AbortGoal { goal_id, handle } => {
                        abort_executing_goal(&server, &result_type_info, handle, &goal_id);
                        Some(goal_id)
                    }
                    ServerEvent::Cancel(handle) => {
                        let goals = handle.goals().collect();
                        if let Some(answer) = cancels
                            .request(handle, goals, |goal| executing_goals.contains_key(goal))
                        {
                            answer_cancel(&server, &mut node, answer);
                        }
                        None
                    }
                    ServerEvent::NewGoal {
                        goal_id,
                        handle,
                        data,
                    } => {
                        if executing_goals.len() >= MAX_CONCURRENT_GOALS {
                            tracing::warn!(
                                "max concurrent goals ({MAX_CONCURRENT_GOALS}) reached, \
                                 aborting goal {goal_id}"
                            );
                            abort_executing_goal(&server, &result_type_info, handle, &goal_id);
                        } else if let Err(e) = node.send_output(
                            "goal".into(),
                            goal_parameters(&goal_id),
                            StructArray::from(data),
                        ) {
                            tracing::warn!("failed to send goal {goal_id} to handler: {e}");
                            abort_executing_goal(&server, &result_type_info, handle, &goal_id);
                        } else {
                            executing_goals.insert(goal_id.clone(), handle)?;
                        }
                        Some(goal_id)
                    }
                };
                // Answer the cancel requests that waited for it.
                if let Some(goal_id) = settled {
                    for answer in
                        cancels.goal_settled(&goal_id, |goal| executing_goals.contains_key(goal))
                    {
                        answer_cancel(&server, &mut node, answer);
                    }
                }
            }
        }
    }

    // Answer the goals still waiting for the handler, so their clients are
    // not left waiting.
    for (goal_id, handle) in pending.drain() {
        reject_new_goal(&server, handle, &goal_id);
    }
    Ok(())
}

/// Reject a DDS goal that the handler did not accept.
fn reject_new_goal(
    server: &ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    handle: ros2_client::action::NewGoalHandle<BridgeMessage>,
    goal_id: &str,
) {
    if let Err(e) = futures::executor::block_on(server.reject_goal(handle)) {
        tracing::warn!("failed to reject goal {goal_id}: {e:?}");
    }
}

/// Accept a new DDS goal and start executing it.
async fn accept_and_start(
    server: &ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    handle: ros2_client::action::NewGoalHandle<BridgeMessage>,
) -> Result<
    ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
    ros2_client::action::GoalError<()>,
> {
    let accepted = server.accept_goal(handle).await?;
    server.start_executing_goal(accepted).await
}

/// Accept a DDS goal that the handler accepted and start executing it.
fn start_accepted_goal(
    server: &ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    handle: ros2_client::action::NewGoalHandle<BridgeMessage>,
    goal_id: &str,
) -> Option<ros2_client::action::ExecutingGoalHandle<BridgeMessage>> {
    futures::executor::block_on(accept_and_start(server, handle))
        .inspect_err(|e| tracing::warn!("failed to accept goal {goal_id}: {e:?}"))
        .ok()
}

/// Answer a DDS cancel request and tell the handler about each goal it
/// cancels. An empty list answers the client with Rejected.
fn answer_cancel(
    server: &ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    node: &mut DoraNode,
    (handle, goals): CancelAnswer<ros2_client::action::CancelHandle>,
) {
    if let Err(e) = futures::executor::block_on(
        server.respond_to_cancel_requests(&handle, goals.iter().copied()),
    ) {
        tracing::warn!("failed to answer a cancel request: {e:?}");
    }
    for goal in &goals {
        send_cancel(node, &goal.uuid.to_string());
    }
}

/// Send an Aborted result response for an executing goal so the ROS2 client
/// doesn't hang indefinitely.
fn abort_executing_goal(
    server: &ros2_client::action::AsyncActionServer<BridgeMessage, BridgeMessage, BridgeMessage>,
    result_type_info: &TypeInfo<'static>,
    handle: ros2_client::action::ExecutingGoalHandle<BridgeMessage>,
    goal_id: &str,
) {
    let _guard = TypeInfoGuard::serialize(result_type_info.clone());
    let send = server.send_result_response(
        handle,
        ros2_client::action::GoalEndStatus::Aborted,
        default_result_message(),
    );
    // `send_result_response` first waits for the client's GetResult
    // request, so bound it like the regular result path: a client that never
    // asks must not wedge this event loop forever.
    match block_on_result_timeout(send) {
        Some(Err(e)) => tracing::warn!("failed to send abort for goal {goal_id}: {e:?}"),
        None => tracing::warn!("abort result response timed out for goal {goal_id}"),
        Some(Ok(())) => {}
    }
}

/// The end status and result to send for a goal the handler finished.
///
/// A result that cannot be serialized ends the goal as Aborted with
/// [`default_result_message`] instead, as on the Zenoh path. Sending it as is
/// would fail inside `send_result_response` after ros2-client has already
/// marked the goal terminal, so the client would never get any result
/// (dora-rs/dora#3813). Must run under the result type's `TypeInfoGuard`.
fn sendable_result_or_abort(
    status: ros2_client::action::GoalEndStatus,
    result: BridgeMessage,
    goal_id: &str,
) -> (ros2_client::action::GoalEndStatus, BridgeMessage) {
    match serialize_cdr(&result) {
        Ok(_) => (status, result),
        Err(e) => {
            tracing::warn!(
                "action result for goal {goal_id} cannot be serialized, aborting the goal: {e}"
            );
            (
                ros2_client::action::GoalEndStatus::Aborted,
                default_result_message(),
            )
        }
    }
}

/// Block on an action-server result send, giving up after
/// [`ACTION_RESULT_TIMEOUT`] (`None`).
fn block_on_result_timeout<F: std::future::Future>(send: F) -> Option<F::Output> {
    futures::executor::block_on(async {
        futures::pin_mut!(send);
        let timeout = futures_timer::Delay::new(ACTION_RESULT_TIMEOUT);
        match futures::future::select(send, timeout).await {
            futures::future::Either::Left((r, _)) => Some(r),
            futures::future::Either::Right(_) => None,
        }
    })
}

/// Tracks the last-activity timestamp for an in-flight action goal so that
/// [`wait_with_inactivity_timeout`] only times out after `timeout` elapses
/// with no recorded activity (e.g. feedback messages).
struct ActivityTracker {
    origin: std::time::Instant,
    last_activity_ms: std::sync::atomic::AtomicU64,
}

impl ActivityTracker {
    fn new() -> Self {
        Self {
            origin: std::time::Instant::now(),
            last_activity_ms: std::sync::atomic::AtomicU64::new(0),
        }
    }

    fn touch(&self) {
        let elapsed_ms = self.origin.elapsed().as_millis().min(u64::MAX as u128) as u64;
        self.last_activity_ms
            .store(elapsed_ms, std::sync::atomic::Ordering::Release);
    }

    fn idle_duration(&self) -> Duration {
        let last_ms = self
            .last_activity_ms
            .load(std::sync::atomic::Ordering::Acquire);
        let now_ms = self.origin.elapsed().as_millis().min(u64::MAX as u128) as u64;
        Duration::from_millis(now_ms.saturating_sub(last_ms))
    }
}

/// Awaits `future` until it resolves or `timeout` elapses without any
/// [`ActivityTracker::touch`] calls. Returns `None` on inactivity timeout.
async fn wait_with_inactivity_timeout<F: std::future::Future>(
    future: F,
    activity: &ActivityTracker,
    timeout: Duration,
) -> Option<F::Output> {
    futures::pin_mut!(future);
    loop {
        let remaining = timeout.checked_sub(activity.idle_duration())?;
        let delay = futures_timer::Delay::new(remaining);
        match futures::future::select(future.as_mut(), delay).await {
            futures::future::Either::Left((output, _)) => return Some(output),
            futures::future::Either::Right(_) => {
                if activity.idle_duration() >= timeout {
                    return None;
                }
            }
        }
    }
}

/// The Zenoh `GetResult` reply for a goal the server doesn't know:
/// `STATUS_UNKNOWN` with a default result, as rclcpp answers. Not an error
/// reply, which `rmw_zenoh_cpp` drops unread, leaving the client's call
/// hanging (#4244). Must run under the result type's `TypeInfoGuard`.
fn unknown_goal_result_response() -> eyre::Result<Vec<u8>> {
    serialize_cdr(&ros2_client::action::GetResultResponse {
        status: ros2_client::action::GoalStatusEnum::Unknown,
        result: default_result_message(),
    })
}

/// A result message with every field at its ROS2 default, for goals the
/// bridge ends itself (aborted) without a result from the handler.
///
/// It must carry a value: `BridgeMessage(None)` cannot be serialized, so an
/// abort sent with it failed after ros2-client had already marked the goal
/// Aborted, and the client never received any result. A one-row struct
/// without columns serializes every member as its default.
fn default_result_message() -> BridgeMessage {
    BridgeMessage(Some(arrow::array::Array::into_data(
        arrow::array::StructArray::new_empty_fields(1, None),
    )))
}

// ---------------------------------------------------------------------------
// Topic event loops (existing)
// ---------------------------------------------------------------------------

fn run_publish_only(
    _node: DoraNode,
    dora_events: dora_node_api::EventStream,
    publishers: Vec<(
        String,
        TypeInfo<'static>,
        ros2_client::Publisher<TypedValue<'static>>,
    )>,
    messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    for event in futures::executor::block_on_stream(dora_events) {
        match event {
            Event::Input {
                id,
                metadata: _,
                data,
            } => {
                handle_publish_input(&id, data.as_array(), &publishers, messages)?;
            }
            Event::Stop(_) => break,
            _ => {}
        }
    }
    Ok(())
}

fn run_single_subscriber(
    mut node: DoraNode,
    dora_events: dora_node_api::EventStream,
    output_id: String,
    sub: SubscriptionStream,
    publishers: Vec<(
        String,
        TypeInfo<'static>,
        ros2_client::Publisher<TypedValue<'static>>,
    )>,
    messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let ros_stream = sub
        .subscription
        .async_stream_seed(sub.deserializer)
        .filter_map(|result| async {
            match result {
                Ok((data, _info)) => Some(data),
                Err(e) => {
                    tracing::warn!("ROS2 subscription error: {e:?}");
                    None
                }
            }
        });
    let merged = dora_events.merge_external(Box::pin(ros_stream));

    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input {
                id,
                metadata: _,
                data,
            }) => {
                handle_publish_input(&id, data.as_array(), &publishers, messages)?;
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External(data) => {
                node.send_output(
                    output_id.clone().into(),
                    Default::default(),
                    StructArray::from(data),
                )?;
            }
        }
    }
    Ok(())
}

fn run_multi_subscriber(
    mut node: DoraNode,
    dora_events: dora_node_api::EventStream,
    subscribers: Vec<(String, SubscriptionStream)>,
    publishers: Vec<(
        String,
        TypeInfo<'static>,
        ros2_client::Publisher<TypedValue<'static>>,
    )>,
    messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    let (tx, rx) = flume::bounded::<(String, ArrayData)>(10);
    // Dropped once the event loop ends, to stop the subscriber threads. Each
    // topic keeps its own thread so large messages decode in parallel.
    let (stop, stop_rx) = flume::bounded::<()>(0);

    let mut handles = Vec::new();
    for (output_id, sub) in subscribers {
        let tx = tx.clone();
        let stop_rx = stop_rx.clone();
        handles.push(std::thread::spawn(move || {
            let stream = sub
                .subscription
                .async_stream_seed(sub.deserializer)
                .filter_map(|result| async {
                    match result {
                        Ok((data, _info)) => Some(data),
                        Err(e) => {
                            tracing::warn!("ROS2 subscription error: {e:?}");
                            None
                        }
                    }
                });
            forward_until_stopped(&output_id, stream, stop_rx, &tx);
        }));
    }
    drop(tx);

    let rx_stream = rx.into_stream();
    let merged = dora_events.merge_external(Box::pin(rx_stream));

    for event in futures::executor::block_on_stream(merged) {
        match event {
            MergedEvent::Dora(Event::Input {
                id,
                metadata: _,
                data,
            }) => {
                handle_publish_input(&id, data.as_array(), &publishers, messages)?;
            }
            MergedEvent::Dora(Event::Stop(_)) => break,
            MergedEvent::Dora(_) => {}
            MergedEvent::External((output_id, data)) => {
                node.send_output(
                    output_id.into(),
                    Default::default(),
                    StructArray::from(data),
                )?;
            }
        }
    }

    stop_and_join(stop, handles);
    Ok(())
}

/// Forward `stream` into `tx`, tagged with `output_id`, until the stream ends,
/// the receiver of `tx` is gone, or the sender of `stop` is dropped.
///
/// The `stop` check is what lets a subscriber thread on a quiet topic end: it
/// waits for its next sample, so it would never try to send and notice that the
/// receiver is gone, and a ROS subscription stream does not end on its own.
fn forward_until_stopped<T>(
    output_id: &str,
    stream: impl futures::Stream<Item = T>,
    stop: flume::Receiver<()>,
    tx: &flume::Sender<(String, T)>,
) {
    let stream = Box::pin(stream.take_until(stop.into_recv_async()));
    for data in futures::executor::block_on_stream(stream) {
        if tx.send((output_id.to_owned(), data)).is_err() {
            break;
        }
    }
}

/// Stop the threads running [`forward_until_stopped`] by dropping `stop`, then
/// wait for them to finish.
fn stop_and_join(stop: flume::Sender<()>, handles: Vec<std::thread::JoinHandle<()>>) {
    drop(stop);
    for handle in handles {
        if let Err(e) = handle.join() {
            tracing::warn!("subscriber thread panicked: {e:?}");
        }
    }
}

fn handle_publish_input(
    input_id: &str,
    data: &arrow::array::ArrayRef,
    publishers: &[(
        String,
        TypeInfo<'static>,
        ros2_client::Publisher<TypedValue<'static>>,
    )],
    _messages: &Arc<HashMap<String, HashMap<String, Message>>>,
) -> eyre::Result<()> {
    for (pub_input_id, type_info, publisher) in publishers {
        if pub_input_id == input_id {
            let typed_value = TypedValue {
                value: data,
                type_info,
            };
            dds_call_or_warn(
                publisher
                    .publish(typed_value)
                    .map_err(|e| DdsCallFailure::Write(e.forget_data())),
                "failed to publish to ROS2",
            )?;
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

struct SubscriptionStream {
    deserializer: StructDeserializer<'static>,
    subscription: ros2_client::Subscription<ArrayData>,
}

fn create_ros_node(
    config: &Ros2BridgeConfig,
) -> eyre::Result<(
    ros2_client::Node,
    futures::executor::ThreadPool,
    Arc<DdsDiagnostics>,
    ros2_client::NodeName,
)> {
    let domain_id = parse_dds_ros_domain_id(std::env::var("ROS_DOMAIN_ID").ok().as_deref())?;
    let context =
        dora_ros2_bridge::transport::dds::Context::new(domain_id).map_err(|e| eyre!("{e}"))?;
    // Reports QoS and RMW-mapping mismatches of the endpoints registered with it.
    let diagnostics = context.diagnostics().clone();
    let node_name = config
        .node_name
        .clone()
        .unwrap_or_else(|| "dora_ros2_bridge".to_string());
    let namespace = &config.namespace;
    let node_name = ros2_client::NodeName::new(namespace, &node_name)
        .map_err(|e| eyre!("failed to create ROS2 node name: {e}"))?;
    // Through the adapter, so the node's endpoints announce their type hash.
    let mut ros_node = context
        .new_node(
            node_name.clone(),
            ros2_client::NodeOptions::new().enable_rosout(true),
        )
        .map_err(|e| eyre!("failed to create ROS2 node: {e}"))?
        .into_inner();

    let pool = futures::executor::ThreadPool::new()?;
    let spinner = ros_node
        .spinner()
        .map_err(|e| eyre!("failed to create spinner: {e:?}"))?;
    pool.spawn(async {
        if let Err(err) = spinner.spin().await {
            tracing::error!("ros2 spinner failed: {err:?}");
        }
    })
    .context("failed to spawn ros2 spinner")?;

    Ok((ros_node, pool, diagnostics, node_name))
}

/// Parse `ROS_DOMAIN_ID` for the Zenoh transport.
///
/// Zenoh keys carry the domain id as a `usize` and have no DDS port limit, so
/// every valid value is preserved, including values above `u16::MAX`.
fn parse_ros_domain_id(value: Option<&str>) -> usize {
    value.and_then(|value| value.parse().ok()).unwrap_or(0)
}

/// Parse `ROS_DOMAIN_ID` for the DDS transport.
///
/// DDS derives its well-known ports from the domain id, so only domains `0` to
/// `232` are usable. A missing, empty or whitespace-only value means "unset"
/// and selects domain 0; anything else that is not a domain id in that range is
/// an error, because silently bridging on domain 0 would hide the mistake.
fn parse_dds_ros_domain_id(value: Option<&str>) -> eyre::Result<u16> {
    let Some(value) = value else {
        return Ok(0);
    };
    let value = value.trim();
    if value.is_empty() {
        return Ok(0);
    }
    match value.parse::<u16>() {
        Ok(domain_id) if domain_id <= 232 => Ok(domain_id),
        Ok(domain_id) => Err(eyre!(
            "invalid ROS_DOMAIN_ID `{value}`: DDS domains are 0 to 232, got {domain_id}"
        )),
        Err(_) => Err(eyre!(
            "invalid ROS_DOMAIN_ID `{value}`: expected a DDS domain id between 0 and 232"
        )),
    }
}

/// Wait for a ROS2 service to become available.
///
/// NOTE: This blocks the main thread and does not respond to Dora Stop events.
/// If the service never appears, the loop will exhaust its 10 retries and bail.
fn wait_for_service(
    client: &ros2_client::Client<BridgeMessage, BridgeMessage>,
    ros_node: &ros2_client::Node,
) -> eyre::Result<()> {
    let ready = futures::executor::block_on(dds::wait_until_ready(
        dds::SERVER_WAIT_TRIES,
        dds::SERVER_WAIT_PERIOD,
        || client.wait_for_service(ros_node),
    ));
    if !ready {
        eyre::bail!(
            "service not available after {} s",
            dds::SERVER_WAIT_TRIES as u64 * dds::SERVER_WAIT_PERIOD.as_secs()
        );
    }
    tracing::info!("service is ready");
    Ok(())
}

fn load_messages() -> eyre::Result<Arc<HashMap<String, HashMap<String, Message>>>> {
    let ament_prefix_path = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    let paths: Vec<std::path::PathBuf> = if ament_prefix_path.is_empty() {
        vec![]
    } else {
        std::env::split_paths(&ament_prefix_path).collect()
    };
    let path_refs: Vec<&Path> = paths.iter().map(|p| p.as_path()).collect();

    let packages = dora_ros2_bridge_msg_gen::get_packages(&path_refs)
        .map_err(|e| eyre!("failed to parse ROS2 message definitions: {e:?}"))?;

    let mut messages: HashMap<String, HashMap<String, Message>> = HashMap::new();
    for package in packages {
        let mut package_messages = HashMap::new();
        for message in &package.messages {
            package_messages.insert(message.name.clone(), message.clone());
        }
        for service in &package.services {
            package_messages.insert(service.request.name.clone(), service.request.clone());
            package_messages.insert(service.response.name.clone(), service.response.clone());
        }
        for action in &package.actions {
            package_messages.insert(action.goal.name.clone(), action.goal.clone());
            package_messages.insert(action.result.name.clone(), action.result.clone());
            package_messages.insert(action.feedback.name.clone(), action.feedback.clone());
        }
        messages.insert(package.name.clone(), package_messages);
    }

    if messages.is_empty() {
        tracing::error!(
            "no ROS2 message definitions found - bridge will fail to serialize/deserialize. \
             Ensure AMENT_PREFIX_PATH is set and points to a sourced ROS2 workspace."
        );
    }

    Ok(Arc::new(messages))
}

/// Parse a configured topic, service or action name such as `/turtle1/cmd_vel`
/// into an absolute ROS 2 name, with a leading `/` optional.
///
/// Every segment but the last goes into the namespace: `ros2_client::Name::new`
/// rejects a `/` in the base name, so passing the whole name as the base name
/// would fail for any name with more than one segment.
fn absolute_ros2_name(name: &str) -> eyre::Result<ros2_client::Name> {
    ros2_client::Name::parse(&format!("/{}", name.trim_start_matches('/')))
        .map_err(|e| eyre!("invalid ROS 2 name `{name}`: {e}"))
}

fn parse_type_str(type_str: &str) -> eyre::Result<(String, String)> {
    let (pkg, type_name) = type_str
        .split_once('/')
        .filter(|(p, t)| !p.is_empty() && !t.is_empty() && !t.contains('/'))
        .ok_or_else(|| eyre!("invalid type format: {type_str}, expected package/TypeName"))?;
    for (label, part) in [("package", pkg), ("type name", type_name)] {
        if !part.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
            eyre::bail!(
                "invalid {label} `{part}` in type `{type_str}`: \
                 only ASCII alphanumeric and underscore allowed"
            );
        }
    }
    Ok((pkg.to_string(), type_name.to_string()))
}

/// Flatten either topic mode into the per-topic list the bridge binds from.
///
/// A config from a current dora descriptor never takes the single-topic arm:
/// the resolver rewrites `topic:` into a one-entry `topics:` list carrying the
/// node's declared port. The arm is kept rather than rejected so this binary
/// still runs against a resolver that predates that rewrite, but note it binds
/// by the topic-derived id there, not by the declared port.
fn resolve_topics(config: &Ros2BridgeConfig) -> eyre::Result<Vec<Ros2TopicConfig>> {
    match (&config.topic, &config.topics) {
        (Some(topic), None) => {
            let message_type = config
                .message_type
                .clone()
                .context("message_type required with single topic")?;
            Ok(vec![Ros2TopicConfig {
                topic: topic.clone(),
                message_type,
                direction: config.direction.clone(),
                output: None,
                input: None,
                qos: None,
            }])
        }
        (None, Some(topics)) => Ok(topics.clone()),
        _ => eyre::bail!("topic mode requires exactly one of `topic` or `topics` to be set"),
    }
}

/// QoS for DDS service and action endpoints.
///
/// Topic QoS defaults to best effort, but ROS 2 service and action endpoints
/// require reliable delivery, so `reliable` is always forced on and a
/// best-effort configuration is ignored.
fn service_or_action_qos(config: &Ros2QosConfig) -> ros2_client::QosProfile {
    service_qos_config(config).to_dds_qos()
}

/// `config` as a service or action endpoint applies it: reliable, with a
/// history of 10 unless configured.
fn service_qos_config(config: &Ros2QosConfig) -> Ros2QosConfig {
    Ros2QosConfig {
        reliable: true,
        keep_last: config.keep_last.or(Some(10)),
        ..config.clone()
    }
}

/// How many requests a YAML service client with `config` keeps in flight.
fn service_client_in_flight_limit(config: &Ros2QosConfig) -> usize {
    service_client::in_flight_limit(service_qos_config(config).to_neutral_qos().history)
}

/// QoS for the service and action endpoints of a bridge config.
fn bridge_endpoint_qos(config: &Ros2BridgeConfig) -> ros2_client::QosProfile {
    service_or_action_qos(&config.qos)
}

/// QoS for the action status channel.
///
/// ROS 2 action clients subscribe to the status topic with transient-local
/// durability, so the status publisher and subscription always use reliable,
/// transient-local delivery regardless of the configured topic QoS.
fn action_status_qos(config: &Ros2QosConfig) -> ros2_client::QosProfile {
    Ros2QosConfig {
        reliable: true,
        keep_last: config.keep_last.or(Some(10)),
        durability: Some("transient_local".to_string()),
        ..config.clone()
    }
    .to_dds_qos()
}

trait ToNeutralQos {
    fn to_neutral_qos(&self) -> Ros2Qos;
    fn to_dds_qos(&self) -> ros2_client::QosProfile {
        dora_ros2_bridge::transport::dds::to_qos_profile(&self.to_neutral_qos())
    }
}

impl ToNeutralQos for Ros2QosConfig {
    fn to_neutral_qos(&self) -> Ros2Qos {
        let lease_duration = self.lease_duration.map(Duration::from_secs_f64);
        Ros2Qos {
            reliability: if self.reliable {
                Reliability::Reliable {
                    max_blocking_time: self
                        .max_blocking_time
                        .map(Duration::from_secs_f64)
                        .unwrap_or(Duration::from_millis(100)),
                }
            } else {
                Reliability::BestEffort
            },
            durability: if self.durability.as_deref() == Some("transient_local") {
                Durability::TransientLocal
            } else {
                Durability::Volatile
            },
            history: if self.keep_all {
                History::KeepAll
            } else {
                History::KeepLast {
                    depth: self.keep_last.unwrap_or(1).max(1),
                }
            },
            liveliness: match self.liveliness.as_deref() {
                Some("manual_by_participant") => Liveliness::ManualByParticipant { lease_duration },
                Some("manual_by_topic") => Liveliness::ManualByTopic { lease_duration },
                _ => Liveliness::Automatic { lease_duration },
            },
        }
    }
}

#[cfg(test)]
mod dds_call_failure_tests {
    use super::{DdsCallFailure, dds_call_or_warn};
    use dora_ros2_bridge::ros2_client::{ReadError, WriteError};
    use std::time::Duration;

    #[test]
    fn a_slow_or_unreachable_peer_fails_only_the_call() {
        let recoverable = [
            DdsCallFailure::TimedOut(Duration::from_secs(30)),
            DdsCallFailure::Write(WriteError::WouldBlock { data: () }),
            DdsCallFailure::Write(WriteError::Io(std::io::Error::other("unreachable"))),
            DdsCallFailure::Read(ReadError::Deserialization {
                reason: "bad response".into(),
            }),
            // One message whose values cannot be encoded (#3795), e.g. a
            // null nested-message row; the next message may be fine.
            DdsCallFailure::Write(WriteError::Serialization {
                reason: "null nested-message row".into(),
                data: (),
            }),
        ];
        for failure in recoverable {
            assert!(!failure.is_fatal(), "{failure:?} must fail only the call");
            assert!(matches!(
                dds_call_or_warn::<()>(Err(failure), "test"),
                Ok(None)
            ));
        }
    }

    #[test]
    fn a_broken_participant_ends_the_bridge() {
        let fatal = [
            DdsCallFailure::Write(WriteError::Poisoned {
                reason: "rtps thread panicked".into(),
                data: (),
            }),
            DdsCallFailure::Write(WriteError::Internal {
                reason: "bug".into(),
            }),
            DdsCallFailure::Read(ReadError::Poisoned {
                reason: "rtps thread panicked".into(),
            }),
            // The service client's response pump stopped on one of the above:
            // no call on that client can be answered any more.
            DdsCallFailure::PumpStopped("rtps thread panicked".into()),
        ];
        for failure in fatal {
            assert!(failure.is_fatal(), "{failure:?} must end the bridge");
            assert!(dds_call_or_warn::<()>(Err(failure), "test").is_err());
        }
    }

    #[test]
    fn a_successful_call_passes_its_value_through() {
        assert_eq!(dds_call_or_warn(Ok(7), "test").unwrap(), Some(7));
    }
}

#[cfg(test)]
mod ros2_name_tests {
    use super::{absolute_ros2_name, ros2_client::NodeName};

    #[test]
    fn a_namespaced_name_keeps_every_segment() {
        let node = NodeName::new("/", "bridge").unwrap();
        for (configured, dds) in [
            ("/turtle1/cmd_vel", "rt/turtle1/cmd_vel"),
            ("camera/image_raw", "rt/camera/image_raw"),
            ("/a/b/c", "rt/a/b/c"),
            ("/chatter", "rt/chatter"),
            ("chatter", "rt/chatter"),
        ] {
            let name = absolute_ros2_name(configured).unwrap();
            assert!(name.is_absolute(), "{configured}");
            assert_eq!(name.to_dds_name("rt", &node, ""), dds);
        }
    }

    #[test]
    fn a_malformed_name_is_rejected() {
        for bad in ["", "/", "/a//b", "/a/", "/a/1b"] {
            assert!(absolute_ros2_name(bad).is_err(), "{bad:?} must be rejected");
        }
    }
}

#[cfg(test)]
mod peer_failure_tests {
    use super::value_or_warn;

    #[test]
    fn malformed_peer_value_is_dropped_without_poisoning_the_next_value() {
        let malformed: eyre::Result<u32> = Err(eyre::eyre!("malformed"));
        assert!(value_or_warn(malformed, "test").is_none());
        let valid: eyre::Result<u32> = Ok(42);
        assert_eq!(value_or_warn(valid, "test"), Some(42));
    }
}

#[cfg(test)]
mod zenoh_cancel_tests {
    use super::ros2_client::action::{GoalId, GoalInfo, GoalStatusEnum};
    use super::ros2_client::action_msgs::CancelGoalResponseEnum;
    use super::ros2_client::builtin_interfaces::Time;
    use super::{DdsCancels, ZenohServerGoal, process_cancel_request, zenoh_cancel};

    fn goal(status: GoalStatusEnum) -> ZenohServerGoal {
        ZenohServerGoal {
            id: GoalId::new_random(),
            stamp: Time::from_nanos(10),
            status,
            result: None,
            result_requests: Vec::new(),
        }
    }

    fn by_id(id: GoalId) -> GoalInfo {
        GoalInfo {
            goal_id: id,
            stamp: Time::ZERO,
        }
    }

    fn all() -> GoalInfo {
        let mut goal_id = GoalId::new_random();
        goal_id.uuid = Default::default();
        by_id(goal_id)
    }

    fn cancel(
        goals: &mut [ZenohServerGoal],
        requested: GoalInfo,
    ) -> (Vec<GoalInfo>, CancelGoalResponseEnum) {
        process_cancel_request(goals.iter_mut(), &requested)
    }

    #[test]
    fn without_a_cancel_output_a_zenoh_cancel_is_rejected_and_no_goal_changes() {
        let mut goals = [
            goal(GoalStatusEnum::Executing),
            goal(GoalStatusEnum::Accepted),
        ];
        let (targets, code) = zenoh_cancel(goals.iter_mut(), &all(), false);
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::Rejected);
        assert_eq!(goals[0].status, GoalStatusEnum::Executing);
        assert_eq!(goals[1].status, GoalStatusEnum::Accepted);
    }

    #[test]
    fn with_a_cancel_output_a_zenoh_cancel_selects_as_before() {
        let mut goals = [goal(GoalStatusEnum::Executing)];
        let (targets, code) = zenoh_cancel(goals.iter_mut(), &all(), true);
        assert_eq!(targets.len(), 1);
        assert_eq!(code, CancelGoalResponseEnum::None);
        assert_eq!(goals[0].status, GoalStatusEnum::Canceling);
    }

    fn key(goal: GoalId) -> String {
        goal.uuid.to_string()
    }

    fn uuids(goals: &[GoalId]) -> Vec<String> {
        goals.iter().map(|goal| key(*goal)).collect()
    }

    #[test]
    fn without_a_cancel_output_no_dds_goal_is_canceled() {
        let goal = GoalId::new_random();
        let mut cancels = DdsCancels::new(false);
        cancels.goal_pending(&key(goal));
        let (_, canceled) = cancels.request((), vec![goal], |_| true).unwrap();
        assert!(canceled.is_empty());
    }

    #[test]
    fn only_goals_the_handler_runs_are_canceled() {
        let [running, unknown] = [GoalId::new_random(), GoalId::new_random()];
        let mut cancels = DdsCancels::new(true);
        let (_, canceled) = cancels
            .request((), vec![running, unknown], |goal| goal == key(running))
            .unwrap();
        assert_eq!(uuids(&canceled), [key(running)]);
    }

    // The client may cancel as soon as it is told the goal is accepted, before
    // the goal reaches the handler.
    #[test]
    fn a_cancel_for_a_goal_not_yet_running_waits_for_it() {
        let goal = GoalId::new_random();
        let mut cancels = DdsCancels::new(true);
        cancels.goal_pending(&key(goal));
        assert!(cancels.request("req", vec![goal], |_| false).is_none());
        let answers = cancels.goal_settled(&key(goal), |g| g == key(goal));
        assert_eq!(answers.len(), 1);
        assert_eq!(answers[0].0, "req");
        assert_eq!(uuids(&answers[0].1), [key(goal)]);
    }

    #[test]
    fn a_dropped_pending_goal_releases_its_cancel_with_nothing_canceled() {
        let goal = GoalId::new_random();
        let mut cancels = DdsCancels::new(true);
        cancels.goal_pending(&key(goal));
        assert!(cancels.request((), vec![goal], |_| false).is_none());
        let answers = cancels.goal_settled(&key(goal), |_| false);
        assert_eq!(answers.len(), 1);
        assert!(answers[0].1.is_empty());
    }

    #[test]
    fn a_cancel_waits_for_every_pending_goal_it_names() {
        let [first, second] = [GoalId::new_random(), GoalId::new_random()];
        let mut cancels = DdsCancels::new(true);
        cancels.goal_pending(&key(first));
        cancels.goal_pending(&key(second));
        assert!(
            cancels
                .request((), vec![first, second], |_| false)
                .is_none()
        );
        assert!(cancels.goal_settled(&key(first), |_| true).is_empty());
        let answers = cancels.goal_settled(&key(second), |_| true);
        assert_eq!(uuids(&answers[0].1), [key(first), key(second)]);
    }

    // The main loop answers with the goals the handler runs, whatever became
    // of the pending one.
    #[test]
    fn a_dropped_pending_goal_still_cancels_the_running_ones_of_its_request() {
        let [pending, running] = [GoalId::new_random(), GoalId::new_random()];
        let mut cancels = DdsCancels::new(true);
        cancels.goal_pending(&key(pending));
        assert!(
            cancels
                .request((), vec![pending, running], |g| g == key(running))
                .is_none()
        );
        let answers = cancels.goal_settled(&key(pending), |g| g == key(running));
        assert_eq!(uuids(&answers[0].1), [key(running)]);
    }

    #[test]
    fn a_goal_is_forwarded_to_cancel_once_until_it_ends() {
        let goal = GoalId::new_random();
        let mut cancels = DdsCancels::new(true);
        let (_, first) = cancels.request((), vec![goal], |_| true).unwrap();
        let (_, again) = cancels.request((), vec![goal], |_| true).unwrap();
        assert_eq!(first.len(), 1);
        assert!(again.is_empty());
        cancels.goal_ended(&key(goal));
        let (_, after_end) = cancels.request((), vec![goal], |_| true).unwrap();
        assert_eq!(after_end.len(), 1);
    }

    #[test]
    fn settling_a_goal_that_was_not_pending_answers_nothing() {
        let goal = GoalId::new_random();
        let mut cancels: DdsCancels<()> = DdsCancels::new(true);
        assert!(cancels.goal_settled(&key(goal), |_| true).is_empty());
    }

    #[test]
    fn cancel_all_skips_finished_goals() {
        let mut goals = [
            goal(GoalStatusEnum::Executing),
            goal(GoalStatusEnum::Succeeded),
            goal(GoalStatusEnum::Aborted),
            goal(GoalStatusEnum::Canceled),
        ];
        let running = goals[0].id;
        let (targets, code) = cancel(&mut goals, all());
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].goal_id.uuid, running.uuid);
        assert_eq!(code, CancelGoalResponseEnum::None);
        assert_eq!(goals[0].status, GoalStatusEnum::Canceling);
        // A finished goal keeps its terminal status, so it stays evictable.
        assert_eq!(goals[1].status, GoalStatusEnum::Succeeded);
    }

    #[test]
    fn cancelling_a_finished_goal_reports_goal_terminated() {
        let mut goals = [goal(GoalStatusEnum::Succeeded)];
        let id = goals[0].id;
        let (targets, code) = cancel(&mut goals, by_id(id));
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::GoalTerminated);
    }

    #[test]
    fn cancelling_a_running_goal_by_id() {
        let mut goals = [
            goal(GoalStatusEnum::Executing),
            goal(GoalStatusEnum::Executing),
        ];
        let id = goals[0].id;
        let (targets, code) = cancel(&mut goals, by_id(id));
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].goal_id.uuid, id.uuid);
        // The reply carries the stamp the goal was accepted with.
        assert_eq!(targets[0].stamp, goals[0].stamp);
        assert_eq!(code, CancelGoalResponseEnum::None);
        assert_eq!(goals[1].status, GoalStatusEnum::Executing);
    }

    /// rcl: a canceling goal is no longer cancelable, so naming it is
    /// `ERROR_GOAL_TERMINATED`.
    #[test]
    fn a_goal_that_is_already_canceling_is_not_canceled_again() {
        let mut goals = [
            goal(GoalStatusEnum::Canceling),
            goal(GoalStatusEnum::Executing),
        ];
        let canceling = goals[0].id;
        let running = goals[1].id;
        let (targets, code) = cancel(&mut goals, all());
        assert_eq!(targets.len(), 1);
        assert_eq!(targets[0].goal_id.uuid, running.uuid);
        assert_eq!(code, CancelGoalResponseEnum::None);

        let (targets, code) = cancel(&mut goals, by_id(canceling));
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::GoalTerminated);
    }

    #[test]
    fn cancelling_an_unknown_goal_reports_unknown_goal() {
        let mut goals = [goal(GoalStatusEnum::Executing)];
        let (targets, code) = cancel(&mut goals, by_id(GoalId::new_random()));
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::UnknownGoal);
    }

    /// rcl answers a cancel-all with `ERROR_NONE` and an empty list when no
    /// goal is running.
    #[test]
    fn cancel_all_with_nothing_running_is_accepted() {
        let mut goals = [goal(GoalStatusEnum::Succeeded)];
        let (targets, code) = cancel(&mut goals, all());
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::None);
        let (targets, code) = cancel(&mut [], all());
        assert!(targets.is_empty());
        assert_eq!(code, CancelGoalResponseEnum::None);
    }

    /// A non-zero stamp selects the goals accepted at or before it.
    #[test]
    fn cancel_by_stamp_takes_goals_accepted_at_or_before_it() {
        let mut goals = [
            goal(GoalStatusEnum::Executing),
            goal(GoalStatusEnum::Executing),
        ];
        goals[1].stamp = Time::from_nanos(30);
        let mut requested = all();
        requested.stamp = Time::from_nanos(20);
        let (targets, code) = cancel(&mut goals, requested);
        assert_eq!(code, CancelGoalResponseEnum::None);
        assert_eq!(targets.len(), 1);
        assert_eq!(goals[0].status, GoalStatusEnum::Canceling);
        assert_eq!(goals[1].status, GoalStatusEnum::Executing);
    }
}

#[cfg(test)]
mod zenoh_accept_goal_tests {
    use super::ros2_client::action::{GoalId, GoalStatusEnum};
    use super::{
        GoalSlots, MAX_CONCURRENT_GOALS, PendingGoals, ZenohServerGoal, zenoh_accept_goal,
    };
    use std::time::Instant;

    fn none() -> PendingGoals<()> {
        PendingGoals::default()
    }

    fn insert(goals: &mut GoalSlots<String, ZenohServerGoal>, status: GoalStatusEnum) -> String {
        let id = GoalId::new_random();
        let key = id.uuid.to_string();
        goals
            .insert(
                key.clone(),
                ZenohServerGoal {
                    id,
                    stamp: super::ros2_client::builtin_interfaces::Time::ZERO,
                    status,
                    result: Some(vec![1, 2, 3]),
                    result_requests: Vec::new(),
                },
            )
            .unwrap();
        key
    }

    #[test]
    fn a_new_goal_is_accepted() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        assert!(zenoh_accept_goal(&mut goals, "new", true, &none()));
        assert!(!zenoh_accept_goal(&mut goals, "no-payload", false, &none()));
    }

    #[test]
    fn a_reused_goal_id_is_rejected_and_the_live_goal_is_kept() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let live = insert(&mut goals, GoalStatusEnum::Executing);
        assert!(!zenoh_accept_goal(&mut goals, &live, true, &none()));
        assert!(matches!(
            goals.get(&live).map(|g| g.status),
            Some(GoalStatusEnum::Executing)
        ));
    }

    #[test]
    fn a_reused_id_of_a_finished_goal_is_rejected_even_when_the_table_is_full() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let finished = insert(&mut goals, GoalStatusEnum::Succeeded);
        while goals.len() < MAX_CONCURRENT_GOALS {
            insert(&mut goals, GoalStatusEnum::Executing);
        }
        assert!(!zenoh_accept_goal(&mut goals, &finished, true, &none()));
        // The finished goal and its stored result must survive: the
        // duplicate must not evict the very goal it collides with.
        assert_eq!(
            goals.get(&finished).and_then(|g| g.result.clone()),
            Some(vec![1, 2, 3])
        );
    }

    #[test]
    fn a_full_table_retires_finished_goals_to_make_room() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let finished = insert(&mut goals, GoalStatusEnum::Aborted);
        while goals.len() < MAX_CONCURRENT_GOALS {
            insert(&mut goals, GoalStatusEnum::Executing);
        }
        assert!(zenoh_accept_goal(&mut goals, "new", true, &none()));
        assert!(!goals.contains_key(&finished));
    }

    #[test]
    fn goals_awaiting_the_handler_count_toward_the_limit() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        while goals.len() < MAX_CONCURRENT_GOALS - 1 {
            insert(&mut goals, GoalStatusEnum::Executing);
        }
        assert!(zenoh_accept_goal(&mut goals, "new", true, &none()));
        let mut pending = none();
        pending.add("waiting".to_owned(), (), Instant::now());
        assert!(!zenoh_accept_goal(&mut goals, "new", true, &pending));
    }

    #[test]
    fn the_id_of_a_goal_awaiting_the_handler_is_taken() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        let mut pending = none();
        pending.add("waiting".to_owned(), (), Instant::now());
        assert!(!zenoh_accept_goal(&mut goals, "waiting", true, &pending));
        assert!(zenoh_accept_goal(&mut goals, "other", true, &pending));
    }

    #[test]
    fn a_table_full_of_running_goals_rejects() {
        let mut goals = GoalSlots::new(MAX_CONCURRENT_GOALS);
        while goals.len() < MAX_CONCURRENT_GOALS {
            insert(&mut goals, GoalStatusEnum::Executing);
        }
        assert!(!zenoh_accept_goal(&mut goals, "new", true, &none()));
        assert_eq!(goals.len(), MAX_CONCURRENT_GOALS);
    }
}

#[cfg(test)]
mod goal_response_tests {
    use super::{GOAL_RESPONSE_TIMEOUT, PendingGoals};
    use std::time::{Duration, Instant};

    #[test]
    fn a_pending_goal_is_decided_once() {
        let mut pending = PendingGoals::default();
        pending.add("a".to_owned(), 1, Instant::now());
        assert!(pending.contains("a"));
        assert_eq!(pending.len(), 1);
        assert_eq!(pending.decide("a"), Some(1));
        assert_eq!(pending.decide("a"), None);
        assert_eq!(pending.len(), 0);
    }

    #[test]
    fn only_goals_past_the_timeout_expire() {
        let mut pending = PendingGoals::default();
        let start = Instant::now();
        pending.add("old".to_owned(), 1, start);
        pending.add("new".to_owned(), 2, start + Duration::from_secs(5));
        assert!(
            pending
                .expired(start + GOAL_RESPONSE_TIMEOUT - Duration::from_secs(1))
                .is_empty()
        );
        let expired = pending.expired(start + GOAL_RESPONSE_TIMEOUT);
        assert_eq!(expired, [("old".to_owned(), 1)]);
        assert!(pending.contains("new"));
        assert!(!pending.contains("old"));
    }

    #[test]
    fn draining_returns_every_pending_goal_once() {
        let mut pending = PendingGoals::default();
        let now = Instant::now();
        pending.add("a".to_owned(), 1, now);
        pending.add("b".to_owned(), 2, now);
        let mut drained = pending.drain();
        drained.sort();
        assert_eq!(drained, [("a".to_owned(), 1), ("b".to_owned(), 2)]);
        assert_eq!(pending.len(), 0);
        assert!(pending.drain().is_empty());
    }
}

#[cfg(test)]
mod zenoh_goal_status_tests {
    use super::ros2_client::action::GoalStatusEnum;
    use super::zenoh_result_goal_status;

    #[test]
    fn missing_status_is_success() {
        assert!(matches!(
            zenoh_result_goal_status(None),
            GoalStatusEnum::Succeeded
        ));
    }

    #[test]
    fn explicit_statuses_map_across() {
        assert!(matches!(
            zenoh_result_goal_status(Some("succeeded")),
            GoalStatusEnum::Succeeded
        ));
        assert!(matches!(
            zenoh_result_goal_status(Some("aborted")),
            GoalStatusEnum::Aborted
        ));
        assert!(matches!(
            zenoh_result_goal_status(Some("canceled")),
            GoalStatusEnum::Canceled
        ));
    }

    // The original bug: an unknown status string was silently reported as
    // `Succeeded`, masking a handler failure. It must now default to `Aborted`,
    // matching the DDS action server.
    #[test]
    fn unknown_status_defaults_to_aborted_not_succeeded() {
        assert!(matches!(
            zenoh_result_goal_status(Some("typo-failed")),
            GoalStatusEnum::Aborted
        ));
        assert!(matches!(
            zenoh_result_goal_status(Some("")),
            GoalStatusEnum::Aborted
        ));
    }
}

#[cfg(test)]
mod action_client_metadata_tests {
    use super::ros2_client::action::{GoalId, GoalStatusEnum};
    use super::{
        GOAL_ID, GOAL_STATUS, GOAL_STATUS_ABORTED, GOAL_STATUS_CANCELED, GOAL_STATUS_SUCCEEDED,
        action_result_parameters, goal_parameters, goal_status_to_str, resolve_action_goal_id,
    };
    use dora_message::metadata::{MetadataParameters, Parameter, get_string_param};

    #[test]
    fn goal_status_mapping() {
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Succeeded),
            GOAL_STATUS_SUCCEEDED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Aborted),
            GOAL_STATUS_ABORTED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Canceled),
            GOAL_STATUS_CANCELED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Accepted),
            GOAL_STATUS_ABORTED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Executing),
            GOAL_STATUS_ABORTED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Canceling),
            GOAL_STATUS_ABORTED
        );
        assert_eq!(
            goal_status_to_str(GoalStatusEnum::Unknown),
            GOAL_STATUS_ABORTED
        );
    }

    #[test]
    fn goal_parameters_contain_goal_id() {
        let params = goal_parameters("test-goal-uuid");
        assert_eq!(get_string_param(&params, GOAL_ID), Some("test-goal-uuid"));
        assert_eq!(get_string_param(&params, GOAL_STATUS), None);
    }

    #[test]
    fn action_result_parameters_contain_goal_id_and_status() {
        let params = action_result_parameters("test-goal-uuid", GOAL_STATUS_SUCCEEDED);
        assert_eq!(get_string_param(&params, GOAL_ID), Some("test-goal-uuid"));
        assert_eq!(
            get_string_param(&params, GOAL_STATUS),
            Some(GOAL_STATUS_SUCCEEDED)
        );

        // The bridge emits GOAL_STATUS_ABORTED for all client-side failure cases
        // (rejected goal, send-goal timeout, undecodable response) so that
        // recv_action_result — which only treats succeeded/aborted/canceled as
        // terminal — unblocks immediately.
        let aborted_params = action_result_parameters("test-goal-uuid", GOAL_STATUS_ABORTED);
        assert_eq!(
            get_string_param(&aborted_params, GOAL_STATUS),
            Some(GOAL_STATUS_ABORTED)
        );

        let canceled_params = action_result_parameters("test-goal-uuid", GOAL_STATUS_CANCELED);
        assert_eq!(
            get_string_param(&canceled_params, GOAL_STATUS),
            Some(GOAL_STATUS_CANCELED)
        );
    }

    #[test]
    fn resolve_action_goal_id_uses_caller_id_when_present() {
        let mut params = MetadataParameters::default();
        params.insert(
            GOAL_ID.to_string(),
            Parameter::String("custom-handler-goal-123".to_string()),
        );
        let ros_goal_id = GoalId::new_random();

        let resolved = resolve_action_goal_id(&params, &ros_goal_id);
        assert_eq!(resolved, "custom-handler-goal-123");

        // Verify output parameters carry caller's goal_id
        let feedback_params = goal_parameters(&resolved);
        assert_eq!(
            get_string_param(&feedback_params, GOAL_ID),
            Some("custom-handler-goal-123")
        );

        let result_params = action_result_parameters(&resolved, GOAL_STATUS_SUCCEEDED);
        assert_eq!(
            get_string_param(&result_params, GOAL_ID),
            Some("custom-handler-goal-123")
        );
        assert_eq!(
            get_string_param(&result_params, GOAL_STATUS),
            Some(GOAL_STATUS_SUCCEEDED)
        );
    }

    #[test]
    fn resolve_action_goal_id_falls_back_to_ros_uuid() {
        let params = MetadataParameters::default();
        let ros_goal_id = GoalId::new_random();
        let expected_uuid = ros_goal_id.uuid.to_string();

        let resolved = resolve_action_goal_id(&params, &ros_goal_id);
        assert_eq!(resolved, expected_uuid);

        let feedback_params = goal_parameters(&resolved);
        assert_eq!(
            get_string_param(&feedback_params, GOAL_ID),
            Some(expected_uuid.as_str())
        );
    }

    #[test]
    fn inactivity_timeout_returns_immediately_when_future_is_ready() {
        let activity = super::ActivityTracker::new();
        let result = futures::executor::block_on(super::wait_with_inactivity_timeout(
            futures::future::ready(7),
            &activity,
            std::time::Duration::from_millis(50),
        ));
        assert_eq!(result, Some(7));
    }

    #[test]
    fn inactivity_timeout_returns_none_when_idle() {
        let activity = super::ActivityTracker::new();
        let result = futures::executor::block_on(super::wait_with_inactivity_timeout(
            futures::future::pending::<()>(),
            &activity,
            std::time::Duration::from_millis(30),
        ));
        assert_eq!(result, None);
    }

    #[test]
    fn inactivity_timeout_resets_on_activity() {
        let activity = std::sync::Arc::new(super::ActivityTracker::new());
        let activity_bg = activity.clone();
        let handle = std::thread::spawn(move || {
            for _ in 0..4 {
                std::thread::sleep(std::time::Duration::from_millis(25));
                activity_bg.touch();
            }
        });
        let result = futures::executor::block_on(super::wait_with_inactivity_timeout(
            async {
                futures_timer::Delay::new(std::time::Duration::from_millis(90)).await;
                42
            },
            &activity,
            std::time::Duration::from_millis(55),
        ));
        handle.join().expect("touch thread panicked");
        assert_eq!(result, Some(42));
    }
}

#[cfg(test)]
mod zenoh_goal_result_request_tests {
    use super::ZenohServerGoal;
    use super::ros2_client::action::{GoalId, GoalStatusEnum};
    use dora_ros2_bridge::transport::RequestId;

    fn request_id(sequence_number: i64) -> RequestId {
        RequestId {
            sequence_number,
            client_gid: [0u8; 16],
        }
    }

    fn goal() -> ZenohServerGoal {
        ZenohServerGoal {
            id: GoalId::new_random(),
            stamp: super::ros2_client::builtin_interfaces::Time::ZERO,
            status: GoalStatusEnum::Executing,
            result: None,
            result_requests: Vec::new(),
        }
    }

    // Regression test for the orphaned-waiter bug: several get-result requests
    // that arrive before the result is produced must all be retained and
    // answered. The previous single-`Option` slot overwrote earlier waiters, so
    // only the most recent request was ever replied to; the rest hung.
    #[test]
    fn multiple_pending_requests_are_all_retained_and_drained_in_order() {
        let mut goal = goal();
        goal.queue_result_request(request_id(1));
        goal.queue_result_request(request_id(2));
        goal.queue_result_request(request_id(3));

        let drained = goal.take_result_requests();
        assert_eq!(
            drained,
            vec![request_id(1), request_id(2), request_id(3)],
            "every waiting get-result request must be answered, in arrival order"
        );

        // Draining leaves the queue empty so the goal can be retired.
        assert!(
            goal.take_result_requests().is_empty(),
            "the queue must be empty after draining"
        );
    }

    #[test]
    fn no_pending_requests_drains_to_empty() {
        let mut goal = goal();
        assert!(goal.take_result_requests().is_empty());
    }
}

#[cfg(test)]
mod abort_result_tests {
    use super::*;
    use dora_ros2_bridge_msg_gen::types::{
        Member, MemberType,
        primitives::{BasicType, NestableType},
    };
    use std::borrow::Cow;

    fn result_type_info() -> TypeInfo<'static> {
        let message = Message {
            package: "test_pkg".to_string(),
            name: "R".to_string(),
            members: vec![Member {
                name: "code".to_string(),
                r#type: MemberType::NestableType(NestableType::BasicType(BasicType::I32)),
                default: None,
            }],
            constants: vec![],
        };
        let mut package = HashMap::new();
        package.insert("R".to_string(), message);
        let mut messages = HashMap::new();
        messages.insert("test_pkg".to_string(), package);
        TypeInfo {
            package_name: Cow::Borrowed("test_pkg"),
            message_name: Cow::Borrowed("R"),
            messages: Arc::new(messages),
        }
    }

    /// The abort payload must serialize: it used to be `BridgeMessage(None)`,
    /// which always fails, so the aborted goal's client never got a result.
    #[test]
    fn abort_result_payload_serializes_with_defaults() {
        let _guard = TypeInfoGuard::serialize(result_type_info());
        assert!(serialize_cdr(&BridgeMessage(None)).is_err());

        let payload = serialize_cdr(&default_result_message()).expect("abort payload");
        // CDR encapsulation header, then the defaulted `int32 code`.
        assert_eq!(&payload[4..], &[0, 0, 0, 0]);
    }

    /// A GetResult for a goal the YAML bridge's Zenoh server doesn't know is
    /// answered with STATUS_UNKNOWN and a default result, which every client
    /// decodes, rather than an error reply that `rmw_zenoh_cpp` drops (#4244).
    #[test]
    fn unknown_goal_result_response_is_status_unknown_with_defaults() {
        use ros2_client::action::{GetResultResponse, GoalStatusEnum};
        let payload = {
            let _guard = TypeInfoGuard::serialize(result_type_info());
            unknown_goal_result_response().expect("unknown-goal payload")
        };
        let _guard = TypeInfoGuard::deserialize(result_type_info());
        let response: GetResultResponse<BridgeMessage> =
            deserialize_cdr(&payload).expect("the reply must decode");
        assert!(matches!(response.status, GoalStatusEnum::Unknown));
        let result = arrow::array::StructArray::from(response.result.0.expect("a result"));
        let code = result
            .column_by_name("code")
            .expect("the result's member")
            .as_any()
            .downcast_ref::<arrow::array::Int32Array>()
            .expect("int32 code");
        assert_eq!(code.value(0), 0);
    }

    /// A DDS result the handler sent but that cannot be serialized must end
    /// the goal as Aborted with a default result, not fail inside ros2-client
    /// and leave the client without one (#3813).
    #[test]
    fn unserializable_dds_result_becomes_abort() {
        use ros2_client::action::GoalEndStatus;
        let _guard = TypeInfoGuard::serialize(result_type_info());

        let (status, result) =
            sendable_result_or_abort(GoalEndStatus::Succeeded, BridgeMessage(None), "g");
        assert!(matches!(status, GoalEndStatus::Aborted));
        serialize_cdr(&result).expect("the abort result must serialize");

        let valid = arrow::array::StructArray::from(vec![(
            Arc::new(arrow::datatypes::Field::new(
                "code",
                arrow::datatypes::DataType::Int32,
                false,
            )),
            Arc::new(arrow::array::Int32Array::from(vec![7])) as arrow::array::ArrayRef,
        )]);
        let (status, result) = sendable_result_or_abort(
            GoalEndStatus::Succeeded,
            BridgeMessage(Some(arrow::array::Array::into_data(valid))),
            "g",
        );
        assert!(matches!(status, GoalEndStatus::Succeeded));
        let payload = serialize_cdr(&result).expect("valid result");
        assert_eq!(&payload[4..], &7i32.to_le_bytes());
    }
}

#[cfg(test)]
mod subscriber_thread_tests {
    use super::{forward_until_stopped, stop_and_join};
    use std::time::{Duration, Instant};

    /// Spawn a forwarding thread per stream, as `run_multi_subscriber` does.
    fn spawn_forwarders<S>(
        streams: Vec<S>,
        tx: &flume::Sender<(String, u32)>,
    ) -> (flume::Sender<()>, Vec<std::thread::JoinHandle<()>>)
    where
        S: futures::Stream<Item = u32> + Send + 'static,
    {
        let (stop, stop_rx) = flume::bounded::<()>(0);
        let handles = streams
            .into_iter()
            .enumerate()
            .map(|(i, stream)| {
                let (tx, stop_rx) = (tx.clone(), stop_rx.clone());
                std::thread::spawn(move || {
                    forward_until_stopped(&format!("out{i}"), stream, stop_rx, &tx)
                })
            })
            .collect();
        (stop, handles)
    }

    /// Run `stop_and_join` on a helper thread and assert it returns within a
    /// few seconds, so a regression fails instead of hanging the test.
    fn assert_stops_promptly(stop: flume::Sender<()>, handles: Vec<std::thread::JoinHandle<()>>) {
        let joiner = std::thread::spawn(move || stop_and_join(stop, handles));
        let deadline = Instant::now() + Duration::from_secs(5);
        while !joiner.is_finished() {
            assert!(Instant::now() < deadline, "subscriber threads hung on stop");
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// A topic that never publishes must not keep the bridge from stopping:
    /// its thread waits for a sample that never comes, while the receiver is
    /// still alive, so only the stop signal can end it.
    #[test]
    fn quiet_subscriptions_stop_promptly() {
        let (tx, rx) = flume::bounded(10);
        let (stop, handles) = spawn_forwarders(
            vec![
                futures::stream::pending::<u32>(),
                futures::stream::pending(),
            ],
            &tx,
        );
        assert_stops_promptly(stop, handles);
        drop(rx);
    }

    /// Each topic's samples reach the merged channel tagged with its output
    /// before the stop, and the threads still end once stopped.
    #[test]
    fn samples_are_forwarded_until_stop() {
        use futures::StreamExt;
        let (tx, rx) = flume::bounded(10);
        let (stop, handles) = spawn_forwarders(
            vec![
                futures::stream::iter(vec![1, 2]).chain(futures::stream::pending()),
                futures::stream::iter(vec![3]).chain(futures::stream::pending()),
            ],
            &tx,
        );
        let mut received: Vec<_> = (0..3)
            .map(|_| rx.recv_timeout(Duration::from_secs(5)).expect("sample"))
            .collect();
        received.sort();
        assert_eq!(
            received,
            [("out0".into(), 1), ("out0".into(), 2), ("out1".into(), 3)]
        );
        assert_stops_promptly(stop, handles);
    }
}

/// Unit tests for the domain id parsers and the service/action endpoint QoS.
///
/// The Zenoh parser preserves every valid `usize` domain id, while the DDS
/// parser accepts only the domains DDS can address (`0` to `232`) and reports
/// anything else as an error instead of silently bridging on domain 0.
#[cfg(test)]
mod domain_and_qos_tests {
    use super::{
        Ros2BridgeConfig, Ros2QosConfig, action_status_qos, bridge_endpoint_qos,
        parse_dds_ros_domain_id, parse_ros_domain_id, service_or_action_qos,
    };
    use dora_ros2_bridge::transport::dds::from_qos_profile;
    use dora_ros2_bridge::transport::{Durability, History, Liveliness, Reliability, Ros2Qos};

    // ---- domain id parsing -------------------------------------------------

    /// Zenoh keys carry the domain id as a `usize` with no DDS port limit, so
    /// the parser must not cap at 232.
    #[test]
    fn zenoh_domain_id_parser_does_not_cap_above_232() {
        assert_eq!(parse_ros_domain_id(Some("232")), 232);
        assert_eq!(parse_ros_domain_id(Some("233")), 233);
        assert_eq!(parse_ros_domain_id(Some("300")), 300);
    }

    #[test]
    fn zenoh_domain_id_parser_preserves_values_above_u16() {
        assert_eq!(parse_ros_domain_id(Some("65535")), 65535);
        assert_eq!(parse_ros_domain_id(Some("65536")), 65536);
        assert_eq!(parse_ros_domain_id(Some("4294967295")), 4_294_967_295);
        assert_eq!(
            parse_ros_domain_id(Some(&usize::MAX.to_string())),
            usize::MAX
        );
    }

    /// A decimal string that does not fit in `usize` is malformed, not a
    /// domain id, so it falls back to 0 like any other unparsable value.
    #[test]
    fn zenoh_domain_id_parser_rejects_values_that_overflow_usize() {
        let overflowing = format!("{}0", usize::MAX);
        assert_eq!(parse_ros_domain_id(Some(&overflowing)), 0);
    }

    #[test]
    fn zenoh_domain_id_parser_falls_back_to_zero_for_missing_or_malformed_input() {
        assert_eq!(parse_ros_domain_id(None), 0);
        assert_eq!(parse_ros_domain_id(Some("")), 0);
        assert_eq!(parse_ros_domain_id(Some("not-a-number")), 0);
        assert_eq!(parse_ros_domain_id(Some("-1")), 0);
    }

    #[test]
    fn dds_domain_id_parser_keeps_values_within_the_dds_cap() {
        assert_eq!(parse_dds_ros_domain_id(Some("0")).unwrap(), 0);
        assert_eq!(parse_dds_ros_domain_id(Some("181")).unwrap(), 181);
        assert_eq!(parse_dds_ros_domain_id(Some("232")).unwrap(), 232);
    }

    /// A value padded with whitespace is still a valid domain id: the parser
    /// trims before parsing instead of rejecting it.
    #[test]
    fn dds_domain_id_parser_accepts_whitespace_padded_values() {
        assert_eq!(parse_dds_ros_domain_id(Some(" 232 ")).unwrap(), 232);
        assert_eq!(parse_dds_ros_domain_id(Some(" 181 ")).unwrap(), 181);
        assert_eq!(parse_dds_ros_domain_id(Some("\t232\n")).unwrap(), 232);
        assert_eq!(parse_dds_ros_domain_id(Some(" 0 ")).unwrap(), 0);
    }

    /// An unset, empty or whitespace-only value means "no domain configured"
    /// and selects domain 0.
    #[test]
    fn dds_domain_id_parser_defaults_to_zero_when_unset_or_empty() {
        assert_eq!(parse_dds_ros_domain_id(None).unwrap(), 0);
        assert_eq!(parse_dds_ros_domain_id(Some("")).unwrap(), 0);
        assert_eq!(parse_dds_ros_domain_id(Some("   ")).unwrap(), 0);
        assert_eq!(parse_dds_ros_domain_id(Some("\t")).unwrap(), 0);
        assert_eq!(parse_dds_ros_domain_id(Some("\n")).unwrap(), 0);
    }

    /// A malformed value is an error, not a silent fallback to domain 0.
    #[test]
    fn dds_domain_id_parser_rejects_malformed_values() {
        for value in [
            "not-a-number",
            "-1",
            "1.5",
            "0x10",
            "232abc",
            "9999999999999999999999999999999999999999",
        ] {
            let error = parse_dds_ros_domain_id(Some(value)).unwrap_err();
            assert!(
                error.to_string().contains("ROS_DOMAIN_ID"),
                "error for `{value}` must name ROS_DOMAIN_ID: {error}"
            );
        }
    }

    /// DDS cannot address domains above 232, so they are an error rather than
    /// a fallback to domain 0.
    #[test]
    fn dds_domain_id_parser_rejects_values_above_the_dds_cap() {
        for value in ["233", "300", "65535", "65536", "4294967296"] {
            let error = parse_dds_ros_domain_id(Some(value)).unwrap_err();
            assert!(
                error.to_string().contains("ROS_DOMAIN_ID"),
                "error for `{value}` must name ROS_DOMAIN_ID: {error}"
            );
        }
    }

    // ---- service / action endpoint QoS -------------------------------------

    fn neutral(qos: &dora_ros2_bridge::ros2_client::QosProfile) -> Ros2Qos {
        from_qos_profile(qos)
    }

    #[test]
    fn service_endpoint_qos_is_reliable_with_keep_last_ten_by_default() {
        let qos = neutral(&service_or_action_qos(&Ros2QosConfig::default()));

        assert!(matches!(qos.reliability, Reliability::Reliable { .. }));
        assert_eq!(qos.history, History::KeepLast { depth: 10 });
        assert_eq!(qos.durability, Durability::Volatile);
    }

    #[test]
    fn service_endpoint_qos_forces_reliable_even_when_config_is_best_effort() {
        let config = Ros2QosConfig {
            reliable: false,
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&service_or_action_qos(&config));

        assert!(matches!(qos.reliability, Reliability::Reliable { .. }));
    }

    #[test]
    fn service_endpoint_qos_keeps_explicit_history_depth() {
        let config = Ros2QosConfig {
            keep_last: Some(20),
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&service_or_action_qos(&config));

        assert_eq!(qos.history, History::KeepLast { depth: 20 });
    }

    #[test]
    fn service_endpoint_qos_keeps_keep_all() {
        let config = Ros2QosConfig {
            keep_all: true,
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&service_or_action_qos(&config));

        assert_eq!(qos.history, History::KeepAll);
    }

    #[test]
    fn service_endpoint_qos_preserves_durability_liveliness_and_blocking_time() {
        let config = Ros2QosConfig {
            durability: Some("transient_local".to_string()),
            liveliness: Some("manual_by_topic".to_string()),
            lease_duration: Some(3.0),
            max_blocking_time: Some(0.25),
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&service_or_action_qos(&config));

        assert_eq!(qos.durability, Durability::TransientLocal);
        assert_eq!(
            qos.liveliness,
            Liveliness::ManualByTopic {
                lease_duration: Some(std::time::Duration::from_secs(3)),
            }
        );
        match qos.reliability {
            Reliability::Reliable { max_blocking_time } => {
                assert_eq!(max_blocking_time, std::time::Duration::from_millis(250));
            }
            Reliability::BestEffort => panic!("service endpoint QoS must be reliable"),
        }
    }

    #[test]
    fn bridge_endpoint_qos_uses_the_configured_qos() {
        let config = Ros2BridgeConfig {
            qos: Ros2QosConfig {
                keep_last: Some(20),
                ..Ros2QosConfig::default()
            },
            ..Ros2BridgeConfig::default()
        };

        let qos = neutral(&bridge_endpoint_qos(&config));

        assert!(matches!(qos.reliability, Reliability::Reliable { .. }));
        assert_eq!(qos.history, History::KeepLast { depth: 20 });
    }

    // ---- action status QoS -------------------------------------------------

    #[test]
    fn action_status_qos_is_reliable_transient_local_by_default() {
        let qos = neutral(&action_status_qos(&Ros2QosConfig::default()));

        assert!(matches!(qos.reliability, Reliability::Reliable { .. }));
        assert_eq!(qos.durability, Durability::TransientLocal);
        assert_eq!(qos.history, History::KeepLast { depth: 10 });
    }

    #[test]
    fn action_status_qos_overrides_best_effort_volatile_config() {
        let config = Ros2QosConfig {
            reliable: false,
            durability: Some("volatile".to_string()),
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&action_status_qos(&config));

        assert!(matches!(qos.reliability, Reliability::Reliable { .. }));
        assert_eq!(qos.durability, Durability::TransientLocal);
    }

    #[test]
    fn action_status_qos_keeps_explicit_history_depth() {
        let config = Ros2QosConfig {
            keep_last: Some(3),
            ..Ros2QosConfig::default()
        };
        let qos = neutral(&action_status_qos(&config));

        assert_eq!(qos.history, History::KeepLast { depth: 3 });
        assert_eq!(qos.durability, Durability::TransientLocal);
    }
}
