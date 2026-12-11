#![cfg(feature = "rmw-zenoh")]

use std::{sync::Arc, time::Duration};

use dora_message::descriptor::RmwZenohCompatibility;
use dora_ros2_bridge::{
    ros2_client::{
        NodeName, ParameterValue,
        parameters::raw,
        rcl_interfaces::{
            DescribeParametersRequest, DescribeParametersResponse, GetParameterTypesRequest,
            GetParameterTypesResponse, GetParametersRequest, GetParametersResponse,
            ListParametersRequest, ListParametersResponse, SetParametersRequest,
            SetParametersResponse,
        },
    },
    transport::{
        History, Reliability, Ros2Qos,
        zenoh::{
            Context, ContextOptions, Node,
            compatibility::{TypeDescriptionResolver, resolve_message, resolve_service},
            deserialize_cdr,
            graph::GraphSnapshot,
            keyexpr::{DataKey, EntityKind, TopicToken},
            parameters::{ParameterServer, ParameterTypes},
            pubsub::NodeSubscription,
            serialize_cdr,
            service::NodeServiceClient,
        },
    },
};
use serde::{Deserialize, Serialize, de::DeserializeOwned};

const NODE: &str = "/robot/arm";

fn resolver() -> TypeDescriptionResolver {
    TypeDescriptionResolver::from_ament_prefix_path()
}

/// rmw's `rmw_qos_profile_parameter_events` (reliable, depth 1000), the profile
/// the topic tokens below advertise, so a burst of sets keeps every event.
fn parameter_events_qos() -> Ros2Qos {
    Ros2Qos {
        reliability: Reliability::Reliable {
            max_blocking_time: Duration::ZERO,
        },
        history: History::KeepLast { depth: 1000 },
        ..Ros2Qos::default()
    }
}

/// Calls `<NODE>/<service>` the way a ROS client does: CDR request in, CDR
/// response out.
async fn call<Req: Serialize, Res: DeserializeOwned>(
    node: &Node,
    service: &str,
    type_name: &str,
    request: &Req,
) -> Res {
    call_on(node, NODE, service, type_name, request).await
}

/// Declare a client for `node_name`'s `rcl_interfaces` service `service`.
async fn declare_client(
    node: &Node,
    node_name: &str,
    service: &str,
    type_name: &str,
) -> NodeServiceClient {
    let identity = resolve_service(
        RmwZenohCompatibility::Humble,
        "rcl_interfaces",
        type_name,
        &resolver(),
    )
    .unwrap();
    let name = format!("{node_name}/{service}");
    let key = DataKey::new(node.domain(), &name, &identity).unwrap();
    let token = TopicToken {
        name,
        type_name: identity.dds_name.clone(),
        type_hash: identity.key_hash_component(),
        qos: "::,1000:,:,:,,".into(),
    };
    NodeServiceClient::declare(node, key.as_str(), token, 4)
        .await
        .unwrap()
}

/// Calls `<node_name>/<service>`.
async fn call_on<Req: Serialize, Res: DeserializeOwned>(
    node: &Node,
    node_name: &str,
    service: &str,
    type_name: &str,
    request: &Req,
) -> Res {
    let client = declare_client(node, node_name, service, type_name).await;
    let response = client
        .call(serialize_cdr(request).unwrap(), Duration::from_secs(5))
        .await
        .unwrap();
    deserialize_cdr(&response).unwrap()
}

fn parameter(name: &str, value: ParameterValue) -> raw::Parameter {
    raw::Parameter {
        name: name.into(),
        value: value.into(),
    }
}

/// `rcl_interfaces/msg/ParameterEvent` as ROS sends it, with a
/// `builtin_interfaces/Time` stamp.
#[derive(Deserialize)]
struct ParameterEvent {
    stamp: (i32, u32),
    node: String,
    new_parameters: Vec<raw::Parameter>,
    changed_parameters: Vec<raw::Parameter>,
    deleted_parameters: Vec<raw::Parameter>,
}

#[derive(Deserialize)]
struct SetParametersAtomicallyResponse {
    result: raw::SetParametersResult,
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn parameter_services_answer_like_ros2_client() {
    let context = Context::open(ContextOptions {
        domain_id: 44,
        config_uri: None,
    })
    .await
    .unwrap();
    let node = context
        .create_node("zid", "nid", "/", "/robot", "arm")
        .await
        .unwrap();
    let event_type = resolve_message(
        RmwZenohCompatibility::Humble,
        "rcl_interfaces",
        "ParameterEvent",
        &resolver(),
    )
    .unwrap();
    let events = NodeSubscription::declare(
        &node,
        DataKey::new(node.domain(), "/parameter_events", &event_type)
            .unwrap()
            .as_str(),
        TopicToken {
            name: "/parameter_events".into(),
            type_name: event_type.dds_name.clone(),
            type_hash: event_type.key_hash_component(),
            qos: "::,1000:,:,:,,".into(),
        },
        &parameter_events_qos(),
        8,
        64 * 1024,
        Arc::new(|bytes: &[u8]| Ok(bytes.to_vec())),
    )
    .await
    .unwrap();

    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    let server = ParameterServer::declare(
        &node,
        &NodeName::new("/robot", "arm").unwrap(),
        &types,
        vec![("speed".into(), ParameterValue::Double(1.5))],
        Some(Box::new(|name, value| {
            if name == "speed" && !matches!(value, ParameterValue::Double(_)) {
                Err("speed must stay a double".into())
            } else {
                Ok(())
            }
        })),
    )
    .await
    .unwrap();

    // All six services and the event publisher are in the graph, under the node.
    let services: Vec<_> = [
        "get_parameters",
        "get_parameter_types",
        "set_parameters",
        "set_parameters_atomically",
        "list_parameters",
        "describe_parameters",
    ]
    .iter()
    .map(|service| format!("{NODE}/{service}"))
    .collect();
    wait_for_graph(&context, |snapshot| {
        let names = |kind| {
            snapshot
                .entities
                .iter()
                .filter(move |entity| entity.token.kind == kind && entity.token.node_name == "arm")
                .filter_map(|entity| entity.token.topic.as_ref().map(|topic| topic.name.clone()))
                .collect::<Vec<_>>()
        };
        services
            .iter()
            .all(|service| names(EntityKind::Service).contains(service))
            && names(EntityKind::Publisher).contains(&"/parameter_events".to_string())
    })
    .await;

    let get: GetParametersResponse = call(
        &node,
        "get_parameters",
        "GetParameters",
        &GetParametersRequest {
            names: vec!["speed".into(), "missing".into()],
        },
    )
    .await;
    assert_eq!(get.values.len(), 2);
    assert_eq!(get.values[0].ptype, raw::ParameterType::DOUBLE);
    assert_eq!(get.values[0].double_value, 1.5);
    assert_eq!(get.values[1].ptype, raw::ParameterType::NOT_SET);

    let types: GetParameterTypesResponse = call(
        &node,
        "get_parameter_types",
        "GetParameterTypes",
        &GetParameterTypesRequest {
            names: vec!["speed".into(), "use_sim_time".into(), "missing".into()],
        },
    )
    .await;
    assert_eq!(
        types.values,
        [
            raw::ParameterType::DOUBLE,
            raw::ParameterType::BOOL,
            raw::ParameterType::NOT_SET
        ]
    );

    let set: SetParametersResponse = call(
        &node,
        "set_parameters",
        "SetParameters",
        &SetParametersRequest {
            parameter: vec![
                parameter("speed", ParameterValue::Double(2.0)),
                parameter("speed", ParameterValue::String("fast".into())),
                parameter("missing", ParameterValue::Integer(1)),
                parameter("use_sim_time", ParameterValue::Integer(1)),
            ],
        },
    )
    .await;
    let results: Vec<_> = set.results.iter().map(|result| result.successful).collect();
    assert_eq!(results, [true, false, false, false]);
    assert_eq!(set.results[1].reason, "speed must stay a double");
    assert_eq!(
        set.results[2].reason,
        "Setting undeclared parameter 'missing' is not allowed."
    );
    assert_eq!(server.get("speed"), Some(ParameterValue::Double(2.0)));

    // The accepted set is published; the rejected ones aren't.
    let event = tokio::time::timeout(Duration::from_secs(5), events.recv_async())
        .await
        .unwrap()
        .unwrap();
    let event: ParameterEvent = deserialize_cdr(&event.0).unwrap();
    assert_eq!(event.node, NODE);
    assert!(event.stamp.0 > 0);
    assert!(event.new_parameters.is_empty() && event.deleted_parameters.is_empty());
    assert_eq!(event.changed_parameters.len(), 1);
    assert_eq!(event.changed_parameters[0].name, "speed");
    assert_eq!(event.changed_parameters[0].value.double_value, 2.0);

    // Atomically: one bad value and nothing is set.
    let atomic: SetParametersAtomicallyResponse = call(
        &node,
        "set_parameters_atomically",
        "SetParametersAtomically",
        &SetParametersRequest {
            parameter: vec![
                parameter("speed", ParameterValue::Double(3.0)),
                parameter("missing", ParameterValue::Integer(1)),
            ],
        },
    )
    .await;
    assert!(!atomic.result.successful);
    assert_eq!(server.get("speed"), Some(ParameterValue::Double(2.0)));
    let atomic: SetParametersAtomicallyResponse = call(
        &node,
        "set_parameters_atomically",
        "SetParametersAtomically",
        &SetParametersRequest {
            parameter: vec![
                parameter("speed", ParameterValue::Double(3.0)),
                parameter("use_sim_time", ParameterValue::Boolean(true)),
            ],
        },
    )
    .await;
    assert!(atomic.result.successful);
    assert_eq!(server.get("speed"), Some(ParameterValue::Double(3.0)));
    assert_eq!(
        server.get("use_sim_time"),
        Some(ParameterValue::Boolean(true))
    );

    let list: ListParametersResponse = call(
        &node,
        "list_parameters",
        "ListParameters",
        &ListParametersRequest {
            prefixes: vec![],
            depth: 0,
        },
    )
    .await;
    assert_eq!(list.result.names, ["speed", "use_sim_time"]);
    let list: ListParametersResponse = call(
        &node,
        "list_parameters",
        "ListParameters",
        &ListParametersRequest {
            prefixes: vec!["use_".into()],
            depth: 0,
        },
    )
    .await;
    assert_eq!(list.result.names, ["use_sim_time"]);

    let described: DescribeParametersResponse = call(
        &node,
        "describe_parameters",
        "DescribeParameters",
        &DescribeParametersRequest {
            names: vec!["speed".into(), "missing".into()],
        },
    )
    .await;
    assert_eq!(described.values[0].name, "speed");
    assert_eq!(described.values[0].r#type, raw::ParameterType::DOUBLE);
    assert_eq!(described.values[1].r#type, raw::ParameterType::NOT_SET);

    // A local set goes through the same checks and is published too.
    assert!(
        server
            .set("speed", ParameterValue::Integer(4))
            .await
            .is_err()
    );
    server
        .set("speed", ParameterValue::Double(4.0))
        .await
        .unwrap();
    assert_eq!(next_speed(&events, 4.0).await, 4.0);

    // Dropping the server takes its services out of the graph.
    drop(server);
    wait_for_graph(&context, |snapshot| {
        !snapshot.entities.iter().any(|entity| {
            entity.token.kind == EntityKind::Service && entity.token.node_name == "arm"
        })
    })
    .await;
}

/// Waits for the event that sets `speed` to `expected`, skipping earlier ones.
async fn next_speed(events: &NodeSubscription<Vec<u8>>, expected: f64) -> f64 {
    loop {
        let event = tokio::time::timeout(Duration::from_secs(5), events.recv_async())
            .await
            .unwrap()
            .unwrap();
        let event: ParameterEvent = deserialize_cdr(&event.0).unwrap();
        if let Some(speed) = event
            .changed_parameters
            .iter()
            .find(|parameter| parameter.name == "speed")
            .filter(|parameter| parameter.value.double_value == expected)
        {
            return speed.value.double_value;
        }
    }
}

async fn wait_for_graph(context: &Context, predicate: impl Fn(&GraphSnapshot) -> bool) {
    tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            let snapshot = context.graph.snapshot();
            if predicate(&snapshot) {
                break;
            }
            context
                .graph
                .wait_for_change(snapshot.generation)
                .await
                .expect("graph closed while waiting for a change");
        }
    })
    .await
    .expect("timed out waiting for the graph to reach the expected state");
}

/// Sets that race still publish their events in the order they were stored, a
/// panicking validator rejects the set instead of stopping the services, and an
/// empty set publishes nothing.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn concurrent_sets_publish_in_store_order() {
    let context = Context::open(ContextOptions {
        domain_id: 45,
        config_uri: None,
    })
    .await
    .unwrap();
    let node = context
        .create_node("zid", "nid", "/", "/robot", "race")
        .await
        .unwrap();
    let event_type = resolve_message(
        RmwZenohCompatibility::Humble,
        "rcl_interfaces",
        "ParameterEvent",
        &resolver(),
    )
    .unwrap();
    let events = NodeSubscription::declare(
        &node,
        DataKey::new(node.domain(), "/parameter_events", &event_type)
            .unwrap()
            .as_str(),
        TopicToken {
            name: "/parameter_events".into(),
            type_name: event_type.dds_name.clone(),
            type_hash: event_type.key_hash_component(),
            qos: "::,1000:,:,:,,".into(),
        },
        &parameter_events_qos(),
        4096,
        64 * 1024,
        Arc::new(|bytes: &[u8]| Ok(bytes.to_vec())),
    )
    .await
    .unwrap();
    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    let server = Arc::new(
        ParameterServer::declare(
            &node,
            &NodeName::new("/robot", "race").unwrap(),
            &types,
            vec![("speed".into(), ParameterValue::Double(0.0))],
            Some(Box::new(|_, value| {
                if value == &ParameterValue::Double(-1.0) {
                    panic!("validator bug");
                }
                Ok(())
            })),
        )
        .await
        .unwrap(),
    );

    for round in 0..20 {
        let tasks: Vec<_> = (0..8)
            .map(|task| {
                let server = server.clone();
                tokio::spawn(async move {
                    let value = f64::from(round * 8 + task);
                    server
                        .set("speed", ParameterValue::Double(value))
                        .await
                        .unwrap();
                })
            })
            .collect();
        for task in tasks {
            task.await.unwrap();
        }
        let mut last = None;
        for _ in 0..8 {
            let event = tokio::time::timeout(Duration::from_secs(5), events.recv_async())
                .await
                .unwrap()
                .unwrap();
            let event: ParameterEvent = deserialize_cdr(&event.0).unwrap();
            assert_eq!(event.node, "/robot/race");
            last = Some(event.changed_parameters[0].value.double_value);
        }
        let Some(ParameterValue::Double(stored)) = server.get("speed") else {
            panic!("speed is not a double");
        };
        assert_eq!(last, Some(stored), "round {round}");
    }

    // A panicking validator rejects the value; the services keep answering.
    let error = server
        .set("speed", ParameterValue::Double(-1.0))
        .await
        .unwrap_err();
    assert!(error.contains("validator"), "{error}");
    let get: GetParametersResponse = call_on(
        &node,
        "/robot/race",
        "get_parameters",
        "GetParameters",
        &GetParametersRequest {
            names: vec!["speed".into()],
        },
    )
    .await;
    assert_eq!(get.values.len(), 1);

    // An empty atomic set changes nothing and publishes no event.
    let atomic: SetParametersAtomicallyResponse = call_on(
        &node,
        "/robot/race",
        "set_parameters_atomically",
        "SetParametersAtomically",
        &SetParametersRequest { parameter: vec![] },
    )
    .await;
    assert!(atomic.result.successful);
    assert!(
        tokio::time::timeout(Duration::from_millis(300), events.recv_async())
            .await
            .is_err(),
        "an empty set published an event"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn declare_forces_use_sim_time_and_queues_a_burst() {
    let context = Context::open(ContextOptions {
        domain_id: 46,
        config_uri: None,
    })
    .await
    .unwrap();
    let node = context
        .create_node("zid", "nid", "/", "/robot", "burst")
        .await
        .unwrap();
    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    // ros2-client always declares `use_sim_time` as `false`, replacing a
    // declared value.
    let _server = ParameterServer::declare(
        &node,
        &NodeName::new("/robot", "burst").unwrap(),
        &types,
        vec![("use_sim_time".into(), ParameterValue::Double(1.0))],
        None,
    )
    .await
    .unwrap();
    let get: GetParametersResponse = call_on(
        &node,
        "/robot/burst",
        "get_parameters",
        "GetParameters",
        &GetParametersRequest {
            names: vec!["use_sim_time".into()],
        },
    )
    .await;
    assert_eq!(
        get.values
            .into_iter()
            .map(ParameterValue::from)
            .collect::<Vec<_>>(),
        [ParameterValue::Boolean(false)]
    );

    // The services advertise a history depth of 1000, so a burst of 500
    // requests is queued, not dropped.
    let identity = resolve_service(
        RmwZenohCompatibility::Humble,
        "rcl_interfaces",
        "GetParameters",
        &resolver(),
    )
    .unwrap();
    let name = "/robot/burst/get_parameters".to_owned();
    let key = DataKey::new(node.domain(), &name, &identity).unwrap();
    let client = Arc::new(
        NodeServiceClient::declare(
            &node,
            key.as_str(),
            TopicToken {
                name,
                type_name: identity.dds_name.clone(),
                type_hash: identity.key_hash_component(),
                qos: "::,1000:,:,:,,".into(),
            },
            1024,
        )
        .await
        .unwrap(),
    );
    let request = serialize_cdr(&GetParametersRequest {
        names: vec!["use_sim_time".into()],
    })
    .unwrap();
    let calls: Vec<_> = (0..500)
        .map(|_| {
            let client = client.clone();
            let request = request.clone();
            tokio::spawn(async move { client.call(request, Duration::from_secs(5)).await })
        })
        .collect();
    for call in calls {
        call.await.unwrap().unwrap();
    }
}

/// The services take turns: a `set_parameters` request queued behind a burst
/// of `get_parameters` requests is answered long before the burst is done,
/// so a busy service can't starve the others.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_set_is_answered_during_a_get_burst() {
    let context = Context::open(ContextOptions {
        domain_id: 47,
        config_uri: None,
    })
    .await
    .unwrap();
    let node = context
        .create_node("zid", "nid", "/", "/robot", "turns")
        .await
        .unwrap();
    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    let _server = ParameterServer::declare(
        &node,
        &NodeName::new("/robot", "turns").unwrap(),
        &types,
        vec![("speed".into(), ParameterValue::Double(1.0))],
        None,
    )
    .await
    .unwrap();
    let identity = resolve_service(
        RmwZenohCompatibility::Humble,
        "rcl_interfaces",
        "GetParameters",
        &resolver(),
    )
    .unwrap();
    let name = "/robot/turns/get_parameters".to_owned();
    let key = DataKey::new(node.domain(), &name, &identity).unwrap();
    let client = Arc::new(
        NodeServiceClient::declare(
            &node,
            key.as_str(),
            TopicToken {
                name,
                type_name: identity.dds_name.clone(),
                type_hash: identity.key_hash_component(),
                qos: "::,1000:,:,:,,".into(),
            },
            1024,
        )
        .await
        .unwrap(),
    );
    let request = serialize_cdr(&GetParametersRequest {
        names: vec!["speed".into()],
    })
    .unwrap();
    // Declared before the burst: declaring a client takes time, and doing it
    // after the gets were spawned would let a slow runner answer hundreds of
    // them before the set is even sent, which says nothing about the services
    // taking turns.
    let set_client = declare_client(&node, "/robot/turns", "set_parameters", "SetParameters").await;
    let answered = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let gets: Vec<_> = (0..900)
        .map(|_| {
            let (client, request, answered) = (client.clone(), request.clone(), answered.clone());
            tokio::spawn(async move {
                client.call(request, Duration::from_secs(20)).await.unwrap();
                answered.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            })
        })
        .collect();
    // Send the set once the burst is being served, so it queues behind it. Sent
    // earlier it could reach the server before the gets, and a service that
    // starved it would pass.
    tokio::time::timeout(Duration::from_secs(5), async {
        while answered.load(std::sync::atomic::Ordering::SeqCst) == 0 {
            tokio::task::yield_now().await;
        }
    })
    .await
    .expect("the burst was never served");
    let answered_at_send = answered.load(std::sync::atomic::Ordering::SeqCst);
    let response = set_client
        .call(
            serialize_cdr(&SetParametersRequest {
                parameter: vec![parameter("speed", ParameterValue::Double(2.0))],
            })
            .unwrap(),
            Duration::from_secs(5),
        )
        .await
        .unwrap();
    let set: SetParametersResponse = deserialize_cdr(&response).unwrap();
    let answered_meanwhile = answered.load(std::sync::atomic::Ordering::SeqCst) - answered_at_send;
    assert!(set.results[0].successful);
    for get in gets {
        get.await.unwrap();
    }
    // Gets still waiting when the set was sent. A service that takes turns
    // answers the set right after the get in progress, so the gets queued at
    // the server when the set arrived are still unanswered when its reply
    // comes back. One that served the burst before the set answers all of
    // them first, because the set reaches the server behind every get. Only
    // the gets answered between sending the set and its reply count, and the
    // bound is relative to those still waiting.
    //
    // The bound can't be tighter than "a clear share stayed unanswered": gets
    // still in transit when the set was sent arrive ahead of it, and the
    // server must answer them first however fairly it takes turns. On a slow
    // runner that is most of the burst (a Windows nightly answered 531 of 899
    // with a fair server, #4284), whereas a server patched to always serve
    // `get_parameters` first left at most ~5% unanswered in local runs.
    let waiting = 900 - answered_at_send;
    if waiting < 450 {
        // Most of the burst was gone before the set could be sent (a slow
        // runner), so there is little left for the set to queue behind and
        // this run cannot show the services taking turns. Say so instead of
        // passing silently.
        eprintln!(
            "inconclusive: {answered_at_send} of 900 gets were already answered when the set \
             was sent, only {waiting} were still waiting"
        );
    } else {
        assert!(
            answered_meanwhile <= waiting - waiting / 10,
            "{answered_meanwhile} of the {waiting} gets still waiting were answered while the \
             set waited: the set was answered only after nearly the whole burst"
        );
    }
}

/// A dora node reads and tunes another node's parameters through
/// `transport::parameters::ParameterClient` (#4297).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_parameter_client_reaches_another_nodes_parameters() {
    use dora_ros2_bridge::transport::{
        parameters::{ParameterChange, ParameterClient},
        zenoh::parameters::ParameterClient as ZenohParameterClient,
    };

    const TIMEOUT: Duration = Duration::from_secs(5);
    let context = Context::open(ContextOptions {
        domain_id: 48,
        config_uri: None,
    })
    .await
    .unwrap();
    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    let host = |namespace: &'static str, name: &'static str| {
        let context = &context;
        let types = &types;
        async move {
            let node = context
                .create_node("zid", name, "/", namespace, name)
                .await
                .unwrap();
            let server = ParameterServer::declare(
                &node,
                &NodeName::new(namespace, name).unwrap(),
                types,
                vec![
                    ("speed".into(), ParameterValue::Double(1.5)),
                    ("gains".into(), ParameterValue::DoubleArray(vec![1.0, 2.0])),
                ],
                Some(Box::new(|name, value| {
                    if name == "speed" && !matches!(value, ParameterValue::Double(_)) {
                        Err("speed must stay a double".into())
                    } else {
                        Ok(())
                    }
                })),
            )
            .await
            .unwrap();
            (node, server)
        }
    };
    let (_arm, arm) = host("/robot", "arm").await;
    // Another node's parameter events, which the client must leave out.
    let (_other, other) = host("/robot", "other").await;

    let tuner = context
        .create_node("zid", "tuner", "/", "/tools", "tuner")
        .await
        .unwrap();
    let zenoh_client = ZenohParameterClient::declare(&tuner, NODE, &types)
        .await
        .unwrap();
    zenoh_client
        .wait_for_services(&tuner, Duration::from_secs(10))
        .await
        .unwrap();
    let client = ParameterClient::Zenoh(Box::new(zenoh_client));
    assert_eq!(client.target(), NODE);

    let names = |names: &[&str]| {
        names
            .iter()
            .map(|name| name.to_string())
            .collect::<Vec<_>>()
    };
    assert_eq!(
        client
            .get(&names(&["speed", "missing"]), TIMEOUT)
            .await
            .unwrap(),
        [Some(ParameterValue::Double(1.5)), None]
    );
    assert_eq!(
        client
            .get_types(&names(&["speed", "use_sim_time", "missing"]), TIMEOUT)
            .await
            .unwrap(),
        [
            raw::ParameterType::DOUBLE,
            raw::ParameterType::BOOL,
            raw::ParameterType::NOT_SET
        ]
    );
    let mut listed = client.list(vec![], 0, TIMEOUT).await.unwrap().names;
    listed.sort();
    assert_eq!(listed, ["gains", "speed", "use_sim_time"]);
    let described = client.describe(&names(&["speed"]), TIMEOUT).await.unwrap();
    assert_eq!(described.len(), 1);
    let speed = described[0].as_ref().unwrap();
    assert_eq!(speed.name, "speed");
    assert_eq!(speed.r#type, raw::ParameterType::DOUBLE);
    // dora's server answers a NOT_SET descriptor for an undeclared name.
    let missing = client
        .describe(&names(&["missing"]), TIMEOUT)
        .await
        .unwrap();
    assert!(missing[0].is_none(), "{missing:?}");

    // A change on the other node is not reported.
    other
        .set("speed", ParameterValue::Double(5.0))
        .await
        .unwrap();
    let results = client
        .set(
            vec![
                ("speed".into(), ParameterValue::Double(2.0)),
                ("speed".into(), ParameterValue::String("fast".into())),
            ],
            TIMEOUT,
        )
        .await
        .unwrap();
    assert_eq!(results, [Ok(()), Err("speed must stay a double".into())]);
    assert_eq!(arm.get("speed"), Some(ParameterValue::Double(2.0)));
    let change = tokio::time::timeout(TIMEOUT, client.next_change())
        .await
        .expect("a parameter event")
        .unwrap();
    assert_eq!(
        change,
        ParameterChange {
            new: vec![],
            changed: vec![("speed".into(), ParameterValue::Double(2.0))],
            deleted: vec![],
        }
    );

    let atomic = client
        .set_atomically(
            vec![
                ("speed".into(), ParameterValue::Double(3.0)),
                ("gains".into(), ParameterValue::DoubleArray(vec![3.0])),
            ],
            TIMEOUT,
        )
        .await
        .unwrap();
    assert_eq!(atomic, Ok(()));
    let change = tokio::time::timeout(TIMEOUT, client.next_change())
        .await
        .expect("a parameter event")
        .unwrap();
    assert_eq!(change.changed.len(), 2);
    assert!(client.try_next_change().unwrap().is_none());
}

/// `Duration::MAX` (no timeout) is a valid timeout for every
/// `ParameterClient` call. The client turns it into a deadline, which must
/// not overflow `Instant`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_parameter_client_accepts_an_unbounded_timeout() {
    use dora_ros2_bridge::transport::{
        parameters::ParameterClient, zenoh::parameters::ParameterClient as ZenohParameterClient,
    };

    let context = Context::open(ContextOptions {
        domain_id: 49,
        config_uri: None,
    })
    .await
    .unwrap();
    let types = ParameterTypes::resolve(RmwZenohCompatibility::Humble, &resolver()).unwrap();
    let arm = context
        .create_node("zid", "arm", "/", "/robot", "arm")
        .await
        .unwrap();
    let _server = ParameterServer::declare(
        &arm,
        &NodeName::new("/robot", "arm").unwrap(),
        &types,
        vec![("speed".into(), ParameterValue::Double(1.5))],
        None,
    )
    .await
    .unwrap();

    let tuner = context
        .create_node("zid", "tuner", "/", "/tools", "tuner")
        .await
        .unwrap();
    let zenoh_client = ZenohParameterClient::declare(&tuner, NODE, &types)
        .await
        .unwrap();
    zenoh_client
        .wait_for_services(&tuner, Duration::MAX)
        .await
        .unwrap();
    let client = ParameterClient::Zenoh(Box::new(zenoh_client));

    let speed = vec!["speed".to_string()];
    assert_eq!(
        client.get(&speed, Duration::MAX).await.unwrap(),
        [Some(ParameterValue::Double(1.5))]
    );
    assert_eq!(
        client.get_types(&speed, Duration::MAX).await.unwrap(),
        [raw::ParameterType::DOUBLE]
    );
    let described = client.describe(&speed, Duration::MAX).await.unwrap();
    assert_eq!(described.len(), 1);
    assert_eq!(
        client
            .set(
                vec![("speed".into(), ParameterValue::Double(2.0))],
                Duration::MAX
            )
            .await
            .unwrap(),
        [Ok(())]
    );
}
