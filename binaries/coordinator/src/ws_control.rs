use crate::{Event, control::ControlEvent};
use axum::extract::ws::{Message, WebSocket};
use dora_message::{
    TOPIC_DATA_PROTOCOL_VERSION,
    cli_to_coordinator::{ControlRequest, check_cli_version},
    common::Timestamped,
    coordinator_to_cli::ControlRequestReply,
    current_crate_version,
    daemon_to_daemon::InterDaemonEvent,
    metadata::{FRAMING, FRAMING_ARROW_IPC, Metadata, MetadataParameters, Parameter},
    ws_protocol::{WsRequest, WsResponse},
};
use futures::{SinkExt, StreamExt};
use std::{
    net::{IpAddr, Ipv4Addr, SocketAddr},
    sync::Arc,
};
use tokio::sync::{mpsc, oneshot};
use uuid::Uuid;

/// Maximum topics allowed in a single TopicSubscribe request.
const MAX_TOPICS_PER_SUBSCRIBE: usize = 64;

/// Whether a client's advertised binary-frame encoding is one we can serve.
///
/// `Err` carries the rejection message. Split out from the request handler so
/// the decision is testable without a live WebSocket — the handler itself only
/// runs inside `handle_control_ws`.
fn check_topic_protocol(client_version: Option<u16>) -> Result<(), String> {
    if client_version == Some(TOPIC_DATA_PROTOCOL_VERSION) {
        Ok(())
    } else {
        Err(dora_message::topic_protocol_mismatch_message(
            "client",
            client_version,
        ))
    }
}

/// Maximum concurrent topic subscriptions per WebSocket connection.
const MAX_SUBSCRIPTIONS_PER_CONNECTION: usize = 16;

/// Serialize a `WsResponse` and send it over the WS connection.
/// Returns `Err` if the WS send fails (connection closed).
async fn send_ws_response(
    ws_tx: &mut futures::stream::SplitSink<WebSocket, Message>,
    resp: &WsResponse,
) -> Result<(), ()> {
    let json = match serde_json::to_string(resp) {
        Ok(s) => s,
        Err(e) => {
            tracing::error!("failed to serialize WsResponse: {e}");
            return Err(());
        }
    };
    ws_tx.send(Message::Text(json.into())).await.map_err(|_| ())
}

/// Send the standard reply for a log-subscribe request: `{"subscribed": true}`
/// when the target existed, or an error carrying `not_found_msg` otherwise.
/// Shared by the `LogSubscribe` and `BuildLogSubscribe` handlers, which differ
/// only in the event they emit and this message.
async fn send_subscribe_reply(
    ws_tx: &mut futures::stream::SplitSink<WebSocket, Message>,
    req_id: Uuid,
    found: bool,
    not_found_msg: impl FnOnce() -> String,
) -> Result<(), ()> {
    let resp = if found {
        WsResponse::ok(req_id, serde_json::json!({"subscribed": true}))
    } else {
        WsResponse::err(req_id, not_found_msg())
    };
    send_ws_response(ws_tx, &resp).await
}

/// Format a `WsResponse`-shaped JSON envelope using `serde_json::to_string`.
///
/// Used instead of `send_ws_response` where the reply is already a concrete
/// type: it serializes straight into the envelope rather than materializing an
/// intermediate `serde_json::Value` for the `WsResponse::result` field.
fn format_response_json(id: Uuid, reply: &impl serde::Serialize) -> String {
    match serde_json::to_string(reply) {
        Ok(result_json) => {
            format!(r#"{{"id":"{id}","result":{result_json}}}"#)
        }
        Err(e) => {
            let err_json = serde_json::to_string(&format!("{e}"))
                .unwrap_or_else(|_| "\"serialization error\"".to_string());
            format!(r#"{{"id":"{id}","error":{err_json}}}"#)
        }
    }
}

/// Push one log line to the CLI.
async fn send_log_line(
    ws_tx: &mut futures::stream::SplitSink<WebSocket, Message>,
    log_json: String,
) -> Result<(), ()> {
    ws_tx
        .send(Message::Text(log_json.into()))
        .await
        .map_err(|_| ())
}

/// Push one topic data frame to the CLI as `subscription_id ++ payload`.
async fn send_topic_frame(
    ws_tx: &mut futures::stream::SplitSink<WebSocket, Message>,
    frame: crate::topic_subscriber::TopicFrame,
) -> Result<(), ()> {
    let mut data = Vec::with_capacity(16 + frame.payload.len());
    data.extend_from_slice(&frame.subscription_id.into_bytes());
    data.extend_from_slice(&frame.payload);
    ws_tx
        .send(Message::Binary(data.into()))
        .await
        .map_err(|_| ())
}

/// Wait for a control request's reply while still draining the connection's
/// pushed log lines and topic frames to the CLI.
///
/// The coordinator event loop fills `log_rx` and `binary_rx` and only this
/// connection empties them. Awaiting the reply alone would leave them
/// undrained for as long as the request takes, which for `WaitForBuild` or
/// `Stop` is the whole build or shutdown: live log lines past
/// `MAX_QUEUED_LOG_BYTES` would be dropped, and once the 64 `binary_rx`
/// frames are full every further topic frame would be dropped, and the
/// subscription closed after `MAX_TOPIC_SUBSCRIBER_STALL`.
///
/// `Err` means the WebSocket send failed (the connection is gone).
async fn await_reply_forwarding_pushes(
    mut reply_rx: oneshot::Receiver<eyre::Result<ControlRequestReply>>,
    ws_tx: &mut futures::stream::SplitSink<WebSocket, Message>,
    log_rx: &mut crate::log_subscriber::LogQueue,
    binary_rx: &mut mpsc::Receiver<crate::topic_subscriber::TopicFrame>,
) -> Result<ControlRequestReply, ()> {
    let reply = loop {
        tokio::select! {
            reply = &mut reply_rx => break reply,
            Some(log_json) = log_rx.recv() => send_log_line(ws_tx, log_json).await?,
            Some(frame) = binary_rx.recv() => send_topic_frame(ws_tx, frame).await?,
        }
    };
    // Lines the event loop queued before answering belong ahead of the
    // reply: a CLI that exits on it would lose them. Flush only what is queued
    // now, though: draining until empty would let a producer that outpaces the
    // socket hold the reply back for as long as its burst lasts.
    for _ in 0..log_rx.len() {
        let Some(log_json) = log_rx.try_recv() else {
            break;
        };
        send_log_line(ws_tx, log_json).await?;
    }
    for _ in 0..binary_rx.len() {
        let Ok(frame) = binary_rx.try_recv() else {
            break;
        };
        send_topic_frame(ws_tx, frame).await?;
    }
    Ok(match reply {
        Ok(Ok(reply)) => reply,
        Ok(Err(err)) => {
            tracing::error!("control request failed: {err:?}");
            // Send only the root error message to the client, not the
            // full internal chain (which may leak implementation details).
            let root = err.root_cause().to_string();
            ControlRequestReply::Error(root)
        }
        Err(_) => ControlRequestReply::Error(
            "coordinator dropped the request without a reply \
             (it may have shut down or the dataflow exited unexpectedly)"
                .to_string(),
        ),
    })
}

/// Handle a single CLI WebSocket connection on `/api/control`.
///
/// For normal requests: deserialize ControlRequest from WsRequest.params,
/// send ControlEvent to coordinator via `event_tx`, await oneshot reply, send WsResponse.
///
/// For LogSubscribe/BuildLogSubscribe: ack via WsResponse, then push WsEvent{event:"log"}
/// on the same connection.
///
/// For TopicSubscribe: register a daemon-backed debug stream via coordinator
/// and forward binary frames with `subscription_id ++ payload` format.
pub(crate) async fn handle_control_ws(
    socket: WebSocket,
    cli: crate::ws_server::PeerInfo,
    event_tx: mpsc::Sender<Event>,
    clock: Arc<dora_core::uhlc::HLC>,
) {
    let (mut ws_tx, mut ws_rx) = socket.split();
    // Log events to push back on the same WS connection. The event loop never
    // waits on it (#3794): it is bounded by bytes, and live lines past the
    // cap are dropped and reported to the reader.
    let (log_tx, mut log_rx) = crate::log_subscriber::log_queue();
    // Channel for binary topic data frames
    let (binary_tx, mut binary_rx) = crate::topic_subscriber::topic_frame_channel(64);
    let mut topic_subscriptions: Vec<Uuid> = Vec::new();
    let mut publish_session = TopicPublishSession::default();

    loop {
        tokio::select! {
            // Incoming WS messages from CLI
            msg = ws_rx.next() => {
                let Some(msg) = msg else { break };
                let msg = match msg {
                    Ok(Message::Text(text)) => text,
                    Ok(Message::Close(_)) => break,
                    Ok(Message::Ping(data)) => {
                        let _ = ws_tx.send(Message::Pong(data)).await;
                        continue;
                    }
                    Ok(_) => continue,
                    Err(e) => {
                        tracing::trace!("WS control connection error: {e}");
                        break;
                    }
                };

                let req: WsRequest = match serde_json::from_str(&msg) {
                    Ok(r) => r,
                    Err(e) => {
                        let resp = WsResponse::err(Uuid::nil(), format!("invalid request: {e}"));
                        let _ = send_ws_response(&mut ws_tx, &resp).await;
                        continue;
                    }
                };

                let control_request: ControlRequest = match ControlRequest::from_wire_value(req.params.clone()) {
                    Ok(r) => r,
                    Err(e) => {
                        let resp = WsResponse::err(req.id, format!("invalid params: {e}"));
                        let _ = send_ws_response(&mut ws_tx, &resp).await;
                        continue;
                    }
                };

                // Handle Hello / LogSubscribe / BuildLogSubscribe / TopicSubscribe / TopicUnsubscribe specially
                match &control_request {
                    ControlRequest::Hello { dora_version } => {
                        // Protocol version handshake — reply directly from
                        // this loop rather than forwarding to the event
                        // loop, so mismatched CLIs fail fast before any
                        // stateful interaction (dora-rs/adora#151).
                        let resp = match check_cli_version(dora_version) {
                            Ok(()) => {
                                let reply = ControlRequestReply::HelloOk {
                                    dora_version: current_crate_version(),
                                };
                                match serde_json::to_value(&reply) {
                                    Ok(mut val) => {
                                        // Additive capability flag on the wire JSON object;
                                        // older 1.x CLIs ignore unknown fields on `HelloOk`,
                                        // while newer CLIs detect old coordinators that would
                                        // silently drop `user_configs` / `user_config`.
                                        if let Some(obj) = val
                                            .get_mut("HelloOk")
                                            .and_then(serde_json::Value::as_object_mut)
                                        {
                                            obj.insert(
                                                "supports_node_config".into(),
                                                serde_json::Value::Bool(true),
                                            );
                                        }
                                        WsResponse::ok(req.id, val)
                                    }
                                    Err(e) => WsResponse::err(
                                        req.id,
                                        format!("failed to serialize HelloOk: {e}"),
                                    ),
                                }
                            }
                            Err(msg) => {
                                tracing::warn!("rejecting CLI with {msg}");
                                WsResponse::err(req.id, msg)
                            }
                        };
                        let _ = send_ws_response(&mut ws_tx, &resp).await;
                        continue;
                    }
                    ControlRequest::LogSubscribe { dataflow_id, level } => {
                        let (found_tx, found_rx) = oneshot::channel();
                        let _ = event_tx.send(Event::Control(ControlEvent::LogSubscribe {
                            dataflow_id: *dataflow_id,
                            level: *level,
                            sender: log_tx.clone(),
                            found_tx,
                        })).await;

                        let found = found_rx.await.unwrap_or(false);
                        let _ = send_subscribe_reply(
                            &mut ws_tx,
                            req.id,
                            found,
                            || format!("no running dataflow with id {dataflow_id}"),
                        )
                        .await;
                        continue;
                    }
                    ControlRequest::BuildLogSubscribe { build_id, level } => {
                        let (found_tx, found_rx) = oneshot::channel();
                        let _ = event_tx.send(Event::Control(ControlEvent::BuildLogSubscribe {
                            build_id: *build_id,
                            level: *level,
                            sender: log_tx.clone(),
                            found_tx,
                        })).await;

                        let found = found_rx.await.unwrap_or(false);
                        let _ = send_subscribe_reply(
                            &mut ws_tx,
                            req.id,
                            found,
                            || format!("no running build with id {build_id}"),
                        )
                        .await;
                        continue;
                    }
                    ControlRequest::TopicSubscribe {
                        dataflow_id,
                        topics,
                        protocol_version,
                        ..
                    } => {
                        // Reject before doing any work: the frames this
                        // subscription would produce are positionally encoded,
                        // so a client on the other encoding misparses them
                        // instead of erroring (dora-rs/dora#3153).
                        if let Err(msg) = check_topic_protocol(*protocol_version) {
                            let resp = WsResponse::err(req.id, msg);
                            let _ = send_ws_response(&mut ws_tx, &resp).await;
                            continue;
                        }

                        // Validate topic count
                        if topics.len() > MAX_TOPICS_PER_SUBSCRIBE {
                            let resp = WsResponse::err(
                                req.id,
                                format!(
                                    "too many topics ({}, max {})",
                                    topics.len(),
                                    MAX_TOPICS_PER_SUBSCRIBE
                                ),
                            );
                            let _ = send_ws_response(&mut ws_tx, &resp).await;
                            continue;
                        }

                        // Validate subscription count. The coordinator drops
                        // subscribers without telling this list (a stalled
                        // reader evicted, the dataflow ended), so free the
                        // slots of those before refusing (dora-rs/dora#3872).
                        if topic_subscriptions.len() >= MAX_SUBSCRIPTIONS_PER_CONNECTION {
                            let (live_tx, live_rx) = oneshot::channel();
                            let _ = event_tx
                                .send(Event::Control(ControlEvent::TopicSubscriptionsLive {
                                    subscription_ids: topic_subscriptions.clone(),
                                    live_tx,
                                }))
                                .await;
                            if let Ok(live) = live_rx.await {
                                topic_subscriptions = live;
                            }
                        }
                        if topic_subscriptions.len() >= MAX_SUBSCRIPTIONS_PER_CONNECTION {
                            let resp = WsResponse::err(
                                req.id,
                                format!(
                                    "too many active subscriptions ({}, max {})",
                                    topic_subscriptions.len(),
                                    MAX_SUBSCRIPTIONS_PER_CONNECTION
                                ),
                            );
                            let _ = send_ws_response(&mut ws_tx, &resp).await;
                            continue;
                        }

                        let (done_tx, done_rx) = oneshot::channel();
                        let _ = event_tx.send(Event::Control(ControlEvent::TopicSubscribe {
                            dataflow_id: *dataflow_id,
                            topics: topics.clone(),
                            sender: binary_tx.clone(),
                            done_tx,
                        })).await;

                        let subscription_id = match done_rx.await {
                            Ok(Ok(subscription_id)) => {
                                topic_subscriptions.push(subscription_id);
                                subscription_id
                            }
                            Ok(Err(err)) => {
                                let resp = WsResponse::err(req.id, err);
                                let _ = send_ws_response(&mut ws_tx, &resp).await;
                                continue;
                            }
                            Err(_) => {
                                let resp = WsResponse::err(
                                    req.id,
                                    "topic subscribe request dropped before completion".to_string(),
                                );
                                let _ = send_ws_response(&mut ws_tx, &resp).await;
                                continue;
                            }
                        };

                        let reply = ControlRequestReply::TopicSubscribed {
                            subscription_id,
                            protocol_version: Some(TOPIC_DATA_PROTOCOL_VERSION),
                        };
                        let resp_json = format_response_json(req.id, &reply);
                        if ws_tx.send(Message::Text(resp_json.into())).await.is_err() {
                            break;
                        }
                        continue;
                    }
                    ControlRequest::TopicUnsubscribe { subscription_id } => {
                        // Only this connection's own subscriptions may be torn
                        // down: the event loop looks the id up across every
                        // dataflow, so forwarding a foreign id would silently
                        // stop another client's stream (dora-rs/dora#3873).
                        let before = topic_subscriptions.len();
                        topic_subscriptions.retain(|active| active != subscription_id);
                        if topic_subscriptions.len() == before {
                            let resp = WsResponse::err(
                                req.id,
                                format!(
                                    "no active topic subscription with id {subscription_id} on this connection (it may already have ended)"
                                ),
                            );
                            let _ = send_ws_response(&mut ws_tx, &resp).await;
                            continue;
                        }
                        let (done_tx, done_rx) = oneshot::channel();
                        let _ = event_tx
                            .send(Event::Control(ControlEvent::TopicUnsubscribe {
                                subscription_id: *subscription_id,
                                done_tx,
                            }))
                            .await;
                        let _ = done_rx.await;
                        let resp = WsResponse::ok(
                            req.id,
                            serde_json::json!({"unsubscribed": true, "subscription_id": subscription_id}),
                        );
                        let _ = send_ws_response(&mut ws_tx, &resp).await;
                        continue;
                    }
                    ControlRequest::TopicPublish {
                        dataflow_id,
                        node_id,
                        output_id,
                        data_json,
                    } => {
                        // Validate that the dataflow has debug publishing enabled
                        let (found_tx, found_rx) = oneshot::channel();
                        let _ = event_tx.send(Event::Control(ControlEvent::TopicCheck {
                            dataflow_id: *dataflow_id,
                            node_id: node_id.clone(),
                            output_id: output_id.clone(),
                            found_tx,
                        })).await;
                        let Some(resolved_output_id) = found_rx.await.ok().flatten() else {
                            let resp = WsResponse::err(
                                req.id,
                                format!(
                                    "dataflow {dataflow_id} not found, output unavailable, or topic publish requires `debug.enable_debug_inspection: true`"
                                ),
                            );
                            let _ = send_ws_response(&mut ws_tx, &resp).await;
                            continue;
                        };

                        let resp = match publish_topic(
                            *dataflow_id,
                            node_id,
                            &resolved_output_id,
                            data_json,
                            &clock,
                            &mut publish_session,
                        )
                        .await
                        {
                            Ok(()) => {
                                let reply = ControlRequestReply::TopicPublished;
                                format_response_json(req.id, &reply)
                            }
                            Err(e) => {
                                let reply = ControlRequestReply::Error(e);
                                format_response_json(req.id, &reply)
                            }
                        };
                        if ws_tx.send(Message::Text(resp.into())).await.is_err() {
                            break;
                        }
                        continue;
                    }
                    _ => {}
                }

                // Normal request-reply
                let (reply_tx, reply_rx) = oneshot::channel();
                let event = ControlEvent::IncomingRequest {
                    request: Box::new(control_request),
                    reply_sender: reply_tx,
                };

                if event_tx.send(Event::Control(event)).await.is_err() {
                    let resp = WsResponse::err(req.id, "coordinator stopped".to_string());
                    let _ = send_ws_response(&mut ws_tx, &resp).await;
                    break;
                }

                // Keep forwarding pushed log lines and topic frames while the
                // reply is pending: `WaitForBuild` and `Stop` only answer once
                // the build or dataflow ends, and the logs they produce in the
                // meantime are pushed through this same connection.
                let Ok(reply) =
                    await_reply_forwarding_pushes(reply_rx, &mut ws_tx, &mut log_rx, &mut binary_rx)
                        .await
                else {
                    break;
                };

                let reply = fill_in_cli_ip(reply, cli);
                let stop = matches!(reply, ControlRequestReply::CoordinatorStopped);

                let resp_json = format_response_json(req.id, &reply);
                if ws_tx.send(Message::Text(resp_json.into())).await.is_err() || stop {
                    break;
                }
            }
            // Log events to push to CLI
            Some(log_json) = log_rx.recv() => {
                if send_log_line(&mut ws_tx, log_json).await.is_err() {
                    break;
                }
            }
            // Binary topic data to push to CLI
            Some(frame) = binary_rx.recv() => {
                if send_topic_frame(&mut ws_tx, frame).await.is_err() {
                    break;
                }
            }
        }
    }

    for subscription_id in topic_subscriptions {
        let (done_tx, done_rx) = oneshot::channel();
        let _ = event_tx
            .send(Event::Control(ControlEvent::TopicUnsubscribe {
                subscription_id,
                done_tx,
            }))
            .await;
        let _ = done_rx.await;
    }
}

/// The IP a peer reached the coordinator from, as compared by
/// `CliAndDefaultDaemonOnSameMachine`.
///
/// Every peer on the coordinator's own host maps to `127.0.0.1`: one that
/// connected over loopback (any spelling, `::1` included), and one that
/// dialed this host's own IP, which it then also connects *from* (`remote`
/// equals `local`). So a CLI on `127.0.0.1` and a daemon that was pointed at
/// the host's LAN IP still match. IPs are canonicalized first, since a
/// dual-stack socket reports an IPv4 peer as `::ffff:a.b.c.d`.
pub(crate) fn peer_ip(remote: SocketAddr, local: Option<SocketAddr>) -> IpAddr {
    let ip = remote.ip().to_canonical();
    let dialed_this_host = local.is_some_and(|local| local.ip().to_canonical() == ip);
    if ip.is_loopback() || dialed_this_host {
        IpAddr::V4(Ipv4Addr::LOCALHOST)
    } else {
        ip
    }
}

/// Complete a `CliAndDefaultDaemonIps` reply with the CLI's own address.
///
/// The event loop fills in the default daemon's address but cannot know the
/// CLI's, which only this connection has. The CLI treats equal IPs as "same
/// machine" and then sends its own working directory for the daemon to run
/// in, so a CLI on another host must not compare equal.
pub(crate) fn fill_in_cli_ip(
    reply: ControlRequestReply,
    cli: crate::ws_server::PeerInfo,
) -> ControlRequestReply {
    match reply {
        ControlRequestReply::CliAndDefaultDaemonIps {
            default_daemon,
            cli: None,
        } => ControlRequestReply::CliAndDefaultDaemonIps {
            default_daemon,
            cli: Some(peer_ip(cli.remote, cli.local)),
        },
        other => other,
    }
}

/// Publish JSON data as a serialized `InterDaemonEvent::Output`.
///
/// The JSON string is stored as raw UTF-8 bytes in a UInt8 Arrow array.
async fn publish_topic(
    dataflow_id: Uuid,
    node_id: &dora_message::id::NodeId,
    output_id: &dora_message::id::DataId,
    data_json: &str,
    clock: &dora_core::uhlc::HLC,
    publish: &mut TopicPublishSession,
) -> Result<(), String> {
    let topic = dora_core::topics::zenoh_daemon_control_topic(dataflow_id, node_id, output_id);

    // Encode the JSON (as a UInt8 array) into a self-describing Arrow IPC
    // stream — the framing every data-plane payload now uses, so the receiving
    // node's IPC decode reconstructs it.
    let array = arrow::array::UInt8Array::from(data_json.as_bytes().to_vec());
    let ipc_bytes = encode_topic_ipc(&array)
        .map_err(|e| format!("failed to Arrow-IPC-encode topic data: {e}"))?;
    let data = dora_message::aligned_vec::AVec::from_slice(128, &ipc_bytes);

    let mut params = MetadataParameters::new();
    params.insert(
        FRAMING.to_string(),
        Parameter::String(FRAMING_ARROW_IPC.to_string()),
    );

    let timestamp = clock.new_timestamp();
    let metadata = Metadata::from_parameters(timestamp, params);

    let event = Timestamped {
        inner: InterDaemonEvent::Output {
            dataflow_id,
            node_id: node_id.clone(),
            output_id: output_id.clone(),
            metadata,
            data: Some(data),
        },
        timestamp,
    };

    let payload = event
        .serialize()
        .map_err(|e| format!("failed to serialize event: {e}"))?;

    let session = match &mut publish.session {
        Some(session) => session,
        None => publish.session.insert(
            dora_core::topics::open_zenoh_session()
                .await
                .map_err(|e| format!("failed to open zenoh session: {e}"))?,
        ),
    };
    topic_publisher(
        session,
        &mut publish.publishers,
        topic,
        TOPIC_PUB_MATCH_TIMEOUT,
    )
    .await?
    .put(payload)
    .await
    .map_err(|e| format!("failed to publish to zenoh: {e}"))?;

    Ok(())
}

/// How long the first `topic pub` to an output on a connection waits for zenoh
/// to report a subscriber before publishing anyway (#4589).
const TOPIC_PUB_MATCH_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(1);

/// The zenoh session a control connection publishes `topic pub` data on, and
/// one publisher per control topic it has published to.
///
/// Every CLI call is a new connection, so the session is new on its first
/// publish and does not know the daemons' subscribers yet: a `put` right away
/// can reach nobody. The publisher is declared once per topic and waits for
/// that match, so later messages of the same call go straight out.
#[derive(Default)]
struct TopicPublishSession {
    session: Option<zenoh::Session>,
    publishers: std::collections::HashMap<String, zenoh::pubsub::Publisher<'static>>,
}

/// The publisher for `topic`, declared on first use. A new publisher waits up
/// to `match_timeout` for a subscriber. Without one it is still returned, since
/// zenoh may just be slow to tell; the put then reaches whoever is there.
async fn topic_publisher<'a>(
    session: &zenoh::Session,
    publishers: &'a mut std::collections::HashMap<String, zenoh::pubsub::Publisher<'static>>,
    topic: String,
    match_timeout: std::time::Duration,
) -> Result<&'a zenoh::pubsub::Publisher<'static>, String> {
    use std::collections::hash_map::Entry;
    match publishers.entry(topic) {
        Entry::Occupied(entry) => Ok(entry.into_mut()),
        Entry::Vacant(entry) => {
            let publisher = session
                .declare_publisher(entry.key().clone())
                .await
                .map_err(|e| format!("failed to declare zenoh publisher: {e}"))?;
            let deadline = tokio::time::Instant::now() + match_timeout;
            if wait_for_subscriber(&publisher, match_timeout).await {
                // A match means one receiving daemon is known, not all of
                // them: others may still be joining by gossip.
                wait_for_peers_to_settle(session, TOPIC_PUB_PEER_SETTLE, deadline).await;
            } else {
                tracing::warn!(
                    "no subscriber for `{}` after {match_timeout:?}; publishing anyway",
                    entry.key()
                );
            }
            Ok(entry.insert(publisher))
        }
    }
}

/// How long the session's set of zenoh peers must stay unchanged, after a
/// first subscriber matched, before the first `topic pub` put goes out.
const TOPIC_PUB_PEER_SETTLE: std::time::Duration = std::time::Duration::from_millis(200);

/// Waits until `session` has had the same peers for `quiet`, or until
/// `deadline`.
///
/// zenoh only says whether a publisher has *some* subscriber, and the
/// coordinator doesn't know how many daemons will subscribe. A fresh session
/// learns of the daemons one by one as it connects to them by gossip or
/// scouting, so the first match can come from one daemon while another,
/// with its own receivers, is not known yet (#4634 review). Once no new peer
/// has appeared for `quiet`, the subscribers of the peers it has are known.
async fn wait_for_peers_to_settle(
    session: &zenoh::Session,
    quiet: std::time::Duration,
    deadline: tokio::time::Instant,
) {
    let poll = quiet / 4;
    let mut peers: Vec<_> = session.info().peers_zid().await.collect();
    peers.sort_unstable();
    let mut unchanged_since = tokio::time::Instant::now();
    while unchanged_since.elapsed() < quiet && tokio::time::Instant::now() < deadline {
        tokio::time::sleep(poll).await;
        let mut now: Vec<_> = session.info().peers_zid().await.collect();
        now.sort_unstable();
        if now != peers {
            peers = now;
            unchanged_since = tokio::time::Instant::now();
        }
    }
}

/// Whether `publisher` has a matching subscriber, waiting up to `timeout` for
/// one to appear.
async fn wait_for_subscriber(
    publisher: &zenoh::pubsub::Publisher<'_>,
    timeout: std::time::Duration,
) -> bool {
    // Registered before the first read, so a match between the two is not missed.
    let Ok(listener) = publisher.matching_listener().await else {
        return false;
    };
    if publisher
        .matching_status()
        .await
        .is_ok_and(|status| status.matching())
    {
        return true;
    }
    tokio::time::timeout(timeout, async {
        while let Ok(status) = listener.recv_async().await {
            if status.matching() {
                return true;
            }
        }
        false
    })
    .await
    .unwrap_or(false)
}

/// Encode `array` into a single-column Arrow IPC stream (column named `data`),
/// matching the framing produced by `dora_node_api::arrow_utils::encode_arrow_ipc`
/// so the node-side IPC decode reconstructs it.
fn encode_topic_ipc(array: &arrow::array::UInt8Array) -> eyre::Result<Vec<u8>> {
    use arrow::datatypes::{DataType, Field, Schema};
    use arrow::ipc::writer::StreamWriter;
    use arrow::record_batch::RecordBatch;
    use eyre::Context;
    use std::sync::Arc;

    let schema = Arc::new(Schema::new(vec![Field::new("data", DataType::UInt8, true)]));
    let batch = RecordBatch::try_new(schema.clone(), vec![Arc::new(array.clone())])
        .context("failed to create RecordBatch for topic IPC encoding")?;

    let mut buf = Vec::new();
    {
        let mut writer = StreamWriter::try_new(&mut buf, &schema)
            .context("failed to create Arrow IPC StreamWriter")?;
        writer
            .write(&batch)
            .context("failed to write RecordBatch to IPC stream")?;
        writer
            .finish()
            .context("failed to finish Arrow IPC stream")?;
    }
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A connection from `remote`, accepted on the coordinator's `local`.
    pub(crate) fn peer(remote: &str, local: Option<&str>) -> crate::ws_server::PeerInfo {
        crate::ws_server::PeerInfo {
            remote: remote.parse().unwrap(),
            local: local.map(|local| local.parse().unwrap()),
        }
    }

    /// What the CLI's `cli_and_daemon_on_same_machine` concludes from the
    /// reply, given the connections the two reached the coordinator over.
    fn same_machine_via(
        cli: crate::ws_server::PeerInfo,
        daemon: Option<crate::ws_server::PeerInfo>,
    ) -> bool {
        let event_loop_reply = ControlRequestReply::CliAndDefaultDaemonIps {
            default_daemon: daemon.map(|daemon| peer_ip(daemon.remote, daemon.local)),
            cli: None,
        };
        cli_concludes_same_machine(fill_in_cli_ip(event_loop_reply, cli))
    }

    /// The CLI's check in `binaries/cli/src/common.rs`.
    pub(crate) fn cli_concludes_same_machine(reply: ControlRequestReply) -> bool {
        let ControlRequestReply::CliAndDefaultDaemonIps {
            default_daemon,
            cli,
        } = reply
        else {
            panic!("unexpected reply {reply:?}")
        };
        default_daemon.is_some() && default_daemon == cli
    }

    fn same_machine(cli: &str, daemon: Option<&str>) -> bool {
        same_machine_via(peer(cli, None), daemon.map(|daemon| peer(daemon, None)))
    }

    /// A CLI on another host must not be told it shares a machine with a
    /// daemon running next to the coordinator: it would then send its own
    /// local working directory, which does not exist on the daemon's host.
    #[test]
    fn remote_cli_is_not_on_the_default_daemons_machine() {
        assert!(!same_machine("192.0.2.7:50000", Some("127.0.0.1:40000")));
        assert!(!same_machine("192.0.2.7:50000", Some("192.0.2.8:40000")));
    }

    #[test]
    fn local_cli_is_on_the_default_daemons_machine() {
        assert!(same_machine("127.0.0.1:50000", Some("127.0.0.1:40000")));
        // Different loopback spellings are still the same host.
        assert!(same_machine("[::1]:50000", Some("127.0.0.1:40000")));
        // A dual-stack listener reports IPv4 peers as IPv4-mapped IPv6.
        assert!(same_machine(
            "[::ffff:192.0.2.7]:50000",
            Some("192.0.2.7:40000")
        ));
    }

    /// A peer that dialed the coordinator host's own IP connects from that
    /// IP too, so it is on the coordinator's host even without loopback:
    /// `dora up` on `127.0.0.1` plus a CLI pointed at the LAN IP, or the
    /// other way round, still shares the machine.
    #[test]
    fn a_peer_that_dialed_the_hosts_own_ip_is_on_the_coordinators_host() {
        let lan = Some("192.168.1.5:6013");
        assert!(same_machine_via(
            peer("127.0.0.1:50000", Some("127.0.0.1:6013")),
            Some(peer("192.168.1.5:40000", lan)),
        ));
        assert!(same_machine_via(
            peer("192.168.1.5:50000", lan),
            Some(peer("127.0.0.1:40000", Some("127.0.0.1:6013"))),
        ));
        // Another host on the same LAN is still another machine.
        assert!(!same_machine_via(
            peer("192.168.1.9:50000", lan),
            Some(peer("127.0.0.1:40000", Some("127.0.0.1:6013"))),
        ));
    }

    #[test]
    fn no_default_daemon_is_never_the_same_machine() {
        assert!(!same_machine("127.0.0.1:50000", None));
    }

    /// A request whose reply is held back -- `WaitForBuild` is answered only
    /// when the build ends -- must not stop the connection from forwarding
    /// the log lines pushed to it meanwhile. Before the fix the WS loop sat in
    /// `reply_rx.await`, so after 64 lines the coordinator's sends blocked
    /// (and in production timed out, then dropped the subscriber). Pushes no
    /// longer block, but an undrained queue still drops live lines past
    /// `MAX_QUEUED_LOG_BYTES`, so the stand-in only replies once the client
    /// has received every line: without the drain the test times out.
    #[tokio::test]
    async fn logs_keep_flowing_while_a_reply_is_pending() {
        use futures::{SinkExt as _, StreamExt as _};
        use std::time::Duration;
        use tokio_tungstenite::tungstenite::Message as ClientMessage;

        const LINES: usize = 500;
        let (all_received_tx, all_received_rx) = tokio::sync::oneshot::channel::<()>();

        let (event_tx, mut event_rx) = mpsc::channel(16);
        let clock = Arc::new(dora_core::uhlc::HLC::default());
        let app = axum::Router::new().route(
            "/",
            axum::routing::any(move |ws: axum::extract::WebSocketUpgrade| {
                let event_tx = event_tx.clone();
                let clock = clock.clone();
                async move {
                    ws.on_upgrade(move |socket| {
                        handle_control_ws(
                            socket,
                            crate::ws_server::PeerInfo {
                                remote: SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
                                local: None,
                            },
                            event_tx,
                            clock,
                        )
                    })
                }
            }),
        );
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, app).await });

        // Stand-in for the coordinator event loop: accept the log subscription,
        // then push LINES log lines and answer the pending request only after
        // the client has received all of them.
        let coordinator = tokio::spawn(async move {
            let mut log_sender = None;
            while let Some(event) = event_rx.recv().await {
                match event {
                    Event::Control(ControlEvent::BuildLogSubscribe {
                        sender, found_tx, ..
                    }) => {
                        log_sender = Some(sender);
                        let _ = found_tx.send(true);
                    }
                    Event::Control(ControlEvent::IncomingRequest { reply_sender, .. }) => {
                        let sender = log_sender.take().expect("subscribed before the request");
                        for i in 0..LINES {
                            sender
                                .push(format!("{{\"line\":{i}}}"))
                                .expect("log channel closed");
                        }
                        all_received_rx
                            .await
                            .expect("client stopped before receiving every line");
                        let _ = reply_sender.send(Ok(ControlRequestReply::TopicPublished));
                        return;
                    }
                    _ => {}
                }
            }
        });

        let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{addr}/"))
            .await
            .unwrap();
        let mut send = async |request: ControlRequest| {
            let id = Uuid::new_v4();
            let req = WsRequest {
                id,
                method: "control".into(),
                params: serde_json::to_value(&request).unwrap(),
            };
            ws.send(ClientMessage::Text(
                serde_json::to_string(&req).unwrap().into(),
            ))
            .await
            .unwrap();
            id
        };
        let build_id = dora_message::BuildId::generate();
        send(ControlRequest::BuildLogSubscribe {
            build_id,
            level: log::LevelFilter::Info,
        })
        .await;
        let wait_id = send(ControlRequest::WaitForBuild { build_id }).await;

        let mut lines = 0;
        let mut all_received_tx = Some(all_received_tx);
        loop {
            let msg = tokio::time::timeout(Duration::from_secs(30), ws.next())
                .await
                .expect("timed out waiting for the connection")
                .expect("connection closed")
                .unwrap();
            let ClientMessage::Text(text) = msg else {
                continue;
            };
            let value: serde_json::Value = serde_json::from_str(&text).unwrap();
            if value.get("line").is_some() {
                assert_eq!(value["line"], lines, "log lines must arrive in order");
                lines += 1;
                if lines == LINES
                    && let Some(tx) = all_received_tx.take()
                {
                    let _ = tx.send(());
                }
            } else if value["id"] == serde_json::json!(wait_id) {
                break;
            }
        }
        assert_eq!(lines, LINES, "every log line must reach the CLI");
        coordinator.await.unwrap();
    }

    /// The rejection has to be actionable: an operator seeing it should know
    /// which side is old without reading the source. Both arms name our
    /// version and say why a mismatch cannot simply be tolerated — binary
    /// topic frames are positionally encoded, so the wrong encoding misparses
    /// instead of erroring (dora-rs/dora#3153).
    /// The accept/reject decision itself, not just its wording: inverting or
    /// deleting the guard in the request handler must fail here.
    #[test]
    fn only_our_exact_protocol_version_is_accepted() {
        assert!(
            check_topic_protocol(Some(TOPIC_DATA_PROTOCOL_VERSION)).is_ok(),
            "our own version must be accepted"
        );
        assert!(
            check_topic_protocol(None).is_err(),
            "a pre-handshake client must be rejected, not defaulted to compatible"
        );
        for version in [0, 1, TOPIC_DATA_PROTOCOL_VERSION + 1, u16::MAX] {
            assert!(
                check_topic_protocol(Some(version)).is_err(),
                "version {version} must be rejected: binary frames are positional, \
                 so a mismatch misparses rather than failing"
            );
        }
    }

    /// The rejection must actually carry the shared explanation, not an empty
    /// or generic string — that text is what tells an operator which side is old.
    #[test]
    fn rejection_carries_the_shared_mismatch_message() {
        let err = check_topic_protocol(Some(1)).expect_err("version 1 must be rejected");
        assert_eq!(
            err,
            dora_message::topic_protocol_mismatch_message("client", Some(1)),
            "should reuse the shared message rather than a local variant"
        );
    }

    /// A peer session on loopback with scouting off, dialing `connect`.
    async fn loopback_session(connect: Option<String>) -> zenoh::Session {
        let mut config = zenoh::Config::default();
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .unwrap();
        config
            .insert_json5("listen/endpoints", r#"["tcp/127.0.0.1:0"]"#)
            .unwrap();
        if let Some(endpoint) = connect {
            config
                .insert_json5("connect/endpoints", &format!("[\"{endpoint}\"]"))
                .unwrap();
        }
        zenoh::open(config).await.unwrap()
    }

    /// #4589: the first `topic pub` of a connection runs on a session that was
    /// opened right before it. It must not `put` before zenoh knows the
    /// daemons' subscribers, or the message goes nowhere — including on a
    /// second daemon that is learned of after the first one already matched.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn first_publish_on_a_new_session_reaches_every_existing_subscriber() {
        use std::time::Duration;

        // The coordinator dials a rendezvous peer and learns of the other
        // daemon by gossip only after its session is open, as with
        // `inter_daemon_peer` or multicast scouting in a real cluster. The
        // rendezvous daemon also has a receiver, so it matches at once.
        let topic = "dora/test/4589/control".to_string();
        let rendezvous = loopback_session(None).await;
        let endpoint = rendezvous.info().locators().await[0].to_string();
        let gossiped = loopback_session(Some(endpoint.clone())).await;
        let subscribers = [
            (
                "rendezvous",
                rendezvous.declare_subscriber(&topic).await.unwrap(),
            ),
            (
                "gossiped",
                gossiped.declare_subscriber(&topic).await.unwrap(),
            ),
        ];

        for round in 0..10 {
            let mut publish = TopicPublishSession {
                session: Some(loopback_session(Some(endpoint.clone())).await),
                ..Default::default()
            };
            let session = publish.session.as_ref().unwrap();
            for message in 0..2u8 {
                topic_publisher(
                    session,
                    &mut publish.publishers,
                    topic.clone(),
                    Duration::from_secs(5),
                )
                .await
                .unwrap()
                .put(vec![round, message])
                .await
                .unwrap();
            }
            for (daemon, subscriber) in &subscribers {
                for message in 0..2u8 {
                    let sample =
                        tokio::time::timeout(Duration::from_secs(5), subscriber.recv_async())
                            .await
                            .unwrap_or_else(|_| {
                                panic!("round {round}: message {message} to {daemon} was lost")
                            })
                            .unwrap();
                    assert_eq!(sample.payload().to_bytes().as_ref(), [round, message]);
                }
            }
            assert_eq!(publish.publishers.len(), 1, "one publisher per topic");
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn wait_for_subscriber_gives_up_after_the_timeout() {
        use std::time::{Duration, Instant};

        let session = loopback_session(None).await;
        let publisher = session
            .declare_publisher("dora/test/4589/nobody")
            .await
            .unwrap();
        let start = Instant::now();
        assert!(!wait_for_subscriber(&publisher, Duration::from_millis(200)).await);
        assert!(start.elapsed() >= Duration::from_millis(200));
    }
}
