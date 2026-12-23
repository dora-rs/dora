use crate::{
    events::{DaemonRequest, DataflowEvent, Event},
    state::DaemonConnection,
};
use axum::extract::ws::{Message, WebSocket};
use dora_coordinator_store::CoordinatorStore;
use dora_core::uhlc::HLC;
use dora_message::{
    common::DaemonId,
    coordinator_to_daemon::ResolveMachineReply,
    daemon_to_coordinator::{CoordinatorRequest, DaemonEvent, Timestamped},
    ws_protocol::WsResponse,
};
use futures::{SinkExt, StreamExt};
use std::{
    collections::{HashMap, VecDeque},
    sync::Arc,
};
use tokio::sync::{Mutex, mpsc, oneshot};
use uuid::Uuid;

/// Handle a single daemon WebSocket connection on `/api/daemon`.
///
/// Bidirectional: daemon sends events/responses to coordinator,
/// coordinator sends commands to daemon via the cmd channel.
pub(crate) async fn handle_daemon_ws(
    socket: WebSocket,
    event_tx: mpsc::Sender<Event>,
    topic_debug_tx: mpsc::Sender<Event>,
    clock: Arc<HLC>,
    store: Arc<dyn CoordinatorStore>,
    peer: crate::ws_server::PeerInfo,
    daemon_peer_addrs: Arc<
        std::sync::RwLock<std::collections::HashMap<String, std::net::SocketAddr>>,
    >,
) {
    let (mut ws_tx, mut ws_rx) = socket.split();

    // Channel for coordinator -> daemon commands
    let (cmd_tx, mut cmd_rx) = mpsc::channel::<String>(64);
    let pending_replies: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>> =
        Arc::new(Mutex::new(HashMap::new()));

    // Track daemon_id and connection_id from incoming events for cleanup on disconnect
    let mut tracked_daemon_id: Option<DaemonId> = None;
    let mut tracked_connection_id: Option<Uuid> = None;
    let mut dropped_debug_frames = DroppedEvents::new(DROPPED_DEBUG_FRAMES_WHAT);
    // Events read from this daemon that the main loop has not taken yet. They
    // are queued here rather than awaited at the read: awaiting would stop
    // this connection from reading the socket — and so from routing the
    // daemon's replies — whenever the main loop is itself waiting on one of
    // those replies, which deadlocks the two until the reply times out
    // (dora-rs/dora#3983).
    let mut backlog = EventBacklog::default();

    loop {
        let next_flush = [
            dropped_debug_frames.next_flush_at(),
            backlog.dropped_logs.next_flush_at(),
        ]
        .into_iter()
        .flatten()
        .min();

        tokio::select! {
            // Incoming messages from daemon. Paused while the backlog is at
            // its hard cap, which leaves the daemon to TCP backpressure as
            // before #3983 rather than buffering without bound.
            msg = ws_rx.next(), if !backlog.is_full() => {
                let Some(msg) = msg else { break };
                let text = match msg {
                    Ok(Message::Text(text)) => text,
                    Ok(Message::Close(_)) => break,
                    Ok(Message::Ping(data)) => {
                        let _ = ws_tx.send(Message::Pong(data)).await;
                        continue;
                    }
                    Ok(_) => continue,
                    Err(e) => {
                        tracing::trace!("WS daemon connection error: {e}");
                        break;
                    }
                };

                let is_request = match is_daemon_request(&text) {
                    Ok(is_request) => is_request,
                    Err(e) => {
                        tracing::warn!("invalid JSON from daemon WS: {e}");
                        continue;
                    }
                };

                if is_request {
                    // Daemon request: deserialize Timestamped<CoordinatorRequest>
                    // directly from the raw text.
                    if !handle_daemon_request(
                        &text,
                        &event_tx,
                        &mut backlog,
                        &topic_debug_tx,
                        &mut dropped_debug_frames,
                        &clock,
                        &cmd_tx,
                        &pending_replies,
                        &store,
                        &mut tracked_daemon_id,
                        &mut tracked_connection_id,
                        peer,
                        daemon_peer_addrs.clone(),
                    )
                    .await
                    {
                        break;
                    }
                } else {
                    // Response to coordinator command
                    handle_daemon_response(&text, &pending_replies).await;
                }
            }
            // Outgoing commands from coordinator to daemon
            Some(cmd_json) = cmd_rx.recv() => {
                if ws_tx.send(Message::Text(cmd_json.into())).await.is_err() {
                    break;
                }
            }
            // Hand queued daemon events to the main loop, in order, as it
            // makes room for them.
            permit = event_tx.reserve(), if !backlog.is_empty() => {
                let Ok(permit) = permit else { break };
                if let Some(event) = backlog.pop_front() {
                    permit.send(event);
                }
                // Hand over whatever else fits now, rather than one event per
                // turn of the loop.
                while !backlog.is_empty() {
                    let Ok(permit) = event_tx.try_reserve() else { break };
                    if let Some(event) = backlog.pop_front() {
                        permit.send(event);
                    }
                }
            }
            // Flush rate-limited drop warnings once their cooldown expires, even
            // if no further drops arrive after a burst.
            // `select!` evaluates this even when the branch is disabled, so don't `unwrap()`.
            () = tokio::time::sleep_until(next_flush.unwrap_or_else(tokio::time::Instant::now)),
                if next_flush.is_some() =>
            {
                let now = tokio::time::Instant::now();
                dropped_debug_frames.flush_if_due(now);
                backlog.dropped_logs.flush_if_due(now);
            }
        }
    }

    // Report any remaining drops from the last burst before tearing down.
    dropped_debug_frames.flush();
    backlog.dropped_logs.flush();

    // Deliver what the daemon reported before it went away — a finish
    // report, say — ahead of the `DaemonExit` below. Nothing waits on this
    // connection's replies any more, so waiting on the main loop is safe.
    while let Some(event) = backlog.pop_front() {
        if event_tx.send(event).await.is_err() {
            return;
        }
    }

    // Emit DaemonExit on WS close for immediate cleanup.
    // Only emit if we also have a connection_id — they are always set together,
    // but this guards against a half-initialized state.
    if let (Some(daemon_id), Some(connection_id)) = (tracked_daemon_id, tracked_connection_id) {
        tracing::info!("daemon WS connection closed for `{daemon_id}`");
        let _ = event_tx
            .send(Event::DaemonExit {
                daemon_id,
                connection_id,
            })
            .await;
    }
}

/// Hand a daemon event to the main loop, never waiting for it. Returns false
/// if the connection should close, on the channel it belongs on closing.
///
/// A topic debug frame goes on its own channel and is dropped if that is full
/// (dora-rs/dora#3535). Every other event goes straight to the main loop's
/// channel when it has room and nothing is queued ahead of it, and otherwise
/// joins the connection's backlog, which `handle_daemon_ws` drains in order.
fn queue_daemon_event(
    event: Event,
    size: usize,
    event_tx: &mpsc::Sender<Event>,
    backlog: &mut EventBacklog,
    topic_debug_tx: &mpsc::Sender<Event>,
    dropped_debug_frames: &mut DroppedEvents,
) -> bool {
    match event {
        Event::TopicDebugData { .. } => match topic_debug_tx.try_send(event) {
            Err(mpsc::error::TrySendError::Full(_)) => {
                dropped_debug_frames.record();
                true
            }
            result => result.is_ok(),
        },
        event if backlog.is_empty() => match event_tx.try_send(event) {
            Err(mpsc::error::TrySendError::Full(event)) => {
                backlog.push(event, size);
                true
            }
            result => result.is_ok(),
        },
        event => {
            backlog.push(event, size);
            true
        }
    }
}

/// Past this many queued bytes, a connection drops the daemon's log lines
/// rather than queue more: they are the one high-volume event nothing waits
/// on. Control events are still queued, up to [`MAX_BACKLOG_BYTES`].
const MAX_BACKLOG_BYTES_BEFORE_DROPPING_LOGS: usize = 8 * 1024 * 1024;

/// Hard cap on a connection's backlog. At it, the connection stops reading
/// the daemon's socket until the main loop takes some events, so a daemon
/// that outpaces the main loop is throttled by TCP backpressure instead of
/// growing coordinator memory. Far above anything a healthy daemon queues
/// while the main loop waits on one of its replies.
const MAX_BACKLOG_BYTES: usize = 32 * 1024 * 1024;

const DROP_WARN_INTERVAL: std::time::Duration = std::time::Duration::from_secs(5);
const DROPPED_LOGS_WHAT: &str = "daemon log message(s): the coordinator is not keeping up";
const DROPPED_DEBUG_FRAMES_WHAT: &str =
    "topic debug frame(s): the coordinator's topic debug queue is full";

/// Daemon events read off one connection and not yet taken by the main loop,
/// each with the size of the message it arrived in.
struct EventBacklog {
    events: VecDeque<(Event, usize)>,
    bytes: usize,
    dropped_logs: DroppedEvents,
}

impl Default for EventBacklog {
    fn default() -> Self {
        Self {
            events: VecDeque::new(),
            bytes: 0,
            dropped_logs: DroppedEvents::new(DROPPED_LOGS_WHAT),
        }
    }
}

impl EventBacklog {
    fn push(&mut self, event: Event, size: usize) {
        if matches!(event, Event::Log(_))
            && self.bytes + size > MAX_BACKLOG_BYTES_BEFORE_DROPPING_LOGS
        {
            self.dropped_logs.record();
            return;
        }
        let was_full = self.is_full();
        self.events.push_back((event, size));
        self.bytes += size;
        if !was_full && self.is_full() {
            tracing::warn!(
                "daemon event backlog reached {} bytes: pausing reads from the daemon \
                 until the coordinator catches up",
                self.bytes
            );
        }
    }

    fn pop_front(&mut self) -> Option<Event> {
        let (event, size) = self.events.pop_front()?;
        self.bytes -= size;
        Some(event)
    }

    fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    fn is_full(&self) -> bool {
        self.bytes >= MAX_BACKLOG_BYTES
    }
}

/// Events a daemon connection had to drop, warned about at most once per
/// interval with the count since the last warning.
struct DroppedEvents {
    what: &'static str,
    count: u64,
    last_log: Option<tokio::time::Instant>,
}

impl DroppedEvents {
    fn new(what: &'static str) -> Self {
        Self {
            what,
            count: 0,
            last_log: None,
        }
    }

    fn record(&mut self) {
        self.record_at(tokio::time::Instant::now());
    }

    fn record_at(&mut self, now: tokio::time::Instant) {
        self.count += 1;
        if self
            .last_log
            .is_none_or(|last| now.saturating_duration_since(last) >= DROP_WARN_INTERVAL)
        {
            self.emit_warning(now);
        }
    }

    /// When a pending drop count becomes eligible for a trailing-edge warning.
    fn next_flush_at(&self) -> Option<tokio::time::Instant> {
        if self.count == 0 {
            return None;
        }
        self.last_log.map(|last| last + DROP_WARN_INTERVAL)
    }

    fn flush_if_due(&mut self, now: tokio::time::Instant) {
        if self.next_flush_at().is_some_and(|due| now >= due) {
            self.emit_warning(now);
        }
    }

    fn flush(&mut self) {
        if self.count > 0 {
            self.emit_warning(tokio::time::Instant::now());
        }
    }

    fn emit_warning(&mut self, now: tokio::time::Instant) {
        tracing::warn!("dropped {} {}", self.count, self.what);
        self.count = 0;
        self.last_log = Some(now);
    }
}

impl Drop for DroppedEvents {
    fn drop(&mut self) {
        self.flush();
    }
}

/// Whether a daemon WS message is a request (it has a top-level `method`
/// key) rather than a response to a coordinator command.
///
/// Checks for the key without building any of the message's values.
fn is_daemon_request(raw_text: &str) -> serde_json::Result<bool> {
    use serde::Deserialize;

    fn present<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<bool, D::Error> {
        serde::de::IgnoredAny::deserialize(deserializer).map(|_| true)
    }

    #[derive(serde::Deserialize)]
    struct Routing {
        #[serde(default, deserialize_with = "present")]
        method: bool,
    }

    serde_json::from_str::<Routing>(raw_text).map(|routing| routing.method)
}

/// A helper struct to deserialize `Timestamped<CoordinatorRequest>` directly
/// from the raw JSON text, so the payload is parsed once into its real type
/// instead of going through a `serde_json::Value`.
#[derive(serde::Deserialize)]
struct DaemonWsRequestRaw {
    /// Request id from the daemon envelope — echoed back in replies so
    /// the daemon can route the reply to its pending caller.
    id: Uuid,
    params: dora_message::daemon_to_coordinator::Timestamped<
        dora_message::daemon_to_coordinator::CoordinatorRequest,
    >,
}

/// Handle a daemon request (event or register). Returns false if the
/// connection should close: on a malformed register, or on the channel a
/// request goes straight to closing — the shared event one for a register,
/// the topic debug one for a debug frame.
#[allow(clippy::too_many_arguments)]
async fn handle_daemon_request(
    raw_text: &str,
    event_tx: &mpsc::Sender<Event>,
    backlog: &mut EventBacklog,
    topic_debug_tx: &mpsc::Sender<Event>,
    dropped_debug_frames: &mut DroppedEvents,
    clock: &HLC,
    cmd_tx: &mpsc::Sender<String>,
    pending_replies: &Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>>,
    store: &Arc<dyn CoordinatorStore>,
    tracked_daemon_id: &mut Option<DaemonId>,
    tracked_connection_id: &mut Option<Uuid>,
    peer: crate::ws_server::PeerInfo,
    daemon_peer_addrs: Arc<
        std::sync::RwLock<std::collections::HashMap<String, std::net::SocketAddr>>,
    >,
) -> bool {
    let parsed: DaemonWsRequestRaw = match serde_json::from_str(raw_text) {
        Ok(m) => m,
        Err(e) => {
            tracing::warn!("failed to parse daemon request: {e}");
            return true;
        }
    };
    let message = parsed.params;
    let request_id = parsed.id;

    if let Err(err) = clock.update_with_timestamp(&message.timestamp) {
        tracing::warn!("failed to update coordinator clock: {err}");
    }

    match message.inner {
        CoordinatorRequest::Register(register_request) => {
            // Reject re-registration on the same connection
            if tracked_daemon_id.is_some() {
                tracing::warn!("daemon attempted re-register on same connection, rejecting");
                return false;
            }
            // Validate machine_id length to prevent abuse
            if let Some(ref mid) = register_request.machine_id
                && mid.len() > 256
            {
                tracing::warn!(
                    "daemon register rejected: machine_id too long ({} bytes)",
                    mid.len()
                );
                return false;
            }
            let version_check_result = register_request.check_version();
            // capture before the partial moves below consume `register_request`
            let supports_hub_sources = register_request.supports_hub_sources();
            let supports_node_config = register_request.supports_node_config();
            let zenoh_listen_endpoint = accept_reported_zenoh_endpoint(
                register_request.zenoh_listen_endpoint,
                register_request.zenoh_loopback_listen_endpoint,
                "registering",
            );
            let labels = register_request.labels;
            let machine_id = register_request.machine_id;
            let mut connection =
                DaemonConnection::new(cmd_tx.clone(), pending_replies.clone(), labels.clone());
            connection.supports_hub_sources = supports_hub_sources;
            connection.supports_node_config = supports_node_config;
            connection.peer_addr = Some(peer.remote);
            connection.coordinator_local_addr = peer.local;
            // Recorded here, so it is on the connection before it is added to
            // the registry — the next daemon's register reply, built later on
            // the same serial event loop, therefore already contains it.
            connection.zenoh_listen_endpoint = zenoh_listen_endpoint;
            // Capture the connection_id before moving `connection` into the event.
            let connection_id = connection.connection_id;
            let (daemon_id_tx, daemon_id_rx) = oneshot::channel();
            // Waiting on the main loop is safe here, unlike for the events
            // below: no command can be awaiting a reply on a connection that
            // has not registered yet, and nothing is queued ahead of it.
            let event = DaemonRequest::Register {
                connection,
                version_check_result,
                machine_id,
                labels,
                daemon_id_tx,
            };
            if event_tx.send(Event::Daemon(event)).await.is_err() {
                return false;
            }
            // Capture the assigned daemon_id and connection_id for cleanup on disconnect
            if let Ok(daemon_id) = daemon_id_rx.await {
                *tracked_daemon_id = Some(daemon_id);
                *tracked_connection_id = Some(connection_id);
            }
            true
        }
        CoordinatorRequest::Event { daemon_id, event } => {
            match tracked_daemon_id {
                None => {
                    tracing::warn!("daemon sent event before registering — closing connection");
                    return false;
                }
                Some(tracked) if *tracked != daemon_id => {
                    tracing::warn!(
                        "daemon sent event with mismatched id: expected `{tracked}`, got `{daemon_id}` — closing connection"
                    );
                    return false;
                }
                Some(_) => {}
            }
            // Use the tracked connection_id (set at registration); fall back to a fresh
            // UUID if somehow called before registration (shouldn't happen in practice).
            let connection_id = tracked_connection_id.unwrap_or_else(Uuid::new_v4);
            if let Some(coordinator_event) = translate_daemon_event(daemon_id, event, connection_id)
            {
                queue_daemon_event(
                    coordinator_event,
                    raw_text.len(),
                    event_tx,
                    backlog,
                    topic_debug_tx,
                    dropped_debug_frames,
                )
            } else {
                true
            }
        }
        CoordinatorRequest::ResolveMachine { machine_id } => {
            // Resolve the machine id against the registered-daemon store;
            // unknown machines (or store errors) resolve to `found: false`.
            // Also report the target daemon's WS peer address so the
            // requesting daemon can reach its direct-TCP data listener.
            let (found, address) = match store.get_daemon_by_machine(&machine_id) {
                Ok(Some(d)) => (
                    true,
                    daemon_peer_addrs
                        .read()
                        .unwrap_or_else(|e| e.into_inner())
                        .get(&d.to_string())
                        .copied(),
                ),
                Ok(None) => (false, None),
                Err(e) => {
                    tracing::warn!("failed to resolve machine `{machine_id}`: {e}");
                    (false, None)
                }
            };
            // Reply over the same WS envelope the Register flow uses
            // (`{"id", "method": "daemon_event", "params": <Timestamped<...>>}`),
            // mirroring `DaemonConnection::send`.
            let reply = Timestamped {
                inner: ResolveMachineReply::ResolveMachineResult { found, address },
                timestamp: clock.new_timestamp(),
            };
            let params = match serde_json::to_string(&reply) {
                Ok(params) => params,
                Err(err) => {
                    tracing::warn!("failed to serialize ResolveMachine reply: {err}");
                    return true;
                }
            };
            // Echo the request id so the daemon can route this reply to
            // its pending caller (COORDINATOR_PENDING).
            let json =
                format!(r#"{{"id":"{request_id}","method":"daemon_event","params":{params}}}"#);
            !cmd_tx.send(json).await.is_err()
        }
        // `CoordinatorRequest` is `#[non_exhaustive]`: a newer daemon may send a
        // variant this coordinator predates. Keep the connection open and drop
        // the request rather than tearing down a daemon over an unknown message.
        _ => {
            tracing::warn!(
                "ignoring unrecognized request from daemon (daemon is likely newer than this coordinator)"
            );

            true
        }
    }
}

/// Accept a zenoh endpoint a daemon reported, or drop it.
///
/// Both ways a daemon can report one — in its registration, and in the
/// `ZenohListenEndpoint` correction that follows — end at the same place: the
/// coordinator stores it and hands it to eligible daemons that register later,
/// which puts it straight into their zenoh `connect/endpoints`. So both are
/// checked here, through one function, rather than at each site: a daemon is
/// not a trusted input just because it registered, and the correction exists
/// precisely to *replace* the registered value, so validating only the
/// registration would have left the invariant to whichever path ran last.
///
/// A rejected value becomes `None`, which withdraws any endpoint already on
/// record rather than leaving a stale one standing. Withdrawal is the safe
/// direction: the daemon simply is not dialed directly and its dataflows fall
/// back to the daemon-forwarded path. Never fatal — the daemon is otherwise
/// healthy, and dropping its connection over a malformed endpoint would cost
/// far more than the direct link is worth.
fn accept_reported_zenoh_endpoint(
    endpoint: Option<String>,
    loopback_endpoint: Option<String>,
    state: &str,
) -> Option<String> {
    let uses_legacy_field = endpoint.is_some();
    let has_both_fields = uses_legacy_field && loopback_endpoint.is_some();
    let endpoint = endpoint.or(loopback_endpoint)?;
    match dora_core::topics::validate_zenoh_endpoint(&endpoint) {
        Ok(()) => {
            if uses_legacy_field && dora_message::zenoh::zenoh_endpoint_is_loopback(&endpoint) {
                // Pre-split daemons used this field for loopback too. Accept
                // them, but make the old format visible when debugging upgrades.
                tracing::debug!(
                    state,
                    %endpoint,
                    "daemon reported a loopback zenoh address in the legacy endpoint field"
                );
            }
            if has_both_fields {
                tracing::debug!(
                    state,
                    %endpoint,
                    "daemon reported both zenoh endpoint fields; preferring the legacy endpoint field"
                );
            }
            Some(endpoint)
        }
        Err(err) => {
            tracing::warn!("ignoring zenoh endpoint reported by {state} daemon: {err}");
            None
        }
    }
}

fn translate_daemon_event(
    daemon_id: DaemonId,
    event: DaemonEvent,
    connection_id: Uuid,
) -> Option<Event> {
    match event {
        DaemonEvent::AllNodesReady {
            dataflow_id,
            exited_before_subscribe,
        } => Some(Event::Dataflow {
            uuid: dataflow_id,
            event: DataflowEvent::ReadyOnDaemon {
                daemon_id,
                exited_before_subscribe,
            },
        }),
        DaemonEvent::AllNodesFinished {
            dataflow_id,
            result,
        } => Some(Event::Dataflow {
            uuid: dataflow_id,
            event: DataflowEvent::DataflowFinishedOnDaemon { daemon_id, result },
        }),
        DaemonEvent::Heartbeat { ft_stats } => Some(Event::DaemonHeartbeat {
            daemon_id,
            ft_stats,
        }),
        DaemonEvent::ZenohListenEndpoint {
            endpoint,
            loopback_endpoint,
            ..
        } => Some(Event::DaemonZenohEndpoint {
            daemon_id,
            connection_id,
            endpoint: accept_reported_zenoh_endpoint(endpoint, loopback_endpoint, "connected"),
        }),
        DaemonEvent::Log(message) => Some(Event::Log(message)),
        DaemonEvent::Exit => Some(Event::DaemonExit {
            daemon_id,
            connection_id,
        }),
        DaemonEvent::NodeMetrics {
            dataflow_id,
            metrics,
            network,
        } => Some(Event::NodeMetrics {
            dataflow_id,
            daemon_id,
            metrics,
            network,
        }),
        DaemonEvent::TopicDebugData {
            dataflow_id,
            subscription_ids,
            payload,
        } => Some(Event::TopicDebugData {
            dataflow_id,
            subscription_ids,
            payload,
        }),
        DaemonEvent::BuildResult { build_id, result } => Some(Event::DataflowBuildResult {
            build_id,
            daemon_id,
            result: result.map_err(|err| eyre::eyre!(err)),
        }),
        DaemonEvent::SpawnResult {
            dataflow_id,
            result,
        } => Some(Event::DataflowSpawnResult {
            dataflow_id,
            daemon_id,
            result: result.map_err(|err| eyre::eyre!(err)),
        }),
        DaemonEvent::StatusReport { running_dataflows } => Some(Event::DaemonStatusReport {
            daemon_id,
            running_dataflows,
        }),
        DaemonEvent::StateCatchUpAck {
            dataflow_id,
            ack_sequence,
        } => Some(Event::DaemonStateCatchUpAck {
            daemon_id,
            dataflow_id,
            ack_sequence,
        }),
        DaemonEvent::NodeStopped {
            dataflow_id,
            node_id,
            clean_stop,
        } => Some(Event::DaemonNodeStopped {
            daemon_id,
            dataflow_id,
            node_id,
            clean_stop,
        }),
        // `DaemonEvent` is `#[non_exhaustive]`: a newer daemon may report an
        // event this coordinator has no translation for. `None` is already the
        // "nothing to forward" signal, so an unknown event is dropped quietly.
        _ => {
            tracing::debug!("ignoring unrecognized daemon event from `{daemon_id}`");
            None
        }
    }
}

async fn handle_daemon_response(
    raw_text: &str,
    pending_replies: &Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>>,
) {
    let response: WsResponse = match serde_json::from_str(raw_text) {
        Ok(r) => r,
        Err(e) => {
            tracing::warn!("failed to parse daemon WS response: {e}");
            return;
        }
    };

    if let Some(sender) = pending_replies.lock().await.remove(&response.id) {
        let result_json = if let Some(val) = response.result {
            serde_json::to_string(&val).unwrap_or_default()
        } else if let Some(err) = response.error {
            tracing::warn!("daemon returned error for request {}: {err}", response.id);
            serde_json::json!({"ws_error": err}).to_string()
        } else {
            "null".to_string()
        };
        let _ = sender.send(result_json);
    } else {
        tracing::warn!("no pending reply for daemon WS response id {}", response.id);
    }
}

#[cfg(test)]
mod warn_capture {
    use std::sync::{Arc, Mutex};

    struct WarnCapture(Arc<Mutex<Vec<String>>>);

    impl tracing::Subscriber for WarnCapture {
        fn enabled(&self, metadata: &tracing::Metadata<'_>) -> bool {
            *metadata.level() == tracing::Level::WARN
        }

        fn new_span(&self, _span: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }

        fn record(&self, _span: &tracing::span::Id, _values: &tracing::span::Record<'_>) {}

        fn record_follows_from(&self, _span: &tracing::span::Id, _follows: &tracing::span::Id) {}

        fn event(&self, event: &tracing::Event<'_>) {
            if *event.metadata().level() != tracing::Level::WARN {
                return;
            }
            struct MessageVisitor<'a>(&'a mut Vec<String>);

            impl tracing::field::Visit for MessageVisitor<'_> {
                fn record_debug(
                    &mut self,
                    field: &tracing::field::Field,
                    value: &dyn std::fmt::Debug,
                ) {
                    if field.name() == "message" {
                        self.0.push(format!("{value:?}"));
                    }
                }

                fn record_str(&mut self, field: &tracing::field::Field, value: &str) {
                    if field.name() == "message" {
                        self.0.push(value.to_string());
                    }
                }
            }

            event.record(&mut MessageVisitor(&mut self.0.lock().unwrap()));
        }

        fn enter(&self, _span: &tracing::span::Id) {}
        fn exit(&self, _span: &tracing::span::Id) {}
    }

    pub(super) fn install() -> (Arc<Mutex<Vec<String>>>, tracing::subscriber::DefaultGuard) {
        let messages = Arc::new(Mutex::new(Vec::new()));
        let guard = tracing::subscriber::set_default(WarnCapture(Arc::clone(&messages)));
        (messages, guard)
    }

    pub(super) fn capture(f: impl FnOnce()) -> Vec<String> {
        let (messages, _guard) = install();
        f();
        messages.lock().unwrap().clone()
    }
}

#[cfg(test)]
mod topic_debug_tests {
    use super::*;

    /// Regression test for dora-rs/dora#3535: with the main loop's topic debug
    /// channel full, a daemon connection drops the next frame instead of
    /// waiting for room, and the daemon's control events are still queued.
    fn heartbeat() -> Event {
        Event::DaemonHeartbeat {
            daemon_id: DaemonId::new(None),
            ft_stats: None,
        }
    }

    #[test]
    fn a_full_topic_debug_channel_does_not_hold_up_control_events() {
        let (event_tx, mut event_rx) = mpsc::channel(1);
        let (topic_debug_tx, mut topic_debug_rx) = mpsc::channel(1);
        let mut backlog = EventBacklog::default();
        let mut dropped = DroppedEvents::new(DROPPED_DEBUG_FRAMES_WHAT);
        let mut queue = |event, backlog: &mut EventBacklog| {
            queue_daemon_event(event, 1, &event_tx, backlog, &topic_debug_tx, &mut dropped)
        };
        let debug_frame = || Event::TopicDebugData {
            dataflow_id: Uuid::new_v4(),
            subscription_ids: Vec::new(),
            payload: Vec::new(),
        };

        assert!(queue(debug_frame(), &mut backlog));
        assert!(
            queue(debug_frame(), &mut backlog),
            "dropping a frame keeps the connection"
        );
        // The first control event fits the main loop's channel and goes
        // straight there; the next waits in the backlog instead of blocking.
        assert!(queue(heartbeat(), &mut backlog));
        assert!(queue(heartbeat(), &mut backlog));

        assert!(matches!(
            event_rx.try_recv(),
            Ok(Event::DaemonHeartbeat { .. })
        ));
        assert!(matches!(
            backlog.pop_front(),
            Some(Event::DaemonHeartbeat { .. })
        ));
        assert!(topic_debug_rx.try_recv().is_ok());
        assert!(
            topic_debug_rx.try_recv().is_err(),
            "the second frame is dropped"
        );
    }

    /// A stalled main loop must not grow a connection's backlog without
    /// bound: past the log threshold, log lines are dropped while control
    /// events are still kept, and at the hard cap the backlog reports full
    /// so the connection stops reading the socket.
    #[test]
    fn a_growing_backlog_drops_logs_then_reports_full() {
        let mut backlog = EventBacklog::default();
        let log = || {
            Event::Log(dora_message::common::LogMessage {
                build_id: None,
                dataflow_id: None,
                node_id: None,
                daemon_id: None,
                level: dora_message::common::LogLevelOrStdout::Stdout,
                target: None,
                module_path: None,
                file: None,
                line: None,
                message: "dropped".into(),
                timestamp: Default::default(),
                fields: None,
            })
        };

        backlog.push(heartbeat(), MAX_BACKLOG_BYTES_BEFORE_DROPPING_LOGS);
        backlog.push(log(), 1);
        backlog.push(heartbeat(), 1);
        assert_eq!(backlog.events.len(), 2, "the log line is dropped");
        assert!(!backlog.is_full());

        backlog.push(heartbeat(), MAX_BACKLOG_BYTES);
        assert!(backlog.is_full());
        assert_eq!(backlog.events.len(), 3, "control events are never dropped");

        while backlog.pop_front().is_some() {}
        assert_eq!(backlog.bytes, 0);
        assert!(!backlog.is_full());
    }

    #[test]
    fn dropped_events_flushes_pending_count_when_interval_elapses() {
        let t0 = tokio::time::Instant::now();
        let warnings = warn_capture::capture(|| {
            let mut dropped = DroppedEvents::new(DROPPED_DEBUG_FRAMES_WHAT);

            // Drop #1 reports immediately; Drop #2 within 5s is buffered.
            dropped.record_at(t0);
            dropped.record_at(t0 + std::time::Duration::from_secs(1));
            assert_eq!(dropped.count, 1);
            assert_eq!(dropped.next_flush_at(), Some(t0 + DROP_WARN_INTERVAL));

            // Still inside the 5s cooldown: flush_if_due must not spam early.
            dropped.flush_if_due(t0 + std::time::Duration::from_secs(4));
            assert_eq!(dropped.count, 1);

            // Cooldown expires with no further drops: trailing-edge flush fires.
            dropped.flush_if_due(t0 + DROP_WARN_INTERVAL);
            assert_eq!(dropped.count, 0);
            assert_eq!(dropped.next_flush_at(), None);
        });

        // Total reported across the burst is 2 (1 leading + 1 trailing), and
        // Drop at scope exit emits nothing extra.
        assert_eq!(
            warnings,
            vec![
                format!("dropped 1 {DROPPED_DEBUG_FRAMES_WHAT}"),
                format!("dropped 1 {DROPPED_DEBUG_FRAMES_WHAT}"),
            ]
        );
    }

    #[test]
    fn dropped_events_flushes_burst_on_drop_and_does_not_leak_into_later_burst() {
        let t0 = tokio::time::Instant::now();

        // Case 1: burst of 1 + 10,000 drops, then connection closes (Drop) before 5s.
        let on_drop_warnings = warn_capture::capture(|| {
            let mut dropped = DroppedEvents::new(DROPPED_LOGS_WHAT);
            dropped.record_at(t0);
            for _ in 0..10_000 {
                dropped.record_at(t0 + std::time::Duration::from_secs(1));
            }
        });
        assert_eq!(
            on_drop_warnings,
            vec![
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
                format!("dropped 10000 {DROPPED_LOGS_WHAT}"),
            ]
        );

        // Case 2: after trailing-edge flush, a single drop hours later reports 1 (not 10,001).
        let later_burst_warnings = warn_capture::capture(|| {
            let mut dropped = DroppedEvents::new(DROPPED_LOGS_WHAT);
            dropped.record_at(t0);
            for _ in 0..10_000 {
                dropped.record_at(t0 + std::time::Duration::from_secs(2));
            }
            dropped.flush_if_due(t0 + DROP_WARN_INTERVAL);

            dropped.record_at(t0 + std::time::Duration::from_secs(3600));
            dropped.flush();
        });
        assert_eq!(
            later_burst_warnings,
            vec![
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
                format!("dropped 10000 {DROPPED_LOGS_WHAT}"),
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
            ]
        );

        // Case 3: explicit flush before scope exit is not double-reported by Drop.
        let explicit_flush_warnings = warn_capture::capture(|| {
            let mut dropped = DroppedEvents::new(DROPPED_LOGS_WHAT);
            dropped.record_at(t0);
            dropped.record_at(t0 + std::time::Duration::from_secs(1));
            dropped.flush();
        });
        assert_eq!(
            explicit_flush_warnings,
            vec![
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
            ]
        );
    }

    #[test]
    fn event_backlog_reports_remaining_dropped_logs_on_drop() {
        let log = || {
            Event::Log(dora_message::common::LogMessage {
                build_id: None,
                dataflow_id: None,
                node_id: None,
                daemon_id: None,
                level: dora_message::common::LogLevelOrStdout::Stdout,
                target: None,
                module_path: None,
                file: None,
                line: None,
                message: "dropped".into(),
                timestamp: Default::default(),
                fields: None,
            })
        };

        let warnings = warn_capture::capture(|| {
            let mut backlog = EventBacklog::default();
            backlog.push(heartbeat(), MAX_BACKLOG_BYTES_BEFORE_DROPPING_LOGS);
            backlog.push(log(), 1);
            backlog.push(log(), 1);
            backlog.push(log(), 1);
            while backlog.pop_front().is_some() {}
        });

        assert_eq!(
            warnings,
            vec![
                format!("dropped 1 {DROPPED_LOGS_WHAT}"),
                format!("dropped 2 {DROPPED_LOGS_WHAT}"),
            ]
        );
    }
}

#[cfg(test)]
mod routing_probe_tests {
    use super::is_daemon_request;
    use dora_message::ws_protocol::{WsRequest, WsResponse};

    #[test]
    fn a_request_has_a_method_and_a_response_does_not() {
        let request = WsRequest {
            id: uuid::Uuid::new_v4(),
            method: "event".to_string(),
            params: serde_json::json!({ "bytes": [1, 2, 3] }),
        };
        assert!(is_daemon_request(&serde_json::to_string(&request).unwrap()).unwrap());

        let response = WsResponse::ok(uuid::Uuid::new_v4(), serde_json::json!({ "x": 1 }));
        assert!(!is_daemon_request(&serde_json::to_string(&response).unwrap()).unwrap());
    }

    /// Matches `Value::get("method").is_some()` for any JSON object.
    #[test]
    fn only_a_top_level_method_key_counts_whatever_its_value() {
        assert!(is_daemon_request(r#"{"method":null}"#).unwrap());
        assert!(is_daemon_request(r#"{"id":1,"method":{"a":[1]}}"#).unwrap());
        assert!(!is_daemon_request(r#"{"result":{"method":"x"}}"#).unwrap());
        assert!(!is_daemon_request("{}").unwrap());
    }

    #[test]
    fn malformed_json_is_an_error() {
        assert!(is_daemon_request(r#"{"method":"x""#).is_err());
        assert!(is_daemon_request(r#"{"method":"x"} trailing"#).is_err());
    }
}

/// Regression tests for dora-rs/dora#3983: a daemon connection must keep
/// routing the daemon's replies while the main loop is not taking events —
/// because the main loop is usually stalled *waiting for one of those
/// replies*.
#[cfg(test)]
mod reply_routing_tests {
    use super::*;
    use axum::extract::{WebSocketUpgrade, ws::WebSocket};
    use dora_coordinator_store::InMemoryStore;
    use dora_message::ws_protocol::WsRequest;
    use tokio_tungstenite::tungstenite;

    type Client = tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >;

    /// Serve `handle_daemon_ws` on a local port, handing daemon events to
    /// `event_tx`.
    async fn serve(event_tx: mpsc::Sender<Event>) -> u16 {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let app = axum::Router::new().route(
            "/api/daemon",
            axum::routing::get(move |ws: WebSocketUpgrade| {
                let event_tx = event_tx.clone();
                async move {
                    ws.on_upgrade(move |socket: WebSocket| async move {
                        let (topic_debug_tx, _topic_debug_rx) = mpsc::channel(1);
                        handle_daemon_ws(
                            socket,
                            event_tx,
                            topic_debug_tx,
                            Arc::new(HLC::default()),
                            Arc::new(InMemoryStore::new()),
                            crate::ws_server::PeerInfo {
                                remote: "127.0.0.1:1".parse().unwrap(),
                                local: None,
                            },
                            Default::default(),
                        )
                        .await
                    })
                }
            }),
        );
        tokio::spawn(async move { axum::serve(listener, app).await });
        port
    }

    fn daemon_request(inner: CoordinatorRequest) -> tungstenite::Message {
        let params = serde_json::to_string(&Timestamped {
            inner,
            timestamp: HLC::default().new_timestamp(),
        })
        .unwrap();
        let id = Uuid::new_v4();
        tungstenite::Message::Text(
            format!(r#"{{"id":"{id}","method":"daemon_request","params":{params}}}"#).into(),
        )
    }

    #[tokio::test]
    async fn replies_are_routed_while_the_main_loop_is_not_taking_events() {
        // Capacity 1, and never drained after registration: the state of the
        // shared channel while the main loop waits on a spawn reply.
        let (event_tx, mut event_rx) = mpsc::channel(1);
        let port = serve(event_tx).await;
        let (mut client, _): (Client, _) =
            tokio_tungstenite::connect_async(format!("ws://127.0.0.1:{port}/api/daemon"))
                .await
                .unwrap();

        client
            .send(daemon_request(CoordinatorRequest::Register(
                dora_message::daemon_to_coordinator::DaemonRegisterRequest::with_zenoh_endpoint(
                    Some("A".into()),
                    Default::default(),
                    None,
                ),
            )))
            .await
            .unwrap();
        let Some(Event::Daemon(DaemonRequest::Register {
            connection,
            daemon_id_tx,
            ..
        })) = event_rx.recv().await
        else {
            panic!("expected the register request");
        };
        let daemon_id = DaemonId::new(Some("A".into()));
        daemon_id_tx.send(daemon_id.clone()).unwrap();

        // The daemon keeps reporting while the main loop is busy: more
        // events than the channel holds.
        for _ in 0..8 {
            client
                .send(daemon_request(CoordinatorRequest::Event {
                    daemon_id: daemon_id.clone(),
                    event: DaemonEvent::Heartbeat { ft_stats: None },
                }))
                .await
                .unwrap();
        }

        // The main loop now sends a command and waits for the reply.
        let pending = connection.send_request(b"null").await.unwrap();
        let request_id = loop {
            let msg = client.next().await.unwrap().unwrap();
            let tungstenite::Message::Text(text) = msg else {
                continue;
            };
            let request: WsRequest = serde_json::from_str(&text).unwrap();
            if request.method == "daemon_command" {
                break request.id;
            }
        };
        client
            .send(tungstenite::Message::Text(
                serde_json::to_string(&WsResponse {
                    id: request_id,
                    result: Some(serde_json::json!("ok")),
                    error: None,
                })
                .unwrap()
                .into(),
            ))
            .await
            .unwrap();

        let reply = tokio::time::timeout(std::time::Duration::from_secs(5), pending.wait())
            .await
            .expect("the reply must not wait for the main loop to take events")
            .unwrap();
        assert_eq!(reply, br#""ok""#);

        // Once the main loop resumes, every event arrives, in order.
        for _ in 0..8 {
            assert!(matches!(
                event_rx.recv().await,
                Some(Event::DaemonHeartbeat { .. })
            ));
        }
    }

    #[tokio::test]
    async fn pending_drop_warning_is_flushed_by_the_connection_timer() {
        let (warns, _guard) = warn_capture::install();
        let debug_drops = || {
            let warns = warns.lock().unwrap();
            warns.iter().filter(|w| w.contains("topic debug")).count()
        };
        let (event_tx, mut event_rx) = mpsc::channel(8);
        let port = serve(event_tx).await;
        let (mut client, _): (Client, _) =
            tokio_tungstenite::connect_async(format!("ws://127.0.0.1:{port}/api/daemon"))
                .await
                .unwrap();
        client
            .send(daemon_request(CoordinatorRequest::Register(
                dora_message::daemon_to_coordinator::DaemonRegisterRequest::with_zenoh_endpoint(
                    Some("A".into()),
                    Default::default(),
                    None,
                ),
            )))
            .await
            .unwrap();
        let Some(Event::Daemon(DaemonRequest::Register { daemon_id_tx, .. })) =
            event_rx.recv().await
        else {
            panic!("expected the register request");
        };
        let daemon_id = DaemonId::new(Some("A".into()));
        daemon_id_tx.send(daemon_id.clone()).unwrap();

        // The test server's debug queue holds one frame: 1 queued, 2 dropped.
        for _ in 0..3 {
            client
                .send(daemon_request(CoordinatorRequest::Event {
                    daemon_id: daemon_id.clone(),
                    event: DaemonEvent::TopicDebugData {
                        dataflow_id: Uuid::new_v4(),
                        subscription_ids: Vec::new(),
                        payload: Vec::new(),
                    },
                }))
                .await
                .unwrap();
        }
        client
            .send(daemon_request(CoordinatorRequest::Event {
                daemon_id,
                event: DaemonEvent::Heartbeat { ft_stats: None },
            }))
            .await
            .unwrap();
        assert!(matches!(
            event_rx.recv().await,
            Some(Event::DaemonHeartbeat { .. })
        ));
        assert_eq!(debug_drops(), 1);

        // Connection stays open, nothing else arrives: only the timer can flush.
        tokio::time::pause();
        tokio::time::sleep(DROP_WARN_INTERVAL + std::time::Duration::from_secs(1)).await;
        assert_eq!(debug_drops(), 2);
    }
}

#[cfg(test)]
mod reported_endpoint_tests {
    use super::*;

    fn endpoint_of(event: Option<Event>) -> Option<String> {
        match event {
            Some(Event::DaemonZenohEndpoint { endpoint, .. }) => endpoint,
            other => panic!("expected a DaemonZenohEndpoint event, got {other:?}"),
        }
    }

    fn translate(endpoint: Option<String>) -> Option<String> {
        endpoint_of(translate_daemon_event(
            DaemonId::new(Some("A".to_string())),
            DaemonEvent::zenoh_listen_endpoint(endpoint),
            Uuid::new_v4(),
        ))
    }

    #[test]
    fn a_loopback_confirmation_is_kept_for_host_filtering() {
        assert_eq!(
            translate(Some("tcp/127.0.0.1:5456".into())),
            Some("tcp/127.0.0.1:5456".to_string())
        );
    }

    #[test]
    fn legacy_loopback_confirmations_are_kept_for_host_filtering() {
        for endpoint in ["tcp/127.0.0.1:5456", "tcp/localhost:5456#iface=lo"] {
            // Daemons built before the split advertised loopback in this
            // field. Decode their frame directly, without the new constructor.
            let json = serde_json::json!({"ZenohListenEndpoint": {"endpoint": endpoint}});
            let event: DaemonEvent = serde_json::from_value(json).unwrap();
            assert_eq!(
                endpoint_of(translate_daemon_event(
                    DaemonId::new(Some("A".to_string())),
                    event,
                    Uuid::new_v4(),
                )),
                Some(endpoint.to_string())
            );
        }
    }

    #[test]
    fn both_endpoint_fields_preserve_the_legacy_precedence() {
        assert_eq!(
            accept_reported_zenoh_endpoint(
                Some("tcp/10.0.2.100:5456".into()),
                Some("tcp/127.0.0.1:5456".into()),
                "connected",
            ),
            Some("tcp/10.0.2.100:5456".into())
        );
    }

    #[test]
    fn a_valid_reported_endpoint_is_kept() {
        assert_eq!(
            translate(Some("tcp/10.0.2.100:5456".into())),
            Some("tcp/10.0.2.100:5456".to_string())
        );
    }

    /// The correction path is the *second* way a daemon can report an endpoint,
    /// and it is designed to replace the value validated at registration — so
    /// it has to be checked too, or the invariant holds only until the
    /// correction arrives.
    #[test]
    fn an_invalid_reported_endpoint_is_dropped_on_the_correction_path() {
        assert_eq!(
            translate(Some(r#"tcp/1.2.3.4:1","tcp/evil:7447"#.into())),
            None
        );
        assert_eq!(translate(Some("tcp/1.2.3.4:1 rm -rf".into())), None);
        assert_eq!(translate(Some("a".repeat(300))), None);
    }

    /// An explicit withdrawal must still reach the coordinator: it is how a
    /// daemon whose listener failed to bind stops being advertised.
    #[test]
    fn an_explicit_withdrawal_passes_through() {
        assert_eq!(translate(None), None);
    }
}
