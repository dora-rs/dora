use crate::{
    log_subscriber::{Admission, LogSubscriber},
    run::{SpawnedDataflow, resolve_daemon, spawn_dataflow},
    state::{
        self, ArchivedDataflow, CachedResult, DaemonConnection, DaemonConnections,
        PendingDaemonReply, RunningBuild, RunningDataflow,
    },
    topic_subscriber::{FrameSent, MAX_TOPIC_SUBSCRIBER_STALL, TopicSubscriber},
};
use dora_core::{
    config::{NodeId, OperatorId},
    descriptor::DescriptorExt,
    uhlc::{self, HLC},
};
use dora_message::{
    BuildId, SessionId,
    common::{DaemonId, GitSource},
    coordinator_to_cli::{DataflowResult, LogMessage},
    coordinator_to_daemon::{BuildDataflowNodes, DaemonCoordinatorEvent, Timestamped},
    daemon_to_coordinator::{DaemonCoordinatorReply, DataflowDaemonResult},
    descriptor::Descriptor,
};
use eyre::{ContextCompat, WrapErr, bail, eyre};
use futures::future::join_all;
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::PathBuf,
    time::Duration,
};
use uuid::Uuid;

const MAX_TOPIC_DEBUG_PAYLOAD_BYTES: usize = 64 * 1024 * 1024;

// Resolve the dataflow name.
pub(crate) fn resolve_name(
    name: String,
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    archived_dataflows: &indexmap::IndexMap<Uuid, ArchivedDataflow>,
) -> eyre::Result<Uuid> {
    let uuids: Vec<_> = running_dataflows
        .iter()
        .filter(|(_, v)| v.name.as_deref() == Some(name.as_str()))
        .map(|(k, _)| k)
        .copied()
        .collect();
    let archived_uuids: Vec<_> = archived_dataflows
        .iter()
        .filter(|(_, v)| v.name.as_deref() == Some(name.as_str()))
        .map(|(k, _)| k)
        .copied()
        .collect();

    if uuids.is_empty() {
        if archived_uuids.is_empty() {
            bail!("no dataflow with name `{name}`");
        } else if let [uuid] = archived_uuids.as_slice() {
            Ok(*uuid)
        } else {
            bail!(
                "multiple archived dataflows found with name `{name}`, Please provide the UUID instead."
            );
        }
    } else if let [uuid] = uuids.as_slice() {
        Ok(*uuid)
    } else {
        bail!("multiple dataflows found with name `{name}`");
    }
}

/// Register `subscriber` and replay the logs buffered before it attached.
///
/// The backlog is replayed with [`Admission::Always`]: it is already held in
/// memory (at most `MAX_BUFFERED_LOG_MESSAGES` lines) and a reader that just
/// attached must get all of it, so it does not count against the
/// connection's byte cap the way live lines do.
pub(crate) fn attach_log_subscriber(
    log_subscribers: &mut Vec<LogSubscriber>,
    buffered_log_messages: &mut Vec<LogMessage>,
    subscriber: LogSubscriber,
    found_tx: tokio::sync::oneshot::Sender<bool>,
) {
    log_subscribers.push(subscriber);
    let _ = found_tx.send(true);
    for message in std::mem::take(buffered_log_messages) {
        deliver_log_message(log_subscribers, &message, Admission::Always);
    }
}

/// Forward a live log line to every subscriber without waiting.
///
/// This runs inline in the coordinator's event loop for every log line, so
/// it must never wait on a reader (#3794): one connection that reads slowly
/// would otherwise pace the whole coordinator. A connection with more than
/// `MAX_QUEUED_LOG_BYTES` still queued misses the line and is told how many
/// it missed with the next line it gets.
pub(crate) fn send_log_message(log_subscribers: &mut Vec<LogSubscriber>, message: &LogMessage) {
    deliver_log_message(log_subscribers, message, Admission::Capped);
}

/// Forward a one-off status line from the coordinator itself, such as
/// "dataflow finished", a spawn or build-timeout error, or an orphaned
/// dataflow waiting for its daemons.
///
/// Unlike [`send_log_message`] it is never dropped over the byte cap, and it
/// carries any pending dropped-lines notice: it is often the last line the
/// subscribers get before they are dropped with their dataflow or build.
pub(crate) fn send_status_log_message(
    log_subscribers: &mut Vec<LogSubscriber>,
    message: &LogMessage,
) {
    deliver_log_message(log_subscribers, message, Admission::Always);
}

fn deliver_log_message(
    log_subscribers: &mut Vec<LogSubscriber>,
    message: &LogMessage,
    admission: Admission,
) {
    for subscriber in log_subscribers.iter_mut() {
        if subscriber.send(message, admission).is_err() {
            subscriber.close();
        }
    }
    log_subscribers.retain(|s| !s.is_closed());
}

/// Forward a topic debug frame to its subscribers, then remove every closed
/// subscriber and return them.
///
/// Never waits: a subscriber whose channel is full drops the frame (see
/// [`TopicSubscriber::send_frame`]), and one whose channel has refused every
/// frame for [`MAX_TOPIC_SUBSCRIBER_STALL`] is closed. This runs on the event
/// loop, where waiting on a slow CLI would hold up the whole coordinator.
///
/// The daemons keep streaming to a removed subscriber until they get a
/// `StopTopicDebugStream`, so the caller must tear the returned subscriptions
/// down — see [`crate::topic_debug::forward_topic_frames`].
pub(crate) fn send_topic_frames(
    topic_subscribers: &mut BTreeMap<Uuid, TopicSubscriber>,
    subscription_ids: Vec<Uuid>,
    payload: Vec<u8>,
) -> Vec<(Uuid, TopicSubscriber)> {
    if payload.len() > MAX_TOPIC_DEBUG_PAYLOAD_BYTES {
        tracing::warn!(
            "dropping oversized topic debug payload ({} bytes) for {} subscription(s)",
            payload.len(),
            subscription_ids.len()
        );
        return Vec::new();
    }
    // `Arc::new` moves the buffer; `Arc<[u8]>::from(Vec)` would copy all of
    // it (up to the 64 MiB cap) to place the refcount next to the bytes.
    // `send_topic_frame` still copies once per subscriber, to prepend that
    // subscriber's 16-byte id — inherent to the `id ++ payload` WS framing.
    let shared_payload = std::sync::Arc::new(payload);
    let now = tokio::time::Instant::now();
    for subscription_id in subscription_ids {
        if let Some(subscriber) = topic_subscribers.get_mut(&subscription_id) {
            let frame = crate::topic_subscriber::TopicFrame {
                subscription_id,
                payload: shared_payload.clone(),
            };
            match subscriber.send_frame(frame, now) {
                Ok(FrameSent::Queued) => {}
                Ok(FrameSent::Dropped) => {
                    if subscriber
                        .stalled_for(now)
                        .is_some_and(|stalled| stalled >= MAX_TOPIC_SUBSCRIBER_STALL)
                    {
                        tracing::warn!(
                            %subscription_id,
                            "closing topic debug subscriber: its CLI took no frame for {}s",
                            MAX_TOPIC_SUBSCRIBER_STALL.as_secs()
                        );
                        subscriber.close();
                    }
                }
                Err(_) => {
                    subscriber.close();
                }
            }
        }
    }
    topic_subscribers
        .extract_if(.., |_, s| s.is_closed())
        .collect()
}

pub(crate) fn dataflow_result(
    results: &BTreeMap<DaemonId, DataflowDaemonResult>,
    dataflow_uuid: Uuid,
    clock: &uhlc::HLC,
) -> DataflowResult {
    let mut node_results = BTreeMap::new();
    for result in results.values() {
        node_results.extend(result.node_results.clone());
        if let Err(err) = clock.update_with_timestamp(&result.timestamp) {
            tracing::warn!("failed to update HLC: {err}");
        }
    }

    DataflowResult {
        uuid: dataflow_uuid,
        timestamp: clock.new_timestamp(),
        node_results,
    }
}

pub(crate) async fn handle_destroy(
    running_dataflows: &mut HashMap<Uuid, RunningDataflow>,
    daemon_connections: &mut DaemonConnections,
    abortable_events: &futures::stream::AbortHandle,
    clock: &HLC,
    store: &dyn dora_coordinator_store::CoordinatorStore,
) -> Result<(), eyre::ErrReport> {
    abortable_events.abort();
    // Persist Stopping for all running dataflows before sending stop messages.
    for dataflow in running_dataflows.values_mut() {
        if let Err(e) = dataflow
            .make_record(dora_coordinator_store::DataflowStatus::Stopping)
            .and_then(|r| store.put_dataflow(&r))
        {
            tracing::warn!("failed to persist dataflow stopping on destroy: {e}");
        }
    }
    for dataflow_uuid in running_dataflows.keys().cloned().collect::<Vec<_>>() {
        if let Err(e) = stop_dataflow(
            running_dataflows,
            dataflow_uuid,
            daemon_connections,
            clock.new_timestamp(),
            None,
            false,
        )
        .await
        {
            tracing::warn!("failed to stop dataflow {dataflow_uuid} during destroy: {e:#}");
        }
    }

    // `stop_dataflow` returns once the daemons have acknowledged the
    // *request*; the grace → SIGTERM → SIGKILL ladder then runs inside each
    // daemon, long after this returns. Destroying them here used to race that
    // ladder and orphan any node that ignored the cooperative `Stop`
    // (dora-rs/dora#2980). The wait now lives in the daemon's `Destroy`
    // handler, which reaps its own children before it replies — so this await
    // is what makes `dora down` return only after the nodes are gone, for
    // every route that reaches `Destroy` (`dora cluster down`, Ctrl-C, and
    // any direct control-protocol client).
    destroy_daemons(daemon_connections, clock.new_timestamp()).await?;
    // Brief grace period so daemons have time to flush final messages and
    // close their WS connections before the coordinator shuts down the
    // listener. Without this, daemons see "Connection refused" when they
    // try to send a final acknowledgement or reconnect during teardown.
    tokio::time::sleep(std::time::Duration::from_millis(200)).await;
    Ok(())
}

pub(crate) async fn send_heartbeat_message(
    connection: &mut DaemonConnection,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<()> {
    let message = serde_json::to_vec(&Timestamped {
        inner: DaemonCoordinatorEvent::Heartbeat,
        timestamp,
    })
    .context("Could not serialize heartbeat message")?;

    connection
        .send(&message)
        .await
        .wrap_err("failed to send heartbeat message to daemon")
}

pub(crate) fn parse_stop_reply(reply_raw: &[u8]) -> eyre::Result<()> {
    match serde_json::from_slice(reply_raw)
        .wrap_err("failed to deserialize stop reply from daemon")?
    {
        DaemonCoordinatorReply::StopResult(result) => result
            .map_err(|e| eyre!(e))
            .wrap_err("failed to stop dataflow")?,
        other => bail!("unexpected reply after sending stop: {other:?}"),
    }
    Ok(())
}

pub(crate) fn format_stop_errors(
    dataflow_uuid: Uuid,
    total_daemons: usize,
    errors: &[(DaemonId, eyre::Report)],
) -> eyre::Report {
    let daemon_list = errors
        .iter()
        .map(|(id, err)| format!("{id}: {err:#}"))
        .collect::<Vec<_>>()
        .join("; ");
    eyre!(
        "failed to stop dataflow `{dataflow_uuid}` on {} of {total_daemons} daemon(s): {daemon_list}",
        errors.len(),
    )
}

pub(crate) async fn stop_dataflow<'a>(
    running_dataflows: &'a mut HashMap<Uuid, RunningDataflow>,
    dataflow_uuid: Uuid,
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
    grace_duration: Option<Duration>,
    force: bool,
) -> eyre::Result<&'a mut RunningDataflow> {
    let Some(dataflow) = running_dataflows.get_mut(&dataflow_uuid) else {
        bail!("no known running dataflow found with UUID `{dataflow_uuid}`")
    };

    let message = serde_json::to_vec(&Timestamped {
        inner: DaemonCoordinatorEvent::StopDataflow {
            dataflow_id: dataflow_uuid,
            grace_duration,
            force,
        },
        timestamp,
    })?;

    // Best-effort: attempt the stop on every daemon even if some fail, so one
    // unreachable/erroring daemon does not orphan the nodes running on the
    // remaining healthy daemons. Errors are aggregated and reported after all
    // daemons have been attempted (mirrors `run::rollback_spawned_daemons`).
    let mut errors: Vec<(DaemonId, eyre::Report)> = Vec::new();
    for daemon_id in &dataflow.daemons {
        let result: eyre::Result<()> = async {
            let daemon_connection = daemon_connections
                .get_mut(daemon_id)
                .wrap_err("no daemon connection")?;

            let reply_raw = daemon_connection
                .send_and_receive(&message)
                .await
                .wrap_err("failed to send/receive stop message")?;
            parse_stop_reply(&reply_raw)
        }
        .await;

        if let Err(err) = result {
            errors.push((daemon_id.clone(), err));
        }
    }

    if !errors.is_empty() {
        return Err(format_stop_errors(
            dataflow_uuid,
            dataflow.daemons.len(),
            &errors,
        ));
    }

    tracing::info!("successfully send stop dataflow `{dataflow_uuid}` to all daemons");

    Ok(dataflow)
}

pub(crate) fn parse_reload_reply(reply_raw: &[u8]) -> eyre::Result<()> {
    match serde_json::from_slice(reply_raw)
        .wrap_err("failed to deserialize reload reply from daemon")?
    {
        DaemonCoordinatorReply::ReloadResult(result) => result
            .map_err(|e| eyre!(e))
            .wrap_err("failed to reload dataflow")?,
        other => bail!("unexpected reply after sending reload: {other:?}"),
    }
    Ok(())
}

/// Queue `ReloadDataflow` to every daemon of `dataflow_id` without awaiting
/// their replies in the coordinator event loop. The caller waits on the
/// returned [`PendingDaemonReply`] handles in a spawned task.
pub(crate) async fn dispatch_reload_dataflow(
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    dataflow_id: Uuid,
    node_id: NodeId,
    operator_id: Option<OperatorId>,
    daemon_connections: &DaemonConnections,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<Vec<PendingDaemonReply>> {
    let Some(dataflow) = running_dataflows.get(&dataflow_id) else {
        bail!("No running dataflow found with UUID `{dataflow_id}`")
    };
    let message = serde_json::to_vec(&Timestamped {
        inner: DaemonCoordinatorEvent::ReloadDataflow {
            dataflow_id,
            node_id,
            operator_id,
        },
        timestamp,
    })?;

    let mut connections = Vec::with_capacity(dataflow.daemons.len());
    for machine_id in &dataflow.daemons {
        let daemon_connection = daemon_connections
            .get(machine_id)
            .wrap_err("no daemon connection")?;
        connections.push(daemon_connection);
    }

    let mut pending = Vec::with_capacity(connections.len());
    for daemon_connection in connections {
        match daemon_connection.send_request(&message).await {
            Ok(reply) => pending.push(reply),
            Err(err) => {
                for queued in pending {
                    queued.forget().await;
                }
                return Err(err).wrap_err("failed to send/receive reload message");
            }
        }
    }

    Ok(pending)
}

/// Send a single-node command (restart or stop) to the appropriate daemon.
async fn dispatch_node_command(
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    dataflow_id: Uuid,
    node_id: &NodeId,
    event: DaemonCoordinatorEvent,
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
    action: &str,
) -> eyre::Result<DaemonCoordinatorReply> {
    let Some(dataflow) = running_dataflows.get(&dataflow_id) else {
        bail!("No running dataflow found with UUID `{dataflow_id}`")
    };
    let daemon_id = dataflow
        .node_to_daemon
        .get(node_id)
        .with_context(|| format!("node `{node_id}` not found in dataflow `{dataflow_id}`"))?;

    let message = serde_json::to_vec(&Timestamped {
        inner: event,
        timestamp,
    })?;

    let daemon_connection = daemon_connections
        .get_mut(daemon_id)
        .wrap_err("no daemon connection")?;
    let reply_raw = daemon_connection
        .send_and_receive(&message)
        .await
        .wrap_err_with(|| format!("failed to send/receive {action} node message"))?;
    serde_json::from_slice(&reply_raw)
        .wrap_err_with(|| format!("failed to deserialize {action} node reply"))
}

pub(crate) async fn restart_node(
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    dataflow_id: Uuid,
    node_id: NodeId,
    grace_duration: Option<Duration>,
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<()> {
    let reply = dispatch_node_command(
        running_dataflows,
        dataflow_id,
        &node_id,
        DaemonCoordinatorEvent::RestartNode {
            dataflow_id,
            node_id: node_id.clone(),
            grace_duration,
        },
        daemon_connections,
        timestamp,
        "restart",
    )
    .await?;
    match reply {
        DaemonCoordinatorReply::RestartNodeResult(result) => result
            .map_err(|e| eyre!(e))
            .wrap_err("failed to restart node")?,
        other => bail!("unexpected reply after sending restart node: {other:?}"),
    }
    tracing::info!("successfully restarted node `{node_id}` in dataflow `{dataflow_id}`");
    Ok(())
}

pub(crate) async fn stop_node(
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    dataflow_id: Uuid,
    node_id: NodeId,
    grace_duration: Option<Duration>,
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<()> {
    let reply = dispatch_node_command(
        running_dataflows,
        dataflow_id,
        &node_id,
        DaemonCoordinatorEvent::StopNode {
            dataflow_id,
            node_id: node_id.clone(),
            grace_duration,
        },
        daemon_connections,
        timestamp,
        "stop",
    )
    .await?;
    match reply {
        DaemonCoordinatorReply::StopNodeResult(result) => result
            .map_err(|e| eyre!(e))
            .wrap_err("failed to stop node")?,
        other => bail!("unexpected reply after sending stop node: {other:?}"),
    }
    tracing::info!("successfully stopped node `{node_id}` in dataflow `{dataflow_id}`");
    Ok(())
}

/// Pick the daemon that runs `node_id`, for a log request.
///
/// For a **running** dataflow the coordinator already records the exact
/// node→daemon assignment in `node_to_daemon`; that daemon is where the node
/// was spawned and is authoritative. Re-deriving the daemon from the node's
/// `deploy.machine` (as the archived path must) is wrong for a node without an
/// explicit machine when more than one *unnamed* daemon is connected: the
/// machine-`None` branch collects every unnamed daemon and bails with
/// "multiple matching daemon connections", making `dora logs` unavailable for
/// a node that is definitely running on one specific daemon.
///
/// An archived dataflow keeps the `node_to_daemon` map it had when it
/// finished, so a node placed by `deploy.labels` or added at runtime with
/// `dora node add` resolves to the daemon that actually ran it. That daemon is
/// used while it is still connected. If it has disconnected since, a daemon
/// that re-registered for the same machine is used instead; a node that was
/// never assigned falls back to its `deploy.machine`. Archived takes priority
/// when a dataflow id is somehow present in both, matching the previous
/// behavior.
fn resolve_log_daemon_id(
    running_node_to_daemon: Option<&BTreeMap<NodeId, DaemonId>>,
    archived: Option<&ArchivedDataflow>,
    dataflow_id: Uuid,
    node_id: &NodeId,
    daemon_connections: &DaemonConnections,
) -> eyre::Result<DaemonId> {
    if let Some(archived) = archived {
        let machine_id = match archived.node_to_daemon.get(node_id) {
            Some(daemon_id) if daemon_connections.get(daemon_id).is_some() => {
                return Ok(daemon_id.clone());
            }
            Some(daemon_id) => daemon_id.machine_id().map(str::to_owned),
            // `nodes` is keyed by `NodeId` and every `ResolvedNode.id` equals its
            // map key (see `resolve_aliases_and_set_defaults_in_topology`, which
            // also rejects duplicate ids), so a direct lookup is equivalent to —
            // and cheaper than — scanning every entry for a matching `id`.
            None => match archived.nodes.get(node_id) {
                Some(node) => node.deploy.as_ref().and_then(|d| d.machine.clone()),
                None => bail!("No machine contains {}/{}", dataflow_id, node_id),
            },
        };

        let daemon_ids: Vec<_> = match &machine_id {
            None => daemon_connections.unnamed().collect(),
            Some(machine_id) => daemon_connections
                .get_matching_daemon_id(machine_id)
                .into_iter()
                .collect(),
        };
        match &daemon_ids[..] {
            [id] => Ok((*id).clone()),
            [] => bail!("no matching daemon connections for machine ID `{machine_id:?}`"),
            _ => bail!("multiple matching daemon connections for machine ID `{machine_id:?}`"),
        }
    } else if let Some(node_to_daemon) = running_node_to_daemon {
        node_to_daemon.get(node_id).cloned().ok_or_else(|| {
            eyre!("node `{node_id}` is not part of running dataflow `{dataflow_id}`")
        })
    } else {
        bail!("No dataflow found with UUID `{dataflow_id}`")
    }
}

/// Validate an untrusted `node` string from a [`ControlRequest::Logs`] into a
/// [`NodeId`].
///
/// The wire field is a raw `String` (unlike every other node-id-bearing
/// control request, which is typed as `NodeId` and validated at deserialize
/// time), so it may be any bytes. Using the panicking `String -> NodeId`
/// conversion here would unwind the coordinator's single event loop and drop
/// every daemon/CLI connection — a control-plane DoS. Parsing returns a normal
/// error the client receives instead. See #3450 (the node-id sub-case that
/// #650's fix for #648 missed).
///
/// [`ControlRequest::Logs`]: dora_message::cli_to_coordinator::ControlRequest::Logs
pub(crate) fn parse_logs_node_id(node: &str) -> eyre::Result<NodeId> {
    node.parse::<NodeId>()
        .map_err(|err| eyre!("invalid node id `{node}`: {err}"))
}

pub(crate) async fn retrieve_logs(
    running_dataflows: &HashMap<Uuid, RunningDataflow>,
    archived_dataflows: &indexmap::IndexMap<Uuid, ArchivedDataflow>,
    dataflow_id: Uuid,
    node_id: NodeId,
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
    tail: Option<usize>,
) -> eyre::Result<Vec<u8>> {
    let daemon_id = resolve_log_daemon_id(
        running_dataflows
            .get(&dataflow_id)
            .map(|d| &d.node_to_daemon),
        archived_dataflows.get(&dataflow_id),
        dataflow_id,
        &node_id,
        daemon_connections,
    )?;

    let message = serde_json::to_vec(&Timestamped {
        inner: DaemonCoordinatorEvent::Logs {
            dataflow_id,
            node_id: node_id.clone(),
            tail,
        },
        timestamp,
    })?;

    let daemon_connection = daemon_connections
        .get_mut(&daemon_id)
        .wrap_err_with(|| format!("no daemon connection to `{daemon_id}`"))?;

    let reply_raw = daemon_connection
        .send_and_receive(&message)
        .await
        .wrap_err("failed to send/receive logs message")?;
    let reply_logs = match serde_json::from_slice(&reply_raw)
        .wrap_err("failed to deserialize logs reply from daemon")?
    {
        DaemonCoordinatorReply::Logs(logs) => logs,
        other => bail!("unexpected reply after sending logs: {other:?}"),
    };
    tracing::info!("successfully retrieved logs for `{dataflow_id}/{node_id}`");

    reply_logs.map_err(|err| eyre!(err))
}

#[allow(clippy::too_many_arguments)]
#[tracing::instrument(skip(daemon_connections, clock))]
pub(crate) async fn build_dataflow(
    build_id: BuildId,
    session_id: SessionId,
    dataflow: Descriptor,
    git_sources: BTreeMap<NodeId, GitSource>,
    prev_git_sources: BTreeMap<NodeId, GitSource>,
    local_working_dir: Option<PathBuf>,
    clock: &HLC,
    uv: bool,
    daemon_connections: &mut DaemonConnections,
) -> eyre::Result<RunningBuild> {
    let nodes = dataflow.resolve_aliases_and_set_defaults()?;

    // Resolve each node to its target daemon, group git sources by daemon.
    let mut nodes_by_daemon: BTreeMap<DaemonId, Vec<NodeId>> = BTreeMap::new();
    let mut git_sources_by_daemon: BTreeMap<DaemonId, BTreeMap<NodeId, GitSource>> =
        BTreeMap::new();
    let mut prev_git_sources_by_daemon: BTreeMap<DaemonId, BTreeMap<NodeId, GitSource>> =
        BTreeMap::new();

    for (node_id, node) in &nodes {
        let daemon_id = resolve_daemon(daemon_connections, node.deploy.as_ref())?;
        // A hub-sourced node carries `subdir` / `hub` provenance on its git
        // source. A daemon too old to understand those fields can't build it,
        // and the central desugar means it would otherwise fail with an opaque
        // error on the daemon. Refuse up front with a clear, per-node message
        // (P2.10) — the version gate alone can't catch this within an rc line
        // where a pre-hub daemon and a hub-aware coordinator share a version.
        if let Some(gs) = git_sources.get(node_id)
            && (gs.subdir.is_some() || gs.hub.is_some())
            && !daemon_connections.supports_hub_sources(&daemon_id)
        {
            eyre::bail!(
                "node `{node_id}` is a hub package (or a monorepo `subdir` git node), but \
                 daemon `{daemon_id}` is too old to build it — it does not support hub \
                 `subdir`/`hub:` git sources. Upgrade that daemon to a dora build with hub support."
            );
        }
        nodes_by_daemon
            .entry(daemon_id.clone())
            .or_default()
            .push(node_id.clone());
        if let Some(gs) = git_sources.get(node_id) {
            git_sources_by_daemon
                .entry(daemon_id.clone())
                .or_default()
                .insert(node_id.clone(), gs.clone());
        }
        if let Some(gs) = prev_git_sources.get(node_id) {
            prev_git_sources_by_daemon
                .entry(daemon_id)
                .or_default()
                .insert(node_id.clone(), gs.clone());
        }
    }

    let mut daemons = BTreeSet::new();
    for (daemon_id, nodes_on_daemon) in &nodes_by_daemon {
        tracing::debug!(
            "Running dataflow build `{build_id}` on daemon `{daemon_id}` (nodes: {nodes_on_daemon:?})"
        );

        let build_command = BuildDataflowNodes {
            build_id,
            session_id,
            local_working_dir: local_working_dir.clone(),
            git_sources: git_sources_by_daemon.remove(daemon_id).unwrap_or_default(),
            prev_git_sources: prev_git_sources_by_daemon
                .remove(daemon_id)
                .unwrap_or_default(),
            dataflow_descriptor: dataflow.clone(),
            nodes_on_machine: nodes_on_daemon.iter().cloned().collect(),
            uv,
        };
        let message = serde_json::to_vec(&Timestamped {
            inner: DaemonCoordinatorEvent::Build(build_command),
            timestamp: clock.new_timestamp(),
        })?;

        let daemon_connection = daemon_connections
            .get_mut(daemon_id)
            .wrap_err_with(|| format!("no daemon connection for daemon `{daemon_id}`"))?;

        let reply_raw = daemon_connection
            .send_and_receive(&message)
            .await
            .wrap_err("failed to send/receive build message")?;
        match serde_json::from_slice(&reply_raw)
            .wrap_err("failed to deserialize build reply from daemon")?
        {
            DaemonCoordinatorReply::TriggerBuildResult(result) => result
                .map_err(|e| eyre!(e))
                .wrap_err("daemon returned an error")?,
            _ => bail!("unexpected reply"),
        }

        daemons.insert(daemon_id.clone());
    }

    tracing::info!("successfully triggered dataflow build `{build_id}`",);

    Ok(RunningBuild {
        errors: Vec::new(),
        build_result: CachedResult::default(),
        buffered_log_messages: Vec::new(),
        log_subscribers: Vec::new(),
        pending_build_results: daemons,
        build_started_at: std::time::Instant::now(),
    })
}

/// Start `dataflow` as described by `launch`, which the returned
/// `RunningDataflow` keeps so that `dora restart` can relaunch it the same
/// way.
pub(crate) async fn start_dataflow(
    dataflow: Descriptor,
    launch: state::LaunchContext,
    name: Option<String>,
    daemon_connections: &mut DaemonConnections,
    clock: &HLC,
    uv: bool,
) -> eyre::Result<RunningDataflow> {
    let SpawnedDataflow {
        uuid,
        daemons,
        nodes,
        node_to_daemon,
    } = spawn_dataflow(
        launch.build_id,
        launch.session_id,
        dataflow.clone(),
        launch.local_working_dir.clone(),
        daemon_connections,
        clock,
        uv,
        launch.write_events_to.clone(),
    )
    .await?;
    Ok(RunningDataflow {
        uuid,
        name,
        descriptor: dataflow,
        pending_daemons: if daemons.len() > 1 {
            daemons.clone()
        } else {
            BTreeSet::new()
        },
        exited_before_subscribe: Default::default(),
        ready_barrier_released: false,
        daemons: daemons.clone(),
        nodes,
        node_to_daemon,
        persisted_placement: BTreeMap::new(),
        node_metrics: BTreeMap::new(),
        node_finalized: BTreeSet::new(),
        exited_nodes: BTreeSet::new(),
        departed_daemons: BTreeMap::new(),
        node_stopped_at: BTreeMap::new(),
        network_metrics: BTreeMap::new(),
        spawn_result: CachedResult::default(),
        stop_reply_senders: Vec::new(),
        buffered_log_messages: Vec::new(),
        log_subscribers: Vec::new(),
        topic_subscribers: BTreeMap::new(),
        daemon_ack_sequence: daemons.iter().map(|d| (d.clone(), 0)).collect(),
        pending_spawn_results: daemons,
        // Capture the spawn-dispatch start time before any per-daemon
        // spawn RPC has fired so the watchdog can compare against the
        // earliest meaningful moment. The dispatch itself happened in
        // `spawn_dataflow` just above; the `Instant::now()` here is at
        // most a few microseconds late.
        spawn_started_at: std::time::Instant::now(),
        created_at: state::now_millis(),
        store_generation: 0,
        last_recovery_attempt: BTreeMap::new(),
        uv,
        launch,
        state_log_sequence: 0,
        state_log: Vec::new(),
    })
}

async fn destroy_daemon(
    daemon_id: DaemonId,
    daemon_connection: DaemonConnection,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<()> {
    let message = serde_json::to_vec(&Timestamped {
        inner: DaemonCoordinatorEvent::Destroy,
        timestamp,
    })?;

    let reply_raw = daemon_connection
        .send_and_receive(&message)
        .await
        .wrap_err(format!(
            "failed to send/receive destroy message to daemon `{daemon_id}`"
        ))?;
    match serde_json::from_slice(&reply_raw)
        .wrap_err("failed to deserialize destroy reply from daemon")?
    {
        DaemonCoordinatorReply::DestroyResult { result, .. } => result
            .map_err(|e| eyre!(e))
            .wrap_err("failed to destroy dataflow")?,
        other => bail!("unexpected reply after sending `destroy`: {other:?}"),
    }

    tracing::info!("successfully destroyed daemon `{daemon_id}`");
    Ok(())
}

async fn destroy_daemons(
    daemon_connections: &mut DaemonConnections,
    timestamp: uhlc::Timestamp,
) -> eyre::Result<()> {
    let futures = daemon_connections
        .drain()
        .map(|(daemon_id, daemon_connection)| {
            destroy_daemon(daemon_id, daemon_connection, timestamp)
        })
        .collect::<Vec<_>>();
    let results: Vec<std::result::Result<(), eyre::Error>> =
        join_all(futures).await.into_iter().collect::<Vec<_>>();
    for result in results {
        result?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::log_subscriber::{LogQueue, log_queue};
    use crate::state::DaemonConnection;
    use crate::topic_subscriber::TopicSubscriber;

    fn dummy_connection() -> DaemonConnection {
        let (tx, _rx) = tokio::sync::mpsc::channel(1);
        DaemonConnection::new(
            tx,
            std::sync::Arc::new(tokio::sync::Mutex::new(HashMap::new())),
            BTreeMap::new(),
        )
    }

    #[test]
    fn parse_logs_node_id_rejects_invalid_ids_without_panicking() {
        // A raw wire `node` string may be anything; the panicking `.into()`
        // conversion here would take down the coordinator event loop (#3450).
        // These must all come back as graceful errors instead.
        for bad in ["bad name", "", ".hidden", "dora", "a/b", "node\0"] {
            let err = parse_logs_node_id(bad)
                .expect_err(&format!("invalid node id {bad:?} must error, not panic"));
            assert!(err.to_string().contains("invalid node id"), "got: {err}");
        }
    }

    #[test]
    fn parse_logs_node_id_accepts_valid_ids() {
        let node = parse_logs_node_id("cam.left").expect("a valid node id must parse");
        assert_eq!(node, NodeId::from("cam.left".to_string()));
    }

    #[test]
    fn running_logs_use_node_to_daemon_with_multiple_unnamed_daemons() {
        // Two unnamed daemons are connected and the target node has no explicit
        // deploy machine. The machine-based derivation would collect both and
        // bail; `node_to_daemon` resolves the exact daemon that runs the node.
        let node = NodeId::from("worker".to_string());
        let d1 = DaemonId::new(None);
        let d2 = DaemonId::new(None);

        let mut daemon_connections = DaemonConnections::default();
        daemon_connections.add(d1.clone(), dummy_connection());
        daemon_connections.add(d2.clone(), dummy_connection());

        let mut node_to_daemon = BTreeMap::new();
        node_to_daemon.insert(node.clone(), d2.clone());

        let resolved = resolve_log_daemon_id(
            Some(&node_to_daemon),
            None,
            Uuid::nil(),
            &node,
            &daemon_connections,
        )
        .expect("running node must resolve to its recorded daemon");
        assert_eq!(resolved, d2);
    }

    #[test]
    fn running_logs_error_when_node_not_in_dataflow() {
        let node_to_daemon = BTreeMap::new();
        let daemon_connections = DaemonConnections::default();
        let err = resolve_log_daemon_id(
            Some(&node_to_daemon),
            None,
            Uuid::nil(),
            &NodeId::from("ghost".to_string()),
            &daemon_connections,
        )
        .expect_err("a node absent from the dataflow must error");
        assert!(err.to_string().contains("ghost"), "got: {err}");
    }

    fn archived(node_to_daemon: BTreeMap<NodeId, DaemonId>) -> ArchivedDataflow {
        ArchivedDataflow {
            name: None,
            nodes: BTreeMap::new(),
            node_to_daemon,
            spawn_error: None,
        }
    }

    #[test]
    fn archived_logs_use_the_daemon_the_node_ran_on() {
        // The node was placed on the named daemon `gpu-box` (by
        // `deploy.labels` or `dora node add`), not by `deploy.machine`. The
        // machine-based derivation would pick the unnamed daemon instead.
        let node = NodeId::from("detector".to_string());
        let gpu_box = DaemonId::new(Some("gpu-box".to_string()));
        let unnamed = DaemonId::new(None);

        let mut daemon_connections = DaemonConnections::default();
        daemon_connections.add(gpu_box.clone(), dummy_connection());
        daemon_connections.add(unnamed.clone(), dummy_connection());

        let archived = archived(BTreeMap::from([(node.clone(), gpu_box.clone())]));
        let resolved = resolve_log_daemon_id(
            None,
            Some(&archived),
            Uuid::nil(),
            &node,
            &daemon_connections,
        )
        .expect("archived node must resolve to the daemon it ran on");
        assert_eq!(resolved, gpu_box);
    }

    #[test]
    fn archived_logs_follow_a_daemon_that_reconnected() {
        // The daemon that ran the node disconnected after the dataflow
        // finished and re-registered for the same machine under a new id. Its
        // stale id must not be returned, and the node's `deploy.machine` (none
        // here) must not send the request to the unnamed daemon.
        let node = NodeId::from("detector".to_string());
        let gone = DaemonId::new(Some("gpu-box".to_string()));
        let reconnected = DaemonId::new(Some("gpu-box".to_string()));
        let unnamed = DaemonId::new(None);

        let mut daemon_connections = DaemonConnections::default();
        daemon_connections.add(reconnected.clone(), dummy_connection());
        daemon_connections.add(unnamed, dummy_connection());

        let archived = archived(BTreeMap::from([(node.clone(), gone)]));
        let resolved = resolve_log_daemon_id(
            None,
            Some(&archived),
            Uuid::nil(),
            &node,
            &daemon_connections,
        )
        .expect("the reconnected daemon must be found");
        assert_eq!(resolved, reconnected);
    }

    #[test]
    fn unknown_dataflow_errors() {
        let daemon_connections = DaemonConnections::default();
        let err = resolve_log_daemon_id(
            None,
            None,
            Uuid::nil(),
            &NodeId::from("n".to_string()),
            &daemon_connections,
        )
        .expect_err("unknown dataflow must error");
        assert!(err.to_string().contains("No dataflow found"), "got: {err}");
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn send_topic_frames_shares_the_payload_without_copying() {
        let ids = [Uuid::new_v4(), Uuid::new_v4()];
        let mut subscribers = BTreeMap::new();
        let mut receivers = Vec::new();
        for id in ids {
            let (tx, rx) = tokio::sync::mpsc::channel(4);
            subscribers.insert(id, TopicSubscriber::new(BTreeMap::new(), tx));
            receivers.push(rx);
        }
        let payload = vec![7u8; 4096];
        let original = payload.as_ptr();

        send_topic_frames(&mut subscribers, ids.to_vec(), payload);

        for mut rx in receivers {
            let frame = rx.try_recv().expect("subscriber should receive frame");
            assert_eq!(
                frame.payload.as_ptr(),
                original,
                "every subscriber must share the daemon's buffer, not a copy"
            );
        }
    }

    /// A subscriber whose 1-slot channel is full, so every frame offered to
    /// it is refused until its receiver takes one.
    fn full_subscriber() -> (
        Uuid,
        BTreeMap<Uuid, TopicSubscriber>,
        tokio::sync::mpsc::Receiver<crate::topic_subscriber::TopicFrame>,
    ) {
        let subscription_id = Uuid::new_v4();
        let (tx, rx) = tokio::sync::mpsc::channel(1);
        tx.try_send(crate::topic_subscriber::TopicFrame {
            subscription_id,
            payload: std::sync::Arc::new(Vec::new()),
        })
        .unwrap();
        let subscribers =
            BTreeMap::from([(subscription_id, TopicSubscriber::new(BTreeMap::new(), tx))]);
        (subscription_id, subscribers, rx)
    }

    /// A full subscriber channel costs the event loop no time: the frame is
    /// dropped, never waited for. It used to wait up to 100 ms per frame per
    /// subscriber, so a slow CLI could hold the coordinator up for ~10 s.
    #[tokio::test(start_paused = true)]
    async fn send_topic_frames_does_not_wait_on_a_full_channel() {
        let (subscription_id, mut subscribers, mut rx) = full_subscriber();
        let start = tokio::time::Instant::now();
        for _ in 0..200 {
            send_topic_frames(&mut subscribers, vec![subscription_id], vec![0]);
        }
        // Paused time only moves when something waits on a timer.
        assert_eq!(
            tokio::time::Instant::now(),
            start,
            "a full channel must not be waited on"
        );
        assert!(
            subscribers.contains_key(&subscription_id),
            "a drop is not an eviction"
        );
        rx.try_recv().expect("the frame queued before");
        assert!(
            rx.try_recv().is_err(),
            "the 200 frames were dropped, not queued"
        );
    }

    /// A subscriber whose channel refuses every frame for
    /// `MAX_TOPIC_SUBSCRIBER_STALL` (a CLI that stopped reading) is closed,
    /// and not before.
    #[tokio::test(start_paused = true)]
    async fn send_topic_frames_closes_a_subscriber_stalled_for_the_whole_window() {
        let (subscription_id, mut subscribers, _rx) = full_subscriber();
        let send = |subscribers: &mut BTreeMap<Uuid, TopicSubscriber>| {
            send_topic_frames(subscribers, vec![subscription_id], vec![0])
        };

        assert!(
            send(&mut subscribers).is_empty(),
            "the first refused frame starts the stall"
        );
        tokio::time::advance(MAX_TOPIC_SUBSCRIBER_STALL - Duration::from_millis(100)).await;
        assert!(send(&mut subscribers).is_empty());
        assert!(
            subscribers.contains_key(&subscription_id),
            "evicted before the window ended"
        );

        tokio::time::advance(Duration::from_millis(100)).await;
        let evicted = send(&mut subscribers);
        assert_eq!(evicted.len(), 1);
        assert!(
            !subscribers.contains_key(&subscription_id),
            "a stalled subscriber must be evicted"
        );
    }

    /// A slow CLI that still takes a frame now and then is not evicted: a
    /// queued frame ends the stall, and the window starts again.
    #[tokio::test(start_paused = true)]
    async fn a_subscriber_that_takes_a_frame_is_no_longer_stalled() {
        let (subscription_id, mut subscribers, mut rx) = full_subscriber();
        let send = |subscribers: &mut BTreeMap<Uuid, TopicSubscriber>| {
            send_topic_frames(subscribers, vec![subscription_id], vec![0])
        };

        send(&mut subscribers);
        tokio::time::advance(MAX_TOPIC_SUBSCRIBER_STALL - Duration::from_secs(1)).await;
        rx.try_recv().expect("the CLI takes a frame");
        send(&mut subscribers); // queued: the stall ends

        tokio::time::advance(MAX_TOPIC_SUBSCRIBER_STALL - Duration::from_secs(1)).await;
        send(&mut subscribers); // refused again: a new stall starts now
        tokio::time::advance(Duration::from_secs(2)).await;
        assert!(send(&mut subscribers).is_empty());
        assert!(subscribers.contains_key(&subscription_id));
    }

    /// The stall is per connection, not per subscription: the subscriptions of
    /// one CLI connection share its channel, so a busy one can take every slot
    /// the reader frees. A quiet subscription on the same connection then finds
    /// the channel full every time, but the client is reading, so it must not
    /// be evicted (dora-rs/dora#4024 review).
    #[tokio::test(start_paused = true)]
    async fn a_quiet_subscription_sharing_a_busy_connection_is_not_evicted() {
        let (sender, mut rx) = crate::topic_subscriber::topic_frame_channel(1);
        let (busy, quiet) = (Uuid::new_v4(), Uuid::new_v4());
        let mut subscribers = BTreeMap::from([
            (busy, TopicSubscriber::new(BTreeMap::new(), sender.clone())),
            (quiet, TopicSubscriber::new(BTreeMap::new(), sender)),
        ]);

        // 30 s, three stall windows, of the reader taking a frame every
        // 100 ms and the busy subscription refilling the freed slot before the
        // quiet one offers its frame.
        for _ in 0..300 {
            let _ = rx.try_recv();
            send_topic_frames(&mut subscribers, vec![busy], vec![0]);
            send_topic_frames(&mut subscribers, vec![quiet], vec![0]);
            tokio::time::advance(Duration::from_millis(100)).await;
        }
        assert!(
            subscribers.contains_key(&quiet),
            "a subscription on a connection that is reading must not be evicted"
        );
        assert!(subscribers.contains_key(&busy));
    }

    /// A connection that stops reading loses all its subscriptions once its
    /// channel has refused every frame for `MAX_TOPIC_SUBSCRIBER_STALL`.
    #[tokio::test(start_paused = true)]
    async fn a_connection_that_stops_reading_loses_all_its_subscriptions() {
        let (sender, _rx) = crate::topic_subscriber::topic_frame_channel(1);
        let (a, b) = (Uuid::new_v4(), Uuid::new_v4());
        let mut subscribers = BTreeMap::from([
            (a, TopicSubscriber::new(BTreeMap::new(), sender.clone())),
            (b, TopicSubscriber::new(BTreeMap::new(), sender)),
        ]);
        send_topic_frames(&mut subscribers, vec![a], vec![0]); // fills the channel
        send_topic_frames(&mut subscribers, vec![a, b], vec![0]); // refused: the stall starts
        tokio::time::advance(MAX_TOPIC_SUBSCRIBER_STALL).await;
        let evicted = send_topic_frames(&mut subscribers, vec![a, b], vec![0]);
        assert_eq!(evicted.len(), 2);
        assert!(subscribers.is_empty());
    }

    /// Build a minimal `RunningDataflow` running on exactly `daemons`.
    fn dataflow_on(uuid: Uuid, daemons: impl IntoIterator<Item = DaemonId>) -> RunningDataflow {
        let descriptor: Descriptor = serde_json::from_value(serde_json::json!({
            "nodes": [{ "id": "sender", "outputs": ["message"] }]
        }))
        .expect("valid test descriptor");

        RunningDataflow {
            name: None,
            uuid,
            descriptor,
            daemons: daemons.into_iter().collect(),
            pending_daemons: BTreeSet::new(),
            exited_before_subscribe: vec![],
            nodes: BTreeMap::new(),
            node_to_daemon: BTreeMap::new(),
            persisted_placement: BTreeMap::new(),
            node_metrics: BTreeMap::new(),
            node_finalized: BTreeSet::new(),
            exited_nodes: BTreeSet::new(),
            departed_daemons: BTreeMap::new(),
            node_stopped_at: BTreeMap::new(),
            network_metrics: BTreeMap::new(),
            ready_barrier_released: false,
            spawn_result: CachedResult::default(),
            stop_reply_senders: vec![],
            buffered_log_messages: vec![],
            log_subscribers: vec![],
            topic_subscribers: BTreeMap::new(),
            pending_spawn_results: BTreeSet::new(),
            spawn_started_at: std::time::Instant::now(),
            created_at: 0,
            store_generation: 0,
            last_recovery_attempt: BTreeMap::new(),
            uv: false,
            launch: state::LaunchContext::unknown(),
            state_log_sequence: 0,
            state_log: Vec::new(),
            daemon_ack_sequence: BTreeMap::new(),
        }
    }

    /// A connection emulating the ws_daemon handler task for a *healthy* daemon:
    /// it records each request it receives and completes the matching
    /// `pending_replies` oneshot with a successful `StopResult`. Returns the
    /// connection plus the shared log of requests the daemon actually received.
    fn healthy_daemon() -> (
        DaemonConnection,
        std::sync::Arc<tokio::sync::Mutex<Vec<String>>>,
    ) {
        let received = std::sync::Arc::new(tokio::sync::Mutex::new(Vec::new()));
        let pending: std::sync::Arc<
            tokio::sync::Mutex<HashMap<Uuid, tokio::sync::oneshot::Sender<String>>>,
        > = std::sync::Arc::new(tokio::sync::Mutex::new(HashMap::new()));
        let (tx, mut rx) = tokio::sync::mpsc::channel::<String>(8);
        let conn = DaemonConnection::new(tx, pending.clone(), BTreeMap::new());

        let received_task = received.clone();
        tokio::spawn(async move {
            while let Some(msg) = rx.recv().await {
                let value: serde_json::Value =
                    serde_json::from_str(&msg).expect("outgoing request is JSON");
                let id: Uuid = value["id"]
                    .as_str()
                    .expect("request carries an id")
                    .parse()
                    .expect("id is a uuid");
                // Record receipt *before* replying, so a returned `Ok` from
                // `send_and_receive` guarantees the request is already logged.
                received_task.lock().await.push(msg.clone());
                let reply = serde_json::to_string(&DaemonCoordinatorReply::StopResult(Ok(())))
                    .expect("serialize reply");
                if let Some(sender) = pending.lock().await.remove(&id) {
                    let _ = sender.send(reply);
                }
            }
        });

        (conn, received)
    }

    /// A connection whose receiver is dropped, so the very first `send` fails —
    /// modelling an unreachable/disconnected daemon.
    fn broken_daemon() -> DaemonConnection {
        let (tx, rx) = tokio::sync::mpsc::channel::<String>(1);
        drop(rx);
        DaemonConnection::new(
            tx,
            std::sync::Arc::new(tokio::sync::Mutex::new(HashMap::new())),
            BTreeMap::new(),
        )
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn stop_dataflow_is_best_effort_when_a_daemon_fails() {
        // A dataflow on two daemons where the one iterated *first* is
        // unreachable. `DaemonId` orders by machine id, so `broken` (b) sorts
        // before `healthy` (h) in `dataflow.daemons` (a `BTreeSet`): under the
        // old first-failure `?` code the healthy daemon would never be reached
        // and its nodes would be orphaned. Best-effort must still stop it.
        let dataflow_uuid = Uuid::new_v4();
        let broken = DaemonId::new(Some("broken".to_string()));
        let healthy = DaemonId::new(Some("healthy".to_string()));

        let mut daemon_connections = DaemonConnections::default();
        daemon_connections.add(broken.clone(), broken_daemon());
        let (healthy_conn, healthy_received) = healthy_daemon();
        daemon_connections.add(healthy.clone(), healthy_conn);

        let mut running_dataflows = HashMap::new();
        running_dataflows.insert(
            dataflow_uuid,
            dataflow_on(dataflow_uuid, [broken.clone(), healthy.clone()]),
        );

        let timestamp = HLC::default().new_timestamp();
        // `stop_dataflow`'s `Ok` is `&mut RunningDataflow` (not `Debug`), so
        // destructure by hand rather than via `expect_err`.
        let err = match stop_dataflow(
            &mut running_dataflows,
            dataflow_uuid,
            &mut daemon_connections,
            timestamp,
            None,
            false,
        )
        .await
        {
            Ok(_) => panic!("a failing daemon must surface an aggregated error"),
            Err(err) => err,
        };

        // The core property: the healthy daemon was still told to stop even
        // though the daemon iterated before it failed.
        let received = healthy_received.lock().await;
        assert_eq!(
            received.len(),
            1,
            "healthy daemon must receive exactly one stop request"
        );
        assert!(
            received[0].contains("StopDataflow"),
            "healthy daemon must receive a StopDataflow, got: {}",
            received[0]
        );

        // The error is aggregated: it reports one of two daemons failed and
        // names the failing one (so the CLI still learns what broke).
        let msg = format!("{err:#}");
        assert!(
            msg.contains("1 of 2 daemon(s)"),
            "error must aggregate the per-daemon outcome: {msg}"
        );
        assert!(
            msg.contains("broken"),
            "error must name the failed daemon: {msg}"
        );
    }

    fn test_log_message() -> LogMessage {
        LogMessage {
            build_id: None,
            dataflow_id: None,
            node_id: None,
            daemon_id: None,
            // Warn passes an Info-level subscriber, so `send` actually
            // enqueues rather than dropping it at the level filter.
            level: dora_message::common::LogLevel::Warn.into(),
            target: None,
            module_path: None,
            file: None,
            line: None,
            message: "hello".to_string(),
            timestamp: std::time::SystemTime::UNIX_EPOCH.into(),
            fields: None,
        }
    }

    fn log_text(json: &str) -> String {
        let event: serde_json::Value = serde_json::from_str(json).unwrap();
        event["payload"]["message"].as_str().unwrap().to_owned()
    }

    /// A log line whose encoding is just over 1 MiB, so that
    /// `MAX_QUEUED_LOG_BYTES` holds fewer than 16 of them.
    fn big_log_message() -> LogMessage {
        let mut message = test_log_message();
        message.message = "x".repeat(1024 * 1024);
        message
    }

    fn subscriber() -> (LogSubscriber, LogQueue) {
        let (sink, queue) = log_queue();
        (LogSubscriber::new(log::LevelFilter::Info, sink), queue)
    }

    fn drain(queue: &mut LogQueue) -> Vec<String> {
        std::iter::from_fn(|| queue.try_recv())
            .map(|line| log_text(&line))
            .collect()
    }

    /// The event loop never waits on a reader (#3794), and below the byte
    /// cap nothing is dropped, however many lines a burst has.
    #[test]
    fn send_log_message_queues_a_burst_without_waiting_or_dropping() {
        let (subscriber, mut queue) = subscriber();
        let mut subscribers = vec![subscriber];
        for _ in 0..10_000 {
            send_log_message(&mut subscribers, &test_log_message());
        }
        assert_eq!(subscribers.len(), 1);
        assert_eq!(drain(&mut queue).len(), 10_000);
    }

    /// Over the byte cap, live lines are dropped and counted. The next line
    /// that fits goes out right after a notice of how many were dropped: the
    /// notice does not take the place of that line, so a reader that drains
    /// at all keeps getting real lines.
    #[test]
    fn send_log_message_drops_over_the_byte_cap_and_reports_with_the_next_line() {
        let (subscriber, mut queue) = subscriber();
        let mut subscribers = vec![subscriber];
        const SENT: usize = 20;
        for _ in 0..SENT {
            send_log_message(&mut subscribers, &big_log_message());
        }
        assert_eq!(subscribers.len(), 1, "a slow reader must not be evicted");
        let queued = drain(&mut queue).len();
        assert!(
            queued < SENT,
            "the cap must drop some of {SENT} 1 MiB lines"
        );

        let mut next = test_log_message();
        next.message = "next".into();
        send_log_message(&mut subscribers, &next);
        let dropped = SENT - queued;
        assert_eq!(
            drain(&mut queue),
            [
                format!("dropped {dropped} log line(s) because this reader fell behind"),
                "next".to_owned(),
            ]
        );
    }

    /// The notice carries `DROPPED_LOG_LINES_FIELD`, which the CLI uses to
    /// show it past its node and pattern filters.
    #[test]
    fn dropped_lines_notice_carries_its_field() {
        let (subscriber, mut queue) = subscriber();
        let mut subscribers = vec![subscriber];
        for _ in 0..20 {
            send_log_message(&mut subscribers, &big_log_message());
        }
        while queue.try_recv().is_some() {}
        send_log_message(&mut subscribers, &test_log_message());
        let notice: serde_json::Value = serde_json::from_str(&queue.try_recv().unwrap()).unwrap();
        assert!(
            notice["payload"]["fields"]
                .get(dora_message::common::DROPPED_LOG_LINES_FIELD)
                .is_some()
        );
    }

    /// A coordinator status line, often the last one before the subscribers
    /// are dropped with their dataflow, is never dropped over the cap and
    /// flushes a pending notice, even when the line itself is filtered.
    #[test]
    fn send_status_log_message_bypasses_the_cap_and_flushes_the_notice() {
        let (subscriber, mut queue) = subscriber();
        let mut subscribers = vec![subscriber];
        for _ in 0..20 {
            send_log_message(&mut subscribers, &big_log_message());
        }
        let mut finished = test_log_message();
        finished.message = "dataflow finished".into();
        send_status_log_message(&mut subscribers, &finished);
        let lines = drain(&mut queue);
        assert!(lines[lines.len() - 2].starts_with("dropped "));
        assert_eq!(lines.last().unwrap(), "dataflow finished");

        // Over the cap again, then a status line below the subscriber's
        // level: the notice still goes out, the line does not.
        for _ in 0..20 {
            send_log_message(&mut subscribers, &big_log_message());
        }
        let mut debug = test_log_message();
        debug.level = dora_message::common::LogLevel::Debug.into();
        send_status_log_message(&mut subscribers, &debug);
        let lines = drain(&mut queue);
        assert!(lines.last().unwrap().starts_with("dropped "));
    }

    /// Attaching replays the whole backlog, even one larger than the byte
    /// cap: it is already held in memory and a reader that just attached
    /// must get all of it.
    #[test]
    fn attach_log_subscriber_replays_a_backlog_over_the_byte_cap() {
        const BACKLOG: usize = 20;
        let (subscriber, mut queue) = subscriber();
        let (found_tx, found_rx) = tokio::sync::oneshot::channel::<bool>();
        let mut subscribers = Vec::new();
        let mut buffered = vec![big_log_message(); BACKLOG];
        attach_log_subscriber(&mut subscribers, &mut buffered, subscriber, found_tx);

        assert_eq!(found_rx.blocking_recv(), Ok(true));
        assert!(buffered.is_empty(), "the backlog is handed over once");
        assert_eq!(subscribers.len(), 1);
        assert_eq!(drain(&mut queue).len(), BACKLOG);
    }

    /// A topic subscriber that got closed (its CLI went away) is evicted when
    /// the next frame arrives; its daemon streams must be stopped at the same
    /// time. Evicting it silently left the daemons streaming until the
    /// dataflow ended, and a later `TopicUnsubscribe` found nothing to stop.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn closed_topic_subscriber_stops_its_daemon_streams() {
        let dataflow_uuid = Uuid::new_v4();
        let daemon = DaemonId::new(Some("healthy".to_string()));
        let mut daemon_connections = DaemonConnections::default();
        let (conn, received) = healthy_daemon();
        daemon_connections.add(daemon.clone(), conn);

        let subscription_id = Uuid::new_v4();
        let (tx, rx) = tokio::sync::mpsc::channel(4);
        drop(rx); // the CLI side is gone
        let subscriber = TopicSubscriber::new(
            BTreeMap::from([(
                daemon.clone(),
                vec![(NodeId::from("sender".to_string()), "message".into())],
            )]),
            tx,
        );
        let mut dataflow = dataflow_on(dataflow_uuid, [daemon]);
        dataflow
            .topic_subscribers
            .insert(subscription_id, subscriber);
        let mut running_dataflows = HashMap::from([(dataflow_uuid, dataflow)]);

        crate::topic_debug::forward_topic_frames(
            &mut running_dataflows,
            &mut daemon_connections,
            dataflow_uuid,
            vec![subscription_id],
            vec![1, 2, 3],
            &HLC::default(),
        )
        .await;

        assert!(
            running_dataflows[&dataflow_uuid]
                .topic_subscribers
                .is_empty(),
            "the closed subscriber must be evicted"
        );
        // The stop is sent from a spawned task; give it a moment to arrive.
        let deadline = tokio::time::Instant::now() + std::time::Duration::from_secs(5);
        while received.lock().await.is_empty() && tokio::time::Instant::now() < deadline {
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
        let received = received.lock().await;
        assert_eq!(received.len(), 1, "expected one stop request: {received:?}");
        assert!(
            received[0].contains("StopTopicDebugStream")
                && received[0].contains(&subscription_id.to_string()),
            "daemon must be told to stop the evicted stream, got {}",
            received[0]
        );
    }

    /// Evicting a subscriber must not wait for the daemon's reply. The daemon
    /// streaming the frames may have its WS task blocked on the full event
    /// channel, where it can neither forward the stop nor read the reply;
    /// awaiting it inside the event loop would stall the whole coordinator
    /// until `TCP_READ_TIMEOUT`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn evicting_a_topic_subscriber_does_not_wait_for_the_daemon() {
        let dataflow_uuid = Uuid::new_v4();
        let daemon = DaemonId::new(Some("stalled".to_string()));
        // Accepts outgoing commands but never replies, like a daemon WS task
        // that is blocked on `event_tx.send`.
        let (tx, _stalled_rx) = tokio::sync::mpsc::channel::<String>(8);
        let mut daemon_connections = DaemonConnections::default();
        daemon_connections.add(
            daemon.clone(),
            DaemonConnection::new(
                tx,
                std::sync::Arc::new(tokio::sync::Mutex::new(HashMap::new())),
                BTreeMap::new(),
            ),
        );

        let subscription_id = Uuid::new_v4();
        let (sub_tx, sub_rx) = tokio::sync::mpsc::channel(4);
        drop(sub_rx);
        let subscriber = TopicSubscriber::new(
            BTreeMap::from([(
                daemon.clone(),
                vec![(NodeId::from("sender".to_string()), "message".into())],
            )]),
            sub_tx,
        );
        let mut dataflow = dataflow_on(dataflow_uuid, [daemon]);
        dataflow
            .topic_subscribers
            .insert(subscription_id, subscriber);
        let mut running_dataflows = HashMap::from([(dataflow_uuid, dataflow)]);

        tokio::time::timeout(
            std::time::Duration::from_secs(2),
            crate::topic_debug::forward_topic_frames(
                &mut running_dataflows,
                &mut daemon_connections,
                dataflow_uuid,
                vec![subscription_id],
                vec![1, 2, 3],
                &HLC::default(),
            ),
        )
        .await
        .expect("frame forwarding must not block on the evicted subscriber's teardown");
        assert!(
            running_dataflows[&dataflow_uuid]
                .topic_subscribers
                .is_empty()
        );
    }
}
