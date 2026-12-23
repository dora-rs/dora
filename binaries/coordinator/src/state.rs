use crate::{log_subscriber::LogSubscriber, topic_subscriber::TopicSubscriber};
use dora_coordinator_store::{CoordinatorStore, DataflowRecord, DataflowStatus};
use dora_core::config::NodeId;
use dora_message::{
    BuildId, DataflowId, SessionId,
    common::DaemonId,
    coordinator_to_cli::{ControlRequestReply, LogMessage},
    coordinator_to_daemon::{StateCatchUpEntry, StateCatchUpOperation},
    daemon_to_coordinator::{FaultToleranceSnapshot, NodeMetrics},
    descriptor::{Deploy, Descriptor, ResolvedNode},
};
use eyre::eyre;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;
use tokio::sync::{Mutex, mpsc, oneshot};
use uuid::Uuid;

/// A deferred restart: the coordinator has sent `StopDataflow` and is waiting
/// for all daemons to confirm the dataflow has actually finished before starting
/// the replacement. Avoids the race where new nodes spawn before old nodes'
/// Zenoh subscribers/declarations are torn down (dora-rs/dora#2082).
pub(crate) struct PendingRestart {
    pub descriptor: Descriptor,
    pub name: Option<String>,
    pub uv: bool,
    pub launch: LaunchContext,
    pub reply_sender: oneshot::Sender<eyre::Result<ControlRequestReply>>,
}

/// What a dataflow was started with besides its descriptor, kept so that
/// `dora restart` relaunches it the same way: relative node paths resolve
/// against `local_working_dir`, nodes built by `dora build` find their
/// artifacts through `build_id` and `session_id`, and nodes keep writing
/// their events to `write_events_to` (`DORA_WRITE_EVENTS_TO`).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct LaunchContext {
    pub build_id: Option<BuildId>,
    pub session_id: SessionId,
    pub local_working_dir: Option<PathBuf>,
    pub write_events_to: Option<PathBuf>,
}

/// The [`LaunchContext`] of each dataflow that lost every daemon and was
/// removed from `running_dataflows` by an orphan reclaim.
///
/// The persisted record does not carry it, so without this the entry that
/// `reestablish_running_dataflow` rebuilds on reconnect would get
/// [`LaunchContext::unknown`], and a later `dora restart` would relaunch with
/// no build, a fresh session and no working directory. Kept in memory only:
/// a coordinator restart still loses it. Entries whose dataflow is no longer
/// `Recovering` are dropped by the recovery-timeout sweep.
pub(crate) type ReclaimedLaunches = HashMap<DataflowId, LaunchContext>;

impl LaunchContext {
    /// For a dataflow whose launch context was not kept (one recovered from
    /// the store): a fresh session with no build, run in the daemon's own
    /// working directory.
    pub(crate) fn unknown() -> Self {
        Self {
            build_id: None,
            session_id: SessionId::generate(),
            local_working_dir: None,
            write_events_to: None,
        }
    }
}

/// `DaemonId` (as its `Display` string) -> the daemon's WS peer address.
///
/// Shared with the WS server, so a `ResolveMachine` reply can carry the target
/// daemon's direct-TCP data listener address.
pub(crate) type DaemonPeerAddrs = Arc<std::sync::RwLock<HashMap<String, SocketAddr>>>;

#[derive(Default)]
pub(crate) struct DaemonConnections {
    daemons: BTreeMap<DaemonId, DaemonConnection>,
    /// Kept in step with `daemons` by `add`, `remove` and `drain`, so an entry
    /// cannot outlive its connection: a daemon that comes back registers under
    /// a fresh `DaemonId`, so a stale entry would never be overwritten or read
    /// again — one leaked entry per daemon restart.
    peer_addrs: DaemonPeerAddrs,
}

impl DaemonConnections {
    pub(crate) fn with_peer_addrs(peer_addrs: DaemonPeerAddrs) -> Self {
        Self {
            daemons: BTreeMap::new(),
            peer_addrs,
        }
    }

    #[cfg(test)]
    pub(crate) fn peer_addrs(&self) -> DaemonPeerAddrs {
        self.peer_addrs.clone()
    }

    fn peer_addrs_mut(&self) -> std::sync::RwLockWriteGuard<'_, HashMap<String, SocketAddr>> {
        self.peer_addrs.write().unwrap_or_else(|e| e.into_inner())
    }

    pub(crate) fn add(&mut self, daemon_id: DaemonId, connection: DaemonConnection) {
        {
            let mut peer_addrs = self.peer_addrs_mut();
            match connection.peer_addr {
                Some(addr) => peer_addrs.insert(daemon_id.to_string(), addr),
                None => peer_addrs.remove(&daemon_id.to_string()),
            };
        }
        let previous = self.daemons.insert(daemon_id.clone(), connection);
        if previous.is_some() {
            tracing::info!("closing previous connection `{daemon_id}` on new register");
        }
    }

    pub(crate) fn get(&self, id: &DaemonId) -> Option<&DaemonConnection> {
        self.daemons.get(id)
    }

    pub(crate) fn get_mut(&mut self, id: &DaemonId) -> Option<&mut DaemonConnection> {
        self.daemons.get_mut(id)
    }

    pub(crate) fn get_matching_daemon_id(&self, machine_id: &str) -> Option<&DaemonId> {
        self.daemons
            .keys()
            .find(|id| id.matches_machine_id(machine_id))
    }

    /// Whether the given daemon advertised support for hub-sourced git nodes
    /// (`subdir` / `hub` provenance, P2.10). Unknown daemon → `false`.
    pub(crate) fn supports_hub_sources(&self, id: &DaemonId) -> bool {
        self.daemons.get(id).is_some_and(|c| c.supports_hub_sources)
    }

    /// Whether the given daemon advertised support for per-node `config:`
    /// delivery from `ResolvedNode::config`. Unknown daemon → `false`.
    pub(crate) fn supports_node_config(&self, id: &DaemonId) -> bool {
        self.daemons.get(id).is_some_and(|c| c.supports_node_config)
    }

    pub(crate) fn drain(&mut self) -> impl Iterator<Item = (DaemonId, DaemonConnection)> {
        self.peer_addrs_mut().clear();
        std::mem::take(&mut self.daemons).into_iter()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.daemons.is_empty()
    }

    pub(crate) fn iter_mut(&mut self) -> impl Iterator<Item = (&DaemonId, &mut DaemonConnection)> {
        self.daemons.iter_mut()
    }

    pub(crate) fn remove(&mut self, daemon_id: &DaemonId) -> Option<DaemonConnection> {
        self.peer_addrs_mut().remove(&daemon_id.to_string());
        self.daemons.remove(daemon_id)
    }

    /// Returns the `connection_id` of the currently-registered connection for
    /// `daemon_id`, or `None` if the daemon is not connected.
    pub(crate) fn connection_id_of(&self, daemon_id: &DaemonId) -> Option<Uuid> {
        self.daemons.get(daemon_id).map(|c| c.connection_id)
    }

    /// Zenoh endpoints of every connected daemon except `joining`, for a
    /// daemon that is registering now (from `joining_addr`) to dial.
    ///
    /// `joining` is excluded so a re-registering daemon is not told to dial
    /// its own previous listener: `add` has not replaced its entry yet at the
    /// point the register reply is built, and that endpoint is either its own
    /// (a self-dial) or dead (the process restarted with a fresh ephemeral
    /// port).
    ///
    /// A loopback endpoint is handed out only to a daemon on the same host,
    /// which is decided by the address each of the two reached the coordinator
    /// from: both loopback means both run where the coordinator runs. This is
    /// what lets two daemons on one machine (`dora up` plus a second
    /// `dora daemon`, or the `multiple-daemons` example) link without
    /// multicast, while a daemon on another machine is never pointed at its
    /// own loopback. The peer address is a proxy: a daemon that reaches the
    /// coordinator through a local port forward (`ssh -L`, a container's
    /// forwarded port) looks local too and is handed loopback endpoints it
    /// cannot use — a futile dial, since discovered endpoints leave multicast
    /// scouting on, but not a lost link.
    pub(crate) fn zenoh_endpoints_for(
        &self,
        joining: &DaemonId,
        joining_addr: Option<SocketAddr>,
    ) -> Vec<String> {
        let joining_is_local = is_local_peer(joining_addr);
        self.daemons
            .iter()
            .filter(|(id, _)| *id != joining)
            .filter_map(|(_, conn)| conn.zenoh_endpoint_for_peer(joining_is_local))
            .collect()
    }

    /// The zenoh endpoint of `daemon` that a peer on this host (`peer_is_local`)
    /// or on another one can dial, by the same rule as
    /// [`zenoh_endpoints_for`](Self::zenoh_endpoints_for). `None` if the
    /// daemon is not connected, has reported no endpoint, or only a loopback
    /// one that the peer can't reach.
    pub(crate) fn zenoh_endpoint_for(
        &self,
        daemon: &DaemonId,
        peer_is_local: bool,
    ) -> Option<String> {
        self.daemons
            .get(daemon)?
            .zenoh_endpoint_for_peer(peer_is_local)
    }

    /// Record (or, with `None`, withdraw) a daemon's zenoh endpoint after it
    /// verified its listener. Unknown daemon → no-op.
    pub(crate) fn set_zenoh_endpoint(&mut self, id: &DaemonId, endpoint: Option<String>) {
        if let Some(conn) = self.daemons.get_mut(id) {
            conn.zenoh_listen_endpoint = endpoint;
        }
    }

    pub(crate) fn unnamed(&self) -> impl Iterator<Item = &DaemonId> {
        self.daemons.keys().filter(|id| id.machine_id().is_none())
    }

    /// Find the first daemon whose labels are a superset of `required`.
    pub(crate) fn get_matching_daemon_by_labels(
        &self,
        required: &BTreeMap<String, String>,
    ) -> Option<&DaemonId> {
        self.daemons.iter().find_map(|(id, conn)| {
            let all_match = required.iter().all(|(k, v)| conn.labels.get(k) == Some(v));
            if all_match { Some(id) } else { None }
        })
    }

    /// Whether a daemon on the same machine as `daemon` is connected and its
    /// status report has been reconciled. A re-registering daemon gets a new
    /// `DaemonId`, so named daemons are matched by machine id and an unnamed
    /// one by any unnamed daemon. Registration alone is not enough: the
    /// daemon's running nodes only enter `node_to_daemon` with its separate
    /// `StatusReport`, so before that a still-running producer would look
    /// exited.
    pub(crate) fn has_reported_daemon_on_machine_of(&self, daemon: &DaemonId) -> bool {
        self.daemons.iter().any(|(id, conn)| {
            conn.status_reported
                && match daemon.machine_id() {
                    Some(machine) => id.matches_machine_id(machine),
                    None => id.machine_id().is_none(),
                }
        })
    }

    /// Pick the daemon that should run a node added to a running dataflow
    /// (`dora node add`), honouring the node's `deploy` placement the same way
    /// the static spawn path does (machine > labels > unnamed), but only among
    /// `dataflow_daemons`, the daemons that already run the dataflow.
    ///
    /// A declared machine or label set that no daemon of the dataflow matches
    /// is an error rather than a silent fallback, so the node never runs on a
    /// host it did not ask for (#3672). Without a placement, the daemon that
    /// hosts the node's upstream producers is preferred, then an unnamed
    /// daemon like in the static path, then any daemon of the dataflow.
    ///
    /// `producer_daemons` are the daemons hosting the nodes whose outputs the
    /// new node subscribes to. `AddNode` only wires inputs on the daemon it is
    /// sent to, so a node placed anywhere else would never receive them; that
    /// is rejected until cross-daemon dynamic topology is supported.
    pub(crate) fn resolve_add_node_daemon(
        &self,
        dataflow_daemons: &BTreeSet<DaemonId>,
        producer_daemons: &BTreeSet<DaemonId>,
        deploy: Option<&Deploy>,
    ) -> eyre::Result<DaemonId> {
        let chosen = match deploy {
            Some(Deploy {
                machine: Some(machine),
                ..
            }) => dataflow_daemons
                .iter()
                .find(|id| id.matches_machine_id(machine))
                .cloned()
                .ok_or_else(|| {
                    eyre!("no daemon of this dataflow matches machine id `{machine}`")
                })?,
            Some(d) if !d.labels.is_empty() => {
                let matches_labels = |id: &&DaemonId| {
                    self.daemons.get(*id).is_some_and(|conn| {
                        d.labels.iter().all(|(k, v)| conn.labels.get(k) == Some(v))
                    })
                };
                // Of several matching daemons, take the producers' one so
                // the co-location check below doesn't reject a request
                // that a matching daemon can satisfy.
                dataflow_daemons
                    .iter()
                    .filter(|id| producer_daemons.contains(*id))
                    .chain(dataflow_daemons.iter())
                    .find(matches_labels)
                    .cloned()
                    .ok_or_else(|| {
                        eyre!("no daemon of this dataflow matches labels {:?}", d.labels)
                    })?
            }
            _ => producer_daemons
                .iter()
                .filter(|id| producer_daemons.len() == 1 && dataflow_daemons.contains(*id))
                .chain(
                    dataflow_daemons
                        .iter()
                        .filter(|id| id.machine_id().is_none()),
                )
                .chain(dataflow_daemons.iter())
                .next()
                .cloned()
                .ok_or_else(|| eyre!("no daemons registered for this dataflow"))?,
        };
        if producer_daemons.iter().any(|producer| *producer != chosen) {
            eyre::bail!(
                "the node would run on daemon `{chosen}`, but its inputs come from \
                 daemon(s) {producer_daemons:?}; adding a node on a different daemon \
                 than its upstream producers is not supported yet"
            );
        }
        Ok(chosen)
    }
}

#[derive(Clone)]
pub(crate) struct DaemonConnection {
    pub(crate) sender: mpsc::Sender<String>,
    /// Shared with the ws_daemon handler task to resolve correlation-based replies.
    pub(crate) pending_replies: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>>,
    /// The daemon's WS peer address as seen by the coordinator (set at
    /// registration). Lets other daemons reach this daemon's direct-TCP
    /// memory-pool data listener.
    pub(crate) peer_addr: Option<std::net::SocketAddr>,
    /// The coordinator's own address on this daemon's WS connection. A
    /// `peer_addr` equal to it means the daemon runs on the coordinator's
    /// host even though it did not connect over loopback.
    pub(crate) coordinator_local_addr: Option<std::net::SocketAddr>,
    pub(crate) last_heartbeat: Instant,
    pub(crate) labels: BTreeMap<String, String>,
    /// Whether this connection's `StatusReport` has been reconciled, i.e.
    /// the nodes it runs are in the dataflows' `node_to_daemon`.
    pub(crate) status_reported: bool,
    /// Latest fault tolerance stats from this daemon (updated on each heartbeat).
    pub(crate) ft_stats: Option<FaultToleranceSnapshot>,
    /// Whether this daemon can build/spawn hub-sourced git nodes (`subdir` /
    /// `hub` provenance, P2.10). Reported at registration; defaults `false`
    /// for a daemon too old to advertise it, so the coordinator can refuse to
    /// route a hub node to it with a clear error.
    pub(crate) supports_hub_sources: bool,
    /// Whether this daemon delivers per-node `config:` blocks from
    /// `ResolvedNode::config`. Reported at registration; defaults `false`
    /// for a daemon too old to advertise it, so the coordinator can refuse to
    /// route a configured node to it with a clear error.
    pub(crate) supports_node_config: bool,
    /// Unique ID for this connection instance. Used to distinguish a stale
    /// connection's `DaemonExit` from a freshly re-registered connection
    /// that reused the same `DaemonId` (daemon reconnect race, #2392).
    pub(crate) connection_id: Uuid,
    /// The zenoh endpoint this daemon reported as bound, handed to daemons
    /// that register later so they can dial it.
    ///
    /// `None` until the daemon reports one, and it only reports a listener it
    /// verified as bound — so an entry here always has something behind it.
    /// Lives on the connection rather than in a side map so it is pruned with
    /// the connection: a daemon that dropped must not keep being advertised,
    /// and a restarted one replaces its own stale entry on re-register.
    pub(crate) zenoh_listen_endpoint: Option<String>,
    /// Consecutive coordinator→daemon heartbeat-send timeouts (the bounded
    /// command channel was full when the 500 ms heartbeat deadline elapsed).
    /// Reset to 0 on any completed send. A transient streak is tolerated as
    /// backpressure; a persistent one escalates to a disconnect (see
    /// `MAX_CONSECUTIVE_HEARTBEAT_SEND_TIMEOUTS`).
    pub(crate) consecutive_heartbeat_send_timeouts: u32,
    /// Orders param writes queued to this daemon (#3683). `dora param
    /// set`/`delete` holds it from persisting the change to queuing its
    /// forward, and a persisted-param replay holds it from reading one param
    /// from the store to queuing it. The daemon applies commands in the
    /// order they are queued, so a replay can never land a value on the
    /// daemon after a newer one from a `set`, nor bring back a deleted param.
    ///
    /// Held only until the message is queued, never while waiting for the
    /// reply (see [`Self::send_request`]). The event loop takes it for every
    /// `set`/`delete`, so this keeps a `set` from also waiting out the
    /// replies to a concurrent replay. Per connection, so writes to different
    /// daemons never wait on each other.
    pub(crate) param_write_lock: Arc<Mutex<()>>,
}

/// A request queued to a daemon by [`DaemonConnection::send_request`] whose
/// reply has not been awaited yet.
pub(crate) struct PendingDaemonReply {
    id: Uuid,
    reply_rx: oneshot::Receiver<String>,
    pending_replies: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>>,
}

impl PendingDaemonReply {
    /// Wait for the daemon's reply, for at most `TCP_READ_TIMEOUT`.
    pub(crate) async fn wait(mut self) -> eyre::Result<Vec<u8>> {
        match tokio::time::timeout(
            dora_message::TCP_READ_TIMEOUT,
            std::future::poll_fn(|cx| self.poll_reply(cx)),
        )
        .await
        {
            Ok(result) => result,
            Err(_) => {
                self.forget().await;
                Err(eyre!("timeout waiting for daemon WS reply"))
            }
        }
    }

    /// Poll for the daemon's reply, with no timeout. Must not be called again
    /// once it has returned `Ready`.
    pub(crate) fn poll_reply(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<eyre::Result<Vec<u8>>> {
        std::pin::Pin::new(&mut self.reply_rx)
            .poll(cx)
            .map(|received| decode_daemon_reply(received.ok()))
    }

    /// The daemon's reply if the WS layer has already delivered it (or
    /// dropped its channel), without waiting. Must not be called once a poll
    /// or an earlier call has returned the reply.
    pub(crate) fn try_reply(&mut self) -> Option<eyre::Result<Vec<u8>>> {
        match self.reply_rx.try_recv() {
            Err(oneshot::error::TryRecvError::Empty) => None,
            received => Some(decode_daemon_reply(received.ok())),
        }
    }

    /// Stop expecting the reply: drop its entry from the connection's pending
    /// replies, so it does not keep holding one of the slots.
    pub(crate) async fn forget(&self) {
        self.pending_replies.lock().await.remove(&self.id);
    }
}

/// What the WS layer delivered for a request, as its result. `None` means the
/// reply channel was dropped.
fn decode_daemon_reply(received: Option<String>) -> eyre::Result<Vec<u8>> {
    let response_json = received.ok_or_else(|| eyre!("daemon WS reply channel dropped"))?;

    // A WS-level failure on the daemon side arrives as a `{"ws_error": ...}`
    // envelope (see `handle_daemon_response` in `ws_daemon.rs`). It matches
    // no `DaemonCoordinatorReply` variant, so returning it verbatim would
    // make every caller fail with an opaque "failed to deserialize ... reply"
    // and drop the daemon's real error text (it would survive only in a log
    // line). Surface it as an `Err` carrying that text instead.
    if let Ok(WsErrorEnvelope { ws_error }) =
        serde_json::from_str::<WsErrorEnvelope>(&response_json)
    {
        return Err(eyre!("daemon returned error: {ws_error}"));
    }

    Ok(response_json.into_bytes())
}

/// The envelope `handle_daemon_response` (see `ws_daemon.rs`) produces when a
/// daemon replies with a WS-level `error` instead of a result. `deny_unknown_fields`
/// keeps it from ever matching a real `DaemonCoordinatorReply` payload.
#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct WsErrorEnvelope {
    ws_error: String,
}

/// Whether a peer reached the coordinator over loopback, i.e. runs on the
/// coordinator's host. `to_canonical` so a dual-stack coordinator socket, which
/// reports an IPv4 peer as `::ffff:127.0.0.1`, still recognizes it as loopback.
pub(crate) fn is_local_peer(addr: Option<SocketAddr>) -> bool {
    addr.is_some_and(|addr| addr.ip().to_canonical().is_loopback())
}

impl DaemonConnection {
    /// This daemon's zenoh endpoint, if a peer that is (`peer_is_local`) or
    /// isn't on the coordinator's host can dial it: a routable endpoint always,
    /// a loopback one only when both the peer and this daemon are local.
    fn zenoh_endpoint_for_peer(&self, peer_is_local: bool) -> Option<String> {
        let endpoint = self.zenoh_listen_endpoint.clone()?;
        if !dora_core::topics::zenoh_endpoint_is_loopback(&endpoint) {
            return Some(endpoint);
        }
        (peer_is_local && is_local_peer(self.peer_addr)).then_some(endpoint)
    }

    pub(crate) fn new(
        sender: mpsc::Sender<String>,
        pending_replies: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>>,
        labels: BTreeMap<String, String>,
    ) -> Self {
        Self {
            sender,
            pending_replies,
            peer_addr: None,
            coordinator_local_addr: None,
            last_heartbeat: Instant::now(),
            labels,
            status_reported: false,
            ft_stats: None,
            // set from the register request at the real registration site;
            // conservative default keeps non-registration constructors safe
            supports_hub_sources: false,
            supports_node_config: false,
            connection_id: Uuid::new_v4(),
            zenoh_listen_endpoint: None,
            consecutive_heartbeat_send_timeouts: 0,
            param_write_lock: Default::default(),
        }
    }

    /// Maximum number of in-flight requests per daemon WebSocket connection.
    ///
    /// `pending_replies` is an `Arc<Mutex<_>>` shared by every
    /// `DaemonConnection` clone, so this cap is enforced globally across all
    /// clones of one connection rather than independently per clone.
    const MAX_PENDING_REPLIES: usize = 256;

    /// Send a message to the daemon and wait for a reply.
    ///
    /// `message` is already-serialized JSON, so it is embedded into the envelope
    /// verbatim rather than re-parsed into a `serde_json::Value` first.
    pub(crate) async fn send_and_receive(&self, message: &[u8]) -> eyre::Result<Vec<u8>> {
        self.send_request(message).await?.wait().await
    }

    /// Queue a request to the daemon, returning once it is queued. Its reply
    /// is awaited separately through the returned [`PendingDaemonReply`], so
    /// a caller can release a lock that orders its sends before waiting.
    pub(crate) async fn send_request(&self, message: &[u8]) -> eyre::Result<PendingDaemonReply> {
        let id = Uuid::new_v4();
        let params_str =
            std::str::from_utf8(message).map_err(|e| eyre!("outgoing message not UTF-8: {e}"))?;
        let json = format!(r#"{{"id":"{id}","method":"daemon_command","params":{params_str}}}"#);

        let (reply_tx, reply_rx) = oneshot::channel();
        {
            let mut pending = self.pending_replies.lock().await;
            if pending.len() >= Self::MAX_PENDING_REPLIES {
                return Err(eyre!(
                    "too many pending daemon replies ({}), refusing new request",
                    pending.len()
                ));
            }
            pending.insert(id, reply_tx);
        }

        if self.sender.send(json).await.is_err() {
            // The send failed, so no reply will ever arrive for `id`. Remove the
            // pending entry we just inserted; otherwise it lingers in the map
            // until the connection is dropped, needlessly consuming one of the
            // `MAX_PENDING_REPLIES` slots. Mirrors the cleanup on timeout in
            // `PendingDaemonReply::wait`.
            self.pending_replies.lock().await.remove(&id);
            return Err(eyre!("WS daemon send channel closed"));
        }

        Ok(PendingDaemonReply {
            id,
            reply_rx,
            pending_replies: self.pending_replies.clone(),
        })
    }

    /// Send a message to the daemon without waiting for a reply (fire-and-forget).
    ///
    /// `message` is already-serialized JSON, so it is embedded into the envelope
    /// verbatim rather than re-parsed into a `serde_json::Value` first.
    pub(crate) async fn send(&self, message: &[u8]) -> eyre::Result<()> {
        let params_str =
            std::str::from_utf8(message).map_err(|e| eyre!("outgoing message not UTF-8: {e}"))?;
        let id = Uuid::new_v4();
        let json = format!(r#"{{"id":"{id}","method":"daemon_event","params":{params_str}}}"#);
        self.sender
            .send(json)
            .await
            .map_err(|_| eyre!("WS daemon send channel closed"))
    }
}

pub(crate) struct RunningBuild {
    pub(crate) errors: Vec<String>,
    pub(crate) build_result: CachedResult,

    /// Buffer for log messages that were sent before there were any subscribers.
    pub(crate) buffered_log_messages: Vec<LogMessage>,
    pub(crate) log_subscribers: Vec<LogSubscriber>,

    pub(crate) pending_build_results: BTreeSet<DaemonId>,

    /// Coordinator-local timestamp captured when this `RunningBuild` was
    /// constructed (i.e. just after the per-daemon `TriggerBuild` dispatch).
    /// Used by the heartbeat-driven watchdog to detect distributed builds
    /// that have been pending past `BUILD_RESULT_TIMEOUT` so `wait_for_build`
    /// waiters can be released with a clear error instead of hanging on the
    /// client-side RPC deadline. Mirrors `RunningDataflow::spawn_started_at`
    /// (#1465).
    pub(crate) build_started_at: Instant,
}

pub(crate) struct RunningDataflow {
    pub(crate) name: Option<String>,
    pub(crate) uuid: Uuid,
    pub(crate) descriptor: Descriptor,
    /// The IDs of the daemons that the dataflow is running on.
    pub(crate) daemons: BTreeSet<DaemonId>,
    /// IDs of daemons that are waiting until all nodes are started.
    pub(crate) pending_daemons: BTreeSet<DaemonId>,
    pub(crate) exited_before_subscribe: Vec<NodeId>,
    /// Whether the ready barrier has already been broadcast for this
    /// dataflow.
    ///
    /// The broadcast goes to `daemons` at the moment it fires, so a daemon
    /// that is disconnected then never receives it — and nothing replays it
    /// on reconnect, leaving every node it owns parked in `init_from_env()`
    /// forever (dora-rs/dora#2998). Remembering the release lets the
    /// reconnect path re-send it to just that daemon.
    ///
    /// Mirrored into the persisted record (`make_record`) and restored by
    /// [`RunningDataflow::recovered`], because this entry does not survive
    /// orphan reclaim or a coordinator restart. It cannot be left in memory
    /// only and reconstructed later from a fresh `ReadyOnDaemon`: the daemon
    /// never sends one, since `PendingNodes::reported_init_to_coordinator` is
    /// set once and never reset.
    pub(crate) ready_barrier_released: bool,
    pub(crate) nodes: BTreeMap<NodeId, ResolvedNode>,
    /// Maps each node to the daemon it's running on
    pub(crate) node_to_daemon: BTreeMap<NodeId, DaemonId>,
    /// The daemon the store last recorded for each node that a dataflow
    /// rebuilt after a coordinator restart or reclaim
    /// ([`RunningDataflow::recovered`]) has not seen reported yet. Only
    /// nodes running on a reconnected daemon enter `node_to_daemon`, so
    /// without this a re-persist would drop the placement of producers on
    /// daemons still away, and `dora node add` could no longer tell those
    /// from exited ones (#3672). Empty for a dataflow spawned by this
    /// coordinator.
    pub(crate) persisted_placement: BTreeMap<NodeId, String>,
    /// Latest metrics for each node (from daemons)
    pub(crate) node_metrics: BTreeMap<NodeId, NodeMetrics>,
    /// Nodes the daemon has reported as finalized via `DaemonEvent::NodeStopped`.
    /// Authoritative: any subsequent `NodeMetrics` push from the daemon for
    /// a node in this set is dropped on the floor (stale pre-exit snapshot).
    /// Covers BOTH `NodeStatus::Stopped` (clean) and `NodeStatus::Failed`
    /// (crash / final-failure) so a delayed metrics task cannot resurrect
    /// either kind of finalized row back to "Running" indefinitely.
    /// Cleared by the grace-period sweep (for Stopped) or by `AddNode`
    /// (when the same node id is added back to the dataflow).
    pub(crate) node_finalized: BTreeSet<NodeId>,
    /// Nodes that have exited (cleanly or not), for as long as the dataflow
    /// runs. Unlike `node_finalized`, the grace-period sweep does not clear
    /// this: `dora node add` must keep ignoring an exited producer when
    /// placing a node, since it sends nothing more (#3672). Cleared when the
    /// node id is added, replaced or restarted again.
    pub(crate) exited_nodes: BTreeSet<NodeId>,
    /// When each daemon that has left `daemons` (it disconnected, or the
    /// coordinator restarted without it) was last seen. `dora node add`
    /// waits for such a daemon only for a bounded time before treating the
    /// producers it ran as gone (#3672).
    pub(crate) departed_daemons: BTreeMap<DaemonId, Instant>,
    /// When a node entered `NodeStatus::Stopped` (clean teardown only).
    /// Drives the auto-expire sweep: after the grace window the row is
    /// dropped from `node_metrics`/`node_finalized` so `dora node list`
    /// stops showing zombies. `Failed` rows are NOT inserted here — they
    /// stay visible until the dataflow itself is stopped so `dora doctor`
    /// keeps reporting the crash.
    pub(crate) node_stopped_at: BTreeMap<NodeId, Instant>,
    /// Each daemon's cross-daemon Zenoh counters for this dataflow, as last
    /// pushed with its `NodeMetrics`. Keyed by daemon so one daemon's push
    /// does not overwrite another's.
    pub(crate) network_metrics:
        BTreeMap<DaemonId, dora_message::daemon_to_coordinator::NetworkMetrics>,

    pub(crate) spawn_result: CachedResult,
    pub(crate) stop_reply_senders: Vec<oneshot::Sender<eyre::Result<ControlRequestReply>>>,

    /// Buffer for log messages that were sent before there were any subscribers.
    pub(crate) buffered_log_messages: Vec<LogMessage>,
    pub(crate) log_subscribers: Vec<LogSubscriber>,
    pub(crate) topic_subscribers: BTreeMap<Uuid, TopicSubscriber>,

    pub(crate) pending_spawn_results: BTreeSet<DaemonId>,
    /// Coordinator-local timestamp captured when this `RunningDataflow` was
    /// constructed (i.e. just before the per-daemon spawn dispatch). Used by
    /// the heartbeat-driven watchdog to detect spawn flows that have been
    /// pending past `SPAWN_RESULT_TIMEOUT` so waiters can be released with a
    /// clear error instead of hanging on the client-side RPC deadline.
    /// Rescue of [#1593](https://github.com/dora-rs/dora/pull/1593).
    pub(crate) spawn_started_at: Instant,

    /// Timestamp (unix millis) when this dataflow was first persisted.
    pub(crate) created_at: u64,
    /// Monotonically increasing version; bumped on every persist.
    pub(crate) store_generation: u64,

    /// Per-daemon timestamp of last auto-recovery attempt (for backoff).
    pub(crate) last_recovery_attempt: BTreeMap<DaemonId, Instant>,

    /// Whether UV was used for this dataflow (needed for restart).
    pub(crate) uv: bool,
    /// How the dataflow was launched (needed for restart).
    pub(crate) launch: LaunchContext,

    // --- State catch-up replication log ---
    /// Monotonically increasing sequence counter for state mutations.
    pub(crate) state_log_sequence: u64,
    /// In-memory replication log of state mutations for incremental catch-up.
    pub(crate) state_log: Vec<StateCatchUpEntry>,
    /// Last state_log sequence acknowledged by each daemon.
    pub(crate) daemon_ack_sequence: BTreeMap<DaemonId, u64>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum ParamTarget {
    Running { daemon_id: DaemonId },
    // Dataflow exists in persisted store and contains the node, but is not
    // currently running. Mutations remain allowed for pre-provisioning.
    PersistedOnly,
}

pub(crate) fn resolve_param_target(
    running_dataflows: &HashMap<dora_message::DataflowId, RunningDataflow>,
    store: &dyn CoordinatorStore,
    dataflow_id: &dora_message::DataflowId,
    node_id: &NodeId,
) -> eyre::Result<ParamTarget> {
    if let Some(dataflow) = running_dataflows.get(dataflow_id) {
        let daemon_id = dataflow
            .node_to_daemon
            .get(node_id)
            .cloned()
            .ok_or_else(|| eyre::eyre!("node `{node_id}` not found in dataflow `{dataflow_id}`"))?;
        return Ok(ParamTarget::Running { daemon_id });
    }

    let Some(record) = store.get_dataflow(dataflow_id)? else {
        eyre::bail!(
            "dataflow `{dataflow_id}` not found for node `{node_id}`; \
             cannot operate params on unknown dataflow"
        );
    };

    let descriptor = restore_persisted_descriptor(&record)?;
    let node_exists = descriptor.nodes.iter().any(|n| n.id == *node_id);
    if !node_exists {
        eyre::bail!("node `{node_id}` not found in dataflow `{dataflow_id}`");
    }

    Ok(ParamTarget::PersistedOnly)
}

pub(crate) fn now_millis() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

/// Reconstruct a [`dora_message::descriptor::Descriptor`] from a persisted
/// [`DataflowRecord`], reattaching any out-of-band per-node `config:` YAML
/// blocks stored in `user_configs_yaml`.
pub(crate) fn restore_persisted_descriptor(
    record: &DataflowRecord,
) -> eyre::Result<dora_message::descriptor::Descriptor> {
    let mut descriptor: dora_message::descriptor::Descriptor =
        serde_json::from_str(&record.descriptor_json).map_err(|e| {
            eyre::eyre!(
                "failed to parse persisted descriptor for `{}`: {e}",
                record.uuid
            )
        })?;
    for (node_id, yaml) in &record.user_configs_yaml {
        let Ok(parsed_id) = node_id.parse::<NodeId>() else {
            tracing::warn!(
                uuid = %record.uuid,
                node_id = %node_id,
                "ignoring orphaned `dataflow_user_configs` entry with invalid node id"
            );
            continue;
        };
        let Some(node) = descriptor.nodes.iter_mut().find(|n| n.id == parsed_id) else {
            // Older 1.x coordinators do not know about `dataflow_user_configs`
            // and leave its rows untouched when editing or removing nodes in
            // `DATAFLOWS`. Tolerate orphaned side-table rows so a downgrade
            // followed by an upgrade never makes a dataflow unrecoverable.
            tracing::warn!(
                uuid = %record.uuid,
                node_id = %node_id,
                "ignoring orphaned `dataflow_user_configs` entry for node absent from persisted descriptor"
            );
            continue;
        };
        let config =
            dora_message::descriptor::NodeUserConfig::from_yaml_text(yaml).map_err(|e| {
                eyre::eyre!(
                    "failed to parse persisted `config:` for node `{node_id}` in `{}`: {e}",
                    record.uuid
                )
            })?;
        node.config = Some(config);
    }
    Ok(descriptor)
}

/// Maximum bytes for error strings persisted in `DataflowStatus::Failed`.
pub(crate) const MAX_ERROR_BYTES: usize = 4096;

/// Truncate `s` to at most `max_bytes` bytes on a UTF-8 char boundary.
pub(crate) fn truncate_str(s: &str, max_bytes: usize) -> &str {
    if s.len() <= max_bytes {
        return s;
    }
    &s[..s.floor_char_boundary(max_bytes)]
}

/// Maximum number of entries in the replication log before pruning.
const MAX_STATE_LOG_ENTRIES: usize = 10_000;

impl RunningDataflow {
    /// Whether every placed node is on one and the same machine. The start
    /// barrier of such a dataflow is local to its daemon, which never reports
    /// it, so `ready_barrier_released` stays `false` for the life of the
    /// dataflow.
    ///
    /// Compares machine ids, not daemon ids: a daemon that reconnects after a
    /// coordinator restart or an orphan reclaim gets a new id, while
    /// `persisted_placement` keeps the old one for nodes it did not report
    /// (for example ones that already exited). Nodes are placed by machine,
    /// so a dataflow never spans two daemons of one machine, and daemons
    /// without a machine id share the `None` slot the same way. With no
    /// placement known at all (a record from before `node_to_daemon` was
    /// persisted), or a placement that does not parse, it answers `false`.
    pub(crate) fn single_daemon(&self) -> bool {
        let mut machines = BTreeSet::new();
        for daemon in self.node_to_daemon.values() {
            machines.insert(daemon.machine_id().map(str::to_owned));
        }
        for daemon in self.persisted_placement.values() {
            let Some(daemon) = DaemonId::from_display_str(daemon) else {
                return false;
            };
            machines.insert(daemon.machine_id().map(str::to_owned));
        }
        machines.len() == 1
    }

    /// Append a state mutation to the replication log, returning its sequence.
    pub(crate) fn append_state_log(&mut self, operation: StateCatchUpOperation) -> u64 {
        self.state_log_sequence += 1;
        self.state_log.push(StateCatchUpEntry {
            sequence: self.state_log_sequence,
            operation,
        });
        // Hard-cap: drop oldest entries if the log is too large.
        if self.state_log.len() > MAX_STATE_LOG_ENTRIES {
            let drain_count = self.state_log.len() - MAX_STATE_LOG_ENTRIES;
            tracing::warn!(
                "state replication log exceeded {MAX_STATE_LOG_ENTRIES} entries, \
                 dropping {drain_count} oldest (disconnected daemons will need full replay)"
            );
            self.state_log.drain(..drain_count);
        }
        self.state_log_sequence
    }

    /// Record that `daemon` has applied every state log entry so far, then
    /// prune the log.
    pub(crate) fn mark_daemon_caught_up(&mut self, daemon: &DaemonId) {
        self.daemon_ack_sequence
            .insert(daemon.clone(), self.state_log_sequence);
        self.prune_state_log();
    }

    /// Prune log entries that all daemons have acknowledged.
    pub(crate) fn prune_state_log(&mut self) {
        // Gate pruning on the acks of *live* daemons only. A daemon that
        // disconnects is removed from `self.daemons`, but its (now frozen)
        // `daemon_ack_sequence` entry is deliberately retained for a possible
        // reclaim. Counting that stale entry here would pin `min_ack` at the
        // disconnected daemon's last ack forever, so the log could never shrink
        // — it would grow until the `MAX_STATE_LOG_ENTRIES` hard cap, forcing a
        // full param replay for *every* daemon (including healthy ones). If a
        // disconnected daemon reconnects after its missed entries were pruned,
        // `state_log_delta` already falls back to a full replay for it.
        let min_ack = self
            .daemons
            .iter()
            .map(|daemon| self.daemon_ack_sequence.get(daemon).copied().unwrap_or(0))
            .min()
            .unwrap_or(0);
        self.state_log.retain(|entry| entry.sequence > min_ack);
    }

    /// Record that `owner` applied log entry `sequence`, then prune the log.
    ///
    /// Every live daemon that now has nothing left to apply advances its ack
    /// to `sequence`: `owner` if entry `sequence` is all it was missing, any
    /// other daemon if none of the entries after its ack target its nodes
    /// (the rule `state_log_delta_for_daemon` and the reconnect catch-up use).
    /// A daemon still missing an entry, such as one whose forward failed or
    /// whose catch-up is in flight, keeps its ack and gets it on catch-up.
    ///
    /// Without this the acks only moved on a daemon reconnect, so a healthy
    /// cluster kept every `dora param set` in the log up to the hard cap and
    /// replayed the whole history on the next reconnect.
    pub(crate) fn ack_applied_state_log_entry(&mut self, sequence: u64, owner: &DaemonId) {
        let caught_up: Vec<DaemonId> = self
            .daemons
            .iter()
            .filter(|daemon| {
                let ack = self.daemon_ack_sequence.get(*daemon).copied().unwrap_or(0);
                ack < sequence
                    && self
                        .state_log_delta_for_daemon(ack, daemon)
                        .is_some_and(|missed| {
                            missed.is_empty()
                                || (*daemon == owner
                                    && missed.iter().all(|entry| entry.sequence == sequence))
                        })
            })
            .cloned()
            .collect();
        for daemon in caught_up {
            self.daemon_ack_sequence.insert(daemon, sequence);
        }
        self.prune_state_log();
    }

    /// Return the entries a daemon has missed since `last_ack`.
    /// Returns `None` if the log has been pruned past `last_ack` (caller
    /// should fall back to a full param replay).
    pub(crate) fn state_log_delta(&self, last_ack: u64) -> Option<Vec<StateCatchUpEntry>> {
        if self.state_log.is_empty() {
            // An empty log only means "up to date" when nothing newer than
            // `last_ack` ever existed. If `last_ack < state_log_sequence`, the
            // entries the daemon still needs (`last_ack+1..=state_log_sequence`)
            // were pruned away — the daemon must fall back to a full replay,
            // not be told it is current. This happens on relink: a daemon that
            // was never seeded into `daemon_ack_sequence` queries with
            // `last_ack == 0` after peers acked and drained the log
            // (dora-rs/dora#2601). It also covers a disconnected daemon whose
            // stale ack is now excluded from pruning (see `prune_state_log`).
            if last_ack < self.state_log_sequence {
                return None;
            }
            return Some(Vec::new());
        }
        let oldest = self.state_log[0].sequence;
        if last_ack.saturating_add(1) < oldest {
            // There's a gap: entries between last_ack and oldest were pruned.
            return None;
        }
        Some(
            self.state_log
                .iter()
                .filter(|e| e.sequence > last_ack)
                .cloned()
                .collect(),
        )
    }

    /// [`state_log_delta`](Self::state_log_delta), narrowed to the entries
    /// targeting nodes that `daemon_id` runs.
    ///
    /// The log is dataflow-wide, but a daemon can only deliver an entry to a
    /// node it hosts: it stops replaying at the first entry whose node it has
    /// no channel for, so an entry for another daemon's node (or for a node
    /// since removed) would block every later entry for its own nodes on
    /// every reconnect.
    pub(crate) fn state_log_delta_for_daemon(
        &self,
        last_ack: u64,
        daemon_id: &DaemonId,
    ) -> Option<Vec<StateCatchUpEntry>> {
        let mut entries = self.state_log_delta(last_ack)?;
        entries.retain(|entry| {
            let node_id = match &entry.operation {
                StateCatchUpOperation::SetParam { node_id, .. }
                | StateCatchUpOperation::DeleteParam { node_id, .. } => node_id,
            };
            self.node_to_daemon.get(node_id) == Some(daemon_id)
        });
        Some(entries)
    }

    /// Reconstruct the live `RunningDataflow` for a dataflow that survived a
    /// coordinator-connection drop, from its persisted record + a reconnecting
    /// daemon's status report (dora-rs/dora#2029 P1).
    ///
    /// Spawn already succeeded, so `spawn_result` is cached `Ok`; per-node
    /// metrics / log-subscriber / topic-subscriber state starts empty and the
    /// daemon re-reports/-subscribes. `node_to_daemon` is seeded from the
    /// reporting daemon's nodes; in a multi-daemon dataflow each daemon's
    /// reconnect relinks its own share (see the caller's relink branch).
    pub(crate) fn recovered(
        record: &DataflowRecord,
        descriptor: Descriptor,
        nodes: BTreeMap<NodeId, ResolvedNode>,
        daemon_id: DaemonId,
        reported_nodes: &[NodeId],
    ) -> Self {
        let daemons: BTreeSet<DaemonId> = std::iter::once(daemon_id.clone()).collect();
        let node_to_daemon = reported_nodes
            .iter()
            .map(|n| (n.clone(), daemon_id.clone()))
            .collect();
        RunningDataflow {
            uuid: record.uuid,
            name: record.name.clone(),
            descriptor,
            daemons: daemons.clone(),
            pending_daemons: BTreeSet::new(),
            // Restored, not reset: the live entry is destroyed by orphan
            // reclaim and by coordinator restart, and the daemon cannot prompt
            // a fresh broadcast because its `reported_init_to_coordinator` is
            // never reset. Dropping the verdict here is what left a
            // reconnecting daemon hanging forever (dora-rs/dora#2998).
            exited_before_subscribe: record
                .barrier_exited_before_subscribe
                .iter()
                .map(|n| NodeId::from(n.clone()))
                .collect(),
            ready_barrier_released: record.ready_barrier_released,
            persisted_placement: record
                .node_to_daemon
                .iter()
                .map(|(node, daemon)| (NodeId::from(node.clone()), daemon.clone()))
                .filter(|(node, _)| !reported_nodes.contains(node))
                .collect(),
            nodes,
            node_to_daemon,
            node_metrics: BTreeMap::new(),
            node_finalized: BTreeSet::new(),
            exited_nodes: BTreeSet::new(),
            // The daemons the store places unreported nodes on were last
            // seen before this restart or reclaim; start their bounded wait
            // now.
            departed_daemons: record
                .node_to_daemon
                .iter()
                .filter(|(node, _)| !reported_nodes.contains(&NodeId::from((*node).clone())))
                .filter_map(|(_, daemon)| DaemonId::from_display_str(daemon))
                .map(|daemon| (daemon, Instant::now()))
                .collect(),
            node_stopped_at: BTreeMap::new(),
            network_metrics: BTreeMap::new(),
            spawn_result: CachedResult::Cached {
                result: Box::new(Ok(ControlRequestReply::DataflowSpawned {
                    uuid: record.uuid,
                })),
            },
            stop_reply_senders: Vec::new(),
            buffered_log_messages: Vec::new(),
            log_subscribers: Vec::new(),
            topic_subscribers: BTreeMap::new(),
            pending_spawn_results: BTreeSet::new(),
            spawn_started_at: Instant::now(),
            created_at: record.created_at,
            store_generation: record.generation,
            last_recovery_attempt: BTreeMap::new(),
            uv: record.uv,
            launch: LaunchContext::unknown(),
            state_log_sequence: 0,
            state_log: Vec::new(),
            daemon_ack_sequence: daemons.iter().map(|d| (d.clone(), 0)).collect(),
        }
    }

    /// Re-persist this dataflow after a runtime topology change
    /// (`dora node add/remove/replace`), keeping the stored status.
    ///
    /// A coordinator restarted on a persistent store rebuilds the dataflow's
    /// nodes from the stored descriptor, so a change that never reaches the
    /// store is lost (an added node) or undone (a removed one) by a restart.
    pub(crate) fn persist_topology_change(&mut self, store: &dyn CoordinatorStore) {
        let status = match store.get_dataflow(&self.uuid) {
            Ok(Some(record)) => record.status,
            // Nothing stored to keep in step.
            Ok(None) => return,
            Err(e) => {
                tracing::warn!(dataflow = %self.uuid, "failed to read dataflow record: {e}");
                return;
            }
        };
        if let Err(e) = self
            .make_record(status)
            .and_then(|r| store.put_dataflow(&r))
        {
            tracing::warn!(dataflow = %self.uuid, "failed to persist node topology change: {e}");
        }
    }

    /// Create a persistable [`DataflowRecord`] snapshot of this dataflow.
    /// Increments `store_generation` on each call.
    pub(crate) fn make_record(&mut self, status: DataflowStatus) -> eyre::Result<DataflowRecord> {
        self.store_generation += 1;
        let user_configs_yaml = self
            .descriptor
            .user_configs_yaml()
            .map_err(|e| eyre::eyre!("failed to serialize node user configs: {e}"))?
            .into_iter()
            .map(|(id, yaml)| (id.to_string(), yaml))
            .collect();
        let mut stripped_descriptor = self.descriptor.clone();
        for node in &mut stripped_descriptor.nodes {
            node.config = None;
        }
        let descriptor_json = serde_json::to_string(&stripped_descriptor)
            .map_err(|e| eyre::eyre!("failed to serialize descriptor: {e}"))?;
        let status = match status {
            DataflowStatus::Failed { error, terminal } => DataflowStatus::Failed {
                error: truncate_str(&error, MAX_ERROR_BYTES).to_owned(),
                terminal,
            },
            other => other,
        };
        Ok(DataflowRecord {
            uuid: self.uuid,
            name: self.name.clone(),
            descriptor_json,
            user_configs_yaml,
            status,
            daemon_ids: self.daemons.iter().cloned().collect(),
            node_to_daemon: self
                .persisted_placement
                .iter()
                .filter(|(node, _)| {
                    self.nodes.contains_key(*node) && !self.node_to_daemon.contains_key(*node)
                })
                .map(|(node, daemon)| (node.to_string(), daemon.clone()))
                .chain(
                    self.node_to_daemon
                        .iter()
                        .map(|(k, v)| (k.to_string(), v.to_string())),
                )
                .collect(),
            uv: self.uv,
            ready_barrier_released: self.ready_barrier_released,
            barrier_exited_before_subscribe: self
                .exited_before_subscribe
                .iter()
                .map(|n| n.to_string())
                .collect(),
            generation: self.store_generation,
            created_at: self.created_at,
            updated_at: now_millis(),
        })
    }
}

pub(crate) enum CachedResult {
    Pending {
        result_senders: Vec<oneshot::Sender<eyre::Result<ControlRequestReply>>>,
    },
    // Boxed because `ControlRequestReply` is large: without the box the
    // `Cached` variant dwarfs `Pending`, which trips clippy's
    // `large_enum_variant` on some targets (e.g. Windows) but not others (#2979).
    Cached {
        result: Box<eyre::Result<ControlRequestReply>>,
    },
}

impl Default for CachedResult {
    fn default() -> Self {
        Self::Pending {
            result_senders: Vec::new(),
        }
    }
}

impl CachedResult {
    pub(crate) fn register(
        &mut self,
        reply_sender: oneshot::Sender<eyre::Result<ControlRequestReply>>,
    ) {
        match self {
            CachedResult::Pending { result_senders } => result_senders.push(reply_sender),
            CachedResult::Cached { result } => {
                Self::send_result_to(result, reply_sender);
            }
        }
    }

    pub(crate) fn set_result(&mut self, result: eyre::Result<ControlRequestReply>) {
        match self {
            CachedResult::Pending { result_senders } => {
                for sender in result_senders.drain(..) {
                    Self::send_result_to(&result, sender);
                }
                *self = CachedResult::Cached {
                    result: Box::new(result),
                };
            }
            CachedResult::Cached { .. } => {}
        }
    }

    /// Returns `true` if no result has been recorded yet. Used by the
    /// heartbeat-driven spawn-timeout watchdog to decide whether to fire a
    /// rollback-with-error path on a stuck pending spawn.
    pub(crate) fn is_pending(&self) -> bool {
        matches!(self, CachedResult::Pending { .. })
    }

    /// Returns `true` if a terminally-failed result has already been cached.
    /// Used by other handlers (auto-recovery, late `DataflowSpawnResult`
    /// arms) to skip operations that would resurrect or muddle a dataflow
    /// the spawn-timeout watchdog (or any other terminal-failure path)
    /// has already marked as failed.
    pub(crate) fn is_terminal_error(&self) -> bool {
        matches!(self, CachedResult::Cached { result } if result.is_err())
    }

    /// Returns `true` if a successful result has been cached, i.e. the dataflow
    /// finished spawning successfully. Used by the daemon-disconnect cleanup to
    /// gate ready-barrier release and orphaned-dataflow teardown to dataflows
    /// that are past spawn — spawn-pending ones remain the spawn-timeout
    /// watchdog's domain. See #2028.
    pub(crate) fn is_cached_ok(&self) -> bool {
        matches!(self, CachedResult::Cached { result } if result.is_ok())
    }

    fn send_result_to(
        result: &eyre::Result<ControlRequestReply>,
        sender: oneshot::Sender<eyre::Result<ControlRequestReply>>,
    ) {
        let result = match result {
            Ok(r) => Ok(r.clone()),
            Err(err) => Err(eyre!("{err:?}")),
        };
        let _ = sender.send(result);
    }
}

pub(crate) struct ArchivedDataflow {
    pub(crate) name: Option<String>,
    pub(crate) nodes: BTreeMap<NodeId, ResolvedNode>,
    /// The daemon each node ran on, so `dora logs` on a finished dataflow
    /// reaches the daemon that holds the log file even when the node's
    /// placement came from `deploy.labels` or `dora node add` rather than
    /// `deploy.machine`.
    pub(crate) node_to_daemon: BTreeMap<NodeId, DaemonId>,
    /// Why the dataflow failed to start, if it did, as the spawn waiters were
    /// told. A `WaitForSpawn` that arrives after the failed dataflow was
    /// archived answers with this.
    pub(crate) spawn_error: Option<String>,
}

impl From<&RunningDataflow> for ArchivedDataflow {
    fn from(dataflow: &RunningDataflow) -> ArchivedDataflow {
        let spawn_error = match &dataflow.spawn_result {
            CachedResult::Cached { result } => {
                result.as_ref().as_ref().err().map(|e| format!("{e:?}"))
            }
            CachedResult::Pending { .. } => None,
        };
        ArchivedDataflow {
            name: dataflow.name.clone(),
            nodes: dataflow.nodes.clone(),
            node_to_daemon: dataflow.node_to_daemon.clone(),
            spawn_error,
        }
    }
}

#[cfg(test)]
mod hub_capability_tests {
    use super::*;

    fn conn(supports_hub: bool) -> DaemonConnection {
        let (tx, _rx) = mpsc::channel(1);
        let mut c =
            DaemonConnection::new(tx, Arc::new(Mutex::new(HashMap::new())), BTreeMap::new());
        c.supports_hub_sources = supports_hub;
        c
    }

    #[test]
    fn supports_hub_sources_reflects_registration_and_unknown_is_false() {
        let mut conns = DaemonConnections::default();
        let hub_aware = DaemonId::new(Some("new".into()));
        let legacy = DaemonId::new(Some("old".into()));
        conns.add(hub_aware.clone(), conn(true));
        conns.add(legacy.clone(), conn(false));

        assert!(conns.supports_hub_sources(&hub_aware));
        assert!(!conns.supports_hub_sources(&legacy));
        // unknown daemon → false (fail-closed: refuse to route a hub node)
        assert!(!conns.supports_hub_sources(&DaemonId::new(Some("ghost".into()))));
    }

    #[test]
    fn supports_node_config_reflects_registration_and_unknown_is_false() {
        let mut conns = DaemonConnections::default();
        let aware = DaemonId::new(Some("new".into()));
        let legacy = DaemonId::new(Some("old".into()));
        let mut c_aware = conn(false);
        c_aware.supports_node_config = true;
        conns.add(aware.clone(), c_aware);
        conns.add(legacy.clone(), conn(false));

        assert!(conns.supports_node_config(&aware));
        assert!(!conns.supports_node_config(&legacy));
        assert!(!conns.supports_node_config(&DaemonId::new(Some("ghost".into()))));
    }
}

#[cfg(test)]
mod send_and_receive_tests {
    use super::*;

    #[tokio::test]
    async fn send_failure_does_not_leak_pending_reply() {
        // A closed receiver makes every `sender.send` fail. The request id is
        // inserted into `pending_replies` before the send, so the error path
        // must remove it again — otherwise it lingers until the connection is
        // dropped, consuming a `MAX_PENDING_REPLIES` slot for nothing.
        let (tx, rx) = mpsc::channel(1);
        drop(rx);
        let pending: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>> =
            Arc::new(Mutex::new(HashMap::new()));
        let conn = DaemonConnection::new(tx, pending.clone(), BTreeMap::new());

        let result = conn.send_and_receive(b"{}").await;

        assert!(result.is_err(), "send_and_receive should fail on closed WS");
        assert!(
            pending.lock().await.is_empty(),
            "pending reply leaked after send failure"
        );
    }

    #[tokio::test]
    async fn ws_error_envelope_surfaces_as_err() {
        // The daemon-side WS error path delivers a `{"ws_error": ...}` string to
        // the pending reply (see `handle_daemon_response` in `ws_daemon.rs`).
        // `send_and_receive` must turn that into an `Err` carrying the daemon's
        // text — not return an envelope its callers cannot deserialize, which
        // would surface as an opaque "failed to deserialize ... reply".
        let (tx, mut rx) = mpsc::channel::<String>(1);
        let pending: Arc<Mutex<HashMap<Uuid, oneshot::Sender<String>>>> =
            Arc::new(Mutex::new(HashMap::new()));
        let conn = DaemonConnection::new(tx, pending.clone(), BTreeMap::new());

        let pending_bg = pending.clone();
        tokio::spawn(async move {
            let outgoing = rx.recv().await.expect("request should be sent");
            let value: serde_json::Value =
                serde_json::from_str(&outgoing).expect("outgoing request is JSON");
            let id: Uuid = value["id"]
                .as_str()
                .expect("request carries an id")
                .parse()
                .expect("id is a UUID");
            let sender = pending_bg
                .lock()
                .await
                .remove(&id)
                .expect("pending reply is registered before the send");
            let _ = sender.send(r#"{"ws_error":"daemon blew up"}"#.to_string());
        });

        let err = conn
            .send_and_receive(b"{}")
            .await
            .expect_err("ws_error envelope must be surfaced as an error");
        assert!(
            err.to_string().contains("daemon blew up"),
            "error should carry the daemon's message, got: {err}"
        );
    }
}

#[cfg(test)]
mod zenoh_endpoint_registry_tests {
    use super::*;

    fn connection() -> DaemonConnection {
        let (tx, _rx) = mpsc::channel(1);
        DaemonConnection::new(tx, Arc::new(Mutex::new(HashMap::new())), BTreeMap::new())
    }

    fn daemon(machine: &str) -> DaemonId {
        DaemonId::new(Some(machine.to_string()))
    }

    /// The joining daemon is handed every *other* daemon's endpoint. This is
    /// the whole mechanism: without it a multi-machine deployment has to name
    /// each daemon's address on every other daemon's command line.
    #[test]
    fn a_joining_daemon_is_given_the_endpoints_of_the_daemons_before_it() {
        let mut connections = DaemonConnections::default();
        let (a, b) = (daemon("A"), daemon("B"));
        connections.add(a.clone(), connection());
        connections.add(b.clone(), connection());
        connections.set_zenoh_endpoint(&a, Some("tcp/10.0.2.100:5456".into()));
        connections.set_zenoh_endpoint(&b, Some("tcp/10.0.2.101:5456".into()));

        let mut given = connections.zenoh_endpoints_for(&daemon("C"), None);
        given.sort();
        assert_eq!(given, ["tcp/10.0.2.100:5456", "tcp/10.0.2.101:5456"]);
    }

    /// A daemon must never be told to dial itself. On re-registration its old
    /// connection is still in the map when the reply is built, and that
    /// endpoint is either its own or a dead one from the previous process.
    #[test]
    fn a_re_registering_daemon_is_not_told_to_dial_itself() {
        let mut connections = DaemonConnections::default();
        let a = daemon("A");
        connections.add(a.clone(), connection());
        connections.set_zenoh_endpoint(&a, Some("tcp/10.0.2.100:5456".into()));

        assert!(connections.zenoh_endpoints_for(&a, None).is_empty());
    }

    /// The ordering the whole mechanism rests on: a daemon's endpoint is set on
    /// its connection *before* that connection is added, so it is already
    /// visible to the next daemon's register reply. The coordinator's event
    /// loop handles registrations one at a time, so two daemons starting
    /// simultaneously are ordered by it and the later one always sees the
    /// earlier — there is no window in which both see nothing.
    #[test]
    fn an_endpoint_registered_with_the_connection_is_visible_to_the_next_daemon() {
        let mut connections = DaemonConnections::default();

        // What the register handler does for daemon A.
        let mut conn_a = connection();
        conn_a.zenoh_listen_endpoint = Some("tcp/10.0.2.100:5456".into());
        connections.add(daemon("A"), conn_a);

        // B registers immediately afterwards, before A has confirmed anything.
        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("B"), None),
            ["tcp/10.0.2.100:5456"],
        );
    }

    /// A daemon whose listener failed to bind withdraws its endpoint, so it
    /// stops being handed to daemons that register later. Without this the
    /// coordinator would keep advertising a port with nothing behind it.
    #[test]
    fn a_withdrawn_endpoint_is_no_longer_handed_out() {
        let mut connections = DaemonConnections::default();
        let a = daemon("A");
        let mut conn_a = connection();
        conn_a.zenoh_listen_endpoint = Some("tcp/10.0.2.100:5456".into());
        connections.add(a.clone(), conn_a);

        connections.set_zenoh_endpoint(&a, None);

        assert!(
            connections
                .zenoh_endpoints_for(&daemon("B"), None)
                .is_empty()
        );
    }

    /// A daemon that has not reported an endpoint contributes none: it has
    /// not opened its session yet, or its reservation failed.
    #[test]
    fn a_daemon_without_a_reported_endpoint_contributes_nothing() {
        let mut connections = DaemonConnections::default();
        let (a, b) = (daemon("A"), daemon("B"));
        connections.add(a.clone(), connection());
        connections.add(b.clone(), connection());
        connections.set_zenoh_endpoint(&b, Some("tcp/10.0.2.101:5456".into()));

        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("C"), None),
            ["tcp/10.0.2.101:5456"]
        );
    }

    /// A dropped daemon stops being advertised, because the endpoint lives on
    /// the connection rather than in a side map that would have to be pruned
    /// separately.
    #[test]
    fn removing_a_daemon_withdraws_its_endpoint() {
        let mut connections = DaemonConnections::default();
        let a = daemon("A");
        connections.add(a.clone(), connection());
        connections.set_zenoh_endpoint(&a, Some("tcp/10.0.2.100:5456".into()));
        connections.remove(&a);

        assert!(
            connections
                .zenoh_endpoints_for(&daemon("C"), None)
                .is_empty()
        );
    }

    /// Setting an endpoint for a daemon that is not connected is a no-op
    /// rather than an insertion: a late report from a connection the
    /// coordinator has already dropped must not resurrect it.
    #[test]
    fn reporting_an_endpoint_for_an_unknown_daemon_is_ignored() {
        let mut connections = DaemonConnections::default();
        connections.set_zenoh_endpoint(&daemon("ghost"), Some("tcp/10.0.2.100:5456".into()));
        assert!(
            connections
                .zenoh_endpoints_for(&daemon("C"), None)
                .is_empty()
        );
    }

    fn local(port: u16) -> Option<SocketAddr> {
        Some(SocketAddr::from(([127, 0, 0, 1], port)))
    }

    /// What a dual-stack (`::`) coordinator socket reports for a peer that
    /// connected to `127.0.0.1`.
    fn mapped_local(port: u16) -> Option<SocketAddr> {
        Some(SocketAddr::from((
            std::net::Ipv4Addr::LOCALHOST.to_ipv6_mapped(),
            port,
        )))
    }

    fn remote(port: u16) -> Option<SocketAddr> {
        Some(SocketAddr::from(([10, 0, 2, 7], port)))
    }

    /// Two daemons that both reached the coordinator over loopback run on the
    /// coordinator's host, so one's loopback listener is dialable by the
    /// other. Without this, two same-host daemons only ever meet through
    /// multicast scouting, and a dataflow spanning them hangs wherever that
    /// is unavailable (dev containers, some CI runners).
    #[test]
    fn a_loopback_endpoint_is_handed_to_a_daemon_on_the_same_host() {
        let mut connections = DaemonConnections::default();
        let mut conn_a = connection();
        conn_a.peer_addr = local(40001);
        conn_a.zenoh_listen_endpoint = Some("tcp/127.0.0.1:5456".into());
        connections.add(daemon("A"), conn_a);

        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("B"), local(40002)),
            ["tcp/127.0.0.1:5456"]
        );
        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("B"), mapped_local(40002)),
            ["tcp/127.0.0.1:5456"]
        );
    }

    /// A daemon on another machine must not be pointed at `127.0.0.1`: it
    /// would dial its own loopback and reach nothing, or something unrelated.
    /// Routable endpoints are unaffected.
    #[test]
    fn a_loopback_endpoint_is_withheld_from_a_daemon_on_another_host() {
        let mut connections = DaemonConnections::default();
        let mut conn_a = connection();
        conn_a.peer_addr = local(40001);
        conn_a.zenoh_listen_endpoint = Some("tcp/127.0.0.1:5456".into());
        connections.add(daemon("A"), conn_a);
        let mut conn_b = connection();
        conn_b.peer_addr = remote(40002);
        conn_b.zenoh_listen_endpoint = Some("tcp/10.0.2.7:5456".into());
        connections.add(daemon("B"), conn_b);

        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("C"), remote(40003)),
            ["tcp/10.0.2.7:5456"]
        );
        // Unknown origin is treated as remote: never hand out loopback on a guess.
        assert_eq!(
            connections.zenoh_endpoints_for(&daemon("C"), None),
            ["tcp/10.0.2.7:5456"]
        );
    }

    /// The owner's side of the same-host test: a loopback endpoint reported by
    /// a daemon that reached the coordinator from another address is not
    /// dialable from the coordinator's host either.
    #[test]
    fn a_loopback_endpoint_of_a_remote_daemon_is_withheld_from_everyone() {
        let mut connections = DaemonConnections::default();
        let mut conn_a = connection();
        conn_a.peer_addr = remote(40001);
        conn_a.zenoh_listen_endpoint = Some("tcp/127.0.0.1:5456".into());
        connections.add(daemon("A"), conn_a);

        assert!(
            connections
                .zenoh_endpoints_for(&daemon("B"), local(40002))
                .is_empty()
        );
    }

    /// A single daemon's endpoint for a client follows the same locality rule:
    /// a routable endpoint for any client, a loopback one only for a client
    /// on the coordinator's host when the daemon is local too.
    #[test]
    fn a_daemons_endpoint_for_a_client_follows_the_locality_rule() {
        let mut connections = DaemonConnections::default();
        let (a, b) = (daemon("A"), daemon("B"));
        let mut local_daemon = connection();
        local_daemon.peer_addr = local(40001);
        local_daemon.zenoh_listen_endpoint = Some("tcp/127.0.0.1:5456".into());
        connections.add(a.clone(), local_daemon);
        let mut remote_daemon = connection();
        remote_daemon.peer_addr = remote(40002);
        remote_daemon.zenoh_listen_endpoint = Some("tcp/10.0.2.7:5456".into());
        connections.add(b.clone(), remote_daemon);

        for client_is_local in [true, false] {
            assert_eq!(
                connections.zenoh_endpoint_for(&b, client_is_local),
                Some("tcp/10.0.2.7:5456".into()),
                "routable endpoint, client_is_local={client_is_local}"
            );
        }
        assert_eq!(
            connections.zenoh_endpoint_for(&a, true),
            Some("tcp/127.0.0.1:5456".into())
        );
        assert_eq!(connections.zenoh_endpoint_for(&a, false), None);
    }

    /// No endpoint to give: the daemon isn't connected, or hasn't reported one
    /// (an older daemon, or one whose listener isn't verified yet).
    #[test]
    fn a_daemon_without_an_endpoint_has_none_for_a_client() {
        let mut connections = DaemonConnections::default();
        let a = daemon("A");
        connections.add(a.clone(), connection());

        assert_eq!(connections.zenoh_endpoint_for(&a, true), None);
        assert_eq!(connections.zenoh_endpoint_for(&daemon("ghost"), true), None);
    }

    #[test]
    fn restore_persisted_descriptor_skips_orphaned_user_config_rows() {
        let descriptor: dora_message::descriptor::Descriptor =
            serde_json::from_str(r#"{"nodes":[{"id":"active","path":"./active"}]}"#).unwrap();
        let record = DataflowRecord {
            uuid: Uuid::new_v4(),
            name: Some("downgrade-upgrade".into()),
            descriptor_json: serde_json::to_string(&descriptor).unwrap(),
            user_configs_yaml: BTreeMap::from([
                ("active".into(), "rate_hz: 50\n".into()),
                // Orphan left behind after an older coordinator removed `removed_node`.
                ("removed_node".into(), "stale: true\n".into()),
                ("invalid/node/id".into(), "bad: true\n".into()),
            ]),
            status: dora_coordinator_store::DataflowStatus::Running,
            daemon_ids: Vec::new(),
            node_to_daemon: BTreeMap::new(),
            uv: false,
            ready_barrier_released: false,
            barrier_exited_before_subscribe: Vec::new(),
            generation: 1,
            created_at: 100,
            updated_at: 200,
        };

        let restored = restore_persisted_descriptor(&record)
            .expect("orphaned user_configs_yaml rows must not fail recovery");
        assert_eq!(restored.nodes.len(), 1);
        let cfg = restored.nodes[0]
            .config
            .as_ref()
            .expect("active node config must still be restored");
        assert_eq!(cfg.to_yaml_text().unwrap(), "rate_hz: 50\n");
    }
}
