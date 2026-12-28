//! Control plane: zenoh publication of pool events and the pending-ack registries.

use super::*;

/// The zenoh key for pool messages addressed to `target_machine`.
///
/// `None` is the dataflow-wide broadcast key every participating daemon
/// subscribes to. `Some` is a per-machine key below it that only that
/// daemon subscribes to, so zenoh routes the bytes to that daemon alone
/// rather than to every daemon in the dataflow (#3689).
pub(crate) fn pool_message_topic(dataflow_id: &Uuid, target_machine: Option<&str>) -> String {
    let base = dataflow_extension_topic(dataflow_id, NAMESPACE);
    match target_machine {
        None => base,
        Some(machine_id) => format!("{base}/machine/{}", machine_key_chunk(machine_id)),
    }
}

/// Encode a machine id as one non-empty zenoh key chunk. Machine ids are
/// free-form, so `/` and zenoh's wildcard/verbatim characters (`*`, `$`,
/// `#`, `?`) must not reach the key; everything outside `[A-Za-z0-9.-]`
/// (including `_`, the escape itself) becomes `_xx`. Injective, so two
/// machines never share a key; the empty id maps to a bare `_`.
fn machine_key_chunk(machine_id: &str) -> String {
    use std::fmt::Write;

    if machine_id.is_empty() {
        return "_".to_string();
    }
    let mut chunk = String::with_capacity(machine_id.len());
    for byte in machine_id.bytes() {
        if byte.is_ascii_alphanumeric() || byte == b'.' || byte == b'-' {
            chunk.push(byte as char);
        } else {
            let _ = write!(chunk, "_{byte:02x}");
        }
    }
    chunk
}

/// Publish one [`PeerMessage`] to the dataflow's extension topic, wrapped in
/// dora's opaque [`InterDaemonEvent::ExtensionMessage`] envelope.
///
/// `target_machine` addresses a single daemon (`None` = every daemon in the
/// dataflow); dora drops the message on every daemon it does not name.
///
/// A targeted bulk [`PeerMessage::Write`] goes on the target's own key
/// (see [`pool_message_topic`]), so its payload — up to 1 GiB — crosses
/// the network to the mirror only, not to every daemon in the dataflow
/// (#3689). KB-scale control messages stay on the broadcast key, which
/// keeps register, ack and free working with daemons that subscribe to
/// the broadcast key alone.
///
/// serialize + declare + put all run off the event loop (Block congestion
/// control can block declare_publisher on a degraded link). Logs the
/// declare and put timing — encoding the 61.44MB write payload takes
/// hundreds of ms (3s+ in debug builds), so the timing is worth knowing on
/// every publish path.
pub(crate) async fn publish_pool_message(
    session: &zenoh::Session,
    clock: &Arc<HLC>,
    dataflow_id: &Uuid,
    target_machine: Option<&str>,
    message: &PeerMessage,
    shm_provider: Option<&ShmProvider<PosixShmProviderBackend>>,
) -> eyre::Result<()> {
    let is_bulk = matches!(message, PeerMessage::Write { .. });
    let event = InterDaemonEvent::ExtensionMessage {
        dataflow_id: *dataflow_id,
        namespace: NAMESPACE.to_string(),
        target_machine: target_machine.map(str::to_string),
        payload: postcard::to_allocvec(message)
            .map_err(|e| eyre!("memory pool: encoding peer message failed: {e}"))?,
    };
    let serialized = Timestamped {
        inner: event,
        timestamp: clock.new_timestamp(),
    }
    .serialize()?;
    let payload_len = serialized.len();
    let topic = pool_message_topic(dataflow_id, target_machine.filter(|_| is_bulk));
    // Zenoh errors are boxed trait objects — eyre's `From` conversion
    // needs a Sized error, so convert explicitly instead of `?`.
    let declared = std::time::Instant::now();
    let publisher = session
        .declare_publisher(topic.clone())
        .congestion_control(CongestionControl::Block)
        // Remote-only: with the default Locality::Any the publisher's own
        // subscriber receives its own put, and on the `PeerMessage::RegisterAck` path
        // that local echo would be a self-ack that races (and beats) the
        // remote ack (see the `PeerMessage::Register` handler).
        .allowed_destination(Locality::Remote)
        .await
        .map_err(|e| eyre!("memory pool: declare_publisher({topic}) failed: {e}"))?;
    tracing::info!(
        "memory pool: declared {topic} in {:?}, starting put ({payload_len} bytes)",
        declared.elapsed()
    );
    let started = std::time::Instant::now();
    // Control messages (Register/RegisterAck/Free) go over zenoh SHM when a
    // provider exists: same-host daemons map the payload zero-copy,
    // cross-host receivers get an implicit copy from the zenoh transport.
    // A Write carries the cross-machine tensor data and only ever happens
    // cross-host, where an SHM segment would be an extra copy with no
    // benefit — keep it on the plain path.
    let put_result = if is_bulk {
        publisher.put(serialized).await
    } else if let Some(provider) = shm_provider {
        // Synchronous wait: control payloads are KB-scale, so the shm
        // segment allocation is microseconds — no need for the async
        // allocation policy machinery.
        match provider.alloc(payload_len).wait() {
            // `alloc` guarantees a buffer of at least `payload_len` bytes
            // (alignment may round up), so the copy cannot overflow.
            Ok(mut buf) => {
                let buf_slice: &mut [u8] = buf.as_mut();
                buf_slice[..payload_len].copy_from_slice(&serialized);
                let payload: ZBytes = buf.into();
                publisher.put(payload).await
            }
            Err(e) => {
                tracing::warn!(
                    "memory pool: SHM alloc failed ({e}), falling back to regular payload"
                );
                publisher.put(serialized).await
            }
        }
    } else {
        publisher.put(serialized).await
    };
    put_result.map_err(|e| eyre!("memory pool: publish to {topic} failed: {e}"))?;
    tracing::info!(
        "memory pool: put to {topic} completed in {:?}",
        started.elapsed()
    );
    Ok(())
}

/// Tell the pool's other machine that the freeing daemon released a
/// cross-machine pool: a targeted `FreePool` so the peer drops its
/// tracking entry (and, on the mirror side, its segment). The publish is
/// Remote-only — the initiator never receives its own echo — so the
/// caller must already have released its own side with
/// [`release_cross_pool_entry`], whose entry names the peer.
pub(crate) async fn publish_cross_pool_free(
    session: &zenoh::Session,
    clock: &Arc<HLC>,
    dataflow_id: &Uuid,
    peer_machine_id: &str,
    shared_memory_id: &str,
    shm_provider: Option<&ShmProvider<PosixShmProviderBackend>>,
) {
    tracing::info!("memory pool: forwarding free of {shared_memory_id} to peer {peer_machine_id}");
    if let Err(e) = publish_pool_message(
        session,
        clock,
        dataflow_id,
        Some(peer_machine_id),
        &PeerMessage::Free {
            shared_memory_id: shared_memory_id.to_string(),
        },
        shm_provider,
    )
    .await
    {
        tracing::warn!("memory pool: failed to publish the free of {shared_memory_id}: {e}");
    }
}

/// Pending synchronous register confirmations:
/// (dataflow id, pool id) -> ack channel. Keyed by dataflow too: every
/// node process restarts its pool counter from zero, so a bare pool id
/// repeats across concurrently running dataflows and an ack could
/// satisfy the wrong registration.
pub(crate) type RegisterAckSenders = std::sync::Mutex<
    std::collections::HashMap<(Uuid, String), tokio::sync::oneshot::Sender<RegisterAckReply>>,
>;

/// The fields of a [`PeerMessage::RegisterAck`] the waiting register task
/// needs.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RegisterAckReply {
    pub(crate) ok: bool,
    pub(crate) direct: bool,
    pub(crate) data_port: Option<u16>,
    pub(crate) data_addr: Option<std::net::SocketAddr>,
    pub(crate) data_auth: bool,
}

impl RegisterAckReply {
    /// The mirror's direct-TCP data listener this origin should write to.
    ///
    /// The explicitly advertised address wins: the coordinator-derived one
    /// (`peer_ip`, the mirror daemon's WS source address) is the wrong dial
    /// target under NAT, on a multi-homed host, or with a same-host
    /// coordinator. `Ok(None)` when the mirror has no listener. `Err` when
    /// it has one but the two daemons disagree on the auth token
    /// (`origin_has_token` against [`Self::data_auth`]): the origin must
    /// stay on the zenoh relay rather than lose writes to it (#4211).
    pub(crate) fn direct_endpoint(
        &self,
        peer_ip: std::net::IpAddr,
        origin_has_token: bool,
    ) -> Result<Option<std::net::SocketAddr>, String> {
        let Some(endpoint) = self.data_addr.or_else(|| {
            self.data_port
                .map(|data_port| std::net::SocketAddr::new(peer_ip, data_port))
        }) else {
            return Ok(None);
        };
        match direct_auth_mismatch(origin_has_token, self.data_auth) {
            None => Ok(Some(endpoint)),
            Some(mismatch) => Err(format!(
                "not using the direct-TCP data listener {endpoint}: {mismatch}"
            )),
        }
    }
}
pub(crate) static CROSS_REGISTER_PENDING: std::sync::LazyLock<RegisterAckSenders> =
    std::sync::LazyLock::new(RegisterAckSenders::default);

/// Pending cross-machine write replies:
/// (dataflow id, pool id, write seq) -> the node's reply channel. The
/// write reply is withheld until the mirror daemon confirms the segment
/// write (`MemoryPoolWriteAck`), so the output notification that follows
/// the write can never overtake the tensor data.
pub(crate) type CrossWriteReplySenders = std::sync::Mutex<
    std::collections::HashMap<(Uuid, String, u64), tokio::sync::oneshot::Sender<DaemonReply>>,
>;
pub(crate) static CROSS_WRITE_PENDING: std::sync::LazyLock<CrossWriteReplySenders> =
    std::sync::LazyLock::new(CrossWriteReplySenders::default);

/// Per-pool write sequence counters: (dataflow id, pool id) -> next seq.
/// Assigned at the origin, echoed by the mirror's commit ack, so the
/// ack can never resolve a reply for a different write.
pub(crate) static CROSS_WRITE_SEQ: std::sync::LazyLock<
    std::sync::Mutex<std::collections::HashMap<(Uuid, String), u64>>,
> = std::sync::LazyLock::new(std::sync::Mutex::default);

/// Pools whose direct-TCP write path is currently degraded to the zenoh
/// relay. The fallback is the steady state on a broken link, so without
/// this tracking every frame would warn — flooding the log. Keyed like
/// [`CROSS_WRITE_PENDING`]: `(dataflow id, pool id)`. Drained per
/// dataflow in `finish_dataflow`.
pub(crate) static CROSS_DIRECT_DEGRADED: std::sync::LazyLock<
    std::sync::Mutex<std::collections::HashSet<(Uuid, String)>>,
> = std::sync::LazyLock::new(std::sync::Mutex::default);

/// Mark a pool's direct-TCP path as degraded. Returns `true` only on the
/// **first** degradation — the caller warns exactly then; repeated
/// failures while already degraded stay silent.
pub(crate) fn note_direct_degraded(dataflow_id: Uuid, shared_memory_id: &str) -> bool {
    CROSS_DIRECT_DEGRADED
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .insert((dataflow_id, shared_memory_id.to_string()))
}

/// Mark a pool's direct-TCP path as recovered. Returns `true` only if the
/// pool was actually degraded — the caller logs the recovery exactly
/// once, on the first successful direct write after a fallback.
pub(crate) fn note_direct_recovered(dataflow_id: Uuid, shared_memory_id: &str) -> bool {
    CROSS_DIRECT_DEGRADED
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .remove(&(dataflow_id, shared_memory_id.to_string()))
}

/// Upper bound for reading one direct-TCP data frame (header + payload),
/// counted from the frame's first byte. A peer that sends a header with a
/// large `size` and then stalls would otherwise hold the per-pool lock and
/// leave the seqlock odd indefinitely, wedging every subsequent write to
/// that pool. 300s covers a 1 GiB frame on a ~5 MB/s slow WAN link; on
/// timeout the connection is dropped, the lock guard drops, and the odd
/// generation marks the frame torn (next write self-heals). It is also the
/// cap of [`cross_transfer_budget`], so the mirror never gives up on a
/// frame before the origin does.
pub(crate) const CROSS_DATA_READ_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(300);
/// How long the mirror keeps a pooled data connection open while waiting
/// for its next frame. A separate timer from the frame read bound: the
/// frame timer must start at the frame's first byte, not while waiting for
/// it — otherwise the mirror's window opens before the origin's and the
/// mirror gives up on a slow frame first (#3688). Same length as before
/// the split, so an idle connection is held no longer than it used to be;
/// the origin notices a connection the mirror closed before reusing it.
pub(crate) const CROSS_DATA_IDLE_TIMEOUT: std::time::Duration = CROSS_DATA_READ_TIMEOUT;
/// Upper bound for the receive side of the direct-TCP auth handshake. The
/// handshake is a fixed exchange of a few bytes plus the token, so it gets
/// its own short bound rather than [`CROSS_DATA_READ_TIMEOUT`], which is
/// sized for a 1 GiB frame: a peer that connects and sends nothing must not
/// hold a daemon fd for minutes (#4033). Twice the origin's 5 s connect
/// timeout leaves a slow link plenty of room.
pub(crate) const CROSS_DATA_AUTH_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(10);
/// How long the mirror waits for the first frame on a fresh data connection,
/// counted after the auth handshake when one is configured. The origin
/// writes a frame right after connecting, so this is the same short bound
/// as the handshake. It applies with or without a token, so that a peer
/// that connects and sends nothing cannot hold one of the listener's
/// connection slots for the full [`CROSS_DATA_IDLE_TIMEOUT`] (#4033). Later
/// waits between frames on a pooled connection keep the long idle bound.
pub(crate) const CROSS_DATA_FIRST_FRAME_TIMEOUT: std::time::Duration = CROSS_DATA_AUTH_TIMEOUT;

/// Fixed part of [`cross_transfer_budget`]: connect, auth handshake and
/// round trips, independent of the frame size.
const CROSS_TRANSFER_BASE: std::time::Duration = std::time::Duration::from_secs(20);
/// Slowest link rate a cross-machine transfer is expected to sustain.
const CROSS_TRANSFER_MIN_BYTES_PER_SEC: u64 = 5 * 1024 * 1024;
/// Slack in [`cross_write_ack_timeout`] beyond the transfer itself: the
/// origin's segment read before the send, and the mirror's memcpy and ack
/// publish after it. Also how long a relayed write waits for its ack once
/// the relayed frame has been handed to zenoh.
pub(crate) const CROSS_ACK_MARGIN: std::time::Duration = std::time::Duration::from_secs(30);

/// How long the direct-TCP attempt at moving a `size`-byte frame to the
/// mirror (connect, handshake and send together) may take: a fixed base
/// plus the frame at
/// [`CROSS_TRANSFER_MIN_BYTES_PER_SEC`], capped at the mirror's
/// [`CROSS_DATA_READ_TIMEOUT`]. Scaling with the size keeps small frames
/// failing fast when an ack is lost, instead of every frame paying for the
/// slowest possible 1 GiB transfer.
pub(crate) fn cross_transfer_budget(size: usize) -> std::time::Duration {
    let transfer = std::time::Duration::from_millis(
        (size as u64).saturating_mul(1000) / CROSS_TRANSFER_MIN_BYTES_PER_SEC,
    );
    (CROSS_TRANSFER_BASE + transfer).min(CROSS_DATA_READ_TIMEOUT)
}

/// How long a cross-machine write of `size` bytes waits for the remote
/// commit ack over the direct-TCP path before failing loudly: the direct
/// attempt's [`cross_transfer_budget`] plus [`CROSS_ACK_MARGIN`]. It
/// outlasts the direct attempt, so a slow-but-successful direct transfer is
/// never reported to the sender as failed while the mirror commits it as a
/// stable frame (#3688). The safety net enforcing it is the only thing that
/// resolves a write whose ack is lost (peer restart, dropped ack), so it
/// scales with the size: a small frame fails within a minute.
///
/// A write that falls back to the relay leaves this timeout behind (see
/// [`CrossWriteNet`]): its ack gets [`CROSS_ACK_MARGIN`] once the relayed
/// frame has been handed to zenoh.
pub(crate) fn cross_write_ack_timeout(size: usize) -> std::time::Duration {
    cross_transfer_budget(size) + CROSS_ACK_MARGIN
}

/// Resolve the pending cross-machine write reply for a commit ack.
/// Only the seq-matched pending entry is resolved — an ack for a previous
/// write can never satisfy a newer pending reply. Returns whether a
/// matching pending entry existed and was resolved.
pub(crate) fn resolve_cross_write_ack(
    dataflow_id: Uuid,
    shared_memory_id: String,
    seq: u64,
    ok: bool,
    error: Option<String>,
) -> bool {
    if let Some(tx) = CROSS_WRITE_PENDING
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .remove(&(dataflow_id, shared_memory_id, seq))
    {
        let result = if ok {
            Ok(())
        } else {
            Err(error.unwrap_or_else(|| "remote mirror write failed".to_string()))
        };
        let _ = tx.send(DaemonReply::Result(result));
        true
    } else {
        false
    }
}

/// Safety-net state for one in-flight cross-machine write, shared by the
/// task that moves the frame and the single timeout task that fails the
/// write if its ack never arrives (peer restart, lost ack).
///
/// One net per write, whose deadline follows the write through its phases:
/// set from the direct attempt's budget at the request, pushed out to a
/// ceiling while a relayed frame is still being handed to zenoh, and
/// re-armed once it is out. A relay running at no less than half the
/// expected minimum rate is therefore never failed while its frame may
/// still commit on the mirror (#3688); the ceiling only stops a stalled
/// zenoh put from blocking the node forever. A re-keyed write is never
/// left without a net (#3193).
pub(crate) struct CrossWriteNet {
    /// The seq the pending entry is live under: the original `seq`, or the
    /// fresh relay seq after a direct-TCP → zenoh re-key.
    seq: std::sync::atomic::AtomicU64,
    /// When the net fails the write.
    deadline: std::sync::Mutex<tokio::time::Instant>,
    changed: tokio::sync::Notify,
}

impl CrossWriteNet {
    pub(crate) fn new(seq: u64, deadline: tokio::time::Instant) -> Arc<Self> {
        Arc::new(Self {
            seq: std::sync::atomic::AtomicU64::new(seq),
            deadline: std::sync::Mutex::new(deadline),
            changed: tokio::sync::Notify::new(),
        })
    }

    /// The seq the pending entry is live under now.
    pub(crate) fn seq(&self) -> u64 {
        self.seq.load(std::sync::atomic::Ordering::SeqCst)
    }

    fn set_deadline(&self, deadline: tokio::time::Instant) {
        *self.deadline.lock().unwrap_or_else(|e| e.into_inner()) = deadline;
        self.changed.notify_one();
    }

    /// Re-arm the net once a relayed frame is out: the ack now has until
    /// `deadline`.
    pub(crate) fn arm(&self, deadline: tokio::time::Instant) {
        self.set_deadline(deadline);
    }
}

/// What [`fire_cross_write_timeout`] found.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum NetCheck {
    /// The deadline had passed: the write was failed.
    Fired,
    /// Nothing is pending under the net's seq any more: the ack, a send
    /// error or `finish_dataflow` already resolved the write.
    Resolved,
    /// Still pending and not yet due (re-armed in the meantime).
    NotDue,
}

/// Fail a pending cross-machine write whose net deadline has passed: remove
/// the entry under the net's current seq and fail the node's blocked
/// `NodeRequest::Write`.
///
/// Both the seq and the deadline are read *under the pending-map guard*, the
/// same one [`begin_cross_write_relay`] holds while it re-keys the entry and
/// pauses the net. So exactly one of "fail the write now" and "hand it to the
/// relay" wins: a failover can never land between this check and the removal,
/// and a write already handed to the relay is never failed mid-relay (#3193,
/// #3688).
pub(crate) fn fire_cross_write_timeout(
    dataflow_id: Uuid,
    shared_memory_id: &str,
    net: &CrossWriteNet,
) -> NetCheck {
    let mut pending = CROSS_WRITE_PENDING
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let key = (dataflow_id, shared_memory_id.to_string(), net.seq());
    if !pending.contains_key(&key) {
        return NetCheck::Resolved;
    }
    let deadline = *net.deadline.lock().unwrap_or_else(|e| e.into_inner());
    if tokio::time::Instant::now() < deadline {
        return NetCheck::NotDue;
    }
    let tx = pending.remove(&key).expect("checked under the same guard");
    drop(pending);
    let _ = tx.send(DaemonReply::Result(Err(
        "cross-machine write timed out waiting for the remote commit ack".to_string(),
    )));
    NetCheck::Fired
}

/// The safety-net task of one cross-machine write: wait for the net's
/// deadline, following every re-arm, until the write is failed or resolved.
/// Holds no payload, so a write's frame is freed as soon as it is sent.
pub(crate) async fn run_cross_write_net(
    dataflow_id: Uuid,
    shared_memory_id: String,
    net: Arc<CrossWriteNet>,
) {
    loop {
        // Register for a change *before* reading the deadline, so a re-arm
        // between the read and the wait is not missed.
        let changed = net.changed.notified();
        let deadline = *net.deadline.lock().unwrap_or_else(|e| e.into_inner());
        tokio::select! {
            _ = tokio::time::sleep_until(deadline) => {}
            _ = changed => continue,
        }
        match fire_cross_write_timeout(dataflow_id, &shared_memory_id, &net) {
            NetCheck::Fired | NetCheck::Resolved => return,
            NetCheck::NotDue => {}
        }
    }
}

/// Hand a pending cross-machine write over to the zenoh relay: push its net
/// out to `relay_deadline` until the relayed frame is out (then the caller
/// re-arms it, see [`CrossWriteNet::arm`]) and, with `rekey`, move the entry
/// from the net's seq to a fresh relay seq. Returns
/// the seq the relay must use, or `None` if nothing was pending (the write is
/// already resolved and must not be relayed).
///
/// The re-key is for a failed direct attempt: the mirror publishes
/// `ok:false` for the abandoned direct frame the instant its read fails, and
/// under the old seq that would win the race against the relay's `ok:true`
/// and fail a write the relay delivers. The re-key lets the first-wins
/// resolver drop the stale ack, and keeps the per-pool counter monotonic so
/// the next write cannot collide with the re-keyed seq.
pub(crate) fn begin_cross_write_relay(
    dataflow_id: Uuid,
    shared_memory_id: &str,
    net: &CrossWriteNet,
    rekey: bool,
    relay_deadline: tokio::time::Instant,
) -> Option<u64> {
    // Check, re-key and push out under a *single* pending-map guard — the one
    // `fire_cross_write_timeout` takes. Releasing it between the remove and
    // the insert would also leave the entry in no map at all, so a concurrent
    // `drain_cross_write_pending` walks past it and the re-insert outlives
    // `finish_dataflow`. The counter bump nests `CROSS_WRITE_SEQ` inside this
    // guard; that is the only nesting of the two (every other site drops the
    // seq lock before touching the pending map), so the order cannot deadlock.
    let mut pending = CROSS_WRITE_PENDING
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let seq = net.seq();
    let key = (dataflow_id, shared_memory_id.to_string(), seq);
    if !pending.contains_key(&key) {
        return None;
    }
    let relay_seq = if rekey {
        let tx = pending.remove(&key).expect("checked under the same guard");
        let relay_seq = {
            let mut seqs = CROSS_WRITE_SEQ.lock().unwrap_or_else(|e| e.into_inner());
            let counter = seqs
                .entry((dataflow_id, shared_memory_id.to_string()))
                .or_insert(0);
            *counter += 1;
            *counter
        };
        pending.insert((dataflow_id, shared_memory_id.to_string(), relay_seq), tx);
        net.seq
            .store(relay_seq, std::sync::atomic::Ordering::SeqCst);
        relay_seq
    } else {
        seq
    };
    net.set_deadline(relay_deadline);
    Some(relay_seq)
}

/// Fail and drop every cross-machine write reply still pending for
/// `dataflow_id`, unblocking any node stuck in `NodeRequest::Write`. Returns the
/// number of stranded writes reclaimed.
///
/// Called from `finish_dataflow`: the per-write safety-net timeout normally
/// reclaims these, but a dataflow that finishes first (node crash, `dora stop`,
/// or a relay entry orphaned by a failover) would otherwise leave the entry —
/// and the node's blocked write — hanging until that timeout, and leak the
/// entry for the daemon's lifetime if the reply channel is already gone (#3193).
/// Mirrors how the sibling cross-write maps are already drained here.
pub(crate) fn drain_cross_write_pending(dataflow_id: Uuid) -> usize {
    let stranded: Vec<_> = {
        let mut pending = CROSS_WRITE_PENDING
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        // One pass, no key clones: the previous scan-clone-then-remove shape
        // allocated a `String` per match just to look each entry back up.
        pending
            .extract_if(|(df, _, _), _| *df == dataflow_id)
            .map(|(_, tx)| tx)
            .collect()
    };
    let count = stranded.len();
    for tx in stranded {
        let _ = tx.send(DaemonReply::Result(Err(
            "dataflow finished before the cross-machine write was acknowledged".to_string(),
        )));
    }
    count
}

/// Size of the daemon's zenoh SHM provider segment. Memory-pool control
/// notifications (`PeerMessage` Register/RegisterAck/Free) are KB-scale,
/// so a small segment carries all in-flight control traffic with headroom;
/// the cross-machine tensor payload (`PeerMessage::Write`) deliberately stays
/// on the plain path and never allocates from here.
pub(crate) const MEMORY_POOL_SHM_PROVIDER_SIZE: usize = 8 * 1024 * 1024;

#[cfg(test)]
mod cross_write_failover_tests {
    use super::{
        CROSS_WRITE_PENDING, CROSS_WRITE_SEQ, CrossWriteNet, NetCheck, begin_cross_write_relay,
        drain_cross_write_pending, fire_cross_write_timeout, resolve_cross_write_ack,
        run_cross_write_net,
    };
    use dora_message::DataflowId;
    use dora_message::daemon_to_node::DaemonReply;
    use tokio::time::{Duration, Instant};

    #[test]
    fn failover_rekey_drops_stale_direct_ack_and_resolves_via_relay() {
        // The WriteMemoryPool failover rekeys the pending entry to a
        // fresh seq for the zenoh relay hop, so the mirror's ok:false
        // for the abandoned direct seq (published the instant its
        // mid-frame read fails) is dropped by the first-wins resolver,
        // and the relay's ok:true resolves the node's write. Without the
        // rekey, the ok:false would win the race and fail a write the
        // relay delivered byte-for-byte (bot review 5307022693).
        let df = DataflowId::new_v4();
        let pool = "pool_sender_node_1".to_string();
        let (tx, rx) = tokio::sync::oneshot::channel();
        // Write-side seq allocation (counter 0 -> 1), mirroring the
        // WriteMemoryPool handler.
        let mut seqs = CROSS_WRITE_SEQ.lock().unwrap_or_else(|e| e.into_inner());
        let counter = seqs.entry((df, pool.clone())).or_insert(0);
        *counter += 1;
        let seq = *counter;
        drop(seqs);
        assert_eq!(seq, 1, "test setup assumes the first write takes seq 1");
        CROSS_WRITE_PENDING
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert((df, pool.clone(), seq), tx);

        // Rekey via the production helper the direct-failure arm calls, so
        // this asserts against the real path rather than a copy of it.
        let net = CrossWriteNet::new(seq, Instant::now() + Duration::from_secs(60));
        let relay_seq = begin_cross_write_relay(
            df,
            &pool,
            &net,
            true,
            Instant::now() + Duration::from_secs(60),
        )
        .expect("pending entry present");
        assert_ne!(relay_seq, seq, "rekey must produce a fresh seq");

        // The stale direct-plane ok:false arrives first: no pending entry
        // under the old seq, so it is dropped without touching the node.
        assert!(!resolve_cross_write_ack(
            df,
            pool.clone(),
            seq,
            false,
            Some("mid-frame direct read failed".to_string())
        ));

        // The relay's ok:true resolves the node's write as a success.
        assert!(resolve_cross_write_ack(
            df,
            pool.clone(),
            relay_seq,
            true,
            None
        ));
        let result = rx.blocking_recv().expect("node reply delivered");
        assert!(
            matches!(result, DaemonReply::Result(Ok(()))),
            "node must see the relay's success, not the stale direct failure"
        );
    }

    /// Insert a pending write for `pool` the way the handler does (seq from
    /// the per-pool counter) and return its seq and reply receiver.
    fn pending_write(
        df: DataflowId,
        pool: &str,
    ) -> (u64, tokio::sync::oneshot::Receiver<DaemonReply>) {
        let (tx, rx) = tokio::sync::oneshot::channel();
        let seq = {
            let mut seqs = CROSS_WRITE_SEQ.lock().unwrap_or_else(|e| e.into_inner());
            let counter = seqs.entry((df, pool.to_string())).or_insert(0);
            *counter += 1;
            *counter
        };
        CROSS_WRITE_PENDING
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert((df, pool.to_string(), seq), tx);
        (seq, rx)
    }

    #[test]
    fn relay_handover_moves_the_net_with_the_write() {
        let df = DataflowId::new_v4();
        let pool = "pool_rekey_net".to_string();
        let (seq, mut rx) = pending_write(df, &pool);
        // The direct phase's deadline has already passed.
        let net = CrossWriteNet::new(seq, Instant::now());

        // A failed direct attempt hands the write to the relay: the entry
        // moves to a fresh seq and the net follows it (#3193).
        let relay_seq = begin_cross_write_relay(
            df,
            &pool,
            &net,
            true,
            Instant::now() + Duration::from_secs(60),
        )
        .expect("a pending entry under the original seq");
        assert_ne!(relay_seq, seq, "re-key must allocate a fresh monotonic seq");
        assert_eq!(
            net.seq(),
            relay_seq,
            "the net must follow the re-keyed entry"
        );

        // While the relayed frame is in flight the net is pushed out: it must
        // not fail a write whose frame may still commit on the mirror (#3688).
        assert_eq!(fire_cross_write_timeout(df, &pool, &net), NetCheck::NotDue);
        assert!(
            rx.try_recv().is_err(),
            "write must still be pending mid-relay"
        );

        // Once the frame is out the net is re-armed, and a lost relay ack
        // still fails the node's write instead of hanging it.
        net.arm(Instant::now());
        assert_eq!(fire_cross_write_timeout(df, &pool, &net), NetCheck::Fired);
        assert!(
            matches!(rx.try_recv(), Ok(DaemonReply::Result(Err(_)))),
            "the net must fail the re-keyed write"
        );
        assert_eq!(
            fire_cross_write_timeout(df, &pool, &net),
            NetCheck::Resolved
        );
        // A resolved write is never handed to the relay.
        assert_eq!(
            begin_cross_write_relay(df, &pool, &net, true, Instant::now()),
            None
        );
    }

    #[test]
    fn net_task_follows_relay_and_fails_a_lost_ack() {
        let df = DataflowId::new_v4();
        let pool = "pool_net_task".to_string();
        let (seq, mut rx) = pending_write(df, &pool);
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async {
            let net = CrossWriteNet::new(seq, Instant::now() + Duration::from_millis(50));
            let task = tokio::spawn(run_cross_write_net(df, pool.clone(), net.clone()));
            // Straight to the relay (no direct endpoint): no re-key, but the
            // net is pushed out past the direct-phase deadline.
            assert_eq!(
                begin_cross_write_relay(
                    df,
                    &pool,
                    &net,
                    false,
                    Instant::now() + Duration::from_secs(60)
                ),
                Some(seq)
            );
            tokio::time::sleep(Duration::from_millis(200)).await;
            assert!(rx.try_recv().is_err(), "the net fired mid-relay");
            // The relayed frame is out; its ack never comes.
            net.arm(Instant::now() + Duration::from_millis(50));
            tokio::time::timeout(Duration::from_secs(5), task)
                .await
                .expect("net task must finish after the re-armed deadline")
                .unwrap();
            assert!(matches!(rx.try_recv(), Ok(DaemonReply::Result(Err(_)))));
        });
    }

    #[test]
    fn finish_dataflow_drain_fails_pending_cross_writes() {
        // #3193: a dataflow that finishes with a write still pending (node
        // crash / stop, or a relay entry orphaned by failover) must have that
        // entry reclaimed and the node unblocked, not left to leak. An
        // unrelated dataflow's pending write must survive the drain.
        let df = DataflowId::new_v4();
        let other_df = DataflowId::new_v4();
        let pool = "pool_finish_drain".to_string();
        let (tx, mut rx) = tokio::sync::oneshot::channel();
        let (other_tx, mut other_rx) = tokio::sync::oneshot::channel();

        {
            let mut pending = CROSS_WRITE_PENDING
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            pending.insert((df, pool.clone(), 7), tx);
            pending.insert((other_df, pool.clone(), 7), other_tx);
        }

        assert_eq!(drain_cross_write_pending(df), 1);
        assert!(
            matches!(rx.try_recv(), Ok(DaemonReply::Result(Err(_)))),
            "the finishing dataflow's pending write must be failed"
        );
        assert!(
            other_rx.try_recv().is_err(),
            "an unrelated dataflow's pending write must be untouched"
        );

        // Leave the shared static tidy for other tests.
        drain_cross_write_pending(other_df);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn create_cross_pool_shmem_idempotent_on_matching_size() {
        // A retried registration whose first ack was lost re-runs
        // create_cross_pool_shmem against the daemon's own live mirror:
        // same (dataflow, pool) and same size must be an idempotent
        // success, not an unlink+recreate that strands receivers already
        // mapping the old inode (bot review 5307022693).
        let df = DataflowId::new_v4();
        let pool = "pool_sender_node_1".to_string();
        let size = 61_440_000usize;
        super::create_cross_pool_shmem(
            &df,
            "M",
            &pool,
            size,
            "torch.int64",
            &[7_680_000],
            "cpu",
            None,
        )
        .expect("first create");
        let name = super::TensorPoolManager::cross_pool_shmem_name("M", &df.to_string(), &pool)
            .expect("name");
        let path = format!("/dev/shm/{name}");
        let ino_after_create = {
            use std::os::unix::fs::MetadataExt;
            std::fs::metadata(&path).expect("segment exists").ino()
        };
        // Second attempt (same everything): idempotent success — the
        // inode must survive, so receivers mapping it keep reading the
        // live mirror rather than a frozen orphan.
        super::create_cross_pool_shmem(
            &df,
            "M",
            &pool,
            size,
            "torch.int64",
            &[7_680_000],
            "cpu",
            None,
        )
        .expect("retry must be idempotent");
        let ino_after_idempotent = {
            use std::os::unix::fs::MetadataExt;
            std::fs::metadata(&path).expect("segment exists").ino()
        };
        assert_eq!(
            ino_after_create, ino_after_idempotent,
            "idempotent retry must not unlink+recreate the live mirror"
        );

        // A stale mirror of a different size is still replaced (new
        // inode, new size).
        super::create_cross_pool_shmem(
            &df,
            "M",
            &pool,
            size + 1,
            "torch.int64",
            &[7_680_000],
            "cpu",
            None,
        )
        .expect("stale size replaced");
        let meta = std::fs::metadata(&path).expect("segment exists");
        let ino_after_replace = {
            use std::os::unix::fs::MetadataExt;
            meta.ino()
        };
        assert_ne!(
            ino_after_create, ino_after_replace,
            "stale-size mirror must be replaced with a fresh segment"
        );
        let _ = std::fs::remove_file(&path);
    }

    /// Only a segment carrying this registration's header is an
    /// idempotent retry. A same-size segment with no DORADMA header, or
    /// with a header for other metadata of the same JSON length, must be
    /// replaced, not accepted as-is (#4798).
    #[cfg(target_os = "linux")]
    #[test]
    fn create_cross_pool_shmem_replaces_same_size_segment_with_other_header() {
        let df = DataflowId::new_v4();
        let pool = "pool_sender_node_1".to_string();
        let size = 4096usize;
        let name = super::TensorPoolManager::cross_pool_shmem_name("M", &df.to_string(), &pool)
            .expect("name");
        let path = format!("/dev/shm/{name}");
        let create = |shape: &[i64]| {
            super::create_cross_pool_shmem(&df, "M", &pool, size, "int64", shape, "cpu", None)
        };
        let header_json = || {
            let shmem = shared_memory_extended::ShmemConf::new()
                .os_id(&name)
                .open()
                .expect("open mirror");
            let ptr = shmem.as_ptr();
            assert_eq!(
                unsafe { std::slice::from_raw_parts(ptr, 8) },
                super::DORADMA_MAGIC
            );
            let json_len = super::read_header_u64(unsafe { ptr.add(8) }) as usize;
            let json = unsafe {
                std::slice::from_raw_parts(ptr.add(super::DORADMA_HEADER_SIZE), json_len)
            };
            String::from_utf8(json.to_vec()).expect("utf-8 header")
        };

        // A pre-created, zero-filled segment of exactly the right size.
        create(&[2, 3]).expect("first create");
        let len = std::fs::metadata(&path).expect("segment exists").len() as usize;
        std::fs::write(&path, vec![0u8; len]).expect("zero the segment");
        create(&[2, 3]).expect("a headerless segment is replaced");
        assert!(
            header_json().contains("\"shape\":[2,3]"),
            "the replaced mirror carries a valid header"
        );

        // Same size, same JSON length, different shape.
        create(&[3, 2]).expect("a different registration is replaced");
        assert!(
            header_json().contains("\"shape\":[3,2]"),
            "the mirror must carry the new registration's shape, not the old one"
        );
        let _ = std::fs::remove_file(&path);
    }
}
