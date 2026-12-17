//! Decoding and servicing the opaque bytes dora delivers.
//!
//! Everything dora knows about this transport is that an extension named
//! [`NAMESPACE`] exists and that opaque bytes must reach it. The bytes are
//! decoded here, into this crate's own [`crate::protocol`] types — dora's
//! wire protocol carries no pool-shaped variant. See `docs/extensions.md`.

use super::*;

impl PoolState {
    /// Route one [`InterDaemonEvent::ExtensionMessage`] to its extension.
    ///
    /// The `target_machine` gate is dora's, not the extension's: the topic is
    /// a dataflow-scope broadcast, so an addressed message must be dropped by
    /// every daemon it does not name. It was previously duplicated inside the
    /// register and free handlers.
    pub async fn handle_extension_message(
        &mut self,
        svc: &mut dyn DaemonServices,
        dataflow_id: Uuid,
        namespace: String,
        target_machine: Option<String>,
        payload: Vec<u8>,
    ) -> eyre::Result<()> {
        if let Some(target) = target_machine.as_deref()
            && target != svc.machine_id().as_deref().unwrap_or("")
        {
            return Ok(());
        }
        if namespace != NAMESPACE {
            tracing::debug!("ignoring inter-daemon message for unknown extension {namespace:?}");
            return Ok(());
        }
        let message: PeerMessage = match postcard::from_bytes(&payload) {
            Ok(m) => m,
            Err(e) => {
                tracing::warn!("memory pool: undecodable peer message: {e}");
                return Ok(());
            }
        };
        self.handle_pool_peer_message(svc, dataflow_id, message)
            .await
    }

    async fn handle_pool_peer_message(
        &mut self,
        svc: &mut dyn DaemonServices,
        dataflow_id: Uuid,
        message: PeerMessage,
    ) -> eyre::Result<()> {
        match message {
            PeerMessage::Write {
                shared_memory_id,
                tensor_data,
                size,
                seq,
            } => {
                // Cross-machine path: pool mirrored here — write the data
                // straight into the DORADMA data region under the seqlock
                // protocol (receiver reads its local pool zero-copy).
                // Pools without a cross-machine entry drop the frame at
                // debug level. The origin addresses the frame to the
                // pool's mirror (#3689), so this only happens for a frame
                // that raced a free or the dataflow finishing, or one an
                // older daemon still broadcast. A genuinely
                // missing mirror segment still warns inside
                // `write_cross_pool_data`.
                let Some(origin_machine) = self
                    .tensor_pool
                    .cross_peer(&dataflow_id.to_string(), &shared_memory_id)
                else {
                    tracing::debug!(
                        pool = %shared_memory_id,
                        "memory pool: dropping write for a pool without a cross-machine entry"
                    );
                    return Ok(());
                };
                // The mirror write is a synchronous 61.44MB memcpy
                // (10-30ms) — off the event loop or it would stall
                // heartbeats, node replies and output delivery.
                let local_machine_id = svc.machine_id().unwrap_or_default();
                let session = svc.zenoh_session();
                let clock = svc.clock();
                let shm_provider = self.shm_provider.clone();
                tokio::spawn(async move {
                    // `dataflow_id` (Uuid) is Copy; captured by copy.
                    let ok = write_cross_pool_data(
                        &dataflow_id,
                        &local_machine_id,
                        &shared_memory_id,
                        &tensor_data,
                        size,
                    );
                    // Remote commit ack: the origin's write reply waits
                    // for this, so its send_output notification cannot
                    // overtake the mirror write.
                    if let Err(e) = publish_pool_message(
                        &session,
                        &clock,
                        &dataflow_id,
                        Some(&origin_machine),
                        &PeerMessage::WriteAck {
                            shared_memory_id,
                            seq,
                            ok,
                            error: (!ok).then(|| {
                                "remote mirror write failed (missing or invalid segment)"
                                    .to_string()
                            }),
                        },
                        shm_provider.as_deref(),
                    )
                    .await
                    {
                        tracing::warn!("memory pool: failed to publish MemoryPoolWriteAck: {e}");
                    }
                });
                Ok(())
            }
            PeerMessage::WriteAck {
                shared_memory_id,
                seq,
                ok,
                error,
            } => {
                // Complete the synchronous cross-machine write: the mirror
                // daemon confirms the segment write, so the pending reply
                // (and the send_output notification that follows it) can
                // only fire after the remote data is visible.
                resolve_cross_write_ack(dataflow_id, shared_memory_id, seq, ok, error);
                Ok(())
            }
            PeerMessage::RegisterAck {
                shared_memory_id,
                ok,
                direct,
                data_port,
                data_addr,
                data_auth,
                ..
            } => {
                // Complete a synchronous cross-machine register: hand the
                // ack to the spawned register task awaiting it (if any).
                if let Some(tx) = CROSS_REGISTER_PENDING
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .remove(&(dataflow_id, shared_memory_id))
                {
                    let _ = tx.send(RegisterAckReply {
                        ok,
                        direct,
                        data_port,
                        data_addr,
                        data_auth,
                    });
                }
                Ok(())
            }
            PeerMessage::Register {
                origin_machine_id,
                shared_memory_id,
                shmem_name,
                size,
                dtype,
                shape,
                device,
                ..
            } => {
                // The envelope's `target_machine` already selected this
                // daemon (see `handle_extension_message`). The opt-in gate
                // keeps a daemon that never participates from mirroring
                // anything even when a peer tries to register with it.
                if !cross_machine_enabled() {
                    return Ok(());
                }
                // Never mirror for a dataflow this daemon has finished —
                // see [`MemoryPoolSubscriber`]. Gated on the subscriber
                // registry rather than `self.running`: the subscriber is
                // declared before the node build, while the dataflow has
                // not reached `self.running` yet, and the origin's sync
                // register fires from its node startup — so a `running`
                // check would reject legitimate registrations during a
                // slow build.
                let Some(dataflow_live) = self
                    .subscribers
                    .get(&dataflow_id)
                    .map(|s| s.dataflow_live.clone())
                else {
                    tracing::debug!(
                        "memory pool: ignoring RegisterPool for {shared_memory_id}: \
                         dataflow {dataflow_id} is no longer running"
                    );
                    return Ok(());
                };
                let session = svc.zenoh_session();
                let clock = svc.clock();
                // The gating above guarantees this daemon IS the target
                // machine, so its machine id is the mirror's namespace.
                // Lazily open the direct-TCP data listener now that this
                // daemon is actually mirroring something (daemons that
                // never participate in cross-machine pools stay closed).
                self.ensure_cross_data_listener(svc).await;
                let local_machine_id = svc.machine_id();
                // Pool creation happens inside spawn (creation is millisecond-scale but publishing may Block)
                let tensor_pool = self.tensor_pool.clone();
                let shm_provider = self.shm_provider.clone();
                // Replicate the pool descriptor into the local extension
                // table before the mirror creation task runs, so a
                // receiver's daemon query resolves it from the first
                // frame (see `build_mirror_descriptor` for why the
                // sender-side store alone is insufficient). Owner is the
                // sender node id, derived from the pool id like
                // `cross_pool_shmem_name`; the sender node never runs on
                // this host, so the node-exit reclaim never fires —
                // `PeerMessage::Free` drops the entry explicitly, and a
                // failed mirror creation rolls it back.
                //
                // Mirror allocation cap: `size` comes from a remote daemon
                // (untrusted cross-machine input). Without a cap, a buggy or
                // corrupted peer could drive an unbounded /dev/shm
                // allocation here (memory-exhaustion DoS). Matches the
                // 1 GiB registration cap enforced on the local side; the
                // error flows back through `PeerMessage::RegisterAck`.
                // Checked before the descriptor store: receivers trust the
                // stored `size`, so an over-cap one must never reach the
                // table.
                let size_error = (size > MIRROR_SIZE_CAP).then(|| {
                    format!("cross-machine pool size {size} exceeds the 1 GiB mirror cap")
                });
                let mirror_shmem_name = TensorPoolManager::cross_pool_shmem_name(
                    svc.machine_id().unwrap_or_default().as_str(),
                    &dataflow_id.to_string(),
                    &shared_memory_id,
                );
                let mut descriptor_stored = false;
                if let Some(mirror_shmem_name) = &mirror_shmem_name
                    && size_error.is_none()
                {
                    // Fallible owner parse: the node id segment comes from
                    // the wire (`pool_{node}_{counter}`), and
                    // `NodeId::from(String)` panics on an invalid id
                    // (e.g. `pool_!_1` passes the path-component guard).
                    // Reject the registration instead of crashing the
                    // daemon (何勇 review 5302853212).
                    let Some(owner) = shared_memory_id
                        .strip_prefix("pool_")
                        .and_then(|s| s.rsplit_once('_'))
                        .map(|(node, _)| node)
                        .and_then(|node| node.parse::<NodeId>().ok())
                    else {
                        tracing::warn!(
                            "memory pool: rejecting RegisterPool with invalid pool id \
                             {shared_memory_id} (cannot derive a sender node id)"
                        );
                        return Ok(());
                    };
                    let ext_key = shared_memory_id.clone();
                    let value =
                        build_mirror_descriptor(size, &dtype, &shape, mirror_shmem_name, &device);
                    if let Err(e) =
                        svc.extension_store(dataflow_id, NAMESPACE, &ext_key, value, owner.as_ref())
                    {
                        tracing::warn!(
                            "memory pool: failed to store mirror descriptor for {shared_memory_id}: {e}"
                        );
                    } else {
                        descriptor_stored = true;
                        tracing::info!(
                            "memory pool: stored mirror descriptor for {shared_memory_id}"
                        );
                    }
                }
                let sink = svc.peer_message_sink();
                // Advertise this daemon's direct-TCP data listener so the
                // origin can bypass the zenoh relay for per-frame writes.
                let data_port = self.cross_data_listener_port;
                // Explicit dialable address override: the coordinator only
                // sees this daemon's WS source address, which is the wrong
                // dial target under NAT / multi-homed / same-host
                // coordinator deployment (e.g. 127.0.0.1). The deployer
                // sets DORA_MEMORY_POOL_DATA_ADDR (full `ip:port`) to the
                // address origins can actually reach.
                let data_addr = std::env::var("DORA_MEMORY_POOL_DATA_ADDR")
                    .ok()
                    .and_then(|s| match s.parse::<std::net::SocketAddr>() {
                        Ok(addr) => Some(addr),
                        Err(_) => {
                            tracing::warn!(
                                "memory pool: DORA_MEMORY_POOL_DATA_ADDR `{s}` is not an ip:port \
                                 address; ignoring"
                            );
                            None
                        }
                    });
                tokio::spawn(async move {
                    let result = match size_error {
                        Some(e) => Err(eyre::eyre!(e)),
                        None => create_cross_pool_shmem(
                            &dataflow_id,
                            local_machine_id.as_deref().unwrap_or_default(),
                            &shared_memory_id,
                            size,
                            &dtype,
                            &shape,
                            &device,
                            Some(&shmem_name),
                        ),
                    };
                    let (mut ok, mut error) = match result {
                        Ok(()) => (true, None),
                        Err(e) => (false, Some(e.to_string())),
                    };
                    // Same-host detection: if this daemon can open the
                    // sender's segment (shared /dev/shm), readers can read
                    // it directly and the origin can skip the data push.
                    let mut direct = ok && ShmemConf::new().os_id(&shmem_name).open().is_ok();
                    if ok {
                        // Track the pool's other machine (the origin) so
                        // the targeted free reaches it, mirroring the
                        // origin's `{pool -> target}` entry, and record the
                        // segment just created so the finish-time drain can
                        // unlink exactly it.
                        tensor_pool.register_cross_pool(
                            dataflow_id.to_string(),
                            shared_memory_id.clone(),
                            origin_machine_id.clone(),
                            mirror_shmem_name.clone(),
                        );
                        // The dataflow may have finished while this task
                        // ran; see [`MemoryPoolSubscriber`]. Registering
                        // behind the finish-time drain would strand the
                        // segment for the daemon's lifetime, so undo it.
                        if dataflow_live.load(atomic::Ordering::SeqCst) {
                            tracing::info!(
                                "memory pool: mirrored cross-machine pool {shared_memory_id} (size {size})"
                            );
                        } else {
                            tensor_pool
                                .unregister_cross_pool(&dataflow_id.to_string(), &shared_memory_id);
                            if let Some(name) = &mirror_shmem_name {
                                remove_cross_pool_shmem(name);
                            }
                            // Report the failure rather than returning
                            // early: the origin would otherwise sit
                            // through its 5s ack timeout three times over
                            // for a dataflow that is already gone.
                            ok = false;
                            direct = false;
                            error = Some(format!(
                                "dataflow {dataflow_id} finished before the mirror was registered"
                            ));
                        }
                    } else {
                        tracing::warn!(
                            "memory pool: failed to mirror pool {shared_memory_id}: {}",
                            error.as_deref().unwrap_or("unknown")
                        );
                    }
                    // A failed registration must not leave the descriptor
                    // stored above: receivers would resolve a pool whose
                    // segment does not exist, and the origin records no
                    // cross-machine entry after `ok: false`, so it never
                    // sends the `Free` that would drop it. This task
                    // cannot reach the extension table, so post a local
                    // `Free` back to the event loop, where it runs after the
                    // store. Skipped while an earlier attempt for the same
                    // pool holds a live mirror (a retried register whose
                    // first ack was lost): that mirror owns the descriptor.
                    // The check runs here, not when the event loop handles
                    // the `Free`; an origin retry lands only after its 5 s
                    // ack timeout, so a retry slipping in between needs an
                    // event loop that far behind *and* a creation failure
                    // that heals on the retry.
                    if !ok
                        && descriptor_stored
                        && tensor_pool
                            .cross_peer(&dataflow_id.to_string(), &shared_memory_id)
                            .is_none()
                    {
                        let rollback = PeerMessage::Free {
                            shared_memory_id: shared_memory_id.clone(),
                        };
                        match pool_event(&clock, &dataflow_id, None, &rollback) {
                            Ok(event) => sink(event).await,
                            Err(e) => tracing::warn!(
                                "memory pool: failed to roll back the mirror descriptor \
                                 for {shared_memory_id}: {e}"
                            ),
                        }
                    }
                    if let Err(e) = publish_pool_message(
                        &session,
                        &clock,
                        &dataflow_id,
                        Some(&origin_machine_id),
                        &PeerMessage::RegisterAck {
                            shared_memory_id,
                            ok,
                            direct,
                            error,
                            data_port,
                            data_addr,
                            data_auth: data_listener_requires_token(),
                        },
                        shm_provider.as_deref(),
                    )
                    .await
                    {
                        tracing::warn!("memory pool: failed to publish RegisterPoolAck: {e}");
                    }
                });
                Ok(())
            }
            PeerMessage::Free { shared_memory_id } => {
                // Unlinks only a mirror this daemon recorded creating: on
                // the origin, or for a pool that was never cross-machine
                // here, the id's derived name may be a live local segment
                // (#4241).
                let released = release_cross_pool_entry(
                    &self.tensor_pool,
                    &dataflow_id.to_string(),
                    &shared_memory_id,
                );
                // The replicated mirror descriptor goes away with the
                // pool — through the notify path so receiver nodes on
                // this machine learn via `drain_dropped` and release
                // their mappings (a bare drop_key discards the
                // touched-node set and strands them, 何勇 review
                // 5302853212).
                let ext_key = shared_memory_id.clone();
                svc.extension_drop_notify(dataflow_id, NAMESPACE, &ext_key);
                // Drop the per-pool relay write lock: keyed by a fresh
                // per-dataflow UUID like the sibling cross-write maps,
                // so entries would otherwise accumulate for every freed
                // relay-path pool (unbounded on a long-running daemon
                // when direct TCP is unavailable).
                CROSS_POOL_WRITE_LOCKS
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .remove(&(dataflow_id, shared_memory_id.to_string()));
                // The direct-TCP twin lock accumulates the same way: a
                // direct-path pool freed here would otherwise keep its
                // entry until dataflow finish (only the relay lock was
                // drained on free — self-review, 2026-08-16).
                CROSS_POOL_WRITE_LOCKS_ASYNC
                    .lock()
                    .await
                    .remove(&(dataflow_id, shared_memory_id.to_string()));
                if released.is_some() {
                    tracing::info!("memory pool: freed cross-machine pool {shared_memory_id}");
                }
                Ok(())
            }
        }
    }

    /// Route one `DaemonRequest::ExtensionRequest` to its extension and hand
    /// the opaque reply back to the calling node.
    pub async fn handle_extension_request(
        &mut self,
        svc: &mut dyn DaemonServices,
        dataflow_id: Uuid,
        node_id: NodeId,
        namespace: String,
        payload: Vec<u8>,
        reply_sender: tokio::sync::oneshot::Sender<DaemonReply>,
    ) -> eyre::Result<()> {
        if namespace != NAMESPACE {
            let _ = reply_sender.send(DaemonReply::Result(Err(format!(
                "no extension registered under {namespace:?} on this daemon"
            ))));
            return Ok(());
        }
        let request: NodeRequest = match postcard::from_bytes(&payload) {
            Ok(r) => r,
            Err(e) => {
                let _ = reply_sender.send(DaemonReply::Result(Err(format!(
                    "undecodable tensor-pool request: {e}"
                ))));
                return Ok(());
            }
        };
        self.handle_pool_node_request(svc, dataflow_id, node_id, request, reply_sender)
            .await
    }

    async fn handle_pool_node_request(
        &mut self,
        svc: &mut dyn DaemonServices,
        dataflow_id: Uuid,
        node_id: NodeId,
        request: NodeRequest,
        reply_sender: tokio::sync::oneshot::Sender<DaemonReply>,
    ) -> eyre::Result<()> {
        match request {
            NodeRequest::Write {
                shared_memory_id,
                size,
            } => {
                // Only cross-machine pools need forwarding: the origin
                // records the pool in the cross_pools table when the
                // register ack arrives (before replying to the node), so a
                // pool without an entry is local-only — every remote daemon
                // would drop its frames at debug level anyway. Gate the
                // 61.44MB serialize + WAN put on the entry; local pools
                // just get the Ok reply.
                //
                // Failures are logged loudly: a dropped publish strands
                // remote readers with a never-ready mirror pool.
                // Must match the subscriber's wire format: a
                // `Timestamped<InterDaemonEvent>` (the same framing the
                // regular inter-daemon event path uses) — the framing and
                // publish live in `publish_pool_message`.
                // Run serialize + declare + put all off the event loop:
                // postcard::serialize of the 61.44MB payload takes hundreds
                // of ms (3s+ in debug builds), and with Block congestion
                // control a slow/stalled inter-daemon link blocks
                // declare_publisher() itself — either one wedges the daemon
                // event loop (heartbeats + node replies + output delivery
                // included), backing up the event channels until the
                // sender's `NodeRequest::Write` hangs forever.
                if !self
                    .tensor_pool
                    .is_cross(&dataflow_id.to_string(), &shared_memory_id)
                {
                    // Reply must stay byte-identical to the forwarded
                    // path below (Result(Ok(()))) — the node cannot
                    // distinguish a gated local write from a forwarded
                    // cross-machine one.
                    let _ = reply_sender.send(DaemonReply::Result(Ok(())));
                    return Ok(());
                }
                // Shared-memory-reference write: the node sends only
                // (id, size) metadata; the tensor is read from the
                // sender's segment (name recorded at registration). The
                // request therefore stays KB-scale and cross-machine
                // pools are no longer bounded by the node→daemon request
                // cap (MAX_MESSAGE_BYTES). Only the cheap name resolution
                // happens here — the actual read (a full-size allocation
                // plus copy) runs inside the spawned task below, so a
                // large frame never blocks the event loop (heartbeats,
                // node replies, output delivery).
                let shmem_name = {
                    // Resolve the sender's segment. The deterministic
                    // machine-qualified auto-name is tried first: the
                    // register-time initial push arrives BEFORE the
                    // python's local registration completes, so the
                    // daemon table does not hold the entry yet. The
                    // table lookup covers explicit `name=` pools (whose
                    // names are not derivable).
                    let local_machine = svc.machine_id().unwrap_or_default();
                    (!local_machine.is_empty())
                        .then_some(local_machine.as_str())
                        .and_then(|m| {
                            TensorPoolManager::cross_pool_shmem_name(
                                m,
                                &dataflow_id.to_string(),
                                &shared_memory_id,
                            )
                        })
                        .or_else(|| {
                            self.tensor_pool
                                .read_tensor_pool(
                                    &crate::TensorPoolId {
                                        dataflow_id: dataflow_id.to_string(),
                                        id: shared_memory_id.clone(),
                                    },
                                    node_id.as_ref(),
                                )
                                .and_then(|m| m.shared_memory_name)
                                .filter(|n| !n.is_empty())
                        })
                };
                let session = svc.zenoh_session();
                let clock = svc.clock();
                let shm_provider = self.shm_provider.clone();
                // Remote commit acknowledgement: the reply is withheld
                // until the mirror daemon confirms the segment write
                // (`PeerMessage::WriteAck`). Otherwise the send_output
                // notification that follows this write can overtake the
                // tensor data and the receiver returns the previous
                // stable frame.
                let seq = {
                    let mut seqs = CROSS_WRITE_SEQ.lock().unwrap_or_else(|e| e.into_inner());
                    let counter = seqs
                        .entry((dataflow_id, shared_memory_id.clone()))
                        .or_insert(0);
                    *counter += 1;
                    *counter
                };
                CROSS_WRITE_PENDING
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .insert((dataflow_id, shared_memory_id.clone(), seq), reply_sender);
                // Safety net: if the ack never arrives (peer restart, lost
                // ack), fail the write rather than hang the node. The direct
                // attempt must finish within its transfer budget from the
                // request, and the net fires a margin after that — so a
                // slow-but-successful direct transfer is never failed while
                // the mirror commits it (#3688). A relay pushes the net out
                // and re-arms it (see `CrossWriteNet`).
                let started = tokio::time::Instant::now();
                let direct_deadline = started + cross_transfer_budget(size);
                let net = CrossWriteNet::new(seq, started + cross_write_ack_timeout(size));
                tokio::spawn(run_cross_write_net(
                    dataflow_id,
                    shared_memory_id.clone(),
                    net.clone(),
                ));
                // Direct-TCP data plane: when the register ack reported a
                // data listener, writes bypass the zenoh relay entirely —
                // one user-space copy on this side (segment → send
                // buffer), the mirror daemon reads the stream straight
                // into the mirror segment. The commit ack still arrives
                // via zenoh, so the pending machinery is unchanged. Falls
                // back to zenoh when no endpoint is known or the send
                // fails.
                let direct_endpoint = self
                    .cross_data_endpoints
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .get(&(dataflow_id, shared_memory_id.clone()))
                    .copied();
                let cross_data_conns = self.cross_data_conns.clone();
                // The pool's mirror: the relayed frame is addressed to it
                // alone, so zenoh does not ship the payload to every other
                // daemon in the dataflow (#3689).
                let mirror_machine = self
                    .tensor_pool
                    .cross_peer(&dataflow_id.to_string(), &shared_memory_id);
                tokio::spawn(async move {
                    // The segment read (a full-size allocation plus copy)
                    // runs here, off the event loop.
                    let tensor_data = match shmem_name {
                        Some(name) => match read_pool_segment_data(&name, size) {
                            Ok(data) => data,
                            Err(e) => {
                                resolve_cross_write_ack(
                                    dataflow_id,
                                    shared_memory_id.clone(),
                                    seq,
                                    false,
                                    Some(format!(
                                        "cross-machine write: failed to read sender segment: {e}"
                                    )),
                                );
                                return;
                            }
                        },
                        None => {
                            resolve_cross_write_ack(
                                dataflow_id,
                                shared_memory_id.clone(),
                                seq,
                                false,
                                Some(format!(
                                    "pool {shared_memory_id} has no local segment to read the write from"
                                )),
                            );
                            return;
                        }
                    };
                    let mut direct_failed = false;
                    if let Some(endpoint) = direct_endpoint {
                        match send_cross_data_frame(
                            &cross_data_conns,
                            endpoint,
                            dataflow_id,
                            &shared_memory_id,
                            seq,
                            &tensor_data,
                            direct_deadline,
                        )
                        .await
                        {
                            Ok(()) => {
                                // The commit ack arrives via zenoh. If this
                                // pool was degraded, the direct path just
                                // recovered — report exactly once.
                                if note_direct_recovered(dataflow_id, &shared_memory_id) {
                                    tracing::info!(
                                        "memory pool: direct TCP write to {endpoint} recovered; \
                                         pool {shared_memory_id} back on the direct path"
                                    );
                                }
                                return;
                            }
                            Err(e) => {
                                // Warn exactly once per pool while degraded:
                                // the zenoh fallback is the steady state on a
                                // broken link, and a per-frame warn would
                                // flood the log. Recovery is reported once by
                                // the Ok arm above.
                                if note_direct_degraded(dataflow_id, &shared_memory_id) {
                                    tracing::warn!(
                                        "memory pool: direct TCP write failed ({e}); \
                                         pool {shared_memory_id} degraded to the zenoh relay \
                                         (warned once; recovery will be logged)"
                                    );
                                }
                                direct_failed = true;
                            }
                        }
                    }
                    // Hand the write to the relay. After a failed direct
                    // attempt the pending entry moves to a fresh seq, so the
                    // mirror's stale ok:false for the abandoned direct frame
                    // cannot fail a write the relay delivers. `None` means the
                    // write is already resolved (the stale ok:false won, the
                    // net fired, or `finish_dataflow` drained it): relaying
                    // would still memcpy the frame on the mirror, so a
                    // receiver there would read as "stable" a frame the sender
                    // was told had failed.
                    // While the frame is handed to zenoh the net waits for a
                    // relay at half the expected minimum rate; past that it
                    // only stops a stalled put from blocking the node forever.
                    let relay_deadline =
                        tokio::time::Instant::now() + 2 * cross_transfer_budget(size);
                    let Some(relay_seq) = begin_cross_write_relay(
                        dataflow_id,
                        &shared_memory_id,
                        &net,
                        direct_failed,
                        relay_deadline,
                    ) else {
                        return;
                    };
                    // Re-arm the net once the relayed frame is out,
                    // however the publish ends. Declared before `message`, so
                    // the frame is freed first.
                    struct RearmNet(Arc<CrossWriteNet>);
                    impl Drop for RearmNet {
                        fn drop(&mut self) {
                            self.0.arm(tokio::time::Instant::now() + CROSS_ACK_MARGIN);
                        }
                    }
                    let _rearm = RearmNet(net);
                    let message = PeerMessage::Write {
                        shared_memory_id: shared_memory_id.clone(),
                        tensor_data,
                        size,
                        seq: relay_seq,
                    };
                    if let Err(e) = publish_pool_message(
                        &session,
                        &clock,
                        &dataflow_id,
                        mirror_machine.as_deref(),
                        &message,
                        shm_provider.as_deref(),
                    )
                    .await
                    {
                        tracing::error!("memory pool: failed to forward WriteMemoryPool: {e}");
                        // No ack will ever arrive — fail the node's write
                        // loudly instead of leaving it hanging.
                        if let Some(tx) = CROSS_WRITE_PENDING
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .remove(&(dataflow_id, shared_memory_id, relay_seq))
                        {
                            let _ = tx.send(DaemonReply::Result(Err(format!(
                                "cross-machine write failed to reach the remote daemon: {e}"
                            ))));
                        }
                    }
                });
            }
            NodeRequest::RegisterCrossMachine {
                shared_memory_id,
                shmem_name,
                size,
                dtype,
                shape,
                device,
                machine_id,
            } => {
                // Resolve the machine via the coordinator, publish
                // `PeerMessage::Register` over the memory-pool topic, and await the
                // remote `PeerMessage::RegisterAck` before replying (sync register).
                // The ack is delivered through this daemon's own event
                // loop (`handle_inter_daemon_event`), so awaiting it on
                // the loop itself would deadlock — the loop could never
                // process the ack. Run the whole flow in a spawned task.
                if !cross_machine_enabled() {
                    tracing::warn!(
                        "memory pool: cross-machine register requested but the cross-machine \
                         data plane is disabled (set DORA_MEMORY_POOL_CROSS_MACHINE=1 on every \
                         daemon to enable it)"
                    );
                    let _ = reply_sender.send(node_reply(&NodeResponse::CrossMachineRegistered {
                        result: Err("cross-machine pools are disabled on this daemon \
                             (DORA_MEMORY_POOL_CROSS_MACHINE not set)"
                            .to_string()),
                        direct: false,
                    }));
                    return Ok(());
                }
                let topic = dataflow_extension_topic(&dataflow_id, NAMESPACE);
                let session = svc.zenoh_session();
                let clock = svc.clock();
                // The resolution runs inside the spawn, but `svc` is not
                // reachable there — take the future now and move it in.
                let resolve = svc.resolve_machine(machine_id.clone());
                // The origin machine id for the register message: the
                // mirror records `{pool -> origin}` and later frees
                // toward it. `self` is not reachable inside the spawn.
                let origin_machine_id = svc.machine_id();
                let tensor_pool = self.tensor_pool.clone();
                let shm_provider = self.shm_provider.clone();
                let cross_data_endpoints = self.cross_data_endpoints.clone();
                tokio::spawn(async move {
                    // Clone for the post-flow cleanup below: the inner
                    // async block moves `shared_memory_id` into the pool
                    // map on the success path.
                    let cleanup_pool_id = shared_memory_id.clone();
                    // Same-host flag: set true when the remote ack
                    // confirmed it can open our segment directly.
                    let mut direct = false;
                    let reply = async {
                        // Resolve the target machine through the coordinator.
                        // No coordinator connection means the machine cannot
                        // be resolved either — same warn-and-skip.
                        let Some(peer_addr) = resolve.await else {
                            return Err(format!(
                                r#"machine "{machine_id}" could not be resolved: no such machine on the coordinator (or no coordinator); cross-machine memory pool not created"#
                            ));
                        };
                        // Publish `PeerMessage::Register` and await the ack, retrying on
                        // timeout: the remote daemon's memory-pool
                        // subscription is established in parallel during
                        // dataflow startup, so the first `PeerMessage::Register` can
                        // be published before the subscription exists and
                        // be lost (no subscriber yet) — observed as the
                        // register timing out while the remote never
                        // received the event. An explicit ok=false reply
                        // is not retried (the remote was reached and
                        // reported a creation failure).
                        let mut reply = Err(format!(
                            r#"machine "{machine_id}" resolved but remote pool creation failed: RegisterPoolAck timed out (5s); cross-machine memory pool not created"#
                        ));
                        for attempt in 0..3 {
                            // Register the ack channel BEFORE publishing:
                            // the remote acks as soon as it receives
                            // `PeerMessage::Register`, so a late registration could
                            // race the ack and spuriously time out.
                            let (ack_tx, ack_rx) = oneshot::channel();
                            CROSS_REGISTER_PENDING
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .insert((dataflow_id, shared_memory_id.clone()), ack_tx);
                            let register = PeerMessage::Register {
                                origin_machine_id: origin_machine_id.clone().unwrap_or_default(),
                                shared_memory_id: shared_memory_id.clone(),
                                shmem_name: shmem_name.clone(),
                                size,
                                dtype: dtype.clone(),
                                shape: shape.clone(),
                                device: device.clone(),
                            };
                            let payload = match postcard::to_allocvec(&register) {
                                Ok(payload) => payload,
                                Err(e) => {
                                    tracing::error!("memory pool: encoding Register failed: {e}");
                                    return Err(format!("Register encoding failed: {e}"));
                                }
                            };
                            let serialized = match (Timestamped {
                                inner: InterDaemonEvent::ExtensionMessage {
                                    dataflow_id,
                                    namespace: NAMESPACE.to_string(),
                                    target_machine: Some(machine_id.clone()),
                                    payload,
                                },
                                timestamp: clock.new_timestamp(),
                            })
                            .serialize()
                            {
                                Ok(serialized) => serialized,
                                Err(e) => {
                                    tracing::error!(
                                        "memory pool: postcard serialize RegisterPool failed: {e}"
                                    );
                                    return Err(format!(
                                        "RegisterPool serialization failed: {e}"
                                    ));
                                }
                            };
                            let publisher = match session
                                .declare_publisher(topic.clone())
                                .congestion_control(CongestionControl::Block)
                                // Remote-only: the local echo of `PeerMessage::Register`
                                // would fail to mirror (EEXIST — this node
                                // already created the pool) and publish a
                                // false ok=false `PeerMessage::RegisterAck` that beats
                                // the remote's real ack, failing every sync
                                // register.
                                .allowed_destination(Locality::Remote)
                                .await
                            {
                                Ok(publisher) => publisher,
                                Err(e) => {
                                    tracing::error!(
                                        "memory pool: declare_publisher({topic}) failed: {e}"
                                    );
                                    return Err(format!(
                                        "RegisterPool publish failed (declare_publisher): {e}"
                                    ));
                                }
                            };
                            // `PeerMessage::Register` is a control notification — go
                            // over zenoh SHM when available (same-host
                            // zero-copy; cross-host the transport copies),
                            // falling back to the plain payload on any
                            // alloc/size failure.
                            let payload_len = serialized.len();
                            let put_result = if let Some(provider) = shm_provider.as_ref() {
                                // Synchronous wait: KB-scale control payload,
                                // microsecond allocation. `alloc` guarantees
                                // a buffer of at least `payload_len` bytes.
                                match provider.alloc(payload_len).wait() {
                                    Ok(mut buf) => {
                                        let buf_slice: &mut [u8] = buf.as_mut();
                                        buf_slice[..payload_len].copy_from_slice(&serialized);
                                        let payload: ZBytes = buf.into();
                                        publisher.put(payload).await
                                    }
                                    Err(e) => {
                                        tracing::warn!(
                                            "memory pool: SHM alloc failed ({e}), \
                                             falling back to regular payload"
                                        );
                                        publisher.put(serialized).await
                                    }
                                }
                            } else {
                                publisher.put(serialized).await
                            };
                            if let Err(e) = put_result {
                                tracing::error!(
                                    "memory pool: publish RegisterPool to {topic} failed: {e}"
                                );
                                return Err(format!("RegisterPool publish failed: {e}"));
                            }
                            match tokio::time::timeout(
                                CROSS_REGISTER_TIMEOUT,
                                ack_rx,
                            )
                            .await
                            {
                                Ok(Ok(ack)) if ack.ok => {
                                    // Direct-TCP data plane: remember the
                                    // mirror's data listener so per-frame
                                    // writes bypass the zenoh relay.
                                    let endpoint = ack
                                        .direct_endpoint(
                                            peer_addr.ip(),
                                            cross_data_auth_token().is_some(),
                                        )
                                        .unwrap_or_else(|e| {
                                            tracing::warn!(
                                                "memory pool: pool {shared_memory_id} on \
                                                 machine \"{machine_id}\": {e}; writes go \
                                                 over the zenoh relay"
                                            );
                                            None
                                        });
                                    if let Some(endpoint) = endpoint {
                                        cross_data_endpoints
                                            .lock()
                                            .unwrap_or_else(|e| e.into_inner())
                                            .insert(
                                                (dataflow_id, shared_memory_id.clone()),
                                                endpoint,
                                            );
                                    }
                                    // No mirror name: this is the origin
                                    // side, which created no segment of its
                                    // own — the mirror lives on the target
                                    // machine. The sender node's live local
                                    // segment is tracked separately, by the
                                    // `register_tensor_pool` below.
                                    tensor_pool.register_cross_pool(
                                        dataflow_id.to_string(),
                                        shared_memory_id.clone(),
                                        machine_id,
                                        None,
                                    );
                                    // Make the explicit `name=` segment
                                    // discoverable for the
                                    // shared-memory-reference write path:
                                    // `write_pinned_memory` falls back to
                                    // this table when the derived
                                    // auto-name does not match the actual
                                    // segment (the register-time initial
                                    // push arrives right after this ack,
                                    // so the entry must exist before the
                                    // node's first write).
                                    tensor_pool.register_tensor_pool(
                                        crate::TensorPoolId {
                                            dataflow_id: dataflow_id.to_string(),
                                            id: shared_memory_id.clone(),
                                        },
                                        crate::TensorPoolMetadata {
                                            size,
                                            dtype: dtype.clone(),
                                            shape: shape
                                                .iter()
                                                .map(|s| *s as usize)
                                                .collect(),
                                            shared_memory_name: Some(shmem_name.clone()),
                                            buffer_id: Some(shared_memory_id.clone()),
                                            ..Default::default()
                                        },
                                        node_id.to_string(),
                                        HashSet::new(),
                                    )
                                    .unwrap_or_else(|e| {
                                        tracing::warn!(
                                            "memory pool: failed to record {} in the pool table: {e}",
                                            shared_memory_id
                                        );
                                    });
                                    reply = Ok(());
                                    direct = ack.direct;
                                    break;
                                }
                                Ok(Ok(_)) => {
                                    reply = Err(format!(
                                        r#"machine "{machine_id}" resolved but remote pool creation failed: remote returned ok=false; cross-machine memory pool not created"#
                                    ));
                                    break;
                                }
                                Ok(Err(_)) => {
                                    reply = Err(format!(
                                        r#"machine "{machine_id}" resolved but remote pool creation failed: ack channel closed (remote daemon disconnected); cross-machine memory pool not created"#
                                    ));
                                    break;
                                }
                                Err(_) => {
                                    reply = Err(format!(
                                        r#"machine "{machine_id}" resolved but remote pool creation failed: RegisterPoolAck timed out (5s); cross-machine memory pool not created"#
                                    ));
                                    if attempt < 2 {
                                        tracing::warn!(
                                            "memory pool: RegisterPool attempt {} for {shared_memory_id} timed out — remote subscription may not be ready yet, retrying",
                                            attempt + 1
                                        );
                                        continue;
                                    }
                                }
                            }
                        }
                        reply
                    }
                    .await;
                    // Drop the pending ack entry if the ack never arrived
                    // (publish failure or timeout); on the success path the
                    // ack delivery already removed it, so this is a no-op.
                    CROSS_REGISTER_PENDING
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .remove(&(dataflow_id, cleanup_pool_id));
                    if let Err(err) = &reply {
                        tracing::warn!("memory pool: cross-machine register failed: {err}");
                    }
                    let _ = reply_sender.send(node_reply(&NodeResponse::CrossMachineRegistered {
                        result: reply,
                        direct,
                    }));
                });
            }
            NodeRequest::Free { shared_memory_id } => {
                // Drop the cross_pools entry and, when the pool was
                // cross-machine, unlink the mirror this machine recorded
                // (if it is the mirror side) and publish the targeted
                // `PeerMessage::Free` to the pool's other machine.
                if let Some(entry) = release_cross_pool_entry(
                    &self.tensor_pool,
                    &dataflow_id.to_string(),
                    &shared_memory_id,
                ) {
                    publish_cross_pool_free(
                        &svc.zenoh_session(),
                        &svc.clock(),
                        &dataflow_id,
                        &entry.peer_machine,
                        &shared_memory_id,
                        self.shm_provider.as_deref(),
                    )
                    .await;
                }
                // A cross-machine registration with an explicit `name=`
                // recorded an entry in the pool table (so the write path
                // resolves the segment). Remove it here — and let
                // `free_tensor_pool` unlink the *actual* sender segment
                // (the metadata's `shared_memory_name` is the real
                // `name=`, which the mirror-only unlink in
                // `release_cross_pool_entry` leaves alone, leaving the /dev/shm
                // object behind). Not-found (local pools, auto-named
                // cross-machine pools) is fine — the table is only
                // populated on the explicit-name path (何勇 review
                // 5302853212).
                if let Err(e) = self.tensor_pool.free_tensor_pool(
                    &crate::TensorPoolId {
                        dataflow_id: dataflow_id.to_string(),
                        id: shared_memory_id.clone(),
                    },
                    node_id.as_ref(),
                ) {
                    tracing::debug!("memory pool: no pool-table entry for {shared_memory_id}: {e}");
                }
                // Drop this machine's replicated mirror descriptor. The
                // sender-free path reaches it via the `PeerMessage::Free` event; the
                // receiver-free path lands here directly and would
                // otherwise leave the descriptor (and any receiver's
                // ExtensionDropped notification) until dataflow finish —
                // asymmetric with the `PeerMessage::Free` path (self-review,
                // 2026-08-16). A no-op for pools whose registration never
                // completed (drop_key returns None).
                let ext_key = shared_memory_id.clone();
                svc.extension_drop_notify(dataflow_id, NAMESPACE, &ext_key);
                let _ = reply_sender.send(DaemonReply::Result(Ok(())));
            }
        }
        Ok(())
    }
    /// Lazily start this daemon's direct-TCP data listener (mirror side):
    /// the listener opens only when the first `RegisterPool` asks this
    /// daemon to mirror a pool — daemons that never participate in
    /// cross-machine pools do not open the port. The bound port is
    /// reported to origins in `RegisterPoolAck.data_port`. The bind
    /// address is configurable (`DORA_MEMORY_POOL_DATA_BIND`, default
    /// `0.0.0.0`) for hosts where the listener must not sit on every
    /// interface.
    async fn ensure_cross_data_listener(&mut self, svc: &mut dyn DaemonServices) {
        if !cross_machine_enabled() {
            return;
        }
        if self.cross_data_listener_port.is_some() {
            return;
        }
        let port = std::env::var(CROSS_DATA_PORT_ENV)
            .ok()
            .and_then(|p| p.parse().ok())
            .unwrap_or(CROSS_DATA_PORT_DEFAULT);
        let bind: String = std::env::var(CROSS_DATA_BIND_ENV)
            .unwrap_or_else(|_| CROSS_DATA_BIND_DEFAULT.to_string());
        let listener = match tokio::net::TcpListener::bind((bind.as_str(), port)).await {
            Ok(l) => l,
            Err(e) => {
                tracing::warn!(
                    "memory pool: direct-TCP data listener bind failed on {bind}:{port}: {e}"
                );
                return;
            }
        };
        self.cross_data_listener_port = listener.local_addr().ok().map(|a| a.port());
        tracing::info!(
            "memory pool: direct-TCP data listener on port {:?}",
            self.cross_data_listener_port
        );

        let tensor_pool = self.tensor_pool.clone();
        let machine_id = svc.machine_id().unwrap_or_default();
        let session = svc.zenoh_session();
        let clock = svc.clock();
        let shm_provider = self.shm_provider.clone();
        // Auth is read per connection (env lookup), so the daemon needs no
        // state here beyond the option the handshake checks.
        tokio::spawn(accept_cross_data_connections(
            listener,
            cross_data_max_connections(),
            move |mut stream, peer, slot| {
                let (tensor_pool, machine_id, session, clock, shm_provider) = (
                    tensor_pool.clone(),
                    machine_id.clone(),
                    session.clone(),
                    clock.clone(),
                    shm_provider.clone(),
                );
                async move {
                    // Held until the connection is done: it is what counts
                    // the connection towards the listener's cap.
                    let _permit = match admit_fresh_cross_data_conn(
                        &mut stream,
                        CROSS_DATA_FIRST_FRAME_TIMEOUT,
                        slot,
                    )
                    .await
                    {
                        Ok(Some(permit)) => permit,
                        Ok(None) => return,
                        Err(e) => {
                            tracing::warn!(
                                "memory pool: direct-TCP connection from {peer} dropped: {e}"
                            );
                            return;
                        }
                    };
                    loop {
                        match serve_cross_data_frame(
                            &tensor_pool,
                            &machine_id,
                            &session,
                            &clock,
                            shm_provider.as_deref(),
                            &mut stream,
                        )
                        .await
                        {
                            Ok(true) => continue,
                            Ok(false) => break, // clean EOF
                            Err(e) => {
                                tracing::warn!(
                                    "memory pool: direct-TCP data connection closed: {e}"
                                );
                                break;
                            }
                        }
                    }
                }
            },
        ));
    }

    /// Subscribe to this dataflow's extension topic for the cross-machine
    /// messages arriving over zenoh.
    pub fn subscribe_dataflow(&mut self, svc: &mut dyn DaemonServices, dataflow_id: Uuid) {
        // Subscribe to the dataflow memory-pool topic for cross-machine
        // events arriving through Zenoh (WriteMemoryPool, `PeerMessage::Register`,
        // `PeerMessage::RegisterAck`, `PeerMessage::Free`). Declared FIRST, before the node
        // build: the sender's sync register fires from its node startup,
        // and the node build (pip install etc.) can take tens of seconds —
        // a subscription declared after the build makes the register's
        // retries land before any subscriber exists (observed: `PeerMessage::Register`
        // published into the void, ack timeout). The whole
        // declare+receive loop runs OFF the event loop: with a degraded
        // inter-daemon link, declare_subscriber() itself can block, which
        // would otherwise wedge this spawn handler and stall every
        // subsequent event (WriteMemoryPool included) — the sender then
        // hangs on its daemon reply forever. Skipped entirely when the
        // cross-machine data plane is not enabled.
        if cross_machine_enabled() {
            // Two keys: the dataflow-wide broadcast key, and this
            // daemon's own machine key that relayed bulk `Write`s
            // addressed to it are published on (#3689).
            let broadcast_topic = pool_message_topic(&dataflow_id, None);
            let machine_topic =
                pool_message_topic(&dataflow_id, Some(&svc.machine_id().unwrap_or_default()));
            let mp_session = svc.zenoh_session();
            let sink = svc.peer_message_sink();
            let subscriber = tokio::spawn(async move {
                let (Ok(broadcast), Ok(targeted)) = (
                    mp_session.declare_subscriber(&broadcast_topic).await,
                    mp_session.declare_subscriber(&machine_topic).await,
                ) else {
                    tracing::warn!(
                        "memory pool: declare_subscriber({broadcast_topic} / {machine_topic}) \
                         failed; cross-machine pool reads will not see remote writes"
                    );
                    return;
                };
                loop {
                    let sample = tokio::select! {
                        sample = broadcast.recv_async() => sample,
                        sample = targeted.recv_async() => sample,
                    };
                    let Ok(sample) = sample else { break };
                    let bytes = sample.payload().to_bytes();
                    if let Ok(event) =
                        Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(&bytes)
                    {
                        tracing::info!(
                            "memory pool: received inter-daemon event on {}",
                            sample.key_expr()
                        );
                        sink(event).await;
                    }
                }
            });
            // Retain the handle: the loop has no shutdown branch, so an
            // abandoned task would keep the subscriber, its session clone,
            // and its event sender alive for the daemon's lifetime.
            // Aborted in `finish_dataflow` and on the failed-spawn path.
            self.subscribers.insert(
                dataflow_id,
                MemoryPoolSubscriber {
                    handle: subscriber,
                    dataflow_live: Arc::new(AtomicBool::new(true)),
                },
            );
        }
    }

    /// Release this dataflow's pool state when the dataflow finishes.
    pub async fn cleanup_dataflow(&mut self, dataflow_id: Uuid) {
        if let Some(subscriber) = self.subscribers.remove(&dataflow_id) {
            subscriber.shutdown();
        }

        // Drain this dataflow's per-(dataflow, pool) cross-write state:
        // these maps are keyed by a fresh per-dataflow UUID and are never
        // touched again after finish, so without this a long-lived daemon
        // cycling many cross-machine dataflows accumulates one entry per
        // (dataflow, pool) forever. The direct-write lock map and the
        // write-seq counters; the degradation set is drained too (a pool
        // that never recovered would otherwise linger).
        {
            let mut locks = CROSS_POOL_WRITE_LOCKS_ASYNC.lock().await;
            locks.retain(|(df, _), _| *df != dataflow_id);
        }
        {
            // The zenoh-relay write lock is the same fresh per-dataflow
            // UUID key; drain it here too — a relay-path pool whose
            // dataflow ends without an explicit free (e.g. a node crash,
            // so no `PeerMessage::Free` is published) would otherwise leak its entry
            // for the daemon's lifetime (bot review 5301862843).
            let mut locks = CROSS_POOL_WRITE_LOCKS
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            locks.retain(|(df, _), _| *df != dataflow_id);
        }
        // Fail any cross-machine write replies still pending for this
        // dataflow. Without it a node whose write was in flight at finish
        // hangs until the ack-timeout safety net, and a relay entry orphaned
        // by a failover (#3193) would leak for the daemon's lifetime.
        //
        // Must run *before* the `CROSS_WRITE_SEQ` retain below: a spawned
        // write task that fails over concurrently re-keys under the pending
        // guard, and it bumps the per-pool counter only if it found something
        // pending. Draining first therefore makes the re-key a no-op instead
        // of letting it resurrect a counter this function has already cleared
        // — a resurrected counter restarts at 0, mints a relay seq *below* the
        // abandoned one (breaking the monotonicity the write path relies on)
        // and leaks for the daemon's lifetime, since finish runs once.
        let stranded = drain_cross_write_pending(dataflow_id);
        if stranded > 0 {
            tracing::debug!(
                %dataflow_id,
                stranded,
                "failed cross-machine writes still pending at dataflow finish"
            );
        }
        {
            let mut seqs = CROSS_WRITE_SEQ.lock().unwrap_or_else(|e| e.into_inner());
            seqs.retain(|(df, _), _| *df != dataflow_id);
        }
        {
            let mut degraded = CROSS_DIRECT_DEGRADED
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            degraded.retain(|(df, _)| *df != dataflow_id);
        }
        // `cross_data_endpoints` is keyed by the same fresh per-dataflow
        // UUID (register-ack path); drain it here too so a long-lived
        // daemon does not accumulate one `SocketAddr` per (dataflow,
        // pool) forever.
        {
            let mut endpoints = self
                .cross_data_endpoints
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            endpoints.retain(|(df, _), _| *df != dataflow_id);
        }
        // Reclaim this dataflow's pools. `cleanup_dataflow` covers the
        // local pool table; `cleanup_cross_pools` drains the cross-machine
        // table and unlinks the mirror segments among it (#3194).
        //
        // Neither guarantees every local reader is gone: dynamic nodes are
        // excluded from `should_finish` and may outlive the dataflow, and
        // an already-mapped reader survives an unlink but a re-open by
        // name does not. That window is not new — `cleanup_dataflow` has
        // reclaimed ordinary local pool segments at finish since
        // dora-rs/dora#2881; mirrors now behave the same way rather than
        // leaking for the daemon's lifetime.
        let dataflow_str = dataflow_id.to_string();
        self.tensor_pool.cleanup_dataflow(&dataflow_str);
        self.tensor_pool.cleanup_cross_pools(&dataflow_str);
    }
}

/// Encode a [`NodeResponse`] into the opaque reply dora hands back.
pub(crate) fn node_reply(response: &NodeResponse) -> DaemonReply {
    match postcard::to_allocvec(response) {
        Ok(payload) => DaemonReply::ExtensionReply { payload },
        Err(e) => DaemonReply::Result(Err(format!("tensor-pool reply encode failed: {e}"))),
    }
}

#[cfg(test)]
mod mirror_register_tests {
    use super::test_services::{
        FakeServices, enable_cross_machine, isolated_session, linked_sessions,
    };
    use super::*;

    const POOL: &str = "pool_sender_1";

    fn register(size: usize) -> PeerMessage {
        PeerMessage::Register {
            origin_machine_id: "A".to_string(),
            shared_memory_id: POOL.to_string(),
            shmem_name: "dora_test_no_such_sender_segment".to_string(),
            size,
            dtype: "uint8".to_string(),
            shape: vec![size as i64],
            device: "cpu".to_string(),
        }
    }

    /// An over-cap `size` is untrusted remote input that receivers would
    /// trust as the pool size, so it must never reach the extension table.
    // The guard only serializes the env var across tests; holding it over
    // the awaits is the point.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn over_cap_register_stores_no_descriptor() {
        let _env = enable_cross_machine();
        let (mirror_session, origin_session) = linked_sessions().await;
        let (mut svc, mut sink_rx) = FakeServices::with_session("B", mirror_session);
        let mut state = PoolState::new();
        let df = Uuid::new_v4();
        state.subscribe_dataflow(&mut svc, df);
        let origin = origin_session
            .declare_subscriber(pool_message_topic(&df, None))
            .await
            .unwrap();
        // Let the origin's subscription reach the mirror before the one
        // ack is published.
        tokio::time::sleep(std::time::Duration::from_millis(500)).await;

        state
            .handle_pool_peer_message(&mut svc, df, register(MIRROR_SIZE_CAP + 1))
            .await
            .unwrap();
        assert!(
            svc.table.is_empty(),
            "an over-cap register must not store a descriptor"
        );

        // The origin still learns why.
        let sample = tokio::time::timeout(std::time::Duration::from_secs(10), origin.recv_async())
            .await
            .expect("the mirror must answer the register")
            .unwrap();
        let event = Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(
            &sample.payload().to_bytes(),
        )
        .unwrap();
        let InterDaemonEvent::ExtensionMessage { payload, .. } = event.inner else {
            panic!("unexpected event: {:?}", event.inner)
        };
        let ack = postcard::from_bytes(&payload).unwrap();
        let PeerMessage::RegisterAck { ok, error, .. } = ack else {
            panic!("expected a RegisterAck, got {ack:?}")
        };
        assert!(!ok);
        assert!(error.unwrap().contains("1 GiB mirror cap"));
        // Nothing was stored, so the failed task has nothing to roll back.
        assert!(
            sink_rx.try_recv().is_err(),
            "no rollback expected for a descriptor that was never stored"
        );
        state.cleanup_dataflow(df).await;
    }

    /// A register whose mirror cannot be created must not leave its
    /// descriptor behind: the origin gets `ok: false`, records no
    /// cross-machine entry, and so never sends the `Free` that would drop
    /// it.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    #[cfg(target_os = "linux")]
    async fn failed_mirror_rolls_back_its_descriptor() {
        let _env = enable_cross_machine();
        let (mut svc, mut sink_rx) =
            FakeServices::with_session("B", isolated_session(None, None).await);
        let mut state = PoolState::new();
        let df = Uuid::new_v4();
        state.subscribe_dataflow(&mut svc, df);

        // A directory squatting on the mirror's /dev/shm name makes the
        // segment creation fail: it is neither a live mirror nor a stale
        // segment that can be unlinked.
        let mirror = TensorPoolManager::cross_pool_shmem_name("B", &df.to_string(), POOL).unwrap();
        let squatter = std::path::PathBuf::from(format!("/dev/shm/{mirror}"));
        std::fs::create_dir(&squatter).unwrap();
        struct RemoveDir(std::path::PathBuf);
        impl Drop for RemoveDir {
            fn drop(&mut self) {
                let _ = std::fs::remove_dir(&self.0);
            }
        }
        let _squatter = RemoveDir(squatter);

        state
            .handle_pool_peer_message(&mut svc, df, register(4096))
            .await
            .unwrap();
        assert!(
            svc.table.contains_key(&(df, POOL.to_string())),
            "the descriptor is stored before the mirror task runs"
        );

        let event = tokio::time::timeout(std::time::Duration::from_secs(10), sink_rx.recv())
            .await
            .expect("the failed mirror task must post a rollback")
            .expect("sink closed");
        let InterDaemonEvent::ExtensionMessage {
            dataflow_id,
            namespace,
            target_machine,
            payload,
        } = event.inner
        else {
            panic!("unexpected event: {:?}", event.inner)
        };
        // The event loop routes it like any peer message.
        state
            .handle_extension_message(&mut svc, dataflow_id, namespace, target_machine, payload)
            .await
            .unwrap();
        assert!(
            !svc.table.contains_key(&(df, POOL.to_string())),
            "the failed register's descriptor must be dropped"
        );
        assert_eq!(svc.dropped, vec![(df, POOL.to_string())]);
        state.cleanup_dataflow(df).await;
    }
}
