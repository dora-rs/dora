//! Direct-TCP data plane: the mirror-side listener and the origin-side sender.

use super::*;
use std::sync::atomic::{AtomicBool, Ordering};

/// Direct-TCP cross-machine data plane.
///
/// Frame: `[u32 magic][16-byte dataflow UUID][u32 pool_id_len][pool_id]
/// [u64 seq][u64 size][size bytes of tensor data]`. The mirror daemon
/// reads the tensor straight into the mirror segment's data region
/// (zero user-space copies on the receive side); the origin pays a single
/// user-space copy (segment → send buffer). The commit ack travels over
/// zenoh (existing `MemoryPoolWriteAck` machinery) so the origin's
/// pending resolution is unchanged. When `DORA_MEMORY_POOL_AUTH_TOKEN` is
/// set, a token handshake precedes the first frame on every connection
/// (see [`auth_handshake_send`]/[`auth_handshake_verify`]).
pub(crate) const CROSS_DATA_MAGIC: u32 = 0xD0A0_0011;

/// Keeps a mirror mapping alive while the direct-TCP payload is read
/// straight into its data region. Only Send-safe values (plain addresses
/// and the keep-alive `Shmem`) cross the `.await` in
/// [`serve_cross_data_frame`]; the mapping itself is process-wide and
/// thread-agnostic (same pattern as the python extension's `PoolSlot`).
pub(crate) struct DirectMirrorWriter {
    _shmem: shared_memory_extended::Shmem,
    data_addr: usize,
    data_len: usize,
    gen_addr: usize,
    pre: u64,
}

// SAFETY: the wrapper owns the mapping (`_shmem` keeps it alive until
// `finish`/drop) and carries only plain addresses across awaits. Moving
// the wrapper between threads never invalidates the mapping (mmap is
// process-wide); no thread-bound state is involved.
unsafe impl Send for DirectMirrorWriter {}

impl DirectMirrorWriter {
    /// Begin a seqlock write: computes the data region address from the
    /// (already validated) header and takes the odd (in-progress)
    /// generation.
    fn new(shmem: shared_memory_extended::Shmem, data_offset: usize, size: usize) -> Self {
        let shmem_ptr = shmem.as_ptr();
        let gen_addr = unsafe { shmem_ptr.add(96) } as usize;
        let pre = unsafe { seqlock_begin_if_even(gen_addr as *mut u64) };
        Self {
            _shmem: shmem,
            data_addr: unsafe { shmem_ptr.add(data_offset) } as usize,
            data_len: size,
            gen_addr,
            pre,
        }
    }

    /// The mirror's data region, exactly `size` bytes (validated against
    /// the segment length by the caller before construction).
    fn data_slice_mut(&mut self) -> &mut [u8] {
        unsafe { std::slice::from_raw_parts_mut(self.data_addr as *mut u8, self.data_len) }
    }

    /// Complete the seqlock write (even generation).
    fn finish(self) {
        unsafe { seqlock_end(self.gen_addr as *mut u64, self.pre, true) };
    }
}

// NOTE on the failed-write path (no `Drop` rollback here): a payload
// read that fails mid-frame leaves the generation odd (in-progress).
// That is deliberate — readers reject the torn frame (they never see
// half-written data), and the next full write self-heals the segment
// (`seqlock_begin_if_even` finds the odd generation, keeps it, writes
// the full frame, and publishes the even one). Rolling the generation
// back to `pre` instead would *mark the torn bytes as a complete frame*,
// which is worse than blocking. The origin fails fast through
// `MemoryPoolWriteAck { ok: false }` (see `serve_cross_data_frame`).

/// Port for the mirror daemon's direct-TCP data listener. Overridable for
/// deployment (e.g. the rendezvous machine must publish this port to the
/// origin machine on a routed WAN link).
pub(crate) const CROSS_DATA_PORT_ENV: &str = "DORA_MEMORY_POOL_DATA_PORT";
pub(crate) const CROSS_DATA_PORT_DEFAULT: u16 = 7410;
/// Bind address for the direct-TCP data listener. Overridable for
/// deployments where the listener must not (or cannot) sit on every
/// interface — a host with a site firewall that only opens a specific
/// interface, or a shared machine where port 7410 on `0.0.0.0` would
/// collide with a sibling daemon.
pub(crate) const CROSS_DATA_BIND_ENV: &str = "DORA_MEMORY_POOL_DATA_BIND";
pub(crate) const CROSS_DATA_BIND_DEFAULT: &str = "0.0.0.0";
/// Maximum number of concurrent connections the direct-TCP data listener
/// serves. Every connection holds a daemon fd, shared with node sockets,
/// zenoh and shared-memory opens, so without a cap a peer that can reach the
/// port could open connections until the daemon hits `EMFILE` (#4033). An
/// origin keeps one pooled connection per mirror endpoint, plus one per
/// concurrent write in flight, so the default leaves plenty of headroom for
/// legitimate peers. Only an admitted connection counts towards the cap:
/// with an auth token, one that passed the handshake (#4065); connections
/// still waiting for admission are bounded separately, by as many again (see
/// [`accept_cross_data_connections`]). So the listener holds up to
/// `2 * max_connections` fds, 512 at the default, on top of the daemon's
/// other fds; keep that well below `ulimit -n` (1024 by default on Linux)
/// when raising the cap.
/// A connection over the cap is closed. That does not reliably reach the
/// origin as an error: with an auth token, the origin's handshake is
/// rejected and the write falls back to the zenoh relay, but without a
/// token the origin's frame can fit in its send buffer and report success
/// before the close arrives, so that write is lost and fails on its ack
/// timeout. Direct writes therefore fail rather than degrade while the cap
/// is exhausted. Making the origin detect a refusal in the token-less
/// configuration needs an admission reply on every fresh connection, which
/// is a wire change left to a follow-up. Without a token, a peer is also
/// admitted as soon as it sends a byte, so a peer that can reach the port
/// can still fill the cap; set the token wherever the port is reachable by
/// untrusted hosts.
pub(crate) const CROSS_DATA_MAX_CONNECTIONS_ENV: &str = "DORA_MEMORY_POOL_MAX_DATA_CONNECTIONS";
pub(crate) const CROSS_DATA_MAX_CONNECTIONS_DEFAULT: usize = 256;

/// The connection cap from [`CROSS_DATA_MAX_CONNECTIONS_ENV`], or the
/// default when it is unset, unparsable or zero.
pub(crate) fn cross_data_max_connections() -> usize {
    std::env::var(CROSS_DATA_MAX_CONNECTIONS_ENV)
        .ok()
        .and_then(|v| v.parse().ok())
        .filter(|&n| n > 0)
        .unwrap_or(CROSS_DATA_MAX_CONNECTIONS_DEFAULT)
}

/// Accept loop of the direct-TCP data listener: serves each connection with
/// `serve` on its own task, handing it the connection's [`AdmissionSlot`].
///
/// At most `max_connections` connections are served at once, but only an
/// admitted one counts towards that cap: `serve` trades its slot for one of
/// the `max_connections` permits with [`AdmissionSlot::admit`] once the peer
/// has passed the auth handshake (see [`admit_fresh_cross_data_conn`]), and
/// holds the permit until it returns. So a peer without the auth token cannot
/// keep legitimate origins out of the cap by opening connections and staying
/// silent (#4065). Until then a connection holds a pre-admission slot, at
/// most [`CROSS_DATA_MAX_PENDING_PER_PEER`] per peer when a token is set, and
/// `max_connections` in all, so the listener still holds at most
/// `2 * max_connections` fds and tasks (#4033). A connection over either
/// limit is closed at once. Each kind of refusal is logged once per run of
/// refusals, so a peer flooding the port cannot flood the log too.
pub(crate) async fn accept_cross_data_connections<F, Fut>(
    listener: tokio::net::TcpListener,
    max_connections: usize,
    serve: F,
) where
    F: Fn(tokio::net::TcpStream, std::net::SocketAddr, AdmissionSlot) -> Fut,
    Fut: std::future::Future<Output = ()> + Send + 'static,
{
    let pending = Arc::new(tokio::sync::Semaphore::new(max_connections));
    let pending_per_peer = Arc::new(PendingPerPeer::default());
    let cap = Arc::new(ConnectionCap {
        permits: Arc::new(tokio::sync::Semaphore::new(max_connections)),
        max_connections,
        refusing: AtomicBool::new(false),
    });
    let mut refusing = false;
    loop {
        let Ok((stream, peer)) = listener.accept().await else {
            // Transient errors (ECONNABORTED) are fine to retry
            // immediately, but a persistent one (e.g. EMFILE/ENFILE
            // fd exhaustion) would otherwise spin at 100% CPU —
            // bound the retry with a short sleep.
            tokio::time::sleep(std::time::Duration::from_millis(50)).await;
            continue;
        };
        // Without a token, any peer that can reach the port can fill the cap
        // anyway, so a per-peer bound would only refuse an origin's burst of
        // concurrent writes (each opens a fresh connection) and protect
        // nothing.
        let limit_per_peer = cross_data_auth_token().is_some();
        let slot = match pending.clone().try_acquire_owned() {
            Err(_) => Err(format!("{max_connections} in all")),
            Ok(pending) => {
                let peer_slot = if limit_per_peer {
                    pending_per_peer
                        .clone()
                        .enter(peer.ip())
                        .map(Some)
                        .map_err(|full| full.to_string())
                } else {
                    Ok(None)
                };
                peer_slot.map(|peer_slot| AdmissionSlot {
                    _pending: pending,
                    _peer: peer_slot,
                    cap: cap.clone(),
                    peer,
                })
            }
        };
        let slot = match slot {
            Ok(slot) => slot,
            Err(limit) => {
                if !refusing {
                    tracing::warn!(
                        "memory pool: refusing direct-TCP data connections (first from {peer}): \
                         too many waiting for admission ({limit})"
                    );
                    refusing = true;
                }
                // Dropping `stream` closes the connection.
                continue;
            }
        };
        refusing = false;
        tracing::debug!("memory pool: direct-TCP data connection from {peer}");
        tokio::spawn(serve(stream, peer, slot));
    }
}

/// Connections from one peer the data listener lets wait for admission at
/// once, when an auth token is configured. A peer cannot be told apart from
/// a legitimate origin before it has authenticated, so this bounds what one
/// host without the token can hold: without it, a single host opening
/// connections and sending nothing would take every pre-admission slot and
/// lock out every other origin (#4065). Kept small and independent of the
/// cap, so that filling the pre-admission pool takes many peers: with the
/// default cap of 256, 32 distinct addresses. An origin whose burst
/// of concurrent writes, each on a fresh connection, goes over it loses
/// nothing: with a token, a refused connection fails the origin's handshake
/// and that write falls back to the zenoh relay. Counted per address (an
/// IPv4-mapped IPv6 address counts as its IPv4 address); an IPv6 /64 is
/// bounded as well, by [`CROSS_DATA_MAX_PENDING_PER_PREFIX`].
pub(crate) const CROSS_DATA_MAX_PENDING_PER_PEER: usize = 8;

/// Connections from one IPv6 /64 the data listener lets wait for admission
/// at once, when an auth token is configured, on top of
/// [`CROSS_DATA_MAX_PENDING_PER_PEER`] per address. A single IPv6 host
/// usually has a whole /64 to pick source addresses from, so the per-address
/// bound alone would not stop it from filling the pre-admission pool. But
/// a /64 is also a whole LAN, so this bound is larger: a host without the
/// token that sticks to one address leaves its neighbours most of it, and
/// filling the default pool still takes 8 distinct /64s (#4065).
pub(crate) const CROSS_DATA_MAX_PENDING_PER_PREFIX: usize = 4 * CROSS_DATA_MAX_PENDING_PER_PEER;

/// What a connection waiting for admission is counted under (see
/// [`pending_keys`]). An address and a /64 are distinct keys even when the
/// address is the /64's all-zero host, so such a host gets both bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum PendingKey {
    Address(std::net::IpAddr),
    Prefix64(std::net::Ipv6Addr),
}

impl PendingKey {
    pub(crate) fn limit(self) -> usize {
        match self {
            PendingKey::Address(_) => CROSS_DATA_MAX_PENDING_PER_PEER,
            PendingKey::Prefix64(_) => CROSS_DATA_MAX_PENDING_PER_PREFIX,
        }
    }
}

impl std::fmt::Display for PendingKey {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PendingKey::Address(ip) => write!(f, "{} per address, from {ip}", self.limit()),
            PendingKey::Prefix64(prefix) => {
                write!(f, "{} per IPv6 /64, from {prefix}/64", self.limit())
            }
        }
    }
}

/// The keys a connection from `ip` is counted under while it waits for
/// admission: its address (an IPv4-mapped IPv6 address as its IPv4 address)
/// and, for IPv6, its /64.
pub(crate) fn pending_keys(ip: std::net::IpAddr) -> Vec<PendingKey> {
    let ip = match ip {
        std::net::IpAddr::V6(v6) => v6.to_ipv4_mapped().map_or(ip, std::net::IpAddr::V4),
        std::net::IpAddr::V4(_) => ip,
    };
    let mut keys = vec![PendingKey::Address(ip)];
    if let std::net::IpAddr::V6(v6) = ip {
        keys.push(PendingKey::Prefix64(std::net::Ipv6Addr::from(
            u128::from(v6) & !u128::from(u64::MAX),
        )));
    }
    keys
}

/// A data connection's place in the listener before it is admitted (see
/// [`accept_cross_data_connections`]).
pub(crate) struct AdmissionSlot {
    _pending: tokio::sync::OwnedSemaphorePermit,
    _peer: Option<PendingPeerSlot>,
    cap: Arc<ConnectionCap>,
    peer: std::net::SocketAddr,
}

impl AdmissionSlot {
    /// A slot of its own listener with room for `max_connections`, for
    /// tests that drive admission without an accept loop.
    #[cfg(test)]
    pub(crate) fn standalone(peer: std::net::SocketAddr, max_connections: usize) -> Self {
        Self {
            _pending: Arc::new(tokio::sync::Semaphore::new(1))
                .try_acquire_owned()
                .unwrap(),
            _peer: None,
            cap: Arc::new(ConnectionCap {
                permits: Arc::new(tokio::sync::Semaphore::new(max_connections)),
                max_connections,
                refusing: AtomicBool::new(false),
            }),
            peer,
        }
    }

    /// Leaves the pre-admission slot for one of the listener's
    /// `max_connections` permits, or `None` when they are all taken.
    pub(crate) fn admit(self) -> Option<tokio::sync::OwnedSemaphorePermit> {
        let cap = &self.cap;
        let Ok(permit) = cap.permits.clone().try_acquire_owned() else {
            if !cap.refusing.swap(true, Ordering::Relaxed) {
                tracing::warn!(
                    "memory pool: refusing direct-TCP data connections (first from {}): \
                     {} already open; raise {CROSS_DATA_MAX_CONNECTIONS_ENV} if this is expected",
                    self.peer,
                    cap.max_connections,
                );
            }
            return None;
        };
        cap.refusing.store(false, Ordering::Relaxed);
        Some(permit)
    }
}

/// The listener's cap on served connections (see
/// [`accept_cross_data_connections`]).
pub(crate) struct ConnectionCap {
    permits: Arc<tokio::sync::Semaphore>,
    max_connections: usize,
    /// Whether the last admission was refused, to log a run of refusals once.
    refusing: AtomicBool,
}

/// Connections waiting for admission, per peer (see
/// [`CROSS_DATA_MAX_PENDING_PER_PEER`]).
#[derive(Default)]
pub(crate) struct PendingPerPeer {
    counts: std::sync::Mutex<HashMap<PendingKey, usize>>,
}

impl PendingPerPeer {
    /// Counts a connection from `ip` under each of its [`pending_keys`]
    /// until the returned guard drops, or returns the key that already has
    /// the most it may.
    pub(crate) fn enter(
        self: Arc<Self>,
        ip: std::net::IpAddr,
    ) -> Result<PendingPeerSlot, PendingKey> {
        let keys = pending_keys(ip);
        {
            let mut counts = self.counts.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(full) = keys
                .iter()
                .find(|key| counts.get(*key).is_some_and(|&count| count >= key.limit()))
            {
                return Err(*full);
            }
            for key in &keys {
                *counts.entry(*key).or_default() += 1;
            }
        }
        Ok(PendingPeerSlot { peers: self, keys })
    }
}

pub(crate) struct PendingPeerSlot {
    peers: Arc<PendingPerPeer>,
    keys: Vec<PendingKey>,
}

impl Drop for PendingPeerSlot {
    fn drop(&mut self) {
        let mut counts = self.peers.counts.lock().unwrap_or_else(|e| e.into_inner());
        for key in &self.keys {
            if let Some(count) = counts.get_mut(key) {
                *count -= 1;
                if *count == 0 {
                    counts.remove(key);
                }
            }
        }
    }
}

/// Admit a freshly accepted data connection before any frame is served:
/// `Ok(Some(permit))` once its first frame has started, with the permit that
/// counts it towards the listener's cap; `Ok(None)` when the peer closed it,
/// sent nothing within `first_frame_timeout`, or the cap is full; and `Err`
/// when the auth handshake rejected it or the socket failed.
///
/// Auth handshake first, once per connection: a peer without the shared
/// token is dropped before any frame can touch a mirror segment, and before
/// it can take a place in the cap (#4065). The permit is taken between
/// checking the token and accepting it, so an origin refused for want of
/// room sees a rejected handshake and falls back to the zenoh relay. Only
/// when the daemon itself has a token configured (a token-less daemon accepts
/// token-less peers — the handshake is a configured-deployment option, both
/// ends set it or neither does). Without a token the permit is taken once the
/// first frame has started, the earliest point a peer has shown anything.
///
/// The first-frame wait is bounded with or without a token, so a peer that
/// connects and sends nothing cannot hold a listener slot for the full
/// [`CROSS_DATA_IDLE_TIMEOUT`] (#4033).
pub(crate) async fn admit_fresh_cross_data_conn(
    stream: &mut tokio::net::TcpStream,
    first_frame_timeout: std::time::Duration,
    slot: AdmissionSlot,
) -> Result<Option<tokio::sync::OwnedSemaphorePermit>, String> {
    let permit = if cross_data_auth_token().is_some() {
        match auth_gate_then(stream, CROSS_DATA_AUTH_TIMEOUT, || slot.admit()).await? {
            Some(permit) => permit,
            None => return Ok(None),
        }
    } else {
        if !await_next_frame(stream, first_frame_timeout).await? {
            return Ok(None);
        }
        return Ok(slot.admit());
    };
    if !await_next_frame(stream, first_frame_timeout).await? {
        return Ok(None);
    }
    Ok(Some(permit))
}

/// Wait for the next frame on a data connection without consuming it:
/// `Ok(true)` once its first byte has arrived, `Ok(false)` when the origin
/// closed the connection or it sat idle for `idle_timeout`.
///
/// The frame's own read bound starts only after this returns. Starting it
/// while still waiting would open the mirror's window before the origin's,
/// so the mirror would give up on a slow frame first (#3688).
pub(crate) async fn await_next_frame(
    stream: &tokio::net::TcpStream,
    idle_timeout: std::time::Duration,
) -> Result<bool, String> {
    let mut first = [0u8; 1];
    match tokio::time::timeout(idle_timeout, stream.peek(&mut first)).await {
        Ok(Ok(0)) => Ok(false),
        Ok(Ok(_)) => Ok(true),
        Ok(Err(e)) => Err(format!(
            "memory pool: direct-TCP data connection failed: {e}"
        )),
        Err(_) => {
            tracing::debug!("memory pool: closing idle direct-TCP data connection");
            Ok(false)
        }
    }
}

/// Read and serve one direct-TCP data frame: write the payload straight
/// into the mirror segment's data region (under the per-pool lock and
/// seqlock) and publish the zenoh commit ack. Returns `Ok(true)` for the
/// next frame, `Ok(false)` on clean EOF.
pub(crate) async fn serve_cross_data_frame(
    tensor_pool: &TensorPoolManager,
    machine_id: &str,
    session: &zenoh::Session,
    clock: &Arc<HLC>,
    shm_provider: Option<&ShmProvider<PosixShmProviderBackend>>,
    stream: &mut tokio::net::TcpStream,
) -> Result<bool, String> {
    if !await_next_frame(stream, CROSS_DATA_IDLE_TIMEOUT).await? {
        return Ok(false);
    }
    // Bound the whole frame read: a peer that sends a header with a large
    // `size` and then stalls would otherwise hold the per-pool lock and
    // leave the seqlock odd indefinitely, wedging every subsequent write
    // to that pool. On timeout the connection is dropped; the lock guard
    // drops with the cancelled future, and the odd generation marks the
    // frame torn (next write self-heals).
    let frame = match tokio::time::timeout(
        CROSS_DATA_READ_TIMEOUT,
        handle_cross_data_frame(stream, tensor_pool, machine_id),
    )
    .await
    {
        Ok(frame) => frame,
        Err(_) => {
            return Err(
                "memory pool: direct-TCP data connection stalled (frame read timeout)".to_string(),
            );
        }
    };
    match frame {
        Ok(Some((dataflow_id, shared_memory_id, seq))) => {
            // Remote commit ack via zenoh (the origin's pending reply
            // waits on it), addressed to the pool's origin.
            let origin_machine =
                tensor_pool.cross_peer(&dataflow_id.to_string(), &shared_memory_id);
            publish_pool_message(
                session,
                clock,
                &dataflow_id,
                origin_machine.as_deref(),
                &PeerMessage::WriteAck {
                    shared_memory_id,
                    seq,
                    ok: true,
                    error: None,
                },
                shm_provider,
            )
            .await
            .map_err(|e| format!("failed to publish the write ack: {e}"))?;
            Ok(true)
        }
        Ok(None) => Ok(false),
        Err(err) => {
            // The frame's identity is known: fail the origin's pending
            // write fast (mirror could not write the frame — read error,
            // segment missing, bounds violation) instead of making it
            // wait out the commit-ack timeout.
            if let Some((dataflow_id, shared_memory_id, seq)) = err.ack
                && let Err(e) = publish_pool_message(
                    session,
                    clock,
                    &dataflow_id,
                    tensor_pool
                        .cross_peer(&dataflow_id.to_string(), &shared_memory_id)
                        .as_deref(),
                    &PeerMessage::WriteAck {
                        shared_memory_id,
                        seq,
                        ok: false,
                        error: Some(err.message.clone()),
                    },
                    shm_provider,
                )
                .await
            {
                tracing::warn!("memory pool: failed to publish failed-write ack: {e}");
            }
            Err(err.message)
        }
    }
}

/// Frame-level error from [`handle_cross_data_frame`]. Carries the
/// frame's identity `(dataflow id, pool id, seq)` once the header has
/// been parsed, so the caller can publish `MemoryPoolWriteAck { ok: false }`
/// and let the origin fail fast instead of waiting out the commit-ack
/// timeout. Errors before the header is complete carry no ack info.
#[derive(Debug)]
pub(crate) struct CrossFrameError {
    pub(crate) message: String,
    pub(crate) ack: Option<(Uuid, String, u64)>,
}

impl CrossFrameError {
    fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
            ack: None,
        }
    }

    fn with_ack(
        message: impl Into<String>,
        dataflow_id: Uuid,
        shared_memory_id: String,
        seq: u64,
    ) -> Self {
        Self {
            message: message.into(),
            ack: Some((dataflow_id, shared_memory_id, seq)),
        }
    }
}

/// Frame-parse + mirror-write core of the direct-TCP data plane (no zenoh
/// involved), split out for unit testing. Returns the ack info
/// `(dataflow id, pool id, seq)`; `Ok(None)` on clean EOF.
pub(crate) async fn handle_cross_data_frame(
    stream: &mut tokio::net::TcpStream,
    tensor_pool: &TensorPoolManager,
    machine_id: &str,
) -> Result<Option<(Uuid, String, u64)>, CrossFrameError> {
    use tokio::io::AsyncReadExt;

    let mut magic = [0u8; 4];
    match stream.read_exact(&mut magic).await {
        Ok(_) => {}
        Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => return Ok(None),
        Err(e) => return Err(CrossFrameError::new(format!("read magic: {e}"))),
    }
    if u32::from_be_bytes(magic) != CROSS_DATA_MAGIC {
        return Err(CrossFrameError::new(
            "bad frame magic (not a memory-pool data connection?)",
        ));
    }
    let mut df_bytes = [0u8; 16];
    stream
        .read_exact(&mut df_bytes)
        .await
        .map_err(|e| CrossFrameError::new(format!("read dataflow id: {e}")))?;
    let dataflow_id = Uuid::from_bytes(df_bytes);
    let mut pool_len = [0u8; 4];
    stream
        .read_exact(&mut pool_len)
        .await
        .map_err(|e| CrossFrameError::new(format!("read pool id length: {e}")))?;
    let pool_len = u32::from_be_bytes(pool_len) as usize;
    if pool_len > 1024 {
        return Err(CrossFrameError::new(format!(
            "pool id too long ({pool_len} bytes)"
        )));
    }
    let mut pool_bytes = vec![0u8; pool_len];
    stream
        .read_exact(&mut pool_bytes)
        .await
        .map_err(|e| CrossFrameError::new(format!("read pool id: {e}")))?;
    let shared_memory_id =
        String::from_utf8(pool_bytes).map_err(|_| CrossFrameError::new("pool id not UTF-8"))?;
    let mut seq_bytes = [0u8; 8];
    stream
        .read_exact(&mut seq_bytes)
        .await
        .map_err(|e| CrossFrameError::new(format!("read seq: {e}")))?;
    let seq = u64::from_be_bytes(seq_bytes);
    let mut size_bytes = [0u8; 8];
    stream
        .read_exact(&mut size_bytes)
        .await
        .map_err(|e| CrossFrameError::new(format!("read size: {e}")))?;
    let size = u64::from_be_bytes(size_bytes) as usize;

    let dataflow_str = dataflow_id.to_string();
    if !tensor_pool.is_cross(&dataflow_str, &shared_memory_id) {
        return Err(CrossFrameError::with_ack(
            format!("write for a pool without a cross-machine entry: {shared_memory_id}"),
            dataflow_id,
            shared_memory_id.clone(),
            seq,
        ));
    }
    let Some(shmem_name) =
        TensorPoolManager::cross_pool_shmem_name(machine_id, &dataflow_str, &shared_memory_id)
    else {
        return Err(CrossFrameError::with_ack(
            format!("invalid pool id {shared_memory_id}"),
            dataflow_id,
            shared_memory_id.clone(),
            seq,
        ));
    };
    // Serialise concurrent direct writes to the same pool of the same
    // dataflow first (async lock: a std MutexGuard cannot be held across
    // an await), so nothing non-Send crosses this await. Keyed by
    // (dataflow, pool) — a bare pool id would serialize writes to
    // different segments of concurrent dataflows.
    let write_lock = {
        let mut locks = CROSS_POOL_WRITE_LOCKS_ASYNC.lock().await;
        match locks.get(&(dataflow_id, shared_memory_id.clone())) {
            Some(lock) => lock.clone(),
            None => {
                let lock = std::sync::Arc::new(tokio::sync::Mutex::new(()));
                locks.insert((dataflow_id, shared_memory_id.clone()), lock.clone());
                lock
            }
        }
    };
    let _guard = write_lock.lock().await;
    // Open + validate the mirror (all sync, no awaits while raw pointers
    // are live), then read the payload straight into the data region
    // under the seqlock — zero user-space copies on this side. The open
    // lives inside a block so the `Shmem` local (with its drop flag) is
    // consumed before the read await.
    let mut writer = {
        let shmem = ShmemConf::new().os_id(&shmem_name).open().map_err(|e| {
            CrossFrameError::with_ack(
                format!("cannot open mirror {shmem_name}: {e}"),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            )
        })?;
        let shmem_ptr = shmem.as_ptr();
        let magic8 = unsafe { std::slice::from_raw_parts(shmem_ptr, 8) };
        if magic8 != DORADMA_MAGIC {
            return Err(CrossFrameError::with_ack(
                format!("{shared_memory_id} header magic mismatch"),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            ));
        }
        // The frame `size` must equal the registered pool size recorded
        // in the mirror header: a short frame would otherwise publish an
        // even generation over a truncated tensor that readers accept as
        // complete (the segment-length bound alone cannot catch it, since
        // the segment is created at the registered size + header).
        let Some(registered_size) = read_registered_size(shmem_ptr, shmem.len()) else {
            return Err(CrossFrameError::with_ack(
                format!("{shared_memory_id} header JSON length exceeds segment"),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            ));
        };
        if size != registered_size {
            return Err(CrossFrameError::with_ack(
                format!(
                    "{shared_memory_id} frame size {size} != registered pool size {registered_size}"
                ),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            ));
        }
        let data_offset = unsafe { read_header_u64(shmem_ptr.add(16)) } as usize;
        // Checked add: `size` is wire-controlled (u64 read straight off
        // the socket), so `data_offset + size` can wrap to a small value
        // and pass the bounds check — then a `size`-byte slice would be
        // constructed past the mapping (UB; a remote-triggerable abort in
        // debug builds). Reject the overflow explicitly.
        let Some(end) = data_offset.checked_add(size) else {
            return Err(CrossFrameError::with_ack(
                format!("{shared_memory_id} data_offset {data_offset} + {size} overflows usize"),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            ));
        };
        if end > shmem.len() {
            return Err(CrossFrameError::with_ack(
                format!(
                    "{shared_memory_id} data_offset {data_offset} + {size} exceeds shmem size {}",
                    shmem.len()
                ),
                dataflow_id,
                shared_memory_id.clone(),
                seq,
            ));
        }
        DirectMirrorWriter::new(shmem, data_offset, size)
    };
    let dst = writer.data_slice_mut();
    if let Err(e) = stream.read_exact(dst).await {
        // The writer drops without `finish`: the seqlock generation stays
        // odd (in-progress) — readers reject the torn frame and the next
        // full write self-heals (see the NOTE on `DirectMirrorWriter`).
        // The ack info lets the caller fail the origin's pending write
        // instead of stranding it for the timeout.
        return Err(CrossFrameError::with_ack(
            format!("read payload: {e}"),
            dataflow_id,
            shared_memory_id,
            seq,
        ));
    }
    writer.finish();
    Ok(Some((dataflow_id, shared_memory_id, seq)))
}

/// Whether a pooled direct-TCP data connection can still carry a frame.
///
/// The mirror never writes on a data connection after the auth handshake,
/// so a socket that has become readable means the peer closed (EOF) or
/// reset it: typically the mirror's `CROSS_DATA_IDLE_TIMEOUT` firing on a
/// connection that sat idle between writes, or a mirror daemon restart.
/// Writing a frame that fits in the send buffer into such a half-closed
/// socket still succeeds locally, so reusing it loses the frame without an
/// error, nothing falls back to the relay, and the node's write waits out
/// the whole ack timeout.
fn pooled_conn_is_open(stream: &tokio::net::TcpStream) -> bool {
    let mut probe = [0u8; 1];
    // `WouldBlock` is the only answer from a live, quiet connection: `Ok(0)`
    // is EOF, `Ok(_)` is bytes the protocol never sends, `Err(_)` is a reset.
    matches!(
        stream.try_read(&mut probe),
        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock
    )
}

/// Pooled direct-TCP data connections (origin side), keyed by the peer's
/// data listener, each with when it last carried a frame.
pub(crate) type CrossDataConns = Arc<
    std::sync::Mutex<HashMap<std::net::SocketAddr, (tokio::net::TcpStream, tokio::time::Instant)>>,
>;

/// Send one direct-TCP data frame to a peer's data listener (origin side).
/// Reuses a persistent connection per endpoint; a dead connection is
/// dropped and re-established lazily. The connection is taken out of the
/// map while in flight (a std `MutexGuard` cannot be held across an
/// `.await`), so concurrent writers to the same endpoint serialize on the
/// map lock instead — fine for the turn-based benchmark cadence. When
/// auth is configured, a freshly connected socket performs the token
/// handshake before the first frame.
///
/// The whole attempt — connect, handshake and frame send — must finish by
/// `deadline` (see [`cross_transfer_budget`]). One deadline rather than a
/// bound per step: separately bounded steps add up, and an attempt that
/// outlives the node's write would keep streaming a payload nobody waits
/// for, or leave too little of the ack window for the relay (#3688). A
/// connection abandoned mid-frame is dropped, never pooled.
pub(crate) async fn send_cross_data_frame(
    conns: &CrossDataConns,
    endpoint: std::net::SocketAddr,
    dataflow_id: Uuid,
    shared_memory_id: &str,
    seq: u64,
    data: &[u8],
    deadline: tokio::time::Instant,
) -> Result<(), String> {
    use tokio::io::AsyncWriteExt;

    // The guard is a temporary: it must be dropped before the connect
    // await below (a std MutexGuard is not Send across awaits).
    let pooled = conns
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .remove(&endpoint)
        // Stop reusing a connection well before the mirror's idle bound
        // closes it: a FIN still in flight when the reuse check runs would
        // otherwise swallow a small frame without an error.
        .filter(|(stream, last_used)| {
            last_used.elapsed() < CROSS_DATA_IDLE_TIMEOUT / 2 && pooled_conn_is_open(stream)
        })
        .map(|(stream, _)| stream);
    let token = cross_data_auth_token();
    if let Some(token) = &token {
        // Before connecting: an unusable token would only open a connection
        // to drop it unused, which the mirror can report as nothing but an
        // early EOF (#4336).
        check_auth_token_len(token)?;
    }
    let past_deadline = || format!("direct write to {endpoint} did not finish within its deadline");
    let mut stream = match pooled {
        Some(stream) => stream,
        None => tokio::time::timeout_at(deadline, async {
            let mut stream = tokio::time::timeout(
                std::time::Duration::from_secs(5),
                tokio::net::TcpStream::connect(endpoint),
            )
            .await
            .map_err(|_| format!("connect timeout to {endpoint}"))?
            .map_err(|e| format!("connect to {endpoint} failed: {e}"))?;
            // Auth handshake on fresh connections only. A rejected
            // handshake is an error on this side too — the caller
            // degrades to the zenoh relay.
            if let Some(token) = &token {
                auth_handshake_send(&mut stream, token)
                    .await
                    .map_err(|e| format!("auth handshake to {endpoint} failed: {e}"))?;
            }
            Ok::<_, String>(stream)
        })
        .await
        .map_err(|_| past_deadline())??,
    };
    // Header only: the payload goes out in its own `write_all` below, so
    // reserving `data.len()` here would allocate a tensor-sized buffer per
    // frame that is never written to.
    let mut buf = Vec::with_capacity(4 + 16 + 4 + shared_memory_id.len() + 8 + 8);
    buf.extend_from_slice(&CROSS_DATA_MAGIC.to_be_bytes());
    buf.extend_from_slice(dataflow_id.as_bytes());
    buf.extend_from_slice(&(shared_memory_id.len() as u32).to_be_bytes());
    buf.extend_from_slice(shared_memory_id.as_bytes());
    buf.extend_from_slice(&seq.to_be_bytes());
    buf.extend_from_slice(&(data.len() as u64).to_be_bytes());
    let sent = tokio::time::timeout_at(deadline, async {
        stream.write_all(&buf).await?;
        stream.write_all(data).await?;
        stream.flush().await
    })
    .await;
    match sent {
        Ok(Ok(())) => {}
        // A failed write leaves a dead connection — it is dropped here (not
        // re-inserted) so the next write reconnects.
        Ok(Err(e)) => return Err(format!("direct write to {endpoint} failed: {e}")),
        Err(_) => {
            // Abort the abandoned frame with a reset rather than a FIN. A FIN
            // would let the mirror keep writing the frame's in-flight tail
            // into the segment — under the direct plane's lock, not the
            // relay's — while the caller relays the same write, so the two
            // could interleave into one "stable" frame. On a reset the
            // mirror's read fails at once and the frame is marked torn.
            if let Err(e) = stream.set_zero_linger() {
                tracing::warn!(
                    "memory pool: failed to reset abandoned direct write to {endpoint}: {e}"
                );
            }
            return Err(past_deadline());
        }
    }
    conns
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .insert(endpoint, (stream, tokio::time::Instant::now()));
    Ok(())
}
