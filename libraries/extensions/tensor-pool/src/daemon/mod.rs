//! The daemon half of this transport.
//!
//! It reaches the daemon only through [`DaemonServices`] — seven
//! capabilities, no access to daemon state. Split by plane so each piece is
//! reviewable on its own:
//!
//! | module | what it owns |
//! |---|---|
//! | [`auth`] | shared-token handshake for the direct-TCP plane |
//! | [`mirror`] | DORADMA header, seqlock, `/dev/shm` mirror segments |
//! | [`data_plane`] | direct-TCP listener and sender |
//! | [`control`] | zenoh control events and pending-ack registries |
//! | [`state`] | the state the daemon holds on this extension's behalf |
//! | [`handlers`] | decoding and servicing node and peer messages |
//! | [`services`] | what the extension needs *from* the daemon |

/// Opt-in switch for the whole cross-machine memory-pool data plane.
/// Off by default: no mirror segments, no direct-TCP listener, no
/// `PeerMessage::Register`/`NodeRequest::RegisterCrossMachine` processing. Deployments that
/// enable it must set the same value on every participating daemon.
pub(crate) const CROSS_MACHINE_ENV: &str = "DORA_MEMORY_POOL_CROSS_MACHINE";

pub(crate) fn cross_machine_enabled() -> bool {
    matches!(
        std::env::var(CROSS_MACHINE_ENV).as_deref(),
        Ok("1") | Ok("true") | Ok("TRUE") | Ok("yes")
    )
}

mod auth;
mod control;
mod data_plane;
mod handlers;
mod mirror;
mod services;
mod state;
#[cfg(test)]
mod test_services {
    //! An in-memory [`DaemonServices`] for driving the daemon half in tests.

    use super::*;

    /// Records what the extension stores and drops, and hands everything posted
    /// through the [`PeerMessageSink`] to the test, which plays the event loop.
    pub(crate) struct FakeServices {
        pub machine_id: String,
        pub session: zenoh::Session,
        pub clock: Arc<HLC>,
        pub table: HashMap<(Uuid, String), Vec<u8>>,
        pub dropped: Vec<(Uuid, String)>,
        /// What [`DaemonServices::resolve_machine`] answers for every machine.
        pub resolved: Option<std::net::SocketAddr>,
        pub sink_tx: tokio::sync::mpsc::UnboundedSender<Timestamped<InterDaemonEvent>>,
    }

    /// The receiving end of a [`FakeServices`] sink.
    pub(crate) type SinkReceiver =
        tokio::sync::mpsc::UnboundedReceiver<Timestamped<InterDaemonEvent>>;

    impl FakeServices {
        /// A daemon on `machine_id` that uses the given zenoh session. Returns
        /// the receiving end of the sink.
        pub fn with_session(machine_id: &str, session: zenoh::Session) -> (Self, SinkReceiver) {
            let (sink_tx, sink_rx) = tokio::sync::mpsc::unbounded_channel();
            let services = Self {
                machine_id: machine_id.to_string(),
                session,
                clock: Arc::new(HLC::default()),
                table: HashMap::new(),
                dropped: Vec::new(),
                resolved: None,
                sink_tx,
            };
            (services, sink_rx)
        }
    }

    impl DaemonServices for FakeServices {
        fn machine_id(&self) -> Option<String> {
            Some(self.machine_id.clone())
        }

        fn zenoh_session(&self) -> zenoh::Session {
            self.session.clone()
        }

        fn clock(&self) -> Arc<HLC> {
            self.clock.clone()
        }

        fn extension_store(
            &mut self,
            dataflow_id: Uuid,
            namespace: &str,
            key: &str,
            value: Vec<u8>,
            _owner: &str,
        ) -> Result<(), String> {
            assert_eq!(namespace, NAMESPACE);
            self.table.insert((dataflow_id, key.to_string()), value);
            Ok(())
        }

        fn extension_drop_notify(&mut self, dataflow_id: Uuid, namespace: &str, key: &str) {
            assert_eq!(namespace, NAMESPACE);
            self.table.remove(&(dataflow_id, key.to_string()));
            self.dropped.push((dataflow_id, key.to_string()));
        }

        fn resolve_machine(&self, _machine_id: String) -> BoxFuture<Option<std::net::SocketAddr>> {
            let resolved = self.resolved;
            Box::pin(async move { resolved })
        }

        fn peer_message_sink(&self) -> PeerMessageSink {
            let tx = self.sink_tx.clone();
            Arc::new(move |event| {
                let _ = tx.send(event);
                Box::pin(async {}) as BoxFuture<()>
            })
        }
    }

    /// A zenoh session that never scouts, listens only on `listen` and dials
    /// only `connect` (IPv4 loopback ports), so a test can neither reach nor be
    /// reached by any other zenoh instance on the host.
    pub(crate) async fn isolated_session(
        listen: Option<u16>,
        connect: Option<u16>,
    ) -> zenoh::Session {
        let endpoints = |port: Option<u16>| match port {
            Some(port) => format!(r#"{{ peer: ["tcp/127.0.0.1:{port}"] }}"#),
            None => "{ peer: [] }".to_string(),
        };
        let mut cfg = zenoh::Config::default();
        for (key, value) in [
            ("scouting/multicast/enabled", "false".to_string()),
            ("scouting/gossip/enabled", "false".to_string()),
            ("listen/endpoints", endpoints(listen)),
            ("connect/endpoints", endpoints(connect)),
        ] {
            cfg.insert_json5(key, &value).unwrap();
        }
        zenoh::open(cfg).await.unwrap()
    }

    /// Two sessions linked over loopback TCP. Pool messages are published with
    /// `Locality::Remote`, so a test that observes them needs a second session.
    pub(crate) async fn linked_sessions() -> (zenoh::Session, zenoh::Session) {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let listening = isolated_session(Some(port), None).await;
        let dialing = isolated_session(None, Some(port)).await;
        (listening, dialing)
    }

    /// Serializes tests that enable the cross-machine opt-in through the
    /// process-wide environment.
    static CROSS_MACHINE_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// Turn the cross-machine data plane on for the calling test. The data
    /// listener binds an ephemeral loopback port so parallel tests never fight
    /// over the default one. Held for the whole test.
    pub(crate) fn enable_cross_machine() -> std::sync::MutexGuard<'static, ()> {
        let guard = CROSS_MACHINE_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        // NOT SOUND, known test-only gap: `set_var` races with a `getenv`
        // of *any* variable on another thread, and tests that do not take
        // `CROSS_MACHINE_ENV_LOCK` read the environment concurrently
        // (`zenoh::open`, the auth token lookup, the data-listener
        // settings). The lock only orders the tests that set these against
        // each other. The real fix is to pass the cross-machine settings
        // into the extension instead of reading them from the
        // environment; the `DORA_MEMORY_POOL_AUTH_TOKEN` tests in this
        // file share the same gap.
        unsafe {
            std::env::set_var(CROSS_MACHINE_ENV, "1");
            std::env::set_var(CROSS_DATA_PORT_ENV, "0");
            std::env::set_var(CROSS_DATA_BIND_ENV, "127.0.0.1");
        }
        guard
    }
}

pub use services::{BoxFuture, DaemonServices, PeerMessageSink};
pub use state::PoolState;

pub(crate) use auth::*;
pub(crate) use control::*;
pub(crate) use data_plane::*;
pub(crate) use mirror::*;
pub(crate) use state::MemoryPoolSubscriber;

// Shared imports for the submodules below (each does `use super::*`).
pub(crate) use crate::TensorPoolManager;
pub(crate) use crate::protocol::{NAMESPACE, NodeRequest, NodeResponse, PeerMessage};
pub(crate) use dora_core::topics::dataflow_extension_topic;
pub(crate) use dora_core::uhlc::HLC;
pub(crate) use dora_message::{
    DataflowId, daemon_to_daemon::InterDaemonEvent, daemon_to_node::DaemonReply, id::NodeId,
    metadata::MetadataParameters, node_to_daemon::Timestamped,
};
pub(crate) use eyre::eyre;
pub(crate) use shared_memory_extended::ShmemConf;
pub(crate) use std::collections::{HashMap, HashSet};
pub(crate) use std::sync::Arc;
pub(crate) use std::sync::atomic::{self, AtomicBool};
pub(crate) use tokio::sync::oneshot;
pub(crate) use uuid::Uuid;
pub(crate) use zenoh::Wait;
pub(crate) use zenoh::bytes::ZBytes;
pub(crate) use zenoh::qos::CongestionControl;
pub(crate) use zenoh::sample::Locality;
pub(crate) use zenoh::shm::{PosixShmProviderBackend, ShmProvider, ShmProviderBuilder};

/// How long a cross-machine register waits for the mirror's acknowledgement
/// before retrying. The remote's subscription is established in parallel with
/// dataflow startup, so the first publish can precede it.
pub(crate) const CROSS_REGISTER_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(5);

#[cfg(test)]
mod cross_pool_write_tests {
    use super::*;

    /// Serializes tests that mutate the process-wide
    /// `DORA_MEMORY_POOL_AUTH_TOKEN` env var. Rust tests run on parallel
    /// threads; the auth-handshake tests key off that env on both the
    /// send and verify sides, so a parallel `set_var` would flip the
    /// handshake contract out from under them mid-flight.
    static CROSS_DATA_AUTH_ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// Panic-safe cleanup: unlink the test mirror from /dev/shm even when
    /// an assertion fails mid-test (a leaked segment would pollute the
    /// bench host's zero-residue checks).
    #[cfg(target_os = "linux")]
    struct ShmemCleanup(String);

    #[cfg(target_os = "linux")]
    impl Drop for ShmemCleanup {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(format!("/dev/shm/{}", self.0));
        }
    }

    /// Orphan sweep removes only segments under this machine's id prefix;
    /// segments of other machines (sibling daemons on the same host) and
    /// local (un-prefixed) pool segments survive.
    #[test]
    #[cfg(target_os = "linux")]
    fn orphan_sweep_only_touches_own_machine_prefix() {
        let dir = "/dev/shm";
        let df = Uuid::new_v4();
        // "orphanB" prefix isolates this test from the other cross-pool
        // tests, which run in parallel and use segments under dora_pool_B_.
        let own = format!("dora_pool_orphanB_{df}_node_0");
        let sibling = format!("dora_pool_orphanC_{df}_node_0");
        // A sibling machine whose id merely *starts with* ours: the bare
        // `dora_pool_orphanB_` prefix matches it, the dataflow-uuid check
        // must not.
        let prefixed_sibling = format!("dora_pool_orphanB_2_{df}_node_0");
        let local = format!("dora_pool_{df}_node_0");
        for name in [&own, &sibling, &prefixed_sibling, &local] {
            std::fs::write(format!("{dir}/{name}"), vec![0u8; 64]).unwrap();
        }

        let removed = cleanup_orphan_mirrors("orphanB");

        assert_eq!(removed, 1);
        assert!(!std::path::Path::new(&format!("{dir}/{own}")).exists());
        for survivor in [&sibling, &prefixed_sibling, &local] {
            assert!(
                std::path::Path::new(&format!("{dir}/{survivor}")).exists(),
                "`{survivor}` must survive the orphanB sweep"
            );
            // test hygiene
            let _ = std::fs::remove_file(format!("{dir}/{survivor}"));
        }
    }

    /// `finish_dataflow` must unlink the mirror segments this daemon
    /// created for the finishing dataflow (dora-rs/dora#3194) — an
    /// explicit `FreePool` never arrives when the dataflow ends by node
    /// crash, `dora stop`, or abort — and must leave alone both the
    /// origin-side entry (which owns no segment) and another dataflow's
    /// still-live mirrors.
    #[test]
    #[cfg(target_os = "linux")]
    fn finish_unlinks_own_mirrors_only() {
        let finishing = Uuid::new_v4().to_string();
        let other = Uuid::new_v4().to_string();

        let name = |dataflow_id: &str, pool_id: &str| {
            TensorPoolManager::cross_pool_shmem_name("finishB", dataflow_id, pool_id).unwrap()
        };
        // (dataflow, pool, is a mirror this daemon created, survives finish)
        let fixture = [
            (&finishing, "pool_node_0", true, false),
            (&finishing, "pool_node_1", true, false),
            // Origin-side entry of the finishing dataflow: no segment of
            // its own, so the sender's live local pool must survive.
            (&finishing, "pool_sender_0", false, true),
            // Mirror of a dataflow that is still running.
            (&other, "pool_node_0", true, true),
        ];

        let tensor_pool = TensorPoolManager::new();
        let mut cleanup = Vec::new();
        for (dataflow_id, pool_id, is_mirror, _) in fixture {
            let shmem_name = name(dataflow_id, pool_id);
            std::fs::write(format!("/dev/shm/{shmem_name}"), vec![0u8; 4096]).unwrap();
            cleanup.push(ShmemCleanup(shmem_name.clone()));
            tensor_pool.register_cross_pool(
                dataflow_id.to_string(),
                pool_id.to_string(),
                "A".to_string(),
                is_mirror.then_some(shmem_name),
            );
        }

        assert_eq!(tensor_pool.cleanup_cross_pools(&finishing), 2);

        for (dataflow_id, pool_id, _, survives) in fixture {
            let path = format!("/dev/shm/{}", name(dataflow_id, pool_id));
            assert_eq!(
                std::path::Path::new(&path).exists(),
                survives,
                "{pool_id} of {dataflow_id}"
            );
        }
    }

    /// The explicit free paths (`PeerMessage::Free`, `NodeRequest::Free`)
    /// unlink only the mirror segment the entry recorded (#4241). On the
    /// origin daemon the re-derived name is the sender node's own live,
    /// auto-named local segment, and a `Free` for a pool with no
    /// cross-machine entry may name a purely local pool of this daemon:
    /// both must survive.
    #[test]
    #[cfg(target_os = "linux")]
    fn free_unlinks_only_the_recorded_mirror() {
        let dataflow_id = Uuid::new_v4().to_string();
        // Machine-qualified names in the shape both the Python transport's
        // auto-named local segments and the mirrors use.
        let name = |pool_id: &str| {
            TensorPoolManager::cross_pool_shmem_name("relB", &dataflow_id, pool_id).unwrap()
        };
        let tensor_pool = TensorPoolManager::new();
        let mut cleanup = Vec::new();
        for pool_id in ["pool_sender_0", "pool_local_0", "pool_mirror_0"] {
            let shmem_name = name(pool_id);
            std::fs::write(format!("/dev/shm/{shmem_name}"), vec![0u8; 4096]).unwrap();
            cleanup.push(ShmemCleanup(shmem_name));
        }
        // Origin side: no segment of its own.
        tensor_pool.register_cross_pool(
            dataflow_id.clone(),
            "pool_sender_0".into(),
            "target".into(),
            None,
        );
        tensor_pool.register_cross_pool(
            dataflow_id.clone(),
            "pool_mirror_0".into(),
            "origin".into(),
            Some(name("pool_mirror_0")),
        );
        let exists =
            |pool_id: &str| std::path::Path::new(&format!("/dev/shm/{}", name(pool_id))).exists();

        let origin = release_cross_pool_entry(&tensor_pool, &dataflow_id, "pool_sender_0");
        assert_eq!(
            origin.map(|entry| entry.peer_machine).as_deref(),
            Some("target")
        );
        assert!(
            exists("pool_sender_0"),
            "the sender's live segment must survive"
        );

        assert_eq!(
            release_cross_pool_entry(&tensor_pool, &dataflow_id, "pool_local_0"),
            None
        );
        assert!(
            exists("pool_local_0"),
            "a pool with no cross entry must survive"
        );

        let mirror = release_cross_pool_entry(&tensor_pool, &dataflow_id, "pool_mirror_0");
        assert_eq!(
            mirror.map(|entry| entry.peer_machine).as_deref(),
            Some("origin")
        );
        assert!(!exists("pool_mirror_0"), "the recorded mirror is unlinked");
        assert!(!tensor_pool.is_cross(&dataflow_id, "pool_mirror_0"));
    }

    /// A stale mirror segment (leftover from a killed daemon that never
    /// ran shutdown cleanup) must be replaced on re-register instead of
    /// failing with EEXIST.
    #[test]
    #[cfg(target_os = "linux")]
    fn stale_mirror_is_replaced_on_register() {
        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 4096;
        let shmem_name =
            TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                .unwrap();
        // Simulate the leftover: a plain file under the mirror's name.
        std::fs::write(format!("/dev/shm/{shmem_name}"), vec![0u8; 512]).unwrap();
        let _cleanup = ShmemCleanup(shmem_name.clone());

        create_cross_pool_shmem(
            &dataflow_id,
            "B",
            pool_id,
            SIZE,
            "int64",
            &[512],
            "cpu",
            None,
        )
        .unwrap();

        // The recreated segment must be a valid DORADMA mirror.
        let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
        let magic = unsafe { std::slice::from_raw_parts(shmem.as_ptr(), 8) };
        assert_eq!(magic, DORADMA_MAGIC);
    }

    #[test]
    #[cfg(target_os = "linux")] // /dev/shm 段名（mirror 创建/校验）仅 Linux 有效
    fn mirror_json_records_receiver_device() {
        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 4096;
        for device in ["cpu", "cuda:0"] {
            let shmem_name =
                TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                    .unwrap();
            let _cleanup = ShmemCleanup(shmem_name.clone());
            create_cross_pool_shmem(
                &dataflow_id,
                "B",
                pool_id,
                SIZE,
                "int64",
                &[512],
                device,
                None,
            )
            .unwrap();
            let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
            let json_len = unsafe { read_header_u64(shmem.as_ptr().add(8)) } as usize;
            let json_bytes = unsafe {
                std::slice::from_raw_parts(shmem.as_ptr().add(DORADMA_HEADER_SIZE), json_len)
            };
            let json = String::from_utf8(json_bytes.to_vec()).unwrap();
            assert!(
                json.contains(&format!("\"pinned_type\":\"{device}\"")),
                "mirror json {json} must record receiver device {device}"
            );
            std::fs::remove_file(format!("/dev/shm/{shmem_name}")).unwrap();
        }
    }

    /// Concurrent writers to the same mirror must not interleave bytes:
    /// after every round the data region holds one writer's complete
    /// pattern, never a mixture. Without the per-pool lock, overlapping
    /// memcpys of distinct fill bytes interleave and the final frame
    /// passes the seqlock (even generation) with mixed bytes.
    #[test]
    #[cfg(target_os = "linux")]
    fn concurrent_mirror_writes_never_interleave_bytes() {
        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 4 * 1024 * 1024;
        create_cross_pool_shmem(
            &dataflow_id,
            "B",
            pool_id,
            SIZE,
            "int64",
            &[8192],
            "cpu",
            None,
        )
        .unwrap();
        let shmem_name =
            TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                .unwrap();
        let _cleanup = ShmemCleanup(shmem_name.clone());
        let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
        // data_offset comes from the header (json_len varies), not a constant.
        let data_offset = unsafe { read_header_u64(shmem.as_ptr().add(16)) as usize };

        // Writers with distinct fill bytes race the same mirror.
        // Patterns are allocated once and reused across rounds.
        const WRITERS: u8 = 8;
        let patterns: Vec<Vec<u8>> = (0..WRITERS).map(|w| vec![w; SIZE]).collect();
        for round in 0..200 {
            std::thread::scope(|scope| {
                for pattern in patterns.iter() {
                    let pattern = pattern.as_slice();
                    scope.spawn(move || {
                        write_cross_pool_data(&dataflow_id, "B", pool_id, pattern, SIZE);
                    });
                }
            });
            // The data region must hold exactly one writer's full pattern.
            let first = unsafe { *shmem.as_ptr().add(data_offset) };
            let data = unsafe { std::slice::from_raw_parts(shmem.as_ptr().add(data_offset), SIZE) };
            assert!(
                data.iter().all(|b| *b == first),
                "round {round}: interleaved bytes in mirror data"
            );
            // Seqlock: generation is even (complete) after the round.
            let generation =
                unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
            assert_eq!(
                generation % 2,
                0,
                "round {round}: odd generation after write"
            );
        }
    }

    /// The write-commit ack resolves only the seq-matched pending reply.
    ///
    /// The same-host cross-daemon smoke test reads via the `direct ==
    /// true` path and bypasses the `PeerMessage::Write`/`PeerMessage::WriteAck`
    /// machinery entirely (only the manual two-host runs exercise it), so
    /// this test pins the ack semantics directly: a stale ack (a previous
    /// write's seq) must not resolve anything, the seq-matched ack
    /// resolves exactly its own pending reply, and a failed mirror write
    /// surfaces as an error reply.
    #[test]
    fn write_ack_resolves_only_seq_matched_pending_reply() {
        use tokio::sync::oneshot;

        let df = Uuid::new_v4();
        let pool = "pool_sender_node_1".to_string();

        // Two in-flight writes to the same pool: seq 1 then seq 2.
        let (tx1, mut rx1) = oneshot::channel();
        let (tx2, mut rx2) = oneshot::channel();
        {
            let mut pending = CROSS_WRITE_PENDING
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            pending.insert((df, pool.clone(), 1), tx1);
            pending.insert((df, pool.clone(), 2), tx2);
        }

        // A stale ack (a previous write's seq) resolves nothing.
        assert!(!resolve_cross_write_ack(df, pool.clone(), 0, true, None));
        assert!(matches!(
            rx1.try_recv(),
            Err(oneshot::error::TryRecvError::Empty)
        ));
        assert!(matches!(
            rx2.try_recv(),
            Err(oneshot::error::TryRecvError::Empty)
        ));

        // The seq-matched ack resolves exactly its own pending reply.
        assert!(resolve_cross_write_ack(df, pool.clone(), 1, true, None));
        match rx1.try_recv() {
            Ok(DaemonReply::Result(Ok(()))) => {}
            other => panic!("seq-1 ack resolved the wrong reply: {other:?}"),
        }
        // seq 2 is untouched by the seq-1 ack.
        assert!(matches!(
            rx2.try_recv(),
            Err(oneshot::error::TryRecvError::Empty)
        ));

        // A failed mirror write surfaces as an error reply.
        assert!(resolve_cross_write_ack(
            df,
            pool.clone(),
            2,
            false,
            Some("mirror segment missing".to_string()),
        ));
        match rx2.try_recv() {
            Ok(DaemonReply::Result(Err(e))) => {
                assert!(e.contains("mirror segment missing"));
            }
            other => panic!("failed write must resolve to an error reply: {other:?}"),
        }
    }

    #[tokio::test]
    async fn write_lock_is_dataflow_scoped() {
        let df1 = Uuid::new_v4();
        let df2 = Uuid::new_v4();
        let pool = "pool_sender_node_1".to_string();
        let mut locks = CROSS_POOL_WRITE_LOCKS_ASYNC.lock().await;
        let mut entry = |df, pool: &str| {
            locks
                .entry((df, pool.to_string()))
                .or_insert_with(|| std::sync::Arc::new(tokio::sync::Mutex::new(())))
                .clone()
        };
        // Same pool id in two dataflows → distinct locks (concurrent
        // dataflows never serialize on each other's segments).
        let l1 = entry(df1, &pool);
        let l2 = entry(df2, &pool);
        assert!(!std::sync::Arc::ptr_eq(&l1, &l2));
        // Same dataflow, same pool → the same lock (writes to one segment
        // stay serialized).
        assert!(std::sync::Arc::ptr_eq(&l1, &entry(df1, &pool)));
        // Same dataflow, different pool → distinct locks.
        assert!(!std::sync::Arc::ptr_eq(
            &l1,
            &entry(df1, "pool_sender_node_2")
        ));
    }

    /// The direct-TCP fallback warns exactly once per pool: repeated
    /// failures while degraded stay silent, and recovery is reported once.
    ///
    /// A broken link is the steady state for the zenoh fallback — a
    /// per-frame warn would flood the daemon log for the whole outage.
    #[test]
    fn direct_fallback_warns_once_per_pool_and_reports_recovery() {
        let df = Uuid::new_v4();
        let pool = "pool_sender_node_1".to_string();

        // First failure: newly degraded, the caller warns.
        assert!(note_direct_degraded(df, &pool));
        // Further failures while degraded: silent.
        assert!(!note_direct_degraded(df, &pool));
        assert!(!note_direct_degraded(df, &pool));
        // Recovery: was degraded, the caller logs it once.
        assert!(note_direct_recovered(df, &pool));
        // Recovery without being degraded: nothing to report.
        assert!(!note_direct_recovered(df, &pool));

        // Pools are tracked independently.
        assert!(note_direct_degraded(df, "pool_sender_node_2"));
        assert!(!note_direct_degraded(df, "pool_sender_node_2"));
        assert!(note_direct_recovered(df, "pool_sender_node_2"));
        // A fresh dataflow never collides (keyed by UUID).
        assert!(note_direct_degraded(Uuid::new_v4(), &pool));
    }

    /// Build a direct-TCP frame header (magic + dataflow + pool + seq +
    /// size) with no payload bytes.
    #[cfg(target_os = "linux")]
    fn build_frame_header(dataflow_id: Uuid, pool_id: &str, seq: u64, size: u64) -> Vec<u8> {
        let mut frame = Vec::new();
        frame.extend_from_slice(&CROSS_DATA_MAGIC.to_be_bytes());
        frame.extend_from_slice(dataflow_id.as_bytes());
        let pool_bytes = pool_id.as_bytes();
        frame.extend_from_slice(&(pool_bytes.len() as u32).to_be_bytes());
        frame.extend_from_slice(pool_bytes);
        frame.extend_from_slice(&seq.to_be_bytes());
        frame.extend_from_slice(&size.to_be_bytes());
        frame
    }

    /// A wire-controlled `size` near `u64::MAX` must be rejected, not
    /// wrap `data_offset + size` past the bounds check (which would
    /// construct a `size`-byte slice past the mapping — UB, and a
    /// remote-triggerable abort in debug builds).
    #[tokio::test]
    #[cfg(target_os = "linux")]
    async fn wire_size_overflow_is_rejected_not_aborted() {
        use tokio::io::AsyncWriteExt;

        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 64 * 1024;
        create_cross_pool_shmem(
            &dataflow_id,
            "B",
            pool_id,
            SIZE,
            "int64",
            &[8192],
            "cpu",
            None,
        )
        .unwrap();
        let shmem_name =
            TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                .unwrap();
        let _cleanup = ShmemCleanup(shmem_name.clone());
        let tensor_pool = TensorPoolManager::new();
        tensor_pool.register_cross_pool(
            dataflow_id.to_string(),
            pool_id.to_string(),
            "A".to_string(),
            Some(shmem_name.clone()),
        );

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            handle_cross_data_frame(&mut stream, &tensor_pool, "B").await
        });

        // data_offset + u64::MAX wraps to a small value without the
        // checked add — the frame must be rejected with the ack info.
        let frame = build_frame_header(dataflow_id, pool_id, 1, u64::MAX);
        let mut client = tokio::net::TcpStream::connect(addr).await.unwrap();
        client.write_all(&frame).await.unwrap();

        let err = server.await.unwrap().unwrap_err();
        assert!(
            err.ack == Some((dataflow_id, pool_id.to_string(), 1)),
            "overflow rejection must carry the ack info: {err:?}"
        );
        // Rejection can come from the registered-size check (newer,
        // fires first: u64::MAX != registered size) or the checked-add
        // overflow guard — either way the wire-controlled size is
        // refused without aborting.
        assert!(
            err.message.contains("overflow") || err.message.contains("registered pool size"),
            "expected size rejection, got: {}",
            err.message
        );
        // The mirror's seqlock generation is untouched: no writer began,
        // so it stays at the initial odd (in-progress) value 1.
        let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
        let generation = unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
        assert_eq!(
            generation, 1,
            "generation must be untouched (no write began)"
        );
    }

    /// The direct-TCP serve layer fails the origin fast on a bad frame:
    /// `serve_cross_data_frame` publishes `MemoryPoolWriteAck { ok: false }`
    /// over zenoh when the frame's identity is parsed but the write cannot
    /// proceed. This closes the last untested half of the standing
    /// non-blocker — the codec round-trip covers the happy path, this
    /// covers the error path's zenoh ack publish (only the true two-host
    /// transfer remains manual).
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    #[cfg(target_os = "linux")]
    async fn serve_error_publishes_failed_write_ack() {
        use tokio::io::AsyncWriteExt;

        let (mirror_session, origin_session) = hermetic_zenoh_pair().await;

        // Mirror pool the frame will target.
        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 64 * 1024;
        create_cross_pool_shmem(
            &dataflow_id,
            "B",
            pool_id,
            SIZE,
            "int64",
            &[8192],
            "cpu",
            None,
        )
        .unwrap();
        let shmem_name =
            TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                .unwrap();
        let _cleanup = ShmemCleanup(shmem_name.clone());
        let tensor_pool = TensorPoolManager::new();
        tensor_pool.register_cross_pool(
            dataflow_id.to_string(),
            pool_id.to_string(),
            "A".to_string(),
            Some(shmem_name.clone()),
        );

        // Data listener served by the mirror session's process context.
        let data_listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let data_addr = data_listener.local_addr().unwrap();
        let clock = Arc::new(HLC::default());
        let serve = tokio::spawn(async move {
            let (mut stream, _) = data_listener.accept().await.unwrap();
            serve_cross_data_frame(
                &tensor_pool,
                "B",
                &mirror_session,
                &clock,
                None,
                &mut stream,
            )
            .await
        });

        // Origin-side subscriber on the memory-pool topic (the daemon's
        // per-dataflow loop in miniature).
        let topic = dataflow_extension_topic(&dataflow_id, NAMESPACE);
        let subscriber = origin_session.declare_subscriber(&topic).await.unwrap();
        // The serve layer publishes the failed-write ack exactly once
        // (event-driven, no retry — fine in production, where the
        // subscription is established long before any write). Give the
        // subscription interest time to propagate to the mirror session,
        // or the single ack put would be dropped into the void.
        tokio::time::sleep(std::time::Duration::from_millis(300)).await;

        // A bad frame (size near u64::MAX → checked-add rejection) with a
        // parsed identity: the serve layer must publish ok=false.
        let mut client = tokio::net::TcpStream::connect(data_addr).await.unwrap();
        let frame = build_frame_header(dataflow_id, pool_id, 1, u64::MAX);
        client.write_all(&frame).await.unwrap();

        let serve_result = serve.await.unwrap();
        assert!(serve_result.is_err(), "serve must report the frame error");

        // The origin receives the failed-write ack with matching identity.
        let mut ack_received = false;
        for _ in 0..10 {
            match tokio::time::timeout(std::time::Duration::from_secs(2), subscriber.recv_async())
                .await
            {
                Ok(Ok(sample)) => {
                    let bytes = sample.payload().to_bytes();
                    let event =
                        Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(&bytes)
                            .unwrap();
                    match event.inner {
                        InterDaemonEvent::ExtensionMessage {
                            dataflow_id: df,
                            namespace,
                            target_machine,
                            payload,
                        } => {
                            assert_eq!(namespace, NAMESPACE);
                            let PeerMessage::WriteAck {
                                shared_memory_id,
                                seq,
                                ok,
                                error,
                            } = postcard::from_bytes(&payload).unwrap()
                            else {
                                panic!("expected a WriteAck")
                            };
                            assert_eq!(df, dataflow_id);
                            assert_eq!(shared_memory_id, pool_id);
                            assert_eq!(seq, 1);
                            assert!(!ok, "failed write must ack ok=false");
                            assert_eq!(target_machine.as_deref(), Some("A"));
                            assert!(
                                error.is_some()
                                    && (error.as_deref().unwrap().contains("overflow")
                                        || error
                                            .as_deref()
                                            .unwrap()
                                            .contains("registered pool size")),
                                "failed write ack must carry the error: {error:?}"
                            );
                            ack_received = true;
                        }
                        other => panic!("unexpected event: {other:?}"),
                    }
                }
                Ok(Err(e)) => panic!("subscriber closed: {e}"),
                Err(_) => {} // interest not yet propagated; keep waiting
            }
            if ack_received {
                break;
            }
        }
        assert!(ack_received, "failed-write ack never arrived over zenoh");
    }

    /// Hermetic zenoh pair over loopback TCP: the mirror listens, the
    /// origin dials, no scouting — so a test can neither touch nor be
    /// touched by other zenoh instances on the host. Two sessions because
    /// pool messages are published with `Locality::Remote`: a same-session
    /// subscriber would never receive its own put.
    async fn hermetic_zenoh_pair() -> (zenoh::Session, zenoh::Session) {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let mut mirror_cfg = zenoh::Config::default();
        let mut origin_cfg = zenoh::Config::default();
        for cfg in [&mut mirror_cfg, &mut origin_cfg] {
            cfg.insert_json5("scouting/multicast/enabled", "false")
                .unwrap();
            cfg.insert_json5("scouting/gossip/enabled", "false")
                .unwrap();
        }
        mirror_cfg
            .insert_json5(
                "listen/endpoints",
                &format!(r#"{{ peer: ["tcp/127.0.0.1:{port}"] }}"#),
            )
            .unwrap();
        mirror_cfg
            .insert_json5("listen/exit_on_failure", "false")
            .unwrap();
        origin_cfg
            .insert_json5(
                "connect/endpoints",
                &format!(r#"{{ peer: ["tcp/127.0.0.1:{port}"] }}"#),
            )
            .unwrap();
        let mirror_session = zenoh::open(mirror_cfg).await.unwrap();
        let origin_session = zenoh::open(origin_cfg).await.unwrap();
        (mirror_session, origin_session)
    }

    /// A relayed bulk `Write` addressed to the mirror goes on the
    /// mirror's own machine key, so a daemon listening only on the
    /// dataflow's broadcast key never receives the payload (#3689).
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn relayed_write_is_routed_to_the_mirror_only() {
        let (mirror_session, origin_session) = hermetic_zenoh_pair().await;
        let df = Uuid::new_v4();
        let mirror = mirror_session
            .declare_subscriber(pool_message_topic(&df, Some("B")))
            .await
            .unwrap();
        let bystander = mirror_session
            .declare_subscriber(pool_message_topic(&df, None))
            .await
            .unwrap();

        // Retry the put until it arrives: the subscriber interest must
        // propagate to the origin session over the fresh link first.
        let clock = Arc::new(HLC::default());
        let mut received = None;
        for _ in 0..10 {
            publish_pool_message(
                &origin_session,
                &clock,
                &df,
                Some("B"),
                &PeerMessage::Write {
                    shared_memory_id: "pool_node_0".to_string(),
                    tensor_data: vec![7; 1024],
                    size: 1024,
                    seq: 1,
                },
                None,
            )
            .await
            .unwrap();
            if let Ok(Ok(sample)) =
                tokio::time::timeout(std::time::Duration::from_secs(2), mirror.recv_async()).await
            {
                received = Some(sample);
                break;
            }
        }
        let sample = received.expect("relayed write never reached the mirror's key");
        let event = Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(
            &sample.payload().to_bytes(),
        )
        .unwrap();
        let InterDaemonEvent::ExtensionMessage { target_machine, .. } = event.inner else {
            panic!("unexpected event: {:?}", event.inner)
        };
        assert_eq!(target_machine.as_deref(), Some("B"));
        assert!(
            bystander.try_recv().unwrap().is_none(),
            "a relayed write must not reach daemons on the broadcast key"
        );
    }

    /// Machine-addressed pool messages get a per-machine key below the
    /// broadcast key (#3689); the machine chunk is injective and never carries a
    /// key separator or zenoh wildcard.
    #[test]
    fn pool_message_topic_is_per_machine_for_targeted_messages() {
        let df = Uuid::new_v4();
        let broadcast = pool_message_topic(&df, None);
        assert_eq!(broadcast, dataflow_extension_topic(&df, NAMESPACE));
        assert_eq!(
            pool_message_topic(&df, Some("gpu-box.1")),
            format!("{broadcast}/machine/gpu-box.1")
        );
        assert_eq!(
            pool_message_topic(&df, Some("a/*$#?_b")),
            format!("{broadcast}/machine/a_2f_2a_24_23_3f_5fb")
        );
        assert_eq!(
            pool_message_topic(&df, Some("")),
            format!("{broadcast}/machine/_")
        );
        // `_` is escaped too, so an id that spells an escape stays distinct.
        assert_ne!(
            pool_message_topic(&df, Some("a_2f")),
            pool_message_topic(&df, Some("a/"))
        );
        for machine in ["a/*$#?_b", "", "x y", "ü"] {
            let topic = pool_message_topic(&df, Some(machine));
            assert!(
                zenoh::key_expr::KeyExpr::try_from(topic.clone()).is_ok(),
                "{topic} must be a valid zenoh key"
            );
        }
    }

    /// A payload read that fails mid-frame (TCP drop) leaves the seqlock
    /// generation odd — readers reject the torn frame and never see
    /// half-written bytes; the next full write self-heals — and the
    /// error carries the ack info so the origin fails fast instead of
    /// waiting out the commit-ack timeout.
    #[tokio::test]
    #[cfg(target_os = "linux")]
    async fn payload_read_failure_stays_odd_and_carries_ack() {
        use tokio::io::AsyncWriteExt;

        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        const SIZE: usize = 64 * 1024;
        create_cross_pool_shmem(
            &dataflow_id,
            "B",
            pool_id,
            SIZE,
            "int64",
            &[8192],
            "cpu",
            None,
        )
        .unwrap();
        let shmem_name =
            TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                .unwrap();
        let _cleanup = ShmemCleanup(shmem_name.clone());
        let tensor_pool = TensorPoolManager::new();
        tensor_pool.register_cross_pool(
            dataflow_id.to_string(),
            pool_id.to_string(),
            "A".to_string(),
            Some(shmem_name.clone()),
        );

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let tensor_pool_1 = tensor_pool.clone();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            handle_cross_data_frame(&mut stream, &tensor_pool_1, "B").await
        });
        let mut client = tokio::net::TcpStream::connect(addr).await.unwrap();

        // Frame 1: a full, valid write — the generation advances to an
        // even baseline (2) that the failure must leave odd-on-top-of.
        let mut frame1 = build_frame_header(dataflow_id, pool_id, 1, SIZE as u64);
        frame1.extend(std::iter::repeat_n(7u8, SIZE));
        client.write_all(&frame1).await.unwrap();
        let ack1 = server.await.unwrap().unwrap().unwrap();
        assert_eq!(ack1.2, 1);
        let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
        let generation = unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
        assert_eq!(
            generation, 2,
            "frame 1 must complete the write (even gen 2)"
        );

        // Frame 2: header + half the payload, then the connection drops —
        // the read fails mid-frame.
        let listener2 = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr2 = listener2.local_addr().unwrap();
        let tensor_pool_2 = tensor_pool.clone();
        let server2 = tokio::spawn(async move {
            let (mut stream, _) = listener2.accept().await.unwrap();
            handle_cross_data_frame(&mut stream, &tensor_pool_2, "B").await
        });
        let mut client2 = tokio::net::TcpStream::connect(addr2).await.unwrap();
        let mut frame2 = build_frame_header(dataflow_id, pool_id, 2, SIZE as u64);
        frame2.extend(std::iter::repeat_n(9u8, SIZE / 2));
        client2.write_all(&frame2).await.unwrap();
        // Drop the connection: the mirror's read_exact fails with EOF.
        drop(client2);

        let err = server2.await.unwrap().unwrap_err();
        assert!(
            err.ack == Some((dataflow_id, pool_id.to_string(), 2)),
            "mid-frame read failure must carry the ack info: {err:?}"
        );
        assert!(err.message.contains("read payload"), "got: {}", err.message);

        // The generation stays odd (in-progress) — the fail-safe: readers
        // reject the torn frame rather than reading half-written bytes.
        let generation = unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
        assert_eq!(generation, 3, "generation must stay odd on the torn frame");
        // A subsequent full write self-heals: begin keeps the odd
        // generation, writes the frame, and publishes the even one.
        let listener3 = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr3 = listener3.local_addr().unwrap();
        let tensor_pool_3 = tensor_pool.clone();
        let server3 = tokio::spawn(async move {
            let (mut stream, _) = listener3.accept().await.unwrap();
            handle_cross_data_frame(&mut stream, &tensor_pool_3, "B").await
        });
        let mut client3 = tokio::net::TcpStream::connect(addr3).await.unwrap();
        let mut frame3 = build_frame_header(dataflow_id, pool_id, 3, SIZE as u64);
        frame3.extend(std::iter::repeat_n(11u8, SIZE));
        client3.write_all(&frame3).await.unwrap();
        let ack3 = server3.await.unwrap().unwrap().unwrap();
        assert_eq!(ack3.2, 3);
        let generation = unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
        assert_eq!(
            generation, 4,
            "the next full write must self-heal to an even generation"
        );
        let data_offset = unsafe { read_header_u64(shmem.as_ptr().add(16)) } as usize;
        let data = unsafe { std::slice::from_raw_parts(shmem.as_ptr().add(data_offset), SIZE) };
        assert!(
            data.iter().all(|b| *b == 11),
            "self-healed frame must be fully visible"
        );
    }

    /// The zenoh ack publish itself: the mirror-side publish helper over a
    /// real zenoh transport (loopback TCP), received and deserialized by
    /// the origin-side subscriber, resolving the seq-matched pending reply.
    ///
    /// `write_ack_resolves_only_seq_matched_pending_reply` pins the
    /// resolver in isolation; this test covers the publish → transport →
    /// subscribe → deserialize chain that feeds it — the last uncovered
    /// link of the commit protocol (only the true two-host transfer still
    /// needs manual runs). Two sessions are required because the mirror
    /// publishes with `Locality::Remote`: a same-session subscriber would
    /// never receive its own put.
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn zenoh_ack_publish_resolves_pending_reply() {
        let (mirror_session, origin_session) = hermetic_zenoh_pair().await;

        let df = Uuid::new_v4();
        let pool = "pool_sender_node_1".to_string();
        let seq = 7u64;
        let topic = dataflow_extension_topic(&df, NAMESPACE);

        // Origin-side subscriber, mirroring the daemon's per-dataflow loop.
        let subscriber = origin_session.declare_subscriber(&topic).await.unwrap();

        // The write this ack commits is pending its reply.
        let (tx, rx) = tokio::sync::oneshot::channel();
        CROSS_WRITE_PENDING
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert((df, pool.clone(), seq), tx);

        // Mirror-side publish through the production helper. Retry the put
        // until the ack arrives: the subscriber interest must propagate to
        // the mirror session over the fresh link, and a put that precedes
        // the interest is dropped (Block congestion control never drops, so
        // retries converge).
        let clock = Arc::new(HLC::default());
        let mut ack_received = false;
        for _ in 0..10 {
            publish_pool_message(
                &mirror_session,
                &clock,
                &df,
                None,
                &PeerMessage::WriteAck {
                    shared_memory_id: pool.clone(),
                    seq,
                    ok: true,
                    error: None,
                },
                None,
            )
            .await
            .unwrap();
            match tokio::time::timeout(std::time::Duration::from_secs(2), subscriber.recv_async())
                .await
            {
                Ok(Ok(sample)) => {
                    // Deserialize with the production method and resolve.
                    let bytes = sample.payload().to_bytes();
                    let event =
                        Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(&bytes)
                            .unwrap();
                    match event.inner {
                        InterDaemonEvent::ExtensionMessage {
                            dataflow_id,
                            namespace,
                            payload,
                            ..
                        } => {
                            assert_eq!(namespace, NAMESPACE);
                            let PeerMessage::WriteAck {
                                shared_memory_id,
                                seq: ack_seq,
                                ok,
                                error,
                            } = postcard::from_bytes(&payload).unwrap()
                            else {
                                panic!("expected a WriteAck")
                            };
                            assert_eq!(dataflow_id, df);
                            assert_eq!(shared_memory_id, pool);
                            assert_eq!(ack_seq, seq);
                            assert!(ok);
                            assert!(error.is_none());
                            assert!(resolve_cross_write_ack(
                                dataflow_id,
                                shared_memory_id,
                                ack_seq,
                                ok,
                                error,
                            ));
                        }
                        other => panic!("unexpected event on memory-pool topic: {other:?}"),
                    }
                    ack_received = true;
                }
                Ok(Err(e)) => panic!("memory-pool subscriber closed: {e}"),
                Err(_) => {} // interest not yet propagated; put again
            }
            if ack_received {
                break;
            }
        }
        assert!(ack_received, "ack never arrived over the zenoh link");

        // The pending write's reply is resolved by the zenoh-delivered ack.
        match rx.await {
            Ok(DaemonReply::Result(Ok(()))) => {}
            other => panic!("pending reply not resolved by the zenoh ack: {other:?}"),
        }
    }

    /// A pooled direct-TCP connection the mirror has since closed (its
    /// read timeout fires on a connection idle between writes, or the
    /// mirror daemon restarted) must not be reused: a small frame written
    /// into the half-closed socket "succeeds" locally and is lost, leaving
    /// the node's write to time out. The next send has to reconnect.
    // The env guard is held across the awaits on purpose, keeping the
    // token-less contract stable for the whole exchange (see the auth test).
    #[allow(clippy::await_holding_lock)]
    #[tokio::test]
    async fn direct_tcp_send_reconnects_after_peer_closed_pooled_conn() {
        use tokio::io::AsyncReadExt;

        // Token-less contract; see `direct_tcp_frame_round_trip_writes_mirror`.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let conns = Arc::new(std::sync::Mutex::new(HashMap::new()));
        let dataflow_id = Uuid::new_v4();
        let pool_id = "pool_node_0";
        let payload = [7u8; 64];
        // Frame layout: magic, dataflow id, id length, pool id, seq, size, data.
        let seq_at = 4 + 16 + 4 + pool_id.len();
        let frame_len = seq_at + 8 + 8 + payload.len();

        // First frame: the peer reads it whole, then closes the connection
        // the way the mirror does once it has been idle too long.
        send_cross_data_frame(
            &conns,
            addr,
            dataflow_id,
            pool_id,
            1,
            &payload,
            tokio::time::Instant::now() + CROSS_DATA_READ_TIMEOUT,
        )
        .await
        .unwrap();
        let (mut first, _) = listener.accept().await.unwrap();
        let mut frame = vec![0u8; frame_len];
        first.read_exact(&mut frame).await.unwrap();
        drop(first);
        // Let the FIN reach the origin's socket.
        tokio::time::sleep(std::time::Duration::from_millis(200)).await;

        // Second frame: must go out on a fresh connection and arrive.
        send_cross_data_frame(
            &conns,
            addr,
            dataflow_id,
            pool_id,
            2,
            &payload,
            tokio::time::Instant::now() + CROSS_DATA_READ_TIMEOUT,
        )
        .await
        .unwrap();
        let (mut second, _) =
            tokio::time::timeout(std::time::Duration::from_secs(5), listener.accept())
                .await
                .expect("the stale pooled connection was reused instead of reconnecting")
                .unwrap();
        second.read_exact(&mut frame).await.unwrap();
        assert_eq!(
            u64::from_be_bytes(frame[seq_at..seq_at + 8].try_into().unwrap()),
            2,
            "the second frame must arrive on the new connection"
        );
    }

    /// The direct-TCP data-plane codec: a frame sent via
    /// `send_cross_data_frame` over a loopback connection is parsed by
    /// `handle_cross_data_frame` and written straight into the mirror
    /// segment — payload bytes land in the data region under the seqlock,
    /// and the returned ack info matches (dataflow, pool, seq). This is
    /// the new steady-state cross-machine write path, which the same-host
    /// smoke (direct == true) bypasses entirely.
    #[test]
    #[cfg(target_os = "linux")]
    fn direct_tcp_frame_round_trip_writes_mirror() {
        // This test exercises the token-less contract (both ends skip the
        // handshake when no token is configured). Serialize against the
        // auth test's env mutation and clear the variable defensively so
        // a token in the developer's shell cannot flip this test into
        // handshake mode mid-flight.
        //
        // SAFETY (env mutation in tests): `CROSS_DATA_AUTH_ENV_LOCK`
        // serializes every test that reads or writes this variable; the
        // guard runs on this test's own thread and is never awaited on.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
        struct TokenEnvGuard;
        impl Drop for TokenEnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _token_guard = TokenEnvGuard;

        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async {
            let dataflow_id = Uuid::new_v4();
            let pool_id = "pool_node_0";
            const SIZE: usize = 64 * 1024;
            create_cross_pool_shmem(
                &dataflow_id,
                "B",
                pool_id,
                SIZE,
                "int64",
                &[8192],
                "cpu",
                None,
            )
            .unwrap();
            let shmem_name =
                TensorPoolManager::cross_pool_shmem_name("B", &dataflow_id.to_string(), pool_id)
                    .unwrap();
            let _cleanup = ShmemCleanup(shmem_name.clone());
            let tensor_pool = TensorPoolManager::new();
            tensor_pool.register_cross_pool(
                dataflow_id.to_string(),
                pool_id.to_string(),
                "A".to_string(),
                Some(shmem_name.clone()),
            );

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let server = tokio::spawn(async move {
                let (mut stream, _) = listener.accept().await.unwrap();
                handle_cross_data_frame(&mut stream, &tensor_pool, "B").await
            });
            let payload: Vec<u8> = (0..SIZE).map(|i| (i % 251) as u8).collect();
            let conns = Arc::new(std::sync::Mutex::new(HashMap::new()));
            send_cross_data_frame(
                &conns,
                addr,
                dataflow_id,
                pool_id,
                42,
                &payload,
                tokio::time::Instant::now() + CROSS_DATA_READ_TIMEOUT,
            )
            .await
            .unwrap();
            let ack_info = server.await.unwrap().unwrap().unwrap();
            assert_eq!(ack_info.0, dataflow_id);
            assert_eq!(ack_info.1, pool_id);
            assert_eq!(ack_info.2, 42);

            let shmem = ShmemConf::new().os_id(&shmem_name).open().unwrap();
            let data_offset = unsafe { read_header_u64(shmem.as_ptr().add(16)) } as usize;
            let data = unsafe { std::slice::from_raw_parts(shmem.as_ptr().add(data_offset), SIZE) };
            assert_eq!(
                data,
                payload.as_slice(),
                "mirror data region must equal the payload"
            );
            // Seqlock: generation is even (complete) after the write.
            let generation =
                unsafe { std::ptr::read_volatile(shmem.as_ptr().add(96) as *const u64) };
            assert_eq!(generation % 2, 0, "odd generation after write");
        });
    }

    /// Run `send_cross_data_frame` against a peer that accepts the
    /// connection and then never reads or answers, with a short deadline.
    /// Returns the error and how long the send took.
    fn send_to_silent_peer(payload_len: usize) -> (String, std::time::Duration) {
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async {
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            // Accept and hold the connection without ever reading, so the
            // socket buffers fill (or the handshake reply never comes).
            let server = tokio::spawn(async move {
                let (stream, _) = listener.accept().await.unwrap();
                tokio::time::sleep(std::time::Duration::from_secs(30)).await;
                drop(stream);
            });
            let payload = vec![0u8; payload_len];
            let conns = Arc::new(std::sync::Mutex::new(HashMap::new()));
            let started = std::time::Instant::now();
            let err = send_cross_data_frame(
                &conns,
                addr,
                Uuid::new_v4(),
                "pool_node_0",
                1,
                &payload,
                tokio::time::Instant::now() + std::time::Duration::from_millis(300),
            )
            .await
            .unwrap_err();
            let elapsed = started.elapsed();
            assert!(
                conns.lock().unwrap().is_empty(),
                "an abandoned connection must not be reused"
            );
            server.abort();
            (err, elapsed)
        })
    }

    /// The origin's direct-TCP send is bounded (#3688): a mirror that
    /// accepts the connection but stops reading must fail the send
    /// instead of leaving the task streaming forever, and the stalled
    /// mid-frame connection must not be pooled for reuse.
    #[test]
    fn direct_tcp_send_times_out_on_stalled_peer() {
        // Token-less contract, see `direct_tcp_frame_round_trip_writes_mirror`.
        // SAFETY (env mutation in tests): serialized by `CROSS_DATA_AUTH_ENV_LOCK`.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
        // Far larger than any loopback socket buffer pair.
        let (err, elapsed) = send_to_silent_peer(32 * 1024 * 1024);
        assert!(err.contains("deadline"), "unexpected error: {err}");
        assert!(
            elapsed < std::time::Duration::from_secs(10),
            "send was not bounded by its deadline"
        );
    }

    /// A direct send abandoned at its deadline is aborted with a reset, not
    /// a FIN: on a FIN the mirror would keep writing the frame's in-flight
    /// tail into the segment while the same write is relayed.
    #[test]
    fn direct_tcp_send_resets_an_abandoned_frame() {
        // SAFETY (env mutation in tests): serialized by `CROSS_DATA_AUTH_ENV_LOCK`.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        runtime.block_on(async {
            use tokio::io::AsyncReadExt;

            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            let addr = listener.local_addr().unwrap();
            let conns = Arc::new(std::sync::Mutex::new(HashMap::new()));
            let payload = vec![0u8; 32 * 1024 * 1024];
            let send = send_cross_data_frame(
                &conns,
                addr,
                Uuid::new_v4(),
                "pool_node_0",
                1,
                &payload,
                tokio::time::Instant::now() + std::time::Duration::from_millis(300),
            );
            // The peer stops reading, so the send stalls until its deadline.
            let (mut peer, ()) =
                tokio::join!(async { listener.accept().await.unwrap().0 }, async {
                    assert!(send.await.is_err())
                },);
            let mut buf = vec![0u8; 1 << 20];
            let err = loop {
                match peer.read(&mut buf).await {
                    Ok(0) => panic!("abandoned frame ended in a FIN, not a reset"),
                    Ok(_) => continue,
                    Err(e) => break e,
                }
            };
            assert_eq!(err.kind(), std::io::ErrorKind::ConnectionReset);
        });
    }

    /// The mirror waits for a frame under the idle bound and only then
    /// starts the frame's read bound; the wait never consumes frame bytes.
    #[tokio::test]
    async fn await_next_frame_splits_idle_from_frame_timing() {
        use tokio::io::AsyncWriteExt;

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let mut origin = tokio::net::TcpStream::connect(addr).await.unwrap();
        let (mirror, _) = listener.accept().await.unwrap();
        let short = std::time::Duration::from_millis(100);

        // Nothing arrives within the idle bound: the connection is closed.
        assert!(!await_next_frame(&mirror, short).await.unwrap());

        // A frame that starts late, but within the idle bound, is waited
        // for and left unread for the frame reader.
        let late = tokio::spawn(async move {
            tokio::time::sleep(std::time::Duration::from_millis(150)).await;
            origin
                .write_all(&CROSS_DATA_MAGIC.to_be_bytes())
                .await
                .unwrap();
            origin
        });
        assert!(
            await_next_frame(&mirror, std::time::Duration::from_secs(5))
                .await
                .unwrap()
        );
        let mut magic = [0u8; 4];
        assert_eq!(mirror.peek(&mut magic).await.unwrap(), 4);
        assert_eq!(u32::from_be_bytes(magic), CROSS_DATA_MAGIC);

        // The origin closing the connection ends the wait.
        drop(late.await.unwrap());
        let mut drained = [0u8; 4];
        mirror.try_read(&mut drained).unwrap();
        assert!(
            !await_next_frame(&mirror, std::time::Duration::from_secs(5))
                .await
                .unwrap()
        );
    }

    /// The deadline covers the auth handshake too, not just the frame
    /// send: separately bounded steps added up past the ack timeout, so a
    /// stalled handshake still left a late relay (#3688).
    #[test]
    fn direct_tcp_send_deadline_covers_stalled_handshake() {
        // SAFETY (env mutation in tests): serialized by `CROSS_DATA_AUTH_ENV_LOCK`.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::set_var("DORA_MEMORY_POOL_AUTH_TOKEN", "test-token") };
        struct TokenEnvGuard;
        impl Drop for TokenEnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _token_guard = TokenEnvGuard;
        // A tiny frame: only the unanswered handshake can stall the send.
        let (err, elapsed) = send_to_silent_peer(64);
        assert!(err.contains("deadline"), "unexpected error: {err}");
        assert!(
            elapsed < std::time::Duration::from_secs(10),
            "handshake was not bounded by the send deadline"
        );
    }

    /// The timeout bounds scale with the frame size and keep the ordering
    /// the #3688 fix relies on: the ack window outlasts the direct attempt,
    /// the direct attempt never outlasts the mirror's frame read window, and
    /// a small frame whose ack is lost fails within a minute.
    #[test]
    fn cross_write_timeouts_scale_with_frame_size() {
        for size in [0, 64 * 1024, 4 << 20, 64 << 20, 1 << 30, usize::MAX] {
            let budget = cross_transfer_budget(size);
            assert!(budget <= CROSS_DATA_READ_TIMEOUT, "{size}: {budget:?}");
            assert_eq!(cross_write_ack_timeout(size), budget + CROSS_ACK_MARGIN);
        }
        assert!(cross_write_ack_timeout(4 << 20) < std::time::Duration::from_secs(60));
        // A 1 GiB frame on a ~5 MB/s link (~205 s) still fits the direct attempt.
        assert!(cross_transfer_budget(1 << 30) > std::time::Duration::from_secs(205));
        assert!(cross_transfer_budget(1 << 30) > cross_transfer_budget(64 << 20));
    }

    fn register_ack(data_port: Option<u16>, data_auth: bool) -> RegisterAckReply {
        RegisterAckReply {
            ok: true,
            direct: false,
            data_port,
            data_addr: None,
            data_auth,
        }
    }

    /// The origin records a mirror's direct-TCP listener only when both
    /// daemons agree on whether the token handshake runs (#4211). A
    /// token-less origin facing a token-gated mirror is the case the
    /// handshake cannot catch on its own: the origin never reads the
    /// rejection, so a small frame would be reported sent and never
    /// relayed.
    #[test]
    fn register_ack_withholds_the_direct_endpoint_on_auth_mismatch() {
        let ip = std::net::IpAddr::from([10, 0, 0, 7]);
        let listener = Some(std::net::SocketAddr::new(ip, 4000));

        // Matching settings keep the direct path.
        assert_eq!(
            register_ack(Some(4000), false).direct_endpoint(ip, false),
            Ok(listener)
        );
        assert_eq!(
            register_ack(Some(4000), true).direct_endpoint(ip, true),
            Ok(listener)
        );

        // Token on the mirror only: the bug in #4211.
        let err = register_ack(Some(4000), true)
            .direct_endpoint(ip, false)
            .expect_err("a token-less origin must not use a token-gated listener");
        assert!(err.contains("not set on this daemon"), "{err}");

        // Token on the origin only.
        let err = register_ack(Some(4000), false)
            .direct_endpoint(ip, true)
            .expect_err("a token-holding origin must not use an open listener");
        assert!(err.contains("not on the mirror"), "{err}");

        // No listener at all: nothing to withhold, whatever the tokens.
        assert_eq!(
            register_ack(None, true).direct_endpoint(ip, false),
            Ok(None)
        );

        // The advertised address still wins over the derived one.
        let advertised = std::net::SocketAddr::from(([192, 168, 1, 2], 5000));
        let ack = RegisterAckReply {
            data_addr: Some(advertised),
            ..register_ack(Some(4000), false)
        };
        assert_eq!(ack.direct_endpoint(ip, false), Ok(Some(advertised)));
    }

    // The guard is held across the awaits on purpose: the point is to keep
    // the env var stable for the whole handshake, and an async mutex would
    // let a sibling test's `set_var` interleave at the first await.
    #[allow(clippy::await_holding_lock)]
    /// The direct-TCP auth handshake: with `DORA_MEMORY_POOL_AUTH_TOKEN`
    /// set, a sender with the shared token is accepted and its frame
    /// served; a sender without it (or with the wrong token) is rejected
    /// before any frame is parsed.
    #[tokio::test]
    async fn auth_handshake_accepts_shared_token_and_rejects_others() {
        // Hermetic env for this test: set and restore.
        //
        // SAFETY (env mutation in tests): `CROSS_DATA_AUTH_ENV_LOCK`
        // serializes every test that reads or writes this variable, so no
        // other test thread can observe the mutation mid-test. The std
        // mutex is only ever locked briefly by this test's own thread
        // (never awaited on), so it cannot deadlock the async body.
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::set_var("DORA_MEMORY_POOL_AUTH_TOKEN", "test-shared-secret") };
        struct EnvGuard;
        impl Drop for EnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _guard = EnvGuard;

        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            match tokio::time::timeout(
                std::time::Duration::from_secs(5),
                auth_handshake_verify(&mut stream),
            )
            .await
            {
                Ok(result) => result,
                Err(_) => Err("auth handshake timed out".to_string()),
            }
        });

        // Correct token: accepted.
        let mut client = tokio::net::TcpStream::connect(addr).await.unwrap();
        auth_handshake_send(&mut client, "test-shared-secret")
            .await
            .unwrap();
        server.await.unwrap().unwrap();
        assert_eq!((), (), "shared token must be accepted");

        // Wrong token: rejected on the verify side and an error on the
        // send side (the peer answers AUTH_FAIL).
        let listener2 = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr2 = listener2.local_addr().unwrap();
        let server2 = tokio::spawn(async move {
            let (mut stream, _) = listener2.accept().await.unwrap();
            tokio::time::timeout(
                std::time::Duration::from_secs(5),
                auth_handshake_verify(&mut stream),
            )
            .await
        });
        let mut client2 = tokio::net::TcpStream::connect(addr2).await.unwrap();
        let send_err = auth_handshake_send(&mut client2, "wrong-token")
            .await
            .expect_err("wrong token must fail the handshake");
        assert!(
            send_err.contains("rejected"),
            "send side must report the rejection: {send_err}"
        );
        let verify_err = server2.await.unwrap().unwrap().unwrap_err();
        assert!(
            verify_err.contains("mismatch"),
            "verify side must report the mismatch: {verify_err}"
        );
    }

    // The guard is held across the awaits on purpose: the point is to keep
    // the env var stable for the whole handshake, and an async mutex would
    // let a sibling test's `set_var` interleave at the first await.
    #[allow(clippy::await_holding_lock)]
    /// The listener's auth gate, driven through a real socket: a peer
    /// with the wrong token must be rejected (no frame may be served)
    /// and a peer with the shared token must pass. This pins the
    /// nested-result flatten in `cross_data_auth_gate` — a regression
    /// there (binding only the outer timeout, as the listener did
    /// before) would let a mismatched peer through, while the
    /// direct-call tests of `auth_handshake_verify` would stay green.
    #[tokio::test]
    async fn auth_gate_rejects_wrong_token_through_real_socket() {
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK.lock().unwrap();
        unsafe { std::env::set_var("DORA_MEMORY_POOL_AUTH_TOKEN", "test-shared-secret") };
        struct EnvGuard;
        impl Drop for EnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _guard = EnvGuard;

        // Wrong token: the gate must reject, mirroring the listener's
        // drop-before-serving behavior.
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            cross_data_auth_gate(&mut stream).await
        });
        let mut client = tokio::net::TcpStream::connect(addr).await.unwrap();
        auth_handshake_send(&mut client, "wrong-token")
            .await
            .expect_err("wrong token must fail the send side");
        let gate_err = server.await.unwrap().unwrap_err();
        assert!(
            gate_err.contains("mismatch"),
            "gate must reject the mismatched peer: {gate_err}"
        );

        // Correct token: the gate must pass, exactly as the listener
        // would then serve frames.
        let listener2 = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr2 = listener2.local_addr().unwrap();
        let server2 = tokio::spawn(async move {
            let (mut stream, _) = listener2.accept().await.unwrap();
            cross_data_auth_gate(&mut stream).await
        });
        let mut client2 = tokio::net::TcpStream::connect(addr2).await.unwrap();
        auth_handshake_send(&mut client2, "test-shared-secret")
            .await
            .unwrap();
        server2.await.unwrap().unwrap();
        assert_eq!((), (), "shared token must pass the gate");
    }

    /// A peer that connects and never sends the handshake is dropped after
    /// the auth bound, not after the 300 s frame-read bound (#4033).
    #[tokio::test]
    async fn auth_gate_times_out_a_silent_peer() {
        assert!(CROSS_DATA_AUTH_TIMEOUT < CROSS_DATA_READ_TIMEOUT);
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut stream, _) = listener.accept().await.unwrap();
            auth_gate_within(&mut stream, std::time::Duration::from_millis(100)).await
        });
        let _client = tokio::net::TcpStream::connect(addr).await.unwrap();
        let err = tokio::time::timeout(std::time::Duration::from_secs(10), server)
            .await
            .expect("the gate must give up on a silent peer")
            .unwrap()
            .unwrap_err();
        assert!(err.contains("timed out"), "{err}");
    }

    /// The data listener serves at most `max_connections` connections at
    /// once and closes the ones over the cap, so a peer cannot exhaust the
    /// daemon's fds; a freed slot is reused (#4033).
    #[tokio::test]
    async fn data_listener_closes_connections_over_the_cap() {
        use tokio::io::AsyncReadExt;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (started_tx, mut started_rx) = tokio::sync::mpsc::unbounded_channel();
        let accept = tokio::spawn(accept_cross_data_connections(
            listener,
            1,
            move |mut stream, _peer, slot: AdmissionSlot| {
                let started_tx = started_tx.clone();
                async move {
                    let Some(_permit) = slot.admit() else {
                        return;
                    };
                    let _ = started_tx.send(());
                    // Serve until the client closes.
                    let mut buf = [0u8; 1];
                    let _ = stream.read(&mut buf).await;
                }
            },
        ));
        let wait = std::time::Duration::from_secs(10);

        let first = tokio::net::TcpStream::connect(addr).await.unwrap();
        tokio::time::timeout(wait, started_rx.recv())
            .await
            .expect("the first connection must be served")
            .unwrap();

        // Over the cap: closed by the listener without being served.
        let mut second = tokio::net::TcpStream::connect(addr).await.unwrap();
        let mut buf = [0u8; 1];
        let read = tokio::time::timeout(wait, second.read(&mut buf))
            .await
            .expect("a connection over the cap must be closed");
        assert!(matches!(read, Ok(0) | Err(_)), "{read:?}");
        assert!(started_rx.try_recv().is_err(), "must not be served");

        // Closing the first connection frees its slot for a new one. The
        // slot is freed once the serving task sees the EOF, so retry until
        // a connection is served rather than racing that task.
        drop(first);
        tokio::time::timeout(wait, async {
            loop {
                let _third = tokio::net::TcpStream::connect(addr).await.unwrap();
                let served =
                    tokio::time::timeout(std::time::Duration::from_millis(200), started_rx.recv());
                if served.await.is_ok() {
                    break;
                }
            }
        })
        .await
        .expect("a freed slot must be reused");
        accept.abort();
    }

    /// Without an auth token (the default), a fresh connection that sends
    /// nothing is still released after the first-frame bound rather than
    /// the 300 s idle bound, so a silent peer cannot hold a listener slot
    /// for minutes (#4033).
    // The env lock is held across the awaits on purpose, as in the test
    // above: a sibling test must not set the token mid-test.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test]
    async fn silent_fresh_connection_is_released_without_a_token() {
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
        assert!(CROSS_DATA_FIRST_FRAME_TIMEOUT < CROSS_DATA_IDLE_TIMEOUT);
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let (mut stream, peer) = listener.accept().await.unwrap();
            admit_fresh_cross_data_conn(
                &mut stream,
                std::time::Duration::from_millis(100),
                AdmissionSlot::standalone(peer, 1),
            )
            .await
            .map(|permit| permit.is_some())
        });
        let _client = tokio::net::TcpStream::connect(addr).await.unwrap();
        let admitted = tokio::time::timeout(std::time::Duration::from_secs(10), server)
            .await
            .expect("a silent fresh connection must be released")
            .unwrap();
        assert_eq!(admitted, Ok(false));
    }

    /// Connects to `addr` from the loopback address `from`, so a test can
    /// stand in for several peers. Linux only: other systems configure just
    /// `127.0.0.1` on the loopback interface by default.
    #[cfg(target_os = "linux")]
    async fn connect_from(from: [u8; 4], addr: std::net::SocketAddr) -> tokio::net::TcpStream {
        let socket = tokio::net::TcpSocket::new_v4().unwrap();
        socket.bind(std::net::SocketAddr::from((from, 0))).unwrap();
        socket.connect(addr).await.unwrap()
    }

    /// A data listener whose connections go through the real admission,
    /// reporting each admitted one on the returned channel and then serving
    /// it until the peer closes.
    async fn admitting_listener(
        max_connections: usize,
    ) -> (
        std::net::SocketAddr,
        tokio::sync::mpsc::UnboundedReceiver<std::net::SocketAddr>,
        tokio::task::JoinHandle<()>,
    ) {
        use tokio::io::AsyncReadExt;
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let (admitted_tx, admitted_rx) = tokio::sync::mpsc::unbounded_channel();
        let accept = tokio::spawn(accept_cross_data_connections(
            listener,
            max_connections,
            move |mut stream, peer, slot| {
                let admitted_tx = admitted_tx.clone();
                async move {
                    let Ok(Some(_permit)) = admit_fresh_cross_data_conn(
                        &mut stream,
                        CROSS_DATA_FIRST_FRAME_TIMEOUT,
                        slot,
                    )
                    .await
                    else {
                        return;
                    };
                    let _ = admitted_tx.send(peer);
                    let mut buf = [0u8; 64];
                    while matches!(stream.read(&mut buf).await, Ok(n) if n > 0) {}
                }
            },
        ));
        (addr, admitted_rx, accept)
    }

    /// With an auth token, a peer that does not have it cannot take any of
    /// the listener's connection permits: connections that never finish the
    /// handshake only hold pre-admission slots, at most
    /// `CROSS_DATA_MAX_PENDING_PER_PEER` from one address, so an origin with
    /// the token is still admitted while they sit there (#4065).
    // The env lock is held across the awaits on purpose, as in the tests
    // above: a sibling test must not change the token mid-test.
    #[allow(clippy::await_holding_lock)]
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn silent_peers_without_the_token_cannot_fill_the_connection_cap() {
        use tokio::io::AsyncWriteExt;
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        unsafe { std::env::set_var("DORA_MEMORY_POOL_AUTH_TOKEN", "test-shared-secret") };
        struct EnvGuard;
        impl Drop for EnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _guard = EnvGuard;
        let wait = std::time::Duration::from_secs(10);

        // Room for every connection the silent peer opens, had it been let
        // into the cap at accept time as before.
        let max_connections = CROSS_DATA_MAX_PENDING_PER_PEER + 2;
        let (addr, mut admitted, accept) = admitting_listener(max_connections).await;
        let mut silent = Vec::new();
        for _ in 0..max_connections + 2 {
            silent.push(connect_from([127, 0, 0, 2], addr).await);
        }

        // Every permit stays available to origins with the token. Had the
        // silent connections taken permits at accept time, even with the
        // per-peer bound, only `max_connections - CROSS_DATA_MAX_PENDING_PER_PEER`
        // origins would get in.
        let mut origins = Vec::new();
        for _ in 0..max_connections {
            let mut origin = connect_from([127, 0, 0, 1], addr).await;
            tokio::time::timeout(wait, auth_handshake_send(&mut origin, "test-shared-secret"))
                .await
                .expect("the origin's handshake must be answered")
                .expect("the origin must be accepted while silent peers wait");
            origin.write_all(&[0]).await.unwrap();
            let peer = tokio::time::timeout(wait, admitted.recv())
                .await
                .expect("the origin must be admitted")
                .unwrap();
            assert_eq!(peer.ip(), std::net::IpAddr::from([127, 0, 0, 1]));
            origins.push(origin);
        }
        assert!(admitted.try_recv().is_err(), "no silent peer is admitted");
        drop(silent);
        accept.abort();
    }

    /// A pending connection is counted under its own address, IPv4-mapped
    /// addresses as their IPv4 address, and an IPv6 one under its /64 too
    /// with a larger bound. So one IPv6 host cannot fill the pool by using a
    /// new source address per connection, and one that sticks to its address
    /// leaves the rest of its LAN's /64 to its neighbours.
    #[test]
    fn pending_peers_are_bounded_per_address_and_per_ipv6_prefix() {
        use std::net::IpAddr;
        let v4: IpAddr = "192.0.2.7".parse().unwrap();
        assert_eq!(pending_keys(v4), vec![PendingKey::Address(v4)]);
        assert_eq!(
            pending_keys("::ffff:192.0.2.7".parse().unwrap()),
            pending_keys(v4)
        );

        let pending = std::sync::Arc::new(PendingPerPeer::default());
        let host = |n: u16| IpAddr::from([0x2001, 0xdb8, 1, 2, 0, 0, 0, n]);
        let mut held: Vec<_> = (0..CROSS_DATA_MAX_PENDING_PER_PEER)
            .map(|_| pending.clone().enter(host(1)).unwrap())
            .collect();
        assert!(
            pending.clone().enter(host(1)).is_err(),
            "one address gets 8"
        );
        let neighbour = pending.clone().enter(host(2));
        assert!(
            neighbour.is_ok(),
            "a neighbour on the same /64 still gets in"
        );
        held.extend(neighbour);

        // A host rotating through its /64 is stopped by the prefix bound.
        let mut n = 3;
        while let Ok(slot) = pending.clone().enter(host(n)) {
            held.push(slot);
            n += 1;
        }
        assert_eq!(held.len(), CROSS_DATA_MAX_PENDING_PER_PREFIX);
        assert!(
            pending
                .clone()
                .enter("2001:db8:1:3::1".parse().unwrap())
                .is_ok(),
            "another /64 is not affected"
        );
        drop(held);
        assert!(pending.clone().enter(host(1)).is_ok(), "slots are freed");

        // An address that is its /64's all-zero host still gets its own 8:
        // the address and the prefix are different keys.
        let pending = std::sync::Arc::new(PendingPerPeer::default());
        let zero_host: IpAddr = "2001:db8:9:9::".parse().unwrap();
        let held: Vec<_> = (0..CROSS_DATA_MAX_PENDING_PER_PEER)
            .map(|_| pending.clone().enter(zero_host).unwrap())
            .collect();
        assert!(matches!(
            pending.clone().enter(zero_host),
            Err(PendingKey::Address(_))
        ));
        drop(held);
    }

    /// Without a token there is no per-peer bound: it would protect nothing
    /// there, and would refuse an origin's burst of concurrent writes, each
    /// on a fresh connection, at accept.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test]
    async fn without_a_token_one_peer_may_fill_the_pending_pool() {
        use tokio::io::AsyncWriteExt;
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
        let wait = std::time::Duration::from_secs(10);
        let burst = CROSS_DATA_MAX_PENDING_PER_PEER + 1;
        let max_connections = burst;
        let (addr, mut admitted, accept) = admitting_listener(max_connections).await;
        let mut writes = Vec::new();
        for _ in 0..burst {
            writes.push(tokio::net::TcpStream::connect(addr).await.unwrap());
        }
        for write in &mut writes {
            write.write_all(&[0]).await.unwrap();
        }
        for _ in 0..burst {
            tokio::time::timeout(wait, admitted.recv())
                .await
                .expect("every connection of the burst must be admitted")
                .unwrap();
        }
        accept.abort();
    }

    /// With an auth token, an origin refused because the connection cap is
    /// full is told so in the handshake, so its write falls back to the
    /// zenoh relay instead of being lost.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test]
    async fn a_full_cap_rejects_the_handshake() {
        use tokio::io::AsyncWriteExt;
        let _env_lock = CROSS_DATA_AUTH_ENV_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        unsafe { std::env::set_var("DORA_MEMORY_POOL_AUTH_TOKEN", "test-shared-secret") };
        struct EnvGuard;
        impl Drop for EnvGuard {
            fn drop(&mut self) {
                unsafe { std::env::remove_var("DORA_MEMORY_POOL_AUTH_TOKEN") };
            }
        }
        let _guard = EnvGuard;
        let wait = std::time::Duration::from_secs(10);

        let (addr, mut admitted, accept) = admitting_listener(1).await;
        let mut first = tokio::net::TcpStream::connect(addr).await.unwrap();
        auth_handshake_send(&mut first, "test-shared-secret")
            .await
            .unwrap();
        first.write_all(&[0]).await.unwrap();
        tokio::time::timeout(wait, admitted.recv())
            .await
            .expect("the first origin must be admitted")
            .unwrap();

        let mut second = tokio::net::TcpStream::connect(addr).await.unwrap();
        let err =
            tokio::time::timeout(wait, auth_handshake_send(&mut second, "test-shared-secret"))
                .await
                .expect("the second origin's handshake must be answered")
                .expect_err("the cap is full");
        assert!(err.contains("rejected"), "{err}");
        drop(first);
        accept.abort();
    }
}

#[cfg(test)]
mod register_timeout_tests {
    //! The origin side of a cross-machine register that never gets its ack.

    use super::test_services::{FakeServices, enable_cross_machine, linked_sessions};
    use super::*;

    /// An origin that gives up on a register after the last ack timeout
    /// must tell the mirror to drop whatever it created: the mirror may
    /// have built the segment while only its ack was lost, and no later
    /// free from the node would reach it (#4101).
    // The guard only serializes the env var across tests; holding it over
    // the awaits is the point.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn timed_out_register_frees_the_mirror() {
        let _env = enable_cross_machine();
        let (mirror_session, origin_session) = linked_sessions().await;
        let (mut origin, _sink) = FakeServices::with_session("A", origin_session);
        origin.resolved = Some("127.0.0.1:1".parse().unwrap());
        let df = Uuid::new_v4();
        let pool = "pool_sender_1";

        // The mirror: records every pool message and never acks, as if
        // each ack were lost on the way back.
        let mirror = mirror_session
            .declare_subscriber(pool_message_topic(&df, None))
            .await
            .unwrap();
        tokio::time::sleep(std::time::Duration::from_millis(500)).await;

        let mut state = PoolState::new();
        let (reply_tx, reply_rx) = oneshot::channel();
        let request = NodeRequest::RegisterCrossMachine {
            shared_memory_id: pool.to_string(),
            shmem_name: "dora_test_sender_segment".to_string(),
            size: 4096,
            dtype: "uint8".to_string(),
            shape: vec![4096],
            device: "cpu".to_string(),
            machine_id: "B".to_string(),
        };
        state
            .handle_extension_request(
                &mut origin,
                df,
                "sender".parse().unwrap(),
                NAMESPACE.to_string(),
                postcard::to_allocvec(&request).unwrap(),
                reply_tx,
            )
            .await
            .unwrap();

        let reply = tokio::time::timeout(CROSS_REGISTER_TIMEOUT * 4, reply_rx)
            .await
            .expect("the register must give up after its retries")
            .unwrap();
        let DaemonReply::ExtensionReply { payload } = reply else {
            panic!("unexpected reply: {reply:?}")
        };
        let response = postcard::from_bytes(&payload).unwrap();
        let NodeResponse::CrossMachineRegistered { result, .. } = response else {
            panic!("unexpected response: {response:?}")
        };
        assert!(
            result.unwrap_err().contains("timed out"),
            "the register must fail on the ack timeout"
        );

        let mut registers = 0;
        let mut freed = false;
        while let Ok(Ok(sample)) =
            tokio::time::timeout(std::time::Duration::from_secs(2), mirror.recv_async()).await
        {
            let event = Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(
                &sample.payload().to_bytes(),
            )
            .unwrap();
            let InterDaemonEvent::ExtensionMessage {
                target_machine,
                payload,
                ..
            } = event.inner
            else {
                panic!("unexpected event: {:?}", event.inner)
            };
            assert_eq!(target_machine.as_deref(), Some("B"));
            match postcard::from_bytes(&payload).unwrap() {
                PeerMessage::Register { .. } => {
                    assert!(!freed, "no register may follow the rollback free");
                    registers += 1;
                }
                PeerMessage::Free { shared_memory_id } => {
                    assert_eq!(shared_memory_id, pool);
                    freed = true;
                }
                other => panic!("unexpected pool message: {other:?}"),
            }
        }
        assert_eq!(registers, 3, "the origin retries the register twice");
        assert!(freed, "the origin must free the mirror after giving up");
    }

    /// The rollback `Free` can be handled by a backlogged mirror right after
    /// the last `Register`, before that register's creation task has made
    /// anything. The task must then undo the mirror it creates, or the
    /// segment leaks until dataflow finish after all (#4101).
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    #[cfg(target_os = "linux")]
    async fn free_handled_before_the_mirror_exists_still_frees_it() {
        use super::test_services::isolated_session;

        let _env = enable_cross_machine();
        let (mut mirror, _sink) =
            FakeServices::with_session("B", isolated_session(None, None).await);
        let mut state = PoolState::new();
        let df = Uuid::new_v4();
        let pool = "pool_sender_1";
        state.subscribe_dataflow(&mut mirror, df);
        let message = |message: &PeerMessage| postcard::to_allocvec(message).unwrap();

        let register = PeerMessage::Register {
            origin_machine_id: "A".to_string(),
            shared_memory_id: pool.to_string(),
            shmem_name: "dora_test_no_such_sender_segment".to_string(),
            size: 4096,
            dtype: "uint8".to_string(),
            shape: vec![4096],
            device: "cpu".to_string(),
        };
        let free = PeerMessage::Free {
            shared_memory_id: pool.to_string(),
        };
        for payload in [message(&register), message(&free)] {
            state
                .handle_extension_message(
                    &mut mirror,
                    df,
                    NAMESPACE.to_string(),
                    Some("B".to_string()),
                    payload,
                )
                .await
                .unwrap();
        }

        let segment = format!(
            "/dev/shm/{}",
            TensorPoolManager::cross_pool_shmem_name("B", &df.to_string(), pool).unwrap()
        );
        // The creation task runs on its own; give it ample time.
        tokio::time::sleep(std::time::Duration::from_millis(500)).await;
        let leaked = std::path::Path::new(&segment).exists();
        let _ = std::fs::remove_file(&segment);
        assert!(!leaked, "the freed pool's mirror segment survived");
        assert!(
            state
                .tensor_pool
                .cross_peer(&df.to_string(), pool)
                .is_none(),
            "the freed pool is still tracked"
        );
        assert!(
            mirror.table.is_empty(),
            "the freed pool's descriptor survived"
        );
        state.cleanup_dataflow(df).await;
    }

    /// A restarted node reuses its pool ids. When a backlogged mirror
    /// handles an old `Register`, the origin's rollback `Free` and the new
    /// node's `Register` back to back, the old creation task must neither
    /// undo the new registration's mirror (they share names) nor nack the
    /// origin, whose wait for the new register it could resolve, nor
    /// replace the new mirror with one of its own size.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    #[cfg(target_os = "linux")]
    async fn stale_creation_task_leaves_a_newer_registration_alone() {
        let _env = enable_cross_machine();
        let pool = "pool_sender_1";
        const NEW_SIZE: usize = 1 << 20;
        for _ in 0..20 {
            let (mirror_session, origin_session) = linked_sessions().await;
            let (mut mirror, _sink) = FakeServices::with_session("B", mirror_session);
            let mut state = PoolState::new();
            let df = Uuid::new_v4();
            state.subscribe_dataflow(&mut mirror, df);
            let origin = origin_session
                .declare_subscriber(pool_message_topic(&df, None))
                .await
                .unwrap();
            tokio::time::sleep(std::time::Duration::from_millis(300)).await;

            let register = |size: usize| {
                postcard::to_allocvec(&PeerMessage::Register {
                    origin_machine_id: "A".to_string(),
                    shared_memory_id: pool.to_string(),
                    shmem_name: "dora_test_no_such_sender_segment".to_string(),
                    size,
                    dtype: "uint8".to_string(),
                    shape: vec![size as i64],
                    device: "cpu".to_string(),
                })
                .unwrap()
            };
            let free = postcard::to_allocvec(&PeerMessage::Free {
                shared_memory_id: pool.to_string(),
            })
            .unwrap();
            // The restarted node registers a different size.
            for payload in [register(4096), free, register(NEW_SIZE)] {
                state
                    .handle_extension_message(
                        &mut mirror,
                        df,
                        NAMESPACE.to_string(),
                        Some("B".to_string()),
                        payload,
                    )
                    .await
                    .unwrap();
            }
            tokio::time::sleep(std::time::Duration::from_millis(500)).await;

            let segment = format!(
                "/dev/shm/{}",
                TensorPoolManager::cross_pool_shmem_name("B", &df.to_string(), pool).unwrap()
            );
            let size = std::fs::metadata(&segment).map(|m| m.len() as usize);
            let tracked = state
                .tensor_pool
                .cross_peer(&df.to_string(), pool)
                .is_some();
            let described = mirror.table.contains_key(&(df, pool.to_string()));
            let mut nacked = false;
            while let Ok(Some(sample)) = origin.try_recv() {
                let event = Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(
                    &sample.payload().to_bytes(),
                )
                .unwrap();
                if let InterDaemonEvent::ExtensionMessage { payload, .. } = event.inner
                    && let Ok(PeerMessage::RegisterAck { ok: false, .. }) =
                        postcard::from_bytes(&payload)
                {
                    nacked = true;
                }
            }
            state.cleanup_dataflow(df).await;
            let _ = std::fs::remove_file(&segment);
            let size = size.expect("the newer registration's segment was undone");
            assert!(
                size >= NEW_SIZE,
                "the newer registration's segment was replaced by the old one ({size} bytes)"
            );
            assert!(tracked, "the newer registration is no longer tracked");
            assert!(described, "the newer registration's descriptor is gone");
            assert!(!nacked, "the origin got a nack for a live registration");
        }
    }

    /// The register generations hold only pools that are registered: a
    /// `Free` removes the pool's entry, a register that builds no mirror
    /// leaves none, and a `Free` that arrives after the
    /// dataflow was cleaned up adds none, so the table does not grow with
    /// the pools a long-running dataflow registers and frees.
    #[allow(clippy::await_holding_lock)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    #[cfg(target_os = "linux")]
    async fn register_generations_track_only_registered_pools() {
        use super::test_services::isolated_session;

        let _env = enable_cross_machine();
        let (mut mirror, _sink) =
            FakeServices::with_session("B", isolated_session(None, None).await);
        let mut state = PoolState::new();
        let df = Uuid::new_v4();
        state.subscribe_dataflow(&mut mirror, df);
        let entries = |state: &PoolState| {
            let generations = state.mirror_generations.clone();
            async move { generations.lock().await.current.len() }
        };
        let deliver = |message: PeerMessage| postcard::to_allocvec(&message).unwrap();

        for round in 0..8 {
            let pool = format!("pool_sender_{round}");
            let register = deliver(PeerMessage::Register {
                origin_machine_id: "A".to_string(),
                shared_memory_id: pool.clone(),
                shmem_name: "dora_test_no_such_sender_segment".to_string(),
                size: 4096,
                dtype: "uint8".to_string(),
                shape: vec![4096],
                device: "cpu".to_string(),
            });
            state
                .handle_extension_message(&mut mirror, df, NAMESPACE.to_string(), None, register)
                .await
                .unwrap();
            assert_eq!(entries(&state).await, 1, "a registered pool has its entry");
            let free = deliver(PeerMessage::Free {
                shared_memory_id: pool.clone(),
            });
            state
                .handle_extension_message(&mut mirror, df, NAMESPACE.to_string(), None, free)
                .await
                .unwrap();
            assert_eq!(entries(&state).await, 0, "a freed pool keeps an entry");
            // Let the (now superseded) creation task finish.
            tokio::time::sleep(std::time::Duration::from_millis(50)).await;
            let segment = format!(
                "/dev/shm/{}",
                TensorPoolManager::cross_pool_shmem_name("B", &df.to_string(), &pool).unwrap()
            );
            let _ = std::fs::remove_file(segment);
        }

        // Registers that never produce a mirror leave nothing behind either:
        // one rejected for its pool id, and one whose creation fails (here
        // over the 1 GiB cap). After the nack no `Free` would come.
        for (pool, size) in [("pool_!_1", 4096), ("pool_sender_big", (1 << 30) + 1)] {
            let register = deliver(PeerMessage::Register {
                origin_machine_id: "A".to_string(),
                shared_memory_id: pool.to_string(),
                shmem_name: "dora_test_no_such_sender_segment".to_string(),
                size,
                dtype: "uint8".to_string(),
                shape: vec![size as i64],
                device: "cpu".to_string(),
            });
            state
                .handle_extension_message(&mut mirror, df, NAMESPACE.to_string(), None, register)
                .await
                .unwrap();
            // Let a creation task, if any, run to its nack.
            tokio::time::sleep(std::time::Duration::from_millis(300)).await;
            assert_eq!(
                entries(&state).await,
                0,
                "a register that built no mirror ({pool}) left an entry"
            );
        }

        state.cleanup_dataflow(df).await;
        let late_free = deliver(PeerMessage::Free {
            shared_memory_id: "pool_sender_0".to_string(),
        });
        state
            .handle_extension_message(&mut mirror, df, NAMESPACE.to_string(), None, late_free)
            .await
            .unwrap();
        assert_eq!(entries(&state).await, 0, "a late free left an entry behind");
    }
}
