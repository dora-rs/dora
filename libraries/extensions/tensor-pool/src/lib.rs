pub mod protocol;

#[cfg(feature = "daemon")]
pub mod daemon;

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};

/// Identifier for a tensor pool buffer, scoped by dataflow.
#[derive(Debug, Clone, Hash, PartialEq, Eq)]
pub struct TensorPoolId {
    /// The dataflow that owns this pool.
    pub dataflow_id: String,
    /// The per-node buffer identifier.
    pub id: String,
}

/// Metadata for a tensor pool tensor.
///
/// # Cross-process safety
///
/// `ptr` is the virtual address of the tensor data **in the registering
/// process**. It is meaningless in any other process — consumers **must**
/// retrieve the data pointer via `shared_memory_name` (opening the shmem
/// file and reading the DORADMA header for `data_offset`), not via `ptr`.
#[derive(Debug, Clone, Default)]
pub struct TensorPoolMetadata {
    /// Raw pointer to tensor data in the registering process's address space.
    /// Only valid in the registering process; cross-process consumers must
    /// use `shared_memory_name` instead.
    pub ptr: u64,
    /// Size in bytes.
    pub size: usize,
    /// Data type as string (for example, "int64" or "float32").
    pub dtype: String,
    /// Shape of the tensor.
    pub shape: Vec<usize>,
    /// Whether the memory is pinned and registered with CUDA.
    pub is_pinned: bool,
    /// Shared memory name for cross-process access.
    pub shared_memory_name: Option<String>,
    /// Buffer ID used for lifecycle tracking and cleanup.
    pub buffer_id: Option<String>,
    /// Whether an IPC handle was successfully exported to the shmem header
    /// (byte 24).  True (1) means the pool's GPU buffer is accessible via
    /// cudaIpcOpenMemHandle; the shmem data region may be header-only in this case.
    pub ipc_present: Option<bool>,
    /// Pool type: "cpu" or "cuda", indicating whether the receiver is a CUDA device.
    pub pinned_type: Option<String>,
}

/// Entry in the tensor pool table.
#[derive(Debug, Clone)]
pub struct TensorPoolEntry {
    /// Metadata about the tensor.
    pub metadata: TensorPoolMetadata,
    /// Node that registered this memory.
    pub registered_by: String,
    /// All nodes that have accessed this pool (registered or read).
    /// Used to send targeted cleanup notifications on free.
    pub touched_by: HashSet<String>,
    /// Nodes that have not opened this pool (yet) but could still learn its
    /// id from a message in flight — the registering node's downstream
    /// consumers. Together with `touched_by` this is the set of nodes that
    /// may still reference the pool; see
    /// [`TensorPoolManager::reclaim_unreachable`]. Rewiring a running
    /// dataflow adds to it, via
    /// [`TensorPoolManager::extend_potential_readers`].
    pub potential_readers: HashSet<String>,
}

impl TensorPoolEntry {
    /// Whether any node that could still reference this pool is alive.
    fn reachable(&self, is_live: &impl Fn(&str) -> bool) -> bool {
        self.touched_by
            .iter()
            .chain(&self.potential_readers)
            .any(|node| is_live(node))
    }

    /// Whether `node` is one of the nodes that may reference this pool.
    fn references(&self, node: &str) -> bool {
        self.touched_by.contains(node) || self.potential_readers.contains(node)
    }
}

/// Result summary for daemon shutdown cleanup.
#[derive(Debug, Clone, Copy, Default)]
pub struct CleanupSummary {
    pub unreleased_count: usize,
    pub released_count: usize,
}

/// One side's record of a cross-machine pool. Both sides store an
/// otherwise symmetric record (each keeps "the other machine"), so
/// `mirror_shmem_name` is what tells them apart.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CrossPoolEntry {
    /// The pool's *other* machine: the target on the origin side, the
    /// origin on the mirror side.
    pub peer_machine: String,
    /// The local `/dev/shm` segment this side created to mirror the
    /// pool — `Some` only on the mirror side, `None` on the origin.
    ///
    /// Storing the name the mirror was actually created under (rather
    /// than a flag plus a re-derivation at free time) is what keeps the
    /// unlink honest: the origin side's *derived* name would be the
    /// sender node's own live local pool segment, so a free path that
    /// re-derives has to remember to exclude it. `None` here simply has
    /// nothing to unlink.
    pub mirror_shmem_name: Option<String>,
}

/// Cross-machine pools this manager participates in: (dataflow id, pool
/// id) -> [`CrossPoolEntry`]. Written on register ack (origin side) and
/// on mirror creation (mirror side), drained by `cleanup_all` on daemon
/// exit.
type CrossPoolTable = HashMap<(String, String), CrossPoolEntry>;

/// Manager for tensor pool allocations.
#[derive(Clone)]
pub struct TensorPoolManager {
    /// Table mapping tensor pool IDs to their entries.
    tensor_pool_table: Arc<Mutex<HashMap<TensorPoolId, TensorPoolEntry>>>,
    /// See [`CrossPoolTable`].
    cross_pools: Arc<Mutex<CrossPoolTable>>,
}

impl TensorPoolManager {
    pub fn new() -> Self {
        Self {
            tensor_pool_table: Arc::new(Mutex::new(HashMap::new())),
            cross_pools: Arc::new(Mutex::new(HashMap::new())),
        }
    }

    /// Lock the pool table, recovering from poison.
    ///
    /// Poisoning should never happen in practice (no panics inside lock
    /// guards), but degrading gracefully is preferable to crashing the
    /// daemon on an edge case.
    fn lock_table(&self) -> std::sync::MutexGuard<'_, HashMap<TensorPoolId, TensorPoolEntry>> {
        self.tensor_pool_table
            .lock()
            .unwrap_or_else(|poison| poison.into_inner())
    }

    fn lock_cross_pools(&self) -> std::sync::MutexGuard<'_, CrossPoolTable> {
        self.cross_pools
            .lock()
            .unwrap_or_else(|poison| poison.into_inner())
    }

    /// Register a tensor pool with the given ID and metadata.
    ///
    /// `potential_readers` lists the nodes that may still ask for this pool
    /// without having opened it yet (the registrar's downstream consumers).
    /// It keeps the pool alive until none of them can use it any more — see
    /// [`Self::reclaim_unreachable`].
    pub fn register_tensor_pool(
        &self,
        id: TensorPoolId,
        metadata: TensorPoolMetadata,
        registered_by: String,
        potential_readers: HashSet<String>,
    ) -> Result<(), String> {
        let mut table = self.lock_table();

        if table.contains_key(&id) {
            return Err(format!("Memory pool with ID {} already registered", id.id));
        }

        let mut touched = HashSet::new();
        touched.insert(registered_by.clone());
        table.insert(
            id,
            TensorPoolEntry {
                metadata,
                registered_by,
                touched_by: touched,
                potential_readers,
            },
        );

        Ok(())
    }

    /// Get the current number of entries in the tensor pool table.
    pub fn table_size(&self) -> usize {
        let table = self.lock_table();
        table.len()
    }

    /// Read tensor pool metadata by ID.
    ///
    /// `requested_by` is the node ID of the caller, used for audit logging.
    /// Cross-node reads are allowed (receivers must read senders' pools)
    /// but logged at debug level for diagnostics.
    pub fn read_tensor_pool(
        &self,
        id: &TensorPoolId,
        requested_by: &str,
    ) -> Option<TensorPoolMetadata> {
        let mut table = self.lock_table();
        table.get_mut(id).map(|entry| {
            if entry.registered_by != requested_by {
                tracing::debug!(
                    "tensor pool {} (registered by {}) read by {}",
                    id.id,
                    entry.registered_by,
                    requested_by,
                );
            }
            entry.touched_by.insert(requested_by.to_string());
            entry.metadata.clone()
        })
    }

    /// Free tensor pool by ID.
    ///
    /// Any node may free a pool — the normal lifecycle is that the
    /// registering (sender) node creates the pool and a reading
    /// (receiver) node releases it after use.
    ///
    /// Removes the entry from the table and attempts to clean up the
    /// underlying shared memory.
    pub fn free_tensor_pool(
        &self,
        id: &TensorPoolId,
        requested_by: &str,
    ) -> Result<(TensorPoolMetadata, HashSet<String>), String> {
        // Only the table removal needs the lock. Releasing it before the
        // shared-memory unlink below keeps the `remove_file` syscall out of the
        // critical section, so concurrent `register`/`read`/`free` calls on
        // other pools don't serialize behind this pool's filesystem work.
        let entry = {
            let mut table = self.lock_table();
            table
                .remove(id)
                .ok_or_else(|| "tensor pool not found".to_string())?
        };

        if entry.registered_by != requested_by {
            tracing::debug!(
                "tensor pool {} (registered by {}) freed by {}",
                id.id,
                entry.registered_by,
                requested_by,
            );
        }

        self.release_segment(&entry.metadata)?;

        Ok((entry.metadata, entry.touched_by))
    }

    /// Unlink an entry's backing segment, if it has one.
    fn release_segment(&self, metadata: &TensorPoolMetadata) -> Result<(), String> {
        match &metadata.shared_memory_name {
            Some(name) if !name.is_empty() => self.free_shared_memory(name),
            _ => Ok(()),
        }
    }

    fn free_shared_memory(&self, shm_name: &str) -> Result<(), String> {
        // Sanity-checks to avoid path traversal: an attacker-supplied
        // shared_memory_name must stay within the expected /dev/shm name space.
        if !shm_name.starts_with("dora_pool_") || shm_name.contains('/') || shm_name.contains("..")
        {
            return Err(format!(
                "shared_memory_name `{}` does not match expected dora_pool_ prefix",
                shm_name,
            ));
        }

        #[cfg(target_os = "linux")]
        {
            let shm_path = format!("/dev/shm/{}", shm_name);
            match std::fs::remove_file(&shm_path) {
                Ok(_) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    tracing::warn!(
                        "Failed to unlink shared memory file {}: {}. The file may still be in use by other processes.",
                        shm_path,
                        e
                    );
                }
            }
            Ok(())
        }

        #[cfg(not(target_os = "linux"))]
        {
            Err(format!(
                "tensor-pool transport is unavailable on this platform; cannot clean up shared memory `{}`",
                shm_name
            ))
        }
    }

    /// Release every pool of `dataflow_id` that no live node can reach any
    /// more, and return the released ids.
    ///
    /// A pool deliberately outlives the node that registered it: the normal
    /// lifecycle is that a sender registers a pool and a *receiver* reads
    /// and frees it, possibly well after the sender exited. Dropping a
    /// node's pools the moment it goes away would therefore break in-flight
    /// transfers. Instead every entry records who can still reach it — the
    /// nodes that already opened it (`touched_by`) plus the registrar's
    /// downstream consumers (`potential_readers`), which can still learn the
    /// pool id from a message that is already on its way. The pool is
    /// released once none of those nodes is running any more, which for a
    /// removed or crashed node happens as soon as the last of its consumers
    /// is gone instead of only at dataflow teardown (dora-rs/dora#2881).
    ///
    /// Because a released pool has no live node in `touched_by`, there is
    /// nobody left to send a `FreeTensorPool` notification to — unlike
    /// `free_tensor_pool`, which must tell the other holders to drop their
    /// per-process buffers.
    ///
    /// `is_live` reports whether a node is still running **on this daemon**.
    /// Nodes on other daemons never qualify, and must not: pools are
    /// host-local shared memory and every daemon keeps its own table, so a
    /// remote consumer can never open this one's segments. It is called
    /// with the pool table locked, so it must stay cheap and must not
    /// re-enter the manager.
    pub fn reclaim_unreachable(
        &self,
        dataflow_id: &str,
        is_live: impl Fn(&str) -> bool,
    ) -> Vec<TensorPoolId> {
        self.release_matching(dataflow_id, |entry| !entry.reachable(&is_live))
    }

    /// Record that `new_readers` can now reach every pool of `dataflow_id`
    /// that `via` can already reach.
    ///
    /// Reachability is otherwise fixed at registration time, which
    /// under-approximates the moment a running dataflow is rewired. A new
    /// edge out of `via` — `dora graph connect`, or a node added with an
    /// input from `via` — hands its target a path to every pool `via` can
    /// reach, the ones `via` registered itself included. Without this the
    /// pool would be released when `via` exits, while the new consumer still
    /// has its id in flight and the segment unlinked under it.
    ///
    /// Callers pass the target's *downstream closure*, not just the target:
    /// the pool id can be forwarded on from there like any other.
    pub fn extend_potential_readers(
        &self,
        dataflow_id: &str,
        via: &str,
        new_readers: &HashSet<String>,
    ) {
        let mut table = self.lock_table();
        for (id, entry) in table.iter_mut() {
            if id.dataflow_id == dataflow_id && entry.references(via) {
                entry.potential_readers.extend(new_readers.iter().cloned());
            }
        }
    }

    /// Release every pool of a finished dataflow, and return the released
    /// ids.
    ///
    /// Unlike [`Self::reclaim_unreachable`] this needs no liveness check:
    /// the dataflow is over, so none of its nodes can ask for a pool any
    /// more. Without it a daemon that outlives the dataflow (`dora up`)
    /// would hold every unfreed pool until it exits (dora-rs/dora#2881).
    pub fn cleanup_dataflow(&self, dataflow_id: &str) -> Vec<TensorPoolId> {
        let released = self.release_matching(dataflow_id, |_| true);
        if !released.is_empty() {
            tracing::info!(
                "Detected {} unreleased tensor pool of finished dataflow {dataflow_id}, releasing...",
                released.len(),
            );
        }
        released
    }

    /// Drop every cross-machine entry of a finished dataflow, unlinking
    /// the mirror segments among them. Returns how many were unlinked.
    ///
    /// `cross_pools` is keyed by the same per-dataflow UUIDs as the main
    /// table, so a daemon that outlives the dataflow (`dora up`) would
    /// otherwise hold one entry per (dataflow, pool) forever.
    ///
    /// The unlink matters because an explicit `FreePool` may never reach
    /// the mirror — node crash, `dora stop`, origin-daemon crash, dropped
    /// publish — and those segments, sized up to the registration cap,
    /// would then stay resident until the daemon exits, growing unbounded
    /// on a long-lived daemon cycling many cross-machine dataflows
    /// (dora-rs/dora#3194). Only entries carrying a
    /// [`CrossPoolEntry::mirror_shmem_name`] have a segment to unlink;
    /// origin-side entries drop out as pure bookkeeping.
    ///
    /// The table lock is released before the unlinks, matching
    /// [`Self::release_matching`]: the `remove_file` syscalls must not
    /// serialize unrelated pool operations.
    pub fn cleanup_cross_pools(&self, dataflow_id: &str) -> usize {
        let mirrors: Vec<String> = {
            let mut table = self.lock_cross_pools();
            table
                .extract_if(|(df, _), _| df == dataflow_id)
                .filter_map(|(_, entry)| entry.mirror_shmem_name)
                .collect()
        };
        let mut unlinked = 0;
        for shmem_name in &mirrors {
            match self.free_shared_memory(shmem_name) {
                Ok(()) => unlinked += 1,
                Err(err) => tracing::warn!("failed to unlink mirror segment: {err}"),
            }
        }
        if unlinked > 0 {
            tracing::info!(
                "Unlinked {unlinked} mirror segment(s) of finished dataflow {dataflow_id}"
            );
        }
        unlinked
    }

    /// Drop the entries of `dataflow_id` that `should_release` accepts and
    /// unlink their segments, returning the released ids.
    ///
    /// The table lock is released before the unlinks, matching
    /// `free_tensor_pool`: the `remove_file` syscalls must not serialize
    /// unrelated pool operations.
    fn release_matching(
        &self,
        dataflow_id: &str,
        mut should_release: impl FnMut(&TensorPoolEntry) -> bool,
    ) -> Vec<TensorPoolId> {
        let released: Vec<(TensorPoolId, TensorPoolEntry)> = {
            let mut table = self.lock_table();
            table
                .extract_if(|id, entry| id.dataflow_id == dataflow_id && should_release(entry))
                .collect()
        };

        released
            .into_iter()
            .map(|(id, entry)| {
                if let Err(err) = self.release_segment(&entry.metadata) {
                    tracing::warn!("failed to release tensor pool {}: {err}", id.id);
                }
                id
            })
            .collect()
    }

    /// Sweep orphaned shared-memory segments of `dataflow_id` that belong to
    /// one of *this daemon's* nodes.
    ///
    /// Catches what the pool table cannot: a segment whose creator died
    /// between `shm_open` and `register_tensor_pool` has no entry to release.
    ///
    /// Ownership matters because `/dev/shm` is host-wide while the segment
    /// name carries only the *dataflow* id: sweeping by dataflow id alone
    /// reaches every daemon on the host. Two daemons serving one dataflow on
    /// one machine (a `machine:` split) is a supported deployment, and there
    /// the daemon that finishes first would unlink the other's *live*
    /// segments, leaving a consumer over there with `ENOENT`. Both call sites
    /// are per-daemon: the spawn-time sweep races the peer daemon's spawn,
    /// the finish-time one runs while the peer may still be going. A node id
    /// belongs to at most one daemon, so `is_local_node` keeps the sweep
    /// host-safe without narrowing what it can reclaim.
    ///
    /// Segments are named `dora_pool_{dataflow_id}_{node_id}_{counter}`, or
    /// `dora_pool_{machine_id}_{dataflow_id}_{node_id}_{counter}` when the
    /// daemon has a machine id (it hands `DORA_MACHINE_ID` to every node it
    /// spawns, and the node qualifies its segment names with it). Both forms
    /// are swept. Node ids may contain `_`, the counter never does, so the
    /// last component splits off the node id; a name that does not fit the
    /// pattern belongs to nobody identifiable and is left alone.
    pub fn cleanup_orphans(
        dataflow_id: &str,
        machine_id: Option<&str>,
        is_local_node: impl Fn(&str) -> bool,
    ) {
        #[cfg(target_os = "linux")]
        {
            let prefix = format!("dora_pool_{dataflow_id}_");
            let machine_prefix = machine_id
                .filter(|m| !m.is_empty())
                .map(|m| format!("dora_pool_{m}_{dataflow_id}_"));
            match std::fs::read_dir("/dev/shm") {
                Ok(entries) => {
                    for entry in entries.flatten() {
                        let name = entry.file_name();
                        let name = name.to_string_lossy();
                        let Some((node_id, counter)) = name
                            .strip_prefix(&prefix)
                            .or_else(|| {
                                machine_prefix
                                    .as_deref()
                                    .and_then(|machine_prefix| name.strip_prefix(machine_prefix))
                            })
                            .and_then(|rest| rest.rsplit_once('_'))
                        else {
                            continue;
                        };
                        if counter.parse::<u64>().is_err() || !is_local_node(node_id) {
                            continue;
                        }
                        if let Err(err) = std::fs::remove_file(entry.path())
                            && err.kind() != std::io::ErrorKind::NotFound
                        {
                            tracing::debug!(
                                "Orphan sweep: could not unlink {} at {}: {}",
                                name,
                                entry.path().display(),
                                err
                            );
                        }
                    }
                }
                Err(err) if err.kind() == std::io::ErrorKind::NotFound => {}
                Err(err) => {
                    tracing::debug!("Orphan sweep: failed to read /dev/shm directory: {}", err);
                }
            }
        }
        #[cfg(not(target_os = "linux"))]
        {
            let _ = (dataflow_id, machine_id, is_local_node);
        }
    }

    /// Cleanup all tensor pools on shutdown.
    pub fn cleanup_all(&self) -> Result<CleanupSummary, Vec<String>> {
        // Drain the table in one move instead of cloning every key into a
        // `Vec` only to look each one back up and remove it, and release the
        // guard before the unlinks below (see `release_matching`).
        let drained = std::mem::take(&mut *self.lock_table());
        let unreleased_count = drained.len();
        let mut errors = Vec::new();

        if unreleased_count > 0 {
            tracing::info!(
                "Detected {} unreleased tensor pool, releasing...",
                unreleased_count
            );
        }

        for (_id, entry) in drained {
            if let Err(err) = self.release_segment(&entry.metadata) {
                errors.push(err);
            }
        }

        // Drained without unlinking, unlike `cleanup_cross_pools`:
        // mirror entries *do* own a segment, but the daemon may exit
        // while its own nodes still hold the mapping, and a same-host
        // peer daemon's readers may be mid-drain. The daemon's startup
        // sweep (`cleanup_orphan_mirrors`) reclaims whatever is left
        // under this machine's prefix instead — nothing live can own it
        // by then.
        self.lock_cross_pools().clear();

        let released_count = unreleased_count - errors.len();

        if errors.is_empty() {
            if unreleased_count > 0 {
                tracing::info!(
                    "Successfully released {} unreleased tensor pools!",
                    released_count
                );
            }
            Ok(CleanupSummary {
                unreleased_count,
                released_count,
            })
        } else {
            tracing::warn!(
                "Released {} of {} unreleased tensor pools; {} failed",
                released_count,
                unreleased_count,
                errors.len()
            );
            Err(errors)
        }
    }
    /// Record a cross-machine pool: the origin records `{pool -> target}`
    /// when the register ack arrives, the mirror records `{pool -> origin}`
    /// after creating the mirror segment. Keyed by dataflow so concurrently
    /// running dataflows (whose node processes each restart their pool
    /// counter from zero) cannot alias each other's entries.
    ///
    /// `mirror_shmem_name` must be the `/dev/shm` name this side created
    /// for the mirror, and `None` on the origin side — see
    /// [`CrossPoolEntry::mirror_shmem_name`].
    pub fn register_cross_pool(
        &self,
        dataflow_id: String,
        pool_id: String,
        peer_machine: String,
        mirror_shmem_name: Option<String>,
    ) {
        self.lock_cross_pools().insert(
            (dataflow_id, pool_id),
            CrossPoolEntry {
                peer_machine,
                mirror_shmem_name,
            },
        );
    }

    /// Forget a cross-machine pool (called on free).
    pub fn unregister_cross_pool(
        &self,
        dataflow_id: &str,
        pool_id: &str,
    ) -> Option<CrossPoolEntry> {
        self.lock_cross_pools()
            .remove(&(dataflow_id.to_string(), pool_id.to_string()))
    }

    /// The pool's peer machine (the machine it mirrors to/from), if any.
    pub fn cross_peer(&self, dataflow_id: &str, pool_id: &str) -> Option<String> {
        self.lock_cross_pools()
            .get(&(dataflow_id.to_string(), pool_id.to_string()))
            .map(|entry| entry.peer_machine.clone())
    }

    /// The local mirror segment of a cross-machine pool this daemon
    /// mirrors, with the pool's origin machine: `(origin, mirror name)`.
    ///
    /// `None` both for a pool without a cross-machine entry and for one
    /// this daemon is the *origin* of. The write paths must use this, not
    /// [`Self::is_cross`] plus [`Self::cross_pool_shmem_name`]: on the
    /// origin the derived name is the sender node's own live segment, so a
    /// peer's write frame for that pool would be copied into it.
    pub fn cross_mirror(&self, dataflow_id: &str, pool_id: &str) -> Option<(String, String)> {
        self.lock_cross_pools()
            .get(&(dataflow_id.to_string(), pool_id.to_string()))
            .and_then(|e| {
                e.mirror_shmem_name
                    .clone()
                    .map(|n| (e.peer_machine.clone(), n))
            })
    }

    /// Whether `pool_id` (of `dataflow_id`) is a cross-machine pool this
    /// daemon participates in.
    pub fn is_cross(&self, dataflow_id: &str, pool_id: &str) -> bool {
        self.lock_cross_pools()
            .contains_key(&(dataflow_id.to_string(), pool_id.to_string()))
    }

    /// Machine-qualified OS id of a cross-machine pool mirror:
    /// `dora_pool_{machine_id}_{dataflow_id}_{node_id}_{counter}`, derived
    /// from a `pool_{node_id}_{counter}` shaped `shared_memory_id`. Returns
    /// `None` when the id does not match that shape. Single source of truth
    /// for the qualified name at *creation*: the mirror side records the name
    /// in [`CrossPoolEntry::mirror_shmem_name`], and the write and free paths
    /// use that record (see [`Self::cross_mirror`]). On the origin the same
    /// derivation yields the sender node's own segment, so never derive a
    /// name here to write to or unlink.
    pub fn cross_pool_shmem_name(
        machine_id: &str,
        dataflow_id: &str,
        shared_memory_id: &str,
    ) -> Option<String> {
        let (node_id, counter) = shared_memory_id
            .strip_prefix("pool_")
            .and_then(|s| s.rsplit_once('_'))?;
        // Defense in depth: `node_id`/`counter` come from the wire
        // (`PeerMessage::Register` from a peer daemon). The free path rejects names
        // containing '/' or '..' explicitly; the create/mirror path must
        // agree or a crafted id could slip past the asymmetry. glibc
        // shm_open rejects an embedded '/' today, but the guard belongs
        // at this single source of truth, which every recorded mirror name
        // comes from.
        if node_id.contains('/')
            || node_id.contains("..")
            || counter.contains('/')
            || counter.contains("..")
        {
            return None;
        }
        Some(format!(
            "dora_pool_{machine_id}_{dataflow_id}_{node_id}_{counter}"
        ))
    }
}

impl Default for TensorPoolManager {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_metadata() -> TensorPoolMetadata {
        TensorPoolMetadata {
            ptr: 0,
            size: 1024,
            dtype: "float32".into(),
            shape: vec![256],
            is_pinned: false,
            shared_memory_name: None,
            buffer_id: None,
            pinned_type: None,
            ipc_present: None,
        }
    }

    fn make_id(name: &str) -> TensorPoolId {
        TensorPoolId {
            dataflow_id: "test_df".to_string(),
            id: name.to_string(),
        }
    }

    /// The registrar's downstream consumers at registration time.
    fn readers(nodes: &[&str]) -> HashSet<String> {
        nodes.iter().map(|n| n.to_string()).collect()
    }

    /// A wire-controlled `shared_memory_id` must never smuggle a path
    /// component into the derived `/dev/shm` name (the free path rejects
    /// '/' and '..'; the create path must agree).
    #[test]
    fn cross_pool_shmem_name_rejects_path_components() {
        for evil in ["pool_a/../../b_1", "pool_.._1", "pool_a_b/1", "pool_a_..1"] {
            assert_eq!(
                TensorPoolManager::cross_pool_shmem_name("M", "df", evil),
                None,
                "id `{evil}` must be rejected"
            );
        }
        // The legitimate shape still resolves.
        assert_eq!(
            TensorPoolManager::cross_pool_shmem_name("M", "df", "pool_node_42"),
            Some("dora_pool_M_df_node_42".to_string())
        );
    }

    #[test]
    fn cleanup_cross_pools_is_scoped_to_one_dataflow() {
        // The finishing dataflow's entries go; a concurrently running
        // dataflow's — whose mirrors are still live — must not. The
        // segment unlinking this drives is covered by the daemon's
        // `finish_unlinks_own_mirrors_only`, which works on real
        // /dev/shm files; here only the bookkeeping is under test.
        let mgr = TensorPoolManager::new();
        let mirror = |name: &str| Some(format!("dora_pool_M_{name}"));
        mgr.register_cross_pool(
            "df_a".into(),
            "pool_x_1".into(),
            "origin".into(),
            mirror("x1"),
        );
        mgr.register_cross_pool("df_a".into(), "pool_y_2".into(), "target".into(), None);
        mgr.register_cross_pool(
            "df_b".into(),
            "pool_z_3".into(),
            "origin".into(),
            mirror("z3"),
        );

        mgr.cleanup_cross_pools("df_a");

        assert!(!mgr.is_cross("df_a", "pool_x_1"));
        assert!(!mgr.is_cross("df_a", "pool_y_2"));
        assert!(mgr.is_cross("df_b", "pool_z_3"));
        assert_eq!(
            mgr.cross_peer("df_b", "pool_z_3").as_deref(),
            Some("origin")
        );
    }

    /// Only a mirror entry resolves to a write target, and to the name it
    /// recorded: an origin entry's derived name would be the sender node's
    /// own segment, which the relay and direct write paths must not touch.
    #[test]
    fn cross_mirror_resolves_only_mirror_entries() {
        let mgr = TensorPoolManager::new();
        mgr.register_cross_pool("df".into(), "pool_n_0".into(), "B".into(), None);
        assert!(mgr.is_cross("df", "pool_n_0"));
        assert_eq!(mgr.cross_mirror("df", "pool_n_0"), None);
        assert_eq!(mgr.cross_mirror("df", "pool_absent_0"), None);

        mgr.register_cross_pool(
            "df".into(),
            "pool_n_0".into(),
            "A".into(),
            Some("recorded".into()),
        );
        assert_eq!(
            mgr.cross_mirror("df", "pool_n_0"),
            Some(("A".to_string(), "recorded".to_string()))
        );
    }

    /// Only entries that actually created a segment are reported as
    /// unlinked — an origin-side entry has nothing to reclaim.
    #[test]
    #[cfg(target_os = "linux")]
    fn cleanup_cross_pools_counts_only_mirror_entries() {
        let mgr = TensorPoolManager::new();
        let shmem_name = "dora_pool_M_cleanupcount_node_0";
        std::fs::write(format!("/dev/shm/{shmem_name}"), vec![0u8; 64]).unwrap();
        mgr.register_cross_pool(
            "df_c".into(),
            "pool_node_0".into(),
            "origin".into(),
            Some(shmem_name.to_string()),
        );
        mgr.register_cross_pool("df_c".into(), "pool_sender_0".into(), "target".into(), None);

        assert_eq!(mgr.cleanup_cross_pools("df_c"), 1);
        assert!(!std::path::Path::new(&format!("/dev/shm/{shmem_name}")).exists());
    }

    #[test]
    fn register_and_read() {
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        let meta = make_metadata();

        mgr.register_tensor_pool(id.clone(), meta.clone(), "node_a".into(), readers(&[]))
            .unwrap();
        let read = mgr
            .read_tensor_pool(&id, "node_a")
            .expect("pool should exist");

        assert_eq!(read.ptr, meta.ptr);
        assert_eq!(read.size, meta.size);
        assert_eq!(read.dtype, meta.dtype);
        assert_eq!(read.shape, meta.shape);
    }

    #[test]
    fn double_register_fails() {
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        let meta = make_metadata();

        mgr.register_tensor_pool(id.clone(), meta.clone(), "node_a".into(), readers(&[]))
            .unwrap();
        let err = mgr
            .register_tensor_pool(id, meta, "node_a".into(), readers(&[]))
            .unwrap_err();

        assert!(err.contains("already registered"));
    }

    #[test]
    fn cross_owner_free_succeeds() {
        // Cross-node free is the normal lifecycle: sender registers,
        // receiver frees. Both operations must succeed.
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        let meta = make_metadata();

        mgr.register_tensor_pool(id.clone(), meta, "node_a".into(), readers(&[]))
            .unwrap();
        // A different node frees the pool — this must succeed.
        mgr.free_tensor_pool(&id, "node_b").unwrap();

        // Pool should be gone after successful free.
        assert!(mgr.read_tensor_pool(&id, "node_b").is_none());
    }

    #[test]
    fn double_free_second_fails() {
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        let meta = make_metadata();

        mgr.register_tensor_pool(id.clone(), meta, "node_a".into(), readers(&[]))
            .unwrap();
        mgr.free_tensor_pool(&id, "node_a").unwrap();

        let err = mgr.free_tensor_pool(&id, "node_a").unwrap_err();
        assert!(err.contains("tensor pool not found"));
    }

    #[test]
    fn concurrent_frees_across_pools_all_succeed() {
        // `free_tensor_pool` only holds the table lock for the removal, not
        // across the shared-memory unlink. Frees on distinct pools must proceed
        // independently and leave the table empty. Metadata carries no backing
        // segment (`shared_memory_name: None`) so the test stays cross-platform.
        let mgr = TensorPoolManager::new();
        let n = 16;
        for i in 0..n {
            mgr.register_tensor_pool(
                make_id(&format!("pool-{i}")),
                make_metadata(),
                "node_a".into(),
                readers(&[]),
            )
            .unwrap();
        }

        let handles: Vec<_> = (0..n)
            .map(|i| {
                let mgr = mgr.clone();
                std::thread::spawn(move || {
                    mgr.free_tensor_pool(&make_id(&format!("pool-{i}")), "node_b")
                })
            })
            .collect();
        for h in handles {
            h.join().unwrap().expect("free should succeed");
        }
        assert_eq!(mgr.table_size(), 0);
    }

    #[test]
    fn cleanup_all_tracks_counts() {
        let mgr = TensorPoolManager::new();

        for i in 0..3 {
            mgr.register_tensor_pool(
                make_id(&format!("pool-{}", i)),
                make_metadata(),
                "node_a".into(),
                readers(&[]),
            )
            .unwrap();
        }

        let summary = mgr.cleanup_all().unwrap();
        assert_eq!(summary.unreleased_count, 3);
        assert_eq!(summary.released_count, 3);
        assert_eq!(mgr.table_size(), 0);
    }

    #[test]
    fn cleanup_all_reports_partial_release_on_failure() {
        let mgr = TensorPoolManager::new();

        // One entry frees cleanly (no backing shmem name)...
        mgr.register_tensor_pool(
            make_id("ok"),
            make_metadata(),
            "node_a".into(),
            readers(&[]),
        )
        .unwrap();
        // ...and one whose shared_memory_name fails the `dora_pool_` validation
        // in `free_shared_memory`, so its release errors.
        let mut bad_meta = make_metadata();
        bad_meta.shared_memory_name = Some("invalid_name".to_string());
        mgr.register_tensor_pool(make_id("bad"), bad_meta, "node_a".into(), readers(&[]))
            .unwrap();

        // cleanup_all must surface the failure (rather than silently claiming
        // "Successfully released") and still drain every entry from the table.
        let errors = mgr.cleanup_all().unwrap_err();
        assert_eq!(errors.len(), 1, "exactly one free should have failed");
        assert_eq!(mgr.table_size(), 0, "all entries must be removed");
    }

    #[test]
    fn table_size_tracks_entries() {
        let mgr = TensorPoolManager::new();
        assert_eq!(mgr.table_size(), 0);

        let id = make_id("pool-1");
        mgr.register_tensor_pool(id.clone(), make_metadata(), "node_a".into(), readers(&[]))
            .unwrap();
        assert_eq!(mgr.table_size(), 1);

        mgr.free_tensor_pool(&id, "node_a").unwrap();
        assert_eq!(mgr.table_size(), 0);
    }

    #[test]
    fn poison_recovery_lock_table() {
        let mgr = TensorPoolManager::new();
        // lock_table is private but accessible from a child test module.
        // Verify it returns a guard, and that operations work after release.
        {
            let _guard = mgr.lock_table();
            // Guard held; drop it before testing further operations.
        }
        assert_eq!(mgr.table_size(), 0);
    }

    #[test]
    fn cleanup_orphans_runs_without_panic() {
        // Sweep should run cleanly without panicking regardless of platform.
        TensorPoolManager::cleanup_orphans("test-dataflow-uuid", None, |_| true);
    }

    /// Two daemons on one host serve one dataflow, so both see the other's
    /// segments under the same `dora_pool_{dataflow_id}_` prefix. The sweep
    /// must unlink only its own daemon's nodes, or a finishing daemon
    /// destroys a live segment the peer daemon's consumer has not mapped
    /// yet (dora-rs/dora#2881 review).
    #[cfg(target_os = "linux")]
    #[test]
    fn cleanup_orphans_leaves_another_daemons_segments_alone() {
        // Unique per run, so concurrent tests cannot collide in /dev/shm.
        let dataflow_id = format!("test-df-{}-scoped", std::process::id());
        // (segment name, must survive the sweep)
        let files = [
            (format!("dora_pool_{dataflow_id}_local_0"), false),
            // A node id may itself contain '_', so only the last component
            // is the counter: this is node `local_with_underscore`, not
            // `local_with` or `local`.
            (
                format!("dora_pool_{dataflow_id}_local_with_underscore_7"),
                false,
            ),
            (format!("dora_pool_{dataflow_id}_remote_0"), true),
            // Not `{node}_{counter}` — attributable to nobody, so kept.
            (format!("dora_pool_{dataflow_id}_local_notacounter"), true),
            // Another dataflow entirely, even for a local node id.
            (format!("dora_pool_{dataflow_id}other_local_0"), true),
        ];
        assert_sweep(&files, || {
            TensorPoolManager::cleanup_orphans(&dataflow_id, None, |node| {
                matches!(node, "local" | "local_with_underscore")
            })
        });
    }

    /// Create each `/dev/shm` segment in `files`, run `sweep`, then check
    /// which segments survived against the expected flag. Segments are
    /// removed before asserting so a failure leaves nothing behind.
    #[cfg(target_os = "linux")]
    fn assert_sweep(files: &[(String, bool)], sweep: impl FnOnce()) {
        let segment = |name: &str| std::path::PathBuf::from(format!("/dev/shm/{name}"));
        for (file, _) in files {
            std::fs::write(segment(file), b"x").unwrap();
        }
        sweep();
        let kept: Vec<bool> = files
            .iter()
            .map(|(file, _)| segment(file).exists())
            .collect();
        for (file, _) in files {
            let _ = std::fs::remove_file(segment(file));
        }
        for ((file, expected_kept), kept) in files.iter().zip(kept) {
            assert_eq!(kept, *expected_kept, "{file}");
        }
    }

    /// A daemon with a machine id passes `DORA_MACHINE_ID` to its nodes, which
    /// then name their segments `dora_pool_{machine_id}_{dataflow_id}_...`.
    /// The sweep must reclaim those too, or a node that crashed before
    /// registering its pool leaks the segment on every machine-id deployment.
    #[cfg(target_os = "linux")]
    #[test]
    fn cleanup_orphans_reclaims_machine_qualified_segments() {
        let dataflow_id = format!("test-df-{}-machine", std::process::id());
        // (segment name, must survive the sweep)
        let files = [
            (format!("dora_pool_m1_{dataflow_id}_local_0"), false),
            (format!("dora_pool_{dataflow_id}_local_1"), false),
            // Same machine, but a node this daemon does not spawn.
            (format!("dora_pool_m1_{dataflow_id}_remote_0"), true),
            // A sibling daemon on the same host with another machine id.
            (format!("dora_pool_m2_{dataflow_id}_local_0"), true),
        ];
        assert_sweep(&files, || {
            TensorPoolManager::cleanup_orphans(&dataflow_id, Some("m1"), |node| node == "local")
        });
    }

    // -- dora#2881: pools must be reclaimed once nothing can reach them --

    #[test]
    fn registrar_exit_keeps_a_pool_a_live_reader_can_still_reach() {
        // The normal lifecycle: the sender registers a pool, sends its id
        // downstream and exits. The receiver has not opened the pool yet,
        // so `touched_by` is still just the sender — freeing here would
        // break the in-flight transfer.
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        mgr.register_tensor_pool(
            id.clone(),
            make_metadata(),
            "sender".into(),
            readers(&["recv"]),
        )
        .unwrap();

        let released = mgr.reclaim_unreachable("test_df", |node| node == "recv");

        assert!(
            released.is_empty(),
            "pool must survive: `recv` can still read it"
        );
        assert!(mgr.read_tensor_pool(&id, "recv").is_some());
    }

    #[test]
    fn pool_is_released_once_no_live_node_can_reach_it() {
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        mgr.register_tensor_pool(
            id.clone(),
            make_metadata(),
            "sender".into(),
            readers(&["recv"]),
        )
        .unwrap();

        // Both the sender and its only downstream consumer are gone.
        let released = mgr.reclaim_unreachable("test_df", |_| false);

        assert_eq!(released, vec![id.clone()]);
        assert_eq!(mgr.table_size(), 0);
    }

    #[test]
    fn a_live_reader_that_never_was_a_potential_reader_keeps_the_pool() {
        // `potential_readers` is a snapshot of the topology at registration
        // time; a node that actually opened the pool must keep it alive on
        // its own, even if it is not in that snapshot.
        let mgr = TensorPoolManager::new();
        let id = make_id("pool-1");
        mgr.register_tensor_pool(id.clone(), make_metadata(), "sender".into(), readers(&[]))
            .unwrap();
        mgr.read_tensor_pool(&id, "late_reader").unwrap();

        let released = mgr.reclaim_unreachable("test_df", |node| node == "late_reader");

        assert!(released.is_empty());
        assert_eq!(mgr.table_size(), 1);
    }

    #[test]
    fn reclaim_is_scoped_to_one_dataflow() {
        let mgr = TensorPoolManager::new();
        let mine = make_id("pool-1");
        let other = TensorPoolId {
            dataflow_id: "other_df".to_string(),
            id: "pool-1".to_string(),
        };
        mgr.register_tensor_pool(mine.clone(), make_metadata(), "sender".into(), readers(&[]))
            .unwrap();
        mgr.register_tensor_pool(
            other.clone(),
            make_metadata(),
            "sender".into(),
            readers(&[]),
        )
        .unwrap();

        let released = mgr.reclaim_unreachable("test_df", |_| false);

        assert_eq!(released, vec![mine]);
        assert!(
            mgr.read_tensor_pool(&other, "sender").is_some(),
            "a same-named pool of another dataflow must not be touched"
        );
    }

    #[test]
    fn extending_the_reader_set_only_touches_pools_the_source_can_reach() {
        let mgr = TensorPoolManager::new();
        let mine = make_id("pool-1");
        mgr.register_tensor_pool(mine.clone(), make_metadata(), "sender".into(), readers(&[]))
            .unwrap();
        let other = make_id("pool-2");
        mgr.register_tensor_pool(
            other.clone(),
            make_metadata(),
            "stranger".into(),
            readers(&[]),
        )
        .unwrap();

        // `sender` is wired to a new consumer after registering `pool-1`.
        mgr.extend_potential_readers("test_df", "sender", &readers(&["late_consumer"]));

        let released = mgr.reclaim_unreachable("test_df", |node| node == "late_consumer");
        assert_eq!(
            released,
            vec![other],
            "only the pool `sender` can reach may gain the new reader"
        );
        assert!(
            mgr.read_tensor_pool(&mine, "late_consumer").is_some(),
            "the consumer wired to `sender` must keep `pool-1` alive"
        );
    }

    #[test]
    fn cleanup_dataflow_releases_every_pool_of_that_dataflow() {
        let mgr = TensorPoolManager::new();
        for i in 0..3 {
            mgr.register_tensor_pool(
                make_id(&format!("pool-{i}")),
                make_metadata(),
                "sender".into(),
                readers(&["recv"]),
            )
            .unwrap();
        }
        let other = TensorPoolId {
            dataflow_id: "other_df".to_string(),
            id: "pool-1".to_string(),
        };
        mgr.register_tensor_pool(
            other.clone(),
            make_metadata(),
            "sender".into(),
            readers(&[]),
        )
        .unwrap();

        // A finished dataflow has no nodes left, so liveness plays no role.
        let released = mgr.cleanup_dataflow("test_df");

        assert_eq!(released.len(), 3);
        assert_eq!(mgr.table_size(), 1, "the other dataflow's pool must remain");
    }
}
