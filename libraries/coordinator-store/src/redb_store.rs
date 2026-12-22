use std::path::Path;

use dora_message::common::DaemonId;
use eyre::{Result, WrapErr, eyre};
use redb::{Database, ReadableDatabase, ReadableTable, TableDefinition};
use uuid::Uuid;

use dora_message::id::NodeId;

use crate::{BuildRecord, CoordinatorStore, DaemonInfo, DataflowRecord, validate_param_limits};

const META: TableDefinition<&str, u32> = TableDefinition::new("meta");
const DAEMONS: TableDefinition<&[u8], &[u8]> = TableDefinition::new("daemons");
const DATAFLOWS: TableDefinition<&[u8], &[u8]> = TableDefinition::new("dataflows");
const BUILDS: TableDefinition<&[u8], &[u8]> = TableDefinition::new("builds");
/// Node params table. Key: `"{uuid}\0{node_id}\0{param_key}"` (see
/// [`make_param_key`]), Value: the caller's opaque param bytes.
const NODE_PARAMS: TableDefinition<&str, &[u8]> = TableDefinition::new("node_params");
/// Deleted node params (see `CoordinatorStore::delete_node_param`), keyed
/// like [`NODE_PARAMS`], Value: the tombstone's token. `open` creates the
/// table in a store that predates it, and a binary that does not know it
/// leaves it alone, so adding it needs no [`SCHEMA_VERSION`] bump. Such a
/// binary neither clears a tombstone on `put_node_param` nor cascades it on
/// `delete_dataflow`: the replay re-checks the param row before sending a
/// delete, which keeps a stale tombstone harmless, and the rows of a deleted
/// dataflow are never read again.
const NODE_PARAM_TOMBSTONES: TableDefinition<&str, u128> =
    TableDefinition::new("node_param_tombstones");
/// Optional per-node `config:` YAML blocks for each dataflow, keyed by the
/// dataflow UUID bytes (`BTreeMap<String, String>` encoded with postcard).
///
/// Stored outside [`DATAFLOWS`] so `DATAFLOWS` rows keep the exact v5
/// positional postcard layout and existing 1.x databases open without a
/// [`SCHEMA_VERSION`] bump (same pattern as [`NODE_PARAM_TOMBSTONES`]).
const DATAFLOW_USER_CONFIGS: TableDefinition<&[u8], &[u8]> =
    TableDefinition::new("dataflow_user_configs");
/// Launch context of each dataflow (build, session, working directory,
/// events directory), keyed by the dataflow UUID bytes
/// ([`StoredLaunchContext`] encoded with postcard).
///
/// Read back after a coordinator restart so `dora restart` and auto-recovery
/// relaunch with the original paths (dora-rs/dora#3709). Kept outside
/// [`DATAFLOWS`] for the same reason as [`DATAFLOW_USER_CONFIGS`]: no
/// [`SCHEMA_VERSION`] bump, so existing 1.x stores keep opening. A dataflow
/// recorded before this table existed has no row and recovers with no launch
/// context, which is what every recovery did before.
const DATAFLOW_LAUNCH_CONTEXTS: TableDefinition<&[u8], &[u8]> =
    TableDefinition::new("dataflow_launch_contexts");

/// Bump this when the serialization format of any stored record changes.
///
/// postcard is not self-describing, so `#[serde(default)]` on a struct/enum
/// field does NOT make old persisted bytes decodable -- it only fills in the
/// field when the deserializer already knows the field is absent, which for
/// postcard's positional encoding never happens (a missing trailing field
/// reads past the end of the buffer and fails). Any change to a persisted
/// type's shape -- including adding a `#[serde(default)]` field -- MUST bump
/// this constant, so `open()` rejects old-format databases up front instead
/// of decoding old rows into errors that get silently dropped by the
/// `list_*` methods below.
const SCHEMA_VERSION: u32 = 5;
const SCHEMA_VERSION_KEY: &str = "schema_version";

/// Exact v5 wire layout stored in [`DATAFLOWS`], omitting `user_configs_yaml`
/// (which lives in [`DATAFLOW_USER_CONFIGS`]).
#[derive(serde::Serialize)]
struct StoredDataflowRecordV5Ref<'a> {
    uuid: Uuid,
    name: &'a Option<String>,
    descriptor_json: &'a str,
    status: &'a crate::DataflowStatus,
    daemon_ids: &'a [DaemonId],
    node_to_daemon: &'a std::collections::BTreeMap<String, String>,
    uv: bool,
    ready_barrier_released: bool,
    barrier_exited_before_subscribe: &'a [String],
    generation: u64,
    created_at: u64,
    updated_at: u64,
}

#[derive(serde::Deserialize)]
struct StoredDataflowRecordV5 {
    uuid: Uuid,
    name: Option<String>,
    descriptor_json: String,
    status: crate::DataflowStatus,
    daemon_ids: Vec<DaemonId>,
    node_to_daemon: std::collections::BTreeMap<String, String>,
    uv: bool,
    ready_barrier_released: bool,
    barrier_exited_before_subscribe: Vec<String>,
    generation: u64,
    created_at: u64,
    updated_at: u64,
}

/// Row layout of [`DATAFLOW_LAUNCH_CONTEXTS`]. Positional postcard: append
/// fields only together with a new table or a [`SCHEMA_VERSION`] bump.
#[derive(Default, serde::Serialize, serde::Deserialize)]
struct StoredLaunchContext {
    build_id: Option<dora_message::BuildId>,
    session_id: Option<dora_message::SessionId>,
    local_working_dir: Option<std::path::PathBuf>,
    write_events_to: Option<std::path::PathBuf>,
}

impl StoredLaunchContext {
    fn from_record(record: &DataflowRecord) -> Self {
        Self {
            build_id: record.build_id,
            session_id: record.session_id,
            local_working_dir: record.local_working_dir.clone(),
            write_events_to: record.write_events_to.clone(),
        }
    }

    fn is_empty(&self) -> bool {
        self.build_id.is_none()
            && self.session_id.is_none()
            && self.local_working_dir.is_none()
            && self.write_events_to.is_none()
    }
}

/// Decode a [`DATAFLOW_LAUNCH_CONTEXTS`] row. A corrupt row only costs the
/// launch context (recovery then starts a fresh session), so it is logged and
/// treated as absent instead of hiding the whole dataflow.
fn decode_launch_context(bytes: Option<&[u8]>) -> StoredLaunchContext {
    match bytes.map(decode::<StoredLaunchContext>) {
        Some(Ok(launch)) => launch,
        Some(Err(e)) => {
            tracing::warn!("ignoring corrupt dataflow launch context record: {e}");
            StoredLaunchContext::default()
        }
        None => StoredLaunchContext::default(),
    }
}

impl StoredDataflowRecordV5 {
    fn into_record(
        self,
        user_configs_yaml: std::collections::BTreeMap<String, String>,
        launch: StoredLaunchContext,
    ) -> DataflowRecord {
        DataflowRecord {
            uuid: self.uuid,
            name: self.name,
            descriptor_json: self.descriptor_json,
            user_configs_yaml,
            status: self.status,
            daemon_ids: self.daemon_ids,
            node_to_daemon: self.node_to_daemon,
            uv: self.uv,
            ready_barrier_released: self.ready_barrier_released,
            barrier_exited_before_subscribe: self.barrier_exited_before_subscribe,
            generation: self.generation,
            created_at: self.created_at,
            updated_at: self.updated_at,
            build_id: launch.build_id,
            session_id: launch.session_id,
            local_working_dir: launch.local_working_dir,
            write_events_to: launch.write_events_to,
        }
    }
}

/// Create `path` with owner-only permissions (`0o600`) on Unix if it does not
/// exist yet, so that the following [`Database::create`] opens an existing
/// file instead of creating one with the process umask. This closes the
/// window between creation and `set_permissions` without changing the
/// process-wide umask, which would also affect files that other threads create
/// at the same time.
///
/// An existing file is left untouched (no truncation); [`Database::create`]
/// initializes an empty file as a new database.
#[cfg(unix)]
fn create_owner_only_file(path: &Path) -> std::io::Result<()> {
    use std::os::unix::fs::OpenOptionsExt;
    std::fs::OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .mode(0o600)
        .open(path)
        .map(drop)
}

/// Persistent [`CoordinatorStore`] backed by [redb](https://docs.rs/redb).
///
/// All state is written to a single file on disk. The store is crash-safe:
/// redb uses copy-on-write B-trees that survive unexpected process termination.
pub struct RedbStore {
    db: Database,
}

impl RedbStore {
    /// Open (or create) a redb database at the given path.
    ///
    /// On first open, writes the current [`SCHEMA_VERSION`] into a `meta`
    /// table. On subsequent opens, validates that the stored version matches
    /// the compiled-in version and returns an error if they differ.
    ///
    /// The file is verified before any record is read. redb checks its page
    /// checksums only while repairing a file that was not closed cleanly, so
    /// a file damaged after a clean close (bit rot, a partial copy, an edit)
    /// would otherwise open without complaint and serve whatever the damaged
    /// pages decode to: altered records, missing records, or a panic inside
    /// redb. A damaged file is rejected with an error that carries
    /// [`crate::STORE_CORRUPT_MARKER`]. The one exception is damage redb can
    /// repair by falling back to the previous commit: the store then opens
    /// without its last write, and a warning is logged.
    pub fn open(path: &Path) -> Result<Self> {
        #[cfg(unix)]
        create_owner_only_file(path)
            .wrap_err_with(|| format!("failed to create coordinator store `{}`", path.display()))?;
        let db = open_verified(path, || {
            let mut db = Database::create(path)?;
            let intact = db.check_integrity()?;
            Ok((db, intact))
        })?;

        // Restrict file permissions to owner-only on Unix.
        // NOTE: On Windows, file permissions are governed by ACLs and not
        // enforced here. Administrators should use NTFS ACLs to restrict
        // access to the database file in production deployments.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))
                .wrap_err("failed to set redb file permissions to 0600")?;
        }

        // Ensure tables exist and check schema version.
        let txn = db
            .begin_write()
            .wrap_err("failed to begin write transaction")?;
        {
            let mut meta = txn
                .open_table(META)
                .wrap_err("failed to create meta table")?;
            let stored = meta.get(SCHEMA_VERSION_KEY)?.map(|v| v.value());
            match stored {
                Some(v) if v != SCHEMA_VERSION => {
                    return Err(eyre!(
                        "{marker}: database at `{path}` has v{v}, \
                         but this binary expects v{SCHEMA_VERSION}. \
                         Move the file aside and restart to create a fresh database, \
                         or use `--store memory` to bypass persistence.",
                        marker = crate::SCHEMA_MISMATCH_MARKER,
                        path = path.display()
                    ));
                }
                Some(_) => {} // version matches
                None => {
                    meta.insert(SCHEMA_VERSION_KEY, SCHEMA_VERSION)?;
                }
            }
        }
        txn.open_table(DAEMONS)
            .wrap_err("failed to create daemons table")?;
        txn.open_table(DATAFLOWS)
            .wrap_err("failed to create dataflows table")?;
        txn.open_table(BUILDS)
            .wrap_err("failed to create builds table")?;
        txn.open_table(NODE_PARAMS)
            .wrap_err("failed to create node_params table")?;
        txn.open_table(NODE_PARAM_TOMBSTONES)
            .wrap_err("failed to create node_param_tombstones table")?;
        txn.open_table(DATAFLOW_USER_CONFIGS)
            .wrap_err("failed to create dataflow_user_configs table")?;
        txn.open_table(DATAFLOW_LAUNCH_CONTEXTS)
            .wrap_err("failed to create dataflow_launch_contexts table")?;
        txn.commit().wrap_err("failed to commit table creation")?;

        Ok(Self { db })
    }
}

/// Turns the outcome of opening and integrity-checking the file at `path`
/// into the store's errors. `open_and_check` returns the database and whether
/// it passed the check without needing a repair.
///
/// It is a parameter so the panic arm can be tested directly: which damage
/// makes redb panic rather than return an error depends on the redb version.
fn open_verified(
    path: &Path,
    open_and_check: impl FnOnce() -> Result<(Database, bool), redb::DatabaseError>
    + std::panic::UnwindSafe,
) -> Result<Database> {
    // redb indexes into a damaged header or page without bounds checks in
    // several places, so reading a damaged file can panic it. Only this step
    // reads the file before it has been verified, so only it is caught: the
    // panic message still reaches stderr through the panic hook, but the
    // coordinator exits with the same error, and the same recovery advice, as
    // for damage that redb reports properly.
    let opened = match std::panic::catch_unwind(open_and_check) {
        Ok(opened) => opened,
        Err(panic) => {
            let message = panic
                .downcast_ref::<String>()
                .map(String::as_str)
                .or_else(|| panic.downcast_ref::<&str>().copied())
                .unwrap_or("no panic message");
            return Err(corrupt_store_error(
                path,
                &format!("redb panicked: {message}"),
            ));
        }
    };
    match opened {
        Ok((db, true)) => Ok(db),
        Ok((db, false)) => {
            tracing::warn!(
                "coordinator store `{}` failed redb's integrity check and was repaired; \
                 its most recent write may have been rolled back",
                path.display()
            );
            Ok(db)
        }
        // redb 3 dropped the v2 on-disk format, so a store written by a
        // dora built against redb 2.x cannot be read at all (#2449). redb
        // reports this as a bare "Manual upgrade required", which tells the
        // user nothing about how to recover, so translate it into the same
        // marked error a schema bump produces -- `dora up` matches the
        // marker to suggest `--recreate-store`, which archives the old file
        // rather than deleting it.
        Err(redb::DatabaseError::UpgradeRequired(version)) => Err(eyre!(
            "{marker}: database at `{path}` uses the redb v{version} file format, \
             which this binary cannot read. \
             Move the file aside and restart to create a fresh database, \
             or use `--store memory` to bypass persistence.",
            marker = crate::SCHEMA_MISMATCH_MARKER,
            path = path.display()
        )),
        Err(err) if is_corruption(&err) => Err(corrupt_store_error(path, &err.to_string())),
        Err(err) => Err(err).wrap_err("failed to open redb database"),
    }
}

/// Whether `err` says the file itself is damaged, as opposed to unavailable
/// (permissions, a lock held by another process, a failing read).
fn is_corruption(err: &redb::DatabaseError) -> bool {
    match err {
        redb::DatabaseError::Storage(redb::StorageError::Corrupted(_)) => true,
        // A header that is cut short, or that lacks redb's magic number.
        redb::DatabaseError::Storage(redb::StorageError::Io(io)) => matches!(
            io.kind(),
            std::io::ErrorKind::UnexpectedEof | std::io::ErrorKind::InvalidData
        ),
        _ => false,
    }
}

fn corrupt_store_error(path: &Path, detail: &str) -> eyre::Report {
    eyre!(
        "{marker}: database at `{path}` is damaged or is not a redb database ({detail}). \
         Move the file aside and restart to create a fresh database, \
         or use `--store memory` to bypass persistence.",
        marker = crate::STORE_CORRUPT_MARKER,
        path = path.display()
    )
}

// ---------------------------------------------------------------------------
// Serialisation helpers
// ---------------------------------------------------------------------------

/// Maximum size of a single serialized record. `decode` refuses to *read*
/// beyond this, and `encode` refuses to *write* beyond it. The two limits must
/// match: a record that encodes larger than `decode` will accept is silently
/// unreadable — `put_dataflow` would persist it, but every later
/// `get_dataflow` returns a decode error and `list_dataflows` skips it as
/// "corrupt" (dora-rs/dora#2027), dropping a perfectly valid dataflow from
/// startup recovery. Guarding at write time turns that silent data loss into an
/// explicit error at the source.
const MAX_RECORD_BYTES: usize = 64 * 1024 * 1024;

/// The one place the limit is applied, so `encode` and `decode` cannot drift.
fn check_record_size(len: usize, direction: &str) -> Result<()> {
    if len > MAX_RECORD_BYTES {
        eyre::bail!(
            "record too large to {direction}: {len} bytes exceeds the {MAX_RECORD_BYTES}-byte limit"
        );
    }
    Ok(())
}

fn encode<T: serde::Serialize>(value: &T) -> Result<Vec<u8>> {
    let bytes = dora_message::encode(value).map_err(|e| eyre!("encode error: {e}"))?;
    check_record_size(bytes.len(), "store")?;
    Ok(bytes)
}

fn decode<T: serde::de::DeserializeOwned>(bytes: &[u8]) -> Result<T> {
    // The codec has no built-in decode cap, so mirror `encode`'s limit here.
    check_record_size(bytes.len(), "read").map_err(|e| eyre!("decode error: {e}"))?;
    dora_message::decode(bytes).map_err(|e| eyre!("decode error: {e:#}"))
}

// ---------------------------------------------------------------------------
// CoordinatorStore implementation
// ---------------------------------------------------------------------------

impl CoordinatorStore for RedbStore {
    // -- Daemon registry --

    fn register_daemon(&self, info: DaemonInfo) -> Result<()> {
        let key = encode(&info.daemon_id)?;
        let value = encode(&info)?;
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(DAEMONS)?;
            table.insert(key.as_slice(), value.as_slice())?;
        }
        txn.commit()?;
        Ok(())
    }

    fn unregister_daemon(&self, id: &DaemonId) -> Result<()> {
        let key = encode(id)?;
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(DAEMONS)?;
            table.remove(key.as_slice())?;
        }
        txn.commit()?;
        Ok(())
    }

    fn list_daemons(&self) -> Result<Vec<DaemonInfo>> {
        let txn = self.db.begin_read()?;
        let table = txn.open_table(DAEMONS)?;
        let mut result = Vec::new();
        for entry in table.iter()? {
            let (_, value) = entry?;
            // Skip a single undeserializable row rather than failing the whole
            // listing — one corrupt record must not disable startup recovery /
            // `dora list` / `clean` (dora-rs/dora#2027).
            match decode(value.value()) {
                Ok(record) => result.push(record),
                Err(e) => tracing::warn!("skipping corrupt daemon record: {e}"),
            }
        }
        Ok(result)
    }

    fn get_daemon(&self, id: &DaemonId) -> Result<Option<DaemonInfo>> {
        let key = encode(id)?;
        let txn = self.db.begin_read()?;
        let table = txn.open_table(DAEMONS)?;
        match table.get(key.as_slice())? {
            Some(value) => Ok(Some(decode(value.value())?)),
            None => Ok(None),
        }
    }

    fn get_daemon_by_machine(&self, machine_id: &str) -> Result<Option<DaemonId>> {
        // Scan -- daemon count is small (single digits).
        let daemons = self.list_daemons()?;
        Ok(daemons
            .into_iter()
            .find(|info| info.daemon_id.matches_machine_id(machine_id))
            .map(|info| info.daemon_id))
    }

    // -- Dataflow state --

    fn put_dataflow(&self, record: &DataflowRecord) -> Result<()> {
        let key: &[u8] = record.uuid.as_bytes();
        let v5_row = StoredDataflowRecordV5Ref {
            uuid: record.uuid,
            name: &record.name,
            descriptor_json: &record.descriptor_json,
            status: &record.status,
            daemon_ids: &record.daemon_ids,
            node_to_daemon: &record.node_to_daemon,
            uv: record.uv,
            ready_barrier_released: record.ready_barrier_released,
            barrier_exited_before_subscribe: &record.barrier_exited_before_subscribe,
            generation: record.generation,
            created_at: record.created_at,
            updated_at: record.updated_at,
        };
        let value = encode(&v5_row)?;
        let configs_bytes = if record.user_configs_yaml.is_empty() {
            None
        } else {
            Some(encode(&record.user_configs_yaml)?)
        };
        let launch = StoredLaunchContext::from_record(record);
        let launch_bytes = if launch.is_empty() {
            None
        } else {
            Some(encode(&launch)?)
        };
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(DATAFLOWS)?;
            table.insert(key, value.as_slice())?;
            let mut configs = txn.open_table(DATAFLOW_USER_CONFIGS)?;
            match &configs_bytes {
                Some(bytes) => {
                    configs.insert(key, bytes.as_slice())?;
                }
                None => {
                    configs.remove(key)?;
                }
            }
            let mut launches = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS)?;
            match &launch_bytes {
                Some(bytes) => {
                    launches.insert(key, bytes.as_slice())?;
                }
                None => {
                    launches.remove(key)?;
                }
            }
        }
        txn.commit()?;
        Ok(())
    }

    fn get_dataflow(&self, uuid: &Uuid) -> Result<Option<DataflowRecord>> {
        let key: &[u8] = uuid.as_bytes();
        let txn = self.db.begin_read()?;
        let table = txn.open_table(DATAFLOWS)?;
        match table.get(key)? {
            Some(value) => {
                let row: StoredDataflowRecordV5 = decode(value.value())?;
                let configs_table = txn.open_table(DATAFLOW_USER_CONFIGS)?;
                let user_configs_yaml = match configs_table.get(key)? {
                    Some(bytes) => decode(bytes.value())?,
                    None => Default::default(),
                };
                let launch_table = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS)?;
                let launch = decode_launch_context(
                    launch_table.get(key)?.as_ref().map(|bytes| bytes.value()),
                );
                Ok(Some(row.into_record(user_configs_yaml, launch)))
            }
            None => Ok(None),
        }
    }

    fn list_dataflows(&self) -> Result<Vec<DataflowRecord>> {
        let txn = self.db.begin_read()?;
        let table = txn.open_table(DATAFLOWS)?;
        let configs_table = txn.open_table(DATAFLOW_USER_CONFIGS)?;
        let launch_table = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS)?;
        let mut result = Vec::new();
        for entry in table.iter()? {
            let (key, value) = entry?;
            // Skip a single undeserializable row rather than failing the whole
            // listing — one corrupt record must not disable startup recovery /
            // `dora list` / `clean` (dora-rs/dora#2027).
            match decode::<StoredDataflowRecordV5>(value.value()) {
                Ok(row) => {
                    let user_configs_yaml = match configs_table.get(key.value())? {
                        Some(bytes) => match decode(bytes.value()) {
                            Ok(map) => map,
                            Err(e) => {
                                tracing::warn!(
                                    "skipping corrupt dataflow user_configs_yaml record: {e}"
                                );
                                continue;
                            }
                        },
                        None => Default::default(),
                    };
                    let launch = decode_launch_context(
                        launch_table
                            .get(key.value())?
                            .as_ref()
                            .map(|bytes| bytes.value()),
                    );
                    result.push(row.into_record(user_configs_yaml, launch));
                }
                Err(e) => tracing::warn!("skipping corrupt dataflow record: {e}"),
            }
        }
        Ok(result)
    }

    fn delete_dataflow(&self, uuid: &Uuid) -> Result<()> {
        let key: &[u8] = uuid.as_bytes();
        // All node-param rows for a dataflow share the prefix
        // "<uuid><sep>" — see `make_param_key`. Cascade-deleting them
        // in the same write txn keeps `delete_dataflow` atomic and
        // prevents orphan rows accumulating in NODE_PARAMS when
        // `dora clean` removes a dataflow.
        let (param_start, param_end) = make_dataflow_param_range(uuid);
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(DATAFLOWS)?;
            table.remove(key)?;
            let mut configs = txn.open_table(DATAFLOW_USER_CONFIGS)?;
            configs.remove(key)?;
            let mut launches = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS)?;
            launches.remove(key)?;
        }
        {
            let mut params = txn.open_table(NODE_PARAMS)?;
            // Bounded range: an open-ended `start..` would make `retain_in`
            // visit every row of every dataflow sorted after this one.
            params.retain_in(param_start.as_str()..param_end.as_str(), |_, _| false)?;
            let mut tombstones = txn.open_table(NODE_PARAM_TOMBSTONES)?;
            tombstones.retain_in(param_start.as_str()..param_end.as_str(), |_, _| false)?;
        }
        txn.commit()?;
        Ok(())
    }

    // -- Build state --

    fn put_build(&self, record: &BuildRecord) -> Result<()> {
        let key: &[u8] = record.build_id.as_bytes();
        let value = encode(record)?;
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(BUILDS)?;
            table.insert(key, value.as_slice())?;
        }
        txn.commit()?;
        Ok(())
    }

    fn get_build(&self, build_id: &Uuid) -> Result<Option<BuildRecord>> {
        let key: &[u8] = build_id.as_bytes();
        let txn = self.db.begin_read()?;
        let table = txn.open_table(BUILDS)?;
        match table.get(key)? {
            Some(value) => Ok(Some(decode(value.value())?)),
            None => Ok(None),
        }
    }

    fn list_builds(&self) -> Result<Vec<BuildRecord>> {
        let txn = self.db.begin_read()?;
        let table = txn.open_table(BUILDS)?;
        let mut result = Vec::new();
        for entry in table.iter()? {
            let (_, value) = entry?;
            // Skip a single undeserializable row rather than failing the whole
            // listing — one corrupt record must not disable startup recovery /
            // `dora list` / `clean` (dora-rs/dora#2027).
            match decode(value.value()) {
                Ok(record) => result.push(record),
                Err(e) => tracing::warn!("skipping corrupt build record: {e}"),
            }
        }
        Ok(result)
    }

    fn delete_build(&self, build_id: &Uuid) -> Result<()> {
        let key: &[u8] = build_id.as_bytes();
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(BUILDS)?;
            table.remove(key)?;
        }
        txn.commit()?;
        Ok(())
    }

    // -- Node parameters --

    fn put_node_param(
        &self,
        dataflow_id: &Uuid,
        node_id: &NodeId,
        key: &str,
        value: &[u8],
    ) -> Result<()> {
        validate_param_limits(key, value)?;
        let param_key = make_param_key(dataflow_id, node_id, key)?;
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(NODE_PARAMS)?;
            table.insert(param_key.as_str(), value)?;
            txn.open_table(NODE_PARAM_TOMBSTONES)?
                .remove(param_key.as_str())?;
        }
        txn.commit()?;
        Ok(())
    }

    fn get_node_param(
        &self,
        dataflow_id: &Uuid,
        node_id: &NodeId,
        key: &str,
    ) -> Result<Option<Vec<u8>>> {
        let param_key = make_param_key(dataflow_id, node_id, key)?;
        let txn = self.db.begin_read()?;
        let table = txn.open_table(NODE_PARAMS)?;
        match table.get(param_key.as_str())? {
            Some(value) => Ok(Some(value.value().to_vec())),
            None => Ok(None),
        }
    }

    fn list_node_params(
        &self,
        dataflow_id: &Uuid,
        node_id: &NodeId,
    ) -> Result<Vec<(String, Vec<u8>)>> {
        let prefix = make_param_prefix(dataflow_id, node_id)?;
        let txn = self.db.begin_read()?;
        let table = txn.open_table(NODE_PARAMS)?;
        let mut result = Vec::new();
        // Range scan: keys are sorted, so we start at the prefix and stop
        // when keys no longer match.
        for entry in table.range(prefix.as_str()..)? {
            let (key, value) = entry?;
            let key_str = key.value();
            match key_str.strip_prefix(&prefix) {
                Some(param_key) => {
                    result.push((param_key.to_string(), value.value().to_vec()));
                }
                None => break,
            }
        }
        Ok(result)
    }

    fn delete_node_param(&self, dataflow_id: &Uuid, node_id: &NodeId, key: &str) -> Result<()> {
        let param_key = make_param_key(dataflow_id, node_id, key)?;
        let txn = self.db.begin_write()?;
        {
            let mut table = txn.open_table(NODE_PARAMS)?;
            if table.remove(param_key.as_str())?.is_some() {
                txn.open_table(NODE_PARAM_TOMBSTONES)?
                    .insert(param_key.as_str(), Uuid::now_v7().as_u128())?;
            }
        }
        txn.commit()?;
        Ok(())
    }

    fn list_node_param_tombstones(
        &self,
        dataflow_id: &Uuid,
        node_id: &NodeId,
    ) -> Result<Vec<(String, Uuid)>> {
        let prefix = make_param_prefix(dataflow_id, node_id)?;
        let txn = self.db.begin_read()?;
        let table = txn.open_table(NODE_PARAM_TOMBSTONES)?;
        let mut result = Vec::new();
        for entry in table.range(prefix.as_str()..)? {
            let (key, token) = entry?;
            match key.value().strip_prefix(&prefix) {
                Some(param_key) => {
                    result.push((param_key.to_string(), Uuid::from_u128(token.value())))
                }
                None => break,
            }
        }
        Ok(result)
    }

    fn clear_node_param_tombstone(
        &self,
        dataflow_id: &Uuid,
        node_id: &NodeId,
        key: &str,
        token: Uuid,
    ) -> Result<()> {
        let param_key = make_param_key(dataflow_id, node_id, key)?;
        let txn = self.db.begin_write()?;
        let matches = {
            let mut table = txn.open_table(NODE_PARAM_TOMBSTONES)?;
            let current = table.get(param_key.as_str())?.map(|t| t.value());
            current == Some(token.as_u128()) && table.remove(param_key.as_str())?.is_some()
        };
        if matches {
            txn.commit()?;
        } else {
            txn.abort()?;
        }
        Ok(())
    }
}

/// Separator used in redb composite keys. Node IDs and param keys must not
/// contain this character to prevent key collisions.
const KEY_SEPARATOR: char = '\0';

/// Check that a string component does not contain the key separator.
fn check_no_separator(s: &str, label: &str) -> Result<()> {
    if s.contains(KEY_SEPARATOR) {
        eyre::bail!("{label} must not contain null bytes");
    }
    Ok(())
}

/// Build a composite redb key: `"{dataflow_id}\0{node_id}\0{key}"`.
fn make_param_key(dataflow_id: &Uuid, node_id: &NodeId, key: &str) -> Result<String> {
    let node_str: &str = AsRef::<str>::as_ref(node_id);
    check_no_separator(node_str, "node_id")?;
    check_no_separator(key, "param key")?;
    Ok(format!(
        "{dataflow_id}{sep}{node_str}{sep}{key}",
        sep = KEY_SEPARATOR
    ))
}

/// Build the prefix for listing params: `"{dataflow_id}\0{node_id}\0"`.
fn make_param_prefix(dataflow_id: &Uuid, node_id: &NodeId) -> Result<String> {
    let node_str: &str = AsRef::<str>::as_ref(node_id);
    check_no_separator(node_str, "node_id")?;
    Ok(format!(
        "{dataflow_id}{sep}{node_str}{sep}",
        sep = KEY_SEPARATOR
    ))
}

/// Half-open key range `[start, end)` covering exactly the node-param rows
/// of one dataflow. Every such key starts with `"{dataflow_id}\0"`; the end
/// bound replaces the separator with the next code point (`\u{1}`), which
/// sorts after all of them and before any other dataflow's keys.
fn make_dataflow_param_range(dataflow_id: &Uuid) -> (String, String) {
    const AFTER_SEPARATOR: char = '\u{1}';
    const _: () = assert!(AFTER_SEPARATOR as u32 == KEY_SEPARATOR as u32 + 1);
    (
        format!("{dataflow_id}{KEY_SEPARATOR}"),
        format!("{dataflow_id}{AFTER_SEPARATOR}"),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_store() -> (RedbStore, tempfile::TempDir) {
        let dir = tempfile::tempdir().unwrap();
        let store = RedbStore::open(&dir.path().join("test.redb")).unwrap();
        (store, dir)
    }

    /// The store file is created owner-only from the start (not just after the
    /// later `set_permissions`), and an existing file is not truncated.
    #[cfg(unix)]
    #[test]
    fn create_owner_only_file_sets_mode_and_keeps_contents() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("new.redb");
        create_owner_only_file(&path).unwrap();
        let mode = std::fs::metadata(&path).unwrap().permissions().mode();
        assert_eq!(mode & 0o777, 0o600, "mode was {mode:o}");

        std::fs::write(&path, b"existing").unwrap();
        create_owner_only_file(&path).unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"existing");
    }

    /// A record that serializes beyond `MAX_RECORD_BYTES` is rejected at write
    /// time (`encode`) rather than persisted and then silently skipped as
    /// "corrupt" by the `list_*` recovery paths. Write and read limits must
    /// stay symmetric — see the `MAX_RECORD_BYTES` doc (dora-rs/dora#2027).
    #[test]
    fn encode_rejects_record_larger_than_decode_limit() {
        // Serializes to just over the limit (raw bytes + a small length prefix),
        // exactly the size `decode`'s `with_limit` would refuse to read back.
        let oversized = vec![0u8; MAX_RECORD_BYTES + 1];
        let err = encode(&oversized).unwrap_err();
        assert!(
            err.to_string().contains("too large"),
            "expected 'too large' error, got: {err}"
        );

        // A normal-sized record still encodes and round-trips.
        let small = vec![1u8, 2, 3];
        let bytes = encode(&small).unwrap();
        let decoded: Vec<u8> = decode(&bytes).unwrap();
        assert_eq!(decoded, small);
    }

    #[test]
    fn daemon_crud() {
        let (store, _dir) = temp_store();
        let id = DaemonId::new(Some("machine-1".into()));
        let info = DaemonInfo {
            daemon_id: id.clone(),
            machine_id: Some("machine-1".into()),
            labels: Default::default(),
        };

        store.register_daemon(info.clone()).unwrap();
        assert!(store.get_daemon(&id).unwrap().is_some());
        assert_eq!(store.list_daemons().unwrap().len(), 1);
        assert!(store.get_daemon_by_machine("machine-1").unwrap().is_some());

        store.unregister_daemon(&id).unwrap();
        assert!(store.get_daemon(&id).unwrap().is_none());
        assert!(store.list_daemons().unwrap().is_empty());
    }

    #[test]
    fn dataflow_crud() {
        let (store, _dir) = temp_store();
        let uuid = Uuid::new_v4();
        let record = DataflowRecord {
            uuid,
            name: Some("test-flow".into()),
            descriptor_json: "nodes: []".into(),
            user_configs_yaml: Default::default(),
            status: crate::DataflowStatus::Pending,
            daemon_ids: vec![],
            generation: 0,
            created_at: 1000,
            updated_at: 1000,
            node_to_daemon: Default::default(),
            uv: false,
            ready_barrier_released: false,
            barrier_exited_before_subscribe: Vec::new(),
            build_id: None,
            session_id: None,
            local_working_dir: None,
            write_events_to: None,
        };

        store.put_dataflow(&record).unwrap();
        let loaded = store.get_dataflow(&uuid).unwrap().unwrap();
        assert_eq!(loaded.uuid, uuid);
        assert_eq!(loaded.name.as_deref(), Some("test-flow"));
        assert_eq!(loaded.status, crate::DataflowStatus::Pending);

        assert_eq!(store.list_dataflows().unwrap().len(), 1);

        store.delete_dataflow(&uuid).unwrap();
        assert!(store.get_dataflow(&uuid).unwrap().is_none());
    }

    #[test]
    fn build_crud() {
        let (store, _dir) = temp_store();
        let id = Uuid::new_v4();
        let record = BuildRecord {
            build_id: id,
            status: crate::BuildStatus::Pending,
            errors: vec![],
            created_at: 2000,
            updated_at: 2000,
        };

        store.put_build(&record).unwrap();
        let loaded = store.get_build(&id).unwrap().unwrap();
        assert_eq!(loaded.build_id, id);
        assert_eq!(loaded.status, crate::BuildStatus::Pending);

        store.delete_build(&id).unwrap();
        assert!(store.get_build(&id).unwrap().is_none());
    }

    #[test]
    fn list_dataflows_skips_corrupt_row() {
        // #2027: a single undeserializable row must not fail the whole listing
        // (which would disable startup recovery + `dora list` / `clean`); the
        // healthy rows must still be returned.
        let (store, _dir) = temp_store();

        let uuid = Uuid::new_v4();
        store
            .put_dataflow(&DataflowRecord {
                uuid,
                name: Some("healthy".into()),
                descriptor_json: "nodes: []".into(),
                user_configs_yaml: Default::default(),
                status: crate::DataflowStatus::Pending,
                daemon_ids: vec![],
                generation: 0,
                created_at: 1,
                updated_at: 1,
                node_to_daemon: Default::default(),
                uv: false,
                ready_barrier_released: false,
                barrier_exited_before_subscribe: Vec::new(),
                build_id: None,
                session_id: None,
                local_working_dir: None,
                write_events_to: None,
            })
            .unwrap();

        // Inject a corrupt row directly (value bytes that don't decode).
        {
            let txn = store.db.begin_write().unwrap();
            {
                let mut table = txn.open_table(DATAFLOWS).unwrap();
                let bad_key = Uuid::new_v4();
                table
                    .insert(
                        bad_key.as_bytes().as_slice(),
                        [0xFFu8, 0xFF, 0xFF].as_slice(),
                    )
                    .unwrap();
            }
            txn.commit().unwrap();
        }

        let flows = store.list_dataflows().unwrap();
        assert_eq!(
            flows.len(),
            1,
            "corrupt row must be skipped and the healthy row returned"
        );
        assert_eq!(flows[0].uuid, uuid);
    }

    /// #2471: `#[serde(default)]` on `DataflowStatus::Failed::terminal` does NOT
    /// make encoded bytes from before the field existed decodable --
    /// postcard is positional, not self-describing. `status` is not the last
    /// field of `DataflowRecord`, so a missing `terminal` byte doesn't reliably
    /// fail to decode the way a standalone `DataflowStatus` would: the decoder
    /// instead reads the next record field's first byte as `terminal` and keeps
    /// going, shifted by one byte, into `daemon_ids`/`node_to_daemon`/`uv`/
    /// `generation`/timestamps. Depending on the field values that land on
    /// each shifted position, this either surfaces much later as a confusing,
    /// unrelated decode error (a bad-bool or bad-length failure on one of the
    /// shifted trailing fields -- nothing about it points at `terminal` or
    /// `status`) or -- for other field-value combinations -- could silently
    /// succeed with a structurally valid but corrupted record.
    /// Neither outcome is the clean, predictable "missing field" failure the
    /// `terminal` doc comment implies, and both confirm the actual safety net
    /// is the `SCHEMA_VERSION` bump: a database written before `terminal`
    /// existed carries the pre-bump version and is rejected at `open()` (see
    /// `older_schema_version_is_rejected`), so `list_dataflows`/`get_dataflow`
    /// never reach this undecodable-or-corrupted row in the first place.
    #[test]
    fn old_dataflow_record_without_terminal_field_misdecodes_silently() {
        // Mirrors `DataflowStatus` variant-for-variant, except `Failed` has no
        // `terminal` field -- i.e. the exact byte layout written by a
        // pre-#1854 coordinator.
        #[derive(serde::Serialize)]
        #[allow(dead_code)]
        enum OldDataflowStatus {
            Pending,
            Running,
            Recovering,
            Stopping,
            Succeeded,
            Failed { error: String },
        }

        // Mirrors `DataflowRecord` field-for-field, using `OldDataflowStatus`
        // for `status` -- the exact pre-#1854 `DataflowRecord` byte layout.
        #[derive(serde::Serialize)]
        struct OldDataflowRecord {
            uuid: Uuid,
            name: Option<String>,
            descriptor_json: String,
            status: OldDataflowStatus,
            daemon_ids: Vec<DaemonId>,
            node_to_daemon: std::collections::BTreeMap<String, String>,
            uv: bool,
            generation: u64,
            created_at: u64,
            updated_at: u64,
        }

        let uuid = Uuid::new_v4();
        let old_record = OldDataflowRecord {
            uuid,
            name: None,
            descriptor_json: "nodes: []".into(),
            status: OldDataflowStatus::Failed {
                error: "boom".into(),
            },
            daemon_ids: vec![], // empty -> length-prefix byte is 0x00
            node_to_daemon: Default::default(),
            uv: false,
            generation: 42,
            created_at: 1000,
            updated_at: 2000,
        };
        let old_bytes = dora_message::encode(&old_record).unwrap();

        // Decoding as the current `DataflowRecord` must NOT reproduce the
        // encoded values: it either errors out on a shifted trailing field
        // (with nothing in the message mentioning `terminal`), or --
        // for other field-value combinations -- silently misdecodes into a
        // structurally valid but wrong record. Either outcome is unsafe to
        // serve from `list_dataflows`/`get_dataflow`, which is exactly why old
        // databases must be rejected at `open()` instead.
        match decode::<crate::DataflowRecord>(&old_bytes) {
            Err(_) => {} // the common case for these field values; see doc comment above
            Ok(decoded) => {
                assert_eq!(decoded.uuid, uuid, "fields before `status` are unaffected");
                assert!(
                    decoded.generation != 42
                        || decoded.created_at != 1000
                        || decoded.updated_at != 2000,
                    "decode succeeded AND reproduced the original trailing fields -- \
                     the byte-shift this test exists to demonstrate did not occur; \
                     re-check postcard's encoding of an empty Vec/BTreeMap length prefix"
                );
            }
        }
    }

    #[test]
    fn dataflow_update_persists() {
        let (store, _dir) = temp_store();
        let uuid = Uuid::new_v4();
        let mut record = DataflowRecord {
            uuid,
            name: None,
            descriptor_json: "nodes: []".into(),
            user_configs_yaml: Default::default(),
            status: crate::DataflowStatus::Pending,
            daemon_ids: vec![],
            generation: 0,
            created_at: 1000,
            updated_at: 1000,
            node_to_daemon: Default::default(),
            uv: false,
            ready_barrier_released: false,
            barrier_exited_before_subscribe: Vec::new(),
            build_id: None,
            session_id: None,
            local_working_dir: None,
            write_events_to: None,
        };

        store.put_dataflow(&record).unwrap();

        record.status = crate::DataflowStatus::Running;
        record.generation = 1;
        record.updated_at = 2000;
        store.put_dataflow(&record).unwrap();

        let loaded = store.get_dataflow(&uuid).unwrap().unwrap();
        assert_eq!(loaded.status, crate::DataflowStatus::Running);
        assert_eq!(loaded.generation, 1);
    }

    #[test]
    fn persistence_across_reopen() {
        let dir = tempfile::tempdir().unwrap();
        let db_path = dir.path().join("persist.redb");
        let uuid = Uuid::new_v4();

        {
            let store = RedbStore::open(&db_path).unwrap();
            let record = DataflowRecord {
                uuid,
                name: Some("persistent".into()),
                descriptor_json: "nodes: []".into(),
                user_configs_yaml: Default::default(),
                status: crate::DataflowStatus::Running,
                daemon_ids: vec![],
                generation: 1,
                created_at: 1000,
                updated_at: 2000,
                node_to_daemon: Default::default(),
                uv: false,
                ready_barrier_released: false,
                barrier_exited_before_subscribe: Vec::new(),
                build_id: None,
                session_id: None,
                local_working_dir: None,
                write_events_to: None,
            };
            store.put_dataflow(&record).unwrap();
        }

        // Reopen the database -- simulates coordinator restart.
        {
            let store = RedbStore::open(&db_path).unwrap();
            let loaded = store.get_dataflow(&uuid).unwrap().unwrap();
            assert_eq!(loaded.name.as_deref(), Some("persistent"));
            assert_eq!(loaded.status, crate::DataflowStatus::Running);
            assert!(loaded.user_configs_yaml.is_empty());
        }
    }

    /// The launch context lives in `DATAFLOW_LAUNCH_CONTEXTS`, so it survives
    /// the reopen a coordinator restart performs (dora-rs/dora#3709), is
    /// cleared when a record without one overwrites it, and is removed with
    /// the dataflow.
    #[test]
    fn launch_context_survives_reopen() {
        let dir = tempfile::tempdir().unwrap();
        let db_path = dir.path().join("launch.redb");
        let uuid = Uuid::new_v4();
        let session_id = dora_message::SessionId::generate();
        let build_id = dora_message::BuildId::generate();
        let working_dir = std::path::PathBuf::from("/home/user/project");
        let events_dir = std::path::PathBuf::from("/home/user/events");
        let record = DataflowRecord {
            uuid,
            name: None,
            descriptor_json: "nodes: []".into(),
            user_configs_yaml: Default::default(),
            status: crate::DataflowStatus::Running,
            daemon_ids: vec![],
            generation: 1,
            created_at: 1,
            updated_at: 2,
            node_to_daemon: Default::default(),
            uv: false,
            ready_barrier_released: false,
            barrier_exited_before_subscribe: Vec::new(),
            build_id: Some(build_id),
            session_id: Some(session_id),
            local_working_dir: Some(working_dir.clone()),
            write_events_to: Some(events_dir.clone()),
        };

        {
            let store = RedbStore::open(&db_path).unwrap();
            store.put_dataflow(&record).unwrap();
        }

        let store = RedbStore::open(&db_path).unwrap();
        for loaded in [
            store.get_dataflow(&uuid).unwrap().unwrap(),
            store.list_dataflows().unwrap().remove(0),
        ] {
            assert_eq!(loaded.build_id, Some(build_id));
            assert_eq!(loaded.session_id, Some(session_id));
            assert_eq!(
                loaded.local_working_dir.as_deref(),
                Some(working_dir.as_path())
            );
            assert_eq!(
                loaded.write_events_to.as_deref(),
                Some(events_dir.as_path())
            );
        }

        let launch_row_exists = |store: &RedbStore| {
            let txn = store.db.begin_read().unwrap();
            let table = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS).unwrap();
            table.get(uuid.as_bytes().as_slice()).unwrap().is_some()
        };

        // A record with no launch context drops the stale row.
        let cleared = DataflowRecord {
            build_id: None,
            session_id: None,
            local_working_dir: None,
            write_events_to: None,
            ..record
        };
        store.put_dataflow(&cleared).unwrap();
        assert!(!launch_row_exists(&store));
        assert_eq!(store.get_dataflow(&uuid).unwrap().unwrap().session_id, None);

        // Deleting the dataflow removes its launch row too.
        store
            .put_dataflow(&DataflowRecord {
                session_id: Some(session_id),
                ..cleared
            })
            .unwrap();
        assert!(launch_row_exists(&store));
        store.delete_dataflow(&uuid).unwrap();
        assert!(!launch_row_exists(&store));
    }

    /// A corrupt launch row costs only the launch context, not the dataflow.
    #[test]
    fn corrupt_launch_context_falls_back_to_none() {
        let dir = tempfile::tempdir().unwrap();
        let store = RedbStore::open(&dir.path().join("corrupt-launch.redb")).unwrap();
        let uuid = Uuid::new_v4();
        store
            .put_dataflow(&DataflowRecord {
                uuid,
                name: None,
                descriptor_json: "nodes: []".into(),
                user_configs_yaml: Default::default(),
                status: crate::DataflowStatus::Running,
                daemon_ids: vec![],
                generation: 1,
                created_at: 1,
                updated_at: 1,
                node_to_daemon: Default::default(),
                uv: false,
                ready_barrier_released: false,
                barrier_exited_before_subscribe: Vec::new(),
                build_id: None,
                session_id: None,
                local_working_dir: None,
                write_events_to: None,
            })
            .unwrap();
        {
            let txn = store.db.begin_write().unwrap();
            {
                let mut table = txn.open_table(DATAFLOW_LAUNCH_CONTEXTS).unwrap();
                table
                    .insert(uuid.as_bytes().as_slice(), [0xffu8; 3].as_slice())
                    .unwrap();
            }
            txn.commit().unwrap();
        }

        let loaded = store.get_dataflow(&uuid).unwrap().unwrap();
        assert_eq!(loaded.session_id, None);
        assert_eq!(store.list_dataflows().unwrap().len(), 1);
    }

    #[test]
    fn dataflow_user_configs_yaml_roundtrips_in_redb() {
        let dir = tempfile::tempdir().unwrap();
        let db_path = dir.path().join("user-configs.redb");
        let uuid_empty = Uuid::new_v4();
        let uuid_rich = Uuid::new_v4();
        let rich_yaml = "limit: .inf\ntagged: !secret abc\n[1, 2]: x\n".to_string();

        {
            let store = RedbStore::open(&db_path).unwrap();
            let empty_record = DataflowRecord {
                uuid: uuid_empty,
                name: Some("no-config".into()),
                descriptor_json: r#"{"nodes":[]}"#.into(),
                user_configs_yaml: Default::default(),
                build_id: None,
                session_id: None,
                local_working_dir: None,
                write_events_to: None,
                status: crate::DataflowStatus::Running,
                daemon_ids: vec![],
                generation: 1,
                created_at: 1000,
                updated_at: 2000,
                node_to_daemon: Default::default(),
                uv: false,
                ready_barrier_released: false,
                barrier_exited_before_subscribe: Vec::new(),
            };
            let rich_record = DataflowRecord {
                uuid: uuid_rich,
                name: Some("with-config".into()),
                descriptor_json: r#"{"nodes":[]}"#.into(),
                user_configs_yaml: std::collections::BTreeMap::from([(
                    "worker".to_string(),
                    rich_yaml.clone(),
                )]),
                status: crate::DataflowStatus::Running,
                daemon_ids: vec![],
                generation: 1,
                created_at: 1000,
                updated_at: 2000,
                node_to_daemon: Default::default(),
                uv: false,
                ready_barrier_released: false,
                barrier_exited_before_subscribe: Vec::new(),
                build_id: None,
                session_id: None,
                local_working_dir: None,
                write_events_to: None,
            };
            store.put_dataflow(&empty_record).unwrap();
            store.put_dataflow(&rich_record).unwrap();
        }

        {
            let store = RedbStore::open(&db_path).unwrap();
            let loaded_empty = store.get_dataflow(&uuid_empty).unwrap().unwrap();
            assert!(loaded_empty.user_configs_yaml.is_empty());
            let loaded_rich = store.get_dataflow(&uuid_rich).unwrap().unwrap();
            assert_eq!(
                loaded_rich.user_configs_yaml.get("worker"),
                Some(&rich_yaml)
            );
            assert_eq!(store.list_dataflows().unwrap().len(), 2);

            // Overwriting with an empty `user_configs_yaml` (e.g. after the
            // last configured node is removed or replaced) must remove the
            // `DATAFLOW_USER_CONFIGS` side-table row so reopening does not
            // re-attach stale config.
            let mut cleared = loaded_rich.clone();
            cleared.user_configs_yaml.clear();
            cleared.generation += 1;
            store.put_dataflow(&cleared).unwrap();
        }

        {
            let store = RedbStore::open(&db_path).unwrap();
            let loaded_cleared = store.get_dataflow(&uuid_rich).unwrap().unwrap();
            assert!(
                loaded_cleared.user_configs_yaml.is_empty(),
                "cleared user_configs_yaml must stay empty after reopen"
            );
            {
                let read_txn = store.db.begin_read().unwrap();
                let configs_table = read_txn.open_table(DATAFLOW_USER_CONFIGS).unwrap();
                assert!(
                    configs_table
                        .get(uuid_rich.as_bytes().as_slice())
                        .unwrap()
                        .is_none(),
                    "put_dataflow with empty user_configs_yaml must delete side-table row"
                );
            }

            // Re-insert a config row so we also verify `delete_dataflow` cascades.
            let mut restored_rich = loaded_cleared;
            restored_rich
                .user_configs_yaml
                .insert("worker".to_string(), rich_yaml);
            restored_rich.generation += 1;
            store.put_dataflow(&restored_rich).unwrap();

            // Deleting a dataflow cascades to DATAFLOW_USER_CONFIGS too.
            store.delete_dataflow(&uuid_rich).unwrap();
            assert!(store.get_dataflow(&uuid_rich).unwrap().is_none());
            let read_txn = store.db.begin_read().unwrap();
            let configs_table = read_txn.open_table(DATAFLOW_USER_CONFIGS).unwrap();
            assert!(
                configs_table
                    .get(uuid_rich.as_bytes().as_slice())
                    .unwrap()
                    .is_none()
            );
        }
    }

    #[test]
    fn existing_v5_database_without_user_configs_table_opens_seamlessly() {
        /// Exact verbatim copy of pre-PR `DataflowRecord` on `origin/main`
        /// (schema v5). Encoding with this independent struct rather than
        /// `StoredDataflowRecordV5Ref` pins the exact positional postcard
        /// field order so any drift relative to v5 binaries fails this test.
        #[derive(serde::Serialize)]
        struct PrePrDataflowRecordV5 {
            uuid: Uuid,
            name: Option<String>,
            descriptor_json: String,
            status: crate::DataflowStatus,
            daemon_ids: Vec<DaemonId>,
            node_to_daemon: std::collections::BTreeMap<String, String>,
            uv: bool,
            ready_barrier_released: bool,
            barrier_exited_before_subscribe: Vec<String>,
            generation: u64,
            created_at: u64,
            updated_at: u64,
        }

        let dir = tempfile::tempdir().unwrap();
        let db_path = dir.path().join("legacy-v5.redb");
        let uuid = Uuid::new_v4();
        let daemon_id = DaemonId::new(Some("edge-a".to_string()));

        // Create a raw v5 redb database with ONLY the pre-existing v5 tables
        // and a v5 DataflowRecord row (no DATAFLOW_USER_CONFIGS table).
        {
            let db = Database::create(&db_path).unwrap();
            let txn = db.begin_write().unwrap();
            {
                let mut meta = txn.open_table(META).unwrap();
                meta.insert(SCHEMA_VERSION_KEY, 5u32).unwrap();
                txn.open_table(DAEMONS).unwrap();
                txn.open_table(BUILDS).unwrap();
                txn.open_table(NODE_PARAMS).unwrap();
                txn.open_table(NODE_PARAM_TOMBSTONES).unwrap();
                let mut dataflows = txn.open_table(DATAFLOWS).unwrap();
                let legacy_row = PrePrDataflowRecordV5 {
                    uuid,
                    name: Some("legacy-v5-df".to_string()),
                    descriptor_json: r#"{"nodes":[]}"#.to_string(),
                    status: crate::DataflowStatus::Running,
                    daemon_ids: vec![daemon_id.clone()],
                    node_to_daemon: std::collections::BTreeMap::from([(
                        "sensor".to_string(),
                        daemon_id.to_string(),
                    )]),
                    uv: true,
                    ready_barrier_released: true,
                    barrier_exited_before_subscribe: vec!["init-node".to_string()],
                    generation: 3,
                    created_at: 100,
                    updated_at: 200,
                };
                let bytes = encode(&legacy_row).unwrap();
                dataflows
                    .insert(uuid.as_bytes().as_slice(), bytes.as_slice())
                    .unwrap();
            }
            txn.commit().unwrap();
        }

        // Opening with the new binary must succeed without --recreate-store
        // and preserve every v5 field with empty user_configs_yaml.
        let store = RedbStore::open(&db_path).unwrap();
        let loaded = store.get_dataflow(&uuid).unwrap().unwrap();
        assert_eq!(loaded.uuid, uuid);
        assert_eq!(loaded.name.as_deref(), Some("legacy-v5-df"));
        assert_eq!(loaded.descriptor_json, r#"{"nodes":[]}"#);
        assert_eq!(loaded.status, crate::DataflowStatus::Running);
        assert_eq!(loaded.daemon_ids, vec![daemon_id.clone()]);
        assert_eq!(
            loaded.node_to_daemon.get("sensor").map(String::as_str),
            Some(daemon_id.to_string().as_str())
        );
        assert!(loaded.uv);
        assert!(loaded.ready_barrier_released);
        assert_eq!(loaded.barrier_exited_before_subscribe, vec!["init-node"]);
        assert_eq!(loaded.generation, 3);
        assert_eq!(loaded.created_at, 100);
        assert_eq!(loaded.updated_at, 200);
        assert!(loaded.user_configs_yaml.is_empty());
        // No launch-context row in a v5 store: recovery falls back to a
        // fresh session, as before dora-rs/dora#3709.
        assert_eq!(loaded.build_id, None);
        assert_eq!(loaded.session_id, None);
        assert_eq!(loaded.local_working_dir, None);
        assert_eq!(loaded.write_events_to, None);
        assert_eq!(store.list_dataflows().unwrap().len(), 1);
    }

    #[test]
    fn reopen_same_version_succeeds() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("version.redb");
        RedbStore::open(&path).unwrap();
        // Reopening with the same SCHEMA_VERSION should succeed.
        RedbStore::open(&path).unwrap();
    }

    #[test]
    fn param_crud() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "camera".to_string().into();

        store.put_node_param(&df, &node, "fps", b"30").unwrap();
        assert_eq!(
            store.get_node_param(&df, &node, "fps").unwrap(),
            Some(b"30".to_vec())
        );

        store
            .put_node_param(&df, &node, "resolution", b"1080")
            .unwrap();
        let params = store.list_node_params(&df, &node).unwrap();
        assert_eq!(params.len(), 2);

        store.delete_node_param(&df, &node, "fps").unwrap();
        assert!(store.get_node_param(&df, &node, "fps").unwrap().is_none());
        assert_eq!(store.list_node_params(&df, &node).unwrap().len(), 1);
    }

    /// A tombstone is cleared only with the token it was listed with.
    #[test]
    fn param_tombstone_clear_matches_only_its_token() {
        crate::tombstone_tests::clear_matches_only_its_token(&temp_store().0);
    }

    #[test]
    fn param_delete_records_a_tombstone_that_put_clears() {
        crate::tombstone_tests::delete_records_a_tombstone_that_put_clears(&temp_store().0);
    }

    /// A tombstone outlives a coordinator restart, so the replay after it
    /// still deletes the key.
    #[test]
    fn param_tombstone_survives_reopen() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("tombstone.redb");
        let df = Uuid::new_v4();
        let node: NodeId = "sensor".to_string().into();
        {
            let store = RedbStore::open(&path).unwrap();
            store.put_node_param(&df, &node, "gain", b"1").unwrap();
            store.delete_node_param(&df, &node, "gain").unwrap();
        }
        let store = RedbStore::open(&path).unwrap();
        assert_eq!(
            crate::tombstone_tests::tombstoned_keys(&store, &df, &node),
            vec!["gain".to_string()]
        );
    }

    /// A store written before the tombstone table existed opens without a
    /// schema bump, keeps its params, and records tombstones from then on.
    #[test]
    fn store_without_tombstone_table_opens() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("pre-tombstone.redb");
        let df = Uuid::new_v4();
        let node: NodeId = "sensor".to_string().into();
        {
            let db = Database::create(&path).unwrap();
            let txn = db.begin_write().unwrap();
            {
                txn.open_table(META)
                    .unwrap()
                    .insert(SCHEMA_VERSION_KEY, SCHEMA_VERSION)
                    .unwrap();
                txn.open_table(DAEMONS).unwrap();
                txn.open_table(DATAFLOWS).unwrap();
                txn.open_table(BUILDS).unwrap();
                txn.open_table(NODE_PARAMS)
                    .unwrap()
                    .insert(
                        make_param_key(&df, &node, "gain").unwrap().as_str(),
                        b"1".as_slice(),
                    )
                    .unwrap();
            }
            txn.commit().unwrap();
        }

        let store = RedbStore::open(&path).unwrap();
        assert_eq!(
            store.get_node_param(&df, &node, "gain").unwrap(),
            Some(b"1".to_vec())
        );
        store.delete_node_param(&df, &node, "gain").unwrap();
        assert_eq!(
            crate::tombstone_tests::tombstoned_keys(&store, &df, &node),
            vec!["gain".to_string()]
        );
    }

    #[test]
    fn schema_version_mismatch_is_rejected() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("mismatch.redb");

        // Create a database and write a different schema version directly.
        {
            let db = Database::create(&path).unwrap();
            let txn = db.begin_write().unwrap();
            {
                let mut meta = txn.open_table(META).unwrap();
                meta.insert(SCHEMA_VERSION_KEY, SCHEMA_VERSION + 1).unwrap();
            }
            txn.commit().unwrap();
        }

        // RedbStore::open should refuse due to version mismatch.
        match RedbStore::open(&path) {
            Ok(_) => panic!("expected schema version mismatch error"),
            Err(e) => {
                let msg = format!("{e}");
                assert!(
                    msg.contains("schema version mismatch"),
                    "expected schema version mismatch error, got: {msg}"
                );
                assert!(
                    !msg.contains("dora up --recreate-store"),
                    "custom redb paths must not receive default-store recovery advice: {msg}"
                );
                // the old store holds past results and params; recovery
                // archives it (see `SCHEMA_MISMATCH_MARKER`), never deletes it
                assert!(
                    msg.contains("Move the file aside") && !msg.contains("Delete the file"),
                    "recovery advice must keep the old store: {msg}"
                );
            }
        }
    }

    /// redb 3 dropped support for the v2 on-disk format, so a store written by
    /// an older dora (redb 2.x) is unreadable after the redb 4 upgrade (#2449).
    /// That failure must carry [`crate::SCHEMA_MISMATCH_MARKER`] like a record
    /// schema bump does, so `dora up` offers the same `--recreate-store`
    /// recovery instead of surfacing a bare redb error the user cannot act on.
    #[test]
    fn redb_v2_file_format_is_reported_as_a_store_mismatch() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("v2-format.redb");

        // Create a healthy store, then downgrade its header to the v2 file
        // format. redb's super-header holds two 128-byte commit slots at
        // offsets 64 and 192, each starting with a one-byte format version;
        // it checks that byte before the slot checksum, so stamping both is
        // enough to make redb reject the file as `UpgradeRequired`.
        const SLOT_OFFSETS: [u64; 2] = [64, 192];
        const FILE_FORMAT_VERSION2: u8 = 2;
        RedbStore::open(&path).unwrap();
        {
            use std::io::{Seek, SeekFrom, Write};
            let mut file = std::fs::OpenOptions::new().write(true).open(&path).unwrap();
            for offset in SLOT_OFFSETS {
                file.seek(SeekFrom::Start(offset)).unwrap();
                file.write_all(&[FILE_FORMAT_VERSION2]).unwrap();
            }
            file.sync_all().unwrap();
        }

        let Err(err) = RedbStore::open(&path) else {
            panic!("a v2-format store must be rejected");
        };
        let msg = format!("{err:#}");
        assert!(
            msg.contains(crate::SCHEMA_MISMATCH_MARKER),
            "a v2-format store must be reported with the `{}` marker so `dora up` \
             can offer `--recreate-store`, got: {msg}",
            crate::SCHEMA_MISMATCH_MARKER
        );
        // Guards the hand-stamped header above: if redb's slot layout ever
        // moves, the patch stops producing an upgrade error and this fails
        // rather than silently passing on some unrelated open failure.
        assert!(
            msg.contains("file format"),
            "expected a file-format diagnostic naming the incompatible format, got: {msg}"
        );
    }

    /// Everything `populate_for_damage_tests` wrote, in a comparable form.
    #[derive(Debug, PartialEq, Eq)]
    struct StoreContents {
        daemons: Vec<String>,
        dataflows: Vec<String>,
        builds: Vec<String>,
        params: Vec<(String, Vec<u8>)>,
    }

    const DAMAGE_TEST_NODE: &str = "camera";

    fn damage_test_dataflow_id() -> Uuid {
        Uuid::from_u128(1)
    }

    /// Fills a fresh store with every record type and closes it cleanly.
    fn populate_for_damage_tests(path: &Path) -> StoreContents {
        let store = RedbStore::open(path).unwrap();
        store
            .register_daemon(DaemonInfo {
                daemon_id: DaemonId::new(Some("machine-1".into())),
                machine_id: Some("machine-1".into()),
                labels: Default::default(),
            })
            .unwrap();
        for i in 1..=4u128 {
            store
                .put_dataflow(&DataflowRecord {
                    uuid: Uuid::from_u128(i),
                    name: Some(format!("flow-{i}")),
                    descriptor_json: format!("nodes: [{}]", "{id: n, path: /bin/n},".repeat(40)),
                    user_configs_yaml: Default::default(),
                    status: crate::DataflowStatus::Running,
                    daemon_ids: vec![],
                    generation: i as u64,
                    created_at: 1,
                    updated_at: 2,
                    node_to_daemon: Default::default(),
                    uv: false,
                    ready_barrier_released: true,
                    barrier_exited_before_subscribe: Vec::new(),
                    build_id: None,
                    session_id: None,
                    local_working_dir: None,
                    write_events_to: None,
                })
                .unwrap();
            store
                .put_build(&BuildRecord {
                    build_id: Uuid::from_u128(i),
                    status: crate::BuildStatus::Succeeded,
                    errors: vec![],
                    created_at: 1,
                    updated_at: 2,
                })
                .unwrap();
        }
        let node: NodeId = DAMAGE_TEST_NODE.to_string().into();
        for i in 0..12usize {
            let value = vec![i as u8 + 1; 64 + i * 150];
            store
                .put_node_param(
                    &damage_test_dataflow_id(),
                    &node,
                    &format!("p{i:02}"),
                    &value,
                )
                .unwrap();
        }
        read_contents(&store).unwrap()
    }

    fn read_contents(store: &RedbStore) -> Result<StoreContents> {
        fn debug_sorted<T: std::fmt::Debug>(records: Vec<T>) -> Vec<String> {
            let mut out: Vec<String> = records.iter().map(|r| format!("{r:?}")).collect();
            out.sort();
            out
        }
        let node: NodeId = DAMAGE_TEST_NODE.to_string().into();
        Ok(StoreContents {
            daemons: debug_sorted(store.list_daemons()?),
            dataflows: debug_sorted(store.list_dataflows()?),
            builds: debug_sorted(store.list_builds()?),
            params: store.list_node_params(&damage_test_dataflow_id(), &node)?,
        })
    }

    fn assert_reported_as_corrupt(path: &Path) {
        let Err(err) = RedbStore::open(path) else {
            panic!("a damaged store must be rejected");
        };
        let msg = format!("{err:#}");
        assert!(
            msg.contains(crate::STORE_CORRUPT_MARKER),
            "a damaged store must be reported with the `{}` marker so `dora up` \
             can offer `--recreate-store`, got: {msg}",
            crate::STORE_CORRUPT_MARKER
        );
        assert!(
            msg.contains(&path.display().to_string()),
            "the error must name the damaged file, got: {msg}"
        );
    }

    /// A store file damaged after a clean close must never be served as if it
    /// were intact (scenario 3.3 of `docs/plan-fault-injection.md`).
    ///
    /// redb verifies page checksums only while repairing after an unclean
    /// shutdown. Without the integrity check in `RedbStore::open`, about a
    /// third of the windows below open fine and return altered or missing
    /// records, and a few panic inside redb. The invariant: every open either
    /// fails with the corrupt marker, or reads back exactly what was written.
    #[test]
    fn damaged_store_is_rejected_or_reads_back_intact() {
        const WINDOW: usize = 64;
        const WINDOWS_PER_MODE: usize = 40;

        let dir = tempfile::tempdir().unwrap();
        let original = dir.path().join("original.redb");
        let written = populate_for_damage_tests(&original);
        let pristine = std::fs::read(&original).unwrap();

        // xorshift64: fixed seed, so a failure names a reproducible window.
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state
        };

        let (mut rejected, mut intact) = (0, 0);
        for random_fill in [true, false] {
            for i in 0..WINDOWS_PER_MODE {
                // Sweep the whole file, with a random offset inside each step.
                let step = pristine.len() / WINDOWS_PER_MODE;
                let offset = (i * step + next() as usize % step).min(pristine.len() - WINDOW);
                let mut damaged = pristine.clone();
                for byte in &mut damaged[offset..offset + WINDOW] {
                    *byte = if random_fill { next() as u8 } else { 0 };
                }
                let path = dir.path().join("damaged.redb");
                std::fs::write(&path, &damaged).unwrap();

                let case = format!("window at byte {offset}, random_fill={random_fill}");
                let opened = std::panic::catch_unwind(|| RedbStore::open(&path))
                    .unwrap_or_else(|_| panic!("opening a damaged store panicked ({case})"));
                match opened {
                    Err(err) => {
                        let msg = format!("{err:#}");
                        assert!(
                            msg.contains(crate::STORE_CORRUPT_MARKER),
                            "damage must be reported with the corrupt marker ({case}), got: {msg}"
                        );
                        rejected += 1;
                    }
                    Ok(store) => {
                        let read = read_contents(&store)
                            .unwrap_or_else(|err| panic!("read failed ({case}): {err:#}"));
                        assert_eq!(
                            read, written,
                            "a store that opened must hold exactly what was written ({case})"
                        );
                        intact += 1;
                    }
                }
            }
        }
        // Guards the sweep itself: if it stopped reaching used pages (or free
        // ones), every case would take the same arm and prove nothing.
        assert!(
            rejected > 0 && intact > 0,
            "the sweep must both hit and miss used pages; rejected={rejected}, intact={intact}"
        );
    }

    /// The smallest form of the bug: 64 damaged bytes inside one stored param
    /// value. Without the integrity check the store opens and `get_node_param`
    /// returns the damaged bytes.
    #[test]
    fn damaged_param_value_is_reported_as_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("damaged-value.redb");
        let node: NodeId = DAMAGE_TEST_NODE.to_string().into();
        {
            let store = RedbStore::open(&path).unwrap();
            store
                .put_node_param(&damage_test_dataflow_id(), &node, "gain", &[7u8; 4000])
                .unwrap();
        }

        let mut bytes = std::fs::read(&path).unwrap();
        let value_start = bytes
            .windows(64)
            .position(|window| window == [7u8; 64])
            .expect("the stored value must be in the file");
        bytes[value_start + 100..value_start + 164].fill(9);
        std::fs::write(&path, &bytes).unwrap();

        assert_reported_as_corrupt(&path);
    }

    /// A panic while redb reads the unverified file must surface as the
    /// corrupt-store error, not take the coordinator down without it.
    #[test]
    fn redb_panic_while_opening_is_reported_as_corrupt() {
        let path = Path::new("/store/that/is/never/opened.redb");
        let Err(err) = open_verified(path, || panic!("index out of bounds")) else {
            panic!("a panic while opening must be an error");
        };
        let msg = format!("{err:#}");
        assert!(
            msg.contains(crate::STORE_CORRUPT_MARKER)
                && msg.contains("redb panicked: index out of bounds")
                && msg.contains("/store/that/is/never/opened.redb"),
            "expected the corrupt marker, the panic message and the path, got: {msg}"
        );
    }

    /// The same through a real file. With redb 4.4 this window in the header
    /// makes redb panic with "entered unreachable code"; a version that
    /// returns an error for it instead takes the other arm, and the outcome
    /// asserted here is the same.
    #[test]
    fn damaged_header_is_reported_as_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("damaged-header.redb");
        populate_for_damage_tests(&path);

        let mut bytes = std::fs::read(&path).unwrap();
        bytes[4040..4104].fill(0);
        std::fs::write(&path, &bytes).unwrap();

        assert_reported_as_corrupt(&path);
    }

    #[test]
    fn truncated_store_is_reported_as_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("truncated.redb");
        populate_for_damage_tests(&path);

        let bytes = std::fs::read(&path).unwrap();
        std::fs::write(&path, &bytes[..bytes.len() / 2]).unwrap();

        assert_reported_as_corrupt(&path);
    }

    #[test]
    fn file_that_is_not_a_redb_database_is_reported_as_corrupt() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("not-redb.redb");
        std::fs::write(&path, vec![0x5A; 8192]).unwrap();

        assert_reported_as_corrupt(&path);
    }

    // --- Focused tests for redb_store edge cases (added 2026-04-08) ---
    //
    // Added during the POC's follow-up case study on the persistence
    // layer. 52 of 59 missed mutants in dora-coordinator-store were in
    // this file. These tests cover boundary conditions, separator
    // handling, and prefix-scan behavior that the basic CRUD tests
    // did not exercise.

    use crate::{MAX_PARAM_KEY_BYTES, MAX_PARAM_VALUE_BYTES};

    /// Empty param KEY: currently allowed and stored under the prefix-only
    /// marker. Pins the behavior. If this test fails because empty keys
    /// start being rejected, update the doc on `put_node_param` and the
    /// failure case in `list_node_params` to match.
    #[test]
    fn param_empty_key_is_accepted_and_round_trips() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "camera".to_string().into();

        store.put_node_param(&df, &node, "", b"value").unwrap();
        let got = store.get_node_param(&df, &node, "").unwrap();
        assert_eq!(got, Some(b"value".to_vec()));

        // list_node_params should also return it under key ""
        let list = store.list_node_params(&df, &node).unwrap();
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].0, "");
        assert_eq!(list[0].1, b"value");
    }

    /// Empty param VALUE: allowed (a common "unset" sentinel).
    #[test]
    fn param_empty_value_round_trips() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();
        store.put_node_param(&df, &node, "k", b"").unwrap();
        assert_eq!(store.get_node_param(&df, &node, "k").unwrap(), Some(vec![]));
    }

    /// Param key at exactly MAX_PARAM_KEY_BYTES is accepted; one byte
    /// over is rejected. Pins the inclusive/exclusive boundary.
    #[test]
    fn param_key_length_boundary() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();

        let max_key = "a".repeat(MAX_PARAM_KEY_BYTES);
        store.put_node_param(&df, &node, &max_key, b"ok").unwrap();
        assert_eq!(
            store.get_node_param(&df, &node, &max_key).unwrap(),
            Some(b"ok".to_vec())
        );

        let too_long = "a".repeat(MAX_PARAM_KEY_BYTES + 1);
        let err = store
            .put_node_param(&df, &node, &too_long, b"bad")
            .unwrap_err();
        assert!(
            err.to_string().contains("too long"),
            "expected 'too long' error, got: {err}"
        );
    }

    /// Param value at exactly MAX_PARAM_VALUE_BYTES is accepted; one byte
    /// over is rejected. Pins the inclusive/exclusive boundary.
    #[test]
    fn param_value_length_boundary() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();

        let max_val = vec![0u8; MAX_PARAM_VALUE_BYTES];
        store.put_node_param(&df, &node, "k", &max_val).unwrap();
        assert_eq!(
            store
                .get_node_param(&df, &node, "k")
                .unwrap()
                .map(|v| v.len()),
            Some(MAX_PARAM_VALUE_BYTES)
        );

        let too_large = vec![0u8; MAX_PARAM_VALUE_BYTES + 1];
        let err = store
            .put_node_param(&df, &node, "k2", &too_large)
            .unwrap_err();
        assert!(
            err.to_string().contains("too large"),
            "expected 'too large' error, got: {err}"
        );
    }

    /// Null-byte attack on node id is caught at the NodeId type boundary,
    /// before reaching redb_store. This test pins the layered defense:
    /// NodeId validation via `FromStr` rejects null bytes (and other
    /// invalid chars) at construction, so `check_no_separator` in
    /// `make_param_key` is effectively dead code for node_id — a
    /// deliberate belt-and-braces check.
    ///
    /// NOTE on the API: do NOT use `NodeId::try_from("...".to_string())`
    /// for untrusted input. Despite the doc comment on `From<String>`,
    /// `TryFrom` is the auto-derived blanket impl which delegates to
    /// `From` — and `From<String>` PANICS on invalid input. The actual
    /// safe path is `s.parse::<NodeId>()` which uses `FromStr` and
    /// returns `Result<Self, InvalidId>`. Discovered 2026-04-08.
    #[test]
    fn node_id_with_null_byte_is_rejected_at_type_boundary() {
        use std::str::FromStr;
        let result = NodeId::from_str("foo\0bar");
        assert!(
            result.is_err(),
            "NodeId::from_str must reject strings containing null bytes"
        );
    }

    /// Param key containing a null byte is rejected.
    #[test]
    fn param_key_with_null_byte_is_rejected() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();
        let err = store.put_node_param(&df, &node, "k\0ey", b"v").unwrap_err();
        assert!(
            err.to_string().contains("null bytes"),
            "expected 'null bytes' error, got: {err}"
        );
    }

    /// list_node_params must isolate params across dataflows: putting a
    /// param under df_a/node_x must not show up when listing df_b/node_x.
    #[test]
    fn list_node_params_isolates_across_dataflows() {
        let (store, _dir) = temp_store();
        let df_a = Uuid::new_v4();
        let df_b = Uuid::new_v4();
        let node: NodeId = "shared".to_string().into();

        store.put_node_param(&df_a, &node, "k1", b"a").unwrap();
        store.put_node_param(&df_b, &node, "k2", b"b").unwrap();

        let list_a = store.list_node_params(&df_a, &node).unwrap();
        let list_b = store.list_node_params(&df_b, &node).unwrap();
        assert_eq!(list_a.len(), 1);
        assert_eq!(list_a[0].0, "k1");
        assert_eq!(list_b.len(), 1);
        assert_eq!(list_b[0].0, "k2");
    }

    /// list_node_params must isolate params across nodes in the same
    /// dataflow: the prefix scan must stop at the node boundary.
    /// This exercises the strip_prefix `None => break` path in
    /// redb_store.rs list_node_params.
    #[test]
    fn list_node_params_isolates_across_nodes_in_same_dataflow() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node_a: NodeId = "a".to_string().into();
        let node_b: NodeId = "b".to_string().into();

        store.put_node_param(&df, &node_a, "k1", b"va").unwrap();
        store.put_node_param(&df, &node_b, "k2", b"vb").unwrap();

        let list_a = store.list_node_params(&df, &node_a).unwrap();
        assert_eq!(list_a.len(), 1);
        assert_eq!(list_a[0].0, "k1");
        assert_eq!(list_a[0].1, b"va");
    }

    /// list_node_params must isolate params when one node_id is a prefix
    /// of another (e.g., "node" vs "node_extended"). The null byte
    /// separator ensures this, but the test pins the behavior.
    #[test]
    fn list_node_params_isolates_when_node_id_is_prefix_of_another() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "node".to_string().into();
        let node_long: NodeId = "node_extended".to_string().into();

        store.put_node_param(&df, &node, "k", b"short").unwrap();
        store.put_node_param(&df, &node_long, "k", b"long").unwrap();

        let list = store.list_node_params(&df, &node).unwrap();
        assert_eq!(list.len(), 1);
        assert_eq!(list[0].1, b"short");

        let list_long = store.list_node_params(&df, &node_long).unwrap();
        assert_eq!(list_long.len(), 1);
        assert_eq!(list_long[0].1, b"long");
    }

    /// list_node_params returns empty when no params exist (no accidental
    /// returns from unrelated rows).
    #[test]
    fn list_node_params_empty_when_no_params() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "lonely".to_string().into();

        // Populate unrelated data to verify the scan still returns empty.
        let other_df = Uuid::new_v4();
        let other_node: NodeId = "busy".to_string().into();
        store
            .put_node_param(&other_df, &other_node, "k", b"v")
            .unwrap();

        let list = store.list_node_params(&df, &node).unwrap();
        assert!(list.is_empty());
    }

    /// list_node_params returns all keys under a node, sorted
    /// alphabetically (redb range scan is sorted).
    #[test]
    fn list_node_params_returns_sorted_keys() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();

        store.put_node_param(&df, &node, "z", b"3").unwrap();
        store.put_node_param(&df, &node, "a", b"1").unwrap();
        store.put_node_param(&df, &node, "m", b"2").unwrap();

        let keys: Vec<String> = store
            .list_node_params(&df, &node)
            .unwrap()
            .into_iter()
            .map(|(k, _)| k)
            .collect();
        assert_eq!(keys, vec!["a", "m", "z"]);
    }

    /// register_daemon is idempotent: registering twice with the same id
    /// updates rather than duplicates.
    #[test]
    fn register_daemon_is_idempotent_update() {
        let (store, _dir) = temp_store();
        let id = DaemonId::new(Some("host".into()));

        let info_v1 = DaemonInfo {
            daemon_id: id.clone(),
            machine_id: Some("host".into()),
            labels: [("env".to_string(), "dev".to_string())].into(),
        };
        store.register_daemon(info_v1).unwrap();

        let info_v2 = DaemonInfo {
            daemon_id: id.clone(),
            machine_id: Some("host".into()),
            labels: [("env".to_string(), "prod".to_string())].into(),
        };
        store.register_daemon(info_v2).unwrap();

        // Should be exactly one daemon, with the updated label.
        let daemons = store.list_daemons().unwrap();
        assert_eq!(daemons.len(), 1);
        assert_eq!(
            daemons[0].labels.get("env").map(String::as_str),
            Some("prod")
        );
    }

    /// delete_dataflow on a non-existent uuid is a no-op, not an error.
    #[test]
    fn delete_dataflow_missing_is_not_error() {
        let (store, _dir) = temp_store();
        let uuid = Uuid::new_v4();
        // Nothing was stored. delete should still succeed.
        store.delete_dataflow(&uuid).unwrap();
    }

    /// delete_dataflow cascades to NODE_PARAMS so `dora clean` can't
    /// leave orphan param rows behind. The non-cleaned dataflow's
    /// params must survive.
    #[test]
    fn delete_dataflow_cascades_to_node_params() {
        let (store, _dir) = temp_store();
        let df_a = Uuid::new_v4();
        let df_b = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();

        store.put_node_param(&df_a, &node, "k1", b"a1").unwrap();
        store.put_node_param(&df_a, &node, "k2", b"a2").unwrap();
        store.put_node_param(&df_b, &node, "k1", b"b1").unwrap();
        store.delete_node_param(&df_a, &node, "k2").unwrap();
        store.put_node_param(&df_b, &node, "k2", b"b2").unwrap();
        store.delete_node_param(&df_b, &node, "k2").unwrap();

        store.delete_dataflow(&df_a).unwrap();

        assert!(
            crate::tombstone_tests::tombstoned_keys(&store, &df_a, &node).is_empty(),
            "tombstones for cleaned dataflow must be removed"
        );
        assert_eq!(
            crate::tombstone_tests::tombstoned_keys(&store, &df_b, &node),
            vec!["k2".to_string()]
        );

        assert!(
            store.list_node_params(&df_a, &node).unwrap().is_empty(),
            "params for cleaned dataflow must be removed"
        );
        let surviving = store.list_node_params(&df_b, &node).unwrap();
        assert_eq!(surviving.len(), 1, "other dataflows' params untouched");
        assert_eq!(surviving[0].0, "k1");
        assert_eq!(surviving[0].1, b"b1");
    }

    /// Three dataflow ids that are consecutive in key order.
    fn adjacent_dataflow_ids() -> (Uuid, Uuid, Uuid) {
        let df = Uuid::from_u128(0x5000_0000_0000_0000_0000_0000_0000_0000);
        (
            Uuid::from_u128(df.as_u128() - 1),
            df,
            Uuid::from_u128(df.as_u128() + 1),
        )
    }

    /// The cascade range must cover every param row of the dataflow and
    /// nothing of the dataflows sorted next to it.
    #[test]
    fn dataflow_param_range_is_tight() {
        let (before, df, after) = adjacent_dataflow_ids();
        let node: NodeId = "n".to_string().into();
        let (start, end) = make_dataflow_param_range(&df);
        let range = start.as_str()..end.as_str();

        for key in ["", "k", "\u{10FFFF}"] {
            let own = make_param_key(&df, &node, key).unwrap();
            assert!(range.contains(&own.as_str()), "{own:?} not in range");
        }
        for other in [before, after] {
            let key = make_param_key(&other, &node, "k").unwrap();
            assert!(!range.contains(&key.as_str()), "{key:?} in range");
        }
    }

    /// Deleting a dataflow leaves the params of the dataflows on either side
    /// of it in key order untouched.
    #[test]
    fn delete_dataflow_keeps_neighbouring_params() {
        let (store, _dir) = temp_store();
        let (before, df, after) = adjacent_dataflow_ids();
        let node: NodeId = "n".to_string().into();
        for id in [&before, &df, &after] {
            store.put_node_param(id, &node, "k", b"v").unwrap();
        }

        store.delete_dataflow(&df).unwrap();

        assert!(store.list_node_params(&df, &node).unwrap().is_empty());
        assert_eq!(store.list_node_params(&before, &node).unwrap().len(), 1);
        assert_eq!(store.list_node_params(&after, &node).unwrap().len(), 1);
    }

    /// delete_node_param on a non-existent key is a no-op.
    #[test]
    fn delete_node_param_missing_is_not_error() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();
        store.delete_node_param(&df, &node, "never-set").unwrap();
    }

    /// After delete, get returns None and subsequent put works (the key
    /// can be reused). Pins redb-specific tombstone vs reinsert behavior.
    #[test]
    fn delete_then_reinsert_works() {
        let (store, _dir) = temp_store();
        let df = Uuid::new_v4();
        let node: NodeId = "n".to_string().into();

        store.put_node_param(&df, &node, "k", b"v1").unwrap();
        store.delete_node_param(&df, &node, "k").unwrap();
        assert!(store.get_node_param(&df, &node, "k").unwrap().is_none());
        store.put_node_param(&df, &node, "k", b"v2").unwrap();
        assert_eq!(
            store.get_node_param(&df, &node, "k").unwrap(),
            Some(b"v2".to_vec())
        );
    }

    /// Schema version exactly equal to SCHEMA_VERSION succeeds on reopen.
    /// Complements `schema_version_mismatch_is_rejected` by pinning the
    /// match-arm boundary: guard `v != SCHEMA_VERSION` must be FALSE for
    /// the currently compiled version.
    #[test]
    fn reopen_exact_schema_version_succeeds() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("exact.redb");

        // First open writes SCHEMA_VERSION; second must accept it.
        let _s1 = RedbStore::open(&path).unwrap();
        drop(_s1);
        let _s2 = RedbStore::open(&path).unwrap();
    }

    /// Schema version SCHEMA_VERSION - 1 is rejected (older file).
    /// Complements the "+1" test already above. Both directions pinned.
    #[test]
    fn older_schema_version_is_rejected() {
        if SCHEMA_VERSION == 0 {
            return; // can't represent v-1
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("older.redb");
        {
            let db = Database::create(&path).unwrap();
            let txn = db.begin_write().unwrap();
            {
                let mut meta = txn.open_table(META).unwrap();
                meta.insert(SCHEMA_VERSION_KEY, SCHEMA_VERSION - 1).unwrap();
            }
            txn.commit().unwrap();
        }
        match RedbStore::open(&path) {
            Ok(_) => panic!("expected schema version mismatch error"),
            Err(err) => assert!(
                err.to_string().contains("schema version mismatch"),
                "expected schema version mismatch, got: {err}"
            ),
        }
    }

    /// #2471 review follow-up: `older_schema_version_is_rejected` is
    /// parameterized on `SCHEMA_VERSION - 1`, so it auto-follows the
    /// constant and would keep passing even if a future bump moved the
    /// rejected version away from `2` -- it doesn't pin the actual decision
    /// being made here. That decision is deliberate and literal: schema `2`
    /// is permanently ambiguous (v1.0.0-rc.1 stamped pre-`terminal` records
    /// as v2; v1.0.0-rc.2 stamped post-`terminal` records as v2 too, because
    /// the version bump that should have accompanied #1854 never happened),
    /// so *every* v2 database is rejected at `open()` -- even one written by
    /// rc.2 whose stored row would, on its own, decode perfectly fine under
    /// the current (terminal-carrying) shape. This test locks in that
    /// blanket-rejection decision with a hardcoded `2u32`, independent of
    /// whatever `SCHEMA_VERSION` becomes in the future, and independent of
    /// whether the specific stored row is decodable.
    #[test]
    fn schema_v2_is_rejected_even_though_this_particular_row_would_decode() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("v2-decodable-row.redb");

        let uuid = Uuid::new_v4();
        // An rc.2-shaped row: current `DataflowRecord`/`DataflowStatus` types,
        // `terminal` included. This is fully decodable by the current
        // `decode()` -- the version guard is the only thing standing between
        // this store and a successful `open()`.
        let record = DataflowRecord {
            uuid,
            name: None,
            descriptor_json: "nodes: []".into(),
            user_configs_yaml: Default::default(),
            status: crate::DataflowStatus::Failed {
                error: "boom".into(),
                terminal: true,
            },
            daemon_ids: vec![],
            node_to_daemon: Default::default(),
            uv: false,
            ready_barrier_released: false,
            barrier_exited_before_subscribe: Vec::new(),
            build_id: None,
            session_id: None,
            local_working_dir: None,
            write_events_to: None,
            generation: 1,
            created_at: 1,
            updated_at: 1,
        };
        let bytes = encode(&record).unwrap();

        // Sanity check: the row really is decodable under the current shape,
        // so the rejection below (via a real `RedbStore::open`) is caused by
        // the version guard alone, not by an incidental encoding mismatch.
        assert!(decode::<DataflowRecord>(&bytes).is_ok());

        {
            let db = Database::create(&path).unwrap();
            let txn = db.begin_write().unwrap();
            {
                let mut meta = txn.open_table(META).unwrap();
                // Hardcoded `2`, not `SCHEMA_VERSION - 1`: this is the
                // specific historical version both rc.1 and rc.2 stamped
                // their (mutually incompatible) stores with.
                meta.insert(SCHEMA_VERSION_KEY, 2u32).unwrap();

                let mut table = txn.open_table(DATAFLOWS).unwrap();
                table
                    .insert(record.uuid.as_bytes().as_slice(), bytes.as_slice())
                    .unwrap();
            }
            txn.commit().unwrap();
        }

        match RedbStore::open(&path) {
            Ok(_) => panic!(
                "a v2-stamped database must be rejected at open() regardless of \
                 whether this particular row would decode -- v2 is ambiguous \
                 between the pre-#1854 (rc.1) and post-#1854 (rc.2) shapes, so \
                 blanket rejection is the only simple, safe option"
            ),
            Err(err) => assert!(
                err.to_string().contains("schema version mismatch"),
                "expected schema version mismatch, got: {err}"
            ),
        }
    }

    /// A corrupt record blob in the dataflows table surfaces as an error
    /// on the read path, not a panic. This is the file-corruption scenario
    /// from plan-fault-injection.md section 3.3 at the API level.
    #[test]
    fn corrupt_dataflow_record_returns_error_not_panic() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("corrupt.redb");
        let uuid = Uuid::new_v4();

        // Open store, write a garbage blob directly into DATAFLOWS, close.
        {
            let store = RedbStore::open(&path).unwrap();
            let txn = store.db.begin_write().unwrap();
            {
                let mut table = txn.open_table(DATAFLOWS).unwrap();
                let garbage: &[u8] = b"not a valid postcard record XXXXXXXX";
                let key: &[u8] = uuid.as_bytes();
                table.insert(key, garbage).unwrap();
            }
            txn.commit().unwrap();
        }

        // Reopen and attempt to read. get_dataflow should return an error
        // (decode failure), not panic and not silently succeed.
        let store = RedbStore::open(&path).unwrap();
        let result = store.get_dataflow(&uuid);
        assert!(
            result.is_err(),
            "expected decode error on corrupt blob, got Ok({:?})",
            result.ok()
        );
        let err_msg = result.unwrap_err().to_string();
        assert!(
            err_msg.contains("decode"),
            "expected error mentioning 'decode', got: {err_msg}"
        );
    }
}
