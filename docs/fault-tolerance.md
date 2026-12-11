# Fault Tolerance

Dora provides built-in fault tolerance for robotic and AI dataflows. Nodes can automatically restart on failure, detect stale upstream connections, gracefully degrade when inputs are unavailable, and the coordinator can persist state to disk so it survives crashes and restarts.

## Features at a Glance

| Feature | Scope | Config |
|---------|-------|--------|
| Restart policies | Per-node | `restart_policy`, `max_restarts`, `restart_delay`, ... |
| Health monitoring | Per-node | `health_check_timeout`, `startup_timeout`, `health_check_interval` (dataflow-level) |
| Input timeouts | Per-input | `input_timeout` |
| Circuit breaker | Automatic | Triggered by `input_timeout`, auto-recovers |
| NodeRestarted event | Downstream nodes | Automatic when upstream restarts |
| InputTracker API | Rust nodes | `dora_node_api::InputTracker` |
| Observability | Daemon-wide | Atomic counters logged periodically |
| Distributed health | Multi-daemon | Coordinator heartbeat monitoring |
| Coordinator state persistence | Coordinator | `--store redb` (the default; `--store memory` turns it off) |

---

## Restart Policies

Control what happens when a node exits or crashes.

### Configuration

```yaml
nodes:
  - id: my-node
    path: ./target/debug/my-node
    restart_policy: on-failure  # never | on-failure | always
    max_restarts: 5             # 0 = unlimited (default: 0)
    restart_delay: 1.0          # initial delay in seconds
    max_restart_delay: 30.0     # cap for exponential backoff
    restart_window: 300.0       # reset counter after this many seconds
```

### Policy Types

**`never`** (default) -- Node is not restarted. Failure propagates normally.

**`on-failure`** -- Restart only when the node exits with a non-zero exit code. Clean exits (code 0) are not restarted.

**`always`** -- Restart on any exit, except:
- The dataflow was stopped by the user (`dora stop` or Ctrl-C)
- All inputs were closed and the node exited with a non-zero code

### How Restarts Work Internally

When a node process exits, the daemon evaluates the restart decision in this order:

1. **Policy check**: Does the restart policy allow it?
   - `Never` -> no restart
   - `OnFailure` -> restart only if exit code != 0
   - `Always` -> restart
2. **Disable check**: Has `disable_restart` been set? (set when all inputs close or during manual stop via `stop_all`)
3. **Window check**: If `restart_window` is set and the window has elapsed since the first restart, reset the counter to 0
4. **Limit check**: If `max_restarts > 0` and the window counter exceeds it, give up permanently
5. **Backoff**: If `restart_delay` is set, sleep for the computed delay (re-checking `disable_restart` after waking)
6. **Respawn**: The node process is spawned fresh with the same configuration

The daemon tracks restart state per node instance in the `spawn/prepared.rs` lifecycle loop. Each node runs in its own tokio task, so restarts don't block other nodes.

### Backoff

When `restart_delay` is set, the daemon waits before restarting. The delay doubles on each attempt (exponential backoff) and is capped by `max_restart_delay`.

The backoff exponent is capped at 16 internally to prevent overflow (`2^16 = 65536x multiplier`).

Example with `restart_delay: 1.0` and `max_restart_delay: 10.0`:
```
Attempt 1: wait 1s    (1.0 * 2^0)
Attempt 2: wait 2s    (1.0 * 2^1)
Attempt 3: wait 4s    (1.0 * 2^2)
Attempt 4: wait 8s    (1.0 * 2^3)
Attempt 5: wait 10s   (capped at max_restart_delay)
Attempt 6: wait 10s   (capped)
```

During the backoff sleep, the daemon continuously monitors the `disable_restart` flag. If all inputs close while the node is waiting to restart, the restart is cancelled with the log message: "restart cancelled: inputs closed during backoff wait".

### Restart Window

When `restart_window` is set, the restart counter resets after the window elapses (measured from the first restart in the current window). This enables "N restarts per M seconds" semantics.

Example: `max_restarts: 5`, `restart_window: 300.0` means "at most 5 restarts per 5 minutes". If the window elapses without hitting the limit, the counter resets and the node gets another 5 attempts.

### Processes a Node Leaves Behind

On Linux and macOS, each node is spawned as the leader of its own process group, so everything it starts (a `uv run` interpreter, a `sh -c` child, a background helper) is in that group. When the node's own process exits, for any reason, the daemon sends `SIGTERM` to the group, waits up to 2 seconds for the remaining processes to exit, and then sends `SIGKILL` to whatever is still running. If the node exits during a graceful stop (`dora stop`, `dora node stop`, `dora node restart`), whether on the cooperative `Stop` event or on the stop's `SIGTERM`, the remaining processes get one `SIGTERM` (right away, or the stop's own if it already sent one; never a second), and `SIGKILL` only when the stop's kill deadline passes (`--grace-duration` plus half of it) instead of after 2 seconds. Helpers that exit promptly on `SIGTERM` don't hold the stop up, and one that finalizes its output on `SIGTERM` gets the time the stop allows. Only then is the node reported finished, so a restart starts with no processes left over from the previous run, and a dataflow only completes once all of its nodes' processes are gone. The node's log says which of the two signals were needed.

A process that leaves the group, by calling `setsid` or `setpgid` as daemonizing tools do, is not reached. A helper that should outlive its node has to detach itself this way, or be started outside the dataflow.

Windows does not do this yet: there, a node's leftover processes keep running after it exits. Bringing Windows in line is tracked in [#4451](https://github.com/dora-rs/dora/issues/4451).

### Restart Disable During Shutdown

When the daemon stops a dataflow (via `stop_all`), it calls `disable_restart()` on every node **before** sending Stop events. This prevents the restart mechanism from fighting the shutdown process. The `disable_restart` flag is an `Arc<AtomicBool>` shared between the daemon event loop and the node's spawn lifecycle task.

### NodeRestarted Event

When a node restarts, the daemon sends a `NodeRestarted` event to all downstream nodes that consume its outputs. This allows downstream nodes to:

- Reset internal state or caches
- Log the upstream recovery
- Re-initialize connections or sessions

The event carries the `NodeId` of the restarting node. Downstream nodes receive it automatically via the event stream:

```rust
match event {
    Event::NodeRestarted { id } => {
        println!("upstream node {id} restarted, resetting state");
        // Clear any cached state from the old node instance
    }
    _ => {}
}
```

The daemon finds downstream nodes via `dataflow.mappings`, which maps each node's outputs to all subscribing (receiver_node, input_id) pairs. Each unique receiver gets one `NodeRestarted` event per restart.

---

## Health Monitoring

Passive monitoring detects hung nodes that stop communicating with the daemon.

```yaml
health_check_interval: 2.0  # seconds (default: 5.0, dataflow-level)
nodes:
  - id: my-node
    path: ./target/debug/my-node
    health_check_timeout: 30.0  # seconds (per-node)
    restart_policy: on-failure
```

### Configurable Health Check Interval

The `health_check_interval` is a **dataflow-level** setting that controls how often the daemon checks node health. Default is 5.0 seconds. Lower values detect hung nodes faster but add more overhead. Set this at the top level of your dataflow YAML, not per-node.

### How It Works Internally

The daemon runs a health check sweep at the configured `health_check_interval` (via a tokio interval stream emitting `Event::NodeHealthCheckInterval`).

Each `RunningNode` has a `last_activity: Arc<AtomicU64>` field storing the timestamp (milliseconds since epoch) of the last communication. This is updated atomically by the node's communication handler (`node_communication/mod.rs`) every time the node sends any request to the daemon (event subscriptions, output sends, etc.).

The health check function (`check_node_health`) iterates all running nodes:

1. Skip nodes without `health_check_timeout` set
2. Skip nodes that have not connected yet (not in `connected_nodes`)
3. Skip nodes whose dataflow has not started yet; otherwise compute `elapsed_ms = now - max(last_activity, dataflow start)`
4. If `elapsed_ms > timeout_ms`, log a warning and **kill** the node process

After killing, the normal exit handling runs, which evaluates the restart policy. This means `health_check_timeout` combined with `restart_policy: on-failure` automatically recovers hung nodes.

### Post-Connection Liveness Only

Step 2 above means `health_check_timeout` bounds **post-connection** liveness, not
total startup time. A node joins `connected_nodes` when it first subscribes to
events (inside `Node::init` / `DoraNode::init_from_env`), and the timeout clock is
only consulted from that point on. The wait at the startup barrier is not counted
either: a subscribed node sends nothing until every node of the dataflow, on every
daemon, has subscribed, so silence is measured from the later of the dataflow's
start and the node's last request.

This is deliberate: `last_activity` is seeded to the spawn timestamp, so without
the connection gate a node whose legitimate cold start (Python imports,
model-weight loading) exceeds `health_check_timeout` would be SIGKILLed
mid-startup -- and under `restart_policy: always`/`on-failure` that becomes an
unescapable restart loop.

The tradeoff is that a node that hangs **before** it ever subscribes -- a
deadlock in import or init code that never reaches `Node::init` -- is not
reaped by `health_check_timeout`. To bound startup time and recover from
deadlocks before initialization, set `startup_timeout`.

### Startup Deadline (`startup_timeout`)

While `health_check_timeout` monitors nodes after they connect, `startup_timeout`
bounds the time from process spawn until the node connects (subscribes to events)
with the daemon.

If an unconnected node process does not connect within `startup_timeout` seconds
after being spawned, the daemon logs a warning, SIGKILLs the process, increments
the `startup_timeout_kills` counter, and evaluates `restart_policy`.

```yaml
nodes:
  - id: worker
    path: ./target/debug/worker
    startup_timeout: 10.0       # kill if not subscribed within 10s of spawn
    health_check_timeout: 30.0  # kill if silent for 30s after connecting
    restart_policy: on-failure
```

Like `health_check_timeout`, `startup_timeout` is evaluated on each `health_check_interval` tick.

### What Counts as "Activity"

Any message from the node to the daemon counts:
- Event subscription requests
- Output data sends (via shared memory or TCP)
- Timer tick acknowledgments

Normal input data received from other nodes does **not** reset the timer -- the node must actively communicate with the daemon.

---

## Input Timeouts and Circuit Breaker

Per-input timeouts detect when an upstream node stops producing data.

### Configuration

```yaml
nodes:
  - id: downstream-node
    path: ./target/debug/downstream
    inputs:
      sensor_data:
        source: camera-node/frames
        input_timeout: 5.0  # seconds
```

The `input_timeout` is set per input, not per node. Different inputs can have different timeouts.

> **Warning — not for on-demand inputs.** `input_timeout` assumes the upstream publishes continuously. Do **not** set it on inputs that are only populated in response to an outbound request (service response inputs, action result inputs, or any other bursty / on-demand channel). Natural idle periods will look identical to a dead upstream and trip the circuit breaker spuriously. For per-request waits, use [`EventStream::recv_service_response(request_id, server, timeout)`](../apis/rust/node/src/event_stream/mod.rs) or [`EventStream::recv_action_result(goal_id, server, timeout)`](../apis/rust/node/src/event_stream/mod.rs) instead — they bound each individual request without tripping the dataflow-level circuit breaker. See `docs/patterns.md` §6 "Fault tolerance for correlated patterns".

### How It Works Internally

The daemon maintains an `InputDeadline` for each input with a timeout:

```
struct InputDeadline {
    timeout: Duration,                   // configured timeout
    last_received: Option<Instant>,      // last time data arrived (None = unarmed)
}
```

These are stored in `RunningDataflow.input_deadlines` keyed by `(NodeId, DataId)`.

**Deadline arming**: `last_received` starts as `None` at dataflow start. The circuit-breaker clock does not count against the input until the first message actually arrives (see `InputDeadline::is_timed_out`). This prevents false positives on inputs that are idle at startup — dora-rs/adora#149.

**Timeout detection** runs during the same 5-second health check interval. The `check_input_timeouts` function:

1. Scans all `input_deadlines` entries
2. For armed entries only (`last_received = Some(_)`), if `last_received.elapsed() > timeout`, the input is "broken"
3. The `(node_id, input_id)` pair is moved from `input_deadlines` to `broken_inputs`
4. The daemon calls `break_input()` which sends `InputClosed { id }` to the downstream node
5. If all of a node's inputs are now closed (and none are broken/recoverable), `AllInputsClosed` is sent and the node's restart is disabled

**Deadline arming/reset**: Every time data arrives on an input, its `last_received` is set to `Some(Instant::now())`, both arming a previously-unarmed deadline and resetting an already-armed one.

### Circuit Breaker: Auto-Recovery

The circuit breaker tracks broken inputs in `RunningDataflow.broken_inputs`. When new data arrives on a broken input:

1. The data is delivered to the node normally
2. The `broken_inputs` entry is removed
3. The input is re-added to `open_inputs`
4. A new `InputDeadline` is created (restarting the timeout)
5. An `InputRecovered { id }` event is sent to the node
6. The `circuit_breaker_recoveries` counter is incremented

This means recovery is fully automatic. If the upstream node restarts (via restart policy) and begins producing data again, downstream nodes seamlessly resume receiving it.

### Node-Side Handling

In Rust nodes, handle these events in your event loop:

```rust
use dora_node_api::{DoraNode, Event};

let (mut node, mut events) = DoraNode::init_from_env()?;
while let Some(event) = events.recv() {
    match event {
        Event::Input { id, data, .. } => {
            // Normal processing
        }
        Event::InputClosed { id } => {
            // Upstream stopped producing on this input.
            // You can: use cached data, skip processing, alert operator, etc.
        }
        Event::InputRecovered { id } => {
            // Upstream is back online for this input.
            // Resume normal processing.
        }
        Event::Stop(_) => break,
        _ => {}
    }
}
```

---

## InputTracker API (Rust)

The `InputTracker` helper tracks input health and caches the last received value per input, making graceful degradation easy.

```rust
use dora_node_api::{DoraNode, Event, InputTracker, InputState};

let (mut node, mut events) = DoraNode::init_from_env()?;
let mut tracker = InputTracker::new();

while let Some(event) = events.recv() {
    tracker.process_event(&event);

    match event {
        Event::Input { id, data, .. } => {
            // Fresh data available
        }
        Event::InputClosed { id } => {
            // Input timed out -- fall back to cached data
            if let Some(stale_data) = tracker.last_value(&id) {
                // Use stale_data as fallback
            }
        }
        Event::Stop(_) => break,
        _ => {}
    }

    // Check overall health
    if tracker.any_closed() {
        let closed: Vec<_> = tracker.closed_inputs();
        // Log or adjust behavior
    }
}
```

### Internal Design

`InputTracker` maintains two `HashMap`s:

- `states: HashMap<DataId, InputState>` -- current state per input (Healthy or Closed)
- `cache: HashMap<DataId, DoraArray>` -- last received value per input

On `Event::Input`, both maps are updated (state = Healthy, cache = data clone). On `Event::InputClosed`, only state changes (cache is preserved). On `Event::InputRecovered`, state is set back to Healthy. The cache is never cleared, so `last_value()` always returns the most recent data even after the input closes.

Note: `DoraArray` wraps an `Arc`-backed Arrow array, so the cache clone is reference-counted (cheap).

### API Reference

| Method | Returns | Description |
|--------|---------|-------------|
| `new()` | `InputTracker` | Create empty tracker |
| `process_event(&Event)` | `bool` | Update state. Returns true if event was relevant |
| `state(&DataId)` | `Option<InputState>` | Current state (Healthy or Closed) |
| `is_closed(&DataId)` | `bool` | Check if input is closed |
| `last_value(&DataId)` | `Option<&DoraArray>` | Last received value (available even when closed) |
| `closed_inputs()` | `Vec<&DataId>` | All currently closed inputs |
| `any_closed()` | `bool` | True if any tracked input is closed |

---

## Observability

The daemon tracks fault tolerance events with atomic counters (`FaultToleranceStats`) and logs a summary every 5 seconds during the health check interval.

### Counters

| Counter | Type | Incremented when |
|---------|------|-----------------|
| `restarts` | `AtomicU64` | A node restart is initiated (in spawn lifecycle) |
| `health_check_kills` | `AtomicU64` | A node is killed by the health check (unresponsive) |
| `startup_timeout_kills` | `AtomicU64` | A node is killed by the startup watchdog (failed to connect before init) |
| `input_timeouts` | `AtomicU64` | An input timeout fires (circuit breaker trips) |
| `circuit_breaker_recoveries` | `AtomicU64` | Data arrives on a broken input (auto-recovery) |

All counters use `Ordering::Relaxed` since they are informational and don't need strict ordering guarantees.

### Log Output

When any counter is non-zero, the daemon emits a structured log line:

```
INFO fault tolerance stats restarts=3 health_kills=0 input_timeouts=1 cb_recoveries=1
```

These counters are cumulative for the lifetime of the daemon process. They are not reset between dataflows.

---

## Distributed Health

In multi-daemon deployments, the coordinator monitors daemon heartbeats.

### Protocol

- **Heartbeat interval**: 3 seconds (coordinator sends heartbeat to each daemon)
- **Disconnect threshold**: 30 seconds without a response
- **Detection**: On each heartbeat sweep, the coordinator removes daemons that haven't responded within the threshold
- **Notification**: The coordinator broadcasts `PeerDaemonDisconnected { daemon_id }` to all remaining daemons

### DaemonInfo

The `ConnectedMachines` CLI query returns `Vec<DaemonInfo>`:

```rust
pub struct DaemonInfo {
    pub daemon_id: DaemonId,
    pub last_heartbeat_ago_ms: u64,  // milliseconds since last heartbeat
}
```

This allows monitoring tools to detect daemons that are alive but slow to respond.

### Daemon-Side Handling

When a daemon receives `PeerDaemonDisconnected`, it logs a structured warning:

```
WARN peer daemon disconnected daemon_id=machine-B
```

Currently this is informational. Future work may include automatic migration of nodes from the disconnected daemon.

---

## Coordinator State Persistence

A coordinator that holds its state only in memory (`--store memory`) forgets every dataflow when it crashes or restarts: the daemons keep their nodes running, but the restarted coordinator cannot list, stop or reconcile them.

The **redb store backend**, which the coordinator uses by default, solves this by persisting coordinator state to a single file on disk using [redb](https://docs.rs/redb), a pure-Rust embedded key-value store with copy-on-write B-trees that are crash-safe by design.

### Design: Stateless Coordinator with Stateful Backend

The coordinator itself remains stateless in the K8s sense -- it can be stopped and restarted at any time. All durable state lives in the store backend behind the `CoordinatorStore` trait:

```
Coordinator (stateless process)
    |
    v
CoordinatorStore trait
    |
    +-- InMemoryStore (--store memory, no persistence)
    +-- RedbStore     (default, persists to ~/.dora/coordinator.redb)
```

This separation means:
- The coordinator keeps its working state in memory. It reads the store at startup, on each heartbeat tick (the recovery timeout below), when it reconciles a reconnecting daemon's report, and for param requests
- All state mutations are written to the store at well-defined persistence points
- The store can be swapped without changing coordinator logic

### Enabling Persistence

```bash
# Default: persist to ~/.dora/coordinator.redb (same as `dora coordinator`)
dora coordinator --store redb

# Use custom path
dora coordinator --store redb:/path/to/coordinator.redb

# In-memory only (no persistence)
dora coordinator --store memory
```

The `redb` backend requires the `redb-backend` Cargo feature, which is enabled in the default CLI build.

### What Is Persisted

| Record | Key | Persisted Fields |
|--------|-----|-----------------|
| `DataflowRecord` | UUID (16 bytes) | uuid, name, descriptor (JSON), status, daemon IDs, node-to-daemon assignment, `uv` flag, whether the start barrier was released and which nodes exited before subscribing, generation counter, created/updated timestamps |
| Node param | `"{dataflow uuid}\0{node id}\0{key}"` | the value bytes set with `dora param set` |
| Param tombstone | same as node param | a token marking a deleted param, kept until a replay has told the node about the delete |
| `DaemonInfo` | DaemonId (postcard) | daemon ID, machine ID, labels |
| `BuildRecord` | UUID (16 bytes) | build ID, status, errors, created/updated timestamps |

Records are serialized with [postcard](https://docs.rs/postcard) for compact, fast encoding; param values are stored as given.

The coordinator does not write `BuildRecord`s yet, so builds are not persisted. Daemon records do not survive a restart either: the coordinator clears them at startup, and each daemon registers again when it reconnects.

### Dataflow Status Lifecycle

The coordinator persists dataflow status at every state transition:

```
Start command                    -->  Pending
All daemons spawned              -->  Running
Stop command                     -->  Stopping
All nodes finish                 -->  Succeeded  or  Failed { error }
Spawn failure or spawn timeout   -->  Failed { error, terminal: true }
Coordinator restart              -->  Recovering   (any non-final status)
All its daemons disconnect       -->  Recovering
A daemon reports it running      -->  Running      (from Recovering, Pending, or a non-terminal Failed)
Still Recovering after 60 s      -->  Failed { error: "recovery timeout (60s): no daemon reconnected", terminal: true }
```

`terminal: true` marks a verdict the coordinator has already given: a daemon that reports the dataflow as running later, even after another coordinator restart, cannot bring it back to `Running`.

Each persist call increments the record's `generation` counter, providing a monotonic version for conflict detection.

### Persistence Points

The coordinator writes to the store at these moments in the event loop:

1. **Dataflow started** (`ControlRequest::Start`) -- record created with status `Pending`
2. **Dataflow spawned** (`DataflowSpawnResult` success from all daemons) -- updated to `Running`
3. **Spawn failed** (`DataflowSpawnResult` error) -- updated to `Failed` with the actual error message
4. **Stop requested** (`ControlRequest::Stop` or `StopByName`) -- updated to `Stopping`
5. **All nodes finished** (`DataflowFinishedOnDaemon`) -- updated to `Succeeded` or `Failed` with per-node error details
6. **Graceful shutdown** (Ctrl-C or `Destroy` command) -- all running dataflows marked `Stopping` before stop messages are sent
7. **Start barrier released** (every node subscribed) -- the release and the nodes that exited before subscribing, so a daemon that missed the release gets it replayed after a restart
8. **Runtime topology change** (`dora node add`, `remove`, `replace`) -- the record is rewritten with the new nodes, keeping its status
9. **All daemons of a dataflow disconnected** -- updated to `Recovering`
10. **Param set or deleted** (`dora param set`, `dora param delete`) -- written before the change is forwarded to the node

If a dataflow record write fails, the coordinator logs a warning and continues operating with in-memory state. This prevents a store failure from blocking the dataflow lifecycle. A param write is different: if it fails, the request returns the error and the change is not forwarded.

### Startup Recovery

Nodes do not stop when the coordinator does. Their daemon keeps them running and tries to reconnect every second. If no attempt succeeds for 30 seconds, the daemon gives up and exits. While it is disconnected, the inputs the daemon produces itself, such as timer ticks, pause until it reconnects ([#4123](https://github.com/dora-rs/dora/issues/4123)).

When the coordinator starts on a store that holds data from a previous run:

1. It clears the stored daemon records; daemons register again when they reconnect.
2. Every dataflow record with a non-final status (`Pending`, `Running`, `Stopping`, `Recovering`) is marked `Recovering` and written back. `Succeeded` and `Failed` records are left unchanged.
3. When a daemon reconnects, it reports the dataflows it is still running. The coordinator moves each reported `Recovering` record back to `Running` and rebuilds the dataflow from the record and the nodes the daemon reported, so `dora list`, `dora stop` and `dora logs` work for it again. A record that is `Succeeded`, or `Failed` with `terminal: true`, is not revived; the coordinator stops its nodes instead.
4. The rebuilt dataflow gets its persisted params again: a daemon that missed the start barrier release gets the release and the params replayed, and a dataflow that runs on a single daemon gets its params replayed when that daemon reports. Params deleted while a daemon was away are removed from its nodes.
5. A record no daemon has reported 60 seconds after it became `Recovering` is marked `Failed { error: "recovery timeout (60s): no daemon reconnected", terminal: true }`.

The same `Recovering` path covers a running coordinator that loses every daemon of a dataflow (for example during a network partition): the record waits 60 seconds for a daemon to report it again.

`dora list` shows only the dataflows the coordinator holds in memory: the running ones and the last 200 that finished since it started. It does not read the store. A `Recovering` record is not listed while it waits, a record that hits the recovery timeout is not listed at all, and dataflows that finished before a restart stay in the store file but no longer appear in `dora list`. `dora clean` deletes the finished and failed records from the store.

### Error Detail Preservation

When a dataflow fails, the `Failed` status includes the actual per-node error messages rather than a generic string:

```
Failed { error: "node-1: exited with code 137; node-2: failed to spawn node: binary not found" }
```

Errors are collected from `DataflowDaemonResult.node_results` across all daemons, formatted as `node_id: error_message`, and joined with `; `.

### Schema Versioning

The redb database includes a `meta` table with a `schema_version` key. On open:

- If no version exists (fresh database), the current version is written
- If the stored version matches the binary's version, the database opens normally
- If there is a mismatch, the database is rejected with an error

This prevents silent data corruption when the serialization format of stored records changes between Dora versions. The current version is `SCHEMA_VERSION` in `libraries/coordinator-store/src/redb_store.rs`. A store written with a different version is rejected with an error that names both versions. `dora up` adds a hint to rerun it with `--recreate-store`; `dora coordinator` run directly prints only the error (see [Migrating from 0.x](migration-from-0.x.md#the-coordinator-store)).

### Integrity Check

Every time the store is opened, redb verifies the checksum of each page before any record is read. A file that was damaged after a clean shutdown (bit rot, a partial copy, an edit) is rejected with an error that starts with `redb store is corrupt` and names the file, instead of being served with altered or missing records. `dora up` adds a hint to rerun with `--recreate-store`, which archives the damaged file and starts with a fresh store. If redb can repair the damage by falling back to the previous commit, the store opens without its last write and the coordinator logs a warning. The check reads the whole file once per coordinator start.

The check is all or nothing: one damaged page anywhere in the file stops the coordinator from starting, even if that page holds a record it would never read again. To keep working before you decide what to do with the file, start the coordinator yourself with `dora coordinator --store memory`. It runs without persistence and leaves the damaged file in place, so you can inspect it or restore it from a backup instead of archiving it with `--recreate-store`.

### File Security

On Unix systems:
- The database file is set to `0600` (owner read/write only) after creation
- The default directory (`~/.dora/`) is set to `0700` (owner only)
- Custom paths provided via `redb:/path` are validated to reject `..` components

### Internal Architecture

```rust
// Store trait (libraries/coordinator-store/src/lib.rs)
pub trait CoordinatorStore: Send + Sync {
    fn put_dataflow(&self, record: &DataflowRecord) -> Result<()>;
    fn get_dataflow(&self, uuid: &Uuid) -> Result<Option<DataflowRecord>>;
    fn list_dataflows(&self) -> Result<Vec<DataflowRecord>>;
    fn delete_dataflow(&self, uuid: &Uuid) -> Result<()>;
    // ... daemon and build methods
}
```

The `RedbStore` implementation uses six redb tables: `meta` (the schema version), `daemons`, `dataflows` and `builds` with binary keys and postcard-serialized values, and `node_params` and `node_param_tombstones` keyed by `"{dataflow uuid}\0{node id}\0{key}"`. All operations are synchronous (redb is a synchronous library); the coordinator calls them directly from the async event loop since they are fast in-process operations.

A 64 MiB record-size limit is enforced symmetrically on both encode and decode, so a record can never be written that the reader would later refuse. postcard reads only from the slice it is handed and does not pre-allocate from a length prefix, so a corrupt row cannot drive a large allocation.

---

## Complete YAML Reference

```yaml
# Dataflow-level settings
health_check_interval: 2.0    # health check sweep interval (default: 5.0s)

nodes:
  - id: sensor-node
    path: ./target/debug/sensor
    inputs:
      tick: dora/timer/millis/100
    outputs:
      - frames

  - id: processor
    path: ./target/debug/processor

    # Restart policy
    restart_policy: on-failure    # never | on-failure | always
    max_restarts: 5               # 0 = unlimited
    restart_delay: 1.0            # initial backoff delay (seconds)
    max_restart_delay: 30.0       # max backoff cap (seconds)
    restart_window: 300.0         # reset counter after N seconds

    # Health monitoring
    health_check_timeout: 30.0    # kill if no activity for N seconds

    inputs:
      frames:
        source: sensor-node/frames
        input_timeout: 5.0        # circuit breaker timeout (seconds)
        queue_size: 10            # input buffer size (default: 10)
    outputs:
      - result
```

---

## Use Case Scenarios

### 1. Camera Pipeline with Intermittent Hardware Failures

A camera driver node occasionally crashes due to USB disconnects. The processing pipeline should survive these outages and resume when the camera reconnects.

```yaml
nodes:
  - id: camera-driver
    path: ./target/debug/camera-driver
    restart_policy: on-failure
    max_restarts: 0               # unlimited -- hardware failures are expected
    restart_delay: 2.0            # wait for USB to re-enumerate
    max_restart_delay: 30.0
    inputs:
      tick: dora/timer/millis/33  # ~30 FPS
    outputs:
      - frames

  - id: object-detector
    path: ./target/debug/detector
    inputs:
      frames:
        source: camera-driver/frames
        input_timeout: 5.0        # tolerate 5s camera outage
    outputs:
      - detections

  - id: planner
    path: ./target/debug/planner
    inputs:
      detections:
        source: object-detector/detections
        input_timeout: 10.0       # longer tolerance -- can plan with stale data
      lidar:
        source: lidar-driver/points
        input_timeout: 3.0
```

**What happens when the camera crashes:**

1. `camera-driver` exits with non-zero code
2. Daemon evaluates `on-failure` policy -> restart after 2s backoff
3. During the outage, `object-detector` receives `InputClosed { id: "frames" }` after 5s
4. `planner` receives `InputClosed { id: "detections" }` after 10s
5. Camera restarts, begins producing frames
6. `object-detector` receives new frame data + `InputRecovered { id: "frames" }` (circuit breaker recovers)
7. `planner` receives detections + `InputRecovered { id: "detections" }`

**Node-side handling in the planner:**

```rust
use dora_node_api::{DoraNode, Event, InputTracker};

let (mut node, mut events) = DoraNode::init_from_env()?;
let mut tracker = InputTracker::new();

while let Some(event) = events.recv() {
    tracker.process_event(&event);

    match event {
        Event::Input { id, data, .. } => match id.as_ref() {
            "detections" => plan_with_detections(&data),
            "lidar" => update_lidar_map(&data),
            _ => {}
        },
        Event::InputClosed { id } => match id.as_ref() {
            "detections" => {
                // Camera pipeline down -- plan with lidar only
                plan_lidar_only();
            }
            "lidar" => {
                // LiDAR down -- use last known detection data
                if let Some(stale) = tracker.last_value(&"detections".into()) {
                    plan_with_stale_detections(stale);
                }
            }
            _ => {}
        },
        Event::Stop(_) => break,
        _ => {}
    }
}
```

### 2. ML Inference Node with OOM Crashes

An ML inference node occasionally runs out of memory on large inputs. It should restart quickly but give up after repeated failures (indicating a systemic issue).

```yaml
nodes:
  - id: ml-inference
    path: ./target/debug/ml-inference
    restart_policy: on-failure
    max_restarts: 3
    restart_delay: 0.5
    restart_window: 60.0          # 3 restarts per minute
    health_check_timeout: 60.0    # ML inference can be slow
    inputs:
      images:
        source: preprocessor/images
    outputs:
      - predictions
```

**Behavior:**
- Node crashes from OOM -> restarts after 0.5s
- Crashes again on another large input -> restarts after 1.0s
- Crashes a third time -> restarts after 2.0s
- Crashes a fourth time within 60s -> `max_restarts` exceeded, node fails permanently
- If the node runs stably for 60s after the first crash, the restart window resets and it gets 3 more chances

### 3. Multi-Sensor Fusion with Graceful Degradation

A robot fuses data from multiple sensors. Individual sensors may fail, but the system should continue operating with reduced capability.

```yaml
nodes:
  - id: sensor-fusion
    path: ./target/debug/sensor-fusion
    inputs:
      camera:
        source: camera-node/frames
        input_timeout: 3.0
      lidar:
        source: lidar-node/points
        input_timeout: 3.0
      imu:
        source: imu-node/readings
        input_timeout: 1.0        # IMU is critical, short timeout
      gps:
        source: gps-node/fix
        input_timeout: 10.0       # GPS can be intermittent
    outputs:
      - fused-state
```

**Node-side with InputTracker:**

```rust
use dora_node_api::{DoraNode, Event, InputTracker};

let (mut node, mut events) = DoraNode::init_from_env()?;
let mut tracker = InputTracker::new();

while let Some(event) = events.recv() {
    tracker.process_event(&event);

    match event {
        Event::Input { id, data, .. } => {
            // Process fresh data from any sensor
            update_sensor(&id, &data);
            compute_and_send_fusion(&mut node, &tracker);
        }
        Event::InputClosed { id } => {
            // Sensor went offline -- adjust fusion weights
            eprintln!("sensor {id} offline, degrading");
            compute_and_send_fusion(&mut node, &tracker);
        }
        Event::InputRecovered { id } => {
            // Sensor back online
            eprintln!("sensor {id} recovered");
        }
        Event::Stop(_) => break,
        _ => {}
    }
}

fn compute_and_send_fusion(node: &mut DoraNode, tracker: &InputTracker) {
    // Use fresh data where available, stale cache for degraded sensors
    let camera = tracker.last_value(&"camera".into());
    let lidar = tracker.last_value(&"lidar".into());
    let imu = tracker.last_value(&"imu".into());

    if tracker.is_closed(&"imu".into()) {
        // IMU is critical -- switch to emergency mode
        emergency_stop(node);
        return;
    }

    // Fuse available sensors, weighting active ones higher
    let closed = tracker.closed_inputs();
    let active_count = 4 - closed.len();
    // ... fusion logic using active_count for confidence weighting
}
```

### 4. Long-Running Data Processing Pipeline

A batch processing pipeline runs continuously. The processing node occasionally hangs due to a third-party library bug. Health monitoring detects and recovers from these hangs.

```yaml
nodes:
  - id: data-ingest
    path: ./target/debug/ingest
    restart_policy: always        # always restart -- this is a long-running service
    max_restarts: 0               # unlimited
    restart_delay: 1.0
    inputs:
      tick: dora/timer/millis/1000
    outputs:
      - records

  - id: processor
    path: ./target/debug/processor
    restart_policy: on-failure
    max_restarts: 10
    restart_delay: 0.5
    restart_window: 600.0         # 10 restarts per 10 minutes
    health_check_timeout: 30.0    # kill if hung for 30s
    inputs:
      records: data-ingest/records
    outputs:
      - results

  - id: writer
    path: ./target/debug/writer
    restart_policy: on-failure
    max_restarts: 5
    restart_delay: 2.0            # give DB time to recover
    max_restart_delay: 60.0
    inputs:
      results:
        source: processor/results
        input_timeout: 60.0       # processor may be slow
```

**What happens when the processor hangs:**

1. Processor stops communicating with daemon
2. After 30s, health check detects the hang and kills the process
3. `health_check_kills` counter increments
4. Daemon evaluates `on-failure` -> restart after 0.5s
5. New processor instance starts, resumes consuming from `data-ingest`
6. `writer` may have received `InputClosed` during the 60s timeout -- or may not if the restart was fast enough
7. If `writer` did receive `InputClosed`, it gets `InputRecovered` when new results arrive

### 5. Distributed Deployment with Daemon Failure Detection

A multi-machine deployment where the coordinator monitors daemon health.

```
Machine A (coordinator + daemon):  camera-driver, preprocessor
Machine B (daemon):                ml-inference, postprocessor
Machine C (daemon):                planner, actuator-driver
```

**What happens when Machine B loses network:**

1. Coordinator's heartbeat to Machine B fails
2. After 30s without response, coordinator removes Machine B from active daemons
3. Coordinator broadcasts `PeerDaemonDisconnected { daemon_id: "machine-B" }` to Machine A and Machine C
4. Daemons on A and C log: `WARN peer daemon disconnected daemon_id=machine-B`
5. Nodes on A and C with inputs from Machine B's nodes receive `InputClosed` events (via their input timeouts)
6. CLI queries to `ConnectedMachines` show only A and C with their `last_heartbeat_ago_ms`

### 6. Coordinator Crash Recovery with redb Persistence

A long-running multi-daemon deployment where the coordinator must survive restarts without stopping the dataflows that are running.

```bash
# Start coordinator with persistent store
dora coordinator --store redb

# In another terminal, start a dataflow
dora start examples/rust-dataflow/dataflow.yml --name my-pipeline --detach

# Coordinator crashes or is killed (e.g., OOM, hardware failure)
# ... the daemons keep the nodes running and retry the connection ...

# Restart coordinator with the same store, within 30 seconds
dora coordinator --store redb
```

**What happens on restart:**

1. Coordinator opens `~/.dora/coordinator.redb` and reads persisted dataflow records
2. Finds `my-pipeline` with status `Running`, marks it `Recovering` and increments generation
3. Logs: `INFO coordinator restarted: dataflow <uuid> (Some("my-pipeline")) -> Recovering (waiting for daemon reconnect)`
4. The daemons reconnect and report `my-pipeline` as running; the record goes back to `Running`
5. `dora list`, `dora stop` and `dora logs` work for `my-pipeline` again, and its nodes kept their processes. Params set before the crash are replayed to the nodes
6. If no daemon reports `my-pipeline` within 60 seconds, its record in the store is marked `Failed` with `recovery timeout (60s): no daemon reconnected`. `dora list` does not show it

The key benefit: a coordinator restart does not stop running dataflows. The records of finished dataflows also stay in the store file, but `dora list` does not show them after a restart. With `--store memory`, the restarted coordinator has no record of what was running before the crash.

### 7. Periodic Batch Job with Always-Restart

A node that processes batches and exits when done. It should restart to process the next batch.

```yaml
nodes:
  - id: batch-processor
    path: ./target/debug/batch-proc
    restart_policy: always        # restart even on clean exit
    max_restarts: 0               # unlimited
    restart_delay: 10.0           # wait 10s between batches
    max_restart_delay: 10.0       # no exponential growth
    inputs:
      trigger: dora/timer/millis/1  # immediate first trigger
    outputs:
      - batch-result
```

The node processes one batch, exits with code 0, waits 10s, then restarts to process the next. The `always` policy ensures restarts even on success. Setting `restart_delay == max_restart_delay` gives a constant delay.

---

## Best Practices

**Start with `on-failure`**. Use `always` only for nodes that are expected to exit and restart (e.g., periodic batch jobs).

**Set `max_restarts`**. Unlimited restarts can mask bugs. Start with 3-5 and increase if needed. Use `max_restarts: 0` only for nodes where crashes are expected and unavoidable (hardware drivers, external API clients).

**Use `restart_window`**. Prevents permanent restart loops. A window of 60-300 seconds is typical. Without a window, a node that crashes at startup will exhaust its restart budget immediately.

**Tune `restart_delay`**. Start with 0.5-1.0 seconds. Too short causes thrashing; too long delays recovery. Match the delay to your node's typical startup time and the root cause of failures:
- USB/hardware reconnection: 2-5s
- Network service reconnection: 1-3s
- OOM/transient bugs: 0.5-1.0s

**Set `health_check_timeout` generously**. Should be at least 2-3x your node's longest expected processing time. ML inference nodes may need 60s+. If too short, healthy nodes get killed during normal processing.

**Set `input_timeout` per input**. Not all inputs need the same timeout. Use shorter timeouts for high-frequency inputs (IMU, camera) and longer timeouts for slow/bursty sources (GPS, batch results). A good starting point is 3-5x the expected publish interval.

**Use `InputTracker` for critical paths**. When a node must keep running even with degraded inputs, use `InputTracker` to fall back to cached data. This is essential for sensor fusion, planning, and control nodes.

**Keep the default `redb` store in production**. It lets a restarted coordinator take back the dataflows that are still running and keeps their params. `--store memory` is fine for development but loses all state on exit. The redb file is small (proportional to the number of dataflow records) and adds negligible overhead.

**Combine features for defense in depth**:
- `restart_policy` + `restart_delay` -> recover from node crashes
- `health_check_timeout` -> recover from hung nodes
- `input_timeout` -> detect stale upstream data
- `InputTracker` -> graceful degradation in node code
- `--store redb` -> survive coordinator crashes
