# Rust API Reference

This document covers the two main Rust crates for building Dora dataflow components:

- **`dora-node-api`** -- for standalone node executables
- **`dora-operator-api`** -- for in-process operators managed by the Dora runtime

---

## Node API (`dora-node-api`)

Add to your `Cargo.toml`:

```toml
[dependencies]
dora-node-api = { workspace = true }
```

See [Arrow version policy](#arrow-version-policy) if your node needs to name
Arrow types directly (e.g. to build a `StructArray` or share arrays with
polars/datafusion/parquet).

### DoraNode

The primary struct for sending outputs and retrieving node information. Obtained through one of the initialization functions below.

#### Initialization

```rust
// Recommended: auto-detect environment (daemon, testing, or interactive).
pub fn init_from_env() -> NodeResult<(Self, EventStream)>

// Same as init_from_env but errors instead of falling back to interactive mode.
pub fn init_from_env_force() -> NodeResult<(Self, EventStream)>

// For dynamic nodes: connect to the daemon by node ID.
pub fn init_from_node_id(node_id: NodeId) -> NodeResult<(Self, EventStream)>

// Try init_from_env first; fall back to init_from_node_id.
pub fn init_flexible(node_id: NodeId) -> NodeResult<(Self, EventStream)>

// Standalone interactive mode (prompts for inputs on the terminal).
pub fn init_interactive() -> NodeResult<(Self, EventStream)>

// Integration test mode with synthetic inputs/outputs.
pub fn init_testing(
    input: TestingInput,
    output: TestingOutput,
    options: TestingOptions,
) -> NodeResult<(Self, EventStream)>
```

`init_from_env` is the recommended entry point. It checks, in order:

1. Thread-local testing state set by `setup_integration_testing`
2. `DORA_NODE_CONFIG` environment variable (set by the daemon)
3. `DORA_TEST_WITH_INPUTS` environment variable (file-based integration testing)
4. Interactive terminal fallback (only if stdin is a TTY)

#### Sending Outputs

All send methods silently ignore output IDs not declared in the dataflow YAML.

```rust
// Send an Arrow array. Copies data into shared memory when beneficial.
pub fn send_output(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    data: impl IntoArrow,
) -> NodeResult<()>

// Send raw bytes. Copies into shared memory when beneficial.
pub fn send_output_bytes(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    data_len: usize,
    data: &[u8],
) -> NodeResult<()>

// Send raw bytes via a closure for zero-copy writing.
pub fn send_output_raw<F>(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    data_len: usize,
    data: F,
) -> NodeResult<()>
where
    F: FnOnce(&mut [u8])

// Send a pre-allocated DataSample. The sample must already hold a
// self-describing Arrow IPC stream; prefer send_output, which encodes for you.
pub fn send_output_sample(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    sample: Option<DataSample>,
) -> NodeResult<()>

// Report output IDs as closed. No further sends allowed for those IDs.
pub fn close_outputs(&mut self, outputs_ids: Vec<DataId>) -> NodeResult<()>
```

#### Service, Action, and Streaming Helpers

Higher-level methods for the [communication patterns](patterns.md). These use well-known metadata keys to correlate requests, goals, responses, and streaming segments.

```rust
// Generate a unique, time-ordered ID (UUID v7) for correlation.
pub fn new_request_id() -> String
pub fn new_goal_id() -> String   // alias for new_request_id

// Send a service request. Injects a `request_id` into parameters and returns it.
pub fn send_service_request(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    data: impl IntoArrow,
) -> NodeResult<String>

// Send a service response. Semantic alias for send_output.
// Caller must pass through the request_id from the incoming request's metadata.
pub fn send_service_response(
    &mut self,
    output_id: DataId,
    parameters: MetadataParameters,
    data: impl IntoArrow,
) -> NodeResult<()>
```

**Service example** (client sends request, server replies):
```rust
// Client: auto-generates and injects request_id
let rid = node.send_service_request("request".into(), params, data)?;

// Server: pass through metadata.parameters (includes request_id)
node.send_service_response("response".into(), metadata.parameters, result)?;
```

**Action example** (client sends goal, server streams feedback + result):
```rust
use dora_node_api::{GOAL_ID, GOAL_STATUS, GOAL_STATUS_SUCCEEDED, Parameter};

// Client: generate goal_id, attach to params
let goal_id = DoraNode::new_goal_id();
params.insert(GOAL_ID.to_string(), Parameter::String(goal_id));
node.send_output("goal".into(), params, data)?;

// Server: extract goal_id, send feedback/result with goal_status
let gid = get_string_param(&metadata.parameters, GOAL_ID);
```

**Streaming example** (real-time voice/video pipeline with interruption):
```rust
use dora_node_api::StreamSegment;

// Create a streaming segment builder (auto-generates session_id)
let mut seg = StreamSegment::new();

// Send chunks with auto-incrementing seq
node.send_stream_chunk("text".into(), &mut seg, false, chunk_data)?;
// Mark final chunk of a segment
node.send_stream_chunk("text".into(), &mut seg, true, last_chunk)?;

// On user interruption: flush downstream queues and start a new segment
let flush_params = seg.flush();
node.send_output("text".into(), flush_params, empty_data)?;
```

See [patterns.md](patterns.md) for the full guide and [examples/service-example](../examples/service-example) and [examples/action-example](../examples/action-example) for working code.

#### Data Allocation

```rust
// Allocate a DataSample of the given size.
// Uses shared memory for data >= ZERO_COPY_THRESHOLD (4096 bytes).
pub fn allocate_data_sample(&mut self, data_len: usize) -> NodeResult<DataSample>
```

#### Node Information

```rust
// Node ID from the dataflow YAML.
pub fn id(&self) -> &NodeId

// Unique identifier for this dataflow run.
pub fn dataflow_id(&self) -> &DataflowId

// Input/output configuration for this node.
pub fn node_config(&self) -> &NodeRunConfig

// True if this node was restarted after a previous exit or failure.
pub fn is_restart(&self) -> bool

// Number of times this node has been restarted (0 on first run).
pub fn restart_count(&self) -> u32

// Parsed dataflow YAML descriptor.
pub fn dataflow_descriptor(&self) -> NodeResult<&Descriptor>
```

#### Health Reporting

A node can mark itself `Degraded` for a fault only it can see, such as a
bridge whose remote peer went offline. The node keeps running; `dora node
list`, `dora doctor` and `dora inspect top` show `Degraded` until the node
clears it or restarts.

```rust
// Show this node as `Degraded`. The daemon logs `reason`, cut to
// `NodeHealth::MAX_REASON_BYTES` (256). Reporting only on changes is enough.
pub fn report_degraded(&mut self, reason: impl Into<String>) -> eyre::Result<()>

// Clear an earlier `report_degraded`.
pub fn clear_degraded(&mut self) -> eyre::Result<()>
```

Both fail without contacting the daemon when the daemon predates health
reports, since such a daemon never answers the request. In
integration-testing mode they print the report and succeed.

```rust
match peer.state() {
    PeerState::Offline => node.report_degraded("CAN bus offline")?,
    PeerState::Online => node.clear_degraded()?,
}
```

#### Logging

Rust nodes have two ways to emit structured logs. Both produce identical structured log entries in the daemon.

**Option 1: Node API (recommended for most cases)**

All log methods emit structured JSONL to stdout, which the daemon parses automatically. Works with `min_log_level` filtering, `send_logs_as` routing, and `dora/logs` subscribers.

```rust
// General structured log. Level: "error", "warn", "info", "debug", "trace".
pub fn log(&self, level: &str, message: &str, target: Option<&str>)

// Structured log with additional key-value fields.
pub fn log_with_fields(
    &self,
    level: &str,
    message: &str,
    target: Option<&str>,
    fields: Option<&BTreeMap<String, String>>,
)

// Convenience methods (no target parameter).
pub fn log_error(&self, message: &str)
pub fn log_warn(&self, message: &str)
pub fn log_info(&self, message: &str)
pub fn log_debug(&self, message: &str)
pub fn log_trace(&self, message: &str)
```

**Option 2: Rust `tracing` crate**

When dora's tracing subscriber is initialized (via `init_tracing()` or the default feature), `tracing::info!()` etc. output structured JSON to stdout that the daemon parses identically:

```rust
tracing::info!("Sensor started");
tracing::warn!(sensor_id = "temp-01", "High temperature");
```

Use `tracing` when you want ecosystem integration (spans, instrumentation, OpenTelemetry). Use `node.log_*()` when you want explicit control or structured fields as `BTreeMap`.

| Method | Structured? | Fields? | OpenTelemetry? | Best for |
|--------|------------|---------|----------------|----------|
| `node.log_info(msg)` | Yes | No | No | Quick one-liner |
| `node.log_with_fields(...)` | Yes | Yes (BTreeMap) | No | Structured key-value context |
| `tracing::info!(key = val, msg)` | Yes | Yes (spans) | Yes | Ecosystem integration, OTel |
| `println!()` | No (`stdout` level) | No | No | Quick debugging |

---

### EventStream

Asynchronous iterator over incoming events destined for this node. Implements the `futures::Stream` trait.

The event stream closes itself after a `Stop` event is received. Nodes should exit once the stream ends.

A `Stop(StopCause::AllInputsClosed)` is only returned once every input queued before it has been returned, so breaking out of the loop on it loses no inputs. A `Stop(StopCause::Manual)` (`dora stop`, Ctrl-C) is returned ahead of queued inputs so the node can react quickly.

```rust
// Block until the next event arrives. Returns None when the stream closes.
// Uses an internal EventScheduler that may reorder events for fairness.
pub fn recv(&mut self) -> Option<Event>

// Block with a timeout. Returns an Event::Error on timeout.
pub fn recv_timeout(&mut self, dur: Duration) -> Option<Event>

// Async receive with EventScheduler reordering.
pub async fn recv_async(&mut self) -> Option<Event>

// Async receive with a timeout. Returns Event::Error on timeout.
pub async fn recv_async_timeout(&mut self, dur: Duration) -> Option<Event>

// Non-blocking receive. Returns TryRecvError::Empty if nothing is ready.
pub fn try_recv(&mut self) -> Result<Event, TryRecvError>

// Drain all buffered events without blocking.
// Returns Some(Vec::new()) if nothing is ready; None if the stream is closed.
pub fn drain(&mut self) -> Option<Vec<Event>>

// True if no events are buffered in the scheduler or receiver.
pub fn is_empty(&self) -> bool

// Returns and resets accumulated drop counts per input ID, across every
// loss site:
//   - The scheduler's per-input queue. For `drop_oldest` inputs drops
//     happen at `queue_size`; for `backpressure` inputs at 10x `queue_size`
//     (hard safety cap).
//   - A `drop_oldest` input's messages on the direct zero-copy path while
//     they wait in the node, in the shared zenoh ingress channel or the
//     scheduler: past `queue_size`, the oldest is discarded as a new one
//     arrives.
//   - That channel itself, which a payload on the direct path overflows
//     before the per-input policy ever applies. It is sized from the *sum*
//     of the node's input `queue_size`s (floor 64), so raising any input's
//     `queue_size` deepens it.
pub fn drain_drop_counts(&mut self) -> HashMap<DataId, u64>
```

`EventStream` also implements `futures::Stream<Item = Event>`, so it can be used with `StreamExt::next()` and other combinators. Unlike `recv`/`recv_async`, the `Stream` implementation does **not** use the EventScheduler, preserving chronological event order.

---

### Event

Represents an incoming event. This enum is `#[non_exhaustive]` -- ignore unknown variants to stay forward-compatible.

```rust
#[non_exhaustive]
pub enum Event {
    // An input was received from another node.
    Input {
        id: DataId,           // input ID from the YAML (not the sender's output ID)
        metadata: Metadata,   // timestamp and type information
        data: DoraArray,      // Apache Arrow data, owned by dora
    },

    // The sender mapped to this input exited; no more data will arrive.
    InputClosed { id: DataId },

    // A previously closed input recovered (e.g., upstream node came back after timeout).
    InputRecovered { id: DataId },

    // An upstream node has restarted. Useful for resetting caches or state.
    NodeRestarted { id: NodeId },

    // The event stream is about to close. See StopCause for the reason.
    Stop(StopCause),

    // Instructs the node to reload an operator (used internally by the runtime).
    Reload { operator_id: Option<OperatorId> },

    // An unexpected internal error. Log it for debugging.
    Error(String),
}
```

### StopCause

```rust
#[non_exhaustive]
pub enum StopCause {
    // Explicit stop via `dora stop` or Ctrl-C. Exit promptly or be killed.
    Manual,

    // All inputs were closed (upstream nodes exited). Only sent if the node has inputs.
    // `recv`/`recv_async` yield it only once no inputs are left queued.
    AllInputsClosed,
}
```

---

### Supporting Types

#### DataSample

A data region suitable for sending as an output message. Uses shared memory for data >= `ZERO_COPY_THRESHOLD` to enable zero-copy transfer.

Implements `Deref<Target = [u8]>` and `DerefMut` for reading and writing the underlying bytes.

#### Metadata and MetadataParameters

```rust
// Full metadata attached to every input event.
pub struct Metadata {
    // Contains timestamp, Arrow type info, and user-defined parameters.
}

// User-controlled metadata fields attached when sending outputs.
// Type alias for BTreeMap<String, Parameter>.
// Default is empty. Pass metadata.parameters from an input to forward metadata.
pub type MetadataParameters = BTreeMap<String, Parameter>;

// A single metadata parameter value.
pub enum Parameter {
    Bool(bool), Integer(i64), Float(f64), String(String),
    ListInt(Vec<i64>), ListFloat(Vec<f64>), ListString(Vec<String>),
    Timestamp(DateTime<Utc>),
}

// Extract typed parameters, returning None if missing or wrong type.
pub fn get_string_param<'a>(params: &'a MetadataParameters, key: &str) -> Option<&'a str>
pub fn get_integer_param(params: &MetadataParameters, key: &str) -> Option<i64>
pub fn get_bool_param(params: &MetadataParameters, key: &str) -> Option<bool>
```

**Well-known metadata keys** (for [communication patterns](patterns.md)):

| Constant | Value | Used by |
|----------|-------|---------|
| `REQUEST_ID` | `"request_id"` | Service request/response correlation |
| `GOAL_ID` | `"goal_id"` | Action goal identification |
| `GOAL_STATUS` | `"goal_status"` | Action result status |
| `GOAL_STATUS_SUCCEEDED` | `"succeeded"` | Goal completed successfully |
| `GOAL_STATUS_ABORTED` | `"aborted"` | Goal aborted by server |
| `GOAL_STATUS_CANCELED` | `"canceled"` | Goal canceled by client |
| `SESSION_ID` | `"session_id"` | Streaming session identifier |
| `SEGMENT_ID` | `"segment_id"` | Streaming segment within a session |
| `SEQ` | `"seq"` | Streaming chunk sequence number |
| `FIN` | `"fin"` | Last chunk of a streaming segment |
| `FLUSH` | `"flush"` | Discard older queued messages on input |

All constants are re-exported from `dora_node_api`.

#### Identity Types

```rust
// Unique identifier for a running dataflow instance (UUID v4).
pub struct DataflowId(/* ... */);

// Node identifier, as defined in the dataflow YAML.
pub struct NodeId(/* ... */);

// Input/output identifier, as defined in the dataflow YAML.
pub struct DataId(/* ... */);
```

#### Error Types

```rust
#[derive(Debug, Error)]
pub enum NodeError {
    Init(String),        // config parsing, env vars, daemon handshake
    Connection(String),  // daemon connection lost
    Output(String),      // send or close failure
    Data(String),        // allocation or descriptor parsing
    Internal(eyre::Report),  // catch-all for unexpected errors
}

pub type NodeResult<T> = Result<T, NodeError>;
```

#### TryRecvError

```rust
pub enum TryRecvError {
    Empty,   // no event available right now
    Closed,  // event stream has been closed
}
```

#### ZERO_COPY_THRESHOLD

```rust
pub const ZERO_COPY_THRESHOLD: usize = 4096;
```

Messages at or above this threshold are published through zenoh shared memory for zero-copy transfer; smaller messages are published through zenoh with a heap-buffered `put`. Outputs that cannot take the direct zenoh path — an output whose consumer lives on another daemon, or one with a consumer declaring `queue_policy: backpressure`, for example — fall back to the daemon path (TCP) regardless of size, and that path enforces the 64 MiB daemon message limit.

A zero-copy payload is read in place from the sender's shared memory, so a node must never modify a sample after sending it, and co-located nodes are trusted not to. See [Trust Model](architecture.md#trust-model).

#### DoraArray

```rust
// A dora-owned Apache Arrow array. The inner array is private.
pub struct DoraArray { /* private */ }

impl DoraArray {
    pub fn len(&self) -> usize;
    pub fn is_empty(&self) -> bool;
    pub fn null_count(&self) -> usize;
    pub fn type_name(&self) -> String;   // e.g. "UInt64"
}
```

Data from `Event::Input` arrives as `DoraArray`. Use the `TryFrom<&DoraArray>`
conversions (`bool`, the primitive integer/float types, `String`, `&str`, the
`chrono` date/time types, `&[T]` and `Vec<T>` of the primitive types,
`Vec<bool>`, `Vec<String>`) or `into_vec::<T>()` to extract typed values
without naming an Arrow type.

To reach the Arrow array itself, enable the feature naming your Arrow major —
see [Arrow version policy](#arrow-version-policy).

`IntoArrow` is the other direction, and what `send_output` takes:

```rust
pub trait IntoArrow {
    fn into_arrow(self) -> DoraArray;
}
```

It is implemented for booleans, strings, the primitive integer/float types,
`Vec`s of those, a few `chrono` types, `()` (an empty null array, for
metadata-only outputs), and `DoraArray` itself.

---

### Arrow version policy

`dora-node-api`'s public API is frozen for the life of 1.x, and Arrow ships a
major roughly every 6–8 weeks. If an Arrow type appeared in that frozen API,
dora 1.x would be pinned to one Arrow major for its whole life and users would
have to choose between current dora and current polars/datafusion/parquet.

So it does not. Every ungated signature uses the dora-owned `DoraArray` /
`IntoArrow`, and Arrow is reachable only through **explicitly versioned,
opt-in features**:

```toml
[dependencies]
# Nothing extra needed if your node never names an Arrow type.
dora-node-api = "1"

# Naming Arrow 59 — dora's current internal major. Free: no conversion, and
# no extra copy of Arrow in your build.
dora-node-api = { version = "1", features = ["arrow-v59"] }
```

| Feature | Re-export | `DoraArray` accessors | Cost |
|---|---|---|---|
| *(none)* | — | `len`, `is_empty`, `null_count`, `type_name`, `TryFrom`, `into_vec` | — |
| `arrow-v59` | `dora_node_api::arrow_v59` | `as_array`, `into_inner`, `from_array`, `From<ArrayRef>` | free (borrow) |
| `arrow-v58` | `dora_node_api::arrow_v58` | `TryFrom`/`TryInto` in both directions | one Arrow C Data Interface hop; no buffer copy |

Conversions to and from a non-internal major are **fallible** — the Arrow C
Data Interface cannot represent every array layout, and arrow-rs surfaces that
as a `Result` — so they are `TryFrom`/`TryInto`, never `From`/`Into`:

```rust
use dora_node_api::{DoraArray, arrow_v58};
use arrow_v58::array::{Array, ArrayRef};

// Arrow 58 -> dora. `&dyn Array` (or `&ArrayRef`) is the source type; a
// generic `&A: Array` impl is not possible, see below.
let payload = DoraArray::try_from(&my_arrow58_array as &dyn Array)?;

// dora -> Arrow 58.
let back: ArrayRef = (&payload).try_into()?;
```

The source types are concrete rather than generic because coherence forbids
`impl<A: Array> TryFrom<&A> for DoraArray`: it overlaps core's
`impl<T, U: Into<T>> TryFrom<U> for T`, since a downstream crate may add
`impl From<&TheirType> for DoraArray` and `A` could be instantiated at
`TheirType`.

There is deliberately no `pub use arrow;`. A bare `arrow` re-export changes
meaning silently when dora bumps its internal major. `arrow_v59` cannot: it
either exists and means Arrow 59, or it is visibly gone.

Cargo unifies semver-compatible versions, so if you declare `arrow = "59"`
yourself you get *the same crate instance* as `dora_node_api::arrow_v59` — the
types are interchangeable, not merely similar. Two different Arrow majors also
coexist fine (distinct crates, distinct symbols, pure Rust).

#### Support window

- **Adding an `arrow-vN` feature is additive** and can land in any minor.
- **Removing one is breaking** and waits for a major, after at least one
  release carrying `#[deprecated]`.
- At ~8 Arrow majors a year dora carries **two or three** at a time: the
  current internal major plus one or two older ones.
- When dora moves its internal major (say 59 → 60), `arrow-v60` is added and
  becomes the free/borrowing one; `arrow-v59` keeps working but demotes to a
  *converting* `TryFrom` pair over the C Data Interface, exactly like
  `arrow-v58` today. Nothing silently changes meaning.

#### Not covered by the guarantee

`dora_arrow_convert::internal` is an Arrow-typed seam for dora's own crates
(the C/C++/Python bindings, the record/replay nodes). It is not re-exported
from `dora-node-api`, it names dora's internal Arrow major, and it is
**exempt from the semver guarantee** — it changes whenever the internal major
does. Use the version-gated accessors instead.

---

### InputTracker

Helper for tracking input health and caching the last received value per input. Useful for graceful degradation when upstream nodes time out.

```rust
pub struct InputTracker { /* ... */ }

impl InputTracker {
    pub fn new() -> Self

    // Update state from an event. Returns true if the event was relevant.
    pub fn process_event(&mut self, event: &Event) -> bool

    // Current state of an input (Healthy or Closed), if tracked.
    pub fn state(&self, id: &DataId) -> Option<InputState>

    // True if the input is currently closed.
    pub fn is_closed(&self, id: &DataId) -> bool

    // Last received value for an input. Available even when closed.
    pub fn last_value(&self, id: &DataId) -> Option<&DoraArray>

    // All inputs currently in Closed state.
    pub fn closed_inputs(&self) -> Vec<&DataId>

    // True if any tracked input is closed.
    pub fn any_closed(&self) -> bool
}

pub enum InputState {
    Healthy,  // receiving data normally
    Closed,   // upstream exited or timed out
}
```

---

### Integration Testing

The `integration_testing` module provides tools for testing nodes without a running daemon.

#### setup_integration_testing

Sets up thread-local state so that the next call to `DoraNode::init_from_env` on the same thread initializes in test mode.

```rust
pub fn setup_integration_testing(
    input: TestingInput,
    output: TestingOutput,
    options: TestingOptions,
)
```

#### TestingInput

```rust
pub enum TestingInput {
    // Load events from a JSON file (must deserialize to IntegrationTestInput).
    FromJsonFile(PathBuf),

    // Provide events directly.
    Input(IntegrationTestInput),
}
```

#### TestingOutput

```rust
pub enum TestingOutput {
    // Write outputs to a JSONL file (created or overwritten).
    ToFile(PathBuf),

    // Write outputs as JSONL to any writer.
    ToWriter(Box<dyn std::io::Write + Send>),

    // Send each output as a JSON object to the paired `OutputReceiver`.
    // Build the pair with `integration_testing::output_channel()` and read it
    // with `integration_testing::drain_outputs()` once the node has finished.
    // Unbounded because nothing drains the channel while the node runs.
    ToChannel(OutputSender),
}
```

#### TestingOptions

```rust
#[derive(Debug, Clone, Default)]
pub struct TestingOptions {
    // Skip time offsets in outputs for deterministic comparison.
    pub skip_output_time_offsets: bool,
}
```

#### Environment Variable Testing

Nodes using `init_from_env` also support file-based testing via environment variables:

| Variable | Description |
|----------|-------------|
| `DORA_TEST_WITH_INPUTS` | Path to a JSON input file (`IntegrationTestInput` format) |
| `DORA_TEST_WRITE_OUTPUTS_TO` | Path for the output JSONL file (default: `outputs.jsonl` next to inputs) |
| `DORA_TEST_NO_OUTPUT_TIME_OFFSET` | If set, omit time offsets for deterministic outputs |

---

## Operator API (`dora-operator-api`)

Operators are in-process components managed by the Dora runtime. They are compiled as shared libraries (`.so`/`.dylib`/`.dll`) and loaded by the runtime.

Add to your `Cargo.toml`:

```toml
[dependencies]
dora-operator-api = { workspace = true }

[lib]
crate-type = ["cdylib"]
```

### DoraOperator Trait

```rust
pub trait DoraOperator: Default {
    fn on_event(
        &mut self,
        event: &Event,
        output_sender: &mut DoraOutputSender,
    ) -> Result<DoraStatus, String>;
}
```

Implement this trait to define your operator's behavior. The runtime calls `on_event` for each incoming event. Return `DoraStatus` to control execution flow.

### Event (Operator)

The operator `Event` enum is simpler than the node `Event` and uses `&str` for IDs.

```rust
#[non_exhaustive]
pub enum Event<'a> {
    // An input was received.
    Input { id: &'a str, data: DoraArray },

    // Failed to parse the input data as an Arrow array.
    InputParseError { id: &'a str, error: String },

    // An input was closed by the sender.
    InputClosed { id: &'a str },

    // The operator should stop.
    Stop,
}
```

### DoraOutputSender

```rust
pub struct DoraOutputSender<'a>(/* ... */);

impl DoraOutputSender<'_> {
    // Send an output. `id` is the output ID from your dataflow YAML.
    pub fn send(&mut self, id: &str, data: impl IntoArrow) -> Result<(), String>
}
```

### DoraStatus

Returned from `on_event` to control the operator lifecycle.

```rust
pub enum DoraStatus {
    Continue,  // keep running, wait for the next event
    Stop,      // stop this operator
    StopAll,   // stop the entire dataflow
}
```

### register_operator! Macro

Generates the FFI entry points required by the Dora runtime to load and call your operator.

```rust
use dora_operator_api::register_operator;

register_operator!(MyOperator);
```

This must be called exactly once per crate, at the top level, with the type that implements `DoraOperator`.

---

## Stability scope at 1.0

dora 1.0 freezes a public API for the life of the 1.x series. This section
states exactly what that covers, because several parts of the tree are
shipped deliberately *outside* it and a docstring saying "unstable" is not by
itself a mechanism.

**The membership of these three lists is the reviewable decision.** The
mechanism (below) is straightforward; which crate belongs in which tier is a
judgement call.

### Covered by the 1.0 guarantee

| Crate | Why |
|---|---|
| `dora-node-api` | The API nodes are written against |
| `dora-node-api-c` | The C node API and its checked-in header, `apis/c/node/node_api.h` |
| `dora-node-api-cxx` | The C++ node API, via the `cxx` bridge |
| `dora-node-api-python` | The Python node API, shipped as the `dora-rs` wheel |
| `dora-arrow-convert` | `DoraArray` / `IntoArrow` appear in `dora-node-api` signatures |
| `dora-message` | The wire protocol; a break here desynchronizes deployed components |
| `dora-cli` | The `dora` command, its subcommands, and the dataflow YAML schema |

Breaking any of these requires a 2.0. The four node APIs are covered on equal
terms: dora advertises Rust, C, C++ and Python as first-class node languages,
so freezing only the Rust one would leave the majority of the user-facing
surface unstated.

Two consequences worth naming, because the covered tier is what a 2.0 is
measured against:

- **`dora-node-api-python` is `publish = false`.** It reaches users as the
  `dora-rs` wheel on PyPI rather than as a crate, so the guarantee attaches to
  the Python module surface — the names importable from `dora` — not to a
  crates.io API. The CUDA helpers moved out to `dora_tensor_pool` in #3249,
  which keeps the exempt tensor-pool surface out of the frozen module.
- **The C and C++ APIs name Arrow types across the FFI boundary** and both
  depend on `dora-node-api` with the `arrow-v59` feature, while the Arrow major
  version is itself outside the guarantee (below). These do not conflict: what
  crosses the boundary is the Arrow **C Data Interface** (`ArrowArray` /
  `ArrowSchema`), a stable ABI specified by Arrow independently of any arrow-rs
  release. The frozen contract is the C header and that ABI; the arrow-rs major
  version behind it stays exempt.
- **`dora-message`'s control plane is frozen on the wire, not as a Rust API.** The CLI↔coordinator↔daemon modules (`cli_to_coordinator`, `coordinator_to_cli`, `coordinator_to_daemon`, `daemon_to_coordinator`) are JSON with named fields and externally-tagged enums, and nothing outside this workspace names their types. A command grows by appending a `#[serde(default)]` field to a variant that is `#[non_exhaustive]` — an old peer ignores the unknown key, a new peer defaults the missing one — and the variant is built through a constructor (`ControlRequest::topic_subscribe`, `RegisterResult::ok`). Default only where the default *is* the old behaviour; where absence has to change the outcome, make the field an `Option` and decide on `None` explicitly, as `check_topic_protocol` does for `protocol_version`. Marking a variant `#[non_exhaustive]` is a one-time Rust-API break, accepted for the current baseline in `scripts/qa/semver_accept.py`; the field additions after it are minor. A new *variant* is still a deliberate decision: an old peer fails with `unknown variant`, which breaks a rolling upgrade where daemons restart one at a time. The wire gate applies the same rule — field appended: warn, field removed, retyped or variant removed: break — and keeps the strict positional match for the postcard modules, where an appended field shifts every later byte. For these modules it does not check whether the appended field carries `#[serde(default)]`; a non-`Option` field without it makes every older peer's request fail with `missing field`, so the reviewer checks that.
- **The node config is frozen on the wire, and grows through `NodeConfigV2`.** A daemon hands each node its config as YAML (`DORA_NODE_CONFIG`, `DORA_RUNTIME_CONFIG`) or, for a dynamic node, as JSON, and a node built against one 1.x `dora-node-api` must work with any 1.x daemon. `daemon_to_node::NodeConfig`, `RuntimeConfig` and `dynamic_node::DynamicNodeConfigReply` are exhaustive public types and stay unchanged. Dora itself uses `node_config::NodeConfigV2`, `RuntimeConfigV2` and `dynamic_node::DynamicNodeConfigReplyV2`, which have the same serialized shape but are `#[non_exhaustive]`, so a field can be added to them in a minor release. Their constructors, `into_parts()` and the `…Parts` structs are `#[doc(hidden)]` and internal to dora. The wire gate checks these types more strictly than the control plane, because both directions are mixed in practice: a field must be optional on decode (`#[serde(default)]`, or an `Option` without a custom deserializer) when it is added and stay so, a writer may only leave out (`skip_serializing_if`) a field that older readers can do without, and a new reply variant is a break. Types nested in them (`DynamicNodePeering`, `OutputRouting`, the descriptor types) are checked by their own module's rules instead; for the postcard modules such as `daemon_to_node`, that makes any added, removed or skipped field a break. Until a release carries the V2 types, they are checked against the types they replace.
- **A new node→daemon request must expect a reply.** The node↔daemon `DaemonRequest` protocol is postcard, so a daemon cannot decode a variant it predates, and it then cannot tell whether the node is blocked waiting for an answer. The three requests that get no binary reply — `SendMessage`, `OutputSent` and `NodeConfig` (answered in JSON) — are fixed by the frozen wire format and must always decode. Their payloads are kept decodable by two other rules: `Parameter` and `DataMessage` are exhaustive public enums, so a new variant is a major break for `cargo-semver-checks`; and any change to the metadata wire format must bump `Metadata::CURRENT_VERSION`, so `NodeRegisterRequest::check_version` rejects the mismatched node at register time. As defence in depth, a daemon that still fails to decode a frame reads its leading variant tag (`DaemonRequest::frame_expects_reply`) and drops an undecodable `SendMessage`/`OutputSent` frame with a warning, without replying. Every variant added after them must be answered with a binary `DaemonReply` (`expects_tcp_binary_reply()` returns `true`). An undecodable request is then always one that waits for a reply, so a daemon can answer it with `DaemonReply::Result(Err(..))` and keep the connection open, and the newer node gets an ordinary error back from its request instead of a hang or a closed connection. A new fire-and-forget request would break this: the daemon would have to guess, and an unsolicited error frame would shift every later request/reply pair on that connection by one. The rule is pinned by `node_to_daemon::reply_policy_tests`, which fails to compile until a new variant is classified.

`dora-node-api-cxx`'s optional `ros2-bridge` feature is not covered — it is
off by default and pulls in the exempt `dora-ros2-bridge`.

### Shipped, but outside the guarantee

These are usable and supported, but may change or be removed in a **minor**
release. Each is opt-in: you do not encounter one without writing it into a
dataflow or a `Cargo.toml`.

| Surface | Signal |
|---|---|
| `hub:` descriptor field, `dora hub`, `dora-hub-client` | `dora build` / `dora validate` print a warning on every use |
| `operators:` / `operator:`, `dora-operator-api`(+`-types`, `-macros`, `-c`, `-cxx`, `-python`), `dora-runtime-shared-lib`, `dora-runtime-python` | Documented experimental; `StopAll` is not implemented |
| `ros2:` descriptor field, `dora-ros2-bridge`(+`-msg-gen`, `-arrow`) | Crate docs state it may change at any point |
| `dora-mavlink2-bridge`, `dora-mavlink2-bridge-node` | Domain-specific protocol bridge |
| tensor-pool (`dora-tensor-pool`) | Behind a generic extension seam, opt-in (#3152) |
| `dora_arrow_convert::internal` | `pub` only because Rust has no cross-crate `pub(crate)`; never re-exported from `dora-node-api` |
| The Arrow major version | See the Arrow version policy above |
| The pyo3 version | `pyo3-ffi` declares `links = "python"`, so a build graph can hold exactly one; dora's is an implementation detail behind the wheels. See the Python version policy below |
| `dora-cli`'s `python` feature | Internal wheel plumbing — it marks a build hosted by the `dora-rs-cli` wheel, not a supported knob |

Two of those crates are not on crates.io at all: `dora-operator-api-python`
and `dora-runtime-python` are `publish = false`, and reach users compiled into
the `dora-rs` wheel. Both link `pyo3`, and `pyo3-ffi` declares
`links = "python"`, so cargo refuses two pyo3 versions in a single build graph.
Published, they would force anyone building their own PyO3 extension onto
dora's exact pyo3 minor and freeze that minor for the life of 1.x — for a
delivery channel nobody uses, since writing a Python operator needs no Rust
dependency. Unpublished, dora's pyo3 version stays an implementation detail
that can move in a minor.

One goes the other way: `dora-tensor-pool` is exempt and *is* on crates.io, for the reason the internal crates below are. `dora-daemon` names it in an optional dependency, cargo resolves every dependency of a published crate against the registry, and so leaving it `publish = false` would have blocked `dora-daemon`'s own release ([#3304](https://github.com/dora-rs/dora/issues/3304)). Reaching crates.io is not a promotion: the crate's description and its README both carry the exemption, and they are what its crates.io page shows.

### Internal

Crates that exist only to build the above. They are published to crates.io
because cargo requires every dependency of a published crate to be published
— not because they are an API. Depending on one directly is unsupported.

`dora-core`, `dora-daemon`, `dora-coordinator`, `dora-coordinator-store`,
`dora-recording`, `dora-download`, `dora-tracing`, `dora-metrics`,
`dora-runtime-api`.

`dora-log-utils` is not in this list: it is `publish = false` and no published
crate depends on it, so it never reaches crates.io at all.

### How this is enforced

Documentation alone would not survive contact with cargo, so five mechanisms
back it:

1. **Exact version pins.** Workspace crates depend on each other with `=`
   requirements. Without them, a breaking change in an internal crate would
   break *already published* versions of the public ones: `dora-node-api`
   1.0.0 asking for `^1.0.0` would resolve to a later, incompatible
   `dora-core`. Exact pins keep every published version building forever.
2. **Feature gates.** Where a surface can be gated it is, with
   `default = []`, so using it is an affirmative act recorded in the
   consumer's `Cargo.toml` rather than a warning they can tune out.
   `arrow-v58` / `arrow-v59` are the pattern.
3. **A publish-graph gate.** `make qa-publish-graph`, also run in PR CI, fails if a published crate depends on a `publish = false` one, or if the ordered publish list in `.github/workflows/release.yml` would publish a crate before something it depends on. Which tier a crate sits in is only a document until something checks the manifests against it: #3304 was a published crate depending on an unpublished one, and nothing would have said so until a release had already uploaded half the workspace.
4. **A pinned wheel surface.** The Python API ships as the `dora-rs` wheel,
   not as a crate, so none of the mechanisms above reach it — a rename would
   arrive on PyPI with nothing having failed first.
   `apis/python/node/tests/test_public_surface.py` pins the names importable
   from `dora` and the public members of the classes behind them. CI runs it
   (`make qa-test-python-node`) in the one job that installs the module. A
   name that disappears fails; a new one fails until it is filed as either
   covered or exempt, so the choice is made deliberately rather than by
   whatever the module happened to export.

5. **A compatibility gate on every PR.** `make qa-breaking`, run as the
   `Breaking changes` job in `ci.yml`, checks each surface above against the
   last released tag. (1)-(3) are cargo mechanisms and (4) covers one wheel,
   which between them left most of this list unguarded: the `dora` command,
   the dataflow YAML schema, the C header, the cxx bridge and the postcard
   wire format are all invisible to rustdoc, and a change to any of them could
   reach users with every check green.

   | Surface | Checked by |
   |---|---|
   | `dora-node-api`, `dora-message`, `dora-arrow-convert` | `cargo-semver-checks` against the tag |
   | `dora-node-api-c` | declaration diff of `apis/c/node/node_api.h`, enum ordinals included |
   | `dora-node-api-cxx` | item diff of the `#[cxx::bridge]` block |
   | `dora-node-api-python` | mechanism (4) above |
   | `dora-cli` — the `dora` command | `binaries/cli/cli-surface.txt`, a clap-generated snapshot |
   | `dora-cli` — the YAML schema | JSON-Schema-aware diff: removed property, newly required property, removed enum value, `additionalProperties` closing |
   | the wire protocol | field and variant *order* of every serde type in `dora-message` — what postcard actually encodes |
   | the Python floor | `requires-python` and the abi3 tag in both wheels |

   Everything but the first row is read out of source text or a checked-in
   snapshot, so that half needs no compilation and runs in seconds.

   Two behaviours are worth knowing before they surprise someone. It fails a
   **major version bump**, because a 2.0 withdraws the promises every check
   is measuring against — green and red would both be misleading, so the bump
   has to be stated (`ALLOW_MAJOR_BUMP=1`). Separately, `cargo-semver-checks`
   runs with `--release-type minor`: left to infer the release type from an
   rc-to-release version move it concluded breakage was already permitted,
   skipped all 254 lints, and reported "no semver update required" having
   checked nothing.

   A finding that cannot affect anything working today, such as a schema alternative that dora never accepted on load, can be listed in `ACCEPTED_FINDINGS` in `scripts/qa/breaking_changes.py`: the exact finding text, keyed by the baseline tag, with a reason, and reviewed by a maintainer. Those are reported but do not fail the gate. The `cargo-semver-checks` step has its own list, `ACCEPTED_SEMVER` in `scripts/qa/semver_accept.py`, for a Rust-API break to an item that sits in a covered crate but outside the guarantee, such as marking a control-plane type `#[non_exhaustive]`: the lint, the item and its file, keyed by the baseline tag, with a reason. `docs/qa-runbook.md` (sections 3.12 and 3.13) has the details.

A consequence of (1): a patch fix in an internal crate requires re-releasing
its dependents. With `shared-version = true` in `release.toml` that already
happens on every release, so the extra cost is close to zero.

### Python version policy

Both wheels are built `abi3-py311`, so **dora 1.x supports CPython 3.11 and
later**. That floor is part of the 1.0 guarantee: raising it inside 1.x would
uninstall dora for users on a Python it used to support, and no crates.io
semver check would ever see it.

abi3 makes the two directions asymmetric, in dora's favour:

- **Newer CPython** — one `cp311-abi3` wheel loads on 3.12, 3.13 and later with
  no rebuild, so a new interpreter release does not require a new dora release.
  This is also the direction a pyo3 bump would otherwise threaten, which is why
  the pyo3 version can stay exempt.
- **Older CPython** — `requires-python = ">=3.11"` in both `pyproject.toml`s
  makes pip refuse to install. This is the direction that breaks users, and it
  moves only if dora deliberately moves it.

Two limits stated rather than left implied:

- **Free-threaded builds are not supported.** abi3 does not cover
  `Py_GIL_DISABLED`; those interpreters need their own wheels and the release
  matrix builds none, so there is no dora wheel for `python3.13t` or `3.14t`.
- **CPython 3.11 reaches end of life in October 2027**, inside 1.x's expected
  life. pyo3 drops old interpreters over time, so dora will eventually have to
  either raise the floor — breaking users — or hold pyo3 back. Better decided
  deliberately than under a deadline.

## Quick Start Example: Node

A minimal node that receives `tick` inputs and sends a random number as output.

```rust
use dora_node_api::{DoraNode, Event, IntoArrow, dora_core::config::DataId};

fn main() -> eyre::Result<()> {
    let (mut node, mut events) = DoraNode::init_from_env()?;

    let output = DataId::from("random".to_owned());

    while let Some(event) = events.recv() {
        match event {
            Event::Input { id, metadata, data } => {
                if id.as_str() == "tick" {
                    let value: u64 = fastrand::u64(..);
                    node.send_output(
                        output.clone(),
                        metadata.parameters,
                        value.into_arrow(),
                    )?;
                }
            }
            Event::Stop(_) => {}
            _ => {}
        }
    }

    Ok(())
}
```

Corresponding dataflow YAML:

```yaml
nodes:
  - id: my-node
    path: ./target/debug/my-node
    inputs:
      tick: dora/timer/millis/100
    outputs:
      - random

  - id: sink
    path: ./target/debug/sink
    inputs:
      data: my-node/random
```

---

## Quick Start Example: Operator

A minimal operator that counts ticks and forwards formatted messages.

```rust
#![warn(unsafe_op_in_unsafe_fn)]

use dora_operator_api::{
    DoraOperator, DoraOutputSender, DoraStatus, Event, IntoArrow, register_operator,
};

register_operator!(MyOperator);

#[derive(Debug, Default)]
struct MyOperator {
    ticks: usize,
}

impl DoraOperator for MyOperator {
    fn on_event(
        &mut self,
        event: &Event,
        output_sender: &mut DoraOutputSender,
    ) -> Result<DoraStatus, String> {
        match event {
            Event::Input { id, data } => match *id {
                "tick" => {
                    self.ticks += 1;
                    let msg = format!("tick count: {}", self.ticks);
                    output_sender.send("status".into(), msg.into_arrow())?;
                }
                other => eprintln!("ignoring unexpected input {other}"),
            },
            Event::InputClosed { id } => {
                if *id == "tick" {
                    return Ok(DoraStatus::Stop);
                }
            }
            Event::Stop => {}
            other => {
                eprintln!("received unknown event {other:?}");
            }
        }

        Ok(DoraStatus::Continue)
    }
}
```

Corresponding dataflow YAML:

```yaml
nodes:
  - id: runtime-node
    operator:
      shared-library: ./target/debug/my_operator
      inputs:
        tick: dora/timer/millis/500
      outputs:
        - status
```
