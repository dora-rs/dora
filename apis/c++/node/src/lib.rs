#![deny(clippy::undocumented_unsafe_blocks)]

use std::{
    any::Any,
    collections::{BTreeMap, VecDeque},
    sync::{Arc, Mutex, MutexGuard},
    time::{Duration, Instant},
    vec,
};

use crate::ffi::MetadataValueType;

use chrono::DateTime;
#[cfg(any(feature = "ros2-bridge", test))]
use dora_node_api::merged::MergeExternal;
use dora_node_api::{
    self, Event, EventStream, Metadata as DoraMetadata,
    MetadataParameters as DoraMetadataParameters, Parameter as DoraParameter, PatternError,
    TryRecvError, dora_core::config::NodeId, merged::MergedEvent,
};
use eyre::{Result as EyreResult, WrapErr as _, bail, eyre};
use futures_lite::future::{block_on, or};
use futures_timer::Delay;
use serde::Serialize;
use serde_json::Value as JsonValue;

#[cfg(feature = "ros2-bridge")]
pub use prelude::*;
#[cfg(feature = "ros2-bridge")]
pub mod prelude {
    pub use dora_ros2_bridge::prelude::*;
}
use futures_lite::{Stream, StreamExt, stream};

#[cxx::bridge]
#[allow(clippy::needless_lifetimes)]
mod ffi {
    struct DoraNode {
        events: Box<Events>,
        send_output: Box<OutputSender>,
    }

    pub enum DoraEventType {
        Stop,
        Input,
        InputClosed,
        Error,
        Unknown,
        AllInputsClosed,
        /// Non-blocking poll (`try_next_event`) found no event ready,
        /// and the same value is returned by `drained_events_next` once
        /// a drained queue is exhausted. Distinct from `Timeout` —
        /// `Empty` is returned even when no timeout was set.
        Empty,
        /// `next_event_timeout` returned without an event because the
        /// caller-supplied deadline elapsed first.
        Timeout,
        /// An upstream node has failed. Use `event_as_node_failed` to
        /// extract the failed node id, the error message, and the list
        /// of downstream inputs that will stop receiving data.
        NodeFailed,
        /// Hot-reload notification for an operator. Operator id is
        /// available via the daemon's reload protocol; this variant
        /// exists so C++ nodes can react to reloads (e.g. flushing
        /// caches) rather than treating them as `Unknown`.
        Reload,
        /// An upstream node restarted after a failure. Use
        /// `event_as_node_restarted` for its id.
        ///
        /// Same reason as `Reload`: without a variant of its own this
        /// arrived as `Unknown`, so a C++ node could not reset state or
        /// re-send work it had in flight, and could not even tell that
        /// anything had happened.
        NodeRestarted,
    }

    struct DoraInput {
        id: String,
        data: Vec<u8>,
    }

    /// `DoraInput` plus the input's metadata.
    ///
    /// The metadata carries the Service/Action correlation keys
    /// (`request_id`, `goal_id`, `goal_status`), so the server side of a
    /// request/reply exchange needs it to echo the correlation back.
    /// `event_as_arrow_input_with_info` also exposes metadata, but only
    /// by exporting the payload through the Arrow C Data Interface —
    /// which would force an Arrow C++ dependency on byte-payload nodes.
    struct DoraInputWithMetadata {
        id: String,
        data: Vec<u8>,
        metadata: Box<Metadata>,
    }

    struct DoraResult {
        error: String,
    }

    /// Terminal outcome of a pattern-aware wait
    /// (`recv_service_response` / `recv_action_result`).
    ///
    /// Mirrors `dora_node_api::PatternError`, plus `Matched` for the
    /// success case and `InvalidArgument` for arguments rejected before
    /// the wait even starts.
    ///
    /// The success variant is called `Matched` rather than the more
    /// obvious `None` or `Success` because X11's `X.h` defines *both*
    /// of those as macros (`#define None 0L`, `#define Success 0`). Any
    /// node pulling in X11 — directly or via OpenCV / Qt / GTK — would
    /// otherwise fail to compile against this header.
    enum DoraPatternStatus {
        /// No error: the `event` field holds the correlated reply.
        Matched,
        /// The deadline elapsed before a correlated reply arrived.
        Timeout,
        /// The expected server node restarted, so the in-flight
        /// correlation was orphaned. Retry against the new instance.
        ServerRestarted,
        /// The event stream ended (dataflow stopping) before the reply
        /// arrived. The terminal `Stop` event is still delivered to the
        /// caller's next `next_event`.
        StreamEnded,
        /// An upstream error event surfaced during the wait.
        StreamError,
        /// A caller-supplied argument was rejected (e.g. a malformed
        /// server node id). Nothing was awaited.
        InvalidArgument,
    }

    /// Result of `recv_service_response` / `recv_action_result`.
    ///
    /// On success `status == Matched`, `error` is empty and `event` is
    /// the correlated `Input` event. On failure `event` still carries a
    /// matching `DoraEventType` (`Timeout` / `AllInputsClosed` /
    /// `Empty`) so callers can branch on either field.
    struct DoraPatternResult {
        status: DoraPatternStatus,
        error: String,
        event: Box<DoraEvent>,
    }

    /// Result of `send_service_request` / `send_arrow_service_request`.
    ///
    /// On success `error` is empty and `request_id` holds the generated
    /// UUID v7 to pass to `recv_service_response`. On failure
    /// `request_id` is empty.
    struct DoraRequestId {
        request_id: String,
        error: String,
    }

    /// Result of `extension_load`.
    ///
    /// `found` is false when the key is not in the table (never stored,
    /// or already dropped), and `value` is then empty. A failed request
    /// sets `error` and also leaves `found` false, so check `error`
    /// first: a failure is not the same as an absent key.
    struct DoraExtensionValue {
        found: bool,
        value: Vec<u8>,
        error: String,
    }

    /// Payload of a `DoraEventType::NodeFailed` event.
    struct DoraNodeFailed {
        /// Inputs on this node that will stop receiving data because
        /// the upstream node failed.
        affected_input_ids: Vec<String>,
        /// Human-readable error message from the failed node.
        error: String,
        /// Id of the node that failed.
        source_node_id: String,
    }

    struct ArrowInputInfo {
        id: String,
        metadata: Box<Metadata>,
        error: String,
    }

    enum MetadataValueType {
        Bool,
        Integer,
        Float,
        String,
        ListInt,
        ListFloat,
        ListString,
        Timestamp,
    }

    pub struct CombinedEvents {
        events: Box<MergedEvents>,
    }

    pub struct CombinedEvent {
        event: Box<MergedDoraEvent>,
    }

    extern "Rust" {
        type Events;
        type OutputSender;
        type SafeOutputSender;
        type DoraEvent;
        type DrainedEvents;
        type MergedEvents;
        type MergedDoraEvent;
        type Metadata;

        fn init_dora_node() -> Result<DoraNode>;

        fn dora_events_into_combined(events: Box<Events>) -> CombinedEvents;
        fn empty_combined_events() -> CombinedEvents;
        fn next(self: &mut Events) -> Box<DoraEvent>;
        fn next_event(events: &mut Box<Events>) -> Box<DoraEvent>;
        /// Block up to `timeout_ms` milliseconds for the next event.
        /// Returns an event with `event_type == Timeout` if the deadline
        /// elapses before one arrives, or `AllInputsClosed` if the
        /// stream closed first.
        fn next_event_timeout(events: &mut Box<Events>, timeout_ms: u64) -> Box<DoraEvent>;
        /// Non-blocking poll. Returns an event with `event_type ==
        /// Empty` if no event is immediately available, or
        /// `AllInputsClosed` if the stream is closed.
        fn try_next_event(events: &mut Box<Events>) -> Box<DoraEvent>;
        /// True when the event queue is currently empty (no events
        /// buffered). Note this can race against the daemon producing a
        /// new event; treat it as a hint, not a guarantee.
        fn events_is_empty(events: &Box<Events>) -> bool;
        /// Take a snapshot of all currently-buffered events. Subsequent
        /// `next_event` / `try_next_event` calls see only events that
        /// arrive after this point.
        fn drain_events(events: &mut Box<Events>) -> Box<DrainedEvents>;
        fn drained_events_len(drained: &Box<DrainedEvents>) -> usize;
        /// Pop the next event from a drained snapshot. Returns
        /// `event_type == Empty` once the snapshot is exhausted.
        fn drained_events_next(drained: &mut Box<DrainedEvents>) -> Box<DoraEvent>;
        fn event_type(event: &Box<DoraEvent>) -> DoraEventType;
        fn event_as_input(event: Box<DoraEvent>) -> Result<DoraInput>;
        /// Like `event_as_input`, but also hands back the input's
        /// metadata. Required by the server side of the Service and
        /// Action patterns, which must read the incoming `request_id` /
        /// `goal_id` in order to correlate its reply.
        fn event_as_input_with_metadata(event: Box<DoraEvent>) -> Result<DoraInputWithMetadata>;
        /// Extract the failure payload from a `NodeFailed` event.
        fn event_as_node_failed(event: Box<DoraEvent>) -> Result<DoraNodeFailed>;
        /// Id of the node that restarted, for a `NodeRestarted` event.
        ///
        /// Errors for any other event, so a caller that branched on
        /// `event_type` wrongly is told rather than handed something
        /// plausible.
        fn event_as_node_restarted(event: Box<DoraEvent>) -> Result<String>;
        /// Selectively close one or more of this node's outputs without
        /// shutting the whole node down. Subsequent downstream
        /// subscribers see the corresponding `InputClosed` event.
        fn close_outputs(
            output_sender: &mut Box<OutputSender>,
            output_ids: Vec<String>,
        ) -> DoraResult;
        /// Return this node's `NodeRunConfig` (inputs / outputs /
        /// metadata block from the dataflow descriptor) serialized as
        /// JSON. Useful for runtime introspection: the C++ node can
        /// reason about its own declared interface without re-parsing
        /// the dataflow yaml.
        fn node_config_json(output_sender: &Box<OutputSender>) -> Result<String>;
        /// Return the full `Descriptor` (the parsed dataflow yaml)
        /// serialized as JSON. Useful for introspecting peer nodes,
        /// listing all topics, etc. May fail if the daemon hasn't
        /// delivered the descriptor yet.
        ///
        /// **Caution:** the returned JSON includes any `env` blocks
        /// declared on nodes in the dataflow yaml. Inline literals
        /// (`API_KEY: "..."`) and host-environment substitutions
        /// (`API_KEY: "${HOST_VAR}"`, expanded at descriptor parse
        /// time per `libraries/message/src/descriptor.rs`'s
        /// `with_expand_envs`) both appear in the output as the real,
        /// already-expanded string — not the `$`-as-`$$` form dora uses
        /// on its own internal wire hops. Don't pipe this into shared
        /// logs or telemetry without sanitizing if your dataflow can
        /// carry secrets in env vars.
        fn dataflow_descriptor_json(output_sender: &Box<OutputSender>) -> Result<String>;
        fn send_output(
            output_sender: &mut Box<OutputSender>,
            id: String,
            data: &[u8],
        ) -> DoraResult;
        fn log_message(
            output_sender: &Box<OutputSender>,
            level: String,
            message: String,
        ) -> DoraResult;
        fn send_output_with_metadata(
            output_sender: &mut Box<OutputSender>,
            id: String,
            data: &[u8],
            metadata: Box<Metadata>,
        ) -> DoraResult;

        // -------------------------------------------------------------
        // Service (request/reply) and Action (goal/feedback/result)
        // -------------------------------------------------------------

        /// Generate a unique, time-ordered request id (UUID v7).
        /// Mirrors `dora_node_api::DoraNode::new_request_id`.
        fn new_request_id() -> String;
        /// Alias of `new_request_id` that reads better in action
        /// (goal/feedback/result) contexts.
        fn new_goal_id() -> String;

        /// The terminal `goal_status` value for a goal that completed
        /// successfully. Use with `Metadata::set_goal_status` instead of
        /// hardcoding the string.
        fn goal_status_succeeded() -> String;
        /// The terminal `goal_status` value for a goal the server gave
        /// up on.
        fn goal_status_aborted() -> String;
        /// The terminal `goal_status` value for a goal canceled by the
        /// client.
        fn goal_status_canceled() -> String;

        /// Send a service request, injecting a freshly generated
        /// `request_id` into `metadata`, and return that id. Any
        /// `request_id` already present in `metadata` is replaced.
        ///
        /// Unlike `send_output`, this fails if the output is not declared
        /// or already closed: no response could ever arrive.
        fn send_service_request(
            output_sender: &mut Box<OutputSender>,
            output_id: String,
            data: &[u8],
            metadata: Box<Metadata>,
        ) -> DoraRequestId;

        /// Arrow-payload variant of `send_service_request`. Consumes the
        /// Arrow C Data Interface structs behind `array_ptr` /
        /// `schema_ptr` exactly like `send_arrow_output` does, including
        /// rejecting an already-released struct with an error.
        ///
        /// Both pointers must meet the same requirements as for
        /// `send_arrow_output`.
        unsafe fn send_arrow_service_request(
            output_sender: &mut Box<OutputSender>,
            output_id: String,
            array_ptr: *mut u8,
            schema_ptr: *mut u8,
            metadata: Box<Metadata>,
        ) -> DoraRequestId;

        /// Send a service response. A semantic alias of
        /// `send_output_with_metadata`: the server is expected to pass
        /// the incoming request's metadata (which carries `request_id`)
        /// straight through so the client can correlate the reply.
        fn send_service_response(
            output_sender: &mut Box<OutputSender>,
            output_id: String,
            data: &[u8],
            metadata: Box<Metadata>,
        ) -> DoraResult;

        /// Block until the response carrying `request_id` arrives from
        /// `server_node_id`, or up to `timeout_ms`.
        ///
        /// Non-matching events that arrive during the wait are buffered
        /// and replayed by later `next_event` calls, so the caller's
        /// main event loop loses nothing. If `server_node_id` restarts
        /// while waiting, the wait ends early with `ServerRestarted`
        /// rather than hanging until the deadline.
        fn recv_service_response(
            events: &mut Box<Events>,
            request_id: &str,
            server_node_id: &str,
            timeout_ms: u64,
        ) -> DoraPatternResult;

        /// Block until a *terminal* result (`goal_status` one of
        /// `succeeded` / `aborted` / `canceled`) for `goal_id` arrives
        /// from `server_node_id`, or up to `timeout_ms`.
        ///
        /// Intermediate feedback messages (same `goal_id`, no terminal
        /// `goal_status`) are buffered for the caller's own event loop
        /// rather than returned here.
        fn recv_action_result(
            events: &mut Box<Events>,
            goal_id: &str,
            server_node_id: &str,
            timeout_ms: u64,
        ) -> DoraPatternResult;

        // -------------------------------------------------------------
        // Extension seam (docs/extensions.md)
        //
        // The namespace parameter is `ns` because `namespace` is a C++
        // keyword and would break the generated header.
        // -------------------------------------------------------------

        /// Store an opaque value in the daemon's dataflow-scoped
        /// extension table. dora never interprets `ns`, `key` or `value`;
        /// it reclaims the entry when this node exits or the dataflow
        /// finishes. Only the storing node may overwrite a key.
        /// Mirrors `dora_node_api::DoraNode::extension_store`.
        fn extension_store(
            output_sender: &Box<OutputSender>,
            ns: &str,
            key: &str,
            value: &[u8],
        ) -> DoraResult;
        /// Read an opaque value back. With `remove` set, the entry is
        /// dropped in the same round trip.
        fn extension_load(
            output_sender: &Box<OutputSender>,
            ns: &str,
            key: &str,
            remove: bool,
        ) -> DoraExtensionValue;
        /// Drop an opaque value, notifying every node that stored or
        /// loaded it. Dropping an absent key succeeds, so a retry after a
        /// lost reply is safe.
        fn extension_drop(output_sender: &Box<OutputSender>, ns: &str, key: &str) -> DoraResult;
        /// Take the keys in namespace `ns` dropped since the last call, so
        /// the caller can release whatever it derived from them. Drop
        /// notifications are not delivered as events: poll this wherever
        /// the extension next runs.
        fn drain_dropped_extension_keys(ns: &str) -> Vec<String>;

        fn next(self: &mut CombinedEvents) -> CombinedEvent;

        fn is_dora(self: &CombinedEvent) -> bool;
        fn downcast_dora(event: CombinedEvent) -> Result<Box<DoraEvent>>;

        /// Clone the node handle into a `SafeOutputSender` that worker
        /// threads may hold. The original `OutputSender` stays valid and
        /// keeps the full API — this borrows it, it does not consume it.
        ///
        /// `SafeOutputSender` is `Send + Sync`, so one handle can be moved
        /// into a thread or shared across several by reference. Every send
        /// through either handle takes the same lock, so the main thread and
        /// the workers never touch the node concurrently.
        fn clone_output_sender(output_sender: &Box<OutputSender>) -> Box<SafeOutputSender>;

        /// Send raw bytes on a named output from any thread.
        ///
        /// Blocks until the node lock is free. If a previous send panicked
        /// while holding the lock, the node is poisoned and every later call
        /// fails with an error rather than reusing a possibly torn daemon
        /// connection.
        fn safe_send_output(
            sender: &SafeOutputSender,
            id: String,
            data: &[u8],
            metadata: Box<Metadata>,
        ) -> DoraResult;

        /// Send an Arrow array on a named output, taking ownership of the
        /// Arrow C Data Interface structs behind `array_ptr` / `schema_ptr`.
        ///
        /// Unless a pointer is null, both structs are consumed on every
        /// path (the caller's copies are zeroed), including when an error
        /// is returned. An already-released struct (`release == NULL`),
        /// for example one resent after a failed call, is rejected with an
        /// error. If either pointer is null, an error is returned and
        /// neither struct is touched.
        ///
        /// Non-null pointers must point to an initialized, valid
        /// `ArrowArray` / `ArrowSchema` pair describing the same array,
        /// readable and writable, aligned to the structs' natural alignment
        /// (8 on 64-bit targets), and not overlapping. The array contents
        /// are not fully validated on import.
        unsafe fn send_arrow_output(
            output_sender: &mut Box<OutputSender>,
            id: String,
            array_ptr: *mut u8,
            schema_ptr: *mut u8,
        ) -> DoraResult;

        /// Overload of `send_arrow_output` that also attaches `metadata`.
        /// Same pointer and ownership contract.
        #[cxx_name = "send_arrow_output"]
        unsafe fn send_arrow_output_with_metadata(
            output_sender: &mut Box<OutputSender>,
            id: String,
            array_ptr: *mut u8,
            schema_ptr: *mut u8,
            metadata: Box<Metadata>,
        ) -> DoraResult;

        /// Export an input event's Arrow data into the Arrow C Data
        /// Interface structs behind `out_array` / `out_schema`. Consumes
        /// the event.
        ///
        /// `out_array` / `out_schema` must point to writable, non-overlapping
        /// storage for one `ArrowArray` / `ArrowSchema`, aligned to the
        /// structs' natural alignment (8 on 64-bit targets). The storage may
        /// be uninitialized: on success it is overwritten without calling
        /// `release` (a live struct there is leaked), and the caller then
        /// owns both structs and must release them. On error (not an input
        /// event, a null pointer, or an export failure) the storage is left
        /// untouched.
        unsafe fn event_as_arrow_input(
            event: Box<DoraEvent>,
            out_array: *mut u8,
            out_schema: *mut u8,
        ) -> DoraResult;

        /// Like `event_as_arrow_input`, but also returns the input id and
        /// metadata. Same pointer and ownership contract.
        unsafe fn event_as_arrow_input_with_info(
            event: Box<DoraEvent>,
            out_array: *mut u8,
            out_schema: *mut u8,
        ) -> ArrowInputInfo;

        fn new_metadata() -> Box<Metadata>;
        /// The message's hybrid logical clock timestamp in NTP64 format, not
        /// nanoseconds: the upper 32 bits are seconds since the UNIX epoch,
        /// the lower 32 bits the fraction of a second in units of 2^-32 s.
        fn timestamp(self: &Metadata) -> u64;
        fn get_bool(self: &Metadata, key: &str) -> Result<bool>;
        fn get_float(self: &Metadata, key: &str) -> Result<f64>;
        fn get_int(self: &Metadata, key: &str) -> Result<i64>;
        fn get_str(self: &Metadata, key: &str) -> Result<String>;
        fn get_list_int(self: &Metadata, key: &str) -> Result<Vec<i64>>;
        fn get_list_float(self: &Metadata, key: &str) -> Result<Vec<f64>>;
        fn get_list_string(self: &Metadata, key: &str) -> Result<Vec<String>>;
        fn get_timestamp(self: &Metadata, key: &str) -> Result<i64>;
        fn get_json(self: &Metadata, key: &str) -> Result<String>;
        fn to_json(self: &Metadata) -> String;
        fn list_keys(self: &Metadata) -> Vec<String>;
        fn set_bool(self: &mut Metadata, key: &str, value: bool) -> Result<()>;
        fn set_int(self: &mut Metadata, key: &str, value: i64) -> Result<()>;
        fn set_float(self: &mut Metadata, key: &str, value: f64) -> Result<()>;
        fn set_string(self: &mut Metadata, key: &str, value: String) -> Result<()>;
        fn set_list_int(self: &mut Metadata, key: &str, value: Vec<i64>) -> Result<()>;
        fn set_list_float(self: &mut Metadata, key: &str, value: Vec<f64>) -> Result<()>;
        fn set_list_string(self: &mut Metadata, key: &str, value: Vec<String>) -> Result<()>;
        fn set_timestamp(self: &mut Metadata, key: &str, value: i64) -> Result<()>;
        #[cxx_name = "type"]
        fn value_type(self: &Metadata, key: &str) -> Result<MetadataValueType>;

        /// Typed accessors for the reserved correlation keys used by the
        /// Service and Action patterns. Equivalent to `set_string` /
        /// `get_str` with the well-known key name, but they keep the key
        /// spelling out of user code — a typo there silently breaks
        /// correlation instead of failing loudly.
        fn set_request_id(self: &mut Metadata, value: String) -> Result<()>;
        fn request_id(self: &Metadata) -> Result<String>;
        fn set_goal_id(self: &mut Metadata, value: String) -> Result<()>;
        fn goal_id(self: &Metadata) -> Result<String>;
        fn set_goal_status(self: &mut Metadata, value: String) -> Result<()>;
        fn goal_status(self: &Metadata) -> Result<String>;
    }
}

#[cfg(feature = "ros2-bridge")]
pub mod ros2 {
    // pub use dora_ros2_bridge::*;
    include!(env!("ROS2_BINDINGS_PATH"));
}

fn init_dora_node() -> eyre::Result<ffi::DoraNode> {
    let (node, events) = dora_node_api::DoraNode::init_from_env()?;
    let events = Events(events);
    let send_output = OutputSender(Arc::new(Mutex::new(node)));

    Ok(ffi::DoraNode {
        events: Box::new(events),
        send_output: Box::new(send_output),
    })
}

pub struct Events(EventStream);

impl Events {
    fn next(&mut self) -> Box<DoraEvent> {
        Box::new(DoraEvent(match self.0.recv() {
            Some(e) => EventOrReason::Event(e),
            None => EventOrReason::Closed,
        }))
    }
}

fn next_event(events: &mut Box<Events>) -> Box<DoraEvent> {
    events.next()
}

/// Block up to `timeout_ms` for the next event.
///
/// Races the async receive against a timer so an incoming event wakes the
/// thread immediately (no polling latency) and an idle wait consumes no CPU.
/// The three outcomes are kept structurally distinct — event / stream closed
/// / timed out — which is why this does not go through
/// `EventStream::recv_timeout`: that folds a timeout into a wrapped
/// `Event::Error` distinguishable only by matching its message text, which is
/// fragile (#1409 review feedback).
fn next_event_timeout(events: &mut Box<Events>, timeout_ms: u64) -> Box<DoraEvent> {
    // `timeout_ms` crosses the cxx::bridge as an unbounded `u64`; clamp it to a
    // duration whose `Instant::now() + dur` is representable so the timer's
    // internal deadline arithmetic can never panic on a bogus `UINT64_MAX`.
    // Shared with the pattern helpers via `clamp_pattern_timeout` so both paths
    // treat an over-range timeout the same way ("wait a very long time").
    let duration = clamp_pattern_timeout(timeout_ms);

    // Fast path for a non-blocking probe (`timeout_ms == 0`): a single
    // `try_recv`, avoiding arming a waker and a zero-length timer.
    if duration.is_zero() {
        return Box::new(DoraEvent(match events.0.try_recv() {
            Ok(event) => EventOrReason::Event(event),
            Err(TryRecvError::Closed) => EventOrReason::Closed,
            Err(TryRecvError::Empty) => EventOrReason::TimedOut,
        }));
    }

    // The receive and the timer resolve to the same type so `or` can race them;
    // whichever finishes first wins and the other future is dropped. Dropping
    // the in-flight `recv_async` is sound — the Rust `EventStream::recv_*_timeout`
    // helpers rely on the same cancel-on-timeout behavior.
    enum Outcome {
        Received(Option<Event>),
        TimedOut,
    }
    let outcome = block_on(or(
        async { Outcome::Received(events.0.recv_async().await) },
        async {
            Delay::new(duration).await;
            Outcome::TimedOut
        },
    ));
    Box::new(DoraEvent(match outcome {
        Outcome::Received(Some(event)) => EventOrReason::Event(event),
        Outcome::Received(None) => EventOrReason::Closed,
        Outcome::TimedOut => EventOrReason::TimedOut,
    }))
}

/// Non-blocking single poll. Returns `EventOrReason::Empty` (surfaced
/// as `DoraEventType::Empty` on the C++ side) when no event is
/// available; distinct from a real timeout because no timeout was
/// requested.
fn try_next_event(events: &mut Box<Events>) -> Box<DoraEvent> {
    Box::new(DoraEvent(match events.0.try_recv() {
        Ok(event) => EventOrReason::Event(event),
        Err(TryRecvError::Empty) => EventOrReason::Empty,
        Err(TryRecvError::Closed) => EventOrReason::Closed,
    }))
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn events_is_empty(events: &Box<Events>) -> bool {
    events.0.is_empty()
}

/// Snapshot of buffered events at a point in time. Subsequent
/// receives on the `Events` stream see only events that arrive after
/// this snapshot.
pub struct DrainedEvents(VecDeque<Event>);

fn drain_events(events: &mut Box<Events>) -> Box<DrainedEvents> {
    let drained = events.0.drain().unwrap_or_default();
    Box::new(DrainedEvents(drained.into()))
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn drained_events_len(drained: &Box<DrainedEvents>) -> usize {
    drained.0.len()
}

fn drained_events_next(drained: &mut Box<DrainedEvents>) -> Box<DoraEvent> {
    Box::new(DoraEvent(match drained.0.pop_front() {
        Some(e) => EventOrReason::Event(e),
        // Drained snapshots cannot transition from non-empty to closed
        // (the snapshot is frozen at `drain_events` time), so an
        // exhausted drain is `Empty`, not `Closed`.
        None => EventOrReason::Empty,
    }))
}

fn dora_events_into_combined(events: Box<Events>) -> ffi::CombinedEvents {
    let events = events.0.map(MergedEvent::Dora);
    ffi::CombinedEvents {
        events: Box::new(MergedEvents {
            events: Some(Box::new(events)),
            #[cfg(any(feature = "ros2-bridge", test))]
            next_id: 1,
        }),
    }
}

fn empty_combined_events() -> ffi::CombinedEvents {
    ffi::CombinedEvents {
        events: Box::new(MergedEvents {
            events: Some(Box::new(stream::empty())),
            #[cfg(any(feature = "ros2-bridge", test))]
            next_id: 1,
        }),
    }
}

pub struct DoraEvent(EventOrReason);

/// Internal representation that lets `try_next_event` /
/// `next_event_timeout` / `drained_events_next` report "no event"
/// outcomes to C++ without overloading `Option<Event>` (#1409 review).
//
// `Event` is much larger than the unit variants (Closed/Empty/TimedOut),
// but this enum is always wrapped in `Box<DoraEvent>` at the FFI boundary
// so the size delta isn't paid per-stack-slot. Boxing the `Event` variant
// would add a second allocation on every event delivery for no benefit.
#[allow(clippy::large_enum_variant)]
pub(crate) enum EventOrReason {
    Event(Event),
    /// Source stream closed; surfaces as `DoraEventType::AllInputsClosed`.
    Closed,
    /// Non-blocking poll found no event ready, or a drained snapshot
    /// was exhausted. Surfaces as `DoraEventType::Empty`.
    Empty,
    /// `next_event_timeout` deadline elapsed before an event arrived.
    /// Surfaces as `DoraEventType::Timeout`.
    TimedOut,
}

fn event_type(event: &DoraEvent) -> ffi::DoraEventType {
    match &event.0 {
        EventOrReason::Event(event) => match event {
            Event::Stop(_) => ffi::DoraEventType::Stop,
            Event::Input { .. } => ffi::DoraEventType::Input,
            Event::InputClosed { .. } => ffi::DoraEventType::InputClosed,
            Event::Error(_) => ffi::DoraEventType::Error,
            Event::NodeFailed { .. } => ffi::DoraEventType::NodeFailed,
            Event::Reload { .. } => ffi::DoraEventType::Reload,
            Event::NodeRestarted { .. } => ffi::DoraEventType::NodeRestarted,
            _ => ffi::DoraEventType::Unknown,
        },
        EventOrReason::Closed => ffi::DoraEventType::AllInputsClosed,
        EventOrReason::Empty => ffi::DoraEventType::Empty,
        EventOrReason::TimedOut => ffi::DoraEventType::Timeout,
    }
}

// `Box<DoraEvent>` is mandated by the cxx bridge signature (ownership transfer
// across the FFI boundary), so the `boxed_local` lint is a false positive.
#[allow(clippy::boxed_local)]
fn event_as_input(event: Box<DoraEvent>) -> eyre::Result<ffi::DoraInput> {
    let EventOrReason::Event(Event::Input { id, data, .. }) = event.0 else {
        bail!("not an input event");
    };

    Ok(ffi::DoraInput {
        id: id.into(),
        data: input_bytes(&data)?,
    })
}

#[allow(clippy::boxed_local)] // `Box<DoraEvent>` is mandated by the cxx bridge signature.
fn event_as_input_with_metadata(event: Box<DoraEvent>) -> eyre::Result<ffi::DoraInputWithMetadata> {
    let EventOrReason::Event(Event::Input { id, metadata, data }) = event.0 else {
        bail!("not an input event");
    };

    Ok(ffi::DoraInputWithMetadata {
        id: id.into(),
        data: input_bytes(&data)?,
        metadata: Box::new(Metadata::from_dora(metadata)?),
    })
}

/// Decode a byte-payload input. The payload arrives as a self-describing
/// Arrow IPC stream, so the type is read from the array itself rather
/// than assumed.
fn input_bytes(data: &dora_node_api::DoraArray) -> eyre::Result<Vec<u8>> {
    match data.as_array().data_type() {
        dora_node_api::arrow_v59::datatypes::DataType::UInt8 => {
            // The shared conversion refuses an array with null slots: the
            // bytes behind a null are unspecified, and a byte vector cannot
            // say which slots were null.
            Vec::<u8>::try_from(data).wrap_err(
                "cannot read UInt8 input as bytes; use event_as_arrow_input for typed access",
            )
        }
        dora_node_api::arrow_v59::datatypes::DataType::Null => Ok(vec![]),
        other => {
            bail!(
                "unsupported input arrow type {other:?}; \
                 use event_as_arrow_input for typed access"
            );
        }
    }
}

#[allow(clippy::boxed_local)] // `Box<DoraEvent>` is mandated by the cxx bridge signature.
fn event_as_node_failed(event: Box<DoraEvent>) -> eyre::Result<ffi::DoraNodeFailed> {
    let EventOrReason::Event(Event::NodeFailed {
        affected_input_ids,
        error,
        source_node_id,
    }) = event.0
    else {
        bail!("not a NodeFailed event");
    };
    Ok(ffi::DoraNodeFailed {
        affected_input_ids: affected_input_ids
            .into_iter()
            .map(|id| id.to_string())
            .collect(),
        error,
        source_node_id: source_node_id.to_string(),
    })
}

#[allow(clippy::boxed_local)] // `Box<DoraEvent>` is mandated by the cxx bridge signature.
fn event_as_node_restarted(event: Box<DoraEvent>) -> eyre::Result<String> {
    let EventOrReason::Event(Event::NodeRestarted { id }) = event.0 else {
        bail!("not a NodeRestarted event");
    };
    Ok(id.to_string())
}

/// Parse a caller-supplied output id via `FromStr` instead of the panicking
/// `From<String>`.
///
/// `DataId::from(String)` is documented as panicking on invalid characters
/// (see `libraries/message/src/id.rs`, `# Panics`). Calling it on a
/// caller-supplied string would mean a typo in a C++ string literal aborts
/// the whole node by unwinding across the `cxx::bridge`. Returning the error
/// as a `DoraResult.error` instead lets the C++ caller handle it.
fn parse_output_id(id: &str) -> Result<dora_node_api::dora_core::config::DataId, ffi::DoraResult> {
    id.parse().map_err(|e| ffi::DoraResult {
        error: format!("invalid output id '{id}': {e}"),
    })
}

fn close_outputs(
    output_sender: &mut Box<OutputSender>,
    output_ids: Vec<String>,
) -> ffi::DoraResult {
    let mut ids = Vec::with_capacity(output_ids.len());
    for id in output_ids {
        match parse_output_id(&id) {
            Ok(parsed) => ids.push(parsed),
            Err(err) => return err,
        }
    }
    let mut node = match lock_node(&output_sender.0, "close_outputs") {
        Ok(node) => node,
        Err(error) => return ffi::DoraResult { error },
    };
    match node.close_outputs(ids) {
        Ok(()) => ffi::DoraResult {
            error: String::new(),
        },
        Err(err) => ffi::DoraResult {
            error: format!("{err:?}"),
        },
    }
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn node_config_json(output_sender: &Box<OutputSender>) -> eyre::Result<String> {
    let node = lock_node(&output_sender.0, "node_config_json").map_err(|e| eyre!(e))?;
    serde_json::to_string(node.node_config())
        .map_err(|e| eyre!("failed to serialize node config: {e}"))
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn dataflow_descriptor_json(output_sender: &Box<OutputSender>) -> eyre::Result<String> {
    let node = lock_node(&output_sender.0, "dataflow_descriptor_json").map_err(|e| eyre!(e))?;
    let desc = node.dataflow_descriptor()?;
    let display = dora_core::descriptor::descriptor_for_display(desc)
        .map_err(|e| eyre!("failed to serialize dataflow descriptor: {e}"))?;
    serde_json::to_string(&display)
        .map_err(|e| eyre!("failed to serialize dataflow descriptor: {e}"))
}

/// Implementation of the `event_as_arrow_input` bridge function.
///
/// # Safety
///
/// If non-null, `out_array` and `out_schema` must each be valid for writes of
/// one `FFI_ArrowArray` / `FFI_ArrowSchema`, properly aligned for that type,
/// and must not overlap. Any previous contents are overwritten without being
/// released. On success the caller owns the written structs and is
/// responsible for releasing them.
#[allow(clippy::boxed_local)] // `Box<DoraEvent>` is mandated by the cxx bridge signature.
unsafe fn event_as_arrow_input(
    event: Box<DoraEvent>,
    out_array: *mut u8,
    out_schema: *mut u8,
) -> ffi::DoraResult {
    // Cast to Arrow FFI types
    let out_array = out_array as *mut arrow::ffi::FFI_ArrowArray;
    let out_schema = out_schema as *mut arrow::ffi::FFI_ArrowSchema;

    let EventOrReason::Event(Event::Input {
        id: _,
        metadata: _,
        data,
    }) = event.0
    else {
        return ffi::DoraResult {
            error: "Not an input event".to_string(),
        };
    };

    if out_array.is_null() || out_schema.is_null() {
        return ffi::DoraResult {
            error: "Received null output pointer".to_string(),
        };
    }

    let array_data = data.as_array().to_data();

    match arrow::ffi::to_ffi(&array_data) {
        Ok((ffi_array, ffi_schema)) => {
            // SAFETY: both pointers are non-null (checked above) and, per the
            // `# Safety` contract, aligned, valid for writes and
            // non-overlapping. `ptr::write` does not drop the old contents,
            // which the contract allows. Ownership of the exported structs
            // moves to the caller; their buffers are kept alive by the
            // structs' own private data, independent of `event`.
            unsafe {
                std::ptr::write(out_array, ffi_array);
                std::ptr::write(out_schema, ffi_schema);
            }
            ffi::DoraResult {
                error: String::new(),
            }
        }
        Err(e) => ffi::DoraResult {
            error: format!("Error exporting Arrow array to C++: {e:?}"),
        },
    }
}

pub struct Metadata {
    timestamp: u64,
    parameters: BTreeMap<String, DoraParameter>,
}

impl Metadata {
    fn from_dora(metadata: DoraMetadata) -> EyreResult<Self> {
        Ok(Self {
            timestamp: metadata.timestamp().get_time().as_u64(),
            parameters: metadata.parameters,
        })
    }

    fn empty() -> Self {
        Self {
            timestamp: 0,
            parameters: BTreeMap::new(),
        }
    }

    fn parameter_type_name(parameter: &DoraParameter) -> &'static str {
        match parameter {
            DoraParameter::Bool(_) => "bool",
            DoraParameter::Integer(_) => "integer",
            DoraParameter::String(_) => "string",
            DoraParameter::Float(_) => "float",
            DoraParameter::ListInt(_) => "list<int>",
            DoraParameter::ListFloat(_) => "list<float>",
            DoraParameter::ListString(_) => "list<string>",
            DoraParameter::Timestamp(_) => "timestamp",
        }
    }

    fn expect_parameter<'a>(&'a self, key: &str) -> EyreResult<&'a DoraParameter> {
        self.parameters
            .get(key)
            .ok_or_else(|| eyre!("metadata missing key '{key}'"))
    }

    fn parameter_to_json(parameter: &DoraParameter, _key: &str) -> EyreResult<JsonValue> {
        match parameter {
            DoraParameter::Bool(value) => Ok(JsonValue::Bool(*value)),
            DoraParameter::Integer(value) => Ok(JsonValue::from(*value)),
            DoraParameter::Float(value) => Ok(JsonValue::from(*value)),
            DoraParameter::String(value) => Ok(JsonValue::String(value.clone())),
            DoraParameter::ListInt(values) => Ok(JsonValue::Array(
                values.iter().map(|value| JsonValue::from(*value)).collect(),
            )),
            DoraParameter::ListFloat(values) => Ok(JsonValue::Array(
                values.iter().map(|value| JsonValue::from(*value)).collect(),
            )),
            DoraParameter::ListString(values) => Ok(JsonValue::Array(
                values
                    .iter()
                    .map(|value| JsonValue::String(value.clone()))
                    .collect(),
            )),
            DoraParameter::Timestamp(dt) => {
                serde_json::to_value(dt).map_err(|e| eyre!("failed to serialize timestamp: {e}"))
            }
        }
    }

    /// NTP64, not nanoseconds — see the bridge declaration.
    pub fn timestamp(&self) -> u64 {
        self.timestamp
    }

    pub fn get_bool(&self, key: &str) -> EyreResult<bool> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::Bool(value) => Ok(*value),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'bool'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_float(&self, key: &str) -> EyreResult<f64> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::Float(value) => Ok(*value),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'float'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_int(&self, key: &str) -> EyreResult<i64> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::Integer(value) => Ok(*value),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'integer'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_str(&self, key: &str) -> EyreResult<String> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::String(value) => Ok(value.clone()),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'string'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_list_int(&self, key: &str) -> EyreResult<Vec<i64>> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::ListInt(values) => Ok(values.clone()),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'list<int>'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_list_float(&self, key: &str) -> EyreResult<Vec<f64>> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::ListFloat(values) => Ok(values.clone()),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'list<float>'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_list_string(&self, key: &str) -> EyreResult<Vec<String>> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::ListString(values) => Ok(values.clone()),
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'list<string>'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_timestamp(&self, key: &str) -> EyreResult<i64> {
        let parameter = self.expect_parameter(key)?;
        match parameter {
            DoraParameter::Timestamp(dt) => {
                // Convert chrono::DateTime<Utc> to nanoseconds since Unix epoch
                dt.timestamp_nanos_opt()
                    .ok_or_else(|| eyre!("Timestamp out of range for conversion to nanoseconds"))
            }
            other => Err(eyre!(
                "metadata key '{key}' has type '{}', expected 'timestamp'",
                Metadata::parameter_type_name(other)
            )),
        }
    }

    pub fn get_json(&self, key: &str) -> EyreResult<String> {
        let parameter = self.expect_parameter(key)?;
        let json_value = Metadata::parameter_to_json(parameter, key)?;
        serde_json::to_string(&json_value)
            .map_err(|err| eyre!("failed to serialize metadata value '{key}' to JSON: {err}"))
    }

    pub fn to_json(&self) -> String {
        #[derive(Serialize)]
        struct MetadataJson<'a> {
            timestamp: u64,
            parameters: &'a BTreeMap<String, DoraParameter>,
        }

        serde_json::to_string(&MetadataJson {
            timestamp: self.timestamp,
            parameters: &self.parameters,
        })
        .expect("failed to serialize metadata to JSON")
    }

    pub fn list_keys(&self) -> Vec<String> {
        self.parameters.keys().cloned().collect()
    }

    pub fn set_bool(&mut self, key: &str, value: bool) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::Bool(value))
    }

    pub fn set_int(&mut self, key: &str, value: i64) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::Integer(value))
    }

    pub fn set_float(&mut self, key: &str, value: f64) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::Float(value))
    }

    pub fn set_string(&mut self, key: &str, value: String) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::String(value))
    }

    pub fn set_list_int(&mut self, key: &str, value: Vec<i64>) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::ListInt(value))
    }

    pub fn set_list_float(&mut self, key: &str, value: Vec<f64>) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::ListFloat(value))
    }

    pub fn set_list_string(&mut self, key: &str, value: Vec<String>) -> EyreResult<()> {
        self.insert_parameter(key, DoraParameter::ListString(value))
    }

    pub fn set_timestamp(&mut self, key: &str, value: i64) -> EyreResult<()> {
        // Convert nanoseconds since Unix epoch to chrono::DateTime<Utc>.
        //
        // Use Euclidean division so pre-epoch (negative) timestamps split
        // correctly. Plain `/` and `%` truncate toward zero, yielding a
        // *negative* remainder for negative inputs; casting that to `u32`
        // wraps it to a huge value and makes `from_timestamp` reject the
        // (otherwise valid) instant. `div_euclid`/`rem_euclid` keep the
        // remainder in `0..1_000_000_000`, matching how `from_timestamp`
        // interprets `(secs, subsec_nanos)` and round-tripping with
        // `get_timestamp` for negative values.
        let secs = value.div_euclid(1_000_000_000);
        let subsec_nanos = value.rem_euclid(1_000_000_000) as u32;

        let dt = DateTime::from_timestamp(secs, subsec_nanos)
            .ok_or_else(|| eyre!("Invalid timestamp: out of range (nanos: {value})"))?;

        self.insert_parameter(key, DoraParameter::Timestamp(dt))
    }

    pub fn value_type(&self, key: &str) -> EyreResult<MetadataValueType> {
        let parameter = self.expect_parameter(key)?;
        let value_type = match parameter {
            DoraParameter::Bool(_) => MetadataValueType::Bool,
            DoraParameter::Integer(_) => MetadataValueType::Integer,
            DoraParameter::Float(_) => MetadataValueType::Float,
            DoraParameter::String(_) => MetadataValueType::String,
            DoraParameter::ListInt(_) => MetadataValueType::ListInt,
            DoraParameter::ListFloat(_) => MetadataValueType::ListFloat,
            DoraParameter::ListString(_) => MetadataValueType::ListString,
            DoraParameter::Timestamp(_) => MetadataValueType::Timestamp,
        };
        Ok(value_type)
    }

    pub fn set_request_id(&mut self, value: String) -> EyreResult<()> {
        self.set_string(dora_node_api::REQUEST_ID, value)
    }

    pub fn request_id(&self) -> EyreResult<String> {
        self.get_str(dora_node_api::REQUEST_ID)
    }

    pub fn set_goal_id(&mut self, value: String) -> EyreResult<()> {
        self.set_string(dora_node_api::GOAL_ID, value)
    }

    pub fn goal_id(&self) -> EyreResult<String> {
        self.get_str(dora_node_api::GOAL_ID)
    }

    pub fn set_goal_status(&mut self, value: String) -> EyreResult<()> {
        self.set_string(dora_node_api::GOAL_STATUS, value)
    }

    pub fn goal_status(&self) -> EyreResult<String> {
        self.get_str(dora_node_api::GOAL_STATUS)
    }

    fn into_parameters(self) -> DoraMetadataParameters {
        self.parameters
    }

    fn insert_parameter(&mut self, key: &str, parameter: DoraParameter) -> EyreResult<()> {
        self.parameters.insert(key.to_string(), parameter);
        Ok(())
    }
}

/// Implementation of the `event_as_arrow_input_with_info` bridge function.
///
/// # Safety
///
/// If non-null, `out_array` and `out_schema` must each be valid for writes of
/// one `FFI_ArrowArray` / `FFI_ArrowSchema`, properly aligned for that type,
/// and must not overlap. Any previous contents are overwritten without being
/// released. On success the caller owns the written structs and is
/// responsible for releasing them.
#[allow(clippy::boxed_local)] // `Box<DoraEvent>` is mandated by the cxx bridge signature.
unsafe fn event_as_arrow_input_with_info(
    event: Box<DoraEvent>,
    out_array: *mut u8,
    out_schema: *mut u8,
) -> ffi::ArrowInputInfo {
    // Cast to Arrow FFI types
    let out_array = out_array as *mut arrow::ffi::FFI_ArrowArray;
    let out_schema = out_schema as *mut arrow::ffi::FFI_ArrowSchema;

    let EventOrReason::Event(Event::Input { id, metadata, data }) = event.0 else {
        return ffi::ArrowInputInfo {
            id: String::new(),
            metadata: Box::new(Metadata::empty()),
            error: "Not an input event".to_string(),
        };
    };

    if out_array.is_null() || out_schema.is_null() {
        return ffi::ArrowInputInfo {
            id: id.to_string(),
            metadata: Box::new(Metadata::empty()),
            error: "Received null output pointer".to_string(),
        };
    }

    let prepared_metadata = match Metadata::from_dora(metadata) {
        Ok(metadata) => metadata,
        Err(err) => {
            return ffi::ArrowInputInfo {
                id: id.to_string(),
                metadata: Box::new(Metadata::empty()),
                error: format!("Error preparing metadata: {err:?}"),
            };
        }
    };

    let array_data = data.as_array().to_data();

    match arrow::ffi::to_ffi(&array_data) {
        Ok((ffi_array, ffi_schema)) => {
            // SAFETY: both pointers are non-null (checked above) and, per the
            // `# Safety` contract, aligned, valid for writes and
            // non-overlapping. `ptr::write` does not drop the old contents,
            // which the contract allows. Ownership of the exported structs
            // moves to the caller; their buffers are kept alive by the
            // structs' own private data, independent of `event`.
            unsafe {
                std::ptr::write(out_array, ffi_array);
                std::ptr::write(out_schema, ffi_schema);
            }
            ffi::ArrowInputInfo {
                id: id.to_string(),
                metadata: Box::new(prepared_metadata),
                error: String::new(),
            }
        }
        Err(e) => ffi::ArrowInputInfo {
            id: id.to_string(),
            metadata: Box::new(Metadata::empty()),
            error: format!("Error exporting Arrow array to C++: {e:?}"),
        },
    }
}

/// The node, shared between the main thread's [`OutputSender`] and every
/// [`SafeOutputSender`] handed to a worker thread.
///
/// The `Mutex` serializes access so each FFI call still sees the
/// `&mut DoraNode` exclusivity it requires; the `Arc` is what lets the main
/// thread keep the full API while workers hold a sending handle. Both are
/// needed: a bare `Mutex` behind one handle would force callers to give up
/// the original sender, which on the C++ side means a null `Box` and a
/// segfault on the next `close_outputs` / `node_config_json` / `log_message`.
///
/// The node is dropped — and its outputs reported as finished to the daemon —
/// only when the last handle goes away, so C++ callers must join their workers
/// before letting the node leave scope.
type SharedNode = Arc<Mutex<dora_node_api::DoraNode>>;

pub struct OutputSender(SharedNode);

/// Thread-safe sending handle, cloned from an [`OutputSender`] by
/// [`clone_output_sender`].
///
/// `SharedNode` is `Send + Sync` (`DoraNode: Send`), so C++ can move one
/// handle into a worker thread or share a single handle across several by
/// reference (`&SafeOutputSender`).
pub struct SafeOutputSender(SharedNode);

/// Clones the shared node handle into a `SafeOutputSender`.
///
/// This *borrows* the `OutputSender`: the caller keeps it and the full
/// single-threaded API stays usable on the main thread. Sends through either
/// handle contend on the same lock, so they can never overlap.
#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn clone_output_sender(sender: &Box<OutputSender>) -> Box<SafeOutputSender> {
    Box::new(SafeOutputSender(Arc::clone(&sender.0)))
}

/// The error a poisoned node lock reports to C++.
///
/// A panic while the lock was held can leave the daemon control channel
/// mid-frame — a request written but its reply not yet consumed. Handing that
/// connection to the next caller would desynchronize the framing and corrupt
/// every subsequent send, so instead every operation fails from then on.
fn poisoned_node_error(operation: &str) -> String {
    format!(
        "{operation}: the dora node is poisoned because a previous operation panicked \
         while holding the lock; the daemon connection may be in an inconsistent state, \
         so all further node operations fail-stop"
    )
}

/// Locks the shared node, mapping a poisoned lock to a fail-stop error.
///
/// Deliberately never calls `into_inner` / `clear_poison`: see
/// [`poisoned_node_error`].
fn lock_node<'a>(
    node: &'a SharedNode,
    operation: &str,
) -> Result<MutexGuard<'a, dora_node_api::DoraNode>, String> {
    node.lock().map_err(|_| poisoned_node_error(operation))
}

/// Thread-safe output send. Can be called from any worker thread.
///
/// Locks the shared node, sends, then releases the lock. Other threads —
/// including the main thread's `send_output` — block while this call is in
/// progress.
#[allow(clippy::boxed_local)] // metadata signature dictated by cxx::bridge
fn safe_send_output(
    sender: &SafeOutputSender,
    id: String,
    data: &[u8],
    metadata: Box<Metadata>,
) -> ffi::DoraResult {
    let metadata = *metadata;
    let parameters = metadata.into_parameters();
    send_output_locked(&sender.0, "safe_send_output", id, data, parameters)
}

fn send_output(sender: &mut Box<OutputSender>, id: String, data: &[u8]) -> ffi::DoraResult {
    send_output_locked(&sender.0, "send_output", id, data, Default::default())
}

#[allow(clippy::borrowed_box)]
fn log_message(sender: &Box<OutputSender>, level: String, message: String) -> ffi::DoraResult {
    let node = match lock_node(&sender.0, "log_message") {
        Ok(node) => node,
        Err(error) => return ffi::DoraResult { error },
    };
    node.log(&level, &message, None);
    ffi::DoraResult {
        error: String::new(),
    }
}

#[allow(clippy::boxed_local)]
fn send_output_with_metadata(
    sender: &mut Box<OutputSender>,
    id: String,
    data: &[u8],
    metadata: Box<Metadata>,
) -> ffi::DoraResult {
    let metadata = *metadata;
    let parameters = metadata.into_parameters();
    send_output_locked(&sender.0, "send_output_with_metadata", id, data, parameters)
}

/// Locks the shared node and sends. Every send — from the main thread or a
/// worker — funnels through here, which is what makes the lock the single
/// serialization point.
fn send_output_locked(
    node: &SharedNode,
    operation: &str,
    id: String,
    data: &[u8],
    metadata: DoraMetadataParameters,
) -> ffi::DoraResult {
    let mut node = match lock_node(node, operation) {
        Ok(node) => node,
        Err(error) => return ffi::DoraResult { error },
    };
    send_output_internal(&mut node, id, data, metadata)
}

/// Common send path, on an already-locked node.
fn send_output_internal(
    node: &mut dora_node_api::DoraNode,
    id: String,
    data: &[u8],
    metadata: DoraMetadataParameters,
) -> ffi::DoraResult {
    let output_id = match parse_output_id(&id) {
        Ok(parsed) => parsed,
        Err(err) => return err,
    };
    let result = node.send_output_raw(output_id, metadata, data.len(), |out| {
        out.copy_from_slice(data)
    });
    let error = match result {
        Ok(()) => String::new(),
        Err(err) => format!("{err:?}"),
    };
    ffi::DoraResult { error }
}

// ---------------------------------------------------------------------
// Service (request/reply) and Action (goal/feedback/result)
// ---------------------------------------------------------------------

fn new_request_id() -> String {
    dora_node_api::DoraNode::new_request_id()
}

fn new_goal_id() -> String {
    dora_node_api::DoraNode::new_goal_id()
}

fn goal_status_succeeded() -> String {
    dora_node_api::GOAL_STATUS_SUCCEEDED.to_string()
}

fn goal_status_aborted() -> String {
    dora_node_api::GOAL_STATUS_ABORTED.to_string()
}

fn goal_status_canceled() -> String {
    dora_node_api::GOAL_STATUS_CANCELED.to_string()
}

#[allow(clippy::boxed_local)] // `Box<Metadata>` is mandated by the cxx bridge signature.
fn send_service_request(
    sender: &mut Box<OutputSender>,
    output_id: String,
    data: &[u8],
    metadata: Box<Metadata>,
) -> ffi::DoraRequestId {
    let mut parameters = (*metadata).into_parameters();
    let request_id = insert_request_id(&mut parameters);

    let result = match lock_node(&sender.0, "send_service_request") {
        Ok(mut node) => check_request_output(&mut node, &output_id)
            .unwrap_or_else(|| send_output_internal(&mut node, output_id, data, parameters)),
        Err(error) => ffi::DoraResult { error },
    };
    finish_request(request_id, result)
}

/// Implementation of the `send_arrow_service_request` bridge function.
///
/// # Safety
///
/// Same contract as [`send_arrow_output_impl`].
unsafe fn send_arrow_service_request(
    sender: &mut Box<OutputSender>,
    output_id: String,
    array_ptr: *mut u8,
    schema_ptr: *mut u8,
    mut metadata: Box<Metadata>,
) -> ffi::DoraRequestId {
    let request_id = insert_request_id(&mut metadata.parameters);

    // SAFETY: the pointers are forwarded unchanged; the caller upholds
    // `send_arrow_output_impl`'s contract, which this function shares.
    let result = unsafe {
        send_arrow_output_impl(
            sender,
            output_id,
            array_ptr,
            schema_ptr,
            Some(metadata),
            true,
        )
    };
    finish_request(request_id, result)
}

/// The error for a request on an output that is invalid, not declared or
/// already closed. The plain sends ignore the last two, which would leave the
/// caller waiting for a response to a request that was never sent.
fn check_request_output(
    node: &mut dora_node_api::DoraNode,
    output_id: &str,
) -> Option<ffi::DoraResult> {
    let output_id = match parse_output_id(output_id) {
        Ok(parsed) => parsed,
        Err(err) => return Some(err),
    };
    (!node.validate_output(&output_id)).then(|| ffi::DoraResult {
        error: format!(
            "service request not sent: output `{output_id}` is not declared or already closed"
        ),
    })
}

/// Overwrite `parameters`'s `request_id` with a fresh UUID v7 and return
/// it, matching `DoraNode::send_service_request`. Callers must not rely
/// on a self-supplied id surviving: the whole point of the helper is
/// that the framework owns the correlation key.
fn insert_request_id(parameters: &mut DoraMetadataParameters) -> String {
    let request_id = dora_node_api::DoraNode::new_request_id();
    parameters.insert(
        dora_node_api::REQUEST_ID.to_string(),
        DoraParameter::String(request_id.clone()),
    );
    request_id
}

/// Pair the generated request id with the send outcome. The id is only
/// meaningful if the send succeeded, so an error clears it — otherwise a
/// caller that skipped the `error` check would wait on a correlation that
/// was never put on the wire.
fn finish_request(request_id: String, result: ffi::DoraResult) -> ffi::DoraRequestId {
    if result.error.is_empty() {
        ffi::DoraRequestId {
            request_id,
            error: String::new(),
        }
    } else {
        ffi::DoraRequestId {
            request_id: String::new(),
            error: result.error,
        }
    }
}

/// Semantic alias of `send_output_with_metadata`, mirroring
/// `DoraNode::send_service_response`. It exists so the server side of an
/// exchange reads as a reply rather than an unrelated output; the
/// correlation itself travels in the passed-through `metadata`.
fn send_service_response(
    sender: &mut Box<OutputSender>,
    output_id: String,
    data: &[u8],
    metadata: Box<Metadata>,
) -> ffi::DoraResult {
    send_output_with_metadata(sender, output_id, data, metadata)
}

fn recv_service_response(
    events: &mut Box<Events>,
    request_id: &str,
    server_node_id: &str,
    timeout_ms: u64,
) -> ffi::DoraPatternResult {
    let (server, timeout) = match pattern_wait_args(server_node_id, timeout_ms) {
        Ok(args) => args,
        Err(result) => return result,
    };
    pattern_result(futures_lite::future::block_on(
        events.0.recv_service_response(request_id, &server, timeout),
    ))
}

fn recv_action_result(
    events: &mut Box<Events>,
    goal_id: &str,
    server_node_id: &str,
    timeout_ms: u64,
) -> ffi::DoraPatternResult {
    let (server, timeout) = match pattern_wait_args(server_node_id, timeout_ms) {
        Ok(args) => args,
        Err(result) => return result,
    };
    pattern_result(futures_lite::future::block_on(
        events.0.recv_action_result(goal_id, &server, timeout),
    ))
}

/// Validate and normalise the arguments shared by both pattern-aware
/// waits, before anything is awaited.
///
/// The node id is parsed via `FromStr` rather than `From<String>`: the
/// latter is documented as panicking on invalid characters
/// (`libraries/message/src/id.rs`), so a typo in a C++ string literal
/// would abort the whole node instead of returning an error.
fn pattern_wait_args(
    server_node_id: &str,
    timeout_ms: u64,
) -> Result<(NodeId, Duration), ffi::DoraPatternResult> {
    let server = server_node_id.parse::<NodeId>().map_err(|e| {
        pattern_failure(
            ffi::DoraPatternStatus::InvalidArgument,
            format!("invalid server node id '{server_node_id}': {e}"),
            EventOrReason::Empty,
        )
    })?;
    Ok((server, clamp_pattern_timeout(timeout_ms)))
}

/// Convert `timeout_ms` into a `Duration` that `Instant::now() + dur`
/// can represent.
///
/// `timeout_ms` crosses the bridge as an unbounded `u64`, and the
/// pattern helpers compute `Instant::now() + timeout` internally, which
/// panics on overflow. Halving until the sum is representable keeps a
/// bogus `UINT64_MAX` from a C++ caller behaving like "wait a very long
/// time" instead of aborting the process — the same defensive stance
/// `next_event_timeout` takes.
fn clamp_pattern_timeout(timeout_ms: u64) -> Duration {
    let mut timeout = Duration::from_millis(timeout_ms);
    let now = Instant::now();
    while !timeout.is_zero() && now.checked_add(timeout).is_none() {
        timeout /= 2;
    }
    timeout
}

fn pattern_result(outcome: Result<Event, PatternError>) -> ffi::DoraPatternResult {
    match outcome {
        Ok(event) => ffi::DoraPatternResult {
            status: ffi::DoraPatternStatus::Matched,
            error: String::new(),
            event: Box::new(DoraEvent(EventOrReason::Event(event))),
        },
        // Each failure also gets an `EventOrReason` whose `event_type`
        // matches the status, so C++ code that only inspects the event
        // (the pre-existing idiom) still sees something sensible.
        Err(err @ PatternError::Timeout) => pattern_failure(
            ffi::DoraPatternStatus::Timeout,
            err.to_string(),
            EventOrReason::TimedOut,
        ),
        Err(err @ PatternError::ServerRestarted(_)) => pattern_failure(
            ffi::DoraPatternStatus::ServerRestarted,
            err.to_string(),
            EventOrReason::Empty,
        ),
        Err(err @ PatternError::StreamEnded) => pattern_failure(
            ffi::DoraPatternStatus::StreamEnded,
            err.to_string(),
            EventOrReason::Closed,
        ),
        Err(err @ PatternError::StreamError(_)) => pattern_failure(
            ffi::DoraPatternStatus::StreamError,
            err.to_string(),
            EventOrReason::Empty,
        ),
    }
}

fn pattern_failure(
    status: ffi::DoraPatternStatus,
    error: String,
    event: EventOrReason,
) -> ffi::DoraPatternResult {
    ffi::DoraPatternResult {
        status,
        error,
        event: Box::new(DoraEvent(event)),
    }
}

// ---------------------------------------------------------------------
// Extension seam (docs/extensions.md)
// ---------------------------------------------------------------------

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn extension_store(
    sender: &Box<OutputSender>,
    ns: &str,
    key: &str,
    value: &[u8],
) -> ffi::DoraResult {
    let mut node = match lock_node(&sender.0, "extension_store") {
        Ok(node) => node,
        Err(error) => return ffi::DoraResult { error },
    };
    match node.extension_store(ns, key, value.to_vec()) {
        Ok(()) => ffi::DoraResult {
            error: String::new(),
        },
        Err(err) => ffi::DoraResult {
            error: format!("{err:?}"),
        },
    }
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn extension_load(
    sender: &Box<OutputSender>,
    ns: &str,
    key: &str,
    remove: bool,
) -> ffi::DoraExtensionValue {
    let mut node = match lock_node(&sender.0, "extension_load") {
        Ok(node) => node,
        Err(error) => return extension_load_failed(error),
    };
    match node.extension_load(ns, key, remove) {
        Ok(value) => ffi::DoraExtensionValue {
            found: value.is_some(),
            value: value.unwrap_or_default(),
            error: String::new(),
        },
        Err(err) => extension_load_failed(format!("{err:?}")),
    }
}

fn extension_load_failed(error: String) -> ffi::DoraExtensionValue {
    ffi::DoraExtensionValue {
        found: false,
        value: Vec::new(),
        error,
    }
}

#[allow(clippy::borrowed_box)] // signature dictated by cxx::bridge
fn extension_drop(sender: &Box<OutputSender>, ns: &str, key: &str) -> ffi::DoraResult {
    let mut node = match lock_node(&sender.0, "extension_drop") {
        Ok(node) => node,
        Err(error) => return ffi::DoraResult { error },
    };
    match node.extension_drop(ns, key) {
        Ok(()) => ffi::DoraResult {
            error: String::new(),
        },
        Err(err) => ffi::DoraResult {
            error: format!("{err:?}"),
        },
    }
}

fn drain_dropped_extension_keys(ns: &str) -> Vec<String> {
    dora_node_api::event_stream::extensions::drain_dropped_keys(ns)
}

pub struct MergedEvents {
    events: Option<Box<dyn Stream<Item = MergedEvent<ExternalEvent>> + Unpin>>,
    #[cfg(any(feature = "ros2-bridge", test))]
    next_id: u32,
}

fn new_metadata() -> Box<Metadata> {
    Box::new(Metadata::empty())
}
/// Implementation of the `send_arrow_output` bridge function.
///
/// # Safety
///
/// Same contract as [`send_arrow_output_impl`].
unsafe fn send_arrow_output(
    sender: &mut Box<OutputSender>,
    id: String,
    array_ptr: *mut u8,
    schema_ptr: *mut u8,
) -> ffi::DoraResult {
    // SAFETY: the pointers are forwarded unchanged; the caller upholds
    // `send_arrow_output_impl`'s contract, which this function shares.
    unsafe { send_arrow_output_impl(sender, id, array_ptr, schema_ptr, None, false) }
}

/// Implementation of the metadata overload of the `send_arrow_output` bridge
/// function.
///
/// # Safety
///
/// Same contract as [`send_arrow_output_impl`].
unsafe fn send_arrow_output_with_metadata(
    sender: &mut Box<OutputSender>,
    id: String,
    array_ptr: *mut u8,
    schema_ptr: *mut u8,
    metadata: Box<Metadata>,
) -> ffi::DoraResult {
    // SAFETY: the pointers are forwarded unchanged; the caller upholds
    // `send_arrow_output_impl`'s contract, which this function shares.
    unsafe { send_arrow_output_impl(sender, id, array_ptr, schema_ptr, Some(metadata), false) }
}

/// Import the Arrow C Data Interface structs behind `array_ptr` /
/// `schema_ptr` and send them on output `id`.
///
/// Unless a pointer is null (then nothing is touched), both structs are moved
/// out and the caller's copies are zeroed (marked released) before any other
/// check, so they are consumed on every path.
///
/// # Safety
///
/// If both pointers are non-null, they must point to an initialized
/// `FFI_ArrowArray` / `FFI_ArrowSchema` that are valid for reads and writes,
/// properly aligned for their types, and not overlapping. Unless released
/// (`release == NULL`), they must form a valid Arrow C Data Interface pair
/// describing the same array; the buffer contents are not fully validated on
/// import.
unsafe fn send_arrow_output_impl(
    sender: &mut Box<OutputSender>,
    id: String,
    array_ptr: *mut u8,
    schema_ptr: *mut u8,
    metadata: Option<Box<Metadata>>,
    is_request: bool,
) -> ffi::DoraResult {
    let array_ptr = array_ptr as *mut arrow::ffi::FFI_ArrowArray;
    let schema_ptr = schema_ptr as *mut arrow::ffi::FFI_ArrowSchema;

    if array_ptr.is_null() || schema_ptr.is_null() {
        return ffi::DoraResult {
            error: "Received null Arrow array or schema pointer".to_string(),
        };
    }

    // SAFETY: both pointers are non-null (checked above) and, per the
    // `# Safety` contract, aligned and point to initialized structs. This
    // bitwise move is paired with the overwrite below so the caller's copies
    // never release the same data again.
    let array = unsafe { std::ptr::read(array_ptr) };
    // SAFETY: as for `array_ptr` above.
    let schema = unsafe { std::ptr::read(schema_ptr) };

    // SAFETY: both pointers are non-null, aligned and valid for writes per
    // the `# Safety` contract. An all-zero `FFI_ArrowArray` /
    // `FFI_ArrowSchema` is a valid released struct (integers, raw pointers
    // and `Option<fn>` fields, so `release` is `None`), and writing it does
    // not drop the old contents, which were moved out above.
    unsafe {
        std::ptr::write(array_ptr, std::mem::zeroed());
        std::ptr::write(schema_ptr, std::mem::zeroed());
    }

    // A released struct (`release == NULL`), typically one resent after a
    // failed call already consumed it, has no valid buffers or format
    // string: importing it panics inside arrow, which aborts across the cxx
    // bridge. Reject it instead. Returning here drops the owned copies, so a
    // still-live partner struct is released and the contract stays
    // "consumed unless a pointer is null".
    if array.is_released() || schema.release.is_none() {
        return ffi::DoraResult {
            error: "Received an already released Arrow array or schema".to_string(),
        };
    }

    // SAFETY: neither struct is released (checked above), and the `# Safety`
    // contract requires a live pair to be a valid C Data Interface array and
    // schema describing the same array. This is the caller's obligation, not
    // something checked here: `from_ffi` does not fully validate the buffers.
    match unsafe { arrow::ffi::from_ffi(array, &schema) } {
        Ok(array_data) => {
            let arrow_array = arrow::array::make_array(array_data);
            let parameters: DoraMetadataParameters = metadata
                .map(|metadata| metadata.into_parameters())
                .unwrap_or_default();
            let output_id = match parse_output_id(&id) {
                Ok(parsed) => parsed,
                Err(err) => return err,
            };
            let mut node = match lock_node(&sender.0, "send_arrow_output") {
                Ok(node) => node,
                Err(error) => return ffi::DoraResult { error },
            };
            if is_request && let Some(error) = check_request_output(&mut node, &id) {
                return error;
            }
            let result = node.send_output(output_id, parameters, arrow_array);
            match result {
                Ok(()) => ffi::DoraResult {
                    error: String::new(),
                },
                Err(err) => ffi::DoraResult {
                    error: format!("{err:?}"),
                },
            }
        }
        Err(e) => ffi::DoraResult {
            error: format!("Error importing array from C++: {e:?}"),
        },
    }
}

impl MergedEvents {
    #[cfg(any(feature = "ros2-bridge", test))]
    fn merge(&mut self, events: impl Stream<Item = Box<dyn Any>> + Unpin + 'static) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        let events = Box::pin(events.map(move |event| ExternalEvent { event, id }));

        let inner = self.events.take().unwrap();
        let merged: Box<dyn Stream<Item = _> + Unpin + 'static> =
            Box::new(inner.merge_external(events).map(|event| match event {
                MergedEvent::Dora(event) => MergedEvent::Dora(event),
                MergedEvent::External(event) => MergedEvent::External(event.flatten()),
            }));
        self.events = Some(merged);

        id
    }

    fn next(&mut self) -> MergedDoraEvent {
        let event = futures_lite::future::block_on(self.events.as_mut().unwrap().next());
        MergedDoraEvent(event)
    }
}

impl ffi::CombinedEvents {
    fn next(&mut self) -> ffi::CombinedEvent {
        ffi::CombinedEvent {
            event: Box::new(self.events.next()),
        }
    }
}

pub struct MergedDoraEvent(Option<MergedEvent<ExternalEvent>>);

pub struct ExternalEvent {
    pub event: Box<dyn Any>,
    pub id: u32,
}

impl ffi::CombinedEvent {
    fn is_dora(&self) -> bool {
        matches!(&self.event.0, Some(MergedEvent::Dora(_)))
    }
}

fn downcast_dora(event: ffi::CombinedEvent) -> eyre::Result<Box<DoraEvent>> {
    match event.event.0 {
        Some(MergedEvent::Dora(event)) => Ok(Box::new(DoraEvent(EventOrReason::Event(event)))),
        // None means the merged stream closed; pass that through as Closed
        // so C++ sees `DoraEventType::AllInputsClosed` rather than a
        // bail-out error.
        None => Ok(Box::new(DoraEvent(EventOrReason::Closed))),
        _ => eyre::bail!("not a dora event"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_node_api::{
        DoraArray,
        arrow_v59::array::{ArrayRef, Int32Array, UInt8Array},
        uhlc::HLC,
    };
    use std::sync::Arc;

    /// Regression test for #2030: a non-UInt8 input (e.g. Int32 from another
    /// node) must return an `Err` from `event_as_input` instead of aborting
    /// the process via `todo!()`.
    #[test]
    fn event_as_input_non_uint8_returns_err() {
        let array: ArrayRef = Arc::new(Int32Array::from(vec![1, 2, 3]));
        let event = Box::new(DoraEvent(EventOrReason::Event(Event::Input {
            id: "my_input".into(),
            metadata: DoraMetadata::new(HLC::default().new_timestamp()),
            data: DoraArray::from(array),
        })));

        let result = event_as_input(event);
        assert!(result.is_err(), "expected Err for non-UInt8 input, got Ok");
    }

    /// A UInt8 input with null slots must be refused: the bytes behind a null
    /// are unspecified, and a byte vector cannot say which slots were null.
    #[test]
    fn event_as_input_uint8_with_nulls_returns_err() {
        let array: ArrayRef = Arc::new(UInt8Array::from(vec![Some(1), None, Some(3)]));
        let event = Box::new(DoraEvent(EventOrReason::Event(Event::Input {
            id: "my_input".into(),
            metadata: DoraMetadata::new(HLC::default().new_timestamp()),
            data: DoraArray::from(array),
        })));

        let Err(err) = event_as_input(event) else {
            panic!("expected Err for UInt8 input with nulls, got Ok");
        };
        assert!(format!("{err:#}").contains("nulls"), "got: {err:#}");
    }

    /// Pins the shape `Metadata::to_json` hands to C++ (documented in the
    /// README): the raw HLC `timestamp` as a number, and `parameters` as a
    /// map of externally tagged values.
    #[test]
    fn metadata_to_json_shape() {
        let mut metadata = Metadata::empty();
        metadata.timestamp = 42;
        metadata.set_int("count", 3).unwrap();
        metadata.set_string("frame", "base".into()).unwrap();
        let json: serde_json::Value = serde_json::from_str(&metadata.to_json()).unwrap();
        assert_eq!(
            json,
            serde_json::json!({
                "timestamp": 42,
                "parameters": {
                    "count": { "Integer": 3 },
                    "frame": { "String": "base" },
                },
            })
        );
    }

    #[test]
    fn merged_events_assigns_ids_to_external_streams() {
        let mut events = MergedEvents {
            events: Some(Box::new(stream::empty())),
            #[cfg(any(feature = "ros2-bridge", test))]
            next_id: 1,
        };

        let first_id = events.merge(stream::once(Box::new("first") as Box<dyn Any>));
        let second_id = events.merge(stream::once(Box::new("second") as Box<dyn Any>));

        assert_eq!(first_id, 1);
        assert_eq!(second_id, 2);

        let mut seen = Vec::new();
        for _ in 0..2 {
            if let Some(MergedEvent::External(event)) = events.next().0 {
                seen.push(event.id);
            }
        }
        seen.sort_unstable();
        assert_eq!(seen, vec![1, 2]);
    }

    /// Regression test: a caller-supplied output id with invalid characters
    /// (e.g. a typo containing a space) must surface as a `DoraResult.error`
    /// rather than panicking across the `cxx::bridge` and aborting the node.
    /// The `send_output`/`send_arrow_output`/`close_outputs` paths all route
    /// through `parse_output_id`.
    #[test]
    fn parse_output_id_rejects_invalid_without_panicking() {
        let ok = parse_output_id("cmd_vel");
        assert!(ok.is_ok(), "a valid id must parse");

        for bad in ["cmd vel", "cmd!", "señal"] {
            let err = parse_output_id(bad).expect_err("invalid id must return an error");
            assert!(
                err.error.contains("invalid output id"),
                "error must describe the failure, got {:?}",
                err.error
            );
            assert!(!err.error.is_empty());
        }
    }

    // ---- #2686: Service / Action parity for the C++ binding ----

    /// The server side of a Service exchange reads `request_id` off the
    /// incoming request through this accessor, so it must surface both
    /// the payload bytes and the metadata.
    #[test]
    fn event_as_input_with_metadata_exposes_payload_and_correlation() {
        let mut metadata = DoraMetadata::new(HLC::default().new_timestamp());
        metadata.parameters.insert(
            dora_node_api::REQUEST_ID.to_string(),
            DoraParameter::String("req-1".into()),
        );
        let array: ArrayRef = Arc::new(UInt8Array::from(vec![7u8, 9u8]));

        let input =
            event_as_input_with_metadata(Box::new(DoraEvent(EventOrReason::Event(Event::Input {
                id: "request".into(),
                metadata,
                data: DoraArray::from(array),
            }))))
            .expect("input event should decode");

        assert_eq!(input.id, "request");
        assert_eq!(input.data, vec![7u8, 9u8]);
        assert_eq!(input.metadata.request_id().unwrap(), "req-1");
    }

    /// It must reject non-input events and non-byte payloads the same
    /// way `event_as_input` does, rather than aborting (cf. #2030).
    #[test]
    fn event_as_input_with_metadata_rejects_bad_input() {
        let not_input = event_as_input_with_metadata(Box::new(DoraEvent(EventOrReason::Empty)));
        assert!(not_input.is_err(), "a non-input event must return Err");

        let array: ArrayRef = Arc::new(Int32Array::from(vec![1, 2, 3]));
        let wrong_type =
            event_as_input_with_metadata(Box::new(DoraEvent(EventOrReason::Event(Event::Input {
                id: "input".into(),
                metadata: DoraMetadata::new(HLC::default().new_timestamp()),
                data: DoraArray::from(array),
            }))));
        assert!(wrong_type.is_err(), "a non-UInt8 payload must return Err");
    }

    /// The typed correlation setters must write the *exact* reserved keys
    /// the framework matches on. If these drift from
    /// `dora_message::metadata`, a C++ node's requests would look
    /// well-formed but never correlate.
    #[test]
    fn correlation_setters_use_the_reserved_keys() {
        let mut meta = Metadata::empty();
        meta.set_request_id("req-1".into()).unwrap();
        meta.set_goal_id("goal-1".into()).unwrap();
        meta.set_goal_status("succeeded".into()).unwrap();

        assert_eq!(meta.get_str(dora_node_api::REQUEST_ID).unwrap(), "req-1");
        assert_eq!(meta.get_str(dora_node_api::GOAL_ID).unwrap(), "goal-1");
        assert_eq!(
            meta.get_str(dora_node_api::GOAL_STATUS).unwrap(),
            "succeeded"
        );

        assert_eq!(meta.request_id().unwrap(), "req-1");
        assert_eq!(meta.goal_id().unwrap(), "goal-1");
        assert_eq!(meta.goal_status().unwrap(), "succeeded");
    }

    #[test]
    fn correlation_getters_error_when_unset() {
        let meta = Metadata::empty();
        assert!(meta.request_id().is_err());
        assert!(meta.goal_id().is_err());
        assert!(meta.goal_status().is_err());
    }

    /// The exported terminal statuses must equal the framework
    /// constants; `recv_action_result` only treats these three as
    /// terminal, so a typo here would make waits hang until timeout.
    #[test]
    fn exported_goal_statuses_match_framework_constants() {
        assert_eq!(
            goal_status_succeeded(),
            dora_node_api::GOAL_STATUS_SUCCEEDED
        );
        assert_eq!(goal_status_aborted(), dora_node_api::GOAL_STATUS_ABORTED);
        assert_eq!(goal_status_canceled(), dora_node_api::GOAL_STATUS_CANCELED);
    }

    #[test]
    fn new_request_id_is_a_unique_uuid() {
        let first = new_request_id();
        let second = new_request_id();
        dora_node_api::uuid::Uuid::parse_str(&first).expect("request id should be a valid UUID");
        assert_ne!(first, second, "successive request ids must differ");
        // `new_goal_id` is documented as an alias, so it must draw from
        // the same generator rather than being a distinct id space.
        dora_node_api::uuid::Uuid::parse_str(&new_goal_id()).expect("goal id should be a UUID");
    }

    /// A caller-supplied `request_id` must be replaced, matching
    /// `DoraNode::send_service_request`. Silently honouring it would let
    /// two in-flight requests share a correlation key.
    #[test]
    fn insert_request_id_overwrites_caller_value() {
        let mut parameters = DoraMetadataParameters::default();
        parameters.insert(
            dora_node_api::REQUEST_ID.to_string(),
            DoraParameter::String("caller-supplied".into()),
        );

        let generated = insert_request_id(&mut parameters);

        assert_ne!(generated, "caller-supplied");
        assert_eq!(
            parameters.get(dora_node_api::REQUEST_ID),
            Some(&DoraParameter::String(generated))
        );
    }

    /// A failed send must not hand back a request id: a caller that
    /// skipped the `error` check would otherwise block in
    /// `recv_service_response` on a correlation never put on the wire.
    #[test]
    fn finish_request_clears_id_on_send_failure() {
        let ok = finish_request(
            "req-1".into(),
            ffi::DoraResult {
                error: String::new(),
            },
        );
        assert_eq!(ok.request_id, "req-1");
        assert!(ok.error.is_empty());

        let failed = finish_request(
            "req-1".into(),
            ffi::DoraResult {
                error: "send failed".into(),
            },
        );
        assert!(
            failed.request_id.is_empty(),
            "a failed send must not return a usable request id"
        );
        assert_eq!(failed.error, "send failed");
    }

    /// `timeout_ms` is an unbounded `u64` at the FFI boundary while the
    /// pattern helpers compute `Instant::now() + timeout` internally.
    /// A bogus `UINT64_MAX` from C++ must clamp, not panic.
    #[test]
    fn clamp_pattern_timeout_survives_extreme_values() {
        assert_eq!(clamp_pattern_timeout(0), Duration::ZERO);
        assert_eq!(clamp_pattern_timeout(5_000), Duration::from_millis(5_000));

        let clamped = clamp_pattern_timeout(u64::MAX);
        assert!(
            !clamped.is_zero(),
            "an overflowing timeout must clamp to a long wait, not to zero"
        );
        Instant::now()
            .checked_add(clamped)
            .expect("clamped timeout must be representable as a deadline");
    }

    /// An invalid node id must surface as `InvalidArgument` rather than
    /// panicking across the bridge (`NodeId::from(String)` panics), and
    /// it must be rejected *before* any waiting happens.
    #[test]
    fn invalid_server_node_id_is_reported_not_panicked() {
        let Err(err) = pattern_wait_args("bad id/with slash", 1_000) else {
            panic!("malformed node id must be rejected");
        };

        assert!(matches!(
            err.status,
            ffi::DoraPatternStatus::InvalidArgument
        ));
        assert!(err.error.contains("invalid server node id"));
        assert!(matches!(event_type(&err.event), ffi::DoraEventType::Empty));

        // `DoraPatternResult` (the error type here) is a cxx shared
        // struct and so has no `Debug`; destructure instead of unwrapping.
        let Ok((server, timeout)) = pattern_wait_args("service-server", 1_000) else {
            panic!("a valid node id must parse");
        };
        assert_eq!(server.to_string(), "service-server");
        assert_eq!(timeout, Duration::from_millis(1_000));
    }

    /// Every `PatternError` must map to a distinct status *and* to an
    /// event whose `event_type` tells the same story, so C++ code can
    /// branch on either field.
    #[test]
    fn pattern_errors_map_to_matching_kind_and_event_type() {
        let timeout = pattern_result(Err(PatternError::Timeout));
        assert!(matches!(timeout.status, ffi::DoraPatternStatus::Timeout));
        assert!(matches!(
            event_type(&timeout.event),
            ffi::DoraEventType::Timeout
        ));

        let restarted = pattern_result(Err(PatternError::ServerRestarted("server".into())));
        assert!(matches!(
            restarted.status,
            ffi::DoraPatternStatus::ServerRestarted
        ));
        assert!(
            restarted.error.contains("server"),
            "the restarted server's id must reach the C++ caller: {}",
            restarted.error
        );

        let ended = pattern_result(Err(PatternError::StreamEnded));
        assert!(matches!(ended.status, ffi::DoraPatternStatus::StreamEnded));
        assert!(matches!(
            event_type(&ended.event),
            ffi::DoraEventType::AllInputsClosed
        ));

        let stream_error = pattern_result(Err(PatternError::StreamError("boom".into())));
        assert!(matches!(
            stream_error.status,
            ffi::DoraPatternStatus::StreamError
        ));
        assert!(stream_error.error.contains("boom"));
    }

    /// On success the correlated input must come through unchanged, with
    /// no error set.
    #[test]
    fn pattern_result_passes_the_matched_input_through() {
        let mut metadata = DoraMetadata::new(HLC::default().new_timestamp());
        metadata.parameters.insert(
            dora_node_api::REQUEST_ID.to_string(),
            DoraParameter::String("req-1".into()),
        );
        let array: ArrayRef = Arc::new(Int32Array::from(vec![7]));

        let result = pattern_result(Ok(Event::Input {
            id: "response".into(),
            metadata,
            data: DoraArray::from(array),
        }));

        assert!(matches!(result.status, ffi::DoraPatternStatus::Matched));
        assert!(result.error.is_empty());
        assert!(matches!(
            event_type(&result.event),
            ffi::DoraEventType::Input
        ));
    }

    /// Regression test: `set_timestamp` must accept and correctly represent
    /// pre-epoch (negative) nanosecond timestamps. The previous truncating
    /// `value % 1_000_000_000` produced a negative remainder that wrapped when
    /// cast to `u32`, making `from_timestamp` reject valid instants. The value
    /// must also round-trip through `get_timestamp`.
    #[test]
    fn set_timestamp_roundtrips_negative_values() {
        for value in [
            -1_i64,
            -500_000_000,
            -1_000_000_000,
            -1_500_000_000,
            -1_000_000_001,
            0,
            1,
            1_500_000_000,
        ] {
            let mut meta = Metadata::empty();
            meta.set_timestamp("ts", value)
                .unwrap_or_else(|e| panic!("set_timestamp({value}) failed: {e}"));
            let got = meta
                .get_timestamp("ts")
                .unwrap_or_else(|e| panic!("get_timestamp after set({value}) failed: {e}"));
            assert_eq!(got, value, "timestamp {value} did not round-trip");
        }
    }

    /// `safe_send_output` is sound only if a `SafeOutputSender` can cross
    /// thread boundaries, i.e. `SafeOutputSender: Send + Sync`. The C++ side
    /// either moves a handle into a worker or shares one by reference, so
    /// this is the load-bearing guarantee for the whole thread-safety story
    /// — and a cheap compile-time backstop for the runtime test below.
    #[test]
    fn safe_output_sender_is_send_and_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<SafeOutputSender>();
    }

    /// Builds a daemon-less node over `TestingOutput::ToChannel`, so a test
    /// can drive the real send path and read back what was emitted.
    ///
    /// Plain `#[test]`, never `#[tokio::test]`: the testing bridge uses
    /// `blocking_send`/`blocking_recv`, which panic inside a tokio runtime.
    fn testing_output_sender() -> (
        Box<OutputSender>,
        dora_node_api::integration_testing::OutputReceiver,
        EventStream,
    ) {
        // `integration_testing::OutputSender` is *not* this crate's
        // `OutputSender`, so `output_channel` stays path-qualified.
        use dora_node_api::integration_testing::{
            IntegrationTestInput, TestingInput, TestingOptions, TestingOutput,
            integration_testing_format::{IncomingEvent, TimedIncomingEvent},
            output_channel,
        };

        let inputs = TestingInput::Input(IntegrationTestInput::new(
            "test-node".parse().unwrap(),
            vec![TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Stop,
            }],
        ));
        let (tx, rx) = output_channel();
        let (node, events) = dora_node_api::DoraNode::init_testing(
            inputs,
            TestingOutput::ToChannel(tx),
            TestingOptions {
                skip_output_time_offsets: true,
            },
        )
        .expect("failed to init testing node");
        // The stream is not exercised here, but the caller must keep it alive
        // for the lifetime of the node.
        (
            Box::new(OutputSender(Arc::new(Mutex::new(node)))),
            rx,
            events,
        )
    }

    /// A request on a closed output is never sent, so both variants must report
    /// an error and no id. The plain send keeps ignoring such an output.
    #[test]
    fn service_requests_fail_on_a_closed_output() {
        use arrow::array::Array;
        use dora_node_api::integration_testing::drain_outputs;

        let (mut sender, mut rx, _events) = testing_output_sender();
        let send_both = |sender: &mut Box<OutputSender>| {
            let bytes = send_service_request(sender, "request".into(), b"x", new_metadata());
            let data = arrow::array::UInt8Array::from(vec![1u8]).into_data();
            let (mut array, mut schema) = arrow::ffi::to_ffi(&data).unwrap();
            // SAFETY: both pointers come from live, distinct local structs, the
            // valid pair that `to_ffi` just returned.
            let arrow = unsafe {
                send_arrow_service_request(
                    sender,
                    "request".into(),
                    (&raw mut array).cast(),
                    (&raw mut schema).cast(),
                    new_metadata(),
                )
            };
            assert!(array.is_released(), "the Arrow structs are consumed");
            [bytes, arrow]
        };

        for request in send_both(&mut sender) {
            assert_eq!(request.error, "");
            assert!(!request.request_id.is_empty());
        }
        let closed = sender
            .0
            .lock()
            .unwrap()
            .close_outputs(vec!["request".into()]);
        closed.unwrap();
        for request in send_both(&mut sender) {
            assert!(request.error.contains("`request`"), "{}", request.error);
            assert_eq!(request.request_id, "");
        }
        assert_eq!(send_output(&mut sender, "request".into(), b"x").error, "");

        drop(sender);
        assert_eq!(drain_outputs(&mut rx).len(), 2);
    }

    /// The property the whole wrapper exists for: several threads inside
    /// `safe_send_output` *at the same time* must each succeed, with every
    /// message delivered exactly once.
    ///
    /// The `Barrier` is what makes the overlap real. Neither example
    /// contends on the lock (a 300 ms tick against 200 ms of work means
    /// worker N finishes before worker N+1 starts), so without this test
    /// nothing in the tree would fail if the send path were not actually
    /// concurrency-safe.
    #[test]
    fn concurrent_safe_send_output_delivers_every_message_exactly_once() {
        use dora_node_api::integration_testing::drain_outputs;
        use std::{collections::HashSet, sync::Barrier, thread};

        const THREADS: usize = 8;
        const SENDS_PER_THREAD: usize = 16;

        let (sender, mut rx, _events) = testing_output_sender();
        let barrier = Barrier::new(THREADS);

        thread::scope(|scope| {
            for worker in 0..THREADS {
                let handle = clone_output_sender(&sender);
                let barrier = &barrier;
                scope.spawn(move || {
                    // Release all workers at once so the sends genuinely race.
                    barrier.wait();
                    for seq in 0..SENDS_PER_THREAD {
                        let result = safe_send_output(
                            &handle,
                            "out".to_string(),
                            &[worker as u8, seq as u8],
                            new_metadata(),
                        );
                        assert!(
                            result.error.is_empty(),
                            "concurrent send {worker}/{seq} failed: {}",
                            result.error
                        );
                    }
                });
            }
        });

        // The original sender is still usable: `clone_output_sender` borrows.
        assert!(
            send_output(&mut { sender }, "out".to_string(), &[u8::MAX, u8::MAX])
                .error
                .is_empty(),
            "the main-thread sender must survive being cloned"
        );

        let received = drain_outputs(&mut rx);
        assert_eq!(
            received.len(),
            THREADS * SENDS_PER_THREAD + 1,
            "every concurrent send must be delivered, with no loss"
        );

        let mut seen = HashSet::new();
        for output in &received {
            assert_eq!(output.get("id").and_then(|v| v.as_str()), Some("out"));
            let data = output.get("data").expect("output carries data");
            assert!(
                seen.insert(data.clone()),
                "payload {data} was delivered more than once"
            );
        }
        for worker in 0..THREADS {
            for seq in 0..SENDS_PER_THREAD {
                let expected = serde_json::json!([worker, seq]);
                assert!(
                    seen.contains(&expected),
                    "payload {expected} was never delivered"
                );
            }
        }
    }

    /// A poisoned node must fail-stop rather than hand the next caller a
    /// daemon connection that may be mid-frame — and it must do so for the
    /// main-thread API too, not just for `safe_send_output`.
    #[test]
    fn a_poisoned_node_fails_stop_on_every_handle() {
        use std::panic::{AssertUnwindSafe, catch_unwind};

        let (mut sender, _rx, _events) = testing_output_sender();
        let handle = clone_output_sender(&sender);

        let node = Arc::clone(&sender.0);
        let panicked = catch_unwind(AssertUnwindSafe(|| {
            let _guard = node.lock().expect("lock is not yet poisoned");
            panic!("simulated panic while holding the node lock");
        }));
        assert!(panicked.is_err(), "the helper must actually panic");

        let worker = safe_send_output(&handle, "out".to_string(), &[1], new_metadata());
        assert!(
            worker.error.contains("poisoned"),
            "a worker send must fail-stop on a poisoned node: {}",
            worker.error
        );

        let main = send_output(&mut sender, "out".to_string(), &[1]);
        assert!(
            main.error.contains("poisoned"),
            "the main-thread send must fail-stop too: {}",
            main.error
        );

        let log = log_message(&sender, "info".to_string(), "hello".to_string());
        assert!(
            log.error.contains("poisoned"),
            "non-send node operations must fail-stop as well: {}",
            log.error
        );

        let loaded = extension_load(&sender, "ns", "key", false);
        assert!(
            !loaded.found && loaded.error.contains("poisoned"),
            "extension operations must fail-stop too: {}",
            loaded.error
        );
    }

    /// A load that fails must say so rather than look like an absent key: a
    /// transport reads "absent" as "the value is gone" and releases what it
    /// derived from it. The testing daemon rejects extension requests, which
    /// gives a real failed round trip.
    #[test]
    fn a_failed_extension_load_is_an_error_not_an_absent_key() {
        let (sender, _rx, _events) = testing_output_sender();

        let loaded = extension_load(&sender, "ns", "key", true);
        assert!(!loaded.found);
        assert!(loaded.value.is_empty());
        assert_eq!(
            loaded.error.lines().next(),
            Some(
                "unsupported request in integration-testing mode: \
                 ExtensionLoad { namespace: \"ns\", key: \"key\", remove: true }"
            ),
            "the daemon's error must reach C++: {}",
            loaded.error
        );
    }

    #[test]
    fn extension_store_and_drop_report_daemon_errors() {
        let (sender, _rx, _events) = testing_output_sender();

        let stored = extension_store(&sender, "ns", "key", &[1, 2, 3]);
        assert_eq!(
            stored.error.lines().next(),
            Some(
                "unsupported request in integration-testing mode: \
                 ExtensionStore { namespace: \"ns\", key: \"key\", value: [1, 2, 3] }"
            ),
        );

        let dropped = extension_drop(&sender, "ns", "key");
        assert_eq!(
            dropped.error.lines().next(),
            Some(
                "unsupported request in integration-testing mode: \
                 ExtensionDrop { namespace: \"ns\", key: \"key\" }"
            ),
        );
    }

    /// A restart must reach C++ as itself, not as `Unknown`.
    ///
    /// Without this the event still arrived — it simply could not be
    /// identified, so a node had no way to reset state or resend work,
    /// and no way to know anything had happened at all.
    #[test]
    fn a_node_restart_is_reported_as_itself_not_unknown() {
        let event = Box::new(DoraEvent(EventOrReason::Event(Event::NodeRestarted {
            id: dora_node_api::dora_core::config::NodeId::from("calc".to_string()),
        })));
        assert!(matches!(
            event_type(&event),
            ffi::DoraEventType::NodeRestarted
        ));

        let id = event_as_node_restarted(event).expect("a NodeRestarted event carries its id");
        assert_eq!(id, "calc");
    }

    #[test]
    fn event_as_node_restarted_rejects_other_events() {
        let event = Box::new(DoraEvent(EventOrReason::Event(Event::Stop(
            dora_node_api::StopCause::Manual,
        ))));
        assert!(
            event_as_node_restarted(event).is_err(),
            "a caller that branched wrongly must be told, not handed a plausible id"
        );
    }

    fn exported_u8_array() -> (arrow::ffi::FFI_ArrowArray, arrow::ffi::FFI_ArrowSchema) {
        use arrow::array::{Array, UInt8Array};
        arrow::ffi::to_ffi(&UInt8Array::from(vec![1u8, 2, 3]).to_data()).expect("export array")
    }

    /// Calls `send_arrow_output` the way C++ does, with pointers to the
    /// caller's Arrow C Data Interface structs.
    fn send_arrow(
        sender: &mut Box<OutputSender>,
        id: &str,
        array: &mut arrow::ffi::FFI_ArrowArray,
        schema: &mut arrow::ffi::FFI_ArrowSchema,
    ) -> ffi::DoraResult {
        // SAFETY: both pointers come from live, distinct `&mut` references to
        // properly aligned, initialized structs.
        unsafe {
            send_arrow_output(
                sender,
                id.to_string(),
                array as *mut _ as *mut u8,
                schema as *mut _ as *mut u8,
            )
        }
    }

    /// A normal Arrow send is delivered and consumes the caller's structs.
    #[test]
    fn send_arrow_output_delivers_and_consumes_the_structs() {
        use dora_node_api::integration_testing::drain_outputs;

        let (mut sender, mut rx, _events) = testing_output_sender();
        let (mut array, mut schema) = exported_u8_array();

        let result = send_arrow(&mut sender, "out", &mut array, &mut schema);
        assert!(result.error.is_empty(), "{}", result.error);
        assert!(array.is_released(), "a send consumes the array");
        assert!(schema.release.is_none(), "a send consumes the schema");

        let received = drain_outputs(&mut rx);
        assert_eq!(received.len(), 1);
        assert_eq!(received[0].get("id").and_then(|v| v.as_str()), Some("out"));
        assert_eq!(received[0].get("data"), Some(&serde_json::json!([1, 2, 3])));
    }

    /// Released structs must be rejected with an error instead of panicking
    /// inside arrow's import, which aborts the process across the cxx bridge.
    #[test]
    fn send_arrow_output_rejects_released_structs() {
        let (mut sender, _rx, _events) = testing_output_sender();
        let mut array = arrow::ffi::FFI_ArrowArray::empty();
        let mut schema = arrow::ffi::FFI_ArrowSchema::empty();

        let result = send_arrow(&mut sender, "out", &mut array, &mut schema);
        assert!(result.error.contains("released"), "{}", result.error);
    }

    /// The typical way to hit the abort: a call fails after consuming the
    /// structs (here an invalid output id), and the caller resends them.
    /// The contract is unchanged: the first call still consumes both
    /// structs; the resend now gets an error instead of aborting.
    #[test]
    fn send_arrow_output_resend_after_failed_call_is_an_error() {
        let (mut sender, _rx, _events) = testing_output_sender();
        let (mut array, mut schema) = exported_u8_array();

        let result = send_arrow(&mut sender, "bad id", &mut array, &mut schema);
        assert!(
            result.error.contains("invalid output id"),
            "{}",
            result.error
        );
        assert!(
            array.is_released(),
            "a failed call still consumes the array"
        );
        assert!(
            schema.release.is_none(),
            "a failed call still consumes the schema"
        );

        let result = send_arrow(&mut sender, "out", &mut array, &mut schema);
        assert!(result.error.contains("released"), "{}", result.error);
    }

    /// When only one struct is released, the live one is still consumed, so
    /// "consumed unless a pointer is null" holds on the rejection path too.
    #[test]
    fn send_arrow_output_consumes_the_live_struct_when_the_other_is_released() {
        let (mut sender, _rx, _events) = testing_output_sender();
        let (mut array, _schema) = exported_u8_array();
        let mut schema = arrow::ffi::FFI_ArrowSchema::empty();

        let result = send_arrow(&mut sender, "out", &mut array, &mut schema);
        assert!(result.error.contains("released"), "{}", result.error);
        assert!(array.is_released(), "the live array must still be consumed");
    }
}
