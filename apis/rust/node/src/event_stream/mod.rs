use std::{
    collections::{BTreeMap, BTreeSet, HashMap, VecDeque},
    path::PathBuf,
    pin::pin,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

use dora_message::{
    DataflowId,
    daemon_to_node::{DaemonCommunication, DaemonReply, DataMessage, NodeEvent},
    id::DataId,
    node_to_daemon::{DaemonRequest, Timestamped},
};
pub use event::{Event, StopCause};
use futures::{
    FutureExt, Stream,
    future::{Either, select},
};
use futures_timer::Delay;
use scheduler::{KeyedQueue, NON_INPUT_EVENT_QUEUE_SIZE, ParamKeyed, Scheduler};

use self::arrival_bound::ZenohPayload;
use self::thread::{EventItem, EventStreamThreadHandle};
use crate::{
    DaemonCommunicationWrapper, PatternError,
    daemon_connection::{
        DaemonChannel,
        node_integration_testing::{convert_arrow_input_to_json, convert_output_to_json},
    },
    node::{ZENOH_TEARDOWN_TIMEOUT, teardown_with_timeout},
};
use dora_core::{
    config::{Input, NodeId},
    uhlc,
};
use eyre::{Context, eyre};

pub(crate) use data_conversion::shared_data_to_arrow_array;
pub use scheduler::Scheduler as EventScheduler;

mod arrival_bound;
mod data_conversion;
mod event;
/// Drop notifications for the daemon's opaque extension table.
pub mod extensions;
/// Tracks input health (timeouts, liveness) for circuit-breaker recovery.
pub mod input_tracker;
/// Merged event streams combining internal and external event sources.
pub mod merged;
mod scheduler;
mod thread;

/// Hand one zenoh-delivered event to the shared ingress channel, counting it as
/// a drop if the channel is full. Returns whether the event was sent.
///
/// The callback runs on zenoh's tokio IO worker, where `blocking_send` would
/// panic, so the send is a `try_send` and a full channel means the payload is
/// gone. That loss used to be log-only, which made `drain_drop_counts()` read
/// zero while a node was losing every zero-copy message it could not keep up
/// with (#3282).
///
/// A *closed* channel is not counted: it means the receiver is gone, i.e.
/// ordinary shutdown, and counting it would have every node report phantom
/// drops as it tears down.
///
/// Split out of the callback so the accounting is unit-testable without a live
/// zenoh session.
fn send_or_count_ingress_drop(
    tx: &tokio::sync::mpsc::Sender<EventItem>,
    item: EventItem,
    input_id: &DataId,
    dropped: &AtomicU64,
) -> bool {
    use tokio::sync::mpsc::error::TrySendError;
    match tx.try_send(item) {
        Ok(()) => true,
        Err(TrySendError::Full(_)) => {
            // Rate-limit the log, but not on `drain_drop_counts()`: a formatted
            // `warn!` with a subscriber attached measures ~1.6 us against ~1.7 ns
            // for the counter, and this runs on zenoh's IO worker — the thread
            // delivering every input of this node — so logging per drop would
            // amplify the very backlog it reports. Earlier this fired only on the
            // first drop since a `drain_drop_counts()` swap reset the counter, but
            // the only production caller that drains is the record node (#3555):
            // every other node warned once at the first drop and then went silent
            // forever, however long it kept losing input.
            //
            // `fetch_add` returns the previous value; warn whenever the running
            // count is a power of two (1, 2, 4, 8, …). That is drain-independent,
            // so the message recurs while loss continues for a node that never
            // drains, yet only O(log N) times for N drops so the log cost stays
            // bounded. A node that *does* drain resets the counter each window,
            // restoring the once-per-drain-window cadence. The count itself is
            // never rate-limited — that is what the counter is for.
            let count = dropped.fetch_add(1, Ordering::Relaxed) + 1;
            if should_warn_drop(count) {
                tracing::warn!(
                    input = %input_id,
                    drops = count,
                    "event channel full; dropping zenoh input. Raise this input's \
                     queue_size — the ingress channel is sized from the sum of the \
                     node's input queue_sizes."
                );
            }
            false
        }
        Err(TrySendError::Closed(_)) => {
            // Normal shutdown: the receiver is gone, nothing to report.
            false
        }
    }
}

/// Hand one zenoh-delivered input to the shared ingress channel and, if it was
/// sent, add it to its input's arrival bound (see `arrival_bound`).
fn deliver_zenoh_input(
    tx: &tokio::sync::mpsc::Sender<EventItem>,
    bound: Option<&arrival_bound::ArrivalBound>,
    input_id: &DataId,
    metadata: dora_message::metadata::Metadata,
    data: arrow::array::ArrayData,
    dropped: &AtomicU64,
) {
    let (data, waiting) = match bound {
        Some(bound) => bound.wrap(data, &metadata),
        None => (ZenohPayload::Settled(data), None),
    };
    let item = EventItem::ZenohInput {
        id: input_id.clone(),
        metadata: Arc::new(metadata),
        data,
    };
    if send_or_count_ingress_drop(tx, item, input_id, dropped)
        && let (Some(bound), Some(waiting)) = (bound, waiting)
    {
        bound.admit(waiting);
    }
}

/// Whether a dropped event that brings the running drop count to `count`
/// should be logged.
///
/// Power-of-two cadence (1, 2, 4, 8, …): drain-independent so it recurs while a
/// node keeps losing input, but only O(log N) times for N drops so the log cost
/// stays bounded — on the zenoh IO worker (see `send_or_count_ingress_drop`)
/// and on the thread receiving events, where a full `drop_oldest` queue is the
/// steady state of a consumer slower than its producer.
pub(super) fn should_warn_drop(count: u64) -> bool {
    count.is_power_of_two()
}

/// Record an input's metadata parameters in a `write_events_to` recording, so
/// a replay hands them back to the node (`IncomingEvent::Input::metadata`).
///
/// Dora's internal framing keys only describe how this one delivery was
/// encoded, and the OpenTelemetry context belongs to the recorded run's trace,
/// so they are left out. A non-finite float has no JSON representation (it
/// would be written as `null`, which the replay loader rejects, making the
/// whole recording unloadable), so a parameter holding one is left out too.
///
/// Returns how many parameters were left out for holding a non-finite float.
fn insert_recorded_metadata(
    event_json: &mut serde_json::Map<String, serde_json::Value>,
    parameters: &dora_message::metadata::MetadataParameters,
) -> eyre::Result<u64> {
    use dora_message::metadata::{OPEN_TELEMETRY_CONTEXT, Parameter};

    if parameters.is_empty() {
        return Ok(0);
    }
    let mut parameters = parameters.clone();
    dora_message::metadata::strip_internal_parameters(&mut parameters);
    parameters.remove(OPEN_TELEMETRY_CONTEXT);
    let before = parameters.len();
    parameters.retain(|_, value| match value {
        Parameter::Float(f) => f.is_finite(),
        Parameter::ListFloat(list) => list.iter().all(|f| f.is_finite()),
        _ => true,
    });
    let non_finite = (before - parameters.len()) as u64;
    if !parameters.is_empty() {
        event_json.insert(
            "metadata".into(),
            serde_json::to_value(&parameters).context("failed to serialize input metadata")?,
        );
    }
    Ok(non_finite)
}

/// Asynchronous iterator over the incoming [`Event`]s destined for this node.
///
/// This struct [implements](#impl-Stream-for-EventStream) the [`Stream`] trait,
/// so you can use methods of the [`StreamExt`](futures::StreamExt) trait
/// on this struct. A common pattern is `while let Some(event) = event_stream.next().await`.
///
/// Nodes should iterate over this event stream and react to events that they are interested in.
/// Typically, the most important event type is [`Event::Input`].
/// You don't need to handle all events, it's fine to ignore events that are not relevant to your node.
///
/// The event stream will close itself after a [`Event::Stop`] was received.
/// A manual `break` on [`Event::Stop`] is typically not needed.
/// _(You probably do need to use a manual `break` on stop events when using the
/// [`StreamExt::merge`][`futures_concurrency::stream::StreamExt::merge`] implementation on
/// [`EventStream`] to combine the stream with an external one.)_
///
/// Once the event stream finished, nodes should exit.
/// Note that Dora kills nodes that don't exit quickly after a [`Event::Stop`] of type
/// [`StopCause::Manual`] was received.
pub struct EventStream {
    node_id: NodeId,
    // Drop order: Rust drops fields in declaration order (top to bottom).
    // receiver must drop FIRST so tx_clone.send() in subscriber threads
    // returns Err, causing threads to exit before JoinHandles are dropped.
    // Using `tokio::sync::mpsc::Receiver` — instead of `flume` — avoids the
    // AB-BA deadlock between flume 0.10's spinlock and pyo3's GIL-acquiring
    // waker when a Python coroutine polls this stream
    // (upstream dora-rs/dora#1603).
    receiver: tokio::sync::mpsc::Receiver<EventItem>,
    _thread_handle: EventStreamThreadHandle,
    /// Callback subscribers — kept alive for the lifetime of the
    /// EventStream. Dropping a subscriber undeclares it and stops further
    /// callbacks. The callbacks use `try_send` (never block), so undeclaring
    /// does not depend on `receiver` being dropped first. `EventStream::drop`
    /// explicitly tears these down under a deadline (see there); by the time
    /// this field drops it is already empty.
    _zenoh_subscribers: Vec<zenoh::pubsub::Subscriber<()>>,
    /// Per-input `@schema` subscribers (zenoh-ext AdvancedSubscriber) that prime
    /// the data subscribers' decoders. Kept alive like `_zenoh_subscribers`.
    _zenoh_schema_subscribers: Vec<zenoh_ext::AdvancedSubscriber<()>>,
    /// The `dora-startup-acker` thread (see [`spawn_startup_acker`]). Exits
    /// once the data subscribers — the only senders into its queue — are
    /// dropped; joined in `EventStream::drop` inside the bounded zenoh
    /// teardown, right after those subscribers are dropped.
    startup_acker: Option<std::thread::JoinHandle<()>>,
    close_channel: DaemonChannel,
    clock: Arc<uhlc::HLC>,
    scheduler: Scheduler,
    /// Per-input counters for events dropped at the shared zenoh ingress
    /// channel, before the scheduler ever sees them.
    ///
    /// The scheduler's own counters cover only what reached its per-input
    /// queues. A zero-copy payload arriving on the direct zenoh path is
    /// `try_send`-ed into one shared channel by a zenoh IO worker, and a full
    /// channel drops it there — a site the scheduler cannot observe and, being
    /// on another thread, cannot be given `&mut Scheduler` to report through.
    /// One `AtomicU64` per input keeps the callback lock-free; `drain_drop_counts`
    /// folds them in so callers see one number per input regardless of which
    /// transport the payload took (#3282).
    ingress_drops: HashMap<DataId, Arc<AtomicU64>>,
    write_events_to: Option<WriteEventsTo>,
    start_timestamp: uhlc::Timestamp,
    use_scheduler: bool,
    /// Set whenever an event is added to `scheduler`; cleared by `poll_next`
    /// once the scheduler has run dry. Lets the Stream path skip
    /// `Scheduler::next()` (O(#inputs) when empty) on every poll when nothing
    /// was ever buffered there.
    scheduler_maybe_nonempty: bool,
    /// Expected input types from YAML descriptor (for first-message validation).
    /// Each input is checked once; after the first message, the entry is removed.
    input_type_checks: HashMap<DataId, arrow_schema::DataType>,
    /// Events that were consumed by a pattern-aware helper
    /// (`recv_service_response`, `recv_action_result`) while searching
    /// for a correlation match. Drained first on the next `recv()` so
    /// the caller's main event loop never loses intermediate events
    /// (dora-rs/adora#148).
    ///
    /// Bounded via [`buffer_passthrough`](Self::buffer_passthrough): an event a
    /// correlated wait pulls out of the scheduler and stashes here still counts
    /// against a bound — `Event::Input`s against their input's `queue_size` /
    /// `queue_policy`, control events against a shared non-input cap — so the
    /// retention cannot grow without limit for a node that never reads its
    /// events, and per-input queue policy means the same thing whether or not a
    /// correlated receive touched the event (dora-rs/dora#3197).
    ///
    /// Parameter changes are not bounded but keyed: the buffer holds at most
    /// one change per key, and a key is never pending here and in the
    /// scheduler at the same time (see `add_event`).
    pending_passthrough: KeyedQueue<Event>,
    /// Nodes this stream has been told failed for good (`NodeFailed`, which the
    /// daemon sends only for a node it will not restart), with their error, and
    /// not restarted since (`NodeRestarted` removes the entry). Recorded as
    /// events are produced, so a pattern-aware wait on a failed server ends at
    /// once even when the caller's own loop already consumed the `NodeFailed`.
    failed_servers: BTreeMap<NodeId, String>,
    /// Servers whose `NodeRestarted` a pattern-aware wait read but did not
    /// report, because a reply queued behind it answered that wait. The next
    /// wait on the server reports the restart instead, so a request the old
    /// instance never answered fails fast rather than waiting out its timeout.
    /// Cleared once the caller's loop receives the `NodeRestarted` itself.
    unreported_restarts: BTreeSet<NodeId>,
    /// Set to true after an `Event::Stop` has been delivered. Zenoh
    /// subscriber threads hold clones of the event channel sender, so
    /// the daemon thread's sender drop alone is not enough to close
    /// the receiver — subsequent `recv_async`/`poll_next` would hang.
    /// Returning `None` here lets the caller exit and drops the
    /// `EventStream`, which signals subscriber shutdown.
    stop_received: bool,
    manual_stop: tokio::sync::watch::Receiver<bool>,
    /// Testing-mode shutdown flag shared with the in-process daemon thread.
    /// Set in [`Drop`] before `EventStreamDropped` so a scheduled `next_event`
    /// sleep cannot deadlock the close handshake (dora-rs/dora#2855).
    testing_shutdown: Option<Arc<AtomicBool>>,
}

/// Spawn the consumer half of the startup handshake: a thread that answers
/// every startup marker with an ack on the marked output's `@ack` topic.
///
/// The data callbacks `try_send` the input id of each received marker into
/// `ack_rx` (a zenoh callback must never `put` itself — it runs on zenoh's IO
/// worker); this thread publishes the corresponding ack, identifying this
/// (node, input) in the attachment. The producer switches the output from the
/// lossless daemon path to direct zenoh once all its required consumers acked.
///
/// The thread acks *every* marker for the stream's whole lifetime, so late
/// producers (dynamic nodes, restarts) get their acks whenever they run their
/// handshake. Note that the producer's markers are **not** unbounded: it stops
/// marking an output at its startup grace boundary and pins any still-un-acked
/// output to the daemon path for the rest of its run (dora-rs/dora#2891). So
/// acking promptly is what preserves the fast path — an ack-route race that
/// outlasts the producer's grace does not self-heal, and a dropped ack (the
/// bounded-queue `try_send` fallback below) costs that output direct zenoh for
/// the producer's whole run. The thread exits when the data subscribers (the
/// only senders) are dropped.
fn spawn_startup_acker(
    node_id: NodeId,
    ack_publishers: HashMap<DataId, zenoh::pubsub::Publisher<'static>>,
    mut ack_rx: tokio::sync::mpsc::Receiver<DataId>,
    clock: Arc<uhlc::HLC>,
) -> Option<std::thread::JoinHandle<()>> {
    use dora_message::metadata::Metadata;
    use zenoh::Wait;

    if ack_publishers.is_empty() {
        return None;
    }
    let handle = std::thread::Builder::new()
        .name("dora-startup-acker".into())
        .spawn(move || {
            while let Some(input_id) = ack_rx.blocking_recv() {
                let Some(publisher) = ack_publishers.get(&input_id) else {
                    continue;
                };
                let metadata = Metadata::startup_ack(
                    clock.new_timestamp(),
                    node_id.as_ref(),
                    input_id.as_ref(),
                );
                let attachment = match dora_message::encode(&metadata) {
                    Ok(bytes) => bytes,
                    Err(e) => {
                        tracing::debug!(input = %input_id, "failed to serialize startup ack ({e})");
                        continue;
                    }
                };
                if let Err(e) = publisher.put(&[][..]).attachment(&attachment[..]).wait() {
                    // Expected while the ack route is still coming up; the
                    // producer's next marker triggers a retry.
                    tracing::trace!(input = %input_id, "startup ack put failed ({e})");
                }
            }
        });
    match handle {
        Ok(handle) => Some(handle),
        Err(e) => {
            // Without acks the producers keep this node's inputs on the
            // reliable daemon path — correct, just without the fast path.
            tracing::warn!(
                "failed to spawn startup-acker thread ({e}); \
                 producers keep this node's inputs on the daemon path"
            );
            None
        }
    }
}

/// Open a fresh [`DaemonChannel`] to the daemon this node talks to.
///
/// `purpose` names the channel in the connection-error context (e.g. `"event
/// stream"`), so a failure points at which of the node's channels could not be
/// established.
fn connect_daemon_channel(
    daemon_communication: &DaemonCommunicationWrapper,
    node_id: &NodeId,
    purpose: &str,
) -> eyre::Result<DaemonChannel> {
    let channel = match daemon_communication {
        DaemonCommunicationWrapper::Standard(daemon_communication) => match daemon_communication {
            DaemonCommunication::Tcp { socket_addr } => DaemonChannel::new_tcp(*socket_addr)
                .wrap_err_with(|| format!("failed to connect {purpose} for node `{node_id}`"))?,
            DaemonCommunication::Interactive => DaemonChannel::Interactive(Default::default()),
        },
        DaemonCommunicationWrapper::Testing { channel, .. } => {
            DaemonChannel::IntegrationTestChannel(channel.clone())
        }
    };
    Ok(channel)
}

/// Capacity of a node's ingress event channel: the sum of its inputs'
/// `queue_size`s, at least 64.
///
/// `queue_size` is unvalidated, so the sum saturates and is clamped to the
/// `usize::MAX >> 3` limit above which tokio's `mpsc::channel` panics. The
/// channel allocates lazily, so a huge capacity costs nothing up front.
fn ingress_channel_capacity<'a>(inputs: impl Iterator<Item = &'a Input>) -> usize {
    const MAX_CHANNEL_CAPACITY: usize = usize::MAX >> 3;
    inputs
        .map(|c| {
            c.queue_size
                .unwrap_or(dora_message::config::DEFAULT_QUEUE_SIZE)
        })
        .fold(0, usize::saturating_add)
        .clamp(64, MAX_CHANNEL_CAPACITY)
}

impl EventStream {
    #[allow(clippy::too_many_arguments)]
    #[tracing::instrument(level = "trace", skip(clock, zenoh_session))]
    pub(crate) fn init(
        dataflow_id: DataflowId,
        node_id: &NodeId,
        daemon_communication: &DaemonCommunicationWrapper,
        input_config: BTreeMap<DataId, Input>,
        input_types: &BTreeMap<DataId, String>,
        clock: Arc<uhlc::HLC>,
        write_events_to: Option<PathBuf>,
        zenoh_session: Option<&zenoh::Session>,
    ) -> eyre::Result<Self> {
        let channel = connect_daemon_channel(daemon_communication, node_id, "event stream")?;

        let testing_shutdown = match daemon_communication {
            DaemonCommunicationWrapper::Testing { shutdown, .. } => Some(shutdown.clone()),
            _ => None,
        };

        let close_channel =
            connect_daemon_channel(daemon_communication, node_id, "event close channel")?;

        let queue_size_limit: HashMap<DataId, (usize, VecDeque<EventItem>)> = input_config
            .iter()
            .map(|(input, config)| {
                (
                    input.clone(),
                    (
                        config
                            .queue_size
                            .unwrap_or(dora_message::config::DEFAULT_QUEUE_SIZE),
                        VecDeque::new(),
                    ),
                )
            })
            .collect();

        // Control events (`Stop`, `InputClosed`, ...) live in a queue of their
        // own inside the scheduler, so this map holds input ids only. Registering
        // a `NON_INPUT_EVENT` entry here used to overwrite the `queue_size` of a
        // user input with that exact id — `dora.non_input_event` is a valid
        // `DataId` — and merged its data events with the control events
        // (dora-rs/dora#3632).

        let queue_policies: HashMap<DataId, dora_message::config::QueuePolicy> = input_config
            .iter()
            .filter_map(|(input, config)| config.queue_policy.map(|p| (input.clone(), p)))
            .collect();

        let scheduler = Scheduler::with_policies(queue_size_limit, queue_policies);

        let total_queue_capacity = ingress_channel_capacity(input_config.values());

        let write_events_to = match write_events_to {
            Some(path) => {
                if let Some(parent) = path.parent() {
                    std::fs::create_dir_all(parent).wrap_err_with(|| {
                        format!(
                            "failed to create parent directories for event output file `{}` for node `{}`",
                            path.display(),
                            node_id
                        )
                    })?;
                }

                let file = std::fs::File::create(&path).wrap_err_with(|| {
                    format!(
                        "failed to create event output file `{}` for node `{}`",
                        path.display(),
                        node_id
                    )
                })?;

                Some(WriteEventsTo {
                    node_id: node_id.clone(),
                    file,
                    events_buffer: Vec::new(),
                    observed_manual_stop: Default::default(),
                    poisoned: None,
                    non_finite_params_dropped: 0,
                })
            }
            None => None,
        };

        // Resolve input type URNs to Arrow DataTypes for first-message validation.
        let mut input_type_checks = HashMap::new();
        {
            let registry = dora_core::types::TypeRegistry::new();
            for (input_id, type_urn) in input_types {
                match registry.resolve_arrow_type(type_urn) {
                    Some(dt) => {
                        input_type_checks.insert(input_id.clone(), dt);
                    }
                    None => {
                        // Complex or custom types not resolvable to a simple Arrow DataType
                        if registry.resolve(type_urn).is_some() {
                            tracing::debug!(
                                input = %input_id,
                                "skipping type check for complex type \"{type_urn}\""
                            );
                        } else {
                            tracing::warn!(
                                input = %input_id,
                                "unknown input type URN \"{type_urn}\" — skipping type check"
                            );
                        }
                    }
                }
            }
        }

        Self::init_on_channel(
            dataflow_id,
            node_id,
            channel,
            close_channel,
            clock,
            scheduler,
            write_events_to,
            input_type_checks,
            total_queue_capacity,
            zenoh_session,
            &input_config,
            testing_shutdown,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn init_on_channel(
        dataflow_id: DataflowId,
        node_id: &NodeId,
        mut channel: DaemonChannel,
        mut close_channel: DaemonChannel,
        clock: Arc<uhlc::HLC>,
        scheduler: Scheduler,
        write_events_to: Option<WriteEventsTo>,
        input_type_checks: HashMap<DataId, arrow_schema::DataType>,
        channel_capacity: usize,
        zenoh_session: Option<&zenoh::Session>,
        input_config: &BTreeMap<DataId, Input>,
        testing_shutdown: Option<Arc<AtomicBool>>,
    ) -> eyre::Result<Self> {
        channel.register(dataflow_id, node_id.clone(), clock.new_timestamp())?;
        let (tx, rx) = tokio::sync::mpsc::channel(channel_capacity);

        let use_scheduler = match &channel {
            DaemonChannel::IntegrationTestChannel(_) => {
                // don't use the scheduler for integration tests because it leads to
                // non-deterministic event ordering
                false
            }
            _ => true,
        };

        // Declare zenoh subscribers for each input that has a source node.
        // We use callback subscribers so the zenoh IO thread delivers the
        // sample directly into the event channel without an intermediate
        // dora-side thread + recv_async wakeup. The `Subscriber<()>` handle
        // must be kept alive for the lifetime of the EventStream — we store
        // them in `_zenoh_subscribers` and drop them after `receiver`.
        let mut zenoh_subscribers = Vec::new();
        let mut zenoh_schema_subscribers = Vec::new();
        // Consumer half of the startup handshake: the data callbacks enqueue
        // the input id of every received startup marker here, and the
        // `dora-startup-acker` thread answers each with an ack on the output's
        // `@ack` topic (see `spawn_startup_acker`). Bounded and `try_send`-fed:
        // a full queue just delays the ack until the producer's next marker.
        let (ack_tx, ack_rx) = tokio::sync::mpsc::channel::<DataId>(256);
        let mut ack_publishers: HashMap<DataId, zenoh::pubsub::Publisher<'static>> = HashMap::new();
        // Populated per subscribed input below and moved into `EventStream`, so
        // `drain_drop_counts` can read what the zenoh IO workers recorded.
        let mut ingress_drops: HashMap<DataId, Arc<AtomicU64>> = HashMap::new();
        let stop_enqueued = Arc::new(std::sync::atomic::AtomicBool::new(false));
        if let Some(session) = zenoh_session {
            use zenoh::Wait;
            use zenoh::qos::CongestionControl;
            for (input_id, input) in input_config {
                let mapping = &input.mapping;
                if let dora_message::config::InputMapping::User(user_mapping) = mapping {
                    let source_node = &user_mapping.source;
                    let source_output = &user_mapping.output;
                    let topic = dora_core::topics::zenoh_output_publish_topic(
                        dataflow_id,
                        source_node,
                        source_output,
                    );
                    let key_expr = match zenoh::key_expr::KeyExpr::new(topic.clone()) {
                        Ok(k) => k.into_owned(),
                        Err(e) => {
                            tracing::warn!(input = %input_id, "invalid zenoh key ({e}), using daemon path");
                            continue;
                        }
                    };
                    // Ack publisher for this input, declared eagerly so its
                    // route wires while the node is parked in the barrier.
                    // `express` + `Drop` QoS: a lost ack is retried on the
                    // producer's next marker. On failure the producer's ack
                    // deadline keeps the output on the (correct) daemon path.
                    let ack_topic = dora_core::topics::zenoh_output_ack_topic(
                        dataflow_id,
                        source_node,
                        source_output,
                    );
                    match session
                        .declare_publisher(ack_topic)
                        .congestion_control(CongestionControl::Drop)
                        .express(true)
                        .wait()
                    {
                        Ok(publisher) => {
                            ack_publishers.insert(input_id.clone(), publisher);
                        }
                        Err(e) => {
                            tracing::warn!(
                                input = %input_id,
                                "failed to declare startup-ack publisher ({e}); \
                                 the producer keeps this input on the daemon path"
                            );
                        }
                    }
                    // Per-input persistent decoder for the schema-once path,
                    // shared between this data subscriber (which decodes batches
                    // in zenoh receipt order) and the `@schema` subscriber (which
                    // primes it from the cached/live schema). `Mutex` because the
                    // zenoh callbacks are `Fn`; uncontended in practice (each
                    // subscriber delivers its samples serially).
                    let decoder = std::sync::Arc::new(std::sync::Mutex::new(
                        crate::arrow_utils::ipc_encode::InputDecoder::new(),
                    ));
                    // Set if the `@schema` subscriber fails to declare: the
                    // schema plane is then dead for this input and only the
                    // producer's periodic in-band full-stream refresh can prime
                    // the decoder. The data callback surfaces a `FatalError` if
                    // the input stays undecodable past a grace window (see
                    // below), distinguishing a genuinely dead input from the
                    // transient "schema not arrived yet" drop.
                    let schema_plane_failed =
                        std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
                    // Start of the current run of undecodable schema-once
                    // batches while the schema plane is dead; cleared by any
                    // successful decode. Only touched when `schema_plane_failed`
                    // is set, so it costs nothing on the healthy path.
                    let first_undecodable =
                        std::sync::Arc::new(std::sync::Mutex::new(Option::<Instant>::None));
                    // The `@schema` subscriber primes `decoder`; its history query
                    // fetches the cached schema on join (late joiners), and
                    // `detect_late_publishers` covers a producer that starts later.
                    declare_schema_subscriber(
                        session,
                        dataflow_id,
                        source_node,
                        source_output,
                        input_id,
                        decoder.clone(),
                        tx.clone(),
                        schema_plane_failed.clone(),
                        &mut zenoh_schema_subscribers,
                    );

                    let ack_tx_cb = ack_tx.clone();
                    let tx_cb = tx.clone();
                    let input_id_cb = input_id.clone();
                    let ingress_drops_cb =
                        ingress_drops.entry(input_id.clone()).or_default().clone();
                    let arrival_bound = arrival_bound::ArrivalBound::for_input(
                        input_id.clone(),
                        input,
                        ingress_drops_cb.clone(),
                        stop_enqueued.clone(),
                    );
                    let decoder = decoder.clone();
                    let first_undecodable_cb = first_undecodable.clone();
                    let clock_cb = clock.clone();
                    let clock_warned = std::sync::atomic::AtomicBool::new(false);
                    let subscriber = session
                        .declare_subscriber(key_expr)
                        .callback(move |sample| {
                            // catch_unwind: a panic inside the callback would
                            // otherwise unwind through zenoh's IO worker, which
                            // is unsafe. Surface as FatalError so the node sees
                            // it and exits cleanly.
                            let result =
                                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                    use dora_message::metadata::Metadata;
                                    let metadata = match sample.attachment() {
                                        Some(att) => {
                                            match dora_message::decode::<Metadata>(&att.to_bytes())
                                            {
                                                // A version mismatch that still happens
                                                // to deserialize: reject with a clear
                                                // message rather than acting on data from
                                                // an incompatible wire format.
                                                Ok(m)
                                                    if m.metadata_version()
                                                        != Metadata::CURRENT_VERSION =>
                                                {
                                                    tracing::warn!(
                                                        "dropping zenoh sample: incompatible \
                                                     metadata wire version {} (this node \
                                                     speaks {})",
                                                        m.metadata_version(),
                                                        Metadata::CURRENT_VERSION
                                                    );
                                                    return;
                                                }
                                                Ok(m) => m,
                                                Err(e) => {
                                                    // A pre-1.0 peer (old ArrowTypeInfo
                                                    // sidecar layout) misaligns here; name
                                                    // the likely cause so the failure isn't
                                                    // a bare deserialization error.
                                                    tracing::warn!(
                                                        "zenoh metadata deserialization failed \
                                                     (possibly a peer using an incompatible \
                                                     wire format/version): {e}"
                                                    );
                                                    return;
                                                }
                                            }
                                        }
                                        None => {
                                            tracing::warn!(
                                                "zenoh sample missing metadata attachment"
                                            );
                                            return;
                                        }
                                    };
                                    // Startup marker: its arrival proves this input's
                                    // zenoh route carries data end-to-end. Answer with
                                    // an ack (via the acker thread — a zenoh callback
                                    // must not `put` itself) so the producer can switch
                                    // the output to the direct zenoh path, and stop — a
                                    // marker has no payload and must never reach the
                                    // (stateful) decoder or user code. A full ack queue
                                    // is fine: the producer's next marker retries.
                                    if metadata.is_startup_marker() {
                                        let _ = ack_tx_cb.try_send(input_id_cb.clone());
                                        return;
                                    }
                                    observe_input_timestamp(&clock_cb, &metadata, &clock_warned);
                                    let payload = sample.payload().clone();
                                    // Decode here (receipt order) so the per-input
                                    // persistent decoder stays in sync. This runs on
                                    // zenoh's IO worker: the aligned-SHM path is
                                    // zero-copy, but an under-aligned heap payload
                                    // copies its buffers on this thread (acceptable —
                                    // only small messages take the heap path).
                                    let mut decoder = decoder.lock().unwrap_or_else(|poison| {
                                        // A prior callback panicked mid-decode
                                        // (caught below), poisoning the lock and
                                        // leaving the decoder in an undefined
                                        // state. Reset it so the next batch is not
                                        // fed into a corrupt decoder.
                                        let mut guard = poison.into_inner();
                                        guard.reset();
                                        guard
                                    });
                                    let data =
                                        match decode_zenoh_sample(&mut decoder, &metadata, payload)
                                        {
                                            Ok(Some(data)) => data,
                                            // Schema-less batch we can't decode yet.
                                            // Normally transient: the priming schema
                                            // hasn't arrived (lossy data plane), so drop
                                            // and wait — the window is bounded by the
                                            // producer's periodic full-stream refresh,
                                            // which re-primes in-band. But if the
                                            // `@schema` subscriber failed to declare, the
                                            // schema plane is dead (a degraded zenoh
                                            // session) and only that refresh can save the
                                            // input — give it a grace window, then surface
                                            // a `FatalError` so the node exits loudly
                                            // rather than drop messages forever. Only
                                            // clear the flag once the error is actually
                                            // queued, so a momentarily-full channel can't
                                            // swallow the one-shot fatal signal forever; it
                                            // retries on the next undecodable batch. This
                                            // callback is the sole reader, so the
                                            // load-then-store is race-free. `Relaxed` is
                                            // sufficient: the flag is stored in
                                            // `declare_schema_subscriber` before the data
                                            // subscriber that drives this callback is even
                                            // declared, so that write happens-before any
                                            // read here.
                                            Ok(None) => {
                                                if schema_plane_failed
                                                    .load(std::sync::atomic::Ordering::Relaxed)
                                                {
                                                    let mut first = first_undecodable_cb
                                                        .lock()
                                                        .unwrap_or_else(|p| p.into_inner());
                                                    if first.is_none() {
                                                        tracing::warn!(
                                                            input = %input_id_cb,
                                                            "schema-once batch arrived unprimed \
                                                             while the `@schema` subscriber is \
                                                             not declared; dropping, waiting up \
                                                             to {}s for the producer's in-band \
                                                             full-stream refresh",
                                                            SCHEMA_PLANE_FATAL_GRACE.as_secs()
                                                        );
                                                    }
                                                    if schema_plane_fatal_due(
                                                        &mut first,
                                                        Instant::now(),
                                                    ) && tx_cb
                                                        .try_send(EventItem::FatalError(eyre!(
                                                            "input `{input_id_cb}`: the `@schema` \
                                                             subscriber failed to declare (a \
                                                             degraded zenoh session) and the \
                                                             input stayed undecodable for {}s \
                                                             despite the producer's periodic \
                                                             full-stream refresh — messages on \
                                                             this input are being dropped",
                                                            SCHEMA_PLANE_FATAL_GRACE.as_secs()
                                                        )))
                                                        .is_ok()
                                                    {
                                                        schema_plane_failed.store(
                                                            false,
                                                            std::sync::atomic::Ordering::Relaxed,
                                                        );
                                                    }
                                                }
                                                return;
                                            }
                                            Err(e) => {
                                                tracing::warn!(
                                                    input = %input_id_cb,
                                                    "zenoh payload decode failed: {e}"
                                                );
                                                return;
                                            }
                                        };
                                    drop(decoder);
                                    // A successful decode means the input is healthy
                                    // (in-band priming worked); reset the fatal grace
                                    // window. Only costs a lock when the schema plane
                                    // is actually dead.
                                    if schema_plane_failed
                                        .load(std::sync::atomic::Ordering::Relaxed)
                                    {
                                        *first_undecodable_cb
                                            .lock()
                                            .unwrap_or_else(|p| p.into_inner()) = None;
                                    }
                                    deliver_zenoh_input(
                                        &tx_cb,
                                        arrival_bound.as_ref(),
                                        &input_id_cb,
                                        metadata,
                                        data,
                                        &ingress_drops_cb,
                                    );
                                }));
                            if result.is_err() {
                                tracing::error!(
                                    input = %input_id_cb,
                                    "zenoh subscriber callback panicked"
                                );
                                let _ = tx_cb.try_send(EventItem::FatalError(eyre!(
                                    "zenoh subscriber callback for input `{input_id_cb}` panicked"
                                )));
                            }
                        })
                        .wait();
                    match subscriber {
                        Ok(s) => {
                            tracing::debug!(input = %input_id, %topic, "zenoh subscriber declared (callback)");
                            zenoh_subscribers.push(s);
                        }
                        Err(e) => {
                            // No zenoh subscriber for this input: no marker can
                            // ever arrive, so this node never acks it and the
                            // producer keeps the output on the reliable daemon
                            // path — the input is served via daemon events.
                            tracing::warn!(
                                input = %input_id,
                                "failed to declare zenoh subscriber ({e}), using daemon path"
                            );
                        }
                    }
                }
            }
        }

        // Consumer half of the startup handshake: from here on, every startup
        // marker received by a data callback above is answered with an ack.
        // Nothing blocks and nothing can fail init: a route that never
        // delivers a marker simply never gets acked, and the producer keeps
        // that output on the lossless daemon path (see `StartupHandshake` on
        // the producer side). The acker runs for the stream's whole lifetime
        // so late producers (dynamic nodes, restarts) get acks too.
        drop(ack_tx); // the callbacks hold the only remaining senders
        let startup_acker =
            spawn_startup_acker(node_id.clone(), ack_publishers, ack_rx, clock.clone());

        let reply = channel
            .request(&Timestamped {
                inner: DaemonRequest::Subscribe,
                timestamp: clock.new_timestamp(),
            })
            .map_err(|e| eyre!(e))
            .wrap_err("failed to create subscription with dora-daemon")?;

        match reply {
            DaemonReply::Result(Ok(())) => {}
            DaemonReply::Result(Err(err)) => {
                eyre::bail!("subscribe failed: {err}")
            }
            other => eyre::bail!("unexpected subscribe reply: {other:?}"),
        }

        close_channel.register(dataflow_id, node_id.clone(), clock.new_timestamp())?;

        let (manual_stop_tx, manual_stop) = tokio::sync::watch::channel(false);
        let thread_handle = thread::init(
            node_id.clone(),
            tx,
            channel,
            clock.clone(),
            stop_enqueued,
            manual_stop_tx,
        )?;

        Ok(EventStream {
            node_id: node_id.clone(),
            receiver: rx,
            _thread_handle: thread_handle,
            _zenoh_subscribers: zenoh_subscribers,
            _zenoh_schema_subscribers: zenoh_schema_subscribers,
            startup_acker,
            close_channel,
            start_timestamp: clock.new_timestamp(),
            clock,
            scheduler,
            ingress_drops,
            write_events_to,
            use_scheduler,
            scheduler_maybe_nonempty: false,
            input_type_checks,
            pending_passthrough: KeyedQueue::default(),
            failed_servers: BTreeMap::new(),
            unreported_restarts: BTreeSet::new(),
            stop_received: false,
            manual_stop,
            testing_shutdown,
        })
    }

    /// Wait for an explicit [`StopCause::Manual`] without consuming events.
    /// The future can be used independently of this
    /// stream, for example to cancel work while input admission is paused.
    /// Closure of all inputs or loss of the daemon connection does not wake it.
    #[doc(hidden)]
    pub fn manual_stop(&self) -> impl Future<Output = ()> + Send + 'static + use<> {
        let mut stop = self.manual_stop.clone();
        let recording = self.write_events_to.as_ref().map(|log| {
            (
                log.observed_manual_stop.clone(),
                self.clock.clone(),
                self.start_timestamp,
            )
        });
        async move {
            if stop.wait_for(|stopped| *stopped).await.is_err() {
                return std::future::pending().await;
            }
            if let Some((observed, clock, start)) = recording {
                observed.get_or_init(|| control_event_json(&clock, &start, "Stop", None));
            }
        }
    }

    /// Synchronously waits for the next event.
    ///
    /// Blocks the thread until the next event arrives.
    /// Returns [`None`] once the event stream is closed.
    ///
    /// For an asynchronous variant of this method see [`recv_async`][Self::recv_async].
    ///
    /// ## Event Reordering
    ///
    /// This method uses an [`EventScheduler`] internally to **reorder events**. This means that the
    /// events might be returned in a different order than they occurred. For details, check the
    /// documentation of the [`EventScheduler`] struct.
    ///
    /// Pending parameter changes are coalesced per key: this method returns one
    /// [`Event::ParamUpdate`] or [`Event::ParamDeleted`] per changed key, with the newest change.
    /// Each key that had a pending change when [`Event::Stop`] arrived is returned before `Stop`.
    /// See the [`EventScheduler`] documentation for the order of these events.
    ///
    /// If you want to receive the events in their original chronological order, use the
    /// asynchronous [`StreamExt::next`](futures::StreamExt::next) method instead ([`EventStream`] implements the
    /// [`Stream`] trait).
    ///
    /// The canonical node loop drains this stream until it closes, reacting to
    /// the events the node cares about (typically [`Event::Input`]) and ignoring
    /// the rest:
    ///
    /// ```no_run
    /// use dora_node_api::{DoraNode, Event};
    ///
    /// let (_node, mut events) = DoraNode::init_from_env()?;
    ///
    /// while let Some(event) = events.recv() {
    ///     match event {
    ///         Event::Input { id, metadata: _, data } => {
    ///             // react to the input `id`, reading the Arrow `data`
    ///             println!("received input `{id}` with {} element(s)", data.len());
    ///         }
    ///         Event::Stop(_) => break,
    ///         _ => {}
    ///     }
    /// }
    /// # Ok::<(), eyre::Report>(())
    /// ```
    pub fn recv(&mut self) -> Option<Event> {
        // A synchronous receive can't yield to tokio, so it must not spend the
        // calling task's coop budget: inside a task that never yields, the
        // receiver reports `Pending` after 128 receives with events still
        // queued, and this `block_on` spins forever. Same for `recv_timeout`
        // and `try_recv`.
        futures::executor::block_on(tokio::task::unconstrained(self.recv_async()))
    }

    /// Receives the next incoming [`Event`] synchronously with a timeout.
    ///
    /// Blocks the thread until the next event arrives or the timeout is reached.
    /// Returns a [`Event::Error`] if no event was received within the given duration.
    ///
    /// Returns [`None`] once the event stream is closed.
    ///
    /// For an asynchronous variant of this method see [`recv_async_timeout`][Self::recv_async_timeout].
    ///
    /// ## Event Reordering
    ///
    /// This method uses an [`EventScheduler`] internally to **reorder events**. This means that the
    /// events might be returned in a different order than they occurred. For details, check the
    /// documentation of the [`EventScheduler`] struct.
    ///
    /// Pending parameter changes are coalesced per key: this method returns one
    /// [`Event::ParamUpdate`] or [`Event::ParamDeleted`] per changed key, with the newest change.
    /// Each key that had a pending change when [`Event::Stop`] arrived is returned before `Stop`.
    /// See the [`EventScheduler`] documentation for the order of these events.
    ///
    /// If you want to receive the events in their original chronological order, use the
    /// asynchronous [`StreamExt::next`](futures::StreamExt::next) method instead ([`EventStream`] implements the
    /// [`Stream`] trait).
    pub fn recv_timeout(&mut self, dur: Duration) -> Option<Event> {
        futures::executor::block_on(tokio::task::unconstrained(self.recv_async_timeout(dur)))
    }

    /// Receives the next incoming [`Event`] asynchronously, using an [`EventScheduler`] for fairness.
    ///
    /// Returns [`None`] once the event stream is closed.
    ///
    /// ## Event Reordering
    ///
    /// This method uses an [`EventScheduler`] internally to **reorder events**. This means that the
    /// events might be returned in a different order than they occurred. For details, check the
    /// documentation of the [`EventScheduler`] struct.
    ///
    /// Pending parameter changes are coalesced per key: this method returns one
    /// [`Event::ParamUpdate`] or [`Event::ParamDeleted`] per changed key, with the newest change.
    /// Each key that had a pending change when [`Event::Stop`] arrived is returned before `Stop`.
    /// See the [`EventScheduler`] documentation for the order of these events.
    ///
    /// If you want to receive the events in their original chronological order, use the
    /// [`StreamExt::next`](futures::StreamExt::next) method with a custom timeout future instead
    /// ([`EventStream`] implements the [`Stream`] trait).
    pub async fn recv_async(&mut self) -> Option<Event> {
        // Drain any events that were stashed by pattern-aware helpers
        // (`recv_service_response`, `recv_action_result`) while they
        // were waiting for a specific correlation. These must be
        // returned to the caller before we poll the underlying
        // scheduler, so the caller's main event loop never loses
        // events that arrived during a helper wait (dora-rs/adora#148).
        if let Some(event) = self.pop_passthrough() {
            return Some(event);
        }
        self.recv_from_stream().await
    }

    /// Take the next event stashed in `pending_passthrough`, after absorbing
    /// the ready events (see [`absorb_ready_events`](Self::absorb_ready_events))
    /// so a waiting `flush: true` chunk discards stale buffered ones first.
    /// Shared by `recv_async` and `poll_next` so both drain identically.
    fn pop_passthrough(&mut self) -> Option<Event> {
        if !self.pending_passthrough.is_empty() {
            self.absorb_ready_events();
        }
        let event = self.pending_passthrough.pop_first_ready(|_| true);
        if let Some(Event::NodeRestarted { id }) = &event {
            self.unreported_restarts.remove(id);
        }
        event
    }

    /// Move the events already waiting in `receiver` into the scheduler without
    /// blocking, as `recv_from_stream` would on its next call.
    ///
    /// `recv_async` hands out `pending_passthrough` before it reads the
    /// receiver, so a `flush: true` chunk still in the channel would otherwise
    /// reach `add_event` (and its `flush_passthrough`) only after the stale
    /// buffered chunks it should discard were already delivered
    /// (dora-rs/dora#3834). Only the scheduler path has flush semantics, and
    /// after `Stop` nothing new is read from the receiver.
    fn absorb_ready_events(&mut self) {
        if !self.use_scheduler || self.stop_received {
            return;
        }
        while let Ok(event) = self.receiver.try_recv() {
            self.add_event(event);
        }
    }

    /// Receive the next event straight from the scheduler/receiver,
    /// **without** draining `pending_passthrough` first.
    ///
    /// The pattern-aware wait loop ([`wait_for_correlation`](Self::wait_for_correlation))
    /// buffers every non-matching event into `pending_passthrough` itself. If
    /// it pumped the stream through [`recv_async`](Self::recv_async), that
    /// drain would immediately hand the just-buffered event straight back, the
    /// classifier would re-buffer it, and the loop would spin on the same event
    /// forever — never reading the awaited response off the receiver — until it
    /// hit its deadline and wrongly reported a timeout (while pinning a CPU
    /// core). Reading through this bypass keeps the buffered events reserved for
    /// the caller's own `recv`/`recv_async` while the wait loop makes real
    /// progress.
    async fn recv_from_stream(&mut self) -> Option<Event> {
        // Close the stream after a Stop event: the daemon thread has
        // already dropped its sender, but zenoh subscriber threads
        // hold clones that would otherwise keep `receiver` open.
        if self.stop_received {
            // The scheduler gives `Stop` (a NON_INPUT_EVENT) strict priority
            // over buffered inputs (`scheduler::next`), so inputs enqueued
            // before Stop can still be queued when Stop is delivered. Drain
            // those buffered *inputs* before closing instead of dropping them
            // silently. Trailing non-input control events (a second Stop /
            // AllInputsClosed / InputClosed / Reload) are discarded rather than
            // re-delivered after Stop — the contract is "nothing after Stop
            // except the inputs that were already queued". Do NOT pull new
            // events from `receiver`; the dataflow is stopping, and on the
            // non-scheduler path returning `None` closes the stream against
            // zenoh-held senders.
            return self.pop_scheduled(true);
        }
        let event = if !self.use_scheduler {
            self.recv_settled()
                .await
                .inspect(|item| self.record_or_poison(item))
                .map(Self::convert_event_item)
        } else {
            // Block for the first event while the scheduler is empty, then drain
            // the rest non-blocking. The old code re-checked `is_empty()` on
            // every iteration; `Scheduler::is_empty()` scans every input queue
            // (O(#inputs)), so draining K events cost O(K·#inputs).
            //
            // `add_event` usually pushes, but it can also *drop* the event
            // without retaining it (e.g. `queue_size: 0` -> `DropIncoming`), so
            // we must keep blocking while the scheduler is still empty rather
            // than assume a single `recv` made it non-empty — otherwise a
            // dropped-only event would fall through to `scheduler.next() ==
            // None` and be misread as a closed stream. This preserves the
            // previous "block until a retained event arrives" behavior while
            // checking `is_empty()` only twice in the common case instead of
            // once per drained event.
            //
            // The scheduler can also hold only messages whose payloads a newer
            // arrival released after the drain. That arrival is still on its
            // way through the channel, so go back to waiting for it.
            let mut closed = false;
            loop {
                while !closed && self.scheduler.is_empty() {
                    match self.receiver.recv().await {
                        Some(event) => self.add_event(event),
                        None => closed = true,
                    }
                }
                while let Ok(event) = self.receiver.try_recv() {
                    self.add_event(event);
                }
                if let Some(event) = self.next_settled() {
                    break Some(Self::convert_event_item(event));
                }
                if closed {
                    break None;
                }
            }
        };

        if let Some(ref event) = event {
            self.note_produced_event(event);
        }
        event
    }

    /// Pop the next event buffered in the scheduler, converted and
    /// post-processed. With `inputs_only` (the post-`Stop` drain, see
    /// `recv_from_stream`), control events are discarded instead of returned.
    fn pop_scheduled(&mut self, inputs_only: bool) -> Option<Event> {
        if !self.use_scheduler {
            return None;
        }
        while let Some(item) = self.next_settled() {
            if inputs_only
                && !matches!(
                    &item,
                    EventItem::NodeEvent {
                        event: NodeEvent::Input { .. },
                        ..
                    } | EventItem::ZenohInput { .. }
                )
            {
                continue;
            }
            // Route through the shared post-process helper, exactly like the
            // other receive paths, so the one-shot first-message type check
            // still runs. The paths must stay in lockstep
            // (dora-rs/adora#172, #174).
            let event = Self::convert_event_item(item);
            self.note_produced_event(&event);
            return Some(event);
        }
        None
    }

    /// Post-process an event just produced by `recv_async` / `poll_next`: run
    /// the one-shot, first-message input type check and update the
    /// stop-tracking flag and `failed_servers`. Shared by both receive paths
    /// so they cannot drift — the two paths must stay in lockstep
    /// (dora-rs/adora#172, #174).
    fn note_produced_event(&mut self, event: &Event) {
        // First-message type validation: check once per input, then remove.
        // `contains_key` short-circuits cheaply once the check is consumed, so
        // steady-state topic messages pay a single map lookup after the check
        // is consumed. The check is consumed on the first *non-`Null`* message
        // (see the `Null` note below), so an input that only ever carries
        // `Null` (an annotated timer, an empty-payload stream) keeps re-running
        // this cheap, allocation-free inspection each message rather than a
        // single lookup — the deliberate cost of not disabling validation on a
        // `Null` first message.
        //
        // Skip the check (and keep it armed) when the message carries pattern
        // metadata (`request_id`, `goal_id`, or `goal_status`) — the input is
        // polymorphic by pattern design and a single declared type cannot cover
        // all variants (dora-rs/adora#150). The membership test runs before the
        // pattern predicate so the common consumed-check path avoids the
        // parameter lookups, and before `remove` so an armed pattern input's
        // stored `DataType` is never cloned.
        if let Event::Input { id, metadata, data } = event
            && self.input_type_checks.contains_key(id)
            && !crate::node::carries_pattern_correlation(&metadata.parameters)
        {
            let raw = dora_arrow_convert::internal::array_ref(data);
            let actual = raw.data_type();
            // A `Null` first message (timer ticks, empty/metadata-only
            // payloads) carries no type to validate. Skip it *without*
            // consuming the one-shot check, so the first genuinely-typed
            // message on this input is still validated instead of silently
            // escaping the check. The check is consumed (`remove`) only once
            // a non-`Null` payload has actually been inspected.
            if *actual != arrow_schema::DataType::Null
                && let Some(expected) = self.input_type_checks.remove(id)
                && *actual != expected
            {
                tracing::warn!(
                    input = %id,
                    expected = ?expected,
                    actual = ?actual,
                    "input type mismatch on first message"
                );
            }
        }

        match event {
            Event::Stop(_) => self.stop_received = true,
            Event::NodeFailed {
                source_node_id,
                error,
                ..
            } => {
                self.failed_servers
                    .insert(source_node_id.clone(), error.clone());
            }
            Event::NodeRestarted { id } => {
                self.failed_servers.remove(id);
            }
            _ => {}
        }
    }

    /// Check if there are any buffered events in the scheduler, the
    /// receiver, or the passthrough buffer used by pattern-aware helpers.
    pub fn is_empty(&self) -> bool {
        self.pending_passthrough.is_empty() && self.scheduler.is_empty() && self.receiver.is_empty()
    }

    /// Returns and resets the accumulated drop counts per input ID.
    ///
    /// When inputs overflow their queue limits, events are discarded to keep memory bounded. For
    /// `drop_oldest` inputs the cap is `queue_size` (clamped to at least 1); an overflow normally
    /// evicts the oldest queued event, but correlated service/action messages and the `Stop` event
    /// are preserved where possible, so the evicted event may instead be a newer one (or the
    /// incoming event itself). For `backpressure` inputs the hard safety cap is
    /// `max(10 × queue_size, 100)`.
    /// This method returns a map from input ID to the number of messages dropped
    /// since the last call.
    /// Drops are reported per input across every loss site — the scheduler's
    /// per-input eviction, the arrival bound on zenoh inputs waiting in the
    /// node, and the shared ingress channel overflowing — so a caller does
    /// not have to know which transport a payload took to learn it was lost
    /// (#3282).
    ///
    /// Parameter changes are never dropped: pending changes of one key are coalesced into one
    /// event (see [`EventScheduler`]), and this is not counted as a drop.
    pub fn drain_drop_counts(&mut self) -> HashMap<DataId, u64> {
        let mut counts = self.scheduler.drain_drop_counts();
        for (id, dropped) in &self.ingress_drops {
            // Load before swapping: a node polling this every `recv()` pays a
            // read-modify-write per input otherwise, and the counter is zero on
            // every healthy call.
            if dropped.load(Ordering::Relaxed) > 0 {
                let n = dropped.swap(0, Ordering::Relaxed);
                *counts.entry(id.clone()).or_insert(0) += n;
            }
        }
        counts
    }

    fn add_event(&mut self, event: EventItem) {
        self.record_or_poison(&event);
        if let Some(id) = scheduler::flush_target(&event) {
            self.flush_passthrough(id);
        }
        // A key has at most one pending change, in the scheduler or in
        // `pending_passthrough`. When the passthrough buffer holds the key,
        // the newer change replaces it there and keeps its position, as in
        // the scheduler (see `EventScheduler`).
        if event
            .param_key()
            .is_some_and(|key| self.pending_passthrough.has_param(key))
        {
            self.pending_passthrough
                .push(Self::convert_event_item(event));
            return;
        }
        self.scheduler.add_event(event);
        self.scheduler_maybe_nonempty = true;
    }

    /// The next event in the scheduler, skipping zenoh inputs that their
    /// arrival bound released while they were queued.
    fn next_settled(&mut self) -> Option<EventItem> {
        loop {
            if let Some(item) = self.scheduler.next()?.settle() {
                return Some(item);
            }
        }
    }

    /// The next event off the ingress channel, skipping zenoh inputs that
    /// their arrival bound released. `None` once the channel is closed.
    async fn recv_settled(&mut self) -> Option<EventItem> {
        loop {
            if let Some(item) = self.receiver.recv().await?.settle() {
                return Some(item);
            }
        }
    }

    /// [`recv_settled`](Self::recv_settled) for the `Stream` path.
    fn poll_recv_settled(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<EventItem>> {
        loop {
            match self.receiver.poll_recv(cx) {
                std::task::Poll::Ready(Some(item)) => {
                    if let Some(item) = item.settle() {
                        return std::task::Poll::Ready(Some(item));
                    }
                }
                other => return other,
            }
        }
    }

    /// Record `event` to the optional `write_events_to` log. Every event taken
    /// off `receiver` must pass through here exactly once, whichever receive
    /// path takes it: `add_event` for the scheduler paths, directly for the
    /// ones that bypass the scheduler (`poll_next`, the non-scheduler branch
    /// of `recv_from_stream`).
    fn record_or_poison(&mut self, event: &EventItem) {
        // Event recording is observability-only (writes to the optional
        // `write_events_to` log). A write failure must not panic the event
        // loop — drop the log line and continue scheduling.
        if let Err(err) = self.record_event(event) {
            tracing::warn!(
                node = %self.node_id,
                "failed to record event to write_events_to log: {err:?}"
            );
            // Mark the recording poisoned so consumers can detect events
            // are missing from the final JSON. `write_out()` surfaces this
            // as a top-level `recording_status` field (#1857).
            if let Some(write_events_to) = self.write_events_to.as_mut() {
                let time_offset_secs = self
                    .clock
                    .new_timestamp()
                    .get_diff_duration(&self.start_timestamp)
                    .as_secs_f64();
                write_events_to.mark_poisoned(&err, time_offset_secs);
            }
        }
    }

    fn record_event(&mut self, event: &EventItem) -> eyre::Result<()> {
        if let Some(write_events_to) = &mut self.write_events_to {
            let event_json = match event {
                EventItem::NodeEvent { event, .. } => match event {
                    NodeEvent::Stop => Some(
                        write_events_to
                            .observed_manual_stop
                            .get()
                            .cloned()
                            .unwrap_or_else(|| {
                                control_event_json(&self.clock, &self.start_timestamp, "Stop", None)
                            }),
                    ),
                    // Not representable in the replay format (`IncomingEvent`
                    // has no such variants): recording `InputRecovered` or
                    // `NodeRestarted` made the whole `clean` recording fail to
                    // load with "unknown variant".
                    NodeEvent::Reload { .. }
                    | NodeEvent::InputRecovered { .. }
                    | NodeEvent::NodeRestarted { .. } => None,
                    NodeEvent::Input { id, metadata, data } => {
                        let mut event_json = convert_output_to_json(
                            id,
                            metadata,
                            data,
                            self.start_timestamp,
                            false,
                        )?;
                        event_json.insert("type".into(), "Input".into());
                        write_events_to.note_non_finite_params(insert_recorded_metadata(
                            &mut event_json,
                            &metadata.parameters,
                        )?);
                        Some(event_json.into())
                    }
                    NodeEvent::InputClosed { id } => Some(control_event_json(
                        &self.clock,
                        &self.start_timestamp,
                        "InputClosed",
                        Some(id.to_string()),
                    )),
                    NodeEvent::AllInputsClosed => Some(control_event_json(
                        &self.clock,
                        &self.start_timestamp,
                        "AllInputsClosed",
                        None,
                    )),
                    _ => None,
                },
                // Zenoh-delivered inputs surface to the user as `Event::Input`
                // exactly like the daemon-path `NodeEvent::Input` above, but
                // bypass the daemon, so neither this recorder nor the daemon
                // would otherwise capture them — silently dropping inputs from
                // the `write_events_to` recording. Record them here too.
                // A released payload never reaches the node, so isn't recorded.
                EventItem::ZenohInput { id, metadata, data } => match data.data() {
                    None => None,
                    Some(data) => {
                        let array = arrow::array::make_array(data);
                        let mut event_json = convert_arrow_input_to_json(
                            id,
                            metadata,
                            array,
                            self.start_timestamp,
                            false,
                        )?;
                        event_json.insert("type".into(), "Input".into());
                        write_events_to.note_non_finite_params(insert_recorded_metadata(
                            &mut event_json,
                            &metadata.parameters,
                        )?);
                        Some(event_json.into())
                    }
                },
                _ => None,
            };
            if let Some(event_json) = event_json {
                write_events_to.events_buffer.push(event_json);
            }
        }
        Ok(())
    }

    /// Receives the next buffered [`Event`] (if any) without blocking, using an
    /// [`EventScheduler`] for fairness.
    ///
    /// Returns [`TryRecvError::Empty`] if no event is available right now.
    /// Returns [`TryRecvError::Closed`] once the event stream is closed.
    ///
    /// This method never blocks and is safe to use in asynchronous contexts.
    ///
    /// ## Event Reordering
    ///
    /// This method uses an [`EventScheduler`] internally to **reorder events**. This means that the
    /// events might be returned in a different order than they occurred. For details, check the
    /// documentation of the [`EventScheduler`] struct.
    ///
    /// Pending parameter changes are coalesced per key: this method returns one
    /// [`Event::ParamUpdate`] or [`Event::ParamDeleted`] per changed key, with the newest change.
    /// Each key that had a pending change when [`Event::Stop`] arrived is returned before `Stop`.
    /// See the [`EventScheduler`] documentation for the order of these events.
    ///
    /// If you want to receive the events in their original chronological order, use the
    /// [`StreamExt::next`](futures::StreamExt::next) method with a custom timeout future instead
    /// ([`EventStream`] implements the [`Stream`] trait).
    pub fn try_recv(&mut self) -> Result<Event, TryRecvError> {
        match tokio::task::unconstrained(self.recv_async()).now_or_never() {
            Some(Some(event)) => Ok(event),
            Some(None) => Err(TryRecvError::Closed),
            None => Err(TryRecvError::Empty),
        }
    }

    /// Receives all buffered [`Event`]s without blocking, using an [`EventScheduler`] for fairness.
    ///
    /// Return `Some(Vec::new())` if no events are ready.
    /// Returns [`None`] once the event stream is closed and no events are buffered anymore.
    ///
    /// This method never blocks and is safe to use in asynchronous contexts.
    ///
    /// This method is equivalent to repeatedly calling [`try_recv`][Self::try_recv]. See its docs
    /// for details on event reordering and on parameter changes.
    pub fn drain(&mut self) -> Option<Vec<Event>> {
        let mut events = Vec::new();
        loop {
            match self.try_recv() {
                Ok(event) => events.push(event),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Closed) => {
                    if events.is_empty() {
                        return None;
                    } else {
                        break;
                    }
                }
            }
        }
        Some(events)
    }

    /// Receives the next incoming [`Event`] asynchronously with a timeout.
    ///
    /// Returns a [`Event::Error`] if no event was received within the given duration.
    ///
    /// Returns [`None`] once the event stream is closed.
    ///
    /// ## Event Reordering
    ///
    /// This method uses an [`EventScheduler`] internally to **reorder events**. This means that the
    /// events might be returned in a different order than they occurred. For details, check the
    /// documentation of the [`EventScheduler`] struct.
    ///
    /// Pending parameter changes are coalesced per key: this method returns one
    /// [`Event::ParamUpdate`] or [`Event::ParamDeleted`] per changed key, with the newest change.
    /// Each key that had a pending change when [`Event::Stop`] arrived is returned before `Stop`.
    /// See the [`EventScheduler`] documentation for the order of these events.
    ///
    /// If you want to receive the events in their original chronological order, use the
    /// [`StreamExt::next`](futures::StreamExt::next) method with a custom timeout future instead
    /// ([`EventStream`] implements the [`Stream`] trait).
    pub async fn recv_async_timeout(&mut self, dur: Duration) -> Option<Event> {
        match select(Delay::new(dur), pin!(self.recv_async())).await {
            Either::Left((_elapsed, _)) => Some(Self::convert_event_item(EventItem::TimeoutError(
                eyre!("Receiver timed out"),
            ))),
            Either::Right((event, _)) => event,
        }
    }

    /// Waits for a service response carrying `request_id` in its metadata.
    ///
    /// Drives the event loop internally and returns the matching
    /// [`Event::Input`] as soon as it arrives. Non-matching events are
    /// buffered and replayed on the next call to `recv()` / `recv_async()`,
    /// so your main event loop does not lose intermediate events.
    /// Buffered parameter changes stay coalesced per key, as described in the
    /// [`EventScheduler`] documentation: a newer change of a buffered key
    /// replaces the buffered change, and the buffer never drops them.
    ///
    /// Terminal conditions return a [`PatternError`]:
    ///
    /// - `Timeout` — `timeout` elapsed before any matching response arrived.
    /// - `ServerRestarted(expected_server)` — the expected server node
    ///   restarted, which means its in-flight `request_id` correlation
    ///   was orphaned. The caller should retry against the new instance.
    ///   A reply already queued when the restart is seen is still returned
    ///   instead, so a request the server answered before it restarted is
    ///   not resent; the next wait on that server then reports the restart,
    ///   unless the caller's own loop has received the `NodeRestarted` first.
    /// - `StreamEnded` — the event stream closed (dataflow stopping)
    ///   before a response arrived. The terminal `Stop` event is still
    ///   returned to the caller's next `recv()`.
    /// - `StreamError` — an upstream error event surfaced during the wait,
    ///   or the expected server node failed (exited with an error and will
    ///   not be restarted), so no reply can arrive. The server's
    ///   [`Event::NodeFailed`] is still returned to the caller's next
    ///   `recv()`, and later waits on the same server fail the same way
    ///   until it restarts. `NodeFailed` is delivered only by the
    ///   client's own daemon, so this covers a server on the same machine; a
    ///   remote server's failure still ends the wait only at `timeout`. A
    ///   reply already queued when the failure is seen is still returned, but
    ///   one still in flight on the zenoh data plane when the daemon's
    ///   `NodeFailed` arrives reaches the caller's loop as a plain input.
    ///
    /// A response that was already queued when the dataflow began stopping is
    /// still returned as `Ok`. The wait may have read the `Stop` while looking
    /// for it, so after an `Ok` too, the caller's next `recv()` can return
    /// `Stop`; check it before sending another request.
    ///
    /// # Example
    ///
    /// ```no_run
    /// # async fn run() -> eyre::Result<()> {
    /// use dora_node_api::{DoraNode, Event, MetadataParameters, PatternError};
    /// use dora_core::config::{DataId, NodeId};
    /// use std::time::Duration;
    ///
    /// let (mut node, mut events) = DoraNode::init_from_env()?;
    /// let server = NodeId::from("service_server".to_owned());
    ///
    /// // `send_service_request` returns the id this response is matched against.
    /// let request_id = node.send_service_request(
    ///     DataId::from("request".to_owned()),
    ///     MetadataParameters::default(),
    ///     vec![1u8, 2, 3],
    /// )?;
    ///
    /// match events
    ///     .recv_service_response(&request_id, &server, Duration::from_secs(5))
    ///     .await
    /// {
    ///     Ok(Event::Input { data, .. }) => { let _ = data; /* handle the response */ }
    ///     Err(PatternError::Timeout) => { /* no response in time; take a fallback path */ }
    ///     Err(PatternError::ServerRestarted(_)) => { /* retry against the new instance */ }
    ///     Err(e) => return Err(e.into()),
    ///     _ => {}
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub async fn recv_service_response(
        &mut self,
        request_id: &str,
        expected_server: &NodeId,
        timeout: Duration,
    ) -> Result<Event, PatternError> {
        self.wait_for_correlation(
            timeout,
            expected_server,
            |event, request_id| match event {
                Event::Input { metadata, .. } => {
                    dora_message::metadata::get_string_param(
                        &metadata.parameters,
                        dora_message::metadata::REQUEST_ID,
                    ) == Some(request_id)
                }
                _ => false,
            },
            request_id,
        )
        .await
    }

    /// Waits for a terminal action result (`goal_status` ∈
    /// {`succeeded`, `aborted`, `canceled`}) with a matching `goal_id`.
    ///
    /// Semantics mirror [`recv_service_response`](Self::recv_service_response)
    /// but match on `goal_id` + a terminal `goal_status` instead of
    /// `request_id`. Intermediate feedback events (matching `goal_id`
    /// without a terminal `goal_status`) are stashed for the caller's
    /// main loop — use `recv()` separately if you need to observe them.
    ///
    /// There is no `send_goal` helper: the client puts a fresh
    /// [`GOAL_ID`](crate::GOAL_ID) into the goal's metadata itself (from
    /// [`DoraNode::new_goal_id`](crate::DoraNode::new_goal_id)) and sends it
    /// with [`send_output`](crate::DoraNode::send_output). The server echoes
    /// that `goal_id` on every feedback and result output, and tags the result
    /// with a terminal [`GOAL_STATUS`](crate::GOAL_STATUS). A goal sent with
    /// `request_id` instead of `goal_id` never matches and ends in
    /// [`PatternError::Timeout`].
    ///
    /// # Example
    ///
    /// ```no_run
    /// # async fn run() -> eyre::Result<()> {
    /// use dora_node_api::{
    ///     DoraNode, Event, GOAL_ID, GOAL_STATUS, GOAL_STATUS_ABORTED, GOAL_STATUS_CANCELED,
    ///     GOAL_STATUS_SUCCEEDED, MetadataParameters, Parameter, PatternError,
    /// };
    /// use dora_core::config::{DataId, NodeId};
    /// use std::time::Duration;
    ///
    /// let (mut node, mut events) = DoraNode::init_from_env()?;
    /// let server = NodeId::from("action_server".to_owned());
    ///
    /// // Tag the goal with a fresh `goal_id`; the result is matched against it.
    /// let goal_id = DoraNode::new_goal_id();
    /// let mut params = MetadataParameters::default();
    /// params.insert(GOAL_ID.to_string(), Parameter::String(goal_id.clone()));
    /// node.send_output(DataId::from("goal".to_owned()), params, vec![10u32])?;
    ///
    /// match events
    ///     .recv_action_result(&goal_id, &server, Duration::from_secs(30))
    ///     .await
    /// {
    ///     Ok(Event::Input { metadata, .. }) => {
    ///         match dora_node_api::get_string_param(&metadata.parameters, GOAL_STATUS) {
    ///             Some(GOAL_STATUS_SUCCEEDED) => { /* use the result data */ }
    ///             Some(GOAL_STATUS_ABORTED) => { /* the server gave up on the goal */ }
    ///             Some(GOAL_STATUS_CANCELED) => { /* the goal was canceled */ }
    ///             _ => unreachable!("only a terminal status ends the wait"),
    ///         }
    ///     }
    ///     Err(PatternError::Timeout) => { /* no result in time */ }
    ///     Err(PatternError::ServerRestarted(_)) => { /* resend the goal to the new instance */ }
    ///     Err(e) => return Err(e.into()),
    ///     _ => {}
    /// }
    ///
    /// // Feedback for this goal that arrived during the wait was kept for the
    /// // main loop: it comes back from the next `recv()`.
    /// # Ok(())
    /// # }
    /// ```
    pub async fn recv_action_result(
        &mut self,
        goal_id: &str,
        expected_server: &NodeId,
        timeout: Duration,
    ) -> Result<Event, PatternError> {
        self.wait_for_correlation(
            timeout,
            expected_server,
            |event, goal_id| match event {
                Event::Input { metadata, .. } => {
                    let matches_goal = dora_message::metadata::get_string_param(
                        &metadata.parameters,
                        dora_message::metadata::GOAL_ID,
                    ) == Some(goal_id);
                    if !matches_goal {
                        return false;
                    }
                    matches!(
                        dora_message::metadata::get_string_param(
                            &metadata.parameters,
                            dora_message::metadata::GOAL_STATUS,
                        ),
                        Some(dora_message::metadata::GOAL_STATUS_SUCCEEDED)
                            | Some(dora_message::metadata::GOAL_STATUS_ABORTED)
                            | Some(dora_message::metadata::GOAL_STATUS_CANCELED)
                    )
                }
                _ => false,
            },
            goal_id,
        )
        .await
    }

    /// Stash an event that a pattern-aware wait consumed while searching for a
    /// correlation match, so the caller's own event loop can still see it on
    /// the next `recv()` / `recv_async()` / `next()`.
    ///
    /// The buffer escapes the scheduler's per-input `queue_size` /
    /// `queue_policy` — an event that moves scheduler → passthrough left that
    /// policy behind and, before dora-rs/dora#3197, was retained without limit
    /// until someone read it. A node that lets pattern-aware waits own the
    /// stream and never reads events itself has no drain, so a high-rate input
    /// it never correlates for (or a flapping upstream spamming control events)
    /// grew unbounded where the scheduler would have dropped oldest. We re-apply
    /// a bound here (see [`enforce_passthrough_bound`](Self::enforce_passthrough_bound))
    /// so the retention stays bounded and per-input policy means the same thing
    /// whether or not a correlated receive touched the event.
    ///
    /// Parameter changes are keyed instead, as in the scheduler: a change of a
    /// key that is already buffered replaces the buffered change in place, so
    /// the buffer holds at most one change per key. They are never dropped and
    /// do not count against the control-event bound.
    fn buffer_passthrough(&mut self, event: Event) {
        if event.param_key().is_some() {
            self.pending_passthrough.push(event);
            return;
        }
        let (bucket, cap) = match &event {
            Event::Input { id, .. } => {
                let id = id.clone();
                let cap = self.scheduler.effective_cap_for(&id);
                (PassthroughBucket::Input(id), cap)
            }
            // Control events (`Reload`, a non-expected-server `NodeRestarted`,
            // …) share one cap, mirroring the scheduler's single
            // `NON_INPUT_EVENT` queue. `Stop` is exempt from eviction below.
            _ => (PassthroughBucket::NonInput, NON_INPUT_EVENT_QUEUE_SIZE),
        };
        self.pending_passthrough.push(event);
        self.enforce_passthrough_bound(&bucket, cap);
    }

    /// Apply a `flush: true` chunk for input `id` to `pending_passthrough` too.
    ///
    /// The scheduler flushes only its own queue, but a pattern-aware wait may
    /// already have moved older chunks of `id` from there into this buffer, and
    /// `recv()` drains the buffer first — so without this the node would see
    /// chunks the flush would have discarded had no correlated wait touched
    /// them. Correlated events are kept, as in the scheduler's flush
    /// (dora-rs/adora#146, dora-rs/dora#3834).
    fn flush_passthrough(&mut self, id: &DataId) {
        use dora_message::metadata::carries_pattern_correlation;

        let before = self.pending_passthrough.events().len();
        self.pending_passthrough.retain_events(|event| match event {
            Event::Input {
                id: eid, metadata, ..
            } => eid != id || carries_pattern_correlation(&metadata.parameters),
            _ => true,
        });
        let drained = before - self.pending_passthrough.events().len();
        if drained > 0 {
            tracing::debug!(
                "Flushed {drained} buffered passthrough event(s) for input `{id}` (flush signal)"
            );
        }
    }

    /// Enforce `bucket`'s bound over the buffered passthrough events belonging
    /// to it, mirroring `Scheduler::select_eviction`: sacrifice the oldest
    /// ordinary (non-correlated) event first so service responses and action
    /// results survive; only when every buffered event in the bucket is
    /// correlated do we drop the oldest correlated one, loudly — the same
    /// request/response-contract-breaking last resort the scheduler logs
    /// (dora-rs/adora#145, dora-rs/dora#3197). `Stop` is never dropped, matching
    /// the scheduler's `is_stop`.
    ///
    /// `buffer_passthrough` calls this after every push, so the buffer is over
    /// capacity by at most one and a single eviction restores the bound.
    fn enforce_passthrough_bound(&mut self, bucket: &PassthroughBucket, cap: usize) {
        use dora_message::metadata::carries_pattern_correlation;

        let in_bucket = |event: &Event| match (bucket, event) {
            (PassthroughBucket::Input(id), Event::Input { id: eid, .. }) => eid == id,
            (PassthroughBucket::Input(_), _) => false,
            // Non-input bucket: every non-input event counts (no correlation
            // concept applies); `Stop` is handled as eviction-immune below.
            // Parameter changes are not in `events()`, so they never count.
            (PassthroughBucket::NonInput, event) => !matches!(event, Event::Input { .. }),
        };
        let correlated = |event: &Event| {
            matches!(event, Event::Input { metadata, .. }
                if carries_pattern_correlation(&metadata.parameters))
        };
        // Droppable: in this bucket and not the eviction-immune `Stop` (matching
        // the scheduler's `is_stop`).
        let droppable = |event: &Event| in_bucket(event) && !matches!(event, Event::Stop(_));

        if self
            .pending_passthrough
            .events()
            .filter(|e| in_bucket(e))
            .count()
            <= cap
        {
            return;
        }

        // Mirror `Scheduler::select_eviction`: sacrifice the oldest ordinary
        // event first (`RemoveAt` / `DropIncoming`); only when the whole bucket
        // is correlated drop the oldest correlated one, loudly
        // (`DropCorrelatedLoud`).
        let evict_at = self
            .pending_passthrough
            .events()
            .position(|e| droppable(e) && !correlated(e))
            .or_else(|| self.pending_passthrough.events().position(droppable));
        // `None`: only a `Stop` in the bucket (at most one) — nothing to drop.
        let Some(evicted) = evict_at.and_then(|i| self.pending_passthrough.remove_event(i)) else {
            return;
        };

        let drops = match bucket {
            PassthroughBucket::Input(id) => self.scheduler.record_drop(id),
            PassthroughBucket::NonInput => self.scheduler.record_non_input_drop(),
        };
        // Ordinary drops log on the scheduler's power-of-two cadence.
        match &evicted {
            Event::Input { id, metadata, .. }
                if carries_pattern_correlation(&metadata.parameters) =>
            {
                scheduler::log_correlation_drop_params(id, &metadata.parameters);
            }
            _ if !should_warn_drop(drops) => {}
            Event::Input { id, .. } => {
                tracing::warn!(
                    input = %id,
                    drops,
                    "discarding buffered input due to queue size limit"
                );
            }
            _ => {
                tracing::warn!(
                    drops,
                    "discarding buffered control event due to passthrough buffer limit"
                );
            }
        }
    }

    /// Core loop for the pattern-aware helpers. Waits up to `timeout`
    /// for an event that satisfies `is_match(event, needle)`. Buffers
    /// every non-matching event so the caller's main event loop can
    /// still see them via `recv()`.
    async fn wait_for_correlation<F>(
        &mut self,
        timeout: Duration,
        expected_server: &NodeId,
        is_match: F,
        needle: &str,
    ) -> Result<Event, PatternError>
    where
        F: Fn(&Event, &str) -> bool,
    {
        // A previous pattern-aware wait may already have buffered the event
        // we are now looking for. With pipelined requests, the response to
        // `req-2` can arrive — and be classified non-matching, so buffered
        // into `pending_passthrough` — *during* the wait for `req-1`. The loop
        // below pumps `recv_from_stream`, which never reads
        // `pending_passthrough`, so without this scan that already-buffered
        // response would be invisible and the wait would wrongly time out.
        // Extract a buffered match in place (preserving the order of the
        // remaining events for the caller's own `recv()`/`recv_async()`).
        //
        // Only a `Match` is pulled from the buffer: a buffered `Stop` is
        // already handled by the `stop_received` short-circuit in
        // `recv_from_stream`, and a buffered `NodeRestarted` was reported to
        // the caller when it was first seen, so it is left for the caller's
        // own event loop rather than re-surfaced here.
        let buffered_match = self
            .pending_passthrough
            .events()
            .position(|event| is_match(event, needle));
        if let Some(event) =
            buffered_match.and_then(|pos| self.pending_passthrough.remove_event(pos))
        {
            return Ok(event);
        }
        // A server failure is permanent, and the stream delivers its
        // `NodeFailed` only once — possibly to the caller's own loop or an
        // earlier wait — so check what has already been seen. A reply the
        // server sent before failing may still be queued, though.
        if let Some(error) = self.failed_servers.get(expected_server) {
            let message = server_failed_message(expected_server, error);
            return self
                .take_queued_match(|event| is_match(event, needle))
                .ok_or(PatternError::StreamError(message));
        }
        // An earlier wait read this server's restart but returned a reply
        // queued behind it instead; report the restart now (see the restart
        // arm below), once.
        if self.unreported_restarts.remove(expected_server) {
            return Err(PatternError::ServerRestarted(expected_server.to_string()));
        }

        // Compute the wait deadline, clamping a `timeout` so large that the
        // addition would overflow the monotonic clock, so a caller passing e.g.
        // `Duration::MAX` (a natural way to say "wait effectively forever") gets
        // the longest representable wait instead of aborting the process. See
        // `representable_wait_deadline`.
        let deadline = representable_wait_deadline(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            if remaining.is_zero() {
                return Err(PatternError::Timeout);
            }
            // Pump the stream via `recv_from_stream`, NOT `recv_async`: the
            // latter drains `pending_passthrough` first, which would re-hand us
            // the very events we buffer below and livelock the loop (see
            // `recv_from_stream`'s docs).
            let event = match select(Delay::new(remaining), pin!(self.recv_from_stream())).await {
                Either::Left((_elapsed, _)) => return Err(PatternError::Timeout),
                // A `Stop` does not end the wait by itself: the scheduler hands
                // it out ahead of any input queued with it, so the reply may
                // still be waiting behind it. Once `Stop` is read,
                // `recv_from_stream` drains only the inputs already queued and
                // then returns `None`, which ends the wait here.
                Either::Right((None, _)) => return Err(PatternError::StreamEnded),
                Either::Right((Some(e), _)) => e,
            };

            match classify_correlation_event(&event, expected_server, |e| is_match(e, needle)) {
                CorrelationOutcome::Match => return Ok(event),
                CorrelationOutcome::ServerRestarted => {
                    self.buffer_passthrough(event);
                    // As for `NodeFailed` below: a reply the server sent just
                    // before it crashed and was restarted can still be queued
                    // behind the `NodeRestarted`. Return it rather than tell
                    // the caller to resend a request already answered. The
                    // restart is then reported by the next wait on this server.
                    let Some(reply) = self.take_queued_match(|event| is_match(event, needle))
                    else {
                        return Err(PatternError::ServerRestarted(expected_server.to_string()));
                    };
                    self.unreported_restarts.insert(expected_server.clone());
                    return Ok(reply);
                }
                CorrelationOutcome::ServerFailed(message) => {
                    self.buffer_passthrough(event);
                    // The scheduler serves control events ahead of queued
                    // inputs, so a reply the server sent just before failing
                    // can still be waiting behind its `NodeFailed`.
                    return self
                        .take_queued_match(|event| is_match(event, needle))
                        .ok_or(PatternError::StreamError(message));
                }
                CorrelationOutcome::StreamError => {
                    if let Event::Error(err) = event {
                        return Err(PatternError::StreamError(err));
                    }
                    unreachable!("StreamError only returned for Event::Error");
                }
                CorrelationOutcome::Passthrough => {
                    self.buffer_passthrough(event);
                }
            }
        }
    }
}

impl EventStream {
    /// Without blocking, read every event already queued for this node and
    /// return the first one matching `is_match`; the others are buffered for
    /// the caller's own loop, in order, as the wait loop does.
    ///
    /// Used when the expected server is known to have failed: no new reply can
    /// arrive, but one sent before the failure may be queued behind the
    /// `NodeFailed`, which the scheduler serves first. Only the scheduler path
    /// reorders; without it events arrive in send order, so the reply would
    /// already have been read.
    fn take_queued_match(&mut self, is_match: impl Fn(&Event) -> bool) -> Option<Event> {
        if !self.use_scheduler {
            return None;
        }
        self.absorb_ready_events();
        // Once a `Stop` has been read — before this call or by this drain —
        // keep to the post-`Stop` contract: only already-queued inputs may
        // follow it, so trailing control events are discarded, exactly as
        // `recv_from_stream` does.
        while let Some(event) = self.pop_scheduled(self.stop_received) {
            if is_match(&event) {
                return Some(event);
            }
            self.buffer_passthrough(event);
        }
        None
    }
}

/// Compute the wait deadline `now + timeout`, clamping a `timeout` so large that
/// the addition would overflow the monotonic clock by halving it until the sum
/// is representable. Reads the clock exactly once, so the `now` used to validate
/// the clamp is the same `now` the deadline is built from.
///
/// The pattern-wait helpers ([`EventStream::recv_service_response`],
/// [`EventStream::recv_action_result`]) take a caller-supplied [`Duration`] and
/// wait until this deadline. A very large value — e.g. `Duration::MAX`, a
/// natural way to express "wait effectively forever" — would otherwise panic
/// (`overflow when adding duration to instant`) and abort the process. Clamping
/// yields the longest representable deadline instead. The C++ binding's
/// `clamp_pattern_timeout` guards the identical computation on the FFI side;
/// this covers the Rust-native callers.
fn representable_wait_deadline(timeout: Duration) -> Instant {
    let now = Instant::now();
    let mut timeout = timeout;
    while !timeout.is_zero() && now.checked_add(timeout).is_none() {
        timeout /= 2;
    }
    now + timeout
}

/// Build the JSON for a "control" event that carries only a type tag, an
/// optional input/node id, and the elapsed time offset since the node started.
///
/// Shared by the `Stop` / `InputClosed` / `AllInputsClosed` arms of
/// [`EventStream::record_event`], which differ only in
/// the `"type"` string and whether an `"id"` field is present. A free function
/// (rather than a `&self` method) so it can take the `clock` and
/// `start_timestamp` fields by reference while `record_event` holds a mutable
/// borrow of the sibling `write_events_to` field.
fn control_event_json(
    clock: &uhlc::HLC,
    start_timestamp: &uhlc::Timestamp,
    ty: &str,
    id: Option<String>,
) -> serde_json::Value {
    let time_offset = clock.new_timestamp().get_diff_duration(start_timestamp);
    // Build the map explicitly (rather than via `json!`) so the key order
    // matches the previous per-arm literals byte-for-byte under serde_json's
    // `preserve_order`: `type`, then the optional `id`, then `time_offset_secs`.
    let mut event_json = serde_json::Map::new();
    event_json.insert("type".to_owned(), ty.into());
    if let Some(id) = id {
        event_json.insert("id".to_owned(), serde_json::Value::String(id));
    }
    event_json.insert(
        "time_offset_secs".to_owned(),
        time_offset.as_secs_f64().into(),
    );
    serde_json::Value::Object(event_json)
}

/// Outcome of classifying a single event during a pattern-aware wait.
/// Separated from `wait_for_correlation` so the decision logic can be
/// unit-tested without a live `EventStream`.
#[derive(Debug, PartialEq, Eq)]
enum CorrelationOutcome {
    /// The event satisfies the caller's predicate — return it.
    Match,
    /// `Event::NodeRestarted { id }` where `id == expected_server`.
    ServerRestarted,
    /// `Event::NodeFailed { source_node_id }` where `source_node_id ==
    /// expected_server`: the server exited with an error and the daemon will
    /// not restart it, so the correlated reply can never arrive.
    ServerFailed(String),
    /// `Event::Error(_)` — the stream surfaced an error.
    StreamError,
    /// Unrelated event, or a `Stop` (see `wait_for_correlation`) — buffer it
    /// and keep waiting.
    Passthrough,
}

fn classify_correlation_event<F>(
    event: &Event,
    expected_server: &NodeId,
    is_match: F,
) -> CorrelationOutcome
where
    F: Fn(&Event) -> bool,
{
    if is_match(event) {
        return CorrelationOutcome::Match;
    }
    match event {
        Event::NodeRestarted { id } if id == expected_server => CorrelationOutcome::ServerRestarted,
        Event::NodeFailed {
            source_node_id,
            error,
            ..
        } if source_node_id == expected_server => {
            CorrelationOutcome::ServerFailed(server_failed_message(expected_server, error))
        }
        Event::Error(_) => CorrelationOutcome::StreamError,
        _ => CorrelationOutcome::Passthrough,
    }
}

/// The [`PatternError::StreamError`] message for a wait whose expected server
/// failed.
fn server_failed_message(server: &NodeId, error: &str) -> String {
    format!("server `{server}` failed: {error}")
}

/// Which bound a buffered passthrough event counts against.
enum PassthroughBucket {
    /// An `Event::Input`, bounded by its input's effective `queue_size`.
    Input(DataId),
    /// Any non-input control event other than a parameter change, bounded —
    /// like the scheduler's single `NON_INPUT_EVENT` queue — by
    /// [`NON_INPUT_EVENT_QUEUE_SIZE`](scheduler::NON_INPUT_EVENT_QUEUE_SIZE).
    NonInput,
}

impl ParamKeyed for Event {
    fn param_key(&self) -> Option<&str> {
        match self {
            Event::ParamUpdate { key, .. } | Event::ParamDeleted { key } => Some(key),
            _ => None,
        }
    }
}

impl EventStream {
    fn convert_event_item(item: EventItem) -> Event {
        match item {
            EventItem::NodeEvent { event } => match event {
                NodeEvent::Stop => Event::Stop(event::StopCause::Manual),
                NodeEvent::Reload { operator_id } => Event::Reload { operator_id },
                NodeEvent::InputClosed { id } => Event::InputClosed { id },
                NodeEvent::InputRecovered { id } => Event::InputRecovered { id },
                NodeEvent::NodeRestarted { id } => Event::NodeRestarted { id },
                NodeEvent::Input { id, metadata, data } => {
                    let result = shared_data_to_arrow_array(data.as_ref());
                    match result {
                        Ok(data) => {
                            let mut metadata = Arc::unwrap_or_clone(metadata);
                            dora_message::metadata::strip_internal_parameters(
                                &mut metadata.parameters,
                            );
                            Event::Input {
                                id,
                                metadata,
                                data: dora_arrow_convert::internal::from_array_ref(data),
                            }
                        }
                        Err(err) => Event::Error(format!("{err:?}")),
                    }
                }
                NodeEvent::AllInputsClosed => Event::Stop(event::StopCause::AllInputsClosed),
                NodeEvent::ParamUpdate { key, value_json } => {
                    match serde_json::from_slice(&value_json) {
                        Ok(value) => Event::ParamUpdate { key, value },
                        Err(err) => Event::Error(format!(
                            "failed to deserialize ParamUpdate value for `{key}`: {err}"
                        )),
                    }
                }
                NodeEvent::ParamDeleted { key } => Event::ParamDeleted { key },
                NodeEvent::NodeFailed {
                    affected_input_ids,
                    error,
                    source_node_id,
                } => Event::NodeFailed {
                    affected_input_ids,
                    error,
                    source_node_id,
                },
                other => {
                    tracing::warn!("ignoring unrecognized NodeEvent variant: {other:?}");
                    Event::Error(format!("unrecognized node event: {other:?}"))
                }
            },

            EventItem::ZenohInput { id, metadata, data } => {
                let mut metadata = Arc::unwrap_or_clone(metadata);
                dora_message::metadata::strip_internal_parameters(&mut metadata.parameters);
                Event::Input {
                    id,
                    metadata,
                    // Already decoded in the subscriber callback (receipt order).
                    data: dora_arrow_convert::internal::from_array_data(data.into_settled_data()),
                }
            }

            EventItem::FatalError(err) => {
                Event::Error(format!("fatal event stream error: {err:?}"))
            }
            EventItem::TimeoutError(err) => {
                Event::Error(format!("Timeout event stream error: {err:?}"))
            }
        }
    }
}

/// No event is available right now or the event stream has been closed.
#[derive(Debug)]
pub enum TryRecvError {
    /// No new event is available right now.
    Empty,
    /// The event stream has been closed.
    Closed,
}

/// Newtype that owns a Zenoh [`ZBytes`](zenoh::bytes::ZBytes) payload so it can
/// back an Arrow `Buffer` via `Buffer::from_custom_allocation`. Keeping the
/// `ZBytes` alive keeps the underlying SHM mapping (or heap buffer) valid for
/// the lifetime of the zero-copy Arrow buffer.
///
/// `ZBytes` is `Send + Sync` on its own, so this type is too (as Arrow's
/// `Allocation` requires); no `unsafe impl` is needed, and the compiler keeps
/// checking it if zenoh ever changes.
#[allow(dead_code)] // field kept alive to own the zenoh buffer
struct ZBytesAllocation(zenoh::bytes::ZBytes);
impl std::panic::RefUnwindSafe for ZBytesAllocation {}

/// Wrap a zenoh payload as an Arrow `Buffer` — aliasing a zenoh SHM mapping
/// (zero-copy), owning the materialized `Vec` for a multi-slice payload, and
/// copying any other borrowed payload.
///
/// A borrowed non-SHM payload is a heap `put` decoded from a single receive
/// batch, so it points into one of zenoh's pooled batch buffers, shared with
/// other messages; aliasing it would keep that whole buffer out of the pool
/// for as long as the decoded input is retained. The copy is bounded by the
/// batch size (a larger payload is fragmented, reassembled from several
/// slices and so arrives as `Cow::Owned`), and `Buffer::from` aligns it so
/// `align_for_decode` does not copy again.
fn zenoh_payload_to_buffer(payload: zenoh::bytes::ZBytes) -> arrow::buffer::Buffer {
    use std::ptr::NonNull;
    let copy = payload.as_shm().is_none();
    match payload.to_bytes() {
        std::borrow::Cow::Borrowed(slice) if copy => arrow::buffer::Buffer::from(slice),
        std::borrow::Cow::Borrowed(slice) => {
            let ptr =
                NonNull::new(slice.as_ptr() as *mut u8).expect("zenoh SHM payload ptr is null");
            let len = slice.len();
            // SAFETY: `ptr` points into the SHM region owned by `payload`;
            // moving `payload` into the Arc keeps the region mapped for the
            // lifetime of the Buffer.
            unsafe {
                arrow::buffer::Buffer::from_custom_allocation(
                    ptr,
                    len,
                    Arc::new(ZBytesAllocation(payload)),
                )
            }
        }
        std::borrow::Cow::Owned(vec) => arrow::buffer::Buffer::from_vec(vec),
    }
}

/// Copy an `@schema` sample's payload into a buffer the decoder can retain.
///
/// Unlike [`zenoh_payload_to_buffer`], this never borrows, not even an SHM
/// payload: the decoder keeps schemas for as long as the input lives (up to
/// its retained-set size), so a view would pin the sample's backing memory
/// for that long, for a payload of a few hundred bytes. `prime_in_band`
/// copies for the same reason.
fn schema_sample_to_buffer(payload: &zenoh::bytes::ZBytes) -> arrow::buffer::Buffer {
    arrow::buffer::Buffer::from_vec(payload.to_bytes().into_owned())
}

/// The `@schema` subscriber callback's work: install the schema carried by
/// `payload` into `decoder`, keyed by the hash of its bytes.
fn prime_from_schema_sample(
    decoder: &mut crate::arrow_utils::ipc_encode::InputDecoder,
    payload: &zenoh::bytes::ZBytes,
) -> eyre::Result<()> {
    let buffer = schema_sample_to_buffer(payload);
    let hash = crate::node::fnv1a(buffer.as_slice());
    decoder.set_schema_raw(hash, buffer)
}

/// Declare the `@schema` AdvancedSubscriber for an input: its callback primes
/// `decoder` from the schema published on the output's schema subtopic. The
/// history query fetches the cached schema on join; `detect_late_publishers`
/// re-queries a producer that appears after this subscriber.
///
/// On failure, `schema_plane_failed` is set so the data subscriber surfaces a
/// `FatalError` if the input stays undecodable past
/// [`SCHEMA_PLANE_FATAL_GRACE`]: a failed declare means a degraded zenoh
/// session, so exit loudly rather than limp along on the in-band full-stream
/// refresh alone — but give that refresh (which fully heals the input) its
/// chance first instead of killing a node that would recover within seconds.
/// It never blocks the data subscriber.
#[allow(clippy::too_many_arguments)]
fn declare_schema_subscriber(
    session: &zenoh::Session,
    dataflow_id: DataflowId,
    source_node: &NodeId,
    source_output: &DataId,
    input_id: &DataId,
    decoder: Arc<std::sync::Mutex<crate::arrow_utils::ipc_encode::InputDecoder>>,
    tx: tokio::sync::mpsc::Sender<EventItem>,
    schema_plane_failed: Arc<std::sync::atomic::AtomicBool>,
    out: &mut Vec<zenoh_ext::AdvancedSubscriber<()>>,
) {
    use zenoh::Wait;
    use zenoh_ext::{AdvancedSubscriberBuilderExt, HistoryConfig};

    let topic =
        dora_core::topics::zenoh_output_schema_topic(dataflow_id, source_node, source_output);
    let key = match zenoh::key_expr::KeyExpr::new(topic) {
        Ok(k) => k.into_owned(),
        Err(e) => {
            tracing::warn!(input = %input_id, "invalid @schema zenoh key ({e}); schema-once disabled for this input");
            schema_plane_failed.store(true, std::sync::atomic::Ordering::Relaxed);
            return;
        }
    };
    let input_id_cb = input_id.clone();
    let sub = session
        .declare_subscriber(key)
        .history(HistoryConfig::default().detect_late_publishers())
        .callback(move |sample| {
            // catch_unwind: a panic must not unwind through zenoh's IO worker.
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let mut decoder = decoder.lock().unwrap_or_else(|poison| {
                    let mut guard = poison.into_inner();
                    guard.reset();
                    guard
                });
                if let Err(e) = prime_from_schema_sample(&mut decoder, sample.payload()) {
                    tracing::warn!(input = %input_id_cb, "failed to prime decoder from @schema sample: {e}");
                }
            }));
            if result.is_err() {
                tracing::error!(input = %input_id_cb, "zenoh @schema subscriber callback panicked");
                let _ = tx.try_send(EventItem::FatalError(eyre!(
                    "zenoh @schema subscriber for input `{input_id_cb}` panicked"
                )));
            }
        })
        .wait();
    match sub {
        Ok(s) => out.push(s),
        Err(e) => {
            tracing::warn!(input = %input_id, "failed to declare @schema subscriber ({e}); schema-once disabled for this input");
            schema_plane_failed.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// How long a schema-once input may stay continuously undecodable — with the
/// `@schema` plane dead — before the node exits with a `FatalError`. Three
/// producer full-stream refresh intervals: the refresh re-primes the input
/// in-band, so if it hasn't healed after three periods the input is genuinely
/// dead (producer gone or data plane dropping every refresh), not just waiting
/// out the documented recovery window.
const SCHEMA_PLANE_FATAL_GRACE: Duration =
    crate::node::SCHEMA_ONCE_REFRESH_INTERVAL.saturating_mul(3);

/// Whether the undecodable-input condition has persisted past
/// [`SCHEMA_PLANE_FATAL_GRACE`]. Records the start of the window on first call;
/// the caller clears `first_undecodable` on any successful decode.
fn schema_plane_fatal_due(first_undecodable: &mut Option<Instant>, now: Instant) -> bool {
    let start = *first_undecodable.get_or_insert(now);
    now.duration_since(start) >= SCHEMA_PLANE_FATAL_GRACE
}

/// Move the node's clock past the timestamp of an input that arrived on the
/// direct zenoh path, as the daemon path does for every event it delivers.
///
/// Without it, an output the node sends in reaction to the input can be
/// stamped before the input itself when the producer's machine clock runs
/// ahead, breaking the causal order the timestamps promise.
///
/// A timestamp too far ahead for the clock to adopt is warned about once per
/// input (`warned`): this runs on zenoh's IO worker for every sample, so a
/// skewed producer would otherwise log on each one.
fn observe_input_timestamp(
    clock: &uhlc::HLC,
    metadata: &dora_message::metadata::Metadata,
    warned: &std::sync::atomic::AtomicBool,
) {
    if let Err(err) = clock.update_with_timestamp(&metadata.timestamp())
        && !warned.swap(true, std::sync::atomic::Ordering::Relaxed)
    {
        tracing::warn!("failed to update HLC from a zenoh input (warned once per input): {err}");
    }
}

/// Decode a zenoh data sample in receipt order. A schema-less batch (the
/// `SCHEMA_HASH` parameter is present) decodes against the per-input decoder
/// primed from the output's `@schema` subtopic or in-band from an earlier full
/// stream — returning `Ok(None)` if that schema hasn't been received yet, in
/// which case the caller drops it. Other messages (large/SHM full streams,
/// daemon-path payloads) decode standalone — and additionally prime the decoder
/// in-band (see [`prime_in_band`]).
fn decode_zenoh_sample(
    decoder: &mut crate::arrow_utils::ipc_encode::InputDecoder,
    metadata: &dora_message::metadata::Metadata,
    payload: zenoh::bytes::ZBytes,
) -> eyre::Result<Option<arrow::array::ArrayData>> {
    use crate::arrow_utils::decode_arrow_ipc_zero_copy_raw;
    use dora_message::metadata::{SCHEMA_HASH, get_integer_param};

    if payload.is_empty() {
        return Ok(Some(data_conversion::unit_array()));
    }
    let buffer = zenoh_payload_to_buffer(payload);
    match get_integer_param(&metadata.parameters, SCHEMA_HASH) {
        Some(hash) => {
            tracing::debug!("received schema-less batch with SCHEMA_HASH={}", hash);
            decoder.decode_batch_raw(buffer, hash as u64)
        }
        None => {
            tracing::debug!("received full IPC stream (no SCHEMA_HASH)");
            // Service/action messages are excluded from schema-once (a server
            // multiplexes per-request schemas through one output); don't let
            // them churn the retained schema set.
            if !crate::node::carries_pattern_correlation(&metadata.parameters) {
                prime_in_band(decoder, &buffer);
            }
            decode_arrow_ipc_zero_copy_raw(buffer).map(Some)
        }
    }
}

/// Prime the per-input decoder from the schema block of a full self-describing
/// stream received on the data topic.
///
/// The producer sends a full stream for the first message of an output (and
/// after every schema change, failed `@schema` publish, or periodic refresh —
/// see `publish_schema_once`). Since all data-plane puts share one publisher,
/// zenoh delivers them in order, so this priming happens strictly before the
/// schema-less batches that reference the schema — closing the QoS race where
/// an express batch overtakes the `@schema` plane's non-express schema, and
/// re-priming (within the refresh interval) any consumer whose `@schema`
/// history query missed the single schema emission.
fn prime_in_band(
    decoder: &mut crate::arrow_utils::ipc_encode::InputDecoder,
    buffer: &arrow::buffer::Buffer,
) {
    let Some((hash, schema)) =
        crate::arrow_utils::ipc_encode::schema_block_and_hash(buffer.as_slice())
    else {
        return;
    };
    // A known schema (live or retained) needs no eager re-prime: the full
    // stream decodes standalone, and `decode_batch` re-primes lazily from the
    // retained set when a schema-less batch actually references it.
    if decoder.knows_schema(hash) {
        return;
    }
    // Copy the schema block out of the payload: retaining a slice of an
    // SHM-backed buffer would pin the whole segment for the decoder's lifetime.
    let schema = arrow::buffer::Buffer::from(schema);
    if let Err(e) = decoder.set_schema_raw(hash, schema) {
        tracing::debug!("in-band schema priming failed: {e}");
    }
}

/// Convert an optional [`DataMessage`] into an Arrow array, or return an
/// empty null array when no data is present.
pub fn data_to_arrow_array(
    data: Option<DataMessage>,
) -> eyre::Result<Arc<dyn arrow::array::Array>> {
    shared_data_to_arrow_array(data.map(Arc::new).as_ref())
}

impl Stream for EventStream {
    type Item = Event;

    fn poll_next(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<Self::Item>> {
        // Drain events that were buffered by pattern-aware helpers
        // (`recv_service_response`, `recv_action_result`) before
        // polling the underlying receiver. Mirrors the drain at the
        // top of `recv_async` so `StreamExt::next()` and `recv()`
        // return the same events in the same order
        // (dora-rs/adora#172).
        if let Some(event) = self.pop_passthrough() {
            return std::task::Poll::Ready(Some(event));
        }

        // Close the stream after a Stop event: zenoh subscriber threads
        // hold sender clones that would otherwise keep `receiver` open.
        // Inputs still buffered in the scheduler are delivered first, as
        // `recv_async` does.
        if self.stop_received {
            return std::task::Poll::Ready(self.pop_scheduled(true));
        }

        // `recv_async` / `try_recv` and the pattern-aware wait helpers drain
        // the receiver into the scheduler and take one event out of it; the
        // rest stay buffered there. They arrived before anything still in
        // `receiver`, so hand them out first — otherwise a node that mixes
        // those calls with `StreamExt::next()` never sees them.
        if self.scheduler_maybe_nonempty {
            if let Some(event) = self.pop_scheduled(false) {
                return std::task::Poll::Ready(Some(event));
            }
            self.scheduler_maybe_nonempty = false;
        }

        let poll = self.poll_recv_settled(cx);
        // This path bypasses `add_event`, so record the event here — otherwise
        // a node reading with `StreamExt::next()` writes an empty `events`
        // array that is still marked `clean`.
        if let std::task::Poll::Ready(Some(item)) = &poll {
            self.record_or_poison(item);
        }
        let poll = poll.map(|item| item.map(Self::convert_event_item));

        // Mirror recv_async(): run the first-message type check and stop
        // tracking on the Stream path too, via the shared helper so the two
        // paths stay in lockstep (dora-rs/adora#172, #174).
        if let std::task::Poll::Ready(Some(ref event)) = poll {
            self.note_produced_event(event);
        }
        poll
    }
}

impl Drop for EventStream {
    fn drop(&mut self) {
        // Tear down the per-input zenoh callback subscribers under a deadline.
        // `Subscriber::drop` undeclares the subscription on the shared zenoh
        // session, which blocks indefinitely when zenoh's net runtime is
        // wedged (e.g. stuck retrying an unreachable scouted peer). Left
        // unbounded, that hangs the whole node in `EventStream`'s field-drop
        // sequence — before `DoraNode::Drop` (which already bounds its own
        // session teardown) even runs — so the daemon never sees the node
        // finish and the dataflow stalls until an outer timeout (dora-rs/dora#2425).
        // The callbacks use `try_send`, so undeclaring before `receiver` drops
        // cannot deadlock on a blocked callback.
        //
        // The `@schema` `AdvancedSubscriber`s (added with the Arrow IPC data
        // plane in #2366) undeclare on the same shared session and can wedge
        // the same way, so they must be torn down under the same deadline —
        // mirroring `DoraNode::Drop`, which drops both publisher maps inside
        // one guard. Left out, they would otherwise drop unbounded in the
        // implicit field-drop phase after this `Drop` body returns (#2583).
        let subscribers = std::mem::take(&mut self._zenoh_subscribers);
        let schema_subscribers = std::mem::take(&mut self._zenoh_schema_subscribers);
        let startup_acker = self.startup_acker.take();
        if !subscribers.is_empty() || !schema_subscribers.is_empty() || startup_acker.is_some() {
            let completed =
                teardown_with_timeout("zenoh-subscribers", ZENOH_TEARDOWN_TIMEOUT, move || {
                    drop(subscribers);
                    drop(schema_subscribers);
                    // Dropping the subscribers dropped their callbacks — the
                    // only senders into the acker's queue — so the acker
                    // thread exits (undeclaring its ack publishers, also
                    // bounded by this deadline) and can be joined.
                    if let Some(handle) = startup_acker {
                        let _ = handle.join();
                    }
                });
            if !completed {
                tracing::warn!(
                    "zenoh subscriber teardown timed out after {}s; continuing node shutdown",
                    ZENOH_TEARDOWN_TIMEOUT.as_secs()
                );
            }
        }

        let request = Timestamped {
            inner: DaemonRequest::EventStreamDropped,
            timestamp: self.clock.new_timestamp(),
        };
        // Interrupt a testing-daemon `next_event` sleep before the blocking
        // close handshake so Drop cannot deadlock (dora-rs/dora#2855).
        if let Some(shutdown) = &self.testing_shutdown {
            shutdown.store(true, Ordering::Relaxed);
        }
        let result = self
            .close_channel
            .request(&request)
            .map_err(|e| eyre!(e))
            .wrap_err("failed to signal event stream closure to dora-daemon")
            .and_then(|r| match r {
                DaemonReply::Result(Ok(())) => Ok(()),
                DaemonReply::Result(Err(err)) => Err(eyre!("EventStreamClosed failed: {err}")),
                other => Err(eyre!("unexpected EventStreamClosed reply: {other:?}")),
            });
        if let Err(err) = result {
            tracing::warn!("{err:?}")
        }

        if let Some(write_events_to) = self.write_events_to.take()
            && let Err(err) = write_events_to.write_out()
        {
            tracing::warn!(
                "failed to write out events for node {}: {err:?}",
                self.node_id
            );
        }
    }
}

pub(crate) struct WriteEventsTo {
    node_id: NodeId,
    file: std::fs::File,
    events_buffer: Vec<serde_json::Value>,
    /// The first Stop observed by the independent waiter, even if the node
    /// exits without reading the corresponding in-band event.
    observed_manual_stop: Arc<std::sync::OnceLock<serde_json::Value>>,
    /// `None` while the recording is complete. Becomes `Some(...)` on
    /// the first `record_event` failure; subsequent failures bump the
    /// counter inside. Surfaced in `write_out()` as a top-level
    /// `recording_status` field so consumers (replay tools, audit
    /// pipelines) can detect partial recordings instead of silently
    /// treating a syntactically-valid file as complete (#1857).
    poisoned: Option<PoisonInfo>,
    /// Input metadata parameters left out of the recording because they hold
    /// a non-finite float, which JSON cannot represent.
    non_finite_params_dropped: u64,
}

#[derive(Debug)]
pub(crate) struct PoisonInfo {
    /// `events_buffer.len()` at the moment of the first failure — i.e.
    /// the number of events successfully recorded before the gap.
    first_failure_event_index: usize,
    /// Seconds since `EventStream::start_timestamp` at the first failure.
    first_failure_time_offset_secs: f64,
    /// `format!("{err:?}")` of the first `record_event()` error.
    first_failure_error: String,
    /// Count of subsequent failures after the first one.
    additional_failures: u64,
}

impl WriteEventsTo {
    /// Count input metadata parameters left out for holding a non-finite
    /// float, warning on a power-of-two cadence: the replay will hand the
    /// node different metadata than the recorded run saw.
    fn note_non_finite_params(&mut self, dropped: u64) {
        if dropped == 0 {
            return;
        }
        let before = self.non_finite_params_dropped;
        self.non_finite_params_dropped += dropped;
        let after = self.non_finite_params_dropped;
        // Warn when the running count reaches or passes a power of two.
        if (before + 1..=after).any(should_warn_drop) {
            tracing::warn!(
                node = %self.node_id,
                dropped = after,
                "left input metadata parameters holding NaN or infinity out of the \
                 `write_events_to` recording (JSON cannot represent them); a replay \
                 will not see them"
            );
        }
    }

    /// Mark the recording poisoned. First call captures the failure
    /// detail; later calls just bump `additional_failures`.
    fn mark_poisoned(&mut self, err: &eyre::Report, time_offset_secs: f64) {
        match &mut self.poisoned {
            None => {
                self.poisoned = Some(PoisonInfo {
                    first_failure_event_index: self.events_buffer.len(),
                    first_failure_time_offset_secs: time_offset_secs,
                    first_failure_error: format!("{err:?}"),
                    additional_failures: 0,
                });
            }
            Some(info) => {
                info.additional_failures += 1;
            }
        }
    }

    fn write_out(self) -> eyre::Result<()> {
        use dora_message::integration_testing_format::RecordingStatus;

        let Self {
            node_id,
            file,
            mut events_buffer,
            observed_manual_stop,
            poisoned,
            non_finite_params_dropped: _,
        } = self;
        if let Some(stop) = observed_manual_stop.get()
            && !events_buffer.iter().any(|event| event["type"] == "Stop")
        {
            events_buffer.push(stop.clone());
        }
        let mut inputs_file = serde_json::Map::new();
        inputs_file.insert("id".into(), node_id.to_string().into());
        // Emit `recording_status` for clean recordings too, so consumers
        // can rely on its presence as a definitive signal rather than
        // having to treat "field absent" as ambiguous between "clean"
        // and "older format" (#1857). Serialized via the canonical
        // `RecordingStatus` enum in `dora-message` so the wire format
        // stays in lockstep with the consumer-side type. The wire
        // shape is unaffected by `IntegrationTestInput`'s
        // `Option<Box<RecordingStatus>>` storage choice — serde
        // transparently serializes through the `Box`.
        let recording_status = match poisoned {
            None => RecordingStatus::Clean,
            Some(info) => RecordingStatus::Poisoned {
                first_failure_event_index: info.first_failure_event_index,
                first_failure_time_offset_secs: info.first_failure_time_offset_secs,
                first_failure_error: info.first_failure_error,
                additional_failures: info.additional_failures,
            },
        };
        inputs_file.insert(
            "recording_status".into(),
            serde_json::to_value(&recording_status)
                .context("failed to serialize recording_status")?,
        );
        inputs_file.insert("events".into(), events_buffer.into());

        // `serde_json` issues a separate `write` per token, so writing to the
        // bare `File` cost one syscall per token of the whole recording,
        // during the node's shutdown. Buffer it, and flush explicitly: a
        // `BufWriter` dropped with unwritten data swallows the write error.
        let mut writer = std::io::BufWriter::new(file);
        serde_json::to_writer_pretty(&mut writer, &inputs_file)
            .context("failed to write events to file")?;
        std::io::Write::flush(&mut writer).context("failed to write events to file")?;
        Ok(())
    }
}

#[cfg(test)]
impl EventStream {
    /// Test-only: inject an event into the passthrough buffer so we can
    /// verify that `is_empty`, `recv_async`, and `Stream::poll_next` all
    /// drain it correctly (dora-rs/adora#172).
    fn push_passthrough_for_testing(&mut self, event: Event) {
        self.pending_passthrough.push(event);
    }

    /// Test-only: buffer an empty input directly in the scheduler and force
    /// scheduler mode, simulating an input the scheduler held back while
    /// prioritizing `Stop`. Used to verify `recv_async` drains buffered inputs
    /// after `Stop` instead of dropping them (dora-rs/dora#2027).
    fn push_scheduler_input_for_testing(&mut self, id: &str) {
        self.push_scheduler_input_with_params_for_testing(id, Default::default());
    }

    /// Test-only: like [`Self::push_scheduler_input_for_testing`], with the
    /// given metadata parameters.
    fn push_scheduler_input_with_params_for_testing(
        &mut self,
        id: &str,
        parameters: dora_message::metadata::MetadataParameters,
    ) {
        use crate::event_stream::thread::EventItem;
        use dora_message::{daemon_to_node::NodeEvent, metadata::Metadata};
        self.use_scheduler = true;
        let meta =
            Metadata::from_parameters(dora_core::uhlc::HLC::default().new_timestamp(), parameters);
        self.add_event(EventItem::NodeEvent {
            event: NodeEvent::Input {
                id: id.into(),
                metadata: std::sync::Arc::new(meta),
                data: None,
            },
        });
    }

    /// Test-only: buffer a `Stop` directly in the scheduler (a NON_INPUT_EVENT)
    /// and force scheduler mode, to verify the post-Stop drain discards trailing
    /// control events instead of re-delivering a second `Stop` (dora-rs/dora#2027).
    fn push_scheduler_stop_for_testing(&mut self) {
        self.push_scheduler_event_for_testing(dora_message::daemon_to_node::NodeEvent::Stop);
    }

    /// Test-only: queue an arbitrary daemon event on the scheduler path.
    fn push_scheduler_event_for_testing(&mut self, event: dora_message::daemon_to_node::NodeEvent) {
        use crate::event_stream::thread::EventItem;
        self.use_scheduler = true;
        self.add_event(EventItem::NodeEvent { event });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    mod param_state;
    mod param_state_cost;

    /// The `@schema` callback must hand the decoder its own copy: the
    /// zero-copy view `zenoh_payload_to_buffer` makes would keep the sample's
    /// backing allocation (a zenoh receive batch buffer) alive for as long as
    /// the decoder retains the schema.
    #[test]
    fn a_schema_sample_is_retained_as_a_copy_of_the_zenoh_payload() {
        use crate::arrow_utils::ipc_encode::{
            InputDecoder, encode_ipc_into_data, ipc_fast_path_len_data, schema_block_and_hash,
        };

        let data = arrow::array::Array::into_data(arrow::array::Int32Array::from(vec![1, 2, 3]));
        let mut stream = vec![0u8; ipc_fast_path_len_data(&data).expect("fast-path eligible")];
        encode_ipc_into_data(&data, &mut stream).unwrap();
        let (_, schema) = schema_block_and_hash(&stream).expect("full stream has a schema block");
        let hash = crate::node::fnv1a(schema);

        let payload = zenoh::bytes::ZBytes::from(schema.to_vec());
        let backing = payload.to_bytes().as_ptr();

        let mut decoder = InputDecoder::new();
        prime_from_schema_sample(&mut decoder, &payload).unwrap();
        let retained = decoder
            .retained_schema(hash)
            .expect("the sample's schema is retained under its hash");
        assert_eq!(retained.as_slice(), schema);
        assert_ne!(
            retained.as_ptr(),
            backing,
            "the decoder must not retain a view of the zenoh payload"
        );
    }

    /// A heap (non-SHM) zenoh payload points into one of zenoh's receive
    /// batch buffers; the data path must copy it rather than alias it, or a
    /// retained input keeps the whole batch buffer out of zenoh's pool.
    #[test]
    fn a_heap_zenoh_payload_is_copied_not_aliased() {
        let payload = zenoh::bytes::ZBytes::from(vec![7u8; 200]);
        let backing = match payload.to_bytes() {
            std::borrow::Cow::Borrowed(slice) => slice.as_ptr(),
            std::borrow::Cow::Owned(_) => panic!("a single-slice payload must borrow"),
        };
        let buffer = zenoh_payload_to_buffer(payload.clone());
        assert_eq!(buffer.as_slice(), &[7u8; 200][..]);
        assert_ne!(
            buffer.as_ptr(),
            backing,
            "a heap zenoh payload must not be aliased by the decoded buffer"
        );
        assert_eq!(
            buffer.as_ptr().align_offset(8),
            0,
            "the copy must already satisfy align_for_decode"
        );
    }

    fn input_with_queue_size(queue_size: usize) -> Input {
        serde_yaml::from_str(&format!("source: a/out\nqueue_size: {queue_size}\n"))
            .expect("parse input")
    }

    /// A zenoh-delivered input stamped by a producer whose clock runs ahead
    /// must move this node's clock past it, so an output sent in reaction is
    /// stamped after the input, as on the daemon path.
    #[test]
    fn a_zenoh_input_moves_the_node_clock_past_its_timestamp() {
        let producer = uhlc::HLC::default();
        let sent = producer.new_timestamp();
        let ahead = uhlc::Timestamp::new(
            *sent.get_time() + uhlc::NTP64::from(Duration::from_millis(100)),
            *sent.get_id(),
        );
        let metadata = dora_message::metadata::Metadata::new(ahead);

        let node_clock = uhlc::HLC::default();
        assert!(node_clock.new_timestamp() < ahead);
        let warned = std::sync::atomic::AtomicBool::new(false);
        observe_input_timestamp(&node_clock, &metadata, &warned);
        assert!(node_clock.new_timestamp() > ahead);
        assert!(!warned.into_inner());
    }

    /// A timestamp past the clock's allowed drift is not adopted, and only
    /// the first one is warned about.
    #[test]
    fn a_zenoh_input_too_far_ahead_is_rejected_and_warned_once() {
        let node_clock = uhlc::HLC::default();
        let now = node_clock.new_timestamp();
        let far_ahead = uhlc::Timestamp::new(
            *now.get_time() + uhlc::NTP64::from(Duration::from_secs(60)),
            *now.get_id(),
        );
        let metadata = dora_message::metadata::Metadata::new(far_ahead);

        let warned = std::sync::atomic::AtomicBool::new(false);
        observe_input_timestamp(&node_clock, &metadata, &warned);
        assert!(warned.load(std::sync::atomic::Ordering::Relaxed));
        assert!(node_clock.new_timestamp() < far_ahead);
    }

    #[test]
    fn ingress_channel_capacity_saturates_for_huge_queue_sizes() {
        for sizes in [
            vec![usize::MAX],
            vec![usize::MAX / 2 + 1, usize::MAX / 2 + 1],
        ] {
            let inputs: Vec<Input> = sizes.into_iter().map(input_with_queue_size).collect();
            let capacity = ingress_channel_capacity(inputs.iter());
            assert_eq!(capacity, usize::MAX >> 3);
            // The capacity must be one tokio accepts.
            let _ = tokio::sync::mpsc::channel::<()>(capacity);
        }
    }

    #[test]
    fn ingress_channel_capacity_sums_queue_sizes_with_a_floor() {
        let inputs = [input_with_queue_size(50), input_with_queue_size(70)];
        assert_eq!(ingress_channel_capacity(inputs.iter()), 120);
        let small = [input_with_queue_size(1)];
        assert_eq!(ingress_channel_capacity(small.iter()), 64);
        assert_eq!(ingress_channel_capacity(std::iter::empty()), 64);
    }

    // A caller may pass a very large `Duration` to a pattern-wait helper to mean
    // "wait effectively forever". The `Instant::now() + timeout` deadline used to
    // panic on such a value (monotonic-clock overflow), aborting the process.
    // `representable_wait_deadline` clamps it to the longest representable wait.
    #[test]
    fn representable_wait_deadline_clamps_overflow_without_panic() {
        // A normal timeout lands roughly `timeout` in the future (not clamped).
        let before = Instant::now();
        let deadline = representable_wait_deadline(Duration::from_secs(5));
        assert!(
            deadline > before,
            "a real timeout must produce a future deadline"
        );
        assert!(
            deadline <= Instant::now() + Duration::from_secs(6),
            "a small timeout must not be clamped to a huge one"
        );
        // `Duration::MAX` would overflow `Instant::now() + timeout`; the clamp
        // yields a real future deadline instead of panicking.
        let deadline_max = representable_wait_deadline(Duration::MAX);
        assert!(
            deadline_max > Instant::now(),
            "an overflowing timeout must still produce a future deadline"
        );
    }

    #[test]
    fn control_event_json_shape_and_key_order() {
        let clock = uhlc::HLC::default();
        let start = clock.new_timestamp();

        // An id-bearing control event: keys in `type`, `id`, `time_offset_secs`
        // order (serde_json's `preserve_order` makes the order observable).
        let with_id = control_event_json(&clock, &start, "InputClosed", Some("cam".to_owned()));
        let obj = with_id.as_object().expect("object");
        assert_eq!(
            obj.keys().collect::<Vec<_>>(),
            vec!["type", "id", "time_offset_secs"]
        );
        assert_eq!(obj["type"], serde_json::json!("InputClosed"));
        assert_eq!(obj["id"], serde_json::json!("cam"));
        assert!(obj["time_offset_secs"].is_f64());

        // A control event without an id omits the `id` field entirely.
        let without_id = control_event_json(&clock, &start, "AllInputsClosed", None);
        let obj = without_id.as_object().expect("object");
        assert_eq!(
            obj.keys().collect::<Vec<_>>(),
            vec!["type", "time_offset_secs"]
        );
        assert_eq!(obj["type"], serde_json::json!("AllInputsClosed"));
    }

    #[test]
    fn convert_param_update() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::ParamUpdate {
                key: "fps".into(),
                value_json: serde_json::to_vec(&serde_json::json!(60)).unwrap(),
            },
        };
        let event = EventStream::convert_event_item(item);
        match event {
            Event::ParamUpdate { key, value } => {
                assert_eq!(key, "fps");
                assert_eq!(value, serde_json::json!(60));
            }
            other => panic!("expected ParamUpdate, got {other:?}"),
        }
    }

    /// Regression test for the daemon↔node wire protocol: `NodeEvent`
    /// is sent over TCP with postcard, so any field type that uses
    /// `Deserializer::deserialize_any` (like `serde_json::Value`)
    /// breaks the channel and kills the node at the next receive.
    /// `NodeEvent::ParamUpdate` carries its value as JSON-encoded
    /// bytes for that reason. This test pins the invariant so we
    /// don't regress back to a `deserialize_any` field.
    #[test]
    fn node_event_param_update_round_trips_through_postcard() {
        let cases = [
            serde_json::json!(42),
            serde_json::json!(1.5),
            serde_json::json!("hello"),
            serde_json::json!(null),
            serde_json::json!([1, 2, 3]),
            serde_json::json!({"nested": {"array": [true, false]}}),
        ];
        for value in cases {
            let event = NodeEvent::ParamUpdate {
                key: "rate".into(),
                value_json: serde_json::to_vec(&value).unwrap(),
            };
            let bytes = dora_message::encode(&event).expect("serialize");
            let back: NodeEvent = dora_message::decode(&bytes).expect("deserialize");
            match back {
                NodeEvent::ParamUpdate { key, value_json } => {
                    assert_eq!(key, "rate");
                    let decoded: serde_json::Value =
                        serde_json::from_slice(&value_json).expect("value_json is JSON");
                    assert_eq!(decoded, value);
                }
                other => panic!("expected ParamUpdate, got {other:?}"),
            }
        }
    }

    // -- WriteEventsTo poisoned-state tests (#1857) ------------------------
    //
    // Build a `WriteEventsTo` against a tempfile, exercise the public
    // surface (push events / mark_poisoned / write_out), then parse the
    // resulting JSON and assert on the `recording_status` field shape.
    // No new dev-deps — uses std::env::temp_dir() + uuid (already a dep).

    fn write_events_to_with_tempfile() -> (WriteEventsTo, std::path::PathBuf) {
        let path = std::env::temp_dir().join(format!(
            "dora-write-events-test-{}.json",
            uuid::Uuid::new_v4()
        ));
        let file = std::fs::File::create(&path).expect("create tempfile");
        let w = WriteEventsTo {
            node_id: "test-node".parse().unwrap(),
            file,
            events_buffer: Vec::new(),
            observed_manual_stop: Default::default(),
            poisoned: None,
            non_finite_params_dropped: 0,
        };
        (w, path)
    }

    fn read_back(path: &std::path::Path) -> serde_json::Value {
        let s = std::fs::read_to_string(path).expect("read back tempfile");
        std::fs::remove_file(path).ok();
        serde_json::from_str(&s).expect("output is valid JSON")
    }

    #[test]
    fn write_events_clean_recording_emits_state_clean() {
        let (mut w, path) = write_events_to_with_tempfile();
        w.events_buffer.push(serde_json::json!({"type": "Stop"}));
        w.write_out().expect("write_out clean recording");

        let v = read_back(&path);
        assert_eq!(v["recording_status"]["state"], "clean");
        assert_eq!(v["events"].as_array().unwrap().len(), 1);
        assert_eq!(v["id"], "test-node");
    }

    #[test]
    fn write_events_poisoned_recording_emits_state_poisoned_with_first_failure() {
        let (mut w, path) = write_events_to_with_tempfile();
        // 2 events recorded cleanly, then a failure, then 1 more event
        w.events_buffer.push(serde_json::json!({"type": "Input"}));
        w.events_buffer.push(serde_json::json!({"type": "Input"}));
        w.mark_poisoned(&eyre!("arrow conversion failed: bad type"), 1.5);
        w.events_buffer.push(serde_json::json!({"type": "Stop"}));
        w.write_out().expect("write_out poisoned recording");

        let v = read_back(&path);
        let status = &v["recording_status"];
        assert_eq!(status["state"], "poisoned");
        assert_eq!(status["first_failure_event_index"], 2);
        assert_eq!(status["first_failure_time_offset_secs"], 1.5);
        assert!(
            status["first_failure_error"]
                .as_str()
                .unwrap()
                .contains("arrow conversion failed: bad type")
        );
        assert_eq!(status["additional_failures"], 0);
        // `events` keeps the 2 clean + 1 post-failure-but-successful events.
        assert_eq!(v["events"].as_array().unwrap().len(), 3);
    }

    #[test]
    fn write_events_multiple_failures_keep_first_and_count_rest() {
        let (mut w, path) = write_events_to_with_tempfile();
        w.mark_poisoned(&eyre!("first error"), 0.5);
        w.mark_poisoned(&eyre!("second error"), 1.0);
        w.mark_poisoned(&eyre!("third error"), 1.5);
        w.write_out().expect("write_out with multiple failures");

        let v = read_back(&path);
        let status = &v["recording_status"];
        assert_eq!(status["state"], "poisoned");
        // First failure detail is preserved, NOT overwritten by later ones.
        assert_eq!(status["first_failure_event_index"], 0);
        assert_eq!(status["first_failure_time_offset_secs"], 0.5);
        assert!(
            status["first_failure_error"]
                .as_str()
                .unwrap()
                .contains("first error")
        );
        // Two additional failures after the first.
        assert_eq!(status["additional_failures"], 2);
    }

    #[test]
    fn convert_param_deleted() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::ParamDeleted { key: "fps".into() },
        };
        let event = EventStream::convert_event_item(item);
        match event {
            Event::ParamDeleted { key } => {
                assert_eq!(key, "fps");
            }
            other => panic!("expected ParamDeleted, got {other:?}"),
        }
    }

    #[test]
    fn convert_stop_event() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::Stop,
        };
        let event = EventStream::convert_event_item(item);
        assert!(matches!(event, Event::Stop(StopCause::Manual)));
    }

    #[test]
    fn convert_all_inputs_closed() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::AllInputsClosed,
        };
        let event = EventStream::convert_event_item(item);
        assert!(matches!(event, Event::Stop(StopCause::AllInputsClosed)));
    }

    #[test]
    fn convert_input_closed() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::InputClosed {
                id: "input_1".to_string().into(),
            },
        };
        let event = EventStream::convert_event_item(item);
        match event {
            Event::InputClosed { id } => assert_eq!(AsRef::<str>::as_ref(&id), "input_1"),
            other => panic!("expected InputClosed, got {other:?}"),
        }
    }

    #[test]
    fn convert_node_restarted() {
        let item = EventItem::NodeEvent {
            event: NodeEvent::NodeRestarted {
                id: "upstream".to_string().into(),
            },
        };
        let event = EventStream::convert_event_item(item);
        match event {
            Event::NodeRestarted { id } => assert_eq!(AsRef::<str>::as_ref(&id), "upstream"),
            other => panic!("expected NodeRestarted, got {other:?}"),
        }
    }

    // ---- dora-rs/adora#148: pattern-aware correlation classification ----

    use arrow::array::new_empty_array;
    use arrow::datatypes::DataType as ArrowDataType;
    use dora_arrow_convert::internal::from_array_ref;
    use dora_message::metadata::{
        GOAL_ID, GOAL_STATUS, GOAL_STATUS_ABORTED, GOAL_STATUS_SUCCEEDED, Metadata,
        MetadataParameters, Parameter, REQUEST_ID,
    };

    fn make_metadata(params: MetadataParameters) -> Metadata {
        Metadata::from_parameters(dora_core::uhlc::HLC::default().new_timestamp(), params)
    }

    fn make_input_event(id: &str, params: MetadataParameters) -> Event {
        Event::Input {
            id: id.into(),
            metadata: make_metadata(params),
            data: from_array_ref(new_empty_array(&ArrowDataType::Null)),
        }
    }

    fn request_id_params(id: &str) -> MetadataParameters {
        let mut p = MetadataParameters::new();
        p.insert(REQUEST_ID.into(), Parameter::String(id.to_string()));
        p
    }

    fn goal_params(goal_id: &str, status: Option<&str>) -> MetadataParameters {
        let mut p = MetadataParameters::new();
        p.insert(GOAL_ID.into(), Parameter::String(goal_id.to_string()));
        if let Some(s) = status {
            p.insert(GOAL_STATUS.into(), Parameter::String(s.to_string()));
        }
        p
    }

    fn is_request_match(needle: &str) -> impl Fn(&Event) -> bool + '_ {
        move |event: &Event| match event {
            Event::Input { metadata, .. } => {
                dora_message::metadata::get_string_param(&metadata.parameters, REQUEST_ID)
                    == Some(needle)
            }
            _ => false,
        }
    }

    fn is_action_result_match(needle: &str) -> impl Fn(&Event) -> bool + '_ {
        move |event: &Event| match event {
            Event::Input { metadata, .. } => {
                let p = &metadata.parameters;
                dora_message::metadata::get_string_param(p, GOAL_ID) == Some(needle)
                    && matches!(
                        dora_message::metadata::get_string_param(p, GOAL_STATUS),
                        Some(GOAL_STATUS_SUCCEEDED)
                            | Some(GOAL_STATUS_ABORTED)
                            | Some(dora_message::metadata::GOAL_STATUS_CANCELED)
                    )
            }
            _ => false,
        }
    }

    #[test]
    fn classify_matching_request_id_returns_match() {
        let server = NodeId::from("calc".to_string());
        let event = make_input_event("response", request_id_params("req-42"));
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Match
        );
    }

    #[test]
    fn classify_different_request_id_is_passthrough() {
        let server = NodeId::from("calc".to_string());
        let event = make_input_event("response", request_id_params("req-99"));
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_expected_server_restart_returns_server_restarted() {
        let server = NodeId::from("calc".to_string());
        let event = Event::NodeRestarted { id: server.clone() };
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::ServerRestarted
        );
    }

    #[test]
    fn classify_unrelated_node_restart_is_passthrough() {
        let server = NodeId::from("calc".to_string());
        let event = Event::NodeRestarted {
            id: NodeId::from("other".to_string()),
        };
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_expected_server_failure_returns_server_failed() {
        let server = NodeId::from("calc".to_string());
        let event = Event::NodeFailed {
            affected_input_ids: vec![DataId::from("response".to_string())],
            error: "exited with code 1".to_string(),
            source_node_id: server.clone(),
        };
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::ServerFailed(
                "server `calc` failed: exited with code 1".to_string()
            )
        );
    }

    #[test]
    fn classify_unrelated_node_failure_is_passthrough() {
        let server = NodeId::from("calc".to_string());
        let event = Event::NodeFailed {
            affected_input_ids: vec![DataId::from("sensor".to_string())],
            error: "exited with code 1".to_string(),
            source_node_id: NodeId::from("other".to_string()),
        };
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_stop_is_passthrough() {
        let server = NodeId::from("calc".to_string());
        let event = Event::Stop(StopCause::Manual);
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_error_returns_stream_error() {
        let server = NodeId::from("calc".to_string());
        let event = Event::Error("boom".to_string());
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::StreamError
        );
    }

    #[test]
    fn classify_unrelated_input_is_passthrough() {
        let server = NodeId::from("calc".to_string());
        let event = make_input_event("sensor", MetadataParameters::new());
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_param_update_is_passthrough() {
        // Runtime parameter updates must survive a helper wait.
        let server = NodeId::from("calc".to_string());
        let event = Event::ParamUpdate {
            key: "threshold".to_string(),
            value: serde_json::json!(0.85),
        };
        assert_eq!(
            classify_correlation_event(&event, &server, is_request_match("req-42")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_action_result_terminal_succeeded_matches() {
        let server = NodeId::from("nav".to_string());
        let event = make_input_event("result", goal_params("goal-1", Some(GOAL_STATUS_SUCCEEDED)));
        assert_eq!(
            classify_correlation_event(&event, &server, is_action_result_match("goal-1")),
            CorrelationOutcome::Match
        );
    }

    #[test]
    fn classify_action_result_terminal_aborted_matches() {
        let server = NodeId::from("nav".to_string());
        let event = make_input_event("result", goal_params("goal-1", Some(GOAL_STATUS_ABORTED)));
        assert_eq!(
            classify_correlation_event(&event, &server, is_action_result_match("goal-1")),
            CorrelationOutcome::Match
        );
    }

    #[test]
    fn classify_action_feedback_without_terminal_status_is_passthrough() {
        // Intermediate feedback (no terminal goal_status) should pass
        // through so the caller's main loop can observe it.
        let server = NodeId::from("nav".to_string());
        let event = make_input_event("feedback", goal_params("goal-1", None));
        assert_eq!(
            classify_correlation_event(&event, &server, is_action_result_match("goal-1")),
            CorrelationOutcome::Passthrough
        );
    }

    #[test]
    fn classify_action_result_for_different_goal_is_passthrough() {
        let server = NodeId::from("nav".to_string());
        let event = make_input_event("result", goal_params("goal-2", Some(GOAL_STATUS_SUCCEEDED)));
        assert_eq!(
            classify_correlation_event(&event, &server, is_action_result_match("goal-1")),
            CorrelationOutcome::Passthrough
        );
    }

    // ---- dora-rs/adora#172: pending_passthrough integration ----

    use crate::integration_testing::{
        IntegrationTestInput, TestingInput, TestingOptions, TestingOutput,
        integration_testing_format::{IncomingEvent, TimedIncomingEvent},
    };

    /// Create a minimal EventStream via the testing path.
    fn test_event_stream() -> (crate::DoraNode, EventStream) {
        test_event_stream_with(Vec::new())
    }

    /// An EventStream over the testing path that delivers `events`, then `Stop`.
    fn test_event_stream_with(
        mut events: Vec<TimedIncomingEvent>,
    ) -> (crate::DoraNode, EventStream) {
        events.push(TimedIncomingEvent {
            time_offset_secs: 0.0,
            event: IncomingEvent::Stop,
        });
        test_event_stream_exact(events)
    }

    fn test_event_stream_exact(events: Vec<TimedIncomingEvent>) -> (crate::DoraNode, EventStream) {
        let inputs = TestingInput::Input(IntegrationTestInput::new(
            "test-node".parse().unwrap(),
            events,
        ));
        let (tx, _rx) = crate::integration_testing::output_channel();
        let outputs = TestingOutput::ToChannel(tx);
        let options = TestingOptions {
            skip_output_time_offsets: true,
        };
        crate::DoraNode::init_testing(inputs, outputs, options).unwrap()
    }

    #[test]
    fn in_band_manual_stop_wakes_without_consuming_events() {
        let (_node, mut events) = test_event_stream_with(Vec::new());
        let stop = std::pin::pin!(events.manual_stop());
        assert!(matches!(
            futures::executor::block_on(select(stop, Delay::new(Duration::from_secs(5)))),
            Either::Left(_)
        ));
        assert!(matches!(
            events.recv(),
            Some(Event::Stop(StopCause::Manual))
        ));
    }

    #[test]
    fn manual_stop_ignores_input_closure_and_stream_end() {
        let (_node, mut events) = test_event_stream_exact(vec![TimedIncomingEvent {
            time_offset_secs: 0.0,
            event: IncomingEvent::AllInputsClosed,
        }]);
        let stop = events.manual_stop();
        assert!(matches!(
            events.recv(),
            Some(Event::Stop(StopCause::AllInputsClosed))
        ));
        drop(events);
        assert!(stop.now_or_never().is_none());
    }

    #[test]
    fn manual_stop_records_a_replayable_stop_once() {
        for also_receive in [false, true] {
            let (_node, mut events) = test_event_stream_with(Vec::new());
            let (recording, path) = write_events_to_with_tempfile();
            events.write_events_to = Some(recording);
            futures::executor::block_on(events.manual_stop());
            let observed_by = events
                .clock
                .new_timestamp()
                .get_diff_duration(&events.start_timestamp);
            if also_receive {
                assert!(matches!(
                    events.recv(),
                    Some(Event::Stop(StopCause::Manual))
                ));
            }
            drop(events);
            let recording: IntegrationTestInput = serde_json::from_value(read_back(&path)).unwrap();
            assert_eq!(recording.events.len(), 1);
            assert!(matches!(recording.events[0].event, IncomingEvent::Stop));
            assert!(recording.events[0].time_offset_secs <= observed_by.as_secs_f64());
        }
    }

    /// `EventStream::init` must not register the control-event id in the
    /// per-input queue map. `dora.non_input_event` is a valid `DataId`, so a
    /// dataflow can declare an input with that name, and the old
    /// `queue_size_limit.insert(NON_INPUT_EVENT, ...)` overwrote that input's
    /// configured `queue_size` with the control cap of 1000 (dora-rs/dora#3632).
    ///
    /// The scheduler-level tests build `Scheduler::with_policies` directly, so
    /// none of them reaches the map `init` builds; this one goes through `init`
    /// and asserts the cap the scheduler would actually enforce.
    #[test]
    fn init_keeps_configured_queue_size_for_reserved_named_input() {
        use dora_core::config::InputMapping;

        let reserved = DataId::from(super::scheduler::NON_INPUT_EVENT.to_string());
        let input_config = BTreeMap::from([(
            reserved.clone(),
            Input {
                mapping: InputMapping::Timer {
                    interval: Duration::from_secs(1),
                },
                queue_size: Some(1),
                input_timeout: None,
                queue_policy: None,
            },
        )]);

        // Minimal in-process daemon: answer the register/subscribe handshake,
        // and end the event-stream loop on its first `NextEvent` poll.
        let (channel, mut requests) = tokio::sync::mpsc::channel::<(
            Timestamped<DaemonRequest>,
            tokio::sync::oneshot::Sender<DaemonReply>,
        )>(16);
        let responder = std::thread::spawn(move || {
            while let Some((request, reply)) = requests.blocking_recv() {
                let reply_value = match request.inner {
                    DaemonRequest::NextEvent => DaemonReply::NextEvents(Vec::new()),
                    _ => DaemonReply::Result(Ok(())),
                };
                if reply.send(reply_value).is_err() {
                    break;
                }
            }
        });

        let daemon_communication = DaemonCommunicationWrapper::Testing {
            channel,
            shutdown: Arc::new(AtomicBool::new(false)),
        };
        let events = EventStream::init(
            DataflowId::new_v4(),
            &"test-node".parse().unwrap(),
            &daemon_communication,
            input_config,
            &BTreeMap::new(),
            Arc::new(uhlc::HLC::default()),
            None,
            None,
        )
        .expect("EventStream::init should succeed against the in-process daemon");

        assert_eq!(
            events.scheduler.effective_cap_for(&reserved),
            1,
            "an input named `{}` must keep its configured queue_size through `init`",
            super::scheduler::NON_INPUT_EVENT
        );

        // Both holders of a sender clone must go before the responder can see
        // the channel close: `daemon_communication` owns the original sender,
        // `events` owns `close_channel`.
        drop(daemon_communication);
        drop(events);
        let _ = responder.join();
    }

    /// #2956: outputs sent through `TestingOutput::ToChannel` must reach the
    /// receiver, in order, when drained after the node has finished — the
    /// documented usage pattern, and previously untested (every other
    /// `ToChannel` test here drops the receiver).
    ///
    /// Plain `#[test]` on purpose: the testing bridge uses
    /// `blocking_send`/`blocking_recv` on the request channel, which panic
    /// inside a tokio runtime.
    #[test]
    fn to_channel_delivers_outputs_in_order() {
        use arrow::array::Int32Array;

        let events = vec![TimedIncomingEvent {
            time_offset_secs: 0.0,
            event: IncomingEvent::Stop,
        }];
        let inputs = TestingInput::Input(IntegrationTestInput::new(
            "test-node".parse().unwrap(),
            events,
        ));
        let (tx, mut rx) = crate::integration_testing::output_channel();
        let outputs = TestingOutput::ToChannel(tx);
        let options = TestingOptions {
            skip_output_time_offsets: true,
        };
        let (mut node, _events) = crate::DoraNode::init_testing(inputs, outputs, options).unwrap();

        for i in 0..3 {
            node.send_output(
                "out".parse().unwrap(),
                Default::default(),
                dora_arrow_convert::internal::from_array_ref(std::sync::Arc::new(
                    Int32Array::from(vec![i]),
                )),
            )
            .unwrap();
        }

        let received = crate::integration_testing::drain_outputs(&mut rx);

        assert_eq!(received.len(), 3, "every sent output should be delivered");
        for (i, output) in received.iter().enumerate() {
            assert_eq!(output.get("id").and_then(|v| v.as_str()), Some("out"));
            assert_eq!(
                output.get("data"),
                Some(&serde_json::json!([i as i32])),
                "outputs should arrive in send order"
            );
        }
    }

    /// A `Null` first message on a type-checked input must NOT consume the
    /// one-shot first-message type check: the check has to survive so the
    /// first genuinely-typed message is still validated. Before the fix the
    /// check was `remove`d before the `Null` guard, so any input whose first
    /// message was `Null` (a timer tick, an empty/metadata-only payload)
    /// silently disabled type validation for all its later messages.
    #[test]
    fn null_first_message_does_not_consume_type_check() {
        use arrow::array::{Int32Array, NullArray};
        use dora_message::metadata::Metadata;

        let (_node, mut events) = test_event_stream();
        let id = DataId::from("cam".to_string());
        events
            .input_type_checks
            .insert(id.clone(), arrow_schema::DataType::Int32);

        let clock = dora_core::uhlc::HLC::default();
        let input = |arr: std::sync::Arc<dyn arrow::array::Array>| Event::Input {
            id: id.clone(),
            metadata: Metadata::new(clock.new_timestamp()),
            data: dora_arrow_convert::internal::from_array_ref(arr),
        };

        // A `Null` first message leaves the check armed.
        events.note_produced_event(&input(std::sync::Arc::new(NullArray::new(1))));
        assert!(
            events.input_type_checks.contains_key(&id),
            "a Null first message must not consume the type check"
        );

        // The first non-Null message consumes it (validation happened).
        events.note_produced_event(&input(std::sync::Arc::new(Int32Array::from(vec![1]))));
        assert!(
            !events.input_type_checks.contains_key(&id),
            "the first non-Null message must consume the one-shot type check"
        );
    }

    /// `poll_next` takes events straight off the receiver, bypassing the
    /// scheduler's `add_event` — the only place events used to be recorded —
    /// so a node reading with `StreamExt::next()` wrote a `clean` recording
    /// with no events in it.
    #[test]
    fn stream_path_records_events() {
        use futures::StreamExt;

        let (_node, mut events) = test_event_stream();
        let (w, path) = write_events_to_with_tempfile();
        events.write_events_to = Some(w);

        let event = futures::executor::block_on(events.next());
        assert!(matches!(event, Some(Event::Stop(_))), "got {event:?}");
        drop(events);

        let v = read_back(&path);
        assert_eq!(v["recording_status"]["state"], "clean");
        let recorded = v["events"].as_array().unwrap();
        assert_eq!(recorded.len(), 1, "the Stop must be recorded: {v}");
        assert_eq!(recorded[0]["type"], "Stop");
    }

    /// `InputRecovered` and `NodeRestarted` have no `IncomingEvent` variant, so
    /// recording them produced a `clean` recording that the replay loader
    /// rejected as a whole ("unknown variant `NodeRestarted`").
    #[test]
    fn recording_with_restart_and_recovery_events_stays_replayable() {
        let (_node, mut events) = test_event_stream();
        let (w, path) = write_events_to_with_tempfile();
        events.write_events_to = Some(w);

        for event in [
            NodeEvent::InputRecovered {
                id: "image".parse().unwrap(),
            },
            NodeEvent::NodeRestarted {
                id: "camera".parse().unwrap(),
            },
            NodeEvent::Stop,
        ] {
            events
                .record_event(&EventItem::NodeEvent { event })
                .unwrap();
        }
        drop(events);

        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).ok();
        let recording: IntegrationTestInput = serde_json::from_str(&text)
            .unwrap_or_else(|err| panic!("recording must load for replay: {err}\n{text}"));
        assert_eq!(recording.events.len(), 1, "{text}");
        assert_eq!(recording.events[0].event, IncomingEvent::Stop);
    }

    /// A recorded input keeps its user metadata parameters, so a replay hands
    /// a node the same `request_id`, `width`, ... the recorded run saw.
    /// Internal framing keys, the trace context and unrepresentable floats
    /// (scalar and list) are left out, and the left-out floats are counted.
    #[test]
    fn recording_keeps_input_metadata_parameters() {
        use dora_message::metadata::{
            FRAMING, FRAMING_ARROW_IPC, MetadataParameters, OPEN_TELEMETRY_CONTEXT, Parameter,
        };

        let (_node, mut events) = test_event_stream();
        let (w, path) = write_events_to_with_tempfile();
        events.write_events_to = Some(w);

        let hlc = dora_core::uhlc::HLC::default();
        let mut metadata = Metadata::new(hlc.new_timestamp());
        metadata
            .parameters
            .insert("width".to_string(), Parameter::Integer(640));
        metadata.parameters.insert(
            FRAMING.to_string(),
            Parameter::String(FRAMING_ARROW_IPC.to_string()),
        );
        metadata
            .parameters
            .insert("gain".to_string(), Parameter::Float(f64::NAN));
        metadata.parameters.insert(
            "bounds".to_string(),
            Parameter::ListFloat(vec![0.0, f64::INFINITY]),
        );
        metadata.parameters.insert(
            OPEN_TELEMETRY_CONTEXT.to_string(),
            Parameter::String("traceparent=00-abc".to_string()),
        );
        let metadata = Arc::new(metadata);
        for item in [
            EventItem::NodeEvent {
                event: NodeEvent::Input {
                    id: "daemon".parse().unwrap(),
                    metadata: metadata.clone(),
                    data: None,
                },
            },
            EventItem::ZenohInput {
                id: "zenoh".parse().unwrap(),
                metadata,
                data: ZenohPayload::Settled({
                    use arrow::array::Array;
                    arrow::array::Int32Array::from(vec![1]).into_data()
                }),
            },
            EventItem::NodeEvent {
                event: NodeEvent::Stop,
            },
        ] {
            events.record_event(&item).unwrap();
        }
        // `gain` and `bounds`, on each of the two inputs.
        assert_eq!(
            events
                .write_events_to
                .as_ref()
                .unwrap()
                .non_finite_params_dropped,
            4
        );
        drop(events);

        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).ok();
        let recording: IntegrationTestInput = serde_json::from_str(&text)
            .unwrap_or_else(|err| panic!("recording must load for replay: {err}\n{text}"));
        let expected = MetadataParameters::from([("width".to_string(), Parameter::Integer(640))]);
        let inputs: Vec<_> = recording
            .events
            .iter()
            .filter_map(|event| match &event.event {
                IncomingEvent::Input { id, metadata, .. } => Some((id.to_string(), metadata)),
                _ => None,
            })
            .collect();
        assert_eq!(inputs.len(), 2, "{text}");
        for (id, metadata) in inputs {
            assert_eq!(metadata.as_ref(), Some(&expected), "input `{id}`: {text}");
        }
    }

    /// Twin of `stream_path_records_events` for the other recording site:
    /// the `!use_scheduler` branch of `recv_from_stream`, which
    /// `recv` / `recv_async` take for an integration-test channel (the mode
    /// `test_event_stream` builds).
    #[test]
    fn recv_path_records_events() {
        let (_node, mut events) = test_event_stream();
        let (w, path) = write_events_to_with_tempfile();
        events.write_events_to = Some(w);

        let event = events.recv();
        assert!(matches!(event, Some(Event::Stop(_))), "got {event:?}");
        drop(events);

        let v = read_back(&path);
        assert_eq!(v["recording_status"]["state"], "clean");
        let recorded = v["events"].as_array().unwrap();
        assert_eq!(recorded.len(), 1, "the Stop must be recorded: {v}");
        assert_eq!(recorded[0]["type"], "Stop");
    }

    #[test]
    fn is_empty_reflects_pending_passthrough() {
        let (_node, mut events) = test_event_stream();
        // Drain the initial Stop event so the stream is empty.
        let _ = events.recv();
        assert!(events.is_empty(), "should be empty after draining");

        // Inject a passthrough event — is_empty must now return false.
        events.push_passthrough_for_testing(Event::ParamDeleted {
            key: "k".to_string(),
        });
        assert!(
            !events.is_empty(),
            "should not be empty with pending passthrough"
        );
    }

    #[test]
    fn stream_poll_next_drains_pending_passthrough() {
        use futures::StreamExt;
        let (_node, mut events) = test_event_stream();
        // Drain the initial Stop event.
        let _ = events.recv();

        // Inject a passthrough event.
        events.push_passthrough_for_testing(Event::ParamUpdate {
            key: "threshold".to_string(),
            value: serde_json::json!(42),
        });

        // StreamExt::next() should return the passthrough event, not
        // block waiting on the underlying receiver.
        let next = futures::executor::block_on(events.next());
        match next {
            Some(Event::ParamUpdate { key, value }) => {
                assert_eq!(key, "threshold");
                assert_eq!(value, serde_json::json!(42));
            }
            other => panic!("expected ParamUpdate from passthrough, got {other:?}"),
        }
    }

    #[test]
    fn recv_async_drains_pending_passthrough_before_receiver() {
        let (_node, mut events) = test_event_stream();

        // Inject a passthrough event BEFORE the Stop in the receiver.
        events.push_passthrough_for_testing(Event::ParamDeleted {
            key: "x".to_string(),
        });

        // First recv should return the passthrough event.
        let first = events.recv();
        assert!(
            matches!(first, Some(Event::ParamDeleted { .. })),
            "expected passthrough ParamDeleted first, got {first:?}"
        );

        // Second recv should return the Stop from the receiver.
        let second = events.recv();
        assert!(
            matches!(second, Some(Event::Stop(_))),
            "expected Stop second, got {second:?}"
        );
    }

    // ---- dora-rs/dora#3197: the passthrough buffer is bounded per input ----

    /// Build an `Event::Input` for `id`, optionally tagged with a `request_id`
    /// so `carries_pattern_correlation` treats it as a correlated response.
    fn passthrough_input(id: &DataId, request_id: Option<&str>) -> Event {
        use dora_message::metadata::{Metadata, MetadataParameters, Parameter, REQUEST_ID};
        let mut params = MetadataParameters::new();
        if let Some(request_id) = request_id {
            params.insert(REQUEST_ID.into(), Parameter::String(request_id.to_string()));
        }
        let ts = dora_core::uhlc::HLC::default().new_timestamp();
        Event::Input {
            id: id.clone(),
            metadata: Metadata::from_parameters(ts, params),
            data: dora_arrow_convert::internal::from_array_ref(std::sync::Arc::new(
                arrow::array::NullArray::new(1),
            )),
        }
    }

    fn count_buffered_for(events: &EventStream, id: &DataId) -> usize {
        events
            .pending_passthrough
            .iter()
            .filter(|e| matches!(e, Event::Input { id: eid, .. } if eid == id))
            .count()
    }

    /// A node that lets pattern-aware waits own the stream and never reads
    /// events itself must not accumulate an unbounded passthrough buffer: an
    /// ordinary input stashed there is capped at its effective `queue_size`
    /// (default 10, `drop_oldest`), and the overflow is accounted as drops.
    #[test]
    fn buffer_passthrough_bounds_ordinary_inputs_per_queue_size() {
        let (_node, mut events) = test_event_stream();
        let _ = events.recv(); // drain the initial Stop

        let id = DataId::from("sensor".to_string());
        let cap = 10; // unconfigured input -> DEFAULT_QUEUE_SIZE, drop_oldest
        for _ in 0..(cap + 5) {
            events.buffer_passthrough(passthrough_input(&id, None));
        }

        assert_eq!(
            count_buffered_for(&events, &id),
            cap,
            "passthrough retention must be capped at the input's queue_size"
        );
        assert_eq!(
            events.drain_drop_counts().get(&id),
            Some(&5),
            "over-cap passthrough events must be counted as drops for the input"
        );
    }

    /// A `flush: true` chunk must also discard the stale chunks of its input
    /// that a pattern-aware wait already moved out of the scheduler into
    /// `pending_passthrough` — otherwise `recv()` (which drains the buffer
    /// first) hands the node chunks the flush would have dropped had no
    /// correlated wait touched them. Correlated events and other inputs'
    /// events survive, exactly as in the scheduler's own flush
    /// (dora-rs/dora#3834).
    ///
    /// The flush chunk arrives through the receiver *after* the wait returned,
    /// i.e. it is still in the channel when the node calls `recv()` — the
    /// timing of #3834's steps 4–5.
    #[test]
    fn flush_discards_stale_passthrough_chunks() {
        check_flush_discards_stale_passthrough_chunks(|events| {
            std::iter::from_fn(|| events.recv()).collect()
        });
    }

    /// Same through `StreamExt::next()`, which must drain the buffered chunks
    /// exactly like `recv()` does.
    #[test]
    fn flush_discards_stale_passthrough_chunks_via_stream() {
        check_flush_discards_stale_passthrough_chunks(|events| {
            std::iter::from_fn(|| futures::executor::block_on(futures::StreamExt::next(events)))
                .collect()
        });
    }

    fn check_flush_discards_stale_passthrough_chunks(
        receive_all: impl FnOnce(&mut EventStream) -> Vec<Event>,
    ) {
        use crate::event_stream::thread::EventItem;
        use dora_message::metadata::{FLUSH, Metadata, MetadataParameters, Parameter};

        let (_node, mut events) = test_event_stream();
        let _ = events.recv(); // drain the initial Stop
        let (tx, rx) = tokio::sync::mpsc::channel(8);
        events.receiver = rx;
        events.stop_received = false;
        events.use_scheduler = true;

        let audio = DataId::from("audio".to_string());
        let other = DataId::from("other".to_string());
        events.buffer_passthrough(passthrough_input(&audio, None)); // A1
        events.buffer_passthrough(passthrough_input(&audio, Some("req-1")));
        events.buffer_passthrough(passthrough_input(&other, None));
        events.buffer_passthrough(passthrough_input(&audio, None)); // A2

        let mut params = MetadataParameters::new();
        params.insert(FLUSH.into(), Parameter::Bool(true));
        tx.try_send(EventItem::ZenohInput {
            id: audio.clone(),
            metadata: std::sync::Arc::new(Metadata::from_parameters(
                dora_core::uhlc::HLC::default().new_timestamp(),
                params,
            )),
            data: ZenohPayload::Settled({
                use arrow::array::Array;
                arrow::array::Int32Array::from(vec![3]).into_data()
            }),
        })
        .unwrap();
        drop(tx);

        let correlated = |e: &Event| {
            matches!(e, Event::Input { metadata, .. }
                if dora_message::metadata::carries_pattern_correlation(&metadata.parameters))
        };
        let is_flush = |e: &Event| {
            matches!(e, Event::Input { metadata, .. }
                if dora_message::metadata::get_bool_param(&metadata.parameters, FLUSH) == Some(true))
        };
        let received = receive_all(&mut events);
        assert_eq!(
            received.len(),
            3,
            "only the correlated audio event, the other input and the flush chunk \
             may be delivered, got {received:?}"
        );
        assert!(
            matches!(&received[0], Event::Input { id, .. } if id == &audio)
                && correlated(&received[0]),
            "the correlated audio response must survive the flush"
        );
        assert!(
            matches!(&received[1], Event::Input { id, .. } if id == &other),
            "a flush on `audio` must not touch other inputs"
        );
        assert!(
            matches!(&received[2], Event::Input { id, .. } if id == &audio)
                && is_flush(&received[2]),
            "the flush chunk itself must be delivered"
        );
    }

    /// The passthrough bound honours the same correlation preference the
    /// scheduler uses: when the buffer for an input is full of correlated
    /// responses, an incoming ordinary event on that input is dropped rather
    /// than a correlation — a client waiting on a `request_id` never loses its
    /// response to unrelated traffic.
    #[test]
    fn buffer_passthrough_preserves_correlated_over_ordinary() {
        use dora_message::metadata::{REQUEST_ID, get_string_param};

        let (_node, mut events) = test_event_stream();
        let _ = events.recv();

        let id = DataId::from("svc".to_string());
        let cap = 10;

        for i in 0..cap {
            events.buffer_passthrough(passthrough_input(&id, Some(&format!("req-{i}"))));
        }
        // Flood with ordinary events on the same input.
        for _ in 0..20 {
            events.buffer_passthrough(passthrough_input(&id, None));
        }

        let correlated = events
            .pending_passthrough
            .iter()
            .filter(|e| {
                matches!(e, Event::Input { metadata, .. }
                if get_string_param(&metadata.parameters, REQUEST_ID).is_some())
            })
            .count();
        assert_eq!(
            correlated, cap,
            "every correlated response must be preserved"
        );
        assert_eq!(
            events.pending_passthrough.len(),
            cap,
            "ordinary floods must not push the buffer past the cap"
        );
    }

    /// A buffered `Stop` has no input id and must never be evicted by an input
    /// flooding the buffer — mirroring the scheduler, where `Stop` is
    /// eviction-immune.
    #[test]
    fn buffer_passthrough_never_drops_stop() {
        let (_node, mut events) = test_event_stream();
        let _ = events.recv();

        events.buffer_passthrough(Event::Stop(StopCause::Manual));

        let id = DataId::from("flood".to_string());
        for _ in 0..30 {
            events.buffer_passthrough(passthrough_input(&id, None));
        }

        assert!(
            events
                .pending_passthrough
                .iter()
                .any(|e| matches!(e, Event::Stop(_))),
            "a buffered Stop must survive an input flood"
        );
        assert_eq!(
            count_buffered_for(&events, &id),
            10,
            "the flooding input is still capped at its queue_size"
        );
    }

    /// Non-input control events (a flapping upstream's `NodeRestarted`,
    /// `Reload`, `ParamUpdate`, …) that a pattern-aware wait keeps stashing are
    /// also bounded — otherwise a never-reading node grows the buffer without
    /// limit even though no input is involved (dora-rs/dora#3197). `Stop` still
    /// survives.
    #[test]
    fn buffer_passthrough_bounds_control_events() {
        let (_node, mut events) = test_event_stream();
        let _ = events.recv();

        // One eviction-immune `Stop` plus a control-event flood. The cap counts
        // the `Stop` (as the scheduler's `NON_INPUT_EVENT` queue length does),
        // so the bucket settles at `cap` = 1 `Stop` + (cap - 1) `Reload`s.
        events.buffer_passthrough(Event::Stop(StopCause::Manual));
        let pushed_reloads = NON_INPUT_EVENT_QUEUE_SIZE + 25;
        for _ in 0..pushed_reloads {
            events.buffer_passthrough(Event::Reload { operator_id: None });
        }

        let non_input = events
            .pending_passthrough
            .iter()
            .filter(|e| !matches!(e, Event::Input { .. }))
            .count();
        assert_eq!(
            non_input, NON_INPUT_EVENT_QUEUE_SIZE,
            "buffered control events must be capped at the non-input limit"
        );
        assert!(
            events
                .pending_passthrough
                .iter()
                .any(|e| matches!(e, Event::Stop(_))),
            "Stop must survive a control-event flood"
        );
        let expected_drops = (pushed_reloads + 1 - NON_INPUT_EVENT_QUEUE_SIZE) as u64;
        assert_eq!(
            events
                .drain_drop_counts()
                .get(&DataId::from(super::scheduler::NON_INPUT_EVENT.to_string())),
            Some(&expected_drops),
            "control-event overflow must be accounted under the non-input key"
        );
    }

    /// Regression: a pattern-aware wait (`recv_service_response`) must make
    /// progress when a non-matching event arrives *before* the correlated
    /// response.
    ///
    /// The wait loop buffers every non-matching event into
    /// `pending_passthrough` so the caller's own event loop can still see it.
    /// Before the fix the loop pumped the stream via `recv_async`, which
    /// drains `pending_passthrough` first — so it kept re-serving the buffered
    /// non-matching event, re-buffering it, and spinning forever without ever
    /// reading the response off the receiver. Every such call pinned a CPU core
    /// and returned `Timeout`. The fix pumps via `recv_from_stream`, which
    /// bypasses the passthrough buffer.
    #[test]
    fn recv_service_response_matches_after_non_matching_event() {
        // Delivered FIFO (integration tests disable the reordering scheduler):
        // the non-matching "sensor" input, then the correlated "response".
        let events = vec![
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Input {
                    id: "sensor".parse().unwrap(),
                    metadata: None,
                    data: None,
                },
            },
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Input {
                    id: "response".parse().unwrap(),
                    metadata: Some(request_id_params("req-1")),
                    data: None,
                },
            },
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Stop,
            },
        ];
        let inputs = TestingInput::Input(IntegrationTestInput::new(
            "test-node".parse().unwrap(),
            events,
        ));
        let (tx, _rx) = crate::integration_testing::output_channel();
        let outputs = TestingOutput::ToChannel(tx);
        let options = TestingOptions {
            skip_output_time_offsets: true,
        };
        let (_node, mut events) = crate::DoraNode::init_testing(inputs, outputs, options).unwrap();

        let server = NodeId::from("calc".to_string());
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &server,
            Duration::from_secs(5),
        ));
        match response {
            Ok(Event::Input { id, .. }) => assert_eq!(id.as_str(), "response"),
            other => panic!("expected the correlated response Input, got {other:?}"),
        }

        // The non-matching "sensor" input must not be lost — it is replayed
        // to the caller's own event loop after the wait returns.
        let buffered = events.recv();
        assert!(
            matches!(&buffered, Some(Event::Input { id, .. }) if id.as_str() == "sensor"),
            "expected the buffered non-matching 'sensor' input, got {buffered:?}"
        );
    }

    /// Regression: a pattern-aware wait must find its correlated response even
    /// when a *previous* wait already buffered it.
    ///
    /// This is the pipelined / out-of-order case: two requests are in flight,
    /// and `req-2`'s response arrives before `req-1`'s. The wait for `req-1`
    /// buffers `resp-2` into `pending_passthrough` as non-matching, then
    /// returns `resp-1`. The subsequent wait for `req-2` must return the
    /// already-buffered `resp-2` — the wait loop pumps `recv_from_stream`,
    /// which never reads `pending_passthrough`, so `wait_for_correlation`
    /// scans the buffer for a match before reading the stream. Without that
    /// scan the buffered response is invisible and the wait wrongly times out.
    #[test]
    fn recv_service_response_matches_buffered_response_from_prior_wait() {
        // Delivered FIFO: `resp-2` arrives before `resp-1`, then `Stop`.
        let events = vec![
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Input {
                    id: "response".parse().unwrap(),
                    metadata: Some(request_id_params("req-2")),
                    data: None,
                },
            },
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Input {
                    id: "response".parse().unwrap(),
                    metadata: Some(request_id_params("req-1")),
                    data: None,
                },
            },
            TimedIncomingEvent {
                time_offset_secs: 0.0,
                event: IncomingEvent::Stop,
            },
        ];
        let inputs = TestingInput::Input(IntegrationTestInput::new(
            "test-node".parse().unwrap(),
            events,
        ));
        let (tx, _rx) = crate::integration_testing::output_channel();
        let outputs = TestingOutput::ToChannel(tx);
        let options = TestingOptions {
            skip_output_time_offsets: true,
        };
        let (_node, mut events) = crate::DoraNode::init_testing(inputs, outputs, options).unwrap();

        let server = NodeId::from("calc".to_string());
        let request_id_of = |event: &Event| match event {
            Event::Input { metadata, .. } => dora_message::metadata::get_string_param(
                &metadata.parameters,
                dora_message::metadata::REQUEST_ID,
            )
            .map(str::to_owned),
            _ => None,
        };

        // Wait for `req-1`: reads `resp-2` (buffered as non-matching), then
        // returns `resp-1`.
        let first = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &server,
            Duration::from_secs(5),
        ));
        match &first {
            Ok(event) => assert_eq!(request_id_of(event).as_deref(), Some("req-1")),
            other => panic!("expected the req-1 response, got {other:?}"),
        }

        // Wait for `req-2`: `resp-2` is already in `pending_passthrough`, so
        // this must return it from the buffer rather than time out.
        let second = futures::executor::block_on(events.recv_service_response(
            "req-2",
            &server,
            Duration::from_secs(5),
        ));
        match &second {
            Ok(event) => assert_eq!(request_id_of(event).as_deref(), Some("req-2")),
            other => panic!("expected the buffered req-2 response, got {other:?}"),
        }
    }

    /// Regression: a pattern-aware wait must return a reply that was queued
    /// together with a `Stop`.
    ///
    /// The scheduler hands out control events before inputs, so when the
    /// server's reply and a `Stop` (e.g. the `AllInputsClosed` a one-shot
    /// server's exit triggers, or a `dora stop`) are queued at the same time,
    /// the wait sees the `Stop` first. It used to return `StreamEnded` right
    /// there, reporting an answered request as unanswered while the reply sat
    /// in the scheduler. The `Stop` must still reach the caller's own loop.
    #[test]
    fn recv_service_response_finds_reply_queued_behind_stop() {
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_with_params_for_testing("response", request_id_params("req-1"));
        events.push_scheduler_stop_for_testing();

        let server = NodeId::from("calc".to_string());
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &server,
            Duration::from_secs(5),
        ));
        match response {
            Ok(Event::Input { id, .. }) => assert_eq!(id.as_str(), "response"),
            other => panic!("expected the reply queued behind Stop, got {other:?}"),
        }

        // The `Stop` the wait read first is replayed to the caller's loop.
        assert!(matches!(events.recv(), Some(Event::Stop(_))));
        assert!(events.recv().is_none(), "nothing may follow the Stop");
    }

    /// With no reply queued, a wait that reads `Stop` still ends with
    /// `StreamEnded` instead of waiting out its timeout.
    #[test]
    fn recv_service_response_after_stop_without_reply_is_stream_ended() {
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_for_testing("sensor");
        events.push_scheduler_stop_for_testing();

        let server = NodeId::from("calc".to_string());
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &server,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(response, Err(PatternError::StreamEnded)),
            "expected StreamEnded, got {response:?}"
        );

        // Both events the wait buffered reach the caller, `Stop` first.
        assert!(matches!(events.recv(), Some(Event::Stop(_))));
        assert!(matches!(&events.recv(), Some(Event::Input { id, .. }) if id.as_str() == "sensor"));
        assert!(events.recv().is_none());
    }

    /// A wait must end as soon as the expected server is reported failed: the
    /// daemon sends `NodeFailed` only for a node it will not restart, so no
    /// reply can follow. Waiting on for the timeout instead would never end
    /// with `Duration::MAX` while any other input keeps the stream open.
    #[test]
    fn recv_service_response_ends_when_expected_server_fails() {
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_event_for_testing(calc_failed());

        let server = NodeId::from("calc".to_string());
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &server,
            Duration::from_secs(5),
        ));
        match response {
            Err(PatternError::StreamError(msg)) => {
                assert!(msg.contains("`calc` failed"), "unexpected message: {msg}");
                assert!(
                    msg.contains("exited with code 1"),
                    "unexpected message: {msg}"
                );
            }
            other => panic!("expected StreamError for the failed server, got {other:?}"),
        }

        // The `NodeFailed` still reaches the caller's own loop.
        assert!(matches!(
            events.recv(),
            Some(Event::NodeFailed { source_node_id, .. }) if source_node_id.as_ref() == "calc"
        ));
    }

    /// A reply the server sent just before it
    /// failed is queued behind the `NodeFailed`, which the scheduler serves
    /// first. The wait must still return that reply — now, and on a later
    /// call — rather than report the failure.
    #[test]
    fn recv_service_response_returns_a_reply_queued_before_the_failure() {
        let calc = NodeId::from("calc".to_string());
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_with_params_for_testing("response", request_id_params("req-1"));
        events.push_scheduler_input_with_params_for_testing("response", request_id_params("req-2"));
        events.push_scheduler_event_for_testing(calc_failed());

        let first = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&first, Ok(Event::Input { id, .. }) if id.as_str() == "response"),
            "expected the reply queued before the failure, got {first:?}"
        );
        // `req-2`'s reply was buffered while looking; the server is known to
        // have failed, but the buffered reply still wins.
        let second = futures::executor::block_on(events.recv_service_response(
            "req-2",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&second, Ok(Event::Input { .. })),
            "expected the buffered req-2 reply, got {second:?}"
        );
        // With no reply left, the failure is reported.
        let third = futures::executor::block_on(events.recv_service_response(
            "req-3",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&third, Err(PatternError::StreamError(_))),
            "expected StreamError once no reply is queued, got {third:?}"
        );
        // The `NodeFailed` itself still reaches the caller's loop.
        assert!(matches!(events.recv(), Some(Event::NodeFailed { .. })));
    }

    /// A reply the server sent just before it crashed and was restarted is
    /// queued behind the `NodeRestarted`, which the scheduler serves first.
    /// The wait must return that reply, as it does for `NodeFailed`, rather
    /// than tell the caller to resend a request the server already answered.
    #[test]
    fn recv_service_response_returns_a_reply_queued_before_the_restart() {
        let calc = NodeId::from("calc".to_string());
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_with_params_for_testing("response", request_id_params("req-1"));
        events.push_scheduler_event_for_testing(
            dora_message::daemon_to_node::NodeEvent::NodeRestarted { id: calc.clone() },
        );

        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&response, Ok(Event::Input { id, .. }) if id.as_str() == "response"),
            "expected the reply queued before the restart, got {response:?}"
        );
        // The `NodeRestarted` itself still reaches the caller's loop.
        assert!(matches!(events.recv(), Some(Event::NodeRestarted { .. })));
        // ...and since the caller has now seen it, a wait on a request sent
        // to the new instance is not told about that restart again.
        let response = futures::executor::block_on(events.recv_service_response(
            "req-2",
            &calc,
            Duration::from_millis(100),
        ));
        assert!(
            !matches!(&response, Err(PatternError::ServerRestarted(_))),
            "a restart the caller already received must not be reported, got {response:?}"
        );

        // With no reply queued, the restart is still reported.
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_event_for_testing(
            dora_message::daemon_to_node::NodeEvent::NodeRestarted { id: calc.clone() },
        );
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&response, Err(PatternError::ServerRestarted(id)) if id == "calc"),
            "expected ServerRestarted, got {response:?}"
        );
    }

    /// A pipelined request the old instance never answered must still learn of
    /// the restart: when the first wait returns a reply queued behind the
    /// `NodeRestarted`, the next wait on that server reports the restart
    /// instead of waiting out its whole timeout.
    #[test]
    fn restart_hidden_by_a_queued_reply_is_reported_to_the_next_wait() {
        let calc = NodeId::from("calc".to_string());
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_with_params_for_testing("response", request_id_params("req-1"));
        events.push_scheduler_event_for_testing(
            dora_message::daemon_to_node::NodeEvent::NodeRestarted { id: calc.clone() },
        );

        let first = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(matches!(&first, Ok(Event::Input { .. })), "got {first:?}");

        let start = std::time::Instant::now();
        let second = futures::executor::block_on(events.recv_service_response(
            "req-2",
            &calc,
            Duration::from_secs(30),
        ));
        assert!(
            matches!(&second, Err(PatternError::ServerRestarted(id)) if id == "calc"),
            "expected ServerRestarted for the unanswered request, got {second:?}"
        );
        assert!(start.elapsed() < Duration::from_secs(5), "must fail fast");
        // Reported once: the `NodeRestarted` still reaches the caller's loop.
        assert!(matches!(events.recv(), Some(Event::NodeRestarted { .. })));
    }

    /// Draining the queue after a server failure must keep
    /// the post-`Stop` contract — one `Stop`, then only already-queued inputs,
    /// never a second `Stop` or other control events.
    #[test]
    fn server_failure_drain_delivers_nothing_but_inputs_after_stop() {
        use dora_message::daemon_to_node::NodeEvent;
        let calc = NodeId::from("calc".to_string());
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_event_for_testing(calc_failed());
        events.push_scheduler_event_for_testing(NodeEvent::Stop);
        events.push_scheduler_event_for_testing(NodeEvent::Stop);

        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&response, Err(PatternError::StreamError(_))),
            "expected StreamError for the failed server, got {response:?}"
        );

        let mut rest = Vec::new();
        while let Some(event) = events.recv() {
            rest.push(event);
        }
        let stops = rest.iter().filter(|e| matches!(e, Event::Stop(_))).count();
        assert_eq!(stops, 1, "exactly one Stop must be delivered, got {rest:?}");
        let after_stop = rest
            .iter()
            .skip_while(|e| !matches!(e, Event::Stop(_)))
            .skip(1)
            .filter(|e| !matches!(e, Event::Input { .. }))
            .count();
        assert_eq!(after_stop, 0, "only inputs may follow Stop, got {rest:?}");
    }

    fn calc_failed() -> dora_message::daemon_to_node::NodeEvent {
        dora_message::daemon_to_node::NodeEvent::NodeFailed {
            affected_input_ids: vec![DataId::from("response".to_string())],
            error: "exited with code 1".to_string(),
            source_node_id: NodeId::from("calc".to_string()),
        }
    }

    /// A server failure already seen — here consumed by the caller's own loop —
    /// must still end a later wait on that server: the stream delivers the
    /// `NodeFailed` only once. A later restart of the server clears it.
    #[test]
    fn recv_service_response_remembers_a_server_failure_seen_earlier() {
        let calc = NodeId::from("calc".to_string());
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_event_for_testing(calc_failed());
        assert!(matches!(events.recv(), Some(Event::NodeFailed { .. })));

        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_secs(5),
        ));
        assert!(
            matches!(&response, Err(PatternError::StreamError(msg)) if msg.contains("`calc` failed")),
            "expected StreamError for the already-failed server, got {response:?}"
        );

        // Fresh stream: the testing input's own `Stop` may follow the first
        // wait, and nothing is read after `Stop`.
        let (_node, mut events) = test_event_stream();
        events.push_scheduler_event_for_testing(calc_failed());
        events.push_scheduler_event_for_testing(
            dora_message::daemon_to_node::NodeEvent::NodeRestarted { id: calc.clone() },
        );
        assert!(matches!(events.recv(), Some(Event::NodeFailed { .. })));
        assert!(matches!(events.recv(), Some(Event::NodeRestarted { .. })));
        let response = futures::executor::block_on(events.recv_service_response(
            "req-1",
            &calc,
            Duration::from_millis(200),
        ));
        assert!(
            !matches!(&response, Err(PatternError::StreamError(_))),
            "a restart after the failure must clear it, got {response:?}"
        );
    }

    /// After a `Stop` event is delivered, subsequent `recv` calls must
    /// return `None` so the node can exit cleanly even when zenoh
    /// subscriber threads still hold clones of the event channel
    /// sender (which would otherwise keep the receiver open).
    #[test]
    fn recv_returns_none_after_stop() {
        let (_node, mut events) = test_event_stream();

        // First recv delivers the seeded Stop.
        let first = events.recv();
        assert!(matches!(first, Some(Event::Stop(_))));

        // Second recv must return None even though the underlying
        // receiver may still have live senders.
        let second = events.recv();
        assert!(
            second.is_none(),
            "recv must return None after Stop, got {second:?}"
        );
    }

    /// #2027: the scheduler gives `Stop` (a NON_INPUT_EVENT) strict priority
    /// over buffered inputs, so an input enqueued before `Stop` is still in the
    /// scheduler when `Stop` is delivered. `recv` must drain that input before
    /// closing rather than dropping it silently (the previous `return None`
    /// after `stop_received` lost it).
    #[test]
    fn recv_drains_buffered_scheduler_inputs_after_stop() {
        let (_node, mut events) = test_event_stream();

        // Deliver the seeded Stop (sets `stop_received`).
        assert!(matches!(events.recv(), Some(Event::Stop(_))));

        // Simulate the input the scheduler held back behind the prioritized Stop.
        events.push_scheduler_input_for_testing("cam");

        let drained = events.recv();
        assert!(
            matches!(&drained, Some(Event::Input { id, .. }) if id.as_str() == "cam"),
            "buffered input must be drained after Stop, got {drained:?}"
        );

        // Once the scheduler is empty the stream closes.
        assert!(
            events.recv().is_none(),
            "stream must close after draining buffered inputs"
        );
    }

    /// Inputs left in the scheduler by `recv`/`try_recv` or the pattern-aware
    /// wait helpers (which drain the receiver into it) must still come out of
    /// `StreamExt::next()`; `poll_next` used to only poll the receiver, so a
    /// node mixing the two APIs silently lost them.
    #[test]
    fn stream_next_delivers_inputs_buffered_in_scheduler() {
        use futures::{FutureExt, StreamExt};

        let (_node, mut events) = test_event_stream();
        events.push_scheduler_input_for_testing("cam");

        let next = events.next().now_or_never();
        assert!(
            matches!(&next, Some(Some(Event::Input { id, .. })) if id.as_str() == "cam"),
            "buffered input must be delivered by the Stream path, got {next:?}"
        );
    }

    /// The Stream path must drain buffered inputs after `Stop` exactly like
    /// `recv` does (see `recv_drains_buffered_scheduler_inputs_after_stop`).
    #[test]
    fn stream_next_drains_buffered_inputs_after_stop() {
        use futures::{FutureExt, StreamExt};

        let (_node, mut events) = test_event_stream();
        assert!(matches!(events.recv(), Some(Event::Stop(_))));
        events.push_scheduler_stop_for_testing();
        events.push_scheduler_input_for_testing("cam");

        let drained = events.next().now_or_never();
        assert!(
            matches!(&drained, Some(Some(Event::Input { id, .. })) if id.as_str() == "cam"),
            "buffered input must be drained after Stop, got {drained:?}"
        );
        assert!(
            matches!(events.next().now_or_never(), Some(None)),
            "stream must close after draining buffered inputs"
        );
    }

    /// #2027 review (P2): the post-Stop drain must deliver buffered *inputs*
    /// only. A non-input control event buffered behind Stop (e.g. a second
    /// `Stop`) must NOT be re-delivered to a loop-until-`None` caller.
    #[test]
    fn recv_after_stop_skips_trailing_control_events() {
        let (_node, mut events) = test_event_stream();

        // Deliver the seeded Stop (sets `stop_received`).
        assert!(matches!(events.recv(), Some(Event::Stop(_))));

        // Buffer a trailing Stop AND a real input behind it. The scheduler
        // prioritizes the Stop (NON_INPUT), so the drain meets it first.
        events.push_scheduler_stop_for_testing();
        events.push_scheduler_input_for_testing("cam");

        // The drain must skip the trailing Stop and return only the input...
        let drained = events.recv();
        assert!(
            matches!(&drained, Some(Event::Input { id, .. }) if id.as_str() == "cam"),
            "expected the buffered input, not a re-delivered Stop, got {drained:?}"
        );
        // ...then close (no second Stop ever surfaces).
        assert!(events.recv().is_none(), "stream must close after the input");
    }

    /// The post-`Stop` scheduler drain must run the same first-message
    /// bookkeeping (`note_produced_event`) as the normal receive path — the two
    /// paths are documented to stay in lockstep (dora-rs/adora#172, #174). An
    /// input buffered before `Stop` and drained after it used to be returned
    /// directly, bypassing that call, so its one-shot first-message type check
    /// was never consumed and a type mismatch on such an input never warned.
    /// Regression guard: reverting the fix (returning the item without
    /// `note_produced_event`) leaves the check armed and fails this test.
    #[test]
    fn post_stop_drain_runs_first_message_type_check() {
        use crate::event_stream::thread::EventItem;
        use dora_message::metadata::Metadata;

        let (_node, mut events) = test_event_stream();
        let id = DataId::from("cam".to_string());
        events
            .input_type_checks
            .insert(id.clone(), arrow_schema::DataType::Int32);

        // Deliver the seeded Stop (sets `stop_received`).
        assert!(matches!(events.recv(), Some(Event::Stop(_))));

        // An input the scheduler held back behind the prioritized Stop, carrying
        // a real (non-`Null`) typed payload so the one-shot check is consumed.
        events.use_scheduler = true;
        events.scheduler.add_event(EventItem::ZenohInput {
            id: id.clone(),
            metadata: std::sync::Arc::new(Metadata::new(
                dora_core::uhlc::HLC::default().new_timestamp(),
            )),
            data: ZenohPayload::Settled({
                use arrow::array::Array;
                arrow::array::Int32Array::from(vec![1]).into_data()
            }),
        });

        let drained = events.recv();
        assert!(
            matches!(&drained, Some(Event::Input { id: got, .. }) if got == &id),
            "buffered input must be drained after Stop, got {drained:?}"
        );
        assert!(
            !events.input_type_checks.contains_key(&id),
            "the post-Stop drain must consume the one-shot type check, \
             staying in lockstep with the normal receive path"
        );
    }

    /// The zenoh receive path is Arrow-IPC-only. An empty payload is a
    /// metadata-only message and maps to the unit array; a non-empty payload is
    /// a self-describing IPC stream and round-trips to its original array (with
    /// no type sidecar involved).
    #[test]
    fn zenoh_payload_ipc_roundtrip_and_empty_is_unit() {
        use crate::arrow_utils::ipc_encode::{
            InputDecoder, encode_ipc_into_data, ipc_fast_path_len_data,
        };
        use arrow::array::{Array, Int32Array};

        // A standalone full stream (no SCHEMA_HASH parameter) decodes directly.
        let metadata =
            dora_message::metadata::Metadata::new(dora_core::uhlc::HLC::default().new_timestamp());
        let mut decoder = InputDecoder::new();

        // Empty payload -> unit array (metadata-only message).
        let unit = decode_zenoh_sample(&mut decoder, &metadata, zenoh::bytes::ZBytes::new())
            .unwrap()
            .unwrap();
        assert_eq!(
            unit.data_type(),
            &arrow_schema::DataType::Null,
            "empty payload maps to the unit array"
        );

        // Non-empty IPC payload round-trips to the original array.
        let data = Int32Array::from(vec![10, 20, 30]).into_data();
        let len = ipc_fast_path_len_data(&data).expect("primitive is fast-path eligible");
        let mut buf = vec![0u8; len];
        encode_ipc_into_data(&data, &mut buf).unwrap();

        let decoded = decode_zenoh_sample(&mut decoder, &metadata, zenoh::bytes::ZBytes::from(buf))
            .unwrap()
            .unwrap();
        assert_eq!(decoded.data_type(), &arrow_schema::DataType::Int32);
        assert_eq!(&decoded, &data);
    }

    /// A corrupt full stream from a peer that makes arrow-ipc panic is an error
    /// for that one message, not a panic (which the subscriber callback would
    /// turn into a fatal error), and the next valid message still decodes
    /// (#3863).
    #[test]
    fn corrupt_full_stream_on_zenoh_is_an_error_and_decoding_continues() {
        use crate::arrow_utils::ipc_encode::{
            InputDecoder, encode_ipc_into_data, ipc_fast_path_len_data,
        };
        use arrow::array::{Array, Int32Array};

        let hex = "ffffffff320000001000000000000a0000000000090004000a00000000000000000100000000000000000000000000000000000000000000000000";
        let corrupt: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect();
        let metadata =
            dora_message::metadata::Metadata::new(dora_core::uhlc::HLC::default().new_timestamp());
        let mut decoder = InputDecoder::new();

        let err = decode_zenoh_sample(&mut decoder, &metadata, zenoh::bytes::ZBytes::from(corrupt))
            .unwrap_err()
            .to_string();
        assert!(err.contains("the decoder panicked: "), "got: {err}");

        let data = Int32Array::from(vec![1, 2, 3]).into_data();
        let mut buf = vec![0u8; ipc_fast_path_len_data(&data).unwrap()];
        encode_ipc_into_data(&data, &mut buf).unwrap();
        let decoded = decode_zenoh_sample(&mut decoder, &metadata, zenoh::bytes::ZBytes::from(buf))
            .unwrap()
            .unwrap();
        assert_eq!(&decoded, &data);
    }

    /// A full self-describing stream on the data topic must prime the per-input
    /// decoder in-band: the schema-less batches that follow decode against it
    /// without any `@schema`-plane delivery. This is what makes the producer's
    /// "full stream until the schema is confirmed published" strategy race-free
    /// — data-plane puts share one publisher, so zenoh preserves their order,
    /// while the separate `@schema` plane can lose the race with an express
    /// batch (dora-rs/dora#2366 review: first-message QoS race).
    #[test]
    fn full_stream_primes_decoder_in_band_for_schema_less_batches() {
        use crate::arrow_utils::ipc_encode::{
            InputDecoder, batch_fast_path_len_data, encode_batch_into_data, encode_ipc_into_data,
            ipc_fast_path_len_data, schema_block_len,
        };
        use arrow::array::{Array, Int32Array};
        use dora_message::metadata::{Metadata, Parameter, SCHEMA_HASH};

        let hlc = dora_core::uhlc::HLC::default();
        let mut decoder = InputDecoder::new();

        // Message 1: full stream (no SCHEMA_HASH), as the producer sends while
        // the schema is not yet confirmed published on the `@schema` plane.
        let first = Int32Array::from(vec![1, 2]).into_data();
        let mut full = vec![0u8; ipc_fast_path_len_data(&first).unwrap()];
        encode_ipc_into_data(&first, &mut full).unwrap();
        let block = schema_block_len(&full).unwrap();
        let hash = dora_message::metadata::fnv1a(&full[..block]);

        let plain = Metadata::new(hlc.new_timestamp());
        let got = decode_zenoh_sample(&mut decoder, &plain, zenoh::bytes::ZBytes::from(full))
            .unwrap()
            .unwrap();
        assert_eq!(&got, &first);

        // Message 2: schema-less batch tagged with the schema hash. No
        // `set_schema` call happened — decoding must succeed purely from the
        // in-band priming above.
        let second = Int32Array::from(vec![3]).into_data();
        let mut batch = vec![0u8; batch_fast_path_len_data(&second).unwrap()];
        encode_batch_into_data(&second, &mut batch).unwrap();
        let mut tagged = Metadata::new(hlc.new_timestamp());
        tagged
            .parameters
            .insert(SCHEMA_HASH.to_string(), Parameter::Integer(hash as i64));

        let got = decode_zenoh_sample(&mut decoder, &tagged, zenoh::bytes::ZBytes::from(batch))
            .unwrap()
            .expect("schema-less batch must decode against the in-band-primed decoder");
        assert_eq!(&got, &second);
    }

    /// Service/action full streams (pattern-correlated) are excluded from
    /// schema-once and must NOT prime the decoder in-band: a server multiplexes
    /// per-request schemas through one output, and letting those prime the
    /// decoder would churn the retained schema set for no benefit.
    #[test]
    fn pattern_correlated_full_stream_does_not_prime_in_band() {
        use crate::arrow_utils::ipc_encode::{
            InputDecoder, batch_fast_path_len_data, encode_batch_into_data, encode_ipc_into_data,
            ipc_fast_path_len_data, schema_block_len,
        };
        use arrow::array::{Array, Int32Array};
        use dora_message::metadata::{Metadata, Parameter, REQUEST_ID, SCHEMA_HASH};

        let hlc = dora_core::uhlc::HLC::default();
        let mut decoder = InputDecoder::new();

        let reply = Int32Array::from(vec![7]).into_data();
        let mut full = vec![0u8; ipc_fast_path_len_data(&reply).unwrap()];
        encode_ipc_into_data(&reply, &mut full).unwrap();
        let block = schema_block_len(&full).unwrap();
        let hash = dora_message::metadata::fnv1a(&full[..block]);

        // A service reply (request_id) decodes standalone…
        let mut service = Metadata::new(hlc.new_timestamp());
        service
            .parameters
            .insert(REQUEST_ID.to_string(), Parameter::String("req-1".into()));
        let got = decode_zenoh_sample(&mut decoder, &service, zenoh::bytes::ZBytes::from(full))
            .unwrap()
            .unwrap();
        assert_eq!(&got, &reply);

        // …but must not have primed the decoder for its schema hash.
        let batch_array = Int32Array::from(vec![8]).into_data();
        let mut batch = vec![0u8; batch_fast_path_len_data(&batch_array).unwrap()];
        encode_batch_into_data(&batch_array, &mut batch).unwrap();
        let mut tagged = Metadata::new(hlc.new_timestamp());
        tagged
            .parameters
            .insert(SCHEMA_HASH.to_string(), Parameter::Integer(hash as i64));
        assert!(
            decode_zenoh_sample(&mut decoder, &tagged, zenoh::bytes::ZBytes::from(batch))
                .unwrap()
                .is_none(),
            "a pattern-correlated stream must not prime the schema-once decoder"
        );
    }

    /// Internal wire-protocol keys (`_schema_hash`, `_framing`) must be
    /// stripped from the metadata handed to user code — on both the zenoh and
    /// the daemon receive paths. A forwarded `_schema_hash` would otherwise
    /// ride onto a large/service output (which does not overwrite it) and make
    /// receivers hash-mismatch and silently drop the message
    /// (dora-rs/dora#2366 review).
    #[test]
    fn internal_wire_keys_are_stripped_from_user_visible_metadata() {
        use dora_message::metadata::{
            FRAMING, FRAMING_ARROW_IPC, Metadata, Parameter, SCHEMA_HASH,
        };

        let hlc = dora_core::uhlc::HLC::default();
        let mut metadata = Metadata::new(hlc.new_timestamp());
        metadata
            .parameters
            .insert(SCHEMA_HASH.to_string(), Parameter::Integer(42));
        metadata.parameters.insert(
            FRAMING.to_string(),
            Parameter::String(FRAMING_ARROW_IPC.to_string()),
        );
        metadata
            .parameters
            .insert("user_key".to_string(), Parameter::Integer(7));

        // Zenoh receive path.
        let zenoh_item = EventItem::ZenohInput {
            id: DataId::from("in".to_string()),
            metadata: Arc::new(metadata.clone()),
            data: ZenohPayload::Settled({
                use arrow::array::Array;
                arrow::array::Int32Array::from(vec![1]).into_data()
            }),
        };
        let Event::Input {
            metadata: user_metadata,
            ..
        } = EventStream::convert_event_item(zenoh_item)
        else {
            panic!("expected an input event");
        };
        assert!(!user_metadata.parameters.contains_key(SCHEMA_HASH));
        assert!(!user_metadata.parameters.contains_key(FRAMING));
        assert_eq!(
            user_metadata.parameters.get("user_key"),
            Some(&Parameter::Integer(7)),
            "user-provided keys must survive the strip"
        );

        // Daemon receive path.
        let daemon_item = EventItem::NodeEvent {
            event: dora_message::daemon_to_node::NodeEvent::Input {
                id: DataId::from("in".to_string()),
                metadata: Arc::new(metadata),
                data: None,
            },
        };
        let Event::Input {
            metadata: user_metadata,
            ..
        } = EventStream::convert_event_item(daemon_item)
        else {
            panic!("expected an input event");
        };
        assert!(!user_metadata.parameters.contains_key(SCHEMA_HASH));
        assert!(!user_metadata.parameters.contains_key(FRAMING));
    }

    /// A zenoh-delivered input must be serializable into the same recording
    /// JSON shape as a daemon-path input, so `write_events_to` recordings do
    /// not silently drop inputs that take the direct zenoh data plane.
    #[test]
    fn zenoh_input_serializes_into_recording_json() {
        use crate::daemon_connection::node_integration_testing::convert_arrow_input_to_json;

        let hlc = dora_core::uhlc::HLC::default();
        let start = hlc.new_timestamp();
        let metadata = Metadata::new(hlc.new_timestamp());
        let array: arrow::array::ArrayRef =
            std::sync::Arc::new(arrow::array::Int32Array::from(vec![1, 2, 3]));

        let json = convert_arrow_input_to_json(
            &DataId::from("in".to_string()),
            &metadata,
            array,
            start,
            true,
        )
        .expect("zenoh input must serialize");

        assert_eq!(json["id"], "in");
        assert!(json.contains_key("data"), "recorded event must carry data");
        assert!(
            json.contains_key("data_type"),
            "recorded event must carry data_type"
        );
        assert_eq!(
            json["data"].as_array().map(|a| a.len()),
            Some(3),
            "all array elements must be recorded"
        );
    }

    /// A zenoh input can carry a remote HLC timestamp that predates this node's
    /// `start_timestamp`. The recording must clamp the offset to zero instead of
    /// underflowing the NTP64 subtraction (a debug panic that would kill the
    /// event loop, or a release wraparound to a garbage offset).
    #[test]
    fn zenoh_input_with_earlier_timestamp_does_not_underflow() {
        use crate::daemon_connection::node_integration_testing::convert_arrow_input_to_json;

        let hlc = dora_core::uhlc::HLC::default();
        // `input_ts` is created first, so it is strictly before `start`.
        let input_ts = hlc.new_timestamp();
        let start = hlc.new_timestamp();
        let metadata = Metadata::new(input_ts);
        let array: arrow::array::ArrayRef =
            std::sync::Arc::new(arrow::array::Int32Array::from(vec![1]));

        // `skip_output_time_offsets = false` exercises the time-offset path.
        let json = convert_arrow_input_to_json(
            &DataId::from("in".to_string()),
            &metadata,
            array,
            start,
            false,
        )
        .expect("recording an earlier-timestamped input must not fail");
        assert_eq!(
            json["time_offset_secs"], 0.0,
            "an input predating start must clamp to a zero offset"
        );
    }

    /// The schema-plane FatalError only fires after the grace window: the
    /// producer's periodic full-stream refresh heals an unprimed input in-band,
    /// so a node with a dead `@schema` plane must not be killed on the first
    /// dropped batch when it would recover within seconds.
    #[test]
    fn schema_plane_fatal_waits_out_the_grace_window() {
        let start = Instant::now();
        let mut first = None;

        // First undecodable batch starts the window — not fatal yet.
        assert!(!schema_plane_fatal_due(&mut first, start));
        assert_eq!(first, Some(start));
        // Still inside the grace window — not fatal.
        assert!(!schema_plane_fatal_due(
            &mut first,
            start + SCHEMA_PLANE_FATAL_GRACE / 2
        ));
        // Past the window — fatal.
        assert!(schema_plane_fatal_due(
            &mut first,
            start + SCHEMA_PLANE_FATAL_GRACE
        ));

        // A successful decode clears the window (caller side); the next drop
        // starts a fresh one.
        let mut first = None;
        let later = start + SCHEMA_PLANE_FATAL_GRACE * 2;
        assert!(!schema_plane_fatal_due(&mut first, later));
        assert_eq!(first, Some(later));
    }

    /// Same invariant as `recv_returns_none_after_stop`, verified via
    /// the `Stream` impl (`StreamExt::next`).
    #[test]
    fn stream_returns_none_after_stop() {
        use futures::StreamExt;
        let (_node, mut events) = test_event_stream();

        let first = futures::executor::block_on(events.next());
        assert!(matches!(first, Some(Event::Stop(_))));

        let second = futures::executor::block_on(events.next());
        assert!(
            second.is_none(),
            "Stream::next must yield None after Stop, got {second:?}"
        );
    }

    // ---- arrival bound: zenoh inputs held to queue_size from arrival ----

    /// An `EventStream` that reads a `capacity`-deep channel the test feeds
    /// through `deliver_zenoh_input`, with `input` held to `queue_size` on
    /// arrival and in the scheduler, as `init` configures both.
    fn stream_with_arrival_bound(
        input: &DataId,
        queue_size: usize,
        capacity: usize,
    ) -> (
        crate::DoraNode,
        EventStream,
        tokio::sync::mpsc::Sender<EventItem>,
        arrival_bound::ArrivalBound,
    ) {
        let (node, mut events) = test_event_stream();
        let _ = events.recv(); // drain the initial Stop
        let (tx, rx) = tokio::sync::mpsc::channel(capacity);
        events.receiver = rx;
        events.stop_received = false;
        events.use_scheduler = true;
        events.scheduler = Scheduler::with_policies(
            HashMap::from([(input.clone(), (queue_size, VecDeque::new()))]),
            HashMap::new(),
        );
        let dropped = events
            .ingress_drops
            .entry(input.clone())
            .or_default()
            .clone();
        let bound = arrival_bound::ArrivalBound::for_input(
            input.clone(),
            &input_with_queue_size(queue_size),
            dropped,
            Arc::default(),
        )
        .unwrap();
        (node, events, tx, bound)
    }

    fn arrive(
        events: &EventStream,
        tx: &tokio::sync::mpsc::Sender<EventItem>,
        bound: &arrival_bound::ArrivalBound,
        id: &DataId,
        value: i32,
        params: MetadataParameters,
    ) {
        use arrow::array::Array;
        deliver_zenoh_input(
            tx,
            Some(bound),
            id,
            Metadata::from_parameters(uhlc::HLC::default().new_timestamp(), params),
            arrow::array::Int32Array::from(vec![value]).into_data(),
            &events.ingress_drops[id],
        );
    }

    /// Sends a daemon event the way the event thread forwards it.
    fn forward(
        tx: &tokio::sync::mpsc::Sender<EventItem>,
        bound: &arrival_bound::ArrivalBound,
        event: NodeEvent,
    ) {
        thread::note_stream_end(&event, bound.stop_enqueued());
        tx.try_send(EventItem::NodeEvent { event }).unwrap();
    }

    /// The `Int32` value of each event `received` on `input`, `None` for any
    /// other payload.
    fn input_values(received: &[Event], input: &DataId) -> Vec<Option<i32>> {
        received
            .iter()
            .filter_map(|event| match event {
                Event::Input { id, data, .. } if id == input => Some(i32::try_from(data).ok()),
                _ => None,
            })
            .collect()
    }

    fn receive_with_recv(events: &mut EventStream) -> Vec<Event> {
        std::iter::from_fn(|| events.recv()).collect()
    }

    fn receive_with_stream(events: &mut EventStream) -> Vec<Event> {
        std::iter::from_fn(|| futures::executor::block_on(futures::StreamExt::next(events)))
            .collect()
    }

    /// A node that falls behind gets the newest `queue_size` messages of an
    /// input; the older ones were released while they waited, are never
    /// delivered on either read path, and count as drops. Other inputs are
    /// untouched.
    #[test]
    fn inputs_released_on_arrival_are_skipped() {
        for receive_all in [receive_with_recv, receive_with_stream] {
            let cam = DataId::from("cam".to_string());
            let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 2, 16);
            let other = DataId::from("other".to_string());
            events.ingress_drops.insert(other.clone(), Arc::default());
            let unbounded = arrival_bound::ArrivalBound::for_input(
                other.clone(),
                &input_with_queue_size(10),
                Arc::default(),
                Arc::default(),
            )
            .unwrap();

            for value in 1..=5 {
                arrive(&events, &tx, &bound, &cam, value, MetadataParameters::new());
                arrive(
                    &events,
                    &tx,
                    &unbounded,
                    &other,
                    value,
                    MetadataParameters::new(),
                );
            }
            drop(tx);

            let received = receive_all(&mut events);
            assert_eq!(input_values(&received, &cam), [Some(4), Some(5)]);
            assert_eq!(
                input_values(&received, &other),
                (1..=5).map(Some).collect::<Vec<_>>()
            );
            assert_eq!(events.drain_drop_counts().get(&cam), Some(&3));
        }
    }

    /// A message the full channel turns away doesn't push out one that is
    /// already waiting.
    #[test]
    fn an_arrival_dropped_at_a_full_channel_releases_nothing() {
        let cam = DataId::from("cam".to_string());
        let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 2, 2);
        for value in 1..=3 {
            arrive(&events, &tx, &bound, &cam, value, MetadataParameters::new());
        }
        drop(tx);

        let received = receive_with_recv(&mut events);
        assert_eq!(input_values(&received, &cam), [Some(1), Some(2)]);
        assert_eq!(events.drain_drop_counts().get(&cam), Some(&1));
    }

    /// The node reads nothing that arrives after `Stop`, so a message behind
    /// `Stop` doesn't release the one ahead of it, which the `Stream` path
    /// still delivers.
    #[test]
    fn arrivals_behind_stop_release_nothing() {
        for end in [NodeEvent::Stop, NodeEvent::AllInputsClosed] {
            let cam = DataId::from("cam".to_string());
            let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 1, 16);
            arrive(&events, &tx, &bound, &cam, 1, MetadataParameters::new());
            forward(&tx, &bound, end);
            arrive(&events, &tx, &bound, &cam, 2, MetadataParameters::new());
            drop(tx);

            let received = receive_with_stream(&mut events);
            assert_eq!(input_values(&received, &cam), [Some(1)]);
            assert_eq!(events.drain_drop_counts().get(&cam), None);
        }
    }

    /// The bound covers messages the node already moved into the scheduler:
    /// newer arrivals release them there, every read path skips them, and each
    /// counts as one drop, not a second one when the scheduler evicts it.
    #[test]
    fn inputs_released_while_queued_are_skipped_and_counted_once() {
        for receive_all in [receive_with_recv, receive_with_stream] {
            let cam = DataId::from("cam".to_string());
            let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 2, 16);
            arrive(&events, &tx, &bound, &cam, 1, MetadataParameters::new());
            arrive(&events, &tx, &bound, &cam, 2, MetadataParameters::new());
            events.absorb_ready_events();
            arrive(&events, &tx, &bound, &cam, 3, MetadataParameters::new());
            arrive(&events, &tx, &bound, &cam, 4, MetadataParameters::new());
            drop(tx);

            let received = receive_all(&mut events);
            assert_eq!(input_values(&received, &cam), [Some(3), Some(4)]);
            assert_eq!(events.drain_drop_counts().get(&cam), Some(&2));
        }
    }

    /// A newer arrival can release the only queued message right after `recv`
    /// drained the channel, so `recv` finds nothing to deliver. It waits for
    /// that arrival rather than reporting the stream as closed.
    #[test]
    fn recv_waits_when_every_queued_message_was_released() {
        use arrow::array::Array;
        let cam = DataId::from("cam".to_string());
        let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 1, 16);
        arrive(&events, &tx, &bound, &cam, 1, MetadataParameters::new());
        events.absorb_ready_events();

        // Message 2 releases message 1 but reaches the channel only later, as
        // when its callback runs between the drain and the pop.
        let metadata = Metadata::new(uhlc::HLC::default().new_timestamp());
        let (data, waiting) = bound.wrap(
            arrow::array::Int32Array::from(vec![2]).into_data(),
            &metadata,
        );
        bound.admit(waiting.unwrap());

        let waited = events.recv_timeout(Duration::from_millis(100));
        assert!(matches!(waited, Some(Event::Error(_))), "got {waited:?}");

        tx.try_send(EventItem::ZenohInput {
            id: cam.clone(),
            metadata: Arc::new(metadata),
            data,
        })
        .unwrap();
        drop(tx);
        let received = receive_with_recv(&mut events);
        assert_eq!(input_values(&received, &cam), [Some(2)]);
    }

    /// An input queued when `Stop` is delivered is still delivered after it:
    /// the arrivals behind `Stop` don't release it.
    #[test]
    fn inputs_queued_before_stop_are_delivered_after_it() {
        let cam = DataId::from("cam".to_string());
        let (_node, mut events, tx, bound) = stream_with_arrival_bound(&cam, 1, 16);
        arrive(&events, &tx, &bound, &cam, 1, MetadataParameters::new());
        forward(&tx, &bound, NodeEvent::Stop);
        assert!(matches!(events.recv(), Some(Event::Stop(_))));

        arrive(&events, &tx, &bound, &cam, 2, MetadataParameters::new());
        drop(tx);
        let received = receive_with_recv(&mut events);
        assert_eq!(input_values(&received, &cam), [Some(1)]);
    }

    /// A released `flush: true` chunk still flushes, on both read paths: the
    /// stale chunks that a pattern-aware wait buffered are discarded, not
    /// delivered.
    #[test]
    fn a_released_flush_still_flushes() {
        for receive_all in [receive_with_recv, receive_with_stream] {
            let audio = DataId::from("audio".to_string());
            let (_node, mut events, tx, bound) = stream_with_arrival_bound(&audio, 1, 16);
            events.buffer_passthrough(passthrough_input(&audio, None));

            let mut flush = MetadataParameters::new();
            flush.insert(dora_message::metadata::FLUSH.into(), Parameter::Bool(true));
            arrive(&events, &tx, &bound, &audio, 1, flush);
            arrive(&events, &tx, &bound, &audio, 2, MetadataParameters::new());
            drop(tx);

            let received = receive_all(&mut events);
            assert_eq!(
                input_values(&received, &audio),
                [Some(2)],
                "got {received:?}"
            );
        }
    }

    /// A released `flush: true` chunk flushes the stale chunks queued in the
    /// scheduler too, so they are discarded rather than counted as drops when
    /// newer chunks evict them.
    #[test]
    fn a_released_flush_flushes_the_queue() {
        let audio = DataId::from("audio".to_string());
        let (_node, mut events, tx, bound) = stream_with_arrival_bound(&audio, 1, 16);
        events.add_event(EventItem::ZenohInput {
            id: audio.clone(),
            metadata: Arc::new(Metadata::new(uhlc::HLC::default().new_timestamp())),
            data: ZenohPayload::Settled({
                use arrow::array::Array;
                arrow::array::Int32Array::from(vec![0]).into_data()
            }),
        });

        let mut flush = MetadataParameters::new();
        flush.insert(dora_message::metadata::FLUSH.into(), Parameter::Bool(true));
        arrive(&events, &tx, &bound, &audio, 1, flush);
        arrive(&events, &tx, &bound, &audio, 2, MetadataParameters::new());
        drop(tx);

        let received = receive_with_recv(&mut events);
        assert_eq!(input_values(&received, &audio), [Some(2)]);
        assert_eq!(events.drain_drop_counts().get(&audio), Some(&1));
    }

    // ---- #3282: zenoh-path ingress drops must reach drain_drop_counts() ----

    fn zenoh_item(id: &str) -> EventItem {
        use dora_arrow_convert::IntoArrow;
        let ts = uhlc::HLC::default().new_timestamp();
        EventItem::ZenohInput {
            id: DataId::from(id.to_string()),
            metadata: std::sync::Arc::new(Metadata::new(ts)),
            data: ZenohPayload::Settled(
                dora_arrow_convert::internal::into_array_ref(().into_arrow()).to_data(),
            ),
        }
    }

    /// A zero-copy payload never reaches the scheduler's per-input queue: the
    /// zenoh callback `try_send`s it into the node's single shared ingress
    /// channel, and a full channel drops it there. Before #3282 that site only
    /// logged, so `drain_drop_counts()` — the one programmatic way a node can
    /// learn it lost data — reported zero while data was being lost. This is the
    /// audit item in `docs/audit-2026-06-04-soundness.md`.
    #[test]
    fn ingress_overflow_is_counted() {
        let (tx, _rx) = tokio::sync::mpsc::channel::<EventItem>(1);
        let id = DataId::from("camera".to_string());
        let drops = std::sync::Arc::new(AtomicU64::new(0));

        // First fits the capacity-1 channel.
        send_or_count_ingress_drop(&tx, zenoh_item("camera"), &id, &drops);
        assert_eq!(drops.load(Ordering::Relaxed), 0);

        // The next two find it full and must be counted, not just logged.
        send_or_count_ingress_drop(&tx, zenoh_item("camera"), &id, &drops);
        send_or_count_ingress_drop(&tx, zenoh_item("camera"), &id, &drops);
        assert_eq!(drops.load(Ordering::Relaxed), 2);
    }

    /// The ingress-drop `warn!` must recur while a node keeps losing input, not
    /// go silent after the first drop (#3555). The log re-arm is decoupled from
    /// `drain_drop_counts()` — the only production caller of which is the record
    /// node — and follows a power-of-two cadence instead, so a node that never
    /// drains still gets ongoing (if sparse) evidence of loss.
    #[test]
    fn ingress_drop_warning_recurs_without_draining() {
        // First drop always warns…
        assert!(should_warn_drop(1));
        // …and it must keep warning as loss continues, even though the counter
        // is never reset by a drain call. Before the fix only count 1 warned.
        assert!(should_warn_drop(2));
        assert!(should_warn_drop(4));
        assert!(should_warn_drop(1024));
        // But not on every drop — the cadence is logarithmic so the ~1.6 us
        // `warn!` cannot amplify the backlog it reports on the IO worker.
        assert!(!should_warn_drop(3));
        assert!(!should_warn_drop(5));
        assert!(!should_warn_drop(1000));
    }

    /// A closed channel is ordinary shutdown, not data loss — counting it would
    /// make every node report phantom drops as it tears down.
    #[test]
    fn ingress_send_to_a_closed_channel_is_not_a_drop() {
        let (tx, rx) = tokio::sync::mpsc::channel::<EventItem>(1);
        drop(rx);
        let id = DataId::from("camera".to_string());
        let drops = std::sync::Arc::new(AtomicU64::new(0));

        send_or_count_ingress_drop(&tx, zenoh_item("camera"), &id, &drops);
        assert_eq!(drops.load(Ordering::Relaxed), 0);
    }

    /// `drain_drop_counts()` must report one number per input, summing the
    /// scheduler's per-input evictions and the ingress-channel drops — a caller
    /// asking "did I lose anything on `camera`?" should not have to know which
    /// transport the payload happened to take. And draining must reset, so two
    /// calls don't double-count.
    #[test]
    fn drain_drop_counts_merges_ingress_and_scheduler_drops() {
        let (_node, mut events) = test_event_stream();
        let id = DataId::from("camera".to_string());

        events.scheduler.record_drop(&id);
        events
            .ingress_drops
            .entry(id.clone())
            .or_default()
            .fetch_add(2, Ordering::Relaxed);

        let counts = events.drain_drop_counts();
        assert_eq!(counts.get(&id), Some(&3));

        assert!(
            events.drain_drop_counts().is_empty(),
            "drain must reset both sources"
        );
    }

    // ---- tokio coop budget: synchronous receives inside a tokio task ----

    /// More inputs than tokio's per-task coop budget (128).
    const COOP_TEST_INPUTS: usize = 400;

    /// Drain a stream of `COOP_TEST_INPUTS` inputs with `next`, from inside a
    /// tokio task that never yields to the runtime: the shape of a plain
    /// event loop in `#[tokio::main]`. Returns how many inputs were seen, and
    /// fails instead of hanging.
    fn inputs_seen_in_tokio_task(next: fn(&mut EventStream) -> Option<Event>) -> usize {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let inputs = (0..COOP_TEST_INPUTS)
                .map(|_| TimedIncomingEvent {
                    time_offset_secs: 0.0,
                    event: IncomingEvent::Input {
                        id: "tick".parse().unwrap(),
                        metadata: None,
                        data: None,
                    },
                })
                .collect();
            let (_node, mut events) = test_event_stream_with(inputs);
            let rt = tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap();
            let seen = rt.block_on(async {
                let mut seen = 0;
                while let Some(Event::Input { .. }) = next(&mut events) {
                    seen += 1;
                }
                seen
            });
            let _ = tx.send(seen);
        });
        rx.recv_timeout(Duration::from_secs(20))
            .expect("the receive loop hung inside the tokio task")
    }

    #[test]
    fn recv_inside_a_tokio_task_sees_every_event() {
        assert_eq!(inputs_seen_in_tokio_task(|e| e.recv()), COOP_TEST_INPUTS);
    }

    #[test]
    fn recv_timeout_inside_a_tokio_task_sees_every_event() {
        let seen = inputs_seen_in_tokio_task(|e| e.recv_timeout(Duration::from_secs(1)));
        assert_eq!(seen, COOP_TEST_INPUTS);
    }

    #[test]
    fn try_recv_inside_a_tokio_task_sees_every_event() {
        let seen = inputs_seen_in_tokio_task(|e| {
            loop {
                match e.try_recv() {
                    Ok(event) => return Some(event),
                    Err(TryRecvError::Closed) => return None,
                    Err(TryRecvError::Empty) => std::thread::sleep(Duration::from_millis(1)),
                }
            }
        });
        assert_eq!(seen, COOP_TEST_INPUTS);
    }
}
