use std::{
    collections::{BTreeMap, HashMap, VecDeque},
    sync::LazyLock,
};

use dora_message::{
    config::{DEFAULT_QUEUE_SIZE, QueuePolicy},
    daemon_to_node::NodeEvent,
    id::DataId,
    metadata::{
        GOAL_ID, GOAL_STATUS, MetadataParameters, REQUEST_ID, carries_pattern_correlation,
        get_string_param,
    },
};

use super::{should_warn_drop, thread::EventItem};

/// The metadata parameters carried by an input-bearing event, or `None` for
/// events with no metadata (Stop, reload, input-closed, ...).
///
/// This is the single place that decides which `EventItem` variants carry
/// parameters, so the eviction guard (`is_correlated`) and its diagnostics
/// (`log_correlation_drop`) can never disagree on that classification.
fn event_parameters(event: &EventItem) -> Option<&MetadataParameters> {
    match event {
        EventItem::NodeEvent {
            event: NodeEvent::Input { metadata, .. },
            ..
        } => Some(&metadata.parameters),
        EventItem::ZenohInput { metadata, .. } => Some(&metadata.parameters),
        _ => None,
    }
}

/// Returns `true` if the event carries request/response or action correlation
/// metadata (`request_id`, `goal_id`, or `goal_status`).
///
/// These keys bind a message to a specific service request or action goal.
/// Silently dropping such a message breaks the correlation contract — the
/// client waits forever for a response or result that never arrives
/// (dora-rs/adora#145).
fn is_correlated(event: &EventItem) -> bool {
    // Delegate to the canonical definition in `dora_message` so the scheduler's
    // eviction guard can never disagree with the send-side / receive-side /
    // daemon-debug layers about which keys mark a message as pattern-correlated
    // (see `carries_pattern_correlation`). Duplicating the key list here risked
    // silently dropping service/action messages if a new correlation key were
    // added to only one copy.
    event_parameters(event).is_some_and(carries_pattern_correlation)
}

/// The input id of an input-bearing event, or `None` for control events.
fn input_id(event: &EventItem) -> Option<&DataId> {
    match event {
        EventItem::NodeEvent {
            event: NodeEvent::Input { id, .. },
            ..
        }
        | EventItem::ZenohInput { id, .. } => Some(id),
        _ => None,
    }
}

/// The input id whose stale queued chunks `event` asks to discard, i.e. the
/// event's own id when it is an input carrying the streaming pattern's
/// `flush: true` metadata, or `None` otherwise.
///
/// Shared by the scheduler's own flush and the `EventStream`'s flush of its
/// `pending_passthrough` buffer, so both agree on what a flush is
/// (dora-rs/dora#3834).
pub(crate) fn flush_target(event: &EventItem) -> Option<&DataId> {
    let id = input_id(event)?;
    let params = event_parameters(event)?;
    (dora_message::metadata::get_bool_param(params, dora_message::metadata::FLUSH) == Some(true))
        .then_some(id)
}

/// Returns `true` if the event is the daemon's [`Stop`][NodeEvent::Stop]
/// shutdown signal.
///
/// `Stop` must never be silently evicted from a full queue: dropping it makes
/// the node miss shutdown entirely and keep running until the daemon's
/// force-kill grace deadline. Since at most one `Stop` is ever in flight,
/// making it eviction-immune cannot let the queue grow unbounded.
fn is_stop(event: &EventItem) -> bool {
    matches!(
        event,
        EventItem::NodeEvent {
            event: NodeEvent::Stop,
            ..
        }
    )
}

/// Returns `true` if the event is the daemon's
/// [`AllInputsClosed`][NodeEvent::AllInputsClosed] notice.
fn is_all_inputs_closed(event: &EventItem) -> bool {
    matches!(
        event,
        EventItem::NodeEvent {
            event: NodeEvent::AllInputsClosed,
            ..
        }
    )
}

/// Returns `true` for the events that end the stream: `Stop` and
/// `AllInputsClosed`. Neither is ever evicted from a full queue (see
/// `is_stop`). `AllInputsClosed` waits in the control queue until all queued
/// inputs are delivered (`Scheduler::next`), so without this it would be the
/// first pick for eviction. At most one of each is in flight.
fn is_shutdown(event: &EventItem) -> bool {
    is_stop(event) || is_all_inputs_closed(event)
}

/// Outcome of `select_eviction`.
enum Eviction {
    /// Remove event at this index from the queue and push the incoming event.
    RemoveAt(usize),
    /// The queue holds only events that must be preserved (correlated and/or
    /// the `Stop`) and the incoming event is an ordinary one — drop the
    /// incoming event instead of breaking a correlation or losing `Stop`.
    DropIncoming,
    /// The queue is entirely correlated (plus possibly the `Stop`) and the
    /// incoming event must also be preserved — drop the oldest *correlated*
    /// event at this index with a loud error log, never the `Stop`.
    DropCorrelatedLoud(usize),
}

/// Choose which event to drop when the queue is at capacity.
///
/// Prefers sacrificing ordinary (non-correlated, non-shutdown) events so that
/// service responses, action results, and the shutdown signals survive. See
/// `is_correlated` for the metadata keys that mark an event as part of a
/// pattern, and `is_shutdown` for why `Stop` and `AllInputsClosed` are
/// eviction-immune.
fn select_eviction<'a>(
    mut queue: impl Iterator<Item = &'a EventItem> + Clone,
    incoming: &EventItem,
) -> Eviction {
    // 1. Sacrifice the oldest ordinary event, never a correlation or a
    //    shutdown signal.
    if let Some(idx) = queue
        .clone()
        .position(|e| !is_correlated(e) && !is_shutdown(e))
    {
        return Eviction::RemoveAt(idx);
    }
    // 2. Nothing ordinary left to sacrifice. If the incoming event is itself
    //    ordinary, drop it rather than a correlation or a shutdown signal.
    if !is_correlated(incoming) && !is_shutdown(incoming) {
        return Eviction::DropIncoming;
    }
    // 3. Both the queue and the incoming event must be preserved. Drop the
    //    oldest *correlated* event (loudly), keeping the shutdown signals
    //    intact. If the queue somehow contains no correlated event (only
    //    shutdown signals, at most one of each), fall back to dropping the
    //    incoming event.
    match queue.position(|e| !is_shutdown(e)) {
        Some(idx) => Eviction::DropCorrelatedLoud(idx),
        None => Eviction::DropIncoming,
    }
}

/// Count one dropped event on `id`, returning its count since the last drain.
/// Clones the key only for the first drop of an input in a drain window.
fn bump_drop_count(dropped: &mut HashMap<DataId, u64>, id: &DataId) -> u64 {
    let count = match dropped.get_mut(id) {
        Some(count) => count,
        None => dropped.entry(id.clone()).or_insert(0),
    };
    *count += 1;
    *count
}

/// Count an input event discarded at `cap` as a drop, unless it is a zenoh
/// input whose arrival bound released it first and counted it there.
///
/// A `drop_oldest` queue overflowing is the steady state of a consumer slower
/// than its producer, so log on a power-of-two cadence rather than per dropped
/// event; the count is exact.
fn count_drop(
    dropped: &mut HashMap<DataId, u64>,
    policy: QueuePolicy,
    cap: usize,
    discarded: EventItem,
) {
    let Some(discarded) = discarded.settle() else {
        return;
    };
    let Some(id) = input_id(&discarded) else {
        return;
    };
    let drops = bump_drop_count(dropped, id);
    if should_warn_drop(drops) {
        if policy == QueuePolicy::Backpressure {
            tracing::error!(
                drops,
                "Backpressure input `{id}` hit hard cap ({cap}), dropping oldest to prevent OOM"
            );
        } else {
            tracing::warn!(
                drops,
                "Discarding event for input `{id}` due to queue size limit"
            );
        }
    }
}

/// Emit a loud error when a correlated event has to be dropped because
/// everything in the queue is also correlated. Identifies the correlation
/// keys so operators can trace the affected request/goal.
fn log_correlation_drop(event_id: &DataId, dropped: &EventItem) {
    let Some(params) = event_parameters(dropped) else {
        return;
    };
    log_correlation_drop_params(event_id, params);
}

/// The body of [`log_correlation_drop`], taking the correlation parameters
/// directly so the passthrough-buffer eviction path in
/// [`EventStream`](super::EventStream) — which holds already-converted `Event`s,
/// not `EventItem`s — can emit the identical loud error without duplicating the
/// key list or the remediation message (dora-rs/dora#3197).
pub(crate) fn log_correlation_drop_params(input_id: &DataId, params: &MetadataParameters) {
    let request_id = get_string_param(params, REQUEST_ID);
    let goal_id = get_string_param(params, GOAL_ID);
    let goal_status = get_string_param(params, GOAL_STATUS);
    tracing::error!(
        input = %input_id,
        ?request_id,
        ?goal_id,
        ?goal_status,
        "queue full of correlated messages; dropping oldest correlation. \
         This breaks the service/action request-response contract. \
         Consider increasing queue_size or switching this input to \
         `queue_policy: backpressure`."
    );
}
/// Drop-accounting key for the non-input (control-event) queue.
///
/// The queue itself is [`Scheduler::non_input`], deliberately not keyed by this
/// name: `dora.non_input_event` is a valid `DataId`, so a dataflow may declare
/// an input with that id, and keying the control queue by it let that input's
/// `queue_size` and eviction apply to control events (dora-rs/dora#3632). Only
/// `drain_drop_counts` and the record node still use the name, to report
/// control-event drops separately from per-input ones.
pub(crate) const NON_INPUT_EVENT: &str = "dora.non_input_event";

/// Capacity of the scheduler's single non-input (control-event) queue, and of
/// the matching bucket in `EventStream`'s passthrough buffer. Shared so the two
/// bounds cannot drift apart (dora-rs/dora#3197).
pub(crate) const NON_INPUT_EVENT_QUEUE_SIZE: usize = 1_000;

/// Shared [`DataId`] for [`NON_INPUT_EVENT`], so the drop-accounting path
/// doesn't have to allocate a fresh `String` on every call.
static NON_INPUT_EVENT_ID: LazyLock<DataId> =
    LazyLock::new(|| DataId::from(NON_INPUT_EVENT.to_string()));

/// An event that can be a parameter change, which [`KeyedQueue`] keys by its
/// parameter name.
pub(crate) trait ParamKeyed {
    /// The parameter key of a `ParamUpdate` or `ParamDeleted` event, or `None`
    /// for every other event.
    fn param_key(&self) -> Option<&str>;
}

impl ParamKeyed for EventItem {
    fn param_key(&self) -> Option<&str> {
        match self {
            EventItem::NodeEvent {
                event: NodeEvent::ParamUpdate { key, .. } | NodeEvent::ParamDeleted { key },
            } => Some(key),
            _ => None,
        }
    }
}

/// Pending events in the order of their positions, with parameter changes
/// kept as state: at most one pending change per parameter key.
///
/// Each entry has a position, taken from a counter that only increases. A
/// parameter change of a key with no pending change gets a new position. A
/// change of a key with a pending change replaces that change and keeps its
/// position. Entries leave in the order of their positions.
///
/// The other events are in a `VecDeque`, so bound checks, eviction and flush
/// scans touch only them, never the parameter changes. The parameter changes
/// are in a `BTreeMap` by position, with a `HashMap` from key to position, so
/// adding, replacing or removing one costs O(log K) for K pending keys.
#[derive(Debug)]
pub(crate) struct KeyedQueue<E> {
    next_position: u64,
    /// The events that are not parameter changes, in position order.
    events: VecDeque<(u64, E)>,
    /// The pending parameter changes by position.
    params: BTreeMap<u64, E>,
    /// The position of the pending change of each key in `params`.
    param_positions: HashMap<String, u64>,
}

impl<E> Default for KeyedQueue<E> {
    fn default() -> Self {
        Self {
            next_position: 0,
            events: VecDeque::new(),
            params: BTreeMap::new(),
            param_positions: HashMap::new(),
        }
    }
}

impl<E: ParamKeyed> KeyedQueue<E> {
    pub(crate) fn is_empty(&self) -> bool {
        self.events.is_empty() && self.params.is_empty()
    }

    /// Add `event` at the back. A parameter change of a key with a pending
    /// change replaces that change in place instead.
    pub(crate) fn push(&mut self, event: E) {
        let Some(key) = event.param_key() else {
            let position = self.take_position();
            self.events.push_back((position, event));
            return;
        };
        if let Some(&position) = self.param_positions.get(key) {
            self.params.insert(position, event);
            return;
        }
        let key = key.to_owned();
        let position = self.take_position();
        self.param_positions.insert(key, position);
        self.params.insert(position, event);
    }

    /// Returns `true` if a change of parameter `key` is pending.
    pub(crate) fn has_param(&self, key: &str) -> bool {
        self.param_positions.contains_key(key)
    }

    /// The events that are not parameter changes, in position order. Indices
    /// into this sequence are the indices that [`Self::remove_event`] takes.
    pub(crate) fn events(&self) -> impl ExactSizeIterator<Item = &E> + Clone {
        self.events.iter().map(|(_, event)| event)
    }

    /// Remove the event at `index` of [`Self::events`].
    pub(crate) fn remove_event(&mut self, index: usize) -> Option<E> {
        self.events.remove(index).map(|(_, event)| event)
    }

    /// Keep only the events (not parameter changes) for which `keep` returns
    /// `true`.
    pub(crate) fn retain_events(&mut self, mut keep: impl FnMut(&E) -> bool) {
        self.events.retain(|(_, event)| keep(event));
    }

    /// Remove and return the entry with the smallest position among the
    /// pending parameter changes and the events for which `ready` returns
    /// `true`.
    pub(crate) fn pop_first_ready(&mut self, ready: impl Fn(&E) -> bool) -> Option<E> {
        let first_event = self
            .events
            .iter()
            .enumerate()
            .find(|(_, (_, event))| ready(event))
            .map(|(index, (position, _))| (index, *position));
        let first_param = self.params.first_key_value().map(|(position, _)| *position);
        match (first_event, first_param) {
            (Some((index, event_position)), param_position)
                if param_position.is_none_or(|param_position| event_position < param_position) =>
            {
                self.remove_event(index)
            }
            _ => self.pop_first_param(),
        }
    }

    fn pop_first_param(&mut self) -> Option<E> {
        let (_, event) = self.params.pop_first()?;
        let Some(key) = event.param_key() else {
            unreachable!("`params` holds only parameter changes");
        };
        self.param_positions.remove(key);
        Some(event)
    }

    fn take_position(&mut self) -> u64 {
        let position = self.next_position;
        self.next_position += 1;
        position
    }
}

#[cfg(test)]
impl<E> KeyedQueue<E> {
    /// The number of entries, parameter changes included.
    pub(crate) fn len(&self) -> usize {
        self.events.len() + self.params.len()
    }

    /// All entries, parameter changes included, in position order.
    pub(crate) fn iter(&self) -> impl Iterator<Item = &E> {
        let mut events = self.events.iter().peekable();
        let mut params = self.params.iter().peekable();
        std::iter::from_fn(move || {
            let event_first = match (events.peek(), params.peek()) {
                (Some((event_position, _)), Some((param_position, _))) => {
                    event_position < *param_position
                }
                (next_event, _) => next_event.is_some(),
            };
            if event_first {
                events.next().map(|(_, event)| event)
            } else {
                params.next().map(|(_, event)| event)
            }
        })
    }
}

/// This scheduler will make sure that there is fairness between inputs.
///
/// The scheduler reorders events in the following way:
///
/// - **Non-input events are prioritized**
///   
///   If the node received any events that are not input events, they are returned first. The
///   intention of this reordering is that the nodes can react quickly to dataflow-related events
///   even when their input queues are very full.
///   
///   This reordering has some side effects that might be unexpected:
///   - An [`InputClosed`][super::Event::InputClosed] event might be yielded before the last
///     input events of that ID.
///     
///     Usually, an `InputClosed` event indicates that there won't be any subsequent inputs
///     of a certain ID. This invariant does not hold anymore for a scheduled event stream.
///   - The [`Stop`][super::Event::Stop] event might not be the last event of the stream anymore.
///     
///     Usually, the `Stop` event is the last event that is sent to a node before the event stream
///     is closed. Because of the reordering, the stream might return more events after a `Stop`
///     event.
///
///   The exception is the `Stop` caused by all inputs being closed
///   ([`StopCause::AllInputsClosed`][super::StopCause::AllInputsClosed]): it is only yielded
///   once every queued input has been returned, so a node that stops reading at `Stop` does not
///   lose the inputs it had not caught up on yet.
/// - **Pending parameter changes are coalesced per key**
///
///   The scheduler keeps pending [`ParamUpdate`][super::Event::ParamUpdate] and
///   [`ParamDeleted`][super::Event::ParamDeleted] changes as state, with one entry per parameter
///   key. A newer change of a key replaces the pending value or deletion of that key. Thus the
///   node gets one event per changed key, with the newest change. The node does not see the
///   intermediate values that it did not read.
///
///   A key's entry takes the position of the first change of that key that arrived while no
///   change of that key was pending. Later changes of that key do not move the entry. Parameter
///   entries and the other non-input events are yielded in the order of their positions, ahead
///   of inputs. For example, for the pending changes `a=1, b=1, a=2`, the node receives `a=2`,
///   then `b=1`.
///
///   Parameter changes are never dropped, and they do not count against the bound of the
///   non-input queue. Their memory is bounded by the number of distinct keys.
///
///   At [`Stop`][super::Event::Stop]: each key that had a pending change when `Stop` arrived is
///   yielded before `Stop`, with the newest value at the time it is yielded. That value can have
///   arrived after `Stop`. A change of a key with no pending change when `Stop` arrived gets a
///   position after `Stop`. After `Stop`, [`EventStream`][super::EventStream] delivers only the
///   inputs that were already queued, so the node does not receive that change.
/// - **Input events are grouped by ID** and yielded in a **least-recently used order (by ID)**.
///
///   The scheduler keeps a separate queue for each input ID, where the incoming input events are
///   placed in their chronological order. When yielding the next event, the scheduler iterates over
///   these queues in least-recently used order. This means that the queue corresponding to the
///   last yielded event will be checked last. The scheduler will return the oldest event from the
///   first non-empty queue. Initially, the configured inputs are checked in ascending ID order.
///
///   The side effect of this change is that inputs events of different IDs are no longer in their
///   chronological order. This might lead to unexpected results for input events that are caused by
///   each other.
///
/// ## Example 1
/// Consider the case that one input has a very high frequency and another one with a very slow
/// frequency. The event stream will always alternate between the two inputs when each input is
/// available.
/// Without the scheduling, the high-frequency input would be returned much more often.
///
/// ## Example 2
/// Again, let's consider the case that one input has a very high frequency and the other has a
/// very slow frequency. This time, we define a small maximum queue sizes for the low-frequency
/// input, but a large queue size for the high-frequency one.
/// Using the scheduler, the event stream will always alternate between high and low-frequency
/// inputs as long as inputs of both types are available.
///
/// Without scheduling, the low-frequency input might never be yielded before
/// it's dropped because there is almost always an older high-frequency input available that is
/// yielded first. Once the low-frequency input would be the next one chronologically, it might
/// have been dropped already because the node received newer low-frequency inputs in the
/// meantime (the queue length is small). At this point, the next-oldest input is a high-frequency
/// input again.
///
/// ## Example 3
/// Consider a high-frequency camera input and a low-frequency bounding box input, which is based
/// on the latest camera image. The dataflow YAML file specifies a large queue size for the camera
/// input and a small queue size for the bounding box input.
///
/// With scheduling, the number of
/// buffered camera inputs might grow over time. As a result the camera inputs yielded from the
/// stream (in oldest-first order) are not synchronized with the bounding box inputs anymore. So
/// the node receives an up-to-date bounding box, but a considerably outdated image.
///
/// Without scheduling, the events are returned in chronological order. This time, the bounding
/// box might be slightly outdated if the camera sent new images before the bounding box was
/// ready. However, the time difference between the two input types is independent of the
/// queue size this time.
///
/// (If a perfect matching bounding box is required, we recommend to forward the input image as
/// part of the bounding box output. This way, the receiving node only needs to subscribe to one
/// input so no mismatches can happen.)
#[derive(Debug)]
pub struct Scheduler {
    /// Tracks the last-used event ID
    last_used: VecDeque<DataId>,
    /// Tracks events per input ID
    event_queues: HashMap<DataId, (usize, VecDeque<EventItem>)>,
    /// Queue policies per input ID
    queue_policies: HashMap<DataId, QueuePolicy>,
    /// Drop counters per input ID
    dropped: HashMap<DataId, u64>,
    /// Control (non-input) events: `Stop`, `InputClosed`, `Reload`, ..., and
    /// the pending parameter changes, one per key.
    ///
    /// Kept out of `event_queues` so that a user input whose id happens to be
    /// `NON_INPUT_EVENT` (a valid `DataId`) cannot alias this queue. With the
    /// two shared, that input's `queue_size` bounded control events and its
    /// data events were yielded ahead of every other input (dora-rs/dora#3632).
    non_input: KeyedQueue<EventItem>,
}

impl Scheduler {
    pub(crate) fn with_policies(
        event_queues: HashMap<DataId, (usize, VecDeque<EventItem>)>,
        queue_policies: HashMap<DataId, QueuePolicy>,
    ) -> Self {
        // Start the LRU order sorted by id, not in `HashMap` order, which is
        // randomized per map and made the first round of inputs vary from run
        // to run (dora-rs/dora#4573).
        let mut last_used: Vec<_> = event_queues.keys().cloned().collect();
        last_used.sort_unstable();
        Self {
            last_used: last_used.into(),
            event_queues,
            queue_policies,
            dropped: HashMap::new(),
            non_input: KeyedQueue::default(),
        }
    }

    /// Returns and resets the accumulated drop counts per input ID.
    pub fn drain_drop_counts(&mut self) -> HashMap<DataId, u64> {
        std::mem::take(&mut self.dropped)
    }

    /// The effective queue capacity for an input, i.e. `queue_size` combined
    /// with its [`QueuePolicy`] via [`QueuePolicy::effective_cap`]. Uses the
    /// same defaults as [`add_event`](Self::add_event) for an unconfigured
    /// input (`DEFAULT_QUEUE_SIZE`, `drop_oldest`), so a bound derived from
    /// this matches what the scheduler itself would enforce.
    ///
    /// Exposed so the passthrough buffer in [`EventStream`](super::EventStream)
    /// — which holds events that a pattern-aware wait pulled out of the
    /// scheduler — can apply the *same* per-input bound the scheduler would
    /// have, instead of retaining them without limit (dora-rs/dora#3197).
    pub(crate) fn effective_cap_for(&self, id: &DataId) -> usize {
        let size = self
            .event_queues
            .get(id)
            .map(|(size, _)| *size)
            .unwrap_or(DEFAULT_QUEUE_SIZE);
        let policy = self.queue_policies.get(id).copied().unwrap_or_default();
        policy.effective_cap(size)
    }

    /// Account for one dropped event on `id`, so a drop enforced outside the
    /// scheduler (the passthrough bound) still shows up in
    /// [`drain_drop_counts`](Self::drain_drop_counts) exactly like an in-queue
    /// `drop_oldest` eviction (dora-rs/dora#3197).
    ///
    /// Returns the drop count of `id` since the last drain.
    pub(crate) fn record_drop(&mut self, id: &DataId) -> u64 {
        bump_drop_count(&mut self.dropped, id)
    }

    /// Account for one dropped non-input (control) event, under the same
    /// `NON_INPUT_EVENT` key the scheduler itself uses when its non-input queue
    /// overflows — so a passthrough-bound drop of a control event is reported
    /// consistently with an in-queue one (dora-rs/dora#3197).
    ///
    /// Returns the non-input drop count since the last drain.
    pub(crate) fn record_non_input_drop(&mut self) -> u64 {
        bump_drop_count(&mut self.dropped, &NON_INPUT_EVENT_ID)
    }

    pub(crate) fn add_event(&mut self, event: EventItem) {
        let event_id = input_id(&event);
        let should_flush = flush_target(&event).is_some();
        // Control events have no input id; they go to their own queue so that no
        // user input can ever share it (dora-rs/dora#3632).
        let Some(event_id) = event_id else {
            self.add_non_input_event(event);
            return;
        };

        // Flush older queued messages when flush=true is present.
        //
        // Streaming pattern's `flush: true` means "discard stale stream chunks".
        // It must NOT wipe service responses or action results that happen to
        // share the same input, because those carry `request_id` / `goal_id` /
        // `goal_status` correlations whose senders are waiting for them
        // (dora-rs/adora#146). Use the same correlation predicate that the
        // drop_oldest path uses and retain correlated events across the flush.
        if should_flush && let Some((_size, queue)) = self.event_queues.get_mut(event_id) {
            let before = queue.len();
            queue.retain(is_correlated);
            let drained = before - queue.len();
            if drained > 0 {
                tracing::debug!(
                    "Flushed {drained} queued event(s) for input `{event_id}` (flush signal)"
                );
            }
            if !queue.is_empty() {
                tracing::debug!(
                    input = %event_id,
                    preserved = queue.len(),
                    "flush signal retained correlated (request_id/goal_id) events"
                );
            }
        }

        // Enforce queue size limit.
        //
        // The queue is normally preconfigured for every input at construction
        // (see `with_policies`), so look it up by reference first to avoid
        // cloning the `DataId` key on every event. Only the rare unconfigured
        // input path needs to allocate an owned key for insertion.
        if !self.event_queues.contains_key(event_id) {
            tracing::warn!(
                "no queue config for input `{event_id}`, using default size {DEFAULT_QUEUE_SIZE}"
            );
            self.last_used.push_back(event_id.clone());
            self.event_queues
                .insert(event_id.clone(), (DEFAULT_QUEUE_SIZE, Default::default()));
        }
        let Some((size, queue)) = self.event_queues.get_mut(event_id) else {
            // Unreachable: the entry was just inserted above when missing.
            return;
        };

        let policy = self
            .queue_policies
            .get(event_id)
            .copied()
            .unwrap_or_default();

        let cap = policy.effective_cap(*size);
        if queue.len() >= cap {
            let discarded = match select_eviction(queue.iter(), &event) {
                Eviction::RemoveAt(idx) => queue.remove(idx),
                Eviction::DropIncoming => {
                    // Queue is entirely correlated; preserve correlations
                    // by dropping the incoming (non-correlated) event.
                    count_drop(&mut self.dropped, policy, cap, event);
                    return;
                }
                Eviction::DropCorrelatedLoud(idx) => {
                    let dropped = queue.remove(idx);
                    if let Some(dropped) = &dropped {
                        log_correlation_drop(event_id, dropped);
                    }
                    dropped
                }
            };
            if let Some(discarded) = discarded {
                count_drop(&mut self.dropped, policy, cap, discarded);
            }
        }
        queue.push_back(event);
    }

    /// Add a control event to the dedicated non-input queue.
    ///
    /// A parameter change becomes the pending change of its key (see
    /// [`KeyedQueue`]); it is never dropped. Other control events are
    /// appended, bounded by [`NON_INPUT_EVENT_QUEUE_SIZE`] and evicted with the
    /// same rules as an input queue (`select_eviction`), so a full control
    /// queue sacrifices its oldest ordinary event rather than ever losing the
    /// `Stop` shutdown signal (dora-rs/dora#2887).
    fn add_non_input_event(&mut self, event: EventItem) {
        if event.param_key().is_none()
            && self.non_input.events().len() >= NON_INPUT_EVENT_QUEUE_SIZE
        {
            let drops = self.record_non_input_drop();
            if should_warn_drop(drops) {
                tracing::warn!(drops, "Discarding non-input event due to queue size limit");
            }
            match select_eviction(self.non_input.events(), &event) {
                Eviction::RemoveAt(idx) => {
                    self.non_input.remove_event(idx);
                }
                Eviction::DropIncoming => return,
                Eviction::DropCorrelatedLoud(idx) => {
                    if let Some(dropped) = self.non_input.remove_event(idx) {
                        log_correlation_drop(&NON_INPUT_EVENT_ID, &dropped);
                    }
                }
            }
        }
        self.non_input.push(event);
    }

    pub(crate) fn next(&mut self) -> Option<EventItem> {
        // Control events and parameter changes have priority over inputs and
        // are yielded in the order of their positions, except
        // `AllInputsClosed`: it waits until every queued input is delivered.
        // Nodes see it as `Stop` and commonly break on it, which would
        // otherwise discard the inputs the node had not caught up on yet. It is
        // never the only thing left, so holding it back cannot stall the
        // stream.
        let event_queues = &self.event_queues;
        if let Some(event) = self
            .non_input
            .pop_first_ready(|event| !is_all_inputs_closed(event) || !inputs_queued(event_queues))
        {
            return Some(event);
        }

        // Yield from the first non-empty input queue in least-recently-used
        // order: `last_used` is a VecDeque of input IDs, and the ID we serve
        // from is rotated to the back below so the others get a turn next.
        for index in 0..self.last_used.len() {
            let id = &self.last_used[index];
            if let Some((_size, queue)) = self.event_queues.get_mut(id)
                && let Some(event) = queue.pop_front()
            {
                // Put last used at last
                if let Some(id) = self.last_used.remove(index) {
                    self.last_used.push_back(id);
                }
                return Some(event);
            }
        }

        None
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.non_input.is_empty() && !inputs_queued(&self.event_queues)
    }
}

fn inputs_queued(event_queues: &HashMap<DataId, (usize, VecDeque<EventItem>)>) -> bool {
    event_queues
        .values()
        .any(|(_size, queue)| !queue.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::uhlc;
    use dora_message::{
        daemon_to_node::NodeEvent,
        metadata::{FLUSH, Metadata, MetadataParameters, Parameter},
    };

    fn make_input(id: &str, params: MetadataParameters) -> EventItem {
        let ts = uhlc::HLC::default().new_timestamp();
        let metadata = Metadata::from_parameters(ts, params);
        EventItem::NodeEvent {
            event: NodeEvent::Input {
                id: DataId::from(id.to_string()),
                metadata: std::sync::Arc::new(metadata),
                data: None,
            },
        }
    }

    fn make_stop() -> EventItem {
        EventItem::NodeEvent {
            event: NodeEvent::Stop,
        }
    }

    fn make_input_closed(id: &str) -> EventItem {
        EventItem::NodeEvent {
            event: NodeEvent::InputClosed {
                id: DataId::from(id.to_string()),
            },
        }
    }

    fn make_scheduler(audio_capacity: usize) -> (Scheduler, DataId) {
        let id = DataId::from("audio".to_string());
        let mut queues = HashMap::new();
        queues.insert(id.clone(), (audio_capacity, VecDeque::new()));
        (Scheduler::with_policies(queues, HashMap::new()), id)
    }

    #[test]
    fn flush_clears_older_queued_events() {
        let (mut sched, id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        assert_eq!(sched.event_queues[&id].1.len(), 3);

        // Flush should clear the 3 older events, then insert itself
        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input("audio", flush_params));

        assert_eq!(sched.event_queues[&id].1.len(), 1);
    }

    #[test]
    fn non_flush_does_not_clear_queue() {
        let (mut sched, id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        assert_eq!(sched.event_queues[&id].1.len(), 3);
    }

    #[test]
    fn flush_false_does_not_clear_queue() {
        let (mut sched, id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let mut params = MetadataParameters::new();
        params.insert(FLUSH.into(), Parameter::Bool(false));
        sched.add_event(make_input("audio", params));

        assert_eq!(sched.event_queues[&id].1.len(), 3);
    }

    #[test]
    fn flush_with_queue_size_one_retains_flush_message() {
        let (mut sched, id) = make_scheduler(1);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        assert_eq!(sched.event_queues[&id].1.len(), 1);

        // Flush clears the queue, then the flush message itself is inserted
        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input("audio", flush_params));

        // The flush message should survive (queue was cleared to 0, then inserted)
        assert_eq!(sched.event_queues[&id].1.len(), 1);
    }

    /// Counts the `WARN`-or-louder events emitted while it is the default
    /// subscriber.
    struct WarnCounter(std::sync::Arc<std::sync::atomic::AtomicUsize>);

    impl tracing::Subscriber for WarnCounter {
        fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
            true
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn event(&self, event: &tracing::Event<'_>) {
            if *event.metadata().level() <= tracing::Level::WARN {
                self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        }
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    /// A full `drop_oldest` queue is the steady state of a slow consumer, so
    /// dropping must not log once per event: the count stays exact, but the
    /// warning follows a power-of-two cadence.
    #[test]
    fn steady_drops_warn_logarithmically() {
        // A scoped capture alone races with the other tests in this binary:
        // a callsite first hit on a thread without a subscriber caches
        // "never" for the whole process. A global subscriber that is
        // interested in everything makes it resolve to "always" (see
        // `binaries/daemon/src/test_tracing.rs`).
        static INSTALL: std::sync::Once = std::sync::Once::new();
        INSTALL.call_once(|| {
            let _ = tracing::subscriber::set_global_default(WarnCounter(Default::default()));
        });
        let (mut sched, id) = make_scheduler(1);
        let warnings = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
        tracing::subscriber::with_default(WarnCounter(warnings.clone()), || {
            for _ in 0..1000 {
                sched.add_event(make_input("audio", MetadataParameters::new()));
            }
        });
        assert_eq!(sched.drain_drop_counts()[&id], 999);
        // Drop counts 1, 2, 4, ..., 512.
        assert_eq!(warnings.load(std::sync::atomic::Ordering::Relaxed), 10);
    }

    #[test]
    fn drop_oldest_tracks_drop_count() {
        let (mut sched, id) = make_scheduler(2);

        // Fill to capacity
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        assert_eq!(sched.event_queues[&id].1.len(), 2);

        // Overflow by 3 more
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        // Queue stays at capacity
        assert_eq!(sched.event_queues[&id].1.len(), 2);

        // 3 drops counted
        let counts = sched.drain_drop_counts();
        assert_eq!(counts.get(&id), Some(&3));

        // After drain, counts reset
        let counts = sched.drain_drop_counts();
        assert!(counts.is_empty());
    }

    // ---- dora-rs/adora#146: flush: true must not wipe correlated messages ----

    #[test]
    fn flush_retains_correlated_events() {
        // Queue holds a service response (request_id) and two stream chunks.
        // A flush signal should drop the stream chunks but keep the response.
        let (mut sched, id) = make_scheduler(10);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        assert_eq!(sched.event_queues[&id].1.len(), 3);

        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input("audio", flush_params));

        let queue = &sched.event_queues[&id].1;
        // Expect: [req-1, flush_message]
        assert_eq!(queue.len(), 2);
        assert!(
            queue
                .iter()
                .any(|e| request_id_of(e).as_deref() == Some("req-1")),
            "service response with request_id was wiped by flush"
        );
    }

    #[test]
    fn flush_retains_goal_id_events() {
        // Same preservation via goal_id.
        let (mut sched, id) = make_scheduler(10);

        let mut goal_params = MetadataParameters::new();
        goal_params.insert(GOAL_ID.into(), Parameter::String("goal-7".to_string()));
        sched.add_event(make_input("audio", goal_params));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input("audio", flush_params));

        let queue = &sched.event_queues[&id].1;
        // Expect: [goal-7, flush_message]
        assert_eq!(queue.len(), 2);
        let has_goal = queue.iter().any(|e| {
            let EventItem::NodeEvent {
                event: NodeEvent::Input { metadata, .. },
                ..
            } = e
            else {
                return false;
            };
            get_string_param(&metadata.parameters, GOAL_ID) == Some("goal-7")
        });
        assert!(has_goal, "action result with goal_id was wiped by flush");
    }

    #[test]
    fn flush_with_all_correlated_queue_keeps_everything() {
        // All queued events are correlations. Flush should preserve them all,
        // then admit the flush message itself.
        let (mut sched, id) = make_scheduler(10);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", with_request_id("req-2")));
        sched.add_event(make_input("audio", with_request_id("req-3")));

        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input("audio", flush_params));

        // Expect: [req-1, req-2, req-3, flush_message]
        assert_eq!(sched.event_queues[&id].1.len(), 4);
    }

    // ---- dora-rs/adora#145: drop_oldest must not silently drop correlated messages ----

    /// Helper: extract request_id from an event's metadata, if any.
    fn request_id_of(event: &EventItem) -> Option<String> {
        let EventItem::NodeEvent {
            event: NodeEvent::Input { metadata, .. },
            ..
        } = event
        else {
            return None;
        };
        get_string_param(&metadata.parameters, REQUEST_ID).map(|s| s.to_string())
    }

    fn with_request_id(id: &str) -> MetadataParameters {
        let mut params = MetadataParameters::new();
        params.insert(REQUEST_ID.into(), Parameter::String(id.to_string()));
        params
    }

    #[test]
    fn drop_oldest_preserves_correlated_when_non_correlated_present() {
        // Queue has [correlated(req-1), non-correlated, non-correlated]
        // Adding one more should drop a non-correlated event, not req-1.
        let (mut sched, id) = make_scheduler(3);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 3);
        // req-1 must still be somewhere in the queue
        assert!(
            queue
                .iter()
                .any(|e| request_id_of(e).as_deref() == Some("req-1")),
            "correlated message was dropped even though non-correlated events were available"
        );
    }

    #[test]
    fn drop_oldest_drops_middle_non_correlated_to_save_front_correlated() {
        // Queue: [req-1 (correlated), B, req-2 (correlated)]
        // Adding C should drop B (the only non-correlated), not req-1.
        let (mut sched, id) = make_scheduler(3);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", with_request_id("req-2")));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 3);
        assert!(
            queue
                .iter()
                .any(|e| request_id_of(e).as_deref() == Some("req-1"))
        );
        assert!(
            queue
                .iter()
                .any(|e| request_id_of(e).as_deref() == Some("req-2"))
        );
    }

    #[test]
    fn drop_oldest_drops_incoming_if_queue_is_fully_correlated_and_incoming_is_not() {
        // Queue: [req-1, req-2] (both correlated). Incoming is non-correlated.
        // The correlations must survive; incoming gets dropped instead.
        let (mut sched, id) = make_scheduler(2);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", with_request_id("req-2")));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 2);
        let ids: Vec<_> = queue.iter().filter_map(request_id_of).collect();
        assert_eq!(ids, vec!["req-1".to_string(), "req-2".to_string()]);

        // Drop counter still increments — we rejected a message.
        let counts = sched.drain_drop_counts();
        assert_eq!(counts.get(&id), Some(&1));
    }

    #[test]
    fn drop_oldest_drops_front_loudly_when_both_queue_and_incoming_are_correlated() {
        // Queue: [req-1, req-2] (both correlated). Incoming is req-3.
        // Unavoidable drop — the oldest correlation (req-1) is evicted.
        let (mut sched, id) = make_scheduler(2);

        sched.add_event(make_input("audio", with_request_id("req-1")));
        sched.add_event(make_input("audio", with_request_id("req-2")));
        sched.add_event(make_input("audio", with_request_id("req-3")));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 2);
        let ids: Vec<_> = queue.iter().filter_map(request_id_of).collect();
        assert_eq!(ids, vec!["req-2".to_string(), "req-3".to_string()]);
    }

    #[test]
    fn drop_oldest_goal_id_is_also_preserved() {
        // Same preservation as request_id, but via goal_id.
        let (mut sched, id) = make_scheduler(2);

        let mut goal_params = MetadataParameters::new();
        goal_params.insert(GOAL_ID.into(), Parameter::String("goal-42".to_string()));

        sched.add_event(make_input("audio", goal_params));
        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_input("audio", MetadataParameters::new()));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 2);
        let has_goal = queue.iter().any(|e| {
            let EventItem::NodeEvent {
                event: NodeEvent::Input { metadata, .. },
                ..
            } = e
            else {
                return false;
            };
            get_string_param(&metadata.parameters, GOAL_ID) == Some("goal-42")
        });
        assert!(
            has_goal,
            "goal-42 was dropped despite having non-correlated events to drop"
        );
    }

    // The non-input queue holds every lifecycle event (`Stop`, `InputClosed`,
    // `Error`, ...) under one cap. Overflow must never evict the `Stop`
    // shutdown signal: dropping it makes the node miss shutdown and run until
    // the daemon force-kills it. A `Stop` buffered while the node is busy must
    // survive a flood of other non-input events that overflows the queue many
    // times over.
    #[test]
    fn stop_survives_non_input_queue_overflow() {
        let (mut sched, _id) = make_scheduler(10);

        sched.add_event(make_stop());
        for i in 0..NON_INPUT_EVENT_QUEUE_SIZE + 25 {
            sched.add_event(make_input_closed(&format!("in-{i}")));
        }

        let non_input = &sched.non_input;
        assert_eq!(
            non_input.len(),
            NON_INPUT_EVENT_QUEUE_SIZE,
            "non-input queue must stay bounded"
        );
        assert!(
            non_input.iter().any(is_stop),
            "the Stop event must survive non-input queue overflow"
        );
    }

    // The incoming event is a `Stop` and the queue is already full of ordinary
    // non-input events: the `Stop` must be admitted (evicting an ordinary
    // event), not dropped as the overflow victim.
    #[test]
    fn incoming_stop_is_admitted_into_a_full_non_input_queue() {
        let (mut sched, _id) = make_scheduler(10);

        for i in 0..NON_INPUT_EVENT_QUEUE_SIZE {
            sched.add_event(make_input_closed(&format!("in-{i}")));
        }
        sched.add_event(make_stop());

        let non_input = &sched.non_input;
        assert_eq!(
            non_input.len(),
            NON_INPUT_EVENT_QUEUE_SIZE,
            "non-input queue must stay bounded"
        );
        assert!(
            non_input.iter().any(is_stop),
            "an incoming Stop must be admitted into a full non-input queue"
        );
    }

    // `dora.non_input_event` is a valid `DataId`, so a dataflow can declare an
    // input with that exact name. The control queue must not be keyed by it:
    // otherwise the input's `queue_size` bounds control events too, and a burst
    // of input data can evict a pending `InputClosed` (dora-rs/dora#3632).
    #[test]
    fn user_input_cap_does_not_bound_control_events() {
        let mut queues = HashMap::new();
        queues.insert(
            DataId::from(NON_INPUT_EVENT.to_string()),
            (1, VecDeque::new()),
        );
        let mut sched = Scheduler::with_policies(queues, HashMap::new());

        sched.add_event(make_input_closed("a"));
        sched.add_event(make_input_closed("b"));

        let mut closed = Vec::new();
        while let Some(event) = sched.next() {
            if let EventItem::NodeEvent {
                event: NodeEvent::InputClosed { id },
                ..
            } = event
            {
                closed.push(id.to_string());
            }
        }
        assert_eq!(
            closed,
            vec!["a", "b"],
            "control events must use the control queue's cap, not the queue_size of \
             an input that happens to be named `{NON_INPUT_EVENT}`"
        );
    }

    // The scheduler drains control events before any input. A user input named
    // `dora.non_input_event` must not be mistaken for the control queue, which
    // would give it that priority over every other input and bypass the
    // least-recently-used fairness (dora-rs/dora#3632).
    #[test]
    fn input_named_like_the_control_queue_is_scheduled_fairly() {
        let audio = DataId::from("audio".to_string());
        let mut queues = HashMap::new();
        queues.insert(
            DataId::from(NON_INPUT_EVENT.to_string()),
            (10, VecDeque::new()),
        );
        queues.insert(audio.clone(), (10, VecDeque::new()));
        let mut sched = Scheduler::with_policies(queues, HashMap::new());

        for _ in 0..3 {
            sched.add_event(make_input(NON_INPUT_EVENT, MetadataParameters::new()));
        }
        sched.add_event(make_input("audio", MetadataParameters::new()));

        // LRU order rotates, so the single `audio` event lands within the first
        // two yielded events no matter which queue starts. Draining three events
        // of the reserved-named input first would starve it.
        let first_two: Vec<_> = (0..2).filter_map(|_| sched.next()).collect();
        assert!(
            first_two.iter().any(|e| matches!(
                e,
                EventItem::NodeEvent {
                    event: NodeEvent::Input { id, .. },
                    ..
                } if id == &audio
            )),
            "an input named `{NON_INPUT_EVENT}` must not preempt every other input"
        );
    }

    // `flush: true` clears the flushing input's own queue. An input named
    // `dora.non_input_event` must not flush the control queue, which would drop
    // a pending `InputClosed`/`Reload` and hide the upstream close from the node
    // (dora-rs/dora#3632).
    #[test]
    fn flush_on_an_input_named_like_the_control_queue_keeps_control_events() {
        let mut queues = HashMap::new();
        queues.insert(
            DataId::from(NON_INPUT_EVENT.to_string()),
            (10, VecDeque::new()),
        );
        let mut sched = Scheduler::with_policies(queues, HashMap::new());

        sched.add_event(make_stop());
        sched.add_event(make_input_closed("x"));

        let mut flush_params = MetadataParameters::new();
        flush_params.insert(FLUSH.into(), Parameter::Bool(true));
        sched.add_event(make_input(NON_INPUT_EVENT, flush_params));

        let mut closed = Vec::new();
        let mut saw_stop = false;
        while let Some(event) = sched.next() {
            match event {
                EventItem::NodeEvent {
                    event: NodeEvent::InputClosed { id },
                    ..
                } => closed.push(id.to_string()),
                EventItem::NodeEvent {
                    event: NodeEvent::Stop,
                    ..
                } => saw_stop = true,
                _ => {}
            }
        }
        assert_eq!(
            closed,
            vec!["x"],
            "flushing an input named `{NON_INPUT_EVENT}` must not drop control events"
        );
        assert!(saw_stop, "flush must not drop the Stop shutdown signal");
    }

    // Boundary: the reserved-named input is still an ordinary input afterwards —
    // its own `queue_size` applies and its drops are counted under its own id.
    #[test]
    fn reserved_named_input_keeps_its_configured_queue_size() {
        let reserved = DataId::from(NON_INPUT_EVENT.to_string());
        let mut queues = HashMap::new();
        queues.insert(reserved.clone(), (1, VecDeque::new()));
        let mut sched = Scheduler::with_policies(queues, HashMap::new());

        for _ in 0..3 {
            sched.add_event(make_input(NON_INPUT_EVENT, MetadataParameters::new()));
        }

        assert_eq!(
            sched.effective_cap_for(&reserved),
            1,
            "an input named `{NON_INPUT_EVENT}` must keep its configured queue_size"
        );
        assert_eq!(sched.drain_drop_counts().get(&reserved), Some(&2));
    }

    #[test]
    fn backpressure_policy_prevents_drops() {
        let id = DataId::from("commands".to_string());
        let mut queues = HashMap::new();
        queues.insert(id.clone(), (2, VecDeque::new()));
        let policies = HashMap::from([(id.clone(), QueuePolicy::Backpressure)]);
        let mut sched = Scheduler::with_policies(queues, policies);

        // Fill past capacity — backpressure should let queue grow
        sched.add_event(make_input("commands", MetadataParameters::new()));
        sched.add_event(make_input("commands", MetadataParameters::new()));
        sched.add_event(make_input("commands", MetadataParameters::new()));
        sched.add_event(make_input("commands", MetadataParameters::new()));

        // Queue grew beyond configured size (no drops)
        assert_eq!(sched.event_queues[&id].1.len(), 4);

        // Zero drops
        let counts = sched.drain_drop_counts();
        assert!(counts.is_empty());
    }

    // ---- issue #2212: log_correlation_drop must also fire for ZenohInput ----

    fn make_zenoh_input(id: &str, params: MetadataParameters) -> EventItem {
        let ts = uhlc::HLC::default().new_timestamp();
        let metadata = Metadata::from_parameters(ts, params);
        use dora_arrow_convert::IntoArrow;
        EventItem::ZenohInput {
            id: DataId::from(id.to_string()),
            metadata: std::sync::Arc::new(metadata),
            data: crate::event_stream::arrival_bound::ZenohPayload::Settled(
                dora_arrow_convert::internal::into_array_ref(().into_arrow()).to_data(),
            ),
        }
    }

    /// Helper: extract request_id from a ZenohInput event's metadata, if any.
    fn request_id_of_zenoh(event: &EventItem) -> Option<String> {
        let EventItem::ZenohInput { metadata, .. } = event else {
            return None;
        };
        get_string_param(&metadata.parameters, REQUEST_ID).map(|s| s.to_string())
    }

    #[test]
    fn zenoh_drop_oldest_drops_front_loudly_when_both_queue_and_incoming_are_correlated() {
        // Mirrors `drop_oldest_drops_front_loudly_when_both_queue_and_incoming_are_correlated`
        // but uses ZenohInput items, exercising the second match arm of
        // `log_correlation_drop` (issue #2212).
        //
        // Queue: [req-1, req-2] (both ZenohInput + correlated). Incoming is req-3.
        // Unavoidable drop — the oldest correlation (req-1) is evicted.
        let (mut sched, id) = make_scheduler(2);

        sched.add_event(make_zenoh_input("audio", with_request_id("req-1")));
        sched.add_event(make_zenoh_input("audio", with_request_id("req-2")));
        sched.add_event(make_zenoh_input("audio", with_request_id("req-3")));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 2);
        let ids: Vec<_> = queue.iter().filter_map(request_id_of_zenoh).collect();
        assert_eq!(ids, vec!["req-2".to_string(), "req-3".to_string()]);
    }

    #[test]
    fn zenoh_drop_oldest_preserves_correlated_when_non_correlated_present() {
        // ZenohInput mirror of `drop_oldest_preserves_correlated_when_non_correlated_present`.
        // A correlated ZenohInput must not be evicted when non-correlated items are available.
        let (mut sched, id) = make_scheduler(3);

        sched.add_event(make_zenoh_input("audio", with_request_id("req-1")));
        sched.add_event(make_zenoh_input("audio", MetadataParameters::new()));
        sched.add_event(make_zenoh_input("audio", MetadataParameters::new()));
        sched.add_event(make_zenoh_input("audio", MetadataParameters::new()));

        let queue = &sched.event_queues[&id].1;
        assert_eq!(queue.len(), 3);
        assert!(
            queue
                .iter()
                .any(|e| request_id_of_zenoh(e).as_deref() == Some("req-1")),
            "correlated ZenohInput was dropped even though non-correlated events were available"
        );
    }

    fn make_all_inputs_closed() -> EventItem {
        EventItem::NodeEvent {
            event: NodeEvent::AllInputsClosed,
        }
    }

    fn kind(event: &EventItem) -> &'static str {
        match event {
            EventItem::NodeEvent {
                event: NodeEvent::Input { .. },
                ..
            }
            | EventItem::ZenohInput { .. } => "input",
            EventItem::NodeEvent {
                event: NodeEvent::AllInputsClosed,
                ..
            } => "all-inputs-closed",
            EventItem::NodeEvent {
                event: NodeEvent::Stop,
                ..
            } => "stop",
            _ => "other",
        }
    }

    fn drain_kinds(sched: &mut Scheduler) -> Vec<&'static str> {
        std::iter::from_fn(|| sched.next())
            .map(|e| kind(&e))
            .collect()
    }

    // A node that falls behind has inputs queued when its last upstream exits.
    // `AllInputsClosed` (which the node sees as `Stop`) must not overtake them,
    // or a node that breaks on `Stop` silently loses the tail of its inputs.
    #[test]
    fn all_inputs_closed_waits_for_queued_inputs() {
        let (mut sched, _id) = make_scheduler(10);

        for _ in 0..3 {
            sched.add_event(make_input("audio", MetadataParameters::new()));
        }
        sched.add_event(make_all_inputs_closed());

        assert_eq!(
            drain_kinds(&mut sched),
            ["input", "input", "input", "all-inputs-closed"]
        );
    }

    // Zenoh data can still land after `AllInputsClosed` (it takes a different
    // path than the daemon's control events). Data that reaches the scheduler
    // before the notice is yielded is delivered first too. Data still in flight
    // once it is yielded is not: the stream stops reading new events then.
    #[test]
    fn all_inputs_closed_waits_for_inputs_queued_after_it() {
        let (mut sched, _id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_all_inputs_closed());
        sched.add_event(make_zenoh_input("audio", MetadataParameters::new()));

        assert_eq!(
            drain_kinds(&mut sched),
            ["input", "input", "all-inputs-closed"]
        );
    }

    // A held `AllInputsClosed` sits at the front of the control queue for as
    // long as inputs are queued, so overflow must not pick it as the oldest
    // ordinary event to evict.
    #[test]
    fn all_inputs_closed_survives_non_input_queue_overflow() {
        let (mut sched, _id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_all_inputs_closed());
        for i in 0..NON_INPUT_EVENT_QUEUE_SIZE + 25 {
            sched.add_event(make_input_closed(&format!("in-{i}")));
        }

        assert!(
            sched.non_input.iter().any(is_all_inputs_closed),
            "AllInputsClosed must survive non-input queue overflow"
        );
    }

    // ---- dora-rs/dora#4573: initial input order is by id, not hash order ----

    /// A scheduler with an empty queue of capacity 10 for each of `ids`.
    fn scheduler_for(ids: &[&str]) -> Scheduler {
        let queues = ids
            .iter()
            .map(|id| (DataId::from(id.to_string()), (10, VecDeque::new())))
            .collect();
        Scheduler::with_policies(queues, HashMap::new())
    }

    /// Drain the scheduler, returning the input id of each yielded input.
    fn drain_input_ids(sched: &mut Scheduler) -> Vec<String> {
        std::iter::from_fn(|| sched.next())
            .filter_map(|e| input_id(&e).map(ToString::to_string))
            .collect()
    }

    // `with_policies` takes a `HashMap`, whose iteration order is randomized
    // per map. Seeding the LRU order from it made the first round of ready
    // inputs come out in a different order from run to run. Each `HashMap`
    // gets fresh hash keys, so 64 schedulers would expose hash order.
    #[test]
    fn initial_input_order_is_sorted_by_id() {
        let ids = ["delta", "alpha", "echo", "charlie", "bravo"];
        for _ in 0..64 {
            let mut sched = scheduler_for(&ids);
            for id in ids {
                sched.add_event(make_input(id, MetadataParameters::new()));
            }
            assert_eq!(
                drain_input_ids(&mut sched),
                ["alpha", "bravo", "charlie", "delta", "echo"]
            );
        }
    }

    // After the sorted start, the served id moves to the back and empty queues
    // are skipped without being rotated.
    #[test]
    fn lru_rotation_after_sorted_start() {
        let mut sched = scheduler_for(&["c", "b", "a"]);
        for id in ["a", "a", "c"] {
            sched.add_event(make_input(id, MetadataParameters::new()));
        }
        // `b` is empty and skipped; `a` rotates behind `c`.
        assert_eq!(drain_input_ids(&mut sched), ["a", "c", "a"]);

        // LRU order is now [b, c, a]: `b` was never served, so it goes first.
        for id in ["a", "b"] {
            sched.add_event(make_input(id, MetadataParameters::new()));
        }
        assert_eq!(drain_input_ids(&mut sched), ["b", "a"]);
    }

    // An input with no configured queue joins the LRU order behind the
    // configured inputs, whatever its id.
    #[test]
    fn unconfigured_input_starts_after_sorted_inputs() {
        let mut sched = scheduler_for(&["c", "b"]);
        for id in ["a", "c", "b"] {
            sched.add_event(make_input(id, MetadataParameters::new()));
        }
        assert_eq!(drain_input_ids(&mut sched), ["b", "c", "a"]);
    }

    // A daemon `Stop` keeps its priority, even past a held `AllInputsClosed`.
    #[test]
    fn stop_still_overtakes_queued_inputs() {
        let (mut sched, _id) = make_scheduler(10);

        sched.add_event(make_input("audio", MetadataParameters::new()));
        sched.add_event(make_all_inputs_closed());
        sched.add_event(make_stop());

        assert_eq!(
            drain_kinds(&mut sched),
            ["stop", "input", "all-inputs-closed"]
        );
    }
}
