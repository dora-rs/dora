//! Applies `queue_size` to zenoh inputs from the moment a message arrives.
//!
//! A zenoh payload points into its producer's shared memory, so every message
//! waiting in a node that reads more slowly than its producer holds on to some
//! of that memory, and enough of them use it all up. Each input therefore keeps
//! a list of its waiting messages, in the ingress channel and then in the
//! scheduler's queue. Once the list is longer than `queue_size`, the oldest
//! message's payload is released. The message itself stays where it is, so the
//! order of everything else doesn't change, and the node skips it when it gets
//! to it ([`EventItem::settle`](super::thread::EventItem::settle)). A payload
//! is counted as a drop by whichever side releases it: the list here or the
//! scheduler's eviction.
//!
//! A released message still sits in the channel or the queue until the node
//! skips it, so the stream keeps a count of them (see `Slot`) to tell whether
//! anything deliverable is left (`EventStream::is_empty`).
//!
//! Nothing is released once `Stop` or `AllInputsClosed` is in the channel. The
//! node reads nothing that arrives after either, so a message behind it must
//! not release one ahead of it.

use std::{
    collections::VecDeque,
    sync::{
        Arc, Mutex, MutexGuard, OnceLock, Weak,
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
    },
};

use arrow::array::ArrayData;
use dora_core::config::DataId;
use dora_message::{
    config::{Input, QueuePolicy},
    metadata::{Metadata, carries_pattern_correlation},
};

use super::should_warn_drop;

/// The payload of a waiting message, or `None` once it was taken for
/// delivery or released.
#[derive(Debug)]
pub(crate) struct Slot {
    data: Mutex<Option<ArrayData>>,
    /// Set when the bound releases the payload: the stream's count of released
    /// messages still waiting, which this slot leaves when it is dropped, i.e.
    /// when the node skips or evicts its message.
    released: OnceLock<Arc<AtomicUsize>>,
}

impl Slot {
    fn new(data: ArrayData) -> Self {
        Self {
            data: Mutex::new(Some(data)),
            released: OnceLock::new(),
        }
    }
}

impl Drop for Slot {
    fn drop(&mut self) {
        if let Some(released) = self.released.get() {
            released.fetch_sub(1, Ordering::Release);
        }
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The payload of a zenoh-delivered input.
#[derive(Debug)]
pub(crate) enum ZenohPayload {
    /// Waiting to be delivered. Its input's [`ArrivalBound`] may release it.
    Waiting(Arc<Slot>),
    /// Taken for delivery, or never under a bound. Nothing can release it.
    Settled(ArrayData),
}

impl ZenohPayload {
    /// Takes the payload for delivery, so the bound can no longer release it.
    /// Returns `None` if the bound already did.
    pub(crate) fn settle(self) -> Option<Self> {
        match self {
            Self::Waiting(slot) => lock(&slot.data).take().map(Self::Settled),
            settled => Some(settled),
        }
    }

    /// The data, or `None` if the bound released it.
    pub(crate) fn data(&self) -> Option<ArrayData> {
        match self {
            Self::Waiting(slot) => lock(&slot.data).clone(),
            Self::Settled(data) => Some(data.clone()),
        }
    }

    /// The data of a [settled](Self::settle) payload.
    pub(crate) fn into_settled_data(self) -> ArrayData {
        match self {
            Self::Settled(data) => data,
            Self::Waiting(_) => panic!("a zenoh payload is settled before its data is read"),
        }
    }
}

/// Lets an [`ArrivalBound`] release a payload after its message is sent.
pub(crate) struct Waiting(Weak<Slot>);

/// Keeps at most `queue_size` payloads of one `drop_oldest` input waiting in
/// the node.
pub(crate) struct ArrivalBound {
    input_id: DataId,
    cap: usize,
    /// Payloads of this input's waiting messages, oldest first.
    waiting: Mutex<VecDeque<Weak<Slot>>>,
    /// The input's ingress drop count, which `drain_drop_counts` reports.
    dropped: Arc<AtomicU64>,
    /// Set by the event thread just before it puts `Stop` or `AllInputsClosed`
    /// in the channel.
    stop_enqueued: Arc<AtomicBool>,
    /// The stream's count of released messages that are still waiting.
    released: Arc<AtomicUsize>,
}

impl ArrivalBound {
    /// The bound for `input`, or `None` for a `backpressure` input, which never
    /// drops.
    pub(crate) fn for_input(
        input_id: DataId,
        input: &Input,
        dropped: Arc<AtomicU64>,
        stop_enqueued: Arc<AtomicBool>,
        released: Arc<AtomicUsize>,
    ) -> Option<Self> {
        let policy = input.queue_policy.unwrap_or_default();
        (policy == QueuePolicy::DropOldest).then(|| Self {
            input_id,
            cap: policy.effective_cap(
                input
                    .queue_size
                    .unwrap_or(dora_message::config::DEFAULT_QUEUE_SIZE),
            ),
            waiting: Mutex::default(),
            dropped,
            stop_enqueued,
            released,
        })
    }

    /// Wraps `data` to send. Service and action messages are never released;
    /// the scheduler's eviction spares them too.
    pub(crate) fn wrap(
        &self,
        data: ArrayData,
        metadata: &Metadata,
    ) -> (ZenohPayload, Option<Waiting>) {
        if carries_pattern_correlation(&metadata.parameters) {
            return (ZenohPayload::Settled(data), None);
        }
        let slot = Arc::new(Slot::new(data));
        let waiting = Waiting(Arc::downgrade(&slot));
        (ZenohPayload::Waiting(slot), Some(waiting))
    }

    /// Adds a message that was just sent to the list and, if that makes the
    /// list longer than `queue_size`, releases the oldest payload. It runs after
    /// the send so that a message the full channel turned away doesn't push
    /// out one that is already waiting.
    pub(crate) fn admit(&self, sent: Waiting) {
        // A message sent after `Stop` is never read, so it must not cost the
        // node one that was sent before.
        if self.stop_enqueued.load(Ordering::SeqCst) {
            return;
        }
        let released = {
            let mut waiting = lock(&self.waiting);
            // Forget messages that have since been delivered or discarded.
            waiting.retain(|slot| slot.strong_count() > 0);
            waiting.push_back(sent.0);
            // The list was within the cap before this message, so at most one
            // has to go.
            waiting.len() > self.cap
                && waiting
                    .pop_front()
                    .and_then(|slot| slot.upgrade())
                    .is_some_and(|slot| {
                        let released = lock(&slot.data).take().is_some();
                        if released {
                            // Counted while `slot` is held here, so its drop
                            // can't take it out of the count first.
                            let _ = slot.released.set(self.released.clone());
                            self.released.fetch_add(1, Ordering::Release);
                        }
                        released
                    })
        };
        if released {
            let drops = self.dropped.fetch_add(1, Ordering::Relaxed) + 1;
            if should_warn_drop(drops) {
                tracing::warn!(
                    drops,
                    "Discarding event for input `{}` due to queue size limit",
                    self.input_id
                );
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn stop_enqueued(&self) -> &AtomicBool {
        &self.stop_enqueued
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_message::metadata::{MetadataParameters, Parameter};

    fn input(queue_size: usize) -> Input {
        serde_yaml::from_str(&format!("source: a/out\nqueue_size: {queue_size}\n")).unwrap()
    }

    fn metadata(params: MetadataParameters) -> Metadata {
        Metadata::from_parameters(dora_core::uhlc::HLC::default().new_timestamp(), params)
    }

    fn sample(value: i32) -> ArrayData {
        use arrow::array::Array;
        arrow::array::Int32Array::from(vec![value]).into_data()
    }

    /// Wraps and admits `value`, as delivering it does when the send succeeds.
    fn send(bound: &ArrivalBound, value: i32, params: MetadataParameters) -> ZenohPayload {
        let (payload, waiting) = bound.wrap(sample(value), &metadata(params));
        if let Some(waiting) = waiting {
            bound.admit(waiting);
        }
        payload
    }

    fn value(payload: ZenohPayload) -> Option<i32> {
        payload
            .settle()
            .map(|p| arrow::array::Int32Array::from(p.into_settled_data()).value(0))
    }

    /// The oldest waiting payloads are released first and each is counted
    /// once. A payload already taken for delivery doesn't count toward the cap
    /// and is never released.
    #[test]
    fn releases_the_oldest_waiting_payloads_beyond_queue_size() {
        let dropped = Arc::new(AtomicU64::new(0));
        let bound = ArrivalBound::for_input(
            "cam".into(),
            &input(2),
            dropped.clone(),
            Arc::default(),
            Arc::default(),
        )
        .unwrap();

        let settled = send(&bound, 1, MetadataParameters::new()).settle().unwrap();
        let waiting: Vec<_> = (2..=5)
            .map(|v| send(&bound, v, MetadataParameters::new()))
            .collect();

        assert_eq!(value(settled), Some(1));
        assert_eq!(
            waiting.into_iter().map(value).collect::<Vec<_>>(),
            [None, None, Some(4), Some(5)]
        );
        assert_eq!(dropped.load(Ordering::Relaxed), 2);
    }

    /// A released payload stays in the stream's count until its message is
    /// dropped, i.e. skipped or evicted by the node.
    #[test]
    fn counts_released_payloads_until_their_message_is_dropped() {
        let released = Arc::new(AtomicUsize::new(0));
        let bound = ArrivalBound::for_input(
            "cam".into(),
            &input(1),
            Arc::default(),
            Arc::default(),
            released.clone(),
        )
        .unwrap();

        let first = send(&bound, 1, MetadataParameters::new());
        assert_eq!(released.load(Ordering::Acquire), 0);
        let second = send(&bound, 2, MetadataParameters::new());
        assert_eq!(released.load(Ordering::Acquire), 1);

        assert_eq!(value(second), Some(2));
        assert_eq!(released.load(Ordering::Acquire), 1);
        assert_eq!(value(first), None);
        assert_eq!(released.load(Ordering::Acquire), 0);
    }

    /// A service or action message is never released and doesn't count toward
    /// the cap.
    #[test]
    fn keeps_correlated_messages() {
        let dropped = Arc::new(AtomicU64::new(0));
        let bound = ArrivalBound::for_input(
            "srv".into(),
            &input(1),
            dropped.clone(),
            Arc::default(),
            Arc::default(),
        )
        .unwrap();
        let mut params = MetadataParameters::new();
        params.insert(
            dora_message::metadata::REQUEST_ID.into(),
            Parameter::String("req-1".into()),
        );

        let response = send(&bound, 1, params);
        let plain: Vec<_> = (2..=3)
            .map(|v| send(&bound, v, MetadataParameters::new()))
            .collect();

        assert_eq!(value(response), Some(1));
        assert_eq!(
            plain.into_iter().map(value).collect::<Vec<_>>(),
            [None, Some(3)]
        );
    }

    #[test]
    fn backpressure_inputs_have_no_bound() {
        let input: Input =
            serde_yaml::from_str("source: a/out\nqueue_size: 1\nqueue_policy: backpressure\n")
                .unwrap();
        assert!(
            ArrivalBound::for_input(
                "cmd".into(),
                &input,
                Arc::default(),
                Arc::default(),
                Arc::default()
            )
            .is_none()
        );
    }
}
