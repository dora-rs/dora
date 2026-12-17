use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex, PoisonError},
};

use tokio::{
    sync::mpsc::{self, error::TrySendError},
    time::{Duration, Instant},
};

pub struct TopicFrame {
    pub subscription_id: uuid::Uuid,
    pub payload: std::sync::Arc<Vec<u8>>,
}

/// How long a CLI connection's channel may refuse every frame offered to it
/// before [`crate::handlers::send_topic_frames`] closes its subscribers: a CLI
/// that has stopped reading. About the bound the former 100 consecutive 100 ms
/// send timeouts gave, without the event loop spending that time waiting.
pub(crate) const MAX_TOPIC_SUBSCRIBER_STALL: Duration = Duration::from_secs(10);

/// Minimum gap between warnings while a subscriber remains active.
const DROP_WARNING_INTERVAL: Duration = Duration::from_secs(5);

/// The sending end of one CLI connection's topic-frame channel, shared by all
/// of that connection's subscriptions.
///
/// It also carries since when the channel has refused every frame offered to
/// it, from any of those subscriptions. The stall is tracked per connection,
/// not per subscription, because the subscriptions share the channel: on a
/// connection with a busy and a quiet subscription, the busy one can take
/// every slot the reader frees, so the quiet one would find the channel full
/// every time and look stalled while the client is reading (dora-rs/dora#4024
/// review).
#[derive(Clone, Debug)]
pub struct TopicFrameSender {
    tx: mpsc::Sender<TopicFrame>,
    stalled_since: Arc<Mutex<Option<Instant>>>,
}

impl From<mpsc::Sender<TopicFrame>> for TopicFrameSender {
    fn from(tx: mpsc::Sender<TopicFrame>) -> Self {
        Self {
            tx,
            stalled_since: Arc::default(),
        }
    }
}

impl TopicFrameSender {
    fn stalled_since(&self) -> std::sync::MutexGuard<'_, Option<Instant>> {
        self.stalled_since
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
    }
}

/// A CLI connection's topic-frame channel: one sender, cloned for each of the
/// connection's subscriptions.
pub(crate) fn topic_frame_channel(
    capacity: usize,
) -> (TopicFrameSender, mpsc::Receiver<TopicFrame>) {
    let (tx, rx) = mpsc::channel(capacity);
    (tx.into(), rx)
}

/// What became of a frame offered to a subscriber.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum FrameSent {
    /// Queued for the CLI connection.
    Queued,
    /// Dropped because the subscriber's channel was full.
    Dropped,
}

pub(crate) struct TopicSubscriber {
    outputs_by_daemon: BTreeMap<
        dora_message::common::DaemonId,
        Vec<(dora_message::id::NodeId, dora_message::id::DataId)>,
    >,
    sender: Option<TopicFrameSender>,
    /// Subscription ID and frames dropped since its last warning.
    pending_drops: Option<(uuid::Uuid, u64)>,
    last_drop_warning: Option<Instant>,
}

impl TopicSubscriber {
    pub(crate) fn new(
        outputs_by_daemon: BTreeMap<
            dora_message::common::DaemonId,
            Vec<(dora_message::id::NodeId, dora_message::id::DataId)>,
        >,
        sender: impl Into<TopicFrameSender>,
    ) -> Self {
        Self {
            outputs_by_daemon,
            sender: Some(sender.into()),
            pending_drops: None,
            last_drop_warning: None,
        }
    }

    pub(crate) fn outputs_by_daemon(
        &self,
    ) -> &BTreeMap<
        dora_message::common::DaemonId,
        Vec<(dora_message::id::NodeId, dora_message::id::DataId)>,
    > {
        &self.outputs_by_daemon
    }

    /// Offer `frame` to the subscriber without waiting, as of `now`.
    ///
    /// This runs on the coordinator's event loop, so waiting for room would
    /// hold up the whole coordinator behind one slow CLI. A full channel drops
    /// the frame instead, with a rate-limited warning; topic debug frames are
    /// droppable.
    pub(crate) fn send_frame(
        &mut self,
        frame: TopicFrame,
        now: Instant,
    ) -> eyre::Result<FrameSent> {
        let sender = self
            .sender
            .as_ref()
            .ok_or_else(|| eyre::eyre!("subscriber is closed"))?;
        let subscription_id = frame.subscription_id;
        match sender.tx.try_send(frame) {
            Ok(()) => {
                *sender.stalled_since() = None;
                Ok(FrameSent::Queued)
            }
            Err(TrySendError::Full(_)) => {
                sender.stalled_since().get_or_insert(now);
                let (_, count) = self.pending_drops.get_or_insert((subscription_id, 0));
                *count += 1;
                self.flush_drop_warning_if_due(now);
                Ok(FrameSent::Dropped)
            }
            Err(TrySendError::Closed(_)) => Err(eyre::eyre!("WS topic subscriber channel closed")),
        }
    }

    pub(crate) fn flush_drop_warning_if_due(&mut self, now: Instant) {
        if self.pending_drops.is_some()
            && self
                .last_drop_warning
                .is_none_or(|last| now.saturating_duration_since(last) >= DROP_WARNING_INTERVAL)
        {
            self.flush_drop_warning();
            self.last_drop_warning = Some(now);
        }
    }

    fn flush_drop_warning(&mut self) {
        if let Some((subscription_id, count)) = self.pending_drops.take() {
            tracing::warn!(
                %subscription_id,
                "dropped {count} topic debug frame(s): the CLI subscriber is not keeping up"
            );
        }
    }

    #[cfg(test)]
    pub(crate) fn pending_drop_count(&self) -> u64 {
        self.pending_drops.map_or(0, |(_, count)| count)
    }

    /// How long, as of `now`, this subscriber's connection has refused every
    /// frame offered to it (from any of its subscriptions), if it does.
    pub(crate) fn stalled_for(&self, now: Instant) -> Option<Duration> {
        let since = (*self.sender.as_ref()?.stalled_since())?;
        Some(now.duration_since(since))
    }

    pub(crate) fn is_closed(&self) -> bool {
        match &self.sender {
            None => true,
            Some(sender) => sender.tx.is_closed(),
        }
    }

    pub(crate) fn close(&mut self) {
        self.flush_drop_warning();
        self.sender = None;
    }
}

impl Drop for TopicSubscriber {
    fn drop(&mut self) {
        self.flush_drop_warning();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use std::sync::atomic::{AtomicUsize, Ordering};

    struct WarningCount(Arc<AtomicUsize>);

    impl tracing::Subscriber for WarningCount {
        fn enabled(&self, metadata: &tracing::Metadata<'_>) -> bool {
            *metadata.level() == tracing::Level::WARN
        }

        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }

        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}

        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}

        fn event(&self, _: &tracing::Event<'_>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }

        fn enter(&self, _: &tracing::span::Id) {}

        fn exit(&self, _: &tracing::span::Id) {}
    }

    fn new_subscriber(
        capacity: usize,
    ) -> (TopicSubscriber, tokio::sync::mpsc::Receiver<TopicFrame>) {
        let (tx, rx) = tokio::sync::mpsc::channel(capacity);
        (TopicSubscriber::new(BTreeMap::new(), tx), rx)
    }

    #[tokio::test]
    async fn close_signals_eof_to_receiver() {
        // Regression test for #236 fix (PR #238): when a dataflow finishes,
        // the coordinator calls close() on each subscriber and the CLI must
        // see EOF on data_rx rather than hanging.
        let (mut sub, mut rx) = new_subscriber(4);
        assert!(!sub.is_closed());
        sub.close();
        assert!(sub.is_closed());
        assert!(rx.recv().await.is_none());
    }

    fn frame() -> TopicFrame {
        TopicFrame {
            subscription_id: uuid::Uuid::new_v4(),
            payload: std::sync::Arc::new(Vec::new()),
        }
    }

    #[test]
    fn teardown_reports_pending_drops_once() {
        for close in [false, true] {
            let warnings = Arc::new(AtomicUsize::new(0));
            tracing::subscriber::with_default(WarningCount(warnings.clone()), || {
                let (mut sub, _receiver) = new_subscriber(1);
                let subscription_id = uuid::Uuid::new_v4();
                let frame = || TopicFrame {
                    subscription_id,
                    payload: Arc::default(),
                };
                let now = Instant::now();
                assert_eq!(sub.send_frame(frame(), now).unwrap(), FrameSent::Queued);
                for _ in 0..3 {
                    assert_eq!(sub.send_frame(frame(), now).unwrap(), FrameSent::Dropped);
                }
                assert_eq!(sub.pending_drops, Some((subscription_id, 2)));
                assert_eq!(warnings.load(Ordering::Relaxed), 1);
                if close {
                    sub.close();
                    assert_eq!(warnings.load(Ordering::Relaxed), 2);
                    assert_eq!(sub.pending_drops, None);
                }
                drop(sub);
                assert_eq!(warnings.load(Ordering::Relaxed), 2);
            });
        }
    }

    #[tokio::test]
    async fn send_frame_fails_after_close() {
        let (mut sub, _rx) = new_subscriber(4);
        sub.close();
        assert!(sub.send_frame(frame(), Instant::now()).is_err());
    }

    /// A full channel drops the frame rather than waiting, and the stall is
    /// timed from the first refused frame until one is queued again.
    #[tokio::test(start_paused = true)]
    async fn a_full_channel_drops_and_times_the_stall() {
        let (mut sub, mut rx) = new_subscriber(1);
        let start = Instant::now();
        assert_eq!(sub.send_frame(frame(), start).unwrap(), FrameSent::Queued);
        assert_eq!(sub.stalled_for(start), None);

        assert_eq!(sub.send_frame(frame(), start).unwrap(), FrameSent::Dropped);
        let later = start + Duration::from_secs(3);
        assert_eq!(sub.send_frame(frame(), later).unwrap(), FrameSent::Dropped);
        assert_eq!(sub.stalled_for(later), Some(Duration::from_secs(3)));

        rx.try_recv().expect("the queued frame");
        assert_eq!(sub.send_frame(frame(), later).unwrap(), FrameSent::Queued);
        assert_eq!(
            sub.stalled_for(later),
            None,
            "a queued frame ends the stall"
        );
    }

    #[tokio::test(start_paused = true)]
    async fn warning_flushes_at_the_deadline_without_resetting_the_shared_stall() {
        let (sender, _receiver) = topic_frame_channel(1);
        let mut sub = TopicSubscriber::new(BTreeMap::new(), sender.clone());
        let sibling = TopicSubscriber::new(BTreeMap::new(), sender);
        let start = Instant::now();
        assert_eq!(sub.send_frame(frame(), start).unwrap(), FrameSent::Queued);
        assert_eq!(sub.send_frame(frame(), start).unwrap(), FrameSent::Dropped);
        let pending = frame();
        let subscription_id = pending.subscription_id;
        let before_deadline = start + Duration::from_secs(1);
        assert_eq!(
            sub.send_frame(pending, before_deadline).unwrap(),
            FrameSent::Dropped
        );
        sub.flush_drop_warning_if_due(before_deadline);
        assert_eq!(sub.pending_drops, Some((subscription_id, 1)));

        let deadline = start + DROP_WARNING_INTERVAL;
        sub.flush_drop_warning_if_due(deadline);
        assert_eq!(sub.pending_drops, None);
        assert_eq!(sub.last_drop_warning, Some(deadline));
        sub.flush_drop_warning_if_due(deadline + DROP_WARNING_INTERVAL);
        assert_eq!(sub.last_drop_warning, Some(deadline));
        assert_eq!(sibling.stalled_for(deadline), Some(DROP_WARNING_INTERVAL));
    }
}
