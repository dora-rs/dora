//! Checks that the consumers of an output can open this node's shared-memory
//! pool, before the first payload goes through it (dora-rs/dora#4749).
//!
//! The markers of the startup handshake have no payload, so their acks don't
//! prove this. Zenoh locks every segment that it opens, so a consumer can run
//! into its locked-memory limit (`ulimit -l`). Zenoh then drops the payload in
//! the consumer, and neither side is told.
//!
//! So this node sends two more markers, one with a payload from the pool and
//! right behind it one without. A consumer that only acks the second one can't
//! open the pool. By then it has received everything that was published before,
//! so the output can move to the daemon path without messages overtaking each
//! other (dora-rs/dora#2891). A consumer that doesn't answer at all is most
//! likely gone. It must not cost the others the direct path.
//!
//! The startup handshake can't do this, because a consumer never closes a pool
//! that it has opened. Asking for every output at startup would make a consumer
//! lock the pools of all its senders, even if they only send small messages.

use super::{DirectOutput, ZENOH_STARTUP_GRACE};
use dora_core::uhlc;
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::mpsc,
    time::{Duration, Instant},
};
use tracing::{debug, warn};
use zenoh::{
    Wait,
    bytes::ZBytes,
    shm::{GarbageCollect, PosixShmProviderBackend, ShmProvider, ZShm},
};

/// The input of a consumer, as `(node, input)`.
pub(super) type Consumer = (String, String);

/// An ack: who sent it, and the timestamp of the marker that it answers.
pub(super) type Ack = (Consumer, uhlc::Timestamp);

/// How often the markers are sent before a consumer counts as unable to open
/// the pool. The data publishers drop messages under congestion, and a single
/// lost marker must not cost an output the direct path.
const ROUNDS: u32 = 3;

impl DirectOutput {
    /// Whether the next payload may be sent from the pool of `provider`. If not,
    /// it has to take the daemon path.
    ///
    /// Asks the consumers before the output's first such payload and waits for
    /// their answers, which normally takes one round trip. If one of them can't
    /// open the pool, the output is on the daemon path for the rest of the run.
    ///
    /// `diag` is explained at [`DoraNode::zenoh_publish`](super::DoraNode::zenoh_publish).
    pub(super) fn may_use_pool(
        &self,
        provider: &ShmProvider<PosixShmProviderBackend>,
        clock: &uhlc::HLC,
        diag: bool,
    ) -> bool {
        // Without required consumers there is nobody to ask.
        let Some(state) = &self.ack_state else {
            return true;
        };
        if state.pool_check.get().is_some() {
            return true;
        }
        // While nobody is subscribed, a payload goes nowhere anyway. A consumer
        // that restarts right now is asked once it is back.
        let status = self.publisher.matching_status().wait();
        if status.is_ok_and(|status| !status.matching()) {
            return true;
        }
        let output = &state.output_id;
        let payload = match provider.alloc(1).with_policy::<GarbageCollect>().wait() {
            Ok(chunk) => ZShm::from(chunk),
            Err(e) => {
                // The pool is full right now, so ask before the next payload.
                debug!(%output, "can't check the shared-memory pool yet ({e})");
                return false;
            }
        };
        let (sender, acks) = mpsc::channel();
        if state.pool_check.set(sender).is_err() {
            return true;
        }
        if diag {
            warn!("output `{output}`: entering SHM pool check (dora-rs/dora#2742 diagnostic)");
        }

        let answers = ask_consumers(
            &state.required,
            &acks,
            clock.get_id(),
            ZENOH_STARTUP_GRACE / ROUNDS,
            || {
                [ZBytes::from(payload.clone()), ZBytes::new()]
                    .map(|payload| self.put_marker(payload, clock))
            },
        );
        let consumers_with = |answer: Option<bool>| -> Vec<String> {
            let consumers = state.required.iter();
            consumers
                .filter(|consumer| answers.get(consumer).copied() == answer)
                .map(|(node, input)| format!("{node}/{input}"))
                .collect()
        };
        let silent = consumers_with(None);
        if !silent.is_empty() {
            warn!(
                %output,
                consumers = ?silent,
                "consumers didn't answer within {}ms whether they can open the shared \
                 memory of this node, assuming that they have exited",
                ZENOH_STARTUP_GRACE.as_millis()
            );
        }
        let refusing = consumers_with(Some(false));
        if refusing.is_empty() {
            return true;
        }
        state.leave_direct_path();
        warn!(
            %output,
            consumers = ?refusing,
            "consumers can't open the shared memory of this node; output moves to the \
             slower daemon path for the rest of the run. On Linux, their locked-memory \
             limit (`ulimit -l`) is probably too low, see \
             docs/realtime-tuning.md#memory-locking"
        );
        false
    }
}

/// Asks the `required` consumers whether they can open the pool. A consumer
/// that doesn't answer is missing in the result.
///
/// `send_markers` sends one marker with a payload from the pool, then one
/// without, and returns their timestamps. `clock_id` is the clock they are from.
fn ask_consumers(
    required: &BTreeSet<Consumer>,
    acks: &mpsc::Receiver<Ack>,
    clock_id: &uhlc::ID,
    round_timeout: Duration,
    mut send_markers: impl FnMut() -> [uhlc::Timestamp; 2],
) -> BTreeMap<Consumer, bool> {
    // The markers, and whether their payload is from the pool.
    let mut markers = BTreeMap::new();
    let mut answers = BTreeMap::new();
    for _ in 0..ROUNDS {
        let mut waiting_for = required.clone();
        waiting_for.retain(|consumer| answers.get(consumer) != Some(&true));
        if waiting_for.is_empty() {
            break;
        }
        let [pool_marker, empty_marker] = send_markers();
        markers.extend([(pool_marker, true), (empty_marker, false)]);

        let deadline = Instant::now() + round_timeout;
        while !waiting_for.is_empty() {
            let timeout = deadline.saturating_duration_since(Instant::now());
            let Ok((consumer, marker)) = acks.recv_timeout(timeout) else {
                break;
            };
            let can_open = match markers.get(&marker) {
                Some(from_pool) => *from_pool,
                // Consumers of dora 1.2 and older stamp acks with their own
                // clock. That doesn't tell which marker arrived, so keep the
                // direct path as before.
                None if marker.get_id() != clock_id => true,
                // A late answer to the startup handshake.
                None => continue,
            };
            if required.contains(&consumer) {
                waiting_for.remove(&consumer);
                *answers.entry(consumer).or_insert(false) |= can_open;
            }
        }
    }
    answers
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::node::{AckState, declare_ack_subscribers, local_zenoh_session};
    use dora_message::{
        DataflowId,
        daemon_to_node::RequiredAcker,
        id::{DataId, NodeId},
        metadata::Metadata,
    };
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    use zenoh::shm::ShmProviderBuilder;

    fn consumer(node: &str) -> Consumer {
        (node.to_owned(), "input".to_owned())
    }

    /// Asks `required`. `acks(round, pool, empty)` returns the acks to the two
    /// markers of a round. Returns the answers and the number of rounds.
    fn ask(
        required: &[&str],
        clock: &uhlc::HLC,
        mut acks: impl FnMut(
            u32,
            uhlc::Timestamp,
            uhlc::Timestamp,
        ) -> Vec<(&'static str, uhlc::Timestamp)>,
    ) -> (Vec<(String, bool)>, u32) {
        let required = required.iter().map(|node| consumer(node)).collect();
        let (sender, receiver) = mpsc::channel();
        let mut rounds = 0;
        let round_timeout = Duration::from_millis(20);
        let answers = ask_consumers(&required, &receiver, clock.get_id(), round_timeout, || {
            let [pool, empty] = [clock.new_timestamp(), clock.new_timestamp()];
            for (node, marker) in acks(rounds, pool, empty) {
                sender.send((consumer(node), marker)).unwrap();
            }
            rounds += 1;
            [pool, empty]
        });
        let answers = answers
            .into_iter()
            .map(|((node, _), answer)| (node, answer));
        (answers.collect(), rounds)
    }

    fn answer(node: &str, can_open: bool) -> (String, bool) {
        (node.to_owned(), can_open)
    }

    #[test]
    fn consumers_that_get_the_pool_marker_can_open_the_pool() {
        let clock = uhlc::HLC::default();
        let result = ask(&["a", "b"], &clock, |_, pool, empty| {
            vec![("a", pool), ("a", empty), ("b", pool), ("b", empty)]
        });
        assert_eq!(result, (vec![answer("a", true), answer("b", true)], 1));
    }

    #[test]
    fn a_consumer_that_only_gets_empty_markers_cannot_open_the_pool() {
        let clock = uhlc::HLC::default();
        let result = ask(&["a", "b"], &clock, |_, pool, empty| {
            vec![("a", pool), ("a", empty), ("b", empty)]
        });
        let expected = vec![answer("a", true), answer("b", false)];
        assert_eq!(result, (expected, ROUNDS));
    }

    #[test]
    fn a_lost_marker_only_costs_another_round() {
        let clock = uhlc::HLC::default();
        let result = ask(&["a"], &clock, |round, pool, empty| match round {
            0 => vec![("a", empty)],
            _ => vec![("a", pool), ("a", empty)],
        });
        assert_eq!(result, (vec![answer("a", true)], 2));
    }

    #[test]
    fn a_consumer_that_is_gone_gives_no_answer() {
        let clock = uhlc::HLC::default();
        let result = ask(&["a", "gone"], &clock, |_, pool, empty| {
            vec![("a", pool), ("a", empty)]
        });
        assert_eq!(result, (vec![answer("a", true)], ROUNDS));
    }

    /// Their acks don't say which marker arrived.
    #[test]
    fn a_consumer_with_an_older_node_api_keeps_the_direct_path() {
        let clock = uhlc::HLC::default();
        let old = uhlc::HLC::default();
        let result = ask(&["old"], &clock, |_, _, _| {
            vec![("old", old.new_timestamp())]
        });
        assert_eq!(result, (vec![answer("old", true)], 1));
    }

    /// Acks to the startup handshake can still be on their way when the check
    /// starts, and nodes that are not required to ack may do so, too.
    #[test]
    fn unrelated_acks_are_ignored() {
        let clock = uhlc::HLC::default();
        let startup = clock.new_timestamp();
        let late = |marker| vec![("a", startup), ("stranger", marker), ("a", marker)];
        let result = ask(&["a"], &clock, |_, pool, _| late(pool));
        assert_eq!(result, (vec![answer("a", true)], 1));
        let result = ask(&["a"], &clock, |_, _, empty| late(empty));
        assert_eq!(result, (vec![answer("a", false)], ROUNDS));
    }

    /// The whole sender side over a real zenoh session, against a consumer that
    /// does or doesn't get payloads from the pool.
    #[test]
    fn an_output_leaves_the_direct_path_if_its_consumer_cannot_open_the_pool() {
        let Ok(provider) = ShmProviderBuilder::default_backend(64 * 1024).wait() else {
            eprintln!("skipping: no zenoh SHM provider on this host");
            return;
        };
        let session = local_zenoh_session();
        let clock = uhlc::HLC::default();

        for can_open in [true, false] {
            let dataflow_id = DataflowId::new_v4();
            let node_id = NodeId::from("sender".to_owned());
            let output_id = DataId::from("image".to_owned());
            let topic =
                dora_core::topics::zenoh_output_publish_topic(dataflow_id, &node_id, &output_id);
            let ack_topic =
                dora_core::topics::zenoh_output_ack_topic(dataflow_id, &node_id, &output_id);

            let ready = Arc::new(AtomicBool::new(true));
            let required = BTreeSet::from([RequiredAcker {
                node_id: NodeId::from("sink".to_owned()),
                input_id: DataId::from("camera".to_owned()),
            }]);
            let state = Arc::new(AckState::new(output_id, &required, ready.clone()));
            let output = DirectOutput {
                publisher: session.declare_publisher(topic.clone()).wait().unwrap(),
                ready: ready.clone(),
                ack_state: Some(state.clone()),
            };
            let _acks =
                declare_ack_subscribers(&session, dataflow_id, &node_id, &mut vec![state.clone()]);

            // Nobody to ask yet, so don't wait, and ask later.
            assert!(output.may_use_pool(&provider, &clock, false));
            assert!(state.pool_check.get().is_none());

            let ack_session = session.clone();
            let _sink = session
                .declare_subscriber(topic)
                .callback(move |sample| {
                    if sample.payload().as_shm().is_some() && !can_open {
                        return; // what zenoh does if it can't open the pool
                    }
                    let attachment = sample.attachment().unwrap().to_bytes();
                    let marker: Metadata = dora_message::decode(&attachment).unwrap();
                    assert!(marker.is_startup_marker());
                    let ack = Metadata::startup_ack(marker.timestamp(), "sink", "camera");
                    let ack = dora_message::encode(&ack).unwrap();
                    let put = ack_session.put(ack_topic.clone(), &[][..]);
                    put.attachment(ack).wait().unwrap();
                })
                .wait()
                .unwrap();

            assert_eq!(output.may_use_pool(&provider, &clock, false), can_open);
            assert_eq!(ready.load(Ordering::Relaxed), can_open);

            // Late acks can't bring it back.
            state.record("sink", "camera");
            assert_eq!(ready.load(Ordering::Relaxed), can_open);
        }
    }
}
