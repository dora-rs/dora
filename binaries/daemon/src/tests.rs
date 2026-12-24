use super::*;
use crate::coordinator_events::{
    apply_state_catch_up_entries, deliver_param_delete_strict, deliver_param_update_strict,
};
use crate::node_exit::{DEFAULT_FINISH_DRAIN_GRACE, parse_finish_drain_grace};
use crate::pending::{DataflowStatus, PendingNodes};
use crate::running_dataflow::{HandleReplacement, StopProcessPolicy};
use crate::test_tracing::LevelCapture;
use std::sync::Arc;
use std::sync::atomic::AtomicU32;

use aligned_vec::AVec;
use crossbeam::queue::ArrayQueue;
use dora_core::config::InputMapping;
use dora_message::{
    coordinator_to_daemon::{StateCatchUpEntry, StateCatchUpOperation},
    daemon_to_node::{DaemonReply, NodeEvent},
    descriptor::{Descriptor, RestartPolicy},
    id::OperatorId,
    metadata,
    node_config::NodeConfigV2 as NodeConfig,
    node_to_daemon::NodeHealth,
};
use std::sync::atomic::{AtomicBool, AtomicU64};

pub(super) fn test_dataflow() -> RunningDataflow {
    let descriptor = Descriptor::new(vec![]);
    RunningDataflow::new(Uuid::nil(), descriptor)
}

// dora-rs/dora: a node added to an already-running dataflow (via
// `AddNode`) may register a timer input on an interval no existing node
// uses. `start()` is the only place timer tasks are spawned, so the
// `AddNode` handler re-invokes it. This test locks in the property that
// makes that safe: `start()` is idempotent for existing intervals yet
// still spawns a task for a newly-added one.
#[tokio::test]
async fn start_spawns_task_for_interval_added_after_first_start() {
    let mut df = test_dataflow();
    let clock = Arc::new(HLC::default());
    let (events_tx, _events_rx) = mpsc::channel(8);

    let first = Duration::from_millis(100);
    df.timers
        .entry(first)
        .or_default()
        .insert((NodeId::from("a".to_string()), DataId::from("t".to_string())));
    df.start(&events_tx, &clock).await.unwrap();
    assert!(df._timer_handles.contains_key(&first));

    // Simulate a node added later that registers a brand-new interval.
    let second = Duration::from_millis(250);
    df.timers
        .entry(second)
        .or_default()
        .insert((NodeId::from("b".to_string()), DataId::from("t".to_string())));
    df.start(&events_tx, &clock).await.unwrap();

    assert!(df._timer_handles.contains_key(&first));
    assert!(df._timer_handles.contains_key(&second));
    assert_eq!(df._timer_handles.len(), 2);
}

// dora-rs/dora: removing the last subscriber of a timer interval (via
// `RemoveNode`) must cancel that interval's timer task and forget the
// entry, so it doesn't keep ticking to an empty subscriber set for the
// rest of the dataflow's life (#2585). An interval that still has other
// subscribers must be left running.
#[tokio::test]
async fn unsubscribe_last_subscriber_cancels_timer_task() {
    let mut df = test_dataflow();
    let clock = Arc::new(HLC::default());
    let (events_tx, _events_rx) = mpsc::channel(8);

    let node_a = NodeId::from("a".to_string());
    let node_b = NodeId::from("b".to_string());
    let solo = Duration::from_millis(100); // only `a` subscribes
    let shared = Duration::from_millis(250); // `a` and `b` subscribe

    df.timers
        .entry(solo)
        .or_default()
        .insert((node_a.clone(), DataId::from("t".to_string())));
    df.timers
        .entry(shared)
        .or_default()
        .insert((node_a.clone(), DataId::from("t".to_string())));
    df.timers
        .entry(shared)
        .or_default()
        .insert((node_b.clone(), DataId::from("t".to_string())));
    df.start(&events_tx, &clock).await.unwrap();
    assert!(df._timer_handles.contains_key(&solo));
    assert!(df._timer_handles.contains_key(&shared));

    df.unsubscribe_node_from_timers(&node_a);

    // `solo` lost its only subscriber: entry and task both gone.
    assert!(!df.timers.contains_key(&solo));
    assert!(!df._timer_handles.contains_key(&solo));
    // `shared` still has `b`: it keeps its subscriber set and its task.
    assert_eq!(
        df.timers.get(&shared).map(|s| s.len()),
        Some(1),
        "shared interval must keep its remaining subscriber"
    );
    assert!(df._timer_handles.contains_key(&shared));
}

// dora-rs/dora: the `AddNode` handler guards its re-invocation of
// `start()` on `dataflow_started`, so that flag must be set on *every*
// start path. It used to be set only at the single-daemon `Subscribe`
// readiness call site, leaving it `false` for the whole life of a
// distributed dataflow (which starts via the coordinator `AllNodesReady`
// path instead) — so a node added later was silently starved of ticks.
// `start()` now sets the flag itself; this pins that invariant.
#[tokio::test]
async fn start_marks_dataflow_started() {
    let mut df = test_dataflow();
    let clock = Arc::new(HLC::default());
    let (events_tx, _events_rx) = mpsc::channel(8);

    assert!(!df.dataflow_started);
    df.start(&events_tx, &clock).await.unwrap();
    assert!(df.dataflow_started);
}

// The health check measures silence from the first barrier release, so a
// later `start()` (e.g. from `AddNode`) must not move the stamp.
#[tokio::test]
async fn start_stamps_started_at_only_on_first_start() {
    let mut df = test_dataflow();
    let clock = Arc::new(HLC::default());
    let (events_tx, _events_rx) = mpsc::channel(8);

    assert_eq!(df.started_at_millis, 0);
    let before = crate::node_communication::current_millis();
    df.start(&events_tx, &clock).await.unwrap();
    let after = crate::node_communication::current_millis();
    let stamped = df.started_at_millis;
    assert!((before..=after).contains(&stamped));

    tokio::time::sleep(std::time::Duration::from_millis(5)).await;
    df.start(&events_tx, &clock).await.unwrap();
    assert_eq!(df.started_at_millis, stamped);
}

fn test_logger(clock: Arc<HLC>) -> DaemonLogger {
    Logger {
        destination: log::LogDestination::Tracing,
        daemon_id: DaemonId::new(None),
        clock,
    }
    .for_daemon(DaemonId::new(None))
}

// dora-rs/dora#3053: a startup-barrier completion can arrive *during*
// teardown — a pending cohort member subscribing inside the stop grace
// window, that member being killed when the window expires (the death
// trigger from #2970), or a `RemoveNode` dropping the last pending member.
// `should_start_on_barrier_completion` gates all three on `!stop_sent`, so
// a stopping dataflow is never (re)started. Drives `stop_all` rather than
// assigning `stop_sent`, so the test tracks the real teardown entry point.
#[tokio::test]
async fn barrier_completion_does_not_start_a_stopping_dataflow() {
    let clock = Arc::new(HLC::default());
    let mut daemon_logger = test_logger(clock.clone());
    let mut logger = daemon_logger.for_dataflow(Uuid::nil());
    let mut df = test_dataflow();

    // A fresh dataflow whose barrier just completed should start.
    assert!(df.should_start_on_barrier_completion(&DataflowStatus::AllNodesReady));

    // A `Pending` status never starts.
    assert!(!df.should_start_on_barrier_completion(&DataflowStatus::Pending));

    // Once the dataflow is stopping, the same completion must not start it.
    let finish_when = df
        .stop_all(&mut None, &clock, None, false, &mut logger)
        .await
        .unwrap();
    assert!(matches!(finish_when, FinishDataflowWhen::Now));
    assert!(df.stop_sent, "stop_all must record that stop was sent");
    assert!(
        !df.should_start_on_barrier_completion(&DataflowStatus::AllNodesReady),
        "a stopping dataflow must not be started by a completing startup barrier"
    );

    // An already-started dataflow is not started again either.
    let mut df = test_dataflow();
    df.dataflow_started = true;
    assert!(!df.should_start_on_barrier_completion(&DataflowStatus::AllNodesReady));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn finish_dataflow_cleans_local_state_when_coordinator_send_fails() {
    let (coordinator_sender, coordinator_rx) = coordinator::CoordinatorSender::for_test();
    drop(coordinator_rx);
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let dataflow_id = Uuid::new_v4();
    let dataflow = test_dataflow();
    let mut listener_shutdown = dataflow.listener_shutdown_tx.subscribe();
    daemon.running.insert(dataflow_id, dataflow);

    #[cfg(feature = "tensor-pool")]
    {
        unsafe { std::env::set_var("DORA_MEMORY_POOL_CROSS_MACHINE", "1") };
        daemon.pool_subscribe_dataflow(dataflow_id);
        unsafe { std::env::remove_var("DORA_MEMORY_POOL_CROSS_MACHINE") };
        assert!(
            daemon.pool.has_subscriber(&dataflow_id),
            "test setup must create a memory-pool subscriber"
        );
    }

    let result = daemon.finish_dataflow(dataflow_id).await;

    assert!(
        result.is_err(),
        "closed coordinator sender should still report the send failure"
    );
    assert!(
        !daemon.running.contains_key(&dataflow_id),
        "finished dataflow must be removed locally even if coordinator reporting fails"
    );
    assert!(
        daemon.pending_finished_dataflows.contains_key(&dataflow_id),
        "failed finish report must be retained for reconnect retry"
    );
    listener_shutdown
        .changed()
        .await
        .expect("finish_dataflow should signal listener shutdown");
    assert!(*listener_shutdown.borrow());
    #[cfg(feature = "tensor-pool")]
    assert!(
        !daemon.pool.has_subscriber(&dataflow_id),
        "memory-pool subscriber must be removed even when coordinator reporting fails"
    );

    let (coordinator_sender, mut coordinator_rx) = coordinator::CoordinatorSender::for_test();
    daemon.coordinator_sender = Some(coordinator_sender);
    daemon
        .report_pending_finished_dataflows()
        .await
        .expect("retrying pending finish report should succeed");
    assert!(
        !daemon.pending_finished_dataflows.contains_key(&dataflow_id),
        "pending finish report should be removed after successful retry"
    );

    let retried = coordinator_rx
        .recv()
        .await
        .expect("retry should send an event to the coordinator");
    assert!(retried.contains("AllNodesFinished"), "{retried}");
    assert!(retried.contains(&dataflow_id.to_string()), "{retried}");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn failed_pending_finish_retry_does_not_abort_reconnect_cycle() {
    let (coordinator_sender, coordinator_rx) = coordinator::CoordinatorSender::for_test();
    drop(coordinator_rx);

    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;

    let dataflow_id = Uuid::new_v4();
    daemon.pending_finished_dataflows.insert(
        dataflow_id,
        DataflowDaemonResult {
            timestamp: clock.new_timestamp(),
            node_results: BTreeMap::new(),
        },
    );

    let external_events = futures::stream::iter([Timestamped {
        inner: Event::CtrlC,
        timestamp: clock.new_timestamp(),
    }]);
    let (_dora_events_tx, mut dora_events_rx) = mpsc::channel(1);

    let result = daemon
        .run_inner(external_events, &mut dora_events_rx, None)
        .await;

    assert!(
        result.is_ok(),
        "a failed pending finish retry must not abort the reconnect cycle: {result:?}"
    );
    assert!(
        daemon.pending_finished_dataflows.contains_key(&dataflow_id),
        "failed retry must keep the finish report pending for the next reconnect"
    );
}

/// A `Spawn` from a coordinator that predates `dora start` validation must
/// not reach `Duration::from_secs_f64` with a bad timing value, which would
/// panic the daemon and every dataflow on it.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn spawn_rejects_invalid_timing_fields() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let descriptor: Descriptor = serde_json::from_str(
        r#"{ "nodes": [ { "id": "node", "path": "/tmp/dummy", "restart_delay": -1.0 } ] }"#,
    )
    .unwrap();
    let nodes = descriptor.resolve_aliases_and_set_defaults().unwrap();
    let spawn_nodes = nodes.keys().cloned().collect();
    let dataflow_id = Uuid::new_v4();
    let err = daemon
        .spawn_dataflow(
            None,
            dataflow_id,
            std::env::temp_dir(),
            nodes,
            descriptor,
            spawn_nodes,
            false,
            None,
        )
        .await
        .err()
        .expect("spawn must reject a negative restart_delay");
    assert!(format!("{err:#}").contains("restart_delay"), "{err:#}");
    assert!(!daemon.running.contains_key(&dataflow_id));
}

/// A daemon that could not bind the dynamic-node port must refuse a dataflow
/// with a dynamic node: the node would connect to whatever holds the port
/// (another daemon or `dora run`) and never join this dataflow.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn spawn_rejects_dynamic_node_without_listener() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;
    daemon.dynamic_node_port_unavailable = Some(53291);

    let descriptor: Descriptor =
        serde_json::from_str(r#"{ "nodes": [ { "id": "dyn", "path": "dynamic" } ] }"#).unwrap();
    let nodes = descriptor.resolve_aliases_and_set_defaults().unwrap();
    let spawn_nodes = nodes.keys().cloned().collect();
    let dataflow_id = Uuid::new_v4();
    let err = daemon
        .spawn_dataflow(
            None,
            dataflow_id,
            std::env::temp_dir(),
            nodes,
            descriptor,
            spawn_nodes,
            false,
            None,
        )
        .await
        .err()
        .expect("spawn must reject a dynamic node it cannot listen for");
    let msg = format!("{err:#}");
    assert!(msg.contains("`dyn` is a dynamic node"), "{msg}");
    assert!(msg.contains("53291"), "{msg}");
    assert!(msg.contains("DORA_DAEMON_LOCAL_LISTEN_PORT"), "{msg}");
    assert!(!daemon.running.contains_key(&dataflow_id));
}

/// `AddNode` and `ReplaceNode` must refuse a dynamic node too when the
/// dynamic-node port is taken, with the same error as a spawn.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn add_and_replace_reject_dynamic_node_without_listener() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;
    daemon.dynamic_node_port_unavailable = Some(53291);

    let descriptor: Descriptor =
        serde_json::from_str(r#"{ "nodes": [ { "id": "dyn", "path": "dynamic" } ] }"#).unwrap();
    let resolved = descriptor
        .resolve_aliases_and_set_defaults()
        .unwrap()
        .into_values()
        .next()
        .unwrap();
    let dataflow_id = Uuid::new_v4();
    daemon.running.insert(dataflow_id, test_dataflow());

    let (reply_tx, reply_rx) = oneshot::channel();
    let _status = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::AddNode {
                dataflow_id,
                node: resolved.clone(),
                uv: false,
            },
            reply_tx,
        )
        .await
        .expect("AddNode must not fail the daemon loop");
    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::AddNodeResult(Err(err))) => {
            assert!(err.contains("dynamic-node port 53291"), "{err}");
        }
        other => panic!("expected an AddNode error, got {other:?}"),
    }

    let (reply_tx, reply_rx) = oneshot::channel();
    let _status = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::ReplaceNode {
                dataflow_id,
                node: resolved,
                unresolved_node: descriptor.nodes[0].clone(),
                uv: false,
                grace_duration: None,
            },
            reply_tx,
        )
        .await
        .expect("ReplaceNode must not fail the daemon loop");
    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::ReplaceNodeResult(Err(err))) => {
            assert!(err.contains("dynamic-node port 53291"), "{err}");
        }
        other => panic!("expected a ReplaceNode error, got {other:?}"),
    }
}

/// Same for an operator id that is not a valid `DataId` segment: the daemon
/// would panic in `DataId::from` building the runtime node's input/output ids.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn spawn_rejects_invalid_operator_id() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let descriptor: Descriptor = serde_json::from_str(
        r#"{ "nodes": [ { "id": "rt", "operators": [
            { "id": "op", "python": "op.py", "outputs": ["out"] }
        ] } ] }"#,
    )
    .unwrap();
    // Current resolution rejects the bad id, so plant it after resolving, as
    // an older coordinator's `Spawn` could carry it.
    let mut nodes = descriptor.resolve_aliases_and_set_defaults().unwrap();
    for node in nodes.values_mut() {
        if let dora_core::descriptor::CoreNodeKind::Runtime(runtime) = &mut node.kind {
            runtime.operators[0].id = "my op".to_string().into();
        }
    }
    let spawn_nodes = nodes.keys().cloned().collect();
    let dataflow_id = Uuid::new_v4();
    let err = daemon
        .spawn_dataflow(
            None,
            dataflow_id,
            std::env::temp_dir(),
            nodes,
            descriptor,
            spawn_nodes,
            false,
            None,
        )
        .await
        .err()
        .expect("spawn must reject an invalid operator id");
    assert!(
        format!("{err:#}").contains("invalid operator id"),
        "{err:#}"
    );
    assert!(!daemon.running.contains_key(&dataflow_id));
}

/// A daemon whose coordinator connection is `coordinator_sender`. The one
/// place these tests call `build_daemon`, so a signature change touches only
/// this.
async fn daemon_reporting_to(
    coordinator_sender: coordinator::CoordinatorSender,
    clock: Arc<HLC>,
) -> Daemon {
    daemon_and_events_rx(coordinator_sender, clock).await.0
}

/// Like [`daemon_reporting_to`], but also returns the receiver half of the
/// daemon's internal event channel (`events_tx`), which `run_inner` drains.
pub(super) async fn daemon_and_events_rx(
    coordinator_sender: coordinator::CoordinatorSender,
    clock: Arc<HLC>,
) -> (Daemon, mpsc::Receiver<Timestamped<Event>>) {
    Daemon::build_daemon(
        None,
        Some(coordinator_sender),
        DaemonId::new(None),
        None,
        clock,
        None,
        BTreeMap::new(),
        LogDestination::Tracing,
        None,
        Vec::new(),
        None,
        Vec::new(),
        ZenohBind::Derived(LOCALHOST),
        false,
        false,
        Default::default(),
    )
    .await
    .expect("daemon should build")
}

/// `handle_node_stop` runs on the daemon's main loop, which is the only
/// reader of `events_tx`. If that channel is full (e.g. chatty nodes filling
/// it with `LogBroadcast` events while the loop was busy), awaiting a send of
/// `NodeStopped` into it would wait forever for a slot only the waiting task
/// can free, hanging the whole daemon.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn node_stop_does_not_block_on_a_full_event_channel() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let (mut daemon, mut events_rx) = daemon_and_events_rx(coordinator_sender, clock.clone()).await;

    let filler = || Timestamped {
        inner: Event::NodeStopped {
            dataflow_id: Uuid::new_v4(),
            node_id: NodeId::from("filler".to_string()),
        },
        timestamp: clock.new_timestamp(),
    };
    let mut queued = 0;
    while daemon.events_tx.try_send(filler()).is_ok() {
        queued += 1;
    }

    let dataflow_id = Uuid::new_v4();
    let node_id = NodeId::from("node".to_string());
    tokio::time::timeout(
        Duration::from_secs(5),
        daemon.handle_node_stop(dataflow_id, &node_id, false, true),
    )
    .await
    .expect("handle_node_stop must not wait for the main loop to drain its own channel")
    .expect("an unknown dataflow is benign");

    // The `NodeStopped` notification is still delivered once the loop drains.
    for _ in 0..queued {
        events_rx.recv().await.expect("filler event");
    }
    let event = tokio::time::timeout(Duration::from_secs(5), events_rx.recv())
        .await
        .expect("NodeStopped must still be delivered")
        .expect("channel open");
    assert!(
        matches!(
            event.inner,
            Event::NodeStopped { dataflow_id: id, node_id: ref n } if id == dataflow_id && *n == node_id
        ),
        "unexpected event: {}",
        event.inner.kind()
    );
}

/// A `dora/logs` subscriber whose channel closed (its node crashed) must keep
/// its subscription: once the restarted node re-subscribes it has to receive
/// log inputs again. The broadcast used to prune the subscriber entry along
/// with the dead channel, and nothing ever re-added it.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn log_subscriber_receives_logs_again_after_restart() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let mut dataflow = test_dataflow();
    let dataflow_id = dataflow.id;
    let monitor = NodeId::from("monitor".to_string());
    dataflow
        .log_subscribers
        .push(crate::running_dataflow::LogSubscriber {
            node_id: monitor.clone(),
            input_id: DataId::from("logs".to_string()),
            filter: dora_message::config::LogSubscriptionFilter {
                min_level: None,
                node_filter: None,
            },
        });
    // The crashed incarnation's listener is gone, but its sender is still
    // registered until the restarted node subscribes again.
    let (dead_tx, dead_rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    drop(dead_rx);
    dataflow.subscribe_channels.insert(monitor.clone(), dead_tx);
    daemon.running.insert(dataflow_id, dataflow);

    let log_message = || dora_message::common::LogMessage {
        build_id: None,
        dataflow_id: Some(dataflow_id),
        node_id: Some(NodeId::from("other".to_string())),
        daemon_id: None,
        level: dora_core::build::LogLevelOrStdout::LogLevel(LogLevel::Info),
        target: None,
        module_path: None,
        file: None,
        line: None,
        message: "hello".into(),
        timestamp: chrono::Utc::now(),
        fields: None,
    };
    daemon
        .handle_dora_event(DoraEvent::LogBroadcast {
            dataflow_id,
            log_message: log_message(),
        })
        .await
        .unwrap();

    // The restarted incarnation re-subscribes.
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    let dataflow = daemon.running.get_mut(&dataflow_id).unwrap();
    Daemon::subscribe(dataflow, monitor.clone(), tx, &clock).await;
    daemon
        .handle_dora_event(DoraEvent::LogBroadcast {
            dataflow_id,
            log_message: log_message(),
        })
        .await
        .unwrap();

    let event = rx.try_recv().map(|event| event.inner);
    assert!(
        matches!(event, Ok(NodeEvent::Input { .. })),
        "restarted log subscriber received {event:?}"
    );
}

/// A `send_stdout_as` output is produced by the daemon, not the node, and
/// must be routed like any node output: to local receivers (refreshing their
/// input deadline) and to consumers on other daemons. The `Logs` handler used
/// to deliver to local receivers only, so a consumer on another machine never
/// received anything.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn stdout_output_reaches_local_and_remote_consumers() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let mut dataflow = test_dataflow();
    let dataflow_id = dataflow.id;
    let producer = NodeId::from("producer".to_string());
    let output_id = OutputId(producer, DataId::from("stdout".to_string()));
    let local = NodeId::from("local".to_string());
    let input = DataId::from("logs".to_string());
    dataflow
        .mappings
        .entry(output_id.clone())
        .or_default()
        .insert((local.clone(), input.clone()));
    dataflow.input_deadlines.insert(
        (local.clone(), input.clone()),
        InputDeadline {
            timeout: Duration::from_secs(60),
            last_received: None,
        },
    );
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    dataflow.subscribe_channels.insert(local.clone(), tx);
    // A consumer of this output runs on another daemon.
    dataflow.open_external_mappings.insert(output_id.clone());
    daemon.running.insert(dataflow_id, dataflow);

    daemon
        .handle_dora_event(DoraEvent::Logs {
            dataflow_id,
            output_id: output_id.clone(),
            message: DataMessage::Vec(AVec::from_slice(128, b"hello")),
            metadata: metadata::Metadata::new(clock.new_timestamp()),
        })
        .await
        .unwrap();

    let event = rx.try_recv().map(|event| event.inner);
    assert!(
        matches!(event, Ok(NodeEvent::Input { ref id, .. }) if *id == input),
        "local consumer received {event:?}"
    );
    let dataflow = &daemon.running[&dataflow_id];
    assert!(
        dataflow.input_deadlines[&(local, input)]
            .last_received
            .is_some(),
        "delivery must refresh the consumer's input deadline"
    );
    assert!(
        dataflow.publishers.contains_key(&output_id),
        "the line must be published for the consumer on the other daemon"
    );
}

/// Stdout/log capture starts when the process spawns, before the ready
/// barrier, so a consumer that is spawned but has not subscribed yet (a slow
/// import) misses lines without anything having gone wrong. Routing captured
/// lines through `send_out` (#3923) must not turn that into the #3201
/// routing-loss path — locally or on the consumer's daemon when the producer
/// runs elsewhere: no warning and no drop, which on a backpressure input
/// would fail `--fail-on-lost-backpressure-messages` (dora-rs/dora#3935).
/// Once the consumer has subscribed, a missing stream is a loss again.
#[test]
fn stdout_line_to_unsubscribed_consumer_is_not_a_lost_message() {
    use dora_message::config::QueuePolicy;
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    let clock = Arc::new(HLC::default());
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = rt.block_on(daemon_reporting_to(coordinator_sender, clock.clone()));
    let mut dataflow = test_dataflow();
    let dataflow_id = dataflow.id;
    let local = OutputId(
        NodeId::from("producer".to_string()),
        DataId::from("stdout".to_string()),
    );
    // Same output name on a producer that runs on another daemon.
    let remote = OutputId(
        NodeId::from("remote".to_string()),
        DataId::from("stdout".to_string()),
    );
    let consumer = NodeId::from("consumer".to_string());
    let mut inputs = BTreeMap::new();
    for (output, input) in [(&local, "logs"), (&remote, "remote_logs")] {
        let input = DataId::from(input.to_string());
        dataflow
            .mappings
            .entry(output.clone())
            .or_default()
            .insert((consumer.clone(), input.clone()));
        inputs.insert(
            input,
            user_input(
                output.0.as_ref(),
                output.1.as_ref(),
                Some(QueuePolicy::Backpressure),
            ),
        );
    }
    // Spawned (in `running_nodes`) but not subscribed yet.
    dataflow
        .running_nodes
        .insert(consumer.clone(), running_node_with(inputs, None));
    dataflow.pending_nodes.insert(consumer);
    daemon.running.insert(dataflow_id, dataflow);

    let logs = |clock: &HLC| DoraEvent::Logs {
        dataflow_id,
        output_id: local.clone(),
        message: DataMessage::Vec(AVec::from_slice(128, b"hello")),
        metadata: metadata::Metadata::new(clock.new_timestamp()),
    };
    // Capture only the delivery, not the daemon's startup.
    let capture = LevelCapture::new();
    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            for _ in 0..2 {
                daemon.handle_dora_event(logs(&clock)).await.unwrap();
            }
            daemon
                .handle_inter_daemon_event(InterDaemonEvent::Output {
                    dataflow_id,
                    node_id: remote.0.clone(),
                    output_id: remote.1.clone(),
                    metadata: metadata::Metadata::new(clock.new_timestamp()),
                    data: Some(AVec::from_slice(128, b"hello")),
                })
                .await
                .unwrap();
        });
    });
    let dropped = |daemon: &Daemon| {
        daemon
            .ft_stats
            .dropped_messages
            .load(atomic::Ordering::Relaxed)
    };
    let lost = |daemon: &Daemon| {
        daemon
            .ft_stats
            .lost_backpressure_messages
            .load(atomic::Ordering::Relaxed)
    };
    assert_eq!(dropped(&daemon), 0);
    assert_eq!(lost(&daemon), 0);
    let levels = capture.levels.lock().unwrap().clone();
    assert!(
        !levels.contains(&tracing::Level::WARN),
        "no warning for a consumer that has not subscribed yet: {levels:?}"
    );

    // Subscribed since (no longer gating the barrier), then lost its stream
    // without re-subscribing: the #3201 mode, which must stay visible.
    daemon.running.get_mut(&dataflow_id).unwrap().pending_nodes = PendingNodes::new(dataflow_id);
    rt.block_on(daemon.handle_dora_event(logs(&clock))).unwrap();
    assert_eq!(dropped(&daemon), 1);
    assert_eq!(lost(&daemon), 1);
}

/// `AddNode` re-registers a node's `dora/logs` inputs. An entry left by an
/// earlier incarnation (kept across a crash, see the test above) must be
/// replaced, not duplicated, or every log line reaches the node twice.
#[test]
fn unsubscribe_node_from_logs_drops_only_that_nodes_entries() {
    let subscriber = |node: &str, input: &str| crate::running_dataflow::LogSubscriber {
        node_id: NodeId::from(node.to_string()),
        input_id: DataId::from(input.to_string()),
        filter: dora_message::config::LogSubscriptionFilter {
            min_level: None,
            node_filter: None,
        },
    };
    let mut dataflow = test_dataflow();
    dataflow.log_subscribers = vec![
        subscriber("monitor", "logs"),
        subscriber("monitor", "old_logs"),
        subscriber("other", "logs"),
    ];

    dataflow.unsubscribe_node_from_logs(&NodeId::from("monitor".to_string()));

    let remaining: Vec<_> = dataflow
        .log_subscribers
        .iter()
        .map(|sub| (sub.node_id.to_string(), sub.input_id.to_string()))
        .collect();
    assert_eq!(remaining, [("other".to_string(), "logs".to_string())]);
}

/// The coordinator sends `Logs` with `send_and_receive`, and the WS layer
/// drops a `None` reply, so a `Logs` request for a dataflow this daemon does
/// not know must still get an explicit error reply instead of leaving the
/// coordinator to hit its 30s reply timeout.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn logs_for_unknown_dataflow_replies_with_an_error() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let dataflow_id = Uuid::new_v4();
    let (reply_tx, reply_rx) = oneshot::channel();
    let _status = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::Logs {
                dataflow_id,
                node_id: NodeId::from("node".to_string()),
                tail: None,
            },
            reply_tx,
        )
        .await
        .expect("Logs must not fail the daemon loop");

    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::Logs(Err(err))) => {
            assert!(err.contains(&dataflow_id.to_string()), "{err}");
        }
        other => panic!("expected a Logs error reply, got {other:?}"),
    }
}

/// A node with its own working directory (`deploy.working_dir`, or a git/hub
/// clone dir) writes its log there, so `Logs` must read it from there and
/// not from the dataflow's base working directory.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn logs_are_read_from_the_nodes_own_working_dir() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let base = tempfile::tempdir().unwrap();
    let node_dir = base.path().join("sub");
    let dataflow_id = Uuid::new_v4();
    let node_id = NodeId::from("node".to_string());
    let log_file = log::log_path(&node_dir, &dataflow_id, &node_id);
    std::fs::create_dir_all(log_file.parent().unwrap()).unwrap();
    std::fs::write(&log_file, b"from the node dir\n").unwrap();

    daemon
        .working_dir
        .insert(dataflow_id, base.path().to_path_buf());
    daemon
        .node_log_dirs
        .entry(dataflow_id)
        .or_default()
        .insert(node_id.clone(), node_dir);

    let (reply_tx, reply_rx) = oneshot::channel();
    let _status = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::Logs {
                dataflow_id,
                node_id,
                tail: None,
            },
            reply_tx,
        )
        .await
        .expect("Logs must not fail the daemon loop");

    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::Logs(Ok(contents))) => {
            assert_eq!(contents, b"from the node dir\n");
        }
        other => panic!("expected the node's log, got {other:?}"),
    }
}

/// The spawn path is what records a node's own working dir for `Logs`
/// above: a `deploy.working_dir` node must end up with its directory
/// registered, a node without one must not.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn spawn_records_the_log_dir_of_a_node_with_its_own_working_dir() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let base = tempfile::tempdir().unwrap();
    let descriptor: Descriptor = serde_json::from_value(serde_json::json!({
        "nodes": [
            { "id": "in-sub", "path": "/nonexistent/node", "deploy": { "working_dir": "sub" } },
            { "id": "in-base", "path": "/nonexistent/node" },
        ]
    }))
    .unwrap();
    let nodes = descriptor.resolve_aliases_and_set_defaults().unwrap();
    let spawn_nodes = nodes.keys().cloned().collect();
    let dataflow_id = Uuid::new_v4();
    // The node binaries do not exist, so the spawn itself may fail; the
    // directories are recorded before that.
    let _ = daemon
        .spawn_dataflow(
            None,
            dataflow_id,
            base.path().to_path_buf(),
            nodes,
            descriptor,
            spawn_nodes,
            false,
            None,
        )
        .await;

    let dirs = daemon
        .node_log_dirs
        .get(&dataflow_id)
        .expect("the `deploy.working_dir` node must be recorded");
    assert_eq!(
        dirs.get(&NodeId::from("in-sub".to_string())),
        Some(&base.path().join("sub"))
    );
    assert!(!dirs.contains_key(&NodeId::from("in-base".to_string())));
}

/// The coordinator stops a dataflow's daemons one after another, so the
/// dataflow can finish on a later daemon before that daemon's stop arrives.
/// The stop must then succeed rather than fail `dora stop` / `dora cluster
/// restart` with "no running dataflow" (dora-rs/dora#3888), while a stop for
/// a dataflow the daemon never ran still fails.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn stop_of_a_just_finished_dataflow_succeeds() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let finished = Uuid::new_v4();
    daemon.running.insert(finished, test_dataflow());
    daemon
        .finish_dataflow(finished)
        .await
        .expect("the report is queued for the writer");

    for (dataflow_id, expect_ok) in [(finished, true), (Uuid::new_v4(), false)] {
        let (reply_tx, reply_rx) = oneshot::channel();
        let _status = daemon
            .handle_coordinator_event(
                DaemonCoordinatorEvent::StopDataflow {
                    dataflow_id,
                    grace_duration: None,
                    force: false,
                },
                reply_tx,
            )
            .await
            .expect("StopDataflow must not fail the daemon loop");
        match reply_rx.await.expect("a reply must be sent") {
            Some(DaemonCoordinatorReply::StopResult(result)) => {
                assert_eq!(result.is_ok(), expect_ok, "{dataflow_id}: {result:?}");
            }
            other => panic!("expected a StopResult reply, got {other:?}"),
        }
    }
}

/// A finish report the WS writer accepted can still be lost with the
/// connection — a failing socket write drops it, a half-open link swallows
/// it. It is resent on the next connection, ahead of the `StatusReport`, so
/// the coordinator never reads the dataflow's absence as a crash and
/// re-spawns a dataflow that finished normally (dora-rs/dora#3602).
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn finish_report_queued_on_a_lost_connection_is_resent_before_the_status_report() {
    let (coordinator_sender, lost_link) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;

    let dataflow_id = Uuid::new_v4();
    daemon.running.insert(dataflow_id, test_dataflow());
    daemon
        .finish_dataflow(dataflow_id)
        .await
        .expect("the report is queued for the writer");
    // The writer dies with the frame still queued.
    drop(lost_link);
    assert!(
        daemon.pending_finished_dataflows.is_empty(),
        "a queued report is not a failed one"
    );
    assert!(
        daemon
            .unconfirmed_finished_dataflows
            .contains_key(&dataflow_id),
        "but it is not known to be delivered either"
    );

    // Reconnect.
    let (coordinator_sender, mut coordinator_rx) = coordinator::CoordinatorSender::for_test();
    daemon.coordinator_sender = Some(coordinator_sender);
    let clock = daemon.clock.clone();
    let external_events = futures::stream::iter([Timestamped {
        inner: Event::CtrlC,
        timestamp: clock.new_timestamp(),
    }]);
    let (_dora_events_tx, mut dora_events_rx) = mpsc::channel(1);
    daemon
        .run_inner(external_events, &mut dora_events_rx, None)
        .await
        .expect("run the new connection");

    let mut sent = Vec::new();
    while let Ok(message) = coordinator_rx.try_recv() {
        sent.push(message);
    }
    let finished = sent
        .iter()
        .position(|m| m.contains("AllNodesFinished") && m.contains(&dataflow_id.to_string()))
        .unwrap_or_else(|| panic!("the finish report must be resent: {sent:#?}"));
    let status = sent
        .iter()
        .position(|m| m.contains("StatusReport"))
        .unwrap_or_else(|| panic!("the connection starts with a status report: {sent:#?}"));
    assert!(
        finished < status,
        "the resent finish report must precede the status report: {sent:#?}"
    );
    assert!(
        daemon
            .unconfirmed_finished_dataflows
            .contains_key(&dataflow_id),
        "resent on a fresh connection, it is unconfirmed again"
    );
}

/// A finish report whose connection stayed up well past the heartbeat
/// timeout reached the coordinator, and is not resent on a later reconnect.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn finish_report_is_confirmed_once_its_connection_outlives_the_heartbeat_timeout() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;
    let clock = daemon.clock.clone();
    let result = || DataflowDaemonResult {
        timestamp: clock.new_timestamp(),
        node_results: BTreeMap::new(),
    };
    let (old, recent) = (Uuid::new_v4(), Uuid::new_v4());
    let Some(long_ago) = Instant::now().checked_sub(FINISH_REPORT_CONFIRM_AFTER) else {
        return; // Monotonic clock too close to its origin to go back that far.
    };
    daemon
        .unconfirmed_finished_dataflows
        .insert(old, (result(), long_ago));
    daemon
        .unconfirmed_finished_dataflows
        .insert(recent, (result(), Instant::now()));

    daemon.confirm_finished_dataflow_reports();
    assert!(!daemon.unconfirmed_finished_dataflows.contains_key(&old));
    assert!(daemon.unconfirmed_finished_dataflows.contains_key(&recent));

    let (coordinator_sender, mut coordinator_rx) = coordinator::CoordinatorSender::for_test();
    daemon.coordinator_sender = Some(coordinator_sender);
    daemon
        .report_pending_finished_dataflows()
        .await
        .expect("resend");
    let resent = coordinator_rx
        .try_recv()
        .expect("the recent report is resent");
    assert!(resent.contains(&recent.to_string()), "{resent}");
    assert!(
        coordinator_rx.try_recv().is_err(),
        "the confirmed report is not resent"
    );
}

fn test_running_node() -> RunningNode {
    RunningNode {
        process: None,
        restart_loop_start: None,
        _listener_shutdown: None,
        generation: 7,
        generation_counter: Arc::new(AtomicU64::new(7)),
        node_config: NodeConfig::new(
            Uuid::nil(),
            NodeId::from("test".to_string()),
            NodeRunConfig::default(),
            None,
            serde_yaml::Value::Null,
            false,
        ),
        pid: None,
        restart_count: Arc::new(AtomicU32::new(0)),
        restart_policy: RestartPolicy::Never,
        disable_restart: Arc::new(AtomicBool::new(false)),
        force_restart_next: Arc::new(AtomicBool::new(false)),
        last_activity: Arc::new(AtomicU64::new(0)),
        spawned_at: Arc::new(AtomicU64::new(0)),
        startup_kill_sent: Arc::new(AtomicBool::new(false)),
        health_check_timeout: None,
        startup_timeout: None,
        finish_grace_secs: None,
    }
}

fn add_input(df: &mut RunningDataflow, consumer: &str, input: &str, source: &str) {
    df.running_nodes
        .get_mut(&NodeId::from(consumer.to_owned()))
        .unwrap()
        .node_config
        .run_config
        .inputs
        .insert(input.to_owned().into(), user_input(source, "out", None));
}

#[test]
fn dynamic_join_dials_both_local_producers_and_consumers() {
    let mut df = test_dataflow();
    for name in ["producer", "joining", "consumer", "unrelated"] {
        let id = NodeId::from(name.to_owned());
        let mut node = test_running_node();
        node.node_config.node_id = id.clone();
        node.node_config.dynamic = name == "joining";
        df.running_nodes.insert(id, node);
    }
    let joining = NodeId::from("joining".to_owned());
    add_input(&mut df, "joining", "in", "producer");
    add_input(&mut df, "consumer", "in", "joining");
    // A remote producer is deliberately absent from the local running set.
    add_input(&mut df, "joining", "remote", "remote");
    for (name, port) in [
        ("producer", 12001),
        ("consumer", 12002),
        ("unrelated", 12003),
        ("remote", 12004),
    ] {
        Arc::make_mut(&mut df.zenoh_peering).insert(
            name.to_owned().into(),
            crate::spawn::NodeZenohPeering {
                listen: vec![format!("tcp/127.0.0.1:{port}")],
                connect: vec![],
                routable: false,
            },
        );
    }
    let (_, plan) = df
        .dynamic_node_config(&joining, Some("tcp/127.0.0.1:12000"), &BTreeSet::new())
        .unwrap();
    assert_eq!(
        plan.connect,
        [
            "tcp/127.0.0.1:12000",
            "tcp/127.0.0.1:12001",
            "tcp/127.0.0.1:12002"
        ]
    );
    assert!(plan.listen.starts_with("tcp/127.0.0.1:"));
    let again = df
        .dynamic_node_config(&joining, None, &BTreeSet::new())
        .unwrap()
        .1;
    assert_ne!(
        again.listen, plan.listen,
        "a restarted node must not inherit a port nothing held while it was down"
    );
    assert_eq!(df.zenoh_peering[&joining].listen, [again.listen]);
}

/// A planned Zenoh port is free until its node binds it, so the endpoints
/// a node IPC listener must avoid come from every running dataflow, not just
/// the one being spawned (#4242).
#[test]
fn planned_zenoh_endpoints_cover_every_running_dataflow() {
    let plan = |port: u16| crate::spawn::NodeZenohPeering {
        listen: vec![format!("tcp/127.0.0.1:{port}")],
        connect: vec![],
        routable: false,
    };
    let mut a = test_dataflow();
    Arc::make_mut(&mut a.zenoh_peering).insert("a1".to_owned().into(), plan(13001));
    let mut b = test_dataflow();
    Arc::make_mut(&mut b.zenoh_peering).insert("b1".to_owned().into(), plan(13002));
    Arc::make_mut(&mut b.zenoh_peering).insert("b2".to_owned().into(), plan(13003));

    assert_eq!(
        crate::running_dataflow::planned_zenoh_endpoints([&a, &b]),
        BTreeSet::from([
            "tcp/127.0.0.1:13001".to_owned(),
            "tcp/127.0.0.1:13002".to_owned(),
            "tcp/127.0.0.1:13003".to_owned(),
        ])
    );
}

#[test]
fn dynamic_join_publishes_listener_before_next_configuration_request() {
    let mut df = test_dataflow();
    let a = NodeId::from("a".to_owned());
    let b = NodeId::from("b".to_owned());
    for id in [&a, &b] {
        let mut node = test_running_node();
        node.node_config.node_id = id.clone();
        node.node_config.dynamic = true;
        df.running_nodes.insert(id.clone(), node);
    }
    add_input(&mut df, "b", "in", "a");
    let first = df
        .dynamic_node_config(&a, None, &BTreeSet::new())
        .unwrap()
        .1;
    let second = df
        .dynamic_node_config(&b, None, &BTreeSet::new())
        .unwrap()
        .1;
    assert_eq!(
        second.connect.as_slice(),
        std::slice::from_ref(&first.listen)
    );
    assert_ne!(first.listen, second.listen);
    // Once both have asked, either order of reconnect has explicit endpoints.
    assert_eq!(
        df.dynamic_node_config(&a, None, &BTreeSet::new())
            .unwrap()
            .1
            .connect,
        [second.listen]
    );
}

#[test]
fn dynamic_join_rejects_static_nodes_and_stopping_dataflows() {
    let mut df = test_dataflow();
    let id = NodeId::from("test".to_owned());
    df.running_nodes.insert(id.clone(), test_running_node());
    assert!(
        df.dynamic_node_config(&id, None, &BTreeSet::new())
            .unwrap_err()
            .to_string()
            .contains("not dynamic")
    );
    assert!(df.zenoh_peering.is_empty());
    df.running_nodes.get_mut(&id).unwrap().node_config.dynamic = true;
    df.stop_sent = true;
    assert!(
        df.dynamic_node_config(&id, None, &BTreeSet::new())
            .unwrap_err()
            .to_string()
            .contains("stopping")
    );
    assert!(df.zenoh_peering.is_empty());
}

fn dataflow_with_node(id: Uuid, node: &NodeId, dynamic: bool) -> RunningDataflow {
    let mut df = RunningDataflow::new(id, Descriptor::new(vec![]));
    let mut running = test_running_node();
    running.node_config.node_id = node.clone();
    running.node_config.dynamic = dynamic;
    df.running_nodes.insert(node.clone(), running);
    df
}

#[test]
fn dynamic_join_ignores_a_static_node_with_the_same_id_elsewhere() {
    use crate::node_events::dataflow_for_dynamic_node;
    let camera = NodeId::from("camera".to_owned());
    let (static_id, dynamic_id) = (Uuid::new_v4(), Uuid::new_v4());
    let mut running = HashMap::new();
    running.insert(static_id, dataflow_with_node(static_id, &camera, false));
    running.insert(dynamic_id, dataflow_with_node(dynamic_id, &camera, true));
    // Whatever the map's iteration order, the dynamic declaration wins.
    let picked = dataflow_for_dynamic_node(&mut running, &camera).unwrap();
    assert_eq!(picked.id, dynamic_id);

    // Two dynamic declarations are still ambiguous.
    let other = Uuid::new_v4();
    running.insert(other, dataflow_with_node(other, &camera, true));
    let err = dataflow_for_dynamic_node(&mut running, &camera)
        .err()
        .unwrap();
    assert!(err.contains("multiple dataflows"), "{err}");

    // ... unless one of them is already stopping.
    running.get_mut(&other).unwrap().stop_sent = true;
    let picked = dataflow_for_dynamic_node(&mut running, &camera).unwrap();
    assert_eq!(picked.id, dynamic_id);
    running.remove(&other);

    // Only static declarations: hand one back so the caller reports it is
    // not dynamic, rather than calling it ambiguous.
    running.retain(|id, _| *id == static_id);
    running.insert(other, dataflow_with_node(other, &camera, false));
    let picked = dataflow_for_dynamic_node(&mut running, &camera).unwrap();
    assert!(
        picked
            .dynamic_node_config(&camera, None, &BTreeSet::new())
            .unwrap_err()
            .to_string()
            .contains("not dynamic")
    );

    let err = dataflow_for_dynamic_node(&mut running, &NodeId::from("lidar".to_owned()))
        .err()
        .unwrap();
    assert!(err.contains("no node with ID"), "{err}");
}

fn user_input(
    source: &str,
    output: &str,
    policy: Option<dora_message::config::QueuePolicy>,
) -> Input {
    Input {
        mapping: InputMapping::User(dora_message::config::UserInputMapping {
            source: NodeId::from(source.to_string()),
            output: DataId::from(output.to_string()),
        }),
        queue_size: None,
        input_timeout: None,
        queue_policy: policy,
    }
}

fn running_node_with(
    inputs: BTreeMap<DataId, Input>,
    output_routing: Option<BTreeMap<DataId, dora_message::daemon_to_node::OutputRouting>>,
) -> RunningNode {
    let mut node = test_running_node();
    node.node_config.run_config.inputs = inputs;
    node.node_config.output_routing = output_routing;
    node
}

/// The live predicate behind `added_node_output_routing`'s
/// `requires_backpressure` argument (dora-rs/dora#3428): it reads the
/// receiver's registered config, and a receiver with no entry counts as
/// not requiring anything.
#[test]
fn input_requires_backpressure_reads_the_live_node_config() {
    use dora_message::config::QueuePolicy;
    let mut df = test_dataflow();
    let sink = NodeId::from("sink".to_string());
    let camera = DataId::from("camera".to_string());
    assert!(
        !df.input_requires_backpressure(&sink, &camera),
        "no entry (exited or never here)"
    );
    for (policy, expected) in [
        (None, false),
        (Some(QueuePolicy::DropOldest), false),
        (Some(QueuePolicy::Backpressure), true),
    ] {
        let inputs = BTreeMap::from([(camera.clone(), user_input("src", "image", policy))]);
        df.running_nodes
            .insert(sink.clone(), running_node_with(inputs, None));
        assert_eq!(df.input_requires_backpressure(&sink, &camera), expected);
    }
    assert!(!df.input_requires_backpressure(&sink, &DataId::from("other".to_string())));
}

/// `dora node add`/`replace` refuse a backpressure input only when its
/// producer runs here with the output already on the direct path — the
/// one case nothing can re-pin (dora-rs/dora#3428 review).
#[test]
fn backpressure_consumer_is_refused_only_for_an_unpinned_running_producer() {
    use dora_message::{config::QueuePolicy, daemon_to_node::OutputRouting};
    let mut df = test_dataflow();
    let sink = NodeId::from("sink".to_string());
    let src = NodeId::from("src".to_string());
    let image = DataId::from("image".to_string());
    let camera = DataId::from("camera".to_string());
    let wants = BTreeMap::from([(
        camera.clone(),
        user_input("src", "image", Some(QueuePolicy::Backpressure)),
    )]);

    assert_eq!(
        df.unpinnable_backpressure_input(&sink, &wants),
        None,
        "producer not on this daemon: its own daemon decides"
    );

    let pinned = BTreeMap::from([(
        image.clone(),
        OutputRouting {
            daemon_only: true,
            ..Default::default()
        },
    )]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(pinned)),
    );
    assert_eq!(df.unpinnable_backpressure_input(&sink, &wants), None);

    df.running_nodes
        .insert(src.clone(), running_node_with(BTreeMap::new(), None));
    assert_eq!(
        df.unpinnable_backpressure_input(&sink, &wants),
        None,
        "no routing at all keeps every output on the daemon path"
    );

    let direct = BTreeMap::from([(image.clone(), OutputRouting::default())]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(direct)),
    );
    assert_eq!(
        df.unpinnable_backpressure_input(&sink, &wants),
        Some((camera.clone(), OutputId(src.clone(), image.clone())))
    );

    let lossy = BTreeMap::from([(
        camera.clone(),
        user_input("src", "image", Some(QueuePolicy::DropOldest)),
    )]);
    assert_eq!(df.unpinnable_backpressure_input(&sink, &lossy), None);

    let self_loop = BTreeMap::from([(
        DataId::from("again".to_string()),
        user_input("sink", "out", Some(QueuePolicy::Backpressure)),
    )]);
    let own_direct = BTreeMap::from([(DataId::from("out".to_string()), OutputRouting::default())]);
    df.running_nodes.insert(
        sink.clone(),
        running_node_with(BTreeMap::new(), Some(own_direct)),
    );
    assert_eq!(
        df.unpinnable_backpressure_input(&sink, &self_loop),
        None,
        "a self-loop is the entering node's own routing"
    );
}

/// Runtime edge wiring (`dora node connect`) refuses edges whose producer
/// can publish directly over Zenoh because dynamically added consumers
/// do not have corresponding Zenoh subscriptions established (issue #4063).
#[test]
fn check_add_mapping_refuses_direct_zenoh_and_non_running_sources() {
    use dora_message::daemon_to_node::OutputRouting;
    let mut df = test_dataflow();
    let src = NodeId::from("src".to_string());
    let sink = NodeId::from("sink".to_string());
    let val = DataId::from("val".to_string());
    let inp = DataId::from("inp".to_string());

    // 1. Source not running on this daemon (pending/exited/cross-daemon) -> Err
    let err = df.check_add_mapping(&src, &val, &sink, &inp).unwrap_err();
    assert!(err.contains("is not running on this daemon"), "{err}");

    // 2. Source running but output does not exist on producer -> Err
    let missing_out = DataId::from("missing".to_string());
    let direct = BTreeMap::from([(val.clone(), OutputRouting::default())]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(direct)),
    );
    let err = df
        .check_add_mapping(&src, &missing_out, &sink, &inp)
        .unwrap_err();
    assert!(err.contains("node `src` has no output `missing`"), "{err}");

    // 3. Source running with unpinned output (may publish directly over Zenoh) -> Err
    let err = df.check_add_mapping(&src, &val, &sink, &inp).unwrap_err();
    assert!(err.contains("may publish directly over Zenoh"), "{err}");

    // 4. Source running with pinned daemon_only output -> Ok
    let pinned = BTreeMap::from([(
        val.clone(),
        OutputRouting {
            daemon_only: true,
            ..Default::default()
        },
    )]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(pinned)),
    );
    assert!(df.check_add_mapping(&src, &val, &sink, &inp).is_ok());

    // 5. Source running with no routing table (legacy unconfigured) -> Ok
    df.running_nodes
        .insert(src.clone(), running_node_with(BTreeMap::new(), None));
    assert!(df.check_add_mapping(&src, &val, &sink, &inp).is_ok());

    // 6. Edge already in mappings (idempotent retry) -> Ok even if unpinned
    let direct = BTreeMap::from([(val.clone(), OutputRouting::default())]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(direct)),
    );
    df.mappings
        .entry(OutputId(src.clone(), val.clone()))
        .or_default()
        .insert((sink.clone(), inp.clone()));
    assert!(df.check_add_mapping(&src, &val, &sink, &inp).is_ok());
}

/// Covers the `DaemonCoordinatorEvent::AddMapping` handler wiring on the daemon event loop.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn add_mapping_coordinator_event_wiring() {
    use dora_message::{
        coordinator_to_daemon::DaemonCoordinatorEvent,
        daemon_to_coordinator::DaemonCoordinatorReply, daemon_to_node::OutputRouting,
    };
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(coordinator_sender, Arc::new(HLC::default())).await;
    let dataflow_id = Uuid::new_v4();
    let mut df = test_dataflow();

    let src = NodeId::from("src".to_string());
    let sink = NodeId::from("sink".to_string());
    let val = DataId::from("val".to_string());
    let inp = DataId::from("inp".to_string());

    // Producer with unpinned direct-capable output
    let direct = BTreeMap::from([(val.clone(), OutputRouting::default())]);
    df.running_nodes.insert(
        src.clone(),
        running_node_with(BTreeMap::new(), Some(direct)),
    );
    daemon.running.insert(dataflow_id, df);

    // 1. Should reject unpinned output via AddMappingResult(Err(...))
    let (reply_tx, reply_rx) = oneshot::channel();
    let _ = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::AddMapping {
                dataflow_id,
                source_node: src.clone(),
                source_output: val.clone(),
                target_node: sink.clone(),
                target_input: inp.clone(),
            },
            reply_tx,
        )
        .await
        .expect("AddMapping must not fail the daemon loop");
    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::AddMappingResult(Err(err))) => {
            assert!(err.contains("may publish directly over Zenoh"), "{err}");
        }
        other => panic!("expected AddMapping error for direct output, got {other:?}"),
    }

    // 2. Repin output to daemon_only -> Should succeed with AddMappingResult(Ok(()))
    let pinned = BTreeMap::from([(
        val.clone(),
        OutputRouting {
            daemon_only: true,
            ..Default::default()
        },
    )]);
    daemon
        .running
        .get_mut(&dataflow_id)
        .unwrap()
        .running_nodes
        .insert(
            src.clone(),
            running_node_with(BTreeMap::new(), Some(pinned)),
        );

    let (reply_tx, reply_rx) = oneshot::channel();
    let _ = daemon
        .handle_coordinator_event(
            DaemonCoordinatorEvent::AddMapping {
                dataflow_id,
                source_node: src.clone(),
                source_output: val.clone(),
                target_node: sink.clone(),
                target_input: inp.clone(),
            },
            reply_tx,
        )
        .await
        .expect("AddMapping must not fail the daemon loop");
    match reply_rx.await.expect("a reply must be sent") {
        Some(DaemonCoordinatorReply::AddMappingResult(Ok(()))) => {}
        other => panic!("expected AddMapping success for pinned output, got {other:?}"),
    }
}

/// dora-rs/dora#2988 review, finding 1 (still upheld) and dora-rs/dora#2997:
/// the Event::Node gate accepts only the entry's own lineage — its current
/// generation or the successor its own restart loop announced into
/// `generation_counter`. It must let a fast successor's early events through
/// (or the incarnation stays disconnected forever) yet reject a stranger's
/// higher generation (or a replace-vs-restart zombie corrupts the
/// replacement).
#[test]
fn node_event_gate_accepts_only_own_lineage() {
    // No pending successor announced: counter == entry generation.
    // Predecessor's connection after a swap advanced the entry: stale.
    assert!(event_generation_is_stale(8, 8, 7));
    // The entry's current incarnation: fresh.
    assert!(!event_generation_is_stale(8, 8, 8));
    // A higher generation with no announced successor is a stranger: stale.
    assert!(
        event_generation_is_stale(8, 8, 9),
        "a newer generation the entry never announced must be dropped"
    );

    // The entry's own restart loop announced successor generation 9 (into
    // `generation_counter`) before spawning it. Its early Subscribe races
    // ahead of `ProcessHandleReplaced`, so the entry still reads generation
    // 8; that successor's events must pass.
    assert!(
        !event_generation_is_stale(8, 9, 9),
        "a successor's early events must not be dropped while the \
             entry still holds the predecessor's generation"
    );

    // #2997: `dora node replace` minted the replacement at generation 10
    // (its counter is 10, no successor announced), while a concurrent
    // restart of the outgoing node minted a zombie at generation 11 in a
    // DIFFERENT lineage's counter. The zombie's events (gen 11) must not be
    // applied to the replacement, even though 11 > 10.
    assert!(
        event_generation_is_stale(10, 10, 11),
        "a stranger incarnation's higher generation must be rejected, \
             not misattributed to the replacement"
    );
}

// The old `patch_descriptor_entry` unit test was removed together with the
// function: `ReplaceNode` now assigns the descriptor entry wholesale from
// the original YAML-shape `Node` the coordinator ships, so there is no
// per-field enumeration left to unit-test — the type-level identity of the
// assignment IS the correctness guarantee.

#[test]
fn running_node_rejects_stale_generation() {
    let mut node = test_running_node();
    let reused_pid = Arc::new(AtomicU32::new(42));
    node.pid = Some(reused_pid);

    assert!(node.matches_generation(7));
    assert!(
        !node.matches_generation(6),
        "a reused PID must not make an older generation current"
    );
}

// The registration gate itself is tested through `restart_loop` in
// `spawn::prepared::tests` (`restart_loop_aborts_when_registration_never_happens`
// and `cancelled_restart_settles_terminal_exit`), which drive the real
// loop rather than restating oneshot-channel semantics here.

#[test]
fn planned_stop_markers_are_scoped_to_generation() {
    let dataflow = test_dataflow();
    let node_id: NodeId = "readded".to_string().into();

    dataflow.grace_duration_kills.insert((node_id.clone(), 7));

    assert!(
        dataflow
            .grace_duration_kills
            .contains(&(node_id.clone(), 7))
    );
    assert!(
        !dataflow
            .grace_duration_kills
            .contains(&(node_id.clone(), 8)),
        "a successor must not inherit its predecessor's planned-stop marker"
    );
    dataflow.grace_duration_kills.remove(&(node_id.clone(), 6));
    assert!(
        dataflow
            .grace_duration_kills
            .contains(&(node_id.clone(), 7)),
        "cleaning a stale event must not clear another generation's marker"
    );
}

#[test]
fn successful_readd_clears_only_the_previous_node_result() {
    let dataflow_id = Uuid::new_v4();
    let other_dataflow_id = Uuid::new_v4();
    let single_result_dataflow_id = Uuid::new_v4();
    let node_id: NodeId = "readded".to_string().into();
    let other_node_id: NodeId = "other".to_string().into();
    let mut results = BTreeMap::from([
        (
            dataflow_id,
            BTreeMap::from([(node_id.clone(), Ok(())), (other_node_id.clone(), Ok(()))]),
        ),
        (
            other_dataflow_id,
            BTreeMap::from([(node_id.clone(), Ok(()))]),
        ),
        (
            single_result_dataflow_id,
            BTreeMap::from([(node_id.clone(), Ok(()))]),
        ),
    ]);

    clear_node_result(&mut results, dataflow_id, &node_id);

    assert!(!results[&dataflow_id].contains_key(&node_id));
    assert!(results[&dataflow_id].contains_key(&other_node_id));
    assert!(results[&other_dataflow_id].contains_key(&node_id));

    clear_node_result(&mut results, single_result_dataflow_id, &node_id);
    assert!(!results.contains_key(&single_result_dataflow_id));
}

#[test]
fn stale_handle_replacement_preserves_live_process() {
    let mut node = test_running_node();
    let (live_tx, live_rx) = flume::bounded(2);
    node.process = Some(ProcessHandle::new(live_tx));

    let (stale_tx, stale_rx) = flume::bounded(2);
    let outcome = node.replace_process_handle(6, 8, ProcessHandle::new(stale_tx));

    assert!(
        matches!(outcome, HandleReplacement::RejectedStale),
        "a dead incarnation must not replace a live handle"
    );
    assert!(
        node.matches_generation(7),
        "a stale rejection must leave the live generation untouched"
    );
    assert!(
        live_rx.try_recv().is_err(),
        "rejecting a stale replacement must not kill the live successor"
    );
    assert!(
        matches!(stale_rx.try_recv(), Ok(ProcessOperation::Kill)),
        "the orphan process owned by the stale event should be killed"
    );

    // Avoid sending a drop-time Kill into `live_rx` after the assertions.
    let _ = node.process.take();
}

#[test]
fn teardown_rejects_matching_handle_replacement() {
    let mut node = test_running_node();
    let (live_tx, live_rx) = flume::bounded(2);
    node.process = Some(ProcessHandle::new(live_tx));
    node.disable_restart();

    let (replacement_tx, replacement_rx) = flume::bounded(2);
    let outcome = node.replace_process_handle(7, 8, ProcessHandle::new(replacement_tx));

    let HandleReplacement::RejectedTeardown(replacement) = outcome else {
        panic!("teardown must win a race with process replacement");
    };
    assert!(
        replacement_rx.try_recv().is_err(),
        "the caller must retain the replacement for planned-stop routing"
    );
    drop(replacement);
    assert!(
        matches!(replacement_rx.try_recv(), Ok(ProcessOperation::Kill)),
        "teardown must win a race with process replacement"
    );
    // The generation must still advance: the restart loop now speaks
    // generation 8, and its terminal SpawnedNodeResult has to match this
    // entry or the node would stay registered forever and the dataflow
    // could never finish.
    assert!(node.matches_generation(8));
    assert!(!node.matches_generation(7));
    assert!(
        node.process.is_some(),
        "teardown rejection must not install the replacement handle"
    );
    assert!(live_rx.try_recv().is_err());
    let _ = node.process.take();
}

/// A force stop after a graceful one must kill the nodes now, even though the
/// graceful stop already moved their process handles into its grace timers
/// (dora-rs/dora#3969).
#[tokio::test(start_paused = true)]
async fn force_stop_after_graceful_stop_kills_immediately() {
    let clock = Arc::new(HLC::default());
    let mut daemon_logger = test_logger(clock.clone());
    let mut logger = daemon_logger.for_dataflow(Uuid::nil());
    let mut df = test_dataflow();
    let node_id: NodeId = "test".to_string().into();
    let (op_tx, op_rx) = flume::bounded(4);
    let mut node = test_running_node();
    node.process = Some(ProcessHandle::new(op_tx));
    df.running_nodes.insert(node_id.clone(), node);

    let _ = df
        .stop_all(&mut None, &clock, None, false, &mut logger)
        .await
        .unwrap();
    tokio::task::yield_now().await;
    assert!(
        op_rx.try_recv().is_err(),
        "a graceful stop waits out the grace"
    );

    let _ = df
        .stop_all(&mut None, &clock, None, true, &mut logger)
        .await
        .unwrap();
    assert!(matches!(op_rx.try_recv(), Ok(ProcessOperation::Kill)));
    assert!(
        df.grace_duration_kills.contains(&(node_id, 7)),
        "the kill must be classified as daemon-initiated"
    );
}

/// A restart replacement that lost the race against a graceful stop is in a
/// grace timer too, so a later force stop must reach it as well.
#[tokio::test(start_paused = true)]
async fn force_stop_kills_a_replacement_stopped_gracefully() {
    let clock = Arc::new(HLC::default());
    let mut daemon_logger = test_logger(clock.clone());
    let mut logger = daemon_logger.for_dataflow(Uuid::nil());
    let mut df = test_dataflow();
    df.stop_process_policy = Some(StopProcessPolicy::Graceful(Duration::from_secs(4)));
    let node_id: NodeId = "test".to_string().into();
    let (op_tx, op_rx) = flume::bounded(4);
    df.stop_rejected_replacement(&node_id, 8, ProcessHandle::new(op_tx));
    tokio::task::yield_now().await;
    assert!(
        op_rx.try_recv().is_err(),
        "a graceful stop waits out the grace"
    );

    let _ = df
        .stop_all(&mut None, &clock, None, true, &mut logger)
        .await
        .unwrap();
    assert!(matches!(op_rx.try_recv(), Ok(ProcessOperation::Kill)));
    assert!(df.grace_duration_kills.contains(&(node_id, 8)));
}

/// The force-stop kill must not block when the op channel is full: the
/// process task leaves it unread while its log forwarding drains.
#[tokio::test(start_paused = true)]
async fn force_stop_does_not_block_on_a_full_op_channel() {
    let clock = Arc::new(HLC::default());
    let mut daemon_logger = test_logger(clock.clone());
    let mut logger = daemon_logger.for_dataflow(Uuid::nil());
    let mut df = test_dataflow();
    let node_id: NodeId = "test".to_string().into();
    let (op_tx, _op_rx) = flume::bounded(1);
    op_tx.send(ProcessOperation::SoftKill).unwrap();
    df.graceful_stops.push((node_id.clone(), 7, op_tx));

    let _ = df
        .stop_all(&mut None, &clock, None, true, &mut logger)
        .await
        .unwrap();
    assert!(df.grace_duration_kills.contains(&(node_id, 7)));
}

#[tokio::test(start_paused = true)]
async fn teardown_replacement_uses_configured_grace_period() {
    let mut dataflow = test_dataflow();
    dataflow.stop_process_policy = Some(StopProcessPolicy::Graceful(Duration::from_secs(4)));
    let mut node = test_running_node();
    node.disable_restart();

    let (replacement_tx, replacement_rx) = flume::bounded(4);
    let outcome = node.replace_process_handle(7, 8, ProcessHandle::new(replacement_tx));
    let HandleReplacement::RejectedTeardown(replacement) = outcome else {
        panic!("teardown must retain ownership of the replacement handle");
    };

    let node_id: NodeId = "test".to_string().into();
    dataflow.stop_rejected_replacement(&node_id, 8, replacement);
    tokio::task::yield_now().await;

    assert!(
        replacement_rx.try_recv().is_err(),
        "a racing replacement must not be killed immediately"
    );
    tokio::time::advance(Duration::from_secs(3)).await;
    assert!(replacement_rx.try_recv().is_err());

    tokio::time::advance(Duration::from_secs(1)).await;
    tokio::task::yield_now().await;
    assert!(matches!(
        replacement_rx.try_recv(),
        Ok(ProcessOperation::SoftKill)
    ));
    assert!(
        dataflow
            .grace_duration_kills
            .contains(&(node_id.clone(), 8)),
        "the replacement stop must be classified as daemon-initiated"
    );

    tokio::time::advance(Duration::from_secs(2)).await;
    tokio::task::yield_now().await;
    assert!(matches!(
        replacement_rx.try_recv(),
        Ok(ProcessOperation::Kill)
    ));
}

#[test]
fn current_handle_replacement_advances_generation() {
    let mut node = test_running_node();
    let (old_tx, old_rx) = flume::bounded(2);
    node.process = Some(ProcessHandle::new(old_tx));

    let (new_tx, new_rx) = flume::bounded(2);
    let outcome = node.replace_process_handle(7, 8, ProcessHandle::new(new_tx));

    assert!(matches!(outcome, HandleReplacement::Replaced));
    assert!(node.matches_generation(8));
    assert!(
        matches!(old_rx.try_recv(), Ok(ProcessOperation::Kill)),
        "replacing the current incarnation should retire its old handle"
    );
    assert!(
        new_rx.try_recv().is_err(),
        "the replacement process must remain live"
    );

    let _ = node.process.take();
}

fn test_clock() -> HLC {
    HLC::default()
}

fn drain_events(rx: &mut mpsc::Receiver<Timestamped<NodeEvent>>) -> Vec<NodeEvent> {
    let mut events = Vec::new();
    while let Ok(timestamped) = rx.try_recv() {
        events.push(timestamped.inner);
    }
    events
}

fn matches_event(event: &NodeEvent, expected: &str) -> bool {
    matches!(
        (event, expected),
        (NodeEvent::InputClosed { .. }, "InputClosed")
            | (NodeEvent::InputRecovered { .. }, "InputRecovered")
            | (NodeEvent::AllInputsClosed, "AllInputsClosed")
            | (NodeEvent::Input { .. }, "Input")
    )
}

// -- Test 1: close_input removes input, sends InputClosed, no AllInputsClosed with remaining inputs --

/// Regression test for #241. The daemon used to carry two inverse maps
/// (`debug_topic_subscriptions: Uuid → Set<OutputId>` and
/// `debug_topic_watchers: OutputId → Set<Uuid>`). The inverse map was
/// dropped — unsubscribe now scans `debug_topic_watchers` with `retain`.
/// This test locks in the invariants the inverse map used to provide:
/// after stop, the subscription_id must be gone from every watcher set,
/// and outputs with no remaining watchers must be removed entirely.
#[test]
fn stop_debug_stream_scan_cleans_up_watchers() {
    let mut df = test_dataflow();
    let node_a: NodeId = "node_a".to_string().into();
    let out_1: DataId = "out_1".to_string().into();
    let out_2: DataId = "out_2".to_string().into();
    let sub_a = uuid::Uuid::new_v4();
    let sub_b = uuid::Uuid::new_v4();

    // Two subs, both watching out_1; only sub_a watches out_2.
    df.add_debug_topic_watcher(OutputId(node_a.clone(), out_1.clone()), sub_a);
    df.add_debug_topic_watcher(OutputId(node_a.clone(), out_1.clone()), sub_b);
    df.add_debug_topic_watcher(OutputId(node_a.clone(), out_2.clone()), sub_a);

    df.remove_debug_topic_subscription(sub_a);

    // The set shared with the debug subscriber tasks mirrors the map's keys,
    // so out_2 samples are dropped before they are copied (dora-rs/dora#3781).
    assert!(
        df.debug_watched_outputs
            .contains(&OutputId(node_a.clone(), out_1.clone()))
    );
    assert!(
        !df.debug_watched_outputs
            .contains(&OutputId(node_a.clone(), out_2.clone()))
    );

    // out_1 still has sub_b → entry retained with just sub_b.
    let out_1_watchers = df
        .debug_topic_watchers
        .get(&OutputId(node_a.clone(), out_1))
        .expect("out_1 entry must remain because sub_b still watches it");
    assert_eq!(out_1_watchers.len(), 1);
    assert!(out_1_watchers.contains(&sub_b));

    // out_2 had only sub_a → entry removed entirely after scan.
    assert!(
        !df.debug_topic_watchers
            .contains_key(&OutputId(node_a, out_2)),
        "out_2 must be dropped because its only watcher was sub_a"
    );
}

#[test]
fn close_input_removes_from_open_inputs() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();
    let input_y: DataId = "input_y".to_string().into();

    // Setup: node_a has two open inputs
    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());
    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_y.clone());

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    // Act: permanently close input_x
    close_input(&mut df, &node_a, &input_x, &clock);

    // Assert: input_x removed, input_y still open
    let open = df.open_inputs(&node_a);
    assert!(!open.contains(&input_x));
    assert!(open.contains(&input_y));

    // Assert: only InputClosed sent (no AllInputsClosed)
    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "InputClosed"));
}

// -- dora#2270: finish-straggler watchdog must spare timer/log-fed nodes --

/// Insert a connected node that has been silent since the epoch, so
/// `finish_stragglers` sees it as long-idle regardless of grace.
fn insert_silent_node(df: &mut RunningDataflow, node: &NodeId) {
    let running = test_running_node();
    running.last_activity.store(1, atomic::Ordering::Release);
    df.running_nodes.insert(node.clone(), running);
    // a real running node has subscribed (can receive finish events)
    let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node.clone(), tx);
    df.connected_nodes.insert(node.clone());
}

/// Record a real `User` data input for `node`, exactly as the spawn and
/// `AddNode` paths do. `node_never_finishes` classifies "is this a source"
/// from `data_inputs`, so a fixture that skips this models a *source*, and
/// a source vetoes the watchdog for the whole dataflow — every assertion
/// below about a user-input node needs the input recorded to mean anything.
fn register_data_input(df: &mut RunningDataflow, node: &NodeId) {
    df.data_inputs
        .entry(node.clone())
        .or_default()
        .insert("value".to_string().into());
}

#[test]
fn timer_fed_node_is_not_a_finish_straggler() {
    // A long-running timer-only node never drains and sends no daemon
    // traffic, so it looks "silent + never drained" exactly like a wedge —
    // but it is alive by design and must NOT be force-killed (#2270).
    let mut df = test_dataflow();
    let timer_node: NodeId = "timer_node".to_string().into();
    insert_silent_node(&mut df, &timer_node);
    df.timers
        .entry(Duration::from_millis(100))
        .or_default()
        .insert((timer_node.clone(), "tick".to_string().into()));

    let now = node_communication::current_millis();
    let selected = df.finish_stragglers(Duration::from_millis(1), now);
    assert!(
        selected.is_empty(),
        "timer-fed node must not be escalated: {selected:?}"
    );
}

#[test]
fn wedged_user_input_node_is_a_finish_straggler() {
    // A connected node with no timer/log input that has gone silent past
    // grace while the rest of the dataflow finished IS a straggler.
    let mut df = test_dataflow();
    let stuck: NodeId = "stuck".to_string().into();
    insert_silent_node(&mut df, &stuck);
    register_data_input(&mut df, &stuck);

    let now = node_communication::current_millis();
    let selected = df.finish_stragglers(Duration::from_millis(1), now);
    assert_eq!(selected, vec![stuck]);
}

#[test]
fn unconnected_slow_starting_node_is_not_a_finish_straggler() {
    // `last_activity` is seeded at spawn, so a node that has not subscribed
    // yet looks long-silent — but it is still starting up (e.g. loading a
    // model) and must not be force-killed (#2270 review).
    let mut df = test_dataflow();
    let starting: NodeId = "slow_loader".to_string().into();
    let running = test_running_node();
    running.last_activity.store(1, atomic::Ordering::Release);
    df.running_nodes.insert(starting.clone(), running);
    register_data_input(&mut df, &starting);
    // NOTE: deliberately NOT added to subscribe_channels (not connected).

    let now = node_communication::current_millis();
    let selected = df.finish_stragglers(Duration::from_millis(1), now);
    assert!(
        selected.is_empty(),
        "a node that has not subscribed must not be escalated: {selected:?}"
    );
}

#[test]
fn dropped_stream_node_is_still_a_finish_straggler() {
    // A node that connected, then dropped its event stream (channel removed)
    // but kept its process alive, is still a wedge candidate — `connected`
    // tracks `connected_nodes`, not current channel presence (#2270 review).
    let mut df = test_dataflow();
    let stuck: NodeId = "stuck".to_string().into();
    let running = test_running_node();
    running.last_activity.store(1, atomic::Ordering::Release);
    df.running_nodes.insert(stuck.clone(), running);
    df.connected_nodes.insert(stuck.clone());
    register_data_input(&mut df, &stuck);
    // NOTE: no subscribe_channels entry — the event stream was dropped.

    let now = node_communication::current_millis();
    let selected = df.finish_stragglers(Duration::from_millis(1), now);
    assert_eq!(selected, vec![stuck]);
}

#[test]
fn removed_node_id_is_not_connected_on_reuse() {
    // RemoveNode clears connected_nodes, so a re-added node ID starts fresh:
    // its slow-starting new incarnation must not be selected before it
    // subscribes, even though the previous incarnation had connected.
    let mut df = test_dataflow();
    let node_a: NodeId = "node_a".to_string().into();
    df.connected_nodes.insert(node_a.clone());
    df.connected_nodes.remove(&node_a); // (the RemoveNode cleanup line)

    let running = test_running_node();
    running.last_activity.store(1, atomic::Ordering::Release);
    df.running_nodes.insert(node_a.clone(), running);
    register_data_input(&mut df, &node_a);

    let now = node_communication::current_millis();
    let selected = df.finish_stragglers(Duration::from_millis(1), now);
    assert!(
        selected.is_empty(),
        "a re-added node ID must not be selected before its new incarnation subscribes"
    );
}

#[test]
fn cleared_timer_state_makes_reused_id_escalatable() {
    // A timer-fed node is never-finishing (vetoed). RemoveNode clears its
    // timer subscription, so a re-added user-input node under the same ID is
    // classified by its own inputs and can be escalated (#2270 review).
    let mut df = test_dataflow();
    let node: NodeId = "reused".to_string().into();
    insert_silent_node(&mut df, &node);
    register_data_input(&mut df, &node);
    df.timers
        .entry(Duration::from_millis(100))
        .or_default()
        .insert((node.clone(), "tick".to_string().into()));

    let now = node_communication::current_millis();
    // as a timer node → vetoed
    assert!(
        df.finish_stragglers(Duration::from_millis(1), now)
            .is_empty(),
        "timer-fed node must be vetoed"
    );

    // RemoveNode clears the timer subscription
    for receivers in df.timers.values_mut() {
        receivers.retain(|(nid, _)| nid != &node);
    }
    assert_eq!(
        df.finish_stragglers(Duration::from_millis(1), now),
        vec![node],
        "once its timer state is cleared the node is classified by its own inputs"
    );
}

#[test]
fn reopened_input_clears_stale_drain_timestamp() {
    // A node drained long ago is eligible via the drained arm. Reopening a
    // mapping must clear that timestamp so the node — now actively receiving
    // again, not silent — is not force-stopped on a stale drain (#2270 review).
    let mut df = test_dataflow();
    let node: NodeId = "node_a".to_string().into();
    let running = test_running_node();
    // recent activity → not silent (only a stale drain clock could select it)
    running.last_activity.store(
        node_communication::current_millis(),
        atomic::Ordering::Release,
    );
    df.running_nodes.insert(node.clone(), running);
    df.connected_nodes.insert(node.clone());
    register_data_input(&mut df, &node);
    df.all_inputs_closed_at.insert(
        node.clone(),
        std::time::Instant::now() - Duration::from_secs(1),
    );

    let grace = Duration::from_millis(500);
    let now = node_communication::current_millis();
    // drained past grace → selected
    assert_eq!(df.finish_stragglers(grace, now), vec![node.clone()]);

    // AddMapping reopen clears the drain clock
    df.all_inputs_closed_at.remove(&node);
    assert!(
        df.finish_stragglers(grace, now).is_empty(),
        "an active node with a reopened input must not be selected on a stale drain"
    );
}

#[tokio::test]
async fn restart_clears_connected_marker() {
    // A restarting node keeps its ID but is a new incarnation: clear the
    // connected marker so the restarting process isn't silence-escalatable
    // before it re-subscribes (a slow restart / model reload) — #2270 review.
    use crate::running_dataflow::{ProcessHandle, ProcessOperation};
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();

    let mut running = test_running_node();
    let (op_tx, _op_rx) = flume::unbounded::<ProcessOperation>();
    running.process = Some(ProcessHandle::new(op_tx));
    df.running_nodes.insert(node_a.clone(), running);
    df.connected_nodes.insert(node_a.clone());
    df.all_inputs_closed_at
        .insert(node_a.clone(), std::time::Instant::now());

    df.restart_single_node(&node_a, &clock, None).unwrap();

    assert!(
        !df.connected_nodes.contains(&node_a),
        "restart must clear the connected marker so the new incarnation re-subscribes"
    );
}

/// When a node's process exit is observed for a restart, the exit handler
/// resets the incarnation's bookkeeping via `reset_incarnation_state`. That
/// must clear the `dropped_event_streams` marker the exiting incarnation set on
/// its clean `EventStream::drop` — otherwise the respawned node that never
/// re-subscribes would have its upstream deliveries silenced as an intentional
/// drop instead of surfacing the #3201 "failed to re-subscribe" warning.
///
/// The marker is set first (mirroring the real order: the old process only
/// drops its stream after being told to stop, so `EventStreamDropped` runs
/// before the exit is observed), then the exit-path reset runs and must clear
/// it (dora-rs/dora#3558). This exercises the shared exit-handler path, which
/// covers both a `restart_policy` respawn and `dora node restart`.
#[test]
fn restart_exit_reset_clears_dropped_event_stream_marker() {
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let node_a: NodeId = "node_a".to_string().into();
            let input: DataId = "input".to_string().into();

            // The node is still a live process (in `running_nodes`) and its old
            // incarnation cleanly dropped its stream before exit — set the
            // marker via the same handler bookkeeping.
            df.running_nodes.insert(node_a.clone(), test_running_node());
            let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
            df.subscribe_channels.insert(node_a.clone(), tx);
            df.mark_event_stream_dropped(&node_a);
            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([(node_a.clone(), input.clone())]),
            );

            // The process exit is observed and the node will be restarted: the
            // exit handler resets the incarnation state.
            df.reset_incarnation_state(&node_a, 0);

            assert!(
                !df.dropped_event_streams.contains(&node_a),
                "the restart exit reset must clear the deliberate-drop marker so \
                 a fresh incarnation that fails to re-subscribe is diagnosed"
            );

            // The node is still in `running_nodes` (restart keeps it) but has no
            // channel and is no longer marked as a deliberate drop, so an
            // upstream delivery must WARN — the #3201 case the marker would
            // otherwise hide.
            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();

            let warns = capture
                .levels
                .lock()
                .unwrap()
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 1,
                "a restarted node that never re-subscribed must WARN on delivery"
            );
        });
    });
}

#[test]
fn finish_drain_grace_defaults_on_with_opt_out() {
    // unset → enabled at the default grace (on by default, dora#2270 step 3)
    assert_eq!(
        parse_finish_drain_grace(None),
        Some(DEFAULT_FINISH_DRAIN_GRACE)
    );
    // explicit opt-out escape hatch → disabled
    assert_eq!(parse_finish_drain_grace(Some("off")), None);
    assert_eq!(parse_finish_drain_grace(Some("disabled")), None);
    assert_eq!(parse_finish_drain_grace(Some("OFF")), None);
    // set → enabled at the given grace
    assert_eq!(
        parse_finish_drain_grace(Some("30")),
        Some(Duration::from_secs(30))
    );
    assert_eq!(
        parse_finish_drain_grace(Some("0")),
        Some(Duration::from_secs(0))
    );
    // set-but-garbage → enabled at the default (the user meant to turn it on)
    assert_eq!(
        parse_finish_drain_grace(Some("not-a-number")),
        Some(DEFAULT_FINISH_DRAIN_GRACE)
    );
}

// -- Test 2: close_input sends AllInputsClosed + disable_restart on last input --

#[test]
fn close_input_sends_all_inputs_closed() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    close_input(&mut df, &node_a, &input_x, &clock);

    assert!(df.open_inputs(&node_a).is_empty());

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 2);
    assert!(matches_event(&events[0], "InputClosed"));
    assert!(matches_event(&events[1], "AllInputsClosed"));
    assert!(disable_restart.load(atomic::Ordering::Acquire));
}

/// dora-rs/dora#2920: under `--exit-when-nodes-finish` a node drains
/// once its DATA inputs close, even with a timer still open — and it
/// must have restart disabled at the same moment. Otherwise it exits,
/// gets restarted, is told to finish again, and loops until
/// `max_restarts`.
#[test]
fn opt_in_drains_node_with_open_timer_and_disables_its_restart() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let data_in: DataId = "value".to_string().into();
    let timer_in: DataId = "tick".to_string().into();

    df.timers_gate_drain = false;
    for input in [&data_in, &timer_in] {
        df.open_inputs
            .entry(node_a.clone())
            .or_default()
            .insert(input.clone());
    }
    // Only `value` is a real data dependency; `tick` is daemon-fed.
    df.data_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(data_in.clone());
    df.timers
        .entry(Duration::from_millis(100))
        .or_default()
        .insert((node_a.clone(), timer_in.clone()));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    close_input(&mut df, &node_a, &data_in, &clock);

    assert!(
        df.open_inputs(&node_a).contains(&timer_in),
        "the timer is still open — that is the whole point of the opt-in"
    );
    let events = drain_events(&mut rx);
    assert!(
        events.iter().any(|e| matches_event(e, "AllInputsClosed")),
        "node should be told to finish once its data inputs closed, got {events:?}"
    );
    assert!(
        disable_restart.load(atomic::Ordering::Acquire),
        "a node told to finish must not be restarted into a finish/exit loop"
    );
}

/// The opt-in must not stop disabling restart for SOURCE nodes.
/// `is_drained` reports false for them by design, so keying the
/// restart decision on it alone would let a source with
/// `restart_policy: always` respawn forever.
#[test]
fn opt_in_still_disables_restart_for_source_nodes() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    df.timers_gate_drain = false;
    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());
    // No `data_inputs` entry: as far as the drain rule is concerned
    // this node has nothing that can finish, i.e. it is a source.
    assert!(!df.is_drained(&node_a));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);
    let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    close_input(&mut df, &node_a, &input_x, &clock);

    assert!(
        disable_restart.load(atomic::Ordering::Acquire),
        "source nodes must still have restart disabled once nothing is \
             open, independent of the drain opt-in"
    );
}

#[test]
fn forget_node_bookkeeping_purges_only_that_node() {
    // Regression: RemoveNode must drop the removed node's per-node
    // bookkeeping, otherwise stale input_deadlines/broken_inputs entries
    // are re-scanned every tick forever and the stderr queue leaks across
    // repeated dynamic add/remove cycles.
    let mut df = test_dataflow();
    let node_a: NodeId = "node_a".to_string().into();
    let node_b: NodeId = "node_b".to_string().into();
    let input_x: DataId = "input_x".to_string().into();
    let output_m: DataId = "message".to_string().into();
    let timeout = Duration::from_secs(1);

    let upstream: NodeId = "upstream".to_string().into();
    for node in [&node_a, &node_b] {
        df.input_deadlines.insert(
            (node.clone(), input_x.clone()),
            InputDeadline {
                timeout,
                last_received: None,
            },
        );
        df.broken_inputs
            .insert((node.clone(), input_x.clone()), timeout);
        df.node_stderr_most_recent
            .insert(node.clone(), Arc::new(ArrayQueue::new(4)));
        // Both nodes were recorded as cascading victims of `upstream`.
        df.cascading_error_causes
            .report_cascading_error(upstream.clone(), node.clone());
        // Both nodes have a debug-topic watcher on their `message` output.
        df.debug_topic_watchers.insert(
            OutputId(node.clone(), output_m.clone()),
            BTreeSet::from([uuid::Uuid::new_v4()]),
        );
        df.dynamic_nodes.insert(node.clone());
    }

    df.forget_node_bookkeeping(&node_a);

    // node_a's entries are gone …
    assert!(
        !df.input_deadlines
            .contains_key(&(node_a.clone(), input_x.clone()))
    );
    assert!(
        !df.broken_inputs
            .contains_key(&(node_a.clone(), input_x.clone()))
    );
    assert!(!df.node_stderr_most_recent.contains_key(&node_a));
    // … including the stale cascading-error cause, so a re-added/replaced
    // `node_a` incarnation is classified by its own failure, not a stale
    // upstream cause (dora-rs/dora#2927).
    assert_eq!(df.cascading_error_causes.error_caused_by(&node_a), None);
    // … and its dynamic-node marker, so a static re-add under the same id
    // is not still treated as dynamic (refused by `dora node replace`,
    // skipped as a required startup acker).
    assert!(!df.dynamic_nodes.contains(&node_a));
    // … but NOT its debug-topic watchers. This cleanup runs on both the
    // `RemoveNode` and `ReplaceNode` paths, and neither re-registers a
    // watcher afterwards (only a fresh `StartTopicDebugStream` does). Since
    // remove + re-add and replace both resume under the same
    // `OutputId(node_id, output)`, purging here would silently kill an
    // active `dora topic` stream across the cycle. Watchers are never
    // purged by node-id churn anywhere; this pins that.
    assert!(
        df.debug_topic_watchers
            .contains_key(&OutputId(node_a.clone(), output_m.clone())),
        "debug-topic watchers must survive `forget_node_bookkeeping` on \
             every path, so a remove+re-add or ReplaceNode keeps an active \
             debug stream alive"
    );

    // … while node_b's are untouched.
    assert!(
        df.input_deadlines
            .contains_key(&(node_b.clone(), input_x.clone()))
    );
    assert!(
        df.broken_inputs
            .contains_key(&(node_b.clone(), input_x.clone()))
    );
    assert!(df.node_stderr_most_recent.contains_key(&node_b));
    assert!(df.dynamic_nodes.contains(&node_b));
    assert_eq!(
        df.cascading_error_causes.error_caused_by(&node_b),
        Some(&upstream)
    );
    assert!(
        df.debug_topic_watchers
            .contains_key(&OutputId(node_b.clone(), output_m.clone()))
    );
}

// -- Test 3: close_input defers AllInputsClosed when broken_inputs exist --

#[test]
fn close_input_deferred_by_broken_inputs() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();
    let input_y: DataId = "input_y".to_string().into();

    // node_a has input_x open, input_y is broken
    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());
    df.broken_inputs
        .insert((node_a.clone(), input_y.clone()), Duration::from_secs(10));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    // Close last open input — but broken input still exists
    close_input(&mut df, &node_a, &input_x, &clock);

    let events = drain_events(&mut rx);
    // Only InputClosed, NO AllInputsClosed (broken input might recover)
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "InputClosed"));
    assert!(!disable_restart.load(atomic::Ordering::Acquire));
}

// -- Test 4: close_input on already-broken input --

#[test]
fn close_input_on_already_broken_input() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    // input_x is broken (not in open_inputs)
    df.broken_inputs
        .insert((node_a.clone(), input_x.clone()), Duration::from_secs(10));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    // Permanently close the broken input (upstream exited)
    close_input(&mut df, &node_a, &input_x, &clock);

    // broken_inputs cleaned up
    assert!(
        !df.broken_inputs
            .contains_key(&(node_a.clone(), input_x.clone()))
    );

    let events = drain_events(&mut rx);
    // No InputClosed (was already sent when it broke), just AllInputsClosed
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "AllInputsClosed"));
    assert!(disable_restart.load(atomic::Ordering::Acquire));
}

// -- #2968: a closed input's armed deadline must not orphan a broken record --

#[test]
fn close_input_drops_armed_deadline() {
    // Regression (#2968): `close_input` must drop the input's
    // `input_deadlines` entry. Otherwise the stale, still-armed deadline
    // keeps counting after the input has closed; `check_input_timeouts`
    // then fires on the already-closed input, inserting a `broken_inputs`
    // record that `break_input` can never clear.
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());
    // Armed (a message was received), so it would time out if left behind.
    df.input_deadlines.insert(
        (node_a.clone(), input_x.clone()),
        InputDeadline {
            timeout: Duration::from_millis(1),
            last_received: Some(Instant::now() - Duration::from_secs(10)),
        },
    );

    close_input(&mut df, &node_a, &input_x, &clock);

    assert!(
        !df.input_deadlines
            .contains_key(&(node_a.clone(), input_x.clone())),
        "close_input must drop the input's deadline so it can't time out later"
    );
}

#[test]
fn drained_node_finishes_despite_stale_deadline_timeout() {
    // End-to-end of #2968: a node with two inputs, one carrying an
    // `input_timeout`. The timed input's producer exits first, then the
    // stale deadline "fires" (as `check_input_timeouts` would), then the
    // second producer exits. The node must still be told `AllInputsClosed`
    // — not left with an orphaned `broken_inputs` record that pins
    // `has_broken_input` true forever and gets it SIGKILLed as a straggler.
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_c: NodeId = "node_c".to_string().into();
    let input_a: DataId = "input_a".to_string().into();
    let input_b: DataId = "input_b".to_string().into();

    df.open_inputs
        .entry(node_c.clone())
        .or_default()
        .extend([input_a.clone(), input_b.clone()]);
    // input_a has an armed deadline (producer sent messages before exiting).
    df.input_deadlines.insert(
        (node_c.clone(), input_a.clone()),
        InputDeadline {
            timeout: Duration::from_millis(1),
            last_received: Some(Instant::now() - Duration::from_secs(10)),
        },
    );

    let running = test_running_node();
    df.running_nodes.insert(node_c.clone(), running);
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_c.clone(), tx);

    // 1. Producer of input_a exits.
    close_input(&mut df, &node_c, &input_a, &clock);

    // 2. Simulate the stale-deadline timeout firing as `check_input_timeouts`
    //    would: it inserts a broken record then calls break_input. With the
    //    fix, close_input already dropped the deadline, so this loop finds
    //    nothing; we force the worst case anyway to prove break_input does
    //    not leave an orphan even if it is reached on a closed input.
    df.broken_inputs
        .insert((node_c.clone(), input_a.clone()), Duration::from_millis(1));
    break_input(&mut df, &node_c, &input_a, &clock);
    assert!(
        !df.has_broken_input(&node_c),
        "break_input on an already-closed input must not orphan a broken record"
    );

    // 3. Producer of input_b exits — node is now fully drained.
    close_input(&mut df, &node_c, &input_b, &clock);

    let events = drain_events(&mut rx);
    assert!(
        events.iter().any(|e| matches_event(e, "AllInputsClosed")),
        "a cleanly-drained node must be told AllInputsClosed, got {events:?}"
    );
}

// -- Circuit-breaker recovery must be gated on receiver backpressure (#2627) --

/// Helper: wire `sender/output -> receiver/input` and mark the input broken.
/// `channel_capacity` controls whether the receiver counts as "keeping up"
/// (>= CONTROL_EVENT_HEADROOM) or "saturated" (< CONTROL_EVENT_HEADROOM).
fn broken_input_dataflow(
    channel_capacity: usize,
) -> (
    RunningDataflow,
    NodeId,
    DataId,
    NodeId,
    DataId,
    mpsc::Receiver<Timestamped<NodeEvent>>,
) {
    let mut df = test_dataflow();
    let sender: NodeId = "sender".to_string().into();
    let output: DataId = "output".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let input: DataId = "input".to_string().into();

    let mut mapping = BTreeSet::new();
    mapping.insert((receiver.clone(), input.clone()));
    df.mappings
        .insert(OutputId(sender.clone(), output.clone()), mapping);

    let (tx, rx) = mpsc::channel(channel_capacity);
    df.subscribe_channels.insert(receiver.clone(), tx);

    // Input is currently broken (circuit breaker open).
    df.broken_inputs
        .insert((receiver.clone(), input.clone()), Duration::from_secs(5));

    (df, sender, output, receiver, input, rx)
}

/// A bare `OutputSent` is not a delivery confirmation. When the receiver's
/// event channel is still saturated (`capacity() < CONTROL_EVENT_HEADROOM`),
/// recovery must NOT fire — otherwise the circuit breaker flaps
/// `broken ↔ recovered` every `input_timeout` for a persistently-slow
/// consumer without any data actually getting through.
#[test]
fn output_sent_does_not_recover_broken_input_when_receiver_saturated() {
    let clock = test_clock();
    let ft_stats = FaultToleranceStats::default();
    // capacity 1 < CONTROL_EVENT_HEADROOM (50) => not keeping up
    let (mut df, sender, output, receiver, input, mut rx) = broken_input_dataflow(1);

    note_output_sent_to_local_receivers(sender, output, &mut df, &clock, Some(&ft_stats));

    assert!(
        df.broken_inputs.contains_key(&(receiver, input)),
        "broken input must stay broken while the receiver is saturated"
    );
    assert_eq!(
        ft_stats
            .circuit_breaker_recoveries
            .load(atomic::Ordering::Relaxed),
        0,
        "no recovery may be counted for a saturated receiver"
    );
    let events = drain_events(&mut rx);
    assert!(
        !events.iter().any(|e| matches_event(e, "InputRecovered")),
        "no InputRecovered may be emitted while the receiver is saturated"
    );
}

/// Companion case: once the receiver has channel headroom (is keeping up),
/// the same `OutputSent` recovers the broken input exactly as before.
#[test]
fn output_sent_recovers_broken_input_when_receiver_keeping_up() {
    let clock = test_clock();
    let ft_stats = FaultToleranceStats::default();
    // an empty NODE_EVENT_CHANNEL_CAPACITY channel has ample headroom
    let (mut df, sender, output, receiver, input, mut rx) =
        broken_input_dataflow(NODE_EVENT_CHANNEL_CAPACITY);

    note_output_sent_to_local_receivers(sender, output, &mut df, &clock, Some(&ft_stats));

    assert!(
        !df.broken_inputs.contains_key(&(receiver, input)),
        "broken input must recover once the receiver is keeping up"
    );
    assert_eq!(
        ft_stats
            .circuit_breaker_recoveries
            .load(atomic::Ordering::Relaxed),
        1,
        "recovery must be counted once the receiver is keeping up"
    );
    let events = drain_events(&mut rx);
    assert!(
        events.iter().any(|e| matches_event(e, "InputRecovered")),
        "InputRecovered must be emitted on recovery"
    );
}

// -- Test 5: break_input sends InputClosed --

#[test]
fn break_input_sends_input_closed() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());

    // Pre-populate broken_inputs (as check_input_timeouts does before calling break_input)
    df.broken_inputs
        .insert((node_a.clone(), input_x.clone()), Duration::from_secs(5));

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    break_input(&mut df, &node_a, &input_x, &clock);

    // Removed from open_inputs
    assert!(!df.open_inputs(&node_a).contains(&input_x));

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "InputClosed"));
}

// -- Test 6: break_input defers AllInputsClosed when broken_inputs has entry --

#[test]
fn break_input_defers_all_inputs_closed() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_a: NodeId = "node_a".to_string().into();
    let input_x: DataId = "input_x".to_string().into();

    // Only one input, and it's open
    df.open_inputs
        .entry(node_a.clone())
        .or_default()
        .insert(input_x.clone());

    // Caller inserts into broken_inputs before calling break_input
    df.broken_inputs
        .insert((node_a.clone(), input_x.clone()), Duration::from_secs(5));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(node_a.clone(), running);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_a.clone(), tx);

    break_input(&mut df, &node_a, &input_x, &clock);

    let events = drain_events(&mut rx);
    // Only InputClosed — AllInputsClosed deferred because broken_inputs has entry
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "InputClosed"));
    assert!(!disable_restart.load(atomic::Ordering::Acquire));
}

// -- Test 7: Circuit breaker recovery via send_output_to_local_receivers --

#[tokio::test]
async fn circuit_breaker_recovery() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let sender: NodeId = "sender".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let output: DataId = "output".to_string().into();
    let input: DataId = "input".to_string().into();

    // Setup mapping: sender/output -> receiver/input
    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));

    // Input is broken (timed out earlier)
    let timeout = Duration::from_secs(5);
    df.broken_inputs
        .insert((receiver.clone(), input.clone()), timeout);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(receiver.clone(), tx);

    // Send data from upstream
    let metadata = metadata::Metadata::new(clock.new_timestamp());

    let output_id = OutputId(sender, output);
    let result = send_output_to_local_receivers(
        &output_id, &mut df, &metadata, None, &clock, None, false, None,
    )
    .await;
    assert!(result.is_ok());

    // Assert: broken input recovered
    assert!(
        !df.broken_inputs
            .contains_key(&(receiver.clone(), input.clone()))
    );

    // Assert: re-added to open_inputs
    assert!(df.open_inputs(&receiver).contains(&input));

    // Assert: deadline recreated
    assert!(
        df.input_deadlines
            .contains_key(&(receiver.clone(), input.clone()))
    );
    let deadline = &df.input_deadlines[&(receiver.clone(), input.clone())];
    assert_eq!(deadline.timeout, timeout);

    // Assert: events — Input + InputRecovered
    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 2);
    assert!(matches_event(&events[0], "Input"));
    assert!(matches_event(&events[1], "InputRecovered"));
}

// -- need_data_bytes: payload must be returned for remote forwarding --

#[tokio::test]
async fn data_bytes_returned_with_and_without_local_receivers() {
    let clock = test_clock();
    let payload = [1u8, 2, 3, 4];
    let sender: NodeId = "sender".to_string().into();
    let output: DataId = "output".to_string().into();

    // Without local receivers the payload must still be returned for the
    // remote forwarding path.
    let mut df = test_dataflow();
    let metadata = metadata::Metadata::new(clock.new_timestamp());
    let data = DataMessage::Vec(AVec::from_slice(128, &payload));
    let output_id = OutputId(sender.clone(), output.clone());
    let result = send_output_to_local_receivers(
        &output_id,
        &mut df,
        &metadata,
        Some(data),
        &clock,
        None,
        true,
        None,
    )
    .await
    .unwrap();
    assert_eq!(payload_bytes(result.as_deref()), Some(&payload[..]));

    // With a local receiver holding a reference, the remote path gets the
    // very payload the receiver was handed, not a copy of it.
    let mut df = test_dataflow();
    let receiver: NodeId = "receiver".to_string().into();
    let input: DataId = "input".to_string().into();
    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(receiver.clone(), tx);
    let metadata = metadata::Metadata::new(clock.new_timestamp());
    let data = DataMessage::Vec(AVec::from_slice(128, &payload));
    let output_id = OutputId(sender, output);
    let result = send_output_to_local_receivers(
        &output_id,
        &mut df,
        &metadata,
        Some(data),
        &clock,
        None,
        true,
        None,
    )
    .await
    .unwrap();
    assert_eq!(payload_bytes(result.as_deref()), Some(&payload[..]));
    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    let NodeEvent::Input {
        data: Some(delivered),
        ..
    } = &events[0]
    else {
        panic!("expected an Input with data, got {:?}", events[0]);
    };
    assert!(Arc::ptr_eq(delivered, result.as_ref().unwrap()));
}

fn payload_bytes(data: Option<&DataMessage>) -> Option<&[u8]> {
    data.map(|DataMessage::Vec(v)| v.as_slice())
}

/// A `--debug` dataflow, as `send_out` sees it: a daemon running one
/// dataflow with debug inspection on and no mapped receivers.
async fn debug_dataflow_daemon() -> (Daemon, Uuid, Arc<HLC>) {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let dataflow_id = Uuid::new_v4();
    let mut dataflow = test_dataflow();
    dataflow.id = dataflow_id;
    dataflow.enable_debug_inspection = true;
    daemon.running.insert(dataflow_id, dataflow);
    (daemon, dataflow_id, clock)
}

async fn send_debug_output(daemon: &mut Daemon, dataflow_id: Uuid, clock: &HLC) {
    daemon
        .send_out(
            dataflow_id,
            NodeId::from("sender".to_string()),
            DataId::from("output".to_string()),
            metadata::Metadata::new(clock.new_timestamp()),
            Some(DataMessage::Vec(AVec::from_slice(128, &[1u8, 2, 3, 4]))),
            None,
        )
        .await
        .unwrap();
}

/// With nobody subscribed to an output's control topic, a `--debug`
/// dataflow must not copy, serialize and publish it: no remote daemon has
/// it mapped, and dora's own inspection is served by `debug_topic_watchers`.
#[tokio::test(flavor = "multi_thread")]
async fn debug_inspection_does_not_publish_without_subscribers() {
    let (mut daemon, dataflow_id, clock) = debug_dataflow_daemon().await;
    send_debug_output(&mut daemon, dataflow_id, &clock).await;
    send_debug_output(&mut daemon, dataflow_id, &clock).await;

    // Anything handed to the drain task would be counted once published.
    tokio::time::sleep(Duration::from_millis(300)).await;
    let sent = daemon.running[&dataflow_id]
        .net_messages_sent
        .load(std::sync::atomic::Ordering::Relaxed);
    assert_eq!(sent, 0, "published to a control topic nobody subscribes to");
}

/// A user's own zenoh subscriber on the control topic of a `--debug`
/// dataflow keeps receiving its outputs, as documented for the flag, also
/// when it joins after the output was first sent: the publisher then
/// already exists, and only its matching listener can notice the subscriber.
#[tokio::test(flavor = "multi_thread")]
async fn debug_inspection_publishes_to_a_zenoh_subscriber() {
    let (mut daemon, dataflow_id, clock) = debug_dataflow_daemon().await;
    send_debug_output(&mut daemon, dataflow_id, &clock).await;

    let topic = dora_core::topics::zenoh_daemon_control_topic(
        dataflow_id,
        &NodeId::from("sender".to_string()),
        &DataId::from("output".to_string()),
    );
    let subscriber = daemon
        .zenoh_session
        .declare_subscriber(topic)
        .await
        .unwrap();

    // The subscriber's declaration reaches the publisher's matching status
    // asynchronously, so earlier outputs may be skipped.
    let deadline = std::time::Instant::now() + Duration::from_secs(10);
    loop {
        send_debug_output(&mut daemon, dataflow_id, &clock).await;
        if let Ok(Some(_)) =
            tokio::time::timeout(Duration::from_millis(100), subscriber.recv_async())
                .await
                .map(Result::ok)
        {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "the zenoh subscriber never received an output"
        );
    }
}

/// Local delivery must not depend on zenoh: if declaring the debug control
/// publisher fails, a `--debug` dataflow's output still reaches its local
/// receivers.
#[tokio::test(flavor = "multi_thread")]
async fn debug_publisher_failure_does_not_block_local_delivery() {
    let (mut daemon, dataflow_id, clock) = debug_dataflow_daemon().await;
    let receiver: NodeId = "receiver".to_string().into();
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    {
        let dataflow = daemon.running.get_mut(&dataflow_id).unwrap();
        dataflow
            .mappings
            .entry(OutputId(
                NodeId::from("sender".to_string()),
                DataId::from("output".to_string()),
            ))
            .or_default()
            .insert((receiver.clone(), DataId::from("input".to_string())));
        dataflow.subscribe_channels.insert(receiver, tx);
    }
    // Every declaration on a closed session fails.
    daemon.zenoh_session.close().await.unwrap();

    send_debug_output(&mut daemon, dataflow_id, &clock).await;

    let events = drain_events(&mut rx);
    assert_eq!(
        events.len(),
        1,
        "the local receiver must still get the output"
    );
    assert!(matches_event(&events[0], "Input"));
}

// -- Regression tests for dora-rs/dora#3201: a receiver whose event
//    stream is gone must not be silently starved. --

/// With the receiver's event channel full, a `backpressure` input's message
/// is handed back for the producer's listener to deliver once there is room,
/// while a `drop_oldest` input's is dropped, warned about and counted — and
/// with no listener to hand it to (a remote forward), the backpressure one is
/// dropped and counted as well (dora-rs/dora#3397).
#[test]
fn full_channel_defers_backpressure_inputs_and_counts_the_rest() {
    use dora_message::config::QueuePolicy;
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let input: DataId = "input".to_string().into();
            let patient: NodeId = "patient".to_string().into();
            let hasty: NodeId = "hasty".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([
                    (patient.clone(), input.clone()),
                    (hasty.clone(), input.clone()),
                ]),
            );
            let mut receivers = Vec::new();
            for (receiver, policy) in [
                (&patient, QueuePolicy::Backpressure),
                (&hasty, QueuePolicy::DropOldest),
            ] {
                let inputs =
                    BTreeMap::from([(input.clone(), user_input("sender", "output", Some(policy)))]);
                df.running_nodes
                    .insert(receiver.clone(), running_node_with(inputs, None));
                let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
                // Leave fewer free slots than the control-event headroom.
                for _ in 0..NODE_EVENT_CHANNEL_CAPACITY - CONTROL_EVENT_HEADROOM + 1 {
                    tx.try_send(Timestamped {
                        inner: NodeEvent::Stop,
                        timestamp: clock.new_timestamp(),
                    })
                    .unwrap();
                }
                df.subscribe_channels.insert(receiver.clone(), tx);
                df.pending_messages
                    .insert(receiver.clone(), Arc::new(AtomicU64::new(0)));
                df.drain_signals
                    .insert(receiver.clone(), Default::default());
                receivers.push(rx);
            }

            let ft_stats = FaultToleranceStats::default();
            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);

            let mut deferred = Vec::new();
            send_output_to_local_receivers(
                &output_id,
                &mut df,
                &metadata,
                None,
                &clock,
                Some(&ft_stats),
                false,
                Some(&mut deferred),
            )
            .await
            .unwrap();
            assert_eq!(deferred.len(), 1, "only the backpressure edge is deferred");
            assert_eq!(deferred[0].receiver, patient);
            assert!(deferred[0].pending.is_some());
            assert_eq!(
                ft_stats.dropped_messages.load(atomic::Ordering::Relaxed),
                1,
                "the drop_oldest edge's message is dropped and counted"
            );
            assert_eq!(
                ft_stats
                    .lost_backpressure_messages
                    .load(atomic::Ordering::Relaxed),
                0,
                "nothing promised was lost"
            );
            assert_eq!(
                df.pending_messages[&patient].load(atomic::Ordering::Relaxed),
                0,
                "a deferred delivery is not pending until it lands"
            );

            // No one to wait for room: both are dropped and counted.
            send_output_to_local_receivers(
                &output_id,
                &mut df,
                &metadata,
                None,
                &clock,
                Some(&ft_stats),
                false,
                None,
            )
            .await
            .unwrap();
            assert_eq!(ft_stats.dropped_messages.load(atomic::Ordering::Relaxed), 3);
            assert_eq!(
                ft_stats
                    .lost_backpressure_messages
                    .load(atomic::Ordering::Relaxed),
                1,
                "only the backpressure edge's drop breaks a promise"
            );

            let levels = capture.levels.lock().unwrap();
            let warns = levels
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 3,
                "one warning per drop, none for the deferral: {levels:?}"
            );
        });
    });
}

/// A backpressure receiver that already let a held delivery run into the
/// stall limit is not waited for again until it drains: the next message to
/// its full channel is dropped and counted instead of holding the producer
/// for another stall limit (dora-rs/dora#3601).
#[test]
fn full_channel_of_a_given_up_receiver_is_a_counted_drop() {
    use dora_message::config::QueuePolicy;
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let input: DataId = "input".to_string().into();
            let receiver: NodeId = "receiver".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([(receiver.clone(), input.clone())]),
            );
            let inputs = BTreeMap::from([(
                input.clone(),
                user_input("sender", "output", Some(QueuePolicy::Backpressure)),
            )]);
            df.running_nodes
                .insert(receiver.clone(), running_node_with(inputs, None));
            let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
            for _ in 0..NODE_EVENT_CHANNEL_CAPACITY {
                tx.try_send(Timestamped {
                    inner: NodeEvent::Stop,
                    timestamp: clock.new_timestamp(),
                })
                .unwrap();
            }
            df.subscribe_channels.insert(receiver.clone(), tx);
            let signal = Arc::new(crate::local_delivery::DrainSignal::default());
            df.drain_signals.insert(receiver.clone(), signal.clone());

            let ft_stats = FaultToleranceStats::default();
            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            let mut send = async |deferred: &mut Vec<_>| {
                send_output_to_local_receivers(
                    &output_id,
                    &mut df,
                    &metadata,
                    None,
                    &clock,
                    Some(&ft_stats),
                    false,
                    Some(deferred),
                )
                .await
                .unwrap();
            };

            let mut deferred = Vec::new();
            send(&mut deferred).await;
            assert_eq!(deferred.len(), 1, "a live receiver holds the producer");

            signal.gave_up.store(true, atomic::Ordering::Relaxed);
            let mut deferred = Vec::new();
            send(&mut deferred).await;
            assert!(deferred.is_empty(), "a given-up receiver does not");
            assert_eq!(
                ft_stats
                    .lost_backpressure_messages
                    .load(atomic::Ordering::Relaxed),
                1,
                "the message is dropped and counted as lost"
            );
        });

        let levels = capture.levels.lock().unwrap();
        let warns = levels
            .iter()
            .filter(|level| **level == tracing::Level::WARN)
            .count();
        assert_eq!(warns, 1, "one warning for the dropped message: {levels:?}");
    });
}

/// A message to a live receiver with no event stream (the #3201 mode: mid-
/// restart, or failed to re-subscribe) is a counted drop — and a lost one on
/// a backpressure input — so `fail_on_lost_backpressure_messages` sees it.
/// A receiver that finished and dropped its stream on purpose is not.
#[test]
fn missing_event_stream_drops_are_counted_per_message() {
    use dora_message::config::QueuePolicy;
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();
    rt.block_on(async {
        let mut df = test_dataflow();
        let clock = test_clock();
        let sender: NodeId = "sender".to_string().into();
        let output: DataId = "output".to_string().into();
        let input: DataId = "input".to_string().into();
        let receiver: NodeId = "receiver".to_string().into();
        df.mappings.insert(
            OutputId(sender.clone(), output.clone()),
            BTreeSet::from([(receiver.clone(), input.clone())]),
        );
        let inputs = BTreeMap::from([(
            input.clone(),
            user_input("sender", "output", Some(QueuePolicy::Backpressure)),
        )]);
        df.running_nodes
            .insert(receiver.clone(), running_node_with(inputs, None));

        let ft_stats = FaultToleranceStats::default();
        let metadata = metadata::Metadata::new(clock.new_timestamp());
        let output_id = OutputId(sender, output);
        for _ in 0..2 {
            send_output_to_local_receivers(
                &output_id,
                &mut df,
                &metadata,
                None,
                &clock,
                Some(&ft_stats),
                false,
                None,
            )
            .await
            .unwrap();
        }
        assert_eq!(ft_stats.dropped_messages.load(atomic::Ordering::Relaxed), 2);
        assert_eq!(
            ft_stats
                .lost_backpressure_messages
                .load(atomic::Ordering::Relaxed),
            2,
            "every message to the streamless receiver is a lost promise, not just the warned one"
        );

        // Finished normally: not a drop anyone promised against.
        df.dropped_event_streams.insert(receiver.clone());
        send_output_to_local_receivers(
            &output_id,
            &mut df,
            &metadata,
            None,
            &clock,
            Some(&ft_stats),
            false,
            None,
        )
        .await
        .unwrap();
        assert_eq!(ft_stats.dropped_messages.load(atomic::Ordering::Relaxed), 2);
    });
}

/// A dataflow with one `receiver` that has a `queue_policy: backpressure`
/// input per entry of `inputs`, each fed by its own producer
/// `<input>-src/out`, and whose event channel is one slot short of the
/// control-event headroom: a message to it is held, not delivered.
fn full_backpressure_receiver(
    inputs: &[&str],
) -> (
    RunningDataflow,
    NodeId,
    mpsc::Receiver<Timestamped<NodeEvent>>,
    Arc<crate::local_delivery::DrainSignal>,
) {
    use dora_message::config::QueuePolicy;
    let mut df = test_dataflow();
    let clock = test_clock();
    let receiver: NodeId = "receiver".to_string().into();
    let mut configs = BTreeMap::new();
    for input in inputs {
        let input: DataId = input.to_string().into();
        let source = format!("{input}-src");
        df.mappings.insert(
            OutputId(source.clone().into(), "out".to_string().into()),
            BTreeSet::from([(receiver.clone(), input.clone())]),
        );
        df.open_inputs
            .entry(receiver.clone())
            .or_default()
            .insert(input.clone());
        configs.insert(
            input,
            user_input(&source, "out", Some(QueuePolicy::Backpressure)),
        );
    }
    df.running_nodes
        .insert(receiver.clone(), running_node_with(configs, None));
    let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    for _ in 0..NODE_EVENT_CHANNEL_CAPACITY - (CONTROL_EVENT_HEADROOM - 1) {
        tx.try_send(Timestamped {
            inner: NodeEvent::Stop,
            timestamp: clock.new_timestamp(),
        })
        .unwrap();
    }
    df.subscribe_channels.insert(receiver.clone(), tx);
    df.pending_messages
        .insert(receiver.clone(), Arc::new(AtomicU64::new(0)));
    let drained = Arc::new(crate::local_delivery::DrainSignal::default());
    df.drain_signals.insert(receiver.clone(), drained.clone());
    (df, receiver, rx, drained)
}

/// Sends one message on `<input>-src/out` to the full receiver, and runs
/// the delivery that is held for it the way the producer's listener does.
async fn send_held(
    df: &mut RunningDataflow,
    input: &str,
    clock: &HLC,
    ft_stats: &Arc<FaultToleranceStats>,
) -> tokio::task::JoinHandle<()> {
    let mut deferred = Vec::new();
    send_output_to_local_receivers(
        &OutputId(format!("{input}-src").into(), "out".to_string().into()),
        df,
        &metadata::Metadata::new(clock.new_timestamp()),
        None,
        clock,
        Some(ft_stats.as_ref()),
        false,
        Some(&mut deferred),
    )
    .await
    .unwrap();
    assert_eq!(
        deferred.len(),
        1,
        "the message is held for the full receiver"
    );
    let ft_stats = ft_stats.clone();
    let task = tokio::spawn(async move {
        let last_activity = AtomicU64::new(0);
        for delivery in deferred {
            crate::node_communication::deliver_when_room(delivery, &last_activity, &ft_stats).await;
        }
    });
    // Let it find no room and start waiting.
    tokio::task::yield_now().await;
    task
}

/// What the receiver saw besides the filler: inputs and closes, in order.
fn seen(events: &[NodeEvent]) -> Vec<String> {
    events
        .iter()
        .filter_map(|event| match event {
            NodeEvent::Input { id, .. } => Some(format!("Input({id})")),
            NodeEvent::InputClosed { id } => Some(format!("InputClosed({id})")),
            NodeEvent::AllInputsClosed => Some("AllInputsClosed".to_string()),
            _ => None,
        })
        .collect()
}

/// The receiver takes everything out of its channel, and its listener wakes
/// the held deliveries (`Listener::note_drained`); then the held delivery
/// finishes and the receiver takes what it put in.
async fn drain_and_finish(
    rx: &mut mpsc::Receiver<Timestamped<NodeEvent>>,
    drained: &crate::local_delivery::DrainSignal,
    held: tokio::task::JoinHandle<()>,
) -> Vec<NodeEvent> {
    let mut events = drain_events(rx);
    drained.notify.notify_waiters();
    tokio::time::timeout(Duration::from_secs(5), held)
        .await
        .expect("the held delivery finishes once the receiver has room")
        .unwrap();
    events.extend(drain_events(rx));
    events
}

fn lost(ft_stats: &FaultToleranceStats) -> u64 {
    ft_stats
        .lost_backpressure_messages
        .load(atomic::Ordering::Relaxed)
}

/// A producer that exits while one of its messages is held for a full
/// backpressure receiver must not lose that message, and the receiver must
/// not see it after the input's `InputClosed`: the close (and the
/// `AllInputsClosed` behind it) waits until the held message is in
/// (dora-rs/dora#3619).
#[tokio::test]
async fn held_message_lands_before_its_input_closed() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, mut rx, drained) = full_backpressure_receiver(&["a"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;

    // The producer exits: `send_output_closed_events` closes its inputs.
    close_input(&mut df, &receiver, &"a".to_string().into(), &clock);
    assert!(df.open_inputs(&receiver).is_empty());

    let events = drain_and_finish(&mut rx, &drained, held).await;
    assert_eq!(
        seen(&events),
        ["Input(a)", "InputClosed(a)", "AllInputsClosed"]
    );
    assert_eq!(lost(&ft_stats), 0, "nothing promised was lost");
    assert_eq!(
        df.pending_messages[&receiver].load(atomic::Ordering::Relaxed),
        3,
        "the held message and both closes count as pending"
    );
}

/// `AllInputsClosed` must not overtake a close that waits for a held
/// message, even when the input whose close finishes the node had nothing
/// held (dora-rs/dora#3619).
#[tokio::test]
async fn all_inputs_closed_waits_for_a_held_message() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, mut rx, drained) = full_backpressure_receiver(&["a", "b"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;

    close_input(&mut df, &receiver, &"a".to_string().into(), &clock);
    close_input(&mut df, &receiver, &"b".to_string().into(), &clock);

    let events = drain_and_finish(&mut rx, &drained, held).await;
    assert_eq!(
        seen(&events),
        [
            "InputClosed(b)",
            "Input(a)",
            "InputClosed(a)",
            "AllInputsClosed"
        ]
    );
    assert_eq!(lost(&ft_stats), 0);
}

/// An input that is mapped again (`dora node connect`, reload) while its
/// close still waits for a held message is open after all: the close it
/// was waiting to send, and the `AllInputsClosed` behind it, are dropped.
#[tokio::test]
async fn remapping_an_input_cancels_its_waiting_close() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, mut rx, drained) = full_backpressure_receiver(&["a"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let input: DataId = "a".to_string().into();
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;

    close_input(&mut df, &receiver, &input, &clock);
    df.add_mapping(
        "other".to_string().into(),
        "out".to_string().into(),
        receiver.clone(),
        input.clone(),
    );

    let events = drain_and_finish(&mut rx, &drained, held).await;
    assert_eq!(seen(&events), ["Input(a)"]);
    assert!(df.open_inputs(&receiver).contains(&input));
    assert_eq!(lost(&ft_stats), 0);
}

/// A receiver that frees no room for the stall limit still loses the held
/// message (the documented give-up, counted), and its waiting close goes out
/// then instead of never.
#[tokio::test(start_paused = true)]
async fn waiting_close_goes_out_when_the_held_delivery_gives_up() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, mut rx, _drained) = full_backpressure_receiver(&["a"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;
    let channel = df.subscribe_channels[&receiver].clone();
    let room = || channel.capacity();
    let before = room();

    close_input(&mut df, &receiver, &"a".to_string().into(), &clock);
    assert_eq!(room(), before, "the close waits for the held message");

    held.await.unwrap();
    assert_eq!(lost(&ft_stats), 1, "the stall limit's drop is counted");
    assert_eq!(
        seen(&drain_events(&mut rx)),
        ["InputClosed(a)", "AllInputsClosed"]
    );
}

/// The finish drain clock starts when `AllInputsClosed` is sent, not when
/// the daemon loop decides it: the event can wait behind a held message for
/// up to a stall limit per delivery queued ahead of it, possibly for another
/// receiver, and the straggler watchdog must not count that against this one
/// (dora-rs/dora#3623 review).
#[tokio::test]
async fn drain_clock_starts_when_all_inputs_closed_is_sent() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, mut rx, drained) = full_backpressure_receiver(&["a"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;

    close_input(&mut df, &receiver, &"a".to_string().into(), &clock);
    assert!(df.all_inputs_closed_at.contains_key(&receiver));
    assert_eq!(
        df.drained_for(&receiver),
        None,
        "not drained while AllInputsClosed waits"
    );
    // However long the receiver has been silent, the straggler watchdog
    // leaves it alone: it cannot act on a close it has not been sent.
    df.connected_nodes.insert(receiver.clone());
    df.data_inputs
        .entry(receiver.clone())
        .or_default()
        .insert("a".to_string().into());
    let an_hour_later = crate::node_communication::current_millis() + 3_600_000;
    assert!(
        df.finish_stragglers(Duration::from_millis(1), an_hour_later)
            .is_empty(),
        "a receiver whose AllInputsClosed waits is not escalated"
    );

    let waited = Duration::from_millis(200);
    std::thread::sleep(waited);
    let events = drain_and_finish(&mut rx, &drained, held).await;
    assert_eq!(
        seen(&events),
        ["Input(a)", "InputClosed(a)", "AllInputsClosed"]
    );
    let drained_for = df
        .drained_for(&receiver)
        .expect("drained once AllInputsClosed is sent");
    assert!(
        drained_for < waited,
        "the clock starts at the send, not the decision: {drained_for:?}"
    );
}

/// A receiver whose event channel closes while a close waits for a held
/// message (it crashed, or is being torn down) ends the wait at once: the
/// held message is lost to the closed channel like any other, and nothing
/// hangs on the close. The listener's own teardown is covered by
/// `node_communication::tests::listener_teardown_ends_held_deliveries`.
#[tokio::test]
async fn closed_receiver_ends_a_waiting_close() {
    let _log = tracing::subscriber::set_default(LevelCapture::new());
    let (mut df, receiver, rx, drained) = full_backpressure_receiver(&["a"]);
    let clock = test_clock();
    let ft_stats = Arc::new(FaultToleranceStats::default());
    let held = send_held(&mut df, "a", &clock, &ft_stats).await;

    close_input(&mut df, &receiver, &"a".to_string().into(), &clock);
    // As the receiver's listener does on teardown.
    drop(rx);
    drained.notify.notify_waiters();

    tokio::time::timeout(Duration::from_secs(5), held)
        .await
        .expect("the held delivery sees the channel closed")
        .unwrap();
    assert_eq!(lost(&ft_stats), 1);
}

/// The circuit breaker does not break an input while a message for it is
/// held for the receiver's full channel: the break's `InputClosed` could land
/// ahead of that message, and the producer is alive anyway. Once the held
/// delivery is done, the timeout fires as usual (dora-rs/dora#3623 review).
#[test]
fn input_timeout_waits_for_a_held_delivery() {
    let mut df = test_dataflow();
    let node: NodeId = "node".to_string().into();
    let input: DataId = "input".to_string().into();
    df.input_deadlines.insert(
        (node.clone(), input.clone()),
        InputDeadline {
            timeout: Duration::from_millis(1),
            last_received: Some(Instant::now() - Duration::from_secs(10)),
        },
    );
    let drained = Arc::new(crate::local_delivery::DrainSignal::default());
    df.drain_signals.insert(node.clone(), drained.clone());

    let held = drained.hold(&input);
    assert!(
        df.timed_out_inputs().is_empty(),
        "an input with a held message must not be broken"
    );

    drop(held);
    assert_eq!(
        df.timed_out_inputs(),
        vec![(node, input, Duration::from_millis(1))]
    );
}

/// A receiver whose event channel is still registered but closed (its
/// listener died without `EventStreamDropped`, which would have unregistered
/// it first) loses the message that finds it closed. That message is a
/// counted drop like the ones after it, so `fail_on_lost_backpressure_messages`
/// sees it even when it is the last one on the edge (dora-rs/dora#3620).
#[test]
fn closed_event_channel_drop_is_counted() {
    use dora_message::config::QueuePolicy;
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();
    rt.block_on(async {
        let mut df = test_dataflow();
        let clock = test_clock();
        let sender: NodeId = "sender".to_string().into();
        let output: DataId = "output".to_string().into();
        let input: DataId = "input".to_string().into();
        let receiver: NodeId = "receiver".to_string().into();
        df.mappings.insert(
            OutputId(sender.clone(), output.clone()),
            BTreeSet::from([(receiver.clone(), input.clone())]),
        );
        let inputs = BTreeMap::from([(
            input.clone(),
            user_input("sender", "output", Some(QueuePolicy::Backpressure)),
        )]);
        df.running_nodes
            .insert(receiver.clone(), running_node_with(inputs, None));
        let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
        df.subscribe_channels.insert(receiver.clone(), tx);
        drop(rx);

        let ft_stats = FaultToleranceStats::default();
        let metadata = metadata::Metadata::new(clock.new_timestamp());
        let output_id = OutputId(sender, output);
        send_output_to_local_receivers(
            &output_id,
            &mut df,
            &metadata,
            None,
            &clock,
            Some(&ft_stats),
            false,
            None,
        )
        .await
        .unwrap();
        assert!(
            !df.subscribe_channels.contains_key(&receiver),
            "the closed channel is unregistered"
        );
        assert_eq!(ft_stats.dropped_messages.load(atomic::Ordering::Relaxed), 1);
        assert_eq!(
            ft_stats
                .lost_backpressure_messages
                .load(atomic::Ordering::Relaxed),
            1,
            "the message that found the channel closed is a lost promise"
        );
    });
}

/// A receiver recorded in `mappings` but missing from
/// `subscribe_channels` gets routed to *nothing*: `send_output_to_local_receivers`
/// cannot deliver, and the producer's send still "succeeds". The missing
/// listener must therefore be made visible, exactly once per edge, instead
/// of silently starving the consumer (dora-rs/dora#3201).
#[test]
fn receiver_missing_channel_is_skipped_with_once_per_edge_warning() {
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let receiver: NodeId = "receiver".to_string().into();
            let input: DataId = "input".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([(receiver.clone(), input.clone())]),
            );
            // The receiver is still a live node (in `running_nodes`) but
            // its event stream is gone. This is the #3201 case: a mapped,
            // running consumer that cannot be reached.
            df.running_nodes
                .insert(receiver.clone(), test_running_node());
            // Deliberately no `subscribe_channels` entry: the receiver's
            // event stream is gone (dropped or closed).

            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();
            // And again: the *second* drop of the same edge must not warn.
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();

            let levels = capture.levels.lock().unwrap();
            let warns = levels
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 1,
                "the orphaned edge must warn exactly once, got {levels:?}"
            );
        });
    });
}

/// One starved consumer must not take the whole fan-out down: a sibling
/// receiver with a live channel still gets its message while the orphaned
/// one is warned about exactly once.
#[test]
fn healthy_receiver_still_receives_when_peer_channel_is_missing() {
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    let delivered = tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let healthy: NodeId = "healthy".to_string().into();
            let orphaned: NodeId = "orphaned".to_string().into();
            let input: DataId = "input".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([
                    (healthy.clone(), input.clone()),
                    (orphaned.clone(), input.clone()),
                ]),
            );

            let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
            df.subscribe_channels.insert(healthy.clone(), tx);
            // The starved sibling is still a live node whose stream is
            // gone — the #3201 case.
            df.running_nodes
                .insert(orphaned.clone(), test_running_node());

            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();

            let events = drain_events(&mut rx);
            let levels = capture.levels.lock().unwrap();
            let warns = levels
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 1,
                "the orphaned sibling must warn once while the healthy \
                     receiver is served, got {levels:?}"
            );
            events
        })
    });

    assert_eq!(delivered.len(), 1, "healthy receiver must be served once");
    assert!(matches_event(&delivered[0], "Input"));
}

/// A consumer that finished (or was stopped) normally leaves its
/// receiver-edge mapping behind until the dataflow tears down, so an
/// upstream that keeps sending still reaches the no-channel branch. That
/// is an expected dead edge, not #3201 symptomatology — it must NOT WARN.
#[test]
fn finished_receiver_does_not_warn() {
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let finished: NodeId = "finished".to_string().into();
            let input: DataId = "input".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([(finished.clone(), input.clone())]),
            );
            // Deliberately no `subscribe_channels` entry and NO
            // `running_nodes` entry: `handle_node_stop_inner` removed the
            // node but left its receiver-edge mapping in place.

            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();

            let levels = capture.levels.lock().unwrap();
            let warns = levels
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 0,
                "a finished (no longer running) receiver must not WARN, got {levels:?}"
            );
        });
    });
}

/// A consumer that finished normally sends `EventStreamDropped`, which removes
/// its `subscribe_channels` entry but leaves it in `running_nodes` until its
/// process exit is observed. In that window an upstream still producing to it
/// must NOT WARN — it is a deliberate drop, not the silent-routing-loss of
/// #3201. This is the gap `finished_receiver_does_not_warn` misses: there the
/// node is already out of `running_nodes`, so it never exercises the
/// still-running window (dora-rs/dora#3556).
#[test]
fn finished_but_still_running_receiver_does_not_warn() {
    let capture = LevelCapture::new();
    let rt = tokio::runtime::Builder::new_current_thread()
        .build()
        .unwrap();

    tracing::subscriber::with_default(capture.clone(), || {
        rt.block_on(async {
            let mut df = test_dataflow();
            let clock = test_clock();
            let sender: NodeId = "sender".to_string().into();
            let output: DataId = "output".to_string().into();
            let finished: NodeId = "finished".to_string().into();
            let input: DataId = "input".to_string().into();

            df.mappings.insert(
                OutputId(sender.clone(), output.clone()),
                BTreeSet::from([(finished.clone(), input.clone())]),
            );
            // The node is still a live process (in `running_nodes`) and had an
            // event stream, then dropped it. Drive the real bookkeeping the
            // `EventStreamDropped` handler runs so this test covers that path
            // rather than reproducing its effect by hand.
            df.running_nodes
                .insert(finished.clone(), test_running_node());
            let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
            df.subscribe_channels.insert(finished.clone(), tx);
            let drained = Arc::new(crate::local_delivery::DrainSignal::default());
            df.drain_signals.insert(finished.clone(), drained.clone());
            df.mark_event_stream_dropped(&finished);
            assert!(
                !df.subscribe_channels.contains_key(&finished)
                    && df.dropped_event_streams.contains(&finished),
                "mark_event_stream_dropped must drop the channel and set the marker"
            );
            // The drain signal the node subscribed with is the one a held
            // delivery reads: a close after this is not a lost message.
            assert!(
                drained
                    .stream_dropped
                    .load(std::sync::atomic::Ordering::Acquire),
                "mark_event_stream_dropped must mark the subscribed drain signal"
            );

            let metadata = metadata::Metadata::new(clock.new_timestamp());
            let output_id = OutputId(sender, output);
            send_output_to_local_receivers(
                &output_id, &mut df, &metadata, None, &clock, None, false, None,
            )
            .await
            .unwrap();

            let levels = capture.levels.lock().unwrap();
            let warns = levels
                .iter()
                .filter(|level| **level == tracing::Level::WARN)
                .count();
            assert_eq!(
                warns, 0,
                "a consumer that dropped its stream but is still running must \
                 not WARN, got {levels:?}"
            );
        });
    });
}

// -- Test 8: Full circuit breaker cycle: open -> break -> recover --

#[tokio::test]
async fn full_circuit_breaker_cycle() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let sender: NodeId = "sender".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let output: DataId = "output".to_string().into();
    let input: DataId = "input".to_string().into();

    // Setup: receiver has one open input with timeout
    df.open_inputs
        .entry(receiver.clone())
        .or_default()
        .insert(input.clone());
    let timeout = Duration::from_secs(5);
    df.input_deadlines.insert(
        (receiver.clone(), input.clone()),
        InputDeadline {
            timeout,
            last_received: Some(Instant::now()),
        },
    );

    // Setup mapping
    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));

    let running = test_running_node();
    let disable_restart = running.disable_restart.clone();
    df.running_nodes.insert(receiver.clone(), running);

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(receiver.clone(), tx);

    // Step 1: Simulate timeout — insert into broken_inputs then break
    df.broken_inputs
        .insert((receiver.clone(), input.clone()), timeout);
    break_input(&mut df, &receiver, &input, &clock);
    df.input_deadlines
        .remove(&(receiver.clone(), input.clone()));

    // Verify broken state
    assert!(!df.open_inputs(&receiver).contains(&input));
    assert!(
        df.broken_inputs
            .contains_key(&(receiver.clone(), input.clone()))
    );
    assert!(!disable_restart.load(atomic::Ordering::Acquire)); // deferred

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    assert!(matches_event(&events[0], "InputClosed"));

    // Step 2: Upstream sends data again — recovery
    let metadata = metadata::Metadata::new(clock.new_timestamp());

    let output_id = OutputId(sender, output);
    let result = send_output_to_local_receivers(
        &output_id, &mut df, &metadata, None, &clock, None, false, None,
    )
    .await;
    assert!(result.is_ok());

    // Verify recovered state
    assert!(df.open_inputs(&receiver).contains(&input));
    assert!(
        !df.broken_inputs
            .contains_key(&(receiver.clone(), input.clone()))
    );
    assert!(
        df.input_deadlines
            .contains_key(&(receiver.clone(), input.clone()))
    );
    assert!(!disable_restart.load(atomic::Ordering::Acquire));

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 2);
    assert!(matches_event(&events[0], "Input"));
    assert!(matches_event(&events[1], "InputRecovered"));
}

// -- Regression test for #2021: `OutputSent` must not refresh an
//    input deadline when the receiver has fallen behind. --

/// Since #1787 data is published directly over zenoh, so the daemon's
/// `OutputSent` notification is not a delivery confirmation. A slow
/// consumer whose event channel is saturated drops the zenoh payloads,
/// so its `input_timeout` deadline must be allowed to expire instead of
/// being refreshed on every `OutputSent`.
#[test]
fn output_sent_does_not_refresh_deadline_for_backpressured_receiver() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let sender: NodeId = "sender".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let output: DataId = "output".to_string().into();
    let input: DataId = "input".to_string().into();

    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));

    // Armed deadline that has already exceeded its timeout.
    let timeout = Duration::from_millis(10);
    let stale = Instant::now() - Duration::from_secs(60);
    df.input_deadlines.insert(
        (receiver.clone(), input.clone()),
        InputDeadline {
            timeout,
            last_received: Some(stale),
        },
    );

    // Saturate the receiver's channel so it has no headroom left —
    // a proxy for "the node is dropping zenoh inputs".
    let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    for _ in 0..NODE_EVENT_CHANNEL_CAPACITY {
        tx.try_send(Timestamped {
            inner: NodeEvent::AllInputsClosed,
            timestamp: clock.new_timestamp(),
        })
        .unwrap();
    }
    df.subscribe_channels.insert(receiver.clone(), tx);

    note_output_sent_to_local_receivers(sender, output, &mut df, &clock, None);

    // The deadline must NOT have been refreshed, so it still times out.
    let deadline = &df.input_deadlines[&(receiver.clone(), input.clone())];
    assert_eq!(
        deadline.last_received,
        Some(stale),
        "OutputSent must not refresh the deadline when the receiver is backpressured"
    );
    assert!(
        deadline.is_timed_out(),
        "input_timeout watchdog must still be able to fire for a slow consumer (#2021)"
    );
}

/// Counterpart to the above: a receiver that is keeping up (channel has
/// headroom) still has its deadline refreshed on `OutputSent`.
#[test]
fn output_sent_refreshes_deadline_when_receiver_keeps_up() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let sender: NodeId = "sender".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let output: DataId = "output".to_string().into();
    let input: DataId = "input".to_string().into();

    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));

    let timeout = Duration::from_secs(5);
    let stale = Instant::now() - Duration::from_secs(60);
    df.input_deadlines.insert(
        (receiver.clone(), input.clone()),
        InputDeadline {
            timeout,
            last_received: Some(stale),
        },
    );

    // Empty channel: full headroom available.
    let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(receiver.clone(), tx);

    note_output_sent_to_local_receivers(sender, output, &mut df, &clock, None);

    let deadline = &df.input_deadlines[&(receiver.clone(), input.clone())];
    assert!(
        deadline.last_received.is_some_and(|t| t > stale),
        "OutputSent must refresh the deadline when the receiver is keeping up"
    );
    assert!(!deadline.is_timed_out());
}

/// A receiver with no daemon-side channel at all (e.g. after
/// `EventStreamDropped`) is not draining inputs, so `OutputSent` must
/// not refresh its deadline either — otherwise a sender's continued
/// output would keep a disconnected receiver's deadline alive forever.
#[test]
fn output_sent_does_not_refresh_deadline_for_receiver_without_channel() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let sender: NodeId = "sender".to_string().into();
    let receiver: NodeId = "receiver".to_string().into();
    let output: DataId = "output".to_string().into();
    let input: DataId = "input".to_string().into();

    df.mappings
        .entry(OutputId(sender.clone(), output.clone()))
        .or_default()
        .insert((receiver.clone(), input.clone()));

    // Armed deadline that has already exceeded its timeout.
    let timeout = Duration::from_millis(10);
    let stale = Instant::now() - Duration::from_secs(60);
    df.input_deadlines.insert(
        (receiver.clone(), input.clone()),
        InputDeadline {
            timeout,
            last_received: Some(stale),
        },
    );

    // No `subscribe_channels` entry for the receiver — it has dropped
    // its event stream.
    assert!(!df.subscribe_channels.contains_key(&receiver));

    note_output_sent_to_local_receivers(sender, output, &mut df, &clock, None);

    let deadline = &df.input_deadlines[&(receiver.clone(), input.clone())];
    assert_eq!(
        deadline.last_received,
        Some(stale),
        "OutputSent must not refresh the deadline when the receiver has no channel"
    );
    assert!(
        deadline.is_timed_out(),
        "input_timeout watchdog must still fire for a disconnected receiver (#2021)"
    );
}

// -- Test: send_with_timestamp delivers ParamUpdate to subscribed node --

#[test]
fn param_update_delivered_to_node() {
    let _df = test_dataflow();
    let clock = test_clock();
    let _node_id: NodeId = "node_a".to_string().into();

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);

    // Simulate sending a ParamUpdate
    let result = send_with_timestamp(
        &tx,
        NodeEvent::ParamUpdate {
            key: "threshold".into(),
            value_json: serde_json::to_vec(&serde_json::json!(42)).unwrap(),
        },
        &clock,
    );
    assert!(result.is_ok());

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    match &events[0] {
        NodeEvent::ParamUpdate { key, value_json } => {
            assert_eq!(key, "threshold");
            let value: serde_json::Value = serde_json::from_slice(value_json).unwrap();
            assert_eq!(value, serde_json::json!(42));
        }
        other => panic!("expected ParamUpdate, got {other:?}"),
    }
}

#[test]
fn param_update_fails_on_closed_channel() {
    let clock = test_clock();
    let (tx, rx) = mpsc::channel::<Timestamped<NodeEvent>>(NODE_EVENT_CHANNEL_CAPACITY);
    drop(rx); // close the receiver

    let result = send_with_timestamp(
        &tx,
        NodeEvent::ParamUpdate {
            key: "rate".into(),
            value_json: serde_json::to_vec(&serde_json::json!(10)).unwrap(),
        },
        &clock,
    );
    assert!(result.is_err());
}

#[test]
fn strict_param_update_fails_when_node_not_connected() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_id: NodeId = "node_missing".to_string().into();

    let err = deliver_param_update_strict(
        &mut df,
        &node_id,
        "threshold".into(),
        serde_json::json!(1),
        &clock,
    )
    .expect_err("strict delivery should fail when node channel is missing");
    assert!(err.to_string().contains("not connected"));
}

#[test]
fn param_delete_delivered_to_node() {
    let clock = test_clock();
    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);

    let result = send_with_timestamp(
        &tx,
        NodeEvent::ParamDeleted {
            key: "threshold".into(),
        },
        &clock,
    );
    assert!(result.is_ok());

    let events = drain_events(&mut rx);
    assert_eq!(events.len(), 1);
    match &events[0] {
        NodeEvent::ParamDeleted { key } => {
            assert_eq!(key, "threshold");
        }
        other => panic!("expected ParamDeleted, got {other:?}"),
    }
}

#[test]
fn param_delete_fails_on_closed_channel() {
    let clock = test_clock();
    let (tx, rx) = mpsc::channel::<Timestamped<NodeEvent>>(NODE_EVENT_CHANNEL_CAPACITY);
    drop(rx); // close the receiver

    let result = send_with_timestamp(&tx, NodeEvent::ParamDeleted { key: "rate".into() }, &clock);
    assert!(result.is_err());
}

#[test]
fn state_catch_up_stops_at_first_full_channel_and_returns_applied_prefix() {
    let clock = test_clock();
    let mut dataflow = test_dataflow();
    let node_a: NodeId = "node_a".to_string().into();
    let node_b: NodeId = "node_b".to_string().into();

    let (tx_a, mut rx_a) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    let (tx_b, _rx_b) = mpsc::channel::<Timestamped<NodeEvent>>(1);
    tx_b.try_send(Timestamped {
        inner: NodeEvent::Stop,
        timestamp: clock.new_timestamp(),
    })
    .expect("prefill node_b channel");

    dataflow.subscribe_channels.insert(node_a.clone(), tx_a);
    dataflow.subscribe_channels.insert(node_b.clone(), tx_b);

    let applied_through = apply_state_catch_up_entries(
        &mut dataflow,
        &[
            StateCatchUpEntry {
                sequence: 1,
                operation: StateCatchUpOperation::SetParam {
                    node_id: node_a.clone(),
                    key: "threshold".into(),
                    value: serde_json::json!(42),
                },
            },
            StateCatchUpEntry {
                sequence: 2,
                operation: StateCatchUpOperation::DeleteParam {
                    node_id: node_b,
                    key: "threshold".into(),
                },
            },
        ],
        &clock,
    );

    assert_eq!(applied_through, 1);

    let events = drain_events(&mut rx_a);
    assert_eq!(events.len(), 1);
    match &events[0] {
        NodeEvent::ParamUpdate { key, value_json } => {
            assert_eq!(key, "threshold");
            let value: serde_json::Value = serde_json::from_slice(value_json).unwrap();
            assert_eq!(value, serde_json::json!(42));
        }
        other => panic!("expected ParamUpdate, got {other:?}"),
    }
}

#[test]
fn state_catch_up_returns_zero_when_first_entry_cannot_be_delivered() {
    let clock = test_clock();
    let mut dataflow = test_dataflow();
    let node_id: NodeId = "node_a".to_string().into();

    let applied_through = apply_state_catch_up_entries(
        &mut dataflow,
        &[StateCatchUpEntry {
            sequence: 7,
            operation: StateCatchUpOperation::SetParam {
                node_id,
                key: "threshold".into(),
                value: serde_json::json!(42),
            },
        }],
        &clock,
    );

    assert_eq!(applied_through, 0);
}

#[test]
fn strict_param_delete_fails_when_channel_full() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let node_id: NodeId = "node_a".to_string().into();
    let (tx, _rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(node_id.clone(), tx.clone());

    // Saturate channel so strict delivery observes a dropped send.
    for _ in 0..NODE_EVENT_CHANNEL_CAPACITY {
        let sent = send_with_timestamp(
            &tx,
            NodeEvent::ParamDeleted {
                key: "prefill".into(),
            },
            &clock,
        )
        .unwrap();
        assert!(sent);
    }

    let err = deliver_param_delete_strict(&mut df, &node_id, "threshold".into(), &clock)
        .expect_err("strict delivery should fail when node channel is full");
    assert!(err.to_string().contains("channel full"));
}

#[test]
fn reconnect_window_retries_then_exits() {
    let window = Duration::from_secs(30);
    let mut deadline = None;

    // First failed reconnect: starts the window, must not exit yet. This
    // is the regression from dora-rs/dora#1998 where a fast TCP refusal
    // (coordinator briefly restarting) exited the daemon immediately.
    let t0 = Instant::now();
    assert!(!reconnect_window_elapsed(t0, &mut deadline, window));
    assert_eq!(deadline, Some(t0 + window));

    // Subsequent failures inside the window keep retrying without
    // resetting the deadline.
    assert!(!reconnect_window_elapsed(
        t0 + Duration::from_secs(5),
        &mut deadline,
        window
    ));
    assert!(!reconnect_window_elapsed(
        t0 + Duration::from_secs(29),
        &mut deadline,
        window
    ));
    assert_eq!(deadline, Some(t0 + window));

    // Once the window has elapsed, the daemon gives up and exits so a
    // permanently-gone coordinator doesn't leave an orphan (#1996).
    assert!(reconnect_window_elapsed(t0 + window, &mut deadline, window));
    assert!(reconnect_window_elapsed(
        t0 + Duration::from_secs(31),
        &mut deadline,
        window
    ));
}

#[test]
fn reconnect_window_resets_after_successful_connect() {
    let window = Duration::from_secs(30);
    let mut deadline = None;

    let t0 = Instant::now();
    assert!(!reconnect_window_elapsed(t0, &mut deadline, window));

    // A successful reconnect clears the deadline (the loop sets
    // `reconnect_deadline = None`), so a later outage gets a full fresh
    // window rather than inheriting the old, possibly-elapsed deadline.
    deadline = None;
    let t1 = t0 + Duration::from_secs(100);
    assert!(!reconnect_window_elapsed(t1, &mut deadline, window));
    assert_eq!(deadline, Some(t1 + window));
    assert!(!reconnect_window_elapsed(
        t1 + Duration::from_secs(29),
        &mut deadline,
        window
    ));
}

// -- dora#3177: extension entries of removed/replaced nodes --

fn ext_key(key: &str) -> ExtensionKey {
    ExtensionKey {
        dataflow_id: Uuid::nil().to_string(),
        namespace: "dora-tensor-pool".into(),
        key: key.into(),
    }
}

/// The daemon-side half of reclamation, which `extension_table.rs`
/// cannot cover: the drop notification actually reaches the reader's
/// subscribe channel, so it can release what it derived from the value.
/// Every reclaim call site — `RemoveNode`, `ReplaceNode`, and both exit
/// paths — goes through this.
#[test]
fn reclaim_drops_owned_entries_and_notifies_readers() {
    let mut df = test_dataflow();
    let clock = test_clock();
    let owner: NodeId = "owner".to_string().into();
    let reader: NodeId = "reader".to_string().into();

    let mut extensions = ExtensionTable::new();
    extensions
        .store(ext_key("pool_owner_1"), b"descriptor".to_vec(), &owner)
        .unwrap();
    extensions.load(&ext_key("pool_owner_1"), &reader).unwrap();

    let (tx, mut rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    df.subscribe_channels.insert(reader.clone(), tx);

    reclaim_extensions_of_exited_node(&mut extensions, Some(&df), Uuid::nil(), &owner, &clock);

    assert_eq!(extensions.len(), 0, "the owner's entry must be gone");
    let events = drain_events(&mut rx);
    assert!(
        matches!(
            events.as_slice(),
            [NodeEvent::ExtensionDropped { namespace, key }]
                if namespace == "dora-tensor-pool" && key == "pool_owner_1"
        ),
        "reader must be notified exactly once: {events:?}"
    );
}

// -- Reload delivery errors (PR #3215, reload-only scope) -------------------
//
// The `Reload` control request (sent by `dora start --hot-reload`'s file
// watcher) used to report success whatever happened to the event: a full
// per-node channel dropped it, a closed one was pruned, and a local node
// without a subscription was skipped. The coordinator turns a
// `ReloadResult(Err)` into a visible CLI failure, so these tests drive the
// real `Daemon::send_reload` and pin the error text.

/// A dataflow with one subscribed local node `node`, plus its event receiver.
fn reload_dataflow_with_subscribed_node() -> (
    RunningDataflow,
    NodeId,
    mpsc::Receiver<Timestamped<NodeEvent>>,
) {
    let mut dataflow = test_dataflow();
    let node_id = NodeId::from("node".to_string());
    let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
    dataflow.subscribe_channels.insert(node_id.clone(), tx);
    dataflow
        .pending_messages
        .insert(node_id.clone(), Arc::new(AtomicU64::new(0)));
    dataflow
        .running_nodes
        .insert(node_id.clone(), test_running_node());
    (dataflow, node_id, rx)
}

/// A live local subscription must still receive the `Reload` event, and the
/// delivery must be counted as pending so the listener's decrement balances.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_to_a_live_local_node_is_delivered_and_counted() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let (dataflow, node_id, mut rx) = reload_dataflow_with_subscribed_node();
    let dataflow_id = dataflow.id;
    daemon.running.insert(dataflow_id, dataflow);

    let operator_id = Some(OperatorId::from("op".to_string()));
    daemon
        .send_reload(dataflow_id, node_id.clone(), operator_id.clone())
        .await
        .expect("a live local subscription must accept the reload");

    let events = drain_events(&mut rx);
    assert!(
        matches!(
            events.as_slice(),
            [NodeEvent::Reload { operator_id: got }] if *got == operator_id
        ),
        "the node must receive exactly one Reload event: {events:?}"
    );
    let pending =
        daemon.running[&dataflow_id].pending_messages[&node_id].load(atomic::Ordering::Relaxed);
    assert_eq!(pending, 1, "a delivered reload must be counted as pending");
}

/// A full per-node channel drops the event. The caller must learn about it
/// instead of getting a success reply for a reload the node never saw.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_to_a_full_local_channel_reports_an_error() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let (dataflow, node_id, mut rx) = reload_dataflow_with_subscribed_node();
    let dataflow_id = dataflow.id;

    // Fill the channel to capacity without draining it.
    let filler = || Timestamped {
        inner: NodeEvent::Stop,
        timestamp: clock.new_timestamp(),
    };
    let mut queued = 0;
    while dataflow.subscribe_channels[&node_id]
        .try_send(filler())
        .is_ok()
    {
        queued += 1;
    }
    assert_eq!(queued, NODE_EVENT_CHANNEL_CAPACITY);
    daemon.running.insert(dataflow_id, dataflow);

    let err = daemon
        .send_reload(dataflow_id, node_id.clone(), None)
        .await
        .expect_err("a dropped reload must not be reported as success");
    let message = format!("{err:#}");
    assert!(
        message.contains("full"),
        "the error must say the channel was full: {message}"
    );
    assert!(
        message.contains(&node_id.to_string()),
        "the error must name the node: {message}"
    );

    // The subscription itself is still valid: only the event was dropped.
    assert!(
        daemon.running[&dataflow_id]
            .subscribe_channels
            .contains_key(&node_id),
        "a full channel must not be pruned"
    );
    let pending =
        daemon.running[&dataflow_id].pending_messages[&node_id].load(atomic::Ordering::Relaxed);
    assert_eq!(
        pending, 0,
        "a dropped reload must not be counted as pending"
    );
    assert_eq!(
        drain_events(&mut rx).len(),
        queued,
        "the dropped reload must not have been queued behind the fillers"
    );
}

/// A closed channel (the node's event stream is gone) must be reported, and
/// the dead entry must still be cleaned up so later sends do not retry it.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_to_a_closed_local_channel_reports_an_error_and_prunes_it() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let (dataflow, node_id, rx) = reload_dataflow_with_subscribed_node();
    let dataflow_id = dataflow.id;
    drop(rx);
    daemon.running.insert(dataflow_id, dataflow);

    let err = daemon
        .send_reload(dataflow_id, node_id.clone(), None)
        .await
        .expect_err("a closed channel must not be reported as success");
    let message = format!("{err:#}");
    assert!(
        message.contains("closed"),
        "the error must say the channel was closed: {message}"
    );
    assert!(
        message.contains(&node_id.to_string()),
        "the error must name the node: {message}"
    );
    assert!(
        !daemon.running[&dataflow_id]
            .subscribe_channels
            .contains_key(&node_id),
        "the dead channel must still be pruned"
    );
}

/// A node this daemon hosts but that has not subscribed yet (still starting
/// up, or it dropped its event stream) cannot receive the reload.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_to_a_local_node_without_a_subscription_explains_why() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let mut dataflow = test_dataflow();
    let dataflow_id = dataflow.id;
    let node_id = NodeId::from("node".to_string());
    // Hosted here, but no `subscribe_channels` entry.
    dataflow
        .running_nodes
        .insert(node_id.clone(), test_running_node());
    daemon.running.insert(dataflow_id, dataflow);

    let err = daemon
        .send_reload(dataflow_id, node_id.clone(), None)
        .await
        .expect_err("an unsubscribed local node cannot receive the reload");
    let message = format!("{err:#}");
    assert!(
        message.contains(&node_id.to_string()),
        "the error must name the node: {message}"
    );
    assert!(
        message.contains("not connected") || message.contains("not subscribed"),
        "the error must explain that the node has no subscription: {message}"
    );
}

/// A node that runs on another daemon is not this daemon's to reload: the
/// coordinator fans the request out, and the hosting daemon answers for it.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_for_a_node_hosted_elsewhere_is_not_an_error() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let mut dataflow = test_dataflow();
    let dataflow_id = dataflow.id;
    let remote_node = NodeId::from("remote".to_string());
    // The node exists in the graph (it feeds a local consumer) but is not in
    // `running_nodes`: it is spawned by another daemon.
    dataflow.add_mapping(
        remote_node.clone(),
        DataId::from("out".to_string()),
        NodeId::from("local".to_string()),
        DataId::from("in".to_string()),
    );
    daemon.running.insert(dataflow_id, dataflow);

    daemon
        .send_reload(dataflow_id, remote_node, None)
        .await
        .expect("a node hosted on another daemon is not this daemon's to reload");
}

/// An unknown dataflow is still an error, and the message keeps naming it.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn reload_for_an_unknown_dataflow_still_errors() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;
    let dataflow_id = Uuid::new_v4();

    let err = daemon
        .send_reload(dataflow_id, NodeId::from("node".to_string()), None)
        .await
        .expect_err("an unknown dataflow must be reported");
    let message = format!("{err:#}");
    assert!(
        message.contains(&dataflow_id.to_string()),
        "the error must name the dataflow: {message}"
    );
}

/// An `OutputClosed` for a remote consumer must survive a full inter-daemon
/// publish queue. Nothing re-sends it, so dropping it like a data message
/// left the remote consumer's input open until `dora stop`.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn output_closed_waits_for_a_full_publish_queue() {
    let (coordinator_sender, _coordinator_rx) = coordinator::CoordinatorSender::for_test();
    let clock = Arc::new(HLC::default());
    let mut daemon = daemon_reporting_to(coordinator_sender, clock.clone()).await;

    // A one-slot queue that nothing drains, already full.
    let (publish_tx, mut publish_rx) = mpsc::channel(1);
    daemon.zenoh_publish_tx = publish_tx;
    let dataflow_id = Uuid::new_v4();
    let node_id = NodeId::from("producer".to_string());
    let output_id = OutputId(node_id.clone(), DataId::from("out".to_string()));
    let mut dataflow = test_dataflow();
    dataflow.open_external_mappings.insert(output_id.clone());
    daemon.running.insert(dataflow_id, dataflow);
    daemon
        .send_to_remote_receivers(
            dataflow_id,
            &output_id,
            b"filler".to_vec(),
            crate::node_events::RemoteDelivery::BestEffort,
        )
        .await
        .unwrap();

    daemon
        .send_output_closed_events(dataflow_id, node_id, vec![output_id.1.clone()])
        .await
        .unwrap();
    assert_eq!(
        daemon
            .ft_stats
            .dropped_messages
            .load(atomic::Ordering::Relaxed),
        0,
        "a control event is not a dropped data message"
    );

    let filler = publish_rx.recv().await.unwrap();
    assert_eq!(filler.serialized, b"filler");
    let closed = tokio::time::timeout(Duration::from_secs(5), publish_rx.recv())
        .await
        .expect("OutputClosed must be queued once a slot frees")
        .unwrap();
    let event = Timestamped::<InterDaemonEvent>::deserialize_inter_daemon_event(&closed.serialized)
        .unwrap();
    assert!(
        matches!(event.inner, InterDaemonEvent::OutputClosed { output_id: ref o, .. } if *o == output_id.1),
        "unexpected event"
    );
}

/// Dynamic nodes receive only their own `config:` block as YAML text in
/// `DynamicNodeConfigReplyV2` (`NodeConfigV2::user_config`), so YAML-native
/// constructs (`.inf`, `.nan`, tags, numeric keys) survive the JSON handshake
/// untouched.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn dynamic_node_handshake_delivers_per_node_user_config_yaml() {
    use crate::local_listener::DynamicNodeEventWrapper;
    use dora_message::descriptor::NodeUserConfig;
    use dora_message::dynamic_node::DynamicNodeConfigReplyV2;
    use dora_message::node_to_daemon::DynamicNodeEvent;

    let (sender, _sent) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(sender, Arc::new(HLC::default())).await;
    let df_id = Uuid::new_v4();
    let node_id = NodeId::from("dyn_bridge".to_string());
    let rich =
        NodeUserConfig::from_yaml_text("{ gain: .nan, limit: -.inf, tagged: !secret abc, 1: k }")
            .unwrap();
    let yaml_text = rich.to_yaml_text().unwrap();

    let mut running = test_running_node();
    running.node_config.node_id = node_id.clone();
    running.node_config.dynamic = true;
    running.node_config.user_config = Some(yaml_text);

    let mut dataflow = test_dataflow();
    dataflow.running_nodes.insert(node_id.clone(), running);
    daemon.running.insert(df_id, dataflow);

    let (reply_tx, reply_rx) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node_id.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();

    let reply = reply_rx.await.unwrap().expect("reply");
    let raw = serde_json::to_vec(&reply).unwrap();
    let decoded: DynamicNodeConfigReplyV2 = serde_json::from_slice(&raw).unwrap();
    let DynamicNodeConfigReplyV2::NodeConfig {
        result: Ok(node_config),
        ..
    } = decoded
    else {
        panic!("expected Ok v2 reply, got {decoded:?}");
    };
    let parsed =
        NodeUserConfig::from_yaml_text(node_config.user_config.as_deref().unwrap()).unwrap();
    assert_eq!(parsed, rich);
}

async fn report_health(
    daemon: &mut Daemon,
    dataflow_id: Uuid,
    node_id: &NodeId,
    generation: u64,
    health: NodeHealth,
) -> Result<(), String> {
    let (reply_sender, reply) = oneshot::channel();
    daemon
        .handle_node_event(
            DaemonNodeEvent::ReportHealth {
                health,
                generation,
                reporter_id: 1,
                reply_sender,
            },
            dataflow_id,
            node_id.clone(),
        )
        .await
        .unwrap();
    match reply.await.unwrap() {
        DaemonReply::Result(result) => result,
        other => panic!("unexpected ReportHealth reply: {other:?}"),
    }
}

async fn report_degraded(
    daemon: &mut Daemon,
    dataflow_id: Uuid,
    node_id: &NodeId,
    generation: u64,
) {
    report_health(
        daemon,
        dataflow_id,
        node_id,
        generation,
        NodeHealth::degraded("peer offline"),
    )
    .await
    .unwrap();
}

fn self_reported_health(
    daemon: &Daemon,
    dataflow_id: Uuid,
    node_id: &NodeId,
) -> Option<crate::running_dataflow::SelfReportedHealth> {
    daemon.running[&dataflow_id]
        .self_reported_health
        .get(node_id)
        .cloned()
}

fn self_reported_reason(daemon: &Daemon, dataflow_id: Uuid, node_id: &NodeId) -> Option<String> {
    self_reported_health(daemon, dataflow_id, node_id).and_then(|health| health.degraded_reason)
}

async fn daemon_with_bridge_node(dynamic: bool) -> (Daemon, Uuid, NodeId) {
    let (sender, _sent) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(sender, Arc::new(HLC::default())).await;
    let dataflow_id = Uuid::new_v4();
    let node_id = NodeId::from("bridge".to_string());
    daemon.running.insert(
        dataflow_id,
        dataflow_with_node(dataflow_id, &node_id, dynamic),
    );
    (daemon, dataflow_id, node_id)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn report_health_sets_and_clears_the_self_reported_state() {
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;

    report_degraded(&mut daemon, df, &node, 7).await;
    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline")
    );

    report_health(&mut daemon, df, &node, 7, NodeHealth::Healthy)
        .await
        .unwrap();
    assert_eq!(self_reported_reason(&daemon, df, &node), None);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn report_health_cuts_an_oversized_reason() {
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;
    // Any local process can connect, so the daemon must not rely on the node
    // API having cut the reason already.
    let oversized = NodeHealth::Degraded {
        reason: "x".repeat(NodeHealth::MAX_REASON_BYTES * 100),
    };
    report_health(&mut daemon, df, &node, 7, oversized)
        .await
        .unwrap();
    assert_eq!(
        self_reported_reason(&daemon, df, &node).map(|r| r.len()),
        Some(NodeHealth::MAX_REASON_BYTES)
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn report_health_for_an_unknown_node_is_an_error() {
    let (mut daemon, df, _) = daemon_with_bridge_node(false).await;
    let ghost = NodeId::from("ghost".to_string());
    let err = report_health(&mut daemon, df, &ghost, 7, NodeHealth::Healthy)
        .await
        .unwrap_err();
    assert!(err.contains("ghost"), "{err}");
}

/// During startup a node can subscribe, return from `init` and report before
/// the daemon processes its `SpawnNodeResult`, which inserts its
/// `RunningNode`. A node that reports only on changes would otherwise lose
/// its first report.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_node_can_report_before_its_entry_is_inserted() {
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;
    let dataflow = daemon.running.get_mut(&df).unwrap();
    dataflow.running_nodes.clear();
    let (subscribed, _events) = mpsc::channel(1);
    dataflow.subscribe_channels.insert(node.clone(), subscribed);

    report_degraded(&mut daemon, df, &node, 7).await;

    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline")
    );
}

async fn replace_handle(daemon: &mut Daemon, df: Uuid, node: &NodeId, previous: u64, new: u64) {
    let (op_tx, _op_rx) = flume::unbounded();
    daemon
        .handle_dora_event(DoraEvent::ProcessHandleReplaced {
            dataflow_id: df,
            node_id: node.clone(),
            previous_generation: previous,
            new_generation: new,
            new_handle: crate::ProcessHandle::new(op_tx),
        })
        .await
        .unwrap();
}

/// A respawned node can connect and report before its
/// `ProcessHandleReplaced` lands: its restart loop announces the new
/// generation first, and `event_generation_is_stale` lets that successor
/// through. The replacement must not wipe the successor's own report, or a
/// bridge that comes up while its peer is still down shows `Running`.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn successor_health_report_survives_its_own_handle_replacement() {
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;
    daemon.running.get_mut(&df).unwrap().running_nodes[&node]
        .generation_counter
        .store(8, atomic::Ordering::Release);

    report_degraded(&mut daemon, df, &node, 8).await;
    replace_handle(&mut daemon, df, &node, 7, 8).await;

    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline")
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn predecessor_health_report_is_cleared_on_handle_replacement() {
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;

    report_degraded(&mut daemon, df, &node, 7).await;
    replace_handle(&mut daemon, df, &node, 7, 8).await;

    assert_eq!(self_reported_health(&daemon, df, &node), None);
}

/// Nothing else tells the daemon that a dynamic node which reported has gone,
/// Querying `NodeConfig` alone must not clear a dynamic node's `Degraded`
/// report; only when the rejoining instance completes `Subscribe` does it
/// start healthy (keeping its report row so metrics transition to `Running`).
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_rejoining_dynamic_node_starts_healthy() {
    use crate::local_listener::DynamicNodeEventWrapper;
    use dora_message::node_to_daemon::DynamicNodeEvent;
    let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
    report_degraded(&mut daemon, df, &node, 7).await;

    let (reply_tx, _reply) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();

    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline"),
        "NodeConfig alone must not clear Degraded before Subscribe"
    );

    let (tx, _rx) = mpsc::channel(1);
    let dataflow = daemon.running.get_mut(&df).unwrap();
    Daemon::subscribe(dataflow, node.clone(), tx, &HLC::default()).await;

    let health = self_reported_health(&daemon, df, &node).expect("a report, so a row is sent");
    assert_eq!(health.degraded_reason, None);
    assert_eq!(health.exit_state, None);
}

/// A rejected dynamic join (e.g. a local process connecting with a static
/// node's id) must not wipe the static node's `Degraded` flag: the fallback in
/// `dataflow_for_dynamic_node` exists only to produce an accurate error.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_rejected_dynamic_join_does_not_clear_static_node_degraded_flag() {
    use crate::local_listener::DynamicNodeEventWrapper;
    use dora_message::dynamic_node::DynamicNodeConfigReplyV2;
    use dora_message::node_to_daemon::DynamicNodeEvent;
    let (mut daemon, df, node) = daemon_with_bridge_node(false).await;
    report_degraded(&mut daemon, df, &node, 7).await;

    let (reply_tx, reply_rx) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();

    let reply = reply_rx.await.unwrap().expect("reply");
    assert!(
        matches!(
            reply,
            DynamicNodeConfigReplyV2::NodeConfig { result: Err(_), .. }
        ),
        "static node id must be rejected for dynamic join: {reply:?}"
    );
    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline")
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_rejected_dynamic_join_on_stopping_dataflow_does_not_clear_degraded_flag() {
    use crate::local_listener::DynamicNodeEventWrapper;
    use dora_message::dynamic_node::DynamicNodeConfigReplyV2;
    use dora_message::node_to_daemon::DynamicNodeEvent;
    let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
    report_degraded(&mut daemon, df, &node, 7).await;
    daemon.running.get_mut(&df).unwrap().stop_sent = true;

    let (reply_tx, reply_rx) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();

    let reply = reply_rx.await.unwrap().expect("reply");
    assert!(
        matches!(
            reply,
            DynamicNodeConfigReplyV2::NodeConfig { result: Err(_), .. }
        ),
        "stopping dataflow must reject dynamic join: {reply:?}"
    );
    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline")
    );
}

/// When a dynamic node exits cleanly (`OutputsDone`), its health report is
/// marked exited so metrics emit `Stopped` instead of leaving `Running` (pid 0)
/// stuck on the coordinator. Rejoining clears the exited marker.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_dynamic_node_clean_exit_marks_health_exited_and_rejoin_clears_it() {
    use crate::local_listener::DynamicNodeEventWrapper;
    use dora_message::node_to_daemon::DynamicNodeEvent;
    let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
    report_degraded(&mut daemon, df, &node, 7).await;
    report_health(&mut daemon, df, &node, 7, NodeHealth::Healthy)
        .await
        .unwrap();

    let (reply_tx, reply_rx) = oneshot::channel();
    daemon
        .handle_node_event(
            DaemonNodeEvent::OutputsDone {
                reply_sender: reply_tx,
            },
            df,
            node.clone(),
        )
        .await
        .unwrap();
    assert!(matches!(
        reply_rx.await.unwrap(),
        dora_message::daemon_to_node::DaemonReply::Result(Ok(()))
    ));

    let health = self_reported_health(&daemon, df, &node).expect("exited report kept for metrics");
    assert_eq!(
        health.exit_state,
        Some(crate::running_dataflow::DynamicExitKind::Clean)
    );
    assert_eq!(health.degraded_reason, None);

    // Merely querying `NodeConfig` without completing `Subscribe` must NOT
    // clear the exited/failed/degraded state (a probe or aborted startup must
    // not mask a dead or degraded dynamic node).
    let (reply_tx, _reply_rx) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();

    let health = self_reported_health(&daemon, df, &node).expect("still exited before Subscribe");
    assert_eq!(
        health.exit_state,
        Some(crate::running_dataflow::DynamicExitKind::Clean)
    );

    // Completing `Subscribe` for a live successor clears `exit_state` and
    // `degraded_reason` so the next metrics tick reports `Running`.
    let (tx, _rx) = mpsc::channel(1);
    let dataflow = daemon.running.get_mut(&df).unwrap();
    Daemon::subscribe(dataflow, node.clone(), tx, &HLC::default()).await;

    let health = self_reported_health(&daemon, df, &node).expect("rejoined report");
    assert_eq!(health.exit_state, None);
    assert_eq!(health.degraded_reason, None);

    // Also verify a `Degraded` dynamic node is NOT cleared by a `NodeConfig`
    // query alone, and IS cleared once a successor completes `Subscribe`.
    report_degraded(&mut daemon, df, &node, 7).await;
    let (reply_tx, _reply_rx) = oneshot::channel();
    daemon
        .handle_dynamic_node_event(DynamicNodeEventWrapper {
            event: DynamicNodeEvent::NodeConfig {
                node_id: node.clone(),
            },
            reply_tx,
        })
        .await
        .unwrap();
    assert_eq!(
        self_reported_reason(&daemon, df, &node).as_deref(),
        Some("peer offline"),
        "NodeConfig query alone must not clear Degraded"
    );
    let (tx2, _rx2) = mpsc::channel(1);
    let dataflow = daemon.running.get_mut(&df).unwrap();
    Daemon::subscribe(dataflow, node.clone(), tx2, &HLC::default()).await;
    assert_eq!(
        self_reported_reason(&daemon, df, &node),
        None,
        "Subscribe of a fresh dynamic instance must clear prior Degraded state"
    );
}

/// A dynamic node that crashes without sending `OutputsDone` closes its
/// event-stream listener; pruning its dead channel (or sampling its closed
/// channel directly) reports `Failed` rather than `Stopped`, so `dora doctor`
/// catches the crash instead of transitioning WARN -> PASS.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_crashed_dynamic_node_with_closed_event_channel_emits_failed_metrics() {
    use dora_message::daemon_to_coordinator::{CoordinatorRequest, DaemonEvent, NodeStatus};
    let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(sender, Arc::new(HLC::default())).await;
    let df = Uuid::new_v4();
    let node = NodeId::from("bridge".to_string());
    daemon
        .running
        .insert(df, dataflow_with_node(df, &node, true));

    let (tx, rx) = mpsc::channel(1);
    daemon
        .running
        .get_mut(&df)
        .unwrap()
        .subscribe_channels
        .insert(node.clone(), tx);

    report_degraded(&mut daemon, df, &node, 7).await;

    // Simulate a dynamic node crash: listener exits and drops its receiver.
    drop(rx);

    // Even when a live delivery prunes the closed channel before the next
    // metrics tick, `mark_dynamic_node_exited(Disconnected)` keeps the node
    // reported as `Failed` instead of reverting to `Running` or `Stopped`.
    let _ = daemon.send_reload(df, node.clone(), None).await;
    assert!(
        !daemon.running[&df].subscribe_channels.contains_key(&node),
        "delivery to closed channel must prune it"
    );

    daemon.spawn_metrics_collection();
    let msg = tokio::time::timeout(Duration::from_secs(5), sent.recv())
        .await
        .expect("metrics sent in time")
        .expect("metrics payload");
    let envelope: serde_json::Value = serde_json::from_str(&msg).unwrap();
    let msg: Timestamped<CoordinatorRequest> =
        serde_json::from_value(envelope["params"].clone()).unwrap();
    let CoordinatorRequest::Event {
        event: DaemonEvent::NodeMetrics { metrics, .. },
        ..
    } = msg.inner
    else {
        panic!("expected a NodeMetrics event");
    };
    let nm = metrics
        .get(&node)
        .expect("Failed row for crashed dynamic node");
    assert_eq!(nm.status, NodeStatus::Failed);
}

/// A clean `OutputsDone` (`Stopped`) must not be downgraded to `Disconnected`
/// (`Failed`) if a subsequent delivery prunes the closed subscribe channel,
/// and a successor's `Subscribe` after a late prune must clear `exit_state`.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn dynamic_node_prune_sites_and_subscribe_reset_preserve_exit_semantics() {
    use crate::running_dataflow::DynamicExitKind;

    let clock = Arc::new(HLC::default());

    // 1. Clean OutputsDone followed by channel prune stays `Clean` (`Stopped`).
    {
        let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
        let (tx, rx) = mpsc::channel(1);
        daemon
            .running
            .get_mut(&df)
            .unwrap()
            .subscribe_channels
            .insert(node.clone(), tx);
        report_degraded(&mut daemon, df, &node, 7).await;

        let (reply_tx, _reply_rx) = oneshot::channel();
        daemon
            .handle_node_event(
                DaemonNodeEvent::OutputsDone {
                    reply_sender: reply_tx,
                },
                df,
                node.clone(),
            )
            .await
            .unwrap();
        drop(rx);
        let _ = daemon.send_reload(df, node.clone(), None).await;
        assert_eq!(
            self_reported_health(&daemon, df, &node).unwrap().exit_state,
            Some(DynamicExitKind::Clean)
        );
    }

    // 2. Local delivery prune marks `Disconnected`, and successor `Subscribe` clears it.
    {
        let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
        let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
        let dataflow = daemon.running.get_mut(&df).unwrap();
        dataflow.subscribe_channels.insert(node.clone(), tx);
        let output_id = OutputId(
            NodeId::from("src".to_string()),
            DataId::from("out".to_string()),
        );
        dataflow
            .mappings
            .entry(output_id.clone())
            .or_default()
            .insert((node.clone(), DataId::from("in".to_string())));
        report_degraded(&mut daemon, df, &node, 7).await;
        drop(rx);

        let dataflow = daemon.running.get_mut(&df).unwrap();
        let meta = metadata::Metadata::new(clock.new_timestamp());
        send_output_to_local_receivers(
            &output_id, dataflow, &meta, None, &clock, None, false, None,
        )
        .await
        .unwrap();
        assert_eq!(
            self_reported_health(&daemon, df, &node).unwrap().exit_state,
            Some(DynamicExitKind::Disconnected)
        );

        // Successor subscribes after the late prune -> exit_state is cleared.
        let (new_tx, _new_rx) = mpsc::channel(1);
        let dataflow = daemon.running.get_mut(&df).unwrap();
        Daemon::subscribe(dataflow, node.clone(), new_tx, &clock).await;
        assert_eq!(
            self_reported_health(&daemon, df, &node).unwrap().exit_state,
            None
        );
    }

    // 3. Timer delivery prune marks `Disconnected`.
    {
        let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
        let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
        let interval = Duration::from_millis(50);
        let dataflow = daemon.running.get_mut(&df).unwrap();
        dataflow.subscribe_channels.insert(node.clone(), tx);
        dataflow
            .timers
            .entry(interval)
            .or_default()
            .insert((node.clone(), DataId::from("tick".to_string())));
        report_degraded(&mut daemon, df, &node, 7).await;
        drop(rx);

        daemon
            .handle_dora_event(DoraEvent::Timer {
                dataflow_id: df,
                interval,
                metadata: metadata::Metadata::new(clock.new_timestamp()),
            })
            .await
            .unwrap();
        assert_eq!(
            self_reported_health(&daemon, df, &node).unwrap().exit_state,
            Some(DynamicExitKind::Disconnected)
        );
    }

    // 4. LogBroadcast prune marks `Disconnected`.
    {
        let (mut daemon, df, node) = daemon_with_bridge_node(true).await;
        let (tx, rx) = mpsc::channel(NODE_EVENT_CHANNEL_CAPACITY);
        let dataflow = daemon.running.get_mut(&df).unwrap();
        dataflow.subscribe_channels.insert(node.clone(), tx);
        dataflow
            .log_subscribers
            .push(crate::running_dataflow::LogSubscriber {
                node_id: node.clone(),
                input_id: DataId::from("logs".to_string()),
                filter: dora_message::config::LogSubscriptionFilter {
                    min_level: None,
                    node_filter: None,
                },
            });
        report_degraded(&mut daemon, df, &node, 7).await;
        drop(rx);

        daemon
            .handle_dora_event(DoraEvent::LogBroadcast {
                dataflow_id: df,
                log_message: dora_message::common::LogMessage {
                    build_id: None,
                    dataflow_id: Some(df),
                    node_id: Some(NodeId::from("other".to_string())),
                    daemon_id: None,
                    level: dora_core::build::LogLevelOrStdout::LogLevel(LogLevel::Info),
                    target: None,
                    module_path: None,
                    file: None,
                    line: None,
                    message: "hello".into(),
                    timestamp: chrono::Utc::now(),
                    fields: None,
                },
            })
            .await
            .unwrap();
        assert_eq!(
            self_reported_health(&daemon, df, &node).unwrap().exit_state,
            Some(DynamicExitKind::Disconnected)
        );
    }
}

#[test]
fn removing_a_node_forgets_its_health_report() {
    let df = Uuid::new_v4();
    let node = NodeId::from("bridge".to_string());
    let mut dataflow = dataflow_with_node(df, &node, false);
    dataflow
        .record_health_report(&node, 7, 1, NodeHealth::degraded("peer offline"))
        .unwrap();

    dataflow.forget_node_bookkeeping(&node);

    assert!(dataflow.self_reported_health.is_empty());
}

/// An output-only dynamic node that deliberately dropped its `EventStream`
/// (`EventStreamDropped`) has no entry in `subscribe_channels`, so when it
/// subsequently crashes (control connection EOF without `OutputsDone`),
/// `ControlConnectionClosed` must still transition its metrics status to
/// `Failed` — while preserving `Clean` exits and ignoring stale predecessor
/// closes after a successor subscribes.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_dynamic_node_that_dropped_event_stream_marks_failed_on_control_disconnect() {
    use dora_message::daemon_to_coordinator::{CoordinatorRequest, DaemonEvent, NodeStatus};
    let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
    let mut daemon = daemon_reporting_to(sender, Arc::new(HLC::default())).await;
    let df = Uuid::new_v4();
    let node = NodeId::from("output_only_bridge".to_string());
    daemon
        .running
        .insert(df, dataflow_with_node(df, &node, true));

    // 1. Report degraded on control connection (reporter_id = 1), then drop
    //    EventStream deliberately (`subscribe_channels` entry is removed).
    report_degraded(&mut daemon, df, &node, 0).await;
    daemon
        .running
        .get_mut(&df)
        .unwrap()
        .mark_event_stream_dropped(&node);
    assert!(
        !daemon
            .running
            .get(&df)
            .unwrap()
            .subscribe_channels
            .contains_key(&node)
    );

    // 2. Process crashes -> control connection EOF sends ControlConnectionClosed.
    daemon
        .handle_node_event(
            DaemonNodeEvent::ControlConnectionClosed { reporter_id: 1 },
            df,
            node.clone(),
        )
        .await
        .unwrap();

    daemon.spawn_metrics_collection();
    let msg = tokio::time::timeout(Duration::from_secs(5), sent.recv())
        .await
        .expect("metrics sent in time")
        .expect("metrics payload");
    let envelope: serde_json::Value = serde_json::from_str(&msg).unwrap();
    let msg: Timestamped<CoordinatorRequest> =
        serde_json::from_value(envelope["params"].clone()).unwrap();
    let CoordinatorRequest::Event {
        event: DaemonEvent::NodeMetrics { metrics, .. },
        ..
    } = msg.inner
    else {
        panic!("expected a NodeMetrics event");
    };
    let nm = metrics
        .get(&node)
        .expect("Failed row for crashed output-only dynamic node");
    assert_eq!(
        nm.status,
        NodeStatus::Failed,
        "crashing after EventStreamDropped must emit Failed"
    );

    // 3. A successor subscribes (clears reporter_id); a late ControlConnectionClosed
    //    from the dead predecessor (reporter_id = 1) must NOT mark it Failed.
    let (tx, _rx) = mpsc::channel(1);
    let dataflow = daemon.running.get_mut(&df).unwrap();
    Daemon::subscribe(dataflow, node.clone(), tx, &HLC::default()).await;
    daemon
        .handle_node_event(
            DaemonNodeEvent::ControlConnectionClosed { reporter_id: 1 },
            df,
            node.clone(),
        )
        .await
        .unwrap();
    assert_eq!(
        self_reported_health(&daemon, df, &node).unwrap().exit_state,
        None,
        "stale predecessor ControlConnectionClosed must not mark live successor Failed"
    );
}
