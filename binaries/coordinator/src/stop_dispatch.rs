//! Running `StopDataflow` (for `dora stop` and `dora restart`) and
//! `ReloadDataflow` (for `dora reload`) without waiting for daemon replies
//! inside the coordinator's serial event loop.
//!
//! Stopping, restarting, or reloading a dataflow sends a command to every
//! daemon running it and waits for each daemon's reply. Awaiting those replies
//! inside the serial event loop stalled every other event for up to
//! `TCP_READ_TIMEOUT` (30 s) per unreachable daemon — longer than the daemons'
//! 20 s heartbeat timeout — freezing CLI commands (`dora list`, other stops)
//! and causing healthy daemons to disconnect.
//!
//! The event loop now only queues the command to every daemon (best-effort for
//! `StopDataflow`, so one unreachable daemon never prevents healthy daemons
//! from receiving the stop right away) and hands the waits to a spawned task
//! that joins all per-daemon replies concurrently and notifies the loop with
//! [`Event::StopReply`]. In-flight dispatches are capped both per dataflow and
//! per daemon (well below `DaemonConnection::MAX_PENDING_REPLIES`) so repeated
//! commands against a hung daemon cannot exhaust reply slots needed by other
//! requests.
//!
//! # Interleavings
//!
//! * **`DataflowFinishedOnDaemon` before `Event::StopReply`:** a daemon sends
//!   `StopResult(Ok(()))` ahead of `DataflowFinishedOnDaemon` on the same WS
//!   connection, so the finish event can overtake `Event::StopReply` across
//!   merged streams. Before removing a finished dataflow from
//!   `running_dataflows`, [`Coordinator::commit_answered_stops_for`] commits
//!   any stop or restart whose replies have already landed, so
//!   `stop_reply_senders` and `pending_restarts` are populated before teardown.
//!   If the dataflow finished spontaneously before a daemon even replied to
//!   `StopDataflow`, [`StopDispatches::mark_dataflow_finished`] records that
//!   so the later `StopResult(Ok(()))` still completes the stop or restart.
//! * **Daemon disconnect while a stop is in flight:** answers that already
//!   arrived before the disconnect are committed via
//!   [`Coordinator::commit_answered_stops_for_daemons`]; unanswered gone
//!   daemons fail right away in [`Coordinator::fail_stops_of_gone_daemons`]
//!   rather than waiting out `TCP_READ_TIMEOUT`, and in-flight restarts on
//!   affected dataflows are cancelled alongside `pending_restarts`.
//! * **Explicit `Stop` during an in-flight `Restart`:** cancels the in-flight
//!   restart just as [`crate::cancel_pending_restart`] cancels one in
//!   `pending_restarts`.

use std::{
    collections::{BTreeSet, HashMap},
    future::Future,
    pin::Pin,
    sync::Arc,
    task::Poll,
    time::Duration,
};

use dora_coordinator_store::DataflowStatus as StoreDataflowStatus;
use dora_core::config::{NodeId, OperatorId};
use dora_message::{
    DataflowId,
    common::DaemonId,
    coordinator_to_cli::{ControlRequestReply, DataflowResult},
    coordinator_to_daemon::{DaemonCoordinatorEvent, Timestamped},
};
use eyre::eyre;
use tokio::sync::{mpsc, oneshot};
use uuid::Uuid;

use crate::{
    Coordinator, Event,
    control_requests::ReplySender,
    handlers::{
        dataflow_result, format_stop_errors, parse_reload_reply, parse_stop_reply, start_dataflow,
    },
    state::{PendingDaemonReply, PendingRestart},
};

/// Cap on concurrent in-flight stops/reloads per dataflow, so repeated calls
/// against an unreachable daemon cannot accumulate waiters without bound.
const MAX_IN_FLIGHT_STOPS_PER_DATAFLOW: usize = 32;

/// Cap on concurrent in-flight stops/restarts/reloads per daemon, kept well
/// below `DaemonConnection::MAX_PENDING_REPLIES` (256) so repeated calls
/// across many dataflows on one hung daemon cannot exhaust reply slots needed
/// by unrelated requests (spawn, logs, topology changes, etc.).
const MAX_IN_FLIGHT_PER_DAEMON: usize = 64;

/// One daemon's reply slot, shared between the spawned waiter and the loop.
enum Answer {
    /// Not taken from the WS layer yet (it may have arrived there).
    Waiting(PendingDaemonReply),
    /// Taken by the waiter, captured by the loop, or failed on disconnect/timeout.
    Ready(eyre::Result<Vec<u8>>),
    /// Consumed when the stop settled.
    Taken,
}

type AnswerSlot = Arc<std::sync::Mutex<Answer>>;

fn lock_answer(slot: &AnswerSlot) -> std::sync::MutexGuard<'_, Answer> {
    slot.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Non-blockingly move an already-delivered WS reply into `Answer::Ready`, and
/// report whether the slot is now `Ready`.
fn try_capture_answer(slot: &AnswerSlot) -> bool {
    let mut answer = lock_answer(slot);
    match &mut *answer {
        Answer::Waiting(reply) => {
            if let Some(result) = reply.try_reply() {
                *answer = Answer::Ready(result);
                true
            } else {
                false
            }
        }
        Answer::Ready(_) => true,
        Answer::Taken => false,
    }
}

fn is_ready(slot: &AnswerSlot) -> bool {
    matches!(*lock_answer(slot), Answer::Ready(_))
}

/// If the slot is still `Waiting` (and no WS reply has already arrived), fail
/// it with `err` and return the superseded [`PendingDaemonReply`].
fn fail_if_waiting(slot: &AnswerSlot, err: eyre::Report) -> Option<PendingDaemonReply> {
    let mut answer = lock_answer(slot);
    if let Answer::Waiting(reply) = &mut *answer {
        if let Some(result) = reply.try_reply() {
            *answer = Answer::Ready(result);
            return None;
        }
        let prev = std::mem::replace(&mut *answer, Answer::Ready(Err(err)));
        if let Answer::Waiting(reply) = prev {
            return Some(reply);
        }
    }
    None
}

/// Consume the slot's answer (capturing an already-delivered WS reply if needed).
fn take_answer(slot: &AnswerSlot) -> Option<eyre::Result<Vec<u8>>> {
    let mut answer = lock_answer(slot);
    match std::mem::replace(&mut *answer, Answer::Taken) {
        Answer::Waiting(mut reply) => {
            let result = reply.try_reply();
            if result.is_none() {
                *answer = Answer::Waiting(reply);
            }
            result
        }
        Answer::Ready(result) => Some(result),
        Answer::Taken => None,
    }
}

/// Extract a still-waiting reply when abandoning an in-flight stop so its
/// entry in the connection's `pending_replies` map can be cleaned up.
fn extract_waiting(slot: &AnswerSlot) -> Option<PendingDaemonReply> {
    let mut answer = lock_answer(slot);
    if matches!(*answer, Answer::Waiting(_))
        && let Answer::Waiting(reply) = std::mem::replace(&mut *answer, Answer::Taken)
    {
        return Some(reply);
    }
    None
}

fn forget_in_background(replies: Vec<PendingDaemonReply>) {
    if replies.is_empty() {
        return;
    }
    if let Ok(handle) = tokio::runtime::Handle::try_current() {
        handle.spawn(async move {
            for reply in replies {
                reply.forget().await;
            }
        });
    }
}

/// Wait for one daemon's `StopResult` (for at most `TCP_READ_TIMEOUT`), exiting
/// early if the loop resolves or cancels the slot first.
async fn wait_for_answer(slot: AnswerSlot, mut cancel_rx: oneshot::Receiver<()>) {
    let answered = tokio::time::timeout(
        dora_message::TCP_READ_TIMEOUT,
        std::future::poll_fn(|cx| {
            let mut answer = lock_answer(&slot);
            let Answer::Waiting(reply) = &mut *answer else {
                return Poll::Ready(());
            };
            if let Poll::Ready(result) = reply.poll_reply(cx) {
                *answer = Answer::Ready(result);
                return Poll::Ready(());
            }
            if Pin::new(&mut cancel_rx).poll(cx).is_ready() {
                return Poll::Ready(());
            }
            Poll::Pending
        }),
    )
    .await;
    if answered.is_err() {
        let timed_out = {
            let mut answer = lock_answer(&slot);
            if matches!(*answer, Answer::Waiting(_)) {
                Some(std::mem::replace(
                    &mut *answer,
                    Answer::Ready(Err(eyre!("timeout waiting for daemon WS reply"))),
                ))
            } else {
                None
            }
        };
        if let Some(Answer::Waiting(reply)) = timed_out {
            reply.forget().await;
        }
    }
}

struct InFlightDaemonStop {
    daemon_id: DaemonId,
    connection_id: Uuid,
    answer: AnswerSlot,
    /// Dropped or fired when `daemon_id`'s connection disappears so the waiter
    /// task stops waiting on this daemon immediately.
    cancel_tx: Option<oneshot::Sender<()>>,
}

enum StopKind {
    Stop { reply_sender: ReplySender },
    Restart(Box<PendingRestart>),
}

impl StopKind {
    fn send_err(self, err: eyre::Report) {
        match self {
            StopKind::Stop { reply_sender } => {
                let _ = reply_sender.send(Err(err));
            }
            StopKind::Restart(restart) => {
                let _ = restart.reply_sender.send(Err(err));
            }
        }
    }

    fn is_restart(&self) -> bool {
        matches!(self, StopKind::Restart(_))
    }
}

enum DispatchKind {
    Stop(StopKind),
    Reload { reply_sender: ReplySender },
}

impl DispatchKind {
    fn send_err(self, err: eyre::Report) {
        match self {
            DispatchKind::Stop(kind) => kind.send_err(err),
            DispatchKind::Reload { reply_sender } => {
                let _ = reply_sender.send(Err(err));
            }
        }
    }

    fn is_restart(&self) -> bool {
        matches!(self, DispatchKind::Stop(StopKind::Restart(_)))
    }

    fn is_reload(&self) -> bool {
        matches!(self, DispatchKind::Reload { .. })
    }
}

struct AbortOnDrop(tokio::task::AbortHandle);

impl Drop for AbortOnDrop {
    fn drop(&mut self) {
        self.0.abort();
    }
}

struct InFlightStop {
    dataflow_id: DataflowId,
    total_daemons: usize,
    /// Per-daemon failures already known at dispatch time (e.g. missing
    /// connection or closed WS channel).
    immediate_errors: Vec<(DaemonId, eyre::Report)>,
    daemons: Vec<InFlightDaemonStop>,
    waiter: AbortOnDrop,
    kind: DispatchKind,
    /// Set by `DataflowFinishedOnDaemon` if every daemon reported the dataflow
    /// finished before this stop's daemon replies were settled.
    finished_on_all_daemons: bool,
}

/// Active off-loop `StopDataflow` dispatches, and the channel their waiters
/// report on.
pub(crate) struct StopDispatches {
    events: mpsc::Sender<Event>,
    in_flight: HashMap<Uuid, InFlightStop>,
}

impl StopDispatches {
    pub(crate) fn new(events: mpsc::Sender<Event>) -> Self {
        Self {
            events,
            in_flight: HashMap::new(),
        }
    }

    /// Dispatches whose completions go nowhere. For tests built by hand that
    /// never wait for an off-loop stop reply.
    #[cfg(test)]
    pub(crate) fn detached() -> Self {
        Self::new(mpsc::channel(1).0)
    }

    fn has_in_flight(&self) -> bool {
        !self.in_flight.is_empty()
    }

    fn count_for(&self, dataflow_id: DataflowId) -> usize {
        self.in_flight
            .values()
            .filter(|s| s.dataflow_id == dataflow_id)
            .count()
    }

    fn count_for_daemon(&self, daemon_id: &DaemonId) -> usize {
        self.in_flight
            .values()
            .filter(|s| s.daemons.iter().any(|d| d.daemon_id == *daemon_id))
            .count()
    }

    /// Whether a restart for `dataflow_id` is still waiting for `StopDataflow`
    /// replies from its daemons.
    pub(crate) fn has_in_flight_restart(&self, dataflow_id: &DataflowId) -> bool {
        self.in_flight
            .values()
            .any(|s| s.dataflow_id == *dataflow_id && s.kind.is_restart())
    }

    /// Record that every daemon reported `dataflow_id` finished via
    /// `DataflowFinishedOnDaemon` while a stop or restart was still awaiting
    /// replies.
    pub(crate) fn mark_dataflow_finished(&mut self, dataflow_id: DataflowId) {
        for stop in self.in_flight.values_mut() {
            if stop.dataflow_id == dataflow_id {
                stop.finished_on_all_daemons = true;
            }
        }
    }

    /// Cancel any in-flight restart for `dataflow_id`, replying with `reason`.
    pub(crate) fn cancel_in_flight_restart(
        &mut self,
        dataflow_id: DataflowId,
        reason: impl std::fmt::Display,
    ) {
        let stop_ids: Vec<Uuid> = self
            .in_flight
            .iter()
            .filter(|(_, s)| s.dataflow_id == dataflow_id && s.kind.is_restart())
            .map(|(id, _)| *id)
            .collect();
        if stop_ids.is_empty() {
            return;
        }
        let reason = reason.to_string();
        for stop_id in stop_ids {
            if let Some(stop) = self.in_flight.remove(&stop_id) {
                tracing::warn!(dataflow = %dataflow_id, "cancelling in-flight restart: {reason}");
                let forgotten: Vec<PendingDaemonReply> = stop
                    .daemons
                    .iter()
                    .filter_map(|d| extract_waiting(&d.answer))
                    .collect();
                forget_in_background(forgotten);
                stop.kind.send_err(eyre!("{reason}"));
            }
        }
    }

    /// No stop or restart dispatch is in flight.
    #[cfg(test)]
    pub(crate) fn is_idle(&self) -> bool {
        self.in_flight.is_empty()
    }
}

impl Coordinator {
    /// Dispatch a `dora stop` without awaiting daemon replies in the event loop.
    pub(crate) async fn submit_stop(
        &mut self,
        dataflow_uuid: Uuid,
        grace_duration: Option<Duration>,
        force: bool,
        reply_sender: ReplySender,
    ) {
        self.dispatch_stop(
            dataflow_uuid,
            grace_duration,
            force,
            StopKind::Stop { reply_sender },
        )
        .await;
    }

    /// Phase-1 of a two-phase restart: validate, snapshot descriptor/launch,
    /// and dispatch `StopDataflow` off the event loop. Once all daemons confirm
    /// the stop, the restart moves into `pending_restarts` (or completes
    /// immediately if every daemon has already reported `DataflowFinishedOnDaemon`),
    /// guaranteeing old nodes' Zenoh declarations are torn down before new nodes
    /// spawn (dora-rs/dora#2082).
    pub(crate) async fn handle_restart(
        &mut self,
        dataflow_uuid: Uuid,
        grace_duration: Option<Duration>,
        force: bool,
        reply_sender: ReplySender,
    ) {
        if let Err(err) = self.ensure_no_topology_change(dataflow_uuid) {
            let _ = reply_sender.send(Err(err));
            return;
        }

        // Guard against double-restart FIRST: reject duplicate requests before
        // touching any daemon state or sending StopDataflow side effects.
        if self.pending_restarts.contains_key(&dataflow_uuid)
            || self.stops.has_in_flight_restart(&dataflow_uuid)
        {
            let _ = reply_sender.send(Err(eyre!(
                "dataflow `{dataflow_uuid}` is already being restarted – wait for it to finish"
            )));
            return;
        }

        let (descriptor, name, uv, launch) = {
            let Some(df) = self.running_dataflows.get(&dataflow_uuid) else {
                let _ = reply_sender.send(Err(eyre!(
                    "no running dataflow with UUID `{dataflow_uuid}`"
                )));
                return;
            };
            (
                df.descriptor.clone(),
                df.name.clone(),
                df.uv,
                df.launch.clone(),
            )
        };

        self.dispatch_stop(
            dataflow_uuid,
            grace_duration,
            force,
            StopKind::Restart(Box::new(PendingRestart {
                descriptor,
                name,
                uv,
                launch,
                reply_sender,
            })),
        )
        .await;
    }

    /// Dispatch a `dora reload` without awaiting daemon replies in the event
    /// loop, tracked alongside stops so daemon disconnects fail the caller
    /// immediately and per-daemon reply slot usage stays bounded.
    pub(crate) async fn handle_reload(
        &mut self,
        dataflow_id: Uuid,
        node_id: NodeId,
        operator_id: Option<OperatorId>,
        reply_sender: ReplySender,
    ) {
        if self.stops.count_for(dataflow_id) >= MAX_IN_FLIGHT_STOPS_PER_DATAFLOW {
            let _ = reply_sender.send(Err(eyre!(
                "too many stop/reload requests are already in flight for dataflow `{dataflow_id}` \
                 ({MAX_IN_FLIGHT_STOPS_PER_DATAFLOW}); retry once they have completed"
            )));
            return;
        }

        let Some(daemons) = self
            .running_dataflows
            .get(&dataflow_id)
            .map(|df| df.daemons.iter().cloned().collect::<Vec<_>>())
        else {
            let _ = reply_sender.send(Err(eyre!(
                "No running dataflow found with UUID `{dataflow_id}`"
            )));
            return;
        };

        for daemon_id in &daemons {
            if self.stops.count_for_daemon(daemon_id) >= MAX_IN_FLIGHT_PER_DAEMON {
                let _ = reply_sender.send(Err(eyre!(
                    "too many stop/reload requests are already in flight for daemon `{daemon_id}` \
                     ({MAX_IN_FLIGHT_PER_DAEMON}); retry once they have completed"
                )));
                return;
            }
        }

        let message = match serde_json::to_vec(&Timestamped {
            inner: DaemonCoordinatorEvent::ReloadDataflow {
                dataflow_id,
                node_id,
                operator_id,
            },
            timestamp: self.clock.new_timestamp(),
        }) {
            Ok(msg) => msg,
            Err(err) => {
                let _ = reply_sender.send(Err(err.into()));
                return;
            }
        };

        let total_daemons = daemons.len();
        let mut targets = Vec::with_capacity(total_daemons);
        for daemon_id in daemons {
            let Some(conn) = self.daemon_connections.get(&daemon_id) else {
                let _ = reply_sender.send(Err(eyre!("no daemon connection")));
                return;
            };
            targets.push((daemon_id, conn.connection_id, conn));
        }

        let mut queued = Vec::with_capacity(targets.len());
        for (daemon_id, connection_id, conn) in targets {
            match conn.send_request(&message).await {
                Ok(pending) => queued.push((daemon_id, connection_id, pending)),
                Err(err) => {
                    for (_, _, pending) in queued {
                        pending.forget().await;
                    }
                    let _ = reply_sender
                        .send(Err(err.wrap_err("failed to send/receive reload message")));
                    return;
                }
            }
        }

        if queued.is_empty() {
            tracing::info!("successfully reloaded dataflow `{dataflow_id}`");
            let _ = reply_sender.send(Ok(ControlRequestReply::DataflowReloaded {
                uuid: dataflow_id,
            }));
            return;
        }

        let mut in_flight_daemons = Vec::with_capacity(queued.len());
        let mut waiter_jobs = Vec::with_capacity(queued.len());
        for (daemon_id, connection_id, pending) in queued {
            let answer: AnswerSlot = Arc::new(std::sync::Mutex::new(Answer::Waiting(pending)));
            let (cancel_tx, cancel_rx) = oneshot::channel();
            waiter_jobs.push((answer.clone(), cancel_rx));
            in_flight_daemons.push(InFlightDaemonStop {
                daemon_id,
                connection_id,
                answer,
                cancel_tx: Some(cancel_tx),
            });
        }

        let stop_id = Uuid::new_v4();
        let events = self.stops.events.clone();
        let waiter = AbortOnDrop(
            tokio::spawn(async move {
                futures::future::join_all(
                    waiter_jobs
                        .into_iter()
                        .map(|(slot, cancel_rx)| wait_for_answer(slot, cancel_rx)),
                )
                .await;
                let _ = events.send(Event::StopReply { stop_id }).await;
            })
            .abort_handle(),
        );

        self.stops.in_flight.insert(
            stop_id,
            InFlightStop {
                dataflow_id,
                total_daemons,
                immediate_errors: Vec::new(),
                daemons: in_flight_daemons,
                waiter,
                kind: DispatchKind::Reload { reply_sender },
                finished_on_all_daemons: false,
            },
        );
    }

    async fn dispatch_stop(
        &mut self,
        dataflow_uuid: Uuid,
        grace_duration: Option<Duration>,
        force: bool,
        kind: StopKind,
    ) {
        if self.stops.count_for(dataflow_uuid) >= MAX_IN_FLIGHT_STOPS_PER_DATAFLOW {
            kind.send_err(eyre!(
                "too many stop requests are already in flight for dataflow `{dataflow_uuid}` \
                 ({MAX_IN_FLIGHT_STOPS_PER_DATAFLOW}); retry once they have completed"
            ));
            return;
        }

        let Some(daemons) = self
            .running_dataflows
            .get(&dataflow_uuid)
            .map(|df| df.daemons.iter().cloned().collect::<Vec<_>>())
        else {
            kind.send_err(eyre!(
                "no known running dataflow found with UUID `{dataflow_uuid}`"
            ));
            return;
        };

        // For a restart, reject upfront if any target daemon is already at the
        // per-daemon cap so we don't partially stop healthy peers only to fail
        // the restart. Plain stops stay best-effort per daemon below.
        if kind.is_restart() {
            for daemon_id in &daemons {
                if self.stops.count_for_daemon(daemon_id) >= MAX_IN_FLIGHT_PER_DAEMON {
                    kind.send_err(eyre!(
                        "too many stop/reload requests are already in flight for daemon `{daemon_id}` \
                         ({MAX_IN_FLIGHT_PER_DAEMON}); retry once they have completed"
                    ));
                    return;
                }
            }
        }

        let message = match serde_json::to_vec(&Timestamped {
            inner: DaemonCoordinatorEvent::StopDataflow {
                dataflow_id: dataflow_uuid,
                grace_duration,
                force,
            },
            timestamp: self.clock.new_timestamp(),
        }) {
            Ok(msg) => msg,
            Err(err) => {
                kind.send_err(err.into());
                return;
            }
        };

        let total_daemons = daemons.len();
        let mut immediate_errors: Vec<(DaemonId, eyre::Report)> = Vec::new();
        let mut in_flight_daemons: Vec<InFlightDaemonStop> = Vec::with_capacity(total_daemons);
        let mut waiter_jobs: Vec<(AnswerSlot, oneshot::Receiver<()>)> =
            Vec::with_capacity(total_daemons);

        // Best-effort: queue StopDataflow to every daemon even if some fail, so
        // an unreachable daemon never orphans nodes on healthy daemons.
        for daemon_id in daemons {
            if self.stops.count_for_daemon(&daemon_id) >= MAX_IN_FLIGHT_PER_DAEMON {
                immediate_errors.push((
                    daemon_id.clone(),
                    eyre!(
                        "too many stop/reload requests are already in flight for daemon `{daemon_id}` \
                         ({MAX_IN_FLIGHT_PER_DAEMON}); retry once they have completed"
                    ),
                ));
                continue;
            }
            let Some(conn) = self.daemon_connections.get(&daemon_id) else {
                immediate_errors.push((daemon_id, eyre!("no daemon connection")));
                continue;
            };
            let connection_id = conn.connection_id;
            match conn.send_request(&message).await {
                Ok(pending) => {
                    let answer: AnswerSlot =
                        Arc::new(std::sync::Mutex::new(Answer::Waiting(pending)));
                    let (cancel_tx, cancel_rx) = oneshot::channel();
                    waiter_jobs.push((answer.clone(), cancel_rx));
                    in_flight_daemons.push(InFlightDaemonStop {
                        daemon_id,
                        connection_id,
                        answer,
                        cancel_tx: Some(cancel_tx),
                    });
                }
                Err(err) => {
                    immediate_errors.push((
                        daemon_id,
                        err.wrap_err("failed to send/receive stop message"),
                    ));
                }
            }
        }

        if in_flight_daemons.is_empty() {
            self.finish_stop(dataflow_uuid, total_daemons, immediate_errors, kind, false)
                .await;
            return;
        }

        let stop_id = Uuid::new_v4();
        let events = self.stops.events.clone();
        let waiter = AbortOnDrop(
            tokio::spawn(async move {
                futures::future::join_all(
                    waiter_jobs
                        .into_iter()
                        .map(|(slot, cancel_rx)| wait_for_answer(slot, cancel_rx)),
                )
                .await;
                let _ = events.send(Event::StopReply { stop_id }).await;
            })
            .abort_handle(),
        );

        self.stops.in_flight.insert(
            stop_id,
            InFlightStop {
                dataflow_id: dataflow_uuid,
                total_daemons,
                immediate_errors,
                daemons: in_flight_daemons,
                waiter,
                kind: DispatchKind::Stop(kind),
                finished_on_all_daemons: false,
            },
        );
    }

    /// Handle [`Event::StopReply`]: settle the stop dispatch if it has not
    /// already been settled by a finish event or disconnect.
    pub(crate) async fn handle_stop_reply(&mut self, stop_id: Uuid) -> eyre::Result<()> {
        let Some(in_flight) = self.stops.in_flight.remove(&stop_id) else {
            tracing::debug!(%stop_id, "ignoring reply for a stop dispatch that is no longer in flight");
            return Ok(());
        };
        self.settle_in_flight_stop(in_flight).await;
        Ok(())
    }

    /// Commit any in-flight stop/restart for `dataflow_id` whose daemon replies
    /// have already arrived, while `dataflow_id` is still in `running_dataflows`.
    pub(crate) async fn commit_answered_stops_for(&mut self, dataflow_id: DataflowId) {
        let mut ready_ids = Vec::new();
        for (stop_id, stop) in &self.stops.in_flight {
            if stop.dataflow_id == dataflow_id {
                let mut all_ready = true;
                for d in &stop.daemons {
                    all_ready &= try_capture_answer(&d.answer);
                }
                if all_ready {
                    ready_ids.push(*stop_id);
                }
            }
        }
        for stop_id in ready_ids {
            if let Some(in_flight) = self.stops.in_flight.remove(&stop_id) {
                self.settle_in_flight_stop(in_flight).await;
            }
        }
    }

    /// Commit any in-flight stop/restart touching `daemons` whose replies have
    /// already arrived, before disconnect cleanup removes the dataflow from
    /// `running_dataflows`.
    pub(crate) async fn commit_answered_stops_for_daemons(&mut self, daemons: &BTreeSet<DaemonId>) {
        let mut ready_ids = Vec::new();
        for (stop_id, stop) in &self.stops.in_flight {
            if stop.daemons.iter().any(|d| daemons.contains(&d.daemon_id)) {
                let mut all_ready = true;
                for d in &stop.daemons {
                    all_ready &= try_capture_answer(&d.answer);
                }
                if all_ready {
                    ready_ids.push(*stop_id);
                }
            }
        }
        for stop_id in ready_ids {
            if let Some(in_flight) = self.stops.in_flight.remove(&stop_id) {
                self.settle_in_flight_stop(in_flight).await;
            }
        }
    }

    /// Cancel in-flight restarts for dataflows that are about to lose a daemon
    /// in `disconnected` (mirroring `cleanup_disconnected_daemons_from_running_dataflows`
    /// cancelling `pending_restarts`). Must be called before `disconnected` is
    /// pruned from `running_dataflows`.
    pub(crate) fn cancel_in_flight_restarts_for_affected_daemons(
        &mut self,
        disconnected: &BTreeSet<DaemonId>,
    ) {
        let affected: Vec<DataflowId> = self
            .running_dataflows
            .values()
            .filter(|df| {
                self.stops.has_in_flight_restart(&df.uuid)
                    && disconnected.iter().any(|d| {
                        df.daemons.contains(d)
                            || df.pending_daemons.contains(d)
                            || df.pending_spawn_results.contains(d)
                    })
            })
            .map(|df| df.uuid)
            .collect();
        for uuid in affected {
            self.stops.cancel_in_flight_restart(
                uuid,
                format!("daemon disconnected while restart was pending for dataflow `{uuid}`"),
            );
        }
    }

    /// Fail unanswered per-daemon stop waits whose daemon connection is gone,
    /// settling any stop whose daemons are all resolved without waiting out
    /// `TCP_READ_TIMEOUT`. Called after every event-loop turn.
    pub(crate) async fn fail_stops_of_gone_daemons(&mut self) {
        if self.stops.has_in_flight() {
            // Let a waiter whose WS reply already landed before the disconnect
            // run first, mirroring `fail_topology_changes_of_gone_daemons`.
            tokio::task::yield_now().await;
        }
        let mut ready_ids: Vec<Uuid> = Vec::new();
        let mut forgotten: Vec<PendingDaemonReply> = Vec::new();
        for (stop_id, stop) in &mut self.stops.in_flight {
            let mut touched_gone = false;
            let mut failed_gone = false;
            for d in &mut stop.daemons {
                if self.daemon_connections.connection_id_of(&d.daemon_id) != Some(d.connection_id) {
                    touched_gone = true;
                    if let Some(pending) = fail_if_waiting(
                        &d.answer,
                        eyre!("daemon `{}` disconnected before it replied", d.daemon_id),
                    ) {
                        failed_gone = true;
                        forgotten.push(pending);
                    }
                    // Wake this daemon's branch in the spawned waiter task.
                    let _ = d.cancel_tx.take();
                }
            }
            if touched_gone {
                for d in &stop.daemons {
                    let _ = try_capture_answer(&d.answer);
                }
                if stop.daemons.iter().all(|d| is_ready(&d.answer))
                    || (failed_gone && stop.kind.is_reload())
                {
                    // A reload fails as soon as any daemon disconnects without
                    // replying; drop any still-waiting peer slots so the caller
                    // does not wait on another slow daemon.
                    if failed_gone && stop.kind.is_reload() {
                        for d in &mut stop.daemons {
                            if let Some(pending) = extract_waiting(&d.answer) {
                                forgotten.push(pending);
                            }
                            let _ = d.cancel_tx.take();
                        }
                    }
                    ready_ids.push(*stop_id);
                }
            }
        }
        forget_in_background(forgotten);
        for stop_id in ready_ids {
            if let Some(in_flight) = self.stops.in_flight.remove(&stop_id) {
                self.settle_in_flight_stop(in_flight).await;
            }
        }

        // If a non-finish path (e.g. spawn failure/timeout) removed a dataflow
        // from `running_dataflows` while a restart was in its stop phase, cancel
        // the restart rather than waiting or respawning a failed dataflow.
        let orphaned_restarts: Vec<DataflowId> = self
            .stops
            .in_flight
            .values()
            .filter(|s| {
                s.kind.is_restart()
                    && !s.finished_on_all_daemons
                    && !self.running_dataflows.contains_key(&s.dataflow_id)
            })
            .map(|s| s.dataflow_id)
            .collect();
        for uuid in orphaned_restarts {
            self.stops.cancel_in_flight_restart(
                uuid,
                format!("dataflow `{uuid}` stopped running before the restart could complete"),
            );
        }
    }

    async fn settle_in_flight_stop(&mut self, in_flight: InFlightStop) {
        let InFlightStop {
            dataflow_id,
            total_daemons,
            mut immediate_errors,
            daemons,
            waiter,
            kind,
            finished_on_all_daemons,
        } = in_flight;
        drop(waiter);

        let kind = match kind {
            DispatchKind::Stop(kind) => kind,
            DispatchKind::Reload { reply_sender } => {
                let mut first_err: Option<eyre::Report> = None;
                let mut answered = 0usize;
                for d in daemons {
                    let Some(reply) = take_answer(&d.answer) else {
                        continue;
                    };
                    answered += 1;
                    let result = match reply {
                        Ok(raw) => parse_reload_reply(&raw),
                        Err(err) => Err(err.wrap_err("failed to send/receive reload message")),
                    };
                    if let Err(err) = result
                        && first_err.is_none()
                    {
                        first_err = Some(err);
                    }
                }
                let reply = match first_err {
                    Some(err) => Err(err),
                    None if answered < total_daemons => Err(eyre!(
                        "failed to send/receive reload message: reload waiter reported without an answer"
                    )),
                    None => {
                        tracing::info!("successfully reloaded dataflow `{dataflow_id}`");
                        Ok(ControlRequestReply::DataflowReloaded { uuid: dataflow_id })
                    }
                };
                let _ = reply_sender.send(reply);
                return;
            }
        };

        for d in daemons {
            let reply = take_answer(&d.answer)
                .unwrap_or_else(|| Err(eyre!("stop waiter reported without an answer")));
            let result = match reply {
                Ok(raw) => parse_stop_reply(&raw),
                Err(err) => Err(err.wrap_err("failed to send/receive stop message")),
            };
            if let Err(err) = result {
                immediate_errors.push((d.daemon_id, err));
            }
        }

        self.finish_stop(
            dataflow_id,
            total_daemons,
            immediate_errors,
            kind,
            finished_on_all_daemons,
        )
        .await;
    }

    async fn finish_stop(
        &mut self,
        dataflow_uuid: Uuid,
        total_daemons: usize,
        errors: Vec<(DaemonId, eyre::Report)>,
        kind: StopKind,
        finished_on_all_daemons: bool,
    ) {
        if !errors.is_empty() {
            kind.send_err(format_stop_errors(dataflow_uuid, total_daemons, &errors));
            return;
        }

        tracing::info!("successfully send stop dataflow `{dataflow_uuid}` to all daemons");

        match kind {
            StopKind::Stop { reply_sender } => {
                if let Some(dataflow) = self.running_dataflows.get_mut(&dataflow_uuid) {
                    if let Err(e) = dataflow
                        .make_record(StoreDataflowStatus::Stopping)
                        .and_then(|r| self.store.put_dataflow(&r))
                    {
                        tracing::warn!("failed to persist dataflow stopping: {e}");
                    }
                    if !reply_sender.is_closed() {
                        dataflow.stop_reply_senders.push(reply_sender);
                    }
                } else {
                    // The dataflow already finished (or entered reclaim) while
                    // the stop replies were in flight. Reply with the recorded
                    // result without overwriting the store's final status.
                    let reply = ControlRequestReply::DataflowStopped {
                        uuid: dataflow_uuid,
                        result: self
                            .dataflow_results
                            .get(&dataflow_uuid)
                            .map(|r| dataflow_result(r, dataflow_uuid, &self.clock))
                            .unwrap_or_else(|| {
                                DataflowResult::ok_empty(dataflow_uuid, self.clock.new_timestamp())
                            }),
                    };
                    let _ = reply_sender.send(Ok(reply));
                }
            }
            StopKind::Restart(restart) => {
                if let Some(dataflow) = self.running_dataflows.get_mut(&dataflow_uuid) {
                    if let Err(e) = dataflow
                        .make_record(StoreDataflowStatus::Stopping)
                        .and_then(|r| self.store.put_dataflow(&r))
                    {
                        tracing::warn!("failed to persist dataflow stopping: {e}");
                    }
                    self.pending_restarts.insert(dataflow_uuid, *restart);
                    // Logged so tests can observe the moment the restart
                    // becomes cancellable via a `Stop`.
                    tracing::info!(
                        dataflow = %dataflow_uuid,
                        "restart pending; waiting for dataflow to finish stopping"
                    );
                } else if finished_on_all_daemons {
                    // Every daemon finished via `DataflowFinishedOnDaemon`
                    // before all `StopResult` replies settled, so old nodes
                    // are already torn down and the replacement can spawn now.
                    self.complete_pending_restart(dataflow_uuid, *restart).await;
                } else {
                    let _ = restart.reply_sender.send(Err(eyre!(
                        "dataflow `{dataflow_uuid}` stopped running before the restart could complete"
                    )));
                }
            }
        }
    }

    /// Phase-2 of a two-phase restart: spawn the replacement dataflow after all
    /// daemons of `old_uuid` have finished, persist it as `Pending`, and answer
    /// the restart caller.
    pub(crate) async fn complete_pending_restart(
        &mut self,
        old_uuid: Uuid,
        restart: PendingRestart,
    ) {
        if let Some(name) = restart.name.as_deref()
            && self
                .running_dataflows
                .values()
                .any(|d| d.name.as_deref() == Some(name))
        {
            let _ = restart.reply_sender.send(Err(eyre!(
                "failed to start restarted dataflow: there is already a running dataflow with name `{name}`"
            )));
            return;
        }
        let name = restart.name.clone();
        match start_dataflow(
            restart.descriptor,
            restart.launch,
            restart.name,
            &mut self.daemon_connections,
            &self.clock,
            restart.uv,
        )
        .await
        {
            Ok(mut new_df) => {
                let new_uuid = new_df.uuid;
                if let Err(e) = new_df
                    .make_record(StoreDataflowStatus::Pending)
                    .and_then(|r| self.store.put_dataflow(&r))
                {
                    tracing::warn!("failed to persist restarted dataflow: {e}");
                }
                self.running_dataflows.insert(new_uuid, new_df);
                let _ = restart
                    .reply_sender
                    .send(Ok(ControlRequestReply::DataflowRestarted {
                        old_uuid,
                        new_uuid,
                    }));
            }
            Err(err) => {
                tracing::error!(
                    "failed to start dataflow during deferred restart of `{name:?}` ({old_uuid}): {err:#}"
                );
                let _ = restart
                    .reply_sender
                    .send(Err(eyre!("failed to start restarted dataflow: {err:#}")));
            }
        }
    }
}
