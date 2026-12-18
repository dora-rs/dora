//! Background metrics sampling for `dora top`: per-node process stats plus
//! per-dataflow network and disk-I/O rates, collected off the event loop.

use crate::{Daemon, coordinator};
use dora_core::{config::NodeId, uhlc};
use dora_message::{
    DataflowId,
    common::DaemonId,
    daemon_to_coordinator::{CoordinatorRequest, DaemonEvent},
    node_to_daemon::Timestamped,
};
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    sync::{
        Arc,
        atomic::{self, AtomicU32, AtomicU64},
    },
    time::{Duration, Instant},
};

pub(crate) const METRICS_INTERVAL: Duration = Duration::from_secs(2);
/// Shortest sampling window (seconds) we trust for a disk-I/O rate. A window
/// below this either has no prior baseline (first sample) or is so short that
/// dividing by it would blow the rate up into a meaningless spike, so we report
/// no rate for that sample instead.
pub(crate) const MIN_METRICS_WINDOW_SECS: f64 = 0.1;

/// Snapshot of a node's self-reported health for background metrics collection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ReportedHealthSnapshot {
    Healthy,
    Degraded,
    /// Dynamic node exited cleanly (`OutputsDone`) -> `NodeStatus::Stopped`.
    Exited,
    /// Dynamic node's subscribed event stream closed unexpectedly (process
    /// crash/disconnect without `OutputsDone`) -> `NodeStatus::Failed`.
    Failed,
}

/// Snapshot of a single node for background metrics collection.
pub(crate) struct NodeSnapshot {
    node_id: NodeId,
    pid: Option<Arc<AtomicU32>>,
    /// The node's `RunningNode::spawned_at`: when its current process was
    /// spawned (millis since epoch), `0` while it is in restart backoff. The
    /// restart loop leaves `pid` at the exited process's value until a
    /// successor spawns, so this is what tells a live incarnation from a
    /// stale PID (dora-rs/dora#4196).
    spawned_at: Arc<AtomicU64>,
    restart_count: Arc<AtomicU32>,
    restarts_disabled: bool,
    /// `None` until the node reports its health, then its reported state.
    self_reported_health: Option<ReportedHealthSnapshot>,
    broken_inputs: Vec<String>,
    pending_messages: u64,
}

impl NodeSnapshot {
    /// The status of a node that is up: `Degraded` while one of its inputs has
    /// timed out or it reports itself degraded.
    fn live_status(&self) -> dora_message::daemon_to_coordinator::NodeStatus {
        if !self.broken_inputs.is_empty()
            || self.self_reported_health == Some(ReportedHealthSnapshot::Degraded)
        {
            dora_message::daemon_to_coordinator::NodeStatus::Degraded
        } else {
            dora_message::daemon_to_coordinator::NodeStatus::Running
        }
    }
}

/// Snapshot of a running dataflow for background metrics collection.
pub(crate) struct DataflowMetricsSnapshot {
    dataflow_id: DataflowId,
    nodes: Vec<NodeSnapshot>,
    net_bytes_sent: Arc<AtomicU64>,
    net_bytes_received: Arc<AtomicU64>,
    net_messages_sent: Arc<AtomicU64>,
    net_messages_received: Arc<AtomicU64>,
    net_publish_failures: Arc<AtomicU64>,
}

/// Everything the metrics sampler carries from one refresh to the next: the
/// sysinfo `System` and the record of what its per-process I/O counters are
/// measured against.
///
/// These belong together. `Process::disk_usage()` reports bytes since the
/// *previous refresh of that process*, so a delta only becomes a rate alongside
/// the `System` that produced it (`last_refresh` gives the divisor) and only
/// counts as a delta for processes that `System` had already seen
/// (`processes`). A process observed for the first time — a node in a second
/// dataflow on a long-lived daemon, a restart with a fresh PID, a freshly
/// spawned descendant — reports everything it has read or written since it
/// started, which divided by a two-second window is a large one-sample spike.
///
/// Holding all three in one mutex is what keeps that pairing honest: a
/// collection holds the lock from the moment it takes the state out until it
/// puts the refreshed one back, so no other collection can run in between.
#[derive(Default)]
pub(crate) struct MetricsState {
    /// The sysinfo handle whose per-process counters the deltas come from.
    system: sysinfo::System,
    /// Wall-clock instant of the refresh that produced `system`. `None` when
    /// there is no baseline: before the first refresh, and after a panicked
    /// refresh resets the state.
    last_refresh: Option<Instant>,
    /// `pid -> start_time` for every process `system` observed. The start time
    /// distinguishes a long-lived process from a recycled PID, which sysinfo
    /// treats as a new process with no baseline.
    processes: HashMap<sysinfo::Pid, u64>,
}

/// Record which processes the just-refreshed `System` observed, to serve as the
/// baseline for the next cycle.
pub(crate) fn snapshot_processes(sys: &sysinfo::System) -> HashMap<sysinfo::Pid, u64> {
    sys.processes()
        .iter()
        .map(|(pid, process)| (*pid, process.start_time()))
        .collect()
}

/// Whether `pid` was already observed in the previous refresh, so its
/// `disk_usage()` covers only the sampling window (see [`MetricsState`]). A
/// `start_time` mismatch means the PID was recycled: a different process.
pub(crate) fn has_disk_baseline(
    previous: &HashMap<sysinfo::Pid, u64>,
    pid: sysinfo::Pid,
    start_time: u64,
) -> bool {
    previous.get(&pid) == Some(&start_time)
}

/// Running total of one node's disk I/O across its process tree.
///
/// Only processes that already had a baseline may be summed (see
/// [`MetricsState`]); a newcomer would contribute total-since-start bytes and
/// spike the rate. Leaving one out under-reports that single window —
/// it is counted from the next refresh on — which beats both the spike and
/// blanking the row for a node that spawns a short-lived child every tick. When
/// nothing could be summed at all (the node's own first observation) there is no
/// measurement, and [`DiskDelta::window`] reports none.
#[derive(Default)]
pub(crate) struct DiskDelta {
    read: u64,
    written: u64,
    /// Whether any process contributed, i.e. whether these totals mean anything.
    any_baseline: bool,
}

impl DiskDelta {
    /// Add `process`'s bytes, if it was already observed in the previous refresh.
    fn add(
        &mut self,
        previous: &HashMap<sysinfo::Pid, u64>,
        pid: sysinfo::Pid,
        process: &sysinfo::Process,
    ) {
        if !has_disk_baseline(previous, pid, process.start_time()) {
            return;
        }
        let usage = process.disk_usage();
        self.read += usage.read_bytes;
        self.written += usage.written_bytes;
        self.any_baseline = true;
    }

    /// The window these bytes were measured over, or `None` if nothing was.
    fn window(&self, refresh_window: Option<Duration>) -> Option<Duration> {
        if self.any_baseline {
            refresh_window
        } else {
            None
        }
    }
}

/// Convert a byte delta observed over `window` into a bytes-per-second rate.
///
/// `window` is the wall-clock time since the previous successful refresh, or
/// `None` when the delta has no baseline to be a delta against (see
/// [`MetricsState`]). Returns `None` in that case, and also when the window
/// is so short that dividing by it would explode into a spurious spike.
pub(crate) fn disk_rate_bytes_per_sec(bytes: u64, window: Option<Duration>) -> Option<u64> {
    let secs = window?.as_secs_f64();
    if secs < MIN_METRICS_WINDOW_SECS {
        return None;
    }
    Some((bytes as f64 / secs) as u64)
}

/// Process attributes `dora top` samples for each node.
///
/// `without_tasks` keeps a node's threads out of the process list. On Linux,
/// sysinfo reports every thread as its own process parented to the node's pid
/// while `tasks` is enabled, and `ProcessRefreshKind::nothing()` leaves it
/// enabled — it resets every other attribute. The descendant walk would then
/// sum each thread's `memory()`, which reports the whole process's resident
/// set, so a node's reported memory grew with its thread count instead of its
/// RSS (#3546).
fn metrics_refresh_kind() -> sysinfo::ProcessRefreshKind {
    sysinfo::ProcessRefreshKind::nothing()
        .with_cpu()
        .with_memory()
        .with_disk_usage()
        .without_tasks()
}

/// Parent -> children edges for every process in `sys`.
pub(crate) fn child_process_map(sys: &sysinfo::System) -> HashMap<sysinfo::Pid, Vec<sysinfo::Pid>> {
    parent_edges(
        sys.processes()
            .iter()
            .map(|(pid, process)| (*pid, process.parent(), process.start_time())),
    )
}

/// Parent -> children edges from `(pid, parent, start_time)` triples.
///
/// A recorded parent pid can be stale: Windows does not re-parent an orphan,
/// so a process whose parent exited still names that pid, and a node spawned
/// later may reuse it. Such an edge can close a cycle (the daemon, whose
/// launching `dora up` has exited, becomes a child of its own node), and the
/// descendant walk then counted the daemon and every sibling under the node.
/// A real child cannot start before its parent, so an edge to an older
/// process is dropped. Start times have one-second resolution, so a stale
/// edge within the same second survives; [`descendants`] still terminates.
/// A start time of `0` means unknown (sysinfo reports it for a process it
/// cannot open on Windows), so such a child keeps its edge.
fn parent_edges(
    processes: impl IntoIterator<Item = (sysinfo::Pid, Option<sysinfo::Pid>, u64)>,
) -> HashMap<sysinfo::Pid, Vec<sysinfo::Pid>> {
    let processes: Vec<_> = processes.into_iter().collect();
    let start_times: HashMap<_, _> = processes.iter().map(|&(pid, _, t)| (pid, t)).collect();
    let mut children_map: HashMap<sysinfo::Pid, Vec<sysinfo::Pid>> = HashMap::new();
    for (pid, parent, start) in processes {
        let Some(parent) = parent else { continue };
        if start != 0 && start_times.get(&parent).is_some_and(|&p| start < p) {
            continue;
        }
        children_map.entry(parent).or_default().push(pid);
    }
    children_map
}

/// CPU and memory of `pid` plus every descendant in `children_map`, together
/// with the disk deltas of the same set. Returns `None` when `sys` holds no
/// entry for `pid`.
///
/// CPU and memory are instantaneous readings, so every process contributes;
/// disk I/O is a delta, so [`DiskDelta`] decides which ones may.
fn aggregate_process_tree(
    sys: &sysinfo::System,
    children_map: &HashMap<sysinfo::Pid, Vec<sysinfo::Pid>>,
    previous_processes: &HashMap<sysinfo::Pid, u64>,
    pid: sysinfo::Pid,
) -> Option<(f32, u64, DiskDelta)> {
    let process = sys.process(pid)?;
    let mut cpu_usage = process.cpu_usage();
    let mut memory_bytes = process.memory();
    let mut disk = DiskDelta::default();
    disk.add(previous_processes, pid, process);

    for child_pid in descendants(children_map, pid) {
        if let Some(child) = sys.process(child_pid) {
            cpu_usage += child.cpu_usage();
            memory_bytes += child.memory();
            disk.add(previous_processes, child_pid, child);
        }
    }

    Some((cpu_usage, memory_bytes, disk))
}

/// Every descendant of `root` in `children_map`, each listed once.
///
/// The edges can contain a cycle (see [`parent_edges`]), so the walk keeps a
/// visited set; without it a cycle looped forever while growing the stack.
pub(crate) fn descendants(
    children_map: &HashMap<sysinfo::Pid, Vec<sysinfo::Pid>>,
    root: sysinfo::Pid,
) -> Vec<sysinfo::Pid> {
    let mut visited = HashSet::from([root]);
    let mut found = Vec::new();
    let mut stack = vec![root];
    while let Some(parent) = stack.pop() {
        for &child in children_map.get(&parent).into_iter().flatten() {
            if visited.insert(child) {
                found.push(child);
                stack.push(child);
            }
        }
    }
    found
}

/// Every descendant of an exited `root` process, bounded by the leader's recorded start time.
///
/// On Windows, child processes retain their parent PID even after the parent exits,
/// and the OS does not re-parent them. If an unrelated process originally had `root`
/// as its PID before this node was spawned, that stale child still lists `root` as
/// its parent.
///
/// To filter out stale children, direct children of `root` must have started at or
/// after `root_start_time` (unless start time is 0/unknown), and must never include
/// `own_pid`. Descendants below direct children are already protected by [`parent_edges`]
/// because their parents are still alive in `processes`.
#[cfg_attr(unix, allow(dead_code))]
pub(crate) fn bounded_descendants_for_exited_root(
    processes: impl IntoIterator<Item = (sysinfo::Pid, Option<sysinfo::Pid>, u64)>,
    root: sysinfo::Pid,
    root_start_time: u64,
    own_pid: sysinfo::Pid,
) -> Vec<sysinfo::Pid> {
    let processes: Vec<_> = processes.into_iter().collect();
    let start_times: HashMap<_, _> = processes.iter().map(|&(pid, _, t)| (pid, t)).collect();
    let children_map = parent_edges(processes);

    let mut visited = HashSet::from([root, own_pid]);
    let mut found = Vec::new();
    let mut stack = Vec::new();

    // Direct children of `root` must start at or after `root_start_time` and not be `own_pid`.
    for &child in children_map.get(&root).into_iter().flatten() {
        if child == own_pid {
            continue;
        }
        let child_start = start_times.get(&child).copied().unwrap_or(0);
        if child_start != 0 && root_start_time != 0 && child_start < root_start_time {
            continue;
        }
        if visited.insert(child) {
            found.push(child);
            stack.push(child);
        }
    }

    // Traverse deeper descendants (their edges were already checked by parent_edges).
    while let Some(parent) = stack.pop() {
        for &child in children_map.get(&parent).into_iter().flatten() {
            if visited.insert(child) {
                found.push(child);
                stack.push(child);
            }
        }
    }

    found
}

/// Collect and send metrics in the background. Errors are returned to the
/// caller (the spawned task logs them).
pub(crate) async fn collect_and_send_metrics_bg(
    dataflows: Vec<DataflowMetricsSnapshot>,
    metrics_state: Arc<tokio::sync::Mutex<MetricsState>>,
    sender: coordinator::CoordinatorSender,
    daemon_id: DaemonId,
    clock: Arc<uhlc::HLC>,
) -> eyre::Result<()> {
    use dora_message::daemon_to_coordinator::NodeMetrics;
    use sysinfo::{Pid, ProcessesToUpdate};

    let has_any_running = dataflows
        .iter()
        .any(|df| df.nodes.iter().any(|n| n.pid.is_some()));

    // Refresh sysinfo on a blocking thread if any nodes are running. The owned
    // guard is held for the whole collection, so a tick that lands while the
    // previous one is still running fails `try_lock_owned` and skips its cycle
    // instead of starting a second full scan from an empty `System`.
    //
    // Taking the whole `MetricsState` (see its docs) keeps each delta together
    // with the window and the observed-process set that make it meaningful.
    // Dividing by that measured window rather than a constant also fixes a
    // catch-up cycle, which spans ~2 intervals but was divided by one.
    //
    // A cycle with no running nodes deliberately leaves the state untouched
    // rather than clearing it: nothing refreshed, so the stored baseline still
    // describes the stored `System`, and the next refresh's delta and window
    // both simply span the longer gap.
    let mut collection = None;
    let (refreshed_state, refresh_window, previous_processes) = if has_any_running {
        let Ok(mut guard) = metrics_state.try_lock_owned() else {
            tracing::debug!("metrics: skipping, previous collection still running");
            return Ok(());
        };
        let MetricsState {
            system,
            last_refresh,
            processes: previous_processes,
        } = std::mem::take(&mut *guard);
        collection = Some(guard);
        let refresh_kind = metrics_refresh_kind();
        match tokio::task::spawn_blocking(move || {
            let mut system = system;
            system.refresh_processes_specifics(ProcessesToUpdate::All, true, refresh_kind);
            // Snapshot here rather than after the `await`: it is derived purely
            // from `system`, so it belongs on the blocking thread with the
            // refresh instead of on a reactor thread.
            let processes = snapshot_processes(&system);
            (system, processes)
        })
        .await
        {
            Ok((system, processes)) => {
                let now = Instant::now();
                let window = last_refresh.map(|prev| now.saturating_duration_since(prev));
                (
                    Some(MetricsState {
                        system,
                        last_refresh: Some(now),
                        processes,
                    }),
                    window,
                    previous_processes,
                )
            }
            Err(e) => {
                tracing::error!("sysinfo refresh panicked: {e}");
                // The `System` and every baseline it held are gone. The `take`
                // above already left an empty state behind, so the next refresh
                // starts over as a first sample; report nothing this cycle.
                (None, None, HashMap::new())
            }
        }
    } else {
        (None, None, HashMap::new())
    };

    for df in &dataflows {
        let mut metrics = BTreeMap::new();

        if let Some(state) = &refreshed_state {
            let sys = &state.system;
            // Pre-build parent->children map once per refresh.
            let children_map = child_process_map(sys);

            for node in &df.nodes {
                if let Some(pid_arc) = node.pid.as_ref() {
                    // Load `spawned_at` before `pid`: `spawn_inner` publishes
                    // the PID first, so seeing a non-zero `spawned_at` here
                    // guarantees the `pid` load below is that incarnation's
                    // (or a later one's), never its predecessor's
                    // (dora-rs/dora#4271).
                    let spawned_at = node.spawned_at.load(atomic::Ordering::Acquire);
                    let pid = pid_arc.load(atomic::Ordering::Acquire);
                    let sys_pid = Pid::from_u32(pid);
                    // `pid` keeps the exited process's value while the node
                    // is in restart backoff or after a failed respawn, and
                    // the OS may have recycled it into an unrelated process.
                    // `spawned_at` is `0` exactly then (reset in
                    // `restart_loop`, set only after a successful spawn), so
                    // leave the node to the second pass (dora-rs/dora#4196).
                    //
                    // This deliberately does not compare the process's start
                    // time against `spawned_at`: sysinfo derives start times
                    // from a boot time read once per `System`, so after a
                    // wall-clock step (NTP on a board without an RTC) every
                    // live node would look recycled.
                    if pid == 0 || spawned_at == 0 {
                        continue;
                    }
                    if let Some((cpu_usage, memory_bytes, disk)) =
                        aggregate_process_tree(sys, &children_map, &previous_processes, sys_pid)
                    {
                        let disk_window = disk.window(refresh_window);

                        let restart_count = node.restart_count.load(atomic::Ordering::Acquire);
                        let status = node.live_status();

                        metrics.insert(
                            node.node_id.clone(),
                            NodeMetrics {
                                pid,
                                cpu_usage,
                                memory_bytes,
                                disk_read_bytes: disk_rate_bytes_per_sec(disk.read, disk_window),
                                disk_write_bytes: disk_rate_bytes_per_sec(
                                    disk.written,
                                    disk_window,
                                ),
                                restart_count,
                                broken_inputs: node.broken_inputs.clone(),
                                status,
                                pending_messages: node.pending_messages,
                            },
                        );
                    }
                }
            }
        }

        // Second pass: report nodes without a running process.
        for node in &df.nodes {
            if !metrics.contains_key(&node.node_id) {
                let restart_count = node.restart_count.load(atomic::Ordering::Acquire);
                let (status, broken_inputs) = if node.pid.is_none() {
                    // A dynamic node: no process for the first pass to sample,
                    // and not daemon-restarted (`restarts_disabled` is set at
                    // subscribe time on every inputless source node, so it must
                    // not short-circuit dynamic nodes to `Failed`). Once it has
                    // reported it gets a row; clean `OutputsDone` moves it to
                    // `Stopped` and an abrupt disconnect moves it to `Failed`
                    // so `dora doctor` catches crashes.
                    let Some(health) = node.self_reported_health else {
                        continue;
                    };
                    match health {
                        ReportedHealthSnapshot::Exited => (
                            dora_message::daemon_to_coordinator::NodeStatus::Stopped,
                            Vec::new(),
                        ),
                        ReportedHealthSnapshot::Failed => (
                            dora_message::daemon_to_coordinator::NodeStatus::Failed,
                            Vec::new(),
                        ),
                        ReportedHealthSnapshot::Healthy | ReportedHealthSnapshot::Degraded => {
                            (node.live_status(), node.broken_inputs.clone())
                        }
                    }
                } else if node.restarts_disabled {
                    (
                        dora_message::daemon_to_coordinator::NodeStatus::Failed,
                        Vec::new(),
                    )
                } else if restart_count > 0 || node.spawned_at.load(atomic::Ordering::Acquire) == 0
                {
                    (
                        dora_message::daemon_to_coordinator::NodeStatus::Restarting,
                        Vec::new(),
                    )
                } else {
                    continue;
                };
                metrics.insert(
                    node.node_id.clone(),
                    NodeMetrics {
                        pid: 0,
                        cpu_usage: 0.0,
                        memory_bytes: 0,
                        disk_read_bytes: None,
                        disk_write_bytes: None,
                        restart_count,
                        broken_inputs,
                        status,
                        pending_messages: node.pending_messages,
                    },
                );
            }
        }

        if !metrics.is_empty() {
            let network = {
                let bs = df.net_bytes_sent.load(atomic::Ordering::Relaxed);
                let br = df.net_bytes_received.load(atomic::Ordering::Relaxed);
                let ms = df.net_messages_sent.load(atomic::Ordering::Relaxed);
                let mr = df.net_messages_received.load(atomic::Ordering::Relaxed);
                let pf = df.net_publish_failures.load(atomic::Ordering::Relaxed);
                if bs > 0 || br > 0 || ms > 0 || mr > 0 || pf > 0 {
                    Some(dora_message::daemon_to_coordinator::NetworkMetrics {
                        bytes_sent: bs,
                        bytes_received: br,
                        messages_sent: ms,
                        messages_received: mr,
                        publish_failures: pf,
                    })
                } else {
                    None
                }
            };
            let msg = match serde_json::to_vec(&Timestamped {
                inner: CoordinatorRequest::Event {
                    daemon_id: daemon_id.clone(),
                    event: DaemonEvent::NodeMetrics {
                        dataflow_id: df.dataflow_id,
                        metrics,
                        network,
                    },
                },
                timestamp: clock.new_timestamp(),
            }) {
                Ok(msg) => msg,
                // Skip this dataflow's batch rather than `?`-returning: an early
                // return here would bypass the `System` restore below, leaving
                // the shared metrics `System` (moved out via `mem::take`) empty
                // until the next successful collection repopulates it.
                // Serialization of this structure is effectively infallible, so
                // this is defense-in-depth — `continue` just keeps the cleanup
                // path unconditional against any future error here. Matches the
                // `send_event` failure handling just below.
                Err(e) => {
                    tracing::warn!("failed to serialize metrics for dataflow: {e}");
                    continue;
                }
            };
            if let Err(e) = sender.send_event(&msg).await {
                tracing::warn!("failed to send metrics for dataflow: {e}");
                continue;
            }
        }
    }

    // Return the refreshed System and its matching baseline to the shared mutex
    // for the next cycle; dropping the guard then lets the next one start.
    if let (Some(state), Some(guard)) = (refreshed_state, collection.as_mut()) {
        **guard = state;
    }

    Ok(())
}

impl Daemon {
    /// Snapshot running dataflow state and spawn metrics collection as a
    /// background task so it never blocks the event loop.
    pub(crate) fn spawn_metrics_collection(&self) {
        let sender = match &self.coordinator_sender {
            Some(s) => s.clone(),
            None => return,
        };

        // Snapshot per-dataflow data needed for metrics.
        let dataflow_snapshots: Vec<DataflowMetricsSnapshot> = self
            .running
            .iter()
            .map(|(id, df)| DataflowMetricsSnapshot {
                dataflow_id: *id,
                nodes: df
                    .running_nodes
                    .iter()
                    .map(|(nid, rn)| NodeSnapshot {
                        node_id: nid.clone(),
                        pid: rn.pid.clone(),
                        spawned_at: rn.spawned_at.clone(),
                        restart_count: rn.restart_count.clone(),
                        restarts_disabled: rn.restarts_disabled(),
                        self_reported_health: df.self_reported_health.get(nid).map(|report| {
                            let dynamic_exit = if rn.pid.is_none() {
                                report.exit_state.or_else(|| {
                                    df.subscribe_channels
                                        .get(nid)
                                        .is_some_and(|ch| ch.is_closed())
                                        .then_some(
                                            crate::running_dataflow::DynamicExitKind::Disconnected,
                                        )
                                })
                            } else {
                                None
                            };
                            match dynamic_exit {
                                Some(crate::running_dataflow::DynamicExitKind::Clean) => {
                                    ReportedHealthSnapshot::Exited
                                }
                                Some(crate::running_dataflow::DynamicExitKind::Disconnected) => {
                                    ReportedHealthSnapshot::Failed
                                }
                                None if report.degraded_reason.is_some() => {
                                    ReportedHealthSnapshot::Degraded
                                }
                                None => ReportedHealthSnapshot::Healthy,
                            }
                        }),
                        broken_inputs: df
                            .broken_inputs
                            .keys()
                            .filter(|(n, _)| n == nid)
                            .map(|(_, d)| d.to_string())
                            .collect(),
                        pending_messages: df
                            .pending_messages
                            .get(nid)
                            .map(|c| c.load(atomic::Ordering::Relaxed))
                            .unwrap_or(0),
                    })
                    .collect(),
                net_bytes_sent: df.net_bytes_sent.clone(),
                net_bytes_received: df.net_bytes_received.clone(),
                net_messages_sent: df.net_messages_sent.clone(),
                net_messages_received: df.net_messages_received.clone(),
                net_publish_failures: df.net_publish_failures.clone(),
            })
            .collect();

        let metrics_state = self.metrics_state.clone();
        let daemon_id = self.daemon_id.clone();
        let clock = self.clock.clone();

        tokio::spawn(async move {
            if let Err(e) = collect_and_send_metrics_bg(
                dataflow_snapshots,
                metrics_state,
                sender,
                daemon_id,
                clock,
            )
            .await
            {
                tracing::warn!("metrics collection failed: {e}");
            }
        });
    }
}

#[cfg(test)]
mod descendant_tests {
    use super::*;
    use sysinfo::Pid;

    /// Edges from `(pid, parent, start_time)`.
    fn edges(processes: &[(u32, Option<u32>, u64)]) -> HashMap<Pid, Vec<Pid>> {
        parent_edges(
            processes
                .iter()
                .map(|&(p, parent, t)| (Pid::from_u32(p), parent.map(Pid::from_u32), t)),
        )
    }

    fn sorted(mut pids: Vec<Pid>) -> Vec<u32> {
        pids.sort();
        pids.into_iter().map(Pid::as_u32).collect()
    }

    #[test]
    fn walks_a_plain_tree() {
        let children = edges(&[
            (1, None, 1),
            (2, Some(1), 2),
            (3, Some(1), 2),
            (4, Some(2), 3),
        ]);
        assert_eq!(sorted(descendants(&children, Pid::from_u32(1))), [2, 3, 4]);
    }

    /// Node 10 reused the pid of the daemon's (20) exited parent, so the
    /// recorded parents read node -> daemon -> node. The daemon started
    /// first, so it is not the node's child.
    #[test]
    fn drops_a_stale_parent_edge_to_an_older_process() {
        let children = edges(&[
            (10, Some(20), 200),
            (20, Some(10), 100),
            (30, Some(20), 150),
        ]);
        assert!(descendants(&children, Pid::from_u32(10)).is_empty());
        assert_eq!(sorted(descendants(&children, Pid::from_u32(20))), [10, 30]);
    }

    /// Start times cannot tell same-second processes apart, so the cycle
    /// stays; the walk still ends and lists each process once, never the
    /// root itself.
    #[test]
    fn a_cycle_ends_and_lists_each_process_once() {
        let children = edges(&[(1, Some(2), 5), (2, Some(1), 5), (3, Some(2), 5)]);
        assert_eq!(sorted(descendants(&children, Pid::from_u32(1))), [2, 3]);
    }

    /// sysinfo reports a start time of `0` for a process it cannot open
    /// (Windows), which is unknown, not older than its parent: the child and
    /// its own children stay counted.
    #[test]
    fn a_child_with_an_unknown_start_time_keeps_its_edge() {
        let children = edges(&[(1, None, 5), (2, Some(1), 0), (3, Some(2), 6)]);
        assert_eq!(sorted(descendants(&children, Pid::from_u32(1))), [2, 3]);
    }
}

#[cfg(test)]
mod disk_rate_tests {
    use super::*;

    /// A collection must hold the metrics state for as long as it runs, so a
    /// tick that lands meanwhile skips its cycle rather than starting a
    /// second full scan from an empty `System`.
    ///
    /// The running collection is a real one, held up in `send_event` by a
    /// full coordinator channel; on the old code the state was already free
    /// again at that point.
    #[tokio::test(flavor = "multi_thread")]
    async fn a_running_collection_holds_the_state_until_it_is_done() {
        let state = Arc::new(tokio::sync::Mutex::new(MetricsState::default()));
        let clock = Arc::new(uhlc::HLC::default());
        let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
        let this_process = || {
            vec![DataflowMetricsSnapshot {
                dataflow_id: DataflowId::new_v4(),
                nodes: vec![NodeSnapshot {
                    node_id: NodeId::from("node".to_string()),
                    pid: Some(Arc::new(AtomicU32::new(std::process::id()))),
                    // Non-zero: the node has a live incarnation.
                    spawned_at: Arc::new(AtomicU64::new(1)),
                    restart_count: Arc::default(),
                    restarts_disabled: false,
                    self_reported_health: None,
                    broken_inputs: Vec::new(),
                    pending_messages: 0,
                }],
                net_bytes_sent: Arc::default(),
                net_bytes_received: Arc::default(),
                net_messages_sent: Arc::default(),
                net_messages_received: Arc::default(),
                net_publish_failures: Arc::default(),
            }]
        };

        // Fill the coordinator channel so the next send blocks.
        let mut queued = 0;
        while tokio::time::timeout(Duration::from_millis(50), sender.send_event(b"null"))
            .await
            .is_ok()
        {
            queued += 1;
        }

        let running = tokio::spawn(collect_and_send_metrics_bg(
            this_process(),
            state.clone(),
            sender.clone(),
            DaemonId::new(None),
            clock.clone(),
        ));
        // Wait until it has refreshed and is blocked sending its metrics.
        let deadline = Instant::now() + Duration::from_secs(10);
        while state.try_lock().is_ok() {
            assert!(
                Instant::now() < deadline,
                "the collection never took the metrics state"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(
            state.try_lock().is_err(),
            "the metrics state was released while the collection was still sending"
        );

        // A tick now skips: it finishes at once without queueing anything.
        tokio::time::timeout(
            Duration::from_secs(5),
            collect_and_send_metrics_bg(
                this_process(),
                state.clone(),
                sender.clone(),
                DaemonId::new(None),
                clock.clone(),
            ),
        )
        .await
        .expect("an overlapping tick must skip, not wait")
        .unwrap();

        // Draining lets the running collection finish and release the state.
        for _ in 0..queued {
            sent.recv().await.unwrap();
        }
        running.await.unwrap().unwrap();
        assert!(
            sent.recv().await.is_some(),
            "the running collection's metrics"
        );
        assert!(
            sent.try_recv().is_err(),
            "the overlapping tick must not have sent anything"
        );
        assert!(state.try_lock().is_ok());
    }

    #[test]
    fn no_baseline_reports_no_rate() {
        // First sample: no prior refresh, so no measurement window.
        assert_eq!(disk_rate_bytes_per_sec(10_000_000, None), None);
    }

    #[test]
    fn near_zero_window_reports_no_rate() {
        // A window below the floor would explode into a spurious spike.
        assert_eq!(
            disk_rate_bytes_per_sec(10_000_000, Some(Duration::from_millis(1))),
            None
        );
    }

    #[test]
    fn divides_by_the_actual_window_not_a_constant() {
        // 8 MB observed over a 4 s window (e.g. one skipped cycle) is 2 MB/s —
        // the old constant-2s divisor would have reported 4 MB/s.
        assert_eq!(
            disk_rate_bytes_per_sec(8_000_000, Some(Duration::from_secs(4))),
            Some(2_000_000)
        );
        // The steady-state 2 s window is unchanged.
        assert_eq!(
            disk_rate_bytes_per_sec(4_000_000, Some(Duration::from_secs(2))),
            Some(2_000_000)
        );
    }

    #[test]
    fn only_processes_seen_last_refresh_have_a_baseline() {
        let previous = HashMap::from([(sysinfo::Pid::from_u32(10), 1_700_000_000)]);

        // Same PID, same start time: `disk_usage()` is a real per-window delta.
        assert!(has_disk_baseline(
            &previous,
            sysinfo::Pid::from_u32(10),
            1_700_000_000
        ));
        // Never seen before — a node from a later dataflow, or a freshly spawned
        // descendant: `disk_usage()` is total-since-start.
        assert!(!has_disk_baseline(
            &previous,
            sysinfo::Pid::from_u32(11),
            1_700_000_000
        ));
        // Same PID, later start time: the PID was recycled, so no baseline.
        assert!(!has_disk_baseline(
            &previous,
            sysinfo::Pid::from_u32(10),
            1_700_000_500
        ));
    }

    #[test]
    fn a_node_with_nothing_summed_has_no_window() {
        let refresh_window = Some(Duration::from_secs(2));

        // Nothing could be summed — the node's own first observation. A valid
        // refresh window must not turn total-since-start bytes into a rate.
        assert_eq!(DiskDelta::default().window(refresh_window), None);

        // Something was summed, so the refresh window is the one it spans, even
        // if a newcomer's bytes were left out of it.
        let summed = DiskDelta {
            any_baseline: true,
            ..Default::default()
        };
        assert_eq!(summed.window(refresh_window), refresh_window);
    }

    #[test]
    fn a_refresh_records_a_baseline_a_previous_one_did_not_have() {
        use sysinfo::{ProcessRefreshKind, ProcessesToUpdate};

        // What `snapshot_processes` writes must be what `has_disk_baseline`
        // accepts, for a real process out of a real `System`.
        let pid = sysinfo::Pid::from_u32(std::process::id());
        let mut system = sysinfo::System::new();
        system.refresh_processes_specifics(
            ProcessesToUpdate::Some(&[pid]),
            true,
            ProcessRefreshKind::nothing().with_disk_usage(),
        );

        let start_time = system
            .process(pid)
            .expect("sysinfo sees the current process")
            .start_time();
        let snapshot = snapshot_processes(&system);

        // This refresh observed us for the first time, so the state it replaced
        // — an empty one, as after a panicked refresh — holds no baseline: the
        // `disk_usage()` it just reported is total-since-start, not a delta.
        assert!(!has_disk_baseline(&HashMap::new(), pid, start_time));
        // Having now been recorded, the *next* refresh's delta is a real one.
        assert!(has_disk_baseline(&snapshot, pid, start_time));
    }

    #[test]
    fn bounded_descendants_drops_stale_parent_links() {
        let root = sysinfo::Pid::from_u32(100);
        let daemon = sysinfo::Pid::from_u32(1);
        let root_start = 1000;

        let processes = [
            // Stale orphan that started before root existed (e.g. daemon launched by old dora up)
            (daemon, Some(root), 500),
            // Child of the stale orphan
            (sysinfo::Pid::from_u32(2), Some(daemon), 550),
            // Real direct child of root
            (sysinfo::Pid::from_u32(200), Some(root), 1005),
            // Grandchild through real child
            (
                sysinfo::Pid::from_u32(201),
                Some(sysinfo::Pid::from_u32(200)),
                1010,
            ),
            // Another stale orphan directly naming root
            (sysinfo::Pid::from_u32(300), Some(root), 800),
        ];

        let found = bounded_descendants_for_exited_root(processes, root, root_start, daemon);
        let mut found_pids: Vec<u32> = found.into_iter().map(|p| p.as_u32()).collect();
        found_pids.sort_unstable();

        assert_eq!(
            found_pids,
            vec![200, 201],
            "must only return descendants that started at or after root and never own_pid"
        );
    }
}

/// Regression tests for #3546: on Linux, sysinfo reports every thread of a
/// process as its own process parented to it unless the refresh says
/// otherwise, so the descendant walk counted a node's RSS once per thread.
#[cfg(test)]
#[cfg(target_os = "linux")]
mod process_tree_tests {
    use super::*;
    use std::{
        process::{Command, Stdio},
        sync::{
            Arc,
            atomic::{AtomicBool, Ordering as AtomicOrdering},
        },
        thread,
        time::{Duration, Instant},
    };

    /// The Linux thread ids of the current process, from `/proc/self/task`.
    fn own_thread_ids() -> Vec<sysinfo::Pid> {
        std::fs::read_dir("/proc/self/task")
            .expect("read /proc/self/task")
            .map(|entry| {
                let tid = entry
                    .expect("read a thread entry")
                    .file_name()
                    .to_string_lossy()
                    .parse()
                    .expect("thread id is numeric");
                sysinfo::Pid::from_u32(tid)
            })
            .collect()
    }

    fn refresh_all() -> sysinfo::System {
        let mut system = sysinfo::System::new();
        system.refresh_processes_specifics(
            sysinfo::ProcessesToUpdate::All,
            true,
            metrics_refresh_kind(),
        );
        system
    }

    /// Run `body` while `count` extra threads of this process spin. Spawning
    /// them explicitly keeps the test independent of the harness's own thread
    /// count — `--test-threads=1` runs tests on the main thread alone — and
    /// gives the process a non-zero CPU delta between two refreshes.
    fn with_busy_threads<F: FnOnce()>(count: usize, body: F) {
        let stop = Arc::new(AtomicBool::new(false));
        let handles: Vec<_> = (0..count)
            .map(|_| {
                let stop = stop.clone();
                thread::spawn(move || {
                    let mut spin = 0u64;
                    while !stop.load(AtomicOrdering::Relaxed) {
                        spin = std::hint::black_box(spin.wrapping_add(1));
                    }
                })
            })
            .collect();

        // Wait for the threads to exist before refreshing, so the refresh
        // cannot race their creation.
        let deadline = Instant::now() + Duration::from_secs(10);
        while own_thread_ids().len() <= count {
            assert!(Instant::now() < deadline, "the extra threads did not start");
            thread::sleep(Duration::from_millis(5));
        }

        body();

        stop.store(true, AtomicOrdering::Relaxed);
        for handle in handles {
            handle.join().expect("busy thread panicked");
        }
    }

    #[test]
    fn a_node_is_counted_once_however_many_threads_it_runs() {
        with_busy_threads(3, || {
            let own_pid = sysinfo::Pid::from_u32(std::process::id());
            let thread_ids = own_thread_ids();
            assert!(thread_ids.len() > 1, "expected a multi-threaded process");

            // `cpu_usage()` is a delta against the previous refresh, and sysinfo
            // skips it while both previous tick counts are still zero — it needs
            // a first sample to subtract. A freshly spawned process can report
            // 0.0 for its first one or two refreshes, so keep sampling instead
            // of assuming one interval is enough.
            let mut system = refresh_all();
            let deadline = Instant::now() + Duration::from_secs(10);
            loop {
                // The node itself is still sampled: excluding threads must not
                // take CPU or memory with it.
                let process = system.process(own_pid).expect("the node is refreshed");
                assert!(process.memory() > 0, "the node's memory is still reported");
                if process.cpu_usage() > 0.0 {
                    break;
                }
                assert!(
                    Instant::now() < deadline,
                    "the node's CPU was never reported"
                );
                thread::sleep(sysinfo::MINIMUM_CPU_UPDATE_INTERVAL);
                system.refresh_processes_specifics(
                    sysinfo::ProcessesToUpdate::All,
                    true,
                    metrics_refresh_kind(),
                );
            }

            // Every thread is a task of this process, not a process of its own,
            // so the descendant walk cannot add the node's RSS once per thread.
            let children = child_process_map(&system);
            let kids = children.get(&own_pid).cloned().unwrap_or_default();
            for tid in &thread_ids {
                assert!(
                    !kids.contains(tid),
                    "thread {tid:?} of {own_pid:?} is reported as its own process"
                );
            }
        });
    }

    #[test]
    fn a_single_threaded_node_is_aggregated_once() {
        let mut child = Command::new("sleep")
            .arg("300")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("failed to spawn sleep");
        let pid = sysinfo::Pid::from_u32(child.id());

        // `sleep` is single-threaded and spawns nothing, so its process tree is
        // exactly one process and the aggregate is that process's own RSS.
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut system = sysinfo::System::new();
        let measured = loop {
            system.refresh_processes_specifics(
                sysinfo::ProcessesToUpdate::All,
                true,
                metrics_refresh_kind(),
            );
            let children = child_process_map(&system);
            if let Some((cpu_usage, memory_bytes, _disk)) =
                aggregate_process_tree(&system, &children, &HashMap::new(), pid)
            {
                let own = system.process(pid).expect("the node is refreshed").memory();
                break (cpu_usage, memory_bytes, own);
            }
            assert!(
                Instant::now() < deadline,
                "sysinfo never saw the sleep process"
            );
            thread::sleep(Duration::from_millis(10));
        };

        let _ = child.kill();
        let _ = child.wait();

        let (_cpu_usage, memory_bytes, own_memory) = measured;
        assert!(own_memory > 0, "the node's memory is reported");
        assert_eq!(
            memory_bytes, own_memory,
            "a single-threaded node must be counted exactly once"
        );
    }
}

#[cfg(test)]
mod stale_pid_tests {
    use super::*;
    use dora_message::daemon_to_coordinator::{NodeMetrics, NodeStatus};

    /// Run one metrics collection for a single node whose `pid` is the test
    /// process itself and return what it reported for that node.
    async fn sample_own_process(spawned_at: u64, restart_count: u32) -> NodeMetrics {
        collect_once(NodeSnapshot {
            spawned_at: Arc::new(AtomicU64::new(spawned_at)),
            restart_count: Arc::new(AtomicU32::new(restart_count)),
            ..node_snapshot(Some(std::process::id()), None)
        })
        .await
        .expect("metrics for the node")
    }

    /// dora-rs/dora#4196: a node in restart backoff whose stale PID now names
    /// a live, unrelated process (here: the test process itself) must be
    /// reported as `Restarting`, not as that process `Running`.
    ///
    /// This holds both on the first crash (`restart_count == 0`, during backoff
    /// prior to attempt 1) and on subsequent restart attempts (`restart_count > 0`).
    #[tokio::test]
    async fn a_stale_pid_in_backoff_reports_restarting() {
        let initial_crash = sample_own_process(0, 0).await;
        assert_eq!(initial_crash.status, NodeStatus::Restarting);
        assert_eq!(
            initial_crash.pid, 0,
            "the stale PID must not be reported on initial crash"
        );

        let subsequent_crash = sample_own_process(0, 1).await;
        assert_eq!(subsequent_crash.status, NodeStatus::Restarting);
        assert_eq!(
            subsequent_crash.pid, 0,
            "the stale PID must not be reported on subsequent crash"
        );
    }

    /// A live node must stay `Running` even when its process's start time is
    /// far older than `spawned_at`, as after a forward wall-clock step on a
    /// board without an RTC: sysinfo's start times keep the stale boot time.
    #[tokio::test]
    async fn a_live_node_after_a_clock_step_reports_running() {
        let an_hour_ahead = crate::node_communication::current_millis() + 3_600_000;
        let node = sample_own_process(an_hour_ahead, 1).await;
        assert_eq!(node.status, NodeStatus::Running);
        assert_eq!(node.pid, std::process::id());
    }

    /// Dynamic nodes have no process spawned by the daemon (`pid: None`) and
    /// must not be falsely reported as `Restarting`.
    #[tokio::test]
    async fn a_dynamic_node_without_pid_is_not_reported_as_restarting() {
        let state = Arc::new(tokio::sync::Mutex::new(MetricsState::default()));
        let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
        let node_id = NodeId::from("dynamic_node".to_string());
        let snapshot = vec![DataflowMetricsSnapshot {
            dataflow_id: DataflowId::new_v4(),
            nodes: vec![NodeSnapshot {
                node_id,
                pid: None,
                spawned_at: Arc::new(AtomicU64::new(0)),
                restart_count: Arc::new(AtomicU32::new(0)),
                restarts_disabled: false,
                self_reported_health: None,
                broken_inputs: Vec::new(),
                pending_messages: 0,
            }],
            net_bytes_sent: Arc::default(),
            net_bytes_received: Arc::default(),
            net_messages_sent: Arc::default(),
            net_messages_received: Arc::default(),
            net_publish_failures: Arc::default(),
        }];

        collect_and_send_metrics_bg(
            snapshot,
            state,
            sender,
            DaemonId::new(None),
            Arc::new(uhlc::HLC::default()),
        )
        .await
        .unwrap();

        assert_eq!(
            sent.recv().await,
            None,
            "dynamic nodes without a PID must not be reported as Restarting"
        );
    }

    /// A spawned node not in restart backoff (`spawned_at > 0, restart_count == 0`)
    /// whose process is missing from the system refresh (e.g. during a refresh failure)
    /// must not be falsely reported as `Restarting`.
    #[tokio::test]
    async fn a_spawned_node_not_in_backoff_is_not_reported_as_restarting_when_process_missing() {
        let state = Arc::new(tokio::sync::Mutex::new(MetricsState::default()));
        let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
        let node_id = NodeId::from("live_node".to_string());
        let unused_pid = 99_999_999;
        let snapshot = vec![DataflowMetricsSnapshot {
            dataflow_id: DataflowId::new_v4(),
            nodes: vec![NodeSnapshot {
                node_id,
                pid: Some(Arc::new(AtomicU32::new(unused_pid))),
                spawned_at: Arc::new(AtomicU64::new(1)),
                restart_count: Arc::new(AtomicU32::new(0)),
                restarts_disabled: false,
                self_reported_health: None,
                broken_inputs: Vec::new(),
                pending_messages: 0,
            }],
            net_bytes_sent: Arc::default(),
            net_bytes_received: Arc::default(),
            net_messages_sent: Arc::default(),
            net_messages_received: Arc::default(),
            net_publish_failures: Arc::default(),
        }];

        collect_and_send_metrics_bg(
            snapshot,
            state,
            sender,
            DaemonId::new(None),
            Arc::new(uhlc::HLC::default()),
        )
        .await
        .unwrap();

        assert_eq!(
            sent.recv().await,
            None,
            "a spawned node with spawned_at > 0 must not be reported as Restarting in the second pass"
        );
    }

    fn node_snapshot(
        pid: Option<u32>,
        self_reported_health: Option<ReportedHealthSnapshot>,
    ) -> NodeSnapshot {
        NodeSnapshot {
            node_id: NodeId::from("node".to_string()),
            pid: pid.map(|pid| Arc::new(AtomicU32::new(pid))),
            spawned_at: Arc::new(AtomicU64::new(u64::from(pid.is_some()))),
            restart_count: Arc::new(AtomicU32::new(0)),
            restarts_disabled: false,
            self_reported_health,
            broken_inputs: Vec::new(),
            pending_messages: 0,
        }
    }

    /// Run one metrics collection for `node` and return what it reported for
    /// it, or `None` if no metrics were sent for the dataflow.
    async fn collect_once(node: NodeSnapshot) -> Option<NodeMetrics> {
        let state = Arc::new(tokio::sync::Mutex::new(MetricsState::default()));
        let (sender, mut sent) = coordinator::CoordinatorSender::for_test();
        let node_id = node.node_id.clone();
        let snapshot = vec![DataflowMetricsSnapshot {
            dataflow_id: DataflowId::new_v4(),
            nodes: vec![node],
            net_bytes_sent: Arc::default(),
            net_bytes_received: Arc::default(),
            net_messages_sent: Arc::default(),
            net_messages_received: Arc::default(),
            net_publish_failures: Arc::default(),
        }];
        collect_and_send_metrics_bg(
            snapshot,
            state,
            sender,
            DaemonId::new(None),
            Arc::new(uhlc::HLC::default()),
        )
        .await
        .unwrap();

        let msg = sent.recv().await?;
        let envelope: serde_json::Value = serde_json::from_str(&msg).unwrap();
        let msg: Timestamped<CoordinatorRequest> =
            serde_json::from_value(envelope["params"].clone()).unwrap();
        let CoordinatorRequest::Event {
            event: DaemonEvent::NodeMetrics { mut metrics, .. },
            ..
        } = msg.inner
        else {
            panic!("expected a NodeMetrics event");
        };
        metrics.remove(&node_id)
    }

    #[tokio::test]
    async fn self_reported_degraded_surfaces_as_node_status_degraded() {
        let nm = collect_once(node_snapshot(
            Some(std::process::id()),
            Some(ReportedHealthSnapshot::Degraded),
        ))
        .await
        .expect("metrics for the node");
        assert_eq!(nm.status, NodeStatus::Degraded);
    }

    /// A dynamic node has no pid, so the process pass never sees it. Its own
    /// `Degraded` report must still reach `dora node list`: bridge nodes, the
    /// reason the request exists, often run as dynamic nodes.
    #[tokio::test]
    async fn a_dynamic_node_that_reports_degraded_gets_a_degraded_row() {
        let nm = collect_once(node_snapshot(None, Some(ReportedHealthSnapshot::Degraded)))
            .await
            .expect("a Degraded row for the dynamic node");
        assert_eq!(nm.status, NodeStatus::Degraded);
        assert_eq!(nm.pid, 0);
    }

    /// The coordinator keeps a node's last row until a newer one replaces it,
    /// so a dynamic node that cleared its report must still get a row, or its
    /// old `Degraded` row stays in `dora node list`.
    #[tokio::test]
    async fn a_dynamic_node_that_cleared_its_report_gets_a_running_row() {
        let nm = collect_once(node_snapshot(None, Some(ReportedHealthSnapshot::Healthy)))
            .await
            .expect("a row replacing the old Degraded one");
        assert_eq!(nm.status, NodeStatus::Running);
    }

    /// Once a dynamic node exits cleanly (`OutputsDone`) or disconnects, its
    /// row must switch to `Stopped` rather than staying `Running` (pid 0)
    /// until the dataflow ends.
    #[tokio::test]
    async fn a_dynamic_node_that_exited_gets_a_stopped_row() {
        let nm = collect_once(node_snapshot(None, Some(ReportedHealthSnapshot::Exited)))
            .await
            .expect("a Stopped row replacing the previous Running/Degraded row");
        assert_eq!(nm.status, NodeStatus::Stopped);
        assert_eq!(nm.pid, 0);
        assert!(nm.broken_inputs.is_empty());
    }

    /// A dynamic node that disconnects or crashes without `OutputsDone` must
    /// surface as `Failed` (matching crashed static nodes), so `dora doctor`
    /// fails instead of reporting PASS after a degraded bridge crashes.
    #[tokio::test]
    async fn a_dynamic_node_that_disconnected_gets_a_failed_row() {
        let nm = collect_once(node_snapshot(None, Some(ReportedHealthSnapshot::Failed)))
            .await
            .expect("a Failed row replacing the previous Running/Degraded row");
        assert_eq!(nm.status, NodeStatus::Failed);
        assert_eq!(nm.pid, 0);
        assert!(nm.broken_inputs.is_empty());
    }

    #[tokio::test]
    async fn a_dynamic_node_with_a_timed_out_input_is_degraded_though_it_reports_healthy() {
        let nm = collect_once(NodeSnapshot {
            broken_inputs: vec!["camera/image".to_string()],
            ..node_snapshot(None, Some(ReportedHealthSnapshot::Healthy))
        })
        .await
        .expect("a row for the dynamic node");
        assert_eq!(nm.status, NodeStatus::Degraded);
        assert_eq!(nm.broken_inputs, ["camera/image"]);
    }

    #[tokio::test]
    async fn a_dynamic_node_that_never_reported_still_gets_no_row() {
        assert!(collect_once(node_snapshot(None, None)).await.is_none());
    }

    /// Inputless source nodes (including dynamic sensor/bridge nodes) have
    /// `restarts_disabled = true` set at subscribe time. Because dynamic nodes
    /// are never daemon-restarted (`pid: None`), that flag must not override
    /// their self-reported health with `Failed`.
    #[tokio::test]
    async fn a_source_dynamic_node_with_restarts_disabled_still_reports_degraded() {
        let nm = collect_once(NodeSnapshot {
            restarts_disabled: true,
            ..node_snapshot(None, Some(ReportedHealthSnapshot::Degraded))
        })
        .await
        .expect("a Degraded row for an inputless dynamic node");
        assert_eq!(nm.status, NodeStatus::Degraded);
    }
}
