//! End-to-end regression test for dora-rs/dora#2029.
//!
//! The daemon's coordinator-reconnect path used to drop the whole `Daemon`
//! on a heartbeat timeout / coordinator-send failure, which killed every
//! running node (each `ProcessHandle` kills its process on drop). That
//! silently defeated the transparent-reconnect design of #1996/#1998.
//!
//! This test drives the real CLI stack: it starts a coordinator and a daemon
//! as separate processes, launches a long-running node, then SIGKILLs the
//! coordinator and restarts it on the same port (a persistent redb store lets
//! the new coordinator reload the dataflow record). It asserts that across the
//! reconnect the node process is **the same pid** (never killed + respawned)
//! and **still alive**, and that the coordinator re-adopts the dataflow.
//!
//! Heavyweight (spawns processes, ~30-60s). It lives in the `dora-examples`
//! crate, which the fast PR `cargo test --all` step excludes; run it
//! explicitly with `cargo test -p dora-examples --test daemon-reconnect-e2e`
//! (wired into the nightly daemon-reconnect job).

#![cfg(unix)]

use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Once;
use std::time::{Duration, Instant};

use dora_cli::WsSession;
use dora_message::{cli_to_coordinator::ControlRequest, coordinator_to_cli::ControlRequestReply};
use uuid::Uuid;

static BUILD: Once = Once::new();

fn ensure_built() {
    BUILD.call_once(|| {
        let status = Command::new("cargo")
            .args([
                "build",
                "-p",
                "dora-cli",
                "-p",
                "reconnect-survivor-node",
                "-p",
                "late-dynamic-sender",
                "-p",
                "emit-then-exit-source-node",
                // Cross-daemon coordinator-restart regression (#4515): the
                // producer feeds the observer across two daemons, and the
                // observer records every event it is delivered.
                "-p",
                "multiple-daemons-example-node",
                "-p",
                "event-log-observer-node",
            ])
            .status()
            .expect("failed to run cargo build");
        assert!(status.success(), "failed to build test prerequisites");
    });
}

fn target_dir() -> PathBuf {
    let manifest = env!("CARGO_MANIFEST_DIR");
    std::env::var("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| Path::new(manifest).join("target"))
}

fn bin(name: &str) -> PathBuf {
    let exe = format!("{name}{}", std::env::consts::EXE_SUFFIX);
    let path = target_dir().join("debug").join(exe);
    assert!(
        path.exists(),
        "binary not found: {} (did ensure_built run?)",
        path.display()
    );
    path
}

/// Grab a currently-free TCP port. There is a small TOCTOU window between
/// closing this listener and the coordinator binding it, but it is more than
/// adequate to keep parallel test binaries off each other's ports.
fn free_port() -> u16 {
    std::net::TcpListener::bind("127.0.0.1:0")
        .expect("failed to bind ephemeral port")
        .local_addr()
        .expect("failed to read local addr")
        .port()
}

fn port_open(port: u16) -> bool {
    TcpStream::connect(("127.0.0.1", port)).is_ok()
}

/// `kill -0`: succeeds iff the process exists (and we may signal it).
fn pid_alive(pid: u32) -> bool {
    Command::new("kill")
        .arg("-0")
        .arg(pid.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false)
}

fn read_pids(path: &Path) -> Vec<u32> {
    std::fs::read_to_string(path)
        .unwrap_or_default()
        .lines()
        .filter_map(|l| l.trim().parse().ok())
        .collect()
}

/// Send `signal` (e.g. `-STOP`, `-CONT`) to `pid` via `kill(1)`.
fn signal(pid: u32, sig: &str) {
    let _ = Command::new("kill")
        .arg(sig)
        .arg(pid.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
}

fn log_contains(path: &Path, needle: &str) -> bool {
    std::fs::read_to_string(path)
        .map(|s| s.contains(needle))
        .unwrap_or(false)
}

/// Number of lines in `path` that start with `prefix`. Missing file counts
/// as zero, so this can poll a marker file before the observer created it.
fn count_lines_with_prefix(path: &Path, prefix: &str) -> usize {
    std::fs::read_to_string(path)
        .unwrap_or_default()
        .lines()
        .filter(|l| l.starts_with(prefix))
        .count()
}

/// Machine ids of the daemons currently registered with the coordinator.
/// `Err` while the coordinator is not answering yet.
fn connected_machines(coordinator_port: u16) -> eyre::Result<Vec<String>> {
    let addr: SocketAddr = format!("127.0.0.1:{coordinator_port}").parse().unwrap();
    let session = WsSession::connect(addr)?;
    let data = serde_json::to_vec(&ControlRequest::ConnectedMachines)?;
    let reply_bytes = session.request(&data)?;
    let reply: ControlRequestReply = serde_json::from_slice(&reply_bytes)?;
    match reply {
        ControlRequestReply::ConnectedDaemons(daemons) => Ok(daemons
            .into_iter()
            .filter_map(|d| d.daemon_id.machine_id().map(ToOwned::to_owned))
            .collect()),
        other => eyre::bail!("unexpected reply to ConnectedMachines: {other:?}"),
    }
}

/// Poll `f` until it holds, reporting whether it did within `timeout`. For
/// call sites that need their own cleanup and diagnostics on a miss; the rest
/// want [`wait_until`], which panics instead.
fn wait_for(mut f: impl FnMut() -> bool, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    false
}

fn wait_until(f: impl FnMut() -> bool, timeout: Duration, what: &str) {
    if !wait_for(f, timeout) {
        panic!("timed out after {timeout:?} waiting for: {what}");
    }
}

fn spawn_coordinator(dora: &Path, port: u16, redb: &Path, log: &Path) -> Child {
    // Append so the restarted coordinator's log accumulates alongside the
    // first one's — the reconcile assertion reads the second instance's output.
    let out = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(log)
        .expect("open coord log");
    let err = out.try_clone().expect("clone coord log");
    Command::new(dora)
        .arg("coordinator")
        .arg("--port")
        .arg(port.to_string())
        .arg("--store")
        .arg(format!("redb:{}", redb.display()))
        .stdout(Stdio::from(out))
        .stderr(Stdio::from(err))
        .spawn()
        .expect("failed to spawn coordinator")
}

/// Query the coordinator for the set of `Running` dataflow uuids. Returns an
/// error if the coordinator is unreachable (used while polling for reconnect).
fn list_active(port: u16) -> eyre::Result<Vec<Uuid>> {
    let addr: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
    let session = WsSession::connect(addr)?;
    let data = serde_json::to_vec(&ControlRequest::List)?;
    let reply_bytes = session.request(&data)?;
    let reply: ControlRequestReply = serde_json::from_slice(&reply_bytes)?;
    match reply {
        ControlRequestReply::DataflowList(list) => {
            Ok(list.get_active().into_iter().map(|d| d.uuid).collect())
        }
        other => eyre::bail!("unexpected list reply: {other:?}"),
    }
}

fn dump_logs(coord_log: &Path, daemon_log: &Path) {
    for (label, path) in [("coordinator", coord_log), ("daemon", daemon_log)] {
        eprintln!("--- {label} log ({}) ---", path.display());
        eprintln!("{}", std::fs::read_to_string(path).unwrap_or_default());
    }
}

/// Best-effort teardown that always runs, even on panic.
#[derive(Default)]
struct Cleanup {
    coordinator: Option<Child>,
    daemon: Option<Child>,
    /// A second daemon for the two-daemon coordinator-restart test.
    daemon_b: Option<Child>,
    /// Any node this test drives itself rather than letting the daemon
    /// spawn it — a dynamic node outlives its dataflow by design, so
    /// nothing else will reap it.
    node: Option<Child>,
}

impl Drop for Cleanup {
    fn drop(&mut self) {
        for child in [
            self.node.as_mut(),
            self.daemon_b.as_mut(),
            self.daemon.as_mut(),
            self.coordinator.as_mut(),
        ]
        .into_iter()
        .flatten()
        {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// A node survives a coordinator drop+restore: same pid, still alive, dataflow
/// re-adopted. Regression test for dora-rs/dora#2029.
#[test]
fn node_survives_coordinator_reconnect() {
    ensure_built();

    let dora = bin("dora");
    let node = bin("reconnect-survivor-node");

    let tmp = tempfile::tempdir().expect("create tempdir");
    let pid_file = tmp.path().join("survivor.pid");
    let redb = tmp.path().join("coordinator.redb");
    let coord_log = tmp.path().join("coordinator.log");
    let daemon_log = tmp.path().join("daemon.log");
    let dataflow_yml = tmp.path().join("dataflow.yml");

    std::fs::write(
        &dataflow_yml,
        format!(
            "nodes:\n  \
             - id: survivor\n    \
             path: {node}\n    \
             inputs:\n      \
             tick: dora/timer/millis/300\n    \
             env:\n      \
             DORA_TEST_PID_FILE: {pid}\n",
            node = node.display(),
            pid = pid_file.display(),
        ),
    )
    .expect("write dataflow yml");

    let port = free_port();
    let daemon_listen_port = free_port();

    let mut cleanup = Cleanup::default();

    // 1. Start coordinator + daemon.
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to accept connections",
    );

    let daemon_out = std::fs::File::create(&daemon_log).expect("create daemon log");
    let daemon_err = daemon_out.try_clone().expect("clone daemon log");
    cleanup.daemon = Some(
        // Intentionally an *unnamed* daemon: nodes without an explicit `deploy`
        // placement are only scheduled onto unnamed daemons, so `dora start`
        // would fail ("no unnamed daemon connections") against a named one.
        Command::new(&dora)
            .arg("daemon")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .arg("--local-listen-port")
            .arg(daemon_listen_port.to_string())
            .stdout(Stdio::from(daemon_out))
            .stderr(Stdio::from(daemon_err))
            .spawn()
            .expect("failed to spawn daemon"),
    );

    // 2. Start the dataflow and wait for the node to record its pid.
    let start = Command::new(&dora)
        .arg("start")
        .arg(&dataflow_yml)
        .arg("--detach")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("failed to run dora start");
    if !start.success() {
        dump_logs(&coord_log, &daemon_log);
        panic!("dora start failed");
    }

    wait_until(
        || read_pids(&pid_file).len() == 1,
        Duration::from_secs(45),
        "survivor node to record its pid",
    );
    let pids = read_pids(&pid_file);
    let node_pid = pids[0];
    assert!(
        pid_alive(node_pid),
        "node pid {node_pid} should be alive after start"
    );

    // Baseline: the dataflow is Running and uniquely identifies our node.
    wait_until(
        || list_active(port).map(|v| v.len() == 1).unwrap_or(false),
        Duration::from_secs(30),
        "dataflow to register as Running before the reconnect",
    );
    let dataflow_id = list_active(port).expect("list active")[0];

    // 3. Kill the coordinator (simulate a crash) and confirm it is gone.
    {
        let coord = cleanup.coordinator.as_mut().unwrap();
        coord.kill().expect("failed to kill coordinator");
        coord.wait().expect("failed to reap coordinator");
    }
    cleanup.coordinator = None;
    wait_until(
        || !port_open(port),
        Duration::from_secs(10),
        "coordinator port to close",
    );

    // 4. Keep the coordinator down long enough for the daemon to notice the
    //    disconnect (heartbeat send fails within ~5s) and enter its reconnect
    //    loop. The node must stay alive throughout — it is a separate process
    //    driven by the daemon's local timers, independent of the coordinator.
    std::thread::sleep(Duration::from_secs(12));
    assert!(
        pid_alive(node_pid),
        "node pid {node_pid} must stay alive while the coordinator is down"
    );
    assert_eq!(
        read_pids(&pid_file),
        vec![node_pid],
        "node must not be killed + respawned while the coordinator is down"
    );

    // 5. Restart the coordinator on the same port; the daemon reconnects within
    //    its 90s reconnect window (#1996) and re-reports the running dataflow.
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to restart",
    );

    // Re-adoption: when the reconnected daemon re-reports the running dataflow,
    // the coordinator must put it back into its LIVE state so it is visible and
    // manageable again — `dora list` shows it `Running` (the #2029 P1 fix), not
    // merely flip the persisted store record. Poll `dora list` for it.
    let readopted = || {
        list_active(port)
            .map(|v| v.contains(&dataflow_id))
            .unwrap_or(false)
    };
    let deadline = Instant::now() + Duration::from_secs(60);
    while Instant::now() < deadline && !readopted() {
        std::thread::sleep(Duration::from_millis(500));
    }

    // 6. Core assertions for #2029: the node is the SAME process (never
    //    killed + respawned) and is still alive after the reconnect.
    let pids_after = read_pids(&pid_file);
    if pids_after != vec![node_pid] || !pid_alive(node_pid) {
        dump_logs(&coord_log, &daemon_log);
    }
    assert_eq!(
        pids_after,
        vec![node_pid],
        "node must survive the reconnect as the same pid (no kill + respawn)"
    );
    assert!(
        pid_alive(node_pid),
        "node pid {node_pid} must still be alive after the reconnect"
    );

    // 7. The coordinator must re-adopt the dataflow into its live state so it is
    //    manageable again (visible in `dora list`), not just left in the store.
    if !readopted() {
        dump_logs(&coord_log, &daemon_log);
        panic!(
            "coordinator did not re-adopt dataflow {dataflow_id} into `dora list` after reconnect"
        );
    }

    // Teardown: stop the dataflow before Cleanup kills the processes.
    let _ = Command::new(&dora)
        .arg("stop")
        .arg("--all")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
}

/// Companion to the coordinator-restart case: here the **coordinator stays up**
/// and the daemon is frozen (SIGSTOP) past the coordinator's 30s heartbeat
/// watchdog, then resumed. This exercises the #2028 disconnect path, which #2060
/// changes from a terminal teardown to a reclaim: the coordinator marks the
/// dataflow `Recovering` (not `Failed`+archived), and when the daemon thaws and
/// reconnects with its nodes still running, the coordinator reconciles it back
/// to `Running` instead of orphaning it. Regression for dora-rs/dora#2029 + the
/// #2028 reclaim adjustment.
#[test]
fn node_survives_daemon_watchdog_disconnect() {
    ensure_built();

    let dora = bin("dora");
    let node = bin("reconnect-survivor-node");

    let tmp = tempfile::tempdir().expect("create tempdir");
    let pid_file = tmp.path().join("survivor.pid");
    let redb = tmp.path().join("coordinator.redb");
    let coord_log = tmp.path().join("coordinator.log");
    let daemon_log = tmp.path().join("daemon.log");
    let dataflow_yml = tmp.path().join("dataflow.yml");

    std::fs::write(
        &dataflow_yml,
        format!(
            "nodes:\n  \
             - id: survivor\n    \
             path: {node}\n    \
             inputs:\n      \
             tick: dora/timer/millis/300\n    \
             env:\n      \
             DORA_TEST_PID_FILE: {pid}\n",
            node = node.display(),
            pid = pid_file.display(),
        ),
    )
    .expect("write dataflow yml");

    let port = free_port();
    let daemon_listen_port = free_port();

    let mut cleanup = Cleanup::default();

    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to accept connections",
    );

    let daemon_out = std::fs::File::create(&daemon_log).expect("create daemon log");
    let daemon_err = daemon_out.try_clone().expect("clone daemon log");
    cleanup.daemon = Some(
        Command::new(&dora)
            .arg("daemon")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .arg("--local-listen-port")
            .arg(daemon_listen_port.to_string())
            .stdout(Stdio::from(daemon_out))
            .stderr(Stdio::from(daemon_err))
            .spawn()
            .expect("failed to spawn daemon"),
    );
    let daemon_pid = cleanup.daemon.as_ref().unwrap().id();

    let start = Command::new(&dora)
        .arg("start")
        .arg(&dataflow_yml)
        .arg("--detach")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("failed to run dora start");
    if !start.success() {
        dump_logs(&coord_log, &daemon_log);
        panic!("dora start failed");
    }

    wait_until(
        || read_pids(&pid_file).len() == 1,
        Duration::from_secs(45),
        "survivor node to record its pid",
    );
    let node_pid = read_pids(&pid_file)[0];
    wait_until(
        || list_active(port).map(|v| v.len() == 1).unwrap_or(false),
        Duration::from_secs(30),
        "dataflow to register as Running",
    );
    let dataflow_id = list_active(port).expect("list active")[0];

    // Freeze the daemon so it misses heartbeats; the coordinator's watchdog
    // (30s) disconnects it. The node is a separate process and keeps running.
    signal(daemon_pid, "-STOP");

    wait_until(
        || log_contains(&coord_log, "failed watchdog"),
        Duration::from_secs(50),
        "coordinator watchdog to disconnect the frozen daemon",
    );
    // The disconnect must open a reclaim window, NOT terminally fail the
    // dataflow. This trails the watchdog line by a `store.unregister_daemon`
    // redb commit, so a slow fsync leaves a window in which only the watchdog
    // line is on disk — poll rather than read the log once.
    if !wait_for(
        || log_contains(&coord_log, "entering reclaim window"),
        Duration::from_secs(15),
    ) {
        signal(daemon_pid, "-CONT");
        dump_logs(&coord_log, &daemon_log);
        panic!("coordinator did not enter the reclaim window on daemon disconnect");
    }
    assert!(
        pid_alive(node_pid),
        "node pid {node_pid} must stay alive while the daemon is frozen"
    );
    assert_eq!(
        read_pids(&pid_file),
        vec![node_pid],
        "node must not be killed + respawned while the daemon is frozen"
    );

    // Thaw the daemon; it reconnects and re-reports the running dataflow. The
    // coordinator must reclaim it back into its live state — visible + manageable
    // in `dora list` again (#2029 P1), not merely flipped in the store.
    signal(daemon_pid, "-CONT");

    wait_until(
        || {
            list_active(port)
                .map(|v| v.contains(&dataflow_id))
                .unwrap_or(false)
        },
        Duration::from_secs(60),
        "coordinator to re-adopt the dataflow into `dora list` after reconnect",
    );

    let pids_after = read_pids(&pid_file);
    if pids_after != vec![node_pid] || !pid_alive(node_pid) {
        dump_logs(&coord_log, &daemon_log);
    }
    assert_eq!(
        pids_after,
        vec![node_pid],
        "node must survive the daemon freeze as the same pid (no kill + respawn)"
    );
    assert!(
        pid_alive(node_pid),
        "node pid {node_pid} must still be alive after the daemon reconnects"
    );

    let _ = Command::new(&dora)
        .arg("stop")
        .arg("--all")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
}

/// The daemon's warning for an output whose dataflow already finished.
/// Its presence is what proves this test reached the state under test
/// rather than passing vacuously.
const LATE_OUTPUT_WARNING: &str = "node outlived its dataflow";

/// The pre-fix error, matched on the substring the two reply-less arms
/// share: `send out failed: …` from `SendOut` and `output sent failed: …`
/// from `OutputSent`. Which one a late message takes depends on whether
/// the node's zenoh startup handshake settled — direct node-to-node
/// delivery reports via `OutputSent`, the daemon path via `SendOut` — so
/// matching only one would let a regression time out with a misleading
/// "the fixture stopped reproducing it" message on half of all hosts.
///
/// It reached the log only via the daemon's "disconnected from
/// coordinator" path, because `handle_node_event` had no other way to
/// report it.
const FATAL_LATE_OUTPUT: &str = "failed: no running dataflow";

/// An output that arrives after its dataflow finished must not be fatal
/// to the daemon. Regression test for dora-rs/dora#2742.
///
/// `handle_node_event` returns into the daemon's main loop, which treats
/// any `Err` as fatal: it unwinds `run()` and drops the coordinator
/// connection. `SendOut` and `OutputSent` used to hand it one whenever
/// the dataflow was already gone, which under `dora run` (an in-process
/// daemon) surfaced as the whole run failing with
/// `send out failed: no running dataflow with ID ...`.
///
/// In CI that was a *race*: a node's exit and its already-transmitted
/// outputs reach the daemon on independent paths, so a burst sent just
/// before exit could land behind the `SpawnedNodeResult` that finished
/// the dataflow. This test reaches the same state structurally instead.
/// `should_finish` deliberately ignores still-running *dynamic* nodes,
/// so a dynamic node is expected to outlive `finish_dataflow` and keep
/// sending; the anchor — the dataflow's only non-dynamic node — exits on
/// the sender's first message, so every later send is a post-finish one,
/// with no sleeps to tune.
#[test]
fn late_output_from_a_finished_dataflow_does_not_kill_the_daemon() {
    ensure_built();

    let dora = bin("dora");
    // The dataflow's only non-dynamic node, so its exit is what makes
    // the daemon finish the dataflow. `emit-then-exit-source-node` exits
    // on its first `tick`, which is wired below to the dynamic sender's
    // output rather than to a timer — that is what makes the ordering
    // structural: the sender is provably attached and mid-send when the
    // dataflow finishes.
    let anchor = bin("emit-then-exit-source-node");
    let sender = bin("late-dynamic-sender");

    let tmp = tempfile::tempdir().expect("create tempdir");
    let redb = tmp.path().join("coordinator.redb");
    let coord_log = tmp.path().join("coordinator.log");
    let daemon_log = tmp.path().join("daemon.log");
    let dataflow_yml = tmp.path().join("dataflow.yml");

    std::fs::write(
        &dataflow_yml,
        format!(
            "nodes:\n  \
             - id: anchor\n    \
             path: {anchor}\n    \
             inputs:\n      \
             tick: late-sender/late\n    \
             outputs:\n      \
             - value\n  \
             - id: late-sender\n    \
             path: dynamic\n    \
             outputs:\n      \
             - late\n",
            anchor = anchor.display(),
        ),
    )
    .expect("write dataflow yml");

    let port = free_port();
    let daemon_listen_port = free_port();

    let mut cleanup = Cleanup::default();

    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to accept connections",
    );

    let daemon_out = std::fs::File::create(&daemon_log).expect("create daemon log");
    let daemon_err = daemon_out.try_clone().expect("clone daemon log");
    cleanup.daemon = Some(
        Command::new(&dora)
            .arg("daemon")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .arg("--local-listen-port")
            .arg(daemon_listen_port.to_string())
            .stdout(Stdio::from(daemon_out))
            .stderr(Stdio::from(daemon_err))
            .spawn()
            .expect("failed to spawn daemon"),
    );

    let start = Command::new(&dora)
        .arg("start")
        .arg(&dataflow_yml)
        .arg("--detach")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("failed to run dora start");
    if !start.success() {
        dump_logs(&coord_log, &daemon_log);
        panic!("dora start failed");
    }

    // A dynamic node finds its daemon by port rather than through the
    // spawn env a daemon-launched node would inherit.
    cleanup.node = Some(
        Command::new(&sender)
            .env(
                "DORA_DAEMON_LOCAL_LISTEN_PORT",
                daemon_listen_port.to_string(),
            )
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("failed to spawn late-dynamic-sender"),
    );

    // Wait for either verdict rather than just the good one, so a
    // regression fails on the fatal line it actually logged instead of on
    // a timeout waiting for a warning the broken build never emits. A
    // timeout here means neither happened, i.e. no post-finish output
    // reached the daemon at all and the fixture stopped reproducing the
    // #2742 state.
    wait_until(
        || {
            let log = std::fs::read_to_string(&daemon_log).unwrap_or_default();
            log.contains(LATE_OUTPUT_WARNING) || log.contains(FATAL_LATE_OUTPUT)
        },
        Duration::from_secs(60),
        "a post-finish output from the dynamic node to reach the daemon",
    );

    if log_contains(&daemon_log, FATAL_LATE_OUTPUT) {
        dump_logs(&coord_log, &daemon_log);
        panic!(
            "a late output was fatal to the daemon: it logged {FATAL_LATE_OUTPUT:?} and \
             dropped its coordinator connection (dora-rs/dora#2742)"
        );
    }

    // `try_wait`, not `pid_alive`: the daemon is an unreaped child of this
    // process, so if it died it is a zombie and `kill -0` still succeeds.
    let exited = cleanup
        .daemon
        .as_mut()
        .expect("daemon spawned")
        .try_wait()
        .expect("failed to poll the daemon process");
    assert!(
        exited.is_none(),
        "the daemon exited ({exited:?}) after a post-finish output; it must survive one \
         (dora-rs/dora#2742)"
    );

    // Weaker than it looks and kept only as a smoke check: `List` is
    // served from the coordinator's own state, so it passes with no
    // daemon attached. The `try_wait` above is what proves survival.
    list_active(port).expect("coordinator must still answer after the late outputs");
}

/// Run `dora start --detach` until its output contains `needle`, retrying
/// while the daemon is still (re)registering. Returns the last output.
fn start_until_output_contains(dora: &Path, port: u16, yml: &Path, needle: &str) -> String {
    let deadline = Instant::now() + Duration::from_secs(60);
    loop {
        let out = Command::new(dora)
            .arg("start")
            .arg(yml)
            .arg("--detach")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .output()
            .expect("failed to run dora start");
        let text = format!(
            "{}{}",
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(
            !(out.status.success() && text.contains("dataflow started")),
            "a dataflow with a dynamic node must be refused, but it started:\n{text}"
        );
        if text.contains(needle) || Instant::now() >= deadline {
            return text;
        }
        std::thread::sleep(Duration::from_millis(500));
    }
}

/// A `dora daemon` whose dynamic-node port is already taken must refuse
/// dataflows with dynamic nodes: the node would connect to whatever holds
/// the port instead (#3876). Pins the whole wiring, from the failed bind at
/// startup to the spawn check, and that it survives a coordinator reconnect.
#[test]
fn daemon_refuses_dynamic_nodes_when_its_listen_port_is_taken() {
    ensure_built();

    let dora = bin("dora");
    let tmp = tempfile::tempdir().expect("create tempdir");
    let redb = tmp.path().join("coordinator.redb");
    let coord_log = tmp.path().join("coordinator.log");
    let daemon_log = tmp.path().join("daemon.log");
    let dataflow_yml = tmp.path().join("dataflow.yml");
    std::fs::write(
        &dataflow_yml,
        "nodes:\n  - id: dyn\n    path: dynamic\n    inputs:\n      tick: dora/timer/millis/100\n",
    )
    .expect("write dataflow yml");

    // Stand-in for another daemon or `dora run` holding the port.
    let holder = std::net::TcpListener::bind("127.0.0.1:0").expect("bind holder");
    let taken_port = holder.local_addr().unwrap().port();
    let port = free_port();

    let mut cleanup = Cleanup::default();
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to accept connections",
    );
    let daemon_out = std::fs::File::create(&daemon_log).expect("create daemon log");
    let daemon_err = daemon_out.try_clone().expect("clone daemon log");
    cleanup.daemon = Some(
        Command::new(&dora)
            .arg("daemon")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .arg("--local-listen-port")
            .arg(taken_port.to_string())
            .stdout(Stdio::from(daemon_out))
            .stderr(Stdio::from(daemon_err))
            .spawn()
            .expect("failed to spawn daemon"),
    );

    let needle = format!("could not listen on the dynamic-node port {taken_port}");
    let text = start_until_output_contains(&dora, port, &dataflow_yml, &needle);
    if !text.contains(&needle) {
        dump_logs(&coord_log, &daemon_log);
        panic!("expected the dynamic-node refusal, got:\n{text}");
    }
    assert!(text.contains("DORA_DAEMON_LOCAL_LISTEN_PORT"), "{text}");

    // The daemon keeps its record of the failed bind across a coordinator
    // restart: it re-registers without rebinding.
    {
        let coord = cleanup.coordinator.as_mut().unwrap();
        coord.kill().expect("failed to kill coordinator");
        coord.wait().expect("failed to reap coordinator");
    }
    wait_until(
        || !port_open(port),
        Duration::from_secs(10),
        "coordinator port to close",
    );
    std::thread::sleep(Duration::from_secs(12));
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    let text = start_until_output_contains(&dora, port, &dataflow_yml, &needle);
    if !text.contains(&needle) {
        dump_logs(&coord_log, &daemon_log);
        panic!("expected the dynamic-node refusal after the reconnect, got:\n{text}");
    }
    drop(holder);
}

/// A cross-daemon dataflow keeps working across a coordinator crash and
/// restart: inputs keep flowing and the downstream node learns `InputClosed`
/// when the upstream exits. Regression test for dora-rs/dora#4515.
///
/// The daemon used to create its inter-daemon event channel inside the
/// coordinator-reconnect loop. The zenoh subscribers that
/// `dataflow_lifecycle.rs` declares for each remote output capture the
/// channel sender that is current when the dataflow starts. When the
/// coordinator died, `run_inner` exited, the channel's receiver went away
/// with it, and the first failed `send_async` made every such subscriber
/// drop itself for good (nothing resubscribes on a later reconnect). From
/// then on no event crossed between the daemons again: cross-daemon inputs
/// stopped, the `InputClosed` for an upstream's exit never arrived, and the
/// dataflow stayed `Running` in `dora list` forever, with nothing logged.
///
/// The coordinator-restart tests above run a single daemon, so the
/// inter-daemon channel is never involved, and `multi-daemon-e2e.rs` never
/// restarts the coordinator. This test runs both daemons on one host, kills
/// the coordinator with SIGKILL, restarts it on the same redb store, and
/// asserts three things afterwards: new inputs still reach the downstream
/// node, the `InputClosed` for the upstream's exit is delivered, and the
/// dataflow leaves `dora list` as finished.
#[test]
fn cross_daemon_events_survive_coordinator_restart() {
    ensure_built();

    let dora = bin("dora");
    let producer = bin("multiple-daemons-example-node");
    let observer = bin("event-log-observer-node");

    let tmp = tempfile::tempdir().expect("create tempdir");
    let marker = tmp.path().join("observer.marker");
    let redb = tmp.path().join("coordinator.redb");
    let coord_log = tmp.path().join("coordinator.log");
    let dataflow_yml = tmp.path().join("dataflow.yml");

    // The producer emits 100 `random` values on a 500 ms timer (about 50 s
    // of sending), so it is still mid-run when the coordinator is killed and
    // restarted, and its later exit is what triggers the `InputClosed`
    // assertion. The observer records one line per event it is delivered,
    // which is the only side that can see the loss: the producer's sends
    // keep succeeding and `dora list` keeps saying `Running` either way.
    std::fs::write(
        &dataflow_yml,
        format!(
            "nodes:\n  \
             - id: producer\n    \
             deploy:\n      \
             machine: A\n    \
             path: {producer}\n    \
             inputs:\n      \
             tick: dora/timer/millis/500\n    \
             outputs:\n      \
             - random\n  \
             - id: observer\n    \
             deploy:\n      \
             machine: B\n    \
             path: {observer}\n    \
             inputs:\n      \
             random: producer/random\n    \
             env:\n      \
             DORA_TEST_MARKER_FILE: {marker}\n",
            producer = producer.display(),
            observer = observer.display(),
            marker = marker.display(),
        ),
    )
    .expect("write dataflow yml");

    let port = free_port();
    // Two daemons on one host cannot share the default dynamic-node port.
    let listen_a = free_port();
    let listen_b = free_port();

    let mut cleanup = Cleanup::default();

    // 1. Start coordinator + daemons A and B. Multicast is off, so the
    //    daemons find each other through the coordinator's endpoint
    //    registry, which also works on CI runners without multicast.
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to accept connections",
    );

    let daemon_log = |machine: &str| tmp.path().join(format!("daemon-{machine}.log"));
    for (machine, listen_port) in [("A", listen_a), ("B", listen_b)] {
        let log = daemon_log(machine);
        let out = std::fs::File::create(&log).expect("create daemon log");
        let err = out.try_clone().expect("clone daemon log");
        let child = Command::new(&dora)
            .arg("daemon")
            .arg("--machine-id")
            .arg(machine)
            .arg("--coordinator-addr")
            .arg("127.0.0.1")
            .arg("--coordinator-port")
            .arg(port.to_string())
            .arg("--local-listen-port")
            .arg(listen_port.to_string())
            .arg("--zenoh-no-multicast")
            .stdout(Stdio::from(out))
            .stderr(Stdio::from(err))
            .spawn()
            .expect("failed to spawn daemon");
        if machine == "A" {
            cleanup.daemon = Some(child);
        } else {
            cleanup.daemon_b = Some(child);
        }
    }

    wait_until(
        || {
            connected_machines(port)
                .map(|m| m.iter().any(|id| id == "A") && m.iter().any(|id| id == "B"))
                .unwrap_or(false)
        },
        Duration::from_secs(30),
        "daemons A and B to register",
    );

    // 2. Start the dataflow and wait for cross-daemon delivery to the
    //    observer before touching the coordinator.
    let start = Command::new(&dora)
        .arg("start")
        .arg(&dataflow_yml)
        .arg("--detach")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .expect("failed to run dora start");
    if !start.success() {
        dump_logs(&coord_log, &daemon_log("A"));
        panic!("dora start failed");
    }

    wait_until(
        || count_lines_with_prefix(&marker, "Input:") >= 5,
        Duration::from_secs(60),
        "cross-daemon inputs to reach the observer",
    );

    wait_until(
        || list_active(port).map(|v| v.len() == 1).unwrap_or(false),
        Duration::from_secs(30),
        "dataflow to register as Running before the reconnect",
    );
    let dataflow_id = list_active(port).expect("list active")[0];

    // 3. Kill the coordinator with SIGKILL and leave it down long enough
    //    for both daemons to notice and enter their reconnect loops. The
    //    bug strikes here: the inter-daemon channel dies with `run_inner`
    //    and every zenoh subscriber on it drops itself.
    {
        let coord = cleanup.coordinator.as_mut().unwrap();
        coord.kill().expect("failed to kill coordinator");
        coord.wait().expect("failed to reap coordinator");
    }
    cleanup.coordinator = None;
    wait_until(
        || !port_open(port),
        Duration::from_secs(10),
        "coordinator port to close",
    );
    std::thread::sleep(Duration::from_secs(12));

    // Everything delivered up to this point is legitimate pre-restart
    // delivery; the bug loses only what comes after the reconnect.
    let before_restart = count_lines_with_prefix(&marker, "Input:");

    // 4. Restart the coordinator on the same store. The daemons reconnect
    //    and the coordinator re-adopts the running dataflow.
    cleanup.coordinator = Some(spawn_coordinator(&dora, port, &redb, &coord_log));
    wait_until(
        || port_open(port),
        Duration::from_secs(20),
        "coordinator to restart",
    );
    if !wait_for(
        || {
            list_active(port)
                .map(|v| v.contains(&dataflow_id))
                .unwrap_or(false)
        },
        Duration::from_secs(60),
    ) {
        dump_logs(&coord_log, &daemon_log("A"));
        panic!(
            "coordinator did not re-adopt dataflow {dataflow_id} into `dora list` after reconnect"
        );
    }

    // 5. Core assertion: inputs keep flowing. The producer is still mid-run,
    //    so its daemon forwards new events that must cross to the
    //    observer's daemon over the (recreated) connection.
    if !wait_for(
        || count_lines_with_prefix(&marker, "Input:") > before_restart,
        Duration::from_secs(90),
    ) {
        dump_logs(&coord_log, &daemon_log("A"));
        dump_logs(&coord_log, &daemon_log("B"));
        panic!(
            "no cross-daemon input reached the observer after the coordinator restart \
             ({before_restart} inputs before, none after; dora-rs/dora#4515)"
        );
    }

    // 6. Core assertion: when the producer later exits, the observer must
    //    learn about it. `InputClosed` travels the inter-daemon channel
    //    whose per-reconnect recreation is the bug under test, so this is
    //    the assertion that catches the bug even on hosts where the two
    //    nodes would have a direct zenoh data route.
    if !wait_for(
        || log_contains(&marker, "InputClosed:random"),
        Duration::from_secs(120),
    ) {
        dump_logs(&coord_log, &daemon_log("A"));
        dump_logs(&coord_log, &daemon_log("B"));
        panic!(
            "the producer exited but the observer never saw `InputClosed` after the \
             coordinator restart (dora-rs/dora#4515)"
        );
    }

    // 7. The dataflow must finish: with the bug it stayed `Running` forever
    //    because the finished upstream was never reported across.
    if !wait_for(
        || {
            list_active(port)
                .map(|v| !v.contains(&dataflow_id))
                .unwrap_or(false)
        },
        Duration::from_secs(60),
    ) {
        dump_logs(&coord_log, &daemon_log("A"));
        panic!("the dataflow stayed Running after the producer exited (dora-rs/dora#4515)");
    }

    let _ = Command::new(&dora)
        .arg("stop")
        .arg("--all")
        .arg("--coordinator-port")
        .arg(port.to_string())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
}
