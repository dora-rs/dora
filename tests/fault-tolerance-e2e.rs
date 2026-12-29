use dora_daemon::{Daemon, LogDestination};
use dora_message::SessionId;
use std::path::Path;
use std::sync::Once;
use std::time::Duration;

static BUILD_NODES: Once = Once::new();
static BUILD_FIRE_AND_FORGET: Once = Once::new();

fn ensure_nodes_built() {
    BUILD_NODES.call_once(|| {
        let status = std::process::Command::new("cargo")
            .args([
                "build",
                "-p",
                "rust-dataflow-example-node",
                "-p",
                "rust-dataflow-example-status-node",
                "-p",
                "rust-dataflow-example-sink",
            ])
            .status()
            .expect("failed to run cargo build");
        assert!(status.success(), "failed to build example nodes");
    });
}

fn ensure_fire_and_forget_built() {
    BUILD_FIRE_AND_FORGET.call_once(|| {
        let status = std::process::Command::new("cargo")
            .args(["build", "-p", "fire-and-forget-source-node"])
            .status()
            .expect("failed to run cargo build");
        assert!(
            status.success(),
            "failed to build fire-and-forget-source-node"
        );
    });
}

/// Restart policy recovers a failing node.
///
/// The status-node panics on "fail" timer inputs but has restart_policy: on-failure.
/// With max_restarts: 5, the dataflow should keep running despite repeated panics.
/// stop_after ensures the test terminates.
///
/// We verify the dataflow completes without error, proving the restart mechanism
/// kept the pipeline alive. The final node_result is Ok(()) because stop_after
/// sends a graceful Stop to the last (restarted) instance of the node.
#[tokio::test(flavor = "multi_thread")]
async fn restart_recovers_from_failure() {
    ensure_nodes_built();

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/restart-recovers.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(30)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete without error");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    // The dataflow completing without error proves the restart mechanism worked:
    // the status-node panicked repeatedly but was restarted, keeping the pipeline alive
    // until stop_after fired. The final result is Ok(()) because stop_after sends a
    // graceful Stop to the current (restarted) node instance.
    let status_result = dr.node_results.get(&"rust-status-node".to_string().into());
    assert!(
        status_result.is_some(),
        "rust-status-node should be in node_results"
    );
    // The node was restarted and eventually stopped gracefully by stop_after.
    assert!(
        status_result.unwrap().is_ok(),
        "restarted node should exit cleanly via stop_after: {status_result:?}"
    );
}

/// Max restarts limit is enforced.
///
/// The status-node always panics (fail timer fires immediately). With max_restarts: 2,
/// the node should fail permanently after 2 restart attempts. The dataflow continues
/// because other nodes are still running, and stop_after terminates it.
#[tokio::test(flavor = "multi_thread")]
async fn max_restarts_limit_reached() {
    ensure_nodes_built();

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/max-restarts-exceeded.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(30)),
        false,
        None,
        None,
    )
    .await;

    // The dataflow should complete (stop_after terminates it after the node exhausts restarts).
    let dr = result.expect("dataflow should complete without error");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    // Verify the status-node has a result entry — it ran (and crashed/restarted).
    let status_result = dr.node_results.get(&"rust-status-node".to_string().into());
    assert!(
        status_result.is_some(),
        "rust-status-node should be in node_results"
    );
    // After exhausting max_restarts, the final exit (either the last crash or a
    // graceful stop_after) is recorded. Both outcomes prove the restart budget
    // was consumed and the dataflow survived.
    eprintln!("status-node final result: {status_result:?} (both Ok and Err are valid)");
}

/// Max restarts are **actually exhausted** — strengthens
/// `max_restarts_limit_reached` (#1631).
///
/// Background: the pre-existing `max_restarts_limit_reached` test uses the
/// shared `rust-dataflow-example-status-node`, which panics only on
/// `restart_count() == 0`. With the fail timer firing every 50 ms, the
/// first incarnation crashes, the daemon restarts the node, and every
/// incarnation after that ignores the fail signal. `max_restarts: 2` is
/// therefore **never** reached, so the test falls back to a permissive
/// "both `Ok` and `Err` are valid" comment that defeats the point.
///
/// This test drives exhaustion deterministically with a dedicated test
/// crate (`always-crash-node`) that panics on every incarnation. With
/// `max_restarts: 2` and a 50 ms tick, the budget is consumed within
/// ~300 ms (3 crashes × 100 ms restart_delay) and the daemon must end
/// the dataflow with an `Err` for the always-crash node. The assertion
/// is now: the node's final `node_result` is `Err`, not "either is fine".
#[tokio::test(flavor = "multi_thread")]
async fn max_restarts_exhaustion_marks_node_failed() {
    ensure_nodes_built();
    // Shares the `BUILD_NODES` Once gate above only because rustfmt likes it
    // co-located; the always-crash-node crate is a separate workspace
    // member and has its own compile here.
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "always-crash-node"])
        .status()
        .expect("failed to build always-crash-node");
    assert!(status.success(), "always-crash-node build failed");

    let dataflow_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/dataflows/max-restarts-truly-exhausted.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr =
        result.expect("dataflow run itself should not error — per-node exhaustion is expected");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let crash_result = dr
        .node_results
        .get(&"always-crash".to_string().into())
        .expect("always-crash node should be present in node_results");

    // Core contract: after `max_restarts` is truly exhausted, the daemon
    // records an `Err` for the affected node. An `Ok` here would indicate
    // either a silent restart bypass or stop_after racing ahead of the
    // final crash before the daemon published the terminal result — both
    // are regressions we want to catch.
    assert!(
        crash_result.is_err(),
        "always-crash node exhausted max_restarts: 2 but final result is Ok — \
         restart budget was not properly tracked as exhausted. got: {crash_result:?}"
    );
}

/// `restart_policy: always` restarts the node even on a clean exit
/// (#1631).
///
/// `on-failure` and `never` both leave a cleanly-exiting node alone.
/// Only `always` re-spawns after `Ok`. This test proves the difference
/// observable, not just inferred.
///
/// Fixture: `clean-exit-node` appends one `incarnation\n` line to
/// `$DORA_TEST_MARKER_FILE` on every spawn, then exits `Ok(())` after
/// the first tick. With `restart_policy: always` + `max_restarts: 2`,
/// the daemon must spawn the node three times (initial + 2 restarts)
/// — so the marker file grows to exactly three lines. With
/// `restart_policy: never`, it would contain one.
#[tokio::test(flavor = "multi_thread")]
async fn restart_policy_always_restarts_on_clean_exit() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "clean-exit-node"])
        .status()
        .expect("failed to build clean-exit-node");
    assert!(status.success(), "clean-exit-node build failed");

    // Fixture writes to this hardcoded path; tests already run with
    // --test-threads=1, so there is no cross-test contention. Clean
    // before and after so a prior crash doesn't pollute.
    let marker = Path::new("/tmp/dora-restart-policy-always.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/restart-policy-always.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let contents = std::fs::read_to_string(marker)
        .expect("marker file should exist — the node writes it on every spawn");
    let incarnations = contents.lines().count();
    let _ = std::fs::remove_file(marker);
    eprintln!("clean-exit-node incarnations observed: {incarnations}");

    // Core contract: `restart_policy: always` + `max_restarts: 2`
    // produces exactly 3 incarnations (initial spawn + 2 restarts).
    // With the fixture's 50 ms tick + 100 ms restart_delay the full
    // cycle completes in roughly 500 ms, leaving ample headroom under
    // the 10 s stop_after — there's no legitimate race that would cut
    // the count short, so a weaker `>= 2` assertion would let an
    // off-by-one regression slip through (addressing review feedback
    // on PR #1645).
    assert_eq!(
        incarnations, 3,
        "restart_policy: always + max_restarts: 2 should produce exactly 3 \
         incarnations (initial + 2 restarts); got {incarnations}. marker contents:\n{contents}"
    );
}

/// `restart_window` resets the restart counter after the window
/// elapses (#1631).
///
/// The daemon's restart accounting (binaries/daemon/src/spawn/prepared.rs:
/// around the `restart` check) resets `window_count` when
/// `window_start.elapsed() > window`. That means a node whose restarts
/// are spaced further apart than `restart_window` can recover budget
/// indefinitely, even with a tiny `max_restarts`.
///
/// Fixture: `delayed-crash-node` appends an incarnation marker, sleeps
/// 500 ms, then panics on incarnations 1 and 2. Incarnation 3 exits
/// cleanly. With `restart_window: 0.3`, every crash arrives after the
/// previous window has already expired — the counter resets, and the
/// node is re-spawned for incarnation 3. Without the window reset (or
/// with `restart_window` misconfigured), `max_restarts: 1` would
/// exhaust after the second crash and the node would stop at 2
/// incarnations.
///
/// This keeps the proof bounded instead of relying on `stop_after` to
/// interrupt an otherwise unbounded restart loop. The assertion is now
/// exact: 3 incarnations means the daemon survived two spaced-apart
/// crashes and still had budget to spawn the third incarnation.
#[tokio::test(flavor = "multi_thread")]
async fn restart_window_resets_restart_counter() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "delayed-crash-node"])
        .status()
        .expect("failed to build delayed-crash-node");
    assert!(status.success(), "delayed-crash-node build failed");

    // Fixture writes to this hardcoded path; tests run with
    // --test-threads=1 so there's no cross-test contention. Pre-clean
    // in case a prior crash left stale markers around.
    let marker = Path::new("/tmp/dora-restart-window-reset.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/restart-window-reset.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(5)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let contents = std::fs::read_to_string(marker)
        .expect("marker file should exist — the node writes it on every spawn");
    let incarnations = contents.lines().count();
    let _ = std::fs::remove_file(marker);
    eprintln!("delayed-crash-node incarnations observed: {incarnations}");

    // `max_restarts: 1` with no window reset → exactly 2 incarnations.
    // Reaching incarnation 3 proves the counter reset path fired.
    assert_eq!(
        incarnations, 3,
        "restart_window: 0.3 with max_restarts: 1 should reach exactly 3 \
         incarnations in this bounded fixture. Without reset this would cap at 2. \
         marker contents:\n{contents}"
    );
}

/// `input_timeout` actually delivers `InputClosed` to downstream (#1631).
///
/// The legacy `input_timeout_closes_stale_input` test used a fixture
/// whose sink exited on the first `exit` input ~500 ms after startup
/// — well before the 2 s `input_timeout` could possibly fire — so
/// `input_timeout` in that test was dead config and the
/// `result.is_ok()` assertion only proved the dataflow completed at all.
/// Removed in #1669; this test replaces it by driving the timeout path
/// directly:
///
/// - `silent-source-node` emits exactly one output on the first tick
///   then stays alive but silent (so channel-close doesn't fire — the
///   only way the downstream can learn the input went stale is via
///   `input_timeout`).
/// - `input-closed-observer-node` appends one line per event
///   (`Input:<id>` or `InputClosed:<id>`) to
///   `$DORA_TEST_MARKER_FILE`, exiting on the first `InputClosed`.
/// - Fixture `input-timeout-delivery.yml` sets `input_timeout: 0.5`.
///
/// Assertion: the marker records both `Input:value` (so we know the
/// initial message arrived) **and** `InputClosed:value` (so we know
/// the daemon delivered the timeout-triggered close). A regression that
/// silently dropped the timeout path would leave the marker with a
/// single `Input:value` line and the observer would hang until
/// `stop_after`, which the assertion rejects.
#[tokio::test(flavor = "multi_thread")]
async fn input_timeout_delivers_input_closed_to_downstream() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "silent-source-node",
            "-p",
            "input-closed-observer-node",
        ])
        .status()
        .expect("failed to build input-timeout test nodes");
    assert!(status.success(), "input-timeout test nodes build failed");

    let marker = Path::new("/tmp/dora-input-timeout-delivery.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/input-timeout-delivery.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // 5 s is plenty — the observer should see Input at ~50 ms and
        // InputClosed at ~550 ms (input_timeout = 0.5 s), then exit.
        Some(Duration::from_secs(5)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let contents = std::fs::read_to_string(marker)
        .expect("observer marker file should exist — the observer writes on every event");
    let _ = std::fs::remove_file(marker);
    eprintln!("observer events:\n{contents}");

    assert!(
        contents.contains("Input:value"),
        "observer never saw the initial `value` input — silent-source is not emitting. contents:\n{contents}"
    );
    assert!(
        contents.contains("InputClosed:value"),
        "observer never saw `InputClosed:value` — `input_timeout: 0.5` did not fire even though \
         silent-source stayed alive without producing. contents:\n{contents}"
    );
}

/// `health_check_timeout` kills an unresponsive node with SIGKILL (#1631).
///
/// The daemon's `check_node_health`
/// (binaries/daemon/src/lib.rs:1917) compares
/// `now - last_activity` to the per-node `health_check_timeout`.
/// `last_activity` advances only when the daemon receives a
/// `DaemonRequest` from the node
/// (binaries/daemon/src/node_communication/mod.rs:339), so a node
/// whose background event-stream thread has exited and whose main
/// thread is asleep is silent from the daemon's perspective. When the
/// watchdog fires, it submits `ProcessOperation::Kill` — SIGKILL, not
/// SIGTERM — which surfaces as `NodeExitStatus::Signal(9)` in
/// `DataflowResult::node_results`.
///
/// Fixture: `hang-after-init-node` registers, pumps exactly one event
/// so `last_activity` arms past its unarmed-zero state, writes an
/// incarnation marker, drops `DoraNode` + `EventStream` to kill the
/// background event-stream thread, then sleeps indefinitely. With
/// `health_check_timeout: 0.5` and the dataflow-level
/// `health_check_interval: 0.1`, the kill fires within ~0.6 s.
///
/// A regression that disabled the watchdog would surface as a
/// `NodeExitStatus::Signal(15)` (the `stop_after` SIGTERM path) or a
/// `GraceDuration` NodeErrorCause — both of which the assertion
/// rejects.
///
/// **Scope**: this slice covers the kill-path itself. Exercising the
/// full kill → restart → kill cycle under `restart_policy: on-failure`
/// is deferred — the node_api interaction after a health-check SIGKILL
/// leaves the daemon in a state where subsequent spawns don't cleanly
/// re-trigger the path, and figuring out whether that's a test-harness
/// limitation or a real daemon bug deserves its own investigation.
#[tokio::test(flavor = "multi_thread")]
async fn health_check_timeout_sigkills_unresponsive_node() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "hang-after-init-node"])
        .status()
        .expect("failed to build hang-after-init-node");
    assert!(status.success(), "hang-after-init-node build failed");

    let marker = Path::new("/tmp/dora-health-check-timeout.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/health-check-timeout.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // 10 s keeps stop_after well clear of the ~2.1-2.2 s kill —
        // see fixture for why the health_check_timeout can't just be
        // 0.5 s (init_from_env takes ~500 ms and needs to finish before
        // the marker write races the kill).
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }
    // Marker confirms the node did reach the post-init hang state,
    // so any observed non-kill exit is a real kill-path regression —
    // not "the node never ran".
    let contents = std::fs::read_to_string(marker)
        .expect("marker file should exist — the node writes it right after init+recv");
    let _ = std::fs::remove_file(marker);
    eprintln!("marker:\n{contents}");
    assert!(
        contents.contains("incarnation"),
        "hang-after-init-node never reached the post-init marker write — unrelated regression"
    );

    // Core contract: the kill was a SIGKILL from the watchdog, not a
    // SIGTERM from stop_after (Signal(15)) nor a GraceDuration
    // timeout. `NodeExitStatus::Signal(9)` in node_results is the
    // observable proof the health-check path fired.
    let node_result = dr
        .node_results
        .get(&"hang-after-init".to_string().into())
        .expect("hang-after-init should be in node_results");
    let err = node_result
        .as_ref()
        .expect_err("hang-after-init should have errored — kill is a failure exit");
    use dora_message::common::NodeExitStatus;
    assert!(
        matches!(err.exit_status, NodeExitStatus::Signal(9)),
        "expected `NodeExitStatus::Signal(9)` from health-check SIGKILL, got {:?} \
         (cause: {:?})",
        err.exit_status,
        err.cause,
    );
}

/// A node parked at the startup barrier is not killed by its health check (#4198).
///
/// The daemon answers a node's subscribe only once every node of the
/// dataflow, on every daemon, has subscribed. A parked node sends nothing
/// while it waits, so a watchdog that measured silence from its last
/// request would SIGKILL it once `health_check_timeout` passed. On a
/// multi-machine dataflow, one slow node on another machine was enough to
/// kill the nodes that started first.
///
/// Fixture: two `stop-delay-node`s (`health-check-startup-barrier.yml`).
/// `early` has `health_check_timeout: 1.0` and subscribes at once; `late`
/// sleeps 5 s before creating its node. `early` writes how long its
/// `init_from_env` took to its ready file, which shows it really was
/// parked for longer than the timeout. After the barrier releases, a
/// 100 ms timer keeps both nodes active until `stop_after`.
#[tokio::test(flavor = "multi_thread")]
async fn health_check_timeout_spares_node_parked_at_startup_barrier() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "stop-delay-node"])
        .status()
        .expect("failed to build stop-delay-node");
    assert!(status.success(), "stop-delay-node build failed");

    let ready = Path::new("/tmp/dora-health-check-startup-barrier.ready");
    let _ = std::fs::remove_file(ready);

    let dataflow_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/dataflows/health-check-startup-barrier.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // The barrier releases at ~5 s; 8 s leaves several health-check
        // timeouts of post-start running before `Stop`.
        Some(Duration::from_secs(8)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }
    for id in ["early", "late"] {
        let node_result = dr
            .node_results
            .get(&id.to_string().into())
            .unwrap_or_else(|| panic!("{id} should be in node_results"));
        assert!(
            node_result.is_ok(),
            "`{id}` should have exited cleanly on `Stop`, got {node_result:?} \
             (Signal(9) means the health check killed it at the startup barrier)"
        );
    }

    // Without a wait longer than the timeout, the test would pass without
    // exercising the barrier at all.
    let contents = std::fs::read_to_string(ready)
        .expect("`early` should have written its ready file once init returned");
    let _ = std::fs::remove_file(ready);
    let init_ms: u64 = contents
        .lines()
        .find_map(|line| line.strip_prefix("init_ms="))
        .and_then(|ms| ms.parse().ok())
        .unwrap_or_else(|| panic!("ready file has no `init_ms=` line: {contents:?}"));
    assert!(
        init_ms > 2_000,
        "`early` was parked for only {init_ms} ms, not well past its 1 s \
         health_check_timeout; the test did not exercise the barrier"
    );
}

/// A node hanging before init_from_env is killed on startup_timeout (#3022).
#[tokio::test(flavor = "multi_thread")]
async fn node_killed_on_startup_timeout_unwedges_dataflow() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "hang-before-init-node"])
        .status()
        .expect("failed to build hang-before-init-node");
    assert!(status.success(), "hang-before-init-node build failed");

    let marker = std::env::temp_dir().join("dora-startup-timeout.log");
    let _ = std::fs::remove_file(&marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/startup-timeout.yml");

    let start = std::time::Instant::now();
    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete within deadline");
    let elapsed = start.elapsed();
    assert!(
        elapsed < Duration::from_secs(5),
        "dataflow took {elapsed:?}, expected unwedging well before 10s fallback stop_after (startup_timeout: 0.5s)"
    );
    let contents = std::fs::read_to_string(&marker).expect("marker file should exist");
    let _ = std::fs::remove_file(&marker);
    assert!(
        contents.contains("incarnation"),
        "hang-before-init-node should have written marker before hanging"
    );

    let node_result = dr
        .node_results
        .get(&"hang-before-init".to_string().into())
        .expect("hang-before-init should be in node_results");
    let err = node_result
        .as_ref()
        .expect_err("hang-before-init should have errored");
    #[cfg(unix)]
    assert!(
        matches!(
            err.exit_status,
            dora_message::common::NodeExitStatus::Signal(9)
        ),
        "expected Signal(9) kill on startup timeout expiry, got {:?} (cause: {:?})",
        err.exit_status,
        err.cause,
    );
    #[cfg(windows)]
    assert!(
        !err.exit_status.is_success(),
        "expected non-zero exit on startup timeout expiry, got {:?} (cause: {:?})",
        err.exit_status,
        err.cause,
    );
    assert!(
        matches!(
            &err.cause,
            dora_message::common::NodeErrorCause::Other { stderr } if stderr.contains("startup_timeout")
        ),
        "expected NodeErrorCause::Other with startup_timeout message, got {:?}",
        err.cause,
    );
}

/// A node that connects within startup_timeout is not killed, proving that
/// presence in `connected_nodes` disarms the startup watchdog (#3022).
#[tokio::test(flavor = "multi_thread")]
async fn node_connected_within_startup_timeout_is_not_killed() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "stop-delay-node"])
        .status()
        .expect("failed to build stop-delay-node");
    assert!(status.success(), "stop-delay-node build failed");

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/startup-timeout-connected.yml");

    let start = std::time::Instant::now();
    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_millis(2500)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete within deadline");
    let elapsed = start.elapsed();
    assert!(
        elapsed >= Duration::from_millis(2300),
        "dataflow took {elapsed:?}, expected to run until stop_after (2.5s) without being killed at startup_timeout (1.5s)"
    );

    let node_result = dr
        .node_results
        .get(&"slow-init-node".to_string().into())
        .expect("slow-init-node should be in node_results");
    assert!(
        node_result.is_ok(),
        "expected slow-init-node to complete cleanly after connecting within startup_timeout, got {:?}",
        node_result
    );
}

/// A node killed on startup_timeout that is configured to restart remains
/// protected by the startup watchdog on subsequent incarnations (#3022).
#[tokio::test(flavor = "multi_thread")]
async fn startup_timeout_rearmed_on_restarted_incarnation() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "hang-before-init-node"])
        .status()
        .expect("failed to build hang-before-init-node");
    assert!(status.success(), "hang-before-init-node build failed");

    let marker = std::env::temp_dir().join("dora-startup-timeout-restart.log");
    let _ = std::fs::remove_file(&marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/startup-timeout-restart.yml");

    let start = std::time::Instant::now();
    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete within deadline");
    let elapsed = start.elapsed();
    assert!(
        elapsed < Duration::from_secs(5),
        "dataflow took {elapsed:?}, expected unwedging well before 10s fallback stop_after (startup_timeout: 0.5s x 2 incarnations)"
    );

    let contents = std::fs::read_to_string(&marker).expect("marker file should exist");
    let _ = std::fs::remove_file(&marker);
    let incarnation_count = contents.lines().filter(|l| *l == "incarnation").count();
    assert_eq!(
        incarnation_count, 2,
        "expected exactly 2 incarnations (initial + 1 restart), got {incarnation_count}. marker:\n{contents}"
    );

    let node_result = dr
        .node_results
        .get(&"hang-before-init".to_string().into())
        .expect("hang-before-init should be in node_results");
    let err = node_result
        .as_ref()
        .expect_err("hang-before-init should have errored after exhausting restarts");
    #[cfg(unix)]
    assert!(
        matches!(
            err.exit_status,
            dora_message::common::NodeExitStatus::Signal(9)
        ),
        "expected Signal(9) kill on startup timeout expiry, got {:?} (cause: {:?})",
        err.exit_status,
        err.cause,
    );
    #[cfg(windows)]
    assert!(
        !err.exit_status.is_success(),
        "expected non-zero exit on startup timeout expiry, got {:?} (cause: {:?})",
        err.exit_status,
        err.cause,
    );
    assert!(
        matches!(
            &err.cause,
            dora_message::common::NodeErrorCause::Other { stderr } if stderr.contains("startup_timeout")
        ),
        "expected NodeErrorCause::Other with startup_timeout message, got {:?}",
        err.cause,
    );
}

/// `NodeRestarted` is delivered to downstream nodes after an upstream
/// node is restarted (#1631).
///
/// When the daemon successfully respawns a node, it emits
/// `NodeRestarted { id }` to every downstream node whose `inputs`
/// reference an output of the restarted upstream
/// (binaries/daemon/src/lib.rs:3625). That signal is what service /
/// action clients use to invalidate pre-crash correlation state
/// (dora-rs/adora#148). A regression that dropped the signal would
/// leave downstream nodes unaware of the restart — silently blocked
/// on stale state.
///
/// Fixture: `always-crash-node` (from PR #1644) panics on every
/// incarnation; `event-log-observer-node` subscribes to its
/// `pulse` output and logs every `Event` variant. With
/// `restart_policy: on-failure` and `max_restarts: 1`, the daemon
/// respawns the upstream exactly once before giving up — the
/// observer marker must therefore contain exactly one
/// `NodeRestarted:crasher` line.
#[tokio::test(flavor = "multi_thread")]
async fn node_restarted_is_delivered_to_downstream() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "always-crash-node",
            "-p",
            "event-log-observer-node",
        ])
        .status()
        .expect("failed to build node-restarted test crates");
    assert!(status.success(), "node-restarted test crates build failed");

    let marker = Path::new("/tmp/dora-node-restarted-delivery.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/node-restarted-delivery.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // Full cycle is ~250 ms (2 crashes × ~100 ms restart_delay),
        // plus observer teardown. 5 s is generous.
        Some(Duration::from_secs(5)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );

    let contents = std::fs::read_to_string(marker)
        .expect("observer marker file should exist — the observer writes every event");
    let _ = std::fs::remove_file(marker);
    eprintln!("observer events:\n{contents}");

    let node_restarted_count = contents
        .lines()
        .filter(|l| *l == "NodeRestarted:crasher")
        .count();
    assert_eq!(
        node_restarted_count, 1,
        "expected exactly one `NodeRestarted:crasher` line (restart_policy: on-failure + \
         max_restarts: 1 → one respawn), got {node_restarted_count}. observer marker:\n{contents}"
    );
}

/// `InputRecovered` is delivered after a broken input receives data
/// again (#1631).
///
/// `check_input_timeouts` breaks an input when the timeout fires
/// (binaries/daemon/src/lib.rs:1974 → `break_input` →
/// `InputClosed`). Once broken, the entry lives in
/// `dataflow.broken_inputs`. When a new message for that broken
/// input arrives, the daemon clears the `broken_inputs` entry,
/// arms a fresh `input_deadlines` slot, and emits
/// `NodeEvent::InputRecovered` (binaries/daemon/src/lib.rs:4095).
///
/// Fixture: `timed-burst-source-node` emits `value` twice, separated
/// by 2 s of silence. The observer has `input_timeout: 0.5`, so:
///
/// - t≈50 ms   first emit → `Input:value`
/// - t≈550 ms  silence past the 0.5 s timeout → `InputClosed:value`
/// - t≈2.05 s  second emit → `InputRecovered:value` + `Input:value`
///
/// Assertion: the marker contains the exact `InputClosed:value`
/// → `InputRecovered:value` ordering. A regression that dropped
/// `InputRecovered` delivery would leave the marker with only the
/// `InputClosed` line.
#[tokio::test(flavor = "multi_thread")]
async fn input_recovered_is_delivered_after_broken_input_receives_data() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "timed-burst-source-node",
            "-p",
            "event-log-observer-node",
        ])
        .status()
        .expect("failed to build input-recovered test crates");
    assert!(status.success(), "input-recovered test crates build failed");

    let marker = Path::new("/tmp/dora-input-recovered-delivery.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/input-recovered-delivery.yml");

    // 15s, not 5s: node spawn + zenoh session establishment can delay the
    // first emit by several seconds (observed ~4s on macOS). The window must
    // fit startup + the 0.5s timeout break + the 2s silence gap + the second
    // emit, or the dataflow stops before recovery can happen.
    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(15)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );

    let contents = std::fs::read_to_string(marker)
        .expect("observer marker file should exist — observer writes every event");
    let _ = std::fs::remove_file(marker);
    eprintln!("observer events:\n{contents}");

    let closed_idx = contents
        .lines()
        .position(|l| l == "InputClosed:value")
        .unwrap_or_else(|| {
            panic!(
                "never saw `InputClosed:value` — `input_timeout: 0.5` did not fire. \
                 events:\n{contents}"
            )
        });
    let recovered_idx = contents
        .lines()
        .position(|l| l == "InputRecovered:value")
        .unwrap_or_else(|| {
            panic!(
                "never saw `InputRecovered:value` — the daemon did not deliver the \
                 recovery event after the second emit. events:\n{contents}"
            )
        });
    assert!(
        recovered_idx > closed_idx,
        "expected `InputRecovered:value` after `InputClosed:value` (got {closed_idx} then \
         {recovered_idx}). events:\n{contents}"
    );
}

// Legacy `input_timeout_closes_stale_input` removed (#1669). Its
// fixture's sink exited on the first `exit` signal at ~500 ms, well
// before the 2 s `input_timeout` could possibly fire — so the
// `input_timeout` config was dead and the test only proved "the
// dataflow runs". Real coverage lives in
// `input_timeout_delivers_input_closed_to_downstream` (PR #1647),
// which actively drives the timeout path via a silent-source + event
// observer fixture.

/// Full `health_check_timeout` kill → respawn → kill → Err cycle (#1668).
///
/// Extends `health_check_timeout_sigkills_unresponsive_node` from
/// PR #1648, which only exercised the first kill. Here the fixture
/// uses `restart_policy: on-failure` + `max_restarts: 1`, so the
/// daemon must respawn the node once after the first SIGKILL, let
/// the new incarnation hang, watchdog-kill it again, and then give
/// up with a final `Err` in node_results.
///
/// Cycle timing with the fixture:
///
/// - t=0         first incarnation spawned
/// - t=~0.5 s    init_from_env, marker write, drop(events)+drop(node)
/// - t=~2.1 s    watchdog fires, SIGKILL, restart_delay 0.1 s
/// - t=~2.2 s    second incarnation spawned
/// - t=~2.7 s    marker write #2, drop
/// - t=~4.8 s    watchdog fires, SIGKILL — max_restarts: 1 exhausted
/// - node_results['hang-after-init'] → Err(…Signal(9)…)
///
/// 10 s stop_after gives ~5 s of headroom above the ~5 s expected
/// total runtime, so the assertion lands on behavior not stop_after.
#[tokio::test(flavor = "multi_thread")]
async fn health_check_timeout_exhausts_restart_budget() {
    let status = std::process::Command::new("cargo")
        .args(["build", "-p", "hang-after-init-node"])
        .status()
        .expect("failed to build hang-after-init-node");
    assert!(status.success(), "hang-after-init-node build failed");

    let marker = Path::new("/tmp/dora-health-check-cycle.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/health-check-cycle.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        Some(Duration::from_secs(10)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let contents = std::fs::read_to_string(marker)
        .expect("marker file should exist — the node writes it on every spawn");
    let incarnations = contents.lines().count();
    let _ = std::fs::remove_file(marker);
    eprintln!("hang-after-init-node incarnations observed: {incarnations}");

    // Core contract: with max_restarts=1 the daemon spawns the node
    // exactly twice (initial + one respawn). A regression that lost
    // track of the restart budget across health-check kills would
    // either loop forever (>>2) or stop at 1.
    assert_eq!(
        incarnations, 2,
        "expected exactly 2 incarnations (initial + 1 respawn), got {incarnations}. marker:\n{contents}"
    );

    // After exhausting max_restarts the daemon must record an Err
    // for the node. Same assertion class as
    // `max_restarts_exhaustion_marks_node_failed` but driven by
    // health-check SIGKILL rather than self-inflicted panics.
    let node_result = dr
        .node_results
        .get(&"hang-after-init".to_string().into())
        .expect("hang-after-init should be in node_results");
    assert!(
        node_result.is_err(),
        "after two health-check SIGKILLs with max_restarts: 1, expected Err; got {node_result:?}"
    );
}

/// Planned-stop SIGTERM of a non-cooperative node is reported as clean.
///
/// `fire-and-forget-source-node` never polls `events.recv()` so it cannot
/// honor the cooperative `Event::Stop`. With `--stop-after` shorter than
/// the node's wall-clock runtime, the daemon must SIGTERM it after the
/// grace period. Before dora-rs/dora#1882's fix, the daemon reported the
/// resulting non-zero exit as a node failure (`exited with code 143` for
/// wrapper-spawned nodes, `killed by signal SIGTERM` for direct spawns).
/// After the fix, the daemon recognizes the SIGTERM-like exit as a clean
/// stop because the operator asked the dataflow to stop.
#[tokio::test(flavor = "multi_thread")]
async fn planned_stop_sigterm_reports_clean() {
    ensure_fire_and_forget_built();

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/planned-stop-sigterm.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // Node loops for 100s; we stop the dataflow at 3s, well before it
        // would finish naturally. Long enough for at least one output to
        // fire, short enough that the test stays fast.
        Some(Duration::from_secs(3)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete without error");
    eprintln!(
        "dataflow completed with {} node results",
        dr.node_results.len()
    );
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }

    let node_result = dr
        .node_results
        .get(&"fire-and-forget".to_string().into())
        .expect("fire-and-forget should be in node_results");
    assert!(
        node_result.is_ok(),
        "fire-and-forget node SIGTERMed during operator-requested stop should be reported as Ok(()); got {node_result:?}"
    );
}

/// An unpaced burst into a slow `queue_policy: backpressure` consumer is
/// delivered without loss (dora-rs/dora#3397).
///
/// This is the shape of `dora replay --speed 0`: the replay CLI puts every
/// replayed input under `backpressure` (which pins the producer to the
/// daemon path, #3429) and sizes its queue to the recorded count, then the
/// replay node emits the whole recording as fast as the daemon accepts it.
/// The daemon path's own buffers for the edge — the 1000-slot per-node
/// channel plus the listener's queue — hold far less than a real recording,
/// and `send_output_to_local_receivers` used to `try_send` and drop with a
/// warning when they were full, while the producer's `send_output` still
/// returned `Ok` and the run exited 0.
///
/// Fixture: 6000 numbered messages into a consumer that stalls for 3 s on
/// the first one. Its ingress channel (sized from its queue sizes) and the
/// daemon-side buffers hold about 4000 between them, so the tail of the
/// burst arrives while everything is full. The sink records how many
/// messages it received and how many sequence gaps it saw; both must be
/// exact — `received == 6000` alone would pass a run that dropped one
/// message and duplicated another.
#[tokio::test(flavor = "multi_thread")]
async fn backpressure_edge_delivers_unpaced_burst_without_loss() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "burst-source-node",
            "-p",
            "slow-sequence-sink-node",
        ])
        .status()
        .expect("failed to build backpressure burst test nodes");
    assert!(
        status.success(),
        "backpressure burst test nodes build failed"
    );

    let record = Path::new("/tmp/dora-backpressure-burst-delivery.log");
    let _ = std::fs::remove_file(record);

    let dataflow_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/dataflows/backpressure-burst-delivery.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // The sink stalls 3 s, then drains at full speed; the source closes
        // its output when it exits, so the run ends on its own well before
        // this.
        Some(Duration::from_secs(60)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    for (id, r) in &dr.node_results {
        eprintln!("  {id}: {r:?}");
    }
    assert!(
        dr.node_results.values().all(|r| r.is_ok()),
        "every node should exit cleanly: {:?}",
        dr.node_results
    );

    let contents = std::fs::read_to_string(record)
        .expect("sink record should exist — the sink writes it when its input closes");
    let _ = std::fs::remove_file(record);
    let (received, gaps, _elapsed_ms, _others) = parse_sink_record(&contents);
    assert_eq!(
        (received, gaps),
        ("6000", "0"),
        "the backpressure edge lost data: sink received {received} of 6000 messages with \
         {gaps} sequence gaps (a daemon-path drop while the producer's send_output reported Ok)"
    );
}

/// `<received> <gaps> <elapsed_ms> <others>`, as `slow-sequence-sink-node`
/// writes it.
fn parse_sink_record(contents: &str) -> (&str, &str, u64, &str) {
    let mut fields = contents.trim().split(' ');
    let received = fields.next().expect("received count");
    let gaps = fields.next().expect("gap count");
    let elapsed_ms = fields
        .next()
        .and_then(|ms| ms.parse().ok())
        .expect("elapsed ms");
    let others = fields.next().expect("other-input count");
    (received, gaps, elapsed_ms, others)
}

/// A held message is delivered as the consumer makes room, not when its
/// producer next sends or exits (PR #3590 review).
///
/// Same burst and stall as above, plus a second producer that sends one
/// message on its own backpressure edge while the burst has the consumer's
/// channel full, and then stays alive and idle. A held delivery that only
/// progressed on its producer's own next request would sit until the run's
/// `stop_after` makes that producer exit — and a producer waiting for a
/// reply from the very receiver it is held for would wait forever. The
/// sink records the time from its first input to its last on any input:
/// with the 3 s stall that is a few seconds, not the 20 s `stop_after`.
#[tokio::test(flavor = "multi_thread")]
async fn backpressure_edge_delivers_held_tail_while_producer_is_idle() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "burst-source-node",
            "-p",
            "slow-sequence-sink-node",
        ])
        .status()
        .expect("failed to build backpressure burst test nodes");
    assert!(
        status.success(),
        "backpressure burst test nodes build failed"
    );

    let record = Path::new("/tmp/dora-backpressure-burst-idle-producer.log");
    let _ = std::fs::remove_file(record);

    let dataflow_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/dataflows/backpressure-burst-idle-producer.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // The producer never exits on its own; this is what ends the run.
        Some(Duration::from_secs(20)),
        false,
        None,
        None,
    )
    .await;

    let dr = result.expect("dataflow should complete");
    assert!(
        dr.node_results.values().all(|r| r.is_ok()),
        "every node should exit cleanly: {:?}",
        dr.node_results
    );

    let contents = std::fs::read_to_string(record)
        .expect("sink record should exist — the sink writes it when its stream ends");
    let _ = std::fs::remove_file(record);
    let (received, gaps, elapsed_ms, others) = parse_sink_record(&contents);
    eprintln!("sink record: {received} received, {gaps} gaps, {elapsed_ms} ms, {others} other");
    assert_eq!(
        (received, gaps),
        ("6000", "0"),
        "the backpressure edge lost data"
    );
    assert_eq!(
        others, "1",
        "the sporadic producer's held message never reached the sink: it waited for its \
         producer's next request, which never came"
    );
    assert!(
        elapsed_ms < 10_000,
        "the held message arrived only after {elapsed_ms} ms — it waited for its producer's \
         exit at stop_after instead of for the receiver to make room"
    );
}

/// A restarted node gets the last message of a `retained_outputs` output again.
///
/// This is the hard case: the source sends `value` once and exits, so nothing
/// but the daemon still has the value when the consumer comes back. The
/// consumer crashes in its first incarnation only after its input was closed,
/// which proves that the source was gone. Each incarnation must see the value
/// once, before or after the close: the event stream may yield `InputClosed`
/// ahead of an input that is still queued.
#[tokio::test(flavor = "multi_thread")]
async fn retained_output_is_delivered_to_a_restarted_node() {
    let status = std::process::Command::new("cargo")
        .args([
            "build",
            "-p",
            "emit-then-exit-source-node",
            "-p",
            "crash-after-input-closed-node",
        ])
        .status()
        .expect("failed to build retained-output test crates");
    assert!(status.success(), "retained-output test crates build failed");

    let marker = Path::new("/tmp/dora-retained-output-restart.log");
    let _ = std::fs::remove_file(marker);

    let dataflow_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/dataflows/retained-output-restart.yml");

    let result = Daemon::run_dataflow(
        &dataflow_path,
        None,
        None,
        SessionId::generate(),
        false,
        LogDestination::Tracing,
        None,
        // The run ends on its own in about a second; this is only a safety net.
        Some(Duration::from_secs(20)),
        false,
        None,
        None,
    )
    .await;
    result.expect("dataflow should complete");

    let contents = std::fs::read_to_string(marker).expect("the consumer writes a marker file");
    let _ = std::fs::remove_file(marker);
    let lines: Vec<_> = contents.lines().collect();
    let [first, second] = lines
        .split(|line| line.starts_with("start:"))
        .skip(1)
        .collect::<Vec<_>>()[..]
    else {
        panic!("expected two incarnations:\n{contents}");
    };
    for incarnation in [first, second] {
        let mut events = incarnation.to_vec();
        events.sort_unstable();
        assert_eq!(events, ["closed", "value:42"], "marker:\n{contents}");
    }
}
