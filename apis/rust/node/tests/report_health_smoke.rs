//! End-to-end smoke test for `DoraNode::report_degraded` / `clear_degraded`
//! across both a spawned node (`DORA_NODE_CONFIG` YAML `capabilities`) and an
//! inputless dynamic node (`DynamicNodeConfigReplyV2` JSON `NodeConfigV2::capabilities`),
//! verifying live status transitions in `dora node list --format json` including
//! clean exit (`Stopped`), reconnection (`Degraded`), and abrupt `SIGKILL` crash
//! (`Failed`) with zero incoming deliveries.
//!
//! Driven by `contract_report_degraded_and_clear_end_to_end` in
//! `tests/example-smoke.rs` with the CLI built from the checkout. By hand:
//!
//! ```text
//! cargo build -p dora-cli
//! cargo test -p dora-node-api --test report_health_smoke report_degraded_and_clear_end_to_end -- --ignored --nocapture
//! ```
//!
//! `DORA_REPORT_HEALTH_TEST_CLI` overrides the CLI path.

use dora_node_api::DoraNode;
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

struct CleanupGuard {
    cli: PathBuf,
    root: PathBuf,
    keep_on_drop: bool,
}

impl Drop for CleanupGuard {
    fn drop(&mut self) {
        let _ = Command::new(&self.cli)
            .args(["stop", "--all"])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        let _ = Command::new(&self.cli)
            .arg("down")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        if !self.keep_on_drop {
            let _ = fs::remove_dir_all(&self.root);
        }
    }
}

#[test]
#[ignore = "requires the dora CLI built from this checkout (see module docs)"]
fn report_degraded_and_clear_end_to_end() -> eyre::Result<()> {
    let cli = cli_path()?;
    let executable = std::env::current_exe()?;
    let root = std::env::temp_dir().join(format!("dora-report-health-{}", uuid::Uuid::now_v7()));
    fs::create_dir_all(&root)?;

    let mut guard = CleanupGuard {
        cli: cli.clone(),
        root: root.clone(),
        keep_on_drop: true,
    };

    // Clean any stale daemon/coordinator before starting.
    let _ = Command::new(&cli)
        .args(["stop", "--all"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    let _ = Command::new(&cli)
        .arg("down")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    thread::sleep(Duration::from_secs(1));

    let clear_signal = root.join("clear.signal");
    let exit_signal = root.join("exit.signal");
    let done_signal = root.join("done.signal");
    let yaml = format!(
        r#"nodes:
  - id: spawned_bridge
    path: {exe}
    args: "--ignored --exact spawned_bridge_node --nocapture"
    env:
      DORA_HEALTH_CLEAR_SIGNAL: {clear}
      DORA_HEALTH_DONE_SIGNAL: {done}
  - id: dynamic_bridge
    path: dynamic
"#,
        exe = serde_json::to_string(&executable.to_string_lossy())?,
        clear = serde_json::to_string(&clear_signal.to_string_lossy())?,
        done = serde_json::to_string(&done_signal.to_string_lossy())?,
    );
    let graph_path = root.join("dataflow.yml");
    fs::write(&graph_path, yaml)?;

    let up_log_path = root.join("dora-up.log");
    let up_log = fs::File::create(&up_log_path)?;
    let up_status = Command::new(&cli)
        .arg("up")
        .env("HOME", &root)
        .env("USERPROFILE", &root)
        .stdin(Stdio::null())
        .stdout(up_log.try_clone()?)
        .stderr(up_log)
        .status()?;
    if !up_status.success() {
        let up_output = fs::read_to_string(&up_log_path).unwrap_or_default();
        let coord_log =
            fs::read_to_string(root.join(".dora/coordinator-stderr.log")).unwrap_or_default();
        eyre::bail!(
            "dora up failed with {up_status}\n--- dora-up.log ---\n{up_output}\n--- coordinator-stderr.log ---\n{coord_log}"
        );
    }

    let start_out = Command::new(&cli)
        .args(["start", "--detach"])
        .arg(&graph_path)
        .env("HOME", &root)
        .env("USERPROFILE", &root)
        .current_dir(&root)
        .output()?;
    eyre::ensure!(
        start_out.status.success(),
        "dora start failed: {}",
        String::from_utf8_lossy(&start_out.stderr)
    );

    // Spawn the dynamic bridge process separately (exercises DynamicNodeConfigReplyV2
    // JSON `capabilities` plumbing).
    let mut dynamic_child = Command::new(&executable)
        .args(["--ignored", "--exact", "dynamic_bridge_node", "--nocapture"])
        .env("DORA_HEALTH_DYNAMIC_ACTIVE", "1")
        .env("DORA_HEALTH_CLEAR_SIGNAL", &clear_signal)
        .env("DORA_HEALTH_EXIT_SIGNAL", &exit_signal)
        .current_dir(&root)
        .spawn()?;

    // 1. Wait until BOTH spawned_bridge and dynamic_bridge show `Degraded` in `dora node list`.
    wait_for_node_statuses(
        &cli,
        &[
            ("spawned_bridge", "Degraded"),
            ("dynamic_bridge", "Degraded"),
        ],
        Duration::from_secs(20),
    )?;

    // 2. Tell both nodes to call `clear_degraded()` and verify BOTH transition to `Running`.
    fs::write(&clear_signal, "clear")?;
    wait_for_node_statuses(
        &cli,
        &[("spawned_bridge", "Running"), ("dynamic_bridge", "Running")],
        Duration::from_secs(20),
    )?;

    // 3. Tell the dynamic node to exit cleanly (`OutputsDone`) and verify it transitions to `Stopped`.
    fs::write(&exit_signal, "exit")?;
    let dyn_status = dynamic_child.wait()?;
    eyre::ensure!(
        dyn_status.success(),
        "dynamic_bridge_node exited with {dyn_status}"
    );
    wait_for_node_statuses(
        &cli,
        &[("dynamic_bridge", "Stopped")],
        Duration::from_secs(20),
    )?;

    // 4. Reconnect a second inputless dynamic node instance, report Degraded,
    //    and abruptly kill it (`SIGKILL` / `Child::kill`) with zero deliveries.
    //    `dora node list` must observe `Degraded` -> `Failed` (not stuck `Degraded`).
    let mut crashed_child = Command::new(&executable)
        .args([
            "--ignored",
            "--exact",
            "dynamic_bridge_crash_node",
            "--nocapture",
        ])
        .env("DORA_HEALTH_DYNAMIC_ACTIVE", "1")
        .current_dir(&root)
        .spawn()?;
    wait_for_node_statuses(
        &cli,
        &[("dynamic_bridge", "Degraded")],
        Duration::from_secs(20),
    )?;
    crashed_child.kill()?;
    let _ = crashed_child.wait();
    wait_for_node_statuses(
        &cli,
        &[("dynamic_bridge", "Failed")],
        Duration::from_secs(20),
    )?;

    // Release the static node cleanly now that all dynamic-node transitions are verified.
    let _ = fs::write(&done_signal, "done");

    guard.keep_on_drop = false;
    Ok(())
}

fn wait_for_node_statuses(
    cli: &Path,
    expected: &[(&str, &str)],
    timeout: Duration,
) -> eyre::Result<()> {
    let deadline = Instant::now() + timeout;
    let mut last_stdout = String::new();
    while Instant::now() < deadline {
        let out = Command::new(cli)
            .args(["node", "list", "--format", "json"])
            .output()?;
        if out.status.success() {
            last_stdout = String::from_utf8_lossy(&out.stdout).into_owned();
            let mut matched = 0usize;
            for &(node_name, want_status) in expected {
                let ok = last_stdout.lines().any(|line| {
                    serde_json::from_str::<serde_json::Value>(line)
                        .ok()
                        .is_some_and(|v| {
                            v.get("node").and_then(|n| n.as_str()) == Some(node_name)
                                && v.get("status").and_then(|s| s.as_str()) == Some(want_status)
                        })
                });
                if ok {
                    matched += 1;
                }
            }
            if matched == expected.len() {
                return Ok(());
            }
        }
        thread::sleep(Duration::from_millis(250));
    }
    eyre::bail!(
        "timed out waiting for node statuses {expected:?}; last `dora node list --format json`:\n{last_stdout}"
    );
}

fn cli_path() -> eyre::Result<PathBuf> {
    if let Some(cli) = std::env::var_os("DORA_REPORT_HEALTH_TEST_CLI") {
        return Ok(cli.into());
    }
    let target_root = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../target"));
    let cli = target_root
        .join("debug")
        .join(format!("dora{}", std::env::consts::EXE_SUFFIX));
    eyre::ensure!(
        cli.exists(),
        "no dora CLI at {}; run `cargo build -p dora-cli` or set DORA_REPORT_HEALTH_TEST_CLI",
        cli.display()
    );
    Ok(cli)
}

fn wait_for_file(path: &Path, timeout: Duration) -> eyre::Result<()> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if path.exists() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(100));
    }
    eyre::bail!("timed out waiting for signal file {}", path.display());
}

#[test]
#[ignore = "helper process launched as a dataflow node"]
fn spawned_bridge_node() -> eyre::Result<()> {
    if std::env::var_os("DORA_NODE_CONFIG").is_none() {
        return Ok(());
    }
    let clear_signal = PathBuf::from(std::env::var("DORA_HEALTH_CLEAR_SIGNAL")?);
    let done_signal = PathBuf::from(std::env::var("DORA_HEALTH_DONE_SIGNAL")?);

    let (mut node, _events) = DoraNode::init_from_env()?;
    node.report_degraded("peer offline")?;
    wait_for_file(&clear_signal, Duration::from_secs(30))?;
    node.clear_degraded()?;
    // Stay alive until the test finishes verifying dynamic_bridge `Stopped` and
    // `Failed` (a static node exiting would finish the dataflow prematurely).
    wait_for_file(&done_signal, Duration::from_secs(120))?;
    Ok(())
}

#[test]
#[ignore = "helper process launched as a dynamic dataflow node"]
fn dynamic_bridge_node() -> eyre::Result<()> {
    if std::env::var_os("DORA_HEALTH_DYNAMIC_ACTIVE").is_none() {
        return Ok(());
    }
    let clear_signal = PathBuf::from(std::env::var("DORA_HEALTH_CLEAR_SIGNAL")?);
    let exit_signal = PathBuf::from(std::env::var("DORA_HEALTH_EXIT_SIGNAL")?);

    // Retry briefly while the daemon registers the dataflow after `dora start --detach`.
    let mut connected = None;
    let deadline = Instant::now() + Duration::from_secs(15);
    while Instant::now() < deadline {
        match DoraNode::init_from_node_id("dynamic_bridge".to_string().into()) {
            Ok((node, events)) => {
                connected = Some((node, events));
                break;
            }
            Err(_) => thread::sleep(Duration::from_millis(150)),
        }
    }
    let (mut node, _events) =
        connected.ok_or_else(|| eyre::eyre!("dynamic_bridge failed to connect"))?;
    node.report_degraded("link down")?;
    wait_for_file(&clear_signal, Duration::from_secs(30))?;
    node.clear_degraded()?;
    wait_for_file(&exit_signal, Duration::from_secs(30))?;
    Ok(())
}

#[test]
#[ignore = "helper process launched as a dynamic dataflow node that will be killed"]
fn dynamic_bridge_crash_node() -> eyre::Result<()> {
    if std::env::var_os("DORA_HEALTH_DYNAMIC_ACTIVE").is_none() {
        return Ok(());
    }
    let mut connected = None;
    let deadline = Instant::now() + Duration::from_secs(15);
    while Instant::now() < deadline {
        match DoraNode::init_from_node_id("dynamic_bridge".to_string().into()) {
            Ok((node, events)) => {
                connected = Some((node, events));
                break;
            }
            Err(_) => thread::sleep(Duration::from_millis(150)),
        }
    }
    let (mut node, mut events) =
        connected.ok_or_else(|| eyre::eyre!("dynamic_bridge_crash_node failed to connect"))?;
    node.report_degraded("before sigkill")?;
    // Block on the inputless event stream so the daemon listener is parked in
    // `NextEvent` when the parent kills this process.
    let _ = events.recv();
    Ok(())
}
