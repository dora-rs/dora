//! Real-runtime smoke tests for per-node `config:` delivery (`DoraNode::user_config` /
//! `DoraNode::user_config_as`) over both:
//! - **Local mode** (`dora run --stop-after`): in-process daemon spawn (`DORA_NODE_CONFIG` YAML + `DaemonCommunication::Tcp`).
//! - **Networked mode** (`dora up` + `dora start --detach` + `dora down`): full CLI -> WS `ControlRequest::to_wire_value` (`user_configs`) -> coordinator store -> daemon `ResolvedNode::config` -> spawned node.
//!
//! Driven by `tests/example-smoke.rs` with the CLI built from the checkout. By hand:
//!
//! ```text
//! cargo build -p dora-cli
//! cargo test -p dora-node-api --test user_config_smoke spawned_node_receives_user_config -- --ignored --nocapture
//! cargo test -p dora-node-api --test user_config_smoke networked_spawned_node_receives_user_config -- --ignored --nocapture
//! ```
//!
//! `DORA_USER_CONFIG_TEST_CLI` overrides the CLI path.

use dora_node_api::DoraNode;
use serde::Deserialize;
use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};

#[derive(Debug, Deserialize)]
struct TestNodeConfig {
    device: String,
    rate_hz: u32,
    timeout_s: f64,
}

fn write_test_dataflow(
    root: &Path,
    executable: &Path,
    result_path: &Path,
) -> eyre::Result<PathBuf> {
    // Exercise both a node with rich YAML `config:` (including `.inf`) and a
    // sibling node without `config:` (`None`), spawned through the real
    // daemon TCP `DaemonCommunication` + `DORA_NODE_CONFIG` YAML path.
    let yaml = format!(
        r#"nodes:
  - id: configured
    path: {exe}
    args: "--ignored --exact configured_node --nocapture"
    env:
      DORA_USER_CONFIG_RESULT: {result}
    config:
      device: /dev/ttyUSB0
      rate_hz: 200
      timeout_s: .inf
  - id: unconfigured
    path: {exe}
    args: "--ignored --exact unconfigured_node --nocapture"
"#,
        exe = serde_json::to_string(&executable.to_string_lossy())?,
        result = serde_json::to_string(&result_path.to_string_lossy())?,
    );
    let graph_path = root.join("dataflow.yml");
    fs::write(&graph_path, yaml)?;
    Ok(graph_path)
}

#[test]
#[ignore = "requires the dora CLI built from this checkout (see module docs)"]
fn spawned_node_receives_user_config() -> eyre::Result<()> {
    let cli = cli_path()?;
    let executable = std::env::current_exe()?;
    let root = std::env::temp_dir().join(format!("dora-user-config-{}", uuid::Uuid::now_v7()));
    fs::create_dir_all(&root)?;
    let result_path = root.join("result.txt");
    let graph_path = write_test_dataflow(&root, &executable, &result_path)?;

    let output = Command::new(&cli)
        .args(["run", "--stop-after", "5s"])
        .arg(&graph_path)
        .current_dir(&root)
        .output()?;
    fs::write(root.join("stdout.log"), &output.stdout)?;
    fs::write(root.join("stderr.log"), &output.stderr)?;

    let result =
        fs::read_to_string(&result_path).unwrap_or_else(|err| format!("<no result file: {err}>"));
    if !output.status.success() || result != "ok:/dev/ttyUSB0:200:inf" {
        eyre::bail!(
            "dora run exited with {:?}, node reported {result:?}; evidence kept at {}",
            output.status,
            root.display()
        );
    }
    let _ = fs::remove_dir_all(&root);
    Ok(())
}

struct NetworkCleanupGuard {
    cli: PathBuf,
    root: PathBuf,
    keep_on_drop: bool,
}

impl Drop for NetworkCleanupGuard {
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
fn networked_spawned_node_receives_user_config() -> eyre::Result<()> {
    let cli = cli_path()?;
    let executable = std::env::current_exe()?;
    let root = std::env::temp_dir().join(format!("dora-user-config-net-{}", uuid::Uuid::now_v7()));
    fs::create_dir_all(&root)?;
    let mut guard = NetworkCleanupGuard {
        cli: cli.clone(),
        root: root.clone(),
        keep_on_drop: true,
    };

    // Clean any leftover coordinator/daemon before starting.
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

    let result_path = root.join("result.txt");
    let graph_path = write_test_dataflow(&root, &executable, &result_path)?;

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

    let deadline = Instant::now() + Duration::from_secs(20);
    let mut result = String::new();
    while Instant::now() < deadline {
        if let Ok(text) = fs::read_to_string(&result_path) {
            result = text;
            if result == "ok:/dev/ttyUSB0:200:inf" {
                guard.keep_on_drop = false;
                return Ok(());
            }
        }
        thread::sleep(Duration::from_millis(100));
    }
    eyre::bail!(
        "networked dora start timed out waiting for user_config result (last={result:?}); evidence kept at {}",
        root.display()
    );
}

fn cli_path() -> eyre::Result<PathBuf> {
    if let Some(cli) = std::env::var_os("DORA_USER_CONFIG_TEST_CLI") {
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
        "no dora CLI at {}; run `cargo build -p dora-cli` or set DORA_USER_CONFIG_TEST_CLI",
        cli.display()
    );
    Ok(cli)
}

fn launched_as_node(name: &str) -> bool {
    if std::env::var_os("DORA_NODE_CONFIG").is_some() {
        return true;
    }
    eprintln!("{name}: not launched as a dataflow node; nothing to do");
    false
}

#[test]
#[ignore = "helper process launched as a dataflow node"]
fn configured_node() -> eyre::Result<()> {
    if !launched_as_node("configured_node") {
        return Ok(());
    }
    let (node, _events) = DoraNode::init_from_env()?;
    assert!(node.user_config()?.is_some(), "expected config: block");
    let cfg: TestNodeConfig = node
        .user_config_as()?
        .expect("expected deserialized config:");
    assert!(cfg.timeout_s.is_infinite() && cfg.timeout_s.is_sign_positive());
    let summary = format!("ok:{}:{}:inf", cfg.device, cfg.rate_hz);
    fs::write(std::env::var("DORA_USER_CONFIG_RESULT")?, summary)?;
    Ok(())
}

#[test]
#[ignore = "helper process launched as a dataflow node"]
fn unconfigured_node() -> eyre::Result<()> {
    if !launched_as_node("unconfigured_node") {
        return Ok(());
    }
    let (node, _events) = DoraNode::init_from_env()?;
    assert!(
        node.user_config()?.is_none(),
        "expected no config: block for unconfigured node"
    );
    Ok(())
}
