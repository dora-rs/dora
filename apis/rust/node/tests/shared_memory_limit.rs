//! Real-runtime regression for messages lost because a receiver may not lock
//! enough memory to open the sender's shared memory (dora-rs/dora#4749).
//!
//! Driven by `contract_messages_survive_locked_memory_limit` in
//! `tests/example-smoke.rs` with the CLI built from the checkout. By hand:
//!
//! ```text
//! cargo build -p dora-cli
//! cargo test -p dora-node-api --test shared_memory_limit receiver_gets_every -- --ignored --nocapture
//! ```
//!
//! `DORA_SHM_LIMIT_TEST_CLI` overrides the CLI path.
#![cfg(target_os = "linux")]

use dora_node_api::{DoraNode, Event, IntoArrow};
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
    thread,
    time::Duration,
};

/// Locked-memory limit of the run, in KiB. Zenoh locks every segment a process
/// creates or opens: the pool of each node ([`POOL_SIZE`]) plus 1280 KiB of
/// bookkeeping per sender. That leaves room for the sender (3328 KiB) but not
/// for the receiver, which needs its own pool as well (5376 KiB).
const LOCKED_MEMORY_LIMIT_KIB: u32 = 4096;
const POOL_SIZE: &str = "2097152";
const MESSAGES: u64 = 60;
const MESSAGE_INTERVAL: Duration = Duration::from_millis(5);
/// Large enough for shared memory.
const PAYLOAD_BYTES: usize = 64 * 1024;
/// One message in this many has a payload of 8 bytes, which doesn't use shared
/// memory. It must not overtake the large ones.
const SMALL_EVERY: u64 = 3;

#[test]
#[ignore = "requires the dora CLI built from this checkout (see module docs)"]
fn receiver_gets_every_message_without_access_to_the_pool() -> eyre::Result<()> {
    if ignores_memory_limit()? {
        eprintln!("skipping: this process may lock memory without a limit (CAP_IPC_LOCK)");
        return Ok(());
    }
    let cli = cli_path()?;
    let executable = std::env::current_exe()?;
    let root = std::env::temp_dir().join(format!("dora-shm-limit-{}", uuid::Uuid::now_v7()));
    fs::create_dir_all(&root)?;
    let result = root.join("received.txt");
    let graph = serde_json::json!({"nodes": [
        {"id": "receiver", "path": executable, "args": "--ignored --exact receiver_node --nocapture",
         "env": {"DORA_SHM_LIMIT_RESULT": result},
         "inputs": {"data": {"source": "sender/data", "queue_size": MESSAGES}}},
        {"id": "sender", "path": executable, "args": "--ignored --exact sender_node --nocapture",
         "outputs": ["data"]}
    ]});
    let graph_path = root.join("graph.yaml");
    fs::write(&graph_path, serde_yaml::to_string(&graph)?)?;
    let output = Command::new("sh")
        .arg("-c")
        .arg(format!(
            "ulimit -l {LOCKED_MEMORY_LIMIT_KIB} && exec \"$0\" \"$@\""
        ))
        .arg(&cli)
        .args(["run", "--stop-after", "20s"])
        .arg(&graph_path)
        .env("DORA_NODE_SHM_POOL_SIZE", POOL_SIZE)
        .current_dir(&root)
        .output()?;
    fs::write(root.join("stdout.log"), &output.stdout)?;
    fs::write(root.join("stderr.log"), &output.stderr)?;
    let received =
        fs::read_to_string(&result).unwrap_or_else(|err| format!("<no result file: {err}>"));
    let expected = format!("{:?}", (0..MESSAGES).collect::<Vec<_>>());
    if !output.status.success() || received != expected {
        // Keep the scratch directory: it is the evidence.
        eyre::bail!(
            "dora run exited with {:?}, receiver got {received}; evidence kept at {}",
            output.status,
            root.display()
        );
    }
    let _ = fs::remove_dir_all(&root);
    Ok(())
}

/// Whether `ulimit -l` has no effect on this process, and thus on the nodes.
fn ignores_memory_limit() -> eyre::Result<bool> {
    const CAP_IPC_LOCK: u64 = 1 << 14;
    let status = fs::read_to_string("/proc/self/status")?;
    let effective = status
        .lines()
        .find_map(|line| line.strip_prefix("CapEff:"))
        .ok_or_else(|| eyre::eyre!("no CapEff in /proc/self/status"))?;
    Ok(u64::from_str_radix(effective.trim(), 16)? & CAP_IPC_LOCK != 0)
}

/// The CLI that runs the dataflow: `DORA_SHM_LIMIT_TEST_CLI`, else the
/// workspace's own debug build. Never a bare `dora` from `PATH`, which would
/// silently validate whatever install happens to come first (the same hazard
/// `dora_bin` in `tests/example-smoke.rs` guards against).
fn cli_path() -> eyre::Result<PathBuf> {
    if let Some(cli) = std::env::var_os("DORA_SHM_LIMIT_TEST_CLI") {
        return Ok(cli.into());
    }
    let target_root = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../target"));
    let cli = target_root.join("debug").join("dora");
    eyre::ensure!(
        cli.exists(),
        "no dora CLI at {}; run `cargo build -p dora-cli` or set DORA_SHM_LIMIT_TEST_CLI",
        cli.display()
    );
    Ok(cli)
}

/// The two node helpers below are meant to be launched by the daemon. Run
/// outside a dataflow — say, by a blanket `--include-ignored` sweep — they
/// have no node config and must not fail the suite.
fn launched_as_node(name: &str) -> bool {
    if std::env::var_os("DORA_NODE_CONFIG").is_some() {
        return true;
    }
    eprintln!("{name}: not launched as a dataflow node; nothing to do");
    false
}

#[test]
#[ignore = "helper process launched as a dataflow node"]
fn sender_node() -> eyre::Result<()> {
    if !launched_as_node("sender_node") {
        return Ok(());
    }
    let (mut node, _events) = DoraNode::init_from_env()?;
    for i in 0..MESSAGES {
        let mut payload = i.to_le_bytes().to_vec();
        if i % SMALL_EVERY != 0 {
            payload.resize(PAYLOAD_BYTES, 0);
        }
        node.send_output("data".into(), Default::default(), payload.into_arrow())?;
        thread::sleep(MESSAGE_INTERVAL);
    }
    Ok(())
}

#[test]
#[ignore = "helper process launched as a dataflow node"]
fn receiver_node() -> eyre::Result<()> {
    if !launched_as_node("receiver_node") {
        return Ok(());
    }
    let (_node, mut events) = DoraNode::init_from_env()?;
    let mut received = Vec::new();
    while let Some(event) = events.recv() {
        if let Event::Input { data, .. } = event {
            let payload: Vec<u8> = (&data).try_into()?;
            received.push(u64::from_le_bytes(payload[..8].try_into()?));
        }
    }
    fs::write(
        std::env::var("DORA_SHM_LIMIT_RESULT")?,
        format!("{received:?}"),
    )?;
    Ok(())
}
