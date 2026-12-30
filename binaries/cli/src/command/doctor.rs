use std::io::{IsTerminal, Write};

use clap::Args;
use termcolor::{Color, ColorChoice, ColorSpec, WriteColor};

use crate::{
    command::{Executable, default_tracing},
    common::{
        CoordinatorOptions, connect_to_coordinator, expect_reply, query_running_dataflows,
        send_control_request,
    },
    ws_client::WsSession,
};
use dora_message::{cli_to_coordinator::ControlRequest, coordinator_to_cli::DataflowStatus};

/// Run comprehensive system diagnostics.
///
/// Checks coordinator, daemon, connected machines, running dataflows,
/// and per-node health. Returns non-zero exit code if any check fails.
///
/// Examples:
///
/// Run diagnostics:
///   dora doctor
///
/// Include dataflow validation:
///   dora doctor --dataflow dataflow.yml
#[derive(Debug, Args)]
#[clap(verbatim_doc_comment)]
pub struct Doctor {
    /// Path to a dataflow YAML to validate
    #[clap(long, value_name = "PATH", value_hint = clap::ValueHint::FilePath)]
    dataflow: Option<std::path::PathBuf>,

    #[clap(flatten)]
    coordinator: CoordinatorOptions,
}

impl Executable for Doctor {
    fn execute(self) -> eyre::Result<()> {
        default_tracing()?;
        doctor(self)
    }
}

fn doctor(args: Doctor) -> eyre::Result<()> {
    let color_choice = if std::io::stdout().is_terminal() {
        ColorChoice::Auto
    } else {
        ColorChoice::Never
    };
    let mut stdout = termcolor::StandardStream::stdout(color_choice);
    let mut failures = 0u32;

    // 1. CLI version
    pass(
        &mut stdout,
        &format!("CLI version: {}", env!("CARGO_PKG_VERSION")),
    )?;

    // Shared memory permissions (Linux only). dora uses /dev/shm for the
    // zero-copy SHM fast path on large payloads, but the node runtime
    // gracefully falls back to heap-buffered zenoh publishes when SHM is
    // unavailable, so a misconfigured /dev/shm is a perf concern, not a
    // correctness one — surface it as a WARN.
    #[cfg(target_os = "linux")]
    check_shared_memory(&mut stdout)?;

    // Locked-memory limit (Linux only). Zenoh mlocks every SHM segment into
    // RAM in both the sender and receiver, so a finite `ulimit -l` can cause
    // silent message loss when multiple senders or larger pools are active
    // (dora-rs/dora#4749).
    #[cfg(target_os = "linux")]
    check_memlock_limit(&mut stdout)?;

    // `uv` availability. `dora build --uv` and the managed Python env flow
    // depend on the `uv` binary being on PATH. Pure Rust/C++ users do not
    // need it, so surface as WARN, not FAIL.
    check_uv(&mut stdout)?;

    // 2. Coordinator connectivity
    let addr = args.coordinator.socket_addr();
    let session = match connect_to_coordinator(addr) {
        Ok(session) => {
            pass(&mut stdout, &format!("Coordinator: reachable at {addr}"))?;
            Some(session)
        }
        Err(e) => {
            fail(&mut stdout, &coordinator_connect_failure(&e))?;
            failures += 1;
            None
        }
    };

    // 3. Daemon connectivity
    if let Some(ref session) = session {
        match check_daemon(session) {
            Ok(true) => pass(&mut stdout, "Daemon: connected")?,
            Ok(false) => {
                fail(&mut stdout, "Daemon: not connected")?;
                failures += 1;
            }
            Err(e) => {
                fail(&mut stdout, &format!("Daemon: check failed ({e})"))?;
                failures += 1;
            }
        }
    }

    // 4. Connected machines
    if let Some(ref session) = session {
        match check_connected_machines(session) {
            Ok(machines) => {
                if machines.is_empty() {
                    warn(&mut stdout, "Connected machines: none")?;
                } else {
                    pass(
                        &mut stdout,
                        &format!("Connected machines: {}", machines.len()),
                    )?;
                    for m in &machines {
                        let heartbeat_str = format!("{}ms ago", m.last_heartbeat_ago_ms);
                        writeln!(stdout, "    {} (heartbeat: {heartbeat_str})", m.daemon_id)?;
                    }
                }
            }
            Err(e) => {
                fail(
                    &mut stdout,
                    &format!("Connected machines: check failed ({e})"),
                )?;
                failures += 1;
            }
        }
    }

    // 5. Active dataflows
    if let Some(ref session) = session {
        match query_running_dataflows(session) {
            Ok(list) => {
                let running = list
                    .0
                    .iter()
                    .filter(|d| d.status == DataflowStatus::Running)
                    .count();
                let failed = list
                    .0
                    .iter()
                    .filter(|d| d.status == DataflowStatus::Failed)
                    .count();
                let total = list.0.len();
                pass(
                    &mut stdout,
                    &format!("Dataflows: {running} running, {failed} failed, {total} total"),
                )?;
            }
            Err(e) => {
                fail(&mut stdout, &format!("Dataflows: query failed ({e})"))?;
                failures += 1;
            }
        }
    }

    // 6. Per-node health
    if let Some(ref session) = session {
        match check_node_health(session) {
            Ok(counts) => match node_health_report(counts) {
                NodeHealthReport::Fail(msg) => {
                    fail(&mut stdout, &msg)?;
                    failures += 1;
                }
                NodeHealthReport::Warn(msg) => warn(&mut stdout, &msg)?,
                NodeHealthReport::Pass(msg) => pass(&mut stdout, &msg)?,
                NodeHealthReport::Nothing => {}
            },
            Err(e) => {
                fail(&mut stdout, &format!("Nodes: check failed ({e})"))?;
                failures += 1;
            }
        }
    }

    // 7. Optional dataflow validation
    if let Some(dataflow_path) = &args.dataflow {
        match validate_dataflow(dataflow_path) {
            Ok(()) => pass(
                &mut stdout,
                &format!("Dataflow validation: {} OK", dataflow_path.display()),
            )?,
            Err(e) => {
                fail(
                    &mut stdout,
                    &format!(
                        "Dataflow validation: {} FAILED: {e}",
                        dataflow_path.display()
                    ),
                )?;
                failures += 1;
            }
        }
    }

    writeln!(stdout)?;
    if failures > 0 {
        eyre::bail!("{failures} check(s) failed");
    }
    pass(&mut stdout, "All checks passed")?;
    Ok(())
}

fn pass(stdout: &mut termcolor::StandardStream, msg: &str) -> eyre::Result<()> {
    let _ = stdout.set_color(ColorSpec::new().set_fg(Some(Color::Green)));
    write!(stdout, "  PASS ")?;
    let _ = stdout.reset();
    writeln!(stdout, " {msg}")?;
    Ok(())
}

fn fail(stdout: &mut termcolor::StandardStream, msg: &str) -> eyre::Result<()> {
    let _ = stdout.set_color(ColorSpec::new().set_fg(Some(Color::Red)));
    write!(stdout, "  FAIL ")?;
    let _ = stdout.reset();
    writeln!(stdout, " {msg}")?;
    Ok(())
}

fn warn(stdout: &mut termcolor::StandardStream, msg: &str) -> eyre::Result<()> {
    let _ = stdout.set_color(ColorSpec::new().set_fg(Some(Color::Yellow)));
    write!(stdout, "  WARN ")?;
    let _ = stdout.reset();
    writeln!(stdout, " {msg}")?;
    Ok(())
}

/// Pure evaluation of a directory's suitability as a POSIX shared-memory mount.
///
/// Returns one of four states based on `path`'s existence, type, and mode.
/// Separated from the I/O wrapper so it can be unit-tested against a tempdir.
#[cfg(target_os = "linux")]
#[derive(Debug)]
enum ShmState {
    Inaccessible(std::io::Error),
    NotADirectory,
    WrongMode { actual: u32, expected: u32 },
    Ok,
}

#[cfg(target_os = "linux")]
fn evaluate_shm(path: &std::path::Path) -> ShmState {
    use std::os::unix::fs::PermissionsExt;
    let metadata = match std::fs::metadata(path) {
        Ok(metadata) => metadata,
        Err(e) => return ShmState::Inaccessible(e),
    };
    if !metadata.is_dir() {
        return ShmState::NotADirectory;
    }
    let actual = metadata.permissions().mode() & 0o7777;
    let expected = 0o1777;
    if actual != expected {
        return ShmState::WrongMode { actual, expected };
    }
    ShmState::Ok
}

/// Check `/dev/shm` is a directory with mode `1777` (sticky, world-rwx).
///
/// dora's zero-copy fast path for large payloads uses zenoh SHM, which
/// allocates segments in `/dev/shm`. The node runtime treats SHM as
/// best-effort: if the provider can't be created or allocation fails,
/// it falls back to heap-buffered publishes (see
/// `apis/rust/node/src/node/mod.rs`). So a misconfigured `/dev/shm` is
/// a perf concern (heap copy on every large message), not a correctness
/// one — surface it as `WARN`, not `FAIL`. See dora-rs/dora#1352.
#[cfg(target_os = "linux")]
fn check_shared_memory(stdout: &mut termcolor::StandardStream) -> eyre::Result<()> {
    use std::path::Path;
    match evaluate_shm(Path::new("/dev/shm")) {
        ShmState::Inaccessible(e) => warn(
            stdout,
            &format!(
                "Shared memory: /dev/shm not accessible ({e}) — dora will run via heap fallback; \
                 for the zero-copy fast path run \
                 `sudo mkdir -p /dev/shm && sudo chmod 1777 /dev/shm` \
                 (in a container, pass `--shm-size=...` or mount a tmpfs at /dev/shm)"
            ),
        )?,
        ShmState::NotADirectory => warn(
            stdout,
            "Shared memory: /dev/shm exists but is not a directory — dora will run via heap fallback; \
             for the zero-copy fast path run `sudo chmod 1777 /dev/shm`",
        )?,
        ShmState::WrongMode { actual, expected } => warn(
            stdout,
            &format!(
                "Shared memory: /dev/shm has mode {actual:#o}, expected {expected:#o} — \
                 dora will run via heap fallback if SHM allocation is denied; \
                 for the zero-copy fast path run `sudo chmod 1777 /dev/shm`"
            ),
        )?,
        ShmState::Ok => pass(stdout, "Shared memory: /dev/shm mode is 1777")?,
    }
    Ok(())
}

#[cfg(target_os = "linux")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LimitValue {
    Unlimited,
    Bytes(u64),
}

#[cfg(target_os = "linux")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MemlockLimits {
    soft: LimitValue,
    hard: LimitValue,
}

#[cfg(target_os = "linux")]
#[derive(Debug, PartialEq, Eq)]
enum MemlockReport {
    Pass(String),
    Warn(String),
}

#[cfg(target_os = "linux")]
fn parse_limit_value(token: &str) -> Option<LimitValue> {
    if token == "unlimited" {
        Some(LimitValue::Unlimited)
    } else {
        token.parse::<u64>().ok().map(LimitValue::Bytes)
    }
}

#[cfg(target_os = "linux")]
fn parse_memlock_limits(proc_limits: &str) -> Option<MemlockLimits> {
    for line in proc_limits.lines() {
        let Some(rest) = line.strip_prefix("Max locked memory") else {
            continue;
        };
        if !rest.starts_with(char::is_whitespace) {
            continue;
        }
        let mut parts = rest.split_whitespace();
        let soft = parse_limit_value(parts.next()?)?;
        let hard = parse_limit_value(parts.next()?)?;
        if let Some(units) = parts.next()
            && units != "bytes"
        {
            return None;
        }
        return Some(MemlockLimits { soft, hard });
    }
    None
}

#[cfg(target_os = "linux")]
fn format_limit_bytes(bytes: u64) -> String {
    const MIB: u64 = 1024 * 1024;
    const KIB: u64 = 1024;
    if bytes >= MIB && bytes.is_multiple_of(MIB) {
        format!("{} MiB", bytes / MIB)
    } else if bytes >= KIB && bytes.is_multiple_of(KIB) {
        format!("{} KiB", bytes / KIB)
    } else {
        format!("{bytes} B")
    }
}

#[cfg(target_os = "linux")]
fn format_limit_value(value: LimitValue) -> String {
    match value {
        LimitValue::Unlimited => "unlimited".to_string(),
        LimitValue::Bytes(bytes) => format_limit_bytes(bytes),
    }
}

#[cfg(target_os = "linux")]
fn has_cap_bit(proc_status: &str, prefix: &str, bit: u32) -> bool {
    for line in proc_status.lines() {
        let Some(hex) = line.strip_prefix(prefix) else {
            continue;
        };
        let Ok(mask) = u64::from_str_radix(hex.trim(), 16) else {
            return false;
        };
        return (mask & (1u64 << bit)) != 0;
    }
    false
}

#[cfg(target_os = "linux")]
fn is_euid_root(proc_status: &str) -> bool {
    for line in proc_status.lines() {
        let Some(rest) = line.strip_prefix("Uid:") else {
            continue;
        };
        // Uid: <real> <effective> <saved> <fs>
        return rest.split_whitespace().nth(1) == Some("0");
    }
    false
}

#[cfg(target_os = "linux")]
fn is_initial_user_namespace(uid_map: &str) -> bool {
    let mut lines = uid_map.lines().filter(|line| !line.trim().is_empty());
    let Some(first) = lines.next() else {
        return false;
    };
    if lines.next().is_some() {
        return false;
    }
    let parts: Vec<&str> = first.split_whitespace().collect();
    parts == ["0", "0", "4294967295"]
}

/// Whether `CAP_IPC_LOCK` will actually bypass `RLIMIT_MEMLOCK` for child
/// processes spawned from this shell (`dora run`).
///
/// The kernel checks `capable(CAP_IPC_LOCK)` against the initial user
/// namespace, and file capabilities on `dora` (`CapEff` alone) are not
/// inherited across `execve` by child nodes unless `CAP_IPC_LOCK` is in
/// `CapAmb` or the process runs as root (`euid == 0` with `CapEff`).
#[cfg(target_os = "linux")]
fn child_nodes_inherit_cap_ipc_lock(proc_status: &str, uid_map: &str) -> bool {
    const CAP_IPC_LOCK_BIT: u32 = 14;
    if !is_initial_user_namespace(uid_map) {
        return false;
    }
    has_cap_bit(proc_status, "CapAmb:", CAP_IPC_LOCK_BIT)
        || (is_euid_root(proc_status) && has_cap_bit(proc_status, "CapEff:", CAP_IPC_LOCK_BIT))
}

#[cfg(target_os = "linux")]
fn evaluate_memlock_limits(limits: MemlockLimits) -> MemlockReport {
    match limits.soft {
        LimitValue::Unlimited => {
            MemlockReport::Pass("Locked memory limit (this shell): unlimited".to_string())
        }
        LimitValue::Bytes(soft_bytes) => {
            let soft_str = format_limit_bytes(soft_bytes);
            let hard_str = format_limit_value(limits.hard);
            let remediation = match limits.hard {
                LimitValue::Unlimited => "raise it with `ulimit -l unlimited`",
                LimitValue::Bytes(_) => {
                    "raise the hard limit via /etc/security/limits.conf (`memlock unlimited`), \
                     systemd `LimitMEMLOCK=infinity`, or Docker `--ulimit memlock=-1:-1`"
                }
            };
            MemlockReport::Warn(format!(
                "Locked memory limit (this shell): soft limit is {soft_str} (hard: {hard_str}) — \
                 for `dora run` and nodes started from this shell, Zenoh shared memory mlocks \
                 pools in every sender and receiver, so hitting this limit can silently drop \
                 messages; {remediation} (see docs/realtime-tuning.md)"
            ))
        }
    }
}

/// Check `RLIMIT_MEMLOCK` for this shell via `/proc/self/limits` (Linux only).
///
/// Zenoh locks every shared-memory segment into RAM in both the publisher and
/// every subscriber. On systems with a small default `ulimit -l` (such as
/// 8 MiB on Ubuntu 26.04), `mlock` can fail with `ENOMEM` and cause silent
/// message loss during startup (dora-rs/dora#4749). If `CAP_IPC_LOCK` is
/// effective in `/proc/self/status`, the kernel ignores `RLIMIT_MEMLOCK`.
#[cfg(target_os = "linux")]
fn check_memlock_limit(stdout: &mut termcolor::StandardStream) -> eyre::Result<()> {
    if let (Ok(status), Ok(uid_map)) = (
        std::fs::read_to_string("/proc/self/status"),
        std::fs::read_to_string("/proc/self/uid_map"),
    ) && child_nodes_inherit_cap_ipc_lock(&status, &uid_map)
    {
        pass(
            stdout,
            "Locked memory limit (this shell): CAP_IPC_LOCK is inherited (RLIMIT_MEMLOCK ignored)",
        )?;
        return Ok(());
    }
    match std::fs::read_to_string("/proc/self/limits") {
        Ok(contents) => match parse_memlock_limits(&contents) {
            Some(limits) => match evaluate_memlock_limits(limits) {
                MemlockReport::Pass(msg) => pass(stdout, &msg)?,
                MemlockReport::Warn(msg) => warn(stdout, &msg)?,
            },
            None => warn(
                stdout,
                "Locked memory limit (this shell): could not parse Max locked memory from /proc/self/limits",
            )?,
        },
        Err(e) => warn(
            stdout,
            &format!("Locked memory limit (this shell): could not read /proc/self/limits ({e})"),
        )?,
    }
    Ok(())
}

/// Check that `uv` is on PATH.
///
/// `dora build --uv` and the managed Python env flow (`<working-dir>/.dora/python-envs/<node-id>/`)
/// depend on the `uv` binary being available. Pure Rust/C++ users do not need it,
/// so report as `WARN`, not `FAIL` — a system without `uv` is still healthy if no
/// Python dataflows are involved.
fn check_uv(stdout: &mut termcolor::StandardStream) -> eyre::Result<()> {
    match std::process::Command::new("uv").arg("--version").output() {
        Ok(output) if output.status.success() => {
            let version = String::from_utf8_lossy(&output.stdout).trim().to_string();
            // `uv --version` prints `uv 0.4.18 (foo bar)`. Show whatever it gave us.
            let label = if version.is_empty() {
                "uv: available".to_string()
            } else {
                format!("uv: {version}")
            };
            pass(stdout, &label)?;
        }
        Ok(output) => {
            warn(
                stdout,
                &format!(
                    "uv: `uv --version` exited with {} — `dora build --uv` may misbehave",
                    output.status
                ),
            )?;
        }
        Err(_) => {
            warn(
                stdout,
                "uv: not installed — `dora build --uv` (managed Python envs) will fail. \
                 Install via `curl -LsSf https://astral.sh/uv/install.sh | sh`",
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod node_health_tests {
    use super::{NodeHealthCounts, NodeHealthReport, node_health_report, tally_node_status};
    use dora_message::daemon_to_coordinator::NodeStatus;

    #[test]
    fn restarting_node_is_not_counted_as_healthy() {
        let mut counts = NodeHealthCounts {
            total: 1,
            ..Default::default()
        };
        tally_node_status(&mut counts, Some(&NodeStatus::Restarting));
        assert_eq!(counts.healthy, 0);
        assert_eq!(counts.degraded, 1);
        // A flapping node must surface as a warning, never PASS.
        assert!(matches!(
            node_health_report(counts),
            NodeHealthReport::Warn(_)
        ));
    }

    #[test]
    fn missing_metrics_and_running_count_as_healthy() {
        let mut counts = NodeHealthCounts::default();
        tally_node_status(&mut counts, None);
        tally_node_status(&mut counts, Some(&NodeStatus::Running));
        assert_eq!(counts.healthy, 2);
    }

    #[test]
    fn all_stopped_is_not_reported_as_healthy() {
        let counts = NodeHealthCounts {
            total: 3,
            stopped: 3,
            ..Default::default()
        };
        assert_eq!(
            node_health_report(counts),
            NodeHealthReport::Pass("Nodes: 3 total, all stopped".to_string())
        );
    }

    #[test]
    fn healthy_with_some_stopped_reports_both() {
        let counts = NodeHealthCounts {
            total: 5,
            healthy: 2,
            stopped: 3,
            ..Default::default()
        };
        assert_eq!(
            node_health_report(counts),
            NodeHealthReport::Pass("Nodes: 5 total, 2 healthy, 3 stopped".to_string())
        );
    }

    #[test]
    fn all_healthy_has_no_stopped_suffix() {
        let counts = NodeHealthCounts {
            total: 2,
            healthy: 2,
            ..Default::default()
        };
        assert_eq!(
            node_health_report(counts),
            NodeHealthReport::Pass("Nodes: 2 total, 2 healthy".to_string())
        );
    }

    #[test]
    fn failed_takes_precedence_and_counts_reconcile() {
        let counts = NodeHealthCounts {
            total: 4,
            healthy: 1,
            degraded: 1,
            failed: 1,
            stopped: 1,
        };
        assert_eq!(
            node_health_report(counts),
            NodeHealthReport::Fail(
                "Nodes: 4 total, 1 healthy, 1 degraded, 1 failed, 1 stopped".to_string()
            )
        );
    }

    #[test]
    fn degraded_reports_warn() {
        let counts = NodeHealthCounts {
            total: 2,
            healthy: 1,
            degraded: 1,
            ..Default::default()
        };
        assert_eq!(
            node_health_report(counts),
            NodeHealthReport::Warn("Nodes: 2 total, 1 healthy, 1 degraded".to_string())
        );
    }

    #[test]
    fn no_nodes_reports_nothing() {
        assert_eq!(
            node_health_report(NodeHealthCounts::default()),
            NodeHealthReport::Nothing
        );
    }
}

#[cfg(all(test, target_os = "linux"))]
mod shm_tests {
    use super::{ShmState, evaluate_shm};
    use std::fs;
    use std::os::unix::fs::PermissionsExt;
    use tempfile::tempdir;

    #[test]
    fn inaccessible_when_path_is_missing() {
        let dir = tempdir().unwrap();
        let missing = dir.path().join("nope");
        assert!(matches!(evaluate_shm(&missing), ShmState::Inaccessible(_)));
    }

    #[test]
    fn not_a_directory_when_path_is_file() {
        let dir = tempdir().unwrap();
        let file = dir.path().join("not-a-dir");
        fs::write(&file, b"").unwrap();
        assert!(matches!(evaluate_shm(&file), ShmState::NotADirectory));
    }

    #[test]
    fn wrong_mode_when_directory_is_0755() {
        let dir = tempdir().unwrap();
        let shm = dir.path().join("shm");
        fs::create_dir(&shm).unwrap();
        fs::set_permissions(&shm, fs::Permissions::from_mode(0o755)).unwrap();
        match evaluate_shm(&shm) {
            ShmState::WrongMode { actual, expected } => {
                assert_eq!(actual, 0o755);
                assert_eq!(expected, 0o1777);
            }
            other => panic!("expected WrongMode, got {other:?}"),
        }
    }

    #[test]
    fn ok_when_directory_is_1777() {
        let dir = tempdir().unwrap();
        let shm = dir.path().join("shm");
        fs::create_dir(&shm).unwrap();
        fs::set_permissions(&shm, fs::Permissions::from_mode(0o1777)).unwrap();
        assert!(matches!(evaluate_shm(&shm), ShmState::Ok));
    }
}

#[cfg(all(test, target_os = "linux"))]
mod memlock_tests {
    use super::{
        LimitValue, MemlockLimits, MemlockReport, child_nodes_inherit_cap_ipc_lock,
        evaluate_memlock_limits, parse_memlock_limits,
    };

    const SAMPLE_LIMITS_FINITE: &str = "\
Limit                     Soft Limit           Hard Limit           Units     
Max cpu time              unlimited            unlimited            seconds   
Max locked memory         8388608              8388608              bytes     
Max open files            1024                 524288               files     
";

    const SAMPLE_LIMITS_UNLIMITED: &str = "\
Limit                     Soft Limit           Hard Limit           Units     
Max locked memory         unlimited            unlimited            bytes     
";

    #[test]
    fn parses_finite_memlock_limits() {
        assert_eq!(
            parse_memlock_limits(SAMPLE_LIMITS_FINITE),
            Some(MemlockLimits {
                soft: LimitValue::Bytes(8 * 1024 * 1024),
                hard: LimitValue::Bytes(8 * 1024 * 1024),
            })
        );
    }

    #[test]
    fn parses_unlimited_memlock_limits() {
        assert_eq!(
            parse_memlock_limits(SAMPLE_LIMITS_UNLIMITED),
            Some(MemlockLimits {
                soft: LimitValue::Unlimited,
                hard: LimitValue::Unlimited,
            })
        );
    }

    #[test]
    fn returns_none_when_entry_is_missing() {
        assert_eq!(
            parse_memlock_limits("Limit Soft Hard Units\nMax open files 1024 1024 files\n"),
            None
        );
    }

    #[test]
    fn warns_with_ulimit_hint_when_hard_limit_is_unlimited() {
        let report = evaluate_memlock_limits(MemlockLimits {
            soft: LimitValue::Bytes(8 * 1024 * 1024),
            hard: LimitValue::Unlimited,
        });
        match report {
            MemlockReport::Warn(msg) => {
                assert!(msg.contains("this shell"), "{msg}");
                assert!(msg.contains("8 MiB"), "{msg}");
                assert!(msg.contains("hard: unlimited"), "{msg}");
                assert!(msg.contains("ulimit -l unlimited"), "{msg}");
            }
            other => panic!("expected Warn, got {other:?}"),
        }
    }

    #[test]
    fn warns_with_hard_limit_hint_when_hard_limit_is_finite() {
        let report = evaluate_memlock_limits(MemlockLimits {
            soft: LimitValue::Bytes(8 * 1024 * 1024),
            hard: LimitValue::Bytes(8 * 1024 * 1024),
        });
        match report {
            MemlockReport::Warn(msg) => {
                assert!(msg.contains("this shell"), "{msg}");
                assert!(msg.contains("8 MiB"), "{msg}");
                assert!(msg.contains("hard: 8 MiB"), "{msg}");
                assert!(!msg.contains("ulimit -l unlimited"), "{msg}");
                assert!(msg.contains("LimitMEMLOCK=infinity"), "{msg}");
            }
            other => panic!("expected Warn, got {other:?}"),
        }
    }

    #[test]
    fn passes_when_soft_limit_is_unlimited() {
        assert_eq!(
            evaluate_memlock_limits(MemlockLimits {
                soft: LimitValue::Unlimited,
                hard: LimitValue::Unlimited,
            }),
            MemlockReport::Pass("Locked memory limit (this shell): unlimited".to_string())
        );
    }

    #[test]
    fn cap_ipc_lock_requires_initial_user_ns_and_inheritance() {
        let init_ns = "         0          0 4294967295\n";
        let user_ns = "         0       1000          1\n";

        // File capability on `dora` (non-root, no CapAmb) is not inherited by child nodes.
        let file_cap_only =
            "Uid:\t1000\t1000\t1000\t1000\nCapEff:\t0000000000004000\nCapAmb:\t0000000000000000\n";
        assert!(!child_nodes_inherit_cap_ipc_lock(file_cap_only, init_ns));

        // Ambient capability in initial user namespace is inherited.
        let ambient =
            "Uid:\t1000\t1000\t1000\t1000\nCapEff:\t0000000000004000\nCapAmb:\t0000000000004000\n";
        assert!(child_nodes_inherit_cap_ipc_lock(ambient, init_ns));
        assert!(!child_nodes_inherit_cap_ipc_lock(ambient, user_ns));

        // Root with CapEff in initial user namespace is inherited; user-ns root is not.
        let root_cap = "Uid:\t0\t0\t0\t0\nCapEff:\t0000000000004000\nCapAmb:\t0000000000000000\n";
        assert!(child_nodes_inherit_cap_ipc_lock(root_cap, init_ns));
        assert!(!child_nodes_inherit_cap_ipc_lock(root_cap, user_ns));
    }
}

/// The FAIL line for a failed coordinator connection.
///
/// Keeps the error instead of a generic "not reachable": a coordinator that
/// answers with 401 (missing/stale `--auth` token) or rejects the protocol
/// handshake (CLI/coordinator version mismatch) *is* reachable, and the
/// error already carries the matching hint (#3824). Continuation lines are
/// indented so they read as part of the FAIL entry.
fn coordinator_connect_failure(err: &eyre::Report) -> String {
    format!("Coordinator: {err:#}").replace('\n', "\n      ")
}

#[cfg(test)]
mod coordinator_connect_tests {
    use super::coordinator_connect_failure;
    use crate::common::connect_to_coordinator;
    use std::io::{Read, Write};
    use std::net::TcpListener;

    #[test]
    fn auth_failure_is_reported_not_as_unreachable() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 4096];
            let _ = stream.read(&mut buf);
            stream
                .write_all(b"HTTP/1.1 401 Unauthorized\r\nContent-Length: 0\r\n\r\n")
                .unwrap();
        });

        let err = connect_to_coordinator(addr)
            .err()
            .expect("401 must fail the connection");
        server.join().unwrap();
        let line = coordinator_connect_failure(&err);
        assert!(line.contains("authentication failed"), "{line}");
        assert!(line.contains("DORA_AUTH_TOKEN"), "{line}");
        assert!(!line.contains("not reachable"), "{line}");
    }

    #[test]
    fn refused_connection_points_at_dora_up() {
        let (_port, addr) = crate::common::refused_port();
        let err = connect_to_coordinator(addr)
            .err()
            .expect("closed port must fail the connection");
        let line = coordinator_connect_failure(&err);
        assert!(
            line.contains(&format!("cannot connect to coordinator at {addr}")),
            "{line}"
        );
        assert!(line.contains("dora up"), "{line}");
    }
}

fn check_daemon(session: &WsSession) -> eyre::Result<bool> {
    let reply = send_control_request(session, &ControlRequest::DaemonConnected)?;
    Ok(expect_reply!(reply, DaemonConnected(running))?)
}

fn check_connected_machines(
    session: &WsSession,
) -> eyre::Result<Vec<dora_message::coordinator_to_cli::DaemonInfo>> {
    let reply = send_control_request(session, &ControlRequest::ConnectedMachines)?;
    Ok(expect_reply!(reply, ConnectedDaemons(daemons))?)
}

/// Per-node health counts. `total` is every known node; the rest partition it
/// by status, with `stopped` holding cleanly-stopped nodes (which are neither
/// healthy nor faults).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct NodeHealthCounts {
    total: usize,
    healthy: usize,
    degraded: usize,
    failed: usize,
    stopped: usize,
}

/// The verdict `dora doctor` renders for the per-node health check. Kept as a
/// pure function of the counts so the message selection is unit-testable.
#[derive(Debug, PartialEq, Eq)]
enum NodeHealthReport {
    Fail(String),
    Warn(String),
    Pass(String),
    /// No nodes are known — nothing to report.
    Nothing,
}

fn node_health_report(counts: NodeHealthCounts) -> NodeHealthReport {
    let NodeHealthCounts {
        total,
        healthy,
        degraded,
        failed,
        stopped,
    } = counts;
    // Fold the stopped count into every message so the numbers reconcile with
    // `total` (which includes stopped nodes).
    let stopped_suffix = if stopped > 0 {
        format!(", {stopped} stopped")
    } else {
        String::new()
    };
    if failed > 0 {
        NodeHealthReport::Fail(format!(
            "Nodes: {total} total, {healthy} healthy, {degraded} degraded, {failed} failed{stopped_suffix}"
        ))
    } else if degraded > 0 {
        NodeHealthReport::Warn(format!(
            "Nodes: {total} total, {healthy} healthy, {degraded} degraded{stopped_suffix}"
        ))
    } else if healthy > 0 {
        NodeHealthReport::Pass(format!(
            "Nodes: {total} total, {healthy} healthy{stopped_suffix}"
        ))
    } else if total > 0 {
        // Every known node has stopped. Don't claim "all healthy" when nothing
        // is actually running.
        NodeHealthReport::Pass(format!("Nodes: {total} total, all stopped"))
    } else {
        NodeHealthReport::Nothing
    }
}

fn check_node_health(session: &WsSession) -> eyre::Result<NodeHealthCounts> {
    let reply = send_control_request(session, &ControlRequest::GetNodeInfo)?;
    let nodes = expect_reply!(reply, NodeInfoList(infos))?;

    let mut counts = NodeHealthCounts {
        total: nodes.len(),
        ..Default::default()
    };
    for node in &nodes {
        tally_node_status(&mut counts, node.metrics.as_ref().map(|m| &m.status));
    }
    Ok(counts)
}

/// Fold a single node's status into the health tally. Kept pure (no session)
/// so the status → bucket mapping is unit-testable.
///
/// `None` means the node has reported no metrics yet, which is treated as
/// healthy. A node in a restart loop is *not* healthy: `dora top` already
/// renders `Restarting` as a red fault state, so folding it into `healthy`
/// (as this previously did) let `doctor` report PASS and exit 0 for a
/// flapping node. It is counted as degraded instead, so `doctor` warns.
fn tally_node_status(
    counts: &mut NodeHealthCounts,
    status: Option<&dora_message::daemon_to_coordinator::NodeStatus>,
) {
    use dora_message::daemon_to_coordinator::NodeStatus;
    match status {
        None | Some(NodeStatus::Running) => counts.healthy += 1,
        Some(NodeStatus::Restarting | NodeStatus::Degraded) => counts.degraded += 1,
        Some(NodeStatus::Failed) => counts.failed += 1,
        Some(NodeStatus::Stopped) => counts.stopped += 1,
    }
}

fn validate_dataflow(path: &std::path::Path) -> eyre::Result<()> {
    use dora_core::descriptor::{Descriptor, DescriptorExt};
    let working_dir = crate::common::canonicalize_working_dir(None, path)?;
    Descriptor::blocking_read(path)?.check(&working_dir)?;
    Ok(())
}
