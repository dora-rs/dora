//! Stress test for the coordinator's topic relay (dora-rs/dora#4578).
//!
//! The relay carries `dora topic` data for clients that can't reach zenoh
//! themselves. Its debug traffic shares the coordinator with every control
//! request and daemon heartbeat, so the question this test answers is how
//! much a heavy relay load slows the control plane down. It runs the same
//! measurement twice on one deployment:
//!
//! 1. **idle**: the dataflow runs, but nothing subscribes to its topics, so
//!    the daemons stream no debug data;
//! 2. **loaded**: the same dataflow, with several `dora topic hz` processes
//!    reading every output through the relay. They run with
//!    `DORA_TOPIC_DIRECT=off`: the relay is the only path on `main` today, and
//!    once the direct zenoh path (dora-rs/dora#4295) lands, that variable keeps
//!    them on the relay instead of reading zenoh themselves.
//!
//! In each phase it times `ConnectedMachines` and `List` round trips, how late
//! each daemon heartbeat reaches the coordinator, and the `dora stop` that
//! ends the phase, and prints both phases side by side. For the loaded phase
//! it also reports where frames were lost on the way to the subscribers: the
//! relay drops what it cannot keep up with, so the load it actually carried
//! is set by its own throughput, and a change that lets more frames through
//! also puts more load on the coordinator. The sources pace themselves, so
//! the load they offer doesn't depend on the daemons under test, and the report
//! has what they should have sent next to what they did. Runs that sent it all
//! and dropped nothing carried all of the load they were given, and compare
//! directly; the test notes any run that fell short or dropped frames.
//!
//! It asserts only that the load happened (every subscriber received frames)
//! and that the control plane answered, not a latency bound: the numbers are
//! for comparing a change against `main` on the same machine, and a fixed
//! bound would be flaky on shared runners.
//!
//! Heavyweight (about 1.5 minutes), so `#[ignore]`d. Nightly CI runs it with a
//! short phase and a light load, only for its assertions. Run it explicitly,
//! with `--nocapture` to see the report:
//!
//! ```text
//! cargo test -p dora-examples --test topic-relay-stress-e2e -- \
//!     --ignored --nocapture control_plane_under_topic_relay_load
//! ```
//!
//! The load can be tuned through environment variables (defaults in
//! brackets): `DORA_STRESS_DAEMONS` [3], `DORA_STRESS_SUBSCRIBERS` [3],
//! `DORA_STRESS_PAYLOAD_BYTES` [204800], `DORA_STRESS_TICK_MS` [20] and
//! `DORA_STRESS_PHASE_SECS` [15]. With `DORA_STRESS_REPORT=<path>` the report
//! is also written there as tab-separated values. A daemon sends a heartbeat
//! only every 5 s, so use longer phases (`DORA_STRESS_PHASE_SECS=60`) to
//! compare heartbeat delays that differ by a few milliseconds.
//!
//! The deployment runs a release build unless `DORA_STRESS_PROFILE=debug`.
//! The relay is mostly JSON encoding and decoding, which an unoptimized build
//! runs many times slower, so a debug run mostly measures that. The report
//! names the profile, and only runs of the same profile compare.
//!
//! The default payload stays under what the relay forwards today. A daemon
//! drops a debug frame whose JSON encoding exceeds the 1 MiB control message
//! limit (dora-rs/dora#3535), and these payloads take about 3.6 characters a
//! byte in it.

use std::collections::BTreeMap;
use std::ffi::OsStr;
use std::fmt::Write as _;
use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::Once;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use dora_cli::WsSession;
use dora_message::{cli_to_coordinator::ControlRequest, coordinator_to_cli::ControlRequestReply};

static BUILD: Once = Once::new();

/// A control request left unanswered this long, or a `dora start` or `dora
/// stop` that takes longer, fails the test: the control plane is not slow but
/// stuck.
const MAX_CONTROL_REPLY: Duration = Duration::from_secs(30);
/// How long the teardown waits for `dora destroy` before it kills the
/// coordinator and daemons itself.
const MAX_DESTROY: Duration = Duration::from_secs(10);
/// Pause between two samples of the control plane.
const SAMPLE_INTERVAL: Duration = Duration::from_millis(100);
/// Time for the dataflow, or the subscribers, to settle before sampling.
const WARMUP: Duration = Duration::from_secs(3);
/// How long the subscribers keep reading after the sampling, so the loaded
/// phase's `dora stop` is timed under load. A slower stop is reported.
const STOP_MARGIN: Duration = Duration::from_secs(10);
/// How often a daemon sends the coordinator a heartbeat (the watchdog interval
/// in `binaries/daemon/src/lib.rs`), on a fixed schedule. Only a heartbeat
/// resets the age the coordinator reports (see [`heartbeat_delays`]).
const DAEMON_HEARTBEAT_INTERVAL: Duration = Duration::from_secs(5);

/// The cargo profile to build and run: see the module docs.
fn profile() -> &'static str {
    match std::env::var("DORA_STRESS_PROFILE").as_deref() {
        Err(_) | Ok("release") => "release",
        Ok("debug") => "debug",
        Ok(other) => panic!("DORA_STRESS_PROFILE={other} is neither release nor debug"),
    }
}

fn ensure_built() {
    BUILD.call_once(|| {
        let mut cargo = Command::new("cargo");
        cargo.args(["build", "-p", "dora-cli", "-p", "payload-source-node"]);
        if profile() == "release" {
            cargo.arg("--release");
        }
        let status = cargo.status().expect("failed to run cargo build");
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
    let path = target_dir().join(profile()).join(exe);
    assert!(
        path.exists(),
        "binary not found: {} (did ensure_built run?)",
        path.display()
    );
    path
}

fn env_or<T: std::str::FromStr>(name: &str, default: T) -> T {
    match std::env::var(name) {
        Ok(value) => value
            .parse()
            .unwrap_or_else(|_| panic!("{name}={value} is not a valid value")),
        Err(_) => default,
    }
}

/// Grab `n` currently free, distinct TCP ports, held open until all are
/// picked so no two servers are handed the same one.
fn free_ports(n: usize) -> Vec<u16> {
    let listeners: Vec<_> = (0..n)
        .map(|_| std::net::TcpListener::bind("127.0.0.1:0").expect("failed to bind ephemeral port"))
        .collect();
    listeners
        .iter()
        .map(|l| l.local_addr().expect("failed to read local addr").port())
        .collect()
}

fn wait_until(mut f: impl FnMut() -> bool, timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
    false
}

/// Wait for `child` to exit, or kill it after `timeout` and return `None`.
///
/// The `dora` CLI waits for the coordinator's replies without a timeout, so
/// the test waits for every `dora` command through here: a stuck coordinator
/// must fail the test rather than hang it. The short poll keeps the `dora stop`
/// timing exact to about a millisecond.
fn wait_within(child: &mut Child, timeout: Duration) -> std::io::Result<Option<ExitStatus>> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(status) = child.try_wait()? {
            return Ok(Some(status));
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let _ = child.wait();
            return Ok(None);
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn request(session: &WsSession, request: &ControlRequest) -> eyre::Result<ControlRequestReply> {
    let data = serde_json::to_vec(request)?;
    Ok(serde_json::from_slice(&session.request(&data)?)?)
}

/// Every log of the deployment, attached to a failure: a stall is only
/// diagnosable from the coordinator and daemon output.
struct Deployment {
    dora: PathBuf,
    coordinator_port: u16,
    daemons: usize,
    children: Vec<Child>,
    logs: Vec<PathBuf>,
}

impl Deployment {
    fn fail(&self, message: impl std::fmt::Display) -> ! {
        for path in &self.logs {
            eprintln!("--- {} ---", path.display());
            eprintln!("{}", std::fs::read_to_string(path).unwrap_or_default());
        }
        panic!("{message}");
    }

    fn dora(&self) -> Command {
        let mut command = Command::new(&self.dora);
        command.env("DORA_TOPIC_DIRECT", "off");
        command
    }

    /// Run `dora <subcommand> <args>` against the coordinator, with its stderr
    /// in `log`. Fails the test if the command fails, or is still running after
    /// [`MAX_CONTROL_REPLY`].
    fn run(&self, log: &Path, subcommand: &str, args: &[&OsStr]) {
        let stderr = std::fs::File::create(log).expect("create dora log");
        let status = self
            .dora()
            .arg(subcommand)
            .args(args)
            .arg("--coordinator-port")
            .arg(self.coordinator_port())
            .stdout(Stdio::null())
            .stderr(Stdio::from(stderr))
            .spawn()
            .and_then(|mut child| wait_within(&mut child, MAX_CONTROL_REPLY))
            .unwrap_or_else(|e| panic!("failed to run dora {subcommand}: {e}"));
        let problem = match status {
            Some(status) if status.success() => return,
            Some(status) => format!("failed ({status})"),
            None => format!("did not finish within {}s", MAX_CONTROL_REPLY.as_secs()),
        };
        let stderr = std::fs::read_to_string(log).unwrap_or_default();
        self.fail(format!("dora {subcommand} {problem}: {stderr}"));
    }

    fn coordinator_port(&self) -> String {
        self.coordinator_port.to_string()
    }

    fn coordinator_addr(&self) -> SocketAddr {
        SocketAddr::from(([127, 0, 0, 1], self.coordinator_port))
    }

    /// Count the frames the coordinator and daemons dropped, from their logs:
    /// `logs[0]` is the coordinator's, the rest the daemons'.
    fn drops(&self) -> Drops {
        let read = |path: &PathBuf| std::fs::read_to_string(path).unwrap_or_default();
        let coordinator = read(&self.logs[0]);
        Drops {
            daemon: self.logs[1..]
                .iter()
                .map(|path| daemon_drops(&read(path)))
                .sum(),
            coordinator_queue: coordinator_drops(&coordinator, COORDINATOR_QUEUE_DROP),
            coordinator_fanout: coordinator_drops(&coordinator, COORDINATOR_FANOUT_DROP),
        }
    }
}

/// Frames the relay dropped on the way to the subscribers, by where.
struct Drops {
    /// At a daemon, whose topic debug queue was full or the frame too big for
    /// a control message. One frame serves every subscription, so each of
    /// these is lost to every subscriber.
    daemon: u64,
    /// At the coordinator's topic debug queue, also before the fan-out.
    coordinator_queue: u64,
    /// At the coordinator's queue to a subscriber, all subscribers together.
    coordinator_fanout: u64,
}

/// The daemon warns once for each frame it drops (`binaries/daemon/src/node_events.rs`).
const DAEMON_DROP: &str = "dropping topic debug frame";
/// The coordinator warns at most every 5 s, with the count since its last
/// warning (`ws_daemon.rs` and `topic_subscriber.rs`). Drops after the last
/// warning can go unlogged, so its counts are lower bounds.
const COORDINATOR_QUEUE_DROP: &str =
    "topic debug frame(s): the coordinator's topic debug queue is full";
const COORDINATOR_FANOUT_DROP: &str = "topic debug frame(s): the CLI subscriber is not keeping up";
/// `dora topic hz` tells how many frames its own backlog dropped
/// (`DroppedFrames::report` in `binaries/cli/src/ws_client.rs`).
const CLIENT_DROP: &str = "messages were dropped because they arrived faster";

fn daemon_drops(log: &str) -> u64 {
    log.lines()
        .filter(|line| line.contains(DAEMON_DROP))
        .count() as u64
}

/// The sum of `N` over the coordinator's `dropped N <what>` warnings.
fn coordinator_drops(log: &str, what: &str) -> u64 {
    log.lines()
        .filter(|line| line.contains(what))
        .filter_map(|line| count_before(line, "dropped ", what))
        .sum()
}

/// What `dora topic hz` says its backlog dropped, from its stderr.
fn client_drops(log: &str) -> u64 {
    log.lines()
        .filter_map(|line| count_before(line, "note: ", CLIENT_DROP))
        .sum()
}

/// The number between `prefix` and ` suffix` in `line`, as in
/// `prefix 12 suffix`.
fn count_before(line: &str, prefix: &str, suffix: &str) -> Option<u64> {
    let (head, _) = line.split_once(&format!(" {suffix}"))?;
    head.rsplit_once(prefix)?.1.trim().parse().ok()
}

/// `destroy` first, so the daemons stop their own nodes. With `--force`, as a
/// failure usually leaves the dataflow running, and `destroy` refuses then. If
/// it doesn't finish, as with a stuck coordinator, killing the daemons is what
/// ends the nodes: a source exits once its daemon's connection closes.
impl Drop for Deployment {
    fn drop(&mut self) {
        let _ = self
            .dora()
            .args(["destroy", "--force", "--coordinator-port"])
            .arg(self.coordinator_port())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .and_then(|mut child| wait_within(&mut child, MAX_DESTROY));
        for child in &mut self.children {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

/// Start a coordinator and `daemons` named daemons (`M0`, `M1`, ...) on
/// loopback, and wait until all of them have registered.
fn deploy(tmp: &Path, daemons: usize) -> Deployment {
    let dora = bin("dora");
    let ports = free_ports(2 + daemons);
    let (coordinator_port, zenoh_port) = (ports[0], ports[1]);
    let zenoh_peer = format!("tcp/127.0.0.1:{zenoh_port}");

    let log = tmp.join("coordinator.log");
    let out = std::fs::File::create(&log).expect("create coordinator log");
    let err = out.try_clone().expect("clone coordinator log");
    let mut deployment = Deployment {
        dora: dora.clone(),
        coordinator_port,
        daemons,
        children: vec![
            Command::new(&dora)
                .arg("coordinator")
                .arg("--port")
                .arg(coordinator_port.to_string())
                .arg("--store")
                .arg(format!("redb:{}", tmp.join("coordinator.redb").display()))
                // The drop counts are read from the warnings in the logs, so
                // an inherited filter must not hide them.
                .env("RUST_LOG", "info")
                .stdout(Stdio::from(out))
                .stderr(Stdio::from(err))
                .spawn()
                .expect("failed to spawn coordinator"),
        ],
        logs: vec![log],
    };
    if !wait_until(
        || TcpStream::connect(("127.0.0.1", coordinator_port)).is_ok(),
        Duration::from_secs(20),
    ) {
        deployment.fail("coordinator did not accept connections within 20s");
    }

    // Distinct local listen ports, and an explicit zenoh rendezvous endpoint
    // so the daemons need no multicast (CI runners and containers have none).
    for (i, listen_port) in ports[2..].iter().enumerate() {
        let log = tmp.join(format!("daemon-M{i}.log"));
        let out = std::fs::File::create(&log).expect("create daemon log");
        let err = out.try_clone().expect("clone daemon log");
        deployment.children.push(
            Command::new(&dora)
                .arg("daemon")
                .arg("--machine-id")
                .arg(format!("M{i}"))
                .arg("--coordinator-port")
                .arg(coordinator_port.to_string())
                .arg("--local-listen-port")
                .arg(listen_port.to_string())
                .arg("--zenoh-peer")
                .arg(&zenoh_peer)
                .env("RUST_LOG", "info")
                .stdout(Stdio::from(out))
                .stderr(Stdio::from(err))
                .spawn()
                .expect("failed to spawn daemon"),
        );
        deployment.logs.push(log);
    }

    let addr = deployment.coordinator_addr();
    let registered = move || -> eyre::Result<usize> {
        let session = WsSession::connect(addr)?;
        match request(&session, &ControlRequest::ConnectedMachines)? {
            ControlRequestReply::ConnectedDaemons(daemons) => Ok(daemons.len()),
            other => eyre::bail!("unexpected reply to ConnectedMachines: {other:?}"),
        }
    };
    // On its own thread, like the sampler, as a request may never return. The
    // channel closes without a message if the daemons don't register in time.
    let timeout = Duration::from_secs(30);
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        if wait_until(|| registered().is_ok_and(|n| n >= daemons), timeout) {
            let _ = tx.send(());
        }
    });
    if rx.recv_timeout(timeout).is_err() {
        deployment.fail(format!("{daemons} daemons did not register within 30s"));
    }
    deployment
}

/// Where source `i` logs the time of each frame it sends.
fn sent_log(tmp: &Path, i: usize) -> PathBuf {
    tmp.join(format!("sent-source-{i}.log"))
}

/// How many frames the sources logged as sent between `from` and `to`.
fn sent_between(tmp: &Path, daemons: usize, from: SystemTime, to: SystemTime) -> u64 {
    let micros = |t: SystemTime| t.duration_since(UNIX_EPOCH).unwrap().as_micros();
    let (from, to) = (micros(from), micros(to));
    (0..daemons)
        .map(|i| {
            std::fs::read_to_string(sent_log(tmp, i))
                .unwrap_or_default()
                .lines()
                .filter_map(|line| line.parse::<u128>().ok())
                .filter(|sent| (from..to).contains(sent))
                .count() as u64
        })
        .sum()
}

/// How many frames `daemons` sources should send in `window`, at one every
/// `tick_ms` each.
fn offered_frames(daemons: usize, window: Duration, tick_ms: u64) -> u64 {
    (daemons as f64 * millis(window) / tick_ms as f64).round() as u64
}

/// Whether the sources sent clearly less than they should have: more than the
/// few frames by which the ends of the window can be off.
fn fell_short(sent: u64, offered: u64) -> bool {
    (sent as f64) < offered as f64 * 0.95
}

/// One payload source per daemon, each sending every `tick_ms`.
fn dataflow_yaml(tmp: &Path, daemons: usize, payload_bytes: usize, tick_ms: u64) -> String {
    let source = bin("payload-source-node");
    let mut yaml = String::from("debug:\n  enable_debug_inspection: true\nnodes:\n");
    for i in 0..daemons {
        write!(
            yaml,
            "  - id: source-{i}\n    \
             deploy:\n      machine: M{i}\n    \
             path: {path}\n    \
             outputs:\n      - payload\n    \
             env:\n      DORA_TEST_PAYLOAD_BYTES: \"{payload_bytes}\"\n      \
             DORA_TEST_INTERVAL_MS: \"{tick_ms}\"\n      \
             DORA_TEST_SENT_LOG: '{sent_log}'\n",
            path = source.display(),
            // Single-quoted, where a backslash in a Windows path is literal
            // and only a quote needs escaping, by doubling it.
            sent_log = sent_log(tmp, i).display().to_string().replace('\'', "''"),
        )
        .unwrap();
    }
    yaml
}

/// The samples of one phase: round trips in milliseconds, and when each
/// daemon's heartbeats reached the coordinator.
struct Samples {
    /// When the sampling started. The first sample's ages reach back before
    /// it, by up to a heartbeat interval.
    started: Instant,
    machines_rtt: Vec<f64>,
    list_rtt: Vec<f64>,
    /// Each daemon's heartbeat arrivals, oldest first. The first one is
    /// usually from before `started` (see [`heartbeat_delays`]).
    heartbeats: BTreeMap<String, Vec<HeartbeatArrival>>,
    /// Each daemon's heartbeat age in the last sample.
    last_age: BTreeMap<String, u64>,
}

/// When a heartbeat reached the coordinator: the time of a sample less the
/// age it reported, from the sample with the fastest round trip among those
/// that saw this heartbeat, as that one pins the time best.
#[derive(Clone, Copy)]
struct HeartbeatArrival {
    at: Instant,
    rtt: f64,
}

impl Samples {
    fn new(started: Instant) -> Self {
        Self {
            started,
            machines_rtt: Vec::new(),
            list_rtt: Vec::new(),
            heartbeats: BTreeMap::new(),
            last_age: BTreeMap::new(),
        }
    }

    fn push(&mut self, sample: Sample) {
        self.machines_rtt.push(sample.machines_rtt);
        self.list_rtt.push(sample.list_rtt);
        for (daemon, age) in sample.heartbeat_ages {
            let arrival = HeartbeatArrival {
                at: sample.taken_at - Duration::from_millis(age),
                rtt: sample.machines_rtt,
            };
            // The age only falls when a new heartbeat resets it.
            let new_heartbeat = self
                .last_age
                .insert(daemon.clone(), age)
                .is_none_or(|last| age < last);
            let arrivals = self.heartbeats.entry(daemon).or_default();
            match arrivals.last_mut() {
                Some(last) if !new_heartbeat => {
                    if arrival.rtt < last.rtt {
                        *last = arrival;
                    }
                }
                _ => arrivals.push(arrival),
            }
        }
    }
}

/// How late each heartbeat that arrived during the sampling of the idle and the
/// loaded phase reached the coordinator, in ms.
///
/// A daemon sends a heartbeat on a fixed 5 s schedule (a `tokio` interval,
/// which keeps its schedule when a tick is late), and the coordinator's age
/// resets when one arrives. So each arrival's offset from that schedule is its
/// absolute delay, whether the daemon's event loop or the coordinator's held it
/// up. No heartbeat arrives before it was sent, so the arrival earliest in the
/// schedule, of both phases, is the best estimate of the schedule itself. Both
/// phases are measured from it, which puts them on the same footing: a delay
/// is never negative, and includes whatever even the fastest heartbeat took.
///
/// A phase's first sample also sees the heartbeat before the sampling, which
/// may have arrived during `dora start` or before there were any subscribers.
/// It says nothing about the phase, so its delay is left out, but it is on the
/// same schedule and still helps to find it.
///
/// A loaded heartbeat almost a whole interval late (see `tolerance`) can't be
/// told from one that came slightly before the idle ones, and one later than
/// that reads as the next heartbeat.
fn heartbeat_delays(idle: &Samples, loaded: &Samples) -> (Vec<f64>, Vec<f64>) {
    let interval = millis(DAEMON_HEARTBEAT_INTERVAL);
    // How much earlier in the schedule than every idle arrival a loaded one
    // may be before it counts as late by almost an interval instead.
    let tolerance = interval / 20.0;
    let (mut idle_delays, mut loaded_delays) = (Vec::new(), Vec::new());
    for (daemon, idle_arrivals) in &idle.heartbeats {
        let loaded_arrivals = loaded.heartbeats.get(daemon).map_or(&[][..], Vec::as_slice);
        let reference = idle_arrivals[0].at;
        let offset = |arrival: &HeartbeatArrival| signed_millis(arrival.at, reference);
        // The earliest idle arrival's place in the schedule, with each place in
        // (-interval/2, interval/2].
        let idle_earliest = idle_arrivals
            .iter()
            .map(|arrival| {
                let place = offset(arrival).rem_euclid(interval);
                if place > interval / 2.0 {
                    place - interval
                } else {
                    place
                }
            })
            .fold(f64::INFINITY, f64::min);
        let after_idle_earliest = |arrival: &HeartbeatArrival| {
            (offset(arrival) - idle_earliest + tolerance).rem_euclid(interval) - tolerance
        };
        let earliest = idle_arrivals
            .iter()
            .chain(loaded_arrivals)
            .map(after_idle_earliest)
            .fold(f64::INFINITY, f64::min);
        let delay = |arrival: &HeartbeatArrival| after_idle_earliest(arrival) - earliest;
        let sampled = |arrivals: &[HeartbeatArrival], started: Instant| -> Vec<f64> {
            arrivals
                .iter()
                .filter(|arrival| arrival.at >= started)
                .map(delay)
                .collect()
        };
        idle_delays.extend(sampled(idle_arrivals, idle.started));
        loaded_delays.extend(sampled(loaded_arrivals, loaded.started));
    }
    (idle_delays, loaded_delays)
}

/// `a - b` in milliseconds, negative when `a` is earlier.
fn signed_millis(a: Instant, b: Instant) -> f64 {
    if a >= b {
        millis(a - b)
    } else {
        -millis(b - a)
    }
}

/// One sample of the control plane: round trips in milliseconds, and each
/// daemon's heartbeat age as the coordinator reported it at `taken_at`.
struct Sample {
    /// The middle of the `ConnectedMachines` round trip, the best guess at
    /// when the coordinator read the ages.
    taken_at: Instant,
    machines_rtt: f64,
    list_rtt: f64,
    heartbeat_ages: Vec<(String, u64)>,
}

fn millis(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

/// Time one `ConnectedMachines` and one `List` round trip, and read each
/// daemon's heartbeat age.
fn take_sample(session: &WsSession, daemons: usize) -> eyre::Result<Sample> {
    let started = Instant::now();
    let heartbeat_ages = match request(session, &ControlRequest::ConnectedMachines)? {
        // A daemon dropped for missed heartbeats would otherwise make the
        // heartbeat numbers look better, not worse.
        ControlRequestReply::ConnectedDaemons(connected) if connected.len() != daemons => {
            eyre::bail!("{} of {daemons} daemons still connected", connected.len())
        }
        ControlRequestReply::ConnectedDaemons(connected) => connected
            .iter()
            .map(|d| (d.daemon_id.to_string(), d.last_heartbeat_ago_ms))
            .collect(),
        other => eyre::bail!("unexpected reply to ConnectedMachines: {other:?}"),
    };
    let elapsed = started.elapsed();
    let taken_at = started + elapsed / 2;
    let machines_rtt = millis(elapsed);
    let started = Instant::now();
    match request(session, &ControlRequest::List)? {
        ControlRequestReply::DataflowList(_) => {}
        other => eyre::bail!("unexpected reply to List: {other:?}"),
    }
    Ok(Sample {
        taken_at,
        machines_rtt,
        list_rtt: millis(started.elapsed()),
        heartbeat_ages,
    })
}

/// Sample the control plane on its own connection until `stop` is set.
///
/// Runs on its own thread, because `WsSession::request` has no timeout: a
/// stuck coordinator must fail the test rather than hang it. Each sample is
/// sent on `samples` as soon as it is taken, so the caller sees a stall as
/// samples that stop arriving.
fn sample_control_plane(
    addr: SocketAddr,
    daemons: usize,
    stop: Arc<AtomicBool>,
    samples: mpsc::Sender<eyre::Result<Sample>>,
) {
    let session = match WsSession::connect(addr) {
        Ok(session) => session,
        Err(e) => {
            let _ = samples.send(Err(e));
            return;
        }
    };
    while !stop.load(Ordering::Acquire) {
        let sample = take_sample(&session, daemons);
        let failed = sample.is_err();
        if samples.send(sample).is_err() || failed {
            return;
        }
        std::thread::sleep(SAMPLE_INTERVAL);
    }
}

/// Collect samples for `duration`, failing if the control plane stops
/// answering for [`MAX_CONTROL_REPLY`].
fn collect_samples(deployment: &Deployment, duration: Duration) -> Samples {
    let addr = deployment.coordinator_addr();
    let daemons = deployment.daemons;
    let mut samples = Samples::new(Instant::now());
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel();
    let sampler = std::thread::spawn({
        let stop = stop.clone();
        move || sample_control_plane(addr, daemons, stop, tx)
    });

    let deadline = Instant::now() + duration;
    loop {
        if Instant::now() >= deadline {
            stop.store(true, Ordering::Release);
        }
        // Read until the sampler exits, rather than joining it: it may be
        // inside a request that never returns, and that must fail the test.
        match rx.recv_timeout(MAX_CONTROL_REPLY) {
            Ok(Ok(sample)) => samples.push(sample),
            Ok(Err(e)) => deployment.fail(format!("control request failed: {e:?}")),
            Err(mpsc::RecvTimeoutError::Timeout) => deployment.fail(format!(
                "the coordinator left a control request unanswered for {}s",
                MAX_CONTROL_REPLY.as_secs()
            )),
            Err(mpsc::RecvTimeoutError::Disconnected) if stop.load(Ordering::Acquire) => break,
            Err(mpsc::RecvTimeoutError::Disconnected) => {
                deployment.fail("the control plane sampler exited early")
            }
        }
    }
    sampler.join().expect("sampler thread panicked");
    samples
}

/// The `dora topic hz` processes of a phase, with their stderr logs. Killed
/// if a failure leaves any of them behind.
struct Subscribers(Vec<(Child, PathBuf)>);

impl Drop for Subscribers {
    fn drop(&mut self) {
        for (child, _) in &mut self.0 {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

struct Phase {
    name: &'static str,
    samples: Samples,
    stop: Duration,
    /// Frames each `dora topic hz` subscriber counted, if any subscribed.
    received: Vec<u64>,
    /// Frames each subscriber's own backlog dropped.
    client_dropped: Vec<u64>,
    /// Frames the sources sent from the subscribers' start to the stop.
    sent: u64,
    /// How long the sources ran from the subscribers' start until the stop was
    /// requested, and the frames they sent in that time. The stop itself is
    /// left out, as the sources end somewhere in it.
    before_stop: Duration,
    sent_before_stop: u64,
    /// How late each heartbeat sampled reached the coordinator, in ms. Needs the
    /// heartbeats of both phases to find their schedule, so set once both ran.
    heartbeat_delay: Vec<f64>,
}

/// Run the dataflow once: start it, optionally subscribe to it, sample the
/// control plane, then time its `dora stop` and collect the subscribers.
fn run_phase(
    deployment: &Deployment,
    tmp: &Path,
    name: &'static str,
    subscribers: usize,
    phase: Duration,
) -> Phase {
    let dataflow = tmp.join("dataflow.yml");
    let dataflow_name = format!("relay-stress-{name}");
    deployment.run(
        &tmp.join(format!("start-{name}.log")),
        "start",
        &[
            dataflow.as_ref(),
            "--name".as_ref(),
            dataflow_name.as_ref(),
            "--detach".as_ref(),
        ],
    );
    std::thread::sleep(WARMUP);

    // Long enough to cover its own warm-up, the sampling, and the stop.
    let hz_secs = (WARMUP + phase + STOP_MARGIN).as_secs();
    let subscribed = SystemTime::now();
    let mut hz = Subscribers(
        (0..subscribers)
            .map(|i| {
                // To a file rather than a pipe nobody reads until the end, so a
                // chatty subscriber can't block on a full pipe and look slow.
                let log = tmp.join(format!("hz-{name}-{i}.log"));
                let stderr = std::fs::File::create(&log).expect("create hz log");
                let child = deployment
                    .dora()
                    .args(["topic", "hz", "-d", &dataflow_name])
                    .arg("--duration")
                    .arg(hz_secs.to_string())
                    // The window prunes by arrival time, so one as long as the
                    // run makes the final count cover all of it.
                    .arg("--window")
                    .arg(hz_secs.to_string())
                    .arg("--coordinator-port")
                    .arg(deployment.coordinator_port())
                    .stdout(Stdio::piped())
                    .stderr(Stdio::from(stderr))
                    .spawn()
                    .expect("failed to spawn dora topic hz");
                (child, log)
            })
            .collect(),
    );
    if subscribers > 0 {
        std::thread::sleep(WARMUP);
    }

    let samples = collect_samples(deployment, phase);

    // Stop while the subscribers are still reading, so the loaded phase times
    // its stop under load too.
    let stop_requested = SystemTime::now();
    let started = Instant::now();
    deployment.run(
        &tmp.join(format!("stop-{name}.log")),
        "stop",
        &[dataflow_name.as_ref()],
    );
    let stop_time = started.elapsed();
    let sent = sent_between(tmp, deployment.daemons, subscribed, SystemTime::now());
    let sent_before_stop = sent_between(tmp, deployment.daemons, subscribed, stop_requested);

    if subscribers > 0 && stop_time > STOP_MARGIN {
        println!(
            "note: the {name} stop took longer than the subscribers' {}s margin, \
             so its end was not under load",
            STOP_MARGIN.as_secs()
        );
    }

    let mut received = Vec::with_capacity(subscribers);
    let mut client_dropped = Vec::with_capacity(subscribers);
    while !hz.0.is_empty() {
        // Out of the guard one at a time, so a failure still reaps the rest.
        let (mut child, log) = hz.0.remove(0);
        // Its `--duration` only starts once the coordinator has let it subscribe.
        let timeout = Duration::from_secs(hz_secs) + MAX_CONTROL_REPLY;
        let exited = wait_within(&mut child, timeout).expect("failed to wait for dora topic hz");
        if exited.is_none() {
            let stderr = std::fs::read_to_string(log).unwrap_or_default();
            deployment.fail(format!("dora topic hz did not finish: {stderr}"));
        }
        let output = child
            .wait_with_output()
            .expect("failed to wait for dora topic hz");
        let stderr = std::fs::read_to_string(log).unwrap_or_default();
        if !output.status.success() {
            deployment.fail(format!("dora topic hz failed: {stderr}"));
        }
        received.push(hz_frames(&String::from_utf8_lossy(&output.stdout)));
        client_dropped.push(client_drops(&stderr));
    }

    Phase {
        name,
        samples,
        stop: stop_time,
        received,
        client_dropped,
        sent,
        before_stop: stop_requested
            .duration_since(subscribed)
            .unwrap_or_default(),
        sent_before_stop,
        heartbeat_delay: Vec::new(),
    }
}

/// The `samples` count of the `ALL` row in `dora topic hz --duration`'s
/// final table: every frame the subscriber received, across all topics.
fn hz_frames(stdout: &str) -> u64 {
    stdout
        .lines()
        .find_map(|line| {
            let mut columns = line.split('\t');
            (columns.next()? == "ALL").then(|| columns.next_back()?.trim().parse().ok())?
        })
        .unwrap_or(0)
}

fn percentile(values: &[f64], p: f64) -> f64 {
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    if sorted.is_empty() {
        return f64::NAN;
    }
    let rank = (p / 100.0 * (sorted.len() - 1) as f64).round() as usize;
    sorted[rank]
}

/// The report: a `#` line naming the configuration, the control plane's
/// numbers for each phase, then the loaded phase's frames by where they went.
fn report(config: &str, phases: &[&Phase], frames: &[(String, i64)]) -> String {
    let mut out = format!("# {config}\nphase\tmetric\tn\tp50_ms\tp95_ms\tmax_ms\n");
    for phase in phases {
        for (metric, values) in [
            ("connected_machines_rtt", &phase.samples.machines_rtt),
            ("list_rtt", &phase.samples.list_rtt),
            ("heartbeat_delay", &phase.heartbeat_delay),
        ] {
            writeln!(
                out,
                "{}\t{metric}\t{}\t{:.1}\t{:.1}\t{:.1}",
                phase.name,
                values.len(),
                percentile(values, 50.0),
                percentile(values, 95.0),
                percentile(values, 100.0),
            )
            .unwrap();
        }
        let stop = millis(phase.stop);
        writeln!(
            out,
            "{}\tdora_stop\t1\t{stop:.1}\t{stop:.1}\t{stop:.1}",
            phase.name
        )
        .unwrap();
    }
    out.push_str("\nframes\tcount\n");
    for (what, count) in frames {
        writeln!(out, "{what}\t{count}").unwrap();
    }
    out
}

/// The loaded phase's frames: how many the sources should have sent and did
/// send until the stop was requested, how many they sent in all from the
/// subscribers' start to the end of the stop, where the relay dropped them,
/// what each subscriber got, and what is left unaccounted for.
///
/// A subscriber's unaccounted frames are what the sources sent less what it
/// received and what the daemons, the coordinator's queue and its own backlog
/// dropped. They include its share of the fan-out drops, the coordinator's
/// drops after its last warning, and the frames sent between the subscriber's
/// start and its subscription reaching the daemons. A count well past those
/// means a drop the test doesn't read, such as a reworded warning.
fn frame_counts(drops: &Drops, loaded: &Phase, offered: u64) -> Vec<(String, i64)> {
    let count = |n: u64| n as i64;
    let mut frames = vec![
        ("offered_before_stop".to_owned(), count(offered)),
        (
            "sent_before_stop".to_owned(),
            count(loaded.sent_before_stop),
        ),
        ("sent".to_owned(), count(loaded.sent)),
        ("dropped_daemon".to_owned(), count(drops.daemon)),
        (
            "dropped_coordinator_queue_at_least".to_owned(),
            count(drops.coordinator_queue),
        ),
        (
            "dropped_coordinator_fanout_at_least_all_subscribers".to_owned(),
            count(drops.coordinator_fanout),
        ),
    ];
    let upstream = count(drops.daemon + drops.coordinator_queue);
    for (i, (&received, &dropped)) in loaded
        .received
        .iter()
        .zip(&loaded.client_dropped)
        .enumerate()
    {
        frames.push((format!("received_subscriber_{i}"), count(received)));
        frames.push((format!("dropped_client_subscriber_{i}"), count(dropped)));
        frames.push((
            format!("unaccounted_subscriber_{i}"),
            count(loaded.sent) - upstream - count(received) - count(dropped),
        ));
    }
    frames
}

/// Measure the control plane with and without a heavy relay load. See the
/// module docs for what is measured and how to read the report.
#[test]
#[ignore = "heavyweight stress test, run explicitly with --ignored"]
fn control_plane_under_topic_relay_load() {
    ensure_built();

    let daemons = env_or("DORA_STRESS_DAEMONS", 3usize);
    let subscribers = env_or("DORA_STRESS_SUBSCRIBERS", 3usize);
    let payload_bytes = env_or("DORA_STRESS_PAYLOAD_BYTES", 200 * 1024usize);
    let tick_ms = env_or("DORA_STRESS_TICK_MS", 20u64);
    let phase = Duration::from_secs(env_or("DORA_STRESS_PHASE_SECS", 15u64));
    assert!(
        daemons > 0 && subscribers > 0,
        "need a daemon and a subscriber"
    );
    assert!(tick_ms > 0, "DORA_STRESS_TICK_MS must be at least 1");

    let tmp = tempfile::tempdir().expect("create tempdir");
    std::fs::write(
        tmp.path().join("dataflow.yml"),
        dataflow_yaml(tmp.path(), daemons, payload_bytes, tick_ms),
    )
    .expect("write dataflow yml");
    let deployment = deploy(tmp.path(), daemons);

    let mut idle = run_phase(&deployment, tmp.path(), "idle", 0, phase);
    let mut loaded = run_phase(&deployment, tmp.path(), "loaded", subscribers, phase);
    (idle.heartbeat_delay, loaded.heartbeat_delay) =
        heartbeat_delays(&idle.samples, &loaded.samples);

    // Without frames reaching every subscriber, the loaded phase measured
    // nothing the idle one didn't.
    if loaded.received.contains(&0) {
        deployment.fail(format!(
            "a subscriber received no frames through the relay: {:?}",
            loaded.received
        ));
    }

    let config = format!(
        "{} build, {daemons} daemons, {subscribers} subscribers, \
         {payload_bytes} B every {tick_ms} ms per daemon, {}s a phase",
        profile(),
        phase.as_secs()
    );
    // What the sources sent against where it went: what was dropped sets how
    // much load the relay actually carried.
    let drops = deployment.drops();
    let offered = offered_frames(daemons, loaded.before_stop, tick_ms);
    let frames = frame_counts(&drops, &loaded, offered);
    let report = report(&config, &[&idle, &loaded], &frames);
    println!("{report}");
    if fell_short(loaded.sent_before_stop, offered) {
        println!(
            "note: the sources sent {} of the {offered} frames they should have before the \
             stop, so the relay was offered less load than configured",
            loaded.sent_before_stop
        );
    }
    if drops.daemon + drops.coordinator_queue + drops.coordinator_fanout > 0
        || loaded.client_dropped.iter().any(|&n| n > 0)
    {
        println!(
            "note: the relay dropped frames, so it carried less than the sources sent; \
             a change that drops fewer also loads the coordinator more"
        );
    }
    if let Ok(path) = std::env::var("DORA_STRESS_REPORT") {
        std::fs::write(&path, &report).expect("write DORA_STRESS_REPORT");
    }
}

/// A failing test must end even if the coordinator is what is stuck.
#[test]
#[ignore = "needs a dora build, run explicitly with --ignored"]
fn teardown_ends_although_the_coordinator_is_stuck() {
    ensure_built();
    // The OS accepts connections to a listener, and nothing ever answers them.
    let stuck = std::net::TcpListener::bind("127.0.0.1:0").expect("bind a port");
    let deployment = Deployment {
        dora: bin("dora"),
        coordinator_port: stuck.local_addr().expect("read the port").port(),
        daemons: 0,
        children: Vec::new(),
        logs: Vec::new(),
    };
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        drop(deployment);
        let _ = tx.send(());
    });
    rx.recv_timeout(Duration::from_secs(30))
        .expect("the teardown hung on a stuck coordinator");
}

#[test]
fn hz_frames_reads_the_all_row() {
    let stdout = "noise\n\
                  topic\tavg_ms\tavg_hz\tmin_ms\tmax_ms\tstd_ms\tsamples\n\
                  ALL\t6.7\t150.0\t0.1\t21.0\t5.0\t2214\n\
                  source-0/payload\t20.0\t50.0\t19.0\t21.0\t0.5\t740\n\
                  source-1/payload\t-\t-\t-\t-\t-\t0\n";
    assert_eq!(hz_frames(stdout), 2214);
    assert_eq!(hz_frames("dora topic hz failed\n"), 0);
}

#[test]
fn drops_are_read_from_the_logs() {
    let daemon = "2026-12-19T10:00:00Z WARN dora_daemon: dropping topic debug frame because \
                  the topic debug queue is full dataflow_id=x output=source-0/payload\n\
                  INFO dora_daemon: something else\n\
                  WARN dora_daemon: dropping topic debug frame: too large\n";
    assert_eq!(daemon_drops(daemon), 2);

    let coordinator = "WARN dora_coordinator: dropped 12 topic debug frame(s): the \
                       coordinator's topic debug queue is full\n\
                       WARN dora_coordinator: dropped 3 topic debug frame(s): the CLI \
                       subscriber is not keeping up subscription_id=1\n\
                       WARN dora_coordinator: dropped 5 topic debug frame(s): the \
                       coordinator's topic debug queue is full\n";
    assert_eq!(coordinator_drops(coordinator, COORDINATOR_QUEUE_DROP), 17);
    assert_eq!(coordinator_drops(coordinator, COORDINATOR_FANOUT_DROP), 3);

    let hz = "note: 41 messages were dropped because they arrived faster than they \
              could be processed, and are not included above.\n";
    assert_eq!(client_drops(hz), 41);
    assert_eq!(client_drops(""), 0);
}

#[test]
fn heartbeat_arrivals_come_from_the_fastest_sample() {
    let base = Instant::now();
    let at = |ms: u64| base + Duration::from_millis(ms);
    let sample = |taken_at_ms: u64, rtt: f64, age: u64| Sample {
        taken_at: at(taken_at_ms),
        machines_rtt: rtt,
        list_rtt: 1.0,
        heartbeat_ages: vec![("M0".to_owned(), age)],
    };
    let mut samples = Samples::new(base);
    // Two samples of the heartbeat that arrived at 1000 ms, the second one
    // faster and a millisecond more exact.
    samples.push(sample(1500, 4.0, 499));
    samples.push(sample(1600, 1.0, 600));
    // The age falls: a new heartbeat, at 6010 ms.
    samples.push(sample(6050, 2.0, 40));
    let arrivals: Vec<_> = samples.heartbeats["M0"]
        .iter()
        .map(|arrival| signed_millis(arrival.at, base))
        .collect();
    assert_eq!(arrivals, [1000.0, 6010.0]);
}

/// Samples from `base` on in which `M0`'s heartbeats arrived at these times
/// after it.
fn heartbeats_at(base: Instant, arrivals_ms: &[u64]) -> Samples {
    Samples {
        heartbeats: BTreeMap::from([(
            "M0".to_owned(),
            arrivals_ms
                .iter()
                .map(|&ms| HeartbeatArrival {
                    at: base + Duration::from_millis(ms),
                    rtt: 1.0,
                })
                .collect(),
        )]),
        ..Samples::new(base)
    }
}

#[test]
fn heartbeat_delay_is_the_offset_from_the_schedule() {
    let base = Instant::now();
    // Idle: on a schedule of 1000 ms + k * 5 s, with a little jitter.
    let idle = heartbeats_at(base, &[1002, 6000, 11001]);
    // Loaded: every heartbeat 300 ms late reads as 300 ms each time, not just
    // the first.
    let loaded = heartbeats_at(base, &[16300, 21300, 26300]);
    assert_eq!(
        heartbeat_delays(&idle, &loaded),
        (vec![2.0, 0.0, 1.0], vec![300.0, 300.0, 300.0])
    );
}

#[test]
fn heartbeat_schedule_is_anchored_on_the_earliest_arrival_of_both_phases() {
    let base = Instant::now();
    // Every idle heartbeat was at least 10 ms late, which only the loaded
    // phase shows: its second one is the earliest in the schedule.
    let idle = heartbeats_at(base, &[1012, 6010, 11011]);
    let loaded = heartbeats_at(base, &[16030, 21000]);
    assert_eq!(
        heartbeat_delays(&idle, &loaded),
        (vec![12.0, 10.0, 11.0], vec![30.0, 0.0])
    );
}

#[test]
fn heartbeats_from_before_the_sampling_only_help_find_the_schedule() {
    let base = Instant::now();
    let at = |ms: u64| base + Duration::from_millis(ms);
    // Samples from `started_ms` on, each taken at a time with a heartbeat age.
    let samples = |started_ms: u64, ages: &[(u64, u64)]| {
        let mut samples = Samples::new(at(started_ms));
        for &(taken_at_ms, age) in ages {
            samples.push(Sample {
                taken_at: at(taken_at_ms),
                machines_rtt: 1.0,
                list_rtt: 1.0,
                heartbeat_ages: vec![("M0".to_owned(), age)],
            });
        }
        samples
    };
    // On a schedule of k * 5 s. The first idle sample sees a heartbeat that
    // `dora start` held up by 110 ms, the next one a heartbeat 2 ms late.
    let idle = samples(3000, &[(3100, 2990), (5102, 100)]);
    // The first loaded sample sees one from before the load, right on time,
    // the next one a heartbeat 30 ms late.
    let loaded = samples(14000, &[(14100, 4100), (15130, 100)]);
    // Neither early one is reported, but the delays are measured from the one
    // that was on time.
    assert_eq!(heartbeat_delays(&idle, &loaded), (vec![2.0], vec![30.0]));
}

#[test]
fn a_source_shortfall_is_told_from_the_window_ends() {
    let offered = offered_frames(3, Duration::from_secs(18), 20);
    assert_eq!(offered, 2700);
    assert!(!fell_short(2700, offered));
    assert!(!fell_short(2690, offered));
    // The 15 to 35 frames/s of 50 seen when ticks came from a busy daemon.
    assert!(fell_short(1900, offered));
}

#[test]
fn unaccounted_frames_are_what_no_count_explains() {
    let loaded = Phase {
        name: "loaded",
        samples: Samples::new(Instant::now()),
        stop: Duration::ZERO,
        received: vec![60, 55],
        client_dropped: vec![0, 5],
        sent: 100,
        before_stop: Duration::from_secs(1),
        sent_before_stop: 90,
        heartbeat_delay: Vec::new(),
    };
    let drops = Drops {
        daemon: 30,
        coordinator_queue: 2,
        coordinator_fanout: 1,
    };
    let frames: BTreeMap<_, _> = frame_counts(&drops, &loaded, 95).into_iter().collect();
    assert_eq!(frames["offered_before_stop"], 95);
    assert_eq!(frames["sent_before_stop"], 90);
    assert_eq!(frames["unaccounted_subscriber_0"], 8);
    assert_eq!(frames["unaccounted_subscriber_1"], 8);
}

#[test]
fn percentile_picks_the_nearest_rank() {
    let values = [5.0, 1.0, 4.0, 2.0, 3.0];
    assert_eq!(percentile(&values, 0.0), 1.0);
    assert_eq!(percentile(&values, 50.0), 3.0);
    assert_eq!(percentile(&values, 100.0), 5.0);
    assert!(percentile(&[], 50.0).is_nan());
}
