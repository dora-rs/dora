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
//! In each phase it times `ConnectedMachines` and `List` round trips, the
//! oldest heartbeat the coordinator reports for any daemon, and the `dora
//! stop` that ends the phase, and prints both phases side by side. It
//! asserts only that the load happened (every subscriber received frames)
//! and that the control plane answered, not a latency bound: the numbers are
//! for comparing a change against `main` on the same machine, and a fixed
//! bound would be flaky on shared runners.
//!
//! Heavyweight (about 1.5 minutes), so `#[ignore]`d and not run by CI. Run it
//! explicitly, with `--nocapture` to see the report:
//!
//! ```text
//! cargo test -p dora-examples --test topic-relay-stress-e2e -- --ignored --nocapture
//! ```
//!
//! The load can be tuned through environment variables (defaults in
//! brackets): `DORA_STRESS_DAEMONS` [3], `DORA_STRESS_SUBSCRIBERS` [3],
//! `DORA_STRESS_PAYLOAD_BYTES` [204800], `DORA_STRESS_TICK_MS` [20] and
//! `DORA_STRESS_PHASE_SECS` [15]. With `DORA_STRESS_REPORT=<path>` the report
//! is also written there as tab-separated values.
//!
//! The default payload stays under what the relay forwards today. A daemon
//! drops a debug frame whose JSON encoding exceeds the 1 MiB control message
//! limit (dora-rs/dora#3535), and these payloads take about 3.6 characters a
//! byte in it.

use std::fmt::Write as _;
use std::net::{SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Once;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};

use dora_cli::WsSession;
use dora_message::{cli_to_coordinator::ControlRequest, coordinator_to_cli::ControlRequestReply};

static BUILD: Once = Once::new();

/// A control request left unanswered this long fails the test: the control
/// plane is not slow but stuck.
const MAX_CONTROL_REPLY: Duration = Duration::from_secs(30);
/// Pause between two samples of the control plane.
const SAMPLE_INTERVAL: Duration = Duration::from_millis(100);
/// Time for the dataflow, or the subscribers, to settle before sampling.
const WARMUP: Duration = Duration::from_secs(3);
/// How long the subscribers keep reading after the sampling, so the loaded
/// phase's `dora stop` is timed under load. A slower stop is reported.
const STOP_MARGIN: Duration = Duration::from_secs(10);

fn ensure_built() {
    BUILD.call_once(|| {
        let status = Command::new("cargo")
            .args(["build", "-p", "dora-cli", "-p", "payload-source-node"])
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

    fn coordinator_port(&self) -> String {
        self.coordinator_port.to_string()
    }

    fn coordinator_addr(&self) -> SocketAddr {
        SocketAddr::from(([127, 0, 0, 1], self.coordinator_port))
    }
}

/// `destroy` first, so the daemons stop their own nodes; killing the daemons
/// outright would leave those behind.
impl Drop for Deployment {
    fn drop(&mut self) {
        let _ = Command::new(&self.dora)
            .arg("destroy")
            .arg("--coordinator-port")
            .arg(self.coordinator_port.to_string())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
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
                .stdout(Stdio::from(out))
                .stderr(Stdio::from(err))
                .spawn()
                .expect("failed to spawn daemon"),
        );
        deployment.logs.push(log);
    }

    let addr = deployment.coordinator_addr();
    let registered = || -> eyre::Result<usize> {
        let session = WsSession::connect(addr)?;
        match request(&session, &ControlRequest::ConnectedMachines)? {
            ControlRequestReply::ConnectedDaemons(daemons) => Ok(daemons.len()),
            other => eyre::bail!("unexpected reply to ConnectedMachines: {other:?}"),
        }
    };
    if !wait_until(
        || registered().is_ok_and(|n| n >= daemons),
        Duration::from_secs(30),
    ) {
        deployment.fail(format!("{daemons} daemons did not register within 30s"));
    }
    deployment
}

/// One payload source per daemon, all ticking at `tick_ms`.
fn dataflow_yaml(daemons: usize, payload_bytes: usize, tick_ms: u64) -> String {
    let source = bin("payload-source-node");
    let mut yaml = String::from("debug:\n  enable_debug_inspection: true\nnodes:\n");
    for i in 0..daemons {
        write!(
            yaml,
            "  - id: source-{i}\n    \
             deploy:\n      machine: M{i}\n    \
             path: {path}\n    \
             inputs:\n      tick: dora/timer/millis/{tick_ms}\n    \
             outputs:\n      - payload\n    \
             env:\n      DORA_TEST_PAYLOAD_BYTES: \"{payload_bytes}\"\n",
            path = source.display(),
        )
        .unwrap();
    }
    yaml
}

/// The samples of one phase, in milliseconds.
#[derive(Default)]
struct Samples {
    machines_rtt: Vec<f64>,
    list_rtt: Vec<f64>,
    heartbeat_age: Vec<f64>,
}

/// One sample of the control plane, in milliseconds.
struct Sample {
    machines_rtt: f64,
    list_rtt: f64,
    heartbeat_age: f64,
}

fn millis(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

/// Time one `ConnectedMachines` and one `List` round trip, and read the oldest
/// heartbeat the coordinator reports.
fn take_sample(session: &WsSession, daemons: usize) -> eyre::Result<Sample> {
    let started = Instant::now();
    let heartbeat_age = match request(session, &ControlRequest::ConnectedMachines)? {
        // A daemon dropped for missed heartbeats would otherwise make the
        // heartbeat numbers look better, not worse.
        ControlRequestReply::ConnectedDaemons(connected) if connected.len() != daemons => {
            eyre::bail!("{} of {daemons} daemons still connected", connected.len())
        }
        ControlRequestReply::ConnectedDaemons(connected) => connected
            .iter()
            .map(|d| d.last_heartbeat_ago_ms)
            .max()
            .unwrap_or(0) as f64,
        other => eyre::bail!("unexpected reply to ConnectedMachines: {other:?}"),
    };
    let machines_rtt = millis(started.elapsed());
    let started = Instant::now();
    match request(session, &ControlRequest::List)? {
        ControlRequestReply::DataflowList(_) => {}
        other => eyre::bail!("unexpected reply to List: {other:?}"),
    }
    Ok(Sample {
        machines_rtt,
        list_rtt: millis(started.elapsed()),
        heartbeat_age,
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
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel();
    let sampler = std::thread::spawn({
        let stop = stop.clone();
        move || sample_control_plane(addr, daemons, stop, tx)
    });

    let mut samples = Samples::default();
    let deadline = Instant::now() + duration;
    loop {
        if Instant::now() >= deadline {
            stop.store(true, Ordering::Release);
        }
        // Read until the sampler exits, rather than joining it: it may be
        // inside a request that never returns, and that must fail the test.
        match rx.recv_timeout(MAX_CONTROL_REPLY) {
            Ok(Ok(sample)) => {
                samples.machines_rtt.push(sample.machines_rtt);
                samples.list_rtt.push(sample.list_rtt);
                samples.heartbeat_age.push(sample.heartbeat_age);
            }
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
    let start = deployment
        .dora()
        .arg("start")
        .arg(&dataflow)
        .arg("--name")
        .arg(&dataflow_name)
        .arg("--detach")
        .arg("--coordinator-port")
        .arg(deployment.coordinator_port())
        .output()
        .expect("failed to run dora start");
    if !start.status.success() {
        deployment.fail(format!(
            "dora start failed: {}",
            String::from_utf8_lossy(&start.stderr)
        ));
    }
    std::thread::sleep(WARMUP);

    // Long enough to cover its own warm-up, the sampling, and the stop.
    let hz_secs = (WARMUP + phase + STOP_MARGIN).as_secs();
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
    let started = Instant::now();
    let stop = deployment
        .dora()
        .arg("stop")
        .arg(&dataflow_name)
        .arg("--coordinator-port")
        .arg(deployment.coordinator_port())
        .output()
        .expect("failed to run dora stop");
    let stop_time = started.elapsed();
    if !stop.status.success() {
        deployment.fail(format!(
            "dora stop failed: {}",
            String::from_utf8_lossy(&stop.stderr)
        ));
    }

    if subscribers > 0 && stop_time > STOP_MARGIN {
        println!(
            "note: the {name} stop took longer than the subscribers' {}s margin, \
             so its end was not under load",
            STOP_MARGIN.as_secs()
        );
    }

    let mut received = Vec::with_capacity(subscribers);
    while !hz.0.is_empty() {
        // Out of the guard one at a time, so a failure still reaps the rest.
        let (child, log) = hz.0.remove(0);
        let output = child
            .wait_with_output()
            .expect("failed to wait for dora topic hz");
        if !output.status.success() {
            deployment.fail(format!(
                "dora topic hz failed: {}",
                std::fs::read_to_string(log).unwrap_or_default()
            ));
        }
        received.push(hz_frames(&String::from_utf8_lossy(&output.stdout)));
    }

    Phase {
        name,
        samples,
        stop: stop_time,
        received,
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

fn report(phases: &[&Phase]) -> String {
    let mut out = String::from("phase\tmetric\tn\tp50_ms\tp95_ms\tmax_ms\n");
    for phase in phases {
        for (metric, values) in [
            ("connected_machines_rtt", &phase.samples.machines_rtt),
            ("list_rtt", &phase.samples.list_rtt),
            ("heartbeat_age", &phase.samples.heartbeat_age),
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
    out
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
        dataflow_yaml(daemons, payload_bytes, tick_ms),
    )
    .expect("write dataflow yml");
    let deployment = deploy(tmp.path(), daemons);

    let idle = run_phase(&deployment, tmp.path(), "idle", 0, phase);
    let loaded = run_phase(&deployment, tmp.path(), "loaded", subscribers, phase);

    // Without frames reaching every subscriber, the loaded phase measured
    // nothing the idle one didn't.
    if loaded.received.contains(&0) {
        deployment.fail(format!(
            "a subscriber received no frames through the relay: {:?}",
            loaded.received
        ));
    }

    let received = &loaded.received;
    let report = report(&[&idle, &loaded]);
    println!(
        "topic relay stress: {daemons} daemons, {subscribers} subscribers, \
         {payload_bytes} B every {tick_ms} ms per daemon, {}s a phase",
        phase.as_secs()
    );
    // What each subscriber got against roughly what the sources sent between
    // its subscribe and the stop, which shows how much the relay carried.
    println!(
        "frames received per subscriber: {received:?}, of about {} sent",
        daemons as u64 * (WARMUP + phase).as_millis() as u64 / tick_ms
    );
    println!("{report}");
    if let Ok(path) = std::env::var("DORA_STRESS_REPORT") {
        std::fs::write(&path, &report).expect("write DORA_STRESS_REPORT");
    }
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
fn percentile_picks_the_nearest_rank() {
    let values = [5.0, 1.0, 4.0, 2.0, 3.0];
    assert_eq!(percentile(&values, 0.0), 1.0);
    assert_eq!(percentile(&values, 50.0), 3.0);
    assert_eq!(percentile(&values, 100.0), 5.0);
    assert!(percentile(&[], 50.0).is_nan());
}
