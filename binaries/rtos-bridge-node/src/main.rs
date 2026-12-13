//! Dora RTOS bridge node binary (`dora-rtos-bridge-node`).
//!
//! Spawns as a standard `dora` node and bridges Dora Apache Arrow inputs/outputs
//! to an RTOS core over `dora-rtos-bridge` (`loopback`, `shm_ring`, or `rpmsg`).
//!
//! Configuration YAML is loaded from `DORA_RTOS_CONFIG` (inline YAML) or, when
//! unset/empty, from the file path in `DORA_RTOS_CONFIG_PATH`.

use dora_node_api::arrow_v59::array::{Array, ArrayRef};
use dora_node_api::dora_core::config::DataId;
use dora_node_api::{DoraNode, Event, MetadataParameters};
use dora_rtos_bridge::config::{BridgeConfig, TransportConfig, parse_config_yaml};
use dora_rtos_bridge::transport::{RecvError, RtosTransport, open_transport};
use dora_rtos_bridge::{BridgeError, BridgeEvent, RtosBridge};
use eyre::{Context, Result, bail, eyre};
use std::env::VarError;
use std::future::Future;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

const ENV_CONFIG: &str = "DORA_RTOS_CONFIG";
const ENV_CONFIG_PATH: &str = "DORA_RTOS_CONFIG_PATH";

const MAIN_POLL_INTERVAL: Duration = Duration::from_millis(100);
const READER_SHUTDOWN_GRACE: Duration = Duration::from_millis(500);
const READER_SHUTDOWN_POLL: Duration = Duration::from_millis(10);
const TRANSIENT_WARN_INTERVAL: Duration = Duration::from_secs(5);
const READER_CHANNEL_CAPACITY: usize = 64;
const CHANNEL_SEND_RETRY_SLICE: Duration = Duration::from_millis(10);

enum Wake<T> {
    Event(Option<Event>),
    Frame(T),
    ReaderGone,
}

/// Returns the frames to forward in one main-loop pass: the frame that woke
/// `wait_for_event_or_frame` (if any), followed by a bounded snapshot of `rx`.
///
/// Using `rx.drain()` instead of `rx.try_iter()` ensures a high-rate RTOS
/// stream cannot starve `Event::Stop` or incoming `Event::Input` commands.
fn frames_for_pass<T>(woken: Option<T>, rx: &flume::Receiver<T>) -> impl Iterator<Item = T> + '_ {
    woken.into_iter().chain(rx.drain())
}

fn wait_for_event_or_frame<T>(
    event: impl Future<Output = Option<Event>>,
    rx: &flume::Receiver<T>,
) -> Wake<T> {
    use dora_node_api::futures::{
        executor::block_on,
        future::{Either, select},
    };
    match block_on(select(pin!(event), rx.recv_async())) {
        Either::Left((event, _)) => Wake::Event(event),
        Either::Right((Ok(frame), _)) => Wake::Frame(frame),
        Either::Right((Err(flume::RecvError::Disconnected), _)) => Wake::ReaderGone,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ErrorDisposition {
    Silent,
    PeerOffline,
    Transient,
    Fatal,
}

fn classify_bridge_error(err: &BridgeError) -> ErrorDisposition {
    match err {
        BridgeError::Transport(recv_err) => match recv_err {
            RecvError::Empty => ErrorDisposition::Silent,
            RecvError::PeerOffline => ErrorDisposition::PeerOffline,
            RecvError::Transient(_) => ErrorDisposition::Transient,
            RecvError::Fatal(_) => ErrorDisposition::Fatal,
        },
        BridgeError::Codec(_) | BridgeError::Wire(_) => ErrorDisposition::Transient,
        BridgeError::Config(_) | BridgeError::Io(_) => ErrorDisposition::Fatal,
    }
}

struct RateLimitedWarn {
    last_warn: Option<Instant>,
    interval: Duration,
}

impl RateLimitedWarn {
    fn new(interval: Duration) -> Self {
        Self {
            last_warn: None,
            interval,
        }
    }

    fn should_warn_at(&mut self, now: Instant) -> bool {
        let should = self
            .last_warn
            .is_none_or(|prev| now.duration_since(prev) >= self.interval);
        if should {
            self.last_warn = Some(now);
        }
        should
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SendOutcome {
    Sent,
    Halted,
    IgnoredUnknownPort,
}

struct LockedBridge<T: RtosTransport> {
    bridge: RtosBridge<T>,
    tx_paused: bool,
    hb_stopped: bool,
}

struct SharedBridge<T: RtosTransport> {
    inner: Mutex<LockedBridge<T>>,
    tx_paused: AtomicBool,
    hb_stopped: AtomicBool,
    shutdown: AtomicBool,
}

impl<T: RtosTransport> SharedBridge<T> {
    fn new(bridge: RtosBridge<T>) -> Self {
        Self {
            inner: Mutex::new(LockedBridge {
                bridge,
                tx_paused: false,
                hb_stopped: false,
            }),
            tx_paused: AtomicBool::new(false),
            hb_stopped: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
        }
    }

    fn try_send_user_arrow(&self, dora_id: &str, arr: &dyn Array) -> Result<SendOutcome> {
        if self.tx_paused.load(Ordering::Acquire) || self.shutdown.load(Ordering::Acquire) {
            return Ok(SendOutcome::Halted);
        }
        let mut guard = self
            .inner
            .lock()
            .map_err(|_| eyre!("bridge mutex poisoned"))?;
        if guard.tx_paused || self.shutdown.load(Ordering::Acquire) {
            return Ok(SendOutcome::Halted);
        }
        if guard.bridge.config().clear_latch_input.as_deref() == Some(dora_id) {
            guard.bridge.send_watchdog_cfg(true, false)?;
            tracing::info!("sent PORT_WATCHDOG_CFG(clear_latch=true) via input '{dora_id}'");
            return Ok(SendOutcome::Sent);
        }
        if !guard
            .bridge
            .config()
            .inputs
            .iter()
            .any(|p| p.dora_id == dora_id)
        {
            return Ok(SendOutcome::IgnoredUnknownPort);
        }
        guard.bridge.send_user_arrow(dora_id, arr)?;
        Ok(SendOutcome::Sent)
    }

    #[cfg(test)]
    fn try_send_heartbeat(&self) -> Result<SendOutcome> {
        if self.hb_stopped.load(Ordering::Acquire) || self.shutdown.load(Ordering::Acquire) {
            return Ok(SendOutcome::Halted);
        }
        let mut guard = self
            .inner
            .lock()
            .map_err(|_| eyre!("bridge mutex poisoned"))?;
        if guard.hb_stopped || self.shutdown.load(Ordering::Acquire) {
            return Ok(SendOutcome::Halted);
        }
        guard.bridge.send_heartbeat()?;
        Ok(SendOutcome::Sent)
    }
}

fn load_config_from_lookup<F>(mut get_var: F) -> Result<BridgeConfig>
where
    F: FnMut(&str) -> std::result::Result<String, VarError>,
{
    match get_var(ENV_CONFIG) {
        Ok(raw) if !raw.trim().is_empty() => {
            return parse_config_yaml(&raw)
                .with_context(|| format!("parsing {ENV_CONFIG} inline YAML"));
        }
        Ok(_) | Err(VarError::NotPresent) => {}
        Err(VarError::NotUnicode(_)) => {
            bail!("{ENV_CONFIG} env var is not valid UTF-8");
        }
    }

    match get_var(ENV_CONFIG_PATH) {
        Ok(path) if !path.trim().is_empty() => {
            let yaml = std::fs::read_to_string(&path)
                .with_context(|| format!("reading {ENV_CONFIG_PATH} '{path}'"))?;
            parse_config_yaml(&yaml).with_context(|| format!("parsing {ENV_CONFIG_PATH} '{path}'"))
        }
        Ok(_) | Err(VarError::NotPresent) => {
            bail!("neither {ENV_CONFIG} nor {ENV_CONFIG_PATH} is set (or both are empty)");
        }
        Err(VarError::NotUnicode(_)) => {
            bail!("{ENV_CONFIG_PATH} env var is not valid UTF-8");
        }
    }
}

fn load_config_from_env() -> Result<BridgeConfig> {
    load_config_from_lookup(|key| std::env::var(key))
}

fn hz_to_period(hz: u32) -> Duration {
    Duration::from_nanos((1_000_000_000u64 / u64::from(hz.max(1))).max(1))
}

fn handle_housekeeping_error(
    context: &str,
    err: BridgeError,
    warn_limiter: &mut RateLimitedWarn,
    now: Instant,
) -> Result<()> {
    match classify_bridge_error(&err) {
        ErrorDisposition::Silent | ErrorDisposition::PeerOffline => Ok(()),
        ErrorDisposition::Transient => {
            if warn_limiter.should_warn_at(now) {
                tracing::warn!("{context} transient error: {err}");
            }
            Ok(())
        }
        ErrorDisposition::Fatal => Err(eyre!("{context} fatal error: {err:#}")),
    }
}

fn send_with_shutdown(
    tx: &flume::Sender<(DataId, ArrayRef)>,
    mut item: (DataId, ArrayRef),
    shutdown: &AtomicBool,
) -> bool {
    loop {
        if shutdown.load(Ordering::Acquire) {
            return false;
        }
        match tx.send_timeout(item, CHANNEL_SEND_RETRY_SLICE) {
            Ok(()) => return true,
            Err(flume::SendTimeoutError::Timeout(returned)) => {
                item = returned;
            }
            Err(flume::SendTimeoutError::Disconnected(_)) => return false,
        }
    }
}

fn run_reader<T: RtosTransport>(
    shared: Arc<SharedBridge<T>>,
    tx: flume::Sender<(DataId, ArrayRef)>,
) -> Result<()> {
    let (safety, status_output, connect_timeout_ms, initial_online) = {
        let guard = shared
            .inner
            .lock()
            .map_err(|_| eyre!("bridge mutex poisoned"))?;
        let cfg = guard.bridge.config();
        let connect_timeout_ms = match &cfg.transport {
            TransportConfig::ShmRing {
                connect_timeout_ms, ..
            } => *connect_timeout_ms,
            TransportConfig::Loopback { .. } | TransportConfig::Rpmsg { .. } => 0,
        };
        (
            cfg.safety.clone(),
            cfg.status_output.clone().map(DataId::from),
            connect_timeout_ms,
            guard.bridge.peer_meta().peer_online,
        )
    };

    let hb_period = (safety.heartbeat_hz > 0).then(|| hz_to_period(safety.heartbeat_hz));
    let status_period = (safety.status_hz > 0).then(|| hz_to_period(safety.status_hz));
    let poll_interval = Duration::from_micros(safety.poll_interval_us);

    let start = Instant::now();
    let mut connect_deadline = (!initial_online && connect_timeout_ms > 0)
        .then(|| start + Duration::from_millis(connect_timeout_ms));
    let mut next_hb_at = hb_period.map(|_| start);
    let mut next_status_req_at = status_period.map(|_| start);
    let mut last_status_emitted: Option<Instant> = None;
    let mut pending_state_req_since: Option<Instant> = None;
    let mut warn_limiter = RateLimitedWarn::new(TRANSIENT_WARN_INTERVAL);

    loop {
        if shared.shutdown.load(Ordering::Acquire) {
            return Ok(());
        }

        let now = Instant::now();
        let mut outgoing: Vec<(DataId, ArrayRef)> = Vec::new();
        let mut saw_rx_events = false;

        let (events, peer_online, next_log_poll_at, watchdog_status_opt) = {
            let mut guard = shared
                .inner
                .lock()
                .map_err(|_| eyre!("bridge mutex poisoned"))?;
            if shared.shutdown.load(Ordering::Acquire) {
                return Ok(());
            }

            let hb_active = !guard.hb_stopped && !shared.hb_stopped.load(Ordering::Acquire);

            if let (Some(period), Some(due)) = (hb_period, next_hb_at.as_mut())
                && now >= *due
            {
                if hb_active && let Err(err) = guard.bridge.send_heartbeat() {
                    handle_housekeeping_error("heartbeat", err, &mut warn_limiter, now)?;
                }
                *due = now + period;
            }

            let mut status_due_now = false;
            if let (Some(period), Some(due)) = (status_period, next_status_req_at.as_mut())
                && now >= *due
            {
                status_due_now = true;
                if hb_active && let Err(err) = guard.bridge.request_state() {
                    handle_housekeeping_error("state request", err, &mut warn_limiter, now)?;
                }
                *due = now + period;
            }

            let events = match guard.bridge.poll_once() {
                Ok(evs) => evs,
                Err(err) => {
                    handle_housekeeping_error("poll_once", err, &mut warn_limiter, now)?;
                    Vec::new()
                }
            };

            let peer_online = guard.bridge.peer_meta().peer_online;
            let next_log_poll_at = guard.bridge.next_log_poll_at();
            let status_arrow = status_due_now.then(|| guard.bridge.build_status_arrow());
            (events, peer_online, next_log_poll_at, status_arrow)
        };

        if peer_online {
            connect_deadline = None;
        } else if let Some(deadline) = connect_deadline
            && now >= deadline
        {
            bail!("timed out after {connect_timeout_ms} ms waiting for RTOS peer");
        }

        let mut saw_status_event = false;
        for ev in events {
            match ev {
                BridgeEvent::UserOutput { dora_id, array } => {
                    saw_rx_events = true;
                    outgoing.push((DataId::from(dora_id), array));
                }
                BridgeEvent::Status(array) => {
                    saw_rx_events = true;
                    saw_status_event = true;
                    if let Some(status_id) = &status_output {
                        outgoing.push((status_id.clone(), array));
                    }
                }
                BridgeEvent::RtosLog(_) => {
                    // Already logged via tracing::info!(target: "rtos_log", ...) inside RtosBridge.
                    saw_rx_events = true;
                }
                BridgeEvent::PeerEpochChanged(epoch) => {
                    saw_rx_events = true;
                    tracing::info!(epoch, "RTOS peer epoch changed");
                }
            }
        }

        if let (Some(status_id), Some(period)) = (&status_output, status_period) {
            if saw_status_event {
                pending_state_req_since = None;
                last_status_emitted = Some(now);
            } else if let Some(arr) = watchdog_status_opt {
                if peer_online {
                    if let Some(pending_since) = pending_state_req_since
                        && now.duration_since(pending_since) >= period
                    {
                        outgoing.push((status_id.clone(), arr));
                        last_status_emitted = Some(now);
                        pending_state_req_since = Some(now);
                    } else {
                        pending_state_req_since.get_or_insert(now);
                    }
                } else if last_status_emitted.is_none_or(|prev| now.duration_since(prev) >= period)
                {
                    outgoing.push((status_id.clone(), arr));
                    last_status_emitted = Some(now);
                    pending_state_req_since = None;
                }
            }
        }

        for item in outgoing {
            if !send_with_shutdown(&tx, item, &shared.shutdown) {
                return Ok(());
            }
        }

        if shared.shutdown.load(Ordering::Acquire) {
            return Ok(());
        }

        if !saw_rx_events {
            if poll_interval.is_zero() {
                std::thread::yield_now();
            } else {
                let mut wake_at = now + poll_interval;
                if let Some(due) = next_hb_at {
                    wake_at = wake_at.min(due);
                }
                if let Some(due) = next_status_req_at {
                    wake_at = wake_at.min(due);
                }
                if let Some(due) = next_log_poll_at {
                    wake_at = wake_at.min(due);
                }
                if let Some(sleep_dur) = wake_at.checked_duration_since(Instant::now())
                    && !sleep_dur.is_zero()
                {
                    std::thread::sleep(sleep_dur);
                }
            }
        }
    }
}

/// Halts user TX and heartbeat generation first, waits for any in-flight send
/// holding the shared mutex, sends `PORT_SAFE_STOP` if configured, signals
/// shutdown, and joins the reader thread within `READER_SHUTDOWN_GRACE` (500 ms).
fn execute_clean_shutdown<T: RtosTransport>(
    shared: &Arc<SharedBridge<T>>,
    reader_handle: Option<JoinHandle<Result<()>>>,
) -> Result<()> {
    // Flip atomic pause/stop flags before waiting on the mutex so no contender
    // initiates a fresh user frame or heartbeat while shutdown awaits the lock.
    shared.tx_paused.store(true, Ordering::SeqCst);
    shared.hb_stopped.store(true, Ordering::SeqCst);

    let safe_stop_err = {
        let mut guard = shared
            .inner
            .lock()
            .map_err(|_| eyre!("bridge mutex poisoned during shutdown"))?;
        guard.tx_paused = true;
        guard.hb_stopped = true;
        shared.shutdown.store(true, Ordering::SeqCst);

        let mut err_out = None;
        if guard.bridge.config().safety.safe_stop_on_exit {
            match guard.bridge.send_safe_stop() {
                Ok(()) => {
                    tracing::info!("sent PORT_SAFE_STOP on shutdown");
                }
                Err(err) => match classify_bridge_error(&err) {
                    ErrorDisposition::PeerOffline | ErrorDisposition::Silent => {
                        tracing::debug!("skipping PORT_SAFE_STOP on shutdown: {err}");
                    }
                    ErrorDisposition::Transient | ErrorDisposition::Fatal => {
                        err_out = Some(eyre!("send PORT_SAFE_STOP on shutdown: {err:#}"));
                    }
                },
            }
        }
        err_out
    };

    let reader_res = if let Some(handle) = reader_handle {
        let deadline = Instant::now() + READER_SHUTDOWN_GRACE;
        while !handle.is_finished() && Instant::now() < deadline {
            std::thread::sleep(READER_SHUTDOWN_POLL);
        }
        if handle.is_finished() {
            match handle.join() {
                Ok(res) => res,
                Err(panic) => Err(eyre!("reader thread panicked: {panic:?}")),
            }
        } else {
            tracing::debug!(
                "rtos reader still active after {READER_SHUTDOWN_GRACE:?} grace; detaching"
            );
            drop(handle);
            Ok(())
        }
    } else {
        Ok(())
    };

    if let Some(err) = safe_stop_err {
        if let Err(ref r_err) = reader_res {
            tracing::error!("rtos reader also failed during shutdown: {r_err:#}");
        }
        return Err(err);
    }
    reader_res
}

fn main() -> Result<()> {
    tracing_subscriber::fmt::try_init().ok();

    let cfg = load_config_from_env()?;
    let transport = open_transport(&cfg).context("opening RTOS transport")?;
    let bridge = RtosBridge::new(cfg, transport).context("initializing RtosBridge")?;
    let shared = Arc::new(SharedBridge::new(bridge));

    let (mut node, mut events) =
        DoraNode::init_from_env().map_err(|e| eyre!("DoraNode init: {e}"))?;

    let (tx, rx) = flume::bounded::<(DataId, ArrayRef)>(READER_CHANNEL_CAPACITY);
    let reader_handle = std::thread::Builder::new()
        .name("rtos-bridge-reader".into())
        .spawn({
            let shared = Arc::clone(&shared);
            move || run_reader(shared, tx)
        })
        .context("spawning rtos bridge reader thread")?;

    let mut send_failure: Option<eyre::Error> = None;
    let mut woken_frame = None;
    let mut tx_warn_limiter = RateLimitedWarn::new(TRANSIENT_WARN_INTERVAL);

    'run: loop {
        for (id, arr) in frames_for_pass(woken_frame.take(), &rx) {
            if let Err(e) = node.send_output(id, MetadataParameters::default(), arr) {
                tracing::error!("send_output failed, shutting down: {e}");
                send_failure = Some(eyre!("send_output: {e}"));
                break 'run;
            }
        }

        if reader_handle.is_finished() {
            break;
        }

        let event =
            match wait_for_event_or_frame(events.recv_async_timeout(MAIN_POLL_INTERVAL), &rx) {
                Wake::Frame(frame) => {
                    woken_frame = Some(frame);
                    continue;
                }
                Wake::ReaderGone => break,
                Wake::Event(None) => break,
                Wake::Event(Some(event)) => event,
            };

        match event {
            Event::Input { id, data, .. } => {
                let array_ref: ArrayRef = data.into();
                match shared.try_send_user_arrow(id.as_str(), array_ref.as_ref()) {
                    Ok(SendOutcome::Sent | SendOutcome::Halted) => {}
                    Ok(SendOutcome::IgnoredUnknownPort) => {
                        tracing::debug!("ignoring unconfigured input '{id}'");
                    }
                    Err(e) => {
                        if let Some(bridge_err) = e.downcast_ref::<BridgeError>() {
                            match classify_bridge_error(bridge_err) {
                                ErrorDisposition::Silent | ErrorDisposition::PeerOffline => {}
                                ErrorDisposition::Transient => {
                                    if tx_warn_limiter.should_warn_at(Instant::now()) {
                                        tracing::warn!(
                                            "transient TX error on input '{id}': {bridge_err}"
                                        );
                                    }
                                }
                                ErrorDisposition::Fatal => {
                                    tracing::error!(
                                        "fatal TX error on input '{id}': {bridge_err:#}"
                                    );
                                    send_failure = Some(e);
                                    break 'run;
                                }
                            }
                        } else {
                            tracing::error!("writer error on input '{id}': {e:#}");
                        }
                    }
                }
            }
            Event::Stop(_) => break,
            _ => {}
        }
    }

    // Halt TX/HB, send PORT_SAFE_STOP, signal shutdown, and join reader first
    // so actuators safe-stop immediately on Event::Stop or input-stream close.
    let shutdown_result = execute_clean_shutdown(&shared, Some(reader_handle));

    if send_failure.is_none() {
        for (id, arr) in rx.drain() {
            let _ = node.send_output(id, MetadataParameters::default(), arr);
        }
    }
    drop(rx);
    drop(node);
    drop(events);

    if let Some(e) = send_failure {
        if let Err(shutdown_err) = &shutdown_result {
            tracing::error!("rtos bridge shutdown also failed: {shutdown_err:#}");
        }
        return Err(e).wrap_err("rtos bridge exiting after fatal output/transport error");
    }
    shutdown_result
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_node_api::arrow_v59::array::{Float32Array, StructArray};
    use dora_node_api::arrow_v59::datatypes::{DataType, Field, Fields};
    use dora_node_rtos::wire::{PORT_HEARTBEAT, PORT_SAFE_STOP, PORT_STATE_REQ, PORT_USER_BASE};
    use dora_rtos_bridge::config::{SafetyConfig, TransportConfig, parse_config_yaml};
    use dora_rtos_bridge::transport::{LoopbackTransport, PeerMeta, RecvError};
    use std::io::Write;
    use tempfile::NamedTempFile;

    fn sample_loopback_yaml(safe_stop_on_exit: bool) -> String {
        format!(
            r#"
transport:
  kind: loopback
  max_payload: 512
safety:
  crc: true
  heartbeat_hz: 100
  heartbeat_refreshes_watchdog: false
  watchdog_timeout_ms: 200
  recovery_frames: 1
  stale_cmd_ms: 0
  safe_stop_on_exit: {safe_stop_on_exit}
  poll_interval_us: 100
  status_hz: 50
  log_poll_ms: 50
status_output: rtos_status
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
outputs:
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
"#
        )
    }

    fn make_cmd_vel(vx: f32, wz: f32) -> ArrayRef {
        let fields = Fields::from(vec![
            Field::new("vx", DataType::Float32, false),
            Field::new("wz", DataType::Float32, false),
        ]);
        Arc::new(StructArray::new(
            fields,
            vec![
                Arc::new(Float32Array::from(vec![vx])),
                Arc::new(Float32Array::from(vec![wz])),
            ],
            None,
        ))
    }

    #[test]
    fn load_config_from_env_reads_inline_yaml() {
        let inline = sample_loopback_yaml(true);
        let cfg = load_config_from_lookup(|k| match k {
            "DORA_RTOS_CONFIG" => Ok(inline.clone()),
            _ => Err(VarError::NotPresent),
        })
        .expect("inline DORA_RTOS_CONFIG must parse");

        assert!(matches!(
            cfg.transport,
            TransportConfig::Loopback { max_payload: 512 }
        ));
        assert_eq!(cfg.inputs.len(), 1);
        assert_eq!(cfg.outputs.len(), 1);
    }

    #[test]
    fn load_config_from_env_falls_back_to_config_path() {
        let mut tmp = NamedTempFile::new().expect("temp file");
        tmp.write_all(sample_loopback_yaml(false).as_bytes())
            .expect("write yaml");
        let path = tmp.path().to_string_lossy().into_owned();

        let cfg = load_config_from_lookup(|k| match k {
            "DORA_RTOS_CONFIG" => Err(VarError::NotPresent),
            "DORA_RTOS_CONFIG_PATH" => Ok(path.clone()),
            _ => Err(VarError::NotPresent),
        })
        .expect("fallback DORA_RTOS_CONFIG_PATH must parse");

        assert!(!cfg.safety.safe_stop_on_exit);
        assert_eq!(cfg.status_output.as_deref(), Some("rtos_status"));
    }

    #[test]
    fn load_config_from_env_errors_clearly_when_neither_set() {
        let err = load_config_from_lookup(|_| Err(VarError::NotPresent))
            .expect_err("missing both env vars must error");
        let msg = format!("{err:#}");
        assert!(
            msg.contains("DORA_RTOS_CONFIG") && msg.contains("DORA_RTOS_CONFIG_PATH"),
            "error should mention both env vars, got: {msg}"
        );

        if std::env::var_os(ENV_CONFIG).is_none() && std::env::var_os(ENV_CONFIG_PATH).is_none() {
            let env_err = load_config_from_env().expect_err("unset process env must error");
            let env_msg = format!("{env_err:#}");
            assert!(env_msg.contains(ENV_CONFIG) && env_msg.contains(ENV_CONFIG_PATH));
        }
    }

    #[test]
    fn load_config_from_env_prefers_inline_and_rejects_bad_inline_without_fallback() {
        let mut tmp = NamedTempFile::new().expect("temp file");
        tmp.write_all(sample_loopback_yaml(true).as_bytes())
            .expect("write yaml");
        let path = tmp.path().to_string_lossy().into_owned();

        let err = load_config_from_lookup(|k| match k {
            "DORA_RTOS_CONFIG" => Ok("not: valid: [yaml".to_string()),
            "DORA_RTOS_CONFIG_PATH" => Ok(path.clone()),
            _ => Err(VarError::NotPresent),
        })
        .expect_err("malformed DORA_RTOS_CONFIG must fail rather than falling back");
        let msg = format!("{err:#}");
        assert!(
            msg.contains("DORA_RTOS_CONFIG"),
            "error should name DORA_RTOS_CONFIG, got: {msg}"
        );
    }

    #[test]
    fn execute_clean_shutdown_halts_hb_and_tx_before_safe_stop() {
        let cfg = parse_config_yaml(&sample_loopback_yaml(true)).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));
        let (tx, _rx) = flume::bounded::<(DataId, ArrayRef)>(64);

        let reader_handle = std::thread::spawn({
            let shared = Arc::clone(&shared);
            move || run_reader(shared, tx)
        });

        // Drive continuous user TX concurrently while heartbeats/state_reqs run in reader.
        let stop_tx_spam = Arc::new(AtomicBool::new(false));
        let tx_spammer = std::thread::spawn({
            let shared = Arc::clone(&shared);
            let stop_tx_spam = Arc::clone(&stop_tx_spam);
            move || {
                let cmd = make_cmd_vel(1.0, -0.5);
                while !stop_tx_spam.load(Ordering::Relaxed) {
                    let _ = shared.try_send_user_arrow("cmd_vel", cmd.as_ref());
                    std::thread::sleep(Duration::from_millis(2));
                }
            }
        });

        std::thread::sleep(Duration::from_millis(50));

        // Execute clean shutdown while TX spammer and reader are active.
        execute_clean_shutdown(&shared, Some(reader_handle)).expect("clean shutdown");

        // Any subsequent HB or user TX calls must be halted and transmit nothing.
        assert_eq!(
            shared.try_send_heartbeat().expect("post-stop hb"),
            SendOutcome::Halted
        );
        assert_eq!(
            shared
                .try_send_user_arrow("cmd_vel", make_cmd_vel(9.9, 9.9).as_ref())
                .expect("post-stop user tx"),
            SendOutcome::Halted
        );

        stop_tx_spam.store(true, Ordering::Relaxed);
        tx_spammer.join().expect("tx spammer join");

        let guard = shared.inner.lock().expect("lock bridge");
        let headers = guard.bridge.transport().recorded_host_headers();
        let safe_stop_indices: Vec<usize> = headers
            .iter()
            .enumerate()
            .filter_map(|(idx, h)| (h.port_id == PORT_SAFE_STOP).then_some(idx))
            .collect();
        assert_eq!(
            safe_stop_indices.len(),
            1,
            "expected exactly 1 PORT_SAFE_STOP frame, got headers: {headers:?}"
        );
        let safe_idx = safe_stop_indices[0];
        assert!(
            safe_idx > 0,
            "expected pre-shutdown frames before PORT_SAFE_STOP"
        );
        assert_eq!(
            safe_idx,
            headers.len() - 1,
            "PORT_SAFE_STOP must be the final frame with zero trailing HB/state_req/user frames; trailing headers: {:?}",
            &headers[safe_idx + 1..]
        );
        assert!(
            headers[..safe_idx]
                .iter()
                .any(|h| h.port_id == PORT_HEARTBEAT),
            "expected heartbeats before shutdown"
        );
        assert!(
            headers[..safe_idx]
                .iter()
                .any(|h| h.port_id >= PORT_USER_BASE),
            "expected user frames before shutdown"
        );
        assert!(
            headers[..safe_idx]
                .iter()
                .any(|h| h.port_id == PORT_STATE_REQ),
            "expected state reqs before shutdown"
        );
        assert_eq!(guard.bridge.transport().snapshot().link_state, 2);
    }

    #[test]
    fn execute_clean_shutdown_respects_safe_stop_on_exit_false() {
        let cfg = parse_config_yaml(&sample_loopback_yaml(false)).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));
        let (tx, _rx) = flume::bounded::<(DataId, ArrayRef)>(64);

        let reader_handle = std::thread::spawn({
            let shared = Arc::clone(&shared);
            move || run_reader(shared, tx)
        });
        std::thread::sleep(Duration::from_millis(30));

        execute_clean_shutdown(&shared, Some(reader_handle)).expect("clean shutdown");

        assert_eq!(
            shared.try_send_heartbeat().expect("post-stop hb"),
            SendOutcome::Halted
        );
        assert_eq!(
            shared
                .try_send_user_arrow("cmd_vel", make_cmd_vel(0.5, 0.5).as_ref())
                .expect("post-stop tx"),
            SendOutcome::Halted
        );

        let guard = shared.inner.lock().expect("lock bridge");
        let headers = guard.bridge.transport().recorded_host_headers();
        assert!(
            !headers.iter().any(|h| h.port_id == PORT_SAFE_STOP),
            "PORT_SAFE_STOP must not be sent when safe_stop_on_exit=false"
        );
    }

    #[test]
    fn reader_emits_echo_and_status_and_unblocks_when_channel_full() {
        let cfg = parse_config_yaml(&sample_loopback_yaml(true)).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));
        let (tx, rx) = flume::bounded::<(DataId, ArrayRef)>(1);

        let reader_handle = std::thread::spawn({
            let shared = Arc::clone(&shared);
            move || run_reader(shared, tx)
        });

        assert_eq!(
            shared
                .try_send_user_arrow("cmd_vel", make_cmd_vel(1.25, -0.75).as_ref())
                .expect("send cmd_vel"),
            SendOutcome::Sent
        );

        let mut saw_echo = false;
        let mut saw_status = false;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && !(saw_echo && saw_status) {
            if let Ok((id, arr)) = rx.recv_timeout(Duration::from_millis(20)) {
                if id.as_str() == "odom_echo" {
                    let st = arr.as_any().downcast_ref::<StructArray>().expect("struct");
                    let vx = st
                        .column_by_name("vx")
                        .unwrap()
                        .as_any()
                        .downcast_ref::<Float32Array>()
                        .unwrap()
                        .value(0);
                    assert_eq!(vx, 1.25);
                    saw_echo = true;
                } else if id.as_str() == "rtos_status" {
                    let st = arr.as_any().downcast_ref::<StructArray>().expect("struct");
                    assert_eq!(st.num_columns(), 21);
                    saw_status = true;
                }
            }
        }
        assert!(saw_echo, "expected odom_echo output from reader");
        assert!(saw_status, "expected rtos_status output from reader");

        // Leave rx alive and un-drained so channel fills; shutdown must still finish fast (<500ms).
        std::thread::sleep(Duration::from_millis(30));
        let stop_started = Instant::now();
        execute_clean_shutdown(&shared, Some(reader_handle)).expect("clean shutdown");
        assert!(
            stop_started.elapsed() < Duration::from_millis(450),
            "shutdown took too long with full channel: {:?}",
            stop_started.elapsed()
        );
    }

    struct FailingTransport {
        fail_with_fatal: bool,
    }

    impl RtosTransport for FailingTransport {
        fn send_raw(&mut self, _frame: &[u8]) -> std::result::Result<(), RecvError> {
            Ok(())
        }

        fn try_recv_raw(&mut self, _out: &mut [u8]) -> std::result::Result<usize, RecvError> {
            if self.fail_with_fatal {
                Err(RecvError::Fatal("simulated fatal I/O".to_string()))
            } else {
                Err(RecvError::PeerOffline)
            }
        }

        fn poll_peer_meta(&mut self) -> PeerMeta {
            PeerMeta {
                peer_online: false,
                ..Default::default()
            }
        }

        fn max_frame_bytes(&self) -> usize {
            512
        }
    }

    #[test]
    fn reader_exits_err_on_fatal_transport_and_emits_offline_status_quietly() {
        // 1. Fatal error causes reader to return Err promptly.
        let cfg = BridgeConfig {
            transport: TransportConfig::Loopback { max_payload: 512 },
            safety: SafetyConfig {
                status_hz: 20,
                poll_interval_us: 500,
                ..Default::default()
            },
            status_output: Some("rtos_status".to_string()),
            clear_latch_input: None,
            inputs: vec![],
            outputs: vec![],
        };
        let bridge_fatal = RtosBridge::new(
            cfg.clone(),
            FailingTransport {
                fail_with_fatal: true,
            },
        )
        .unwrap();
        let shared_fatal = Arc::new(SharedBridge::new(bridge_fatal));
        let (tx, _rx) = flume::bounded(8);
        let res = run_reader(shared_fatal, tx);
        assert!(res.is_err(), "fatal recv error must fail run_reader");

        // 2. PeerOffline emits status with peer_online=false and shuts down cleanly.
        let bridge_offline = RtosBridge::new(
            cfg,
            FailingTransport {
                fail_with_fatal: false,
            },
        )
        .unwrap();
        let shared_offline = Arc::new(SharedBridge::new(bridge_offline));
        let (tx2, rx2) = flume::bounded(8);
        let handle = std::thread::spawn({
            let shared = Arc::clone(&shared_offline);
            move || run_reader(shared, tx2)
        });
        let (id, arr) = rx2
            .recv_timeout(Duration::from_secs(1))
            .expect("offline status emission");
        assert_eq!(id.as_str(), "rtos_status");
        let st = arr.as_any().downcast_ref::<StructArray>().unwrap();
        let online = st
            .column_by_name("peer_online")
            .unwrap()
            .as_any()
            .downcast_ref::<dora_node_api::arrow_v59::array::BooleanArray>()
            .unwrap()
            .value(0);
        assert!(!online);
        execute_clean_shutdown(&shared_offline, Some(handle)).expect("offline clean shutdown");
    }

    #[test]
    fn classify_bridge_error_and_rate_limiter_contract() {
        assert_eq!(
            classify_bridge_error(&BridgeError::Transport(RecvError::PeerOffline)),
            ErrorDisposition::PeerOffline
        );
        assert_eq!(
            classify_bridge_error(&BridgeError::Transport(RecvError::Empty)),
            ErrorDisposition::Silent
        );
        assert_eq!(
            classify_bridge_error(&BridgeError::Transport(RecvError::Transient(
                "full".to_string()
            ))),
            ErrorDisposition::Transient
        );
        assert_eq!(
            classify_bridge_error(&BridgeError::Transport(RecvError::Fatal("eof".to_string()))),
            ErrorDisposition::Fatal
        );
        assert_eq!(
            classify_bridge_error(&BridgeError::Config("bad pod".to_string())),
            ErrorDisposition::Fatal
        );

        let t0 = Instant::now();
        let mut limiter = RateLimitedWarn::new(TRANSIENT_WARN_INTERVAL);
        assert!(limiter.should_warn_at(t0));
        assert!(!limiter.should_warn_at(t0 + Duration::from_secs(1)));
        assert!(!limiter.should_warn_at(t0 + Duration::from_secs(4)));
        assert!(limiter.should_warn_at(t0 + Duration::from_secs(5)));
    }

    #[cfg(unix)]
    #[test]
    fn connect_timeout_ms_fires_when_shm_peer_stays_offline() {
        let map_size = 128 * 1024;
        let map_offset = 0x10000;
        let f = NamedTempFile::new().expect("tempfile");
        f.as_file()
            .set_len((map_offset + map_size) as u64)
            .expect("set_len");

        let cfg = BridgeConfig {
            transport: TransportConfig::ShmRing {
                device: f.path().to_string_lossy().into_owned(),
                map_size,
                map_offset,
                connect_timeout_ms: 40,
            },
            safety: SafetyConfig {
                poll_interval_us: 500,
                ..Default::default()
            },
            status_output: Some("rtos_status".to_string()),
            clear_latch_input: None,
            inputs: vec![],
            outputs: vec![],
        };
        let tp =
            dora_rtos_bridge::transport::ShmRingTransport::open(f.path(), map_size, map_offset)
                .expect("open zeroed shm");
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));
        let (tx, _rx) = flume::bounded(8);
        let started = Instant::now();
        let err = run_reader(shared, tx).expect_err("must time out waiting for DRSH magic");
        assert!(
            started.elapsed() < Duration::from_secs(2),
            "timeout took too long: {:?}",
            started.elapsed()
        );
        assert!(
            err.to_string().contains("timed out"),
            "unexpected timeout error: {err}"
        );
    }

    #[test]
    fn execute_clean_shutdown_waits_for_inflight_send_lock_before_safe_stop() {
        let cfg = parse_config_yaml(&sample_loopback_yaml(true)).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));

        // Simulate an in-flight sender currently holding the bridge mutex.
        let (locked_tx, locked_rx) = flume::bounded::<()>(1);
        let inflight = std::thread::spawn({
            let shared = Arc::clone(&shared);
            move || {
                let mut guard = shared.inner.lock().expect("acquire inflight lock");
                locked_tx.send(()).expect("signal locked");
                std::thread::sleep(Duration::from_millis(40));
                guard
                    .bridge
                    .send_user_arrow("cmd_vel", make_cmd_vel(3.0, 0.25).as_ref())
                    .expect("inflight send completes");
            }
        });
        locked_rx
            .recv_timeout(Duration::from_secs(1))
            .expect("inflight thread locked mutex");

        // Shutdown must wait for the in-flight send to release the lock, THEN send PORT_SAFE_STOP.
        execute_clean_shutdown(&shared, None).expect("clean shutdown");
        inflight.join().expect("inflight join");

        let guard = shared.inner.lock().expect("lock after shutdown");
        let headers = guard.bridge.transport().recorded_host_headers();
        let user_pos = headers
            .iter()
            .position(|h| h.port_id >= PORT_USER_BASE)
            .expect("in-flight user frame recorded");
        let stop_pos = headers
            .iter()
            .position(|h| h.port_id == PORT_SAFE_STOP)
            .expect("PORT_SAFE_STOP recorded");
        assert!(
            user_pos < stop_pos,
            "in-flight user frame ({user_pos}) must precede PORT_SAFE_STOP ({stop_pos})"
        );
        assert_eq!(stop_pos, headers.len() - 1);
    }

    #[test]
    fn frames_for_pass_and_wait_for_event_or_frame_behave_cleanly() {
        let (tx, rx) = flume::bounded::<u32>(4);
        tx.send(2).unwrap();
        tx.send(3).unwrap();
        let batch: Vec<_> = frames_for_pass(Some(1), &rx).collect();
        assert_eq!(batch, [1, 2, 3]);

        assert!(matches!(
            wait_for_event_or_frame(
                async { Some(Event::Stop(dora_node_api::StopCause::Manual)) },
                &rx
            ),
            Wake::Event(Some(Event::Stop(_)))
        ));
        assert!(matches!(
            wait_for_event_or_frame(async { None }, &rx),
            Wake::Event(None)
        ));

        drop(tx);
        assert!(matches!(
            wait_for_event_or_frame(std::future::pending(), &rx),
            Wake::ReaderGone
        ));
    }

    #[test]
    fn clear_latch_input_and_clear_latch_on_start_unlatch_safe_stop() {
        // 1. Runtime `clear_latch_input` unlatches a peer after explicit PORT_SAFE_STOP.
        let yaml = r#"
transport:
  kind: loopback
  max_payload: 512
safety:
  watchdog_timeout_ms: 500
  safe_stop_on_exit: true
status_output: rtos_status
clear_latch_input: clear_safe_stop
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
outputs:
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        let cfg = parse_config_yaml(yaml).expect("parse cfg");
        let tp = LoopbackTransport::new(512, &cfg.safety, [(16, 17)]);
        let bridge = RtosBridge::new(cfg, tp).expect("bridge new");
        let shared = Arc::new(SharedBridge::new(bridge));

        // Latch safe-stop on the RTOS peer.
        {
            let mut guard = shared.inner.lock().unwrap();
            guard.bridge.send_safe_stop().expect("send safe stop");
            let _ = guard.bridge.poll_once().expect("poll safe stop");
        }

        // User command is suppressed while latched.
        assert_eq!(
            shared
                .try_send_user_arrow("cmd_vel", make_cmd_vel(1.0, 0.0).as_ref())
                .expect("send while latched"),
            SendOutcome::Sent
        );
        {
            let mut guard = shared.inner.lock().unwrap();
            let evs = guard.bridge.poll_once().expect("poll latched");
            assert!(
                !evs.iter()
                    .any(|e| matches!(e, BridgeEvent::UserOutput { .. })),
                "user output must stay suppressed while safe-stop is latched"
            );
        }

        // Trigger `clear_latch_input` -> sends PORT_WATCHDOG_CFG(clear_latch=true).
        let trigger = Arc::new(dora_node_api::arrow_v59::array::UInt8Array::from(vec![1u8]));
        assert_eq!(
            shared
                .try_send_user_arrow("clear_safe_stop", trigger.as_ref())
                .expect("send clear_latch_input"),
            SendOutcome::Sent
        );

        // Next user command is delivered and echoed cleanly.
        assert_eq!(
            shared
                .try_send_user_arrow("cmd_vel", make_cmd_vel(2.0, -0.5).as_ref())
                .expect("send after clear_latch_input"),
            SendOutcome::Sent
        );
        {
            let mut guard = shared.inner.lock().unwrap();
            let evs = guard.bridge.poll_once().expect("poll after unlatch");
            assert!(
                evs.iter()
                    .any(|e| matches!(e, BridgeEvent::UserOutput { dora_id, .. } if dora_id == "odom_echo")),
                "expected odom_echo once clear_latch_input unlatched safe-stop"
            );
        }

        // 2. `safety.clear_latch_on_start: true` sends WDG_CFG_CLEAR_SAFE_STOP_LATCH on first attach.
        let yaml_start = r#"
transport:
  kind: loopback
  max_payload: 512
safety:
  watchdog_timeout_ms: 500
  clear_latch_on_start: true
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
outputs:
  - dora_id: odom_echo
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - { name: vx, type: f32 }
      - { name: wz, type: f32 }
"#;
        let cfg_start = parse_config_yaml(yaml_start).expect("parse start cfg");
        let tp_start = LoopbackTransport::new(512, &cfg_start.safety, [(16, 17)]);
        // Simulate a peer left latched by a prior dataflow's safe_stop_on_exit before restarting bridge.
        let mut bridge1 = RtosBridge::new(cfg_start.clone(), tp_start).expect("bridge1");
        bridge1.send_safe_stop().expect("safe stop before restart");
        let _ = bridge1.poll_once().expect("poll safe stop");
        let persisted_tp = bridge1.into_transport();

        // Restart bridge with `clear_latch_on_start: true` on the same latched peer -> recovers immediately!
        let mut bridge2 = RtosBridge::new(cfg_start, persisted_tp).expect("bridge2");
        bridge2
            .send_user_arrow("cmd_vel", make_cmd_vel(1.25, 0.25).as_ref())
            .expect("send after restart");
        let evs2 = bridge2.poll_once().expect("poll after restart");
        assert!(
            evs2.iter().any(
                |e| matches!(e, BridgeEvent::UserOutput { dora_id, .. } if dora_id == "odom_echo")
            ),
            "clear_latch_on_start=true must unlatch peer on dataflow restart"
        );
    }
}
