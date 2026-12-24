//! Emit one `payload` output of `DORA_TEST_PAYLOAD_BYTES` bytes every
//! `DORA_TEST_INTERVAL_MS` milliseconds, until `Stop`.
//!
//! The node keeps its own schedule rather than sending on a `dora/timer`
//! input. Timer ticks come through the daemon's event loop, which also carries
//! the topic debug frames this load turns into, so a busy daemon would quietly
//! lower the load meant to measure it. A send that is late doesn't move the
//! ones after it: the node catches up instead of sending less.
//!
//! The bytes cycle through `0..=255` rather than staying zero. A relayed
//! frame still travels as a JSON number array today, so all-zero payloads
//! would encode to about two characters a byte, well below what real data
//! costs the coordinator.
//!
//! With `DORA_TEST_SENT_LOG=<path>`, it appends the time of each send to that
//! file, in microseconds since the Unix epoch, one a line, so a test can count
//! what was sent in a window of its own.

use std::io::Write;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use dora_node_api::{
    DoraNode, Event, EventStream, MetadataParameters, TryRecvError, dora_core::config::DataId,
};
use eyre::Context;

fn main() -> eyre::Result<()> {
    let bytes: usize = std::env::var("DORA_TEST_PAYLOAD_BYTES")
        .context("DORA_TEST_PAYLOAD_BYTES env var must be set by the fixture")?
        .parse()
        .context("DORA_TEST_PAYLOAD_BYTES must be a usize")?;
    let interval_ms: u64 = std::env::var("DORA_TEST_INTERVAL_MS")
        .context("DORA_TEST_INTERVAL_MS env var must be set by the fixture")?
        .parse()
        .context("DORA_TEST_INTERVAL_MS must be a u64")?;
    let interval = Duration::from_millis(interval_ms);
    let payload: Vec<u8> = (0..bytes).map(|i| i as u8).collect();
    let mut sent_log = std::env::var_os("DORA_TEST_SENT_LOG")
        .map(|path| {
            std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(path)
        })
        .transpose()
        .context("failed to open DORA_TEST_SENT_LOG")?;

    let (mut node, mut events) =
        DoraNode::init_from_env().context("failed to init dora node from env")?;
    let output = DataId::from("payload".to_owned());

    let mut next_send = Instant::now();
    while !stopped_before(&mut events, next_send) {
        node.send_output_bytes(
            output.clone(),
            MetadataParameters::default(),
            payload.len(),
            &payload,
        )
        .context("failed to send payload")?;
        if let Some(log) = &mut sent_log {
            let now = SystemTime::now().duration_since(UNIX_EPOCH)?;
            writeln!(log, "{}", now.as_micros()).context("failed to log a send")?;
        }
        next_send += interval;
    }
    Ok(())
}

/// Wait until `deadline`, and return early with `true` if the node is told to
/// stop. Events that are already queued are read even if `deadline` is past,
/// so a node that is behind schedule still sees its `Stop`.
fn stopped_before(events: &mut EventStream, deadline: Instant) -> bool {
    loop {
        match events.try_recv() {
            Ok(Event::Stop(_)) | Err(TryRecvError::Closed) => return true,
            Ok(_) => continue,
            Err(TryRecvError::Empty) => {}
        }
        let wait = deadline.saturating_duration_since(Instant::now());
        if wait.is_zero() {
            return false;
        }
        // `Event::Error` is the timeout, which the next round handles.
        if matches!(events.recv_timeout(wait), None | Some(Event::Stop(_))) {
            return true;
        }
    }
}
