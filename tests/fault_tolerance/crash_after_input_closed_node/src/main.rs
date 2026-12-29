//! Test-only node: logs its `value` input to `$DORA_TEST_MARKER_FILE` and, in
//! its first incarnation, panics once it has seen both the value and the close
//! of that input. A later incarnation exits cleanly at the same point.
//!
//! It waits for both because the event stream may yield `InputClosed` before
//! an input that is still queued.
//!
//! Paired with `tests/dataflows/retained-output-restart.yml`: waiting for the
//! close before crashing makes sure that the producer is gone, so only the
//! daemon can still deliver the value after the restart.

use std::io::Write;

use dora_node_api::{DoraNode, Event};
use eyre::Context;

fn main() -> eyre::Result<()> {
    let (node, mut events) =
        DoraNode::init_from_env().context("failed to init dora node from env")?;
    let restart_count = node.restart_count();

    let marker_path = std::env::var("DORA_TEST_MARKER_FILE")
        .context("DORA_TEST_MARKER_FILE env var must be set by the fixture")?;
    let mut marker = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&marker_path)
        .with_context(|| format!("failed to open marker file {marker_path:?}"))?;
    writeln!(marker, "start:{restart_count}").context("failed to write marker")?;

    let (mut received, mut closed) = (false, false);
    while !(received && closed) {
        let Some(event) = events.recv() else { break };
        match event {
            Event::Input { id, data, .. } if id.as_str() == "value" => {
                let value = i64::try_from(&data).context("`value` is not an i64")?;
                writeln!(marker, "value:{value}").context("failed to write marker")?;
                received = true;
            }
            Event::InputClosed { id } if id.as_str() == "value" => {
                writeln!(marker, "closed").context("failed to write marker")?;
                closed = true;
            }
            Event::Stop(_) => break,
            _ => {}
        }
    }
    if restart_count == 0 {
        panic!("crash-after-input-closed-node: simulated failure");
    }
    Ok(())
}
