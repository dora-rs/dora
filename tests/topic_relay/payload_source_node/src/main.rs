//! Emit one `payload` output of `DORA_TEST_PAYLOAD_BYTES` bytes per `tick`
//! input, until `Stop`.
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
use std::time::{SystemTime, UNIX_EPOCH};

use dora_node_api::{DoraNode, Event, dora_core::config::DataId};
use eyre::Context;

fn main() -> eyre::Result<()> {
    let bytes: usize = std::env::var("DORA_TEST_PAYLOAD_BYTES")
        .context("DORA_TEST_PAYLOAD_BYTES env var must be set by the fixture")?
        .parse()
        .context("DORA_TEST_PAYLOAD_BYTES must be a usize")?;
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

    while let Some(event) = events.recv() {
        match event {
            Event::Input { id, metadata, .. } if id.as_str() == "tick" => {
                node.send_output_bytes(
                    output.clone(),
                    metadata.parameters,
                    payload.len(),
                    &payload,
                )
                .context("failed to send payload")?;
                if let Some(log) = &mut sent_log {
                    let now = SystemTime::now().duration_since(UNIX_EPOCH)?;
                    writeln!(log, "{}", now.as_micros()).context("failed to log a send")?;
                }
            }
            Event::Stop(_) => break,
            _ => {}
        }
    }
    Ok(())
}
