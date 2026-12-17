//! Emit one `payload` output of `DORA_TEST_PAYLOAD_BYTES` bytes per `tick`
//! input, until `Stop`.
//!
//! The bytes cycle through `0..=255` rather than staying zero. A relayed
//! frame still travels as a JSON number array today, so all-zero payloads
//! would encode to about two characters a byte, well below what real data
//! costs the coordinator.

use dora_node_api::{DoraNode, Event, dora_core::config::DataId};
use eyre::Context;

fn main() -> eyre::Result<()> {
    let bytes: usize = std::env::var("DORA_TEST_PAYLOAD_BYTES")
        .context("DORA_TEST_PAYLOAD_BYTES env var must be set by the fixture")?
        .parse()
        .context("DORA_TEST_PAYLOAD_BYTES must be a usize")?;
    let payload: Vec<u8> = (0..bytes).map(|i| i as u8).collect();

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
            }
            Event::Stop(_) => break,
            _ => {}
        }
    }
    Ok(())
}
