//! Show what a dora recording (`.drec`) holds: when it was made, how long it
//! is, whether it was finished cleanly, and how many messages and bytes each
//! output recorded.
//!
//! The file is read once, record by record, so a large recording needs little
//! memory. As in `dora recording diff`, every record is decoded: only `Output`
//! events are messages, and the byte counts are the recorded Arrow payloads.
use std::{
    collections::BTreeMap,
    fs::File,
    io::{Read, Write},
};

use dora_message::{common::Timestamped, daemon_to_daemon::InterDaemonEvent};
use dora_recording::RecordingReader;
use eyre::{WrapErr, eyre};
use serde::Serialize;
use tabwriter::TabWriter;
use uuid::Uuid;

#[derive(Debug, clap::Args)]
pub struct Info {
    /// The recording to inspect
    #[clap(value_name = "RECORDING")]
    recording: String,

    /// Print the summary as JSON instead of a table
    #[clap(long)]
    json: bool,
}

impl crate::command::Executable for Info {
    fn execute(self) -> eyre::Result<()> {
        let summary = read_file(&self.recording)?;
        let mut out = std::io::stdout().lock();
        if self.json {
            serde_json::to_writer_pretty(&mut out, &summary)
                .wrap_err("failed to write the summary")?;
            writeln!(out)?;
        } else {
            write_summary(&summary, &self.recording, &mut out)?;
        }
        Ok(())
    }
}

/// What a recording holds.
#[derive(Debug, PartialEq, Eq, Serialize)]
struct Summary {
    format_version: u16,
    dataflow_id: Uuid,
    /// Wall-clock start of the recording, in nanoseconds since the UNIX epoch.
    start_unix_nanos: u64,
    /// Offset of the recording's last message from its start.
    length_nanos: u64,
    /// Whether the recording ends in the footer a clean finish writes. A
    /// recording without it (a crash, or a second Ctrl-C) may be missing its
    /// last messages.
    finished: bool,
    messages: u64,
    bytes: u64,
    /// One entry per recorded output, ordered by node and output id.
    outputs: Vec<OutputSummary>,
}

/// The messages one output recorded.
#[derive(Debug, Default, PartialEq, Eq, Serialize)]
struct OutputSummary {
    node: String,
    output: String,
    messages: u64,
    /// Total length of the recorded Arrow payloads.
    bytes: u64,
    first_offset_nanos: u64,
    last_offset_nanos: u64,
}

fn read_file(path: &str) -> eyre::Result<Summary> {
    let file = File::open(path).wrap_err_with(|| eyre!("failed to open recording `{path}`"))?;
    let reader = RecordingReader::open(file)
        .wrap_err_with(|| eyre!("failed to read the header of recording `{path}`"))?;
    summarize(reader).wrap_err_with(|| eyre!("failed to read recording `{path}`"))
}

/// Read every record of `reader` and count each output's messages.
///
/// A record that does not decode is an error: a summary that skipped it
/// would report fewer messages than the file holds without saying so.
fn summarize<R: Read>(mut reader: RecordingReader<R>) -> eyre::Result<Summary> {
    let mut outputs: BTreeMap<(String, String), OutputSummary> = BTreeMap::new();
    while let Some(entry) = reader.next_record()? {
        let event =
            Timestamped::deserialize_inter_daemon_event(entry.event_bytes).wrap_err_with(|| {
                eyre!(
                    "failed to decode a message of `{}/{}`",
                    entry.node_id,
                    entry.output_id
                )
            })?;
        // Only `Output` events are messages; the recorder writes nothing else.
        let InterDaemonEvent::Output { data, .. } = event.inner else {
            continue;
        };
        let bytes = data.as_ref().map_or(0, |data| data.len() as u64);
        let offset = entry.timestamp_offset_nanos;
        let output = outputs
            .entry((entry.node_id.to_owned(), entry.output_id.to_owned()))
            .or_insert_with(|| OutputSummary {
                node: entry.node_id.to_owned(),
                output: entry.output_id.to_owned(),
                first_offset_nanos: offset,
                last_offset_nanos: offset,
                ..Default::default()
            });
        output.messages += 1;
        output.bytes += bytes;
        output.first_offset_nanos = output.first_offset_nanos.min(offset);
        output.last_offset_nanos = output.last_offset_nanos.max(offset);
    }

    let header = reader.header();
    let outputs: Vec<_> = outputs.into_values().collect();
    Ok(Summary {
        format_version: header.version,
        dataflow_id: header.dataflow_id,
        start_unix_nanos: header.start_nanos,
        length_nanos: reader.last_timestamp_offset_nanos(),
        finished: reader.reached_footer(),
        messages: outputs.iter().map(|output| output.messages).sum(),
        bytes: outputs.iter().map(|output| output.bytes).sum(),
        outputs,
    })
}

/// Write `summary` of the recording at `path` as text.
fn write_summary(summary: &Summary, path: &str, out: &mut impl Write) -> eyre::Result<()> {
    let finished = if summary.finished {
        "finished cleanly"
    } else {
        "not finished cleanly (no footer): it may be missing its last messages"
    };
    let started = i64::try_from(summary.start_unix_nanos)
        .map(|nanos| {
            chrono::DateTime::<chrono::Utc>::from_timestamp_nanos(nanos)
                .format("%Y-%m-%d %H:%M:%S UTC")
                .to_string()
        })
        .unwrap_or_else(|_| format!("{} ns after the UNIX epoch", summary.start_unix_nanos));
    writeln!(out, "Recording  {path}")?;
    writeln!(
        out,
        "Format     version {}, {finished}",
        summary.format_version
    )?;
    writeln!(out, "Dataflow   {}", summary.dataflow_id)?;
    writeln!(out, "Started    {started}")?;
    writeln!(out, "Length     {}", seconds(summary.length_nanos))?;
    writeln!(
        out,
        "Messages   {} on {} output{}, {} of data",
        summary.messages,
        summary.outputs.len(),
        if summary.outputs.len() == 1 { "" } else { "s" },
        human_bytes(summary.bytes)
    )?;
    if summary.outputs.is_empty() {
        return Ok(());
    }

    writeln!(out)?;
    let mut table = TabWriter::new(Vec::new());
    writeln!(table, "OUTPUT\tMESSAGES\tBYTES\tRATE")?;
    for output in &summary.outputs {
        writeln!(
            table,
            "{}/{}\t{}\t{}\t{}",
            output.node,
            output.output,
            output.messages,
            human_bytes(output.bytes),
            rate(output)
        )?;
    }
    let table = table
        .into_inner()
        .map_err(|err| eyre!("failed to lay out the table: {err}"))?;
    out.write_all(&table)?;
    Ok(())
}

/// `nanos` as seconds with millisecond precision, e.g. `12.338 s`.
fn seconds(nanos: u64) -> String {
    format!("{:.3} s", nanos as f64 / 1e9)
}

/// The average rate of `output`'s messages between its first and last one,
/// or `-` when that span is empty (fewer than two messages, or all at once).
fn rate(output: &OutputSummary) -> String {
    let span = output
        .last_offset_nanos
        .saturating_sub(output.first_offset_nanos);
    if output.messages < 2 || span == 0 {
        return "-".to_string();
    }
    format!("{:.1} Hz", (output.messages - 1) as f64 * 1e9 / span as f64)
}

/// `bytes` in the largest binary unit that keeps the number at least 1.
fn human_bytes(bytes: u64) -> String {
    const UNITS: [&str; 4] = ["KiB", "MiB", "GiB", "TiB"];
    if bytes < 1024 {
        return format!("{bytes} B");
    }
    let mut value = bytes as f64 / 1024.0;
    let mut unit = 0;
    while value >= 1024.0 && unit + 1 < UNITS.len() {
        value /= 1024.0;
        unit += 1;
    }
    format!("{value:.1} {}", UNITS[unit])
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::{OutputSummary, Summary, human_bytes, rate, summarize, write_summary};
    use aligned_vec::{AVec, ConstAlign};
    use dora_message::{
        common::Timestamped,
        daemon_to_daemon::InterDaemonEvent,
        id::{DataId, NodeId},
        metadata::{Metadata, MetadataParameters},
        uhlc::{ID, NTP64, Timestamp},
    };
    use dora_recording::{
        FORMAT_VERSION, RecordEntry, RecordingHeader, RecordingReader, RecordingWriter,
    };
    use uuid::Uuid;

    const SECOND: u64 = 1_000_000_000;

    fn timestamp(time: u64) -> Timestamp {
        Timestamp::new(NTP64(time), ID::try_from(&[7u8; 16]).expect("non-zero id"))
    }

    /// A recorded `Output` message at `offset`, encoded the way the record
    /// node writes it.
    fn message(node_id: &str, output_id: &str, data: Option<&[u8]>, offset: u64) -> RecordEntry {
        let event_bytes = Timestamped {
            inner: InterDaemonEvent::Output {
                dataflow_id: Uuid::nil(),
                node_id: NodeId::from(node_id.to_string()),
                output_id: DataId::from(output_id.to_string()),
                metadata: Metadata::from_parameters(timestamp(offset), MetadataParameters::new()),
                data: data.map(|data| AVec::<u8, ConstAlign<128>>::from_slice(128, data)),
            },
            timestamp: timestamp(offset),
        }
        .serialize()
        .expect("serialize output event");
        RecordEntry {
            node_id: node_id.to_string(),
            output_id: output_id.to_string(),
            timestamp_offset_nanos: offset,
            event_bytes,
        }
    }

    fn header() -> RecordingHeader {
        RecordingHeader {
            version: FORMAT_VERSION,
            start_nanos: 1_765_000_000 * SECOND,
            dataflow_id: Uuid::from_u128(42),
            descriptor_yaml: Vec::new(),
        }
    }

    /// The bytes of a recording holding `entries`, finished cleanly when
    /// `finish` is set.
    fn recording(entries: &[RecordEntry], finish: bool) -> Vec<u8> {
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header()).expect("init writer");
        for entry in entries {
            writer.write_entry(entry).expect("write entry");
        }
        if finish {
            writer.finish().expect("finish recording");
        } else {
            writer.flush().expect("flush recording");
            drop(writer);
        }
        buf
    }

    fn summary_of(entries: &[RecordEntry], finish: bool) -> eyre::Result<Summary> {
        summarize(RecordingReader::open(Cursor::new(recording(entries, finish))).expect("open"))
    }

    #[test]
    fn counts_each_outputs_messages_and_bytes() {
        let summary = summary_of(
            &[
                message("camera", "image", Some(&[0; 100]), SECOND),
                message("lidar", "points", Some(&[0; 7]), SECOND + 5),
                message("camera", "image", Some(&[0; 50]), 2 * SECOND),
                message("camera", "image", Some(&[0; 50]), 3 * SECOND),
            ],
            true,
        )
        .unwrap();
        assert_eq!(
            summary,
            Summary {
                format_version: FORMAT_VERSION,
                dataflow_id: Uuid::from_u128(42),
                start_unix_nanos: 1_765_000_000 * SECOND,
                length_nanos: 3 * SECOND,
                finished: true,
                messages: 4,
                bytes: 207,
                outputs: vec![
                    OutputSummary {
                        node: "camera".into(),
                        output: "image".into(),
                        messages: 3,
                        bytes: 200,
                        first_offset_nanos: SECOND,
                        last_offset_nanos: 3 * SECOND,
                    },
                    OutputSummary {
                        node: "lidar".into(),
                        output: "points".into(),
                        messages: 1,
                        bytes: 7,
                        first_offset_nanos: SECOND + 5,
                        last_offset_nanos: SECOND + 5,
                    },
                ],
            }
        );
    }

    #[test]
    fn a_message_without_data_counts_with_no_bytes() {
        let summary = summary_of(&[message("tick", "out", None, 0)], true).unwrap();
        assert_eq!(summary.messages, 1);
        assert_eq!(summary.bytes, 0);
    }

    #[test]
    fn an_unfinished_recording_is_summarized_as_far_as_it_goes() {
        let summary = summary_of(
            &[
                message("camera", "image", Some(b"a"), 0),
                message("camera", "image", Some(b"b"), SECOND),
            ],
            false,
        )
        .unwrap();
        assert!(!summary.finished);
        assert_eq!(summary.messages, 2);
    }

    #[test]
    fn a_record_that_does_not_decode_is_an_error() {
        let corrupt = RecordEntry {
            node_id: "camera".into(),
            output_id: "image".into(),
            timestamp_offset_nanos: 0,
            event_bytes: vec![0xff; 4],
        };
        let err = summary_of(&[corrupt], true).unwrap_err();
        assert!(
            format!("{err:#}").contains("camera/image"),
            "the error names the output: {err:#}"
        );
    }

    #[test]
    fn the_text_summary_lists_every_output() {
        let summary = summary_of(
            &[
                message("camera", "image", Some(&[0; 2048]), 0),
                message("camera", "image", Some(&[0; 2048]), SECOND / 2),
                message("camera", "image", Some(&[0; 2048]), SECOND),
            ],
            true,
        )
        .unwrap();
        let mut out = Vec::new();
        write_summary(&summary, "capture.drec", &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert_eq!(
            text,
            "Recording  capture.drec\n\
             Format     version 2, finished cleanly\n\
             Dataflow   00000000-0000-0000-0000-00000000002a\n\
             Started    2025-12-06 05:46:40 UTC\n\
             Length     1.000 s\n\
             Messages   3 on 1 output, 6.0 KiB of data\n\
             \n\
             OUTPUT        MESSAGES  BYTES    RATE\n\
             camera/image  3         6.0 KiB  2.0 Hz\n"
        );
    }

    #[test]
    fn an_empty_recording_has_no_table() {
        let summary = summary_of(&[], true).unwrap();
        let mut out = Vec::new();
        write_summary(&summary, "empty.drec", &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert!(
            text.ends_with("Messages   0 on 0 outputs, 0 B of data\n"),
            "{text}"
        );
    }

    #[test]
    fn rate_needs_two_messages_apart_in_time() {
        let output = |messages, first, last| OutputSummary {
            messages,
            first_offset_nanos: first,
            last_offset_nanos: last,
            ..Default::default()
        };
        assert_eq!(rate(&output(1, 0, 0)), "-");
        assert_eq!(rate(&output(3, 5, 5)), "-");
        assert_eq!(rate(&output(11, 0, SECOND)), "10.0 Hz");
    }

    #[test]
    fn bytes_use_binary_units() {
        assert_eq!(human_bytes(0), "0 B");
        assert_eq!(human_bytes(1023), "1023 B");
        assert_eq!(human_bytes(1536), "1.5 KiB");
        assert_eq!(human_bytes(5 * 1024 * 1024), "5.0 MiB");
        assert_eq!(human_bytes(3 * 1024 * 1024 * 1024), "3.0 GiB");
    }
}
