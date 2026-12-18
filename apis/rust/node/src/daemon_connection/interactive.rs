use std::{io::stdout, path::Path, time::Duration};

use arrow::array::{Array, UInt8Array};
use colored::Colorize;
use dora_core::uhlc::HLC;
use dora_message::{
    common::{DataMessage, Timestamped},
    daemon_to_node::{DaemonReply, NodeEvent},
    id::{DataId, InvalidId},
    metadata::Metadata,
    node_to_daemon::DaemonRequest,
};
use eyre::{Context, ContextCompat};

use crate::{
    arrow_utils::encode_arrow_ipc, daemon_connection::json_to_arrow::read_json_bytes_as_arrow,
    event_stream::data_to_arrow_array,
};

#[derive(Default)]
pub struct InteractiveEvents {
    stopped: bool,
}

impl InteractiveEvents {
    pub fn request(
        &mut self,
        request: &Timestamped<DaemonRequest>,
    ) -> Result<DaemonReply, eyre::Error> {
        let reply = match &request.inner {
            DaemonRequest::Register(_) => DaemonReply::Result(Ok(())),
            DaemonRequest::Subscribe => DaemonReply::Result(Ok(())),
            DaemonRequest::NextEvent => {
                let events = if let Some(event) = self.next_event()? {
                    let event = Timestamped {
                        inner: event,
                        timestamp: HLC::default().new_timestamp(),
                    };
                    vec![event]
                } else {
                    vec![]
                };
                DaemonReply::NextEvents(events)
            }
            DaemonRequest::SendMessage {
                output_id,
                metadata: _,
                data,
            } => {
                let array = data_to_arrow_array(data.clone());

                let array_display = match array {
                    Err(err) => format!("<error>: {err:?}"),
                    Ok(data) => format!("{data:?}"),
                };
                println!(
                    "{} {} with data: {array_display}",
                    "node sends output".yellow(),
                    output_id.bright_blue().bold()
                );
                DaemonReply::Empty
            }
            DaemonRequest::OutputSent { output_id, .. } => {
                println!(
                    "{} {}",
                    "node reports output sent".yellow(),
                    output_id.bright_blue().bold()
                );
                DaemonReply::Empty
            }
            DaemonRequest::CloseOutputs(data_ids) => {
                println!("{} {data_ids:?}", "node reports closed outputs".blue());
                DaemonReply::Result(Ok(()))
            }
            DaemonRequest::OutputsDone => {
                println!("{}", "node reports OutputsDone".blue());
                DaemonReply::Result(Ok(()))
            }
            DaemonRequest::EventStreamDropped => {
                println!("{}", "node reports EventStreamDropped".blue());
                DaemonReply::Result(Ok(()))
            }
            DaemonRequest::ReportHealth(health) => {
                println!("{} {health:?}", "node reports health".blue());
                DaemonReply::Result(Ok(()))
            }
            DaemonRequest::ExtensionRequest { namespace, .. } => {
                eyre::bail!("extension {namespace} is not available in interactive mode")
            }
            DaemonRequest::NodeConfig { .. } => {
                eyre::bail!("unexpected NodeConfig in interactive mode")
            }
            // `DaemonRequest` is `#[non_exhaustive]`: a request this build
            // predates is unsupported here.
            other => {
                eyre::bail!("unsupported request in interactive mode: {other:?}")
            }
        };
        Ok(reply)
    }

    fn next_event(&mut self) -> eyre::Result<Option<NodeEvent>> {
        std::thread::sleep(Duration::from_millis(500));
        println!("{}", "Node asks for next input".blue());
        if self.stopped {
            println!(
                "{}",
                "event channel was stopped -> returning empty event list".green()
            );
            return Ok(None);
        }
        let id: DataId = loop {
            let stdout_lock = stdout().lock();
            let answer = inquire::Text::new("Input ID")
                .with_help_message("empty input ID, Esc or Ctrl-C to stop")
                .prompt();
            std::mem::drop(stdout_lock);
            let Some(id) = input_id_answer(answer)? else {
                println!("{}", "no input ID given -> stopping".blue());
                self.stopped = true;
                return Ok(Some(NodeEvent::Stop));
            };
            // `id` is typed at an interactive prompt, so parse it fallibly via
            // `parse_input_id` (see its docs): `DataId::from(String)` / `.into()`
            // would panic on an invalid id and crash the whole node. Re-prompt
            // instead, matching how the `Data` prompt below rejects bad input
            // rather than aborting.
            match parse_input_id(&id) {
                Ok(id) => break id,
                Err(err) => {
                    eprintln!("{}", format!("invalid input ID: {err}").red());
                }
            }
        };
        let data = loop {
            let stdout_lock = stdout().lock();
            let data = inquire::Text::new("Data")
                .with_help_message(
                    "String/JSON, FILE:<path.arrow>, HEX:<hexbytes>, or empty for no data",
                )
                .prompt();
            std::mem::drop(stdout_lock);
            let Some(data) = data_answer(data)? else {
                println!("{}", "interrupted -> stopping".blue());
                self.stopped = true;
                return Ok(Some(NodeEvent::Stop));
            };
            // The receive side decodes a self-describing Arrow IPC stream, so
            // encode the array into one here.
            let typed_data = parse_data(&data).and_then(|d| {
                d.map(|d| encode_arrow_ipc(&dora_arrow_convert::internal::from_array_data(d)))
                    .transpose()
            });
            match typed_data {
                Ok(typed_data) => break typed_data,
                Err(err) => eprintln!("{}", format!("{err}").red()),
            }
        };

        Ok(Some(NodeEvent::Input {
            id,
            metadata: std::sync::Arc::new(Metadata::new(HLC::default().new_timestamp())),
            data: data.map(|d| {
                std::sync::Arc::new(DataMessage::Vec(aligned_vec::AVec::from_slice(1, &d)))
            }),
        }))
    }
}

/// Parse what the user typed at the `Data` prompt. An empty answer means "no
/// data" (`None`), like skipping the prompt with esc: pressing Enter on an
/// empty prompt submits `""`, which would otherwise go through the JSON
/// fallback and arrive as a one-element `[""]` string array. An explicit empty
/// string is still available as `""`.
fn parse_data(data: &str) -> eyre::Result<Option<arrow::array::ArrayData>> {
    if data.is_empty() {
        return Ok(None);
    }
    let array_data = if let Some(path) = data.strip_prefix("FILE:") {
        read_arrow_ipc_file(Path::new(path.trim()))?
    } else if let Some(hex) = data.strip_prefix("HEX:") {
        decode_hex_as_uint8_array(hex.trim())?
    } else {
        // JSON or plain text
        read_json_bytes_as_arrow(data.as_bytes())?
    };
    Ok(Some(array_data))
}

/// Interpret the answer to the `Input ID` prompt: `None` means "stop".
///
/// An empty id, Esc (`OperationCanceled`) and Ctrl-C (`OperationInterrupted`)
/// all stop the node cleanly with `NodeEvent::Stop`. Passing the cancel errors
/// up instead would fail the daemon request, which the event-stream thread
/// reports as a fatal "daemon channel broken" error and ends the stream without
/// a `Stop` event. Other prompt errors (e.g. no terminal) are still errors.
fn input_id_answer(answer: Result<String, inquire::InquireError>) -> eyre::Result<Option<String>> {
    match answer {
        Ok(id) if id.is_empty() => Ok(None),
        Ok(id) => Ok(Some(id)),
        Err(
            inquire::InquireError::OperationCanceled | inquire::InquireError::OperationInterrupted,
        ) => Ok(None),
        Err(err) => Err(err.into()),
    }
}

/// Interpret the answer to the `Data` prompt: `None` means "stop".
///
/// Esc (`OperationCanceled`) means "no data", like an empty answer. Ctrl-C
/// (`OperationInterrupted`) stops the node with `NodeEvent::Stop`, as it does
/// at the `Input ID` prompt (see [`input_id_answer`]); `prompt_skippable`
/// would pass it up as an error, ending the stream as "daemon channel broken".
fn data_answer(answer: Result<String, inquire::InquireError>) -> eyre::Result<Option<String>> {
    match answer {
        Ok(data) => Ok(Some(data)),
        Err(inquire::InquireError::OperationCanceled) => Ok(Some(String::new())),
        Err(inquire::InquireError::OperationInterrupted) => Ok(None),
        Err(err) => Err(err.into()),
    }
}

/// Parse a `DataId` typed at the interactive `Input ID` prompt.
///
/// Deliberately fallible: `DataId`'s `From<String>` (`.into()`) panics on an
/// invalid id — e.g. one containing a space or `;` — which would crash the
/// whole node. Returning `Err` lets the prompt loop re-ask instead of aborting.
/// Keeping this as a named helper (rather than an inline `.parse()`) gives the
/// call site one testable seam and a place to document why `.into()` must not
/// be used here.
fn parse_input_id(raw: &str) -> Result<DataId, InvalidId> {
    raw.parse()
}

/// Read the first batch from an Arrow IPC file and return it as `ArrayData`.
///
/// This opens arbitrary user-provided file paths. It is intended for
/// interactive (REPL) testing only and should not be used in
/// non-interactive contexts without path validation.
fn read_arrow_ipc_file(path: &Path) -> eyre::Result<arrow::array::ArrayData> {
    eyre::ensure!(!path.as_os_str().is_empty(), "FILE: path is empty");
    let file =
        std::fs::File::open(path).with_context(|| format!("failed to open {}", path.display()))?;
    let mut reader = arrow::ipc::reader::FileReader::try_new(file, None)
        .context("failed to read Arrow IPC file")?;
    if reader.num_batches() > 1 {
        tracing::warn!(
            "Arrow IPC file {} has {} batches, only the first will be used",
            path.display(),
            reader.num_batches()
        );
    }
    let batch = reader
        .next()
        .context("Arrow IPC file has no batches")?
        .context("failed to read batch from Arrow IPC file")?;
    eyre::ensure!(
        batch.num_columns() == 1,
        "Arrow IPC file must have exactly 1 column, got {}",
        batch.num_columns()
    );
    Ok(batch.column(0).to_data())
}

/// Decode a hex string into a `UInt8Array`.
fn decode_hex_as_uint8_array(hex: &str) -> eyre::Result<arrow::array::ArrayData> {
    eyre::ensure!(!hex.is_empty(), "HEX: input is empty");
    eyre::ensure!(hex.is_ascii(), "HEX: input contains non-ASCII characters");
    eyre::ensure!(
        hex.len().is_multiple_of(2),
        "HEX: odd number of characters ({}), hex bytes must come in pairs",
        hex.len()
    );
    let bytes: Vec<u8> = hex
        .as_bytes()
        .chunks(2)
        .enumerate()
        .map(|(i, chunk)| {
            // `from_str_radix` alone would accept a leading `+` (`+f` -> 0x0f).
            eyre::ensure!(
                chunk.iter().all(u8::is_ascii_hexdigit),
                "invalid hex at position {}",
                i * 2
            );
            let s = std::str::from_utf8(chunk)
                .with_context(|| format!("non-ASCII at byte {}", i * 2))?;
            u8::from_str_radix(s, 16).with_context(|| format!("invalid hex at position {}", i * 2))
        })
        .collect::<eyre::Result<Vec<u8>>>()?;
    let array = UInt8Array::from(bytes);
    Ok(array.to_data())
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::array::ArrayRef;

    /// The interactive `Input ID` prompt routes the typed id through
    /// [`parse_input_id`] — a fallible `str::parse` — instead of
    /// `DataId::from(String)` / `.into()`, which panics on an invalid id and
    /// would crash the whole node. Guard that contract on the actual helper the
    /// call site uses: ids a user could plausibly mistype come back as `Err` (so
    /// the prompt loop re-asks) rather than panicking, and a well-formed id
    /// parses. If `parse_input_id` regressed to `.into()`, the first assertion
    /// would panic instead of returning `Err`, failing this test.
    #[test]
    fn parse_input_id_rejects_invalid_without_panicking() {
        for bad in ["my input", "a;b", "a b/c", "café"] {
            assert!(
                parse_input_id(bad).is_err(),
                "expected `{bad}` to be rejected by parse_input_id"
            );
        }
        // a well-formed id still parses and round-trips unchanged
        assert_eq!(
            &*parse_input_id("valid_id.0-1/sub").expect("valid id should parse"),
            "valid_id.0-1/sub"
        );
    }

    #[test]
    fn esc_ctrl_c_and_empty_input_id_mean_stop() {
        use inquire::InquireError;
        assert!(input_id_answer(Ok(String::new())).unwrap().is_none());
        assert!(
            input_id_answer(Err(InquireError::OperationCanceled))
                .unwrap()
                .is_none()
        );
        assert!(
            input_id_answer(Err(InquireError::OperationInterrupted))
                .unwrap()
                .is_none()
        );
        assert_eq!(
            input_id_answer(Ok("tick".into())).unwrap().as_deref(),
            Some("tick")
        );
        assert!(input_id_answer(Err(InquireError::NotTTY)).is_err());
    }

    #[test]
    fn esc_at_data_means_no_data_and_ctrl_c_means_stop() {
        use inquire::InquireError;
        assert_eq!(
            data_answer(Err(InquireError::OperationCanceled))
                .unwrap()
                .as_deref(),
            Some("")
        );
        assert!(
            data_answer(Err(InquireError::OperationInterrupted))
                .unwrap()
                .is_none()
        );
        assert_eq!(data_answer(Ok("42".into())).unwrap().as_deref(), Some("42"));
        assert!(data_answer(Err(InquireError::NotTTY)).is_err());
    }

    #[test]
    fn empty_data_means_no_data() {
        assert!(parse_data("").unwrap().is_none());
        // An explicit JSON empty string is still a one-element string array.
        let data = parse_data("\"\"").unwrap().unwrap();
        let arr = arrow::array::make_array(data);
        let strings = arr
            .as_any()
            .downcast_ref::<arrow::array::StringArray>()
            .unwrap();
        assert_eq!(strings.len(), 1);
        assert_eq!(strings.value(0), "");
        // Other input is parsed as before.
        assert_eq!(parse_data("HEX:00ff").unwrap().unwrap().len(), 2);
        assert!(parse_data("HEX:0").is_err());
    }

    #[test]
    fn test_decode_hex_valid() {
        let data = decode_hex_as_uint8_array("deadbeef").unwrap();
        let arr = arrow::array::make_array(data);
        let u8arr = arr.as_any().downcast_ref::<UInt8Array>().unwrap();
        assert_eq!(u8arr.values().as_ref(), &[0xde, 0xad, 0xbe, 0xef]);
    }

    #[test]
    fn test_decode_hex_empty() {
        assert!(decode_hex_as_uint8_array("").is_err());
    }

    #[test]
    fn test_decode_hex_odd_length() {
        assert!(decode_hex_as_uint8_array("abc").is_err());
    }

    #[test]
    fn test_decode_hex_invalid() {
        assert!(decode_hex_as_uint8_array("zz").is_err());
    }

    /// `u8::from_str_radix` accepts a leading `+`, so a pair like `+f`
    /// must be rejected before it reaches the parser (#3859).
    #[test]
    fn test_decode_hex_rejects_sign() {
        assert!(decode_hex_as_uint8_array("+f+f").is_err());
        assert!(decode_hex_as_uint8_array("+abc").is_err());
        assert!(decode_hex_as_uint8_array("-f").is_err());
    }

    #[test]
    fn test_read_arrow_ipc_file() {
        use arrow::array::Int32Array;
        use arrow::datatypes::{DataType, Field, Schema};
        use arrow::ipc::writer::FileWriter;
        use arrow::record_batch::RecordBatch;
        use std::sync::Arc;

        let tmpfile = std::env::temp_dir().join("test_interactive.arrow");

        let schema = Arc::new(Schema::new(vec![Field::new("col", DataType::Int32, false)]));
        let batch = RecordBatch::try_new(
            schema.clone(),
            vec![Arc::new(Int32Array::from(vec![1, 2, 3])) as ArrayRef],
        )
        .unwrap();

        let file = std::fs::File::create(&tmpfile).unwrap();
        let mut writer = FileWriter::try_new(file, &schema).unwrap();
        writer.write(&batch).unwrap();
        writer.finish().unwrap();

        let data = read_arrow_ipc_file(&tmpfile).unwrap();
        let arr = arrow::array::make_array(data);
        let i32arr = arr.as_any().downcast_ref::<Int32Array>().unwrap();
        assert_eq!(i32arr.values().as_ref(), &[1, 2, 3]);

        std::fs::remove_file(&tmpfile).ok();
    }

    #[test]
    fn test_read_arrow_ipc_file_multi_column_rejected() {
        use arrow::array::Int32Array;
        use arrow::datatypes::{DataType, Field, Schema};
        use arrow::ipc::writer::FileWriter;
        use arrow::record_batch::RecordBatch;
        use std::sync::Arc;

        let tmpfile = std::env::temp_dir().join("test_interactive_multi.arrow");

        let schema = Arc::new(Schema::new(vec![
            Field::new("a", DataType::Int32, false),
            Field::new("b", DataType::Int32, false),
        ]));
        let batch = RecordBatch::try_new(
            schema.clone(),
            vec![
                Arc::new(Int32Array::from(vec![1, 2])) as ArrayRef,
                Arc::new(Int32Array::from(vec![3, 4])) as ArrayRef,
            ],
        )
        .unwrap();

        let file = std::fs::File::create(&tmpfile).unwrap();
        let mut writer = FileWriter::try_new(file, &schema).unwrap();
        writer.write(&batch).unwrap();
        writer.finish().unwrap();

        let err = read_arrow_ipc_file(&tmpfile).unwrap_err();
        assert!(err.to_string().contains("exactly 1 column"));

        std::fs::remove_file(&tmpfile).ok();
    }

    #[test]
    fn test_read_arrow_ipc_file_empty_path() {
        assert!(read_arrow_ipc_file(Path::new("")).is_err());
    }

    #[test]
    fn test_decode_hex_utf8_input() {
        // Multi-byte UTF-8 should be rejected by the ASCII check
        assert!(decode_hex_as_uint8_array("\u{00e9}\u{00e9}").is_err());
    }
}
