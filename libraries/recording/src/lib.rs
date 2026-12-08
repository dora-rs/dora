//! **Internal to dora — not a public API.**
//!
//! This crate is published to crates.io only because cargo requires every
//! dependency of a published crate to be published; `dora-node-api` and
//! `dora-cli` depend on it. It is not covered by dora's 1.0 stability
//! guarantee and may change in any release, including a patch.
//!
//! Depend on it directly at your own risk. See the "Stability scope at 1.0"
//! section of `docs/api-rust.md`.
//!
//! Binary `.drec` recording format for dora dataflow message capture and replay.
//!
//! A recording is a [`RecordingHeader`], a sequence of [`RecordEntry`] records,
//! and an optional [`RecordingFooter`]. Capture a stream with
//! [`RecordingWriter`] and read it back with [`RecordingReader`]. Both are
//! generic over any [`std::io::Write`] / [`std::io::Read`], so they work with
//! files as well as in-memory buffers.
//!
//! ```
//! use dora_recording::{FORMAT_VERSION, RecordEntry, RecordingHeader, RecordingReader, RecordingWriter};
//! use std::io::Cursor;
//!
//! # fn main() -> eyre::Result<()> {
//! let header = RecordingHeader {
//!     version: FORMAT_VERSION,
//!     start_nanos: 0,
//!     dataflow_id: uuid::Uuid::nil(),
//!     descriptor_yaml: b"nodes: []".to_vec(),
//! };
//!
//! // Write one entry into an in-memory buffer.
//! let mut buf: Vec<u8> = Vec::new();
//! {
//!     let mut writer = RecordingWriter::new(&mut buf, &header)?;
//!     writer.write_entry(&RecordEntry {
//!         node_id: "camera".to_string(),
//!         output_id: "image".to_string(),
//!         timestamp_offset_nanos: 0,
//!         event_bytes: vec![1, 2, 3],
//!     })?;
//!     let footer = writer.finish()?;
//!     assert_eq!(footer.total_messages, 1);
//! }
//!
//! // Read it back.
//! let mut reader = RecordingReader::open(Cursor::new(buf))?;
//! assert_eq!(reader.header().dataflow_id, uuid::Uuid::nil());
//! let entry = reader.next_entry()?.expect("one entry");
//! assert_eq!(entry.node_id, "camera");
//! assert_eq!(entry.event_bytes, vec![1, 2, 3]);
//! assert!(reader.next_entry()?.is_none());
//! # Ok(())
//! # }
//! ```

use std::io::{self, BufReader, BufWriter, Read, Write};
use std::ops::Range;
use std::time::Instant;

use eyre::Context;
use uuid::Uuid;

const MAGIC: &[u8; 8] = b"DORAREC\x00";
const FOOTER_MAGIC: &[u8; 8] = b"DORAEND\x00";
/// The whole footer `finish` writes: the magic, then the two `u64` totals.
const FOOTER_LEN: usize = FOOTER_MAGIC.len() + 16;
/// Version stamped into the header of newly written `.drec` files.
///
/// Bumped from 1 to 2 when `event_bytes` moved from bincode to postcard: the
/// container framing is unchanged, but every entry's payload is a
/// `Timestamped<InterDaemonEvent>` in the new encoding.
///
/// Writers must stamp [`RecordingHeader::version`] with this rather than a
/// literal, or they produce files their own reader rejects.
pub const FORMAT_VERSION: u16 = 2;
/// Env var through which `dora record` hands the recorded dataflow's
/// descriptor YAML to the record node: raw-deflate compressed, then
/// base64-encoded.
///
/// Every `env:` value is `$VAR`-expanded each time the descriptor is parsed,
/// so the raw YAML cannot travel as one; the base64 alphabet has no `$`.
/// It is compressed because the daemon also hands the whole submitted
/// descriptor, this value included, to every node in `DORA_NODE_CONFIG`.
pub const DESCRIPTOR_ENV: &str = "DORA_RECORD_DESCRIPTOR_DEFLATE_BASE64";
/// The raw descriptor env var that record nodes before
/// [`DESCRIPTOR_ENV`] read. `dora record` still sets it when that is safe,
/// so an older record node keeps writing the descriptor.
pub const LEGACY_DESCRIPTOR_ENV: &str = "DORA_RECORD_DESCRIPTOR";
/// Oldest `.drec` version this build can read.
///
/// The entry payloads are opaque to the container, so a version that only the
/// *payload* encoding changed still has to be rejected here — otherwise the
/// header check passes and every entry fails to decode further downstream,
/// surfacing as "corrupt or format-drifted recording" instead of a clear
/// version error naming the dora release that wrote the file.
const MIN_SUPPORTED_FORMAT_VERSION: u16 = 2;
/// A bump that leaves the writers stamping a version below the reader's floor
/// would make every freshly written recording unreadable by the same build.
const _: () = assert!(FORMAT_VERSION >= MIN_SUPPORTED_FORMAT_VERSION);
/// Maximum size for a single record body (see [`RecordEntry::encoded_len`]) or
/// YAML descriptor in a `.drec` file.
///
/// The writer refuses anything larger and the reader rejects a length prefix
/// above it, which guards against OOM from crafted files with `u32::MAX`
/// length fields.
pub const MAX_RECORD_BYTES: usize = 64 * 1024 * 1024; // 64 MB

/// Header written at the start of a `.drec` file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordingHeader {
    pub version: u16,
    pub start_nanos: u64,
    pub dataflow_id: Uuid,
    pub descriptor_yaml: Vec<u8>,
}

/// The [`RecordEntry::timestamp_offset_nanos`] of an entry recorded now, for a
/// capture that started at the monotonic instant `start`.
///
/// Offsets are measured on the monotonic clock, not as wall-clock now minus
/// [`RecordingHeader::start_nanos`]: an NTP/GPS sync landing mid-capture steps
/// the wall clock, which would make every later offset jump by up to decades
/// (a board booting at 1970) or collapse to 0, and stall or scramble replay
/// pacing. Saturates at `u64::MAX` (~584 years).
///
/// ```
/// use std::time::{Duration, Instant};
///
/// let start = Instant::now();
/// std::thread::sleep(Duration::from_millis(5));
/// let offset = dora_recording::offset_since(start);
/// assert!(offset >= 5_000_000);
/// // Offsets never go backwards.
/// assert!(dora_recording::offset_since(start) >= offset);
/// ```
pub fn offset_since(start: Instant) -> u64 {
    u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

/// A single recorded message entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordEntry {
    pub node_id: String,
    pub output_id: String,
    pub timestamp_offset_nanos: u64,
    pub event_bytes: Vec<u8>,
}

impl RecordEntry {
    /// The on-disk length of this entry's record body — the value stored in the
    /// 4-byte record-length prefix, i.e. everything after that prefix: the two
    /// length-prefixed ids, the 8-byte timestamp, the 4-byte payload length, and
    /// the payload itself.
    ///
    /// Callers use this to check an entry against [`MAX_RECORD_BYTES`] *before*
    /// writing, so an oversized message can be skipped rather than aborting the
    /// whole recording (see [`RecordingWriter::write_entry_skip_oversized`]).
    pub fn encoded_len(&self) -> usize {
        2 + self.node_id.len() + 2 + self.output_id.len() + 8 + 4 + self.event_bytes.len()
    }

    /// Build an owned entry from a record's fields, as [`parse_record`]
    /// returns them.
    fn from_parts(
        node_id: &str,
        output_id: &str,
        timestamp_offset_nanos: u64,
        payload: &[u8],
    ) -> Self {
        Self {
            node_id: node_id.to_string(),
            output_id: output_id.to_string(),
            timestamp_offset_nanos,
            event_bytes: payload.to_vec(),
        }
    }
}

/// A recorded entry borrowed from a [`RecordingReader`]'s internal buffer,
/// produced by [`RecordingReader::next_record`].
///
/// Unlike [`RecordEntry`] it owns nothing: the ids and the payload are slices
/// of the record the reader just read, valid until the reader's next call. A
/// caller that only decodes the payload (as `dora replay` does) avoids an
/// allocation and a copy of up to [`MAX_RECORD_BYTES`] per entry; use
/// [`to_owned_entry`](Self::to_owned_entry) to keep it longer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecordRef<'a> {
    pub node_id: &'a str,
    pub output_id: &'a str,
    pub timestamp_offset_nanos: u64,
    pub event_bytes: &'a [u8],
}

impl RecordRef<'_> {
    /// Copy this record out of the reader's buffer into an owned
    /// [`RecordEntry`].
    pub fn to_owned_entry(&self) -> RecordEntry {
        RecordEntry::from_parts(
            self.node_id,
            self.output_id,
            self.timestamp_offset_nanos,
            self.event_bytes,
        )
    }
}

/// A recorded entry's metadata without its event payload, produced by
/// [`RecordingReader::next_entry_header`] for callers that need the ids or
/// timing but not the (potentially large) payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RecordEntryHeader {
    pub node_id: String,
    pub output_id: String,
    pub timestamp_offset_nanos: u64,
}

/// Optional footer written at end of recording.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecordingFooter {
    pub total_messages: u64,
    pub total_bytes: u64,
}

/// Streams recording entries to disk.
pub struct RecordingWriter<W: Write> {
    writer: BufWriter<W>,
    total_messages: u64,
    total_bytes: u64,
}

impl<W: Write> RecordingWriter<W> {
    /// Create a writer over `inner`, immediately writing and flushing the
    /// recording header.
    ///
    /// The header is flushed rather than left in the buffer so that a recorder
    /// killed before its first record still leaves a readable (empty,
    /// unfinished) recording instead of an empty file the reader rejects for
    /// missing its magic bytes.
    pub fn new(inner: W, header: &RecordingHeader) -> eyre::Result<Self> {
        let mut writer = BufWriter::new(inner);
        write_header(&mut writer, header)?;
        writer
            .flush()
            .wrap_err("failed to flush recording header")?;
        Ok(Self {
            writer,
            total_messages: 0,
            total_bytes: 0,
        })
    }

    /// Append a single message entry to the recording.
    pub fn write_entry(&mut self, entry: &RecordEntry) -> eyre::Result<()> {
        let node_id_bytes = entry.node_id.as_bytes();
        let output_id_bytes = entry.output_id.as_bytes();
        // Compute as usize first to avoid u32 truncation before the cap check.
        let record_len_usize = entry.encoded_len();
        if record_len_usize > MAX_RECORD_BYTES {
            eyre::bail!(
                "record too large to write: {record_len_usize} bytes (max {MAX_RECORD_BYTES})"
            );
        }
        let record_len = u32::try_from(record_len_usize)
            .map_err(|_| eyre::eyre!("record length {record_len_usize} exceeds u32::MAX"))?;

        let node_len = u16::try_from(node_id_bytes.len()).map_err(|_| {
            eyre::eyre!(
                "node_id too long: {} bytes (max {})",
                node_id_bytes.len(),
                u16::MAX
            )
        })?;
        let output_len = u16::try_from(output_id_bytes.len()).map_err(|_| {
            eyre::eyre!(
                "output_id too long: {} bytes (max {})",
                output_id_bytes.len(),
                u16::MAX
            )
        })?;

        self.writer.write_all(&record_len.to_le_bytes())?;
        self.writer.write_all(&node_len.to_le_bytes())?;
        self.writer.write_all(node_id_bytes)?;
        self.writer.write_all(&output_len.to_le_bytes())?;
        self.writer.write_all(output_id_bytes)?;
        self.writer
            .write_all(&entry.timestamp_offset_nanos.to_le_bytes())?;
        self.writer
            .write_all(&(entry.event_bytes.len() as u32).to_le_bytes())?;
        self.writer.write_all(&entry.event_bytes)?;

        self.total_messages += 1;
        self.total_bytes += record_len as u64 + 4; // +4 for record_len field itself
        Ok(())
    }

    /// Append an entry, but tolerate one that is too large to encode instead of
    /// failing the whole recording.
    ///
    /// Returns `Ok(None)` when the entry was written, or `Ok(Some(len))` — with
    /// `len` its [`RecordEntry::encoded_len`] — when it exceeded
    /// [`MAX_RECORD_BYTES`] and was skipped. Nothing is written in the skip case
    /// and the writer stays usable for subsequent entries. Genuine I/O errors
    /// still propagate as `Err`.
    ///
    /// Recorders attach to a live dataflow whose direct node-to-node zero-copy
    /// path has no per-message size cap, so a single oversized frame (a large
    /// image or point cloud) must not abort a capture that is otherwise
    /// succeeding — the same skip-and-continue resilience the reader and
    /// `replay-node` already apply. The caller should count the skip and report
    /// the recording as incomplete.
    pub fn write_entry_skip_oversized(
        &mut self,
        entry: &RecordEntry,
    ) -> eyre::Result<Option<usize>> {
        let record_len = entry.encoded_len();
        if record_len > MAX_RECORD_BYTES {
            return Ok(Some(record_len));
        }
        self.write_entry(entry)?;
        Ok(None)
    }

    /// Write the footer (message/byte totals), flush, and consume the writer.
    pub fn finish(mut self) -> eyre::Result<RecordingFooter> {
        let footer = RecordingFooter {
            total_messages: self.total_messages,
            total_bytes: self.total_bytes,
        };
        self.writer.write_all(FOOTER_MAGIC)?;
        self.writer
            .write_all(&footer.total_messages.to_le_bytes())?;
        self.writer.write_all(&footer.total_bytes.to_le_bytes())?;
        self.writer.flush()?;
        Ok(footer)
    }

    /// Flush buffered bytes to the underlying writer without finishing.
    pub fn flush(&mut self) -> eyre::Result<()> {
        self.writer.flush().wrap_err("flush failed")
    }
}

/// Reads recording entries from disk.
#[derive(Debug)]
pub struct RecordingReader<R: Read> {
    reader: BufReader<R>,
    header: RecordingHeader,
    /// The current record body, reused from record to record: a replay
    /// process reads every node's records to find its own, so a fresh
    /// buffer per record would allocate (and, past the allocator's mmap
    /// threshold, page-fault in) every payload of the recording just to drop
    /// it. Only the payload of a record that is returned gets its own
    /// allocation (and none at all through
    /// [`next_record`](RecordingReader::next_record)). Keeps the capacity of
    /// the largest record read so far, at most [`MAX_RECORD_BYTES`].
    record_buf: Vec<u8>,
    /// See [`last_timestamp_offset_nanos`](Self::last_timestamp_offset_nanos).
    last_timestamp_offset_nanos: u64,
    /// See [`reached_footer`](Self::reached_footer).
    reached_footer: bool,
}

impl<R: Read> RecordingReader<R> {
    /// Open a reader over `inner`, immediately parsing and validating the header.
    pub fn open(inner: R) -> eyre::Result<Self> {
        let mut reader = BufReader::new(inner);
        let header = read_header(&mut reader)?;
        Ok(Self {
            reader,
            header,
            record_buf: Vec::new(),
            last_timestamp_offset_nanos: 0,
            reached_footer: false,
        })
    }

    /// The recording header parsed by [`open`](Self::open).
    pub fn header(&self) -> &RecordingHeader {
        &self.header
    }

    /// The largest [`RecordEntry::timestamp_offset_nanos`] among the records
    /// read so far, from *any* node — including the ones
    /// [`next_entry_for_node`](Self::next_entry_for_node) skipped. Once a
    /// `next_*` call has returned `None`, this is the offset of the
    /// recording's last message: the length of one pass, which every replay
    /// node of a `--loop` replay must agree on to stay aligned.
    pub fn last_timestamp_offset_nanos(&self) -> u64 {
        self.last_timestamp_offset_nanos
    }

    /// Whether reading stopped at a whole footer, as
    /// [`RecordingWriter::finish`] writes it. A `next_*` call also returns
    /// `None` at the end of a recording that was never finished (a crash, or
    /// a second Ctrl-C), at a torn last record, and at a torn footer or bytes
    /// that only start like one; this stays `false` then, so a caller can tell
    /// a complete recording from one that may be missing its last messages.
    pub fn reached_footer(&self) -> bool {
        self.reached_footer
    }

    /// Read the next entry. Returns `None` at EOF or footer.
    ///
    /// The returned entry owns a copy of the payload; see
    /// [`next_record`](Self::next_record) to borrow it instead.
    pub fn next_entry(&mut self) -> eyre::Result<Option<RecordEntry>> {
        Ok(self.next_record()?.map(|record| record.to_owned_entry()))
    }

    /// Read the next entry's metadata, *without* its event payload. Returns
    /// `None` at EOF or footer.
    ///
    /// Every length field is still bounds-checked and both ids are still
    /// validated as UTF-8, so a corrupt record is rejected exactly as by
    /// [`next_entry`](Self::next_entry); only the payload is dropped instead
    /// of returned. Use this when the caller needs the entry's ids or timing but
    /// not the payload — e.g. counting how many messages each output recorded.
    pub fn next_entry_header(&mut self) -> eyre::Result<Option<RecordEntryHeader>> {
        Ok(self.next_record()?.map(|record| RecordEntryHeader {
            node_id: record.node_id.to_string(),
            output_id: record.output_id.to_string(),
            timestamp_offset_nanos: record.timestamp_offset_nanos,
        }))
    }

    /// Read the next entry produced by `node`, skipping entries from other
    /// nodes. Returns `None` at EOF or footer.
    ///
    /// Foreign entries are still fully read from the stream and validated (so
    /// corruption is rejected exactly as by [`next_entry`](Self::next_entry)),
    /// but nothing is allocated or copied out for them — neither the
    /// (potentially multi-megabyte) event payload nor the ids.
    ///
    /// The returned entry owns a copy of the payload. A caller that only
    /// needs to look at it (as `dora replay` does) can call
    /// [`next_record`](Self::next_record) and skip foreign nodes itself, which
    /// copies nothing for any record.
    pub fn next_entry_for_node(&mut self, node: &str) -> eyre::Result<Option<RecordEntry>> {
        while let Some(record) = self.next_record()? {
            if record.node_id == node {
                return Ok(Some(record.to_owned_entry()));
            }
        }
        Ok(None)
    }

    /// Read the next entry, borrowed from the reader's buffer instead of
    /// copied out of it. Returns `None` at EOF or footer.
    ///
    /// Nothing is allocated or copied, so this is the cheapest way to scan a
    /// recording; the borrow ends at the reader's next call. `dora replay`
    /// spawns one replay process per node, each scanning the whole recording
    /// and keeping only its own node's entries, so it uses this and skips the
    /// foreign ones.
    ///
    /// ```
    /// use dora_recording::{RecordEntry, RecordingHeader, RecordingReader, RecordingWriter};
    /// use std::io::Cursor;
    ///
    /// let header = RecordingHeader {
    ///     version: dora_recording::FORMAT_VERSION,
    ///     start_nanos: 0,
    ///     dataflow_id: uuid::Uuid::nil(),
    ///     descriptor_yaml: Vec::new(),
    /// };
    /// let mut buf = Vec::new();
    /// let mut writer = RecordingWriter::new(&mut buf, &header)?;
    /// for (node, payload) in [("camera", &[1u8, 2][..]), ("lidar", &[3]), ("camera", &[4])] {
    ///     writer.write_entry(&RecordEntry {
    ///         node_id: node.into(),
    ///         output_id: "out".into(),
    ///         timestamp_offset_nanos: 0,
    ///         event_bytes: payload.to_vec(),
    ///     })?;
    /// }
    /// writer.finish()?;
    ///
    /// let mut reader = RecordingReader::open(Cursor::new(buf))?;
    /// let mut camera_payloads = Vec::new();
    /// while let Some(record) = reader.next_record()? {
    ///     if record.node_id == "camera" {
    ///         camera_payloads.push(record.event_bytes.to_vec());
    ///     }
    /// }
    /// assert_eq!(camera_payloads, [vec![1, 2], vec![4]]);
    /// # Ok::<(), eyre::Report>(())
    /// ```
    pub fn next_record(&mut self) -> eyre::Result<Option<RecordRef<'_>>> {
        if !self.read_next_record()? {
            return Ok(None);
        }
        let (node_id, output_id, timestamp_offset_nanos, payload) = parse_record(&self.record_buf)?;
        self.last_timestamp_offset_nanos =
            self.last_timestamp_offset_nanos.max(timestamp_offset_nanos);
        Ok(Some(RecordRef {
            node_id,
            output_id,
            timestamp_offset_nanos,
            event_bytes: &self.record_buf[payload],
        }))
    }

    /// Read the next record body from the stream into `record_buf`, or
    /// return `false` at EOF/footer. Shared framing for [`next_entry`](Self::next_entry),
    /// [`next_entry_header`](Self::next_entry_header), and
    /// [`next_entry_for_node`](Self::next_entry_for_node).
    fn read_next_record(&mut self) -> eyre::Result<bool> {
        let mut len_buf = [0u8; 4];
        match self.reader.read_exact(&mut len_buf) {
            Ok(()) => {}
            Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => return Ok(false),
            Err(e) => return Err(e).wrap_err("failed to read record length"),
        }

        // A record can never legitimately begin with the footer magic prefix:
        // that would require a length prefix of 0x41524F44 ("DORA" little-endian
        // ≈ 1.09 GB), far above MAX_RECORD_BYTES, so such a length is never
        // written. The moment the 4-byte length prefix equals the footer prefix
        // we're therefore at the footer (or trailing garbage) — either way,
        // stop reading. Only the rest of the magic and the two totals make it
        // the footer `finish` wrote, which is what `reached_footer` reports.
        // Nothing past them is read: on a pipe whose writer stays open, a
        // check for the end of the stream would block.
        if len_buf == FOOTER_MAGIC[..4] {
            let mut rest = [0u8; FOOTER_LEN - 4];
            // A torn footer (EOF) is an incomplete recording, but any other
            // read error is an I/O failure the caller must see rather than
            // a quiet "missing footer".
            self.reached_footer = match self.reader.read_exact(&mut rest) {
                Ok(()) => rest[..4] == FOOTER_MAGIC[4..],
                Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => false,
                Err(e) => return Err(e).wrap_err("failed to read recording footer"),
            };
            return Ok(false);
        }

        let record_len = u32::from_le_bytes(len_buf) as usize;
        if record_len > MAX_RECORD_BYTES {
            eyre::bail!("record too large: {record_len} bytes (max {MAX_RECORD_BYTES})");
        }
        // Read straight into the reused buffer's spare capacity: no fresh
        // allocation, and no zero-fill ahead of a read that overwrites it.
        self.record_buf.clear();
        self.record_buf.reserve(record_len);
        match (&mut self.reader)
            .take(record_len as u64)
            .read_to_end(&mut self.record_buf)
        {
            Ok(n) if n == record_len => {}
            // A crash (SIGKILL / Ctrl-C) can flush a record's 4-byte length
            // prefix but only part of the record body that follows. Treat such
            // a torn trailing record the same way as a torn length prefix
            // (handled above): stop gracefully at EOF so every fully-written
            // record still replays, rather than failing the whole replay with
            // `truncated record`. Genuine intra-record corruption in a
            // *complete* record is still rejected by the bounds checks in
            // `read_array` / `read_slice` (see `parse_record`).
            //
            // A torn tail never ends in the footer, though: `finish` writes
            // it after the last record. A short body that ends in the footer
            // was read to the end of a finished recording through a corrupt
            // length prefix, and stopping here would drop every record after
            // it without a word. (In a recording without a footer, a corrupt
            // length past EOF still looks like a torn tail; the format cannot
            // tell the two apart.)
            Ok(_) if ends_with_footer(&self.record_buf) => {
                eyre::bail!(
                    "record length {record_len} runs past the end of the recording: \
                     the length prefix is corrupt"
                )
            }
            Ok(_) => return Ok(false),
            Err(e) => return Err(e).wrap_err("failed to read record"),
        }

        Ok(true)
    }
}

/// Parse a record body into its `(node_id, output_id, timestamp_offset_nanos,
/// payload)` fields: the ids **borrowed** from `record_buf`, the payload as its
/// byte range there. Callers copy out only the fields they keep —
/// [`RecordingReader::next_entry_for_node`] compares the borrowed node id and
/// skips a foreign record without allocating anything.
/// Every length field is bounds-checked via [`read_array`] / [`read_slice`], so
/// a corrupt or crafted record fails gracefully rather than panicking.
fn parse_record(record_buf: &[u8]) -> eyre::Result<(&str, &str, u64, Range<usize>)> {
    let mut pos = 0;

    let node_id_len = u16::from_le_bytes(read_array(record_buf, &mut pos)?) as usize;
    let node_id = std::str::from_utf8(read_slice(record_buf, &mut pos, node_id_len)?)
        .wrap_err("invalid node_id utf8")?;

    let output_id_len = u16::from_le_bytes(read_array(record_buf, &mut pos)?) as usize;
    let output_id = std::str::from_utf8(read_slice(record_buf, &mut pos, output_id_len)?)
        .wrap_err("invalid output_id utf8")?;

    let timestamp_offset_nanos = u64::from_le_bytes(read_array(record_buf, &mut pos)?);
    let event_bytes_len = u32::from_le_bytes(read_array(record_buf, &mut pos)?) as usize;
    let payload_start = pos;
    read_slice(record_buf, &mut pos, event_bytes_len)?;

    // The fields fully determine the body length, so a length prefix that
    // claims more is corrupt. Accepting it would swallow the start of the
    // records that follow as unread trailing bytes, dropping them silently.
    if pos != record_buf.len() {
        eyre::bail!(
            "record length {} disagrees with its fields ({pos} bytes)",
            record_buf.len()
        );
    }

    Ok((
        node_id,
        output_id,
        timestamp_offset_nanos,
        payload_start..pos,
    ))
}

/// Whether `bytes` ends in a whole footer as written by
/// [`RecordingWriter::finish`]: the magic followed by the two totals.
fn ends_with_footer(bytes: &[u8]) -> bool {
    bytes
        .len()
        .checked_sub(FOOTER_LEN)
        .is_some_and(|start| bytes[start..].starts_with(FOOTER_MAGIC))
}

fn read_array<const N: usize>(buf: &[u8], pos: &mut usize) -> eyre::Result<[u8; N]> {
    if *pos + N > buf.len() {
        eyre::bail!("buffer too short at offset {pos}");
    }
    let mut arr = [0u8; N];
    arr.copy_from_slice(&buf[*pos..*pos + N]);
    *pos += N;
    Ok(arr)
}

/// Borrow `len` bytes from `buf` at `*pos`, advancing `*pos`. Returns `Err`
/// (never panics) when a decoded length field claims more bytes than the
/// record actually holds -- corrupt/crafted records must fail gracefully, not
/// out-of-bounds slice (`checked_add` also guards against `pos + len` wrapping).
fn read_slice<'a>(buf: &'a [u8], pos: &mut usize, len: usize) -> eyre::Result<&'a [u8]> {
    let end = pos
        .checked_add(len)
        .ok_or_else(|| eyre::eyre!("length {len} at offset {pos} overflows"))?;
    if end > buf.len() {
        eyre::bail!(
            "buffer too short at offset {pos}: need {len} bytes, have {}",
            buf.len() - *pos
        );
    }
    let slice = &buf[*pos..end];
    *pos = end;
    Ok(slice)
}

fn write_header<W: Write>(w: &mut W, header: &RecordingHeader) -> eyre::Result<()> {
    if header.descriptor_yaml.len() > MAX_RECORD_BYTES {
        eyre::bail!(
            "descriptor YAML too large to write: {} bytes (max {MAX_RECORD_BYTES})",
            header.descriptor_yaml.len()
        );
    }
    w.write_all(MAGIC)?;
    w.write_all(&header.version.to_le_bytes())?;
    w.write_all(&header.start_nanos.to_le_bytes())?;
    w.write_all(header.dataflow_id.as_bytes())?;
    w.write_all(&(header.descriptor_yaml.len() as u32).to_le_bytes())?;
    w.write_all(&header.descriptor_yaml)?;
    Ok(())
}

fn read_header<R: Read>(r: &mut R) -> eyre::Result<RecordingHeader> {
    let mut magic = [0u8; 8];
    r.read_exact(&mut magic)
        .wrap_err("failed to read magic bytes")?;
    if &magic != MAGIC {
        eyre::bail!("not an dora recording file (invalid magic)");
    }

    let mut version_buf = [0u8; 2];
    r.read_exact(&mut version_buf)?;
    let version = u16::from_le_bytes(version_buf);
    if version > FORMAT_VERSION {
        eyre::bail!(
            "unsupported recording format version {version} (max supported: {FORMAT_VERSION})"
        );
    }
    if version < MIN_SUPPORTED_FORMAT_VERSION {
        eyre::bail!(
            "recording format version {version} is no longer supported (min supported: \
             {MIN_SUPPORTED_FORMAT_VERSION}); it was written by a dora release that encoded \
             events with bincode. Re-record with this version of dora."
        );
    }

    let mut nanos_buf = [0u8; 8];
    r.read_exact(&mut nanos_buf)?;
    let start_nanos = u64::from_le_bytes(nanos_buf);

    let mut uuid_buf = [0u8; 16];
    r.read_exact(&mut uuid_buf)?;
    let dataflow_id = Uuid::from_bytes(uuid_buf);

    let mut yaml_len_buf = [0u8; 4];
    r.read_exact(&mut yaml_len_buf)?;
    let yaml_len = u32::from_le_bytes(yaml_len_buf) as usize;
    if yaml_len > MAX_RECORD_BYTES {
        eyre::bail!("descriptor YAML too large: {yaml_len} bytes (max {MAX_RECORD_BYTES})");
    }

    let mut descriptor_yaml = vec![0u8; yaml_len];
    r.read_exact(&mut descriptor_yaml)?;

    Ok(RecordingHeader {
        version,
        start_nanos,
        dataflow_id,
        descriptor_yaml,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_header() -> RecordingHeader {
        RecordingHeader {
            version: FORMAT_VERSION,
            start_nanos: 1_000_000_000,
            dataflow_id: Uuid::nil(),
            descriptor_yaml: b"nodes: []".to_vec(),
        }
    }

    fn sample_entry(node: &str, output: &str, offset: u64, data: &[u8]) -> RecordEntry {
        RecordEntry {
            node_id: node.to_string(),
            output_id: output.to_string(),
            timestamp_offset_nanos: offset,
            event_bytes: data.to_vec(),
        }
    }

    #[test]
    fn header_roundtrip() {
        let header = sample_header();
        let mut buf = Vec::new();
        write_header(&mut buf, &header).unwrap();

        let mut cursor = std::io::Cursor::new(&buf);
        let read_back = read_header(&mut cursor).unwrap();
        assert_eq!(header, read_back);
    }

    /// A recorder killed before its first record must still leave a readable
    /// recording: the header has to reach the sink when the writer is created,
    /// not when the first record (or the drop) flushes the buffer.
    #[test]
    fn header_reaches_the_sink_before_any_record() {
        use std::cell::RefCell;
        use std::rc::Rc;

        #[derive(Clone, Default)]
        struct Sink(Rc<RefCell<Vec<u8>>>);
        impl Write for Sink {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                self.0.borrow_mut().extend_from_slice(buf);
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let sink = Sink::default();
        let header = sample_header();
        // Kept alive (not dropped) so `BufWriter`'s flush-on-drop cannot hide
        // a missing flush, as it would after a SIGKILL.
        let _writer = RecordingWriter::new(sink.clone(), &header).unwrap();

        let bytes = sink.0.borrow().clone();
        let mut reader = RecordingReader::open(std::io::Cursor::new(bytes)).unwrap();
        assert_eq!(reader.header(), &header);
        assert_eq!(reader.next_entry().unwrap(), None);
        assert!(
            !reader.reached_footer(),
            "an unfinished recording has no footer"
        );
    }

    /// A v1 `.drec` holds bincode-encoded `event_bytes`, which this build
    /// cannot decode. The container framing is identical, so nothing downstream
    /// would notice until every entry failed to deserialize and got skipped as
    /// "corrupt" — the reader must reject the file up front and say why.
    #[test]
    fn pre_postcard_recordings_are_rejected_with_a_version_error() {
        let mut buf = Vec::new();
        write_header(
            &mut buf,
            &RecordingHeader {
                version: 1,
                ..sample_header()
            },
        )
        .unwrap();

        let err = read_header(&mut std::io::Cursor::new(&buf))
            .expect_err("a bincode-era recording must be rejected");
        let msg = format!("{err:#}");
        assert!(
            msg.contains("no longer supported"),
            "error must name the version problem, got: {msg}"
        );
    }

    #[test]
    fn single_record_roundtrip() {
        let header = sample_header();
        let entry = sample_entry("sensor", "image", 42, b"hello world");

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        writer.write_entry(&entry).unwrap();
        let footer = writer.finish().unwrap();

        assert_eq!(footer.total_messages, 1);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        assert_eq!(reader.header(), &header);

        let read_entry = reader.next_entry().unwrap().unwrap();
        assert_eq!(entry, read_entry);

        assert!(reader.next_entry().unwrap().is_none());
    }

    #[test]
    fn multi_record_with_footer() {
        let header = sample_header();
        let entries = vec![
            sample_entry("cam", "frame", 0, b"\x01\x02\x03"),
            sample_entry("lidar", "points", 100_000, b"\x04\x05"),
            sample_entry("cam", "frame", 200_000, b"\x06"),
        ];

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        let footer = writer.finish().unwrap();
        assert_eq!(footer.total_messages, 3);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        for expected in &entries {
            let actual = reader.next_entry().unwrap().unwrap();
            assert_eq!(expected, &actual);
        }
        assert!(!reader.reached_footer());
        assert!(reader.next_entry().unwrap().is_none());
        assert!(reader.reached_footer());
    }

    #[test]
    fn truncated_file_no_footer() {
        let header = sample_header();
        let entry = sample_entry("node1", "out1", 10, b"data");

        let buf = {
            let mut buf = Vec::new();
            let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
            writer.write_entry(&entry).unwrap();
            // Don't call finish() -- simulates Ctrl-C
            drop(writer);
            buf
        };

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let read_entry = reader.next_entry().unwrap().unwrap();
        assert_eq!(entry, read_entry);
        // Should gracefully return None at EOF
        assert!(reader.next_entry().unwrap().is_none());
        assert!(!reader.reached_footer());
    }

    /// A crash can flush a record's length prefix but only part of its body.
    /// Replay must return every fully-written record and then stop gracefully
    /// at the torn tail, rather than failing the whole replay with an error.
    #[test]
    fn truncated_record_body_stops_gracefully() {
        let header = sample_header();
        let entry = sample_entry("node1", "out1", 10, b"data");

        let mut buf = Vec::new();
        {
            let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
            writer.write_entry(&entry).unwrap();
            writer.flush().unwrap();
        }
        // Append a second record's length prefix but only part of its body,
        // simulating a crash mid-write after the prefix was flushed.
        buf.extend_from_slice(&64u32.to_le_bytes());
        buf.extend_from_slice(&[0u8; 10]);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        // The first, complete record still replays.
        assert_eq!(entry, reader.next_entry().unwrap().unwrap());
        // The torn trailing record is discarded gracefully (no error).
        assert!(reader.next_entry().unwrap().is_none());
        assert!(!reader.reached_footer());
    }

    /// An I/O error while reading the footer surfaces as an error instead of
    /// being reported as a recording that merely lacks its footer.
    #[test]
    fn footer_read_error_is_not_swallowed() {
        /// Fails every read, standing in for `EIO` from failing storage.
        struct AlwaysErr;
        impl std::io::Read for AlwaysErr {
            fn read(&mut self, _: &mut [u8]) -> std::io::Result<usize> {
                Err(std::io::Error::other("disk on fire"))
            }
        }

        let header = sample_header();
        let mut finished = Vec::new();
        let mut writer = RecordingWriter::new(&mut finished, &header).unwrap();
        writer
            .write_entry(&sample_entry("node1", "out1", 10, b"data"))
            .unwrap();
        writer.finish().unwrap();
        // Everything up to and including the 4-byte footer prefix reads fine;
        // the rest of the footer hits an I/O error.
        let footer_start = finished.len() - FOOTER_LEN;
        let input = std::io::Read::chain(&finished[..footer_start + 4], AlwaysErr);
        let mut reader = RecordingReader::open(input).unwrap();
        assert!(reader.next_entry().unwrap().is_some());
        let err = reader.next_entry().unwrap_err();
        assert!(
            format!("{err:?}").contains("disk on fire"),
            "unexpected error: {err:?}"
        );
        assert!(!reader.reached_footer());
    }

    /// Only a whole footer counts as reached: not a torn one, and not bytes
    /// that merely start with the footer magic.
    #[test]
    fn only_a_whole_footer_is_reached() {
        let header = sample_header();
        let mut finished = Vec::new();
        let mut writer = RecordingWriter::new(&mut finished, &header).unwrap();
        writer
            .write_entry(&sample_entry("node1", "out1", 10, b"data"))
            .unwrap();
        writer.finish().unwrap();
        let footer_start = finished.len() - FOOTER_LEN;

        let reached = |bytes: &[u8]| {
            let mut reader = RecordingReader::open(std::io::Cursor::new(bytes)).unwrap();
            assert!(reader.next_entry().unwrap().is_some());
            assert!(reader.next_entry().unwrap().is_none());
            reader.reached_footer()
        };
        assert!(reached(&finished));
        // Torn after the first 4 bytes of the magic, and after the magic.
        assert!(!reached(&finished[..footer_start + 4]));
        assert!(!reached(&finished[..footer_start + FOOTER_MAGIC.len()]));
        // Starts like the footer, but the rest of the magic is wrong.
        let mut garbage = finished.clone();
        garbage[footer_start + 4] = b'X';
        assert!(!reached(&garbage));
        // Torn inside the totals.
        assert!(!reached(&finished[..finished.len() - 1]));
    }

    /// A crafted `node_id_len` larger than the record buffer must return `Err`,
    /// not panic on an out-of-bounds slice. Reachable from a user-supplied
    /// `DORA_REPLAY_FILE` (dora-rs/dora#2027).
    #[test]
    fn corrupt_node_id_len_returns_err_not_panic() {
        let header = sample_header();
        let mut buf = Vec::new();
        write_header(&mut buf, &header).unwrap();
        // Record body claims node_id_len = 100 but only the 2 length bytes follow.
        let body: &[u8] = &100u16.to_le_bytes();
        buf.extend_from_slice(&(body.len() as u32).to_le_bytes());
        buf.extend_from_slice(body);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let result = reader.next_entry();
        assert!(
            result.is_err(),
            "corrupt node_id_len must return Err, got: {result:?}"
        );
    }

    /// Same guarantee for a crafted `event_bytes_len` (a `u32`, so it can claim
    /// far more than the buffer holds).
    #[test]
    fn corrupt_event_bytes_len_returns_err_not_panic() {
        let header = sample_header();
        let mut buf = Vec::new();
        write_header(&mut buf, &header).unwrap();
        // Valid empty node_id + output_id + timestamp, then a huge event_bytes_len
        // with no payload following it.
        let mut body = Vec::new();
        body.extend_from_slice(&0u16.to_le_bytes()); // node_id_len
        body.extend_from_slice(&0u16.to_le_bytes()); // output_id_len
        body.extend_from_slice(&0u64.to_le_bytes()); // timestamp
        body.extend_from_slice(&u32::MAX.to_le_bytes()); // event_bytes_len
        buf.extend_from_slice(&(body.len() as u32).to_le_bytes());
        buf.extend_from_slice(&body);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let result = reader.next_entry();
        assert!(
            result.is_err(),
            "corrupt event_bytes_len must return Err, got: {result:?}"
        );
    }

    /// A length prefix larger than its record's fields must return `Err`, not
    /// read on into the next record and silently drop it as trailing bytes.
    #[test]
    fn overlong_record_len_returns_err_not_dropped_records() {
        let header = sample_header();
        let entries = [
            sample_entry("n", "o", 0, b"first"),
            sample_entry("n", "o", 1, b"second"),
            sample_entry("n", "o", 2, b"third"),
        ];
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        // Stretch the first record's prefix to cover the whole second record.
        let mut header_bytes = Vec::new();
        write_header(&mut header_bytes, &header).unwrap();
        let prefix = header_bytes.len();
        let stretched = (entries[0].encoded_len() + 4 + entries[1].encoded_len()) as u32;
        buf[prefix..prefix + 4].copy_from_slice(&stretched.to_le_bytes());

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let result = reader.next_entry();
        assert!(
            result.is_err(),
            "overlong record length must return Err, got: {result:?}"
        );
    }

    /// A corrupt length prefix in a finished recording that points past the
    /// end of the file must return `Err`. Its short body ends in the footer
    /// `finish` wrote, so it is not a torn tail from a crash, and stopping
    /// there as if it were would drop every later record without a word.
    #[test]
    fn record_len_past_the_footer_returns_err_not_dropped_records() {
        let header = sample_header();
        let entries: Vec<_> = (0..100)
            .map(|i| sample_entry("n", "o", i, b"payload"))
            .collect();
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        // Overwrite the second record's prefix with a length under the cap
        // but past the end of the file.
        let mut header_bytes = Vec::new();
        write_header(&mut header_bytes, &header).unwrap();
        let second = header_bytes.len() + 4 + entries[0].encoded_len();
        buf[second..second + 4].copy_from_slice(&(1u32 << 20).to_le_bytes());

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        assert_eq!(entries[0], reader.next_entry().unwrap().unwrap());
        let result = reader.next_entry();
        assert!(
            result.is_err(),
            "a record length past the footer must return Err, got: {result:?}"
        );
    }

    #[test]
    fn raw_bytes_survive_roundtrip() {
        let header = sample_header();
        // Binary payload with all byte values
        let raw: Vec<u8> = (0..=255).collect();
        let entry = sample_entry("node", "output", 0, &raw);

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        writer.write_entry(&entry).unwrap();
        writer.finish().unwrap();

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let read = reader.next_entry().unwrap().unwrap();
        assert_eq!(raw, read.event_bytes);
    }

    #[test]
    fn invalid_magic_rejected() {
        let buf = b"NOT_DORA_RECORDING";
        let result = RecordingReader::open(std::io::Cursor::new(buf));
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(msg.contains("invalid magic"), "got: {msg}");
    }

    #[test]
    fn empty_descriptor_yaml() {
        let header = RecordingHeader {
            version: FORMAT_VERSION,
            start_nanos: 0,
            dataflow_id: Uuid::nil(),
            descriptor_yaml: vec![],
        };
        let buf = {
            let mut buf = Vec::new();
            let writer = RecordingWriter::new(&mut buf, &header).unwrap();
            writer.finish().unwrap();
            buf
        };

        let reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        assert!(reader.header().descriptor_yaml.is_empty());
    }

    #[test]
    fn writer_rejects_oversized_record() {
        let header = sample_header();
        let big_entry = sample_entry("n", "o", 0, &vec![0u8; MAX_RECORD_BYTES + 1]);
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        let err = writer.write_entry(&big_entry).unwrap_err();
        assert!(
            err.to_string().contains("too large"),
            "expected 'too large' error, got: {err}"
        );
    }

    #[test]
    fn write_entry_skip_oversized_skips_and_keeps_writing() {
        let header = sample_header();
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();

        // A normal entry is written and reported as such.
        let small = sample_entry("n", "o", 0, b"hello");
        assert_eq!(writer.write_entry_skip_oversized(&small).unwrap(), None);

        // An oversized entry is skipped (not written), returning its length,
        // and the writer stays usable.
        let big = sample_entry("n", "o", 1, &vec![0u8; MAX_RECORD_BYTES + 1]);
        assert_eq!(
            writer.write_entry_skip_oversized(&big).unwrap(),
            Some(big.encoded_len())
        );

        // A second normal entry still writes after the skip.
        let small2 = sample_entry("n", "o", 2, b"world");
        assert_eq!(writer.write_entry_skip_oversized(&small2).unwrap(), None);

        let footer = writer.finish().unwrap();
        assert_eq!(
            footer.total_messages, 2,
            "the oversized entry is not counted"
        );

        // The recording reads back with exactly the two small entries.
        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let first = reader.next_entry().unwrap().unwrap();
        assert_eq!(first.event_bytes, b"hello");
        let second = reader.next_entry().unwrap().unwrap();
        assert_eq!(second.event_bytes, b"world");
        assert!(reader.next_entry().unwrap().is_none());
    }

    #[test]
    fn encoded_len_matches_written_record_body() {
        // `encoded_len` must equal the record-body length the writer stamps into
        // the 4-byte length prefix, so the pre-write size check is exact.
        let header = sample_header();
        let entry = sample_entry("node", "output", 7, b"payload-bytes");
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        writer.write_entry(&entry).unwrap();
        writer.finish().unwrap();

        // The record-body length prefix sits right after the header.
        let header_len = {
            let mut cursor = std::io::Cursor::new(&buf);
            read_header(&mut cursor).unwrap();
            cursor.position() as usize
        };
        let stamped =
            u32::from_le_bytes(buf[header_len..header_len + 4].try_into().unwrap()) as usize;
        assert_eq!(stamped, entry.encoded_len());
    }

    #[test]
    fn writer_rejects_oversized_descriptor_yaml() {
        let header = RecordingHeader {
            version: FORMAT_VERSION,
            start_nanos: 0,
            dataflow_id: Uuid::nil(),
            descriptor_yaml: vec![0u8; MAX_RECORD_BYTES + 1],
        };
        let mut buf = Vec::new();
        let result = RecordingWriter::new(&mut buf, &header);
        assert!(result.is_err());
        let err = result.err().unwrap();
        assert!(
            err.to_string().contains("too large"),
            "expected 'too large' error, got: {err}"
        );
    }

    /// `node_id` longer than `u16::MAX` bytes must return `Err`, not silently
    /// truncate the length field and write a corrupt entry.
    #[test]
    fn writer_rejects_oversized_node_id() {
        let header = sample_header();
        let long_id = "x".repeat(usize::from(u16::MAX) + 1);
        let entry = sample_entry(&long_id, "out", 0, b"data");
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        let err = writer.write_entry(&entry).unwrap_err();
        assert!(
            err.to_string().contains("node_id too long"),
            "expected 'node_id too long' error, got: {err}"
        );
    }

    /// `output_id` longer than `u16::MAX` bytes must return `Err`, not silently
    /// truncate the length field and write a corrupt entry.
    #[test]
    fn writer_rejects_oversized_output_id() {
        let header = sample_header();
        let long_id = "y".repeat(usize::from(u16::MAX) + 1);
        let entry = sample_entry("node", &long_id, 0, b"data");
        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        let err = writer.write_entry(&entry).unwrap_err();
        assert!(
            err.to_string().contains("output_id too long"),
            "expected 'output_id too long' error, got: {err}"
        );
    }

    #[test]
    fn reader_rejects_oversized_record_len() {
        // Craft a file with a valid header followed by a record_len > MAX_RECORD_BYTES.
        let header = sample_header();
        let mut buf = Vec::new();
        write_header(&mut buf, &header).unwrap();
        // Write a fake record_len that exceeds the cap.
        let fake_len: u32 = (MAX_RECORD_BYTES as u32) + 1;
        buf.extend_from_slice(&fake_len.to_le_bytes());
        buf.extend_from_slice(&vec![0u8; fake_len as usize]); // pad so read_exact doesn't fail first

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let err = reader.next_entry().unwrap_err();
        assert!(
            err.to_string().contains("too large"),
            "expected 'too large' error, got: {err}"
        );
    }

    /// `next_entry_header` yields the same ids/timing as `next_entry`, in order,
    /// without materializing the payload — the counting pass in `dora replay`
    /// relies on this.
    #[test]
    fn next_entry_header_yields_ids_without_payload() {
        let header = sample_header();
        let entries = vec![
            sample_entry("cam", "frame", 0, b"\x01\x02\x03"),
            sample_entry("lidar", "points", 100_000, b"\x04\x05"),
            sample_entry("cam", "frame", 200_000, b"\x06"),
        ];

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        for expected in &entries {
            let got = reader.next_entry_header().unwrap().unwrap();
            assert_eq!(got.node_id, expected.node_id);
            assert_eq!(got.output_id, expected.output_id);
            assert_eq!(got.timestamp_offset_nanos, expected.timestamp_offset_nanos);
        }
        assert!(reader.next_entry_header().unwrap().is_none());
    }

    /// The reader reuses one record buffer; a record shorter than the one
    /// before it must come back exactly, with none of the longer record's
    /// bytes left behind, through every read path.
    #[test]
    fn records_of_shrinking_and_growing_size_read_back_exactly() {
        let header = sample_header();
        let entries = vec![
            sample_entry("lidar", "points", 0, &[0xAA; 4096]),
            sample_entry("cam", "frame", 1, b"\x01\x02"),
            sample_entry("lidar", "points", 2, &[0xBB; 3]),
            sample_entry("cam", "frame", 3, &[0xCC; 8192]),
            sample_entry("cam", "frame", 4, b""),
        ];

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        for expected in &entries {
            assert_eq!(&reader.next_entry().unwrap().unwrap(), expected);
        }
        assert!(reader.next_entry().unwrap().is_none());

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        for expected in entries.iter().filter(|e| e.node_id == "cam") {
            assert_eq!(
                &reader.next_entry_for_node("cam").unwrap().unwrap(),
                expected
            );
        }
        assert!(reader.next_entry_for_node("cam").unwrap().is_none());
    }

    /// A filtered read still learns the offsets of the entries it skips, so a
    /// node whose own last entry comes early sees the recording's true end —
    /// the shared loop period of a `dora replay --loop`.
    #[test]
    fn last_timestamp_offset_counts_skipped_entries() {
        let header = sample_header();
        let entries = vec![
            sample_entry("cam", "frame", 0, b"\x01"),
            sample_entry("cam", "frame", 9_000_000_000, b"\x02"),
            sample_entry("lidar", "points", 10_000_000_000, b"\x03"),
        ];

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        assert_eq!(reader.last_timestamp_offset_nanos(), 0);
        while reader.next_entry_for_node("cam").unwrap().is_some() {}
        assert_eq!(reader.last_timestamp_offset_nanos(), 10_000_000_000);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        while reader.next_entry().unwrap().is_some() {}
        assert_eq!(reader.last_timestamp_offset_nanos(), 10_000_000_000);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        while reader.next_entry_header().unwrap().is_some() {}
        assert_eq!(reader.last_timestamp_offset_nanos(), 10_000_000_000);
    }

    /// `next_entry_for_node` returns only the requested node's entries, in
    /// order, with their payloads intact, and skips every other node's entries.
    #[test]
    fn next_entry_for_node_filters_by_node() {
        let header = sample_header();
        let entries = vec![
            sample_entry("cam", "frame", 0, b"\x01\x02\x03"),
            sample_entry("lidar", "points", 100_000, b"\x04\x05"),
            sample_entry("cam", "frame", 200_000, b"\x06"),
        ];

        let mut buf = Vec::new();
        let mut writer = RecordingWriter::new(&mut buf, &header).unwrap();
        for e in &entries {
            writer.write_entry(e).unwrap();
        }
        writer.finish().unwrap();

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let first = reader.next_entry_for_node("cam").unwrap().unwrap();
        assert_eq!(&first, &entries[0]);
        let second = reader.next_entry_for_node("cam").unwrap().unwrap();
        assert_eq!(&second, &entries[2]);
        // Only two `cam` entries exist; the `lidar` entry must have been skipped.
        assert!(reader.next_entry_for_node("cam").unwrap().is_none());

        // The borrowing reader yields the same entries, foreign ones included.
        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        for expected in &entries {
            let record = reader.next_record().unwrap().unwrap();
            assert_eq!(record.node_id, expected.node_id);
            assert_eq!(record.output_id, expected.output_id);
            assert_eq!(record.event_bytes, &expected.event_bytes[..]);
            assert_eq!(&record.to_owned_entry(), expected);
        }
        assert!(reader.next_record().unwrap().is_none());
        assert!(reader.reached_footer());
    }

    /// A corrupt record (a length field claiming more bytes than the record
    /// holds) must still be rejected when reached by `next_entry_for_node`,
    /// even for an entry from a node the caller is skipping — the validation
    /// is not bypassed by the filter.
    #[test]
    fn next_entry_for_node_still_rejects_corrupt_records() {
        let header = sample_header();
        let mut buf = Vec::new();
        write_header(&mut buf, &header).unwrap();

        // Hand-craft one record whose declared node_id length overruns the body.
        let node_id = b"other";
        let mut record = Vec::new();
        record.extend_from_slice(&(node_id.len() as u16 + 10).to_le_bytes()); // lie: too long
        record.extend_from_slice(node_id);
        let record_len = record.len() as u32;
        buf.extend_from_slice(&record_len.to_le_bytes());
        buf.extend_from_slice(&record);

        let mut reader = RecordingReader::open(std::io::Cursor::new(&buf)).unwrap();
        let err = reader
            .next_entry_for_node("cam")
            .expect_err("a corrupt record must be rejected, not silently skipped");
        assert!(
            err.to_string().contains("buffer too short"),
            "expected a bounds error, got: {err}"
        );
    }
}
