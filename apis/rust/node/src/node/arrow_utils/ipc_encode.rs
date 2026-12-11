//! Hand-rolled, 1-copy Arrow IPC stream encoder.
//!
//! Arrow's official [`StreamWriter`](arrow::ipc::writer::StreamWriter) always
//! stages the record-batch body in an internal `Vec` before writing it out, so
//! encoding a message through it copies the payload at least twice. This module
//! provides a *fast path* that writes the IPC flatbuffer headers and copies each
//! array buffer **directly into a caller-provided `&mut [u8]`** — exactly one
//! copy of the payload, straight into the (shared-memory) sample. For types the
//! fast path does not handle it falls back to the official writer.
//!
//! The fast-path output is a normal Arrow IPC stream and decodes through the
//! official [`StreamDecoder`](arrow::ipc::reader::StreamDecoder) — including the
//! zero-copy [`decode_arrow_ipc_zero_copy`](super::decode_arrow_ipc_zero_copy)
//! receive path — because every body buffer is placed at a 64-byte-aligned
//! offset, matching what the official writer produces with its default
//! `alignment = 64`.
//!
//! ## How the fast path stays correct with minimal slice handling
//!
//! Arrow's writer contains a lot of per-type code to *truncate* and *rebase*
//! buffers for sliced arrays. We avoid most of it with two rules:
//!  * **Require `offset() == 0` on every node** — so logical element `i` lives at
//!    physical position `i`. Any array (or child) with a non-zero offset routes
//!    to the fallback. So do offset-carrying arrays (`Binary`, `Utf8`, `List`
//!    and their `Large` variants) whose first offset is not 0, which would
//!    need their offsets rebased.
//!  * **Copy each buffer's prefix, never rewrite it.** A buffer is copied from
//!    its start up to the bytes the node's `len` elements use: `len * width`
//!    for fixed-width data, `len + 1` offsets, and values up to the last offset.
//!    Slicing an offset-carrying array keeps `offset() == 0` but leaves the
//!    parent's whole values buffer (or `List` child) attached, so without that
//!    cut every sliced send would ship the entire parent. The only generated
//!    buffer is the all-ones validity bitmap for a node with no nulls, exactly
//!    as arrow emits.
//!
//! Children are sliced before recursion to the length the parent implies:
//! `Struct` fields to the struct's `len`, a `FixedSizeList` child to
//! `len * value_size`, and a `List`/`LargeList` child to its last offset.

use std::sync::Arc;

use arrow::array::ArrayData;
use arrow::buffer::Buffer as ArrowBuffer;
use arrow::ipc::writer::{DictionaryTracker, IpcDataGenerator, IpcWriteOptions};
use arrow::ipc::{Buffer as IpcBuffer, FieldNode, MessageHeader, MetadataVersion};
use arrow_schema::{DataType, Field, Schema};
use eyre::{Context, bail, eyre};

use super::{ARROW_BUFFER_ALIGNMENT as ALIGN, IpcPayload};
use dora_arrow_convert::{DoraArray, internal::array_ref};
use dora_core::schema_once::{CONTINUATION_MARKER, PREFIX_LEN};

#[inline]
fn round_up(n: usize, align: usize) -> usize {
    debug_assert!(align.is_power_of_two());
    (n + align - 1) & !(align - 1)
}

/// Whether the fast path handles this `DataType` directly (per node — children
/// are validated by recursion). Everything else uses the official-writer
/// fallback: dictionary, any `*View`, `Union`, `Map`, run-end-encoded, etc.
fn is_fast_path_type(data_type: &DataType) -> bool {
    use DataType::*;
    matches!(
        data_type,
        Null | Boolean
            | Int8
            | Int16
            | Int32
            | Int64
            | UInt8
            | UInt16
            | UInt32
            | UInt64
            | Float16
            | Float32
            | Float64
            | Timestamp(_, _)
            | Date32
            | Date64
            | Time32(_)
            | Time64(_)
            | Duration(_)
            | Interval(_)
            | Decimal128(_, _)
            | Decimal256(_, _)
            | FixedSizeBinary(_)
            | Binary
            | LargeBinary
            | Utf8
            | LargeUtf8
            | List(_)
            | LargeList(_)
            | FixedSizeList(_, _)
            | Struct(_)
    )
}

/// One body buffer to emit: a 64-aligned body offset, its byte length, and where
/// the bytes come from.
struct Desc {
    offset: usize,
    len: usize,
    src: BufferSrc,
}

enum BufferSrc {
    /// Copy `len` bytes from this buffer starting at the given byte offset.
    Bytes(ArrowBuffer, usize),
    /// Fill `len` bytes with `0xff` (an all-valid validity bitmap).
    AllOnes,
}

#[derive(Default)]
struct Layout {
    nodes: Vec<FieldNode>,
    ipc_buffers: Vec<IpcBuffer>,
    descs: Vec<Desc>,
    body_len: usize,
}

impl Layout {
    /// Append a buffer descriptor at the current (64-aligned) offset and advance
    /// past it (padded to 64). Returns `None` if the running body size would
    /// overflow `usize` or exceed [`super::MAX_IPC_BYTES`] — such arrays route to
    /// the fallback rather than wrapping to a too-small offset.
    fn push_buffer(&mut self, off: &mut usize, len: usize, src: BufferSrc) -> Option<()> {
        // `*off` is always 64-aligned here (the invariant `push_buffer` keeps).
        let padded = len.checked_add(ALIGN - 1).map(|n| n & !(ALIGN - 1))?;
        let next = off.checked_add(padded)?;
        if next > super::MAX_IPC_BYTES {
            return None;
        }
        self.ipc_buffers
            .push(IpcBuffer::new(*off as i64, len as i64));
        self.descs.push(Desc {
            offset: *off,
            len,
            src,
        });
        *off = next;
        Some(())
    }
}

/// Walk `array` building the IPC field-node list, buffer descriptors, and body
/// length. Returns `None` if any node is not fast-path eligible (unsupported
/// type or non-zero offset), so the caller falls back to the official writer.
fn build_layout(array: &ArrayData) -> Option<Layout> {
    let mut layout = Layout::default();
    let mut off = 0usize;
    build_layout_rec(array, &mut layout, &mut off)?;
    layout.body_len = off;
    Some(layout)
}

fn build_layout_rec(array: &ArrayData, layout: &mut Layout, off: &mut usize) -> Option<()> {
    let data_type = array.data_type();
    if !is_fast_path_type(data_type) || array.offset() != 0 {
        return None;
    }

    let len = array.len();
    // NullArray reports `null_count == 0` on its `ArrayData`, but the IPC field
    // node records every element as null (matching arrow's writer).
    let null_count = if matches!(data_type, DataType::Null) {
        len
    } else {
        array.null_count()
    };
    layout
        .nodes
        .push(FieldNode::new(len as i64, null_count as i64));

    // Validity bitmap (every type except `Null` carries one in IPC V5; the
    // fast-path set excludes the other no-validity types — Union/RunEndEncoded).
    if !matches!(data_type, DataType::Null) {
        match array.nulls() {
            Some(nulls) => {
                if nulls.inner().offset() != 0 {
                    return None;
                }
                let sliced = nulls.inner().sliced();
                let bytes = sliced.len();
                layout.push_buffer(off, bytes, BufferSrc::Bytes(sliced, 0))?;
            }
            None => {
                let bytes = len.div_ceil(8);
                layout.push_buffer(off, bytes, BufferSrc::AllOnes)?;
            }
        }
    }

    // Offset-carrying types: a sliced array keeps the parent's whole values
    // buffer (or List child) and only slices its offsets buffer, so copying
    // buffers in full would ship the entire parent. Bound them by the offsets
    // instead; `last` is the number of values (bytes or child elements) the
    // array actually references.
    let offset_width = match data_type {
        DataType::Binary | DataType::Utf8 | DataType::List(_) => Some(4),
        DataType::LargeBinary | DataType::LargeUtf8 | DataType::LargeList(_) => Some(8),
        _ => None,
    };
    let mut list_values_len = None;
    if let Some(width) = offset_width {
        let (offsets, values) = match array.buffers() {
            [offsets] => (offsets, None),
            [offsets, values] => (offsets, Some(values)),
            _ => return None,
        };
        let offsets_len = len.checked_add(1)?.checked_mul(width)?;
        let first = read_offset(offsets, 0, width)?;
        let last = read_offset(offsets, len, width)?;
        // Offsets that do not start at 0 would need rebasing; leave that to
        // the official writer.
        if first != 0 {
            return None;
        }
        layout.push_buffer(off, offsets_len, BufferSrc::Bytes(offsets.clone(), 0))?;
        match values {
            Some(values) => {
                if values.len() < last {
                    return None;
                }
                layout.push_buffer(off, last, BufferSrc::Bytes(values.clone(), 0))?;
            }
            None => list_values_len = Some(last),
        }
    } else {
        // Fixed-width data buffers, capped at the bytes `len` elements occupy:
        // a child sliced to its parent's length (List/Struct/FixedSizeList
        // below) keeps its full buffer. Empty for Struct/FixedSizeList.
        let needed = match data_type {
            DataType::Boolean => Some(len.div_ceil(8)),
            DataType::FixedSizeBinary(width) => len.checked_mul(usize::try_from(*width).ok()?),
            _ => data_type.primitive_width().and_then(|w| len.checked_mul(w)),
        };
        for buffer in array.buffers() {
            let bytes = needed.map_or(buffer.len(), |n| n.min(buffer.len()));
            layout.push_buffer(off, bytes, BufferSrc::Bytes(buffer.clone(), 0))?;
        }
    }

    // Children.
    match data_type {
        DataType::FixedSizeList(_, value_size) => {
            // The child length is implied (`len * value_size`), not carried by
            // an offsets buffer, so slice it to exactly that before recursing.
            let n = len.checked_mul(*value_size as usize)?;
            let child = array.child_data().first()?;
            if child.len() < n {
                return None;
            }
            build_layout_rec(&child.slice(0, n), layout, off)?;
        }
        DataType::Struct(_) => {
            // Every struct field's IPC field node must report the struct's row
            // count. A child `ArrayData` may legally be *longer* than the struct
            // (e.g. built via the low-level builder), so slice each child to the
            // struct's `len` before recursing — otherwise the child node would
            // declare a different length and the stream would be un-decodable.
            for child in array.child_data() {
                if child.len() < len {
                    return None;
                }
                build_layout_rec(&child.slice(0, len), layout, off)?;
            }
        }
        _ => {
            // List/LargeList: the single child is the values array, bounded by
            // the offsets buffer rather than the parent's length. Slice it to
            // the last offset so a sliced list does not ship the whole child.
            for child in array.child_data() {
                let values_len = list_values_len?;
                match child.len().cmp(&values_len) {
                    std::cmp::Ordering::Less => return None,
                    // Nothing to cut: skip `slice`, which clones the child.
                    std::cmp::Ordering::Equal => build_layout_rec(child, layout, off)?,
                    std::cmp::Ordering::Greater => {
                        build_layout_rec(&child.slice(0, values_len), layout, off)?
                    }
                }
            }
        }
    }

    Some(())
}

/// Read the `index`-th entry of an offsets buffer of `width` (4 or 8) bytes per
/// entry as a `usize`. Returns `None` if it is out of bounds or negative.
fn read_offset(offsets: &ArrowBuffer, index: usize, width: usize) -> Option<usize> {
    let start = index.checked_mul(width)?;
    let bytes = offsets.as_slice().get(start..start.checked_add(width)?)?;
    let value = match width {
        4 => i64::from(i32::from_ne_bytes(bytes.try_into().ok()?)),
        8 => i64::from_ne_bytes(bytes.try_into().ok()?),
        _ => return None,
    };
    usize::try_from(value).ok()
}

/// Everything needed to write the stream, plus the exact total length.
struct Prepared {
    layout: Layout,
    schema_message: Arc<[u8]>,
    record_batch_message: Vec<u8>,
    schema_block: usize,
    record_batch_block: usize,
    total: usize,
}

fn ipc_write_options() -> eyre::Result<IpcWriteOptions> {
    IpcWriteOptions::try_new(ALIGN, false, MetadataVersion::V5)
        .map_err(|e| eyre!("failed to build Arrow IPC write options: {e}"))
}

/// Build the schema IPC message flatbuffer (one nullable field named `data`),
/// matching what `encode_arrow_ipc` / the official writer emit.
fn build_schema_message(data_type: &DataType) -> eyre::Result<Vec<u8>> {
    let schema = Schema::new(vec![Field::new("data", data_type.clone(), true)]);
    let options = ipc_write_options()?;
    let mut tracker = DictionaryTracker::new(false);
    let encoded = IpcDataGenerator {}.schema_to_bytes_with_dictionary_tracker(
        &schema,
        &mut tracker,
        &options,
    );
    Ok(encoded.ipc_message)
}

/// The schema message of a `UInt8` array, which every `UInt8` fast-path send
/// (`send_output_raw`, `send_output_bytes`, the Python buffer-protocol send)
/// emits unchanged. Built once instead of once per message.
fn uint8_schema_message() -> eyre::Result<&'static [u8]> {
    static MESSAGE: std::sync::OnceLock<Vec<u8>> = std::sync::OnceLock::new();
    if let Some(message) = MESSAGE.get() {
        return Ok(message);
    }
    let message = build_schema_message(&DataType::UInt8)?;
    Ok(MESSAGE.get_or_init(|| message))
}

/// How many distinct output types [`cached_schema_message`] remembers per
/// thread. A node typically sends a handful of types (an image and its
/// metadata, say) from one thread; a small list covers that without
/// unbounded growth.
const SCHEMA_CACHE_ENTRIES: usize = 8;

/// The schema message for `data_type`, reusing one this thread already built
/// for the same type.
///
/// An output almost always sends the same type message after message, and
/// building the schema flatbuffer (a `Schema`/`Field` allocation plus the
/// arrow IPC generator) costs on the order of a microsecond per send — more
/// than copying a small payload. When the list is full the oldest entry is
/// dropped, so a node cycling through more types than that just rebuilds as
/// before.
fn cached_schema_message(data_type: &DataType) -> eyre::Result<Arc<[u8]>> {
    thread_local! {
        static CACHE: std::cell::RefCell<Vec<(DataType, Arc<[u8]>)>> =
            const { std::cell::RefCell::new(Vec::new()) };
    }
    CACHE.with_borrow_mut(|cache| {
        if let Some((_, message)) = cache.iter().find(|(cached, _)| cached == data_type) {
            return Ok(message.clone());
        }
        let message: Arc<[u8]> = build_schema_message(data_type)?.into();
        if cache.len() == SCHEMA_CACHE_ENTRIES {
            cache.remove(0);
        }
        cache.push((data_type.clone(), message.clone()));
        Ok(message)
    })
}

/// Hand-build the RecordBatch IPC message flatbuffer (header only — no body),
/// mirroring arrow's `record_batch_to_bytes`.
fn build_record_batch_message(
    num_rows: usize,
    nodes: &[FieldNode],
    buffers: &[IpcBuffer],
    body_len: usize,
) -> Vec<u8> {
    use flatbuffers::FlatBufferBuilder;

    let mut fbb = FlatBufferBuilder::new();
    let buffers_fb = fbb.create_vector(buffers);
    let nodes_fb = fbb.create_vector(nodes);

    let record_batch = {
        let mut builder = arrow::ipc::RecordBatchBuilder::new(&mut fbb);
        builder.add_length(num_rows as i64);
        builder.add_nodes(nodes_fb);
        builder.add_buffers(buffers_fb);
        builder.finish()
    };

    let message = {
        let mut builder = arrow::ipc::MessageBuilder::new(&mut fbb);
        builder.add_version(MetadataVersion::V5);
        builder.add_header_type(MessageHeader::RecordBatch);
        builder.add_bodyLength(body_len as i64);
        builder.add_header(record_batch.as_union_value());
        builder.finish()
    };

    fbb.finish(message, None);
    fbb.finished_data().to_vec()
}

fn prepare(array: &ArrayData) -> Option<Prepared> {
    let layout = build_layout(array)?;
    let schema_message = cached_schema_message(array.data_type()).ok()?;
    let record_batch_message = build_record_batch_message(
        array.len(),
        &layout.nodes,
        &layout.ipc_buffers,
        layout.body_len,
    );
    let schema_block = round_up(PREFIX_LEN + schema_message.len(), ALIGN);
    let record_batch_block = round_up(PREFIX_LEN + record_batch_message.len(), ALIGN);
    // schema block + record-batch header block + body + end-of-stream (8 bytes).
    let total = schema_block + record_batch_block + layout.body_len + PREFIX_LEN;
    // `push_buffer` only bounds the running body length; the schema and
    // record-batch header blocks push `total` slightly higher, so a body just
    // under MAX_IPC_BYTES can still yield a stream over it. Bound the whole
    // stream here so the fast path declines (routing to the fallback encoder,
    // which bails loudly) rather than emitting a stream every receiver rejects
    // — matching the whole-stream limit the decoders enforce (#2586).
    if total > super::MAX_IPC_BYTES {
        return None;
    }
    Some(Prepared {
        layout,
        schema_message,
        record_batch_message,
        schema_block,
        record_batch_block,
        total,
    })
}

/// Exact byte length of the IPC stream [`encode_ipc_into`] would write, or
/// `None` if `array` is not fast-path eligible (use [`encode_ipc_to_vec`]).
///
/// Lets a caller size the (shared-memory) sample before encoding into it.
///
/// Sizing and encoding both call [`prepare`] internally, so a caller that does
/// `ipc_fast_path_len(a)` then `encode_ipc_into(a, dst)` builds the layout and
/// both flatbuffer headers twice. On the hot send path prefer [`PreparedIpc`],
/// which prepares once and reuses the result for both steps.
pub(crate) fn ipc_fast_path_len_data(array: &ArrayData) -> Option<usize> {
    prepare(array).map(|p| p.total)
}

/// A prepared Arrow IPC fast-path encode.
///
/// Holds the computed layout and both framed message headers so the byte
/// length ([`byte_len`](Self::byte_len)) and the encode
/// ([`encode_into`](Self::encode_into)) share the work. A separate
/// [`ipc_fast_path_len`] + [`encode_ipc_into`] pair, by contrast, runs the
/// whole layout + flatbuffer build twice — once to size the sample and once to
/// fill it. On the per-output send path that redundant work is independent of
/// payload size, so it is a real fraction of the cost for high-frequency
/// small/medium messages.
///
/// The emitted bytes are identical to [`encode_ipc_into`].
///
/// # Example
///
/// ```
/// # fn main() -> eyre::Result<()> {
/// use dora_node_api::arrow_utils::decode_arrow_ipc;
/// use dora_node_api::arrow_utils::ipc_encode::PreparedIpc;
/// use dora_node_api::{IntoArrow, into_vec};
///
/// let data = vec![1u64, 2, 3].into_arrow();
///
/// // Prepare once, size the destination from `byte_len()`, then encode into it.
/// let prepared = PreparedIpc::new(&data).expect("primitive array is fast-path eligible");
/// let mut buffer = vec![0u8; prepared.byte_len()];
/// prepared.encode_into(&mut buffer)?;
///
/// // The buffer is a self-describing IPC stream, identical to `encode_ipc_into`.
/// let decoded = decode_arrow_ipc(&buffer)?;
/// assert_eq!(into_vec::<u64>(&decoded)?, vec![1, 2, 3]);
/// # Ok(())
/// # }
/// ```
pub struct PreparedIpc(Prepared);

impl PreparedIpc {
    /// Prepare the fast-path encode for `array`, or `None` if `array` is not
    /// fast-path eligible (fall back to [`encode_ipc_to_vec`]).
    pub fn new(array: &DoraArray) -> Option<Self> {
        Self::from_data(&array_ref(array).to_data())
    }

    /// Same, for dora-internal callers that already hold an [`ArrayData`].
    pub(crate) fn from_data(array: &ArrayData) -> Option<Self> {
        prepare(array).map(Self)
    }

    /// Exact byte length of the IPC stream [`encode_into`](Self::encode_into)
    /// writes. Use it to size the (shared-memory) destination sample.
    pub fn byte_len(&self) -> usize {
        self.0.total
    }

    /// Encode the complete IPC stream into `dst`, which must be exactly
    /// [`byte_len`](Self::byte_len) bytes. Copies each array buffer once.
    pub fn encode_into(&self, dst: &mut [u8]) -> eyre::Result<()> {
        encode_prepared_into(&self.0, dst)
    }
}

/// Frame one IPC message into `dst[at..]`: continuation marker, i32-LE metadata
/// length, the flatbuffer, then zero padding so the block is 64-aligned (which
/// makes the following body — or next message — start 64-aligned). Returns the
/// block size written.
fn write_framed_message(dst: &mut [u8], at: usize, flatbuffer: &[u8]) -> usize {
    let block = round_up(PREFIX_LEN + flatbuffer.len(), ALIGN);
    let metadata_len = (block - PREFIX_LEN) as i32;
    dst[at..at + 4].copy_from_slice(&CONTINUATION_MARKER);
    dst[at + 4..at + 8].copy_from_slice(&metadata_len.to_le_bytes());
    dst[at + 8..at + 8 + flatbuffer.len()].copy_from_slice(flatbuffer);
    // Zero the trailing padding (the sample buffer may be uninitialized SHM).
    dst[at + 8 + flatbuffer.len()..at + block].fill(0);
    block
}

/// Encode `array` as a complete Arrow IPC stream directly into `dst`, copying
/// each array buffer exactly once.
///
/// `dst.len()` must equal [`ipc_fast_path_len(array)`](ipc_fast_path_len);
/// `array` must be fast-path eligible (it is when `ipc_fast_path_len` returned
/// `Some`).
pub(crate) fn encode_ipc_into_data(array: &ArrayData, dst: &mut [u8]) -> eyre::Result<()> {
    let prepared =
        prepare(array).ok_or_else(|| eyre!("array is not Arrow IPC fast-path eligible"))?;
    encode_prepared_into(&prepared, dst)
}

/// Write an already-[`prepare`]d IPC stream into `dst`. Shared by the one-shot
/// [`encode_ipc_into`] and the prepare-once [`PreparedIpc::encode_into`].
fn encode_prepared_into(prepared: &Prepared, dst: &mut [u8]) -> eyre::Result<()> {
    if dst.len() != prepared.total {
        bail!(
            "destination size {} does not match required IPC length {}",
            dst.len(),
            prepared.total
        );
    }

    let mut at = 0;
    at += write_framed_message(dst, at, &prepared.schema_message);
    debug_assert_eq!(at, prepared.schema_block);
    at += write_framed_message(dst, at, &prepared.record_batch_message);
    debug_assert_eq!(at, prepared.schema_block + prepared.record_batch_block);

    let body_start = at;
    write_body(dst, body_start, &prepared.layout);
    at = body_start + prepared.layout.body_len;

    // End-of-stream: continuation marker + zero length.
    dst[at..at + 4].copy_from_slice(&CONTINUATION_MARKER);
    dst[at + 4..at + 8].copy_from_slice(&0i32.to_le_bytes());
    debug_assert_eq!(at + PREFIX_LEN, prepared.total);

    Ok(())
}

/// Copy each body buffer to its 64-aligned offset within `dst[body_start..]`,
/// zeroing per-buffer alignment padding (the destination may be uninitialized
/// SHM). Shared by the full-stream and schema-less-batch encoders.
fn write_body(dst: &mut [u8], body_start: usize, layout: &Layout) {
    for desc in &layout.descs {
        let start = body_start + desc.offset;
        let end = start + desc.len;
        match &desc.src {
            BufferSrc::Bytes(buffer, src_off) => {
                dst[start..end].copy_from_slice(&buffer.as_slice()[*src_off..*src_off + desc.len]);
            }
            BufferSrc::AllOnes => dst[start..end].fill(0xff),
        }
        let padded_end = body_start + desc.offset + round_up(desc.len, ALIGN);
        dst[end..padded_end].fill(0);
    }
}

/// Encode the IPC **schema message** for `data_type` as a framed,
/// 64-byte-aligned block (one nullable field named `data`).
///
/// This is the schema prefix of a stream, sent once. A receiver feeds it to a
/// persistent [`StreamDecoder`](arrow::ipc::reader::StreamDecoder) to prime it,
/// then decodes a sequence of schema-less batch messages from
/// [`encode_batch_into`] against the same decoder (the W3 schema-once path).
pub fn encode_schema_message(array: &DoraArray) -> eyre::Result<Vec<u8>> {
    encode_schema_message_for(array_ref(array).data_type())
}

/// Same, for dora-internal callers that already hold an Arrow `DataType`.
pub(crate) fn encode_schema_message_for(data_type: &DataType) -> eyre::Result<Vec<u8>> {
    let schema_message = build_schema_message(data_type)?;
    let block = round_up(PREFIX_LEN + schema_message.len(), ALIGN);
    let mut dst = vec![0u8; block];
    write_framed_message(&mut dst, 0, &schema_message);
    Ok(dst)
}

/// Exact byte length of the schema-less batch message [`encode_batch_into`]
/// would write (record-batch header block + body + 8-byte end-of-stream marker,
/// **no** schema prefix), or `None` if `array` is not fast-path eligible.
pub(crate) fn batch_fast_path_len_data(array: &ArrayData) -> Option<usize> {
    let prepared = prepare(array)?;
    Some(prepared.record_batch_block + prepared.layout.body_len + PREFIX_LEN)
}

/// Encode `array` as a schema-less Arrow IPC **batch message** into `dst`:
/// the record-batch header block, the body, and a trailing 8-byte end-of-stream
/// marker (no schema prefix). Decoded by a [`StreamDecoder`] already primed with
/// the matching [`encode_schema_message`]. The trailing marker lets the decoder
/// flush a 0-row batch (empty body); a non-empty batch never reads it. `dst.len()`
/// must equal [`batch_fast_path_len(array)`](batch_fast_path_len).
pub(crate) fn encode_batch_into_data(array: &ArrayData, dst: &mut [u8]) -> eyre::Result<()> {
    let prepared =
        prepare(array).ok_or_else(|| eyre!("array is not Arrow IPC fast-path eligible"))?;
    let expected = prepared.record_batch_block + prepared.layout.body_len + PREFIX_LEN;
    if dst.len() != expected {
        bail!(
            "destination size {} does not match required batch length {expected}",
            dst.len(),
        );
    }
    let at = write_framed_message(dst, 0, &prepared.record_batch_message);
    debug_assert_eq!(at, prepared.record_batch_block);
    write_body(dst, at, &prepared.layout);
    // End-of-stream marker (continuation + zero length), matching the tail of a
    // full stream so an empty batch flushes through the persistent decoder.
    let body_end = at + prepared.layout.body_len;
    dst[body_end..body_end + 4].copy_from_slice(&CONTINUATION_MARKER);
    dst[body_end + 4..body_end + PREFIX_LEN].copy_from_slice(&0i32.to_le_bytes());
    Ok(())
}

/// Fallback encoder for any array (including non-fast-path types): produce a
/// full Arrow IPC stream `Vec` via the official writer. The caller copies this
/// into the sample, so this path costs two payload copies.
pub(crate) fn encode_ipc_to_vec_data(array: &ArrayData) -> eyre::Result<Vec<u8>> {
    super::encode_arrow_ipc_data(array).context("Arrow IPC fallback encode")
}

/// Exact byte length of the Arrow IPC stream [`encode_ipc_into`] would write
/// for `array`, or `None` if `array` is not fast-path eligible.
///
/// Sizing and encoding both build the layout internally, so a caller that does
/// `ipc_fast_path_len(a)` then `encode_ipc_into(a, dst)` does the work twice.
/// On the hot send path prefer [`PreparedIpc`], which prepares once.
pub fn ipc_fast_path_len(array: &DoraArray) -> Option<usize> {
    ipc_fast_path_len_data(&array_ref(array).to_data())
}

/// Encode `array` as a complete Arrow IPC stream directly into `dst`, copying
/// each array buffer exactly once.
///
/// `dst.len()` must equal [`ipc_fast_path_len(array)`](ipc_fast_path_len);
/// `array` must be fast-path eligible (it is when `ipc_fast_path_len` returned
/// `Some`).
pub fn encode_ipc_into(array: &DoraArray, dst: &mut [u8]) -> eyre::Result<()> {
    encode_ipc_into_data(&array_ref(array).to_data(), dst)
}

/// Exact byte length of the schema-less batch message [`encode_batch_into`]
/// would write, or `None` if `array` is not fast-path eligible.
pub fn batch_fast_path_len(array: &DoraArray) -> Option<usize> {
    batch_fast_path_len_data(&array_ref(array).to_data())
}

/// Encode `array` as a schema-less Arrow IPC **batch message** into `dst`.
/// `dst.len()` must equal [`batch_fast_path_len(array)`](batch_fast_path_len).
pub fn encode_batch_into(array: &DoraArray, dst: &mut [u8]) -> eyre::Result<()> {
    encode_batch_into_data(&array_ref(array).to_data(), dst)
}

/// Fallback encoder for any array (including non-fast-path types): produce a
/// full Arrow IPC stream `Vec` via the official writer. The caller copies this
/// into the sample, so this path costs two payload copies.
pub fn encode_ipc_to_vec(array: &DoraArray) -> eyre::Result<Vec<u8>> {
    encode_ipc_to_vec_data(&array_ref(array).to_data())
}

/// IPC layout of a `UInt8` array of `data_len` elements (no nulls): the byte
/// offsets and message blocks, computed directly without materializing the
/// data buffer (so it is cheap for a large image/tensor).
struct Uint8Layout {
    schema_message: &'static [u8],
    record_batch_message: Vec<u8>,
    validity_len: usize,
    validity_padded: usize,
    body_len: usize,
    total: usize,
    data_offset: usize,
}

fn uint8_layout(data_len: usize) -> eyre::Result<Uint8Layout> {
    // Cheap pre-filter: the emitted stream is always >= `data_len`, so anything
    // over the limit is rejected below regardless, and bounding `data_len` here
    // keeps the round_up/add arithmetic that computes `total` well within
    // `usize` range.
    if data_len > super::MAX_IPC_BYTES {
        bail!(
            "UInt8 payload too large: {data_len} bytes (max {})",
            super::MAX_IPC_BYTES
        );
    }
    let validity_len = data_len.div_ceil(8);
    let validity_padded = round_up(validity_len, ALIGN);
    let body_len = validity_padded + round_up(data_len, ALIGN);
    // Matches what `encode_ipc_into` emits for a no-null UInt8Array: one field
    // node, then [validity all-ones | data].
    let nodes = [FieldNode::new(data_len as i64, 0)];
    let buffers = [
        IpcBuffer::new(0, validity_len as i64),
        IpcBuffer::new(validity_padded as i64, data_len as i64),
    ];
    let record_batch_message = build_record_batch_message(data_len, &nodes, &buffers, body_len);
    let schema_message = uint8_schema_message()?;
    let schema_block = round_up(PREFIX_LEN + schema_message.len(), ALIGN);
    let record_batch_block = round_up(PREFIX_LEN + record_batch_message.len(), ALIGN);
    let total = schema_block + record_batch_block + body_len + PREFIX_LEN;
    // Bound the *resulting stream* rather than just `data_len`: the emitted IPC
    // stream is ~1.125x larger (validity bitmap, 64-byte alignment padding,
    // schema + record-batch message blocks). Every receiver guards the whole
    // stream against MAX_IPC_BYTES, so a band of `data_len` just under the limit
    // would otherwise encode and send here yet be rejected — silently dropped on
    // the zenoh path — by every receiver. Reject at the producer instead (#2586).
    if total > super::MAX_IPC_BYTES {
        bail!(
            "UInt8 payload too large: {data_len} bytes encodes to a {total}-byte \
             Arrow IPC stream (max {})",
            super::MAX_IPC_BYTES
        );
    }
    let data_offset = schema_block + record_batch_block + validity_padded;
    Ok(Uint8Layout {
        schema_message,
        record_batch_message,
        validity_len,
        validity_padded,
        body_len,
        total,
        data_offset,
    })
}

/// Total IPC stream length for a no-null `UInt8` array of `data_len` elements.
/// Lets a caller size the sample before constructing the message in place via
/// [`encode_uint8_ipc_header`].
///
/// Both this and [`encode_uint8_ipc_header`] call `uint8_layout` (which builds
/// two flatbuffer headers) internally; a caller that does both prefers
/// [`PreparedUint8Ipc`], which computes the layout once.
pub fn uint8_ipc_len(data_len: usize) -> eyre::Result<usize> {
    Ok(uint8_layout(data_len)?.total)
}

/// A prepared no-null `UInt8` IPC fast-path encode.
///
/// The `UInt8` construct-in-place path (used by `send_output_raw` and the
/// Python buffer-protocol send) sizes the sample from the layout and then
/// writes the header into it. Both steps need `uint8_layout`, which builds
/// the schema + record-batch flatbuffer headers. This handle computes the
/// layout once and reuses it for both, instead of the double build a separate
/// [`uint8_ipc_len`] + [`encode_uint8_ipc_header`] pair incurs.
pub struct PreparedUint8Ipc {
    layout: Uint8Layout,
    data_len: usize,
}

impl PreparedUint8Ipc {
    /// Prepare the header for a no-null `UInt8` array of `data_len` elements.
    /// Fails if the resulting stream would exceed the IPC size limit.
    pub fn new(data_len: usize) -> eyre::Result<Self> {
        Ok(Self {
            layout: uint8_layout(data_len)?,
            data_len,
        })
    }

    /// Total IPC stream length. Use it to size the destination sample.
    pub fn byte_len(&self) -> usize {
        self.layout.total
    }

    /// Write the IPC header into `dst` (which must be exactly
    /// [`byte_len`](Self::byte_len) bytes) and return the offset at which the
    /// caller must write the `data_len` data bytes. Same contract as
    /// [`encode_uint8_ipc_header`].
    pub fn encode_header_into(&self, dst: &mut [u8]) -> eyre::Result<usize> {
        encode_uint8_prepared_into(&self.layout, self.data_len, dst)
    }
}

/// Write a complete no-null `UInt8` IPC stream into `dst` **except the data
/// region**, and return the byte offset at which the caller must write the
/// `data_len` data bytes (the buffer-protocol "construct in place" path).
///
/// `dst.len()` must equal [`uint8_ipc_len(data_len)`](uint8_ipc_len). After the
/// caller fills `dst[offset..offset + data_len]`, `dst` is a valid IPC stream
/// that decodes to the user's bytes as a `UInt8Array` — with zero payload
/// copies.
pub fn encode_uint8_ipc_header(dst: &mut [u8], data_len: usize) -> eyre::Result<usize> {
    let layout = uint8_layout(data_len)?;
    encode_uint8_prepared_into(&layout, data_len, dst)
}

/// Write an already-[`uint8_layout`]-computed `UInt8` IPC header into `dst`.
/// Shared by the one-shot [`encode_uint8_ipc_header`] and the prepare-once
/// [`PreparedUint8Ipc::encode_header_into`].
fn encode_uint8_prepared_into(
    layout: &Uint8Layout,
    data_len: usize,
    dst: &mut [u8],
) -> eyre::Result<usize> {
    if dst.len() != layout.total {
        bail!(
            "destination size {} does not match required UInt8 IPC length {}",
            dst.len(),
            layout.total
        );
    }
    let mut at = 0;
    at += write_framed_message(dst, at, layout.schema_message);
    at += write_framed_message(dst, at, &layout.record_batch_message);
    let body_start = at;

    // Validity: all-ones bitmap, then padding to the data buffer.
    dst[body_start..body_start + layout.validity_len].fill(0xff);
    dst[body_start + layout.validity_len..body_start + layout.validity_padded].fill(0);

    // The data region [data_offset .. data_offset + data_len] is left for the
    // caller. Zero only its trailing alignment padding.
    let data_end = layout.data_offset + data_len;
    let body_end = body_start + layout.body_len;
    dst[data_end..body_end].fill(0);

    // End-of-stream marker.
    dst[body_end..body_end + 4].copy_from_slice(&CONTINUATION_MARKER);
    dst[body_end + 4..body_end + 8].copy_from_slice(&0i32.to_le_bytes());
    debug_assert_eq!(body_end + PREFIX_LEN, layout.total);

    Ok(layout.data_offset)
}

/// Length of the leading schema-message block of a full IPC stream produced by
/// [`encode_ipc_into`] (so a receiver can split it into the schema prefix and
/// the record-batch+body), or `None` if `stream` is not a framed IPC message.
pub fn schema_block_len(stream: &[u8]) -> Option<usize> {
    dora_core::schema_once::schema_block_len(stream)
}

/// Schema identity of a full IPC stream: the FNV-1a hash of its leading schema
/// block, plus the block itself. This pairing IS the schema-once wire contract
/// — the producer (`publish_schema_once`), the node receive path (in-band
/// priming), and the daemon's `dora topic` rebuild all derive the hash from
/// exactly these bytes, through the one implementation in
/// `dora_core::schema_once`; independent re-derivations could drift and
/// silently break batch↔schema matching.
pub fn schema_block_and_hash(stream: &[u8]) -> Option<(u64, &[u8])> {
    dora_core::schema_once::schema_block_and_hash(stream)
}

/// Given a full IPC stream, return the schema-less record-batch slice —
/// everything after the schema block, **including** the trailing 8-byte
/// end-of-stream marker. The marker is what lets the receiver's persistent
/// decoder flush a 0-row batch (whose body is empty); a non-empty batch never
/// reads it. `None` if `stream` is malformed. See `decode_one_batch`.
pub fn batch_slice(stream: &[u8]) -> Option<&[u8]> {
    let block = schema_block_len(stream)?;
    // The stream is [schema block][record-batch block][body][EOS(8)]; keep
    // everything from the record-batch block onward.
    (stream.len() >= block + PREFIX_LEN).then(|| &stream[block..])
}

/// Maximum number of distinct schemas an [`InputDecoder`] retains for local
/// re-priming. Bounds the memory a misbehaving producer (rotating through many
/// schemas on one output) can pin in a receiver; beyond it the oldest schema is
/// evicted and its batches drop until it is re-installed.
const MAX_RETAINED_SCHEMAS: usize = 8;

/// Per-input receive state for the schema-once zenoh path: one persistent
/// [`StreamDecoder`](arrow::ipc::reader::StreamDecoder) primed from the schema
/// published on the output's `@schema` subtopic (or in-band, from the schema
/// block of a full self-describing stream on the data topic), then reused to
/// decode the schema-less batch messages that flow on the data topic.
pub struct InputDecoder {
    /// Live decoder, primed with the schema for [`schema_hash`](Self::schema_hash).
    decoder: arrow::ipc::reader::StreamDecoder,
    /// Hash of the schema the live `decoder` is currently primed with.
    schema_hash: Option<u64>,
    /// The framed schema messages installed via [`set_schema`](Self::set_schema),
    /// keyed by hash (most-recent last, bounded by [`MAX_RETAINED_SCHEMAS`]).
    /// Retained so the decoder can be re-primed locally (no network round-trip)
    /// after a failed batch decode soft-resets the live decoder, or when batches
    /// reference a schema seen earlier (e.g. after in-band priming from a
    /// different schema's full stream re-primed the live decoder in between).
    schemas: Vec<(u64, ArrowBuffer)>,
}

impl Default for InputDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl InputDecoder {
    /// Create an unprimed decoder. It decodes nothing until a schema is
    /// installed via [`set_schema`](Self::set_schema) (delivered from the output's
    /// `@schema` subtopic).
    pub fn new() -> Self {
        Self {
            decoder: arrow::ipc::reader::StreamDecoder::new(),
            schema_hash: None,
            schemas: Vec::new(),
        }
    }

    /// Forget all state — the primed decoder AND the retained schemas. The next
    /// schema message must re-establish priming. Used on producer restart and
    /// for lock-poison recovery.
    pub fn reset(&mut self) {
        self.decoder = arrow::ipc::reader::StreamDecoder::new();
        self.schema_hash = None;
        self.schemas.clear();
    }

    /// Whether a schema with this hash is already available — live or retained.
    /// The in-band priming path skips the schema-block copy and the eager
    /// re-prime for known schemas; [`decode_batch`](Self::decode_batch)
    /// re-primes lazily from the retained set when a batch actually needs one,
    /// so eagerly re-priming a retained schema would only churn the live
    /// decoder (e.g. a large full-stream message of schema B clobbering the
    /// live prime of schema A between A's schema-less batches).
    pub fn knows_schema(&self, hash: u64) -> bool {
        self.schema_hash == Some(hash) || self.schemas.iter().any(|(h, _)| *h == hash)
    }

    /// The schema bytes retained for `hash`, if any.
    #[cfg(test)]
    pub(crate) fn retained_schema(&self, hash: u64) -> Option<&ArrowBuffer> {
        self.schemas
            .iter()
            .find_map(|(h, schema)| (*h == hash).then_some(schema))
    }

    /// Install the schema for `hash` from a framed IPC **schema message** (the
    /// payload published on the `@schema` subtopic, or the schema block of a
    /// full stream received in-band): prime a fresh decoder with it and retain
    /// the bytes for later local re-priming. A no-op when the live decoder is
    /// already primed with `hash`.
    pub fn set_schema(&mut self, hash: u64, schema: IpcPayload) -> eyre::Result<()> {
        self.set_schema_raw(hash, schema.into_arrow())
    }

    /// Same, for dora-internal callers that already hold an Arrow buffer.
    pub(crate) fn set_schema_raw(&mut self, hash: u64, schema: ArrowBuffer) -> eyre::Result<()> {
        check_ipc_size(schema.len())?;
        if self.schema_hash == Some(hash) {
            return Ok(());
        }
        self.prime(hash, schema)
    }

    /// Prime a fresh `StreamDecoder` with `schema` and record it as the current
    /// and retained schema for `hash`.
    fn prime(&mut self, hash: u64, schema: ArrowBuffer) -> eyre::Result<()> {
        // Create a fresh decoder before priming. In Arrow 59+, even consuming a
        // schema message can leave the decoder close to terminal state when the
        // EOS marker is encountered. A fresh decoder ensures we start clean.
        let mut decoder = arrow::ipc::reader::StreamDecoder::new();
        prime_with_schema(&mut decoder, schema.clone())?;
        self.decoder = decoder;
        self.schema_hash = Some(hash);
        self.schemas.retain(|(h, _)| *h != hash);
        self.schemas.push((hash, schema));
        if self.schemas.len() > MAX_RETAINED_SCHEMAS {
            self.schemas.remove(0);
        }
        Ok(())
    }

    /// Decode a schema-less batch message against the decoder primed for `hash`.
    ///
    /// If the live decoder is not primed for `hash` but a matching schema was
    /// previously installed (e.g. after a soft reset), it re-primes from the
    /// retained bytes first. Returns `Ok(None)` when no schema for `hash` is
    /// known yet — the caller drops the message, which is fine on the lossy
    /// `CongestionControl::Drop` data plane (the `@schema` history query, the
    /// next schema publish, or the producer's periodic full-stream refresh —
    /// which primes in-band — will prime it).
    pub fn decode_batch(
        &mut self,
        buffer: IpcPayload,
        hash: u64,
    ) -> eyre::Result<Option<DoraArray>> {
        Ok(self
            .decode_batch_raw(buffer.into_arrow(), hash)?
            .map(dora_arrow_convert::internal::from_array_data))
    }

    /// Same, for dora-internal callers that already hold an Arrow buffer.
    pub(crate) fn decode_batch_raw(
        &mut self,
        buffer: ArrowBuffer,
        hash: u64,
    ) -> eyre::Result<Option<arrow::array::ArrayData>> {
        check_ipc_size(buffer.len())?;
        if self.schema_hash != Some(hash) {
            match self.schemas.iter().find(|(h, _)| *h == hash) {
                Some((_, schema)) => {
                    let schema = schema.clone();
                    self.prime(hash, schema)?;
                }
                // No schema for this hash known yet — drop (lossy plane).
                None => return Ok(None),
            }
        }
        match decode_one_batch(&mut self.decoder, super::align_for_decode(buffer)) {
            Ok(array) => {
                // `decode_one_batch` yields a non-empty batch *before* the
                // trailing end-of-stream marker is consumed, and a 0-row batch
                // only when the decoder is polled *with* that marker — but in
                // neither case does the persistent decoder reach Arrow 59's
                // terminal state (verified at runtime), so it stays usable for
                // the next schema-less batch. Reusing the same primed decoder is
                // the schema-once fast path: no per-batch re-prime on the hot
                // data plane. A genuinely poisoned decoder (truncated/corrupt
                // input) is recovered by the error arm below.
                Ok(Some(array))
            }
            Err(e) => {
                // A failed batch decode (truncated/corrupt payload — zenoh
                // tail-loss or a malicious peer) leaves the persistent decoder
                // mid-message. Soft-reset the LIVE decoder so the next batch is
                // not fed into that poisoned state (which would misinterpret it
                // against this message's stale buffers and deliver corrupt data).
                // The retained schema is kept, so the next batch re-primes
                // locally — instant recovery, with no wait for a schema refresh.
                self.decoder = arrow::ipc::reader::StreamDecoder::new();
                self.schema_hash = None;
                Err(e)
            }
        }
    }
}

/// Reject an IPC payload larger than [`super::MAX_IPC_BYTES`] before decoding.
/// Defense-in-depth against an oversized peer-controlled zenoh payload, mirroring
/// the guard in [`decode_arrow_ipc_zero_copy`](super::decode_arrow_ipc_zero_copy)
/// (the persistent-decoder paths receive the same untrusted bytes).
fn check_ipc_size(len: usize) -> eyre::Result<()> {
    if len > super::MAX_IPC_BYTES {
        bail!(
            "Arrow IPC payload too large: {len} bytes (max {})",
            super::MAX_IPC_BYTES
        );
    }
    Ok(())
}

/// Feed a schema message to `decoder`; it must yield no batch.
fn prime_with_schema(
    decoder: &mut arrow::ipc::reader::StreamDecoder,
    mut buffer: ArrowBuffer,
) -> eyre::Result<()> {
    super::catch_arrow_panic(|| {
        while !buffer.is_empty() {
            let before = buffer.len();
            if decoder
                .decode(&mut buffer)
                .map_err(|e| eyre!("failed to decode IPC schema message: {e}"))?
                .is_some()
            {
                bail!("expected a schema message but got a record batch");
            }
            // Guard against a crafted/truncated payload that decodes to no batch
            // without consuming bytes — otherwise this loop spins forever.
            if buffer.len() == before {
                bail!("IPC schema decoder made no progress on a partial/corrupt message");
            }
        }
        Ok(())
    })
}

/// Feed a record-batch message to `decoder` and return the single decoded array.
///
/// The schema-less batch is terminated by an 8-byte end-of-stream marker (see
/// [`encode_batch_into`]/[`batch_slice`]). For a non-empty batch the body bytes
/// flush it on their own; the marker matters for a **0-row** batch, whose
/// zero-length body arrow's `StreamDecoder` only emits when polled with more
/// input — without the trailing marker an empty array is silently dropped
/// (PR #2366).
///
/// The decoder yields a non-empty batch *before* the marker is consumed, and a
/// 0-row batch only when polled *with* it, but in neither case does it reach
/// Arrow 59's terminal state (verified at runtime) — so [`InputDecoder`] reuses
/// one primed decoder across batches (the schema-once fast path) rather than
/// resetting after each. A poisoned decoder is instead recovered on the error
/// path of [`InputDecoder::decode_batch`].
fn decode_one_batch(
    decoder: &mut arrow::ipc::reader::StreamDecoder,
    buffer: ArrowBuffer,
) -> eyre::Result<arrow::array::ArrayData> {
    super::catch_arrow_panic(|| decode_one_batch_unguarded(decoder, buffer))
}

/// 8-byte Arrow IPC end-of-stream marker (`CONTINUATION_MARKER` followed by
/// metadata length `0`).
const EOS_MARKER: [u8; 8] = [
    CONTINUATION_MARKER[0],
    CONTINUATION_MARKER[1],
    CONTINUATION_MARKER[2],
    CONTINUATION_MARKER[3],
    0,
    0,
    0,
    0,
];

fn decode_one_batch_unguarded(
    decoder: &mut arrow::ipc::reader::StreamDecoder,
    mut buffer: ArrowBuffer,
) -> eyre::Result<arrow::array::ArrayData> {
    while !buffer.is_empty() {
        let before = buffer.len();
        if let Some(batch) = decoder
            .decode(&mut buffer)
            .map_err(|e| eyre!("failed to decode IPC record batch: {e}"))?
        {
            if batch.num_columns() != 1 {
                bail!(
                    "expected 1 column in IPC record batch, got {}",
                    batch.num_columns()
                );
            }
            // Fast path: allow only an empty remainder or the exact 8-byte EOS
            // marker without feeding the marker into the persistent decoder
            // (which would advance it into Arrow's terminal state).
            let rest = buffer.as_slice();
            if rest.is_empty() || rest == EOS_MARKER {
                return Ok(batch.column(0).to_data());
            }

            // Error path (`decode_batch_raw` soft-resets the live decoder on
            // any `Err`): bytes after a complete EOS marker are trailing
            // garbage (matching `decode_single_batch`); otherwise check whether
            // a second batch decodes so multi-batch payloads report
            // `MULTI_BATCH_ERROR`.
            if rest.starts_with(&EOS_MARKER) {
                bail!(super::TRAILING_BYTES_ERROR);
            }
            while !buffer.is_empty() {
                let before_extra = buffer.len();
                match decoder.decode(&mut buffer) {
                    Ok(Some(_)) => bail!(super::MULTI_BATCH_ERROR),
                    Ok(None) if buffer.len() == before_extra => break,
                    Ok(None) => {}
                    Err(e) => return Err(eyre!(e)).context(super::TRAILING_BYTES_ERROR),
                }
            }
            bail!(super::TRAILING_BYTES_ERROR);
        }
        // Guard against a crafted/truncated payload that decodes to no batch
        // without consuming bytes — otherwise this loop spins forever.
        if buffer.len() == before {
            bail!("IPC batch decoder made no progress on a partial/corrupt message");
        }
    }
    bail!("IPC batch message yielded no record batch")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arrow_utils::decode_arrow_ipc_zero_copy_raw;
    use arrow::array::{
        Array, ArrayRef, BooleanArray, FixedSizeBinaryArray, Float32Array, Int32Array,
        LargeStringArray, ListArray, NullArray, StringArray, StructArray, UInt8Array, UInt64Array,
    };
    use arrow::buffer::Buffer;
    use arrow::ipc::reader::{StreamDecoder, StreamReader};
    use arrow_schema::{DataType, Field};
    use std::io::Cursor;
    use std::sync::Arc;

    /// Encode via the fast path into a fresh `Vec` sized by `ipc_fast_path_len`.
    fn fast_encode(array: &ArrayData) -> Vec<u8> {
        let len = ipc_fast_path_len_data(array).expect("array should be fast-path eligible");
        let mut buf = vec![0u8; len];
        encode_ipc_into_data(array, &mut buf).expect("fast-path encode");
        buf
    }

    /// The per-thread schema cache must never hand back a stale header when
    /// the type changes between sends, including after eviction: every send
    /// must carry exactly the schema message a fresh build does, and the
    /// stream must still decode to the sent array.
    #[test]
    fn schema_cache_follows_type_changes() {
        let float: ArrayRef = Arc::new(Float32Array::from(vec![1.0, 2.0]));
        let int: ArrayRef = Arc::new(Int32Array::from(vec![Some(1), None, Some(3)]));
        let strukt: ArrayRef = Arc::new(StructArray::from(vec![(
            Arc::new(Field::new("x", DataType::Float32, true)),
            float.clone(),
        )]));
        let mut sends = vec![&float, &int, &float, &strukt, &strukt, &int];
        // More distinct types than the cache holds, then the first ones again
        // after they have been evicted.
        let lists: Vec<ArrayRef> = (0..SCHEMA_CACHE_ENTRIES)
            .map(|i| {
                let field = Arc::new(Field::new(format!("item{i}"), DataType::Int32, true));
                Arc::new(ListArray::new(
                    field,
                    arrow::buffer::OffsetBuffer::from_lengths([1]),
                    Arc::new(Int32Array::from(vec![i as i32])),
                    None,
                )) as ArrayRef
            })
            .collect();
        sends.extend(lists.iter());
        sends.extend([&float, &int, &strukt]);
        for array in sends {
            let data = array.to_data();
            assert_eq!(
                &*cached_schema_message(data.data_type()).unwrap(),
                build_schema_message(data.data_type()).unwrap().as_slice(),
            );
            assert_eq!(read_official(&fast_encode(&data)), data);
        }
    }

    /// Decode a complete IPC stream with the OFFICIAL arrow `StreamReader` (the
    /// oracle for wire correctness — independent of our decoder).
    fn read_official(bytes: &[u8]) -> ArrayData {
        let mut reader = StreamReader::try_new(Cursor::new(bytes), None).expect("open IPC stream");
        let batch = reader
            .next()
            .expect("one batch")
            .expect("batch decodes via official reader");
        assert_eq!(batch.num_columns(), 1);
        batch.column(0).to_data()
    }

    /// Copy `bytes` into a 128-byte-aligned Arrow `Buffer`, mirroring how the
    /// receive path backs SHM payloads — the precondition for zero-copy decode.
    fn aligned_buffer(bytes: &[u8]) -> (Buffer, usize, usize) {
        use aligned_vec::{AVec, ConstAlign};
        use std::ptr::NonNull;
        let mut aligned: AVec<u8, ConstAlign<128>> = AVec::__from_elem(128, 0, bytes.len());
        aligned.copy_from_slice(bytes);
        let base = aligned.as_ptr() as usize;
        let len = aligned.len();
        let ptr = NonNull::new(aligned.as_ptr() as *mut u8).unwrap();
        // SAFETY: ptr/len describe `aligned`; the Arc keeps it alive.
        let buffer =
            unsafe { Buffer::from_custom_allocation(ptr, len, std::sync::Arc::new(aligned)) };
        (buffer, base, len)
    }

    /// The core assertion: the fast-path stream (1) decodes via the official
    /// reader to an equal array, and (2) `ipc_fast_path_len` matches the bytes
    /// written and the stream the reader fully consumes.
    fn assert_fast_roundtrip(array: &ArrayData) {
        let encoded = fast_encode(array);
        let decoded = read_official(&encoded);
        assert_eq!(array, &decoded, "fast-path stream must decode to the input");
        // Our own zero-copy decoder must agree too.
        let (buffer, _, _) = aligned_buffer(&encoded);
        let zc = decode_arrow_ipc_zero_copy_raw(buffer).expect("zero-copy decode");
        assert_eq!(array, &zc, "zero-copy decode must equal the input");
    }

    /// Encode `array` as a schema-less batch message (the fast path's
    /// `batch_slice` equivalent), as shipped on the schema-once data plane.
    fn batch_bytes(array: &ArrayData) -> Vec<u8> {
        let len = batch_fast_path_len_data(array).unwrap();
        let mut buf = vec![0u8; len];
        encode_batch_into_data(array, &mut buf).unwrap();
        buf
    }

    fn batch_buf(array: &ArrayData) -> Buffer {
        Buffer::from_vec(batch_bytes(array))
    }

    /// The schema-once receive contract: an `InputDecoder` is primed by a schema
    /// message (as delivered from the `@schema` subtopic), then decodes the
    /// schema-less batches that follow, and drops a batch whose hash it isn't
    /// primed for.
    #[test]
    fn input_decoder_schema_then_batches() {
        let f32_schema =
            || Buffer::from_vec(encode_schema_message_for(&DataType::Float32).unwrap());

        let mut dec = InputDecoder::new();

        // A batch arriving before any schema is dropped (not primed).
        let early = Float32Array::from(vec![9.0]).into_data();
        assert!(
            dec.decode_batch_raw(batch_buf(&early), 7)
                .unwrap()
                .is_none()
        );

        // Installing the schema primes the decoder; following batches decode.
        dec.set_schema_raw(7, f32_schema()).unwrap();
        for vals in [vec![1.0f32, 2.0, 3.0], vec![4.0], vec![5.0, 6.0, 7.0]] {
            let array = Float32Array::from(vals).into_data();
            assert_eq!(
                dec.decode_batch_raw(batch_buf(&array), 7).unwrap().unwrap(),
                array
            );
        }

        // A batch tagged with a hash the decoder isn't primed for is dropped.
        let other = Float32Array::from(vec![8.0]).into_data();
        assert!(
            dec.decode_batch_raw(batch_buf(&other), 99)
                .unwrap()
                .is_none()
        );

        // Installing a schema under the new hash primes it; its batches decode.
        dec.set_schema_raw(99, f32_schema()).unwrap();
        let after = Float32Array::from(vec![10.0, 11.0]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&after), 99)
                .unwrap()
                .unwrap(),
            after
        );
    }

    /// Priming a new schema must not forget previously seen ones: batches for a
    /// schema installed earlier still decode after the live decoder was re-primed
    /// with a different schema in between (re-primed locally from the retained
    /// set). Without this, in-band priming from a full stream (e.g. a large
    /// message or a schema-change message on the same output) would clobber the
    /// schema that later schema-less batches reference, silently dropping them.
    #[test]
    fn input_decoder_retains_multiple_schemas() {
        let schema_msg = |dt: &DataType| Buffer::from_vec(encode_schema_message_for(dt).unwrap());

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(1, schema_msg(&DataType::Float32))
            .unwrap();
        dec.set_schema_raw(2, schema_msg(&DataType::Int32)).unwrap();

        // Live decoder is primed for hash 2 …
        let ints = Int32Array::from(vec![1, 2, 3]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&ints), 2).unwrap().unwrap(),
            ints
        );

        // … but a batch for hash 1 must still decode (retained schema).
        let floats = Float32Array::from(vec![4.0, 5.0]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&floats), 1)
                .unwrap()
                .unwrap(),
            floats,
            "a schema installed earlier must be retained across later primes"
        );

        // And switching back again also works.
        let more_ints = Int32Array::from(vec![6]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&more_ints), 2)
                .unwrap()
                .unwrap(),
            more_ints
        );
    }

    /// Sequential schema-less batches decode correctly against a single primed
    /// decoder (Arrow 59+ terminal-state handling, PR #2445/#2366). Non-empty
    /// batches reuse the live decoder without a per-batch re-prime — the
    /// schema-once fast path — which this exercises across five batches.
    #[test]
    fn input_decoder_handles_sequential_batches_arrow_59_terminal_state() {
        let f32_schema =
            || Buffer::from_vec(encode_schema_message_for(&DataType::Float32).unwrap());

        let mut dec = InputDecoder::new();
        // Prime with a schema.
        dec.set_schema_raw(7, f32_schema()).unwrap();

        // Decode 5 schema-less batches sequentially. Each one should decode
        // correctly; because they are non-empty, the decoder is reused across
        // them (no reset/re-prime between batches).
        let batches = [
            Float32Array::from(vec![1.0, 2.0]).into_data(),
            Float32Array::from(vec![3.0]).into_data(),
            Float32Array::from(vec![4.0, 5.0, 6.0]).into_data(),
            Float32Array::from(vec![7.0, 8.0]).into_data(),
            Float32Array::from(vec![9.0, 10.0, 11.0, 12.0]).into_data(),
        ];

        for (i, batch) in batches.iter().enumerate() {
            let result = dec.decode_batch_raw(batch_buf(batch), 7);
            assert!(
                result.is_ok(),
                "batch {} decode failed: {:?}",
                i,
                result.err()
            );
            let decoded = result.unwrap().unwrap();
            assert_eq!(
                &decoded, batch,
                "batch {} mismatch: expected {:?}, got {:?}",
                i, batch, decoded
            );
        }

        // The decoder is reused across all five non-empty batches — no reset
        // clears the prime (schema_hash would be `None` if any batch reset it).
        assert_eq!(dec.schema_hash, Some(7));
    }

    /// Empty (0-row) batches interleaved with non-empty ones all decode. The
    /// empty path polls the decoder *with* the EOS marker, but (per the runtime
    /// check) that does not leave it terminal, so one primed decoder is reused
    /// across the whole sequence with no reset — pinned below by `schema_hash`
    /// staying primed throughout.
    #[test]
    fn input_decoder_handles_empty_and_nonempty_batches() {
        let f32_schema =
            || Buffer::from_vec(encode_schema_message_for(&DataType::Float32).unwrap());

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(7, f32_schema()).unwrap();

        let empty = Float32Array::from(Vec::<f32>::new()).into_data();
        let batches = [
            empty.clone(),                                  // 0-row
            Float32Array::from(vec![1.0, 2.0]).into_data(), // non-empty, decoder reused
            empty.clone(),
            empty.clone(), // back-to-back 0-row
            Float32Array::from(vec![3.0]).into_data(),
        ];

        for (i, batch) in batches.iter().enumerate() {
            let decoded = dec
                .decode_batch_raw(batch_buf(batch), 7)
                .unwrap_or_else(|e| panic!("batch {i} decode failed: {e:?}"))
                .unwrap_or_else(|| panic!("batch {i} was dropped"));
            assert_eq!(&decoded, batch, "batch {i} mismatch");
            // No success-path reset: the decoder stays primed for hash 7 after
            // every batch, including the 0-row ones. Checked in-loop (not just at
            // the end) so a reset that only fires on empty batches is caught —
            // the trailing non-empty batch would otherwise re-prime and hide it.
            assert_eq!(
                dec.schema_hash,
                Some(7),
                "batch {i} must not reset the decoder"
            );
        }
    }

    /// The retained-schema set is bounded: schemas beyond the cap evict the
    /// oldest, whose batches then drop until it is re-installed.
    #[test]
    fn input_decoder_evicts_oldest_schema_beyond_cap() {
        let f32_schema =
            || Buffer::from_vec(encode_schema_message_for(&DataType::Float32).unwrap());

        let mut dec = InputDecoder::new();
        // Install cap + 1 distinct hashes (same schema bytes — only the hash
        // keys retention); hash 0 must be evicted, the rest retained.
        for hash in 0..=(MAX_RETAINED_SCHEMAS as u64) {
            dec.set_schema_raw(hash, f32_schema()).unwrap();
        }
        let array = Float32Array::from(vec![1.0]).into_data();
        assert!(
            dec.decode_batch_raw(batch_buf(&array), 0)
                .unwrap()
                .is_none(),
            "the oldest schema must be evicted beyond the cap"
        );
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&array), 1).unwrap().unwrap(),
            array,
            "schemas within the cap must be retained"
        );
    }

    /// A failed (truncated) batch decode must soft-reset the persistent decoder
    /// so the next valid batch is not misinterpreted against the truncated message's
    /// stale state — and, because the schema is retained, that next batch
    /// re-primes locally and decodes (instant recovery, not drop-until-refresh).
    #[test]
    fn decode_batch_resets_on_error_then_reprimes() {
        let mut dec = InputDecoder::new();
        dec.set_schema_raw(
            7,
            Buffer::from_vec(encode_schema_message_for(&DataType::Float32).unwrap()),
        )
        .unwrap();

        // A valid batch decodes.
        let good = Float32Array::from(vec![4.0, 5.0]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&good), 7).unwrap().unwrap(),
            good
        );

        // A truncated batch errors and soft-resets the live decoder. Cut the
        // buffer in half so the record-batch header survives but its declared
        // body is incomplete (a tail loss) — dropping only the trailing 8-byte
        // EOS marker would leave a still-valid batch.
        let dropped = Float32Array::from(vec![6.0, 7.0, 8.0, 9.0]).into_data();
        let mut truncated = batch_bytes(&dropped);
        truncated.truncate(truncated.len() / 2);
        assert!(
            dec.decode_batch_raw(Buffer::from_vec(truncated), 7)
                .is_err()
        );

        // The next valid batch (same hash) re-primes from the retained schema and
        // decodes correctly — not dropped, not corrupted.
        let after = Float32Array::from(vec![10.0, 11.0]).into_data();
        assert_eq!(
            dec.decode_batch_raw(batch_buf(&after), 7).unwrap().unwrap(),
            after,
            "after a failed batch the decoder must re-prime from the retained schema"
        );

        // `reset()` forgets the schema too; batches then drop until re-installed.
        dec.reset();
        let final_batch = Float32Array::from(vec![12.0]).into_data();
        assert!(
            dec.decode_batch_raw(batch_buf(&final_batch), 7)
                .unwrap()
                .is_none(),
            "after a full reset the decoder must drop until a schema is re-installed"
        );
    }

    /// Schema-once batch path for a *fallback* (dictionary) type. Dictionary
    /// arrays are not fast-path eligible, so the full stream comes from the
    /// official writer as `[schema][dictionary batch][record batch][EOS]`. The
    /// schema-once optimization still applies to small messages (node/mod.rs),
    /// shipping `batch_slice` = `[dictionary batch][record batch]` against a
    /// decoder primed from the schema subtopic — i.e. a *replacement* dictionary
    /// on every message. The `InputDecoder` tests otherwise use only `Float32`; a
    /// failure here is silent intermittent input loss, so it needs an explicit
    /// oracle.
    #[test]
    fn input_decoder_dictionary_fallback_batch_sequence() {
        use arrow::array::DictionaryArray;
        use arrow::datatypes::Int32Type;

        // Build a Dictionary<Int32, Utf8> from words, distinct values in
        // first-seen order (deterministic, no iterator-trait ambiguity).
        fn dict(words: &[&str]) -> ArrayData {
            let mut values: Vec<&str> = Vec::new();
            let mut keys: Vec<i32> = Vec::new();
            for w in words {
                let idx = values.iter().position(|v| v == w).unwrap_or_else(|| {
                    values.push(*w);
                    values.len() - 1
                });
                keys.push(idx as i32);
            }
            DictionaryArray::<Int32Type>::try_new(
                Int32Array::from(keys),
                Arc::new(StringArray::from(values)),
            )
            .unwrap()
            .into_data()
        }

        let first = dict(&["a", "b", "a", "c", "b"]);
        // Confirm this really exercises the fallback (not the fast path).
        assert!(
            ipc_fast_path_len_data(&first).is_none(),
            "dictionary must route to the official-writer fallback"
        );

        // Prime from the schema block of the dictionary stream — exactly the
        // bytes the producer publishes on the `@schema` subtopic.
        let mut dec = InputDecoder::new();
        let full0 = encode_ipc_to_vec_data(&first).unwrap();
        let block = schema_block_len(&full0).unwrap();
        dec.set_schema_raw(1, Buffer::from(&full0[..block]))
            .unwrap();

        // Every message (including the first) ships only the schema-less batch
        // slice (which for a dictionary type carries a replacement dictionary
        // batch + record batch) against the primed decoder. Each must decode to
        // its own input.
        let slice0 = batch_slice(&full0).expect("fallback stream is a valid IPC stream");
        assert_eq!(
            dec.decode_batch_raw(Buffer::from(slice0), 1)
                .unwrap()
                .expect("first batch decodes against the primed decoder"),
            first
        );
        for words in [
            ["x", "y", "x", "z"].as_slice(),
            ["b", "b"].as_slice(),
            ["new", "values", "entirely"].as_slice(),
        ] {
            let arr = dict(words);
            let full = encode_ipc_to_vec_data(&arr).unwrap();
            let slice = batch_slice(&full).expect("fallback stream is a valid IPC stream");
            let got = dec
                .decode_batch_raw(Buffer::from(slice), 1)
                .unwrap()
                .expect("batch must decode against the primed decoder");
            assert_eq!(
                got, arr,
                "replacement-dictionary batch must decode correctly"
            );
        }
    }

    /// The W3 schema-once contract: prime one persistent `StreamDecoder` with a
    /// single schema message, then decode a *sequence* of schema-less batch
    /// messages against it. (A fresh full stream per message can't do this — its
    /// EOS terminates the decoder.)
    #[test]
    fn schema_primed_decoder_decodes_batch_sequence() {
        let schema = encode_schema_message_for(&DataType::Float32).unwrap();
        let mut decoder = StreamDecoder::new();

        // Prime: feeding the schema message yields no batch.
        let mut sbuf = Buffer::from_vec(schema);
        while !sbuf.is_empty() {
            assert!(
                decoder.decode(&mut sbuf).unwrap().is_none(),
                "schema message must not yield a batch"
            );
        }

        for vals in [vec![1.0f32, 2.0, 3.0], vec![4.0, 5.0], vec![6.0]] {
            let array = Float32Array::from(vals).into_data();
            let len = batch_fast_path_len_data(&array).unwrap();
            let mut buf = vec![0u8; len];
            encode_batch_into_data(&array, &mut buf).unwrap();

            let mut bbuf = Buffer::from_vec(buf);
            let mut got = None;
            while !bbuf.is_empty() {
                if let Some(b) = decoder.decode(&mut bbuf).unwrap() {
                    got = Some(b);
                    break;
                }
            }
            assert_eq!(
                got.expect("batch message must decode against the primed decoder")
                    .column(0)
                    .to_data(),
                array
            );
        }
    }

    /// `encode_uint8_ipc_header` + caller-filled data region produces a valid
    /// IPC stream identical to `encode_ipc_into` of the equivalent UInt8Array —
    /// the zero-copy "construct in place" path for `send_output_raw`/Python.
    #[test]
    fn uint8_ipc_header_constructs_in_place() {
        for data_len in [0usize, 1, 7, 8, 9, 1000] {
            let bytes: Vec<u8> = (0..data_len).map(|i| (i % 251) as u8).collect();
            let total = uint8_ipc_len(data_len).unwrap();
            let mut dst = vec![0u8; total];
            let offset = encode_uint8_ipc_header(&mut dst, data_len).unwrap();
            // The caller writes the data in place (no copy in real use).
            dst[offset..offset + data_len].copy_from_slice(&bytes);

            // Decodes to the original bytes as a no-null UInt8Array.
            let arr = arrow::array::make_array(read_official(&dst));
            let u8 = arr.as_any().downcast_ref::<UInt8Array>().unwrap();
            assert_eq!(u8.values(), bytes.as_slice(), "len {data_len}");
            assert_eq!(u8.null_count(), 0);

            // Byte-identical to encoding the equivalent array directly.
            let array = UInt8Array::from(bytes).into_data();
            assert_eq!(dst, fast_encode(&array), "len {data_len}");
        }
    }

    /// The UInt8 encode guard must bound the *resulting stream*, not the input
    /// `data_len`: since receivers reject any stream over `MAX_IPC_BYTES`,
    /// anything the producer accepts here must decode there. Regression for
    /// #2586 (a band of `data_len` just under the limit used to encode/send yet
    /// be rejected — silently dropped on zenoh — by every receiver).
    #[test]
    fn uint8_ipc_len_bounds_resulting_stream_not_input() {
        let max = super::super::MAX_IPC_BYTES;

        // Exactly at the input limit: the stream is ~1.125x larger, so it must
        // be rejected rather than produce an undecodable stream.
        let err = uint8_ipc_len(max).unwrap_err().to_string();
        assert!(
            err.contains("too large"),
            "data_len == MAX_IPC_BYTES should be rejected, got: {err}"
        );

        // The largest accepted payload must encode to a stream within the limit.
        // Binary-search the boundary so the test tracks the exact layout.
        let mut lo = 0usize;
        let mut hi = max;
        while lo < hi {
            let mid = lo + (hi - lo).div_ceil(2);
            match uint8_ipc_len(mid) {
                Ok(_) => lo = mid,
                Err(_) => hi = mid - 1,
            }
        }
        let largest_ok = lo;
        let total = uint8_ipc_len(largest_ok).unwrap();
        assert!(
            total <= max,
            "accepted payload of {largest_ok} bytes encodes to {total} > {max}"
        );
        // One byte more must be rejected, and its (hypothetical) stream exceeds
        // the limit — i.e. the boundary is set by the stream size, not data_len.
        assert!(uint8_ipc_len(largest_ok + 1).is_err());
        assert!(
            largest_ok < max,
            "boundary should sit below the input limit"
        );
    }

    #[test]
    fn roundtrip_primitive_no_nulls() {
        let array = Float32Array::from((0..1000).map(|i| i as f32).collect::<Vec<_>>()).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_primitive_with_nulls() {
        let array = UInt64Array::from(vec![Some(1), None, Some(3), None, Some(5)]).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_empty_primitive() {
        let array = Int32Array::from(Vec::<i32>::new()).into_data();
        assert_fast_roundtrip(&array);
    }

    /// A 0-row array sent through the `send_output_raw` UInt8-header path decodes
    /// back to a 0-row `UInt8` array via the full-stream zero-copy decoder.
    /// (The full stream keeps its end-of-stream marker, so this path was never
    /// broken — this pins it as a baseline alongside the schema-once regression
    /// below.)
    #[test]
    fn uint8_header_zero_len_full_stream_roundtrip() {
        let len = uint8_ipc_len(0).unwrap();
        let mut buf = vec![0u8; len];
        let off = encode_uint8_ipc_header(&mut buf, 0).unwrap();
        // Empty data region: it sits immediately before the 8-byte EOS marker.
        assert_eq!(off, len - PREFIX_LEN);
        assert_eq!(read_official(&buf).len(), 0);
        let (buffer, _, _) = aligned_buffer(&buf);
        let decoded = decode_arrow_ipc_zero_copy_raw(buffer).unwrap();
        assert_eq!(decoded.data_type(), &DataType::UInt8);
        assert_eq!(decoded.len(), 0);
    }

    /// The schema-once receive path must decode a 0-row (empty) batch, not drop
    /// it. A schema-less batch carries no trailing end-of-stream marker, and
    /// arrow's `StreamDecoder` only emits a zero-length body on the poll *after*
    /// the header — so `decode_one_batch` must poll once more once its input
    /// drains. Regression guard for the empty-array drop reported on PR #2366.
    #[test]
    fn schema_once_zero_len_batch_roundtrip() {
        let schema = || Buffer::from_vec(encode_schema_message_for(&DataType::UInt8).unwrap());
        let batch = |vals: &[u8]| {
            let a = UInt8Array::from(vals.to_vec()).into_data();
            let len = batch_fast_path_len_data(&a).unwrap();
            let mut b = vec![0u8; len];
            encode_batch_into_data(&a, &mut b).unwrap();
            Buffer::from_vec(b)
        };

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(1, schema()).unwrap();

        // The empty batch decodes to a 0-row UInt8 array, not `Ok(None)`/error.
        let decoded = dec
            .decode_batch_raw(batch(&[]), 1)
            .unwrap()
            .expect("0-row batch must decode, not drop");
        assert_eq!(decoded.data_type(), &DataType::UInt8);
        assert_eq!(decoded.len(), 0);

        // The persistent decoder stays usable across mixed empty/non-empty
        // batches (flushing the empty body must not wedge or terminate it).
        for vals in [vec![1u8, 2, 3], vec![], vec![9u8], vec![]] {
            let d = dec.decode_batch_raw(batch(&vals), 1).unwrap().unwrap();
            assert_eq!(d.len(), vals.len());
            assert_eq!(d.data_type(), &DataType::UInt8);
        }
    }

    /// #4374: schema-once `InputDecoder` must reject multi-batch payloads with
    /// `MULTI_BATCH_ERROR` (matching the full-stream decoders) and recover on
    /// the next valid batch via soft-reset.
    #[test]
    fn schema_once_rejects_multi_batch_and_recovers() {
        let schema = Buffer::from_vec(encode_schema_message_for(&DataType::UInt8).unwrap());
        let encode_batch = |vals: &[u8]| {
            let a = UInt8Array::from(vals.to_vec()).into_data();
            let len = batch_fast_path_len_data(&a).unwrap();
            let mut b = vec![0u8; len];
            encode_batch_into_data(&a, &mut b).unwrap();
            b
        };

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(1, schema).unwrap();

        // Full 2x2 matrix: (non-empty | 0-row) x (non-empty | 0-row) with first EOS stripped.
        for (first, second, label) in [
            (
                &[1u8, 2, 3][..],
                &[4u8, 5, 6, 7][..],
                "non-empty + non-empty",
            ),
            (&[1u8, 2, 3][..], &[][..], "non-empty + 0-row"),
            (&[][..], &[][..], "0-row + 0-row"),
            (&[][..], &[9u8, 8][..], "0-row + non-empty"),
        ] {
            let mut combined = encode_batch(first);
            combined.truncate(combined.len() - 8); // strip first EOS marker
            combined.extend_from_slice(&encode_batch(second));

            let err = dec
                .decode_batch_raw(Buffer::from_vec(combined), 1)
                .expect_err(&format!("multi-batch ({label}) must be rejected"));
            let msg = format!("{err:#}");
            assert!(
                msg.contains(super::super::MULTI_BATCH_ERROR),
                "expected MULTI_BATCH_ERROR for {label}, got: {msg}"
            );
            assert_eq!(
                dec.schema_hash, None,
                "rejected multi-batch ({label}) must trigger soft-reset"
            );

            // Soft-reset keeps the retained schema so the next valid batch decodes.
            let recovered = dec
                .decode_batch_raw(Buffer::from_vec(encode_batch(&[42, 43])), 1)
                .unwrap()
                .expect("valid batch after multi-batch rejection must decode");
            assert_eq!(recovered, UInt8Array::from(vec![42u8, 43]).into_data());
            assert_eq!(dec.schema_hash, Some(1));
        }
    }

    /// #4374: multi-message fallback streams (dictionary + record batch) also
    /// reject a concatenated second batch with `MULTI_BATCH_ERROR`, exercising
    /// multi-iteration draining (`Ok(None)` for `DictionaryBatch` followed by
    /// `Ok(Some)` for the second `RecordBatch`).
    #[test]
    fn schema_once_rejects_dictionary_multi_batch_and_recovers() {
        use arrow::array::DictionaryArray;
        use arrow::datatypes::Int32Type;

        let make_dict = |words: &[&str]| {
            DictionaryArray::<Int32Type>::try_new(
                Int32Array::from((0..words.len() as i32).collect::<Vec<_>>()),
                Arc::new(StringArray::from(words.to_vec())),
            )
            .unwrap()
            .into_data()
        };

        let d1 = make_dict(&["alpha", "beta"]);
        let d2 = make_dict(&["gamma", "delta"]);
        let full1 = encode_ipc_to_vec_data(&d1).unwrap();
        let full2 = encode_ipc_to_vec_data(&d2).unwrap();
        let sblock = schema_block_len(&full1).unwrap();

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(9, Buffer::from(&full1[..sblock]))
            .unwrap();

        let b1 = batch_slice(&full1).unwrap();
        let b2 = batch_slice(&full2).unwrap();
        let mut combined = b1[..b1.len() - 8].to_vec();
        combined.extend_from_slice(b2);

        let err = dec
            .decode_batch_raw(Buffer::from_vec(combined), 9)
            .expect_err("dictionary multi-batch must be rejected");
        assert!(
            format!("{err:#}").contains(super::super::MULTI_BATCH_ERROR),
            "expected MULTI_BATCH_ERROR, got: {err:#}"
        );
        assert_eq!(dec.schema_hash, None);

        // Next valid dictionary batch recovers cleanly.
        let recovered = dec
            .decode_batch_raw(Buffer::from(b2), 9)
            .unwrap()
            .expect("valid dictionary batch after rejection must decode");
        assert_eq!(recovered, d2);
        assert_eq!(dec.schema_hash, Some(9));
    }

    /// #4374: schema-once `InputDecoder` must reject trailing garbage, double
    /// EOS, truncated EOS, EOS + second batch, and truncated/unterminated extra
    /// batches with `TRAILING_BYTES_ERROR`, while accepting a valid single
    /// batch with or without the 8-byte EOS and preserving fast-path reuse.
    #[test]
    fn schema_once_rejects_trailing_garbage_and_recovers() {
        let schema = Buffer::from_vec(encode_schema_message_for(&DataType::UInt8).unwrap());
        let encode_batch = |vals: &[u8]| {
            let a = UInt8Array::from(vals.to_vec()).into_data();
            let len = batch_fast_path_len_data(&a).unwrap();
            let mut b = vec![0u8; len];
            encode_batch_into_data(&a, &mut b).unwrap();
            b
        };

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(1, schema).unwrap();

        // A non-empty batch with no trailing EOS marker is still valid and
        // keeps the primed decoder alive for the next batch.
        let mut no_eos = encode_batch(&[1, 2, 3]);
        no_eos.truncate(no_eos.len() - 8);
        let decoded = dec
            .decode_batch_raw(Buffer::from_vec(no_eos), 1)
            .unwrap()
            .unwrap();
        assert_eq!(decoded, UInt8Array::from(vec![1u8, 2, 3]).into_data());
        assert_eq!(dec.schema_hash, Some(1));
        let next_valid = dec
            .decode_batch_raw(Buffer::from_vec(encode_batch(&[4, 5])), 1)
            .unwrap()
            .unwrap();
        assert_eq!(next_valid, UInt8Array::from(vec![4u8, 5]).into_data());
        assert_eq!(dec.schema_hash, Some(1));

        // 1. Trailing garbage after the 8-byte EOS marker (32 bytes and 1-byte boundary).
        let mut garbage_after_eos = encode_batch(&[1, 2, 3]);
        garbage_after_eos.extend_from_slice(&[0xAB; 32]);

        let mut eos_plus_one = encode_batch(&[1, 2, 3]);
        eos_plus_one.push(0x01);

        // 2. Complete EOS followed by a second valid batch (matches decode_single_batch).
        let mut eos_then_second_batch = encode_batch(&[1, 2, 3]);
        eos_then_second_batch.extend_from_slice(&encode_batch(&[4, 5]));

        // 3. Trailing garbage directly after batch body (no EOS marker: 32 bytes & 1 byte).
        let mut garbage_no_eos = encode_batch(&[1, 2, 3]);
        garbage_no_eos.truncate(garbage_no_eos.len() - 8);
        garbage_no_eos.extend_from_slice(&[0xAB; 32]);

        let mut one_byte_no_eos = encode_batch(&[1, 2, 3]);
        one_byte_no_eos.truncate(one_byte_no_eos.len() - 8);
        one_byte_no_eos.push(0x01);

        // 4. Double EOS marker (16 trailing bytes) and truncated EOS markers (4 & 7 bytes).
        let mut double_eos = encode_batch(&[1, 2, 3]);
        double_eos.extend_from_slice(&EOS_MARKER);

        let mut truncated_eos_4 = encode_batch(&[1, 2, 3]);
        truncated_eos_4.truncate(truncated_eos_4.len() - 4);

        let mut truncated_eos_7 = encode_batch(&[1, 2, 3]);
        truncated_eos_7.truncate(truncated_eos_7.len() - 1);

        // 5. Truncated second batch (poisons StreamDecoder mid-message; tests genuine soft-reset).
        let second = encode_batch(&[9, 10, 11, 12]);
        let mut truncated_second_batch = encode_batch(&[1, 2, 3]);
        truncated_second_batch.truncate(truncated_second_batch.len() - 8);
        truncated_second_batch.extend_from_slice(&second[..second.len() - 16]);

        // 6. Unterminated 0-row second batch (no trailing EOS): rejected and soft-resets.
        let zero_batch = encode_batch(&[]);
        let mut nonempty_plus_unterminated_zero = encode_batch(&[1, 2, 3]);
        nonempty_plus_unterminated_zero.truncate(nonempty_plus_unterminated_zero.len() - 8);
        nonempty_plus_unterminated_zero.extend_from_slice(&zero_batch[..zero_batch.len() - 8]);

        // 7. 0-row batch with EOS + trailing garbage, and 0-row batch with non-EOS trailing bytes.
        let mut zero_len_after_eos = encode_batch(&[]);
        zero_len_after_eos.extend_from_slice(&[0xCD; 16]);

        let mut zero_len_no_eos_garbage = encode_batch(&[]);
        zero_len_no_eos_garbage.truncate(zero_len_no_eos_garbage.len() - 8);
        zero_len_no_eos_garbage.extend_from_slice(&[0xCD; 16]);

        let mut zero_len_truncated_eos = encode_batch(&[]);
        zero_len_truncated_eos.truncate(zero_len_truncated_eos.len() - 4);

        for (payload, label) in [
            (garbage_after_eos, "garbage after EOS"),
            (eos_plus_one, "EOS + 1 trailing byte"),
            (eos_then_second_batch, "EOS + second valid batch"),
            (garbage_no_eos, "garbage without EOS"),
            (one_byte_no_eos, "1 trailing byte without EOS"),
            (double_eos, "double EOS"),
            (truncated_eos_4, "4-byte truncated EOS"),
            (truncated_eos_7, "7-byte truncated EOS"),
            (truncated_second_batch, "truncated second batch"),
            (
                nonempty_plus_unterminated_zero,
                "non-empty + unterminated 0-row batch",
            ),
            (zero_len_after_eos, "0-row batch with garbage after EOS"),
            (
                zero_len_no_eos_garbage,
                "0-row batch with non-EOS trailing garbage",
            ),
            (zero_len_truncated_eos, "0-row batch with truncated EOS"),
        ] {
            let err = dec
                .decode_batch_raw(Buffer::from_vec(payload), 1)
                .expect_err(&format!("{label} must be rejected"));
            let msg = format!("{err:#}");
            assert!(
                msg.contains(super::super::TRAILING_BYTES_ERROR),
                "expected TRAILING_BYTES_ERROR for {label}, got: {msg}"
            );
            assert_eq!(
                dec.schema_hash, None,
                "rejected payload ({label}) must trigger soft-reset"
            );

            // Soft-reset recovers cleanly for the next valid batch.
            let recovered = dec
                .decode_batch_raw(Buffer::from_vec(encode_batch(&[7, 8])), 1)
                .unwrap()
                .expect("valid batch after trailing-bytes rejection must decode");
            assert_eq!(recovered, UInt8Array::from(vec![7u8, 8]).into_data());
            assert_eq!(dec.schema_hash, Some(1));
        }
    }

    /// #4374: verify the public `InputDecoder::set_schema` / `decode_batch`
    /// surface rejects multi-batch and trailing-bytes `IpcPayload`s and recovers.
    #[test]
    fn schema_once_public_decode_batch_rejects_malformed_and_recovers() {
        let schema_bytes = encode_schema_message_for(&DataType::UInt8).unwrap();
        let encode_batch = |vals: &[u8]| {
            let a = UInt8Array::from(vals.to_vec()).into_data();
            let len = batch_fast_path_len_data(&a).unwrap();
            let mut b = vec![0u8; len];
            encode_batch_into_data(&a, &mut b).unwrap();
            b
        };

        let mut dec = InputDecoder::new();
        dec.set_schema(5, IpcPayload::from_vec(schema_bytes))
            .unwrap();

        // Valid batch decodes.
        let ok = dec
            .decode_batch(IpcPayload::from_vec(encode_batch(&[1, 2])), 5)
            .unwrap()
            .expect("valid public decode_batch payload must decode");
        assert_eq!(
            dora_arrow_convert::internal::array_ref(&ok).to_data(),
            UInt8Array::from(vec![1u8, 2]).into_data()
        );

        // Multi-batch fails with MULTI_BATCH_ERROR.
        let mut multi = encode_batch(&[1]);
        multi.truncate(multi.len() - 8);
        multi.extend_from_slice(&encode_batch(&[2]));
        let err = dec
            .decode_batch(IpcPayload::from_vec(multi), 5)
            .expect_err("public decode_batch must reject multi-batch");
        assert!(format!("{err:#}").contains(super::super::MULTI_BATCH_ERROR));

        // Trailing garbage fails with TRAILING_BYTES_ERROR.
        let mut trailing = encode_batch(&[1]);
        trailing.extend_from_slice(&[0xEE; 8]);
        let err = dec
            .decode_batch(IpcPayload::from_vec(trailing), 5)
            .expect_err("public decode_batch must reject trailing bytes");
        assert!(format!("{err:#}").contains(super::super::TRAILING_BYTES_ERROR));

        // Recovery succeeds.
        let recovered = dec
            .decode_batch(IpcPayload::from_vec(encode_batch(&[9])), 5)
            .unwrap()
            .expect("public decode_batch must recover after rejection");
        assert_eq!(
            dora_arrow_convert::internal::array_ref(&recovered).to_data(),
            UInt8Array::from(vec![9u8]).into_data()
        );
    }

    /// Same regression, but exercising the exact production producer path: the
    /// full stream is built by the UInt8 header encoder, the schema is extracted
    /// via [`schema_block_len`] and the schema-less batch via [`batch_slice`]
    /// (as `zenoh_publish` does), then decoded by the per-input [`InputDecoder`].
    #[test]
    fn schema_once_zero_len_via_batch_slice_roundtrip() {
        let total = uint8_ipc_len(0).unwrap();
        let mut full = vec![0u8; total];
        encode_uint8_ipc_header(&mut full, 0).unwrap();

        let sblock = schema_block_len(&full).unwrap();
        let schema = Buffer::from(&full[..sblock]);
        let batch = batch_slice(&full).expect("batch slice of a valid stream");

        let mut dec = InputDecoder::new();
        dec.set_schema_raw(7, schema).unwrap();
        let decoded = dec
            .decode_batch_raw(Buffer::from(batch), 7)
            .unwrap()
            .expect("0-row batch via batch_slice must decode, not drop");
        assert_eq!(decoded.data_type(), &DataType::UInt8);
        assert_eq!(decoded.len(), 0);
    }

    /// The daemon's `dora topic` debug path rebuilds a schema-once batch into a
    /// full self-describing stream by concatenating the cached `@schema` block
    /// with the schema-less batch. That only works because
    /// `schema_block ++ batch_slice` is byte-identical to the original stream —
    /// lock that invariant (and that the result still decodes) here.
    #[test]
    fn schema_block_plus_batch_slice_reconstructs_full_stream() {
        let array = Int32Array::from(vec![1, 2, 3]).into_data();
        let full = fast_encode(&array);
        let sblock = schema_block_len(&full).unwrap();
        let schema = &full[..sblock];
        let batch = batch_slice(&full).expect("batch slice of a valid stream");
        let rebuilt = [schema, batch].concat();
        assert_eq!(
            rebuilt, full,
            "schema_block ++ batch_slice must equal the original stream"
        );
        assert_eq!(read_official(&rebuilt), array);
    }

    #[test]
    fn roundtrip_boolean() {
        let array =
            BooleanArray::from(vec![true, false, true, true, false, false, true]).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_utf8() {
        let array =
            StringArray::from(vec![Some("hello"), None, Some(""), Some("world!")]).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_large_utf8_64bit_offsets() {
        let array = LargeStringArray::from(vec!["a", "bb", "ccc"]).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_fixed_size_binary() {
        let values = vec![vec![1u8, 2, 3], vec![4, 5, 6], vec![7, 8, 9]];
        let array = FixedSizeBinaryArray::try_from_iter(values.into_iter())
            .unwrap()
            .into_data();
        assert_fast_roundtrip(&array);
    }

    /// `FixedSizeList` exercises the unique fast-path child-slicing branch
    /// (`n = len * value_size`, then `child.slice(0, n)`). No other test covers
    /// it — `roundtrip_fixed_size_binary` is `FixedSizeBinary`, a leaf type.
    #[test]
    fn roundtrip_fixed_size_list() {
        use arrow::array::FixedSizeListArray;
        let values = Int32Array::from((0..12).collect::<Vec<_>>());
        let field = Arc::new(Field::new("item", DataType::Int32, true));
        let array = FixedSizeListArray::try_new(field, 3, Arc::new(values), None)
            .unwrap()
            .into_data();
        assert_fast_roundtrip(&array);
    }

    /// `FixedSizeList` with a list-level validity bitmap (null lists), so the
    /// child-slicing branch runs alongside the parent's null buffer.
    #[test]
    fn roundtrip_fixed_size_list_with_nulls() {
        use arrow::array::FixedSizeListArray;
        use arrow::buffer::NullBuffer;
        let values = Int32Array::from((0..12).collect::<Vec<_>>());
        let field = Arc::new(Field::new("item", DataType::Int32, true));
        let nulls = NullBuffer::from(vec![true, false, true, true]);
        let array = FixedSizeListArray::try_new(field, 3, Arc::new(values), Some(nulls))
            .unwrap()
            .into_data();
        assert_fast_roundtrip(&array);
    }

    /// `Decimal128` is fast-path (buffer copied verbatim) but otherwise untested.
    #[test]
    fn roundtrip_decimal128() {
        use arrow::array::Decimal128Array;
        let array = Decimal128Array::from(vec![Some(12_345i128), None, Some(-9_876), Some(0)])
            .with_precision_and_scale(20, 4)
            .unwrap()
            .into_data();
        assert_fast_roundtrip(&array);
    }

    /// A temporal type (`Timestamp`) — also fast-path-verbatim, also untested.
    #[test]
    fn roundtrip_timestamp_temporal() {
        use arrow::array::TimestampMicrosecondArray;
        let array =
            TimestampMicrosecondArray::from(vec![Some(1_000_000i64), None, Some(2_500_000)])
                .into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_struct_with_multilevel_nulls() {
        let array = StructArray::from(vec![
            (
                Arc::new(Field::new("a", DataType::UInt64, true)),
                Arc::new(UInt64Array::from(vec![Some(1), None, Some(3)])) as ArrayRef,
            ),
            (
                Arc::new(Field::new("b", DataType::Utf8, true)),
                Arc::new(StringArray::from(vec![Some("x"), Some("yy"), None])) as ArrayRef,
            ),
        ])
        .into_data();
        assert_fast_roundtrip(&array);
    }

    /// Regression: a Struct whose child `ArrayData` is *longer* than the struct
    /// (constructible via the low-level builder) must be sliced to the struct's
    /// len, otherwise the child field node declares the wrong row count and the
    /// stream is un-decodable.
    #[test]
    fn roundtrip_struct_with_oversized_child() {
        use arrow_schema::Fields;
        let child = Int32Array::from(vec![10, 20, 30]).into_data(); // len 3
        let fields: Fields = vec![Field::new("v", DataType::Int32, false)].into();
        let struct_data = ArrayData::builder(DataType::Struct(fields))
            .len(2) // shorter than the child
            .add_child_data(child)
            .build()
            .unwrap();

        assert!(
            ipc_fast_path_len_data(&struct_data).is_some(),
            "struct with an oversized child should stay on the fast path"
        );
        let decoded = read_official(&fast_encode(&struct_data));
        assert_eq!(decoded.len(), 2);
        let arr = arrow::array::make_array(decoded);
        let sa = arr.as_any().downcast_ref::<StructArray>().unwrap();
        let col = sa.column(0).as_any().downcast_ref::<Int32Array>().unwrap();
        assert_eq!(
            col.values(),
            &[10, 20],
            "child must be truncated to the struct's len"
        );
    }

    #[test]
    fn roundtrip_list_of_primitive() {
        let data = vec![
            Some(vec![Some(0), Some(1), Some(2)]),
            None,
            Some(vec![Some(3), None, Some(5)]),
            Some(vec![]),
        ];
        let array =
            ListArray::from_iter_primitive::<arrow::datatypes::Int32Type, _, _>(data).into_data();
        assert_fast_roundtrip(&array);
    }

    #[test]
    fn roundtrip_nullarray_zero_and_n() {
        assert_fast_roundtrip(&NullArray::new(0).into_data());
        assert_fast_roundtrip(&NullArray::new(7).into_data());
    }

    /// Headline zero-copy proof: the fast-path body is 64-aligned, so the strict
    /// decoder accepts it without a realigning copy AND the decoded data buffer
    /// aliases the input allocation.
    #[test]
    fn fast_path_decodes_zero_copy() {
        let array = UInt64Array::from((0..50_000u64).collect::<Vec<_>>()).into_data();
        let encoded = fast_encode(&array);

        // (1) strict decoder: errors if any buffer needs realigning.
        {
            let (mut buffer, _, _) = aligned_buffer(&encoded);
            let mut decoder = StreamDecoder::new().with_require_alignment(true);
            let mut got = None;
            while !buffer.is_empty() {
                if let Some(b) = decoder
                    .decode(&mut buffer)
                    .expect("aligned fast-path stream must decode without realignment")
                {
                    got = Some(b);
                    break;
                }
            }
            assert_eq!(got.unwrap().column(0).to_data(), array);
        }

        // (2) pointer aliasing: the decoded data buffer lies inside the input.
        {
            let (buffer, base, len) = aligned_buffer(&encoded);
            let decoded = decode_arrow_ipc_zero_copy_raw(buffer).unwrap();
            let ptr = decoded.buffers()[0].as_ptr() as usize;
            assert!(
                ptr >= base && ptr < base + len,
                "decoded data buffer at {ptr:#x} is outside input [{base:#x}, {:#x}) — a copy happened",
                base + len
            );
        }
    }

    #[test]
    fn fast_path_len_matches_official_decode() {
        // The whole stream is consumed by the official reader (no trailing junk,
        // no truncation): `ipc_fast_path_len` is exact.
        let array = Float32Array::from(vec![1.0, 2.0, 3.0, 4.0]).into_data();
        let encoded = fast_encode(&array);
        let mut reader = StreamReader::try_new(Cursor::new(&encoded[..]), None).unwrap();
        let _ = reader.next().unwrap().unwrap();
        assert!(reader.next().is_none(), "exactly one batch, fully consumed");
    }

    /// Sliced (non-zero offset) arrays are routed to the fallback, which must
    /// still round-trip the *logical* slice (not the parent).
    #[test]
    fn sliced_array_routes_to_fallback_and_roundtrips() {
        let array = UInt64Array::from(vec![10, 20, 30, 40, 50])
            .into_data()
            .slice(2, 2); // offset 2 -> not fast-path
        assert_eq!(array.offset(), 2);
        assert!(ipc_fast_path_len_data(&array).is_none());

        let encoded = encode_ipc_to_vec_data(&array).unwrap();
        let decoded = read_official(&encoded);
        assert_eq!(array.len(), decoded.len());
        let dec = arrow::array::make_array(decoded);
        let dec = dec.as_any().downcast_ref::<UInt64Array>().unwrap();
        assert_eq!(dec.values(), &[30, 40]);
    }

    /// Slicing a `Utf8`/`Binary`/`List` array keeps `offset() == 0` and only
    /// slices the offsets buffer, so the parent's whole values buffer (or List
    /// child) is still attached. The fast path must cut it at the last offset
    /// instead of shipping the entire parent with every sliced send.
    #[test]
    fn sliced_offset_arrays_do_not_ship_the_parent_values() {
        use arrow::array::{Array, LargeBinaryArray, ListArray, StringArray};
        use arrow::datatypes::Float32Type;

        let big = "x".repeat(1024);
        let strings = StringArray::from(vec![big.as_str(); 1000]);
        let head = strings.slice(0, 1).into_data();
        assert_eq!(head.offset(), 0, "array slice keeps offset 0");
        let len = ipc_fast_path_len_data(&head).expect("offsets start at 0: fast path");
        assert!(
            len < 4096,
            "one 1 KiB string must not encode to {len} bytes"
        );
        assert_fast_roundtrip(&head);

        // Offsets that do not start at 0 go to the official writer, which
        // rebases them, and must be just as small.
        let middle = strings.slice(500, 2).into_data();
        assert!(ipc_fast_path_len_data(&middle).is_none());
        let encoded = encode_ipc_to_vec_data(&middle).unwrap();
        assert!(encoded.len() < 4096, "encoded {} bytes", encoded.len());
        assert_eq!(middle, read_official(&encoded));

        let blobs = vec![vec![7u8; 64 * 1024]; 64];
        let blobs = LargeBinaryArray::from_iter_values(blobs.iter());
        let head = blobs.slice(0, 2).into_data();
        let len = ipc_fast_path_len_data(&head).expect("fast path");
        assert!(
            len < 3 * 64 * 1024,
            "two 64 KiB blobs encoded to {len} bytes"
        );
        assert_fast_roundtrip(&head);

        let lists = ListArray::from_iter_primitive::<Float32Type, _, _>(
            (0..100).map(|i| Some((0..1000).map(move |j| Some((i * j) as f32)))),
        );
        let head = lists.slice(0, 1).into_data();
        let len = ipc_fast_path_len_data(&head).expect("fast path");
        assert!(len < 8 * 1024, "one 1000-float list encoded to {len} bytes");
        assert_fast_roundtrip(&head);
    }

    /// A `*View` type must route to the fallback (validate the classifier).
    #[test]
    fn view_type_routes_to_fallback() {
        use arrow::array::StringViewArray;
        let array = StringViewArray::from(vec!["a", "bb", "ccc"]).into_data();
        assert!(
            ipc_fast_path_len_data(&array).is_none(),
            "Utf8View is not fast-path eligible"
        );
        let encoded = encode_ipc_to_vec_data(&array).unwrap();
        let decoded = read_official(&encoded);
        assert_eq!(array, decoded);
    }

    /// Deterministic fuzz: many shapes through the bidirectional assertion.
    #[test]
    fn fuzz_roundtrip_many_shapes() {
        // Simple LCG so the matrix is varied but reproducible (no rng/time).
        let mut state: u64 = 0x1234_5678_9abc_def0;
        let mut next = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state
        };

        for _ in 0..200 {
            let len = (next() % 64) as usize;
            let kind = next() % 6;
            let array: ArrayData = match kind {
                0 => UInt8Array::from(
                    (0..len)
                        .map(|i| {
                            if next().is_multiple_of(4) {
                                None
                            } else {
                                Some((i as u8).wrapping_add(1))
                            }
                        })
                        .collect::<Vec<_>>(),
                )
                .into_data(),
                1 => Float32Array::from((0..len).map(|i| i as f32 * 0.5).collect::<Vec<_>>())
                    .into_data(),
                2 => BooleanArray::from(
                    (0..len)
                        .map(|i| (i + next() as usize).is_multiple_of(2))
                        .collect::<Vec<_>>(),
                )
                .into_data(),
                3 => StringArray::from(
                    (0..len)
                        .map(|i| {
                            if next().is_multiple_of(5) {
                                None
                            } else {
                                Some("x".repeat(i % 7))
                            }
                        })
                        .collect::<Vec<_>>(),
                )
                .into_data(),
                4 => Int32Array::from(
                    (0..len)
                        .map(|i| {
                            if next().is_multiple_of(3) {
                                None
                            } else {
                                Some(i as i32 - 10)
                            }
                        })
                        .collect::<Vec<_>>(),
                )
                .into_data(),
                _ => StructArray::from(vec![(
                    Arc::new(Field::new("v", DataType::Int32, true)),
                    Arc::new(Int32Array::from(
                        (0..len).map(|i| Some(i as i32)).collect::<Vec<_>>(),
                    )) as ArrayRef,
                )])
                .into_data(),
            };
            assert_fast_roundtrip(&array);
        }
    }

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    /// A schema from a peer (the `@schema` subtopic) that makes arrow-ipc panic
    /// is an error, not a panic, and leaves the decoder usable (#3863).
    #[test]
    fn a_schema_that_panics_arrow_is_an_error() {
        let corrupt = hex(
            "ffffffff320000001000000000000a0000000000090004000a00000000000000000100000000000000000000000000000000000000000000000000",
        );
        let mut decoder = InputDecoder::new();
        let err = decoder
            .set_schema_raw(1, Buffer::from(corrupt))
            .unwrap_err()
            .to_string();
        assert!(err.contains("the decoder panicked: "), "got: {err}");
        assert!(!decoder.knows_schema(1));
    }

    /// A valid schema-less dense-union batch on a buffer that is not aligned (a
    /// borrowed zenoh network payload can start anywhere) decodes: arrow's own
    /// realignment panics on a dense union (#3863).
    #[test]
    fn a_misaligned_dense_union_batch_decodes() {
        use arrow::array::UnionArray;
        use arrow::buffer::ScalarBuffer;
        use arrow_schema::UnionFields;

        let fields: UnionFields = [
            (0i8, Arc::new(Field::new("a", DataType::Int32, false))),
            (1i8, Arc::new(Field::new("b", DataType::Utf8, false))),
        ]
        .into_iter()
        .collect();
        let union = UnionArray::try_new(
            fields,
            ScalarBuffer::from(vec![0i8, 1, 0]),
            Some(ScalarBuffer::from(vec![0i32, 0, 1])),
            vec![
                Arc::new(Int32Array::from(vec![10, 20])),
                Arc::new(StringArray::from(vec!["x"])),
            ],
        )
        .unwrap();
        let data = union.into_data();
        let full = crate::arrow_utils::encode_arrow_ipc_data(&data).unwrap();
        let block = schema_block_len(&full).unwrap();
        let batch = batch_slice(&full).unwrap();

        let mut decoder = InputDecoder::new();
        decoder
            .set_schema_raw(1, Buffer::from(&full[..block]))
            .unwrap();
        let mut shifted = vec![0u8; batch.len() + 1];
        shifted[1..].copy_from_slice(batch);
        let misaligned = Buffer::from_vec(shifted).slice(1);
        let decoded = decoder.decode_batch_raw(misaligned, 1).unwrap().unwrap();
        assert_eq!(decoded, data);
    }

    /// A schema-less batch from a peer that makes arrow-ipc panic is an error,
    /// not a panic (which the zenoh callback would turn into a fatal error),
    /// and the next valid batch still decodes (#3863). Found by fuzzing.
    #[test]
    fn a_batch_that_panics_arrow_is_an_error_and_decoding_continues() {
        let data = Int32Array::from(vec![1, 2, 3]).into_data();
        let mut full = vec![0u8; ipc_fast_path_len_data(&data).unwrap()];
        encode_ipc_into_data(&data, &mut full).unwrap();
        let block = schema_block_len(&full).unwrap();
        let mut decoder = InputDecoder::new();
        decoder
            .set_schema_raw(1, Buffer::from(&full[..block]))
            .unwrap();

        let corrupt = hex(
            "ffffffffb8000000100000000c001a0018001700040008000c000000200000008000000000000000000000000000000304000a0018000c00080004000a0000002c000000100000000300000000000000000000000100000003000000000000000000000000000000000000000200000000000000000000000100000000000000400000000000ff000c00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000ff00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000001000000020000000300000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000ffffffff00000000",
        );
        let err = decoder
            .decode_batch_raw(Buffer::from(corrupt), 1)
            .unwrap_err()
            .to_string();
        assert!(err.contains("the decoder panicked: "), "got: {err}");

        let mut batch = vec![0u8; batch_fast_path_len_data(&data).unwrap()];
        encode_batch_into_data(&data, &mut batch).unwrap();
        let decoded = decoder
            .decode_batch_raw(Buffer::from(batch), 1)
            .unwrap()
            .unwrap();
        assert_eq!(decoded, data);
    }

    /// A run-end-encoded array whose run end was changed in transit must be
    /// an error, never a crash (#3863). Before arrow 59.3.2 it passed arrow's
    /// validation and decoded, and sending it on (what `dora replay` and
    /// forwarding nodes do) made arrow's writer panic. arrow 59.3.2
    /// (apache/arrow-rs#11740) rejects it while decoding instead. The send
    /// path's guard still matters for arrays arrow never validated, e.g. ones
    /// built with `ArrayData::new_unchecked` or imported over FFI, so the same
    /// corrupted array, built that way, must not be sent either.
    #[test]
    #[cfg_attr(miri, ignore = "deliberately builds an invalid array")]
    fn sending_a_corrupted_run_end_array_is_an_error() {
        use arrow::array::RunArray;
        use arrow::datatypes::Int32Type;
        let array =
            RunArray::<Int32Type>::try_new(&Int32Array::from(vec![2]), &Int32Array::from(vec![42]))
                .unwrap()
                .into_data();
        let mut bytes = crate::arrow_utils::encode_arrow_ipc_data(&array).unwrap();
        // The body holds the run end (2) and then the value (42).
        let value = bytes.windows(4).rposition(|w| w == [42, 0, 0, 0]).unwrap();
        let run_end = bytes[..value]
            .windows(4)
            .rposition(|w| w == [2, 0, 0, 0])
            .unwrap();
        bytes[run_end] = 1;
        let err = format!(
            "{:#}",
            decode_arrow_ipc_zero_copy_raw(Buffer::from(bytes)).unwrap_err()
        );
        assert!(err.contains("run_ends"), "got: {err}");
        assert!(!err.contains("panicked"), "got: {err}");

        // The array that decoded before arrow 59.3.2: two rows, but the only
        // run ends after the first.
        let values = array.child_data()[1].clone();
        // SAFETY: none: this array deliberately violates `build_unchecked`'s
        // validity contract, to check that the send path rejects arrays arrow
        // never validated. It is only validated and encoded (the encoder
        // catches arrow's panic), never read element by element. Excluded from
        // Miri for that reason (see the attribute on this test).
        let corrupted = unsafe {
            array
                .into_builder()
                .child_data(vec![Int32Array::from(vec![1]).into_data(), values])
                .build_unchecked()
        };
        assert!(corrupted.validate_full().is_err());
        let Err(err) = crate::SampleAllocator::heap().encode_arrow_data(&corrupted) else {
            panic!("a corrupted run-end array was sent");
        };
        assert!(err.to_string().contains("arrow panicked"), "got: {err}");
    }
}
