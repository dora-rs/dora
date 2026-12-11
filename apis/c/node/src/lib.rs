use dora_node_api::{DoraNode, Event, EventStream};
use eyre::Context;
use std::{
    ffi::{c_int, c_void},
    ptr, slice,
};

pub const HEADER_NODE_API: &str = include_str!("../node_api.h");

struct DoraContext {
    // Field order is drop order: `node` is dropped before `events`.
    node: DoraNode,
    events: EventStream,
}

/// Initializes a dora context from the environment variables that were set by
/// the dora-coordinator.
///
/// Returns a pointer to the dora context on success. This pointer can be
/// used to call dora API functions that expect a `context` argument. Any
/// other use is prohibited. To free the dora context when it is no longer
/// needed, use the [`free_dora_context`] function.
///
/// On error, a null pointer is returned.
#[unsafe(no_mangle)]
pub extern "C" fn init_dora_context_from_env() -> *mut c_void {
    let context = || {
        let (node, events) = DoraNode::init_from_env()?;
        Result::<_, eyre::Report>::Ok(DoraContext { node, events })
    };
    let context = match context().context("failed to initialize node") {
        Ok(n) => n,
        Err(err) => {
            let err: eyre::Error = err;
            tracing::error!("{err:?}");
            return ptr::null_mut();
        }
    };

    Box::into_raw(Box::new(context)).cast()
}

/// Frees the given dora context.
///
/// ## Safety
///
/// Only pointers created through [`init_dora_context_from_env`] are allowed
/// as arguments. Each context pointer must be freed exactly once. After
/// freeing, the pointer must not be used anymore.
///
/// Like `free(NULL)`, passing a null pointer (e.g. the result of a failed
/// [`init_dora_context_from_env`]) is a no-op.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn free_dora_context(context: *mut c_void) {
    if context.is_null() {
        return;
    }
    // SAFETY: the caller guarantees that `context` was returned by
    // `init_dora_context_from_env` (which created it via `Box::into_raw` of a
    // `Box<DoraContext>`) and has not been freed yet, so we own it here.
    drop(unsafe { Box::from_raw(context.cast::<DoraContext>()) });
}

/// Waits for the next incoming event for the node.
///
/// Returns a pointer to the event on success. This pointer must not be used
/// directly. Instead, use the `read_dora_event_*` functions to read out the
/// type and payload of the event. When the event is not needed anymore, use
/// [`free_dora_event`] to free it again.
///
/// Returns a null pointer when all event streams were closed. This means that
/// no more event will be available. Nodes typically react by stopping.
/// A null `context` (e.g. from a failed [`init_dora_context_from_env`]) is
/// treated the same way and also returns a null pointer.
///
/// ## Safety
///
/// The `context` argument must be null or a dora context created through
/// [`init_dora_context_from_env`]. The context must be still valid, i.e., not
/// freed yet.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dora_next_event(context: *mut c_void) -> *mut c_void {
    if context.is_null() {
        return ptr::null_mut();
    }
    let context: &mut DoraContext = unsafe { &mut *context.cast() };
    match context.events.recv() {
        Some(event) => Box::into_raw(Box::new(event)).cast(),
        None => ptr::null_mut(),
    }
}

/// Reads out the type of the given event.
///
/// A null event, which [`dora_next_event`] returns once all event streams
/// are closed, reads as [`EventType::Stop`].
///
/// ## Safety
///
/// The `event` argument must be null or a dora event received through
/// [`dora_next_event`]. The event must be still valid, i.e., not
/// freed yet.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn read_dora_event_type(event: *const ()) -> EventType {
    let event: Option<&Event> = unsafe { event.cast::<Event>().as_ref() };
    match event {
        None | Some(Event::Stop(_)) => EventType::Stop,
        Some(Event::Input { .. }) => EventType::Input,
        Some(Event::InputClosed { .. }) => EventType::InputClosed,
        Some(Event::Error(_)) => EventType::Error,
        _ => EventType::Unknown,
    }
}

#[repr(C)]
pub enum EventType {
    Stop,
    Input,
    InputClosed,
    Error,
    Unknown,
}

/// Reads out the ID of the given input event.
///
/// Writes the `out_ptr` and `out_len` with the start pointer and length of the
/// ID string of the input. The ID is guaranteed to be valid UTF-8.
///
/// Writes a null pointer and length `0` if the given event is null or not an
/// input event.
///
/// ## Safety
///
/// - The `event` argument must be null or a dora event received through
///   [`dora_next_event`]. The event must be still valid, i.e., not
///   freed yet. The returned `out_ptr` must not be used after
///   freeing the `event`, since it points directly into the event's
///   memory.
///
/// - Note: `Out_ptr` is not a null-terminated string. The length of the string
///   is given by `out_len`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn read_dora_input_id(
    event: *const (),
    out_ptr: *mut *const u8,
    out_len: *mut usize,
) {
    let event: Option<&Event> = unsafe { event.cast::<Event>().as_ref() };
    match event {
        Some(Event::Input { id, .. }) => {
            let id = id.as_str().as_bytes();
            let ptr = id.as_ptr();
            let len = id.len();
            unsafe {
                *out_ptr = ptr;
                *out_len = len;
            }
        }
        _ => unsafe {
            *out_ptr = ptr::null();
            *out_len = 0;
        },
    }
}

/// Reads out the data of the given input event.
///
/// Writes the `out_ptr` and `out_len` with the start pointer and length of the
/// input's data array. The data array is a raw byte array, whose format
/// depends on the source operator/node.
///
/// Writes a null pointer and length `0` if the given event is null or not an
/// input event, or when an input event has no associated data.
///
/// The raw-byte C API can only expose `UInt8` (and empty `Null`) payloads.
/// A payload of any other Arrow type (for example an `Int32`/`Float` array
/// from another node) also yields a null pointer and length `0` (and logs an
/// error), so a null result is not by itself proof that the message carried no
/// data. The same goes for a `UInt8` array with null slots: the bytes behind a
/// null are unspecified and this API has no way to report which slots were
/// null.
///
/// ## Safety
///
/// The `event` argument must be null or a dora event received through
/// [`dora_next_event`]. The event must be still valid, i.e., not
/// freed yet. The returned `out_ptr` must not be used after
/// freeing the `event`, since it points directly into the event's
/// memory.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn read_dora_input_data(
    event: *const (),
    out_ptr: *mut *const u8,
    out_len: *mut usize,
) {
    let event: Option<&Event> = unsafe { event.cast::<Event>().as_ref() };
    match event {
        // The payload is decoded from a self-describing Arrow IPC stream, so the
        // type is read from the array itself.
        Some(Event::Input { data, .. }) => match data.as_array().data_type() {
            dora_node_api::arrow_v59::datatypes::DataType::UInt8 => {
                // A zero-length payload carries no data. `values().as_ptr()`
                // returns a non-null, dangling-but-aligned pointer for an empty
                // buffer, so report it as "no data" (null pointer, length 0) to
                // honor the documented `out_ptr == NULL` contract and match the
                // `Null` arm below; otherwise expose the actual buffer.
                //
                // The shared `&[u8]` conversion (also behind the C operator
                // API's `dora_read_data`) refuses an array with null slots: the
                // bytes behind a null are unspecified and the caller cannot see
                // the validity bitmap, so it is reported as "no data" too
                // rather than read as if every byte were set.
                let (ptr, len) = match <&[u8]>::try_from(data) {
                    Ok([]) => (ptr::null(), 0),
                    Ok(values) => (values.as_ptr(), values.len()),
                    Err(err) => {
                        tracing::error!("read_dora_input_data: {err:#}");
                        (ptr::null(), 0)
                    }
                };
                unsafe {
                    *out_ptr = ptr;
                    *out_len = len;
                }
            }
            dora_node_api::arrow_v59::datatypes::DataType::Null => unsafe {
                *out_ptr = ptr::null();
                *out_len = 0;
            },
            other => {
                // The raw-byte C API only supports UInt8 payloads. For any
                // other Arrow type (a routine cross-language case, e.g. an
                // Int32/Float payload from another node) we cannot expose a
                // raw `u8` view without an Arrow-FFI escape hatch. Instead of
                // aborting the process via `todo!()`, signal "no data" to the
                // caller (out_ptr == NULL, out_len == 0) and log the type.
                tracing::error!(
                    "read_dora_input_data: unsupported input arrow type {other:?}; \
                     only UInt8 is supported by the raw-byte C API"
                );
                unsafe {
                    *out_ptr = ptr::null();
                    *out_len = 0;
                }
            }
        },
        _ => unsafe {
            *out_ptr = ptr::null();
            *out_len = 0;
        },
    }
}

/// Reads out the timestamp of the given input event from metadata.
///
/// Returns `0` if the given event is null or not an input event.
///
/// The value is the hybrid logical clock timestamp in NTP64 format, **not**
/// nanoseconds: a 32.32 fixed-point number whose upper 32 bits are whole
/// seconds since the UNIX epoch and whose lower 32 bits are the fraction of
/// a second in units of 2^-32 s. In nanoseconds since the epoch it is
/// `(ts >> 32) * 1e9 + (((ts & 0xFFFFFFFF) * 1e9) >> 32)` (integer math).
///
/// ## Safety
///
/// The `event` argument must be null or a dora event received through
/// [`dora_next_event`]. The event must be still valid, i.e., not
/// freed yet.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn read_dora_input_timestamp(event: *const ()) -> core::ffi::c_ulonglong {
    let event: Option<&Event> = unsafe { event.cast::<Event>().as_ref() };
    match event {
        Some(Event::Input { metadata, .. }) => metadata.timestamp().get_time().as_u64(),
        _ => 0,
    }
}

/// Frees the given dora event.
///
/// ## Safety
///
/// Only pointers created through [`dora_next_event`] are allowed
/// as arguments. Each context pointer must be freed exactly once. After
/// freeing, the pointer and all derived pointers must not be used anymore.
/// This also applies to the `read_dora_event_*` functions, which return
/// pointers into the original event structure.
///
/// Like `free(NULL)`, passing a null pointer is a no-op.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn free_dora_event(event: *mut c_void) {
    if event.is_null() {
        return;
    }
    let _: Box<Event> = unsafe { Box::from_raw(event.cast()) };
}

/// Sends the given output to subscribed dora nodes/operators.
///
/// The `id_ptr` and `id_len` fields must be the start pointer and length of an
/// UTF8-encoded string. The ID string must correspond to one of the node's
/// outputs specified in the dataflow YAML file.
///
/// The `data_ptr` and `data_len` fields must be the start pointer and length
/// a byte array. The dora API sends this data as-is, without any processing.
///
/// ## Safety
///
/// - The `id_ptr` and `id_len` fields must be the start pointer and length of an
///   UTF8-encoded string.
/// - The `data_ptr` and `data_len` fields must be the start pointer and length
///   a byte array.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dora_send_output(
    context: *mut c_void,
    id_ptr: *const u8,
    id_len: usize,
    data_ptr: *const u8,
    data_len: usize,
) -> c_int {
    match unsafe { try_send_output(context, id_ptr, id_len, data_ptr, data_len) } {
        Ok(()) => 0,
        Err(err) => {
            tracing::error!("{err:?}");
            -1
        }
    }
}

unsafe fn try_send_output(
    context: *mut c_void,
    id_ptr: *const u8,
    id_len: usize,
    data_ptr: *const u8,
    data_len: usize,
) -> eyre::Result<()> {
    if context.is_null() || id_ptr.is_null() {
        eyre::bail!("null pointer passed to dora_send_output");
    }
    let context: &mut DoraContext = unsafe { &mut *context.cast() };
    let id = std::str::from_utf8(unsafe { slice::from_raw_parts(id_ptr, id_len) })?;
    // Parse via `FromStr` instead of the panicking `From<String>`: an invalid
    // id (e.g. a typo containing a space) must surface as a `-1` return, not
    // unwind across the `extern "C"` boundary and abort the node process.
    // `DataId::from(String)` is documented as panicking on invalid characters
    // (see `libraries/message/src/id.rs`, `# Panics`).
    let output_id = id
        .parse::<dora_node_api::dora_core::config::DataId>()
        .map_err(|e| eyre::eyre!("invalid output id `{id}`: {e}"))?;
    let data = unsafe { data_slice(data_ptr, data_len) }?;
    Ok(context
        .node
        .send_output_raw(output_id, Default::default(), data.len(), |out| {
            out.copy_from_slice(data);
        })?)
}

/// Resolve a C `(ptr, len)` payload pair into a slice, accepting the standard
/// `(NULL, 0)` idiom for an empty message.
///
/// `slice::from_raw_parts` is UB when the pointer is null even for length 0
/// (the pointer must be non-null and well-aligned regardless of length), so an
/// empty payload must be handled without dereferencing the pointer. This
/// mirrors the operator FFI (`dora_send_operator_output`), which already
/// accepts `(NULL, 0)`; previously a C node emitting an empty output via the
/// idiomatic `dora_send_output(ctx, id, id_len, NULL, 0)` was rejected.
///
/// # Safety
///
/// When `data_len > 0`, `data_ptr` must point to `data_len` initialized bytes
/// valid for the duration of the returned borrow.
unsafe fn data_slice<'a>(data_ptr: *const u8, data_len: usize) -> eyre::Result<&'a [u8]> {
    if data_len == 0 {
        Ok(&[])
    } else if data_ptr.is_null() {
        eyre::bail!("dora_send_output: data_ptr is null with non-zero data_len");
    } else {
        Ok(unsafe { slice::from_raw_parts(data_ptr, data_len) })
    }
}

/// Sends a structured log message from a C node.
///
/// The `level_ptr`/`level_len` fields must point to a UTF-8 string containing
/// one of: "error", "warn", "info", "debug", "trace".
///
/// The `msg_ptr`/`msg_len` fields must point to a UTF-8 string with the log
/// message.
///
/// Returns 0 on success, -1 on error.
///
/// ## Safety
///
/// - The `context` argument must be a valid dora context from
///   [`init_dora_context_from_env`].
/// - The pointer/length pairs must describe valid UTF-8 byte slices.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn dora_log(
    context: *mut c_void,
    level_ptr: *const u8,
    level_len: usize,
    msg_ptr: *const u8,
    msg_len: usize,
) -> c_int {
    match unsafe { try_log(context, level_ptr, level_len, msg_ptr, msg_len) } {
        Ok(()) => 0,
        Err(err) => {
            tracing::error!("{err:?}");
            -1
        }
    }
}

unsafe fn try_log(
    context: *mut c_void,
    level_ptr: *const u8,
    level_len: usize,
    msg_ptr: *const u8,
    msg_len: usize,
) -> eyre::Result<()> {
    if context.is_null() || level_ptr.is_null() || msg_ptr.is_null() {
        eyre::bail!("null pointer passed to dora_log");
    }
    let context: &mut DoraContext = unsafe { &mut *context.cast() };
    let level = std::str::from_utf8(unsafe { slice::from_raw_parts(level_ptr, level_len) })?;
    let message = std::str::from_utf8(unsafe { slice::from_raw_parts(msg_ptr, msg_len) })?;
    context.node.log(level, message, None);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use dora_node_api::{
        DoraArray, Metadata,
        arrow_v59::array::{ArrayRef, Int32Array, UInt8Array},
        uhlc::HLC,
    };
    use std::sync::Arc;

    /// `read_dora_input_timestamp` returns NTP64, not nanoseconds; the
    /// integer conversion documented on it (and in `node_api.h`,
    /// `docs/api-c.md`) must match uhlc's own conversion of the same value.
    #[test]
    fn read_dora_input_timestamp_converts_to_nanos_as_documented() {
        let timestamp = HLC::default().new_timestamp();
        let event = Event::Input {
            id: "my_input".into(),
            metadata: Metadata::new(timestamp),
            data: DoraArray::from(Arc::new(UInt8Array::from(vec![1u8])) as ArrayRef),
        };
        let ts = unsafe { read_dora_input_timestamp((&event as *const Event).cast()) };

        let nanos = (ts >> 32) * 1_000_000_000 + (((ts & 0xFFFF_FFFF) * 1_000_000_000) >> 32);
        let expected = timestamp.get_time().to_duration().as_nanos() as u64;
        // uhlc rounds the sub-second part up, the documented formula down.
        assert!(expected.abs_diff(nanos) <= 1, "{nanos} vs {expected}");
        // And it is a plausible wall-clock time (after 2020), unlike the raw
        // value read as nanoseconds (~2^62, i.e. year 2116+).
        assert!(nanos > 1_577_836_800_000_000_000);
        assert!(ts > nanos);
    }

    /// A failed `init_dora_context_from_env` returns NULL, and C cleanup
    /// code commonly frees unconditionally (see
    /// `examples/cmake-dataflow/node-c-api/main.cc`). NULL must be a no-op
    /// for the free functions and end-of-stream for `dora_next_event`,
    /// not a null dereference.
    #[test]
    fn null_context_and_event_are_tolerated() {
        unsafe {
            assert!(dora_next_event(ptr::null_mut()).is_null());
            free_dora_event(ptr::null_mut());
            free_dora_context(ptr::null_mut());
        }
    }

    /// `dora_next_event` returns NULL once all event streams are closed, so
    /// a C loop that reads the event before checking for NULL passes NULL to
    /// the readers. They must read it as end of stream (a `Stop` with no
    /// input), not dereference it.
    #[test]
    fn readers_treat_a_null_event_as_end_of_stream() {
        let event: *const () = ptr::null();
        let sentinel: u8 = 0;
        let mut out_ptr: *const u8 = &sentinel;
        let mut out_len: usize = 42;
        unsafe {
            assert!(matches!(read_dora_event_type(event), EventType::Stop));
            read_dora_input_id(event, &mut out_ptr, &mut out_len);
        }
        assert!(out_ptr.is_null());
        assert_eq!(out_len, 0);

        let mut out_ptr: *const u8 = &sentinel;
        let mut out_len: usize = 42;
        unsafe {
            read_dora_input_data(event, &mut out_ptr, &mut out_len);
        }
        assert!(out_ptr.is_null());
        assert_eq!(out_len, 0);

        assert_eq!(unsafe { read_dora_input_timestamp(event) }, 0);
    }

    /// Regression test for #2030: a non-UInt8 input (e.g. Int32 from another
    /// node) must not abort the process. The caller should instead observe
    /// `out_ptr == NULL` and `out_len == 0`.
    #[test]
    fn read_dora_input_data_non_uint8_returns_null() {
        let array: ArrayRef = Arc::new(Int32Array::from(vec![1, 2, 3]));
        let event = Event::Input {
            id: "my_input".into(),
            metadata: Metadata::new(HLC::default().new_timestamp()),
            data: DoraArray::from(array),
        };
        let event_ptr: *const () = (&event as *const Event).cast();

        // Seed the out-params with non-null sentinels so we can prove the
        // function actually overwrites them to null/0 (rather than aborting).
        let sentinel: u8 = 0;
        let mut out_ptr: *const u8 = &sentinel;
        let mut out_len: usize = 42;
        unsafe {
            read_dora_input_data(event_ptr, &mut out_ptr, &mut out_len);
        }

        assert!(
            out_ptr.is_null(),
            "expected null out_ptr for non-UInt8 input"
        );
        assert_eq!(out_len, 0, "expected zero out_len for non-UInt8 input");
    }

    /// A `UInt8` input with null slots must report "no data": the bytes
    /// behind a null are unspecified and the C caller cannot see the validity
    /// bitmap, so exposing `values()` would hand it garbage as real data.
    #[test]
    fn read_dora_input_data_uint8_with_nulls_returns_null() {
        let array: ArrayRef = Arc::new(UInt8Array::from(vec![Some(1), None, Some(3)]));
        let event = Event::Input {
            id: "my_input".into(),
            metadata: Metadata::new(HLC::default().new_timestamp()),
            data: DoraArray::from(array),
        };
        let event_ptr: *const () = (&event as *const Event).cast();

        let sentinel: u8 = 0;
        let mut out_ptr: *const u8 = &sentinel;
        let mut out_len: usize = 42;
        unsafe {
            read_dora_input_data(event_ptr, &mut out_ptr, &mut out_len);
        }

        assert!(
            out_ptr.is_null(),
            "expected null out_ptr for UInt8 input with nulls"
        );
        assert_eq!(
            out_len, 0,
            "expected zero out_len for UInt8 input with nulls"
        );
    }

    /// An empty `UInt8` input payload (a node emitting a zero-length byte
    /// array) must report "no data" the same way the `Null` arm does: a null
    /// `out_ptr` and `out_len == 0`. `UInt8Array::values().as_ptr()` returns a
    /// non-null dangling pointer for an empty buffer, so without the explicit
    /// zero-length guard a caller following the documented `out_ptr == NULL`
    /// convention would misread the empty message as carrying data.
    #[test]
    fn read_dora_input_data_empty_uint8_returns_null() {
        let array: ArrayRef = Arc::new(UInt8Array::from(Vec::<u8>::new()));
        let event = Event::Input {
            id: "my_input".into(),
            metadata: Metadata::new(HLC::default().new_timestamp()),
            data: DoraArray::from(array),
        };
        let event_ptr: *const () = (&event as *const Event).cast();

        // Seed with non-null sentinels so we can prove the function overwrites them.
        let sentinel: u8 = 0;
        let mut out_ptr: *const u8 = &sentinel;
        let mut out_len: usize = 42;
        unsafe {
            read_dora_input_data(event_ptr, &mut out_ptr, &mut out_len);
        }

        assert!(
            out_ptr.is_null(),
            "expected null out_ptr for an empty UInt8 payload"
        );
        assert_eq!(
            out_len, 0,
            "expected zero out_len for an empty UInt8 payload"
        );
    }

    #[test]
    fn data_slice_accepts_null_zero_idiom() {
        // A C node sending an empty output: `dora_send_output(.., NULL, 0)`.
        let data =
            unsafe { data_slice(std::ptr::null(), 0) }.expect("(NULL, 0) is a valid empty payload");
        assert!(data.is_empty());
    }

    #[test]
    fn data_slice_rejects_null_with_nonzero_len() {
        let err = unsafe { data_slice(std::ptr::null(), 4) }
            .expect_err("null pointer with a non-zero length must be rejected");
        assert!(err.to_string().contains("null"), "got: {err}");
    }

    #[test]
    fn data_slice_reads_valid_pointer() {
        let buf = [1u8, 2, 3, 4];
        let data =
            unsafe { data_slice(buf.as_ptr(), buf.len()) }.expect("valid pointer yields a slice");
        assert_eq!(data, &buf);
    }
}
