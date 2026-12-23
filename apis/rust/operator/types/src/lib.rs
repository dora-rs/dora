#![deny(elided_lifetimes_in_paths)] // required for safer-ffi
#![allow(improper_ctypes_definitions)]
#![deny(clippy::undocumented_unsafe_blocks)]

pub use arrow;
use dora_arrow_convert::{IntoArrow, internal::array_ref};
pub use safer_ffi;

use arrow::{
    array::Array,
    ffi::{FFI_ArrowArray, FFI_ArrowSchema},
};
use core::slice;
use safer_ffi::{
    char_p::{self, char_p_boxed},
    closure::ArcDynFn1,
    derive_ReprC, ffi_export,
};
use std::path::Path;

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
pub struct DoraInitOperator {
    pub init_operator: unsafe extern "C" fn() -> DoraInitResult,
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
#[derive(Debug)]
pub struct DoraInitResult {
    pub result: DoraResult,
    pub operator_context: *mut std::ffi::c_void,
}
#[derive_ReprC]
#[ffi_export]
#[repr(C)]
pub struct DoraDropOperator {
    pub drop_operator: unsafe extern "C" fn(operator_context: *mut std::ffi::c_void) -> DoraResult,
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
#[derive(Debug)]
pub struct DoraResult {
    /// The error message, or `None` (`NULL` in C) on success.
    ///
    /// The runtime frees it with the Rust allocator. From C, it must therefore be
    /// `NULL` or an error received from [`dora_send_operator_output`], which may
    /// be returned at most once. It must never point to memory that the operator
    /// allocated itself.
    pub error: Option<safer_ffi::boxed::Box<safer_ffi::String>>,
}

impl DoraResult {
    pub const SUCCESS: Self = Self { error: None };

    pub fn from_error(error: String) -> Self {
        Self {
            error: Some(Box::new(safer_ffi::String::from(error)).into()),
        }
    }

    pub fn into_result(self) -> Result<(), String> {
        match self.error {
            None => Ok(()),
            Some(error) => {
                let converted = safer_ffi::boxed::Box_::into(error);
                Err((*converted).into())
            }
        }
    }
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
pub struct DoraOnEvent {
    pub on_event: OnEventFn,
}

#[derive_ReprC]
#[ffi_export]
#[repr(transparent)]
pub struct OnEventFn(
    pub  unsafe extern "C" fn(
        event: &mut RawEvent,
        send_output: &SendOutput,
        operator_context: *mut std::ffi::c_void,
    ) -> OnEventResult,
);

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
#[derive(Debug)]
pub struct RawEvent {
    pub input: Option<safer_ffi::boxed::Box<Input>>,
    pub input_closed: Option<safer_ffi::String>,
    pub stop: bool,
    pub error: Option<safer_ffi::String>,
}

#[derive_ReprC]
#[repr(opaque)]
#[derive(Debug)]
pub struct Input {
    pub id: safer_ffi::String,
    pub data_array: Option<FFI_ArrowArray>,
    pub schema: FFI_ArrowSchema,
    pub metadata: Metadata,
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
#[derive(Debug)]
pub struct Metadata {
    pub open_telemetry_context: safer_ffi::String,
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
pub struct SendOutput {
    pub send_output: ArcDynFn1<DoraResult, Output>,
}

/// An output that an operator hands to the runtime through [`SendOutput`].
///
/// `data_array` and `schema` must form a matching Arrow C Data Interface pair. The
/// runtime imports them without validating the buffers against the schema, so a
/// mismatched pair makes it read out of bounds. [`dora_send_operator_output`] and
/// the Rust operator API uphold this. Code that builds an `Output` itself must
/// ensure it, even though the compiler does not ask for `unsafe` there.
#[derive_ReprC]
#[repr(opaque)]
#[derive(Debug)]
pub struct Output {
    pub id: safer_ffi::String,
    pub data_array: FFI_ArrowArray,
    pub schema: FFI_ArrowSchema,
    pub metadata: Metadata,
}

#[derive_ReprC]
#[ffi_export]
#[repr(C)]
#[derive(Debug)]
pub struct OnEventResult {
    pub result: DoraResult,
    pub status: DoraStatus,
}

/// What an operator wants the runtime to do after handling an event.
///
/// Returned from an operator's `on_event` handler (as part of
/// [`OnEventResult`]). The discriminants are part of the C ABI, so the
/// language-neutral runtimes (Python, shared-library) map their integer return
/// codes onto these values.
///
/// ```
/// use dora_operator_api_types::DoraStatus;
///
/// // The discriminants are the stable C-ABI codes the runtimes read back.
/// assert_eq!(DoraStatus::Continue as u8, 0);
/// assert_eq!(DoraStatus::Stop as u8, 1);
/// assert_eq!(DoraStatus::StopAll as u8, 2);
/// ```
#[derive_ReprC]
#[ffi_export]
#[derive(Debug)]
#[repr(u8)]
pub enum DoraStatus {
    /// Keep the operator running and deliver the next event.
    Continue = 0,
    /// Stop *this* operator: the runtime finishes it (flushing outputs and
    /// closing it down) while the rest of the dataflow keeps running.
    Stop = 1,
    /// Request that the *entire* dataflow stop, not just this operator.
    ///
    /// Note: this is not yet implemented — an operator that returns `StopAll`
    /// currently causes its runtime to report an error rather than tearing
    /// down the dataflow. Return [`Stop`](Self::Stop) to shut down just this
    /// operator.
    StopAll = 2,
}

/// Returns the id of `input` as a newly allocated NUL-terminated string.
///
/// From C: `input` must be the non-`NULL` `event->input` of the current
/// `dora_on_event` call. Free the result with [`dora_free_input_id`].
#[ffi_export]
pub fn dora_read_input_id(input: &Input) -> char_p_boxed {
    char_p::new(&*input.id)
}

/// Frees a string returned by [`dora_read_input_id`].
///
/// From C: pass exactly the non-`NULL` pointer that [`dora_read_input_id`]
/// returned, once. Do not write to the string before that: its allocation size
/// is recomputed from the position of the terminating NUL.
#[ffi_export]
pub fn dora_free_input_id(_input_id: char_p_boxed) {}

/// Read an input's data payload as a freshly-owned byte vector.
///
/// # Consume-on-read
///
/// This **mutates** `input`: the first call moves the payload out of `input`,
/// even if it then returns `None`. A second call on the same `input` returns
/// `None` (and logs a "double read?" note to stderr) rather than the same bytes
/// again. Read the data at most once per event.
///
/// # `None` cases
///
/// `None` is returned — never an error type — in every non-success case:
/// - the data was already taken by a previous call (see above);
/// - the Arrow FFI import of the payload failed;
/// - the payload is not supported by this raw-byte API, which reads only `UInt8`
///   payloads without null slots (a zero-length `UInt8` array reads back as an
///   empty vector with a non-null `ptr`). A payload of any other Arrow type —
///   including a metadata-only `()` payload, which is a null array, and an
///   `Int32`/`Float` array from another node — yields `None`, so a `None` result
///   is not by itself proof that the message carried no data.
///
/// Each of these logs a diagnostic to stderr.
///
/// # Ownership
///
/// The returned vector is an owned copy of the payload; free it with
/// [`dora_free_data`] when it is no longer needed. A `None` result reaches C
/// as a vector whose `ptr` is `NULL`; passing it to [`dora_free_data`] is a
/// no-op, so a caller may free every result unconditionally.
///
/// # Safety
///
/// `input` must be an `Input` handed to the operator by the dora runtime
/// (e.g. the `input` of a `RawEvent`), not one assembled by the caller.
/// Its `data_array` and `schema` must form a matching Arrow C Data Interface
/// pair: arrow imports them without validating the buffers against the
/// schema, so a mismatched pair (e.g. a `BooleanArray` exported with a
/// `UInt8` schema) makes this function read out of bounds. `Input`'s fields
/// are public, so safe Rust code can build such a pair; this precondition is
/// why the function is `unsafe`.
///
/// From C and C++, `input` must be the non-`NULL` `event->input` of the current
/// `dora_on_event` call (it is `NULL` for every event that is not an input). It
/// must not be used after that call returns, nor by two threads at the same
/// time. The runtime guarantees that such an input is a matching Arrow pair.
#[ffi_export]
pub unsafe fn dora_read_data(input: &mut Input) -> Option<safer_ffi::Vec<u8>> {
    // `eprintln!`, not `tracing::error!`: this function is compiled into the
    // user's operator `.so`, which statically links its own copy of the
    // `tracing` crate — a separate `GLOBAL_DISPATCH` from the one the dora
    // binary initializes in its own process image. Without dynamic symbol
    // export (which dora's build does not set up), events raised here would
    // hit an uninitialized dispatcher and be silently dropped by tracing's
    // no-subscriber default, defeating the point of this diagnostic.
    // `eprintln!` writes straight to the process's stderr fd, unaffected by
    // which copy of `tracing` compiled it in.
    let Some(data_array) = input.data_array.take() else {
        eprintln!("dora_read_data: input data already taken (double read?)");
        return None;
    };
    // SAFETY: the caller guarantees (see `# Safety`) that `input` came from
    // the runtime, which exports `data_array` and `schema` together from one
    // valid Arrow array, so they describe the same, live buffers.
    let data = match unsafe { arrow::ffi::from_ffi(data_array, &input.schema) } {
        Ok(data) => data,
        Err(err) => {
            eprintln!("dora_read_data: arrow FFI import failed: {err}");
            return None;
        }
    };
    let array = dora_arrow_convert::internal::from_array_data(data);
    let bytes: &[u8] = match TryFrom::try_from(&array) {
        Ok(bytes) => bytes,
        Err(err) => {
            eprintln!("dora_read_data: unsupported input arrow type: {err}");
            return None;
        }
    };
    Some(bytes.to_owned().into())
}

/// Free a vector returned by [`dora_read_data`], exactly once.
///
/// Like `free(NULL)`, a vector whose `ptr` is `NULL` (the `None` result of
/// [`dora_read_data`]) is accepted and ignored.
//
// The parameter is an `Option` so that the null case is a valid value: as a
// plain `Vec`, `ffi_export` treats a null `ptr` as an invalid bit pattern,
// which panics (an abort across the C boundary) in debug builds and is
// undefined behavior in release builds. The C layout is the same either way.
#[ffi_export]
pub fn dora_free_data(_data: Option<safer_ffi::Vec<u8>>) {}

/// Send an output from a C/C++ operator.
///
/// # Safety
///
/// - `send_output` must be the non-null pointer passed to the current
///   `dora_on_event` call, and must not be used after that call returns.
/// - `id` must be a non-null pointer to a null-terminated string. An `id` that
///   is not valid UTF-8 is rejected with an error.
/// - If `data_len > 0`, then `data_ptr` must be a non-null, well-aligned
///   pointer to `data_len` bytes of initialized memory, and that memory
///   must not be mutated for the duration of this call.
/// - If `data_len == 0`, then `data_ptr` may be null — the empty-data
///   case is handled explicitly to match the C idiom of passing
///   `(NULL, 0)` for zero-length messages.
///
/// This function parallels `dora_send_output` in `apis/c/node/src/lib.rs`,
/// which has had a null check since its introduction. Adding the
/// equivalent here closes the gap found during the 2026-04-08 unsafe
/// audit.
#[ffi_export]
pub unsafe fn dora_send_operator_output(
    send_output: &SendOutput,
    id: safer_ffi::char_p::char_p_ref<'_>,
    data_ptr: *const u8,
    data_len: usize,
) -> DoraResult {
    let result = || {
        // Handle the C convention (NULL, 0) for empty messages without UB.
        // `slice::from_raw_parts(null, 0)` is UB in Rust even though the
        // slice is empty — the pointer must be non-null and well-aligned
        // regardless of the length.
        let data: &[u8] = if data_len == 0 {
            &[]
        } else if data_ptr.is_null() {
            return Err(
                "dora_send_operator_output: data_ptr is null with non-zero data_len".to_string(),
            );
        } else {
            // SAFETY: `data_ptr` is non-null (checked above) and, per the
            // `# Safety` contract, readable for `data_len` bytes that nobody
            // mutates during this call. The slice is copied before we return.
            unsafe { slice::from_raw_parts(data_ptr, data_len) }
        };
        // `char_p_ref::to_str` skips UTF-8 validation (`from_utf8_unchecked`),
        // and the `ffi_export` shim does not check for it either, so a non-UTF-8 id
        // from C would build an invalid `str`. Validate it like the C node
        // API's `dora_send_output` does.
        let id = std::str::from_utf8(id.to_bytes())
            .map_err(|err| format!("dora_send_operator_output: id is not valid UTF-8: {err}"))?;
        let arrow_data = data.to_owned().into_arrow();
        let (data_array, schema) =
            arrow::ffi::to_ffi(&array_ref(&arrow_data).to_data()).map_err(|err| err.to_string())?;
        let output = Output {
            id: id.to_owned().into(),
            data_array,
            schema,
            metadata: Metadata {
                open_telemetry_context: String::new().into(), // TODO
            },
        };
        Result::<_, String>::Ok(output)
    };
    match result() {
        Ok(output) => send_output.send_output.call(output),
        Err(error) => DoraResult {
            error: Some(Box::new(safer_ffi::String::from(error)).into()),
        },
    }
}

pub fn generate_headers(target_file: &Path) -> ::std::io::Result<()> {
    ::safer_ffi::headers::builder()
        .to_file(target_file)?
        .generate()
}

#[cfg(test)]
mod tests {
    use super::*;
    use arrow::array::Int32Array;

    fn test_input(array: arrow::array::ArrayRef) -> Input {
        let (data_array, schema) = arrow::ffi::to_ffi(&array.to_data()).unwrap();
        Input {
            id: "my_input".to_owned().into(),
            data_array: Some(data_array),
            schema,
            metadata: Metadata {
                open_telemetry_context: String::new().into(),
            },
        }
    }

    /// Regression test for the C/C++ operator API twin of #2030: a
    /// non-`UInt8` input (e.g. Int32 from another node) must not abort the
    /// process or panic. The caller should instead observe `None`.
    #[test]
    fn dora_read_data_non_uint8_returns_none() {
        let array: arrow::array::ArrayRef = std::sync::Arc::new(Int32Array::from(vec![1, 2, 3]));
        let mut input = test_input(array);

        // SAFETY: `test_input` exports `data_array` and `schema` together
        // from one array, as the runtime does.
        assert!(unsafe { dora_read_data(&mut input) }.is_none());
    }

    /// A second read on the same `Input` (its `data_array` already taken)
    /// must not panic either.
    #[test]
    fn dora_read_data_double_read_returns_none() {
        let array: arrow::array::ArrayRef =
            std::sync::Arc::new(arrow::array::UInt8Array::from(vec![1u8, 2, 3]));
        let mut input = test_input(array);

        // SAFETY: as above, `test_input` builds a matching pair.
        assert!(unsafe { dora_read_data(&mut input) }.is_some());
        // SAFETY: as above.
        assert!(unsafe { dora_read_data(&mut input) }.is_none());
    }
    /// C code frees every `dora_read_data` result, including the `None` one
    /// (a `NULL` `ptr`) returned for a timer tick or a non-`UInt8` payload.
    /// That must be a no-op through the exported C symbol, not an invalid
    /// argument (an abort in debug builds, UB in release builds).
    #[test]
    fn dora_free_data_accepts_the_none_result() {
        type CVec = safer_ffi::layout::CLayoutOf<Option<safer_ffi::Vec<u8>>>;
        unsafe extern "C" {
            #[link_name = "dora_free_data"]
            fn c_dora_free_data(data: CVec);
        }

        let array: arrow::array::ArrayRef = std::sync::Arc::new(Int32Array::from(vec![1, 2, 3]));
        // SAFETY: `test_input` builds a matching pair, as the runtime does.
        let none = unsafe { dora_read_data(&mut test_input(array)) };
        assert!(none.is_none());
        // SAFETY: as above.
        let some = unsafe {
            dora_read_data(&mut test_input(std::sync::Arc::new(
                arrow::array::UInt8Array::from(vec![1u8, 2, 3]),
            )))
        };
        assert!(some.is_some());

        // SAFETY: both values come from `dora_read_data` and are freed once. The
        // declared signature matches the `ffi_export` of `dora_free_data`.
        unsafe {
            c_dora_free_data(safer_ffi::layout::into_raw(none));
            c_dora_free_data(safer_ffi::layout::into_raw(some));
        }
    }

    /// A non-UTF-8 output id from C must be rejected with an error before
    /// the output reaches the runtime, instead of being turned into an
    /// invalid `str` (UB).
    #[test]
    fn dora_send_operator_output_rejects_non_utf8_id() {
        use safer_ffi::{char_p::char_p_ref, closure::ArcDynFn1};
        use std::sync::{
            Arc,
            atomic::{AtomicUsize, Ordering},
        };

        let sent = Arc::new(AtomicUsize::new(0));
        let send_output = SendOutput {
            send_output: ArcDynFn1::new(Arc::new({
                let sent = sent.clone();
                move |_output| {
                    sent.fetch_add(1, Ordering::SeqCst);
                    DoraResult::SUCCESS
                }
            })),
        };
        // SAFETY: every `bytes` passed below is a `'static` NUL-terminated string.
        let id_of = |bytes: &'static [u8]| unsafe {
            char_p_ref::from_ptr_unchecked(std::ptr::NonNull::from(&bytes[0]))
        };

        // SAFETY: `send_output` outlives the call, and the pointer/length pair
        // describes a live one-byte array.
        let result = unsafe {
            dora_send_operator_output(&send_output, id_of(b"\xffout\0"), [1u8].as_ptr(), 1)
        };
        let error = result.error.expect("non-UTF-8 id must be rejected");
        assert!(error.contains("not valid UTF-8"), "{}", &**error);
        assert_eq!(sent.load(Ordering::SeqCst), 0, "nothing may be sent");

        // SAFETY: as above.
        let result =
            unsafe { dora_send_operator_output(&send_output, id_of(b"out\0"), [1u8].as_ptr(), 1) };
        assert!(result.error.is_none());
        assert_eq!(sent.load(Ordering::SeqCst), 1);
    }
}
