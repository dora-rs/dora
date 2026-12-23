//! Low-level FFI entry points backing the [`register_operator!`] macro.
//!
//! [`register_operator!`] generates the three `extern "C"` shims the dora
//! runtime calls — `dora_init_operator`, `dora_drop_operator`, and
//! `dora_on_event` — and forwards each to the matching function here,
//! monomorphized for the user's operator type. These functions are `unsafe`
//! because they move ownership of the operator across the C ABI boundary as a
//! raw `*mut c_void`; user code should never call them directly.
//!
//! [`register_operator!`]: crate::register_operator

use crate::{DoraOperator, DoraOutputSender, DoraStatus, Event};
use dora_operator_api_types::{
    DoraInitResult, DoraResult, OnEventResult, RawEvent, SendOutput, arrow,
};
use std::ffi::c_void;

/// Construct the operator (`O::default()`), box it, and hand ownership back to
/// the runtime as an opaque `operator_context` pointer.
///
/// # Safety
///
/// Calling this has no precondition; the obligations are on the returned
/// `operator_context`, which points to a leaked `Box<O>`. It may only be passed
/// to [`dora_on_event::<O>`] and [`dora_drop_operator::<O>`] with the same `O`,
/// to the latter at most once, and must not be used after that. Unless `O` is
/// `Send`, those calls must happen on the thread that called this function. The
/// operator is leaked if it is never dropped.
///
/// A panic in `O::default()` is caught and reported as an init error with a
/// null `operator_context`, like a panic in [`dora_on_event`]: this function is
/// called straight from the generated `extern "C"` shim, where an unwinding
/// panic would abort the whole runtime process.
pub unsafe fn dora_init_operator<O: DoraOperator>() -> DoraInitResult {
    match std::panic::catch_unwind(O::default) {
        Ok(operator) => {
            let ptr: *mut O = Box::leak(Box::new(operator));
            let operator_context: *mut c_void = ptr.cast();
            DoraInitResult {
                result: DoraResult { error: None },
                operator_context,
            }
        }
        Err(panic) => DoraInitResult {
            result: panic_error("init", &*panic),
            operator_context: std::ptr::null_mut(),
        },
    }
}

/// Reclaim and drop the operator behind `operator_context`.
///
/// # Safety
///
/// `operator_context` must be a pointer previously returned by
/// [`dora_init_operator::<O>`] for the same `O`, and must not have been dropped
/// already. Unless `O` is `Send`, this must run on the thread that called
/// [`dora_init_operator`]. After this call the pointer is dangling and must not be
/// reused.
///
/// A panic in `O`'s `Drop` impl is caught and reported as an error rather than
/// unwinding across the C ABI boundary (see [`dora_init_operator`]).
pub unsafe fn dora_drop_operator<O>(operator_context: *mut c_void) -> DoraResult {
    let raw: *mut O = operator_context.cast();
    // SAFETY: per the `# Safety` contract, `raw` is the pointer that
    // `dora_init_operator::<O>` leaked from a `Box<O>`, and it has not been
    // dropped yet, so we take back the only ownership of it.
    let operator = unsafe { Box::from_raw(raw) };
    // `AssertUnwindSafe` is sound: the operator is consumed here, so nothing
    // can observe it in a broken state after a panic.
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || drop(operator))) {
        Ok(()) => DoraResult { error: None },
        Err(panic) => panic_error("drop", &*panic),
    }
}

/// Dispatch one runtime event to the operator's [`DoraOperator::on_event`].
///
/// A panic in the user's `on_event` is caught and reported as an operator error
/// (with `DoraStatus::Stop`) rather than being allowed to unwind across the C
/// ABI boundary, which would abort the process.
///
/// # Safety
///
/// `operator_context` must be a valid pointer returned by
/// [`dora_init_operator::<O>`] for the same `O` and not yet dropped, and no other
/// call may use it at the same time. Unless `O` is `Send` (which [`DoraOperator`]
/// does not require), this must run on the thread that called
/// [`dora_init_operator`]. If `event.input` is set, its `data_array` and
/// `schema` must form a matching Arrow C Data Interface pair, because arrow
/// imports them without validating the buffers against the schema.
pub unsafe fn dora_on_event<O: DoraOperator>(
    event: &mut RawEvent,
    send_output: &SendOutput,
    operator_context: *mut std::ffi::c_void,
) -> OnEventResult {
    let mut output_sender = DoraOutputSender(send_output);

    // SAFETY: per the `# Safety` contract, `operator_context` points to a live
    // `O` that nothing else uses during this call.
    let operator: &mut O = unsafe { &mut *operator_context.cast() };

    let event_variant = if let Some(input) = &mut event.input {
        let Some(data_array) = input.data_array.take() else {
            return OnEventResult {
                result: DoraResult::from_error("data already taken".to_string()),
                status: DoraStatus::Continue,
            };
        };
        // SAFETY: the caller guarantees (see `# Safety`) that `data_array` and
        // `schema` are a matching pair.
        let data = unsafe { arrow::ffi::from_ffi(data_array, &input.schema) };

        match data {
            Ok(data) => Event::Input {
                id: &input.id,
                metadata: &input.metadata,
                data: dora_arrow_convert::internal::from_array_data(data),
            },
            Err(err) => Event::InputParseError {
                id: &input.id,
                error: format!("{err}"),
            },
        }
    } else if let Some(input_id) = &event.input_closed {
        Event::InputClosed { id: input_id }
    } else if event.stop {
        Event::Stop
    } else if let Some(error) = &event.error {
        // A runner that sets `RawEvent::error` for a stream-level error gets it
        // dispatched to the operator like `InputParseError` rather than
        // dropped — it used to fall through to the "unknown event" arm below
        // and vanish silently. (The dora runtime currently exits on such an
        // error instead of forwarding it; see `Event::Error`.)
        Event::Error { error }
    } else {
        // ignore unknown events
        return OnEventResult {
            result: DoraResult { error: None },
            status: DoraStatus::Continue,
        };
    };
    // Catch a panic in the user's `on_event`: this function is called directly
    // from the generated `extern "C" fn dora_on_event`, and unwinding across
    // that boundary is a forced process abort. Report it as an operator error
    // instead (dora-rs/dora#2027). The runtime treats any `error` as fatal
    // regardless of `status`, so the `Stop` below just matches the normal
    // error path. `AssertUnwindSafe` is fine here because the operator receives no
    // further event after an error. Only its `Drop` impl still runs on the
    // possibly half-updated state, and a panic there is caught too.
    //
    // Caveats: this only protects under `panic = "unwind"` (the default) — an
    // operator dylib built with `panic = "abort"` aborts before the unwind is
    // caught. The default panic hook still prints to stderr in addition to the
    // structured error returned here.
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        operator.on_event(&event_variant, &mut output_sender)
    }));
    match result {
        Ok(Ok(status)) => OnEventResult {
            result: DoraResult { error: None },
            status,
        },
        Ok(Err(error)) => OnEventResult {
            result: DoraResult::from_error(error),
            status: DoraStatus::Stop,
        },
        Err(panic) => OnEventResult {
            result: panic_error("on_event", &*panic),
            status: DoraStatus::Stop,
        },
    }
}

/// Report a panic caught in the operator's `stage` as a [`DoraResult`] error.
fn panic_error(stage: &str, panic: &(dyn std::any::Any + Send)) -> DoraResult {
    DoraResult::from_error(format!(
        "operator {stage} panicked: {}",
        panic_message(panic)
    ))
}

/// Extract a human-readable message from a caught panic payload.
fn panic_message(panic: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = panic.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = panic.downcast_ref::<String>() {
        s.clone()
    } else {
        "<non-string panic payload>".to_string()
    }
}
