use dora_core::{
    adjust_shared_library_path,
    config::{DataId, NodeId, OperatorId},
    descriptor::source_is_url,
};
use dora_download::download_file;
use dora_node_api::{Event, Parameter};
use dora_operator_api_types::{
    DoraDropOperator, DoraInitOperator, DoraInitResult, DoraOnEvent, DoraResult, DoraStatus,
    Metadata, OnEventResult, Output, SendOutput,
    safer_ffi::{
        closure::ArcDynFn1,
        layout::{self, CLayoutOf},
    },
};
use dora_runtime_api::{OperatorEvent, StopReason};
use eyre::{Context, Result, bail, eyre};
use libloading::Symbol;
use std::{
    collections::BTreeMap,
    ffi::c_void,
    panic::{AssertUnwindSafe, catch_unwind},
    path::Path,
    sync::Arc,
};
use tokio::sync::oneshot;
use tracing::{field, span};

pub fn run(
    _node_id: &NodeId,
    _operator_id: &OperatorId,
    source: &str,
    handle: super::RuntimeHandle,
    incoming_events: flume::Receiver<Event>,
    init_done: oneshot::Sender<Result<()>>,
) -> eyre::Result<libloading::Library> {
    // Kept for the lifecycle events reported after the operator loop returns;
    // `handle` itself moves into the operator below.
    let reporter = handle.clone();
    let path = if source_is_url(source) {
        let target_path = &Path::new("build");
        // try to download the shared library
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        rt.block_on(download_file(source, target_path, None))
            .wrap_err("failed to download shared library operator")?
    } else {
        adjust_shared_library_path(Path::new(source))?
    };

    let library = unsafe {
        libloading::Library::new(&path)
            .wrap_err_with(|| format!("failed to load shared library at `{}`", path.display()))?
    };

    let closure = AssertUnwindSafe(|| {
        let bindings = match Bindings::init(&library) {
            Ok(b) => b,
            Err(err) => {
                let err = err.wrap_err(format!(
                    "failed to init operator bindings from `{}`. \
                        On Windows, ensure that the shared library exports the required symbols \
                        (dora_init_operator, dora_drop_operator, dora_on_event).",
                    path.display()
                ));
                let _ = init_done.send(Err(eyre!("{err:?}")));
                return Err(err);
            }
        };

        let operator = SharedLibraryOperator {
            incoming_events,
            bindings,
            handle,
        };

        operator.run(init_done)
    });
    match catch_unwind(closure) {
        Ok(Ok(reason)) => {
            reporter.report(OperatorEvent::Finished { reason });
        }
        Ok(Err(err)) => {
            reporter.report(OperatorEvent::Error(err));
        }
        Err(panic) => {
            reporter.report(OperatorEvent::Panic(panic));
        }
    }

    // Hand the loaded library back to the caller instead of dropping (unloading)
    // it here.
    //
    // Historically this guarded exported Arrow arrays: they carry a `release`
    // callback pointing *into* this `.so`, the runtime's main loop held them,
    // and unloading first turned freeing one into a jump into unmapped memory
    // (SIGSEGV under a high output rate at shutdown). Since dora-rs/dora#2742
    // outputs are encoded into dora-owned samples on this thread and the arrays
    // never leave it, so that specific hazard is gone — but values whose vtable
    // lives in the `.so` can still be in flight when we return (an
    // `OperatorEvent::Panic` payload above is a `Box<dyn Any>` built inside it,
    // and `OperatorEvent::Finished` only means the channel slot was taken). The
    // caller keeps this mapped until the main loop has joined.
    Ok(library)
}

struct SharedLibraryOperator<'lib> {
    incoming_events: flume::Receiver<Event>,
    /// Sends outputs, encoding them on this thread (dora-rs/dora#2742).
    handle: super::RuntimeHandle,

    bindings: Bindings<'lib>,
}

impl SharedLibraryOperator<'_> {
    fn run(self, init_done: oneshot::Sender<Result<()>>) -> eyre::Result<StopReason> {
        let operator_context = {
            let DoraInitResult {
                result,
                operator_context,
            } = unsafe { (self.bindings.init_operator.init_operator)() };
            let raw = match result.error {
                Some(error) => {
                    let _ = init_done.send(Err(eyre!(error.to_string())));
                    bail!("init_operator failed: {}", *error)
                }
                None => operator_context,
            };
            OperatorContext {
                raw,
                drop_fn: self.bindings.drop_operator.clone(),
            }
        };

        let _ = init_done.send(Ok(()));

        let send_output_closure = Arc::new(move |output: Output| {
            let Output {
                id: output_id,
                data_array,
                schema,
                metadata: Metadata {
                    open_telemetry_context,
                },
            } = output;
            let parameters = output_parameters(&open_telemetry_context);

            let arrow_array = match unsafe { arrow::ffi::from_ffi(data_array, &schema) } {
                Ok(a) => dora_node_api::DoraArray::from_array(arrow::array::make_array(a)),
                Err(err) => return DoraResult::from_error(err.to_string()),
            };

            // `arrow_array` is only borrowed: it is encoded into a dora-owned
            // sample here and dropped at the end of this closure, on the
            // operator thread, so its `.so`-resident release callback never runs
            // on the runtime's event loop (dora-rs/dora#2742).
            // Parse the operator-supplied output id fallibly. `DataId::from`
            // panics on an invalid id (empty, a space, an empty path segment,
            // any char outside `[a-zA-Z0-9_./-]`), and this closure runs inside
            // the `extern "C"` send-output trampoline the operator calls — a
            // panic here would unwind across the FFI boundary and abort the
            // whole runtime process. An ordinary typo in an operator's
            // `send_output` id must surface as a returned error instead.
            let output_id = match String::from(output_id).parse::<DataId>() {
                Ok(id) => id,
                Err(err) => return DoraResult::from_error(format!("invalid output id: {err}")),
            };
            match self.handle.send_output(output_id, parameters, &arrow_array) {
                Ok(()) => DoraResult::SUCCESS,
                Err(err) => DoraResult::from_error(format!("{err}")),
            }
        });

        // `send_output_closure` is invariant across events, so build the FFI
        // `SendOutput` wrapper once and reuse it by reference each iteration
        // rather than cloning the `Arc` and reconstructing an `ArcDynFn1` per
        // event.
        let send_output = SendOutput {
            send_output: ArcDynFn1::new(send_output_closure),
        };

        let on_event = self
            .bindings
            .on_event
            .on_event
            .ok_or_else(|| eyre!("`dora_on_event` holds a null function pointer"))?;
        let reason = loop {
            #[allow(unused_mut)]
            let Ok(mut event) = self.incoming_events.recv() else {
                break StopReason::InputsClosed;
            };

            let span = span!(tracing::Level::TRACE, "on_event", input_id = field::Empty);
            let _enter = span.enter();
            // Add metadata context if we have a tracer and
            // incoming input has some metadata.
            #[cfg(feature = "telemetry")]
            if let Event::Input {
                id: input_id,
                metadata,
                ..
            } = &mut event
            {
                span.record("input_id", input_id.as_str());

                #[cfg(feature = "telemetry")]
                {
                    use dora_tracing::telemetry::{deserialize_context, serialize_context};
                    use tracing_opentelemetry::OpenTelemetrySpanExt;

                    let otel = metadata.open_telemetry_context();
                    let cx = deserialize_context(&otel);
                    span.set_parent(cx)
                        .context("failed to set parent span")
                        .unwrap_or_default();
                    let cx = span.context();
                    let string_cx = serialize_context(&cx);
                    metadata.parameters.insert(
                        dora_node_api::metadata::OPEN_TELEMETRY_CONTEXT.to_string(),
                        Parameter::String(string_cx),
                    );
                }
            }

            let mut operator_event = match event {
                Event::Stop(_) => dora_operator_api_types::RawEvent {
                    input: None,
                    input_closed: None,
                    stop: true,
                    error: None,
                },
                Event::Input {
                    id: input_id,
                    metadata,
                    data,
                } => {
                    let (data_array, schema) = arrow::ffi::to_ffi(&data.as_array().to_data())?;
                    let otel = metadata.open_telemetry_context();
                    let operator_input = dora_operator_api_types::Input {
                        id: String::from(input_id).into(),
                        data_array: Some(data_array),
                        schema,
                        metadata: Metadata {
                            open_telemetry_context: otel.into(),
                        },
                    };
                    dora_operator_api_types::RawEvent {
                        input: Some(Box::new(operator_input).into()),
                        input_closed: None,
                        stop: false,
                        error: None,
                    }
                }
                Event::InputClosed { id: input_id } => dora_operator_api_types::RawEvent {
                    input_closed: Some(input_id.to_string().into()),
                    input: None,
                    stop: false,
                    error: None,
                },
                Event::Reload { .. } => {
                    // Reloading shared lib operator is not supported. See: https://github.com/dora-rs/adora/pull/239#discussion_r1154313139
                    continue;
                }
                Event::InputRecovered { .. } => {
                    // The C ABI `RawEvent` has no way to express a recovered
                    // input; the operator just starts receiving inputs again.
                    continue;
                }
                Event::Error(err) => dora_operator_api_types::RawEvent {
                    error: Some(err.into()),
                    input_closed: None,
                    input: None,
                    stop: false,
                },
                other => {
                    tracing::warn!("unexpected event: {other:?}");
                    continue;
                }
            };

            // SAFETY: assumed, not checked: `dora_on_event` has exactly the
            // `DoraOnEvent` C signature (the operator ABI contract). The three
            // arguments are valid for the whole call: `operator_event` and
            // `send_output` are live locals borrowed for it, and
            // `operator_context.raw` is the context `dora_init_operator`
            // returned, dropped only after this loop.
            let raw_result = unsafe {
                on_event(
                    layout::into_raw(&mut operator_event),
                    layout::into_raw(&send_output),
                    layout::into_raw(operator_context.raw),
                )
            };
            // SAFETY: `raw_result` comes straight from the `on_event` call above
            // and is decoded exactly once.
            match unsafe { decode_on_event_result(raw_result) }? {
                DoraStatus::Continue => {}
                DoraStatus::Stop => break StopReason::ExplicitStop,
                DoraStatus::StopAll => break StopReason::ExplicitStopAll,
            }
        };
        Ok(reason)
    }
}

/// Decode what an operator's `on_event` returned, as its raw C layout.
///
/// The two fields are decoded separately, error first, so an operator error
/// is reported (and its string freed) even when `status` is also invalid —
/// the usual shape of a C operator that sets `result` and leaves `status`
/// uninitialized.
///
/// Checked here: the error pointer is null or aligned, and the status is one
/// of `DoraStatus`'s discriminants (a C operator can return any byte, since
/// the header declares `typedef uint8_t DoraStatus_t`, and reading another
/// one as the enum would be undefined behaviour).
///
/// # Safety
///
/// `raw` must come straight from an `on_event` call that follows the operator
/// ABI, so that a non-null `raw.result.error` is a live, Rust-allocated
/// `safer_ffi::String` whose ownership is handed to this function. It must
/// not be decoded again: `CLayoutOf<OnEventResult>` is `Copy`, and decoding a
/// copy would free that string twice.
unsafe fn decode_on_event_result(raw: CLayoutOf<OnEventResult>) -> Result<DoraStatus> {
    // SAFETY: `from_raw` runs `DoraResult`'s `is_valid` check before it
    // transmutes; that a non-null error is live and owned by us is the
    // caller's precondition (see `# Safety`).
    let DoraResult { error } = unsafe { layout::from_raw::<DoraResult>(raw.result) }
        .ok_or_else(|| eyre!("on_event returned a malformed (misaligned) error pointer"))?;
    if let Some(error) = error {
        bail!("on_event failed: {}", *error);
    }
    let raw_status = raw.status.discriminant;
    // SAFETY: `from_raw` rejects any byte that is not a `DoraStatus`
    // discriminant before it transmutes.
    unsafe { layout::from_raw::<DoraStatus>(raw.status) }.ok_or_else(|| {
        eyre!(
            "on_event returned invalid status {raw_status} (expected 0 = Continue, 1 = Stop, \
             or 2 = StopAll)"
        )
    })
}

struct OperatorContext<'lib> {
    raw: *mut c_void,
    drop_fn: Symbol<'lib, DoraDropOperator>,
}

impl Drop for OperatorContext<'_> {
    fn drop(&mut self) {
        let result = unsafe { (self.drop_fn.drop_operator)(self.raw) };
        // A panic in the operator's `Drop` is caught on the operator side and
        // returned here; log it rather than losing it (the runtime is already
        // tearing down, so there is nobody to propagate it to).
        if let Some(error) = result.error {
            tracing::warn!("failed to drop operator: {}", *error);
        }
    }
}

struct Bindings<'lib> {
    init_operator: Symbol<'lib, DoraInitOperator>,
    drop_operator: Symbol<'lib, DoraDropOperator>,
    /// Loaded as its C layout so the result can be validated before it is
    /// read as Rust types (see the call site).
    on_event: Symbol<'lib, CLayoutOf<DoraOnEvent>>,
}

impl<'lib> Bindings<'lib> {
    fn init(library: &'lib libloading::Library) -> Result<Self, eyre::Error> {
        let bindings = unsafe {
            Bindings {
                init_operator: library
                    .get(b"dora_init_operator")
                    .wrap_err("failed to get `dora_init_operator`")?,
                drop_operator: library
                    .get(b"dora_drop_operator")
                    .wrap_err("failed to get `dora_drop_operator`")?,
                on_event: library
                    .get(b"dora_on_event")
                    .wrap_err("failed to get `dora_on_event`")?,
            }
        };
        Ok(bindings)
    }
}

/// Metadata parameters for an operator output. Every operator API currently
/// passes an empty context, which carries nothing (`open_telemetry_context()`
/// reads a missing key as `""`) yet would cost an allocation and a map insert
/// per output plus an extra key on the wire, and would keep `send_output` from
/// attaching the current tracing context — so it is left out.
fn output_parameters(open_telemetry_context: &str) -> BTreeMap<String, Parameter> {
    let mut parameters = BTreeMap::new();
    if !open_telemetry_context.is_empty() {
        parameters.insert(
            dora_node_api::metadata::OPEN_TELEMETRY_CONTEXT.to_string(),
            Parameter::String(open_telemetry_context.to_owned()),
        );
    }
    parameters
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raw_result(result: DoraResult, status: u8) -> CLayoutOf<OnEventResult> {
        let mut raw = unsafe {
            layout::into_raw(OnEventResult {
                result,
                status: DoraStatus::Continue,
            })
        };
        raw.status.discriminant = status;
        raw
    }

    #[test]
    fn decode_accepts_only_the_declared_status_codes() {
        // SAFETY: built from a valid `OnEventResult` with no error, decoded once.
        let decode =
            |status| unsafe { decode_on_event_result(raw_result(DoraResult::SUCCESS, status)) };
        assert!(matches!(decode(0), Ok(DoraStatus::Continue)));
        assert!(matches!(decode(1), Ok(DoraStatus::Stop)));
        assert!(matches!(decode(2), Ok(DoraStatus::StopAll)));
        for invalid in [3, 7, u8::MAX] {
            let err = decode(invalid).unwrap_err().to_string();
            assert!(
                err.contains(&format!("invalid status {invalid}")),
                "unexpected error: {err}"
            );
        }
    }

    /// The usual C mistake: `result` set, `status` left uninitialized. The
    /// operator's error must win over the bad status (and be freed).
    #[test]
    fn decode_reports_the_operator_error_before_an_invalid_status() {
        let raw = raw_result(DoraResult::from_error("boom".into()), 0xCC);
        // SAFETY: `raw` owns a freshly allocated error and is decoded once.
        let err = unsafe { decode_on_event_result(raw) }
            .unwrap_err()
            .to_string();
        assert_eq!(err, "on_event failed: boom");
    }

    #[test]
    fn output_parameters_omit_an_empty_open_telemetry_context() {
        assert!(output_parameters("").is_empty());

        let parameters = output_parameters("traceparent:00-ab-cd-01");
        assert_eq!(
            parameters.get(dora_node_api::metadata::OPEN_TELEMETRY_CONTEXT),
            Some(&Parameter::String("traceparent:00-ab-cd-01".to_owned()))
        );
    }
}
