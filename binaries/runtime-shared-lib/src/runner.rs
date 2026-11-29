use dora_core::{
    adjust_shared_library_path,
    config::{DataId, NodeId, OperatorId},
    descriptor::source_is_url,
};
use dora_download::download_file;
use dora_node_api::{Event, Parameter};
use dora_operator_api_types::{
    DoraDropOperator, DoraInitOperator, DoraInitResult, DoraOnEvent, DoraResult, DoraStatus,
    Metadata, OnEventResult, Output, RawEvent, SendOutput, safer_ffi::closure::ArcDynFn1,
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

            let RawOnEventResult {
                result: DoraResult { error },
                status,
            } = unsafe {
                (self.bindings.on_event.on_event)(
                    &mut operator_event,
                    &send_output,
                    operator_context.raw,
                )
            };
            match error {
                Some(error) => bail!("on_event failed: {}", *error),
                None => match status_from_raw(status)? {
                    DoraStatus::Continue => {}
                    DoraStatus::Stop => break StopReason::ExplicitStop,
                    DoraStatus::StopAll => break StopReason::ExplicitStopAll,
                },
            }
        };
        Ok(reason)
    }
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
    on_event: Symbol<'lib, RawDoraOnEvent>,
}

/// [`DoraOnEvent`] as the runner loads it from the operator library: the same
/// layout, but `on_event` returns a [`RawOnEventResult`].
#[repr(C)]
struct RawDoraOnEvent {
    on_event: unsafe extern "C" fn(
        event: &mut RawEvent,
        send_output: &SendOutput,
        operator_context: *mut c_void,
    ) -> RawOnEventResult,
}

/// [`OnEventResult`] with `status` as the plain byte the C ABI declares
/// (`typedef uint8_t DoraStatus_t`). Read as a [`DoraStatus`], a byte outside
/// its discriminants from a C operator would be undefined behaviour (safer_ffi
/// does not check what Rust reads back from a C function pointer), so it is
/// validated by [`status_from_raw`] instead.
#[repr(C)]
struct RawOnEventResult {
    result: DoraResult,
    status: u8,
}

// The raw types must stay layout-compatible with the ones the operator
// libraries are built against.
const _: () = {
    use std::mem::{align_of, offset_of, size_of};
    assert!(size_of::<DoraStatus>() == size_of::<u8>());
    assert!(size_of::<RawOnEventResult>() == size_of::<OnEventResult>());
    assert!(align_of::<RawOnEventResult>() == align_of::<OnEventResult>());
    assert!(offset_of!(RawOnEventResult, status) == offset_of!(OnEventResult, status));
    assert!(size_of::<RawDoraOnEvent>() == size_of::<DoraOnEvent>());
};

/// Map the status byte an operator returned onto a [`DoraStatus`], rejecting
/// a value that is not one of its discriminants.
fn status_from_raw(raw: u8) -> Result<DoraStatus> {
    match raw {
        0 => Ok(DoraStatus::Continue),
        1 => Ok(DoraStatus::Stop),
        2 => Ok(DoraStatus::StopAll),
        other => bail!(
            "on_event returned invalid status {other} (expected 0 = Continue, 1 = Stop, \
             or 2 = StopAll)"
        ),
    }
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

    #[test]
    fn status_from_raw_accepts_only_the_declared_discriminants() {
        assert!(matches!(status_from_raw(0), Ok(DoraStatus::Continue)));
        assert!(matches!(status_from_raw(1), Ok(DoraStatus::Stop)));
        assert!(matches!(status_from_raw(2), Ok(DoraStatus::StopAll)));
        for invalid in [3, 7, u8::MAX] {
            let err = status_from_raw(invalid).unwrap_err();
            assert!(
                err.to_string()
                    .contains(&format!("invalid status {invalid}")),
                "unexpected error: {err}"
            );
        }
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
