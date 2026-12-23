//! The operator API is a framework to implement dora operators.
//! The implemented operator will be managed by `dora`.
//!
//! This framework enable us to make optimisation and provide advanced features.
//! It is the recommended way of using `dora`.
//!
//! An operator requires to be registered and implement the `DoraOperator` trait.
//! It is composed of an `on_event` method that defines the behaviour
//! of the operator when there is an event such as receiving an input for example.
//!
//! See [`register_operator!`] for a complete operator, and
//! `examples/multiple-daemons/operator` in the dora repository for one used
//! in a dataflow.
//!

#![allow(clippy::missing_safety_doc)]

use dora_arrow_convert::internal::array_ref;
pub use dora_arrow_convert::{DoraArray, IntoArrow, into_vec};
/// Exports a [`DoraOperator`] type as a shared-library operator.
///
/// The dataflow runtime loads an operator's shared library and calls the
/// C functions `dora_init_operator`, `dora_on_event` and `dora_drop_operator`
/// in it. Invoke this macro once, at the top level of the crate, with the
/// operator type, to generate them:
///
/// - `dora_init_operator` creates the operator with [`Default::default`],
/// - `dora_on_event` passes each [`Event`] to [`DoraOperator::on_event`],
/// - `dora_drop_operator` drops the operator when the runtime is done with it.
///
/// On Windows it also marks the three functions for export from a DLL.
///
/// The crate must be built as a `cdylib` (`crate-type = ["cdylib"]` in its
/// `Cargo.toml`), and the dataflow lists the built library under a node's
/// `operators`, as `shared-library: <path>`.
///
/// The functions have fixed, unmangled names, so a library holds only one
/// operator: invoking the macro twice in a crate fails to compile.
///
/// # Example
///
/// ```
/// use dora_operator_api::{
///     DoraOperator, DoraOutputSender, DoraStatus, Event, register_operator,
/// };
///
/// #[derive(Default)]
/// struct Passthrough;
///
/// impl DoraOperator for Passthrough {
///     fn on_event(
///         &mut self,
///         event: &Event,
///         output_sender: &mut DoraOutputSender,
///     ) -> Result<DoraStatus, String> {
///         match event {
///             Event::Input { id, data, .. } if *id == "in" => {
///                 output_sender.send("out", data.clone())?;
///                 Ok(DoraStatus::Continue)
///             }
///             Event::Stop => Ok(DoraStatus::Stop),
///             _ => Ok(DoraStatus::Continue),
///         }
///     }
/// }
///
/// register_operator!(Passthrough);
/// ```
pub use dora_operator_api_macros::register_operator;
pub use dora_operator_api_types as types;
pub use types::DoraStatus;
use types::{Metadata, Output, SendOutput, arrow};

/// dora's **internal** Arrow major, re-exported under a name that states it.
///
/// Enabled by the `arrow-v59` feature, which also unlocks
/// [`DoraArray::as_array`] / [`DoraArray::from_array`] and `IntoArrow for
/// ArrayRef`. Together they are what lets an operator read and send a typed
/// Arrow array:
///
/// ```
/// use dora_operator_api::{Event, arrow_v59::array::ArrayRef};
///
/// fn handle(event: &Event) {
///     if let Event::Input { data, .. } = event {
///         let array: &ArrayRef = data.as_array();
///         println!("received {} rows", array.len());
///     }
/// }
/// ```
///
/// This is deliberately not a bare `pub use arrow;`, for the same reason
/// `dora_node_api::arrow_v59` is not: an unversioned re-export changes meaning
/// silently when dora bumps its internal major, whereas `arrow_v59` either
/// resolves or does not.
#[cfg(feature = "arrow-v59")]
pub use types::arrow as arrow_v59;

pub mod raw;

/// An event delivered to an operator's [`DoraOperator::on_event`] callback.
///
/// The dataflow runtime dispatches one `Event` per occurrence: a received
/// input, a failed input decode, an input that will produce no more data, a
/// runtime error on the event stream, or a request to shut down. The enum is
/// `#[non_exhaustive]`, so implementations must include a catch-all arm to stay
/// forward-compatible with future variants.
#[derive(Debug)]
#[non_exhaustive]
pub enum Event<'a> {
    /// A new input arrived on one of the operator's declared inputs.
    Input {
        /// The input id, as declared in the dataflow YAML.
        id: &'a str,
        /// Metadata associated with this input (e.g. OpenTelemetry context).
        metadata: &'a types::Metadata,
        /// The Arrow-encoded payload.
        data: DoraArray,
    },
    /// The payload for an input could not be decoded into an Arrow array.
    ///
    /// The input id and a human-readable description are provided so the
    /// operator can log or surface the failure.
    InputParseError {
        /// The input id whose payload failed to decode.
        id: &'a str,
        /// A human-readable description of the decode failure.
        error: String,
    },
    /// An input was closed: its source finished, so no further `Input` events
    /// will be delivered for this id.
    InputClosed {
        /// The input id that was closed.
        id: &'a str,
    },
    /// The runtime requested a graceful shutdown. The operator should finish
    /// any pending work and return [`DoraStatus::Stop`].
    Stop,
    /// An error on the event stream itself, as opposed to
    /// [`InputParseError`](Event::InputParseError), which is tied to a specific
    /// input id.
    ///
    /// The dora runtime does not deliver this event today: when its own event
    /// stream reports an error (a payload that could not be deserialized, a
    /// fatal stream failure, …) it treats the error as fatal and exits, which
    /// stops every operator of the node, before any operator sees it. The
    /// variant is kept so an operator that matches on it keeps compiling and
    /// is ready if the runtime starts forwarding non-fatal stream errors.
    Error {
        /// A human-readable description of the error.
        error: &'a str,
    },
}

/// Trait implemented by every dora operator.
///
/// An operator is driven by the dataflow runtime: it is constructed via
/// [`Default`] and then receives a stream of [`Event`]s through
/// [`on_event`](DoraOperator::on_event), sending outputs back through the
/// [`DoraOutputSender`]. Register your implementation with the
/// [`register_operator!`](crate::register_operator) macro so the runtime can
/// load it.
///
/// # Example
///
/// ```
/// use dora_operator_api::{DoraOperator, DoraOutputSender, DoraStatus, Event, IntoArrow};
///
/// #[derive(Default)]
/// struct ExampleOperator {
///     ticks: u64,
/// }
///
/// impl DoraOperator for ExampleOperator {
///     fn on_event(
///         &mut self,
///         event: &Event,
///         output_sender: &mut DoraOutputSender,
///     ) -> Result<DoraStatus, String> {
///         match event {
///             Event::Input { id, .. } if *id == "tick" => {
///                 self.ticks += 1;
///                 output_sender.send("count", self.ticks.into_arrow())?;
///                 Ok(DoraStatus::Continue)
///             }
///             Event::InputParseError { id, error } => {
///                 Err(format!("failed to parse input `{id}`: {error}"))
///             }
///             Event::Stop => Ok(DoraStatus::Stop),
///             // Ignore other inputs, input-closed notifications, and any
///             // future (non_exhaustive) variants.
///             _ => Ok(DoraStatus::Continue),
///         }
///     }
/// }
/// ```
pub trait DoraOperator: Default {
    /// Handle a single [`Event`].
    ///
    /// Return [`DoraStatus::Continue`] to keep running or [`DoraStatus::Stop`]
    /// to shut this operator down (the rest of the dataflow keeps running).
    /// [`DoraStatus::StopAll`] is reserved for stopping the whole dataflow but
    /// is not yet implemented — see its documentation. Returning `Err` reports
    /// a fatal error to the runtime and stops the operator.
    #[allow(clippy::result_unit_err)] // we use a () error type only for testing
    fn on_event(
        &mut self,
        event: &Event,
        output_sender: &mut DoraOutputSender,
    ) -> Result<DoraStatus, String>;
}

/// Handle passed to [`DoraOperator::on_event`] for emitting outputs back
/// into the dataflow.
///
/// Call [`DoraOutputSender::send`] with an `output_id` declared in your
/// dataflow YAML and the data to publish. See the crate-level example for
/// a full operator implementation.
pub struct DoraOutputSender<'a>(&'a SendOutput);

impl DoraOutputSender<'_> {
    ///  Send an output from the operator:
    ///  - `id` is the `output_id` as defined in your dataflow.
    ///  - `data` is the data that should be sent
    pub fn send(&mut self, id: &str, data: impl IntoArrow) -> Result<(), String> {
        let data = data.into_arrow();
        let (data_array, schema) =
            arrow::ffi::to_ffi(&array_ref(&data).to_data()).map_err(|err| err.to_string())?;
        let result = self.0.send_output.call(Output {
            id: id.to_owned().into(),
            data_array,
            schema,
            metadata: Metadata {
                open_telemetry_context: String::new().into(), // TODO
            },
        });
        result.into_result()
    }
}

/// Guards the `arrow-v59` passthrough feature (see `Cargo.toml`). Operators
/// are handed `DoraArray` and send `impl IntoArrow`; both the borrowing
/// accessor and `IntoArrow for ArrayRef` live behind
/// `dora-arrow-convert/arrow-v59`, which this crate has to forward for an
/// operator author to be able to enable it at all.
#[cfg(all(test, feature = "arrow-v59"))]
mod arrow_v59_tests {
    use super::*;
    use arrow_v59::array::{ArrayRef, Int32Array};
    use std::sync::Arc;

    #[test]
    fn typed_array_round_trips_through_dora_array() {
        let array: ArrayRef = Arc::new(Int32Array::from(vec![1, 2, 3]));

        // Send side: `DoraOutputSender::send` takes `impl IntoArrow`.
        let payload: DoraArray = array.into_arrow();
        assert_eq!(payload.len(), 3);

        // Receive side: `Event::Input { data: DoraArray, .. }`.
        let received: &ArrayRef = payload.as_array();
        assert_eq!(received.len(), 3);

        // And building a payload from a concrete Arrow array.
        assert_eq!(DoraArray::from_array(Int32Array::from(vec![7])).len(), 1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[derive(Default)]
    struct RecordingOperator {
        parse_errors: Vec<(String, String)>,
        stream_errors: Vec<String>,
    }

    impl DoraOperator for RecordingOperator {
        fn on_event(
            &mut self,
            event: &Event,
            _output_sender: &mut DoraOutputSender,
        ) -> Result<DoraStatus, String> {
            match event {
                Event::InputParseError { id, error } => {
                    self.parse_errors.push((id.to_string(), error.clone()));
                }
                Event::Error { error } => {
                    self.stream_errors.push(error.to_string());
                }
                _ => {}
            }
            Ok(DoraStatus::Continue)
        }
    }

    fn noop_send_output() -> SendOutput {
        use types::safer_ffi::closure::ArcDynFn1;
        SendOutput {
            send_output: ArcDynFn1::new(Arc::new(|_output| types::DoraResult::SUCCESS)),
        }
    }

    #[test]
    fn input_parse_error_dispatched_to_on_event() {
        let sender = noop_send_output();
        let mut output_sender = DoraOutputSender(&sender);
        let mut op = RecordingOperator::default();

        let event = Event::InputParseError {
            id: "my-input",
            error: "bad arrow data".to_string(),
        };
        let status = op.on_event(&event, &mut output_sender).unwrap();

        assert!(matches!(status, DoraStatus::Continue));
        assert_eq!(op.parse_errors.len(), 1);
        assert_eq!(op.parse_errors[0].0, "my-input");
        assert_eq!(op.parse_errors[0].1, "bad arrow data");
    }

    #[test]
    fn other_events_do_not_trigger_parse_error_handler() {
        let sender = noop_send_output();
        let mut output_sender = DoraOutputSender(&sender);
        let mut op = RecordingOperator::default();

        let status = op.on_event(&Event::Stop, &mut output_sender).unwrap();
        assert!(matches!(status, DoraStatus::Continue));
        assert!(op.parse_errors.is_empty());
    }

    #[test]
    fn multiple_parse_errors_accumulated_in_order() {
        let sender = noop_send_output();
        let mut output_sender = DoraOutputSender(&sender);
        let mut op = RecordingOperator::default();

        let ids: Vec<String> = (0..5u32).map(|i| format!("input-{i}")).collect();
        let errors: Vec<String> = (0..5u32).map(|i| format!("corrupt-{i}")).collect();
        for i in 0..5usize {
            let event = Event::InputParseError {
                id: &ids[i],
                error: errors[i].clone(),
            };
            op.on_event(&event, &mut output_sender).unwrap();
        }

        assert_eq!(op.parse_errors.len(), 5);
        for i in 0..5usize {
            assert_eq!(op.parse_errors[i].0, ids[i]);
            assert_eq!(op.parse_errors[i].1, errors[i]);
        }
    }

    #[test]
    fn empty_id_and_error_strings_are_preserved() {
        let sender = noop_send_output();
        let mut output_sender = DoraOutputSender(&sender);
        let mut op = RecordingOperator::default();

        let event = Event::InputParseError {
            id: "",
            error: String::new(),
        };
        op.on_event(&event, &mut output_sender).unwrap();

        assert_eq!(op.parse_errors.len(), 1);
        assert_eq!(op.parse_errors[0].0, "");
        assert_eq!(op.parse_errors[0].1, "");
    }

    #[test]
    fn parse_error_interleaved_with_other_events_only_parse_errors_recorded() {
        let sender = noop_send_output();
        let mut output_sender = DoraOutputSender(&sender);
        let mut op = RecordingOperator::default();

        op.on_event(&Event::Stop, &mut output_sender).unwrap();
        op.on_event(
            &Event::InputParseError {
                id: "x",
                error: "oops".to_string(),
            },
            &mut output_sender,
        )
        .unwrap();
        op.on_event(&Event::InputClosed { id: "y" }, &mut output_sender)
            .unwrap();
        op.on_event(
            &Event::InputParseError {
                id: "z",
                error: "bad".to_string(),
            },
            &mut output_sender,
        )
        .unwrap();

        assert_eq!(op.parse_errors.len(), 2);
        assert_eq!(op.parse_errors[0].0, "x");
        assert_eq!(op.parse_errors[1].0, "z");
    }

    /// A stream-level `Event::Error` is populated by the runtime into
    /// `RawEvent::error`; the FFI dispatch must deliver it to `on_event` rather
    /// than silently dropping it (the runtime builds it for decode/stream
    /// failures, and it previously fell through to the "unknown event" arm).
    #[test]
    fn stream_error_dispatched_to_on_event() {
        let sender = noop_send_output();
        let mut op = RecordingOperator::default();
        let ctx: *mut std::ffi::c_void = (&mut op as *mut RecordingOperator).cast();

        let mut event = types::RawEvent {
            input: None,
            input_closed: None,
            stop: false,
            error: Some("fatal event stream error".to_string().into()),
        };

        let result =
            unsafe { crate::raw::dora_on_event::<RecordingOperator>(&mut event, &sender, ctx) };

        assert!(
            result.result.error.is_none(),
            "a handled stream error must not itself surface as a dispatch error"
        );
        assert!(matches!(result.status, DoraStatus::Continue));
        assert_eq!(
            op.stream_errors,
            vec!["fatal event stream error".to_string()]
        );
    }

    /// A truly empty `RawEvent` (no input/close/stop/error) is still ignored as
    /// an unknown event, without reaching `on_event`.
    #[test]
    fn empty_raw_event_is_ignored() {
        let sender = noop_send_output();
        let mut op = RecordingOperator::default();
        let ctx: *mut std::ffi::c_void = (&mut op as *mut RecordingOperator).cast();

        let mut event = types::RawEvent {
            input: None,
            input_closed: None,
            stop: false,
            error: None,
        };

        let result =
            unsafe { crate::raw::dora_on_event::<RecordingOperator>(&mut event, &sender, ctx) };

        assert!(result.result.error.is_none());
        assert!(matches!(result.status, DoraStatus::Continue));
        assert!(op.stream_errors.is_empty());
        assert!(op.parse_errors.is_empty());
    }

    #[test]
    fn send_output_is_send_sync() {
        // Compile-time proof that SendOutput (backed by ArcDynFn1) satisfies
        // the Send+Sync bounds required by the operator runtime, which hands
        // it across thread boundaries.
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<SendOutput>();
    }

    #[derive(Default)]
    struct PanicOperator;

    impl DoraOperator for PanicOperator {
        fn on_event(
            &mut self,
            _event: &Event,
            _output_sender: &mut DoraOutputSender,
        ) -> Result<DoraStatus, String> {
            panic!("boom in on_event");
        }
    }

    /// #2027: a panic in the user's `on_event` must be caught and reported as
    /// an error (Stop), not unwind across the generated `extern "C"
    /// dora_on_event` boundary, which would force-abort the whole process.
    /// (A panic backtrace printed during this test is expected — the caught
    /// unwind.)
    #[test]
    fn on_event_panic_is_caught_not_aborted() {
        let sender = noop_send_output();
        let mut op = PanicOperator;
        let ctx: *mut std::ffi::c_void = (&mut op as *mut PanicOperator).cast();
        // A Stop event (no input) so the panicking `on_event` is reached.
        let mut event = types::RawEvent {
            input: None,
            input_closed: None,
            stop: true,
            error: None,
        };

        let result =
            unsafe { crate::raw::dora_on_event::<PanicOperator>(&mut event, &sender, ctx) };

        assert!(
            result.result.error.is_some(),
            "panic must surface as an error"
        );
        assert!(
            matches!(result.status, DoraStatus::Stop),
            "panic must stop the operator"
        );
    }

    struct PanicInDefault;

    impl Default for PanicInDefault {
        fn default() -> Self {
            panic!("missing MODEL env var");
        }
    }

    impl DoraOperator for PanicInDefault {
        fn on_event(
            &mut self,
            _event: &Event,
            _output_sender: &mut DoraOutputSender,
        ) -> Result<DoraStatus, String> {
            Ok(DoraStatus::Continue)
        }
    }

    /// A panic in the operator's `Default` impl must come back as an init
    /// error, not unwind out of the `extern "C"` shim and abort the runtime.
    #[test]
    fn init_panic_is_reported_as_error() {
        let result = unsafe { raw::dora_init_operator::<PanicInDefault>() };
        let error = result.result.error.expect("init panic must be an error");
        assert!(error.contains("operator init panicked: missing MODEL env var"));
        assert!(result.operator_context.is_null());
    }

    struct PanicInDrop;

    impl Drop for PanicInDrop {
        fn drop(&mut self) {
            panic!("teardown failed");
        }
    }

    /// Likewise, a panic in the operator's `Drop` impl must be reported.
    #[test]
    fn drop_panic_is_reported_as_error() {
        let ptr: *mut PanicInDrop = Box::leak(Box::new(PanicInDrop));
        let result = unsafe { raw::dora_drop_operator::<PanicInDrop>(ptr.cast()) };
        let error = result.error.expect("drop panic must be an error");
        assert!(error.contains("operator drop panicked: teardown failed"));
    }

    #[test]
    fn init_and_drop_succeed_without_panic() {
        let result = unsafe { raw::dora_init_operator::<RecordingOperator>() };
        assert!(result.result.error.is_none());
        assert!(!result.operator_context.is_null());
        let dropped =
            unsafe { raw::dora_drop_operator::<RecordingOperator>(result.operator_context) };
        assert!(dropped.error.is_none());
    }
}
