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
//! Enable tracing using OpenTelemetry with OTLP.
//!
//! This module initializes a tracing propagator for Rust code that requires tracing, and is
//! able to serialize and deserialize context that has been sent via the middleware.
//! Supports any OTLP-compatible backend (Jaeger, Zipkin, Tempo, etc.).

use std::path::{Path, PathBuf};

use eyre::Context as EyreContext;
use opentelemetry::trace::TracerProvider;
use opentelemetry_sdk::metrics::SdkMeterProvider;
use opentelemetry_sdk::trace::SdkTracerProvider;
use tracing::metadata::LevelFilter;

use tracing_opentelemetry::{MetricsLayer, OpenTelemetryLayer};
use tracing_subscriber::{
    EnvFilter, Layer, filter::FilterExt, prelude::__tracing_subscriber_SubscriberExt,
};

use tracing_subscriber::Registry;
use tracing_subscriber::filter::Directive;
pub mod metrics;
pub mod span_store;
pub mod telemetry;

/// Parse a tracing directive known to be syntactically valid by
/// construction. Panics on failure — call sites must only pass string
/// literals. Replaces ~20 individual `.parse().unwrap()` sites with a
/// single documented helper, and keeps the panic path centralized.
fn directive(literal: &'static str) -> Directive {
    literal
        .parse()
        .unwrap_or_else(|e| panic!("invalid hardcoded tracing directive `{literal}`: {e}"))
}

/// Standard set of noisy-crate suppressions applied to every filter in
/// this module. Centralized so the list is the same everywhere.
const NOISY_CRATES_OFF: &[&str] = &[
    "hyper=off",
    "tonic=off",
    "tokio=off",
    "process_wrap=off",
    "h2=off",
    "reqwest=off",
];

/// Add the `NOISY_CRATES_OFF` directives to an `EnvFilter`.
fn with_noisy_crates_off(mut filter: EnvFilter) -> EnvFilter {
    for d in NOISY_CRATES_OFF {
        filter = filter.add_directive(directive(d));
    }
    filter
}

/// Whether `RUST_LOG` carries a directive that a hard-coded default for
/// `target` also covers, so the user's directive must be layered over that
/// default (see [`with_target_default`]).
///
/// `RUST_LOG` is a comma-separated list of `[target[=level]]` directives.
/// `tracing-subscriber` applies a directive to every event whose target
/// *starts with* the directive's target, so the default `zenoh=warn` also
/// governs `zenoh_transport`, `zenoh_link_tcp`, … Match the same way: a
/// `zenoh_transport=error` directive must be forwarded too, or the default
/// keeps letting `zenoh_transport` warnings through. An unrelated target that
/// merely contains the name elsewhere (e.g. `my_dora_daemon=info`) does not
/// match.
fn env_configures_target(env_log: &str, target: &str) -> bool {
    env_log
        .split(',')
        .any(|directive| directive_name(directive).starts_with(target))
}

/// The bare target name of one `RUST_LOG` directive: everything up to the
/// first `=` (level) or `[` (span filter), with surrounding whitespace
/// trimmed so we compare the crate/module path itself. Empty for a global
/// level like `info`.
fn directive_name(directive: &str) -> &str {
    directive.split(['=', '[']).next().unwrap_or("").trim()
}

/// The `RUST_LOG` directive *broader* than `target` that governs it, e.g.
/// `dora=error` for `dora_daemon`, rewritten to apply to `target` alone
/// (`dora_daemon=error`).
///
/// `tracing-subscriber` matches directive targets by string prefix and lets
/// the longest matching one win, so this picks the longest valid directive
/// whose target is a prefix of `target`. `None` if that directive names
/// `target` itself ([`env_configures_target`] forwards it as is) or if there
/// is none. A global level (`info`) has no target and does not count, nor
/// does a span-scoped directive (`dora[span]=error`), which only applies
/// inside that span, nor one that does not parse, which `RUST_LOG` ignores.
fn broader_directive_for(env_log: &str, target: &str) -> Option<Directive> {
    let (name, level) = env_log
        .split(',')
        .filter(|d| !d.contains('[') && d.trim().parse::<Directive>().is_ok())
        .map(|d| (directive_name(d), d.split_once('=').map(|(_, l)| l.trim())))
        .filter(|(name, _)| !name.is_empty() && target.starts_with(name))
        .max_by_key(|(name, _)| name.len())?;
    if name == target {
        return None;
    }
    let scoped = match level {
        Some(level) => format!("{target}={level}"),
        None => target.to_owned(),
    };
    scoped.parse().ok()
}

/// Add the hard-coded `default` directive for `target` to `filter`, followed
/// by any `RUST_LOG` directives the default also covers (`target`, a submodule
/// of it, or a sibling crate like `zenoh_transport`), which take precedence
/// over the default.
///
/// Just leaving the default out when `RUST_LOG` names the target is not
/// enough: the stdout filters are `EnvFilter::from_default_env().or(filter)`,
/// which enables an event when *either* side does, so a target missing from
/// `filter` falls back to its global level. A `RUST_LOG=zenoh=error` meant to
/// quiet zenoh would then let zenoh through at `info`, louder than the
/// `zenoh=warn` default.
///
/// A broader directive such as `RUST_LOG=dora=error` replaces the default
/// instead (see [`broader_directive_for`]): forwarded as is, it would lose to
/// the more specific `dora_daemon=info` and still let `dora_daemon` info
/// through. It is scoped to `target` so it does not change how this filter
/// treats the other crates it covers.
fn with_target_default(
    filter: EnvFilter,
    env_log: &str,
    target: &str,
    default: &'static str,
) -> EnvFilter {
    let mut filter = filter.add_directive(
        broader_directive_for(env_log, target).unwrap_or_else(|| directive(default)),
    );
    for user_directive in env_log
        .split(',')
        .filter(|d| env_configures_target(d, target))
    {
        if let Ok(user_directive) = user_directive.trim().parse::<Directive>() {
            filter = filter.add_directive(user_directive);
        }
    }
    filter
}

/// The `EnvFilter` for [`TracingBuilder::with_otlp_tracing`].
fn otel_filter(env_log: &str) -> EnvFilter {
    let mut filter_otel = with_target_default(
        with_noisy_crates_off(EnvFilter::new("trace")),
        env_log,
        "dora_daemon",
        "dora_daemon=debug",
    );
    // Timer root `"tick"` spans in `dora_daemon::running_dataflow` are emitted
    // at `TRACE`; without this directive the `dora_daemon=debug` default
    // disables them and strips `OPEN_TELEMETRY_CONTEXT` from every
    // timer-triggered message. Respect explicit `RUST_LOG` overrides for
    // `dora_daemon` or broader prefixes.
    if !env_configures_target(env_log, "dora_daemon")
        && broader_directive_for(env_log, "dora_daemon").is_none()
    {
        filter_otel = filter_otel.add_directive(directive("dora_daemon::running_dataflow=trace"));
    }
    // Keep zenoh's trace-level logs out of the OTLP export: they carry each
    // message Debug-formatted, payload included, and formatting every payload
    // on the hot path is prohibitive for large messages. Unconditional:
    // unlike `dora_daemon` above, a `RUST_LOG` zenoh directive is
    // deliberately not honoured on this layer.
    filter_otel.add_directive(directive("zenoh=warn"))
}

/// The non-`RUST_LOG` side of [`TracingBuilder::with_stdout`]'s filter.
fn stdout_filter(filter: &str, env_log: &str) -> EnvFilter {
    let parsed = with_noisy_crates_off(EnvFilter::builder().parse_lossy(filter));
    let parsed = with_target_default(parsed, env_log, "dora_daemon", "dora_daemon=info");
    let parsed = with_target_default(parsed, env_log, "dora_core", "dora_core=warn");
    with_target_default(parsed, env_log, "zenoh", "zenoh=warn")
}

/// Owns the OTLP tracer and meter providers set up by
/// [`TracingBuilder::with_otlp_tracing`].
///
/// Dropping it flushes both providers and shuts them down, after which no
/// further spans or metrics are exported. Keep it alive for as long as the
/// program should export telemetry, typically by binding it in `main`.
pub struct OtelGuard {
    tracer_provider: SdkTracerProvider,
    meter_provider: SdkMeterProvider,
}

/// Collects tracing layers and installs them as the global subscriber.
///
/// Add layers with the `with_*` methods, then call [`build`](Self::build).
///
/// # OTLP export
///
/// After [`with_otlp_tracing`](Self::with_otlp_tracing), [`build`](Self::build)
/// returns the [`OtelGuard`] that keeps the OTLP exporters up. Bind it for as
/// long as telemetry should be exported: dropping it, including with `let _ =`,
/// shuts the exporters down.
///
/// ```no_run
/// use dora_tracing::TracingBuilder;
///
/// # fn main() -> eyre::Result<()> {
/// // OTLP export needs a tokio runtime context (`runtime.enter()`).
/// let _otel_guard = TracingBuilder::new("my-node")
///     .with_stdout("info", false)
///     .with_otlp_tracing()?
///     .build()?;
/// # Ok(())
/// # }
/// ```
#[must_use = "call `build` to finalize the tracing setup"]
pub struct TracingBuilder {
    name: String,
    layers: Vec<Box<dyn Layer<Registry> + Send + Sync>>,
    /// The OTLP providers set up by
    /// [`with_otlp_tracing`](Self::with_otlp_tracing), handed back by
    /// [`build`](Self::build).
    guard: Option<OtelGuard>,
}

impl TracingBuilder {
    /// A builder with no layers, naming the service `name` in exported
    /// telemetry and in errors.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            layers: Vec::new(),
            guard: None,
        }
    }

    /// Add a layer that writes structured JSONL to stdout, compatible with the
    /// dora daemon's `LogMessageHelper` parser.
    ///
    /// This is the recommended layer for user nodes: `tracing::info!()` calls
    /// are automatically parsed by the daemon and routed through the log pipeline.
    pub fn with_node_stdout(mut self, filter: impl AsRef<str>) -> Self {
        let parsed = with_noisy_crates_off(EnvFilter::builder().parse_lossy(filter));
        let env_log = std::env::var("RUST_LOG").unwrap_or_default();
        let parsed = with_target_default(parsed, &env_log, "zenoh", "zenoh=warn");
        let env_filter = EnvFilter::from_default_env().or(parsed);
        let layer = tracing_subscriber::fmt::layer()
            .json()
            .with_writer(std::io::stdout)
            .with_filter(env_filter);
        self.layers.push(layer.boxed());
        self
    }

    /// Add a layer that write logs to the [std::io::stdout] with the given filter.
    ///
    /// **DO NOT** use this in `DoraNode` implementations,
    /// it uses [std::io::stdout] which is synchronous
    /// and might block the logging thread.
    pub fn with_stdout(mut self, filter: impl AsRef<str>, json: bool) -> Self {
        let env_log = std::env::var("RUST_LOG").unwrap_or_default();
        let parsed = stdout_filter(filter.as_ref(), &env_log);
        let env_filter = EnvFilter::from_default_env().or(parsed);
        let layer = tracing_subscriber::fmt::layer()
            .compact()
            .with_writer(std::io::stdout);

        if json {
            let layer = layer.json().with_filter(env_filter);
            self.layers.push(layer.boxed());
        } else {
            let layer = layer.with_filter(env_filter);
            self.layers.push(layer.boxed());
        };
        self
    }

    /// Add a layer that write logs to a file with the given name and filter.
    pub fn with_file(
        mut self,
        file_name: impl Into<String>,
        filter: LevelFilter,
    ) -> eyre::Result<Self> {
        let file_name = file_name.into();
        let out_dir = Path::new("out");
        std::fs::create_dir_all(out_dir).context("failed to create `out` directory")?;
        let path = log_file_path(out_dir, &file_name);
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .context("failed to create log file")?;
        let layer = tracing_subscriber::fmt::layer()
            .with_ansi(false)
            .json()
            .with_writer(file)
            .with_filter(filter);
        self.layers.push(layer.boxed());
        Ok(self)
    }

    /// Add OpenTelemetry tracing layer with OTLP exporter.
    ///
    /// Reads the OTLP endpoint from `DORA_OTLP_ENDPOINT` environment variable.
    /// If not set, falls back to `DORA_JAEGER_TRACING` for backward compatibility.
    ///
    /// The endpoint should be in the format: "http://localhost:4317"
    ///
    /// The exporters stay up only while the [`OtelGuard`] that
    /// [`build`](Self::build) returns is alive. See the
    /// [type-level docs](Self#otlp-export).
    pub fn with_otlp_tracing(self) -> eyre::Result<Self> {
        let endpoint = otlp_endpoint_from_env().ok_or_else(|| {
            eyre::eyre!("DORA_OTLP_ENDPOINT or DORA_JAEGER_TRACING environment variable not set")
        })?;
        self.with_otlp_tracing_to(&endpoint)
    }

    /// [`with_otlp_tracing`](Self::with_otlp_tracing) with an explicit endpoint.
    fn with_otlp_tracing_to(mut self, endpoint: &str) -> eyre::Result<Self> {
        // Initialize OTLP tracing - this returns a tracer and sets the global provider
        let sdk_tracer_provider = crate::telemetry::init_tracing(&self.name, endpoint)
            .wrap_err("failed to initialize OTLP tracing exporter")?;
        let meter_provider = metrics::init_meter_provider(&self.name, endpoint)
            .wrap_err("failed to initialize OTLP metrics exporter")?;

        // TODO: Maybe this needs to be removed in favor of application level global.
        // global::set_meter_provider(meter_provider.clone());
        // Use the specific tracer instance returned from init_tracing
        let tracer = sdk_tracer_provider.tracer("tracing-otel-subscriber");

        let guard = OtelGuard {
            tracer_provider: sdk_tracer_provider,
            meter_provider: meter_provider.clone(),
        };

        self.guard = Some(guard);
        self.layers.push(MetricsLayer::new(meter_provider).boxed());
        let env_log = std::env::var("RUST_LOG").unwrap_or_default();
        let filter_otel = otel_filter(&env_log);
        self.layers.push(
            OpenTelemetryLayer::new(tracer)
                .with_filter(filter_otel)
                .boxed(),
        );
        Ok(self)
    }

    /// Add a layer that captures completed spans into the given store.
    ///
    /// Only captures spans from the `dora_coordinator` and `dora_core` crates
    /// at info level (all other targets are filtered out) to avoid noise from
    /// third-party dependencies.
    pub fn with_span_capture(mut self, store: span_store::SharedSpanStore) -> Self {
        let filter = EnvFilter::new("off")
            .add_directive(directive("dora_coordinator=info"))
            .add_directive(directive("dora_core=info"));
        let layer = span_store::SpanCaptureLayer::new(store).with_filter(filter);
        self.layers.push(layer.boxed());
        self
    }

    /// Install the collected layers as the global tracing subscriber.
    ///
    /// Returns the [`OtelGuard`] if [`with_otlp_tracing`](Self::with_otlp_tracing)
    /// was called, `None` otherwise. Keep it alive while telemetry should be
    /// exported; dropping it shuts the OTLP exporters down.
    ///
    /// Fails if a global subscriber is already set.
    #[must_use = "dropping the returned OtelGuard shuts OTLP export down"]
    pub fn build(self) -> eyre::Result<Option<OtelGuard>> {
        let registry = Registry::default().with(self.layers);

        // TODO: Maybe this needs to be removed in favor of application level global.
        tracing::subscriber::set_global_default(registry).context(format!(
            "failed to set tracing global subscriber for {}",
            self.name
        ))?;
        Ok(self.guard)
    }
}

impl Drop for OtelGuard {
    fn drop(&mut self) {
        self.meter_provider.force_flush().ok();
        self.meter_provider.shutdown().ok();
        self.tracer_provider.force_flush().ok();
        self.tracer_provider.shutdown().ok();
    }
}

/// Initialize tracing with OTLP export (if configured) plus stdout/file logging.
///
/// This function should be called after creating a tokio runtime and calling `runtime.enter()`.
///
/// # Parameters
/// - `name`: Service name for tracing
/// - `stdout_filter`: Optional RUST_LOG-style filter for stdout logging (e.g., "info", "debug")
/// - `file_name`: Optional filename for file logging (will be placed in `out/` directory)
/// - `file_filter`: Level filter for file logging (only used if `file_name` is Some)
///
/// # Returns
/// Returns `Option<OtelGuard>` which must be kept alive for the duration of the program.
/// When dropped, the guard will flush and shutdown telemetry providers.
///
/// # Example
/// ```no_run
/// use dora_tracing::init_tracing_subscriber;
/// use tracing::level_filters::LevelFilter;
///
/// // Note: This function requires a tokio runtime context to be active
/// // when using OTLP tracing. Use runtime.enter() before calling.
/// let _guard = init_tracing_subscriber(
///     "my-service",
///     Some("info"),
///     Some("my-service"),
///     LevelFilter::INFO,
/// ).unwrap();
/// ```
pub fn init_tracing_subscriber(
    name: &str,
    stdout_filter: Option<&str>,
    file_name: Option<&str>,
    file_filter: LevelFilter,
) -> eyre::Result<Option<OtelGuard>> {
    let otlp_endpoint = otlp_endpoint_from_env();
    subscriber_builder(
        name,
        otlp_endpoint.as_deref(),
        stdout_filter,
        file_name,
        file_filter,
    )?
    .build()
    .wrap_err("failed to set up tracing subscriber")
}

/// The OTLP endpoint from `DORA_OTLP_ENDPOINT`, falling back to the legacy
/// `DORA_JAEGER_TRACING`.
fn otlp_endpoint_from_env() -> Option<String> {
    std::env::var("DORA_OTLP_ENDPOINT")
        .or_else(|_| std::env::var("DORA_JAEGER_TRACING"))
        .ok()
}

/// The layers [`init_tracing_subscriber`] installs, before they are made the
/// global subscriber.
fn subscriber_builder(
    name: &str,
    otlp_endpoint: Option<&str>,
    stdout_filter: Option<&str>,
    file_name: Option<&str>,
    file_filter: LevelFilter,
) -> eyre::Result<TracingBuilder> {
    let mut builder = TracingBuilder::new(name);

    if let Some(endpoint) = otlp_endpoint {
        builder = builder
            .with_otlp_tracing_to(endpoint)
            .wrap_err("failed to set up OTLP tracing")?;
    }

    // Console output is independent of OTLP export: exporting spans must not
    // silence the daemon's and CLI's own warnings and errors. Callers opt out
    // by passing `None` (e.g. `--quiet`).
    if let Some(filter) = stdout_filter {
        builder = builder.with_stdout(filter, false);
    }

    if let Some(filename) = file_name {
        builder = builder.with_file(filename, file_filter)?;
    }

    Ok(builder)
}

/// `<out_dir>/<file_name>.txt`.
///
/// Appends the extension rather than using `Path::with_extension`, which
/// *replaces* everything after the last `.`: the daemon names its file
/// `dora-daemon-<machine_id>`, so machine ids `10.0.0.1` and `10.0.0.2` would
/// both log to `dora-daemon-10.0.0.txt`, and `robot.local` to
/// `dora-daemon-robot.txt`.
fn log_file_path(out_dir: &Path, file_name: &str) -> PathBuf {
    out_dir.join(format!("{file_name}.txt"))
}

#[cfg(test)]
mod tests {
    use super::{
        EnvFilter, Layer, broader_directive_for, env_configures_target, log_file_path,
        stdout_filter, subscriber_builder,
    };
    use std::path::Path;
    use tracing::Level;
    use tracing::level_filters::LevelFilter;
    use tracing_subscriber::{filter::FilterExt, layer::SubscriberExt};

    /// Whether `target` at `level` passes `with_stdout("info", _)`'s filter
    /// with `RUST_LOG` set to `env_log`. A macro because `tracing::enabled!`
    /// needs a literal target.
    macro_rules! stdout_enabled {
        ($env_log:expr, $target:literal, $level:expr) => {{
            let env_log: &str = $env_log;
            let filter = EnvFilter::builder()
                .parse_lossy(env_log)
                .or(stdout_filter("info", env_log));
            let subscriber = tracing_subscriber::Registry::default()
                .with(tracing_subscriber::layer::Identity::new().with_filter(filter));
            tracing::subscriber::with_default(subscriber, || {
                tracing::enabled!(target: $target, $level)
            })
        }};
    }

    #[test]
    fn quieter_rust_log_for_a_target_is_not_louder_than_the_default() {
        // Defaults with no RUST_LOG.
        assert!(!stdout_enabled!("", "zenoh", Level::INFO));
        assert!(stdout_enabled!("", "zenoh", Level::WARN));
        // Asking for less zenoh output must not yield more.
        assert!(!stdout_enabled!("zenoh=error", "zenoh", Level::INFO));
        assert!(!stdout_enabled!("zenoh=error", "zenoh", Level::WARN));
        assert!(!stdout_enabled!("zenoh=off", "zenoh", Level::WARN));
        assert!(!stdout_enabled!(
            "dora_core=error",
            "dora_core",
            Level::INFO
        ));
        // A submodule directive keeps the default for the rest of the crate.
        assert!(!stdout_enabled!("zenoh::net=error", "zenoh", Level::INFO));
        assert!(!stdout_enabled!(
            "zenoh::net=error",
            "zenoh::net",
            Level::WARN
        ));
        // So does one for a zenoh sibling crate, which `zenoh=warn` covers.
        assert!(!stdout_enabled!(
            "zenoh_transport=error",
            "zenoh_transport",
            Level::WARN
        ));
        assert!(stdout_enabled!(
            "zenoh_transport=error",
            "zenoh",
            Level::WARN
        ));
        // A broader directive covering the default's target quiets it too,
        // instead of losing to the more specific default.
        assert!(!stdout_enabled!("dora=error", "dora_daemon", Level::INFO));
        assert!(!stdout_enabled!("dora=error", "dora_core", Level::WARN));
        assert!(stdout_enabled!("dora=error", "dora_daemon", Level::ERROR));
        assert!(!stdout_enabled!("zen=error", "zenoh", Level::WARN));
        // A global level or an unknown level is not a broader directive: the
        // defaults stay.
        assert!(stdout_enabled!("error", "dora_daemon", Level::INFO));
        assert!(!stdout_enabled!("error", "zenoh", Level::INFO));
        assert!(!stdout_enabled!("zen=loud", "zenoh", Level::INFO));
        // Raising verbosity still works.
        assert!(stdout_enabled!("zenoh=debug", "zenoh", Level::DEBUG));
        assert!(stdout_enabled!(
            "zenoh::net=info",
            "zenoh::net",
            Level::INFO
        ));
    }

    /// Enabling OTLP export must not drop the console layer: `dora daemon`
    /// and `dora run` pass a stdout filter and still need their warnings and
    /// errors on the terminal (Rust nodes already keep stdout alongside OTLP).
    #[test]
    fn otlp_export_keeps_the_stdout_layer() {
        // `init_tracing` may replace the global propagator; don't race the
        // telemetry tests that set it.
        let _lock = crate::telemetry::PROPAGATOR_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        // The exporters connect lazily, so nothing has to listen here.
        let endpoint = Some("http://127.0.0.1:4317");
        let rt = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        let _enter = rt.enter();

        let without_stdout =
            subscriber_builder("test", endpoint, None, None, LevelFilter::INFO).unwrap();
        let with_stdout =
            subscriber_builder("test", endpoint, Some("info"), None, LevelFilter::INFO).unwrap();

        assert!(with_stdout.guard.is_some(), "OTLP export should be set up");
        assert_eq!(
            with_stdout.layers.len(),
            without_stdout.layers.len() + 1,
            "the stdout filter must add a console layer next to the OTLP layers"
        );
    }

    #[test]
    fn log_file_path_keeps_dots_in_the_name() {
        let out = Path::new("out");
        assert_eq!(
            log_file_path(out, "dora-daemon-10.0.0.1"),
            out.join("dora-daemon-10.0.0.1.txt")
        );
        assert_eq!(
            log_file_path(out, "dora-daemon-robot.local"),
            out.join("dora-daemon-robot.local.txt")
        );
        assert_eq!(
            log_file_path(out, "dora-coordinator"),
            out.join("dora-coordinator.txt")
        );
    }

    #[test]
    fn exact_target_is_configured() {
        assert!(env_configures_target("zenoh=debug", "zenoh"));
        assert!(env_configures_target("zenoh", "zenoh"));
        // among several comma-separated directives
        assert!(env_configures_target(
            "info,dora_daemon=trace,zenoh=warn",
            "dora_daemon"
        ));
        // tolerant of surrounding whitespace
        assert!(env_configures_target("info, zenoh = trace", "zenoh"));
    }

    #[test]
    fn submodule_target_is_configured() {
        assert!(env_configures_target("zenoh::transport=trace", "zenoh"));
        assert!(env_configures_target(
            "dora_daemon::spawn=debug",
            "dora_daemon"
        ));
    }

    #[test]
    fn sibling_crate_covered_by_the_default_is_configured() {
        // `tracing-subscriber` applies `zenoh=warn` to every target starting
        // with `zenoh`, so a directive for one of those crates must be layered
        // over the default too.
        assert!(env_configures_target("zenoh_transport=trace", "zenoh"));
        assert!(env_configures_target("zenoh_link_tcp=error", "zenoh"));
    }

    #[test]
    fn unrelated_substring_is_not_configured() {
        // the bug this replaced: a bare `contains` matched these and silently
        // dropped the intended default for the real target.
        assert!(!env_configures_target(
            "my_dora_daemon_helper=info",
            "dora_daemon"
        ));
        assert!(!env_configures_target("azenoh=trace", "zenoh"));
        assert!(!env_configures_target("info", "zenoh"));
        assert!(!env_configures_target("", "zenoh"));
    }

    #[test]
    fn broader_directive_is_scoped_to_the_target() {
        let broader =
            |env_log| broader_directive_for(env_log, "dora_daemon").map(|d| d.to_string());
        assert_eq!(broader("dora=error").as_deref(), Some("dora_daemon=error"));
        assert_eq!(
            broader("info,dora=warn").as_deref(),
            Some("dora_daemon=warn")
        );
        assert_eq!(broader("dora").as_deref(), Some("dora_daemon=trace"));
        // the most specific covering directive wins, as in tracing-subscriber
        assert_eq!(
            broader("dora_d=debug,dora=error").as_deref(),
            Some("dora_daemon=debug")
        );
        assert_eq!(broader("dora=error,dora_daemon=info"), None);
        // not broader: the target itself, a submodule, an unrelated crate, a
        // global level, a span-scoped or an invalid directive
        for env_log in [
            "dora_daemon=error",
            "dora_daemon::spawn=error",
            "dorabot=error",
            "info",
            "",
            "dora[span]=error",
            "dora=loud",
        ] {
            assert_eq!(broader(env_log), None, "{env_log}");
        }
    }

    #[test]
    fn otel_filter_enables_daemon_running_dataflow_trace_by_default() {
        macro_rules! otel_enabled {
            ($env_log:expr, $target:literal, $level:expr) => {{
                let filter = super::otel_filter($env_log);
                let subscriber = tracing_subscriber::Registry::default()
                    .with(tracing_subscriber::layer::Identity::new().with_filter(filter));
                tracing::subscriber::with_default(subscriber, || {
                    tracing::enabled!(target: $target, $level)
                })
            }};
        }

        assert!(otel_enabled!(
            "",
            "dora_daemon::running_dataflow",
            Level::TRACE
        ));
        assert!(!otel_enabled!("", "dora_daemon::log", Level::TRACE));
        assert!(otel_enabled!("", "dora_daemon::log", Level::DEBUG));
        assert!(!otel_enabled!(
            "dora_daemon=info",
            "dora_daemon::running_dataflow",
            Level::TRACE
        ));
    }
}
