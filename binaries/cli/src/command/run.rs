//! The `dora run` command runs a dataflow locally in isolation: it
//! spawns nodes in-process via `dora_daemon::Daemon::run_dataflow`
//! without binding any coordinator port. As a result, `dora run` does
//! NOT integrate with the CLI monitoring commands (`dora list`,
//! `dora stop`, `dora logs`, `dora top`, ...). Use `dora up` + `dora
//! start` instead when you need to attach those tools.
//!
//! Running isolated means:
//!   - `dora run` can be invoked while `dora up` is already running
//!     (the coordinator port is not contested).
//!   - Multiple `dora run` calls can execute in parallel.

use super::Executable;
use crate::common::parse_duration;
use crate::{
    BuildConfig, build as build_dataflow,
    common::{handle_dataflow_result, resolve_dataflow, write_events_to},
    output::{
        LogFormat, LogOutputConfig, parse_log_filter, parse_log_level_str, print_log_message,
    },
    session::DataflowSession,
};
use dora_core::build::LogLevelOrStdout;
use dora_core::descriptor::{Descriptor, DescriptorExt};
use dora_daemon::{Daemon, EnvOptions, LogDestination, RunDataflowOptions, flume};
use eyre::Context;
use std::{path::PathBuf, time::Duration};
use tokio::runtime::Builder;

#[derive(Debug, clap::Args)]
/// Run a dataflow locally in isolation.
///
/// Spawns nodes in-process without a coordinator. CLI monitoring
/// commands (`dora list`, `dora stop`, `dora logs`, ...) do NOT attach
/// to a `dora run` execution. Use `dora up` + `dora start` instead when
/// you need to attach those tools or run multiple coordinated
/// dataflows.
pub struct Run {
    /// Path to the dataflow descriptor file
    #[clap(value_name = "PATH")]
    pub dataflow: String,
    /// Use `uv` to run nodes
    #[clap(long, action)]
    pub uv: bool,
    /// Automatically stop the dataflow after the given duration
    ///
    /// The command will send a stop message after the specified time has elapsed,
    /// similar to pressing Ctrl-C. This gracefully stops all nodes in the dataflow.
    ///
    /// Examples:
    ///   --stop-after 30      # 30 seconds (a bare number is seconds)
    ///   --stop-after 10s     # 10 seconds
    ///   --stop-after 5m      # 5 minutes
    ///   --stop-after 1h30m   # 1 hour 30 minutes
    ///   --stop-after 500ms   # 500 milliseconds
    #[clap(long, value_name = "DURATION", verbatim_doc_comment)]
    #[arg(value_parser = parse_duration)]
    pub stop_after: Option<Duration>,
    /// Minimum log level to display
    ///
    /// Levels: error, warn, info, debug, trace, stdout (default).
    /// "stdout" shows everything including raw stdout from nodes.
    #[clap(long, default_value = "stdout", env = "DORA_LOG_LEVEL")]
    #[arg(value_parser = parse_log_level_str)]
    pub log_level: LogLevelOrStdout,
    /// Output format for log messages
    ///
    /// `json` emits JSON Lines (one object per log message).
    #[clap(long, default_value = "pretty", env = "DORA_LOG_FORMAT")]
    pub log_format: LogFormat,
    /// Per-node log level filter
    ///
    /// Format: "node1=level,node2=level". Overrides --log-level for matched nodes.
    ///
    /// Examples:
    ///   --log-filter "sensor=debug,processor=warn"
    #[clap(
        long,
        value_name = "FILTER",
        env = "DORA_LOG_FILTER",
        verbatim_doc_comment
    )]
    pub log_filter: Option<String>,
    /// Allow shell nodes to execute arbitrary commands.
    ///
    /// Shell nodes are disabled by default for security reasons. This flag
    /// sets the DORA_ALLOW_SHELL_NODES environment variable.
    #[clap(long)]
    pub allow_shell_nodes: bool,
    /// Enable debug mode (publishes all messages to Zenoh for topic echo/hz/info)
    #[clap(long, action)]
    pub debug: bool,
    /// Use pinned git source commits from a lockfile during pre-run build.
    #[clap(long, action, conflicts_with = "write_lockfile")]
    pub locked: bool,
    /// Write resolved git source commits to a lockfile during pre-run build.
    #[clap(long, action)]
    pub write_lockfile: bool,
    /// Path to build lockfile (defaults to `<dataflow-stem>.dora-lock.yaml`).
    #[clap(long, value_name = "PATH")]
    pub lockfile: Option<PathBuf>,
    /// Decouples the working dir used for descriptor-relative paths
    /// from the dataflow file's parent. Needed when the path passed in
    /// is a rewritten copy (e.g. `dora record`'s tempfile) whose parent
    /// can't resolve the original `build:` / relative-path references.
    #[clap(skip)]
    pub working_dir: Option<PathBuf>,
    /// Override the project root directory for module path confinement
    #[clap(long, value_name = "PATH", value_hint = clap::ValueHint::DirPath)]
    pub project_root: Option<PathBuf>,
    /// Substitute a local checkout for a hub package (UC11 inner loop):
    /// `--hub-override <namespace>/<name>=<path>`. The checkout's manifest must
    /// declare the same `namespace` and `name`. Same as `dora build
    /// --hub-override`; `dora run` is always local, so it applies directly.
    #[clap(long = "hub-override", value_name = "PKG=PATH")]
    pub hub_override: Vec<String>,
    /// Set an environment variable for every node of this dataflow
    /// (repeatable). Merges into the dataflow-level `env:` block;
    /// node-level `env:` entries still win on conflict.
    ///
    /// Under `dora run` nodes also inherit this process's environment,
    /// but `--env` is the portable spelling that behaves identically
    /// under `dora start` (where nodes inherit the DAEMON's environment
    /// instead). Applies at spawn time only; `build:` commands are
    /// unaffected.
    /// Values must survive the descriptor encoding verbatim: a literal
    /// `$` is refused (the receiving process would expand it) and so are
    /// numeric-looking values that would be coerced.
    #[clap(long = "env", value_name = "KEY=VALUE")]
    pub env: Vec<String>,
    /// Exit once every node has finished, treating `dora/timer/...`
    /// inputs as a clock rather than as work.
    ///
    /// By default a node is only told its inputs are closed when ALL of
    /// them are, and a timer input never closes — so a graph where any
    /// node consumes a timer cannot finish on its own, even after every
    /// worker has done its work. With this flag a node is finished once
    /// its DATA inputs have closed, which makes "run N items and exit"
    /// scriptable without wrapping the command in a timeout.
    ///
    /// Nodes whose inputs are all timers are unaffected: they have no
    /// data dependency that could finish, so they are treated as
    /// sources, exactly as a node with no inputs is.
    ///
    /// Overrides `exit_when_nodes_finish:` in the dataflow YAML in
    /// either direction: pass the flag to force it on, or
    /// `--exit-when-nodes-finish=false` to force it off for a descriptor
    /// that asks for it. Omit it entirely and the descriptor decides.
    #[clap(
        long,
        num_args = 0..=1,
        require_equals = true,
        default_missing_value = "true",
        value_name = "BOOL"
    )]
    pub exit_when_nodes_finish: Option<bool>,
}

impl Run {
    pub fn new(dataflow: String) -> Self {
        Self {
            dataflow,
            uv: false,
            stop_after: None,
            log_level: LogLevelOrStdout::Stdout,
            log_format: LogFormat::Pretty,
            log_filter: None,
            allow_shell_nodes: false,
            debug: false,
            locked: false,
            write_lockfile: false,
            lockfile: None,
            working_dir: None,
            project_root: None,
            hub_override: Vec::new(),
            env: Vec::new(),
            exit_when_nodes_finish: None,
        }
    }

    pub fn with_working_dir(mut self, working_dir: PathBuf) -> Self {
        self.working_dir = Some(working_dir);
        self
    }

    /// A run of a descriptor generated in memory (`dora record` /
    /// `dora replay`), with descriptor-relative paths resolved against
    /// `working_dir`.
    ///
    /// The descriptor is written into a fresh private (0700 on Unix) temp
    /// directory, whose guard is returned: keep it alive until the run
    /// returns, it removes the directory on drop. The directory must be
    /// private because the run keeps its session state in an `out/` directory
    /// next to the descriptor, which must not be a shared `$TMPDIR/out/`.
    pub(crate) fn for_generated_dataflow(
        yaml: &str,
        working_dir: PathBuf,
    ) -> eyre::Result<(tempfile::TempDir, Self)> {
        let mut builder = tempfile::Builder::new();
        builder.prefix("dora-dataflow-");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            builder.permissions(std::fs::Permissions::from_mode(0o700));
        }
        let dir = builder
            .tempdir()
            .context("failed to create temp dir for the generated dataflow")?;
        let path = dir.path().join("dataflow.yml");
        std::fs::write(&path, yaml).context("failed to write the generated dataflow")?;
        let run = Self::new(path.to_string_lossy().into_owned()).with_working_dir(working_dir);
        Ok((dir, run))
    }
}

pub fn run(dataflow: String, uv: bool) -> eyre::Result<()> {
    let mut run = Run::new(dataflow);
    run.uv = uv;
    run.execute()
}

impl Executable for Run {
    fn execute(self) -> eyre::Result<()> {
        self.execute_with(false)
    }
}

impl Run {
    /// Runs the dataflow. With `fail_on_lost_backpressure_messages`, a run
    /// in which the daemon dropped a message on a `queue_policy: backpressure`
    /// input exits non-zero instead of merely warning (`dora replay`,
    /// dora-rs/dora#3397). Crate-internal so the public `Run` type is unchanged.
    pub(crate) fn execute_with(self, fail_on_lost_backpressure_messages: bool) -> eyre::Result<()> {
        let rt = Builder::new_multi_thread()
            .enable_all()
            .build()
            .context("tokio runtime failed")?;

        #[cfg(feature = "tracing")]
        let _guard = {
            let _enter = rt.enter();
            let env_log = std::env::var("RUST_LOG").unwrap_or("info".to_string());
            dora_tracing::init_tracing_subscriber(
                "dora-run",
                Some(&env_log),
                None,
                tracing::metadata::LevelFilter::INFO,
            )
            .context("failed to initialize tracing")?
        };

        let dataflow_path =
            resolve_dataflow(self.dataflow.clone()).context("could not resolve dataflow")?;
        // Validate `--env` BEFORE building: a typo should fail in
        // milliseconds, not after a full dataflow build.
        let env_overrides = crate::env_overrides::parse_env_overrides(&self.env)?;

        build_dataflow(BuildConfig {
            dataflow: dataflow_path.to_string_lossy().into_owned(),
            uv: self.uv,
            force_local: true,
            locked: self.locked,
            write_lockfile: self.write_lockfile,
            lockfile_override: self.lockfile.clone(),
            working_dir_override: self.working_dir.clone(),
            project_root_override: self.project_root.clone(),
            hub_overrides: self.hub_override.clone(),
            ..Default::default()
        })
        .context("failed to build dataflow before run")?;
        let dataflow_session = DataflowSession::read_session(&dataflow_path)
            .context("failed to read DataflowSession")?;

        // `--env` merges into the dataflow-level `env:` of the descriptor
        // handed to the in-process daemon. The hub-resolved descriptor
        // (when present) is the mandatory base — the on-disk YAML still
        // has unresolved `hub:` references. Without `--env`, pass the
        // session state through unchanged.
        let mut descriptor_override = dataflow_session.resolved_dataflow.clone();
        if descriptor_override.is_none() && self.project_root.is_some() {
            let working_dir =
                crate::common::working_dir_or_parent(self.working_dir.as_deref(), &dataflow_path);
            descriptor_override = Some(
                Descriptor::blocking_read(&dataflow_path)
                    .context("failed to read dataflow descriptor")?
                    .expand_with_project_root(working_dir, self.project_root.as_deref())
                    .context("failed to expand modules in dataflow descriptor")?,
            );
        }
        if !env_overrides.is_empty() {
            let mut descriptor = match descriptor_override {
                Some(resolved) => resolved,
                None => Descriptor::blocking_read(&dataflow_path)
                    .context("failed to read dataflow descriptor for --env")?,
            };
            crate::env_overrides::apply_env_overrides(&mut descriptor, env_overrides);
            descriptor_override = Some(descriptor);
        }

        let node_filters = match &self.log_filter {
            Some(filter) => parse_log_filter(filter).map_err(|e| eyre::eyre!(e))?,
            None => Default::default(),
        };

        let log_config = LogOutputConfig {
            min_level: self.log_level,
            format: self.log_format,
            node_filters,
            print_dataflow_id: false,
            print_daemon_name: false,
        };

        let (log_tx, log_rx) = flume::bounded(100);
        // `printer_done` lets us wait for the printer to finish draining with a
        // timeout (see the flush after `shutdown_timeout` below) instead of
        // blocking on its `JoinHandle`, which could hang forever if a leaked
        // tokio worker still holds a `Sender<LogMessage>` clone.
        let (printer_done_tx, printer_done_rx) = std::sync::mpsc::channel();
        let printer = std::thread::spawn(move || {
            for message in log_rx {
                print_log_message(message, &log_config);
            }
            let _ = printer_done_tx.send(());
        });

        // Drive `Daemon::run_dataflow` on a tokio worker thread, not the
        // calling main thread. On Windows the main thread's default stack
        // is 1 MiB, which the daemon's deeply-nested async state machine
        // (zenoh + arrow + flume + coordinator I/O) overflows in debug
        // builds — `target\debug\examples\rust-dataflow.exe` crashed with
        // STATUS_STACK_OVERFLOW in the 05-28 nightly (#1964). tokio worker
        // threads default to 2 MiB, which clears the overflow. Linux and
        // macOS were unaffected because their main-thread stacks are
        // multi-MiB by default. Regression from #1962.
        //
        // `run_dataflow` takes `&Path`, so the returned future borrows
        // non-`'static`; move an owned `PathBuf` (plus the other Run
        // fields) into the spawned task so the future is `'static`.
        let dataflow_path_for_daemon = dataflow_path.clone();
        let uv = self.uv;
        let stop_after = self.stop_after;
        let debug = self.debug;
        let working_dir_override = self.working_dir.clone();
        let exit_when_nodes_finish = self.exit_when_nodes_finish;
        let allow_shell_nodes = self.allow_shell_nodes;
        let handle = rt.spawn(async move {
            Daemon::run_dataflow_with(
                None,
                &dataflow_path_for_daemon,
                dataflow_session.build_id,
                dataflow_session.local_build,
                dataflow_session.session_id,
                uv,
                LogDestination::Channel { sender: log_tx },
                write_events_to(),
                stop_after,
                debug,
                working_dir_override,
                // hub-resolved descriptor and/or `--env` merge — see above
                descriptor_override,
                // Left unset the descriptor decides; given, it overrides.
                match exit_when_nodes_finish {
                    Some(v) => RunDataflowOptions::default().exit_when_nodes_finish(v),
                    None => RunDataflowOptions::default(),
                }
                .fail_on_lost_backpressure_messages(fail_on_lost_backpressure_messages)
                // Passed down, not `set_var`ed: `Run` is public library API, so
                // other threads may be reading the environment.
                .env(EnvOptions::default().allow_shell_nodes(allow_shell_nodes)),
            )
            .await
        });
        let result = rt.block_on(handle);
        // Bound runtime shutdown to prevent hanging on blocking Drop impls
        // (e.g. zenoh::Session::drop blocks tokio workers on macOS during
        // TCP teardown). Without this, `rt` drops implicitly at end of scope
        // and waits indefinitely for all worker threads to exit (#2287).
        rt.shutdown_timeout(Duration::from_secs(10));
        // Flush the buffered log lines before returning (on both the success
        // and daemon-error paths — a failing run's final lines are the ones the
        // user needs most). In the normal case the daemon task has finished and
        // the runtime is shut down, so every `Sender` clone has been dropped,
        // the channel is closed, and the printer drains and exits. Bound the
        // wait, though: if `shutdown_timeout` leaked a tokio worker wedged in a
        // blocking `Drop` (the #2287 case it exists for), that worker's task —
        // and thus a `Sender<LogMessage>` clone — is never dropped, the channel
        // never closes, and joining the printer would hang forever. Wait at most
        // 5s for the drain to signal; if it does, `join` returns immediately,
        // otherwise give up the last few lines rather than hang the CLI.
        if printer_done_rx.recv_timeout(Duration::from_secs(5)).is_ok()
            && let Err(panic) = printer.join()
        {
            std::panic::resume_unwind(panic);
        }
        let result = result.context("dora-run daemon task panicked")??;
        handle_dataflow_result(result, None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn generated_dataflow_keeps_session_state_in_a_private_dir() {
        let (dir, run) =
            Run::for_generated_dataflow("nodes: []\n", PathBuf::from("source")).unwrap();
        assert_eq!(run.working_dir.as_deref(), Some(Path::new("source")));
        let dataflow = Path::new(&run.dataflow);
        assert_eq!(std::fs::read_to_string(dataflow).unwrap(), "nodes: []\n");
        // The session file `dora run` writes next to the descriptor must land
        // inside the private dir, not in a shared `$TMPDIR/out/`.
        let session_file = crate::session::session_file_path(dataflow).unwrap();
        assert!(
            session_file.starts_with(dir.path()),
            "{} is outside {}",
            session_file.display(),
            dir.path().display()
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(dir.path()).unwrap().permissions().mode();
            assert_eq!(mode & 0o077, 0, "temp dir must be private: {mode:o}");
        }
        let dir_path = dir.path().to_owned();
        drop(dir);
        assert!(!dir_path.exists(), "temp dir must be removed on drop");
    }
}
