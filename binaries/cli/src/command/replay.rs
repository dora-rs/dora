use std::{
    collections::{BTreeMap, BTreeSet},
    fs::File,
    path::{Path, PathBuf},
    time::Duration,
};

use clap::Args;
use dora_recording::RecordingReader;
use eyre::{Context, bail};

use crate::{
    command::{Executable, Run},
    common::parse_duration,
};

/// Replay a recorded dataflow from a `.drec` file.
///
/// Reads a recording, identifies which nodes produced the recorded data,
/// replaces them with replay nodes, and runs the modified dataflow.
/// Downstream nodes receive replayed data identically to live data.
///
/// Examples:
///
///   Replay at original speed:
///     dora replay recording.drec
///
///   Replay at 2x speed:
///     dora replay recording.drec --speed 2.0
///
///   Replay as fast as possible:
///     dora replay recording.drec --speed 0
///
///   Only replace specific nodes:
///     dora replay recording.drec --replace sensor,camera
///
///   Just generate the modified YAML:
///     dora replay recording.drec --output-yaml modified.yml
///
///   Start replaying 10 seconds into the recording:
///     dora replay recording.drec --start-at 10s
#[derive(Debug, Args)]
#[clap(verbatim_doc_comment)]
pub struct Replay {
    /// Path to the `.drec` recording file
    #[clap(value_name = "FILE")]
    file: String,

    /// Nodes to replace with replay (comma-separated). Default: all recorded source nodes.
    #[clap(long, value_name = "NODE_IDS", value_delimiter = ',')]
    replace: Vec<String>,

    /// Playback speed multiplier (default: 1.0, 0 = fast as possible)
    #[clap(long, default_value = "1.0", value_parser = parse_speed)]
    speed: f64,

    /// Loop the recording
    #[clap(long)]
    r#loop: bool,

    /// Start replay at or after this time offset into the recording.
    ///
    /// Examples:
    ///   --start-at 10s
    ///   --start-at 2s500ms
    ///   --start-at 500ms
    #[clap(long, value_name = "DURATION", verbatim_doc_comment)]
    #[arg(value_parser = parse_duration)]
    start_at: Option<Duration>,

    /// Just generate modified YAML, don't run
    #[clap(long, value_name = "PATH")]
    output_yaml: Option<String>,

    /// Restore per-node `config:` blocks onto non-replaced live nodes from a
    /// local dataflow YAML file (`dora record` intentionally omits `config:`
    /// from recordings to prevent secrets from leaking to sibling nodes or
    /// `.drec` artifacts).
    #[clap(long, value_name = "DATAFLOW_YAML")]
    config_from: Option<String>,
}

impl Executable for Replay {
    fn execute(self) -> eyre::Result<()> {
        // Run::execute() sets up its own tracing subscriber.
        run_replay(self)
    }
}

/// Smallest positive `--speed` we accept. Below this the pacing math
/// (`(delta as f64 / speed) as u64` nanoseconds) saturates to a sleep of many
/// years, which is never intended; `1e-6` still permits extreme slow-motion (a
/// 1 s recorded gap stretched to ~11.6 days), so it rejects only pathological
/// denormal-ish values, not any plausible debugging speed.
const MIN_SPEED: f64 = 1e-6;

/// clap `value_parser` for `--speed`.
///
/// A bare `f64` parse accepts `-1`, `nan`, and `inf`. The pacing math
/// (`replay-node::pacing_sleep_nanos`) treats anything `<= 0.0` as "as fast as
/// possible", a `NaN` slips through that guard (`NaN <= 0.0` is false) only to
/// yield `0` from the `as u64` cast, and a tiny positive value saturates that
/// cast to a multi-year sleep — so negatives, `NaN`, and absurdly small values
/// all silently misbehave. Validate here, at parse time, before `run_replay`
/// opens the recording:
///
/// - `0` and `inf` both mean "as fast as possible"; `inf` is normalized to
///   `0.0` rather than rejected because `dora replay` already accepts and acts
///   on it, and `dora-cli` is inside the 1.0 stability guarantee (an
///   overflowing literal like `1e400` parses to `inf` and lands here too).
/// - any finite multiplier `>= MIN_SPEED` is accepted;
/// - everything else (negative, `NaN`, `-inf`, `0 < speed < MIN_SPEED`) is a
///   clean clap usage error that echoes what the user typed.
fn parse_speed(s: &str) -> Result<f64, String> {
    let speed: f64 = s
        .parse()
        .map_err(|e| format!("`{s}` is not a number: {e}"))?;
    if speed == f64::INFINITY || speed == 0.0 {
        return Ok(0.0);
    }
    if speed.is_finite() && speed >= MIN_SPEED {
        return Ok(speed);
    }
    Err(format!(
        "`{s}` is not a valid --speed: use 0 or `inf` for as-fast-as-possible, \
         or a finite multiplier >= {MIN_SPEED}"
    ))
}

fn run_replay(args: Replay) -> eyre::Result<()> {
    let file = File::open(&args.file).wrap_err_with(|| {
        format!(
            "failed to open recording file `{}`\n\n  \
             hint: check the path is correct. Recording files have the `.drec` extension",
            args.file
        )
    })?;
    let mut reader = RecordingReader::open(file).wrap_err("failed to read recording header")?;

    let header = reader.header().clone();
    let descriptor_yaml = std::str::from_utf8(&header.descriptor_yaml)
        .wrap_err("invalid descriptor YAML in recording")?;

    let mut descriptor: serde_yaml::Value =
        serde_yaml::from_str(descriptor_yaml).wrap_err("failed to parse descriptor YAML")?;

    // Discover which nodes produced recorded data, the latest timestamp offset per
    // node, and how many messages each output carries (used to size receiver queues below).
    let mut recorded_counts: BTreeMap<String, BTreeMap<String, u64>> = BTreeMap::new();
    let mut node_last_offsets: BTreeMap<String, u64> = BTreeMap::new();
    // Only the ids and timestamps are needed here; `next_entry_header` skips copying each
    // entry's event payload out of the record buffer.
    while let Some(entry) = reader.next_entry_header()? {
        let last = node_last_offsets.entry(entry.node_id.clone()).or_default();
        *last = (*last).max(entry.timestamp_offset_nanos);
        *recorded_counts
            .entry(entry.node_id)
            .or_default()
            .entry(entry.output_id)
            .or_default() += 1;
    }
    super::recording::warn_if_unfinished(&reader, &args.file);

    if recorded_counts.is_empty() {
        bail!(
            "recording `{}` contains no messages\n\n  \
             hint: the recording may be empty or corrupted. \
             Try re-recording with `dora record`",
            args.file
        );
    }

    let explicit_replace = !args.replace.is_empty();
    // Determine which nodes to replace
    let nodes_to_replace: BTreeSet<String> = if args.replace.is_empty() {
        recorded_counts.keys().cloned().collect()
    } else {
        let requested: BTreeSet<String> = args.replace.into_iter().collect();
        for name in &requested {
            if !recorded_counts.contains_key(name) {
                bail!(
                    "node `{name}` not found in recording. Recorded nodes: {}",
                    recorded_counts
                        .keys()
                        .cloned()
                        .collect::<Vec<_>>()
                        .join(", ")
                );
            }
        }
        requested
    };

    if args.speed == 0.0 && nodes_to_replace.len() < recorded_counts.len() {
        eprintln!(
            "warning: partial --replace with --speed 0: live intermediate nodes may re-emit \
             faster than their downstream consumers' default input queues can absorb"
        );
    }

    // Find replay node binary
    let replay_node_bin = find_replay_node_binary()?;
    let recording_path =
        dunce::canonicalize(&args.file).wrap_err("failed to canonicalize recording path")?;

    // Modify the descriptor YAML
    let nodes = descriptor
        .get_mut("nodes")
        .and_then(|v| v.as_sequence_mut())
        .ok_or_else(|| eyre::eyre!("descriptor has no nodes array"))?;

    let unmapped = unmapped_recorded_nodes(nodes, &nodes_to_replace);
    if !unmapped.is_empty() {
        let unmapped_list = unmapped.join(", ");
        if explicit_replace {
            bail!(
                "cannot replay `{unmapped_list}`: not a top-level node of the recorded dataflow \
                 (a node inside a `module:` is recorded under its expanded id, but replay \
                 can only replace top-level nodes)"
            );
        }
        eprintln!(
            "warning: recorded nodes `{unmapped_list}` are not top-level nodes of the recorded \
             dataflow (e.g. nodes inside a `module:`), so they run live instead of being \
             replayed"
        );
    }

    let unmapped_set: BTreeSet<&str> = unmapped.iter().map(|s| s.as_str()).collect();
    let actually_replaced: BTreeSet<String> = nodes_to_replace
        .iter()
        .filter(|id| !unmapped_set.contains(id.as_str()))
        .cloned()
        .collect();

    let warnings = validate_start_at(
        args.start_at,
        &actually_replaced,
        &node_last_offsets,
        explicit_replace,
    )?;
    for warning in warnings {
        eprintln!("warning: {warning}");
    }

    replace_recorded_nodes_with_replay(
        nodes,
        &nodes_to_replace,
        &replay_node_bin,
        &recording_path,
        args.speed,
        args.r#loop,
        args.start_at,
    );

    if let Some(config_from_path) = &args.config_from {
        restore_live_node_configs_from_file(nodes, &nodes_to_replace, Path::new(config_from_path))?;
    }
    let sizing = raise_replayed_input_queue_sizes(nodes, &nodes_to_replace, &recorded_counts);
    for input in &sizing.lossy {
        // Nothing holds the replay node for an input that is not under
        // `backpressure`: on the direct zenoh path the receiver's ingress
        // drops, on the daemon path (when a sibling consumer pins the output
        // there) the daemon drops. Either is logged by whoever drops, and
        // neither fails the replay — say here that it can happen
        // (dora-rs/dora#3397).
        eprintln!(
            "warning: input `{input}` keeps its own queue policy, so a full-speed replay \
             can drop messages it does not drain in time (logged as a warning by the \
             daemon or the receiving node). Set queue_policy: backpressure on it to \
             replay it losslessly."
        );
    }
    if sizing.backpressure_inputs > 0 {
        // Replay makes replayed inputs `backpressure` so one pass is buffered
        // rather than silently dropped (#2144). Since #3429 that also pins each
        // replayed producer's output to the daemon transport path, so replay
        // runs without shared-memory zero-copy and any single recorded message
        // larger than the daemon cap fails to replay. Surface it here instead
        // of leaving a silent slowdown / an opaque send error (#3448).
        eprintln!(
            "warning: replayed inputs use queue_policy: backpressure, which pins each \
             replayed producer's output to the daemon transport path. Replay therefore \
             runs without shared-memory zero-copy, and any single recorded message larger \
             than {} bytes ({} MiB) cannot be replayed (it exceeds the daemon transport \
             limit). See dora-rs/dora#3448.",
            dora_message::MAX_MESSAGE_BYTES,
            dora_message::MAX_MESSAGE_BYTES / (1024 * 1024),
        );
    }

    let modified_yaml =
        serde_yaml::to_string(&descriptor).wrap_err("failed to serialize modified descriptor")?;

    // If --output-yaml, just write and exit
    if let Some(output_path) = args.output_yaml {
        std::fs::write(&output_path, &modified_yaml)
            .wrap_err_with(|| format!("failed to write {output_path}"))?;
        eprintln!("Modified descriptor written to {output_path}");
        return Ok(());
    }

    eprintln!(
        "Replaying {} nodes from {}",
        nodes_to_replace.len(),
        args.file
    );
    eprintln!(
        "Replaced: {}",
        nodes_to_replace
            .iter()
            .cloned()
            .collect::<Vec<_>>()
            .join(", ")
    );
    eprintln!("Speed: {}x\n", args.speed);

    // The modified YAML lives in a temp dir, but the original descriptor's
    // `build: cargo build -p <node>` directives need to run in a dir where
    // Cargo.toml is reachable and the descriptor's relative `path:` entries
    // resolve. Mirror `dora record`'s fix (#1674) with the .drec file's
    // parent as the working_dir.
    //
    // Convention: the .drec is expected to live next to (or under) the
    // original dataflow directory -- i.e. `dora record foo.yml -o foo.drec`
    // writes foo.drec into foo.yml's parent if invoked from that dir. If a
    // user moves the .drec to a dir without the workspace visible (e.g.
    // `/tmp`), they'll get the same confusing error they'd get from
    // `cargo build` in that dir, which is expected -- build commands need
    // to resolve against a workspace.
    let recording_dir = PathBuf::from(&args.file)
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let (_tmp_dir, run) = Run::for_generated_dataflow(&modified_yaml, recording_dir)?;
    // A replay exists to reproduce the recording: every replayed input is a
    // backpressure input, and a message lost on one makes the run exit
    // non-zero rather than warn (dora-rs/dora#3397).
    run.execute_with(true)
}

/// Validates that `--start-at` falls before the end of the recording for the
/// nodes being replaced, and emits warnings for any individual replaced nodes
/// that have no records at or after the start offset.
fn validate_start_at(
    start_at: Option<Duration>,
    actually_replaced: &BTreeSet<String>,
    node_last_offsets: &BTreeMap<String, u64>,
    explicit_replace: bool,
) -> eyre::Result<Vec<String>> {
    let Some(start_at) = start_at else {
        return Ok(Vec::new());
    };
    let start_nanos = u64::try_from(start_at.as_nanos()).unwrap_or(u64::MAX);

    let max_replaced_offset = actually_replaced
        .iter()
        .filter_map(|node| node_last_offsets.get(node).copied())
        .max()
        .unwrap_or(0);

    if actually_replaced.is_empty() || start_nanos >= max_replaced_offset {
        if explicit_replace {
            if actually_replaced.len() == 1 {
                let node = actually_replaced.iter().next().unwrap();
                bail!(
                    "start offset `{start_at:?}` ({start_nanos} ns) is at or past the end of replaced node `{node}` ({max_replaced_offset} ns)"
                );
            } else {
                bail!(
                    "start offset `{start_at:?}` ({start_nanos} ns) is at or past the end of the replaced recorded nodes ({max_replaced_offset} ns)"
                );
            }
        } else {
            bail!(
                "start offset `{start_at:?}` ({start_nanos} ns) is at or past the end of the recording ({max_replaced_offset} ns)"
            );
        }
    }

    let mut warnings = Vec::new();
    for node in actually_replaced {
        if let Some(&node_last) = node_last_offsets.get(node)
            && start_nanos >= node_last
        {
            warnings.push(format!(
                "start offset `{start_at:?}` ({start_nanos} ns) is at or past the end of node `{node}` ({node_last} ns); it will replay no messages"
            ));
        }
    }
    Ok(warnings)
}

/// The recorded nodes in `nodes_to_replace` that `nodes` has no entry for,
/// so replay cannot swap them for a replay node. A node inside a `module:` is
/// recorded under its expanded id (`<module>.<inner>`), while the recording
/// keeps the unexpanded dataflow, which lists only the module node.
fn unmapped_recorded_nodes(
    nodes: &serde_yaml::Sequence,
    nodes_to_replace: &BTreeSet<String>,
) -> Vec<String> {
    let ids: BTreeSet<&str> = nodes.iter().filter_map(|n| n.get("id")?.as_str()).collect();
    nodes_to_replace
        .iter()
        .filter(|id| !ids.contains(id.as_str()))
        .cloned()
        .collect()
}

/// Rewrites each recorded node in the descriptor into a replay node: swaps its
/// `path` for the `dora-replay-node` binary, strips the build/source/operator
/// keys (including `hub:`/`ros2:`, which are exclusive with `path`, and a
/// `path_sha256` or `path_fallback` that would now apply to the local replay
/// binary), its `inputs`/`input_types` and its `send_stdout_as`/`send_logs_as`,
/// republishes its recorded `outputs`, and injects the `DORA_REPLAY_*` env the
/// replay node reads (file, node id, speed, loop).
fn replace_recorded_nodes_with_replay(
    nodes: &mut serde_yaml::Sequence,
    nodes_to_replace: &BTreeSet<String>,
    replay_node_bin: &Path,
    recording_path: &Path,
    speed: f64,
    r#loop: bool,
    start_at: Option<Duration>,
) {
    for node in nodes.iter_mut() {
        let node_id = node
            .get("id")
            .and_then(|v| v.as_str())
            .unwrap_or_default()
            .to_string();

        if !nodes_to_replace.contains(&node_id) {
            continue;
        }

        let outputs = replay_node_outputs(node);
        node["path"] = serde_yaml::Value::String(replay_node_bin.to_string_lossy().to_string());

        if let serde_yaml::Value::Mapping(map) = node {
            for key in [
                "build",
                "git",
                "branch",
                "tag",
                "rev",
                "operator",
                "operators",
                "custom",
                "args",
                "hub",
                "ros2",
                "path_sha256",
                "path_fallback",
                "config",
                "inputs",
                "input_types",
                // The daemon turns every line the process prints into an
                // output under these names. The process is now
                // `dora-replay-node`, which re-sends the recorded messages of
                // those outputs itself, so its own stderr status lines would
                // otherwise reach downstream nodes as extra, never-recorded
                // messages.
                "send_stdout_as",
                "send_logs_as",
            ] {
                map.remove(serde_yaml::Value::String(key.to_string()));
            }
            map.insert(serde_yaml::Value::String("outputs".to_string()), outputs);
        }

        let env = node.get_mut("env").and_then(|v| v.as_mapping_mut());
        let env = if let Some(env) = env {
            env
        } else {
            node["env"] = serde_yaml::Value::Mapping(serde_yaml::Mapping::new());
            node.get_mut("env").unwrap().as_mapping_mut().unwrap()
        };

        env.insert(
            serde_yaml::Value::String("DORA_REPLAY_FILE".to_string()),
            serde_yaml::Value::String(recording_path.to_string_lossy().to_string()),
        );
        env.insert(
            serde_yaml::Value::String("DORA_REPLAY_NODE".to_string()),
            serde_yaml::Value::String(node_id),
        );
        env.insert(
            serde_yaml::Value::String("DORA_REPLAY_SPEED".to_string()),
            serde_yaml::Value::String(speed.to_string()),
        );
        if r#loop {
            env.insert(
                serde_yaml::Value::String("DORA_REPLAY_LOOP".to_string()),
                serde_yaml::Value::String("true".to_string()),
            );
        }
        if let Some(start) = start_at {
            let start_nanos = u64::try_from(start.as_nanos()).unwrap_or(u64::MAX);
            env.insert(
                serde_yaml::Value::String("DORA_REPLAY_START_AT".to_string()),
                serde_yaml::Value::String(start_nanos.to_string()),
            );
        }
    }
}

/// Restore per-node `config:` blocks from `source_path` onto live (non-replaced)
/// nodes in `nodes`. Replaced nodes (`dora-replay-node`) never receive the
/// original node's `config:`.
fn restore_live_node_configs_from_file(
    nodes: &mut serde_yaml::Sequence,
    nodes_to_replace: &BTreeSet<String>,
    source_path: &Path,
) -> eyre::Result<()> {
    let raw = std::fs::read_to_string(source_path).wrap_err_with(|| {
        format!(
            "failed to read --config-from file `{}`",
            source_path.display()
        )
    })?;
    let source: serde_yaml::Value = serde_yaml::from_str(&raw).wrap_err_with(|| {
        format!(
            "failed to parse --config-from YAML `{}`",
            source_path.display()
        )
    })?;
    restore_live_node_configs(nodes, nodes_to_replace, &source);
    Ok(())
}

fn restore_live_node_configs(
    nodes: &mut serde_yaml::Sequence,
    nodes_to_replace: &BTreeSet<String>,
    source: &serde_yaml::Value,
) {
    let Some(source_nodes) = source.get("nodes").and_then(|v| v.as_sequence()) else {
        return;
    };
    let mut configs_by_id: BTreeMap<String, serde_yaml::Value> = BTreeMap::new();
    for src in source_nodes {
        if let Some(id) = src.get("id").and_then(|v| v.as_str())
            && let Some(cfg) = src.get("config")
        {
            configs_by_id.insert(id.to_string(), cfg.clone());
        }
    }
    for node in nodes.iter_mut() {
        let Some(id) = node.get("id").and_then(|v| v.as_str()).map(str::to_string) else {
            continue;
        };
        if nodes_to_replace.contains(&id) {
            continue;
        }
        if let Some(cfg) = configs_by_id.get(&id)
            && let Some(map) = node.as_mapping_mut()
        {
            map.insert(serde_yaml::Value::String("config".to_string()), cfg.clone());
        }
    }
}

fn replay_node_outputs(node: &serde_yaml::Value) -> serde_yaml::Value {
    let mut outputs = serde_yaml::Sequence::new();
    append_outputs(&mut outputs, node.get("outputs"));
    append_outputs(
        &mut outputs,
        node.get("operator").and_then(|v| v.get("outputs")),
    );
    if let Some(operators) = node.get("operators").and_then(|v| v.as_sequence()) {
        for operator in operators {
            let Some(operator_id) = operator.get("id").and_then(|v| v.as_str()) else {
                continue;
            };
            append_prefixed_outputs(&mut outputs, operator_id, operator.get("outputs"));
        }
    }
    serde_yaml::Value::Sequence(outputs)
}

fn append_outputs(outputs: &mut serde_yaml::Sequence, value: Option<&serde_yaml::Value>) {
    if let Some(node_outputs) = value.and_then(|v| v.as_sequence()) {
        outputs.extend(node_outputs.iter().cloned());
    }
}

fn append_prefixed_outputs(
    outputs: &mut serde_yaml::Sequence,
    prefix: &str,
    value: Option<&serde_yaml::Value>,
) {
    if let Some(node_outputs) = value.and_then(|v| v.as_sequence()) {
        outputs.extend(node_outputs.iter().filter_map(|output| {
            output
                .as_str()
                .map(|output_id| serde_yaml::Value::String(format!("{prefix}/{output_id}")))
        }));
    }
}

/// Raises replayed inputs' node-level queue sizes so a full-speed replay does
/// not drop messages *at the node input-queue layer*.
///
/// Replay can outpace receivers — especially with `--speed 0` — and dora's
/// real-time defaults drop under pressure: each input queue holds
/// `DEFAULT_QUEUE_SIZE` messages (drop-oldest), and the node event channel is
/// sized from the queue sizes. For every input fed by a replayed node, this
/// sets `queue_size` to the recorded message count for that output and
/// `queue_policy: backpressure`, so one pass of the recording fits entirely
/// and any residual overflow is logged loudly instead of dropped silently
/// (#2144).
///
/// Scope and limits:
/// - Inputs with an explicit `queue_size` are left untouched: an explicit
///   size encodes deliberate freshness semantics (e.g. `queue_size: 1`),
///   which replay should reproduce, not override.
/// - Only inputs *directly* sourced from replayed nodes are adjusted. With a
///   partial `--replace`, live intermediate nodes can re-emit at full speed
///   into their own downstream consumers' default queues (warned at the call
///   site).
/// - The sizing bounds one pass of the recording; `--loop` can still
///   overflow, at which point the backpressure policy logs errors at its
///   hard cap instead of dropping silently.
/// - The node input queue is one of three layers, and `backpressure` is what
///   makes the other two hold. A *replayed* producer's output never
///   traverses the direct node-to-node zenoh data plane: since #3429 a
///   `backpressure` input pins its producer's output to the daemon transport
///   path (`daemon_only`, `binaries/daemon/src/output_routing.rs`), and on
///   that path the daemon holds the producer's send while the receiver's
///   channel is full instead of dropping (#3397), so the replay node's
///   `send_output` blocks and a full-speed pass delivers every message. The
///   trade is the daemon path's own limits — no shared-memory zero-copy, and
///   a hard `MAX_MESSAGE_BYTES` (64 MiB) per-message cap that fails the
///   replay of any larger recorded message (dora-rs/dora#3448); the caller
///   surfaces that via the returned count. Two edges stay on the direct path
///   and are warned at the call site: an explicitly sized input (see above)
///   and, in a *partial* `--replace`, a live intermediate node's re-emits
///   into its own downstream consumers.
///
/// Returns what the caller needs to warn about: how many replayed-sourced
/// inputs ended up backpressured (i.e. how many replayed outputs are pinned
/// to the daemon transport path), and which replayed-sourced inputs are not
/// — they size their own queue, or chose `drop_oldest` — and so may drop.
fn raise_replayed_input_queue_sizes(
    nodes: &mut serde_yaml::Sequence,
    nodes_to_replace: &BTreeSet<String>,
    recorded_counts: &BTreeMap<String, BTreeMap<String, u64>>,
) -> ReplayInputSizing {
    let mut sizing = ReplayInputSizing::default();
    for node in nodes.iter_mut() {
        let node_id = node
            .get("id")
            .and_then(|v| v.as_str())
            .unwrap_or_default()
            .to_owned();
        if nodes_to_replace.contains(&node_id) {
            continue;
        }

        // Inputs can live at the node level, under a single `operator:`, or
        // per-entry in an `operators:` list.
        for holder_key in ["inputs", "operator"] {
            let Some(holder) = node.get_mut(holder_key) else {
                continue;
            };
            let inputs = match holder_key {
                "inputs" => holder.as_mapping_mut(),
                _ => holder.get_mut("inputs").and_then(|v| v.as_mapping_mut()),
            };
            if let Some(inputs) = inputs {
                raise_input_queue_sizes(
                    &node_id,
                    inputs,
                    nodes_to_replace,
                    recorded_counts,
                    &mut sizing,
                );
            }
        }
        if let Some(operators) = node.get_mut("operators").and_then(|v| v.as_sequence_mut()) {
            for operator in operators.iter_mut() {
                if let Some(inputs) = operator.get_mut("inputs").and_then(|v| v.as_mapping_mut()) {
                    raise_input_queue_sizes(
                        &node_id,
                        inputs,
                        nodes_to_replace,
                        recorded_counts,
                        &mut sizing,
                    );
                }
            }
        }
    }
    sizing
}

/// What [`raise_replayed_input_queue_sizes`] found, for the call site's
/// warnings.
#[derive(Debug, Default, PartialEq, Eq)]
struct ReplayInputSizing {
    /// Replayed-sourced inputs under `queue_policy: backpressure` — each pins
    /// its producer's output to the daemon transport path (#3448).
    backpressure_inputs: usize,
    /// Replayed-sourced inputs that end up without `backpressure` — they set
    /// their own `queue_size` or `queue_policy: drop_oldest` — as
    /// `<node>/<input>`; nothing holds the replay node for these.
    lossy: Vec<String>,
}

/// Sizes the replayed-sourced inputs in `inputs` (see
/// [`raise_replayed_input_queue_sizes`]) and accounts for them in `sizing`.
fn raise_input_queue_sizes(
    node_id: &str,
    inputs: &mut serde_yaml::Mapping,
    nodes_to_replace: &BTreeSet<String>,
    recorded_counts: &BTreeMap<String, BTreeMap<String, u64>>,
    sizing: &mut ReplayInputSizing,
) {
    let source_key = serde_yaml::Value::String("source".to_string());
    let queue_size_key = serde_yaml::Value::String("queue_size".to_string());
    let queue_policy_key = serde_yaml::Value::String("queue_policy".to_string());

    for (input_id, value) in inputs.iter_mut() {
        // Inputs are either a plain `node/output` string or a mapping with
        // a `source` key (plus optional queue_size/queue_policy/timeout).
        let (source, explicitly_sized) = match &*value {
            serde_yaml::Value::String(s) => (s.clone(), false),
            serde_yaml::Value::Mapping(m) => match m.get(&source_key).and_then(|v| v.as_str()) {
                Some(s) => (s.to_string(), m.contains_key(&queue_size_key)),
                None => continue,
            },
            _ => continue,
        };
        let Some((source_node, source_output)) = source.split_once('/') else {
            continue;
        };
        if !nodes_to_replace.contains(source_node) {
            continue;
        }
        let lossy = |sizing: &mut ReplayInputSizing| {
            let input_id = input_id.as_str().unwrap_or_default();
            sizing.lossy.push(format!("{node_id}/{input_id}"));
        };
        if explicitly_sized {
            // Explicit user sizing wins (see fn docs); only the policy decides
            // whether the input is held for.
            let policy = value.get(&queue_policy_key).and_then(|v| v.as_str());
            if policy == Some("backpressure") {
                sizing.backpressure_inputs += 1;
            } else {
                lossy(sizing);
            }
            continue;
        }
        let Some(&count) = recorded_counts
            .get(source_node)
            .and_then(|outputs| outputs.get(source_output))
        else {
            continue;
        };
        let new_size = count.max(dora_message::config::DEFAULT_QUEUE_SIZE as u64);

        let mapping = match value {
            serde_yaml::Value::Mapping(m) => m,
            _ => {
                let mut m = serde_yaml::Mapping::new();
                m.insert(source_key.clone(), serde_yaml::Value::String(source));
                *value = serde_yaml::Value::Mapping(m);
                match value.as_mapping_mut() {
                    Some(m) => m,
                    None => continue,
                }
            }
        };
        mapping.insert(
            queue_size_key.clone(),
            serde_yaml::Value::Number(new_size.into()),
        );
        // `backpressure` is what keeps one replay pass lossless at the node
        // queue (#2144), but since #3429 it also pins the *producer's* output
        // to the daemon transport path (`output_routing.rs`). Count every
        // replayed input that ends up backpressured — inserted here or already
        // set by the user — so the caller can surface that demotion (#3448).
        let policy_is_backpressure = match mapping.get(&queue_policy_key).and_then(|v| v.as_str()) {
            Some(policy) => policy == "backpressure",
            None => {
                mapping.insert(
                    queue_policy_key.clone(),
                    serde_yaml::Value::String("backpressure".to_string()),
                );
                true
            }
        };
        if policy_is_backpressure {
            sizing.backpressure_inputs += 1;
        } else {
            lossy(sizing);
        }
    }
}

fn find_replay_node_binary() -> eyre::Result<PathBuf> {
    super::node_binary::find("dora-replay-node", "dora-replay-node")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A module's inner node is recorded as `<module>.<inner>`, but the
    /// recording keeps the unexpanded dataflow, so replay must flag it
    /// rather than silently run it live.
    #[test]
    fn a_recorded_module_inner_node_is_reported_as_unmapped() {
        let descriptor: serde_yaml::Value = serde_yaml::from_str(
            "nodes:\n  - id: src\n    path: src.py\n  - id: pipe\n    module: m.yml\n",
        )
        .unwrap();
        let nodes = descriptor["nodes"].as_sequence().unwrap();
        let recorded = BTreeSet::from(["src".to_string(), "pipe.inner".to_string()]);
        assert_eq!(unmapped_recorded_nodes(nodes, &recorded), ["pipe.inner"]);
    }

    fn run_rewrite(yaml: &str, replaced: &[&str], counts: &[(&str, &str, u64)]) -> String {
        run_rewrite_counted(yaml, replaced, counts).0
    }

    /// Like [`run_rewrite`], but also returns what
    /// `raise_replayed_input_queue_sizes` reports for the call site's warnings
    /// (the daemon-path demotion count, #3448; the explicitly sized inputs
    /// left on the direct path, #3397).
    fn run_rewrite_counted(
        yaml: &str,
        replaced: &[&str],
        counts: &[(&str, &str, u64)],
    ) -> (String, ReplayInputSizing) {
        let mut descriptor: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        let nodes = descriptor
            .get_mut("nodes")
            .and_then(|v| v.as_sequence_mut())
            .unwrap();
        let nodes_to_replace: BTreeSet<String> = replaced.iter().map(|s| s.to_string()).collect();
        let mut recorded_counts: BTreeMap<String, BTreeMap<String, u64>> = BTreeMap::new();
        for (n, o, c) in counts {
            recorded_counts
                .entry(n.to_string())
                .or_default()
                .insert(o.to_string(), *c);
        }
        let sizing = raise_replayed_input_queue_sizes(nodes, &nodes_to_replace, &recorded_counts);
        (serde_yaml::to_string(&descriptor).unwrap(), sizing)
    }

    fn replaced_with_replay(yaml: &str, replaced: &[&str]) -> String {
        let mut descriptor: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        let nodes = descriptor
            .get_mut("nodes")
            .and_then(|v| v.as_sequence_mut())
            .unwrap();
        let nodes_to_replace: BTreeSet<String> = replaced.iter().map(|s| s.to_string()).collect();
        replace_recorded_nodes_with_replay(
            nodes,
            &nodes_to_replace,
            &PathBuf::from("/tmp/dora-replay-node"),
            &PathBuf::from("/tmp/recording.drec"),
            1.0,
            false,
            None,
        );
        serde_yaml::to_string(&descriptor).unwrap()
    }

    #[test]
    fn replace_with_replay_injects_start_at() {
        let yaml = "nodes:\n  - id: cam\n    path: cam.py\n";
        let mut descriptor: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        let nodes = descriptor
            .get_mut("nodes")
            .and_then(|v| v.as_sequence_mut())
            .unwrap();
        let mut nodes_to_replace = BTreeSet::new();
        nodes_to_replace.insert("cam".to_string());
        replace_recorded_nodes_with_replay(
            nodes,
            &nodes_to_replace,
            &PathBuf::from("/tmp/dora-replay-node"),
            &PathBuf::from("/tmp/recording.drec"),
            1.0,
            false,
            Some(Duration::from_nanos(12345678)),
        );
        let cam_node = &nodes[0];
        let env = cam_node.get("env").unwrap();
        assert_eq!(
            env.get("DORA_REPLAY_START_AT").unwrap().as_str().unwrap(),
            "12345678"
        );
    }

    #[test]
    fn parse_speed_accepts_valid_and_rejects_invalid() {
        // Valid: 0 (as fast as possible) and any finite positive multiplier.
        assert_eq!(parse_speed("0").unwrap(), 0.0);
        assert_eq!(parse_speed("1.0").unwrap(), 1.0);
        assert_eq!(parse_speed("0.25").unwrap(), 0.25);
        assert_eq!(parse_speed("1000").unwrap(), 1000.0);

        // `inf` — and an overflowing literal, which parses to `inf` — mean
        // "as fast as possible" and normalize to 0.0 rather than erroring
        // (`dora replay` already accepts them; dora-cli is 1.0-stable).
        assert_eq!(parse_speed("inf").unwrap(), 0.0);
        assert_eq!(parse_speed("1e400").unwrap(), 0.0);

        // Invalid: negative, NaN, -inf, and an absurdly small value that would
        // saturate the pacing cast to a multi-year sleep — all previously
        // silent misbehavior — plus non-numbers.
        assert!(parse_speed("-1").is_err());
        assert!(parse_speed("nan").is_err());
        assert!(parse_speed("-inf").is_err());
        assert!(parse_speed("1e-300").is_err());
        assert!(parse_speed("fast").is_err());

        // The error echoes what the user typed, not the parsed f64.
        let err = parse_speed("1e-300").unwrap_err();
        assert!(err.contains("1e-300"), "error should name the input: {err}");
    }

    /// Guards that `value_parser = parse_speed` is actually wired onto the
    /// `--speed` arg: without it these would parse as a bare `f64` and the
    /// invalid values would slip through, so this fails if the attribute is
    /// dropped even though `parse_speed_accepts_valid_and_rejects_invalid`
    /// would still pass.
    #[test]
    fn speed_value_parser_is_wired_onto_the_arg() {
        use clap::Parser;

        #[derive(Parser)]
        struct Cli {
            #[command(flatten)]
            replay: Replay,
        }

        // Rejected at parse time (use `=` so the leading `-` isn't read as a flag).
        assert!(Cli::try_parse_from(["dora", "rec.drec", "--speed=-1"]).is_err());
        assert!(Cli::try_parse_from(["dora", "rec.drec", "--speed=nan"]).is_err());
        // `inf` is accepted and normalized to as-fast-as-possible (0.0).
        let cli = Cli::try_parse_from(["dora", "rec.drec", "--speed=inf"]).unwrap();
        assert_eq!(cli.replay.speed, 0.0);
    }

    #[test]
    fn start_at_value_parser_is_wired_onto_the_arg() {
        use clap::Parser;

        #[derive(Parser)]
        struct Cli {
            #[command(flatten)]
            replay: Replay,
        }

        // Accepts valid durations in various units.
        let cli = Cli::try_parse_from(["dora", "rec.drec", "--start-at=10s"]).unwrap();
        assert_eq!(cli.replay.start_at, Some(Duration::from_secs(10)));

        let cli = Cli::try_parse_from(["dora", "rec.drec", "--start-at=500ms"]).unwrap();
        assert_eq!(cli.replay.start_at, Some(Duration::from_millis(500)));

        let cli = Cli::try_parse_from(["dora", "rec.drec", "--start-at=2s500ms"]).unwrap();
        assert_eq!(cli.replay.start_at, Some(Duration::from_millis(2500)));

        // Rejects invalid duration strings.
        assert!(Cli::try_parse_from(["dora", "rec.drec", "--start-at=invalid"]).is_err());
        assert!(Cli::try_parse_from(["dora", "rec.drec", "--start-at=-5s"]).is_err());
    }

    #[test]
    fn validate_start_at_none_returns_no_warnings() {
        let mut offsets = BTreeMap::new();
        offsets.insert("cam".to_string(), 10_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("cam".to_string());

        let res = validate_start_at(None, &replaced, &offsets, false).unwrap();
        assert!(res.is_empty());
    }

    #[test]
    fn validate_start_at_within_bounds_returns_no_warnings() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 20_000_000_000);
        offsets.insert("camera".to_string(), 30_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("imu".to_string());
        replaced.insert("camera".to_string());

        let res =
            validate_start_at(Some(Duration::from_secs(10)), &replaced, &offsets, false).unwrap();
        assert!(res.is_empty());
    }

    #[test]
    fn validate_start_at_rejects_single_replaced_node_past_end() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        offsets.insert("camera".to_string(), 60_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("imu".to_string());

        let err = validate_start_at(Some(Duration::from_secs(50)), &replaced, &offsets, true)
            .unwrap_err();
        assert!(
            err.to_string().contains("start offset `50s` (50000000000 ns) is at or past the end of replaced node `imu` (40000000000 ns)"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn validate_start_at_rejects_multiple_replaced_nodes_all_past_end() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 30_000_000_000);
        offsets.insert("gps".to_string(), 40_000_000_000);
        offsets.insert("camera".to_string(), 60_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("imu".to_string());
        replaced.insert("gps".to_string());

        let err = validate_start_at(Some(Duration::from_secs(50)), &replaced, &offsets, true)
            .unwrap_err();
        assert!(
            err.to_string().contains("start offset `50s` (50000000000 ns) is at or past the end of the replaced recorded nodes (40000000000 ns)"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn validate_start_at_warns_on_partial_replaced_nodes_past_end() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        offsets.insert("camera".to_string(), 60_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("camera".to_string());
        replaced.insert("imu".to_string());

        let warnings =
            validate_start_at(Some(Duration::from_secs(50)), &replaced, &offsets, true).unwrap();
        assert_eq!(warnings.len(), 1);
        assert!(
            warnings[0].contains("start offset `50s` (50000000000 ns) is at or past the end of node `imu` (40000000000 ns); it will replay no messages"),
            "unexpected warning: {:?}",
            warnings[0]
        );
    }

    #[test]
    fn validate_start_at_rejects_past_end_without_explicit_replace() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        offsets.insert("camera".to_string(), 60_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("camera".to_string());
        replaced.insert("imu".to_string());

        let err = validate_start_at(Some(Duration::from_secs(70)), &replaced, &offsets, false)
            .unwrap_err();
        assert!(
            err.to_string().contains("start offset `70s` (70000000000 ns) is at or past the end of the recording (60000000000 ns)"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn validate_start_at_warns_without_explicit_replace_when_one_node_ends_early() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        offsets.insert("camera".to_string(), 60_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("camera".to_string());
        replaced.insert("imu".to_string());

        let warnings =
            validate_start_at(Some(Duration::from_secs(50)), &replaced, &offsets, false).unwrap();
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("node `imu`"));
    }

    #[test]
    fn validate_start_at_rejects_boundary_offset() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("imu".to_string());

        let err = validate_start_at(Some(Duration::from_secs(40)), &replaced, &offsets, true)
            .unwrap_err();
        assert!(
            err.to_string().contains("start offset `40s` (40000000000 ns) is at or past the end of replaced node `imu` (40000000000 ns)"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn validate_start_at_rejects_empty_actually_replaced() {
        let offsets = BTreeMap::new();
        let replaced = BTreeSet::new();

        let err = validate_start_at(Some(Duration::from_secs(10)), &replaced, &offsets, false)
            .unwrap_err();
        assert!(
            err.to_string().contains(
                "start offset `10s` (10000000000 ns) is at or past the end of the recording (0 ns)"
            ),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn validate_start_at_rejects_overflow_start_duration() {
        let mut offsets = BTreeMap::new();
        offsets.insert("imu".to_string(), 40_000_000_000);
        let mut replaced = BTreeSet::new();
        replaced.insert("imu".to_string());

        let err = validate_start_at(Some(Duration::MAX), &replaced, &offsets, true).unwrap_err();
        assert!(
            err.to_string()
                .contains("is at or past the end of replaced node `imu`")
        );
    }

    #[test]
    fn validate_start_at_filters_unmapped_module_nodes_so_they_do_not_mask_dead_top_level_nodes() {
        let mut offsets = BTreeMap::new();
        offsets.insert("camera".to_string(), 40_000_000_000);
        // An unmapped inner module node produced records up to 100s, but runs live and is not replayed:
        offsets.insert("module/inner".to_string(), 100_000_000_000);

        let mut replaced = BTreeSet::new();
        // `actually_replaced` excludes "module/inner" because it is unmapped:
        replaced.insert("camera".to_string());

        let err = validate_start_at(Some(Duration::from_secs(50)), &replaced, &offsets, false)
            .unwrap_err();
        assert!(
            err.to_string().contains("start offset `50s` (50000000000 ns) is at or past the end of the recording (40000000000 ns)"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn replay_replacement_preserves_outputs_from_all_descriptor_node_kinds() {
        // `custom:` is deliberately absent: `Node` is `deny_unknown_fields` and
        // has no `custom` field, so such a descriptor cannot deserialize.
        let out = replaced_with_replay(
            concat!(
                "nodes:\n",
                "- id: single\n",
                "  operator:\n",
                "    python: single.py\n",
                "    outputs:\n",
                "      - image\n",
                "- id: runtime\n",
                "  operators:\n",
                "  - id: op\n",
                "    python: runtime.py\n",
                "    outputs:\n",
                "      - status\n",
                "- id: sink\n",
                "  inputs:\n",
                "    image: single/image\n",
                "    status: runtime/op/status\n",
            ),
            &["single", "runtime"],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();

        assert_eq!(parsed["nodes"][0]["outputs"][0].as_str(), Some("image"));
        assert!(parsed["nodes"][0].get("operator").is_none());
        assert_eq!(parsed["nodes"][1]["outputs"][0].as_str(), Some("op/status"));
        assert!(parsed["nodes"][1].get("operators").is_none());
        assert_eq!(
            parsed["nodes"][2]["inputs"]["image"].as_str(),
            Some("single/image")
        );
    }

    #[test]
    fn replay_replacement_strips_log_outputs_but_keeps_them_declared() {
        let out = replaced_with_replay(
            concat!(
                "nodes:\n",
                "- id: cam\n",
                "  path: cam.py\n",
                "  send_stdout_as: text\n",
                "  send_logs_as: logs\n",
                "  outputs:\n",
                "    - image\n",
                "    - text\n",
                "    - logs\n",
                "- id: logger\n",
                "  path: logger.py\n",
                "  send_stdout_as: text\n",
                "  inputs:\n",
                "    t: cam/text\n",
                "  outputs:\n",
                "    - text\n",
            ),
            &["cam"],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();

        let cam = &parsed["nodes"][0];
        assert!(cam.get("send_stdout_as").is_none(), "{out}");
        assert!(cam.get("send_logs_as").is_none(), "{out}");
        // The recorded messages of those outputs are replayed, so the outputs
        // themselves stay declared for downstream inputs.
        let outputs: Vec<_> = cam["outputs"]
            .as_sequence()
            .unwrap()
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert_eq!(outputs, ["image", "text", "logs"]);
        // A node that is not replayed keeps its own setting.
        assert_eq!(parsed["nodes"][1]["send_stdout_as"].as_str(), Some("text"));
    }

    #[test]
    fn replay_replacement_strips_fields_exclusive_with_path() {
        let out = replaced_with_replay(
            concat!(
                "nodes:\n",
                "- id: detector\n",
                "  hub: dora-yolo@^0.5\n",
                "  inputs:\n",
                "    image: camera/image\n",
                "  input_types:\n",
                "    image: std/media/v1/Image\n",
                "  outputs:\n",
                "    - bbox\n",
                "- id: bridge\n",
                "  ros2:\n",
                "    topic: /chatter\n",
                "    message_type: std_msgs/String\n",
                "  outputs:\n",
                "    - chatter\n",
                "- id: downloaded\n",
                "  path: https://example.com/node\n",
                "  path_sha256: 0000000000000000000000000000000000000000000000000000000000000000\n",
                "  outputs:\n",
                "    - data\n",
                "- id: from-module\n",
                "  path: modules/tool\n",
                "  path_fallback: tool\n",
                "  outputs:\n",
                "    - data\n",
            ),
            &["detector", "bridge", "downloaded", "from-module"],
        );
        let descriptor: dora_message::descriptor::Descriptor =
            serde_yaml::from_str(&out).expect("rewritten descriptor must deserialize");
        for node in &descriptor.nodes {
            assert!(node.hub.is_none(), "`{}` kept `hub`", node.id);
            assert!(node.ros2.is_none(), "`{}` kept `ros2`", node.id);
            assert!(
                node.path_sha256.is_none(),
                "`{}` kept `path_sha256`",
                node.id
            );
            assert!(
                node.path_fallback.is_none(),
                "`{}` kept `path_fallback`",
                node.id
            );
            assert!(
                node.input_types.is_empty(),
                "`{}` kept `input_types`",
                node.id
            );
            assert_eq!(node.path.as_deref(), Some("/tmp/dora-replay-node"));
            dora_core::descriptor::NodeExt::kind(node)
                .unwrap_or_else(|err| panic!("`{}` is not a valid node: {err}", node.id));
        }
        assert_eq!(descriptor.nodes[0].outputs.len(), 1);
        assert_eq!(descriptor.nodes[1].outputs.len(), 1);
    }

    #[test]
    fn string_input_from_replayed_node_gets_count_size_and_backpressure() {
        let out = run_rewrite(
            "nodes:\n- id: sink\n  inputs:\n    message: source/status\n",
            &["source"],
            &[("source", "status", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        let input = &parsed["nodes"][0]["inputs"]["message"];
        assert_eq!(input["source"].as_str(), Some("source/status"));
        assert_eq!(input["queue_size"].as_u64(), Some(100));
        assert_eq!(input["queue_policy"].as_str(), Some("backpressure"));
    }

    /// An explicitly sized input keeps its sizing and policy — and is
    /// reported as lossy, because nothing holds the replay node for an input
    /// without `backpressure` (#3397).
    #[test]
    fn explicit_queue_size_is_left_untouched_and_reported() {
        let (out, sizing) = run_rewrite_counted(
            "nodes:\n- id: sink\n  inputs:\n    message:\n      source: source/status\n      queue_size: 1\n    live: other/x\n",
            &["source"],
            &[("source", "status", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        let input = &parsed["nodes"][0]["inputs"]["message"];
        assert_eq!(input["queue_size"].as_u64(), Some(1));
        assert!(input.get("queue_policy").is_none());
        assert_eq!(
            sizing,
            ReplayInputSizing {
                backpressure_inputs: 0,
                lossy: vec!["sink/message".to_string()],
            },
            "only the replayed-sourced input is reported; the live one is not"
        );
    }

    /// An explicitly sized input that also asks for `backpressure` is on the
    /// daemon path already, so there is nothing to warn about.
    #[test]
    fn explicit_queue_size_with_backpressure_is_not_reported() {
        let (_, sizing) = run_rewrite_counted(
            "nodes:\n- id: sink\n  inputs:\n    message:\n      source: source/status\n      queue_size: 5\n      queue_policy: backpressure\n",
            &["source"],
            &[("source", "status", 100)],
        );
        assert_eq!(
            sizing,
            ReplayInputSizing {
                backpressure_inputs: 1,
                lossy: Vec::new(),
            },
            "it still counts as a daemon-path pin"
        );
    }

    /// An explicit `drop_oldest` is kept (sized to the recording all the
    /// same) and reported as lossy, like an explicitly sized input.
    #[test]
    fn explicit_queue_policy_is_preserved_and_reported() {
        let (out, sizing) = run_rewrite_counted(
            "nodes:\n- id: sink\n  inputs:\n    message:\n      source: source/status\n      queue_policy: drop_oldest\n",
            &["source"],
            &[("source", "status", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        let input = &parsed["nodes"][0]["inputs"]["message"];
        assert_eq!(input["queue_size"].as_u64(), Some(100));
        assert_eq!(input["queue_policy"].as_str(), Some("drop_oldest"));
        assert_eq!(sizing.lossy, vec!["sink/message".to_string()]);
    }

    #[test]
    fn backpressure_input_count_drives_the_daemon_path_warning() {
        // Two replayed-sourced inputs get `backpressure` (each pins its
        // producer's output to the daemon path), so the reported count is 2 —
        // the signal the replay command uses to warn about the #3448 demotion.
        let (_out, sizing) = run_rewrite_counted(
            concat!(
                "nodes:\n",
                "- id: sink\n",
                "  inputs:\n",
                "    a: source/a\n",
                "    b: source/b\n",
            ),
            &["source"],
            &[("source", "a", 100), ("source", "b", 50)],
        );
        assert_eq!(sizing.backpressure_inputs, 2);

        // A replayed input the user pinned to `drop_oldest` is NOT counted:
        // that edge keeps the direct path, so no daemon-path demotion.
        let (_out, sizing) = run_rewrite_counted(
            "nodes:\n- id: sink\n  inputs:\n    message:\n      source: source/status\n      queue_policy: drop_oldest\n",
            &["source"],
            &[("source", "status", 100)],
        );
        assert_eq!(sizing.backpressure_inputs, 0);

        // Nothing sourced from a replayed node -> nothing pinned, nothing to warn about.
        let (_out, sizing) = run_rewrite_counted(
            "nodes:\n- id: sink\n  inputs:\n    tick: dora/timer/millis/10\n    live: other/data\n",
            &["source"],
            &[("source", "status", 100)],
        );
        assert_eq!(sizing.backpressure_inputs, 0);
    }

    #[test]
    fn operator_inputs_are_rewritten() {
        let out = run_rewrite(
            concat!(
                "nodes:\n",
                "- id: runtime-node\n",
                "  operators:\n",
                "  - id: op\n",
                "    inputs:\n",
                "      image: source/status\n",
                "- id: single-op\n",
                "  operator:\n",
                "    inputs:\n",
                "      image: source/status\n",
            ),
            &["source"],
            &[("source", "status", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        for input in [
            &parsed["nodes"][0]["operators"][0]["inputs"]["image"],
            &parsed["nodes"][1]["operator"]["inputs"]["image"],
        ] {
            assert_eq!(input["queue_size"].as_u64(), Some(100));
            assert_eq!(input["queue_policy"].as_str(), Some("backpressure"));
        }
    }

    #[test]
    fn small_recordings_keep_at_least_the_default_queue_size() {
        let out = run_rewrite(
            "nodes:\n- id: sink\n  inputs:\n    message: source/status\n",
            &["source"],
            &[("source", "status", 3)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        assert_eq!(
            parsed["nodes"][0]["inputs"]["message"]["queue_size"].as_u64(),
            Some(dora_message::config::DEFAULT_QUEUE_SIZE as u64)
        );
    }

    #[test]
    fn timer_and_live_inputs_are_untouched() {
        let out = run_rewrite(
            "nodes:\n- id: sink\n  inputs:\n    tick: dora/timer/millis/10\n    live: other/data\n",
            &["source"],
            &[("source", "status", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        assert_eq!(
            parsed["nodes"][0]["inputs"]["tick"].as_str(),
            Some("dora/timer/millis/10")
        );
        assert_eq!(
            parsed["nodes"][0]["inputs"]["live"].as_str(),
            Some("other/data")
        );
    }

    #[test]
    fn replayed_nodes_themselves_are_skipped() {
        let out = run_rewrite(
            "nodes:\n- id: source\n  inputs:\n    feedback: other/data\n",
            &["source", "other"],
            &[("other", "data", 100)],
        );
        let parsed: serde_yaml::Value = serde_yaml::from_str(&out).unwrap();
        assert_eq!(
            parsed["nodes"][0]["inputs"]["feedback"].as_str(),
            Some("other/data")
        );
    }

    /// `record --proxy` and `replay` must agree on the output id.
    ///
    /// The daemon reports a single-`operator:` node's `image` as `op/image`.
    /// If the recording stores that wire id verbatim, replay declares
    /// `outputs: [image]` and then calls `send_output("op/image", ..)`;
    /// `validate_output` rejects it, `send_output` still returns `Ok(())`, and
    /// every message is silently dropped. Pin that the id the proxy path stores
    /// is one the replacement node actually declares (dora-rs/dora#2893).
    #[test]
    fn proxy_recorded_output_id_is_declared_by_the_replay_node() {
        const YAML: &str = "\
nodes:
  - id: single
    operator:
      python: single.py
      outputs:
        - image
  - id: runtime
    operators:
      - id: op
        python: runtime.py
        outputs:
          - status
";
        let typed: dora_core::descriptor::Descriptor =
            serde_yaml::from_str(YAML).expect("parse typed descriptor");
        let untyped: serde_yaml::Value = serde_yaml::from_str(YAML).expect("parse untyped");
        let untyped_nodes = untyped["nodes"].as_sequence().expect("nodes array");

        // (node id, id the daemon reports on the wire)
        for (node_id, wire) in [("single", "op/image"), ("runtime", "op/status")] {
            let typed_node = typed
                .nodes
                .iter()
                .find(|n| n.id.to_string() == node_id)
                .expect("node in fixture");
            let untyped_node = untyped_nodes
                .iter()
                .find(|n| n["id"].as_str() == Some(node_id))
                .expect("node in fixture");

            let stored = crate::command::topic::selector::public_topic_output_id(
                typed_node,
                &wire.to_string().into(),
            );
            let declared: Vec<String> = replay_node_outputs(untyped_node)
                .as_sequence()
                .expect("outputs sequence")
                .iter()
                .map(|v| v.as_str().expect("output id").to_string())
                .collect();

            assert!(
                declared
                    .iter()
                    .any(|d| d.as_str() == AsRef::<str>::as_ref(&stored)),
                "`{node_id}`: recorded `{stored}` (from wire `{wire}`) is not in the \
                 replay node's declared outputs {declared:?}",
            );
        }
    }

    #[test]
    fn restore_live_node_configs_applies_only_to_non_replaced_nodes() {
        let mut recorded: serde_yaml::Value = serde_yaml::from_str(
            "nodes:\n  - id: sensor\n    path: ./sensor\n    outputs: [frame]\n  - id: processor\n    path: ./proc\n    inputs: { frame: sensor/frame }\n",
        )
        .unwrap();
        let original: serde_yaml::Value = serde_yaml::from_str(
            "nodes:\n  - id: sensor\n    path: ./sensor\n    config:\n      token: sensor-secret\n  - id: processor\n    path: ./proc\n    config:\n      threshold: 0.75\n      timeout_s: .inf\n",
        )
        .unwrap();

        let nodes_to_replace = BTreeSet::from(["sensor".to_string()]);
        let nodes = recorded["nodes"].as_sequence_mut().unwrap();
        replace_recorded_nodes_with_replay(
            nodes,
            &nodes_to_replace,
            Path::new("dora-replay-node"),
            Path::new("rec.drec"),
            1.0,
            false,
        );
        restore_live_node_configs(nodes, &nodes_to_replace, &original);

        assert!(
            nodes[0].get("config").is_none(),
            "replaced sensor replay node must not get original config"
        );
        assert_eq!(nodes[1]["config"]["threshold"].as_f64(), Some(0.75));
        assert!(
            nodes[1]["config"]["timeout_s"]
                .as_f64()
                .is_some_and(|v| v.is_infinite() && v.is_sign_positive())
        );
    }
}
