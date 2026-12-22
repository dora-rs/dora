use std::{
    collections::{BTreeMap, HashMap},
    io::Write,
    path::{Path, PathBuf},
    time::{Instant, SystemTime},
};

use base64::prelude::{BASE64_STANDARD, Engine as _};
use clap::Args;
use dora_core::descriptor::{Descriptor, DescriptorExt, Node, without_path_fallback};
use dora_message::{
    common::Timestamped,
    coordinator_to_cli::DataflowIdAndName,
    daemon_to_daemon::InterDaemonEvent,
    id::{DataId, NodeId},
    metadata::strip_internal_parameters,
};
use dora_recording::{RecordEntry, RecordingHeader, RecordingWriter};
use eyre::{Context, bail};

use crate::command::{Executable, Run, default_tracing, topic::selector::public_topic_output_id};

/// Wall-clock nanoseconds since the Unix epoch, falling back to `0` when the
/// clock is set before 1970 (e.g. an embedded target booting with an unset RTC
/// before NTP sync) rather than panicking. Only the header's `start_nanos`
/// uses it; entry offsets are measured on the monotonic clock instead.
fn epoch_nanos() -> u64 {
    SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64
}

/// Per-topic queue depth for the injected record node, unless `--queue-size`
/// overrides it.
///
/// Ten times dora's real-time `DEFAULT_QUEUE_SIZE`, because the recorder's work
/// is disk I/O: a producer burst or a stalled write makes it fall behind for a
/// moment, and a 100-deep queue turns that moment into buffered slack instead of
/// lost messages. That depth matches the record node's own flush cadence
/// (`FLUSH_EVERY_N_RECORDS` 100, `FLUSH_INTERVAL` 1 s) — about one flush window
/// of slack per topic, enough to ride out the stalled write that the flush
/// itself can cause.
///
/// Deeper is not strictly better — a buffered zero-copy message pins its
/// shared-memory region, so an over-deep queue pushes the producer onto the
/// heap-copy path for all its consumers. See [`build_record_inputs`] for why
/// this is a depth and not a `queue_policy`.
const DEFAULT_RECORD_QUEUE_SIZE: u64 = 100;

/// Record dataflow messages to a file for offline replay.
///
/// Injects a record node into the dataflow that captures all (or filtered)
/// topic data and writes it to a `.drec` recording file.
///
/// Examples:
///
///   Record all topics:
///     dora record dataflow.yml
///
///   Record specific topics:
///     dora record dataflow.yml --topics sensor/image,lidar/points
///
///   Specify output file:
///     dora record dataflow.yml -o capture.drec
///
///   Just generate the modified YAML:
///     dora record dataflow.yml --output-yaml modified.yml
///
///   Stream data through coordinator WS (for diskless targets):
///     dora record dataflow.yml --proxy
#[derive(Debug, Args)]
#[clap(verbatim_doc_comment)]
pub struct Record {
    /// Path to the dataflow descriptor YAML file
    #[clap(value_name = "DATAFLOW_YAML")]
    file: String,

    /// Output recording file (default: recording_{timestamp}.drec)
    #[clap(short, long, value_name = "PATH")]
    output: Option<String>,

    /// Topics to record (comma-separated node/output, default: all outputs)
    #[clap(long, value_name = "TOPICS", value_delimiter = ',')]
    topics: Vec<String>,

    /// Just generate modified YAML, don't run
    #[clap(long, value_name = "PATH")]
    output_yaml: Option<String>,

    /// Per-topic queue depth for the injected record node.
    ///
    /// How much slack each recorded topic gets before the oldest messages are
    /// dropped. Raise it to ride out longer write stalls; peak memory is about
    /// `queue_size x payload size` per topic. Dropped messages are reported
    /// when the run ends. See the `dora record` section of docs/cli.md before
    /// raising it for large frames.
    ///
    /// Not available with `--proxy`, which records over the WebSocket rather
    /// than injecting a node.
    #[clap(
        long,
        value_name = "N",
        default_value_t = DEFAULT_RECORD_QUEUE_SIZE,
        value_parser = clap::value_parser!(u64).range(1..),
        conflicts_with = "proxy",
    )]
    queue_size: u64,

    /// Stream data through coordinator WebSocket instead of recording on target.
    /// Useful when the target machine has no local disk.
    #[clap(long)]
    proxy: bool,

    /// Name of the running dataflow to record (matches `dora start --name`).
    ///
    /// Only used in `--proxy` mode. When omitted, dora auto-selects if a
    /// single dataflow is running and prompts otherwise.
    #[clap(long, value_name = "NAME")]
    name: Option<String>,

    #[clap(flatten)]
    coordinator: crate::common::CoordinatorOptions,
}

impl Executable for Record {
    fn execute(self) -> eyre::Result<()> {
        if self.proxy {
            // Proxy mode handles recording directly without delegating to Run,
            // so it needs its own tracing subscriber.
            default_tracing()?;
            run_record_proxy(self)
        } else {
            // Run::execute() sets up its own tracing subscriber.
            run_record(self)
        }
    }
}

/// Parse the `(node, output)` pairs discovered by the untyped YAML walk into
/// typed ids for the WS topic subscription.
///
/// The walk accepts any string, so both ids go through the fallible
/// `parse` -- `DataId`'s `From<String>` panics on an invalid id.
fn parse_ws_topics(topics: &[(String, String)]) -> eyre::Result<Vec<(NodeId, DataId)>> {
    topics
        .iter()
        .map(|(n, o)| {
            Ok((
                n.parse::<NodeId>()
                    .map_err(|e| eyre::eyre!("invalid node ID in topic: {e}"))?,
                o.parse::<DataId>()
                    .map_err(|e| eyre::eyre!("invalid output ID in topic: {e}"))?,
            ))
        })
        .collect()
}

/// The dataflow in `yaml_bytes` with its `module:` nodes expanded, or `None`
/// when it has none.
///
/// A module node declares no `outputs` of its own: its nodes, and their ids
/// (`<module>.<inner>`), exist only after expansion, which is also what the
/// daemon runs. Discovering outputs on the raw YAML would silently leave every
/// module's traffic out of the recording.
fn expand_modules_for_record(
    file: &Path,
    descriptor: &serde_yaml::Value,
    yaml_bytes: &[u8],
) -> eyre::Result<Option<Descriptor>> {
    let has_modules = descriptor
        .get("nodes")
        .and_then(|v| v.as_sequence())
        .is_some_and(|nodes| {
            nodes
                .iter()
                .any(|n| n.get("module").is_some_and(|m| !m.is_null()))
        });
    if !has_modules {
        return Ok(None);
    }
    Descriptor::parse(yaml_bytes.to_vec())?
        .expand(crate::common::working_dir_or_parent(None, file))
        .context("failed to expand modules")
        .map(Some)
}

/// Discover all `(node_id, output_id)` pairs from a parsed descriptor YAML.
fn discover_descriptor_outputs(
    descriptor: &serde_yaml::Value,
) -> eyre::Result<Vec<(String, String)>> {
    let nodes = descriptor
        .get("nodes")
        .and_then(|v| v.as_sequence())
        .ok_or_else(|| eyre::eyre!("descriptor has no nodes array"))?;

    let mut outputs = Vec::new();
    for node in nodes {
        let node_id = node.get("id").and_then(|v| v.as_str()).unwrap_or_default();
        extend_outputs(&mut outputs, node_id, node.get("outputs"));
        extend_outputs(
            &mut outputs,
            node_id,
            node.get("operator").and_then(|v| v.get("outputs")),
        );
        if let Some(operators) = node.get("operators").and_then(|v| v.as_sequence()) {
            for operator in operators {
                let Some(operator_id) = operator.get("id").and_then(|v| v.as_str()) else {
                    continue;
                };
                extend_prefixed_outputs(
                    &mut outputs,
                    node_id,
                    operator_id,
                    operator.get("outputs"),
                );
            }
        }
    }

    if outputs.is_empty() {
        bail!(
            "no outputs found in descriptor\n\n  \
             hint: ensure nodes in the dataflow declare `outputs` in their YAML definition"
        );
    }
    Ok(outputs)
}

fn extend_outputs(
    outputs: &mut Vec<(String, String)>,
    node_id: &str,
    value: Option<&serde_yaml::Value>,
) {
    if let Some(node_outputs) = value.and_then(|v| v.as_sequence()) {
        for output in node_outputs {
            if let Some(output_id) = output.as_str() {
                outputs.push((node_id.to_string(), output_id.to_string()));
            }
        }
    }
}

fn extend_prefixed_outputs(
    outputs: &mut Vec<(String, String)>,
    node_id: &str,
    prefix: &str,
    value: Option<&serde_yaml::Value>,
) {
    if let Some(node_outputs) = value.and_then(|v| v.as_sequence()) {
        for output in node_outputs {
            if let Some(output_id) = output.as_str() {
                outputs.push((node_id.to_string(), format!("{prefix}/{output_id}")));
            }
        }
    }
}

/// Build the record node's `{ input_id: topic }` map from the selected
/// `(topic, input_id)` pairs.
///
/// Input ids can't contain `/`, so each `node/output` topic is re-encoded as
/// `node___output`. That encoding is not injective: node `x` with output
/// `y___z` and node `x___y` with output `z` both encode to `x___y___z`.
/// Collecting straight into a map keyed by input id would let the second entry
/// silently overwrite the first, dropping one topic from the recording with no
/// error. Detect the collision and fail loudly instead.
fn build_input_id_map<'a>(
    topics: impl IntoIterator<Item = (&'a str, &'a str)>,
) -> eyre::Result<BTreeMap<&'a str, &'a str>> {
    let mut map: BTreeMap<&str, &str> = BTreeMap::new();
    for (topic, input_id) in topics {
        if let Some(existing) = map.insert(input_id, topic) {
            bail!(
                "record: topics `{existing}` and `{topic}` both map to the record-node \
                 input id `{input_id}`; the `/` -> `___` encoding cannot tell them apart. \
                 Rename one of the colliding node/output ids, or select only one with --topics."
            );
        }
    }
    Ok(map)
}

/// Build the `inputs:` mapping for the injected `__dora_record__` node from the
/// collision-validated `input_id -> node/output` map.
///
/// Each topic becomes a mapping (`source` + `queue_size`) rather than a bare
/// `node/output` string. A bare string takes dora's real-time defaults — a
/// 10-deep queue with `drop_oldest` — which is wrong for a node whose work is
/// disk I/O: any burst or stalled write evicts the oldest events *before the
/// writer sees them*, and the `.drec` ends up short with nothing in it to say so
/// (#3282).
///
/// **No `queue_policy` is emitted, deliberately.** Setting `backpressure` is the
/// obvious-looking fix and the wrong one:
///
/// - It is not flow control. `QueuePolicy::effective_cap` makes it
///   `max(10 x queue_size, 100)` and the scheduler then drops at that cap
///   anyway, with an ERROR log. Nothing throttles the producer.
/// - It changes the dataflow being recorded. `output_routing::input_is_backpressure`
///   pins the *producer's entire output* to the daemon path, so **every**
///   consumer of that output — not just the recorder — leaves the zero-copy
///   direct-zenoh path, and the 64 MiB daemon message limit starts applying. A
///   recorder that silently re-routes the traffic it observes is measuring
///   something other than the system under test.
///
/// That is also why the symmetry with `replay::raise_input_queue_sizes` (#2144),
/// which *does* set `backpressure`, does not carry over: a replay dataflow is
/// synthetic, so there is no live transport to perturb. `record` attaches to a
/// running one.
///
/// And before reaching for a deeper fix — making the ingress send block rather
/// than `try_send` — note that it buys nothing. The producer declares its direct
/// zenoh publisher with `CongestionControl::Drop` (see `DoraNode`'s publisher
/// setup), per-output at declare time and shared by every subscriber, precisely
/// so a stalled consumer cannot back-pressure it. Blocking on the receive side
/// would just move the loss upstream into zenoh's egress, where it is *less*
/// visible. Genuine losslessness would need `CongestionControl::Block` on the
/// producer, which stalls the producing node for all its consumers: the same
/// objection as `backpressure`, one layer up. There is no lossless path
/// available to an observer that does not perturb the observed dataflow, which
/// is why this fixes the depth and reports the residue instead of promising
/// zero loss.
///
/// Keyed off `topic_map` rather than the `topic -> input_id` map so this cannot
/// reintroduce the collision `build_input_id_map` rejects (#3444): both
/// structures stay derived from the one validated map.
fn build_record_inputs(topic_map: &BTreeMap<&str, &str>, queue_size: u64) -> serde_yaml::Mapping {
    let mut inputs = serde_yaml::Mapping::new();
    for (input_id, topic) in topic_map {
        let mut input = serde_yaml::Mapping::new();
        input.insert(
            serde_yaml::Value::String("source".to_owned()),
            serde_yaml::Value::String((*topic).to_owned()),
        );
        input.insert(
            serde_yaml::Value::String("queue_size".to_owned()),
            serde_yaml::Value::Number(queue_size.into()),
        );
        inputs.insert(
            serde_yaml::Value::String((*input_id).to_owned()),
            serde_yaml::Value::Mapping(input),
        );
    }
    inputs
}

/// The record node's `env:` entries that carry the original descriptor.
///
/// Every `env:` value goes through `$VAR` expansion each time the
/// descriptor is parsed (by the CLI, then again by the daemon), so the raw
/// YAML must not travel as one: a `$NAME` anywhere in it, even in a
/// comment, failed `dora record` when unset, and was substituted otherwise,
/// writing e.g. the value of an `${API_TOKEN}` reference into the
/// recording's header. [`dora_recording::DESCRIPTOR_ENV`] carries it
/// compressed and base64-encoded instead.
///
/// With `legacy`, the raw [`dora_recording::LEGACY_DESCRIPTOR_ENV`] is set as
/// well when expansion cannot touch it (valid UTF-8 without `$`), because
/// `dora record` reuses whatever `dora-record-node` it finds, and one from
/// before the encoded variable reads only the raw one.
fn descriptor_env(yaml: &[u8], legacy: bool) -> eyre::Result<Vec<(String, String)>> {
    let mut deflate = flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::best());
    deflate
        .write_all(yaml)
        .and_then(|()| deflate.try_finish())
        .wrap_err("failed to compress the descriptor")?;
    let encoded = BASE64_STANDARD.encode(deflate.get_ref());
    let mut env = vec![(dora_recording::DESCRIPTOR_ENV.to_string(), encoded)];
    if legacy
        && let Ok(text) = std::str::from_utf8(yaml)
        && !text.contains('$')
    {
        env.push((
            dora_recording::LEGACY_DESCRIPTOR_ENV.to_string(),
            text.to_string(),
        ));
    }
    Ok(env)
}

/// Linux's `MAX_ARG_STRLEN`: the longest single `NAME=value` env entry.
///
/// The daemon hands every node the submitted descriptor, this record node's
/// `env:` included, in one `DORA_NODE_CONFIG` entry. It strips every node's
/// `config:` from that shared copy and adds only the node's own config, inputs
/// and outputs (see [`node_config_len`]), so that sum must stay below it.
const MAX_ENV_ENTRY_LEN: usize = 128 * 1024;
/// Room left in `DORA_NODE_CONFIG` for the node config's other fields before
/// the raw legacy copy is dropped to make space.
const NODE_CONFIG_HEADROOM: usize = 16 * 1024;

/// Strip per-node `config:` blocks from `descriptor` before encoding it into
/// `__dora_record__`'s environment variables (`DORA_RECORD_DESCRIPTOR*`).
///
/// The daemon embeds every node's `env:` in the shared descriptor inside
/// `DORA_NODE_CONFIG`, so leaving `config:` inside the record env would leak
/// every node's secrets to every sibling node and eat into `NODE_CONFIG_HEADROOM`.
fn yaml_without_node_configs(
    descriptor: &serde_yaml::Value,
    raw_yaml: &[u8],
) -> eyre::Result<Vec<u8>> {
    let mut stripped = descriptor.clone();
    let mut removed_any = false;
    if let Some(nodes) = stripped.get_mut("nodes").and_then(|v| v.as_sequence_mut()) {
        for node in nodes {
            if let Some(map) = node.as_mapping_mut()
                && map
                    .remove(serde_yaml::Value::String("config".to_string()))
                    .is_some()
            {
                removed_any = true;
            }
        }
    }
    if !removed_any {
        return Ok(raw_yaml.to_vec());
    }
    serde_yaml::to_string(&stripped)
        .map(String::into_bytes)
        .wrap_err("failed to serialize descriptor without node configs for recording")
}

/// The size of the largest `DORA_NODE_CONFIG` the daemon builds for
/// `descriptor`, without its fields of a small, fixed size (see
/// [`NODE_CONFIG_HEADROOM`]).
///
/// Every node gets the descriptor with all `config:` blocks removed, as
/// `dataflow_descriptor`, and on top of it:
/// - its own config, as YAML text in the string `user_config`,
/// - its inputs and outputs, as `run_config`. The record node has one input per
///   recorded topic, so this can reach tens of KiB.
/// - an entry per output in `output_routing`.
///
/// All are measured inside their field, because nesting them indents every
/// line.
///
/// 0 if a node of `descriptor` is invalid: running it reports the error.
fn node_config_len(descriptor: &Descriptor) -> eyre::Result<usize> {
    let field_len = |name: &str, value: serde_yaml::Value| -> eyre::Result<usize> {
        let field = serde_yaml::Mapping::from_iter([(name.into(), value)]);
        let yaml = serde_yaml::to_string(&field)
            .wrap_err_with(|| format!("failed to serialize `{name}` for recording"))?;
        Ok(yaml.len())
    };

    let Ok(resolved) = descriptor.resolve_aliases_and_set_defaults() else {
        return Ok(0);
    };
    let node_io = dora_daemon::single_daemon_node_io(&resolved);

    let mut shared = without_path_fallback(descriptor);
    let mut largest_node = 0;
    for node in &mut shared.nodes {
        let mut node_len = 0;
        if let Some(config) = node.config.take() {
            let text = config
                .to_yaml_text()
                .wrap_err("failed to serialize a node `config:` for recording")?;
            node_len += field_len("user_config", text.into())?;
        }
        if let Some((run_config, output_routing)) = node_io.get(&node.id) {
            node_len += field_len("run_config", serde_yaml::to_value(run_config)?)?;
            node_len += field_len("output_routing", serde_yaml::to_value(output_routing)?)?;
        }
        largest_node = largest_node.max(node_len);
    }
    let shared = serde_yaml::to_value(&shared)
        .wrap_err("failed to serialize the dataflow descriptor for recording")?;
    Ok(field_len("dataflow_descriptor", shared)? + largest_node)
}

/// The descriptor the daemon gets when `modified`, which ends with the record
/// node, is submitted: typed, so with every default field written out, and with
/// the nodes of `expanded` in place of `module:` nodes.
///
/// `None` if `modified` does not parse here, e.g. because it uses a `$VAR` that
/// is only set where the dataflow will run.
fn descriptor_for_daemon(
    modified: &serde_yaml::Value,
    expanded: Option<&Descriptor>,
) -> Option<Descriptor> {
    let mut descriptor: Descriptor = serde_yaml::from_value(modified.clone()).ok()?;
    if let Some(expanded) = expanded {
        let record_node = descriptor.nodes.pop()?;
        descriptor.nodes = expanded.nodes.clone();
        descriptor.nodes.push(record_node);
    }
    Some(descriptor)
}

/// `descriptor` with `record_node` appended, as YAML, with the
/// descriptor's env entries for the record node (see [`descriptor_env`]).
///
/// The raw legacy copy is left out when it would push a node's
/// `DORA_NODE_CONFIG` near [`MAX_ENV_ENTRY_LEN`]. On Linux, a node config over
/// that limit is refused, since that node's spawn would otherwise fail with a
/// bare `E2BIG`. A descriptor that does not parse here is not measured:
/// running it reports the parse error.
///
/// `expanded` is `descriptor` with its modules expanded, if it has any.
fn descriptor_with_record_node(
    descriptor: serde_yaml::Value,
    expanded: Option<&Descriptor>,
    record_node: serde_yaml::Mapping,
    yaml: &[u8],
) -> eyre::Result<String> {
    let record_env_yaml = yaml_without_node_configs(&descriptor, yaml)?;
    let build = |legacy: bool| -> eyre::Result<serde_yaml::Value> {
        let mut record_node = record_node.clone();
        let env = record_node
            .entry(serde_yaml::Value::String("env".to_string()))
            .or_insert_with(|| serde_yaml::Value::Mapping(Default::default()))
            .as_mapping_mut()
            .ok_or_else(|| eyre::eyre!("record node `env` is not a mapping"))?;
        for (key, value) in descriptor_env(&record_env_yaml, legacy)? {
            env.insert(
                serde_yaml::Value::String(key),
                serde_yaml::Value::String(value),
            );
        }
        let mut descriptor = descriptor.clone();
        descriptor
            .get_mut("nodes")
            .and_then(|v| v.as_sequence_mut())
            .ok_or_else(|| eyre::eyre!("descriptor has no nodes array"))?
            .push(serde_yaml::Value::Mapping(record_node));
        Ok(descriptor)
    };
    let mut modified = build(true)?;
    let sent_len = |modified: &serde_yaml::Value| {
        descriptor_for_daemon(modified, expanded).map_or(Ok(0), |d| node_config_len(&d))
    };
    let mut node_config = sent_len(&modified)?;
    if node_config + NODE_CONFIG_HEADROOM > MAX_ENV_ENTRY_LEN {
        modified = build(false)?;
        node_config = sent_len(&modified)?;
    }
    if cfg!(target_os = "linux") && node_config > MAX_ENV_ENTRY_LEN {
        eyre::bail!(
            "the dataflow is too large for `dora record`: with the record node \
             added, a node's config from the daemon is at least {node_config} \
             bytes (the descriptor without `config:` blocks, plus the node's \
             own `config:`, inputs and outputs), and it goes to the node in one \
             environment variable, which Linux limits to {MAX_ENV_ENTRY_LEN} bytes",
        );
    }
    serde_yaml::to_string(&modified).wrap_err("failed to serialize modified descriptor")
}

fn run_record(args: Record) -> eyre::Result<()> {
    let yaml_bytes =
        std::fs::read(&args.file).wrap_err_with(|| format!("failed to read {}", args.file))?;
    let descriptor: serde_yaml::Value =
        serde_yaml::from_slice(&yaml_bytes).wrap_err("failed to parse descriptor YAML")?;

    let expanded = expand_modules_for_record(Path::new(&args.file), &descriptor, &yaml_bytes)?;
    let expanded_value = expanded
        .as_ref()
        .map(|d| serde_yaml::to_value(d).context("failed to serialize expanded dataflow"))
        .transpose()?;
    let all_outputs = discover_descriptor_outputs(expanded_value.as_ref().unwrap_or(&descriptor))?;
    let mut all_topics: BTreeMap<String, String> = BTreeMap::new();
    for (node_id, output_id) in &all_outputs {
        let topic = format!("{node_id}/{output_id}");
        // input_id on record node: sanitized to avoid / in IDs
        let input_id = format!("{node_id}___{output_id}");
        all_topics.insert(topic, input_id);
    }

    // Filter topics if --topics specified
    let topics: BTreeMap<String, String> = if args.topics.is_empty() {
        all_topics
    } else {
        let mut filtered = BTreeMap::new();
        for requested in &args.topics {
            match all_topics.get(requested) {
                Some(input_id) => {
                    filtered.insert(requested.clone(), input_id.clone());
                }
                None => bail!(
                    "topic `{requested}` not found in descriptor. Available: {}",
                    all_topics.keys().cloned().collect::<Vec<_>>().join(", ")
                ),
            }
        }
        filtered
    };

    let output_file = match &args.output {
        Some(p) => p.clone(),
        None => {
            let ts = chrono::Local::now().format("%Y%m%d_%H%M%S");
            format!("recording_{ts}.drec")
        }
    };
    let cwd = std::env::current_dir().wrap_err("failed to get current directory")?;
    let output_path = dunce::canonicalize(&cwd).unwrap_or(cwd).join(&output_file);

    // Build topic map JSON: { "input_id": "node/output" }
    //
    // Validate the input-id encoding *before* `find_record_node_binary` below,
    // which can trigger a multi-minute `cargo build`/`cargo install`: a
    // colliding topic set must fail fast, not after that build completes.
    let topic_map = build_input_id_map(topics.iter().map(|(t, i)| (t.as_str(), i.as_str())))?;
    let topics_json =
        serde_json::to_string(&topic_map).wrap_err("failed to serialize topic map")?;

    // Build the record node's YAML inputs from the validated map, so this
    // second `input_id`-keyed structure cannot reintroduce a collision
    // independently of `topic_map` (it would otherwise silently overwrite).
    let inputs_mapping = build_record_inputs(&topic_map, args.queue_size);

    // Find record node binary
    let record_node_bin = find_record_node_binary()?;

    // Build env vars
    let mut env_mapping = serde_yaml::Mapping::new();
    env_mapping.insert(
        serde_yaml::Value::String("DORA_RECORD_FILE".to_string()),
        serde_yaml::Value::String(output_path.to_string_lossy().to_string()),
    );
    env_mapping.insert(
        serde_yaml::Value::String("DORA_RECORD_TOPICS".to_string()),
        serde_yaml::Value::String(topics_json),
    );

    // Build the record node YAML entry
    let mut record_node = serde_yaml::Mapping::new();
    record_node.insert(
        serde_yaml::Value::String("id".to_string()),
        serde_yaml::Value::String("__dora_record__".to_string()),
    );
    record_node.insert(
        serde_yaml::Value::String("path".to_string()),
        serde_yaml::Value::String(record_node_bin.to_string_lossy().to_string()),
    );
    record_node.insert(
        serde_yaml::Value::String("inputs".to_string()),
        serde_yaml::Value::Mapping(inputs_mapping),
    );
    record_node.insert(
        serde_yaml::Value::String("env".to_string()),
        serde_yaml::Value::Mapping(env_mapping),
    );

    let has_node_configs = descriptor
        .get("nodes")
        .and_then(|v| v.as_sequence())
        .is_some_and(|nodes| {
            nodes.iter().any(|n| {
                n.as_mapping().is_some_and(|m| {
                    m.contains_key(serde_yaml::Value::String("config".to_string()))
                })
            })
        });
    if has_node_configs {
        eprintln!(
            "warning: per-node `config:` blocks are omitted from the `.drec` recording \
             descriptor to avoid storing secrets; pass `--config-from <dataflow.yml>` \
             to `dora replay` to restore them on live nodes"
        );
    }

    let modified_yaml =
        descriptor_with_record_node(descriptor, expanded.as_ref(), record_node, &yaml_bytes)?;

    // If --output-yaml, just write and exit
    if let Some(yaml_output_path) = args.output_yaml {
        std::fs::write(&yaml_output_path, &modified_yaml)
            .wrap_err_with(|| format!("failed to write {yaml_output_path}"))?;
        eprintln!("Modified descriptor written to {yaml_output_path}");
        return Ok(());
    }

    // The descriptor lives in a temp dir but descriptor-relative paths
    // (`build:` cargo, node binaries) must still resolve against the
    // original source dir, so pass it as an explicit `working_dir`
    // override to `Run`.
    let source_dir = PathBuf::from(&args.file)
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("."));
    let (_tmp_dir, run) = Run::for_generated_dataflow(&modified_yaml, source_dir)?;

    eprintln!("Recording {} topics to {output_file}", topics.len());
    eprintln!(
        "Topics: {}",
        format_topics(topics.keys().cloned().collect())
    );
    eprintln!();

    run.execute()
}

/// What a Ctrl-C on the recording loop should do, given whether one was already
/// seen. Split out from the signal handler so the escalation state machine is
/// unit-testable without delivering a real signal (which also exits the process
/// via `process::exit`, and races the handler-installation window).
#[derive(Debug, PartialEq, Eq)]
enum CtrlCAction {
    /// First Ctrl-C: request a graceful stop (finalize the recording).
    RequestStop,
    /// Repeated Ctrl-C: give up and exit immediately, even if a write is wedged.
    ExitImmediately,
}

/// Advance the Ctrl-C escalation state: the first call requests a stop, every
/// later call escalates. Taking `&mut bool` is deliberate — the handler owns
/// the flag across invocations, so dropping the `mut` there would fail to
/// compile rather than silently disabling escalation.
fn record_ctrlc_action(signalled: &mut bool) -> CtrlCAction {
    if *signalled {
        CtrlCAction::ExitImmediately
    } else {
        *signalled = true;
        CtrlCAction::RequestStop
    }
}

fn run_record_proxy(args: Record) -> eyre::Result<()> {
    let yaml_bytes =
        std::fs::read(&args.file).wrap_err_with(|| format!("failed to read {}", args.file))?;

    let descriptor: serde_yaml::Value =
        serde_yaml::from_slice(&yaml_bytes).wrap_err("failed to parse descriptor YAML")?;

    // A second, typed parse, used only to translate wire output ids back to
    // public ones below. Deliberately non-fatal: the untyped walk above is what
    // `--proxy` needs to work, and a descriptor that fails the typed parse
    // should still record -- just without the translation.
    let typed_descriptor: Option<Descriptor> = serde_yaml::from_slice(&yaml_bytes).ok();

    // The nodes that actually run, with any modules expanded, so module
    // outputs are both subscribed to and translated. Non-fatal like the typed
    // parse: without the module files at hand, still record the plain nodes.
    let expanded = expand_modules_for_record(Path::new(&args.file), &descriptor, &yaml_bytes)
        .and_then(|d| d.map(|d| Ok((serde_yaml::to_value(&d)?, d))).transpose());
    let (descriptor, typed_descriptor) = match expanded {
        Ok(Some((yaml, typed))) => (yaml, Some(typed)),
        Ok(None) => (descriptor, typed_descriptor),
        Err(e) => {
            tracing::warn!("recording without module outputs: {e:#}");
            (descriptor, typed_descriptor)
        }
    };

    let all_topics = discover_descriptor_outputs(&descriptor)?;

    // Filter topics if --topics specified
    let topics: Vec<(String, String)> = if args.topics.is_empty() {
        all_topics
    } else {
        let mut filtered = Vec::new();
        for requested in &args.topics {
            let parts: Vec<&str> = requested.splitn(2, '/').collect();
            if parts.len() != 2 {
                bail!("invalid topic format `{requested}`, expected `node/output`");
            }
            let (node, output) = (parts[0].to_string(), parts[1].to_string());
            if !all_topics.iter().any(|(n, o)| n == &node && o == &output) {
                let available: Vec<String> =
                    all_topics.iter().map(|(n, o)| format!("{n}/{o}")).collect();
                bail!(
                    "topic `{requested}` not found in descriptor. Available: {}",
                    available.join(", ")
                );
            }
            filtered.push((node, output));
        }
        filtered
    };

    let output_file = match &args.output {
        Some(p) => p.clone(),
        None => {
            let ts = chrono::Local::now().format("%Y%m%d_%H%M%S");
            format!("recording_{ts}.drec")
        }
    };

    eprintln!("Proxy recording {} topics to {output_file}", topics.len());
    eprintln!(
        "Topics: {}",
        format_topics(topics.iter().map(|(n, o)| format!("{n}/{o}")).collect())
    );
    eprintln!("Waiting for dataflow to start...");

    // Connect to coordinator and wait for the dataflow
    let session = args.coordinator.connect()?;

    // List running dataflows, find the one that matches our descriptor name
    // For proxy mode, the user should have already started the dataflow
    let list_raw = session
        .request(
            &serde_json::to_vec(&dora_message::cli_to_coordinator::ControlRequest::List)
                .wrap_err("failed to serialize List request")?,
        )
        .wrap_err("failed to list dataflows")?;
    let list_reply: dora_message::coordinator_to_cli::ControlRequestReply =
        serde_json::from_slice(&list_raw).wrap_err("failed to parse list reply")?;

    let active_ids = match list_reply {
        dora_message::coordinator_to_cli::ControlRequestReply::DataflowList(list) => {
            list.get_active()
        }
        _ => bail!("unexpected reply to List"),
    };

    if active_ids.is_empty() {
        bail!(
            "no running dataflows found. Start a dataflow first with `dora start`, \
             then use `dora record --proxy` to record it."
        );
    }

    // Narrow the running dataflows down to the one to record.
    let file_stem = PathBuf::from(&args.file)
        .file_stem()
        .and_then(|s| s.to_str())
        .map(str::to_string);
    let dataflow_id = match select_dataflow(active_ids, args.name.as_deref(), file_stem.as_deref())?
    {
        Selection::One(dataflow) => dataflow.uuid,
        Selection::Many(candidates) => {
            let choices: Vec<String> = candidates.iter().map(|d| d.to_string()).collect();
            let selected = inquire::Select::new("Select dataflow to record:", choices)
                .prompt()
                .wrap_err("dataflow selection cancelled")?;
            candidates
                .iter()
                .find(|d| d.to_string() == selected)
                .unwrap()
                .uuid
        }
    };

    // Subscribe to topics via WS
    let ws_topics = parse_ws_topics(&topics)?;
    let (_subscription_id, data_rx) = session.subscribe_topics(
        dataflow_id,
        ws_topics,
        crate::ws_client::TopicBufferLimits::RECORD,
    )?;

    // Set up recording writer. `duration_since(UNIX_EPOCH)` errors when the
    // wall clock is set before 1970; `epoch_nanos` falls back to a zero base
    // rather than panicking the recorder (see its doc).
    let start_nanos = epoch_nanos();
    // Monotonic base for entry offsets (see `dora_recording::offset_since`).
    let start = Instant::now();

    let header = RecordingHeader {
        version: dora_recording::FORMAT_VERSION,
        start_nanos,
        dataflow_id,
        descriptor_yaml: yaml_bytes,
    };

    let file = std::fs::File::create(&output_file)
        .wrap_err_with(|| format!("failed to create {output_file}"))?;
    let mut writer = RecordingWriter::new(file, &header)?;

    eprintln!("Recording... (press Ctrl-C to stop)");

    // Set up Ctrl-C handler.
    //
    // The first Ctrl-C requests a graceful stop (finalize the recording and
    // exit). Escalate on a repeated signal — as the daemon, coordinator, and
    // `dora start` attach handlers all do — so an operator is never stuck: the
    // recording loop does blocking file I/O between poll ticks, and a write that
    // wedges (full disk, stalled network mount, a large flush) would otherwise
    // swallow every subsequent Ctrl-C with no way out but SIGKILL from another
    // terminal. The second signal exits immediately with the conventional SIGINT
    // status; the partial file is left in place, but the message warns that it
    // may be truncated so the operator knows `dora replay` will get a short
    // recording (a missing footer is tolerated by `RecordingReader`, and the
    // flush before `finish()` below bounds the loss to the footer).
    //
    // Two deliberate departures from those siblings, both because what wedges
    // here is our own teardown rather than a child process:
    //   * `process::exit` rather than the daemon's unwinding `bail!` — the
    //     thing being escaped IS `writer.finish()`, so unwinding through it
    //     would re-enter the wedge. Nothing here owns child processes to
    //     orphan.
    //   * exit 130 (128 + SIGINT) rather than the attach handler's 1, so a
    //     supervisor can tell an operator abort from a recording error. This
    //     is the only place in the CLI that returns it; see docs/cli.md.
    let (stop_tx, stop_rx) = std::sync::mpsc::channel();
    let mut signalled = false;
    ctrlc::set_handler(move || match record_ctrlc_action(&mut signalled) {
        CtrlCAction::RequestStop => {
            let _ = stop_tx.send(());
        }
        CtrlCAction::ExitImmediately => {
            eprintln!("received second Ctrl-C -> exiting immediately (recording may be truncated)");
            std::process::exit(130);
        }
    })
    .wrap_err("failed to set ctrl-c handler")?;

    // Node lookup for the wire -> public output-id translation below. Empty
    // when the typed parse failed, which just means no translation.
    let nodes: HashMap<_, _> = typed_descriptor
        .iter()
        .flat_map(|d| d.nodes.iter())
        .map(|n| (n.id.clone(), n))
        .collect();

    let mut msg_count: u64 = 0;
    // Whether the stream ended on its own rather than because we asked it to.
    // The coordinator closes a subscriber that takes no frame for 10 s
    // (`MAX_TOPIC_SUBSCRIBER_STALL`), and the CLI sees that as a bare
    // `Disconnected` — indistinguishable from a clean finish unless we keep
    // track (#3282).
    let mut ended_unexpectedly = false;
    loop {
        // Check for Ctrl-C
        if stop_rx.try_recv().is_ok() {
            break;
        }

        match data_rx.recv_timeout(std::time::Duration::from_millis(100)) {
            Ok(Ok(payload)) => {
                // The payload is already `Timestamped<InterDaemonEvent>` postcard bytes.
                // Parse it to extract node_id and output_id for the recording entry.
                let mut event = match Timestamped::deserialize_inter_daemon_event(&payload) {
                    Ok(e) => e,
                    Err(_) => continue,
                };

                // Rewrite the event in place so a `--proxy` recording is
                // shaped exactly like one from the record node, which stores
                // the bare `source_output` in both the entry and the event.
                let Some((node_id, output_id)) = prepare_proxy_event(&mut event.inner, &nodes)
                else {
                    continue;
                };

                // Re-serialize rather than storing `payload`: the id inside the
                // event is what `replay-node` re-emits, so an untouched payload
                // would carry the wire id no matter what the entry says.
                let event_bytes = match event.serialize() {
                    Ok(bytes) => bytes,
                    Err(e) => {
                        tracing::warn!("failed to re-encode recorded event: {e}");
                        continue;
                    }
                };

                let entry = RecordEntry {
                    node_id,
                    output_id,
                    timestamp_offset_nanos: dora_recording::offset_since(start),
                    event_bytes,
                };
                writer.write_entry(&entry)?;
                msg_count += 1;

                if msg_count.is_multiple_of(100) {
                    writer.flush()?;
                }
            }
            Ok(Err(_)) => continue,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => continue,
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                ended_unexpectedly = true;
                break;
            }
        }
    }

    // Flush before the blocking finalize, not as part of it. `finish()` writes
    // the buffered tail AND the footer, and it is the call most likely to wedge
    // (full disk, stalled network mount) — which is exactly when an operator
    // reaches for the second Ctrl-C. Escalating out of an unflushed `finish()`
    // discards every entry since the last 100-message flush: with fewer than
    // 100 messages recorded that is the whole file, and `dora replay` then
    // fails with "failed to read recording header" rather than replaying a
    // short recording. Flushing here bounds what escalation can cost to the
    // 24-byte footer, which readers already tolerate.
    writer.flush()?;

    let footer = writer.finish()?;
    // Proxy mode cannot count every loss — frames are also discarded in the
    // coordinator and the daemon, which never report a count back over the
    // WebSocket. So say what happened rather than asserting a completeness this
    // path cannot measure (#3282). The frames this CLI dropped itself, because
    // writing fell behind the stream, are counted and reported below.
    if ended_unexpectedly {
        eprintln!(
            "Recording ended: the data stream closed before the recording was stopped. \
             Messages may be missing — the coordinator drops frames for a subscriber it \
             cannot keep up with as soon as its queue is full, and closes it after 10 \
             seconds without accepting any frame."
        );
    }
    let dropped = data_rx.dropped();
    if dropped > 0 {
        eprintln!(
            "Recording is missing {dropped} messages: they arrived faster than they \
             could be written and were dropped."
        );
    }
    eprintln!(
        "Recording finished: {} messages, {:.2} MB",
        footer.total_messages,
        footer.total_bytes as f64 / 1_048_576.0
    );

    Ok(())
}

fn find_record_node_binary() -> eyre::Result<PathBuf> {
    super::node_binary::find("dora-record-node", "dora-record-node")
}

fn format_topics(topics: Vec<String>) -> String {
    if topics.len() <= 5 {
        topics.join(", ")
    } else {
        format!("{} topics", topics.len())
    }
}

#[derive(Debug)]
enum Selection {
    One(DataflowIdAndName),
    Many(Vec<DataflowIdAndName>),
}

/// Choose which running dataflow to record.
///
/// Priority:
/// 1. If `explicit_name` is given, filter by exact coordinator name — error if
///    no match, auto-select if exactly one, prompt if multiple.
/// 2. If `file_stem` matches exactly one running dataflow's name, silently
///    auto-select it (convenience for `dora start --name <stem>` users).
/// 3. Fall back: single running dataflow → auto-select; multiple → prompt.
fn select_dataflow(
    active_ids: Vec<DataflowIdAndName>,
    explicit_name: Option<&str>,
    file_stem: Option<&str>,
) -> eyre::Result<Selection> {
    if let Some(name) = explicit_name {
        let mut matched: Vec<_> = active_ids
            .into_iter()
            .filter(|d| d.name.as_deref() == Some(name))
            .collect();
        return match matched.len() {
            0 => bail!(
                "no running dataflow named `{name}`. \
                 Run `dora list` to see the names of running dataflows."
            ),
            1 => Ok(Selection::One(matched.remove(0))),
            _ => Ok(Selection::Many(matched)),
        };
    }
    if let Some(stem) = file_stem {
        let mut matched: Vec<_> = active_ids
            .iter()
            .filter(|d| d.name.as_deref() == Some(stem))
            .cloned()
            .collect();
        if matched.len() == 1 {
            return Ok(Selection::One(matched.remove(0)));
        }
    }
    Ok(match active_ids.len() {
        1 => Selection::One(active_ids.into_iter().next().unwrap()),
        _ => Selection::Many(active_ids),
    })
}

/// Shape a debug-topic frame received by `dora record --proxy` like an event
/// recorded by the record node, returning its `(node_id, output_id)` entry key,
/// or `None` for an event that isn't an output.
///
/// - The daemon reports the *wire* output id, which for a single `operator:`
///   node is `op/image` where the descriptor (and `replay_node_outputs`) call it
///   `image`. Rewrite it to the public id, so replay declares and sends the same
///   id. Left as-is, `send_output("op/image", ..)` is rejected by
///   `validate_output` and every message is dropped (dora-rs/dora#2893).
/// - Drop internal parameters, notably the daemon's `_wire_size` stamp. It
///   exists only for `dora topic info`'s bandwidth accounting on the debug
///   path; stored in the recording, replay would forward it into every
///   downstream node's input metadata.
fn prepare_proxy_event(
    event: &mut InterDaemonEvent,
    nodes: &HashMap<NodeId, &Node>,
) -> Option<(String, String)> {
    match event {
        InterDaemonEvent::Output {
            node_id,
            output_id,
            metadata,
            ..
        } => {
            if let Some(node) = nodes.get(node_id) {
                *output_id = public_topic_output_id(node, output_id);
            }
            strip_internal_parameters(&mut metadata.parameters);
            Some((node_id.to_string(), output_id.to_string()))
        }
        // `OutputClosed`, and (`InterDaemonEvent` is `#[non_exhaustive]`)
        // events this build predates.
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use uuid::Uuid;

    fn make_df(name: Option<&str>) -> DataflowIdAndName {
        DataflowIdAndName {
            uuid: Uuid::new_v4(),
            name: name.map(str::to_string),
        }
    }

    #[test]
    fn invalid_output_id_in_proxy_topics_is_an_error_not_a_panic() {
        let topics = |n: &str, o: &str| vec![(n.to_string(), o.to_string())];
        assert!(parse_ws_topics(&topics("n", "bad id")).is_err());
        assert!(parse_ws_topics(&topics("n", "a//b")).is_err());
        assert!(parse_ws_topics(&topics("n", "/out")).is_err());
        let parsed = parse_ws_topics(&topics("n", "op/out")).unwrap();
        assert_eq!(parsed[0].0.to_string(), "n");
        assert_eq!(parsed[0].1.to_string(), "op/out");
    }

    #[test]
    fn proxy_event_drops_the_debug_wire_size_stamp() {
        use dora_message::metadata::{Metadata, MetadataParameters, Parameter, WIRE_SIZE};

        // The daemon stamps `_wire_size` on every debug frame for `dora topic
        // info`. A proxy recording must not keep it: replay would forward it
        // into every downstream node's input metadata.
        let mut parameters = MetadataParameters::default();
        parameters.insert(WIRE_SIZE.to_string(), Parameter::Integer(42));
        parameters.insert("user_key".to_string(), Parameter::Integer(7));
        let mut event = InterDaemonEvent::Output {
            dataflow_id: Uuid::new_v4(),
            node_id: "camera".parse().unwrap(),
            output_id: "image".parse().unwrap(),
            metadata: Metadata::from_parameters(
                dora_message::uhlc::HLC::default().new_timestamp(),
                parameters,
            ),
            data: None,
        };

        let key = prepare_proxy_event(&mut event, &HashMap::new());

        assert_eq!(key, Some(("camera".to_string(), "image".to_string())));
        let InterDaemonEvent::Output { metadata, .. } = event else {
            unreachable!()
        };
        assert!(!metadata.parameters.contains_key(WIRE_SIZE));
        assert!(metadata.parameters.contains_key("user_key"));
    }

    fn discovered_topics(yaml: &str) -> Vec<String> {
        let descriptor: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        discover_descriptor_outputs(&descriptor)
            .unwrap()
            .into_iter()
            .map(|(node, output)| format!("{node}/{output}"))
            .collect()
    }

    /// A `module:` node declares no outputs; its nodes exist only after
    /// expansion. `dora record` must discover those, under the ids the daemon
    /// runs them as, next to the plain nodes'.
    #[test]
    fn module_outputs_are_discovered_after_expansion() {
        let dir = tempfile::tempdir().unwrap();
        let modules = dir.path().join("modules");
        std::fs::create_dir(&modules).unwrap();
        std::fs::write(
            modules.join("m.yml"),
            "module:\n  name: m\n  outputs: [out]\nnodes:\n  \
             - id: inner\n    path: inner.py\n    outputs:\n      - out\n",
        )
        .unwrap();
        let dataflow = dir.path().join("dataflow.yml");
        let yaml = "nodes:\n  - id: src\n    path: src.py\n    outputs:\n      - value\n  \
                    - id: pipe\n    module: modules/m.yml\n";
        std::fs::write(&dataflow, yaml).unwrap();
        let raw: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();

        let expanded = expand_modules_for_record(&dataflow, &raw, yaml.as_bytes())
            .unwrap()
            .expect("a dataflow with a module node is expanded");
        let mut topics: Vec<String> =
            discover_descriptor_outputs(&serde_yaml::to_value(&expanded).unwrap())
                .unwrap()
                .into_iter()
                .map(|(node, output)| format!("{node}/{output}"))
                .collect();
        topics.sort();
        assert_eq!(topics, ["pipe.inner/out", "src/value"]);
    }

    #[test]
    fn a_dataflow_without_modules_is_not_expanded() {
        let yaml = "nodes:\n  - id: src\n    path: src.py\n    module: ~\n";
        let raw: serde_yaml::Value = serde_yaml::from_str(yaml).unwrap();
        assert!(
            expand_modules_for_record(Path::new("does-not-exist.yml"), &raw, yaml.as_bytes())
                .unwrap()
                .is_none()
        );
    }

    /// Parse `descriptor_env`'s entries the way the daemon does, `$VAR`
    /// expansion included.
    fn expanded_descriptor_env(yaml: &[u8]) -> BTreeMap<String, String> {
        let env = serde_yaml::Mapping::from_iter(
            descriptor_env(yaml, true)
                .unwrap()
                .into_iter()
                .map(|(k, v)| (serde_yaml::Value::String(k), serde_yaml::Value::String(v))),
        );
        let parsed: BTreeMap<String, dora_message::descriptor::EnvValue> =
            serde_yaml::from_value(serde_yaml::Value::Mapping(env))
                .expect("the descriptor env entries must parse as env values");
        parsed
            .into_iter()
            .map(|(k, v)| (k, v.to_string()))
            .collect()
    }

    /// The descriptor reaches the record node through `env:` values, which
    /// are `$VAR`-expanded on every parse. The encoded one must survive that
    /// unchanged, whatever `$` references the YAML contains, and the raw one
    /// must then be left out.
    #[test]
    fn descriptor_env_value_survives_env_expansion() {
        let yaml = b"# set $DORA_TEST_SURELY_UNSET_VAR first\nnodes:\n- id: a\n  env:\n    TOKEN: ${HOME}\n";
        let env = expanded_descriptor_env(yaml);
        assert_eq!(decoded_descriptor(&env), yaml);
        assert!(
            !env.contains_key(dora_recording::LEGACY_DESCRIPTOR_ENV),
            "a raw descriptor containing `$` must not be passed: {env:?}"
        );
    }

    /// Without `$`, the raw descriptor is passed too, unchanged, so a record
    /// node that predates the encoded variable still records it.
    #[test]
    fn descriptor_env_keeps_the_raw_value_for_older_record_nodes() {
        let yaml = b"nodes:\n- id: a\n  path: ./a\n";
        let env = expanded_descriptor_env(yaml);
        assert_eq!(
            env[dora_recording::LEGACY_DESCRIPTOR_ENV].as_bytes(),
            yaml.as_slice()
        );
        assert_eq!(decoded_descriptor(&env), yaml);
    }

    /// What the record node gets out of [`dora_recording::DESCRIPTOR_ENV`].
    fn decoded_descriptor(env: &BTreeMap<String, String>) -> Vec<u8> {
        use std::io::Read;
        let compressed = BASE64_STANDARD
            .decode(&env[dora_recording::DESCRIPTOR_ENV])
            .expect("valid base64");
        let mut yaml = Vec::new();
        flate2::read::DeflateDecoder::new(compressed.as_slice())
            .read_to_end(&mut yaml)
            .expect("valid deflate stream");
        yaml
    }

    /// `len` bytes of YAML comment that barely compress, with no `$`.
    fn incompressible_yaml(len: usize) -> Vec<u8> {
        const CHARS: &[u8] = b"abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
        let mut state = 0x2545_f491_4f6c_dd1d_u64;
        let mut yaml = b"# ".to_vec();
        while yaml.len() < len {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            yaml.push(CHARS[(state % CHARS.len() as u64) as usize]);
        }
        yaml
    }

    /// Whether the record node in `submitted` carries the raw legacy copy.
    fn has_raw_copy(submitted: &str) -> bool {
        submitted.contains(&format!("{}:", dora_recording::LEGACY_DESCRIPTOR_ENV))
    }

    /// A record node for `topics`, with the fields `run_record` gives it.
    fn record_node(topics: &[(String, String)]) -> serde_yaml::Mapping {
        let topics: BTreeMap<String, String> = topics
            .iter()
            .map(|(node, output)| (format!("{node}/{output}"), format!("{node}___{output}")))
            .collect();
        let topic_map =
            build_input_id_map(topics.iter().map(|(t, i)| (t.as_str(), i.as_str()))).unwrap();
        let env = serde_yaml::Mapping::from_iter([(
            "DORA_RECORD_TOPICS".into(),
            serde_json::to_string(&topic_map).unwrap().into(),
        )]);
        serde_yaml::Mapping::from_iter([
            ("id".into(), "__dora_record__".into()),
            ("path".into(), "./dora-record-node".into()),
            (
                "inputs".into(),
                build_record_inputs(&topic_map, DEFAULT_RECORD_QUEUE_SIZE).into(),
            ),
            ("env".into(), env.into()),
        ])
    }

    fn submitted(yaml: &[u8]) -> eyre::Result<String> {
        descriptor_with_record_node(
            serde_yaml::from_str("nodes: []").unwrap(),
            None,
            record_node(&[]),
            yaml,
        )
    }

    /// The daemon passes the whole submitted descriptor to every node in one
    /// `DORA_NODE_CONFIG` entry, so the record node's descriptor copies must
    /// keep it under Linux's per-variable limit: a typical dataflow keeps the
    /// raw copy for older record nodes, and the descriptor copy adds far less
    /// than the file itself.
    #[test]
    fn submitted_descriptor_keeps_the_raw_copy_when_it_fits() {
        let yaml = "nodes:\n- id: camera\n  path: ./camera\n  outputs: [image]\n".repeat(400);
        let submitted = submitted(yaml.as_bytes()).unwrap();
        assert!(has_raw_copy(&submitted));
        assert!(
            submitted.len() < 2 * yaml.len(),
            "{} bytes submitted for a {}-byte file",
            submitted.len(),
            yaml.len()
        );
    }

    /// A descriptor too large to also carry the raw copy drops it instead of
    /// making every node's spawn fail.
    #[test]
    fn submitted_descriptor_drops_the_raw_copy_when_it_would_not_fit() {
        let submitted = submitted(&incompressible_yaml(60 * 1024)).unwrap();
        assert!(!has_raw_copy(&submitted));
        assert!(submitted.len() <= MAX_ENV_ENTRY_LEN);
    }

    /// A descriptor whose nodes have large `config:` blocks, as YAML.
    fn configured_nodes(config_lens: &[usize]) -> serde_yaml::Value {
        let nodes = config_lens
            .iter()
            .enumerate()
            .map(|(i, &len)| {
                let blob = String::from_utf8(incompressible_yaml(len)).unwrap();
                serde_yaml::Value::Mapping(serde_yaml::Mapping::from_iter([
                    ("id".into(), format!("node{i}").into()),
                    ("path".into(), "./node".into()),
                    (
                        "config".into(),
                        serde_yaml::Value::Mapping(serde_yaml::Mapping::from_iter([(
                            "blob".into(),
                            blob.into(),
                        )])),
                    ),
                ]))
            })
            .collect();
        serde_yaml::Value::Mapping(serde_yaml::Mapping::from_iter([(
            "nodes".into(),
            serde_yaml::Value::Sequence(nodes),
        )]))
    }

    fn submitted_with(
        descriptor: serde_yaml::Value,
        expanded: Option<&Descriptor>,
    ) -> eyre::Result<String> {
        let yaml = serde_yaml::to_string(&descriptor).unwrap();
        descriptor_with_record_node(descriptor, expanded, record_node(&[]), yaml.as_bytes())
    }

    /// The daemon gives each node the descriptor without `config:` blocks
    /// plus only its own config, so three ~50 KiB configs (each under the
    /// 64 KiB node config limit, together over 128 KiB) still record, and
    /// keep the raw copy, which no longer carries any config (#4672).
    #[test]
    fn configs_of_different_nodes_are_not_added_together() {
        let submitted = submitted_with(configured_nodes(&[50 * 1024; 3]), None).unwrap();
        assert!(submitted.len() > MAX_ENV_ENTRY_LEN);
        assert!(has_raw_copy(&submitted));
        let descriptor: Descriptor = serde_yaml::from_str(&submitted).unwrap();
        assert!(node_config_len(&descriptor).unwrap() < 64 * 1024);
    }

    /// `count` nodes with one input and one output each, as YAML.
    fn plain_nodes(count: usize) -> serde_yaml::Value {
        let nodes: String = (0..count)
            .map(|i| {
                format!(
                    "- id: node{i}\n  path: ./node\n  inputs:\n    tick: dora/timer/millis/20\n  outputs: [out]\n"
                )
            })
            .collect();
        serde_yaml::from_str(&format!("nodes:\n{nodes}")).unwrap()
    }

    /// The length of the `DORA_NODE_CONFIG` the daemon builds for the node at
    /// `index`, with the steps of its `descriptor_for_nodes`.
    fn daemon_node_config_len(descriptor: &Descriptor, index: usize) -> usize {
        let mut shared = without_path_fallback(descriptor);
        for node in &mut shared.nodes {
            node.config = None;
        }
        let node = &descriptor.nodes[index];
        let resolved = descriptor.resolve_aliases_and_set_defaults().unwrap();
        let (run_config, output_routing) = dora_daemon::single_daemon_node_io(&resolved)
            .remove(&node.id)
            .unwrap();
        let mut node_config = dora_message::node_config::NodeConfigV2::new(
            uuid::Uuid::nil(),
            node.id.clone(),
            run_config,
            None,
            serde_yaml::to_value(shared).unwrap(),
            false,
        );
        node_config.output_routing = Some(output_routing);
        node_config.user_config = node.config.as_ref().map(|c| c.to_yaml_text().unwrap());
        serde_yaml::to_string(&node_config).unwrap().len()
    }

    /// The estimate matches the `NodeConfig` the daemon serializes, up to its
    /// small per-node fields. Default fields add up over many nodes, and a
    /// config with many short lines grows a lot as an indented YAML string.
    #[test]
    fn node_config_len_matches_the_config_the_daemon_serializes() {
        let mut descriptor = plain_nodes(300);
        descriptor["nodes"][0]["config"] =
            serde_yaml::from_str(&format!("values:\n{}", "- 0\n".repeat(16_000))).unwrap();
        descriptor["nodes"][1]["config"] = serde_yaml::from_str("small: 1").unwrap();
        let descriptor: Descriptor = serde_yaml::from_value(descriptor).unwrap();

        let actual = daemon_node_config_len(&descriptor, 0);
        let estimate = node_config_len(&descriptor).unwrap();
        assert!(estimate <= actual, "{estimate} > {actual}");
        assert!(actual - estimate < 512, "{estimate} vs {actual}");
    }

    /// `descriptor` with a record node for all of its outputs.
    fn recorded(descriptor: serde_yaml::Value) -> Descriptor {
        let topics = discover_descriptor_outputs(&descriptor).unwrap();
        let mut descriptor = descriptor;
        descriptor["nodes"]
            .as_sequence_mut()
            .unwrap()
            .push(record_node(&topics).into());
        serde_yaml::from_value(descriptor).unwrap()
    }

    /// The record node gets an input per recorded topic, and a node with many
    /// outputs an `output_routing` entry for each. Neither fits in
    /// `NODE_CONFIG_HEADROOM` for a few hundred topics.
    #[test]
    fn node_config_len_counts_inputs_and_outputs() {
        let many_nodes = recorded(plain_nodes(400));
        let outputs: Vec<_> = (0..300).map(|i| format!("out{i}")).collect();
        let one_node = recorded(
            serde_yaml::from_str(&format!(
                "nodes:\n- id: a\n  path: ./a\n  outputs: [{}]\n",
                outputs.join(", ")
            ))
            .unwrap(),
        );
        for (descriptor, largest) in [(many_nodes, 400), (one_node, 0)] {
            let actual = daemon_node_config_len(&descriptor, largest);
            let estimate = node_config_len(&descriptor).unwrap();
            assert!(estimate <= actual, "{estimate} > {actual}");
            assert!(actual - estimate < 512, "{estimate} vs {actual}");

            let shared = serde_yaml::to_string(&without_path_fallback(&descriptor)).unwrap();
            assert!(actual > shared.len() + NODE_CONFIG_HEADROOM);
        }
    }

    /// The daemon writes out every node's default fields, which more than
    /// doubles a descriptor of plain nodes. The raw copy must be dropped when
    /// it only fits without them, also when the nodes come from a module.
    #[test]
    fn raw_copy_is_dropped_when_default_fields_leave_no_room() {
        let submitted = submitted_with(plain_nodes(500), None).unwrap();
        assert!(submitted.len() + NODE_CONFIG_HEADROOM < MAX_ENV_ENTRY_LEN);
        assert!(!has_raw_copy(&submitted));
        let sent: Descriptor = serde_yaml::from_str(&submitted).unwrap();
        assert!(daemon_node_config_len(&sent, 0) <= MAX_ENV_ENTRY_LEN);

        let module: serde_yaml::Value =
            serde_yaml::from_str("nodes:\n- id: m\n  module: ./m.yml\n").unwrap();
        let expanded: Descriptor = serde_yaml::from_value(plain_nodes(550)).unwrap();
        assert!(has_raw_copy(&submitted_with(module.clone(), None).unwrap()));
        assert!(!has_raw_copy(
            &submitted_with(module, Some(&expanded)).unwrap()
        ));
    }

    /// `--output-yaml` can write a dataflow for another machine, so a `$VAR`
    /// that is unset here must not fail the size check.
    #[test]
    fn descriptor_with_an_unset_variable_is_not_measured() {
        let descriptor = serde_yaml::from_str(
            "nodes:\n- id: a\n  path: ./a\n  env:\n    TOKEN: $DORA_TEST_SURELY_UNSET_VAR\n",
        )
        .unwrap();
        let submitted = submitted_with(descriptor, None).unwrap();
        assert!(submitted.contains("$DORA_TEST_SURELY_UNSET_VAR"));
    }

    /// One that cannot fit even so is refused with a clear error, not left to
    /// fail every node's spawn with `E2BIG`.
    #[test]
    #[cfg(target_os = "linux")]
    fn submitted_descriptor_over_the_env_limit_is_refused() {
        let err = submitted(&incompressible_yaml(140 * 1024)).unwrap_err();
        assert!(format!("{err}").contains("too large"), "{err}");

        // Without the record node's inputs, this one would look small enough.
        let descriptor = plain_nodes(360);
        let topics = discover_descriptor_outputs(&descriptor).unwrap();
        let yaml = serde_yaml::to_string(&descriptor).unwrap();
        let err =
            descriptor_with_record_node(descriptor, None, record_node(&topics), yaml.as_bytes())
                .unwrap_err();
        assert!(format!("{err}").contains("too large"), "{err}");
    }

    #[test]
    fn discovers_recordable_outputs_from_all_descriptor_node_kinds() {
        // `custom:` is deliberately absent: `Node` is `deny_unknown_fields` and
        // has no `custom` field, so such a descriptor cannot deserialize and
        // `--proxy` (which needs a running dataflow) can never see one.
        let topics = discovered_topics(concat!(
            "nodes:\n",
            "- id: standard\n",
            "  path: ./source\n",
            "  outputs:\n",
            "    - status\n",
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
        ));

        assert_eq!(
            topics,
            vec!["standard/status", "single/image", "runtime/op/status"]
        );
    }

    #[test]
    fn build_input_id_map_detects_encoding_collision() {
        // Node `x` with output `y___z` and node `x___y` with output `z` both
        // encode to the record-node input id `x___y___z`. Recording both must
        // fail loudly rather than silently drop one.
        let err = build_input_id_map([("x/y___z", "x___y___z"), ("x___y/z", "x___y___z")])
            .expect_err("colliding input ids must be rejected");
        let msg = format!("{err}");
        assert!(
            msg.contains("x___y___z") && msg.contains("x/y___z") && msg.contains("x___y/z"),
            "error must name the colliding topics and input id: {msg}"
        );
    }

    #[test]
    fn build_input_id_map_accepts_distinct_input_ids() {
        let map = build_input_id_map([
            ("cam/frame", "cam___frame"),
            ("lidar/points", "lidar___points"),
        ])
        .expect("distinct input ids must be accepted");
        assert_eq!(map.len(), 2);
        assert_eq!(map["cam___frame"], "cam/frame");
        assert_eq!(map["lidar___points"], "lidar/points");
    }

    #[test]
    fn ctrlc_requests_stop_first_then_escalates() {
        // The recording loop's Ctrl-C handler must ask for a graceful stop on
        // the first signal and escalate to an immediate exit on every one
        // after — so a wedged write can't swallow repeated Ctrl-C. Pins the
        // state machine without a real signal (#2952).
        let mut signalled = false;
        assert_eq!(
            record_ctrlc_action(&mut signalled),
            CtrlCAction::RequestStop
        );
        assert_eq!(
            record_ctrlc_action(&mut signalled),
            CtrlCAction::ExitImmediately
        );
        assert_eq!(
            record_ctrlc_action(&mut signalled),
            CtrlCAction::ExitImmediately
        );
    }

    #[test]
    fn explicit_name_selects_exact_match() {
        let target = make_df(Some("my-flow"));
        let other = make_df(Some("other-flow"));
        let target_uuid = target.uuid;
        let result = select_dataflow(vec![other, target], Some("my-flow"), None).unwrap();
        assert!(matches!(result, Selection::One(d) if d.uuid == target_uuid));
    }

    #[test]
    fn explicit_name_with_no_match_is_an_error() {
        let df = make_df(Some("happy-tree"));
        let result = select_dataflow(vec![df], Some("my-flow"), None);
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(
            msg.contains("my-flow"),
            "error should name the missing flow: {msg}"
        );
    }

    #[test]
    fn file_stem_auto_selects_single_match() {
        let target = make_df(Some("dataflow"));
        let target_uuid = target.uuid;
        let result = select_dataflow(vec![target], None, Some("dataflow")).unwrap();
        assert!(matches!(result, Selection::One(d) if d.uuid == target_uuid));
    }

    #[test]
    fn unmatched_stem_falls_back_to_single_running_without_warning() {
        let df = make_df(Some("happy-tree"));
        let df_uuid = df.uuid;
        // stem doesn't match the petname → fall back to the only running dataflow
        let result = select_dataflow(vec![df], None, Some("dataflow")).unwrap();
        assert!(matches!(result, Selection::One(d) if d.uuid == df_uuid));
    }

    #[test]
    fn unmatched_stem_with_multiple_running_prompts() {
        let dfs = vec![make_df(Some("happy-tree")), make_df(Some("sad-rock"))];
        let result = select_dataflow(dfs, None, Some("dataflow")).unwrap();
        assert!(matches!(result, Selection::Many(v) if v.len() == 2));
    }

    // ---- #3282: the injected record node must not take the real-time defaults ----

    fn record_topic_map() -> BTreeMap<&'static str, &'static str> {
        BTreeMap::from([
            ("camera___image", "camera/image"),
            ("lidar___points", "lidar/points"),
        ])
    }

    // The load-bearing assertion of this fix. `queue_policy: backpressure` looks
    // like the obvious way to make a recorder lossless, and it is what #3282
    // proposed, but `input_is_backpressure` in the daemon's `output_routing`
    // pins the *producer's whole output* to the daemon path — every consumer of
    // that output leaves the zero-copy direct-zenoh path, and the 64 MiB daemon
    // message limit starts applying. Recording a dataflow would then change the
    // transport of the dataflow being recorded, which is exactly what a recorder
    // must not do. Raising `queue_size` alone has no routing effect.
    #[test]
    fn record_inputs_do_not_declare_a_queue_policy() {
        let inputs = build_record_inputs(&record_topic_map(), DEFAULT_RECORD_QUEUE_SIZE);

        for input_id in ["camera___image", "lidar___points"] {
            let input = &inputs[serde_yaml::Value::String(input_id.to_string())];
            assert!(
                input.get("queue_policy").is_none(),
                "`{input_id}` must not declare a queue_policy: `backpressure` would pin \
                 the producer's output to the daemon path for every consumer, changing \
                 the transport of the dataflow being recorded (#3282)"
            );
        }
    }

    #[test]
    fn record_inputs_honor_a_custom_queue_size() {
        let inputs = build_record_inputs(&record_topic_map(), 4096);
        assert_eq!(
            inputs[serde_yaml::Value::String("camera___image".to_string())]["queue_size"].as_u64(),
            Some(4096)
        );
    }

    // The generated YAML has to survive the round trip back through the type the
    // daemon actually reads, or the keys could be right and the effect wrong.
    // Stronger than checking the raw mapping keys: a bare `node/output` string
    // still parses here, and would show up as `queue_size: None`.
    #[test]
    fn generated_record_inputs_deserialize_to_the_intended_capacity() {
        let inputs = build_record_inputs(&record_topic_map(), DEFAULT_RECORD_QUEUE_SIZE);
        let yaml = serde_yaml::to_string(&inputs).unwrap();
        let parsed: BTreeMap<String, dora_message::config::Input> =
            serde_yaml::from_str(&yaml).unwrap();

        assert_eq!(parsed.len(), 2);
        for input_id in ["camera___image", "lidar___points"] {
            let input = &parsed[input_id];
            assert_eq!(input.queue_size, Some(DEFAULT_RECORD_QUEUE_SIZE as usize));
            assert_eq!(input.queue_policy, None);
        }
        assert_eq!(
            parsed["camera___image"].mapping,
            dora_message::config::InputMapping::User(dora_message::config::UserInputMapping {
                source: "camera".parse().unwrap(),
                output: "image".parse().unwrap(),
            })
        );
    }

    #[test]
    fn record_descriptor_env_strips_per_node_user_configs() {
        let raw_yaml = b"nodes:\n  - id: worker\n    path: ./worker\n    config:\n      token: hunter2-secret\n";
        let descriptor: serde_yaml::Value = serde_yaml::from_slice(raw_yaml).unwrap();
        let mut record_node = serde_yaml::Mapping::new();
        record_node.insert(
            serde_yaml::Value::String("id".into()),
            serde_yaml::Value::String("__dora_record__".into()),
        );
        record_node.insert(
            serde_yaml::Value::String("path".into()),
            serde_yaml::Value::String("dora-record-node".into()),
        );

        let modified =
            descriptor_with_record_node(descriptor, None, record_node, raw_yaml).unwrap();
        let parsed: serde_yaml::Value = serde_yaml::from_str(&modified).unwrap();
        let nodes = parsed["nodes"].as_sequence().unwrap();

        // The original worker node keeps its `config:` block for private delivery.
        assert_eq!(nodes[0]["config"]["token"].as_str(), Some("hunter2-secret"));

        // The injected `__dora_record__` node's env must NOT carry `config:` in
        // either the raw or deflate+base64 descriptor entries.
        let env = nodes[1]["env"].as_mapping().unwrap();
        if let Some(raw_env) = env
            .get(serde_yaml::Value::String("DORA_RECORD_DESCRIPTOR".into()))
            .and_then(|v| v.as_str())
        {
            assert!(
                !raw_env.contains("hunter2-secret"),
                "raw record descriptor env leaked node config: {raw_env}"
            );
        }
        let b64 = env
            .get(serde_yaml::Value::String(
                "DORA_RECORD_DESCRIPTOR_DEFLATE_BASE64".into(),
            ))
            .and_then(|v| v.as_str())
            .expect("compressed record descriptor env");
        use base64::Engine;
        use std::io::Read;
        let compressed = base64::engine::general_purpose::STANDARD
            .decode(b64)
            .unwrap();
        let mut decoded = String::new();
        flate2::read::DeflateDecoder::new(&compressed[..])
            .read_to_string(&mut decoded)
            .unwrap();
        assert!(
            !decoded.contains("hunter2-secret"),
            "compressed record descriptor env leaked node config: {decoded}"
        );
    }
}
