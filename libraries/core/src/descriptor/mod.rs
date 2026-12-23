use dora_message::{
    config::{Input, InputMapping},
    descriptor::{EnvValue, derive_port_id, single_topic_port_id},
    id::{DataId, NodeId, OperatorId},
};
use eyre::{Context, OptionExt, Result, bail};
use std::{
    borrow::Cow,
    collections::{BTreeMap, BTreeSet, HashMap},
    env::consts::EXE_EXTENSION,
    path::{Component, Path, PathBuf},
    process::Command,
};

// reexport for compatibility
pub use dora_message::descriptor::{
    CoreNodeKind, CustomNode, DYNAMIC_SOURCE, Descriptor, Node, NodeUserConfig,
    NodeUserConfigError, OperatorConfig, OperatorDefinition, OperatorSource, PythonSource,
    RUNTIME_PYTHON, RUNTIME_SHARED_LIBRARY, RUNTIME_WASM, ResolvedNode, RmwZenohCompatibility,
    Ros2BridgeConfig, Ros2Direction, Ros2QosConfig, Ros2TopicConfig, Ros2TransportConfig,
    RuntimeNode, SHELL_SOURCE, SingleOperatorDefinition, descriptor_for_display,
};
pub use validate::ResolvedNodeExt;
pub use visualize::collect_dora_timers;

mod classify;
/// Lexically normalize a path (collapse `.` and resolve `..`) without touching
/// the filesystem — the executable may not be built yet when this is called.
///
/// Used to sanitize untrusted node paths before a containment check, so the
/// two callers (module expansion and manifest injection) must collapse `..`
/// identically; keeping a single implementation prevents them from drifting.
pub(crate) fn normalize_path(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for component in path.components() {
        match component {
            Component::CurDir => {}
            Component::ParentDir => {
                out.pop();
            }
            other => out.push(other),
        }
    }
    out
}

mod expand;
pub mod validate;
mod visualize;

pub use expand::{
    ExpandedDescriptor, ModuleBoundaries, check_module_file, expand_modules,
    expand_modules_with_boundaries, reject_path_fallback,
};

/// Operations on a parsed [`Descriptor`].
///
/// These live on an extension trait rather than inherent methods because
/// [`Descriptor`] is defined in `dora-message` (the wire-format crate), while
/// the parsing, validation, resolution, and visualization logic belongs to
/// `dora-core`. Import the trait to turn a descriptor into the resolved node
/// map dora runs, validate it, or render it as a mermaid graph.
///
/// # Example
///
/// ```
/// use dora_core::descriptor::{Descriptor, DescriptorExt};
///
/// let yaml = b"
/// nodes:
///   - id: source
///     path: ./source
///     outputs: [data]
///   - id: sink
///     path: ./sink
///     inputs:
///       value: source/data
/// ";
///
/// // Parse the YAML into a descriptor...
/// let descriptor = Descriptor::parse(yaml.to_vec())?;
/// assert_eq!(descriptor.nodes.len(), 2);
///
/// // ...then resolve aliases and fill in defaults to get the node map dora runs.
/// let resolved = descriptor.resolve_aliases_and_set_defaults()?;
/// assert_eq!(resolved.len(), 2);
/// # Ok::<(), eyre::Report>(())
/// ```
pub trait DescriptorExt {
    /// Resolve the descriptor into the map of nodes dora runs.
    ///
    /// Fills in defaults, rewrites single-operator input references to the
    /// operator-qualified output name, and returns the nodes keyed by id. The
    /// descriptor must already be module-expanded (see [`expand`](Self::expand))
    /// if it contains `module:` references.
    fn resolve_aliases_and_set_defaults(&self) -> eyre::Result<BTreeMap<NodeId, ResolvedNode>>;
    /// Render the resolved dataflow as a mermaid `flowchart`, annotated with the
    /// given module `boundaries` (from [`expand_with_boundaries`](Self::expand_with_boundaries)).
    fn visualize_as_mermaid_with_boundaries(
        &self,
        boundaries: &ModuleBoundaries,
    ) -> eyre::Result<String>;
    /// Apply a command-line override to the dataflow's completion policy.
    ///
    /// `None` leaves the descriptor's own `exit_when_nodes_finish`
    /// alone, so a setting written in the YAML stands; `Some(v)`
    /// overrides it in either direction, so `--exit-when-nodes-finish`
    /// can force the policy on and `=false` can force it off for a
    /// descriptor that asks for it (dora-rs/dora#2920).
    ///
    /// Shared rather than spelled out at each call site: `dora run`,
    /// `dora start` and the daemon all have to agree, and three copies
    /// of the same three lines is how one of them ends up not being
    /// updated.
    fn apply_exit_when_nodes_finish(&mut self, over: Option<bool>);

    /// Read a descriptor from a YAML file at `path` and [`parse`](Self::parse) it.
    fn blocking_read(path: &Path) -> eyre::Result<Descriptor>;
    /// Parse a descriptor from raw YAML bytes.
    ///
    /// This only deserializes; it does not expand modules or validate the
    /// dataflow — use [`check`](Self::check) for that.
    fn parse(buf: Vec<u8>) -> eyre::Result<Descriptor>;
    /// Expand modules and validate the whole dataflow (node ids, input wiring,
    /// field combinations, …), resolving relative paths against `working_dir`.
    fn check(&self, working_dir: &Path) -> eyre::Result<()>;
    /// Expand all module references into flat nodes.
    ///
    /// Module nodes are replaced by the inner nodes defined in their module
    /// file. Internal IDs are prefixed with `{module_id}.` and input/output
    /// wiring is rewritten accordingly.
    fn expand(&self, working_dir: &Path) -> eyre::Result<Descriptor>;
    /// Like [`expand`](Self::expand) but also returns module boundary metadata
    /// for visualization.
    fn expand_with_boundaries(
        &self,
        working_dir: &Path,
    ) -> eyre::Result<(Descriptor, ModuleBoundaries)>;
}

pub const SINGLE_OPERATOR_DEFAULT_ID: &str = "op";

/// Prefixes a single-operator node's output id with the operator id
/// (e.g. `result` -> `op/result`) so downstream references resolve to the
/// operator-qualified output.
///
/// Operator ids are *not* validated against the `DataId` character set when a
/// descriptor is parsed (`OperatorId` stores its string verbatim), so build the
/// qualified id fallibly: `DataId::from` panics on characters outside
/// `[a-zA-Z0-9_./-]`, which would abort `dora check`/`graph`/`build` on an
/// otherwise-parseable descriptor. Returning an `Err` surfaces it as a clean
/// descriptor error instead.
fn prefix_output_with_operator_id(op_name: &OperatorId, output: &DataId) -> eyre::Result<DataId> {
    format!("{op_name}/{output}")
        .parse::<DataId>()
        .map_err(|e| {
            eyre::eyre!(
                "operator id `{op_name}` produces an invalid output id `{op_name}/{output}`: {e}"
            )
        })
}

/// Like [`DescriptorExt::resolve_aliases_and_set_defaults`], but resolves
/// `desc` as a node (or nodes) being added to an already-running dataflow
/// whose current node set is `topology_nodes`.
///
/// Whole-descriptor resolution rewrites an input that references a
/// single-`operator:` producer from the bare output name to the
/// operator-qualified one (`result` -> `op/result`). The dynamic-topology
/// `AddNode` path resolves the new node in isolation, so that producer is not
/// present in the descriptor being resolved and the rewrite is skipped —
/// leaving the added node subscribed to an output name nobody publishes
/// (silent data loss, #2877). Supplying the surrounding `topology_nodes` makes
/// those producers visible so the prefixing is applied.
///
/// `topology_nodes` contribute *only* to the single-operator output-prefixing
/// lookup — they are never themselves resolved or emitted, and nothing else on
/// the surrounding descriptor (`env`, `deploy`, …) is consulted. Callers that
/// want the running dataflow's `env` merged in must set it on `desc` (the
/// `AddNode` handler does, see #2919). `desc`'s own nodes take precedence in
/// the lookup, so a node id present in both resolves against the copy being
/// added.
pub fn resolve_aliases_and_set_defaults_in_topology(
    desc: &Descriptor,
    topology_nodes: &[Node],
) -> eyre::Result<BTreeMap<NodeId, ResolvedNode>> {
    let default_op_id = OperatorId::from(SINGLE_OPERATOR_DEFAULT_ID.to_string());

    let single_operator_nodes: HashMap<_, _> = topology_nodes
        .iter()
        .chain(desc.nodes.iter())
        .filter_map(|n| {
            n.operator
                .as_ref()
                .map(|op| (&n.id, op.id.as_ref().unwrap_or(&default_op_id)))
        })
        .collect();

    let mut resolved = BTreeMap::new();
    for mut node in desc.nodes.clone() {
        // classify node: determine kind + validate fields against whitelist
        let node_class = classify::classify(&node)?;

        // adjust ROS2 bridge input mappings early
        if node.ros2.is_some() {
            for input in node.inputs.values_mut() {
                if let InputMapping::User(m) = &mut input.mapping
                    && let Some(op_name) = single_operator_nodes.get(&m.source).copied()
                {
                    m.output = prefix_output_with_operator_id(op_name, &m.output)?;
                }
            }
        }

        // adjust input mappings
        let input_mappings: Vec<_> = match &node_class {
            classify::NodeClass::Standard { .. } => node.inputs.values_mut().collect(),
            classify::NodeClass::Runtime => node
                .operators
                .as_mut()
                .ok_or_eyre("no operators")?
                .operators
                .iter_mut()
                .flat_map(|op| op.config.inputs.values_mut())
                .collect(),
            classify::NodeClass::Operator => node
                .operator
                .as_mut()
                .ok_or_eyre("no operator")?
                .config
                .inputs
                .values_mut()
                .collect(),
            classify::NodeClass::Ros2Bridge => vec![],
        };
        for mapping in input_mappings
            .into_iter()
            .filter_map(|i| match &mut i.mapping {
                InputMapping::Timer { .. } | InputMapping::Logs(_) => None,
                InputMapping::User(m) => Some(m),
            })
        {
            if let Some(op_name) = single_operator_nodes.get(&mapping.source).copied() {
                mapping.output = prefix_output_with_operator_id(op_name, &mapping.output)?;
            }
        }

        // resolve nodes. The two custom-node arms drain the custom-node keys
        // out of `node` with `CustomNode::from_node`; the node-level keys stay
        // behind for `ResolvedNode::from_node` below.
        let kind = match node_class {
            classify::NodeClass::Standard { source } => {
                let path = node.path.take().ok_or_eyre("missing `path` attribute")?;
                let mut custom = CustomNode::from_node(&mut node, path);
                custom.source = source;
                CoreNodeKind::Custom(custom)
            }
            classify::NodeClass::Runtime => {
                // `node` is already an owned copy (see `desc.nodes.clone()`
                // above) and `ResolvedNode::from_node` never reads
                // `operators`, so move the operator subtree out instead of
                // deep-cloning it a second time.
                let runtime = node.operators.take().ok_or_eyre("no operators")?;
                CoreNodeKind::Runtime(runtime)
            }
            classify::NodeClass::Operator => {
                // Move the operator out of the owned `node` rather than
                // cloning its (potentially large) config; `from_node` does
                // not read `operator`.
                let op = node.operator.take().ok_or_eyre("no operator")?;
                CoreNodeKind::Runtime(RuntimeNode {
                    operators: vec![OperatorDefinition {
                        id: op.id.unwrap_or_else(|| default_op_id.clone()),
                        config: op.config,
                    }],
                })
            }
            classify::NodeClass::Ros2Bridge => {
                let config = node.ros2.as_ref().ok_or_eyre("no ros2")?;
                let config =
                    resolve_ros2_single_topic(&node.id, config, &node.inputs, &node.outputs)?;
                // `resolve_ros2_single_topic` checks single-topic port mappings
                // and rewrites them into a one-entry `topics:` list; a config
                // that already uses `topics:` passes through unchanged. Either
                // way, verify every resolved topic maps to a declared port here
                // on the resolution path, so the coordinator's `dora start` path
                // — which resolves without running the validator — rejects an
                // undeclared multi-topic mapping instead of silently dropping
                // every message at runtime (dora-rs/dora#3484). Service/action
                // configs leave `topics` unset and are skipped.
                if let Some(topics) = &config.topics {
                    validate_ros2_topic_ports(&node.id, topics, &node.inputs, &node.outputs)?;
                }
                let bridge_config_json = serde_json::to_string(&config)
                    .context("failed to serialize ROS2 bridge config")?;

                let mut envs = BTreeMap::new();
                envs.insert(
                    "DORA_ROS2_BRIDGE_CONFIG".to_string(),
                    EnvValue::String(bridge_config_json),
                );

                // The bridge binary is fixed, so `path` is a constant and
                // `source` stays at its default. `path_sha256`,
                // `path_fallback` and `build` are not accepted on a `ros2:`
                // node (classification rejects them), so `from_node` finds
                // them unset.
                let mut custom =
                    CustomNode::from_node(&mut node, "dora-ros2-bridge-node".to_string());
                custom.envs = Some(envs);
                CoreNodeKind::Custom(custom)
            }
        };

        if resolved.contains_key(&node.id) {
            eyre::bail!(
                "duplicate node ID `{}` — each node must have a unique `id`",
                node.id
            );
        }
        let mut resolved_node = ResolvedNode::from_node(node, kind);
        // Checked here on the resolution path rather than in `validate` alone:
        // the coordinator's `dora start`, `dora node add/replace` and recovery
        // paths resolve without validating, and an invalid operator id makes
        // `DataId::from` panic in the coordinator and the daemon.
        validate::check_operator_ids(&resolved_node)?;
        validate::check_runtime_operator_count(&resolved_node)?;
        validate::check_node_user_config_size(&resolved_node)?;
        // Merge the dataflow-level `env` into the per-node `env`. Per-node keys
        // win on conflict so a node can override a shared default (e.g. global
        // `RUST_LOG=info` with one verbose node setting `RUST_LOG=debug`).
        resolved_node.env = merge_env(desc.env.as_ref(), resolved_node.env.take());
        resolved.insert(resolved_node.id.clone(), resolved_node);
    }

    Ok(resolved)
}

/// Fill a single-topic (`topic:`) ros2 bridge config's port mapping in, by
/// rewriting it into the equivalent one-entry `topics:` form.
///
/// Single-topic mode has no `output:`/`input:` field, so without this the
/// bridge falls back to the topic-derived id and binds to a port the node never
/// declared — `/turtle1/pose` to `turtle1_pose` rather than to the documented
/// `pose` (`docs/ros2-bridge.md`: "the node's declared `outputs` or `inputs` are
/// used directly"), silently dropping every message.
///
/// This is also where an unresolvable mapping is *reported*, rather than in
/// [`validate`] alone: `dora run` and `dora check` validate first, but the
/// coordinator's `dora start` path resolves without validating, and there the
/// only alternative to an error is the silent drop.
pub(crate) fn resolve_ros2_single_topic<'a>(
    node_id: &NodeId,
    config: &'a Ros2BridgeConfig,
    node_inputs: &BTreeMap<DataId, Input>,
    node_outputs: &BTreeSet<DataId>,
) -> eyre::Result<Cow<'a, Ros2BridgeConfig>> {
    // A config that also sets `topics:` is rejected by the bridge itself
    // ("exactly one of `topic` or `topics`"); overwriting the list here would
    // turn that loud failure into a silent one.
    let (Some(topic), Some(message_type), None) =
        (&config.topic, &config.message_type, &config.topics)
    else {
        return Ok(Cow::Borrowed(config));
    };
    let (direction, port_kind, declared) = match config.direction {
        Ros2Direction::Subscribe => (
            "subscribe",
            "output",
            node_outputs
                .iter()
                .map(|id| id.as_str())
                .collect::<Vec<_>>(),
        ),
        Ros2Direction::Publish => (
            "publish",
            "input",
            node_inputs.keys().map(|id| id.as_str()).collect(),
        ),
    };
    let Some(port) = single_topic_port_id(topic, &declared) else {
        if declared.is_empty() {
            bail!("node `{node_id}`: ros2 {direction} bridge requires at least one {port_kind}");
        }
        bail!(
            "node `{node_id}`: ros2 {direction} topic `{topic}` has no unambiguous {port_kind} \
             — single-topic mode binds to the node's declared {port_kind}, but it declares \
             several: {}. Declare a single {port_kind}, name one of them after the topic \
             (`{}`), or use `topics:` with an explicit `{port_kind}:`",
            declared
                .iter()
                .map(|port| format!("`{port}`"))
                .collect::<Vec<_>>()
                .join(", "),
            derive_port_id(topic),
        );
    };
    let (output, input) = match config.direction {
        Ros2Direction::Subscribe => (Some(port), None),
        Ros2Direction::Publish => (None, Some(port)),
    };
    let mut resolved = config.clone();
    resolved.topic = None;
    resolved.message_type = None;
    // Per-topic QoS stays unset, so the topic inherits the bridge-level `qos`
    // the single-topic form already carries.
    let mut resolved_topic = Ros2TopicConfig::new(topic.clone(), message_type.clone());
    resolved_topic.direction = config.direction.clone();
    resolved_topic.output = output;
    resolved_topic.input = input;
    resolved.topics = Some(vec![resolved_topic]);
    Ok(Cow::Owned(resolved))
}

/// Verify that every entry of a multi-topic (`topics:`) ros2 bridge config maps
/// to a port the node actually declares.
///
/// The bridge routes each topic to a dora port: a subscribe topic feeds an
/// output, a publish topic consumes an input. When the mapping is not set
/// explicitly the id is derived from the topic name
/// ([`Ros2TopicConfig::output_port_id`] / [`input_port_id`]). Either way, the
/// resulting id must be a declared port — otherwise data is silently dropped at
/// runtime with no diagnostic: a subscribe `send_output` to an unknown id is
/// ignored, and a publish topic bound to an unknown input never receives any
/// data to publish.
///
/// Like [`resolve_ros2_single_topic`], this lives on the *resolution* path (and
/// is delegated to from [`validate`]) rather than in the validator alone: `dora
/// run` and `dora check` validate first, but the coordinator's `dora start` path
/// resolves without validating, so a validator-only guard would still drop
/// silently there (dora-rs/dora#3484).
///
/// [`input_port_id`]: Ros2TopicConfig::input_port_id
pub(crate) fn validate_ros2_topic_ports(
    node_id: &NodeId,
    topics: &[Ros2TopicConfig],
    node_inputs: &BTreeMap<DataId, Input>,
    node_outputs: &BTreeSet<DataId>,
) -> eyre::Result<()> {
    for t in topics {
        match &t.direction {
            Ros2Direction::Subscribe => {
                let output = t.output_port_id();
                if !node_outputs.contains(output.as_str()) {
                    bail!(
                        "node `{node_id}`: ros2 subscribe topic `{}` maps to output \
                         `{output}`, which is not declared in the node's `outputs`",
                        t.topic
                    );
                }
            }
            Ros2Direction::Publish => {
                let input = t.input_port_id();
                if !node_inputs.contains_key(input.as_str()) {
                    bail!(
                        "node `{node_id}`: ros2 publish topic `{}` maps to input \
                         `{input}`, which is not declared in the node's `inputs`",
                        t.topic
                    );
                }
            }
        }
    }
    Ok(())
}

impl DescriptorExt for Descriptor {
    fn resolve_aliases_and_set_defaults(&self) -> eyre::Result<BTreeMap<NodeId, ResolvedNode>> {
        resolve_aliases_and_set_defaults_in_topology(self, &[])
    }

    fn visualize_as_mermaid_with_boundaries(
        &self,
        boundaries: &ModuleBoundaries,
    ) -> eyre::Result<String> {
        let resolved = self.resolve_aliases_and_set_defaults()?;
        let flowchart = visualize::visualize_nodes_with_boundaries(&resolved, boundaries);
        Ok(flowchart)
    }

    fn apply_exit_when_nodes_finish(&mut self, over: Option<bool>) {
        if let Some(over) = over {
            self.exit_when_nodes_finish = Some(over);
        }
    }

    fn blocking_read(path: &Path) -> eyre::Result<Descriptor> {
        let buf = std::fs::read(path).context("failed to open given file")?;
        Descriptor::parse(buf)
    }

    fn parse(buf: Vec<u8>) -> eyre::Result<Descriptor> {
        let descriptor: Descriptor =
            serde_yaml::from_slice(&buf).context("failed to parse given descriptor")?;
        reject_duplicate_keys(&buf).context("failed to parse given descriptor")?;
        reject_unknown_input_options(&buf).context("failed to parse given descriptor")?;
        // A dataflow file must not set the internal `path_fallback`. Checked
        // here, not in expansion: the daemon also expands a descriptor that
        // was expanded already (`dora build`'s session), which carries it.
        for node in &descriptor.nodes {
            expand::reject_path_fallback(node, None)?;
        }
        Ok(descriptor)
    }

    fn check(&self, working_dir: &Path) -> eyre::Result<()> {
        let expanded = self.expand(working_dir)?;
        validate::check_dataflow(&expanded, working_dir)
            .wrap_err("Dataflow could not be validated.")
    }

    fn expand(&self, working_dir: &Path) -> eyre::Result<Descriptor> {
        expand::expand_modules(self, working_dir)
    }

    fn expand_with_boundaries(
        &self,
        working_dir: &Path,
    ) -> eyre::Result<(Descriptor, ModuleBoundaries)> {
        let expanded = expand::expand_modules_with_boundaries(self, working_dir)?;
        Ok((expanded.descriptor, expanded.boundaries))
    }
}

/// Merge dataflow-level `env` into a node's `env`, with per-node keys winning
/// on conflict. Returns `None` when the merged result is empty so the resolved
/// node serializes cleanly (no empty `env: {}` map) whenever no env vars are
/// effectively set — regardless of whether the emptiness comes from the global
/// map, the node map, or both (e.g. a node that declares `env: {}` with no
/// dataflow-level env).
fn merge_env(
    global: Option<&BTreeMap<String, EnvValue>>,
    node: Option<BTreeMap<String, EnvValue>>,
) -> Option<BTreeMap<String, EnvValue>> {
    let merged = match (global, node) {
        (None, None) => return None,
        (None, Some(node)) => node,
        (Some(global), None) => global.clone(),
        (Some(global), Some(node)) => {
            let mut merged = global.clone();
            // Per-node entries override global ones on key conflict.
            merged.extend(node);
            merged
        }
    };
    // Normalize an empty result to `None` regardless of which side was empty.
    (!merged.is_empty()).then_some(merged)
}

/// Fail if any YAML mapping in `buf` repeats a key.
///
/// YAML forbids duplicate keys, but `serde_yaml`'s typed deserializer hands a
/// repeated key to a map field (`inputs`, `env`, ...) as a second insert, so
/// the last entry silently wins: a copy-pasted `image:` input line would drop
/// the first subscription without any error. `serde_yaml::Value` does reject
/// them, naming the key and its location, so parse `buf` into it as a check.
/// Struct fields already reject duplicates on their own, so this only adds
/// errors for map-valued fields.
///
/// [`DescriptorExt::parse`], module loading, node manifests and user type
/// files call this already; call it when deserializing other YAML that users
/// write (such as a single node) directly.
///
/// ```
/// use dora_core::descriptor::reject_duplicate_keys;
///
/// let yaml = b"id: sink\npath: ./sink\ninputs:\n  image: cam/img\n  image: dora/timer/millis/20\n";
/// let err = reject_duplicate_keys(yaml).unwrap_err();
/// assert!(err.to_string().contains(r#"duplicate entry with key "image""#));
///
/// reject_duplicate_keys(b"id: sink\npath: ./sink\n").unwrap();
/// ```
pub fn reject_duplicate_keys(buf: &[u8]) -> eyre::Result<()> {
    serde_yaml::from_slice::<serde_yaml::Value>(buf)?;
    Ok(())
}

/// The keys an input's long form (`source:` plus options) may set.
///
/// `dora_message::config::Input` decodes tolerantly, so that an older node or
/// daemon ignores an option a newer 1.x adds; this list is what a user's own
/// file is held to.
const INPUT_OPTION_KEYS: &[&str] = &["source", "queue_size", "input_timeout", "queue_policy"];

/// Rejects an unknown key in the long form of any input of a dataflow
/// document (`nodes:`, as in a dataflow or module file).
///
/// `Input` deserializes tolerantly, because the same decoder reads the inputs
/// a daemon hands a node and those must survive version skew. In a file a
/// user wrote, though, a misnamed option such as `queue_len: 1` would be
/// silently dropped and the input would run with the default it was meant to
/// override, so files are checked here. [`DescriptorExt::parse`] and module
/// loading call this already.
///
/// ```
/// use dora_core::descriptor::reject_unknown_input_options;
///
/// let yaml = b"nodes:\n  - id: sink\n    path: ./sink\n    inputs:\n      tick:\n        source: dora/timer/millis/10\n        queue_len: 1\n";
/// let err = reject_unknown_input_options(yaml).unwrap_err();
/// assert!(err.to_string().contains("unknown option `queue_len`"));
///
/// reject_unknown_input_options(b"nodes:\n  - id: sink\n    path: ./sink\n").unwrap();
/// ```
pub fn reject_unknown_input_options(buf: &[u8]) -> eyre::Result<()> {
    let document: serde_yaml::Value = serde_yaml::from_slice(buf)?;
    let Some(nodes) = document.get("nodes").and_then(|nodes| nodes.as_sequence()) else {
        return Ok(());
    };
    nodes.iter().try_for_each(check_node_input_options)
}

/// [`reject_unknown_input_options`] for a single node mapping, as written for
/// `dora node add` or `dora node replace`.
pub fn reject_unknown_node_input_options(buf: &[u8]) -> eyre::Result<()> {
    check_node_input_options(&serde_yaml::from_slice(buf)?)
}

fn check_node_input_options(node: &serde_yaml::Value) -> eyre::Result<()> {
    let id = node.get("id").and_then(|id| id.as_str()).unwrap_or("?");
    check_inputs(node, &format!("node `{id}`"))?;
    if let Some(operator) = node.get("operator") {
        check_inputs(operator, &format!("node `{id}`"))?;
    }
    if let Some(operators) = node.get("operators").and_then(|ops| ops.as_sequence()) {
        for operator in operators {
            let op_id = operator.get("id").and_then(|id| id.as_str()).unwrap_or("?");
            check_inputs(operator, &format!("node `{id}`, operator `{op_id}`"))?;
        }
    }
    Ok(())
}

fn check_inputs(owner: &serde_yaml::Value, location: &str) -> eyre::Result<()> {
    let Some(inputs) = owner.get("inputs").and_then(|inputs| inputs.as_mapping()) else {
        return Ok(());
    };
    for (input_id, input) in inputs {
        let Some(options) = input.as_mapping() else {
            continue;
        };
        for key in options.keys() {
            let key = key.as_str().unwrap_or("?");
            if !INPUT_OPTION_KEYS.contains(&key) {
                bail!(
                    "{location}: input `{}`: unknown option `{key}`, expected one of {}",
                    input_id.as_str().unwrap_or("?"),
                    INPUT_OPTION_KEYS
                        .iter()
                        .map(|k| format!("`{k}`"))
                        .collect::<Vec<_>>()
                        .join(", "),
                );
            }
        }
    }
    Ok(())
}

/// Async counterpart of [`DescriptorExt::blocking_read`]: read a descriptor
/// from the YAML file at `path` and [`parse`](DescriptorExt::parse) it.
///
/// Like `blocking_read`, this only reads and deserializes — it neither expands
/// modules nor validates the dataflow (use [`DescriptorExt::check`] for that).
pub async fn read_as_descriptor(path: &Path) -> eyre::Result<Descriptor> {
    let buf = tokio::fs::read(path)
        .await
        .context("failed to open given file")?;
    Descriptor::parse(buf)
}

/// Returns `true` if `source` is an `http://` or `https://` URL.
///
/// This is the trust boundary that decides whether a node `path` is fetched as
/// a remote download (and, for hub artifacts, checksum-verified) versus
/// resolved as a local filesystem path. The match is on the literal scheme
/// prefix and is **case-sensitive**: an upper-cased scheme such as `HTTPS://`
/// is treated as a path, not a URL. Schemes other than HTTP(S) (e.g. `ftp://`,
/// `s3://`, `file://`) are likewise not considered URLs here.
///
/// ```
/// use dora_core::descriptor::source_is_url;
///
/// assert!(source_is_url("https://example.com/node"));
/// assert!(source_is_url("http://example.com/node"));
///
/// assert!(!source_is_url("./build/my_node"));
/// assert!(!source_is_url("/usr/bin/my_node"));
/// assert!(!source_is_url("s3://bucket/key"));
/// assert!(!source_is_url("HTTPS://example.com/node")); // case-sensitive
/// ```
pub fn source_is_url(source: &str) -> bool {
    source.starts_with("https://") || source.starts_with("http://")
}

/// Resolve a node's executable `source` to an absolute path.
///
/// An extensionless `source` gets the platform executable extension. The path
/// is then searched, in order:
///
/// 1. under `working_dir` (the dataflow's directory),
/// 2. the `uv`-managed environment, when `uv` is on the host,
/// 3. the ambient system `$PATH`.
///
/// The resolved path is absolutized but symlinks are **not** resolved (the
/// binary is spawned at the path it was found). Unlike
/// [`resolve_path_confined`], this has an ambient-`$PATH` fallback and does not
/// confine the result to any root — it is the resolution used for local,
/// trusted dataflow files, whereas confined resolution is for untrusted `hub:`
/// nodes.
pub fn resolve_path(source: &str, working_dir: &Path) -> Result<PathBuf> {
    let path = with_exe_extension(source);

    // Search path within current working directory. A folder that cannot be
    // spawned must not shadow the uv/`$PATH` lookup (see `is_spawnable`).
    let joined = working_dir.join(&path);
    if is_spawnable(&joined) {
        absolutize_preserving_symlinks(&joined)
    // Otherwise resolve against the `uv`-managed environment first (when `uv`
    // is available), then fall back to the system `$PATH`.
    } else if which::which("uv").is_ok() {
        or_on_system_path(resolve_path_via_uv(&path), &path)
    } else if let Ok(abs_path) = which::which(&path) {
        Ok(abs_path)
    } else {
        bail!("Could not find source path {}", path.display())
    }
}

/// Whether a node path found on disk can be spawned.
///
/// A folder named like the executable (often a Python package's source, next
/// to the console script that `pip install -e` puts on `$PATH`) cannot be, so
/// it must not count as found. The exception is a folder with a
/// `__main__.py`: under `--uv` it is spawned as `uv run <folder>`, which runs
/// that file.
fn is_spawnable(path: &Path) -> bool {
    path.is_file() || path.join("__main__.py").is_file()
}

/// `source` with the platform's executable extension when it has none.
fn with_exe_extension(source: &str) -> PathBuf {
    let path = Path::new(source);
    if path.extension().is_none() {
        path.with_extension(EXE_EXTENSION)
    } else {
        path.to_owned()
    }
}

/// [`resolve_path`] for a node's `path`. A node with a `path_fallback` (module
/// expansion sets it to the name a bare module node `path:` was written as,
/// #3826) runs the file at `path` if there is one, so a file next to the
/// module wins, and else the fallback, looked up like a top-level `path`. A
/// folder at `path` (often a Python package's source, named like its console
/// script) is not a file, so the fallback is used. `path` itself is not looked
/// up in uv or on `$PATH` then, where a relative `modules/tool` would be found
/// from the current directory instead.
pub fn resolve_node_path(
    path: &str,
    fallback: Option<&str>,
    working_dir: &Path,
) -> Result<PathBuf> {
    let Some(fallback) = fallback else {
        return resolve_path(path, working_dir);
    };
    let local = working_dir.join(with_exe_extension(path));
    if local.is_file() {
        return absolutize_preserving_symlinks(&local);
    }
    resolve_path(fallback, working_dir).wrap_err_with(|| {
        format!("Could not find source path {path}, nor its `path_fallback` `{fallback}`")
    })
}

/// Returns `descriptor` as nodes and the CLI receive it (`NodeConfig`,
/// `DataflowInfo`): without `path_fallback`, which they never read, and which
/// a node or CLI built with an older dora rejects as an unknown field.
pub fn without_path_fallback(descriptor: &Descriptor) -> Descriptor {
    let mut descriptor = descriptor.clone();
    for node in &mut descriptor.nodes {
        node.path_fallback = None;
    }
    descriptor
}

/// Fall back to the ambient `$PATH` when the `uv` lookup failed. If the binary
/// is not on `$PATH` either, the error names both searches, with the `uv`
/// failure as its cause.
///
/// `uv run` fails for reasons unrelated to the binary (a project whose
/// dependencies do not resolve, no network, no `which` binary on the host),
/// and none of those should hide a binary that `$PATH` provides.
fn or_on_system_path(uv_result: Result<PathBuf>, path: &Path) -> Result<PathBuf> {
    uv_result.or_else(|uv_err| {
        which::which(path).map_err(|_| {
            uv_err.wrap_err(format!(
                "Could not find source path {} in the uv environment or on $PATH",
                path.display()
            ))
        })
    })
}

/// Resolve a hub node's entrypoint under **confined** rules (spec §11): the
/// executable may only come from the node's own working directory
/// (`<clone>/<subdir>`) or its managed Python environment. There is no
/// ambient-`$PATH` fallback — a typo or missing console script fails loudly
/// instead of silently running a host binary — and the resolved path is
/// canonicalized and checked to stay inside those roots, so a symlink
/// escaping the working dir is rejected rather than followed.
pub fn resolve_path_confined(
    source: &str,
    working_dir: &Path,
    python_env_dir: Option<&Path>,
) -> Result<PathBuf> {
    let path = Path::new(&source);
    let path = if path.extension().is_none() {
        path.with_extension(EXE_EXTENSION)
    } else {
        path.to_owned()
    };

    // a console script installed into the node's managed env
    if let Some(env_dir) = python_env_dir {
        let bin_dir = env_dir.join(if cfg!(windows) { "Scripts" } else { "bin" });
        let candidate = bin_dir.join(&path);
        if candidate.is_file() {
            return confine(&candidate, &bin_dir);
        }
    }

    // a file within the node's working dir (e.g. target/release/<bin>)
    let candidate = working_dir.join(&path);
    if is_spawnable(&candidate) {
        return confine(&candidate, working_dir);
    }

    bail!(
        "could not find `{}` in the node's working directory `{}`{} — \
         hub nodes resolve only within their own package (no $PATH fallback)",
        path.display(),
        working_dir.display(),
        python_env_dir
            .map(|env| format!(" or its managed environment `{}`", env.display()))
            .unwrap_or_default(),
    )
}

/// Canonicalize `candidate` and require it to stay under `root`.
fn confine(candidate: &Path, root: &Path) -> Result<PathBuf> {
    let resolved = candidate
        .canonicalize()
        .with_context(|| format!("failed to canonicalize `{}`", candidate.display()))?;
    let root = root
        .canonicalize()
        .with_context(|| format!("failed to canonicalize `{}`", root.display()))?;
    if !resolved.starts_with(&root) {
        bail!(
            "entrypoint `{}` resolves outside the node's directory `{}` \
             (symlink escape?) — refusing to run it",
            resolved.display(),
            root.display()
        );
    }
    Ok(resolved)
}

/// Make an existing executable path absolute WITHOUT following symlinks.
///
/// Deliberately not `canonicalize()`: that resolves symlinks, and a
/// virtualenv's `bin/python` is a symlink whose *location* is what
/// CPython uses to discover `pyvenv.cfg`. Resolving it before exec runs
/// the base interpreter with no venv, so imports that work in a shell
/// fail under dora (dora-rs/dora#2918). `path::absolute` only prepends
/// the cwd and drops `.` components; symlinks and `..` are left for the
/// kernel to resolve at exec time, which matches shell behavior.
///
/// Errors if the path does not exist (`exists()` traverses symlinks, so
/// a dangling link counts as missing — same outcome canonicalize gave).
/// Shared by every [`resolve_path`] branch so the no-symlink-resolution
/// contract cannot regress in one branch while the tests exercise
/// another.
fn absolutize_preserving_symlinks(path: &Path) -> Result<PathBuf> {
    if !path.exists() {
        bail!("path {} does not exist", path.display());
    }
    std::path::absolute(path)
        .with_context(|| format!("failed to make path {} absolute", path.display()))
}

/// Resolve `path` against the `uv`-managed environment by running
/// `uv run which <path>`, returning an absolute path.
///
/// Unlike a fire-and-forget spawn, this waits for the child, checks its
/// exit status (so a missing binary surfaces as an error), and verifies
/// the captured location exists — without resolving symlinks, which
/// would reintroduce the venv bypass fixed for the working-dir branch
/// (dora-rs/dora#2918).
fn resolve_path_via_uv(path: &Path) -> Result<PathBuf> {
    let which = if cfg!(windows) { "where" } else { "which" };
    let output = Command::new("uv")
        .arg("run")
        .arg(which)
        .arg(path)
        .output()
        .with_context(|| format!("failed to run `uv run {which}`"))?;
    if !output.status.success() {
        bail!("Could not find source path {} within uv", path.display());
    }
    // `which`/`where` may emit multiple matches; the first line is the
    // resolved binary.
    let stdout = String::from_utf8_lossy(&output.stdout);
    let resolved = stdout
        .lines()
        .map(str::trim)
        .find(|line| !line.is_empty())
        .ok_or_else(|| eyre::eyre!("`uv run {which} {}` produced no output", path.display()))?;
    absolutize_preserving_symlinks(Path::new(resolved))
        .with_context(|| format!("uv-resolved path {resolved} is not usable"))
}

/// Canonicalize the working dir for a dataflow, preferring an explicit
/// override over the dataflow file's parent directory.
///
/// When falling back to the dataflow's parent directory, returns the lexical parent
/// directory of the dataflow path as given, canonicalized — symlinks in the file
/// are not resolved, so the project root matches where the entrypoint was invoked
/// rather than the target's location.
pub fn canonicalize_working_dir(
    override_: Option<&Path>,
    dataflow_path: &Path,
) -> eyre::Result<PathBuf> {
    match override_ {
        Some(p) => dunce::canonicalize(p)
            .with_context(|| format!("failed to canonicalize working_dir `{}`", p.display())),
        None => {
            let parent = dataflow_path
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or_else(|| Path::new("."));
            dunce::canonicalize(parent).with_context(|| {
                format!(
                    "failed to canonicalize dataflow parent directory `{}`",
                    parent.display()
                )
            })
        }
    }
}

/// Classification of a [`Node`] by which of its mutually exclusive
/// implementation fields is set.
pub trait NodeExt {
    /// Determine the node's [`NodeKind`].
    ///
    /// A node must set **exactly one** of `path`, `operators`, `operator`,
    /// `ros2`, or `module`; this returns an error if none or more than one is
    /// set. A node carrying an unresolved `hub:` reference is also rejected —
    /// `hub:` is desugared into a concrete node earlier in the build, so
    /// reaching `kind` with one still present means resolution was skipped.
    fn kind(&self) -> eyre::Result<NodeKind<'_>>;
}

impl NodeExt for Node {
    fn kind(&self) -> eyre::Result<NodeKind<'_>> {
        if self.hub.is_some() && self.path.is_none() {
            // `hub:` is desugared into a concrete git node by `dora build` /
            // `dora run` / `dora validate` before any kind dispatch — an
            // unresolved reference reaching this point means a flow that
            // skipped resolution
            eyre::bail!(
                "node `{}` uses an unresolved `hub:` reference — run `dora build` \
                 first (`dora start` requires a prior build for hub nodes)",
                self.id
            );
        }
        match (
            &self.path,
            &self.operators,
            &self.operator,
            &self.ros2,
            &self.module,
        ) {
            (None, None, None, None, None) => {
                eyre::bail!(
                    "node `{}` requires a `path`, `operators`, `operator`, `ros2`, or `module` field",
                    self.id
                )
            }
            (None, None, Some(operator), None, None) => Ok(NodeKind::Operator(operator)),
            (None, Some(runtime), None, None, None) => Ok(NodeKind::Runtime(runtime)),
            (Some(path), None, None, None, None) => Ok(NodeKind::Standard(path)),
            (None, None, None, Some(ros2), None) => Ok(NodeKind::Ros2Bridge(ros2)),
            (None, None, None, None, Some(module)) => Ok(NodeKind::Module(module)),
            _ => {
                eyre::bail!(
                    "node `{}` has multiple exclusive fields set, only one of `path`, `operators`, `operator`, `ros2`, and `module` is allowed",
                    self.id
                )
            }
        }
    }
}

/// The implementation kind of a [`Node`], returned by [`NodeExt::kind`].
///
/// Each variant borrows the one exclusive field that was set on the node.
#[derive(Debug)]
pub enum NodeKind<'a> {
    /// A custom node run from an executable `path`.
    Standard(&'a String),
    /// A dora runtime node hosting one or more in-process `operators`.
    Runtime(&'a RuntimeNode),
    /// A node defined by a single inline `operator`.
    Operator(&'a SingleOperatorDefinition),
    /// A ROS2 bridge node.
    Ros2Bridge(&'a Ros2BridgeConfig),
    /// A `module` (sub-dataflow) reference — must be expanded before resolution.
    Module(&'a String),
}

#[cfg(test)]
mod tests {
    /// The `DORA_ROS2_BRIDGE_CONFIG` a resolved bridge node is spawned with.
    fn resolved_bridge_config(yaml: &str) -> Ros2BridgeConfig {
        let descriptor: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let resolved = descriptor
            .resolve_aliases_and_set_defaults()
            .expect("resolve");
        let node = resolved.values().next().expect("one node");
        let CoreNodeKind::Custom(custom) = &node.kind else {
            panic!("ros2 bridge must resolve to a custom node");
        };
        let Some(EnvValue::String(json)) = custom
            .envs
            .as_ref()
            .and_then(|envs| envs.get("DORA_ROS2_BRIDGE_CONFIG"))
        else {
            panic!("bridge node must carry DORA_ROS2_BRIDGE_CONFIG");
        };
        serde_json::from_str(json).expect("bridge config round-trips")
    }

    /// A single-topic subscribe bridge must bind to the declared `pose`, not to
    /// the topic-derived `turtle1_pose` the bridge would otherwise fall back to
    /// — nothing is wired to that id, so every message would be dropped.
    #[test]
    fn single_topic_subscribe_binds_the_declared_output() {
        let config = resolved_bridge_config(
            "\
nodes:
  - id: pose_bridge
    ros2:
      topic: /turtle1/pose
      message_type: turtlesim/Pose
      direction: subscribe
    outputs:
      - pose
",
        );
        let topics = config
            .topics
            .expect("single topic is resolved to a mapping");
        assert_eq!(topics.len(), 1);
        assert_eq!(topics[0].topic, "/turtle1/pose");
        assert_eq!(topics[0].output.as_deref(), Some("pose"));
        assert_eq!(config.topic, None, "the unresolved form must not survive");
    }

    #[test]
    fn single_topic_publish_binds_the_declared_input() {
        let config = resolved_bridge_config(
            "\
nodes:
  - id: cmd_bridge
    ros2:
      topic: /turtle1/cmd_vel
      message_type: geometry_msgs/Twist
      direction: publish
    inputs:
      cmd_vel: planner/cmd_vel
",
        );
        let topics = config
            .topics
            .expect("single topic is resolved to a mapping");
        assert_eq!(topics[0].input.as_deref(), Some("cmd_vel"));
    }

    /// Multi-topic configs already carry their mapping and must pass through.
    #[test]
    fn multi_topic_config_is_left_alone() {
        let config = resolved_bridge_config(
            "\
nodes:
  - id: turtle_bridge
    ros2:
      topics:
        - topic: /turtle1/pose
          message_type: turtlesim/Pose
          direction: subscribe
          output: pose
    outputs:
      - pose
",
        );
        let topics = config.topics.expect("topics survive resolution");
        assert_eq!(topics[0].output.as_deref(), Some("pose"));
    }

    /// Resolution, not just validation, has to reject an unresolvable mapping:
    /// `dora start` resolves through the coordinator without running
    /// `check_dataflow`, so a guard that lives only in the validator would let
    /// the bridge bind to a port nothing is wired to.
    #[test]
    fn ambiguous_single_topic_is_rejected_during_resolution() {
        let descriptor: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: pose_bridge
    ros2:
      topic: /turtle1/pose
      message_type: turtlesim/Pose
      direction: subscribe
    outputs:
      - pose
      - log
",
        )
        .expect("parse");
        let err = descriptor
            .resolve_aliases_and_set_defaults()
            .expect_err("an ambiguous port mapping must not resolve")
            .to_string();
        assert!(
            err.contains("no unambiguous output") && err.contains("turtle1_pose"),
            "error should explain the ambiguity, got: {err}"
        );
    }

    /// Setting both `topic:` and `topics:` is rejected downstream by the bridge
    /// ("exactly one of `topic` or `topics`"). Resolution must leave the list
    /// alone rather than overwrite it and turn that into a silent drop.
    #[test]
    fn single_topic_rewrite_never_overwrites_an_explicit_topics_list() {
        let config = resolved_bridge_config(
            "\
nodes:
  - id: bridge
    ros2:
      topic: /turtle1/pose
      message_type: turtlesim/Pose
      direction: subscribe
      topics:
        - topic: /turtle1/other
          message_type: turtlesim/Pose
          direction: subscribe
          output: pose
    outputs:
      - pose
",
        );
        assert_eq!(config.topic.as_deref(), Some("/turtle1/pose"));
        let topics = config.topics.expect("the explicit list survives");
        assert_eq!(topics.len(), 1);
        assert_eq!(topics[0].topic, "/turtle1/other");
    }

    /// dora-rs/dora#2920: the command-line flag beats the descriptor in
    /// BOTH directions, and its absence beats neither.
    ///
    /// The third state matters: if "flag omitted" meant `false`, a YAML
    /// `exit_when_nodes_finish: true` would be overridden on every
    /// invocation, and since `dora run` and `dora start` are the only
    /// ways to start a dataflow, the descriptor field could never take
    /// effect at all.
    #[test]
    fn exit_when_nodes_finish_override_semantics() {
        use super::DescriptorExt;

        let parse = |yaml: &str| -> Descriptor { serde_yaml::from_str(yaml).expect("parse") };
        let with_setting = "exit_when_nodes_finish: true\nnodes:\n  - id: a\n    path: ./a\n";
        let without = "nodes:\n  - id: a\n    path: ./a\n";

        // Omitted: the descriptor decides, either way.
        let mut d = parse(with_setting);
        d.apply_exit_when_nodes_finish(None);
        assert_eq!(
            d.exit_when_nodes_finish,
            Some(true),
            "omitting the flag must not silently disable a policy the \
             dataflow file asked for"
        );

        let mut d = parse(without);
        d.apply_exit_when_nodes_finish(None);
        assert_eq!(d.exit_when_nodes_finish, None, "and must not invent one");

        // Given: it wins, including against an opposite descriptor value.
        let mut d = parse(with_setting);
        d.apply_exit_when_nodes_finish(Some(false));
        assert_eq!(
            d.exit_when_nodes_finish,
            Some(false),
            "`--exit-when-nodes-finish=false` must be able to turn OFF a \
             policy the dataflow file turned on"
        );

        let mut d = parse(without);
        d.apply_exit_when_nodes_finish(Some(true));
        assert_eq!(d.exit_when_nodes_finish, Some(true));
    }

    use super::*;
    use dora_message::descriptor::{GitRepoRev, NodeSource};
    use std::collections::BTreeSet;

    fn env(pairs: &[(&str, &str)]) -> BTreeMap<String, EnvValue> {
        pairs
            .iter()
            .map(|(k, v)| (k.to_string(), EnvValue::String(v.to_string())))
            .collect()
    }

    #[test]
    fn merge_env_returns_none_when_both_absent() {
        assert!(merge_env(None, None).is_none());
    }

    #[test]
    fn merge_env_keeps_per_node_when_no_global() {
        let node_env = env(&[("A", "1")]);
        let merged = merge_env(None, Some(node_env.clone())).unwrap();
        assert_eq!(merged, node_env);
    }

    #[test]
    fn merge_env_keeps_global_when_no_per_node() {
        let global = env(&[("A", "1")]);
        let merged = merge_env(Some(&global), None).unwrap();
        assert_eq!(merged, global);
    }

    #[test]
    fn merge_env_normalizes_empty_node_map_to_none() {
        // A node that declares `env: {}` with no dataflow-level env must
        // resolve to `None`, not `Some({})`, matching the documented contract
        // (and the `(Some(empty), None)` arm) so the resolved node serializes
        // without an empty `env:` map.
        assert!(merge_env(None, Some(env(&[]))).is_none());
    }

    #[test]
    fn merge_env_normalizes_empty_global_and_node_maps_to_none() {
        assert!(merge_env(Some(&env(&[])), Some(env(&[]))).is_none());
        assert!(merge_env(Some(&env(&[])), None).is_none());
    }

    #[test]
    fn merge_env_per_node_overrides_global_on_conflict() {
        let global = env(&[("A", "global"), ("B", "global")]);
        let node_env = env(&[("A", "node"), ("C", "node")]);
        let merged = merge_env(Some(&global), Some(node_env)).unwrap();
        assert_eq!(merged.get("A"), Some(&EnvValue::String("node".into())));
        assert_eq!(merged.get("B"), Some(&EnvValue::String("global".into())));
        assert_eq!(merged.get("C"), Some(&EnvValue::String("node".into())));
    }

    fn resolved_input_mapping<'a>(
        resolved: &'a BTreeMap<NodeId, ResolvedNode>,
        node: &str,
        input: &str,
    ) -> &'a InputMapping {
        let node = resolved
            .get(&NodeId::from(node.to_string()))
            .expect("node resolved");
        let inputs = match &node.kind {
            CoreNodeKind::Custom(n) => &n.run_config.inputs,
            CoreNodeKind::Runtime(_) => panic!("expected custom node"),
        };
        &inputs
            .get(&DataId::from(input.to_string()))
            .expect("input present")
            .mapping
    }

    #[test]
    fn add_node_prefixes_single_operator_producer_input_via_topology() {
        // A node added to a running dataflow via `AddNode` is resolved against a
        // single-node descriptor. If its input references an existing
        // single-`operator:` producer, the `op/` output prefix that
        // whole-descriptor resolution applies must still be added — sourced
        // from the surrounding topology — or the node subscribes to an output
        // name nobody publishes and silently receives no data (#2877).
        let topology: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: producer
    operator:
      python: producer.py
      outputs:
        - result
",
        )
        .expect("parse topology");

        let added: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: consumer
    path: consumer
    inputs:
      reading: producer/result
",
        )
        .expect("parse added node");

        // With the topology the input is prefixed to the operator-qualified
        // output name the runtime actually publishes under (`op/result`).
        let resolved = resolve_aliases_and_set_defaults_in_topology(&added, &topology.nodes)
            .expect("resolve in topology");
        match resolved_input_mapping(&resolved, "consumer", "reading") {
            InputMapping::User(m) => {
                assert_eq!(m.source, NodeId::from("producer".to_string()));
                assert_eq!(m.output, DataId::from("op/result".to_string()));
            }
            other => panic!("expected user mapping, got {other:?}"),
        }

        // Contrast: with no topology the producer is not in scope at all, so
        // there is nothing to key the rewrite off and the name stays bare.
        // That is the correct answer for the inputs given — which is exactly
        // why the `AddNode` path had to stop resolving in isolation.
        let resolved_isolated = added
            .resolve_aliases_and_set_defaults()
            .expect("resolve isolated");
        match resolved_input_mapping(&resolved_isolated, "consumer", "reading") {
            InputMapping::User(m) => {
                assert_eq!(m.output, DataId::from("result".to_string()));
            }
            other => panic!("expected user mapping, got {other:?}"),
        }
    }

    /// The operator subtree must survive resolution. The `Runtime`/`Operator`
    /// arms move `node.operators` / `node.operator` out with `take()`, which
    /// is only sound because `ResolvedNode::from_node` never reads those
    /// fields. Pin that invariant: a regression that consumed the subtree
    /// before building the `CoreNodeKind`, or a new `ResolvedNode` field
    /// sourced from `node.operator` after the take (which would compile and
    /// silently read `None`), surfaces here as a missing operator.
    #[test]
    fn resolve_preserves_operator_subtree() {
        let desc: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: runtime_node
    operators:
      - id: op_a
        python: a.py
        outputs:
          - out_a
  - id: operator_node
    operator:
      python: b.py
      outputs:
        - out_b
",
        )
        .expect("parse");

        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");

        // A `runtime:` (operators) node keeps every declared operator.
        match &resolved[&NodeId::from("runtime_node".to_string())].kind {
            CoreNodeKind::Runtime(rt) => {
                let ids: Vec<_> = rt.operators.iter().map(|o| o.id.to_string()).collect();
                assert_eq!(ids, ["op_a"], "runtime operators must survive resolution");
            }
            other => panic!("expected Runtime kind, got {other:?}"),
        }

        // A single-`operator:` node resolves to a one-operator runtime,
        // defaulting the operator id to `op`.
        match &resolved[&NodeId::from("operator_node".to_string())].kind {
            CoreNodeKind::Runtime(rt) => {
                assert_eq!(
                    rt.operators.len(),
                    1,
                    "the operator must survive resolution"
                );
                assert_eq!(rt.operators[0].id.to_string(), SINGLE_OPERATOR_DEFAULT_ID);
            }
            other => panic!("expected Runtime kind, got {other:?}"),
        }
    }

    #[test]
    fn topology_lookup_prefers_the_node_being_added_over_a_same_id_topology_entry() {
        // The lookup chains topology nodes *before* `desc`'s own, so a node id
        // present in both resolves against the copy being added rather than a
        // stale topology entry. Unreachable through `AddNode` today (duplicate
        // ids are rejected up front and `RemoveNode` prunes the stored
        // descriptor), but the precedence should not depend on that.
        let topology: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: producer
    operator:
      id: stale
      python: producer.py
      outputs:
        - result
",
        )
        .expect("parse topology");

        let added: Descriptor = serde_yaml::from_str(
            "\
nodes:
  - id: producer
    operator:
      id: fresh
      python: producer.py
      outputs:
        - result
  - id: consumer
    path: consumer
    inputs:
      reading: producer/result
",
        )
        .expect("parse added nodes");

        let resolved = resolve_aliases_and_set_defaults_in_topology(&added, &topology.nodes)
            .expect("resolve in topology");
        match resolved_input_mapping(&resolved, "consumer", "reading") {
            InputMapping::User(m) => {
                assert_eq!(m.output, DataId::from("fresh/result".to_string()));
            }
            other => panic!("expected user mapping, got {other:?}"),
        }
    }

    #[test]
    fn descriptor_global_env_parses_from_yaml() {
        // Verify the new top-level `env:` field parses and the resolver
        // hands merged envs to every node with per-node keys winning.
        let yaml = r#"
env:
  RUST_LOG: info
  OTEL_ENDPOINT: http://collector:4317
nodes:
  - id: a
    path: ./a
    env:
      RUST_LOG: debug
  - id: b
    path: ./b
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");

        let a = resolved.get(&NodeId::from("a".to_string())).unwrap();
        let a_env = a.env.as_ref().expect("node a inherits env");
        // Per-node RUST_LOG=debug wins over global RUST_LOG=info.
        assert_eq!(
            a_env.get("RUST_LOG"),
            Some(&EnvValue::String("debug".into()))
        );
        // Global key not overridden on node a is still visible.
        assert_eq!(
            a_env.get("OTEL_ENDPOINT"),
            Some(&EnvValue::String("http://collector:4317".into()))
        );

        let b = resolved.get(&NodeId::from("b".to_string())).unwrap();
        let b_env = b.env.as_ref().expect("node b inherits global env");
        assert_eq!(
            b_env.get("RUST_LOG"),
            Some(&EnvValue::String("info".into()))
        );
        assert_eq!(
            b_env.get("OTEL_ENDPOINT"),
            Some(&EnvValue::String("http://collector:4317".into()))
        );
    }

    #[test]
    fn invalid_operator_id_prefix_errors_instead_of_panicking() {
        // A single-operator node whose `operator.id` contains a character
        // outside the `DataId` set (here a space) is accepted at parse time
        // (`OperatorId` is unvalidated). When another node references its
        // output, the resolver prefixes the output with the operator id. That
        // used to build the qualified id via `DataId::from`, which panics on
        // invalid characters and aborted `dora check`/`graph`/`build`. It must
        // now surface as a clean `Err` instead.
        let yaml = r#"
nodes:
  - id: producer
    operator:
      id: "bad id"
      python: op.py
      outputs: [result]
  - id: consumer
    path: ./consumer
    inputs:
      x: producer/result
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let result = desc.resolve_aliases_and_set_defaults();
        assert!(result.is_err(), "expected a clean descriptor error, got Ok");
    }

    #[test]
    fn resolve_path_errors_for_nonexistent_binary() {
        // Regression for #2016: the `uv` fallback previously spawned
        // `uv run which <path>` fire-and-forget and returned the original
        // (relative) path even when the binary did not exist. A missing
        // binary must surface as an `Err`, and any successful resolution
        // must be an absolute path.
        let working_dir = std::env::current_dir().expect("cwd");
        let result = resolve_path("dora_nonexistent_binary_2016_regression", &working_dir);
        assert!(
            result.is_err(),
            "expected Err for a binary that exists nowhere, got {result:?}"
        );
    }

    /// dora-rs/dora#2918: resolving a node path must NOT follow symlinks.
    ///
    /// A virtualenv's `bin/python` is a symlink to the base interpreter,
    /// and CPython's venv discovery hinges on that: it looks for
    /// `pyvenv.cfg` relative to the path it was *invoked* as, not the
    /// symlink's target. Canonicalizing before exec therefore runs the
    /// base interpreter with no venv — imports that work in a shell
    /// (`.venv/bin/python -c "import numpy"`) fail under dora with
    /// `ModuleNotFoundError`.
    #[test]
    #[cfg(unix)]
    fn resolve_path_preserves_symlinks() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let target = tmp.path().join("base-interpreter.bin");
        std::fs::write(&target, b"x").unwrap();
        let link = tmp.path().join("venv-python.bin");
        std::os::unix::fs::symlink(&target, &link).unwrap();

        // relative source resolved against the working dir
        let resolved = resolve_path("venv-python.bin", tmp.path()).unwrap();
        assert!(resolved.is_absolute());
        assert!(
            resolved.ends_with("venv-python.bin"),
            "resolve_path followed the symlink: {} — venv discovery \
             (pyvenv.cfg) is keyed off the symlink location, so execing \
             the target bypasses the venv",
            resolved.display()
        );

        // absolute source (the shape from the issue: `path: /…/.venv/bin/python`)
        let resolved = resolve_path(link.to_str().unwrap(), Path::new("/")).unwrap();
        assert!(
            resolved.ends_with("venv-python.bin"),
            "absolute symlink path was canonicalized: {}",
            resolved.display()
        );

        // `..` components survive too: they are resolved by the kernel at
        // exec time, AFTER any symlinked directories — which is the
        // shell-matching semantic. A lexical "cleanup" that collapses
        // them would resolve differently through symlinked dirs.
        std::fs::create_dir(tmp.path().join("sub")).unwrap();
        let resolved = resolve_path("sub/../venv-python.bin", tmp.path()).unwrap();
        assert!(
            resolved.ends_with("sub/../venv-python.bin"),
            "`..` was normalized away: {}",
            resolved.display()
        );
    }

    /// A dangling symlink is "missing": `exists()` traverses the link, so
    /// resolution falls through to the uv/$PATH branches and ultimately
    /// errors — the same outcome the old `canonicalize()` failure gave.
    /// Pins the branch boundary so a switch to `symlink_metadata()`
    /// (which would treat the dangling link as present and exec a
    /// guaranteed-ENOENT path) doesn't slip in silently.
    #[test]
    #[cfg(unix)]
    fn resolve_path_treats_dangling_symlink_as_missing() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let link = tmp.path().join("dangling-2918-regression.bin");
        std::os::unix::fs::symlink(tmp.path().join("no-such-target"), &link).unwrap();

        let result = resolve_path("dangling-2918-regression.bin", tmp.path());
        assert!(
            result.is_err(),
            "a dangling symlink must not resolve (nothing on uv/$PATH matches \
             this name either), got {result:?}"
        );
    }

    /// A folder named like the executable is not the executable: on Unix
    /// (`EXE_EXTENSION` is empty) the source folder `talker` of a package
    /// whose console script is `talker` used to resolve to the folder, and
    /// spawn then failed with EACCES instead of finding the script.
    #[test]
    fn resolve_path_skips_a_directory_with_the_executable_name() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let name = format!(
            "dora-dir-not-exe-regression{}",
            std::env::consts::EXE_SUFFIX
        );
        std::fs::create_dir(tmp.path().join(&name)).unwrap();

        let result = resolve_path(&name, tmp.path());
        assert!(
            result.is_err(),
            "a directory must not resolve (nothing on uv/$PATH matches this \
             name either), got {result:?}"
        );
    }

    /// A folder with a `__main__.py` is still a node path: under `--uv` it is
    /// spawned as `uv run <folder>`, which runs that file.
    #[test]
    fn resolve_path_keeps_a_directory_with_a_main_py() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let name = format!("dora-main-py-dir{}", std::env::consts::EXE_SUFFIX);
        let dir = tmp.path().join(&name);
        std::fs::create_dir(&dir).unwrap();
        std::fs::write(dir.join("__main__.py"), "").unwrap();

        let resolved = resolve_path(&name, tmp.path()).unwrap();
        assert_eq!(resolved, absolutize_preserving_symlinks(&dir).unwrap());
    }

    /// `path_fallback` is internal, so a dataflow file must not set it, with
    /// or without modules. Only reading a file checks this: a descriptor that
    /// expansion already filled in (`dora build`'s session) keeps it.
    #[test]
    fn a_dataflow_file_cannot_set_path_fallback() {
        for yaml in [
            "nodes:\n  - id: x\n    path: tool\n    path_fallback: tool\n",
            "nodes:\n  - id: m\n    module: m.yml\n  - id: x\n    path: ./x\n    path_fallback: x\n",
        ] {
            let err = Descriptor::parse(yaml.as_bytes().to_vec()).unwrap_err();
            assert_eq!(
                format!("{err:#}"),
                "node `x` sets `path_fallback`, which is internal \
                 (module expansion sets it); remove it",
                "{yaml}"
            );
        }
        Descriptor::parse(b"nodes:\n  - id: x\n    path: tool\n".to_vec()).unwrap();
    }

    /// A repeated key in a map-valued field (`inputs`, `env`) must be an
    /// error. The typed deserializer would keep only the last entry, so a
    /// copy-pasted input line silently dropped the first subscription.
    #[test]
    fn a_dataflow_file_cannot_repeat_a_map_key() {
        for (yaml, key) in [
            (
                "nodes:\n  - id: x\n    path: tool\n    inputs:\n      image: cam/img\n      image: dora/timer/millis/20\n",
                "image",
            ),
            (
                "nodes:\n  - id: x\n    path: tool\n    env:\n      A: \"1\"\n      A: \"2\"\n",
                "A",
            ),
        ] {
            let err = Descriptor::parse(yaml.as_bytes().to_vec()).unwrap_err();
            let msg = format!("{err:#}");
            assert!(
                msg.contains(&format!("duplicate entry with key \"{key}\"")),
                "{yaml}: {msg}"
            );
        }
        let ok = Descriptor::parse(
            b"nodes:\n  - id: x\n    path: tool\n    inputs:\n      a: dora/timer/millis/20\n      b: dora/timer/millis/30\n"
                .to_vec(),
        )
        .unwrap();
        assert_eq!(ok.nodes[0].inputs.len(), 2);
    }

    #[test]
    fn path_fallbacks_survive_persistence_and_resolution() {
        let mut descriptor: Descriptor = serde_yaml::from_str(
            "nodes:\n  - id: module.worker\n    path: modules/worker\n    args: --keep\n",
        )
        .unwrap();
        let fallbacks = BTreeMap::from([("module.worker".parse().unwrap(), "worker".into())]);
        descriptor.nodes[0].path_fallback = Some("worker".into());
        let persisted = serde_json::to_vec(&descriptor).unwrap();
        let restored: Descriptor = serde_json::from_slice(&persisted).unwrap();
        assert_eq!(restored.path_fallbacks(), fallbacks);
        let nodes = restored.resolve_aliases_and_set_defaults().unwrap();
        let CoreNodeKind::Custom(node) = &nodes[&NodeId::from("module.worker".to_owned())].kind
        else {
            panic!("expected a custom node");
        };
        assert_eq!(node.path_fallback.as_deref(), Some("worker"));
        assert_eq!(node.args.as_deref(), Some("--keep"));
    }

    #[test]
    fn without_path_fallback_clears_it_on_every_node_only() {
        let nodes =
            "nodes:\n  - id: a\n    path: modules/a\n  - id: b\n    path: sub/b\n    args: --x\n";
        let with: Descriptor = serde_yaml::from_str(
            &nodes
                .replace(
                    "path: modules/a\n",
                    "path: modules/a\n    path_fallback: a\n",
                )
                .replace("path: sub/b\n", "path: sub/b\n    path_fallback: b\n"),
        )
        .unwrap();
        assert!(with.nodes.iter().all(|node| node.path_fallback.is_some()));
        let without: Descriptor = serde_yaml::from_str(nodes).unwrap();

        assert_eq!(
            serde_yaml::to_value(without_path_fallback(&with)).unwrap(),
            serde_yaml::to_value(&without).unwrap()
        );
    }

    /// #3826: inside a module in a subdirectory, a bare `path:` names either a
    /// file next to the module or, like a top-level `path:`, something found
    /// from the working directory, uv or `$PATH`. Expansion still points
    /// `path` at the module directory; the name as written is the fallback
    /// when no file is there.
    #[test]
    fn a_bare_module_node_path_falls_back_to_a_top_level_lookup() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let dir = tmp.path();
        std::fs::create_dir_all(dir.join("modules")).unwrap();
        std::fs::write(
            dir.join("modules/m.yml"),
            "module:\n  name: m\nnodes:\n  - id: worker\n    path: worker-3826\n",
        )
        .unwrap();
        let desc: Descriptor =
            serde_yaml::from_str("nodes:\n  - id: m\n    module: modules/m.yml\n").unwrap();
        // `resolve_path` appends `.exe` to an extensionless name on Windows.
        let file = format!("worker-3826{}", std::env::consts::EXE_SUFFIX);

        let missing = desc.check(dir).expect_err("no file anywhere");
        let missing = format!("{missing:?}");
        assert!(
            missing.contains("nor its `path_fallback` `worker-3826`"),
            "{missing}"
        );

        // Only the top-level lookup finds it: the node runs this file.
        std::fs::write(dir.join(&file), "").unwrap();
        desc.check(dir).unwrap();
        let expanded = desc.expand(dir).unwrap();
        let path = expanded.nodes[0].path.clone().unwrap();
        let fallback = expanded.nodes[0].path_fallback.as_deref();
        assert_eq!(Path::new(&path), Path::new("modules").join("worker-3826"));
        assert_eq!(fallback, Some("worker-3826"));
        assert_eq!(
            resolve_node_path(&path, fallback, dir).unwrap(),
            dir.join(&file)
        );

        // A file next to the module still wins, as on main.
        std::fs::write(dir.join("modules").join(&file), "").unwrap();
        assert_eq!(
            resolve_node_path(&path, fallback, dir).unwrap(),
            dir.join("modules").join(&file)
        );
    }

    /// A Python package shipped with a module often has a source folder named
    /// like its console script (`modules/my-node/`). A folder can't be run, so
    /// it must not stop the fallback lookup.
    #[test]
    fn a_folder_next_to_the_module_does_not_block_the_fallback() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let dir = tmp.path();
        let file = format!("my-node{}", std::env::consts::EXE_SUFFIX);
        std::fs::create_dir_all(dir.join("modules").join(&file)).unwrap();
        std::fs::write(dir.join(&file), "").unwrap();

        let path = Path::new("modules").join("my-node");
        assert_eq!(
            resolve_node_path(path.to_str().unwrap(), Some("my-node"), dir).unwrap(),
            dir.join(&file)
        );
    }

    #[test]
    fn resolve_path_confined_has_no_path_fallback() {
        let tmp = tempfile::tempdir().expect("tempdir");
        // `sh` exists on $PATH everywhere on unix — confined resolution must
        // NOT find it (spec §11: a typo or missing console script fails, it
        // never silently runs a host binary)
        let result = resolve_path_confined("sh", tmp.path(), None);
        assert!(result.is_err(), "expected Err, got {result:?}");

        // a real file in the working dir resolves
        let exe = if cfg!(windows) {
            "node.exe"
        } else {
            "node.bin"
        };
        std::fs::write(tmp.path().join(exe), b"x").unwrap();
        let resolved = resolve_path_confined(exe, tmp.path(), None).unwrap();
        assert!(resolved.is_absolute());

        // a managed-env console script resolves through the env's bin dir
        let env_dir = tmp.path().join("env");
        let bin_dir = env_dir.join(if cfg!(windows) { "Scripts" } else { "bin" });
        std::fs::create_dir_all(&bin_dir).unwrap();
        std::fs::write(bin_dir.join(exe), b"x").unwrap();
        let resolved =
            resolve_path_confined(exe, tmp.path().join("empty").as_path(), Some(&env_dir));
        assert!(resolved.is_ok(), "{resolved:?}");
    }

    /// Like [`resolve_path`], a folder named like the entrypoint (often the
    /// package source next to its console script) cannot be spawned, so it
    /// must fail resolution with the "could not find" error instead of
    /// resolving and failing at spawn with `Permission denied`.
    #[test]
    fn resolve_path_confined_skips_a_directory_with_the_entrypoint_name() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let name = format!("talker{}", std::env::consts::EXE_SUFFIX);
        std::fs::create_dir(tmp.path().join(&name)).unwrap();
        let env_dir = tmp.path().join("env");
        std::fs::create_dir_all(env_dir.join(if cfg!(windows) { "Scripts" } else { "bin" }))
            .unwrap();

        let err = resolve_path_confined(&name, tmp.path(), Some(&env_dir)).unwrap_err();
        assert!(
            format!("{err:#}").contains("could not find"),
            "unexpected error: {err:#}"
        );
    }

    /// A folder with a `__main__.py` still resolves, as it does for
    /// [`resolve_path`]: under `--uv` it is spawned as `uv run <folder>`.
    #[test]
    fn resolve_path_confined_keeps_a_directory_with_a_main_py() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let name = format!("talker{}", std::env::consts::EXE_SUFFIX);
        let dir = tmp.path().join(&name);
        std::fs::create_dir(&dir).unwrap();
        std::fs::write(dir.join("__main__.py"), "").unwrap();

        let resolved = resolve_path_confined(&name, tmp.path(), None).unwrap();
        assert_eq!(resolved, dir.canonicalize().unwrap());
    }

    #[cfg(unix)]
    #[test]
    fn resolve_path_confined_rejects_symlink_escape() {
        let tmp = tempfile::tempdir().expect("tempdir");
        let working_dir = tmp.path().join("work");
        std::fs::create_dir_all(&working_dir).unwrap();
        let outside = tmp.path().join("outside.bin");
        std::fs::write(&outside, b"x").unwrap();
        std::os::unix::fs::symlink(&outside, working_dir.join("escape.bin")).unwrap();
        let result = resolve_path_confined("escape.bin", &working_dir, None);
        assert!(
            result.is_err(),
            "a symlink pointing outside the working dir must be rejected, got {result:?}"
        );
        let msg = format!("{:#}", result.unwrap_err());
        assert!(msg.contains("outside"), "{msg}");
    }

    #[test]
    fn unresolved_hub_node_has_clear_kind_error() {
        let node: Node = serde_yaml::from_str("id: x\nhub: dora-yolo@^0.5\n").unwrap();
        let err = node.kind().unwrap_err();
        assert!(format!("{err}").contains("dora build"), "{err}");
    }

    #[test]
    fn resolve_path_via_uv_errors_for_nonexistent_binary() {
        // Pins the #2016 root cause directly on the `uv` branch. The buggy
        // code spawned `uv run which <path>` fire-and-forget and returned
        // `Ok(<relative path>)` regardless of the child's exit status, so a
        // missing binary was silently accepted. This branch only runs when
        // `uv` is installed (the only environment where the bug manifested),
        // so guard on its presence to keep the test meaningful where it can
        // actually discriminate the fix.
        if which::which("uv").is_err() {
            return;
        }
        let path = Path::new("dora_nonexistent_binary_2016_regression");
        let result = resolve_path_via_uv(path);
        assert!(
            result.is_err(),
            "expected Err from `uv run which` for a missing binary, got {result:?}"
        );
    }

    /// A failed `uv` lookup must not hide a binary that is on `$PATH`: with
    /// `uv` installed, `resolve_path` used to return the `uv` error as-is.
    #[test]
    #[cfg(unix)]
    fn failed_uv_lookup_falls_back_to_system_path() {
        let resolved = or_on_system_path(Err(eyre::eyre!("uv failed")), Path::new("sh"))
            .expect("`sh` is on $PATH");
        assert!(resolved.is_absolute(), "{}", resolved.display());

        let missing = Path::new("dora_nonexistent_binary_2016_regression");
        let err = or_on_system_path(Err(eyre::eyre!("uv failed")), missing).unwrap_err();
        assert!(err.to_string().contains("or on $PATH"), "{err:?}");
        assert_eq!(err.root_cause().to_string(), "uv failed");
    }

    #[test]
    fn descriptor_without_global_env_preserves_per_node_env() {
        // Regression guard: no top-level `env:` must leave per-node env
        // semantics unchanged.
        let yaml = r#"
nodes:
  - id: a
    path: ./a
    env:
      FOO: bar
  - id: b
    path: ./b
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");
        let a = resolved.get(&NodeId::from("a".to_string())).unwrap();
        assert_eq!(
            a.env.as_ref().and_then(|e| e.get("FOO")),
            Some(&EnvValue::String("bar".into()))
        );
        let b = resolved.get(&NodeId::from("b".to_string())).unwrap();
        assert!(b.env.is_none(), "node b has no env anywhere");
    }

    #[test]
    fn duplicate_node_id_is_rejected() {
        // Regression for #2393: a plain dataflow with two nodes sharing the
        // same `id` must return an error instead of silently discarding one.
        let yaml = r#"
nodes:
  - id: my-node
    path: ./a
  - id: my-node
    path: ./b
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let err = desc
            .resolve_aliases_and_set_defaults()
            .expect_err("duplicate node ID must be rejected");
        let msg = format!("{err:#}");
        assert!(
            msg.contains("duplicate node ID") && msg.contains("my-node"),
            "unexpected error message: {msg}"
        );
    }

    /// Every `CustomNode` field name, taken from its JSON schema.
    ///
    /// A field marked `#[schemars(skip)]` would never appear in `properties`
    /// and would slip past the carried-through tests below; if `CustomNode` ever
    /// gains one, add it here by hand.
    fn custom_node_field_names() -> BTreeSet<String> {
        let schema = schemars::schema_for!(dora_message::descriptor::CustomNode);
        let schema = serde_json::to_value(schema).expect("schema should serialize");
        schema
            .pointer("/$defs/CustomNode/properties")
            .or_else(|| schema.pointer("/definitions/CustomNode/properties"))
            .or_else(|| schema.pointer("/properties"))
            .and_then(serde_json::Value::as_object)
            .expect("CustomNode schema should expose properties")
            .keys()
            .cloned()
            .collect()
    }

    /// The per-node keys every custom-node kind resolves identically, each set
    /// to a value that differs from `CustomNode::new`'s default — a YAML
    /// fragment to append to a `- id:` entry.
    const SHARED_CUSTOM_NODE_KEYS: &str = r#"
    args: --verbose
    send_stdout_as: stdout-topic
    send_logs_as: logs-topic
    min_log_level: debug
    max_log_size: 4MB
    max_rotated_files: 3
    restart_policy: always
    max_restarts: 7
    restart_delay: 1.5
    max_restart_delay: 9.5
    restart_window: 60.0
    health_check_timeout: 2.5
    startup_timeout: 4.5
    finish_grace_secs: 3.5
    shared_memory_pool_size: 8MB
    inputs:
      tick: dora/timer/millis/100
    outputs:
      - out
    output_types:
      out: arrow.int32
    output_framing:
      out: arrow-ipc
    input_types:
      tick: arrow.uint64
"#;

    /// Resolve the single node in `yaml` and assert that every `CustomNode`
    /// key outside `kind_specific` arrived carrying the value the YAML
    /// declared — and that the YAML did set it to something other than
    /// `CustomNode::new`'s default, so the comparison is never a trivial
    /// `None == None`. Returns the resolved node for the kind-specific checks.
    ///
    /// `CustomNode::from_node` is a struct literal inside `dora-message`, so a
    /// key added to `CustomNode` is already a compile error there. This is the
    /// value-level half: it catches a key wired to the wrong `Node` field, or
    /// left at its default. When it fails for a newly added key, carry the key
    /// in `from_node` and give it a non-default value in
    /// `SHARED_CUSTOM_NODE_KEYS`.
    fn resolve_and_check_carried_through(yaml: &str, kind_specific: &[&str]) -> CustomNode {
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let declared = serde_json::to_value(&desc.nodes[0]).expect("serialize declared");
        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");
        let node = resolved.values().next().expect("one node");
        let CoreNodeKind::Custom(custom) = &node.kind else {
            panic!("expected a custom node, got {:?}", node.kind);
        };

        let actual = serde_json::to_value(custom).expect("serialize resolved");
        // A sentinel `path` that no YAML here uses, so `path` itself is checked
        // like every other field rather than comparing equal to it.
        let default =
            serde_json::to_value(CustomNode::new("<unset>".to_owned())).expect("serialize default");

        for field in custom_node_field_names() {
            if kind_specific.contains(&field.as_str()) {
                continue;
            }
            assert_ne!(
                actual.get(&field),
                default.get(&field),
                "`{field}` is still at its `CustomNode::new` default after \
                 resolution — either the YAML does not set it (add it to \
                 `SHARED_CUSTOM_NODE_KEYS`) or the key is parsed and then \
                 dropped (carry it in `CustomNode::from_node`)."
            );
            assert_eq!(
                actual.get(&field),
                declared.get(&field),
                "`{field}` resolved to a different value than the YAML declared \
                 — `CustomNode::from_node` copies it from the wrong `Node` field."
            );
        }
        custom.clone()
    }

    /// A `path:` node: every shared key and the standard-only `path_sha256` /
    /// `path_fallback` / `build` arrive. `source` resolves to `Local`, which is already the
    /// default, and `envs` is set only by the ROS2-bridge arm — the two tests
    /// below cover those.
    #[test]
    fn every_custom_node_field_is_carried_through() {
        let yaml = format!(
            "nodes:\n  - id: full\n    path: ./full-node\n    path_sha256: abc123\n    \
             path_fallback: full-node\n    build: cargo build{SHARED_CUSTOM_NODE_KEYS}"
        );
        let custom = resolve_and_check_carried_through(&yaml, &["source", "envs"]);
        assert!(
            matches!(custom.source, NodeSource::Local),
            "{:?}",
            custom.source
        );
        assert!(custom.envs.is_none(), "{:?}", custom.envs);
    }

    /// The `source` a `git:` node classifies to must reach the resolved node:
    /// it is the one assignment in the standard arm that `from_node` does not
    /// cover, and dropping it would turn every git node into a local one.
    #[test]
    fn git_source_is_carried_through() {
        let yaml = format!(
            "nodes:\n  - id: full\n    path: node\n    path_sha256: abc123\n    \
             path_fallback: full-node\n    build: cargo build\n    git: https://github.com/example/node.git\n    \
             branch: main{SHARED_CUSTOM_NODE_KEYS}"
        );
        let custom = resolve_and_check_carried_through(&yaml, &["source", "envs"]);
        assert!(
            matches!(
                &custom.source,
                NodeSource::GitBranch { repo, rev: Some(GitRepoRev::Branch(branch)) }
                    if repo == "https://github.com/example/node.git" && branch == "main"
            ),
            "{:?}",
            custom.source
        );
        assert!(custom.envs.is_none(), "{:?}", custom.envs);
    }

    /// The ROS2-bridge arm: `path` is the bridge binary, `envs` carries the
    /// bridge config the binary reads at startup, and every shared key still
    /// arrives. `path_sha256`, `path_fallback` and `build` are rejected on a
    /// `ros2:` node by classification, so they must stay unset.
    #[test]
    fn ros2_bridge_node_is_carried_through() {
        let yaml = format!(
            "nodes:\n  - id: bridge\n    ros2:\n      topic: /odom\n      \
             message_type: nav_msgs/msg/Odometry\n      direction: subscribe\
             {SHARED_CUSTOM_NODE_KEYS}"
        );
        let custom = resolve_and_check_carried_through(
            &yaml,
            &[
                "path",
                "source",
                "path_sha256",
                "path_fallback",
                "build",
                "envs",
            ],
        );
        assert_eq!(custom.path, "dora-ros2-bridge-node");
        assert!(
            matches!(custom.source, NodeSource::Local),
            "{:?}",
            custom.source
        );
        assert!(custom.path_sha256.is_none(), "{:?}", custom.path_sha256);
        assert!(custom.path_fallback.is_none(), "{:?}", custom.path_fallback);
        assert!(custom.build.is_none(), "{:?}", custom.build);
        let envs = custom
            .envs
            .expect("the bridge is configured through its environment");
        let Some(EnvValue::String(config)) = envs.get("DORA_ROS2_BRIDGE_CONFIG") else {
            panic!("DORA_ROS2_BRIDGE_CONFIG missing from {envs:?}");
        };
        assert!(config.contains("/odom"), "{config}");
    }

    /// The node-level keys — the ones `ResolvedNode::from_node` consumes once
    /// `CustomNode::from_node` has drained the rest — must reach the resolved
    /// node. `from_node` is a struct literal inside `dora-message`, so a new
    /// `ResolvedNode` field is a compile error there; this checks the values,
    /// including that the dataflow-level `env` is merged in with the per-node
    /// key winning.
    #[test]
    fn node_level_keys_are_carried_through() {
        let yaml = r#"
env:
  RUST_LOG: info
  SHARED: global
nodes:
  - id: full
    name: Full Node
    description: Sets every node-level key
    path: ./full-node
    env:
      SHARED: per-node
    cpu_affinity: [0, 1]
    deploy:
      machine: gpu-box
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");
        let node = resolved.values().next().expect("one node");

        assert_eq!(node.id.to_string(), "full");
        assert_eq!(node.name.as_deref(), Some("Full Node"));
        assert_eq!(
            node.description.as_deref(),
            Some("Sets every node-level key")
        );
        assert_eq!(
            node.env,
            Some(env(&[("RUST_LOG", "info"), ("SHARED", "per-node")]))
        );
        assert_eq!(node.cpu_affinity, Some(vec![0, 1]));
        assert_eq!(
            node.deploy.as_ref().and_then(|d| d.machine.as_deref()),
            Some("gpu-box")
        );
    }

    /// A multi-operator runtime node whose id contains a `.` must emit a
    /// Mermaid `subgraph` with a sanitized id (dots are invalid in subgraph
    /// ids), mirroring the module-subgraph path. Node ids legally contain `.`,
    /// and module expansion prefixes inner node ids with `{module_id}.`, so the
    /// unsanitized `subgraph camera.front` this used to emit was an invalid
    /// Mermaid document.
    #[test]
    fn runtime_node_subgraph_id_is_sanitized_for_dotted_ids() {
        let yaml = r#"
nodes:
  - id: camera.front
    operators:
      - id: detect
        python: detect.py
        inputs:
          tick: dora/timer/millis/100
        outputs:
          - bbox
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let resolved = desc.resolve_aliases_and_set_defaults().expect("resolve");
        let flowchart =
            visualize::visualize_nodes_with_boundaries(&resolved, &ModuleBoundaries::default());

        assert!(
            flowchart.contains("subgraph camera_front [camera.front]"),
            "runtime-node subgraph id must be sanitized and labelled; got:\n{flowchart}"
        );
        assert!(
            !flowchart.contains("subgraph camera.front"),
            "an unsanitized dotted subgraph id is invalid Mermaid; got:\n{flowchart}"
        );
    }

    /// A multi-topic (`topics:`) ros2 bridge that maps a topic to an undeclared
    /// port must be rejected on the *resolution* path, not just by the
    /// validator. The coordinator's `dora start` path resolves without running
    /// the validator, so before dora-rs/dora#3484 an undeclared multi-topic
    /// mapping passed here and silently dropped every message at runtime.
    #[test]
    fn resolve_rejects_undeclared_multi_topic_subscribe_output() {
        let yaml = r#"
nodes:
  - id: lidar_bridge
    outputs: [scan]
    ros2:
      topics:
        - topic: /scan
          message_type: sensor_msgs/LaserScan
          direction: subscribe
          output: scna
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let err = desc
            .resolve_aliases_and_set_defaults()
            .expect_err("resolution must reject a topic mapped to an undeclared output")
            .to_string();
        assert!(
            err.contains("scna") && err.contains("not declared"),
            "error should name the undeclared output, got: {err}"
        );
    }

    /// The publish counterpart: a topic bound to an undeclared input is rejected
    /// on the resolution path too.
    #[test]
    fn resolve_rejects_undeclared_multi_topic_publish_input() {
        let yaml = r#"
nodes:
  - id: source
    path: ./source
    outputs: [cmd]
  - id: cmd_bridge
    inputs:
      cmd: source/cmd
    ros2:
      topics:
        - topic: /cmd_vel
          message_type: geometry_msgs/Twist
          direction: publish
          input: typo_in
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        let err = desc
            .resolve_aliases_and_set_defaults()
            .expect_err("resolution must reject a topic mapped to an undeclared input")
            .to_string();
        assert!(
            err.contains("typo_in") && err.contains("not declared"),
            "error should name the undeclared input, got: {err}"
        );
    }

    /// Guard the other way: a multi-topic config whose mappings all reference
    /// declared ports (explicit and topic-derived) still resolves.
    #[test]
    fn resolve_accepts_declared_multi_topic_ports() {
        let yaml = r#"
nodes:
  - id: bridge
    outputs: [scan, laser]
    ros2:
      topics:
        - topic: /scan
          message_type: sensor_msgs/LaserScan
          direction: subscribe
          output: scan
        - topic: /laser
          message_type: sensor_msgs/LaserScan
          direction: subscribe
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).expect("parse");
        desc.resolve_aliases_and_set_defaults().expect(
            "a multi-topic config mapping declared ports (explicit and derived) must resolve",
        );
    }

    /// A node that sets none of its mutually exclusive implementation fields is
    /// rejected, and the error must list every valid kind — including the
    /// single-`operator` form. The message previously named only `path`,
    /// `operators`, `ros2`, and `module`, silently omitting `operator` and so
    /// steering a user who mistyped an `operator:` key away from the correct
    /// fix (the sibling "multiple fields" error and the trait doc both list it).
    #[test]
    fn node_kind_error_lists_the_operator_field() {
        let descriptor: Descriptor =
            serde_yaml::from_str("nodes:\n  - id: lonely\n").expect("parse");
        let node = descriptor.nodes.first().expect("one node");
        let err = node
            .kind()
            .expect_err("a node with no implementation field must be rejected");
        let msg = format!("{err}");
        assert!(
            msg.contains("`operator`"),
            "the error must list the single-`operator` kind, got: {msg}"
        );
    }

    /// A misnamed option in an input's long form fails the parse, naming the
    /// node, the input and the key, instead of being silently dropped. This
    /// covers nodes, single operators and multi-operator nodes.
    #[test]
    fn parse_rejects_unknown_input_options() {
        for (yaml, key) in [
            (
                "nodes:\n  - id: sink\n    path: ./sink\n    inputs:\n      tick:\n        source: dora/timer/millis/10\n        queue_len: 1\n",
                "queue_len",
            ),
            (
                "nodes:\n  - id: sink\n    operator:\n      python: op.py\n      inputs:\n        tick:\n          source: dora/timer/millis/10\n          timeout: 2.0\n",
                "timeout",
            ),
            (
                "nodes:\n  - id: sink\n    operators:\n      - id: op\n        python: op.py\n        inputs:\n          tick:\n            source: dora/timer/millis/10\n            policy: drop_oldest\n",
                "policy",
            ),
        ] {
            let err = format!(
                "{:#}",
                Descriptor::parse(yaml.as_bytes().to_vec()).unwrap_err()
            );
            assert!(
                err.contains(&format!("unknown option `{key}`"))
                    && err.contains("`sink`")
                    && err.contains("`tick`"),
                "yaml {yaml:?}: {err}"
            );
        }
    }

    /// Every option the check allows is one `Input` actually reads, and the
    /// short form and a fully specified long form still parse.
    #[test]
    fn parse_accepts_every_known_input_option() {
        let yaml = "nodes:\n  - id: sink\n    path: ./sink\n    inputs:\n      short: dora/timer/millis/10\n      long:\n        source: dora/timer/millis/10\n        queue_size: 2\n        input_timeout: 1.5\n        queue_policy: drop_oldest\n";
        let descriptor = Descriptor::parse(yaml.as_bytes().to_vec()).unwrap();
        let long = &descriptor.nodes[0].inputs["long"];
        assert_eq!(long.queue_size, Some(2));
        assert_eq!(long.input_timeout, Some(1.5));
        assert!(long.queue_policy.is_some());
        // The allowed set must be exactly the long form's fields. The literal
        // below names every field of `InputDef::WithOptions` with a value
        // set, so adding an option there stops this test from compiling until
        // it is added here, and then fails until `INPUT_OPTION_KEYS` has it
        // too: a new option can't be silently rejected in users' files.
        let fully_specified = dora_message::config::InputDef::WithOptions {
            source: "dora/timer/millis/10".parse().unwrap(),
            queue_size: Some(2),
            input_timeout: Some(1.5),
            queue_policy: Some(dora_message::config::QueuePolicy::DropOldest),
        };
        let serialized = serde_yaml::to_value(&fully_specified).unwrap();
        let mut keys: Vec<&str> = serialized
            .as_mapping()
            .unwrap()
            .keys()
            .filter_map(|k| k.as_str())
            .collect();
        keys.sort_unstable();
        let mut known = INPUT_OPTION_KEYS.to_vec();
        known.sort_unstable();
        assert_eq!(keys, known);
    }
}
