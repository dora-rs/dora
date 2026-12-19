#![warn(missing_docs)]

use crate::{
    config::{ByteSize, Input, NodeRunConfig},
    id::{DataId, NodeId, OperatorId},
};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
    path::PathBuf,
};

/// Wire framing requested for an output via `output_framing`.
///
/// Accepted for dora 1.x schema compatibility only: neither value changes
/// anything. Every output is encoded as Arrow IPC regardless of this
/// setting.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "kebab-case")]
pub enum OutputFraming {
    /// The default.
    #[default]
    Raw,
    /// Arrow IPC stream format.
    ArrowIpc,
}

/// Source identifier for shell-based nodes.
pub const SHELL_SOURCE: &str = "shell";
/// Set the [`Node::path`] field to this value to treat the node as a
/// [_dynamic node_](https://docs.rs/dora-node-api/latest/dora_node_api/).
pub const DYNAMIC_SOURCE: &str = "dynamic";

/// # Dataflow Specification
///
/// The main configuration structure for defining a Dora dataflow. Dataflows are
/// specified through YAML files that describe the nodes, their connections, and
/// execution parameters.
///
/// ## Structure
///
/// A dataflow consists of:
/// - **Nodes**: The computational units that process data
/// - **Deployment**: Optional deployment configuration
/// - **Debug options**: Optional development and debugging settings
///
/// ## Example
///
/// ```
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// use dora_message::descriptor::Descriptor;
/// let yaml = r#"
/// nodes:
///   - id: webcam
///     operator:
///       python: webcam.py
///       inputs:
///         tick: dora/timer/millis/100
///       outputs:
///         - image
///   - id: plot
///     operator:
///       python: plot.py
///       inputs:
///         image: webcam/image
/// "#;
/// let descriptor: Descriptor = serde_yaml::from_str(yaml)?;
/// assert_eq!(descriptor.nodes.len(), 2);
/// # Ok(())
/// # }
/// ```
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(title = "dora-rs specification")]
// Same rationale as `Node`: keeps a new *dataflow-level* key a minor release.
// This is where `exit_when_nodes_finish`, `health_check_interval`, `type_rules`
// and `strict_types` landed, so it grows at least as often as `Node` does.
// Construct with `Descriptor::new`; the fields remain `pub`.
#[non_exhaustive]
pub struct Descriptor {
    /// List of nodes in the dataflow
    ///
    /// This is the most important field of the dataflow specification.
    /// Each node must be identified by a unique `id`:
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: foo
    ///     path: path/to/the/executable
    ///     # ... (see below)
    ///   - id: bar
    ///     path: path/to/another/executable
    ///     # ... (see below)
    /// ```
    ///
    /// For each node, you need to specify the `path` of the executable or script that Dora should run when starting the node.
    /// Most of the other node fields are optional, but you typically want to specify at least some `inputs` and/or `outputs`.
    pub nodes: Vec<Node>,

    /// Deployment configuration (optional).
    pub deploy: Option<Deploy>,

    /// Debug options (optional).
    #[serde(default)]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<Debug>")]
    pub debug: Debug,

    /// How often the daemon checks node health (in seconds).
    ///
    /// Defaults to 5.0 seconds if not specified. Lower values detect hung nodes
    /// faster but add more overhead.
    #[serde(default)]
    pub health_check_interval: Option<f64>,

    /// Enable strict type checking: type warnings become errors during build.
    ///
    /// Can also be enabled via `--strict-types` CLI flag on `dora build`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub strict_types: Option<bool>,

    /// Finish the dataflow once every node has, treating
    /// `dora/timer/...` inputs as a clock rather than as work.
    ///
    /// A timer input has no upstream node, so it never closes. By default
    /// a node consuming one is therefore never told its inputs are done
    /// and the graph cannot end on its own, even after every node doing
    /// real work has exited (dora-rs/dora#2920).
    ///
    /// Off by default: for a long-lived dataflow the timer is precisely
    /// what keeps it alive. Nodes with no data inputs at all (timer-only
    /// sources, or no inputs) are unaffected either way -- they have no
    /// dependency that could finish, so they are treated as sources.
    ///
    /// Set by `dora run --exit-when-nodes-finish` and `dora start
    /// --exit-when-nodes-finish`, and settable directly in YAML. It lives
    /// on the descriptor rather than on the wire so that it survives the
    /// events a dataflow outlives: auto-recovery re-spawn, coordinator
    /// restart with state reconstruction, and `dora restart`.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// exit_when_nodes_finish: true
    /// nodes:
    ///   - id: worker
    ///     path: ./worker
    ///     inputs:
    ///       tick: dora/timer/millis/100
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exit_when_nodes_finish: Option<bool>,

    /// Custom type compatibility rules.
    ///
    /// Each rule declares that a source type can be implicitly converted to
    /// a target type. These supplement the built-in widening rules.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// type_rules:
    ///   - from: myproject/SensorV1
    ///     to: myproject/SensorV2
    /// ```
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<Vec<TypeRuleDef>>")]
    pub type_rules: Vec<TypeRuleDef>,

    /// Global environment variables inherited by every node.
    ///
    /// Each node's own `env` map takes precedence on key conflicts, so nodes
    /// can override a global default without repeating shared values like
    /// `RUST_LOG`, `OTEL_EXPORTER_OTLP_ENDPOINT`, or `CUDA_VISIBLE_DEVICES`.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// env:
    ///   RUST_LOG: info
    ///   OTEL_EXPORTER_OTLP_ENDPOINT: http://collector:4317
    /// nodes:
    ///   - id: verbose-node
    ///     path: path/to/node
    ///     env:
    ///       RUST_LOG: debug  # overrides the global RUST_LOG for this node
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub env: Option<BTreeMap<String, EnvValue>>,
}

// Wire descriptors must remain readable by peers whose strict `Node` schema
// predates `path_fallback` or `config`, and must keep per-node `config:` out
// of the shared descriptor so one large config does not inflate every node's
// `DORA_NODE_CONFIG`. Control requests carry them in side maps; daemon spawn
// requests carry them on the resolved `ResolvedNode` / `CustomNode`.
//
// The function retains the baseline `serialize_without_path_fallback` name so
// the frozen wire-surface checker sees no attribute change on existing fields.
pub(crate) fn serialize_without_path_fallback<S>(
    descriptor: &Descriptor,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: serde::Serializer,
{
    let mut descriptor = descriptor.clone();
    for node in &mut descriptor.nodes {
        node.path_fallback = None;
        node.config = None;
    }
    descriptor.serialize(serializer)
}

impl Descriptor {
    /// Fallback commands keyed by expanded node id, for the control protocol.
    pub fn path_fallbacks(&self) -> BTreeMap<NodeId, String> {
        self.nodes
            .iter()
            .filter_map(|node| {
                node.path_fallback
                    .as_ref()
                    .map(|name| (node.id.clone(), name.clone()))
            })
            .collect()
    }

    /// Per-node `config:` blocks serialized as YAML text, keyed by node id,
    /// for out-of-band wire delivery and lossless coordinator persistence.
    #[doc(hidden)]
    pub fn user_configs_yaml(&self) -> Result<BTreeMap<NodeId, String>, NodeUserConfigError> {
        let mut out = BTreeMap::new();
        for node in &self.nodes {
            if let Some(config) = &node.config {
                out.insert(node.id.clone(), config.to_yaml_text()?);
            }
        }
        Ok(out)
    }

    /// A dataflow of `nodes` with every dataflow-level option left at its
    /// default (the state a YAML file with only a `nodes:` key deserializes
    /// to).
    ///
    /// `Descriptor` is `#[non_exhaustive]`, so other crates cannot build one
    /// with a struct literal. Start here and assign the options you need — the
    /// fields are all still `pub`.
    pub fn new(nodes: Vec<Node>) -> Self {
        Self {
            nodes,
            deploy: None,
            debug: Default::default(),
            health_check_interval: None,
            strict_types: None,
            exit_when_nodes_finish: None,
            type_rules: Default::default(),
            env: None,
        }
    }
}

/// A type compatibility rule declared in the dataflow YAML.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// See the note on `Node`: `type_rules:` is a dataflow-level YAML surface, so a
// per-rule option added later (a direction flag, a coercion mode) must stay a
// minor release. Construct with `TypeRuleDef::new`; the fields remain `pub`.
#[non_exhaustive]
pub struct TypeRuleDef {
    /// Source type URN
    pub from: String,
    /// Target type URN
    pub to: String,
}

impl TypeRuleDef {
    /// A rule declaring that `from` is compatible with `to`.
    ///
    /// `TypeRuleDef` is `#[non_exhaustive]`, so other crates cannot build one
    /// with a struct literal. Start here and assign any further options — the
    /// fields are all still `pub`.
    pub fn new(from: String, to: String) -> Self {
        Self { from, to }
    }
}

/// Specifies when a node should be restarted.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "kebab-case")]
// The descriptor *enums* — this one, `OutputFraming`, `DistributeStrategy`,
// `NodeSource`, `GitRepoRev`, `EnvValue`, `OperatorSource`, `PythonSourceDef`,
// the four `Ros2*` enums and `config::QueuePolicy` — are deliberately NOT
// `#[non_exhaustive]`, unlike the descriptor structs.
//
// The cost of that is real and known: adding a variant (`restart-policy:
// unless-stopped`, a third `output_framing`, an rsync `distribute` strategy) is
// `enum_variant_added` — a semver-major break — so it cannot land until 2.0.
//
// It is deliberate because the alternative is worse here. `#[non_exhaustive]`
// forces a `_ =>` arm in every downstream match. Marking all of them stops the
// build with 11 such matches in `dora-core` and the ROS2 bridge alone, before
// it even reaches the ones in `dora-daemon` and `dora-cli` — restart decisions,
// git-ref resolution, lockfile cache keys, operator-runtime dispatch, ROS2
// transport selection. Those crates ship in lockstep with this one, so today a
// new variant is a compile error naming every site that must handle it; behind
// a catch-all it becomes a silent wrong answer (a new `GitRepoRev` colliding in
// the build lockfile key, a new `RestartPolicy` reading as "never restart").
// Exhaustive matching is the thing actually preventing those bugs, and no
// external consumer gets a comparable guarantee back.
//
// The structs have no such tension: a new field breaks only struct literals,
// which the `::new` constructors already replace.
pub enum RestartPolicy {
    /// Never restart the node (default)
    #[default]
    Never,
    /// Restart the node if it exits with a non-zero exit code.
    OnFailure,
    /// Always restart the node when it exits, regardless of exit code.
    ///
    /// The node will not be restarted on the following conditions:
    ///
    /// - The node was stopped by the user (e.g., via `dora stop`).
    /// - All inputs to the node have been closed and the node finished with a non-zero exit code.
    Always,
}

/// Deployment configuration for distributing nodes across machines.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// Same rationale as `Node`: keeps a new deployment key a minor release.
// Every field has a meaningful default, so `Deploy::default()` is the
// construction entry point rather than a bespoke `new`; the fields remain
// `pub`.
#[non_exhaustive]
pub struct Deploy {
    /// Target machine for deployment
    pub machine: Option<String>,
    /// Working directory for the deployment
    pub working_dir: Option<PathBuf>,
    /// Labels for label-based scheduling (e.g. `gpu: "true"`, `arch: arm64`).
    /// The coordinator matches these against daemon labels reported at registration.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<String, String>>")]
    pub labels: BTreeMap<String, String>,
    /// How built binaries are distributed to remote daemons.
    #[serde(default)]
    pub distribute: DistributeStrategy,
}

/// Strategy for distributing built binaries to daemons.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum DistributeStrategy {
    /// Each daemon builds from source (current/default behavior).
    #[default]
    Local,
    /// Reserved for SCP distribution. Currently uses local builds.
    Scp,
    /// Reserved for HTTP distribution. Currently uses local builds.
    Http,
}

/// Debug options for dataflow development and troubleshooting.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// See the note on `Node`: `debug:` is a dataflow-level YAML surface and a
// second debug option must stay a minor release. Every field has a meaningful
// default, so `Debug::default()` is the construction entry point; the fields
// remain `pub`.
#[non_exhaustive]
pub struct Debug {
    /// When true, daemons mirror every node output to the coordinator WebSocket
    /// so that `dora topic echo`, `dora topic hz`, and `dora topic info` can
    /// inspect runtime messages.
    #[serde(default)]
    pub enable_debug_inspection: bool,
}

/// # Dora Node Configuration
///
/// A node represents a computational unit in a Dora dataflow. Each node runs as a
/// separate process and can communicate with other nodes through inputs and outputs.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// Adding a descriptor key must stay a *minor* release. Without this, every new
// per-node field is `constructible_struct_adds_field` — a semver-major break
// for `dora-message` — which turns routine feature work into a "land it before
// the next major or wait" scramble. `Node::new` is the construction entry point
// for other crates; the fields stay `pub`, so they are still freely readable
// and assignable. The *wire-protocol* enums in this crate (`daemon_to_node.rs`,
// `node_to_daemon.rs`, `daemon_to_coordinator.rs`, `daemon_to_daemon.rs`) were
// marked for the same reason in #3151, and `RunDataflowOptions` in the daemon
// is the existing struct-shaped precedent. The descriptor *enums* are a
// separate axis and are not covered — see the note on `RestartPolicy`.
//
// The construction advice lives here and on `Node::new`, not in the `///`
// doc: that doc is the description schemars writes into `dora-schema.json`,
// which YAML editors show to dataflow authors, and rustdoc already flags
// `#[non_exhaustive]` types on its own.
#[non_exhaustive]
pub struct Node {
    /// Unique node identifier.
    ///
    /// Node IDs may only contain ASCII letters, digits, `_`, `.` and `-`
    /// (no `/`, no whitespace), with the following further limitations:
    ///
    /// - They must not be empty or start with `.`.
    /// - They must not be the reserved id `dora`.
    ///
    /// Each node must have an ID field.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: camera_node
    ///   - id: some_other_node
    /// ```
    pub id: NodeId,

    /// Human-readable node name for documentation.
    ///
    /// This optional field can be used to define a more descriptive name in addition to a short
    /// [`id`](Self::id).
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: camera_node
    ///     name: "Camera Input Handler"
    pub name: Option<String>,

    /// Detailed description of the node's functionality.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: camera_node
    ///     description: "Captures video frames from webcam"
    /// ```
    pub description: Option<String>,

    /// Path to executable or script that should be run.
    ///
    /// Specifies the path of the executable or script that Dora should run when starting the
    /// dataflow.
    /// This can point to a normal executable (e.g. when using a compiled language such as Rust) or
    /// a Python script.
    ///
    /// Dora will automatically append a `.exe` extension on Windows systems when the specified
    /// file name has no extension.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: rust-example
    ///     path: target/release/rust-node
    ///   - id: python-example
    ///     path: ./receive_data.py
    /// ```
    ///
    /// ## URL as Path
    ///
    /// The `path` field can also point to a URL instead of a local path.
    /// In this case, Dora will download the given file when starting the dataflow.
    ///
    /// Note that this is quite an old feature and using this functionality is **not recommended**
    /// anymore. Instead, we recommend using a [`git`][Self::git] and/or [`build`](Self::build)
    /// key.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,

    /// SHA-256 checksum the `path` download must match, verified after fetch
    /// and on cache reuse (spec §8.2/§8.4). Set internally when a `hub:`
    /// reference resolves to a prebuilt binary artifact; rarely set by hand.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_sha256: Option<String>,

    /// Command-line arguments passed to the executable.
    ///
    /// The command-line arguments that should be passed to the executable/script specified in `path`.
    /// The arguments should be separated by space.
    /// This field is optional and defaults to an empty argument list.
    ///
    /// ## Example
    /// ```yaml
    /// nodes:
    ///   - id: example
    ///     path: example-node
    ///     args: -v --some-flag foo
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub args: Option<String>,

    /// Environment variables for node builds and execution.
    ///
    /// Key-value map of environment variables that should be set for both the
    /// [`build`](Self::build) operation and the node execution (i.e. when the node is spawned
    /// through [`path`](Self::path)).
    ///
    /// Supports strings, numbers, and booleans.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: example-node
    ///     path: path/to/node
    ///     env:
    ///       DEBUG: true
    ///       PORT: 8080
    ///       API_KEY: "secret-key"
    /// ```
    pub env: Option<BTreeMap<String, EnvValue>>,

    /// Multiple operators running in a shared runtime process.
    ///
    /// Operators are an experimental, lightweight alternative to nodes.
    /// Instead of running as a separate process, operators are linked into a runtime process.
    /// This allows running multiple operators to share a single address space (not supported for
    /// Python currently).
    ///
    /// Operators are defined as part of the node list, as children of a runtime node.
    /// A runtime node is a special node that specifies no [`path`](Self::path) field, but contains
    /// an `operators` field instead.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: runtime-node
    ///     operators:
    ///       - id: processor
    ///         python: process.py
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub operators: Option<RuntimeNode>,

    /// Single operator configuration.
    ///
    /// This is a convenience field for defining runtime nodes that contain only a single operator.
    /// This field is an alternative to the [`operators`](Self::operators) field, which can be used
    /// if there is only a single operator defined for the runtime node.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: runtime-node
    ///     operator:
    ///       id: processor
    ///       python: script.py
    ///       outputs: [data]
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub operator: Option<SingleOperatorDefinition>,

    /// ROS2 bridge configuration (unstable).
    ///
    /// Declares this node as a ROS2 bridge that automatically subscribes to or
    /// publishes on ROS2 topics. No custom code is needed -- the framework spawns
    /// a bridge binary that converts between ROS2 DDS messages and Dora's Arrow
    /// format.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: camera_bridge
    ///     ros2:
    ///       topic: /camera/image_raw
    ///       message_type: sensor_msgs/Image
    ///       direction: subscribe
    ///     outputs:
    ///       - image
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ros2: Option<Ros2BridgeConfig>,

    /// Output data identifiers produced by this node.
    ///
    /// List of output identifiers that the node sends.
    /// Must contain all `output_id` values that the node uses when sending output, e.g. through the
    /// [`send_output`](https://docs.rs/dora-node-api/latest/dora_node_api/struct.DoraNode.html#method.send_output)
    /// function.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: example-node
    ///     outputs:
    ///       - processed_image
    ///       - metadata
    /// ```
    #[serde(default)]
    // An empty `outputs:` is YAML `null`, which deserializes to an empty set.
    #[schemars(with = "Option<BTreeSet<DataId>>")]
    pub outputs: BTreeSet<DataId>,

    /// Optional type annotations for outputs.
    ///
    /// Maps output identifiers to type URNs (e.g. `std/media/v1/Image`).
    /// Only annotated outputs are type-checked; unannotated outputs remain dynamic.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<DataId, String>>")]
    pub output_types: BTreeMap<DataId, String>,

    /// Per-output framing overrides. Accepted for 1.x schema compatibility
    /// but ignored: every output is encoded as Arrow IPC whatever its entry
    /// here says (see [`OutputFraming`]).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<DataId, OutputFraming>>")]
    pub output_framing: BTreeMap<DataId, OutputFraming>,

    /// Input data connections from other nodes.
    ///
    /// Defines the inputs that this node is subscribing to.
    ///
    /// The `inputs` field should be a key-value map of the following format:
    ///
    /// `input_id: source_node_id/source_node_output_id`
    ///
    /// The components are defined as follows:
    ///
    ///   - `input_id` is the local identifier that should be used for this input.
    ///
    ///     This will map to the `id` field of
    ///     [`Event::Input`](https://docs.rs/dora-node-api/latest/dora_node_api/enum.Event.html#variant.Input)
    ///     events sent to the node event loop.
    ///   - `source_node_id` should be the `id` field of the node that sends the output that we want
    ///     to subscribe to
    ///   - `source_node_output_id` should be the identifier of the output that that we want
    ///     to subscribe to
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: example-node
    ///     outputs:
    ///       - one
    ///       - two
    ///   - id: receiver
    ///     inputs:
    ///         my_input: example-node/two
    /// ```
    #[serde(default)]
    // Like `outputs`: an empty `inputs:` is `null`, which deserializes to an empty map.
    #[schemars(with = "Option<BTreeMap<DataId, Input>>")]
    pub inputs: BTreeMap<DataId, Input>,

    /// Optional type annotations for inputs.
    ///
    /// Maps input identifiers to expected type URNs. Used by `dora validate`
    /// to check that upstream output types match expectations.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<DataId, String>>")]
    pub input_types: BTreeMap<DataId, String>,

    /// Required metadata keys per output.
    ///
    /// Maps output identifiers to lists of required metadata key names.
    /// These are checked at build/validate time.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// output_metadata:
    ///   response: [request_id]
    /// ```
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<DataId, Vec<String>>>")]
    pub output_metadata: BTreeMap<DataId, Vec<String>>,

    /// Communication pattern shorthand (e.g. `service-server`).
    ///
    /// Automatically implies required metadata keys on all outputs.
    /// See `pattern_metadata_keys()` for supported patterns.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pattern: Option<String>,

    /// Redirect stdout/stderr to a data output.
    ///
    /// This field can be used to send all stdout and stderr output of the node as a Dora output.
    /// Each output line is sent as a separate message.
    ///
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: example
    ///     send_stdout_as: stdout_output
    ///   - id: logger
    ///     inputs:
    ///         example_output: example/stdout_output
    /// ```
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_stdout_as: Option<String>,

    /// Redirect structured log entries to a data output as JSON strings.
    ///
    /// Unlike `send_stdout_as` which sends raw stdout lines, this sends only
    /// parsed structured log entries (with level, timestamp, message, fields).
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: sensor
    ///     path: ./sensor
    ///     send_logs_as: logs
    ///     outputs:
    ///       - data
    ///       - logs
    /// ```
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_logs_as: Option<String>,

    /// Minimum log level for this node (error, warn, info, debug, trace, stdout).
    ///
    /// Logs below this level are suppressed from file output, coordinator
    /// forwarding, and `send_logs_as` routing.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: noisy_sensor
    ///     path: ./sensor
    ///     min_log_level: info
    /// ```
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_log_level: Option<String>,

    /// Maximum log file size before rotation (e.g. "50MB", "1GB").
    ///
    /// When the JSONL log file exceeds this size, it is rotated. Old files
    /// are renamed with numeric suffixes (`.1.jsonl`, `.2.jsonl`, etc.) and
    /// the oldest are deleted once 5 rotated files exist.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: sensor
    ///     path: ./sensor
    ///     max_log_size: "100MB"
    /// ```
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_log_size: Option<String>,
    /// Maximum number of rotated log files to keep (default: 5, range: 0-100)
    ///
    /// `0` keeps the active log only, rotating the previous one away.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[schemars(range(max = 100))]
    pub max_rotated_files: Option<u32>,

    /// Build commands executed during `dora build`. Each line runs separately.
    ///
    /// The `build` key specifies the command that should be invoked for building the node.
    /// The key expects a single- or multi-line string.
    ///
    /// Each line is run as a separate command.
    /// Spaces are used to separate arguments.
    ///
    /// Note that all the environment variables specified in the [`env`](Self::env) field are also
    /// applied to the build commands.
    ///
    /// ## Special treatment of `pip`
    ///
    /// Build lines that start with `pip` or `pip3` are treated in a special way:
    /// If the `--uv` argument is passed to the `dora build` command, all `pip`/`pip3` commands are
    /// run through the [`uv` package manager](https://docs.astral.sh/uv/).
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    /// - id: build-example
    ///   build: cargo build -p receive_data --release
    ///   path: target/release/receive_data
    /// - id: multi-line-example
    ///   build: |
    ///       pip install requirements.txt
    ///       pip install -e some/local/package
    ///   path: package
    /// ```
    ///
    /// In the above example, the `pip` commands will be replaced by `uv pip` when run through
    /// `dora build --uv`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build: Option<String>,

    /// Git repository URL for downloading nodes.
    ///
    /// The `git` key allows downloading nodes (i.e. their source code) from git repositories.
    /// This can be especially useful for distributed dataflows.
    ///
    /// When a `git` key is specified, `dora build` automatically clones the specified repository
    /// (or reuse an existing clone).
    /// Then it checks out the specified [`branch`](Self::branch), [`tag`](Self::tag), or
    /// [`rev`](Self::rev), or the default branch if none of them are specified.
    /// Afterwards it runs the [`build`](Self::build) command if specified.
    ///
    /// Note that the git clone directory is set as working directory for both the
    /// [`build`](Self::build) command and the specified [`path`](Self::path).
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: rust-node
    ///     git: https://github.com/dora-rs/dora.git
    ///     build: cargo build -p rust-dataflow-example-node
    ///     path: target/debug/rust-dataflow-example-node
    /// ```
    ///
    /// In the above example, `dora build` will first clone the specified `git` repository and then
    /// run the specified `build` inside the local clone directory.
    /// When `dora run` or `dora start` is invoked, the working directory will be the git clone
    /// directory too. So a relative `path` will start from the clone directory.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub git: Option<String>,

    /// Hub package reference.
    ///
    /// **Outside the 1.0 stability guarantee.** This field, the way it is
    /// resolved, and the `HubProvenance` recorded in the lockfile may change
    /// or be removed in a minor release. `dora build` and `dora validate`
    /// print a warning whenever a dataflow uses it.
    ///
    /// The reason is readiness rather than scope: stabilizing `hub:` would
    /// promise a typed-contract guarantee that no package in the catalog
    /// currently delivers. The path to stabilization is the node-typing
    /// workstream, not more code here — see `docs/plan-node-hub.md` §14 (P3.5).
    ///
    /// References a node published in the Dora Hub index:
    /// `[<namespace>/]<name>@<semver-requirement>`. A bare name is shorthand
    /// for the official `dora-rs/` namespace.
    ///
    /// `dora build` resolves the reference against the index to a pinned
    /// commit and the node is fetched/built through the same machinery as a
    /// [`git`](Self::git) node; the package manifest supplies the
    /// entrypoint, build command, and typed contracts. Mutually exclusive
    /// with `path`, `git`, and `build`.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: detector
    ///     hub: dora-yolo@^0.5
    ///     inputs:
    ///       image: camera/image
    ///     outputs:
    ///       - bbox
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hub: Option<String>,

    /// Git branch to checkout after cloning.
    ///
    /// The `branch` field is only allowed in combination with the [`git`](#git) field.
    /// It specifies the branch that should be checked out after cloning.
    /// Only one of `branch`, `tag`, or `rev` can be specified.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: rust-node
    ///     git: https://github.com/dora-rs/dora.git
    ///     branch: some-branch-name
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub branch: Option<String>,

    /// Git tag to checkout after cloning.
    ///
    /// The `tag` field is only allowed in combination with the [`git`](#git) field.
    /// It specifies the git tag that should be checked out after cloning.
    /// Only one of `branch`, `tag`, or `rev` can be specified.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: rust-node
    ///     git: https://github.com/dora-rs/dora.git
    ///     tag: v0.1.0
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,

    /// Git revision (e.g. commit hash) to checkout after cloning.
    ///
    /// The `rev` field is only allowed in combination with the [`git`](#git) field.
    /// It specifies the git revision (e.g. a commit hash) that should be checked out after cloning.
    /// Only one of `branch`, `tag`, or `rev` can be specified.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: rust-node
    ///     git: https://github.com/dora-rs/dora.git
    ///     rev: 64ab0d7c
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rev: Option<String>,

    /// Whether this node should be restarted on exit or error.
    ///
    /// Defaults to `RestartPolicy::Never`.
    #[serde(default)]
    pub restart_policy: RestartPolicy,

    /// Size of the zenoh shared memory pool for zero-copy output publishing.
    ///
    /// Accepts an integer (raw bytes) or a string with a unit suffix
    /// (`KB`, `MB`, `GB`, case-insensitive). If unset, the
    /// `DORA_NODE_SHM_POOL_SIZE` env var is used, falling back to a
    /// built-in default.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: camera-node
    ///     shared_memory_pool_size: 128MB
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shared_memory_pool_size: Option<ByteSize>,

    /// Maximum number of restart attempts. 0 means unlimited.
    ///
    /// When combined with `restart_window`, this limits restarts within the window period.
    /// For example, `max_restarts: 5` with `restart_window: 300` means "5 restarts per 5 minutes".
    #[serde(default)]
    pub max_restarts: u32,

    /// Initial delay in seconds before restarting. Doubles each attempt (exponential backoff).
    ///
    /// For example, with `restart_delay: 1.0`, delays will be 1s, 2s, 4s, 8s, ...
    /// Use `max_restart_delay` to cap the backoff.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restart_delay: Option<f64>,

    /// Maximum delay in seconds for exponential backoff.
    ///
    /// Caps the exponentially growing `restart_delay`. For example, with
    /// `restart_delay: 1.0` and `max_restart_delay: 30.0`, delays grow as
    /// 1s, 2s, 4s, 8s, 16s, 30s, 30s, ...
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_restart_delay: Option<f64>,

    /// Time window in seconds for counting restarts.
    ///
    /// When set, the restart counter resets after this period of time elapses since the
    /// first restart in the current window. This enables "N restarts within M seconds" semantics.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restart_window: Option<f64>,

    /// Health check timeout in seconds.
    ///
    /// When set, the daemon monitors this node for activity **once it has
    /// connected** (i.e. subscribed to events during `Node::init`). If the
    /// connected node then does not communicate with the daemon within this
    /// timeout, it is killed and the restart policy is evaluated.
    ///
    /// This bounds post-connection liveness only, not startup time: a node
    /// still in a slow cold start has not connected yet and is never killed by
    /// this watchdog. A node that hangs before it ever subscribes is therefore
    /// not reaped here either.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub health_check_timeout: Option<f64>,

    /// Per-node finish-drain grace period in seconds.
    ///
    /// Overrides the global `DORA_FINISH_DRAIN_GRACE_SECS` for this node only.
    /// When all other nodes in a dataflow have finished, the daemon waits this
    /// long after the node's last input closes before force-stopping it.
    ///
    /// Set to a large value (e.g. `3600.0`) for nodes that need significant
    /// post-input compute time (ML training, large-batch inference, checkpoint
    /// writes) to prevent premature SIGKILL while the computation is in progress.
    ///
    /// When unset, the global grace period applies (default 120s, controlled
    /// by `DORA_FINISH_DRAIN_GRACE_SECS`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_grace_secs: Option<f64>,

    /// Path to a module definition file (e.g. `nav_module.yml`).
    ///
    /// A module is a reusable sub-dataflow: a group of nodes with declared
    /// inputs and outputs. At build time the module is expanded inline —
    /// internal node IDs are prefixed with `{module_id}.` and all wiring is
    /// rewritten so the runtime sees only flat nodes.
    ///
    /// A module node has no source or per-node runtime configuration of its own,
    /// so only `module`, `inputs`, `params`, `env`, `build`, and `deploy` are
    /// meaningful on it. Every other node field is rejected at expansion time
    /// rather than silently discarded -- both the source/kind fields (`path`,
    /// `args`, `path_sha256`, `git`, `hub`, `branch`, `tag`, `rev`, `operators`,
    /// `operator`, `ros2`) and per-node runtime fields (`outputs`,
    /// `output_types`, `cpu_affinity`, `restart_policy`, ...). The same rule
    /// applies at every nesting level.
    ///
    /// `env`, `build`, `deploy`, and `params` *are* accepted: they propagate
    /// into the module's inner nodes.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: nav_stack
    ///     module: modules/navigation_module.yml
    ///     inputs:
    ///       goal_pose: localization/goal
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub module: Option<String>,

    /// Parameters passed to a module for compile-time substitution.
    ///
    /// Only meaningful when `module` is set. Values are substituted into
    /// inner node `args` fields (using `${_param.name}` syntax) and can be
    /// injected into inner node `env` maps.
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: nav_stack
    ///     module: modules/navigation_module.yml
    ///     params:
    ///       speed: "2.0"
    ///       mode: turbo
    /// ```
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<BTreeMap<String, String>>")]
    pub params: BTreeMap<String, String>,

    /// CPU cores to pin this node's process to (Linux only, ignored on other platforms).
    ///
    /// ## Example
    ///
    /// ```yaml
    /// nodes:
    ///   - id: fast_node
    ///     path: ./fast_node
    ///     cpu_affinity: [0, 1]
    /// ```
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_affinity: Option<Vec<usize>>,

    /// Machine deployment configuration.
    pub deploy: Option<Deploy>,

    /// Startup connection deadline in seconds.
    ///
    /// If the node process fails to connect (subscribe to events) within this
    /// many seconds after process spawn, the daemon kills the process and
    /// evaluates the `restart_policy`.
    ///
    /// Evaluated on each `health_check_interval` tick (default 5s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub startup_timeout: Option<f64>,

    /// What to run when nothing exists at `path`, looked up like a top-level
    /// `path` (working directory, uv environment, then `$PATH`; variables
    /// are not expanded). Internal: module expansion sets it when a module
    /// node's `path` is a single name without an extension, such as
    /// `dora-echo`: `path` points next to the module file, and this keeps
    /// the name as written. One written in a dataflow, module or node file is
    /// rejected, so it is not part of the YAML schema.
    // Appended last so existing fields keep their wire-format order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[schemars(skip)]
    #[doc(hidden)]
    pub path_fallback: Option<String>,

    /// Arbitrary node-specific YAML configuration passed through to the node
    /// without interpretation by Dora.
    ///
    /// Nodes can retrieve this block at runtime via `DoraNode::user_config()` or
    /// deserialize it into a strongly typed struct via `DoraNode::user_config_as::<T>()`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config: Option<NodeUserConfig>,
}

/// Arbitrary node-specific configuration declared under a node's `config:` key.
///
/// The internal YAML representation is opaque so dora can evolve the storage
/// format without breaking callers. Use [`Self::deserialize_into`] to decode
/// into a typed Rust struct, or [`Self::to_json`] when a JSON representation is
/// needed.
///
/// `Debug` output is redacted so formatting a `Node`, `ResolvedNode`, or
/// `NodeUserConfig` in logs or tracing spans never leaks secrets.
#[derive(Clone, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct NodeUserConfig(serde_yaml::Value);

impl fmt::Debug for NodeUserConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("NodeUserConfig(<redacted>)")
    }
}

/// Error returned when decoding or converting a [`NodeUserConfig`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeUserConfigError(String);

impl fmt::Display for NodeUserConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for NodeUserConfigError {}

impl NodeUserConfig {
    /// Deserialize this node config into a strongly typed Rust value `T`.
    ///
    /// Named `deserialize_into` rather than `deserialize` so it does not shadow
    /// `<NodeUserConfig as serde::Deserialize>::deserialize` in path syntax.
    ///
    /// Error messages preserve the offending field path and expected type while
    /// redacting concrete scalar values so secrets in `config:` do not leak
    /// into node logs.
    pub fn deserialize_into<T: serde::de::DeserializeOwned>(
        &self,
    ) -> Result<T, NodeUserConfigError> {
        let mut path = Vec::new();
        let deserializer = PathTrackingDeserializer {
            value: self.0.clone(),
            path: &mut path,
        };
        T::deserialize(deserializer).map_err(|err| {
            let pointer = format_json_pointer(&path);
            NodeUserConfigError(format!(
                "failed to deserialize node config at {pointer}: {}",
                redact_serde_yaml_error(&err.to_string())
            ))
        })
    }

    /// Convert this node config into a [`serde_json::Value`].
    ///
    /// Fails on YAML constructs that JSON cannot represent faithfully:
    /// non-finite floats (`.nan`, `.inf`, `-.inf`), tagged values, and
    /// non-string mapping keys. Error messages identify the offending
    /// JSON-pointer path and never include the config value itself.
    pub fn to_json(&self) -> Result<serde_json::Value, NodeUserConfigError> {
        let mut path = Vec::new();
        yaml_value_to_json(&self.0, &mut path)
    }

    /// Verify this config can be converted faithfully to Python objects.
    ///
    /// Unlike [`Self::to_json`], non-finite floats (`.inf`, `-.inf`, `.nan`)
    /// are permitted because Python `float` represents them natively; YAML tags
    /// and unhashable sequence/mapping keys are rejected with a JSON-pointer
    /// path and without leaking the config value.
    #[doc(hidden)]
    pub fn check_python_compatible(&self) -> Result<(), NodeUserConfigError> {
        let mut path = Vec::new();
        check_yaml_python_compatible(&self.0, &mut path)
    }

    /// Serialize this config as YAML text for lossless wire delivery across
    /// JSON-framed coordinator/daemon messages.
    #[doc(hidden)]
    pub fn to_yaml_text(&self) -> Result<String, NodeUserConfigError> {
        serde_yaml::to_string(&self.0).map_err(|err| {
            NodeUserConfigError(format!("failed to serialize node config to YAML: {err}"))
        })
    }

    /// Parse a config from YAML text produced by [`Self::to_yaml_text`].
    #[doc(hidden)]
    pub fn from_yaml_text(yaml: &str) -> Result<Self, NodeUserConfigError> {
        serde_yaml::from_str(yaml)
            .map(Self)
            .map_err(|err| NodeUserConfigError(format!("failed to parse node config YAML: {err}")))
    }
}

impl JsonSchema for NodeUserConfig {
    fn schema_name() -> std::borrow::Cow<'static, str> {
        "NodeUserConfig".into()
    }

    fn json_schema(_gen: &mut schemars::SchemaGenerator) -> schemars::Schema {
        schemars::json_schema!({
            "description": "Arbitrary node-specific YAML configuration passed through to the node without interpretation by Dora."
        })
    }
}

fn yaml_key_segment(key: &serde_yaml::Value) -> String {
    match key {
        serde_yaml::Value::String(s) => s.clone(),
        serde_yaml::Value::Bool(b) => b.to_string(),
        serde_yaml::Value::Number(n) => n.to_string(),
        serde_yaml::Value::Null => "null".to_owned(),
        _ => "<key>".to_owned(),
    }
}

/// Thin `serde::Deserializer` wrapper around `serde_yaml::Value` that records
/// the active JSON Pointer path on `path` so deserialization failures report
/// the exact offending field without adding external dependencies.
struct PathTrackingDeserializer<'p> {
    value: serde_yaml::Value,
    path: &'p mut Vec<String>,
}

impl<'de> serde::Deserializer<'de> for PathTrackingDeserializer<'_> {
    type Error = serde_yaml::Error;

    fn deserialize_any<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Sequence(seq) => visitor.visit_seq(PathSeqAccess {
                iter: seq.into_iter().enumerate(),
                path: self.path,
            }),
            serde_yaml::Value::Mapping(map) => visitor.visit_map(PathMapAccess {
                iter: map.into_iter(),
                pending_value: None,
                path: self.path,
            }),
            other => other.deserialize_any(visitor),
        }
    }

    fn deserialize_bool<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_bool(visitor)
    }

    fn deserialize_i8<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_i8(visitor)
    }

    fn deserialize_i16<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_i16(visitor)
    }

    fn deserialize_i32<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_i32(visitor)
    }

    fn deserialize_i64<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_i64(visitor)
    }

    fn deserialize_i128<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_i128(visitor)
    }

    fn deserialize_u8<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_u8(visitor)
    }

    fn deserialize_u16<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_u16(visitor)
    }

    fn deserialize_u32<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_u32(visitor)
    }

    fn deserialize_u64<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_u64(visitor)
    }

    fn deserialize_u128<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_u128(visitor)
    }

    fn deserialize_f32<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_f32(visitor)
    }

    fn deserialize_f64<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_f64(visitor)
    }

    fn deserialize_char<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_char(visitor)
    }

    fn deserialize_str<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_str(visitor)
    }

    fn deserialize_string<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_string(visitor)
    }

    fn deserialize_bytes<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_bytes(visitor)
    }

    fn deserialize_byte_buf<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_byte_buf(visitor)
    }

    fn deserialize_option<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Null => visitor.visit_none(),
            other => visitor.visit_some(PathTrackingDeserializer {
                value: other,
                path: self.path,
            }),
        }
    }

    fn deserialize_unit<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_unit(visitor)
    }

    fn deserialize_unit_struct<V: serde::de::Visitor<'de>>(
        self,
        name: &'static str,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_unit_struct(name, visitor)
    }

    fn deserialize_newtype_struct<V: serde::de::Visitor<'de>>(
        self,
        _name: &'static str,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        visitor.visit_newtype_struct(self)
    }

    fn deserialize_seq<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Sequence(seq) => visitor.visit_seq(PathSeqAccess {
                iter: seq.into_iter().enumerate(),
                path: self.path,
            }),
            other => other.deserialize_seq(visitor),
        }
    }

    fn deserialize_tuple<V: serde::de::Visitor<'de>>(
        self,
        len: usize,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Sequence(seq) => visitor.visit_seq(PathSeqAccess {
                iter: seq.into_iter().enumerate(),
                path: self.path,
            }),
            other => other.deserialize_tuple(len, visitor),
        }
    }

    fn deserialize_tuple_struct<V: serde::de::Visitor<'de>>(
        self,
        name: &'static str,
        len: usize,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Sequence(seq) => visitor.visit_seq(PathSeqAccess {
                iter: seq.into_iter().enumerate(),
                path: self.path,
            }),
            other => other.deserialize_tuple_struct(name, len, visitor),
        }
    }

    fn deserialize_map<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Mapping(map) => visitor.visit_map(PathMapAccess {
                iter: map.into_iter(),
                pending_value: None,
                path: self.path,
            }),
            other => other.deserialize_map(visitor),
        }
    }

    fn deserialize_struct<V: serde::de::Visitor<'de>>(
        self,
        name: &'static str,
        fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Mapping(map) => visitor.visit_map(PathMapAccess {
                iter: map.into_iter(),
                pending_value: None,
                path: self.path,
            }),
            serde_yaml::Value::Sequence(seq) => visitor.visit_seq(PathSeqAccess {
                iter: seq.into_iter().enumerate(),
                path: self.path,
            }),
            other => other.deserialize_struct(name, fields, visitor),
        }
    }

    fn deserialize_enum<V: serde::de::Visitor<'de>>(
        self,
        name: &'static str,
        variants: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        match self.value {
            serde_yaml::Value::Mapping(map) if map.len() == 1 => {
                let (variant_key, variant_val) = map.into_iter().next().unwrap();
                visitor.visit_enum(PathEnumAccess {
                    variant_key,
                    variant_val,
                    path: self.path,
                })
            }
            other => other.deserialize_enum(name, variants, visitor),
        }
    }

    fn deserialize_identifier<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_identifier(visitor)
    }

    fn deserialize_ignored_any<V: serde::de::Visitor<'de>>(
        self,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        self.value.deserialize_ignored_any(visitor)
    }
}

struct PathSeqAccess<'p> {
    iter: std::iter::Enumerate<std::vec::IntoIter<serde_yaml::Value>>,
    path: &'p mut Vec<String>,
}

impl<'de> serde::de::SeqAccess<'de> for PathSeqAccess<'_> {
    type Error = serde_yaml::Error;

    fn next_element_seed<T: serde::de::DeserializeSeed<'de>>(
        &mut self,
        seed: T,
    ) -> Result<Option<T::Value>, Self::Error> {
        let Some((idx, elem)) = self.iter.next() else {
            return Ok(None);
        };
        self.path.push(idx.to_string());
        let val = seed.deserialize(PathTrackingDeserializer {
            value: elem,
            path: self.path,
        })?;
        self.path.pop();
        Ok(Some(val))
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.iter.len())
    }
}

struct PathMapAccess<'p> {
    iter: serde_yaml::mapping::IntoIter,
    pending_value: Option<serde_yaml::Value>,
    path: &'p mut Vec<String>,
}

impl<'de> serde::de::MapAccess<'de> for PathMapAccess<'_> {
    type Error = serde_yaml::Error;

    fn next_key_seed<K: serde::de::DeserializeSeed<'de>>(
        &mut self,
        seed: K,
    ) -> Result<Option<K::Value>, Self::Error> {
        let Some((key, val)) = self.iter.next() else {
            return Ok(None);
        };
        self.path.push(yaml_key_segment(&key));
        self.pending_value = Some(val);
        seed.deserialize(key).map(Some)
    }

    fn next_value_seed<V: serde::de::DeserializeSeed<'de>>(
        &mut self,
        seed: V,
    ) -> Result<V::Value, Self::Error> {
        let value = self
            .pending_value
            .take()
            .expect("next_value_seed called before next_key_seed");
        let out = seed.deserialize(PathTrackingDeserializer {
            value,
            path: self.path,
        })?;
        self.path.pop();
        Ok(out)
    }

    fn size_hint(&self) -> Option<usize> {
        Some(self.iter.len())
    }
}

struct PathEnumAccess<'p> {
    variant_key: serde_yaml::Value,
    variant_val: serde_yaml::Value,
    path: &'p mut Vec<String>,
}

impl<'de, 'p> serde::de::EnumAccess<'de> for PathEnumAccess<'p> {
    type Error = serde_yaml::Error;
    type Variant = PathVariantAccess<'p>;

    fn variant_seed<V: serde::de::DeserializeSeed<'de>>(
        self,
        seed: V,
    ) -> Result<(V::Value, Self::Variant), Self::Error> {
        self.path.push(yaml_key_segment(&self.variant_key));
        let variant = seed.deserialize(self.variant_key)?;
        Ok((
            variant,
            PathVariantAccess {
                value: self.variant_val,
                path: self.path,
            },
        ))
    }
}

struct PathVariantAccess<'p> {
    value: serde_yaml::Value,
    path: &'p mut Vec<String>,
}

impl<'de> serde::de::VariantAccess<'de> for PathVariantAccess<'_> {
    type Error = serde_yaml::Error;

    fn unit_variant(self) -> Result<(), Self::Error> {
        let (): () = serde::Deserialize::deserialize(self.value)?;
        self.path.pop();
        Ok(())
    }

    fn newtype_variant_seed<T: serde::de::DeserializeSeed<'de>>(
        self,
        seed: T,
    ) -> Result<T::Value, Self::Error> {
        let val = seed.deserialize(PathTrackingDeserializer {
            value: self.value,
            path: self.path,
        })?;
        self.path.pop();
        Ok(val)
    }

    fn tuple_variant<V: serde::de::Visitor<'de>>(
        self,
        len: usize,
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        use serde::Deserializer;
        let val = PathTrackingDeserializer {
            value: self.value,
            path: self.path,
        }
        .deserialize_tuple(len, visitor)?;
        self.path.pop();
        Ok(val)
    }

    fn struct_variant<V: serde::de::Visitor<'de>>(
        self,
        fields: &'static [&'static str],
        visitor: V,
    ) -> Result<V::Value, Self::Error> {
        use serde::Deserializer;
        let val = PathTrackingDeserializer {
            value: self.value,
            path: self.path,
        }
        .deserialize_struct("", fields, visitor)?;
        self.path.pop();
        Ok(val)
    }
}

/// Find the end index (exclusive) of a Rust-style quoted string literal
/// starting at `s[0] == '"'`, handling `\\` and `\"` escapes so embedded
/// `", expected` text inside a secret string cannot trick the redactor.
fn quoted_string_end(s: &str) -> Option<usize> {
    let bytes = s.as_bytes();
    if bytes.first() != Some(&b'"') {
        return None;
    }
    let mut i = 1;
    while i < bytes.len() {
        match bytes[i] {
            b'\\' => i += 2,
            b'"' => return Some(i + 1),
            _ => i += 1,
        }
    }
    None
}

/// Redact concrete scalar values from a `serde_yaml` deserialization error
/// message while keeping structural diagnostics (`expected ...`, missing/unknown
/// field names) intact so secrets in `config:` never leak into node logs.
///
/// Only recognizes anchored `starts_with` serde error prefixes (never
/// substring `.contains`) so an adversarial string value containing phrases
/// such as `missing field \`x\`` or `invalid length ` cannot bypass redaction.
/// Falls back to a fixed redacted message whenever the error shape does not
/// match a known value-free or safely-strip-able `serde` diagnostic.
fn redact_serde_yaml_error(raw: &str) -> String {
    // Anchored (`starts_with`) value-free structural serde diagnostics:
    // field names and sequence lengths only, never scalar config values.
    if raw.starts_with("missing field `")
        || raw.starts_with("unknown field `")
        || raw.starts_with("duplicate field `")
        || raw.starts_with("invalid length ")
    {
        return raw.to_owned();
    }

    const KINDS: &[&str] = &[
        "floating point ",
        "string ",
        "integer ",
        "boolean ",
        "character ",
        "byte array ",
        "bytes ",
    ];

    for marker in ["invalid type: ", "invalid value: "] {
        if let Some(after_marker) = raw.strip_prefix(marker) {
            for kind in KINDS {
                if let Some(val_and_rest) = after_marker.strip_prefix(kind) {
                    // For quoted strings (`string "..."`), walk escaped quotes
                    // so embedded `", expected` inside the secret value cannot
                    // split the message prematurely.
                    if let Some(end) = quoted_string_end(val_and_rest) {
                        let tail = &val_and_rest[end..];
                        if tail.starts_with(", expected") {
                            return format!("{marker}{kind}<redacted>{tail}");
                        }
                    } else if let Some(exp_rel) = val_and_rest.rfind(", expected") {
                        let tail = &val_and_rest[exp_rel..];
                        return format!("{marker}{kind}<redacted>{tail}");
                    }
                    return "invalid value or type in node config".to_owned();
                }
            }
            // Value-free kinds such as `invalid type: sequence, expected ...` or
            // `invalid type: map, expected ...` / `unit` / `null`.
            if [
                "sequence,",
                "map,",
                "unit,",
                "null,",
                "option,",
                "newtype struct,",
            ]
            .iter()
            .any(|k| after_marker.starts_with(k))
            {
                return raw.to_owned();
            }
            return "invalid value or type in node config".to_owned();
        }
    }

    const UNKNOWN_VARIANT: &str = "unknown variant ";
    if let Some(after_marker) = raw.strip_prefix(UNKNOWN_VARIANT) {
        if let Some(exp_rel) = after_marker.rfind(", expected") {
            let tail = &after_marker[exp_rel..];
            return format!("{UNKNOWN_VARIANT}<redacted>{tail}");
        }
        return "unknown enum variant in node config".to_owned();
    }

    // Any unrecognized custom `serde::de::Error::custom(...)` message may embed
    // raw config values; fail closed with a fixed diagnostic (the caller still
    // attaches the offending JSON Pointer path).
    "invalid value or type in node config".to_owned()
}

fn format_json_pointer(path: &[String]) -> String {
    if path.is_empty() {
        return "/".to_owned();
    }
    let mut out = String::new();
    for segment in path {
        out.push('/');
        for ch in segment.chars() {
            match ch {
                '~' => out.push_str("~0"),
                '/' => out.push_str("~1"),
                _ => out.push(ch),
            }
        }
    }
    out
}

fn yaml_value_to_json(
    value: &serde_yaml::Value,
    path: &mut Vec<String>,
) -> Result<serde_json::Value, NodeUserConfigError> {
    match value {
        serde_yaml::Value::Null => Ok(serde_json::Value::Null),
        serde_yaml::Value::Bool(b) => Ok(serde_json::Value::Bool(*b)),
        serde_yaml::Value::String(s) => Ok(serde_json::Value::String(s.clone())),
        serde_yaml::Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(serde_json::Value::Number(i.into()))
            } else if let Some(u) = n.as_u64() {
                Ok(serde_json::Value::Number(u.into()))
            } else if let Some(f) = n.as_f64() {
                serde_json::Number::from_f64(f)
                    .map(serde_json::Value::Number)
                    .ok_or_else(|| {
                        NodeUserConfigError(format!(
                            "node config at `{}` contains a non-finite float, which cannot be represented as JSON",
                            format_json_pointer(path)
                        ))
                    })
            } else {
                Err(NodeUserConfigError(format!(
                    "node config at `{}` contains a number that cannot be represented as JSON",
                    format_json_pointer(path)
                )))
            }
        }
        serde_yaml::Value::Sequence(seq) => {
            let mut out = Vec::with_capacity(seq.len());
            for (idx, item) in seq.iter().enumerate() {
                path.push(idx.to_string());
                let converted = yaml_value_to_json(item, path);
                path.pop();
                out.push(converted?);
            }
            Ok(serde_json::Value::Array(out))
        }
        serde_yaml::Value::Mapping(map) => {
            let mut out = serde_json::Map::with_capacity(map.len());
            for (key, item) in map {
                let Some(key_str) = key.as_str() else {
                    return Err(NodeUserConfigError(format!(
                        "node config at `{}` contains a non-string mapping key, which cannot be represented as JSON",
                        format_json_pointer(path)
                    )));
                };
                path.push(key_str.to_owned());
                let converted = yaml_value_to_json(item, path);
                path.pop();
                out.insert(key_str.to_owned(), converted?);
            }
            Ok(serde_json::Value::Object(out))
        }
        serde_yaml::Value::Tagged(_) => Err(NodeUserConfigError(format!(
            "node config at `{}` contains a YAML tagged value, which cannot be represented as JSON",
            format_json_pointer(path)
        ))),
    }
}

fn check_yaml_python_compatible(
    value: &serde_yaml::Value,
    path: &mut Vec<String>,
) -> Result<(), NodeUserConfigError> {
    match value {
        serde_yaml::Value::Null
        | serde_yaml::Value::Bool(_)
        | serde_yaml::Value::Number(_)
        | serde_yaml::Value::String(_) => Ok(()),
        serde_yaml::Value::Sequence(seq) => {
            for (idx, item) in seq.iter().enumerate() {
                path.push(idx.to_string());
                let res = check_yaml_python_compatible(item, path);
                path.pop();
                res?;
            }
            Ok(())
        }
        serde_yaml::Value::Mapping(map) => {
            for (key, item) in map {
                let seg = match key {
                    serde_yaml::Value::String(s) => s.clone(),
                    serde_yaml::Value::Number(n) => n.to_string(),
                    serde_yaml::Value::Bool(b) => b.to_string(),
                    serde_yaml::Value::Null => "null".to_owned(),
                    serde_yaml::Value::Sequence(_)
                    | serde_yaml::Value::Mapping(_)
                    | serde_yaml::Value::Tagged(_) => {
                        return Err(NodeUserConfigError(format!(
                            "node config at `{}` contains an unhashable or tagged mapping key, \
                             which cannot be represented as a Python dict key",
                            format_json_pointer(path)
                        )));
                    }
                };
                path.push(seg);
                let res = check_yaml_python_compatible(item, path);
                path.pop();
                res?;
            }
            Ok(())
        }
        serde_yaml::Value::Tagged(_) => Err(NodeUserConfigError(format!(
            "node config at `{}` contains a YAML tagged value, which cannot be represented in Python",
            format_json_pointer(path)
        ))),
    }
}

mod option_node_user_config_yaml {
    use super::NodeUserConfig;
    use serde::{Deserialize, Deserializer, Serializer};

    pub(super) fn serialize<S>(
        value: &Option<NodeUserConfig>,
        serializer: S,
    ) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        match value {
            Some(config) => {
                let text = config.to_yaml_text().map_err(serde::ser::Error::custom)?;
                serializer.serialize_some(&text)
            }
            None => serializer.serialize_none(),
        }
    }

    pub(super) fn deserialize<'de, D>(deserializer: D) -> Result<Option<NodeUserConfig>, D::Error>
    where
        D: Deserializer<'de>,
    {
        let text = Option::<String>::deserialize(deserializer)?;
        text.map(|yaml| NodeUserConfig::from_yaml_text(&yaml).map_err(serde::de::Error::custom))
            .transpose()
    }
}

impl Node {
    /// A node with the given ID and every other field left at its descriptor
    /// default (the state a YAML node with only an `id:` key deserializes to).
    ///
    /// `Node` is `#[non_exhaustive]`, so other crates cannot build one with a
    /// struct literal. Start here and assign the fields you need — they are all
    /// still `pub`:
    ///
    /// ```
    /// use dora_message::descriptor::Node;
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut node = Node::new("camera".parse()?);
    /// node.path = Some("./camera".to_owned());
    /// # Ok(())
    /// # }
    /// ```
    pub fn new(id: NodeId) -> Self {
        Self {
            id,
            name: None,
            description: None,
            path: None,
            path_sha256: None,
            args: None,
            env: None,
            operators: None,
            operator: None,
            ros2: None,
            outputs: Default::default(),
            output_types: Default::default(),
            output_framing: Default::default(),
            inputs: Default::default(),
            input_types: Default::default(),
            shared_memory_pool_size: None,
            output_metadata: Default::default(),
            pattern: None,
            send_stdout_as: None,
            send_logs_as: None,
            min_log_level: None,
            max_log_size: None,
            max_rotated_files: None,
            build: None,
            git: None,
            hub: None,
            branch: None,
            tag: None,
            rev: None,
            restart_policy: Default::default(),
            max_restarts: 0,
            restart_delay: None,
            max_restart_delay: None,
            restart_window: None,
            health_check_timeout: None,
            finish_grace_secs: None,
            module: None,
            params: Default::default(),
            cpu_affinity: None,
            deploy: None,
            startup_timeout: None,
            path_fallback: None,
            config: None,
        }
    }
}

/// A [`Node`] after alias resolution and defaulting, as the daemon runs it.
#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize)]
// Same rationale as `Node`: keeps a new per-node key a minor release. This is
// where keys that are not custom-node-specific land — `cpu_affinity` and
// `deploy` are threaded `Node` -> `ResolvedNode` without passing through
// `CustomNode`. Construct with `ResolvedNode::new`; the fields remain `pub`.
// Resolution itself goes through `ResolvedNode::from_node`, the in-crate
// literal that keeps a new field a compile error.
#[non_exhaustive]
pub struct ResolvedNode {
    pub id: NodeId,
    pub name: Option<String>,
    pub description: Option<String>,
    pub env: Option<BTreeMap<String, EnvValue>>,

    #[serde(default)]
    pub cpu_affinity: Option<Vec<usize>>,

    #[serde(default)]
    pub deploy: Option<Deploy>,

    #[serde(flatten)]
    pub kind: CoreNodeKind,

    /// Arbitrary node-specific configuration carried through from [`Node::config`].
    // Appended last so existing fields keep their wire-format order, and framed
    // as YAML text so YAML-only values (`.nan`, `.inf`, tags, non-string keys)
    // survive JSON coordinator↔daemon messages unchanged.
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        with = "option_node_user_config_yaml"
    )]
    pub config: Option<NodeUserConfig>,
}

#[allow(missing_docs)]
impl ResolvedNode {
    /// A resolved node with the given ID and kind, and every other field left
    /// at its default.
    ///
    /// `ResolvedNode` is `#[non_exhaustive]`, so other crates cannot build one
    /// with a struct literal. Start here and assign the fields you need — they
    /// are all still `pub`.
    pub fn new(id: NodeId, kind: CoreNodeKind) -> Self {
        Self {
            id,
            name: None,
            description: None,
            env: None,
            cpu_affinity: None,
            deploy: None,
            kind,
            config: None,
        }
    }

    /// The resolved node for `node`'s node-level keys — `id`, `name`,
    /// `description`, `env`, `cpu_affinity`, `deploy`, `config` — around an
    /// already resolved `kind`. `env` is carried as declared; merging the
    /// dataflow-level `env` into it is the caller's job.
    ///
    /// The kind-level keys are dropped: for a custom node
    /// [`CustomNode::from_node`] has already moved them out, and a runtime
    /// node's live in its `operators`.
    ///
    /// This is a struct literal on purpose. `ResolvedNode` is
    /// `#[non_exhaustive]`, so a literal only compiles here, inside the
    /// defining crate — exactly where the compiler still insists that every
    /// field is accounted for. A field added to `ResolvedNode` is a build
    /// error on this line, not a key that resolution silently leaves at its
    /// default.
    pub fn from_node(node: Node, kind: CoreNodeKind) -> Self {
        Self {
            id: node.id,
            name: node.name,
            description: node.description,
            env: node.env,
            cpu_affinity: node.cpu_affinity,
            deploy: node.deploy,
            kind,
            config: node.config,
        }
    }

    pub fn has_git_source(&self) -> bool {
        self.kind
            .as_custom()
            .map(|n| n.source.is_git())
            .unwrap_or_default()
    }
}

#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
#[allow(clippy::large_enum_variant)]
pub enum CoreNodeKind {
    /// Dora runtime node
    #[serde(rename = "operators")]
    Runtime(RuntimeNode),
    Custom(CustomNode),
}

#[allow(missing_docs)]
impl CoreNodeKind {
    pub fn as_custom(&self) -> Option<&CustomNode> {
        match self {
            CoreNodeKind::Runtime(_) => None,
            CoreNodeKind::Custom(custom_node) => Some(custom_node),
        }
    }
}

#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(transparent)]
pub struct RuntimeNode {
    /// List of operators running in this runtime
    pub operators: Vec<OperatorDefinition>,
}

#[allow(missing_docs)]
#[derive(Debug, Serialize, Deserialize, JsonSchema, Clone)]
pub struct OperatorDefinition {
    /// Unique operator identifier within the runtime
    pub id: OperatorId,
    #[serde(flatten)]
    pub config: OperatorConfig,
}

#[allow(missing_docs)]
#[derive(Debug, Serialize, Deserialize, JsonSchema, Clone)]
// Same rationale as `Node`: keeps a new operator-level descriptor key a minor
// release. No constructor yet because nothing constructs one outside this crate
// — every instance comes from deserialization. Adding a constructor later is
// itself a minor change, so only the `#[non_exhaustive]` half is time-critical;
// open an issue if you need to build one programmatically.
#[non_exhaustive]
pub struct SingleOperatorDefinition {
    /// Operator identifier (optional for single operators)
    pub id: Option<OperatorId>,
    #[serde(flatten)]
    pub config: OperatorConfig,
}

#[allow(missing_docs)]
#[derive(Debug, Serialize, Deserialize, JsonSchema, Clone)]
// Same rationale as `Node`: keeps a new operator-level descriptor key a minor
// release. No constructor yet because nothing constructs one outside this crate
// — every instance comes from deserialization. Adding a constructor later is
// itself a minor change, so only the `#[non_exhaustive]` half is time-critical;
// open an issue if you need to build one programmatically.
//
// Kept as a `//` comment deliberately: a `///` doc here is `#[serde(flatten)]`ed
// by schemars onto `OperatorDefinition`'s entry in `dora-schema.json`, which
// YAML editors show to dataflow authors.
#[non_exhaustive]
pub struct OperatorConfig {
    /// Human-readable operator name
    pub name: Option<String>,
    /// Detailed description of the operator
    pub description: Option<String>,

    /// Input data connections
    // Unlike on `Node`, an empty key here is rejected: `OperatorConfig` is
    // `#[serde(flatten)]`ed, and flattened fields don't turn `null` into an
    // empty collection. So the schema keeps requiring an object/array.
    #[serde(default)]
    pub inputs: BTreeMap<DataId, Input>,
    /// Output data identifiers
    #[serde(default)]
    pub outputs: BTreeSet<DataId>,
    /// Optional type annotations for outputs
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub output_types: BTreeMap<DataId, String>,

    /// Per-output framing overrides. Ignored: every output is encoded as
    /// Arrow IPC (see [`OutputFraming`]).
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub output_framing: BTreeMap<DataId, OutputFraming>,

    /// Optional type annotations for inputs
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub input_types: BTreeMap<DataId, String>,

    /// Required metadata keys per output
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub output_metadata: BTreeMap<DataId, Vec<String>>,

    /// Communication pattern shorthand (e.g. `service-server`)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pattern: Option<String>,

    /// Operator source configuration (Python, shared library, etc.)
    #[serde(flatten)]
    pub source: OperatorSource,

    /// Build commands for this operator
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build: Option<String>,
    /// Redirect stdout to data output
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_stdout_as: Option<String>,
    /// Redirect structured log entries to a data output as JSON strings
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_logs_as: Option<String>,
    /// Minimum log level for this operator
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_log_level: Option<String>,
    /// Maximum log file size before rotation (e.g. "50MB", "1GB")
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_log_size: Option<String>,
    /// Maximum number of rotated log files to keep (default: 5, range: 0-100)
    ///
    /// `0` keeps the active log only, rotating the previous one away.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[schemars(range(max = 100))]
    pub max_rotated_files: Option<u32>,
}

#[allow(missing_docs)]
#[derive(Debug, Serialize, Deserialize, JsonSchema, Clone)]
#[serde(rename_all = "kebab-case")]
pub enum OperatorSource {
    SharedLibrary(String),
    Python(PythonSource),
    #[schemars(skip)]
    Wasm(String),
}
#[allow(missing_docs)]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(from = "PythonSourceDef", into = "PythonSourceDef")]
pub struct PythonSource {
    pub source: String,
    pub conda_env: Option<String>,
}

#[allow(missing_docs)]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum PythonSourceDef {
    SourceOnly(String),
    WithOptions {
        source: String,
        conda_env: Option<String>,
    },
}

impl From<PythonSource> for PythonSourceDef {
    fn from(input: PythonSource) -> Self {
        match input {
            PythonSource {
                source,
                conda_env: None,
            } => Self::SourceOnly(source),
            PythonSource { source, conda_env } => Self::WithOptions { source, conda_env },
        }
    }
}

impl From<PythonSourceDef> for PythonSource {
    fn from(value: PythonSourceDef) -> Self {
        match value {
            PythonSourceDef::SourceOnly(source) => Self {
                source,
                conda_env: None,
            },
            PythonSourceDef::WithOptions { source, conda_env } => Self { source, conda_env },
        }
    }
}

/// Built-in runtime name for shared-library operators.
pub const RUNTIME_SHARED_LIBRARY: &str = "shared-library";
/// Built-in runtime name for Python operators.
pub const RUNTIME_PYTHON: &str = "python";
/// Built-in runtime name for WebAssembly operators.
pub const RUNTIME_WASM: &str = "wasm";

impl OperatorSource {
    /// The name of the runtime that hosts operators declared with this source.
    ///
    /// This mapping is the single source of truth for "which runtime hosts this
    /// operator": the daemon's spawn logic and the CLI's build hashing key on
    /// the name rather than matching each variant.
    pub fn runtime_name(&self) -> &'static str {
        match self {
            OperatorSource::SharedLibrary(_) => RUNTIME_SHARED_LIBRARY,
            OperatorSource::Python(_) => RUNTIME_PYTHON,
            OperatorSource::Wasm(_) => RUNTIME_WASM,
        }
    }
}

#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
// See the note on `Node`: keeps a new resolved-node field a minor release.
// Construct with `CustomNode::new`; the fields remain `pub`. Resolution goes
// through `CustomNode::from_node`, the in-crate literal that keeps a new field
// a compile error rather than a silently dropped descriptor key.
#[non_exhaustive]
pub struct CustomNode {
    /// Path of the source code
    ///
    /// If you want to use a specific `conda` environment.
    /// Provide the python path within the source.
    ///
    /// source: /home/peter/miniconda3/bin/python
    ///
    /// args: some_node.py
    ///
    /// Source can match any executable in PATH.
    pub path: String,
    pub source: NodeSource,
    /// SHA-256 the `path` download must match (set for hub binary artifacts,
    /// spec §8.2). When present the daemon fetches `path` as a verified URL
    /// download regardless of confinement — the checksum is the trust anchor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_sha256: Option<String>,
    /// Args for the executable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub args: Option<String>,
    /// Environment variables injected during resolution.
    ///
    /// Not user-writable: [`Node::env`] is the YAML surface. Resolution folds
    /// it into this field, and the ROS2 bridge desugaring uses it to pass
    /// `DORA_ROS2_BRIDGE_CONFIG` to the spawned bridge binary.
    pub envs: Option<BTreeMap<String, EnvValue>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build: Option<String>,
    /// Send stdout and stderr to another node
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_stdout_as: Option<String>,
    /// Redirect structured log entries to a data output as JSON strings
    #[serde(skip_serializing_if = "Option::is_none")]
    pub send_logs_as: Option<String>,
    /// Minimum log level for this node
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_log_level: Option<String>,
    /// Maximum log file size before rotation (e.g. "50MB", "1GB")
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_log_size: Option<String>,
    /// Maximum number of rotated log files to keep (default: 5, range: 0-100)
    ///
    /// `0` keeps the active log only, rotating the previous one away.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[schemars(range(max = 100))]
    pub max_rotated_files: Option<u32>,

    #[serde(default)]
    pub restart_policy: RestartPolicy,

    /// Maximum number of restart attempts. 0 means unlimited.
    #[serde(default)]
    pub max_restarts: u32,

    /// Initial delay in seconds before restarting (exponential backoff).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restart_delay: Option<f64>,

    /// Maximum delay in seconds for exponential backoff.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_restart_delay: Option<f64>,

    /// Time window in seconds for counting restarts.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restart_window: Option<f64>,

    /// Health check timeout in seconds.
    ///
    /// When set, the daemon monitors this node for activity **once it has
    /// connected** (i.e. subscribed to events during `Node::init`). If the
    /// connected node then does not communicate with the daemon within this
    /// timeout, it is killed and the restart policy is evaluated.
    ///
    /// This bounds post-connection liveness only, not startup time: a node
    /// still in a slow cold start has not connected yet and is never killed by
    /// this watchdog. A node that hangs before it ever subscribes is therefore
    /// not reaped here either.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub health_check_timeout: Option<f64>,

    /// Per-node finish-drain grace period in seconds.
    ///
    /// Overrides the global `DORA_FINISH_DRAIN_GRACE_SECS` for this node only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish_grace_secs: Option<f64>,

    #[serde(flatten)]
    pub run_config: NodeRunConfig,

    /// Startup connection deadline in seconds.
    ///
    /// If the node process fails to connect (subscribe to events) within this
    /// many seconds after process spawn, the daemon kills the process and
    /// evaluates the `restart_policy`.
    ///
    /// Evaluated on each `health_check_interval` tick (default 5s).
    // Appended last so existing fields keep their wire-format order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub startup_timeout: Option<f64>,
    /// What to run when nothing exists at `path`, resolved like a top-level
    /// `path` (the name a module node's `path:` was written as).
    // Appended last so existing fields keep their wire-format order.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub path_fallback: Option<String>,
}

impl CustomNode {
    /// A local-source node at `path` with every other field left at its
    /// default.
    ///
    /// `CustomNode` is `#[non_exhaustive]`, so other crates cannot build one
    /// with a struct literal. Start here and assign the fields you need — they
    /// are all still `pub`.
    pub fn new(path: String) -> Self {
        Self {
            path,
            source: NodeSource::Local,
            path_sha256: None,
            args: None,
            envs: None,
            build: None,
            send_stdout_as: None,
            send_logs_as: None,
            min_log_level: None,
            max_log_size: None,
            max_rotated_files: None,
            restart_policy: Default::default(),
            max_restarts: 0,
            restart_delay: None,
            max_restart_delay: None,
            restart_window: None,
            health_check_timeout: None,
            finish_grace_secs: None,
            run_config: NodeRunConfig::default(),
            startup_timeout: None,
            path_fallback: None,
        }
    }

    /// Move the custom-node keys out of `node` into a `CustomNode` at `path`.
    ///
    /// Every key that all custom-node kinds resolve identically is taken from
    /// `node`, leaving its `Option`s empty and its collections cleared. What
    /// stays behind are the node-level keys — `id`, `name`, `description`,
    /// `env`, `cpu_affinity`, `deploy` — for [`ResolvedNode::from_node`] to
    /// consume next, plus the kind-selection keys (`git`, `hub`, `operators`,
    /// `ros2`, …) that classification has already read.
    ///
    /// `source` and `envs` stay at their defaults: they are the two keys whose
    /// value depends on the node kind, so the caller sets them — `source` from
    /// classification for a `path:` node, `envs` for the ROS2 bridge, whose
    /// `path` is its fixed binary.
    ///
    /// This is a struct literal on purpose. `CustomNode` and `NodeRunConfig`
    /// are `#[non_exhaustive]`, so a literal only compiles here, inside the
    /// defining crate — exactly where the compiler still insists that every
    /// field is accounted for. A key added to either struct is a build error
    /// on this line, not a descriptor key that parses and is then silently
    /// dropped. `dora-core`'s `every_custom_node_field_is_carried_through`
    /// checks the values on top.
    pub fn from_node(node: &mut Node, path: String) -> Self {
        Self {
            path,
            source: NodeSource::Local,
            path_sha256: node.path_sha256.take(),
            args: node.args.take(),
            envs: None,
            build: node.build.take(),
            send_stdout_as: node.send_stdout_as.take(),
            send_logs_as: node.send_logs_as.take(),
            min_log_level: node.min_log_level.take(),
            max_log_size: node.max_log_size.take(),
            max_rotated_files: node.max_rotated_files.take(),
            restart_policy: node.restart_policy,
            max_restarts: node.max_restarts,
            restart_delay: node.restart_delay.take(),
            max_restart_delay: node.max_restart_delay.take(),
            restart_window: node.restart_window.take(),
            health_check_timeout: node.health_check_timeout.take(),
            finish_grace_secs: node.finish_grace_secs.take(),
            run_config: NodeRunConfig {
                inputs: std::mem::take(&mut node.inputs),
                outputs: std::mem::take(&mut node.outputs),
                output_types: std::mem::take(&mut node.output_types),
                output_framing: std::mem::take(&mut node.output_framing),
                input_types: std::mem::take(&mut node.input_types),
                shared_memory_pool_size: node.shared_memory_pool_size.take(),
            },
            startup_timeout: node.startup_timeout.take(),
            path_fallback: node.path_fallback.take(),
        }
    }
}

#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub enum NodeSource {
    Local,
    GitBranch {
        repo: String,
        rev: Option<GitRepoRev>,
    },
}

#[allow(missing_docs)]
impl NodeSource {
    pub fn is_git(&self) -> bool {
        matches!(self, Self::GitBranch { .. })
    }
}

#[allow(missing_docs)]
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
pub enum GitRepoRev {
    Branch(String),
    Tag(String),
    Rev(String),
}

// The value of an `env:` entry. (A plain comment, not a doc comment:
// schemars would publish a doc comment as the `EnvValue` description in
// `dora-schema.json`.)
//
// A native YAML/JSON bool or number keeps its type, except an integer
// in `i64::MAX + 1 ..= u64::MAX`, which keeps its exact digits as a string.
// An integer outside `i64::MIN ..= u64::MAX` is a parse error in YAML, but
// serde_json hands it over as an `f64`, so a JSON descriptor still rounds it
// (the CLI -> coordinator -> daemon hops are unaffected: by then such a value
// is already a string). Quote it to keep it exact. A string has its
// `$VAR` / `${VAR}` references expanded and is then typed as a bool or
// number only when that is lossless, i.e. when the typed value prints
// back as exactly the same text. `"8080"` and `${PORT}` (= 8080) still
// become `Integer(8080)`, as in every 1.x release, but `"1.10"`, `"007"`
// and `"1e3"` stay strings instead of reaching the node as `1.1`, `7` and
// `1000`.
//
// The expansion happens on every decode, and the descriptor is decoded
// once per hop (CLI -> coordinator -> daemon -> node, the coordinator's
// persisted store, the CLI's hub session file, and any future one). So a
// string is serialized with each `$` written as `$$`, which the next decode
// turns back into `$`: the value the CLI expanded reaches the node verbatim
// instead of being expanded again against the receiving host's environment
// (#3947). Released 1.x peers decode that the same way.
//
// Escaping here, unconditionally, rather than only at the specific places
// that happen to send a `Descriptor` across a hop today, is deliberate:
// every encode is then safe by construction, and a new hop added later does
// not need to remember to opt in. The cost is that the three places that
// serialize an already-decoded `Descriptor` straight to user code and never
// decode it back — the Python node's `dataflow_descriptor()`, a Python
// operator's `self.dataflow_descriptor`, the C++ `dataflow_descriptor_json`
// — see the escaped form too. Each of those undoes it with
// `descriptor_for_display` below rather than this type gaining an unescaped
// mode (#4067).
#[allow(missing_docs)]
#[derive(Debug, Clone, PartialEq, Serialize, JsonSchema)]
#[serde(untagged)]
pub enum EnvValue {
    Bool(bool),
    Integer(i64),
    Float(f64),
    #[serde(serialize_with = "serialize_escaping_dollars")]
    String(String),
}

/// `s` with each `$` written as `$$`, which is what `$` expands from, so the
/// next decode restores `s`.
fn serialize_escaping_dollars<S: serde::Serializer>(
    s: &str,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    if s.contains('$') {
        serializer.serialize_str(&s.replace('$', "$$"))
    } else {
        serializer.serialize_str(s)
    }
}

/// `descriptor` as the three introspection points hand it to user code:
/// `Node.dataflow_descriptor()` (Python), a Python operator's
/// `self.dataflow_descriptor`, and the C++ `dataflow_descriptor_json`.
///
/// Serializing a `Descriptor` directly always escapes `$` as `$$` in every
/// `env` string (see the comment on `EnvValue`), because the same
/// `Serialize` impl is also how a `Descriptor` crosses a dora-to-dora wire
/// hop. These three callers serialize the same, already-decoded
/// `Descriptor` with no decode step after to undo that, so without this
/// they would show the wire form instead of the real value (#4067). This
/// walks only the two places `env` actually appears — `descriptor.env` and
/// each node's `env` — rather than unescaping the whole serialized tree,
/// so an unrelated string that happens to contain `$$` (a `build:` command,
/// a description, ...) is left alone.
///
/// Returns the serialize error rather than unwrapping it: these callers run
/// at an FFI boundary (the C++ `dataflow_descriptor_json`, pyo3), where a
/// panic is undefined behaviour, and the originals already returned a
/// fallible result here.
pub fn descriptor_for_display(
    descriptor: &Descriptor,
) -> Result<serde_json::Value, serde_json::Error> {
    let mut value = serde_json::to_value(descriptor)?;
    if let Some(env) = value.get_mut("env") {
        unescape_json_env_map(env);
    }
    if let Some(nodes) = value
        .get_mut("nodes")
        .and_then(|nodes| nodes.as_array_mut())
    {
        for node in nodes {
            if let Some(env) = node.get_mut("env") {
                unescape_json_env_map(env);
            }
        }
    }
    Ok(value)
}

/// Undoes [`serialize_escaping_dollars`] on every string value of a JSON
/// object already known to be one `env:` map, in place.
fn unescape_json_env_map(env: &mut serde_json::Value) {
    if let Some(map) = env.as_object_mut() {
        for value in map.values_mut() {
            if let serde_json::Value::String(s) = value {
                *s = s.replace("$$", "$");
            }
        }
    }
}

thread_local! {
    static MODULE_DIR: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
}

/// Decode a module from the original YAML, resolving `$MODULE_DIR` in its
/// environment strings alongside ordinary host variables.
#[doc(hidden)]
pub fn deserialize_module_yaml<'de, T: Deserialize<'de>>(
    yaml: &'de [u8],
    module_dir: &str,
) -> Result<T, serde_yaml::Error> {
    // Serde's nested EnvValue visitor has no context parameter. Confine the
    // override to this synchronous decode, including nesting and unwinding.
    struct Restore(Option<String>);
    impl Drop for Restore {
        fn drop(&mut self) {
            MODULE_DIR.replace(self.0.take());
        }
    }
    let _restore = Restore(MODULE_DIR.replace(Some(module_dir.to_owned())));
    serde_yaml::from_slice(yaml)
}

fn expand_env_value<'de, D: serde::Deserializer<'de>>(de: D) -> Result<String, D::Error> {
    let raw = String::deserialize(de)?;
    MODULE_DIR.with_borrow(|dir| {
        shellexpand::env_with_context(&raw, |name| {
            if name == "MODULE_DIR"
                && let Some(dir) = dir
            {
                return Ok(Some(dir.clone()));
            }
            std::env::var(name).map(Some)
        })
        .map(|value| value.into_owned())
        .map_err(serde::de::Error::custom)
    })
}

impl<'de> Deserialize<'de> for EnvValue {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Raw {
            Bool(bool),
            Integer(i64),
            // Before `Float`, which would round it to the nearest `f64`.
            Unsigned(u64),
            Float(f64),
            #[serde(deserialize_with = "expand_env_value")]
            String(String),
        }
        Ok(match Raw::deserialize(deserializer)? {
            Raw::Bool(b) => EnvValue::Bool(b),
            Raw::Integer(i) => EnvValue::Integer(i),
            // Above `i64::MAX`, so `Integer` cannot hold it: keep its digits.
            Raw::Unsigned(u) => EnvValue::String(u.to_string()),
            Raw::Float(f) if f.is_finite() => EnvValue::Float(f),
            // A non-finite native float (`.inf`, `.nan`, or a literal such as
            // `1e400` that overflows): JSON has no encoding for it (serde_json
            // writes `null`), so a `Float` would not survive the CLI ->
            // coordinator hop. Keep the text that `Float` prints as (`inf`,
            // `-inf`, `NaN`), i.e. what the node's env var would have held.
            Raw::Float(f) => EnvValue::String(f.to_string()),
            Raw::String(s) => EnvValue::from_string_lossless(s),
        })
    }
}

impl EnvValue {
    /// Type `s` as a bool or number if that prints back as exactly `s`,
    /// and keep it a string otherwise. `inf` and `NaN` stay strings: JSON
    /// has no encoding for a non-finite float (serde_json writes `null`),
    /// so the descriptor would not survive the coordinator -> daemon hop.
    fn from_string_lossless(s: String) -> Self {
        let typed = if let Ok(b) = s.parse() {
            EnvValue::Bool(b)
        } else if let Ok(i) = s.parse() {
            EnvValue::Integer(i)
        } else if let Ok(f) = s.parse::<f64>()
            && f.is_finite()
        {
            EnvValue::Float(f)
        } else {
            return EnvValue::String(s);
        };
        if typed.to_string() == s {
            typed
        } else {
            EnvValue::String(s)
        }
    }
}

impl fmt::Display for EnvValue {
    fn fmt(&self, fmt: &mut fmt::Formatter) -> fmt::Result {
        match self {
            EnvValue::Bool(bool) => fmt.write_str(&bool.to_string()),
            EnvValue::Integer(i64) => fmt.write_str(&i64.to_string()),
            EnvValue::Float(f64) => fmt.write_str(&f64.to_string()),
            EnvValue::String(str) => fmt.write_str(str),
        }
    }
}

/// ROS2 bridge configuration for declarative ROS2 bridging.
///
/// This allows nodes to interact with ROS2 topics, services, and actions
/// without writing any custom code. The framework spawns a bridge binary that
/// handles the ROS2 DDS communication and Arrow data conversion.
///
/// Exactly one of `topic`, `topics`, `service`, or `action` must be set.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// The `ros2:` key is outside the 1.x stability guarantee (docs/api-rust.md,
// "Stability scope at 1.0"), so it has to be able to gain keys in a minor
// release. A new field on an exhaustive struct breaks every struct literal,
// which `cargo-semver-checks` reports as a major change. Start from
// `Ros2BridgeConfig::default()` and assign the fields you need; they are all
// still `pub`.
#[non_exhaustive]
pub struct Ros2BridgeConfig {
    /// Native transport used to communicate with the ROS2 graph.
    ///
    /// Defaults to the existing DDS implementation.
    #[serde(default)]
    pub transport: Ros2TransportConfig,

    /// ROS2 topic name (e.g. "/camera/image_raw").
    /// Mutually exclusive with `topics`, `service`, `action`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topic: Option<String>,

    /// ROS2 message type (e.g. "sensor_msgs/Image").
    /// Required when `topic` is set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub message_type: Option<String>,

    /// Direction: subscribe (ROS2 -> Dora) or publish (Dora -> ROS2).
    /// Defaults to subscribe. Only used with `topic`/`topics`.
    #[serde(default)]
    pub direction: Ros2Direction,

    /// Multiple topics on a single ROS2 node context.
    /// Mutually exclusive with `topic`, `service`, `action`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub topics: Option<Vec<Ros2TopicConfig>>,

    /// ROS2 service name (e.g. "/add_two_ints").
    /// Mutually exclusive with `topic`, `topics`, `action`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub service: Option<String>,

    /// ROS2 service type (e.g. "example_interfaces/AddTwoInts").
    /// Required when `service` is set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub service_type: Option<String>,

    /// ROS2 action name (e.g. "/navigate").
    /// Mutually exclusive with `topic`, `topics`, `service`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub action: Option<String>,

    /// ROS2 action type (e.g. "nav2_msgs/NavigateToPose").
    /// Required when `action` is set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub action_type: Option<String>,

    /// Role: client or server. Required for `service` and `action`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub role: Option<Ros2Role>,

    /// QoS policies applied to all topics (can be overridden per-topic).
    #[serde(default)]
    // An empty key is YAML `null`, which deserializes to the default.
    #[schemars(with = "Option<Ros2QosConfig>")]
    pub qos: Ros2QosConfig,

    /// ROS2 namespace (default: "/").
    #[serde(default = "default_ros2_namespace")]
    pub namespace: String,

    /// ROS2 node name. Defaults to the dora node id.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node_name: Option<String>,
}

impl Default for Ros2BridgeConfig {
    fn default() -> Self {
        Self {
            transport: Ros2TransportConfig::default(),
            topic: None,
            message_type: None,
            direction: Ros2Direction::default(),
            topics: None,
            service: None,
            service_type: None,
            action: None,
            action_type: None,
            role: None,
            qos: Ros2QosConfig::default(),
            namespace: default_ros2_namespace(),
            node_name: None,
        }
    }
}

/// Native transport used by a ROS2 bridge context.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Ros2TransportConfig {
    /// The existing `ros2-client` and RustDDS transport.
    #[default]
    Dds,
    /// Direct interoperability with `rmw_zenoh_cpp` peers.
    Zenoh {
        /// Wire-compatibility profile used by the target ROS2 distribution.
        compatibility: RmwZenohCompatibility,
        /// Optional Zenoh session configuration path.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        config_uri: Option<PathBuf>,
    },
}

/// Wire-compatibility profile for the `rmw_zenoh_cpp` protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum RmwZenohCompatibility {
    /// ROS2 Humble, whose endpoint identity uses `TypeHashNotSupported`.
    Humble,
    /// ROS2 distributions whose endpoint identity uses REP-2016 type hashes.
    Rep2016,
}

/// Role of a ROS2 service or action bridge node.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Ros2Role {
    /// Client: sends requests/goals, receives responses/results.
    Client,
    /// Server: receives requests, sends responses.
    Server,
}

fn default_ros2_namespace() -> String {
    "/".to_string()
}

/// Configuration for a single ROS2 topic in multi-topic mode.
#[derive(Debug, Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// See the note on `Ros2BridgeConfig`. Construct with `Ros2TopicConfig::new`.
#[non_exhaustive]
pub struct Ros2TopicConfig {
    /// ROS2 topic name.
    pub topic: String,

    /// ROS2 message type (e.g. "geometry_msgs/Twist").
    pub message_type: String,

    /// Direction: subscribe or publish.
    #[serde(default)]
    pub direction: Ros2Direction,

    /// Maps to an dora output id (for subscribe direction).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output: Option<String>,

    /// Maps to an dora input id (for publish direction).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub input: Option<String>,

    /// Per-topic QoS override.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub qos: Option<Ros2QosConfig>,
}

/// Strip the leading `/` of a ROS2 topic name, then map any remaining `/` to
/// `_` (e.g. `/robot/scan` -> `robot_scan`).
///
/// ```
/// use dora_message::descriptor::derive_port_id;
///
/// assert_eq!(derive_port_id("/robot/scan"), "robot_scan");
/// assert_eq!(derive_port_id("scan"), "scan");
/// ```
pub fn derive_port_id(topic: &str) -> String {
    topic.trim_start_matches('/').replace('/', "_")
}

impl Ros2TopicConfig {
    /// A `subscribe` topic of type `message_type` with every option left at
    /// its default (the state a YAML entry with only `topic` and
    /// `message_type` deserializes to).
    ///
    /// `Ros2TopicConfig` is `#[non_exhaustive]`, so other crates cannot build
    /// one with a struct literal. Start here and assign the options you need —
    /// the fields are all still `pub`.
    pub fn new(topic: String, message_type: String) -> Self {
        Self {
            topic,
            message_type,
            direction: Ros2Direction::default(),
            output: None,
            input: None,
            qos: None,
        }
    }

    /// The dora output a `subscribe` topic feeds: the explicit `output:`
    /// mapping, or the topic-derived id when that is unset.
    ///
    /// Both the descriptor validator (`dora-core`) and the ros2 bridge node
    /// depend on producing the *same* id — the validator rejects configs whose
    /// port is not declared precisely because the bridge would otherwise
    /// silently drop the data — so the rule lives here in the shared message
    /// crate rather than being duplicated at each call site.
    pub fn output_port_id(&self) -> String {
        self.output
            .clone()
            .unwrap_or_else(|| derive_port_id(&self.topic))
    }

    /// The dora input a `publish` topic consumes; the counterpart of
    /// [`Self::output_port_id`].
    pub fn input_port_id(&self) -> String {
        self.input
            .clone()
            .unwrap_or_else(|| derive_port_id(&self.topic))
    }
}

/// The dora port a **single-topic** (`topic:`) ros2 bridge binds to, or `None`
/// when `declared_ports` leaves the choice ambiguous.
///
/// Single-topic mode has no explicit `output:`/`input:` field, so the port comes
/// from the node's declaration — `docs/ros2-bridge.md`: "In single-topic mode,
/// the node's declared `outputs` or `inputs` are used directly". Preferring the
/// topic-derived id when it *is* declared keeps a node that declares an extra
/// port (a `send_stdout_as` output, say) resolvable instead of ambiguous.
///
/// Both the descriptor resolver, which bakes the resolved id into the bridge
/// config, and the validator, which rejects the ambiguous case, call this — a
/// wrong choice here binds the bridge to a port nothing is wired to and drops
/// every message silently.
///
/// ```
/// use dora_message::descriptor::single_topic_port_id;
///
/// // The topic-derived id is preferred when the node declares it...
/// assert_eq!(
///     single_topic_port_id("/robot/scan", &["robot_scan", "status"]),
///     Some("robot_scan".to_string()),
/// );
/// // ...otherwise a node that declares a single port resolves to that port...
/// assert_eq!(
///     single_topic_port_id("/robot/scan", &["lidar"]),
///     Some("lidar".to_string()),
/// );
/// // ...but several non-matching ports leave the choice ambiguous.
/// assert_eq!(single_topic_port_id("/robot/scan", &["a", "b"]), None);
/// ```
pub fn single_topic_port_id(topic: &str, declared_ports: &[&str]) -> Option<String> {
    let derived = derive_port_id(topic);
    if declared_ports.contains(&derived.as_str()) {
        return Some(derived);
    }
    match declared_ports {
        [sole_port] => Some((*sole_port).to_owned()),
        _ => None,
    }
}

/// Direction of ROS2 bridge communication.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Ros2Direction {
    /// Subscribe: receive from ROS2, forward to dora outputs.
    #[default]
    Subscribe,
    /// Publish: receive from dora inputs, publish to ROS2.
    Publish,
}

/// ROS2 Quality of Service configuration.
#[derive(Debug, Clone, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
// See the note on `Ros2BridgeConfig`. Start from `Ros2QosConfig::default()`.
#[non_exhaustive]
pub struct Ros2QosConfig {
    /// Use reliable transport (default: false = best effort).
    #[serde(default)]
    pub reliable: bool,

    /// Durability: "volatile" (default), "transient_local".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub durability: Option<String>,

    /// Liveliness: "automatic" (default), "manual_by_participant", "manual_by_topic".
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub liveliness: Option<String>,

    /// Lease duration in seconds (default: infinity).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lease_duration: Option<f64>,

    /// Max blocking time in seconds for reliable transport.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_blocking_time: Option<f64>,

    /// History depth for KeepLast policy (default: 1).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub keep_last: Option<i32>,

    /// Use KeepAll history policy instead of KeepLast.
    #[serde(default)]
    pub keep_all: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A quoted `env:` value must reach the node verbatim. The derived
    /// untagged enum parsed strings into the first matching variant, so
    /// `"1.10"` became `1.1` and `"007"` became `7`.
    #[test]
    fn env_value_keeps_quoted_strings_verbatim() {
        for quoted in [
            "1.10",
            "007",
            "+5",
            "1e3",
            "1.0",
            "12345678901234567890",
            "inf",
            "-inf",
            "NaN",
        ] {
            let yaml = format!("\"{quoted}\"");
            let value: EnvValue = serde_yaml::from_str(&yaml).unwrap();
            assert_eq!(value, EnvValue::String(quoted.into()), "yaml {yaml}");

            // ...and survives the JSON hops CLI -> coordinator -> daemon.
            let json = serde_json::to_string(&value).unwrap();
            let value: EnvValue = serde_json::from_str(&json).unwrap();
            assert_eq!(value.to_string(), quoted, "json {json}");
        }
    }

    /// Strings that type losslessly keep the bool/number type every 1.x
    /// release gave them, so `dataflow_descriptor()` consumers see no change.
    #[test]
    fn env_value_types_lossless_strings() {
        let parse = |yaml: &str| serde_yaml::from_str::<EnvValue>(yaml).unwrap();
        assert_eq!(parse("\"true\""), EnvValue::Bool(true));
        assert_eq!(parse("\"8080\""), EnvValue::Integer(8080));
        assert_eq!(parse("\"-3\""), EnvValue::Integer(-3));
        assert_eq!(parse("\"1.5\""), EnvValue::Float(1.5));
    }

    #[test]
    fn env_value_keeps_native_types() {
        let parse = |yaml: &str| serde_yaml::from_str::<EnvValue>(yaml).unwrap();
        assert_eq!(parse("true"), EnvValue::Bool(true));
        assert_eq!(parse("8080"), EnvValue::Integer(8080));
        assert_eq!(parse("-3"), EnvValue::Integer(-3));
        assert_eq!(parse("1.5"), EnvValue::Float(1.5));
        assert_eq!(parse("hello"), EnvValue::String("hello".into()));
    }

    /// A native YAML `.inf` / `.nan` has no JSON encoding (serde_json
    /// writes `null`), so as a `Float` it made the coordinator reject the
    /// whole `dora start`. It must stay the string the node would have seen
    /// and survive the JSON hops CLI -> coordinator -> daemon.
    #[test]
    fn env_value_keeps_non_finite_native_floats_as_strings() {
        for (yaml, text) in [(".inf", "inf"), ("-.inf", "-inf"), (".nan", "NaN")] {
            let value: EnvValue = serde_yaml::from_str(yaml).unwrap();
            assert_eq!(value, EnvValue::String(text.into()), "yaml {yaml}");

            let json = serde_json::to_string(&value).unwrap();
            let value: EnvValue = serde_json::from_str(&json).unwrap();
            assert_eq!(value.to_string(), text, "json {json}");
        }
    }

    /// A native integer above `i64::MAX` reaches the node with its exact
    /// digits, not rounded through `f64` (`12345678901234567890` used to
    /// arrive as `12345678901234567000`).
    #[test]
    fn env_value_keeps_large_native_integers_exact() {
        for text in [
            "9223372036854775808",
            "12345678901234567890",
            "18446744073709551615",
        ] {
            let value: EnvValue = serde_yaml::from_str(text).unwrap();
            assert_eq!(value.to_string(), text, "yaml {text}");

            let json = serde_json::to_string(&value).unwrap();
            let value: EnvValue = serde_json::from_str(&json).unwrap();
            assert_eq!(value.to_string(), text, "json {json}");
        }
    }

    /// Strings still expand `$VAR` references, quoted or not, and the result
    /// is typed by the same lossless rule.
    #[test]
    fn env_value_expands_variables_in_strings() {
        let parse = |yaml: &str| serde_yaml::from_str::<EnvValue>(yaml).unwrap();
        for unquoted in [false, true] {
            let q = if unquoted { "" } else { "\"" };
            let parse_ref = |default: &str| {
                parse(&format!(
                    "{q}${{DORA_TEST_ENV_VALUE_UNSET_VAR:-{default}}}{q}"
                ))
            };
            assert_eq!(parse_ref("1.10"), EnvValue::String("1.10".into()));
            assert_eq!(parse_ref("8080"), EnvValue::Integer(8080));
            assert_eq!(parse_ref("true"), EnvValue::Bool(true));
        }
        assert_eq!(
            parse("\"v${DORA_TEST_ENV_VALUE_UNSET_VAR:-2}\""),
            EnvValue::String("v2".into())
        );
        assert!(serde_yaml::from_str::<EnvValue>("\"$DORA_TEST_ENV_VALUE_UNSET_VAR\"").is_err());
    }

    /// A string whose expansion contains `$` must not be expanded again by
    /// the next decode, which runs in the coordinator, the daemon and the
    /// node against *their* environments (#3947). `$${...}` is how a value
    /// containing `${...}` gets into memory without a CLI-side variable;
    /// `DORA_TEST_ENV_VALUE_UNSET_VAR` is unset, so a second expansion would
    /// fail the decode instead of passing by accident.
    #[test]
    fn env_value_is_not_expanded_again_after_a_round_trip() {
        let yaml = "env:\n  X: $${DORA_TEST_ENV_VALUE_UNSET_VAR}\n  \
                    PW: p$$ssw0rd\n  TAIL: cost$$\nnodes: []\n";
        let descriptor: Descriptor = serde_yaml::from_str(yaml).unwrap();
        let expected = BTreeMap::from([
            (
                "X".to_string(),
                EnvValue::String("${DORA_TEST_ENV_VALUE_UNSET_VAR}".into()),
            ),
            ("PW".to_string(), EnvValue::String("p$ssw0rd".into())),
            ("TAIL".to_string(), EnvValue::String("cost$".into())),
        ]);
        assert_eq!(descriptor.env.as_ref(), Some(&expected));

        // Every hop: CLI -> coordinator -> daemon -> node over JSON.
        let mut current = descriptor;
        for hop in 0..3 {
            let json = serde_json::to_string(&current).unwrap();
            current = serde_json::from_str(&json)
                .unwrap_or_else(|e| panic!("JSON hop {hop} failed: {e}\n{json}"));
            assert_eq!(current.env.as_ref(), Some(&expected), "JSON hop {hop}");
        }
        // The YAML session file the CLI writes and rereads for `hub:` dataflows.
        let yaml = serde_yaml::to_string(&current).unwrap();
        let reread: Descriptor = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(reread.env.as_ref(), Some(&expected), "YAML\n{yaml}");
    }

    /// Strings without `$` and typed values keep the plain encoding, so the
    /// common case stays byte-identical to what 1.x peers send.
    #[test]
    fn env_value_serializes_without_dollar_unchanged() {
        let json = |v: EnvValue| serde_json::to_string(&v).unwrap();
        assert_eq!(json(EnvValue::String("hello".into())), "\"hello\"");
        assert_eq!(json(EnvValue::String("1.10".into())), "\"1.10\"");
        assert_eq!(json(EnvValue::Integer(8080)), "8080");
        assert_eq!(json(EnvValue::Float(1.5)), "1.5");
        assert_eq!(json(EnvValue::Bool(true)), "true");
        assert_eq!(json(EnvValue::String("a$b".into())), "\"a$$b\"");
    }

    /// `Node.dataflow_descriptor()` (Python), a Python operator's
    /// `self.dataflow_descriptor`, and the C++ `dataflow_descriptor_json`
    /// all serialize an already-decoded `Descriptor` directly, with no
    /// further decode step to undo the wire escape — `descriptor_for_display`
    /// is what each of them must go through instead of a bare
    /// `serde_json::to_value`/`pythonize` call (#4067).
    #[test]
    fn descriptor_for_display_shows_the_raw_value() {
        let mut node = Node::new("n".parse().unwrap());
        node.env = Some(BTreeMap::from([(
            "K".to_string(),
            EnvValue::String("a$b".into()),
        )]));
        let mut descriptor = Descriptor::new(vec![node]);
        descriptor.env = Some(BTreeMap::from([(
            "PRICE".to_string(),
            EnvValue::String("50$ off".into()),
        )]));

        // A bare serialize still shows the wire-escaped form.
        let wire = serde_json::to_value(&descriptor).unwrap();
        assert_eq!(wire["env"]["PRICE"], "50$$ off");
        assert_eq!(wire["nodes"][0]["env"]["K"], "a$$b");

        // `descriptor_for_display` undoes it, at both `env` locations.
        let display = descriptor_for_display(&descriptor).unwrap();
        assert_eq!(display["env"]["PRICE"], "50$ off");
        assert_eq!(display["nodes"][0]["env"]["K"], "a$b");
    }

    /// `descriptor_for_display` targets only `env`/`nodes[].env`, so a `$$`
    /// elsewhere in the descriptor (a path, a description, ...) that has
    /// nothing to do with the escape must survive unchanged.
    #[test]
    fn descriptor_for_display_leaves_unrelated_dollar_signs_alone() {
        let mut node = Node::new("n".parse().unwrap());
        node.path = Some("echo $$ not an env escape".into());
        let descriptor = Descriptor::new(vec![node]);
        let display = descriptor_for_display(&descriptor).unwrap();
        assert_eq!(display["nodes"][0]["path"], "echo $$ not an env escape");
    }

    /// Assert that `constructed` serializes to exactly what `yaml`
    /// deserializes to — that a hand-written constructor agrees with the
    /// per-field `#[serde(default)]`s.
    ///
    /// The two are independent sources of the same defaults, and both are
    /// used in production: the daemon builds dynamically registered nodes
    /// through `Node::new` (`Daemon::handle_add_node`) and declared nodes
    /// through serde, so a divergence — say a field that later grows a
    /// `#[serde(default = "…")]` custom default — would silently give the two
    /// kinds different configuration.
    fn assert_matches_yaml_defaults<T: Serialize + serde::de::DeserializeOwned>(
        yaml: &str,
        constructed: T,
        what: &str,
    ) {
        let from_yaml: T = serde_yaml::from_str(yaml).unwrap();
        assert_eq!(
            serde_yaml::to_value(&from_yaml).unwrap(),
            serde_yaml::to_value(&constructed).unwrap(),
            "`{what}` drifted from the defaults serde applies"
        );
    }

    /// `Node::new` must agree with what serde produces for a YAML node that
    /// sets nothing but `id`.
    #[test]
    fn node_new_matches_yaml_defaults() {
        assert_matches_yaml_defaults(
            "id: some-node\n",
            Node::new("some-node".to_owned().into()),
            "Node::new",
        );
    }

    /// The same contract for the other constructors this crate hands out.
    ///
    /// `Descriptor::new` is what the coordinator's `AddNode` resolution and the
    /// daemon's bench support build from; `Deploy::default()` and
    /// `Debug::default()` are the documented entry points for `deploy:` and
    /// `debug:`; `NodeRunConfig::default()` is the runtime node's I/O config in
    /// the daemon while custom nodes deserialize theirs.
    ///
    /// `CustomNode::new` is not covered here: `source` and `envs` have no serde
    /// default, so there is no "nothing set" YAML for it. Its guard is
    /// `CustomNode::from_node` — a struct literal in this crate, so a new field
    /// is a compile error — plus
    /// `dora_core::descriptor::tests::every_custom_node_field_is_carried_through`
    /// for the values.
    #[test]
    fn constructors_match_yaml_defaults() {
        assert_matches_yaml_defaults(
            "nodes: []\n",
            Descriptor::new(Vec::new()),
            "Descriptor::new",
        );
        assert_matches_yaml_defaults("{}\n", Deploy::default(), "Deploy::default");
        assert_matches_yaml_defaults("{}\n", Debug::default(), "Debug::default");
        assert_matches_yaml_defaults("{}\n", NodeRunConfig::default(), "NodeRunConfig::default");
        assert_matches_yaml_defaults(
            "from: a\nto: b\n",
            TypeRuleDef::new("a".to_owned(), "b".to_owned()),
            "TypeRuleDef::new",
        );
    }

    #[test]
    fn ros2_transport_defaults_to_dds() {
        let config: Ros2BridgeConfig =
            serde_yaml::from_str("topic: /chatter\nmessage_type: std_msgs/String\n").unwrap();
        assert!(matches!(config.transport, Ros2TransportConfig::Dds));
    }

    #[test]
    fn ros2_transport_parses_humble_zenoh() {
        let config: Ros2BridgeConfig = serde_yaml::from_str(
            "transport:\n  kind: zenoh\n  compatibility: humble\n  config_uri: /tmp/rmw.json5\n\
             topic: /chatter\nmessage_type: std_msgs/String\n",
        )
        .unwrap();
        assert_eq!(
            config.transport,
            Ros2TransportConfig::Zenoh {
                compatibility: RmwZenohCompatibility::Humble,
                config_uri: Some("/tmp/rmw.json5".into()),
            }
        );
    }

    #[test]
    fn ros2_transport_rejects_unknown_zenoh_compatibility() {
        let error = serde_yaml::from_str::<Ros2BridgeConfig>(
            "transport:\n  kind: zenoh\n  compatibility: automatic\n\
             topic: /chatter\nmessage_type: std_msgs/String\n",
        )
        .unwrap_err();
        assert!(error.to_string().contains("unknown variant `automatic`"));
    }

    #[test]
    fn single_topic_port_uses_the_sole_declared_port() {
        // `docs/ros2-bridge.md`: single-topic mode uses the declared port
        // directly, so `/turtle1/pose` binds to `pose` and not to the
        // topic-derived `turtle1_pose`.
        assert_eq!(
            single_topic_port_id("/turtle1/pose", &["pose"]),
            Some("pose".to_owned())
        );
    }

    #[test]
    fn single_topic_port_prefers_a_declared_topic_derived_id() {
        // A second declared port (here a `send_stdout_as` output) would make the
        // choice ambiguous, but the topic-derived id is itself declared.
        assert_eq!(
            single_topic_port_id("/turtle1/pose", &["log", "turtle1_pose"]),
            Some("turtle1_pose".to_owned())
        );
    }

    #[test]
    fn single_topic_port_is_ambiguous_with_several_unrelated_ports() {
        assert_eq!(
            single_topic_port_id("/turtle1/pose", &["pose", "log"]),
            None
        );
    }

    #[test]
    fn single_topic_port_needs_a_declared_port() {
        assert_eq!(single_topic_port_id("/turtle1/pose", &[]), None);
    }

    #[test]
    fn output_framing_defaults_to_raw() {
        let yaml = r#"
nodes:
  - id: test
    path: test.py
    outputs:
      - data
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        assert!(desc.nodes[0].output_framing.is_empty());
    }

    #[test]
    fn output_framing_parses_arrow_ipc() {
        let yaml = r#"
nodes:
  - id: test
    path: test.py
    outputs:
      - data
    output_framing:
      data: arrow-ipc
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        assert_eq!(
            desc.nodes[0].output_framing.get::<DataId>(&"data".into()),
            Some(&OutputFraming::ArrowIpc)
        );
    }

    #[test]
    fn cpu_affinity_parses() {
        let yaml = r#"
nodes:
  - id: test
    path: test.py
    cpu_affinity: [0, 2, 4]
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        assert_eq!(desc.nodes[0].cpu_affinity, Some(vec![0, 2, 4]));
    }

    #[test]
    fn cpu_affinity_defaults_to_none() {
        let yaml = r#"
nodes:
  - id: test
    path: test.py
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        assert_eq!(desc.nodes[0].cpu_affinity, None);
    }

    fn user_config_of(yaml: &str) -> NodeUserConfig {
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        desc.nodes[0]
            .config
            .clone()
            .expect("config should be parsed")
    }

    #[test]
    fn node_config_parses_arbitrary_yaml_and_defaults_to_none() {
        let yaml = r#"
nodes:
  - id: base-controller
    path: ./dora-rtos-bridge-node
    config:
      transport:
        kind: shm_ring
        map_offset: 65536
      ports: [16, 17]
  - id: plain
    path: ./plain
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        let json = desc.nodes[0].config.as_ref().unwrap().to_json().unwrap();
        assert_eq!(
            json,
            serde_json::json!({
                "transport": { "kind": "shm_ring", "map_offset": 65536 },
                "ports": [16, 17],
            })
        );

        assert_eq!(desc.nodes[1].config, None);
        let serialized = serde_yaml::to_string(&desc.nodes[1]).unwrap();
        assert!(
            !serialized.contains("config:"),
            "unset config should be omitted on serialization: {serialized}"
        );
    }

    #[test]
    fn user_config_deserializes_into_the_nodes_own_type() {
        #[derive(Debug, PartialEq, serde::Deserialize)]
        struct Transport {
            kind: String,
            rate_hz: f64,
        }
        let config = user_config_of(
            r#"
nodes:
  - id: n
    path: ./n
    config: { kind: shm_ring, rate_hz: .inf }
"#,
        );
        assert_eq!(
            config.deserialize_into::<Transport>().unwrap(),
            Transport {
                kind: "shm_ring".into(),
                rate_hz: f64::INFINITY
            }
        );
        let err = config.deserialize_into::<Vec<u8>>().unwrap_err();
        assert!(err.to_string().contains("node config"), "{err}");
    }

    /// The per-node delivery carries YAML text, so that what JSON cannot hold
    /// survives the coordinator↔daemon JSON messages unchanged.
    #[test]
    fn user_config_yaml_text_round_trips_what_json_cannot_hold() {
        let config = user_config_of(
            r#"
nodes:
  - id: n
    path: ./n
    config: { gain: .nan, limit: -.inf, tagged: !secret abc, 1: numeric-key }
"#,
        );
        let text = config.to_yaml_text().unwrap();
        let back = NodeUserConfig::from_yaml_text(&text).unwrap();
        assert_eq!(back, config);
        assert!(text.contains(".nan") && text.contains("-.inf") && text.contains("!secret"));
    }

    #[test]
    fn user_config_to_json_names_the_offending_path_but_not_the_value() {
        for (yaml, path) in [
            ("{ a: { b: .inf } }", "/a/b"),
            ("{ a: [1, .nan] }", "/a/1"),
            ("{ token: !secret hunter2 }", "/token"),
            ("{ outer: { 7: x } }", "/outer"),
            ("{ 'a/b': { 'c~d': .inf } }", "/a~1b/c~0d"),
        ] {
            let config = NodeUserConfig::from_yaml_text(yaml).unwrap();
            let err = config.to_json().unwrap_err().to_string();
            assert!(err.contains(&format!("`{path}`")), "{yaml}: {err}");
            assert!(!err.contains("hunter2"), "{err}");
        }
    }

    #[test]
    fn user_config_schema_accepts_any_value() {
        let schema = schemars::schema_for!(NodeUserConfig);
        // No `type`, `enum` or `const`: the dataflow YAML stays as it was.
        let schema = schema.as_object().expect("an object schema");
        for key in ["type", "enum", "const", "anyOf", "oneOf"] {
            assert!(!schema.contains_key(key), "{key} in {schema:?}");
        }
    }

    #[test]
    fn debug_flag_accepts_new_name() {
        let yaml = r#"
nodes:
  - id: test
    path: test.py
debug:
  enable_debug_inspection: true
"#;
        let desc: Descriptor = serde_yaml::from_str(yaml).unwrap();
        assert!(desc.debug.enable_debug_inspection);
    }

    #[test]
    fn removed_unstable_key_prefix_is_rejected_not_ignored() {
        // `_unstable_deploy` / `_unstable_debug` lost their prefix for 1.0.
        // Both must *error*, never deserialize to the default: a dataflow that
        // still says `_unstable_deploy` would otherwise run every node on the
        // local daemon while looking like it pinned them to machines, and a
        // stale `_unstable_debug` would leave `dora topic echo` silently
        // empty. `deny_unknown_fields` on `Descriptor` is what makes these
        // diagnosable, so this test guards that attribute as much as the
        // rename.
        for (key, block) in [
            ("_unstable_deploy", "_unstable_deploy:\n  machine: m1\n"),
            (
                "_unstable_debug",
                "_unstable_debug:\n  enable_debug_inspection: true\n",
            ),
        ] {
            let yaml = format!("nodes:\n  - id: test\n    path: test.py\n{block}");
            let err = serde_yaml::from_str::<Descriptor>(&yaml)
                .expect_err("the pre-1.0 `_unstable_` key must be rejected");
            assert!(
                err.to_string().contains(key),
                "error should name `{key}`, got: {err}"
            );
        }
    }

    #[test]
    fn debug_flag_rejects_the_removed_legacy_alias() {
        // The `publish_all_messages_to_zenoh` alias was removed for 1.0. It
        // must *error* rather than deserialize to the default: silently
        // ignoring it would leave debug inspection off while the dataflow
        // looks like it enabled it, and `dora topic echo` would return
        // nothing with no explanation. `deny_unknown_fields` on `Debug` is
        // what turns that into a diagnosable failure.
        let yaml = r#"
nodes:
  - id: test
    path: test.py
debug:
  publish_all_messages_to_zenoh: true
"#;
        let err = serde_yaml::from_str::<Descriptor>(yaml)
            .expect_err("removed alias must be rejected, not silently ignored");
        assert!(
            err.to_string().contains("publish_all_messages_to_zenoh"),
            "error should name the offending field, got: {err}"
        );
    }

    #[test]
    fn operator_source_shared_library_names_its_runtime() {
        let cfg: OperatorConfig = serde_yaml::from_str("shared-library: build/op").unwrap();
        assert!(matches!(&cfg.source, OperatorSource::SharedLibrary(s) if s == "build/op"));
        assert_eq!(cfg.source.runtime_name(), RUNTIME_SHARED_LIBRARY);
        assert_eq!(cfg.source.runtime_name(), "shared-library");
    }

    #[test]
    fn operator_source_python_source_only_names_its_runtime() {
        let cfg: OperatorConfig = serde_yaml::from_str("python: op.py").unwrap();
        assert!(matches!(&cfg.source, OperatorSource::Python(py) if py.source == "op.py"));
        assert_eq!(cfg.source.runtime_name(), RUNTIME_PYTHON);
    }

    #[test]
    fn operator_source_python_with_conda_env_names_its_runtime() {
        let cfg: OperatorConfig =
            serde_yaml::from_str("python:\n  source: op.py\n  conda_env: my-env").unwrap();
        match &cfg.source {
            OperatorSource::Python(py) => {
                assert_eq!(py.source, "op.py");
                assert_eq!(py.conda_env.as_deref(), Some("my-env"));
            }
            other => panic!("expected python source, got {other:?}"),
        }
        assert_eq!(cfg.source.runtime_name(), RUNTIME_PYTHON);
    }

    #[test]
    fn operator_source_wasm_names_its_runtime() {
        let cfg: OperatorConfig = serde_yaml::from_str("wasm: op.wasm").unwrap();
        assert!(matches!(&cfg.source, OperatorSource::Wasm(s) if s == "op.wasm"));
        assert_eq!(cfg.source.runtime_name(), RUNTIME_WASM);
    }

    /// The runtime a node is spawned with must survive a descriptor round-trip:
    /// the daemon re-parses the serialized descriptor before spawning.
    #[test]
    fn operator_source_runtime_survives_a_serde_roundtrip() {
        for yaml in ["shared-library: build/op", "python: op.py", "wasm: op.wasm"] {
            let cfg: OperatorConfig = serde_yaml::from_str(yaml).unwrap();
            let serialized = serde_yaml::to_string(&cfg).unwrap();
            let reparsed: OperatorConfig = serde_yaml::from_str(&serialized).unwrap();
            assert_eq!(cfg.source.runtime_name(), reparsed.source.runtime_name());
        }
    }

    /// The schema must agree with the parser on every empty key. An empty
    /// key is YAML `null`, which serde maps to the field's default wherever
    /// the field has one, so the schema has to accept `null` exactly there.
    ///
    /// Every property of every struct a dataflow spells out as a YAML mapping
    /// is checked at a real location. A struct definition this test doesn't
    /// know about fails it, so a new field or struct cannot drift unseen.
    #[test]
    fn empty_keys_schema_matches_parser() {
        fn schema_accepts_null(property: &serde_json::Value) -> bool {
            property["type"]
                .as_array()
                .is_some_and(|t| t.contains(&"null".into()))
                || property["anyOf"]
                    .as_array()
                    .is_some_and(|v| v.iter().any(|s| s["type"] == "null"))
        }
        /// The properties of a definition, including those of its variants.
        fn properties(
            definition: &serde_json::Value,
        ) -> serde_json::Map<String, serde_json::Value> {
            let mut properties = serde_json::Map::new();
            let variants = ["oneOf", "anyOf"]
                .iter()
                .filter_map(|k| definition[k].as_array())
                .flatten();
            for variant in std::iter::once(definition).chain(variants) {
                if let Some(p) = variant["properties"].as_object() {
                    properties.extend(p.clone());
                }
            }
            properties
        }

        let schema = serde_json::to_value(schemars::schema_for!(Descriptor)).unwrap();
        let node = "nodes:\n  - id: a\n    path: x\n";
        let ros2 =
            "nodes:\n  - id: a\n    ros2:\n      topic: /x\n      message_type: std_msgs/String\n";
        // (definition, a dataflow with `{key}` where the empty key goes, keys
        // that dataflow already sets). `""` is the dataflow itself.
        let locations: &[(&str, String, &[&str])] = &[
            ("", format!("{node}{{key}}:\n"), &["nodes"]),
            ("Node", format!("{node}    {{key}}:\n"), &["id", "path"]),
            ("Debug", format!("{node}debug:\n  {{key}}:\n"), &[]),
            ("Deploy", format!("{node}    deploy:\n      {{key}}:\n"), &[]),
            (
                "Input",
                format!("{node}    inputs:\n      i:\n        source: b/o\n        {{key}}:\n"),
                &["source"],
            ),
            (
                "PythonSource",
                "nodes:\n  - id: a\n    operator:\n      python:\n        source: x.py\n        {key}:\n"
                    .to_owned(),
                &["source"],
            ),
            (
                "Ros2BridgeConfig",
                format!("{ros2}      {{key}}:\n"),
                &["topic", "message_type"],
            ),
            ("Ros2QosConfig", format!("{ros2}      qos:\n        {{key}}:\n"), &[]),
            (
                "Ros2TopicConfig",
                "nodes:\n  - id: a\n    ros2:\n      topics:\n        - topic: /x\n          message_type: std_msgs/String\n          {key}:\n"
                    .to_owned(),
                &["topic", "message_type"],
            ),
            (
                "Ros2TransportConfig",
                format!("{ros2}      transport:\n        kind: zenoh\n        compatibility: humble\n        {{key}}:\n"),
                &["kind", "compatibility"],
            ),
        ];
        // serde_yaml reads `null` into a plain `String` as "", not as the
        // field's default (`namespace` would be "" instead of "/"), so the
        // schema rejects an empty key there on purpose.
        let null_is_not_the_default = [("Ros2BridgeConfig", "namespace")];

        for (definition, template, preset) in locations {
            let def = if definition.is_empty() {
                &schema
            } else {
                &schema["$defs"][definition]
            };
            let without_key: String = template
                .lines()
                .filter(|l| !l.contains("{key}"))
                .map(|l| format!("{l}\n"))
                .collect();
            serde_yaml::from_str::<Descriptor>(&without_key)
                .unwrap_or_else(|e| panic!("template for `{definition}` must parse: {e}"));
            for (key, property) in properties(def) {
                if preset.contains(&key.as_str()) {
                    continue;
                }
                let yaml = template.replace("{key}", &key);
                let parses = serde_yaml::from_str::<Descriptor>(&yaml).is_ok();
                let expected = parses && !null_is_not_the_default.contains(&(definition, &key));
                assert_eq!(schema_accepts_null(&property), expected, "{yaml}{property}");
            }
        }

        // Not written as YAML mappings, so there is no empty key to check:
        // input mappings and their parts are strings (`node/output`,
        // `dora/timer/millis/100`, `dora/logs/...`).
        // `TypeRuleDef`: both fields are required strings, and an empty one
        // reads as "" (like `namespace`), so the schema rejects it on purpose.
        // Operators are checked below.
        let not_walked = [
            "InputMapping",
            "UserInputMapping",
            "LogSubscriptionFilter",
            "Duration",
            "TypeRuleDef",
            "OperatorDefinition",
            "SingleOperatorDefinition",
        ];
        for (name, def) in schema["$defs"].as_object().unwrap() {
            if properties(def).is_empty() || not_walked.contains(&name.as_str()) {
                continue;
            }
            assert!(
                locations.iter().any(|(d, ..)| d == name),
                "new struct `{name}` in the schema: add a location for it to this test"
            );
        }

        // Operators are `#[serde(flatten)]`ed, and flattened fields don't
        // map `null` to a default, so there the schema must reject it.
        let operators = "nodes:\n  - id: a\n    operators:\n      - id: op\n        python: x.py\n        inputs:\n";
        let operator = "nodes:\n  - id: a\n    operator:\n      python: x.py\n      outputs:\n";
        for yaml in [operators, operator] {
            assert!(serde_yaml::from_str::<Descriptor>(yaml).is_err(), "{yaml}");
        }
        for definition in ["OperatorDefinition", "SingleOperatorDefinition"] {
            for key in ["inputs", "outputs", "input_types", "output_types"] {
                let property = &schema["$defs"][definition]["properties"][key];
                assert!(
                    !schema_accepts_null(property),
                    "{definition}.{key}: {property}"
                );
            }
        }
    }

    #[test]
    fn deserialize_into_redacts_secret_values_while_preserving_field_and_expected_type() {
        #[derive(Debug, Deserialize)]
        #[serde(rename_all = "snake_case")]
        #[allow(dead_code)]
        enum Mode {
            Shm,
            Rpmsg,
        }
        #[derive(Debug, Deserialize)]
        #[allow(dead_code)]
        struct Cfg {
            rate_hz: u32,
            #[serde(default)]
            mode: Option<Mode>,
        }

        // String secret in integer field: preserves JSON Pointer path + expected type.
        let cfg = NodeUserConfig::from_yaml_text("rate_hz: hunter2-secret").unwrap();
        assert!(
            !format!("{cfg:?}").contains("hunter2-secret"),
            "Debug formatting of NodeUserConfig must be redacted"
        );
        let err = cfg.deserialize_into::<Cfg>().unwrap_err().to_string();
        assert!(
            !err.contains("hunter2-secret"),
            "deserialize_into must not leak string value: {err}"
        );
        assert!(err.contains("at /rate_hz:"), "{err}");
        assert!(err.contains("string <redacted>"), "{err}");
        assert!(err.contains("expected u32"), "{err}");

        // Out-of-range numeric value
        let cfg = NodeUserConfig::from_yaml_text("rate_hz: -987654321").unwrap();
        let err = cfg.deserialize_into::<Cfg>().unwrap_err().to_string();
        assert!(
            !err.contains("987654321"),
            "deserialize_into must not leak numeric value: {err}"
        );
        assert!(err.contains("at /rate_hz:"), "{err}");
        assert!(err.contains("integer <redacted>"), "{err}");
        assert!(err.contains("expected u32"), "{err}");

        // Unknown enum variant secret
        let cfg =
            NodeUserConfig::from_yaml_text("rate_hz: 10\nmode: hunter2-variant-secret").unwrap();
        let err = cfg.deserialize_into::<Cfg>().unwrap_err().to_string();
        assert!(
            !err.contains("hunter2-variant-secret"),
            "deserialize_into must not leak unknown variant value: {err}"
        );
        assert!(err.contains("at /mode:"), "{err}");
        assert!(err.contains("unknown variant <redacted>"), "{err}");

        // Adversarial strings containing `, expected`, escaped quotes, or
        // serde structural phrases (`missing field`, `invalid length`, etc.)
        // must NOT bypass redaction.
        for sneaky in [
            "rate_hz: 'prefix, expected hunter2-secret'",
            r#"rate_hz: 'prefix", expected hunter2-secret'"#,
            "rate_hz: 'hunter2-secret missing field `x`'",
            "rate_hz: 'invalid length hunter2-secret'",
            "rate_hz: 'unknown field `hunter2-secret`'",
            "rate_hz: 'duplicate field `hunter2-secret`'",
        ] {
            let cfg = NodeUserConfig::from_yaml_text(sneaky).unwrap();
            let err = cfg.deserialize_into::<Cfg>().unwrap_err().to_string();
            assert!(
                !err.contains("hunter2-secret"),
                "adversarial string bypassed redaction for {sneaky}: {err}"
            );
            assert!(err.contains("at /rate_hz:"), "{err}");
            assert!(err.contains("string <redacted>, expected u32"), "{err}");
        }

        // Nested sequence/struct path + custom serde error redaction.
        #[derive(Debug, Deserialize)]
        #[allow(dead_code)]
        struct Motor {
            addr: std::net::IpAddr,
        }
        #[derive(Debug, Deserialize)]
        #[allow(dead_code)]
        struct NestedCfg {
            motors: Vec<Motor>,
        }
        let nested = NodeUserConfig::from_yaml_text(
            "motors:\n  - addr: 127.0.0.1\n  - addr: hunter2-bad-ip\n",
        )
        .unwrap();
        let err = nested
            .deserialize_into::<NestedCfg>()
            .unwrap_err()
            .to_string();
        assert!(
            !err.contains("hunter2-bad-ip"),
            "custom parse error must not leak value: {err}"
        );
        assert!(err.contains("at /motors/1/addr:"), "{err}");

        // Unrecognized custom error messages fail closed without leaking values.
        assert_eq!(
            redact_serde_yaml_error("custom parser failed on hunter2-secret"),
            "invalid value or type in node config"
        );
    }
}
