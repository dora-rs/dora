# Dataflow YAML Specification

Dataflows are defined in YAML files. Each file describes a graph of nodes, their inputs/outputs, and execution parameters.

A JSON Schema is available at the repo root (`dora-schema.json`) for editor autocompletion and validation.

## Quick Start

```yaml
nodes:
  - id: sender
    path: sender.py
    outputs:
      - message

  - id: receiver
    path: receiver.py
    inputs:
      message: sender/message
```

Run with `dora run dataflow.yml` (local mode) or `dora up && dora start dataflow.yml` (networked mode).

## Editor Setup

Add a schema comment at the top of your YAML file for VS Code autocompletion (requires the [YAML extension](https://marketplace.visualstudio.com/items?itemName=redhat.vscode-yaml)):

```yaml
# yaml-language-server: $schema=https://raw.githubusercontent.com/dora-rs/dora/main/dora-schema.json
nodes:
  - id: my-node
    # ... autocompletion works here
```

## Root-Level Fields

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `nodes` | list | **required** | List of node configurations |
| `strict_types` | bool | `false` | Treat type warnings as errors in `validate` and `build` |
| `type_rules` | list | `[]` | User-defined type compatibility rules (see [Type Annotations](types.md#user-defined-compatibility-rules)) |
| `health_check_interval` | float | `5.0` | Seconds between daemon health check sweeps. For each node with `health_check_timeout` set, the daemon checks whether the node has communicated within its timeout; if not, the node is killed and its `restart_policy` is evaluated |
| `exit_when_nodes_finish` | bool | `false` | Finish the dataflow once every node has, treating `dora/timer/...` inputs as a clock rather than as work. A timer input has no upstream node, so it never closes: by default a node consuming one is never told its inputs are done and the graph cannot end on its own. Overridden by `--exit-when-nodes-finish[=BOOL]` on `dora run` and `dora start` (see [Completion](#completion)) |
| `deploy` | object | -- | Root-level deployment config (see [Deployment](#deployment)) |
| `debug` | object | -- | Debug options (see [Debug](#debug)) |

## Completion

By default a dataflow ends when every node has exited. A node is told its
inputs are closed only when *all* of them are, and a `dora/timer/...`
input never closes -- it has no upstream node that could finish it. So a
graph in which any node consumes a timer cannot end on its own, even
after every node doing real work has exited:

```yaml
nodes:
  - id: worker
    path: ./worker
    inputs:
      data: producer/out
      tick: dora/timer/millis/100   # never closes
```

Set `exit_when_nodes_finish` to make a node finish once its **data**
inputs have closed, with the timer treated as a clock rather than as work:

```yaml
exit_when_nodes_finish: true
```

Off by default, and usually only wanted for batch-style runs: for a
long-lived dataflow the timer is precisely what keeps it alive, and such
a dataflow is normally ended with `dora stop`.

Nodes with no data inputs at all -- timer-only sources, or nodes with no
inputs -- are unaffected. They have no dependency that could finish, so
they are treated as sources and are never told to stop.

The command line overrides this field in either direction:

```bash
dora run flow.yml --exit-when-nodes-finish          # force on
dora start flow.yml --exit-when-nodes-finish=false  # force off
dora start flow.yml                                 # the YAML decides
```

## Node Configuration

Every node requires an `id`. All other fields are optional (though most nodes need at least `path` or `operator`/`operators`).

### Identity

| Field | Type | Description |
|-------|------|-------------|
| `id` | string | **Required.** Unique identifier. Only ASCII letters, digits, `_`, `.` and `-` (no `/`, no whitespace); must not be empty, start with `.`, or be the reserved id `dora` |
| `name` | string | Human-readable display name (metadata only, used in tooling and logs) |
| `description` | string | Documentation string (metadata only, not used at runtime) |

### Source

A node's executable comes from a local path, a git repository, a hub package, a module reference, or is implicit (operator/ROS2 nodes).

| Field | Type | Description |
|-------|------|-------------|
| `path` | string | Path to executable or script. Can also be a URL (legacy) |
| `module` | string | Path to a module definition file (mutually exclusive with `path`). See [Modules Guide](modules.md) |
| `git` | string | Git repo URL. `dora build` clones it and uses the clone dir as working directory |
| `branch` | string | Branch to checkout (requires `git`, mutually exclusive with `tag`/`rev`) |
| `tag` | string | Tag to checkout (requires `git`, mutually exclusive with `branch`/`rev`) |
| `rev` | string | Commit hash to checkout (requires `git`, mutually exclusive with `branch`/`tag`) |
| `hub` | string | A Hub package reference `[<namespace>/]<name>@<version-req>` (mutually exclusive with `path`/`git`/`build`). `dora build` resolves it to a pinned commit (or binary) and injects its typed contracts. **Unstable.** See [Hub guide](../guide/src/hub/overview.md) |
| `build` | string | Build commands run during `dora build`. Each line runs separately. With `--uv`, `pip`/`pip3` lines use `uv pip` and Python nodes get a dedicated managed venv at `<working-dir>/.dora/python-envs/<node-id>/` that the runtime reuses at spawn time. See [CLI reference](cli.md#dora-build) for details. |
| `args` | string | Command-line arguments (space-separated) |

Example with git source:

```yaml
- id: rust-node
  git: https://github.com/dora-rs/dora.git
  branch: main
  build: cargo build -p example-node --release
  path: target/release/example-node
```

Example with a hub source (resolution provides the build + path):

```yaml
- id: detector
  hub: dora-yolo@^0.5        # [namespace/]name@semver-req; bare name = dora-rs/
  inputs:
    image: camera/image
  outputs:
    - bbox
```

### Data I/O

#### Inputs

Inputs subscribe to another node's output using the format `<node-id>/<output-id>`:

```yaml
inputs:
  # Short form
  image: camera/frames
  tick: dora/timer/millis/100

  # Long form with options
  sensor_data:
    source: sensor/frames
    queue_size: 10
    queue_policy: drop_oldest
    input_timeout: 5.0

  # Lossless input (blocks sender when full)
  commands:
    source: controller/cmd
    queue_size: 100
    queue_policy: backpressure
```

| Input option | Type | Default | Description |
|-------------|------|---------|-------------|
| `source` | string | **required** | `<node-id>/<output-id>` or timer path |
| `queue_size` | integer | `10` | Input buffer size |
| `queue_policy` | string | `drop_oldest` | `drop_oldest`: drops oldest message when full. `backpressure`: buffers up to 10x `queue_size` without dropping (drops with ERROR log at hard cap) |
| `input_timeout` | float | -- | Circuit breaker timeout in seconds. If no message arrives within this period, the daemon closes the input and the node receives an `InputClosed` event for graceful degradation |

On the direct zenoh path, `queue_size` applies from the moment a message
arrives: when a `drop_oldest` input has more than `queue_size` messages waiting
in the receiver, in its ingress channel or its input queue, the oldest is
discarded and counted as a drop. That releases its shared-memory buffer, so a
receiver that falls behind cannot exhaust its producer's pool.

A `backpressure` input keeps its producer's output on the daemon path instead
of the direct zenoh path. The direct path's callback drops at the receiver's
shared ingress channel when that channel is full, so a timer or a busier input
can discard the message before the per-input policy ever applies; the daemon
path feeds the same channel with a blocking send, and when the receiver's
per-node channel (1000 events) is full as well, the daemon holds the producer's
send until there is room, so the producer's `send_output` blocks instead of the
message being dropped. A producer that exits or closes the output while one of
its messages is held does not lose it: the receiver's `InputClosed` for that
input, and `AllInputsClosed`, wait until the held message is in, or dropped
under the 60-second rule below. A close that waited keeps the timestamp of the
moment it was decided, so events sent in between, such as `Stop`, can reach the
node before it. An `input_timeout` does not fire on an input while a message
for it is held. Two cases still drop, each logged and counted: a
producer on another machine cannot be held, so a message forwarded across
daemons to a full receiver is dropped; and a receiver that frees no room at all
for 60 seconds (wedged, or blocked on its own producer in a backpressure cycle)
stops holding the producer, which then loses that message, and every further
message to that receiver's full channel is dropped the same way, without
another 60-second hold, until the receiver has drained its channel to at least
half empty. From the first such drop on, delivery to all of that receiver's
`backpressure` inputs is best effort:
a receiver that resumes but stays slower than its producer may never get its
channel back to half empty, since the producer, no longer held, keeps it full,
and then every message beyond the receiver's rate is dropped and counted for as
long as both keep running. The routing applies to the producer's entire output, so every
consumer of that output leaves the zero-copy path, and the daemon path carries
the 64 MiB per-message limit. A producer learns its routing when it starts, so
`dora node add` and `dora node replace` refuse a `backpressure` input whose
producer is already running with that output on the direct path. `dora replay`
sets `backpressure` on every input without a policy, so replay dataflows run
entirely on the daemon path. The scheduler's documented hard cap still applies.

#### Built-in Timers

Timers are virtual nodes that emit ticks at fixed intervals:

```yaml
inputs:
  tick: dora/timer/millis/100   # every 100ms
  slow: dora/timer/millis/1000  # every 1s
  fast: dora/timer/hz/30        # 30 Hz (~33ms)
```

#### Built-in Log Aggregation

Subscribe to structured log messages from all (or filtered) nodes:

```yaml
inputs:
  all_logs: dora/logs               # all nodes, all levels
  errors:   dora/logs/error         # error+ from all nodes
  sensor:   dora/logs/info/sensor   # info+ from specific node
```

Each message arrives as a JSON-encoded `LogMessage` string. See [Logging](logging.md#doralogs----automatic-log-aggregation) for details.

#### Outputs

A list of output identifiers the node produces:

```yaml
outputs:
  - processed_image
  - metadata
```

### Type Annotations

Optional type annotations for inputs and outputs. Types are never required -- unannotated ports remain fully dynamic.

```yaml
- id: camera
  path: camera.py
  outputs:
    - image
    - depth
  output_types:
    image: std/media/v1/Image
    depth: std/media/v1/Image

- id: detector
  path: detect.py
  inputs:
    image: camera/image
  input_types:
    image: std/media/v1/Image
  outputs:
    - bbox
  output_types:
    bbox: std/vision/v1/BoundingBox
```

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `output_types` | object | `{}` | Maps output IDs to type URNs. Keys must match entries in `outputs` |
| `input_types` | object | `{}` | Maps input IDs to expected type URNs. Keys must match entries in `inputs` |
| `output_metadata` | object | `{}` | Maps output IDs to lists of required metadata keys |
| `pattern` | string | -- | Communication pattern shorthand: `service-server`, `service-client`, `action-server`, `action-client` |

Type URNs use the format `std/<category>/v<version>/<TypeName>` and support parameters (e.g. `std/media/v1/AudioFrame[sample_type=f32]`). See the [Type Annotations Guide](types.md) for the full standard type library, parameterized types, compatibility rules, and user-defined types.

Run `dora validate <file>` to check type annotations statically. For runtime checking, set `DORA_RUNTIME_TYPE_CHECK=warn` or `error`:

```bash
dora validate dataflow.yml
DORA_RUNTIME_TYPE_CHECK=warn dora run dataflow.yml
```

Types also appear on `dora graph` edge labels when annotated.

### Module Parameters

When using `module:`, pass configuration values via `params:`:

```yaml
- id: fast_pipeline
  module: modules/transform.module.yml
  inputs:
    data: sender/value
  params:
    speed: "2.0"
    mode: turbo
```

Inside the module, params are available as `$PARAM_<UPPERCASE_KEY>` in `args:` and as environment variables. See the [Modules Guide](modules.md) for full documentation.

### Custom Configuration (`config`)

Standard (`path:`) and dynamic (`path: dynamic`) nodes accept an optional `config:` key holding arbitrary YAML configuration passed through to that node without interpretation by Dora:

```yaml
- id: motor-bridge
  path: ./motor-bridge
  config:
    transport:
      kind: shm_ring
      map_offset: 65536
    ports: [16, 17]
```

- **Supported node kinds:** `config:` is only allowed on standard (`path:`) and dynamic (`path: dynamic`) nodes. It is rejected on `module:`, `operator:`, `operators:`, and `ros2:` nodes.
- **Per-node delivery:** Each node receives only its own `config:` block; `config:` is stripped from the shared `dataflow_descriptor()` so large or sensitive configs do not affect sibling nodes.
- **No `$VAR` expansion:** Unlike `env:`, `$VAR` / `${VAR}` environment-variable expansion is **not** performed on `config:`. Strings in `config:` are delivered verbatim.
- **Size limit:** A node's serialized `config:` YAML must not exceed 64 KiB (`65536` bytes), enforced by `dora validate`, descriptor resolution, and node spawn. Store larger configurations in a separate file and pass its path instead.
- **Reading at runtime:**
  - Rust: `node.user_config()` (returns `Option<&NodeUserConfig>`) or `node.user_config_as::<T>()`
  - Python: `node.user_config()` (returns the deserialized Python object, or `None` when unset)

### Environment

```yaml
env:
  MY_VAR: "value"          # string
  DEBUG: true               # boolean
  PORT: 8080                # integer
  RATE: 1.5                 # float
  FROM_HOST:
    __dora_env: HOST_VAR   # read from host environment at runtime
```

Environment variables apply to both `build` commands and node execution. Values support `$VAR` / `${VAR}` / `${VAR:-default}` expansion syntax. Expansion applies only to `env:` — not to `config:`. Expansion happens once, against the environment of the `dora` CLI that reads the file. Write `$$` for a literal `$` (`PASSWORD: p$$ssw0rd`). A value whose expansion contains `$` (say `HOST_VAR='a$b'`) reaches the node unchanged. The coordinator and daemon do not expand it again. Coordinators from dora releases before this change still expand it one more time, against their own environment.

Some names are reserved and are dropped (with a warning in the daemon log) when set on a node:

| Reserved | Why |
|----------|-----|
| `DORA_NODE_CONFIG`, `DORA_RUNTIME_CONFIG` | The daemon's own handle to the node — dataflow id, node id, and how to reach the daemon |
| `DORA_ZENOH_LISTEN`, `DORA_ZENOH_CONNECT`, `DORA_ZENOH_MULTICAST`, `ZENOH_CONFIG` | Node-to-node wiring. Overriding these produces a dataflow that starts cleanly and then exchanges nothing. Set `ZENOH_CONFIG` in the daemon's own environment instead — nodes inherit it |
| `DORA_RUN_PARENT_PID` | Names the process whose death ends the node. `dora run` sets it so a hard-killed CLI cannot strand nodes; a descriptor-supplied value would be an arbitrary self-destruct trigger |
| `LD_PRELOAD`, `LD_AUDIT`, `LD_LIBRARY_PATH`, `DYLD_INSERT_LIBRARIES`, `DYLD_LIBRARY_PATH` | Loader hijacking |
| `DORA_AUTH_TOKEN`, `DORA_ALLOW_SHELL_NODES` | Daemon-level security settings |

Names that are empty or contain `=`, whitespace, or NUL are rejected as well.

### Logging

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `send_stdout_as` | string | -- | Route raw stdout/stderr lines as a data output. Each line is sent as a separate Arrow message |
| `send_logs_as` | string | -- | Route structured log entries as a data output. Each entry is a JSON string with fields: `timestamp`, `level`, `node_id`, `message`, `target`, `fields` |
| `min_log_level` | string | -- | Suppress logs below this level from file output, coordinator forwarding, and `send_logs_as`. Levels from most to least verbose: `stdout` (all output including raw stdout), `trace`, `debug`, `info`, `warn`, `error` |
| `max_log_size` | string | -- | Rotate log file at this size (e.g. `"50MB"`, `"1GB"`) |
| `max_rotated_files` | integer | `5` | Number of rotated log files to keep |

Example:

```yaml
- id: sensor
  path: ./sensor
  min_log_level: info
  send_stdout_as: raw_output
  send_logs_as: log_entries
  max_log_size: "100MB"
  max_rotated_files: 3
  outputs:
    - data
    - raw_output
    - log_entries
```

When using `send_stdout_as` or `send_logs_as`, include the output name in the `outputs` list so downstream nodes can subscribe to it.

For a complete guide to all logging features, see [Logging](logging.md).

### Fault Tolerance

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `restart_policy` | string | `never` | `never`, `on-failure`, or `always` |
| `max_restarts` | integer | `0` | Max restart attempts. 0 = unlimited |
| `restart_delay` | float | -- | Initial backoff in seconds. Doubles each attempt |
| `max_restart_delay` | float | -- | Cap for exponential backoff |
| `restart_window` | float | -- | Time window for counting restarts. The counter resets after this many seconds since the first restart in the current window. Enables "N restarts per M seconds" semantics with `max_restarts` |
| `health_check_timeout` | float | -- | Once the node has connected (subscribed to events), if it then does not communicate with the daemon (send outputs, acknowledge ticks, etc.) for this many seconds, the daemon kills the process and evaluates the `restart_policy`. Covers **post-connection** liveness only (see `startup_timeout` to bound startup time) |
| `startup_timeout` | float | -- | If the node process fails to connect (subscribe to events) within this many seconds after process spawn, the daemon kills the process and evaluates the `restart_policy`. Bounds startup/initialization time. Evaluated on each `health_check_interval` tick (default 5s) |

Restart policies:

- **`never`** (default): no automatic restart
- **`on-failure`**: restart only on non-zero exit code
- **`always`**: restart on any exit, except when stopped by user or all inputs closed with success

Example with exponential backoff:

```yaml
- id: sensor
  path: ./sensor
  restart_policy: on-failure
  max_restarts: 5
  restart_delay: 1.0         # 1s, 2s, 4s, 8s, 16s
  max_restart_delay: 30.0    # capped at 30s
  restart_window: 300.0      # 5 restarts per 5 minutes
  health_check_timeout: 30.0
```

### Retained Outputs

A restarted node normally receives only messages that are sent after it is back. List an output in `retained_outputs` to have the daemon keep its last message and deliver it to a consumer that subscribes again:

```yaml
- id: camera
  path: ./camera
  outputs:
    - image
    - calibration
  retained_outputs:
    - calibration
```

Use it for values that are sent once or rarely, such as a calibration, a map or a model configuration.

- One message is kept per output, until the dataflow ends or the producer is removed or replaced. It is kept when the producer exits or restarts.
- The message keeps its original timestamp and does not reset `input_timeout`.
- It is delivered even if the producer has already exited. In that case the node also gets an `InputClosed` for the input, which can arrive before the message, so do not exit on `InputClosed` alone.
- Retained outputs are always sent through the daemon, so do not list high-rate or very large outputs.
- `retained_outputs` is not available for operator nodes, and an edge added with `dora node connect` does not receive the retained message.

### Arrow IPC Framing

Every output is encoded as Arrow IPC, and dora nodes always decode it with its schema. There is nothing to enable. (Small messages on the node-to-node zenoh path may carry only the record batch, with the schema published once on a separate `@schema` subtopic, so a raw zenoh subscriber cannot assume each payload is a self-contained IPC stream.)

The `output_framing` key is still accepted, so 1.x dataflows that set it keep loading, but it has no effect:

```yaml
- id: sensor
  path: ./sensor
  outputs:
    - image
  output_framing:
    image: arrow-ipc
```

Values: `raw` or `arrow-ipc`; both behave identically.

### CPU Affinity

Pin a node's process to specific CPU cores (Linux only, ignored on other platforms):

```yaml
- id: realtime-controller
  path: ./controller
  cpu_affinity: [0, 1]
  inputs:
    sensor: sensor/data
```

The daemon applies `sched_setaffinity` before exec and reads the mask back. If the node cannot run on exactly the listed cores, it does not start, and the error names the node and its `cpu_affinity`. That happens for an empty list, a core at or above `CPU_SETSIZE` (typically 1024), and a core that is offline, missing, or outside the daemon's cpuset.

### Deployment

Assign nodes to specific machines using `deploy`:

```yaml
- id: camera-driver
  deploy:
    machine: robot-arm
  path: ./target/debug/camera
  outputs:
    - frames

- id: ml-inference
  deploy:
    machine: gpu-server
    labels:
      gpu: "true"
    distribute: local
  path: ./target/debug/inference
  inputs:
    frames: camera-driver/frames
```

| Deploy field | Type | Default | Description |
|-------------|------|---------|-------------|
| `machine` | string | -- | Target machine/daemon ID. The coordinator routes the node to the daemon registered with this ID |
| `working_dir` | string | -- | Working directory on the target machine |
| `labels` | object | -- | Key-value labels for scheduling. The coordinator matches these against labels reported by each daemon at registration |
| `distribute` | string | `local` | Configured build steps run on the target machine. Prebuilt binaries must already exist there. The values `scp` and `http` are accepted for compatibility and use the same behavior as `local`. |

When nodes are on different machines, communication automatically switches from shared memory to Zenoh pub/sub.

## Operator Nodes

Operators run in-process inside a shared runtime (no separate process). Use `operator` for a single operator or `operators` for multiple.

### Single Operator

The `id` field is optional for single operators and defaults to `op`. Other nodes still subscribe with `<node>/<output>` (`detector/bbox` below); dora rewrites that to the operator-qualified name (`detector/op/bbox`) on the wire. For example:

```yaml
- id: detector
  operator:
    python: detect.py
    build: pip install -r requirements.txt
    inputs:
      image: camera/frames
    outputs:
      - bbox
```

### The `operators` List

`operators` is the list form of `operator`. Its entry **requires** an `id`, which becomes part of every reference to its outputs (`<node>/<operator>/<output>`).

A runtime node holds exactly one operator: the operator runtime refuses to start with zero or several, so validation rejects such a node. To run several operators, give each one its own node:

```yaml
- id: preprocess
  operators:
    - id: preprocessor
      shared-library: ../../target/debug/preprocess
      inputs:
        raw: sensor/data
      outputs:
        - processed
- id: analyze
  operators:
    - id: analyzer
      shared-library: ../../target/debug/analyze
      inputs:
        data: preprocess/preprocessor/processed
      outputs:
        - result
```

### Operator Source Types

| Field | Description |
|-------|-------------|
| `python` | Python script path, or `{source: "script.py", conda_env: "myenv"}` |
| `shared-library` | Path to a shared library, without the `lib` prefix or the `.so`/`.dylib`/`.dll` extension (the runtime adds them for the current platform) |

Operators also support `inputs`, `outputs`, `build`, `send_stdout_as`, `send_logs_as`, `min_log_level`, `max_log_size`, and `max_rotated_files` with the same semantics as node-level fields.

## ROS2 Bridge

Declare a node as a ROS2 bridge to automatically convert between ROS2 DDS messages and Dora's Arrow format. No custom code needed.

### Single Topic

```yaml
- id: camera_bridge
  ros2:
    topic: /camera/image_raw
    message_type: sensor_msgs/Image
    direction: subscribe
  outputs:
    - image
```

### Multiple Topics

```yaml
- id: robot_bridge
  ros2:
    topics:
      - topic: /camera/image_raw
        message_type: sensor_msgs/Image
        direction: subscribe
        output: image
      - topic: /cmd_vel
        message_type: geometry_msgs/Twist
        direction: publish
        input: velocity
    qos:
      reliable: true
  inputs:
    velocity: planner/cmd_vel
  outputs:
    - image
```

### Service Bridge

```yaml
- id: add_service
  ros2:
    service: /add_two_ints
    service_type: example_interfaces/AddTwoInts
    role: server
  inputs:
    request: client_node/request
  outputs:
    - response
```

### Action Bridge

```yaml
- id: nav_action
  ros2:
    action: /navigate
    action_type: nav2_msgs/NavigateToPose
    role: client
  inputs:
    goal: planner/goal
  outputs:
    - feedback
    - result
```

### QoS Configuration

QoS can be set at the bridge level (applies to all topics) or per-topic:

| QoS field | Type | Default | Description |
|-----------|------|---------|-------------|
| `reliable` | bool | `false` | Reliable vs best-effort transport |
| `durability` | string | `volatile` | `volatile` or `transient_local` |
| `liveliness` | string | `automatic` | `automatic`, `manual_by_participant`, `manual_by_topic` |
| `lease_duration` | float | infinity | Lease duration in seconds |
| `max_blocking_time` | float | -- | Max blocking time for reliable transport |
| `keep_last` | integer | `1` | History depth (KeepLast policy) |
| `keep_all` | bool | `false` | Use KeepAll history instead of KeepLast |

### Other ROS2 Fields

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `namespace` | string | `/` | ROS2 namespace |
| `node_name` | string | node `id` | ROS2 node name |

## Debug

```yaml
debug:
  enable_debug_inspection: true
```

Required for `dora topic echo`, `dora topic hz`, and `dora topic info` commands.

## Communication Patterns

Dora supports four communication patterns built on top of the dataflow:

- **Topic** (default): pub/sub dataflow
- **Service**: request/reply via `request_id` metadata
- **Action**: goal/feedback/result via `goal_id`/`goal_status` metadata, with cancellation support
- **Streaming**: session/segment/chunk via `session_id`/`segment_id`/`seq`/`fin`/`flush` metadata, with queue flush for interruption

See [Communication Patterns](../../../docs/patterns.md) for details and examples.

## Full Example

```yaml
health_check_interval: 10.0

debug:
  enable_debug_inspection: true

nodes:
  - id: webcam
    operator:
      python: webcam.py
      inputs:
        tick: dora/timer/millis/100
      outputs:
        - image

  - id: detector
    operator:
      python: detect.py
      build: pip install ultralytics
      inputs:
        image: webcam/image
      outputs:
        - bbox

  - id: plotter
    operator:
      python: plot.py
      inputs:
        image: webcam/image
        bbox: detector/bbox

  - id: logger
    path: ./logger
    inputs:
      bbox: detector/bbox
    send_stdout_as: logs
    min_log_level: info
    restart_policy: on-failure
    max_restarts: 3
    outputs:
      - logs
```
