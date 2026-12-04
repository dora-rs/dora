# ROS2 Bridge

Dora talks to the ROS2 ecosystem (topics, services, actions, parameters) over a **pure-Rust DDS/RTPS stack** (`ros2-client` + `rustdds`) -- it never links `rcl`/`rclcpp`, and data crosses as Apache Arrow `StructArray`, converted to/from ROS2 CDR at the boundary.

There are **two ways** to use the bridge, covered in this guide:

1. **YAML / dynamic bridge** -- add a `ros2:` key to a node and the framework spawns a bridge binary; your node code stays ROS2-free and exchanges pure Arrow. Language-agnostic, zero code. This is the bulk of this guide.
2. **Native code APIs** -- call ROS2 directly from your node code with typed, per-language APIs: a Python (`dora.Ros2Context`) surface, and codegen-generated Rust / C++ surfaces. Use these when you want to drive ROS2 imperatively from a node. See [Native Code APIs](#native-code-apis-rust--python--c) below.

## Features at a Glance

| Feature | Config | Description |
|---------|--------|-------------|
| Topic subscribe | `topic` + `direction: subscribe` | Receive from ROS2, forward as Arrow |
| Topic publish | `topic` + `direction: publish` | Receive Arrow, publish to ROS2 |
| Multi-topic | `topics` | Multiple topics on a single ROS2 node |
| Service client | `service` + `role: client` | Send requests, receive responses |
| Service server | `service` + `role: server` | Receive requests, send responses |
| Action client | `action` + `role: client` | Send goals, receive feedback + result |
| Action server | `action` + `role: server` | Receive goals, send feedback + result |
| QoS policies | `qos` | Reliability, durability, history, liveliness |
| Auto-spawn | Automatic | Bridge binary spawned by daemon as a Custom node |

---

## Two Surfaces, One Stack

How a Dora node reaches the ROS2 wire, and what each surface offers:

```
┌──────────────────────────────────────────────────────────────────────────┐
│  USER CODE  (dora node)          Rust  ·  C++  ·  Python                   │
└───────────────┬──────────────────────────────────┬───────────────────────┘
                │                                   │
   ┌────────────▼─────────────┐       ┌─────────────▼──────────────────────┐
   │  (a) NATIVE CODE API      │       │  (b) YAML / DYNAMIC BRIDGE          │
   │  compile-time typed        │       │  YAML-driven, language-agnostic     │
   │  structs from .msg/.srv/   │       │  dora-ros2-bridge-node binary       │
   │  .action  (codegen)        │       │  + pyo3 (Python, in-process)        │
   │  →  Rust / C++             │       │  Apache Arrow + thread-local        │
   │  + pyo3 classes (Python)   │       │  TypeInfo                           │
   └────────────┬─────────────┘       └─────────────┬──────────────────────┘
                │                                    │
                └──────────────┬─────────────────────┘
                               │  serialize ↔ Arrow ↔ CDR
                  ┌────────────▼─────────────┐
                  │  PURE-RUST DDS/RTPS STACK │   ← never links rcl / rclcpp
                  │  ros2-client · rustdds     │
                  └────────────┬─────────────┘
                               │  RTPS over UDP (SPDP discovery)
        ╔══════════════════════▼═══════════════════════════════════╗
        ║  DDS WIRE  ──  ROS2 ECOSYSTEM (rclcpp / rclpy nodes,       ║
        ║                turtlesim, ros2 CLI, Nav2, ...)            ║
        ╚═══════════════════════════════════════════════════════════╝
```

Both surfaces ride the same `ros2-client` / `rustdds` stack. "Client" = a Dora
node calling into ROS2 (dora→ROS2); "server" = a Dora node serving ROS2 clients
(ROS2→dora).

**Capability × surface (all supported; footnotes mark known DDS interop bugs):**

| | topic pub/sub | service client | service server | action client | action server | parameters |
|---|---|---|---|---|---|---|
| **YAML bridge** | ✅ | ✅ | ✅ | ✅ | ✅ | (node-hosted) |
| **Rust** (codegen) | ✅ | ✅ | ✅ | ✅ | ✅ | hosting via `ros2-client`; client via `transport::parameters::ParameterClient` |
| **C++** (codegen) | ✅ | ✅ | ✅ | ✅ | ✅ | via `ros2-client` |
| **Python** (pyo3) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |

Runnable examples for every cell live under
[`examples/ros2-bridge/`](https://github.com/dora-rs/dora/tree/main/examples/ros2-bridge)
(`rust/`, `python/`, `c++/`, and the `yaml-bridge*` dataflows).

---

## Architecture

When the Dora descriptor resolver encounters a `ros2:` key on a node, it converts it into a `Custom` node pointing to the `dora-ros2-bridge-node` binary. The bridge config is serialized as JSON into the `DORA_ROS2_BRIDGE_CONFIG` environment variable.

```
User Node <--(Arrow/SharedMem)--> Bridge Binary <--(CDR/DDS)--> ROS2
```

The bridge binary:

1. Reads `AMENT_PREFIX_PATH` to locate installed ROS2 message packages
2. Parses message/service/action definitions at startup
3. Creates a `ros2_client` node and the appropriate publishers, subscribers, clients, or servers
4. Converts incoming ROS2 CDR messages to Arrow `StructArray` (subscribe/response/feedback)
5. Converts incoming Arrow `StructArray` to ROS2 CDR messages (publish/request/goal)

Your user nodes never link against ROS2 -- all ROS2 communication is isolated in the bridge binary.

---

## Prerequisites

- **ROS2 environment sourced**: `AMENT_PREFIX_PATH` must be set and point to a workspace containing the required message packages
- **Message packages installed**: e.g., `turtlesim`, `geometry_msgs`, `example_interfaces`
- **For service client**: A ROS2 service server must be running (or use a companion server dataflow)
- **For action client**: before its first goal, the bridge waits up to 20 s for the ROS2 action server, so start the server before the dataflow or soon after it
- **For action server**: A ROS2 action client sends goals to the bridge (e.g., `ros2 action send_goal`)

---

## Topic Bridge

### Single Topic (Subscribe)

Subscribe to a ROS2 topic and forward messages as Arrow data to downstream Dora nodes.

```yaml
nodes:
  - id: pose_bridge
    ros2:
      topic: /turtle1/pose
      message_type: turtlesim/Pose
      direction: subscribe       # default, can be omitted
    outputs:
      - pose
```

The bridge creates a ROS2 subscription on `/turtle1/pose`, deserializes each incoming `turtlesim/Pose` message into an Arrow `StructArray`, and sends it on the `pose` output.

### Single Topic (Publish)

Receive Arrow data from Dora nodes and publish to a ROS2 topic.

```yaml
nodes:
  - id: cmd_bridge
    ros2:
      topic: /turtle1/cmd_vel
      message_type: geometry_msgs/Twist
      direction: publish
    inputs:
      cmd_vel: planner/cmd_vel
```

The bridge receives Arrow data on the `cmd_vel` input, serializes it to `geometry_msgs/Twist` CDR, and publishes to `/turtle1/cmd_vel`.

### Multi-Topic

Bridge multiple topics on a single ROS2 node context, mixing subscribe and publish directions.

```yaml
nodes:
  - id: turtle_bridge
    ros2:
      topics:
        - topic: /turtle1/pose
          message_type: turtlesim/Pose
          direction: subscribe
          output: pose
        - topic: /turtle1/cmd_vel
          message_type: geometry_msgs/Twist
          direction: publish
          input: velocity
      qos:
        reliable: true
        keep_last: 10
    inputs:
      velocity: planner/cmd_vel
    outputs:
      - pose
```

Multi-topic mode supports up to 64 topics per bridge node.

### Input/Output ID Mapping

A topic name maps to a *derived* Dora ID by stripping the leading `/` and replacing remaining `/` with `_`:

| ROS2 Topic | Derived Dora ID |
|------------|------------------|
| `/turtle1/pose` | `turtle1_pose` |
| `/camera/image_raw` | `camera_image_raw` |

In multi-topic mode, you can override this with explicit `output` (for subscribe) or `input` (for publish) fields; without an override the derived id must be one of the node's declared ports, or the dataflow is rejected.

In single-topic mode there is no `output`/`input` field, so the node's declared port is used directly: `topic: /turtle1/pose` with `outputs: [pose]` binds to `pose`. When the node declares several ports the choice is ambiguous and the dataflow is rejected — unless one of them *is* the derived id, which then wins (so a bridge can still declare an extra `send_stdout_as` output). Use multi-topic mode with an explicit mapping when you need several ports and a custom name.

---

## Service Bridge

### Service Client

Send requests from Dora to an external ROS2 service and receive responses.

```yaml
nodes:
  - id: add_client
    ros2:
      service: /add_two_ints
      service_type: example_interfaces/AddTwoInts
      role: client
    inputs:
      request: requester/data
    outputs:
      - response
```

The bridge waits for the service to become available (up to 10 retries, 2 seconds each), then for each Arrow input it receives:

1. Serializes the Arrow data as an `AddTwoInts_Request` CDR message
2. Sends the request to the ROS2 service
3. Waits for a response (30-second timeout)
4. Deserializes the response into Arrow and sends it on the `response` output,
   with the metadata parameters of the request input it answers

Requests do not wait for each other: the bridge keeps as many in flight as
the service QoS history holds (`keep_last`, 10 by default, at most 64; 64 with
`keep_all`), and reads the next input only when fewer are outstanding. More at
once could push requests out of a server's request history, or responses out
of the bridge's own, before they are read. Set `qos.keep_last: 1` to send one
request at a time, as before; that also sets the history depth of the service
endpoints.

Responses come out in the order of the requests, as before: a response that
arrives early waits for the ones before it. The oldest unanswered request
times out once 30 s have passed both since it was sent and since the server's
last answer to any request. A server that answers one request at a time keeps
answering, so the requests queued behind it never time out, as with the
sequential client; a server that stops answering fails all of them about 30 s
later; a single request it drops fails 30 s after the answers stop. A request
that fails or times out is dropped with a warning and the next response goes
out in its place, so pairing responses with requests by position drifts after
a failure. Only a failure of the DDS participant itself,
which cannot be recovered, ends the bridge and with it every request in flight.

Each response carries the metadata parameters of the request it answers,
except those that steer delivery: `flush`, `seq`, `fin`, `session_id`,
`segment_id`, the tracing context and dora's own `_`-prefixed keys. To match
responses to requests reliably, put an id in the request's parameters and read
it back from the response:

```rust
// requester: number each request
let mut parameters = MetadataParameters::default();
parameters.insert("request_number".into(), Parameter::Integer(n));
node.send_output("request".into(), parameters, request)?;

// ... later, on the `response` input:
let number = metadata.parameters.get("request_number");
```

The example requester in `examples/ros2-bridge/yaml-bridge-service/` does this.

When the inputs close or the dataflow stops, the bridge waits for the
requests already in flight before it exits.

### Service Server

Expose an Dora handler node as a ROS2 service that external ROS2 clients can call.

```yaml
nodes:
  - id: add_server
    ros2:
      service: /dora_add_two_ints
      service_type: example_interfaces/AddTwoInts
      role: server
    inputs:
      response: handler/result
    outputs:
      - request

  - id: handler
    path: path/to/handler-node
    inputs:
      request: add_server/request
    outputs:
      - result
```

The bridge receives ROS2 service requests, assigns each a unique `request_id` (UUID v7), forwards the request data as Arrow on the `request` output with `request_id` in metadata, and waits for the handler node to send a response back on the `response` input with the same `request_id`. The response is then returned to the correct ROS2 client.

See `examples/ros2-bridge/yaml-bridge-service/` for a working example.

### Request ID Correlation

Each incoming ROS2 request is assigned a `request_id` metadata parameter. The handler node **must include the same `request_id`** in metadata when sending the response. The simplest approach is to pass through `metadata.parameters`:

```rust
Event::Input { id, metadata, data } => {
    // metadata.parameters contains request_id
    let result = compute(data);
    node.send_service_response("response".into(), metadata.parameters, result)?;
}
```

Responses can arrive in any order -- the bridge correlates them by `request_id`, not by arrival order. Stale pending requests are evicted after 30 seconds. The maximum pending request queue is 64 -- additional requests are dropped when full.

### Service Wait and Timeouts

| Behavior | Value |
|----------|-------|
| Service client: wait for availability | 10 retries, 2s each (20s total) |
| Service client: response timeout | 30 seconds without any answer, for the oldest unanswered request |
| Service client: requests in flight | `qos.keep_last` (default 10), at most 64; 64 with `keep_all` |
| Service server: pending request limit | 64 |

---

## Action Bridge

### Action Client

Send goals from Dora to an external ROS2 action server, receiving feedback and results.

```yaml
nodes:
  - id: fib_client
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: client
    inputs:
      goal: goal_sender/goal
    outputs:
      - feedback
      - result
```

For each Arrow goal input:

1. Serializes the Arrow data as a `Fibonacci_Goal` CDR message
2. Sends the goal to the action server (30-second timeout)
3. If accepted, spawns background threads for feedback and result
4. Feedback messages arrive on the `feedback` output as they stream in
5. The final result arrives on the `result` output

### Feedback and Result Streams

The action bridge sends feedback and results on separate outputs:

- **`feedback`**: Streamed as each feedback message arrives from the action server. Contains the action's feedback message as Arrow (e.g., `{sequence: int32[]}` for Fibonacci). Each message carries the `goal_id` metadata parameter.
- **`result`**: Sent once when the action completes, fails, or is rejected. Contains the action's result message as Arrow (e.g., `{sequence: int32[]}` for Fibonacci), or an empty `NullArray` if rejected or unavailable (not an empty `StructArray`). Each result carries `goal_id` and `goal_status` metadata parameters.

### Goal ID and Status Metadata

When sending a goal to the action bridge, the caller can attach a `goal_id` in the input's metadata parameters (`dora_node_api::GOAL_ID`). The bridge preserves this `goal_id` on all corresponding `feedback` and `result` messages so callers can correlate asynchronous responses when multiple goals are in flight (e.g., via `recv_action_result(&goal_id, …)`). If no `goal_id` is set on the goal input, the bridge falls back to the assigned ROS UUID.

The `result` output carries the `goal_status` metadata parameter (`dora_node_api::GOAL_STATUS`). Terminal statuses are `succeeded`, `aborted`, and `canceled` — these are the values that `EventStream::recv_action_result` and the Python action helpers treat as final. The bridge emits `aborted` for all client-side failure cases (goal rejected by server, concurrency limit reached, send-goal timeout, result inactivity timeout on DDS, undecodable response) so that callers waiting with `recv_action_result` are unblocked immediately rather than hanging until their timeout. On both DDS and Zenoh, if the send-goal call itself times out, the bridge sends a best-effort cancel for the locally generated goal ID before emitting `aborted`:

| `goal_status` | Meaning |
|---|---|
| `succeeded` | Goal completed successfully |
| `aborted` | Goal was aborted by the server, returned a non-terminal/`Unknown` result status, or encountered a client-side failure (rejected goal, concurrency limit reached, send-goal timeout, result inactivity timeout on DDS, undecodable response) |
| `canceled` | Goal was canceled |

### Concurrent Goals

The bridge supports up to 8 concurrent in-flight goals (`MAX_CONCURRENT_GOALS`). Additional goals are dropped with a warning and emit a `result` carrying an empty `NullArray` with `goal_status: aborted`. Each goal spawns dedicated feedback and result reader threads.

### Timeouts

| Behavior | Value |
|----------|-------|
| Goal send timeout | 30 seconds |
| Result retrieval timeout | 5-minute inactivity timeout on DDS (reset on feedback, no cancel); unbounded on Zenoh |
| Feedback | No timeout (streams until action completes) |

### Action Server

Expose an Dora handler node as a ROS2 action server that external ROS2 clients can call.

```yaml
nodes:
  - id: fib_server
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: server
    inputs:
      feedback: handler/feedback
      result: handler/result
    outputs:
      - goal

  - id: handler
    path: path/to/handler-node
    inputs:
      goal: fib_server/goal
    outputs:
      - feedback
      - result
```

The bridge receives goals from ROS2 clients, accepts them (or lets the handler decide, see [Accepting goals](#accepting-goals)), and forwards the goal data on the `goal` output. The handler computes feedback and results and sends them back on the `feedback` and `result` inputs.

See `examples/ros2-bridge/yaml-bridge-action-server/` for a working Fibonacci example.

### Goal ID Metadata

Each goal is identified by a UUID string passed as a `goal_id` metadata parameter. The bridge sets `goal_id` on every `goal` output. The handler **must include the same `goal_id`** in metadata when sending `feedback` and `result` so the bridge can correlate them to the correct goal.

The simplest approach is to pass through `metadata.parameters` from the goal event:

```rust
Event::Input { id, metadata, data } => match id.as_str() {
    "goal" => {
        let params = metadata.parameters; // contains goal_id
        // ... compute ...
        node.send_output("feedback".into(), params.clone(), feedback)?;
        node.send_output("result".into(), params, result)?;
    }
    // ...
}
```

### Action Server Lifecycle

1. ROS2 client sends a goal request
2. Bridge accepts the goal and starts executing
3. Bridge sends goal data on `goal` output with `goal_id` in metadata

   With a `goal_response` input, steps 2 and 3 swap: the bridge sends the goal first
   and accepts it only once the handler does (see [Accepting goals](#accepting-goals)).
4. Handler sends `feedback` (zero or more times) with same `goal_id`
5. Handler sends `result` (once) with same `goal_id`; bridge returns it to the ROS2 client
6. Result send times out after 5 minutes if the client never requests it

A ROS2 client may cancel the goal at any point before step 5 (see
[Canceling goals](#canceling-goals)).

### Canceling goals

To let ROS2 clients cancel goals, declare a `cancel` output on the bridge and
connect it to the handler:

```yaml
  - id: fib_server
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: server
    inputs:
      feedback: handler/feedback
      result: handler/result
    outputs:
      - goal
      - cancel

  - id: handler
    inputs:
      goal: fib_server/goal
      cancel: fib_server/cancel
```

When a client asks to cancel goals, the bridge:

1. selects the goals as rcl does (by id, by stamp, or all), among those the
   handler is still running and not already canceling. A cancel that arrives
   just before the handler got the goal waits for it;
2. answers the client with the goals it is canceling and publishes them as
   `Canceling`;
3. sends one `cancel` event per goal to the handler, with the goal's `goal_id`
   in the metadata and no data.

A request that cancels no goal is answered `ERROR_REJECTED` on DDS; on Zenoh it
gets the specific code (`ERROR_UNKNOWN_GOAL_ID`, `ERROR_GOAL_TERMINATED`), as
rcl gives. A handler can also get a `cancel` for a goal it has just finished;
it can ignore it.

The handler then ends the goal by sending `result` with
`goal_status: "canceled"` (see [Goal Status](#goal-status)). It may also finish
the goal normally instead: ROS2 lets a canceling goal end as succeeded or
aborted. The example handler in `examples/ros2-bridge/yaml-bridge-action-server/`
computes one step per tick and stops at the step it reached.

**Without a `cancel` output, the bridge rejects cancel requests**, so clients
get an answer instead of waiting: nothing could stop the goal.

### Accepting goals

By default the bridge accepts every goal on arrival. To let the handler decide,
connect a `goal_response` input from the handler; declaring that input is what
switches the bridge to waiting for the handler:

```yaml
  - id: fib_server
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: server
    inputs:
      goal_response: handler/goal_response
      feedback: handler/feedback
      result: handler/result
    outputs:
      - goal
```

For each new goal, the bridge then:

1. sends it on `goal`, with its `goal_id`, without answering the ROS2 client yet;
2. waits for the handler's `goal_response`: the goal's `goal_id` in the
   metadata and a one-element boolean array as data, `true` to accept;
3. accepts the goal (it starts executing) or rejects it, and answers the client.

A goal the handler does not answer within 10 s is rejected, so the client is
not left waiting; a `goal_response` that comes later is ignored with a warning.
With a `cancel` output, such a goal also gets a `cancel` event, as does one the
handler accepted that then fails to start, so a handler that already started
on it can stop. Goals still waiting when the dataflow stops are rejected.
A `goal_response` whose data is not a one-element boolean array rejects the
goal. A handler should start working on a goal only once it has accepted it.

```python
node.send_output("goal_response", pa.array([order <= 46]), {"goal_id": goal_id})
```

`dataflow-accept.yml` in `examples/ros2-bridge/yaml-bridge-action-server/`
rejects orders above 46, whose last value would overflow `i32`.

Goals that contain no data or cannot be forwarded to the handler are automatically aborted -- the bridge sends `Aborted` status back to the ROS2 client so it does not hang indefinitely. With a `goal_response` input they are rejected instead, since they have not been accepted yet.

### Goal Status

By default, results are returned with `Succeeded` status. The handler can override this by setting a `goal_status` metadata parameter on the result output:

| `goal_status` value | ROS2 Status | Use case |
|---------------------|-------------|----------|
| `"succeeded"` (or omitted) | `Succeeded` | Goal completed successfully |
| `"aborted"` | `Aborted` | Goal failed during execution |
| `"canceled"` | `Canceled` | Goal was canceled by the handler |

Unrecognized `goal_status` values default to `Aborted` with a warning logged. Omitting `goal_status` entirely defaults to `Succeeded`.

Rust example:
```rust
use dora_node_api::{GOAL_STATUS, GOAL_STATUS_ABORTED, Parameter};

let mut params = metadata.parameters; // contains goal_id
params.insert(GOAL_STATUS.to_string(), Parameter::String(GOAL_STATUS_ABORTED.to_string()));
node.send_output("result".into(), params, error_result)?;
```

### Action Server Limits

| Behavior | Value |
|----------|-------|
| Max concurrent goals | 8, counting goals waiting for the handler (additional goals receive `Aborted` status on DDS without a `goal_response` input, and are rejected otherwise) |
| Goal acceptance | Automatic, or by the handler (see [Accepting goals](#accepting-goals)) |
| Result send timeout | 5 minutes |

### Python Action Server Handler

Python nodes receive goal data as PyArrow arrays with `goal_id` in the metadata dictionary. Pass it through on feedback/result outputs:

```python
for event in node:
    if event["type"] == "INPUT" and event["id"] == "goal":
        goal_id = event["metadata"]["goal_id"]
        order = event["value"]["order"][0].as_py()

        # Send feedback
        node.send_output("feedback", feedback_array, {"goal_id": goal_id})

        # Send result (with optional status)
        node.send_output("result", result_array, {
            "goal_id": goal_id,
            "goal_status": "succeeded",  # or "aborted", "canceled"
        })
```

### C++ Action Server Handler

C++ nodes access `goal_id` via type-safe metadata accessors:

```cpp
auto goal_id = metadata->get_str("goal_id");

// Send feedback with goal_id
auto fb_metadata = new_metadata();
fb_metadata->set_string("goal_id", goal_id);
send_arrow_output_with_metadata("feedback", feedback_data, fb_metadata);

// Send result with goal_id
auto res_metadata = new_metadata();
res_metadata->set_string("goal_id", goal_id);
send_arrow_output_with_metadata("result", result_data, res_metadata);
```

---

## Quality of Service (QoS)

### Configuration

Set QoS at the bridge level (applies to all topics/channels) or per-topic in multi-topic mode.

```yaml
nodes:
  - id: my_bridge
    ros2:
      topic: /sensor/data
      message_type: sensor_msgs/LaserScan
      qos:
        reliable: true
        durability: transient_local
        keep_last: 10
        liveliness: automatic
        lease_duration: 5.0
        max_blocking_time: 0.5
```

### Defaults

| Field | Default |
|-------|---------|
| `reliable` | `false` (best effort) |
| `durability` | `volatile` |
| `liveliness` | `automatic` |
| `lease_duration` | infinity |
| `max_blocking_time` | 100ms (only applies when `reliable: true`) |
| `keep_last` | `1` |
| `keep_all` | `false` |

These are the defaults for topics and for ordinary Zenoh service/action
channels. Two exceptions apply: DDS service and action endpoints always use
reliable delivery and default to `keep_last: 10` (see
[Service and action QoS](#service-and-action-qos-dds-only)), and the action
status channel is always reliable with `transient_local` durability on both
transports (see [Action status channel](#action-status-channel)).

### Domain ID

The bridge reads `ROS_DOMAIN_ID` from the environment. The DDS transport accepts
domains `0` to `232` only, because DDS derives its well-known ports from the
domain id. Surrounding whitespace is ignored, and an unset or empty value
selects domain `0`. A malformed value, or one above `232`, is an error: the
bridge fails at startup with a message naming `ROS_DOMAIN_ID` instead of
silently bridging on domain `0`. The Zenoh transport has no such limit: it
preserves any non-negative domain id that fits in a platform-sized unsigned
integer (`usize`), and falls back to `0` for values that do not.

### Per-Topic QoS Override

In multi-topic mode, each topic can override the bridge-level QoS:

```yaml
nodes:
  - id: sensor_bridge
    ros2:
      topics:
        - topic: /fast_sensor
          message_type: sensor_msgs/Imu
          direction: subscribe
          qos:
            reliable: false          # override: best effort for this topic
            keep_last: 1
        - topic: /cmd
          message_type: geometry_msgs/Twist
          direction: publish
          # inherits bridge-level QoS (reliable: true)
      qos:
        reliable: true               # default for all topics
        keep_last: 10
    inputs:
      cmd: planner/cmd               # the `/cmd` publish topic's dora input
    outputs:
      - fast_sensor                  # the `/fast_sensor` subscribe topic's dora output
```

Neither topic sets `output:`/`input:`, so both use the topic-derived ids (`fast_sensor`, `cmd`) — and, as everywhere else, those must be declared on the node or the config is rejected.

### Validation Rules

| Field | Valid Values |
|-------|-------------|
| `reliable` | `true`, `false` |
| `durability` | `"volatile"`, `"transient_local"` |
| `liveliness` | `"automatic"`, `"manual_by_participant"`, `"manual_by_topic"`. On the DDS transport `manual_by_participant` is sent as `automatic` (ROS 2 has no equivalent kind) and a warning is logged. |
| `keep_last` | `1` to `10000` |
| `keep_all` | `true`, `false` (mutually exclusive intent with `keep_last`) |
| `lease_duration` | Finite non-negative float (seconds) |
| `max_blocking_time` | Finite non-negative float (seconds) |

### Service and action QoS (DDS only)

On the DDS transport, service and action endpoints do not use the configured
topic QoS verbatim:

- **Reliability is forced to reliable.** ROS 2 service and action endpoints
  require reliable delivery, so a `reliable: false` config is ignored for these
  channels.
- **`keep_last` defaults to `10`** when the config does not set it. An explicit
  `keep_last` or `keep_all` is still honoured.
- **The action status channel is forced to `transient_local` durability**, on
  both the client subscription and the server publisher, because ROS 2 action
  clients subscribe to the status topic with transient-local durability.

All other fields (`liveliness`, `lease_duration`, `max_blocking_time`) are
passed through unchanged. The Zenoh transport is unaffected by this override:
its ordinary service and action channels use the configured QoS as-is, apart
from the status channel described below.

### Action status channel

The action status channel is special on both transports, because ROS 2 action
clients subscribe to it with transient-local durability. It is always reliable
and `transient_local`; the configured `reliable` and `durability` are ignored
for this channel only. The history depth differs by transport: DDS uses the
configured `keep_last` (default `10`), while Zenoh keeps the last `1` status
sample.

On DDS, the Python `create_action_server` and the generated C++ action
servers always publish the status reliable, `transient_local`, keep-last `1`
(rcl's default status QoS), whatever QoS they are given. The Python action
client's status subscription keeps the given QoS: a volatile subscription
matches any server's status writer.

---

## Data Format: Arrow Structs

All data exchanged between your nodes and the bridge uses Arrow `StructArray` with a single row. Each field in the ROS2 message becomes a column in the struct.

### How to Build Arrow Messages

Rust example: building an `AddTwoInts_Request` (`{a: i64, b: i64}`):

```rust
use std::sync::Arc;
use arrow::array::{Array, Int64Array, StructArray};
use arrow::datatypes::{DataType, Field};

fn make_add_request(a: i64, b: i64) -> StructArray {
    let fields = vec![
        Arc::new(Field::new("a", DataType::Int64, false)),
        Arc::new(Field::new("b", DataType::Int64, false)),
    ];
    let arrays: Vec<Arc<dyn Array>> = vec![
        Arc::new(Int64Array::from(vec![a])),
        Arc::new(Int64Array::from(vec![b])),
    ];
    StructArray::try_new(fields.into(), arrays, None)
        .expect("failed to create struct array")
}
```

Reading a response (`{sum: i64}`):

```rust
use arrow::array::{Int64Array, StructArray};

fn read_response(data: &dyn arrow::array::Array) -> i64 {
    let struct_array = data
        .as_any()
        .downcast_ref::<StructArray>()
        .expect("expected struct array");
    struct_array
        .column_by_name("sum")
        .expect("missing 'sum' field")
        .as_any()
        .downcast_ref::<Int64Array>()
        .expect("expected Int64Array")
        .value(0)
}
```

### Mapping ROS2 Types to Arrow Types

| ROS2 Type | Arrow Type | Rust Arrow Array |
|-----------|-----------|-----------------|
| `bool` | `Boolean` | `BooleanArray` |
| `int8` | `Int8` | `Int8Array` |
| `int16` | `Int16` | `Int16Array` |
| `int32` | `Int32` | `Int32Array` |
| `int64` | `Int64` | `Int64Array` |
| `uint8` / `byte` / `char` | `UInt8` | `UInt8Array` |
| `uint16` | `UInt16` | `UInt16Array` |
| `uint32` | `UInt32` | `UInt32Array` |
| `uint64` | `UInt64` | `UInt64Array` |
| `float32` | `Float32` | `Float32Array` |
| `float64` | `Float64` | `Float64Array` |
| `string` | `Utf8` | `StringArray` |
| `wstring` | `Utf8` (encoded as UTF-16 on CDR side) | `StringArray` |
| Nested message | `Struct` | `StructArray` |

### Sequences and Arrays

| ROS2 Type | Arrow Type | Rust Arrow Array |
|-----------|-----------|-----------------|
| Variable-length sequence (`int32[]`) | `List` | `ListArray` |
| Bounded sequence (`int32[<=10]`) | `List` (length validated) | `ListArray` |
| Fixed-size array (`int32[3]`) | `FixedSizeList` | `FixedSizeListArray` |

Example: reading a `ListArray` from Fibonacci feedback (`{sequence: int32[]}`):

```rust
use arrow::array::{Int32Array, ListArray, StructArray};

let struct_array = data.as_any().downcast_ref::<StructArray>().unwrap();
let list = struct_array
    .column_by_name("sequence")
    .unwrap()
    .as_any()
    .downcast_ref::<ListArray>()
    .unwrap();
let values = list
    .value(0)
    .as_any()
    .downcast_ref::<Int32Array>()
    .unwrap()
    .values()
    .to_vec();
```

---

## Complete YAML Reference

```yaml
nodes:
  - id: my_bridge
    ros2:
      # --- Mode (exactly one required) ---

      # Single topic mode
      topic: /topic_name               # ROS2 topic name
      message_type: package/TypeName    # ROS2 message type
      direction: subscribe             # subscribe (default) | publish

      # Multi-topic mode (mutually exclusive with topic)
      topics:
        - topic: /topic_a
          message_type: package/TypeA
          direction: subscribe
          output: custom_output_id     # override default ID mapping
          qos:                         # per-topic QoS override
            reliable: true
        - topic: /topic_b
          message_type: package/TypeB
          direction: publish
          input: custom_input_id       # override default ID mapping

      # Service mode (mutually exclusive with topic/topics/action)
      service: /service_name           # ROS2 service name
      service_type: package/TypeName   # ROS2 service type
      role: client                     # client | server

      # Action mode (mutually exclusive with topic/topics/service)
      action: /action_name             # ROS2 action name
      action_type: package/TypeName    # ROS2 action type
      role: client                     # client | server

      # --- QoS (optional, applies to all channels) ---
      qos:
        reliable: false                # true | false (default: false = best effort)
        durability: volatile           # volatile (default) | transient_local
        liveliness: automatic          # automatic | manual_by_participant | manual_by_topic
        lease_duration: 5.0            # seconds (default: infinity)
        max_blocking_time: 0.1         # seconds (default: 0.1, reliable only)
        keep_last: 1                   # 1-10000 (default: 1)
        keep_all: false                # true | false (default: false)

      # --- Optional ROS2 node config ---
      namespace: /                     # ROS2 namespace (default: "/")
      node_name: my_ros_node           # ROS2 node name (default: dora node id)

    # --- Standard Dora node fields ---
    inputs:
      input_id: source_node/output_id
    outputs:
      - output_id
```

---

## Use Case Scenarios

### 1. Subscribe to Sensor Data (turtlesim pose)

```yaml
nodes:
  - id: pose_bridge
    ros2:
      topic: /turtle1/pose
      message_type: turtlesim/Pose
    outputs:
      - pose

  - id: my_processor
    path: ./target/debug/my-processor
    inputs:
      pose: pose_bridge/pose
```

```rust
// In my_processor: receive turtlesim/Pose as Arrow
Event::Input { id, data, .. } if id.as_str() == "pose" => {
    let s = data.as_any().downcast_ref::<StructArray>().unwrap();
    let x = s.column_by_name("x").unwrap()
        .as_any().downcast_ref::<Float32Array>().unwrap().value(0);
    let y = s.column_by_name("y").unwrap()
        .as_any().downcast_ref::<Float32Array>().unwrap().value(0);
    println!("Turtle at ({x}, {y})");
}
```

### 2. Publish Velocity Commands

```yaml
nodes:
  - id: planner
    path: ./target/debug/planner
    inputs:
      tick: dora/timer/millis/100
    outputs:
      - cmd_vel

  - id: cmd_bridge
    ros2:
      topic: /turtle1/cmd_vel
      message_type: geometry_msgs/Twist
      direction: publish
    inputs:
      cmd_vel: planner/cmd_vel
```

```rust
// In planner: send geometry_msgs/Twist as Arrow
// Twist has nested Vector3 fields: linear {x,y,z} and angular {x,y,z}
fn make_twist(linear_x: f64, angular_z: f64) -> StructArray {
    let vec3_fields = vec![
        Arc::new(Field::new("x", DataType::Float64, false)),
        Arc::new(Field::new("y", DataType::Float64, false)),
        Arc::new(Field::new("z", DataType::Float64, false)),
    ];
    let linear = StructArray::try_new(
        vec3_fields.clone().into(),
        vec![
            Arc::new(Float64Array::from(vec![linear_x])) as _,
            Arc::new(Float64Array::from(vec![0.0])) as _,
            Arc::new(Float64Array::from(vec![0.0])) as _,
        ],
        None,
    ).unwrap();
    let angular = StructArray::try_new(
        vec3_fields.into(),
        vec![
            Arc::new(Float64Array::from(vec![0.0])) as _,
            Arc::new(Float64Array::from(vec![0.0])) as _,
            Arc::new(Float64Array::from(vec![angular_z])) as _,
        ],
        None,
    ).unwrap();

    let fields = vec![
        Arc::new(Field::new("linear", linear.data_type().clone(), false)),
        Arc::new(Field::new("angular", angular.data_type().clone(), false)),
    ];
    StructArray::try_new(
        fields.into(),
        vec![Arc::new(linear) as _, Arc::new(angular) as _],
        None,
    ).unwrap()
}
```

### 3. Multi-Topic Bidirectional Bridge

Subscribe to pose and publish velocity on a single ROS2 node.

```yaml
nodes:
  - id: turtle_bridge
    ros2:
      topics:
        - topic: /turtle1/pose
          message_type: turtlesim/Pose
          direction: subscribe
          output: pose
        - topic: /turtle1/cmd_vel
          message_type: geometry_msgs/Twist
          direction: publish
          input: velocity
      qos:
        reliable: true
        keep_last: 10
    inputs:
      velocity: planner/cmd_vel
    outputs:
      - pose

  - id: planner
    path: ./target/debug/planner
    inputs:
      pose: turtle_bridge/pose
      tick: dora/timer/millis/100
    outputs:
      - cmd_vel
```

### 4. Service Client: Call an External ROS2 Service

```yaml
nodes:
  - id: requester
    path: ./target/debug/requester
    inputs:
      tick: dora/timer/millis/1000
      response: add_client/response
    outputs:
      - request

  - id: add_client
    ros2:
      service: /add_two_ints
      service_type: example_interfaces/AddTwoInts
      role: client
    inputs:
      request: requester/request
    outputs:
      - response
```

Prerequisites: run a ROS2 service first:
```bash
ros2 run examples_rclcpp_minimal_service service_main
```

### 5. Service Server: Expose an Dora Handler as ROS2 Service

```yaml
nodes:
  - id: add_server
    ros2:
      service: /add_two_ints
      service_type: example_interfaces/AddTwoInts
      role: server
    inputs:
      response: handler/response
    outputs:
      - request

  - id: handler
    path: ./target/debug/handler
    inputs:
      request: add_server/request
    outputs:
      - response
```

The handler receives `{a: i64, b: i64}` as Arrow, computes the result, and sends `{sum: i64}` back. External ROS2 clients can call this service:
```bash
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 3, b: 5}"
```

### 6. Action Client: Long-Running Fibonacci Goal

```yaml
nodes:
  - id: goal_sender
    path: ./target/debug/goal-sender
    inputs:
      tick: dora/timer/millis/5000
      feedback: fib_client/feedback
      result: fib_client/result
    outputs:
      - goal

  - id: fib_client
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: client
    inputs:
      goal: goal_sender/goal
    outputs:
      - feedback
      - result
```

Prerequisites: start the action server **before** the dataflow:
```bash
ros2 run examples_rclcpp_action_server fibonacci_action_server
```

The goal node sends `{order: int32}`, receives streamed `{sequence: int32[]}` feedback, and a final `{sequence: int32[]}` result.

### 7. Action Server: Expose an Dora Handler as ROS2 Action

```yaml
nodes:
  - id: fib_server
    ros2:
      action: /fibonacci
      action_type: example_interfaces/Fibonacci
      role: server
    inputs:
      feedback: handler/feedback
      result: handler/result
    outputs:
      - goal

  - id: handler
    path: ./target/debug/handler
    inputs:
      goal: fib_server/goal
    outputs:
      - feedback
      - result
```

The handler receives `{order: int32}` goals with a `goal_id` in metadata, sends `{sequence: int32[]}` feedback, and a final `{sequence: int32[]}` result -- all with the same `goal_id` in metadata. External ROS2 clients can send goals:
```bash
ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 10}"
```

---

## Native Code APIs (Rust / Python / C++)

The YAML bridge above is language-agnostic and needs no ROS2 code in your node.
When you instead want to drive ROS2 **imperatively** from node code -- typed
structs, explicit request/reply, goal handles -- use the native per-language
APIs. They wrap the same `ros2-client` stack; message types are generated at
build time from the `.msg`/`.srv`/`.action` files on `AMENT_PREFIX_PATH`.

All three languages support topic pub/sub, service client + server, and action
client + server. Full runnable examples live under
[`examples/ros2-bridge/{rust,python,c++}/`](https://github.com/dora-rs/dora/tree/main/examples/ros2-bridge).

### Python (`dora.Ros2Context`)

A Python node creates a ROS2 context + node, then publishers/subscriptions,
service/action clients/servers, or parameters. Data is PyArrow.

```python
from dora import Node, Ros2Context, Ros2NodeOptions, Ros2QosPolicies
import pyarrow as pa

dora_node = Node()                       # connect to the dora daemon FIRST
ctx = Ros2Context()
node = ctx.new_node("my_node", "/", Ros2NodeOptions(rosout=True))

qos = Ros2QosPolicies(reliable=True, keep_last=1)
```

| Method | Purpose |
|--------|---------|
| `ctx.new_node(name, namespace, options, parameters=None)` | Create the ROS2 node; `parameters` declares initial ROS2 parameters |
| `node.create_topic(name, type, qos)` / `create_publisher(topic)` / `create_subscription(topic)` | Topic pub/sub |
| `node.create_service_client(name, type, qos=None)` → `Ros2ServiceClient` | `.call(request, timeout_s=None)` |
| `node.create_service_server(name, type, qos=None)` → `Ros2ServiceServer` | `.take_request()` → `(id, req)` / `None`, then `.send_response(id, resp)` |
| `node.create_action_client(name, type, qos)` → `Ros2ActionClient` | `.send_goal(goal)` → `goal_id`, `.take_feedback(goal_id)`, `.take_result(goal_id)`, `.cancel(goal_id=None)` |
| `node.create_action_server(name, type, qos)` → `Ros2ActionServer` | `.take_goal()` → `(goal_id, goal)`, `.send_feedback(goal_id, fb)`, `.send_result(goal_id, result, status=None)`, `.take_cancel()` |
| `node.set_parameter` / `get_parameter` / `list_parameters` / `has_parameter` | Runtime parameters (also served to `ros2 param`) |
| `node.create_parameter_client(node, timeout_s=None)` → `Ros2ParameterClient` | Another node's parameters: `.get(names)`, `.get_types(names)`, `.set(values)`, `.set_atomically(values)`, `.list(prefixes=None, depth=0)`, `.describe(names)`, `.take_event()`, `.next_event(timeout_s=None)` |

Service client example (call an external ROS2 `AddTwoInts`):

```python
client = node.create_service_client("/add_two_ints", "example_interfaces/AddTwoInts", qos)
client.wait_for_service()
resp = client.call(pa.array([{"a": 2, "b": 3}]))
print(resp[0]["sum"].as_py())            # 5
```

Parameters (declared at node creation, then served to `ros2 param`):

```python
node = ctx.new_node("demo", "/", Ros2NodeOptions(rosout=True),
                    parameters={"speed": 1.5, "name": "robot"})
node.set_parameter("speed", 2.0)
print(node.get_parameter("speed"), node.list_parameters())
```

Another node's parameters (like `ros2 param get/set`, and its changes from
`/parameter_events`):

```python
arm = node.create_parameter_client("/robot/arm")    # waits for its services (20s)
arm.get(["speed", "missing"])        # {"speed": 1.5, "missing": None}
arm.get_types(["speed"])             # {"speed": "double"}
arm.set({"speed": 2.0, "gains": "x"})  # [(True, ""), (False, "<reason>")]
arm.set_atomically({"speed": 3.0, "gains": [3.0]})  # (True, "")
arm.list()                           # ["gains", "speed", "use_sim_time"]
arm.describe(["speed"])["speed"]     # {"type": "double", "description": ..., "read_only": False, ...}
arm.take_event()                     # {"new": {}, "changed": {"speed": 3.0}, "deleted": []} or None
arm.next_event(timeout_s=5)          # the same, waiting up to 5s for it
```

Each call blocks, with the GIL released, for up to `timeout_s` (default
30s). `take_event` and `next_event` return only the target's changes, oldest
first: they are kept as they arrive (up to 1024, then the oldest are dropped),
so other nodes' events on `/parameter_events` cannot crowd them out. A change
made right after the client is created can arrive before the target has
matched its `/parameter_events` subscription and be missed, so read the
current values with `get` rather than waiting for an event. On
native Zenoh with `rep2016`, the client needs the `rcl_interfaces` type
descriptions in `AMENT_PREFIX_PATH`, as the parameter server does. Under CycloneDDS a
*dora-hosted* node's parameter services do not answer yet
([#4215](https://github.com/dora-rs/dora/issues/4215)), so a client cannot
reach those; nodes hosted by rclcpp or rclpy are not affected.

On native Zenoh, a node created with at least one parameter in `parameters=`
serves the same six `rcl_interfaces` parameter services and publishes
`/parameter_events` on a change, as on DDS. A node without any gets neither,
not even `use_sim_time`, so the `get/set_parameter` calls fail on it. With
`rep2016` the services need the `rcl_interfaces` type descriptions in
`AMENT_PREFIX_PATH` (and `rosout=True` needs `rcl_interfaces/msg/Log` there).
When they can't be set up (those type descriptions are missing or can't be
read, or the namespace has no valid Zenoh key, like `/a//b`), the node fails
to start.

The blocking calls (`call`, `take_*`) release the GIL while waiting. See
`examples/ros2-bridge/python/{service-client,service-server,action-client,action-server,parameter}/`.

### Rust (`dora-ros2-bridge`)

A Rust node uses `ros2-client` directly with the generated message structs from
`dora_ros2_bridge::messages::<package>`. For another node's parameters,
`dora_ros2_bridge::transport::parameters::ParameterClient` wraps its six
`rcl_interfaces` services and its `/parameter_events` on both transports
(`DdsParameterClient::new(&mut ros_node, "/robot/arm")`, or
`zenoh::parameters::ParameterClient::declare` on native Zenoh). Topic, service, and action client/server
are all native `ros2-client` calls; the action server uses
`AsyncActionServer<A>` (no extra codegen needed).

```rust
use dora_ros2_bridge::{ros2_client, messages::example_interfaces::action::Fibonacci};

let server = ros_node.create_action_server::<Fibonacci>(
    ros2_client::ServiceMapping::Enhanced,
    &ros2_client::Name::new("/", "fibonacci").unwrap(),
    &ros2_client::ActionTypeName::new("example_interfaces", "Fibonacci"),
    action_qos,
)?;
```

See `examples/ros2-bridge/rust/{topic-pub,topic-sub,service-client,service-server,action-client,action-server,turtle}/`.

### C++ (cxx codegen)

A C++ node includes the generated headers and calls package-namespaced creation
functions; data is `rust::Box`/generated structs. Service and action servers are
driven by a `matches` / `downcast` event loop, mirroring the clients.

```cpp
#include "ros2-bridge/msg/example_interfaces.h"

auto server = example_interfaces::create_Fibonacci_action_server(
    *node, "/", "fibonacci", qos, merged_events);
// in the event loop:
if (server->matches(event)) {
    auto goal_event = server->downcast(std::move(event));
    auto goal = goal_event->get_goal();
    // ... compute ...
    server->publish_feedback(goal_event->get_goal_id(), feedback);
    server->send_result(goal_event->get_goal_id(), ActionStatusEnum::Succeeded, result);
}
```

| C++ surface | Creation function |
|---|---|
| topic | `create_topic_<pkg>_<Type>` + `create_publisher` / `create_subscription` |
| service client | `create_client_<pkg>_<Name>` → `wait_for_service` / `send_request` / `matches` / `downcast` |
| service server | `create_service_server_<pkg>_<Name>` → `matches` / `downcast` (`get_request` / `get_id`) / `send_response` |
| action client | `<pkg>::create_<Name>_action_client` → `wait_for_action` / `send_goal` / `request_result` / `matches_*` / `downcast_*` |
| action server | `<pkg>::create_<Name>_action_server` → `matches` / `downcast` (`get_goal` / `get_goal_id`) / `publish_feedback` / `send_result` |

See `examples/ros2-bridge/c++/{turtle,service-server,action-client,action-server}/`.

On native Zenoh (`init_ros2_context_with_transport` with `ZenohHumble` or
`ZenohRep2016`), C++ topics, services and actions work.
A Zenoh service client returns responses from `downcast` in the order the
requests were sent, even when the server answers them out of order (on DDS,
responses come in the order they arrive). So a request that gets no response
holds back the ones after it: after 30 s it arrives as an error from
`downcast`, and the others follow. At most 64 requests are in flight; up to
64 more wait to be sent (their 30 s start when they are sent), and
`send_request` fails once that queue is full.

Action differences from DDS:

- `send_goal` fails at once with "service request timed out" while no action
  server is matched (on DDS it waits until its timeout), so call
  `wait_for_action` first.
- While C++ hasn't read 16 accepted goals, the server rejects new goals, also
  after those goals were aborted as stale. On DDS the server rejects them too,
  except in that stale case: there it stops taking goals until C++ reads one.
- `send_result` returns once the result is stored, instead of waiting for the
  client's `request_result`; later requests get the stored result. A server
  keeps 16 goals: a new goal replaces the oldest finished one, whose result is
  then `Unknown`.
- A client's `cancel_goal` is accepted: the goal moves to `Canceling` in the
  status stream. The reply codes follow rcl, as for a server that accepts
  every cancel (a goal already canceling or finished gives
  `ERROR_GOAL_TERMINATED`). The C++ server gets no event for it, so the goal
  runs until the server calls `send_result`. On DDS the server doesn't answer
  cancel requests at all.
- `request_result` for a goal the server doesn't know returns `Unknown` with
  default values, as rclcpp does.
- If no action server is matched, `request_result` produces an immediate
  error event on Zenoh. DDS silently drops the request.
- The server holds up to 16 `get_result` requests per unfinished goal,
  across all clients. Once a goal's 16 slots are full, a new request
  displaces an older one from a client that already has more than one
  pending, and that displaced request immediately gets `Unknown` with
  default values — the same reply `request_result` gets for a goal the
  server doesn't know. A request is answered with an error only once every
  slot is a different client's single request. Once the goal finishes,
  requests can fetch the stored result.
- A client's `request_result` returns an error while 64 earlier calls are
  still waiting for their goal or for their result event to be read.

The public Rust `TypedActionServer` sizes its result service to at least 64
pending requests, or `16 * max_goals + 16` if that is larger. The extra
slots let it answer new requests while every unfinished goal has 16
waiters. A goal limit that overflows this calculation is rejected at
declaration.

On both transports, a goal still running 300 s after it was accepted is
aborted when the next goal comes in, even while it publishes feedback. On
Zenoh, `request_result` for it then returns `Aborted` with default values; on
DDS only the status stream shows `Aborted`.

### Discovery & RMW notes (native servers)

- **Dora-hosted servers interoperate with `rcl` clients in both directions.**
  A real `rclcpp`/`rclpy` client (or the `ros2` CLI) discovers and calls Dora
  service and action servers, and Dora clients call `rcl` servers, on both
  Fast-DDS and CycloneDDS. CycloneDDS needs `ros2-client` 0.11 or later, which
  fixed the decoding of Cyclone-mapped request and response bodies.
- **RMW must match.** Service/action correlation differs between Fast-DDS
  (`Enhanced`) and Cyclone mappings; the bridge picks the mapping from
  `RMW_IMPLEMENTATION` (at codegen time for native, runtime for the YAML bridge).
  A mismatch makes calls hang. Set `RMW_IMPLEMENTATION` consistently on both sides;
  on DDS the bridge warns when it sees a peer whose RMW does not fit (see below).
- **A Dora node's own parameters are out of reach of CycloneDDS peers.** On
  DDS, `ros2-client` serves a node's six parameter services with the Fast-DDS
  (`Enhanced`) mapping whatever `RMW_IMPLEMENTATION` says, so
  `ros2 param list/get/set` and other clients on `rmw_cyclonedds_cpp` time out
  on a Dora node's parameters, and so does a Dora parameter client under
  CycloneDDS ([#4215](https://github.com/dora-rs/dora/issues/4215)). Peers on
  Fast-DDS, Dora's native Zenoh transport, and Dora parameter clients of
  `rclcpp`/`rclpy` nodes are not affected. The fix waits on a `ros2-client`
  release with [Atostek/ros2-client#86](https://github.com/Atostek/ros2-client/pull/86).
- **Clients wait for their server** before the first request: service clients
  and action clients, up to 20 s. On DDS they also wait until the server has
  matched them on its side: discovery is asymmetric, and a request sent earlier
  is dropped, or its response is lost
  ([#4213](https://github.com/dora-rs/dora/issues/4213)). After 20 s the Python
  clients raise an error, the YAML service client fails, and the YAML action
  client logs a warning and keeps running (its goals time out until a server
  appears).
- **Hosts with several network interfaces.** dora advertises an address for every
  IPv4 interface, including `docker0`, VPN and link-local ones. A ROS 2 node on
  another host may pick one it cannot reach: its data then never arrives, while
  dora's data still reaches it. Set `DORA_ROS2_DDS_INTERFACES` to the local IPv4
  address (or comma-separated addresses) on the network your ROS 2 peers use, for
  example `DORA_ROS2_DDS_INTERFACES=192.168.1.231`; dora then advertises only
  those addresses and sends discovery multicast only on their interfaces. An
  address this host does not have is an error when the context is created, and
  one whose interface is down or cannot multicast gets a warning. The address
  must stay assigned while dora runs. The peers have their own settings:
  `<Interfaces>` in `CYCLONEDDS_URI` for CycloneDDS, an interface allowlist
  profile for Fast-DDS.
- **Type hashes (Iron and later).** dora's DDS endpoints announce the
  REP-2016 hash of their type (`typehash=RIHS01_…` in the endpoint's USER_DATA),
  as `rmw` does, so `ros2 topic info -v` and rclpy's `topic_type_hash` show it
  instead of `INVALID`. The hash comes from the type descriptions that ROS 2
  installs under `AMENT_PREFIX_PATH` (`share/<package>/msg/<Name>.json`, and
  `srv`, `action`); a type without one announces no hash. Humble installs none
  and has no type hashes, so there dora announces none either.

### DDS diagnostics

On the DDS transport, the YAML and Python bridges print a `warning:` line on
stderr (shown by default), once per finding, when they detect a misconfiguration
that otherwise fails silently:

- **QoS mismatch.** A ROS 2 endpoint on the same topic whose QoS can never match
  dora's endpoint, with the policy and both values, for example
  `QoS mismatch on /chatter: dora subscription and remote publisher 01.0f.… never match; reliability: the reader requests RELIABLE, the writer offers BEST_EFFORT`.
- **RMW mapping.** Services or actions served by Fast-DDS or CycloneDDS peers
  while dora frames them for the other mapping; the warning names the
  `RMW_IMPLEMENTATION` value to set.
- **Distro Gid width.** `ROS_DISTRO` names a distro whose `Gid` width differs from
  the build (see [Distro constraint](#distro-constraint)); the warning names the
  distro feature to add, or the newer one to drop.
- **Several network interfaces.** `DORA_ROS2_DDS_INTERFACES` is unset, dora
  advertises more than one non-loopback address, and a ROS 2 endpoint on another
  host talks to one of dora's; the warning lists the addresses (see
  [Discovery & RMW notes](#discovery--rmw-notes-native-servers)). Peers on the
  same host reach dora over loopback, so a laptop with Docker or a VPN gets no
  warning for a same-host dataflow; a container on a Docker bridge network
  counts as another host. The warning says dora is exposed to the problem, not
  that data is being lost: it also appears when the peer happens to pick a
  reachable address.

The checks read RustDDS's discovery data every 2 seconds and run for every DDS
context; they do not change what is sent or matched. Each dora endpoint is
checked while it exists: once a Python publisher, subscription, client or server
is dropped, peers that appear later are no longer compared with it.

### Interop testing

`scripts/ros2-dds-interop.sh <humble|kilted>` runs the Python and YAML bridges
against real `rclpy` peers over Fast-DDS and CycloneDDS, in both directions. It
runs nightly as `ROS2 DDS Interop (Humble)` / `(Kilted)`. Cells that fail today
are listed, with their issues, in `tests/ros2-dds/expected-failures.txt`; check
there before relying on a cell of the capability table above on DDS. See
`tests/ros2-dds/README.md` for the details. The Zenoh counterpart is
`scripts/ros2-zenoh-interop.sh`.

---

## Limitations and Known Constraints

These constraints apply to the **YAML / dynamic bridge**. The native code APIs
have their own notes under [Discovery & RMW notes](#discovery--rmw-notes-native-servers)
(notably: the Python action client/server *do* support cancel).

- **Action cancel needs a `cancel` output**: Without one, the YAML action server rejects ROS2 cancel requests (see [Canceling goals](#canceling-goals)).
- **Action server wait**: Before its first goal, the action client waits up to 20 s for the action server. If the server is not there by then, it logs a warning and each goal times out (30s) until the server appears.
- **Service client limits**: The YAML service client keeps at most `qos.keep_last` (default 10, at most 64) requests in flight, and its 30 s response timeout is not configurable.
- **QoS uniform for service/action channels**: The `qos` config applies to all service/action sub-channels (goal, result, cancel, feedback, status). Per-channel QoS is not configurable. On the DDS transport these channels additionally apply the override described in [Service and action QoS](#service-and-action-qos-dds-only); on the Zenoh transport ordinary service/action channels use the configured QoS as-is. On both transports the action status channel is always reliable and `transient_local` (see [Action status channel](#action-status-channel)).
- **`AMENT_PREFIX_PATH` required**: The bridge fails at startup if no ROS2 message definitions are found.
- **Max 64 topics**: Multi-topic mode supports at most 64 topics per bridge node.
- **Max 8 concurrent action goals**: Additional goals receive `Aborted` status (DDS without a `goal_response` input) or are rejected (native Zenoh, or with a `goal_response` input) when the limit is reached.
- **Max 64 pending service requests (server)**: Requests are dropped when the queue is full.

### Distro constraint

This applies to **all** bridge surfaces (YAML and native code APIs).

- **Pick one distro for the whole build.** `ros2-client`'s distro features form a chain (`kilted` -> `jazzy` -> `iron` -> `humble` -> `galactic`) and it compiles for the *newest* one it sees. `dora-ros2-bridge`, `dora-ros2-bridge-arrow`, the YAML bridge node, and the Python bridge each expose `ros2-humble` (default), `ros2-iron`, `ros2-jazzy`, and `ros2-kilted`, mapped 1:1 onto that chain. They are a selector, not an additive set: `ros2-jazzy` doesn't add Jazzy support next to Humble, it replaces Humble's `Gid` layout for the entire build, and no dora feature turns that back off.
- **Humble is a floor, not a lock.** The workspace keeps `features = ["humble"]` on its `ros2-client` line, so `ros2-humble` is on by default and a `--no-default-features` build still resolves to Humble instead of `ros2-client`'s Galactic fallback. A newer distro enabled anywhere in the build wins over it; there is no way to force "exactly Humble".
- **The `Gid` width is what changes.** Humble and Galactic use the **24-byte `Gid`**, Iron and newer the **16-byte** one, and that is the `rmw_dds_common` graph-discovery wire format. ROS 2 changed it between Humble and Iron, so graph *discovery* against an Iron-or-newer stack will not match a Humble build. Topic, service, and action **payloads are unaffected** -- those are ordinary CDR and interoperate across distros regardless.
- **Feature unification can switch the distro from outside dora.** Cargo compiles one `ros2-client` per build with the union of every enabled feature. If any other crate in the dependency graph enables a newer distro, the bridge becomes that distro too, with nothing in dora to stop it. Depending on `ros2-client` with its default features does exactly that, because its default is `jazzy`. Match the whole build, not just the bridge's own features.
- **Nothing warns at build time.** At runtime, the bridge prints a warning on stderr when `ROS_DISTRO` names a distro whose `Gid` width differs from the build: ROS 2 graph tools such as `ros2 node list` will not show dora's nodes, while topics, services and actions keep working. `ros2-client` also logs its own check on the first `Context` (an error when `ROS_DISTRO` doesn't match the build, a warning when it is unset), but through the `log` crate, so it may not reach the output.

### Building for your ROS distro

Published artifacts are Humble builds. To target another distro, build from a checkout with the matching feature. A mismatch is what produces `ROS_DISTRO='jazzy' but ros2-client was built for 'humble'`.

**YAML bridge.** The `dora-ros2-bridge-node` binary isn't distributed, so build it and put it on `PATH` (the descriptor resolver spawns it by name):

```bash
cargo install --git https://github.com/dora-rs/dora dora-ros2-bridge-node --features ros2-jazzy
```

**In-process Python.** The `dora-rs` wheel links `dora-ros2-bridge-python` unconditionally, so `from dora import Ros2Context` only changes distro with a rebuild:

```bash
maturin build -m apis/python/node/Cargo.toml --features ros2-jazzy
```

The standalone bridge module used by the Zenoh interop harness builds the same way, with `--manifest-path libraries/extensions/ros2-bridge/python/Cargo.toml`.

**C++ nodes.** `dora-node-api-cxx` has no `ros2-*` features of its own, so a C++ build gets the Humble default. Select another distro through the bridge directly, with `--features dora-ros2-bridge/ros2-jazzy` (the `ros2-bridge` feature has to be on).

---

## Best Practices

**Source your ROS2 environment before running.** Ensure `AMENT_PREFIX_PATH` is set and includes all required message packages. The bridge logs an error if no definitions are found.

**Start action servers before the dataflow, or soon after it.** Before its first goal, the action client waits up to 20 s for the server; after that, goals time out after 30 seconds until it appears.

**Use multi-topic mode for related topics.** Bridging `/turtle1/pose` (subscribe) and `/turtle1/cmd_vel` (publish) on the same bridge node reduces resource usage compared to two separate bridge nodes.

**Match Arrow field names exactly.** The bridge validates that Arrow struct field names match the ROS2 message definition. Missing fields use default values (zero for numbers, empty string). Extra fields cause an error.

**Use explicit `output`/`input` in multi-topic mode.** Default ID mapping (stripping `/`, replacing `/` with `_`) can be confusing for deep topic names. Explicit IDs make the dataflow YAML self-documenting.

**Set QoS to match the ROS2 publisher/subscriber.** QoS mismatches (e.g., reliable subscriber with best-effort publisher) cause silent communication failures. Check with `ros2 topic info -v /topic_name` to see the existing QoS settings.

**Pass through `request_id` in service responses.** The bridge correlates responses to requests using the `request_id` metadata parameter. If the handler does not include `request_id` in the response metadata, the bridge cannot match the response to the original ROS2 request.
