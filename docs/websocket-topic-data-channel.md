# WebSocket Topic Data Channel

The topic data channel extends the WebSocket control plane to proxy live dataflow messages from the coordinator to CLI clients. Instead of requiring direct Zenoh network access, CLI commands like `topic echo`, `topic hz`, and `topic info` receive message data over the existing WebSocket connection as binary frames.

## Motivation

| Scenario | Before (Zenoh direct) | After (WS proxy) |
|----------|----------------------|-------------------|
| CLI on same machine as daemon | Works | Works |
| CLI remote, Zenoh reachable | Works | Works |
| CLI remote, no Zenoh access | Fails | Works |
| Browser-based web UI | Impossible | Possible |
| Embedded target, no local disk | Cannot record locally | `--proxy` streams to CLI |

The key insight: CLI and future web UIs connect to the coordinator via WebSocket. By having the coordinator subscribe to Zenoh on their behalf and forward messages as binary frames, topic inspection works anywhere the WebSocket connection reaches.

---

## Architecture

```
CLI  ──── WS (binary frames) ────>  Coordinator  ──── Zenoh sub ────>  Daemon
                                    (Zenoh proxy)                      (debug publish)
```

The coordinator acts as a Zenoh proxy:

1. CLI sends a `TopicSubscribe` request over the existing text-frame WS protocol
2. Coordinator validates the dataflow and opens Zenoh subscribers
3. Coordinator forwards each Zenoh sample as a binary WS frame back to the CLI
4. CLI dispatches binary frames by subscription UUID to the appropriate consumer

### Key source files

| File | Role |
|------|------|
| `libraries/message/src/cli_to_coordinator.rs` | `TopicSubscribe`, `TopicUnsubscribe` request variants |
| `libraries/message/src/coordinator_to_cli.rs` | `TopicSubscribed` reply variant |
| `binaries/coordinator/src/ws_control.rs` | Zenoh proxy: subscribe, forward binary frames |
| `binaries/coordinator/src/control.rs` | `ControlEvent::TopicSubscribe` for validation |
| `binaries/cli/src/ws_client.rs` | `WsSession::subscribe_topics()`, binary frame dispatch |
| `binaries/cli/src/command/topic/echo.rs` | Topic echo via WS |
| `binaries/cli/src/command/topic/hz.rs` | Topic frequency measurement via WS |
| `binaries/cli/src/command/topic/info.rs` | Topic metadata/stats via WS |
| `binaries/cli/src/command/record.rs` | `--proxy` flag for WS-based recording |

---

## Wire Protocol

### Subscription handshake (JSON text frames)

The subscription uses the existing UUID-correlated request-reply protocol:

**Request** (CLI -> Coordinator):
```json
{
  "id": "abc-123",
  "method": "control",
  "params": {
    "TopicSubscribe": {
      "dataflow_id": "550e8400-...",
      "topics": [["camera_node", "image"], ["lidar_node", "points"]]
    }
  }
}
```

**Response** (Coordinator -> CLI):
```json
{
  "id": "abc-123",
  "result": {
    "TopicSubscribed": {
      "subscription_id": "7f1b3a00-..."
    }
  }
}
```

**Unsubscribe** (CLI -> Coordinator):
```json
{
  "id": "def-456",
  "method": "control",
  "params": {
    "TopicUnsubscribe": {
      "subscription_id": "7f1b3a00-..."
    }
  }
}
```

A connection can only unsubscribe the subscriptions it created itself. An id
it does not own gets an error reply and leaves the subscription untouched.

Every `TopicSubscribe` creates a new subscription with its own id and its own
daemon streams, even when it repeats an earlier request's dataflow and topics.
A connection can hold at most 16 live subscriptions. Subscriptions the
coordinator has already ended (a reader that stayed too slow, a finished
dataflow) do not count towards that limit.

### Binary data frames

After the handshake, the coordinator pushes binary WS frames. Each frame has a fixed-size header:

```
 0                   16                              N
 ├───────────────────┼──────────────────────────────┤
 │  subscription_id  │  Timestamped<InterDaemonEvent>│
 │  (16 bytes UUID)  │  (postcard serialized)        │
 └───────────────────┴──────────────────────────────┘
```

| Field | Size | Description |
|-------|------|-------------|
| `subscription_id` | 16 bytes | UUID matching the `TopicSubscribed` ack, for multiplexing |
| payload | variable | Raw `Timestamped<InterDaemonEvent>` postcard bytes from Zenoh |

The 16-byte UUID prefix allows multiplexing multiple subscriptions on a single WS connection without additional framing overhead.

### Protocol version

The frames above carry no envelope and no self-describing encoding, so a peer
speaking a different binary format **misparses** them rather than failing to
decode. The subscription handshake therefore exchanges a version, and either
side refuses the subscription on mismatch:

| Version | Payload encoding |
|---------|------------------|
| (absent) | pre-1.0, bincode — predates this handshake |
| 1 | bincode |
| 2 | postcard (current, `dora_message::TOPIC_DATA_PROTOCOL_VERSION`) |

> **Output ids: request vs. frame.** `TopicSubscribe` accepts the *public* output
> id -- the one a descriptor's `inputs:` mapping would use, which for a node with
> a single `operator:` block is the bare name (`image`, not `op/image`). The
> coordinator translates it to the resolved id the daemon keys its watchers by,
> and `InterDaemonEvent::Output` frames report **that** resolved id. A subscriber
> matching frames against the ids it asked for must undo the translation: strip
> the leading `<operator_id>/` for single-`operator:` nodes. Nodes with an
> `operators:` list, and plain nodes, use the same id in both directions.

`TopicSubscribe` carries the client's version and `TopicSubscribed` carries the
coordinator's:

```json
{"TopicSubscribe":  {"dataflow_id": "...", "topics": [...], "protocol_version": 2}}
{"TopicSubscribed": {"subscription_id": "...", "protocol_version": 2}}
```

Both fields are `#[serde(default)]`, so a peer that predates the handshake
simply omits them — which deserializes to `None` and is rejected for the same
reason a wrong number is. The rejection names both sides, so an operator can
tell which one is old:

```
topic data protocol mismatch: client predates the topic data protocol handshake
(bincode-era frames), this side speaks 2.
Binary frames are positionally encoded, so subscribing would silently misparse
rather than fail. Upgrade whichever side is older.
```

Bump `TOPIC_DATA_PROTOCOL_VERSION` whenever the binary payload encoding changes.
The JSON handshake itself is self-describing and does not need the bump.

### Direct subscriptions

`dora topic echo`, `hz` and `info` first ask to read the topics straight from
zenoh, so their data doesn't pass through the coordinator. Their request sets
`"direct": true`:

```json
{"TopicSubscribe":  {"dataflow_id": "...", "topics": [...], "protocol_version": 2, "direct": true}}
{"TopicSubscribed": {"subscription_id": "00000000-0000-0000-0000-000000000000", "protocol_version": 2,
                     "zenoh_sources": [{"endpoint": "tcp/10.0.0.2:5456", "topics": [["camera", "image"]]}]}}
```

- The coordinator runs the same checks as for a relayed subscription (the
  outputs exist, `enable_debug_inspection` is on), but starts no daemon stream.
- It answers with one source per daemon running a requested output: the
  daemon's zenoh endpoint, and the outputs it runs. A loopback endpoint is only
  given to a CLI on the coordinator's host.
- The CLI opens one zenoh client session per source, because a client session
  links to a single endpoint. It subscribes there to the outputs' data and
  `@schema` keys, and rebuilds each sample into the same frame payload a relayed
  frame carries.
- That session starts from the deployment's zenoh settings, as the daemons'
  do: the file named by `ZENOH_CONFIG`, or the `DORA_ZENOH_CONFIG_OVERLAY`
  overlay. TLS, authentication or a `namespace` set there therefore apply to the
  CLI too, when it runs with the same variables. An overlay a daemon was given
  with `--zenoh-config-overlay` is not visible to the CLI, which then needs
  `DORA_ZENOH_CONFIG_OVERLAY` set to the same file. Without it, authentication
  or TLS the CLI lacks makes its connection fail, and the CLI falls back to
  the relay. A `namespace` or access control lets it connect but
  receive nothing, with no fallback; the topic commands then hint at
  `DORA_TOPIC_DIRECT=off`. Client mode, the one endpoint,
  no listener and no multicast are set on top of them, and the overlay's
  endpoint lists are left out.
- It also subscribes to each output's control key. A message that takes the
  daemon path instead of the node's own zenoh publisher (every message of an
  output pinned there, for example one with a `queue_policy: backpressure`
  consumer) is published there by the daemon, as the relayed frame payload,
  while anything subscribes in a debug dataflow. Each message takes one of the
  two keys.

The CLI relays instead, on the same receiver, when it can't use the direct path:
- the coordinator answers without `zenoh_sources`, because a daemon has no
  endpoint the CLI can dial or because the coordinator predates the field;
- an endpoint is a loopback one but the CLI didn't reach the coordinator on its
  host, by the coordinator's own rule. Behind a reverse proxy on that host, the
  coordinator sees the CLI as local;
- an endpoint can't be reached within 3 seconds;
- `DORA_TOPIC_DIRECT=off` is set.

`dora record --proxy` always relays.

`dora topic echo` and `dora topic info` log to stderr, so the warnings zenoh
prints when an endpoint can't be reached stay out of their output.

If the direct path connects but nothing arrives, for example through an SSH
tunnel to the coordinator, which both sides see as local, `dora topic echo`'s
no-data hint points to `DORA_TOPIC_DIRECT=off`.

A direct subscriber reads zenoh like any other peer on the network, so the
coordinator's token and `enable_debug_inspection` only gate the request for the
endpoints, not the data itself. That data was already readable by anyone who can
reach the zenoh network.

---

## Data Flow

```
CLI                         WsSession                     Coordinator
 │                              │                              │
 │── subscribe_topics() ───────>│                              │
 │                              │── WsRequest{TopicSubscribe} >│
 │                              │                              │ validate dataflow
 │                              │                              │ open Zenoh session (lazy)
 │                              │                              │ spawn subscriber tasks
 │                              │<── WsResponse{TopicSubscribed}│
 │<── (sub_id, data_rx) ───────│                              │
 │                              │                              │
 │                              │       ┌── Zenoh sample ──────│ Daemon publishes
 │                              │<──────│ Binary frame         │
 │<── data_rx.recv() ──────────│       │ (sub_id + payload)   │
 │                              │       │                      │
 │                              │<──────│ Binary frame         │
 │<── data_rx.recv() ──────────│       │                      │
 │                              │       └                      │
 │                              │                              │
 │   (drop session) ───────────>│── Close ────────────────────>│ abort subscriber tasks
```

### Coordinator internals

1. **Validation**: `ControlEvent::TopicSubscribe` is sent to the coordinator event loop, which checks that the dataflow exists and has `enable_debug_inspection: true` enabled
2. **Lazy Zenoh**: The coordinator's Zenoh session is opened on the first `TopicSubscribe` request and reused for subsequent subscriptions on the same WS connection
3. **Per-topic tasks**: Each `(node_id, data_id)` pair spawns a tokio task that subscribes to the corresponding Zenoh topic and forwards samples to the binary frame channel
4. **Backpressure**: The binary frame channel has capacity 64. `try_send` is used -- if the channel is full (slow consumer), samples are silently dropped rather than blocking the Zenoh subscriber
5. **Cleanup**: When the WS connection closes, all subscriber tasks are aborted

### WsSession (CLI side)

The `WsSession::subscribe_topics()` method:

1. Serializes a `TopicSubscribe` request
2. Sends `SessionCommand::SubscribeTopics` through the internal command channel
3. The async `session_loop` wraps it as a `WsRequest` and sends it
4. On receiving the `TopicSubscribed` ack, registers the `data_tx` sender in `topic_subscribers` keyed by `subscription_id`
5. Binary frames are dispatched by extracting the first 16 bytes as UUID and sending the remainder to the matching `data_tx`

State maintained in `session_loop`:
- `pending_topic_subscribes: HashMap<Uuid, (ack_tx, data_tx)>` -- awaiting ack
- `topic_subscribers: HashMap<Uuid, Sender>` -- active subscriptions receiving binary data

---

## Prerequisites

The dataflow descriptor must enable debug message publishing:

```yaml
debug:
  enable_debug_inspection: true
```

Without this, the coordinator rejects the `TopicSubscribe` with:
```
dataflow {id} not found or enable_debug_inspection not enabled
```

---

## CLI Commands

### `dora topic echo`

Stream topic data to the terminal in real-time.

```bash
# Echo a single topic
dora topic echo -d my-dataflow camera_node/image

# Echo multiple topics
dora topic echo -d my-dataflow robot1/pose robot2/vel

# JSON output for piping
dora topic echo -d my-dataflow robot1/pose --format json
```

Internally: calls `session.subscribe_topics()`, receives `Timestamped<InterDaemonEvent>` from the `data_rx` channel, deserializes Arrow data, and renders as table or JSON.

### `dora topic hz`

Interactive TUI displaying per-topic publish frequency statistics.

```bash
# All topics
dora topic hz -d my-dataflow --window 10

# Specific topics
dora topic hz -d my-dataflow robot1/pose robot2/vel --window 5
```

Uses ratatui for the TUI. A background `std::thread` receives events from `data_rx` and dispatches to per-topic `HzStats` trackers via a `BTreeMap<(node_id, data_id), index>` lookup.

### `dora topic info`

One-shot topic metadata and statistics.

```bash
dora topic info -d my-dataflow camera_node/image --duration 5
```

Collects messages for `--duration` seconds, then displays type information, publisher, subscribers (from descriptor), message count, and bandwidth.

### `dora record --proxy`

Stream dataflow data through WebSocket for local recording.

```bash
# Start dataflow first
dora start dataflow.yml --detach

# Record via proxy (data streams through coordinator to CLI)
dora record dataflow.yml --proxy -o capture.drec

# Record specific topics
dora record dataflow.yml --proxy --topics sensor/image,lidar/points
```

Use case: the target machine (running the daemon) has no local disk or limited storage. The `--proxy` flag routes data through the coordinator WebSocket to the CLI machine, where the `.drec` file is written locally.

Without `--proxy` (default), a record node is injected into the dataflow and records directly on the daemon's machine.

---

## Zenoh Topic Format

The coordinator subscribes to Zenoh topics using the format from `dora_core::topics::zenoh_output_publish_topic()`:

```
dora/{dataflow_id}/{node_id}/{data_id}
```

Each topic carries `Timestamped<InterDaemonEvent>` as its payload, serialized with [postcard](https://docs.rs/postcard) -- a compact, non-self-describing binary format with a documented, stable wire spec. The coordinator forwards these bytes as-is (prepended with subscription UUID) -- no re-serialization.

> **Wire break (dora 1.0):** this payload was bincode-encoded before 1.0. The encoding is positional in both formats, so a bincode-era subscriber does not fail cleanly against postcard frames -- it misparses them. The subscription handshake carries a `protocol_version` on both sides precisely so that mismatch is refused at subscribe time instead of surfacing as corrupt data; see [Protocol version](#protocol-version) below.

---

## Backpressure and Performance

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| Binary frame channel capacity | 64 | Balance between latency and memory |
| Drop policy | Drop on full | Prefer freshness over completeness |
| Binary format | Raw postcard (no base64) | Avoid 33% overhead for large payloads |

For high-throughput topics (camera images, point clouds), the binary frame channel may fill up if the WS connection is slow. Dropped samples are silent -- the CLI will show reduced frequency in `topic hz` but won't stall.

---

## Error Handling

| Error | Source | Response |
|-------|--------|----------|
| Dataflow not found | Coordinator validation | WsResponse with error message |
| `enable_debug_inspection` not enabled | Coordinator validation | WsResponse with error message |
| Zenoh session open failure | Coordinator | WsResponse with error message |
| Zenoh subscriber failure | Per-topic task | Warning log, task exits |
| Binary frame too short (<16 bytes) | CLI session_loop | Warning log, frame dropped |
| Unknown subscription UUID | CLI session_loop | Frame dropped silently |
| WS connection closed | Either side | All tasks aborted, pending acks get error |

---

## Test Coverage

| Tier | Location | What's covered |
|------|----------|----------------|
| Unit (client) | `binaries/cli/src/ws_client.rs` | `handle_response_topic_subscribe_ack` -- verifies ack routing and subscriber registration |
| Unit (all existing) | `binaries/cli/src/ws_client.rs` | Updated to pass topic subscribe state through `handle_response` |

The `TopicSubscribe` / binary frame path is primarily validated via integration testing with a running coordinator and Zenoh session. See [Testing Guide](testing-guide.md) for smoke test instructions.
