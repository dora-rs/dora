# Dora CLI Reference

Dora (AI-Dora, Dataflow-Oriented Robotic Architecture) is a 100% Rust framework for building real-time robotics and AI applications. This document covers the `dora` CLI from both an end-user and developer perspective.

## Table of Contents

- [Quick Start](#quick-start)
- [Installation](#installation)
- [Core Concepts](#core-concepts)
- [Dataflow Descriptor](#dataflow-descriptor)
- [Command Reference](#command-reference)
  - [Lifecycle](#lifecycle-commands)
  - [Monitoring](#monitoring-commands)
  - [Debugging](#debugging-commands)
  - [Setup](#setup-commands)
  - [Utility](#utility-commands)
  - [Self-Management](#self-management-commands)
- [Environment Variables](#environment-variables)
- [Architecture Guide](#architecture-guide)
- [Writing Nodes](#writing-nodes)
- [Writing Operators](#writing-operators)
- [Distributed Deployments](#distributed-deployments) -- see also [Distributed Deployment Guide](distributed.md) for cluster management, scheduling, and operations
- [Troubleshooting](#troubleshooting)
- [Debugging and Observability](debugging.md) -- standalone guide covering record/replay, topic inspection, log analysis, and resource monitoring
- **API References:** [Rust](../languages/rust.md) | [Python](../languages/python.md) | [C](../languages/c.md) | [C++](../languages/cpp.md)

---

## Quick Start

```bash
# Create a new project
dora new my-robot --kind dataflow --lang rust

# Run locally (no coordinator/daemon needed)
dora run dataflow.yml

# Exit as soon as every node has finished. Without this, a dataflow in
# which any node consumes a `dora/timer/...` input never ends on its
# own: a timer input has no upstream node, so it never closes, and the
# node consuming it is never told its inputs are done.
dora run dataflow.yml --exit-when-nodes-finish

# Or use coordinator/daemon for production
dora up
dora start dataflow.yml --attach
# Ctrl-C to stop
dora down
```

## Installation

### From crates.io (recommended)

```bash
cargo install dora-cli
```

### From source

```bash
cargo install --path binaries/cli --locked
```

### Verify

```bash
dora --version
dora status
```

---

## Core Concepts

### Dataflow

A **dataflow** is a directed graph of nodes connected by typed data channels. Nodes produce **outputs** that other nodes consume as **inputs**. The framework handles data routing, serialization (Apache Arrow), and lifecycle management.

### Execution Modes

| Mode | Command | Infrastructure | Use case |
|------|---------|---------------|----------|
| **Local** | `dora run` | None | Development, testing, single-machine |
| **Distributed** | `dora up` + `dora start` | Coordinator + Daemon(s) | Production, multi-machine |

### Component Roles

```
CLI  -->  Coordinator  -->  Daemon(s)  -->  Nodes / Operators
              (control plane)  (per machine)    (user code)
```

- **CLI**: User interface. Sends commands, displays logs.
- **Coordinator**: Orchestrates dataflow lifecycle across machines.
- **Daemon**: Spawns node processes, manages IPC, collects metrics.
- **Node**: A standalone process that produces and consumes Arrow data.
- **Operator**: In-process code running inside a shared runtime (lower latency than nodes).

### Data Format

All data flows through the system as **Apache Arrow** columnar arrays. This enables zero-copy shared memory transfer between co-located nodes and zero-serialization overhead.

---

## Dataflow Descriptor

Dataflows are defined in YAML files. Here is the complete schema:

### Minimal Example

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

### Full Schema

```yaml
# Dataflow-level settings
health_check_interval: 5.0    # health check sweep interval in seconds (default: 5.0)

nodes:
  - id: my-node                 # unique identifier (required)
    name: "My Node"             # human-readable name (optional)
    description: "..."          # description (optional)

    # --- Source (pick one) ---
    path: ./target/debug/my-node          # local executable
    # path: https://example.com/node.zip  # download from URL
    # git: https://github.com/org/repo.git  # build from git
    #   branch: main            # git branch (mutually exclusive with tag/rev)
    #   tag: v1.0               # git tag
    #   rev: abc123             # git commit hash

    # --- Build ---
    build: cargo build -p my-node   # shell command to build (optional)

    # --- Inputs ---
    inputs:
      # Short form: source_node/output_id
      tick: dora/timer/millis/100
      data: other-node/output

      # Long form with options
      sensor_data:
        source: sensor/frames
        queue_size: 10            # input buffer size (default: 10)
        queue_policy: drop_oldest # or "backpressure" (buffers up to 10x queue_size)
        input_timeout: 5.0        # circuit breaker timeout in seconds

    # --- Outputs ---
    outputs:
      - processed
      - status

    # --- Environment ---
    env:
      MY_VAR: "value"
      FROM_ENV:
        __dora_env: HOST_VAR     # read from host environment
    args: "--verbose"             # command-line arguments

    # --- Fault tolerance ---
    restart_policy: on-failure    # never (default) | on-failure | always
    max_restarts: 5               # 0 = unlimited
    restart_delay: 1.0            # initial backoff in seconds
    max_restart_delay: 30.0       # backoff cap in seconds
    restart_window: 300.0         # reset counter after N seconds
    health_check_timeout: 30.0    # kill if no activity for N seconds

    # --- Logging ---
    min_log_level: info           # source-level filter (daemon-side)
    send_stdout_as: raw_output    # route raw stdout as data output
    send_logs_as: log_entries     # route structured logs as data output
    max_log_size: "50MB"          # rotate log files at this size
    max_rotated_files: 5          # number of rotated files to keep (0-100)

    # --- Deployment ---
    deploy:
      machine: A                  # target machine/daemon ID

# Debug settings
debug:
  enable_debug_inspection: true   # required for topic echo/hz/info
```

### Built-in Timer Nodes

Timers are virtual nodes that emit ticks at fixed intervals:

```yaml
inputs:
  tick: dora/timer/millis/100   # every 100ms
  slow: dora/timer/millis/1000  # every 1s
  fast: dora/timer/hz/30        # 30 Hz (~33ms)
```

### Operator Nodes

Operators run in-process inside a shared runtime (no separate process):

```yaml
nodes:
  # Single operator (shorthand)
  - id: detector
    operator:
      python: detect.py
      build: pip install -r requirements.txt
      inputs:
        image: camera/frames
      outputs:
        - bbox

  # List form with an explicit operator id (a runtime node holds exactly
  # one operator; outputs are referenced as runtime-node/preprocessor/<output>)
  - id: runtime-node
    operators:
      - id: preprocessor
        shared-library: ../../target/debug/preprocess
        inputs:
          raw: sensor/data
        outputs:
          - processed
```

### Distributed Deployment

Assign nodes to specific machines using `deploy`:

```yaml
nodes:
  - id: camera-driver
    deploy:
      machine: robot-arm
    path: ./target/debug/camera
    outputs:
      - frames

  - id: ml-inference
    deploy:
      machine: gpu-server
    path: ./target/debug/inference
    inputs:
      frames: camera-driver/frames
    outputs:
      - predictions
```

When nodes are on different machines, communication automatically switches from shared memory to Zenoh pub/sub.

---

## Command Reference

### Lifecycle Commands

#### `dora run`

Run a dataflow locally **in isolation**: spawns nodes in-process via the daemon
library, without binding any coordinator port. Best for development and testing.

Because `dora run` does NOT bind the coordinator port:
- It can be invoked while `dora up` is already running (no port contention).
- Multiple `dora run` invocations can execute in parallel.
- The CLI monitoring commands (`dora list`, `dora stop`, `dora logs`,
  `dora top`, …) do **NOT** attach to a `dora run` execution. Use
  `dora up` + `dora start` instead when you need to attach those tools.

```
dora run <PATH> [OPTIONS]
```

| Argument/Flag | Default | Description |
|---------------|---------|-------------|
| `<PATH>` | required | Path to dataflow descriptor YAML |
| `--stop-after <DURATION>` | | Auto-stop after duration (e.g., `30s`, `5m`) |
| `--uv` | false | Use `uv` for Python node management |
| `--debug` | false | Enable debug topics (equivalent to `enable_debug_inspection: true`) |
| `--allow-shell-nodes` | false | Enable shell-based node execution |
| `--exit-when-nodes-finish[=BOOL]` | descriptor | Exit once all nodes finish, treating `dora/timer/...` inputs as a clock rather than as work. Overrides `exit_when_nodes_finish:` in the YAML; omit it and the YAML decides |
| `--log-level <LEVEL>` | `stdout` | Min display level: `error\|warn\|info\|debug\|trace\|stdout` |
| `--log-format <FORMAT>` | `pretty` | Output format: `pretty\|json\|compact`; `json` emits JSON Lines (one object per log message) |
| `--log-filter <FILTER>` | | Per-node level overrides: `"node1=debug,node2=warn"` |
| `--locked` | false | Use pinned git source commits from a build lockfile |
| `--write-lockfile` | false | Write resolved git source commits to a lockfile during pre-run build |
| `--lockfile <PATH>` | `<dataflow-stem>.dora-lock.yaml` | Override lockfile path |

**Examples:**

```bash
# Basic run
dora run dataflow.yml

# Stop after 10 seconds, only show warnings
dora run dataflow.yml --stop-after 10s --log-level warn

# Python dataflow with uv
dora run dataflow.yml --uv

# Debug one node, silence others
dora run dataflow.yml --log-level warn --log-filter "sensor=debug"

# JSON output for CI pipelines
dora run dataflow.yml --log-format json --stop-after 30s 2>test.json
```

#### `dora up`

Start coordinator and daemon in local mode.

```
dora up
dora up --recreate-store
```

Spawns `dora coordinator` and `dora daemon` as background processes. Waits for both to be ready before returning. Idempotent: if already running, does nothing.

| Flag | Description |
|------|-------------|
| `--auth` | Enable token authentication for the coordinator |
| `--recreate-store` | Archive `~/.dora/coordinator.redb` and start with a fresh persistent store |

If the coordinator cannot start, `dora up` reports its startup error directly. After an upgrade reports an incompatible redb schema, or when the store file is reported as damaged, rerun with `--recreate-store`. The old store is preserved alongside the new one as `coordinator.redb.backup` (or a numbered variant).

The spawned coordinator's stderr is captured to `~/.dora/coordinator-stderr.log` (truncated on each `dora up`) so post-startup errors stay inspectable. `--recreate-store` only operates on the local default store: it is refused when `DORA_COORDINATOR_ADDR` points at a non-loopback address, skipped (with a notice) when a coordinator is already running, and aborted when a process is listening on the coordinator port but the connection fails (e.g. an auth token mismatch) — so a live coordinator's store is never archived out from under it.

#### `dora down` (alias: `dora destroy`)

Tear down coordinator and daemon. Stops all running dataflows first.

```
dora down [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--force` | false | Tear down even if the coordinator has running dataflows, terminating them immediately first |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

> **This is machine-wide, not project-wide.** `dora down` has no notion of
> "your" dataflow or checkout: it connects to whatever coordinator owns the
> port and destroys it, along with its daemons and every dataflow running on
> it. Two checkouts on one machine share `127.0.0.1:6013` by default, so a
> `dora down` in one silently kills the other's work — indistinguishable from
> a coordinator crash on the victim's side.
>
> Since [#2924] the command refuses when the target reports running
> dataflows, listing them. `--force` proceeds, stopping each dataflow
> first.
>
> Teardown does not leave nodes behind. Each daemon waits out the stop
> grace period and kills whatever is still running before it exits, so a
> node that ignores the cooperative stop is terminated rather than
> orphaned ([#2980]). A wedged node therefore makes `dora down` take up
> to the grace period; well-behaved ones exit immediately and cost
> nothing.
>
> **To run instances side by side, give each its own port** — that is the
> isolation mechanism, and every lifecycle command (`up`, `down`, `start`,
> `stop`, `list`, `logs`) follows it:
>
> ```bash
> DORA_COORDINATOR_PORT=6113 dora up
> DORA_COORDINATOR_PORT=6113 dora start flow.yml
> DORA_COORDINATOR_PORT=6113 dora down     # touches only this instance
> ```

[#2924]: https://github.com/dora-rs/dora/issues/2924
[#2980]: https://github.com/dora-rs/dora/issues/2980

#### `dora build`

Run build commands defined in the dataflow descriptor.

```
dora build <PATH> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<PATH>` | required | Dataflow descriptor path |
| `--uv` | false | Use `uv` for Python builds |
| `--local` | false | Force local build (skip coordinator) |
| `--strict-types` | false | Treat type warnings as errors (non-zero exit code) |

**Type checking:** After expanding modules, `build` runs the same type checks as `validate`. Warnings are printed by default; use `--strict-types` (or set `strict_types: true` in the YAML) to fail the build on type mismatches. User-defined types in a `types/` directory next to the dataflow are loaded automatically.

**Build strategy:** If nodes have `deploy` sections and a coordinator is reachable, builds are distributed to target machines. Otherwise, builds run locally.

**Git sources:** Nodes with a `git:` field are cloned/updated before building. The build command runs from the git repository root.

**Managed Python environments (`--uv`):** For Python nodes (`.py` custom nodes with a `build:` block, and runtime nodes with Python operators), `--uv` now creates a dedicated `uv` virtual environment per node at `<working-dir>/.dora/python-envs/<node-id>/`. The build commands run inside that venv with `VIRTUAL_ENV` set and the env's `bin/` (or `Scripts/` on Windows) prepended to `PATH`. `dora start` and `dora run` automatically reuse the same interpreter at spawn time, so a Python node sees the exact dependencies installed at build time — no more drift between build and runtime, and no contamination across nodes. Custom Python nodes without a `build:` block keep using the caller's ambient `uv` environment. The env is reused (not re-created) on subsequent builds.

#### `dora start`

Start a dataflow on a running coordinator.

A dataflow with `deploy` sections that was last built locally (via `dora build
--local`, or via `dora build` with no coordinator reachable) is **rejected**
with an actionable error: the remote daemons that will run the deploy targets
have no access to the local build artifacts. Re-run `dora build` against a
running coordinator before `dora start` (#1956).

```
dora start <PATH> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<PATH>` | required | Dataflow descriptor path |
| `--name <NAME>`, `-n` | | Assign a name to the dataflow |
| `--attach` | auto | Attach to log stream and wait for completion |
| `--detach` | auto | Return immediately after spawn |
| `--debug` | false | Enable debug topics (equivalent to `enable_debug_inspection: true`) |
| `--hot-reload` | false | Watch Python files and reload on change |
| `--uv` | false | Use `uv` for Python nodes |
| `--exit-when-nodes-finish[=BOOL]` | descriptor | Finish once all nodes have, treating `dora/timer/...` inputs as a clock rather than as work. Overrides `exit_when_nodes_finish:` in the YAML; omit it and the YAML decides |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

If neither `--attach` nor `--detach` is specified: attaches if running in a TTY, detaches otherwise.

**Attach mode:** Streams logs, handles Ctrl-C gracefully (first = stop, second = force kill).

**Hot reload:** Watches Python operator source files. On change, sends a reload request to the coordinator which propagates to the daemon.

**Known limitation — editors that save by atomic rename (vim, JetBrains, some IDEs):** the watcher only triggers on `Modify(Data)` events from `notify-rs`, but vim's default save flow writes to a temp file and renames it over the original, which surfaces as `Remove(File)` instead. The reload then misses the change. See [#530](https://github.com/dora-rs/dora/issues/530) and the upstream notify-rs discussion at [notify-rs/notify#247](https://github.com/notify-rs/notify/issues/247).

Workaround until [#530](https://github.com/dora-rs/dora/issues/530) lands a fix: configure your editor to write in place rather than atomic-rename.

- **vim / neovim:** add `:set backupcopy=yes` to your `.vimrc`, or set it ad-hoc per session. This makes vim copy the file and overwrite in place (instead of write-temp + rename).
- **JetBrains IDEs (PyCharm, IntelliJ):** Settings → Appearance & Behavior → System Settings → uncheck "Use 'safe write' (save changes to a temporary file first)".
- **VS Code:** uses in-place writes by default; no workaround needed.

#### `dora stop`

Stop a running dataflow.

```
dora stop [UUID_OR_NAME] [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `[UUID_OR_NAME]` | interactive | Dataflow UUID or name |
| `--name <NAME>`, `-n` | | Alternative name specification |
| `--grace-duration <DURATION>` | | Graceful shutdown timeout |
| `--force`, `-f` | false | Immediate termination |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

If no identifier is given and running in a TTY, presents an interactive picker.

**Stop sequence:** Send Event::Stop -> wait grace duration -> SIGTERM -> hard kill.

#### `dora restart`

Restart a running dataflow (stop + re-start with stored descriptor). No YAML path needed -- the coordinator retains the original descriptor.

```
dora restart [UUID] [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `[UUID]` | | Dataflow UUID |
| `--name <NAME>`, `-n` | | Restart by name instead of UUID |
| `--grace-duration <DURATION>` | | Graceful shutdown timeout for the stop phase |
| `--force`, `-f` | false | Force kill before restart |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Examples:**

```bash
# Restart by name
dora restart --name my-app

# Restart by UUID with forced stop
dora restart a1b2c3d4-... --force
```

#### `dora record`

Record dataflow messages to a `.drec` file for offline replay. See [Debugging Guide](debugging.md#record-and-replay) for full workflows.

```
dora record <DATAFLOW_YAML> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<DATAFLOW_YAML>` | required | Path to dataflow descriptor |
| `-o, --output <PATH>` | `recording_{timestamp}.drec` | Output file path |
| `--topics <TOPICS>` | all | Comma-separated `node/output` topics to record |
| `--proxy` | false | Stream via WebSocket instead of recording on target |
| `--output-yaml <PATH>` | | Write modified YAML without running (dry run) |
| `--queue-size <N>` | `100` | Per-topic queue depth for the injected record node |

Default mode injects a record node into the dataflow. `--proxy` mode requires a running dataflow and `enable_debug_inspection: true`.

**Recording completeness.** The injected record node writes to disk, so a producer burst or a stalled write can outrun it, and the messages it could not take are dropped before the writer sees them. `--queue-size` is how much slack each recorded topic gets; zero-copy payloads (>=4 KB) are limited to that depth from the moment they arrive, and the depth also sizes the node's zenoh ingress channel. Raise it to ride out longer stalls, at the cost of the memory the buffered payloads hold -- peak resident is roughly `queue_size x payload size` per topic, which is a lot for video frames. For payloads at or above the zero-copy threshold, a buffered message also pins its shared-memory region: once a stalled recorder holds more than the producer's pool (`DORA_NODE_SHM_POOL_SIZE`, 8 MiB by default) can spare, that producer falls back to heap copies for all its consumers.

Dropped messages are reported per topic when the run ends, and the summary says `INCOMPLETE`, so a short `.drec` is not mistaken for a whole one. A long capture also warns on stderr the first time it drops something. A clean run reports "no dropped messages detected" rather than "complete": producers publish with `CongestionControl::Drop`, so a message discarded in zenoh's egress never reaches the recorder's counters, and zero drops means nothing was lost on any path the recorder can see.

The record node deliberately does *not* set `queue_policy: backpressure` on its inputs. That policy pins the producer's entire output to the daemon path for **every** consumer, so recording a dataflow would move its traffic off the zero-copy path and change what is being measured -- and it is not lossless anyway (it drops at `10x queue_size`). A recorder must not perturb the system it observes.

#### `dora replay`

Replay a recorded `.drec` file by replacing source nodes with replay nodes. See [Debugging Guide](debugging.md#replaying-a-recording) for full workflows.

```
dora replay <FILE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<FILE>` | required | Path to `.drec` recording |
| `--speed <FLOAT>` | `1.0` | Playback speed (0 = max speed) |
| `--loop` | false | Loop the recording |
| `--replace <NODE_IDS>` | all recorded | Comma-separated nodes to replace |
| `--output-yaml <PATH>` | | Write modified YAML without running (dry run) |

---

### Monitoring Commands

#### `dora list` (alias: `dora ps`)

List running dataflows with metrics.

```
dora list [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--format <FMT>`, `-f` | `table` | Output format: `table\|json`. JSON output uses JSON Lines (one object per line) |
| `--status <STATUS>` | | Filter: `running\|finished\|failed` |
| `--name <PATTERN>` | | Filter by name (case-insensitive substring) |
| `--sort-by <FIELD>` | | Sort by: `cpu\|memory` |
| `--quiet`, `-q` | false | Print only UUIDs |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Output columns:** UUID, Name, Status, Nodes, CPU, Memory

#### `dora clean`

Remove fully-completed dataflows from the coordinator's state. Running dataflows are unaffected. Multi-daemon dataflows where some daemons have finished but others haven't are also skipped — clean only touches dataflows where no daemon is still running.

```
dora clean [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--format <FMT>`, `-f` | `table` | Output format: `table\|json`. JSON output uses JSON Lines (one object per line); each failure is also one JSON object line on stderr, followed by a plain-text error summary (exit code is non-zero) |
| `--quiet`, `-q` | false | Print only cleaned UUIDs |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**What's removed:** Records of fully-completed dataflows from `dataflow_results` and their archived descriptors, plus any persisted-only Succeeded/Failed records that exist on disk (in redb) but not in memory — typically the historical rows from before a coordinator restart, since the recovery loop intentionally does not reload completed dataflows into memory. The coordinator deletes each cleaned entry from the persisted store *first*, and only then drops it from in-memory state — so a dataflow only appears in the command's output when both sides actually got cleaned. The persisted-store deletion cascades to every `dora param` row that belonged to the cleaned dataflow so the state file does not grow unboundedly. Cached build results (`finished_builds`) are intentionally preserved — clearing them would break concurrent `dora build` calls.

**Partial-failure behavior:** If the persisted-store delete fails for one or more dataflows, those dataflows keep their in-memory entries so a later `dora clean` can retry. The CLI prints a `warning:` line per failure to stderr and exits non-zero, distinguishing a partial outage from the "nothing eligible to clean" case. If the persisted-store *enumeration* itself fails (e.g. the redb file is unreadable), the coordinator hard-fails the request with an error reply and leaves all state untouched — the next clean retries once the store is healthy.

**What's lost:** After cleaning, `dora logs <uuid>` no longer works for the cleaned dataflows, and the persisted record is gone (so `dora param` against the cleaned UUID also fails). Save anything you might want to reference later before running `dora clean`.

**When to use:** When `dora list` is cluttered with finished/failed dataflows from past runs, or when a long-lived coordinator's redb state file has grown too large. Less destructive than `dora down + dora up` — the coordinator stays up and daemons stay connected.

#### `dora logs`

Show and follow logs of a dataflow and node.

```
dora logs [OPTIONS] [UUID_OR_NAME]
```

Node selection is via the `--node <NAME>` flag (not positional, as of #1883).

| Flag | Default | Description |
|------|---------|-------------|
| `[UUID_OR_NAME]` | | Dataflow UUID or name |
| `--node <NAME>` | | Single node to show logs for (omit with `--all-nodes`) |
| `--all-nodes` | false | Merge logs from all nodes by timestamp |
| `--tail <N>` | all | Show last N lines |
| `--follow`, `-f` | false | Stream new log entries |
| `--local` | false | Read from local `out/` directory |
| `--since <DURATION>` | | Show logs newer than duration ago |
| `--until <DURATION>` | | Show logs older than duration ago |
| `--level <LEVEL>` | `stdout` | Min log level |
| `--log-format <FORMAT>` | `pretty` | Output format: `pretty\|json\|compact`; `json` emits JSON Lines (one object per log message) |
| `--log-filter <FILTER>` | | Per-node level overrides |
| `--grep <PATTERN>` | | Case-insensitive text search |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Filter pipeline:** Read/Parse -> Time filters -> Grep -> Tail -> Display

**Examples:**

```bash
# Follow all nodes live
dora logs my-dataflow --all-nodes --follow

# Last 50 errors from a specific node
dora logs my-dataflow --node sensor --level error --tail 50

# Search logs from last 5 minutes
dora logs my-dataflow --all-nodes --since 5m --grep "timeout"

# Read local files (no coordinator needed)
dora logs --local --all-nodes --tail 100

# Post-mortem analysis: errors in time window
dora logs --local --node sensor --since 1h --until 30m --level error
```

**Duration formats:** `30` (seconds), `30s`, `5m`, `1h`, `2d`

#### `dora inspect top` (alias: `dora top`)

Real-time TUI monitor for node resource usage (like `top`).

```
dora inspect top [OPTIONS]
dora top [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--refresh-interval <SECONDS>` | `2` | Update interval (min: 1) |
| `--once` | false | Print a single JSON snapshot and exit (for scripting/CI) |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Requires an interactive terminal** (unless `--once` is used).

| Key | Action |
|-----|--------|
| `q` / `Esc` | Quit |
| `Up` / `k` | Select previous node |
| `Down` / `j` | Select next node |
| `n` | Sort by node name |
| `c` | Sort by CPU |
| `m` | Sort by memory |
| `r` | Force refresh |

**Columns:** NODE, STATUS, DATAFLOW, PID, CPU%, MEMORY (MB), RESTARTS, QUEUE, NET TX, NET RX, I/O READ (MB/s), I/O WRITE (MB/s)

- **STATUS**: Running, Restarting, Degraded (broken inputs), or Failed
- **RESTARTS**: Current restart count per node
- **QUEUE**: Pending messages in the node's input queue
- **NET TX/RX**: Cumulative cross-daemon network bytes sent/received via Zenoh

CPU values are per-core (can exceed 100% with multiple cores). Metrics come from daemons, so this works for distributed deployments.

**Scripting example:**

```bash
# JSON snapshot for CI/monitoring pipelines
dora top --once | jq '.[].cpu_usage'
```

#### `dora topic list`

List all topics (outputs) in a running dataflow.

```
dora topic list [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |
| `--format <FMT>` | `table` | Output format: `table\|json`. JSON output uses JSON Lines (one object per line) |

#### `dora topic echo`

Subscribe to topics and display messages in real-time.

```
dora topic echo [OPTIONS] [DATA...]
```

| Flag | Default | Description |
|------|---------|-------------|
| `-d <DATAFLOW>`, `--dataflow` | required | Dataflow UUID or name |
| `[DATA...]` | all outputs | Topics to echo (e.g., `node1/output`) |
| `--format <FMT>` | `table` | Output format: `table\|json`. JSON output uses JSON Lines (one object per decoded message); diagnostics go to stderr |

Requires `debug.enable_debug_inspection: true` in the descriptor.

#### `dora topic hz`

Measure topic publish frequency with a TUI dashboard.

```
dora topic hz [OPTIONS] [DATA...]
```

| Flag | Default | Description |
|------|---------|-------------|
| `-d <DATAFLOW>`, `--dataflow` | required | Dataflow UUID or name |
| `[DATA...]` | all outputs | Topics to measure |
| `--window <SECONDS>` | `10` | Sliding window (min: 1) |

**Requires an interactive terminal.** Displays: Avg (ms), Avg (Hz), Min (ms), Max (ms), Std (ms), plus a rate sparkline and histogram for the selected topic.

#### `dora topic info`

Show detailed metadata of a single topic.

```
dora topic info [OPTIONS] DATA
```

| Flag | Default | Description |
|------|---------|-------------|
| `-d <DATAFLOW>`, `--dataflow` | required | Dataflow UUID or name |
| `DATA` | required | Single topic (e.g., `camera/image`) |
| `--duration <SECONDS>` | `5` | Collection duration (min: 1) |

Subscribes to the topic for the specified duration and reports: type (Arrow schema), publisher, subscribers, message count, bandwidth.

#### `dora node`

Manage and inspect dataflow nodes.

##### `dora node list`

```
dora node list [OPTIONS]
```

Lists nodes in a running dataflow with their status, CPU, memory, and restart count.

**Columns:** NODE, STATUS, PID, CPU%, MEMORY (MB), RESTARTS, DATAFLOW

| Flag | Default | Description |
|------|---------|-------------|
| `-d <DATAFLOW>`, `--dataflow` | all dataflows | Dataflow UUID or name |
| `-f <FORMAT>`, `--format` | `table` | Output format: `table\|json`. JSON output uses JSON Lines (one object per line); all fields are formatted strings, and the `dataflow` field is omitted when `-d` is given |
| `-q`, `--quiet` | | Print only node IDs, one per line (conflicts with `--format`) |

##### `dora node info`

Show detailed information about a specific node including status, inputs, outputs, and metrics.

```
dora node info <NODE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID to inspect |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |
| `-f <FORMAT>`, `--format` | `table` | Output format: `table\|json`. JSON output is a single pretty-printed document |

##### `dora node restart`

Restart a single node within a running dataflow. The daemon stops the node process and respawns it.

```
dora node restart <NODE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID to restart |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |
| `--grace <DURATION>` | | Grace period before force-killing the node |

##### `dora node stop`

Stop a single node within a running dataflow without stopping the entire dataflow.

```
dora node stop <NODE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID to stop |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |
| `--grace <DURATION>` | | Grace period before force-killing the node |

#### `dora topic pub`

Publish JSON data to a topic in a running dataflow. Requires `enable_debug_inspection: true`.

```
dora topic pub <TOPIC> [DATA] [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<TOPIC>` | required | Topic to publish to (format: `node_id/output_id`) |
| `[DATA]` | | JSON data to publish (required unless `--file`) |
| `--file <PATH>` | | Read data from a JSON file instead of command line |
| `--count <N>` | `1` | Number of messages to publish |
| `-d <DATAFLOW>`, `--dataflow` | required | Dataflow UUID or name |

**Examples:**

```bash
# Publish a single value
dora topic pub -d my-app sensor/threshold '[42]'

# Publish from file, 10 times
dora topic pub -d my-app sensor/config --file config.json --count 10
```

#### `dora param`

Manage runtime parameters for nodes. Parameters are persisted in the coordinator store and optionally forwarded to running nodes.

##### `dora param list`

List all runtime parameters for a node.

```
dora param list <NODE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |
| `--format <FMT>` | `table` | Output format: `table\|json`. JSON output is a single pretty-printed document |

##### `dora param get`

Get a single runtime parameter value.

```
dora param get <NODE> <KEY> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID |
| `<KEY>` | required | Parameter key |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |

##### `dora param set`

Set a runtime parameter. The value is JSON. The parameter is stored in the coordinator and forwarded to the node if it is running.

```
dora param set <NODE> <KEY> <VALUE> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID |
| `<KEY>` | required | Parameter key (max 256 bytes) |
| `<VALUE>` | required | Parameter value as JSON (max 64KB serialized) |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |

**Examples:**

```bash
# Set a numeric parameter
dora param set -d my-app sensor threshold 42

# Set a string parameter
dora param set -d my-app camera resolution '"1080p"'

# Set a complex parameter
dora param set -d my-app detector config '{"confidence": 0.8, "nms": 0.5}'
```

##### `dora param delete`

Delete a runtime parameter.

```
dora param delete <NODE> <KEY> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NODE>` | required | Node ID |
| `<KEY>` | required | Parameter key |
| `-d <DATAFLOW>`, `--dataflow` | interactive | Dataflow UUID or name |

#### `dora doctor`

Diagnose environment, coordinator/daemon connectivity, and optionally validate a dataflow YAML.

```
dora doctor [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--dataflow <PATH>` | | Path to a dataflow YAML to validate |

Checks performed:
1. Coordinator reachability
2. Daemon connectivity
3. Active dataflow status
4. Dataflow YAML validation (if `--dataflow` provided)

**Examples:**

```bash
# Basic health check
dora doctor

# Check environment + validate a dataflow
dora doctor --dataflow dataflow.yml
```

#### `dora trace list`

List recent traces captured by the coordinator. The coordinator captures spans from `dora_coordinator` and `dora_core` crates in-memory (up to 4096 spans). No external tracing infrastructure required.

```
dora trace list [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Output columns:** TRACE ID (first 12 chars), ROOT SPAN, SPANS, STARTED, DURATION

**Example:**

```bash
dora trace list
```

```
TRACE ID      ROOT SPAN          SPANS  STARTED              DURATION
a1b2c3d4e5f6  spawn_dataflow     12     2026-03-01 10:30:05  1.234s
f8e7d6c5b4a3  build_dataflow     5      2026-03-01 10:29:58  0.500s
```

#### `dora trace view`

View spans for a specific trace as an indented tree. Supports prefix matching on trace IDs.

```
dora trace view <TRACE_ID> [OPTIONS]
```

| Argument/Flag | Default | Description |
|---------------|---------|-------------|
| `<TRACE_ID>` | required | Full trace ID or unique prefix |
| `--coordinator-addr <IP>` | `127.0.0.1` | Coordinator address |
| `--coordinator-port <PORT>` | `6013` | Coordinator port |

**Example:**

```bash
dora trace view a1b2c3d4
```

```
spawn_dataflow [INFO 1.234s] {build_id="abc", session_id="def"}
  build_dataflow [INFO 0.500s]
    download_node [DEBUG 0.200s] {url="..."}
  start_inner [INFO 0.734s]
    spawn_node [INFO 0.100s] {node_id="camera"}
    spawn_node [INFO 0.080s] {node_id="detector"}
```

Trace IDs are prefix-matched: if the prefix uniquely identifies a trace, it resolves automatically. If ambiguous, you'll be prompted to use a longer prefix.

---

### Setup Commands

#### `dora status` (alias: `dora check`)

Check system health and connectivity.

```
dora status [OPTIONS]
```

Reports coordinator connectivity, daemon status, and active dataflow count.

| Flag | Default | Description |
|------|---------|-------------|
| `-f <FORMAT>`, `--format` | `table` | Output format: `table\|json`. JSON output is a single pretty-printed document, printed even when checks fail (failure detail goes to stderr; exit code is non-zero) |
| `--dataflow <PATH>` | | Descriptor file to enable additional checks |

#### `dora new`

Generate a new project or node from templates.

```
dora new <NAME> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<NAME>` | required | Project or node name |
| `--kind <KIND>` | `dataflow` | `dataflow\|node` |
| `--lang <LANG>` | `rust` | `rust\|python\|c\|cxx` |

#### `dora expand`

Expand module references in a dataflow and print the resulting flat YAML. Useful for debugging module composition.

```
dora expand <PATH> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<PATH>` | required | Dataflow descriptor (or module file with `--module`) |
| `--module` | false | Validate a standalone module file instead of a full dataflow |

**Examples:**

```bash
# Expand a dataflow with modules
dora expand dataflow.yml

# Validate a module file
dora expand --module modules/navigation.module.yml
```

See the [Modules Guide](../concepts/modules.md) for full documentation on module composition.

#### `dora graph`

Visualize a dataflow as a graph.

```
dora graph <PATH> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<PATH>` | required | Dataflow descriptor path |
| `--mermaid` | false | Output Mermaid diagram text |
| `--open` | false | Open HTML in browser |

Without `--mermaid`, generates an interactive HTML file using mermaid.js. When outputs have type annotations, edge labels include the type name (e.g. `image [Image]`).

```bash
# Generate HTML
dora graph dataflow.yml --open

# Generate Mermaid for GitHub markdown
dora graph dataflow.yml --mermaid
```

#### `dora validate`

Validate a dataflow YAML file and check type annotations.

```
dora validate <PATH> [OPTIONS]
```

| Flag | Default | Description |
|------|---------|-------------|
| `<PATH>` | required | Dataflow descriptor path |
| `--strict-types` | false | Treat warnings as errors (non-zero exit code for CI) |

Checks:
1. **Key existence**: `output_types`/`input_types` keys exist in the corresponding `outputs`/`inputs` lists
2. **URN resolution**: All type URNs resolve in the standard or user-defined type library
3. **Edge compatibility**: Connected edges have compatible types (exact match, widening, or user-defined rules)
4. **Parameterized types**: Parameter mismatches (e.g. `AudioFrame[sample_type=f32]` vs `AudioFrame[sample_type=i16]`)
5. **Timer auto-typing**: Timer inputs are automatically typed as `std/core/v1/UInt64`
6. **Type inference**: When only upstream annotates a type, it is inferred on the downstream input
7. **Metadata patterns**: `output_metadata` keys and `pattern` shorthands are validated
8. **Schema compatibility**: Struct types are checked at the field level (missing/wrong fields)

User-defined types in a `types/` directory next to the dataflow are loaded automatically.

```bash
# Validate with warnings
dora validate dataflow.yml

# Strict mode for CI (exit 1 on warnings)
dora validate --strict-types dataflow.yml
```

See the [Type Annotations Guide](../concepts/types.md) for the full type library and usage details.

---

### Utility Commands

#### `dora completion`

Generate shell completion scripts.

```
dora completion [SHELL]
```

Shell is auto-detected if omitted. Supported: bash, zsh, fish, elvish, powershell.

```bash
# Bash
eval "$(dora completion bash)"
echo 'eval "$(dora completion bash)"' >> ~/.bashrc

# Zsh
eval "$(dora completion zsh)"
echo 'eval "$(dora completion zsh)"' >> ~/.zshrc

# Fish
dora completion fish > ~/.config/fish/completions/dora.fish
```

#### `dora system`

System management commands.

```
dora system status [OPTIONS]
```

Currently provides `status` as a subcommand (equivalent to `dora status`).

---

### Self-Management Commands

#### `dora self update`

Check for and install CLI updates.

```
dora self update [--check-only]
```

Downloads from GitHub releases (`dora-rs/dora`).

#### `dora self uninstall`

Remove the standalone CLI or show how to uninstall the Python package.

```
dora self uninstall [--force]
```

The standalone CLI prompts for confirmation in a terminal unless you pass `--force`.

For a Python installation, the command exits with an error and prints instructions even with `--force`. Use the original installer in the environment where you installed the CLI (`python -m pip uninstall dora-rs-cli` or `uv pip uninstall dora-rs-cli`). For a tool installation, use `uv tool uninstall dora-rs-cli` or `pipx uninstall dora-rs-cli`.

---

## Environment Variables

All environment variables serve as fallbacks. CLI flags always take precedence.

| Variable | Default | Commands | Description |
|----------|---------|----------|-------------|
| `DORA_COORDINATOR_ADDR` | `127.0.0.1` | All coordinator commands | Coordinator IP address |
| `DORA_COORDINATOR_PORT` | `6013` | All coordinator commands | Coordinator WebSocket port. **This is how you isolate concurrent dora instances on one machine** — commands act on whichever coordinator owns the port, so two checkouts sharing the default will `down`/`stop` each other's dataflows |
| `DORA_LOG_LEVEL` | `stdout` | `run`, `logs` | Default minimum log level |
| `DORA_LOG_FORMAT` | `pretty` | `run`, `logs` | Default output format |
| `DORA_LOG_FILTER` | | `run`, `logs` | Default per-node level overrides |
| `DORA_ALLOW_SHELL_NODES` | | `run`, `daemon` | Enable shell node execution (same as `--allow-shell-nodes`) |
| `DORA_RUNTIME_TYPE_CHECK` | | `run`, `start` | Runtime type checking: `warn` (log mismatches) or `error` (fail on mismatch). See [Type Annotations](../concepts/types.md#runtime-type-checking) |

```bash
# Set defaults for a development session
export DORA_COORDINATOR_ADDR=192.168.1.10
export DORA_LOG_LEVEL=info
export DORA_LOG_FORMAT=compact
```

---

## Architecture Guide

This section is for developers who want to understand the framework internals, extend it, or debug issues.

### Communication Stack

```
                    ┌─────────────────────────────────────┐
                    │           CLI (dora)                │
                    │   WebSocket (JSON request/reply)     │
                    └─────────────┬───────────────────────┘
                                  │
                    ┌─────────────▼───────────────────────┐
                    │        Coordinator                   │
                    │   WebSocket control + daemon mgmt    │
                    │   State: InMemoryStore | RedbStore   │
                    └──┬──────────────────────────────┬───┘
                       │                              │
          ┌────────────▼──────────┐     ┌─────────────▼──────────┐
          │     Daemon A          │     │     Daemon B           │
          │  (machine: robot)     │     │  (machine: gpu-server) │
          │                       │     │                        │
          │  ┌─────┐  ┌─────┐    │     │  ┌──────┐  ┌───────┐  │
          │  │Node1│  │Node2│    │     │  │Node3 │  │Node4  │  │
          │  └──┬──┘  └──┬──┘    │     │  └──┬───┘  └───┬───┘  │
          │     │tcp      │tcp    │     │     │tcp        │tcp   │
          │     └────┬────┘       │     │     └─────┬─────┘      │
          └──────────┼────────────┘     └───────────┼────────────┘
                     │                              │
                     └──────── Zenoh pub/sub ────────┘
                              (cross-machine)
```

Nodes talk to their daemon over TCP. Payloads of 4 KiB or more normally go directly between nodes over Zenoh shared memory, without passing through the daemon.

### Protocol Layers

| Layer | Transport | Format | Use |
|-------|-----------|--------|-----|
| CLI <-> Coordinator | WebSocket | JSON (ControlRequest/Reply) | Commands, log streaming |
| Coordinator <-> Daemon | WebSocket | JSON (DaemonCoordinatorEvent) | Node lifecycle, metrics |
| Daemon <-> Node | TCP (loopback) | postcard, length-prefixed | Control requests and events; outputs relayed through the daemon |
| Node <-> Node | Zenoh (shared memory for payloads >= 4 KiB) | Arrow IPC + metadata attachment | Direct data path, bypasses the daemon |
| Daemon <-> Daemon | Zenoh pub/sub | Arrow + metadata | Cross-machine data routing |

### Coordinator Internals

The coordinator is an event-driven async server:

```
Event Sources:
  - CLI WebSocket connections (ControlRequest)
  - Daemon WebSocket connections (DaemonEvent)
  - Heartbeat timer (3s interval)
  - External events (for embedding)

Event Loop:
  merge_all(cli_events, daemon_events, heartbeat, external)
    -> handle_event()
    -> update state
    -> persist to store (if redb)
    -> send replies
```

**Key types:**

```rust
// State
RunningDataflow { uuid, name, descriptor, daemons, node_metrics, ... }
RunningBuild    { build_id, errors, log_subscribers, pending_results, ... }
DaemonConnection { sender, pending_replies, last_heartbeat }

// Store trait
trait CoordinatorStore: Send + Sync {
    fn put_dataflow(&self, record: &DataflowRecord) -> Result<()>;
    fn get_dataflow(&self, uuid: &Uuid) -> Result<Option<DataflowRecord>>;
    fn list_dataflows(&self) -> Result<Vec<DataflowRecord>>;
    // ... daemon and build methods
}
```

**Store backends:**
- `memory` (default): In-memory, lost on restart.
- `redb`: Persistent to disk (`~/.dora/coordinator.redb`). Survives crashes. Requires `redb-backend` feature.

```bash
dora coordinator --store redb
dora coordinator --store redb:/custom/path.redb
```

### Daemon Internals

The daemon manages node processes on a single machine:

```
Per Node:
  1. Build (if build command specified)
  2. Spawn process with DORA_NODE_CONFIG env var
  3. Node connects to its per-node TCP listener and registers
  4. Route inputs/outputs between nodes
  5. Collect metrics (CPU, memory, I/O)
  6. Handle restart policy on exit
  7. Forward logs to coordinator

Communication:
  - Zenoh shared memory directly between nodes for payloads >= 4 KiB (zero-copy)
  - Zenoh (heap buffer) directly between nodes for smaller payloads
  - TCP between daemon and node for control messages and outputs relayed through the daemon
  - flume channels for internal event routing
```

**Metrics collection:**

```rust
struct NodeMetrics {
    pid: u32,
    cpu_usage: f32,      // per-core percentage
    memory_mb: f64,
    disk_read_mb_s: Option<f64>,
    disk_write_mb_s: Option<f64>,
    status: NodeStatus,  // Running | Restarting | Degraded | Failed
    restart_count: u32,
    pending_messages: u64,
}
```

### Message Types

All inter-component messages are defined in `libraries/message/`:

```rust
// Node identification
struct NodeId(String);      // [a-zA-Z0-9_.-], no leading `.`, not `dora`
struct DataId(String);      // same validation
type DataflowId = uuid::Uuid;

// Data metadata
struct Metadata {
    timestamp: uhlc::Timestamp,    // hybrid logical clock
    type_info: ArrowTypeInfo,      // Arrow schema
    parameters: MetadataParameters, // custom key-value pairs
}

// Node events (daemon -> node)
enum NodeEvent {
    Stop,
    Reload { operator_id },
    Input { id, metadata, data },
    InputClosed { id },
    InputRecovered { id },
    NodeRestarted { id },
    AllInputsClosed,
}
```

### Timestamping

Dora uses a **Unified Hybrid Logical Clock** (UHLC) for distributed causality. Every message carries a `uhlc::Timestamp` that preserves causal ordering across machines without synchronized clocks.

### Zero-Copy Shared Memory

For large messages (>= 4 KiB), nodes use Zenoh shared memory (SHM):

1. The sender allocates a buffer from its Zenoh SHM pool (if the pool is full, the payload is relayed through the daemon instead)
2. The sender writes the Arrow IPC payload into it and publishes it on Zenoh, with the metadata as an attachment
3. A receiver on the same machine gets a reference to the same SHM mapping
4. The receiver wraps it as an Arrow buffer and reads it directly (zero-copy)
5. The buffer is released when the receiver drops that Arrow buffer

This is the *direct path*: the daemon is not involved in the transfer and only receives an `OutputSent` notification. Outputs that cannot use it (for example one with a consumer that declares `queue_policy: backpressure`) are relayed through the daemon over TCP instead.

This achieves 10-17x lower latency than ROS2 for large payloads.

---

## Writing Nodes

### Rust Node

```rust
use dora_node_api::{DoraNode, Event, IntoArrow};
use dora_core::config::DataId;

fn main() -> eyre::Result<()> {
    let (mut node, mut events) = DoraNode::init_from_env()?;

    let output = DataId::from("result".to_owned());

    while let Some(event) = events.recv() {
        match event {
            Event::Input { id, metadata, data } => {
                // Process input data (Arrow array)
                let result: u64 = 42;
                node.send_output(
                    output.clone(),
                    metadata.parameters,
                    result.into_arrow(),
                )?;
            }
            Event::Stop(_) => break,
            Event::InputClosed { id } => {
                eprintln!("input {id} closed");
            }
            Event::InputRecovered { id } => {
                eprintln!("input {id} recovered");
            }
            _ => {}
        }
    }
    Ok(())
}
```

**Cargo.toml:**

```toml
[dependencies]
dora-node-api = { workspace = true }
eyre = "0.6"
```

### Python Node

```python
import pyarrow as pa
from dora import Node

node = Node()

for event in node:
    if event["type"] == "INPUT":
        # event["value"] is a PyArrow array
        values = event["value"].to_pylist()
        result = pa.array([sum(values)])
        node.send_output("result", result)
    elif event["type"] == "STOP":
        break
```

### C Node

```c
#include "node_api.h"

int main() {
    void *ctx = init_dora_context_from_env();
    // ... event loop using dora_next_event / dora_send_output
    free_dora_context(ctx);
    return 0;
}
```

### Node Logging

Nodes can emit structured logs:

**Rust:**

```rust
// Via tracing (recommended)
tracing::info!("processing frame {}", frame_id);

// Via node API
node.log_info("processing complete");
node.log_with_fields("info", "reading", None, Some(&fields));
```

**Python:**

```python
import logging
logging.info("processing frame %d", frame_id)

# Or via node API
node.log("info", "processing complete")
```

---

## Writing Operators

Operators run in-process inside a shared runtime, avoiding process spawn overhead.

### Rust Operator

```rust
use dora_operator_api::{register_operator, DoraOperator, DoraOutputSender, DoraStatus, Event};

#[register_operator]
#[derive(Default)]
pub struct MyOperator {
    counter: u32,
}

impl DoraOperator for MyOperator {
    fn on_event(
        &mut self,
        event: &Event,
        output_sender: &mut DoraOutputSender,
    ) -> Result<DoraStatus, String> {
        match event {
            Event::Input { id, data } => {
                self.counter += 1;
                output_sender.send(
                    "count".to_string(),
                    arrow::array::UInt32Array::from(vec![self.counter]),
                )?;
                Ok(DoraStatus::Continue)
            }
            Event::Stop => Ok(DoraStatus::Stop),
            _ => Ok(DoraStatus::Continue),
        }
    }
}
```

**Cargo.toml:**

```toml
[lib]
crate-type = ["cdylib"]

[dependencies]
dora-operator-api = { workspace = true }
arrow = "53"
```

### Python Operator

```yaml
nodes:
  - id: my-node
    operator:
      python: my_operator.py
      inputs:
        data: source/output
      outputs:
        - result
```

```python
# my_operator.py
class Operator:
    def __init__(self):
        self.counter = 0

    def on_event(self, event, send_output):
        if event["type"] == "INPUT":
            self.counter += 1
            send_output("result", pa.array([self.counter]))
```

---

## Distributed Deployments

### Setup

```bash
# Machine A (coordinator + daemon, listening on the LAN address so B and C can reach it)
dora up --interface 192.168.1.10

# Machine B (daemon only; runs the `robot` nodes — camera + actuator)
dora daemon --coordinator-addr 192.168.1.10 --machine-id robot

# Machine C (daemon only; runs the `gpu-server` node — inference)
dora daemon --coordinator-addr 192.168.1.10 --machine-id gpu-server
```

### Dataflow with Machine Assignment

```yaml
nodes:
  - id: camera
    deploy:
      machine: robot
    path: ./camera-driver
    outputs:
      - frames

  - id: inference
    deploy:
      machine: gpu-server
    path: ./ml-model
    inputs:
      frames: camera/frames
    outputs:
      - predictions

  - id: actuator
    deploy:
      machine: robot
    path: ./actuator-driver
    inputs:
      commands: inference/predictions
```

### Build and Start

```bash
# Point the CLI at the coordinator (otherwise it connects to 127.0.0.1 and
# fails once the coordinator is bound to the LAN address with --interface)
export DORA_COORDINATOR_ADDR=192.168.1.10

# From any machine with coordinator access
dora build dataflow.yml       # distributed build on target machines
dora start dataflow.yml --name my-robot --attach
```

### Monitor

```bash
# Resource usage across all machines
dora top

# Logs from any node regardless of machine
dora logs my-robot --node inference --follow

# List all dataflows
dora list
```

### Coordinator Persistence

For production, use the redb store backend so the coordinator survives restarts:

```bash
dora coordinator --store redb
```

State is persisted to `~/.dora/coordinator.redb`. On restart, stale dataflows are marked as failed and the coordinator resumes normal operation.

> For managed cluster deployments (cluster.yml, SSH-based lifecycle, label scheduling, systemd services, rolling upgrades), see the [Distributed Deployment Guide](distributed.md).

---

## Troubleshooting

> For a comprehensive debugging guide covering record/replay workflows, topic inspection, resource monitoring, and end-to-end debugging scenarios, see [Debugging and Observability Guide](debugging.md).

### Common Issues

**"Could not connect to dora-coordinator"**
- Run `dora up` first, or check `DORA_COORDINATOR_ADDR`/`DORA_COORDINATOR_PORT`
- Verify with `dora status`

**"enable_debug_inspection not enabled"**
- Use `--debug` flag: `dora start dataflow.yml --debug` or `dora run dataflow.yml --debug`
- Or add to your dataflow YAML:
  ```yaml
  debug:
    enable_debug_inspection: true
  ```
- Required for `topic echo`, `topic hz`, `topic info`

**"`dora top` requires an interactive terminal"**
- These TUI commands need a real terminal (not piped output)
- Same applies to `topic hz`

**Node not receiving inputs**
- Check that output names match: `source_node/output_id`
- Verify the source node lists the output in its `outputs:` array
- Check `dora topic list` for available topics

**Logs not appearing**
- Check `--log-level` setting (default `stdout` shows everything)
- Check `min_log_level` in YAML (filters at source)
- For distributed: verify coordinator/daemon connectivity

**Build fails with git source**
- Verify `git:` URL is accessible
- Check that `branch`, `tag`, or `rev` exists
- Build command runs from the git repo root, not the dataflow directory

### Debug Workflow

```bash
# 1. Full environment diagnosis
dora doctor --dataflow dataflow.yml

# 2. Start with verbose logging and debug topics
dora run dataflow.yml --log-level trace --debug

# 3. Inspect a specific node
dora node info -d my-dataflow problem-node

# 4. Monitor specific node logs
dora logs my-dataflow --node problem-node --follow --level debug

# 5. Check resource usage
dora top

# 6. Inspect topic data
dora topic echo -d my-dataflow problem-node/output

# 7. Publish test data to a topic
dora topic pub -d my-dataflow problem-node/input '[1, 2, 3]'

# 8. Measure frequencies
dora topic hz -d my-dataflow --window 5

# 9. View/modify runtime parameters
dora param list -d my-dataflow problem-node
dora param set -d my-dataflow problem-node threshold 42

# 10. Restart a misbehaving node without stopping the dataflow
dora node restart -d my-dataflow problem-node

# 11. View coordinator traces (no external infra needed)
dora trace list
dora trace view <trace-id-prefix>

# 12. Visualize dataflow graph
dora graph dataflow.yml --open
```

### Log File Locations

```
out/
  <dataflow-uuid>/
    log_<node-id>.jsonl          # current log
    log_<node-id>.1.jsonl        # rotated (previous)
    log_<node-id>.2.jsonl        # rotated (older)
```

Read directly with:

```bash
dora logs --local --all-nodes
dora logs --local <node-name> --tail 50
```
