# Distributed Deployment Guide

Dora supports deploying dataflows across multiple machines for multi-robot fleets, edge AI pipelines, and distributed robotics systems. This guide covers cluster management, node scheduling, binary distribution, auto-recovery, and operational best practices. For the network between the machines — how the daemons find each other on a LAN, on a VPN mesh, or across NAT with zenoh routers — start with the [Multi-machine Guide](multi-machine.md).

## Table of Contents

- [Overview](#overview)
- [Quick Start](#quick-start)
- [Features at a Glance](#features-at-a-glance)
- [Cluster Configuration Reference](#cluster-configuration-reference)
- [Cross-Machine Node Communication](#cross-machine-node-communication)
- [Custom Zenoh Configuration](#custom-zenoh-configuration)
- [Cluster Commands Reference](#cluster-commands-reference)
  - [dora cluster up](#dora-cluster-up)
  - [dora cluster status](#dora-cluster-status)
  - [dora cluster down](#dora-cluster-down)
  - [dora cluster install](#dora-cluster-install)
  - [dora cluster uninstall](#dora-cluster-uninstall)
  - [dora cluster upgrade](#dora-cluster-upgrade)
  - [dora cluster restart](#dora-cluster-restart)
- [Node Scheduling](#node-scheduling)
  - [Machine-based scheduling](#machine-based-scheduling)
  - [Label-based scheduling](#label-based-scheduling)
  - [How resolve_daemon() works internally](#how-resolve_daemon-works-internally)
- [Binary Distribution](#binary-distribution)
- [systemd Service Management](#systemd-service-management)
- [Auto-Recovery](#auto-recovery)
- [Rolling Upgrade](#rolling-upgrade)
- [Use Cases](#use-cases)
- [Operations Runbook](#operations-runbook)
- [Deployment YAML Reference](#deployment-yaml-reference)
- [Best Practices](#best-practices)

---

## Overview

Dora's distributed architecture has three tiers:

```
CLI  -->  Coordinator  -->  Daemon(s)  -->  Nodes / Operators
              (one)          (per machine)     (user code)
```

- **CLI** sends control commands (build, start, stop) to the coordinator.
- **Coordinator** orchestrates daemons, resolves node placement, and manages dataflow lifecycle.
- **Daemons** run on each machine, spawning and supervising node processes.
- **Nodes** communicate via shared memory (same machine) or Zenoh pub-sub (cross-machine).

There are two paths to distributed deployment:

**Ad-hoc** -- manually start `dora daemon` on each machine, then use the coordinator for control. Good for development and testing. See [Distributed Deployments in the CLI reference](cli.md#distributed-deployments).

**Managed (cluster.yml)** -- define your cluster topology in a YAML file, then use `dora cluster` commands for SSH-based lifecycle management. This guide focuses on the managed path.

---

## Quick Start

1. Create a `cluster.yml`:

```yaml
coordinator:
  addr: 10.0.0.1
machines:
  - id: robot
    host: 10.0.0.2
    user: ubuntu
  - id: gpu-server
    host: 10.0.0.3
    user: ubuntu
```

2. Bring up the cluster:

```bash
dora cluster up cluster.yml
```

3. Start a dataflow:

```bash
dora start dataflow.yml --name my-app --attach
```

4. Check cluster health:

```bash
dora cluster status
```

5. Tear down:

```bash
dora cluster down
```

---

## Features at a Glance

| Feature | Command / Config | Description |
|---------|-----------------|-------------|
| Cluster lifecycle | `dora cluster up/status/down` | SSH-based daemon management from a single machine |
| Label scheduling | `deploy.labels` | Route nodes to daemons by key-value labels |
| Binary distribution | `deploy.distribute` | Build steps run on the target machine |
| systemd services | `dora cluster install/uninstall` | Persistent daemon services that survive reboots |
| Auto-recovery | Automatic | Re-spawn nodes when a daemon reconnects |
| Rolling upgrade | `dora cluster upgrade` | SCP binary + restart per-machine sequentially |
| Dataflow restart | `dora cluster restart` | Restart a running dataflow by name or UUID |

---

## Cluster Configuration Reference

A `cluster.yml` file defines the coordinator address and the set of machines in the cluster.

### Full Schema

```yaml
coordinator:
  addr: 10.0.0.1            # IP address the coordinator binds to (required)
  port: 6013                 # WebSocket port (default: 6013)

zenoh_peer: tcp/10.0.0.1:5456  # Shared inter-daemon Zenoh rendezvous (optional;
                               # mutually exclusive with the mesh below)

machines:
  - id: edge-01              # Unique machine identifier (required)
    host: 10.0.0.2           # SSH-reachable hostname or IP (required)
    user: ubuntu              # SSH user (optional, defaults to current user)
    port: 2222                # SSH port (optional, defaults to 22)
    daemon_port: 53291        # Daemon local-listen port (optional, defaults to 53291)
    zenoh_addr: 10.0.0.2      # Address peers dial (optional, defaults to `host`)
    zenoh_port: 5456          # Zenoh listen port (optional, defaults to 5456)
    labels:                   # Key-value labels for scheduling (optional)
      gpu: "true"
      arch: arm64

  - id: edge-02
    host: 10.0.0.3
    labels:
      arch: arm64
```

### Fields

**top-level**

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `coordinator` | object | (required) | Coordinator address + port (see below) |
| `zenoh_peer` | string | none | Shared Zenoh peer endpoint that all daemons use as a rendezvous for cross-daemon discovery (e.g., `tcp/192.168.1.1:5456`). `dora cluster up` passes it to every daemon via `dora daemon --zenoh-peer <ep>`. The first daemon to bind serves as the gossip hub; the rest fall through to connect-only. **Set this when your network lacks multicast** (dev containers, hardened deployments, many CI runners) — otherwise daemons can't find each other and cross-daemon dataflows hang. |
| `machines` | array | (required) | Machine list (see below) |

> **Every daemon must be dialable by every other daemon.** Zenoh advertises the
> address a daemon binds, and remote daemons dial exactly that; since zenoh 1.9
> peers do not relay for each other, a pair that cannot form a direct link has no
> fallback and silently exchanges nothing.
>
> **The coordinator wires this automatically.** Each daemon derives the address
> its peers should dial from `--coordinator-addr` (the local address that routes
> toward the coordinator — the LAN address on a LAN, the tunnel address on a mesh
> VPN), sends it along with its registration, and receives in return the
> endpoints of the daemons that registered before it. (It confirms the endpoint
> once its listener is verified, and withdraws it if the bind failed, so a dead
> endpoint is not handed out for long.) Each daemon
> dialing the ones that preceded it builds the full clique, so a deployment where
> every daemon can reach the coordinator needs no zenoh configuration at all —
> not even on a network without multicast.
>
> A loopback listener (which is what a coordinator on `127.0.0.1` yields) is
> handed only to daemons that also reached the coordinator over loopback — that
> is, daemons on the coordinator's own machine — because handing `127.0.0.1` to
> another machine would point it at its own loopback. So two daemons on one
> machine link through the coordinator too, without multicast. But a coordinator
> meant to serve remote daemons must bind a routable address —
> `dora up --interface <IP>`, or `dora cluster up`, which does it for you.
>
> Daemons may start in any order and all at once: each advertises its endpoint
> in its own registration, and the coordinator processes registrations serially,
> so the one that registers second is always handed the first one's address.
>
> Three residual gaps, all covered by multicast where it is available, which is
> why it stays on by default:
>
> * The registry lives in the coordinator's memory, so a coordinator restart
>   empties it until the daemons re-register (which they do automatically,
>   re-advertising as they go). A *new* daemon registering during that gap can
>   be handed an incomplete list. Existing daemons are unaffected — their zenoh
>   links do not run through the coordinator and survive its restart.
> * A daemon is handed endpoints once, at registration. If one of them is stale,
>   that daemon has no way to recover: zenoh reads `connect/endpoints` at session
>   open and never again. The advertising daemon withdraws a listener that failed
>   to bind, which bounds the exposure for daemons registering *later*, but not
>   for one that already has it.
> * Discovery is one-directional by construction — only the joiner dials. Where
>   a firewall permits connections in one direction only, the explicit
>   `--zenoh-connect` mesh could still form the link from the reachable side,
>   because both ends dial; this cannot. Name the endpoints explicitly for such
>   a topology.
>
> The flags below remain for the cases the automatic path cannot cover: a
> multi-homed host that would advertise the wrong interface (`--zenoh-listen`), a
> deployment that must be wired before the coordinator is reachable, or a
> topology with your own routers (`--zenoh-config-overlay`).
>
> When every machine has a dialable address, `dora cluster up` wires the daemons
> into an explicit mesh: each one gets
> `--zenoh-listen <its addr>:<its port> --zenoh-connect <every other machine>`.
> That needs no multicast and no gossip, which is what makes it the right shape
> for a mesh VPN — a tailnet carries no multicast. The addresses come from `host`
> when it is an IP, so the common case needs no extra configuration.
>
> If any machine has no dialable address (a hostname in `host` and no
> `zenoh_addr`), `dora cluster up` warns and derives **nothing**, leaving the
> whole cluster on the old discovery path. A partial mesh would be worse than
> none: explicit connect endpoints turn multicast scouting off for the daemons
> that have them, so the unmeshed remainder is left with no way to be found.
>
> `zenoh_peer` selects the older rendezvous shape instead — one shared endpoint
> every daemon binds and dials, with the daemon-to-daemon links left to gossip.
> Setting it *and* per-machine addresses is rejected rather than silently
> resolved.
>
> Running daemons by hand, the same applies via `dora daemon --zenoh-listen
> <IP>[:<PORT>]` and `--zenoh-connect <endpoint>,...`. Naming a port is what lets
> peers dial a daemon before it has announced anything; without one the OS picks
> the port and peers can only learn it by discovery. `--zenoh-listen` must be a
> concrete address — a wildcard (`0.0.0.0`) is rejected because zenoh would bind
> every interface but advertise a concrete one — and an address given explicitly
> must bind, or the daemon exits rather than starting without a listener.

**coordinator**

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `addr` | IP address | (required) | Address the coordinator binds to |
| `port` | u16 | `6013` | WebSocket port |

**machines[]**

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `id` | string | (required) | Unique machine identifier, used in `deploy.machine` |
| `host` | string | (required) | SSH-reachable hostname or IP address |
| `user` | string | current user | SSH username |
| `port` | u16 | `22` | SSH port. Set when sshd listens on a non-standard port (e.g., containerized or hardened deployments). Applied to both `ssh` (`-p`) and `scp` (`-P`). |
| `daemon_port` | u16 | `53291` | Daemon local-listen port (passed to `dora daemon --local-listen-port`). Set when running multiple `dora daemon` instances on the same host so each daemon binds a unique port. See [`examples/multiple-daemons/`](../examples/multiple-daemons/). |
| `zenoh_addr` | IP address | `host` | Address the *other daemons* dial to reach this machine. Defaults to `host` when that is an IP, which is the common case: on a mesh VPN the tunnel address is both how you SSH in and how peers dial. Set it when the two differ — an SSH-only jump address, a hostname rather than an IP, or a multi-homed machine whose SSH interface is not the one other daemons can reach. Must be an address, not a hostname: only the remote machine could resolve a name, and the daemon has to *bind* it. |
| `zenoh_port` | u16 | `5456` | Port this machine's Zenoh listener binds. Per-machine like `daemon_port`, so two daemons on one host stay expressible. |
| `labels` | map | empty | Key-value pairs for label-based scheduling |

### Validation Rules

- At least one machine must be defined.
- Machine IDs must be non-empty and unique.
- Machine hosts must be non-empty.
- `zenoh_addr` must be an IP address; `zenoh_port` and `daemon_port` must not be 0.
- `zenoh_peer` and per-machine zenoh addresses are mutually exclusive.
- Unknown fields are rejected (`deny_unknown_fields`).

### Example: 3-Machine GPU Cluster

```yaml
coordinator:
  addr: 192.168.1.1

machines:
  - id: coordinator-host
    host: 192.168.1.1
    labels:
      role: control

  - id: gpu-a100
    host: 192.168.1.10
    user: ml
    labels:
      gpu: a100
      arch: x86_64

  - id: jetson-01
    host: 192.168.1.20
    user: nvidia
    labels:
      gpu: jetson
      arch: arm64
```

---

## Cross-Machine Node Communication

Once the daemons can reach each other, the nodes do too. A node whose output is
consumed on another machine listens on an address that machine can dial, the
daemons trade those endpoints before spawning anything, and the consumer dials
the producer directly. The daemon is then out of the data path entirely:
producer node → consumer node, one Zenoh hop, instead of node → daemon → daemon
→ node.

The switch is proven, not assumed. The producer keeps every output on the
lossless daemon path until the consumer's startup ack comes back over the
direct link, so an edge that fails to wire up degrades to the old path rather
than losing messages. Edges that stay on the daemon path:

- a **dynamic** consumer on another machine — it joins at an arbitrary time, so
  no endpoint can be planned for it;
- a producer with **no dialable address** — a daemon bound to loopback has
  nothing a remote consumer could dial;
- an endpoint exchange that **timed out** (default 1.5s; set
  `DORA_ZENOH_ENDPOINT_EXCHANGE_TIMEOUT_MS` to allow longer, or `0` to keep
  every cross-machine edge on the daemon path);
- a remote consumer that declares **`input_timeout`**. Its deadline is refreshed
  only when the consumer's own daemon sees the message, and a direct
  cross-machine send bypasses that daemon entirely — so the deadline would never
  fire and `input_timeout` (plus the circuit breaker built on it) would silently
  stop working on exactly the edges most likely to need it. The direct path is
  not worth losing a liveness guarantee the descriptor asked for. Remove
  `input_timeout` from that input if you would rather have the fast path.

Node processes therefore accept connections on the cluster network wherever a
dataflow spans machines. That is intended to sit inside a tailnet or behind
ACLs; where it must be hardened further, Zenoh's TLS and authentication
settings can be layered on with the config overlay below.

## Custom Zenoh Configuration

Two ways to change the Zenoh configuration dora computes, for the daemon and
every node it spawns:

| | `--zenoh-config-overlay <PATH>` / `DORA_ZENOH_CONFIG_OVERLAY` | `ZENOH_CONFIG` |
|---|---|---|
| Effect | Layers a JSON5 file **onto** dora's config | Builds the session **entirely** from the file |
| `connect.endpoints` / `listen.endpoints` | Added to dora's | Replace dora's |
| Other keys | Replace dora's value for that key | — |
| Per-node links | Kept | **Discarded** |

Prefer the overlay. Because `ZENOH_CONFIG` discards the per-node connect/listen
plan, a router named there ends up relaying same-machine traffic too — off the
host and back, if the router runs elsewhere — and the direct zero-copy path is
lost. Setting both is an error.

```json5
// routers.json5 — also reach these routers, keep everything dora planned
{
  connect: { endpoints: ["tcp/10.0.0.1:7447"] },
}
```

```bash
dora daemon --machine-id edge-01 --coordinator-addr 10.0.0.1   --zenoh-config-overlay routers.json5
```

### Zenoh Transport Timeouts

By default, dora bounds the Zenoh unicast transport open timeout (`transport/unicast/open_timeout`) of nodes to **1000 ms** (1 s) to prevent slow teardown hangs when peers are unreachable. On high-latency WAN links (for example, behind ~200 ms RTT where TCP handshake and Zenoh session initiation require roughly 3 round-trips), 1 s leaves little headroom under packet loss.

Daemons use **3000 ms** (3 s). In zenoh 1.10, a dial whose deadline fires just as its handshake completes leaves a link that sends but never receives. Nothing repairs it, so traffic from the other daemon is lost for good ([#4610](https://github.com/dora-rs/dora/issues/4610)). The longer deadline keeps that well clear of how long a handshake takes, even on a loaded host. It has a cost on multi-homed hosts: when daemons find each other by multicast scouting, zenoh dials each locator a peer advertises in turn, and a locator that silently drops packets (a VPN interface, a firewalled NIC, a filtered IPv6 address) holds up linking that peer for the full deadline. If that delays a dataflow started right after `dora up`, lower the deadline, or better, restrict what each daemon advertises with `--zenoh-listen`. Nodes can hit the same zenoh behavior, but they keep 1 s because their teardown has a 3 s deadline and a node that misses it is force-killed.

Operators can raise this timeout without writing a JSON5 overlay file by setting:

```bash
DORA_ZENOH_OPEN_TIMEOUT_MS=3000
```

The value must be a positive whole number of milliseconds. `0` or a value that does not parse is ignored with a warning, and the default applies.

Or by specifying `transport.unicast.open_timeout` in a `--zenoh-config-overlay` JSON5 file.

Either setting replaces **both** defaults: it applies to daemons and nodes alike, and a daemon passes both the variable and its overlay on to the nodes it spawns. A value below 3000 therefore shortens the daemons' deadline too, and brings back the risk above.

## Cluster Commands Reference

All `dora cluster` commands operate on a `cluster.yml` file and use SSH to manage remote machines.

SSH options used: `BatchMode=yes`, `ConnectTimeout=10`, `StrictHostKeyChecking=accept-new`.

### dora cluster up

Bring up a multi-machine cluster from a cluster.yml file. Starts the coordinator locally, then SSH-es into each machine to start a daemon.

```
dora cluster up <PATH>
```

**Arguments:**

| Argument | Description |
|----------|-------------|
| `PATH` | Path to the cluster configuration file |

**Behavior:**

1. Loads and validates the cluster config.
2. Starts the coordinator locally on `addr:port`.
3. For each machine, SSH-es in and runs `nohup dora daemon --machine-id <id> --coordinator-addr <addr> --coordinator-port <port> [--labels k1=v1,k2=v2] --quiet`.
4. Polls until all expected daemons register with the coordinator (30s timeout).

**Example:**

```bash
$ dora cluster up cluster.yml
started dora coordinator on 0.0.0.0 (reachable from other machines)
Starting daemon on robot (ubuntu@10.0.0.2)
Starting daemon on gpu-server (ubuntu@10.0.0.3)
Waiting for 2 daemon(s) to connect...
All 2 daemons connected.
```

### dora cluster status

Show the current status of the cluster. Displays connected daemons and active dataflow count.

```
dora cluster status [--coordinator-addr ADDR] [--coordinator-port PORT]
```

**Flags:**

| Flag | Default | Description |
|------|---------|-------------|
| `--coordinator-addr` | `localhost` | Coordinator hostname or IP |
| `--coordinator-port` | `6013` | Coordinator WebSocket port |

**Example:**

```bash
$ dora cluster status
DAEMON ID      LAST HEARTBEAT
robot          2s ago
gpu-server     1s ago

Active dataflows: 1
```

### dora cluster down

Tear down the cluster (coordinator and all daemons).

```
dora cluster down [--coordinator-addr ADDR] [--coordinator-port PORT]
```

Terminates all daemons and the coordinator process.

### dora cluster install

Install `dora-daemon` as a systemd service on each machine. SSH-es into each machine, writes a systemd unit file, and enables the service.

```
dora cluster install <PATH>
```

**Arguments:**

| Argument | Description |
|----------|-------------|
| `PATH` | Path to the cluster configuration file |

**Behavior:**

For each machine, creates and enables a systemd service named `dora-daemon-<id>`. The unit file:

```ini
[Unit]
Description=Dora Daemon (<id>)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=dora daemon --machine-id <id> --coordinator-addr <addr> --coordinator-port <port> --labels k1=v1,k2=v2 --quiet
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

**Example:**

```bash
$ dora cluster install cluster.yml
Installing dora-daemon-robot on ubuntu@10.0.0.2... OK
Installing dora-daemon-gpu-server on ubuntu@10.0.0.3... OK
2/2 succeeded.
```

### dora cluster uninstall

Uninstall dora-daemon systemd services from each machine. Stops, disables, and removes the systemd unit.

```
dora cluster uninstall <PATH>
```

**Behavior:**

For each machine, runs:

```bash
sudo systemctl stop dora-daemon-<id>
sudo systemctl disable dora-daemon-<id>
sudo rm -f /etc/systemd/system/dora-daemon-<id>.service
sudo systemctl daemon-reload
```

### dora cluster upgrade

Rolling upgrade: SCP the local `dora` binary to each machine and restart daemons. Processes machines sequentially to maintain availability.

```
dora cluster upgrade <PATH>
```

**Behavior:**

For each machine sequentially:

1. SCP the local `dora` binary to a staging file (`~/.dora-upgrade-<id>`) on the target machine.
2. Install it as `/usr/local/bin/dora` with `sudo install`, then delete the staging file.
3. Restart the systemd service via `sudo systemctl restart dora-daemon-<id>`.
4. Poll the coordinator until the daemon reconnects (30s timeout, 500ms intervals).

Nodes on other machines continue running while each machine is being upgraded.

**Example:**

```bash
$ dora cluster upgrade cluster.yml
Upgrading robot (ubuntu@10.0.0.2)...
  OK: robot upgraded and reconnected
Upgrading gpu-server (ubuntu@10.0.0.3)...
  OK: gpu-server upgraded and reconnected
All 2 machine(s) upgraded
```

### dora cluster restart

Restart a running dataflow by name. Stops the dataflow and immediately re-starts it using the stored descriptor.

```
dora cluster restart <PATH> <NAME>
```

**Arguments:**

| Argument | Description |
|----------|-------------|
| `PATH` | Path to the cluster configuration file |
| `NAME` | Name of the dataflow to restart (must match the `--name` passed to `dora start`; UUID lookup is not supported by this subcommand). |

**Example:**

```bash
$ dora cluster restart cluster.yml my-app
Restarting dataflow `my-app`
dataflow restarted: a1b2c3d4-... -> e5f6a7b8-...
```

---

## Node Scheduling

When the coordinator receives a dataflow, it decides which daemon runs each node based on the `deploy` section in the dataflow YAML. Resolution priority: **machine > labels > unnamed**.

### Machine-based scheduling

Assign a node to a specific machine by its `id` from `cluster.yml`:

```yaml
nodes:
  - id: camera
    deploy:
      machine: robot
    path: ./camera-driver
    outputs:
      - frames
```

The coordinator looks up the daemon whose `machine-id` matches. If no matching daemon is connected, the deployment fails with: `no matching daemon for machine id "robot"`.

### Label-based scheduling

Assign a node by requiring specific labels on the target daemon:

```yaml
nodes:
  - id: inference
    deploy:
      labels:
        gpu: "true"
    path: ./ml-model
    inputs:
      frames: camera/frames
    outputs:
      - predictions
```

The coordinator finds the first connected daemon whose labels are a **superset** of the required labels. All required key-value pairs must match exactly. If no daemon satisfies the requirements, deployment fails with: `no daemon matches labels {"gpu": "true"}`.

### Unassigned nodes

Nodes without an `deploy` section (or with an empty one) are assigned to the first unnamed daemon -- one that connected without a `--machine-id` flag.

### How resolve_daemon() works internally

The coordinator resolves node placement in `coordinator/run/mod.rs`:

```
resolve_daemon(connections, deploy) -> DaemonId
  1. If deploy.machine is Some(id):
       -> look up daemon by machine-id
  2. Else if deploy.labels is non-empty:
       -> find first daemon where all required labels match
  3. Else:
       -> pick first unnamed daemon
```

The label matching function iterates over all connected daemons and checks that every required key-value pair exists in the daemon's label set (`conn.labels.get(k) == Some(v)`). This is a superset check: a daemon with `{gpu: "true", arch: "arm64", role: "edge"}` satisfies the requirement `{gpu: "true"}`.

---

## Binary Distribution

Configured build steps run on the target machine. Prebuilt binaries must already exist there. The values `scp` and `http` are accepted for compatibility and use the same behavior as `local`.

---

## systemd Service Management

For production deployments, install daemons as systemd services so they survive reboots and auto-restart on failure.

### Install

```bash
dora cluster install cluster.yml
```

Creates a systemd unit file on each machine (see [dora cluster install](#dora-cluster-install) for the full unit template). Key properties:

- **Restart=on-failure** with **RestartSec=5**: daemon auto-restarts if it crashes.
- **After=network-online.target**: waits for network before starting.
- **WantedBy=multi-user.target**: starts on boot.

### Uninstall

```bash
dora cluster uninstall cluster.yml
```

Stops, disables, and removes the unit file from each machine, then reloads the systemd daemon.

### Verifying service status

After install, check services directly:

```bash
ssh ubuntu@10.0.0.2 sudo systemctl status dora-daemon-robot
```

---

## Auto-Recovery

When a daemon disconnects and reconnects (e.g., after a network blip, machine reboot, or service restart), the coordinator automatically re-spawns any missing dataflows on that daemon.

### How it works

1. Daemon reconnects and sends a `StatusReport` listing its currently running dataflows.
2. Coordinator compares the report against its expected state (dataflows that should have nodes on this daemon).
3. For each running dataflow with nodes assigned to this daemon that the daemon did not report, the coordinator sends a `SpawnDataflowNodes` command to re-spawn the missing nodes.

### 30-second backoff

To prevent crash loops (e.g., a node that immediately crashes on spawn), recovery uses a per-daemon, per-dataflow backoff:

- After a recovery attempt, the coordinator records the timestamp.
- Subsequent recovery for the same daemon/dataflow pair is skipped until 30 seconds have elapsed.
- The backoff clears when the daemon reports the dataflow as running again.

This means a node that crashes immediately will only be re-spawned once every 30 seconds, not in a tight loop.

### Limitations

- Auto-recovery only applies to dataflows started via `dora start` (coordinator-managed). Local `dora run` dataflows are not tracked by the coordinator.
- Recovery re-spawns all nodes assigned to the reconnecting daemon, not individual nodes. For per-node restart on crash, use [restart policies](fault-tolerance.md#restart-policies).

---

## Rolling Upgrade

Upgrade the `dora` binary on all cluster machines with zero downtime using sequential per-machine upgrades.

### Process

```bash
dora cluster upgrade cluster.yml
```

For each machine, sequentially:

1. **SCP** the local `dora` binary to `/usr/local/bin/dora` on the target.
2. **Restart** the systemd service (`systemctl restart dora-daemon-<id>`).
3. **Poll** the coordinator until the daemon reconnects (30s timeout).

Because machines are upgraded one at a time, nodes on other machines continue running. After the daemon reconnects, auto-recovery re-spawns any dataflow nodes that were running on that machine.

### Prerequisites

- Daemons must be installed as systemd services (`dora cluster install`).
- The local `dora` binary must be compatible with the cluster's coordinator version.
- SSH access with `sudo` permissions on all target machines.

---

## Use Cases

### 1. Edge AI Pipeline (Robot + GPU Server)

A camera node runs on the robot, sends frames to a GPU server for inference, and results flow back to an actuator on the robot.

**cluster.yml:**

```yaml
coordinator:
  addr: 192.168.1.1

machines:
  - id: robot
    host: 192.168.1.10
    user: ubuntu
    labels:
      role: edge
  - id: gpu-server
    host: 192.168.1.20
    user: ml
    labels:
      gpu: "true"
```

**dataflow.yml:**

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
      labels:
        gpu: "true"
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

### 2. Multi-Robot Fleet

A central coordinator manages N robots with heterogeneous hardware. Label scheduling routes nodes to the right machines without hardcoding machine IDs.

**cluster.yml:**

```yaml
coordinator:
  addr: 10.0.0.1

machines:
  - id: bot-01
    host: 10.0.0.11
    user: robot
    labels:
      fleet: warehouse
      lidar: "true"

  - id: bot-02
    host: 10.0.0.12
    user: robot
    labels:
      fleet: warehouse
      camera: rgbd

  - id: bot-03
    host: 10.0.0.13
    user: robot
    labels:
      fleet: warehouse
      lidar: "true"
      camera: rgbd
```

**dataflow.yml:**

```yaml
nodes:
  - id: lidar-driver
    deploy:
      labels:
        lidar: "true"
    path: ./lidar-driver
    outputs:
      - scans

  - id: camera-driver
    deploy:
      labels:
        camera: rgbd
    path: ./camera-driver
    outputs:
      - frames
```

With this configuration, `lidar-driver` runs on bot-01 or bot-03, and `camera-driver` runs on bot-02 or bot-03.

### 3. CI/CD Pipeline for Robotics

Automate cluster management in CI:

```bash
# Setup
dora cluster install cluster.yml

# Deploy new version
dora cluster upgrade cluster.yml

# Run integration tests
dora start test-dataflow.yml --name integration-test --attach

# Monitor
dora cluster status
dora top

# Cleanup
dora stop integration-test
```

### 4. Development to Production

| Stage | Approach | Command |
|-------|----------|---------|
| **Local dev** | Single-process, no coordinator | `dora run dataflow.yml` |
| **Staging** | Ad-hoc daemons, manual setup | `dora up` + `dora daemon` on each machine |
| **Production** | Managed cluster, systemd services | `dora cluster install cluster.yml` |

---

## Operations Runbook

### Initial Setup Checklist

1. **SSH keys**: Distribute SSH keys so the CLI machine can reach all cluster machines without a password (`BatchMode=yes`).
2. **Dora binary**: Install the `dora` binary on all machines (same version).
3. **Network**: Ensure coordinator port (default 6013) is reachable from all machines. Ensure Zenoh ports are open between daemons for cross-machine node communication.
4. **cluster.yml**: Create the cluster configuration with correct IPs, users, and labels.

### Day-to-Day Operations

```bash
# Start a dataflow
dora start dataflow.yml --name my-app --attach

# List running dataflows
dora list

# Monitor resource usage
dora top

# View node logs
dora logs my-app --node <node-id> --follow

# Stop a dataflow
dora stop my-app

# Check cluster health
dora cluster status
```

### Upgrading

1. Build or download the new `dora` binary locally.
2. Run `dora cluster upgrade cluster.yml`.
3. Verify with `dora cluster status` that all daemons reconnected.
4. Running dataflows are automatically re-spawned via auto-recovery.

### Troubleshooting

**Daemon not connecting**

- Verify the coordinator is running and reachable: `curl http://<addr>:6013/api/health` (or check coordinator logs).
- Check daemon logs: `journalctl -u dora-daemon-<id> -f` (systemd) or the daemon's stderr output (ad-hoc).
- Confirm the `--coordinator-addr` and `--coordinator-port` match the coordinator's actual bind address.

**SSH failures during cluster commands**

- Ensure `ssh -o BatchMode=yes <user>@<host> echo ok` works from the CLI machine.
- Check that `StrictHostKeyChecking=accept-new` is acceptable for your environment (first connection auto-accepts the host key).
- Verify the `user` field in `cluster.yml` matches a valid SSH user on the target.

**Label mismatch errors**

- Error: `no daemon matches labels {"gpu": "true"}`.
- Check that the daemon was started with the correct `--labels` flag.
- Run `dora cluster status` to see connected daemons. Labels are set at daemon startup from `cluster.yml` and cannot be changed at runtime.

**Auto-recovery not triggering**

- Auto-recovery only applies to coordinator-managed dataflows (`dora start`), not `dora run`.
- Check coordinator logs for `auto-recovery: re-spawning` messages.
- If the node crashes immediately, recovery is throttled to once every 30 seconds per daemon per dataflow.

---

## Deployment YAML Reference

The `deploy` section on each node controls placement and distribution. All fields are optional.

```yaml
nodes:
  - id: my-node
    deploy:
      machine: edge-01                # Target machine ID from cluster.yml
      labels:                          # Label requirements (superset match)
        gpu: "true"
        arch: arm64
      distribute: local
      working_dir: /opt/my-app         # Working directory on the target machine
    path: ./my-node
```

### Fields

| Field | Type | Default | Description |
|-------|------|---------|-------------|
| `machine` | string | none | Target machine ID. Takes priority over labels. |
| `labels` | map | empty | Required daemon labels. All key-value pairs must match. |
| `distribute` | string | `local` | Configured build steps run on the target machine. Prebuilt binaries must already exist there. The values `scp` and `http` are accepted for compatibility and use the same behavior as `local`. |
| `working_dir` | path | none | Working directory on the target machine. |

### Resolution priority

1. **machine** -- if set, the node is assigned to the daemon with that machine ID.
2. **labels** -- if set (and machine is not), the node is assigned to the first daemon whose labels are a superset of the required labels.
3. **Fallback** -- if neither is set, the node is assigned to the first unnamed (no machine-id) daemon.

---

## Best Practices

- **Use labels over machine IDs** for flexibility. Labels decouple your dataflow from specific machines, making it easier to add, remove, or replace hardware.
- **Use systemd install for production**. Daemon services survive reboots and auto-restart on failure with `Restart=on-failure`.
- **Use coordinator persistence** (`dora coordinator --store redb`) with clusters so the coordinator survives restarts. See [Coordinator State Persistence](fault-tolerance.md#coordinator-state-persistence).
- **Set restart policies on nodes** for per-node resilience. Combine with auto-recovery for defense in depth. See [Restart Policies](fault-tolerance.md#restart-policies).
- **Monitor with multiple tools**: `dora cluster status` for daemon health, `dora top` for resource usage, `dora logs` for node output.
- **Test locally first**. Develop with `dora run dataflow.yml`, then deploy to a cluster. The same dataflow YAML works in both modes -- `deploy` fields are ignored in local mode.
- **Use rolling upgrades** instead of stopping the entire cluster. `dora cluster upgrade` processes one machine at a time to maintain availability.
- **Keep cluster.yml in version control** alongside your dataflow definitions.
