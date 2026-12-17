# Dynamic Topology

Add and remove nodes from running dataflows without restarting.

## CLI Commands

```bash
# Add a node from a YAML definition
dora node add --from-yaml new-node.yml --dataflow my-app

# Remove a node (stops process + cleans up mappings)
dora node remove --dataflow my-app filter-node

# Connect two nodes (add a live mapping)
dora node connect --dataflow my-app filter/output receiver/filtered

# Disconnect two nodes (remove a mapping)
dora node disconnect --dataflow my-app filter/output receiver/filtered
```

## Node YAML Definition

Dynamic nodes are defined in standalone YAML files with the same format
as a single entry in the `nodes:` list:

```yaml
# filter-node.yml
id: filter
path: filter.py
outputs:
  - output
inputs:
  tick: dora/timer/millis/300
```

Upstream inputs from existing direct-capable outputs and built-in timer inputs
(`dora/timer/...`) must be declared inline in the node YAML when adding the node.
Zenoh subscriptions and timer intervals are created at startup. `dora node connect`
connects outputs of dynamically added nodes that are pinned to the daemon path;
it cannot connect built-in timer inputs at runtime. Timer inputs declared when
adding the node work on any interval, including an interval that no already-running
node subscribes to — adding the node starts a tick source for that interval.

## Examples

- [dynamic-add-remove](../../../examples/dynamic-add-remove/) — basic add/remove/connect pipeline
- [dynamic-agent-tools](../../../examples/dynamic-agent-tools/) — AI agent with dynamically-added tools

## Current Limitations

- Daemon-side node spawning for `AddNode` is pending (coordinator dispatch works, daemon logs a warning)
- Cross-daemon dynamic topology not yet supported: `dora node add` honours the node's `deploy` placement, but rejects a placement on a different daemon than the node's upstream producers
- Dynamic nodes are not persisted across dataflow restart

See the [Dynamic Topology Plan](../../../docs/plan-dynamic-topology.md) for the full design.
