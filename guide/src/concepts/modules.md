# Modules (Reusable Sub-Dataflows)

Modules let you define reusable sub-graphs of nodes in separate YAML files and compose them into larger dataflows. Modules are expanded at compile time -- the runtime never sees them.

## Quick Start

**Module file** (`modules/transform_module.yml`):

```yaml
module:
  name: transform_pipeline
  inputs: [raw_data]
  outputs: [filtered]

nodes:
  - id: doubler
    path: doubler.py
    inputs:
      data: _mod/raw_data
    outputs:
      - doubled

  - id: filter
    path: filter_even.py
    inputs:
      data: doubler/doubled
    outputs:
      - filtered
```

**Dataflow file** (`dataflow.yml`):

```yaml
nodes:
  - id: sender
    path: sender.py
    outputs:
      - value

  - id: pipeline
    module: modules/transform_module.yml
    inputs:
      raw_data: sender/value

  - id: receiver
    path: receiver.py
    inputs:
      filtered: pipeline/filtered
```

After expansion, `pipeline` becomes two nodes: `pipeline.doubler` and `pipeline.filter`, with all wiring resolved automatically.

## Module Definition File

A module file has two sections:

### `module:` header

| Field | Type | Required | Description |
|-------|------|----------|-------------|
| `name` | string | yes | Module name (metadata only) |
| `inputs` | list | no | Required input port names |
| `inputs_optional` | list | no | Optional input ports (silently skipped if not wired) |
| `outputs` | list | no | Output port names exposed to the parent dataflow |

Unknown fields in the module header are rejected whenever Dora loads the
module, including `dora expand`, `dora build`, and `dora run`.

### `nodes:` list

Standard node definitions, with one special syntax: **`_mod/port_name`** references a module input port. When expanded, `_mod/port_name` is replaced with whatever the parent wired to that port.

```yaml
module:
  name: my_module
  inputs: [camera_feed]
  outputs: [detections]

nodes:
  - id: detector
    path: detect.py
    inputs:
      image: _mod/camera_feed    # resolved to parent's wiring
    outputs:
      - detections
```

### Module-level build

Modules can have a top-level `build:` command that runs before any inner node builds:

```yaml
module:
  name: ml_pipeline
  inputs: [image]
  outputs: [result]

build: pip install -r "$MODULE_DIR/requirements.txt"

nodes:
  - id: model
    path: model.py
    args: --weights "$MODULE_DIR/model weights.bin"
    env:
      CONFIG: "$MODULE_DIR/config.yaml"
    inputs:
      image: _mod/image
    outputs:
      - result
```

In a module's `args:`, `build:`, and string `env:` values, `$MODULE_DIR` expands to the canonical absolute path of the directory containing the declaring module file. Dora resolves symlinks during expansion, so the path is independent of the node's working directory. In a nested module, the token refers to that module's own directory. A remote daemon must be able to access the referenced files at the same absolute paths. Quote paths in arguments and build commands when they may contain spaces.

## Using Modules

Reference a module in a dataflow node using the `module:` field instead of `path:`:

```yaml
- id: nav_stack
  module: modules/navigation.module.yml
  inputs:
    goal_pose: localization/goal
```

The module node's `inputs:` map wires parent outputs to module input ports. External nodes reference module outputs as `<module_id>/<output_name>` (e.g., `nav_stack/cmd_vel`).

The path is expanded against the environment of the `dora` CLI that loads the dataflow: `$VAR`, `${VAR}` and `${VAR:-default}` are replaced, so one dataflow can pick between implementations of a role at start time:

```yaml
- id: nav_stack
  module: modules/${NAV_IMPL:-navigation}.module.yml
```

Only environment variables are expanded here. `$MODULE_DIR` and module `params:` are not substituted in a `module:` path, and a relative path already resolves against the file that references it. The expanded path then goes through the same resolution as a literal one: it is relative to the file that references it or absolute, and the module file must exist at the result.

## Parameters

Pass configuration values to modules via `params:`:

```yaml
- id: fast_pipeline
  module: modules/transform_module.yml
  inputs:
    raw_data: sender/value
  params:
    speed: "2.0"
    mode: turbo
```

Inside the module, reference params in `args:` using `$PARAM_<UPPERCASE_KEY>`:

```yaml
nodes:
  - id: processor
    path: processor.py
    args: --speed $PARAM_SPEED --mode $PARAM_MODE
    inputs:
      data: _mod/raw_data
    outputs:
      - result
```

Parameters are also injected as environment variables (`PARAM_SPEED`, `PARAM_MODE`) into every node inside the module.

## Expansion Rules

1. Load the module YAML file and validate its header
2. Prefix all internal node IDs with `{module_id}.` (e.g., `nav_stack.planner`)
3. Replace `_mod/port_name` references with the actual sources from the parent's input map
4. Rewrite internal cross-references (e.g., `planner/path` becomes `nav_stack.planner/path`)
5. Map module-declared outputs to internal node outputs, so `nav_stack/cmd_vel` resolves to `nav_stack.controller/cmd_vel`. An inner node may produce a declared output from its node-level `outputs:`, from an `operator:`/`operators:` block, or from a legacy `custom:` block. For an output produced by the operator of an `operators:` node, the resolved reference keeps the operator segment that runtime nodes require: `nav_stack/cmd_vel` resolves to `nav_stack.runtime/controller/cmd_vel`
6. Replace the module node with the expanded flat nodes
7. Substitute `params:` values in `args:` fields and inject as env vars

Use `dora expand` to see the result:

```bash
dora expand dataflow.yml
```

## Nested Modules

Modules can reference other modules. The expansion is recursive with a depth limit of 8 levels:

```yaml
# outer_module.yml
module:
  name: outer
  inputs: [data]
  outputs: [result]

nodes:
  - id: inner
    module: inner_module.yml
    inputs:
      raw: _mod/data

  - id: postprocess
    path: postprocess.py
    inputs:
      data: inner/processed
    outputs:
      - result
```

After expansion, node IDs are fully qualified: `outer.inner.some_node`.

Only outputs declared by a nested module are visible to its parent. A parent
module can wire or re-export `inner/processed` from the example above because
`processed` is listed in `inner_module.yml`'s `module.outputs`; it cannot reach
private outputs produced by nodes inside `inner_module.yml`.

## Optional Inputs

Declare inputs as optional when a module should work with or without certain connections:

```yaml
module:
  name: flexible_processor
  inputs: [data]
  inputs_optional: [config]
  outputs: [result]

nodes:
  - id: processor
    path: processor.py
    inputs:
      data: _mod/data
      config: _mod/config    # silently dropped if not wired
    outputs:
      - result
```

When the parent doesn't wire `config`, the input is simply omitted from the expanded node.

## Visualization

`dora graph` renders module boundaries as Mermaid subgraphs, making it easy to see which nodes came from which module:

```bash
dora graph dataflow.yml --open
```

## Validation

Validate a standalone module file without a full dataflow:

```bash
dora expand --module modules/transform_module.yml
```

This checks:
- Valid YAML structure
- Module header is present with required `name`, optional `inputs`/`outputs`, and no unknown header fields
- All `_mod/` references correspond to declared inputs or optional inputs
- Every declared output is produced by some inner node (counting `operator:`/`operators:` and legacy `custom:` outputs)
- No duplicate node IDs
- Internal wiring is consistent
- Nested module files exist, are acyclic, and stay within the nesting depth limit

Every check above runs recursively: a nested module file is validated in full,
not just read for its declared outputs.

A declared output must have **exactly one** producer. If two inner nodes emit
the same output name and that name is also listed in `module.outputs`,
expansion fails rather than silently picking the first producer. `module.outputs`
is a plain list with no `output: node/port` mapping syntax, so the fix is to
rename the internal signal that is not being exported. This applies to
`dora run` and `dora build`, not just `dora expand`.

## Source-path resolution inside modules

A module's inner-node `path:`, and its operators' `shared-library:`,
`python:`, and `wasm:` values, are resolved relative to the **module file's**
directory, not to the top-level dataflow. A module in `modules/nested/`
declaring `python: op.py` refers to `modules/nested/op.py`.

Exempt from the rewrite: URLs, absolute paths, and the `dynamic` and `shell`
sentinels (which the daemon matches verbatim).

An inner node's `path:` that is a single name without an extension, such as
`path: dora-echo`, still means the file next to the module (`modules/dora-echo`).
If no such file exists
(a folder of that name doesn't count) when the node starts, the name is looked up like a top-level `path:` instead
(the dataflow directory, the uv environment, then `$PATH`), so a command that a
`build:` step installs or that is on `$PATH` runs from a module in any
directory. Expansion keeps that name in the node's `path_fallback`, an
internal field that `dora expand` leaves out of its output (so running that
output skips the fallback): a dataflow file, a module file, or a node file for
`dora node add`/`replace` that sets it is rejected.
A name with a dot after its first character, such as `worker.py` or
`node.v2`, counts as having an extension, so it gets no `path_fallback` and
only means the file next to the module.

Use updated CLI, coordinator and daemon binaries for fallback lookup. On the
control plane, fallback names travel separately from the strict descriptor;
older components ignore them and retain their original lookup behavior. An
existing module-local executable still works with those components, but a
command available only through fallback requires the updated components.
Descriptors sent to node APIs, and the one in the coordinator's `Info` reply
(which `dora node info` shows), omit this internal metadata, so existing node
binaries and clients can continue reading them.

Two consequences worth knowing:

- A resolved relative path that traverses outside the dataflow directory
  (for example, `python: ../shared/op.py` or `../../target/debug/<bin>`) is
  rewritten to remain relative to the dataflow directory using `..` segments.
  Resolution is lexical: if the module file or its directory is a symlink,
  inner paths resolve next to the link, not next to its target. `$MODULE_DIR`
  is the directory of the target. Inside a module referenced by an absolute
  path, and any module it nests, resolved paths stay absolute instead.
- `build:` commands still run with the **dataflow** directory as their working
  directory. An artifact a build produces must therefore be referenced from
  where the build put it, which is not the module directory --- so
  `build: cargo build -p my-op` paired with `shared-library: target/debug/my-op`
  inside a module resolves to `modules/target/debug/my-op` and will not be
  found. Point at the build's output instead (`../target/debug/my-op` from a
  module in `modules/`).

## Security

- **No path confinement**: Module paths are not confined, just like a node's `path:`, which can already run any executable. Treat a module file like any other code you run.
- **Symlinks**: A `..` after a symlink in a `module:` path is rejected when it names a different file than the path as written. Inner paths resolve lexically, next to the link.
- **File size limit**: Module files are capped at 1 MB.
- **Depth limit**: Recursive nesting is capped at 8 levels.
- **Param key validation**: Parameter keys must be alphanumeric with underscores only.

## Example

See [`examples/module-dataflow/`](../../../examples/module-dataflow/) for a complete working example with a sender, transform module (doubler + filter), and receiver.

```bash
dora run examples/module-dataflow/dataflow.yml
```
