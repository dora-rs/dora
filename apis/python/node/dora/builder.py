from __future__ import annotations

import yaml


class DataflowBuilder:
    """A dora dataflow."""

    def __init__(self, name: str = "dora-dataflow"):
        self.name = name
        self.nodes = []

    def add_node(self, id: str, **kwargs) -> Node:
        """Adds a new node to the dataflow."""
        node = Node(id, **kwargs)
        self.nodes.append(node)
        return node

    def to_yaml(self, path: str = None) -> str | None:
        """Generates the YAML representation of the dataflow."""
        dataflow_spec = {"nodes": [node.to_dict() for node in self.nodes]}
        if path:
            with open(path, "w") as f:
                yaml.dump(dataflow_spec, f)
            return None
        else:
            return yaml.dump(dataflow_spec)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        pass


class Output:
    """Represents an output from a node or from an operator."""

    def __init__(self, node: Node | Operator, output_id: str):
        self.node = node
        self.output_id = output_id

    def __str__(self) -> str:
        if isinstance(self.node, Operator):
            return f"{self.node._node_id()}/{self.node.id}/{self.output_id}"
        return f"{self.node.id}/{self.output_id}"


_VALID_QUEUE_POLICIES = frozenset({"drop_oldest", "backpressure"})


def _input_spec(
    source: str | Output, queue_size: int = None, queue_policy: str = None
) -> str | dict:
    if queue_policy is not None and queue_policy not in _VALID_QUEUE_POLICIES:
        raise ValueError(
            f"queue_policy must be one of {_VALID_QUEUE_POLICIES}, got {queue_policy!r}"
        )
    if queue_size is not None and queue_size < 1:
        raise ValueError(f"queue_size must be >= 1, got {queue_size}")

    source_str = str(source) if isinstance(source, Output) else source
    if queue_size is None and queue_policy is None:
        return source_str
    opts = {"source": source_str}
    if queue_size is not None:
        opts["queue_size"] = queue_size
    if queue_policy is not None:
        opts["queue_policy"] = queue_policy
    return opts


class Node:
    """A node in a dora dataflow."""

    def __init__(self, id: str, **kwargs):
        self.id = id
        self.config = kwargs
        self.config["id"] = id
        self.operators = []

    def path(self, path: str) -> Node:
        """Sets the path to the executable or script."""
        self.config["path"] = path
        return self

    def args(self, args: str) -> Node:
        """Sets the command-line arguments for the node."""
        self.config["args"] = args
        return self

    def env(self, env: dict) -> Node:
        """Sets the environment variables for the node."""
        self.config["env"] = env
        return self

    def build(self, build_command: str) -> Node:
        """Sets the build command for the node."""
        self.config["build"] = build_command
        return self

    def git(
        self, url: str, branch: str = None, tag: str = None, rev: str = None
    ) -> Node:
        """Sets the Git repository for the node."""
        self.config["git"] = url
        if branch:
            self.config["branch"] = branch
        if tag:
            self.config["tag"] = tag
        if rev:
            self.config["rev"] = rev
        return self

    def add_operator(self, operator: Operator) -> Node:
        """Adds an operator to this node."""
        self.operators.append(operator)
        operator._node = self
        return self

    def add_output(self, output_id: str) -> Output:
        """Adds an output to the node and returns an Output object."""
        if "outputs" not in self.config:
            self.config["outputs"] = []
        if output_id not in self.config["outputs"]:
            self.config["outputs"].append(output_id)
        return Output(self, output_id)

    def add_input(
        self,
        input_id: str,
        source: str | Output,
        queue_size: int = None,
        queue_policy: str = None,
    ) -> Node:
        """Adds a user-defined input to the node. Source can be a string or an Output object.

        Args:
            input_id: The input identifier.
            source: Source node/output (e.g. "node_a/output_1") or an Output object.
            queue_size: Input buffer size. When full, behavior depends on queue_policy.
            queue_policy: "drop_oldest" (default) or "backpressure" (buffers 10x queue_size).
        """
        spec = _input_spec(source, queue_size, queue_policy)
        self.config.setdefault("inputs", {})[input_id] = spec
        return self

    def to_dict(self) -> dict:
        """Returns the dictionary representation of the node."""
        config = self.config.copy()
        if self.operators:
            config["operators"] = [op.to_dict() for op in self.operators]
        return config


class Operator:
    """An operator in a dora dataflow."""

    def __init__(
        self,
        id: str,
        name: str = None,
        description: str = None,
        build: str = None,
        python: str = None,
        shared_library: str = None,
        send_stdout_as: str = None,
    ):
        self.id = id
        self.config = {"id": id}
        self._node = None
        if name:
            self.config["name"] = name
        if description:
            self.config["description"] = description
        if build:
            self.config["build"] = build
        if python:
            self.config["python"] = python
        if shared_library:
            self.config["shared-library"] = shared_library
        if send_stdout_as:
            self.config["send_stdout_as"] = send_stdout_as

    def add_output(self, output_id: str) -> Output:
        """Adds an output to the operator and returns an Output object.

        Other nodes refer to it as "node_id/operator_id/output_id", so the
        operator must be added to a node before the Output is used as a source.
        """
        if "outputs" not in self.config:
            self.config["outputs"] = []
        if output_id not in self.config["outputs"]:
            self.config["outputs"].append(output_id)
        return Output(self, output_id)

    def add_input(
        self,
        input_id: str,
        source: str | Output,
        queue_size: int = None,
        queue_policy: str = None,
    ) -> Operator:
        """Adds an input to the operator. Takes the same arguments as Node.add_input.

        A runtime node has no inputs of its own, so inputs of an operator must
        be added here instead of on the node.
        """
        spec = _input_spec(source, queue_size, queue_policy)
        self.config.setdefault("inputs", {})[input_id] = spec
        return self

    def _node_id(self) -> str:
        if self._node is None:
            raise ValueError(
                f"operator {self.id!r} is not part of a node yet, "
                "add it with Node.add_operator() first"
            )
        return self._node.id

    def to_dict(self) -> dict:
        """Returns the dictionary representation of the operator."""
        return self.config
