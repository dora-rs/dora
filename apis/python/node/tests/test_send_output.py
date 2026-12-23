"""`Node.send_output` with a real node, run without a daemon.

`DORA_TEST_WITH_INPUTS` makes `dora.Node()` read its events from a file and
write its outputs to another one (see `docs/testing-guide.md`).
"""

import json

import pyarrow as pa

import dora


def test_slices_of_nested_structs_are_sent(tmp_path, monkeypatch):
    """A pyarrow slice keeps its offset on the outermost array only.

    For a struct inside a struct or a fixed-size list, that raised a
    `PanicException`, which `except Exception` does not catch.
    """
    inputs = tmp_path / "inputs.json"
    inputs.write_text('{"id": "node", "events": []}')
    outputs = tmp_path / "outputs.jsonl"
    monkeypatch.setenv("DORA_TEST_WITH_INPUTS", str(inputs))
    monkeypatch.setenv("DORA_TEST_WRITE_OUTPUTS_TO", str(outputs))

    points = pa.array([{"x": i, "name": f"p{i}"} for i in range(16)])
    poses = pa.StructArray.from_arrays([points], ["position"])
    segments = pa.FixedSizeListArray.from_arrays(points, 2)
    sent = [poses[2:6], segments[2:6]]

    node = dora.Node()
    for array in sent:
        node.send_output("out", array)
    del node

    received = [json.loads(line)["data"] for line in outputs.read_text().splitlines()]
    assert received == [array.to_pylist() for array in sent]
