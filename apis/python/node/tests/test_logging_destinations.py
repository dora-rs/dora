"""Regression tests for explicit destinations after Node installs its log bridge."""

import json
import os
import subprocess
import sys

import pytest


def run_logging_script(tmp_path, code, *args):
    """Exercise the native constructor without modifying pytest's root logger."""
    inputs = tmp_path / "inputs.json"
    inputs.write_text(
        json.dumps(
            {
                "id": "logging-destinations-test",
                "events": [{"time_offset_secs": 0, "type": "Stop"}],
            }
        )
    )
    env = os.environ.copy()
    env.pop("DORA_NODE_CONFIG", None)
    env["DORA_TEST_WITH_INPUTS"] = str(inputs)
    env["DORA_TEST_WRITE_OUTPUTS_TO"] = str(tmp_path / "outputs.jsonl")
    setup = r"""
import io
import logging
import sys
from pathlib import Path

from dora import Node

node = Node()
assert node.next()["type"] == "STOP"
"""
    result = subprocess.run(
        [sys.executable, "-c", setup + code, *args],
        env=env,
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("destination", ["stream", "filename"])
@pytest.mark.parametrize("force", [False, True])
def test_basic_config_writes_to_explicit_destination(tmp_path, destination, force):
    """Honor a selected destination, including replacing an existing configuration."""
    run_logging_script(
        tmp_path,
        r"""
destination, force = sys.argv[1], sys.argv[2] == "True"
if force:
    logging.basicConfig(force=True)
previous_handlers = list(logging.root.handlers)
stream = io.StringIO()
path = Path("node.log")
path.write_text("old contents\n", encoding="utf-8")
options = (
    {"stream": stream}
    if destination == "stream"
    else {"filename": path, "filemode": "w", "encoding": "utf-8"}
)
logging.basicConfig(
    **options, force=force, level=logging.INFO, format="%(levelname)s:%(message)s"
)
logging.info("sensor: café")
for handler in logging.root.handlers:
    handler.flush()
assert len(logging.root.handlers) == 1
assert not isinstance(logging.root.handlers[0], logging.HostHandler)
assert not any(handler in previous_handlers for handler in logging.root.handlers)
actual = stream.getvalue() if destination == "stream" else path.read_text(encoding="utf-8")
assert actual == "INFO:sensor: café\n", repr(actual)
""",
        destination,
        str(force),
    )


@pytest.mark.parametrize("destination", ["stream", "filename"])
def test_basic_config_destination_with_none_handlers_uses_standard_defaults(
    tmp_path, destination
):
    """Allow handlers=None with a destination and retain Python's default level."""
    run_logging_script(
        tmp_path,
        r"""
stream = io.StringIO()
path = Path("node.log")
options = {"stream": stream} if sys.argv[1] == "stream" else {"filename": path}
logging.basicConfig(**options, handlers=None, format="%(message)s")
assert logging.root.level == logging.WARNING
logging.info("below the default level")
logging.warning("standard destination")
for handler in logging.root.handlers:
    handler.flush()
actual = stream.getvalue() if sys.argv[1] == "stream" else path.read_text()
assert actual == "standard destination\n", repr(actual)
""",
        destination,
    )


@pytest.mark.parametrize("destination", ["stream", "filename"])
def test_basic_config_destination_is_noop_when_already_configured(
    tmp_path, destination
):
    """Keep the configured handlers and avoid opening files without force=True."""
    run_logging_script(
        tmp_path,
        r"""
stream = io.StringIO()
handler = logging.StreamHandler(stream)
logging.basicConfig(handlers=[handler], level=logging.INFO, format="%(message)s")
configured = list(logging.root.handlers)
unused_stream = io.StringIO()
path = Path("unused.log")
options = {"stream": unused_stream} if sys.argv[1] == "stream" else {"filename": path}
logging.basicConfig(**options, level=logging.CRITICAL)
assert logging.root.handlers == configured
assert logging.root.level == logging.INFO
logging.info("still configured")
assert stream.getvalue() == "still configured\n"
assert unused_stream.getvalue() == ""
assert not path.exists()
""",
        destination,
    )


@pytest.mark.parametrize("conflict", ["both", "handlers_filename", "handlers_stream"])
def test_basic_config_rejects_conflicting_destinations(tmp_path, conflict):
    """Retain the standard library's validation of incompatible arguments."""
    run_logging_script(
        tmp_path,
        r"""
options = {
    "both": {"filename": "node.log", "stream": io.StringIO()},
    "handlers_filename": {"handlers": [], "filename": "node.log"},
    "handlers_stream": {"handlers": [], "stream": io.StringIO()},
}[sys.argv[1]]
try:
    logging.basicConfig(**options, force=True)
except ValueError as error:
    assert "stream" in str(error) and "filename" in str(error)
else:
    raise AssertionError("conflicting destinations must be rejected")
""",
        conflict,
    )


def test_basic_config_keeps_host_handler_as_default(tmp_path):
    """Keep normal node logging routed through the host bridge by default."""
    run_logging_script(
        tmp_path,
        r"""
logging.basicConfig(force=True)
assert len(logging.root.handlers) == 1
assert isinstance(logging.root.handlers[0], logging.HostHandler)
""",
    )
