"""Exercise cancellation through the Python ROS 2 action API over DDS."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from uuid import uuid4

import pyarrow as pa
import pytest

import dora


@pytest.fixture
def action_pair(monkeypatch):
    """Create a loopback DDS client and server for the same Fibonacci action."""
    monkeypatch.setenv("DORA_ROS2_DDS_INTERFACES", "127.0.0.1")
    ament = Path(__file__).resolve().parents[4] / "tests/ros2-cxx-zenoh/ament"
    server_context = dora.Ros2Context(ros_paths=[str(ament)])
    client_context = dora.Ros2Context(ros_paths=[str(ament)])
    namespace = f"/cancel_test_{uuid4().hex}"
    options = dora.Ros2NodeOptions(rosout=False)
    server_node = server_context.new_node("server", namespace, options)
    client_node = client_context.new_node("client", namespace, options)
    action = (
        f"{namespace}/fibonacci",
        "example_interfaces/Fibonacci",
        dora.Ros2QosPolicies(reliable=True, max_blocking_time=0.1),
    )
    server = server_node.create_action_server(*action)
    client = client_node.create_action_client(*action)
    yield server, client


def _goal(order):
    return pa.array([{"order": order}], type=pa.struct([("order", pa.int32())]))


def _send_goal(peer, server, client, order):
    received = peer.submit(server.take_goal, timeout_s=5)
    goal_id = client.send_goal(_goal(order), timeout_s=5)
    assert goal_id == received.result()[0]
    return goal_id


def _cancel(peer, server, client, goal_id):
    canceled = peer.submit(server.take_cancel, timeout_s=5)
    assert client.cancel(goal_id, timeout_s=5) == 0
    return set(canceled.result())


def _check_result(peer, server, client, goal_id, order, expected):
    result = pa.array(
        [{"sequence": [order]}], type=pa.struct([("sequence", pa.list_(pa.int32()))])
    )
    sent = peer.submit(
        server.send_result, goal_id, result, status=expected, timeout_s=5
    )
    reply = client.take_result(goal_id, timeout_s=5)
    sent.result()
    assert reply is not None
    status, value = reply
    assert status == expected
    assert value.to_pylist() == result.to_pylist()
    with pytest.raises(RuntimeError, match="unknown goal_id"):
        client.take_result(goal_id, timeout_s=5)


@pytest.mark.parametrize("cancel_all", [False, True], ids=["single", "all"])
def test_result_after_cancel(action_pair, cancel_all):
    """The same goal ID must still retrieve its terminal status and payload."""
    server, client = action_pair
    with ThreadPoolExecutor(max_workers=1) as peer:
        first = _send_goal(peer, server, client, 1)
        second = _send_goal(peer, server, client, 2)
        canceled = _cancel(peer, server, client, None if cancel_all else first)
        assert canceled == ({first, second} if cancel_all else {first})

        _check_result(peer, server, client, first, 1, "canceled")
        _check_result(
            peer, server, client, second, 2, "canceled" if cancel_all else "succeeded"
        )


def test_cancel_releases_slots_and_bounds_history(action_pair):
    """Canceling without collecting results must not exhaust the client."""
    server, client = action_pair
    with ThreadPoolExecutor(max_workers=1) as peer:
        goals = [_send_goal(peer, server, client, i) for i in range(8)]
        with pytest.raises(RuntimeError, match="max concurrent goals"):
            client.send_goal(_goal(8), timeout_s=5)
        for goal_id in goals:
            assert _cancel(peer, server, client, goal_id) == {goal_id}

        ninth = _send_goal(peer, server, client, 8)
        assert _cancel(peer, server, client, ninth) == {ninth}
        with pytest.raises(RuntimeError, match="unknown goal_id"):
            client.take_result(goals[0], timeout_s=5)
        _check_result(peer, server, client, ninth, 8, "canceled")
