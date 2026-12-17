# shellcheck shell=bash
# The YAML-bridge cells of the ROS 2 interop matrices: each is an
# examples/ros2-bridge dataflow (`dora run`) against an rclpy peer from
# tests/ros2-zenoh/peers. Shared by the DDS runner (run-yaml-case.sh here) and
# the Zenoh one (tests/ros2-zenoh/fixtures/run-yaml-case.sh).
YAML_CASES=(yaml-service-server yaml-service-client yaml-service-client-concurrent yaml-service-client-sequential yaml-service-client-dropped yaml-action-server yaml-action-server-cancel yaml-action-server-accept yaml-action-server-reject yaml-action-client)

# yaml_case <case>: set `dataflow` (relative to examples/ros2-bridge), `peer`
# (the rclpy peer and its arguments), `role` (dora's side: server|client),
# `kind` (service|action), `endpoint` and `dora_check` (a line the dora log
# must contain, or empty).
yaml_case() {
  case "$1" in
    yaml-service-server) set -- yaml-bridge-service/dataflow-server.yml "service_peer.py client" server service /add_two_ints "" ;;
    yaml-service-client) set -- yaml-bridge-service/dataflow-client.yml "service_peer.py server" client service /add_two_ints "Received response to request 1: sum = 11" ;;
    # A server answering one request at a time in 6 s: request 7 waits ~35 s from
    # its send, past a 30 s deadline counted from the send alone (#4260).
    yaml-service-client-sequential) set -- yaml-bridge-service/dataflow-client.yml "service_peer.py server --one-at-a-time --delay 6 --expect-requests 7" client service /add_two_ints "Received response to request 7: sum = 77" ;;
    # The server never answers requests 4-6 but answers the rest: they are given
    # up ~30 s after the answers stop, so request 7 comes out within the minute
    # instead of 30 s per request ahead of each (#4260).
    yaml-service-client-dropped) set -- yaml-bridge-service/dataflow-client.yml "service_peer.py server --drop 4-6 --delay 0.5 --expect-requests 7" client service /add_two_ints "Received response to request 7: sum = 77" ;;
    yaml-service-client-concurrent) set -- yaml-bridge-service/dataflow-client.yml "service_peer.py server --delay 2.5 --expect-concurrent 2" client service /add_two_ints "Received response to request 2: sum = 22" ;;
    yaml-action-server) set -- yaml-bridge-action-server/dataflow.yml "action_peer.py client --no-cancel" server action /fibonacci "" ;;
    # The handler computes one step per 250 ms tick, so the peer's default
    # order 8 finishes ~2 s after acceptance. Order 40 leaves ~10 s for the
    # cancel to land, well inside the peer's 20 s cancel and 30 s result
    # timeouts, and a canceled goal still ends right away. (The handler also
    # keeps a cancel that is delivered before its goal, #4440.)
    yaml-action-server-cancel) set -- yaml-bridge-action-server/dataflow.yml "action_peer.py client --order 40" server action /fibonacci "" ;;
    yaml-action-server-accept) set -- yaml-bridge-action-server/dataflow-accept.yml "action_peer.py client --no-cancel" server action /fibonacci "" ;;
    yaml-action-server-reject) set -- yaml-bridge-action-server/dataflow-accept.yml "action_peer.py client --order 50 --expect-reject" server action /fibonacci "Rejected" ;;
    yaml-action-client) set -- yaml-bridge-action/dataflow.yml "action_peer.py server" client action /fibonacci "Result: sequence=" ;;
    *) echo "unknown YAML case: $1" >&2; exit 2 ;;
  esac
  dataflow=$1 peer=$2 role=$3 kind=$4 endpoint=$5 dora_check=$6
}

# run_yaml_case: run the cell that yaml_case selected. The caller sources
# common.sh, defines `start_dora`, which starts `dora run` on `$dataflow` in
# the background, logging to `$dora_log`, and sets `dora_pid`, and calls
# `stop_dora_and_peers` on exit.
dora_pid=
run_yaml_case() {
  if [[ $role == server ]]; then
    start_dora
    wait_for 60 listed || { echo "$kind $endpoint never appeared in the ROS graph" >&2; exit 1; }
    start_peer "$peer"
    wait "$peer_pid" || true
    peer_pid=
    done_ok
  else
    start_peer "$peer"
    wait_for 30 peer_ready || { echo "rclpy peer never became ready" >&2; exit 1; }
    start_dora
    wait_for 60 done_ok
  fi
}

stop_dora_and_peers() {
  # SIGINT makes `dora run` stop the dataflow and its nodes cleanly; force
  # the process and its children down if that has not happened in 5 s.
  if [[ -n $dora_pid ]]; then
    kill -INT "$dora_pid" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$dora_pid" 2>/dev/null || break; sleep .25; done
    pkill -KILL -P "$dora_pid" 2>/dev/null || true
    kill -KILL "$dora_pid" 2>/dev/null || true
  fi
  stop_peers
}

listed() {
  local daemon_flag=--no-daemon
  [[ $kind == action ]] && daemon_flag= # Humble's `ros2 action list` has no --no-daemon
  in_container "ros2 $kind list $daemon_flag" 2>/dev/null | grep -qx "$endpoint"
}
dora_ok() { [[ -z $dora_check ]] || grep -q "$dora_check" "$dora_log"; }
done_ok() { peer_said PASS && dora_ok; }
