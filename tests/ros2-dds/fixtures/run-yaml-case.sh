#!/usr/bin/env bash
# One YAML-bridge cell of the DDS interop matrix: an examples/ros2-bridge
# dataflow (`dora run`) against an rclpy peer in the ROS container. Exits 0
# when both sides pass. Called by scripts/ros2-dds-interop.sh, which puts the
# per-distro `dora-ros2-bridge-node` first on PATH and exports DORA_ROS2_DDS_*.
set -euo pipefail

DISTRO=$1 RMW=$2 CASE=$3 PROJECT=$4 SERVICE=$5
# shellcheck source=common.sh
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
EX="$ROOT/examples/ros2-bridge"

# shellcheck source=yaml-cases.sh
source "$(dirname "${BASH_SOURCE[0]}")/yaml-cases.sh"
yaml_case "$CASE"
trap stop_dora_and_peers EXIT

# The bridge prints only errors by default. ros2-client reports at info that
# it gave up waiting for the server to confirm a match, after which the first
# request can be lost (#4689). Keep those lines in the dora log, and the
# bridge's own "service is ready" to date them by. `--env` reaches the nodes
# only, not the CLI's own logging.
start_dora() {
  (cd "$EX/$(dirname "$dataflow")" &&
    RMW_IMPLEMENTATION="$RMW" ROS_DOMAIN_ID="$DORA_ROS2_DDS_DOMAIN" \
    AMENT_PREFIX_PATH="$DORA_ROS2_DDS_AMENT" \
    exec dora run --env "RUST_LOG=${RUST_LOG:-error,ros2_client::node=info,dora_ros2_bridge=info}" \
      "$(basename "$dataflow")") >"$dora_log" 2>&1 &
  dora_pid=$!
}

run_yaml_case
