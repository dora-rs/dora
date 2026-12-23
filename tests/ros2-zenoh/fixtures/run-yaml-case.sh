#!/usr/bin/env bash
# One YAML-bridge cell of the Zenoh interop harness: the same cell as in the
# DDS matrix (tests/ros2-dds/fixtures/yaml-cases.sh), with the bridge on native
# Zenoh through the harness's rmw_zenohd router. Exits 0 when both sides pass.
# Called by scripts/ros2-zenoh-interop.sh, which puts the per-distro
# `dora-ros2-bridge-node` first on PATH and exports DORA_ROS2_ZENOH_*.
set -euo pipefail

DISTRO=$1 CASE=$2 PROJECT=$3 SERVICE=$4
RMW=rmw_zenoh_cpp
INTEROP_COMPOSE_FILE=docker/docker-compose.ros2-zenoh.yml
INTEROP_ARTIFACTS=$DORA_ROS2_ZENOH_ARTIFACTS
INTEROP_DOMAIN=0
FIXTURES="$(dirname "${BASH_SOURCE[0]}")/../../ros2-dds/fixtures"
# shellcheck source=../../ros2-dds/fixtures/common.sh
source "$FIXTURES/common.sh"
# shellcheck source=../../ros2-dds/fixtures/yaml-cases.sh
source "$FIXTURES/yaml-cases.sh"
yaml_case "$CASE"
EX="$ROOT/examples/ros2-bridge"

# The example dataflows use DDS. Run a copy whose `ros2:` nodes select native
# Zenoh, with the identity profile of the distro and a client config for the
# router, next to the original so its relative node paths still resolve.
profile=rep2016
[[ $DISTRO == humble ]] && profile=humble
zenoh_dataflow="$EX/$(dirname "$dataflow")/.zenoh-interop-$(basename "$dataflow")"
trap 'stop_dora_and_peers; rm -f "$zenoh_dataflow"' EXIT
awk -v profile="$profile" -v config="$ROOT/tests/ros2-zenoh/fixtures/zenoh-client.json5" '
  { print }
  /^ *ros2:$/ {
    indent = substr($0, 1, index($0, "ros2:") - 1) "  "
    print indent "transport:"
    print indent "  kind: zenoh"
    print indent "  compatibility: " profile
    print indent "  config_uri: " config
  }
' "$EX/$dataflow" >"$zenoh_dataflow"

start_dora() {
  (cd "$(dirname "$zenoh_dataflow")" &&
    AMENT_PREFIX_PATH="$DORA_ROS2_ZENOH_AMENT" \
    exec dora run "$(basename "$zenoh_dataflow")") >"$dora_log" 2>&1 &
  dora_pid=$!
}

run_yaml_case
