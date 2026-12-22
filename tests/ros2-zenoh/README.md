# Native rmw_zenoh interoperability

Run `scripts/ros2-zenoh-interop.sh humble all` or replace `humble` with
`kilted`. The harness uses digest-pinned ROS images and version-pinned
`rmw_zenoh_cpp`, emits `READY`/`PASS` records, applies bounded timeouts, and
always removes its Compose project. These jobs are intentionally nightly until
the compatibility matrix has stabilized.

The matrix covers both topic directions, both service roles, both action roles,
graph discovery, domain isolation, namespaces, transient-local QoS, ROS 2
parameters (the six `rcl_interfaces` services and `/parameter_events`), and the
`/rosout` publisher.

These cells run dora's Python bridge (`tests/ros2-zenoh/peers/dora_peer.py`).
The `yaml-*` cells run the YAML bridge (`dora-ros2-bridge-node`) instead, on
the `examples/ros2-bridge/yaml-bridge-*` dataflows: the same cells, with the
same rclpy peers, as the DDS matrix (`tests/ros2-dds/fixtures/yaml-cases.sh`).
`fixtures/run-yaml-case.sh` runs a copy of each dataflow whose `ros2:` nodes
select native Zenoh, with the distro's identity profile and a client config
for the harness router. Dora logs go to
`<target>/ros2-zenoh-logs/<project>/rmw_zenoh_cpp/`.
