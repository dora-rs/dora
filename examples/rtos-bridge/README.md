# RTOS Bridge — Loopback Example

This example demonstrates running [`dora-rtos-bridge-node`](../../binaries/rtos-bridge-node) as a standard `dora` node in **loopback mode** with no external RTOS hardware, kernel driver, or shared-memory device required.

## Architecture

`dora-rtos-bridge-node` reads its YAML configuration from `DORA_RTOS_CONFIG` (inline YAML) or `DORA_RTOS_CONFIG_PATH` (file path). In `loopback` mode, `dora-rtos-bridge` runs an in-memory [`DoraRtosNode`](../../libraries/embedded/dora-node-rtos) peer that exercises the full canonical 24-byte wire header, CRC-16/CCITT-FALSE verification, autonomous watchdog FSM, heartbeat RTT tracking, RTOS log ring draining, and 21-field `rtos_status` Arrow `StructArray` telemetry.

```text
cmd_vel (Arrow StructArray) ──▶ dora-rtos-bridge-node ──▶ LoopbackTransport (DoraRtosNode)
                                       │                         │
                                       ├── odom_echo (Arrow) ◀───┘
                                       └── rtos_status (21-field Arrow StructArray, 10 Hz)
```

## Run it

```bash
dora build examples/rtos-bridge/dataflow-loopback.yml
dora run examples/rtos-bridge/dataflow-loopback.yml --stop-after 3s
```

When `dora` stops the dataflow (`Event::Stop`), `dora-rtos-bridge-node` halts user TX and periodic heartbeats first, transmits a latched `PORT_SAFE_STOP` frame (`safety.safe_stop_on_exit: true`), and joins its reader thread cleanly.

## Wiring Downstream Consumers or Controllers

To drive `cmd_vel` and consume `odom_echo` / `rtos_status` in your own dataflow:

- Connect an Arrow `StructArray` producer (`{ vx: Float32, wz: Float32 }`) to `rtos-bridge`'s `cmd_vel` input.
- Subscribe to `rtos-bridge/odom_echo` (`{ vx: Float32, wz: Float32 }`) and/or `rtos-bridge/rtos_status` (21-field `StructArray` containing `peer_online`, `rtos_boot_epoch`, `link_state`, watchdog/sequence/CRC counters, `rtos_ticks`, host counters, and `last_rtt_us`).
- Switch `transport.kind` to `shm_ring` (with `device`, `map_size`, `map_offset`) or `rpmsg` (Linux `/dev/rpmsg*`) without changing any downstream Dora nodes.

## Next Steps

- Full hardware/OS/RTOS environment requirements and new-board bring-up checklist: [docs/rtos-bridge.md](../../docs/rtos-bridge.md)
- Reference AMP FreeRTOS integration on Forlinx OK3588-C: [ok3588-freertos/README.md](./ok3588-freertos/README.md)
