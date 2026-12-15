# OK3588-C FreeRTOS Reference Glue (`rtos-bridge`)

This example demonstrates running [`dora-rtos-bridge-node`](../../../binaries/rtos-bridge-node) on Linux against FreeRTOS AMP firmware running on RK3588 Cortex-A55 CPU3 over `/dev/rk3588_amp_shm`.

## Shared-Memory Layout

The OK3588-C AMP device tree reserves a 2 MiB non-cacheable DDR carveout at `0x05E00000 - 0x05FFFFFF`:

| Region | Physical Address | Offset | Size | Owner |
| --- | --- | --- | --- | --- |
| AMP loader control | `0x05E00000 - 0x05E0FFFF` | `0x00000` (`0`) | `64 KiB` (`65536`) | `rk3588_amp_loader.ko` (`amp_cli start/stop`, `PSCI_CPU_OFF`) |
| `dora-rtos` SHM rings | `0x05E10000 - 0x05FFFFFF` | `0x10000` (`65536`) | `0x1F0000` (`2031616`) | [`dora_rtos_shm_init`](../../../libraries/embedded/dora-node-rtos/c/include/dora_rtos.h) & `ShmRingTransport` |

Keeping `dora_rtos` at `map_offset: 65536` preserves the loader's control header at offset `0x00000` so CPU3 can be hot-loaded, stopped, and restarted cleanly.

## Firmware Integration & Build

[`rtos_app.c`](./rtos_app.c) provides clean Apache-2.0 FreeRTOS glue:

- Initializes `dora_rtos_shm_init` at `0x05E10000` (`0x1F0000` bytes).
- Runs a 1 kHz tick hook (`dora_rtos_app_tick_hook` / `vApplicationTickHook`) and a 5 ms watchdog task (`vDoraWatchdogTask`) calling `dora_rtos_tick`.
- Polls `port_id == 16` (`cmd_vel`: `{ vx: f32, wz: f32 }`, 8-byte packed LE), updates actuator outputs, and emits `port_id == 17` (`odom_state`: `{ vx: f32, wz: f32, rtos_ticks: u64 }`, 16-byte packed LE).
- Zeroes actuators and logs to the SHM ring inside `ok3588_on_safe_stop` when the watchdog expires or `PORT_SAFE_STOP` arrives.

Compile `rtos_app.c` and [`dora_rtos.c`](../../../libraries/embedded/dora-node-rtos/c/src/dora_rtos.c) into your AArch64 FreeRTOS AMP firmware project:

```bash
aarch64-none-elf-gcc -std=c99 -O2 -Wall -Wextra -Werror \
  -I libraries/embedded/dora-node-rtos/c/include \
  -I /path/to/freertos/include \
  -c libraries/embedded/dora-node-rtos/c/src/dora_rtos.c \
  examples/rtos-bridge/ok3588-freertos/rtos_app.c
```

If your BSP already defines `main()` or `vApplicationTickHook()`, compile `rtos_app.c` with `-DDORA_RTOS_APP_NO_MAIN` (and `-DDORA_RTOS_APP_NO_TICK_HOOK`) and call `dora_rtos_app_init()` followed by `dora_rtos_app_start_tasks()` before `vTaskStartScheduler()`. *(Note: `vDoraControlTask` busy-polls with `taskYIELD()` at priority `2` for low RTT; if your BSP depends on priority-`0` idle hooks, adjust its priority or add a short delay when idle.)*

Host syntax check (no FreeRTOS headers required):

```bash
cc -std=c99 -Wall -Wextra -Werror -fsyntax-only \
  -I libraries/embedded/dora-node-rtos/c/include \
  libraries/embedded/dora-node-rtos/c/src/dora_rtos.c

cc -std=c99 -Wall -Wextra -Werror -DDORA_RTOS_HOST_SYNTAX_CHECK -fsyntax-only \
  -I libraries/embedded/dora-node-rtos/c/include \
  examples/rtos-bridge/ok3588-freertos/rtos_app.c
```

## Hot-Load & Verification on OK3588-C

1. Load and start the firmware on CPU3:

```bash
amp_cli stop || true
amp_cli load /lib/firmware/ok3588_dora_rtos.bin
amp_cli start
```

2. Build `dora-rtos-bridge-node` (use `--release` for latency benchmarks and update `path:` in `dataflow.yml` from `target/debug` to `target/release`):

```bash
cargo build --release -p dora-rtos-bridge-node
```

3. Run the dataflow (requires `/dev/rk3588_amp_shm` permissions on the board). The reference `dataflow.yml` wires `cmd-tester` (`rtos-bridge-loopback-tester`) as a bring-up `cmd_vel` producer and enables `safety.clear_latch_on_start: true` so repeated `dora run` restarts clear the previous `safe_stop_on_exit` latch cleanly without rebooting CPU3 (to unlatch manually at runtime instead, set `clear_latch_on_start: false` and follow the `clear_latch_input` comment in `dataflow.yml`):

```bash
dora build examples/rtos-bridge/ok3588-freertos/dataflow.yml
dora run examples/rtos-bridge/ok3588-freertos/dataflow.yml
```

4. Verify end-to-end behavior:
   - `cmd-tester` streams `cmd_vel` frames and verifies echoed `odom_state` (`vx`/`wz`) plus `rtos_status` reporting `peer_online: true`, `link_state: 1` (`ONLINE`), and advancing `rtos_ticks`.
   - Replace `cmd-tester` with your own controller node to test watchdog timeout behavior: stopping `cmd_vel` for >100 ms trips `WATCHDOG_SAFE_STOP` (`link_state: 2`), invoking `ok3588_on_safe_stop` to zero actuators; resuming `cmd_vel` recovers to `ONLINE`.
   - Restarting the dataflow with `dora run` clears the exit safe-stop latch automatically when `clear_latch_on_start: true` is set (or via `clear_latch_input` if configured).
   - Cold-restarting CPU3 (`amp_cli stop && amp_cli start`) increments `rtos_boot_epoch` and triggers automatic host resynchronization without restarting `dora-rtos-bridge-node`.
