# RTOS Bridge (`dora-node-rtos` & `dora-rtos-bridge-node`)

Dora's RTOS bridge enables mixed-mode deployments where Linux runs high-level perception, planning, and AI nodes in Dora while an isolated RTOS core (AMP / dual-OS on the same SoC) or real-time coprocessor executes deterministic 1 kHz control loops and autonomous hardware watchdogs.

## Architecture

- **`libraries/embedded/dora-node-rtos/`**: `#![no_std]` Rust crate and standalone C99 library (`c/include/dora_rtos.h`, `c/src/dora_rtos.c`, zero `malloc`, ~5–8 KB footprint) implementing the canonical 24-byte wire header (`DRT1`), CRC-16/CCITT-FALSE, lock-free dual SPSC shared-memory rings, shared log ring buffer, and autonomous watchdog FSM.
- **`libraries/extensions/rtos-bridge/`**: Linux Rust bridge library implementing YAML configuration, hybrid Arrow ↔ wire encoding (`bytes` and declarative `pod` fixed structs/arrays), `RtosTransport` (`loopback`, `shm_ring`, `rpmsg`), host heartbeat/clock-sync, and 21-field `rtos_status` telemetry.
- **`binaries/rtos-bridge-node/`**: Standalone daemon-spawnable Dora node configured via `DORA_RTOS_CONFIG` (inline YAML) or `DORA_RTOS_CONFIG_PATH` (file path).

## Supported Hardware & Transports

| Transport (`transport.kind`) | Target Hardware / Topology | Example Boards |
| --- | --- | --- |
| **`shm_ring`** | AMP / Dual-OS on one SoC (Linux + isolated RTOS core sharing a `no-map` DDR carveout) | Forlinx OK3588-C / RK3588 *(hardware-verified)*, RK3576, Zynq UltraScale+, multi-core ARM64 SoCs with PSCI/hypervisor |
| **`rpmsg`** | Heterogeneous SoC with Linux OpenAMP VirtIO (`/dev/rpmsg*`) | NXP i.MX8MP/i.MX93, TI AM62x/AM64x/TDA4, STM32MP1/MP2, RK3588 OpenAMP, openEuler Mica |
| **`loopback`** | In-process `DoraRtosNode` peer (no RTOS hardware required; for simulation and CI) | Any Linux, macOS, or Windows x86_64/ARM64 host |

## Environment Requirements

### Host Side (Linux + Dora)

- **Host OS**: Linux (x86_64 or ARM64 — e.g., Ubuntu 20.04/22.04/24.04, Debian, openEuler Embedded). Standard Linux kernels work; `PREEMPT_RT` is not required on Linux because hard real-time timing runs on the isolated RTOS core.
- **For `shm_ring`**:
  - Device Tree `reserved-memory` (`no-map`) carveout (`>= 128 KiB`; default 64×512B TX/RX rings + 16 KiB log ring use ~82 KiB).
  - Character/misc/UIO device exposing `mmap` over the carveout as Normal Non-Cacheable (`pgprot_writecombine`, recommended) or `Device-nGnRnE` (also safe due to 4-byte aligned volatile copy helpers and non-RMW atomics).
  - Read/write permission for the Dora user (e.g., `udev` rule or `0666`).
  - Optional `map_offset` allows coexisting with an existing AMP loader header at offset `0x0` without modifying the kernel driver.
- **For `rpmsg`**: Linux kernel with `CONFIG_RPMSG_VIRTIO=y` and `CONFIG_RPMSG_CHAR=y` exposing `/dev/rpmsg<N>`.
- **Build & Runtime**: Rust `>= 1.95.0` to build `dora-rtos-bridge-node`. At runtime, `dora-rtos-bridge-node` is a single native binary with no Python/PyArrow dependency (other nodes in the dataflow can still be Rust, Python, or C++).

### RTOS / Embedded Core Side

- **RTOS / Firmware**: FreeRTOS *(verified V11.1.0+ on OK3588-C)*, Zephyr, RT-Thread, UniProton, Embassy (Rust), or bare-metal superloop.
- **Architecture**: Little-endian CPU (AArch64 Cortex-A, ARM Cortex-M/R, RISC-V, x86).
- **C99 SDK (`dora_rtos.h` / `dora_rtos.c`)**:
  - GCC or Clang with `-std=c99` and `__atomic_load_n` / `__atomic_store_n` builtins (e.g., `aarch64-linux-gnu-gcc`, `aarch64-none-elf-gcc`, `arm-none-eabi-gcc`, `riscv64-unknown-elf-gcc`).
  - Freestanding headers only (`<stdint.h>`, `<stddef.h>`, `<stdbool.h>`, `<string.h>`), zero `malloc`, zero `stdio`.
- **Rust `#![no_std]` SDK (`dora-node-rtos`)**: `rustc >= 1.95.0` with the matching bare-metal target; zero `std`/`alloc` dependencies.
- **Memory & Clock**:
  - On AMP `shm_ring`, map the shared DDR window as **Normal Non-Cacheable Inner-Shareable** in the RTOS MMU/MPU (matching Linux `pgprot_writecombine`).
  - Provide a local monotonic counter/tick (e.g., ARM `CNTVCT_EL0`, Cortex-M SysTick/DWT) to drive `dora_rtos_tick()` for the autonomous watchdog.

## Safety & Watchdog Semantics

- **User-port refresh by default (`heartbeat_refreshes_watchdog: false`)**: Only valid user ports (`port_id >= 16`) refresh the watchdog timer and drive `INIT -> ONLINE` or timeout recovery. Management ports (`PORT_STATE_REQ`, `PORT_WATCHDOG_CFG`) never refresh or recover the watchdog, so a crashed Linux controller node still trips `WATCHDOG_SAFE_STOP` on the RTOS core even if the bridge stays alive.
- **Firmware-enforced safety bounds**: The firmware's `dora_rtos_node_init()` / `WatchdogFsm::new()` values act as hard safety bounds. Host `PORT_WATCHDOG_CFG` messages may tighten `watchdog_timeout_ms` / `stale_cmd_ms` or increase `recovery_frames`, but can never disable or loosen them past the firmware's configured bounds, nor enable `heartbeat_refreshes_watchdog` without explicit firmware opt-in (`dora_rtos_node_set_allow_heartbeat_refresh(node, true)` / `set_allow_heartbeat_refresh(true)`).
- **CRC enforcement on real transports**: `safety.crc: true` is required for `shm_ring` and `rpmsg` transports to match the default `require_crc = true` policy on both C99 and Rust RTOS peers.
- **Explicit latched `PORT_SAFE_STOP` and controlled restart**: When Dora stops the dataflow (`Event::Stop`), `dora-rtos-bridge-node` halts user TX and heartbeats first, then transmits `PORT_SAFE_STOP`. The RTOS enters `WATCHDOG_SAFE_STOP` and latches against all user frames (including host reconnect frames carrying `FLAG_RESET_SEQ`, which only reset the sequence baseline) until explicitly cleared via `PORT_WATCHDOG_CFG` (`WDG_CFG_CLEAR_SAFE_STOP_LATCH`) or an RTOS reboot. In `dora-rtos-bridge-node`, operators can clear the latch without rebooting the RTOS core either automatically on a controlled restart (`safety.clear_latch_on_start: true`) or at runtime via the top-level `clear_latch_input` key (see [bring-up step 4](#new-board-bring-up-checklist)).
- **Cold-boot resynchronization**: On RTOS reboot, `dora_rtos_shm_init` clears `magic`, increments `rtos_boot_epoch`, resets rings, and publishes `magic = 0x44525348` (`"DRSH"`) last. `ShmRingTransport` takes double-read consistent header snapshots, treats missing `magic` as transient `PeerOffline` (emitting `rtos_status` with `peer_online: false`), and automatically re-syncs when the new epoch appears. On Linux, `ShmRingTransport` locks only `[map_offset, map_offset + map_size)` via `F_OFD_SETLK` so multiple bridges mapping disjoint slices of a shared carveout device can run side by side.

## New-Board Bring-Up Checklist

1. **Test locally in loopback mode first** (no board required):
   ```bash
   dora build examples/rtos-bridge/dataflow-loopback.yml
   dora run examples/rtos-bridge/dataflow-loopback.yml --stop-after 3s
   ```
2. **Prepare the host transport**:
   - `shm_ring`: Reserve `>= 128 KiB` `no-map` DDR in Linux DTB, map it via your AMP/UIO driver as `pgprot_writecombine`, and verify read/write device permissions.
   - `rpmsg`: Verify `/dev/rpmsg<N>` appears when your remote core boots.
3. **Integrate `dora-node-rtos` into your RTOS firmware**:
   - Add `libraries/embedded/dora-node-rtos/c/include/dora_rtos.h` and `c/src/dora_rtos.c` (or depend on the `#![no_std]` Rust crate `dora-node-rtos`).
   - Map the SHM carveout as Non-Cacheable Inner-Shareable on the RTOS core.
   - Call `dora_rtos_shm_init()` → `dora_rtos_node_init()` (passing your `on_safe_stop` actuator-zeroing callback), poll user ports with `dora_rtos_poll_input()`, publish telemetry with `dora_rtos_send_output()`, and call `dora_rtos_tick()` from a high-priority watchdog task.
   - **Serialize `dora_rtos_node_t` access**: `dora_rtos_node_t` is **not** internally synchronized. All RTOS-side calls on a single `dora_rtos_node_t` (`dora_rtos_poll_input()`, `dora_rtos_send_output()`, `dora_rtos_tick()`, `dora_rtos_get_snapshot()`) must be serialized by the firmware (e.g., called from a single task or wrapped in `taskENTER_CRITICAL()`/`taskEXIT_CRITICAL()` or a mutex).
   - See [examples/rtos-bridge/ok3588-freertos/rtos_app.c](../examples/rtos-bridge/ok3588-freertos/rtos_app.c) for a complete reference.
4. **Write your bridge YAML configuration**:
   - Configure `transport`, `safety`, `status_output: rtos_status`, and `inputs`/`outputs` (`port_id >= 16`, `encoding: bytes` or `encoding: pod` with `packed: true|false` and field list).
   - With the default `safe_stop_on_exit: true`, a stopped dataflow leaves the RTOS core latched. To let controlled restarts resume without rebooting it, set `safety.clear_latch_on_start: true`, or unlatch at runtime with `clear_latch_input: <dora_id>`. `clear_latch_input` is a top-level key next to `status_output`; under `safety:` it is rejected as an unknown field and the bridge fails to start. List the same `<dora_id>` in the node's dora `inputs:` so a trigger message can reach it.
   - See [examples/rtos-bridge/ok3588-freertos/dataflow.yml](../examples/rtos-bridge/ok3588-freertos/dataflow.yml) for a complete reference configuration with a bring-up `cmd_vel` producer wired in.
5. **Verify on hardware**:
   - Build release binary: `cargo build --release -p dora-rtos-bridge-node`.
   - Confirm `rtos_status` reports `peer_online: true`, `link_state: 1` (`ONLINE`), and advancing `rtos_ticks`.
   - Verify closed-loop frame delivery with 0 CRC errors and 0 drops.
   - Stop user input for `> watchdog_timeout_ms` and confirm `WATCHDOG_SAFE_STOP` (`link_state: 2`) fires autonomously and recovers cleanly when valid input resumes.
   - Power-cycle or hot-reload the RTOS core and confirm `rtos_boot_epoch` increments and the bridge re-syncs without restarting.
