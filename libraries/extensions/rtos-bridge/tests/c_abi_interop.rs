//! Cross-process C99 ↔ Rust shared-memory interop test.
//!
//! Compiles `libraries/embedded/dora-node-rtos/c/src/dora_rtos.c` with a C99
//! simulated RTOS child process attached to a temp `mmap` SHM file at
//! `map_offset = 0x10000`, connects Rust `RtosBridge<ShmRingTransport>`, and
//! verifies closed-loop POD exchange, CRC rejection, autonomous watchdog trip &
//! recovery, latched `PORT_SAFE_STOP`, and C->Rust `ByteLogRing` log draining.

#![cfg(unix)]

use arrow::array::{Array, ArrayRef, Float32Array, StructArray, UInt32Array, UInt64Array};
use arrow::datatypes::{DataType, Field, Fields};
use dora_node_rtos::wire::{FLAG_HAS_CRC, FrameHeader, encode_frame};
use dora_rtos_bridge::bridge::{BridgeEvent, RtosBridge};
use dora_rtos_bridge::config::parse_config_yaml;
use dora_rtos_bridge::transport::{RtosTransport, ShmRingTransport};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tempfile::{NamedTempFile, TempDir};

const MAP_OFFSET: usize = 0x10000;
const MAP_SIZE: usize = 0x1F0000;

const C_RTOS_SIM_SRC: &str = r#"
#define _POSIX_C_SOURCE 200809L
#include "dora_rtos.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void handle_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0ULL;
    }
    return ((uint64_t)ts.tv_sec * 1000000000ULL) + (uint64_t)ts.tv_nsec;
}

static uint32_t read_le32_bytes(const uint8_t *p) {
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void write_le32_bytes(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void write_le64_bytes(uint8_t *p, uint64_t v) {
    for (size_t i = 0U; i < 8U; i++) {
        p[i] = (uint8_t)((v >> (8U * i)) & 0xFFU);
    }
}

static float read_le_f32(const uint8_t *p) {
    uint32_t bits = read_le32_bytes(p);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static void write_le_f32(uint8_t *p, float val) {
    uint32_t bits = 0U;
    memcpy(&bits, &val, sizeof(bits));
    write_le32_bytes(p, bits);
}

typedef struct {
    dora_rtos_node_t *node;
    float vx;
    float wz;
    uint64_t rtos_ticks;
    uint64_t last_odom_tx_ns;
} sim_actuators_t;

static void send_odom(sim_actuators_t *sim, uint64_t now_ns) {
    uint8_t payload[16];
    write_le_f32(payload + 0, sim->vx);
    write_le_f32(payload + 4, sim->wz);
    write_le64_bytes(payload + 8, sim->rtos_ticks);
    (void)dora_rtos_send_output(sim->node, 17U, payload, (uint16_t)sizeof(payload), now_ns);
    sim->last_odom_tx_ns = now_ns;
}

static void on_safe_stop(void *user_ctx) {
    sim_actuators_t *sim = (sim_actuators_t *)user_ctx;
    sim->vx = 0.0f;
    sim->wz = 0.0f;
    dora_rtos_log(sim->node, "C99 RTOS WATCHDOG_SAFE_STOP\n");
    send_odom(sim, monotonic_ns());
}

int main(int argc, char **argv) {
    if (argc != 4) {
        fprintf(stderr, "usage: %s <shm_path> <map_offset> <map_size>\n", argv[0]);
        return 2;
    }

    const char *shm_path = argv[1];
    unsigned long long map_offset_ull = strtoull(argv[2], NULL, 0);
    unsigned long long map_size_ull = strtoull(argv[3], NULL, 0);
    off_t map_offset = (off_t)map_offset_ull;
    size_t map_size = (size_t)map_size_ull;

    signal(SIGTERM, handle_sig);
    signal(SIGINT, handle_sig);

    int fd = open(shm_path, O_RDWR);
    if (fd < 0) {
        perror("open");
        return 3;
    }

    void *mapped = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, map_offset);
    close(fd);
    if (mapped == MAP_FAILED) {
        perror("mmap");
        return 4;
    }

    dora_rtos_shm_ctx_t shm;
    int rc = dora_rtos_shm_init(
        &shm,
        mapped,
        (uint32_t)map_size,
        DORA_RTOS_DEFAULT_SLOT_COUNT,
        DORA_RTOS_DEFAULT_SLOT_STRIDE,
        DORA_RTOS_DEFAULT_LOG_CAPACITY,
        "C99-Sim-RTOS"
    );
    if (rc != DORA_RTOS_OK) {
        fprintf(stderr, "dora_rtos_shm_init failed: %d\n", rc);
        munmap(mapped, map_size);
        return 5;
    }

    dora_rtos_node_t node;
    sim_actuators_t sim;
    memset(&sim, 0, sizeof(sim));
    sim.node = &node;

    rc = dora_rtos_node_init(&node, &shm, 100U, 0U, 1U, on_safe_stop, &sim);
    if (rc != DORA_RTOS_OK) {
        fprintf(stderr, "dora_rtos_node_init failed: %d\n", rc);
        munmap(mapped, map_size);
        return 6;
    }

    dora_rtos_log(&node, "C99 RTOS simulator ready\n");

    uint64_t start_ns = monotonic_ns();
    uint64_t last_tick_ns = start_ns;
    sim.last_odom_tx_ns = start_ns;

    uint8_t rx_payload[512];
    struct timespec sleep_req;
    sleep_req.tv_sec = 0;
    sleep_req.tv_nsec = 150000L; /* 150 us */

    while (!g_stop) {
        uint64_t now_ns = monotonic_ns();
        uint16_t port_id = 0U;
        uint32_t seq = 0U;
        uint64_t ts_ns = 0ULL;
        uint16_t rx_len = 0U;
        bool did_work = false;

        for (;;) {
            uint32_t prev_state = node.state;
            int prc = dora_rtos_poll_input(
                &node,
                now_ns,
                &port_id,
                &seq,
                &ts_ns,
                rx_payload,
                (uint16_t)sizeof(rx_payload),
                &rx_len
            );
            if (prc <= 0) {
                break;
            }
            did_work = true;
            if (port_id == 16U && rx_len == 8U) {
                sim.vx = read_le_f32(rx_payload + 0);
                sim.wz = read_le_f32(rx_payload + 4);
                if (prev_state != DORA_RTOS_STATE_ONLINE && node.state == DORA_RTOS_STATE_ONLINE) {
                    dora_rtos_log(&node, "C99 RTOS ONLINE\n");
                }
                send_odom(&sim, now_ns);
            } else if (port_id == 30U) {
                g_stop = 1;
                break;
            }
        }

        if (now_ns >= last_tick_ns + 1000000ULL) {
            sim.rtos_ticks += 1ULL;
            last_tick_ns = now_ns;
            (void)dora_rtos_tick(&node, now_ns, sim.rtos_ticks, 1200U);
        }

        if (node.valid_frames > 0U && (now_ns >= sim.last_odom_tx_ns + 30000000ULL)) {
            send_odom(&sim, now_ns);
        }

        if (!did_work) {
            nanosleep(&sleep_req, NULL);
        }
    }

    munmap(mapped, map_size);
    return 0;
}
"#;

struct ChildGuard(Option<Child>);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        if let Some(mut child) = self.0.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

fn require_c_compiler() -> String {
    if let Ok(cc) = std::env::var("CC")
        && !cc.trim().is_empty()
        && Command::new(&cc).arg("--version").output().is_ok()
    {
        return cc;
    }
    for candidate in ["cc", "clang", "gcc"] {
        if Command::new(candidate).arg("--version").output().is_ok() {
            return candidate.to_string();
        }
    }
    panic!(
        "c_abi_interop requires a C99 compiler on Unix ($CC, cc, clang, or gcc), but none was found"
    );
}

fn compile_c_simulator(cc: &str, dir: &Path) -> PathBuf {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let c_dir = manifest_dir.join("../../embedded/dora-node-rtos/c");
    let c_include = c_dir.join("include");
    let c_src = c_dir.join("src/dora_rtos.c");

    let sim_src = dir.join("rtos_sim.c");
    let sim_bin = dir.join("rtos_sim");
    std::fs::write(&sim_src, C_RTOS_SIM_SRC).expect("write rtos_sim.c");

    let output = Command::new(cc)
        .args(["-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-I"])
        .arg(&c_include)
        .arg(&sim_src)
        .arg(&c_src)
        .arg("-o")
        .arg(&sim_bin)
        .output()
        .expect("invoke C compiler");
    assert!(
        output.status.success(),
        "C99 simulator compilation failed:\nstdout:\n{}\nstderr:\n{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    sim_bin
}

fn make_cmd_vel_arrow(vx: f32, wz: f32) -> ArrayRef {
    let fields = Fields::from(vec![
        Field::new("vx", DataType::Float32, false),
        Field::new("wz", DataType::Float32, false),
    ]);
    Arc::new(StructArray::new(
        fields,
        vec![
            Arc::new(Float32Array::from(vec![vx])),
            Arc::new(Float32Array::from(vec![wz])),
        ],
        None,
    ))
}

fn extract_odom(arr: &dyn Array) -> (f32, f32, u64) {
    let st = arr.as_any().downcast_ref::<StructArray>().expect("struct");
    let vx = st
        .column_by_name("vx")
        .unwrap()
        .as_any()
        .downcast_ref::<Float32Array>()
        .unwrap()
        .value(0);
    let wz = st
        .column_by_name("wz")
        .unwrap()
        .as_any()
        .downcast_ref::<Float32Array>()
        .unwrap()
        .value(0);
    let ticks = st
        .column_by_name("rtos_ticks")
        .unwrap()
        .as_any()
        .downcast_ref::<UInt64Array>()
        .unwrap()
        .value(0);
    (vx, wz, ticks)
}

fn status_u32(st: &StructArray, col: &str) -> u32 {
    st.column_by_name(col)
        .unwrap_or_else(|| panic!("missing column {col}"))
        .as_any()
        .downcast_ref::<UInt32Array>()
        .unwrap_or_else(|| panic!("column {col} not UInt32"))
        .value(0)
}

fn status_u64(st: &StructArray, col: &str) -> u64 {
    st.column_by_name(col)
        .unwrap_or_else(|| panic!("missing column {col}"))
        .as_any()
        .downcast_ref::<UInt64Array>()
        .unwrap_or_else(|| panic!("column {col} not UInt64"))
        .value(0)
}

fn poll_until<F>(
    bridge: &mut RtosBridge<ShmRingTransport>,
    logs: &mut Vec<String>,
    timeout: Duration,
    mut pred: F,
) where
    F: FnMut(&[BridgeEvent]) -> bool,
{
    let deadline = Instant::now() + timeout;
    loop {
        let events = bridge.poll_once().expect("poll_once");
        for ev in &events {
            if let BridgeEvent::RtosLog(line) = ev {
                logs.push(line.clone());
            }
        }
        if pred(&events) {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for expected bridge event (logs so far: {logs:?})"
        );
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn query_status(
    bridge: &mut RtosBridge<ShmRingTransport>,
    logs: &mut Vec<String>,
) -> (u32, u32, u32, u32, u64) {
    bridge.request_state().expect("request_state");
    let mut result = None;
    poll_until(bridge, logs, Duration::from_secs(2), |events| {
        for ev in events {
            if let BridgeEvent::Status(arr) = ev {
                let st = arr
                    .as_any()
                    .downcast_ref::<StructArray>()
                    .expect("status StructArray");
                result = Some((
                    status_u32(st, "link_state"),
                    status_u32(st, "bad_crc_frames"),
                    status_u32(st, "watchdog_trips"),
                    status_u32(st, "recoveries"),
                    status_u64(st, "host_crc_errors"),
                ));
            }
        }
        result.is_some()
    });
    result.unwrap()
}

#[test]
fn c99_rust_cross_process_shm_interop() {
    let cc = require_c_compiler();

    let tmp_dir = TempDir::new().expect("tempdir");
    let sim_bin = compile_c_simulator(&cc, tmp_dir.path());

    let shm_file = NamedTempFile::new().expect("shm tempfile");
    shm_file
        .as_file()
        .set_len((MAP_OFFSET + MAP_SIZE) as u64)
        .expect("truncate shm file");

    let yaml = format!(
        r#"
transport:
  kind: shm_ring
  device: {}
  map_size: {}
  map_offset: {}
safety:
  watchdog_timeout_ms: 100
  heartbeat_refreshes_watchdog: false
status_output: rtos_status
inputs:
  - dora_id: cmd_vel
    port_id: 16
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
outputs:
  - dora_id: odom_state
    port_id: 17
    encoding: pod
    packed: true
    fields:
      - {{ name: vx, type: f32 }}
      - {{ name: wz, type: f32 }}
      - {{ name: rtos_ticks, type: u64 }}
"#,
        shm_file.path().display(),
        MAP_SIZE,
        MAP_OFFSET
    );
    let cfg = parse_config_yaml(&yaml).expect("parse interop config");
    let tp = ShmRingTransport::open(shm_file.path(), MAP_SIZE, MAP_OFFSET).expect("open shm");
    let mut bridge = RtosBridge::new(cfg, tp).expect("bridge new");

    let child = Command::new(&sim_bin)
        .arg(shm_file.path())
        .arg(format!("0x{MAP_OFFSET:x}"))
        .arg(format!("0x{MAP_SIZE:x}"))
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn C99 RTOS simulator");
    let _child_guard = ChildGuard(Some(child));

    let mut logs = Vec::new();
    poll_until(&mut bridge, &mut logs, Duration::from_secs(5), |events| {
        events
            .iter()
            .any(|e| matches!(e, BridgeEvent::PeerEpochChanged(1)))
    });

    // 1. 1,000 closed-loop POD frames (cmd_vel -> odom_state) with 0% loss and 0 CRC errors.
    let mut received_count = 0usize;
    for i in 0..1000u32 {
        let vx = (i as f32) * 0.01 + 0.5;
        let wz = -((i as f32) * 0.005);
        bridge
            .send_user_arrow("cmd_vel", make_cmd_vel_arrow(vx, wz).as_ref())
            .expect("send cmd_vel");
        let mut matched = false;
        poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
            for ev in events {
                if let BridgeEvent::UserOutput { dora_id, array } = ev
                    && dora_id == "odom_state"
                {
                    let (rx_vx, rx_wz, _) = extract_odom(array.as_ref());
                    if (rx_vx - vx).abs() < 1e-6 && (rx_wz - wz).abs() < 1e-6 {
                        matched = true;
                        received_count += 1;
                    }
                }
            }
            matched
        });
    }
    assert_eq!(received_count, 1000);
    let (link_state, bad_crc, _, _, host_crc_err) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state, 1); // ONLINE
    assert_eq!(bad_crc, 0);
    assert_eq!(host_crc_err, 0);

    // 2. Inject 5 CRC-corrupted raw frames -> bad_crc_frames == 5 without altering odom_state.
    bridge
        .send_user_arrow("cmd_vel", make_cmd_vel_arrow(1.25, -0.5).as_ref())
        .expect("set baseline cmd_vel");
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        events.iter().any(|e| {
            matches!(
                e,
                BridgeEvent::UserOutput { dora_id, array }
                    if dora_id == "odom_state"
                    && (extract_odom(array.as_ref()).0 - 1.25).abs() < 1e-6
            )
        })
    });

    let mut bad_payload = [0u8; 8];
    bad_payload[..4].copy_from_slice(&99.0f32.to_le_bytes());
    bad_payload[4..8].copy_from_slice(&99.0f32.to_le_bytes());
    let mut raw_frame = [0u8; 64];
    for seq in 10_000..10_005u32 {
        let hdr = FrameHeader::new(16, seq, 0, FLAG_HAS_CRC, 123_456);
        let n = encode_frame(&hdr, &bad_payload, &mut raw_frame).expect("encode bad frame");
        raw_frame[n - 1] ^= 0xFF;
        bridge
            .transport_mut()
            .send_raw(&raw_frame[..n])
            .expect("inject bad crc");
    }

    // Wait for periodic idle odom_state (~30 ms) to observe actuator state remained (1.25, -0.5).
    std::thread::sleep(Duration::from_millis(45));
    let mut saw_unchanged_odom = false;
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        for ev in events {
            if let BridgeEvent::UserOutput { dora_id, array } = ev
                && dora_id == "odom_state"
            {
                let (vx, wz, _) = extract_odom(array.as_ref());
                assert!((vx - 1.25).abs() < 1e-6, "corrupted frame altered vx={vx}");
                assert!((wz + 0.5).abs() < 1e-6, "corrupted frame altered wz={wz}");
                saw_unchanged_odom = true;
            }
        }
        saw_unchanged_odom
    });
    let (_, bad_crc2, _, _, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(bad_crc2, 5);

    // 3. 150 ms silence trips C-side 100 ms WATCHDOG_SAFE_STOP (vx=0, wz=0, watchdog_trips >= 1).
    std::thread::sleep(Duration::from_millis(150));
    let (link_state3, _, trips3, _, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state3, 2); // WATCHDOG_SAFE_STOP
    assert!(trips3 >= 1);
    let mut saw_zero_odom = false;
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        for ev in events {
            if let BridgeEvent::UserOutput { dora_id, array } = ev
                && dora_id == "odom_state"
            {
                let (vx, wz, _) = extract_odom(array.as_ref());
                if vx == 0.0 && wz == 0.0 {
                    saw_zero_odom = true;
                }
            }
        }
        saw_zero_odom
    });

    // 4. Resuming valid cmd_vel recovers ONLINE (recoveries >= 1).
    bridge
        .send_user_arrow("cmd_vel", make_cmd_vel_arrow(2.5, -1.25).as_ref())
        .expect("send recovery cmd_vel");
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        events.iter().any(|e| {
            matches!(
                e,
                BridgeEvent::UserOutput { dora_id, array }
                    if dora_id == "odom_state"
                    && (extract_odom(array.as_ref()).0 - 2.5).abs() < 1e-6
            )
        })
    });
    let (link_state4, _, _, recoveries4, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state4, 1); // ONLINE
    assert!(recoveries4 >= 1);

    // 5. Explicit send_safe_stop() latches WATCHDOG_SAFE_STOP until CLEAR_SAFE_STOP_LATCH.
    bridge.send_safe_stop().expect("send_safe_stop");
    // Poll for PORT_STATE_RSP (link_state == 2) to flush any pre-stop periodic odom_state frames.
    let (link_state_stopped, _, _, _, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state_stopped, 2); // WATCHDOG_SAFE_STOP
    bridge
        .send_user_arrow("cmd_vel", make_cmd_vel_arrow(4.0, 2.0).as_ref())
        .expect("send cmd_vel while latched");
    std::thread::sleep(Duration::from_millis(45));
    let mut saw_latched_zero = false;
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        for ev in events {
            if let BridgeEvent::UserOutput { dora_id, array } = ev
                && dora_id == "odom_state"
            {
                let (vx, wz, _) = extract_odom(array.as_ref());
                assert_eq!(vx, 0.0, "latched safe_stop must keep vx=0, got {vx}");
                assert_eq!(wz, 0.0, "latched safe_stop must keep wz=0, got {wz}");
                saw_latched_zero = true;
            }
        }
        saw_latched_zero
    });
    let (link_state5, _, _, _, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state5, 2);

    // Clear latch via PORT_WATCHDOG_CFG(clear_latch = true) and verify recovery.
    bridge
        .send_watchdog_cfg(true, false)
        .expect("clear safe_stop latch");
    bridge
        .send_user_arrow("cmd_vel", make_cmd_vel_arrow(4.0, 2.0).as_ref())
        .expect("send unlatched cmd_vel");
    poll_until(&mut bridge, &mut logs, Duration::from_secs(2), |events| {
        events.iter().any(|e| {
            matches!(
                e,
                BridgeEvent::UserOutput { dora_id, array }
                    if dora_id == "odom_state"
                    && (extract_odom(array.as_ref()).0 - 4.0).abs() < 1e-6
            )
        })
    });
    let (link_state6, _, _, _, _) = query_status(&mut bridge, &mut logs);
    assert_eq!(link_state6, 1);

    // 6. Rust drain_logs() received strings written by C dora_rtos_log().
    let joined_logs = logs.join("\n");
    assert!(
        joined_logs.contains("C99 RTOS simulator ready"),
        "expected boot log in {joined_logs:?}"
    );
    assert!(
        joined_logs.contains("C99 RTOS WATCHDOG_SAFE_STOP"),
        "expected safe stop log in {joined_logs:?}"
    );
}
