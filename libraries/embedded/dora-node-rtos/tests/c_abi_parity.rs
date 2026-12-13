#![cfg(unix)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use std::time::{SystemTime, UNIX_EPOCH};

use dora_node_rtos::ring::{ByteLogRing, RingPopError, SpscControlBlock, SpscSlotRing};
use dora_node_rtos::shm::{
    DEFAULT_LOG_CAPACITY, DEFAULT_SLOT_COUNT, DEFAULT_SLOT_STRIDE, DoraRtosShmHeader, SHM_MAGIC,
    SHM_VERSION, validate_shm_header,
};
use dora_node_rtos::watchdog::{DoraRtosStateSnapshot, LinkState};
use dora_node_rtos::wire::{
    FLAG_HAS_CRC, FLAG_RESET_SEQ, FLAG_SAFE_STOP, FRAME_MAGIC, FrameHeader, HeartbeatPayload,
    PORT_HEARTBEAT, PORT_SAFE_STOP, PORT_STATE_REQ, PORT_STATE_RSP, PORT_USER_BASE,
    PORT_WATCHDOG_CFG, PROTO_VERSION, WDG_CFG_CLEAR_SAFE_STOP_LATCH, WDG_CFG_HEARTBEAT_REFRESHES,
    WDG_CFG_RESET_STATS, WatchdogCfgPayload, crc16_ccitt, decode_frame, encode_frame,
};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(prefix: &str) -> Self {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let seq = TEMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "dora_rtos_{prefix}_{}_{}_{}",
            std::process::id(),
            nanos,
            seq
        ));
        fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[repr(C, align(64))]
struct AlignedBuf<const N: usize>([u8; N]);

fn crate_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn c_include_dir() -> PathBuf {
    crate_dir().join("c").join("include")
}

fn c_header_path() -> PathBuf {
    c_include_dir().join("dora_rtos.h")
}

fn c_source_path() -> PathBuf {
    crate_dir().join("c").join("src").join("dora_rtos.c")
}

fn strip_c_comments(src: &str) -> String {
    let bytes = src.as_bytes();
    let mut out = String::with_capacity(src.len());
    let mut i = 0;
    while i < bytes.len() {
        if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                if bytes[i] == b'\n' {
                    out.push('\n');
                }
                i += 1;
            }
            i = (i + 2).min(bytes.len());
        } else if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'/' {
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
        } else {
            out.push(bytes[i] as char);
            i += 1;
        }
    }
    out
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
        "c_abi_parity requires a C99 compiler on Unix ($CC, cc, clang, or gcc), but none was found"
    );
}

fn compile_c_object(cc: &str, out_obj: &Path, extra_defs: &[&str]) {
    let src = c_source_path();
    let inc = c_include_dir();
    assert!(src.exists(), "missing C source: {}", src.display());
    assert!(
        c_header_path().exists(),
        "missing C header: {}",
        c_header_path().display()
    );

    let mut cmd = Command::new(cc);
    cmd.arg("-std=c99")
        .arg("-Wall")
        .arg("-Wextra")
        .arg("-Werror")
        .arg("-I")
        .arg(&inc);
    for def in extra_defs {
        cmd.arg(def);
    }
    cmd.arg("-c").arg(&src).arg("-o").arg(out_obj);

    let output = cmd.output().expect("failed to invoke host C compiler");
    assert!(
        output.status.success(),
        "{cc} -c failed (status {:?}):\nstdout:\n{}\nstderr:\n{}",
        output.status.code(),
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );
}

fn compile_and_link_harness(cc: &str, dir: &Path, harness_src: &str) -> PathBuf {
    let obj_path = dir.join("dora_rtos.o");
    compile_c_object(cc, &obj_path, &[]);

    let harness_c = dir.join("harness.c");
    fs::write(&harness_c, harness_src).expect("write harness.c");
    let bin_path = dir.join("harness");

    let output = Command::new(cc)
        .arg("-std=c99")
        .arg("-Wall")
        .arg("-Wextra")
        .arg("-Werror")
        .arg("-I")
        .arg(c_include_dir())
        .arg(&harness_c)
        .arg(&obj_path)
        .arg("-o")
        .arg(&bin_path)
        .output()
        .expect("failed to invoke host C linker");

    assert!(
        output.status.success(),
        "{cc} link failed (status {:?}):\nstdout:\n{}\nstderr:\n{}",
        output.status.code(),
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr),
    );

    bin_path
}

#[test]
fn c_sources_compile_freestanding_and_avoid_rmw_and_heap() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("freestanding");
    let obj_default = tmp.path().join("dora_rtos.o");
    compile_c_object(&cc, &obj_default, &[]);

    // Also verify DORA_RTOS_DMB() is cleanly overridable by a board header / -D flag.
    let obj_override = tmp.path().join("dora_rtos_dmb.o");
    compile_c_object(
        &cc,
        &obj_override,
        &["-DDORA_RTOS_DMB()=__sync_synchronize()"],
    );

    let hdr_text =
        strip_c_comments(&fs::read_to_string(c_header_path()).expect("read dora_rtos.h"));
    let src_text =
        strip_c_comments(&fs::read_to_string(c_source_path()).expect("read dora_rtos.c"));

    for (label, text) in [("dora_rtos.h", &hdr_text), ("dora_rtos.c", &src_text)] {
        for forbidden in [
            "malloc",
            "calloc",
            "realloc",
            "printf",
            "stdio.h",
            "stdlib.h",
            "__atomic_fetch_",
            "__sync_fetch_",
            "__atomic_compare_exchange",
            "__atomic_exchange",
            "__sync_val_compare_and_swap",
            "__sync_bool_compare_and_swap",
        ] {
            assert!(
                !text.contains(forbidden),
                "{label} must not contain `{forbidden}`"
            );
        }
    }
}

#[test]
fn abi_struct_sizes_offsets_and_constants_match_rust() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("abi_layout");
    let harness_src = r#"
#include <stdio.h>
#include <stddef.h>
#include "dora_rtos.h"

int main(void) {
    printf("FRAME_HDR %zu %zu %zu %zu %zu %zu %zu %zu\n",
        sizeof(dora_rtos_frame_hdr_t),
        offsetof(dora_rtos_frame_hdr_t, magic),
        offsetof(dora_rtos_frame_hdr_t, version),
        offsetof(dora_rtos_frame_hdr_t, port_id),
        offsetof(dora_rtos_frame_hdr_t, seq),
        offsetof(dora_rtos_frame_hdr_t, payload_len),
        offsetof(dora_rtos_frame_hdr_t, flags),
        offsetof(dora_rtos_frame_hdr_t, ts_ns));

    printf("SHM_HDR %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu\n",
        sizeof(dora_rtos_shm_hdr_t),
        offsetof(dora_rtos_shm_hdr_t, magic),
        offsetof(dora_rtos_shm_hdr_t, version),
        offsetof(dora_rtos_shm_hdr_t, region_size),
        offsetof(dora_rtos_shm_hdr_t, flags),
        offsetof(dora_rtos_shm_hdr_t, tx_ring_offset),
        offsetof(dora_rtos_shm_hdr_t, tx_slot_count),
        offsetof(dora_rtos_shm_hdr_t, tx_slot_stride),
        offsetof(dora_rtos_shm_hdr_t, rx_ring_offset),
        offsetof(dora_rtos_shm_hdr_t, rx_slot_count),
        offsetof(dora_rtos_shm_hdr_t, rx_slot_stride),
        offsetof(dora_rtos_shm_hdr_t, log_ring_offset),
        offsetof(dora_rtos_shm_hdr_t, log_ring_capacity),
        offsetof(dora_rtos_shm_hdr_t, rtos_state),
        offsetof(dora_rtos_shm_hdr_t, rtos_boot_epoch),
        offsetof(dora_rtos_shm_hdr_t, rtos_ticks),
        offsetof(dora_rtos_shm_hdr_t, heartbeat_ts_ns),
        offsetof(dora_rtos_shm_hdr_t, tick_jitter_min_ns),
        offsetof(dora_rtos_shm_hdr_t, tick_jitter_max_ns),
        offsetof(dora_rtos_shm_hdr_t, tick_jitter_last_ns),
        offsetof(dora_rtos_shm_hdr_t, reserved0),
        offsetof(dora_rtos_shm_hdr_t, banner));

    printf("SPSC_CTRL %zu %zu %zu %zu %zu\n",
        sizeof(dora_rtos_spsc_ctrl_t),
        offsetof(dora_rtos_spsc_ctrl_t, head),
        offsetof(dora_rtos_spsc_ctrl_t, tail),
        offsetof(dora_rtos_spsc_ctrl_t, drops),
        offsetof(dora_rtos_spsc_ctrl_t, reserved));

    printf("SNAPSHOT %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu %zu\n",
        sizeof(dora_rtos_state_snapshot_t),
        offsetof(dora_rtos_state_snapshot_t, link_state),
        offsetof(dora_rtos_state_snapshot_t, watchdog_timeout_ms),
        offsetof(dora_rtos_state_snapshot_t, stale_cmd_ms),
        offsetof(dora_rtos_state_snapshot_t, valid_frames),
        offsetof(dora_rtos_state_snapshot_t, bad_crc_frames),
        offsetof(dora_rtos_state_snapshot_t, seq_gaps),
        offsetof(dora_rtos_state_snapshot_t, stale_frames),
        offsetof(dora_rtos_state_snapshot_t, watchdog_trips),
        offsetof(dora_rtos_state_snapshot_t, recoveries),
        offsetof(dora_rtos_state_snapshot_t, last_rx_seq),
        offsetof(dora_rtos_state_snapshot_t, last_recovery_us),
        offsetof(dora_rtos_state_snapshot_t, tick_jitter_max_ns),
        offsetof(dora_rtos_state_snapshot_t, rtos_ticks),
        offsetof(dora_rtos_state_snapshot_t, tx_drops),
        offsetof(dora_rtos_state_snapshot_t, rx_drops));

    printf("WDG_CFG %zu %zu %zu %zu %zu\n",
        sizeof(dora_rtos_watchdog_cfg_t),
        offsetof(dora_rtos_watchdog_cfg_t, watchdog_timeout_ms),
        offsetof(dora_rtos_watchdog_cfg_t, stale_cmd_ms),
        offsetof(dora_rtos_watchdog_cfg_t, flags),
        offsetof(dora_rtos_watchdog_cfg_t, recovery_frames));

    printf("HEARTBEAT %zu %zu %zu\n",
        sizeof(dora_rtos_heartbeat_t),
        offsetof(dora_rtos_heartbeat_t, host_ts_ns),
        offsetof(dora_rtos_heartbeat_t, rtos_ts_ns));

    printf("CONSTS %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
        (unsigned)DORA_RTOS_FRAME_MAGIC,
        (unsigned)DORA_RTOS_PROTO_VERSION,
        (unsigned)DORA_RTOS_PORT_HEARTBEAT,
        (unsigned)DORA_RTOS_PORT_WATCHDOG_CFG,
        (unsigned)DORA_RTOS_PORT_STATE_REQ,
        (unsigned)DORA_RTOS_PORT_STATE_RSP,
        (unsigned)DORA_RTOS_PORT_SAFE_STOP,
        (unsigned)DORA_RTOS_PORT_USER_BASE,
        (unsigned)DORA_RTOS_FLAG_HAS_CRC,
        (unsigned)DORA_RTOS_FLAG_RESET_SEQ,
        (unsigned)DORA_RTOS_FLAG_SAFE_STOP,
        (unsigned)DORA_RTOS_WDG_CFG_RESET_STATS,
        (unsigned)DORA_RTOS_WDG_CFG_CLEAR_SAFE_STOP_LATCH,
        (unsigned)DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES,
        (unsigned)DORA_RTOS_SHM_MAGIC,
        (unsigned)DORA_RTOS_SHM_VERSION,
        (unsigned)DORA_RTOS_DEFAULT_SLOT_COUNT,
        (unsigned)DORA_RTOS_DEFAULT_SLOT_STRIDE,
        (unsigned)DORA_RTOS_DEFAULT_LOG_CAPACITY,
        (unsigned)DORA_RTOS_STATE_INIT,
        (unsigned)DORA_RTOS_STATE_ONLINE,
        (unsigned)DORA_RTOS_STATE_WATCHDOG_SAFE_STOP,
        (unsigned)DORA_RTOS_STATE_RECOVERING,
        (unsigned)__alignof__(dora_rtos_spsc_ctrl_t));

    return 0;
}
"#;

    let bin = compile_and_link_harness(&cc, tmp.path(), harness_src);
    let out = Command::new(&bin).output().expect("run layout harness");
    assert!(
        out.status.success(),
        "layout harness failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8(out.stdout).expect("utf8 stdout");

    let parse_nums = |prefix: &str| -> Vec<usize> {
        let line = stdout
            .lines()
            .find(|l| l.starts_with(prefix))
            .unwrap_or_else(|| panic!("missing line `{prefix}` in:\n{stdout}"));
        line.split_whitespace()
            .skip(1)
            .map(|s| s.parse::<usize>().expect("parse usize"))
            .collect()
    };

    assert_eq!(
        parse_nums("FRAME_HDR "),
        vec![
            core::mem::size_of::<FrameHeader>(),
            core::mem::offset_of!(FrameHeader, magic),
            core::mem::offset_of!(FrameHeader, version),
            core::mem::offset_of!(FrameHeader, port_id),
            core::mem::offset_of!(FrameHeader, seq),
            core::mem::offset_of!(FrameHeader, payload_len),
            core::mem::offset_of!(FrameHeader, flags),
            core::mem::offset_of!(FrameHeader, ts_ns),
        ]
    );
    assert_eq!(core::mem::size_of::<FrameHeader>(), 24);

    assert_eq!(
        parse_nums("SHM_HDR "),
        vec![
            core::mem::size_of::<DoraRtosShmHeader>(),
            core::mem::offset_of!(DoraRtosShmHeader, magic),
            core::mem::offset_of!(DoraRtosShmHeader, version),
            core::mem::offset_of!(DoraRtosShmHeader, region_size),
            core::mem::offset_of!(DoraRtosShmHeader, flags),
            core::mem::offset_of!(DoraRtosShmHeader, tx_ring_offset),
            core::mem::offset_of!(DoraRtosShmHeader, tx_slot_count),
            core::mem::offset_of!(DoraRtosShmHeader, tx_slot_stride),
            core::mem::offset_of!(DoraRtosShmHeader, rx_ring_offset),
            core::mem::offset_of!(DoraRtosShmHeader, rx_slot_count),
            core::mem::offset_of!(DoraRtosShmHeader, rx_slot_stride),
            core::mem::offset_of!(DoraRtosShmHeader, log_ring_offset),
            core::mem::offset_of!(DoraRtosShmHeader, log_ring_capacity),
            core::mem::offset_of!(DoraRtosShmHeader, rtos_state),
            core::mem::offset_of!(DoraRtosShmHeader, rtos_boot_epoch),
            core::mem::offset_of!(DoraRtosShmHeader, rtos_ticks),
            core::mem::offset_of!(DoraRtosShmHeader, heartbeat_ts_ns),
            core::mem::offset_of!(DoraRtosShmHeader, tick_jitter_min_ns),
            core::mem::offset_of!(DoraRtosShmHeader, tick_jitter_max_ns),
            core::mem::offset_of!(DoraRtosShmHeader, tick_jitter_last_ns),
            core::mem::offset_of!(DoraRtosShmHeader, reserved0),
            core::mem::offset_of!(DoraRtosShmHeader, banner),
        ]
    );
    assert_eq!(core::mem::size_of::<DoraRtosShmHeader>(), 128);

    assert_eq!(
        parse_nums("SPSC_CTRL "),
        vec![
            core::mem::size_of::<SpscControlBlock>(),
            core::mem::offset_of!(SpscControlBlock, head),
            core::mem::offset_of!(SpscControlBlock, tail),
            core::mem::offset_of!(SpscControlBlock, drops),
            core::mem::offset_of!(SpscControlBlock, _reserved),
        ]
    );
    assert_eq!(core::mem::size_of::<SpscControlBlock>(), 64);

    assert_eq!(
        parse_nums("SNAPSHOT "),
        vec![
            core::mem::size_of::<DoraRtosStateSnapshot>(),
            core::mem::offset_of!(DoraRtosStateSnapshot, link_state),
            core::mem::offset_of!(DoraRtosStateSnapshot, watchdog_timeout_ms),
            core::mem::offset_of!(DoraRtosStateSnapshot, stale_cmd_ms),
            core::mem::offset_of!(DoraRtosStateSnapshot, valid_frames),
            core::mem::offset_of!(DoraRtosStateSnapshot, bad_crc_frames),
            core::mem::offset_of!(DoraRtosStateSnapshot, seq_gaps),
            core::mem::offset_of!(DoraRtosStateSnapshot, stale_frames),
            core::mem::offset_of!(DoraRtosStateSnapshot, watchdog_trips),
            core::mem::offset_of!(DoraRtosStateSnapshot, recoveries),
            core::mem::offset_of!(DoraRtosStateSnapshot, last_rx_seq),
            core::mem::offset_of!(DoraRtosStateSnapshot, last_recovery_us),
            core::mem::offset_of!(DoraRtosStateSnapshot, tick_jitter_max_ns),
            core::mem::offset_of!(DoraRtosStateSnapshot, rtos_ticks),
            core::mem::offset_of!(DoraRtosStateSnapshot, tx_drops),
            core::mem::offset_of!(DoraRtosStateSnapshot, rx_drops),
        ]
    );
    assert_eq!(core::mem::size_of::<DoraRtosStateSnapshot>(), 64);

    assert_eq!(
        parse_nums("WDG_CFG "),
        vec![
            core::mem::size_of::<WatchdogCfgPayload>(),
            core::mem::offset_of!(WatchdogCfgPayload, watchdog_timeout_ms),
            core::mem::offset_of!(WatchdogCfgPayload, stale_cmd_ms),
            core::mem::offset_of!(WatchdogCfgPayload, flags),
            core::mem::offset_of!(WatchdogCfgPayload, recovery_frames),
        ]
    );
    assert_eq!(core::mem::size_of::<WatchdogCfgPayload>(), 16);

    assert_eq!(
        parse_nums("HEARTBEAT "),
        vec![
            core::mem::size_of::<HeartbeatPayload>(),
            core::mem::offset_of!(HeartbeatPayload, host_ts_ns),
            core::mem::offset_of!(HeartbeatPayload, rtos_ts_ns),
        ]
    );
    assert_eq!(core::mem::size_of::<HeartbeatPayload>(), 16);

    assert_eq!(
        parse_nums("CONSTS "),
        vec![
            FRAME_MAGIC as usize,
            PROTO_VERSION as usize,
            PORT_HEARTBEAT as usize,
            PORT_WATCHDOG_CFG as usize,
            PORT_STATE_REQ as usize,
            PORT_STATE_RSP as usize,
            PORT_SAFE_STOP as usize,
            PORT_USER_BASE as usize,
            FLAG_HAS_CRC as usize,
            FLAG_RESET_SEQ as usize,
            FLAG_SAFE_STOP as usize,
            WDG_CFG_RESET_STATS as usize,
            WDG_CFG_CLEAR_SAFE_STOP_LATCH as usize,
            WDG_CFG_HEARTBEAT_REFRESHES as usize,
            SHM_MAGIC as usize,
            SHM_VERSION as usize,
            DEFAULT_SLOT_COUNT as usize,
            DEFAULT_SLOT_STRIDE as usize,
            DEFAULT_LOG_CAPACITY as usize,
            LinkState::Init as usize,
            LinkState::Online as usize,
            LinkState::WatchdogSafeStop as usize,
            LinkState::Recovering as usize,
            core::mem::align_of::<SpscControlBlock>(),
        ]
    );
}

#[test]
fn crc16_and_odd_length_frame_wire_parity() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("wire_parity");
    let rust_to_c_path = tmp.path().join("rust_to_c.bin");
    let c_to_rust_path = tmp.path().join("c_to_rust.bin");

    let odd_payload = [0x11u8, 0x22, 0x33, 0x44, 0x55];
    let hdr = FrameHeader::new(
        PORT_USER_BASE,
        42,
        odd_payload.len() as u16,
        FLAG_HAS_CRC,
        0x0102_0304_0506_0708,
    );
    let mut rust_wire = [0u8; 64];
    let rust_len = encode_frame(&hdr, &odd_payload, &mut rust_wire).expect("rust encode");
    assert_eq!(rust_len, 31);
    fs::write(&rust_to_c_path, &rust_wire[..rust_len]).expect("write rust_to_c.bin");

    let harness_src = r#"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dora_rtos.h"

int main(int argc, char **argv) {
    assert(argc == 3);
    assert(dora_rtos_crc16_ccitt((const uint8_t *)"123456789", 9U) == 0x29B1U);
    assert(dora_rtos_crc16_ccitt((const uint8_t *)"", 0U) == 0xFFFFU);

    FILE *fin = fopen(argv[1], "rb");
    assert(fin != NULL);
    uint8_t in_buf[64];
    size_t in_len = fread(in_buf, 1U, sizeof(in_buf), fin);
    fclose(fin);
    assert(in_len == 31U);

    dora_rtos_frame_hdr_t dec_hdr;
    const uint8_t *dec_payload = NULL;
    assert(dora_rtos_decode_frame(in_buf, in_len, &dec_hdr, &dec_payload) == 0);
    assert(dec_hdr.magic == DORA_RTOS_FRAME_MAGIC);
    assert(dec_hdr.version == DORA_RTOS_PROTO_VERSION);
    assert(dec_hdr.port_id == DORA_RTOS_PORT_USER_BASE);
    assert(dec_hdr.seq == 42U);
    assert(dec_hdr.payload_len == 5U);
    assert(dec_hdr.flags == DORA_RTOS_FLAG_HAS_CRC);
    assert(dec_hdr.ts_ns == 0x0102030405060708ULL);
    assert(dec_payload[0] == 0x11U && dec_payload[1] == 0x22U && dec_payload[2] == 0x33U &&
           dec_payload[3] == 0x44U && dec_payload[4] == 0x55U);

    /* Bit flip must fail CRC check */
    uint8_t bad_buf[64];
    memcpy(bad_buf, in_buf, in_len);
    bad_buf[26] ^= 0x01U;
    assert(dora_rtos_decode_frame(bad_buf, in_len, &dec_hdr, &dec_payload) == DORA_RTOS_ERR_BAD_CRC);

    /* Re-encode must be byte-identical to Rust */
    uint8_t reenc[64];
    size_t reenc_len = 0U;
    assert(dora_rtos_encode_frame(&dec_hdr, dec_payload, reenc, sizeof(reenc), &reenc_len) == 0);
    assert(reenc_len == in_len);
    assert(memcmp(reenc, in_buf, in_len) == 0);

    /* Encode an odd 5B frame from C to be decoded in Rust */
    const uint8_t c_payload[5] = { 0xA1U, 0xB2U, 0xC3U, 0xD4U, 0xE5U };
    dora_rtos_frame_hdr_t c_hdr;
    c_hdr.magic = DORA_RTOS_FRAME_MAGIC;
    c_hdr.version = DORA_RTOS_PROTO_VERSION;
    c_hdr.port_id = (uint16_t)(DORA_RTOS_PORT_USER_BASE + 1U);
    c_hdr.seq = 99U;
    c_hdr.payload_len = 5U;
    c_hdr.flags = DORA_RTOS_FLAG_HAS_CRC;
    c_hdr.ts_ns = 0x123456789ABCDEF0ULL;

    uint8_t c_out[64];
    size_t c_out_len = 0U;
    assert(dora_rtos_encode_frame(&c_hdr, c_payload, c_out, sizeof(c_out), &c_out_len) == 0);
    assert(c_out_len == 31U);

    /* Zero-payload no-CRC frame + error checks */
    dora_rtos_frame_hdr_t z_hdr = {
        DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, DORA_RTOS_PORT_STATE_REQ, 7U, 0U, 0U, 99ULL
    };
    size_t z_len = 0U;
    uint8_t z_tiny[23];
    assert(dora_rtos_encode_frame(&z_hdr, NULL, z_tiny, sizeof(z_tiny), &z_len) < 0);
    uint8_t z_buf[24];
    assert(dora_rtos_encode_frame(&z_hdr, NULL, z_buf, sizeof(z_buf), &z_len) == 0);
    assert(z_len == 24U);
    assert(dora_rtos_decode_frame(z_buf, z_len, &dec_hdr, NULL) == DORA_RTOS_OK);
    assert(dora_rtos_decode_frame_checked(z_buf, z_len, &dec_hdr, NULL, false) == DORA_RTOS_OK);
    assert(dora_rtos_decode_frame_checked(z_buf, z_len, &dec_hdr, NULL, true) == DORA_RTOS_ERR_MISSING_CRC);
    assert(dora_rtos_decode_frame(z_buf, 10U, &dec_hdr, NULL) < 0);

    FILE *fout = fopen(argv[2], "wb");
    assert(fout != NULL);
    assert(fwrite(c_out, 1U, c_out_len, fout) == c_out_len);
    fclose(fout);
    return 0;
}
"#;

    let bin = compile_and_link_harness(&cc, tmp.path(), harness_src);
    let out = Command::new(&bin)
        .arg(&rust_to_c_path)
        .arg(&c_to_rust_path)
        .output()
        .expect("run wire harness");
    assert!(
        out.status.success(),
        "wire harness failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let c_bytes = fs::read(&c_to_rust_path).expect("read c_to_rust.bin");
    assert_eq!(c_bytes.len(), 31);
    let expected_hdr = FrameHeader::new(
        PORT_USER_BASE + 1,
        99,
        5,
        FLAG_HAS_CRC,
        0x1234_5678_9ABC_DEF0,
    );
    let expected_payload = [0xA1u8, 0xB2, 0xC3, 0xD4, 0xE5];
    let mut expected_wire = [0u8; 64];
    let expected_len =
        encode_frame(&expected_hdr, &expected_payload, &mut expected_wire).expect("rust encode");
    assert_eq!(c_bytes.as_slice(), &expected_wire[..expected_len]);

    let (dec_hdr, dec_payload) = decode_frame(&c_bytes).expect("rust decode c frame");
    assert_eq!(dec_hdr, expected_hdr);
    assert_eq!(dec_payload, &expected_payload);
    assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
}

#[test]
fn c_node_shm_spsc_watchdog_safe_stop_and_log_wrap_parity() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("node_shm_parity");
    let shm_path = tmp.path().join("shm_region.bin");

    let harness_src = r#"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dora_rtos.h"

#define MS_NS(ms) ((uint64_t)(ms) * 1000000ULL)

typedef struct {
    int count;
    int stopped;
} safe_stop_ctx_t;

static void on_safe_stop_cb(void *ctx) {
    safe_stop_ctx_t *s = (safe_stop_ctx_t *)ctx;
    s->count += 1;
    s->stopped = 1;
}

static void write_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void write_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void write_le64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; i++) {
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFU);
    }
}

static void host_push_frame(
    dora_rtos_shm_ctx_t *shm,
    uint16_t port_id,
    uint32_t seq,
    uint16_t flags,
    uint64_t ts_ns,
    const uint8_t *payload,
    uint16_t payload_len
) {
    uint8_t wire[256];
    size_t wire_len = 0U;
    dora_rtos_frame_hdr_t hdr;
    hdr.magic = DORA_RTOS_FRAME_MAGIC;
    hdr.version = DORA_RTOS_PROTO_VERSION;
    hdr.port_id = port_id;
    hdr.seq = seq;
    hdr.payload_len = payload_len;
    hdr.flags = (uint16_t)(DORA_RTOS_FLAG_HAS_CRC | flags);
    hdr.ts_ns = ts_ns;
    assert(dora_rtos_encode_frame(&hdr, payload, wire, sizeof(wire), &wire_len) == 0);

    uint32_t head = __atomic_load_n(&shm->tx_ctrl->head, __ATOMIC_RELAXED);
    uint32_t tail = __atomic_load_n(&shm->tx_ctrl->tail, __ATOMIC_ACQUIRE);
    assert((uint32_t)(head - tail) < shm->tx_slot_count);
    uint32_t idx = head & (shm->tx_slot_count - 1U);
    uint8_t *slot = shm->tx_slots + ((size_t)idx * (size_t)shm->tx_slot_stride);
    write_le32(slot, (uint32_t)wire_len);
    memcpy(slot + 4U, wire, wire_len);
    DORA_RTOS_DMB();
    __atomic_store_n(&shm->tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
}

static void host_drain_log(dora_rtos_shm_ctx_t *shm, uint8_t *out, size_t max_bytes, size_t *out_len) {
    uint32_t tail = __atomic_load_n(&shm->log_ctrl->tail, __ATOMIC_RELAXED);
    uint32_t head = __atomic_load_n(&shm->log_ctrl->head, __ATOMIC_ACQUIRE);
    uint32_t avail = head - tail;
    size_t n = (avail < max_bytes) ? (size_t)avail : max_bytes;
    for (size_t i = 0; i < n; i++) {
        out[i] = shm->log_buf[(tail + (uint32_t)i) & (shm->log_capacity - 1U)];
    }
    DORA_RTOS_DMB();
    __atomic_store_n(&shm->log_ctrl->tail, tail + (uint32_t)n, __ATOMIC_RELEASE);
    *out_len = n;
}

int main(int argc, char **argv) {
    assert(argc == 3);
    const char *mode = argv[1];
    const char *shm_file = argv[2];

    static uint8_t shm_mem[16384] __attribute__((aligned(64)));
    static dora_rtos_shm_ctx_t shm;
    static dora_rtos_node_t node;

    if (strcmp(mode, "phase1") == 0) {
        memset(shm_mem, 0xA5, sizeof(shm_mem));

        /* Cold boot 1 -> epoch == 1 */
        assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 8U, 256U, 16U, "C99-RTOS-Boot1") == 0);
        assert(shm.hdr->magic == DORA_RTOS_SHM_MAGIC);
        assert(shm.hdr->rtos_boot_epoch == 1U);

        /* Dirty tx_ctrl before reboot -> cold boot 2 increments epoch to 2 and wipes rings */
        shm.tx_ctrl->head = 77U;
        shm.tx_ctrl->drops = 9U;
        assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 8U, 256U, 16U, "C99-RTOS-Test") == 0);
        assert(shm.hdr->magic == DORA_RTOS_SHM_MAGIC);
        assert(shm.hdr->rtos_boot_epoch == 2U);
        assert(shm.tx_ctrl->head == 0U);
        assert(shm.tx_ctrl->drops == 0U);

        FILE *f = fopen(shm_file, "wb");
        assert(f != NULL);
        assert(fwrite(shm_mem, 1U, sizeof(shm_mem), f) == sizeof(shm_mem));
        fclose(f);
        return 0;
    }

    assert(strcmp(mode, "phase2") == 0);
    FILE *fin = fopen(shm_file, "rb");
    assert(fin != NULL);
    assert(fread(shm_mem, 1U, sizeof(shm_mem), fin) == sizeof(shm_mem));
    fclose(fin);

    /* Re-attach context pointers manually like an existing SHM region or re-use layout */
    shm.hdr = (dora_rtos_shm_hdr_t *)shm_mem;
    shm.tx_ctrl = (dora_rtos_spsc_ctrl_t *)(shm_mem + shm.hdr->tx_ring_offset);
    shm.tx_slots = shm_mem + shm.hdr->tx_ring_offset + 64U;
    shm.tx_slot_count = shm.hdr->tx_slot_count;
    shm.tx_slot_stride = shm.hdr->tx_slot_stride;
    shm.rx_ctrl = (dora_rtos_spsc_ctrl_t *)(shm_mem + shm.hdr->rx_ring_offset);
    shm.rx_slots = shm_mem + shm.hdr->rx_ring_offset + 64U;
    shm.rx_slot_count = shm.hdr->rx_slot_count;
    shm.rx_slot_stride = shm.hdr->rx_slot_stride;
    shm.log_ctrl = (dora_rtos_spsc_ctrl_t *)(shm_mem + shm.hdr->log_ring_offset);
    shm.log_buf = shm_mem + shm.hdr->log_ring_offset + 64U;
    shm.log_capacity = shm.hdr->log_ring_capacity;
    shm.region_size = shm.hdr->region_size;
    shm.boot_epoch = shm.hdr->rtos_boot_epoch;

    safe_stop_ctx_t cb = { 0, 0 };
    assert(dora_rtos_node_init(&node, &shm, 100U, 20U, 1U, on_safe_stop_cb, &cb) == 0);

    uint16_t port_id = 0U;
    uint32_t seq = 0U;
    uint64_t ts_ns = 0ULL;
    uint8_t payload[128];
    uint16_t plen = 0U;

    /* Rust pushed PORT_HEARTBEAT (seq=1) and PORT_STATE_REQ (seq=2) into tx_ring */
    assert(dora_rtos_poll_input(&node, MS_NS(500), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 0);
    dora_rtos_state_snapshot_t snap;
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_INIT);
    assert(snap.valid_frames == 2U);
    assert(node.clock_offset_ns == (int64_t)MS_NS(500));

    /* User frame (port 16, odd 5B, fresh ts=995ms at local=500ms) -> INIT -> ONLINE */
    const uint8_t u1[5] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U };
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 3U, 0U, MS_NS(995), u1, 5U);
    assert(dora_rtos_poll_input(&node, MS_NS(500), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 1);
    assert(port_id == DORA_RTOS_PORT_USER_BASE);
    assert(seq == 3U);
    assert(plen == 5U);
    assert(memcmp(payload, u1, 5U) == 0);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_ONLINE);

    /* Stale user frame (ts=1030ms -> 50ms old > 20ms) + bad CRC + STATE_REQ at 580ms: none refresh WDG */
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 4U, 0U, MS_NS(1030), u1, 5U);
    /* Bad CRC frame */
    {
        uint8_t bad_wire[64];
        size_t bad_len = 0U;
        dora_rtos_frame_hdr_t bh = {
            DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, DORA_RTOS_PORT_USER_BASE, 5U, 2U, DORA_RTOS_FLAG_HAS_CRC, MS_NS(1080)
        };
        const uint8_t bp[2] = { 0xAAU, 0xBBU };
        assert(dora_rtos_encode_frame(&bh, bp, bad_wire, sizeof(bad_wire), &bad_len) == 0);
        bad_wire[bad_len - 1U] ^= 0x01U;
        uint32_t head = __atomic_load_n(&shm.tx_ctrl->head, __ATOMIC_RELAXED);
        uint32_t idx = head & (shm.tx_slot_count - 1U);
        uint8_t *slot = shm.tx_slots + ((size_t)idx * (size_t)shm.tx_slot_stride);
        write_le32(slot, (uint32_t)bad_len);
        memcpy(slot + 4U, bad_wire, bad_len);
        DORA_RTOS_DMB();
        __atomic_store_n(&shm.tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
    }
    host_push_frame(&shm, DORA_RTOS_PORT_STATE_REQ, 6U, 0U, MS_NS(1080), NULL, 0U);
    assert(dora_rtos_poll_input(&node, MS_NS(580), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 0);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.stale_frames == 1U);
    assert(snap.bad_crc_frames == 1U);
    assert(snap.link_state == DORA_RTOS_STATE_ONLINE);

    /* Silence > 100ms from 500ms -> tick at 600ms+1ns trips WATCHDOG_SAFE_STOP & calls on_safe_stop */
    assert(!dora_rtos_tick(&node, MS_NS(600), 76ULL, 1100U));
    assert(dora_rtos_tick(&node, MS_NS(600) + 1ULL, 77ULL, 1250U));
    assert(cb.count == 1);
    assert(cb.stopped == 1);
    assert(shm.hdr->rtos_state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP);
    assert(shm.hdr->rtos_ticks == 77ULL);
    assert(shm.hdr->tick_jitter_max_ns == 1250U);
    assert(shm.hdr->tick_jitter_min_ns == 1100U);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP);
    assert(snap.watchdog_trips == 1U);

    /* Send output while in WATCHDOG_SAFE_STOP -> carries DORA_RTOS_FLAG_SAFE_STOP */
    assert(dora_rtos_send_output(&node, (uint16_t)(DORA_RTOS_PORT_USER_BASE + 1U), (const uint8_t *)"ok!", 3U, MS_NS(605)) == 0);

    /* Fresh user frame recovers WATCHDOG_SAFE_STOP -> ONLINE */
    cb.stopped = 0;
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 7U, 0U, MS_NS(1115), u1, 5U);
    assert(dora_rtos_poll_input(&node, MS_NS(620), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 1);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_ONLINE);
    assert(snap.recoveries == 1U);
    assert(snap.last_recovery_us > 0U);

    /* Explicit PORT_SAFE_STOP -> latches and invokes on_safe_stop */
    host_push_frame(&shm, DORA_RTOS_PORT_SAFE_STOP, 8U, 0U, MS_NS(1125), NULL, 0U);
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 9U, 0U, MS_NS(1126), u1, 5U);
    assert(dora_rtos_poll_input(&node, MS_NS(630), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 0);
    assert(cb.count == 2);
    assert(cb.stopped == 1);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP);

    /* PORT_WATCHDOG_CFG clears latch and sets recovery_frames = 2 */
    uint8_t cfg_bytes[16];
    write_le32(cfg_bytes + 0, 100U);
    write_le32(cfg_bytes + 4, 20U);
    write_le32(cfg_bytes + 8, DORA_RTOS_WDG_CFG_CLEAR_SAFE_STOP_LATCH);
    write_le32(cfg_bytes + 12, 2U);
    host_push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 10U, 0U, MS_NS(1135), cfg_bytes, 16U);
    /* 1st user frame -> RECOVERING (suppressed) */
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 11U, 0U, MS_NS(1140), u1, 5U);
    assert(dora_rtos_poll_input(&node, MS_NS(640), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 0);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_RECOVERING);
    /* 2nd user frame -> ONLINE (delivered) */
    host_push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 12U, 0U, MS_NS(1145), u1, 5U);
    assert(dora_rtos_poll_input(&node, MS_NS(645), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 1);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_ONLINE);
    assert(snap.recoveries == 2U);

    /* Emit final snapshot via PORT_STATE_REQ */
    host_push_frame(&shm, DORA_RTOS_PORT_STATE_REQ, 13U, 0U, MS_NS(1150), NULL, 0U);
    assert(dora_rtos_poll_input(&node, MS_NS(650), &port_id, &seq, &ts_ns, payload, sizeof(payload), &plen) == 0);

    /* Log ring wrap test (capacity = 16 bytes) */
    dora_rtos_log(&node, "0123456789");
    uint8_t drained[16];
    size_t drained_len = 0U;
    host_drain_log(&shm, drained, 6U, &drained_len);
    assert(drained_len == 6U);
    assert(memcmp(drained, "012345", 6U) == 0);
    dora_rtos_log(&node, "abcdefghijkl"); /* 4 + 12 = 16 -> wraps around 16B ring */
    assert(shm.log_ctrl->drops == 0U);
    dora_rtos_log(&node, "XYZ");          /* full -> drops == 3 */
    assert(shm.log_ctrl->drops == 3U);

    /* Avoid unused helper warnings */
    (void)write_le16;
    (void)write_le64;

    FILE *fout = fopen(shm_file, "wb");
    assert(fout != NULL);
    assert(fwrite(shm_mem, 1U, sizeof(shm_mem), fout) == sizeof(shm_mem));
    fclose(fout);
    return 0;
}
"#;

    let bin = compile_and_link_harness(&cc, tmp.path(), harness_src);

    // Phase 1: C initializes SHM twice (verifying cold-boot epoch 1 -> 2), Rust validates header.
    let out1 = Command::new(&bin)
        .arg("phase1")
        .arg(&shm_path)
        .output()
        .expect("run phase1");
    assert!(
        out1.status.success(),
        "phase1 failed: {}",
        String::from_utf8_lossy(&out1.stderr)
    );

    let shm_raw = fs::read(&shm_path).expect("read phase1 shm");
    let mut mem = AlignedBuf([0u8; 16384]);
    assert_eq!(shm_raw.len(), mem.0.len());
    mem.0.copy_from_slice(&shm_raw);

    let hdr_arr: [u8; 128] = mem.0[..128].try_into().expect("128B header");
    let hdr = DoraRtosShmHeader::from_le_bytes(hdr_arr);
    validate_shm_header(&hdr, mem.0.len()).expect("Rust validate_shm_header accepts C SHM");
    assert_eq!(hdr.magic, SHM_MAGIC);
    assert_eq!(hdr.rtos_boot_epoch, 2);
    assert!(hdr.banner.starts_with(b"C99-RTOS-Test\0"));

    // Rust pushes PORT_HEARTBEAT & PORT_STATE_REQ directly into C's tx_ring using SpscSlotRing.
    {
        let base = mem.0.as_mut_ptr();
        // SAFETY: `mem` is 64B aligned and validated by `validate_shm_header`.
        let mut host_tx = unsafe {
            SpscSlotRing::from_raw(
                base.add(hdr.tx_ring_offset as usize)
                    .cast::<SpscControlBlock>(),
                base.add(hdr.tx_ring_offset as usize + 64),
                hdr.tx_slot_count,
                hdr.tx_slot_stride,
            )
        }
        .expect("host_tx");

        let mut wire = [0u8; 128];
        let hb = HeartbeatPayload {
            host_ts_ns: 1_000_000_000,
            rtos_ts_ns: 0,
        };
        let n1 = encode_frame(
            &FrameHeader::new(PORT_HEARTBEAT, 1, 16, FLAG_HAS_CRC, 1_000_000_000),
            &hb.to_le_bytes(),
            &mut wire,
        )
        .expect("encode hb");
        assert!(host_tx.try_push(&wire[..n1]));

        let n2 = encode_frame(
            &FrameHeader::new(PORT_STATE_REQ, 2, 0, FLAG_HAS_CRC, 1_000_000_000),
            &[],
            &mut wire,
        )
        .expect("encode state req");
        assert!(host_tx.try_push(&wire[..n2]));
    }
    fs::write(&shm_path, &mem.0[..]).expect("write phase1+rust tx frames");

    // Phase 2: C runs dora_rtos_node_t across heartbeat, watchdog trip, recovery, latch, and log wrap.
    let out2 = Command::new(&bin)
        .arg("phase2")
        .arg(&shm_path)
        .output()
        .expect("run phase2");
    assert!(
        out2.status.success(),
        "phase2 failed: {}",
        String::from_utf8_lossy(&out2.stderr)
    );

    // Rust reads back C's rx_ring and log_ring via SpscSlotRing & ByteLogRing!
    let final_raw = fs::read(&shm_path).expect("read phase2 shm");
    mem.0.copy_from_slice(&final_raw);
    let base = mem.0.as_mut_ptr();
    // SAFETY: `mem` is 64B aligned and matches validated `hdr`.
    let mut host_rx = unsafe {
        SpscSlotRing::from_raw(
            base.add(hdr.rx_ring_offset as usize)
                .cast::<SpscControlBlock>(),
            base.add(hdr.rx_ring_offset as usize + 64),
            hdr.rx_slot_count,
            hdr.rx_slot_stride,
        )
    }
    .expect("host_rx");
    // SAFETY: `mem` is 64B aligned and matches validated `hdr`.
    let mut host_log = unsafe {
        ByteLogRing::from_raw(
            base.add(hdr.log_ring_offset as usize)
                .cast::<SpscControlBlock>(),
            base.add(hdr.log_ring_offset as usize + 64),
            hdr.log_ring_capacity,
        )
    }
    .expect("host_log");

    let mut frame_buf = [0u8; 256];

    // 1. PORT_HEARTBEAT echo
    let n = host_rx
        .try_pop(&mut frame_buf)
        .expect("ring ok")
        .expect("hb echo");
    let (h1, p1) = decode_frame(&frame_buf[..n]).expect("decode hb echo");
    assert_eq!(h1.port_id, PORT_HEARTBEAT);
    assert_eq!(
        HeartbeatPayload::decode(p1).expect("hb payload"),
        HeartbeatPayload {
            host_ts_ns: 1_000_000_000,
            rtos_ts_ns: 500_000_000,
        }
    );

    // 2. First PORT_STATE_RSP (in INIT state)
    let n = host_rx
        .try_pop(&mut frame_buf)
        .expect("ring ok")
        .expect("state rsp 1");
    let (h2, p2) = decode_frame(&frame_buf[..n]).expect("decode state rsp 1");
    assert_eq!(h2.port_id, PORT_STATE_RSP);
    let snap1 = DoraRtosStateSnapshot::decode(p2).expect("snap1");
    assert_eq!(snap1.link_state, LinkState::Init as u32);

    // 3. Second PORT_STATE_RSP (from 580ms poll, still ONLINE)
    let n = host_rx
        .try_pop(&mut frame_buf)
        .expect("ring ok")
        .expect("state rsp 2");
    let (h3, p3) = decode_frame(&frame_buf[..n]).expect("decode state rsp 2");
    assert_eq!(h3.port_id, PORT_STATE_RSP);
    let snap2 = DoraRtosStateSnapshot::decode(p3).expect("snap2");
    assert_eq!(snap2.link_state, LinkState::Online as u32);

    // 4. User output emitted while in WATCHDOG_SAFE_STOP carries FLAG_SAFE_STOP
    let n = host_rx
        .try_pop(&mut frame_buf)
        .expect("ring ok")
        .expect("safe stop output");
    let (h4, p4) = decode_frame(&frame_buf[..n]).expect("decode output");
    assert_eq!(h4.port_id, PORT_USER_BASE + 1);
    assert_ne!(h4.flags & FLAG_SAFE_STOP, 0);
    assert_eq!(p4, b"ok!");

    // 5. Final PORT_STATE_RSP after recovery_frames=2 recovery
    let n = host_rx
        .try_pop(&mut frame_buf)
        .expect("ring ok")
        .expect("final state rsp");
    let (h5, p5) = decode_frame(&frame_buf[..n]).expect("decode final state rsp");
    assert_eq!(h5.port_id, PORT_STATE_RSP);
    assert_eq!(h5.flags & FLAG_SAFE_STOP, 0);
    let snap_final = DoraRtosStateSnapshot::decode(p5).expect("snap_final");
    assert_eq!(snap_final.link_state, LinkState::Online as u32);
    assert_eq!(snap_final.watchdog_trips, 1);
    assert_eq!(snap_final.recoveries, 2);
    assert_eq!(snap_final.bad_crc_frames, 1);
    assert_eq!(snap_final.stale_frames, 1);
    assert_eq!(snap_final.rtos_ticks, 77);
    assert_eq!(snap_final.tick_jitter_max_ns, 1250);
    assert_eq!(host_rx.try_pop(&mut frame_buf), Ok(None));

    // 6. Wrapped log ring drained in Rust
    let mut log_out = [0u8; 32];
    let log_n = host_log.drain(&mut log_out);
    assert_eq!(log_n, 16);
    assert_eq!(&log_out[..log_n], b"6789abcdefghijkl");
    assert_eq!(host_log.drops(), 3);
}

#[test]
fn c_edge_cases_reset_seq_bad_shm_ring_full_and_hb_refresh() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("edge_cases");
    let harness_src = r#"
#include <assert.h>
#include <string.h>
#include "dora_rtos.h"

#define MS_NS(ms) ((uint64_t)(ms) * 1000000ULL)

static void write_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void write_le64(uint8_t *p, uint64_t v) {
    for (int i = 0; i < 8; i++) {
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFU);
    }
}

static void push_raw(dora_rtos_shm_ctx_t *shm, const uint8_t *raw, size_t len) {
    uint32_t head = __atomic_load_n(&shm->tx_ctrl->head, __ATOMIC_RELAXED);
    uint32_t idx = head & (shm->tx_slot_count - 1U);
    uint8_t *slot = shm->tx_slots + ((size_t)idx * (size_t)shm->tx_slot_stride);
    write_le32(slot, (uint32_t)len);
    memcpy(slot + 4U, raw, len);
    DORA_RTOS_DMB();
    __atomic_store_n(&shm->tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
}

static void push_frame(
    dora_rtos_shm_ctx_t *shm,
    uint16_t port_id,
    uint32_t seq,
    uint16_t flags,
    uint64_t ts_ns,
    const uint8_t *payload,
    uint16_t plen
) {
    uint8_t wire[128];
    size_t wire_len = 0U;
    dora_rtos_frame_hdr_t h = {
        DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, port_id, seq, plen,
        (uint16_t)(DORA_RTOS_FLAG_HAS_CRC | flags), ts_ns
    };
    assert(dora_rtos_encode_frame(&h, payload, wire, sizeof(wire), &wire_len) == 0);
    push_raw(shm, wire, wire_len);
}

int main(void) {
    static uint8_t shm_mem[8192] __attribute__((aligned(64)));
    dora_rtos_shm_ctx_t shm;
    dora_rtos_node_t node;

    /* Invalid SHM init arguments */
    assert(dora_rtos_shm_init(NULL, shm_mem, sizeof(shm_mem), 4U, 64U, 32U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, NULL, sizeof(shm_mem), 4U, 64U, 32U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, shm_mem + 1U, sizeof(shm_mem) - 1U, 4U, 64U, 32U, "x") == DORA_RTOS_ERR_UNALIGNED);
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 3U, 64U, 32U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 24U, 32U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 28U, 32U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 64U, 12U, "x") < 0);
    assert(dora_rtos_shm_init(&shm, shm_mem, 128U, 4U, 64U, 32U, "x") == DORA_RTOS_ERR_BUFFER_TOO_SMALL);

    /* Valid 4-slot ring with odd-length payload test (1B, 3B, 17B, 31B) */
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 64U, 32U, "edge") == 0);
    assert(dora_rtos_node_init(&node, &shm, 100U, 20U, 1U, NULL, NULL) == 0);

    /* Strict require_crc (default true): frame without FLAG_HAS_CRC is rejected as bad_crc */
    {
        uint8_t nocrc_wire[64];
        size_t nocrc_len = 0U;
        dora_rtos_frame_hdr_t nh = {
            DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, DORA_RTOS_PORT_USER_BASE, 1U, 2U, 0U, MS_NS(1)
        };
        const uint8_t np[2] = { 0x12U, 0x34U };
        assert(dora_rtos_encode_frame(&nh, np, nocrc_wire, sizeof(nocrc_wire), &nocrc_len) == 0);
        push_raw(&shm, nocrc_wire, nocrc_len);
        uint16_t pid_nc = 0U, olen_nc = 0U;
        uint32_t seq_nc = 0U;
        uint64_t ts_nc = 0ULL;
        uint8_t out_nc[64];
        assert(dora_rtos_poll_input(&node, MS_NS(5), &pid_nc, &seq_nc, &ts_nc, out_nc, sizeof(out_nc), &olen_nc) == 0);
        assert(node.bad_crc_frames == 1U);
        assert(node.state == DORA_RTOS_STATE_INIT);
        node.bad_crc_frames = 0U;
    }

    /* Before first heartbeat clock sync, stale_cmd_ms=20 must NOT drop frame with old ts */
    {
        uint16_t pid_pre = 0U, olen_pre = 0U;
        uint32_t seq_pre = 0U;
        uint64_t ts_pre = 0ULL;
        uint8_t out_pre[64];
        const uint8_t pre_p[2] = { 0x55U, 0x66U };
        assert(!node.clock_synced);
        push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 1U, DORA_RTOS_FLAG_RESET_SEQ, MS_NS(1), pre_p, 2U);
        assert(dora_rtos_poll_input(&node, MS_NS(500), &pid_pre, &seq_pre, &ts_pre, out_pre, sizeof(out_pre), &olen_pre) == 1);
        assert(node.stale_frames == 0U);
        /* Reset node cleanly before remaining tests */
        assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 64U, 32U, "edge") == 0);
        assert(dora_rtos_node_init(&node, &shm, 100U, 20U, 1U, NULL, NULL) == 0);
    }

    /* Corrupted head - tail > slot_count resyncs tail == head without reading stale slots */
    {
        uint16_t pid_r = 0U, olen_r = 0U;
        uint32_t seq_r = 0U;
        uint64_t ts_r = 0ULL;
        uint8_t out_r[64];
        __atomic_store_n(&shm.tx_ctrl->tail, 0U, __ATOMIC_RELAXED);
        __atomic_store_n(&shm.tx_ctrl->head, 11U, __ATOMIC_RELEASE);
        assert(dora_rtos_poll_input(&node, MS_NS(8), &pid_r, &seq_r, &ts_r, out_r, sizeof(out_r), &olen_r) == 0);
        assert(__atomic_load_n(&shm.tx_ctrl->tail, __ATOMIC_RELAXED) == 11U);
    }

    /* Corrupt slot length in SHM tx_ring is skipped cleanly without wedging */
    {
        uint32_t head = __atomic_load_n(&shm.tx_ctrl->head, __ATOMIC_RELAXED);
        uint32_t idx = head & (shm.tx_slot_count - 1U);
        uint8_t *slot = shm.tx_slots + ((size_t)idx * (size_t)shm.tx_slot_stride);
        write_le32(slot, 9999U);
        DORA_RTOS_DMB();
        __atomic_store_n(&shm.tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
    }

    /* Odd-length 1B, 3B, 17B, 31B user payloads */
    const uint16_t lens[4] = { 1U, 3U, 17U, 31U };
    uint8_t in_p[31];
    for (uint16_t i = 0U; i < 31U; i++) {
        in_p[i] = (uint8_t)(0x40U + i);
    }
    for (int i = 0; i < 4; i++) {
        uint16_t pid = 0U;
        uint32_t seq = 0U;
        uint64_t ts = 0ULL;
        uint8_t out_p[64];
        uint16_t olen = 0U;
        push_frame(&shm, DORA_RTOS_PORT_USER_BASE, (uint32_t)(i + 1), 0U, 0ULL, in_p, lens[i]);
        assert(dora_rtos_poll_input(&node, MS_NS(10 + i), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
        assert(olen == lens[i]);
        assert(memcmp(out_p, in_p, lens[i]) == 0);
    }
    dora_rtos_state_snapshot_t snap;
    dora_rtos_get_snapshot(&node, &snap);
    assert(node.bad_len_frames == 1U);
    assert(snap.link_state == DORA_RTOS_STATE_ONLINE);

    /* Explicit SAFE_STOP latched; FLAG_RESET_SEQ only resets rx_seq and NEVER clears latch */
    push_frame(&shm, DORA_RTOS_PORT_SAFE_STOP, 5U, 0U, 0ULL, NULL, 0U);
    push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 6U, 0U, 0ULL, in_p, 3U);
    uint16_t pid = 0U, olen = 0U;
    uint32_t seq = 0U;
    uint64_t ts = 0ULL;
    uint8_t out_p[64];
    assert(dora_rtos_poll_input(&node, MS_NS(20), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP);
    assert(node.safe_stop_latched);

    /* Sequence jump with FLAG_RESET_SEQ avoids seq_gaps increment, but keeps latch active */
    uint32_t gaps_before = snap.seq_gaps;
    {
        uint8_t keep_cfg[16];
        write_le32(keep_cfg + 0, 100U);
        write_le32(keep_cfg + 4, 20U);
        write_le32(keep_cfg + 8, 0U);
        write_le32(keep_cfg + 12, 1U);
        push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 99U, DORA_RTOS_FLAG_RESET_SEQ, 0ULL, keep_cfg, 16U);
    }
    push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 100U, DORA_RTOS_FLAG_RESET_SEQ, 0ULL, in_p, 3U);
    assert(dora_rtos_poll_input(&node, MS_NS(30), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.link_state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP);
    assert(node.safe_stop_latched);
    assert(snap.seq_gaps == gaps_before);
    assert(snap.last_rx_seq == 100U);

    /* Only explicit WDG_CFG_CLEAR_SAFE_STOP_LATCH clears safe_stop_latched */
    {
        uint8_t clr_cfg[16];
        write_le32(clr_cfg + 0, 100U);
        write_le32(clr_cfg + 4, 20U);
        write_le32(clr_cfg + 8, DORA_RTOS_WDG_CFG_CLEAR_SAFE_STOP_LATCH);
        write_le32(clr_cfg + 12, 1U);
        push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 101U, 0U, 0ULL, clr_cfg, 16U);
        push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 102U, 0U, 0ULL, in_p, 3U);
        assert(dora_rtos_poll_input(&node, MS_NS(35), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
        dora_rtos_get_snapshot(&node, &snap);
        assert(snap.link_state == DORA_RTOS_STATE_ONLINE);
        assert(!node.safe_stop_latched);
    }

    /* WDG_CFG_HEARTBEAT_REFRESHES + WDG_CFG_RESET_STATS + negative clock offset stale check */
    uint8_t cfg[16];
    write_le32(cfg + 0, 100U);
    write_le32(cfg + 4, 20U);
    write_le32(cfg + 8, DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES | DORA_RTOS_WDG_CFG_RESET_STATS);
    write_le32(cfg + 12, 0U); /* keep current recovery_frames == 1 */
    push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 103U, 0U, 0ULL, cfg, 16U);
    /* Negative offset: host_ts=100ms, local=1000ms -> offset=-900ms */
    uint8_t hb[16];
    write_le64(hb + 0, MS_NS(100));
    write_le64(hb + 8, 0ULL);
    push_frame(&shm, DORA_RTOS_PORT_HEARTBEAT, 104U, 0U, 0ULL, hb, 16U);
    assert(dora_rtos_poll_input(&node, MS_NS(1000), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    assert(node.clock_offset_ns == -(int64_t)MS_NS(900));
    assert(node.clock_synced);
    dora_rtos_get_snapshot(&node, &snap);
    /* valid_frames == 1 (only the heartbeat after RESET_STATS), seq_gaps == 0 */
    assert(snap.valid_frames == 1U);
    assert(snap.seq_gaps == 0U);

    /* At local=1050ms -> est_host=150ms. ts=120ms (30ms old > 20ms) is stale; ts=135ms (15ms) delivers */
    push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 105U, 0U, MS_NS(120), in_p, 1U);
    push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 106U, 0U, MS_NS(135), in_p, 1U);
    assert(dora_rtos_poll_input(&node, MS_NS(1050), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.stale_frames == 1U);

    /* rx_ring full test: fill remaining 3 slots (hb echo took 1), next send fails without advancing tx_seq */
    assert(dora_rtos_send_output(&node, DORA_RTOS_PORT_USER_BASE, in_p, 2U, MS_NS(1060)) == 0);
    assert(dora_rtos_send_output(&node, DORA_RTOS_PORT_USER_BASE, in_p, 2U, MS_NS(1061)) == 0);
    assert(dora_rtos_send_output(&node, DORA_RTOS_PORT_USER_BASE, in_p, 2U, MS_NS(1062)) == 0);
    uint32_t seq_before_drop = node.tx_seq;
    assert(dora_rtos_send_output(&node, DORA_RTOS_PORT_USER_BASE, in_p, 2U, MS_NS(1063)) == DORA_RTOS_ERR_RING_FULL);
    assert(node.tx_seq == seq_before_drop);
    dora_rtos_get_snapshot(&node, &snap);
    assert(snap.tx_drops == 1U);

    /* Host cannot disable (timeout=0) or loosen (> max_timeout_ms=100) firmware watchdog,
     * nor disable/loosen stale_cmd_ms (max=20) or enable heartbeat refresh without opt-in. */
    assert(!node.heartbeat_refreshes_watchdog);
    write_le32(cfg + 0, 50U); /* tighten 100 -> 50 allowed */
    write_le32(cfg + 4, 0U);  /* attempt disable stale_cmd_ms -> ignored, stays 20 */
    write_le32(cfg + 8, DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES); /* ignored without firmware opt-in */
    write_le32(cfg + 12, 1U);
    push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 107U, 0U, 0ULL, cfg, 16U);
    assert(dora_rtos_poll_input(&node, MS_NS(1070), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    assert(node.watchdog_timeout_ms == 50U);
    assert(node.stale_cmd_ms == 20U);
    assert(!node.heartbeat_refreshes_watchdog);

    write_le32(cfg + 0, 0U);  /* attempt disable -> ignored, remains 50 */
    write_le32(cfg + 4, 99U); /* attempt loosen stale_cmd_ms > 20 -> clamped to 20 */
    write_le32(cfg + 8, 0U);
    push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 108U, 0U, 0ULL, cfg, 16U);
    assert(dora_rtos_poll_input(&node, MS_NS(1071), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    assert(node.watchdog_timeout_ms == 50U);
    assert(node.stale_cmd_ms == 20U);

    /* Explicit firmware opt-in permits host to enable heartbeat refresh, and tightening stale_cmd_ms works */
    dora_rtos_node_set_allow_heartbeat_refresh(&node, true);
    write_le32(cfg + 0, 9999U); /* attempt loosen > 100 -> clamped to 100 */
    write_le32(cfg + 4, 10U);   /* tighten stale_cmd_ms 20 -> 10 allowed */
    write_le32(cfg + 8, DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES);
    push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 109U, 0U, 0ULL, cfg, 16U);
    assert(dora_rtos_poll_input(&node, MS_NS(1072), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    assert(node.watchdog_timeout_ms == 100U);
    assert(node.stale_cmd_ms == 10U);
    assert(node.heartbeat_refreshes_watchdog);
    /* Still trips autonomously after 100ms */
    assert(dora_rtos_tick(&node, MS_NS(1200), 999ULL, 500U));

    /* Firmware min_recovery_frames cannot be lowered by host */
    {
        dora_rtos_node_t strict_rec;
        assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 64U, 32U, "strict-rec") == 0);
        assert(dora_rtos_node_init(&strict_rec, &shm, 100U, 50U, 5U, NULL, NULL) == 0);
        write_le32(cfg + 0, 100U);
        write_le32(cfg + 4, 0U);
        write_le32(cfg + 8, 0U);
        write_le32(cfg + 12, 1U); /* attempt lower 5 -> 1: clamped to 5 */
        push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 1U, 0U, 0ULL, cfg, 16U);
        assert(dora_rtos_poll_input(&strict_rec, MS_NS(10), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
        assert(strict_rec.recovery_frames == 5U);
        assert(strict_rec.stale_cmd_ms == 50U);

        write_le32(cfg + 12, 8U); /* raise 5 -> 8 allowed */
        push_frame(&shm, DORA_RTOS_PORT_WATCHDOG_CFG, 2U, 0U, 0ULL, cfg, 16U);
        assert(dora_rtos_poll_input(&strict_rec, MS_NS(20), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
        assert(strict_rec.recovery_frames == 8U);
    }

    /* set_require_crc(false) allows unsigned frames when explicitly configured */
    dora_rtos_node_set_require_crc(&node, false);
    {
        uint8_t nocrc_wire[64];
        size_t nocrc_len = 0U;
        dora_rtos_frame_hdr_t nh = {
            DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, DORA_RTOS_PORT_USER_BASE, 110U, 1U, 0U, 0ULL
        };
        assert(dora_rtos_encode_frame(&nh, in_p, nocrc_wire, sizeof(nocrc_wire), &nocrc_len) == 0);
        push_raw(&shm, nocrc_wire, nocrc_len);
        assert(dora_rtos_poll_input(&node, MS_NS(1210), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
    }

    /* Firmware explicitly initialized with timeout=0 allows unbounded tick */
    {
        dora_rtos_node_t unbounded;
        assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 4U, 64U, 32U, "unbounded") == 0);
        assert(dora_rtos_node_init(&unbounded, &shm, 0U, 0U, 1U, NULL, NULL) == 0);
        push_frame(&shm, DORA_RTOS_PORT_USER_BASE, 1U, 0U, 0ULL, in_p, 1U);
        assert(dora_rtos_poll_input(&unbounded, MS_NS(10), &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
        assert(!dora_rtos_tick(&unbounded, MS_NS(50000), 1000ULL, 0U));
    }

    return 0;
}
"#;

    let bin = compile_and_link_harness(&cc, tmp.path(), harness_src);
    let out = Command::new(&bin).output().expect("run edge case harness");
    assert!(
        out.status.success(),
        "edge case harness failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
}

#[test]
fn spsc_oversized_slot_skip_and_resync_parity() {
    let cc = require_c_compiler();
    let tmp = TempDirGuard::new("ring_skip_resync");

    // Verify Rust SpscSlotRing skips slot > out.len() and delivers next valid frame on 4096B stride SHM,
    // matching C spsc_try_pop when slot length > DORA_RTOS_MAX_FRAME_BYTES (2048).
    let mut mem = AlignedBuf([0u8; 32 * 1024]);
    let cfg = dora_node_rtos::shm::ShmLayoutConfig {
        tx_slot_count: 4,
        tx_slot_stride: 4096,
        rx_slot_count: 4,
        rx_slot_stride: 256,
        log_ring_capacity: 64,
    };
    let layout = dora_node_rtos::shm::compute_shm_layout(&cfg).expect("layout");
    unsafe {
        dora_node_rtos::shm::init_shm_region(mem.0.as_mut_ptr(), mem.0.len(), &cfg, b"skip-parity")
    }
    .expect("init shm");
    let base = mem.0.as_mut_ptr();
    let mut producer = unsafe {
        SpscSlotRing::from_raw(
            base.add(layout.tx_ring_offset as usize)
                .cast::<SpscControlBlock>(),
            base.add(layout.tx_slots_offset as usize),
            cfg.tx_slot_count,
            cfg.tx_slot_stride,
        )
    }
    .expect("producer");
    let mut consumer = unsafe {
        SpscSlotRing::from_raw(
            base.add(layout.tx_ring_offset as usize)
                .cast::<SpscControlBlock>(),
            base.add(layout.tx_slots_offset as usize),
            cfg.tx_slot_count,
            cfg.tx_slot_stride,
        )
    }
    .expect("consumer");

    assert!(producer.try_push(&[0xABu8; 2100]));
    assert!(producer.try_push(b"ok"));
    let mut small_buf = [0u8; 2048];
    assert_eq!(
        consumer.try_pop(&mut small_buf),
        Err(RingPopError::BufferTooSmall(2100))
    );
    assert_eq!(consumer.try_pop(&mut small_buf), Ok(Some(2)));
    assert_eq!(&small_buf[..2], b"ok");

    let harness_src = r#"
#include <assert.h>
#include <string.h>
#include "dora_rtos.h"

static void write_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

int main(void) {
    static uint8_t shm_mem[32768] __attribute__((aligned(64)));
    dora_rtos_shm_ctx_t shm;
    dora_rtos_node_t node;

    /* tx/rx slot_stride = 4096 > DORA_RTOS_MAX_FRAME_BYTES (2048) */
    assert(dora_rtos_shm_init(&shm, shm_mem, sizeof(shm_mem), 2U, 4096U, 64U, "c-skip") == 0);
    assert(dora_rtos_node_init(&node, &shm, 100U, 0U, 1U, NULL, NULL) == 0);

    /* Push valid-for-ring 2100B slot (> DORA_RTOS_MAX_FRAME_BYTES=2048), followed by valid user frame */
    {
        uint32_t head = __atomic_load_n(&shm.tx_ctrl->head, __ATOMIC_RELAXED);
        uint32_t idx = head & (shm.tx_slot_count - 1U);
        uint8_t *slot = shm.tx_slots + ((size_t)idx * (size_t)shm.tx_slot_stride);
        write_le32(slot, 2100U);
        memset(slot + 4U, 0xCD, 2100U);
        DORA_RTOS_DMB();
        __atomic_store_n(&shm.tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
    }
    {
        uint8_t wire[64];
        size_t wlen = 0U;
        dora_rtos_frame_hdr_t hdr = {
            DORA_RTOS_FRAME_MAGIC, DORA_RTOS_PROTO_VERSION, DORA_RTOS_PORT_USER_BASE, 1U, 3U,
            DORA_RTOS_FLAG_HAS_CRC, 0ULL
        };
        const uint8_t p[3] = { 1U, 2U, 3U };
        assert(dora_rtos_encode_frame(&hdr, p, wire, sizeof(wire), &wlen) == 0);
        uint32_t head = __atomic_load_n(&shm.tx_ctrl->head, __ATOMIC_RELAXED);
        uint32_t idx = head & (shm.tx_slot_count - 1U);
        uint8_t *slot = shm.tx_slots + ((size_t)idx * (size_t)shm.tx_slot_stride);
        write_le32(slot, (uint32_t)wlen);
        memcpy(slot + 4U, wire, wlen);
        DORA_RTOS_DMB();
        __atomic_store_n(&shm.tx_ctrl->head, head + 1U, __ATOMIC_RELEASE);
    }

    uint16_t pid = 0U, olen = 0U;
    uint32_t seq = 0U;
    uint64_t ts = 0ULL;
    uint8_t out_p[64];
    assert(dora_rtos_poll_input(&node, 1000000ULL, &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 1);
    assert(pid == DORA_RTOS_PORT_USER_BASE);
    assert(olen == 3U);
    assert(out_p[0] == 1U && out_p[1] == 2U && out_p[2] == 3U);
    assert(node.bad_len_frames == 1U);

    /* Wraparound head - tail > slot_count resyncs cleanly */
    __atomic_store_n(&shm.tx_ctrl->tail, UINT32_MAX, __ATOMIC_RELAXED);
    __atomic_store_n(&shm.tx_ctrl->head, 4U, __ATOMIC_RELEASE); /* diff = 5 > slot_count(2) */
    assert(dora_rtos_poll_input(&node, 2000000ULL, &pid, &seq, &ts, out_p, sizeof(out_p), &olen) == 0);
    assert(__atomic_load_n(&shm.tx_ctrl->tail, __ATOMIC_RELAXED) == 4U);
    return 0;
}
"#;

    let bin = compile_and_link_harness(&cc, tmp.path(), harness_src);
    let out = Command::new(&bin)
        .output()
        .expect("run ring skip parity harness");
    assert!(
        out.status.success(),
        "ring skip parity harness failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
}
