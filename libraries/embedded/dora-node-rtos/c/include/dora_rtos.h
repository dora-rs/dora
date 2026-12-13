#ifndef DORA_RTOS_H
#define DORA_RTOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Compiler/board-overridable full data memory barrier for SHM ordering. */
#ifndef DORA_RTOS_DMB
#if defined(__aarch64__) || defined(_M_ARM64)
#define DORA_RTOS_DMB() __asm__ volatile("dmb sy" ::: "memory")
#else
#define DORA_RTOS_DMB() __sync_synchronize()
#endif
#endif

#if defined(__GNUC__) || defined(__clang__)
#define DORA_RTOS_ALIGNED(n) __attribute__((aligned(n)))
#else
#define DORA_RTOS_ALIGNED(n)
#endif

/* Maximum wire frame scratch size (bytes) embedded in dora_rtos_node_t (zero heap). */
#ifndef DORA_RTOS_MAX_FRAME_BYTES
#define DORA_RTOS_MAX_FRAME_BYTES 2048U
#endif

/* Wire protocol constants */
#define DORA_RTOS_FRAME_MAGIC   0x44525431U /* "DRT1" */
#define DORA_RTOS_PROTO_VERSION 1U
#define DORA_RTOS_FRAME_HDR_LEN 24U
#define DORA_RTOS_CRC_LEN       2U

/* Reserved system ports (0..15); user application ports start at 16 */
#define DORA_RTOS_PORT_HEARTBEAT    0U
#define DORA_RTOS_PORT_WATCHDOG_CFG 1U
#define DORA_RTOS_PORT_STATE_REQ    2U
#define DORA_RTOS_PORT_STATE_RSP    3U
#define DORA_RTOS_PORT_SAFE_STOP    4U
#define DORA_RTOS_PORT_USER_BASE    16U

/* Frame flags (bitmask) */
#define DORA_RTOS_FLAG_HAS_CRC   (1U << 0)
#define DORA_RTOS_FLAG_RESET_SEQ (1U << 1)
#define DORA_RTOS_FLAG_SAFE_STOP (1U << 2)

/* Watchdog configuration flags (bitmask) */
#define DORA_RTOS_WDG_CFG_RESET_STATS           (1U << 0)
#define DORA_RTOS_WDG_CFG_CLEAR_SAFE_STOP_LATCH (1U << 1)
#define DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES   (1U << 2)

/* Shared-memory header constants */
#define DORA_RTOS_SHM_MAGIC            0x44525348U /* "DRSH" */
#define DORA_RTOS_SHM_VERSION          1U
#define DORA_RTOS_SHM_HEADER_LEN       128U
#define DORA_RTOS_DEFAULT_SLOT_COUNT   64U
#define DORA_RTOS_DEFAULT_SLOT_STRIDE  512U
#define DORA_RTOS_DEFAULT_LOG_CAPACITY 16384U

/* Autonomous link safety states */
#define DORA_RTOS_STATE_INIT               0U
#define DORA_RTOS_STATE_ONLINE             1U
#define DORA_RTOS_STATE_WATCHDOG_SAFE_STOP 2U
#define DORA_RTOS_STATE_RECOVERING         3U

/* Return codes */
#define DORA_RTOS_OK                     0
#define DORA_RTOS_ERR_INVALID_ARG       (-1)
#define DORA_RTOS_ERR_BUFFER_TOO_SMALL  (-2)
#define DORA_RTOS_ERR_PAYLOAD_TOO_LARGE (-3)
#define DORA_RTOS_ERR_TRUNCATED         (-4)
#define DORA_RTOS_ERR_BAD_MAGIC         (-5)
#define DORA_RTOS_ERR_UNSUPPORTED_VER   (-6)
#define DORA_RTOS_ERR_BAD_CRC           (-7)
#define DORA_RTOS_ERR_UNALIGNED         (-8)
#define DORA_RTOS_ERR_RING_FULL         (-9)
#define DORA_RTOS_ERR_MISSING_CRC       (-10)

/* 24-byte canonical little-endian wire frame header */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t port_id;
    uint32_t seq;
    uint16_t payload_len;
    uint16_t flags;
    uint64_t ts_ns;
} dora_rtos_frame_hdr_t;

/* 16-byte PORT_HEARTBEAT payload */
typedef struct {
    uint64_t host_ts_ns;
    uint64_t rtos_ts_ns;
} dora_rtos_heartbeat_t;

/* 16-byte PORT_WATCHDOG_CFG payload */
typedef struct {
    uint32_t watchdog_timeout_ms;
    uint32_t stale_cmd_ms;
    uint32_t flags;
    uint32_t recovery_frames;
} dora_rtos_watchdog_cfg_t;

/* 64-byte cache-line-aligned SPSC control block */
typedef struct DORA_RTOS_ALIGNED(64) {
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint32_t drops;
    uint32_t reserved[13];
} dora_rtos_spsc_ctrl_t;

/* 128-byte self-describing shared-memory region header */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t region_size;
    uint32_t flags;
    uint32_t tx_ring_offset;
    uint32_t tx_slot_count;
    uint32_t tx_slot_stride;
    uint32_t rx_ring_offset;
    uint32_t rx_slot_count;
    uint32_t rx_slot_stride;
    uint32_t log_ring_offset;
    uint32_t log_ring_capacity;
    uint32_t rtos_state;
    uint32_t rtos_boot_epoch;
    uint64_t rtos_ticks;
    uint64_t heartbeat_ts_ns;
    uint32_t tick_jitter_min_ns;
    uint32_t tick_jitter_max_ns;
    uint32_t tick_jitter_last_ns;
    uint32_t reserved0;
    uint8_t banner[40];
} dora_rtos_shm_hdr_t;

/* 64-byte PORT_STATE_RSP state snapshot */
typedef struct {
    uint32_t link_state;
    uint32_t watchdog_timeout_ms;
    uint32_t stale_cmd_ms;
    uint32_t valid_frames;
    uint32_t bad_crc_frames;
    uint32_t seq_gaps;
    uint32_t stale_frames;
    uint32_t watchdog_trips;
    uint32_t recoveries;
    uint32_t last_rx_seq;
    uint32_t last_recovery_us;
    uint32_t tick_jitter_max_ns;
    uint64_t rtos_ticks;
    uint32_t tx_drops;
    uint32_t rx_drops;
} dora_rtos_state_snapshot_t;

/* Attached shared-memory context (no heap allocation) */
typedef struct {
    dora_rtos_shm_hdr_t *hdr;
    dora_rtos_spsc_ctrl_t *tx_ctrl;
    uint8_t *tx_slots;
    uint32_t tx_slot_count;
    uint32_t tx_slot_stride;
    dora_rtos_spsc_ctrl_t *rx_ctrl;
    uint8_t *rx_slots;
    uint32_t rx_slot_count;
    uint32_t rx_slot_stride;
    dora_rtos_spsc_ctrl_t *log_ctrl;
    uint8_t *log_buf;
    uint32_t log_capacity;
    uint32_t region_size;
    uint32_t boot_epoch;
} dora_rtos_shm_ctx_t;

/* Autonomous RTOS-side node state.
 *
 * Thread-safety / concurrency contract:
 * `dora_rtos_node_t` is NOT internally synchronized (no mutex/spinlock is embedded).
 * While the underlying SHM SPSC rings support lock-free cross-core host <-> RTOS
 * access, ALL RTOS-side calls on a single `dora_rtos_node_t` instance
 * (`dora_rtos_poll_input`, `dora_rtos_send_output`, `dora_rtos_tick`,
 * `dora_rtos_get_snapshot`, `dora_rtos_node_set_require_crc`,
 * `dora_rtos_node_set_allow_heartbeat_refresh`) MUST be serialized
 * by the firmware (e.g., executed from a single task, or wrapped in
 * `taskENTER_CRITICAL()` / `taskEXIT_CRITICAL()` or a mutex).
 * `dora_rtos_log()` likewise assumes a single concurrent RTOS producer on `log_ctrl`. */
typedef struct {
    dora_rtos_shm_ctx_t *shm;
    void (*on_safe_stop)(void *user_ctx);
    void *user_ctx;
    uint32_t watchdog_timeout_ms;
    uint32_t max_timeout_ms;
    uint32_t stale_cmd_ms;
    uint32_t max_stale_cmd_ms;
    uint32_t recovery_frames;
    uint32_t min_recovery_frames;
    bool heartbeat_refreshes_watchdog;
    bool allow_heartbeat_refresh;
    bool use_crc;
    bool require_crc;
    uint32_t state;
    bool safe_stop_latched;
    bool has_refresh;
    bool has_trip;
    bool has_rx_seq;
    bool has_tick_jitter;
    bool clock_synced;
    uint64_t last_refresh_ns;
    uint64_t trip_ts_ns;
    uint32_t recovery_count;
    int64_t clock_offset_ns;
    uint32_t last_rx_seq;
    uint32_t tx_seq;
    uint32_t valid_frames;
    uint32_t bad_crc_frames;
    uint32_t bad_len_frames;
    uint32_t seq_gaps;
    uint32_t stale_frames;
    uint32_t watchdog_trips;
    uint32_t recoveries;
    uint32_t last_recovery_us;
    uint64_t rtos_ticks;
    uint32_t tick_jitter_min_ns;
    uint32_t tick_jitter_max_ns;
    uint32_t tick_jitter_last_ns;
    uint8_t io_buf[DORA_RTOS_MAX_FRAME_BYTES];
} dora_rtos_node_t;

/* Computes CRC-16/CCITT-FALSE (poly = 0x1021, init = 0xFFFF). */
uint16_t dora_rtos_crc16_ccitt(const uint8_t *data, size_t len);

/* Encodes header, payload (length from hdr->payload_len), and optional CRC into `out`.
 * Returns DORA_RTOS_OK (0) on success or negative error code on failure. */
int dora_rtos_encode_frame(
    const dora_rtos_frame_hdr_t *hdr,
    const uint8_t *payload,
    uint8_t *out,
    size_t out_cap,
    size_t *out_len
);

/* Validates and decodes a wire frame from `buf`, optionally requiring
 * `DORA_RTOS_FLAG_HAS_CRC`.
 * Returns DORA_RTOS_OK (0) on success, DORA_RTOS_ERR_MISSING_CRC if `require_crc`
 * is true and the frame lacks `DORA_RTOS_FLAG_HAS_CRC`, or another negative error code. */
int dora_rtos_decode_frame_checked(
    const uint8_t *buf,
    size_t buf_len,
    dora_rtos_frame_hdr_t *hdr_out,
    const uint8_t **payload_out,
    bool require_crc
);

/* Validates and decodes a wire frame from `buf` (equivalent to
 * `dora_rtos_decode_frame_checked(..., false)`).
 * Returns DORA_RTOS_OK (0) on success or negative error code on failure. */
int dora_rtos_decode_frame(
    const uint8_t *buf,
    size_t buf_len,
    dora_rtos_frame_hdr_t *hdr_out,
    const uint8_t **payload_out
);

/* Initializes an SHM region with cold-boot epoch increment and publish-magic-last ordering.
 * Returns DORA_RTOS_OK (0) on success or negative error code on failure. */
int dora_rtos_shm_init(
    dora_rtos_shm_ctx_t *shm,
    void *base,
    uint32_t region_size,
    uint32_t slot_count,
    uint32_t slot_stride,
    uint32_t log_cap,
    const char *banner
);

/* Initializes an RTOS node bound to an initialized SHM context.
 * Enables strict CRC checking on receive (`require_crc = true`) by default and
 * records firmware safety bounds (`max_timeout_ms`, `max_stale_cmd_ms`,
 * `min_recovery_frames`, `allow_heartbeat_refresh = false`) that host
 * `PORT_WATCHDOG_CFG` messages may tighten but never loosen.
 * Returns DORA_RTOS_OK (0) on success or negative error code on failure. */
int dora_rtos_node_init(
    dora_rtos_node_t *node,
    dora_rtos_shm_ctx_t *shm,
    uint32_t watchdog_timeout_ms,
    uint32_t stale_cmd_ms,
    uint32_t recovery_frames,
    void (*on_safe_stop)(void *user_ctx),
    void *user_ctx
);

/* Configures whether incoming frames on `node` must carry `DORA_RTOS_FLAG_HAS_CRC`
 * (default: true). Must be serialized with other calls on `node`. */
void dora_rtos_node_set_require_crc(dora_rtos_node_t *node, bool require_crc);

/* Configures whether the host is permitted to enable `heartbeat_refreshes_watchdog`
 * via `PORT_WATCHDOG_CFG` (default: false). Setting `allow` to false also disables
 * active heartbeat refresh immediately. Must be serialized with other calls on `node`. */
void dora_rtos_node_set_allow_heartbeat_refresh(dora_rtos_node_t *node, bool allow);

/* NOTE: All operations below on the same `dora_rtos_node_t *node`
 * (`dora_rtos_poll_input`, `dora_rtos_send_output`, `dora_rtos_tick`,
 * `dora_rtos_get_snapshot`) are NOT internally synchronized and MUST be
 * serialized by the caller (single task, `taskENTER_CRITICAL()`, or mutex). */

/* Drains control frames internally and delivers the next valid user frame (>= 16).
 * Returns 1 if a user frame was written to `payload_out`, 0 if none is available,
 * or negative error code on invalid arguments. */
int dora_rtos_poll_input(
    dora_rtos_node_t *node,
    uint64_t now_ns,
    uint16_t *port_id_out,
    uint32_t *seq_out,
    uint64_t *ts_ns_out,
    uint8_t *payload_out,
    uint16_t payload_cap,
    uint16_t *payload_len_out
);

/* Encodes and pushes a frame onto the RTOS->Host SPSC ring (`rx_ring` in SHM).
 * Returns DORA_RTOS_OK (0) on success or negative error code on failure. */
int dora_rtos_send_output(
    dora_rtos_node_t *node,
    uint16_t port_id,
    const uint8_t *payload,
    uint16_t payload_len,
    uint64_t now_ns
);

/* Updates RTOS tick/jitter telemetry and checks autonomous watchdog timeout.
 * Returns true if this tick newly transitioned into WATCHDOG_SAFE_STOP. */
bool dora_rtos_tick(
    dora_rtos_node_t *node,
    uint64_t now_ns,
    uint64_t rtos_ticks,
    uint32_t tick_jitter_ns
);

/* Non-blocking write of NUL-terminated `msg` into the SHM circular byte log ring. */
void dora_rtos_log(dora_rtos_node_t *node, const char *msg);

/* Populates a 64-byte state snapshot matching PORT_STATE_RSP wire layout. */
void dora_rtos_get_snapshot(
    const dora_rtos_node_t *node,
    dora_rtos_state_snapshot_t *out
);

#ifdef __cplusplus
}
#endif

#endif /* DORA_RTOS_H */
