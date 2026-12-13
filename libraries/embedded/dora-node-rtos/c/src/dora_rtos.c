#include "dora_rtos.h"

#include <string.h>

#define DORA_RTOS_NS_PER_MS 1000000ULL
#define DORA_RTOS_NS_PER_US 1000ULL
#define DORA_RTOS_SLOT_LEN_BYTES 4U

typedef enum {
    FRAME_ACT_DELIVER_USER = 0,
    FRAME_ACT_SUPPRESS_RECOVERING = 1,
    FRAME_ACT_SUPPRESS_LATCHED = 2,
    FRAME_ACT_DROP_STALE = 3,
    FRAME_ACT_SYSTEM_HANDLED = 4
} frame_action_t;

static uint16_t read_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_le32(const uint8_t *p) {
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static uint64_t read_le64(const uint8_t *p) {
    uint64_t v = 0ULL;
    for (size_t i = 0U; i < 8U; i++) {
        v |= ((uint64_t)p[i]) << (8U * i);
    }
    return v;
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
    for (size_t i = 0U; i < 8U; i++) {
        p[i] = (uint8_t)((v >> (8U * i)) & 0xFFU);
    }
}

/* Aligned 4-byte volatile SHM copy helpers with byte prefix/tail for odd lengths. */
static void shm_copy_to(uint8_t *dst, const uint8_t *src, size_t len) {
    size_t i = 0U;
    while (i < len && ((((uintptr_t)(dst + i)) & 3U) != 0U)) {
        *((volatile uint8_t *)(dst + i)) = src[i];
        i += 1U;
    }
    while (i + 4U <= len) {
        uint32_t word;
        memcpy(&word, src + i, 4U);
        *((volatile uint32_t *)(volatile void *)(dst + i)) = word;
        i += 4U;
    }
    while (i < len) {
        *((volatile uint8_t *)(dst + i)) = src[i];
        i += 1U;
    }
}

static void shm_copy_from(const uint8_t *src, uint8_t *dst, size_t len) {
    size_t i = 0U;
    while (i < len && ((((uintptr_t)(src + i)) & 3U) != 0U)) {
        dst[i] = *((const volatile uint8_t *)(src + i));
        i += 1U;
    }
    while (i + 4U <= len) {
        uint32_t word = *((const volatile uint32_t *)(const volatile void *)(src + i));
        memcpy(dst + i, &word, 4U);
        i += 4U;
    }
    while (i < len) {
        dst[i] = *((const volatile uint8_t *)(src + i));
        i += 1U;
    }
}

static void shm_zero(uint8_t *dst, size_t len) {
    size_t i = 0U;
    while (i < len && ((((uintptr_t)(dst + i)) & 3U) != 0U)) {
        *((volatile uint8_t *)(dst + i)) = 0U;
        i += 1U;
    }
    while (i + 4U <= len) {
        *((volatile uint32_t *)(volatile void *)(dst + i)) = 0U;
        i += 4U;
    }
    while (i < len) {
        *((volatile uint8_t *)(dst + i)) = 0U;
        i += 1U;
    }
}

static uint32_t shm_read_le32_aligned(const void *ptr) {
    uint32_t raw = __atomic_load_n((const volatile uint32_t *)ptr, __ATOMIC_RELAXED);
    uint8_t le[4];
    memcpy(le, &raw, 4U);
    return read_le32(le);
}

static void shm_write_le32_aligned(void *ptr, uint32_t val, int memorder) {
    uint8_t le[4];
    uint32_t raw;
    write_le32(le, val);
    memcpy(&raw, le, 4U);
    __atomic_store_n((volatile uint32_t *)ptr, raw, memorder);
}

static void shm_write_le64_aligned(void *ptr, uint64_t val) {
    uint8_t le[8];
    write_le64(le, val);
    if (sizeof(void *) >= 8U) {
        uint64_t raw;
        memcpy(&raw, le, 8U);
        *((volatile uint64_t *)ptr) = raw;
    } else {
        shm_copy_to((uint8_t *)ptr, le, 8U);
    }
}

/* Single-copy non-RMW drop counter increment for SPSC producers. */
static volatile uint32_t *spsc_field_ptr(dora_rtos_spsc_ctrl_t *ctrl, size_t offset) {
    return (volatile uint32_t *)(volatile void *)(((uint8_t *)(void *)ctrl) + offset);
}

static void spsc_record_drop(dora_rtos_spsc_ctrl_t *ctrl, uint32_t count) {
    volatile uint32_t *drops = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, drops));
    uint32_t cur = __atomic_load_n(drops, __ATOMIC_RELAXED);
    __atomic_store_n(drops, cur + count, __ATOMIC_RELAXED);
}

static bool spsc_try_push(
    dora_rtos_spsc_ctrl_t *ctrl,
    uint8_t *slots_base,
    uint32_t slot_count,
    uint32_t slot_stride,
    const uint8_t *frame,
    size_t frame_len
) {
    volatile uint32_t *head_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, head));
    volatile uint32_t *tail_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, tail));
    uint32_t head = __atomic_load_n(head_ptr, __ATOMIC_RELAXED);
    uint32_t tail = __atomic_load_n(tail_ptr, __ATOMIC_ACQUIRE);
    uint32_t max_frame = slot_stride - DORA_RTOS_SLOT_LEN_BYTES;

    if ((uint32_t)(head - tail) >= slot_count || frame_len > (size_t)max_frame) {
        spsc_record_drop(ctrl, 1U);
        return false;
    }

    uint32_t slot_idx = head & (slot_count - 1U);
    uint8_t *slot_ptr = slots_base + ((size_t)slot_idx * (size_t)slot_stride);
    uint8_t len_le[4];
    write_le32(len_le, (uint32_t)frame_len);
    shm_copy_to(slot_ptr, len_le, DORA_RTOS_SLOT_LEN_BYTES);
    if (frame_len > 0U) {
        shm_copy_to(slot_ptr + DORA_RTOS_SLOT_LEN_BYTES, frame, frame_len);
    }

    DORA_RTOS_DMB();
    __atomic_store_n(head_ptr, head + 1U, __ATOMIC_RELEASE);
    return true;
}

/* Returns 1 on frame popped, 0 if empty, -1 if slot length invalid/oversized (slot skipped). */
static int spsc_try_pop(
    dora_rtos_spsc_ctrl_t *ctrl,
    const uint8_t *slots_base,
    uint32_t slot_count,
    uint32_t slot_stride,
    uint8_t *out,
    size_t out_cap,
    size_t *out_len
) {
    volatile uint32_t *head_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, head));
    volatile uint32_t *tail_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, tail));
    uint32_t tail = __atomic_load_n(tail_ptr, __ATOMIC_RELAXED);
    uint32_t head = __atomic_load_n(head_ptr, __ATOMIC_ACQUIRE);
    uint32_t avail = (uint32_t)(head - tail);
    if (avail == 0U) {
        return 0;
    }
    if (avail > slot_count) {
        /* Corrupted/stale peer indices: resync tail to head rather than reading stale slots. */
        DORA_RTOS_DMB();
        __atomic_store_n(tail_ptr, head, __ATOMIC_RELEASE);
        return 0;
    }

    DORA_RTOS_DMB();
    uint32_t slot_idx = tail & (slot_count - 1U);
    const uint8_t *slot_ptr = slots_base + ((size_t)slot_idx * (size_t)slot_stride);
    uint8_t len_le[4];
    shm_copy_from(slot_ptr, len_le, DORA_RTOS_SLOT_LEN_BYTES);
    uint32_t frame_len = read_le32(len_le);
    uint32_t max_frame = slot_stride - DORA_RTOS_SLOT_LEN_BYTES;

    if (frame_len > max_frame || (size_t)frame_len > out_cap) {
        /* Skip corrupted or oversized slot so the consumer ring cannot wedge. */
        DORA_RTOS_DMB();
        __atomic_store_n(tail_ptr, tail + 1U, __ATOMIC_RELEASE);
        return -1;
    }

    if (frame_len > 0U) {
        shm_copy_from(slot_ptr + DORA_RTOS_SLOT_LEN_BYTES, out, (size_t)frame_len);
    }
    DORA_RTOS_DMB();
    __atomic_store_n(tail_ptr, tail + 1U, __ATOMIC_RELEASE);
    *out_len = (size_t)frame_len;
    return 1;
}

static bool is_power_of_two_u32(uint32_t v) {
    return v != 0U && (v & (v - 1U)) == 0U;
}

static bool checked_add_u32(uint32_t a, uint32_t b, uint32_t *out) {
    if (a > UINT32_MAX - b) {
        return false;
    }
    *out = a + b;
    return true;
}

static bool checked_mul_u32(uint32_t a, uint32_t b, uint32_t *out) {
    if (a != 0U && b > UINT32_MAX / a) {
        return false;
    }
    *out = a * b;
    return true;
}

static bool align_up_64_u32(uint32_t val, uint32_t *out) {
    uint32_t tmp;
    if (!checked_add_u32(val, 63U, &tmp)) {
        return false;
    }
    *out = tmp & ~63U;
    return true;
}

static void add_u64_carry(uint64_t a, uint64_t b, uint64_t *hi, uint64_t *lo) {
    uint64_t sum = a + b;
    *lo = sum;
    *hi = (sum < a) ? 1ULL : 0ULL;
}

static void sync_shm_state(const dora_rtos_node_t *node) {
    if (node->shm != NULL && node->shm->hdr != NULL) {
        shm_write_le32_aligned(&node->shm->hdr->rtos_state, node->state, __ATOMIC_RELEASE);
        DORA_RTOS_DMB();
    }
}

static void fsm_track_seq(dora_rtos_node_t *node, uint32_t seq, bool reset_seq) {
    if (reset_seq || !node->has_rx_seq) {
        node->last_rx_seq = seq;
        node->has_rx_seq = true;
    } else {
        if (seq != (uint32_t)(node->last_rx_seq + 1U)) {
            node->seq_gaps += 1U;
        }
        node->last_rx_seq = seq;
    }
}

static bool fsm_is_stale(const dora_rtos_node_t *node, uint64_t frame_ts_ns, uint64_t local_now_ns) {
    if (!node->clock_synced || node->stale_cmd_ms == 0U || frame_ts_ns == 0ULL) {
        return false;
    }
    uint64_t max_age_ns = (uint64_t)node->stale_cmd_ms * DORA_RTOS_NS_PER_MS;

    if (node->clock_offset_ns >= 0) {
        uint64_t lhs_hi, lhs_lo;
        uint64_t rhs_hi, rhs_lo;
        add_u64_carry(local_now_ns, (uint64_t)node->clock_offset_ns, &lhs_hi, &lhs_lo);
        add_u64_carry(frame_ts_ns, max_age_ns, &rhs_hi, &rhs_lo);
        return (lhs_hi > rhs_hi) || (lhs_hi == rhs_hi && lhs_lo > rhs_lo);
    }

    uint64_t neg_off = (node->clock_offset_ns == INT64_MIN)
                           ? ((uint64_t)INT64_MAX + 1ULL)
                           : (uint64_t)(-node->clock_offset_ns);
    uint64_t rhs_hi1, rhs_lo1, rhs_hi2, rhs_lo2;
    add_u64_carry(frame_ts_ns, max_age_ns, &rhs_hi1, &rhs_lo1);
    add_u64_carry(rhs_lo1, neg_off, &rhs_hi2, &rhs_lo2);
    uint64_t rhs_hi = rhs_hi1 + rhs_hi2;
    return (rhs_hi == 0ULL) && (local_now_ns > rhs_lo2);
}

static bool fsm_refresh_liveness(dora_rtos_node_t *node, uint64_t now_ns) {
    node->has_refresh = true;
    node->last_refresh_ns = now_ns;

    switch (node->state) {
    case DORA_RTOS_STATE_INIT:
        node->state = DORA_RTOS_STATE_ONLINE;
        node->recovery_count = 0U;
        sync_shm_state(node);
        return true;

    case DORA_RTOS_STATE_ONLINE:
        return true;

    case DORA_RTOS_STATE_WATCHDOG_SAFE_STOP:
    case DORA_RTOS_STATE_RECOVERING: {
        uint32_t needed = (node->recovery_frames == 0U) ? 1U : node->recovery_frames;
        if (node->recovery_count < UINT32_MAX) {
            node->recovery_count += 1U;
        }
        if (node->recovery_count >= needed) {
            node->state = DORA_RTOS_STATE_ONLINE;
            node->recovery_count = 0U;
            node->recoveries += 1U;
            if (node->has_trip) {
                uint64_t elapsed_us = (now_ns >= node->trip_ts_ns)
                                          ? ((now_ns - node->trip_ts_ns) / DORA_RTOS_NS_PER_US)
                                          : 0ULL;
                node->last_recovery_us =
                    (elapsed_us > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)elapsed_us;
                node->has_trip = false;
            }
            sync_shm_state(node);
            return true;
        }
        node->state = DORA_RTOS_STATE_RECOVERING;
        sync_shm_state(node);
        return false;
    }

    default:
        return false;
    }
}

static void fsm_on_explicit_safe_stop(dora_rtos_node_t *node, uint64_t now_ns) {
    node->safe_stop_latched = true;
    node->recovery_count = 0U;
    if (node->state != DORA_RTOS_STATE_WATCHDOG_SAFE_STOP) {
        node->state = DORA_RTOS_STATE_WATCHDOG_SAFE_STOP;
        node->has_trip = true;
        node->trip_ts_ns = now_ns;
        sync_shm_state(node);
    }
    if (node->on_safe_stop != NULL) {
        node->on_safe_stop(node->user_ctx);
    }
}

static frame_action_t fsm_on_valid_frame(
    dora_rtos_node_t *node,
    const dora_rtos_frame_hdr_t *hdr,
    uint64_t now_ns
) {
    bool reset_seq = (hdr->flags & DORA_RTOS_FLAG_RESET_SEQ) != 0U;
    node->valid_frames += 1U;
    fsm_track_seq(node, hdr->seq, reset_seq);

    if (hdr->port_id == DORA_RTOS_PORT_SAFE_STOP) {
        fsm_on_explicit_safe_stop(node, now_ns);
        return FRAME_ACT_SYSTEM_HANDLED;
    }

    if (hdr->port_id < DORA_RTOS_PORT_USER_BASE) {
        return FRAME_ACT_SYSTEM_HANDLED;
    }

    if (fsm_is_stale(node, hdr->ts_ns, now_ns)) {
        node->stale_frames += 1U;
        return FRAME_ACT_DROP_STALE;
    }

    if (node->safe_stop_latched) {
        /* DORA_RTOS_FLAG_RESET_SEQ only resets sequence baseline; it never clears latch. */
        return FRAME_ACT_SUPPRESS_LATCHED;
    }

    return fsm_refresh_liveness(node, now_ns) ? FRAME_ACT_DELIVER_USER
                                              : FRAME_ACT_SUPPRESS_RECOVERING;
}

static void fsm_on_heartbeat(dora_rtos_node_t *node, uint64_t host_ts_ns, uint64_t local_now_ns) {
    if (host_ts_ns >= local_now_ns) {
        uint64_t diff = host_ts_ns - local_now_ns;
        node->clock_offset_ns = (diff > (uint64_t)INT64_MAX) ? INT64_MAX : (int64_t)diff;
    } else {
        uint64_t diff = local_now_ns - host_ts_ns;
        node->clock_offset_ns = (diff > (uint64_t)INT64_MAX) ? INT64_MIN : -(int64_t)diff;
    }
    node->clock_synced = true;

    if (node->shm != NULL && node->shm->hdr != NULL) {
        shm_write_le64_aligned(&node->shm->hdr->heartbeat_ts_ns, local_now_ns);
        DORA_RTOS_DMB();
    }

    if (node->heartbeat_refreshes_watchdog && !node->safe_stop_latched) {
        (void)fsm_refresh_liveness(node, local_now_ns);
    }
}

static void fsm_apply_watchdog_cfg(dora_rtos_node_t *node, const dora_rtos_watchdog_cfg_t *cfg) {
    if (node->max_timeout_ms > 0U) {
        /* Host may tighten timeout, but never disable (0) or exceed firmware max_timeout_ms. */
        if (cfg->watchdog_timeout_ms > 0U) {
            node->watchdog_timeout_ms = (cfg->watchdog_timeout_ms < node->max_timeout_ms)
                                            ? cfg->watchdog_timeout_ms
                                            : node->max_timeout_ms;
        }
    } else {
        node->watchdog_timeout_ms = cfg->watchdog_timeout_ms;
    }
    if (node->max_stale_cmd_ms > 0U) {
        /* Host may tighten stale-command rejection, never disable (0) or exceed max_stale_cmd_ms. */
        if (cfg->stale_cmd_ms > 0U) {
            node->stale_cmd_ms = (cfg->stale_cmd_ms < node->max_stale_cmd_ms)
                                     ? cfg->stale_cmd_ms
                                     : node->max_stale_cmd_ms;
        }
    } else {
        node->stale_cmd_ms = cfg->stale_cmd_ms;
    }
    if (cfg->recovery_frames > 0U) {
        /* Host may increase recovery_frames, never drop below firmware min_recovery_frames. */
        node->recovery_frames = (cfg->recovery_frames > node->min_recovery_frames)
                                    ? cfg->recovery_frames
                                    : node->min_recovery_frames;
    }
    /* Enabling heartbeat_refreshes_watchdog requires explicit firmware opt-in. */
    node->heartbeat_refreshes_watchdog =
        node->allow_heartbeat_refresh &&
        ((cfg->flags & DORA_RTOS_WDG_CFG_HEARTBEAT_REFRESHES) != 0U);

    if ((cfg->flags & DORA_RTOS_WDG_CFG_CLEAR_SAFE_STOP_LATCH) != 0U) {
        node->safe_stop_latched = false;
    }
    if ((cfg->flags & DORA_RTOS_WDG_CFG_RESET_STATS) != 0U) {
        node->valid_frames = 0U;
        node->bad_crc_frames = 0U;
        node->bad_len_frames = 0U;
        node->seq_gaps = 0U;
        node->stale_frames = 0U;
        node->watchdog_trips = 0U;
        node->recoveries = 0U;
        node->last_recovery_us = 0U;
    }
}

static int send_frame_internal(
    dora_rtos_node_t *node,
    uint16_t port_id,
    const uint8_t *payload,
    uint16_t payload_len,
    uint64_t now_ns
) {
    if (node == NULL || node->shm == NULL || node->shm->rx_ctrl == NULL ||
        node->shm->rx_slots == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }
    if (payload_len > 0U && payload == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    uint16_t flags = node->use_crc ? DORA_RTOS_FLAG_HAS_CRC : 0U;
    if (node->state == DORA_RTOS_STATE_WATCHDOG_SAFE_STOP) {
        flags = (uint16_t)(flags | DORA_RTOS_FLAG_SAFE_STOP);
    }

    dora_rtos_frame_hdr_t hdr;
    hdr.magic = DORA_RTOS_FRAME_MAGIC;
    hdr.version = DORA_RTOS_PROTO_VERSION;
    hdr.port_id = port_id;
    hdr.seq = node->tx_seq;
    hdr.payload_len = payload_len;
    hdr.flags = flags;
    hdr.ts_ns = now_ns;

    size_t encoded_len = 0U;
    int rc = dora_rtos_encode_frame(&hdr, payload, node->io_buf, sizeof(node->io_buf), &encoded_len);
    if (rc != DORA_RTOS_OK) {
        return rc;
    }

    if (!spsc_try_push(
            node->shm->rx_ctrl,
            node->shm->rx_slots,
            node->shm->rx_slot_count,
            node->shm->rx_slot_stride,
            node->io_buf,
            encoded_len
        )) {
        return DORA_RTOS_ERR_RING_FULL;
    }

    node->tx_seq += 1U;
    return DORA_RTOS_OK;
}

uint16_t dora_rtos_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    if (data == NULL && len > 0U) {
        return crc;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)(((uint32_t)crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)((uint32_t)crc << 1U);
            }
        }
    }
    return crc;
}

int dora_rtos_encode_frame(
    const dora_rtos_frame_hdr_t *hdr,
    const uint8_t *payload,
    uint8_t *out,
    size_t out_cap,
    size_t *out_len
) {
    if (hdr == NULL || out == NULL || out_len == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }
    if (hdr->payload_len > 0U && payload == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    bool has_crc = (hdr->flags & DORA_RTOS_FLAG_HAS_CRC) != 0U;
    size_t frame_without_crc = (size_t)DORA_RTOS_FRAME_HDR_LEN + (size_t)hdr->payload_len;
    size_t total_len = frame_without_crc + (has_crc ? (size_t)DORA_RTOS_CRC_LEN : 0U);
    if (out_cap < total_len) {
        return DORA_RTOS_ERR_BUFFER_TOO_SMALL;
    }

    write_le32(out + 0x00, hdr->magic);
    write_le16(out + 0x04, hdr->version);
    write_le16(out + 0x06, hdr->port_id);
    write_le32(out + 0x08, hdr->seq);
    write_le16(out + 0x0C, hdr->payload_len);
    write_le16(out + 0x0E, hdr->flags);
    write_le64(out + 0x10, hdr->ts_ns);

    if (hdr->payload_len > 0U) {
        memcpy(out + DORA_RTOS_FRAME_HDR_LEN, payload, (size_t)hdr->payload_len);
    }

    if (has_crc) {
        uint16_t crc = dora_rtos_crc16_ccitt(out, frame_without_crc);
        write_le16(out + frame_without_crc, crc);
    }

    *out_len = total_len;
    return DORA_RTOS_OK;
}

int dora_rtos_decode_frame_checked(
    const uint8_t *buf,
    size_t buf_len,
    dora_rtos_frame_hdr_t *hdr_out,
    const uint8_t **payload_out,
    bool require_crc
) {
    if (buf == NULL || hdr_out == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }
    if (buf_len < (size_t)DORA_RTOS_FRAME_HDR_LEN) {
        return DORA_RTOS_ERR_TRUNCATED;
    }

    dora_rtos_frame_hdr_t hdr;
    hdr.magic = read_le32(buf + 0x00);
    hdr.version = read_le16(buf + 0x04);
    hdr.port_id = read_le16(buf + 0x06);
    hdr.seq = read_le32(buf + 0x08);
    hdr.payload_len = read_le16(buf + 0x0C);
    hdr.flags = read_le16(buf + 0x0E);
    hdr.ts_ns = read_le64(buf + 0x10);

    if (hdr.magic != DORA_RTOS_FRAME_MAGIC) {
        return DORA_RTOS_ERR_BAD_MAGIC;
    }
    if (hdr.version != DORA_RTOS_PROTO_VERSION) {
        return DORA_RTOS_ERR_UNSUPPORTED_VER;
    }

    bool has_crc = (hdr.flags & DORA_RTOS_FLAG_HAS_CRC) != 0U;
    size_t frame_without_crc = (size_t)DORA_RTOS_FRAME_HDR_LEN + (size_t)hdr.payload_len;
    size_t expected_len = frame_without_crc + (has_crc ? (size_t)DORA_RTOS_CRC_LEN : 0U);
    if (buf_len < expected_len) {
        return DORA_RTOS_ERR_TRUNCATED;
    }

    if (require_crc && !has_crc) {
        return DORA_RTOS_ERR_MISSING_CRC;
    }

    if (has_crc) {
        uint16_t actual = read_le16(buf + frame_without_crc);
        uint16_t expected = dora_rtos_crc16_ccitt(buf, frame_without_crc);
        if (actual != expected) {
            return DORA_RTOS_ERR_BAD_CRC;
        }
    }

    *hdr_out = hdr;
    if (payload_out != NULL) {
        *payload_out = buf + DORA_RTOS_FRAME_HDR_LEN;
    }
    return DORA_RTOS_OK;
}

int dora_rtos_decode_frame(
    const uint8_t *buf,
    size_t buf_len,
    dora_rtos_frame_hdr_t *hdr_out,
    const uint8_t **payload_out
) {
    return dora_rtos_decode_frame_checked(buf, buf_len, hdr_out, payload_out, false);
}

int dora_rtos_shm_init(
    dora_rtos_shm_ctx_t *shm,
    void *base,
    uint32_t region_size,
    uint32_t slot_count,
    uint32_t slot_stride,
    uint32_t log_cap,
    const char *banner
) {
    if (shm == NULL || base == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }
    if ((((uintptr_t)base) & 7U) != 0U) {
        return DORA_RTOS_ERR_UNALIGNED;
    }
    if (!is_power_of_two_u32(slot_count) || slot_stride < 26U || (slot_stride % 8U) != 0U ||
        !is_power_of_two_u32(log_cap)) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    uint32_t ctrl_len = (uint32_t)sizeof(dora_rtos_spsc_ctrl_t);
    uint32_t tx_ring_offset = 0U;
    uint32_t tx_slots_offset = 0U;
    uint32_t tx_slots_bytes = 0U;
    uint32_t tx_end = 0U;
    uint32_t rx_ring_offset = 0U;
    uint32_t rx_slots_offset = 0U;
    uint32_t rx_slots_bytes = 0U;
    uint32_t rx_end = 0U;
    uint32_t log_ring_offset = 0U;
    uint32_t log_buf_offset = 0U;
    uint32_t total_size = 0U;

    if (!align_up_64_u32(DORA_RTOS_SHM_HEADER_LEN, &tx_ring_offset) ||
        !checked_add_u32(tx_ring_offset, ctrl_len, &tx_slots_offset) ||
        !checked_mul_u32(slot_count, slot_stride, &tx_slots_bytes) ||
        !checked_add_u32(tx_slots_offset, tx_slots_bytes, &tx_end) ||
        !align_up_64_u32(tx_end, &rx_ring_offset) ||
        !checked_add_u32(rx_ring_offset, ctrl_len, &rx_slots_offset) ||
        !checked_mul_u32(slot_count, slot_stride, &rx_slots_bytes) ||
        !checked_add_u32(rx_slots_offset, rx_slots_bytes, &rx_end) ||
        !align_up_64_u32(rx_end, &log_ring_offset) ||
        !checked_add_u32(log_ring_offset, ctrl_len, &log_buf_offset) ||
        !checked_add_u32(log_buf_offset, log_cap, &total_size)) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    if (region_size < total_size) {
        return DORA_RTOS_ERR_BUFFER_TOO_SMALL;
    }

    uint8_t *base_u8 = (uint8_t *)base;
    dora_rtos_shm_hdr_t *hdr_ptr = (dora_rtos_shm_hdr_t *)base;

    uint32_t prev_magic = shm_read_le32_aligned(&hdr_ptr->magic);
    uint32_t prev_epoch =
        (prev_magic == DORA_RTOS_SHM_MAGIC) ? shm_read_le32_aligned(&hdr_ptr->rtos_boot_epoch) : 0U;
    uint32_t next_epoch = (prev_epoch == UINT32_MAX) ? 1U : (prev_epoch + 1U);

    /* Publish magic=0 first so observing peers detect PeerRebooting before rings are wiped. */
    shm_write_le32_aligned(&hdr_ptr->magic, 0U, __ATOMIC_RELAXED);
    DORA_RTOS_DMB();

    shm_zero(base_u8 + 4U, (size_t)total_size - 4U);

    uint8_t hdr_bytes[DORA_RTOS_SHM_HEADER_LEN];
    memset(hdr_bytes, 0, sizeof(hdr_bytes));
    write_le32(hdr_bytes + 0x00, 0U);
    write_le32(hdr_bytes + 0x04, DORA_RTOS_SHM_VERSION);
    write_le32(hdr_bytes + 0x08, total_size);
    write_le32(hdr_bytes + 0x0C, 0U);
    write_le32(hdr_bytes + 0x10, tx_ring_offset);
    write_le32(hdr_bytes + 0x14, slot_count);
    write_le32(hdr_bytes + 0x18, slot_stride);
    write_le32(hdr_bytes + 0x1C, rx_ring_offset);
    write_le32(hdr_bytes + 0x20, slot_count);
    write_le32(hdr_bytes + 0x24, slot_stride);
    write_le32(hdr_bytes + 0x28, log_ring_offset);
    write_le32(hdr_bytes + 0x2C, log_cap);
    write_le32(hdr_bytes + 0x30, DORA_RTOS_STATE_INIT);
    write_le32(hdr_bytes + 0x34, next_epoch);
    write_le64(hdr_bytes + 0x38, 0ULL);
    write_le64(hdr_bytes + 0x40, 0ULL);
    write_le32(hdr_bytes + 0x48, 0U);
    write_le32(hdr_bytes + 0x4C, 0U);
    write_le32(hdr_bytes + 0x50, 0U);
    write_le32(hdr_bytes + 0x54, 0U);

    if (banner != NULL) {
        for (size_t i = 0U; i < 39U && banner[i] != '\0'; i++) {
            hdr_bytes[0x58 + i] = (uint8_t)banner[i];
        }
    }

    shm_copy_to(base_u8 + 4U, hdr_bytes + 4U, (size_t)DORA_RTOS_SHM_HEADER_LEN - 4U);
    DORA_RTOS_DMB();

    /* Publish SHM_MAGIC last so Linux observes complete geometry and incremented epoch. */
    shm_write_le32_aligned(&hdr_ptr->magic, DORA_RTOS_SHM_MAGIC, __ATOMIC_RELEASE);
    DORA_RTOS_DMB();

    shm->hdr = hdr_ptr;
    shm->tx_ctrl = (dora_rtos_spsc_ctrl_t *)(void *)(base_u8 + tx_ring_offset);
    shm->tx_slots = base_u8 + tx_slots_offset;
    shm->tx_slot_count = slot_count;
    shm->tx_slot_stride = slot_stride;
    shm->rx_ctrl = (dora_rtos_spsc_ctrl_t *)(void *)(base_u8 + rx_ring_offset);
    shm->rx_slots = base_u8 + rx_slots_offset;
    shm->rx_slot_count = slot_count;
    shm->rx_slot_stride = slot_stride;
    shm->log_ctrl = (dora_rtos_spsc_ctrl_t *)(void *)(base_u8 + log_ring_offset);
    shm->log_buf = base_u8 + log_buf_offset;
    shm->log_capacity = log_cap;
    shm->region_size = total_size;
    shm->boot_epoch = next_epoch;

    return DORA_RTOS_OK;
}

int dora_rtos_node_init(
    dora_rtos_node_t *node,
    dora_rtos_shm_ctx_t *shm,
    uint32_t watchdog_timeout_ms,
    uint32_t stale_cmd_ms,
    uint32_t recovery_frames,
    void (*on_safe_stop)(void *user_ctx),
    void *user_ctx
) {
    if (node == NULL || shm == NULL || shm->hdr == NULL || shm->tx_ctrl == NULL ||
        shm->rx_ctrl == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    memset(node, 0, sizeof(*node));
    node->shm = shm;
    node->on_safe_stop = on_safe_stop;
    node->user_ctx = user_ctx;
    node->watchdog_timeout_ms = watchdog_timeout_ms;
    node->max_timeout_ms = watchdog_timeout_ms;
    node->stale_cmd_ms = stale_cmd_ms;
    node->max_stale_cmd_ms = stale_cmd_ms;
    node->recovery_frames = (recovery_frames == 0U) ? 1U : recovery_frames;
    node->min_recovery_frames = node->recovery_frames;
    node->heartbeat_refreshes_watchdog = false;
    node->allow_heartbeat_refresh = false;
    node->use_crc = true;
    node->require_crc = true;
    node->clock_synced = false;
    node->state = DORA_RTOS_STATE_INIT;
    node->tx_seq = 1U;

    sync_shm_state(node);
    return DORA_RTOS_OK;
}

void dora_rtos_node_set_require_crc(dora_rtos_node_t *node, bool require_crc) {
    if (node != NULL) {
        node->require_crc = require_crc;
    }
}

void dora_rtos_node_set_allow_heartbeat_refresh(dora_rtos_node_t *node, bool allow) {
    if (node != NULL) {
        node->allow_heartbeat_refresh = allow;
        if (!allow) {
            node->heartbeat_refreshes_watchdog = false;
        }
    }
}

int dora_rtos_poll_input(
    dora_rtos_node_t *node,
    uint64_t now_ns,
    uint16_t *port_id_out,
    uint32_t *seq_out,
    uint64_t *ts_ns_out,
    uint8_t *payload_out,
    uint16_t payload_cap,
    uint16_t *payload_len_out
) {
    if (node == NULL || node->shm == NULL || node->shm->tx_ctrl == NULL ||
        node->shm->tx_slots == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }
    if (payload_cap > 0U && payload_out == NULL) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    for (;;) {
        size_t raw_len = 0U;
        int pop_rc = spsc_try_pop(
            node->shm->tx_ctrl,
            node->shm->tx_slots,
            node->shm->tx_slot_count,
            node->shm->tx_slot_stride,
            node->io_buf,
            sizeof(node->io_buf),
            &raw_len
        );
        if (pop_rc == 0) {
            if (payload_len_out != NULL) {
                *payload_len_out = 0U;
            }
            return 0;
        }
        if (pop_rc < 0) {
            node->bad_len_frames += 1U;
            continue;
        }

        dora_rtos_frame_hdr_t hdr;
        const uint8_t *payload = NULL;
        int dec_rc = dora_rtos_decode_frame_checked(
            node->io_buf, raw_len, &hdr, &payload, node->require_crc
        );
        if (dec_rc == DORA_RTOS_ERR_BAD_CRC || dec_rc == DORA_RTOS_ERR_MISSING_CRC) {
            node->bad_crc_frames += 1U;
            continue;
        }
        if (dec_rc != DORA_RTOS_OK) {
            node->bad_len_frames += 1U;
            continue;
        }

        switch (hdr.port_id) {
        case DORA_RTOS_PORT_HEARTBEAT: {
            if (hdr.payload_len != 16U) {
                node->bad_len_frames += 1U;
                continue;
            }
            uint64_t host_ts_ns = read_le64(payload + 0U);
            (void)fsm_on_valid_frame(node, &hdr, now_ns);
            fsm_on_heartbeat(node, host_ts_ns, now_ns);

            uint8_t reply[16];
            write_le64(reply + 0U, host_ts_ns);
            write_le64(reply + 8U, now_ns);
            (void)send_frame_internal(
                node, DORA_RTOS_PORT_HEARTBEAT, reply, (uint16_t)sizeof(reply), now_ns
            );
            break;
        }

        case DORA_RTOS_PORT_WATCHDOG_CFG: {
            if (hdr.payload_len != 16U) {
                node->bad_len_frames += 1U;
                continue;
            }
            dora_rtos_watchdog_cfg_t cfg;
            cfg.watchdog_timeout_ms = read_le32(payload + 0U);
            cfg.stale_cmd_ms = read_le32(payload + 4U);
            cfg.flags = read_le32(payload + 8U);
            cfg.recovery_frames = read_le32(payload + 12U);
            (void)fsm_on_valid_frame(node, &hdr, now_ns);
            fsm_apply_watchdog_cfg(node, &cfg);
            break;
        }

        case DORA_RTOS_PORT_STATE_REQ: {
            if (hdr.payload_len != 0U) {
                node->bad_len_frames += 1U;
                continue;
            }
            (void)fsm_on_valid_frame(node, &hdr, now_ns);

            dora_rtos_state_snapshot_t snap;
            dora_rtos_get_snapshot(node, &snap);
            uint8_t snap_bytes[64];
            write_le32(snap_bytes + 0x00, snap.link_state);
            write_le32(snap_bytes + 0x04, snap.watchdog_timeout_ms);
            write_le32(snap_bytes + 0x08, snap.stale_cmd_ms);
            write_le32(snap_bytes + 0x0C, snap.valid_frames);
            write_le32(snap_bytes + 0x10, snap.bad_crc_frames);
            write_le32(snap_bytes + 0x14, snap.seq_gaps);
            write_le32(snap_bytes + 0x18, snap.stale_frames);
            write_le32(snap_bytes + 0x1C, snap.watchdog_trips);
            write_le32(snap_bytes + 0x20, snap.recoveries);
            write_le32(snap_bytes + 0x24, snap.last_rx_seq);
            write_le32(snap_bytes + 0x28, snap.last_recovery_us);
            write_le32(snap_bytes + 0x2C, snap.tick_jitter_max_ns);
            write_le64(snap_bytes + 0x30, snap.rtos_ticks);
            write_le32(snap_bytes + 0x38, snap.tx_drops);
            write_le32(snap_bytes + 0x3C, snap.rx_drops);

            (void)send_frame_internal(
                node, DORA_RTOS_PORT_STATE_RSP, snap_bytes, (uint16_t)sizeof(snap_bytes), now_ns
            );
            break;
        }

        case DORA_RTOS_PORT_SAFE_STOP:
            (void)fsm_on_valid_frame(node, &hdr, now_ns);
            break;

        default:
            if (hdr.port_id < DORA_RTOS_PORT_USER_BASE) {
                (void)fsm_on_valid_frame(node, &hdr, now_ns);
                break;
            }
            if (hdr.payload_len > payload_cap) {
                node->bad_len_frames += 1U;
                continue;
            }
            if (fsm_on_valid_frame(node, &hdr, now_ns) == FRAME_ACT_DELIVER_USER) {
                if (hdr.payload_len > 0U) {
                    memcpy(payload_out, payload, (size_t)hdr.payload_len);
                }
                if (port_id_out != NULL) {
                    *port_id_out = hdr.port_id;
                }
                if (seq_out != NULL) {
                    *seq_out = hdr.seq;
                }
                if (ts_ns_out != NULL) {
                    *ts_ns_out = hdr.ts_ns;
                }
                if (payload_len_out != NULL) {
                    *payload_len_out = hdr.payload_len;
                }
                return 1;
            }
            break;
        }
    }
}

int dora_rtos_send_output(
    dora_rtos_node_t *node,
    uint16_t port_id,
    const uint8_t *payload,
    uint16_t payload_len,
    uint64_t now_ns
) {
    return send_frame_internal(node, port_id, payload, payload_len, now_ns);
}

bool dora_rtos_tick(
    dora_rtos_node_t *node,
    uint64_t now_ns,
    uint64_t rtos_ticks,
    uint32_t tick_jitter_ns
) {
    if (node == NULL) {
        return false;
    }

    node->rtos_ticks = rtos_ticks;
    node->tick_jitter_last_ns = tick_jitter_ns;
    if (!node->has_tick_jitter) {
        node->tick_jitter_min_ns = tick_jitter_ns;
        node->tick_jitter_max_ns = tick_jitter_ns;
        node->has_tick_jitter = true;
    } else {
        if (tick_jitter_ns < node->tick_jitter_min_ns) {
            node->tick_jitter_min_ns = tick_jitter_ns;
        }
        if (tick_jitter_ns > node->tick_jitter_max_ns) {
            node->tick_jitter_max_ns = tick_jitter_ns;
        }
    }

    bool tripped = false;
    if (node->watchdog_timeout_ms > 0U &&
        (node->state == DORA_RTOS_STATE_ONLINE || node->state == DORA_RTOS_STATE_RECOVERING) &&
        node->has_refresh) {
        uint64_t timeout_ns = (uint64_t)node->watchdog_timeout_ms * DORA_RTOS_NS_PER_MS;
        uint64_t elapsed_ns =
            (now_ns >= node->last_refresh_ns) ? (now_ns - node->last_refresh_ns) : 0ULL;
        if (elapsed_ns > timeout_ns) {
            node->state = DORA_RTOS_STATE_WATCHDOG_SAFE_STOP;
            node->watchdog_trips += 1U;
            node->has_trip = true;
            node->trip_ts_ns = now_ns;
            node->recovery_count = 0U;
            tripped = true;
        }
    }

    if (node->shm != NULL && node->shm->hdr != NULL) {
        dora_rtos_shm_hdr_t *hdr = node->shm->hdr;
        shm_write_le64_aligned(&hdr->rtos_ticks, node->rtos_ticks);
        shm_write_le64_aligned(&hdr->heartbeat_ts_ns, now_ns);
        shm_write_le32_aligned(&hdr->tick_jitter_min_ns, node->tick_jitter_min_ns, __ATOMIC_RELAXED);
        shm_write_le32_aligned(&hdr->tick_jitter_max_ns, node->tick_jitter_max_ns, __ATOMIC_RELAXED);
        shm_write_le32_aligned(
            &hdr->tick_jitter_last_ns, node->tick_jitter_last_ns, __ATOMIC_RELAXED
        );
        shm_write_le32_aligned(&hdr->rtos_state, node->state, __ATOMIC_RELEASE);
        DORA_RTOS_DMB();
    }

    if (tripped && node->on_safe_stop != NULL) {
        node->on_safe_stop(node->user_ctx);
    }

    return tripped;
}

void dora_rtos_log(dora_rtos_node_t *node, const char *msg) {
    if (node == NULL || node->shm == NULL || node->shm->log_ctrl == NULL ||
        node->shm->log_buf == NULL || msg == NULL) {
        return;
    }
    size_t len = strlen(msg);
    if (len == 0U) {
        return;
    }

    dora_rtos_spsc_ctrl_t *ctrl = node->shm->log_ctrl;
    uint32_t cap = node->shm->log_capacity;
    if (cap == 0U || (cap & (cap - 1U)) != 0U) {
        return;
    }

    volatile uint32_t *head_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, head));
    volatile uint32_t *tail_ptr = spsc_field_ptr(ctrl, offsetof(dora_rtos_spsc_ctrl_t, tail));
    uint32_t head = __atomic_load_n(head_ptr, __ATOMIC_RELAXED);
    uint32_t tail = __atomic_load_n(tail_ptr, __ATOMIC_ACQUIRE);
    uint32_t used = head - tail;
    uint32_t free_bytes = (used >= cap) ? 0U : (cap - used);
    size_t to_write = (len < (size_t)free_bytes) ? len : (size_t)free_bytes;
    size_t dropped = len - to_write;

    if (to_write > 0U) {
        uint32_t start = head & (cap - 1U);
        size_t to_end = (size_t)cap - (size_t)start;
        size_t first = (to_write < to_end) ? to_write : to_end;
        size_t second = to_write - first;

        shm_copy_to(node->shm->log_buf + start, (const uint8_t *)msg, first);
        if (second > 0U) {
            shm_copy_to(node->shm->log_buf, (const uint8_t *)msg + first, second);
        }
        DORA_RTOS_DMB();
        __atomic_store_n(head_ptr, head + (uint32_t)to_write, __ATOMIC_RELEASE);
    }

    if (dropped > 0U) {
        uint32_t delta = (dropped > (size_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)dropped;
        spsc_record_drop(ctrl, delta);
    }
}

void dora_rtos_get_snapshot(const dora_rtos_node_t *node, dora_rtos_state_snapshot_t *out) {
    if (node == NULL || out == NULL) {
        return;
    }

    out->link_state = node->state;
    out->watchdog_timeout_ms = node->watchdog_timeout_ms;
    out->stale_cmd_ms = node->stale_cmd_ms;
    out->valid_frames = node->valid_frames;
    out->bad_crc_frames = node->bad_crc_frames;
    out->seq_gaps = node->seq_gaps;
    out->stale_frames = node->stale_frames;
    out->watchdog_trips = node->watchdog_trips;
    out->recoveries = node->recoveries;
    out->last_rx_seq = node->last_rx_seq;
    out->last_recovery_us = node->last_recovery_us;
    out->tick_jitter_max_ns = node->tick_jitter_max_ns;
    out->rtos_ticks = node->rtos_ticks;

    /* RTOS TX is SHM rx_ring (RTOS->Host); RTOS RX is SHM tx_ring (Host->RTOS). */
    out->tx_drops =
        (node->shm != NULL && node->shm->rx_ctrl != NULL)
            ? __atomic_load_n(
                  spsc_field_ptr(node->shm->rx_ctrl, offsetof(dora_rtos_spsc_ctrl_t, drops)),
                  __ATOMIC_RELAXED
              )
            : 0U;
    out->rx_drops =
        (node->shm != NULL && node->shm->tx_ctrl != NULL)
            ? __atomic_load_n(
                  spsc_field_ptr(node->shm->tx_ctrl, offsetof(dora_rtos_spsc_ctrl_t, drops)),
                  __ATOMIC_RELAXED
              )
            : 0U;
}
