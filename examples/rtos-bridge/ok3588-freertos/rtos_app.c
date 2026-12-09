/* SPDX-License-Identifier: Apache-2.0 */
/*
 * OK3588-C (RK3588 Cortex-A55 CPU3 AMP) FreeRTOS reference glue for dora-rtos-bridge.
 *
 * Shared-memory carveout layout (2 MiB non-cacheable DDR at 0x05E00000):
 *   - 0x05E00000 .. 0x05E0FFFF (64 KiB, offset 0x00000):
 *       Left untouched for rk3588_amp_loader.ko lifecycle control
 *       (amp_cli load / start / stop and PSCI_CPU_OFF).
 *   - 0x05E10000 .. 0x05FFFFFF (1.94 MiB, offset 0x10000, size 0x1F0000):
 *       Owned by dora_rtos_shm_init() for the dual-SPSC frame rings and
 *       circular byte log ring mapped by dora-rtos-bridge-node.
 *
 * Integration modes:
 *   1. Standalone entry: compile with dora_rtos.c and your FreeRTOS kernel/BSP.
 *   2. Embedded in existing BSP main.c: compile with -DDORA_RTOS_APP_NO_MAIN
 *      (and -DDORA_RTOS_APP_NO_TICK_HOOK if BSP already defines vApplicationTickHook),
 *      then call dora_rtos_app_start_tasks() before vTaskStartScheduler() and
 *      dora_rtos_app_tick_hook() from your 1 kHz tick hook.
 *   3. Host syntax check: compile with -DDORA_RTOS_HOST_SYNTAX_CHECK -fsyntax-only.
 */

#include "dora_rtos.h"

#include <stdint.h>
#include <string.h>

#ifdef DORA_RTOS_HOST_SYNTAX_CHECK
#if defined(__GNUC__) || defined(__clang__)
#define DORA_RTOS_HOST_STUB_FN static inline __attribute__((unused))
#else
#define DORA_RTOS_HOST_STUB_FN static inline
#endif

typedef uint32_t TickType_t;
typedef long BaseType_t;
typedef unsigned long UBaseType_t;
typedef void *TaskHandle_t;

#define pdPASS ((BaseType_t)1)
#define configTICK_RATE_HZ 1000U
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))

DORA_RTOS_HOST_STUB_FN TickType_t xTaskGetTickCount(void) {
    return (TickType_t)0U;
}

DORA_RTOS_HOST_STUB_FN void vTaskDelayUntil(TickType_t *prev_wake, TickType_t inc) {
    if (prev_wake != NULL) {
        *prev_wake += inc;
    }
}

DORA_RTOS_HOST_STUB_FN void taskENTER_CRITICAL(void) {}
DORA_RTOS_HOST_STUB_FN void taskEXIT_CRITICAL(void) {}
DORA_RTOS_HOST_STUB_FN void taskYIELD(void) {}

DORA_RTOS_HOST_STUB_FN BaseType_t xTaskCreate(
    void (*task_fn)(void *),
    const char *name,
    uint16_t stack_depth,
    void *params,
    UBaseType_t priority,
    TaskHandle_t *created
) {
    (void)task_fn;
    (void)name;
    (void)stack_depth;
    (void)params;
    (void)priority;
    if (created != NULL) {
        *created = NULL;
    }
    return pdPASS;
}

DORA_RTOS_HOST_STUB_FN void vTaskStartScheduler(void) {}
#else
#include "FreeRTOS.h"
#include "task.h"
#endif

/* OK3588-C AMP shared-memory geometry matching dataflow.yml */
#define OK3588_AMP_SHM_PHYS_ADDR  0x05E00000ULL
#define OK3588_DORA_SHM_OFFSET    0x00010000ULL /* 65536 */
#define OK3588_DORA_SHM_BASE      (OK3588_AMP_SHM_PHYS_ADDR + OK3588_DORA_SHM_OFFSET)
#define OK3588_DORA_SHM_SIZE      0x001F0000U   /* 2031616 */
#define OK3588_SHM_BANNER         "dora-rtos OK3588-C FreeRTOS CPU3"

/* ARM Generic Timer (24 MHz oscillator on RK3588) */
#define OK3588_CNTFRQ_FALLBACK_HZ 24000000ULL
#define OK3588_NS_PER_SEC         1000000000ULL

/* User ports (>= 16) matching dataflow.yml */
#define OK3588_PORT_CMD_VEL       16U
#define OK3588_PORT_ODOM_STATE    17U
#define OK3588_CMD_VEL_BYTES      8U  /* { vx: f32, wz: f32 } packed LE */
#define OK3588_ODOM_STATE_BYTES   16U /* { vx: f32, wz: f32, rtos_ticks: u64 } packed LE */

/* Watchdog & task tuning */
#define OK3588_WATCHDOG_TIMEOUT_MS 100U
#define OK3588_STALE_CMD_MS        0U
#define OK3588_RECOVERY_FRAMES     1U
#define OK3588_WATCHDOG_PERIOD_MS  5U
#define OK3588_TASK_STACK_WORDS    1024U
#define OK3588_CONTROL_TASK_PRIO   2U
#define OK3588_WATCHDOG_TASK_PRIO  4U

typedef struct {
    volatile float vx;
    volatile float wz;
    volatile uint32_t safe_stopped;
    volatile uint32_t safe_stop_count;
    volatile uint32_t last_cmd_seq;
} ok3588_actuator_state_t;

static dora_rtos_shm_ctx_t g_shm_ctx;
static dora_rtos_node_t g_rtos_node;
static ok3588_actuator_state_t g_actuator;

static volatile uint64_t g_rtos_ticks = 0ULL;
static volatile uint32_t g_last_tick_jitter_ns = 0U;
static volatile uint8_t g_tick_hook_seen = 0U;
static uint64_t g_prev_tick_cntvct = 0ULL;
static uint64_t g_cntfrq_hz = OK3588_CNTFRQ_FALLBACK_HZ;

/* ---------------- Hardware timer & endian helpers ---------------- */

static uint64_t ok3588_read_cntfrq(void) {
#if defined(__aarch64__) && !defined(DORA_RTOS_HOST_SYNTAX_CHECK)
    uint64_t v = 0ULL;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return (v != 0ULL) ? v : OK3588_CNTFRQ_FALLBACK_HZ;
#else
    return OK3588_CNTFRQ_FALLBACK_HZ;
#endif
}

static uint64_t ok3588_read_cntvct(void) {
#if defined(__aarch64__) && !defined(DORA_RTOS_HOST_SYNTAX_CHECK)
    uint64_t v = 0ULL;
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(v));
    return v;
#else
    return g_rtos_ticks * (OK3588_CNTFRQ_FALLBACK_HZ / 1000ULL);
#endif
}

static uint64_t ok3588_now_ns(void) {
    uint64_t freq = g_cntfrq_hz;
    uint64_t cnt = ok3588_read_cntvct();
    uint64_t secs = cnt / freq;
    uint64_t rem = cnt % freq;
    return (secs * OK3588_NS_PER_SEC) + ((rem * OK3588_NS_PER_SEC) / freq);
}

static uint32_t ok3588_cycles_to_ns(uint64_t cycles) {
    uint64_t ns = (cycles * OK3588_NS_PER_SEC) / g_cntfrq_hz;
    return (ns > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)ns;
}

static float read_f32_le(const uint8_t *p) {
    uint32_t bits = ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                    ((uint32_t)p[3] << 24);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static void write_f32_le(uint8_t *p, float val) {
    uint32_t bits = 0U;
    memcpy(&bits, &val, sizeof(bits));
    p[0] = (uint8_t)(bits & 0xFFU);
    p[1] = (uint8_t)((bits >> 8) & 0xFFU);
    p[2] = (uint8_t)((bits >> 16) & 0xFFU);
    p[3] = (uint8_t)((bits >> 24) & 0xFFU);
}

static void write_u64_le(uint8_t *p, uint64_t val) {
    for (size_t i = 0U; i < 8U; i++) {
        p[i] = (uint8_t)((val >> (8U * i)) & 0xFFU);
    }
}

/* ---------------- Actuator & safe-stop hooks ---------------- */

static void ok3588_apply_actuator(float vx, float wz) {
    /* Replace with board PWM / CAN / motor-driver output update. */
    (void)vx;
    (void)wz;
}

static void ok3588_on_safe_stop(void *user_ctx) {
    ok3588_actuator_state_t *act = (ok3588_actuator_state_t *)user_ctx;
    if (act != NULL) {
        act->vx = 0.0f;
        act->wz = 0.0f;
        act->safe_stopped = 1U;
        act->safe_stop_count += 1U;
    }
    ok3588_apply_actuator(0.0f, 0.0f);
    dora_rtos_log(&g_rtos_node, "[dora-rtos] SAFE_STOP: actuators zeroed\n");
}

static uint64_t ok3588_sample_rtos_ticks(uint32_t *jitter_ns_out) {
    static TickType_t prev_tick_sample = 0;
    static uint64_t fallback_ticks = 0ULL;

    if (g_tick_hook_seen != 0U) {
        if (jitter_ns_out != NULL) {
            *jitter_ns_out = g_last_tick_jitter_ns;
        }
        return g_rtos_ticks;
    }

    TickType_t cur = xTaskGetTickCount();
    TickType_t delta = (TickType_t)(cur - prev_tick_sample);
    prev_tick_sample = cur;
    fallback_ticks += (uint64_t)delta;
    if (jitter_ns_out != NULL) {
        *jitter_ns_out = 0U;
    }
    return fallback_ticks;
}

/* ---------------- FreeRTOS tasks & 1 kHz tick hook ---------------- */

void dora_rtos_app_tick_hook(void) {
    uint64_t now_cnt = ok3588_read_cntvct();
    uint64_t expected_cycles = g_cntfrq_hz / (uint64_t)configTICK_RATE_HZ;

    if (g_prev_tick_cntvct != 0ULL && expected_cycles > 0ULL) {
        uint64_t delta = now_cnt - g_prev_tick_cntvct;
        uint64_t err =
            (delta >= expected_cycles) ? (delta - expected_cycles) : (expected_cycles - delta);
        g_last_tick_jitter_ns = ok3588_cycles_to_ns(err);
    }
    g_prev_tick_cntvct = now_cnt;
    g_rtos_ticks += 1ULL;
    g_tick_hook_seen = 1U;
}

#ifndef DORA_RTOS_APP_NO_TICK_HOOK
void vApplicationTickHook(void) {
    dora_rtos_app_tick_hook();
}
#endif

static void vDoraWatchdogTask(void *pv_params) {
    (void)pv_params;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(OK3588_WATCHDOG_PERIOD_MS));

        uint32_t jitter_ns = 0U;
        uint64_t ticks = ok3588_sample_rtos_ticks(&jitter_ns);
        uint64_t now_ns = ok3588_now_ns();

        taskENTER_CRITICAL();
        (void)dora_rtos_tick(&g_rtos_node, now_ns, ticks, jitter_ns);
        taskEXIT_CRITICAL();
    }
}

static void vDoraControlTask(void *pv_params) {
    (void)pv_params;
    uint8_t rx_buf[64];
    uint8_t odom_buf[OK3588_ODOM_STATE_BYTES];

    for (;;) {
        uint16_t port_id = 0U;
        uint32_t seq = 0U;
        uint64_t ts_ns = 0ULL;
        uint16_t rx_len = 0U;
        uint64_t now_ns = ok3588_now_ns();

        taskENTER_CRITICAL();
        int rc = dora_rtos_poll_input(
            &g_rtos_node,
            now_ns,
            &port_id,
            &seq,
            &ts_ns,
            rx_buf,
            (uint16_t)sizeof(rx_buf),
            &rx_len
        );
        if (rc == 1 && port_id == OK3588_PORT_CMD_VEL && rx_len == OK3588_CMD_VEL_BYTES) {
            float vx = read_f32_le(rx_buf + 0U);
            float wz = read_f32_le(rx_buf + 4U);
            uint64_t ticks = ok3588_sample_rtos_ticks(NULL);

            g_actuator.vx = vx;
            g_actuator.wz = wz;
            g_actuator.safe_stopped = 0U;
            g_actuator.last_cmd_seq = seq;
            ok3588_apply_actuator(vx, wz);

            write_f32_le(odom_buf + 0U, vx);
            write_f32_le(odom_buf + 4U, wz);
            write_u64_le(odom_buf + 8U, ticks);
            (void)dora_rtos_send_output(
                &g_rtos_node,
                OK3588_PORT_ODOM_STATE,
                odom_buf,
                OK3588_ODOM_STATE_BYTES,
                now_ns
            );
        }
        taskEXIT_CRITICAL();

        if (rc <= 0) {
            taskYIELD();
        }
    }
}

int dora_rtos_app_init(void) {
    g_cntfrq_hz = ok3588_read_cntfrq();
    g_rtos_ticks = 0ULL;
    g_last_tick_jitter_ns = 0U;
    g_tick_hook_seen = 0U;
    g_prev_tick_cntvct = 0ULL;
    memset(&g_actuator, 0, sizeof(g_actuator));

    int rc = dora_rtos_shm_init(
        &g_shm_ctx,
        (void *)(uintptr_t)OK3588_DORA_SHM_BASE,
        OK3588_DORA_SHM_SIZE,
        DORA_RTOS_DEFAULT_SLOT_COUNT,
        DORA_RTOS_DEFAULT_SLOT_STRIDE,
        DORA_RTOS_DEFAULT_LOG_CAPACITY,
        OK3588_SHM_BANNER
    );
    if (rc != DORA_RTOS_OK) {
        return rc;
    }

    rc = dora_rtos_node_init(
        &g_rtos_node,
        &g_shm_ctx,
        OK3588_WATCHDOG_TIMEOUT_MS,
        OK3588_STALE_CMD_MS,
        OK3588_RECOVERY_FRAMES,
        ok3588_on_safe_stop,
        &g_actuator
    );
    if (rc != DORA_RTOS_OK) {
        return rc;
    }

    dora_rtos_log(&g_rtos_node, "[dora-rtos] OK3588-C SHM initialized at 0x05E10000\n");
    return DORA_RTOS_OK;
}

int dora_rtos_app_start_tasks(void) {
    int rc = dora_rtos_app_init();
    if (rc != DORA_RTOS_OK) {
        return rc;
    }

    if (xTaskCreate(
            vDoraControlTask,
            "DoraCtrl",
            OK3588_TASK_STACK_WORDS,
            NULL,
            OK3588_CONTROL_TASK_PRIO,
            NULL
        ) != pdPASS) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    if (xTaskCreate(
            vDoraWatchdogTask,
            "DoraWdg",
            OK3588_TASK_STACK_WORDS,
            NULL,
            OK3588_WATCHDOG_TASK_PRIO,
            NULL
        ) != pdPASS) {
        return DORA_RTOS_ERR_INVALID_ARG;
    }

    return DORA_RTOS_OK;
}

#ifndef DORA_RTOS_APP_NO_MAIN
int main(void) {
    if (dora_rtos_app_start_tasks() != DORA_RTOS_OK) {
        for (;;) {
        }
    }

    vTaskStartScheduler();

    for (;;) {
    }
}
#endif
