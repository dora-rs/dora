#include <stddef.h>

/*
 * dora C node API
 *
 * ## Threading model
 *
 * The dora context (returned by init_dora_context_from_env) and any event
 * pointer (returned by dora_next_event) are NOT internally synchronized.
 * Each function below is annotated with its thread-safety contract.
 *
 * Rule of thumb:
 *   - A single context pointer must be accessed by at most one thread at a
 *     time. The dora-cli has not yet stabilized a Sync-safe context, so
 *     calling dora_next_event / dora_send_output / dora_log concurrently
 *     with the same context is undefined behavior.
 *   - Event pointers are read-only after creation, so multiple threads
 *     may read fields from the same event concurrently (each thread
 *     supplying its own out_ptr / out_len storage).
 *   - free_dora_context and free_dora_event take ownership; the caller
 *     must guarantee no other thread is touching the context / event when
 *     free is called.
 *
 * See dora-rs/dora#540 for the audit that produced these annotations.
 *
 * ## Pointer contracts
 *
 * Breaking any of these is undefined behavior:
 *   - A `dora_context` argument is either NULL (where noted below) or a
 *     pointer returned by init_dora_context_from_env that has not been
 *     freed yet.
 *   - A `dora_event` argument is NULL or a pointer returned by
 *     dora_next_event that has not been freed yet. dora_next_event returns
 *     NULL at the end of the stream; the read_dora_* functions read a NULL
 *     event as a Stop event, and free_dora_event ignores it.
 *   - Every out-pointer (`out_ptr`, `out_len`) must be non-NULL, suitably
 *     aligned for its type, and writable.
 *   - Every (pointer, length) input pair must be readable for `length`
 *     bytes and must not be modified during the call. The bytes need not be
 *     NUL-terminated.
 *   - Pointers handed out by the read_dora_input_* functions borrow from the
 *     event. They stay valid until free_dora_event is called on that event
 *     (freeing the context first does not invalidate them), and must not be
 *     written through. They are not NUL-terminated; use the returned length.
 */

/* Thread-safe: yes. Creates a fresh dora context from env vars; no shared
 * state at entry. Typically called once at node startup. Returns NULL on
 * error. */
void *init_dora_context_from_env();

/* Thread-safe: NO. Takes ownership of the context and drops it. The caller
 * must guarantee no other thread is using `dora_context` when this is
 * called, and the pointer must not be reused afterward. Each context must be
 * freed exactly once. Passing NULL (e.g. the result of a failed
 * init_dora_context_from_env) is a no-op. Events received from this context
 * stay valid and must still be freed with free_dora_event. */
void free_dora_context(void *dora_context);

/* Thread-safe: NO. Mutates the context's internal event-stream cursor.
 * Concurrent calls with the same `dora_context` are undefined behavior.
 * If you need to fan out events to worker threads, drain events from a
 * single thread and dispatch by event type. Returns NULL once all event
 * streams are closed, and also when `dora_context` is NULL. */
void *dora_next_event(void *dora_context);

/* Thread-safe: NO. Takes ownership of `dora_event` and drops it. After
 * freeing, neither the event pointer nor any pointer returned by the
 * read_dora_event_* / read_dora_input_* family for that event may be
 * used. `dora_event` must come from dora_next_event and be freed exactly
 * once. Passing NULL is a no-op. */
void free_dora_event(void *dora_event);

enum DoraEventType
{
    DoraEventType_Stop,
    DoraEventType_Input,
    DoraEventType_InputClosed,
    DoraEventType_Error,
    DoraEventType_Unknown,
};
/* Thread-safe: yes (read-only). The returned enum value is by-value; no
 * state is mutated on the event. A NULL event, which dora_next_event
 * returns once all event streams are closed, reads as DoraEventType_Stop. */
enum DoraEventType read_dora_event_type(void *dora_event);

/* Thread-safe: yes (read-only on `dora_event`). The caller is responsible
 * for ensuring the `out_ptr` / `out_len` destinations are not aliased by
 * other concurrent calls.
 * `dora_event` may be NULL (see read_dora_event_type); `out_ptr` and
 * `out_len` must be non-NULL, aligned and writable, and are written on every
 * call. For an input event, `*out_ptr` / `*out_len` receive the input id
 * (valid UTF-8, not NUL-terminated), borrowed from the event until
 * free_dora_event. For a NULL event or any other event they receive
 * NULL / 0. */
void read_dora_input_id(void *dora_event, char **out_ptr, size_t *out_len);

/* Thread-safe: yes (read-only on `dora_event`). Same caveat as
 * read_dora_input_id about caller-owned out destinations.
 * `dora_event` may be NULL; `out_ptr` and `out_len` must be non-NULL,
 * aligned and writable, and are written on every call. For an InputClosed
 * event, `*out_ptr` / `*out_len` receive the closed input id (valid UTF-8,
 * not NUL-terminated), borrowed from the event until free_dora_event. For a
 * NULL event or any other event they receive NULL / 0. */
void read_dora_input_closed_id(void *dora_event, char **out_ptr, size_t *out_len);

/* Thread-safe: yes (read-only on `dora_event`). Same caveat as
 * read_dora_input_id about caller-owned out destinations.
 * `dora_event` may be NULL; `out_ptr` and `out_len` must be non-NULL,
 * aligned and writable, and are written on every call. For an input with a
 * non-empty UInt8 payload, `*out_ptr` / `*out_len` receive the payload
 * bytes, borrowed from the event until free_dora_event. Otherwise (a NULL
 * event, not an input, empty or Null payload, a non-UInt8 payload, or a
 * UInt8 payload with null slots) they receive NULL / 0. */
void read_dora_input_data(void *dora_event, char **out_ptr, size_t *out_len);

/* Thread-safe: yes (read-only). Returns by value. A NULL event returns
 * 0. The timestamp is NTP64,
 * not nanoseconds: the upper 32 bits are seconds since the UNIX epoch, the
 * lower 32 bits the fraction of a second in units of 2^-32 s. In nanoseconds:
 * (ts >> 32) * 1000000000ull + (((ts & 0xFFFFFFFFull) * 1000000000ull) >> 32)
 * Returns 0 if the event is NULL or not an input event. */
unsigned long long read_dora_input_timestamp(void *dora_event);

/* Thread-safe: NO. Mutates the context's internal sender state. Concurrent
 * calls with the same `dora_context` are undefined behavior.
 * Returns 0 on success, -1 on error. A NULL `dora_context` or NULL `id_ptr`
 * returns -1. `id_ptr` must be readable for `id_len` bytes; an id that is
 * not valid UTF-8 or not a valid output id returns -1. If `data_len` > 0,
 * `data_ptr` must be readable for `data_len` bytes (NULL with a non-zero
 * length returns -1); `(NULL, 0)` sends an empty payload. The data is copied
 * before the call returns, so the caller keeps ownership of both buffers. */
int dora_send_output(void *dora_context, const char *id_ptr, size_t id_len, const char *data_ptr, size_t data_len);

/* Thread-safe: NO. Mutates the context's internal logger state. Concurrent
 * calls with the same `dora_context` are undefined behavior.
 * Returns 0 on success, -1 on error. A NULL `dora_context`, `level_ptr` or
 * `msg_ptr` returns -1. `level_ptr` must be readable for `level_len` bytes
 * and `msg_ptr` for `msg_len` bytes; text that is not valid UTF-8 returns
 * -1. */
int dora_log(void *dora_context, const char *level_ptr, size_t level_len, const char *msg_ptr, size_t msg_len);

/* Backward-compatible aliases for dora-hub C nodes. */
#define init_dora_context_from_env  init_dora_context_from_env
#define free_dora_context           free_dora_context
#define dora_next_event             dora_next_event
#define free_dora_event             free_dora_event
#define read_dora_event_type        read_dora_event_type
#define read_dora_input_id          read_dora_input_id
#define read_dora_input_closed_id   read_dora_input_closed_id
#define read_dora_input_data        read_dora_input_data
#define read_dora_input_timestamp   read_dora_input_timestamp
#define dora_send_output            dora_send_output
#define dora_log                    dora_log

typedef enum DoraEventType DoraEventType;
#define DoraEventType_Stop        DoraEventType_Stop
#define DoraEventType_Input       DoraEventType_Input
#define DoraEventType_InputClosed DoraEventType_InputClosed
#define DoraEventType_Error       DoraEventType_Error
#define DoraEventType_Unknown     DoraEventType_Unknown
