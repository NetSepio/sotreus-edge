// Restarts the Edge when one of its main tasks stops running.
//
// ESP-IDF's own task watchdog only watches the idle tasks: a task that waits
// forever (a deadlock) goes unnoticed, and the Edge would look alive while mesh or
// sensing is dead. A watched task reports in on every pass of its loop. When one
// has been silent for EDGE_WATCHDOG_LIMIT_MS the Edge writes a crash report, which
// shows where every task was stuck, and restarts.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    EDGE_WATCH_MESH = 0,
    EDGE_WATCH_SENSE,
    EDGE_WATCH_COUNT,
} edge_watched_t;

/* Longer than anything a healthy task does in one pass: erasing the whole record log takes well under a minute. */
#define EDGE_WATCHDOG_LIMIT_MS 120000

/** Starts the checks (every 10 s, from the timer task, which needs none of the locks the watched tasks hold). */
void edge_watchdog_start(void);
/** Called by a watched task on every pass; the first call starts watching it. */
void edge_watchdog_feed(edge_watched_t who);
/** The task ends on purpose. */
void edge_watchdog_forget(edge_watched_t who);

/** Pure part, host-tested. Millisecond counters are 32 bits and wrap after 49 days. */
static inline bool edge_watchdog_silent(uint32_t now_ms, uint32_t fed_ms)
{
    uint32_t ago = now_ms - fed_ms;
    return ago > EDGE_WATCHDOG_LIMIT_MS && ago < 0x80000000u; /* above: it reported in after now_ms was read */
}
