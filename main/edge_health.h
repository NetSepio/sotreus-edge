// Decides whether freshly installed firmware may stay.
//
// After an update the bootloader keeps the previous firmware until the new one is
// confirmed. It is confirmed only when what worked before the update works again;
// otherwise the Edge goes back to the previous firmware by itself.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define EDGE_HEALTH_WEB    0x01 /* the web server answers a request */
#define EDGE_HEALTH_BLE    0x02 /* Bluetooth is up */
#define EDGE_HEALTH_LOG    0x04 /* the record log is usable */
#define EDGE_HEALTH_MODE   0x08 /* the mode's task runs: sensing or mesh */
#define EDGE_HEALTH_RADIO  0x10 /* the LoRa radio answers */

/* Without these a broken update could not be replaced over the air. Required even when nothing was noted before. */
#define EDGE_HEALTH_ALWAYS (EDGE_HEALTH_WEB | EDGE_HEALTH_BLE | EDGE_HEALTH_LOG)

typedef enum {
    EDGE_HEALTH_WAIT = 0,
    EDGE_HEALTH_KEEP,
    EDGE_HEALTH_GO_BACK,
} edge_health_verdict_t;

#define EDGE_HEALTH_KEEP_MS     30000   /* everything works, and has run at least this long */
#define EDGE_HEALTH_GIVE_UP_MS  120000

/** Pure part, host-tested. `before` is what worked under the previous firmware (0 = not known). */
edge_health_verdict_t edge_health_verdict(uint32_t now, uint32_t before, int64_t uptime_ms);
/** "web server, Bluetooth" for the bits in `mask`. */
void edge_health_names(uint32_t mask, char *out, size_t cap);

/** What works right now. */
uint32_t edge_health_now(void);
/** Notes what works before restarting into new firmware. Safe inside a web request (the web server is always required). */
void edge_health_note(void);
/** Called regularly from the main task; confirms new firmware or goes back. Cheap when there is nothing to decide. */
void edge_health_service(void);
/** Before a planned restart: new firmware that works is confirmed now, as the bootloader would drop it otherwise. */
void edge_health_before_restart(void);
/** True while new firmware is still on trial. */
bool edge_health_on_trial(void);
/** Version of the last update that did not start properly, "" if none. */
const char *edge_health_failed_version(void);
