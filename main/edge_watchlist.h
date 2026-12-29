// The owner's watchlist: devices, makers, names or drones the Edge itself looks out
// for in Awareness mode. When one arrives the screen lights up, the LED blinks and
// an event is recorded, with or without a phone.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cJSON.h"
#include "esp_err.h"

#include "edge_watch_rules.h"

#define EDGE_WATCHLIST_MAX 16
#define EDGE_WATCH_ALERT_MS 30000 /* how long the screen and the LED show it */

typedef struct {
    char label[21];
    char what[8];      /* "BLE", "Wi-Fi", "Probe" */
    uint8_t addr[6];
    int8_t rssi;
    int64_t at_ms;
    int more;          /* other alerts since the owner last looked */
} edge_watch_alert_t;

void edge_watchlist_init(void);
/** Called by the sensing task for every frame it keeps. `what` as in the alert. */
void edge_watchlist_check(const char *what, const edge_watch_heard_t *h, int8_t rssi, int64_t t);
/** True when at least one entry looks at names or Remote ID, so the caller has to find them. */
bool edge_watchlist_reads_data(void);

/** ESP_ERR_NO_MEM: the list is full. An entry for the same thing only gets the new label. */
esp_err_t edge_watchlist_add(const edge_watch_entry_t *e);
esp_err_t edge_watchlist_remove(int id);
/** All slots. An entry keeps its slot number as long as it exists. */
int edge_watchlist_get(edge_watch_entry_t out[EDGE_WATCHLIST_MAX]);
esp_err_t edge_watchlist_replace(const edge_watch_entry_t *list, int n);
/** `activity`: also when each entry was last heard, and its alerts since the start. */
cJSON *edge_watchlist_json(bool activity);

/** The alert to show now. */
bool edge_watch_alert(edge_watch_alert_t *out, int64_t t);
void edge_watch_alert_dismiss(void);
