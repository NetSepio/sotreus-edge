#include "edge_watchlist.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

#include "edge_events.h"
#include "edge_records.h"
#include "edge_time.h"
#include "edge_util.h"

/* Saved as this header and then `count` entries of `size` bytes, so a later version can add fields. */
typedef struct {
    uint8_t version, count;
    uint16_t size;
} saved_hdr_t;

static SemaphoreHandle_t s_lock;
static edge_watch_entry_t s_list[EDGE_WATCHLIST_MAX];
static int64_t s_heard[EDGE_WATCHLIST_MAX]; /* uptime, 0 = not since the start */
static uint16_t s_alerts[EDGE_WATCHLIST_MAX];
static volatile bool s_any, s_reads_data;
static edge_watch_alert_t s_alert;
static bool s_alert_on;

static void summarize(void)
{
    bool any = false, data = false;
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) {
        any |= s_list[i].kind != EDGE_WATCH_FREE;
        data |= s_list[i].kind == EDGE_WATCH_NAME || s_list[i].kind == EDGE_WATCH_DRONE;
    }
    s_any = any;
    s_reads_data = data;
}

void edge_watchlist_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    nvs_handle_t h;
    if (nvs_open("edge", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = 0;
    uint8_t *b = nvs_get_blob(h, "watchlist", NULL, &n) == ESP_OK && n >= sizeof(saved_hdr_t) ? malloc(n) : NULL;
    if (b && nvs_get_blob(h, "watchlist", b, &n) == ESP_OK) {
        saved_hdr_t hd;
        memcpy(&hd, b, sizeof(hd));
        size_t keep = hd.size < sizeof(edge_watch_entry_t) ? hd.size : sizeof(edge_watch_entry_t);
        for (int i = 0; hd.version == 1 && i < hd.count && i < EDGE_WATCHLIST_MAX; i++) {
            size_t at = sizeof(hd) + (size_t)i * hd.size;
            if (at + hd.size > n) break;
            memcpy(&s_list[i], b + at, keep);
            s_list[i].text[sizeof(s_list[i].text) - 1] = s_list[i].label[sizeof(s_list[i].label) - 1] = '\0';
            if (s_list[i].kind > EDGE_WATCH_DRONE) memset(&s_list[i], 0, sizeof(s_list[i]));
        }
    }
    free(b);
    nvs_close(h);
    summarize();
}

/* Caller holds s_lock. */
static esp_err_t save(void)
{
    summarize();
    int count = 0;
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) {
        if (s_list[i].kind != EDGE_WATCH_FREE) count = i + 1;
    }
    saved_hdr_t hd = {.version = 1, .count = (uint8_t)count, .size = sizeof(edge_watch_entry_t)};
    size_t n = sizeof(hd) + (size_t)count * sizeof(edge_watch_entry_t);
    uint8_t *b = malloc(n);
    if (!b) return ESP_ERR_NO_MEM;
    memcpy(b, &hd, sizeof(hd));
    memcpy(b + sizeof(hd), s_list, n - sizeof(hd));
    nvs_handle_t h;
    esp_err_t err = nvs_open("edge", NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, "watchlist", b, n);
        if (err == ESP_OK) err = nvs_commit(h);
        nvs_close(h);
    }
    free(b);
    return err;
}

bool edge_watchlist_reads_data(void)
{
    return s_reads_data;
}

static void raise_alert(int id, const char *label, const char *what, const edge_watch_heard_t *h, int8_t rssi)
{
    char mac[18], name[33] = "", detail[128];
    edge_mac_str(h->addr, mac);
    if (h->name) edge_sanitize_text(name, sizeof(name), h->name, h->name_len);
    snprintf(detail, sizeof(detail), "%s: %s %s, %d dBm%s%s", label, what, mac, rssi, name[0] ? ", " : "", name);
    edge_record_event(EDGE_EVT_WATCH, detail);
    if (!edge_events_has_listeners()) return;
    cJSON *ev = cJSON_CreateObject();
    cJSON_AddStringToObject(ev, "ev", "watch_alert");
    cJSON_AddNumberToObject(ev, "entry", id);
    cJSON_AddStringToObject(ev, "label", label);
    cJSON_AddStringToObject(ev, "heard", what);
    cJSON_AddStringToObject(ev, "addr", mac);
    if (name[0]) cJSON_AddStringToObject(ev, "name", name);
    cJSON_AddNumberToObject(ev, "rssi", rssi);
    edge_events_publish(ev);
    cJSON_Delete(ev);
}

void edge_watchlist_check(const char *what, const edge_watch_heard_t *h, int8_t rssi, int64_t t)
{
    if (!s_any) return;
    int hit = -1;
    char label[sizeof(s_list[0].label)] = "";
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) {
        if (!edge_watch_matches(&s_list[i], h)) continue;
        bool arrived = edge_watch_arrived(s_heard[i], t);
        s_heard[i] = t;
        if (!arrived || hit >= 0) continue; /* one alert per frame, even when two entries match it */
        hit = i;
        s_alerts[i]++;
        edge_strlcpy(label, s_list[i].label, sizeof(label));
        int more = s_alert_on ? s_alert.more + 1 : 0;
        s_alert = (edge_watch_alert_t){.rssi = rssi, .at_ms = t, .more = more};
        edge_strlcpy(s_alert.label, label, sizeof(s_alert.label));
        edge_strlcpy(s_alert.what, what, sizeof(s_alert.what));
        memcpy(s_alert.addr, h->addr, 6);
        s_alert_on = true;
    }
    xSemaphoreGive(s_lock);
    if (hit >= 0) raise_alert(hit, label, what, h, rssi);
}

esp_err_t edge_watchlist_add(const edge_watch_entry_t *e)
{
    esp_err_t err = ESP_ERR_NO_MEM;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int at = -1;
    for (int i = EDGE_WATCHLIST_MAX - 1; i >= 0; i--) {
        if (s_list[i].kind == EDGE_WATCH_FREE) at = i;
    }
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) {
        if (edge_watch_same(&s_list[i], e)) at = i;
    }
    if (at >= 0) {
        if (!edge_watch_same(&s_list[at], e)) s_heard[at] = 0, s_alerts[at] = 0;
        s_list[at] = *e;
        err = save();
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t edge_watchlist_remove(int id)
{
    if (id < 0 || id >= EDGE_WATCHLIST_MAX) return ESP_ERR_NOT_FOUND;
    esp_err_t err = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_list[id].kind != EDGE_WATCH_FREE) {
        memset(&s_list[id], 0, sizeof(s_list[id]));
        s_heard[id] = 0;
        s_alerts[id] = 0;
        err = save();
    }
    xSemaphoreGive(s_lock);
    return err;
}

int edge_watchlist_get(edge_watch_entry_t out[EDGE_WATCHLIST_MAX])
{
    int n = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(out, s_list, sizeof(s_list));
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) n += s_list[i].kind != EDGE_WATCH_FREE;
    xSemaphoreGive(s_lock);
    return n;
}

esp_err_t edge_watchlist_replace(const edge_watch_entry_t *list, int n)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(s_list, 0, sizeof(s_list));
    memset(s_heard, 0, sizeof(s_heard));
    memset(s_alerts, 0, sizeof(s_alerts));
    for (int i = 0; i < n && i < EDGE_WATCHLIST_MAX; i++) s_list[i] = list[i];
    esp_err_t err = save();
    xSemaphoreGive(s_lock);
    return err;
}

cJSON *edge_watchlist_json(bool activity)
{
    cJSON *a = cJSON_CreateArray();
    int64_t t = edge_uptime_ms();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < EDGE_WATCHLIST_MAX; i++) {
        const edge_watch_entry_t *e = &s_list[i];
        if (e->kind == EDGE_WATCH_FREE) continue;
        char v[33];
        edge_watch_value(e, v);
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "entry", i);
        cJSON_AddStringToObject(o, "kind", edge_watch_kind_name(e->kind));
        if (v[0]) cJSON_AddStringToObject(o, "value", v);
        cJSON_AddStringToObject(o, "label", e->label);
        if (activity && s_heard[i]) cJSON_AddNumberToObject(o, "heard_ago_s", (double)((t - s_heard[i]) / 1000));
        if (activity) cJSON_AddNumberToObject(o, "alerts", s_alerts[i]);
        cJSON_AddItemToArray(a, o);
    }
    xSemaphoreGive(s_lock);
    return a;
}

bool edge_watch_alert(edge_watch_alert_t *out, int64_t t)
{
    if (!s_alert_on) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (t - s_alert.at_ms > EDGE_WATCH_ALERT_MS) s_alert_on = false;
    *out = s_alert;
    bool on = s_alert_on;
    xSemaphoreGive(s_lock);
    return on;
}

void edge_watch_alert_dismiss(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_alert_on = false;
    xSemaphoreGive(s_lock);
}
