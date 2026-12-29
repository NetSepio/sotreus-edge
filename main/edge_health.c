#include "edge_health.h"

#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs.h"

#include "edge_app.h"
#include "edge_ble.h"
#include "edge_config.h"
#include "edge_log.h"
#include "edge_records.h"
#include "edge_time.h"
#include "mesh.h"
#include "sense.h"

static const char *TAG = "health";


static enum { UNKNOWN, SETTLED, TRIAL } s_state;
static char s_failed[33];
static bool s_failed_read;

/* Asks our own web server for a page that needs no login. */
static bool web_answers(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    struct timeval tv = {.tv_sec = 3};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(80), .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    static const char REQ[] = "GET /favicon.ico HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n";
    char head[13] = "";
    bool ok = connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0 && send(fd, REQ, sizeof(REQ) - 1, 0) > 0 &&
              recv(fd, head, sizeof(head) - 1, MSG_WAITALL) == (int)sizeof(head) - 1 && strcmp(head, "HTTP/1.1 204") == 0;
    close(fd);
    return ok;
}

/* Everything but the web server. */
static uint32_t others_now(void)
{
    uint32_t m = 0;
    if (edge_ble_ready()) m |= EDGE_HEALTH_BLE;
    edge_log_stats_t l;
    edge_log_stats(&l);
    if (l.capacity > 0) m |= EDGE_HEALTH_LOG;
    if (edge_app_mode() == EDGE_MODE_MESH ? mesh_running() : sense_running()) m |= EDGE_HEALTH_MODE;
    if (mesh_radio_present()) m |= EDGE_HEALTH_RADIO;
    return m;
}

uint32_t edge_health_now(void)
{
    return others_now() | (web_answers() ? EDGE_HEALTH_WEB : 0);
}

void edge_health_note(void)
{
    nvs_handle_t h;
    if (nvs_open("edge", NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u32(h, "worked", others_now()) == ESP_OK) nvs_commit(h);
    nvs_close(h);
}

static uint32_t noted(void)
{
    uint32_t v = 0;
    nvs_handle_t h;
    if (nvs_open("edge", NVS_READONLY, &h) != ESP_OK) return 0;
    nvs_get_u32(h, "worked", &v);
    nvs_close(h);
    return v;
}

static bool on_trial(void)
{
    if (s_state == UNKNOWN) {
        esp_ota_img_states_t st;
        bool trial = esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK &&
                     st == ESP_OTA_IMG_PENDING_VERIFY;
        s_state = trial ? TRIAL : SETTLED;
    }
    return s_state == TRIAL;
}

static void confirm(void)
{
    esp_ota_mark_app_valid_cancel_rollback();
    s_state = SETTLED;
    char detail[64];
    snprintf(detail, sizeof(detail), "%s confirmed", esp_app_get_description()->version);
    edge_record_event(EDGE_EVT_FIRMWARE, detail);
    ESP_LOGI(TAG, "new firmware confirmed");
}

void edge_health_before_restart(void)
{
    if (!on_trial()) return;
    uint32_t need = (noted() | EDGE_HEALTH_ALWAYS) & ~(uint32_t)EDGE_HEALTH_MODE; /* a mode change has stopped it already */
    if ((edge_health_now() & need) == need) confirm();
}

void edge_health_service(void)
{
    if (!on_trial()) return;
    uint32_t now = edge_health_now(), before = noted();
    edge_health_verdict_t v = edge_health_verdict(now, before, edge_uptime_ms());
    if (v == EDGE_HEALTH_WAIT) return;
    if (v == EDGE_HEALTH_KEEP) {
        confirm();
        return;
    }
    char what[96], detail[200];
    const char *ver = esp_app_get_description()->version;
    edge_health_names((before | EDGE_HEALTH_ALWAYS) & ~now, what, sizeof(what));
    snprintf(detail, sizeof(detail), "%s went back to the previous firmware: not working: %s", ver, what);
    ESP_LOGE(TAG, "%s", detail);
    edge_record_event(EDGE_EVT_FIRMWARE, detail);
    mesh_save_now();
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_ota_mark_app_invalid_rollback_and_reboot();
    s_state = SETTLED; /* only reached when there is nothing to go back to */
    esp_ota_mark_app_valid_cancel_rollback();
}

bool edge_health_on_trial(void)
{
    return on_trial();
}

const char *edge_health_failed_version(void)
{
    if (!s_failed_read) {
        s_failed_read = true;
        const esp_partition_t *p = esp_ota_get_last_invalid_partition();
        esp_app_desc_t d;
        if (p && esp_ota_get_partition_description(p, &d) == ESP_OK) {
            memcpy(s_failed, d.version, 32);
            s_failed[32] = '\0';
        }
    }
    return s_failed;
}
