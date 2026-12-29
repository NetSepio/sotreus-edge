#include "edge_crash.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_core_dump.h"
#include "esp_flash.h"

#include "edge_util.h"

static bool s_present;
static size_t s_addr, s_size;

void edge_crash_init(void)
{
    s_present = esp_core_dump_image_check() == ESP_OK && esp_core_dump_image_get(&s_addr, &s_size) == ESP_OK;
}

bool edge_crash_present(void)
{
    return s_present;
}

size_t edge_crash_size(void)
{
    return s_present ? s_size : 0;
}

cJSON *edge_crash_json(void)
{
    if (!s_present) return NULL;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "size", (double)s_size);
    char why[200] = "";
    if (esp_core_dump_get_panic_reason(why, sizeof(why)) == ESP_OK && why[0]) {
        char clean[200];
        edge_sanitize_text(clean, sizeof(clean), (const uint8_t *)why, strlen(why));
        cJSON_AddStringToObject(o, "reason", clean);
    }
    esp_core_dump_summary_t *s = malloc(sizeof(*s));
    if (s && esp_core_dump_get_summary(s) == ESP_OK) {
        char task[17];
        edge_strlcpy(task, s->exc_task, sizeof(task));
        cJSON_AddStringToObject(o, "task", task);
        char a[12];
        snprintf(a, sizeof(a), "0x%08lx", (unsigned long)s->exc_pc);
        cJSON_AddStringToObject(o, "pc", a);
        cJSON *bt = cJSON_AddArrayToObject(o, "backtrace");
        for (uint32_t i = 0; i < s->exc_bt_info.depth && i < 16; i++) {
            snprintf(a, sizeof(a), "0x%08lx", (unsigned long)s->exc_bt_info.bt[i]);
            cJSON_AddItemToArray(bt, cJSON_CreateString(a));
        }
        /* Which build the addresses belong to: needed to turn them into function names. */
        char sha[APP_ELF_SHA256_SZ + 1];
        edge_strlcpy(sha, (const char *)s->app_elf_sha256, sizeof(sha));
        cJSON_AddStringToObject(o, "elf_sha256", sha);
        char mine[APP_ELF_SHA256_SZ];
        esp_app_get_elf_sha256(mine, sizeof(mine));
        cJSON_AddBoolToObject(o, "this_firmware", sha[0] && strncmp(sha, mine, strlen(sha)) == 0);
    }
    free(s);
    return o;
}

esp_err_t edge_crash_read(size_t off, void *out, size_t len)
{
    if (!s_present || off + len > s_size) return ESP_ERR_INVALID_ARG;
    return esp_flash_read(NULL, out, s_addr + off, len);
}

esp_err_t edge_crash_erase(void)
{
    esp_err_t err = esp_core_dump_image_erase();
    if (err == ESP_OK) s_present = false;
    return err;
}
