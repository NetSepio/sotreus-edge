#include "edge_backup.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "edge_api.h"
#include "edge_config.h"
#include "edge_seal.h"
#include "edge_time.h"
#include "edge_util.h"

#define ROUNDS     30000  /* a guess costs an attacker this many times the work; the Edge needs a few seconds */
#define ROUNDS_MAX 200000 /* what a file may ask for */
#define HEAP_NEEDED 28000 /* making a backup takes about 17 KB, more with every setting in use */

static void breathe(void)
{
    vTaskDelay(1);
}

static const char *check_pass(const char *pass)
{
    size_t n = pass ? strlen(pass) : 0;
    return n < 10 ? "the passphrase needs at least 10 characters" : n > 128 ? "the passphrase is at most 128 bytes" : NULL;
}

char *edge_backup_make(const char *pass, const char **why)
{
    if ((*why = check_pass(pass))) return NULL;
    /* cJSON leaves out what it has no memory for, and a backup with holes is worse than none */
    *why = "the Edge is short of memory right now: try again in a minute";
    if (heap_caps_get_free_size(MALLOC_CAP_8BIT) < HEAP_NEEDED) return NULL;
    cJSON *all = edge_api_backup_json();
    char *plain = all ? cJSON_PrintUnformatted(all) : NULL;
    cJSON_Delete(all);
    if (!plain) return NULL;

    size_t n = strlen(plain), cap = 400 + (n + 2) / 3 * 4 + 1;
    char *out = malloc(cap);
    if (out) {
        edge_seal_t s;
        esp_fill_random(s.salt, sizeof(s.salt));
        esp_fill_random(s.nonce, sizeof(s.nonce));
        edge_seal((uint8_t *)plain, n, &s, pass, ROUNDS, breathe);
        char salt[28], nonce[24], tag[28];
        edge_b64_encode(s.salt, sizeof(s.salt), salt, sizeof(salt));
        edge_b64_encode(s.nonce, sizeof(s.nonce), nonce, sizeof(nonce));
        edge_b64_encode(s.tag, sizeof(s.tag), tag, sizeof(tag));
        int at = snprintf(out, cap,
                          "{\"sotreus_edge_backup\":1,\"edge\":\"%s\",\"firmware\":\"%s\",\"saved_unix_ms\":%lld,"
                          "\"rounds\":%d,\"salt\":\"%s\",\"nonce\":\"%s\",\"tag\":\"%s\",\"data\":\"",
                          edge_identity()->suffix, esp_app_get_description()->version,
                          (long long)(edge_time_valid() ? edge_time_to_unix_ms(edge_uptime_ms()) : 0), ROUNDS, salt, nonce, tag);
        edge_b64_encode((uint8_t *)plain, n, out + at, cap - (size_t)at);
        edge_strlcpy(out + strlen(out), "\"}", 3);
        *why = NULL;
    }
    memset(plain, 0, n); /* still readable when there was no memory for the file */
    free(plain);
    return out;
}

static bool field(const cJSON *file, const char *name, uint8_t *out, size_t n)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(file, name);
    uint8_t tmp[32];
    if (!cJSON_IsString(v) || edge_b64_decode(v->valuestring, tmp, sizeof(tmp)) != (int)n) return false;
    memcpy(out, tmp, n);
    return true;
}

const char *edge_backup_restore(const char *pass, cJSON *file, bool mesh_identity)
{
    const char *bad = check_pass(pass);
    if (bad) return bad;
    const cJSON *ver = cJSON_GetObjectItemCaseSensitive(file, "sotreus_edge_backup");
    const cJSON *rounds = cJSON_GetObjectItemCaseSensitive(file, "rounds");
    cJSON *data = cJSON_GetObjectItemCaseSensitive(file, "data");
    if (!cJSON_IsNumber(ver)) return "this is not a Sotreus Edge backup";
    if (ver->valuedouble != 1) return "this backup was made by a newer firmware: update this Edge first";
    edge_seal_t s;
    if (!field(file, "salt", s.salt, sizeof(s.salt)) || !field(file, "nonce", s.nonce, sizeof(s.nonce)) ||
        !field(file, "tag", s.tag, sizeof(s.tag)) || !cJSON_IsString(data) || !cJSON_IsNumber(rounds) ||
        rounds->valuedouble < 1 || rounds->valuedouble > ROUNDS_MAX) {
        return "the backup file is damaged";
    }
    size_t cap = strlen(data->valuestring) / 4 * 3 + 4;
    char *plain = malloc(cap);
    if (!plain) return "out of memory";
    int n = edge_b64_decode(data->valuestring, (uint8_t *)plain, cap - 1);
    cJSON_DeleteItemFromObjectCaseSensitive(file, "data"); /* make room for what is inside */
    cJSON *all = NULL;
    const char *err = "the backup file is damaged";
    if (n > 0) {
        err = "wrong passphrase, or the file was changed";
        if (edge_unseal((uint8_t *)plain, (size_t)n, &s, pass, (uint32_t)rounds->valuedouble, breathe)) {
            plain[n] = '\0';
            all = cJSON_Parse(plain);
            err = all ? NULL : "out of memory";
        }
    }
    memset(plain, 0, cap);
    free(plain);
    if (all) err = edge_api_backup_apply(all, mesh_identity);
    cJSON_Delete(all);
    return err;
}
