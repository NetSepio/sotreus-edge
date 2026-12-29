#include "edge_watch_rules.h"

#include <stdio.h>
#include <string.h>

#include "edge_util.h"

static const char *const KINDS[] = {"", "address", "prefix", "name", "drone"};

const char *edge_watch_kind_name(uint8_t kind)
{
    return kind < sizeof(KINDS) / sizeof(KINDS[0]) ? KINDS[kind] : "";
}

const char *edge_watch_parse(edge_watch_entry_t *out, const char *kind, const char *value, const char *label)
{
    memset(out, 0, sizeof(*out));
    if (!value) value = "";
    for (uint8_t k = EDGE_WATCH_ADDRESS; k <= EDGE_WATCH_DRONE; k++) {
        if (kind && strcmp(kind, KINDS[k]) == 0) out->kind = k;
    }
    switch (out->kind) {
    case EDGE_WATCH_ADDRESS:
        if (!edge_mac_parse(value, out->addr)) return "value must be an address like aa:bb:cc:dd:ee:ff";
        break;
    case EDGE_WATCH_PREFIX: {
        char full[18];
        if (strlen(value) == 8) snprintf(full, sizeof(full), "%s:00:00:00", value);
        else full[0] = '\0';
        if (full[0] && value[2] != ':') full[0] = '\0';
        if (!edge_mac_parse(full, out->addr)) return "value must be the first half of an address, like aa:bb:cc";
        break;
    }
    case EDGE_WATCH_NAME:
        if (strlen(value) < 2) return "value must be at least 2 characters of the name";
        if (strlen(value) > sizeof(out->text) - 1) return "value is at most 32 bytes";
        edge_sanitize_text(out->text, sizeof(out->text), (const uint8_t *)value, strlen(value));
        break;
    case EDGE_WATCH_DRONE:
        break;
    default:
        return "kind must be address, prefix, name or drone";
    }
    if (!label || !label[0]) label = out->kind == EDGE_WATCH_DRONE ? "Drone" : value;
    edge_sanitize_text(out->label, sizeof(out->label), (const uint8_t *)label, strlen(label));
    return NULL;
}

void edge_watch_value(const edge_watch_entry_t *e, char out[33])
{
    char mac[18];
    edge_mac_str(e->addr, mac);
    out[0] = '\0';
    if (e->kind == EDGE_WATCH_PREFIX) mac[8] = '\0';
    if (e->kind == EDGE_WATCH_ADDRESS || e->kind == EDGE_WATCH_PREFIX) edge_strlcpy(out, mac, 33);
    if (e->kind == EDGE_WATCH_NAME) edge_strlcpy(out, e->text, 33);
}

bool edge_watch_same(const edge_watch_entry_t *a, const edge_watch_entry_t *b)
{
    return a->kind == b->kind && memcmp(a->addr, b->addr, 6) == 0 && strcmp(a->text, b->text) == 0;
}

static uint8_t lower(uint8_t c)
{
    return c >= 'A' && c <= 'Z' ? (uint8_t)(c + 32) : c;
}

static bool contains(const uint8_t *hay, size_t n, const char *needle)
{
    size_t m = strlen(needle);
    for (size_t i = 0; m && i + m <= n; i++) {
        size_t k = 0;
        while (k < m && lower(hay[i + k]) == lower((uint8_t)needle[k])) k++;
        if (k == m) return true;
    }
    return false;
}

bool edge_watch_matches(const edge_watch_entry_t *e, const edge_watch_heard_t *h)
{
    switch (e->kind) {
    case EDGE_WATCH_ADDRESS: return memcmp(e->addr, h->addr, 6) == 0;
    case EDGE_WATCH_PREFIX: return memcmp(e->addr, h->addr, 3) == 0;
    case EDGE_WATCH_NAME: return h->name && contains(h->name, h->name_len, e->text);
    case EDGE_WATCH_DRONE: return h->drone;
    default: return false;
    }
}

bool edge_watch_arrived(int64_t last_heard, int64_t now)
{
    return !last_heard || now - last_heard > EDGE_WATCH_AWAY_MS;
}

/* The next AD structure at *at: its type, data and length. */
static bool ad_next(const uint8_t *ad, size_t n, size_t *at, uint8_t *type, const uint8_t **data, size_t *len)
{
    if (*at + 1 >= n || ad[*at] == 0 || *at + 1 + ad[*at] > n) return false;
    *type = ad[*at + 1];
    *data = &ad[*at + 2];
    *len = ad[*at] - 1u;
    *at += 1u + ad[*at];
    return true;
}

bool edge_ad_name(const uint8_t *ad, size_t n, const uint8_t **name, size_t *len)
{
    size_t at = 0;
    uint8_t type;
    while (ad_next(ad, n, &at, &type, name, len)) {
        if ((type == 0x09 || type == 0x08) && *len) return true;
    }
    *name = NULL;
    *len = 0;
    return false;
}

bool edge_ad_remote_id(const uint8_t *ad, size_t n)
{
    size_t at = 0, len;
    uint8_t type;
    const uint8_t *d;
    while (ad_next(ad, n, &at, &type, &d, &len)) {
        if (type == 0x16 && len >= 3 && d[0] == 0xfa && d[1] == 0xff && d[2] == 0x0d) return true;
    }
    return false;
}
