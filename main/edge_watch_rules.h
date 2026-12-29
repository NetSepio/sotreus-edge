// What the watchlist matches, and when a match is worth an alert. Pure C,
// host-tested; edge_watchlist.c owns the list and raises the alerts.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    EDGE_WATCH_FREE = 0,
    EDGE_WATCH_ADDRESS = 1, /* one Bluetooth or Wi-Fi address */
    EDGE_WATCH_PREFIX = 2,  /* the first 3 bytes of an address: one manufacturer */
    EDGE_WATCH_NAME = 3,    /* a Bluetooth name or network name contains this text, any case */
    EDGE_WATCH_DRONE = 4,   /* anything that sends Remote ID */
} edge_watch_kind_t;

/* Saved as is: new fields only at the end. */
typedef struct {
    uint8_t kind;      /* edge_watch_kind_t */
    uint8_t addr[6];   /* ADDRESS, PREFIX (first 3) */
    char text[33];     /* NAME */
    char label[21];    /* the owner's words; one line of the display */
} edge_watch_entry_t;

/** One thing that was heard. */
typedef struct {
    const uint8_t *addr;
    const uint8_t *name;   /* not terminated; NULL when this frame had none */
    size_t name_len;
    bool drone;
} edge_watch_heard_t;

/** Heard again after this long counts as a new arrival. */
#define EDGE_WATCH_AWAY_MS (5 * 60 * 1000)

const char *edge_watch_kind_name(uint8_t kind);
/** Fills `out` from the command's fields. NULL when fine, otherwise what is wrong. */
const char *edge_watch_parse(edge_watch_entry_t *out, const char *kind, const char *value, const char *label);
/** The value as the command takes it. `out` holds 33 bytes. */
void edge_watch_value(const edge_watch_entry_t *e, char out[33]);
bool edge_watch_same(const edge_watch_entry_t *a, const edge_watch_entry_t *b);
bool edge_watch_matches(const edge_watch_entry_t *e, const edge_watch_heard_t *h);
/** `last_heard` is 0 when never heard since the start. */
bool edge_watch_arrived(int64_t last_heard, int64_t now);

/** The device name in advertising data. */
bool edge_ad_name(const uint8_t *ad, size_t n, const uint8_t **name, size_t *len);
/** True for ASTM F3411 Remote ID in advertising data (service data for 0xFFFA, application code 0x0D). */
bool edge_ad_remote_id(const uint8_t *ad, size_t n);

#ifdef __cplusplus
}
#endif
