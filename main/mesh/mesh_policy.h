// Small mesh decisions kept apart from mesh.c so they can be host-tested: when to
// save the node list and messages, and how to answer a packet we cannot read.
// Pure C.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Saving ----------------------------------------------------------------------
 * Something the owner would miss (a message, a new contact's key, a favourite) is saved
 * about 30 s later. Positions, telemetry and signal values wait for the 15-minute save.
 * Every save erases flash, so early saves are limited: 6 in a row, then one every 10
 * minutes. At worst that is 144 saves a day, about 26,000 erases of a sector in a year. */
#define MESH_SAVE_ROUTINE_MS   (15 * 60 * 1000)
#define MESH_SAVE_SOON_MS      (30 * 1000)
#define MESH_SAVE_BURST        6
#define MESH_SAVE_REFILL_MS    (10 * 60 * 1000)

typedef struct {
    int64_t routine_at;
    int64_t soon_at;     /* 0 = nothing important is waiting */
    int64_t refill_at;   /* when the next early save becomes available */
    uint8_t left;        /* early saves available now */
} mesh_save_t;

void mesh_save_init(mesh_save_t *s, int64_t now);
/** Something the owner would miss has changed. */
void mesh_save_soon(mesh_save_t *s, int64_t now);
/** True when it is time to write (the caller only asks when something changed). */
bool mesh_save_due(mesh_save_t *s, int64_t now);
void mesh_save_done(mesh_save_t *s, int64_t now);

/* ---- Packets we cannot read ------------------------------------------------------- */
#define MESH_ERR_NO_CHANNEL          6   /* Meshtastic Routing.Error */
#define MESH_ERR_PKI_UNKNOWN_PUBKEY  35

/**
 * The routing error that answers a packet we could not decode, 0 for none. As in Meshtastic 2.7: only when it was
 * sent to us and asks for an ACK. "Unknown key" makes the sender's node announce itself, which brings its key back.
 */
uint32_t mesh_unreadable_error(bool to_us, bool want_ack, uint8_t channel_hash, bool have_senders_key);

#ifdef __cplusplus
}
#endif
