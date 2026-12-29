// Reads the saved mesh state (nodes, messages, waypoints) written by this or another
// firmware version. Pure C, host-tested; mesh.c owns the flash partition.
//
// Rule for node_t, msg_t and wp_t: new fields go at the END, and existing fields never
// move or change size. A record saved by older firmware is then a shorter version of
// today's: its missing fields read as zero. A record from newer firmware (after going
// back a version) is a longer one: the extra fields are left out.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MESH_DB_MAGIC  0x3248534du /* "MSH2": 64 nodes, 32 messages, 16 waypoints */
#define MESH_DB_TABLES 3
#define MESH_DB_RECORD_MAX 512

typedef struct {
    uint32_t magic;
    uint32_t gen;
    uint32_t len;
    uint32_t crc;                        /* over the records as saved */
    uint32_t size[MESH_DB_TABLES];       /* bytes per node, message, waypoint */
} mesh_db_hdr_t;

typedef struct {
    void *rows;
    size_t size;    /* bytes per row now */
    size_t count;
} mesh_db_table_t;

typedef bool (*mesh_db_read_t)(void *ctx, size_t off, void *out, size_t len);
typedef uint32_t (*mesh_db_crc_t)(uint32_t crc, const uint8_t *data, uint32_t len);

/** True when the header is plausible for these tables in a slot of `slot` bytes. */
bool mesh_db_hdr_ok(const mesh_db_hdr_t *h, const mesh_db_table_t t[MESH_DB_TABLES], size_t slot);

/** Fills the tables from the slot at `off`. On any error the tables are cleared and false is returned. */
bool mesh_db_load(const mesh_db_hdr_t *h, mesh_db_table_t t[MESH_DB_TABLES], size_t off, size_t slot,
                  mesh_db_read_t read, void *ctx, mesh_db_crc_t crc);

#ifdef __cplusplus
}
#endif
