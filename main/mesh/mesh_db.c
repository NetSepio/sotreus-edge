#include "mesh_db.h"

#include <string.h>

bool mesh_db_hdr_ok(const mesh_db_hdr_t *h, const mesh_db_table_t t[MESH_DB_TABLES], size_t slot)
{
    if (h->magic != MESH_DB_MAGIC) return false;
    size_t len = 0;
    for (int i = 0; i < MESH_DB_TABLES; i++) {
        if (h->size[i] < 8 || h->size[i] > MESH_DB_RECORD_MAX) return false;
        len += h->size[i] * t[i].count;
    }
    return h->len == len && sizeof(*h) + len <= slot;
}

bool mesh_db_load(const mesh_db_hdr_t *h, mesh_db_table_t t[MESH_DB_TABLES], size_t off, size_t slot,
                  mesh_db_read_t read, void *ctx, mesh_db_crc_t crc)
{
    bool ok = mesh_db_hdr_ok(h, t, slot);
    uint32_t sum = 0;
    size_t at = off + sizeof(*h);
    uint8_t rec[MESH_DB_RECORD_MAX];
    for (int i = 0; ok && i < MESH_DB_TABLES; i++) {
        size_t saved = h->size[i], keep = saved < t[i].size ? saved : t[i].size;
        for (size_t k = 0; ok && k < t[i].count; k++, at += saved) {
            ok = read(ctx, at, rec, saved);
            if (!ok) break;
            sum = crc(sum, rec, (uint32_t)saved);
            uint8_t *row = (uint8_t *)t[i].rows + k * t[i].size;
            memcpy(row, rec, keep);
            memset(row + keep, 0, t[i].size - keep);
        }
    }
    if (ok && sum == h->crc) return true;
    for (int i = 0; i < MESH_DB_TABLES; i++) memset(t[i].rows, 0, t[i].count * t[i].size);
    return false;
}
