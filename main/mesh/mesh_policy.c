#include "mesh_policy.h"

void mesh_save_init(mesh_save_t *s, int64_t now)
{
    s->routine_at = now + MESH_SAVE_ROUTINE_MS;
    s->soon_at = 0;
    s->refill_at = 0;
    s->left = MESH_SAVE_BURST;
}

void mesh_save_soon(mesh_save_t *s, int64_t now)
{
    if (!s->soon_at) s->soon_at = now + MESH_SAVE_SOON_MS; /* later changes join the same save */
}

static void refill(mesh_save_t *s, int64_t now)
{
    while (s->left < MESH_SAVE_BURST && now >= s->refill_at) {
        s->left++;
        s->refill_at += MESH_SAVE_REFILL_MS;
    }
}

bool mesh_save_due(mesh_save_t *s, int64_t now)
{
    if (now >= s->routine_at) return true;
    refill(s, now);
    return s->soon_at && now >= s->soon_at && s->left > 0;
}

void mesh_save_done(mesh_save_t *s, int64_t now)
{
    refill(s, now);
    if (s->soon_at && s->left > 0) {
        if (s->left == MESH_SAVE_BURST) s->refill_at = now + MESH_SAVE_REFILL_MS;
        s->left--;
    }
    s->soon_at = 0;
    s->routine_at = now + MESH_SAVE_ROUTINE_MS;
}

uint32_t mesh_unreadable_error(bool to_us, bool want_ack, uint8_t channel_hash, bool have_senders_key)
{
    if (!to_us || !want_ack) return 0;
    return channel_hash == 0 && !have_senders_key ? MESH_ERR_PKI_UNKNOWN_PUBKEY : MESH_ERR_NO_CHANNEL;
}
