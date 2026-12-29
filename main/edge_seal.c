#include "edge_seal.h"

#include <string.h>

#include "mesh/mesh_crypto.h"

static const uint8_t AAD[] = "sotreus-edge-backup-1";

/* The state after one 64-byte block of key XOR pad: every HMAC of the same key starts from here. */
static void hmac_start(mesh_sha256_t *ctx, const uint8_t block[64], uint8_t pad)
{
    uint8_t b[64];
    for (int i = 0; i < 64; i++) b[i] = block[i] ^ pad;
    mesh_sha256_init(ctx);
    mesh_sha256_update(ctx, b, 64);
}

static void hmac_end(mesh_sha256_t *inner, const mesh_sha256_t *outer, uint8_t out[32])
{
    mesh_sha256_t o = *outer;
    mesh_sha256_final(inner, out);
    mesh_sha256_update(&o, out, 32);
    mesh_sha256_final(&o, out);
}

void edge_seal_key(uint8_t key[32], const char *pass, const uint8_t *salt, size_t salt_len, uint32_t rounds,
                   void (*pause)(void))
{
    uint8_t block[64] = {0}, u[32];
    size_t n = strlen(pass);
    if (n > 64) mesh_sha256((const uint8_t *)pass, n, block);
    else memcpy(block, pass, n);
    mesh_sha256_t inner, outer, c;
    hmac_start(&inner, block, 0x36);
    hmac_start(&outer, block, 0x5c);

    static const uint8_t FIRST[4] = {0, 0, 0, 1}; /* 32 bytes of key are the first block of the output */
    c = inner;
    mesh_sha256_update(&c, salt, salt_len);
    mesh_sha256_update(&c, FIRST, 4);
    hmac_end(&c, &outer, u);
    memcpy(key, u, 32);
    for (uint32_t r = 1; r < rounds; r++) {
        c = inner;
        mesh_sha256_update(&c, u, 32);
        hmac_end(&c, &outer, u);
        for (int i = 0; i < 32; i++) key[i] ^= u[i];
        if (pause && r % 2000 == 0) pause();
    }
}

void edge_seal(uint8_t *data, size_t len, edge_seal_t *s, const char *pass, uint32_t rounds, void (*pause)(void))
{
    uint8_t key[32];
    edge_seal_key(key, pass, s->salt, sizeof(s->salt), rounds, pause);
    mesh_ccm_encrypt(key, 32, s->nonce, sizeof(s->tag), AAD, sizeof(AAD) - 1, data, len, data, s->tag);
    memset(key, 0, sizeof(key));
}

bool edge_unseal(uint8_t *data, size_t len, const edge_seal_t *s, const char *pass, uint32_t rounds, void (*pause)(void))
{
    uint8_t key[32];
    edge_seal_key(key, pass, s->salt, sizeof(s->salt), rounds, pause);
    bool ok = mesh_ccm_decrypt(key, 32, s->nonce, sizeof(s->tag), AAD, sizeof(AAD) - 1, data, len, s->tag, data);
    memset(key, 0, sizeof(key));
    return ok;
}
