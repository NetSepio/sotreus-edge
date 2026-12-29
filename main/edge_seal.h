// Encrypts a settings backup with the owner's passphrase: PBKDF2-HMAC-SHA256 for the key,
// AES-256-CCM with a 16-byte tag for the data. Pure C, host-tested against published vectors.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t salt[16];  /* random, new for every backup */
    uint8_t nonce[13]; /* random, new for every backup */
    uint8_t tag[16];
} edge_seal_t;

/** `pause` (may be NULL) is called now and then so a slow chip can do other work. */
void edge_seal_key(uint8_t key[32], const char *pass, const uint8_t *salt, size_t salt_len, uint32_t rounds,
                   void (*pause)(void));
/** Encrypts `data` in place. The caller fills salt and nonce with random bytes; this sets the tag. */
void edge_seal(uint8_t *data, size_t len, edge_seal_t *s, const char *pass, uint32_t rounds, void (*pause)(void));
/** Decrypts in place. False, with the data wiped, for a wrong passphrase or a changed file. */
bool edge_unseal(uint8_t *data, size_t len, const edge_seal_t *s, const char *pass, uint32_t rounds, void (*pause)(void));

#ifdef __cplusplus
}
#endif
