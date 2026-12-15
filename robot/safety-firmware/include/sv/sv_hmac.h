/* sv_hmac.h — SHA-256 et HMAC-SHA256 (FIPS 180-4, RFC 2104), sans allocation. */
#ifndef SV_HMAC_H
#define SV_HMAC_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t h[8];
    uint8_t buf[64];
    uint64_t total;
    size_t fill;
} sv_sha256_t;

void sv_sha256_init(sv_sha256_t *c);
void sv_sha256_update(sv_sha256_t *c, const void *data, size_t len);
void sv_sha256_final(sv_sha256_t *c, uint8_t out[32]);
void sv_sha256(const void *data, size_t len, uint8_t out[32]);
void sv_hmac_sha256(const uint8_t *key, size_t keylen, const void *msg, size_t len, uint8_t out[32]);
/* Comparaison en temps constant. */
bool sv_ct_equal(const void *a, const void *b, size_t n);
#endif
