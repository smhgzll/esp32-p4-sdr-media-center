/*
 * AES-128 CBC decryption in software for the AirPlay audio packets (raop.c). The hardware AES of the P4 needs DMA
 * descriptors in internal RAM for every packet, which are not always there while the radio and Wi-Fi run (measured:
 * every packet failed). ~1.4 Mbit/s of audio costs a few % of a core this way. Host-tested against Python
 * cryptography (tests/host/test_aes128.c).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t rk[11][16]; /* round keys (encryption order) */
} aes128_t;

void aes128_set_key(aes128_t *a, const uint8_t key[16]);
/** Decrypt one 16-byte block. */
void aes128_decrypt_block(const aes128_t *a, const uint8_t in[16], uint8_t out[16]);
/** CBC decryption of len bytes (a multiple of 16); iv is updated. in == out is allowed. */
void aes128_cbc_decrypt(const aes128_t *a, uint8_t iv[16], const uint8_t *in, uint8_t *out, size_t len);

#ifdef __cplusplus
}
#endif
