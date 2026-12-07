/*
 * Host test of the software AES-128 (main/aes128.c): FIPS-197 C.1 and CBC vectors from Python cryptography
 * (aes_vectors.h, made by the generator in this file's history - regenerate with any AES library).
 *
 * cc -O2 -Wall -I ../../main test_aes128.c ../../main/aes128.c -o test_aes128 && ./test_aes128
 */
#include <stdio.h>
#include <string.h>

#include "aes128.h"
#include "aes_vectors.h"

static int g_fail, g_pass;
#define CHECK(c, ...) do { if (c) g_pass++; else { g_fail++; printf("  FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void cbc(const uint8_t *k, const uint8_t *iv, const uint8_t *pt, const uint8_t *ct, size_t n, int idx)
{
    aes128_t a;
    uint8_t out[2048], ivc[16];
    aes128_set_key(&a, k);
    memcpy(ivc, iv, 16);
    aes128_cbc_decrypt(&a, ivc, ct, out, n);
    CHECK(!memcmp(out, pt, n), "case %d (%zu bytes)", idx, n);
    CHECK(!memcmp(ivc, ct + n - 16, 16), "case %d: iv = last ciphertext block", idx);
    /* in place */
    memcpy(out, ct, n);
    memcpy(ivc, iv, 16);
    aes128_cbc_decrypt(&a, ivc, out, out, n);
    CHECK(!memcmp(out, pt, n), "case %d in place", idx);
}

int main(void)
{
    aes128_t a;
    uint8_t out[16];
    aes128_set_key(&a, k0);
    aes128_decrypt_block(&a, ct0, out);
    CHECK(!memcmp(out, pt0, 16), "FIPS-197 C.1");
    cbc(k1, iv1, pt1, ct1, sizeof(pt1), 1);
    cbc(k2, iv2, pt2, ct2, sizeof(pt2), 2);
    cbc(k3, iv3, pt3, ct3, sizeof(pt3), 3);
    cbc(k4, iv4, pt4, ct4, sizeof(pt4), 4);
    cbc(k5, iv5, pt5, ct5, sizeof(pt5), 5);
    printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail != 0;
}
