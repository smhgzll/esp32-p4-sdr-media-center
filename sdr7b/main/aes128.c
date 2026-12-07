#include "aes128.h"

#include <string.h>

/* tables built once (FIPS-197): S-box, inverse S-box, GF(2^8) multiples for InvMixColumns */
static uint8_t s_sbox[256], s_inv[256], m9[256], m11[256], m13[256], m14[256];
static int s_ready;

static uint8_t xt(uint8_t x)
{
    return (uint8_t)((x << 1) ^ ((x & 0x80) ? 0x1B : 0x00));
}

static uint8_t gmul(uint8_t a, uint8_t b)
{
    uint8_t p = 0;
    while (b) {
        if (b & 1) {
            p ^= a;
        }
        a = xt(a);
        b >>= 1;
    }
    return p;
}

static void tables(void)
{
    if (s_ready) {
        return;
    }
    /* S-box from the multiplicative inverse and the affine map */
    uint8_t p = 1, q = 1;
    do {
        p = (uint8_t)(p ^ (p << 1) ^ ((p & 0x80) ? 0x1B : 0)); /* p *= 3 */
        q ^= (uint8_t)(q << 1);                               /* q /= 3 */
        q ^= (uint8_t)(q << 2);
        q ^= (uint8_t)(q << 4);
        if (q & 0x80) {
            q ^= 0x09;
        }
        const uint8_t x = (uint8_t)(q ^ (uint8_t)((q << 1) | (q >> 7)) ^ (uint8_t)((q << 2) | (q >> 6)) ^
                                    (uint8_t)((q << 3) | (q >> 5)) ^ (uint8_t)((q << 4) | (q >> 4)));
        s_sbox[p] = (uint8_t)(x ^ 0x63);
    } while (p != 1);
    s_sbox[0] = 0x63;
    for (int i = 0; i < 256; i++) {
        s_inv[s_sbox[i]] = (uint8_t)i;
        m9[i] = gmul((uint8_t)i, 9);
        m11[i] = gmul((uint8_t)i, 11);
        m13[i] = gmul((uint8_t)i, 13);
        m14[i] = gmul((uint8_t)i, 14);
    }
    s_ready = 1;
}

void aes128_set_key(aes128_t *a, const uint8_t key[16])
{
    tables();
    memcpy(a->rk[0], key, 16);
    uint8_t rcon = 1;
    for (int r = 1; r <= 10; r++) {
        const uint8_t *pk = a->rk[r - 1];
        uint8_t *k = a->rk[r];
        k[0] = (uint8_t)(pk[0] ^ s_sbox[pk[13]] ^ rcon);
        k[1] = (uint8_t)(pk[1] ^ s_sbox[pk[14]]);
        k[2] = (uint8_t)(pk[2] ^ s_sbox[pk[15]]);
        k[3] = (uint8_t)(pk[3] ^ s_sbox[pk[12]]);
        for (int i = 4; i < 16; i++) {
            k[i] = (uint8_t)(pk[i] ^ k[i - 4]);
        }
        rcon = xt(rcon);
    }
}

void aes128_decrypt_block(const aes128_t *a, const uint8_t in[16], uint8_t out[16])
{
    uint8_t s[16], t[16];
    for (int i = 0; i < 16; i++) {
        s[i] = (uint8_t)(in[i] ^ a->rk[10][i]);
    }
    for (int r = 9; r >= 0; r--) {
        /* InvShiftRows + InvSubBytes (state is column-major: s[4c + row]) */
        for (int c = 0; c < 4; c++) {
            for (int row = 0; row < 4; row++) {
                t[4 * ((c + row) & 3) + row] = s_inv[s[4 * c + row]];
            }
        }
        /* AddRoundKey */
        for (int i = 0; i < 16; i++) {
            t[i] ^= a->rk[r][i];
        }
        if (r == 0) {
            memcpy(out, t, 16);
            return;
        }
        /* InvMixColumns */
        for (int c = 0; c < 4; c++) {
            const uint8_t *x = &t[4 * c];
            s[4 * c + 0] = (uint8_t)(m14[x[0]] ^ m11[x[1]] ^ m13[x[2]] ^ m9[x[3]]);
            s[4 * c + 1] = (uint8_t)(m9[x[0]] ^ m14[x[1]] ^ m11[x[2]] ^ m13[x[3]]);
            s[4 * c + 2] = (uint8_t)(m13[x[0]] ^ m9[x[1]] ^ m14[x[2]] ^ m11[x[3]]);
            s[4 * c + 3] = (uint8_t)(m11[x[0]] ^ m13[x[1]] ^ m9[x[2]] ^ m14[x[3]]);
        }
    }
}

void aes128_cbc_decrypt(const aes128_t *a, uint8_t iv[16], const uint8_t *in, uint8_t *out, size_t len)
{
    uint8_t prev[16], cur[16], d[16];
    memcpy(prev, iv, 16);
    for (size_t off = 0; off + 16 <= len; off += 16) {
        memcpy(cur, in + off, 16);
        aes128_decrypt_block(a, cur, d);
        for (int i = 0; i < 16; i++) {
            out[off + (size_t)i] = (uint8_t)(d[i] ^ prev[i]);
        }
        memcpy(prev, cur, 16);
    }
    memcpy(iv, prev, 16);
}
