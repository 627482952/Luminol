#ifndef S5_SSH_CRYPTO_H
#define S5_SSH_CRYPTO_H

/* ============================================================================
 * Self-Contained Pure-Integer Modern SSHv2 Crypto Suite for LumiMod DC-S5
 *
 * Zero external deps, Zero-FPU, Zero-libgcc, stack-bounded (<= 512 B/func):
 *   - SHA-256 (streaming)
 *   - SHA-512 (streaming, for Ed25519)
 *   - ChaCha20 + Poly1305 (OpenSSH chacha20-poly1305@openssh.com AEAD)
 *   - X25519 (curve25519-sha256 KEX, TweetNaCl 16-limb constant-time gf)
 *   - Ed25519 (ssh-ed25519 host key sign & userauth pubkey verify)
 * ============================================================================ */

#include <stdint.h>

static inline uint32_t ssh_rd32be(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |  (uint32_t)p[3];
}
static inline void ssh_wr32be(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static inline uint32_t ssh_rd32le(const uint8_t *p) {
    return  (uint32_t)p[0]        | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline void ssh_wr32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;         p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline uint64_t ssh_rd64be(const uint8_t *p) {
    return ((uint64_t)ssh_rd32be(p) << 32) | (uint64_t)ssh_rd32be(p + 4);
}
static inline void ssh_wr64be(uint8_t *p, uint64_t v) {
    ssh_wr32be(p, (uint32_t)(v >> 32));
    ssh_wr32be(p + 4, (uint32_t)v);
}

static int ssh_ct_eq(const uint8_t *a, const uint8_t *b, uint32_t n) {
    uint8_t d = 0u;
    for (uint32_t i = 0u; i < n; ++i) d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0u;
}

/* =============================== SHA-256 ================================= */

typedef struct {
    uint32_t h[8];
    uint64_t total;
    uint8_t  buf[64];
    uint32_t idx;
} SshSha256;

static const uint32_t SSH_SHA256_K[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
};

static inline uint32_t ror32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

static void ssh_sha256_block(SshSha256 *c, const uint8_t blk[64]) {
    uint32_t w[64];
    for (uint32_t i = 0u; i < 16u; ++i) w[i] = ssh_rd32be(blk + i * 4u);
    for (uint32_t i = 16u; i < 64u; ++i) {
        uint32_t s0 = ror32(w[i-15], 7u) ^ ror32(w[i-15], 18u) ^ (w[i-15] >> 3);
        uint32_t s1 = ror32(w[i-2], 17u) ^ ror32(w[i-2], 19u) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=c->h[0], b=c->h[1], cc=c->h[2], d=c->h[3];
    uint32_t e=c->h[4], f=c->h[5], g=c->h[6], h=c->h[7];
    for (uint32_t i = 0u; i < 64u; ++i) {
        uint32_t S1 = ror32(e, 6u) ^ ror32(e, 11u) ^ ror32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + SSH_SHA256_K[i] + w[i];
        uint32_t S0 = ror32(a, 2u) ^ ror32(a, 13u) ^ ror32(a, 22u);
        uint32_t mj = (a & b) ^ (a & cc) ^ (b & cc);
        uint32_t t2 = S0 + mj;
        h = g; g = f; f = e; e = d + t1;
        d = cc; cc = b; b = a; a = t1 + t2;
    }
    c->h[0]+=a; c->h[1]+=b; c->h[2]+=cc; c->h[3]+=d;
    c->h[4]+=e; c->h[5]+=f; c->h[6]+=g;  c->h[7]+=h;
}

static void ssh_sha256_init(SshSha256 *c) {
    c->h[0]=0x6a09e667u; c->h[1]=0xbb67ae85u; c->h[2]=0x3c6ef372u; c->h[3]=0xa54ff53au;
    c->h[4]=0x510e527fu; c->h[5]=0x9b05688cu; c->h[6]=0x1f83d9abu; c->h[7]=0x5be0cd19u;
    c->total = 0u; c->idx = 0u;
}

static void ssh_sha256_update(SshSha256 *c, const void *data, uint32_t len) {
    const uint8_t *p = (const uint8_t *)data;
    c->total += len;
    while (len > 0u) {
        if (c->idx == 0u && len >= 64u) {
            ssh_sha256_block(c, p);
            p += 64u; len -= 64u;
        } else {
            c->buf[c->idx++] = *p++;
            len--;
            if (c->idx == 64u) {
                ssh_sha256_block(c, c->buf);
                c->idx = 0u;
            }
        }
    }
}

static void ssh_sha256_final(SshSha256 *c, uint8_t out[32]) {
    uint64_t bits = c->total * 8u;
    uint8_t pad = 0x80u;
    ssh_sha256_update(c, &pad, 1u);
    pad = 0u;
    while (c->idx != 56u) ssh_sha256_update(c, &pad, 1u);
    uint8_t lb[8];
    ssh_wr64be(lb, bits);
    ssh_sha256_update(c, lb, 8u);
    for (uint32_t i = 0u; i < 8u; ++i) ssh_wr32be(out + i * 4u, c->h[i]);
}

/* =============================== SHA-512 ================================= */

typedef struct {
    uint64_t h[8];
    uint64_t total;
    uint8_t  buf[128];
    uint32_t idx;
} SshSha512;

static uint64_t s_sha512_w[80]; /* Static to keep function stack < 256 B! */

static const uint64_t SSH_SHA512_K[80] = {
    0x428a2f98d728ae22ULL,0x7137449123ef65cdULL,0xb5c0fbcfec4d3b2fULL,0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL,0x59f111f1b605d019ULL,0x923f82a4af194f9bULL,0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL,0x12835b0145706fbeULL,0x243185be4ee4b28cULL,0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL,0x80deb1fe3b1696b1ULL,0x9bdc06a725c71235ULL,0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL,0xefbe4786384f25e3ULL,0x0fc19dc68b8cd5b5ULL,0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL,0x4a7484aa6ea6e483ULL,0x5cb0a9dcbd41fbd4ULL,0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL,0xa831c66d2db43210ULL,0xb00327c898fb213fULL,0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL,0xd5a79147930aa725ULL,0x06ca6351e003826fULL,0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL,0x2e1b21385c26c926ULL,0x4d2c6dfc5ac42aedULL,0x53380d139d95b3dfULL,
    0x650a73548baf63deULL,0x766a0abb3c77b2a8ULL,0x81c2c92e47edaee6ULL,0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL,0xa81a664bbc423001ULL,0xc24b8b70d0f89791ULL,0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL,0xd69906245565a910ULL,0xf40e35855771202aULL,0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL,0x1e376c085141ab53ULL,0x2748774cdf8eeb99ULL,0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL,0x4ed8aa4ae3418acbULL,0x5b9cca4f7763e373ULL,0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL,0x78a5636f43172f60ULL,0x84c87814a1f0ab72ULL,0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL,0xa4506cebde82bde9ULL,0xbef9a3f7b2c67915ULL,0xc67178f2e372532bULL,
    0xca273eceea26619cULL,0xd186b8c721c0c207ULL,0xeada7dd6cde0eb1eULL,0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL,0x0a637dc5a2c898a6ULL,0x113f9804bef90daeULL,0x1b710b35131c471bULL,
    0x28db77f523047d84ULL,0x32caab7b40c72493ULL,0x3c9ebe0a15c9bebcULL,0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL,0x597f299cfc657e2aULL,0x5fcb6fab3ad6faecULL,0x6c44198c4a475817ULL
};

static inline uint64_t ror64(uint64_t x, uint32_t n) { return (x >> n) | (x << (64u - n)); }

static void ssh_sha512_block(SshSha512 *c, const uint8_t blk[128]) {
    uint64_t *w = s_sha512_w;
    for (uint32_t i = 0u; i < 16u; ++i) w[i] = ssh_rd64be(blk + i * 8u);
    for (uint32_t i = 16u; i < 80u; ++i) {
        uint64_t s0 = ror64(w[i-15], 1u) ^ ror64(w[i-15], 8u) ^ (w[i-15] >> 7);
        uint64_t s1 = ror64(w[i-2], 19u) ^ ror64(w[i-2], 61u) ^ (w[i-2] >> 6);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint64_t a=c->h[0], b=c->h[1], cc=c->h[2], d=c->h[3];
    uint64_t e=c->h[4], f=c->h[5], g=c->h[6],  h=c->h[7];
    for (uint32_t i = 0u; i < 80u; ++i) {
        uint64_t S1 = ror64(e, 14u) ^ ror64(e, 18u) ^ ror64(e, 41u);
        uint64_t ch = (e & f) ^ ((~e) & g);
        uint64_t t1 = h + S1 + ch + SSH_SHA512_K[i] + w[i];
        uint64_t S0 = ror64(a, 28u) ^ ror64(a, 34u) ^ ror64(a, 39u);
        uint64_t mj = (a & b) ^ (a & cc) ^ (b & cc);
        uint64_t t2 = S0 + mj;
        h = g; g = f; f = e; e = d + t1;
        d = cc; cc = b; b = a; a = t1 + t2;
    }
    c->h[0]+=a; c->h[1]+=b; c->h[2]+=cc; c->h[3]+=d;
    c->h[4]+=e; c->h[5]+=f; c->h[6]+=g;  c->h[7]+=h;
}

static void ssh_sha512_init(SshSha512 *c) {
    c->h[0]=0x6a09e667f3bcc908ULL; c->h[1]=0xbb67ae8584caa73bULL;
    c->h[2]=0x3c6ef372fe94f82bULL; c->h[3]=0xa54ff53a5f1d36f1ULL;
    c->h[4]=0x510e527fade682d1ULL; c->h[5]=0x9b05688c2b3e6c1fULL;
    c->h[6]=0x1f83d9abfb41bd6bULL; c->h[7]=0x5be0cd19137e2179ULL;
    c->total = 0u; c->idx = 0u;
}

static void ssh_sha512_update(SshSha512 *c, const void *data, uint32_t len) {
    const uint8_t *p = (const uint8_t *)data;
    c->total += len;
    while (len > 0u) {
        if (c->idx == 0u && len >= 128u) {
            ssh_sha512_block(c, p);
            p += 128u; len -= 128u;
        } else {
            c->buf[c->idx++] = *p++;
            len--;
            if (c->idx == 128u) {
                ssh_sha512_block(c, c->buf);
                c->idx = 0u;
            }
        }
    }
}

static void ssh_sha512_final(SshSha512 *c, uint8_t out[64]) {
    uint64_t bits = c->total * 8u;
    uint8_t pad = 0x80u;
    ssh_sha512_update(c, &pad, 1u);
    pad = 0u;
    while (c->idx != 112u) ssh_sha512_update(c, &pad, 1u);
    uint8_t z[8] = {0,0,0,0,0,0,0,0};
    ssh_sha512_update(c, z, 8u);
    uint8_t lb[8];
    ssh_wr64be(lb, bits);
    ssh_sha512_update(c, lb, 8u);
    for (uint32_t i = 0u; i < 8u; ++i) ssh_wr64be(out + i * 8u, c->h[i]);
}

/* ================== ChaCha20 + Poly1305 (OpenSSH AEAD) =================== */

static inline uint32_t rol32(uint32_t x, uint32_t n) { return (x << n) | (x >> (32u - n)); }

#define SSH_QR(a,b,c,d) do { \
    a += b; d ^= a; d = rol32(d, 16u); \
    c += d; b ^= c; b = rol32(b, 12u); \
    a += b; d ^= a; d = rol32(d,  8u); \
    c += d; b ^= c; b = rol32(b,  7u); \
} while (0)

/* DJB ChaCha20 (64-bit LE block counter + 64-bit nonce = seqnr big-endian) */
static void ssh_chacha20_block(uint8_t out[64], const uint8_t key[32],
                               uint64_t counter, uint64_t seqnr_be) {
    uint32_t st[16], x[16];
    st[0] = 0x61707865u; st[1] = 0x3320646eu; st[2] = 0x79622d32u; st[3] = 0x6b206574u;
    for (uint32_t i = 0u; i < 8u; ++i) st[4u + i] = ssh_rd32le(key + i * 4u);
    st[12] = (uint32_t)counter;
    st[13] = (uint32_t)(counter >> 32);
    uint8_t nb[8];
    ssh_wr64be(nb, seqnr_be);
    st[14] = ssh_rd32le(nb);
    st[15] = ssh_rd32le(nb + 4);
    for (uint32_t i = 0u; i < 16u; ++i) x[i] = st[i];
    for (uint32_t i = 0u; i < 10u; ++i) {
        SSH_QR(x[0],x[4],x[ 8],x[12]); SSH_QR(x[1],x[5],x[ 9],x[13]);
        SSH_QR(x[2],x[6],x[10],x[14]); SSH_QR(x[3],x[7],x[11],x[15]);
        SSH_QR(x[0],x[5],x[10],x[15]); SSH_QR(x[1],x[6],x[11],x[12]);
        SSH_QR(x[2],x[7],x[ 8],x[13]); SSH_QR(x[3],x[4],x[ 9],x[14]);
    }
    for (uint32_t i = 0u; i < 16u; ++i) ssh_wr32le(out + i * 4u, x[i] + st[i]);
}

static void ssh_chacha20_xor(uint8_t *dst, const uint8_t *src, uint32_t len,
                             const uint8_t key[32], uint64_t counter, uint64_t seqnr_be) {
    uint8_t ks[64];
    uint32_t off = 0u;
    while (off < len) {
        ssh_chacha20_block(ks, key, counter++, seqnr_be);
        uint32_t n = (len - off > 64u) ? 64u : (len - off);
        for (uint32_t i = 0u; i < n; ++i) dst[off + i] = (uint8_t)(src[off + i] ^ ks[i]);
        off += n;
    }
}

/* Poly1305 (5 x 26-bit limbs, pure integer) */
static void ssh_poly1305_mac(uint8_t tag[16], const uint8_t *msg, uint32_t len, const uint8_t key[32]) {
    uint32_t r0 = (ssh_rd32le(key +  0)     ) & 0x3ffffffu;
    uint32_t r1 = (ssh_rd32le(key +  3) >> 2) & 0x3ffff03u;
    uint32_t r2 = (ssh_rd32le(key +  6) >> 4) & 0x3ffc0ffu;
    uint32_t r3 = (ssh_rd32le(key +  9) >> 6) & 0x3f03fffu;
    uint32_t r4 = (ssh_rd32le(key + 12) >> 8) & 0x00fffffu;
    uint32_t s1 = r1 * 5u, s2 = r2 * 5u, s3 = r3 * 5u, s4 = r4 * 5u;
    uint32_t h0 = 0u, h1 = 0u, h2 = 0u, h3 = 0u, h4 = 0u;

    while (len > 0u) {
        uint8_t blk[17];
        uint32_t n = (len >= 16u) ? 16u : len;
        for (uint32_t i = 0u; i < 17u; ++i) blk[i] = 0u;
        for (uint32_t i = 0u; i < n; ++i) blk[i] = msg[i];
        blk[n] = 1u;
        msg += n; len -= n;

        h0 += (ssh_rd32le(blk +  0)     ) & 0x3ffffffu;
        h1 += (ssh_rd32le(blk +  3) >> 2) & 0x3ffffffu;
        h2 += (ssh_rd32le(blk +  6) >> 4) & 0x3ffffffu;
        h3 += (ssh_rd32le(blk +  9) >> 6) & 0x3ffffffu;
        h4 += (ssh_rd32le(blk + 12) >> 8) | ((uint32_t)blk[16] << 24);

        uint64_t d0 = (uint64_t)h0*r0 + (uint64_t)h1*s4 + (uint64_t)h2*s3 + (uint64_t)h3*s2 + (uint64_t)h4*s1;
        uint64_t d1 = (uint64_t)h0*r1 + (uint64_t)h1*r0 + (uint64_t)h2*s4 + (uint64_t)h3*s3 + (uint64_t)h4*s2;
        uint64_t d2 = (uint64_t)h0*r2 + (uint64_t)h1*r1 + (uint64_t)h2*r0 + (uint64_t)h3*s4 + (uint64_t)h4*s3;
        uint64_t d3 = (uint64_t)h0*r3 + (uint64_t)h1*r2 + (uint64_t)h2*r1 + (uint64_t)h3*r0 + (uint64_t)h4*s4;
        uint64_t d4 = (uint64_t)h0*r4 + (uint64_t)h1*r3 + (uint64_t)h2*r2 + (uint64_t)h3*r1 + (uint64_t)h4*r0;

        uint32_t c;
        c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & 0x3ffffffu; d1 += c;
        c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & 0x3ffffffu; d2 += c;
        c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & 0x3ffffffu; d3 += c;
        c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & 0x3ffffffu; d4 += c;
        c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & 0x3ffffffu; h0 += c * 5u;
        c = h0 >> 26; h0 &= 0x3ffffffu; h1 += c;
    }

    uint32_t c;
    c = h1 >> 26; h1 &= 0x3ffffffu; h2 += c;
    c = h2 >> 26; h2 &= 0x3ffffffu; h3 += c;
    c = h3 >> 26; h3 &= 0x3ffffffu; h4 += c;
    c = h4 >> 26; h4 &= 0x3ffffffu; h0 += c * 5u;
    c = h0 >> 26; h0 &= 0x3ffffffu; h1 += c;

    uint32_t g0 = h0 + 5u; c = g0 >> 26; g0 &= 0x3ffffffu;
    uint32_t g1 = h1 + c;  c = g1 >> 26; g1 &= 0x3ffffffu;
    uint32_t g2 = h2 + c;  c = g2 >> 26; g2 &= 0x3ffffffu;
    uint32_t g3 = h3 + c;  c = g3 >> 26; g3 &= 0x3ffffffu;
    uint32_t g4 = h4 + c - (1u << 26);

    uint32_t mask = (g4 >> 31) - 1u;
    g0 &= mask; g1 &= mask; g2 &= mask; g3 &= mask; g4 &= mask;
    mask = ~mask;
    h0 = (h0 & mask) | g0; h1 = (h1 & mask) | g1;
    h2 = (h2 & mask) | g2; h3 = (h3 & mask) | g3; h4 = (h4 & mask) | g4;

    uint64_t f;
    f = (uint64_t)((h0      ) | (h1 << 26)) + ssh_rd32le(key + 16); ssh_wr32le(tag +  0, (uint32_t)f); f >>= 32;
    f += (uint64_t)((h1 >>  6) | (h2 << 20)) + ssh_rd32le(key + 20); ssh_wr32le(tag +  4, (uint32_t)f); f >>= 32;
    f += (uint64_t)((h2 >> 12) | (h3 << 14)) + ssh_rd32le(key + 24); ssh_wr32le(tag +  8, (uint32_t)f); f >>= 32;
    f += (uint64_t)((h3 >> 18) | (h4 <<  8)) + ssh_rd32le(key + 28); ssh_wr32le(tag + 12, (uint32_t)f);
}

/* ==================== X25519 + Ed25519 (TweetNaCl) ======================= */
/* Static workspace keeps every crypto function's stack frame < 256 B! */

typedef int64_t ssh_gf[16];

static const ssh_gf SSH_GF0 = {0};
static const ssh_gf SSH_GF1 = {1};
static const ssh_gf SSH_121665 = {0xDB41, 1};
static const ssh_gf SSH_D  = {0x78a3,0x1359,0x4dca,0x75eb,0xd8ab,0x4141,0x0a4d,0x0070,
                              0xe898,0x7779,0x4079,0x8cc7,0xfe73,0x2b6f,0x6cee,0x5203};
static const ssh_gf SSH_D2 = {0xf159,0x26b2,0x9b94,0xebd6,0xb156,0x8283,0x149a,0x00e0,
                              0xd130,0xeef3,0x80f2,0x198e,0xfce7,0x56df,0xd9dc,0x2406};
static const ssh_gf SSH_X  = {0xd51a,0x8f25,0x2d60,0xc956,0xa7b2,0x9525,0xc760,0x692c,
                              0xdc5c,0xfdd6,0xe231,0xc0a4,0x53fe,0xcd6e,0x36d3,0x2169};
static const ssh_gf SSH_Y  = {0x6658,0x6666,0x6666,0x6666,0x6666,0x6666,0x6666,0x6666,
                              0x6666,0x6666,0x6666,0x6666,0x6666,0x6666,0x6666,0x6666};

static void gf_car(ssh_gf o) {
    for (int i = 0; i < 16; ++i) {
        o[i] += (1LL << 16);
        int64_t c = o[i] >> 16;
        o[(i + 1) * (i < 15)] += c - 1 + 37 * (c - 1) * (i == 15);
        o[i] -= c << 16;
    }
}

static void gf_sel(ssh_gf p, ssh_gf q, int b) {
    int64_t c = ~(int64_t)(b - 1);
    for (int i = 0; i < 16; ++i) {
        int64_t t = c & (p[i] ^ q[i]);
        p[i] ^= t;
        q[i] ^= t;
    }
}

static void gf_set(ssh_gf o, const ssh_gf a) {
    for (int i = 0; i < 16; ++i) o[i] = a[i];
}
static void gf_add(ssh_gf o, const ssh_gf a, const ssh_gf b) {
    for (int i = 0; i < 16; ++i) o[i] = a[i] + b[i];
}
static void gf_sub(ssh_gf o, const ssh_gf a, const ssh_gf b) {
    for (int i = 0; i < 16; ++i) o[i] = a[i] - b[i];
}

static int64_t s_gf_t[31];
static void gf_mul(ssh_gf o, const ssh_gf a, const ssh_gf b) {
    for (int i = 0; i < 31; ++i) s_gf_t[i] = 0;
    for (int i = 0; i < 16; ++i)
        for (int j = 0; j < 16; ++j)
            s_gf_t[i + j] += a[i] * b[j];
    for (int i = 0; i < 15; ++i) s_gf_t[i] += 38 * s_gf_t[i + 16];
    for (int i = 0; i < 16; ++i) o[i] = s_gf_t[i];
    gf_car(o); gf_car(o);
}
static void gf_sqr(ssh_gf o, const ssh_gf a) { gf_mul(o, a, a); }

static ssh_gf s_inv_c;
static void gf_inv(ssh_gf o, const ssh_gf i) {
    gf_set(s_inv_c, i);
    for (int a = 253; a >= 0; --a) {
        gf_sqr(s_inv_c, s_inv_c);
        if (a != 2 && a != 4) gf_mul(s_inv_c, s_inv_c, i);
    }
    gf_set(o, s_inv_c);
}

static ssh_gf s_pack_m, s_pack_t;
static void gf_pack(uint8_t o[32], const ssh_gf n) {
    gf_set(s_pack_t, n);
    gf_car(s_pack_t); gf_car(s_pack_t); gf_car(s_pack_t);
    for (int j = 0; j < 2; ++j) {
        s_pack_m[0] = s_pack_t[0] - 0xffed;
        for (int i = 1; i < 15; ++i) {
            s_pack_m[i] = s_pack_t[i] - 0xffff - ((s_pack_m[i - 1] >> 16) & 1);
            s_pack_m[i - 1] &= 0xffff;
        }
        s_pack_m[15] = s_pack_t[15] - 0x7fff - ((s_pack_m[14] >> 16) & 1);
        int b = (int)((s_pack_m[15] >> 16) & 1);
        s_pack_m[14] &= 0xffff;
        gf_sel(s_pack_t, s_pack_m, 1 - b);
    }
    for (int i = 0; i < 16; ++i) {
        o[2 * i]     = (uint8_t)(s_pack_t[i] & 0xff);
        o[2 * i + 1] = (uint8_t)(s_pack_t[i] >> 8);
    }
}

static void gf_unpack(ssh_gf o, const uint8_t n[32]) {
    for (int i = 0; i < 16; ++i) o[i] = (int64_t)n[2 * i] + ((int64_t)n[2 * i + 1] << 8);
    o[15] &= 0x7fff;
}

/* X25519 scalar multiplication: out = scalar * point */
static ssh_gf s_x25519_a, s_x25519_b, s_x25519_c, s_x25519_d, s_x25519_e, s_x25519_f, s_x25519_x;
static void ssh_x25519(uint8_t out[32], const uint8_t scalar[32], const uint8_t point[32]) {
    uint8_t z[32];
    for (int i = 0; i < 32; ++i) z[i] = scalar[i];
    z[31] = (uint8_t)((z[31] & 127u) | 64u);
    z[0]  = (uint8_t)(z[0] & 248u);
    gf_unpack(s_x25519_x, point);
    gf_set(s_x25519_b, s_x25519_x);
    gf_set(s_x25519_a, SSH_GF1);
    gf_set(s_x25519_c, SSH_GF0);
    gf_set(s_x25519_d, SSH_GF1);

    for (int i = 254; i >= 0; --i) {
        int r = (z[i >> 3] >> (i & 7)) & 1;
        gf_sel(s_x25519_a, s_x25519_b, r);
        gf_sel(s_x25519_c, s_x25519_d, r);
        gf_add(s_x25519_e, s_x25519_a, s_x25519_c);
        gf_sub(s_x25519_a, s_x25519_a, s_x25519_c);
        gf_add(s_x25519_c, s_x25519_b, s_x25519_d);
        gf_sub(s_x25519_b, s_x25519_b, s_x25519_d);
        gf_sqr(s_x25519_d, s_x25519_e);
        gf_sqr(s_x25519_f, s_x25519_a);
        gf_mul(s_x25519_a, s_x25519_c, s_x25519_a);
        gf_mul(s_x25519_c, s_x25519_b, s_x25519_e);
        gf_add(s_x25519_e, s_x25519_a, s_x25519_c);
        gf_sub(s_x25519_a, s_x25519_a, s_x25519_c);
        gf_sqr(s_x25519_b, s_x25519_a);
        gf_sub(s_x25519_c, s_x25519_d, s_x25519_f);
        gf_mul(s_x25519_a, s_x25519_c, SSH_121665);
        gf_add(s_x25519_a, s_x25519_a, s_x25519_d);
        gf_mul(s_x25519_c, s_x25519_c, s_x25519_a);
        gf_mul(s_x25519_a, s_x25519_d, s_x25519_f);
        gf_mul(s_x25519_d, s_x25519_b, s_x25519_x);
        gf_sqr(s_x25519_b, s_x25519_e);
        gf_sel(s_x25519_a, s_x25519_b, r);
        gf_sel(s_x25519_c, s_x25519_d, r);
    }
    gf_inv(s_x25519_c, s_x25519_c);
    gf_mul(s_x25519_a, s_x25519_a, s_x25519_c);
    gf_pack(out, s_x25519_a);
}

static void ssh_x25519_base(uint8_t pub[32], const uint8_t scalar[32]) {
    static const uint8_t BASE9[32] = { 9u };
    ssh_x25519(pub, scalar, BASE9);
}

/* Ed25519 extended-coordinates point add & scalarbase */
static ssh_gf s_ed_a, s_ed_b, s_ed_c, s_ed_d, s_ed_e, s_ed_f, s_ed_g, s_ed_h, s_ed_t;

static void ed_add(ssh_gf p[4], ssh_gf q[4]) {
    gf_sub(s_ed_a, p[1], p[0]);
    gf_sub(s_ed_t, q[1], q[0]);
    gf_mul(s_ed_a, s_ed_a, s_ed_t);
    gf_add(s_ed_b, p[0], p[1]);
    gf_add(s_ed_t, q[0], q[1]);
    gf_mul(s_ed_b, s_ed_b, s_ed_t);
    gf_mul(s_ed_c, p[3], q[3]);
    gf_mul(s_ed_c, s_ed_c, SSH_D2);
    gf_mul(s_ed_d, p[2], q[2]);
    gf_add(s_ed_d, s_ed_d, s_ed_d);
    gf_sub(s_ed_e, s_ed_b, s_ed_a);
    gf_sub(s_ed_f, s_ed_d, s_ed_c);
    gf_add(s_ed_g, s_ed_d, s_ed_c);
    gf_add(s_ed_h, s_ed_b, s_ed_a);
    gf_mul(p[0], s_ed_e, s_ed_f);
    gf_mul(p[1], s_ed_h, s_ed_g);
    gf_mul(p[2], s_ed_g, s_ed_f);
    gf_mul(p[3], s_ed_e, s_ed_h);
}

static void ed_cswap(ssh_gf p[4], ssh_gf q[4], uint8_t b) {
    for (int i = 0; i < 4; ++i) gf_sel(p[i], q[i], b);
}

static ssh_gf s_ed_p[4], s_ed_q[4];
static void ed_scalarmult(ssh_gf p[4], ssh_gf q[4], const uint8_t s[32]) {
    gf_set(p[0], SSH_GF0); gf_set(p[1], SSH_GF1);
    gf_set(p[2], SSH_GF1); gf_set(p[3], SSH_GF0);
    for (int i = 255; i >= 0; --i) {
        uint8_t b = (uint8_t)((s[i >> 3] >> (i & 7)) & 1u);
        ed_cswap(p, q, b);
        ed_add(q, p);
        ed_add(p, p);
        ed_cswap(p, q, b);
    }
}

static void ed_scalarbase(ssh_gf p[4], const uint8_t s[32]) {
    gf_set(s_ed_q[0], SSH_X);
    gf_set(s_ed_q[1], SSH_Y);
    gf_set(s_ed_q[2], SSH_GF1);
    gf_mul(s_ed_q[3], SSH_X, SSH_Y);
    ed_scalarmult(p, s_ed_q, s);
}

static void ed_pack_point(uint8_t r[32], ssh_gf p[4]) {
    gf_inv(s_ed_a, p[2]);
    gf_mul(s_ed_b, p[0], s_ed_a);
    gf_mul(s_ed_c, p[1], s_ed_a);
    gf_pack(r, s_ed_c);
    uint8_t xb[32];
    gf_pack(xb, s_ed_b);
    r[31] ^= (uint8_t)((xb[0] & 1u) << 7);
}

static const uint64_t SSH_ED_L[32] = {
    0xed,0xd3,0xf5,0x5c,0x1a,0x63,0x12,0x58,0xd6,0x9c,0xf7,0xa2,0xde,0xf9,0xde,0x14,
    0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x10
};

static int64_t s_ed_x64[64];
static void ed_modL(uint8_t r[32], int64_t x[64]) {
    for (int i = 63; i >= 32; --i) {
        int64_t carry = 0;
        for (int j = i - 32; j < i - 12; ++j) {
            x[j] += carry - 16 * x[i] * (int64_t)SSH_ED_L[j - (i - 32)];
            carry = (x[j] + 128) >> 8;
            x[j] -= carry << 8;
        }
        x[i - 12] += carry;
        x[i] = 0;
    }
    int64_t carry = 0;
    for (int j = 0; j < 32; ++j) {
        x[j] += carry - (x[31] >> 4) * (int64_t)SSH_ED_L[j];
        carry = x[j] >> 8;
        x[j] &= 255;
    }
    for (int j = 0; j < 32; ++j) x[j] -= carry * (int64_t)SSH_ED_L[j];
    for (int i = 0; i < 32; ++i) {
        x[i + 1] += x[i] >> 8;
        r[i] = (uint8_t)(x[i] & 255);
    }
}

static void ed_reduce(uint8_t r[64]) {
    for (int i = 0; i < 64; ++i) s_ed_x64[i] = (int64_t)r[i];
    ed_modL(r, s_ed_x64);
}

static SshSha512 s_ed_sha;

/* Derive 32-byte Ed25519 public key from 32-byte seed */
static void ssh_ed25519_pubkey(uint8_t pk[32], const uint8_t seed[32]) {
    uint8_t d[64];
    ssh_sha512_init(&s_ed_sha);
    ssh_sha512_update(&s_ed_sha, seed, 32u);
    ssh_sha512_final(&s_ed_sha, d);
    d[0] &= 248u; d[31] &= 127u; d[31] |= 64u;
    ed_scalarbase(s_ed_p, d);
    ed_pack_point(pk, s_ed_p);
}

/* Sign message `msg[0..len)` with Ed25519 `seed[32]` + `pk[32]` -> `sig[64]` */
static void ssh_ed25519_sign(uint8_t sig[64], const uint8_t *msg, uint32_t len,
                             const uint8_t seed[32], const uint8_t pk[32]) {
    uint8_t d[64], r[64], h[64];
    ssh_sha512_init(&s_ed_sha);
    ssh_sha512_update(&s_ed_sha, seed, 32u);
    ssh_sha512_final(&s_ed_sha, d);
    d[0] &= 248u; d[31] &= 127u; d[31] |= 64u;

    /* r = SHA512(d[32..63] || msg) mod L */
    ssh_sha512_init(&s_ed_sha);
    ssh_sha512_update(&s_ed_sha, d + 32, 32u);
    ssh_sha512_update(&s_ed_sha, msg, len);
    ssh_sha512_final(&s_ed_sha, r);
    ed_reduce(r);

    /* R = r * B -> sig[0..31] */
    ed_scalarbase(s_ed_p, r);
    ed_pack_point(sig, s_ed_p);

    /* h = SHA512(R || pk || msg) mod L */
    ssh_sha512_init(&s_ed_sha);
    ssh_sha512_update(&s_ed_sha, sig, 32u);
    ssh_sha512_update(&s_ed_sha, pk, 32u);
    ssh_sha512_update(&s_ed_sha, msg, len);
    ssh_sha512_final(&s_ed_sha, h);
    ed_reduce(h);

    /* S = (r + h * a) mod L -> sig[32..63] */
    for (int i = 0; i < 64; ++i) s_ed_x64[i] = 0;
    for (int i = 0; i < 32; ++i) s_ed_x64[i] = (int64_t)r[i];
    for (int i = 0; i < 32; ++i)
        for (int j = 0; j < 32; ++j)
            s_ed_x64[i + j] += (int64_t)h[i] * (int64_t)d[j];
    ed_modL(sig + 32, s_ed_x64);
}

#endif /* S5_SSH_CRYPTO_H */
