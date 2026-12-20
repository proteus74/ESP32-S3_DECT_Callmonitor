/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT Standard Authentication Algorithm (DSAA) and the A11/A12/A21/A22 processes of EN 300 175-7.
 * Written from the published description of the algorithm; checked against the EN 300 175-7 annex K example. */
#include <string.h>

#include "dect_auth.h"

/* the DSAA substitution table (a permutation of 0..255) */
static const uint8_t S[256] = {
	0xb0, 0x68, 0x6f, 0xf6, 0x7d, 0xe8, 0x16, 0x85, 0x39, 0x7c, 0x7f, 0xde, 0x43, 0xf0, 0x59, 0xa9,
	0xfb, 0x80, 0x32, 0xae, 0x5f, 0x25, 0x8c, 0xf5, 0x94, 0x6b, 0xd8, 0xea, 0x88, 0x98, 0xc2, 0x29,
	0xcf, 0x3a, 0x50, 0x96, 0x1c, 0x08, 0x95, 0xf4, 0x82, 0x37, 0x0a, 0x56, 0x2c, 0xff, 0x4f, 0xc4,
	0x60, 0xa5, 0x83, 0x21, 0x30, 0xf8, 0xf3, 0x28, 0xfa, 0x93, 0x49, 0x34, 0x42, 0x78, 0xbf, 0xfc,
	0x61, 0xc6, 0xf1, 0xa7, 0x1a, 0x53, 0x03, 0x4d, 0x86, 0xd3, 0x04, 0x87, 0x7e, 0x8f, 0xa0, 0xb7,
	0x31, 0xb3, 0xe7, 0x0e, 0x2f, 0xcc, 0x69, 0xc3, 0xc0, 0xd9, 0xc8, 0x13, 0xdc, 0x8b, 0x01, 0x52,
	0xc1, 0x48, 0xef, 0xaf, 0x73, 0xdd, 0x5c, 0x2e, 0x19, 0x91, 0xdf, 0x22, 0xd5, 0x3d, 0x0d, 0xa3,
	0x58, 0x81, 0x3e, 0xfd, 0x62, 0x44, 0x24, 0x2d, 0xb6, 0x8d, 0x5a, 0x05, 0x17, 0xbe, 0x27, 0x54,
	0x5d, 0x9d, 0xd6, 0xad, 0x6c, 0xed, 0x64, 0xce, 0xf2, 0x72, 0x3f, 0xd4, 0x46, 0xa4, 0x10, 0xa2,
	0x3b, 0x89, 0x97, 0x4c, 0x6e, 0x74, 0x99, 0xe4, 0xe3, 0xbb, 0xee, 0x70, 0x00, 0xbd, 0x65, 0x20,
	0x0f, 0x7a, 0xe9, 0x9e, 0x9b, 0xc7, 0xb5, 0x63, 0xe6, 0xaa, 0xe1, 0x8a, 0xc5, 0x07, 0x06, 0x1e,
	0x5e, 0x1d, 0x35, 0x38, 0x77, 0x14, 0x11, 0xe2, 0xb9, 0x84, 0x18, 0x9f, 0x2a, 0xcb, 0xda, 0xf7,
	0xa6, 0xb2, 0x66, 0x7b, 0xb1, 0x9c, 0x6d, 0x6a, 0xf9, 0xfe, 0xca, 0xc9, 0xa8, 0x41, 0xbc, 0x79,
	0xdb, 0xb8, 0x67, 0xba, 0xac, 0x36, 0xab, 0x92, 0x4b, 0xd7, 0xe5, 0x9a, 0x76, 0xcd, 0x15, 0x1f,
	0x4e, 0x4a, 0x57, 0x71, 0x1b, 0x55, 0x09, 0x51, 0x33, 0x0c, 0xb4, 0x8e, 0x2b, 0xe0, 0xd0, 0x5b,
	0x47, 0x75, 0x45, 0x40, 0x02, 0xd1, 0x3c, 0xec, 0x23, 0xeb, 0x0b, 0xd2, 0xa1, 0x90, 0x26, 0x12,
};

/* Bit i of a 64-bit block: byte i/8, bit i%8 (LSB first). */
static inline unsigned getb(const uint8_t *v, unsigned i) { return (v[i >> 3] >> (i & 7)) & 1u; }

/* Spread the 64 bits of t: input bit i moves to position (start + i * step) mod 64. */
static void spread(uint8_t t[8], unsigned start, unsigned step)
{
	uint8_t o[8] = {0};
	unsigned p = start;
	for (unsigned i = 0; i < 64; i++) {
		o[p >> 3] |= (uint8_t)(getb(t, i) << (p & 7));
		p = (p + step) & 63u;
	}
	memcpy(t, o, 8);
}

/* Diffusion layers: byte i += a partner byte, with a factor of 2 or 3 on itself (mod 256). Partners are i^4, i^2, i^1;
 * the factor is 3 when bit 2, 1 or 0 of i is set, respectively. */
static void diffuse(uint8_t s[8], unsigned d)
{
	uint8_t o[8];
	for (unsigned i = 0; i < 8; i++) o[i] = (uint8_t)(s[i ^ d] + ((i & d) ? 3u : 2u) * s[i]);
	memcpy(s, o, 8);
}

/* The keyed core: six rounds of (spread key, substitute state ^ key, diffuse), diffusion distances 4, 2, 1. */
static void core(uint8_t t[8], uint8_t s[8], unsigned start, unsigned step)
{
	for (unsigned r = 0; r < 6; r++) {
		spread(t, start, step);
		for (unsigned i = 0; i < 8; i++) s[i] = S[s[i] ^ t[i]];
		diffuse(s, 4u >> (r % 3));
	}
}

static void reverse(uint8_t *v, unsigned n)
{
	for (unsigned i = 0; i < n / 2; i++) {
		const uint8_t x = v[i];
		v[i] = v[n - 1 - i];
		v[n - 1 - i] = x;
	}
}

/* One two-core step: x keyed by k, then k keyed by the result; k ends as the result. */
static void two_cores(uint8_t x[8], uint8_t k[8], unsigned s1, unsigned d1, unsigned s2, unsigned d2)
{
	uint8_t t[8];
	memcpy(t, x, 8);
	core(t, k, s1, d1);
	core(k, x, s2, d2);
	memcpy(k, x, 8);
}

void dect_dsaa(const uint8_t key[16], const uint8_t rand[8], uint8_t out[16])
{
	uint8_t k[16], r[8], a[8];
	memcpy(k, key, 16);
	reverse(k, 16);
	memcpy(r, rand, 8);
	reverse(r, 8);
	two_cores(r, k + 4, 46, 35, 25, 47);
	memcpy(a, k + 4, 8);
	memcpy(k + 4, k + 12, 4);
	memcpy(r, a, 8);
	two_cores(r, k, 60, 27, 55, 39);
	reverse(a, 8);
	reverse(k, 4);
	reverse(k + 4, 4);
	memcpy(out, k + 4, 4);
	memcpy(out + 4, a, 8);
	memcpy(out + 12, k, 4);
}

void dect_pin_to_ac(const char *pin, uint8_t ac[4])
{
	/* BCD digits right-aligned, unused nibbles F: "9124" -> FF FF 91 24 */
	memset(ac, 0xff, 4);
	const size_t n = strlen(pin);
	for (size_t i = 0; i < n && i < 8; i++) {
		const unsigned d = (unsigned)(pin[n - 1 - i] - '0') & 0xfu, byte = 3 - (unsigned)(i / 2);
		if (i & 1) ac[byte] = (uint8_t)((ac[byte] & 0x0f) | d << 4);
		else ac[byte] = (uint8_t)((ac[byte] & 0xf0) | d);
	}
}

void dect_auth_b1(const uint8_t *v, unsigned len, uint8_t k[16])
{
	for (unsigned i = 0; i < 16; i++) k[i] = v[i % len];
}

void dect_auth_a11(const uint8_t k[16], const uint8_t rs[8], uint8_t ks[16])
{
	dect_dsaa(k, rs, ks);
}

void dect_auth_a12(const uint8_t ks[16], const uint8_t rand_f[8], uint8_t dck[8], uint8_t res1[4])
{
	uint8_t e[16];
	dect_dsaa(ks, rand_f, e);
	if (dck) memcpy(dck, e + 4, 8);
	memcpy(res1, e + 12, 4);
}

void dect_auth_a21(const uint8_t k[16], const uint8_t rs[8], uint8_t ks2[16])
{
	dect_dsaa(k, rs, ks2);
	for (unsigned i = 0; i < 16; i++) ks2[i] ^= 0xaa;
}

void dect_auth_a22(const uint8_t ks2[16], const uint8_t rand_p[8], uint8_t res2[4])
{
	uint8_t e[16];
	dect_dsaa(ks2, rand_p, e);
	memcpy(res2, e + 12, 4);
}
