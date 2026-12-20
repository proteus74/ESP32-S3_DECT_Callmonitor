/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT channel plan, R-CRC and A-field helpers. */
#include <stdio.h>
#include <string.h>

#include "dect_phy.h"

int dect_band_carriers(enum dect_band band)
{
	return band == DECT_BAND_US ? 5 : 10;
}

uint32_t dect_carrier_khz(enum dect_band band, int c)
{
	if (c < 0 || c >= dect_band_carriers(band)) return 0;
	return (band == DECT_BAND_US ? 1928448u : 1897344u) - (uint32_t)c * 1728u;
}

uint16_t dect_rcrc(const uint8_t a[6])
{
	uint16_t crc = 0;

	for (int i = 0; i < 48; i++) {
		const int in = dect_bit(a, (unsigned)i);
		const int top = (crc >> 15) & 1;
		crc = (uint16_t)(crc << 1);
		if (top ^ in) crc ^= 0x0589;
	}
	return crc ^ 0x0001;
}

void dect_afield_seal(uint8_t a[8])
{
	const uint16_t c = dect_rcrc(a);
	a[6] = (uint8_t)(c >> 8);
	a[7] = (uint8_t)c;
}

bool dect_afield_crc_ok(const uint8_t a[8])
{
	return dect_rcrc(a) == (uint16_t)((a[6] << 8) | a[7]);
}

void dect_ahdr_parse(const uint8_t a[8], struct dect_ahdr *h)
{
	h->ta = (a[0] >> 5) & 7;
	h->q1 = (a[0] >> 4) & 1;
	h->ba = (a[0] >> 1) & 7;
	h->q2 = a[0] & 1;
}

uint8_t dect_ahdr_build(const struct dect_ahdr *h)
{
	return (uint8_t)(((h->ta & 7) << 5) | ((h->q1 & 1) << 4) | ((h->ba & 7) << 1) | (h->q2 & 1));
}

uint64_t dect_atail(const uint8_t a[8])
{
	uint64_t t = 0;
	for (int i = 1; i <= 5; i++) t = (t << 8) | a[i];
	return t;
}

void dect_atail_set(uint8_t a[8], uint64_t tail)
{
	for (int i = 5; i >= 1; i--) {
		a[i] = (uint8_t)tail;
		tail >>= 8;
	}
}

/* Qt static system info, as observed on real GAP bases (tail bit 0 = a8):
 * Qh a8-11 | NR a12 | SN a13-16 | SP a17-18 | Esc a19 | Txs a20-21 | Mc a22 | RF carriers a23-32 | spare a33 |
 * CN a34-39 | spare a40-41 | PSCN a42-47 */
/* Bits [from, from+n) of the 40-bit tail, counted from its MSB (a8 = tail bit 0). */
static unsigned tbits(uint64_t tail, int from, int n)
{
	return (unsigned)((tail >> (40 - from - n)) & ((1ull << n) - 1));
}

bool dect_qt_ssi_parse(uint64_t tail, struct dect_qt_ssi *s)
{
	/* EN 300 175-3 7.2.3.2: Qh 000 a8-10 | NR a11 | SN a12-15 | SP a16-17 | ESC a18 | Txs a19-20 | Mc a21 |
	 * RF carriers a22-31 | spare a32-33 | CN a34-39 | spare a40-41 | PSCN a42-47. (esp-dect had SN..RF carriers
	 * one bit later; a real base then shows 9 carriers and a PSCN sequence that does not fit.) */
	if (tbits(tail, 0, 3) != 0) return false;
	s->nr = (uint8_t)tbits(tail, 3, 1);
	s->sn = (uint8_t)tbits(tail, 4, 4);
	s->sp = (uint8_t)tbits(tail, 8, 2);
	s->esc = (uint8_t)tbits(tail, 10, 1);
	s->txs = (uint8_t)tbits(tail, 11, 2);
	s->mc = (uint8_t)tbits(tail, 13, 1);
	s->rfcars = (uint16_t)tbits(tail, 14, 10);
	s->cn = (uint8_t)tbits(tail, 26, 6);      /* a34..a39 (checked against real bases) */
	s->pscn = (uint8_t)tbits(tail, 34, 6);
	return true;
}

static const char *const ta_name[8] = {"Ct0", "Ct1", "NtCL", "Nt", "Qt", "Esc", "Mt", "Pt"};

int dect_afield_describe(const uint8_t a[8], char *buf, size_t len)
{
	struct dect_ahdr h;
	const uint64_t t = dect_atail(a);
	int n;

	dect_ahdr_parse(a, &h);
	n = snprintf(buf, len, "%-4s ba=%u q1=%u q2=%u ", ta_name[h.ta], h.ba, h.q1, h.q2);
	if (n < 0 || (size_t)n >= len) return n;
	buf += n;
	len -= (size_t)n;
	switch (h.ta) {
	case DECT_TA_NT:
	case DECT_TA_NT_CL:
		return n + snprintf(buf, len, "RFPI %010llx (ARC %u)", (unsigned long long)t, tbits(t, 1, 3));
	case DECT_TA_QT: {
		const unsigned qh = tbits(t, 0, 4);
		struct dect_qt_ssi s;
		if (dect_qt_ssi_parse(t, &s))
			return n + snprintf(buf, len, "SSI slot=%u carrier=%u pscn=%u rfcars=%03x nr=%u txs=%u", s.sn,
					    s.cn, s.pscn, s.rfcars, s.nr, s.txs);
		if (qh == 6) return n + snprintf(buf, len, "MFN %u", tbits(t, 16, 24));
		if (qh == 3)
			return n + snprintf(buf, len, "FP caps %05x hl %04x", tbits(t, 4, 20), tbits(t, 24, 16));
		if (qh == 4)
			return n + snprintf(buf, len, "ext FP caps %010llx", (unsigned long long)t);
		return n + snprintf(buf, len, "Qh=%u %010llx", qh, (unsigned long long)t);
	}
	default:
		return n + snprintf(buf, len, "%010llx", (unsigned long long)t);
	}
}

unsigned dect_packet_build(uint8_t *out, bool fp, const uint8_t a[8], const uint8_t *b41)
{
	const uint32_t s = fp ? DECT_SYNC_FP : DECT_SYNC_PP;
	unsigned n = 0;

	memset(out, 0, DECT_P32_BITS / 8 + 1);
	for (int i = 31; i >= 0; i--) dect_bit_set(out, n++, (s >> i) & 1);
	for (unsigned i = 0; i < DECT_A_BITS; i++) dect_bit_set(out, n++, dect_bit(a, i));
	if (b41) {
		for (unsigned i = 0; i < DECT_B_BITS + DECT_X_BITS; i++) dect_bit_set(out, n++, dect_bit(b41, i));
		/* Z-field: the X-field again. PTs compare the two to detect sliding collisions, and treat a mismatch as a
		 * bad bearer (they then hand the bearer over). */
		for (unsigned i = 0; i < DECT_Z_BITS; i++) dect_bit_set(out, n++, dect_bit(b41, DECT_B_BITS + i));
	}
	return n;
}

uint64_t dect_qt_ssi_build(const struct dect_qt_ssi *s)
{
	uint64_t t = 0;
	t |= (uint64_t)(s->nr & 1) << (40 - 4);
	t |= (uint64_t)(s->sn & 15) << (40 - 8);
	t |= (uint64_t)(s->sp & 3) << (40 - 10);
	t |= (uint64_t)(s->esc & 1) << (40 - 11);
	t |= (uint64_t)(s->txs & 3) << (40 - 13);
	t |= (uint64_t)(s->mc & 1) << (40 - 14);
	t |= (uint64_t)(s->rfcars & 0x3ff) << (40 - 24);
	t |= (uint64_t)(s->cn & 63) << (40 - 32);
	t |= (uint64_t)(s->pscn & 63);
	return t;
}

uint64_t dect_qt_fpcaps_build(uint32_t fpc20, uint16_t hlc16)
{
	return ((uint64_t)3 << 36) | ((uint64_t)(fpc20 & 0xfffff) << 16) | hlc16;
}

uint64_t dect_qt_mfn_build(uint32_t mfn24)
{
	return ((uint64_t)6 << 36) | (mfn24 & 0xffffff);
}

void dect_afield_make(uint8_t a[8], uint8_t ta, uint8_t ba, uint64_t tail)
{
	struct dect_ahdr h = {ta, 0, ba, 0};
	a[0] = dect_ahdr_build(&h);
	dect_atail_set(a, tail);
	dect_afield_seal(a);
}

/* ---------------------------------------------------------------- B-field */
static unsigned xtest_bit(unsigned i)
{
	return i < 80 ? i + 48u * (1u + i / 16u) : i + 240u;
}

uint8_t dect_xcrc(const uint8_t *b41)
{
	unsigned r = 0;
	for (unsigned i = 0; i < 80; i++) r ^= (unsigned)dect_bit(b41, xtest_bit(i)) << (3 - (i & 3));
	return (uint8_t)r;
}

bool dect_xcrc_ok(const uint8_t *b41)
{
	unsigned x = 0;
	for (unsigned i = 80; i < 84; i++) x = (x << 1) | dect_bit(b41, xtest_bit(i));
	return x == dect_xcrc(b41);
}

void dect_xcrc_set(uint8_t *b41)
{
	const uint8_t x = dect_xcrc(b41);
	for (unsigned i = 0; i < 4; i++) dect_bit_set(b41, DECT_B_BITS + i, (x >> (3 - i)) & 1);
}

/* 5-stage LFSR, Q3 = Q4 = 1, Q2..Q0 = f; output Q4; output inverted in alternate 31-bit periods, starting inverted.
 * The feedback taps are only in a figure, so they are chosen at first use to match annex E (see dect_scramble). */
static uint8_t scr[8][40];
static bool scr_ready;

static void scr_gen(int taps, uint8_t out[8][40])
{
	for (unsigned f = 0; f < 8; f++) {
		unsigned q = 0x18u | f; /* bit4 = Q4, bit3 = Q3, bits 2..0 = Q2 Q1 Q0 */
		memset(out[f], 0, 40);
		bool inv = true;
		for (unsigned i = 0; i < DECT_B_BITS; i++) {
			const unsigned o = ((q >> 4) & 1) ^ (inv ? 1u : 0u);
			if (o) out[f][i >> 3] |= (uint8_t)(0x80u >> (i & 7));
			if (q == 0x1f) inv = !inv; /* toggles on the state following all ones */
			unsigned fb;
			if (taps == 0) fb = ((q >> 4) ^ (q >> 1)) & 1;      /* Q4 ^ Q1 */
			else if (taps == 1) fb = ((q >> 4) ^ (q >> 2)) & 1; /* Q4 ^ Q2 */
			else if (taps == 2) fb = ((q >> 4) ^ (q >> 3)) & 1; /* Q4 ^ Q3 */
			else fb = ((q >> 4) ^ q) & 1;                       /* Q4 ^ Q0 */
			q = ((q << 1) | fb) & 0x1f;
		}
	}
}

/* annex E, table E.1: first 16 bits per frame (bit 0 first) and b317..b319 */
static const uint16_t scr_first16[8] = {0, 0, 0, 0, 0, 0, 0, 0};

static void scr_init(void)
{
	static const char *const col[8] = {"0011101111001101", "0011001011011110", "0010110111101010", "0010011101111001", "0001100101101111", "0001001110111100", "0000110010110111", "0111100110100100"};
	/* b78 b79 b317 b318 b319 */
	static const char *const tail[8] = {"00111", "10011", "00111", "10101", "01101", "11110", "10010", "00110"};
	(void)scr_first16;
	for (int taps = 0; taps < 4; taps++) {
		scr_gen(taps, scr);
		bool ok = true;
		for (unsigned f = 0; f < 8 && ok; f++) {
			for (unsigned i = 0; i < 16; i++)
				if (((scr[f][i >> 3] >> (7 - (i & 7))) & 1) != (unsigned)(col[f][i] - '0')) ok = false;
			for (unsigned i = 0; i < 5; i++) {
				const unsigned b = i < 2 ? 78 + i : 315 + i;
				if (((scr[f][b >> 3] >> (7 - (b & 7))) & 1) != (unsigned)(tail[f][i] - '0')) ok = false;
			}
		}
		if (ok) {
			scr_ready = true;
			return;
		}
	}
	scr_ready = true; /* no match: leaves the last candidate; dect_scramble_selftest() reports it */
	memset(scr, 0, sizeof scr);
}

bool dect_scramble_selftest(void)
{
	scr_init();
	for (unsigned f = 0; f < 8; f++)
		for (unsigned i = 0; i < 40; i++)
			if (scr[f][i]) return true;
	return false;
}

void dect_scramble(uint8_t *b41, unsigned frame)
{
	if (!scr_ready) scr_init();
	const uint8_t *s = scr[frame & 7];
	for (unsigned i = 0; i < 40; i++) b41[i] ^= s[i];
}

void dect_bfield_make(uint8_t *b41, const uint8_t *data40, unsigned frame)
{
	memset(b41, 0, 41);
	if (data40) memcpy(b41, data40, 40);
	else memset(b41, 0xff, 40);
	dect_scramble(b41, frame);
	dect_xcrc_set(b41);
}
