/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT receiver: 16 MS/s raw I/Q -> mix the carrier to 0 Hz -> boxcar + decimate by 2 -> FM discriminator ->
 * S-field correlation -> slicing -> A-field (R-CRC) and B-field bits.
 *
 * The capture is expected with the LO offset from the carrier (e.g. 2 MHz), so the LO leakage / DC lands at
 * -if_hz after mixing; the boxcar has its nulls at multiples of fs/L = 2 MHz and removes it. */
#include <math.h>
#include <string.h>

#include "dect_phy.h"

#ifndef DECT_HOT
#define DECT_HOT
#endif
#define PI_F 3.14159265f
#define POW_BLOCK 16          /* discriminator samples per power value */
#define SYNC_HOLDOFF_BITS 2   /* look this far past a threshold crossing for the peak */

static inline float fast_atan2f(float y, float x)
{
	const float ax = fabsf(x), ay = fabsf(y);
	const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
	if (mx == 0.0f) return 0.0f;
	const float a = mn / mx, s = a * a;
	float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
	if (ay > ax) r = 1.57079637f - r;
	if (x < 0) r = PI_F - r;
	return y < 0 ? -r : r;
}

struct work {
	int decim;       /* input samples per discriminator sample */
	int n_ofs;       /* input sample index of discriminator sample 0 */
	int16_t *disc;   /* discriminator, units of pi/32768 rad per (decimated) sample */
	float *pow;      /* mean |z|^2 per POW_BLOCK decimated samples */
	uint32_t m;      /* decimated sample count */
};

size_t dect_rx_work_bytes(uint32_t n)
{
	const uint32_t m = n / 2 + 1;
	return ((size_t)m * sizeof(int16_t) + 3u) / 4u * 4u + (size_t)(m / POW_BLOCK + 1) * sizeof(float);
}

/* ---- integer front end for IF = +-fs/8, L = 8 (16 MS/s, 2 MHz offset): the NCO is an exact 8-sample cycle */
static uint16_t rcp_tab[256];   /* 2^23 / m for m = 256..511 */
static int16_t atn_tab[257];    /* atan(i/256) in units of pi/32768 */
static bool int_ready;

static void int_init(void)
{
	for (int m = 0; m < 256; m++) rcp_tab[m] = (uint16_t)((8388608u + (uint32_t)(m + 256) / 2u) / (uint32_t)(m + 256));
	for (int i = 0; i <= 256; i++) atn_tab[i] = (int16_t)lround(atan(i / 256.0) * 32768.0 / 3.14159265358979323846);
	int_ready = true;
}

/* atan2(y, x) in units of pi/32768, clamped to int16 */
static inline int16_t iatan2(int32_t y, int32_t x)
{
	const uint32_t ax = (uint32_t)(x < 0 ? -x : x), ay = (uint32_t)(y < 0 ? -y : y);
	const uint32_t mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
	if (mx == 0) return 0;
	const int sh = __builtin_clz(mx);
	const uint32_t mxn = mx << sh, mnn = mn << sh;
	const uint32_t a16 = ((mnn >> 16) * rcp_tab[(mxn >> 23) - 256u]) >> 14;   /* mn/mx * 65536 */
	const uint32_t i = a16 >> 8, f = a16 & 255u;
	int32_t r = i >= 256 ? atn_tab[256] : atn_tab[i] + (((atn_tab[i + 1] - atn_tab[i]) * (int32_t)f) >> 8);
	if (ay > ax) r = 16384 - r;
	if (x < 0) r = 32768 - r;
	if (y < 0) r = -r;
	return (int16_t)(r > 32767 ? 32767 : r);
}

/* e^{j pi ph/4} * 256 (diagonals 181 = 256/sqrt 2) */
static const int16_t mix_cr[8] = {256, 181, 0, -181, -256, -181, 0, 181};
static const int16_t mix_ci[8] = {0, 181, 256, 181, 0, -181, -256, -181};

struct fe_state {
	int32_t hi[4], hq[4];     /* pair sums, 4-tap history: boxcar 8 + decimate 2 = pair sums + boxcar 4 */
	int32_t si, sq, zi, zq;
	int32_t oi, oq;           /* mixed odd sample waiting for its pair (generic path) */
	uint32_t pacc, m;
	int pn;
};

static inline __attribute__((always_inline)) void fe_mix(uint32_t wd, int ph, int dir, int32_t *yi, int32_t *yq)
{
	const int32_t xi = (int32_t)(wd << 12) >> 22, xq = (int32_t)(wd << 22) >> 22;
	const int32_t c = mix_cr[ph], sn = dir > 0 ? mix_ci[ph] : -mix_ci[ph];
	*yi = (xi * c - xq * sn) >> 7;
	*yq = (xi * sn + xq * c) >> 7;
}

/* one decimated output from pair j (= output index mod 4) with pair sum (pi, pq) */
static inline __attribute__((always_inline)) void fe_pair(struct fe_state *st, struct work *w, int j, int32_t pi,
							   int32_t pq)
{
	st->si += pi - st->hi[j];
	st->sq += pq - st->hq[j];
	st->hi[j] = pi;
	st->hq[j] = pq;
	const int32_t si = st->si, sq = st->sq;
	const int32_t di = si * st->zi + sq * st->zq, dq = sq * st->zi - si * st->zq;
	w->disc[st->m] = iatan2(dq, di);
	st->zi = si;
	st->zq = sq;
	/* |z|^2 is 4x the float path's (y scaled by 2); >> 4 keeps 16 of them in 32 bits */
	st->pacc += (uint32_t)(si * si + sq * sq) >> 4;
	if (++st->pn == POW_BLOCK) {
		w->pow[st->m / POW_BLOCK] = (float)st->pacc * (1.0f / (4.0f * 64.0f));
		st->pacc = 0;
		st->pn = 0;
	}
	st->m++;
}

static inline __attribute__((always_inline)) void fe_run(const struct dect_seg *segs, int nsegs, struct work *w,
							  int dir)
{
	struct fe_state st;
	memset(&st, 0, sizeof(st));
	uint32_t n = 0; /* input sample index; outputs follow even samples, pairs are (n odd, n+1 even) */
	for (int s = 0; s < nsegs; s++) {
		const uint32_t *wd = segs[s].words;
		const uint32_t cnt = segs[s].count;
		uint32_t k = 0;
		while (k < cnt) {
			if ((n & 7u) == 7u && k + 8 <= cnt) {
				/* fast path: 4 pairs, phases (7,0) (1,2) (3,4) (5,6), all constants */
				for (; k + 8 <= cnt; k += 8, n += 8) {
					int32_t ai, aq, bi, bq;
					fe_mix(wd[k], 7, dir, &ai, &aq);
					fe_mix(wd[k + 1], 0, dir, &bi, &bq);
					fe_pair(&st, w, 0, ai + bi, aq + bq);
					fe_mix(wd[k + 2], 1, dir, &ai, &aq);
					fe_mix(wd[k + 3], 2, dir, &bi, &bq);
					fe_pair(&st, w, 1, ai + bi, aq + bq);
					fe_mix(wd[k + 4], 3, dir, &ai, &aq);
					fe_mix(wd[k + 5], 4, dir, &bi, &bq);
					fe_pair(&st, w, 2, ai + bi, aq + bq);
					fe_mix(wd[k + 6], 5, dir, &ai, &aq);
					fe_mix(wd[k + 7], 6, dir, &bi, &bq);
					fe_pair(&st, w, 3, ai + bi, aq + bq);
				}
				continue;
			}
			/* generic: one sample (edges, segment seams) */
			int32_t yi, yq;
			const unsigned ph = n & 7u;
			const int32_t xi = (int32_t)(wd[k] << 12) >> 22, xq = (int32_t)(wd[k] << 22) >> 22;
			const int32_t c = mix_cr[ph], sn = dir > 0 ? mix_ci[ph] : -mix_ci[ph];
			yi = (xi * c - xq * sn) >> 7;
			yq = (xi * sn + xq * c) >> 7;
			if (n & 1u) {
				st.oi = yi;
				st.oq = yq;
			} else {
				fe_pair(&st, w, (int)((n >> 1) & 3u), st.oi + yi, st.oq + yq);
				st.oi = st.oq = 0;
			}
			k++;
			n++;
		}
	}
	if (st.pn) w->pow[st.m / POW_BLOCK] = (float)st.pacc * (1.0f / (4.0f * 64.0f)) * (float)POW_BLOCK / (float)st.pn;
	w->m = st.m;
}


/* Decimate by 4: quad sums Q(r) of samples 4r..4r+3, boxcar 8 = Q(r) + Q(r-1), one output per quad.
 * Phasors for ph 4..7 are minus those of 0..3, so a block of 8 is two quads with shared formulas. dir < 0 mixes by
 * the conjugate: y = conj(mix+(conj x)). */
static inline __attribute__((always_inline)) void quad_mix(const uint32_t *wd, int dir, int32_t *qi, int32_t *qq)
{
	int32_t x[4][2];
	for (int i = 0; i < 4; i++) {
		x[i][0] = (int32_t)(wd[i] << 12) >> 22;
		x[i][1] = dir > 0 ? (int32_t)(wd[i] << 22) >> 22 : -((int32_t)(wd[i] << 22) >> 22);
	}
	/* ph0: x; ph2: j x; ph1: (1+j)/sqrt2 x; ph3: (-1+j)/sqrt2 x; axes scaled by 2, diagonals by 181/128 */
	const int32_t ai = 2 * (x[0][0] - x[2][1]), aq = 2 * (x[0][1] + x[2][0]);
	const int32_t di = (x[1][0] - x[1][1]) - (x[3][0] + x[3][1]), dq = (x[1][0] + x[1][1]) + (x[3][0] - x[3][1]);
	*qi = ai + ((di * 181) >> 7);
	*qq = dir > 0 ? aq + ((dq * 181) >> 7) : -(aq + ((dq * 181) >> 7));
}

static inline __attribute__((always_inline)) void fe4_out(struct work *w, uint32_t *m, int32_t si, int32_t sq,
							   int32_t *zi, int32_t *zq)
{
	const int32_t di = si * *zi + sq * *zq, dq = sq * *zi - si * *zq;
	w->disc[*m] = iatan2(dq, di);
	*zi = si;
	*zq = sq;
	if ((*m & (POW_BLOCK - 1)) == 0) w->pow[*m / POW_BLOCK] = (float)(si * si + sq * sq) * (1.0f / 256.0f);
	(*m)++;
}

static inline __attribute__((always_inline)) void fe_run4(const struct dect_seg *segs, int nsegs, struct work *w,
							   int dir)
{
	int32_t pqi = 0, pqq = 0;    /* previous quad */
	int32_t ai = 0, aq = 0;      /* partial quad (generic path) */
	int32_t zi = 0, zq = 0;
	uint32_t m = 0, n = 0;
	for (int s = 0; s < nsegs; s++) {
		const uint32_t *wd = segs[s].words;
		const uint32_t cnt = segs[s].count;
		uint32_t k = 0;
		while (k < cnt) {
			if ((n & 7u) == 0 && k + 8 <= cnt) {
				for (; k + 8 <= cnt; k += 8, n += 8) {
					int32_t qi, qq;
					quad_mix(wd + k, dir, &qi, &qq);
					fe4_out(w, &m, qi + pqi, qq + pqq, &zi, &zq);
					int32_t ri, rq;
					quad_mix(wd + k + 4, dir, &ri, &rq);
					ri = -ri;
					rq = -rq;
					fe4_out(w, &m, ri + qi, rq + qq, &zi, &zq);
					pqi = ri;
					pqq = rq;
				}
				continue;
			}
			const unsigned ph = n & 7u;
			const int32_t xi = (int32_t)(wd[k] << 12) >> 22, xq = (int32_t)(wd[k] << 22) >> 22;
			const int32_t c = mix_cr[ph], sn = dir > 0 ? mix_ci[ph] : -mix_ci[ph];
			ai += (xi * c - xq * sn) >> 7;
			aq += (xi * sn + xq * c) >> 7;
			if ((n & 3u) == 3u) {
				fe4_out(w, &m, ai + pqi, aq + pqq, &zi, &zq);
				pqi = ai;
				pqq = aq;
				ai = aq = 0;
			}
			k++;
			n++;
		}
	}
	w->m = m;
}

static bool front_end_int(const struct dect_rx_cfg *cfg, const struct dect_seg *segs, int nsegs, struct work *w)
{
	const double ratio = cfg->if_hz / cfg->fs;
	if (lround(cfg->fs / 2e6) != 8) return false;
	if (!int_ready) int_init();
	const int dir = fabs(ratio + 0.125) < 1e-9 ? 1 : fabs(ratio - 0.125) < 1e-9 ? -1 : 0; /* mix by e^{dir j pi n/4} */
	if (!dir) return false;
	if (cfg->decim == 4) {
		w->decim = 4;
		w->n_ofs = 3;
		if (dir > 0) fe_run4(segs, nsegs, w, 1);
		else fe_run4(segs, nsegs, w, -1);
	} else if (dir > 0) fe_run(segs, nsegs, w, 1);
	else fe_run(segs, nsegs, w, -1);
	return true;
}

DECT_HOT __attribute__((noinline)) static void front_end(const struct dect_rx_cfg *cfg, const struct dect_seg *segs,
							int nsegs, struct work *w)
{
	w->decim = 2;
	w->n_ofs = 0;
	if (front_end_int(cfg, segs, nsegs, w)) return;
	const int L = (int)lround(cfg->fs / 2e6) > 1 ? (int)lround(cfg->fs / 2e6) : 1;
	const double dph = -2.0 * 3.14159265358979323846 * cfg->if_hz / cfg->fs;
	const float rc = (float)cos(dph), rs = (float)sin(dph);
	const float inv_l2 = 1.0f / (float)(L * L), inv_pb = 1.0f / POW_BLOCK;
	float pr = 1.0f, pi = 0.0f;   /* NCO phasor */
	float hi[64], hq[64];         /* boxcar history (L <= 64) */
	float si = 0.0f, sq = 0.0f, zi_prev = 0.0f, zq_prev = 0.0f, pacc = 0.0f;
	uint32_t n = 0, m = 0;
	int hp = 0, pn = 0;

	memset(hi, 0, sizeof(hi));
	memset(hq, 0, sizeof(hq));
	for (int s = 0; s < nsegs; s++) {
		for (uint32_t k = 0; k < segs[s].count; k++, n++) {
			const uint32_t wd = segs[s].words[k];
			const float xi = (float)((int32_t)(wd << 12) >> 22), xq = (float)((int32_t)(wd << 22) >> 22);
			/* mix */
			const float yi = xi * pr - xq * pi, yq = xi * pi + xq * pr;
			const float npr = pr * rc - pi * rs;
			pi = pr * rs + pi * rc;
			pr = npr;
			if ((n & 1023u) == 0) {
				const float g = 1.0f / sqrtf(pr * pr + pi * pi);
				pr *= g;
				pi *= g;
			}
			/* boxcar */
			si += yi - hi[hp];
			sq += yq - hq[hp];
			hi[hp] = yi;
			hq[hp] = yq;
			if (++hp == L) hp = 0;
			if (n & 1u) continue;
			/* decimated output z = (si, sq) */
			const float di = si * zi_prev + sq * zq_prev, dq = sq * zi_prev - si * zq_prev;
			float a = fast_atan2f(dq, di) * (32768.0f / PI_F);
			if (a > 32767.0f) a = 32767.0f;
			if (a < -32768.0f) a = -32768.0f;
			w->disc[m] = (int16_t)a;
			zi_prev = si;
			zq_prev = sq;
			pacc += (si * si + sq * sq) * inv_l2;
			if (++pn == POW_BLOCK) {
				w->pow[m / POW_BLOCK] = pacc * inv_pb;
				pacc = 0.0f;
				pn = 0;
			}
			m++;
		}
	}
	if (pn) w->pow[m / POW_BLOCK] = pacc / (float)pn;
	w->m = m;
}

/* Linear interpolation of the discriminator at fractional position t. */
static inline float disc_at(const struct work *w, float t)
{
	if (t < 0) t = 0;
	const uint32_t i = (uint32_t)t;
	if (i + 1 >= w->m) return w->disc[w->m - 1];
	const float f = t - (float)i;
	return (float)w->disc[i] * (1.0f - f) + (float)w->disc[i + 1] * f;
}

static int cks[DECT_S_BITS];   /* sample offset of each S-field bit centre (decimated) */
static int8_t sgn[DECT_S_BITS];

/* Single precision only: the S3 has no double FPU. Values are |d| < 32768, 32 terms: fits a float well enough. */
static float sync_corr(const struct work *w, uint32_t n)
{
	float c = 0, e = 0, s = 0;
	const int16_t *d0 = w->disc + n;
	for (int k = 0; k < DECT_S_BITS; k++) {
		const float d = (float)d0[cks[k]];
		c += sgn[k] > 0 ? d : -d;
		s += d;
		e += d * d;
	}
	const float var = e - s * s * (1.0f / DECT_S_BITS);
	if (var <= 1.0f) return 0.0f;
	return c / sqrtf((float)DECT_S_BITS * var);
}

/* |sync_corr| >= thr without the sqrt and divide: c^2 >= thr^2 * N * var */
DECT_HOT static bool sync_hit(const struct work *w, uint32_t n, float thr2n)
{
	int32_t c = 0, s = 0;
	float e = 0;
	const int16_t *d0 = w->disc + n;
	for (int k = 0; k < DECT_S_BITS; k++) {
		const int32_t d = d0[cks[k]];
		c += sgn[k] > 0 ? d : -d;
		s += d;
		e += (float)(d * d);
	}
	const float var = e - (float)s * (float)s * (1.0f / DECT_S_BITS);
	return var > 1.0f && (float)c * (float)c >= thr2n * var;
}

static void slice(const struct work *w, float t0, float spb, float cfo, unsigned from, unsigned nbits, bool inv,
		  uint8_t *out)
{
	for (unsigned k = 0; k < nbits; k++) {
		const float v = disc_at(w, t0 + ((float)(from + k) + 0.5f) * spb) - cfo;
		dect_bit_set(out, k, (v > 0) != inv);
	}
}

static int popcount32(uint32_t x)
{
	int n = 0;
	while (x) {
		x &= x - 1;
		n++;
	}
	return n;
}

uint32_t (*dect_rx_clock)(void);
uint32_t dect_rx_prof[4];
#define PROF(i) do { if (dect_rx_clock) dect_rx_prof[i] = dect_rx_clock(); } while (0)

int dect_rx_process(const struct dect_rx_cfg *cfg, const struct dect_seg *segs, int nsegs, void *work,
		    struct dect_pkt *out, int max_out)
{
	PROF(0);
	uint32_t total = 0;
	for (int s = 0; s < nsegs; s++) total += segs[s].count;
	const uint32_t m_max = total / 2 + 1;
	struct work w = {
		.disc = (int16_t *)work,
		.pow = (float *)((uint8_t *)work + ((size_t)m_max * sizeof(int16_t) + 3u) / 4u * 4u),
	};
	const float thr = cfg->corr_min > 0 ? cfg->corr_min : 0.7f;
	int found = 0;

	PROF(1);
	front_end(cfg, segs, nsegs, &w);
	PROF(2);
	const float fd = (float)(cfg->fs / (double)w.decim);
	const float spb = fd / (float)DECT_BITRATE;
	for (int k = 0; k < DECT_S_BITS; k++) {
		cks[k] = (int)lroundf(((float)k + 0.5f) * spb);
		sgn[k] = (int8_t)(((DECT_SYNC_FP >> (31 - k)) & 1u) ? 1 : -1);
	}

	PROF(3);
	const uint32_t need = (uint32_t)ceilf((float)DECT_P00_BITS * spb) + 2;
	/* the S-field correlation index is ~1 decimated sample per 2 input samples, after the front-end delay */
	uint32_t n = 1, n_end = w.m;
	if (cfg->search_hi > cfg->search_lo) {
		const uint32_t D = (uint32_t)w.decim;
		n = cfg->search_lo / D > 1 ? cfg->search_lo / D : 1;
		n_end = cfg->search_hi / D + 4 < w.m ? cfg->search_hi / D + 4 : w.m;
	}
	const float thr2 = thr * thr * (float)DECT_S_BITS;
	while (n < n_end && n + need < w.m && found < max_out) {
		if (!sync_hit(&w, n, thr2)) {
			n++;
			continue;
		}
		const float c = sync_corr(&w, n);
		/* the peak, a little further on */
		uint32_t best = n;
		float bc = c;
		const uint32_t end = n + (uint32_t)(SYNC_HOLDOFF_BITS * spb);
		for (uint32_t j = n + 1; j <= end && j + need < w.m; j++) {
			const float cj = sync_corr(&w, j);
			if (fabsf(cj) > fabsf(bc)) {
				bc = cj;
				best = j;
			}
		}
		/* parabolic refinement */
		float t0 = (float)best;
		if (best > 1 && best + need + 1 < w.m) {
			const float cm = fabsf(sync_corr(&w, best - 1)), cp = fabsf(sync_corr(&w, best + 1));
			const float den = cm - 2.0f * fabsf(bc) + cp;
			if (den < 0) {
				float d = 0.5f * (cm - cp) / den;
				if (d > 0.5f) d = 0.5f;
				if (d < -0.5f) d = -0.5f;
				t0 += d;
			}
		}

		struct dect_pkt *p = &out[found];
		memset(p, 0, sizeof(*p));
		/* CFO from the preamble (alternating bits: zero mean) */
		float cfo = 0;
		/* bits 2..15: skips the ramp-in of the first bits, still an even number of alternating bits */
		for (int k = 2; k < 16; k++) cfo += disc_at(&w, t0 + ((float)k + 0.5f) * spb);
		cfo /= 14.0f;

		/* polarity: bc > 0 looks like FP sync with "1" = +f; try the one that gives a good R-CRC */
		bool ok = false;
		for (int tryi = 0; tryi < 2 && !ok; tryi++) {
			const bool inv = tryi == 1;
			if ((cfg->polarity > 0 && inv) || (cfg->polarity < 0 && !inv)) continue;
			slice(&w, t0, spb, cfo, DECT_S_BITS, DECT_A_BITS, inv, p->a);
			ok = dect_afield_crc_ok(p->a);
			p->inverted = inv;
		}
		if (!ok) {
			const bool inv = cfg->polarity < 0;
			slice(&w, t0, spb, cfo, DECT_S_BITS, DECT_A_BITS, inv, p->a);
			p->inverted = inv;
		}
		uint8_t sb[4];
		slice(&w, t0, spb, cfo, 0, DECT_S_BITS, p->inverted, sb);
		p->sync = ((uint32_t)sb[0] << 24) | ((uint32_t)sb[1] << 16) | ((uint32_t)sb[2] << 8) | sb[3];
		p->fp = popcount32(p->sync ^ DECT_SYNC_FP) <= popcount32(p->sync ^ DECT_SYNC_PP);
		p->a_crc_ok = ok;
		p->corr = fabsf(bc);
		p->cfo_hz = cfo * fd / 65536.0f;

		struct dect_ahdr h;
		dect_ahdr_parse(p->a, &h);
		unsigned bits = DECT_P00_BITS;
		const unsigned zb = cfg->z_field ? DECT_Z_BITS : 0;
		if (ok && h.ba != DECT_BA_NONE &&
		    t0 + (float)(DECT_P32_BITS + zb) * spb + 2.0f < (float)w.m) {
			slice(&w, t0, spb, cfo, DECT_P00_BITS, DECT_B_BITS + DECT_X_BITS + zb, p->inverted, p->b);
			p->has_b = true;
			bits = DECT_P32_BITS;
		}
		/* power over the packet */
		const uint32_t b0 = (uint32_t)t0 / POW_BLOCK, b1 = (uint32_t)(t0 + (float)bits * spb) / POW_BLOCK;
		float pw = 0;
		for (uint32_t b = b0; b <= b1; b++) pw += w.pow[b];
		pw /= (float)(b1 - b0 + 1);
		p->power_db = 10.0f * log10f(pw + 1e-9f);
		/* back to input samples: output 0 is input n_ofs; boxcar delay (L-1)/2, half a discriminator sample */
		{
			const float L = (float)lround(cfg->fs / 2e6);
			const float D = (float)w.decim;
			const float pos = t0 * D + (float)w.n_ofs - (L - 1.0f) / 2.0f - D / 2.0f;
			p->pos = pos > 0 ? (uint32_t)lroundf(pos) : 0;
		}

		if (ok || p->corr > 0.9f) {
			found++;
			n = (uint32_t)(t0 + (float)bits * spb);
		} else {
			n = best + (uint32_t)spb;
		}
	}
	return found;
}
