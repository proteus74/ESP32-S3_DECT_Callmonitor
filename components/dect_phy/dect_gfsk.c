/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT GFSK modulator (BT = 0.5, h ~ 0.5): used by the transmitter and by the host tests. */
#include <math.h>
#include <stdlib.h>

#include "dect_phy.h"

#define GFSK_BT 0.5
#define PI_D 3.14159265358979323846

/* Frequency pulse: a one-bit rectangle through the Gaussian filter, as a function of t in bit periods
 * (centred on the bit). Sums to 1 over a run of ones. */
static double gfsk_pulse(double t)
{
	const double k = PI_D * GFSK_BT * sqrt(2.0 / log(2.0));
	return 0.5 * (erf(k * (t + 0.5)) - erf(k * (t - 0.5)));
}

size_t dect_gfsk_mod(const uint8_t *bits, unsigned nbits, double fs, double dev_hz, double f_shift_hz,
		     float *iq, size_t max_samples)
{
	const double sps = fs / DECT_BITRATE;
	size_t n = (size_t)ceil((nbits + 1) * sps);
	double phase = 0.0;

	if (n > max_samples) n = max_samples;
	for (size_t i = 0; i < n; i++) {
		const double tb = (double)i / sps;  /* time in bits; bit k centred on k + 0.5 */
		const int kc = (int)floor(tb);
		double f = 0.0;
		for (int k = kc - 2; k <= kc + 2; k++) {
			if (k < 0 || k >= (int)nbits) continue;
			const double a = dect_bit(bits, (unsigned)k) ? 1.0 : -1.0;
			f += a * gfsk_pulse(tb - (k + 0.5));
		}
		/* Outside the packet the NRZ is 0: the carrier sits at f_shift (ramps are the caller's business). */
		f = f * dev_hz + f_shift_hz;
		iq[2 * i] = (float)cos(phase);
		iq[2 * i + 1] = (float)sin(phase);
		phase += 2.0 * PI_D * f / fs;
		if (phase > PI_D) phase -= 2.0 * PI_D;
		if (phase < -PI_D) phase += 2.0 * PI_D;
	}
	return n;
}

/* ---------------------------------------------------------------- fast modulator */
#define PT_OS 32                       /* table points per bit */
#define PT_SPAN 5                      /* -2.5 .. +2.5 bits */
static float pt[PT_SPAN * PT_OS + 2];
static int pt_ready;

static void pt_init(void)
{
	for (int i = 0; i <= PT_SPAN * PT_OS + 1; i++) pt[i] = (float)gfsk_pulse((double)i / PT_OS - PT_SPAN / 2.0);
	pt_ready = 1;
}

static inline float pt_at(float x)  /* x in bits from the bit centre */
{
	float u = (x + PT_SPAN / 2.0f) * PT_OS;
	if (u <= 0.0f || u >= (float)(PT_SPAN * PT_OS)) return 0.0f;
	const int i = (int)u;
	const float f = u - (float)i;
	return pt[i] + (pt[i + 1] - pt[i]) * f;
}

#define SIN_BITS 10
static float sin_tab[(1 << SIN_BITS) + 1];

static void sin_init(void)
{
	for (int i = 0; i <= (1 << SIN_BITS); i++) sin_tab[i] = (float)sin(2.0 * PI_D * i / (1 << SIN_BITS));
}

/* Phase as uint32 (2^32 = one turn); quarter-turn offset for cos. */
static inline float tsin(uint32_t ph) { return sin_tab[ph >> (32 - SIN_BITS)]; }

#define FT_OS 64                         /* sub-bit steps */
/* frequency (units of dev) for bits k-2..k+2 = pattern, at sub-bit step j of bit k */
static double ft_val(int pat, int j)
{
	const double u = (j + 0.5) / FT_OS;  /* position inside bit k, 0..1 */
	double f = 0;
	for (int d = -2; d <= 2; d++) {
		const int bit = (pat >> (2 - d)) & 1;   /* MSB = bit k-2 */
		f += (bit ? 1.0 : -1.0) * gfsk_pulse(u - 0.5 - d);
	}
	return f;
}

/* table for the float modulator, on the heap (8 KB the ESP only needs on the host) */
static float (*ftab)[FT_OS];

static bool ft_init(void)
{
	if (ftab) return true;
	ftab = malloc(32 * sizeof(*ftab));
	if (!ftab) return false;
	for (int pat = 0; pat < 32; pat++)
		for (int j = 0; j < FT_OS; j++) ftab[pat][j] = (float)ft_val(pat, j);
	return true;
}

size_t dect_gfsk_mod_i16(const uint8_t *bits, unsigned nbits, float fs, float dev_hz, float f_shift_hz, float amp,
			 unsigned ramp, int16_t *iq, size_t max_samples)
{
	if (!pt_ready) {
		pt_init();
		sin_init();
	}
	if (!ft_init()) return 0;
	const float sps = fs / (float)DECT_BITRATE;
	size_t n = (size_t)((float)(nbits + 1) * sps) + 1;
	const float k_dev = dev_hz / fs * 4294967296.0f;
	const int32_t k_sh = (int32_t)lrint((double)f_shift_hz / (double)fs * 4294967296.0);
	/* sub-bit position as a 32.32 fixed-point bit counter */
	const uint64_t step = (uint64_t)((double)DECT_BITRATE / (double)fs * 4294967296.0);
	uint64_t pos = 0;
	uint32_t phase = 0;
	int kprev = -1;
	unsigned pat = 0;
	/* NRZ outside the packet is 0: use a pattern table only inside, edges by the slow path */
	if (n > max_samples) n = max_samples;
	for (size_t i = 0; i < n; i++, pos += step) {
		const int kc = (int)(pos >> 32);
		float f;
		if (kc >= 2 && kc + 2 < (int)nbits) {
			if (kc != kprev) {
				pat = 0;
				for (int d = -2; d <= 2; d++) pat = (pat << 1) | (unsigned)dect_bit(bits, (unsigned)(kc + d));
				kprev = kc;
			}
			f = ftab[pat][(uint32_t)pos >> (32 - 6)];
		} else {
			const float tb = (float)((double)pos / 4294967296.0);
			f = 0.0f;
			for (int k = kc - 2; k <= kc + 2; k++) {
				if (k < 0 || k >= (int)nbits) continue;
				const float p = pt_at(tb - ((float)k + 0.5f));
				f += dect_bit(bits, (unsigned)k) ? p : -p;
			}
		}
		float env = amp;
		if (ramp) {
			if (i < ramp) env *= 0.5f - 0.5f * tsin(((uint32_t)((float)i / (float)ramp * 1073741824.0f)) + 0x40000000u);
			else if (n - 1 - i < ramp)
				env *= 0.5f - 0.5f * tsin(((uint32_t)((float)(n - 1 - i) / (float)ramp * 1073741824.0f)) + 0x40000000u);
		}
		const float c = env * tsin(phase + 0x40000000u), sn = env * tsin(phase);
		iq[2 * i] = (int16_t)(c >= 0 ? c + 0.5f : c - 0.5f);
		iq[2 * i + 1] = (int16_t)(sn >= 0 ? sn + 0.5f : sn - 0.5f);
		phase += (uint32_t)(int32_t)(f * k_dev) + (uint32_t)k_sh;
	}
	return n;
}

/* ---------------------------------------------------------------- integer modulator, packed DAC words */
static int32_t fint[32][FT_OS];          /* phase step per sample for (pattern, sub-bit), for the last (fs, dev) */
static float fint_fs, fint_dev, fint_sh;
static uint32_t cs_pack[1 << SIN_BITS];   /* packed (amp cos, amp sin) DAC word for the last amp */
static float cs_amp;

static inline uint32_t pack_iq(int i_, int q_)
{
	return ((uint32_t)i_ & 0x3ffu) | (((uint32_t)q_ & 0x3ffu) << 10);
}

size_t dect_gfsk_mod_packed(const uint8_t *bits, unsigned nbits, float fs, float dev_hz, float f_shift_hz, float amp,
			    unsigned ramp, uint32_t *out, size_t max_samples)
{
	if (!pt_ready) {
		pt_init();
		sin_init();
	}
	const int32_t k_sh = (int32_t)lrint((double)f_shift_hz / (double)fs * 4294967296.0);
	if (fint_fs != fs || fint_dev != dev_hz || fint_sh != f_shift_hz || cs_amp != amp) {
		/* phase step per sample, with the constant IF shift folded in */
		const double k = (double)dev_hz / fs * 4294967296.0;
		for (int p = 0; p < 32; p++)
			for (int j = 0; j < FT_OS; j++) fint[p][j] = (int32_t)((uint32_t)lrint((float)ft_val(p, j) * k) + (uint32_t)k_sh);
		for (int i = 0; i < (1 << SIN_BITS); i++)
			cs_pack[i] = pack_iq((int)lrintf(amp * sin_tab[(i + (1 << (SIN_BITS - 2))) & ((1 << SIN_BITS) - 1)]),
					     (int)lrintf(amp * sin_tab[i]));
		fint_fs = fs;
		fint_dev = dev_hz;
		fint_sh = f_shift_hz;
		cs_amp = amp;
	}
	const size_t n0 = (size_t)((float)(nbits + 1) * fs / (float)DECT_BITRATE) + 1;
	const size_t n = n0 > max_samples ? max_samples : n0;
	const uint64_t step = (uint64_t)((double)DECT_BITRATE / (double)fs * 4294967296.0);
	const uint32_t fstep = (uint32_t)step; /* bit rate / fs < 1: the whole step is fractional */
	uint32_t phase = 0, frac = 0;
	unsigned pat = 0;
	/* pattern of bits k-2..k+2 for k = 0; missing bits outside the packet alternate (the ramp hides them) */
	for (int d = -2; d <= 2; d++) {
		const int kk = d;
		pat = (pat << 1) | (unsigned)(kk >= 0 && kk < (int)nbits ? (unsigned)dect_bit(bits, (unsigned)kk) : (unsigned)(kk & 1));
	}
	size_t i = 0;
	for (int kc = 0; i < n; kc++) {
		const int32_t *row = fint[pat & 31];
		/* samples while frac stays inside bit kc */
		for (; i < n; i++) {
			out[i] = cs_pack[phase >> (32 - SIN_BITS)];
			phase += (uint32_t)row[frac >> (32 - 6)];
			const uint32_t nf = frac + fstep;
			const int wrap = nf < frac;
			frac = nf;
			if (wrap) {
				i++;
				break;
			}
		}
		const int kn = kc + 3;
		pat = (pat << 1) | (unsigned)(kn < (int)nbits ? (unsigned)dect_bit(bits, (unsigned)kn) : (unsigned)(kn & 1));
	}
	/* ramps */
	const unsigned r = ramp < n / 2 ? ramp : (unsigned)(n / 2);
	for (unsigned j = 0; j < r; j++) {
		const float e = 0.5f - 0.5f * sin_tab[(((uint32_t)((float)j / (float)ramp * 1073741824.0f)) + 0x40000000u) >>
						      (32 - SIN_BITS)];
		for (int side = 0; side < 2; side++) {
			uint32_t *w = &out[side ? n - 1 - j : j];
			const int i_ = (int)((int32_t)(*w << 22) >> 22), q_ = (int)((int32_t)(*w << 12) >> 22);
			*w = pack_iq((int)((float)i_ * e), (int)((float)q_ * e));
		}
	}
	return n;
}
