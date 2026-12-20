/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT physical layer (EN 300 175-2/-3): GFSK modem, packet finder, R-CRC and A-field helpers.
 * Plain C99, no ESP-IDF dependency: builds on the PC (host/) and on the ESP32-S3. */
#ifndef DECT_PHY_H_
#define DECT_PHY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DECT_BITRATE      1152000.0
#define DECT_FRAME_US     10000
#define DECT_SLOTS        24
#define DECT_SLOT_BITS    480           /* full slot, incl. guard space */
#define DECT_DEVIATION_HZ 288000.0      /* nominal peak deviation */

/* S-field (preamble + sync word), sent MSB first. PP sync is the bitwise inverse of FP sync. */
#define DECT_SYNC_FP 0xAAAAE98Au
#define DECT_SYNC_PP 0x55551675u

#define DECT_S_BITS 32
#define DECT_A_BITS 64
#define DECT_B_BITS 320                 /* B-field of a P32 (basic) packet, incl. nothing else */
#define DECT_X_BITS 4
#define DECT_P00_BITS (DECT_S_BITS + DECT_A_BITS)                            /* 96 */
#define DECT_Z_BITS 4    /* optional repeat of the X-field (sliding collision detection) */
#define DECT_P32_BITS (DECT_S_BITS + DECT_A_BITS + DECT_B_BITS + DECT_X_BITS) /* 420 */

/* ---------------------------------------------------------------- channel plans */
enum dect_band { DECT_BAND_EU = 0, DECT_BAND_US = 1 };
/* Number of carriers in a band (EU 10, US DECT 6.0 5). */
int dect_band_carriers(enum dect_band band);
/* Carrier centre in kHz (EU c=0..9: 1897344 - c*1728; US: 1928448 - c*1728). 0 if out of range. */
uint32_t dect_carrier_khz(enum dect_band band, int c);

/* ---------------------------------------------------------------- CRC */
/* A-field R-CRC: g = x^16+x^10+x^8+x^7+x^3+1, MSB first, init 0, final bit inverted. Over the 6 bytes. */
uint16_t dect_rcrc(const uint8_t a[6]);
/* Fill bytes 6..7 of an A-field with its R-CRC. */
void dect_afield_seal(uint8_t a[8]);
bool dect_afield_crc_ok(const uint8_t a[8]);

/* ---------------------------------------------------------------- A-field (EN 300 175-3 7.1, 7.2) */
enum dect_ta {
	DECT_TA_CT0 = 0, DECT_TA_CT1 = 1, DECT_TA_NT_CL = 2, DECT_TA_NT = 3,
	DECT_TA_QT = 4, DECT_TA_ESC = 5, DECT_TA_MT = 6, DECT_TA_PT = 7,
};
/* BA field: B-field content. 7 = no B-field (short packet / beacon only). */
enum dect_ba {
	DECT_BA_U_IN = 0, DECT_BA_U_IN_NORM = 0, DECT_BA_NONE = 7,
};

struct dect_ahdr {
	uint8_t ta, q1, ba, q2;
};
void dect_ahdr_parse(const uint8_t a[8], struct dect_ahdr *h);
uint8_t dect_ahdr_build(const struct dect_ahdr *h);
/* 40-bit tail as an integer (a8..a47). */
uint64_t dect_atail(const uint8_t a[8]);
void dect_atail_set(uint8_t a[8], uint64_t tail);

/* Human-readable one-line description of an A-field into buf. */
int dect_afield_describe(const uint8_t a[8], char *buf, size_t len);

/* Qt static system info (Qh 0 or 1): fields of interest. */
struct dect_qt_ssi {
	uint8_t nr, sn, sp, esc, txs, mc, cn, pscn;
	uint16_t rfcars;
};
bool dect_qt_ssi_parse(uint64_t tail, struct dect_qt_ssi *s);
uint64_t dect_qt_ssi_build(const struct dect_qt_ssi *s);
/* Qh 3: fixed part capabilities (20 bits, a12-a31) and higher layer capabilities (16 bits, a32-a47). */
uint64_t dect_qt_fpcaps_build(uint32_t fpc20, uint16_t hlc16);
/* Qh 6: multiframe number (24 bits). */
uint64_t dect_qt_mfn_build(uint32_t mfn24);
/* Higher layer capability bits (a32 = 0x8000 ... a47 = 0x0001), EN 300 175-5 annex F. */
#define DECT_HLC_ADPCM        0x8000u
#define DECT_HLC_GAP          0x4000u
#define DECT_HLC_AUTH         0x0800u   /* standard authentication required */
#define DECT_HLC_CIPHER       0x0400u
#define DECT_HLC_LOCREG       0x0200u
#define DECT_HLC_CISS         0x0040u  /* call-independent supplementary services available */
#define DECT_HLC_ACCESS_RIGHTS 0x0008u  /* access rights requests supported: registration open */
/* Header + tail + R-CRC in one go. */
void dect_afield_make(uint8_t a[8], uint8_t ta, uint8_t ba, uint64_t tail);

/* ---------------------------------------------------------------- bit helpers */
/* Bits are stored MSB first in bytes: bit k is (buf[k/8] >> (7 - k%8)) & 1. */
static inline int dect_bit(const uint8_t *buf, unsigned k) { return (buf[k >> 3] >> (7 - (k & 7))) & 1; }
static inline void dect_bit_set(uint8_t *buf, unsigned k, int v)
{
	if (v) buf[k >> 3] |= (uint8_t)(0x80u >> (k & 7));
	else buf[k >> 3] &= (uint8_t)~(0x80u >> (k & 7));
}

/* Build an FP packet bitstream: S-field (FP sync) + A-field [+ B-field + X]. b may be NULL for P00.
 * With b41 a P32 with the Z-field (424 bits). out must hold DECT_P32_BITS/8+1 bytes. Returns the bit count. */
unsigned dect_packet_build(uint8_t *out, bool fp, const uint8_t a[8], const uint8_t *b40);

/* ---------------------------------------------------------------- GFSK modulator */
/* Modulate nbits bits (MSB first) at fs Hz into interleaved float I/Q (2 floats per sample), BT = 0.5, deviation
 * dev_hz, plus a constant frequency shift f_shift_hz (IF placement). A "1" is a positive frequency deviation.
 * Returns the number of samples written (<= max_samples): the packet plus one bit of tail. */
size_t dect_gfsk_mod(const uint8_t *bits, unsigned nbits, double fs, double dev_hz, double f_shift_hz,
		     float *iq, size_t max_samples);

/* Fast table-driven modulator (single precision, for the MCU): int16 interleaved I/Q, amplitude amp, raised-cosine
 * power ramp of ramp samples at both ends. Returns the sample count. */
size_t dect_gfsk_mod_i16(const uint8_t *bits, unsigned nbits, float fs, float dev_hz, float f_shift_hz, float amp,
			 unsigned ramp, int16_t *iq, size_t max_samples);

/* ---------------------------------------------------------------- B-field (full slot, 2-level) */
/* X-CRC over the (scrambled) B-field + X-field, 324 bits in b[41]: test bits b48+64k.. (16 each), then the X bits;
 * poly x^4+1, i.e. the XOR of all 21 nibbles of test bits must be 0. */
uint8_t dect_xcrc(const uint8_t *b41);          /* the 4 X bits for b0..b319 */
bool dect_xcrc_ok(const uint8_t *b41);
void dect_xcrc_set(uint8_t *b41);               /* write the X bits */
/* XOR the 320 B bits with scrambling sequence f = frame % 8 (EN 300 175-3 6.2.4, annex E). */
void dect_scramble(uint8_t *b41, unsigned frame);
bool dect_scramble_selftest(void); /* true if the generator reproduces annex E */
/* Build a full B-field: 40 bytes of data (NULL: all ones), scrambled for frame, with X-CRC. */
void dect_bfield_make(uint8_t *b41, const uint8_t *data40, unsigned frame);

/* Integer version writing packed 10-bit DAC words (I bits 9:0, Q bits 19:10: the esp_sdr TX format) directly. */
size_t dect_gfsk_mod_packed(const uint8_t *bits, unsigned nbits, float fs, float dev_hz, float f_shift_hz, float amp,
			    unsigned ramp, uint32_t *out, size_t max_samples);

/* ---------------------------------------------------------------- receiver */
/* Raw capture segments, in time order: 16 MS/s esp_sdr receive words (I bits 19:10, Q bits 9:0, signed 10 bit). */
struct dect_seg {
	const uint32_t *words;
	uint32_t count;
};

struct dect_pkt {
	uint32_t pos;           /* start of the first S-field bit, in input (16 MS/s) samples */
	uint32_t sync;          /* the 32 S-field bits as sliced (after polarity) */
	bool fp;                /* sync word was the FP one */
	bool inverted;          /* the spectrum was inverted (decoded with flipped bits) */
	bool a_crc_ok;
	bool has_b;
	uint8_t a[8];
	uint8_t b[41];          /* B-field (320 bits) + X-field (4 bits) [+ Z-field (4 bits)], raw (scrambled) */
	float cfo_hz;           /* carrier offset vs the expected IF, from the preamble */
	float power_db;         /* mean |x|^2 over the packet, dB re 1 ADC LSB^2 */
	float corr;             /* normalised sync correlation, 0..1 */
};

struct dect_rx_cfg {
	double fs;              /* input sample rate, Hz (16e6) */
	double if_hz;           /* where the DECT carrier sits in the capture (e.g. -2e6 when the LO is 2 MHz high) */
	float corr_min;         /* sync correlation threshold, e.g. 0.7 */
	int polarity;           /* 0: try both, +1 normal only, -1 inverted only */
	uint32_t search_lo;     /* if search_hi > 0: only look for a packet start in [search_lo, search_hi) */
	uint32_t search_hi;     /*   (input samples), e.g. around a known slot boundary */
	bool z_field;           /* also slice the 4 bits after the X-field into b[40] (low nibble) */
	int decim;              /* discriminator rate fs/decim: 0 or 2 (default), or 4 (faster, for strong signals;
	                         * only with fs = 16 MS/s and if_hz = +-2 MHz, else 2 is used) */
};

/* Work memory needed for n input samples (bytes). */
size_t dect_rx_work_bytes(uint32_t n);
/* profiling: if set, dect_rx_prof[] gets the clock at start, before/after the front end, after the S-field setup */
extern uint32_t (*dect_rx_clock)(void);
extern uint32_t dect_rx_prof[4];

/* Find and decode DECT packets in a capture. work must hold dect_rx_work_bytes(total) bytes, 4-byte aligned.
 * Returns the number of packets written to out (<= max_out). */
int dect_rx_process(const struct dect_rx_cfg *cfg, const struct dect_seg *segs, int nsegs, void *work,
		    struct dect_pkt *out, int max_out);

/* Convenience: pack a float I/Q pair into an esp_sdr receive word (for tests). */
static inline uint32_t dect_rx_word(int i, int q)
{
	return (((uint32_t)i & 0x3ffu) << 10) | ((uint32_t)q & 0x3ffu);
}

#ifdef __cplusplus
}
#endif
#endif
