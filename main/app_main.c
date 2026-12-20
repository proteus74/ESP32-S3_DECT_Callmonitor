/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT handset (PP) test firmware for the ESP32-S3: the Wi-Fi radio as an SDR (esp_sdr), a console on the native
 * USB port. Derived from esp-dect's dect_scan (the base station side): scanner commands kept, the FP replaced by
 * a PP (pp_mac.c). Only 'pp' with 'reg' / 'locate' transmits. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "dect_auth.h"
#include "dect_phy.h"
#include "pp_mac.h"
#include "radio_tx.h"
#include "sdr_os.h"
#include "ui.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

#define FS_HZ      16e6
#define CAP_N      ESP_SDR_RX_SPAN_MAX
#define MAX_PKT    24
#define MAX_BASES  8
#define CFO_MAX_HZ 150e3f         /* DECT allows +-50 kHz at the FP; plus our crystal */
#define DEFAULT_EMC 0x1dec        /* made up manufacturer code of our IPEI; the serial number comes from the MAC */

extern int32_t esp_sdr_fofs_khz;  /* esp_sdr_priv.h: kHz on top of the whole-MHz tune */

static enum dect_band g_band = DECT_BAND_EU;
static int g_iq = 1;              /* +1 normal (carrier at -2 MHz; measured on the S3), -1 swapped, 0 try both */
/* RX gain index (max 63ish): 63 finds weak bases best (a 16 dB one in 9 of 30 spans, 60 in 2 of 20), but overloads
 * a meter from a FRITZ!Box; 50 gave its beacons 35-45 dB there. 'gain 63' for scans of far bases. */
static int g_gain = 50;
static int g_txgain = 12;         /* TX power step: a FRITZ!Box took ~80% of our access requests at 12, ~50% at 8 */
/* the receiver's work memory for a whole span (dect_rx_work_bytes(CAP_N), checked at start): static, since the heap
 * has no block this large once the system tasks are up */
#define WORK_BYTES ((CAP_N / 2 + 1) * 2 + 4 + (CAP_N / 2 / 16 + 2) * 4)
static uint32_t g_work_mem[(WORK_BYTES + 3) / 4];
static void *g_work = g_work_mem;
static struct dect_pkt g_pkt[MAX_PKT];

struct base {
	uint64_t rfpi;
	int carrier;
	int pkts;
	int last_sn;
	float pwr, cfo;
	int iq;
};
static struct base g_bases[MAX_BASES];
static int g_nbases;

/* ---------------------------------------------------------------- log queue (pp_mac.h) */
static StreamBufferHandle_t s_log;
static uint32_t s_log_drop;

void plog(const char *fmt, ...)
{
	char b[420];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(b, sizeof b - 1, fmt, ap);
	va_end(ap);
	if (n < 0) return;
	if (n > (int)sizeof b - 2) n = (int)sizeof b - 2;
	b[n++] = '\n';
	if (!s_log || xStreamBufferSpacesAvailable(s_log) < (size_t)n) {
		s_log_drop++;
		return;
	}
	xStreamBufferSend(s_log, b, (size_t)n, 0);
}

static void log_task(void *arg)
{
	(void)arg;
	static char b[256];
	uint32_t told = 0;
	for (;;) {
		const size_t n = xStreamBufferReceive(s_log, b, sizeof b, pdMS_TO_TICKS(50));
		if (n) sdr_console_write(b, n);
		else if (s_log_drop != told) {
			told = s_log_drop;
			P("(log: %lu lines dropped so far)\n", (unsigned long)told);
		}
	}
}

static void log_drain(void)
{
	for (int i = 0; i < 100 && !xStreamBufferIsEmpty(s_log); i++) vTaskDelay(pdMS_TO_TICKS(10));
	vTaskDelay(pdMS_TO_TICKS(60));
}

/* ---------------------------------------------------------------- console line reader */
static char s_line[128];
static size_t s_len;
static bool s_echo = true;

bool shell_poll(char *line, size_t cap)
{
	for (;;) {
		const int ch = sdr_console_getc();
		if (ch < 0) return false;
		if (ch == '\r' || ch == '\n') {
			if (!s_len) continue;
			s_line[s_len] = 0;
			snprintf(line, cap, "%s", s_line);
			s_len = 0;
			if (s_echo) P("\n");
			else plog("> %s", line);
			return true;
		}
		if (ch == 8 || ch == 127) {
			if (s_len) {
				s_len--;
				if (s_echo) P("\b \b");
			}
		} else if (ch >= 32 && s_len < sizeof s_line - 1) {
			s_line[s_len++] = (char)ch;
			if (s_echo) {
				const char e[2] = {(char)ch, 0};
				P("%s", e);
			}
		}
	}
}

/* ---------------------------------------------------------------- scanner (from dect_scan) */
static int tune_carrier(int c)
{
	const uint32_t khz = dect_carrier_khz(g_band, c);
	if (!khz) return -EINVAL;
	const int rc = esp_sdr_set_freq(rtx_set_carrier(khz));
	sdr_sleep_ms(2);
	return rc;
}

/* One gapless span (2.88 ms), each 2.4 ms later in the 10 ms frame than the last: five of them cover every slot
 * (spans taken as fast as they decode come at a nearly constant period and can keep missing a base's slot). */
static int span_stepped(struct esp_sdr_rx_span *span)
{
	static uint64_t next;
	const uint64_t us = 240, now = sdr_cycles64();
	if (now > next + 1000000 * us) next = now + 3000 * us;
	while ((int64_t)(next - sdr_cycles64()) < (int64_t)(2000 * us)) next += 10000 * us;
	while ((int64_t)(next - sdr_cycles64()) > (int64_t)(2500 * us)) vTaskDelay(1);
	while ((int64_t)(next - sdr_cycles64()) > (int64_t)(1000 * us)) {
	}
	const int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, CAP_N, next, 2000, NULL, NULL, span);
	next += 2400 * us;
	return rc;
}

/* Energy only, no decoding: per carrier the strongest 52 us (one eighth of a slot) against the quietest, over
 * spans that cover every slot. Shows whether anything transmits at all, and how strong. */
static void cmd_pscan(int rounds)
{
	enum { BLK = 832 };
	P("pscan: %d spans per carrier, gain %d; a base shows as a peak well above the floor\n", 5 * rounds, g_gain);
	for (int c = 0; c < dect_band_carriers(g_band); c++) {
		const int trc = tune_carrier(c);
		if (trc != 0 && trc != -ERANGE) continue;
		float mx = -99, mn = 99;
		int clip = 0, fails = 0;
		for (int k = 0; k < 5 * rounds; k++) {
			struct esp_sdr_rx_span span;
			if (span_stepped(&span) != 0) {
				fails++;
				continue;
			}
			double di = 0, dq = 0;
			for (unsigned s = 0; s < span.segs; s++)
				for (uint32_t j = 0; j < span.seg[s].count; j++) {
					di += esp_sdr_rx_i(span.seg[s].words[j]);
					dq += esp_sdr_rx_q(span.seg[s].words[j]);
				}
			const float dci = (float)(di / span.count), dcq = (float)(dq / span.count);
			float acc = 0;
			int nb = 0;
			for (unsigned s = 0; s < span.segs; s++)
				for (uint32_t j = 0; j < span.seg[s].count; j++) {
					const int ri = esp_sdr_rx_i(span.seg[s].words[j]), rq = esp_sdr_rx_q(span.seg[s].words[j]);
					const float a = (float)ri - dci, b = (float)rq - dcq;
					if (abs(ri) > 500 || abs(rq) > 500) clip++;
					acc += a * a + b * b;
					if (++nb == BLK) {
						const float db = 10.0f * log10f(acc / BLK + 1e-9f);
						if (db > mx) mx = db;
						if (db < mn) mn = db;
						acc = 0;
						nb = 0;
					}
				}
			vTaskDelay(1);
		}
		P("  c%d %4lu.%03lu MHz: floor %5.1f dB, peak %5.1f dB (+%4.1f)%s%s\n", c,
		  (unsigned long)(dect_carrier_khz(g_band, c) / 1000), (unsigned long)(dect_carrier_khz(g_band, c) % 1000),
		  (double)mn, (double)mx, (double)(mx - mn), clip ? "  CLIPPING" : "", fails ? "  (capture errors)" : "");
	}
}

/* What the bursts on a carrier are: for each one its place in the 10 ms frame, length, power, mean frequency and
 * frequency spread. A DECT burst is 368 us (or 83 us) long, every 10 ms at the same place, near -2000 kHz (the LO
 * sits 2 MHz above the carrier), spread about 250 kHz. Anything wideband or irregular is something else. */
static float frame_phase_us(uint64_t t0, uint32_t pos);

static void cmd_bursts(int c, int spans)
{
	enum { BLK = 32, FLOORBLK = 832, GAP = 8, MAXB = 8 };
	const int trc = tune_carrier(c);
	if (trc != 0 && trc != -ERANGE) {
		P("bursts: bad carrier\n");
		return;
	}
	P("bursts: carrier %d, %d spans, gain %d\n", c, spans, g_gain);
	for (int k = 0; k < spans; k++) {
		struct esp_sdr_rx_span span;
		if (span_stepped(&span) != 0) continue;
		double di = 0, dq = 0;
		for (unsigned s = 0; s < span.segs; s++)
			for (uint32_t j = 0; j < span.seg[s].count; j++) {
				di += esp_sdr_rx_i(span.seg[s].words[j]);
				dq += esp_sdr_rx_q(span.seg[s].words[j]);
			}
		const float dci = (float)(di / span.count), dcq = (float)(dq / span.count);
		float floorp = 1e30f, acc = 0;
		int nb = 0;
		for (unsigned s = 0; s < span.segs; s++)
			for (uint32_t j = 0; j < span.seg[s].count; j++) {
				const float a = (float)esp_sdr_rx_i(span.seg[s].words[j]) - dci,
					    b = (float)esp_sdr_rx_q(span.seg[s].words[j]) - dcq;
				acc += a * a + b * b;
				if (++nb == FLOORBLK) {
					if (acc / FLOORBLK < floorp) floorp = acc / FLOORBLK;
					acc = 0;
					nb = 0;
				}
			}
		const float thr = floorp * 10.0f; /* +10 dB */
		struct {
			uint32_t start, len;
			float pw, fmean, fstd;
		} bl[MAXB];
		int nbl = 0, quiet = 0;
		bool in = false;
		uint32_t idx = 0, bstart = 0, bn = 0;
		float pa = 0, pb = 0, bacc = 0, bpw = 0;
		double fs = 0, fss = 0;
		float blk_f[BLK];
		acc = 0;
		nb = 0;
		for (unsigned s = 0; s < span.segs; s++)
			for (uint32_t j = 0; j < span.seg[s].count; j++, idx++) {
				const float a = (float)esp_sdr_rx_i(span.seg[s].words[j]) - dci,
					    b = (float)esp_sdr_rx_q(span.seg[s].words[j]) - dcq;
				/* x[n] * conj(x[n-1]) -> phase step = instantaneous frequency */
				blk_f[nb] = atan2f(b * pa - a * pb, a * pa + b * pb);
				pa = a;
				pb = b;
				acc += a * a + b * b;
				if (++nb < BLK) continue;
				const bool hot = acc / BLK > thr;
				if (hot) {
					if (!in) {
						in = true;
						bstart = idx + 1 - BLK;
						bn = 0;
						bpw = 0;
						fs = fss = 0;
					}
					quiet = 0;
					for (int i = 0; i < BLK; i++) {
						fs += blk_f[i];
						fss += (double)blk_f[i] * blk_f[i];
					}
					bpw += acc;
					bn += BLK;
				} else if (in && ++quiet >= GAP) {
					in = false;
					if (nbl < MAXB) {
						const double m = fs / bn, v = fss / bn - m * m;
						bl[nbl].start = bstart;
						bl[nbl].len = idx + 1 - BLK * GAP - bstart;
						bl[nbl].pw = 10.0f * log10f(bpw / (float)bn);
						bl[nbl].fmean = (float)(m * FS_HZ / (2 * M_PI) / 1e3);
						bl[nbl].fstd = (float)(sqrt(v > 0 ? v : 0) * FS_HZ / (2 * M_PI) / 1e3);
						nbl++;
					}
				}
				(void)bacc;
				acc = 0;
				nb = 0;
			}
		if (in && nbl < MAXB) {
			const double m = fs / bn, v = fss / bn - m * m;
			bl[nbl].start = bstart;
			bl[nbl].len = idx - bstart;
			bl[nbl].pw = 10.0f * log10f(bpw / (float)bn);
			bl[nbl].fmean = (float)(m * FS_HZ / (2 * M_PI) / 1e3);
			bl[nbl].fstd = (float)(sqrt(v > 0 ? v : 0) * FS_HZ / (2 * M_PI) / 1e3);
			nbl++;
		}
		P("  span %2d: floor %5.1f dB, %d burst(s)\n", k, (double)(10.0f * log10f(floorp + 1e-9f)), nbl);
		for (int i = 0; i < nbl; i++)
			P("    at %7.1f us in frame, %6.1f us long%s, %5.1f dB, f %+7.0f kHz, spread %5.0f kHz\n",
			  (double)frame_phase_us(span.t0, bl[i].start), (double)bl[i].len / (FS_HZ / 1e6),
			  bl[i].start == 0 || bl[i].start + bl[i].len >= span.count - BLK ? " (cut)" : "", (double)bl[i].pw,
			  (double)bl[i].fmean, (double)bl[i].fstd);
		vTaskDelay(1);
	}
}

/* One gapless capture (2.88 ms) and its packets. *t0 = cycle count of the first sample. */
static int capture(int iq, int *n_out, uint64_t *t0, int *iq_used)
{
	struct esp_sdr_rx_span span;
	const int rc = span_stepped(&span);
	if (rc != 0) return rc;
	struct dect_seg segs[2 * ESP_SDR_RX_SPAN_BANKS - 1];
	for (unsigned i = 0; i < span.segs; i++) {
		segs[i].words = span.seg[i].words;
		segs[i].count = span.seg[i].count;
	}
	*t0 = span.t0;
	/* auto: carrier at -2 MHz first (normal I/Q), the mirror image if that gives no valid A-field */
	int n = 0;
	for (int t = 0; t < (iq ? 1 : 2); t++) {
		const int s = iq ? iq : (t == 0 ? 1 : -1);
		struct dect_rx_cfg cfg = {.fs = FS_HZ, .if_hz = -1e3 * RTX_LO_OFS_KHZ * s, .corr_min = 0.7f, .polarity = 0};
		n = dect_rx_process(&cfg, segs, (int)span.segs, g_work, g_pkt, MAX_PKT);
		*iq_used = s;
		/* a decode far off frequency is a neighbouring carrier or the mirror image, not this carrier */
		int ok = 0;
		for (int i = 0; i < n; i++) {
			if (fabsf(g_pkt[i].cfo_hz) > CFO_MAX_HZ) g_pkt[i].a_crc_ok = false;
			ok += g_pkt[i].a_crc_ok;
		}
		if (ok) break;
	}
	*n_out = n;
	return 0;
}

/* Frame phase of a packet, us modulo 10 ms. */
static float frame_phase_us(uint64_t t0, uint32_t pos)
{
	const double us = (double)t0 / (double)sdr_cycles_per_sec() * 1e6 + (double)pos / (FS_HZ / 1e6);
	return (float)fmod(us, DECT_FRAME_US);
}

static struct base *base_for(uint64_t rfpi, int c)
{
	for (int i = 0; i < g_nbases; i++)
		if (g_bases[i].carrier == c && g_bases[i].rfpi == rfpi) return &g_bases[i];
	if (g_nbases == MAX_BASES) return NULL;
	struct base *b = &g_bases[g_nbases++];
	memset(b, 0, sizeof(*b));
	b->rfpi = rfpi;
	b->carrier = c;
	b->last_sn = -1;
	return b;
}

static void cmd_scan(int caps)
{
	g_nbases = 0;
	P("scan: %s band, %d captures of %.2f ms per carrier, gain %d\n", g_band == DECT_BAND_US ? "US" : "EU", caps,
	  CAP_N / (FS_HZ / 1e3), g_gain);
	for (int c = 0; c < dect_band_carriers(g_band); c++) {
		const int rc = tune_carrier(c);
		int seen = 0, ok = 0;
		float pmax = -99;
		if (rc != 0 && rc != -ERANGE) {
			P("  c%d: tune failed %d\n", c, rc);
			continue;
		}
		for (int k = 0; k < caps; k++) {
			int n, iq;
			uint64_t t0;
			if (capture(g_iq, &n, &t0, &iq) != 0) continue;
			seen += n;
			for (int i = 0; i < n; i++) {
				const struct dect_pkt *p = &g_pkt[i];
				if (p->power_db > pmax) pmax = p->power_db;
				if (!p->a_crc_ok || !p->fp) continue;
				ok++;
				struct dect_ahdr h;
				dect_ahdr_parse(p->a, &h);
				/* group by RFPI once known: packets before the first Nt go to rfpi 0 */
				uint64_t id = 0;
				if (h.ta == DECT_TA_NT) id = dect_atail(p->a);
				struct base *b = NULL;
				if (id) {
					b = base_for(id, c);
					/* fold the anonymous one in */
					for (int j = 0; j < g_nbases; j++) {
						if (g_bases[j].carrier == c && g_bases[j].rfpi == 0 && b) {
							b->pkts += g_bases[j].pkts;
							g_bases[j] = g_bases[--g_nbases];
							b = base_for(id, c);
							break;
						}
					}
				} else {
					for (int j = 0; j < g_nbases && !b; j++)
						if (g_bases[j].carrier == c) b = &g_bases[j];
					if (!b) b = base_for(0, c);
				}
				if (!b) continue;
				b->pwr = (b->pwr * (float)b->pkts + p->power_db) / (float)(b->pkts + 1);
				b->cfo = (b->cfo * (float)b->pkts + p->cfo_hz) / (float)(b->pkts + 1);
				b->pkts++;
				b->iq = iq;
				struct dect_qt_ssi s;
				if (h.ta == DECT_TA_QT && dect_qt_ssi_parse(dect_atail(p->a), &s)) b->last_sn = s.sn;
			}
			vTaskDelay(1);
		}
		P("  c%d %4lu.%03lu MHz: %3d sync hits, %3d FP A-fields CRC ok%s\n", c,
		  (unsigned long)(dect_carrier_khz(g_band, c) / 1000), (unsigned long)(dect_carrier_khz(g_band, c) % 1000),
		  seen, ok, rc == -ERANGE ? " (PLL outside VCO window)" : "");
		if (seen && !ok) P("        strongest hit %.1f dB (no valid CRC)\n", pmax);
	}
	if (!g_nbases) {
		P("scan: no base station decoded. Try 'gain <n>' (0..63ish, -1 = AGC), 'band us', or 'raw <c>'.\n");
		return;
	}
	P("scan: %d base(s)\n", g_nbases);
	for (int i = 0; i < g_nbases; i++) {
		const struct base *b = &g_bases[i];
		const float f = (float)dect_carrier_khz(g_band, b->carrier) * 1e3f;
		P("  RFPI %010llx  carrier %d  slot %s%d  pkts %d  power %.1f dB  cfo %+.1f kHz (%+.2f ppm)  iq %s\n",
		  (unsigned long long)b->rfpi, b->carrier, b->last_sn < 0 ? "?" : "", b->last_sn < 0 ? 0 : b->last_sn,
		  b->pkts, b->pwr, b->cfo / 1e3f, b->cfo / f * 1e6f, b->iq > 0 ? "normal" : "swapped");
	}
}

static void cmd_listen(int c, int caps)
{
	char buf[160];
	const int rc = tune_carrier(c);
	if (rc != 0 && rc != -ERANGE) {
		P("listen: bad carrier\n");
		return;
	}
	P("listen: carrier %d, %d captures\n", c, caps);
	for (int k = 0; k < caps; k++) {
		int n, iq;
		uint64_t t0;
		if (capture(g_iq, &n, &t0, &iq) != 0) continue;
		for (int i = 0; i < n; i++) {
			const struct dect_pkt *p = &g_pkt[i];
			const float ph = frame_phase_us(t0, p->pos);
			dect_afield_describe(p->a, buf, sizeof(buf));
			P("  %s%s %7.1fus (slot~%2d) %5.1fdB cfo%+6.1fk corr %.2f %s %s\n", p->fp ? "FP" : "PP",
			  p->a_crc_ok ? "  " : " x", ph, (int)(ph / (DECT_FRAME_US / 24.0f)), p->power_db, p->cfo_hz / 1e3f,
			  p->corr, p->has_b ? "+B" : "  ", p->a_crc_ok ? buf : "(crc fail)");
		}
		vTaskDelay(1);
	}
}

/* Raw power profile of one capture: to see if anything is there at all. */
static void cmd_raw(int c)
{
	struct esp_sdr_rx_span span;
	const int rc = tune_carrier(c);
	if (rc != 0 && rc != -ERANGE) {
		P("raw: bad carrier\n");
		return;
	}
	if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, CAP_N, 0, 0, NULL, NULL, &span) != 0) {
		P("raw: capture failed\n");
		return;
	}
	P("raw: carrier %d, power per 120 us (dB re LSB^2):\n ", c);
	uint32_t idx = 0, acc_n = 0;
	double acc = 0, dc_i = 0, dc_q = 0;
	int peak = 0;
	for (unsigned s = 0; s < span.segs; s++) {
		for (uint32_t k = 0; k < span.seg[s].count; k++, idx++) {
			const int i = esp_sdr_rx_i(span.seg[s].words[k]), q = esp_sdr_rx_q(span.seg[s].words[k]);
			acc += (double)i * i + (double)q * q;
			dc_i += i;
			dc_q += q;
			if (abs(i) > peak) peak = abs(i);
			if (abs(q) > peak) peak = abs(q);
			if (++acc_n == 1920) {
				P(" %4.1f", 10 * log10(acc / acc_n + 1e-9));
				acc = 0;
				acc_n = 0;
			}
		}
	}
	P("\n  dc %.1f %.1f, peak |x| %d of 511\n", dc_i / idx, dc_q / idx, peak);
}

/* EN 300 175-7 annex K example: AC 9124, RS 0 */
static void cmd_authtest(void)
{
	uint8_t ac[4], k[16], ks[16], ks2[16], k2[16], res1[4], res2[4], res3[4], dck[8];
	const uint8_t rs[8] = {0}, rf[8] = {0xd0, 0x1f, 0xf9, 0xe2, 0x11, 0x68, 0x04, 0x21},
		      rp[8] = {0xa0, 0x3f, 0xf2, 0xc5, 0x23, 0xd0, 0x08, 0x42},
		      r3[8] = {0x9b, 0x11, 0x4f, 0x25, 0x54, 0x51, 0x88, 0x59};
	const uint32_t t0 = sdr_cycles32();
	dect_pin_to_ac("9124", ac);
	dect_auth_b1(ac, 4, k);
	dect_auth_a11(k, rs, ks);
	dect_auth_a12(ks, rf, NULL, res1);
	dect_auth_a21(k, rs, ks2);
	dect_auth_a22(ks2, rp, res2);
	const uint32_t dt = sdr_cycles32() - t0;
	dect_auth_b1(ks2, 16, k2);
	dect_auth_a11(k2, rs, ks);
	dect_auth_a12(ks, r3, dck, res3);
	const bool ok = !memcmp(res1, "\xf2\x8c\xf9\x11", 4) && !memcmp(res2, "\xee\xba\x4d\xb9", 4) &&
			!memcmp(res3, "\x96\x1b\x3a\x9f", 4) && !memcmp(dck, "\x85\x60\xdc\x32\x4e\xa4\x9f\x37", 8);
	P("authtest: DSAA annex K %s (4 DSAA runs in %lu us)\n", ok ? "OK" : "FAILED", (unsigned long)sdr_cycles_to_us(dt));
}

static void cmd_xtal(void)
{
	const struct base *best = NULL;
	for (int i = 0; i < g_nbases; i++)
		if (g_bases[i].pkts >= 5 && (!best || g_bases[i].pwr > best->pwr)) best = &g_bases[i];
	if (!best) {
		P("xtal: run 'scan' first (needs a base with 5+ packets)\n");
		return;
	}
	const float f = (float)dect_carrier_khz(g_band, best->carrier) * 1e3f;
	const int32_t was = esp_sdr_get_freq_corr_ppb();
	const int32_t ppb = was - (int32_t)lroundf(best->cfo * 1e9f / f);
	const int rc = esp_sdr_set_freq_corr_ppb(ppb);
	P("xtal: %ld -> %ld ppb (%d). Bases are only accurate to a few ppm themselves.\n", (long)was, (long)ppb, rc);
}

/* ---------------------------------------------------------------- handset identity and registration in flash */
/* NVS (namespace "dectpp") is only brought up around these accesses: its caches would take heap the receiver needs. */
static esp_err_t nvs_up(void)
{
	esp_err_t e = nvs_flash_init();
	if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		nvs_flash_erase();
		e = nvs_flash_init();
	}
	return e;
}

/* the DECT task and the display's task both store: one at a time (NVS is brought up and down around each access) */
static SemaphoreHandle_t s_nvs_lock;

static esp_err_t blob_put(const char *key, const void *v, size_t len)
{
	nvs_handle_t h = 0;
	xSemaphoreTake(s_nvs_lock, portMAX_DELAY);
	esp_err_t e = nvs_up();
	if (e == ESP_OK) e = nvs_open("dectpp", NVS_READWRITE, &h);
	if (e == ESP_OK) e = len ? nvs_set_blob(h, key, v, len) : nvs_erase_key(h, key);
	if (e == ESP_OK) e = nvs_commit(h);
	if (h) nvs_close(h);
	nvs_flash_deinit();
	xSemaphoreGive(s_nvs_lock);
	return e;
}

static bool blob_get(const char *key, void *v, size_t len)
{
	nvs_handle_t h = 0;
	size_t l = len;
	xSemaphoreTake(s_nvs_lock, portMAX_DELAY);
	const bool ok = nvs_up() == ESP_OK && nvs_open("dectpp", NVS_READONLY, &h) == ESP_OK &&
			nvs_get_blob(h, key, v, &l) == ESP_OK && l == len;
	if (h) nvs_close(h);
	nvs_flash_deinit();
	xSemaphoreGive(s_nvs_lock);
	return ok;
}

static bool ui_put(const char *key, const void *v, size_t len)
{
	return blob_put(key, v, len) == ESP_OK;
}

static const struct ui_store s_ui_store = {.get = blob_get, .put = ui_put};

static void reg_save(const struct pp_reg *r)
{
	const esp_err_t e = blob_put("reg", r, sizeof *r);
	plog("keys: %s", e == ESP_OK ? "registration saved to flash" : esp_err_to_name(e));
}

/* IPUI type N: PUT 0000, EMC 16 bits, PSN 20 bits */
static void ipui_get(uint8_t ipui[5])
{
	if (blob_get("ipui", ipui, 5)) return;
	uint8_t mac[6] = {0};
	esp_efuse_mac_get_default(mac);
	const uint32_t psn = ((uint32_t)mac[3] << 16 | (uint32_t)mac[4] << 8 | mac[5]) & 0xfffffu;
	ipui[0] = (DEFAULT_EMC >> 12) & 0x0f;
	ipui[1] = (DEFAULT_EMC >> 4) & 0xff;
	ipui[2] = (uint8_t)((DEFAULT_EMC & 0x0f) << 4 | psn >> 16);
	ipui[3] = (uint8_t)(psn >> 8);
	ipui[4] = (uint8_t)psn;
}

static void hexline(const char *label, const uint8_t *v, size_t n)
{
	P("%s", label);
	for (size_t i = 0; i < n; i++) P("%02x", v[i]);
}

static void cmd_keys(void)
{
	uint8_t ipui[5];
	struct pp_reg r;
	ipui_get(ipui);
	hexline("keys: our IPUI ", ipui, 5);
	P(" (IPEI: EMC %04x, PSN %05lx)\n", (unsigned)(ipui[0] << 12 | ipui[1] << 4 | ipui[2] >> 4),
	  (unsigned long)((uint32_t)(ipui[2] & 15) << 16 | (uint32_t)ipui[3] << 8 | ipui[4]));
	if (!blob_get("reg", &r, sizeof r) || !r.valid) {
		P("keys: no registration stored\n");
		return;
	}
	P("keys: registered to RFPI %010llx", (unsigned long long)r.rfpi);
	hexline(", PARK ", r.park, r.park_len);
	hexline(", TPUI ", r.tpui, r.tpui_len);
	if (r.have_uak) hexline(", UAK ", r.uak, 16);
	P("\n");
}

/* pp [rfpi|auto] [txgain]: handset mode until 'stop' */
static void cmd_pp(char **w, int n)
{
	static struct pp_cfg c;
	memset(&c, 0, sizeof c);
	c.band = g_band;
	c.iq = g_iq ? g_iq : 1;
	c.tx_gain = n > 2 ? atoi(w[2]) : g_txgain;
	c.save = reg_save;
	ipui_get(c.ipui);
	if (!blob_get("reg", &c.reg, sizeof c.reg)) memset(&c.reg, 0, sizeof c.reg);
	if (n > 1 && strcmp(w[1], "auto")) c.rfpi = strtoull(w[1], NULL, 16);
	else if (c.reg.valid) c.rfpi = c.reg.rfpi; /* the base we are registered to */
	if (n > 1 && !strcmp(w[1], "auto")) c.rfpi = 0;
	c.locate_at_start = c.reg.valid; /* as a handset does at power-on; the base answers with its time */
	c.reg_auto = !c.reg.valid; /* not registered: register once a base opens its window */
	P("pp: handset mode, base %s; 'stop' ends it, 'reg [pin]' registers (TRANSMITS), '?' lists commands\n",
	  c.rfpi ? "by RFPI" : "= the strongest one");
	s_echo = false;
	const int rc = pp_run(&c, g_work, dect_rx_work_bytes(CAP_N));
	log_drain();
	s_echo = true;
	if (rc) P("pp: failed %d\n", rc);
}

static void run(char *line)
{
	char *w[10], *save = NULL;
	int n = 0;
	for (char *t = strtok_r(line, " \t\r\n", &save); t && n < 10; t = strtok_r(NULL, " \t\r\n", &save)) w[n++] = t;
	if (!n) return;
	if (!strcmp(w[0], "scan")) cmd_scan(n > 1 ? atoi(w[1]) : 20);
	else if (!strcmp(w[0], "listen") && n >= 2) cmd_listen(atoi(w[1]), n > 2 ? atoi(w[2]) : 20);
	else if (!strcmp(w[0], "raw") && n == 2) cmd_raw(atoi(w[1]));
	else if (!strcmp(w[0], "pscan")) cmd_pscan(n > 1 ? atoi(w[1]) : 2);
	else if (!strcmp(w[0], "bursts") && n >= 2) cmd_bursts(atoi(w[1]), n > 2 ? atoi(w[2]) : 10);
	else if (!strcmp(w[0], "xtal")) cmd_xtal();
	else if (!strcmp(w[0], "authtest")) cmd_authtest();
	else if (!strcmp(w[0], "keys")) cmd_keys();
	else if (!strcmp(w[0], "pp")) cmd_pp(w, n);
	else if (!strcmp(w[0], "forget")) P("forget: %s\n", esp_err_to_name(blob_put("reg", NULL, 0)));
	else if (!strcmp(w[0], "ipei") && n == 2 && strlen(w[1]) == 10) {
		uint8_t v[5];
		const uint64_t x = strtoull(w[1], NULL, 16);
		for (int i = 0; i < 5; i++) v[i] = (uint8_t)(x >> (8 * (4 - i)));
		v[0] &= 0x0f;
		P("ipei: %s\n", esp_err_to_name(blob_put("ipui", v, 5)));
	} else if (!strcmp(w[0], "band") && n == 2) {
		g_band = !strcmp(w[1], "us") ? DECT_BAND_US : DECT_BAND_EU;
		P("band %s, %d carriers\n", g_band == DECT_BAND_US ? "US (DECT 6.0)" : "EU", dect_band_carriers(g_band));
	} else if (!strcmp(w[0], "gain") && n == 2) {
		g_gain = atoi(w[1]);
		P("gain %d: %d\n", g_gain, esp_sdr_rx_set_gain(g_gain));
	} else if (!strcmp(w[0], "txgain") && n == 2) {
		g_txgain = atoi(w[1]);
		P("txgain %d\n", g_txgain);
	} else if (!strcmp(w[0], "ppb") && n == 2) P("ppb: %d\n", esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "iq") && n == 2) {
		g_iq = !strcmp(w[1], "normal") ? 1 : !strcmp(w[1], "swapped") ? -1 : 0;
		P("iq %d\n", g_iq);
	} else if (!strcmp(w[0], "reset")) esp_restart();
	else
		P("commands: scan [captures] | pscan [rounds] | listen <carrier> [captures] | raw <carrier> | xtal | authtest |\n"
		  "          pp [rfpi|auto] [txgain]  (handset mode; inside: reg [pin] | locate | stat | stop ...) |\n"
		  "          keys | forget | ipei <10 hex digits> | band eu|us | gain <n|-1> | txgain <0-17> | ppb <n> |\n"
		  "          iq auto|normal|swapped | reset\n");
}

static void shell(void)
{
	static char line[128];
	P("dect> ");
	sdr_console_sync();
	for (;;) {
		if (!shell_poll(line, sizeof line)) {
			sdr_console_sync();
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		run(line);
		P("dect> ");
		sdr_console_sync();
	}
}

static void main_task(void *arg)
{
	(void)arg;
	P("\nESP32-S3 DECT Callmonitor (dect_pp, DECT handset firmware)\n");
	int rc = dect_rx_work_bytes(CAP_N) <= sizeof g_work_mem ? 0 : -ENOMEM;
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(g_gain);
	/* the display after the radio's memory: the receiver needs one large block */
	ui_start(&s_ui_store);
	if (rc != 0) {
		P("dect_pp: start failed (%d), free heap %u, largest block %u\n", rc, (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
		ui_link(false); /* the display: link symbol red, "No connection" */
	} else {
		P("dect_pp: ready. 'scan' lists the bases in range, 'pp' starts the handset, 'help' for commands.\n");
		/* be the handset right away, so calls show without a command; not registered yet: register as soon as a base
		 * opens its registration window */
		struct pp_reg r;
		const bool reg = blob_get("reg", &r, sizeof r) && r.valid;
		if (reg)
			P("dect_pp: registered to RFPI %010llx: handset mode starts ('stop' leaves it)\n", (unsigned long long)r.rfpi);
		else
			P("dect_pp: not registered: handset mode starts and registers (PIN 0000) once a base opens registration "
			  "('stop' leaves it)\n");
		char cmd[] = "pp";
		run(cmd);
	}
	shell();
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	s_log = xStreamBufferCreate(16384, 1);
	s_nvs_lock = xSemaphoreCreateMutex();
	xTaskCreatePinnedToCore(log_task, "log", 4096, NULL, 2, NULL, 0);
	/* core 1, like NoModem: the capture locks interrupts for ~3 ms */
	xTaskCreatePinnedToCore(main_task, "dect", 16384, NULL, 5, NULL, 1);
}
