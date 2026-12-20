/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A minimal DECT PP (handset) MAC, the counterpart of esp-dect's fp_mac.c.
 *
 * search:  sweep the carriers with gapless spans, find the base's dummy bearer (Nt with its RFPI).
 * track:   one short capture per frame at the beacon slot; a PI loop follows the base's frame timing. Qt gives the
 *          slot number, the frame number (Qt is sent in frame 8), the base's receiver scan carrier (PSCN) and its
 *          capabilities ("access rights requests supported" = registration open).
 * setup:   access_request (Mt, "first PP transmission") in PP slot k + 12 on the beacon's carrier, in a frame in
 *          which the base's receiver scans that carrier; the base answers with bearer_confirm in slot k of the next
 *          frame. Staying on the beacon's carrier means the radio never has to change carrier.
 * bearer:  every frame RX the base's slot k, TX our slot k + 12 (T-MUX: a CS segment in even frames if the DLC has
 *          one, else Nt). The DLC (LAPC class A) and the PT side of mobility management run on top.
 * TRANSMITS only between setup and release. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_random.h>
#include <esp_sdr/esp_sdr.h>

#include "dect_dlc.h"
#include "dect_nwk_pt.h"
#include "dect_phy.h"
#include "pp_mac.h"
#include "radio_tx.h"
#include "sdr_os.h"
#include "ui.h"

#define FS             16000000.0
#define LOCATE_EVERY   (24u * 3600u * 100u) /* frames: a location registration a day keeps the clock right */
#define CYC_PER_SAMPLE 15              /* 240 MHz / 16 MS/s */
#define FRAME_CYC      2400000.0
#define US(x)          ((uint64_t)(x) * 240u)
#define PRE_US         12              /* capture this early before the search window */
#define WIN_P00        (96 * 14 + 200) /* samples: 96 bits (13.9 samples/bit) + slack */
#define CAP_N          ESP_SDR_RX_SPAN_MAX
#define CFO_MAX_HZ     150e3f
#define MAXP           8

/* Mt basic connection control (EN 300 175-3 7.2.5.2) */
#define MT_ACCESS_REQUEST 0
#define MT_BEARER_CONFIRM 4
#define MT_WAIT           5
#define MT_RELEASE        15

enum pp_state { ST_SEARCH, ST_TRACK, ST_SETUP, ST_BEARER };
enum pp_op { OP_NONE, OP_REG, OP_LOCATE, OP_PAGE, OP_TERM };
enum pp_setup { SU_LBT, SU_WAIT, SU_SENT };

static struct {
	enum pp_state st;
	enum pp_op op;
	uint64_t rfpi;
	unsigned fmid;
	int carrier;
	int iq;
	double B;            /* cycle count of the start of the beacon packet (slot s) in the current frame */
	double frame_cyc;    /* the base's 10 ms in our CPU cycles */
	int s;               /* beacon slot 0-11, -1: not known yet */
	int fn;              /* frame number in the multiframe 0-15, -1: not known yet */
	uint32_t f;          /* frames since start */
	uint32_t lock_f;
	int miss, win_us;
	bool xtal_done;
	/* from Qt */
	bool have_ssi, have_caps;
	struct dect_qt_ssi ssi;
	uint32_t fpc;
	uint16_t hlc;
	int car[10], ncar;   /* the base's carriers, ascending */
	uint32_t scn_f0;     /* in frame scn_f0 the base's receiver scans car[scn_idx0] */
	int scn_idx0, scan_dir;
	/* settings */
	int txadv;           /* cycles our TX goes out early */
	int verbose;
	int k_pref;
	bool hangup;
	char pin[9];
	uint8_t extra[40];
	unsigned extra_len;
	const struct pp_cfg *cfg;
	unsigned nlock;      /* locks to the base so far: the later ones (the beacon moved) are logged at v1 */
	uint32_t ring_f;     /* frame of the last page for us */
	bool ringing;        /* pages for us came; ends 3 s after the last one */
	bool ring_caller;    /* this ring's caller is known */
	unsigned ring_tries; /* page responses in this ring */
	bool answer;         /* answer pages (incoming calls): page response, log the caller, reject */
	uint32_t page_quiet; /* no page response before this frame */
	int loc_mode;        /* identity for 'locate' (see page_mode), to test them without a call */
	uint32_t locate_f;   /* the next automatic location registration in this frame, 0: none */
	uint32_t reg_f;      /* reg_auto: next registration attempt not before this frame */
	bool reg_failed;     /* the last registration attempt failed (for the display) */
	bool unpair;         /* display: unpair; the termination at the base goes out once no other bearer is up */
	bool term_failed;    /* no bearer for the termination: forget the registration here only */
	int ui_link, ui_pair; /* last state sent to the display, -1: none yet */
} G;

/* Log levels: v0 (default) what the handset's user wants to see: the lock, RING, the caller, the results of 'reg'
 * and 'locate'. v1 the protocol (pages, bearers, DLC frames, NWK messages, statistics). v2 everything. */
#define LOGV(lv, ...) do { if (G.verbose >= (lv)) plog(__VA_ARGS__); } while (0)
/* answering a page happens on its own: its protocol is v1 */
#define LV_OP (G.op == OP_PAGE)
/* re-locks (the beacon moves now and then) are v1 */
#define LV_RELOCK (G.nlock > 1)

/* The assigned individual TPUI (20 bits, right aligned in the <<PORTABLE-IDENTITY>> value), 0 if none. */
static uint32_t tpui20(const struct pp_reg *r)
{
	if (!r->valid || r->tpui_len < 5) return 0;
	return ((uint32_t)r->tpui[2] << 16 | (uint32_t)r->tpui[3] << 8 | r->tpui[4]) & 0xfffffu;
}

/* How we identify on a bearer: 1: PMID = the assigned TPUI, LSIG = its 16 LSBs;  0: same PMID, LSIG 0;  2: default
 * PMID, LSIG 0. Seen with a FRITZ!Box: once a TPUI is assigned, mode 1 works (LOCATE accepted). With the default PMID
 * a page response is acknowledged but not taken for the paged handset (no CC-SETUP); with mode 0 the base ignores our
 * frames (checksum). Page responses use mode 1; 'locate a|a0|d' picks one for tests. */
static int page_mode(void)
{
	if (!tpui20(&G.cfg->reg)) return 2;
	if (G.op == OP_LOCATE) return G.loc_mode;
	return G.op == OP_PAGE || G.op == OP_TERM ? 1 : 2;
}

static bool page_assigned(void)
{
	return page_mode() < 2;
}

static const char *page_mode_name(void)
{
	static const char *const n[] = {"assigned PMID, LSIG 0", "assigned PMID, LSIG from it", "default PMID, LSIG 0"};
	return n[page_mode()];
}

static struct {
	int k;               /* slot pair: the base sends in slot k, we in slot k + 12 */
	uint32_t pmid;
	enum pp_setup su;
	int attempt, lbt, waits;
	bool ct_sent;        /* our last packet carried a CS segment */
	int miss, rel;
	uint32_t t0, idle;
	uint32_t ring_f0;    /* frame of the CC-SETUP: the call rings from here */
	uint32_t fac_f;      /* frame the last {FACILITY} (time, events) came in, 0: none */
	unsigned fac_n;      /* {FACILITY} messages seen on this bearer */
	int signal;          /* the last <<SIGNAL>> passed to the display */
} B;

static struct {
	uint32_t ok, miss, other, rx_late, rxerr, tx, tx_late, tx_err, ar, b_ok, b_miss, scan_ok, scan_bad;
	uint32_t max_dec;
	uint32_t pt[8];      /* paging tails seen, by BS SDU length indicator */
	float cfo_sum, pwr;
	uint32_t cfo_n;
	uint32_t err_sum, err_n;
} S;

static void *g_work;
static struct dect_pkt pk[MAXP];
static uint32_t *w_b;
static size_t n_b;
static struct dlc *g_dlc;
static struct nwk_pt *g_nwk;

static unsigned tb(uint64_t t, int from, int n) { return (unsigned)((t >> (40 - from - n)) & ((1ull << n) - 1)); }

static uint64_t mt_tail(unsigned cmd, unsigned fmid, uint32_t pmid)
{
	return ((uint64_t)(cmd & 15) << 32) | ((uint64_t)(fmid & 0xfff) << 20) | (pmid & 0xfffff);
}

static const char *ta_name(unsigned ta)
{
	static const char *const n[8] = {"Ct0", "Ct1", "NtCL", "Nt", "Qt", "Esc", "Mt", "Pt"};
	return n[ta & 7];
}

static void max_cyc(uint32_t *m, uint32_t since)
{
	const uint32_t d = sdr_cycles32() - since;
	if (d > *m) *m = d;
}

static void wait_until(uint64_t t, uint32_t lead_us)
{
	while ((int64_t)(t - sdr_cycles64()) > (int64_t)US(lead_us + 1500)) vTaskDelay(1);
	while ((int64_t)(t - sdr_cycles64()) > (int64_t)US(lead_us)) {
	}
}

/* Start of slot j (0-23, or beyond for the next frame) of the current frame. */
static double slot_time(int j)
{
	return G.B + (j - (G.s < 0 ? 0 : G.s)) * (G.frame_cyc / 24.0);
}

/* The carrier the base's receiver scans in frame f (plus off places in its scan order); -1 if not known. */
static int scan_carrier(uint32_t f, int off)
{
	if (!G.have_ssi || G.ncar <= 0) return -1;
	int i = (G.scn_idx0 + G.scan_dir * (int)(f - G.scn_f0) + off) % G.ncar;
	if (i < 0) i += G.ncar;
	return G.car[i];
}

/* ---------------------------------------------------------------- radio */
static int tune(const struct pp_cfg *c, int carrier)
{
	const uint32_t khz = dect_carrier_khz(c->band, carrier);
	if (!khz) return -EINVAL;
	const int rc = esp_sdr_set_freq(rtx_set_carrier(khz));
	sdr_sleep_ms(2);
	return rc == -ERANGE ? 0 : rc;
}

/* Full-slot packet into DAC bank 1: BA 0 (U-type), B all ones, scrambled for frame, X-CRC. */
static void make32q(uint8_t ta, bool q2, uint64_t tail, unsigned frame)
{
	uint8_t a[8], b[41];
	const struct dect_ahdr h = {ta, 0, 0, q2 ? 1 : 0};
	a[0] = dect_ahdr_build(&h);
	dect_atail_set(a, tail);
	dect_afield_seal(a);
	dect_bfield_make(b, NULL, frame);
	n_b = rtx_make32(a, b, w_b);
}

/* Fire the packet in bank 1 so that it starts at cycle td; false if too late or the TX failed. */
static bool fire_at(double td)
{
	const uint64_t t = (uint64_t)llround(td) - (uint64_t)G.txadv;
	if ((int64_t)(t - sdr_cycles64()) < (int64_t)US(1400)) {
		S.tx_late++;
		return false;
	}
	wait_until(t, 1300);
	if (rtx_fire_b1(n_b, (uint32_t)t) != 0) {
		S.tx_err++;
		return false;
	}
	S.tx++;
	return true;
}

/* Capture around an FP packet expected to start at cycle t and decode it; win_us: search half-width. Returns the
 * FP packet with a good A-field nearest to t and its timing error in cycles, NULL if none. n_any: sync hits. */
static const struct dect_pkt *rx_at(double t, int win_us, int *err_cyc, int *n_any)
{
	const uint64_t tp = (uint64_t)llround(t);
	const uint64_t trx = tp - US(PRE_US + win_us);
	if (n_any) *n_any = 0;
	if ((int64_t)(trx - sdr_cycles64()) < (int64_t)US(300)) {
		S.rx_late++;
		return NULL;
	}
	wait_until(trx, 200);
	struct esp_sdr_rx_burst b;
	uint64_t t0;
	const size_t n = (size_t)(PRE_US + 2 * win_us) * 16 + WIN_P00;
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, n, &b, trx, 1000, &t0) != 0) {
		S.rxerr++;
		return NULL;
	}
	const int32_t exp = (int32_t)((int64_t)(tp - t0) / CYC_PER_SAMPLE);
	/* a low sync threshold: we know where the packet is, and the R-CRC decides */
	const struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ * G.iq, .corr_min = 0.5f, .polarity = 1,
					.search_lo = (uint32_t)(exp - win_us * 16), .search_hi = (uint32_t)(exp + win_us * 16)};
	const struct dect_seg sg = {b.words, (uint32_t)b.count};
	const uint32_t d0 = sdr_cycles32();
	const int np = dect_rx_process(&cfg, &sg, 1, g_work, pk, 4);
	max_cyc(&S.max_dec, d0);
	if (n_any) *n_any = np;
	const struct dect_pkt *best = NULL;
	for (int i = 0; i < np; i++) {
		const struct dect_pkt *p = &pk[i];
		if (!p->fp || !p->a_crc_ok) continue;
		if (!best || abs((int32_t)p->pos - exp) < abs((int32_t)best->pos - exp)) best = p;
	}
	if (best && err_cyc) *err_cyc = ((int32_t)best->pos - exp) * CYC_PER_SAMPLE;
	return best;
}

/* PI loop on the base's frame timing. */
static void track(int err)
{
	G.B += 0.25 * err;
	G.frame_cyc += 0.01 * err;
	if (G.frame_cyc > FRAME_CYC * 1.0001) G.frame_cyc = FRAME_CYC * 1.0001;
	if (G.frame_cyc < FRAME_CYC * 0.9999) G.frame_cyc = FRAME_CYC * 0.9999;
	S.err_sum += (uint32_t)abs(err);
	S.err_n++;
}

/* ---------------------------------------------------------------- what the base broadcasts */
static void on_qt(uint64_t t, bool beacon)
{
	if (G.fn != 8) {
		if (G.fn >= 0) plog("f%lu qt: frame number resync %d -> 8", (unsigned long)G.f, G.fn);
		G.fn = 8;
	}
	const unsigned qh = tb(t, 0, 4);
	struct dect_qt_ssi s;
	if (dect_qt_ssi_parse(t, &s)) {
		int car[10], n = 0, idx = -1;
		for (int i = 0; i < 10; i++)
			if (s.rfcars & (0x200u >> i)) car[n++] = i;
		for (int i = 0; i < n; i++)
			if (car[i] == s.pscn) idx = i;
		if (idx < 0) return;
		if (G.have_ssi) {
			/* does the scan sequence we assume (one carrier per frame, ascending) match what the base says? */
			if (scan_carrier(G.f + 1, 0) == s.pscn) S.scan_ok++;
			else {
				const int pred = scan_carrier(G.f + 1, 0);
				G.scan_dir = -G.scan_dir;
				if (scan_carrier(G.f + 1, 0) != s.pscn) G.scan_dir = -G.scan_dir, S.scan_bad++;
				plog("f%lu qt: PSCN %d, predicted %d (scan direction now %+d)", (unsigned long)G.f, s.pscn, pred,
				     G.scan_dir);
			}
		}
		if (!G.have_ssi || (beacon && s.sn != G.s))
			LOGV(LV_RELOCK, "f%lu qt: SSI slot %u carrier %u pscn %u rfcars %03x (%d carriers) nr %u txs %u", (unsigned long)G.f,
			     s.sn, s.cn, s.pscn, s.rfcars, n, s.nr, s.txs);
		memcpy(G.car, car, sizeof car);
		G.ncar = n;
		G.scn_f0 = G.f + 1;
		G.scn_idx0 = idx;
		G.ssi = s;
		G.have_ssi = true;
		if (beacon) G.s = s.sn;
	} else if (qh == 3) {
		const uint32_t fpc = tb(t, 4, 20);
		const uint16_t hlc = (uint16_t)tb(t, 24, 16);
		if (hlc != G.hlc || fpc != G.fpc || (!G.have_caps && G.verbose >= 1))
			plog("f%lu qt: base capabilities fp %05lx hl %04x: registration %s%s%s", (unsigned long)G.f,
			     (unsigned long)fpc, hlc, hlc & DECT_HLC_ACCESS_RIGHTS ? "OPEN" : "closed",
			     hlc & DECT_HLC_GAP ? ", GAP" : "", hlc & DECT_HLC_CIPHER ? ", cipher" : "");
		G.fpc = fpc;
		G.hlc = hlc;
		G.have_caps = true;
	} else if (G.verbose >= 2) {
		plog("f%lu qt: Qh %u %010llx", (unsigned long)G.f, qh, (unsigned long long)t);
	}
}

/* ---------------------------------------------------------------- DLC and NWK glue */
static void nwk_send(void *ctx, const uint8_t *m, unsigned len)
{
	(void)ctx;
	if (!dlc_send_msg(g_dlc, m, len)) plog("dlc: send queue full, message dropped");
}

static void nwk_rand(void *ctx, uint8_t *b, unsigned n)
{
	(void)ctx;
	esp_fill_random(b, n);
}

static void nwk_log(void *ctx, const char *line)
{
	(void)ctx;
	LOGV(LV_OP, "f%lu %s", (unsigned long)G.f, line);
}

static void dlc_ev(void *ctx, const struct dlc_event *e)
{
	(void)ctx;
	if (G.verbose >= 1 && e->type != DLC_EV_MSG) {
		static const char *const tn[] = {"<- frame", "<- BAD frame", "", "-> frame"};
		char h[2 * DLC_FRAME_MAX + 1];
		size_t o = 0;
		h[0] = 0;
		for (unsigned i = 0; i < e->len && i < DLC_FRAME_MAX; i++) o += (size_t)snprintf(h + o, sizeof h - o, "%02x", e->data[i]);
		plog("f%lu dlc %s %s", (unsigned long)G.f, tn[e->type & 3], h);
	}
	if (e->type == DLC_EV_MSG) nwk_pt_rx(g_nwk, e->data, e->len);
}

/* The system clock holds local time (TZ unset: mktime() = UTC); the display shows it. */
static void set_clock(int y, int mo, int d, int h, int mi, int s, const char *src)
{
	struct tm tm = {.tm_year = y - 1900, .tm_mon = mo - 1, .tm_mday = d, .tm_hour = h, .tm_min = mi, .tm_sec = s};
	const struct timeval tv = {.tv_sec = mktime(&tm)};
	settimeofday(&tv, NULL);
	ui_time_valid();
	plog("TIME: %04d-%02d-%02d %02d:%02d:%02d (%s)", y, mo, d, h, mi, s, src);
}

/* ---------------------------------------------------------------- search */
struct hit {
	bool found;
	uint64_t rfpi, t;
	float pwr, cfo;
};

static bool console(struct pp_cfg *c);

/* Spans on one carrier: the strongest base (want 0) or the base with RFPI want; its last beacon's time. */
static bool find_on_carrier(const struct pp_cfg *c, int carrier, uint64_t want, int caps, struct hit *h)
{
	memset(h, 0, sizeof *h);
	h->pwr = -999;
	if (tune(c, carrier) != 0) return false;
	/* each span 2.4 ms later in the 10 ms frame than the one before: five 2.88 ms spans cover every slot. (Spans
	 * taken as fast as they decode come at a nearly constant period and can keep missing the same slot.) */
	uint64_t T = sdr_cycles64() + US(3000);
	for (int k = 0; k < caps; k++) {
		struct esp_sdr_rx_span sp;
		while ((int64_t)(T - sdr_cycles64()) < (int64_t)US(2000)) T += (uint64_t)FRAME_CYC;
		wait_until(T, 1000);
		const int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, CAP_N, T, 2000, NULL, NULL, &sp);
		T += US(2400);
		if (rc != 0) continue;
		struct dect_seg segs[2 * ESP_SDR_RX_SPAN_BANKS - 1];
		for (unsigned i = 0; i < sp.segs; i++) {
			segs[i].words = sp.seg[i].words;
			segs[i].count = sp.seg[i].count;
		}
		const struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ * G.iq, .corr_min = 0.7f, .polarity = 1};
		const int n = dect_rx_process(&cfg, segs, (int)sp.segs, g_work, pk, MAXP);
		for (int i = 0; i < n; i++) {
			const struct dect_pkt *p = &pk[i];
			struct dect_ahdr ah;
			if (!p->a_crc_ok || !p->fp || fabsf(p->cfo_hz) > CFO_MAX_HZ) continue;
			dect_ahdr_parse(p->a, &ah);
			if (ah.ta != DECT_TA_NT) continue;
			const uint64_t id = dect_atail(p->a);
			if ((want && id != want) || p->power_db <= h->pwr) continue;
			h->found = true;
			h->rfpi = id;
			h->t = sp.t0 + (uint64_t)p->pos * CYC_PER_SAMPLE;
			h->pwr = p->power_db;
			h->cfo = p->cfo_hz;
		}
		if (want && h->found) return true; /* tracking has to start while this time is fresh */
		vTaskDelay(1);
	}
	return h->found;
}

static void lock(const struct pp_cfg *c, int carrier, const struct hit *h)
{
	G.carrier = carrier;
	G.rfpi = h->rfpi;
	G.fmid = (unsigned)(h->rfpi & 0xfff);
	G.s = G.fn = -1;
	G.have_ssi = G.have_caps = G.xtal_done = false;
	G.scan_dir = 1;
	G.miss = 0;
	G.win_us = 10;
	G.frame_cyc = FRAME_CYC * (1.0 + esp_sdr_get_freq_corr_ppb() * 1e-9);
	G.B = (double)h->t;
	G.lock_f = G.f;
	G.nlock++;
	S.cfo_sum = 0;
	S.cfo_n = 0;
	/* fast-lock: the TX session's retunes (1.9 GHz PLL words learnt once, here) fit into a slot's lead time */
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(150);
	(void)tune(c, carrier);
	G.st = ST_TRACK;
	LOGV(LV_RELOCK, "lock: base RFPI %010llx on carrier %d (%lu kHz), %.0f dB, cfo %+.1f kHz", (unsigned long long)G.rfpi, carrier,
	     (unsigned long)dect_carrier_khz(c->band, carrier), (double)h->pwr, (double)h->cfo / 1e3);
}

/* false: stop requested */
static bool search(struct pp_cfg *c)
{
	const int ncar = dect_band_carriers(c->band);
	uint64_t want = G.rfpi;
	esp_sdr_fastlock_enable(0);
	for (unsigned pass = 0;; pass++) {
		struct hit best = {0}, h;
		int bc = -1;
		LOGV(G.nlock || pass, "search: pass %u, %s", pass, want ? "looking for the base" : "looking for the strongest base");
		for (int i = 0; i < ncar; i++) {
			const int car = ((G.carrier >= 0 ? G.carrier : 0) + i) % ncar;
			if (!console(c)) return false;
			if (!find_on_carrier(c, car, want, 10, &h)) continue;
			if (want) {
				lock(c, car, &h);
				return true;
			}
			plog("search: carrier %d: RFPI %010llx %.0f dB cfo %+.1f kHz", car, (unsigned long long)h.rfpi,
			     (double)h.pwr, (double)h.cfo / 1e3);
			if (!best.found || h.pwr > best.pwr) best = h, bc = car;
		}
		if (!want && best.found) {
			want = best.rfpi;
			G.carrier = bc;
			plog("search: strongest base is RFPI %010llx on carrier %d", (unsigned long long)want, bc);
		} else {
			LOGV(pass % 30 ? 1 : 0, "search: pass %u: base not found (is it in range? try 'gain')", pass);
		}
	}
}

/* ---------------------------------------------------------------- missed calls */
/* The last incoming call, until the base says whether it was missed: a CAT-iq base sends {FACILITY}
 * <<EVENTS-NOTIFICATION>> "missed call" after a call nobody answered (none if another handset took it). */
static struct {
	char number[24], name[64];
	bool withheld;
	time_t t;       /* when it began ringing */
	bool pending;   /* it has ended, no notification yet */
	uint32_t end_f;
} L;

/* sub: 1 a new one just arrived, 2 only the count of unread ones changed (read elsewhere, or at locate) */
static void missed_call(int count, int sub)
{
	static int last = -1;
	const bool more = sub == 1 || (last >= 0 && count > last);
	last = count;
	if (count <= 0 || !more) {
		plog("MISSED: the base counts %d unread missed call(s)", count);
		return;
	}
	if (!L.pending || G.f - L.end_f > 12000) {
		plog("MISSED: the base counts %d missed call(s), none of them seen here", count);
		return;
	}
	L.pending = false;
	plog("MISSED: %s%s%s%s (the base counts %d)", L.number[0] ? L.number : L.withheld ? "withheld" : "unknown",
	     L.name[0] ? " \"" : "", L.name, L.name[0] ? "\"" : "", count);
	ui_missed(L.number, L.withheld, L.name, L.t);
}

/* ---------------------------------------------------------------- paging */
/* Pt on the beacon bearer (EN 300 175-3 7.2.4): extend flag a8, BS SDU length indicator a9-a11, then the page. The
 * base pages a handset for an incoming call with an LCE-REQUEST-PAGE carrying its TPUI. Idle, it sends zero length
 * pages with its RFPI. */
static void on_pt(uint64_t t)
{
	static const char *const lin[8] = {"zero", "short", "full", "resume", "long", "long-first", "long-last", "long-all"};
	const unsigned li = tb(t, 1, 3);
	S.pt[li]++;
	if (li == 0) {
		if (G.verbose >= 2) plog("f%lu page: zero%s %010llx", (unsigned long)G.f, tb(t, 0, 1) ? "+" : "", (unsigned long long)t);
		return;
	}
	/* the base repeats its broadcasts (its name, as a long page): log each tail once */
	static uint64_t seen[32];
	static unsigned nseen;
	bool known = false;
	for (unsigned i = 0; i < 32 && !known; i++) known = seen[i] == t;
	if (!known) seen[nseen++ % 32] = t;
	/* our 16-bit identities: the assigned TPUI (20 bits in the IE value, either alignment) and the default
	 * individual TPUI (1110 + the IPUI's last 16 bits) */
	const uint16_t id[2] = {(uint16_t)tpui20(&G.cfg->reg), (uint16_t)(G.cfg->ipui[3] << 8 | G.cfg->ipui[4])};
	const int nid = id[0] ? 2 : 1, i0 = id[0] ? 0 : 1;
	const int nb = li == 1 ? 20 : 36;
	const uint64_t d = (t >> (36 - nb)) & ((1ull << nb) - 1);
	bool hit = false;
	if (li == 1) {
		/* short page: LCE-REQUEST-PAGE, W (1: assigned TPUI), LCE header, 16 bits of the TPUI */
		for (int i = i0; i < i0 + nid; i++) hit |= (d & 0xffff) == id[i];
	} else {
		for (int o = 0; o + 16 <= nb && !hit; o += 4)
			for (int i = i0; i < i0 + nid; i++)
				if (((d >> (nb - 16 - o)) & 0xffff) == id[i]) hit = true;
	}
	if (!known || hit)
		LOGV(1, "f%lu page: %s%s %0*llx (info %x)%s", (unsigned long)G.f, lin[li], tb(t, 0, 1) ? "+" : "", nb / 4,
		     (unsigned long long)d, li == 1 ? tb(t, 24, 4) : 0, hit ? "  <- our identity" : "");
	if (!hit) return;
	G.ring_f = G.f;
	if (!G.ringing) {
		G.ringing = true;
		G.ring_caller = false;
		G.ring_tries = 0;
		plog("RING: incoming call");
		/* (a page may also bring only a notification: then this call record stays unused) */
		if (!L.pending || G.f - L.end_f > 12000) {
			memset(&L, 0, sizeof L);
			L.t = time(NULL);
		}
	}
	/* a short page for us: answer it (bearer, LCE-PAGE-RESPONSE), unless busy or just done */
	if (li == 1 && G.answer && !G.ring_caller && G.cfg->reg.valid && G.st == ST_TRACK && G.op == OP_NONE &&
	    (int32_t)(G.f - G.page_quiet) >= 0) {
		G.op = OP_PAGE;
		G.ring_tries++;
		LOGV(1, "f%lu page: answering (try %u, %s)", (unsigned long)G.f, G.ring_tries, page_mode_name());
	}
}

/* After a failed page response a FRITZ!Box may page no more (seen once: it moved its beacon meanwhile, we lost it and
 * found it again): retry up to 3 times within 10 s of the last page. Else the ring is over 3 s after the last page. */
static void ring_check(void)
{
	if (!G.ringing) return;
	const uint32_t since = G.f - G.ring_f;
	if (!G.ring_caller && G.ring_tries && since <= 1000) {
		if (G.ring_tries < 4 && G.op == OP_NONE && (int32_t)(G.f - G.page_quiet) >= 0) {
			G.op = OP_PAGE;
			G.ring_tries++;
			LOGV(1, "f%lu page: answering again without a new page (try %u)", (unsigned long)G.f, G.ring_tries);
		}
		return;
	}
	if (since <= 300) return;
	G.ringing = false;
	if (!G.ring_caller) {
		plog("RING: ended, caller not received (%s)", !G.answer ? "answer is off" : !G.ring_tries ? "no page response sent"
		                                                                          : "the page responses failed");
		/* a call all the same: missed if the base says so */
		L.pending = true;
		L.end_f = G.f;
	}
}

/* ---------------------------------------------------------------- track */
static void beacon(void)
{
	int err = 0;
	const struct dect_pkt *p = rx_at(G.B, G.win_us, &err, NULL);
	if (!p) {
		S.miss++;
		if (++G.miss == 6) G.win_us = 12;
		return;
	}
	struct dect_ahdr h;
	dect_ahdr_parse(p->a, &h);
	const uint64_t t = dect_atail(p->a);
	if (h.ta == DECT_TA_NT && t != G.rfpi) {
		/* another base in this slot */
		S.other++;
		G.miss++;
		return;
	}
	G.miss = 0;
	G.win_us = 4;
	S.ok++;
	track(err);
	S.cfo_sum += p->cfo_hz;
	S.cfo_n++;
	S.pwr = p->power_db;
	if (h.ta == DECT_TA_QT) on_qt(t, true);
	else if (h.ta == DECT_TA_PT) on_pt(t);
	else if (h.ta != DECT_TA_NT && G.verbose >= 2)
		plog("f%lu beacon: %s %010llx", (unsigned long)G.f, ta_name(h.ta), (unsigned long long)t);
}

static void status(const struct pp_cfg *c)
{
	static const char *const sn[] = {"search", "locked", "bearer setup", "bearer"};
	plog("stat: %s, RFPI %010llx carrier %d slot %d fn %d, registration %s", sn[G.st], (unsigned long long)G.rfpi,
	     G.carrier, G.s, G.fn, !G.have_caps ? "?" : G.hlc & DECT_HLC_ACCESS_RIGHTS ? "OPEN" : "closed");
	plog("stat: beacons ok %lu miss %lu other %lu, %.0f dB, cfo %+.1f kHz, timing err %lu ns, clock %+.2f ppm vs base, ppb %ld",
	     (unsigned long)S.ok, (unsigned long)S.miss, (unsigned long)S.other, (double)S.pwr,
	     S.cfo_n ? (double)(S.cfo_sum / (float)S.cfo_n) / 1e3 : 0.0,
	     (unsigned long)(S.err_n ? (uint64_t)S.err_sum * 1000u / S.err_n / 240u : 0),
	     (G.frame_cyc / FRAME_CYC - 1.0) * 1e6, (long)esp_sdr_get_freq_corr_ppb());
	plog("stat: scan check ok %lu bad %lu dir %+d; rx late %lu err %lu, decode max %lu us; tx %lu late %lu err %lu; "
	     "access requests %lu; stored registration: %s",
	     (unsigned long)S.scan_ok, (unsigned long)S.scan_bad, G.scan_dir, (unsigned long)S.rx_late,
	     (unsigned long)S.rxerr, (unsigned long)sdr_cycles_to_us(S.max_dec), (unsigned long)S.tx,
	     (unsigned long)S.tx_late, (unsigned long)S.tx_err, (unsigned long)S.ar, c->reg.valid ? "yes" : "none");
	plog("stat: pages zero %lu short %lu full %lu resume %lu long %lu/%lu/%lu/%lu", (unsigned long)S.pt[0],
	     (unsigned long)S.pt[1], (unsigned long)S.pt[2], (unsigned long)S.pt[3], (unsigned long)S.pt[4],
	     (unsigned long)S.pt[5], (unsigned long)S.pt[6], (unsigned long)S.pt[7]);
	S.err_sum = S.err_n = 0;
}

static void setup_begin(const struct pp_cfg *c);

/* Unpaired (display), or the base ended our access rights: forget the registration, register again when the base
 * opens its window. at_base: the base has removed us too. */
static void forget(struct pp_cfg *c, bool at_base)
{
	memset(&c->reg, 0, sizeof c->reg);
	if (c->save) c->save(&c->reg);
	c->reg_auto = true;
	G.reg_f = G.f + 300;
	G.locate_f = 0;
	G.unpair = G.term_failed = false;
	plog("pp: registration forgotten (%s)", at_base ? "the base has removed this handset too"
	                                               : "remove the handset at the base too");
	ui_note(at_base ? "Unpaired. The base has removed this handset." : "Unpaired here. Remove it at the base too.");
}

/* the display's view of link and registration, sent on change */
static void ui_sync(const struct pp_cfg *c)
{
	const int link = G.st != ST_SEARCH;
	if (link != G.ui_link) ui_link(link), G.ui_link = link;
	const enum ui_pair p = c->reg.valid                         ? UI_PAIRED
	                       : G.st == ST_SEARCH                  ? UI_PAIR_SEARCH
	                       : G.op == OP_REG && G.st != ST_TRACK ? UI_PAIR_RUNNING
	                       : G.reg_failed                       ? UI_PAIR_FAILED
	                                                            : UI_PAIR_WAIT_OPEN;
	if ((int)p != G.ui_pair) ui_pairing(p), G.ui_pair = (int)p;
}

static void track_frame(struct pp_cfg *c)
{
	/* unpair: the termination at the base first (after any other procedure), else here only */
	if (G.unpair && G.op == OP_NONE) {
		if (G.term_failed || !c->reg.valid) forget(c, false);
		else G.op = OP_TERM;
	}
	beacon();
	ring_check();
	if (G.miss > 150) {
		LOGV(1, "f%lu track: beacon lost, searching again", (unsigned long)G.f);
		G.st = ST_SEARCH;
		return;
	}
	/* crystal: tune out the carrier offset seen on the first 100 beacons (the TX must be within 50 kHz) */
	if (!G.xtal_done && S.cfo_n >= 100) {
		const float cfo = S.cfo_sum / (float)S.cfo_n, fc = (float)dect_carrier_khz(c->band, G.carrier) * 1e3f;
		const int32_t was = esp_sdr_get_freq_corr_ppb(), ppb = was - (int32_t)lroundf(cfo * 1e9f / fc);
		G.xtal_done = true;
		if (fabsf(cfo) > 1500.0f && ppb > -ESP_SDR_FREQ_CORR_MAX_PPB && ppb < ESP_SDR_FREQ_CORR_MAX_PPB) {
			esp_sdr_fastlock_reset();
			esp_sdr_fastlock_enable(1);
			esp_sdr_fastlock_set_settle(150);
			const int rc = esp_sdr_set_freq_corr_ppb(ppb);
			(void)tune(c, G.carrier); /* relearn the fast-lock PLL words at the new correction, as lock() does */
			LOGV(LV_RELOCK, "f%lu xtal: cfo %+.1f kHz -> crystal correction %ld -> %ld ppb (%d)", (unsigned long)G.f,
			     (double)cfo / 1e3, (long)was, (long)ppb, rc);
		} else {
			LOGV(LV_RELOCK, "f%lu xtal: cfo %+.1f kHz, correction stays %ld ppb", (unsigned long)G.f, (double)cfo / 1e3, (long)was);
		}
		S.cfo_sum = 0;
		S.cfo_n = 0;
	}
	/* automatic registration: queued again 10 s after a failed attempt (it starts only while the base's window is open) */
	if (c->reg_auto && !c->reg.valid && G.op == OP_NONE && (int32_t)(G.f - G.reg_f) >= 0) G.op = OP_REG;
	/* the daily location registration (it brings the base's time), not while a call rings */
	if (G.locate_f && (int32_t)(G.f - G.locate_f) >= 0 && G.op == OP_NONE && !G.ringing && c->reg.valid) {
		G.op = OP_LOCATE;
		G.loc_mode = 1;
		G.locate_f = G.f + 6000; /* reset by bearer_end / setup_fail */
		LOGV(1, "f%lu locate: automatic location registration", (unsigned long)G.f);
	}
	/* registration waits until the base says it accepts access rights requests (the user opens that window) */
	if (G.op != OP_NONE && G.xtal_done && G.have_ssi && G.s >= 0 && G.fn >= 0 && G.miss == 0 &&
	    (G.op != OP_REG || (G.have_caps && (G.hlc & DECT_HLC_ACCESS_RIGHTS))))
		setup_begin(c);
	if (G.f % 1000 == 999 && G.verbose >= 1) status(c);
}

/* ---------------------------------------------------------------- bearer setup */
static void next_slot(void)
{
	do B.k = (B.k + 1) % 12;
	while (B.k == G.s);
}

static void setup_begin(const struct pp_cfg *c)
{
	memset(&B, 0, sizeof B);
	B.pmid = 0xe0000u | (uint32_t)c->ipui[3] << 8 | c->ipui[4]; /* default PMID: 1110 + the IPUI's last 16 bits */
	if (page_assigned()) B.pmid = tpui20(&c->reg); /* assigned PMID: the assigned individual TPUI */
	B.k = G.k_pref >= 0 ? G.k_pref % 12 : (G.s + 6) % 12;
	if (B.k == G.s) next_slot();
	G.st = ST_SETUP;
	B.su = SU_LBT;
	if (G.op == OP_REG) G.reg_failed = false;
	static const char *const opn[] = {"", "access rights (registration)", "location registration", "page response (call)",
					  "access rights termination (unpair)"};
	LOGV(LV_OP, "f%lu setup: %s, slot pair %d/%d on carrier %d, PMID %05lx, registration %s", (unsigned long)G.f, opn[G.op],
	     B.k, B.k + 12, G.carrier,
	     (unsigned long)B.pmid, !G.have_caps ? "state unknown" : G.hlc & DECT_HLC_ACCESS_RIGHTS ? "OPEN" : "CLOSED at the base");
}

static void setup_fail(const char *why)
{
	LOGV(LV_OP, "f%lu setup: FAILED: %s (%lu access requests sent)", (unsigned long)G.f, why, (unsigned long)S.ar);
	LOGV(LV_OP, "RESULT: bearer setup failed");
	if (G.op == OP_PAGE) G.page_quiet = G.f + 30;
	if (G.op == OP_LOCATE && G.locate_f) G.locate_f = G.f + 6000; /* the automatic one: again in a minute */
	if (G.op == OP_REG) G.reg_f = G.f + 1000, G.reg_failed = true;
	if (G.op == OP_TERM) G.term_failed = true; /* track_frame forgets the registration here anyway */
	G.st = ST_TRACK;
	G.op = OP_NONE;
}

static void bearer_begin(struct pp_cfg *c)
{
	G.st = ST_BEARER;
	G.hangup = false;
	B.miss = B.rel = 0;
	B.idle = 0;
	B.t0 = G.f;
	B.ct_sent = false;
	dlc_init_pt(g_dlc, page_mode() == 1 ? (uint16_t)B.pmid : 0, dlc_ev, NULL);
	dlc_tick(g_dlc, G.f); /* the I-frame timer counts from now, not from frame 0 */
	/* page response: a FRITZ!Box releases the link after an empty first I-frame while it pages us (it takes one from
	 * the same identity for LOCATE): the LCE-PAGE-RESPONSE goes in the first, NLF, I-frame */
	g_dlc->nlf_data = G.op == OP_PAGE;
	struct nwk_pt_cfg nc = {.auto_locate = true, .send = nwk_send, .rand = nwk_rand, .log = nwk_log};
	memcpy(nc.ipui, c->ipui, sizeof nc.ipui);
	memcpy(nc.pin, G.pin, sizeof nc.pin);
	memcpy(nc.extra, G.extra, G.extra_len);
	nc.extra_len = G.extra_len;
	nwk_pt_init(g_nwk, &nc);
	LOGV(LV_OP, "f%lu bearer: PMID %05lx, LSIG %04x (%s), first I-frame %s", (unsigned long)G.f, (unsigned long)B.pmid,
	     g_dlc->lsig, page_mode_name(), g_dlc->nlf_data ? "with the message" : "empty");
	if (G.op == OP_LOCATE || G.op == OP_PAGE || G.op == OP_TERM) {
		memcpy(g_nwk->park, c->reg.park, c->reg.park_len);
		g_nwk->park_len = c->reg.park_len;
		memcpy(g_nwk->la, c->reg.la, c->reg.la_len);
		g_nwk->la_len = c->reg.la_len;
		memcpy(g_nwk->uak, c->reg.uak, 16);
		g_nwk->have_uak = c->reg.have_uak;
		if (G.op == OP_PAGE) nwk_pt_page_response(g_nwk);
		else if (G.op == OP_TERM) nwk_pt_terminate(g_nwk);
		else nwk_pt_locate(g_nwk);
	} else {
		nwk_pt_access_rights(g_nwk);
	}
}

/* Our packet of this frame (slot k + 12). good: the base's packet of this frame had a good A-field (our Q2). */
static void bearer_tx(bool good)
{
	unsigned num = 0;
	uint8_t seg[DLC_SEG], ta;
	uint64_t tl = 0;
	bool ct = false;
	dlc_tick(g_dlc, G.f);
	if (B.rel > 0) {
		ta = DECT_TA_MT;
		tl = mt_tail(MT_RELEASE, G.fmid, B.pmid);
	} else if (!(G.fn & 1) && G.f > B.t0 && dlc_tx_segment(g_dlc, &num, seg)) {
		/* T-MUX: the PT's CS segments go in even frames; not in the frame of the bearer confirm (the base drops a CS
		 * segment there: seen with a FRITZ!Box) */
		for (int i = 0; i < DLC_SEG; i++) tl = tl << 8 | seg[i];
		ta = (uint8_t)num;
		ct = true;
	} else {
		ta = DECT_TA_NT;
		tl = G.rfpi;
	}
	make32q(ta, good, tl, (unsigned)G.fn);
	const bool sent = fire_at(slot_time(B.k + 12));
	if (ct) {
		if (sent) B.ct_sent = true;
		else dlc_tx_result(g_dlc, false);
	}
	if (G.verbose >= 2 || (G.verbose >= 1 && (ct || ta == DECT_TA_MT || !sent)))
		plog("f%lu fn%2d      TX %-3s q2=%d %010llx%s", (unsigned long)G.f, G.fn, ta_name(ta), good,
		     (unsigned long long)tl, sent ? "" : "  NOT SENT (late)");
}

static void bearer_end(struct pp_cfg *c, const char *why)
{
	LOGV(LV_OP, "f%lu bearer: %s after %lu frames; base packets ok %lu missed %lu; dlc segments in %lu (dup %lu) out %lu, "
	     "frames in %lu bad %lu, I-frames out %lu retx %lu; nwk rx %lu tx %lu unknown %lu, state: %s",
	     (unsigned long)G.f, why, (unsigned long)(G.f - B.t0), (unsigned long)S.b_ok, (unsigned long)S.b_miss,
	     (unsigned long)g_dlc->n_seg_in, (unsigned long)g_dlc->n_seg_dup, (unsigned long)g_dlc->n_seg_out,
	     (unsigned long)g_dlc->n_frames_in, (unsigned long)g_dlc->n_bad, (unsigned long)g_dlc->n_i_out,
	     (unsigned long)g_dlc->n_i_retx, (unsigned long)g_nwk->n_rx, (unsigned long)g_nwk->n_tx,
	     (unsigned long)g_nwk->n_unknown, nwk_pt_state_name(g_nwk->state));
	if (G.op == OP_PAGE) {
		if (g_nwk->call_setup) {
			ui_call_end();
			const unsigned s = (unsigned)((G.f - B.ring_f0 + 50) / 100);
			if (g_nwk->ft_release >= 0x100)
				plog("CALL: ended by the base after %u s (the caller hung up or another phone answered)", s);
			else if (g_nwk->ft_release >= 0)
				plog("CALL: ended by the base after %u s (the caller hung up or another phone answered; release reason "
				     "%02x)", s, g_nwk->ft_release);
			else if (g_nwk->state == PT_DONE || g_nwk->state == PT_RELEASING)
				plog("CALL: rejected here ('hangup') after %u s", s);
			else
				plog("CALL: ended without a release from the base after %u s (bearer %s)", s, why);
			/* missed, if the base says so ({FACILITY} <<EVENTS-NOTIFICATION>> "missed call" soon after) */
			L.pending = true;
			L.end_f = G.f;
		} else if (!B.fac_f) {
			LOGV(1, "RESULT: call: page answered (%s, link %s), but no CC-SETUP came", page_mode_name(),
			     g_dlc->n_frames_in ? "up" : "never up");
		}
		/* answer the next page soon: after a call the base pages again to send its {FACILITY} (missed call); after a
		 * failure or a lost link it may page again for the same call */
		G.page_quiet = G.f + 30;
	} else if (G.op == OP_TERM) {
		plog("RESULT: unpair: the base %s", g_nwk->terminated ? "removed this handset" : "did not confirm it");
	} else {
		plog("RESULT: %s: registered %s, located %s", G.op == OP_REG ? "registration" : "locate",
		     g_nwk->registered ? "YES" : "no", g_nwk->located ? "YES" : "no");
		if (G.op == OP_REG) {
			G.reg_f = G.f + 1000;
			G.reg_failed = !g_nwk->registered;
			if (g_nwk->registered) ui_note("");
		}
		/* a location registration a day: the base sends its time after LOCATE-ACCEPT; after a failure retry in 10 min */
		G.locate_f = G.f + (G.op == OP_REG && g_nwk->registered ? 300u /* now, for the time */
		                    : g_nwk->registered || g_nwk->located ? LOCATE_EVERY : 60000u);
		if (!G.locate_f) G.locate_f = 1;
	}
	if (g_nwk->registered || g_nwk->located) {
		struct pp_reg *r = &c->reg;
		r->rfpi = G.rfpi;
		if (g_nwk->registered) {
			memcpy(r->uak, g_nwk->uak, 16);
			r->have_uak = g_nwk->have_uak;
			memcpy(r->park, g_nwk->park, sizeof r->park);
			r->park_len = (uint8_t)g_nwk->park_len;
		}
		memcpy(r->la, g_nwk->la, sizeof r->la);
		r->la_len = (uint8_t)g_nwk->la_len;
		memcpy(r->tpui, g_nwk->tpui, sizeof r->tpui);
		r->tpui_len = (uint8_t)g_nwk->tpui_len;
		r->valid = 1;
		if (c->save) c->save(r);
	}
	if (G.op == OP_TERM || g_nwk->terminated) forget(c, g_nwk->terminated);
	S.b_ok = S.b_miss = 0;
	G.st = ST_TRACK;
	G.op = OP_NONE;
	G.miss = 0;
	G.win_us = 8;
}

static void bearer_frame(struct pp_cfg *c)
{
	int err = 0;
	const struct dect_pkt *p = rx_at(slot_time(B.k), 5, &err, NULL);
	const bool good = p != NULL;
	bool ft_release = false;
	if (good) {
		struct dect_ahdr h;
		dect_ahdr_parse(p->a, &h);
		const uint64_t t = dect_atail(p->a);
		track(err);
		B.miss = 0;
		S.b_ok++;
		if (G.verbose >= 2 || (G.verbose >= 1 && h.ta != DECT_TA_NT && h.ta != DECT_TA_QT))
			plog("f%lu fn%2d RX %-3s q2=%u %010llx  %.0f dB %+d ns", (unsigned long)G.f, G.fn, ta_name(h.ta), h.q2,
			     (unsigned long long)t, (double)p->power_db, err * 1000 / 240);
		if (B.ct_sent) dlc_tx_result(g_dlc, h.q2); /* the base's Q2 acknowledges our last segment */
		if (h.ta <= 1) dlc_rx_segment(g_dlc, h.ta, p->a + 1);
		else if (h.ta == DECT_TA_QT) on_qt(t, false);
		else if (h.ta == DECT_TA_MT && tb(t, 0, 4) == 0 && tb(t, 4, 4) == MT_RELEASE) ft_release = true;
	} else {
		if (B.ct_sent) dlc_tx_result(g_dlc, false);
		B.miss++;
		S.b_miss++;
	}
	B.ct_sent = false;
	/* the CC-SETUP came: show the caller now, the call rings on */
	if (G.op == OP_PAGE && g_nwk->call_setup && !G.ring_caller) {
		const struct nwk_pt *n = g_nwk;
		B.ring_f0 = G.f;
		G.ring_caller = true;
		plog("CALLER: number %s, name %s%s%s", n->caller[0] ? n->caller : n->caller_withheld ? "withheld" : "not sent",
		     n->caller_name[0] ? "\"" : "", n->caller_name[0] ? n->caller_name : "not sent", n->caller_name[0] ? "\"" : "");
		if (n->state == PT_RINGING) plog("CALL: ringing until the caller hangs up ('hangup' rejects it)");
		ui_call(n->caller, n->caller_withheld, n->caller_name);
		/* this call, for the missed call list */
		memset(&L, 0, sizeof L);
		L.t = time(NULL);
		strlcpy(L.number, n->caller, sizeof L.number);
		strlcpy(L.name, n->caller_name, sizeof L.name);
		L.withheld = n->caller_withheld;
	}
	/* the caller again in a CC-INFO (a CAT-iq base may send the name only there) */
	if (G.op == OP_PAGE && g_nwk->call_setup && g_nwk->caller_new) {
		const struct nwk_pt *n = g_nwk;
		g_nwk->caller_new = false;
		plog("CALLER: number %s, name %s%s%s (update)", n->caller[0] ? n->caller : n->caller_withheld ? "withheld" : "not sent",
		     n->caller_name[0] ? "\"" : "", n->caller_name[0] ? n->caller_name : "not sent", n->caller_name[0] ? "\"" : "");
		ui_call(n->caller, n->caller_withheld, n->caller_name);
		strlcpy(L.number, n->caller, sizeof L.number);
		strlcpy(L.name, n->caller_name, sizeof L.name);
	}
	/* what the base wants the handset's display to show (CC-INFO <<MULTI-DISPLAY>>) */
	if (g_nwk->display_new) {
		g_nwk->display_new = false;
		plog("DISPLAY: %s", g_nwk->display);
	}
	/* the base's clock (<<TIME-DATE>>, CAT-iq: a {FACILITY} after LOCATE-ACCEPT or a page) */
	if (g_nwk->time_new) {
		const struct nwk_pt *n = g_nwk;
		g_nwk->time_new = false;
		set_clock(n->time.year, n->time.mon, n->time.day, n->time.hour, n->time.min, n->time.sec, "from the base");
	}
	/* a {FACILITY}: paged for it (time, events), no call follows; no page response retries, release soon */
	if (g_nwk->n_facility != B.fac_n) {
		B.fac_n = g_nwk->n_facility;
		B.fac_f = G.f;
		if (G.op == OP_PAGE && g_nwk->state == PT_WAIT_SETUP) G.ring_caller = true;
	}
	/* the base's missed call notification: the call that just ended here was not answered anywhere */
	if (g_nwk->missed_new) {
		g_nwk->missed_new = false;
		missed_call(g_nwk->missed, g_nwk->missed_sub);
	}
	/* alerting on/off (<<SIGNAL>>): the bell swings while the base rings */
	if (g_nwk->signal != B.signal) {
		B.signal = g_nwk->signal;
		if (G.op == OP_PAGE && g_nwk->call_setup) ui_alerting(B.signal >= 0x40 && B.signal <= 0x48);
	}
	/* 'hangup' while it rings: release the call (CC-RELEASE); the bearer follows once that is done */
	if (G.hangup && nwk_pt_hangup(g_nwk)) G.hangup = false;
	if (ft_release) {
		bearer_end(c, "released by the base");
		return;
	}
	if (B.miss > 50) {
		bearer_end(c, "LOST (no packets from the base)");
		return;
	}
	const bool dlc_idle = !g_dlc->txq_n && !g_dlc->outq_n && !g_dlc->i_outstanding;
	if ((g_nwk->state == PT_DONE || g_nwk->state == PT_FAILED) && dlc_idle) B.idle++;
	else B.idle = 0;
	/* the base took nothing from our link (no frame back in 2.5 s): give up, it may want another identity */
	const bool no_link = !g_dlc->n_frames_in && G.f - B.t0 > 250;
	/* page answered, but the base does not set the call up: it did not take this link for the paged handset */
	const bool no_setup = G.op == OP_PAGE && g_nwk->state == PT_WAIT_SETUP && G.f - B.t0 > 1000;
	const bool fac_only = B.fac_f && G.op == OP_PAGE && g_nwk->state == PT_WAIT_SETUP && G.f - B.fac_f > 200;
	/* the base ended our access rights (its ACCESS-RIGHTS-TERMINATE, accepted): nothing more to do on this link */
	if (g_nwk->terminated && dlc_idle && g_nwk->state != PT_RINGING) B.idle = 301;
	/* a ringing call holds the bearer until the base ends it; 5 min at most. 3 s idle after a procedure: the base may
	 * still send its {FACILITY} with the time */
	const bool ringing = g_nwk->state == PT_RINGING || g_nwk->state == PT_RELEASING;
	if (!B.rel && (B.idle > 300 || G.f - B.t0 > (ringing ? 30000u : 3000u) || G.hangup || no_link || no_setup || fac_only)) {
		LOGV(LV_OP, "f%lu bearer: releasing (%s)", (unsigned long)G.f,
		     G.hangup         ? "hangup"
		     : B.idle > 300   ? "procedure finished"
		     : no_link        ? "no DLC frame from the base"
		     : fac_only       ? "notification received, no call"
		     : no_setup       ? "no CC-SETUP"
					: "timeout");
		B.rel = 2;
	}
	bearer_tx(good);
	if (B.rel > 0 && --B.rel == 0) bearer_end(c, "released");
}

static void setup_frame(struct pp_cfg *c)
{
	/* the order in which the base's scan phase is tried: mostly as its PSCN says (that is right, but a FRITZ!Box answers
	 * only about every second access request there), the neighbours in between */
	static const int8_t ar_off[10] = {0, 0, 1, 0, -1, 0, 2, 0, -2, 0};
	int err = 0, any = 0;
	const int off = ar_off[B.attempt % 10];
	switch (B.su) {
	case SU_LBT:
		/* listen before talk: a DECT packet in the base's half of the slot pair means the channel is in use */
		(void)rx_at(slot_time(B.k), 6, NULL, &any);
		if (!any) {
			B.su = SU_WAIT;
		} else {
			LOGV(LV_OP, "f%lu setup: slot %d is busy", (unsigned long)G.f, B.k);
			next_slot();
			if (++B.lbt > 11) setup_fail("no free slot on this carrier");
		}
		break;
	case SU_WAIT:
		if (scan_carrier(G.f, off) != G.carrier) {
			beacon();
			if (G.miss > 100) setup_fail("beacon lost");
			break;
		}
		make32q(DECT_TA_PT /* from a PP: Mt, first transmission */, false, mt_tail(MT_ACCESS_REQUEST, G.fmid, B.pmid),
			(unsigned)G.fn);
		if (fire_at(slot_time(B.k + 12))) {
			S.ar++;
			B.su = SU_SENT;
			B.waits = 0;
			if (G.verbose >= 1)
				plog("f%lu fn%2d setup: access request #%d sent in slot %d (scan phase %+d)", (unsigned long)G.f, G.fn,
				     B.attempt + 1, B.k + 12, off);
		}
		break;
	case SU_SENT: {
		const struct dect_pkt *p = rx_at(slot_time(B.k), 6, &err, &any);
		if (p) {
			struct dect_ahdr h;
			dect_ahdr_parse(p->a, &h);
			const uint64_t t = dect_atail(p->a);
			const bool mine = h.ta == DECT_TA_MT && tb(t, 0, 4) == 0 && tb(t, 8, 12) == G.fmid && tb(t, 20, 20) == B.pmid;
			const unsigned cmd = tb(t, 4, 4);
			LOGV(LV_OP, "f%lu fn%2d setup: base answers %s %010llx  %.0f dB %+d ns", (unsigned long)G.f, G.fn, ta_name(h.ta),
			     (unsigned long long)t, (double)p->power_db, err * 1000 / 240);
			if (mine && cmd == MT_BEARER_CONFIRM) {
				track(err);
				LOGV(LV_OP, "f%lu setup: BEARER CONFIRMED (attempt %d, scan phase %+d)", (unsigned long)G.f, B.attempt + 1, off);
				bearer_begin(c);
				bearer_tx(true);
				return;
			}
			if (mine && cmd == MT_WAIT && B.waits++ < 30) {
				make32q(DECT_TA_MT, true, mt_tail(MT_WAIT, G.fmid, B.pmid), (unsigned)G.fn);
				(void)fire_at(slot_time(B.k + 12));
				return;
			}
		} else if (G.verbose >= 2) {
			plog("f%lu setup: no answer (%d sync hits)", (unsigned long)G.f, any);
		}
		if (++B.attempt >= 30) {
			setup_fail("no bearer confirm from the base");
		} else {
			B.su = SU_WAIT;
			if (B.attempt % 10 == 0) {
				/* a whole round of scan phases without an answer: another slot pair */
				next_slot();
				B.su = SU_LBT;
			}
		}
		break;
	}
	}
}

/* ---------------------------------------------------------------- console */
static int hexval(char ch)
{
	return ch >= '0' && ch <= '9' ? ch - '0' : ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 : ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1;
}

/* One console line, if there is one. False: stop. */
static bool console(struct pp_cfg *c)
{
	char line[128], *w[6], *save = NULL;
	int n = 0;
	/* the display: state out, requests in */
	ui_sync(c);
	switch (ui_take_request(line)) {
	case UI_REQ_PIN:
		line[sizeof G.pin - 1] = 0;
		strcpy(G.pin, line);
		plog("pp: PIN for the registration set on the display");
		break;
	case UI_REQ_UNPAIR:
		plog("pp: unpair (display)");
		if (G.st == ST_SEARCH || !c->reg.valid) forget(c, false); /* no base to tell */
		else G.unpair = true;
		break;
	default:
		break;
	}
	if (!shell_poll(line, sizeof line)) return true;
	for (char *t = strtok_r(line, " \t", &save); t && n < 6; t = strtok_r(NULL, " \t", &save)) w[n++] = t;
	if (!n) return true;
	if (!strcmp(w[0], "stop")) return false;
	if (!strcmp(w[0], "reg") || !strcmp(w[0], "locate")) {
		if (G.st == ST_SETUP || G.st == ST_BEARER) {
			plog("busy: a bearer is up");
		} else if (w[0][0] == 'l' && !c->reg.valid) {
			plog("locate: no stored registration, 'reg' first");
		} else {
			G.loc_mode = 2;
			for (int i = 1; i < n; i++) {
				if (w[0][0] == 'l' && (!strcmp(w[i], "a") || !strcmp(w[i], "a0") || !strcmp(w[i], "d"))) {
					/* locate a: assigned PMID + LSIG from it, a0: assigned PMID + LSIG 0, d: default PMID */
					G.loc_mode = w[i][0] == 'd' ? 2 : w[i][1] ? 0 : 1;
				} else if (!strncmp(w[i], "ies=", 4)) {
					G.extra_len = 0;
					for (const char *p = w[i] + 4; hexval(p[0]) >= 0 && hexval(p[1]) >= 0 && G.extra_len < sizeof G.extra; p += 2)
						G.extra[G.extra_len++] = (uint8_t)(hexval(p[0]) << 4 | hexval(p[1]));
				} else if (strlen(w[i]) < sizeof G.pin) {
					strcpy(G.pin, w[i]);
				}
			}
			G.op = w[0][0] == 'r' ? OP_REG : OP_LOCATE;
			plog("%s: queued (PIN %s, %u extra IE octets)%s", w[0], G.pin, G.extra_len,
			     G.st == ST_TRACK ? "" : ", starts once locked to the base");
		}
	} else if (!strcmp(w[0], "time")) {
		int y, mo, d, h, mi, s = 0;
		if (n >= 3 && sscanf(w[1], "%d-%d-%d", &y, &mo, &d) == 3 && sscanf(w[2], "%d:%d:%d", &h, &mi, &s) >= 2) {
			set_clock(y, mo, d, h, mi, s, "set by hand");
		} else {
			const time_t t = time(NULL);
			struct tm tm;
			gmtime_r(&t, &tm);
			plog("time: %04d-%02d-%02d %02d:%02d:%02d ('time YYYY-MM-DD HH:MM[:SS]' sets it)", tm.tm_year + 1900,
			     tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
		}
	} else if (!strcmp(w[0], "pb")) {
		/* the display's phonebook: the words again as one line */
		char cmd[128] = "";
		for (int i = 0; i < n; i++) strlcat(cmd, w[i], sizeof cmd), strlcat(cmd, i + 1 < n ? " " : "", sizeof cmd);
		if (!ui_command(cmd)) plog("pb: no display on this board");
	} else if (!strcmp(w[0], "unpair")) {
		if (!c->reg.valid) plog("unpair: not registered");
		else if (G.st == ST_SEARCH) forget(c, false);
		else G.unpair = true, plog("unpair: queued (ACCESS-RIGHTS-TERMINATE, then the registration is forgotten)");
	} else if (!strcmp(w[0], "hangup")) G.hangup = true;
	else if (!strcmp(w[0], "stat")) status(c);
	else if (!strcmp(w[0], "txadv") && n == 2) G.txadv = atoi(w[1]), plog("txadv %d cycles (%d ns)", G.txadv, G.txadv * 1000 / 240);
	else if (!strcmp(w[0], "txgain") && n == 2) plog("txgain %d: %d", atoi(w[1]), esp_sdr_tx_set_gain(atoi(w[1])));
	else if (!strcmp(w[0], "slot") && n == 2) G.k_pref = atoi(w[1]), plog("slot pair %d", G.k_pref);
	else if (!strcmp(w[0], "v") && n == 2) G.verbose = atoi(w[1]), plog("verbose %d", G.verbose);
	else if (!strcmp(w[0], "answer") && n == 2) G.answer = !strcmp(w[1], "on"), plog("answer pages: %s", G.answer ? "on" : "off");
	else
		plog("pp commands: reg [pin] [ies=<hex>] | locate [a|a0|d] | unpair | pb [add <number> <name>|del <number>] | hangup | time [YYYY-MM-DD HH:MM[:SS]] | stat | "
		     "stop | answer on|off | "
		     "txgain <0-17> | txadv <cycles> | slot <0-11|-1> | v <0-2> (0 calls only, 1 protocol, 2 all)");
	return true;
}

/* ---------------------------------------------------------------- run */
int pp_run(struct pp_cfg *c, void *work, size_t work_len)
{
	if (work_len < dect_rx_work_bytes(CAP_N)) return -ENOMEM;
	g_work = work;
	g_dlc = calloc(1, sizeof *g_dlc);
	g_nwk = calloc(1, sizeof *g_nwk);
	if (!g_dlc || !g_nwk) {
		free(g_dlc);
		free(g_nwk);
		return -ENOMEM;
	}
	memset(&G, 0, sizeof G);
	memset(&B, 0, sizeof B);
	memset(&S, 0, sizeof S);
	G.rfpi = c->rfpi;
	G.carrier = -1;
	G.iq = c->iq ? c->iq : 1;
	G.s = G.fn = -1;
	G.txadv = 480; /* 2 us: the reference base saw handsets (which reply exactly) 2-3 us late in its own timebase */
	G.verbose = 0;
	G.scan_dir = 1;
	G.k_pref = -1;
	G.cfg = c;
	G.answer = true;
	strcpy(G.pin, "0000");
	/* <<TERMINAL-CAPABILITY>> in ACCESS-RIGHTS-REQUEST and LOCATE-REQUEST ('ies=' replaces it): tone "no tone
	 * capability", display alphanumeric; echo TCL > 34 dB, no N-REJ, no A-VOL; profile indicator_1 GAP, _7 NG-DECT
	 * wideband + part 3 (TS 102 527-3 table 25). A FRITZ!Box sends its {FACILITY} <<TIME-DATE>> after LOCATE-ACCEPT
	 * only to such a handset (seen: none without it). */
	static const uint8_t termcap[] = {0x63, 0x09, 0x14, 0x95, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x86};
	memcpy(G.extra, termcap, sizeof termcap);
	G.extra_len = sizeof termcap;
	esp_sdr_tx_set_gain(c->tx_gain);
	rtx_init(NULL);
	w_b = rtx_bank1();
	make32q(DECT_TA_NT, false, 0, 0); /* the first call fills the modulator's tables */
	const uint32_t g0 = sdr_cycles32();
	make32q(DECT_TA_NT, false, 0, 0);
	plog("pp: handset IPUI %02x%02x%02x%02x%02x, tx gain %d, P32 wave %lu us; stored registration: %s", c->ipui[0],
	     c->ipui[1], c->ipui[2], c->ipui[3], c->ipui[4], c->tx_gain, (unsigned long)sdr_cycles_to_us(sdr_cycles32() - g0),
	     c->reg.valid ? "yes" : "none");
	plog(c->reg.valid ? "pp: waiting for calls: RING and the caller show here ('v 1' shows the protocol)"
	                  : "pp: not registered: open registration at the base, then 'reg [pin]'");
	G.ui_link = G.ui_pair = -1;
	if (c->locate_at_start && c->reg.valid) {
		G.op = OP_LOCATE;
		G.loc_mode = 1;
		G.locate_f = 1;
		plog("pp: location registration at start (the base sends its date and time then)");
	}
	G.st = ST_SEARCH;
	for (;;) {
		if (G.st == ST_SEARCH) {
			if (!search(c)) break;
			continue;
		}
		/* next frame */
		G.B += G.frame_cyc;
		G.f++;
		if (G.fn >= 0) G.fn = (G.fn + 1) & 15;
		if (!console(c)) break;
		if (G.st == ST_TRACK) track_frame(c);
		else if (G.st == ST_SETUP) setup_frame(c);
		else bearer_frame(c);
	}
	if (G.st == ST_BEARER) plog("pp: stopped with a bearer up (the base will time it out)");
	esp_sdr_fastlock_enable(0);
	plog("pp: stopped");
	free(g_dlc);
	free(g_nwk);
	g_dlc = NULL;
	g_nwk = NULL;
	return 0;
}
