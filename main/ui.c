/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The display on the CrowPanel 3.5" (ui.h), in English:
 *  - clock: hours:minutes and the date, a link symbol top right (red with an error line while the base is lost);
 *  - call: the caller's name (from the base, else the phonebook) and number under a bell that swings in the base's
 *    ring cadence;
 *  - pairing assistant while the handset is not registered (instructions, PIN, progress);
 *  - missed calls: a red badge on the clock while there are new ones, the list;
 *  - a touch menu: missed calls, settings (date format, time format, phonebook with an on-screen keyboard), pairing.
 * The UI task runs on core 0 at a low priority; the DECT task on core 1 only copies state in (ui_call() etc.) and
 * takes requests out (ui_take_request()). */
#include "ui.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lcd.h"
#include "touch.h"
#include "ui_fonts.h"

/* ---------------------------------------------------------------- state from and to the DECT side */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
struct ui_state {
	bool call, withheld, alerting, time_ok, link_ok;
	int pair;            /* enum ui_pair, -1: not known yet (the handset mode is not running) */
	unsigned call_gen;   /* counts calls: a new one redraws */
	unsigned caller_gen; /* counts caller updates */
	unsigned note_gen;
	char number[24], name[64], note[64];
};
static struct ui_state s_st = {.pair = -1};
static enum ui_req s_req;
static char s_req_pin[9];

/* a plain copy: no library call inside the spinlock */
static void copy(char *d, size_t cap, const char *s)
{
	size_t i = 0;
	for (; s && s[i] && i + 1 < cap; i++) d[i] = s[i];
	d[i] = 0;
}

void ui_link(bool ok)
{
	portENTER_CRITICAL(&s_mux);
	s_st.link_ok = ok;
	portEXIT_CRITICAL(&s_mux);
}

void ui_pairing(enum ui_pair state)
{
	portENTER_CRITICAL(&s_mux);
	s_st.pair = (int)state;
	portEXIT_CRITICAL(&s_mux);
}

void ui_note(const char *text)
{
	portENTER_CRITICAL(&s_mux);
	copy(s_st.note, sizeof s_st.note, text);
	s_st.note_gen++;
	portEXIT_CRITICAL(&s_mux);
}

void ui_call(const char *number, bool withheld, const char *name)
{
	portENTER_CRITICAL(&s_mux);
	copy(s_st.number, sizeof s_st.number, number);
	copy(s_st.name, sizeof s_st.name, name);
	s_st.withheld = withheld;
	if (!s_st.call) {
		s_st.alerting = true;
		s_st.call = true;
		s_st.call_gen++;
	}
	s_st.caller_gen++;
	portEXIT_CRITICAL(&s_mux);
}

/* missed calls from the DECT task, not yet taken into the list */
struct missed_ent {
	int64_t t;
	char num[24];
	char name[36];
	uint8_t withheld, spare[3];
};
static struct missed_ent s_missed_in[4];
static int s_missed_in_n;

void ui_missed(const char *number, bool withheld, const char *name, time_t t)
{
	portENTER_CRITICAL(&s_mux);
	if (s_missed_in_n < 4) {
		struct missed_ent *e = &s_missed_in[s_missed_in_n++];
		e->t = (int64_t)t;
		copy(e->num, sizeof e->num, number);
		copy(e->name, sizeof e->name, name);
		e->withheld = withheld;
	}
	portEXIT_CRITICAL(&s_mux);
}

void ui_alerting(bool on)
{
	portENTER_CRITICAL(&s_mux);
	s_st.alerting = on;
	portEXIT_CRITICAL(&s_mux);
}

void ui_call_end(void)
{
	portENTER_CRITICAL(&s_mux);
	s_st.call = false;
	portEXIT_CRITICAL(&s_mux);
}

void ui_time_valid(void)
{
	portENTER_CRITICAL(&s_mux);
	s_st.time_ok = true;
	portEXIT_CRITICAL(&s_mux);
}

enum ui_req ui_take_request(char pin[9])
{
	portENTER_CRITICAL(&s_mux);
	const enum ui_req r = s_req;
	s_req = UI_REQ_NONE;
	copy(pin, 9, s_req_pin);
	portEXIT_CRITICAL(&s_mux);
	return r;
}

static char s_cmd[96]; /* a console command for the UI task, "" none */

bool ui_command(const char *line)
{
	portENTER_CRITICAL(&s_mux);
	copy(s_cmd, sizeof s_cmd, line);
	portEXIT_CRITICAL(&s_mux);
	return true;
}

static void request(enum ui_req r, const char *pin)
{
	portENTER_CRITICAL(&s_mux);
	s_req = r;
	copy(s_req_pin, sizeof s_req_pin, pin);
	portEXIT_CRITICAL(&s_mux);
}

/* ---------------------------------------------------------------- drawing */
#define STRIP_PX 6400 /* pixels rendered at a time into the display's DMA buffer (<= LCD_W * 16), then sent */
static uint16_t *s_px;
static uint16_t BG, FG, GREY, DIM, ACCENT, GOLD, RED, GREEN, PANEL, KEY, FIELD, FIELD_ON;

static uint16_t mix(uint16_t bg, uint16_t fg, unsigned a /* 0..15 */)
{
	const unsigned r = ((bg >> 11) * (15 - a) + (fg >> 11) * a) / 15;
	const unsigned g = (((bg >> 5) & 63) * (15 - a) + ((fg >> 5) & 63) * a) / 15;
	const unsigned b = ((bg & 31) * (15 - a) + (fg & 31) * a) / 15;
	return (uint16_t)(r << 11 | g << 5 | b);
}

/* the next character of a UTF-8 string as Latin-1 ('?' beyond), 0 at the end */
static int next_char(const char **s)
{
	const uint8_t *p = (const uint8_t *)*s;
	if (!p[0]) return 0;
	if (p[0] < 0x80) {
		(*s)++;
		return p[0];
	}
	if ((p[0] & 0xe0) == 0xc0 && (p[1] & 0xc0) == 0x80) {
		const int c = (p[0] & 0x1f) << 6 | (p[1] & 0x3f);
		*s += 2;
		return c < 256 ? c : '?';
	}
	do (*s)++;
	while ((**s & 0xc0) == 0x80);
	return '?';
}

static int glyph(const struct ui_font *f, int c)
{
	int g = f->map[c & 0xff] - 1;
	if (g < 0) g = f->map['?'] - 1;
	return g;
}

/* cell > 0: digits in cells of that width (a clock that does not jitter) */
static int char_w(const struct ui_font *f, int c, int cell)
{
	const int g = glyph(f, c);
	return g < 0 ? 0 : cell && c >= '0' && c <= '9' ? cell : f->w[g];
}

static int text_w(const struct ui_font *f, const char *s, int cell)
{
	int w = 0, c;
	while ((c = next_char(&s))) w += char_w(f, c, cell);
	return w;
}

/* the columns without ink at the left (right: the right) edge of a character's cell, to centre by what is seen */
static int blank_cols(const struct ui_font *f, int c, int cell, bool right)
{
	const int g = glyph(f, c);
	if (g < 0) return 0;
	const int w = f->w[g], rb = (w + 1) / 2, pad = char_w(f, c, cell) - w;
	const uint8_t *px = f->px + f->off[g];
	for (int n = 0; n < w; n++) {
		const int gx = right ? w - 1 - n : n;
		for (int r = 0; r < f->h; r++) {
			const uint8_t b = px[r * rb + gx / 2];
			if ((gx & 1 ? b & 15 : b >> 4) >= 4) return n + (right ? pad - pad / 2 : pad / 2);
		}
	}
	return 0;
}

static int draw_text(const struct ui_font *f, int x, int y, const char *s, uint16_t fg, uint16_t bg, int cell)
{
	uint16_t lut[16];
	for (unsigned a = 0; a < 16; a++) lut[a] = mix(bg, fg, a);
	int c;
	while ((c = next_char(&s))) {
		const int g = glyph(f, c);
		if (g < 0) continue;
		const int w = f->w[g], cw = char_w(f, c, cell), dx = (cw - w) / 2, rb = (w + 1) / 2;
		if (x + cw > LCD_W) break;
		const uint8_t *px = f->px + f->off[g];
		const int rows = STRIP_PX / cw;
		for (int r0 = 0; r0 < f->h; r0 += rows) {
			const int n = f->h - r0 < rows ? f->h - r0 : rows;
			for (int r = 0; r < n; r++)
				for (int i = 0; i < cw; i++) {
					const int gx = i - dx;
					unsigned a = 0;
					if (gx >= 0 && gx < w) {
						const uint8_t b = px[(r0 + r) * rb + gx / 2];
						a = gx & 1 ? b & 15 : b >> 4;
					}
					s_px[r * cw + i] = lut[a];
				}
			lcd_blit(x, y + r0, cw, n, s_px);
		}
		x += cw;
	}
	return x;
}

/* s into t, shortened with "..." to fit max pixels */
static void fit(char *t, size_t cap, const struct ui_font *f, const char *s, int max)
{
	copy(t, cap, s);
	if (text_w(f, t, 0) <= max) return;
	size_t n = strlen(t);
	while (n > 0) {
		do n--;
		while (n > 0 && ((uint8_t)t[n] & 0xc0) == 0x80);
		if (n + 4 > cap) continue;
		memcpy(t + n, "...", 4);
		if (text_w(f, t, 0) <= max) return;
	}
}

/* One line of text, centred in a band of band_h at y (cleared first): in font f (the small one if the medium one
 * does not fit), shortened with "..." if that does not fit either. */
static void draw_line(const struct ui_font *f, int y, int band_h, const char *s, uint16_t fg)
{
	char t[96];
	const int max = LCD_W - 16;
	if (f == &font_med && text_w(f, s, 0) > max) f = &font_small;
	fit(t, sizeof t, f, s, max);
	lcd_fill(0, y, LCD_W, band_h, BG);
	draw_text(f, (LCD_W - text_w(f, t, 0)) / 2, y + (band_h - f->h) / 2, t, fg, BG, 0);
}

/* a filled box with round corners (radius r, edges blended into bg) */
static void box(int x, int y, int w, int h, int r, uint16_t col, uint16_t bg)
{
	if (w <= 0 || h <= 0) return;
	uint16_t lut[16];
	for (unsigned a = 0; a < 16; a++) lut[a] = mix(bg, col, a);
	const int rows = STRIP_PX / w;
	for (int y0 = 0; y0 < h; y0 += rows) {
		const int n = h - y0 < rows ? h - y0 : rows;
		for (int j = 0; j < n; j++) {
			const int yy = y0 + j;
			const float dy = yy < r ? r - (yy + 0.5f) : yy >= h - r ? yy + 0.5f - (h - r) : 0;
			for (int i = 0; i < w; i++) {
				const float dx = i < r ? r - (i + 0.5f) : i >= w - r ? i + 0.5f - (w - r) : 0;
				unsigned a = 15;
				if (dx > 0 && dy > 0) {
					const float e = r + 0.5f - sqrtf(dx * dx + dy * dy);
					a = e >= 1.0f ? 15 : e <= 0 ? 0 : (unsigned)(e * 15);
				}
				s_px[j * w + i] = lut[a];
			}
		}
		lcd_blit(x, y + y0, w, n, s_px);
	}
}

/* text centred in the rectangle (bg: the colour under it) */
static void text_in(const struct ui_font *f, int x, int y, int w, int h, const char *s, uint16_t fg, uint16_t bg)
{
	char t[64];
	fit(t, sizeof t, f, s, w - 8);
	draw_text(f, x + (w - text_w(f, t, 0)) / 2, y + (h - f->h) / 2, t, fg, bg, 0);
}

/* ---------------------------------------------------------------- touch targets */
enum hit_id {
	H_MENU = 1, H_DONE, H_DATEFMT, H_TIMEFMT, H_PB, H_UNPAIR, H_UNPAIR_YES, H_CANCEL, H_BACK, H_ADD, H_ADD_LAST,
	H_PREV, H_NEXT, H_ROW, H_SAVE, H_DELETE, H_FIELD, H_KEY, H_SHIFT, H_BKSP, H_PIN, H_MISSED, H_MROW, H_CLEAR,
	H_SETTINGS,
};
struct hit {
	int16_t x, y, w, h;
	uint8_t id;
	int16_t arg;
};
static struct hit s_hits[72];
static int s_nhits;

static void hit_add(int x, int y, int w, int h, int id, int arg)
{
	if (s_nhits < (int)(sizeof s_hits / sizeof s_hits[0]))
		s_hits[s_nhits++] = (struct hit){(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, (uint8_t)id, (int16_t)arg};
}

static void button(int x, int y, int w, int h, const char *label, uint16_t fg, uint16_t col, int id, int arg)
{
	box(x, y, w, h, 8, col, BG);
	text_in(&font_small, x, y, w, h, label, fg, col);
	hit_add(x, y, w, h, id, arg);
}

/* ---------------------------------------------------------------- settings and phonebook (NVS) */
static const struct ui_store *s_store;
enum { DF_DOT, DF_ISO, DF_US, DF_TEXT, DF_N };
static struct {
	uint8_t date_fmt, time_12h, spare[2];
} s_cfg;

#define PB_MAX 40
struct pb_ent {
	char num[24];
	char name[40];
};
static struct pb_ent *s_pb; /* PB_MAX entries, sorted by name; num[0] == 0: free (at the end) */
static int s_pb_n;

static void cfg_save(void)
{
	if (s_store) s_store->put("uicfg", &s_cfg, sizeof s_cfg);
}

static void pb_save(void)
{
	if (s_store && s_pb) s_store->put("pb", s_pb, PB_MAX * sizeof *s_pb);
}

static int pb_cmp(const void *a, const void *b)
{
	const struct pb_ent *x = a, *y = b;
	if (!x->num[0] || !y->num[0]) return !x->num[0] - !y->num[0]; /* free ones last */
	return strcasecmp(x->name, y->name);
}

static void pb_sort(void)
{
	qsort(s_pb, PB_MAX, sizeof *s_pb, pb_cmp);
	s_pb_n = 0;
	while (s_pb_n < PB_MAX && s_pb[s_pb_n].num[0]) s_pb_n++;
}

static void pb_load(void)
{
	s_pb = calloc(PB_MAX, sizeof *s_pb);
	if (!s_pb) return;
	if (!s_store || !s_store->get("pb", s_pb, PB_MAX * sizeof *s_pb)) memset(s_pb, 0, PB_MAX * sizeof *s_pb);
	for (int i = 0; i < PB_MAX; i++) s_pb[i].num[sizeof s_pb[i].num - 1] = s_pb[i].name[sizeof s_pb[i].name - 1] = 0;
	pb_sort();
}

/* the number's digits without the leading zeros (and so without 0 / 00 of a national / international prefix) */
static void digits(char *d, size_t cap, const char *s)
{
	size_t o = 0;
	for (; *s; s++)
		if (*s >= '0' && *s <= '9' && (o || *s != '0') && o + 1 < cap) d[o++] = *s;
	d[o] = 0;
}

/* the phonebook entry for a number: equal digits, or one ends with the other (with or without country code) */
static const char *pb_lookup(const char *number)
{
	char a[24], b[24];
	digits(a, sizeof a, number);
	const size_t la = strlen(a);
	if (la < 3 || !s_pb) return NULL;
	for (int i = 0; i < s_pb_n; i++) {
		digits(b, sizeof b, s_pb[i].num);
		const size_t lb = strlen(b);
		if (!strcmp(a, b)) return s_pb[i].name;
		if (la >= 6 && lb >= 6 && (la > lb ? !strcmp(a + la - lb, b) : !strcmp(b + lb - la, a))) return s_pb[i].name;
	}
	return NULL;
}

/* missed calls, newest first; unseen: since the list was last opened (the badge) */
#define MISSED_MAX 20
static struct {
	uint8_t n, unseen, spare[6];
	struct missed_ent e[MISSED_MAX];
} *s_ms;

static void missed_save(void)
{
	if (s_store && s_ms) s_store->put("missed", s_ms, sizeof *s_ms);
}

static void missed_load(void)
{
	s_ms = calloc(1, sizeof *s_ms);
	if (!s_ms) return;
	if (!s_store || !s_store->get("missed", s_ms, sizeof *s_ms) || s_ms->n > MISSED_MAX) memset(s_ms, 0, sizeof *s_ms);
	for (int i = 0; i < s_ms->n; i++) s_ms->e[i].num[sizeof s_ms->e[i].num - 1] = s_ms->e[i].name[sizeof s_ms->e[i].name - 1] = 0;
}

/* the DECT task's new ones into the list; true if any came */
static bool missed_take(void)
{
	struct missed_ent in[4];
	int n;
	portENTER_CRITICAL(&s_mux);
	n = s_missed_in_n;
	memcpy(in, s_missed_in, sizeof in);
	s_missed_in_n = 0;
	portEXIT_CRITICAL(&s_mux);
	if (!n || !s_ms) return false;
	for (int i = 0; i < n; i++) {
		memmove(&s_ms->e[1], &s_ms->e[0], (MISSED_MAX - 1) * sizeof s_ms->e[0]);
		s_ms->e[0] = in[i];
		if (s_ms->n < MISSED_MAX) s_ms->n++;
		if (s_ms->unseen < 99) s_ms->unseen++;
	}
	missed_save();
	ESP_LOGI("ui", "missed: %d new, %d in the list, %d unseen", n, s_ms->n, s_ms->unseen);
	return true;
}

/* ---------------------------------------------------------------- the bell */
/* the upright bell in a 112 x 112 frame, pivot (56, 10); no bitmap (the heap has no room for one): its outline is
 * tested per pixel corner, edge pixels get 4x4 samples */
#define BELL_W 240 /* drawn into this box: room for the swing and the sound waves */
#define BELL_H 118
#define BELL_X ((LCD_W - BELL_W) / 2)
#define BELL_Y 4

static bool in_bell(float u, float v)
{
	const float x = fabsf(u - 56.0f);
	if (x * x + (v - 12.0f) * (v - 12.0f) <= 49.0f) return true;                    /* knob */
	if (v <= 44.0f) return x * x + (v - 44.0f) * (v - 44.0f) <= 26.0f * 26.0f;      /* dome */
	if (v <= 80.0f) {                                                                  /* body, flaring */
		const float t = (v - 44.0f) / 36.0f;
		return x <= 26.0f + 16.0f * t * t;
	}
	if (v <= 88.0f) return x <= 40.0f || (x - 40.0f) * (x - 40.0f) + (v - 84.0f) * (v - 84.0f) <= 16.0f; /* lip */
	return x * x + (v - 97.0f) * (v - 97.0f) <= 81.0f;                               /* clapper */
}

/* coverage 0..255 of the box pixel whose top left corner is (dx, dy) from the pivot, the bell turned by (c, s) */
static unsigned bell_cov(float dx, float dy, float c, float s)
{
#define IN(x, y) in_bell(56.0f + c * (x) + s * (y), 10.0f - s * (x) + c * (y))
	if (dx * dx + dy * dy > 110.0f * 110.0f) return 0; /* beyond the clapper */
	const int k = IN(dx, dy) + IN(dx + 1, dy) + IN(dx, dy + 1) + IN(dx + 1, dy + 1);
	if (k == 0) return 0; /* (a 1-pixel detail between the corners is lost: the bell has none) */
	if (k == 4) return 255;
	int n = 0;
	for (int i = 0; i < 4; i++)
		for (int j = 0; j < 4; j++) n += IN(dx + (j + 0.5f) / 4, dy + (i + 0.5f) / 4);
	return (unsigned)(n * 255 / 16);
#undef IN
}

/* ang: the swing in degrees; waves: two arcs on each side ("it rings") */
static void bell_draw(float ang, bool waves)
{
	uint16_t lut[16];
	for (unsigned a = 0; a < 16; a++) lut[a] = mix(BG, GOLD, a);
	const float c = cosf(ang * (float)M_PI / 180.0f), s = sinf(ang * (float)M_PI / 180.0f);
	const int rows = STRIP_PX / BELL_W;
	for (int y0 = 0; y0 < BELL_H; y0 += rows) {
		const int n = BELL_H - y0 < rows ? BELL_H - y0 : rows;
		for (int r = 0; r < n; r++) {
			const float dy = (float)(y0 + r) - 10.0f;
			for (int x = 0; x < BELL_W; x++) {
				const float dx = (float)x - BELL_W / 2;
				unsigned a = bell_cov(dx, dy, c, s);
				if (waves) {
					const float wx = fabsf(dx), wy = (float)(y0 + r) - 50.0f;
					if (wx > 60.0f && fabsf(wy) < 0.6f * wx) {
						const float d = sqrtf(wx * wx + wy * wy);
						for (int k = 0; k < 2; k++) {
							const float e = 3.5f - fabsf(d - (k ? 106.0f : 88.0f));
							if (e > 0) {
								const unsigned aw = e >= 1.0f ? 255u : (unsigned)(e * 255);
								if (aw > a) a = aw;
							}
						}
					}
				}
				s_px[r * BELL_W + x] = lut[a >> 4];
			}
		}
		lcd_blit(BELL_X, BELL_Y + y0, BELL_W, n, s_px);
	}
}

/* ---------------------------------------------------------------- formats */
static const char *const WDAY[7] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
static const char *const MONTH[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

static void fmt_date(char *b, size_t cap, const struct tm *tm, int fmt)
{
	const int y = tm->tm_year + 1900, m = tm->tm_mon + 1, d = tm->tm_mday;
	const char *wd = WDAY[tm->tm_wday % 7];
	switch (fmt) {
	case DF_ISO: snprintf(b, cap, "%s %04d-%02d-%02d", wd, y, m, d); break;
	case DF_US: snprintf(b, cap, "%s %02d/%02d/%04d", wd, m, d, y); break;
	case DF_TEXT: snprintf(b, cap, "%s, %d %s %d", wd, d, MONTH[tm->tm_mon % 12], y); break;
	default: snprintf(b, cap, "%s %02d.%02d.%04d", wd, d, m, y); break;
	}
}

/* the time; *ampm: "AM" / "PM" in the 12-hour format, else "" */
static void fmt_time(char *b, size_t cap, const char **ampm, const struct tm *tm)
{
	if (s_cfg.time_12h) {
		const int h = tm->tm_hour % 12;
		snprintf(b, cap, "%d:%02d", h ? h : 12, tm->tm_min);
		*ampm = tm->tm_hour < 12 ? "AM" : "PM";
	} else {
		snprintf(b, cap, "%02d:%02d", tm->tm_hour, tm->tm_min);
		*ampm = "";
	}
}

static void now_tm(struct tm *tm)
{
	const time_t t = time(NULL);
	gmtime_r(&t, tm); /* the system clock holds local time (set from the base's <<TIME-DATE>>) */
}

/* ---------------------------------------------------------------- screens */
enum scr { SCR_CLOCK, SCR_CALL, SCR_PAIR, SCR_MENU, SCR_CONFIRM, SCR_PB, SCR_EDIT, SCR_MISSED, SCR_MAIN };
static enum scr s_scr = SCR_CLOCK;
static enum scr s_ed_back = SCR_PB; /* where the editor returns to */
static enum scr s_ms_back = SCR_CLOCK; /* where the missed calls return to */
static int s_ms_page;
static bool s_dirty = true;     /* the screen is drawn anew */
static int64_t s_touch_t;       /* last tap */
static bool s_unpairing;        /* unpair requested: the pairing screen once the DECT side has forgotten */
static int64_t s_unpair_t;
static char s_pin[9] = "0000";  /* the PIN the pairing uses (shown) */
static char s_last_num[24];     /* the last caller's number */
static int s_pb_page;

static void go(enum scr s)
{
	s_scr = s;
	s_dirty = true;
}

/* --- clock */
#define DIGIT_CELL 97 /* the widest digit of font_big */
#define CLOCK_Y    56
#define DATE_Y     206
#define ERR_Y      268

static void draw_link(bool ok)
{
	/* four bars, bottom aligned, top right */
	const uint16_t c = ok ? DIM : RED;
	lcd_fill(426, 8, 48, 30, BG);
	for (int i = 0; i < 4; i++) lcd_fill(436 + i * 9, 32 - (6 + 4 * i), 6, 6 + 4 * i, c);
	if (!ok) {
		/* a small cross after the bars */
		for (int k = 0; k < 9; k++) lcd_fill(426 + k, 10 + k, 2, 2, RED), lcd_fill(426 + 8 - k, 10 + k, 2, 2, RED);
	}
}

static void draw_clock(bool ok, const struct tm *tm)
{
	char t[16], d[48];
	const char *ampm = "";
	if (ok) fmt_time(t, sizeof t, &ampm, tm);
	else strcpy(t, "--:--");
	const int wt = text_w(&font_big, t, DIGIT_CELL), wa = ampm[0] ? 12 + text_w(&font_med, ampm, 0) : 0;
	/* centred by the ink, not the cells: a '1' fills little of its cell, and the clock would sit off the date's axis */
	const int bl = blank_cols(&font_big, t[0], DIGIT_CELL, false);
	const int br = wa ? 0 : blank_cols(&font_big, t[strlen(t) - 1], DIGIT_CELL, true);
	const int x = (LCD_W - wt - wa + br - bl) / 2;
	lcd_fill(0, CLOCK_Y, LCD_W, font_big.h, BG);
	draw_text(&font_big, x, CLOCK_Y, t, ok ? FG : GREY, BG, DIGIT_CELL);
	if (wa) draw_text(&font_med, x + wt + 12, CLOCK_Y + font_big.h - font_med.h - 14, ampm, GREY, BG, 0);
	if (ok) fmt_date(d, sizeof d, tm, s_cfg.date_fmt);
	else strcpy(d, "Waiting for the time from the base");
	draw_line(ok ? &font_med : &font_small, DATE_Y, font_med.h, d, ok ? ACCENT : GREY);
}

/* a telephone handset in a 24 x 24 box: a quarter ring round (21, 3) with a round pad at each end */
static bool in_handset(float x, float y)
{
	if ((x - 7.5f) * (x - 7.5f) + (y - 5.4f) * (y - 5.4f) <= 17.6f) return true;   /* earpiece */
	if ((x - 18.6f) * (x - 18.6f) + (y - 16.5f) * (y - 16.5f) <= 17.6f) return true; /* mouthpiece */
	const float dx = 21.0f - x, dy = y - 3.0f;
	if (dx < 0 || dy < 0) return false;
	const float d2 = dx * dx + dy * dy;
	return d2 >= 12.0f * 12.0f && d2 <= 15.5f * 15.5f;
}

static void draw_handset(int x, int y, uint16_t fg, uint16_t bg)
{
	uint16_t lut[17];
	for (unsigned a = 0; a < 16; a++) lut[a] = mix(bg, fg, a);
	lut[16] = fg;
	for (int j = 0; j < 24; j++)
		for (int i = 0; i < 24; i++) {
			int n = 0;
			for (int k = 0; k < 16; k++) n += in_handset(i + (k % 4 + 0.5f) / 4, j + (k / 4 + 0.5f) / 4);
			s_px[j * 24 + i] = lut[n];
		}
	lcd_blit(x, y, 24, 24, s_px);
}

/* the missed-call badge top left (a red pill: handset and count); its width, 0 if none */
#define BADGE_X 10
#define BADGE_Y 10
#define BADGE_H 36

static int draw_badge(int count)
{
	lcd_fill(0, 0, 260, CLOCK_Y - 2, BG);
	if (count <= 0) return 0;
	char t[8];
	snprintf(t, sizeof t, "%d", count);
	const int w = 10 + 24 + 8 + text_w(&font_small, t, 0) + 14;
	box(BADGE_X, BADGE_Y, w, BADGE_H, BADGE_H / 2, RED, BG);
	draw_handset(BADGE_X + 10, BADGE_Y + (BADGE_H - 24) / 2, FG, RED);
	draw_text(&font_small, BADGE_X + 10 + 24 + 8, BADGE_Y + (BADGE_H - font_small.h) / 2, t, FG, RED, 0);
	return w;
}

/* --- call */
static void draw_caller(const struct ui_state *st)
{
	const char *name = st->name[0] ? st->name : pb_lookup(st->number);
	const char *num = st->number[0] ? st->number : st->withheld ? "Private number" : "Unknown caller";
	lcd_fill(0, 124, LCD_W, 120, BG);
	if (name && name[0]) {
		draw_line(&font_med, 128, font_med.h, name, FG);
		draw_line(&font_med, 188, font_med.h, num, ACCENT);
	} else {
		draw_line(&font_med, 156, font_med.h, num, st->number[0] ? FG : GREY);
	}
}

/* --- pairing assistant */
#define PAIR_STATUS_Y 222

static void draw_pair_status(int pair, bool unpairing, bool paired_ok, int dots)
{
	const char *t;
	uint16_t c = ACCENT;
	if (unpairing) t = "Unpairing";
	else if (paired_ok) t = "Paired!", c = GREEN;
	else if (pair == UI_PAIR_RUNNING) t = "Registering";
	else if (pair == UI_PAIR_WAIT_OPEN) t = "Base found. Waiting for registration";
	else if (pair == UI_PAIR_FAILED) t = "Failed. Retrying", c = RED;
	else t = "Searching for a base";
	char b[64];
	snprintf(b, sizeof b, "%s%s", t, paired_ok ? "" : "..." + 3 - dots % 4); /* animated dots */
	box(16, PAIR_STATUS_Y, LCD_W - 32, 46, 10, PANEL, BG);
	char f[64];
	fit(f, sizeof f, &font_small, b, LCD_W - 64);
	draw_text(&font_small, 32, PAIR_STATUS_Y + (46 - font_small.h) / 2, f, c, PANEL, 0);
}

static void draw_pair(const struct ui_state *st)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	draw_line(&font_med, 8, font_med.h, "Pair with your base", FG);
	draw_text(&font_small, 20, 74, "1. Start registration on your base.", FG, BG, 0);
	draw_text(&font_small, 44, 104, "FRITZ!Box: hold the DECT button", GREY, BG, 0);
	draw_text(&font_small, 44, 132, "until its LED flashes.", GREY, BG, 0);
	char b[32];
	snprintf(b, sizeof b, "2. PIN of the base: %s", s_pin);
	draw_text(&font_small, 20, 172, b, FG, BG, 0);
	button(350, 164, 114, 44, "Change", FG, KEY, H_PIN, 0);
	(void)st;
}

static void draw_note(const char *note)
{
	draw_line(&font_small, 280, 36, note, GREY);
}

/* --- menu */
#define ROW_Y0 62
#define ROW_H  64

static void menu_row(int i, const char *label, const char *value, uint16_t lc, int id)
{
	const int y = ROW_Y0 + i * ROW_H;
	lcd_fill(0, y, LCD_W, ROW_H - 1, BG);
	lcd_fill(16, y + ROW_H - 1, LCD_W - 32, 1, PANEL);
	draw_text(&font_small, 20, y + (ROW_H - font_small.h) / 2, label, lc, BG, 0);
	if (value && value[0]) {
		char t[48];
		fit(t, sizeof t, &font_small, value, 250);
		draw_text(&font_small, LCD_W - 20 - text_w(&font_small, t, 0), y + (ROW_H - font_small.h) / 2, t, ACCENT, BG, 0);
	}
	hit_add(0, y, LCD_W, ROW_H, id, 0);
}

static void draw_menu_rows(void)
{
	struct tm tm;
	char d[48], pb[24];
	now_tm(&tm);
	if (tm.tm_year < 100) tm = (struct tm){.tm_year = 126, .tm_mon = 11, .tm_mday = 20, .tm_wday = 0}; /* an example */
	fmt_date(d, sizeof d, &tm, s_cfg.date_fmt);
	snprintf(pb, sizeof pb, "%d %s  \xc2\xbb", s_pb_n, s_pb_n == 1 ? "entry" : "entries");
	menu_row(0, "Date format", d, FG, H_DATEFMT);
	menu_row(1, "Time format", s_cfg.time_12h ? "12-hour" : "24-hour", FG, H_TIMEFMT);
	menu_row(2, "Phonebook", pb, FG, H_PB);
}

static void draw_menu(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	button(8, 8, 104, 42, "\xc2\xab Back", FG, KEY, H_BACK, 0);
	text_in(&font_small, 120, 8, 240, 42, "Settings", FG, BG);
	draw_menu_rows();
}

/* --- the main menu (a tap on the clock): big tiles */
#define TILE_Y0 66
#define TILE_H  70
#define TILE_DY 82

static void tile(int i, const char *label, const char *value, uint16_t vc, int id)
{
	const int y = TILE_Y0 + i * TILE_DY, x = 16, w = LCD_W - 32;
	box(x, y, w, TILE_H, 12, PANEL, BG);
	draw_text(&font_small, x + 20, y + (TILE_H - font_small.h) / 2, label, FG, PANEL, 0);
	draw_text(&font_small, x + w - 20 - text_w(&font_small, value, 0), y + (TILE_H - font_small.h) / 2, value, vc, PANEL, 0);
	hit_add(x, y, w, TILE_H, id, 0);
}

static void draw_main(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	draw_text(&font_med, 20, 4, "Menu", FG, BG, 0);
	button(366, 10, 100, 42, "Done", FG, KEY, H_DONE, 0);
	char ms[24];
	const int n = s_ms ? s_ms->n : 0, unseen = s_ms ? s_ms->unseen : 0;
	if (unseen) snprintf(ms, sizeof ms, "%d new  \xc2\xbb", unseen);
	else if (n) snprintf(ms, sizeof ms, "%d  \xc2\xbb", n);
	else snprintf(ms, sizeof ms, "None  \xc2\xbb");
	tile(0, "Missed calls", ms, unseen ? RED : GREY, H_MISSED);
	tile(1, "Settings", "\xc2\xbb", GREY, H_SETTINGS);
	tile(2, "Pair with base", "Paired  \xc2\xbb", GREEN, H_UNPAIR);
}

static void draw_confirm(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	draw_line(&font_med, 30, font_med.h, "Unpair this handset?", FG);
	draw_line(&font_small, 112, 32, "To pair it again, the base removes it", GREY);
	draw_line(&font_small, 144, 32, "and this display forgets the base.", GREY);
	button(40, 222, 180, 58, "Cancel", FG, KEY, H_CANCEL, 0);
	button(260, 222, 180, 58, "Unpair", FG, RED, H_UNPAIR_YES, 0);
}

/* --- phonebook */
#define PB_ROWS 4
#define PB_Y0   60
#define PB_RH   50

static void draw_pb(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	button(8, 8, 104, 42, "\xc2\xab Back", FG, KEY, H_BACK, 0);
	text_in(&font_small, 120, 8, 240, 42, "Phonebook", FG, BG);
	button(368, 8, 104, 42, "+ Add", FG, KEY, H_ADD, 0);
	const int pages = s_pb_n ? (s_pb_n + PB_ROWS - 1) / PB_ROWS : 1;
	if (s_pb_page >= pages) s_pb_page = pages - 1;
	if (!s_pb_n) draw_line(&font_small, 130, 40, "No entries yet. Tap \"+ Add\".", GREY);
	for (int r = 0; r < PB_ROWS; r++) {
		const int i = s_pb_page * PB_ROWS + r, y = PB_Y0 + r * PB_RH;
		if (i >= s_pb_n) break;
		char n[40], m[24];
		fit(m, sizeof m, &font_small, s_pb[i].num, 180);
		fit(n, sizeof n, &font_small, s_pb[i].name, LCD_W - 60 - text_w(&font_small, m, 0));
		draw_text(&font_small, 20, y + (PB_RH - font_small.h) / 2, n, FG, BG, 0);
		draw_text(&font_small, LCD_W - 20 - text_w(&font_small, m, 0), y + (PB_RH - font_small.h) / 2, m, GREY, BG, 0);
		lcd_fill(16, y + PB_RH - 1, LCD_W - 32, 1, PANEL);
		hit_add(0, y, LCD_W, PB_RH, H_ROW, i);
	}
	if (s_pb_page > 0) button(8, 268, 104, 44, "\xc2\xab Prev", FG, KEY, H_PREV, 0);
	if (s_pb_page + 1 < pages) button(368, 268, 104, 44, "Next \xc2\xbb", FG, KEY, H_NEXT, 0);
	if (s_last_num[0] && !pb_lookup(s_last_num)) {
		button(124, 268, 232, 44, "+ Last caller", FG, KEY, H_ADD_LAST, 0);
	} else if (pages > 1) {
		char p[32];
		snprintf(p, sizeof p, "%d / %d", s_pb_page + 1, pages);
		text_in(&font_small, 124, 268, 232, 44, p, GREY, BG);
	}
}

/* --- missed calls */
/* when: the time today, "Yesterday", the weekday within a week, else the short date; "" if the time was unknown */
static void fmt_when(char *b, size_t cap, int64_t t)
{
	if (t < 1577836800) { /* before 2020: the clock was not set yet */
		b[0] = 0;
		return;
	}
	const time_t tt = (time_t)t;
	struct tm c;
	gmtime_r(&tt, &c);
	char hm[16], d[16] = "";
	const char *ampm;
	fmt_time(hm, sizeof hm, &ampm, &c);
	const int64_t days = (int64_t)time(NULL) / 86400 - t / 86400; /* (the clock holds local time) */
	if (days == 1) snprintf(d, sizeof d, "Yesterday");
	else if (days > 1 && days < 7) snprintf(d, sizeof d, "%s", WDAY[c.tm_wday % 7]);
	else if (days != 0)
		switch (s_cfg.date_fmt) {
		case DF_ISO: snprintf(d, sizeof d, "%02d-%02d", c.tm_mon + 1, c.tm_mday); break;
		case DF_US: snprintf(d, sizeof d, "%02d/%02d", c.tm_mon + 1, c.tm_mday); break;
		case DF_TEXT: snprintf(d, sizeof d, "%d %s", c.tm_mday, MONTH[c.tm_mon % 12]); break;
		default: snprintf(d, sizeof d, "%02d.%02d.", c.tm_mday, c.tm_mon + 1); break;
		}
	snprintf(b, cap, "%s%s%s%s%s", d, d[0] ? "  " : "", hm, ampm[0] ? " " : "", ampm);
}

static void draw_missed(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	button(8, 8, 104, 42, "\xc2\xab Back", FG, KEY, H_BACK, 0);
	text_in(&font_small, 120, 8, 240, 42, "Missed calls", FG, BG);
	const int n = s_ms ? s_ms->n : 0;
	if (n) button(368, 8, 104, 42, "Clear", FG, KEY, H_CLEAR, 0);
	const int pages = n ? (n + PB_ROWS - 1) / PB_ROWS : 1;
	if (s_ms_page >= pages) s_ms_page = pages - 1;
	if (!n) draw_line(&font_small, 130, 40, "No missed calls.", GREY);
	for (int r = 0; r < PB_ROWS; r++) {
		const int i = s_ms_page * PB_ROWS + r, y = PB_Y0 + r * PB_RH;
		if (i >= n) break;
		const struct missed_ent *e = &s_ms->e[i];
		const char *who = e->name[0] ? e->name : pb_lookup(e->num);
		if (!who || !who[0]) who = e->num[0] ? e->num : e->withheld ? "Private number" : "Unknown caller";
		char w[48], m[48];
		fmt_when(w, sizeof w, e->t);
		fit(m, sizeof m, &font_small, who, LCD_W - 60 - text_w(&font_small, w, 0));
		draw_text(&font_small, 20, y + (PB_RH - font_small.h) / 2, m, e->num[0] ? FG : GREY, BG, 0);
		draw_text(&font_small, LCD_W - 20 - text_w(&font_small, w, 0), y + (PB_RH - font_small.h) / 2, w, GREY, BG, 0);
		lcd_fill(16, y + PB_RH - 1, LCD_W - 32, 1, PANEL);
		hit_add(0, y, LCD_W, PB_RH, H_MROW, i);
	}
	if (s_ms_page > 0) button(8, 268, 104, 44, "\xc2\xab Prev", FG, KEY, H_PREV, 0);
	if (s_ms_page + 1 < pages) button(368, 268, 104, 44, "Next \xc2\xbb", FG, KEY, H_NEXT, 0);
	if (pages > 1) {
		char p[32];
		snprintf(p, sizeof p, "%d / %d", s_ms_page + 1, pages);
		text_in(&font_small, 124, 268, 232, 44, p, GREY, BG);
	}
}

/* the list seen: the badge goes */
static void missed_seen(void)
{
	if (s_ms && s_ms->unseen) s_ms->unseen = 0, missed_save();
}

static void missed_open(void)
{
	s_ms_back = s_scr == SCR_MAIN ? SCR_MAIN : SCR_CLOCK;
	s_ms_page = 0;
	missed_seen();
	go(SCR_MISSED);
}

/* --- editor: a contact (number + name) or the PIN, with an on-screen keyboard */
enum { ED_CONTACT, ED_PIN };
static int s_ed_mode, s_ed_idx, s_ed_field; /* idx: phonebook entry, -1 new; field 0 number (or PIN), 1 name */
static char s_ed[2][40];
static bool s_shift;

#define KB_Y0 136
#define KB_RH 36
static const char *const KB_ROWS[4] = {"1234567890", "QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM"};

static int ed_y(int f)
{
	return s_ed_mode == ED_PIN ? 64 : 50 + f * 42;
}

static void draw_field(int f)
{
	static const char *const label[3] = {"Number", "Name", "PIN"};
	const int y = ed_y(f), x = 104, w = LCD_W - 6 - x, h = 38;
	const bool on = s_ed_field == f;
	lcd_fill(0, y, x, h, BG);
	draw_text(&font_small, 10, y + (h - font_small.h) / 2, label[s_ed_mode == ED_PIN ? 2 : f], GREY, BG, 0);
	const uint16_t col = on ? FIELD_ON : FIELD;
	box(x, y, w, h, 6, col, BG);
	/* the end of the text if it is too long */
	const char *s = s_ed[f];
	while (*s && text_w(&font_small, s, 0) > w - 24) {
		s++;
		while ((*s & 0xc0) == 0x80) s++;
	}
	const int e = draw_text(&font_small, x + 8, y + (h - font_small.h) / 2, s, FG, col, 0);
	if (on) lcd_fill(e + 2, y + 7, 2, h - 14, ACCENT);
	hit_add(0, y, LCD_W, h, H_FIELD, f);
}

static void key(int x, int y, int w, const char *label, uint16_t col, int id, int arg)
{
	box(x, y, w, KB_RH - 4, 6, col, BG);
	text_in(&font_small, x, y, w, KB_RH - 4, label, FG, col);
	hit_add(x - 2, y - 2, w + 4, KB_RH, id, arg);
}

static void draw_keys(void)
{
	const bool lower = !s_shift && !(s_ed_mode == ED_CONTACT && s_ed_field == 0);
	lcd_fill(0, KB_Y0, LCD_W, LCD_H - KB_Y0, BG);
	for (int r = 0; r < 4; r++) {
		const char *k = KB_ROWS[r];
		const int n = (int)strlen(k) + (r == 2 ? 1 : r == 3 ? 4 : 0), kw = (LCD_W - 4) / n, y = KB_Y0 + r * KB_RH;
		int x = 2 + (LCD_W - 4 - kw * n) / 2;
		if (r == 3) key(x, y, kw - 4, "Aa", s_shift ? FIELD_ON : PANEL, H_SHIFT, 0), x += kw;
		for (const char *p = k; *p; p++, x += kw) {
			const char c = lower && *p >= 'A' && *p <= 'Z' ? (char)(*p + 32) : *p;
			const char l[2] = {c, 0};
			key(x, y, kw - 4, l, KEY, H_KEY, (uint8_t)c);
		}
		if (r == 2) key(x, y, kw - 4, "\xc2\xab", PANEL, H_BKSP, 0);
		if (r == 3) {
			/* Ä Ö Ü (Latin-1) */
			static const uint8_t uml[3] = {0xc4, 0xd6, 0xdc};
			for (int i = 0; i < 3; i++, x += kw) {
				const uint8_t c = lower ? (uint8_t)(uml[i] + 0x20) : uml[i];
				const char l[3] = {(char)(0xc0 | c >> 6), (char)(0x80 | (c & 0x3f)), 0};
				key(x, y, kw - 4, l, KEY, H_KEY, c);
			}
		}
	}
	const int y = KB_Y0 + 4 * KB_RH;
	int x = 4;
	if (s_ed_mode == ED_CONTACT && s_ed_idx >= 0) key(x, y, 100, "Delete", RED, H_DELETE, 0), x += 104;
	key(x, y, 48, "+", KEY, H_KEY, '+'), x += 52;
	key(x, y, 48, "-", KEY, H_KEY, '-'), x += 52;
	key(x, y, LCD_W - 4 - 52 - x, "space", KEY, H_KEY, ' ');
	key(LCD_W - 52, y, 48, ".", KEY, H_KEY, '.');
}

static void draw_edit(void)
{
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	button(6, 4, 100, 40, "Cancel", FG, KEY, H_CANCEL, 0);
	text_in(&font_small, 110, 4, 260, 40,
		s_ed_mode == ED_PIN ? "PIN of the base" : s_ed_idx >= 0 ? "Edit contact" : "New contact", FG, BG);
	button(374, 4, 100, 40, "Save", BG, ACCENT, H_SAVE, 0);
	for (int f = 0; f < (s_ed_mode == ED_PIN ? 1 : 2); f++) draw_field(f);
	draw_keys();
}

static void edit_open(int mode, int idx, const char *num, const char *name)
{
	s_ed_back = mode == ED_PIN ? SCR_PAIR : s_scr == SCR_MISSED ? SCR_MISSED : SCR_PB;
	s_ed_mode = mode;
	s_ed_idx = idx;
	copy(s_ed[0], sizeof s_ed[0], num);
	copy(s_ed[1], sizeof s_ed[1], name);
	s_ed_field = mode == ED_CONTACT && num[0] ? 1 : 0;
	s_shift = mode == ED_CONTACT && s_ed_field == 1 && !name[0];
	go(SCR_EDIT);
}

/* a typed character (Latin-1) into the active field */
static void ed_type(int c)
{
	char *s = s_ed[s_ed_field];
	const size_t n = strlen(s), cap = s_ed_mode == ED_PIN ? 9 : s_ed_field ? sizeof s_ed[1] : 24;
	if (s_ed_mode == ED_PIN && (c < '0' || c > '9')) return;
	if (c < 0x80) {
		if (n + 1 < cap) s[n] = (char)c, s[n + 1] = 0;
	} else if (n + 2 < cap) {
		s[n] = (char)(0xc0 | c >> 6), s[n + 1] = (char)(0x80 | (c & 0x3f)), s[n + 2] = 0;
	}
	/* a capital after a space in the name */
	const bool was = s_shift;
	s_shift = s_ed_mode == ED_CONTACT && s_ed_field == 1 && c == ' ';
	draw_field(s_ed_field);
	if (was != s_shift) draw_keys();
}

static void ed_backspace(void)
{
	char *s = s_ed[s_ed_field];
	size_t n = strlen(s);
	if (!n) return;
	do n--;
	while (n > 0 && ((uint8_t)s[n] & 0xc0) == 0x80);
	s[n] = 0;
	draw_field(s_ed_field);
}

static void ed_save(void)
{
	if (s_ed_mode == ED_PIN) {
		if (strlen(s_ed[0]) < 4) return;
		copy(s_pin, sizeof s_pin, s_ed[0]);
		request(UI_REQ_PIN, s_pin);
		go(SCR_PAIR);
		return;
	}
	char d[24];
	digits(d, sizeof d, s_ed[0]);
	if (!d[0] || !s_ed[1][0] || !s_pb) return;
	int i = s_ed_idx;
	if (i < 0) {
		if (s_pb_n >= PB_MAX) return;
		i = s_pb_n;
	}
	copy(s_pb[i].num, sizeof s_pb[i].num, s_ed[0]);
	copy(s_pb[i].name, sizeof s_pb[i].name, s_ed[1]);
	pb_sort();
	pb_save();
	go(s_ed_back);
}

/* ---------------------------------------------------------------- console: pb */
static void pb_command(char *line)
{
	char *save = NULL, *w0 = strtok_r(line, " ", &save), *op = strtok_r(NULL, " ", &save);
	char *num = op ? strtok_r(NULL, " ", &save) : NULL, *name = save;
	(void)w0;
	if (!s_pb) return;
	if (op && !strcmp(op, "add") && num && name && *name) {
		if (s_pb_n >= PB_MAX) {
			ESP_LOGW("ui", "pb: full (%d entries)", PB_MAX);
			return;
		}
		copy(s_pb[s_pb_n].num, sizeof s_pb[0].num, num);
		copy(s_pb[s_pb_n].name, sizeof s_pb[0].name, name);
		pb_sort();
		pb_save();
		ESP_LOGI("ui", "pb: added %s \"%s\"", num, name);
	} else if (op && !strcmp(op, "del") && num) {
		char a[24], b[24];
		digits(a, sizeof a, num);
		int n = 0;
		for (int i = 0; i < s_pb_n; i++) {
			digits(b, sizeof b, s_pb[i].num);
			if (!strcmp(a, b)) memset(&s_pb[i], 0, sizeof s_pb[i]), n++;
		}
		pb_sort();
		pb_save();
		ESP_LOGI("ui", "pb: %d deleted", n);
	} else if (!op) {
		for (int i = 0; i < s_pb_n; i++) ESP_LOGI("ui", "pb: %-20s %s", s_pb[i].num, s_pb[i].name);
		ESP_LOGI("ui", "pb: %d of %d entries ('pb add <number> <name>', 'pb del <number>')", s_pb_n, PB_MAX);
	} else {
		ESP_LOGI("ui", "pb: 'pb' lists, 'pb add <number> <name>', 'pb del <number>'");
	}
	if (s_scr == SCR_PB || s_scr == SCR_MENU) s_dirty = true;
}

/* ---------------------------------------------------------------- touch */
static void on_tap(int x, int y)
{
	const struct hit *h = NULL;
	for (int i = 0; i < s_nhits && !h; i++)
		if (x >= s_hits[i].x && x < s_hits[i].x + s_hits[i].w && y >= s_hits[i].y && y < s_hits[i].y + s_hits[i].h)
			h = &s_hits[i];
	if (!h) return;
	switch (h->id) {
	case H_MENU: go(SCR_MAIN); break;
	case H_SETTINGS: go(SCR_MENU); break;
	case H_DONE: go(SCR_CLOCK); break;
	case H_DATEFMT:
		s_cfg.date_fmt = (uint8_t)((s_cfg.date_fmt + 1) % DF_N);
		cfg_save();
		s_nhits = 0, draw_menu(); /* (its touch targets again) */
		break;
	case H_TIMEFMT:
		s_cfg.time_12h = !s_cfg.time_12h;
		cfg_save();
		s_nhits = 0, draw_menu();
		break;
	case H_PB: s_pb_page = 0, go(SCR_PB); break;
	case H_UNPAIR: go(SCR_CONFIRM); break;
	case H_UNPAIR_YES:
		request(UI_REQ_UNPAIR, "");
		s_unpairing = true;
		s_unpair_t = esp_timer_get_time();
		go(SCR_PAIR);
		break;
	case H_CANCEL:
		if (s_scr == SCR_CONFIRM) go(SCR_MAIN);
		else if (s_scr == SCR_EDIT) go(s_ed_back);
		break;
	case H_BACK: go(s_scr == SCR_MISSED ? s_ms_back : s_scr == SCR_MENU ? SCR_MAIN : SCR_MENU); break;
	case H_ADD: edit_open(ED_CONTACT, -1, "", ""); break;
	case H_ADD_LAST: edit_open(ED_CONTACT, -1, s_last_num, ""); break;
	case H_PREV:
		if (s_scr == SCR_MISSED) s_ms_page--, go(SCR_MISSED);
		else s_pb_page--, go(SCR_PB);
		break;
	case H_NEXT:
		if (s_scr == SCR_MISSED) s_ms_page++, go(SCR_MISSED);
		else s_pb_page++, go(SCR_PB);
		break;
	case H_MISSED: missed_open(); break;
	case H_MROW: {
		/* a caller not in the phonebook: add them */
		const struct missed_ent *e = s_ms && h->arg < s_ms->n ? &s_ms->e[h->arg] : NULL;
		if (e && e->num[0] && !pb_lookup(e->num) && s_pb_n < PB_MAX) edit_open(ED_CONTACT, -1, e->num, e->name);
		break;
	}
	case H_CLEAR:
		if (s_ms) memset(s_ms, 0, sizeof *s_ms), missed_save();
		go(SCR_MISSED);
		break;
	case H_ROW: edit_open(ED_CONTACT, h->arg, s_pb[h->arg].num, s_pb[h->arg].name); break;
	case H_PIN: edit_open(ED_PIN, -1, "", ""); break;
	case H_SAVE: ed_save(); break;
	case H_DELETE:
		if (s_ed_idx >= 0 && s_ed_idx < s_pb_n) {
			memset(&s_pb[s_ed_idx], 0, sizeof s_pb[s_ed_idx]);
			pb_sort();
			pb_save();
		}
		go(s_ed_back);
		break;
	case H_FIELD:
		if (h->arg != s_ed_field) {
			s_ed_field = h->arg;
			s_shift = s_ed_field == 1 && !s_ed[1][0];
			s_nhits = 0;
			draw_edit();
		}
		break;
	case H_KEY: {
		int c = h->arg;
		if (s_shift && c >= 'a' && c <= 'z') c -= 32;
		else if (s_shift && c >= 0xe0 && c <= 0xfe) c -= 32;
		ed_type(c);
		break;
	}
	case H_SHIFT:
		s_shift = !s_shift;
		s_nhits = 0;
		draw_edit();
		break;
	case H_BKSP: ed_backspace(); break;
	default: break;
	}
}

/* ---------------------------------------------------------------- the task */
static void ui_task(void *arg)
{
	(void)arg;
	BG = rgb565(12, 16, 24);
	FG = rgb565(255, 255, 255);
	GREY = rgb565(140, 150, 165);
	DIM = rgb565(80, 92, 110);
	ACCENT = rgb565(90, 200, 250);
	GOLD = rgb565(255, 196, 64);
	RED = rgb565(235, 70, 70);
	GREEN = rgb565(80, 210, 120);
	PANEL = rgb565(30, 38, 52);
	KEY = rgb565(44, 54, 72);
	FIELD = rgb565(26, 32, 44);
	FIELD_ON = rgb565(48, 66, 96);
	lcd_init();
	s_px = lcd_buf();
	const bool touch = touch_init();
	if (!s_store || !s_store->get("uicfg", &s_cfg, sizeof s_cfg)) memset(&s_cfg, 0, sizeof s_cfg);
	if (s_cfg.date_fmt >= DF_N) s_cfg.date_fmt = 0;
	pb_load();
	missed_load();
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	lcd_backlight(100);
	ESP_LOGI("ui", "display up, touch %s, phonebook %d entries, %d missed calls (%d unseen), free heap %u, largest block %u",
		 touch ? "ok" : "FAILED", s_pb_n, s_ms ? s_ms->n : 0, s_ms ? s_ms->unseen : 0,
		 (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
		 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));

	struct ui_state cur, prev;
	memset(&prev, 0, sizeof prev);
	prev.pair = -2;
	bool was_down = false, bell_still = false;
	int clock_key = -1, ring_sec = -1, pair_key = -1, err_key = -1, badge_key = -1;
	int64_t ring_t0 = 0, link_down_t = 0, paired_t = 0;
	for (;;) {
		char cmd[sizeof s_cmd];
		portENTER_CRITICAL(&s_mux);
		cur = s_st;
		copy(cmd, sizeof cmd, s_cmd);
		s_cmd[0] = 0;
		portEXIT_CRITICAL(&s_mux);
		if (cmd[0]) pb_command(cmd);
		if (missed_take()) {
			if (s_scr == SCR_MISSED) missed_seen(), s_dirty = true;
			else if (s_scr == SCR_MAIN) s_dirty = true;
			badge_key = -1;
		}
		const int64_t now = esp_timer_get_time();
		if (cur.link_ok) link_down_t = 0;
		else if (!link_down_t) link_down_t = now;
		if (cur.call && cur.number[0]) copy(s_last_num, sizeof s_last_num, cur.number);

		/* which screen: a call before anything; not registered: the pairing assistant */
		const bool paired = cur.pair == UI_PAIRED || cur.pair < 0;
		if (cur.call) {
			if (s_scr != SCR_CALL || cur.call_gen != prev.call_gen) go(SCR_CALL);
		} else if (s_scr == SCR_CALL) {
			go(paired ? SCR_CLOCK : SCR_PAIR);
		} else if (s_unpairing) {
			if (!paired || now - s_unpair_t > 40000000) s_unpairing = false, pair_key = -1;
			if (s_scr != SCR_PAIR && !(s_scr == SCR_EDIT && s_ed_mode == ED_PIN)) go(SCR_PAIR);
		} else if (!paired) {
			paired_t = 0;
			if (s_scr != SCR_PAIR && !(s_scr == SCR_EDIT && s_ed_mode == ED_PIN)) go(SCR_PAIR);
		} else if (s_scr == SCR_PAIR || (s_scr == SCR_EDIT && s_ed_mode == ED_PIN)) {
			/* registered: "Paired!" for a moment, then the clock */
			if (!paired_t) paired_t = now, pair_key = -1;
			if (now - paired_t > 2500000 || prev.pair < 0) go(SCR_CLOCK), paired_t = 0;
		}
		/* back to the clock after a minute without a touch */
		if ((s_scr == SCR_MAIN || s_scr == SCR_MENU || s_scr == SCR_CONFIRM || s_scr == SCR_PB || s_scr == SCR_MISSED ||
		     (s_scr == SCR_EDIT && s_ed_mode == ED_CONTACT)) &&
		    now - s_touch_t > 60000000)
			go(SCR_CLOCK);

		/* touch: a tap is the moment the finger comes down */
		bool down = false;
		int tx = 0, ty = 0;
		if (touch && touch_read(&down, &tx, &ty) && down && !was_down && now - s_touch_t > 150000) {
			s_touch_t = now;
			if (!s_dirty) on_tap(tx, ty);
		}
		was_down = down;

		if (s_dirty) {
			s_dirty = false;
			s_nhits = 0;
			clock_key = ring_sec = pair_key = err_key = badge_key = -1;
			switch (s_scr) {
			case SCR_CLOCK:
				lcd_fill(0, 0, LCD_W, LCD_H, BG);
				hit_add(0, 0, LCD_W, LCD_H, H_MENU, 0);
				break;
			case SCR_CALL:
				lcd_fill(0, 0, LCD_W, LCD_H, BG);
				draw_caller(&cur);
				ring_t0 = now;
				bell_still = false;
				break;
			case SCR_PAIR: draw_pair(&cur), draw_note(cur.note); break;
			case SCR_MAIN: draw_main(); break;
			case SCR_MENU: draw_menu(); break;
			case SCR_CONFIRM: draw_confirm(); break;
			case SCR_PB: draw_pb(); break;
			case SCR_EDIT: draw_edit(); break;
			case SCR_MISSED: draw_missed(); break;
			}
		}

		switch (s_scr) {
		case SCR_CLOCK: {
			struct tm tm;
			now_tm(&tm);
			const int key = cur.time_ok ? tm.tm_yday * 1440 + tm.tm_hour * 60 + tm.tm_min : -2;
			if (key != clock_key) draw_clock(cur.time_ok, &tm), clock_key = key;
			const int unseen = s_ms ? s_ms->unseen : 0;
			if (unseen != badge_key) {
				/* the touch targets: the badge (the list), else anywhere (the menu) */
				const int w = draw_badge(unseen);
				s_nhits = 0;
				if (w) hit_add(0, 0, BADGE_X + w + 20, CLOCK_Y + 10, H_MISSED, 0);
				hit_add(0, 0, LCD_W, LCD_H, H_MENU, 0);
				badge_key = unseen;
			}
			const bool lost_long = link_down_t && now - link_down_t > 20000000;
			const int ek = cur.link_ok ? 0 : lost_long ? 2 : 1;
			if (ek != err_key) {
				draw_link(cur.link_ok);
				if (ek == 0) lcd_fill(0, ERR_Y, LCD_W, 40, BG);
				else draw_line(&font_small, ERR_Y, 40, ek == 2 ? "No connection to the base" : "Searching for the base...", RED);
				err_key = ek;
			}
			vTaskDelay(pdMS_TO_TICKS(40));
			break;
		}
		case SCR_CALL: {
			if (cur.caller_gen != prev.caller_gen && prev.call) draw_caller(&cur);
			if (cur.alerting) {
				const float t = (float)(now - ring_t0) / 1e6f;
				bell_draw(18.0f * sinf(2.0f * (float)M_PI * t / 0.7f), true);
				bell_still = false;
			} else if (!bell_still) {
				bell_draw(0, false);
				bell_still = true;
			}
			const int sec = (int)((now - ring_t0) / 1000000);
			if (sec != ring_sec) {
				char b[48];
				snprintf(b, sizeof b, "Incoming call  %d:%02d", sec / 60, sec % 60);
				draw_line(&font_small, 268, 36, b, GREY);
				ring_sec = sec;
			}
			vTaskDelay(pdMS_TO_TICKS(20));
			break;
		}
		case SCR_PAIR: {
			const int dots = (int)(now / 450000 % 4);
			const int key = (s_unpairing ? 1000 : 0) + (paired_t ? 2000 : 0) + cur.pair * 10 + dots;
			if (key != pair_key) draw_pair_status(cur.pair, s_unpairing, paired_t != 0, dots), pair_key = key;
			if (cur.note_gen != prev.note_gen) draw_note(cur.note);
			vTaskDelay(pdMS_TO_TICKS(40));
			break;
		}
		default:
			vTaskDelay(pdMS_TO_TICKS(40));
			break;
		}
		prev = cur;
	}
}

void ui_start(const struct ui_store *store)
{
	s_store = store;
	/* core 0, below the log task: the DECT task owns core 1, the bus interrupt lands on this core */
	xTaskCreatePinnedToCore(ui_task, "ui", 7168, NULL, 1, NULL, 0);
}
