/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The display on the CrowPanel 3.5" (ui.h): a clock (hours:minutes, date, a status line), and while a call rings the
 * caller's name and number under a bell that swings in the base's ring cadence. The UI task runs on core 0 at a low
 * priority; the DECT task on core 1 only copies state in (ui_call() etc.). */
#include "ui.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lcd.h"
#include "ui_fonts.h"

/* ---------------------------------------------------------------- state from the DECT side */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
struct ui_state {
	bool call, withheld, alerting, time_ok;
	unsigned call_gen; /* counts calls: a new one redraws */
	char number[24], name[64], status[80];
};
static struct ui_state s_st;

/* a plain copy: no library call inside the spinlock */
static void copy(char *d, size_t cap, const char *s)
{
	size_t i = 0;
	for (; s && s[i] && i + 1 < cap; i++) d[i] = s[i];
	d[i] = 0;
}

void ui_status(const char *text)
{
	portENTER_CRITICAL(&s_mux);
	copy(s_st.status, sizeof s_st.status, text);
	portEXIT_CRITICAL(&s_mux);
}

void ui_call(const char *number, bool withheld, const char *name)
{
	portENTER_CRITICAL(&s_mux);
	copy(s_st.number, sizeof s_st.number, number);
	copy(s_st.name, sizeof s_st.name, name);
	s_st.withheld = withheld;
	s_st.alerting = true;
	s_st.call = true;
	s_st.call_gen++;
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

/* ---------------------------------------------------------------- drawing */
#define STRIP_PX 6400 /* pixels rendered at a time into the display's DMA buffer (<= LCD_W * 16), then sent */
static uint16_t *s_px;
static uint16_t BG, FG, GREY, ACCENT, GOLD;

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

/* One line of text, centred in a band of the medium font's height at y (cleared first): in the medium font, the
 * small one if it does not fit, shortened with "..." if that does not fit either. */
static void draw_line(const struct ui_font *f, int y, int band_h, const char *s, uint16_t fg)
{
	char t[96];
	const int max = LCD_W - 16;
	copy(t, sizeof t, s);
	if (f == &font_med && text_w(f, t, 0) > max) f = &font_small;
	if (text_w(f, t, 0) > max) {
		size_t n = strlen(t);
		while (n > 0) {
			do n--;
			while (n > 0 && ((uint8_t)t[n] & 0xc0) == 0x80);
			memcpy(t + n, "...", 4);
			if (text_w(f, t, 0) <= max) break;
		}
	}
	lcd_fill(0, y, LCD_W, band_h, BG);
	draw_text(f, (LCD_W - text_w(f, t, 0)) / 2, y + (band_h - f->h) / 2, t, fg, BG, 0);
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

/* ---------------------------------------------------------------- screens */
static const char *const WDAY[7] = {"So.", "Mo.", "Di.", "Mi.", "Do.", "Fr.", "Sa."};
static const char *const MONTH[12] = {"Jan.", "Feb.", "März", "Apr.", "Mai", "Juni", "Juli", "Aug.", "Sep.", "Okt.", "Nov.", "Dez."};

#define DIGIT_CELL 97 /* the widest digit of font_big */
#define CLOCK_Y    28
#define DATE_Y     176
#define STATUS_Y   268

static void draw_clock(bool ok, const struct tm *tm)
{
	char t[8];
	if (ok) snprintf(t, sizeof t, "%02d:%02d", tm->tm_hour, tm->tm_min);
	else strcpy(t, "--:--");
	const int w = text_w(&font_big, t, DIGIT_CELL);
	draw_text(&font_big, (LCD_W - w) / 2, CLOCK_Y, t, ok ? FG : GREY, BG, DIGIT_CELL);
	char d[48];
	if (ok) snprintf(d, sizeof d, "%s %d. %s %d", WDAY[tm->tm_wday], tm->tm_mday, MONTH[tm->tm_mon], tm->tm_year + 1900);
	else strcpy(d, "Uhrzeit kommt von der Basis");
	draw_line(ok ? &font_med : &font_small, DATE_Y, font_med.h, d, ok ? ACCENT : GREY);
}

static void draw_caller(const struct ui_state *st)
{
	const char *num = st->number[0] ? st->number : st->withheld ? "Rufnummer unterdrückt" : "Unbekannt";
	if (st->name[0]) {
		draw_line(&font_med, 128, font_med.h, st->name, FG);
		draw_line(&font_med, 188, font_med.h, num, ACCENT);
	} else {
		draw_line(&font_med, 156, font_med.h, num, st->number[0] ? FG : GREY);
	}
}

static void ui_task(void *arg)
{
	(void)arg;
	BG = rgb565(14, 18, 26);
	FG = rgb565(255, 255, 255);
	GREY = rgb565(140, 150, 165);
	ACCENT = rgb565(90, 200, 250);
	GOLD = rgb565(255, 196, 64);
	lcd_init();
	s_px = lcd_buf();
	const int64_t t0 = esp_timer_get_time();
	bell_draw(18.0f, true); /* the slowest frame of the ringing bell, timed (the clock clears it) */
	ESP_LOGI("ui", "display up, bell frame %u ms, free heap %u, largest block %u",
		 (unsigned)((esp_timer_get_time() - t0) / 1000), (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
		 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
	lcd_fill(0, 0, LCD_W, LCD_H, BG);
	lcd_backlight(100);

	struct ui_state cur, prev;
	memset(&prev, 0, sizeof prev);
	bool first = true, bell_still = false, clock_ok = false;
	int clock_key = -1, ring_sec = -1;
	int64_t ring_t0 = 0;
	char status_shown[sizeof cur.status] = "";
	for (;;) {
		portENTER_CRITICAL(&s_mux);
		cur = s_st;
		portEXIT_CRITICAL(&s_mux);
		const bool redraw = first || cur.call != prev.call || (cur.call && cur.call_gen != prev.call_gen);
		const int64_t now = esp_timer_get_time();
		if (cur.call) {
			if (redraw) {
				lcd_fill(0, 0, LCD_W, LCD_H, BG);
				draw_caller(&cur);
				ring_t0 = now;
				ring_sec = -1;
				bell_still = false;
			}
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
				snprintf(b, sizeof b, "Eingehender Anruf  %d:%02d", sec / 60, sec % 60);
				draw_line(&font_small, STATUS_Y, font_small.h + 8, b, GREY);
				ring_sec = sec;
			}
			vTaskDelay(pdMS_TO_TICKS(30));
		} else {
			if (redraw) {
				lcd_fill(0, 0, LCD_W, LCD_H, BG);
				clock_key = -1;
				status_shown[0] = 1; /* differs from any status: draw it */
				status_shown[1] = 0;
			}
			const time_t tt = time(NULL);
			struct tm tm;
			gmtime_r(&tt, &tm); /* the system clock holds local time (set from the base's <<TIME-DATE>>) */
			const int key = cur.time_ok ? tm.tm_yday * 1440 + tm.tm_hour * 60 + tm.tm_min : -2;
			if (key != clock_key) {
				if (cur.time_ok != clock_ok) lcd_fill(0, CLOCK_Y, LCD_W, font_big.h, BG); /* "--:--" is narrower */
				draw_clock(cur.time_ok, &tm);
				clock_key = key;
				clock_ok = cur.time_ok;
			}
			if (strcmp(cur.status, status_shown)) {
				draw_line(&font_small, STATUS_Y, font_small.h + 8, cur.status, GREY);
				copy(status_shown, sizeof status_shown, cur.status);
			}
			vTaskDelay(pdMS_TO_TICKS(200));
		}
		prev = cur;
		first = false;
	}
}

void ui_start(void)
{
	/* core 0, below the log task: the DECT task owns core 1, the bus interrupt lands on this core */
	xTaskCreatePinnedToCore(ui_task, "ui", 6144, NULL, 1, NULL, 0);
}
