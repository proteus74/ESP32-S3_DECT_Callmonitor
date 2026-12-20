/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NWK layer, PT side: see dect_nwk_pt.h. Written from EN 300 175-5 / EN 300 444, as the mirror image of the FT
 * side in dect_nwk.c. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "dect_auth.h"
#include "dect_nwk_pt.h"

static void logf_(struct nwk_pt *n, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void logf_(struct nwk_pt *n, const char *fmt, ...)
{
	if (!n->cfg.log) return;
	char b[2 * NWK_MSG_MAX + 80];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof b, fmt, ap);
	va_end(ap);
	n->cfg.log(n->cfg.ctx, b);
}

static const char *hex(char *out, size_t cap, const uint8_t *v, unsigned len)
{
	size_t o = 0;
	out[0] = 0;
	for (unsigned i = 0; i < len && o + 3 < cap; i++) o += (size_t)snprintf(out + o, cap - o, "%02x", v[i]);
	return out;
}

const char *nwk_pt_state_name(enum nwk_pt_state s)
{
	static const char *const names[] = {"idle", "wait KEY-ALLOCATE", "wait AUTHENTICATION-REPLY",
					    "wait ACCESS-RIGHTS-ACCEPT", "wait LOCATE-ACCEPT", "wait CC-SETUP", "ringing",
					    "wait CC-RELEASE-COM", "wait ACCESS-RIGHTS-TERMINATE-ACCEPT", "done", "FAILED"};
	return (unsigned)s < sizeof names / sizeof names[0] ? names[s] : "?";
}

void nwk_pt_init(struct nwk_pt *n, const struct nwk_pt_cfg *cfg)
{
	memset(n, 0, sizeof(*n));
	n->cfg = *cfg;
	n->ft_release = -1;
	n->signal = -1;
	n->missed = -1;
}

/* ---- message building */
struct mb {
	uint8_t b[NWK_MSG_MAX];
	unsigned n;
};

/* to_originator: the transaction is the FT's (TI flag 1); else our own (flag 0) */
static void mb_start_pd(struct mb *m, bool to_originator, uint8_t ti, uint8_t pd, uint8_t type)
{
	m->b[0] = (uint8_t)((to_originator ? 0x80 : 0) | (ti & 7u) << 4 | pd);
	m->b[1] = type;
	m->n = 2;
}

static void mb_start(struct mb *m, bool to_originator, uint8_t ti, uint8_t type)
{
	mb_start_pd(m, to_originator, ti, NWK_PD_MM, type);
}

static void mb_ie(struct mb *m, uint8_t id, const uint8_t *v, unsigned len)
{
	if (m->n + 2 + len > NWK_MSG_MAX) return;
	m->b[m->n++] = id;
	m->b[m->n++] = (uint8_t)len;
	if (len) memcpy(m->b + m->n, v, len);
	m->n += len;
}

static void mb_raw(struct mb *m, const uint8_t *v, unsigned len)
{
	if (m->n + len > NWK_MSG_MAX) return;
	memcpy(m->b + m->n, v, len);
	m->n += len;
}

/* <<PORTABLE-IDENTITY>>: type IPUI, 40 bits */
static void mb_ipui(struct mb *m, const struct nwk_pt *n)
{
	uint8_t v[7] = {0x80, 0x80 | 40};
	memcpy(v + 2, n->cfg.ipui, 5);
	mb_ie(m, IE_PORTABLE_IDENTITY, v, sizeof v);
}

static void send(struct nwk_pt *n, const struct mb *m, const char *what)
{
	char h[2 * NWK_MSG_MAX + 1];
	logf_(n, "nwk -> %s %s", what, hex(h, sizeof h, m->b, m->n));
	n->n_tx++;
	if (n->cfg.send) n->cfg.send(n->cfg.ctx, m->b, m->n);
}

static void fail(struct nwk_pt *n, const char *why)
{
	n->state = PT_FAILED;
	logf_(n, "nwk: FAILED: %s", why);
}

/* ---- our procedures */
void nwk_pt_access_rights(struct nwk_pt *n)
{
	struct mb m;
	mb_start(&m, false, 0, MM_ACCESS_RIGHTS_REQ);
	mb_ipui(&m, n);
	/* DSAA; key type AC (4), key number 8 (bound to the IPUI/PARK pair); no cipher key */
	const uint8_t at[3] = {0x01, 0x48, 0x00};
	mb_ie(&m, IE_AUTH_TYPE, at, sizeof at);
	mb_raw(&m, n->cfg.extra, n->cfg.extra_len);
	send(n, &m, "ACCESS-RIGHTS-REQUEST");
	n->state = PT_WAIT_KEY_ALLOC;
}

void nwk_pt_locate(struct nwk_pt *n)
{
	struct mb m;
	mb_start(&m, false, 0, MM_LOCATE_REQUEST);
	mb_ipui(&m, n);
	if (n->park_len) mb_ie(&m, IE_FIXED_IDENTITY, n->park, n->park_len);
	if (n->la_len) mb_ie(&m, IE_LOCATION_AREA, n->la, n->la_len);
	mb_raw(&m, n->cfg.extra, n->cfg.extra_len);
	send(n, &m, "LOCATE-REQUEST");
	n->state = PT_WAIT_LOCATE;
}

void nwk_pt_terminate(struct nwk_pt *n)
{
	struct mb m;
	mb_start(&m, false, 0, MM_AR_TERMINATE_REQ);
	mb_ipui(&m, n);
	if (n->park_len) mb_ie(&m, IE_FIXED_IDENTITY, n->park, n->park_len);
	send(n, &m, "ACCESS-RIGHTS-TERMINATE-REQUEST");
	n->state = PT_WAIT_TERMINATE;
}

void nwk_pt_page_response(struct nwk_pt *n)
{
	struct mb m;
	mb_start_pd(&m, false, 0, NWK_PD_LCE, LCE_PAGE_RESPONSE);
	mb_ipui(&m, n);
	if (n->park_len) mb_ie(&m, IE_FIXED_IDENTITY, n->park, n->park_len);
	send(n, &m, "LCE-PAGE-RESPONSE");
	n->state = PT_WAIT_SETUP;
}

bool nwk_pt_hangup(struct nwk_pt *n)
{
	if (n->state != PT_RINGING) return false;
	/* the call is the FT's transaction: TI flag 1; release reason "normal" (double octet IE) */
	struct mb m;
	mb_start_pd(&m, true, n->cc_ti, NWK_PD_CC, CC_RELEASE);
	const uint8_t rr[2] = {IE_RELEASE_REASON, 0x00};
	mb_raw(&m, rr, sizeof rr);
	send(n, &m, "CC-RELEASE (call rejected)");
	n->state = PT_RELEASING;
	return true;
}

/* ---- messages from the FT */
/* <<CALLING-PARTY-NUMBER>>: octet 3 type/plan (bit 8 0: octet 3a, presentation bits 7-6 / screening, follows), then
 * the digits. <<CALLING-PARTY-NAME>>: octet 3 presentation bits 7-6, alphabet bits 5-3 (0: DECT standard, Latin-1
 * above 0x7f; 1: UTF-8), screening, then the characters. The text goes out as UTF-8. */
/* One printable DECT character (0x20 and up) as UTF-8 at out + o (room for 2): Latin-1 above 0x9f. */
static size_t put_char(char *out, size_t o, uint8_t ch)
{
	if (ch < 0x7f) out[o++] = (char)ch;
	else if (ch >= 0xa0) out[o++] = (char)(0xc0 | ch >> 6), out[o++] = (char)(0x80 | (ch & 0x3f));
	else out[o++] = '?';
	return o;
}

static void ie_text(char *out, size_t cap, const uint8_t *v, unsigned l, bool number)
{
	const unsigned i0 = number && l && !(v[0] & 0x80) ? 2 : 1;
	const bool utf8 = !number && l && ((v[0] >> 2) & 7) == 1;
	size_t o = 0;
	for (unsigned i = i0; i < l && o + 2 < cap; i++) {
		const uint8_t ch = v[i];
		if (ch >= 0x80 && utf8) out[o++] = (char)ch;
		else o = put_char(out, o, ch < 0x20 ? '?' : ch);
	}
	out[o] = 0;
}

/* <<MULTI-DISPLAY>>: 0x0a / 0x0d start a new line (lines joined with " | "), the other control codes (clear display,
 * cursor moves, flash) are dropped. */
static void display_text(char *out, size_t cap, const uint8_t *v, unsigned l)
{
	size_t o = 0;
	bool sep = false;
	for (unsigned i = 0; i < l && o + 6 < cap; i++) {
		const uint8_t ch = v[i];
		if (ch == 0x0a || ch == 0x0d) {
			sep = o > 0;
		} else if (ch >= 0x20) {
			if (sep) memcpy(out + o, " | ", 3), o += 3, sep = false;
			o = put_char(out, o, ch);
		}
	}
	out[o] = 0;
}

const char *nwk_signal_name(int s, char *b, size_t cap)
{
	static const char *const tone[] = {"dial", "ring-back", "intercept", "network congestion", "busy", "confirm",
					   "answer", "call waiting", "off-hook warning"};
	if (s >= 0 && s <= 8) snprintf(b, cap, "%s tone on", tone[s]);
	else if (s == 0x09) snprintf(b, cap, "negative acknowledgement tone");
	else if (s == 0x3f) snprintf(b, cap, "tones off");
	else if (s >= 0x40 && s <= 0x47) snprintf(b, cap, "alerting on, pattern %d", s - 0x40);
	else if (s == 0x48) snprintf(b, cap, "alerting on, continuous");
	else if (s == 0x4f) snprintf(b, cap, "alerting off");
	else snprintf(b, cap, "%02x (unknown)", s & 0xff);
	return b;
}

/* A double octet IE (Ex yy): yy, -1 if there is none */
static int ie2(const uint8_t *msg, unsigned len, uint8_t id)
{
	for (unsigned i = 2; i < len;) {
		const uint8_t c = msg[i];
		if (c == id && i + 1 < len) return msg[i + 1];
		if (c & 0x80) i += (c & 0xf0) == 0xe0 ? 2 : 1;
		else if (i + 1 < len) i += 2u + msg[i + 1];
		else break;
	}
	return -1;
}

/* <<RELEASE-REASON>>, 0x100 if there is none */
static int release_reason(const uint8_t *msg, unsigned len)
{
	const int r = ie2(msg, len, IE_RELEASE_REASON);
	return r < 0 ? 0x100 : r;
}

/* <<CALLING-PARTY-NUMBER>> / <<CALLING-PARTY-NAME>> of a CC-SETUP or CC-INFO, where present: kept, caller_new set
 * when one changed (a CAT-iq FP may send the name only in a CC-INFO after the CC-SETUP) */
static void cc_caller(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	char t[sizeof n->caller_name];
	const uint8_t *v = nwk_ie(msg, len, IE_CALLING_NUMBER, &l);
	if (v) {
		n->caller_withheld = l >= 2 && !(v[0] & 0x80) && ((v[1] >> 5) & 3) == 1;
		ie_text(t, sizeof n->caller, v, l, true);
		if (strcmp(t, n->caller)) strcpy(n->caller, t), n->caller_new = true;
	}
	v = nwk_ie(msg, len, IE_CALLING_NAME, &l);
	if (v) {
		ie_text(t, sizeof t, v, l, false);
		if (strcmp(t, n->caller_name)) strcpy(n->caller_name, t), n->caller_new = true;
	}
}

/* <<SIGNAL>> and <<MULTI-DISPLAY>> of a CC-SETUP or CC-INFO: kept, logged */
static void cc_signal_display(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	char b[48], t[sizeof n->display];
	const int s = ie2(msg, len, IE_SIGNAL);
	if (s >= 0) {
		n->signal = s;
		logf_(n, "nwk: signal %02x: %s", s, nwk_signal_name(s, b, sizeof b));
	}
	unsigned l;
	const uint8_t *v = nwk_ie(msg, len, IE_MULTI_DISPLAY, &l);
	if (!v) return;
	display_text(t, sizeof t, v, l);
	logf_(n, "nwk: display \"%s\"", t);
	if (strcmp(t, n->display)) {
		strcpy(n->display, t);
		n->display_new = true;
	}
}

static void rx_cc(struct nwk_pt *n, const uint8_t *msg, unsigned len, uint8_t ti, bool ti_flag)
{
	char h[2 * NWK_MSG_MAX + 1];
	const uint8_t type = msg[1];
	struct mb m;
	switch (type) {
	case CC_SETUP: {
		if (ti_flag) break; /* a SETUP comes from the call's originator: TI flag 0 */
		if (n->state != PT_WAIT_SETUP) {
			logf_(n, "nwk <- CC-SETUP ti %u while %s: ignored", ti, nwk_pt_state_name(n->state));
			return;
		}
		n->caller[0] = n->caller_name[0] = 0;
		n->caller_withheld = false;
		cc_caller(n, msg, len);
		n->caller_new = false; /* the application shows the caller of the setup anyway */
		n->call_setup = true;
		logf_(n, "nwk <- CC-SETUP ti %u %s", ti, hex(h, sizeof h, msg, len));
		logf_(n, "nwk: CALL from \"%s\"%s%s%s", n->caller[0] ? n->caller : "(no number)",
		      n->caller_name[0] ? " name \"" : "", n->caller_name, n->caller_name[0] ? "\"" : "");
		cc_signal_display(n, msg, len);
		/* ring: the call stays the FT's transaction, so our messages carry TI flag 1 (a real handset: 83 01) */
		n->cc_ti = ti;
		mb_start_pd(&m, true, ti, NWK_PD_CC, CC_ALERTING);
		send(n, &m, "CC-ALERTING (ringing)");
		n->state = PT_RINGING;
		return;
	}
	case CC_INFO:
		/* while it rings a FRITZ!Box sends the ring cadence (SIGNAL alerting on / off) and the caller for the display */
		logf_(n, "nwk <- CC-INFO %s", hex(h, sizeof h, msg, len));
		cc_caller(n, msg, len);
		if (n->caller_new)
			logf_(n, "nwk: caller now \"%s\"%s%s%s", n->caller[0] ? n->caller : "(no number)",
			      n->caller_name[0] ? " name \"" : "", n->caller_name, n->caller_name[0] ? "\"" : "");
		cc_signal_display(n, msg, len);
		return;
	case CC_RELEASE:
		n->ft_release = release_reason(msg, len);
		logf_(n, "nwk <- CC-RELEASE %s", hex(h, sizeof h, msg, len));
		mb_start_pd(&m, !ti_flag, ti, NWK_PD_CC, CC_RELEASE_COM);
		send(n, &m, "CC-RELEASE-COM");
		n->state = PT_DONE;
		return;
	case CC_RELEASE_COM:
		/* the answer to our CC-RELEASE; or the FT ends the call with it directly */
		if (n->state != PT_RELEASING) n->ft_release = release_reason(msg, len);
		logf_(n, "nwk <- CC-RELEASE-COM %s", hex(h, sizeof h, msg, len));
		n->state = PT_DONE;
		return;
	default:
		break;
	}
	n->n_unknown++;
	logf_(n, "nwk <- CC %02x (not handled): %s", type, hex(h, sizeof h, msg, len));
}

static void key_k_ac(const struct nwk_pt *n, uint8_t k[16])
{
	uint8_t ac[4];
	dect_pin_to_ac(n->cfg.pin, ac);
	dect_auth_b1(ac, 4, k);
}

/* {KEY-ALLOCATE}: RAND_F and RS from the FT. We prove we know the AC with RES1 = A12(A11(K(AC), RS), RAND_F) and
 * challenge the FT with RAND_P in {AUTHENTICATION-REQUEST}. */
static void rx_key_allocate(struct nwk_pt *n, const uint8_t *msg, unsigned len, uint8_t ti)
{
	unsigned lr, ls, la;
	const uint8_t *rand_f = nwk_ie(msg, len, IE_RAND, &lr), *rs = nwk_ie(msg, len, IE_RS, &ls);
	const uint8_t *al = nwk_ie(msg, len, IE_ALLOCATION_TYPE, &la);
	if (!rand_f || lr != 8 || !rs || ls != 8) {
		fail(n, "KEY-ALLOCATE without RAND / RS");
		return;
	}
	logf_(n, "nwk <- KEY-ALLOCATE alloc %02x %02x", al && la > 0 ? al[0] : 0, al && la > 1 ? al[1] : 0);
	uint8_t k[16], ks[16], res1[4];
	memcpy(n->rs, rs, 8);
	key_k_ac(n, k);
	dect_auth_a11(k, rs, ks);
	dect_auth_a12(ks, rand_f, NULL, res1);
	dect_auth_a21(k, rs, n->uak_new); /* KS' = the UAK, once the FT has shown it knows the AC too */
	n->cfg.rand(n->cfg.ctx, n->rand_p, 8);
	struct mb m;
	mb_start(&m, true, ti, MM_AUTH_REQUEST);
	const uint8_t at[3] = {0x01, 0x48, 0x00};
	mb_ie(&m, IE_AUTH_TYPE, at, sizeof at);
	mb_ie(&m, IE_RAND, n->rand_p, 8);
	mb_ie(&m, IE_RES, res1, 4);
	send(n, &m, "AUTHENTICATION-REQUEST (RES1)");
	n->state = PT_WAIT_AUTH_REPLY;
}

/* {AUTHENTICATION-REPLY} in key allocation: RES2 = A22(KS', RAND_P) */
static void rx_auth_reply(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	const uint8_t *res2 = nwk_ie(msg, len, IE_RES, &l);
	uint8_t x[4];
	if (n->state != PT_WAIT_AUTH_REPLY || !res2 || l != 4) {
		logf_(n, "nwk <- AUTHENTICATION-REPLY not expected or malformed (state %s)", nwk_pt_state_name(n->state));
		return;
	}
	dect_auth_a22(n->uak_new, n->rand_p, x);
	const bool ok = !memcmp(x, res2, 4);
	logf_(n, "nwk <- AUTHENTICATION-REPLY res2 %02x%02x%02x%02x %s (expected %02x%02x%02x%02x)", res2[0], res2[1],
	      res2[2], res2[3], ok ? "MATCHES" : "WRONG", x[0], x[1], x[2], x[3]);
	if (!ok) {
		struct mb m;
		mb_start(&m, true, (msg[0] >> 4) & 7u, MM_AUTH_REJECT);
		send(n, &m, "AUTHENTICATION-REJECT");
		fail(n, "the base answered with another AC: wrong PIN?");
		return;
	}
	memcpy(n->uak, n->uak_new, 16);
	n->have_uak = true;
	char h[40];
	logf_(n, "nwk: key allocation done, UAK %s", hex(h, sizeof h, n->uak, 16));
	n->state = PT_WAIT_AR_ACCEPT;
}

static void rx_access_rights_accept(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	char h[2 * NWK_MSG_MAX + 1];
	const uint8_t *v = nwk_ie(msg, len, IE_FIXED_IDENTITY, &l);
	if (v && l <= sizeof n->park) memcpy(n->park, v, l), n->park_len = l;
	v = nwk_ie(msg, len, IE_LOCATION_AREA, &l);
	if (v && l <= sizeof n->la) memcpy(n->la, v, l), n->la_len = l;
	n->registered = true;
	logf_(n, "nwk <- ACCESS-RIGHTS-ACCEPT %s", hex(h, sizeof h, msg, len));
	logf_(n, "nwk: REGISTERED, PARK %s%s", hex(h, sizeof h, n->park, n->park_len),
	      n->have_uak ? ", with a UAK" : " (no key allocation: no UAK)");
	if (n->cfg.auto_locate) nwk_pt_locate(n);
	else n->state = PT_DONE;
}

/* {AUTHENTICATION-REQUEST} from the FT: it authenticates us. RES1 = A12(A11(K, RS), RAND_F), K from the UAK (or the
 * AC, if the FT asks for that key). */
static void rx_auth_request(struct nwk_pt *n, const uint8_t *msg, unsigned len, uint8_t ti)
{
	unsigned lr, ls, la;
	const uint8_t *rand_f = nwk_ie(msg, len, IE_RAND, &lr), *rs = nwk_ie(msg, len, IE_RS, &ls);
	const uint8_t *at = nwk_ie(msg, len, IE_AUTH_TYPE, &la);
	const unsigned keytype = at && la > 1 ? at[1] >> 4 : 1;
	logf_(n, "nwk <- AUTHENTICATION-REQUEST auth %02x %02x %02x", at && la > 0 ? at[0] : 0, at && la > 1 ? at[1] : 0,
	      at && la > 2 ? at[2] : 0);
	struct mb m;
	if (!rand_f || lr != 8 || !rs || ls != 8 || (keytype == 1 && !n->have_uak)) {
		mb_start(&m, true, ti, MM_AUTH_REJECT);
		send(n, &m, "AUTHENTICATION-REJECT (no key / malformed)");
		return;
	}
	uint8_t k[16], ks[16], res1[4];
	if (keytype == 4) key_k_ac(n, k);
	else dect_auth_b1(n->uak, 16, k);
	dect_auth_a11(k, rs, ks);
	dect_auth_a12(ks, rand_f, n->dck, res1);
	n->have_dck = true;
	mb_start(&m, true, ti, MM_AUTH_REPLY);
	mb_ie(&m, IE_RES, res1, 4);
	send(n, &m, "AUTHENTICATION-REPLY");
}

static void rx_locate_accept(struct nwk_pt *n, const uint8_t *msg, unsigned len, uint8_t ti)
{
	unsigned l;
	char h[2 * NWK_MSG_MAX + 1];
	logf_(n, "nwk <- LOCATE-ACCEPT %s", hex(h, sizeof h, msg, len));
	const uint8_t *v = nwk_ie(msg, len, IE_PORTABLE_IDENTITY, &l);
	n->tpui_len = 0;
	if (v && l && l <= sizeof n->tpui) {
		memcpy(n->tpui, v, l);
		n->tpui_len = l;
		logf_(n, "nwk: assigned TPUI %s", hex(h, sizeof h, v, l));
		struct mb m;
		mb_start(&m, false, ti, MM_TEMP_ID_ASSIGN_ACK2);
		send(n, &m, "TEMPORARY-IDENTITY-ASSIGN-ACK");
	}
	v = nwk_ie(msg, len, IE_LOCATION_AREA, &l);
	if (v && l <= sizeof n->la) memcpy(n->la, v, l), n->la_len = l;
	n->located = true;
	n->state = PT_DONE;
	logf_(n, "nwk: LOCATED (location registration done)");
}

static int bcd(uint8_t b)
{
	return (b >> 4) * 10 + (b & 15);
}

/* <<TIME-DATE>> in any message (the base's date and time come in a CISS {FACILITY}, TS 102 527-3 7.4.2): octet 3
 * coding (bits 8-7: 01 time, 10 date, 11 both) + interpretation (0: the current time), then BCD year, month, day,
 * hour, minute, second, time zone (quarter hours, bit 8: negative). */
static void time_ie(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	const uint8_t *v = nwk_ie(msg, len, IE_TIME_DATE, &l);
	if (!v || !l) return;
	const unsigned coding = v[0] >> 6, interp = v[0] & 0x3f;
	if (coding != 3 || interp != 0 || l < 8) {
		logf_(n, "nwk: time/date with coding %u interpretation %u (%u octets): not used", coding, interp, l);
		return;
	}
	n->time.year = 2000 + bcd(v[1]);
	n->time.mon = bcd(v[2]);
	n->time.day = bcd(v[3]);
	n->time.hour = bcd(v[4]);
	n->time.min = bcd(v[5]);
	n->time.sec = bcd(v[6]);
	n->time.tz_q = (v[7] & 0x80 ? -1 : 1) * bcd(v[7] & 0x7f);
	const bool ok = n->time.mon >= 1 && n->time.mon <= 12 && n->time.day >= 1 && n->time.day <= 31 &&
			n->time.hour < 24 && n->time.min < 60 && n->time.sec < 61;
	logf_(n, "nwk: time/date %04d-%02d-%02d %02d:%02d:%02d, zone %+d min%s", n->time.year, n->time.mon, n->time.day,
	      n->time.hour, n->time.min, n->time.sec, n->time.tz_q * 15, ok ? "" : " (invalid: not used)");
	if (ok) n->time_new = true;
}

/* <<EVENTS-NOTIFICATION>>: per event one octet <Event type>, one octet <Event subtype>, then <Event multiplicity> in
 * octets of 7 bits up to one with bit 8 set. Seen from a FRITZ!Box: 01 82 81 03 81 81 = missed call, subtype 2 (count
 * changed), 1; list change, missed calls list, 1. */
static void events_ie(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	const uint8_t *v = nwk_ie(msg, len, IE_EVENTS_NOTIFICATION, &l);
	if (!v) return;
	static const char *const tn[] = {"message waiting", "missed call", "web content", "list change", "?"};
	for (unsigned i = 0; i + 2 < l;) {
		const unsigned type = v[i++] & 0x7fu, sub = v[i++] & 0x7fu;
		unsigned mult = 0;
		do mult = mult << 7 | (v[i] & 0x7fu);
		while (!(v[i++] & 0x80) && i < l);
		logf_(n, "nwk: event %s (type %u, subtype %u), count %u", tn[type < 4 ? type : 4], type, sub, mult);
		if (type == EV_MISSED_CALL) {
			n->missed = (int)mult;
			n->missed_sub = (int)sub;
			n->missed_new = true;
		}
	}
}

void nwk_pt_rx(struct nwk_pt *n, const uint8_t *msg, unsigned len)
{
	char h[2 * NWK_MSG_MAX + 1];
	n->n_rx++;
	if (len < 2) return;
	const uint8_t pd = msg[0] & 0x0f, ti = (msg[0] >> 4) & 7u, type = msg[1];
	unsigned l;
	const uint8_t *rr = nwk_ie(msg, len, IE_REJECT_REASON, &l);
	if (rr && l) n->reject = rr[0];
	time_ie(n, msg, len);
	if (pd == NWK_PD_CC) {
		rx_cc(n, msg, len, ti, msg[0] & 0x80);
		return;
	}
	if (pd == NWK_PD_CISS && type == CISS_FACILITY) {
		logf_(n, "nwk <- FACILITY %s", hex(h, sizeof h, msg, len));
		n->n_facility++;
		events_ie(n, msg, len);
		return;
	}
	if (pd == NWK_PD_LCE && type == LCE_PAGE_REJECT) {
		logf_(n, "nwk <- LCE-PAGE-REJECT %s", hex(h, sizeof h, msg, len));
		fail(n, "page response rejected");
		return;
	}
	if (pd != NWK_PD_MM) {
		n->n_unknown++;
		logf_(n, "nwk <- pd %u type %02x (not handled): %s", pd, type, hex(h, sizeof h, msg, len));
		return;
	}
	struct mb m;
	switch (type) {
	case MM_KEY_ALLOCATE:
		rx_key_allocate(n, msg, len, ti);
		break;
	case MM_AUTH_REPLY:
		rx_auth_reply(n, msg, len);
		break;
	case MM_AUTH_REQUEST:
		rx_auth_request(n, msg, len, ti);
		break;
	case MM_AUTH_REJECT:
		logf_(n, "nwk <- AUTHENTICATION-REJECT %s", hex(h, sizeof h, msg, len));
		fail(n, "authentication rejected (wrong PIN?)");
		break;
	case MM_ACCESS_RIGHTS_ACCEPT:
		rx_access_rights_accept(n, msg, len);
		break;
	case MM_ACCESS_RIGHTS_REJECT:
		logf_(n, "nwk <- ACCESS-RIGHTS-REJECT %s (reject reason %02x)", hex(h, sizeof h, msg, len), n->reject);
		fail(n, "access rights rejected (registration not open?)");
		break;
	case MM_LOCATE_ACCEPT:
		rx_locate_accept(n, msg, len, ti);
		break;
	case MM_LOCATE_REJECT:
		logf_(n, "nwk <- LOCATE-REJECT %s (reject reason %02x)", hex(h, sizeof h, msg, len), n->reject);
		fail(n, "locate rejected");
		break;
	case MM_CIPHER_REQUEST:
		/* no DSC cipher here */
		logf_(n, "nwk <- CIPHER-REQUEST %s", hex(h, sizeof h, msg, len));
		mb_start(&m, true, ti, MM_CIPHER_REJECT);
		send(n, &m, "CIPHER-REJECT (no cipher implemented)");
		break;
	case MM_IDENTITY_REQUEST:
		logf_(n, "nwk <- IDENTITY-REQUEST %s", hex(h, sizeof h, msg, len));
		mb_start(&m, true, ti, MM_IDENTITY_REPLY);
		mb_ipui(&m, n);
		send(n, &m, "IDENTITY-REPLY");
		break;
	case MM_AR_TERMINATE_REQ:
		logf_(n, "nwk <- ACCESS-RIGHTS-TERMINATE-REQUEST %s", hex(h, sizeof h, msg, len));
		mb_start(&m, true, ti, MM_AR_TERMINATE_ACCEPT);
		send(n, &m, "ACCESS-RIGHTS-TERMINATE-ACCEPT");
		n->registered = n->located = false;
		n->terminated = true;
		break;
	case MM_AR_TERMINATE_ACCEPT:
		logf_(n, "nwk <- ACCESS-RIGHTS-TERMINATE-ACCEPT %s", hex(h, sizeof h, msg, len));
		n->registered = n->located = false;
		n->terminated = true;
		n->state = PT_DONE;
		break;
	case MM_AR_TERMINATE_REJECT:
		logf_(n, "nwk <- ACCESS-RIGHTS-TERMINATE-REJECT %s (reject reason %02x)", hex(h, sizeof h, msg, len), n->reject);
		fail(n, "access rights termination rejected");
		break;
	default:
		n->n_unknown++;
		logf_(n, "nwk <- MM %02x (not handled): %s", type, hex(h, sizeof h, msg, len));
		break;
	}
}
