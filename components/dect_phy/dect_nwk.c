/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>

#include "dect_auth.h"
#include "dect_nwk.h"

static void logf_(struct nwk_ft *n, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#include <stdarg.h>
static void logf_(struct nwk_ft *n, const char *fmt, ...)
{
	if (!n->cfg.log) return;
	char b[160];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof b, fmt, ap);
	va_end(ap);
	n->cfg.log(n->cfg.ctx, b);
}

static void hex(char *out, size_t cap, const uint8_t *v, unsigned len)
{
	size_t o = 0;
	out[0] = 0;
	for (unsigned i = 0; i < len && o + 3 < cap; i++) o += (size_t)snprintf(out + o, cap - o, "%02x", v[i]);
}

const uint8_t *nwk_ie(const uint8_t *msg, unsigned len, uint8_t id, unsigned *ie_len)
{
	unsigned i = 2;
	while (i < len) {
		const uint8_t c = msg[i];
		if (c & 0x80) {
			/* fixed length: one octet, or two for the double octet set 1110xxxx */
			i += (c & 0xf0) == 0xe0 ? 2 : 1;
			continue;
		}
		if (i + 1 >= len) break;
		const unsigned l = msg[i + 1];
		if (i + 2 + l > len) break;
		if (c == id) {
			*ie_len = l;
			return msg + i + 2;
		}
		i += 2 + l;
	}
	return NULL;
}

void nwk_ft_init(struct nwk_ft *n, const struct nwk_ft_cfg *cfg)
{
	memset(n, 0, sizeof(*n));
	n->cfg = *cfg;
}

/* ---- message building */
struct mb {
	uint8_t b[NWK_MSG_MAX];
	unsigned n;
};

static void mb_start(struct mb *m, bool to_originator, uint8_t ti, uint8_t pd, uint8_t type)
{
	m->b[0] = (uint8_t)((to_originator ? 0x80 : 0) | (ti & 7u) << 4 | pd);
	m->b[1] = type;
	m->n = 2;
}

static void mb_ie(struct mb *m, uint8_t id, const uint8_t *v, unsigned len)
{
	if (m->n + 2 + len > NWK_MSG_MAX) return;
	m->b[m->n++] = id;
	m->b[m->n++] = (uint8_t)len;
	if (len) memcpy(m->b + m->n, v, len);
	m->n += len;
}

/* <<FIXED-IDENTITY>> PARK A {36}: type PARK, length 1 + PLI, then 0 + ARC + EMC + FPN (the RFPI without E and RPN) */
static void mb_park(struct mb *m, const struct nwk_ft *n)
{
	const uint64_t ari = n->cfg.rfpi & 0x7ffffffff8ull;
	const uint8_t fixed[7] = {0x80 | 0x20, 0x80 | 37, (uint8_t)(ari >> 32), (uint8_t)(ari >> 24), (uint8_t)(ari >> 16),
				  (uint8_t)(ari >> 8), (uint8_t)ari};
	mb_ie(m, IE_FIXED_IDENTITY, fixed, sizeof fixed);
}

static void mb_byte2(struct mb *m, uint8_t id, uint8_t v)
{
	if (m->n + 2 > NWK_MSG_MAX) return;
	m->b[m->n++] = id;
	m->b[m->n++] = v;
}

static void send(struct nwk_ft *n, const struct mb *m, const char *what)
{
	char h[2 * NWK_MSG_MAX + 1];
	hex(h, sizeof h, m->b, m->n);
	logf_(n, "nwk -> %s %s", what, h);
	n->n_tx++;
	if (n->cfg.send) n->cfg.send(n->cfg.ctx, m->b, m->n);
}

static void key_k_ac(const struct nwk_ft *n, uint8_t k[16])
{
	uint8_t ac[4];
	dect_pin_to_ac(n->cfg.pin, ac);
	dect_auth_b1(ac, 4, k);
}

static void send_access_rights_accept(struct nwk_ft *n)
{
	struct mb m;
	mb_start(&m, true, n->ar_ti, NWK_PD_MM, MM_ACCESS_RIGHTS_ACCEPT);
	mb_ie(&m, IE_PORTABLE_IDENTITY, n->ipui_ie, n->ipui_len);
	mb_park(&m, n);
	const uint8_t la = 0x40 | 31; /* LI type 1 (level only), level 31 */
	mb_ie(&m, IE_LOCATION_AREA, &la, 1);
	if (n->have_uak) {
		/* DSAA; UAK number 8 (bit 4: of the IPUI/PARK pair, as allocated); no cipher key to store (UPC 0) */
		const uint8_t at[3] = {0x01, 0x10 | 0x08, 0x00};
		mb_ie(&m, IE_AUTH_TYPE, at, sizeof at);
	}
	send(n, &m, "ACCESS-RIGHTS-ACCEPT");
	n->state = NWK_REGISTERED;
	char h[64];
	hex(h, sizeof h, n->ipui_ie, n->ipui_len);
	logf_(n, "nwk: registered IPUI %s%s", h, n->have_uak ? " with a UAK" : " (no UAK)");
	if (n->have_uak) {
		hex(h, sizeof h, n->uak, 16);
		logf_(n, "nwk: UAK %s", h);
	}
}

static void rx_access_rights_request(struct nwk_ft *n, const uint8_t *msg, unsigned len, uint8_t ti)
{
	unsigned l;
	const uint8_t *pi = nwk_ie(msg, len, IE_PORTABLE_IDENTITY, &l);
	if (!pi || l > sizeof n->ipui_ie) {
		logf_(n, "nwk: ACCESS-RIGHTS-REQUEST without a usable portable identity");
		return;
	}
	memcpy(n->ipui_ie, pi, l);
	n->ipui_len = l;
	n->ar_ti = ti;
	char h[64];
	hex(h, sizeof h, pi, l);
	unsigned al;
	const uint8_t *at = nwk_ie(msg, len, IE_AUTH_TYPE, &al);
	logf_(n, "nwk <- ACCESS-RIGHTS-REQUEST ti %u ipui %s auth %02x %02x", ti, h, at && al > 0 ? at[0] : 0,
	      at && al > 1 ? at[1] : 0);
	if (!n->cfg.open) {
		struct mb m;
		mb_start(&m, true, ti, NWK_PD_MM, MM_ACCESS_RIGHTS_REJECT);
		send(n, &m, "ACCESS-RIGHTS-REJECT (closed)");
		return;
	}
	if (!n->cfg.key_allocation) {
		send_access_rights_accept(n);
		return;
	}
	/* key allocation: RAND_F, RS; XRES1 = A12(A11(K(AC), RS), RAND_F) */
	n->cfg.rand(n->cfg.ctx, n->rand_f, 8);
	n->cfg.rand(n->cfg.ctx, n->rs, 8);
	uint8_t k[16], ks[16];
	key_k_ac(n, k);
	dect_auth_a11(k, n->rs, ks);
	dect_auth_a12(ks, n->rand_f, NULL, n->xres1);
	struct mb m;
	mb_start(&m, false, 0, NWK_PD_MM, MM_KEY_ALLOCATE); /* our own transaction, TI 0 */
	const uint8_t alloc[2] = {0x01 /* DSAA */, 0x88 /* UAK number 8, AC number 8 */};
	mb_ie(&m, IE_ALLOCATION_TYPE, alloc, 2);
	mb_ie(&m, IE_RAND, n->rand_f, 8);
	mb_ie(&m, IE_RS, n->rs, 8);
	send(n, &m, "KEY-ALLOCATE");
	n->state = NWK_WAIT_AUTH_REQ;
}

static void rx_auth_request(struct nwk_ft *n, const uint8_t *msg, unsigned len)
{
	unsigned lr, ls;
	const uint8_t *rand_p = nwk_ie(msg, len, IE_RAND, &lr), *res1 = nwk_ie(msg, len, IE_RES, &ls);
	if (n->state != NWK_WAIT_AUTH_REQ || !rand_p || lr != 8 || !res1 || ls != 4) {
		logf_(n, "nwk <- AUTHENTICATION-REQUEST not expected or malformed (state %d)", (int)n->state);
		return;
	}
	n->res1_ok = !memcmp(res1, n->xres1, 4);
	logf_(n, "nwk <- AUTHENTICATION-REQUEST res1 %02x%02x%02x%02x %s (expected %02x%02x%02x%02x)", res1[0], res1[1],
	      res1[2], res1[3], n->res1_ok ? "MATCHES" : "WRONG", n->xres1[0], n->xres1[1], n->xres1[2], n->xres1[3]);
	if (!n->res1_ok) {
		/* the PT used another AC (PIN): refuse, as the PT would refuse our RES2 anyway */
		struct mb m;
		mb_start(&m, false, 0, NWK_PD_MM, MM_AUTH_REJECT);
		send(n, &m, "AUTHENTICATION-REJECT");
		mb_start(&m, true, n->ar_ti, NWK_PD_MM, MM_ACCESS_RIGHTS_REJECT);
		send(n, &m, "ACCESS-RIGHTS-REJECT");
		n->state = NWK_IDLE;
		return;
	}
	/* KS' = A21(K(AC), RS) becomes the UAK; RES2 = A22(KS', RAND_P) */
	uint8_t k[16], res2[4];
	key_k_ac(n, k);
	dect_auth_a21(k, n->rs, n->uak);
	dect_auth_a22(n->uak, rand_p, res2);
	n->have_uak = true;
	struct mb m;
	mb_start(&m, false, 0, NWK_PD_MM, MM_AUTH_REPLY);
	mb_ie(&m, IE_RES, res2, 4);
	send(n, &m, "AUTHENTICATION-REPLY");
	send_access_rights_accept(n);
}

static void rx_locate_request(struct nwk_ft *n, const uint8_t *msg, unsigned len, uint8_t ti)
{
	(void)msg;
	(void)len;
	logf_(n, "nwk <- LOCATE-REQUEST ti %u", ti);
	struct mb m;
	mb_start(&m, true, ti, NWK_PD_MM, MM_LOCATE_ACCEPT);
	mb_ie(&m, IE_PORTABLE_IDENTITY, NULL, 0); /* no TPUI assignment: the PT keeps its default TPUI */
	const uint8_t la = 0x40 | 31;
	mb_ie(&m, IE_LOCATION_AREA, &la, 1);
	send(n, &m, "LOCATE-ACCEPT");
	if (n->cfg.event) n->cfg.event(n->cfg.ctx, "located"); /* the PT has a link to us now */
}

static void call_set(struct nwk_ft *n, bool on)
{
	if (n->call_active == on) return;
	n->call_active = on;
	if (n->cfg.call) n->cfg.call(n->cfg.ctx, on);
}

/* Call control, FT side: PT originated calls are connected at once (GAP figure 2), digits are logged. */
static void event(struct nwk_ft *n, const char *text)
{
	if (n->cfg.event) n->cfg.event(n->cfg.ctx, text);
}

/* a message we do not handle: logged, and to the application (which may know what it is) */
static void unhandled(struct nwk_ft *n, const uint8_t *msg, unsigned len, const char *what)
{
	char h[2 * NWK_MSG_MAX + 1], e[2 * NWK_MSG_MAX + 10];
	hex(h, sizeof h, msg, len);
	n->n_unknown++;
	logf_(n, "nwk <- %s (not handled): %s", what, h);
	snprintf(e, sizeof e, "nwk-rx %s", h);
	event(n, e);
}

/* our messages in the call: "to originator" unless we set the call up */
static void cc_start(struct nwk_ft *n, struct mb *m, uint8_t type)
{
	mb_start(m, !n->call_ft_orig, n->call_ti, NWK_PD_CC, type);
}

static void rx_cc(struct nwk_ft *n, const uint8_t *msg, unsigned len, uint8_t ti, bool ti_flag)
{
	const uint8_t type = msg[1];
	struct mb m;
	switch (type) {
	case CC_SETUP:
		if (ti_flag) break; /* a SETUP comes from the call's originator: TI flag 0 */
		n->call_ti = ti;
		n->call_ft_orig = false;
		n->dialled[0] = 0;
		logf_(n, "nwk <- CC-SETUP ti %u", ti);
		{
			char h[2 * NWK_MSG_MAX + 1], e[2 * NWK_MSG_MAX + 8];
			hex(h, sizeof h, msg, len);
			snprintf(e, sizeof e, "setup %s", h);
			event(n, e);
		}
		cc_start(n, &m, CC_CONNECT);
		send(n, &m, "CC-CONNECT");
		call_set(n, true);
		return;
	case CC_ALERTING:
		logf_(n, "nwk <- CC-ALERTING (the PT rings)");
		event(n, "ringing");
		return;
	case CC_CONNECT:
		if (!n->call_ft_orig || !ti_flag) break;
		logf_(n, "nwk <- CC-CONNECT (answered)");
		cc_start(n, &m, CC_CONNECT_ACK);
		send(n, &m, "CC-CONNECT-ACK");
		n->in_pending = false;
		call_set(n, true);
		return;
	case CC_INFO: {
		unsigned l;
		const uint8_t *k = nwk_ie(msg, len, IE_MULTI_KEYPAD, &l);
		if (k) {
			size_t o = strlen(n->dialled);
			for (unsigned i = 0; i < l && o + 1 < sizeof n->dialled; i++) n->dialled[o++] = (char)k[i];
			n->dialled[o] = 0;
		}
		logf_(n, "nwk <- CC-INFO keypad \"%.*s\" (dialled so far \"%s\")", k ? (int)l : 0, k ? (const char *)k : "",
		      n->dialled);
		if (!k) break;
		return;
	}
	case CC_CONNECT_ACK:
		logf_(n, "nwk <- CC-CONNECT-ACK");
		return;
	case CC_RELEASE:
		logf_(n, "nwk <- CC-RELEASE");
		cc_start(n, &m, CC_RELEASE_COM);
		send(n, &m, "CC-RELEASE-COM");
		n->in_pending = false;
		call_set(n, false);
		event(n, "released");
		return;
	case CC_RELEASE_COM:
		logf_(n, "nwk <- CC-RELEASE-COM");
		n->in_pending = false;
		call_set(n, false);
		return;
	default:
		break;
	}
	unhandled(n, msg, len, "CC");
}

/* the paged PT is here: ring it */
static void rx_page_response(struct nwk_ft *n, const uint8_t *msg, unsigned len)
{
	unsigned l;
	const uint8_t *id = nwk_ie(msg, len, IE_PORTABLE_IDENTITY, &l);
	if (id && l <= sizeof n->ipui_ie) memcpy(n->ipui_ie, id, l), n->ipui_len = l;
	if (n->in_pending && n->in_link_only) {
		n->in_pending = false;
		logf_(n, "nwk <- LCE-PAGE-RESPONSE (link only)");
		if (n->cfg.event) n->cfg.event(n->cfg.ctx, "page response");
		return;
	}
	if (!n->in_pending || n->in_setup_sent || !n->ipui_len) {
		logf_(n, "nwk <- LCE-PAGE-RESPONSE (no call waiting)");
		struct mb m;
		mb_start(&m, true, 0, NWK_PD_LCE, LCE_PAGE_REJECT);
		mb_ie(&m, IE_PORTABLE_IDENTITY, n->ipui_ie, n->ipui_len);
		send(n, &m, "LCE-PAGE-REJECT");
		return;
	}
	logf_(n, "nwk <- LCE-PAGE-RESPONSE");
	struct mb m;
	n->call_ft_orig = true;
	n->call_ti = 0;
	n->dialled[0] = 0;
	cc_start(n, &m, CC_SETUP);
	mb_ie(&m, IE_PORTABLE_IDENTITY, n->ipui_ie, n->ipui_len);
	mb_park(&m, n);
	mb_byte2(&m, IE_BASIC_SERVICE, 0x80); /* normal call setup, basic speech (default attributes) */
	if (n->in_raw_len && m.n + n->in_raw_len <= NWK_MSG_MAX) {
		memcpy(m.b + m.n, n->in_raw, n->in_raw_len);
		m.n += n->in_raw_len;
		send(n, &m, "CC-SETUP");
		n->in_setup_sent = true;
		return;
	}
	mb_byte2(&m, IE_SIGNAL, SIGNAL_ALERTING_0);
	const size_t ln = strlen(n->in_number), lm = strlen(n->in_name);
	if (ln) {
		uint8_t v[2 + sizeof n->in_number];
		v[0] = 0x01; /* number type unknown, E.164 plan; octet 3a follows */
		v[1] = 0x80; /* presentation allowed, user provided, not screened */
		memcpy(v + 2, n->in_number, ln);
		mb_ie(&m, IE_CALLING_NUMBER, v, 2 + (unsigned)ln);
	}
	if (lm) {
		uint8_t v[1 + sizeof n->in_name];
		v[0] = 0x00; /* presentation allowed, DECT characters, user provided */
		memcpy(v + 1, n->in_name, lm);
		mb_ie(&m, IE_CALLING_NAME, v, 1 + (unsigned)lm);
	}
	send(n, &m, "CC-SETUP");
	n->in_setup_sent = true;
}

void nwk_ft_incoming(struct nwk_ft *n, const char *number, const char *name)
{
	n->in_pending = true;
	n->in_setup_sent = false;
	n->in_link_only = false;
	n->in_raw_len = 0;
	snprintf(n->in_number, sizeof n->in_number, "%s", number ? number : "");
	snprintf(n->in_name, sizeof n->in_name, "%s", name ? name : "");
}

bool nwk_ft_cc_info(struct nwk_ft *n, const uint8_t *ies, unsigned len)
{
	if ((!n->call_active && !n->in_setup_sent) || len + 2 > NWK_MSG_MAX) return false;
	struct mb m;
	cc_start(n, &m, CC_INFO);
	memcpy(m.b + m.n, ies, len);
	m.n += len;
	send(n, &m, "CC-INFO");
	return true;
}

bool nwk_ft_cc_facility(struct nwk_ft *n, const uint8_t *ies, unsigned len)
{
	if ((!n->call_active && !n->in_setup_sent) || len + 2 > NWK_MSG_MAX) return false;
	struct mb m;
	cc_start(n, &m, CISS_FACILITY);
	memcpy(m.b + m.n, ies, len);
	m.n += len;
	send(n, &m, "FACILITY");
	return true;
}

void nwk_ft_page_link(struct nwk_ft *n)
{
	nwk_ft_incoming(n, "", "");
	n->in_link_only = true;
}

void nwk_ft_incoming_raw(struct nwk_ft *n, const uint8_t *ies, unsigned len)
{
	nwk_ft_incoming(n, "", "");
	n->in_raw_len = len > sizeof n->in_raw ? sizeof n->in_raw : len;
	memcpy(n->in_raw, ies, n->in_raw_len);
}

void nwk_ft_send_raw(struct nwk_ft *n, const uint8_t *msg, unsigned len)
{
	struct mb m;
	if (len > NWK_MSG_MAX) return;
	memcpy(m.b, msg, len);
	m.n = len;
	send(n, &m, "raw");
}

/* FT hangs up: CC-RELEASE with release reason "normal" (double octet IE E2 00); the PT answers RELEASE-COM */
bool nwk_ft_release(struct nwk_ft *n)
{
	if (!n->call_active && !n->in_setup_sent) {
		const bool had = n->in_pending;
		n->in_pending = false;
		return had;
	}
	struct mb m;
	cc_start(n, &m, CC_RELEASE);
	n->in_pending = false;
	n->in_setup_sent = false;
	m.b[m.n++] = 0xe2;
	m.b[m.n++] = 0x00;
	send(n, &m, "CC-RELEASE");
	call_set(n, false);
	return true;
}

void nwk_ft_rx(struct nwk_ft *n, const uint8_t *msg, unsigned len)
{
	char h[2 * NWK_MSG_MAX + 1];
	hex(h, sizeof h, msg, len);
	n->n_rx++;
	if (len < 2) return;
	const uint8_t pd = msg[0] & 0x0f, ti = (msg[0] >> 4) & 7u, type = msg[1];
	if (pd == NWK_PD_CC) {
		rx_cc(n, msg, len, ti, (msg[0] & 0x80) != 0);
		return;
	}
	if (pd == NWK_PD_LCE && type == LCE_PAGE_RESPONSE) {
		rx_page_response(n, msg, len);
		return;
	}
	if (pd != NWK_PD_MM) {
		unhandled(n, msg, len, "pd/type");
		return;
	}
	switch (type) {
	case MM_ACCESS_RIGHTS_REQ:
		rx_access_rights_request(n, msg, len, ti);
		break;
	case MM_AUTH_REQUEST:
		rx_auth_request(n, msg, len);
		break;
	case MM_AUTH_REJECT:
		logf_(n, "nwk <- AUTHENTICATION-REJECT: %s", h);
		n->state = NWK_IDLE;
		break;
	case MM_LOCATE_REQUEST:
		rx_locate_request(n, msg, len, ti);
		break;
	case MM_AR_TERMINATE_REQ: {
		logf_(n, "nwk <- ACCESS-RIGHTS-TERMINATE-REQUEST");
		struct mb m;
		mb_start(&m, true, ti, NWK_PD_MM, MM_AR_TERMINATE_ACCEPT);
		send(n, &m, "ACCESS-RIGHTS-TERMINATE-ACCEPT");
		break;
	}
	default:
		unhandled(n, msg, len, "MM");
		break;
	}
}
