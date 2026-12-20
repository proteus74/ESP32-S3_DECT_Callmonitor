/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <string.h>

#include "dect_dlc.h"

/* ---------------------------------------------------------------- frame formats (EN 300 175-4 clause 7) */
#define A_NLF  0x80
#define A_LLN(x) (((x) & 7u) << 4)
#define A_CR   0x02 /* FT: commands C/R = 1, responses 0 */
#define A_RES  0x01
#define LLN_CLASS_A 1
#define FILL   0xf0
#define I_MAX  63      /* information octets per CS frame */
#define DL04_FRAMES 200 /* I-frame retransmission timer (2 s) */

unsigned dlc_flen(unsigned li)
{
	const unsigned min = li + 5; /* address, control, length, 2 checksum */
	return (min + DLC_SEG - 1) / DLC_SEG * DLC_SEG;
}

static void sums(const uint8_t *fr, unsigned flen, unsigned *c0, unsigned *c1)
{
	unsigned a = 0, b = 0;
	for (unsigned n = 1; n <= flen; n++) {
		a = (a + fr[n - 1]) % 255u;
		b = (b + n * fr[n - 1]) % 255u;
	}
	*c0 = a;
	*c1 = b;
}

void dlc_checksum_set(uint8_t *fr, unsigned flen, uint16_t lsig)
{
	fr[flen - 2] = fr[flen - 1] = 0;
	unsigned c0, c1;
	sums(fr, flen, &c0, &c1);
	/* X at n = flen-1, Y at n = flen: c0 + X + Y = 0 and c1 + (flen-1) X + flen Y = 0 (mod 255) */
	const unsigned x = (c1 + 255u * 255u - (flen * c0) % 255u) % 255u;
	const unsigned y = ((flen - 1) * c0 + 255u - c1) % 255u;
	fr[flen - 2] = (uint8_t)(x ? x : 255u) ^ (uint8_t)(lsig >> 8);
	fr[flen - 1] = (uint8_t)(y ? y : 255u) ^ (uint8_t)lsig;
}

bool dlc_checksum_ok(const uint8_t *fr, unsigned flen, uint16_t lsig)
{
	uint8_t t[DLC_FRAME_MAX];
	if (flen < 5 || flen > DLC_FRAME_MAX) return false;
	memcpy(t, fr, flen);
	t[flen - 2] ^= (uint8_t)(lsig >> 8);
	t[flen - 1] ^= (uint8_t)lsig;
	unsigned c0, c1;
	sums(t, flen, &c0, &c1);
	return c0 == 0 && c1 == 0;
}

/* ---------------------------------------------------------------- link */
static void ev(struct dlc *d, int type, const uint8_t *data, unsigned len)
{
	if (!d->cb) return;
	struct dlc_event e;
	e.type = type;
	e.len = (uint8_t)(len > DLC_MSG_MAX ? DLC_MSG_MAX : len);
	memcpy(e.data, data, e.len);
	d->cb(d->cb_ctx, &e);
}

void dlc_init(struct dlc *d, uint16_t lsig, dlc_event_cb cb, void *ctx)
{
	memset(d, 0, sizeof(*d));
	d->lsig = lsig;
	d->rx_num = -1;
	d->tx_num = 1; /* the first CS segment of an MBC is numbered 1 */
	d->cb = cb;
	d->cb_ctx = ctx;
}

/* PT side: the link is ours to establish, with the first I-frame (NLF set). */
void dlc_init_pt(struct dlc *d, uint16_t lsig, dlc_event_cb cb, void *ctx)
{
	dlc_init(d, lsig, cb, ctx);
	d->pt = true;
	d->established = true;
	d->nlf_tx = true;
}

static void queue_frame(struct dlc *d, uint8_t addr, uint8_t ctrl, const uint8_t *info, unsigned li, bool more)
{
	if (d->txq_n == DLC_TXQ) return;
	uint8_t *fr = d->txq[(d->txq_head + d->txq_n) % DLC_TXQ];
	const unsigned flen = dlc_flen(li);
	memset(fr, FILL, flen);
	fr[0] = addr;
	fr[1] = ctrl;
	fr[2] = (uint8_t)((li << 2) | (more ? 2u : 0u) | 1u);
	if (li) memcpy(fr + 3, info, li);
	dlc_checksum_set(fr, flen, d->lsig);
	d->txq_len[(d->txq_head + d->txq_n) % DLC_TXQ] = (uint8_t)flen;
	d->txq_n++;
	ev(d, DLC_EV_FRAME_OUT, fr, flen);
}

static void send_rr(struct dlc *d)
{
	/* response: C/R 0 from the FT, 1 from the PT */
	const uint8_t addr = (uint8_t)((d->nlf_pending ? A_NLF : 0) | A_LLN(LLN_CLASS_A) | A_RES | (d->pt ? A_CR : 0));
	d->nlf_pending = false;
	queue_frame(d, addr, (uint8_t)((d->vr & 7u) << 5 | 0x01), NULL, 0, false);
}

/* Put the next I-frame of the head message on the CS queue, if allowed. */
static void try_send_i(struct dlc *d, bool retransmit)
{
	if (!d->established || !d->outq_n || (d->i_outstanding && !retransmit)) return;
	const uint8_t ctrl = (uint8_t)((d->vr & 7u) << 5 | (d->vs & 7u) << 1);
	if (d->pt && d->nlf_tx && !d->nlf_data) {
		/* PT: establish the link with an empty I-frame carrying NLF, as real handsets do (91 00 01 ..); the message
		 * follows as N(S) = 1 once the FT's RR acknowledges it. A first I-frame with data is dropped by some bases
		 * (when registering); nlf_data sends the message in the first I-frame instead. */
		queue_frame(d, (uint8_t)(A_NLF | A_LLN(LLN_CLASS_A) | A_RES), ctrl, NULL, 0, false);
		d->out_cur = 0;
	} else {
		const uint8_t *msg = d->outq[d->outq_head];
		const unsigned left = d->outq_len[d->outq_head] - d->out_off;
		const unsigned li = left > I_MAX ? I_MAX : left;
		const bool more = left > I_MAX;
		/* command: C/R 1 from the FT, 0 from the PT; NLF while the PT's link is not acknowledged yet */
		const uint8_t addr = (uint8_t)(A_LLN(LLN_CLASS_A) | A_RES | (d->pt ? (d->nlf_tx ? A_NLF : 0) : A_CR));
		queue_frame(d, addr, ctrl, msg + d->out_off, li, more);
		d->out_cur = li;
	}
	d->i_outstanding = true;
	d->i_sent_at = d->now;
	if (retransmit) d->n_i_retx++;
	else d->n_i_out++;
}

/* N(R) from the PT acknowledges our I-frame N(S) = N(R) - 1 */
static void ack_in(struct dlc *d, unsigned nr)
{
	if (!d->i_outstanding || (nr & 1u) != ((d->vs + 1u) & 1u)) return;
	d->i_outstanding = false;
	d->nlf_tx = false;
	d->vs ^= 1u;
	d->out_off += d->out_cur;
	if (d->out_off >= d->outq_len[d->outq_head]) {
		d->out_off = 0;
		d->outq_head = (d->outq_head + 1) % DLC_TXQ;
		d->outq_n--;
	}
	try_send_i(d, false);
}

static void frame_in(struct dlc *d, const uint8_t *fr, unsigned flen)
{
	d->n_frames_in++;
	ev(d, DLC_EV_FRAME_IN, fr, flen);
	const uint8_t addr = fr[0], ctrl = fr[1];
	const unsigned li = fr[2] >> 2;
	const bool more = (fr[2] >> 1) & 1u;
	if (((addr >> 4) & 7u) != LLN_CLASS_A) return; /* class A only for now */
	if ((ctrl & 1u) == 0) {
		/* I-frame */
		const unsigned ns = (ctrl >> 1) & 7u;
		if ((addr & A_NLF) && !d->pt) {
			/* the PT's first I-frame: instance the class A entity */
			d->established = true;
			d->nlf_pending = true;
			d->vr = 0;
			d->vs = 0;
			d->msg_len = 0;
		}
		bool deliver = false;
		if (ns == d->vr) {
			if (d->msg_len + li <= DLC_MSG_MAX) {
				memcpy(d->msg + d->msg_len, fr + 3, li);
				d->msg_len += li;
			}
			deliver = !more;
			d->vr ^= 1u;
		}
		/* acknowledge first, then hand the message up: a reply queued by the NWK layer then carries N(R) = V(R) */
		send_rr(d);
		ack_in(d, ctrl >> 5);
		if (deliver) {
			if (d->msg_len) ev(d, DLC_EV_MSG, d->msg, d->msg_len);
			d->msg_len = 0;
		}
		try_send_i(d, false);
	} else if ((ctrl & 3u) == 1u) {
		/* S-frame: RR / RNR / REJ, all carry N(R) */
		ack_in(d, ctrl >> 5);
	}
}

void dlc_rx_segment(struct dlc *d, unsigned number, const uint8_t seg[DLC_SEG])
{
	if ((int)(number & 1u) == d->rx_num) {
		d->n_seg_dup++; /* a retransmission: already have it (our Q2 got lost) */
		return;
	}
	d->rx_num = (int)(number & 1u);
	d->n_seg_in++;
	if (d->rx_len + DLC_SEG > DLC_FRAME_MAX) d->rx_len = 0;
	memcpy(d->rx_fr + d->rx_len, seg, DLC_SEG);
	d->rx_len += DLC_SEG;
	const unsigned flen = dlc_flen(d->rx_fr[2] >> 2);
	if (d->rx_len < flen) return;
	if (dlc_checksum_ok(d->rx_fr, flen, d->lsig)) {
		frame_in(d, d->rx_fr, flen);
	} else {
		d->n_bad++;
		ev(d, DLC_EV_FRAME_BAD, d->rx_fr, flen);
	}
	d->rx_len = 0;
}

bool dlc_tx_segment(struct dlc *d, unsigned *number, uint8_t seg[DLC_SEG])
{
	if (!d->txq_n) return false;
	memcpy(seg, d->txq[d->txq_head] + d->tx_off, DLC_SEG);
	*number = d->tx_num;
	d->tx_inflight = true;
	return true;
}

void dlc_tx_result(struct dlc *d, bool q2)
{
	if (!d->tx_inflight) return;
	d->tx_inflight = false;
	if (!q2) return; /* not acknowledged: the same segment again next time */
	d->n_seg_out++;
	d->tx_num ^= 1u;
	d->tx_off += DLC_SEG;
	if (d->tx_off >= d->txq_len[d->txq_head]) {
		d->tx_off = 0;
		d->txq_head = (d->txq_head + 1) % DLC_TXQ;
		d->txq_n--;
	}
}

bool dlc_send_msg(struct dlc *d, const uint8_t *msg, unsigned len)
{
	if (d->outq_n == DLC_TXQ || len == 0 || len > DLC_MSG_MAX) return false;
	const unsigned i = (d->outq_head + d->outq_n) % DLC_TXQ;
	memcpy(d->outq[i], msg, len);
	d->outq_len[i] = (uint16_t)len;
	d->outq_n++;
	try_send_i(d, false);
	return true;
}

void dlc_tick(struct dlc *d, uint32_t frame)
{
	d->now = frame;
	if (d->i_outstanding && frame - d->i_sent_at > DL04_FRAMES) try_send_i(d, true);
}
