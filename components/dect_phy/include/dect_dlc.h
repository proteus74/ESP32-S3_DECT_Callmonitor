/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT DLC for one FT-side link (EN 300 175-4): CS channel segments (MAC ARQ, 1-bit numbers) carrying LAPC frames,
 * class A operation (window 1, modulus 2). Plain C, host-testable. */
#ifndef DECT_DLC_H_
#define DECT_DLC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define DLC_SEG        5    /* octets per CS segment (one A-field tail) */
#define DLC_FRAME_MAX  70   /* largest CS-routed frame (LI 63 -> FLEN 70) */
#define DLC_MSG_MAX    256  /* reassembled NWK message */
#define DLC_TXQ        4    /* queued frames */

/* LAPC checksum (ISO 8073 style, both sums 0 mod 255) with link signature lsig, over a frame of flen octets whose last
 * two octets are the checksum. */
void dlc_checksum_set(uint8_t *fr, unsigned flen, uint16_t lsig);
bool dlc_checksum_ok(const uint8_t *fr, unsigned flen, uint16_t lsig);
/* Frame length for an information field of li octets (CS routing: multiples of 5). */
unsigned dlc_flen(unsigned li);

struct dlc_event {
	enum { DLC_EV_FRAME_IN, DLC_EV_FRAME_BAD, DLC_EV_MSG, DLC_EV_FRAME_OUT } type;
	uint8_t len;
	uint8_t data[DLC_MSG_MAX];
};

typedef void (*dlc_event_cb)(void *ctx, const struct dlc_event *ev);

struct dlc {
	uint16_t lsig;
	/* CS receive */
	int rx_num;                     /* number of the last accepted segment, -1: none yet */
	uint8_t rx_fr[DLC_FRAME_MAX];
	unsigned rx_len;
	/* LAPC class A */
	bool pt;                        /* PT side (dlc_init_pt): C/R reversed, we establish the link */
	bool nlf_tx;                    /* PT: our I-frames carry NLF until the first is acknowledged */
	bool nlf_data;                  /* PT: the first message goes in the NLF I-frame (else an empty one comes first) */
	bool established;
	bool nlf_pending;               /* our next frame carries NLF (the reply to the PT's first I-frame) */
	uint8_t vr, vs;
	uint8_t msg[DLC_MSG_MAX];
	unsigned msg_len;
	/* CS transmit */
	uint8_t txq[DLC_TXQ][DLC_FRAME_MAX];
	uint8_t txq_len[DLC_TXQ];
	unsigned txq_head, txq_n;
	unsigned tx_off;                /* octets of the head frame already acknowledged */
	uint8_t tx_num;                 /* number of the segment being sent */
	bool tx_inflight;               /* the current segment went out and waits for Q2 */
	/* our I-frames (window 1) */
	uint8_t outq[DLC_TXQ][DLC_MSG_MAX];
	uint16_t outq_len[DLC_TXQ];
	unsigned outq_head, outq_n;
	unsigned out_off;               /* octets of the head message already acknowledged */
	unsigned out_cur;               /* octets in the I-frame in flight */
	bool i_outstanding;
	uint32_t now, i_sent_at;
	uint32_t n_i_out, n_i_retx;
	/* stats */
	uint32_t n_seg_in, n_seg_dup, n_seg_out, n_frames_in, n_bad;
	dlc_event_cb cb;
	void *cb_ctx;
};

void dlc_init(struct dlc *d, uint16_t lsig, dlc_event_cb cb, void *ctx);
void dlc_init_pt(struct dlc *d, uint16_t lsig, dlc_event_cb cb, void *ctx);
/* A CS segment from the PT: number = TA bit (Ct0 / Ct1), 5 octets. */
void dlc_rx_segment(struct dlc *d, unsigned number, const uint8_t seg[DLC_SEG]);
/* Next segment to send (an odd frame's Ct tail): returns false if nothing is queued. Marks it in flight. */
bool dlc_tx_segment(struct dlc *d, unsigned *number, uint8_t seg[DLC_SEG]);
/* The PT's reply to the frame that carried our segment: q2 = acknowledgement (A-field CRC passed at the PT). */
void dlc_tx_result(struct dlc *d, bool q2);
/* Send a NWK message in class A I-frames (window 1, segmented with the M bit if over 63 octets). Queued; goes out once
 * the link is up and earlier I-frames are acknowledged. */
bool dlc_send_msg(struct dlc *d, const uint8_t *msg, unsigned len);
/* Time in TDMA frames, for the I-frame retransmission timer <DL.04>. */
void dlc_tick(struct dlc *d, uint32_t frame);
#endif
