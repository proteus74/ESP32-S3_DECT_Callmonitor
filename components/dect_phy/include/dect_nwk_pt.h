/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NWK layer, PT (handset) side (EN 300 175-5 / GAP EN 300 444): obtaining access rights with DSAA key
 * allocation, location registration, authentication of the PT; incoming calls up to ringing (page response, CC-SETUP
 * with the caller, CC-ALERTING, release). The mirror image of dect_nwk.c.
 * Plain C, host-testable. */
#ifndef DECT_NWK_PT_H_
#define DECT_NWK_PT_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dect_nwk.h"

/* MM message types dect_nwk.h does not have */
#define MM_AR_TERMINATE_REJECT 0x4b
#define MM_CIPHER_REQUEST      0x4c
#define MM_CIPHER_SUGGEST      0x4e
#define MM_CIPHER_REJECT       0x4f
#define MM_INFO_REQUEST        0x50
#define MM_INFO_ACCEPT         0x51
#define MM_INFO_SUGGEST        0x52
#define MM_INFO_REJECT         0x53
#define MM_DETACH              0x56
#define MM_LOCATE_REJECT       0x57
#define MM_IDENTITY_REQUEST    0x58
#define MM_IDENTITY_REPLY      0x59
#define MM_IWU                 0x5b
#define MM_TEMP_ID_ASSIGN      0x5c
#define MM_TEMP_ID_ASSIGN_ACK2 0x5d
#define IE_REJECT_REASON       0x60
#define IE_RELEASE_REASON      0xe2 /* double octet: E2, reason */
#define IE_MULTI_DISPLAY       0x28 /* DECT characters with control codes (0x0c clear, 0x0a/0x0d new line) */
#define IE_EVENTS_NOTIFICATION 0x7d /* CAT-iq: events (type, subtype, multiplicity), TS 102 527-3 7.4.1 */
#define IE_CALL_INFORMATION    0x7e /* CAT-iq: line / call identifiers */
#define EV_MISSED_CALL         1    /* event type "missed call": multiplicity = the unread ones */

struct nwk_pt_cfg {
	uint8_t ipui[5];       /* IPUI type N: PUT 0000 + IPEI (EMC 16 bits, PSN 20 bits) */
	char pin[9];           /* authentication code digits (the base's PIN) */
	uint8_t extra[40];     /* IEs appended to ACCESS-RIGHTS-REQUEST and LOCATE-REQUEST (e.g. terminal capability) */
	unsigned extra_len;
	bool auto_locate;      /* send LOCATE-REQUEST right after ACCESS-RIGHTS-ACCEPT, on the same link */
	void (*send)(void *ctx, const uint8_t *msg, unsigned len);
	void (*rand)(void *ctx, uint8_t *buf, unsigned n);
	void (*log)(void *ctx, const char *line);
	void *ctx;
};

enum nwk_pt_state {
	PT_IDLE, PT_WAIT_KEY_ALLOC, PT_WAIT_AUTH_REPLY, PT_WAIT_AR_ACCEPT, PT_WAIT_LOCATE, PT_WAIT_SETUP,
	PT_RINGING,   /* incoming call: CC-ALERTING sent, the caller hears the ringback tone */
	PT_RELEASING, /* we hung up: CC-RELEASE sent, waiting for CC-RELEASE-COM */
	PT_WAIT_TERMINATE, /* ACCESS-RIGHTS-TERMINATE-REQUEST sent */
	PT_DONE, PT_FAILED,
};

struct nwk_pt {
	struct nwk_pt_cfg cfg;
	enum nwk_pt_state state;
	uint8_t rand_p[8], rs[8];
	uint8_t uak[16], uak_new[16];
	bool have_uak;                 /* a UAK from key allocation (or loaded from flash) */
	bool registered;               /* ACCESS-RIGHTS-ACCEPT received */
	bool located;                  /* LOCATE-ACCEPT received */
	uint8_t park[12];              /* <<FIXED-IDENTITY>> contents from ACCESS-RIGHTS-ACCEPT */
	unsigned park_len;
	uint8_t la[4];                 /* <<LOCATION-AREA>> contents */
	unsigned la_len;
	uint8_t tpui[8];               /* <<PORTABLE-IDENTITY>> contents from LOCATE-ACCEPT (assigned TPUI) */
	unsigned tpui_len;
	uint8_t dck[8];
	bool have_dck;
	uint8_t reject;                /* last <<REJECT-REASON>> */
	bool call_setup;               /* a {CC-SETUP} came (after our page response) */
	char caller[24];               /* <<CALLING-PARTY-NUMBER>> digits, "" if none */
	bool caller_withheld;          /* its presentation indicator says "restricted" (CLIR) */
	char caller_name[64];          /* <<CALLING-PARTY-NAME>> in UTF-8, "" if none */
	bool caller_new;               /* number or name changed after the CC-SETUP (CC-INFO); the application clears it */
	bool terminated;               /* access rights ended: ACCESS-RIGHTS-TERMINATE from the FT, or its accept of ours */
	char display[96];              /* last <<MULTI-DISPLAY>> text in UTF-8, its lines joined with " | " */
	bool display_new;              /* display changed; the application clears it once shown */
	int signal;                    /* last <<SIGNAL>> value, -1: none yet */
	struct {                       /* <<TIME-DATE>> from a CISS {FACILITY} (TS 102 527-3 7.4.2: date and time sync) */
		int year, mon, day, hour, min, sec; /* local time: year 2000-2099, mon 1-12 */
		int tz_q;              /* time zone in quarter hours */
	} time;
	bool time_new;                 /* a complete time and date came; the application clears it once used */
	unsigned n_facility;           /* {FACILITY} messages received (time, events) */
	int missed;                    /* <<EVENTS-NOTIFICATION>> missed calls (voice): the base's count of unconsulted
	                                  ones, -1: none came */
	int missed_sub;                /* its subtype: 1 a new missed call just arrived, 2 only the count changed */
	bool missed_new;               /* a missed call notification came; the application clears it */
	uint8_t cc_ti;                 /* the call's transaction identifier (the FT's) */
	int ft_release;                /* the FT ended the call with CC-RELEASE: its <<RELEASE-REASON>>, 0x100 without one;
	                                  -1: it did not */
	uint32_t n_rx, n_tx, n_unknown;
};

void nwk_pt_init(struct nwk_pt *n, const struct nwk_pt_cfg *cfg);
/* Start obtaining access rights: {ACCESS-RIGHTS-REQUEST}. */
void nwk_pt_access_rights(struct nwk_pt *n);
/* Start location registration: {LOCATE-REQUEST} (needs the PARK from a registration). */
void nwk_pt_locate(struct nwk_pt *n);
/* End our access rights at the FT: {ACCESS-RIGHTS-TERMINATE-REQUEST} (needs the PARK); terminated on its accept. */
void nwk_pt_terminate(struct nwk_pt *n);
/* Answer a page (incoming call): {LCE-PAGE-RESPONSE} (needs the PARK from a registration). The {CC-SETUP} that
 * follows is logged with the caller's number and name and answered with {CC-ALERTING}: the call rings (PT_RINGING)
 * until the FT releases it ({CC-RELEASE}: the caller hung up, or another phone answered) or nwk_pt_hangup(). */
void nwk_pt_page_response(struct nwk_pt *n);
/* The text for a <<SIGNAL>> value (EN 300 175-5 7.7.49), e.g. "alerting on, continuous". */
const char *nwk_signal_name(int signal, char *buf, size_t cap);
/* Reject a ringing call: {CC-RELEASE}. False if no call rings. */
bool nwk_pt_hangup(struct nwk_pt *n);
/* A complete NWK message from the FT (DL_DATA-ind). */
void nwk_pt_rx(struct nwk_pt *n, const uint8_t *msg, unsigned len);
const char *nwk_pt_state_name(enum nwk_pt_state s);
#endif
