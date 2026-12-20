/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NWK layer, FT side, mobility management only (EN 300 175-5 / GAP EN 300 444): obtaining access rights with
 * DSAA key allocation, location registration. One PT at a time. Plain C, host-testable. */
#ifndef DECT_NWK_H_
#define DECT_NWK_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NWK_MSG_MAX 128

/* protocol discriminators */
#define NWK_PD_LCE  0
#define NWK_PD_CC 3
#define NWK_PD_CISS 4
#define NWK_PD_MM 5

/* MM message types */
#define MM_AUTH_REQUEST         0x40
#define MM_AUTH_REPLY           0x41
#define MM_KEY_ALLOCATE         0x42
#define MM_AUTH_REJECT          0x43
#define MM_ACCESS_RIGHTS_REQ    0x44
#define MM_ACCESS_RIGHTS_ACCEPT 0x45
#define MM_ACCESS_RIGHTS_REJECT 0x47
#define MM_AR_TERMINATE_REQ     0x48
#define MM_AR_TERMINATE_ACCEPT  0x49
#define MM_LOCATE_REQUEST       0x54
#define MM_LOCATE_ACCEPT        0x55
#define MM_TEMP_ID_ASSIGN_ACK   0x5c

/* CC message types */
#define CC_ALERTING    0x01
#define CC_CALL_PROC   0x02
#define CC_SETUP       0x05
#define CC_CONNECT     0x07
#define CC_SETUP_ACK   0x0d
#define CC_CONNECT_ACK 0x0f
#define CC_RELEASE     0x4d
#define CC_RELEASE_COM 0x5a
#define CC_INFO        0x7b
#define CISS_FACILITY  0x62
#define LCE_PAGE_RESPONSE 0x71
#define LCE_PAGE_REJECT   0x72

/* variable length IE identifiers */
#define IE_PORTABLE_IDENTITY 0x05
#define IE_FIXED_IDENTITY    0x06
#define IE_LOCATION_AREA     0x07
#define IE_AUTH_TYPE         0x0a
#define IE_ALLOCATION_TYPE   0x0b
#define IE_RAND              0x0c
#define IE_RES               0x0d
#define IE_RS                0x0e
#define IE_MULTI_KEYPAD      0x2c
#define IE_TIME_DATE         0x23
#define IE_CALLING_NUMBER    0x6c
#define IE_CALLING_NAME      0x6d
/* double octet IEs */
#define IE_BASIC_SERVICE     0xe0
#define IE_SIGNAL            0xe4
#define SIGNAL_ALERTING_0    0x40

struct nwk_ft_cfg {
	uint64_t rfpi;         /* 40 bits: E ARC ARD(EMC FPN) RPN */
	char pin[9];           /* authentication code digits */
	bool key_allocation;   /* run DSAA key allocation before accepting (else accept straight away) */
	bool open;             /* accept new registrations */
	/* send a NWK message to the PT (window-1 I-frames below) */
	void (*send)(void *ctx, const uint8_t *msg, unsigned len);
	/* fill n random octets */
	void (*rand)(void *ctx, uint8_t *buf, unsigned n);
	/* the call's U-plane: on (connected) or off (released) */
	void (*call)(void *ctx, bool active);
	/* a human readable line about what happened */
	void (*log)(void *ctx, const char *line);
	/* for the application: "ringing" (the PT alerts), "nwk-rx <hex>" (a message not handled here) */
	void (*event)(void *ctx, const char *text);
	void *ctx;
};

struct nwk_ft {
	struct nwk_ft_cfg cfg;
	enum { NWK_IDLE, NWK_WAIT_AUTH_REQ, NWK_REGISTERED } state;
	uint8_t ar_ti;                 /* the PT's access rights transaction */
	uint8_t ipui_ie[24];           /* <<PORTABLE-IDENTITY>> contents as received */
	unsigned ipui_len;
	uint8_t rand_f[8], rs[8], xres1[4];
	uint8_t uak[16];
	bool have_uak, res1_ok;
	bool call_active;
	bool call_ft_orig;             /* the FT set the call up (incoming call for the PT) */
	uint8_t call_ti;
	/* incoming call waiting for the PT's page response */
	bool in_pending, in_setup_sent;
	char in_number[24], in_name[32];
	bool in_link_only;             /* a page for a link only (no call): the page response just opens the link */
	uint8_t in_raw[64];            /* if in_raw_len: these IEs follow <<BASIC-SERVICE>> instead of signal/CLIP/CNIP */
	unsigned in_raw_len;
	char dialled[24];
	uint32_t n_rx, n_tx, n_unknown;
};

void nwk_ft_init(struct nwk_ft *n, const struct nwk_ft_cfg *cfg);
/* release the call (FT side); false if there is none (also cancels an incoming call not yet answered) */
bool nwk_ft_release(struct nwk_ft *n);
/* An incoming call: when the paged PT answers (LCE-PAGE-RESPONSE) it gets a CC-SETUP that rings it, with the calling
 * party number and name (either may be empty). */
void nwk_ft_incoming(struct nwk_ft *n, const char *number, const char *name);
/* Same, with the CC-SETUP's IEs after <<BASIC-SERVICE>> given (e.g. to try caller ID codings). */
void nwk_ft_incoming_raw(struct nwk_ft *n, const uint8_t *ies, unsigned len);
/* The PT is being paged for a link only (e.g. to send it CISS messages): its page response is accepted without a
 * call; event "page response". */
void nwk_ft_page_link(struct nwk_ft *n);
/* {CC-INFO} in the current call (also while an incoming call rings) with these IEs; false if there is no call */
bool nwk_ft_cc_info(struct nwk_ft *n, const uint8_t *ies, unsigned len);
/* {FACILITY} in the current call with these IEs; false if there is no call. */
bool nwk_ft_cc_facility(struct nwk_ft *n, const uint8_t *ies, unsigned len);
/* A raw NWK message from the application (e.g. a {FACILITY} with the time). */
void nwk_ft_send_raw(struct nwk_ft *n, const uint8_t *msg, unsigned len);
/* A complete NWK message from the PT (DL_DATA-ind). */
void nwk_ft_rx(struct nwk_ft *n, const uint8_t *msg, unsigned len);
/* Find variable length IE id in msg (after PD/TI and message type); returns its contents and length, or NULL. */
const uint8_t *nwk_ie(const uint8_t *msg, unsigned len, uint8_t id, unsigned *ie_len);
#endif
