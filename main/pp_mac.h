/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A minimal DECT PP (handset) MAC: finds a base, locks to its dummy bearer, sets up a traffic bearer on request and
 * runs the PT side of registration (access rights, location registration) on it. TRANSMITS on request only. */
#ifndef PP_MAC_H_
#define PP_MAC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dect_phy.h"

/* What a registration leaves behind (kept in flash by the application). */
struct pp_reg {
	uint64_t rfpi;         /* the base it belongs to */
	uint8_t uak[16];
	uint8_t park[12];
	uint8_t park_len;
	uint8_t la[4];
	uint8_t la_len;
	uint8_t tpui[8];
	uint8_t tpui_len;
	uint8_t have_uak;
	uint8_t valid;
};

struct pp_cfg {
	uint64_t rfpi;         /* base to lock to; 0: the strongest one found */
	enum dect_band band;
	int tx_gain;           /* 0 (weakest) .. 17 */
	int iq;                /* +1 normal, -1 swapped */
	uint8_t ipui[5];       /* our identity: IPUI type N (0 + IPEI) */
	struct pp_reg reg;     /* in: stored registration; out: updated */
	/* called (radio idle for the moment) when reg changed and should go to flash */
	void (*save)(const struct pp_reg *r);
	/* registered: a location registration right after the lock (the base sends its date and time then), and one a
	 * day after that */
	bool locate_at_start;
	/* not registered: register (PIN 0000) as soon as a base opens its registration window, retry until it worked */
	bool reg_auto;
};

/* Runs until the console command "stop". work: receiver work memory for a whole span (dect_rx_work_bytes(CAP)). */
int pp_run(struct pp_cfg *c, void *work, size_t work_len);

/* Provided by the application: a complete console line if one is waiting (never blocks). */
bool shell_poll(char *line, size_t cap);
/* Log line from the real-time loop: queued, written by a task on the other core. printf format, no newline needed. */
void plog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#endif
